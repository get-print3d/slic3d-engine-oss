//! Port of libslic3r/ShortestPath.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! Approximate travelling-salesman chaining of points, polylines, extrusion
//! entities and ClipperLib poly-nodes, plus the two-exchange / segment-flipping
//! post-optimisation used for infill and brim ordering.
//!
//! # Supporting containers ported here
//!
//! `ShortestPath.cpp` is the only consumer of `KDTreeIndirect.hpp` and
//! `MutablePriorityQueue.hpp` on the FDM path, and neither has a module of its
//! own in this crate yet (`lib.rs` does not declare one). Rather than reach into
//! somebody else's file, both are ported here as private submodules
//! ([`kdtree`], [`mutable_priority_queue`]) with their own upstream attribution.
//! When `KDTreeIndirect.hpp` / `MutablePriorityQueue.hpp` get modules of their
//! own, lift these out verbatim.
//!
//! # Pointers become indices
//!
//! Upstream threads raw `EndPoint*` links (`edge_out`, `edge_candidate`,
//! `Chain::begin` / `Chain::end`) through the `end_points` array and recovers
//! indices by pointer subtraction. This port stores `usize` indices into
//! `end_points` and uses [`NPOS`] (`usize::MAX`) for `nullptr`. The two upstream
//! `EndPoint` structs (one per greedy variant) are merged into a single
//! [`EndPoint`] carrying the union of their fields; the unused field is simply
//! never touched by the variant that does not have it.
//!
//! # Not ported
//!
//! * `improve_ordering_by_segment_flipping`,
//!   `reorder_by_three_exchanges_with_segment_flipping{,2}`, the four-span
//!   `minimum_crossover_cost` / `do_crossover` overloads and `FourOptCosts` —
//!   all inside `#if 0` upstream ("Currently not used, too slow").
//! * `svg_draw_polyline_chain` — debug SVG output behind `DEBUG_SVG_OUTPUT`.
//! * `chain_print_object_instances(const Print&)` and the `PrintObject` overload
//!   — `Print` / `PrintObject` / `PrintInstance` land in a later wave. The
//!   index-level core is available as [`chain_instance_reference_points`], which
//!   is all those wrappers add to `chain_segments_greedy`.

use crate::expolygon::{get_extents_expolygons, ExPolygons};
use crate::extrusion_entity::{ExtrusionEntities, ExtrusionEntity, ExtrusionPaths};
use crate::libslic3r::{scaled_epsilon, CoordT, EPSILON};
use crate::line::Line;
use crate::point::{Point, Points, Vec2d};
use crate::polygon::Polygons;
use crate::polyline::{Polyline, Polylines};

/// `std::numeric_limits<size_t>::max()`, used both for `KDTreeIndirect::npos` and
/// as the null replacement for the `EndPoint*` links.
pub const NPOS: usize = usize::MAX;

// ===========================================================================
// KDTreeIndirect (port of libslic3r/KDTreeIndirect.hpp, 2D / f64 instantiation)
// ===========================================================================

mod kdtree {
    //! Port of the parts of libslic3r/KDTreeIndirect.hpp that `ShortestPath.cpp`
    //! uses: the balanced build, `descent_mask`, `visit` and `find_closest_point`
    //! specialised to `KDTreeIndirect<2, double, ...>`.

    use super::NPOS;
    use crate::libslic3r::EPSILON;
    use crate::point::Vec2d;

    /// `VisitorReturnMask`.
    pub const CONTINUE_LEFT: u32 = 1;
    pub const CONTINUE_RIGHT: u32 = 2;
    #[allow(dead_code)]
    pub const STOP: u32 = 4;

    /// `next_highest_power_of_2` from `Utils.hpp`: the smallest power of two that
    /// is not smaller than `v` (and `v` itself when it already is one).
    fn next_highest_power_of_2(v: usize) -> usize {
        if v == 0 {
            1
        } else {
            v.next_power_of_two()
        }
    }

    /// `KDTreeIndirect<2, double, CoordinateFn>` over an owned coordinate array.
    pub struct KdTree2 {
        nodes: Vec<usize>,
        coords: Vec<Vec2d>,
    }

    impl KdTree2 {
        #[inline]
        pub fn coordinate(&self, idx: usize, dimension: usize) -> f64 {
            if dimension == 0 {
                self.coords[idx].x
            } else {
                self.coords[idx].y
            }
        }

        /// `KDTreeIndirect(coordinate, num_indices)`.
        pub fn build(coords: Vec<Vec2d>) -> Self {
            let n = coords.len();
            let mut tree = KdTree2 {
                nodes: Vec::new(),
                coords,
            };
            if n != 0 {
                let mut indices: Vec<usize> = (0..n).collect();
                // Allocate enough memory for a full binary tree.
                tree.nodes = vec![NPOS; next_highest_power_of_2(n + 1)];
                tree.build_recursive(&mut indices, 0, 0, 0, n - 1);
            }
            tree
        }

        fn build_recursive(
            &mut self,
            input: &mut [usize],
            node: usize,
            dimension: usize,
            left: usize,
            right: usize,
        ) {
            if left > right {
                return;
            }
            debug_assert!(node < self.nodes.len());
            if left == right {
                self.nodes[node] = input[left];
                return;
            }
            // Partition the input into left / right pieces of the same length to
            // produce a balanced tree.
            let center = (left + right) / 2;
            self.partition_input(input, dimension, left, right, center);
            self.nodes[node] = input[center];
            let mut next_dimension = dimension + 1;
            if next_dimension == 2 {
                next_dimension = 0;
            }
            if center > left {
                self.build_recursive(input, node * 2 + 1, next_dimension, left, center - 1);
            }
            self.build_recursive(input, node * 2 + 2, next_dimension, center + 1, right);
        }

        /// `KDTreeIndirect::partition_input`: QuickSelect with a median-of-three
        /// pivot. Reproduced statement for statement, including the
        /// `right <= left + 2` early break and the `right = i - 1` update (which
        /// upstream leaves alone even though `i` can be `left`, making `i - 1`
        /// wrap; the `while left < right` guard on `size_t` then simply ends the
        /// loop, so the wrap is benign — here `saturating_sub` reproduces the
        /// resulting behaviour without a panic).
        fn partition_input(
            &self,
            input: &mut [usize],
            dimension: usize,
            mut left: usize,
            mut right: usize,
            k: usize,
        ) {
            while left < right {
                let center = (left + right) / 2;
                let pivot;
                {
                    // Bubble sort input[left], input[center], input[right] so that
                    // the median ends up in input[center].
                    let mut left_value = self.coordinate(input[left], dimension);
                    let mut center_value = self.coordinate(input[center], dimension);
                    let mut right_value = self.coordinate(input[right], dimension);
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
                    // The <left, right> interval is already sorted.
                    break;
                }
                let mut i = left;
                let mut j = right - 1;
                input.swap(center, j);
                // Partition the set based on the pivot.
                loop {
                    // Skip left points that are already at correct positions.
                    // The search will certainly stop at (right - 1), the pivot.
                    loop {
                        i += 1;
                        if self.coordinate(input[i], dimension) >= pivot {
                            break;
                        }
                    }
                    // Skip right points that are already at correct positions.
                    loop {
                        j -= 1;
                        if !(self.coordinate(input[j], dimension) > pivot && i < j) {
                            break;
                        }
                    }
                    if i >= j {
                        break;
                    }
                    input.swap(i, j);
                }
                // Restore the pivot to the center of the sequence.
                input.swap(i, right - 1);
                // Which side is the k'th element on?
                match k.cmp(&i) {
                    std::cmp::Ordering::Less => right = i.saturating_sub(1),
                    // The sequence is partitioned, the k'th element is in place.
                    std::cmp::Ordering::Equal => break,
                    std::cmp::Ordering::Greater => left = i + 1,
                }
            }
        }

        /// `KDTreeIndirect::descent_mask`.
        ///
        /// Upstream quirk, preserved: `search_radius` is really a *squared*
        /// distance (`results.front().second`) and the comparison adds the
        /// unscaled `EPSILON` (1e-4) to it, mixing an unscaled epsilon into a
        /// scaled-squared quantity.
        #[inline]
        fn descent_mask(&self, point_coord: f64, search_radius: f64, idx: usize, dim: usize) -> u32 {
            let dist = point_coord - self.coordinate(idx, dim);
            if dist * dist < search_radius + EPSILON {
                // The plane intersects the hypersphere centered at point_coord.
                CONTINUE_LEFT | CONTINUE_RIGHT
            } else if dist > 0.0 {
                CONTINUE_RIGHT
            } else {
                CONTINUE_LEFT
            }
        }

        /// `find_closest_point<1>(kdtree, point, filter)`.
        ///
        /// Returns [`NPOS`] when the filter rejects every node.
        pub fn find_closest_point<F: Fn(usize) -> bool>(&self, point: Vec2d, filter: F) -> usize {
            if self.nodes.is_empty() {
                return NPOS;
            }
            let mut best = (NPOS, f64::MAX);
            self.visit_recursive(
                0,
                0,
                &mut |idx, dim, best: &mut (usize, f64)| {
                    if filter(idx) {
                        let dx = point.x - self.coordinate(idx, 0);
                        let dy = point.y - self.coordinate(idx, 1);
                        let dist = dx * dx + dy * dy;
                        // `std::lower_bound` over an array of one element: replace when
                        // the stored distance is not less than the new one, i.e. ties
                        // take the later candidate. Spelled as the negation of
                        // `<`, exactly as upstream's comparator is, so NaN behaves
                        // identically.
                        #[allow(clippy::neg_cmp_op_on_partial_ord)]
                        if !(best.1 < dist) {
                            *best = (idx, dist);
                        }
                    }
                    let coord = if dim == 0 { point.x } else { point.y };
                    self.descent_mask(coord, best.1, idx, dim)
                },
                &mut best,
            );
            best.0
        }

        fn visit_recursive<V>(&self, node: usize, dimension: usize, visitor: &mut V, state: &mut (usize, f64))
        where
            V: FnMut(usize, usize, &mut (usize, f64)) -> u32,
        {
            debug_assert!(!self.nodes.is_empty());
            if node >= self.nodes.len() || self.nodes[node] == NPOS {
                return;
            }
            let left = node * 2 + 1;
            let right = left + 1;
            let mask = visitor(self.nodes[node], dimension, state);
            if (mask & STOP) == 0 {
                let next_dimension = if dimension + 1 == 2 { 0 } else { dimension + 1 };
                if mask & CONTINUE_LEFT != 0 {
                    self.visit_recursive(left, next_dimension, visitor, state);
                }
                if mask & CONTINUE_RIGHT != 0 {
                    self.visit_recursive(right, next_dimension, visitor, state);
                }
            }
        }
    }
}

use kdtree::KdTree2;

// ===========================================================================
// MutablePriorityQueue (port of libslic3r/MutablePriorityQueue.hpp)
// ===========================================================================

mod mutable_priority_queue {
    //! Port of `MutablePriorityQueue<T, IndexSetter, LessPredicate>` from
    //! libslic3r/MutablePriorityQueue.hpp, specialised to `T = size_t` (an index
    //! into the caller's element array) so that the index setter and the less
    //! predicate can both borrow that array.
    //!
    //! `ResetIndexWhenRemoved` is effectively always `true` here: upstream resets
    //! the heap index unconditionally in debug builds and only under the flag in
    //! release ones, and the only place where the flag is `false`
    //! (`chain_segments_greedy_constrained_reversals_`) never reads a stale index.

    use super::NPOS;

    /// The element array a [`MutableHeap`] operates on.
    pub trait HeapCtx {
        fn set_heap_idx(&mut self, item: usize, idx: usize);
        fn less(&self, l: usize, r: usize) -> bool;
    }

    /// `MutablePriorityQueue`: a binary min-heap with mutable priorities.
    pub struct MutableHeap {
        heap: Vec<usize>,
    }

    impl MutableHeap {
        pub fn new() -> Self {
            MutableHeap { heap: Vec::new() }
        }
        pub fn reserve(&mut self, n: usize) {
            self.heap.reserve(n);
        }
        pub fn len(&self) -> usize {
            self.heap.len()
        }
        pub fn is_empty(&self) -> bool {
            self.heap.is_empty()
        }
        /// `top()`.
        pub fn top(&self) -> usize {
            self.heap[0]
        }

        pub fn push<C: HeapCtx>(&mut self, ctx: &mut C, item: usize) {
            let idx = self.heap.len();
            self.heap.push(item);
            ctx.set_heap_idx(item, idx);
            self.update_heap_up(ctx, 0, idx);
        }

        pub fn pop<C: HeapCtx>(&mut self, ctx: &mut C) {
            debug_assert!(!self.heap.is_empty());
            ctx.set_heap_idx(self.heap[0], NPOS);
            if self.heap.len() > 1 {
                self.heap[0] = *self.heap.last().unwrap();
                self.heap.pop();
                ctx.set_heap_idx(self.heap[0], 0);
                self.update_heap_down(ctx, 0, self.heap.len() - 1);
            } else {
                self.heap.clear();
            }
        }

        pub fn remove<C: HeapCtx>(&mut self, ctx: &mut C, idx: usize) {
            debug_assert!(idx < self.heap.len());
            ctx.set_heap_idx(self.heap[idx], NPOS);
            if idx + 1 == self.heap.len() {
                self.heap.pop();
                return;
            }
            self.heap[idx] = *self.heap.last().unwrap();
            ctx.set_heap_idx(self.heap[idx], idx);
            self.heap.pop();
            self.update_heap_down(ctx, idx, self.heap.len() - 1);
            self.update_heap_up(ctx, 0, idx);
        }

        /// `update(idx)`: `T item = m_heap[idx]; remove(idx); push(item);`.
        pub fn update<C: HeapCtx>(&mut self, ctx: &mut C, idx: usize) {
            let item = self.heap[idx];
            self.remove(ctx, idx);
            self.push(ctx, item);
        }

        /// `update_heap_up(top, bottom)`.
        ///
        /// Upstream quirk, preserved: the loop walks all the way to the root even
        /// after the first non-swap, doing redundant comparisons. The result is
        /// identical for a valid heap, but keeping the shape keeps the swap
        /// sequence — and hence the tie ordering among equal keys — the same.
        fn update_heap_up<C: HeapCtx>(&mut self, ctx: &mut C, top: usize, bottom: usize) {
            let mut child_idx = bottom;
            loop {
                if child_idx == 0 {
                    break;
                }
                let parent_idx = (child_idx - 1) >> 1;
                if parent_idx < top {
                    break;
                }
                let parent = self.heap[parent_idx];
                let child = self.heap[child_idx];
                if !ctx.less(parent, child) {
                    ctx.set_heap_idx(parent, child_idx);
                    ctx.set_heap_idx(child, parent_idx);
                    self.heap[parent_idx] = child;
                    self.heap[child_idx] = parent;
                }
                child_idx = parent_idx;
            }
        }

        /// `update_heap_down(top, bottom)`.
        fn update_heap_down<C: HeapCtx>(&mut self, ctx: &mut C, top: usize, bottom: usize) {
            let mut parent_idx = top;
            loop {
                let mut child_idx = (parent_idx << 1) + 1;
                if child_idx > bottom {
                    break;
                }
                let child2_idx = child_idx + 1;
                if child2_idx <= bottom && !ctx.less(self.heap[child_idx], self.heap[child2_idx]) {
                    child_idx = child2_idx;
                }
                let parent = self.heap[parent_idx];
                let child = self.heap[child_idx];
                if ctx.less(parent, child) {
                    return;
                }
                ctx.set_heap_idx(parent, child_idx);
                ctx.set_heap_idx(child, parent_idx);
                self.heap[parent_idx] = child;
                self.heap[child_idx] = parent;
                parent_idx = child_idx;
            }
        }
    }
}

use mutable_priority_queue::{HeapCtx, MutableHeap};

// ===========================================================================
// End points
// ===========================================================================

/// The union of the two `EndPoint` structs upstream declares inside
/// `chain_segments_greedy_constrained_reversals_` and
/// `chain_segments_greedy_constrained_reversals2_`.
///
/// `edge_out` / `edge_candidate` / `Chain::begin` / `Chain::end` are indices into
/// the `end_points` array, [`NPOS`] standing in for `nullptr`.
#[derive(Clone, Copy, Debug)]
struct EndPoint {
    pos: Vec2d,
    /// Identifier of the chain this end point belongs to. Zero means unassigned.
    chain_id: usize,
    /// Doubly-linked chain of segment end points in the current path.
    edge_out: usize,
    /// Candidate for a new connection link (variant 2 only).
    edge_candidate: usize,
    /// Distance to the next end point following the link. Zero -> start of path.
    distance_out: f64,
    heap_idx: usize,
}

impl EndPoint {
    fn new(pos: Vec2d) -> Self {
        EndPoint {
            pos,
            chain_id: 0,
            edge_out: NPOS,
            edge_candidate: NPOS,
            distance_out: f64::MAX,
            heap_idx: NPOS,
        }
    }
    #[inline]
    fn heap_idx_invalid(&self) -> bool {
        self.heap_idx == NPOS
    }
}

/// Adapter letting [`MutableHeap`] order `end_points` by `distance_out`.
struct EndPoints(Vec<EndPoint>);

impl HeapCtx for EndPoints {
    #[inline]
    fn set_heap_idx(&mut self, item: usize, idx: usize) {
        self.0[item].heap_idx = idx;
    }
    #[inline]
    fn less(&self, l: usize, r: usize) -> bool {
        self.0[l].distance_out < self.0[r].distance_out
    }
}

impl std::ops::Index<usize> for EndPoints {
    type Output = EndPoint;
    #[inline]
    fn index(&self, i: usize) -> &EndPoint {
        &self.0[i]
    }
}
impl std::ops::IndexMut<usize> for EndPoints {
    #[inline]
    fn index_mut(&mut self, i: usize) -> &mut EndPoint {
        &mut self.0[i]
    }
}

/// The opposite end point of the same segment: `idx ^ 1`.
#[inline]
fn opposite(idx: usize) -> usize {
    idx ^ 1
}

// ===========================================================================
// chain_segments_closest_point (the fallback nearest-neighbour TSP)
// ===========================================================================

/// `chain_segments_closest_point`: naive nearest-neighbour TSP. Always produces a
/// valid result even if some segments cannot be reversed.
fn chain_segments_closest_point<CRF: Fn(usize) -> bool>(
    end_points: &mut EndPoints,
    kdtree: &KdTree2,
    could_reverse_func: &CRF,
    first_point_idx: usize,
) -> Vec<(usize, bool)> {
    debug_assert!(end_points.0.len() % 2 == 0);
    let num_segments = end_points.0.len() / 2;
    debug_assert!(num_segments >= 2);
    for ep in &mut end_points.0 {
        ep.chain_id = 0;
    }
    let mut out: Vec<(usize, bool)> = Vec::with_capacity(num_segments);
    out.push((first_point_idx / 2, (first_point_idx & 1) != 0));
    end_points[first_point_idx].chain_id = 1;
    let mut this_idx = first_point_idx ^ 1;
    for _iter in (0..=(num_segments as isize - 2)).rev() {
        end_points[this_idx].chain_id = 1;
        // Find the closest point to this end point that lies on a different
        // extrusion path. Ignore the starting point: it is considered occupied.
        let pos = end_points[this_idx].pos;
        let next_idx = kdtree.find_closest_point(pos, |idx| {
            (idx ^ this_idx) > 1
                && end_points.0[idx].chain_id == 0
                && ((idx & 1) == 0 || could_reverse_func(idx >> 1))
        });
        debug_assert!(next_idx < end_points.0.len());
        if next_idx == NPOS {
            break;
        }
        end_points[next_idx].chain_id = 1;
        out.push((next_idx / 2, (next_idx & 1) != 0));
        this_idx = next_idx ^ 1;
    }
    out
}

// ===========================================================================
// EquivalentChains / Chains
// ===========================================================================

/// `EquivalentChains` from `chain_segments_greedy_constrained_reversals_`:
/// union-find over chain IDs, collapsing every chain onto the lowest ID in it.
struct EquivalentChains {
    last_chain_id: usize,
    equivalent_with: Vec<usize>,
}

impl EquivalentChains {
    fn new(reserve: usize) -> Self {
        let mut equivalent_with = Vec::with_capacity(reserve);
        // Zero'th chain ID is invalid.
        equivalent_with.push(0);
        EquivalentChains {
            last_chain_id: 0,
            equivalent_with,
        }
    }
    fn next(&mut self) -> usize {
        self.last_chain_id += 1;
        self.equivalent_with.push(self.last_chain_id);
        self.last_chain_id
    }
    /// `operator()(chain_id)`: path compression onto the lowest equivalent ID.
    fn equivalent(&mut self, mut chain_id: usize) -> usize {
        if chain_id != 0 {
            let mut last = chain_id;
            loop {
                let lower = self.equivalent_with[last];
                if lower == last {
                    self.equivalent_with[chain_id] = lower;
                    chain_id = lower;
                    break;
                }
                last = lower;
            }
        }
        chain_id
    }
    fn merge(&mut self, chain_id1: usize, chain_id2: usize) -> usize {
        let a = self.equivalent(chain_id1);
        let b = self.equivalent(chain_id2);
        let chain_id = a.min(b);
        self.equivalent_with[chain_id1] = chain_id;
        self.equivalent_with[chain_id2] = chain_id;
        chain_id
    }
}

/// `Chain` from `chain_segments_greedy_constrained_reversals2_`: a chained run of
/// segments with its connection cost and the cost of the same run flipped.
#[derive(Clone, Copy, Debug, Default)]
struct Chain {
    num_segments: usize,
    cost: f64,
    cost_flipped: f64,
    begin: usize,
    end: usize,
    equivalent_with: usize,
}

impl Chain {
    fn empty() -> Self {
        Chain {
            num_segments: 0,
            cost: 0.0,
            cost_flipped: 0.0,
            begin: NPOS,
            end: NPOS,
            equivalent_with: 0,
        }
    }
    #[inline]
    fn flip_penalty(&self) -> f64 {
        self.cost_flipped - self.cost
    }
}

/// `Chain::flip(endpoints)`: reverse the doubly-linked chain in place. O(n).
fn chain_flip(chain: &mut Chain, end_points: &mut EndPoints) {
    debug_assert!(chain.num_segments > 1);
    // Start of the current segment processed.
    let mut ept = chain.begin;
    // Previous end point to connect the other side of ept to.
    let mut ept_prev = NPOS;
    while ept != NPOS {
        let ept_end = opposite(ept);
        let ept_next = end_points[ept_end].edge_out;
        end_points[ept_end].edge_out = ept_prev;
        if ept_prev != NPOS {
            end_points[ept_prev].edge_out = ept_end;
        }
        ept_prev = ept;
        ept = ept_next;
    }
    debug_assert!(ept_prev != NPOS);
    end_points[ept_prev].edge_out = NPOS;
    // Swap the costs.
    std::mem::swap(&mut chain.cost, &mut chain.cost_flipped);
    // Swap the ends.
    let new_begin = opposite(chain.begin);
    let new_end = opposite(chain.end);
    let tmp = end_points[chain.begin].chain_id;
    end_points[chain.begin].chain_id = end_points[new_begin].chain_id;
    end_points[new_begin].chain_id = tmp;
    let tmp = end_points[chain.end].chain_id;
    end_points[chain.end].chain_id = end_points[new_end].chain_id;
    end_points[new_end].chain_id = tmp;
    chain.begin = new_begin;
    chain.end = new_end;
}

/// `Chains` from `chain_segments_greedy_constrained_reversals2_`.
struct Chains {
    chains: Vec<Chain>,
    last_chain_id: usize,
}

impl Chains {
    fn new(reserve: usize) -> Self {
        let mut chains = Vec::with_capacity(reserve / 2 + 1);
        // Indexing starts with 1.
        chains.push(Chain::empty());
        Chains {
            chains,
            last_chain_id: 0,
        }
    }
    fn next_id(&mut self) -> usize {
        self.last_chain_id += 1;
        let mut c = Chain::empty();
        c.equivalent_with = self.last_chain_id;
        self.chains.push(c);
        self.last_chain_id
    }
    fn equivalent(&mut self, mut chain_id: usize) -> usize {
        if chain_id != 0 {
            let mut last = chain_id;
            loop {
                let lower = self.chains[last].equivalent_with;
                if lower == last {
                    self.chains[chain_id].equivalent_with = lower;
                    chain_id = lower;
                    break;
                }
                last = lower;
            }
        }
        chain_id
    }
    /// `merge`: the lowest of the two chain IDs; a fresh one when both are zero.
    fn merge(&mut self, chain_id1: usize, chain_id2: usize) -> usize {
        if chain_id1 == 0 {
            return if chain_id2 == 0 { self.next_id() } else { chain_id2 };
        }
        if chain_id2 == 0 {
            return chain_id1;
        }
        let chain_id = chain_id1.min(chain_id2);
        self.chains[chain_id1].equivalent_with = chain_id;
        self.chains[chain_id2].equivalent_with = chain_id;
        chain_id
    }
    fn chain_flip_penalty(&mut self, chain_id: usize) -> f64 {
        let chain_id = self.equivalent(chain_id);
        self.chains[chain_id].flip_penalty()
    }
}

// ===========================================================================
// chain_segments_greedy_constrained_reversals_ (variant 1)
// ===========================================================================

/// `chain_segments_greedy_constrained_reversals_<PointType, ..., REVERSE_COULD_FAIL, ...>`.
///
/// Greedy multi-fragment TSP: repeatedly add the shortest edge that neither
/// bifurcates nor closes a cycle (<https://en.wikipedia.org/wiki/Multi-fragment_algorithm>).
/// Returns `(segment index, reversed)` pairs.
fn chain_segments_greedy_constrained_reversals_impl<EPF, CRF>(
    end_point_func: EPF,
    could_reverse_func: CRF,
    num_segments: usize,
    start_near: Option<Point>,
    reverse_could_fail: bool,
) -> Vec<(usize, bool)>
where
    EPF: Fn(usize, bool) -> Point,
    CRF: Fn(usize) -> bool,
{
    let mut out: Vec<(usize, bool)> = Vec::new();

    if num_segments == 0 {
        // Nothing to do.
        return out;
    }
    if num_segments == 1 {
        // Just sort the end points so that the first point visited is closest to
        // start_near.
        let reversed = could_reverse_func(0)
            && match start_near {
                None => false,
                Some(sn) => {
                    (end_point_func(0, false) - sn).cast::<f64>().squared_norm()
                        < (end_point_func(0, true) - sn).cast::<f64>().squared_norm()
                }
            };
        out.push((0, reversed));
        return out;
    }

    // End points of segments for the KD tree closest point search.
    let mut end_points = EndPoints(Vec::with_capacity(num_segments * 2));
    for i in 0..num_segments {
        end_points
            .0
            .push(EndPoint::new(end_point_func(i, true).cast::<f64>()));
        end_points
            .0
            .push(EndPoint::new(end_point_func(i, false).cast::<f64>()));
    }

    let kdtree = KdTree2::build(end_points.0.iter().map(|ep| ep.pos).collect());
    let mut equivalent_chain = EquivalentChains::new(num_segments);

    // Find the first end point closest to start_near.
    let mut first_point = NPOS;
    let mut first_point_idx = NPOS;
    if let Some(sn) = start_near {
        let idx = kdtree.find_closest_point(sn.cast::<f64>(), |idx| {
            // Don't start with a reverse segment if flipping is not allowed.
            (idx & 1) == 0 || could_reverse_func(idx >> 1)
        });
        debug_assert!(idx < end_points.0.len());
        first_point = idx;
        end_points[idx].distance_out = 0.0;
        let id = equivalent_chain.next();
        end_points[idx].chain_id = id;
        first_point_idx = idx;
    }
    let initial_point = first_point;
    let mut last_point = NPOS;

    // Assign the closest point and distance to the end points.
    for this_idx in 0..end_points.0.len() {
        debug_assert!(end_points[this_idx].edge_out == NPOS);
        if this_idx != first_point {
            let pos = end_points[this_idx].pos;
            let next_idx =
                kdtree.find_closest_point(pos, |idx| idx != first_point_idx && (idx ^ this_idx) > 1);
            debug_assert!(next_idx < end_points.0.len());
            if next_idx == NPOS {
                continue;
            }
            end_points[this_idx].edge_out = next_idx;
            end_points[this_idx].distance_out =
                (end_points[next_idx].pos - end_points[this_idx].pos).squared_norm();
        }
    }

    // A heap of end points sorted by the lowest distance to the next valid point.
    let mut queue = MutableHeap::new();
    queue.reserve(end_points.0.len() * 2 - 1);
    for i in 0..end_points.0.len() {
        if first_point != i {
            queue.push(&mut end_points, i);
        }
    }

    // Chain the end points: find (num_segments - 1) shortest links not forming
    // bifurcations or loops.
    debug_assert!(num_segments >= 2);
    let mut iter = num_segments as isize - 2;
    while !queue.is_empty() {
        // Take the first end point whose link points to the closest valid
        // neighbour.
        let ep1 = queue.top();
        let ep2 = end_points[ep1].edge_out;
        if ep2 == NPOS {
            // Cannot happen upstream (asserted); bail out defensively.
            queue.pop(&mut end_points);
            continue;
        }
        let mut valid = true;
        let mut ep1_other_chain_id = 0usize;
        let mut ep2_other_chain_id = 0usize;
        if end_points[ep2].chain_id > 0 {
            // The other side is part of the output path.
            valid = false;
        } else {
            let a = end_points[opposite(ep1)].chain_id;
            let b = end_points[opposite(ep2)].chain_id;
            ep1_other_chain_id = equivalent_chain.equivalent(a);
            ep2_other_chain_id = equivalent_chain.equivalent(b);
            if ep1_other_chain_id == ep2_other_chain_id && ep1_other_chain_id != 0 {
                // This edge forms a loop.
                valid = false;
            }
        }
        if valid {
            queue.pop(&mut end_points);
            let hi2 = end_points[ep2].heap_idx;
            queue.remove(&mut end_points, hi2);
            end_points[ep2].edge_out = ep1;
            end_points[ep2].distance_out = end_points[ep1].distance_out;
            // Upstream spells this as a nested ternary whose 3rd and 4th arms
            // both yield `end_point1_other_chain_id`; kept branch for branch.
            #[allow(clippy::if_same_then_else)]
            let chain_id = if ep1_other_chain_id == 0 {
                if ep2_other_chain_id == 0 {
                    equivalent_chain.next()
                } else {
                    ep2_other_chain_id
                }
            } else if ep2_other_chain_id == 0 {
                ep1_other_chain_id
            } else if ep1_other_chain_id == ep2_other_chain_id {
                ep1_other_chain_id
            } else {
                equivalent_chain.merge(ep1_other_chain_id, ep2_other_chain_id)
            };
            end_points[ep1].chain_id = chain_id;
            end_points[ep2].chain_id = chain_id;
            if iter == 0 {
                // Last iteration: exactly one or two end points remain.
                if first_point == NPOS {
                    first_point = queue.top();
                    queue.pop(&mut end_points);
                    end_points[first_point].edge_out = NPOS;
                }
                if !queue.is_empty() {
                    last_point = queue.top();
                    end_points[last_point].edge_out = NPOS;
                    queue.pop(&mut end_points);
                }
                break;
            }
            iter -= 1;
        } else {
            // This edge forms a loop. Update end_point1 and try another one.
            end_points[ep1].edge_out = NPOS;
            let this_idx = ep1;
            let pos = end_points[this_idx].pos;
            // `equivalent()` mutates, so resolve the chain classes up front.
            let chain1 = equivalent_chain.equivalent(end_points[opposite(this_idx)].chain_id);
            let equiv: Vec<usize> = (0..end_points.0.len())
                .map(|i| equivalent_chain.equivalent(end_points[opposite(i)].chain_id))
                .collect();
            let next_idx = kdtree.find_closest_point(pos, |idx| {
                if (idx ^ this_idx) <= 1 || end_points.0[idx].chain_id != 0 {
                    // Points of the same segment shall not be connected, and an
                    // already connected point cannot be connected to (ideally it
                    // would be removed from the KD tree, but the update is hard).
                    return false;
                }
                let chain2 = equiv[idx];
                chain1 != chain2 || chain1 == 0
            });
            debug_assert!(next_idx < end_points.0.len());
            if next_idx == NPOS {
                queue.pop(&mut end_points);
                continue;
            }
            end_points[ep1].edge_out = next_idx;
            end_points[ep1].distance_out = (end_points[next_idx].pos - end_points[ep1].pos).squared_norm();
            let heap_idx = end_points[ep1].heap_idx;
            queue.update(&mut end_points, heap_idx);
        }
    }

    // Now interconnect pairs of segments into a chain.
    debug_assert!(first_point != NPOS);
    out.reserve(num_segments);
    let mut failed = false;
    let mut cursor = first_point;
    while cursor != NPOS && out.len() < num_segments {
        let segment_id = cursor >> 1;
        let reverse = (cursor & 1) != 0;
        let second_point = opposite(cursor);
        if reverse_could_fail && reverse && !could_reverse_func(segment_id) {
            failed = true;
            break;
        }
        out.push((segment_id, reverse));
        cursor = end_points[second_point].edge_out;
    }
    if reverse_could_fail {
        if failed && start_near.is_none() && last_point != NPOS {
            // We may try the reverse order.
            out.clear();
            failed = false;
            let mut cursor = last_point;
            while cursor != NPOS && out.len() < num_segments {
                let segment_id = cursor >> 1;
                let reverse = (cursor & 1) != 0;
                let second_point = opposite(cursor);
                if reverse && !could_reverse_func(segment_id) {
                    failed = true;
                    break;
                }
                out.push((segment_id, reverse));
                cursor = end_points[second_point].edge_out;
            }
        }
        if failed || out.len() != num_segments {
            // As a last resort, try a dumb algorithm that is not sensitive to
            // edge reversal constraints.
            let start = if initial_point != NPOS { initial_point } else { 0 };
            out = chain_segments_closest_point(&mut end_points, &kdtree, &could_reverse_func, start);
        }
    }

    debug_assert_eq!(out.len(), num_segments);
    out
}

/// `chain_segments_greedy_constrained_reversals<PointType, ...>`.
fn chain_segments_greedy_constrained_reversals<EPF, CRF>(
    end_point_func: EPF,
    could_reverse_func: CRF,
    num_segments: usize,
    start_near: Option<Point>,
) -> Vec<(usize, bool)>
where
    EPF: Fn(usize, bool) -> Point,
    CRF: Fn(usize) -> bool,
{
    chain_segments_greedy_constrained_reversals_impl(
        end_point_func,
        could_reverse_func,
        num_segments,
        start_near,
        true,
    )
}

/// `chain_segments_greedy<PointType, ...>`: every segment may be reversed.
fn chain_segments_greedy<EPF>(
    end_point_func: EPF,
    num_segments: usize,
    start_near: Option<Point>,
) -> Vec<(usize, bool)>
where
    EPF: Fn(usize, bool) -> Point,
{
    chain_segments_greedy_constrained_reversals_impl(
        end_point_func,
        |_idx| true,
        num_segments,
        start_near,
        false,
    )
}

// ===========================================================================
// chain_segments_greedy_constrained_reversals2_ (variant 2, with chain flipping)
// ===========================================================================

/// `update_end_point_in_queue(queue, kdtree, chains, end_points, end_point, ...)`.
#[allow(clippy::too_many_arguments)]
fn update_end_point_in_queue(
    queue: &mut MutableHeap,
    kdtree: &KdTree2,
    chains: &mut Chains,
    end_points: &mut EndPoints,
    this_idx: usize,
    first_point_idx: usize,
    first_point: usize,
) {
    end_points[this_idx].edge_candidate = NPOS;
    if first_point_idx == this_idx
        || (end_points[this_idx].chain_id > 0 && first_point_idx == opposite(this_idx))
    {
        // One may never flip the 1st edge, don't try it again.
        if !end_points[this_idx].heap_idx_invalid() {
            let hi = end_points[this_idx].heap_idx;
            queue.remove(end_points, hi);
        }
        return;
    }

    // Update edge_candidate and distance.
    let chain1a = end_points[this_idx].chain_id;
    let chain1b = end_points[opposite(this_idx)].chain_id;
    let this_chain = chains.equivalent(chain1a.max(chain1b));

    // `chains.equivalent()` mutates (path compression), so precompute the
    // equivalence class each candidate would resolve to before entering the
    // filter. Upstream calls it inside the lambda; the compression is idempotent,
    // so the resolved values are identical.
    let n = end_points.0.len();
    let mut equiv_max: Vec<usize> = Vec::with_capacity(n);
    for idx in 0..n {
        let a = end_points[idx].chain_id;
        let b = end_points[opposite(idx)].chain_id;
        equiv_max.push(chains.equivalent(a.max(b)));
    }
    let chain_touches_first: Vec<bool> = (0..n)
        .map(|idx| {
            let c = equiv_max[idx];
            if c == 0 {
                false
            } else {
                let ch = &chains.chains[c];
                ch.begin == first_point || ch.end == first_point
            }
        })
        .collect();

    let pos = end_points[this_idx].pos;
    let next_idx = kdtree.find_closest_point(pos, |idx| {
        if (idx ^ this_idx) <= 1 || idx == first_point_idx {
            // Points of the same segment shall not be connected, and the first
            // point must not be flipped.
            return false;
        }
        let chain2a = end_points.0[idx].chain_id;
        let chain2b = end_points.0[opposite(idx)].chain_id;
        if chain2a > 0 && chain2b > 0 {
            // Only an unconnected end point or a point next to one may be
            // connected to.
            return false;
        }
        let chain2 = equiv_max[idx];
        if this_chain == chain2 {
            // Don't connect back to the same chain, don't create a loop.
            return this_chain == 0;
        }
        if chain2a > 0 {
            // The candidate chain requires flipping; refuse if it starts or ends
            // with the first point.
            if chain_touches_first[idx] {
                return false;
            }
        }
        true
    });
    if next_idx == NPOS {
        return;
    }
    end_points[this_idx].edge_candidate = next_idx;
    let mut dist = (end_points[next_idx].pos - end_points[this_idx].pos).norm();
    if end_points[this_idx].chain_id > 0 {
        dist += chains.chain_flip_penalty(this_chain);
    }
    if end_points[next_idx].chain_id > 0 {
        // The candidate chain is flipped.
        let cid = end_points[next_idx].chain_id;
        dist += chains.chain_flip_penalty(cid);
    }
    end_points[this_idx].distance_out = dist;
    if end_points[this_idx].heap_idx_invalid() {
        queue.push(end_points, this_idx);
    } else {
        let hi = end_points[this_idx].heap_idx;
        queue.update(end_points, hi);
    }
}

/// `chain_segments_greedy_constrained_reversals2_<PointType, ..., REVERSE_COULD_FAIL, ...>`.
///
/// Same multi-fragment greedy as variant 1, but chains remember the cost of being
/// flipped as a whole so that a whole run of segments may be reversed when that
/// shortens the tour — the optimisation that matters for infill lines.
fn chain_segments_greedy_constrained_reversals2_impl<EPF, CRF>(
    end_point_func: EPF,
    could_reverse_func: CRF,
    num_segments: usize,
    start_near: Option<Point>,
    reverse_could_fail: bool,
) -> Vec<(usize, bool)>
where
    EPF: Fn(usize, bool) -> Point,
    CRF: Fn(usize) -> bool,
{
    let mut out: Vec<(usize, bool)> = Vec::new();

    if num_segments == 0 {
        return out;
    }
    if num_segments == 1 {
        // Upstream quirk, preserved: the comparison is the mirror image of the one
        // in variant 1 — here the segment is reversed when its *first* point is
        // closer to `start_near` than its last, which moves the far end to the
        // front. Variant 1 spells it the other way round. Reproduced verbatim.
        let reversed = match start_near {
            None => false,
            Some(sn) => {
                (end_point_func(0, true) - sn).cast::<f64>().squared_norm()
                    < (end_point_func(0, false) - sn).cast::<f64>().squared_norm()
            }
        };
        out.push((0, reversed));
        return out;
    }

    let mut end_points = EndPoints(Vec::with_capacity(num_segments * 2));
    for i in 0..num_segments {
        end_points
            .0
            .push(EndPoint::new(end_point_func(i, true).cast::<f64>()));
        end_points
            .0
            .push(EndPoint::new(end_point_func(i, false).cast::<f64>()));
    }

    let kdtree = KdTree2::build(end_points.0.iter().map(|ep| ep.pos).collect());
    let mut chains = Chains::new(num_segments);

    // Find the first end point closest to start_near.
    let mut first_point = NPOS;
    let mut first_point_idx = NPOS;
    if let Some(sn) = start_near {
        let idx = kdtree.find_closest_point(sn.cast::<f64>(), |_| true);
        debug_assert!(idx < end_points.0.len());
        first_point = idx;
        end_points[idx].distance_out = 0.0;
        let cid = chains.next_id();
        end_points[idx].chain_id = cid;
        chains.chains[cid].begin = idx;
        chains.chains[cid].end = opposite(idx);
        first_point_idx = idx;
    }
    let initial_point = first_point;
    let mut last_point = NPOS;

    // Assign the closest point and distance to the end points.
    for this_idx in 0..end_points.0.len() {
        if this_idx != first_point {
            let pos = end_points[this_idx].pos;
            let next_idx =
                kdtree.find_closest_point(pos, |idx| idx != first_point_idx && (idx ^ this_idx) > 1);
            if next_idx == NPOS {
                continue;
            }
            end_points[this_idx].edge_candidate = next_idx;
            end_points[this_idx].distance_out = (end_points[next_idx].pos - end_points[this_idx].pos).norm();
        }
    }

    let mut queue = MutableHeap::new();
    queue.reserve(end_points.0.len() * 2);
    for i in 0..end_points.0.len() {
        if first_point != i {
            queue.push(&mut end_points, i);
        }
    }

    debug_assert!(num_segments >= 2);
    // Some links stored on the priority queue are invalidated during the
    // calculation and are not updated immediately; such an end point is refreshed
    // and re-inserted, so the number of iterations exceeds `num_segments - 1`.
    // The limit guards against an endless loop.
    let mut num_iter = num_segments * 16;
    let mut num_connections_to_end = num_segments - 1;
    let se = scaled_epsilon();
    while num_iter > 0 {
        num_iter -= 1;
        if queue.is_empty() {
            break;
        }
        let ep1 = queue.top();
        let ep1_other = opposite(ep1);
        // True when ep1 is not the end of its chain but the 2nd point; connecting
        // to a 2nd point means the chain has to be flipped first.
        let chain1_flip = end_points[ep1].chain_id > 0;
        let ep2 = end_points[ep1].edge_candidate;
        if ep2 == NPOS {
            queue.pop(&mut end_points);
            continue;
        }
        let ep2_other = opposite(ep2);
        let chain2_flip = end_points[ep2].chain_id > 0;
        let mut valid = true;
        let mut ep1_chain_id = 0usize;
        let mut ep2_chain_id = 0usize;
        if end_points[ep2].chain_id > 0 && end_points[ep2_other].chain_id > 0 {
            // The other side is already part of the output path.
            valid = false;
        } else {
            let a = end_points[if chain1_flip { ep1 } else { ep1_other }].chain_id;
            let b = end_points[if chain2_flip { ep2 } else { ep2_other }].chain_id;
            ep1_chain_id = chains.equivalent(a);
            ep2_chain_id = chains.equivalent(b);
            if ep1_chain_id == ep2_chain_id && ep1_chain_id != 0 {
                // This edge forms a loop.
                valid = false;
            } else {
                // Verify that `distance_out` still matches the current state of
                // the two end points and their chains: the other chain may have
                // been flipped in the meantime.
                let mut dist = (end_points[ep2].pos - end_points[ep1].pos).norm();
                if chain1_flip {
                    dist += chains.chain_flip_penalty(ep1_chain_id);
                }
                if chain2_flip {
                    dist += chains.chain_flip_penalty(ep2_chain_id);
                }
                if (dist - end_points[ep1].distance_out).abs() > se {
                    // The distance changed because a chain was flipped. Refresh.
                    valid = false;
                }
            }
            if valid && first_point != NPOS {
                // Verify that a chain starting or ending with first_point does not
                // get flipped.
                if chain1_flip {
                    let ch = chains.chains[ep1_chain_id];
                    if ch.begin == first_point || ch.end == first_point {
                        valid = false;
                    }
                }
                if valid && chain2_flip {
                    let ch = chains.chains[ep2_chain_id];
                    if ch.begin == first_point || ch.end == first_point {
                        valid = false;
                    }
                }
            }
        }

        if valid {
            queue.pop(&mut end_points);
            let hi = end_points[ep2].heap_idx;
            queue.remove(&mut end_points, hi);
            end_points[ep1].edge_candidate = NPOS;
            if chain1_flip {
                let mut c = chains.chains[ep1_chain_id];
                chain_flip(&mut c, &mut end_points);
                chains.chains[ep1_chain_id] = c;
            }
            if chain2_flip {
                let mut c = chains.chains[ep2_chain_id];
                chain_flip(&mut c, &mut end_points);
                chains.chains[ep2_chain_id] = c;
            }
            let chain1 = if ep1_chain_id == 0 {
                None
            } else {
                Some(chains.chains[ep1_chain_id])
            };
            let chain2 = if ep2_chain_id == 0 {
                None
            } else {
                Some(chains.chains[ep2_chain_id])
            };
            let chain_id = chains.merge(ep1_chain_id, ep2_chain_id);
            let mut chain_dst = Chain::empty();
            chain_dst.begin = match chain1 {
                None => ep1_other,
                Some(c) => {
                    if c.begin == ep1 {
                        c.end
                    } else {
                        c.begin
                    }
                }
            };
            chain_dst.end = match chain2 {
                None => ep2_other,
                Some(c) => {
                    if c.begin == ep2 {
                        c.end
                    } else {
                        c.begin
                    }
                }
            };
            let link = (end_points[ep2].pos - end_points[ep1].pos).norm();
            let link_flipped = (end_points[ep2_other].pos - end_points[ep1_other].pos).norm();
            chain_dst.cost = chain1.map_or(0.0, |c| c.cost) + chain2.map_or(0.0, |c| c.cost) + link;
            chain_dst.cost_flipped = chain1.map_or(0.0, |c| c.cost_flipped)
                + chain2.map_or(0.0, |c| c.cost_flipped)
                + link_flipped;
            chain_dst.num_segments =
                chain1.map_or(1, |c| c.num_segments) + chain2.map_or(1, |c| c.num_segments);
            chain_dst.equivalent_with = chain_id;
            chains.chains[chain_id] = chain_dst;
            let chain = chain_dst;

            if chain.begin != ep1_other && !end_points[ep1_other].heap_idx_invalid() {
                let hi = end_points[ep1_other].heap_idx;
                queue.remove(&mut end_points, hi);
            }
            if chain.end != ep2_other && !end_points[ep2_other].heap_idx_invalid() {
                let hi = end_points[ep2_other].heap_idx;
                queue.remove(&mut end_points, hi);
            }
            end_points[ep1].edge_out = ep2;
            end_points[ep2].edge_out = ep1;
            end_points[ep1].chain_id = chain_id;
            end_points[ep2].chain_id = chain_id;
            end_points[ep1_other].chain_id = chain_id;
            end_points[ep2_other].chain_id = chain_id;
            if chain.begin != first_point {
                end_points[chain.begin].chain_id = 0;
            }
            if chain.end != first_point {
                end_points[chain.end].chain_id = 0;
            }

            num_connections_to_end -= 1;
            if num_connections_to_end == 0 {
                // Last iteration: one or two end points remain to be connected.
                if first_point == NPOS {
                    loop {
                        if queue.is_empty() {
                            break;
                        }
                        first_point = queue.top();
                        queue.pop(&mut end_points);
                        if end_points[first_point].edge_out == NPOS {
                            break;
                        }
                    }
                }
                loop {
                    if queue.is_empty() {
                        break;
                    }
                    last_point = queue.top();
                    queue.pop(&mut end_points);
                    if end_points[last_point].edge_out == NPOS {
                        break;
                    }
                }
                break;
            } else {
                // Update the end points of the flipped segments.
                let b_opp = opposite(chain.begin);
                let e_opp = opposite(chain.end);
                update_end_point_in_queue(
                    &mut queue,
                    &kdtree,
                    &mut chains,
                    &mut end_points,
                    b_opp,
                    first_point_idx,
                    first_point,
                );
                update_end_point_in_queue(
                    &mut queue,
                    &kdtree,
                    &mut chains,
                    &mut end_points,
                    e_opp,
                    first_point_idx,
                    first_point,
                );
                if chain1_flip {
                    update_end_point_in_queue(
                        &mut queue,
                        &kdtree,
                        &mut chains,
                        &mut end_points,
                        chain.begin,
                        first_point_idx,
                        first_point,
                    );
                }
                if chain2_flip {
                    update_end_point_in_queue(
                        &mut queue,
                        &kdtree,
                        &mut chains,
                        &mut end_points,
                        chain.end,
                        first_point_idx,
                        first_point,
                    );
                }
            }
        } else {
            // This edge forms a loop. Update end_point1 and try another one.
            update_end_point_in_queue(
                &mut queue,
                &kdtree,
                &mut chains,
                &mut end_points,
                ep1,
                first_point_idx,
                first_point,
            );
        }
    }

    // Now interconnect pairs of segments into a chain.
    if first_point == NPOS {
        // Defensive: the iteration budget ran out before the tour was closed.
        return (0..num_segments).map(|i| (i, false)).collect();
    }
    out.reserve(num_segments);
    let mut failed = false;
    let mut cursor = first_point;
    while cursor != NPOS && out.len() < num_segments {
        let segment_id = cursor >> 1;
        let reverse = (cursor & 1) != 0;
        let second_point = opposite(cursor);
        if reverse_could_fail && reverse && !could_reverse_func(segment_id) {
            failed = true;
            break;
        }
        out.push((segment_id, reverse));
        cursor = end_points[second_point].edge_out;
    }
    if reverse_could_fail {
        if failed && start_near.is_none() && last_point != NPOS {
            out.clear();
            failed = false;
            let mut cursor = last_point;
            while cursor != NPOS && out.len() < num_segments {
                let segment_id = cursor >> 1;
                let reverse = (cursor & 1) != 0;
                let second_point = opposite(cursor);
                if reverse && !could_reverse_func(segment_id) {
                    failed = true;
                    break;
                }
                out.push((segment_id, reverse));
                cursor = end_points[second_point].edge_out;
            }
        }
        if failed {
            let start = if initial_point != NPOS { initial_point } else { 0 };
            out = chain_segments_closest_point(&mut end_points, &kdtree, &could_reverse_func, start);
        }
    }

    if out.len() != num_segments {
        // The greedy pass could not visit every segment (only reachable when the
        // iteration budget above runs out). Append whatever is missing in input
        // order so that no entity is ever dropped.
        let mut seen = vec![false; num_segments];
        for &(i, _) in &out {
            seen[i] = true;
        }
        for (i, s) in seen.iter().enumerate() {
            if !*s {
                out.push((i, false));
            }
        }
    }
    debug_assert_eq!(out.len(), num_segments);
    out
}

/// `chain_segments_greedy2<PointType, ...>`.
fn chain_segments_greedy2<EPF>(
    end_point_func: EPF,
    num_segments: usize,
    start_near: Option<Point>,
) -> Vec<(usize, bool)>
where
    EPF: Fn(usize, bool) -> Point,
{
    chain_segments_greedy_constrained_reversals2_impl(
        end_point_func,
        |_idx| true,
        num_segments,
        start_near,
        false,
    )
}

/// `chain_segments_greedy_constrained_reversals2<PointType, ...>`.
#[allow(dead_code)]
fn chain_segments_greedy_constrained_reversals2<EPF, CRF>(
    end_point_func: EPF,
    could_reverse_func: CRF,
    num_segments: usize,
    start_near: Option<Point>,
) -> Vec<(usize, bool)>
where
    EPF: Fn(usize, bool) -> Point,
    CRF: Fn(usize) -> bool,
{
    chain_segments_greedy_constrained_reversals2_impl(
        end_point_func,
        could_reverse_func,
        num_segments,
        start_near,
        true,
    )
}

// ===========================================================================
// Public entry points
// ===========================================================================

/// `chain_extrusion_entities(entities, start_near)`.
///
/// Returns `(index, reversed)` pairs. Reversal flags on loops are cleared, since
/// a loop's start point equals its end point.
pub fn chain_extrusion_entities(
    entities: &[ExtrusionEntity],
    start_near: Option<Point>,
) -> Vec<(usize, bool)> {
    let segment_end_point = |idx: usize, first_point: bool| -> Point {
        if first_point {
            entities[idx].first_point()
        } else {
            entities[idx].last_point()
        }
    };
    let could_reverse = |idx: usize| -> bool { entities[idx].is_loop() || entities[idx].can_reverse() };
    let mut out = chain_segments_greedy_constrained_reversals(
        segment_end_point,
        could_reverse,
        entities.len(),
        start_near,
    );
    for segment in &mut out {
        if entities[segment.0].is_loop() {
            // Ignore reversals for loops: the start point equals the end point.
            segment.1 = false;
        }
        debug_assert!(entities[segment.0].can_reverse() || !segment.1);
    }
    out
}

/// `reorder_extrusion_entities(entities, chain)`.
pub fn reorder_extrusion_entities(entities: &mut ExtrusionEntities, chain: &[(usize, bool)]) {
    debug_assert_eq!(entities.len(), chain.len());
    let mut taken: Vec<Option<ExtrusionEntity>> = entities.drain(..).map(Some).collect::<Vec<_>>();
    let mut out: ExtrusionEntities = Vec::with_capacity(taken.len());
    for &(idx, reverse) in chain {
        let Some(mut e) = taken[idx].take() else {
            continue;
        };
        if reverse {
            e.reverse();
        }
        out.push(e);
    }
    // Anything the chain failed to mention (impossible upstream, where the chain
    // is a permutation) is appended rather than dropped.
    for slot in taken.iter_mut() {
        if let Some(e) = slot.take() {
            out.push(e);
        }
    }
    *entities = out;
}

/// `ExtrusionEntity::empty()`.
///
/// Upstream quirk, **not** reproduced: `chain_and_reorder_extrusion_entities`
/// removes empty entities by `static_cast<ExtrusionEntityCollection*>(entity)->empty()`
/// — an unconditional downcast applied to entities that are usually *not*
/// collections, which reads `ExtrusionEntityCollection::m_entities` out of an
/// `ExtrusionPath`. That is undefined behaviour in C++; here the emptiness test
/// dispatches on the actual variant.
fn entity_is_empty(e: &ExtrusionEntity) -> bool {
    match e {
        ExtrusionEntity::Path(p) => p.polyline.points.is_empty(),
        ExtrusionEntity::MultiPath(p) => p.paths.is_empty(),
        ExtrusionEntity::Loop(l) => l.paths.is_empty(),
        ExtrusionEntity::Collection(c) => c.entities.is_empty(),
    }
}

/// `chain_and_reorder_extrusion_entities(entities, start_near)`.
pub fn chain_and_reorder_extrusion_entities(entities: &mut ExtrusionEntities, start_near: Option<Point>) {
    // This function crashes if there are empty elements in `entities`.
    entities.retain(|e| !entity_is_empty(e));
    let chain = chain_extrusion_entities(entities, start_near);
    reorder_extrusion_entities(entities, &chain);
}

/// `chain_extrusion_paths(extrusion_paths, start_near)`.
pub fn chain_extrusion_paths(
    extrusion_paths: &ExtrusionPaths,
    start_near: Option<Point>,
) -> Vec<(usize, bool)> {
    let segment_end_point = |idx: usize, first_point: bool| -> Point {
        if first_point {
            extrusion_paths[idx].first_point()
        } else {
            extrusion_paths[idx].last_point()
        }
    };
    chain_segments_greedy(segment_end_point, extrusion_paths.len(), start_near)
}

/// `reorder_extrusion_paths(extrusion_paths, chain)`.
pub fn reorder_extrusion_paths(extrusion_paths: &mut ExtrusionPaths, chain: &[(usize, bool)]) {
    debug_assert_eq!(extrusion_paths.len(), chain.len());
    if extrusion_paths.is_empty() {
        return;
    }
    let mut taken: Vec<Option<_>> = extrusion_paths.drain(..).map(Some).collect();
    let mut out: ExtrusionPaths = Vec::with_capacity(taken.len());
    for &(idx, reverse) in chain {
        let Some(mut p) = taken[idx].take() else {
            continue;
        };
        if reverse {
            p.reverse();
        }
        out.push(p);
    }
    for slot in taken.iter_mut() {
        if let Some(p) = slot.take() {
            out.push(p);
        }
    }
    *extrusion_paths = out;
}

/// `chain_and_reorder_extrusion_paths(extrusion_paths, start_near)`.
pub fn chain_and_reorder_extrusion_paths(extrusion_paths: &mut ExtrusionPaths, start_near: Option<Point>) {
    let chain = chain_extrusion_paths(extrusion_paths, start_near);
    reorder_extrusion_paths(extrusion_paths, &chain);
}

/// `chain_points(points, start_near)`: the visiting order of a set of points.
pub fn chain_points(points: &Points, start_near: Option<Point>) -> Vec<usize> {
    let segment_end_point = |idx: usize, _first_point: bool| -> Point { points[idx] };
    let ordered = chain_segments_greedy(segment_end_point, points.len(), start_near);
    ordered.into_iter().map(|(i, _)| i).collect()
}

/// `chain_expolygons(input_exploy)`: chain by the centers of the bounding boxes.
pub fn chain_expolygons(input_expolys: &ExPolygons) -> Vec<usize> {
    let mut points = Points::with_capacity(input_expolys.len());
    for expoly in input_expolys {
        let bbox = get_extents_expolygons(std::slice::from_ref(expoly));
        points.push(bbox.center());
    }
    chain_points(&points, None)
}

/// `reorder_by_shortest_traverse<T>(polylines_out)` for `Polylines`.
pub fn reorder_polylines_by_shortest_traverse(polylines_out: &mut Polylines) {
    let start_point: Points = polylines_out.iter().map(|c| c.points[0]).collect();
    let order = chain_points(&start_point, None);
    let mut tmp: Vec<Option<Polyline>> = polylines_out.drain(..).map(Some).collect();
    for i in order {
        if let Some(pl) = tmp[i].take() {
            polylines_out.push(pl);
        }
    }
    for slot in tmp.iter_mut() {
        if let Some(pl) = slot.take() {
            polylines_out.push(pl);
        }
    }
}

/// `reorder_by_shortest_traverse<T>(polylines_out)` for `Polygons`.
pub fn reorder_polygons_by_shortest_traverse(polygons_out: &mut Polygons) {
    let start_point: Points = polygons_out.iter().map(|c| c.points[0]).collect();
    let order = chain_points(&start_point, None);
    let mut tmp: Vec<Option<_>> = polygons_out.drain(..).map(Some).collect();
    for i in order {
        if let Some(pl) = tmp[i].take() {
            polygons_out.push(pl);
        }
    }
    for slot in tmp.iter_mut() {
        if let Some(pl) = slot.take() {
            polygons_out.push(pl);
        }
    }
}

/// `chain_path_items<T>(points, items)` / `chain_clipper_polynodes(points, items)`.
///
/// Upstream is templated on the container; the ClipperLib specialisation just
/// permutes a `PolyNodes` vector, so this port returns the *permutation* and lets
/// `clipper_utils` apply it to whatever node representation it holds.
pub fn chain_clipper_polynodes(points: &Points) -> Vec<usize> {
    let segment_end_point = |idx: usize, _first_point: bool| -> Point { points[idx] };
    let ordered = chain_segments_greedy(segment_end_point, points.len(), None);
    ordered.into_iter().map(|(i, _)| i).collect()
}

/// The index-level core of `chain_print_object_instances(print_objects, start_near)`.
///
/// TODO(next wave): the `Print` / `PrintObject` wrappers need `PrintInstance`,
/// which lands with `Print.{hpp,cpp}`. Feed this the per-instance reference points
/// (`object.instances()[j].shift`) and apply the returned order.
pub fn chain_instance_reference_points(
    object_reference_points: &Points,
    start_near: Option<Point>,
) -> Vec<usize> {
    let segment_end_point = |idx: usize, _first_point: bool| -> Point { object_reference_points[idx] };
    let ordered = chain_segments_greedy(segment_end_point, object_reference_points.len(), start_near);
    ordered.into_iter().map(|(i, _)| i).collect()
}

// ===========================================================================
// Two-exchange reordering with segment flipping
// ===========================================================================

/// `struct FlipEdge`.
#[derive(Clone, Copy, Debug)]
struct FlipEdge {
    p1: Vec2d,
    p2: Vec2d,
    source_index: usize,
}

impl FlipEdge {
    fn flip(&mut self) {
        std::mem::swap(&mut self.p1, &mut self.p2);
    }
}

/// `struct ConnectionCost`.
#[derive(Clone, Copy, Debug, Default)]
struct ConnectionCost {
    cost: f64,
    cost_flipped: f64,
}

impl std::ops::Sub for ConnectionCost {
    type Output = ConnectionCost;
    fn sub(self, rhs: ConnectionCost) -> ConnectionCost {
        ConnectionCost {
            cost: self.cost - rhs.cost,
            cost_flipped: self.cost_flipped - rhs.cost_flipped,
        }
    }
}

/// `minimum_crossover_cost(edges, span1, cost1, span2, cost2, span3, cost3, cost_current)`.
///
/// Enumerates the 3 span permutations x 2^6 reverse/flip combinations and returns
/// `(best cost, encoded flip)`; the encoding is `i | (permutation << 6)` exactly
/// as upstream, so [`do_crossover`] can decode it.
fn minimum_crossover_cost(
    edges: &[FlipEdge],
    span1: (usize, usize),
    cost1: ConnectionCost,
    span2: (usize, usize),
    cost2: ConnectionCost,
    span3: (usize, usize),
    cost3: ConnectionCost,
    cost_current: f64,
) -> (f64, usize) {
    let first_point = |span: (usize, usize), flipped: bool| -> Vec2d {
        if flipped {
            edges[span.0].p2
        } else {
            edges[span.0].p1
        }
    };
    let last_point = |span: (usize, usize), flipped: bool| -> Vec2d {
        if flipped {
            edges[span.1 - 1].p1
        } else {
            edges[span.1 - 1].p2
        }
    };
    let point = |span: (usize, usize), start: bool, flipped: bool| -> Vec2d {
        if start {
            first_point(span, flipped)
        } else {
            last_point(span, flipped)
        }
    };
    let cost = |acost: ConnectionCost, flipped: bool| -> f64 {
        if flipped {
            acost.cost_flipped
        } else {
            acost.cost
        }
    };
    // Ignore reversed single-segment spans.
    let simple_span_ignore =
        |span: (usize, usize), reversed: bool| -> bool { span.0 + 1 == span.1 && reversed };

    let connection_cost = |s1: (usize, usize),
                           c1: ConnectionCost,
                           r1: bool,
                           f1: bool,
                           s2: (usize, usize),
                           c2: ConnectionCost,
                           r2: bool,
                           f2: bool,
                           s3: (usize, usize),
                           c3: ConnectionCost,
                           r3: bool,
                           f3: bool|
     -> f64 {
        if simple_span_ignore(s1, r1) || simple_span_ignore(s2, r2) || simple_span_ignore(s3, r3) {
            f64::MAX
        } else {
            cost(c1, f1)
                + cost(c2, f2)
                + cost(c3, f3)
                + (point(s2, !r2, f2) - point(s1, r1, f1)).norm()
                + (point(s3, !r3, f3) - point(s2, r2, f2)).norm()
        }
    };

    let mut cost_min = cost_current;
    let mut flip_min = 0usize; // no flip, no improvement
    for i in 0..(1usize << 6) {
        let b = |k: usize| (i & (1 << k)) != 0;
        // From the three combinations of 1,2,3 ordering, the other three are
        // reversals of the first three.
        let c1 = if i == 0 {
            cost_current
        } else {
            connection_cost(
                span1,
                cost1,
                b(0),
                b(1),
                span2,
                cost2,
                b(2),
                b(3),
                span3,
                cost3,
                b(4),
                b(5),
            )
        };
        let c2 = connection_cost(
            span1,
            cost1,
            b(0),
            b(1),
            span3,
            cost3,
            b(2),
            b(3),
            span2,
            cost2,
            b(4),
            b(5),
        );
        let c3 = connection_cost(
            span2,
            cost2,
            b(0),
            b(1),
            span1,
            cost1,
            b(2),
            b(3),
            span3,
            cost3,
            b(4),
            b(5),
        );
        if c1 < cost_min {
            cost_min = c1;
            flip_min = i;
        }
        if c2 < cost_min {
            cost_min = c2;
            flip_min = i + (1 << 6);
        }
        if c3 < cost_min {
            cost_min = c3;
            flip_min = i + (2 << 6);
        }
    }
    (cost_min, flip_min)
}

/// `do_crossover(edges_in, edges_out, span1, span2, span3, i)`.
fn do_crossover(
    edges_in: &[FlipEdge],
    edges_out: &mut [FlipEdge],
    span1: (usize, usize),
    span2: (usize, usize),
    span3: (usize, usize),
    i: usize,
) {
    debug_assert_eq!(edges_in.len(), edges_out.len());
    fn do_it(edges_in: &[FlipEdge], edges_out: &mut [FlipEdge], spans: [((usize, usize), bool, bool); 3]) {
        let mut w = 0usize;
        for (span, reversed, flipped) in spans {
            debug_assert!(span.0 < span.1);
            let start = w;
            if reversed {
                for (k, e) in edges_in[span.0..span.1].iter().rev().enumerate() {
                    edges_out[w + k] = *e;
                }
            } else {
                edges_out[w..w + (span.1 - span.0)].copy_from_slice(&edges_in[span.0..span.1]);
            }
            w += span.1 - span.0;
            if reversed != flipped {
                for e in edges_out.iter_mut().take(w).skip(start) {
                    e.flip();
                }
            }
        }
    }
    let b = |k: usize| (i & (1 << k)) != 0;
    match i >> 6 {
        0 => do_it(
            edges_in,
            edges_out,
            [(span1, b(0), b(1)), (span2, b(2), b(3)), (span3, b(4), b(5))],
        ),
        1 => do_it(
            edges_in,
            edges_out,
            [(span1, b(0), b(1)), (span3, b(2), b(3)), (span2, b(4), b(5))],
        ),
        _ => {
            debug_assert_eq!(i >> 6, 2);
            do_it(
                edges_in,
                edges_out,
                [(span2, b(0), b(1)), (span1, b(2), b(3)), (span3, b(4), b(5))],
            )
        }
    }
}

/// `reorder_by_two_exchanges_with_segment_flipping(edges)`.
///
/// Worst-case O(min(n, 100) * (n log n + n^2)).
#[allow(clippy::needless_range_loop)]
fn reorder_by_two_exchanges_with_segment_flipping(edges: &mut Vec<FlipEdge>) {
    if edges.len() < 2 {
        return;
    }

    let mut connections: Vec<ConnectionCost> = vec![ConnectionCost::default(); edges.len()];
    let mut edges_tmp: Vec<FlipEdge> = edges.clone();
    let mut connection_lengths: Vec<(f64, usize)> = vec![(0.0, 0); edges.len() - 1];
    let mut connection_tried: Vec<bool> = vec![false; edges.len()];
    let max_iterations = edges.len().min(100);
    for _iter in 0..max_iterations {
        // Initialize connection costs and connection lengths.
        for i in 1..edges.len() {
            let e1 = edges[i - 1];
            let e2 = edges[i];
            let mut c = connections[i - 1];
            let l = (e2.p1 - e1.p2).norm();
            c.cost += l;
            c.cost_flipped += (e2.p2 - e1.p1).norm();
            connections[i] = c;
            connection_lengths[i - 1] = (l, i);
        }
        connection_lengths.sort_by(|l, r| r.0.partial_cmp(&l.0).unwrap_or(std::cmp::Ordering::Equal));
        connection_tried.iter_mut().for_each(|t| *t = false);
        let mut crossover1_pos_final = NPOS;
        let mut crossover2_pos_final = NPOS;
        let mut crossover_flip_final = 0usize;
        let total_cost = connections[connections.len() - 1].cost;
        for &(_len, longest_connection_idx) in connection_lengths.iter() {
            connection_tried[longest_connection_idx] = true;
            // Find the second crossover connection with the lowest total cost.
            let mut crossover_pos_min = NPOS;
            let mut crossover_cost_min = total_cost;
            let mut crossover_flip_min = 0usize;
            for j in 1..connections.len() {
                if !connection_tried[j] {
                    let mut a = j;
                    let mut b = longest_connection_idx;
                    if a > b {
                        std::mem::swap(&mut a, &mut b);
                    }
                    let last = connections[connections.len() - 1];
                    let (cost, flip) = minimum_crossover_cost(
                        edges,
                        (0, a),
                        connections[a - 1],
                        (a, b),
                        connections[b - 1] - connections[a],
                        (b, edges.len()),
                        last - connections[b],
                        total_cost,
                    );
                    if flip > 0 && cost < crossover_cost_min {
                        crossover_pos_min = j;
                        crossover_cost_min = cost;
                        crossover_flip_min = flip;
                    }
                }
            }
            if crossover_cost_min < total_cost {
                crossover1_pos_final = longest_connection_idx;
                crossover2_pos_final = crossover_pos_min;
                crossover_flip_final = crossover_flip_min;
                break;
            }
        }
        if crossover_flip_final > 0 {
            if crossover1_pos_final > crossover2_pos_final {
                std::mem::swap(&mut crossover1_pos_final, &mut crossover2_pos_final);
            }
            let n = edges.len();
            do_crossover(
                edges,
                &mut edges_tmp,
                (0, crossover1_pos_final),
                (crossover1_pos_final, crossover2_pos_final),
                (crossover2_pos_final, n),
                crossover_flip_final,
            );
            std::mem::swap(edges, &mut edges_tmp);
        } else {
            // No valid pair of crossover positions improves the total cost.
            break;
        }
    }
}

/// `improve_ordering_by_two_exchanges_with_segment_flipping(polylines, fixed_start)`.
///
/// Flips runs of polylines to lower the total length of the connecting travels.
/// Used by the infill generator when the infill is not connected with perimeter
/// lines, and to order the brim lines.
fn improve_ordering_by_two_exchanges_with_segment_flipping(polylines: &mut Polylines) {
    let mut edges: Vec<FlipEdge> = Vec::with_capacity(polylines.len());
    for (i, pl) in polylines.iter().enumerate() {
        edges.push(FlipEdge {
            p1: pl.points[0].cast::<f64>(),
            p2: pl.points[polylines[i].points.len() - 1].cast::<f64>(),
            source_index: i,
        });
    }
    reorder_by_two_exchanges_with_segment_flipping(&mut edges);

    let mut taken: Vec<Option<Polyline>> = polylines.drain(..).map(Some).collect();
    let mut out: Polylines = Vec::with_capacity(taken.len());
    for edge in &edges {
        let Some(mut pl) = taken[edge.source_index].take() else {
            continue;
        };
        if edge.p2 == pl.points[0].cast::<f64>() {
            // The polyline is flipped.
            pl.reverse();
        }
        out.push(pl);
    }
    for slot in taken.iter_mut() {
        if let Some(pl) = slot.take() {
            out.push(pl);
        }
    }
    *polylines = out;
}

/// `chain_polylines(Polylines &&polylines, const Point *start_near)`: used to
/// optimise the order of infill lines and brim lines.
pub fn chain_polylines(polylines: Polylines, start_near: Option<Point>) -> Polylines {
    let mut out: Polylines = Polylines::new();
    if !polylines.is_empty() {
        let segment_end_point = |idx: usize, first_point: bool| -> Point {
            if first_point {
                polylines[idx].points[0]
            } else {
                *polylines[idx].points.last().unwrap()
            }
        };
        let ordered = chain_segments_greedy2(segment_end_point, polylines.len(), start_near);
        out.reserve(polylines.len());
        let mut taken: Vec<Option<Polyline>> = polylines.into_iter().map(Some).collect();
        for (idx, reversed) in ordered {
            let Some(mut pl) = taken[idx].take() else {
                continue;
            };
            if reversed {
                pl.reverse();
            }
            out.push(pl);
        }
        for slot in taken.iter_mut() {
            if let Some(pl) = slot.take() {
                out.push(pl);
            }
        }
        if out.len() > 1 && start_near.is_none() {
            improve_ordering_by_two_exchanges_with_segment_flipping(&mut out);
        }
    }
    out
}

// ===========================================================================
// chain_lines
// ===========================================================================

/// `chain_lines(lines, point_distance_epsilon)`: chain lines into polylines,
/// joining ends that are closer than `point_distance_epsilon`.
///
/// Upstream uses `ClosestPointInRadiusLookup` with `erase()`. `point.rs`'s port of
/// that class has no `erase`, so the lookup is re-implemented here as a grid of
/// live end points with tombstones, with the same bucket geometry and the same
/// strict `<` tie-break.
pub fn chain_lines(lines: &[Line], point_distance_epsilon: f64) -> Polylines {
    /// One end of a line: `(line index, is_start)`.
    #[derive(Clone, Copy, PartialEq, Eq)]
    struct LineEnd {
        line: usize,
        start: bool,
    }

    let eps = point_distance_epsilon.max(1.0) as CoordT;
    let grid_res: CoordT = 2 * eps + 4;
    let mut grid_log2 = 0u32;
    while (1i64 << grid_log2) < grid_res {
        grid_log2 += 1;
    }

    let point_of = |le: LineEnd| -> Point {
        if le.start {
            lines[le.line].a
        } else {
            lines[le.line].b
        }
    };
    let other_point_of = |le: LineEnd| -> Point {
        if le.start {
            lines[le.line].b
        } else {
            lines[le.line].a
        }
    };

    let mut map: std::collections::HashMap<(CoordT, CoordT), Vec<LineEnd>> = std::collections::HashMap::new();
    let key_of = |p: Point| -> (CoordT, CoordT) { (p.x >> grid_log2, p.y >> grid_log2) };
    for i in 0..lines.len() {
        for start in [true, false] {
            let le = LineEnd { line: i, start };
            let k = key_of(point_of(le));
            map.entry(k).or_default().push(le);
        }
    }

    let erase = |map: &mut std::collections::HashMap<(CoordT, CoordT), Vec<LineEnd>>, le: LineEnd| {
        let p = point_of(le);
        let k = (p.x >> grid_log2, p.y >> grid_log2);
        if let Some(bucket) = map.get_mut(&k) {
            if let Some(pos) = bucket.iter().position(|&e| e == le) {
                bucket.swap_remove(pos);
            }
        }
    };

    let find = |map: &std::collections::HashMap<(CoordT, CoordT), Vec<LineEnd>>,
                pt: Point|
     -> Option<(LineEnd, f64)> {
        let grid_corner = (
            (pt.x + ((1i64 << grid_log2) >> 1)) >> grid_log2,
            (pt.y + ((1i64 << grid_log2) >> 1)) >> grid_log2,
        );
        let mut best: Option<(LineEnd, f64)> = None;
        for ny in -1..1 {
            for nx in -1..1 {
                if let Some(bucket) = map.get(&(grid_corner.0 + nx, grid_corner.1 + ny)) {
                    for &le in bucket {
                        let d2 = (pt - point_of(le)).cast::<f64>().squared_norm();
                        if best.is_none() || d2 < best.unwrap().1 {
                            best = Some((le, d2));
                        }
                    }
                }
            }
        }
        best
    };

    let mut line_consumed: Vec<bool> = vec![false; lines.len()];
    let point_distance_epsilon2 = point_distance_epsilon * point_distance_epsilon;
    let mut out: Polylines = Polylines::new();
    for (seed_idx, seed) in lines.iter().enumerate() {
        if line_consumed[seed_idx] {
            continue;
        }
        line_consumed[seed_idx] = true;
        erase(
            &mut map,
            LineEnd {
                line: seed_idx,
                start: false,
            },
        );
        erase(
            &mut map,
            LineEnd {
                line: seed_idx,
                start: true,
            },
        );
        let mut pl = Polyline::from_points(vec![seed.a, seed.b]);
        for _round in 0..2 {
            loop {
                let last = *pl.points.last().unwrap();
                let Some((line_end, dist2)) = find(&map, last) else {
                    break;
                };
                if dist2 >= point_distance_epsilon2 {
                    // Cannot extend in this direction.
                    break;
                }
                // Average the last point,
                let ep = point_of(line_end);
                let n = pl.points.len();
                pl.points[n - 1] = Point::new(
                    (0.5 * (last.x as f64 + ep.x as f64)) as CoordT,
                    (0.5 * (last.y as f64 + ep.y as f64)) as CoordT,
                );
                // and extend with the new line segment.
                pl.points.push(other_point_of(line_end));
                erase(&mut map, line_end);
                erase(
                    &mut map,
                    LineEnd {
                        line: line_end.line,
                        start: !line_end.start,
                    },
                );
                line_consumed[line_end.line] = true;
            }
            // Reverse and try the other direction.
            pl.reverse();
        }
        out.push(pl);
    }
    out
}

/// Convenience: `EPSILON` re-exported so callers reading the KD-tree quirk note
/// do not have to hunt for it.
#[allow(dead_code)]
const KDTREE_DESCENT_EPSILON: f64 = EPSILON;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::extrusion_entity::{ExtrusionPath, ExtrusionPaths};
    use crate::extrusion_role::ExtrusionRole;

    fn sp(x: f64, y: f64) -> Point {
        Point::new_scale(x, y)
    }

    fn pl(pts: &[(f64, f64)]) -> Polyline {
        Polyline::from_points(pts.iter().map(|&(x, y)| sp(x, y)).collect())
    }

    #[test]
    fn chain_points_visits_a_line_of_points_in_order() {
        // Five points on a line, 10 mm apart, shuffled. Starting near the origin,
        // the optimal (and greedy) order is left to right.
        let points: Points = vec![
            sp(30.0, 0.0),
            sp(0.0, 0.0),
            sp(40.0, 0.0),
            sp(10.0, 0.0),
            sp(20.0, 0.0),
        ];
        let order = chain_points(&points, Some(sp(-5.0, 0.0)));
        assert_eq!(order, vec![1, 3, 4, 0, 2]);
    }

    #[test]
    fn chain_points_is_a_permutation() {
        // Property: chaining never drops or duplicates a point.
        let points: Points = (0..17)
            .map(|i| {
                let a = std::f64::consts::TAU * (i as f64) * 0.37;
                sp(20.0 * a.cos() + i as f64, 20.0 * a.sin() - i as f64)
            })
            .collect();
        let order = chain_points(&points, None);
        assert_eq!(order.len(), points.len());
        let mut sorted = order.clone();
        sorted.sort_unstable();
        sorted.dedup();
        assert_eq!(sorted.len(), points.len());
    }

    #[test]
    fn chain_points_degenerate_sizes() {
        assert!(chain_points(&Points::new(), None).is_empty());
        assert_eq!(chain_points(&vec![sp(1.0, 1.0)], None), vec![0]);
        let two = vec![sp(10.0, 0.0), sp(0.0, 0.0)];
        let order = chain_points(&two, Some(sp(-1.0, 0.0)));
        assert_eq!(order.len(), 2);
        assert_eq!(order[0], 1);
    }

    #[test]
    fn chain_polylines_orders_a_row_of_segments() {
        // Four horizontal 10 mm segments stacked 1 mm apart, shuffled. The optimal
        // tour walks them bottom to top, flipping alternate ones (boustrophedon).
        let src: Polylines = vec![
            pl(&[(0.0, 2.0), (10.0, 2.0)]),
            pl(&[(0.0, 0.0), (10.0, 0.0)]),
            pl(&[(0.0, 3.0), (10.0, 3.0)]),
            pl(&[(0.0, 1.0), (10.0, 1.0)]),
        ];
        let out = chain_polylines(src.clone(), None);
        assert_eq!(out.len(), 4);
        // Every input polyline appears exactly once (in either direction).
        let mut ys: Vec<i64> = out.iter().map(|p| p.points[0].y).collect();
        ys.sort_unstable();
        let mut expect: Vec<i64> = src.iter().map(|p| p.points[0].y).collect();
        expect.sort_unstable();
        assert_eq!(ys, expect);
        // Consecutive segments are joined end to start: the travel between them is
        // at most the 1 mm row spacing plus a hair.
        for w in out.windows(2) {
            let d = (*w[0].points.last().unwrap() - w[1].points[0]).norm();
            assert!(d <= crate::libslic3r::scaled(1.5) as f64, "travel {d} too long");
        }
    }

    #[test]
    fn chain_polylines_never_drops_or_duplicates() {
        let src: Polylines = (0..13)
            .map(|i| {
                let y = i as f64 * 0.8;
                pl(&[(0.0, y), (5.0 + (i % 3) as f64, y)])
            })
            .collect();
        let out = chain_polylines(src.clone(), Some(sp(0.0, 0.0)));
        assert_eq!(out.len(), src.len());
        let mut got: Vec<(i64, i64)> = out
            .iter()
            .map(|p| {
                let a = p.points[0];
                let b = *p.points.last().unwrap();
                if (a.x, a.y) < (b.x, b.y) {
                    (a.y, b.x)
                } else {
                    (b.y, a.x)
                }
            })
            .collect();
        let mut want: Vec<(i64, i64)> = src
            .iter()
            .map(|p| (p.points[0].y, p.points.last().unwrap().x))
            .collect();
        got.sort_unstable();
        want.sort_unstable();
        assert_eq!(got, want);
    }

    fn path(pts: &[(f64, f64)]) -> ExtrusionPath {
        let mut p = ExtrusionPath::new(ExtrusionRole::InternalInfill, 0.0, 0.0, 0.0);
        p.polyline = pl(pts);
        p
    }

    #[test]
    fn chain_extrusion_paths_is_a_permutation_and_reorders() {
        let paths: ExtrusionPaths = vec![
            path(&[(0.0, 4.0), (10.0, 4.0)]),
            path(&[(0.0, 0.0), (10.0, 0.0)]),
            path(&[(0.0, 2.0), (10.0, 2.0)]),
        ];
        let chain = chain_extrusion_paths(&paths, Some(sp(-1.0, 0.0)));
        assert_eq!(chain.len(), 3);
        let mut idxs: Vec<usize> = chain.iter().map(|c| c.0).collect();
        idxs.sort_unstable();
        assert_eq!(idxs, vec![0, 1, 2]);
        // Starting near (-1, 0), the first path visited is the one at y = 0.
        assert_eq!(chain[0].0, 1);

        let mut reordered = paths.clone();
        chain_and_reorder_extrusion_paths(&mut reordered, Some(sp(-1.0, 0.0)));
        assert_eq!(reordered.len(), 3);
        assert_eq!(reordered[0].polyline.points[0], sp(0.0, 0.0));
    }

    #[test]
    fn chain_extrusion_entities_never_drops_an_entity() {
        let entities: ExtrusionEntities = (0..9)
            .map(|i| {
                let y = i as f64;
                ExtrusionEntity::Path(path(&[(0.0, y), (6.0, y)]))
            })
            .collect();
        let chain = chain_extrusion_entities(&entities, None);
        assert_eq!(chain.len(), entities.len());
        let mut idxs: Vec<usize> = chain.iter().map(|c| c.0).collect();
        idxs.sort_unstable();
        assert_eq!(idxs, (0..entities.len()).collect::<Vec<_>>());

        let mut reordered = entities.clone();
        chain_and_reorder_extrusion_entities(&mut reordered, None);
        assert_eq!(reordered.len(), entities.len());
    }

    #[test]
    fn chain_and_reorder_drops_empty_entities() {
        let mut entities: ExtrusionEntities = vec![
            ExtrusionEntity::Path(path(&[(0.0, 0.0), (5.0, 0.0)])),
            ExtrusionEntity::Path(ExtrusionPath::new(ExtrusionRole::InternalInfill, 0.0, 0.0, 0.0)),
            ExtrusionEntity::Path(path(&[(0.0, 2.0), (5.0, 2.0)])),
        ];
        chain_and_reorder_extrusion_entities(&mut entities, None);
        assert_eq!(entities.len(), 2);
    }

    #[test]
    fn chain_lines_joins_touching_segments() {
        // Three collinear 10 mm segments whose ends coincide exactly.
        let lines = vec![
            Line::new(sp(0.0, 0.0), sp(10.0, 0.0)),
            Line::new(sp(20.0, 0.0), sp(30.0, 0.0)),
            Line::new(sp(10.0, 0.0), sp(20.0, 0.0)),
        ];
        let out = chain_lines(&lines, crate::libslic3r::scaled(0.01) as f64);
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].points.len(), 4);
        assert_eq!(out[0].points[0], sp(0.0, 0.0));
        assert_eq!(*out[0].points.last().unwrap(), sp(30.0, 0.0));
    }

    #[test]
    fn chain_lines_keeps_disjoint_segments_apart() {
        let lines = vec![
            Line::new(sp(0.0, 0.0), sp(10.0, 0.0)),
            Line::new(sp(50.0, 0.0), sp(60.0, 0.0)),
        ];
        let out = chain_lines(&lines, crate::libslic3r::scaled(0.01) as f64);
        assert_eq!(out.len(), 2);
    }

    #[test]
    fn chain_expolygons_orders_by_bounding_box_centers() {
        use crate::expolygon::ExPolygon;
        use crate::polygon::Polygon;
        let square = |cx: f64, cy: f64| {
            ExPolygon::from_contour(Polygon::from_points(vec![
                sp(cx - 1.0, cy - 1.0),
                sp(cx + 1.0, cy - 1.0),
                sp(cx + 1.0, cy + 1.0),
                sp(cx - 1.0, cy + 1.0),
            ]))
        };
        let expolys = vec![square(30.0, 0.0), square(0.0, 0.0), square(10.0, 0.0)];
        let order = chain_expolygons(&expolys);
        assert_eq!(order.len(), 3);
        let mut sorted = order.clone();
        sorted.sort_unstable();
        assert_eq!(sorted, vec![0, 1, 2]);
    }

    #[test]
    fn reorder_polylines_by_shortest_traverse_is_a_permutation() {
        let mut polylines: Polylines = vec![
            pl(&[(20.0, 0.0), (25.0, 0.0)]),
            pl(&[(0.0, 0.0), (5.0, 0.0)]),
            pl(&[(10.0, 0.0), (15.0, 0.0)]),
        ];
        reorder_polylines_by_shortest_traverse(&mut polylines);
        assert_eq!(polylines.len(), 3);
        let mut xs: Vec<i64> = polylines.iter().map(|p| p.points[0].x).collect();
        xs.sort_unstable();
        assert_eq!(xs, vec![sp(0.0, 0.0).x, sp(10.0, 0.0).x, sp(20.0, 0.0).x]);
    }

    #[test]
    fn chain_clipper_polynodes_returns_a_permutation() {
        let points: Points = vec![sp(5.0, 5.0), sp(0.0, 0.0), sp(50.0, 50.0), sp(1.0, 1.0)];
        let order = chain_clipper_polynodes(&points);
        assert_eq!(order.len(), 4);
        let mut sorted = order.clone();
        sorted.sort_unstable();
        assert_eq!(sorted, vec![0, 1, 2, 3]);
    }
}
