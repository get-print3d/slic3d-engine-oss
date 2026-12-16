//! Port of the parts of libslic3r/KDTreeIndirect.hpp that
//! libslic3r/GCode/SeamPlacer.cpp uses, specialised to
//! `KDTreeIndirect<3, float, ...>`: the balanced build, `descent_mask`, `visit`,
//! `find_closest_point` and `find_nearby_points`.
//!
//! Upstream has no Rust module of its own for `KDTreeIndirect.hpp`; the 2D / f64
//! instantiation `ShortestPath.cpp` needs already lives inside
//! [`crate::shortest_path`], so the 3D / f32 instantiation lives here for the
//! same reason. When `KDTreeIndirect.hpp` gets a module of its own, both should
//! move into it.

use crate::libslic3r::EPSILON;
use crate::point::Vec3f;

/// `std::numeric_limits<size_t>::max()`, used for `KDTreeIndirect::npos`.
pub const NPOS: usize = usize::MAX;

/// `VisitorReturnMask`.
const CONTINUE_LEFT: u32 = 1;
const CONTINUE_RIGHT: u32 = 2;
const STOP: u32 = 4;

/// `next_highest_power_of_2` from `Utils.hpp`.
fn next_highest_power_of_2(v: usize) -> usize {
    if v == 0 {
        1
    } else {
        v.next_power_of_two()
    }
}

/// `KDTreeIndirect<3, float, SeamCandidateCoordinateFunctor>` over an owned
/// coordinate array.
#[derive(Debug, Clone, Default)]
pub struct KdTree3f {
    nodes: Vec<usize>,
    coords: Vec<Vec3f>,
}

impl KdTree3f {
    pub const NUM_DIMENSIONS: usize = 3;

    /// `KDTreeIndirect::coordinate(idx, dimension)`.
    #[inline]
    pub fn coordinate(&self, idx: usize, dimension: usize) -> f32 {
        self.coords[idx][dimension]
    }

    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }

    /// `KDTreeIndirect(coordinate, num_indices)`.
    pub fn build(coords: Vec<Vec3f>) -> Self {
        let n = coords.len();
        let mut tree = KdTree3f {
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
        if next_dimension == Self::NUM_DIMENSIONS {
            next_dimension = 0;
        }
        if center > left {
            self.build_recursive(input, node * 2 + 1, next_dimension, left, center - 1);
        }
        self.build_recursive(input, node * 2 + 2, next_dimension, center + 1, right);
    }

    /// `KDTreeIndirect::partition_input`: QuickSelect with a median-of-three
    /// pivot, reproduced statement for statement, including the
    /// `right <= left + 2` early break and the `right = i - 1` update (upstream
    /// leaves that alone even though `i` can be `left`, in which case the
    /// `size_t` subtraction wraps; the `while left < right` guard then ends the
    /// loop, so the wrap is benign - `saturating_sub` reproduces the resulting
    /// behaviour without panicking).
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
                // Skip left points that are already at correct positions. The
                // search will certainly stop at (right - 1), which holds the pivot.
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

    /// `KDTreeIndirect::descent_mask(point_coord, search_radius, idx, dimension)`.
    ///
    /// Upstream quirk, preserved: `search_radius` is really a *squared* distance
    /// and the comparison adds the unscaled `EPSILON` (1e-4) to it, mixing an
    /// unscaled epsilon into a squared quantity. The epsilon is a `double` in
    /// C++, so the comparison happens in `double` even for a float tree; that is
    /// reproduced by widening both sides here.
    #[inline]
    fn descent_mask(&self, point_coord: f32, search_radius: f32, idx: usize, dim: usize) -> u32 {
        let dist = point_coord - self.coordinate(idx, dim);
        if f64::from(dist * dist) < f64::from(search_radius) + EPSILON {
            // The plane intersects the hypersphere centered at point_coord.
            CONTINUE_LEFT | CONTINUE_RIGHT
        } else if dist > 0.0 {
            CONTINUE_RIGHT
        } else {
            CONTINUE_LEFT
        }
    }

    /// `KDTreeIndirect::visit(visitor)`.
    fn visit<S, V>(&self, node: usize, dimension: usize, visitor: &mut V, state: &mut S)
    where
        V: FnMut(usize, usize, &mut S) -> u32,
    {
        if self.nodes.is_empty() || node >= self.nodes.len() || self.nodes[node] == NPOS {
            return;
        }
        let left = node * 2 + 1;
        let right = left + 1;
        let mask = visitor(self.nodes[node], dimension, state);
        if (mask & STOP) == 0 {
            let next_dimension = if dimension + 1 == Self::NUM_DIMENSIONS {
                0
            } else {
                dimension + 1
            };
            if mask & CONTINUE_LEFT != 0 {
                self.visit(left, next_dimension, visitor, state);
            }
            if mask & CONTINUE_RIGHT != 0 {
                self.visit(right, next_dimension, visitor, state);
            }
        }
    }

    /// `find_closest_point<1>(kdtree, point)`.
    ///
    /// Returns [`NPOS`] for an empty tree.
    pub fn find_closest_point(&self, point: Vec3f) -> usize {
        if self.nodes.is_empty() {
            return NPOS;
        }
        let mut best = (NPOS, f32::MAX);
        self.visit(
            0,
            0,
            &mut |idx, dim, best: &mut (usize, f32)| {
                let mut dist = 0.0f32;
                for i in 0..Self::NUM_DIMENSIONS {
                    let d = point[i] - self.coordinate(idx, i);
                    dist += d * d;
                }
                // `std::lower_bound` over an array of one element: replace when
                // the stored distance is not less than the new one, so ties take
                // the later candidate. Spelled as the negation of `<`, exactly as
                // upstream's comparator is, so NaN behaves identically.
                #[allow(clippy::neg_cmp_op_on_partial_ord)]
                if !(best.1 < dist) {
                    *best = (idx, dist);
                }
                self.descent_mask(point[dim], best.1, idx, dim)
            },
            &mut best,
        );
        best.0
    }

    /// `find_nearby_points(kdtree, center, max_distance)`: the spherical
    /// neighbourhood, in tree traversal order (which is what upstream returns and
    /// what `find_next_seam_in_layer` then depends on for its `[0]` seed).
    pub fn find_nearby_points(&self, center: Vec3f, max_distance: f32) -> Vec<usize> {
        let mut result: Vec<usize> = Vec::new();
        if self.nodes.is_empty() {
            return result;
        }
        let max_distance_squared = max_distance * max_distance;
        self.visit(
            0,
            0,
            &mut |idx, dim, result: &mut Vec<usize>| {
                let mut dist = 0.0f32;
                for i in 0..Self::NUM_DIMENSIONS {
                    let d = center[i] - self.coordinate(idx, i);
                    dist += d * d;
                }
                if dist < max_distance_squared {
                    result.push(idx);
                }
                self.descent_mask(center[dim], max_distance_squared, idx, dim)
            },
            &mut result,
        );
        result
    }
}
