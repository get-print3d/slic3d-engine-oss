//! Port of libslic3r/MinimumSpanningTree.{hpp,cpp} (OrcaSlicer v2.3.2):
//! Prim's algorithm over a clique of points.
//!
//! # Why it lives under `support/`
//!
//! Upstream the file sits at the root of `libslic3r`, but its only consumer in
//! the whole code base is `Support/TreeSupport.cpp`'s `drop_nodes()`, and
//! `lib.rs` does not pre-declare a `minimum_spanning_tree` module. It is
//! therefore a private-by-convention neighbour of [`super::tree_support`]; if a
//! second consumer ever appears, move it to the crate root unchanged.
//!
//! # Deviation: tie-breaking
//!
//! Upstream keys `smallest_distance` on `const Point*` in a `std::unordered_map`
//! and picks the next vertex with `std::min_element` over it. With two candidates
//! at exactly the same distance the winner depends on the hash table's bucket
//! layout, so upstream's own answer is not reproducible across runs or standard
//! libraries. Here the candidates are scanned in **input-vertex order** with a
//! strict `<`, so the first tie in input order wins. Whenever the distances are
//! distinct — the normal case for tree-support node positions — the tree is
//! identical to upstream's. Pinned by [`tests::ties_are_broken_by_input_order`].
//!
//! The same reasoning applies to [`MinimumSpanningTree::vertices`] and
//! [`MinimumSpanningTree::leaves`], which upstream returns in `unordered_map`
//! order and which are returned here in the order the vertices entered the tree.

use std::collections::HashMap;

use crate::libslic3r::unscale_;
use crate::point::Point;

/// `dot_with_unscale(a, b)`, the file-local helper: the dot product evaluated in
/// millimetres so that it cannot overflow the way a scaled `i64` product would.
#[inline]
fn dot_with_unscale(a: Point, b: Point) -> f64 {
    unscale_(a.x as f64) * unscale_(b.x as f64) + unscale_(a.y as f64) * unscale_(b.y as f64)
}

/// `vsize2_with_unscale(pt)`: the squared length in mm².
#[inline]
fn vsize2_with_unscale(pt: Point) -> f64 {
    dot_with_unscale(pt, pt)
}

/// `Slic3r::MinimumSpanningTree`.
///
/// Upstream stores an `unordered_map<Point, vector<Edge>>` where every `Edge`
/// records `{start, end}` and `adjacent_nodes` maps it to "the end that is not
/// `node`". Both directions of every edge are pushed with `start` set to the
/// owning key, so the mapping is the identity on `end`; the adjacency is stored
/// here directly as the list of neighbouring points, in the same push order.
#[derive(Debug, Clone, Default)]
pub struct MinimumSpanningTree {
    /// The tree's vertices, in the order they were added to the graph.
    vertices: Vec<Point>,
    /// `vertices[index_of[&p]] == p`.
    index_of: HashMap<Point, usize>,
    /// `adjacency[i]` are the neighbours of `vertices[i]`, in push order.
    adjacency: Vec<Vec<Point>>,
}

impl MinimumSpanningTree {
    /// `MinimumSpanningTree(std::vector<Point> vertices)`.
    pub fn new(vertices: &[Point]) -> Self {
        Self::prim(vertices)
    }

    /// `MinimumSpanningTree::adjacent_nodes(Point node)`.
    ///
    /// An empty slice for a point that is not in the tree, matching upstream's
    /// "`find` missed, return the empty vector" path.
    pub fn adjacent_nodes(&self, node: Point) -> &[Point] {
        match self.index_of.get(&node) {
            Some(&i) => &self.adjacency[i],
            None => &[],
        }
    }

    /// `MinimumSpanningTree::leaves()`: the nodes with at most one adjacent edge.
    pub fn leaves(&self) -> Vec<Point> {
        self.vertices
            .iter()
            .zip(self.adjacency.iter())
            .filter(|(_, adj)| adj.len() <= 1)
            .map(|(pt, _)| *pt)
            .collect()
    }

    /// `MinimumSpanningTree::vertices()`.
    pub fn vertices(&self) -> &[Point] {
        &self.vertices
    }

    /// Insert `pt` into the graph if it is not there yet and return its index.
    /// This is upstream's `result[p]`, which default-constructs the edge vector.
    fn touch(&mut self, pt: Point) -> usize {
        if let Some(&i) = self.index_of.get(&pt) {
            return i;
        }
        let i = self.vertices.len();
        self.vertices.push(pt);
        self.adjacency.push(Vec::new());
        self.index_of.insert(pt, i);
        i
    }

    /// `MinimumSpanningTree::prim(std::vector<Point> vertices)`.
    fn prim(vertices: &[Point]) -> Self {
        let mut result = Self::default();
        if vertices.is_empty() {
            // No vertices, so we can't create edges either.
            return result;
        }
        if vertices.len() == 1 {
            // A single point with no edges.
            result.touch(vertices[0]);
            return result;
        }

        // `smallest_distance` / `smallest_distance_to` upstream, keyed by the
        // index into `vertices` rather than by the address of the element.
        // `remaining[i]` is `Some((distance, index_of_the_other_end))` while
        // `vertices[i]` is still a candidate.
        let mut remaining: Vec<Option<(f64, usize)>> = vec![None; vertices.len()];
        for (vertex_index, slot) in remaining.iter_mut().enumerate().skip(1) {
            *slot = Some((vsize2_with_unscale(vertices[vertex_index] - vertices[0]), 0));
        }

        // All of the vertices need to be in the tree at the end. The second
        // guard is not upstream's: upstream loops on `result.size() <
        // vertices_list.size()` alone, which spins forever (and then calls
        // `min_element` on an empty map) if the input holds duplicate points.
        // Every call site feeds it the keys of a map, so duplicates cannot
        // occur; the guard only makes the impossible case terminate.
        while result.vertices.len() < vertices.len() && remaining.iter().any(Option::is_some) {
            // Choose the closest vertex to connect to that is not yet in the
            // tree. Upstream's `min_element` over an `unordered_map`; see the
            // module doc for the tie-breaking deviation.
            let mut closest: Option<(usize, f64, usize)> = None;
            for (i, slot) in remaining.iter().enumerate() {
                if let Some((dist, to)) = *slot {
                    if closest.is_none_or(|(_, best, _)| dist < best) {
                        closest = Some((i, dist, to));
                    }
                }
            }
            let (closest_index, _, other_end_index) = closest.expect("checked by the loop guard");
            let closest_point = vertices[closest_index];
            let other_end = vertices[other_end_index];

            // Add this point to the graph and remove it from the candidates.
            let a = result.touch(closest_point);
            result.adjacency[a].push(other_end);
            let b = result.touch(other_end);
            result.adjacency[b].push(closest_point);
            remaining[closest_index] = None;

            // Update the distances of all points that are not in the graph.
            for (i, slot) in remaining.iter_mut().enumerate() {
                if let Some((old_distance, to)) = slot {
                    let new_distance = vsize2_with_unscale(closest_point - vertices[i]);
                    if new_distance < *old_distance {
                        *old_distance = new_distance;
                        *to = closest_index;
                    }
                }
            }
        }

        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::libslic3r::scaled;

    fn p(x: f64, y: f64) -> Point {
        Point::new(scaled(x), scaled(y))
    }

    #[test]
    fn empty_and_single_vertex() {
        assert!(MinimumSpanningTree::new(&[]).vertices().is_empty());
        let one = MinimumSpanningTree::new(&[p(1., 1.)]);
        assert_eq!(one.vertices(), &[p(1., 1.)]);
        assert!(one.adjacent_nodes(p(1., 1.)).is_empty());
        assert_eq!(one.leaves(), vec![p(1., 1.)]);
    }

    /// A path 0 - 1 - 2 - 3: every consecutive pair is 1 mm apart, the diagonal
    /// jumps are longer, so the MST is the chain.
    #[test]
    fn collinear_points_span_as_a_chain() {
        let pts = [p(0., 0.), p(1., 0.), p(2., 0.), p(3., 0.)];
        let mst = MinimumSpanningTree::new(&pts);
        assert_eq!(mst.vertices().len(), 4);
        assert_eq!(mst.adjacent_nodes(pts[0]), &[pts[1]]);
        assert_eq!(mst.adjacent_nodes(pts[3]), &[pts[2]]);
        assert_eq!(mst.adjacent_nodes(pts[1]).len(), 2);
        assert_eq!(mst.adjacent_nodes(pts[2]).len(), 2);
        let mut leaves = mst.leaves();
        leaves.sort_by_key(|q| q.x);
        assert_eq!(leaves, vec![pts[0], pts[3]]);
        // n - 1 edges, stored twice.
        let total: usize = pts.iter().map(|q| mst.adjacent_nodes(*q).len()).sum();
        assert_eq!(total, 2 * (pts.len() - 1));
    }

    /// Deviation pin: the two candidates are exactly equidistant from the seed,
    /// so upstream's answer depends on its hash buckets. Here the earlier input
    /// index wins, which makes the whole tree deterministic.
    #[test]
    fn ties_are_broken_by_input_order() {
        // Seed at the origin; (1,0) and (-1,0) are both 1 mm away.
        let pts = [p(0., 0.), p(1., 0.), p(-1., 0.)];
        let mst = MinimumSpanningTree::new(&pts);
        // The first vertex added is the tie winner, i.e. the lower index.
        assert_eq!(mst.vertices()[0], pts[1]);
        // Both ends still hang off the seed: it is the star's centre.
        assert_eq!(mst.adjacent_nodes(pts[0]).len(), 2);
        assert_eq!(mst.adjacent_nodes(pts[1]), &[pts[0]]);
        assert_eq!(mst.adjacent_nodes(pts[2]), &[pts[0]]);
    }

    /// Two tight clusters far apart: the MST must use exactly one bridge edge.
    #[test]
    fn two_clusters_are_joined_by_a_single_bridge() {
        let pts = [
            p(0., 0.),
            p(0.5, 0.),
            p(0., 0.5),
            p(50., 50.),
            p(50.5, 50.),
            p(50., 50.5),
        ];
        let mst = MinimumSpanningTree::new(&pts);
        assert_eq!(mst.vertices().len(), 6);
        let total: usize = pts.iter().map(|q| mst.adjacent_nodes(*q).len()).sum();
        assert_eq!(total, 2 * (pts.len() - 1));
        // Exactly one edge crosses the gap.
        let mut long_edges = 0;
        for q in &pts {
            for n in mst.adjacent_nodes(*q) {
                if (*n - *q).norm() > scaled(10.) as f64 {
                    long_edges += 1;
                }
            }
        }
        assert_eq!(long_edges, 2, "one bridge, stored from both ends");
    }

    #[test]
    fn a_point_outside_the_tree_has_no_neighbours() {
        let mst = MinimumSpanningTree::new(&[p(0., 0.), p(1., 0.)]);
        assert!(mst.adjacent_nodes(p(9., 9.)).is_empty());
    }
}
