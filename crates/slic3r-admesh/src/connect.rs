//! Port of deps_src/admesh/connect.cpp (OrcaSlicer v2.3.2): the edge hash table
//! (`HashEdge`, `HashTableEdges`), `stl_check_facets_exact`, `stl_check_facets_nearby`,
//! `stl_remove_unconnected_facets`, `stl_fill_holes` and `stl_add_facet`.
//!
//! The hash table is a fixed number of singly linked chains. Upstream allocates the links
//! from a `boost::object_pool` and never frees a matched link (it is only unlinked); here the
//! pool is a `Vec<HashEdge>` addressed by index with [`TAIL`] as the sentinel. Chain order
//! (append at the end of a chain, match against the head first) is preserved because it
//! decides which of several candidate edges gets paired.

use crate::stl::*;

/// Sentinel "next" index of the shared tail node.
const TAIL: u32 = u32::MAX;

/// `HashEdge`: key (six `uint32_t`: the two sorted end points as float bits, or as grid
/// cell coordinates for the nearby check), owning facet, edge index (`+3` when stored
/// backwards) and the chain link.
#[derive(Clone, Copy, Debug, Default)]
struct HashEdge {
    key: [u32; 6],
    /// Index of a facet owning this edge.
    facet_number: i32,
    /// Index of this edge inside the facet with an index of facet_number.
    /// If this edge is stored backwards, which_edge is increased by 3.
    which_edge: i32,
    next: u32,
}

/// `vertex_lower`: lexicographic float comparison.
#[inline]
fn vertex_lower(a: &Vertex, b: &Vertex) -> bool {
    if a.x != b.x {
        a.x < b.x
    } else if a.y != b.y {
        a.y < b.y
    } else {
        a.z < b.z
    }
}

impl HashEdge {
    fn new(facet_number: i32, which_edge: i32) -> Self {
        HashEdge {
            key: [0; 6],
            facet_number,
            which_edge,
            next: TAIL,
        }
    }

    /// `HashEdge::hash(M)` with `uint32_t` wrap-around.
    #[inline]
    fn hash(&self, m: i32) -> usize {
        let k = &self.key;
        let a = (k[0] / 11).wrapping_add(k[1] / 7).wrapping_add(k[2] / 3);
        let b = (k[3] / 11).wrapping_add(k[4] / 7).wrapping_add(k[5] / 3);
        ((a ^ b) % (m as u32)) as usize
    }

    /// `load_exact`: also folds the edge's max-norm length into `stats.shortest_edge`.
    fn load_exact(&mut self, stl: &mut StlFile, a: &Vertex, b: &Vertex) {
        {
            let diff = (*a - *b).cwise_abs();
            let max_diff = diff.max_coeff_admesh();
            // std::min(max_diff, stl->stats.shortest_edge)
            stl.stats.shortest_edge = if stl.stats.shortest_edge < max_diff {
                stl.stats.shortest_edge
            } else {
                max_diff
            };
        }
        // Ensure identical vertex ordering of equal edges. This method is numerically robust.
        let (a, b) = if vertex_lower(a, b) {
            (a, b)
        } else {
            // This edge is loaded backwards.
            self.which_edge += 3;
            (b, a)
        };
        self.key = [
            a.x.to_bits(),
            a.y.to_bits(),
            a.z.to_bits(),
            b.x.to_bits(),
            b.y.to_bits(),
            b.z.to_bits(),
        ];
        // Switch negative zeros to positive zeros, so memcmp will consider them to be equal.
        for k in self.key.iter_mut() {
            if *k == 0x8000_0000 {
                *k = 0;
            }
        }
    }

    /// `load_nearby`: keys are the grid cells (spaced by `tolerance`) of the end points.
    /// Returns `false` when both end points land in the same cell.
    fn load_nearby(&mut self, stl: &StlFile, a: &Vertex, b: &Vertex, tolerance: f32) -> bool {
        let cell = |v: &Vertex| -> [i32; 3] {
            let d = *v - stl.stats.min;
            [
                (d.x / tolerance) as i32,
                (d.y / tolerance) as i32,
                (d.z / tolerance) as i32,
            ]
        };
        let vertex1 = cell(a);
        let vertex2 = cell(b);
        if vertex1 == vertex2 {
            // Both vertices hash to the same value
            return false;
        }
        // Ensure identical vertex ordering of edges, which vertices land into equal grid cells.
        let lower = if vertex1[0] != vertex2[0] {
            vertex1[0] < vertex2[0]
        } else if vertex1[1] != vertex2[1] {
            vertex1[1] < vertex2[1]
        } else {
            vertex1[2] < vertex2[2]
        };
        let (p, q) = if lower {
            (vertex1, vertex2)
        } else {
            self.which_edge += 3; // this edge is loaded backwards
            (vertex2, vertex1)
        };
        self.key = [
            p[0] as u32,
            p[1] as u32,
            p[2] as u32,
            q[0] as u32,
            q[1] as u32,
            q[2] as u32,
        ];
        true
    }
}

/// Edges equal for hashing. Edges of different facets are allowed to be matched.
#[inline]
fn edges_equal(a: &HashEdge, b: &HashEdge) -> bool {
    a.facet_number != b.facet_number && a.key == b.key
}

type MatchNeighbors = fn(&mut StlFile, &HashEdge, &HashEdge);

/// `HashTableEdges`.
struct HashTableEdges {
    heads: Vec<u32>,
    pool: Vec<HashEdge>,
    m: i32,
}

impl HashTableEdges {
    fn new(number_of_faces: usize) -> Self {
        let m = hash_size_from_nr_faces(number_of_faces) as i32;
        HashTableEdges {
            heads: vec![TAIL; m as usize],
            pool: Vec::new(),
            m,
        }
    }

    fn insert_edge_exact(&mut self, stl: &mut StlFile, edge: HashEdge) {
        self.insert_edge(stl, edge, record_neighbors);
    }

    fn insert_edge_nearby(&mut self, stl: &mut StlFile, edge: HashEdge) {
        self.insert_edge(stl, edge, match_neighbors_nearby);
    }

    fn alloc(&mut self, mut edge: HashEdge) -> u32 {
        edge.next = TAIL;
        self.pool.push(edge);
        (self.pool.len() - 1) as u32
    }

    fn insert_edge(&mut self, stl: &mut StlFile, edge: HashEdge, match_neighbors: MatchNeighbors) {
        let chain_number = edge.hash(self.m);
        let link = self.heads[chain_number];
        if link == TAIL {
            // This list doesn't have any edges currently in it. Add this one.
            let new_edge = self.alloc(edge);
            self.heads[chain_number] = new_edge;
        } else if edges_equal(&edge, &self.pool[link as usize]) {
            // This is a match. Record result in neighbors list.
            let other = self.pool[link as usize];
            match_neighbors(stl, &edge, &other);
            // Delete the matched edge from the list.
            self.heads[chain_number] = other.next;
        } else {
            // Continue through the rest of the list.
            let mut link = link as usize;
            loop {
                let next = self.pool[link].next;
                if next == TAIL {
                    // This is the last item in the list. Insert a new edge.
                    let new_edge = self.alloc(edge);
                    self.pool[link].next = new_edge;
                    break;
                }
                if edges_equal(&edge, &self.pool[next as usize]) {
                    // This is a match. Record result in neighbors list.
                    let other = self.pool[next as usize];
                    match_neighbors(stl, &edge, &other);
                    // Delete the matched edge from the list.
                    self.pool[link].next = other.next;
                    break;
                }
                // This is not a match. Go to the next link.
                link = next as usize;
            }
        }
    }
}

/// `hash_size_from_nr_faces`: good primes for addressing a cca. 30 bit space
/// (<https://planetmath.org/goodhashtableprimes>); a prime for 50% filling of the shared
/// triangle edges. Upstream computes `nr_faces * 3 * 2 - 1` in `size_t`, which wraps for
/// an empty mesh and selects the largest prime (a 12 GB allocation that `TriangleMesh`
/// avoids by never repairing an empty mesh); this port uses the smallest prime instead,
/// which cannot change any result because no edge is ever inserted.
fn hash_size_from_nr_faces(nr_faces: usize) -> u32 {
    const PRIMES: [u32; 15] = [
        98317, 196613, 393241, 786433, 1572869, 3145739, 6291469, 12582917, 25165843, 50331653, 100663319,
        201326611, 402653189, 805306457, 1610612741,
    ];
    if nr_faces == 0 {
        return PRIMES[0];
    }
    let key = nr_faces * 3 * 2 - 1;
    PRIMES
        .iter()
        .copied()
        .find(|&p| p as usize > key)
        .unwrap_or(PRIMES[PRIMES.len() - 1])
}

/// Connect edge_a with edge_b, update edge connection statistics.
fn record_neighbors(stl: &mut StlFile, edge_a: &HashEdge, edge_b: &HashEdge) {
    let fa = edge_a.facet_number as usize;
    let fb = edge_b.facet_number as usize;
    let ea = (edge_a.which_edge % 3) as usize;
    let eb = (edge_b.which_edge % 3) as usize;
    // Facet a's neighbor is facet b
    stl.neighbors_start[fa].neighbor[ea] = edge_b.facet_number;
    stl.neighbors_start[fa].which_vertex_not[ea] = ((edge_b.which_edge + 2) % 3) as i8;
    // Facet b's neighbor is facet a
    stl.neighbors_start[fb].neighbor[eb] = edge_a.facet_number;
    stl.neighbors_start[fb].which_vertex_not[eb] = ((edge_a.which_edge + 2) % 3) as i8;

    if (edge_a.which_edge < 3 && edge_b.which_edge < 3) || (edge_a.which_edge > 2 && edge_b.which_edge > 2) {
        // These facets are oriented in opposite directions, their normals are probably messed up.
        stl.neighbors_start[fa].which_vertex_not[ea] += 3;
        stl.neighbors_start[fb].which_vertex_not[eb] += 3;
    }

    // Count successful connects:
    // Total connects:
    stl.stats.connected_edges += 2;
    // Count individual connects:
    for f in [fa, fb] {
        match stl.neighbors_start[f].num_neighbors() {
            1 => stl.stats.connected_facets_1_edge += 1,
            2 => stl.stats.connected_facets_2_edge += 1,
            3 => stl.stats.connected_facets_3_edge += 1,
            _ => debug_assert!(false),
        }
    }
}

/// The `change_vertices` lambda of `match_neighbors_nearby`: walk the fan around a vertex
/// and move every copy of it to `new_vertex`.
fn change_vertices(stl: &mut StlFile, facet_num: i32, vnot: i32, new_vertex: Vertex) {
    let first_facet = facet_num;
    let mut facet_num = facet_num;
    let mut vnot = vnot;
    let mut direction = false;
    loop {
        let pivot_vertex;
        let next_edge;
        if vnot > 2 {
            if direction {
                pivot_vertex = (vnot + 1) % 3;
                next_edge = vnot % 3;
            } else {
                pivot_vertex = (vnot + 2) % 3;
                next_edge = pivot_vertex;
            }
            direction = !direction;
        } else if direction {
            pivot_vertex = (vnot + 2) % 3;
            next_edge = pivot_vertex;
        } else {
            pivot_vertex = (vnot + 1) % 3;
            next_edge = vnot;
        }
        let f = facet_num as usize;
        stl.facet_start[f].vertex[pivot_vertex as usize] = new_vertex;
        vnot = stl.neighbors_start[f].which_vertex_not[next_edge as usize] as i32;
        facet_num = stl.neighbors_start[f].neighbor[next_edge as usize];
        if facet_num == -1 {
            break;
        }
        if facet_num == first_facet {
            // back to the beginning: probably a mobius part. Try using a smaller tolerance or
            // don't do a nearby check.
            return;
        }
    }
}

/// `match_neighbors_nearby`: connect the two edges and snap the differing end vertices.
fn match_neighbors_nearby(stl: &mut StlFile, edge_a: &HashEdge, edge_b: &HashEdge) {
    record_neighbors(stl, edge_a, edge_b);

    let fa = edge_a.facet_number;
    let fb = edge_b.facet_number;
    // Which vertices to change
    let mut facet1 = -1;
    let mut facet2 = -1;
    let mut vertex1 = 0;
    let mut vertex2 = 0;
    let mut new_vertex1 = Vertex::zero();
    let mut new_vertex2 = Vertex::zero();
    {
        // Find first pair.
        let (v1a, v2a) = if edge_a.which_edge < 3 {
            (edge_a.which_edge, (edge_a.which_edge + 1) % 3)
        } else {
            ((edge_a.which_edge + 1) % 3, edge_a.which_edge % 3)
        };
        let (v1b, v2b) = if edge_b.which_edge < 3 {
            (edge_b.which_edge, (edge_b.which_edge + 1) % 3)
        } else {
            ((edge_b.which_edge + 1) % 3, edge_b.which_edge % 3)
        };
        let (ua, ub) = (fa as usize, fb as usize);

        // Of the first pair, which vertex, if any, should be changed
        if stl.facet_start[ua].vertex[v1a as usize] != stl.facet_start[ub].vertex[v1b as usize] {
            // These facets are different.
            if stl.neighbors_start[ua].neighbor[v1a as usize] == -1
                && stl.neighbors_start[ua].neighbor[((v1a + 2) % 3) as usize] == -1
            {
                // This vertex has no neighbors. This is a good one to change.
                facet1 = fa;
                vertex1 = v1a;
                new_vertex1 = stl.facet_start[ub].vertex[v1b as usize];
            } else {
                facet1 = fb;
                vertex1 = v1b;
                new_vertex1 = stl.facet_start[ua].vertex[v1a as usize];
            }
        }

        // Of the second pair, which vertex, if any, should be changed.
        if stl.facet_start[ua].vertex[v2a as usize] != stl.facet_start[ub].vertex[v2b as usize] {
            // These facets are different.
            if stl.neighbors_start[ua].neighbor[v2a as usize] == -1
                && stl.neighbors_start[ua].neighbor[((v2a + 2) % 3) as usize] == -1
            {
                // This vertex has no neighbors. This is a good one to change.
                facet2 = fa;
                vertex2 = v2a;
                new_vertex2 = stl.facet_start[ub].vertex[v2b as usize];
            } else {
                facet2 = fb;
                vertex2 = v2b;
                new_vertex2 = stl.facet_start[ua].vertex[v2a as usize];
            }
        }
    }

    if facet1 != -1 {
        let mut vnot1 = if facet1 == fa {
            (edge_a.which_edge + 2) % 3
        } else {
            (edge_b.which_edge + 2) % 3
        };
        if (vnot1 + 2) % 3 == vertex1 {
            vnot1 += 3;
        }
        change_vertices(stl, facet1, vnot1, new_vertex1);
    }
    if facet2 != -1 {
        let mut vnot2 = if facet2 == fa {
            (edge_a.which_edge + 2) % 3
        } else {
            (edge_b.which_edge + 2) % 3
        };
        if (vnot2 + 2) % 3 == vertex2 {
            vnot2 += 3;
        }
        change_vertices(stl, facet2, vnot2, new_vertex2);
    }
    stl.stats.edges_fixed += 2;
}

#[inline]
fn is_degenerate(f: &Facet) -> bool {
    f.vertex[0] == f.vertex[1] || f.vertex[1] == f.vertex[2] || f.vertex[0] == f.vertex[2]
}

impl StlFile {
    /// `stl_check_facets_exact`: removes degenerate facets, then builds the neighbor list.
    /// No modifications are made to any of the facets. The edges are said to match only if
    /// all six floats of the first edge match all six floats of the second edge.
    pub fn check_facets_exact(&mut self) {
        debug_assert_eq!(self.facet_start.len(), self.neighbors_start.len());

        self.stats.connected_edges = 0;
        self.stats.connected_facets_1_edge = 0;
        self.stats.connected_facets_2_edge = 0;
        self.stats.connected_facets_3_edge = 0;

        // If any two of the three vertices are found to be exactly the same, call them degenerate
        // and remove the facet. Do it before the next step, as the next step stores references to
        // the face indices in the hash tables and removing a facet will break the references.
        let mut i = 0u32;
        while i < self.stats.number_of_facets {
            if is_degenerate(&self.facet_start[i as usize]) {
                // Remove the degenerate facet.
                self.stats.number_of_facets -= 1;
                self.facet_start[i as usize] = self.facet_start[self.stats.number_of_facets as usize];
                self.facet_start.pop();
                self.neighbors_start.pop();
                self.stats.facets_removed += 1;
                self.stats.degenerate_facets += 1;
            } else {
                i += 1;
            }
        }

        // Initialize hash table.
        let mut hash_table = HashTableEdges::new(self.stats.number_of_facets as usize);
        for neighbor in &mut self.neighbors_start {
            neighbor.reset();
        }

        // Connect neighbor edges.
        for i in 0..self.stats.number_of_facets {
            let facet = self.facet_start[i as usize];
            for j in 0..3usize {
                let mut edge = HashEdge::new(i as i32, j as i32);
                edge.load_exact(self, &facet.vertex[j], &facet.vertex[(j + 1) % 3]);
                hash_table.insert_edge_exact(self, edge);
            }
        }
    }

    /// `stl_check_facets_nearby(stl, tolerance)`: connect still-open edges whose end points
    /// fall into the same `tolerance`-sized grid cells, snapping vertices together.
    pub fn check_facets_nearby(&mut self, tolerance: f32) {
        debug_assert!(self.stats.connected_facets_3_edge <= self.stats.connected_facets_2_edge);
        debug_assert!(self.stats.connected_facets_2_edge <= self.stats.connected_facets_1_edge);
        debug_assert!(self.stats.connected_facets_1_edge <= self.stats.number_of_facets as i32);

        if self.stats.connected_facets_3_edge == self.stats.number_of_facets as i32 {
            // No need to check any further. All facets are connected.
            return;
        }

        let mut hash_table = HashTableEdges::new(self.stats.number_of_facets as usize);
        for i in 0..self.stats.number_of_facets {
            let facet = self.facet_start[i as usize];
            for j in 0..3usize {
                if self.neighbors_start[i as usize].neighbor[j] == -1 {
                    let mut edge = HashEdge::new(i as i32, j as i32);
                    if edge.load_nearby(self, &facet.vertex[j], &facet.vertex[(j + 1) % 3], tolerance) {
                        // Only insert edges that have different keys.
                        hash_table.insert_edge_nearby(self, edge);
                    }
                }
            }
        }
    }

    /// The `remove_facet` lambda of `stl_remove_unconnected_facets`: swap-remove facet
    /// `facet_number`, patching the neighbors that pointed at the last facet.
    fn remove_facet(&mut self, facet_number: i32) {
        self.stats.facets_removed += 1;
        // Update statistics on unconnected triangle edges.
        let nn = self.neighbors_start[facet_number as usize].num_neighbors();
        if nn >= 3 {
            self.stats.connected_facets_3_edge -= 1;
        }
        if nn >= 2 {
            self.stats.connected_facets_2_edge -= 1;
        }
        if nn >= 1 {
            self.stats.connected_facets_1_edge -= 1;
        }
        debug_assert!((0..=3).contains(&nn));

        self.stats.number_of_facets -= 1;
        let last = self.stats.number_of_facets as usize;
        if (facet_number as usize) < last {
            // Removing a face, which was not the last one.
            // Copy the face and neighborship from the last face to facet_number.
            self.facet_start[facet_number as usize] = self.facet_start[last];
            let neighbors = self.neighbors_start[last];
            self.neighbors_start[facet_number as usize] = neighbors;
            // Update neighborship of faces, which used to point to the last face, now moved to facet_number.
            for i in 0..3 {
                if neighbors.neighbor[i] != -1 {
                    let other = neighbors.neighbor[i] as usize;
                    let slot = ((neighbors.which_vertex_not[i] as i32 + 1) % 3) as usize;
                    if self.neighbors_start[other].neighbor[slot] != last as i32 {
                        // "in remove_facet: neighbor = .. numfacets = .. this is wrong"; upstream
                        // returns here without popping the arrays.
                        return;
                    }
                    self.neighbors_start[other].neighbor[slot] = facet_number;
                }
            }
        }

        self.facet_start.pop();
        self.neighbors_start.pop();
    }

    /// Update statistics on face connectivity after one edge was disconnected on `facet_num`.
    fn update_connects_remove_1(&mut self, facet_num: i32) {
        match self.neighbors_start[facet_num as usize].num_neighbors() {
            1 => self.stats.connected_facets_1_edge -= 1,
            2 => self.stats.connected_facets_2_edge -= 1,
            3 => self.stats.connected_facets_3_edge -= 1,
            _ => debug_assert!(false),
        }
    }

    /// The `remove_degenerate` lambda of `stl_remove_unconnected_facets`.
    fn remove_degenerate(&mut self, facet: i32) {
        let f = facet as usize;
        let v = self.facet_start[f].vertex;
        let edge_to_collapse: i32 = if v[0] == v[1] {
            if v[1] == v[2] {
                // All 3 vertices are equal. Collapse the edge with no neighbor if it exists.
                let nbr = self.neighbors_start[f].neighbor;
                if nbr[0] == -1 {
                    0
                } else if nbr[1] == -1 {
                    1
                } else {
                    2
                }
            } else {
                0
            }
        } else if v[1] == v[2] {
            1
        } else if v[2] == v[0] {
            2
        } else {
            // No degenerate. Function shouldn't have been called.
            return;
        };

        let edge = [
            ((edge_to_collapse + 1) % 3) as usize,
            ((edge_to_collapse + 2) % 3) as usize,
            edge_to_collapse as usize,
        ];
        let neighbor = [
            self.neighbors_start[f].neighbor[edge[0]],
            self.neighbors_start[f].neighbor[edge[1]],
            self.neighbors_start[f].neighbor[edge[2]],
        ];
        let mut vnot = [
            self.neighbors_start[f].which_vertex_not[edge[0]] as i32,
            self.neighbors_start[f].which_vertex_not[edge[1]] as i32,
            self.neighbors_start[f].which_vertex_not[edge[2]] as i32,
        ];

        // Update statistics on edge connectivity.
        if neighbor[0] == -1 && neighbor[1] != -1 {
            self.update_connects_remove_1(neighbor[1]);
        }
        if neighbor[1] == -1 && neighbor[0] != -1 {
            self.update_connects_remove_1(neighbor[0]);
        }

        if neighbor[0] >= 0 {
            if neighbor[1] >= 0 {
                // Adjust the "flip" flag for the which_vertex_not values.
                if vnot[0] > 2 {
                    if vnot[1] > 2 {
                        // The face to be removed has its normal flipped compared to the left & right
                        // neighbors, therefore after removing this face the two remaining neighbors
                        // will be oriented correctly.
                        vnot[0] -= 3;
                        vnot[1] -= 3;
                    } else {
                        // One neighbor has its normal inverted compared to the face to be removed,
                        // the other is oriented equally. After removal, the two neighbors will have
                        // their normals flipped.
                        vnot[1] += 3;
                    }
                } else if vnot[1] > 2 {
                    vnot[0] += 3;
                }
            }
            let n0 = neighbor[0] as usize;
            let slot = ((vnot[0] + 1) % 3) as usize;
            self.neighbors_start[n0].neighbor[slot] = if neighbor[0] == neighbor[1] {
                -1
            } else {
                neighbor[1]
            };
            self.neighbors_start[n0].which_vertex_not[slot] = vnot[1] as i8;
        }
        if neighbor[1] >= 0 {
            let n1 = neighbor[1] as usize;
            let slot = ((vnot[1] + 1) % 3) as usize;
            self.neighbors_start[n1].neighbor[slot] = if neighbor[0] == neighbor[1] {
                -1
            } else {
                neighbor[0]
            };
            self.neighbors_start[n1].which_vertex_not[slot] = vnot[0] as i8;
        }
        if neighbor[2] >= 0 {
            self.update_connects_remove_1(neighbor[2]);
            let n2 = neighbor[2] as usize;
            self.neighbors_start[n2].neighbor[((vnot[2] + 1) % 3) as usize] = -1;
        }

        self.remove_facet(facet);
    }

    /// `stl_remove_unconnected_facets`: remove degenerate facets created by the nearby check
    /// (collapsing their edges), then any facet with no connected edge at all.
    pub fn remove_unconnected_facets(&mut self) {
        // remove degenerate facets
        let mut i = 0u32;
        while i < self.stats.number_of_facets {
            if is_degenerate(&self.facet_start[i as usize]) {
                self.remove_degenerate(i as i32);
            } else {
                i += 1;
            }
        }

        if self.stats.connected_facets_1_edge < self.stats.number_of_facets as i32 {
            // There are some faces with no connected edge at all. Remove completely unconnected facets.
            let mut i = 0u32;
            while i < self.stats.number_of_facets {
                if self.neighbors_start[i as usize].num_neighbors() == 0 {
                    // This facet is completely unconnected. Remove it.
                    self.remove_facet(i as i32);
                } else {
                    i += 1;
                }
            }
        }
    }

    /// `stl_fill_holes`: walk each open edge's fan and add triangles closing the hole.
    pub fn fill_holes(&mut self) {
        // Insert all unconnected edges into hash list.
        let mut hash_table = HashTableEdges::new(self.stats.number_of_facets as usize);
        for i in 0..self.stats.number_of_facets {
            let facet = self.facet_start[i as usize];
            for j in 0..3usize {
                if self.neighbors_start[i as usize].neighbor[j] != -1 {
                    continue;
                }
                let mut edge = HashEdge::new(i as i32, j as i32);
                edge.load_exact(self, &facet.vertex[j], &facet.vertex[(j + 1) % 3]);
                hash_table.insert_edge_exact(self, edge);
            }
        }

        let mut i = 0u32;
        while i < self.stats.number_of_facets {
            let facet = self.facet_start[i as usize];
            let neighbors_initial = self.neighbors_start[i as usize].neighbor;
            let first_facet = i as i32;
            for j in 0..3usize {
                if self.neighbors_start[i as usize].neighbor[j] != -1 {
                    continue;
                }

                let mut new_facet = Facet::default();
                new_facet.vertex[0] = facet.vertex[j];
                new_facet.vertex[1] = facet.vertex[(j + 1) % 3];
                let mut direction = neighbors_initial[(j + 2) % 3] == -1;
                let mut facet_num = i as i32;
                let mut vnot = ((j + 2) % 3) as i32;

                loop {
                    let pivot_vertex;
                    let next_edge;
                    if vnot > 2 {
                        if direction {
                            pivot_vertex = (vnot + 1) % 3;
                            next_edge = vnot % 3;
                        } else {
                            pivot_vertex = (vnot + 2) % 3;
                            next_edge = pivot_vertex;
                        }
                        direction = !direction;
                    } else if !direction {
                        pivot_vertex = (vnot + 1) % 3;
                        next_edge = vnot;
                    } else {
                        pivot_vertex = (vnot + 2) % 3;
                        next_edge = pivot_vertex;
                    }
                    let _ = pivot_vertex;

                    let next_facet = self.neighbors_start[facet_num as usize].neighbor[next_edge as usize];
                    if next_facet == -1 {
                        new_facet.vertex[2] =
                            self.facet_start[facet_num as usize].vertex[(vnot % 3) as usize];
                        self.add_facet(&new_facet);
                        for k in 0..3usize {
                            let mut edge = HashEdge::new(self.stats.number_of_facets as i32 - 1, k as i32);
                            edge.load_exact(self, &new_facet.vertex[k], &new_facet.vertex[(k + 1) % 3]);
                            hash_table.insert_edge_exact(self, edge);
                        }
                        break;
                    }

                    vnot =
                        self.neighbors_start[facet_num as usize].which_vertex_not[next_edge as usize] as i32;
                    facet_num = next_facet;

                    if facet_num == first_facet {
                        // back to the beginning: probably a mobius part. Try using a smaller
                        // tolerance or don't do a nearby check.
                        return;
                    }
                }
            }
            i += 1;
        }
    }

    /// `stl_add_facet`: append a facet (normal zeroed, neighbors reset) and count it.
    pub fn add_facet(&mut self, new_facet: &Facet) {
        debug_assert_eq!(self.facet_start.len(), self.stats.number_of_facets as usize);
        debug_assert_eq!(self.neighbors_start.len(), self.stats.number_of_facets as usize);
        let mut f = *new_facet;
        // note that the normal vector is not set here, just initialized to 0.
        f.normal = Normal::zero();
        self.facet_start.push(f);
        self.neighbors_start.push(Neighbors::default());
        self.stats.facets_added += 1;
        self.stats.number_of_facets += 1;
    }
}
