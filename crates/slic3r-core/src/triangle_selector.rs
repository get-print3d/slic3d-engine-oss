//! Port of libslic3r/TriangleSelector.{hpp,cpp} (OrcaSlicer v2.3.2), reduced to the part a
//! headless slicer reaches.
//!
//! `TriangleSelector` is two things upstream: the painting *gizmo*'s editing model (cursors,
//! seed fill, bucket fill, select/undivide, garbage collection) and the decoder of the
//! painting data a 3MF carries. Only the second is ported, because only the second is
//! reachable without a GUI:
//!
//! * [`TriangleSplittingData`] is the compact form a `.3mf` stores — a per-triangle bit
//!   stream plus the index of each triangle's first bit, exactly what
//!   `FacetsAnnotation::{get,set}_triangle_as_string` turns into hexadecimal
//!   (`Model.cpp:3466-3516`).
//! * [`TriangleSelector::deserialize`] rebuilds the subdivision tree from it
//!   (`TriangleSelector.cpp:1723-1840`), allocating child triangles and midpoint vertices
//!   through the same `perform_split` the gizmo uses.
//! * [`TriangleSelector::get_facets`], [`TriangleSelector::get_facets_strict`],
//!   [`TriangleSelector::has_facets`] and [`TriangleSelector::num_facets`] are the queries
//!   upstream's headless consumers call:
//!   `SeamPlacer.cpp:721,726` (`get_facets`), `PrintObject.cpp:4306-4307`
//!   (`get_facets_strict`) and `Print.cpp:1552` (`has_facets`).
//!
//! # Not ported
//!
//! * Every editing entry point: `select_patch`, `seed_fill_select_triangles`,
//!   `bucket_fill_select_triangles`, `set_facet`, `seed_fill_apply_on_triangles`,
//!   `seed_fill_unselect_all_triangles`, `get_seed_fill_contour`, `remap_triangle_state`,
//!   `undivide_triangle`, `remove_useless_children`, `garbage_collect`,
//!   `select_unsplit_triangle` and `split_triangle`. They are reached only from
//!   `GLGizmoPainterBase` and friends (AGENTS.md rule 5). `perform_split` *is* ported
//!   because `deserialize` calls it.
//! * The whole `Cursor` hierarchy (`SinglePointCursor`, `DoublePointCursor`, `Circle`,
//!   `Sphere`, `Capsule2D`, `Capsule3D`, `HeightRange`, `ClippingPlane`) and the
//!   `test_line_inside_*` helpers: mouse-cursor geometry, GUI-only.
//! * `serialize()`: this port never writes a 3MF. Without it there is no free list to
//!   exercise either, so `push_triangle`'s and `triangle_midpoint_or_allocate`'s free-list
//!   branches are kept (they are on `deserialize`'s path through `perform_split`) but can
//!   only ever take the "allocate a new one" arm, since nothing invalidates a triangle.
//! * `precompute_all_neighbors`, `child_neighbors_propagated`, `append_touching_*`: only
//!   seed fill and the contour query use them.
//! * `cereal` serialization and the `PRUSASLICER_TRIANGLE_SELECTOR_DEBUG` render hooks.

use slic3r_admesh::{IndexedTriangleSet, TriangleVertexIndices, Vertex};

use crate::point::Vec3i32;
use crate::triangle_mesh::{its_face_neighbors, TriangleMesh};

// ---------------------------------------------------------------------------
// EnforcerBlockerType
// ---------------------------------------------------------------------------

/// `Slic3r::EnforcerBlockerType`.
///
/// Upstream is an `int8_t` enum whose names alias: `FUZZY_SKIN == ENFORCER == Extruder1`
/// and `Extruder2 == BLOCKER`, because the same two state bits mean different things to the
/// support, seam, fuzzy-skin and multi-material painters. It is modelled here as a
/// transparent `i8` newtype rather than a Rust `enum` for exactly that reason: the values
/// up to [`EnforcerBlockerType::EXTRUDER_MAX`] are all legal, the aliases have to stay
/// aliases, and `deserialize` compares states with `>`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct EnforcerBlockerType(pub i8);

impl EnforcerBlockerType {
    /// Maximum is 3; the value is serialized into 2 bits.
    pub const NONE: EnforcerBlockerType = EnforcerBlockerType(0);
    pub const ENFORCER: EnforcerBlockerType = EnforcerBlockerType(1);
    pub const BLOCKER: EnforcerBlockerType = EnforcerBlockerType(2);
    /// "For the fuzzy skin, we use just two values (NONE and FUZZY_SKIN)" — the same value
    /// as [`Self::ENFORCER`].
    pub const FUZZY_SKIN: EnforcerBlockerType = EnforcerBlockerType(1);
    /// `Extruder1` — also the same value as [`Self::ENFORCER`].
    pub const EXTRUDER1: EnforcerBlockerType = EnforcerBlockerType(1);
    /// `ExtruderMax` = `Extruder16`. "Maximum is 15. The value is serialized into 6 bits
    /// using a 2 bit prefix code." (The comment says 15; the value is 16.)
    pub const EXTRUDER_MAX: EnforcerBlockerType = EnforcerBlockerType(16);

    #[inline]
    pub fn as_i32(self) -> i32 {
        self.0 as i32
    }
}

/// `EnforcerBlockerStateMap`'s length, i.e. `ExtruderMax + 1`.
pub const NUM_FACET_STATES: usize = EnforcerBlockerType::EXTRUDER_MAX.0 as usize + 1;

// ---------------------------------------------------------------------------
// The serialized form
// ---------------------------------------------------------------------------

/// `TriangleSelector::TriangleBitStreamMapping`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TriangleBitStreamMapping {
    /// "Index of the triangle to which we assign the bitstream containing splitting
    /// information."
    pub triangle_idx: i32,
    /// "Index of the first bit of the bitstream assigned to this triangle."
    pub bitstream_start_idx: i32,
}

impl TriangleBitStreamMapping {
    pub fn new(triangle_idx: i32, bitstream_start_idx: i32) -> Self {
        TriangleBitStreamMapping {
            triangle_idx,
            bitstream_start_idx,
        }
    }
}

impl Default for TriangleSplittingData {
    fn default() -> Self {
        Self::new()
    }
}

/// `TriangleSelector::TriangleSplittingData`: the painting of one volume, as a 3MF stores it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TriangleSplittingData {
    /// "Vector of triangles and its indexes to the bitstream."
    pub triangles_to_split: Vec<TriangleBitStreamMapping>,
    /// "Bit stream containing splitting information."
    pub bitstream: Vec<bool>,
    /// "Array indicating which triangle state types are used (encoded inside bitstream)."
    pub used_states: Vec<bool>,
}

impl TriangleSplittingData {
    pub fn new() -> Self {
        TriangleSplittingData {
            triangles_to_split: Vec::new(),
            bitstream: Vec::new(),
            used_states: vec![false; NUM_FACET_STATES],
        }
    }

    /// `empty()` is not an upstream member; `FacetsAnnotation::empty()` (Model.hpp) is
    /// `m_data.triangles_to_split.empty()`, which is what `is_*_painted()` tests.
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.triangles_to_split.is_empty()
    }

    /// `reset_used_states()`.
    pub fn reset_used_states(&mut self) {
        self.used_states.resize(NUM_FACET_STATES, false);
        self.used_states.fill(false);
    }

    /// `TriangleSplittingData::update_used_states(bitstream_start_idx)`
    /// (`TriangleSelector.cpp:1846-1878`): walk the bit stream from `bitstream_start_idx`
    /// and mark every leaf state it mentions.
    pub fn update_used_states(&mut self, bitstream_start_idx: usize) {
        debug_assert!(bitstream_start_idx < self.bitstream.len());
        debug_assert!(!self.bitstream.is_empty() && self.bitstream.len() != bitstream_start_idx);
        debug_assert!((self.bitstream.len() - bitstream_start_idx) % 4 == 0);

        if self.bitstream.is_empty() || self.bitstream.len() == bitstream_start_idx {
            return;
        }

        let mut nibble_idx = bitstream_start_idx;
        // `read_next_nibble`, inlined: four bits, LSB first.
        let read_next_nibble = |bitstream: &[bool], nibble_idx: &mut usize| -> u8 {
            debug_assert!(*nibble_idx + 3 < bitstream.len());
            let mut code: u8 = 0;
            for bit_idx in 0..4 {
                code |= (bitstream[*nibble_idx] as u8) << bit_idx;
                *nibble_idx += 1;
            }
            code
        };

        while nibble_idx < self.bitstream.len() {
            let code = read_next_nibble(&self.bitstream, &mut nibble_idx);

            if (code & 0b11) != 0 {
                // is_split
                continue;
            }

            let facet_state = if (code & 0b1100) == 0b1100 {
                read_next_nibble(&self.bitstream, &mut nibble_idx) + 3
            } else {
                code >> 2
            };
            debug_assert!((facet_state as usize) < self.used_states.len());
            if (facet_state as usize) >= self.used_states.len() {
                continue;
            }
            self.used_states[facet_state as usize] = true;
        }
    }

    /// `TriangleSelector::extract_used_facet_states(data)`.
    pub fn extract_used_facet_states(&self) -> Vec<EnforcerBlockerType> {
        let mut out = Vec::new();
        for (state, used) in self.used_states.iter().enumerate() {
            if *used {
                out.push(EnforcerBlockerType(state as i8));
            }
        }
        out
    }
}

// ---------------------------------------------------------------------------
// The tree
// ---------------------------------------------------------------------------

/// `TriangleSelector::Triangle`.
#[derive(Clone, Debug)]
struct Triangle {
    /// "Indices into m_vertices."
    verts_idxs: [i32; 3],
    /// "Index of the source triangle at the initial (unsplit) mesh."
    source_triangle: i32,
    /// "Children triangles."
    children: [i32; 4],
    number_of_splits: i8,
    /// "Index of a vertex opposite to the split edge (for number_of_splits == 1) or index
    /// of a vertex shared by the two split edges (for number_of_splits == 2). For
    /// number_of_splits == 3, special_side_idx is always zero."
    special_side_idx: i8,
    selected_by_seed_fill: bool,
    /// "Is this triangle valid or marked to be removed?"
    valid: bool,
    state: EnforcerBlockerType,
}

impl Triangle {
    fn new(a: i32, b: i32, c: i32, source_triangle: i32, init_state: EnforcerBlockerType) -> Self {
        Triangle {
            verts_idxs: [a, b, c],
            source_triangle,
            // Upstream leaves `children` uninitialized; it is only read when `is_split()`,
            // and `perform_split` fills it before then. Zeroing it keeps that unreachable
            // and makes the free list's `children[0]` link well-defined.
            children: [0; 4],
            number_of_splits: 0,
            special_side_idx: 0,
            selected_by_seed_fill: false,
            valid: true,
            state: init_state,
        }
    }

    /// `Triangle::set_division(sides_to_split, special_side_idx)`.
    fn set_division(&mut self, sides_to_split: i32, special_side_idx: i32) {
        debug_assert!((0..=3).contains(&sides_to_split));
        debug_assert!((0..3).contains(&special_side_idx));
        debug_assert!(sides_to_split == 1 || sides_to_split == 2 || special_side_idx == 0);
        self.number_of_splits = sides_to_split as i8;
        self.special_side_idx = special_side_idx as i8;
    }

    #[inline]
    fn set_state(&mut self, state: EnforcerBlockerType) {
        debug_assert!(!self.is_split());
        self.state = state;
    }
    #[inline]
    fn get_state(&self) -> EnforcerBlockerType {
        debug_assert!(!self.is_split());
        self.state
    }
    #[inline]
    fn is_split(&self) -> bool {
        self.number_of_split_sides() != 0
    }
    #[inline]
    fn number_of_split_sides(&self) -> i32 {
        self.number_of_splits as i32
    }
    #[inline]
    fn special_side(&self) -> i32 {
        debug_assert!(self.is_split());
        self.special_side_idx as i32
    }
}

/// `TriangleSelector::Vertex`.
#[derive(Clone, Copy, Debug)]
struct SelectorVertex {
    v: Vertex,
    ref_cnt: i32,
}

/// `Slic3r::next_idx_modulo(idx, 3)`.
#[inline]
fn next_idx_modulo_3(idx: i32) -> i32 {
    if idx + 1 == 3 {
        0
    } else {
        idx + 1
    }
}

/// `Slic3r::prev_idx_modulo(idx, 3)`.
#[inline]
fn prev_idx_modulo_3(idx: i32) -> i32 {
    if idx == 0 {
        2
    } else {
        idx - 1
    }
}

/// `Slic3r::next_highest_power_of_2`, used by `perform_split`'s reserve.
fn next_highest_power_of_2(mut v: u64) -> u64 {
    v = v.saturating_sub(1);
    v |= v >> 1;
    v |= v >> 2;
    v |= v >> 4;
    v |= v >> 8;
    v |= v >> 16;
    v |= v >> 32;
    v + 1
}

/// `TriangleSelector::Partition`: which half of a split neighbour edge is wanted.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Partition {
    First,
    Second,
}

/// `Slic3r::TriangleSelector`, read path only — see the module docs.
pub struct TriangleSelector {
    vertices: Vec<SelectorVertex>,
    triangles: Vec<Triangle>,
    neighbors: Vec<Vec3i32>,
    /// `m_mesh.its.vertices.size()` / `.indices.size()` are the only uses of `m_mesh` on
    /// this path, so the mesh itself is not held.
    mesh_num_vertices: usize,
    mesh_num_indices: usize,
    /// "Number of invalid triangles (to trigger garbage collection)."
    invalid_triangles: i32,
    orig_size_vertices: i32,
    orig_size_indices: i32,
    free_triangles_head: i32,
    free_vertices_head: i32,
}

impl TriangleSelector {
    /// `TriangleSelector(const TriangleMesh&, float edge_limit)`.
    ///
    /// `m_face_normals` is not built: `its_face_normals` is only read by the cursors, and
    /// `m_edge_limit` only by `select_patch`.
    pub fn new(mesh: &TriangleMesh) -> Self {
        let mut s = TriangleSelector {
            vertices: Vec::new(),
            triangles: Vec::new(),
            neighbors: its_face_neighbors(&mesh.its),
            mesh_num_vertices: mesh.its.vertices.len(),
            mesh_num_indices: mesh.its.indices.len(),
            invalid_triangles: 0,
            orig_size_vertices: 0,
            orig_size_indices: 0,
            free_triangles_head: -1,
            free_vertices_head: -1,
        };
        s.reset_with(&mesh.its);
        s
    }

    /// `reset()`. Upstream reads the mesh back out of `m_mesh`; the ITS is passed in here
    /// because this port does not hold a reference to the mesh.
    fn reset_with(&mut self, its: &IndexedTriangleSet) {
        self.vertices.clear();
        self.triangles.clear();
        self.invalid_triangles = 0;
        self.free_triangles_head = -1;
        self.free_vertices_head = -1;
        self.vertices.reserve(its.vertices.len());
        for vert in &its.vertices {
            self.vertices.push(SelectorVertex { v: *vert, ref_cnt: 0 });
        }
        self.triangles.reserve(its.indices.len());
        for (i, ind) in its.indices.iter().enumerate() {
            self.push_triangle(ind[0], ind[1], ind[2], i as i32, EnforcerBlockerType::NONE);
        }
        self.orig_size_vertices = self.vertices.len() as i32;
        self.orig_size_indices = self.triangles.len() as i32;
    }

    /// `push_triangle(a, b, c, source_triangle, state)`.
    fn push_triangle(
        &mut self,
        a: i32,
        b: i32,
        c: i32,
        source_triangle: i32,
        state: EnforcerBlockerType,
    ) -> i32 {
        for i in [a, b, c] {
            debug_assert!(i >= 0 && i < self.vertices.len() as i32);
            self.vertices[i as usize].ref_cnt += 1;
        }
        if self.free_triangles_head == -1 {
            debug_assert_eq!(self.invalid_triangles, 0);
            let idx = self.triangles.len() as i32;
            self.triangles
                .push(Triangle::new(a, b, c, source_triangle, state));
            idx
        } else {
            debug_assert!(self.free_triangles_head < self.triangles.len() as i32);
            debug_assert!(!self.triangles[self.free_triangles_head as usize].valid);
            debug_assert!(self.invalid_triangles > 0);
            let idx = self.free_triangles_head;
            self.free_triangles_head = self.triangles[idx as usize].children[0];
            self.invalid_triangles -= 1;
            self.triangles[idx as usize] = Triangle::new(a, b, c, source_triangle, state);
            idx
        }
    }

    // -- tree queries ------------------------------------------------------

    /// `neighbor_child(const Triangle&, vertexi, vertexj, partition)`: "Return child of
    /// itriangle at a CCW oriented side (vertexi, vertexj), either first or 2nd part. If
    /// itriangle == -1 or if the side sharing (vertexi, vertexj) is not split, return -1."
    fn neighbor_child_of(&self, tr_idx: i32, vertexi: i32, vertexj: i32, partition: Partition) -> i32 {
        let tr = &self.triangles[tr_idx as usize];
        if tr.number_of_split_sides() == 0 {
            return -1;
        }

        let edge = if tr.verts_idxs[0] == vertexi {
            0
        } else if tr.verts_idxs[1] == vertexi {
            1
        } else {
            2
        };
        debug_assert_eq!(tr.verts_idxs[edge as usize], vertexi);
        debug_assert_eq!(tr.verts_idxs[next_idx_modulo_3(edge) as usize], vertexj);

        let child_idx;
        if tr.number_of_split_sides() == 1 {
            if edge != next_idx_modulo_3(tr.special_side()) {
                let child = tr.children[if edge == tr.special_side() { 0 } else { 1 }];
                return self.neighbor_child_of(child, vertexi, vertexj, partition);
            }
            child_idx = if partition == Partition::First { 0 } else { 1 };
        } else if tr.number_of_split_sides() == 2 {
            if edge == next_idx_modulo_3(tr.special_side()) {
                return self.neighbor_child_of(tr.children[2], vertexi, vertexj, partition);
            }
            child_idx = if edge == tr.special_side() {
                if partition == Partition::First {
                    0
                } else {
                    1
                }
            } else if partition == Partition::First {
                2
            } else {
                0
            };
        } else {
            debug_assert_eq!(tr.number_of_split_sides(), 3);
            debug_assert_eq!(tr.special_side(), 0);
            child_idx = match edge {
                0 => {
                    if partition == Partition::First {
                        0
                    } else {
                        1
                    }
                }
                1 => {
                    if partition == Partition::First {
                        1
                    } else {
                        2
                    }
                }
                _ => {
                    debug_assert_eq!(edge, 2);
                    if partition == Partition::First {
                        2
                    } else {
                        0
                    }
                }
            };
        }
        tr.children[child_idx as usize]
    }

    /// `neighbor_child(int itriangle, ...)`.
    #[inline]
    fn neighbor_child(&self, itriangle: i32, vertexi: i32, vertexj: i32, partition: Partition) -> i32 {
        if itriangle == -1 {
            -1
        } else {
            self.neighbor_child_of(itriangle, vertexi, vertexj, partition)
        }
    }

    /// `triangle_midpoint(const Triangle&, vertexi, vertexj)`: "Return existing midpoint of
    /// CCW oriented side (vertexi, vertexj)."
    fn triangle_midpoint_of(&self, tr_idx: i32, vertexi: i32, vertexj: i32) -> i32 {
        let tr = &self.triangles[tr_idx as usize];
        if tr.number_of_split_sides() == 0 {
            return -1;
        }

        let edge = if tr.verts_idxs[0] == vertexi {
            0
        } else if tr.verts_idxs[1] == vertexi {
            1
        } else {
            2
        };
        debug_assert_eq!(tr.verts_idxs[edge as usize], vertexi);
        debug_assert_eq!(tr.verts_idxs[next_idx_modulo_3(edge) as usize], vertexj);

        if tr.number_of_split_sides() == 1 {
            if edge == next_idx_modulo_3(tr.special_side()) {
                self.triangles[tr.children[0] as usize].verts_idxs[2]
            } else {
                let child = tr.children[if edge == tr.special_side() { 0 } else { 1 }];
                self.triangle_midpoint_of(child, vertexi, vertexj)
            }
        } else if tr.number_of_split_sides() == 2 {
            if edge == next_idx_modulo_3(tr.special_side()) {
                self.triangle_midpoint_of(tr.children[2], vertexi, vertexj)
            } else if edge == tr.special_side() {
                self.triangles[tr.children[0] as usize].verts_idxs[1]
            } else {
                self.triangles[tr.children[1] as usize].verts_idxs[2]
            }
        } else {
            debug_assert_eq!(tr.number_of_split_sides(), 3);
            debug_assert_eq!(tr.special_side(), 0);
            match edge {
                0 => self.triangles[tr.children[0] as usize].verts_idxs[1],
                1 => self.triangles[tr.children[1] as usize].verts_idxs[2],
                _ => self.triangles[tr.children[2] as usize].verts_idxs[2],
            }
        }
    }

    /// `triangle_midpoint(int itriangle, ...)`.
    #[inline]
    fn triangle_midpoint(&self, itriangle: i32, vertexi: i32, vertexj: i32) -> i32 {
        if itriangle == -1 {
            -1
        } else {
            self.triangle_midpoint_of(itriangle, vertexi, vertexj)
        }
    }

    /// `triangle_midpoint_or_allocate(itriangle, vertexi, vertexj)`.
    fn triangle_midpoint_or_allocate(&mut self, itriangle: i32, vertexi: i32, vertexj: i32) -> i32 {
        let midpoint = self.triangle_midpoint(itriangle, vertexi, vertexj);
        if midpoint != -1 {
            debug_assert!(self.vertices[midpoint as usize].ref_cnt > 0);
            return midpoint;
        }
        let a = self.vertices[vertexi as usize].v;
        let b = self.vertices[vertexj as usize].v;
        let c = Vertex {
            x: 0.5 * (a.x + b.x),
            y: 0.5 * (a.y + b.y),
            z: 0.5 * (a.z + b.z),
        };
        if self.free_vertices_head == -1 {
            let midpoint = self.vertices.len() as i32;
            self.vertices.push(SelectorVertex { v: c, ref_cnt: 0 });
            midpoint
        } else {
            // Upstream reads the next free index back out of the vertex's own coordinates
            // with `memcpy`; the free list is only ever built by `garbage_collect`, which is
            // not ported, so this arm is unreachable here and the link is kept in a field
            // instead of punned into the float.
            let midpoint = self.free_vertices_head;
            self.free_vertices_head = -1;
            self.vertices[midpoint as usize].v = c;
            debug_assert_eq!(self.vertices[midpoint as usize].ref_cnt, 0);
            midpoint
        }
    }

    /// `child_neighbors(const Triangle&, neighbors, child_idx)`: "Return neighbors of ith
    /// child of a triangle given neighbors of the triangle. Returns -1 if such a neighbor
    /// does not exist at all, or it does not exist at the same depth as the ith child."
    fn child_neighbors(&self, tr_idx: i32, neighbors: Vec3i32, child_idx: i32) -> Vec3i32 {
        let tr = self.triangles[tr_idx as usize].clone();
        debug_assert!(child_idx >= 0 && child_idx <= tr.number_of_split_sides());
        let i = tr.special_side();
        let j = next_idx_modulo_3(i);
        let k = next_idx_modulo_3(j);
        let n = [neighbors.x, neighbors.y, neighbors.z];
        let v = tr.verts_idxs;

        let out: [i32; 3] = match tr.number_of_split_sides() {
            1 => match child_idx {
                0 => [
                    n[i as usize],
                    self.neighbor_child(n[j as usize], v[k as usize], v[j as usize], Partition::Second),
                    tr.children[1],
                ],
                _ => {
                    debug_assert_eq!(child_idx, 1);
                    [
                        self.neighbor_child(n[j as usize], v[k as usize], v[j as usize], Partition::First),
                        n[k as usize],
                        tr.children[0],
                    ]
                }
            },
            2 => match child_idx {
                0 => [
                    self.neighbor_child(n[i as usize], v[j as usize], v[i as usize], Partition::Second),
                    tr.children[1],
                    self.neighbor_child(n[k as usize], v[i as usize], v[k as usize], Partition::First),
                ],
                1 => [
                    self.neighbor_child(n[i as usize], v[j as usize], v[i as usize], Partition::First),
                    tr.children[2],
                    tr.children[0],
                ],
                _ => {
                    debug_assert_eq!(child_idx, 2);
                    [
                        n[j as usize],
                        self.neighbor_child(n[k as usize], v[i as usize], v[k as usize], Partition::Second),
                        tr.children[1],
                    ]
                }
            },
            3 => {
                debug_assert_eq!(tr.special_side(), 0);
                match child_idx {
                    0 => [
                        self.neighbor_child(n[0], v[1], v[0], Partition::Second),
                        tr.children[3],
                        self.neighbor_child(n[2], v[0], v[2], Partition::First),
                    ],
                    1 => [
                        self.neighbor_child(n[0], v[1], v[0], Partition::First),
                        self.neighbor_child(n[1], v[2], v[1], Partition::Second),
                        tr.children[3],
                    ],
                    2 => [
                        self.neighbor_child(n[1], v[2], v[1], Partition::First),
                        self.neighbor_child(n[2], v[0], v[2], Partition::Second),
                        tr.children[3],
                    ],
                    _ => {
                        debug_assert_eq!(child_idx, 3);
                        [tr.children[1], tr.children[2], tr.children[0]]
                    }
                }
            }
            _ => {
                debug_assert!(false, "child_neighbors on an unsplit triangle");
                [-1, -1, -1]
            }
        };
        Vec3i32::new(out[0], out[1], out[2])
    }

    /// `perform_split(facet_idx, neighbors, old_state)`: "Split a triangle based on
    /// `Triangle::number_of_split_sides()` and `Triangle::special_side()` by allocating
    /// child triangles and midpoint vertices. Midpoint vertices are possibly reused by
    /// traversing children of neighbor triangles."
    fn perform_split(&mut self, facet_idx: i32, neighbors: Vec3i32, old_state: EnforcerBlockerType) {
        {
            let num_triangles_new = self.triangles.len()
                + self.triangles[facet_idx as usize].number_of_split_sides() as usize
                + 1;
            if self.triangles.capacity() < num_triangles_new {
                let want = next_highest_power_of_2(num_triangles_new as u64) as usize;
                self.triangles.reserve(want - self.triangles.len());
            }
        }

        let (number_of_split_sides, special_side, source_triangle) = {
            let tr = &self.triangles[facet_idx as usize];
            debug_assert!(tr.is_split());
            (tr.number_of_split_sides(), tr.special_side(), tr.source_triangle)
        };

        // "indices of triangle vertices", starting at the special side.
        let mut verts_idxs: Vec<i32> = Vec::with_capacity(6);
        {
            let tr = &self.triangles[facet_idx as usize];
            let mut idx = special_side;
            for _ in 0..3 {
                verts_idxs.push(tr.verts_idxs[idx as usize]);
                idx = next_idx_modulo_3(idx);
            }
        }
        let n = [neighbors.x, neighbors.y, neighbors.z];

        let mut children = [0i32; 4];
        let mut ichild = 0;
        match number_of_split_sides {
            1 => {
                let m = self.triangle_midpoint_or_allocate(
                    n[next_idx_modulo_3(special_side) as usize],
                    verts_idxs[2],
                    verts_idxs[1],
                );
                verts_idxs.insert(2, m);
                children[ichild] = self.push_triangle(
                    verts_idxs[0],
                    verts_idxs[1],
                    verts_idxs[2],
                    source_triangle,
                    old_state,
                );
                ichild += 1;
                children[ichild] = self.push_triangle(
                    verts_idxs[2],
                    verts_idxs[3],
                    verts_idxs[0],
                    source_triangle,
                    old_state,
                );
            }
            2 => {
                let m0 = self.triangle_midpoint_or_allocate(
                    n[special_side as usize],
                    verts_idxs[1],
                    verts_idxs[0],
                );
                verts_idxs.insert(1, m0);
                let m1 = self.triangle_midpoint_or_allocate(
                    n[prev_idx_modulo_3(special_side) as usize],
                    verts_idxs[0],
                    verts_idxs[3],
                );
                verts_idxs.insert(4, m1);
                children[ichild] = self.push_triangle(
                    verts_idxs[0],
                    verts_idxs[1],
                    verts_idxs[4],
                    source_triangle,
                    old_state,
                );
                ichild += 1;
                children[ichild] = self.push_triangle(
                    verts_idxs[1],
                    verts_idxs[2],
                    verts_idxs[4],
                    source_triangle,
                    old_state,
                );
                ichild += 1;
                children[ichild] = self.push_triangle(
                    verts_idxs[2],
                    verts_idxs[3],
                    verts_idxs[4],
                    source_triangle,
                    old_state,
                );
            }
            3 => {
                debug_assert_eq!(special_side, 0);
                let m0 = self.triangle_midpoint_or_allocate(n[0], verts_idxs[1], verts_idxs[0]);
                verts_idxs.insert(1, m0);
                let m1 = self.triangle_midpoint_or_allocate(n[1], verts_idxs[3], verts_idxs[2]);
                verts_idxs.insert(3, m1);
                let m2 = self.triangle_midpoint_or_allocate(n[2], verts_idxs[0], verts_idxs[4]);
                verts_idxs.insert(5, m2);
                children[ichild] = self.push_triangle(
                    verts_idxs[0],
                    verts_idxs[1],
                    verts_idxs[5],
                    source_triangle,
                    old_state,
                );
                ichild += 1;
                children[ichild] = self.push_triangle(
                    verts_idxs[1],
                    verts_idxs[2],
                    verts_idxs[3],
                    source_triangle,
                    old_state,
                );
                ichild += 1;
                children[ichild] = self.push_triangle(
                    verts_idxs[3],
                    verts_idxs[4],
                    verts_idxs[5],
                    source_triangle,
                    old_state,
                );
                ichild += 1;
                children[ichild] = self.push_triangle(
                    verts_idxs[1],
                    verts_idxs[3],
                    verts_idxs[5],
                    source_triangle,
                    old_state,
                );
            }
            _ => {}
        }
        let tr = &mut self.triangles[facet_idx as usize];
        for (i, c) in children
            .iter()
            .enumerate()
            .take(number_of_split_sides as usize + 1)
        {
            tr.children[i] = *c;
        }
    }

    // -- deserialization ---------------------------------------------------

    /// `deserialize(data, needs_reset, max_ebt, to_delete_filament, replace_filament)`.
    ///
    /// Every headless caller (`FacetsAnnotation::get_facets`, `get_facets_strict`) passes
    /// `needs_reset = false` and the three defaults, because the constructor has just reset
    /// the selector; `set_enforcer_block_type_limit` is the only caller that passes the
    /// filament remapping and it is GUI-only, so the remapping arms are ported but only
    /// exercised through [`Self::deserialize_with`].
    pub fn deserialize(&mut self, data: &TriangleSplittingData) {
        self.deserialize_with(
            data,
            EnforcerBlockerType::EXTRUDER_MAX,
            EnforcerBlockerType::NONE,
            EnforcerBlockerType::NONE,
        );
    }

    /// `deserialize` with the filament remapping arguments spelled out. `needs_reset` is not
    /// a parameter: this port's only constructor already resets, and `reset()` upstream
    /// reads `m_mesh`, which is not held.
    pub fn deserialize_with(
        &mut self,
        data: &TriangleSplittingData,
        max_ebt: EnforcerBlockerType,
        to_delete_filament: EnforcerBlockerType,
        replace_filament: EnforcerBlockerType,
    ) {
        // Upstream bails out of the *whole* deserialization if any mapping names a triangle
        // the mesh does not have, after logging. Same here: a mismatched paint payload is
        // dropped rather than partially applied.
        for m in &data.triangles_to_split {
            if m.triangle_idx >= self.triangles.len() as i32 {
                return;
            }
        }
        // "Reserve number of triangles as if each triangle was saved with 4 bits."
        self.triangles.reserve(
            std::cmp::max(self.mesh_num_indices, data.bitstream.len() / 4)
                .saturating_sub(self.triangles.len()),
        );
        self.vertices.reserve(
            std::cmp::max(self.mesh_num_vertices, self.triangles.len() / 2)
                .saturating_sub(self.vertices.len()),
        );

        /// "Vector to store all parents that have offsprings."
        struct ProcessingInfo {
            facet_id: i32,
            neighbors: Vec3i32,
            processed_children: i32,
            total_children: i32,
        }
        let mut parents: Vec<ProcessingInfo> = Vec::new();

        for mapping in &data.triangles_to_split {
            let triangle_id = mapping.triangle_idx;
            let mut ibit = mapping.bitstream_start_idx as usize;
            debug_assert!(triangle_id < self.triangles.len() as i32);
            debug_assert!(ibit < data.bitstream.len());

            parents.clear();
            loop {
                // `next_nibble()`: four bits, LSB first.
                let next_nibble = |ibit: &mut usize| -> i32 {
                    let mut n = 0;
                    for i in 0..4 {
                        n |= (data.bitstream[*ibit] as i32) << i;
                        *ibit += 1;
                    }
                    n
                };
                let code = next_nibble(&mut ibit);
                let num_of_split_sides = code & 0b11;
                let num_of_children = if num_of_split_sides == 0 {
                    0
                } else {
                    num_of_split_sides + 1
                };
                let is_split = num_of_children != 0;
                // "Only valid if not is_split. Value of the second nibble was subtracted by
                // 3, so it is added back."
                let mut state = if is_split {
                    EnforcerBlockerType::NONE
                } else if (code & 0b1100) == 0b1100 {
                    EnforcerBlockerType((next_nibble(&mut ibit) + 3) as i8)
                } else {
                    EnforcerBlockerType((code >> 2) as i8)
                };

                // BBS filament deletion / replacement.
                if state == to_delete_filament {
                    state = replace_filament;
                } else if to_delete_filament != EnforcerBlockerType::NONE
                    && state != EnforcerBlockerType::NONE
                {
                    state = if state > to_delete_filament {
                        EnforcerBlockerType(state.0 - 1)
                    } else {
                        state
                    };
                }

                if state > max_ebt {
                    debug_assert!(false, "deserialized facet state above max_ebt");
                    state = EnforcerBlockerType::NONE;
                }

                // "Only valid if is_split."
                let special_side = code >> 2;

                if parents.is_empty() {
                    if is_split {
                        let neighbors = self.neighbors[triangle_id as usize];
                        parents.push(ProcessingInfo {
                            facet_id: triangle_id,
                            neighbors,
                            processed_children: 0,
                            total_children: num_of_children,
                        });
                        self.triangles[triangle_id as usize].set_division(num_of_split_sides, special_side);
                        self.perform_split(triangle_id, neighbors, EnforcerBlockerType::NONE);
                        continue;
                    } else {
                        self.triangles[triangle_id as usize].set_state(state);
                        break;
                    }
                }

                debug_assert!(!parents.is_empty());
                debug_assert!(
                    parents.last().unwrap().processed_children < parents.last().unwrap().total_children
                );

                if is_split {
                    let (last_facet_id, last_neighbors, child_idx) = {
                        let last = parents.last().unwrap();
                        (
                            last.facet_id,
                            last.neighbors,
                            last.total_children - last.processed_children - 1,
                        )
                    };
                    let neighbors = self.child_neighbors(last_facet_id, last_neighbors, child_idx);
                    let this_idx = self.triangles[last_facet_id as usize].children[child_idx as usize];
                    self.triangles[this_idx as usize].set_division(num_of_split_sides, special_side);
                    self.perform_split(this_idx, neighbors, EnforcerBlockerType::NONE);
                    parents.push(ProcessingInfo {
                        facet_id: this_idx,
                        neighbors,
                        processed_children: 0,
                        total_children: num_of_children,
                    });
                } else {
                    let last = parents.last_mut().unwrap();
                    let child_idx = last.total_children - last.processed_children - 1;
                    let facet_id = last.facet_id;
                    last.processed_children += 1;
                    let child = self.triangles[facet_id as usize].children[child_idx as usize];
                    self.triangles[child as usize].set_state(state);
                }

                // "If all children of the past parent triangle are claimed, move to
                // grandparent."
                while parents.last().unwrap().processed_children == parents.last().unwrap().total_children {
                    parents.pop();
                    if parents.is_empty() {
                        break;
                    }
                    parents.last_mut().unwrap().processed_children += 1;
                }

                if parents.is_empty() {
                    break;
                }
            }
        }
    }

    // -- queries -----------------------------------------------------------

    /// `has_facets(EnforcerBlockerType state) const`.
    pub fn has_facets(&self, state: EnforcerBlockerType) -> bool {
        self.triangles
            .iter()
            .any(|tr| tr.valid && !tr.is_split() && tr.get_state() == state)
    }

    /// `num_facets(EnforcerBlockerType state) const`.
    pub fn num_facets(&self, state: EnforcerBlockerType) -> i32 {
        self.triangles
            .iter()
            .filter(|tr| tr.valid && !tr.is_split() && tr.get_state() == state)
            .count() as i32
    }

    /// `get_facets(state)`: "Get facets at a given state. Don't triangulate T-joints."
    pub fn get_facets(&self, state: EnforcerBlockerType) -> IndexedTriangleSet {
        let mut out = IndexedTriangleSet::default();
        let mut vertex_map = vec![-1i32; self.vertices.len()];
        for tr in &self.triangles {
            if tr.valid && !tr.is_split() && tr.get_state() == state {
                let mut indices: TriangleVertexIndices = [0; 3];
                for (i, slot) in indices.iter_mut().enumerate() {
                    let j = tr.verts_idxs[i] as usize;
                    if vertex_map[j] == -1 {
                        vertex_map[j] = out.vertices.len() as i32;
                        out.vertices.push(self.vertices[j].v);
                    }
                    *slot = vertex_map[j];
                }
                out.indices.push(indices);
            }
        }
        out
    }

    /// `get_facets(std::vector<indexed_triangle_set>&)` (the BBS overload): one ITS per
    /// state, `NONE ..= ExtruderMax`.
    pub fn get_facets_per_type(&self) -> Vec<IndexedTriangleSet> {
        let mut facets_per_type = Vec::with_capacity(NUM_FACET_STATES);
        for type_ in 0..NUM_FACET_STATES {
            facets_per_type.push(self.get_facets(EnforcerBlockerType(type_ as i8)));
        }
        facets_per_type
    }

    /// `get_facets_strict(state)`: "Get facets at a given state. Triangulate T-joints."
    pub fn get_facets_strict(&self, state: EnforcerBlockerType) -> IndexedTriangleSet {
        let mut out = IndexedTriangleSet::default();

        let num_vertices = self.vertices.iter().filter(|v| v.ref_cnt > 0).count();
        out.vertices.reserve(num_vertices);
        let mut vertex_map = vec![-1i32; self.vertices.len()];
        for (i, v) in self.vertices.iter().enumerate() {
            if v.ref_cnt > 0 {
                vertex_map[i] = out.vertices.len() as i32;
                out.vertices.push(v.v);
            }
        }

        for itriangle in 0..self.orig_size_indices {
            self.get_facets_strict_recursive(
                itriangle,
                self.neighbors[itriangle as usize],
                state,
                &mut out.indices,
            );
        }

        for triangle in &mut out.indices {
            for i in 0..3 {
                triangle[i] = vertex_map[triangle[i] as usize];
            }
        }

        // `indexed_triangle_set::properties` is this port's own side table; upstream's
        // `get_facets_strict` leaves it empty, and `its_transform`/`its_merge` on the
        // consumer side never read it. Keep it sized so the invariant other code relies on
        // (one property per face, or none) holds.
        out.properties.clear();
        out
    }

    /// `get_facets_strict_recursive(tr, neighbors, state, out_triangles)`.
    fn get_facets_strict_recursive(
        &self,
        tr_idx: i32,
        neighbors: Vec3i32,
        state: EnforcerBlockerType,
        out_triangles: &mut Vec<TriangleVertexIndices>,
    ) {
        let tr = &self.triangles[tr_idx as usize];
        if tr.is_split() {
            for i in 0..=tr.number_of_split_sides() {
                let child = tr.children[i as usize];
                let child_n = self.child_neighbors(tr_idx, neighbors, i);
                self.get_facets_strict_recursive(child, child_n, state, out_triangles);
            }
        } else if tr.get_state() == state {
            let v = Vec3i32::new(tr.verts_idxs[0], tr.verts_idxs[1], tr.verts_idxs[2]);
            self.get_facets_split_by_tjoints(v, neighbors, out_triangles);
        }
    }

    /// `get_facets_split_by_tjoints(vertices, neighbors, out_triangles)`: "Export this
    /// triangle, but first collect the T-joint vertices along its edges."
    fn get_facets_split_by_tjoints(
        &self,
        vertices: Vec3i32,
        neighbors: Vec3i32,
        out_triangles: &mut Vec<TriangleVertexIndices>,
    ) {
        let v = [vertices.x, vertices.y, vertices.z];
        let n = [neighbors.x, neighbors.y, neighbors.z];
        let midpoints = [
            self.triangle_midpoint(n[0], v[1], v[0]),
            self.triangle_midpoint(n[1], v[2], v[1]),
            self.triangle_midpoint(n[2], v[0], v[2]),
        ];
        let splits = (midpoints[0] != -1) as i32 + (midpoints[1] != -1) as i32 + (midpoints[2] != -1) as i32;
        match splits {
            0 => out_triangles.push([v[0], v[1], v[2]]),
            1 => {
                // "Split to two triangles"
                let i = if midpoints[0] != -1 {
                    2
                } else if midpoints[1] != -1 {
                    0
                } else {
                    1
                };
                let j = next_idx_modulo_3(i);
                let k = next_idx_modulo_3(j);
                self.get_facets_split_by_tjoints(
                    Vec3i32::new(v[i as usize], v[j as usize], midpoints[j as usize]),
                    Vec3i32::new(
                        n[i as usize],
                        self.neighbor_child(n[j as usize], v[k as usize], v[j as usize], Partition::Second),
                        -1,
                    ),
                    out_triangles,
                );
                self.get_facets_split_by_tjoints(
                    Vec3i32::new(midpoints[j as usize], v[k as usize], v[i as usize]),
                    Vec3i32::new(
                        self.neighbor_child(n[j as usize], v[k as usize], v[j as usize], Partition::First),
                        n[k as usize],
                        -1,
                    ),
                    out_triangles,
                );
            }
            2 => {
                // "Split to three triangles."
                let i = if midpoints[0] == -1 {
                    2
                } else if midpoints[1] == -1 {
                    0
                } else {
                    1
                };
                let j = next_idx_modulo_3(i);
                let k = next_idx_modulo_3(j);
                self.get_facets_split_by_tjoints(
                    Vec3i32::new(v[i as usize], midpoints[i as usize], midpoints[k as usize]),
                    Vec3i32::new(
                        self.neighbor_child(n[i as usize], v[j as usize], v[i as usize], Partition::Second),
                        -1,
                        self.neighbor_child(n[k as usize], v[i as usize], v[k as usize], Partition::First),
                    ),
                    out_triangles,
                );
                self.get_facets_split_by_tjoints(
                    Vec3i32::new(midpoints[i as usize], v[j as usize], midpoints[k as usize]),
                    Vec3i32::new(
                        self.neighbor_child(n[i as usize], v[j as usize], v[i as usize], Partition::First),
                        -1,
                        -1,
                    ),
                    out_triangles,
                );
                self.get_facets_split_by_tjoints(
                    Vec3i32::new(v[j as usize], v[k as usize], midpoints[k as usize]),
                    Vec3i32::new(
                        n[j as usize],
                        self.neighbor_child(n[k as usize], v[i as usize], v[k as usize], Partition::Second),
                        -1,
                    ),
                    out_triangles,
                );
            }
            _ => {
                debug_assert_eq!(splits, 3);
                // "Split to 4 triangles."
                self.get_facets_split_by_tjoints(
                    Vec3i32::new(v[0], midpoints[0], midpoints[2]),
                    Vec3i32::new(
                        self.neighbor_child(n[0], v[1], v[0], Partition::Second),
                        -1,
                        self.neighbor_child(n[2], v[0], v[2], Partition::First),
                    ),
                    out_triangles,
                );
                self.get_facets_split_by_tjoints(
                    Vec3i32::new(midpoints[0], v[1], midpoints[1]),
                    Vec3i32::new(
                        self.neighbor_child(n[0], v[1], v[0], Partition::First),
                        self.neighbor_child(n[1], v[2], v[1], Partition::Second),
                        -1,
                    ),
                    out_triangles,
                );
                self.get_facets_split_by_tjoints(
                    Vec3i32::new(midpoints[1], v[2], midpoints[2]),
                    Vec3i32::new(
                        self.neighbor_child(n[1], v[2], v[1], Partition::First),
                        self.neighbor_child(n[2], v[0], v[2], Partition::Second),
                        -1,
                    ),
                    out_triangles,
                );
                out_triangles.push([midpoints[0], midpoints[1], midpoints[2]]);
            }
        }
    }
}

/// `TriangleSelector::has_facets(const TriangleSplittingData&, test_state)` — the static
/// overload. "Lightweight variant of deserialization, which only tests whether a face of
/// test_state exists." It never touches a mesh, which is why `FacetsAnnotation::has_facets`
/// can answer without one.
pub fn data_has_facets(data: &TriangleSplittingData, test_state: EnforcerBlockerType) -> bool {
    // "Depth-first queue of a number of unvisited children."
    let mut parents_children: Vec<i32> = Vec::with_capacity(64);

    for mapping in &data.triangles_to_split {
        let mut ibit = mapping.bitstream_start_idx as usize;
        debug_assert!(ibit < data.bitstream.len());

        let next_nibble = |ibit: &mut usize| -> i32 {
            let mut n = 0;
            for i in 0..4 {
                n |= (data.bitstream[*ibit] as i32) << i;
                *ibit += 1;
            }
            n
        };
        // "< 0 -> negative of a number of children; >= 0 -> state"
        let num_children_or_state = |ibit: &mut usize| -> i32 {
            let code = next_nibble(ibit);
            let num_of_split_sides = code & 0b11;
            if num_of_split_sides == 0 {
                if (code & 0b1100) == 0b1100 {
                    next_nibble(ibit) + 3
                } else {
                    code >> 2
                }
            } else {
                -num_of_split_sides - 1
            }
        };

        let state = num_children_or_state(&mut ibit);
        if state < 0 {
            // "Root is split."
            parents_children.clear();
            parents_children.push(-state);
            loop {
                let last = parents_children.last_mut().unwrap();
                *last -= 1;
                if *last >= 0 {
                    let state = num_children_or_state(&mut ibit);
                    if state < 0 {
                        parents_children.push(-state);
                    } else if state == test_state.as_i32() {
                        return true;
                    }
                } else {
                    parents_children.pop();
                }
                if parents_children.is_empty() {
                    break;
                }
            }
        } else if state == test_state.as_i32() {
            return true;
        }
    }

    false
}

#[cfg(test)]
mod tests;
