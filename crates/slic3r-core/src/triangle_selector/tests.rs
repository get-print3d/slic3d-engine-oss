//! Tests for the read path of `TriangleSelector`.
//!
//! The encoding under test is the one `FacetsAnnotation::{get,set}_triangle_as_string`
//! (`Model.cpp:3466-3516`) writes into and reads out of a 3MF: one hexadecimal digit per
//! nibble, the *string* read right to left, each nibble's bits LSB first. The whole-triangle
//! strings `"4"` (state 1) and `"8"` (state 2) in these tests are the ones OrcaSlicer 2.3.2
//! itself round-tripped during the `docs/PROJECT_3MF.md` audit.

use slic3r_admesh::{IndexedTriangleSet, Vertex};

use super::*;
use crate::model::FacetsAnnotation;
use crate::triangle_mesh::TriangleMesh;

fn v(x: f32, y: f32, z: f32) -> Vertex {
    Vertex { x, y, z }
}

/// A unit square in the z = 0 plane as two triangles sharing the 1-2 diagonal, so that
/// `its_face_neighbors` gives each triangle one real neighbour and two `-1`s.
fn two_triangles() -> TriangleMesh {
    TriangleMesh::from_its(IndexedTriangleSet::new(
        vec![[0, 1, 2], [0, 2, 3]],
        vec![v(0., 0., 0.), v(1., 0., 0.), v(1., 1., 0.), v(0., 1., 0.)],
    ))
}

/// Turn hexadecimal per-triangle strings into the archive form, exactly as the 3MF reader
/// does: `FacetsAnnotation::set_triangle_from_string` per painted triangle, in ascending
/// triangle order.
fn data_from_strings(pairs: &[(i32, &str)]) -> TriangleSplittingData {
    let mut fa = FacetsAnnotation::default();
    for (idx, s) in pairs {
        fa.set_triangle_from_string(*idx, s);
    }
    fa.into_data()
}

#[test]
fn whole_triangle_states_are_nibble_4_and_8() {
    let mesh = two_triangles();
    let data = data_from_strings(&[(0, "4"), (1, "8")]);

    let mut sel = TriangleSelector::new(&mesh);
    sel.deserialize(&data);

    assert_eq!(sel.num_facets(EnforcerBlockerType::ENFORCER), 1);
    assert_eq!(sel.num_facets(EnforcerBlockerType::BLOCKER), 1);
    assert_eq!(sel.num_facets(EnforcerBlockerType::NONE), 0);
    assert!(sel.has_facets(EnforcerBlockerType::ENFORCER));
    assert!(sel.has_facets(EnforcerBlockerType::BLOCKER));
    assert!(!sel.has_facets(EnforcerBlockerType(3)));

    // The static overload answers the same without a mesh.
    assert!(data_has_facets(&data, EnforcerBlockerType::ENFORCER));
    assert!(data_has_facets(&data, EnforcerBlockerType::BLOCKER));
    assert!(!data_has_facets(&data, EnforcerBlockerType(3)));
    assert!(!data_has_facets(&data, EnforcerBlockerType::NONE));
}

#[test]
fn get_facets_returns_the_painted_triangle_only() {
    let mesh = two_triangles();
    // Only triangle 0 is painted; triangle 1 carries no entry at all.
    let data = data_from_strings(&[(0, "4")]);
    let mut sel = TriangleSelector::new(&mesh);
    sel.deserialize(&data);

    let its = sel.get_facets(EnforcerBlockerType::ENFORCER);
    assert_eq!(its.indices.len(), 1);
    assert_eq!(its.vertices.len(), 3);
    // The one emitted face is triangle 0 = (0,0,0), (1,0,0), (1,1,0), remapped to 0,1,2.
    assert_eq!(its.indices[0], [0, 1, 2]);
    assert_eq!(its.vertices[0], v(0., 0., 0.));
    assert_eq!(its.vertices[1], v(1., 0., 0.));
    assert_eq!(its.vertices[2], v(1., 1., 0.));

    // The unpainted triangle is NONE, and asking for BLOCKER yields nothing.
    assert_eq!(sel.get_facets(EnforcerBlockerType::BLOCKER).indices.len(), 0);
    assert_eq!(sel.num_facets(EnforcerBlockerType::NONE), 1);
}

/// `"041"`: read right to left the nibbles are 1, 4, 0.
///
/// * `1` = `0b0001`: two low bits = 1 split side, so 2 children; `code >> 2` = 0 is the
///   special side, and the side actually split is `next_idx_modulo(special_side, 3)` = 1,
///   i.e. the edge v1 -> v2 = (1,0,0) -> (1,1,0). In this mesh that edge is a boundary.
/// * the children follow in *reverse* index order, because `deserialize` takes
///   `child_idx = total_children - processed_children - 1`. So `4` is child 1 (state 1) and
///   `0` is child 0 (state 0).
#[test]
fn a_split_triangle_decodes_to_one_painted_half() {
    let mesh = two_triangles();
    let data = data_from_strings(&[(0, "041")]);
    let mut sel = TriangleSelector::new(&mesh);
    sel.deserialize(&data);

    // Triangle 0 became two children; triangle 1 is untouched.
    assert_eq!(sel.num_facets(EnforcerBlockerType::ENFORCER), 1);
    assert_eq!(sel.num_facets(EnforcerBlockerType::NONE), 2);

    let its = sel.get_facets(EnforcerBlockerType::ENFORCER);
    assert_eq!(its.indices.len(), 1);
    // The split allocated the midpoint of the split edge, so the painted half must use a
    // vertex that is not one of the four original ones.
    let midpoint = v(1., 0.5, 0.);
    assert!(
        its.vertices.contains(&midpoint),
        "the painted half should touch the new midpoint, got {:?}",
        its.vertices
    );

    // The split edge is a boundary here, so there is no T-joint for a neighbour to
    // triangulate: strict and non-strict agree.
    assert_eq!(
        sel.get_facets_strict(EnforcerBlockerType::ENFORCER).indices.len(),
        1
    );
    assert_eq!(sel.get_facets_strict(EnforcerBlockerType::NONE).indices.len(), 2);
    assert_eq!(sel.get_facets(EnforcerBlockerType::NONE).indices.len(), 2);
}

/// The same split moved onto the *shared* edge, which is what makes `get_facets_strict`
/// differ from `get_facets` at all.
///
/// `"045"`: nibbles 5, 4, 0. `5` = `0b0101`: 1 split side, special side 1, so the side split
/// is `next_idx_modulo(1, 3)` = 2, the edge v2 -> v0 = (1,1,0) -> (0,0,0) — the diagonal
/// triangle 1 also owns. Triangle 1 is left unsplit in the tree but now has a T-joint
/// halfway along that edge, and `get_facets_strict` triangulates it; `get_facets` does not.
#[test]
fn get_facets_strict_triangulates_a_neighbours_t_joint() {
    let mesh = two_triangles();
    let data = data_from_strings(&[(0, "045")]);
    let mut sel = TriangleSelector::new(&mesh);
    sel.deserialize(&data);

    assert_eq!(sel.num_facets(EnforcerBlockerType::ENFORCER), 1);
    assert_eq!(sel.num_facets(EnforcerBlockerType::NONE), 2);

    let midpoint = v(0.5, 0.5, 0.);
    let enf = sel.get_facets(EnforcerBlockerType::ENFORCER);
    assert!(
        enf.vertices.contains(&midpoint),
        "the diagonal's midpoint should have been allocated"
    );

    // *Which* half is painted, not just how many. `perform_split` starts `verts_idxs` at the
    // special side, so for special side 1 on triangle (0,1,2) the children are
    // child[0] = (v1, v2, M) and child[1] = (M, v0, v1). The nibble order is reverse child
    // order, so the `4` belongs to child[1] — the half containing v0 = (0,0,0), not the one
    // containing v2 = (1,1,0). Reading the children forwards instead paints the other half,
    // with the same facet counts and the same midpoint, so only this assertion catches it.
    assert!(
        enf.vertices.contains(&v(0., 0., 0.)),
        "the painted half should be child[1], which owns v0; got {:?}",
        enf.vertices
    );
    assert!(
        !enf.vertices.contains(&v(1., 1., 0.)),
        "the painted half should not be child[0], which owns v2; got {:?}",
        enf.vertices
    );

    // Non-strict: one painted half, and the two unsplit faces, T-joint and all.
    assert_eq!(sel.get_facets(EnforcerBlockerType::ENFORCER).indices.len(), 1);
    assert_eq!(sel.get_facets(EnforcerBlockerType::NONE).indices.len(), 2);
    // Strict: triangle 1 is split in two across its T-joint, so NONE gains a face while the
    // painted half, which has no T-joint of its own, does not.
    assert_eq!(
        sel.get_facets_strict(EnforcerBlockerType::ENFORCER).indices.len(),
        1
    );
    assert_eq!(
        sel.get_facets_strict(EnforcerBlockerType::NONE).indices.len(),
        3,
        "one unsplit half of triangle 0 + triangle 1 split across its T-joint"
    );
}

/// The second nibble escape: `(code & 0b1100) == 0b1100` means "state is in the next nibble,
/// minus 3". `"38"` reads as nibbles 8, 3 -> wait: right to left gives 8 then 3. `8` =
/// `0b1000`: no split, `code >> 2` = 2 = BLOCKER. That is the plain form. The escape form is
/// `"1C"`: right to left gives nibbles 12 (`0b1100`) then 1, i.e. state = 1 + 3 = 4.
#[test]
fn the_second_nibble_escape_reads_states_above_two() {
    let mesh = two_triangles();
    let data = data_from_strings(&[(0, "1C")]);
    let mut sel = TriangleSelector::new(&mesh);
    sel.deserialize(&data);

    assert_eq!(sel.num_facets(EnforcerBlockerType(4)), 1);
    assert_eq!(sel.num_facets(EnforcerBlockerType::ENFORCER), 0);
    assert!(data_has_facets(&data, EnforcerBlockerType(4)));
    assert!(!data_has_facets(&data, EnforcerBlockerType(3)));
}

#[test]
fn used_states_follow_the_bitstream() {
    let data = data_from_strings(&[(0, "4"), (1, "1C")]);
    let used = data.extract_used_facet_states();
    assert_eq!(used, vec![EnforcerBlockerType(1), EnforcerBlockerType(4)]);

    // A split root contributes its children's states, not a state of its own: `"841"` is
    // nibbles 1, 4, 8 — a split root plus two leaves at states 1 and 2, and no state-0 leaf.
    let split = data_from_strings(&[(0, "841")]);
    assert_eq!(
        split.extract_used_facet_states(),
        vec![EnforcerBlockerType(1), EnforcerBlockerType(2)]
    );
}

#[test]
fn a_payload_naming_a_triangle_the_mesh_lacks_is_dropped_whole() {
    let mesh = two_triangles();
    // Triangle 7 does not exist in a two-triangle mesh. Upstream logs and returns, leaving
    // the selector in its reset state — including dropping the valid entry for triangle 0.
    let data = data_from_strings(&[(0, "4"), (7, "8")]);
    let mut sel = TriangleSelector::new(&mesh);
    sel.deserialize(&data);

    assert_eq!(sel.num_facets(EnforcerBlockerType::ENFORCER), 0);
    assert_eq!(sel.num_facets(EnforcerBlockerType::BLOCKER), 0);
    assert_eq!(sel.num_facets(EnforcerBlockerType::NONE), 2);
}

#[test]
fn an_empty_annotation_has_nothing() {
    let mesh = two_triangles();
    let data = TriangleSplittingData::new();
    assert!(data.is_empty());
    let mut sel = TriangleSelector::new(&mesh);
    sel.deserialize(&data);
    assert_eq!(sel.num_facets(EnforcerBlockerType::NONE), 2);
    assert!(!sel.has_facets(EnforcerBlockerType::ENFORCER));
    assert!(!data_has_facets(&data, EnforcerBlockerType::ENFORCER));
}

/// `FUZZY_SKIN`, `ENFORCER` and `Extruder1` are deliberately the same value upstream; a
/// reader that invented separate discriminants would mis-decode every painted file.
#[test]
fn the_state_aliases_are_the_same_value() {
    assert_eq!(EnforcerBlockerType::FUZZY_SKIN, EnforcerBlockerType::ENFORCER);
    assert_eq!(EnforcerBlockerType::EXTRUDER1, EnforcerBlockerType::ENFORCER);
    assert_eq!(EnforcerBlockerType::ENFORCER.as_i32(), 1);
    assert_eq!(EnforcerBlockerType::BLOCKER.as_i32(), 2);
    assert_eq!(EnforcerBlockerType::EXTRUDER_MAX.as_i32(), 16);
    assert_eq!(NUM_FACET_STATES, 17);
}

/// The round trip through the hexadecimal form, which is what the 3MF writer and reader
/// agree on. Not a port of a test upstream has; it pins the direction the reader needs.
#[test]
fn strings_round_trip_through_the_annotation() {
    for s in ["4", "8", "041", "1C", "841"] {
        let mut fa = FacetsAnnotation::default();
        fa.set_triangle_from_string(0, s);
        assert_eq!(fa.get_triangle_as_string(0), s, "round trip of {s:?}");
        // A triangle with no entry reads as the empty string.
        assert_eq!(fa.get_triangle_as_string(1), "");
    }
}
