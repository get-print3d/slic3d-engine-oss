//! Integration tests for the admesh port.
//!
//! Two sources:
//!
//! * `third_party/OrcaSlicer/tests/libslic3r/test_stl.cpp` -- upstream drives
//!   `Slic3r::load_stl(path, &Model)` and then asserts `mesh().size() == (20, 20, 20)`.
//!   `Model` / `TriangleMesh` are wave 2, so the same four cases (binary, ASCII LF,
//!   ASCII CRLF, nonstandard ASCII with text after the ending tags and unparsable
//!   normals) are driven through [`StlFile::open`] and assert `stats.size` instead.
//!   Upstream reads its fixtures from `tests/data/test_stl/`, which is not vendored;
//!   the ASCII variants here are produced from the 20 mm binary calibration cube in
//!   `tests/fixtures/accuracy_validation/`, which is the same shape upstream uses.
//!   The `Geräte/20mmbox-čřšřěá.stl` case (boost::nowide wide-char `fopen` on Windows)
//!   is covered by a non-ASCII temp path, since `std::fs` is already UTF-8 aware.
//!
//! * `third_party/OrcaSlicer/tests/libslic3r/test_indexed_triangle_set.cpp` -- every
//!   `TEST_CASE` there exercises `its_split`, `its_merge`, `its_merge_vertices`,
//!   `its_make_cube`, `its_make_sphere` or `QuadricEdgeCollapse`, all of which live in
//!   `libslic3r/TriangleMesh.hpp` / `QuadricEdgeCollapse.hpp` and none of which are part
//!   of admesh. They are therefore *skipped* here and belong to the `TriangleMesh` port.
//!   The only admesh entry points that file touches are `its_transform` and
//!   `its_write_obj`; both are covered below.

use slic3r_admesh::stl::{Facet, StlType, Vertex};
use slic3r_admesh::{stl_calculate_normal, stl_normalize_vector, RepairOptions, StlFile};

// ---------------------------------------------------------------------------
// helpers
// ---------------------------------------------------------------------------

fn fixture(name: &str) -> std::path::PathBuf {
    std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../tests/fixtures/accuracy_validation")
        .join(name)
}

/// A private scratch directory for this test binary.
fn scratch(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join("slic3r-admesh-tests");
    std::fs::create_dir_all(&dir).unwrap();
    dir.join(name)
}

/// The 20 mm calibration cube, as read from the binary fixture.
fn m1_cube() -> StlFile {
    StlFile::open(fixture("M1_calibration_cube_20mm.stl")).expect("M1 cube must load")
}

fn assert_size_20(stl: &StlFile) {
    let s = stl.stats.size;
    assert!(
        (s.x - 20.0).abs() < 1e-4 && (s.y - 20.0).abs() < 1e-4 && (s.z - 20.0).abs() < 1e-4,
        "size = ({}, {}, {}), expected (20, 20, 20)",
        s.x,
        s.y,
        s.z
    );
}

// ---------------------------------------------------------------------------
// M1_calibration_cube_20mm.stl
// ---------------------------------------------------------------------------

#[test]
fn m1_cube_binary_read() {
    let stl = m1_cube();
    // 684 bytes = 84 byte header + 12 * 50 byte facet records.
    assert_eq!(stl.stats.type_, StlType::Binary);
    assert_eq!(stl.stats.number_of_facets, 12);
    assert_eq!(stl.stats.original_num_facets, 12);
    assert_eq!(stl.facet_start.len(), 12);
    assert_eq!(stl.neighbors_start.len(), 12);
    // A box: 6 quads, 2 triangles each.
    assert_size_20(&stl);
    assert_eq!(stl.stats.min, Vertex::new(0.0, 0.0, 0.0));
    assert_eq!(stl.stats.max, Vertex::new(20.0, 20.0, 20.0));
    // bounding_diameter = |size| = sqrt(3) * 20.
    assert!((stl.stats.bounding_diameter - (3.0f32).sqrt() * 20.0).abs() < 1e-3);
    // stl_open never computes the volume; stl_calculate_volume does.
    assert_eq!(stl.stats.volume, -1.0);
}

#[test]
fn m1_cube_volume_is_8000() {
    let mut stl = m1_cube();
    stl.calculate_volume();
    assert!(
        (stl.stats.volume - 8000.0).abs() < 1e-3,
        "volume = {}, expected 8000 +/- 1e-3",
        stl.stats.volume
    );
    // stl_calculate_volume only reverses the mesh when the volume comes out negative.
    assert_eq!(stl.stats.facets_reversed, 0);
}

#[test]
fn m1_cube_is_one_closed_part() {
    let mut stl = m1_cube();
    stl.check_facets_exact();
    // A closed manifold box: every one of the 36 half edges finds its partner.
    assert_eq!(stl.stats.number_of_facets, 12);
    assert_eq!(stl.stats.degenerate_facets, 0);
    assert_eq!(stl.stats.connected_edges, 36);
    assert_eq!(stl.stats.connected_facets_1_edge, 12);
    assert_eq!(stl.stats.connected_facets_2_edge, 12);
    assert_eq!(stl.stats.connected_facets_3_edge, 12);
    assert!(stl.validate());

    stl.fix_normal_directions();
    assert_eq!(stl.stats.number_of_parts, 1);

    // Neighborship is self consistent: no edge is traversed backwards.
    let mismatches = stl.verify_neighbors();
    assert!(mismatches.is_empty(), "{mismatches:?}");
    assert_eq!(stl.stats.backwards_edges, 0);
}

#[test]
fn m1_cube_repair_is_a_no_op() {
    let before = m1_cube();
    let mut stl = before.clone();
    stl.repair(&RepairOptions::default()); // fixall

    // Nothing was added, removed, snapped or flipped.
    assert_eq!(stl.stats.number_of_facets, before.stats.number_of_facets);
    assert_eq!(stl.stats.facets_added, 0);
    assert_eq!(stl.stats.facets_removed, 0);
    assert_eq!(stl.stats.degenerate_facets, 0);
    assert_eq!(stl.stats.edges_fixed, 0);
    assert_eq!(stl.stats.facets_reversed, 0);
    assert_eq!(stl.stats.backwards_edges, 0);
    assert_eq!(stl.stats.number_of_parts, 1);
    // stl_repair records the pre-repair open edge histogram; all zero for a closed mesh.
    assert_eq!(stl.stats.facets_w_1_bad_edge, 0);
    assert_eq!(stl.stats.facets_w_2_bad_edge, 0);
    assert_eq!(stl.stats.facets_w_3_bad_edge, 0);
    assert_eq!(stl.stats.connected_facets_3_edge, 12);

    // Geometry is untouched, vertex for vertex.
    for (i, (a, b)) in before.facet_start.iter().zip(&stl.facet_start).enumerate() {
        assert_eq!(a.vertex, b.vertex, "facet {i} moved");
    }
    assert_eq!(stl.stats.min, before.stats.min);
    assert_eq!(stl.stats.max, before.stats.max);
    assert!((stl.stats.volume - 8000.0).abs() < 1e-3);
}

#[test]
fn m1_cube_shared_vertices() {
    let mut stl = m1_cube();
    stl.check_facets_exact();
    let its = stl.generate_shared_vertices();
    assert_eq!(its.indices.len(), 12);
    // A closed box has 8 corners; the fan traversal must find every duplicate.
    assert_eq!(its.vertices.len(), 8);
    assert!(its.indices.iter().flatten().all(|&i| (0..8).contains(&i)));
    assert!(stl.validate_with(Some(&its)));
    // Every indexed triangle reproduces the facet it came from.
    for f in 0..12 {
        for v in 0..3 {
            assert_eq!(its.get_vertex(f, v), stl.facet_start[f].vertex[v]);
        }
    }
    // Total surface area of a 20 mm cube = 6 * 400.
    let area: f32 = (0..12).map(|f| its.facet_area(f)).sum();
    assert!((area - 2400.0).abs() < 1e-2, "area = {area}");
}

// ---------------------------------------------------------------------------
// round trips
// ---------------------------------------------------------------------------

#[test]
fn ascii_round_trip_is_bit_exact() {
    let stl = m1_cube();
    let path = scratch("m1_roundtrip.stl");
    stl.write_ascii(&path, "cube").unwrap();

    let back = StlFile::open(&path).expect("written ASCII STL must load");
    assert_eq!(back.stats.type_, StlType::Ascii);
    assert_eq!(back.stats.number_of_facets, stl.stats.number_of_facets);
    // "% .8E" prints 9 significant digits, which round trips every f32 exactly.
    for i in 0..stl.facet_start.len() {
        assert_eq!(
            back.facet_start[i].vertex, stl.facet_start[i].vertex,
            "facet {i} vertices"
        );
        assert_eq!(
            back.facet_start[i].normal, stl.facet_start[i].normal,
            "facet {i} normal"
        );
    }
    assert_eq!(back.stats.min, stl.stats.min);
    assert_eq!(back.stats.max, stl.stats.max);
    assert_eq!(back.stats.size, stl.stats.size);
    // Writing the same mesh again must produce byte identical output.
    let mut a = Vec::new();
    let mut b = Vec::new();
    stl.write_ascii_to(&mut a, "cube").unwrap();
    back.write_ascii_to(&mut b, "cube").unwrap();
    assert_eq!(a, b);
}

#[test]
fn binary_round_trip_is_bit_exact() {
    let stl = m1_cube();
    let path = scratch("m1_roundtrip_bin.stl");
    stl.write_binary(&path, "cube").unwrap();
    let written = std::fs::read(&path).unwrap();
    assert_eq!(written.len(), 84 + 12 * 50);
    assert_eq!(&written[..4], b"cube");
    assert!(
        written[4..80].iter().all(|&b| b == 0),
        "label must be NUL padded to 80 bytes"
    );
    assert_eq!(u32::from_le_bytes(written[80..84].try_into().unwrap()), 12);

    let back = StlFile::open(&path).unwrap();
    assert_eq!(back.stats.type_, StlType::Binary);
    assert_eq!(back.facet_start, stl.facet_start);
    assert_eq!(back.stats.min, stl.stats.min);
    assert_eq!(back.stats.max, stl.stats.max);
}

#[test]
fn its_write_obj_round_trips_through_indices() {
    let mut stl = m1_cube();
    stl.check_facets_exact();
    let its = stl.generate_shared_vertices();
    let path = scratch("m1.obj");
    its.write_obj(&path).unwrap();
    let text = std::fs::read_to_string(&path).unwrap();
    // its_write_obj writes 1-based indices.
    assert_eq!(text.lines().filter(|l| l.starts_with("v ")).count(), 8);
    assert_eq!(text.lines().filter(|l| l.starts_with("f ")).count(), 12);
    assert!(text.lines().filter(|l| l.starts_with("f ")).all(|l| {
        l[2..]
            .split_whitespace()
            .all(|t| (1..=8).contains(&t.parse::<i32>().unwrap()))
    }));
}

// ---------------------------------------------------------------------------
// port of test_stl.cpp
// ---------------------------------------------------------------------------

/// `SCENARIO("Reading an STL file") / GIVEN("umlauts in the path of a binary STL file")`.
#[test]
fn read_binary_stl_with_non_ascii_path() {
    let stl = m1_cube();
    let dir = std::env::temp_dir().join("slic3r-admesh-tests").join("Geräte");
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("20mmbox-čřšřěá.stl");
    stl.write_binary(&path, "20mmbox").unwrap();
    let back = StlFile::open(&path).expect("load should succeed");
    assert_size_20(&back);
}

/// Render the mesh as an ASCII STL with the requested line ending.
fn ascii_with_line_endings(stl: &StlFile, crlf: bool) -> Vec<u8> {
    let mut buf = Vec::new();
    stl.write_ascii_to(&mut buf, "20mmbox").unwrap();
    if !crlf {
        return buf;
    }
    let mut out = Vec::with_capacity(buf.len() * 2);
    for b in buf {
        if b == b'\n' {
            out.push(b'\r');
        }
        out.push(b);
    }
    out
}

/// `GIVEN("in ASCII format") / WHEN("line endings LF")`.
#[test]
fn read_ascii_stl_lf() {
    let path = scratch("20mmbox-LF.stl");
    std::fs::write(&path, ascii_with_line_endings(&m1_cube(), false)).unwrap();
    let stl = StlFile::open(&path).expect("load should succeed");
    assert_eq!(stl.stats.type_, StlType::Ascii);
    assert_eq!(stl.stats.number_of_facets, 12);
    assert_size_20(&stl);
}

/// `WHEN("line endings CRLF")`. `stl_open_count_facets` reopens the file in text mode, so
/// the `\r` must not reach the facet count nor the header.
#[test]
fn read_ascii_stl_crlf() {
    let path = scratch("20mmbox-CRLF.stl");
    std::fs::write(&path, ascii_with_line_endings(&m1_cube(), true)).unwrap();
    let stl = StlFile::open(&path).expect("load should succeed");
    assert_eq!(stl.stats.type_, StlType::Ascii);
    assert_eq!(stl.stats.number_of_facets, 12);
    assert_size_20(&stl);
    assert_eq!(stl.stats.header_str(), "solid  20mmbox");
}

// Skipped, exactly as upstream `#if 0`s it out: "ASCII STLs ending with just carriage
// returns are not supported. These were used by the old Macs".

/// `WHEN("nonstandard STL file (text after ending tags, invalid normals, for example
/// infinities)")`.
#[test]
fn read_ascii_stl_nonstandard() {
    let cube = m1_cube();
    let mut text = String::from("solid  20mmbox\n");
    for (i, f) in cube.facet_start.iter().enumerate() {
        // Rotate through the three ways a normal can be unusable.
        let normal = match i % 3 {
            0 => "inf inf inf".to_string(),
            1 => "nan nan nan".to_string(),
            // Not a number at all: upstream's sscanf fails and the normal is zeroed.
            _ => "garbage garbage garbage".to_string(),
        };
        text.push_str(&format!("  facet normal {normal}\n"));
        text.push_str("    outer loop\n");
        for v in &f.vertex {
            text.push_str(&format!("      vertex {:.8e} {:.8e} {:.8e}\n", v.x, v.y, v.z));
        }
        // Some G-code generators tend to produce text after "endloop" and "endfacet".
        text.push_str("    endloop trailing junk\n");
        text.push_str("  endfacet more junk\n");
    }
    text.push_str("endsolid  20mmbox\n");

    let path = scratch("20mmbox-nonstandard.stl");
    std::fs::write(&path, &text).unwrap();
    let stl = StlFile::open(&path).expect("load should succeed");
    assert_eq!(stl.stats.number_of_facets, 12);
    assert_size_20(&stl);
    for (i, f) in stl.facet_start.iter().enumerate() {
        match i % 3 {
            0 => assert!(f.normal.x.is_infinite(), "facet {i}: inf normal is kept verbatim"),
            1 => assert!(f.normal.x.is_nan(), "facet {i}: nan normal is kept verbatim"),
            _ => assert_eq!(f.normal, Vertex::zero(), "facet {i}: mangled normal is zeroed"),
        }
    }
}

// ---------------------------------------------------------------------------
// stl_open error paths
// ---------------------------------------------------------------------------

#[test]
fn open_rejects_missing_empty_and_wrong_sized_files() {
    // "Couldn't open <file> for reading"
    assert!(StlFile::open(scratch("does-not-exist.stl")).is_err());

    // "The input is an empty file": fewer than 84 + 128 bytes to sniff.
    let short = scratch("short.stl");
    std::fs::write(&short, vec![0u8; 100]).unwrap();
    assert!(StlFile::open(&short).is_err());

    // "The file has the wrong size": a binary STL whose length is not 84 + n * 50.
    let mut bytes = std::fs::read(fixture("M1_calibration_cube_20mm.stl")).unwrap();
    bytes.push(0);
    let bad = scratch("wrong-size.stl");
    std::fs::write(&bad, &bytes).unwrap();
    assert!(StlFile::open(&bad).is_err());
}

#[test]
fn binary_reader_is_little_endian_on_every_host() {
    // One facet whose components are recognisable little-endian bit patterns, padded out
    // to the 284 byte minimum admesh accepts.
    let mut bytes = vec![0u8; 84];
    bytes[80..84].copy_from_slice(&4u32.to_le_bytes());
    for k in 0..4u32 {
        let f = Facet::new(
            Vertex::new(0.0, 0.0, 1.0),
            [
                Vertex::new(k as f32, 0.0, 0.0),
                Vertex::new(1.0, 2.0, 3.0),
                Vertex::new(-1.5, 0.25, 1e10),
            ],
        );
        bytes.extend_from_slice(&f.to_le_bytes());
    }
    assert_eq!(bytes.len(), 284);
    let stl = StlFile::from_bytes(&bytes).unwrap();
    assert_eq!(stl.stats.type_, StlType::Binary);
    assert_eq!(stl.stats.number_of_facets, 4);
    assert_eq!(stl.facet_start[2].vertex[0], Vertex::new(2.0, 0.0, 0.0));
    assert_eq!(stl.facet_start[0].vertex[2], Vertex::new(-1.5, 0.25, 1e10));
    assert_eq!(stl.facet_start[0].normal, Vertex::new(0.0, 0.0, 1.0));
}

// ---------------------------------------------------------------------------
// repair on a damaged mesh
// ---------------------------------------------------------------------------

/// The 20 mm cube with its last facet deleted: one triangular hole bounded by three open
/// edges, each belonging to a different (still otherwise connected) facet.
fn cube_with_missing_facet() -> StlFile {
    let mut stl = m1_cube();
    stl.facet_start.pop();
    stl.neighbors_start.pop();
    stl.stats.number_of_facets -= 1;
    stl.stats.original_num_facets -= 1;
    stl
}

/// Traced from `stl_check_facets_exact`: with facet 11 gone, 33 half edges remain. Thirty
/// of them pair up (15 matches, `connected_edges += 2` each) and three stay open, one on
/// each of the three facets that used to border the removed one.
#[test]
fn missing_facet_exact_check_counters() {
    let mut stl = cube_with_missing_facet();
    stl.check_facets_exact();

    assert_eq!(stl.stats.number_of_facets, 11);
    assert_eq!(stl.stats.degenerate_facets, 0);
    assert_eq!(stl.stats.facets_removed, 0);
    assert_eq!(stl.stats.connected_edges, 30);
    // Every remaining facet keeps at least two neighbors; three lose their third.
    assert_eq!(stl.stats.connected_facets_1_edge, 11);
    assert_eq!(stl.stats.connected_facets_2_edge, 11);
    assert_eq!(stl.stats.connected_facets_3_edge, 8);

    let open: usize = (0..11)
        .map(|i| {
            stl.neighbors_start[i]
                .neighbor
                .iter()
                .filter(|&&n| n == -1)
                .count()
        })
        .sum();
    assert_eq!(open, 3, "exactly three open edges bound the hole");
}

/// Traced from `stl_fill_holes`: the fan walk starting at the first open edge reaches the
/// other two, emitting a single triangle whose three edges then match the three entries
/// already in the hash table, so every facet ends up fully connected.
#[test]
fn missing_facet_fill_holes_adds_exactly_one_facet() {
    let mut stl = cube_with_missing_facet();
    stl.check_facets_exact();
    stl.fill_holes();

    assert_eq!(stl.stats.facets_added, 1);
    assert_eq!(stl.stats.number_of_facets, 12);
    assert_eq!(stl.facet_start.len(), 12);
    assert_eq!(stl.neighbors_start.len(), 12);
    // stl_fill_holes connects the new facet through insert_edge_exact.
    assert_eq!(stl.stats.connected_facets_3_edge, 12);
    assert_eq!(stl.stats.connected_facets_2_edge, 12);
    assert_eq!(stl.stats.connected_facets_1_edge, 12);
    assert!(stl.validate());

    // The patch reproduces the removed triangle (same three corners, in some rotation).
    let original = m1_cube().facet_start[11].vertex;
    let patch = stl.facet_start[11].vertex;
    for v in original {
        assert!(patch.contains(&v), "patch {patch:?} is missing corner {v:?}");
    }
    // stl_add_facet leaves the normal at zero; stl_fix_normal_values fills it in.
    assert_eq!(stl.facet_start[11].normal, Vertex::zero());
    stl.fix_normal_values();
    let mut n = stl_calculate_normal(&stl.facet_start[11]);
    stl_normalize_vector(&mut n);
    assert_eq!(stl.facet_start[11].normal, n);
}

/// `stl_repair` end to end on the damaged mesh. The nearby tolerance is pinned to a value
/// far below the mesh resolution so `stl_check_facets_nearby` is a no-op and the hole is
/// closed by `stl_fill_holes` alone (with the default `shortest_edge` tolerance the grid
/// cells of a 20 mm cube are 20 mm wide and every corner collapses).
#[test]
fn missing_facet_full_repair_closes_the_hole() {
    let mut stl = cube_with_missing_facet();
    stl.repair(&RepairOptions {
        tolerance: Some(1e-6),
        increment: Some(0.0),
        ..Default::default()
    });

    assert_eq!(stl.stats.number_of_facets, 12);
    assert_eq!(stl.stats.facets_added, 1);
    assert_eq!(stl.stats.facets_removed, 0);
    assert_eq!(
        stl.stats.edges_fixed, 0,
        "the three open edges have distinct keys"
    );
    assert_eq!(stl.stats.number_of_parts, 1);
    assert_eq!(stl.stats.backwards_edges, 0);
    // The pre-repair histogram recorded by stl_repair after the exact check.
    assert_eq!(stl.stats.facets_w_1_bad_edge, 3);
    assert_eq!(stl.stats.facets_w_2_bad_edge, 0);
    assert_eq!(stl.stats.facets_w_3_bad_edge, 0);
    // The hole is closed, so the volume is the full cube again.
    assert!(
        (stl.stats.volume - 8000.0).abs() < 1e-3,
        "volume = {}",
        stl.stats.volume
    );
    assert!(stl.validate());
}

/// `stl_check_facets_exact` removes facets with two identical vertices before hashing.
#[test]
fn degenerate_facets_are_removed_by_the_exact_check() {
    let mut stl = m1_cube();
    let mut facets = stl.facet_start.clone();
    // Two degenerate triangles: one edge collapsed, and one point.
    let p = Vertex::new(1.0, 2.0, 3.0);
    facets.push(Facet::new(Vertex::zero(), [p, p, Vertex::new(4.0, 5.0, 6.0)]));
    facets.push(Facet::new(Vertex::zero(), [p, p, p]));
    stl = StlFile::from_facets(facets);
    assert_eq!(stl.stats.number_of_facets, 14);

    stl.check_facets_exact();
    assert_eq!(stl.stats.degenerate_facets, 2);
    assert_eq!(stl.stats.facets_removed, 2);
    assert_eq!(stl.stats.number_of_facets, 12);
    assert_eq!(stl.facet_start.len(), 12);
    assert_eq!(stl.stats.connected_facets_3_edge, 12);
}

/// `stl_remove_unconnected_facets`: a facet sharing no edge with the rest is dropped.
#[test]
fn unconnected_facets_are_removed() {
    let mut facets = m1_cube().facet_start;
    facets.push(Facet::new(
        Vertex::new(0.0, 0.0, 1.0),
        [
            Vertex::new(100.0, 100.0, 100.0),
            Vertex::new(101.0, 100.0, 100.0),
            Vertex::new(100.0, 101.0, 100.0),
        ],
    ));
    let mut stl = StlFile::from_facets(facets);
    stl.check_facets_exact();
    assert_eq!(
        stl.stats.connected_facets_1_edge, 12,
        "the stray facet has no neighbor"
    );

    stl.remove_unconnected_facets();
    assert_eq!(stl.stats.number_of_facets, 12);
    assert_eq!(stl.stats.facets_removed, 1);
    assert_eq!(stl.stats.degenerate_facets, 0);
    assert_eq!(stl.stats.connected_facets_3_edge, 12);
    assert!(stl.validate());
}

/// Two disjoint boxes: `stl_fix_normal_directions` counts them as two patches.
#[test]
fn number_of_parts_counts_disjoint_patches() {
    let cube = m1_cube();
    let mut facets = cube.facet_start.clone();
    let shift = Vertex::new(100.0, 0.0, 0.0);
    for f in &cube.facet_start {
        let mut g = *f;
        for v in &mut g.vertex {
            *v += shift;
        }
        facets.push(g);
    }
    let mut stl = StlFile::from_facets(facets);
    stl.check_facets_exact();
    assert_eq!(stl.stats.connected_facets_3_edge, 24);
    stl.fix_normal_directions();
    assert_eq!(stl.stats.number_of_parts, 2);
}

// ---------------------------------------------------------------------------
// normals, reversal, volume sign
// ---------------------------------------------------------------------------

#[test]
fn reverse_all_facets_flips_the_volume_sign() {
    let mut stl = m1_cube();
    stl.check_facets_exact();
    stl.calculate_volume();
    let volume = stl.stats.volume;
    assert!((volume - 8000.0).abs() < 1e-3);

    stl.reverse_all_facets();
    assert_eq!(stl.stats.facets_reversed, 12);
    // Recomputing now yields a negative volume, which stl_calculate_volume corrects by
    // reversing everything back.
    stl.calculate_volume();
    assert!((stl.stats.volume - 8000.0).abs() < 1e-3);
    assert_eq!(stl.stats.facets_reversed, 24);
    assert!(stl.validate());
}

#[test]
fn fix_normal_values_recomputes_wrong_normals() {
    let mut stl = m1_cube();
    for f in &mut stl.facet_start {
        f.normal = Vertex::new(0.5, 0.5, 0.5); // far outside the 0.001 tolerance
    }
    stl.fix_normal_values();
    assert_eq!(stl.stats.normals_fixed, 12);
    for f in &stl.facet_start {
        let mut n = stl_calculate_normal(f);
        stl_normalize_vector(&mut n);
        assert_eq!(f.normal, n);
        assert!((f.normal.norm() - 1.0).abs() < 1e-6);
    }
}

#[test]
fn calculate_normal_and_normalize_match_upstream() {
    let f = Facet::new(
        Vertex::zero(),
        [
            Vertex::new(0.0, 0.0, 0.0),
            Vertex::new(2.0, 0.0, 0.0),
            Vertex::new(0.0, 3.0, 0.0),
        ],
    );
    // (v1 - v0) x (v2 - v0) = (2,0,0) x (0,3,0) = (0,0,6)
    let mut n = stl_calculate_normal(&f);
    assert_eq!(n, Vertex::new(0.0, 0.0, 6.0));
    stl_normalize_vector(&mut n);
    assert_eq!(n, Vertex::new(0.0, 0.0, 1.0));
    // Below 1e-12 the vector is zeroed rather than normalized.
    let mut tiny = Vertex::new(1e-20, 0.0, 0.0);
    stl_normalize_vector(&mut tiny);
    assert_eq!(tiny, Vertex::zero());
}

// ---------------------------------------------------------------------------
// transforms (util.cpp / the inline templates of stl.h)
// ---------------------------------------------------------------------------

#[test]
fn translate_scale_and_get_size() {
    let mut stl = m1_cube();
    stl.translate(5.0, -5.0, 0.0);
    assert_eq!(stl.stats.min, Vertex::new(5.0, -5.0, 0.0));
    assert_eq!(stl.stats.max, Vertex::new(25.0, 15.0, 20.0));
    stl.get_size();
    assert_size_20(&stl);

    stl.translate_relative(-5.0, 5.0, 0.0);
    assert_eq!(stl.stats.min, Vertex::new(0.0, 0.0, 0.0));

    stl.calculate_volume();
    stl.scale(2.0);
    assert_eq!(stl.stats.max, Vertex::new(40.0, 40.0, 40.0));
    // stl_scale_versor scales a known positive volume by the product of the versor.
    assert!(
        (stl.stats.volume - 64000.0).abs() < 1e-1,
        "volume = {}",
        stl.stats.volume
    );
    stl.get_size();
    assert_eq!(stl.stats.size, Vertex::new(40.0, 40.0, 40.0));
}

#[test]
fn rotate_z_by_90_degrees() {
    let mut stl = m1_cube();
    stl.rotate_z(90.0);
    // The cube spanned [0,20]^3; rotating about the origin puts x into [-20,0].
    assert!(
        (stl.stats.min.x + 20.0).abs() < 1e-4,
        "min.x = {}",
        stl.stats.min.x
    );
    assert!(stl.stats.max.x.abs() < 1e-4);
    assert_size_20(&stl);
    // stl_rotate_* recalculate every normal.
    for f in &stl.facet_start {
        assert!((f.normal.norm() - 1.0).abs() < 1e-5);
    }
    // Four 90 degree turns are the identity to within float rounding.
    for _ in 0..3 {
        stl.rotate_z(90.0);
    }
    let original = m1_cube();
    for (a, b) in stl.facet_start.iter().zip(&original.facet_start) {
        for (u, v) in a.vertex.iter().zip(&b.vertex) {
            assert!((u.x - v.x).abs() < 1e-3 && (u.y - v.y).abs() < 1e-3 && (u.z - v.z).abs() < 1e-3);
        }
    }
}

#[test]
fn mirror_keeps_the_facets_reversed_counter_untouched() {
    let mut stl = m1_cube();
    stl.mirror_yz();
    // "for not altering stats": stl_mirror_* subtract the reversal they just performed.
    assert_eq!(stl.stats.facets_reversed, 0);
    assert_eq!(stl.stats.min, Vertex::new(-20.0, 0.0, 0.0));
    assert_eq!(stl.stats.max, Vertex::new(0.0, 20.0, 20.0));
    // Mirroring plus the reversal keeps the volume positive.
    stl.calculate_volume();
    assert!(
        (stl.stats.volume - 8000.0).abs() < 1e-3,
        "volume = {}",
        stl.stats.volume
    );
}

#[test]
fn transform_affine_matches_translate_and_scale() {
    let mut stl = m1_cube();
    // Row major affine: scale by 2 then translate by (1, 2, 3).
    let t = [
        [2.0, 0.0, 0.0, 1.0],
        [0.0, 2.0, 0.0, 2.0],
        [0.0, 0.0, 2.0, 3.0],
        [0.0, 0.0, 0.0, 1.0],
    ];
    stl.transform_affine(&t);
    assert_eq!(stl.stats.min, Vertex::new(1.0, 2.0, 3.0));
    assert_eq!(stl.stats.max, Vertex::new(41.0, 42.0, 43.0));
    assert_eq!(stl.stats.size, Vertex::new(40.0, 40.0, 40.0));
    // The inverse transpose of a uniform scale is a uniform scale, so normals shrink by 2
    // and must be renormalized by the caller (upstream behaves the same way).
    for f in &stl.facet_start {
        assert!((f.normal.norm() - 0.5).abs() < 1e-5, "normal = {:?}", f.normal);
    }
}

/// The only admesh entry point `test_indexed_triangle_set.cpp` exercises directly.
#[test]
fn its_transform_and_translate() {
    let mut stl = m1_cube();
    stl.check_facets_exact();
    let mut its = stl.generate_shared_vertices();
    let before = its.vertices.clone();

    its.translate(Vertex::new(-5.0, 0.0, 0.0));
    for (a, b) in its.vertices.iter().zip(&before) {
        assert_eq!(*a, Vertex::new(b.x - 5.0, b.y, b.z));
    }

    // its_transform(its, m, fix_left_handed): a negative determinant swaps i[0] and i[1].
    let indices_before = its.indices.clone();
    let mirror = [[-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    its.transform_3x3(&mirror, true);
    for (a, b) in its.indices.iter().zip(&indices_before) {
        assert_eq!(*a, [b[1], b[0], b[2]]);
    }
    // Without the flag the winding is left alone.
    let indices_before = its.indices.clone();
    its.transform_3x3(&mirror, false);
    assert_eq!(its.indices, indices_before);
}

// ---------------------------------------------------------------------------
// stats reporting
// ---------------------------------------------------------------------------

#[test]
fn stats_out_reports_the_repaired_mesh() {
    let mut stl = cube_with_missing_facet();
    stl.repair(&RepairOptions {
        tolerance: Some(1e-6),
        increment: Some(0.0),
        ..Default::default()
    });
    let mut out = Vec::new();
    stl.stats_out(&mut out, "cube.stl").unwrap();
    let text = String::from_utf8(out).unwrap();
    assert!(text.contains("Input file         : cube.stl"), "{text}");
    assert!(text.contains("File type          : Binary STL file"), "{text}");
    assert!(
        text.contains("Number of facets                 :    11                  12"),
        "{text}"
    );
    assert!(
        text.contains("Facets with 1 disconnected edge  :     3                   0"),
        "{text}"
    );
    assert!(text.contains("Facets added          :     1"), "{text}");
    assert!(text.contains("Number of parts       :     1"), "{text}");
}
