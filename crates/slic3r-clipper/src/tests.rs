//! Tests for the Clipper port. Expected values are derived from the algorithm
//! itself (exact integer geometry where the inputs are axis aligned) or ported
//! from third_party/OrcaSlicer/tests/libslic3r/test_clipper_offset.cpp and
//! test_clipper_utils.cpp where the assertion reaches the Clipper layer.

use std::f64::consts::PI;

use crate::*;

type P2 = IntPoint;
type P3 = IntPointZ;

fn pt(x: CInt, y: CInt) -> P2 {
    IntPoint2::new(x, y)
}

fn path(pts: &[(CInt, CInt)]) -> Path<P2> {
    pts.iter().map(|&(x, y)| pt(x, y)).collect()
}

/// CCW (positive area) axis aligned square.
fn square(x0: CInt, y0: CInt, x1: CInt, y1: CInt) -> Path<P2> {
    path(&[(x0, y0), (x1, y0), (x1, y1), (x0, y1)])
}

/// CW (negative area) axis aligned square, i.e. a hole.
fn hole(x0: CInt, y0: CInt, x1: CInt, y1: CInt) -> Path<P2> {
    let mut p = square(x0, y0, x1, y1);
    reverse_path(&mut p);
    p
}

fn clip(
    subject: &[Path<P2>],
    clip: &[Path<P2>],
    clip_type: ClipType,
    fill_type: PolyFillType,
    strictly_simple: bool,
) -> Paths<P2> {
    let mut c = Clipper::<P2>::new();
    c.set_strictly_simple(strictly_simple);
    c.add_paths(subject, PolyType::Subject, true).unwrap();
    c.add_paths(clip, PolyType::Clip, true).unwrap();
    let mut solution = Paths::new();
    assert!(c.execute(clip_type, &mut solution, fill_type, fill_type).unwrap());
    solution
}

fn total_area<P: ClipperPoint>(paths: &[Path<P>]) -> f64 {
    paths.iter().map(|p| area(p)).sum()
}

fn assert_approx(actual: f64, expected: f64, rel: f64) {
    let tol = expected.abs().max(1.0) * rel;
    assert!(
        (actual - expected).abs() <= tol,
        "expected {expected} ± {tol}, got {actual}"
    );
}

/// Compare two closed paths as cyclic sequences (same orientation).
fn same_ring(a: &[P2], b: &[P2]) -> bool {
    a.len() == b.len()
        && !a.is_empty()
        && (0..a.len()).any(|s| (0..a.len()).all(|i| a[(s + i) % a.len()] == b[i]))
}

// ---------------------------------------------------------------------------
// Boolean operations
// ---------------------------------------------------------------------------

#[test]
fn boolean_ops_on_overlapping_squares() {
    let a = [square(0, 0, 10, 10)];
    let b = [square(5, 5, 15, 15)];

    let union = clip(&a, &b, ClipType::Union, PolyFillType::NonZero, false);
    assert_eq!(union.len(), 1);
    assert_eq!(union[0].len(), 8);
    assert_eq!(area(&union[0]), 175.0);
    assert!(orientation(&union[0]));

    let inter = clip(&a, &b, ClipType::Intersection, PolyFillType::NonZero, false);
    assert_eq!(inter.len(), 1);
    assert!(same_ring(&inter[0], &square(5, 5, 10, 10)));

    let diff = clip(&a, &b, ClipType::Difference, PolyFillType::NonZero, false);
    assert_eq!(diff.len(), 1);
    assert!(same_ring(
        &diff[0],
        &path(&[(0, 0), (10, 0), (10, 5), (5, 5), (5, 10), (0, 10)])
    ));

    let xor = clip(&a, &b, ClipType::Xor, PolyFillType::NonZero, false);
    assert_eq!(xor.len(), 2);
    assert!(xor.iter().all(|p| p.len() == 6 && area(p) == 75.0));
}

#[test]
fn boolean_ops_on_rectangles_with_holes() {
    // Subject: 20x20 box with a 10x10 hole; clip: 20x20 box overlapping the corner.
    let subject = [square(0, 0, 20, 20), hole(5, 5, 15, 15)];
    let clip_paths = [square(10, 10, 30, 30)];
    for fill in [PolyFillType::EvenOdd, PolyFillType::NonZero] {
        let union = clip(&subject, &clip_paths, ClipType::Union, fill, false);
        assert_eq!(union.len(), 2);
        let outer = union.iter().find(|p| area(p) > 0.0).unwrap();
        let inner = union.iter().find(|p| area(p) < 0.0).unwrap();
        assert_eq!(outer.len(), 8);
        assert_eq!(area(outer), 700.0);
        assert!(same_ring(
            inner,
            &path(&[(5, 5), (5, 15), (10, 15), (10, 10), (15, 10), (15, 5)])
        ));

        let inter = clip(&subject, &clip_paths, ClipType::Intersection, fill, false);
        assert_eq!(inter.len(), 1);
        assert!(same_ring(
            &inter[0],
            &path(&[(15, 10), (20, 10), (20, 20), (10, 20), (10, 15), (15, 15)])
        ));

        let diff = clip(&subject, &clip_paths, ClipType::Difference, fill, false);
        assert_eq!(diff.len(), 1);
        assert!(same_ring(
            &diff[0],
            &path(&[
                (0, 0),
                (20, 0),
                (20, 10),
                (15, 10),
                (15, 5),
                (5, 5),
                (5, 15),
                (10, 15),
                (10, 20),
                (0, 20)
            ])
        ));

        // XOR = (A\B) + (B\A). Clipper resolves this into two outer contours and
        // one hole: the 20x20 box minus the staircase covered by the clip (325),
        // the part of the clip outside the box (300), and the part of the box's
        // hole that the clip does not cover (-75). 325 + 300 - 75 == 550.
        let xor = clip(&subject, &clip_paths, ClipType::Xor, fill, true);
        assert_eq!(total_area(&xor), 550.0);
        assert_eq!(xor.len(), 3);
        assert_eq!(xor.iter().filter(|p| area(p) > 0.0).count(), 2);
        let hole_contour = xor.iter().find(|p| area(p) < 0.0).unwrap();
        assert_eq!(area(hole_contour), -75.0);
        assert!(same_ring(
            hole_contour,
            &path(&[(5, 5), (5, 15), (10, 15), (10, 10), (15, 10), (15, 5)])
        ));
        assert!(xor.iter().any(|p| area(p) == 300.0
            && same_ring(
                p,
                &path(&[(30, 30), (10, 30), (10, 20), (20, 20), (20, 10), (30, 10)])
            )));
        assert!(xor.iter().any(|p| area(p) == 325.0
            && same_ring(
                p,
                &path(&[
                    (20, 10),
                    (15, 10),
                    (15, 15),
                    (10, 15),
                    (10, 20),
                    (0, 20),
                    (0, 0),
                    (20, 0)
                ])
            )));
    }
}

#[test]
fn self_intersecting_polygon_under_each_fill_type() {
    // Bow-tie: the left lobe winds positively, the right lobe negatively.
    let bowtie = [path(&[(0, 0), (10, 10), (10, 0), (0, 10)])];
    let left = pt(1, 5);
    let right = pt(9, 5);
    let contains = |paths: &Paths<P2>, p: &P2| paths.iter().any(|path| point_in_polygon(p, path) > 0);

    for fill in [PolyFillType::EvenOdd, PolyFillType::NonZero] {
        let out = clip(&bowtie, &[], ClipType::Union, fill, false);
        assert_eq!(out.len(), 2, "{fill:?}");
        assert!(out.iter().all(|p| p.len() == 3 && area(p) == 25.0));
        assert!(contains(&out, &left) && contains(&out, &right));
    }
    let out = clip(&bowtie, &[], ClipType::Union, PolyFillType::Positive, false);
    assert_eq!(out.len(), 1);
    assert!(same_ring(&out[0], &path(&[(0, 0), (5, 5), (0, 10)])));
    assert!(contains(&out, &left) && !contains(&out, &right));

    let out = clip(&bowtie, &[], ClipType::Union, PolyFillType::Negative, false);
    assert_eq!(out.len(), 1);
    assert!(same_ring(&out[0], &path(&[(5, 5), (10, 0), (10, 10)])));
    assert!(!contains(&out, &left) && contains(&out, &right));
}

#[test]
fn strictly_simple_splits_touching_lobes() {
    // Two triangles sharing the vertex (5,5): one weakly simple polygon.
    let pinched = [path(&[(0, 0), (10, 0), (5, 5), (10, 10), (0, 10), (5, 5)])];
    let loose = clip(&pinched, &[], ClipType::Union, PolyFillType::NonZero, false);
    assert_eq!(total_area(&loose), 50.0);
    let strict = clip(&pinched, &[], ClipType::Union, PolyFillType::NonZero, true);
    assert_eq!(strict.len(), 2);
    assert!(strict.iter().all(|p| p.len() == 3 && area(p) == 25.0));
    // The Clipper(initOptions) constructor flag is equivalent.
    let mut c = Clipper::<P2>::with_init_options(IO_STRICTLY_SIMPLE);
    assert!(c.strictly_simple());
    c.add_paths(&pinched, PolyType::Subject, true).unwrap();
    let mut out = Paths::new();
    c.execute(
        ClipType::Union,
        &mut out,
        PolyFillType::NonZero,
        PolyFillType::NonZero,
    )
    .unwrap();
    assert_eq!(out.len(), 2);
}

#[test]
fn preserve_collinear_keeps_inner_vertices() {
    let with_mid = [path(&[(0, 0), (5, 0), (10, 0), (10, 10), (0, 10)])];
    let out = clip(&with_mid, &[], ClipType::Union, PolyFillType::NonZero, false);
    assert_eq!(out[0].len(), 4);

    let mut c = Clipper::<P2>::with_init_options(IO_PRESERVE_COLLINEAR);
    assert!(c.preserve_collinear());
    c.add_paths(&with_mid, PolyType::Subject, true).unwrap();
    let mut out = Paths::new();
    c.execute(
        ClipType::Union,
        &mut out,
        PolyFillType::NonZero,
        PolyFillType::NonZero,
    )
    .unwrap();
    assert_eq!(out.len(), 1);
    assert_eq!(out[0].len(), 5);
    assert!(out[0].contains(&pt(5, 0)));
}

#[test]
fn reverse_solution_flips_orientation() {
    let mut c = Clipper::<P2>::with_init_options(IO_REVERSE_SOLUTION);
    assert!(c.reverse_solution());
    c.add_path(&square(0, 0, 10, 10), PolyType::Subject, true)
        .unwrap();
    c.add_path(&hole(2, 2, 8, 8), PolyType::Subject, true).unwrap();
    let mut out = Paths::new();
    c.execute(
        ClipType::Union,
        &mut out,
        PolyFillType::EvenOdd,
        PolyFillType::EvenOdd,
    )
    .unwrap();
    assert_eq!(out.len(), 2);
    let areas: Vec<f64> = out.iter().map(|p| area(p)).collect();
    assert!(areas.contains(&-100.0) && areas.contains(&36.0));
}

#[test]
fn degenerate_inputs_and_errors() {
    let mut c = Clipper::<P2>::new();
    // Fewer than three distinct points: no edges are added.
    assert!(!c
        .add_path(&path(&[(0, 0), (1, 1)]), PolyType::Subject, true)
        .unwrap());
    assert!(!c
        .add_path(&path(&[(0, 0), (0, 0), (0, 0)]), PolyType::Subject, true)
        .unwrap());
    // A totally flat closed path contributes nothing.
    assert!(!c
        .add_path(&path(&[(0, 0), (5, 0), (10, 0)]), PolyType::Subject, true)
        .unwrap());
    assert!(!c.add_paths(Paths::<P2>::new(), PolyType::Subject, true).unwrap());
    // Open clip paths are rejected.
    assert_eq!(
        c.add_path(&path(&[(0, 0), (10, 0)]), PolyType::Clip, false),
        Err(ClipperError::OpenPathsMustBeSubject)
    );
    // Coordinates beyond hiRange are rejected.
    assert_eq!(
        c.add_path(
            &path(&[(0, 0), (HI_RANGE + 1, 0), (0, 5)]),
            PolyType::Subject,
            true
        ),
        Err(ClipperError::CoordinateOutsideAllowedRange)
    );
    // Nothing was added: an empty solution.
    let mut out = vec![square(0, 0, 1, 1)];
    assert!(c
        .execute(
            ClipType::Union,
            &mut out,
            PolyFillType::NonZero,
            PolyFillType::NonZero
        )
        .unwrap());
    assert!(out.is_empty());
    assert_eq!(c.get_bounds(), IntRect::default());
    assert_eq!(ClipperError::DoMaximaError.to_string(), "DoMaxima error");
}

#[test]
fn full_range_coordinates_use_exact_arithmetic() {
    // Beyond loRange the 128-bit slope comparisons are used; results must still be exact.
    let big = LO_RANGE * 4;
    let a = [square(0, 0, big, big)];
    let b = [square(big / 2, big / 2, big + big / 2, big + big / 2)];
    let inter = clip(&a, &b, ClipType::Intersection, PolyFillType::NonZero, false);
    assert_eq!(inter.len(), 1);
    assert!(same_ring(&inter[0], &square(big / 2, big / 2, big, big)));
    let union = clip(&a, &b, ClipType::Union, PolyFillType::NonZero, false);
    assert_eq!(union.len(), 1);
    assert_eq!(union[0].len(), 8);
}

#[test]
fn get_bounds_covers_all_paths() {
    let mut c = Clipper::<P2>::new();
    c.add_path(&square(-3, -7, 4, 9), PolyType::Subject, true)
        .unwrap();
    c.add_path(&path(&[(10, 2), (12, 20), (0, 15)]), PolyType::Clip, true)
        .unwrap();
    assert_eq!(
        c.get_bounds(),
        IntRect {
            left: -3,
            top: -7,
            right: 12,
            bottom: 20
        }
    );
    c.clear();
    assert_eq!(c.get_bounds(), IntRect::default());
}

// ---------------------------------------------------------------------------
// Open paths
// ---------------------------------------------------------------------------

#[test]
fn open_path_clipping_needs_a_poly_tree() {
    let line = path(&[(-5, 5), (15, 5)]);
    let mut c = Clipper::<P2>::new();
    assert!(c.add_path(&line, PolyType::Subject, false).unwrap());
    c.add_path(&square(0, 0, 10, 10), PolyType::Clip, true).unwrap();
    let mut paths = Paths::new();
    assert_eq!(
        c.execute(
            ClipType::Intersection,
            &mut paths,
            PolyFillType::NonZero,
            PolyFillType::NonZero
        ),
        Err(ClipperError::PolyTreeNeededForOpenPaths)
    );

    let mut tree = PolyTree::new();
    assert!(c
        .execute_poly_tree(
            ClipType::Intersection,
            &mut tree,
            PolyFillType::NonZero,
            PolyFillType::NonZero
        )
        .unwrap());
    let open = open_paths_from_poly_tree(&tree);
    assert_eq!(open.len(), 1);
    let mut pts = open[0].clone();
    pts.sort_by_key(|p| p.x);
    assert_eq!(pts, path(&[(0, 5), (10, 5)]));
    assert!(closed_paths_from_poly_tree(&tree).is_empty());
    assert_eq!(poly_tree_to_paths(&tree).len(), 1);
    assert!(tree.get_first().unwrap().is_open());
    assert!(!tree.get_first().unwrap().is_hole());

    // The same input, clipped with Difference: the two ends outside the square.
    let mut c = Clipper::<P2>::new();
    c.add_path(&line, PolyType::Subject, false).unwrap();
    c.add_path(&square(0, 0, 10, 10), PolyType::Clip, true).unwrap();
    let mut tree = PolyTree::new();
    assert!(c
        .execute_poly_tree(
            ClipType::Difference,
            &mut tree,
            PolyFillType::NonZero,
            PolyFillType::NonZero
        )
        .unwrap());
    let open = open_paths_from_poly_tree(&tree);
    assert_eq!(open.len(), 2);
    for p in &open {
        assert_eq!(p.len(), 2);
        assert_eq!((p[0].x - p[1].x).abs(), 5);
    }
}

/// Port of "Clipper bug #122" from test_clipper_utils.cpp (intersection_pl at the
/// Clipper layer): a closed polyline through a frame with a hole.
#[test]
fn open_path_through_polygon_with_hole() {
    let subject = path(&[(1975, 1975), (25, 1975), (25, 25), (1975, 25), (1975, 1975)]);
    let clip_paths = [
        path(&[(2025, 2025), (-25, 2025), (-25, -25), (2025, -25)]),
        path(&[(525, 525), (525, 1475), (1475, 1475), (1475, 525)]),
    ];
    let mut c = Clipper::<P2>::new();
    c.add_path(&subject, PolyType::Subject, false).unwrap();
    c.add_paths(&clip_paths, PolyType::Clip, true).unwrap();
    let mut tree = PolyTree::new();
    assert!(c
        .execute_poly_tree(
            ClipType::Intersection,
            &mut tree,
            PolyFillType::NonZero,
            PolyFillType::NonZero
        )
        .unwrap());
    let open = open_paths_from_poly_tree(&tree);
    assert_eq!(open.len(), 1);
    assert_eq!(open[0].len(), 5);
}

// ---------------------------------------------------------------------------
// PolyTree
// ---------------------------------------------------------------------------

#[test]
fn poly_tree_nesting() {
    let paths = [square(0, 0, 40, 40), hole(10, 10, 30, 30), square(15, 15, 25, 25)];
    for fill in [PolyFillType::EvenOdd, PolyFillType::NonZero] {
        let mut c = Clipper::<P2>::new();
        c.add_paths(&paths, PolyType::Subject, true).unwrap();
        let mut tree = PolyTree::new();
        assert!(c
            .execute_poly_tree(ClipType::Union, &mut tree, fill, fill)
            .unwrap());
        assert_eq!(tree.child_count(), 1);
        assert_eq!(tree.total(), 3);
        let outer = tree.get_first().unwrap();
        assert!(!outer.is_hole() && !outer.is_open());
        assert_eq!(area(&outer.contour), 1600.0);
        assert_eq!(outer.child_count(), 1);
        let h = &outer.childs[0];
        assert!(h.is_hole());
        assert_eq!(area(&h.contour), -400.0);
        assert_eq!(h.child_count(), 1);
        let island = &h.childs[0];
        assert!(!island.is_hole());
        assert_eq!(area(&island.contour), 100.0);
        assert_eq!(island.child_count(), 0);

        let flat = poly_tree_to_paths(&tree);
        assert_eq!(flat.len(), 3);
        assert_eq!(total_area(&flat), 1300.0);
        assert_eq!(closed_paths_from_poly_tree(&tree).len(), 3);
        assert!(open_paths_from_poly_tree(&tree).is_empty());
        assert_eq!(tree.iter_depth_first().count(), 3);
        let owned = poly_tree_into_paths(tree);
        assert_eq!(owned, flat);
    }
}

/// Port of "Traversing Clipper PolyTree" from test_clipper_utils.cpp (the
/// `union_pt` part): a frame with two holes, each holding an island.
#[test]
fn poly_tree_frame_with_two_holes_and_islands() {
    let unit: CInt = 1_000_000;
    let box_frame = square(0, 0, 20 * unit, 10 * unit);
    let hole_left = hole(unit, unit, 9 * unit, 9 * unit);
    let hole_right = hole(11 * unit, unit, 19 * unit, 9 * unit);
    let inner_left = square(3 * unit, 3 * unit, 7 * unit, 7 * unit);
    let inner_right = square(13 * unit, 3 * unit, 17 * unit, 7 * unit);
    let inputs = [box_frame, hole_left, hole_right, inner_left, inner_right];
    let area_sum: f64 = inputs.iter().map(|p| area(p)).sum();
    assert!(area_sum > 0.0);

    let mut c = Clipper::<P2>::new();
    c.add_paths(&inputs, PolyType::Subject, true).unwrap();
    let mut tree = PolyTree::new();
    assert!(c
        .execute_poly_tree(
            ClipType::Union,
            &mut tree,
            PolyFillType::NonZero,
            PolyFillType::NonZero
        )
        .unwrap());
    assert_eq!(tree.child_count(), 1);
    let frame = tree.get_first().unwrap();
    assert_eq!(frame.child_count(), 2);
    for h in &frame.childs {
        assert!(h.is_hole());
        assert_eq!(h.child_count(), 1);
        assert!(!h.childs[0].is_hole());
    }
    let flat = poly_tree_to_paths(&tree);
    assert_eq!(flat.len(), 5);
    assert_approx(total_area(&flat), area_sum, 1e-12);
}

/// Port of "Various Clipper operations - t/clipper.t" (union / diff parts).
#[test]
fn union_of_two_ccw_and_one_cw_is_a_contour_with_no_holes() {
    let square = path(&[(0, 0), (40, 0), (40, 40), (0, 40)]);
    let square2 = path(&[(10, 10), (30, 10), (30, 30), (10, 30)]);
    let hole = path(&[(15, 15), (15, 25), (25, 25), (25, 15)]);
    let mut c = Clipper::<P2>::new();
    c.add_paths([&square, &square2, &hole], PolyType::Subject, true)
        .unwrap();
    let mut tree = PolyTree::new();
    assert!(c
        .execute_poly_tree(
            ClipType::Union,
            &mut tree,
            PolyFillType::NonZero,
            PolyFillType::NonZero
        )
        .unwrap());
    assert_eq!(tree.total(), 1);
    assert_eq!(
        tree.get_first().unwrap().contour,
        path(&[(40, 40), (0, 40), (0, 0), (40, 0)])
    );

    let diff = clip(
        &[square, square2],
        &[hole],
        ClipType::Difference,
        PolyFillType::NonZero,
        false,
    );
    assert_eq!(diff.len(), 2);
    assert_eq!(total_area(&diff), 1600.0 - 100.0);
}

// ---------------------------------------------------------------------------
// Orientation / area / point in polygon / misc functions
// ---------------------------------------------------------------------------

#[test]
fn orientation_and_area_sign() {
    let ccw = square(0, 0, 10, 10);
    assert_eq!(area(&ccw), 100.0);
    assert!(orientation(&ccw));
    let cw = hole(0, 0, 10, 10);
    assert_eq!(area(&cw), -100.0);
    assert!(!orientation(&cw));
    assert_eq!(area(&path(&[(0, 0), (1, 1)])), 0.0);
    assert!(orientation(&Path::<P2>::new()));
    let mut p = ccw.clone();
    reverse_path(&mut p);
    assert_eq!(p, cw);
    let mut ps = vec![ccw.clone(), cw.clone()];
    reverse_paths(&mut ps);
    assert_eq!(ps, vec![cw, ccw]);
}

#[test]
fn point_in_polygon_classification() {
    let sq = square(0, 0, 10, 10);
    assert_eq!(point_in_polygon(&pt(5, 5), &sq), 1);
    assert_eq!(point_in_polygon(&pt(15, 5), &sq), 0);
    assert_eq!(point_in_polygon(&pt(10, 5), &sq), -1);
    assert_eq!(point_in_polygon(&pt(0, 0), &sq), -1);
    assert_eq!(point_in_polygon(&pt(5, 5), &path(&[(0, 0), (1, 1)])), 0);
    let tri = path(&[(0, 0), (10, 0), (0, 10)]);
    assert_eq!(point_in_polygon(&pt(5, 5), &tri), -1);
    assert_eq!(point_in_polygon(&pt(4, 4), &tri), 1);
    assert_eq!(point_in_polygon(&pt(6, 6), &tri), 0);
}

#[test]
fn simplify_and_clean_polygons() {
    let bowtie = path(&[(0, 0), (10, 10), (10, 0), (0, 10)]);
    let out = simplify_polygon(&bowtie, PolyFillType::NonZero, true).unwrap();
    assert_eq!(out.len(), 2);
    let out = simplify_polygons([&bowtie, &square(20, 20, 30, 30)], PolyFillType::NonZero, true).unwrap();
    assert_eq!(out.len(), 3);

    // Collinear midpoints are stripped.
    let noisy = path(&[(0, 0), (50, 0), (100, 0), (100, 100), (0, 100), (0, 50)]);
    let cleaned = clean_polygon(&noisy, CLEAN_POLYGON_DEFAULT_DISTANCE);
    assert!(same_ring(&cleaned, &square(0, 0, 100, 100)), "{cleaned:?}");

    // `SlopesNearCollinear()` measures the distance of the *middle* of the three
    // points from the line through the other two, so for the corner triple
    // ((0,100), (0,0), (1,0)) it is the corner (0,0) that is ~1.0 away from the
    // line and therefore dropped, not the near-duplicate (1,0). Upstream behaves
    // the same way; the output is the exact upstream point sequence.
    let corner_noise = path(&[(0, 0), (1, 0), (100, 0), (100, 50), (100, 100), (0, 100)]);
    let cleaned = clean_polygon(&corner_noise, CLEAN_POLYGON_DEFAULT_DISTANCE);
    assert_eq!(cleaned, path(&[(0, 100), (1, 0), (100, 0), (100, 100)]));
    // A collinear spike is removed as well.
    let spiky = path(&[(0, 0), (100, 0), (100, 100), (100, 150), (100, 100), (0, 100)]);
    let cleaned = clean_polygon(&spiky, 1.415);
    assert!(same_ring(&cleaned, &square(0, 0, 100, 100)), "{cleaned:?}");
    // Too few points left: empty output.
    assert!(clean_polygon(&path(&[(0, 0), (1, 0), (0, 1)]), 10.0).is_empty());
    assert!(clean_polygon(&Path::<P2>::new(), 1.0).is_empty());
    let mut polys = vec![noisy.clone()];
    clean_polygons_in_place(&mut polys, 1.415);
    assert_eq!(polys, clean_polygons(&[noisy], 1.415));
}

#[test]
fn minkowski_sum_and_diff() {
    let pattern = square(-1, -1, 1, 1);
    let segment = path(&[(0, 0), (10, 0)]);
    let sum = minkowski_sum(&pattern, &segment, false).unwrap();
    assert_eq!(sum.len(), 1);
    assert!(same_ring(&sum[0], &square(-1, -1, 11, 1)));

    let sum = minkowski_sum_paths(&pattern, &[square(0, 0, 10, 10)], true).unwrap();
    assert_eq!(sum.len(), 1);
    assert!(same_ring(&sum[0], &square(-1, -1, 11, 11)));

    let sq = square(0, 0, 2, 2);
    let diff = minkowski_diff(&sq, &sq).unwrap();
    assert_eq!(diff.len(), 1);
    assert!(same_ring(&diff[0], &square(-2, -2, 2, 2)));
}

// ---------------------------------------------------------------------------
// ClipperOffset
// ---------------------------------------------------------------------------

const S: CInt = 1_000_000;

fn offset_square(join: JoinType, delta: f64) -> Paths<P2> {
    let mut co = ClipperOffset::<P2>::new();
    co.add_path(&square(0, 0, S, S), join, EndType::ClosedPolygon);
    let mut out = Paths::new();
    co.execute(&mut out, delta).unwrap();
    out
}

#[test]
fn offset_square_miter_join() {
    let d = 100_000.0;
    let out = offset_square(JoinType::Miter, d);
    assert_eq!(out.len(), 1);
    assert!(same_ring(
        &out[0],
        &square(-100_000, -100_000, S + 100_000, S + 100_000)
    ));
    // Inwards.
    let out = offset_square(JoinType::Miter, -d);
    assert_eq!(out.len(), 1);
    assert!(same_ring(
        &out[0],
        &square(100_000, 100_000, S - 100_000, S - 100_000)
    ));
    // Zero offset copies the closed polygon.
    let out = offset_square(JoinType::Miter, 0.0);
    assert_eq!(out.len(), 1);
    assert!(same_ring(&out[0], &square(0, 0, S, S)));
}

#[test]
fn offset_square_square_join() {
    let d = 100_000.0;
    let out = offset_square(JoinType::Square, d);
    assert_eq!(out.len(), 1);
    assert_eq!(out[0].len(), 8);
    // DoSquare() for a 90 degree corner places the two chamfer points at
    // delta * tan(pi/8) along the edges, cutting a right isosceles triangle with
    // legs delta * (1 - tan(pi/8)) off each corner of the mitered square.
    let dx = (PI / 8.0).tan();
    let leg = d * (1.0 - dx);
    let expected = (S as f64 + 2.0 * d).powi(2) - 4.0 * 0.5 * leg * leg;
    assert_approx(area(&out[0]), expected, 1e-5);
}

#[test]
fn offset_square_round_join() {
    let d = 100_000.0;
    let out = offset_square(JoinType::Round, d);
    assert_eq!(out.len(), 1);
    // Steps per corner as computed by DoOffset()/DoRound() with the default
    // ArcTolerance of 0.25.
    let y = 0.25_f64.min(d * 0.25);
    let steps = (PI / (1.0 - y / d).acos()).min(d * PI);
    let steps_per_rad = steps / (2.0 * PI);
    let per_corner = (steps_per_rad * (PI / 2.0)).round().max(1.0) as usize + 1;
    assert!(out[0].len() > 4 * per_corner / 2);
    assert!(out[0].len() <= 4 * per_corner);
    let expected = (S as f64 + 2.0 * d).powi(2) - (4.0 - PI) * d * d;
    assert_approx(area(&out[0]), expected, 1e-5);
}

#[test]
fn offset_open_paths_with_each_end_type() {
    let line = path(&[(0, 0), (S, 0)]);
    let d = 100_000.0;
    let run = |end: EndType, join: JoinType| {
        let mut co = ClipperOffset::<P2>::new();
        co.add_path(&line, join, end);
        let mut out = Paths::new();
        co.execute(&mut out, d).unwrap();
        out
    };
    let butt = run(EndType::OpenButt, JoinType::Miter);
    assert_eq!(butt.len(), 1);
    assert!(same_ring(&butt[0], &square(0, -100_000, S, 100_000)));

    let sq = run(EndType::OpenSquare, JoinType::Miter);
    assert_eq!(sq.len(), 1);
    assert!(same_ring(
        &sq[0],
        &square(-100_000, -100_000, S + 100_000, 100_000)
    ));

    let round = run(EndType::OpenRound, JoinType::Round);
    assert_eq!(round.len(), 1);
    assert!(round[0].len() > 8);
    assert_approx(area(&round[0]), S as f64 * 2.0 * d + PI * d * d, 1e-5);

    // A closed line is offset on both sides: an outer ring and a hole.
    let mut co = ClipperOffset::<P2>::new();
    co.add_path(&square(0, 0, S, S), JoinType::Miter, EndType::ClosedLine);
    let mut out = Paths::new();
    co.execute(&mut out, d).unwrap();
    assert_eq!(out.len(), 2);
    let areas: Vec<f64> = out.iter().map(|p| area(p)).collect();
    assert!(areas.contains(&((S as f64 + 2.0 * d).powi(2))));
    assert!(areas.contains(&(-(S as f64 - 2.0 * d).powi(2))));
}

#[test]
fn offset_single_point_paths() {
    let d = 100_000.0;
    let mut co = ClipperOffset::<P2>::new();
    co.add_path(&[pt(0, 0)], JoinType::Miter, EndType::OpenButt);
    let mut out = Paths::new();
    co.execute(&mut out, d).unwrap();
    assert_eq!(out.len(), 1);
    assert!(same_ring(&out[0], &square(-100_000, -100_000, 100_000, 100_000)));

    let mut co = ClipperOffset::<P2>::new();
    co.add_path(&[pt(0, 0)], JoinType::Round, EndType::OpenRound);
    let mut out = Paths::new();
    co.execute(&mut out, d).unwrap();
    assert_eq!(out.len(), 1);
    assert_approx(area(&out[0]), PI * d * d, 1e-4);
}

#[test]
fn offset_square_with_hole_inwards_and_poly_tree() {
    let d = -100_000.0;
    let paths = [square(0, 0, S, S), hole(S / 4, S / 4, 3 * S / 4, 3 * S / 4)];
    let mut co = ClipperOffset::<P2>::new();
    co.add_paths(&paths, JoinType::Miter, EndType::ClosedPolygon);
    let mut out = Paths::new();
    co.execute(&mut out, d).unwrap();
    assert_eq!(out.len(), 2);
    let outer = out.iter().find(|p| area(p) > 0.0).unwrap();
    let inner = out.iter().find(|p| area(p) < 0.0).unwrap();
    assert!(same_ring(
        outer,
        &square(100_000, 100_000, S - 100_000, S - 100_000)
    ));
    assert!(same_ring(
        inner,
        &hole(
            S / 4 - 100_000,
            S / 4 - 100_000,
            3 * S / 4 + 100_000,
            3 * S / 4 + 100_000
        )
    ));

    // The PolyTree variant: the outer rectangle added for negative offsets is
    // removed again by RemoveOutermostPolygon().
    let mut tree = PolyTree::new();
    co.execute_poly_tree(&mut tree, d).unwrap();
    assert_eq!(tree.child_count(), 1);
    let top = tree.get_first().unwrap();
    assert!(!top.is_hole());
    assert!(same_ring(&top.contour, outer));
    assert_eq!(top.child_count(), 1);
    assert!(top.childs[0].is_hole());
    assert!(same_ring(&top.childs[0].contour, inner));

    // Shrinking away everything yields an empty result in both variants.
    let mut out = vec![square(0, 0, 1, 1)];
    co.execute(&mut out, -(S as f64)).unwrap();
    assert!(out.is_empty());
    co.execute_poly_tree(&mut tree, -(S as f64)).unwrap();
    assert_eq!(tree.child_count(), 0);

    // Clear() forgets the paths.
    co.clear();
    co.execute(&mut out, 1.0).unwrap();
    assert!(out.is_empty());
}

#[test]
fn offset_fixes_input_orientation() {
    // A CW polygon is reoriented before offsetting, so a positive delta grows it.
    let mut co = ClipperOffset::<P2>::new();
    co.add_path(&hole(0, 0, S, S), JoinType::Miter, EndType::ClosedPolygon);
    let mut out = Paths::new();
    co.execute(&mut out, 100_000.0).unwrap();
    assert_eq!(out.len(), 1);
    assert!(same_ring(
        &out[0],
        &square(-100_000, -100_000, S + 100_000, S + 100_000)
    ));
}

#[test]
fn offset_shortest_edge_length_strips_short_edges() {
    let mut co = ClipperOffset::<P2>::with_params(2.0, 0.25, 10.0);
    assert_eq!(co.shortest_edge_length, 10.0);
    co.add_path(
        &path(&[(0, 0), (3, 0), (S, 0), (S, S), (0, S), (0, 2)]),
        JoinType::Miter,
        EndType::ClosedPolygon,
    );
    let mut out = Paths::new();
    co.execute(&mut out, 100_000.0).unwrap();
    assert_eq!(out.len(), 1);
    assert!(same_ring(
        &out[0],
        &square(-100_000, -100_000, S + 100_000, S + 100_000)
    ));
}

/// Port of "Various Clipper operations - xs/t/11_clipper.t" / "offset": what
/// `Slic3r::offset(square_with_hole, 5.f)` feeds through `raw_offset()` (one
/// contour at a time, miter limit 3, CW contours offset with the negated delta
/// and reversed afterwards). Expected output is point-for-point upstream.
#[test]
fn offset_square_with_hole_matches_upstream_point_for_point() {
    let square = path(&[(200, 100), (200, 200), (100, 200), (100, 100)]);
    let hole_in_square = path(&[(160, 140), (140, 140), (140, 160), (160, 160)]);
    let raw_offset = |p: &Path<P2>, delta: f64| {
        let mut co = ClipperOffset::<P2>::new();
        co.miter_limit = 3.0;
        co.shortest_edge_length = (delta * 0.005).abs();
        co.add_path(p, JoinType::Miter, EndType::ClosedPolygon);
        let ccw = orientation(p);
        let mut out = Paths::new();
        co.execute(&mut out, if ccw { delta } else { -delta }).unwrap();
        if !ccw {
            reverse_paths(&mut out);
        }
        out
    };
    let outer = raw_offset(&square, 5.0);
    assert_eq!(outer, vec![path(&[(205, 205), (95, 205), (95, 95), (205, 95)])]);
    let inner = raw_offset(&hole_in_square, 5.0);
    assert_eq!(
        inner,
        vec![path(&[(155, 145), (145, 145), (145, 155), (155, 155)])]
    );
}

/// Port of SCENARIO("Constant offset") from test_clipper_offset.cpp, at the
/// Clipper layer (`Slic3r::offset()` with jtMiter forwards the miter limit).
#[test]
fn constant_offset_upstream_scenarios() {
    let s = S;
    let offset = |paths: &[Path<P2>], delta: f64, miter: f64| {
        let mut co = ClipperOffset::<P2>::new();
        co.miter_limit = miter;
        co.add_paths(paths, JoinType::Miter, EndType::ClosedPolygon);
        let mut out = Paths::new();
        co.execute(&mut out, delta).unwrap();
        out
    };
    let sf = s as f64;
    // 20mm box.
    let box20 = [square(0, 0, 20 * s, 20 * s)];
    for miter in [2.0, 1.5, 1.2] {
        let plus = offset(&box20, sf, miter);
        assert_eq!(plus.len(), 1);
        assert_approx(area(&plus[0]), 22.0 * 22.0 * sf * sf, 1e-5);
        let minus = offset(&box20, -sf, miter);
        assert_eq!(minus.len(), 1);
        assert_approx(area(&minus[0]), 18.0 * 18.0 * sf * sf, 1e-5);
    }
    // 20mm box with 10mm hole.
    let box_with_hole = [square(0, 0, 20 * s, 20 * s), hole(5 * s, 5 * s, 15 * s, 15 * s)];
    for miter in [2.0, 1.5, 1.2] {
        let plus = offset(&box_with_hole, sf, miter);
        assert_eq!(plus.len(), 2);
        assert_approx(total_area(&plus), (22.0 * 22.0 - 8.0 * 8.0) * sf * sf, 1e-5);
        let minus = offset(&box_with_hole, -sf, miter);
        assert_eq!(minus.len(), 2);
        assert_approx(total_area(&minus), (18.0 * 18.0 - 12.0 * 12.0) * sf * sf, 1e-5);
    }
    // 20mm right angle triangle: the two 45 degree corners exceed the miter limit
    // and are squared off.
    let triangle = [path(&[(0, 0), (20 * s, 0), (0, 20 * s)])];
    let off = 1.0;
    let angle_bisector = PI / 8.0;
    let area_tapered = (off * (1.0 / angle_bisector.sin() - 1.0)).powi(2) * angle_bisector.tan();
    let l_side = 20.0 + off * (1.0 + 1.0 / angle_bisector.tan());
    let area_offsetted = (0.5 * l_side * l_side - 2.0 * area_tapered) * sf * sf;
    let out = offset(&triangle, off * sf, 2.0);
    assert_eq!(out.len(), 1);
    assert_approx(area(&out[0]), area_offsetted, 1e-5);
}

// ---------------------------------------------------------------------------
// Z flavour
// ---------------------------------------------------------------------------

fn zsquare(x0: CInt, y0: CInt, x1: CInt, y1: CInt, z: CInt) -> Path<P3> {
    [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        .iter()
        .map(|&(x, y)| IntPoint3::new(x, y, z))
        .collect()
}

#[test]
fn z_callback_fires_at_true_intersections() {
    let mut hits: Vec<[CInt; 4]> = Vec::new();
    let mut out = Paths::new();
    {
        let mut c = Clipper::<P3>::new();
        c.set_z_fill_function(|e1bot: &P3, e1top: &P3, e2bot: &P3, e2top: &P3, pt: &mut P3| {
            hits.push([e1bot.z, e1top.z, e2bot.z, e2top.z]);
            pt.z = 99;
        });
        c.add_path(&zsquare(0, 0, 10, 10, 1), PolyType::Subject, true)
            .unwrap();
        c.add_path(&zsquare(5, 5, 15, 15, 2), PolyType::Clip, true)
            .unwrap();
        assert!(c
            .execute(
                ClipType::Intersection,
                &mut out,
                PolyFillType::NonZero,
                PolyFillType::NonZero
            )
            .unwrap());
    }
    assert_eq!(out.len(), 1);
    assert_eq!(out[0].len(), 4);
    // Both true edge crossings were reported, each between a z=1 and a z=2 edge.
    // (10,5) is reported twice: `Clipper::ProcessHorizontal()` calls `SetZ()` once
    // for the point it feeds to `AddOutPt()` and `IntersectEdges()` calls it again
    // for its own freshly built (z == 0) intersection point. Upstream fires the
    // callback at both of those places too, so three hits is the faithful count.
    assert_eq!(hits.len(), 3);
    for h in &hits {
        let mut zs = h.to_vec();
        zs.sort_unstable();
        zs.dedup();
        assert_eq!(zs, vec![1, 2]);
    }
    let z_at = |x: CInt, y: CInt| out[0].iter().find(|p| p.x == x && p.y == y).map(|p| p.z).unwrap();
    // Original vertices keep their z, crossings get the callback's value.
    assert_eq!(z_at(5, 5), 2);
    assert_eq!(z_at(10, 10), 1);
    assert_eq!(z_at(10, 5), 99);
    assert_eq!(z_at(5, 10), 99);

    // Without a callback, intersection points get z == 0.
    let mut c = Clipper::<P3>::new();
    c.add_path(&zsquare(0, 0, 10, 10, 1), PolyType::Subject, true)
        .unwrap();
    c.add_path(&zsquare(5, 5, 15, 15, 2), PolyType::Clip, true)
        .unwrap();
    let mut out = Paths::new();
    assert!(c
        .execute(
            ClipType::Intersection,
            &mut out,
            PolyFillType::NonZero,
            PolyFillType::NonZero
        )
        .unwrap());
    let z_at = |x: CInt, y: CInt| out[0].iter().find(|p| p.x == x && p.y == y).map(|p| p.z).unwrap();
    assert_eq!(z_at(10, 5), 0);
    assert_eq!(z_at(5, 5), 2);
}

#[test]
fn z_is_ignored_for_point_equality_inside_the_clipper() {
    // Duplicate vertices differing only in z are still duplicates.
    let mut c = Clipper::<P3>::new();
    let p = vec![
        IntPoint3::new(0, 0, 1),
        IntPoint3::new(0, 0, 2),
        IntPoint3::new(10, 0, 3),
        IntPoint3::new(10, 10, 4),
        IntPoint3::new(0, 10, 5),
        IntPoint3::new(0, 0, 6),
    ];
    c.add_path(&p, PolyType::Subject, true).unwrap();
    let mut out = Paths::new();
    assert!(c
        .execute(
            ClipType::Union,
            &mut out,
            PolyFillType::NonZero,
            PolyFillType::NonZero
        )
        .unwrap());
    assert_eq!(out.len(), 1);
    assert_eq!(out[0].len(), 4);
    assert_eq!(area(&out[0]), 100.0);
}
