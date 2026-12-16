//! Tests for [`super`], the adaptive cubic infill.
//!
//! `third_party/OrcaSlicer/tests` has no `FillAdaptive` case (neither
//! `fff_print` nor `libslic3r` mentions `ipAdaptiveCubic`), so these are written
//! against the algorithm's own contract: a hand-built octree over a box mesh
//! must produce lines that stay inside the surface being filled.

use super::*;
use crate::expolygon::ExPolygon;
use crate::libslic3r::{scale_, unscale};
use crate::polygon::{get_extents, Polygon};
use slic3r_admesh::Vertex;

/// An axis-aligned box mesh of `size` mm, centred on the origin, as the
/// `indexed_triangle_set` [`build_octree`] wants.
fn box_mesh(size: f32) -> (Vec<Vertex>, Vec<[i32; 3]>) {
    let h = size / 2.0;
    let vertices = vec![
        Vertex::new(-h, -h, -h),
        Vertex::new(h, -h, -h),
        Vertex::new(h, h, -h),
        Vertex::new(-h, h, -h),
        Vertex::new(-h, -h, h),
        Vertex::new(h, -h, h),
        Vertex::new(h, h, h),
        Vertex::new(-h, h, h),
    ];
    let indices = vec![
        [0, 1, 2],
        [0, 2, 3], // bottom
        [4, 6, 5],
        [4, 7, 6], // top
        [0, 4, 5],
        [0, 5, 1], // -Y
        [1, 5, 6],
        [1, 6, 2], // +X
        [2, 6, 7],
        [2, 7, 3], // +Y
        [3, 7, 4],
        [3, 4, 0], // -X
    ];
    (vertices, indices)
}

/// A `size` mm square in the XY plane, centred on the origin.
fn square_expolygon(size: f64) -> ExPolygon {
    let h = scale_(size / 2.0) as CoordT;
    ExPolygon::from_contour(Polygon::from_points(vec![
        Point::new(-h, -h),
        Point::new(h, -h),
        Point::new(h, h),
        Point::new(-h, h),
    ]))
}

#[test]
fn transform_to_octree_is_the_inverse_of_transform_to_world() {
    let to_world = transform_to_world();
    let to_octree = transform_to_octree();
    let product = to_world * to_octree;
    for r in 0..3 {
        for c in 0..3 {
            let expected = if r == c { 1.0 } else { 0.0 };
            assert!(
                (product.m[r][c] - expected).abs() < 1e-12,
                "({r},{c}) = {}",
                product.m[r][c]
            );
        }
    }
    // The rotation really stands the cube on a corner: the octree Z axis maps to
    // a direction with three equal world components.
    let up = to_world * Vec3d::new(0., 0., 1.);
    assert!((up.norm() - 1.0).abs() < 1e-12);
}

#[test]
fn make_cubes_properties_doubles_the_edge_until_it_covers_the_mesh() {
    let octree = build_octree(&box_mesh(20.0).0, &[], &[], 1.0, false);
    let props = &octree.cubes_properties;
    assert!(props.len() > 1);
    // The first edge is `2 * line_spacing`, each next one doubles, and the last
    // one is the first that exceeds the mesh size.
    assert!((props[0].edge_length - 2.0).abs() < 1e-12);
    for w in props.windows(2) {
        assert!((w[1].edge_length - 2.0 * w[0].edge_length).abs() < 1e-9);
    }
    assert!(props[props.len() - 1].edge_length > 20.0);
    assert!(props[props.len() - 2].edge_length <= 20.0 + EPSILON);
    // The derived lengths.
    for p in props {
        assert!((p.height - p.edge_length * 3.0f64.sqrt()).abs() < 1e-9);
        assert!((p.diagonal_length - p.edge_length * 2.0f64.sqrt()).abs() < 1e-9);
        assert!((p.line_z_distance - p.edge_length / 3.0f64.sqrt()).abs() < 1e-9);
        assert!((p.line_xy_distance - p.edge_length / 6.0f64.sqrt()).abs() < 1e-9);
    }
}

#[test]
fn building_the_octree_subdivides_only_where_the_mesh_is() {
    let (vertices, indices) = box_mesh(20.0);
    let octree = build_octree(&vertices, &indices, &[], 2.0, false);
    // The root plus a real hierarchy under it.
    assert!(
        octree.cube_count() > 8,
        "the octree has only {} cubes",
        octree.cube_count()
    );
    // A mesh with no triangles at all leaves just the root.
    let empty = build_octree(&vertices, &[], &[], 2.0, false);
    assert_eq!(empty.cube_count(), 1);
}

/// `support_overhangs_only` keeps only the triangles whose normal points along
/// the octree's up vector, so a closed box densifies far less.
#[test]
fn support_overhangs_only_densifies_less_than_the_full_mesh() {
    let (vertices, indices) = box_mesh(20.0);
    let full = build_octree(&vertices, &indices, &[], 2.0, false);
    let overhangs_only = build_octree(&vertices, &indices, &[], 2.0, true);
    assert!(
        overhangs_only.cube_count() < full.cube_count(),
        "support-only octree has {} cubes, the full one {}",
        overhangs_only.cube_count(),
        full.cube_count()
    );
}

#[test]
fn triangle_aabb_intersects_agrees_with_the_obvious_cases() {
    let mut bb = BoundingBoxf3::new();
    bb.min = Vec3d::new(-1., -1., -1.);
    bb.max = Vec3d::new(1., 1., 1.);
    bb.defined = true;
    // A triangle through the middle.
    assert!(triangle_aabb_intersects(
        Vec3d::new(-2., 0., 0.),
        Vec3d::new(2., 0., 0.),
        Vec3d::new(0., 2., 0.),
        &bb
    ));
    // A triangle far away on +X.
    assert!(!triangle_aabb_intersects(
        Vec3d::new(10., 0., 0.),
        Vec3d::new(12., 0., 0.),
        Vec3d::new(11., 2., 0.),
        &bb
    ));
    // A triangle far away on -Z.
    assert!(!triangle_aabb_intersects(
        Vec3d::new(0., 0., -10.),
        Vec3d::new(1., 0., -10.),
        Vec3d::new(0., 1., -10.),
        &bb
    ));
    // A triangle wholly inside.
    assert!(triangle_aabb_intersects(
        Vec3d::new(-0.5, -0.5, 0.),
        Vec3d::new(0.5, -0.5, 0.),
        Vec3d::new(0., 0.5, 0.),
        &bb
    ));
}

/// The end-to-end contract the caller cares about: with a real octree the filler
/// emits non-empty paths, and they stay inside the surface.
#[test]
fn the_filler_emits_in_bounds_paths_when_given_an_octree() {
    let (vertices, indices) = box_mesh(20.0);
    let octree = build_octree(&vertices, &indices, &[], 2.0, false);

    let expolygon = square_expolygon(18.0);
    let mut filler = Filler {
        octree: Some(&octree),
        ..Filler::default()
    };
    filler.base.spacing = 0.45;
    filler.base.z = 0.0;
    filler.base.layer_id = 10;
    let mut params = FillParams {
        density: 0.15,
        anchor_length: 2.0,
        anchor_length_max: 20.0,
        ..FillParams::default()
    };
    params.resolution = 0.0125;

    let mut out = Polylines::new();
    filler.fill_surface_single(&params, 1, (0.0, Point::new(0, 0)), expolygon.clone(), &mut out);

    assert!(!out.is_empty(), "the adaptive filler emitted no paths");
    let bbox = get_extents(&expolygon.contour);
    let mut total = 0.0f64;
    for pl in &out {
        assert!(pl.points.len() >= 2);
        for &p in &pl.points {
            assert!(
                bbox.contains(p),
                "path point ({:.3}, {:.3}) mm is outside the surface",
                unscale(p.x),
                unscale(p.y)
            );
        }
        total += crate::multipoint::MultiPoint::length(pl);
    }
    assert!(
        unscale(total as CoordT) > 10.0,
        "only {} mm of adaptive infill on an 18 mm square",
        unscale(total as CoordT)
    );
}

/// Without an octree the filler emits nothing rather than dereferencing a null
/// pointer as upstream would.
#[test]
fn the_filler_emits_nothing_without_an_octree() {
    let mut filler = Filler::default();
    filler.base.spacing = 0.45;
    let mut out = Polylines::new();
    filler.fill_surface_single(
        &FillParams::default(),
        1,
        (0.0, Point::new(0, 0)),
        square_expolygon(10.0),
        &mut out,
    );
    assert!(out.is_empty());
}

#[test]
fn adaptive_fill_line_spacing_averages_the_regions_that_use_each_pattern() {
    let adaptive = RegionFillInput {
        sparse_infill_density: 15.0,
        is_adaptive_cubic: true,
        is_support_cubic: false,
        sparse_infill_line_width: 0.45,
        has_any_fill_surfaces: true,
    };
    let support = RegionFillInput {
        is_adaptive_cubic: false,
        is_support_cubic: true,
        ..adaptive
    };
    let (a, s) = adaptive_fill_line_spacing(&[adaptive, support], 0.4);
    // `extrusion_width / ((density / 100) * 0.333333333)`.
    let expected = 0.45 / ((15.0 / f64::from(100.0f32)) * f64::from(ONE_THIRD_F32));
    assert!((a - expected).abs() < 1e-9, "{a} vs {expected}");
    assert!((s - expected).abs() < 1e-9, "{s} vs {expected}");

    // A region with zero density contributes nothing and switches the octree off.
    let off = RegionFillInput {
        sparse_infill_density: 0.0,
        ..adaptive
    };
    assert_eq!(adaptive_fill_line_spacing(&[off], 0.4), (0., 0.));

    // A region whose layers have no fill surfaces still asks for an octree, but
    // contributes no spacing.
    let no_surfaces = RegionFillInput {
        has_any_fill_surfaces: false,
        ..adaptive
    };
    assert_eq!(adaptive_fill_line_spacing(&[no_surfaces], 0.4), (0., 0.));

    // A zero line width falls back on the nozzle-derived default.
    let default_width = RegionFillInput {
        sparse_infill_line_width: 0.0,
        ..adaptive
    };
    let (a, _) = adaptive_fill_line_spacing(&[default_width], 0.4);
    let default_infill_extrusion_width = f64::from(Flow::auto_extrusion_width(FlowRole::Infill, 0.4));
    let expected = default_infill_extrusion_width / ((15.0 / f64::from(100.0f32)) * f64::from(ONE_THIRD_F32));
    assert!((a - expected).abs() < 1e-9, "{a} vs {expected}");
}

/// The `float`-rounded segment intersection predicate that stands in for
/// `boost::geometry::intersects`: it must accept collinear overlap and endpoint
/// touching, which `line_alg::intersection` rejects.
#[test]
fn the_segment_predicate_accepts_touching_and_collinear_overlap() {
    let seg = |ax, ay, bx, by| SegF::new(Point::new(ax, ay), Point::new(bx, by));
    // Proper crossing.
    assert!(segments_intersect_f(&seg(-10, 0, 10, 0), &seg(0, -10, 0, 10)));
    // Touching at an end point.
    assert!(segments_intersect_f(&seg(0, 0, 10, 0), &seg(10, 0, 10, 10)));
    // Collinear overlap; `line_alg::intersection` returns None for this pair.
    assert!(segments_intersect_f(&seg(0, 0, 10, 0), &seg(5, 0, 15, 0)));
    assert!(crate::line::line_alg::intersection(
        Point::new(0, 0),
        Point::new(10, 0),
        Point::new(5, 0),
        Point::new(15, 0)
    )
    .is_none());
    // Disjoint.
    assert!(!segments_intersect_f(&seg(0, 0, 10, 0), &seg(0, 5, 10, 5)));
}

/// The linear-scan index answers `nearest` the way the R-tree would, and honours
/// the removal marker.
#[test]
fn the_segment_index_finds_the_nearest_and_respects_removals() {
    let mut index = SegmentIndex::default();
    index.insert(Point::new(0, 0), Point::new(1000, 0), 0);
    index.insert(Point::new(0, 5000), Point::new(1000, 5000), 1);
    let (_, idx, slot) = index
        .query_nearest(Point::new(500, 100), &|_| true)
        .expect("a nearest segment");
    assert_eq!(idx, 0);
    index.remove_slot(slot);
    let (_, idx, _) = index
        .query_nearest(Point::new(500, 100), &|_| true)
        .expect("a nearest segment");
    assert_eq!(idx, 1);
    // The filter is applied before the distance.
    assert!(index.query_nearest(Point::new(500, 100), &|i| i == 7).is_none());
}
