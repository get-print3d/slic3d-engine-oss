//! Tests for the infill generators.
//!
//! # Ported from `third_party/OrcaSlicer/tests/fff_print/test_fill.cpp`
//!
//! | upstream section | here |
//! |---|---|
//! | `Fill: Pattern Path Length` / `Square` | [`pattern_path_length_square`] |
//! | `Fill: Pattern Path Length` / `Diamond with endpoints on grid` | [`pattern_path_length_diamond`] |
//! | `Fill: Pattern Path Length` / `Square with hole` | [`pattern_path_length_square_with_hole`] |
//! | `Fill: Pattern Path Length` / `Regression: Missing infill segments...` | [`regression_missing_infill_segments`] |
//! | `Fill: Pattern Path Length` / `Rotated Square` | [`rotated_square`] |
//! | `Fill: Pattern Path Length` / `Solid surface fill` (x2) | [`solid_surface_filled`] |
//! | `test_if_solid_surface_filled` | [`solid_surface_is_filled`] |
//!
//! **Skipped**, with reasons:
//!
//! * `Fill: adjusted solid distance` — `#if 0` upstream, and it tests
//!   `Flow::solid_spacing`, not the fill. [`super::fill_base::adjust_solid_spacing`]
//!   has its own test in `fill_base.rs`.
//! * The first `Solid surface fill` section — `#if 0` upstream, disabled for
//!   precision issues on the Mac CI VM.
//! * The trailing Perl `chained_path_from` block — it is commented out and it
//!   exercises `ShortestPath`, not the fill.
//! * `test_print.cpp`, `test_printgcode.cpp` etc. touch the fill only through a
//!   whole `Print`, which needs `print/**` (another agent's files this wave).

use crate::clipper_utils::{
    diff_ex, diff_pl, offset, offset_polyline, ApplySafetyOffset, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT,
};
use crate::expolygon::{self, ExPolygon, ExPolygons};
use crate::flow::Flow;
use crate::libslic3r::{scale_, scaled_epsilon, unscale, unscale_, CoordF, CoordT};
use crate::multipoint::MultiPoint;
use crate::point::Point;
use crate::polygon::{polygons_append, Polygon, Polygons};
use crate::polyline::Polylines;
use crate::print_config::InfillPattern;
use crate::surface::{Surface, SurfaceType};
use slic3r_clipper::EndType;

use super::fill_base::{new_from_type, FillParams};
use super::test_util::{annulus_mm, square_mm, surface_of, total_length};

const PI: f64 = std::f64::consts::PI;

fn expoly(points: &[(f64, f64)]) -> ExPolygon {
    ExPolygon {
        contour: Polygon::from_points(points.iter().map(|&(x, y)| Point::new_scale(x, y)).collect()),
        holes: vec![],
    }
}

/// The upstream `test` lambda: a rectilinear filler at `angle` and `spacing`.
fn rectilinear_fill(
    poly: &ExPolygon,
    angle: f32,
    spacing: CoordF,
    density: f32,
    dont_adjust: bool,
) -> Polylines {
    let mut filler = new_from_type(InfillPattern::Rectilinear).unwrap();
    filler.base_mut().angle = angle;
    filler.base_mut().spacing = spacing;
    let params = FillParams {
        density,
        dont_adjust,
        ..FillParams::default()
    };
    let surface = Surface::with_expolygon(SurfaceType::Top, poly.clone());
    filler.fill_surface(&surface, &params)
}

// ---------------------------------------------------------------------------
// Ported from test_fill.cpp
// ---------------------------------------------------------------------------

#[test]
fn pattern_path_length_square() {
    // The square is fed in starting from each of its four vertices in turn; the
    // fill must not depend on where the contour happens to start.
    let pts = [(0.0, 0.0), (100.0, 0.0), (100.0, 100.0), (0.0, 100.0)];
    for i in 0..4 {
        let mut rotated: Vec<(f64, f64)> = pts[i..].to_vec();
        rotated.extend_from_slice(&pts[..i]);
        let paths = rectilinear_fill(&expoly(&rotated), -(PI / 2.0) as f32, 5.0, 5.0 / 50.0, true);
        // one continuous path
        assert_eq!(paths.len(), 1, "start vertex {i}");
        // Upstream's assertion, verbatim: it only checks that the length differs
        // from scale_(3*100 + 2*50) by more than SCALED_EPSILON, which is a
        // "TODO: determine the expected length" placeholder rather than a real
        // bound. Kept so the port fails wherever upstream would.
        let expected = scale_(3.0 * 100.0 + 2.0 * 50.0);
        assert!((paths[0].length() - expected).abs() - scaled_epsilon() > 0.0);
    }
}

#[test]
fn pattern_path_length_diamond() {
    let paths = rectilinear_fill(
        &expoly(&[
            (0.0, 0.0),
            (100.0, 0.0),
            (150.0, 50.0),
            (100.0, 100.0),
            (0.0, 100.0),
            (-50.0, 50.0),
        ]),
        -(PI / 2.0) as f32,
        5.0,
        5.0 / 50.0,
        true,
    );
    // one continuous path
    assert_eq!(paths.len(), 1);
}

#[test]
fn pattern_path_length_square_with_hole() {
    let square: Vec<Point> = [(0.0, 0.0), (100.0, 0.0), (100.0, 100.0), (0.0, 100.0)]
        .iter()
        .map(|&(x, y)| Point::new_scale(x, y))
        .collect();
    // Holes are stored reversed.
    let mut hole: Vec<Point> = [(25.0, 25.0), (75.0, 25.0), (75.0, 75.0), (25.0, 75.0)]
        .iter()
        .map(|&(x, y)| Point::new_scale(x, y))
        .collect();
    hole.reverse();
    let e = ExPolygon {
        contour: Polygon::from_points(square),
        holes: vec![Polygon::from_points(hole)],
    };

    for angle in [-(PI / 2.0), -(PI / 4.0), -PI, PI / 2.0, PI] {
        for spacing in [25.0f64, 5.0, 7.5, 8.5] {
            let paths = rectilinear_fill(&e, angle as f32, 5.0, (5.0 / spacing) as f32, true);
            assert!(
                !paths.is_empty() && paths.len() <= 3,
                "angle {angle}, spacing {spacing}: {} paths",
                paths.len()
            );
            // The paths must not cross the hole.
            let grown = offset(&e, 10.0 * scaled_epsilon() as f32);
            assert!(diff_pl(&paths, &grown).is_empty());
        }
    }
}

#[test]
fn regression_missing_infill_segments() {
    // "Regression: Missing infill segments in some rare circumstances". The
    // points are already scaled upstream, so they are used as-is.
    let contour = Polygon::from_points(vec![
        Point::new(25771516, 14142125),
        Point::new(14142138, 25771515),
        Point::new(2512749, 14142131),
        Point::new(14142125, 2512749),
    ]);
    let e = ExPolygon {
        contour,
        holes: vec![],
    };
    let mut filler = new_from_type(InfillPattern::Rectilinear).unwrap();
    {
        let b = filler.base_mut();
        b.angle = (PI / 4.0) as f32;
        b.spacing = 0.654498;
        b.layer_id = 66;
        b.z = 20.15;
    }
    let params = FillParams {
        density: 1.0,
        dont_adjust: false,
        ..FillParams::default()
    };
    let paths = filler.fill_surface(&Surface::with_expolygon(SurfaceType::Top, e), &params);
    // one continuous path
    assert_eq!(paths.len(), 1);
}

#[test]
fn rotated_square() {
    let square = expoly(&[(0.0, 0.0), (50.0, 0.0), (50.0, 50.0), (0.0, 50.0)]);
    let flow = Flow::new(0.69, 0.4, 0.50).unwrap();
    for angle in [0.0f64, 45.0] {
        let mut filler = new_from_type(InfillPattern::Rectilinear).unwrap();
        filler.base_mut().bounding_box = crate::polygon::get_extents(&square.contour);
        filler.base_mut().angle = 0.0;
        filler.base_mut().spacing = flow.spacing() as CoordF;
        let mut e = square.clone();
        // Upstream rotates the *same* surface twice in the loop, so the second
        // iteration sees a square already turned by the first angle. Reproduced.
        e.rotate_about(angle, Point::new(0, 0));
        let params = FillParams {
            density: 1.0,
            ..FillParams::default()
        };
        let paths = filler.fill_surface(&Surface::with_expolygon(SurfaceType::Top, e), &params);
        assert_eq!(paths.len(), 1, "angle {angle}");
    }
}

/// `test_if_solid_surface_filled(expolygon, flow_spacing, angle, density)`.
fn solid_surface_is_filled(expolygon: &ExPolygon, flow_spacing: f32, angle: f32, density: f32) -> bool {
    let mut filler = new_from_type(InfillPattern::Rectilinear).unwrap();
    filler.base_mut().bounding_box = crate::polygon::get_extents(&expolygon.contour);
    filler.base_mut().angle = angle;

    let flow = Flow::new(flow_spacing, 0.4, flow_spacing).unwrap();
    filler.base_mut().spacing = flow.spacing() as CoordF;

    let params = FillParams {
        density,
        dont_adjust: false,
        ..FillParams::default()
    };
    let surface = Surface::with_expolygon(SurfaceType::Bottom, expolygon.clone());
    let paths = filler.fill_surface(&surface, &params);

    // Check whether any part was left uncovered.
    let line_offset = scale_(filler.base().spacing / 2.0 + crate::libslic3r::EPSILON) as f32;
    let mut grown_paths = Polygons::new();
    for p in &paths {
        polygons_append(
            &mut grown_paths,
            &offset_polyline(
                p,
                line_offset,
                DEFAULT_JOIN_TYPE,
                DEFAULT_MITER_LIMIT,
                EndType::OpenButt,
            ),
        );
    }

    // Shrink the initial expolygon a bit; this simulates the infill / perimeter
    // overlap that is usually applied.
    let shrunk = offset(expolygon, -(0.2 * scale_(flow_spacing as f64)) as f32);
    let mut uncovered = diff_ex(&shrunk, &grown_paths, ApplySafetyOffset::Yes);

    // Ignore very small dots.
    let scaled_flow_spacing = scale_(flow_spacing as f64).powi(2);
    uncovered.retain(|poly| expolygon::area(poly) >= scaled_flow_spacing);

    uncovered.is_empty()
}

#[test]
fn solid_surface_filled() {
    // The rounded slot from upstream's second "Solid surface fill" section. The
    // points are already scaled.
    let raw: &[(i64, i64)] = &[
        (59515297, 5422499),
        (59531249, 5578697),
        (59695801, 6123186),
        (59965713, 6630228),
        (60328214, 7070685),
        (60773285, 7434379),
        (61274561, 7702115),
        (61819378, 7866770),
        (62390306, 7924789),
        (62958700, 7866744),
        (63503012, 7702244),
        (64007365, 7434357),
        (64449960, 7070398),
        (64809327, 6634999),
        (65082143, 6123325),
        (65245005, 5584454),
        (65266967, 5422499),
        (66267307, 5422499),
        (66269190, 8310081),
        (66275379, 17810072),
        (66277259, 20697500),
        (65267237, 20697500),
        (65245004, 20533538),
        (65082082, 19994444),
        (64811462, 19488579),
        (64450624, 19048208),
        (64012101, 18686514),
        (63503122, 18415781),
        (62959151, 18251378),
        (62453416, 18198442),
        (62390147, 18197355),
        (62200087, 18200576),
        (61813519, 18252990),
        (61274433, 18415918),
        (60768598, 18686517),
        (60327567, 19047892),
        (59963609, 19493297),
        (59695865, 19994587),
        (59531222, 20539379),
        (59515153, 20697500),
        (58502480, 20697500),
        (58502480, 5422499),
    ];
    let e = ExPolygon {
        contour: Polygon::from_points(raw.iter().map(|&(x, y)| Point::new(x, y)).collect()),
        holes: vec![],
    };
    assert!(solid_surface_is_filled(&e, 0.55, 0.0, 1.0));
    assert!(solid_surface_is_filled(&e, 0.55, (PI / 2.0) as f32, 1.0));

    // The third section: a long thin strip at 45 degrees and 99% density.
    let strip = expoly(&[(0.0, 0.0), (98.0, 0.0), (98.0, 10.0), (0.0, 10.0)]);
    assert!(solid_surface_is_filled(&strip, 0.5, 45.0, 0.99));
}

// ---------------------------------------------------------------------------
// Hand-checkable properties on scaled inputs
// ---------------------------------------------------------------------------

/// Total extruded length of a rectilinear fill approximates
/// `area * density / spacing`.
///
/// A rectilinear sweep at `density` puts one line every `spacing / density`
/// millimetres, so the swept length over an area `A` is `A * density / spacing`.
/// The sweep is measured with the connectors switched off (`anchor_length_max`
/// below 0.05 makes `FillParams::dont_connect()` true), because the perimeter
/// connectors are real extrusion but are not part of that identity; the
/// connected fill is then checked to be at least as long, and not wildly longer.
#[test]
fn rectilinear_20mm_square_20_percent_length() {
    let side = 20.0f64;
    let spacing = 0.45f64;
    let density = 0.2f32;
    let e = ExPolygon {
        contour: square_mm(side),
        holes: vec![],
    };

    let mut filler = new_from_type(InfillPattern::Rectilinear).unwrap();
    filler.base_mut().spacing = spacing;
    let sweep_only = FillParams {
        density,
        dont_adjust: true,
        anchor_length: 0.0,
        anchor_length_max: 0.0,
        ..FillParams::default()
    };
    let sweep = filler.fill_surface(&surface_of(e.clone()), &sweep_only);
    assert!(!sweep.is_empty());

    let area_mm2 = side * side;
    let expected_mm = area_mm2 * density as f64 / spacing;
    let sweep_mm = unscale(total_length(&sweep) as CoordT);
    let rel = (sweep_mm - expected_mm).abs() / expected_mm;
    assert!(
        rel < 0.05,
        "sweep {sweep_mm:.2} mm vs expected {expected_mm:.2} mm ({:.1}% off)",
        rel * 100.0
    );

    // Connecting the lines along the perimeter only ever adds length, and for a
    // square at this density it adds well under half again.
    let connected = rectilinear_fill(&e, 0.0, spacing, density, true);
    let connected_mm = unscale(total_length(&connected) as CoordT);
    assert!(
        connected_mm >= sweep_mm - 1e-6,
        "connecting lost length: {connected_mm:.2} < {sweep_mm:.2}"
    );
    assert!(
        connected_mm < sweep_mm * 1.5,
        "connectors added {:.1}%",
        (connected_mm / sweep_mm - 1.0) * 100.0
    );
}

/// Every generated point lies inside the surface, within one scaled epsilon of
/// slack for the rounding in the sweep.
#[test]
fn rectilinear_paths_stay_inside_the_surface() {
    let e = ExPolygon {
        contour: square_mm(20.0),
        holes: vec![],
    };
    let paths = rectilinear_fill(&e, 0.0, 0.45, 0.2, true);
    assert!(!paths.is_empty());
    let grown = offset(&e, (10.0 * scaled_epsilon()) as f32);
    assert!(diff_pl(&paths, &grown).is_empty());
}

/// The filler's `spacing` is what `Flow::spacing()` gives, and `dont_adjust`
/// keeps it there.
#[test]
fn spacing_matches_flow_spacing() {
    let flow = Flow::new(0.45, 0.2, 0.4).unwrap();
    let mut filler = new_from_type(InfillPattern::Rectilinear).unwrap();
    filler.base_mut().spacing = flow.spacing() as CoordF;
    let params = FillParams {
        density: 0.2,
        dont_adjust: true,
        ..FillParams::default()
    };
    let e = ExPolygon {
        contour: square_mm(20.0),
        holes: vec![],
    };
    let paths = filler.fill_surface(&surface_of(e), &params);
    assert!(!paths.is_empty());
    assert!((filler.base().spacing - flow.spacing() as CoordF).abs() < 1e-12);
}

/// 100% density covers the surface: nothing is left uncovered once the paths are
/// grown by half a line width.
#[test]
fn full_density_covers_the_surface() {
    let e = ExPolygon {
        contour: square_mm(20.0),
        holes: vec![],
    };
    assert!(solid_surface_is_filled(&e, 0.45, 0.0, 1.0));
}

/// A zero density is not a legal input to a filler, and the sweep says so.
///
/// The brief for this port asked for "0% density gives nothing", but that is not
/// what upstream does: `FillRectilinear::fill_surface_by_lines` opens with
/// `assert(params.density > 0.0001f && params.density <= 1.f)` and, in a release
/// build, would go on to divide the line spacing by zero. `Fill.cpp` never
/// reaches it — `group_fills` does `else if (params.density <= 0) continue;` and
/// drops the surface before a filler is ever constructed — so the contract is
/// "the driver filters, the filler asserts". Both halves are pinned here rather
/// than papering over the assert with a filler-side guard, which would be a
/// silent divergence.
///
/// Release-ignored, because the assertion it is asserting on is a
/// `debug_assert!` -- which is the faithful port: upstream's `assert()` is
/// compiled out under `NDEBUG` and the release build really does go on to divide
/// by zero. Running this in release would therefore not fail, it would hang or
/// produce garbage. Without the `ignore` the `#[should_panic]` simply failed,
/// and `cargo test --workspace --release` -- the CI gate -- was red on `main`
/// because of it. `group_fills_drops_zero_density_sparse_surfaces` below is the
/// half of the contract that holds in both profiles, and it is the half a user
/// depends on.
#[test]
#[should_panic(expected = "params.density > 0.0001")]
#[cfg_attr(
    not(debug_assertions),
    ignore = "asserts on a debug_assert!, which release compiles out"
)]
fn zero_density_is_rejected_by_the_sweep() {
    let e = ExPolygon {
        contour: square_mm(20.0),
        holes: vec![],
    };
    let _ = rectilinear_fill(&e, 0.0, 0.45, 0.0, true);
}

/// The other half of the contract: `group_fills` drops a non-solid surface whose
/// density is zero, so no filler is built for it.
#[test]
fn group_fills_drops_zero_density_sparse_surfaces() {
    use super::fill::{group_fills, FillContext};
    use super::fill_base::LockRegionParam;
    use crate::layer_region::LayerRegion;
    use crate::print_config::{PrintConfig, PrintObjectConfig, PrintRegionConfig};
    use crate::print_region::PrintRegion;

    let print_config = PrintConfig::default();
    let object_config = PrintObjectConfig::default();
    let mut region_config = PrintRegionConfig::default();
    assert!(region_config.set_option("sparse_infill_density", crate::config::ConfigOption::Percent(0.0)));
    let regions = vec![PrintRegion::new(region_config)];

    let mut layerm = LayerRegion::new(0);
    layerm.fill_surfaces.surfaces.push(surface_of(ExPolygon {
        contour: square_mm(20.0),
        holes: vec![],
    }));

    let ctx = FillContext {
        layer_id: 1,
        print_z: 0.4,
        height: 0.2,
        print_config: &print_config,
        object_config: &object_config,
        object_fill_data: Default::default(),
        object_trafo: Default::default(),
    };
    let mut lock_param = LockRegionParam::default();
    let fills = group_fills(&[layerm], &regions, &ctx, &mut lock_param);
    assert!(
        fills.is_empty(),
        "a 0% sparse surface should not produce a SurfaceFill"
    );
}

/// `connect_infill` must not leave zero-length segments or a self-touching
/// polyline behind.
#[test]
fn connected_infill_has_no_degenerate_segments() {
    let e = annulus_mm(20.0, 8.0);
    let mut filler = new_from_type(InfillPattern::Rectilinear).unwrap();
    filler.base_mut().spacing = 0.45;
    let params = FillParams {
        density: 0.35,
        dont_adjust: true,
        // Anything above 0.05 makes `dont_connect()` false, i.e. runs
        // `connect_infill` rather than plain chaining.
        anchor_length: 1000.0,
        anchor_length_max: 1000.0,
        ..FillParams::default()
    };
    let paths = filler.fill_surface(&surface_of(e), &params);
    assert!(!paths.is_empty());
    for (i, pl) in paths.iter().enumerate() {
        assert!(pl.points.len() >= 2, "path {i} has {} points", pl.points.len());
        for w in pl.points.windows(2) {
            assert_ne!(w[0], w[1], "path {i} has a zero-length segment");
        }
        // No point may repeat except a closed polyline's endpoints.
        let n = pl.points.len();
        let closed = pl.points[0] == pl.points[n - 1];
        let body = if closed {
            &pl.points[..n - 1]
        } else {
            &pl.points[..]
        };
        let mut seen = body.to_vec();
        seen.sort_by_key(|p| (p.x, p.y));
        let before = seen.len();
        seen.dedup();
        assert_eq!(before, seen.len(), "path {i} revisits a point");
    }
}

// ---------------------------------------------------------------------------
// Per-pattern smoke tests
// ---------------------------------------------------------------------------

/// Every pattern that is expected to generate something does so on a plain
/// square and on an annulus, and stays inside the island.
///
/// The three whole-object generators ([`super::fill_adaptive`] twice and
/// [`super::fill_lightning`]) cannot fill a bare `ExPolygon`, so they are
/// exercised by `print_object::tests::the_whole_object_infill_patterns_reach_production`
/// on a real slice instead; [`whole_object_patterns_emit_nothing_without_their_data`]
/// keeps their no-data behaviour pinned.
#[test]
fn every_ported_pattern_fills_a_square_and_an_annulus() {
    const PATTERNS: &[InfillPattern] = &[
        InfillPattern::Rectilinear,
        InfillPattern::AlignedRectilinear,
        InfillPattern::Monotonic,
        InfillPattern::MonotonicLine,
        InfillPattern::Grid,
        InfillPattern::Triangles,
        InfillPattern::Stars,
        InfillPattern::Cubic,
        InfillPattern::QuarterCubic,
        InfillPattern::Line,
        InfillPattern::Concentric,
        InfillPattern::Honeycomb,
        InfillPattern::Honeycomb3D,
        InfillPattern::Gyroid,
        InfillPattern::TpmsD,
        InfillPattern::TpmsFk,
        InfillPattern::CrossHatch,
        InfillPattern::ArchimedeanChords,
        InfillPattern::HilbertCurve,
        InfillPattern::OctagramSpiral,
        InfillPattern::ZigZag,
        InfillPattern::CrossZag,
        InfillPattern::LateralLattice,
        InfillPattern::LateralHoneycomb,
        InfillPattern::SupportBase,
    ];

    let square = ExPolygon {
        contour: square_mm(20.0),
        holes: vec![],
    };
    let annulus = annulus_mm(20.0, 8.0);

    for &pattern in PATTERNS {
        for (name, island) in [("square", &square), ("annulus", &annulus)] {
            let mut filler = new_from_type(pattern).unwrap_or_else(|| {
                panic!("{pattern:?} has no filler");
            });
            {
                let b = filler.base_mut();
                b.spacing = 0.45;
                b.z = 1.0;
                b.layer_id = 3;
                b.angle = 0.0;
                b.bounding_box = expolygon::get_extents(island);
            }
            let params = FillParams {
                density: 0.3,
                dont_adjust: true,
                // `FillParams`'s own defaults for these are 0/0, which is what
                // upstream's struct initialiser says; `Fill.cpp` overwrites them
                // from `lateral_lattice_angle_{1,2}`, whose config defaults are
                // +/-45 degrees. With both at zero, `FillLateralLattice` sweeps
                // the same angle and shift twice and hands `connect_infill` two
                // coincident contour points, which trips its
                // `idx_start != idx_end` assertion. Feed the config defaults.
                lateral_lattice_angle_1: -45.0,
                lateral_lattice_angle_2: 45.0,
                ..FillParams::default()
            };
            let paths = filler.fill_surface(&surface_of(island.clone()), &params);
            assert!(!paths.is_empty(), "{pattern:?} produced nothing on the {name}");
            // In bounds: the pattern may run a little outside because the
            // connectors follow the perimeter, so allow one line width.
            let grown = offset(island, scale_(0.45) as f32);
            assert!(diff_pl(&paths, &grown).is_empty(), "{pattern:?} left the {name}");
        }
    }
}

/// The three whole-object patterns emit nothing when their whole-object data is
/// missing, rather than something wrong.
///
/// `ipAdaptiveCubic` / `ipSupportCubic` and `ipLightning` need an octree or a
/// `FillLightning::Generator` that only the print object can build. They are no
/// longer *deferred* — `PrintObject::prepare_adaptive_infill_data()` and
/// `PrintObject::prepare_lightning_infill_data()` supply that data on every real
/// slice, and `print_object::tests::the_whole_object_infill_patterns_reach_production`
/// pins that they now fill a sliced cube. What is left here is the defensive
/// half: handed a bare `ExPolygon` and no data, where upstream would dereference
/// a null pointer, they must produce nothing.
#[test]
fn whole_object_patterns_emit_nothing_without_their_data() {
    let square = ExPolygon {
        contour: square_mm(20.0),
        holes: vec![],
    };
    for pattern in [
        InfillPattern::AdaptiveCubic,
        InfillPattern::SupportCubic,
        InfillPattern::Lightning,
    ] {
        let mut filler = new_from_type(pattern).unwrap();
        filler.base_mut().spacing = 0.45;
        filler.base_mut().bounding_box = expolygon::get_extents(&square);
        let params = FillParams {
            density: 0.3,
            ..FillParams::default()
        };
        let paths = filler.fill_surface(&surface_of(square.clone()), &params);
        assert!(
            paths.is_empty(),
            "{pattern:?} now fills a bare ExPolygon - move it into \
             every_ported_pattern_fills_a_square_and_an_annulus"
        );
    }
}

// ---------------------------------------------------------------------------
// Fill.cpp driver
// ---------------------------------------------------------------------------

#[test]
fn infill_rotation_angle_plain_paths() {
    use super::fill::calculate_infill_rotation_angle;
    // An empty template is just the fixed angle, in radians.
    assert!((calculate_infill_rotation_angle(0, 45.0, "") - PI / 4.0).abs() < 1e-12);
    assert!((calculate_infill_rotation_angle(7, 90.0, "") - PI / 2.0).abs() < 1e-12);
    // A plain list is indexed modulo its length.
    assert!((calculate_infill_rotation_angle(0, 0.0, "0,90") - 0.0).abs() < 1e-12);
    assert!((calculate_infill_rotation_angle(1, 0.0, "0,90") - PI / 2.0).abs() < 1e-12);
    assert!((calculate_infill_rotation_angle(2, 0.0, "0,90") - 0.0).abs() < 1e-12);
    assert!((calculate_infill_rotation_angle(3, 0.0, "0,90") - PI / 2.0).abs() < 1e-12);
    // A metalanguage template falls back to the fixed angle; see the doc comment
    // on `calculate_infill_rotation_angle`. When the parser lands, this
    // assertion must be replaced rather than deleted.
    assert!((calculate_infill_rotation_angle(3, 30.0, "45/10N") - PI / 6.0).abs() < 1e-12);
}

#[test]
fn surface_fill_params_order_bridges_first() {
    use super::fill::SurfaceFillParams;
    use std::cmp::Ordering;
    // Sorted by *decreasing* bridging angle, so the larger angle comes first.
    let mut a = SurfaceFillParams {
        bridge_angle: 1.0,
        ..SurfaceFillParams::default()
    };
    let mut b = SurfaceFillParams {
        bridge_angle: 0.0,
        ..SurfaceFillParams::default()
    };
    assert_eq!(a.cmp_upstream(&b), Ordering::Less);
    assert_eq!(b.cmp_upstream(&a), Ordering::Greater);
    // Everything else is increasing.
    a.bridge_angle = 0.0;
    a.extruder = 1;
    b.extruder = 2;
    assert_eq!(a.cmp_upstream(&b), Ordering::Less);
    // Two defaults are equal, which is what makes them share one SurfaceFill.
    let c = SurfaceFillParams::default();
    let d = SurfaceFillParams::default();
    assert_eq!(c.cmp_upstream(&d), Ordering::Equal);
    assert!(c.eq_upstream(&d));
    // `idx` is not part of the ordering: upstream mutates it through the set.
    let e = SurfaceFillParams {
        idx: 17,
        ..SurfaceFillParams::default()
    };
    assert_eq!(c.cmp_upstream(&e), Ordering::Equal);
}

#[test]
fn group_fills_on_an_empty_layer_is_empty() {
    use super::fill::{group_fills, FillContext};
    use super::fill_base::LockRegionParam;
    use crate::print_config::{PrintConfig, PrintObjectConfig};
    let print_config = PrintConfig::default();
    let object_config = PrintObjectConfig::default();
    let ctx = FillContext {
        layer_id: 0,
        print_z: 0.2,
        height: 0.2,
        print_config: &print_config,
        object_config: &object_config,
        object_fill_data: Default::default(),
        object_trafo: Default::default(),
    };
    let mut lock_param = LockRegionParam::default();
    let fills = group_fills(&[], &[], &ctx, &mut lock_param);
    assert!(fills.is_empty());
}

/// A surface whose infill would collapse to nothing must not panic the driver.
#[test]
fn make_fill_on_an_empty_layer_is_empty() {
    use super::fill::{make_fill, FillContext};
    use crate::bounding_box::BoundingBox;
    use crate::print_config::{PrintConfig, PrintObjectConfig};
    let print_config = PrintConfig::default();
    let object_config = PrintObjectConfig::default();
    let ctx = FillContext {
        layer_id: 0,
        print_z: 0.2,
        height: 0.2,
        print_config: &print_config,
        object_config: &object_config,
        object_fill_data: Default::default(),
        object_trafo: Default::default(),
    };
    let bbox = BoundingBox::from_min_max(Point::new(0, 0), Point::new_scale(20.0, 20.0));
    let out = make_fill(&[], &[], &bbox, &ctx);
    assert!(out.is_empty());
}

/// `symmetric_y` mirrors an island about a vertical axis and keeps its winding.
#[test]
fn multiline_fill_is_a_noop_below_two_lines() {
    use super::fill_base::multiline_fill;
    let mut pls: Polylines = vec![crate::polyline::Polyline::from_two_points(
        Point::new_scale(0.0, 0.0),
        Point::new_scale(10.0, 0.0),
    )];
    let before = pls.clone();
    let params = FillParams {
        multiline: 1,
        ..FillParams::default()
    };
    multiline_fill(&mut pls, &params, 0.45);
    assert_eq!(pls, before);
}

/// `ExPolygons` helper used by [`solid_surface_is_filled`]: make sure the test's
/// own annulus really has a hole, so that the in-bounds assertions above are not
/// vacuously true.
#[test]
fn test_annulus_is_an_annulus() {
    let a = annulus_mm(20.0, 8.0);
    assert_eq!(a.holes.len(), 1);
    let outer = a.contour.area().abs();
    let inner = a.holes[0].area().abs();
    assert!((outer - scale_(20.0) * scale_(20.0)).abs() < scale_(0.001) * scale_(0.001));
    assert!((inner - scale_(8.0) * scale_(8.0)).abs() < scale_(0.001) * scale_(0.001));
    let _: ExPolygons = vec![a];
}

// ---------------------------------------------------------------------------
// align_infill_direction_to_model
// ---------------------------------------------------------------------------

/// Build a one-region, one-surface layer and return the infill angle
/// `group_fills` assigns to it under the given object transform.
#[cfg(test)]
fn sparse_infill_angle_under_trafo(align: bool, trafo: crate::point::Transform3d) -> f32 {
    use super::fill::{group_fills, FillContext};
    use super::fill_base::LockRegionParam;
    use crate::layer_region::LayerRegion;
    use crate::print_config::{PrintConfig, PrintObjectConfig, PrintRegionConfig};
    use crate::print_region::PrintRegion;

    let print_config = PrintConfig::default();
    let object_config = PrintObjectConfig::default();
    let mut region_config = PrintRegionConfig::default();
    assert!(region_config.set_option(
        "align_infill_direction_to_model",
        crate::config::ConfigOption::Bool(align),
    ));
    let regions = vec![PrintRegion::new(region_config)];

    let mut layerm = LayerRegion::new(0);
    layerm.fill_surfaces.surfaces.push(surface_of(ExPolygon {
        contour: square_mm(20.0),
        holes: vec![],
    }));

    let ctx = FillContext {
        layer_id: 1,
        print_z: 0.4,
        height: 0.2,
        print_config: &print_config,
        object_config: &object_config,
        object_fill_data: Default::default(),
        object_trafo: trafo,
    };
    let mut lock_param = LockRegionParam::default();
    let fills = group_fills(&[layerm], &regions, &ctx, &mut lock_param);
    assert_eq!(
        fills.len(),
        1,
        "the sparse surface should produce one SurfaceFill"
    );
    fills[0].params.angle
}

/// A Z rotation of the object's transform, as `Model::ModelInstance` would build.
#[cfg(test)]
fn rotate_z(radians: f64) -> crate::point::Transform3d {
    let (s, c) = radians.sin_cos();
    crate::point::Transform3d {
        linear: crate::point::Matrix3d::from_rows([c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]),
        translation: crate::point::Vec3d::new(0.0, 0.0, 0.0),
    }
}

/// `align_infill_direction_to_model` rotates the infill with the model: with the
/// flag on, a 30 degree object rotation moves the sparse infill angle by exactly
/// 30 degrees; with it off, the same rotation leaves the angle on the bed.
#[test]
fn align_infill_direction_to_model_rotates_the_infill_with_the_object() {
    let thirty = std::f64::consts::PI / 6.0;

    let off_upright = sparse_infill_angle_under_trafo(false, crate::point::Transform3d::identity());
    let off_rotated = sparse_infill_angle_under_trafo(false, rotate_z(thirty));
    assert_eq!(
        off_upright, off_rotated,
        "with the flag off the infill stays aligned to the bed"
    );

    let on_upright = sparse_infill_angle_under_trafo(true, crate::point::Transform3d::identity());
    assert_eq!(
        on_upright, off_upright,
        "an unrotated object contributes atan2(0, 1) = 0"
    );

    let on_rotated = sparse_infill_angle_under_trafo(true, rotate_z(thirty));
    let delta = on_rotated - on_upright;
    assert!(
        (delta as f64 - thirty).abs() < 1e-6,
        "expected the angle to move by 30 degrees, got {} rad",
        delta
    );
}

/// The term is `atan2(m(1,0), m(0,0))` of the raw matrix, so a 180 degree
/// rotation lands on `+PI` and a mirror about Y (which upstream does not
/// special-case) is read as a rotation too.
#[test]
fn object_trafo_rotation_z_reads_the_raw_matrix_entries() {
    use super::fill::object_trafo_rotation_z;
    assert_eq!(
        object_trafo_rotation_z(&crate::point::Transform3d::identity()),
        0.0
    );
    let quarter = object_trafo_rotation_z(&rotate_z(std::f64::consts::FRAC_PI_2));
    assert!((quarter - std::f32::consts::FRAC_PI_2).abs() < 1e-6);
    let half = object_trafo_rotation_z(&rotate_z(std::f64::consts::PI));
    assert!((half - std::f32::consts::PI).abs() < 1e-6);
    // Mirror about the Y axis: m(0,0) = -1, m(1,0) = 0 -> atan2(0, -1) = +PI.
    let mirrored = crate::point::Transform3d {
        linear: crate::point::Matrix3d::from_rows([-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
        translation: crate::point::Vec3d::new(0.0, 0.0, 0.0),
    };
    assert_eq!(object_trafo_rotation_z(&mirrored), std::f32::consts::PI);
}

/// `group_fills` fills a `LockRegionParam` for the locked-zag pattern, and both
/// of its association-list helpers (`append_density_param`,
/// `append_flow_param`) run on every real slice that uses the pattern and had
/// no test.
///
/// Upstream these are `std::map<float, ExPolygons>` and
/// `std::map<Flow, ExPolygons>` (Fill.cpp:820-834); `f32` and `Flow` are not
/// `Ord` here, so the port keeps association lists, sorted the way the maps
/// iterate: ascending density, and ascending `Flow::mm3_per_mm()`, which is all
/// `Flow::operator<` compares. `FillLockedZag::fill_surface_locked_zag` walks
/// them in that order, so it decides which skeleton / skin lines are generated
/// and emitted first.
#[test]
fn locked_zag_groups_surfaces_by_their_skin_and_skeleton_density() {
    use super::fill::{group_fills, FillContext};
    use super::fill_base::LockRegionParam;
    use crate::config::ConfigOption;
    use crate::layer_region::LayerRegion;
    use crate::print_config::{PrintConfig, PrintObjectConfig, PrintRegionConfig};
    use crate::print_region::PrintRegion;

    let print_config = PrintConfig::default();
    let object_config = PrintObjectConfig::default();

    // Two regions, identical but for their skin and skeleton densities, so the
    // two surfaces of each region must merge into one entry and the two regions
    // must not merge with each other.
    let region = |skin: f64, skeleton: f64, skin_width: f64| {
        let mut c = PrintRegionConfig::default();
        assert!(c.set_option(
            "sparse_infill_pattern",
            ConfigOption::enum_value(InfillPattern::LockedZag)
        ));
        assert!(c.set_option("skin_infill_density", ConfigOption::Percent(skin)));
        assert!(c.set_option("skeleton_infill_density", ConfigOption::Percent(skeleton)));
        // The skin line widths differ between the regions and the skeleton ones
        // do not, so the two flow lists below exercise opposite halves of
        // `append_flow_param`: one must split, the other must merge.
        assert!(c.set_option(
            "skin_infill_line_width",
            ConfigOption::FloatOrPercent(crate::config::FloatOrPercent::new(skin_width, false))
        ));
        PrintRegion::new(c)
    };
    let regions = vec![region(40.0, 30.0, 0.45), region(15.0, 60.0, 0.65)];

    let layer_region = |region_id: usize, x: f64| {
        let mut lm = LayerRegion::new(region_id);
        for offset in [x, x + 30.0] {
            let mut contour = square_mm(20.0);
            for p in contour.points.iter_mut() {
                p.x += Point::new_scale(offset, 0.0).x;
            }
            lm.fill_surfaces.surfaces.push(surface_of(ExPolygon {
                contour,
                holes: vec![],
            }));
        }
        lm
    };

    let ctx = FillContext {
        layer_id: 1,
        print_z: 0.4,
        height: 0.2,
        print_config: &print_config,
        object_config: &object_config,
        object_fill_data: Default::default(),
        object_trafo: Default::default(),
    };
    let mut lock_param = LockRegionParam::default();
    let fills = group_fills(
        &[layer_region(0, 0.0), layer_region(1, 100.0)],
        &regions,
        &ctx,
        &mut lock_param,
    );
    assert!(
        !fills.is_empty(),
        "the locked-zag surfaces should still produce fills"
    );

    // Two distinct densities, one entry each, each carrying that region's two
    // surfaces. An `append_density_param` that pushed unconditionally would
    // give four entries of one expolygon; one that merged everything would give
    // one entry of four.
    let skin: Vec<(f32, usize)> = lock_param
        .skin_density_params
        .iter()
        .map(|(d, e)| (*d, e.len()))
        .collect();
    assert_eq!(skin, vec![(0.15, 2), (0.40, 2)], "skin: {skin:?}");

    let skeleton: Vec<(f32, usize)> = lock_param
        .skeleton_density_params
        .iter()
        .map(|(d, e)| (*d, e.len()))
        .collect();
    assert_eq!(skeleton, vec![(0.30, 2), (0.60, 2)], "skeleton: {skeleton:?}");

    // Ascending, not first-seen: region 1's 0.15 precedes region 0's 0.40 for
    // the skin, while region 0's 0.30 precedes region 1's 0.60 for the
    // skeleton. The regions were given densities running in opposite
    // directions on purpose, so a first-seen list could not satisfy both.
    assert!(skin[0].0 < skin[1].0);
    assert!(skeleton[0].0 < skeleton[1].0);

    // The flow lists group the same way, on `Flow` equality. The two regions
    // were given different skin line widths, so their skin flows differ and the
    // list splits two and two; a helper that merged everything into the first
    // entry would give a single entry of four.
    let skin_flows: Vec<usize> = lock_param.skin_flow_params.iter().map(|(_, e)| e.len()).collect();
    assert_eq!(skin_flows, vec![2, 2], "skin flows: {skin_flows:?}");
    // Ascending cross-section: region 0's 0.45 mm skin line before region 1's
    // 0.65 mm one.
    assert!(
        lock_param.skin_flow_params[0].0.width() < lock_param.skin_flow_params[1].0.width(),
        "the two skin flows must really differ, thinnest first"
    );
    // The skeleton line width was left at its default in both regions, so all
    // four surfaces share one flow: this is the merging half.
    let skeleton_flows: Vec<usize> = lock_param
        .skeleton_flow_params
        .iter()
        .map(|(_, e)| e.len())
        .collect();
    assert_eq!(skeleton_flows, vec![4], "skeleton flows: {skeleton_flows:?}");
}

/// `FillLockedZag::fill_surface_extrusion` / `fill_surface_locked_zag`
/// (FillRectilinear.cpp:3491-3605) consume the `LockRegionParam` above.
///
/// Before they were ported the lock parameters were stored and dropped, and
/// `skin_infill_density`, `skeleton_infill_density`, `skin_infill_depth`,
/// `infill_lock_depth`, `skin_infill_line_width` and
/// `skeleton_infill_line_width` changed nothing (the pin that said so,
/// `the_locked_zag_lock_param_is_collected_and_not_yet_used`, is replaced by
/// this test). What upstream does, and what is asserted here:
///
/// * the *skeleton* is the surface shrunk by `skin_infill_depth`, grown back by
///   `infill_lock_depth` and clipped to the surface, filled at the skeleton
///   density and extruded at the skeleton flow's width;
/// * the *skin* is the band the shrink removed, filled at the skin density
///   (with `locked_zag` off) and extruded at the skin flow's width;
/// * the skeleton collection comes first.
///
/// End to end, both a default and a non-default locked-zag slice of the 20 mm
/// cube reproduce an OrcaSlicer 2.3.2 oracle segment for segment (see the
/// `sparse_infill_pattern=lockedzag` reachability rows).
#[test]

fn locked_zag_fills_skin_and_skeleton_at_their_own_density_and_width() {
    use super::fill_base::{Fill, LockRegionParam};
    use super::fill_rectilinear::FillLockedZag;
    use crate::extrusion_entity::ExtrusionEntity;
    use crate::extrusion_role::ExtrusionRole;

    let side = 20.0;
    let square = ExPolygon {
        contour: square_mm(side),
        holes: vec![],
    };
    let surface = surface_of(square.clone());
    let skin_flow = Flow::new(0.5, 0.2, 0.4).unwrap();
    let skeleton_flow = Flow::new(0.4, 0.2, 0.4).unwrap();
    let (skin_depth, lock_depth) = (4.0, 1.5);

    let run = |skin_density: f32, skeleton_density: f32| {
        let mut f = FillLockedZag::default();
        let b = f.base_mut();
        b.spacing = 0.45;
        b.angle = 0.0;
        b.layer_id = 2;
        // The object box is centred on the origin, as a real slice's is: the
        // skeleton pass rotates by a further 90 degrees (`locked_zag`,
        // FillRectilinear.cpp:2763) and `extended_object_bounding_box` scales
        // the box about the origin, so a box in one quadrant would miss the
        // rotated surface and yield no skeleton at all.
        b.bounding_box = crate::bounding_box::BoundingBox::from_min_max(
            Point::new_scale(-side, -side),
            Point::new_scale(side, side),
        );
        f.set_lock_region_param(&LockRegionParam {
            skin_density_params: vec![(skin_density, vec![square.clone()])],
            skeleton_density_params: vec![(skeleton_density, vec![square.clone()])],
            skin_flow_params: vec![(skin_flow, vec![square.clone()])],
            skeleton_flow_params: vec![(skeleton_flow, vec![square.clone()])],
        });
        let params = FillParams {
            density: 0.2,
            locked_zag: true,
            skin_infill_depth: scale_(skin_depth) as f32,
            infill_lock_depth: scale_(lock_depth) as f32,
            // Fill.cpp: `using_internal_flow = !is_solid() && !bridge`, true for
            // sparse infill, so each flow keeps its own width.
            using_internal_flow: true,
            extrusion_role: ExtrusionRole::InternalInfill,
            flow: skeleton_flow,
            ..FillParams::default()
        };
        let mut out = Vec::new();
        f.fill_surface_extrusion(&surface, &params, &mut out);
        assert_eq!(out.len(), 1, "one collection");
        let ExtrusionEntity::Collection(c) = &out[0] else {
            panic!("expected a collection");
        };
        c.entities
            .iter()
            .map(|e| match e {
                ExtrusionEntity::Path(p) => p.clone(),
                other => panic!("expected plain paths, got {other:?}"),
            })
            .collect::<Vec<_>>()
    };

    let paths = run(0.4, 0.1);
    let (skeleton, skin): (Vec<_>, Vec<_>) = paths.iter().partition(|p| (p.width - 0.4).abs() < 1e-6);
    assert!(
        !skeleton.is_empty(),
        "no path at the skeleton flow's 0.4 mm width"
    );
    assert!(
        skin.iter().all(|p| (p.width - 0.5).abs() < 1e-6),
        "every other path is at the skin flow's 0.5 mm width"
    );
    assert!(!skin.is_empty(), "no path at the skin flow's width");
    // Skeleton first.
    let first_skin = paths.iter().position(|p| (p.width - 0.5).abs() < 1e-6).unwrap();
    assert!(paths[..first_skin].iter().all(|p| (p.width - 0.4).abs() < 1e-6));
    assert!(paths[first_skin..].iter().all(|p| (p.width - 0.5).abs() < 1e-6));

    // The skeleton stays within the surface shrunk by skin_depth - lock_depth;
    // the skin never enters the surface shrunk by skin_depth.
    let lo_skel = skin_depth - lock_depth;
    let tol = 0.01;
    for p in &skeleton {
        for pt in &p.polyline.points {
            let (x, y) = (unscale(pt.x), unscale(pt.y));
            assert!(
                x > lo_skel - tol
                    && x < side - lo_skel + tol
                    && y > lo_skel - tol
                    && y < side - lo_skel + tol,
                "skeleton point ({x}, {y}) outside the locked core"
            );
        }
    }
    for p in &skin {
        let mid = |a: CoordT, b: CoordT| unscale((a + b) / 2);
        for w in p.polyline.points.windows(2) {
            let (x, y) = (mid(w[0].x, w[1].x), mid(w[0].y, w[1].y));
            let inner = x > skin_depth + tol
                && x < side - skin_depth - tol
                && y > skin_depth + tol
                && y < side - skin_depth - tol;
            assert!(
                !inner,
                "skin segment midpoint ({x}, {y}) inside the skeleton core"
            );
        }
    }

    // Each density moves only its own band.
    let len = |paths: &[crate::extrusion_entity::ExtrusionPath], w: f32| -> f64 {
        paths
            .iter()
            .filter(|p| (p.width - w).abs() < 1e-6)
            .map(|p| p.polyline.length())
            .sum()
    };
    let denser_skin = run(0.8, 0.1);
    let denser_skeleton = run(0.4, 0.3);
    assert!(
        len(&denser_skin, 0.5) > 1.5 * len(&paths, 0.5),
        "skin density ignored"
    );
    assert!(
        (len(&denser_skin, 0.4) - len(&paths, 0.4)).abs() < 1.0,
        "skin density moved the skeleton"
    );
    assert!(
        len(&denser_skeleton, 0.4) > 2.0 * len(&paths, 0.4),
        "skeleton density ignored"
    );
    assert!(
        (len(&denser_skeleton, 0.5) - len(&paths, 0.5)).abs() < 1.0,
        "skeleton density moved the skin"
    );
}

/// `calculate_infill_rotation_angle`'s rotation-template metalanguage
/// (Fill.cpp:52-217), pinned against OrcaSlicer 2.3.2.
///
/// The oracle is `tools/orca_oracle.py` on `M1_calibration_cube_20mm.stl` with
/// the P1S / `0.20mm_Standard_BBL_X1C` / Generic PLA trio,
/// `sparse_infill_pattern = zig-zag` (rectilinear) and
/// `sparse_infill_rotate_template = 0!,+90/10,-45N20%*2,+60/3mm,30#5,+15`,
/// which exercises a one-shot absolute angle, a linear relative turn over a
/// layer count, a repeated sinus joint over a percentage of the height, a
/// millimetre range, the `#` step joint and a bare relative step. The table is
/// the length-weighted dominant `; FEATURE: Sparse infill` direction of every
/// sparse layer of that file, in degrees modulo 180, rounded to half a degree.
/// The filler adds its own constant rotation, so the evaluator's angle must
/// equal the bed direction up to one constant offset on every layer.
/// `top_shell_layers` is 5 and `bottom_shell_layers` 3 in that profile chain.
///
/// That first template never reaches its `N20%`: upstream's `strtol` for the
/// `*2` repeat count leaves the parse cursor after the `2`, so the joint and
/// the length between the angle and the `*` are skipped. The second template,
/// `0!,+90N20%,-60B,+45z0.4c,+30T,-30Q5`, reaches the sinus joints, a
/// percentage of the object height, the `B` / `T` shell counts, centimetres and
/// the cubic joint.
#[test]
fn the_rotation_template_metalanguage_matches_the_oracle_layer_by_layer() {
    use super::fill::{
        calculate_infill_rotation_angle, calculate_infill_rotation_angle_for_object, RotationTemplateObject,
    };
    const TEMPLATE_1: &str = "0!,+90/10,-45N20%*2,+60/3mm,30#5,+15";
    const ORACLE_1: &[(usize, f64)] = &[
        (3, 27.0),
        (4, 36.0),
        (5, 45.0),
        (6, 54.0),
        (7, 63.0),
        (8, 72.0),
        (9, 81.0),
        (10, 90.0),
        (11, 45.0),
        (12, 45.0),
        (13, 49.0),
        (14, 53.0),
        (15, 57.0),
        (16, 61.0),
        (17, 65.0),
        (18, 69.0),
        (19, 73.0),
        (20, 77.0),
        (21, 81.0),
        (22, 85.0),
        (23, 89.0),
        (24, 93.0),
        (25, 97.0),
        (26, 101.0),
        (27, 105.0),
        (28, 30.0),
        (29, 30.0),
        (30, 30.0),
        (31, 30.0),
        (32, 30.0),
        (33, 45.0),
        (34, 54.0),
        (35, 63.0),
        (36, 72.0),
        (37, 81.0),
        (38, 90.0),
        (39, 99.0),
        (40, 108.0),
        (41, 117.0),
        (42, 126.0),
        (43, 135.0),
        (44, 90.0),
        (45, 90.0),
        (46, 94.0),
        (47, 98.0),
        (48, 102.0),
        (49, 106.0),
        (50, 110.0),
        (51, 114.0),
        (52, 118.0),
        (53, 122.0),
        (54, 126.0),
        (55, 130.0),
        (56, 134.0),
        (57, 138.0),
        (58, 142.0),
        (59, 146.0),
        (60, 150.0),
        (61, 30.0),
        (62, 30.0),
        (63, 30.0),
        (64, 30.0),
        (65, 30.0),
        (66, 45.0),
        (67, 54.0),
        (68, 63.0),
        (69, 72.0),
        (70, 81.0),
        (71, 90.0),
        (72, 99.0),
        (73, 108.0),
        (74, 117.0),
        (75, 126.0),
        (76, 135.0),
        (77, 90.0),
        (78, 90.0),
        (79, 94.0),
        (80, 98.0),
        (81, 102.0),
        (82, 106.0),
        (83, 110.0),
        (84, 114.0),
        (85, 118.0),
        (86, 122.0),
        (87, 126.0),
        (88, 130.0),
        (89, 134.0),
        (90, 138.0),
        (91, 142.0),
        (92, 146.0),
        (93, 150.0),
        (94, 30.0),
    ];
    const TEMPLATE_2: &str = "0!,+90N20%,-60B,+45z0.4c,+30T,-30Q5";
    const ORACLE_2: &[(usize, f64)] = &[
        (3, 2.0),
        (4, 4.5),
        (5, 8.0),
        (6, 13.5),
        (7, 20.0),
        (8, 27.5),
        (9, 36.0),
        (10, 45.0),
        (11, 54.0),
        (12, 62.5),
        (13, 70.0),
        (14, 76.5),
        (15, 82.0),
        (16, 85.5),
        (17, 88.0),
        (18, 89.5),
        (19, 90.0),
        (20, 90.0),
        (21, 30.0),
        (22, 150.0),
        (23, 90.0),
        (24, 93.5),
        (25, 96.5),
        (26, 99.5),
        (27, 102.5),
        (28, 105.0),
        (29, 107.0),
        (30, 108.5),
        (31, 110.0),
        (32, 111.5),
        (33, 112.5),
        (34, 113.5),
        (35, 115.0),
        (36, 116.5),
        (37, 118.0),
        (38, 120.0),
        (39, 122.5),
        (40, 125.5),
        (41, 128.5),
        (42, 131.5),
        (43, 135.0),
        (44, 165.0),
        (45, 15.0),
        (46, 45.0),
        (47, 75.0),
        (48, 105.0),
        (49, 90.5),
        (50, 81.5),
        (51, 77.0),
        (52, 75.0),
        (53, 75.0),
        (54, 75.0),
        (55, 75.5),
        (56, 77.0),
        (57, 79.5),
        (58, 83.0),
        (59, 88.5),
        (60, 95.0),
        (61, 102.5),
        (62, 111.0),
        (63, 120.0),
        (64, 129.0),
        (65, 137.5),
        (66, 145.0),
        (67, 151.5),
        (68, 157.0),
        (69, 160.5),
        (70, 163.0),
        (71, 164.5),
        (72, 165.0),
        (73, 165.0),
        (74, 105.0),
        (75, 45.0),
        (76, 165.0),
        (77, 168.5),
        (78, 171.5),
        (79, 174.5),
        (80, 177.5),
        (81, 180.0),
        (82, 2.0),
        (83, 3.5),
        (84, 5.0),
        (85, 6.5),
        (86, 7.5),
        (87, 8.5),
        (88, 10.0),
        (89, 11.5),
        (90, 13.0),
        (91, 15.0),
        (92, 17.5),
        (93, 20.5),
        (94, 23.5),
    ];
    let object = RotationTemplateObject {
        layers: (0..100)
            .map(|i| {
                let print_z = 0.2 * (i + 1) as f64;
                (print_z - 0.2, print_z - 0.1, print_z)
            })
            .collect(),
        height: scale_(20.0) as CoordT,
        layer_height: 0.2,
        bottom_shell_layers: 3,
        top_shell_layers: 5,
    };
    let modp = |d: f64| d.rem_euclid(180.0);
    let ours = |layer: usize, template: &str| {
        crate::geometry::rad2deg(calculate_infill_rotation_angle_for_object(
            Some(&object),
            layer,
            0.0,
            template,
        ))
    };
    for (template, oracle) in [(TEMPLATE_1, ORACLE_1), (TEMPLATE_2, ORACLE_2)] {
        let offset = modp(oracle[0].1 - ours(oracle[0].0, template));
        for &(layer, bed) in oracle {
            let want = modp(ours(layer, template) + offset);
            let diff = (want - bed).abs().min(180.0 - (want - bed).abs());
            assert!(
                diff <= 0.5,
                "{template}, layer {layer}: the evaluator gives {:.3} deg (+{offset:.1} offset = {want:.3}),                  OrcaSlicer laid {bed}",
                ours(layer, template)
            );
        }
    }
    // Without the object stack the metalanguage falls back to the fixed angle.
    assert_eq!(
        calculate_infill_rotation_angle(40, 45.0, TEMPLATE_2),
        crate::geometry::deg2rad(45.0)
    );
}

/// `float(0.01 * density)` is computed in double upstream (Fill.cpp:1240).
/// On `M1-P18` (crosshatch, 30%) the `f32` product 0.29999998 took
/// `FillCrossHatch`'s `density < 0.3` branch, shortened the transition cycle,
/// and put every transition band on the wrong layers: +10.4% extruding moves.
#[test]
fn fill_density_is_narrowed_from_a_double_product() {
    use super::fill::fill_density_from_percent;
    assert_eq!(fill_density_from_percent(30.0), 0.3f32);
    assert!(
        fill_density_from_percent(30.0) >= 0.3f32,
        "30% must not take the density < 0.3 branch"
    );
    for (percent, want) in [
        (15.0f32, 0.15f32),
        (20.0, 0.2),
        (40.0, 0.4),
        (99.0, 0.99),
        (100.0, 1.0),
    ] {
        assert_eq!(fill_density_from_percent(percent), want, "{percent}%");
    }
}

/// The boundary-arch tie in `Fill::connect_infill`, pinned by value.
///
/// On a square with 45° lines at a uniform spacing **every** boundary arch is
/// exactly the same length — the line spacing over sin 45° — so the sort that
/// orders them (`FillBase.cpp:1698`, `std::sort`, not stable) ties for all of
/// them, and the order it leaves them in decides which arches the greedy pass
/// consumes: the pairing parity of the line ends, and so how many chains come
/// out. The crosshatch diagonal makes it sharpest, because its ends are the
/// boundary's own corners and a corner end has two equal-length candidate
/// arches, one along each wall.
///
/// That decision is observable in the G-code and it is not a free choice: it is
/// the difference between the corpus's `M1-P*` captures and its `M1-F*` ones,
/// 0.07 % of M1's extrusion over 35 paths. See `tests/acceptance/README.md`,
/// "The F-series ground truth". Flipping only the tie order — a stable sort
/// over the reversed arch list, no geometry change — moves this port's whole
/// M1-F1 slice from 431 paths / 36762.1 mm onto the F captures' 396 / 36787.8,
/// so nothing about this is cosmetic.
///
/// The square is M1's own infill boundary on a sparse layer: the 20 mm cube
/// inside two walls, 118.993..137.007 in the ground truth. Both cases below
/// were chosen because the tie order *does* reach them — reversing it changes
/// the first case's chain count and length, and the second's chain order. Plain
/// rectilinear at this spacing does not distinguish the two orders at any
/// density tried (0.15, 0.25, 0.4), so it would be a test that cannot fail.
///
/// What this test does **not** catch, stated plainly: replacing
/// `msvc_sort::msvc_sort_by` at that site with Rust's own stable `sort_by`
/// leaves both cases here passing, leaves all 1367 lib tests passing, and
/// leaves a whole M1-F1 slice byte-identical (0 differing lines, verified
/// 2026-10-12 by building release both ways). So the MSVC introsort port is
/// unfalsified at this call site: the two orders agree wherever this port is
/// currently measured. It is the *reversed* order that bites, which is what
/// the assertions above pin. If the MSVC port is to stay here it needs a case
/// that separates it from a stable sort, or the justification should be
/// written down as "cheap insurance" rather than as something measured.
#[test]
fn the_crosshatch_boundary_arch_ties_fall_the_way_the_windows_build_breaks_them() {
    fn crosshatch(z: f64, density: f32) -> Polylines {
        let mut filler = new_from_type(InfillPattern::CrossHatch).unwrap();
        filler.base_mut().angle = (PI / 4.0) as f32;
        filler.base_mut().spacing = 0.45;
        filler.base_mut().z = z;
        let params = FillParams {
            density,
            dont_adjust: true,
            // `infill_anchor = 400%` of the 0.45 line width, `infill_anchor_max = 20`.
            anchor_length: 1.8,
            anchor_length_max: 20.0,
            ..FillParams::default()
        };
        let square = ExPolygon {
            contour: square_mm(18.014),
            holes: vec![],
        };
        filler.fill_surface(&surface_of(square), &params)
    }

    // The arch the greedy pass takes here decides whether the fill comes out as
    // two chains or three, and costs 1.27 mm of extrusion either way.
    let paths = crosshatch(2.4, 0.4);
    let shape: Vec<usize> = paths.iter().map(|p| p.points.len()).collect();
    assert_eq!(shape, vec![32, 15], "chain shape");
    let total = unscale_(total_length(&paths));
    assert!(
        (total - 291.30067).abs() < 1e-4,
        "total extrusion {total}, pinned at 291.30067 mm"
    );

    // Same length under either tie order, but the two chains come out in the
    // opposite order and the anchor lands on the other one: a reversed tie gives
    // [25, 7].
    let paths = crosshatch(0.8, 0.25);
    let shape: Vec<usize> = paths.iter().map(|p| p.points.len()).collect();
    assert_eq!(shape, vec![6, 25], "chain shape");
    let total = unscale_(total_length(&paths));
    assert!(
        (total - 197.05575).abs() < 1e-4,
        "total extrusion {total}, pinned at 197.05575 mm"
    );
}
