//! Tests for [`crate::perimeter_generator`].
//!
//! # What was ported from upstream, and what was not
//!
//! `third_party/OrcaSlicer/tests/fff_print` has **no** dedicated perimeter test
//! file at v2.3.2 (PrusaSlicer's `test_perimeters.cpp` was dropped). The one
//! perimeter assertion left there is in `tests/fff_print/test_print.cpp`:
//!
//! ```text
//! WHEN("make_perimeters() is called") {
//!   THEN("Every layer in region 0 has 1 island of perimeters")
//!   THEN("Every layer in region 0 has 3 paths in its perimeters list.")
//! }
//! ```
//!
//! That is an end-to-end `Print` test — it slices a 20 mm cube through
//! `Slic3r::Test::init_print` and inspects `layer->regions().front()->perimeters`.
//! `Print` / `PrintObject` are being ported concurrently and `Layer::make_perimeters`
//! does not yet run the generator, so the test is **not portable yet**; its
//! substance (a cube, one island per layer, `wall_loops` closed loops) is
//! reproduced here directly against [`PerimeterGenerator`] in
//! [`square_classic_two_perimeters`]. Re-port it verbatim once the print pipeline
//! can drive a layer.
//!
//! Nothing else in `tests/fff_print` touches the perimeter generator.

use super::fuzzy_skin::{should_fuzzify, FuzzySkinConfig};
use super::*;
use crate::config::ConfigOption;
use crate::expolygon::ExPolygon;
use crate::polygon::Polygon;
use crate::print_config::{FuzzySkinMode, FuzzySkinType, NoiseType};

const WIDTH_MM: f64 = 0.45;
const HEIGHT_MM: f64 = 0.2;
const NOZZLE_MM: f64 = 0.4;

// ---------------------------------------------------------------------------
// Fixtures
// ---------------------------------------------------------------------------

fn flow() -> Flow {
    Flow::new(WIDTH_MM as f32, HEIGHT_MM as f32, NOZZLE_MM as f32).unwrap()
}

/// A region config with everything that would perturb a plain two-wall island
/// switched off, so that a test measures the onion-shell offsets and nothing else.
fn region_config(wall_loops: i32) -> PrintRegionConfig {
    let mut c = PrintRegionConfig::default();
    c.set_option("wall_loops", ConfigOption::Int(wall_loops));
    c.set_option("detect_overhang_wall", ConfigOption::Bool(false));
    c.set_option("overhang_reverse", ConfigOption::Bool(false));
    c.set_option("only_one_wall_top", ConfigOption::Bool(false));
    c.set_option("only_one_wall_first_layer", ConfigOption::Bool(false));
    c.set_option("alternate_extra_wall", ConfigOption::Bool(false));
    c.set_option("precise_outer_wall", ConfigOption::Bool(false));
    c.set_option("extra_perimeters_on_overhangs", ConfigOption::Bool(false));
    c.set_option(
        "fuzzy_skin",
        ConfigOption::Enum {
            value: FuzzySkinType::None as i32,
            keys: None,
        },
    );
    c.set_option(
        "wall_sequence",
        ConfigOption::Enum {
            value: WallSequence::InnerOuter as i32,
            keys: None,
        },
    );
    c.set_option(
        "wall_direction",
        ConfigOption::Enum {
            value: WallDirection::Auto as i32,
            keys: None,
        },
    );
    c.set_option(
        "counterbore_hole_bridging",
        ConfigOption::Enum {
            value: CounterboreHoleBridgingOption::None as i32,
            keys: None,
        },
    );
    // Gap fill is driven by `gap_infill_speed > 0`; keep it on so that the gap
    // *regions* are collected (see `gap_fill_wedge`).
    c.set_option("gap_infill_speed", ConfigOption::Float(30.0));
    c
}

fn object_config(arachne: bool) -> PrintObjectConfig {
    let mut c = PrintObjectConfig::default();
    c.set_option("raft_layers", ConfigOption::Int(0));
    c.set_option("interface_shells", ConfigOption::Bool(false));
    c.set_option(
        "wall_generator",
        ConfigOption::Enum {
            value: if arachne {
                PerimeterGeneratorType::Arachne as i32
            } else {
                PerimeterGeneratorType::Classic as i32
            },
            keys: None,
        },
    );
    c
}

fn print_config() -> PrintConfig {
    let mut c = PrintConfig::default();
    c.set_option(
        "nozzle_diameter",
        ConfigOption::Floats {
            values: vec![NOZZLE_MM],
            nullable: false,
        },
    );
    c.set_option("enable_arc_fitting", ConfigOption::Bool(false));
    c
}

fn square(side_mm: f64) -> Polygon {
    Polygon::from_points(vec![
        Point::new_scale(0., 0.),
        Point::new_scale(side_mm, 0.),
        Point::new_scale(side_mm, side_mm),
        Point::new_scale(0., side_mm),
    ])
}

/// A CW hole, as `ExPolygon` requires.
fn square_hole(x0: f64, y0: f64, side_mm: f64) -> Polygon {
    Polygon::from_points(vec![
        Point::new_scale(x0, y0),
        Point::new_scale(x0, y0 + side_mm),
        Point::new_scale(x0 + side_mm, y0 + side_mm),
        Point::new_scale(x0 + side_mm, y0),
    ])
}

fn expolygon_of(contour: Polygon) -> ExPolygon {
    ExPolygon {
        contour,
        holes: Vec::new(),
    }
}

fn surfaces_of(expolys: Vec<ExPolygon>) -> SurfaceCollection {
    let mut sc = SurfaceCollection::default();
    for ex in expolys {
        sc.surfaces
            .push(Surface::with_expolygon(SurfaceType::Internal, ex));
    }
    sc
}

struct Fixture {
    slices: SurfaceCollection,
    region: PrintRegionConfig,
    object: PrintObjectConfig,
    print: PrintConfig,
}

impl Fixture {
    fn new(expolys: Vec<ExPolygon>, wall_loops: i32, arachne: bool) -> Self {
        Fixture {
            slices: surfaces_of(expolys),
            region: region_config(wall_loops),
            object: object_config(arachne),
            print: print_config(),
        }
    }

    fn run(&self) -> PerimeterGeneratorOutput {
        let f = flow();
        make_perimeters(MakePerimetersInput {
            slices: &self.slices,
            compatible_regions: vec![CompatibleRegion {
                config: &self.region,
                slices: &self.slices.surfaces,
            }],
            upper_slices: None,
            upper_slices_same_region: None,
            lower_slices: None,
            layer_id: 0,
            layer_height: HEIGHT_MM,
            slice_z: HEIGHT_MM,
            perimeter_flow: f,
            ext_perimeter_flow: f,
            overhang_flow: f,
            solid_infill_flow: f,
            config: &self.region,
            object_config: &self.object,
            print_config: &self.print,
            spiral_mode: false,
        })
    }
}

// ---------------------------------------------------------------------------
// Helpers over the emitted entity tree
// ---------------------------------------------------------------------------

/// One island is one `ExtrusionEntityCollection` appended to `loops`.
fn islands(out: &PerimeterGeneratorOutput) -> Vec<&ExtrusionEntityCollection> {
    out.loops
        .entities
        .iter()
        .filter_map(|e| match e {
            ExtrusionEntity::Collection(c) => Some(c),
            _ => None,
        })
        .collect()
}

fn collect_loops<'a>(entities: &'a [ExtrusionEntity], out: &mut Vec<&'a ExtrusionLoop>) {
    for e in entities {
        match e {
            ExtrusionEntity::Loop(l) => out.push(l),
            ExtrusionEntity::Collection(c) => collect_loops(&c.entities, out),
            _ => {}
        }
    }
}

/// Every `ExtrusionPath` reachable from `entities`, *excluding* the paths that
/// make up closed loops. That is exactly the set the medial axis feeds: thin
/// walls and gap fill are emitted by `variable_width` as `Path` / `MultiPath`
/// entities, never as `Loop`s.
fn collect_open_paths<'a>(entities: &'a [ExtrusionEntity], out: &mut Vec<&'a ExtrusionPath>) {
    for e in entities {
        match e {
            ExtrusionEntity::Path(p) => out.push(p),
            ExtrusionEntity::MultiPath(mp) => out.extend(mp.paths.iter()),
            ExtrusionEntity::Collection(c) => collect_open_paths(&c.entities, out),
            ExtrusionEntity::Loop(_) => {}
        }
    }
}

fn open_paths_of(out: &PerimeterGeneratorOutput) -> Vec<&ExtrusionPath> {
    let mut v = Vec::new();
    collect_open_paths(&out.loops.entities, &mut v);
    v
}

fn loops_of(coll: &ExtrusionEntityCollection) -> Vec<&ExtrusionLoop> {
    let mut v = Vec::new();
    collect_loops(&coll.entities, &mut v);
    v
}

/// `unscale(loop.length())` in millimetres.
fn length_mm(l: &ExtrusionLoop) -> f64 {
    crate::libslic3r::unscale_(l.length())
}

fn spacing_mm() -> f64 {
    flow().spacing() as f64
}

/// Does any pair of distinct, non-adjacent segments of this closed loop cross?
fn self_intersects(l: &ExtrusionLoop) -> bool {
    let poly = l.polygon();
    let lines = crate::polygon::to_lines(&poly);
    for i in 0..lines.len() {
        for j in (i + 1)..lines.len() {
            // Skip neighbours (which share an endpoint) and the wrap-around pair.
            if j == i + 1 || (i == 0 && j == lines.len() - 1) {
                continue;
            }
            if crate::geometry::segment_segment_intersection(
                lines[i].a.to_vec2d(),
                (lines[i].b - lines[i].a).to_vec2d(),
                lines[j].a.to_vec2d(),
                (lines[j].b - lines[j].a).to_vec2d(),
            )
            .is_some()
            {
                return true;
            }
        }
    }
    false
}

// ---------------------------------------------------------------------------
// Classic generator
// ---------------------------------------------------------------------------

/// A 20 mm square with two perimeters at 0.45 mm width, classic mode.
///
/// The onion shell is `offset(-width/2)` for the external loop and then
/// `offset2_ex(-(ext_perimeter_spacing2 + min_spacing/2 - 1), +(min_spacing/2 - 1))`
/// for the second, whose net displacement is `ext_perimeter_spacing2` — and with a
/// single flow that is just the flow spacing. So the two loops must measure
/// `4 * (20 - width)` and `4 * (20 - width - 2 * spacing)`.
#[test]
fn square_classic_two_perimeters() {
    let fx = Fixture::new(vec![expolygon_of(square(20.))], 2, false);
    let out = fx.run();

    let isl = islands(&out);
    assert_eq!(isl.len(), 1, "one island for one slice");

    let ls = loops_of(isl[0]);
    assert_eq!(ls.len(), 2, "two closed loops");
    for l in &ls {
        assert!(
            l.paths[0].first_point() == l.paths.last().unwrap().last_point(),
            "every emitted perimeter is a closed loop"
        );
        assert!(!self_intersects(l), "a perimeter must not self-intersect");
    }

    let mut lengths: Vec<f64> = ls.iter().map(|l| length_mm(l)).collect();
    lengths.sort_by(|a, b| a.total_cmp(b));

    let expect_outer = 4. * (20. - WIDTH_MM);
    let expect_inner = 4. * (20. - WIDTH_MM - 2. * spacing_mm());
    assert!(
        (lengths[1] - expect_outer).abs() < 0.05,
        "outer loop {} mm, expected {} mm",
        lengths[1],
        expect_outer
    );
    assert!(
        (lengths[0] - expect_inner).abs() < 0.05,
        "inner loop {} mm, expected {} mm",
        lengths[0],
        expect_inner
    );

    // The two loops nest: the inner one is strictly inside the outer one.
    let (outer, inner) = if length_mm(ls[0]) > length_mm(ls[1]) {
        (ls[0], ls[1])
    } else {
        (ls[1], ls[0])
    };
    let outer_poly = outer.polygon();
    for p in &inner.polygon().points {
        assert!(
            outer_poly.contains(*p),
            "the inner loop must nest inside the outer"
        );
    }
}

/// `traverse_loops` runs `eloop->make_counter_clockwise()` on *every* loop, so the
/// emitted loops all come out CCW and their winding cannot distinguish a hole
/// from a contour. What distinguishes them is [`ExtrusionLoopRole`]: a hole loop
/// carries `elrHole`, a contour `elrDefault` (or `elrInternal` when it has no
/// contour children). This test pins both halves of that.
#[test]
fn square_with_hole_gets_its_own_loops() {
    let ex = ExPolygon {
        contour: square(20.),
        holes: vec![square_hole(5., 5., 10.)],
    };
    // The input orientation convention that the generator relies on.
    assert!(ex.contour.is_counter_clockwise());
    assert!(!ex.holes[0].is_counter_clockwise());

    let fx = Fixture::new(vec![ex], 2, false);
    let out = fx.run();
    let isl = islands(&out);
    assert_eq!(isl.len(), 1);

    let ls = loops_of(isl[0]);
    assert_eq!(ls.len(), 4, "two contour loops and two hole loops");

    let holes: Vec<&&ExtrusionLoop> = ls
        .iter()
        .filter(|l| l.loop_role() == ExtrusionLoopRole::Hole)
        .collect();
    let contours: Vec<&&ExtrusionLoop> = ls
        .iter()
        .filter(|l| l.loop_role() != ExtrusionLoopRole::Hole)
        .collect();
    assert_eq!(holes.len(), 2, "the hole gets its own loops");
    assert_eq!(contours.len(), 2);

    // Upstream quirk: every emitted loop is forced counter-clockwise.
    for l in &ls {
        assert!(
            l.polygon().is_counter_clockwise(),
            "traverse_loops forces make_counter_clockwise() on every loop"
        );
    }

    // The hole loops surround the hole, the contour loops surround the island.
    let centre = Point::new_scale(10., 10.);
    for h in &holes {
        assert!(
            h.polygon().contains(centre),
            "a hole loop encircles the hole centre"
        );
        // ... and is small: it tracks the 10 mm hole, not the 20 mm island.
        assert!(length_mm(h) < 4. * 12., "hole loop {} mm too long", length_mm(h));
    }
    for c in &contours {
        assert!(
            length_mm(c) > 4. * 17.,
            "contour loop {} mm too short",
            length_mm(c)
        );
    }
}

/// The source of the winding convention: the classic generator builds
/// `PerimeterGeneratorLoop`s straight out of `ExPolygon::contour` (CCW) and
/// `ExPolygon::holes` (CW), tagging them `is_contour = true` / `false`, and only
/// `traverse_loops` normalizes the winding afterwards.
#[test]
fn nesting_puts_holes_under_the_containing_contour() {
    let contour = square(20.);
    let hole = square_hole(5., 5., 10.);
    let mut contours = vec![vec![PerimeterGeneratorLoop::new(contour, 0, true, false)]];
    let mut holes = vec![vec![PerimeterGeneratorLoop::new(hole, 0, false, false)]];

    nest_holes(&mut holes, &mut contours, 0);
    nest_contours(&mut contours, 0);

    assert!(holes[0].is_empty(), "the hole was re-parented");
    assert_eq!(contours[0].len(), 1);
    assert_eq!(contours[0][0].children.len(), 1);
    assert!(!contours[0][0].children[0].is_contour);
    // A contour whose only child is a hole is still an "internal contour".
    assert!(contours[0][0].is_internal_contour());
    assert!(!contours[0][0].children[0].is_internal_contour());
}

/// A dumbbell: two 8 mm lobes joined by a neck 0.2 mm wide, i.e. narrower than
/// one 0.45 mm extrusion.
///
/// With `detect_thin_wall` on, `ExPolygon::medial_axis` runs over what is left
/// after the first inset and emits a single thin wall down the neck centreline.
///
/// Two things are pinned here:
///
/// * the neck is no longer silently empty -- a thin-wall extrusion runs through
///   it, so its filament is accounted for. Before the medial axis landed this
///   assertion failed: `medial_axis_thick` returned nothing and any feature
///   narrower than one extrusion width was absent from the output entirely.
/// * the generator still never lays a closed perimeter *loop* down a sub-width
///   neck, which would double up the extrusion there.
#[test]
fn thin_neck_emits_a_single_thin_wall_and_no_overlapping_loops() {
    let neck_half = 0.1;
    let ex = expolygon_of(Polygon::from_points(vec![
        Point::new_scale(0., 0.),
        Point::new_scale(8., 0.),
        Point::new_scale(8., 4. - neck_half),
        Point::new_scale(12., 4. - neck_half),
        Point::new_scale(12., 0.),
        Point::new_scale(20., 0.),
        Point::new_scale(20., 8.),
        Point::new_scale(12., 8.),
        Point::new_scale(12., 4. + neck_half),
        Point::new_scale(8., 4. + neck_half),
        Point::new_scale(8., 8.),
        Point::new_scale(0., 8.),
    ]));

    let mut fx = Fixture::new(vec![ex], 2, false);
    fx.region.set_option("detect_thin_wall", ConfigOption::Bool(true));
    let out = fx.run();

    // The neck interior: |y - 4| < neck_half, 8.2 <= x <= 11.8.
    let in_neck = |p: &Point| {
        let x = crate::libslic3r::unscale(p.x);
        let y = crate::libslic3r::unscale(p.y);
        x > 8.2 && x < 11.8 && (y - 4.).abs() < neck_half
    };

    // No closed perimeter loop may enter the neck.
    let mut loop_points_in_neck = 0usize;
    for coll in islands(&out) {
        for l in loops_of(coll) {
            for path in &l.paths {
                loop_points_in_neck += path.polyline.points.iter().filter(|p| in_neck(p)).count();
            }
        }
    }
    assert_eq!(
        loop_points_in_neck, 0,
        "a sub-width neck must never carry two overlapping perimeter walls"
    );

    // But the medial axis must put a thin wall through it. Count the open-path
    // segments that cross the middle of the neck rather than the vertices, since
    // the skeleton of a straight neck has no vertex in its interior.
    let open = open_paths_of(&out);
    let crosses_neck = |path: &ExtrusionPath| {
        path.polyline.points.windows(2).any(|w| {
            let (x0, y0) = (unscale(w[0].x), unscale(w[0].y));
            let (x1, y1) = (unscale(w[1].x), unscale(w[1].y));
            // Does the segment cross the vertical mid-line of the neck at x = 10,
            // at a height inside the neck?
            let spans = (x0 - 10.).signum() != (x1 - 10.).signum();
            if !spans || (x1 - x0).abs() < 1e-9 {
                return false;
            }
            let t = (10. - x0) / (x1 - x0);
            let y = y0 + t * (y1 - y0);
            (y - 4.).abs() < neck_half
        })
    };
    let thin_walls: Vec<_> = open.iter().filter(|p| crosses_neck(p)).collect();
    assert!(
        !thin_walls.is_empty(),
        "the medial axis must run a thin wall down the 0.2 mm neck; \
         {} open paths were emitted, none crossing it",
        open.len()
    );
    assert_eq!(
        thin_walls.len(),
        1,
        "exactly one thin wall belongs in the neck, got {}",
        thin_walls.len()
    );
    // The thin wall is an external perimeter sized from the medial-axis width.
    assert_eq!(thin_walls[0].role(), ExtrusionRole::ExternalPerimeter);
    assert!(
        thin_walls[0].width > 0.,
        "a thin wall must carry a real extrusion width"
    );

    // The two lobes still get their walls, so this is not vacuously true.
    let total: usize = islands(&out).iter().map(|c| loops_of(c).len()).sum();
    assert!(total >= 2, "the lobes still get perimeters, got {total}");
}

/// A wedge leaves a sub-width gap between the two perimeters where the walls
/// converge.
///
/// `collapse_gaps` is the "collapse" half of upstream's gap-fill block, and it is
/// what decides *where* gap fill goes; the other half feeds those regions to
/// `ExPolygon::medial_axis`. So the test asserts:
///
/// * the gap regions are found, and lie inside the island;
/// * `process_classic` emits real gap-fill paths, and they run inside the wedge,
///   near its tapering tip where the gap actually is.
///
/// This used to assert `gap_fill` was **empty**, because `ExPolygon::medial_axis`
/// was a stub: the gap regions were found and then thrown away, so the wedge's
/// tip contributed no extrusion and its filament went unreported.
#[test]
fn gap_fill_wedge() {
    // A long thin wedge: 30 mm long, tapering to a point at the origin.
    let ex = expolygon_of(Polygon::from_points(vec![
        Point::new_scale(0., 0.),
        Point::new_scale(30., -1.6),
        Point::new_scale(30., 1.6),
    ]));
    let fx = Fixture::new(vec![ex.clone()], 2, false);
    let out = fx.run();

    // Reproduce the generator's own gap collection for the second inset so that
    // the region test does not depend on the stub.
    let f = flow();
    let perimeter_spacing = f.scaled_spacing();
    let perimeter_width = f.scaled_width();
    let ext_perimeter_width = f.scaled_width();
    let min_spacing = (perimeter_spacing as f64 * (1. - INSET_OVERLAP_TOLERANCE)) as CoordT;
    let last = offset_ex(std::slice::from_ref(&ex), -(ext_perimeter_width as f32 / 2.));
    let distance = scale_(0.5 * (f.spacing() + f.spacing()) as f64) as CoordT;
    let offsets = offset2_ex(
        &last,
        -((distance as f64 + min_spacing as f64 / 2. - 1.) as f32),
        (min_spacing as f64 / 2. - 1.) as f32,
    );
    let gaps = diff_ex(
        &offset(&last, -(0.5 * distance as f64) as f32),
        &offset(&offsets, (0.5 * distance as f64 + 10.) as f32),
    );
    assert!(!gaps.is_empty(), "the wedge leaves a gap between the walls");

    let gaps_ex = collapse_gaps(&gaps, perimeter_width, perimeter_spacing);
    assert!(
        !gaps_ex.is_empty(),
        "collapse_gaps keeps the sub-width part of the gap"
    );
    // The gap stays inside the region.
    let outside = diff_ex(&gaps_ex, std::slice::from_ref(&ex));
    let outside_area_mm2 = crate::expolygon::area_expolygons(&outside)
        * crate::libslic3r::scaling_factor()
        * crate::libslic3r::scaling_factor();
    assert!(
        outside_area_mm2.abs() < 1e-3,
        "gap-fill regions must stay inside the region, {outside_area_mm2} mm^2 leaked"
    );

    // The payoff: real gap-fill paths, not just gap regions.
    assert!(
        !out.gap_fill.entities.is_empty(),
        "the medial axis must turn the collapsed gap regions into gap-fill paths"
    );

    let mut gap_paths = Vec::new();
    collect_open_paths(&out.gap_fill.entities, &mut gap_paths);
    assert!(!gap_paths.is_empty(), "gap fill must be made of extrusion paths");

    // Every gap-fill point lies inside the wedge, and every path carries a real
    // width taken from the medial axis.
    for p in &gap_paths {
        assert_eq!(p.role(), ExtrusionRole::GapFill);
        assert!(p.width > 0., "gap fill must carry an extrusion width");
        for pt in &p.polyline.points {
            assert!(ex.contains(*pt, true), "gap-fill point {pt:?} escaped the wedge");
        }
    }

    // The gap is where the wedge narrows below two extrusion widths, i.e. near
    // the tip; nothing should be laid out at the wide end.
    let min_x = gap_paths
        .iter()
        .flat_map(|p| p.polyline.points.iter())
        .map(|p| unscale(p.x))
        .fold(f64::INFINITY, f64::min);
    assert!(
        min_x < 10.,
        "gap fill must reach the tapering tip of the wedge, closest point was x = {min_x}"
    );
}

// ---------------------------------------------------------------------------
// Arachne generator
// ---------------------------------------------------------------------------

/// The same 20 mm square, two walls, through `process_arachne`.
///
/// Arachne insets by `ext_perimeter_width/2 - ext_perimeter_spacing/2` first and
/// then lets `WallToolPaths` place beads of `bead_width_0 = ext_perimeter_spacing`
/// and `bead_width_x = perimeter_spacing`, so the loop lengths land in the same
/// place as the classic ones up to the variable-width solver's own slack.
#[test]
fn square_arachne_two_perimeters() {
    let fx = Fixture::new(vec![expolygon_of(square(20.))], 2, true);
    let out = fx.run();

    let isl = islands(&out);
    assert_eq!(isl.len(), 1, "one island for one slice");

    let ls = loops_of(isl[0]);
    assert_eq!(ls.len(), 2, "two closed loops");

    let mut lengths: Vec<f64> = ls.iter().map(|l| length_mm(l)).collect();
    lengths.sort_by(|a, b| a.total_cmp(b));

    let expect_outer = 4. * (20. - WIDTH_MM);
    let expect_inner = 4. * (20. - WIDTH_MM - 2. * spacing_mm());
    assert!(
        (lengths[1] - expect_outer).abs() < 0.5,
        "outer loop {} mm, expected about {} mm",
        lengths[1],
        expect_outer
    );
    assert!(
        (lengths[0] - expect_inner).abs() < 0.5,
        "inner loop {} mm, expected about {} mm",
        lengths[0],
        expect_inner
    );

    for l in &ls {
        assert!(!self_intersects(l), "an Arachne wall must not self-intersect");
        for path in &l.paths {
            assert!(path.width > 0., "every emitted path has a positive width");
            assert!(
                path.mm3_per_mm > 0.,
                "every emitted path has a non-zero mm3_per_mm"
            );
        }
    }
}

// ---------------------------------------------------------------------------
// Small units over the preserved quirks
// ---------------------------------------------------------------------------

/// `PerimeterGeneratorLoop::is_internal_contour` looks only one level down: a
/// contour whose *grandchild* is a contour is still "internal".
#[test]
fn is_internal_contour_only_looks_at_direct_children() {
    let grandchild = PerimeterGeneratorLoop::new(square(4.), 2, true, false);
    let mut child = PerimeterGeneratorLoop::new(square_hole(2., 2., 8.), 1, false, false);
    child.children.push(grandchild);
    let mut root = PerimeterGeneratorLoop::new(square(20.), 0, true, false);
    root.children.push(child);

    assert!(root.is_internal_contour());
    assert!(
        !root.children[0].is_internal_contour(),
        "a hole is never internal"
    );
    assert!(root.children[0].children[0].is_internal_contour());
}

/// `should_fuzzify`: holes are only fuzzified on insets a contour would be
/// fuzzified on, and never on the first layer unless `fuzzy_skin_first_layer`.
#[test]
fn should_fuzzify_quirks() {
    let mk = |ty: FuzzySkinType, first_layer: bool| FuzzySkinConfig {
        ty,
        thickness: 300_000,
        point_distance: 800_000,
        fuzzy_first_layer: first_layer,
        noise_type: NoiseType::Classic,
        noise_scale: 1.0,
        noise_octaves: 4,
        noise_persistence: 0.5,
        mode: FuzzySkinMode::Displacement,
    };

    assert!(!should_fuzzify(&mk(FuzzySkinType::None, true), 5, 0, true));
    // Layer 0 is skipped unless explicitly enabled.
    assert!(!should_fuzzify(&mk(FuzzySkinType::External, false), 0, 0, true));
    assert!(should_fuzzify(&mk(FuzzySkinType::External, true), 0, 0, true));
    // `External` fuzzifies only the outer contour, never a hole.
    assert!(should_fuzzify(&mk(FuzzySkinType::External, true), 5, 0, true));
    assert!(!should_fuzzify(&mk(FuzzySkinType::External, true), 5, 0, false));
    assert!(!should_fuzzify(&mk(FuzzySkinType::External, true), 5, 1, true));
    // `All` adds holes but still only on inset 0.
    assert!(should_fuzzify(&mk(FuzzySkinType::All, true), 5, 0, false));
    assert!(!should_fuzzify(&mk(FuzzySkinType::All, true), 5, 1, false));
    // `AllWalls` fuzzifies every inset, contour and hole alike.
    assert!(should_fuzzify(&mk(FuzzySkinType::AllWalls, true), 5, 3, true));
    assert!(should_fuzzify(&mk(FuzzySkinType::AllWalls, true), 5, 3, false));
}

/// `generate_lower_polygons_series` builds exactly two offsets even though
/// `overhang_sampling_number` is 6, and the first is *not* an even sample.
#[test]
fn lower_polygons_series_has_two_uneven_samples() {
    let slices = surfaces_of(vec![expolygon_of(square(20.))]);
    let region = region_config(2);
    let object = object_config(false);
    let print = print_config();
    let lower: ExPolygons = vec![expolygon_of(square(20.))];

    let mut g = PerimeterGenerator::new(
        &slices,
        vec![CompatibleRegion {
            config: &region,
            slices: &slices.surfaces,
        }],
        HEIGHT_MM,
        HEIGHT_MM,
        flow(),
        &region,
        &object,
        &print,
        false,
    );
    g.lower_slices = Some(&lower);

    let series = g.generate_lower_polygons_series(WIDTH_MM as f32);
    assert_eq!(series.len(), 2, "reserve(2) and exactly two pushes");

    // start = -width/2, end = +nozzle/2, first sample = start + (end-start)/(6-1)/2.
    let start = -0.5 * WIDTH_MM;
    let end = 0.5 * NOZZLE_MM;
    let first = start + 0.5 * (end - start) / 5.;
    assert!(first < 0., "the first sample is still inside the lower slice");

    // The first offset shrinks the 20 mm square, the second grows it.
    let bb0 = crate::polygon::get_extents_polygons(&series[0]);
    let bb1 = crate::polygon::get_extents_polygons(&series[1]);
    let side0 = crate::libslic3r::unscale(bb0.size().x);
    let side1 = crate::libslic3r::unscale(bb1.size().x);
    assert!(
        (side0 - (20. + 2. * first)).abs() < 0.02,
        "first sample side {side0}"
    );
    assert!(
        (side1 - (20. + 2. * end)).abs() < 0.02,
        "second sample side {side1}"
    );
}

/// `process_no_bridge` must be a *no-op* for the default
/// `counterbore_hole_bridging = None`, which is the only case the rest of the
/// generator relies on. Its body is ported (see
/// [`process_no_bridge_runs_on_the_bridge_pillars`]); this pins the guard.
#[test]
fn process_no_bridge_is_a_noop_by_default() {
    let fx = Fixture::new(vec![expolygon_of(square(20.))], 2, false);
    let out = fx.run();
    // Reaching here at all means `process_no_bridge` returned without touching
    // the surfaces; the island is intact.
    assert_eq!(islands(&out).len(), 1);
    assert_eq!(loops_of(islands(&out)[0]).len(), 2);
}

// ---------------------------------------------------------------------------
// Open- vs closed-subject clipping (the `_clipper_pl_open` / `_clipper_pl_closed`
// overload distinction)
// ---------------------------------------------------------------------------

/// **Do not "simplify" this test away.** It pins the one behavioural difference
/// between the two `ClipperUtils` polyline-clipping families, which is invisible
/// to the type system in this port and was for a long time the single largest
/// accuracy defect in it.
///
/// Upstream `ClipperUtils.cpp` overloads `intersection_pl` / `diff_pl` on the
/// subject type:
///
/// * `intersection_pl(const Polylines&, const Polygons&)` -> `_clipper_pl_open`:
///   the subject is an **open** path, clipped as given.
/// * `intersection_pl(const Polygons&, const Polygons&)` -> `_clipper_pl_closed`:
///   the subject is a **closed** contour, so the first point is duplicated at the
///   end before clipping (and the fragments are recombined afterwards).
///
/// The Rust port cannot overload, so the two families have different names:
/// [`crate::clipper_utils::intersection_pl`] / [`crate::clipper_utils::diff_pl`]
/// are the open-subject ones and
/// [`crate::clipper_utils::intersection_ppl`] / [`crate::clipper_utils::diff_pl_closed`]
/// the closed-subject ones. Both are generic over `AsPaths`, which `Polygon`
/// implements, so handing a *polygon* to the open-subject function compiles
/// silently and quietly drops the contour's closing edge — a 25 % length loss on
/// a square, and a ~26 % perimeter-length shortfall over the whole fixture set.
#[test]
fn closed_subject_clipping_keeps_the_closing_edge_open_subject_drops_it() {
    use crate::clipper_utils::{intersection_pl, intersection_ppl};

    // A 10 mm square lying entirely inside its clip region: clipping is a no-op
    // apart from the open/closed treatment of the subject itself.
    let subject = [square(10.)];
    let clip = [Polygon::from_points(vec![
        Point::new_scale(-5., -5.),
        Point::new_scale(15., -5.),
        Point::new_scale(15., 15.),
        Point::new_scale(-5., 15.),
    ])];

    let closed = intersection_ppl(&subject[..], &clip[..]);
    assert_eq!(closed.len(), 1);
    let closed = &closed[0];
    assert_eq!(
        closed.points.len(),
        5,
        "the closed-subject overload duplicates the first point"
    );
    assert_eq!(
        closed.points[0],
        *closed.points.last().unwrap(),
        "the closed-subject overload returns a closed contour"
    );
    let closed_len = crate::libslic3r::unscale_(crate::multipoint::length(&closed.points));
    assert!(
        (closed_len - 40.).abs() < 1e-6,
        "closed subject: {closed_len} mm, expected the full 4 x 10 mm"
    );

    let open = intersection_pl(&subject[..], &clip[..]);
    assert_eq!(open.len(), 1);
    let open = &open[0];
    assert_eq!(open.points.len(), 4, "the open-subject overload adds nothing");
    assert_ne!(
        open.points[0],
        *open.points.last().unwrap(),
        "the open-subject overload leaves the contour unclosed"
    );
    let open_len = crate::libslic3r::unscale_(crate::multipoint::length(&open.points));
    assert!(
        (open_len - 30.).abs() < 1e-6,
        "open subject: {open_len} mm, expected 3 x 10 mm - the closing edge is gone"
    );

    // The whole point: one is 25 % shorter than the other on a square.
    assert!(closed_len > open_len);
    assert!((open_len / closed_len - 0.75).abs() < 1e-9);
}

// ---------------------------------------------------------------------------
// End to end: a BBL profile trio enables `detect_overhang_wall`, which is the
// branch that reaches the subject-clipping call above.
// ---------------------------------------------------------------------------

fn accuracy_fixture_dir() -> std::path::PathBuf {
    std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures/accuracy_validation")
}

/// Load a profile and every profile it `inherits` from, parent first, so a child
/// key overrides its parent's. The `inherits` value names a sibling `.json`.
fn load_profile_chain(into: &mut crate::print_config::DynamicPrintConfig, dir: &std::path::Path, stem: &str) {
    use crate::print_config::ConfigBase;
    let path = dir.join(format!("{stem}.json"));
    let mut cfg = crate::print_config::DynamicPrintConfig::new();
    let res = cfg
        .load_from_json_file(
            &path,
            crate::config::ForwardCompatibilitySubstitutionRule::EnableSilent,
        )
        .unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    if let Some(parent) = res.key_values.get("inherits") {
        if !parent.is_empty() {
            load_profile_chain(into, dir, parent);
        }
    }
    into.apply(&cfg, true).expect("apply a profile over its parent");
}

/// The Bambu Lab P1S machine / `0.20mm Standard @BBL X1C` process / Generic PLA
/// trio. Unlike the Creality fixture trio this one leaves `detect_overhang_wall`
/// at the `fdm_process_common` default of `1`, which is what puts every
/// perimeter loop through the subject-clipping branch of `process_classic`.
fn bbl_p1s_config() -> crate::print_config::DynamicPrintConfig {
    let root = accuracy_fixture_dir().join("profiles");
    let mut config = crate::print_config::DynamicPrintConfig::full_print_config();
    load_profile_chain(&mut config, &root.join("machine"), "Bambu_Lab_P1S_0.4_nozzle");
    load_profile_chain(&mut config, &root.join("process"), "0.20mm_Standard_BBL_X1C");
    load_profile_chain(&mut config, &root.join("filament"), "Generic_PLA");
    config
}

/// Slice the 20 mm calibration cube with a profile trio that enables
/// `detect_overhang_wall`, and require that every emitted perimeter loop really
/// is a *loop*.
///
/// Before the open/closed-subject fix in [`process_classic`] this test did not
/// even reach its assertions: `chain_extrusion_entities` calls
/// `ExtrusionLoop::last_point`, whose `debug_assert!` that the last point equals
/// the first point fired on the very first layer, because the clipped perimeter
/// paths had lost their closing edge.
#[test]
fn bbl_profile_emits_closed_perimeter_loops_of_the_full_length() {
    use crate::model::{LoadStrategy, Model};
    use crate::print::Print;

    let path = accuracy_fixture_dir().join("M1_calibration_cube_20mm.stl");
    let mut model = Model::read_from_file(&path, None, None, LoadStrategy::add_default_instances())
        .unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    assert_eq!(model.objects.len(), 1);
    if model.objects[0].instances.is_empty() {
        model.objects[0].add_instance();
    }
    model.objects[0].ensure_on_bed(false);

    let mut print = Print::new();
    print.apply(&model, bbl_p1s_config());
    let err = print.validate(None);
    assert!(err.is_empty(), "validate: {}", err.string);

    // Guard the expectations against a profile change: this is the branch under test.
    let region_config = print.print_regions()[0].config().clone();
    assert!(
        region_config.detect_overhang_wall(),
        "this fixture trio must exercise the overhang-detection branch"
    );
    let wall_loops = region_config.wall_loops() as usize;
    // `fdm_process_common` also sets `only_one_wall_top`, so the topmost layer
    // legitimately drops to a single loop.
    assert!(region_config.only_one_wall_top());

    print.process().expect("process");

    let object = &print.objects()[0];
    let n = object.layer_count();
    assert!(n > 1);
    // A 20 mm cube: one loop is a little under 4 x 20 mm, short by the inset of
    // the wall centreline from the object outline (half an extrusion width for
    // the external wall, one more spacing for the internal one).
    const SIDE_MM: f64 = 20.;
    let per_loop = 4. * SIDE_MM;
    let mut total_len = 0.;
    for (i, layer) in object.layers().iter().enumerate() {
        let lr = &layer.regions()[0];
        let mut loops = Vec::new();
        collect_loops(&lr.perimeters.entities, &mut loops);
        let expected_loops = if i + 1 == n { 1 } else { wall_loops };
        assert_eq!(loops.len(), expected_loops, "layer {i}: wrong wall count");

        let mut layer_len = 0.;
        for (j, l) in loops.iter().enumerate() {
            // The property the open-subject clipping destroyed: a loop is a loop.
            // Every path of it was clipped out of one closed contour, so walking
            // the paths end to end must return to the start.
            let first = l.paths[0].polyline.points[0];
            let last = *l.paths.last().unwrap().polyline.points.last().unwrap();
            assert_eq!(
                first, last,
                "layer {i} loop {j}: the loop is not closed - the closing edge was dropped"
            );
            let mut len = 0.;
            for p in &l.paths {
                len += crate::multipoint::length(&p.polyline.points);
            }
            let len = crate::libslic3r::unscale_(len);
            assert!(
                (0.88 * per_loop..per_loop).contains(&len),
                "layer {i} loop {j}: {len:.2} mm, expected just under 4 x {SIDE_MM} mm \
                 (losing the closing edge of a square costs 25 %)"
            );
            layer_len += len;
        }
        total_len += layer_len;

        let expected = per_loop * expected_loops as f64;
        assert!(
            (0.88 * expected..expected).contains(&layer_len),
            "layer {i}: perimeter length {layer_len:.2} mm out of range for {expected_loops} loop(s)"
        );
    }

    // 99 two-loop layers plus the single-loop top layer. Before the fix this
    // figure was about a quarter lower and the loops were not closed at all.
    let mean = total_len / n as f64;
    assert!(
        (150.0..156.0).contains(&mean),
        "mean perimeter length per layer {mean:.2} mm"
    );
}

// ---------------------------------------------------------------------------
// generate_extra_perimeters_over_overhangs: the skip test
// ---------------------------------------------------------------------------

/// A rectangle in scaled coordinates, CCW.
fn rect_mm(x0: f64, y0: f64, x1: f64, y1: f64) -> Polygon {
    Polygon::from_points(vec![
        Point::new(scale_(x0) as CoordT, scale_(y0) as CoordT),
        Point::new(scale_(x1) as CoordT, scale_(y0) as CoordT),
        Point::new(scale_(x1) as CoordT, scale_(y1) as CoordT),
        Point::new(scale_(x0) as CoordT, scale_(y1) as CoordT),
    ])
}

/// `generate_extra_perimeters_over_overhangs` on one island, counting the
/// extrusion paths it produced.
fn extra_perimeter_paths(infill_area: ExPolygons, lower: Polygons) -> usize {
    let overhang_flow = Flow::new(0.45, 0.2, 0.4).unwrap();
    let (extra, _filled) = generate_extra_perimeters_over_overhangs(infill_area, &lower, 2, &overhang_flow);
    extra.iter().map(|paths| paths.len()).sum()
}

/// Upstream skips the extra perimeters when the overhang is both *mostly*
/// covered by the convex hull of its anchors and bridgeable in some direction:
///
/// ```text
/// if (unbridgeable_area < 0.2 * area(real_overhang) && unsupp_dist < total_length(real_overhang) * 0.2)
/// ```
///
/// The port hardcoded the second half to `false`, so it generated the extra
/// perimeters over *every* overhang, including the ones a bridge crosses
/// perfectly well. `extra_perimeters_on_overhangs` is on by default, so this was
/// extra plastic and extra time on every real print with an anchored overhang.
///
/// The geometry here is the canonical bridgeable one: a 30 x 10 mm strip whose
/// left and right thirds sit on the layer below, leaving a 10 x 10 mm gap with
/// two anchors facing each other. A bridge along X crosses it end to end.
///
/// Before the fix this produced 3 extrusion paths; it now produces 0.
#[test]
fn a_bridgeable_overhang_now_skips_its_extra_perimeters() {
    let infill_area: ExPolygons = vec![ExPolygon::from_contour(rect_mm(0., 0., 30., 10.))];
    let lower: Polygons = vec![rect_mm(0., 0., 10., 10.), rect_mm(20., 0., 30., 10.)];

    // Both halves of upstream's conjunction, measured rather than asserted from
    // the code: the gap's only free edges run along X, so a bridge along X pays
    // nothing for them.
    let real_overhang =
        crate::clipper_utils::diff(&infill_area, &lower, crate::clipper_utils::ApplySafetyOffset::No);
    let anchors =
        crate::clipper_utils::intersection(&infill_area, &lower, crate::clipper_utils::ApplySafetyOffset::No);
    let (_dir, unsupp_dist) =
        crate::bridge_detector::detect_bridging_direction_polygons(&real_overhang, &anchors);
    let threshold = polygon::total_length(&real_overhang) * 0.2;
    assert!(
        unsupp_dist < threshold,
        "the unsupported-distance half must hold for this geometry: {unsupp_dist} vs {threshold}"
    );

    assert_eq!(
        extra_perimeter_paths(infill_area, lower),
        0,
        "an overhang a bridge spans end to end needs no extra perimeters"
    );
}

/// The other half of the proof: the *unsupported-distance* half alone still
/// keeps the perimeters where upstream would keep them. Without a case like
/// this the fix above could not be told apart from "never generate extra
/// perimeters", which would be the worse bug.
///
/// A 40 mm diamond pinned at its four corners. The anchors' convex hull is the
/// diamond itself, so the *area* half passes (`unbridgeable_area` is 0) - it
/// alone would skip. But every free edge runs at 45 or 135 degrees, so whichever
/// direction a bridge takes, half the free boundary is square to it and
/// `unsupp_dist` comes out at 0.34 of the overhang's perimeter, well over the
/// 0.2 threshold. The perimeters stay: 6 extrusion paths, the same 6 as before
/// the fix.
#[test]
fn a_diamond_that_no_bridge_direction_suits_still_gets_its_extra_perimeters() {
    let diamond = Polygon::from_points(vec![
        Point::new(scale_(20.) as CoordT, 0),
        Point::new(scale_(40.) as CoordT, scale_(20.) as CoordT),
        Point::new(scale_(20.) as CoordT, scale_(40.) as CoordT),
        Point::new(0, scale_(20.) as CoordT),
    ]);
    let infill_area: ExPolygons = vec![ExPolygon::from_contour(diamond)];
    let lower: Polygons = vec![
        rect_mm(16., -2., 24., 4.),
        rect_mm(36., 16., 42., 24.),
        rect_mm(16., 36., 24., 42.),
        rect_mm(-2., 16., 4., 24.),
    ];

    let real_overhang =
        crate::clipper_utils::diff(&infill_area, &lower, crate::clipper_utils::ApplySafetyOffset::No);
    let anchors =
        crate::clipper_utils::intersection(&infill_area, &lower, crate::clipper_utils::ApplySafetyOffset::No);
    let hull = crate::geometry::convex_hull::convex_hull_polygons(&anchors);
    let unbridgeable_area = polygon::area_polygons(&crate::clipper_utils::diff(
        &real_overhang,
        std::slice::from_ref(&hull),
        crate::clipper_utils::ApplySafetyOffset::No,
    ));
    assert!(
        unbridgeable_area < 0.2 * polygon::area_polygons(&real_overhang),
        "the area half must pass here, so the distance half is what decides"
    );
    let (_dir, unsupp_dist) =
        crate::bridge_detector::detect_bridging_direction_polygons(&real_overhang, &anchors);
    let threshold = polygon::total_length(&real_overhang) * 0.2;
    assert!(
        unsupp_dist >= threshold,
        "no bridge direction suits a diamond: {unsupp_dist} vs {threshold}"
    );

    assert_eq!(
        extra_perimeter_paths(infill_area, lower),
        6,
        "the distance half alone must keep these perimeters"
    );
}

// ---------------------------------------------------------------------------
// Fuzzy skin determinism
// ---------------------------------------------------------------------------

fn fuzzy_cfg() -> FuzzySkinConfig {
    FuzzySkinConfig {
        ty: FuzzySkinType::External,
        thickness: scale_(0.3) as CoordT,
        point_distance: scale_(0.8) as CoordT,
        fuzzy_first_layer: true,
        noise_type: NoiseType::Classic,
        noise_scale: 1.0,
        noise_octaves: 4,
        noise_persistence: 0.5,
        mode: FuzzySkinMode::Displacement,
    }
}

/// The fix for the reachability harness's finding that fuzzy skin was not
/// reproducible: two runs of the identical profile gave 11 185 and 11 172
/// outer-wall moves, because upstream's `random_value()` is a thread-local
/// `std::mt19937` seeded from `std::random_device` and `rayon` consumed the
/// per-thread streams in whatever order the scheduler chose.
///
/// The stream is now seeded from the run's own geometry, so the same loop always
/// fuzzes the same way. See `fuzzy_skin::NoiseModule` for why this deliberate
/// divergence from upstream is the right one.
#[test]
fn fuzzy_polyline_is_reproducible() {
    let cfg = fuzzy_cfg();
    let square = rect_mm(0., 0., 20., 20.).points;

    let mut a = square.clone();
    super::fuzzy_skin::fuzzy_polyline(&mut a, true, 1.2, &cfg);
    let mut b = square.clone();
    super::fuzzy_skin::fuzzy_polyline(&mut b, true, 1.2, &cfg);
    assert!(a.len() > square.len(), "the polyline really was fuzzified");
    assert_eq!(a, b, "the same loop must fuzz the same way twice");

    // ... and the seed is not a constant: a different Z is a different fuzz.
    let mut c = square.clone();
    super::fuzzy_skin::fuzzy_polyline(&mut c, true, 1.4, &cfg);
    assert_ne!(a, c, "a different layer must get a different fuzz");

    // ... and so is a different loop on the same layer.
    let mut d = rect_mm(40., 0., 60., 20.).points;
    super::fuzzy_skin::fuzzy_polyline(&mut d, true, 1.2, &cfg);
    let shifted: Points = d
        .iter()
        .map(|p| Point::new(p.x - scale_(40.) as CoordT, p.y))
        .collect();
    assert_ne!(
        a, shifted,
        "two loops on one layer must not receive the identical fuzz"
    );
}

/// The same, one level up: `apply_fuzzy_skin_polygon` is what `process_classic`
/// calls, and it is the path the 11 185-vs-11 172 measurement came through.
#[test]
fn apply_fuzzy_skin_polygon_is_reproducible() {
    let regions: super::fuzzy_skin::FuzzifyRegions = vec![(fuzzy_cfg(), ExPolygons::new())];
    let square = rect_mm(0., 0., 20., 20.);
    let a = super::fuzzy_skin::apply_fuzzy_skin_polygon(&square, &regions, 1.2, 5, 0, true);
    let b = super::fuzzy_skin::apply_fuzzy_skin_polygon(&square, &regions, 1.2, 5, 0, true);
    assert!(a.points.len() > square.points.len());
    assert_eq!(a.points, b.points);
}

/// End to end: the same model sliced twice must produce identical perimeters,
/// down to the point. This is the property a quoting engine needs - the same
/// file must not quote two different filament totals - and it is what the
/// reachability harness measured breaking.
#[test]
fn a_fuzzy_skinned_cube_slices_identically_twice() {
    use crate::model::{LoadStrategy, Model};
    use crate::print::Print;

    fn slice_once() -> Vec<Point> {
        let path = accuracy_fixture_dir().join("M1_calibration_cube_20mm.stl");
        let mut model = Model::read_from_file(&path, None, None, LoadStrategy::add_default_instances())
            .unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        if model.objects[0].instances.is_empty() {
            model.objects[0].add_instance();
        }
        model.objects[0].ensure_on_bed(false);

        let mut config = bbl_p1s_config();
        config.set_key_value(
            "fuzzy_skin",
            ConfigOption::Enum {
                value: FuzzySkinType::External as i32,
                keys: None,
            },
        );

        let mut print = Print::new();
        print.apply(&model, config);
        assert!(print.validate(None).is_empty());
        print.process().expect("process");

        let mut pts = Vec::new();
        for layer in print.objects()[0].layers() {
            let mut loops = Vec::new();
            collect_loops(&layer.regions()[0].perimeters.entities, &mut loops);
            for l in &loops {
                for p in &l.paths {
                    pts.extend_from_slice(&p.polyline.points);
                }
            }
        }
        pts
    }

    let a = slice_once();
    let b = slice_once();
    // A plain 20 mm cube is about 800 perimeter points; fuzzy skin takes it to
    // roughly 26 000. The bound only guards against the fuzzifier silently
    // switching itself off and the test then comparing two unfuzzed slices.
    assert!(
        a.len() > 20_000,
        "fuzzy skin should explode the point count; got {}",
        a.len()
    );
    assert_eq!(
        a.len(),
        b.len(),
        "two slices of one model disagreed on the perimeter point count"
    );
    assert!(a == b, "two slices of one model produced different perimeters");
}

// ---------------------------------------------------------------------------
// process_no_bridge
// ---------------------------------------------------------------------------

/// [`PerimeterGenerator::process_no_bridge`] end to end, on the fixture with a
/// real unsupported span: `M3_bridge_pillars.stl`, whose slab bridges 30 mm
/// between two pillars.
///
/// This is the only caller of [`crate::bridge_detector::BridgeDetector`] that
/// libslic3r can reach at all, and it is behind a non-default setting, so
/// without this test the struct meets production geometry in nothing but a
/// release binary nobody runs with the option on. It also puts the ported body's
/// `debug_assert!`s - including `polygon_simplify`'s CCW precondition - on a real
/// slice.
///
/// The assertion is deliberately weak on *what* changes: upstream's own comment
/// calls this a "sacrificial bridge layer algorithm ported from SuperSlicer" and
/// there is no ground truth in the corpus for it. What is pinned is that both
/// non-default settings run to completion and that at least one of them moves
/// the output, i.e. the body is not a no-op the way the guard-only stub was.
#[test]
fn process_no_bridge_runs_on_the_bridge_pillars() {
    use crate::model::{LoadStrategy, Model};
    use crate::print::Print;

    fn total_perimeter_length(counterbore: CounterboreHoleBridgingOption) -> f64 {
        let path = accuracy_fixture_dir().join("M3_bridge_pillars.stl");
        let mut model = Model::read_from_file(&path, None, None, LoadStrategy::add_default_instances())
            .unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        if model.objects[0].instances.is_empty() {
            model.objects[0].add_instance();
        }
        model.objects[0].ensure_on_bed(false);

        let mut config = bbl_p1s_config();
        config.set_key_value(
            "counterbore_hole_bridging",
            ConfigOption::Enum {
                value: counterbore as i32,
                keys: None,
            },
        );

        let mut print = Print::new();
        print.apply(&model, config);
        assert!(print.validate(None).is_empty());
        assert_eq!(
            print.print_regions()[0].config().counterbore_hole_bridging(),
            counterbore,
            "the setting must reach the region config, or this test measures nothing"
        );
        print.process().expect("process");

        let mut total = 0.;
        for layer in print.objects()[0].layers() {
            let mut loops = Vec::new();
            collect_loops(&layer.regions()[0].perimeters.entities, &mut loops);
            for l in &loops {
                for p in &l.paths {
                    total += crate::libslic3r::unscale_(crate::multipoint::length(&p.polyline.points));
                }
            }
        }
        total
    }

    let off = total_perimeter_length(CounterboreHoleBridgingOption::None);
    let bridges = total_perimeter_length(CounterboreHoleBridgingOption::Bridges);
    let filled = total_perimeter_length(CounterboreHoleBridgingOption::Filled);
    assert!(off > 0.);
    assert!(
        (bridges - off).abs() > 1e-6 || (filled - off).abs() > 1e-6,
        "neither non-default setting changed anything: {off} / {bridges} / {filled}"
    );
}

/// `wall_filament` indexes `nozzle_diameter` through `get_at`, which falls back to
/// the first nozzle. A filament-2 wall on a single-nozzle printer (every
/// single-extruder multi-material and AMS setup) used to panic on the direct
/// index in the overhang set-up, the only path that reads it before `process()`.
#[test]
fn a_filament_two_wall_on_one_nozzle_reads_the_first_nozzle_diameter() {
    let mut fx = Fixture::new(vec![expolygon_of(square(10.))], 2, false);
    fx.region.set_option("wall_filament", ConfigOption::Int(2));
    fx.region
        .set_option("detect_overhang_wall", ConfigOption::Bool(true));
    assert_eq!(fx.print.nozzle_diameter().len(), 1);
    let lower: ExPolygons = vec![expolygon_of(square(10.))];
    let f = flow();
    let out = make_perimeters(MakePerimetersInput {
        slices: &fx.slices,
        compatible_regions: vec![CompatibleRegion {
            config: &fx.region,
            slices: &fx.slices.surfaces,
        }],
        upper_slices: None,
        upper_slices_same_region: None,
        lower_slices: Some(&lower),
        layer_id: 1,
        layer_height: HEIGHT_MM,
        slice_z: 2. * HEIGHT_MM,
        perimeter_flow: f,
        ext_perimeter_flow: f,
        overhang_flow: f,
        solid_infill_flow: f,
        config: &fx.region,
        object_config: &fx.object,
        print_config: &fx.print,
        spiral_mode: false,
    });
    assert_eq!(islands(&out).len(), 1);

    // The same island with filament 1 walls: the nozzle lookup is the only
    // thing `wall_filament` feeds here, so the walls must be identical.
    let mut fx1 = Fixture::new(vec![expolygon_of(square(10.))], 2, false);
    fx1.region
        .set_option("detect_overhang_wall", ConfigOption::Bool(true));
    let out1 = make_perimeters(MakePerimetersInput {
        slices: &fx1.slices,
        compatible_regions: vec![CompatibleRegion {
            config: &fx1.region,
            slices: &fx1.slices.surfaces,
        }],
        upper_slices: None,
        upper_slices_same_region: None,
        lower_slices: Some(&lower),
        layer_id: 1,
        layer_height: HEIGHT_MM,
        slice_z: 2. * HEIGHT_MM,
        perimeter_flow: f,
        ext_perimeter_flow: f,
        overhang_flow: f,
        solid_infill_flow: f,
        config: &fx1.region,
        object_config: &fx1.object,
        print_config: &fx1.print,
        spiral_mode: false,
    });
    assert_eq!(format!("{:?}", out.loops), format!("{:?}", out1.loops));
}
