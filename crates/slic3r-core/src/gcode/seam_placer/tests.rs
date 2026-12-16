//! Tests for [`super`], the port of libslic3r/GCode/SeamPlacer.{hpp,cpp}.
//!
//! `third_party/OrcaSlicer/tests/fff_print` and `tests/libslic3r` carry no
//! SeamPlacer test at this pin - a grep for `seam` over both suites finds
//! nothing - so there is nothing to port. What follows are golden tests against
//! the accuracy-validation fixtures: the calibration cube sliced through the
//! real pipeline, one run per [`SeamPosition`].

use std::path::{Path, PathBuf};

use crate::config::{ConfigOption, ForwardCompatibilitySubstitutionRule};
use crate::extrusion_entity::{ExtrusionEntity, ExtrusionLoop};
use crate::extrusion_role::ExtrusionRole;
use crate::libslic3r::{scaled_epsilon, unscale};
use crate::model::{LoadStrategy, Model};
use crate::multipoint::MultiPoint;
use crate::point::{Point, Vec3f};
use crate::polygon::Polygon;
use crate::print::Print;
use crate::print_config::{ConfigBase, DynamicPrintConfig, SeamPosition};

use super::SeamPlacer;

// ---------------------------------------------------------------------------
// fixture plumbing
// ---------------------------------------------------------------------------

fn fixture_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures/accuracy_validation")
}

/// Load a profile and every profile it `inherits` from, parent first.
fn load_profile_chain(into: &mut DynamicPrintConfig, dir: &Path, stem: &str) {
    let path = dir.join(format!("{stem}.json"));
    let mut cfg = DynamicPrintConfig::new();
    let res = cfg
        .load_from_json_file(&path, ForwardCompatibilitySubstitutionRule::EnableSilent)
        .unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    if let Some(parent) = res.key_values.get("inherits") {
        if !parent.is_empty() {
            load_profile_chain(into, dir, parent);
        }
    }
    into.apply(&cfg, true).expect("apply a profile over its parent");
}

/// The Ender 3 S1 machine / process / filament trio from the fixture bundle.
pub(crate) fn fixture_config() -> DynamicPrintConfig {
    let root = fixture_dir().join("profiles");
    let mut config = DynamicPrintConfig::full_print_config();
    load_profile_chain(
        &mut config,
        &root.join("creality_machine"),
        "Creality_Ender3_S1_0.4_nozzle",
    );
    load_profile_chain(
        &mut config,
        &root.join("creality_process"),
        "0.20mm_Standard_Creality_Ender3S1",
    );
    load_profile_chain(&mut config, &root.join("creality_filament"), "Generic_PLA");
    // The fixture's custom G-code templates reference runtime variables this port
    // does not seed into the placeholder parser yet; none of them matter for seam
    // placement or travel routing.
    for key in [
        "machine_start_gcode",
        "machine_end_gcode",
        "layer_change_gcode",
        "before_layer_change_gcode",
    ] {
        config.set_key_value(key, ConfigOption::String(String::new()));
    }
    config
}

pub(crate) fn model_from(stl: &str) -> Model {
    let path = fixture_dir().join(stl);
    let mut model = Model::read_from_file(&path, None, None, LoadStrategy::add_default_instances())
        .unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    if model.objects[0].instances.is_empty() {
        model.objects[0].add_instance();
    }
    model.objects[0].ensure_on_bed(false);
    model
}

/// Slice `stl` with the fixture profile trio plus the given config overrides.
pub(crate) fn sliced(stl: &str, overrides: &[(&str, ConfigOption)]) -> Print {
    let model = model_from(stl);
    let mut config = fixture_config();
    for (key, value) in overrides {
        config.set_key_value(key, value.clone());
    }
    let mut print = Print::new();
    print.apply(&model, config);
    let err = print.validate(None);
    assert!(err.is_empty(), "validate: {}", err.string);
    print.process().expect("process");
    print
}

// ---------------------------------------------------------------------------
// loop helpers
// ---------------------------------------------------------------------------

/// The external perimeter loops of one layer, in emission order.
fn external_perimeter_loops(print: &Print, object_idx: usize, layer_idx: usize) -> Vec<ExtrusionLoop> {
    fn collect(entity: &ExtrusionEntity, out: &mut Vec<ExtrusionLoop>) {
        match entity {
            ExtrusionEntity::Collection(c) => {
                for e in &c.entities {
                    collect(e, out);
                }
            }
            ExtrusionEntity::Loop(l)
                if l.paths
                    .iter()
                    .any(|p| p.role() == ExtrusionRole::ExternalPerimeter) =>
            {
                out.push(l.clone());
            }
            _ => {}
        }
    }
    let mut out = Vec::new();
    for region in print.objects()[object_idx].layers()[layer_idx].regions() {
        for e in &region.perimeters.entities {
            collect(e, &mut out);
        }
    }
    out
}

/// Squared distance from `p` to the closest point of the segment `a`-`b`.
fn dist2_to_segment(a: Point, b: Point, p: Point) -> f64 {
    let v = (b - a).to_vec2d();
    let va = (p - a).to_vec2d();
    let l2 = v.squared_norm();
    let t = if l2 == 0.0 {
        0.0
    } else {
        (va.dot(v) / l2).clamp(0.0, 1.0)
    };
    let foot = a.to_vec2d() + v * t;
    (p.to_vec2d() - foot).squared_norm()
}

/// Distance from `p` to the closest point of the closed polygon.
fn distance_to_polygon(poly: &Polygon, p: Point) -> f64 {
    let n = poly.points.len();
    let mut best = f64::MAX;
    for i in 0..n {
        let d = dist2_to_segment(poly.points[i], poly.points[(i + 1) % n], p);
        if d < best {
            best = d;
        }
    }
    best.sqrt()
}

/// Assert that `after` is `before` rotated onto a new start point: the outline is
/// the same closed curve (same total length, every original vertex still there)
/// and the new start point lies on it.
fn assert_only_the_start_moved(before: &ExtrusionLoop, after: &ExtrusionLoop, what: &str) {
    let before_poly = before.polygon();
    let after_poly = after.polygon();

    // The seam is a point of the loop: either an original vertex, or a point that
    // `split_at` inserted on one of its edges.
    let seam = after.first_point();
    let d = distance_to_polygon(&before_poly, seam);
    assert!(
        d <= scaled_epsilon(),
        "{what}: the seam is {} mm off the original loop",
        unscale(d as i64)
    );

    // The closed curve is unchanged. `split_at` snaps the point it inserts to
    // integer scaled coordinates, so allow a micron of slack per vertex.
    let lb = before_poly.length();
    let la = after_poly.length();
    assert!(
        (la - lb).abs() <= 4.0 * (after_poly.points.len() as f64 + 1.0),
        "{what}: loop length changed from {lb} to {la}"
    );

    // Every original vertex survives.
    for &p in &before_poly.points {
        assert!(
            after_poly.points.contains(&p),
            "{what}: original vertex {p:?} disappeared from the loop"
        );
    }
    assert!(
        after_poly.points.len() <= before_poly.points.len() + 1,
        "{what}: split_at added more than one point"
    );
}

/// Place the seam on the first external perimeter loop of every layer and return
/// the resulting start points, in millimetres.
fn seams_per_layer(print: &Print, placer: &SeamPlacer) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    let layer_count = print.objects()[0].layers().len();
    for layer_idx in 0..layer_count {
        let loops = external_perimeter_loops(print, 0, layer_idx);
        let Some(original) = loops.first() else {
            continue;
        };
        let ctx = placer.layer_context(print, 0, layer_idx);
        let mut placed = original.clone();
        // `extrude_loop` hands `last_pos` in; on a fresh layer upstream's is the
        // end of the previous extrusion. A fixed point keeps the test
        // reproducible, and it only matters for `Nearest`.
        placer.place_seam(&ctx, &mut placed, Point::new(0, 0));
        assert_only_the_start_moved(original, &placed, "place_seam");
        let seam = placed.first_point();
        out.push((unscale(seam.x), unscale(seam.y)));
    }
    assert!(out.len() > 20, "the cube should slice into many layers");
    out
}

fn run_mode(seam_position: SeamPosition) -> (Print, Vec<(f64, f64)>) {
    let print = sliced(
        "M1_calibration_cube_20mm.stl",
        &[("seam_position", ConfigOption::enum_value(seam_position))],
    );
    let mut placer = SeamPlacer::new();
    placer.init(&print);
    let seams = seams_per_layer(&print, &placer);
    (print, seams)
}

/// The largest XY jump between the seams of two consecutive layers, in mm.
fn max_consecutive_jump(seams: &[(f64, f64)]) -> f64 {
    seams
        .windows(2)
        .map(|w| ((w[1].0 - w[0].0).powi(2) + (w[1].1 - w[0].1).powi(2)).sqrt())
        .fold(0.0f64, f64::max)
}

// ---------------------------------------------------------------------------
// per-mode seam tests
// ---------------------------------------------------------------------------

/// `spRear` must put the seam on the max-Y side of the object on every layer.
#[test]
fn rear_puts_every_seam_on_the_max_y_side() {
    let (print, seams) = run_mode(SeamPosition::Rear);
    let bbox = print.objects()[0].bounding_box();
    let center_y = unscale((bbox.min.y + bbox.max.y) / 2);
    let max_y = unscale(bbox.max.y);
    for (i, &(_, y)) in seams.iter().enumerate() {
        assert!(
            y > center_y,
            "layer {i}: seam Y {y} is not on the max-Y side (center {center_y}, max {max_y})"
        );
    }
}

/// `spAligned` must keep the seam in one place from layer to layer - that is the
/// whole point of the mode - while `spRandom` must not.
#[test]
fn aligned_holds_the_seam_still_and_random_does_not() {
    let (_, aligned) = run_mode(SeamPosition::Aligned);
    let (_, random) = run_mode(SeamPosition::Random);

    let aligned_jump = max_consecutive_jump(&aligned);
    let random_jump = max_consecutive_jump(&random);

    // One nozzle diameter of drift between consecutive layers on a 20 mm cube.
    assert!(
        aligned_jump < 0.4,
        "aligned seams drift by up to {aligned_jump} mm between layers"
    );
    assert!(
        random_jump > 4.0 * aligned_jump,
        "random seams ({random_jump} mm) are no more scattered than aligned ones ({aligned_jump} mm)"
    );
}

/// `spNearest` must pick a seam close to the position the nozzle is coming from.
#[test]
fn nearest_follows_the_last_position() {
    let print = sliced(
        "M1_calibration_cube_20mm.stl",
        &[("seam_position", ConfigOption::enum_value(SeamPosition::Nearest))],
    );
    let mut placer = SeamPlacer::new();
    placer.init(&print);

    let bbox = print.objects()[0].bounding_box();
    let corners = [
        Point::new(bbox.min.x, bbox.min.y),
        Point::new(bbox.max.x, bbox.max.y),
    ];

    // A mid-height layer, so that the cube's walls are fully formed.
    let layer_idx = print.objects()[0].layers().len() / 2;
    let loops = external_perimeter_loops(&print, 0, layer_idx);
    let original = loops.first().expect("an external perimeter").clone();
    let ctx = placer.layer_context(&print, 0, layer_idx);

    let mut seams = Vec::new();
    for last_pos in corners {
        let mut placed = original.clone();
        placer.place_seam(&ctx, &mut placed, last_pos);
        assert_only_the_start_moved(&original, &placed, "nearest");
        seams.push(placed.first_point());
    }

    // Asking from opposite corners must not give the same seam.
    assert_ne!(seams[0], seams[1], "nearest ignored last_pos");
    // And each seam must be nearer to the corner it was asked from.
    let d = |a: Point, b: Point| (a - b).to_vec2d().norm();
    assert!(
        d(seams[0], corners[0]) < d(seams[0], corners[1]),
        "the seam picked from the min corner is closer to the max corner"
    );
    assert!(
        d(seams[1], corners[1]) < d(seams[1], corners[0]),
        "the seam picked from the max corner is closer to the min corner"
    );
}

/// The two remaining modes must also produce seams and leave the loops alone
/// (the per-loop check lives in [`seams_per_layer`]), so that all five
/// `SeamPosition` values are exercised.
#[test]
fn the_remaining_modes_place_seams_without_changing_the_loops() {
    for mode in [SeamPosition::AlignedBack, SeamPosition::Nearest] {
        let (_, seams) = run_mode(mode);
        assert!(!seams.is_empty(), "{mode:?} produced no seams");
    }
}

/// Diagnostic: prints the per-mode drift so a reviewer can see the margins the
/// thresholds above sit on. Run with `--ignored --nocapture`.
#[test]
#[ignore = "diagnostic"]
fn report_seam_drift() {
    for mode in [
        SeamPosition::Aligned,
        SeamPosition::AlignedBack,
        SeamPosition::Rear,
        SeamPosition::Random,
        SeamPosition::Nearest,
    ] {
        let (_, seams) = run_mode(mode);
        println!(
            "{mode:?}: layers {}, max consecutive jump {:.3} mm, first {:?}",
            seams.len(),
            max_consecutive_jump(&seams),
            seams.first()
        );
    }
}

// ---------------------------------------------------------------------------
// end to end
// ---------------------------------------------------------------------------

/// The cube exported with seam placement and `reduce_crossing_wall` live must
/// still round-trip through [`crate::gcode::gcode_processor`], and the export
/// must extrude the same amount of filament as one with both switched off -
/// neither stage may add or drop an extrusion.
#[test]
fn the_export_round_trips_with_seam_placement_enabled() {
    use crate::gcode::export::GCodeGenerator;
    use crate::gcode::gcode_processor::GCodeProcessor;

    fn export(seam_position: SeamPosition, reduce_crossing_wall: bool) -> String {
        let print = sliced(
            "M1_calibration_cube_20mm.stl",
            &[
                ("seam_position", ConfigOption::enum_value(seam_position)),
                ("reduce_crossing_wall", ConfigOption::Bool(reduce_crossing_wall)),
            ],
        );
        let mut g = GCodeGenerator::new();
        g.export_to_string(&print).expect("export_to_string")
    }

    fn filament_used(gcode: &str) -> f64 {
        let mut processor = GCodeProcessor::new();
        processor.initialize("seam_end_to_end.gcode");
        processor.process_buffer(gcode);
        processor.finalize();
        processor
            .result()
            .moves
            .iter()
            .map(|m| f64::from(m.delta_extruder).max(0.))
            .sum()
    }

    let plain = export(SeamPosition::Rear, false);
    let with_stages = export(SeamPosition::Aligned, true);

    // The seam placer really is wired into `extrude_loop`: two different
    // `SeamPosition` values must produce different G-code.
    assert_ne!(
        plain, with_stages,
        "the seam mode made no difference to the emitted G-code"
    );

    assert!(with_stages.contains("G1 "), "the export emitted no motion");
    let a = filament_used(&plain);
    let b = filament_used(&with_stages);
    assert!(a > 0.0, "the plain export extruded nothing");
    // Rotating a loop onto a different seam re-splits one segment, which the
    // 1 um G-code resolution rounds; a tenth of a percent covers that.
    assert!(
        (a - b).abs() / a < 1e-3,
        "seam placement changed the filament total from {a} to {b}"
    );
}

// ---------------------------------------------------------------------------
// painted seams
// ---------------------------------------------------------------------------

/// Paint `annotation` over every facet of `volume` whose outward normal points into the
/// angular wedge `[from, to)` around the Z axis, as a seam-painting user would.
///
/// `"4"` is the whole-triangle ENFORCER string and `"8"` the BLOCKER one — the same spellings
/// a project file carries and OrcaSlicer 2.3.2 round-trips (see `docs/PROJECT_3MF.md`).
fn paint_wedge(volume: &mut crate::model::ModelVolume, state: &str, from: f32, to: f32) -> usize {
    let its = volume.mesh().its.clone();
    let mut painted = 0;
    let mut annotation = crate::model::FacetsAnnotation::default();
    for (i, t) in its.indices.iter().enumerate() {
        let p: Vec<Vec3f> = t
            .iter()
            .map(|&j| {
                let v = its.vertices[j as usize];
                Vec3f::new(v.x, v.y, v.z)
            })
            .collect();
        let u = p[1] - p[0];
        let w = p[2] - p[0];
        let n = Vec3f::new(
            u.y * w.z - u.z * w.y,
            u.z * w.x - u.x * w.z,
            u.x * w.y - u.y * w.x,
        );
        let norm = (n.x * n.x + n.y * n.y + n.z * n.z).sqrt();
        if norm == 0.0 {
            continue;
        }
        // Side facets only: a near-horizontal normal.
        if n.z.abs() / norm > 0.05 {
            continue;
        }
        let ang = n.y.atan2(n.x).to_degrees().rem_euclid(360.0);
        // `from > to` means the wedge wraps through 0.
        let inside = if from <= to {
            ang >= from && ang < to
        } else {
            ang >= from || ang < to
        };
        if inside {
            annotation.set_triangle_from_string(i as i32, state);
            painted += 1;
        }
    }
    volume.seam_facets = annotation;
    painted
}

/// A seam enforcer on one wedge of a cylinder must pull every aligned seam into that wedge,
/// and the seam must be somewhere else without it.
///
/// `M4_thin_wall_cylinder` is the shape the audit used for the same measurement against
/// OrcaSlicer 2.3.2 itself: painting an 8-facet wedge there moved the oracle's outer perimeter
/// off the 195°-210° band it had used on all 400 loops.
#[test]
fn a_painted_seam_enforcer_pulls_the_seam_into_its_wedge() {
    let overrides = [("seam_position", ConfigOption::enum_value(SeamPosition::Aligned))];

    // Unpainted: wherever the aligned seam lands, record it.
    let plain = {
        let model = model_from("M4_thin_wall_cylinder.stl");
        let mut config = fixture_config();
        for (k, v) in &overrides {
            config.set_key_value(k, v.clone());
        }
        let mut print = Print::new();
        print.apply(&model, config);
        assert!(print.validate(None).is_empty());
        print.process().expect("process");
        print
    };
    let plain_angles = seam_angles(&plain);
    assert!(!plain_angles.is_empty(), "no external perimeters to measure");

    // Painted: a wedge on the far side from where the unpainted seam lands (~22 degrees).
    const FROM: f32 = 170.0;
    const TO: f32 = 210.0;
    let painted = {
        let mut model = model_from("M4_thin_wall_cylinder.stl");
        let n = paint_wedge(&mut model.objects[0].volumes[0], "4", FROM, TO);
        assert!(n >= 2, "the wedge caught only {n} facets");
        assert!(model.objects[0].volumes[0].is_seam_painted());
        let mut config = fixture_config();
        for (k, v) in &overrides {
            config.set_key_value(k, v.clone());
        }
        let mut print = Print::new();
        print.apply(&model, config);
        assert!(print.validate(None).is_empty());
        print.process().expect("process");
        print
    };
    let painted_angles = seam_angles(&painted);
    assert_eq!(painted_angles.len(), plain_angles.len());

    // Without the paint the seam is nowhere near the wedge ...
    let mid = 0.5 * (FROM + TO);
    let half = 0.5 * (TO - FROM) + 20.0;
    let plain_in_wedge = plain_angles
        .iter()
        .filter(|a| angular_distance(**a as f32, mid) < half)
        .count();
    assert_eq!(
        plain_in_wedge,
        0,
        "the unpainted seam already sat in the wedge, so this test proves nothing \
         (angles {:?})",
        &plain_angles[..plain_angles.len().min(5)]
    );

    // ... and with it, every layer's seam is inside it, give or take the oversampling the
    // enforcer does along its own edges.
    let painted_in_wedge = painted_angles
        .iter()
        .filter(|a| angular_distance(**a as f32, mid) < half)
        .count();
    assert_eq!(
        painted_in_wedge,
        painted_angles.len(),
        "{} of {} seams moved into the painted wedge (angles {:?})",
        painted_in_wedge,
        painted_angles.len(),
        &painted_angles[..painted_angles.len().min(5)]
    );
}

/// A blocker over the wedge the unpainted seam uses must push the seam out of it.
#[test]
fn a_painted_seam_blocker_pushes_the_seam_out() {
    let overrides = [("seam_position", ConfigOption::enum_value(SeamPosition::Aligned))];
    let slice = |model: Model| {
        let mut config = fixture_config();
        for (k, v) in &overrides {
            config.set_key_value(k, v.clone());
        }
        let mut print = Print::new();
        print.apply(&model, config);
        assert!(print.validate(None).is_empty());
        print.process().expect("process");
        print
    };

    let plain = slice(model_from("M4_thin_wall_cylinder.stl"));
    let plain_angles = seam_angles(&plain);
    let a0 = plain_angles[plain_angles.len() / 2] as f32;

    // Block a 90 degree wedge centred on where the seam was.
    let mut model = model_from("M4_thin_wall_cylinder.stl");
    let n = paint_wedge(
        &mut model.objects[0].volumes[0],
        "8",
        (a0 - 45.0).rem_euclid(360.0),
        (a0 + 45.0).rem_euclid(360.0),
    );
    assert!(n >= 2, "the blocked wedge caught only {n} facets");
    let blocked = slice(model);
    let blocked_angles = seam_angles(&blocked);

    let still_inside = blocked_angles
        .iter()
        .filter(|a| angular_distance(**a as f32, a0) < 30.0)
        .count();
    assert_eq!(
        still_inside,
        0,
        "{} of {} seams stayed inside the blocked wedge around {a0} degrees",
        still_inside,
        blocked_angles.len()
    );
}

/// The smaller of the two ways round from `a` to `b`, in degrees.
fn angular_distance(a: f32, b: f32) -> f32 {
    let d = (a - b).rem_euclid(360.0);
    d.min(360.0 - d)
}

/// The angle, in degrees around the object's centre, of the seam of the first external
/// perimeter loop of every layer.
fn seam_angles(print: &Print) -> Vec<f64> {
    let object = &print.objects()[0];
    let bbox = object.bounding_box();
    let cx = unscale((bbox.min.x + bbox.max.x) / 2);
    let cy = unscale((bbox.min.y + bbox.max.y) / 2);
    let mut placer = SeamPlacer::new();
    placer.init(print);
    let mut out = Vec::new();
    for layer_idx in 0..object.layers().len() {
        let loops = external_perimeter_loops(print, 0, layer_idx);
        let Some(l) = loops.first() else { continue };
        let ctx = placer.layer_context(print, 0, layer_idx);
        let mut l = l.clone();
        placer.place_seam(&ctx, &mut l, Point::new(0, 0));
        let p = l.first_point();
        let ang = (unscale(p.y) - cy).atan2(unscale(p.x) - cx).to_degrees();
        out.push(ang.rem_euclid(360.0));
    }
    out
}
