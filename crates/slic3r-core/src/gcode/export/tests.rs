//! Tests for [`super`]: the exact-text G-code test and the round trip back
//! through [`crate::gcode::gcode_processor`].
//!
//! Ported from `third_party/OrcaSlicer/tests/fff_print/test_gcode.cpp` and
//! `test_custom_gcode.cpp` where they apply. Skipped from those suites:
//!
//! * every case that needs a sliced model on disk (`test_data/*.stl` fixtures
//!   plus `Slic3r::Test::init_print`), because the fixtures are not vendored;
//! * the wipe tower, ooze prevention and colour-change cases, whose subjects are
//!   documented TODOs in [`super`] and [`crate::gcode::wipe`];
//! * `test_gcodefindreplace.cpp`, which exercises the GUI-only output filter.

use super::*;
use crate::config::ConfigOption;
use crate::extrusion_role::ExtrusionRole;
use crate::gcode::gcode_processor::GCodeProcessor;
use crate::point::Point;
use crate::polyline::Polyline;
use crate::print_config::PrintConfig;

/// A generator with a deterministic, minimal configuration: Marlin, absolute E,
/// no acceleration or jerk control, no z-hop and no retraction, so that the
/// emitted text is only motion.
fn generator() -> GCodeGenerator {
    let mut pc = PrintConfig::defaults();
    // Keys of `GCodeConfig` / `PrintConfig`, which the writer reads.
    for (k, v) in [
        (
            "gcode_flavor",
            ConfigOption::enum_value(crate::print_config::GCodeFlavor::MarlinLegacy),
        ),
        ("use_relative_e_distances", ConfigOption::Bool(false)),
        ("travel_speed", ConfigOption::Float(120.)),
        ("z_offset", ConfigOption::Float(0.)),
        ("z_hop", ConfigOption::floats(vec![0.])),
        ("retraction_length", ConfigOption::floats(vec![0.])),
        ("retraction_minimum_travel", ConfigOption::floats(vec![2.])),
        ("filament_diameter", ConfigOption::floats(vec![1.75])),
        ("filament_flow_ratio", ConfigOption::floats(vec![1.0])),
        ("filament_density", ConfigOption::floats(vec![1.24])),
        // Upstream's default is 2 mm3/s, which would cap every feedrate in
        // these motion-text tests at `2 / mm3_per_mm = 4 mm/s`. The cap is
        // exercised on its own in `volumetric_speed_caps_the_role_feedrate`.
        ("filament_max_volumetric_speed", ConfigOption::floats(vec![0.])),
        // `GCodeWriter::set_acceleration_internal` clamps against these; the
        // 1500 mm/s2 default would hide the role ladder in
        // `each_extrusion_role_is_emitted_at_its_configured_acceleration`.
        (
            "machine_max_acceleration_extruding",
            ConfigOption::floats(vec![20000., 20000.]),
        ),
        (
            "machine_max_acceleration_travel",
            ConfigOption::floats(vec![20000., 20000.]),
        ),
    ] {
        assert!(pc.set_option(k, v), "`{k}` is not a PrintConfig key");
    }

    let mut g = GCodeGenerator::new();
    g.apply_print_config(&pc);
    // Keys of `PrintObjectConfig` / `PrintRegionConfig`: they only exist on the
    // `FullPrintConfig` the generator itself reads, so `PrintConfig::set_option`
    // would silently drop them.
    for (k, v) in [
        ("default_acceleration", ConfigOption::Float(0.)),
        ("default_jerk", ConfigOption::Float(0.)),
        ("initial_layer_acceleration", ConfigOption::Float(0.)),
        ("initial_layer_jerk", ConfigOption::Float(0.)),
        ("inner_wall_speed", ConfigOption::Float(60.)),
        ("outer_wall_speed", ConfigOption::Float(30.)),
    ] {
        assert!(g.config.set_option(k, v), "`{k}` is not a FullPrintConfig key");
    }
    g.set_extruders(&[0]);
    g.writer.init_extruder(0);
    g.writer.set_is_first_layer(false);
    g
}

/// A 10 mm square at the origin, as an open polyline of five points.
fn square_path(role: ExtrusionRole) -> ExtrusionPath {
    let mut p = ExtrusionPath::new(role, 0.5, 0.4, 0.2);
    p.polyline = Polyline {
        fitting_result: Vec::new(),
        points: vec![
            Point::new_scale(0., 0.),
            Point::new_scale(10., 0.),
            Point::new_scale(10., 10.),
            Point::new_scale(0., 10.),
            Point::new_scale(0., 0.),
        ],
    };
    p
}

/// The exact-text test: a hand-built single-layer square, with every coordinate,
/// feedrate, E value and comment tag pinned.
#[test]
fn single_layer_square_emits_the_exact_expected_gcode() {
    let mut g = generator();
    g.set_last_pos(Point::new_scale(0., 0.));
    let path = square_path(ExtrusionRole::ExternalPerimeter);
    let gcode = g.extrude_path(&path, "perimeter", -1.);

    // e_per_mm = mm3_per_mm * flow_ratio / (pi/4 * d^2)
    //          = 0.5 * 1.0 / (0.25 * pi * 1.75^2) = 0.20787597...
    // Each of the four sides is 10 mm, so dE = 2.0787597... and the E axis
    // accumulates to 2.07876, 4.15752, 6.23628 and 8.31503 after the writer's
    // five-digit rounding. The feedrate is the 30 mm/s outer wall speed.
    assert_eq!(
        gcode,
        "\
;TYPE:Outer wall
;HEIGHT:0.2
;WIDTH:0.4
G1 F1800
G1 X10 Y0 E2.07876 ; perimeter
G1 X10 Y10 E4.15752 ; perimeter
G1 X0 Y10 E6.23628 ; perimeter
G1 X0 Y0 E8.31503 ; perimeter
"
    );
    assert_eq!(g.last_pos(), Point::new_scale(0., 0.));
}

#[test]
fn a_travel_precedes_an_extrusion_that_does_not_start_at_the_current_position() {
    let mut g = generator();
    g.set_last_pos(Point::new_scale(50., 50.));
    let path = square_path(ExtrusionRole::Perimeter);
    let gcode = g.extrude_path(&path, "perimeter", -1.);
    let first = gcode.lines().next().unwrap();
    // `GCode::travel_to` goes through `travel_to_xyz`, and when the target Z is
    // the one the writer already tracks, that call falls through to
    // `travel_to_xy(to_2d(point))` -- whose `comment` parameter upstream leaves
    // at its default empty string. So a same-Z travel carries no comment, while
    // the first travel of a layer, which does move Z, does.
    assert_eq!(first, "G1 X0 Y0 F7200", "travel_speed 120 mm/s -> F7200");
    assert!(gcode.contains(";TYPE:Inner wall"), "{gcode}");
    // The inner wall speed is 60 mm/s -> F3600.
    assert!(gcode.contains("G1 F3600\n"), "{gcode}");
}

#[test]
fn the_role_tag_is_only_emitted_when_the_role_changes() {
    let mut g = generator();
    g.set_last_pos(Point::new_scale(0., 0.));
    let path = square_path(ExtrusionRole::Perimeter);
    let a = g.extrude_path(&path, "perimeter", -1.);
    assert_eq!(a.matches(";TYPE:").count(), 1);
    let b = g.extrude_path(&path, "perimeter", -1.);
    assert_eq!(b.matches(";TYPE:").count(), 0, "same role, same width/height");
    let outer = square_path(ExtrusionRole::ExternalPerimeter);
    let c = g.extrude_path(&outer, "perimeter", -1.);
    assert_eq!(c.matches(";TYPE:").count(), 1);
}

/// `GCode::_extrude`: "cap speed with max_volumetric_speed anyway (even if user
/// is not using autospeed)".
///
/// The role speed is 30 mm/s and `mm3_per_mm` is 0.5, so a 6 mm3/s filament
/// limit binds at 12 mm/s (F720) while a 30 mm3/s one does not.
#[test]
fn volumetric_speed_caps_the_role_feedrate() {
    for (limit, expected_f) in [(6.0, "G1 F720\n"), (30.0, "G1 F1800\n")] {
        let mut g = generator();
        assert!(g
            .config
            .set_option("filament_max_volumetric_speed", ConfigOption::floats(vec![limit])));
        g.set_last_pos(Point::new_scale(0., 0.));
        let path = square_path(ExtrusionRole::ExternalPerimeter);
        let gcode = g.extrude_path(&path, "perimeter", -1.);
        assert!(gcode.contains(expected_f), "limit {limit}: {gcode}");
    }
}

/// `GCode::_extrude`'s role speed ladder: every role reads its own
/// `PrintRegionConfig` / `PrintObjectConfig` key, and `erBottomSurface` reads
/// `initial_layer_infill_speed` rather than any wall speed.
#[test]
fn each_extrusion_role_is_emitted_at_its_configured_speed() {
    for (key, role, expected_f) in [
        ("inner_wall_speed", ExtrusionRole::Perimeter, "G1 F18000\n"),
        (
            "outer_wall_speed",
            ExtrusionRole::ExternalPerimeter,
            "G1 F18000\n",
        ),
        (
            "sparse_infill_speed",
            ExtrusionRole::InternalInfill,
            "G1 F18000\n",
        ),
        (
            "internal_solid_infill_speed",
            ExtrusionRole::SolidInfill,
            "G1 F18000\n",
        ),
        ("top_surface_speed", ExtrusionRole::TopSolidInfill, "G1 F18000\n"),
        ("gap_infill_speed", ExtrusionRole::GapFill, "G1 F18000\n"),
        (
            "initial_layer_infill_speed",
            ExtrusionRole::BottomSurface,
            "G1 F18000\n",
        ),
    ] {
        let mut g = generator();
        assert!(g.config.set_option(key, ConfigOption::Float(300.)), "`{key}`");
        g.set_last_pos(Point::new_scale(0., 0.));
        let gcode = g.extrude_path(&square_path(role), "perimeter", -1.);
        assert!(gcode.contains(expected_f), "{key} / {role:?}: {gcode}");
    }
}

/// `GCode::_extrude`'s acceleration ladder, in upstream's order: the first
/// branch whose option is non-zero and whose role predicate matches wins, and
/// `default_acceleration` is the fallback. Regression pin for the port having
/// read all of these off a default-constructed `FullPrintConfig`.
#[test]
fn each_extrusion_role_is_emitted_at_its_configured_acceleration() {
    for (keys, role, expected) in [
        (
            vec![("default_acceleration", 10000.)],
            ExtrusionRole::Perimeter,
            "M204 S10000",
        ),
        (
            vec![
                ("default_acceleration", 10000.),
                ("outer_wall_acceleration", 5000.),
            ],
            ExtrusionRole::ExternalPerimeter,
            "M204 S5000",
        ),
        (
            vec![
                ("default_acceleration", 10000.),
                ("top_surface_acceleration", 2000.),
            ],
            ExtrusionRole::TopSolidInfill,
            "M204 S2000",
        ),
        (
            vec![
                ("default_acceleration", 10000.),
                ("sparse_infill_acceleration", 3000.),
            ],
            ExtrusionRole::InternalInfill,
            "M204 S3000",
        ),
        (
            vec![("default_acceleration", 10000.), ("bridge_acceleration", 1000.)],
            ExtrusionRole::BridgeInfill,
            "M204 S1000",
        ),
        // `outer_wall_acceleration` must not leak onto an inner wall.
        (
            vec![
                ("default_acceleration", 10000.),
                ("outer_wall_acceleration", 5000.),
            ],
            ExtrusionRole::Perimeter,
            "M204 S10000",
        ),
    ] {
        let mut g = generator();
        for (k, v) in &keys {
            assert!(g.config.set_option(k, ConfigOption::Float(*v)), "`{k}`");
        }
        g.set_last_pos(Point::new_scale(0., 0.));
        let gcode = g.extrude_path(&square_path(role), "perimeter", -1.);
        assert!(gcode.contains(expected), "{keys:?} / {role:?}: {gcode}");
    }
}

// `gcode_comments = false` is not exercised here: `GCodeWriter::full_gcode_comment`
// is a process-wide static upstream and a process-wide atomic in the port, so a
// test that flipped it would race every other test in this binary. The
// suppression itself is covered at the formatter level, by
// `gcode_writer::tests::emit_comment_is_suppressed_when_comments_are_off`.

#[test]
fn the_origin_shifts_the_emitted_coordinates() {
    let mut g = generator();
    g.set_origin(crate::point::Vec2d::new(100., 200.));
    g.set_last_pos(Point::new_scale(0., 0.));
    let path = square_path(ExtrusionRole::Perimeter);
    let gcode = g.extrude_path(&path, "perimeter", -1.);
    assert!(gcode.contains("G1 X110 Y200 E2.0787"), "{gcode}");
}

/// `GCode::point_to_gcode` subtracts the active extruder's `extruder_offset`
/// and `gcode_to_point` adds it back (GCode.cpp:7419-7433). The P1S profile's
/// `extruder_offset = 0x2` is what puts every BBL oracle file 2 mm lower in Y
/// than the plate position OrcaSlicer arranged the part at.
#[test]
fn point_to_gcode_subtracts_the_extruder_offset() {
    use crate::point::Vec2d;
    let mut g = generator();
    assert!(g
        .config
        .set_option("extruder_offset", ConfigOption::points(vec![Vec2d::new(0., 2.)])));
    g.set_origin(Vec2d::new(128., 128.));
    let p = g.point_to_gcode(Point::new_scale(1., 1.));
    assert!((p.x - 129.).abs() < 1e-9 && (p.y - 127.).abs() < 1e-9, "{p:?}");
    assert_eq!(g.gcode_to_point(p), Point::new_scale(1., 1.));

    g.set_last_pos(Point::new_scale(0., 0.));
    let path = square_path(ExtrusionRole::Perimeter);
    let gcode = g.extrude_path(&path, "perimeter", -1.);
    assert!(gcode.contains("G1 X138 Y126 E"), "{gcode}");
}

#[test]
fn set_origin_translates_the_stored_last_pos_and_wipe_path() {
    let mut g = generator();
    g.set_last_pos(Point::new_scale(10., 10.));
    g.wipe.path = Polyline {
        fitting_result: Vec::new(),
        points: vec![Point::new_scale(10., 10.), Point::new_scale(20., 10.)],
    };
    g.set_origin(crate::point::Vec2d::new(5., 0.));
    // The origin moved right by 5, so print coordinates move left by 5.
    assert_eq!(g.last_pos(), Point::new_scale(5., 10.));
    assert_eq!(g.wipe.path.points[0], Point::new_scale(5., 10.));
}

#[test]
fn extrude_loop_closes_the_loop() {
    let mut g = generator();
    g.set_last_pos(Point::new_scale(0., 0.));
    let mut l = ExtrusionLoop::new(crate::extrusion_entity::ExtrusionLoopRole::Default);
    l.paths.push(square_path(ExtrusionRole::ExternalPerimeter));
    let gcode = g.extrude_loop(&l, "perimeter", -1.);
    assert!(gcode.contains(";TYPE:Outer wall"), "{gcode}");
    assert!(gcode.contains("G1 X10 Y0 E"), "{gcode}");
}

#[test]
fn extrude_multi_path_emits_every_path() {
    let mut g = generator();
    g.set_last_pos(Point::new_scale(0., 0.));
    let mut m = ExtrusionMultiPath::new();
    m.paths.push(square_path(ExtrusionRole::Perimeter));
    m.paths.push(square_path(ExtrusionRole::Perimeter));
    let gcode = g.extrude_multi_path(&m, "perimeter", -1.);
    assert_eq!(gcode.matches("G1 X10 Y0 E").count(), 2, "{gcode}");
}

/// The round trip that closes the loop between the two halves of the port:
/// emit G-code, feed the string straight into the already-ported
/// `GCodeProcessor`, and check that it parses into a sane result.
#[test]
fn round_trip_through_the_gcode_processor() {
    let mut g = generator();
    // Pair the two halves on the same reserved-tag table: the processor
    // defaults to the BBL one.
    g.set_is_bbl_printer(true);

    // A three layer print of the same square, emitted the way `process_layer`
    // does: a layer change tag, a Z move, then the extrusion.
    let mut gcode = String::new();
    gcode.push_str("; generated by OrcaSlicer\n\n");
    gcode.push_str(&g.preamble());
    let layer_count = 3usize;
    g.set_layer_count(layer_count as u32);
    for i in 0..layer_count {
        let print_z = 0.2 * (i as f64 + 1.);
        gcode.push_str(&format!(";{}\n", g.layer_change_tag()));
        gcode.push_str(&g.change_layer(print_z));
        gcode.push_str(&g.writer.travel_to_z(print_z, "", false));
        // `_extrude` emits the travel to the path start itself, as long as the
        // nozzle is not already there. Real G-code always opens with a travel,
        // and `GCodeProcessor::update_seams_detector` relies on that: it reads
        // `result.moves.last()` unconditionally, so a file whose first recorded
        // move is an extrusion panics there.
        g.set_last_pos(Point::new_scale(50., 50.));
        let path = square_path(ExtrusionRole::ExternalPerimeter);
        gcode.push_str(&g.extrude_path(&path, "perimeter", -1.));
    }
    gcode.push_str(&g.writer.postamble());

    let mut processor = GCodeProcessor::new();
    processor.detect_layer_based_on_tag(true);
    // The streaming interface: `initialize` seeds the dummy first move that
    // `update_seams_detector` reads back, so it has to run before the buffer.
    processor.initialize("round_trip.gcode");
    processor.process_buffer(&gcode);
    processor.finalize();
    let result = processor.result();

    // It parsed into motion.
    assert!(
        result.moves.len() > 12,
        "expected at least the 12 extrusion moves, got {}",
        result.moves.len()
    );
    // The layer count we emitted comes back. `finalize()` turns each move's
    // layer id into a per-layer time, so the layer count is the length of
    // `layers_times`.
    let stats = &result.print_statistics;
    assert_eq!(
        stats.modes[0].layers_times.len(),
        layer_count,
        "the processor should see {layer_count} layers"
    );

    // A sane time.
    let time = stats.modes[0].time;
    assert!(time > 0.0 && time < 3600.0, "estimated time out of range: {time}");

    // 3 layers * 4 sides * 10 mm at e_per_mm = 0.20787 -> ~24.94 mm of filament,
    // which the processor sees as the sum of the positive per-move E deltas.
    let used: f64 = result
        .moves
        .iter()
        .map(|m| f64::from(m.delta_extruder).max(0.))
        .sum();
    assert!((used - 24.94).abs() < 0.5, "filament used out of range: {used}");
}

/// The header and footer this port emits are the shape the processor's own
/// reserved tags describe, so they survive a round trip unchanged.
#[test]
fn footer_reports_filament_and_a_time_placeholder() {
    let mut g = generator();
    g.set_last_pos(Point::new_scale(0., 0.));
    let path = square_path(ExtrusionRole::ExternalPerimeter);
    let _ = g.extrude_path(&path, "perimeter", -1.);

    let mut used_mm = 0.0;
    for e in g.writer.extruders() {
        used_mm += e.used_filament();
    }
    assert!(
        (used_mm - 8.31479).abs() < 1e-3,
        "the writer tracked {used_mm} mm of filament"
    );
}

#[test]
fn append_full_config_uses_orcas_banned_keys_and_skips_nil() {
    use crate::config::ConfigOption;
    use crate::print_config::DynamicPrintConfig;
    let mut cfg = DynamicPrintConfig::full_print_config();
    cfg.set_key_value("printer_model", ConfigOption::String("Bambu Lab P1S".into()));
    cfg.set_key_value("print_host", ConfigOption::String("secret".into()));
    cfg.set_key_value("filament_colour", ConfigOption::Strings(vec!["#26A69A".into()]));
    cfg.set_key_value("extruder_colour", ConfigOption::Strings(vec!["#018001".into()]));
    cfg.set_key_value("wipe_tower_x", ConfigOption::floats(vec![165.0]));
    let mut print = Print::new();
    print.apply(&crate::model::Model::new(), cfg);
    let mut out = String::new();
    append_full_config(&print, &mut out);
    assert!(out.contains("; printer_model = Bambu Lab P1S\n"));
    assert!(!out.contains("; print_host ="));
    assert!(!out.contains("; compatible_printers ="));
    // The all-nil filament override is omitted, not printed as `nil`.
    assert!(!out.contains("; filament_retraction_length ="));
    assert!(out.contains("; extruder_colour = #26A69A\n"));
    assert!(out.contains("; wipe_tower_x = 165.000\n; wipe_tower_x = 165\n"));
}

/// The "SoftFever: write compatiple info" trailer `_do_export` appends inside
/// the `CONFIG_BLOCK` after `append_full_config`: two lines for a Bambu Lab
/// printer (GCode.cpp:2371-2376), and four for every other one, interleaved in
/// this order (GCode.cpp:3182-3187).
///
/// The shapes asserted here are the ones the 2.3.2 oracles carry verbatim.
/// `M1_F1_calibration_cube_20mm_PLA_15m24s.gcode` ends its block with
/// `first_layer_bed_temperature` then `first_layer_temperature`;
/// `M1_P4_calibration_cube_20mm_PLA_23m34s.gcode` ends its with
/// `first_layer_bed_temperature`, `bed_shape`, `first_layer_temperature`,
/// `first_layer_height`, the last to three decimals.
///
/// The temperatures are read at filament **0**, not at the initial filament,
/// and the bed one through `curr_bed_type`'s first-layer key. Both fixtures
/// leave `curr_bed_type` at its `Cool Plate` default, so the bed line is the
/// filament chain's `cool_plate_temp_initial_layer`: 60 in
/// `creality_filament/fdm_filament_pla.json`, 35 in
/// `filament/fdm_filament_pla.json`. Reading `hot_plate_temp_initial_layer`
/// instead would give 60 and 55.
#[test]
fn the_config_block_trailer_follows_the_printer_kind() {
    use end_to_end::{ender3_s1_config, export, p1s_config};
    let non_bbl = export(ender3_s1_config());
    let printable_area = ender3_s1_config()
        .opt_serialize("printable_area")
        .expect("printable_area");
    assert_eq!(
        config_block_tail(&non_bbl, 4),
        vec![
            "; first_layer_bed_temperature = 60".to_string(),
            format!("; bed_shape = {printable_area}"),
            "; first_layer_temperature = 220".to_string(),
            "; first_layer_height = 0.200".to_string(),
        ],
        "the non-BBL trailer"
    );

    let bbl = export(p1s_config());
    assert_eq!(
        config_block_tail(&bbl, 2),
        vec![
            "; first_layer_bed_temperature = 35".to_string(),
            "; first_layer_temperature = 220".to_string(),
        ],
        "the BBL trailer"
    );
    // A Bambu Lab printer gets neither of the two extra lines.
    assert!(!bbl.contains("; bed_shape ="), "BBL wrote bed_shape");
    assert!(
        !bbl.contains("; first_layer_height ="),
        "BBL wrote first_layer_height"
    );
}

/// The last `n` lines of `gcode`'s config block, in file order.
fn config_block_tail(gcode: &str, n: usize) -> Vec<String> {
    let block = gcode.split_once("; CONFIG_BLOCK_END").expect("a config block").0;
    let mut tail: Vec<String> = block
        .trim_end()
        .lines()
        .rev()
        .take(n)
        .map(str::to_string)
        .collect();
    tail.reverse();
    tail
}

/// `scarf_joint_speed` is a minimum, not an override: it caps the ramp against
/// the wall speed it is a percentage of, and can never make the ramp faster.
///
/// Tested here rather than on the wire because the cooling buffer rewrites
/// feedrates downstream of `_extrude`, so the emitted `F` is not this number.
#[test]
fn scarf_joint_speed_caps_the_ramp_but_never_raises_it() {
    use crate::config::FloatOrPercent;

    let mut g = generator();
    let outer = square_path(ExtrusionRole::ExternalPerimeter);
    let inner = square_path(ExtrusionRole::Perimeter);

    // The shipped default is 100%, which is a no-op against either wall speed.
    assert_eq!(
        g.speed_for_sloped(&outer, true),
        g.speed_for_sloped(&outer, false)
    );
    assert_eq!(
        g.speed_for_sloped(&inner, true),
        g.speed_for_sloped(&inner, false)
    );
    assert_eq!(g.speed_for_sloped(&outer, false), 30.);
    assert_eq!(g.speed_for_sloped(&inner, false), 60.);

    // 50%: each wall's ramp is halved against *its own* speed, and a flat path
    // is untouched.
    assert!(g.config.set_option(
        "scarf_joint_speed",
        ConfigOption::FloatOrPercent(FloatOrPercent::new(50., true))
    ));
    assert_eq!(g.speed_for_sloped(&outer, true), 15.);
    assert_eq!(g.speed_for_sloped(&inner, true), 30.);
    assert_eq!(g.speed_for_sloped(&outer, false), 30.);

    // 200%: the `min` holds, so the ramp still runs at the wall speed.
    assert!(g.config.set_option(
        "scarf_joint_speed",
        ConfigOption::FloatOrPercent(FloatOrPercent::new(200., true))
    ));
    assert_eq!(g.speed_for_sloped(&outer, true), 30.);
    assert_eq!(g.speed_for_sloped(&inner, true), 60.);

    // An absolute value below both wall speeds binds on both.
    assert!(g.config.set_option(
        "scarf_joint_speed",
        ConfigOption::FloatOrPercent(FloatOrPercent::new(10., false))
    ));
    assert_eq!(g.speed_for_sloped(&outer, true), 10.);
    assert_eq!(g.speed_for_sloped(&inner, true), 10.);

    // A role with no scarf arm upstream keeps its plain role speed.
    let infill = square_path(ExtrusionRole::InternalInfill);
    assert_eq!(
        g.speed_for_sloped(&infill, true),
        g.speed_for_sloped(&infill, false)
    );
}

/// `skirt_speed` overrides the feedrate the rest of the ladder chose, and it is
/// applied *after* the first-layer override -- which is the only reason it does
/// anything at all, since the skirt is a first-layer extrusion.
#[test]
fn skirt_speed_overrides_the_initial_layer_speed() {
    let mut g = generator();
    assert!(g
        .config
        .set_option("initial_layer_speed", ConfigOption::Float(25.)));
    let skirt = square_path(ExtrusionRole::Skirt);
    let wall = square_path(ExtrusionRole::Perimeter);

    // Off (0) the skirt falls through to the inner-wall speed the role ladder
    // gives every role it does not name.
    assert!(g.config.set_option("skirt_speed", ConfigOption::Float(0.)));
    assert_eq!(g.speed_for(&skirt), 60.);

    // Set, it wins outright -- above and below the speed it replaces.
    assert!(g.config.set_option("skirt_speed", ConfigOption::Float(45.)));
    assert_eq!(g.speed_for(&skirt), 45.);
    assert!(g.config.set_option("skirt_speed", ConfigOption::Float(12.)));
    assert_eq!(g.speed_for(&skirt), 12.);
    // ... and only for the skirt.
    assert_eq!(g.speed_for(&wall), 60.);

    // On the first layer `initial_layer_speed` has already overridden the role
    // speed; `skirt_speed` still takes it back off again.
    g.writer.set_is_first_layer(true);
    g.layer_index = 0; // `on_first_layer()` is `layer_index == 0`.
    assert_eq!(
        g.speed_for(&wall),
        25.,
        "the first-layer override should bind here"
    );
    assert_eq!(g.speed_for(&skirt), 12.);
}

/// The G-code one path emits with the cooling markers on, for a given
/// `enable_overhang_bridge_fan` / `overhang_fan_threshold` pair.
fn fan_marker_gcode(role: ExtrusionRole, enabled: bool, threshold: i32) -> String {
    let mut g = generator();
    g.enable_cooling_markers = true;
    assert!(g.config.set_option(
        "enable_overhang_bridge_fan",
        ConfigOption::bools(vec![u8::from(enabled)])
    ));
    assert!(g
        .config
        .set_option("overhang_fan_threshold", ConfigOption::ints(vec![threshold])));
    g.set_last_pos(Point::new_scale(0., 0.));
    g.extrude_path(&square_path(role), "perimeter", -1.)
}

/// `enable_overhang_bridge_fan` gates the marker the cooling buffer turns into
/// the overhang `M106`, and `overhang_fan_threshold` decides which roles get it.
///
/// `Overhang_threshold_none` (0) is the special one: it does not mean "never",
/// it means "no overlap test -- run the fan over every external perimeter".
#[test]
fn the_overhang_fan_markers_follow_their_two_options() {
    // A genuine overhang perimeter is unconditional, at any threshold ...
    for threshold in 0..=5 {
        assert!(
            fan_marker_gcode(ExtrusionRole::OverhangPerimeter, true, threshold)
                .contains(";_OVERHANG_FAN_START"),
            "threshold {threshold} dropped the marker on an overhang perimeter"
        );
    }
    // ... but only while the option is on.
    assert!(!fan_marker_gcode(ExtrusionRole::OverhangPerimeter, false, 0).contains("_FAN_START"));

    // A plain external perimeter gets it only at `Overhang_threshold_none`.
    assert!(fan_marker_gcode(ExtrusionRole::ExternalPerimeter, true, 0).contains(";_OVERHANG_FAN_START"));
    for threshold in 1..=5 {
        assert!(
            !fan_marker_gcode(ExtrusionRole::ExternalPerimeter, true, threshold)
                .contains(";_OVERHANG_FAN_START"),
            "threshold {threshold} put an overhang marker on a flat external perimeter"
        );
    }
    // An inner wall never gets it.
    assert!(!fan_marker_gcode(ExtrusionRole::Perimeter, true, 0).contains(";_OVERHANG_FAN_START"));

    // An internal bridge gets its own marker instead, on the same gate.
    assert!(fan_marker_gcode(ExtrusionRole::InternalBridgeInfill, true, 3)
        .contains(";_INTERNAL_BRIDGE_FAN_START"));
    assert!(!fan_marker_gcode(ExtrusionRole::InternalBridgeInfill, false, 3).contains("_FAN_START"));
}

/// `enable_pressure_advance` / `pressure_advance` reach the emitted G-code
/// through `set_extruder`'s single-extruder branch -- the branch every print
/// this generator drives takes.
fn pressure_advance_gcode(enable: bool, pa: f64) -> String {
    let mut pc = PrintConfig::defaults();
    for (k, v) in [
        (
            "gcode_flavor",
            ConfigOption::enum_value(crate::print_config::GCodeFlavor::MarlinLegacy),
        ),
        (
            "enable_pressure_advance",
            ConfigOption::bools(vec![u8::from(enable)]),
        ),
        ("pressure_advance", ConfigOption::floats(vec![pa])),
    ] {
        assert!(pc.set_option(k, v), "`{k}` is not a PrintConfig key");
    }
    let mut g = GCodeGenerator::new();
    g.apply_print_config(&pc);
    g.set_extruders(&[0]);
    g.set_extruder(0, 0.)
}

#[test]
fn pressure_advance_is_emitted_only_when_the_filament_enables_it() {
    let off = pressure_advance_gcode(false, 0.042);
    assert!(
        !off.contains("M900"),
        "a disabled pressure advance must not reach the G-code: {off:?}"
    );

    let on = pressure_advance_gcode(true, 0.042);
    assert!(on.contains("M900 K0.042"), "{on:?}");

    // The value really is the option's, not a constant.
    assert!(pressure_advance_gcode(true, 0.1).contains("M900 K0.1"));
}

#[test]
fn clip_end_shortens_the_tail_of_a_path_list() {
    let mut paths = vec![square_path(ExtrusionRole::Perimeter)];
    let before = paths[0].polyline.length();
    super::clip_end(&mut paths, crate::libslic3r::scaled(1.0));
    let after = paths[0].polyline.length();
    assert!(
        (before - after - crate::libslic3r::scaled(1.0) as f64).abs() < 100.0,
        "before {before} after {after}"
    );
}

/// End-to-end tests: the 20 mm calibration cube, sliced with a real vendor
/// profile trio and exported through [`super::GCodeGenerator::export_to_string`].
///
/// These are the regression tests for the three export defects measured in
/// `docs/ACCURACY.md`: no Z motion at all, custom G-code templates that cannot
/// render, and perimeter loops emitted unclosed.
#[cfg(test)]
mod end_to_end {
    use std::path::{Path, PathBuf};

    use crate::config::ForwardCompatibilitySubstitutionRule;
    use crate::gcode::export::GCodeGenerator;
    use crate::gcode::gcode_processor::GCodeProcessor;
    use crate::model::{LoadStrategy, Model};
    use crate::print::Print;
    use crate::print_config::{ConfigBase, DynamicPrintConfig};

    pub(super) fn fixture_dir() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures/accuracy_validation")
    }

    /// Load a profile and every profile it `inherits` from, parent first, so a
    /// child key overrides its parent's.
    pub(super) fn load_profile_chain(into: &mut DynamicPrintConfig, dir: &Path, stem: &str) {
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

    /// The Creality Ender 3 S1 machine / process / filament trio.
    pub(super) fn ender3_s1_config() -> DynamicPrintConfig {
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
        config
    }

    /// The Bambu Lab P1S trio, whose `machine_start_gcode` is the 6.5 kB
    /// template that exercises most of the placeholder variables.
    pub(super) fn p1s_config() -> DynamicPrintConfig {
        let root = fixture_dir().join("profiles");
        let mut config = DynamicPrintConfig::full_print_config();
        load_profile_chain(&mut config, &root.join("machine"), "Bambu_Lab_P1S_0.4_nozzle");
        load_profile_chain(&mut config, &root.join("process"), "0.20mm_Standard_BBL_X1C");
        load_profile_chain(&mut config, &root.join("filament"), "Generic_PLA");
        config
    }

    pub(super) fn calibration_cube_model() -> Model {
        let path = fixture_dir().join("M1_calibration_cube_20mm.stl");
        let mut model = Model::read_from_file(&path, None, None, LoadStrategy::add_default_instances())
            .unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        if model.objects[0].instances.is_empty() {
            model.objects[0].add_instance();
        }
        model.objects[0].ensure_on_bed(false);
        model
    }

    /// Slice the cube with `config` and export it, unmodified: the vendor
    /// templates are left exactly as the profile ships them.
    pub(super) fn export(config: DynamicPrintConfig) -> String {
        let model = calibration_cube_model();
        let mut print = Print::new();
        // As the pipeline does (OrcaSlicer.cpp:5889-5904): the P1S trio is a
        // Bambu Lab printer, the Ender-3 S1 one is not.
        let is_bbl = crate::pipeline::is_bbl_vendor_preset(&config, std::path::Path::new(""));
        print.apply(&model, config);
        print.set_bbl_printer(is_bbl);
        let err = print.validate(None);
        assert!(err.is_empty(), "validate: {}", err.string);
        print.process().expect("process");
        let mut g = GCodeGenerator::new();
        g.export_to_string(&print).expect("export_to_string")
    }

    /// `_print_first_layer_extruder_temperatures` (GCode.cpp:3920-3952) on a
    /// profile whose `machine_start_gcode` sets no nozzle temperature of its
    /// own, which is the only case in which it emits anything.
    ///
    /// Before it was ported, a whole class of third-party profiles got **no
    /// first-layer nozzle temperature at all**. Both call sites are needed: the
    /// one before the custom start G-code with `wait = false`
    /// (GCode.cpp:3044) and the BBL-only one after it with `wait = true`
    /// (GCode.cpp:3098-3100).
    ///
    /// The two expected lines are the installed OrcaSlicer 2.3.2's own, from a
    /// `tools/orca_oracle.py` run over this same fixture trio with
    /// `--set 'machine:machine_start_gcode=G28 ; home'`: it writes `M190 S55`,
    /// then `M104 S220 ; set nozzle temperature` before `; FEATURE: Custom`, and
    /// `M109 S220 ; set nozzle temperature and wait for it to be reached` after
    /// `;VT0`.
    #[test]
    fn a_start_gcode_without_a_nozzle_temperature_still_heats_the_nozzle() {
        const M104: &str = "M104 S220 ; set nozzle temperature";
        const M109: &str = "M109 S220 ; set nozzle temperature and wait for it to be reached";

        let mut config = p1s_config();
        config.set_key_value(
            "machine_start_gcode",
            crate::config::ConfigOption::String("G28 ; home".into()),
        );
        let gcode = export(config);

        let m104 = gcode
            .lines()
            .position(|l| l.trim() == M104)
            .expect("the first-layer M104 must be emitted before the custom start G-code");
        let feature_custom = gcode
            .lines()
            .position(|l| l.trim() == "; FEATURE: Custom")
            .expect("; FEATURE: Custom");
        let vt0 = gcode.lines().position(|l| l.trim() == ";VT0").expect(";VT0");
        let m109 = gcode
            .lines()
            .position(|l| l.trim() == M109)
            .expect("the BBL second call must emit the waiting M109 after the filament start G-code");

        assert!(
            m104 < feature_custom,
            "M104 at {m104}, ; FEATURE: Custom at {feature_custom}"
        );
        assert!(vt0 < m109, ";VT0 at {vt0}, M109 at {m109}");

        // And the profile as it ships, whose start G-code does set the nozzle:
        // neither line is written, because `custom_gcode_sets_temperature`
        // takes the first arm, whose G-code is thrown away.
        let shipped = export(p1s_config());
        assert!(
            !shipped.lines().any(|l| l.trim() == M104),
            "the shipped profile sets its own nozzle temperature, so nothing is added"
        );
        assert!(
            !shipped.lines().any(|l| l.trim() == M109),
            "the shipped profile sets its own nozzle temperature, so nothing is added"
        );
    }

    /// `GCode::travel_to`'s short-hop-onto-an-external-perimeter branch
    /// (GCode.cpp:7042-7058): the acceleration the hop sets is the outer wall's,
    /// not the travel one, so the `M204` lands *before* the travel and
    /// `_extrude`'s own `set_print_acceleration` has nothing left to say.
    ///
    /// The oracle's own order, from
    /// `M1_P1_calibration_cube_20mm_PLA_15m26s.gcode`:
    ///
    /// ```text
    /// G1 X137.355 Y135.315 E.61932      <- end of the inner wall
    /// M204 S5000
    /// G1 X137.79 Y135.79 F30000         <- the hop
    /// ; FEATURE: Outer wall
    /// ```
    ///
    /// Without the branch the `M204 S5000` sat one line *after* the hop, which
    /// is what this port emitted on all 56 corpus cases. The shipped profile's
    /// `default_acceleration` and `travel_acceleration` are both 10000, so the
    /// number of `M204` lines does not change -- only where they sit -- which is
    /// why a count assertion would not have caught it.
    #[test]
    fn a_short_hop_onto_an_outer_wall_sets_the_wall_acceleration_before_the_hop() {
        let gcode = export(p1s_config());
        let lines: Vec<&str> = gcode.lines().map(str::trim).collect();

        let mut checked = 0usize;
        let mut layer = 0usize;
        for (i, l) in lines.iter().enumerate() {
            if *l == "; CHANGE_LAYER" {
                layer += 1;
                continue;
            }
            // The first layer takes `initial_layer_acceleration` in both arms,
            // so there is nothing to tell apart there.
            if *l != "; FEATURE: Outer wall" || i < 3 || layer < 2 {
                continue;
            }
            // Only the walls a travel leads straight into.
            if !(lines[i - 1].starts_with("G1 ") && lines[i - 1].contains("F30000")) {
                continue;
            }
            assert!(
                lines[i - 2].starts_with("M204 S"),
                "the wall's acceleration must precede the hop, not follow it; got\n  {:?}\n  {:?}\n  {:?}",
                lines[i - 2],
                lines[i - 1],
                lines[i]
            );
            assert_eq!(
                lines[i - 2],
                "M204 S5000",
                "the figure is `outer_wall_acceleration`, not `travel_acceleration`"
            );
            checked += 1;
        }
        assert!(
            checked > 50,
            "only {checked} outer-wall hops found; the fixture should have about one per layer"
        );
    }

    /// Walk the motion commands, tracking Z, and report the Z each *extruding*
    /// move was laid down at, in order. Z-hop lifts and their restores are
    /// travel moves, so they never appear here.
    fn extrusion_zs(gcode: &str) -> Vec<f64> {
        let mut z = 0.0f64;
        let mut out = Vec::new();
        for line in gcode.lines() {
            let line = line.trim_start();
            if !(line.starts_with("G1 ") || line.starts_with("G0 ")) {
                continue;
            }
            let mut extruding = false;
            for word in line.split(';').next().unwrap_or("").split_whitespace() {
                if let Some(v) = word.strip_prefix('Z') {
                    if let Ok(parsed) = v.parse::<f64>() {
                        z = parsed;
                    }
                } else if let Some(v) = word.strip_prefix('E') {
                    // Relative E: a positive value extrudes, a negative one is a
                    // retraction.
                    extruding = v.parse::<f64>().map(|e| e > 0.).unwrap_or(false);
                }
            }
            if extruding {
                out.push(z);
            }
        }
        out
    }

    /// How many `G0`/`G1` lines carry an explicit Z word.
    fn z_move_count(gcode: &str) -> usize {
        gcode
            .lines()
            .map(str::trim_start)
            .filter(|l| l.starts_with("G1 ") || l.starts_with("G0 "))
            .filter(|l| {
                l.split(';')
                    .next()
                    .unwrap_or("")
                    .split_whitespace()
                    .any(|w| w.starts_with('Z'))
            })
            .count()
    }

    /// Defect 1: every export used to contain zero Z moves, so the whole print
    /// sat at Z = 0 and the processor saw one layer instead of N.
    #[test]
    fn the_z_ladder_rises_once_per_layer() {
        let gcode = export(ender3_s1_config());

        // The `;Z:` tags say how many layers the generator believes it emitted.
        let tagged_layers = gcode.lines().filter(|l| l.starts_with(";Z:")).count();
        assert_eq!(tagged_layers, 100, "a 20 mm cube at 0.2 mm is 100 layers");

        assert!(
            z_move_count(&gcode) >= 100,
            "only {} Z moves for 100 layers",
            z_move_count(&gcode)
        );

        // The ladder: the Z of every extruding move, deduplicated in order.
        // The vendor start G-code lays a prime line of its own at its own Z, so
        // the ladder is read from the first layer change onwards.
        let body = &gcode[gcode.find(";LAYER_CHANGE").expect("a layer change tag")..];
        let mut ladder: Vec<f64> = Vec::new();
        for z in extrusion_zs(body) {
            if ladder.last().map(|l: &f64| (l - z).abs() > 1e-9).unwrap_or(true) {
                ladder.push(z);
            }
        }
        assert_eq!(
            ladder.len(),
            100,
            "expected one Z step per layer, got {:?}",
            &ladder[..ladder.len().min(8)]
        );
        // First layer height 0.2, then 0.2 per layer up to the 20 mm top.
        assert!((ladder[0] - 0.2).abs() < 1e-6, "first layer Z is {}", ladder[0]);
        assert!((ladder[99] - 20.0).abs() < 1e-6, "top layer Z is {}", ladder[99]);
        for w in ladder.windows(2) {
            assert!(w[1] > w[0], "the Z ladder must rise monotonically: {w:?}");
        }
    }

    /// The other half of defect 1: with no Z motion the processor's
    /// `layers_times` collapsed to a single entry, which made every print-time
    /// comparison meaningless.
    #[test]
    fn the_gcode_processor_reads_back_one_hundred_layers() {
        let gcode = export(ender3_s1_config());
        let mut processor = GCodeProcessor::new();
        // The Ender 3 S1 is not a BBL machine, so it gets the compatible
        // reserved-tag table. `append_full_config` drops `printer_model` (as
        // upstream does), so the processor cannot infer this from the file.
        processor.is_bbl_printer = false;
        processor.initialize("cube.gcode");
        processor.process_buffer(&gcode);
        processor.finalize();
        let result = processor.result();
        let layers = result.print_statistics.modes[0].layers_times.len();
        assert_eq!(layers, 100, "the processor saw {layers} layers");
        // The layer times are real: a 20 mm cube does not print in zero seconds.
        assert!(
            result.print_statistics.modes[0].time > 60.0,
            "estimated time {}",
            result.print_statistics.modes[0].time
        );
    }

    /// Defect 2: the vendor `machine_start_gcode` / `machine_end_gcode` /
    /// `layer_change_gcode` templates reference variables that
    /// `GCode::_do_export` computes. Missing any one of them made
    /// `placeholder_parser_process` fail, and `check_placeholder_parser_failed`
    /// then aborted the whole export -- which is why the accuracy harness had
    /// to blank the templates to measure anything at all.
    #[test]
    fn every_fixture_profile_renders_its_custom_gcode() {
        for (name, config) in [
            ("Creality Ender 3 S1", ender3_s1_config()),
            ("Bambu Lab P1S", p1s_config()),
        ] {
            // `export` panics on a placeholder failure, because
            // `export_to_string` reports one as an error.
            let gcode = export(config);

            // Nothing was swallowed into an error comment either.
            assert!(
                !gcode.contains("Failed processing the custom G-code template"),
                "{name}: the export carries a template failure comment"
            );
            // No template markers survived into the output.
            let body: String = gcode
                .lines()
                .take_while(|l| !l.starts_with("; CONFIG_BLOCK_START"))
                .collect::<Vec<_>>()
                .join(
                    "
",
                );
            assert!(
                !body.contains('{') && !body.contains('}'),
                "{name}: an unrendered placeholder survived"
            );
        }
    }

    /// The exported file opens with the *rendered* start G-code, not an empty
    /// block: the accuracy harness measured 20-31 mm of filament missing per
    /// case because the printer's prime line was never emitted.
    #[test]
    fn the_export_begins_with_the_rendered_start_gcode() {
        let gcode = export(ender3_s1_config());
        let head = &gcode[..gcode.find(";LAYER_CHANGE").expect("a layer change tag")];

        // Verbatim lines of `fdm_machine_common.json`'s `machine_start_gcode`.
        for line in ["G28 ; home all axis", "G1 Y140 E10 F1500 ; prime the nozzle"] {
            assert!(
                head.contains(line),
                "the start G-code is missing `{line}`:
{head}"
            );
        }
        // And the variables it interpolates came out as numbers.
        assert!(head.contains("M140 S60 ; set final bed temp"), "{head}");
        assert!(head.contains("M104 S220 ; set final nozzle temp"), "{head}");

        // The prime line extrudes: 2 x 10 mm of filament that used to be lost.
        let primed: f64 = head
            .lines()
            .filter(|l| l.contains("prime the nozzle"))
            .filter_map(|l| {
                l.split_whitespace()
                    .find_map(|w| w.strip_prefix('E'))
                    .and_then(|v| v.parse::<f64>().ok())
            })
            .sum();
        assert!((primed - 20.0).abs() < 1e-9, "primed {primed} mm");
    }

    /// Defect 3: closed extrusion loops were emitted unclosed -- the run stopped
    /// short of its own start, 400/400 of them on the measured cases, which was
    /// the single biggest reason filament ran ~10% short.
    ///
    /// The cause was in [`super::super::GCodeGenerator::extrude_loop`]: `seam_gap`
    /// is a `FloatOrPercent` defaulting to `10%` *of the nozzle diameter*, and
    /// the port clipped the loop end by its raw `.value` -- 10 mm rather than
    /// 0.04 mm. Every loop therefore lost 10 mm off its tail.
    #[test]
    fn every_perimeter_loop_closes() {
        let gcode = export(ender3_s1_config());
        let body = &gcode[gcode.find(";LAYER_CHANGE").expect("a layer change tag")..];

        // Group the extruding moves into runs, split by travels.
        let mut runs: Vec<Vec<(f64, f64)>> = Vec::new();
        let mut current: Vec<(f64, f64)> = Vec::new();
        let (mut x, mut y) = (0.0f64, 0.0f64);
        let mut in_perimeter = false;
        for line in body.lines() {
            let trimmed = line.trim_start();
            if trimmed.starts_with(";TYPE:") {
                if !current.is_empty() {
                    runs.push(std::mem::take(&mut current));
                }
                in_perimeter = trimmed == ";TYPE:Inner wall" || trimmed == ";TYPE:Outer wall";
                continue;
            }
            if !(trimmed.starts_with("G1 ") || trimmed.starts_with("G0 ")) {
                continue;
            }
            let (mut nx, mut ny) = (x, y);
            let mut extruding = false;
            let mut has_xy = false;
            for word in trimmed.split(';').next().unwrap_or("").split_whitespace() {
                if let Some(v) = word.strip_prefix('X') {
                    if let Ok(p) = v.parse::<f64>() {
                        nx = p;
                        has_xy = true;
                    }
                } else if let Some(v) = word.strip_prefix('Y') {
                    if let Ok(p) = v.parse::<f64>() {
                        ny = p;
                        has_xy = true;
                    }
                } else if let Some(v) = word.strip_prefix('E') {
                    extruding = v.parse::<f64>().map(|e| e > 0.).unwrap_or(false);
                }
            }
            if extruding && has_xy && in_perimeter {
                if current.is_empty() {
                    current.push((x, y));
                }
                current.push((nx, ny));
            } else if !current.is_empty() {
                runs.push(std::mem::take(&mut current));
            }
            x = nx;
            y = ny;
        }
        if !current.is_empty() {
            runs.push(current);
        }

        assert!(runs.len() > 100, "only {} perimeter runs", runs.len());

        // The deliberate seam gap is `seam_gap` = 10% of the 0.4 mm nozzle, so
        // the last point should land within ~0.04 mm of the first, plus the
        // G-code's own 1 um coordinate resolution.
        let tolerance = 0.05;
        let mut open = 0usize;
        let mut worst = 0.0f64;
        for run in &runs {
            let a = run[0];
            let b = *run.last().unwrap();
            let d = ((a.0 - b.0).powi(2) + (a.1 - b.1).powi(2)).sqrt();
            worst = worst.max(d);
            if d > tolerance {
                open += 1;
            }
        }
        assert_eq!(
            open,
            0,
            "{open} of {} perimeter runs end away from their start (worst {worst:.4} mm)",
            runs.len()
        );
    }

    /// `need_insert_timelapse_gcode_for_traditional`'s v2.3.2 gate
    /// (GCode.cpp:4433): the mid-layer timelapse stop, and the retraction it
    /// carries, only happen on a Bambu Lab machine or on a printer that actually
    /// has a `time_lapse_gcode` template.
    ///
    /// The Ender 3 S1 is `printer_structure = i3` with no template, so at the old
    /// pin it took the "traditional" stop: one extra retract-wipe-lift per layer,
    /// between the walls and the infill, on travels far below its
    /// `retraction_minimum_travel = 2`. That was most of four of the five
    /// Creality cases' print-time residual, and their retraction counts now equal
    /// the ground truth's exactly (200 / 547 / 403 / 452, and 380 against 378 on
    /// `M2-P4`).
    #[test]
    fn a_non_bbl_printer_without_a_timelapse_template_does_not_stop_mid_layer() {
        let plain = retraction_count(&export(ender3_s1_config()));

        let mut with_template = ender3_s1_config();
        with_template.set_key_value(
            "time_lapse_gcode",
            crate::config::ConfigOption::String(
                "; a timelapse stop
"
                .to_string(),
            ),
        );
        let templated = retraction_count(&export(with_template));

        // `M1_P4_calibration_cube_20mm_PLA_23m34s.gcode` has exactly 200
        // retractions. So do we, now.
        assert_eq!(plain, 200, "the ground truth's retraction count");
        // Giving the same printer a template puts the stop back, so this pins the
        // new conjunct rather than just the number: the gate is the template, not
        // the printer structure.
        assert!(
            templated > plain,
            "a timelapse template restores the mid-layer stop: {plain} -> {templated}"
        );
    }

    /// `GCode::print_machine_envelope` (GCode.cpp:3808-3861), whose four lines
    /// are byte-for-byte what the five Creality `*-P4` ground-truth files open
    /// with, e.g. `M1_P4_calibration_cube_20mm_PLA_23m34s.gcode:96-99`.
    ///
    /// Both fixture printers are `gcode_flavor = marlin` with
    /// `emit_machine_limits_to_gcode` at its default, so all 56 corpus cases
    /// carry these four lines and all 56 were missing them.
    #[test]
    fn the_machine_envelope_is_emitted_for_marlin_only() {
        let marlin = export(ender3_s1_config());
        let head: Vec<&str> = marlin
            .lines()
            .filter(|l| l.starts_with("M20") || l.starts_with("M566"))
            .take(4)
            .collect();
        assert_eq!(
            head,
            vec![
                "M201 X500 Y500 Z100 E5000",
                "M203 X500 Y500 Z10 E60",
                "M204 P500 R1000 T500",
                "M205 X8.00 Y8.00 Z0.40 E5.00 ; sets the jerk limits, mm/sec",
            ]
        );
        // Marlin *legacy* writes `T` from `machine_max_acceleration_extruding`,
        // not from `_travel`, so `P` and `T` agree here (500 and 500) even though
        // the profile's travel limit is 5000. That is the flavour branch, and it
        // is what the oracle shows.
        assert!(
            !marlin.contains("M205 J"),
            "junction deviation is MarlinFirmware-only"
        );
        // It precedes the start G-code, as upstream's call site does.
        let envelope_at = marlin.find("M201 ").expect("M201");
        let role_tag_at = marlin.find(";TYPE:Custom").expect("the custom role tag");
        assert!(envelope_at < role_tag_at, "{envelope_at} < {role_tag_at}");

        // The P1S is the same flavour with different limits, and its four lines
        // are `M1_P1_calibration_cube_20mm_PLA_15m26s.gcode:613-616`.
        let bbl = export(p1s_config());
        let bbl_head: Vec<&str> = bbl
            .lines()
            .filter(|l| l.starts_with("M20") || l.starts_with("M566"))
            .take(4)
            .collect();
        assert_eq!(
            bbl_head,
            vec![
                "M201 X20000 Y20000 Z500 E5000",
                "M203 X500 Y500 Z20 E30",
                "M204 P20000 R5000 T20000",
                "M205 X9.00 Y9.00 Z3.00 E2.50 ; sets the jerk limits, mm/sec",
            ]
        );

        // `emit_machine_limits_to_gcode = 0` silences the whole block.
        let mut off = ender3_s1_config();
        off.set_key_value(
            "emit_machine_limits_to_gcode",
            crate::config::ConfigOption::Bool(false),
        );
        let silent = export(off);
        assert!(
            !silent
                .lines()
                .any(|l| l.starts_with("M201 ") || l.starts_with("M203 ")),
            "emit_machine_limits_to_gcode = 0 writes no envelope"
        );
    }

    /// `GCode::needs_retraction`: with `z_hop_types = Auto Lift` (`zhtAuto`) an
    /// ordinary travel takes `is_through_overhang(...) ? SpiralLift : LazyLift`,
    /// and only `change_layer` forces the spiral (GCode.cpp:5211 vs 6967/7001).
    ///
    /// `is_through_overhang` is not ported, so the non-overhang branch stands:
    /// the only spiral lifts in the file are the one per layer change. The
    /// generator used to route every retraction through the layer-change
    /// override, adding a full `G3` circle in front of each one.
    #[test]
    fn only_the_layer_change_spiral_lifts_under_auto_z_hop() {
        // The retraction count below reads the `; retract` comment, which the
        // writer emits only under `gcode_comments` (`full_gcode_comment`), as
        // upstream does.
        let mut config = p1s_config();
        config.set_key_value("gcode_comments", crate::config::ConfigOption::Bool(true));
        let gcode = export(config);
        // The reserved-tag table depends on `is_bbl_printer`, which a bare
        // `GCodeGenerator` does not infer, so accept either spelling.
        let layer_changes = gcode
            .lines()
            .filter(|l| l.starts_with(";LAYER_CHANGE") || l.starts_with("; CHANGE_LAYER"))
            .count();
        assert_eq!(layer_changes, 100, "a 20 mm cube at 0.2 mm is 100 layers");

        // Count only the body: the vendor start G-code has arcs of its own
        // (the P1S template emits 7, exactly as the oracle files do).
        let body = &gcode[gcode
            .find(";LAYER_CHANGE")
            .or_else(|| gcode.find("; CHANGE_LAYER"))
            .expect("a layer change tag")..];
        let spiral_lifts = body
            .lines()
            .map(str::trim_start)
            .filter(|l| l.starts_with("G2 ") || l.starts_with("G3 "))
            .count();
        // One per layer change except the first, which has nothing to lift
        // away from yet. OrcaSlicer's own M1-P1 ground truth has exactly the
        // same 99 arcs in its body.
        assert_eq!(
            spiral_lifts,
            layer_changes - 1,
            "expected one spiral lift per layer change after the first"
        );

        // And there are more retractions than layer changes, so the count above
        // is a real distinction and not a coincidence of the model.
        let retracts = body.lines().filter(|l| l.contains("; retract")).count();
        assert!(
            retracts > layer_changes,
            "{retracts} retractions for {layer_changes} layer changes"
        );
    }

    /// `DoExport::init_gcode_processor` (GCode.cpp:1975): the estimator has to
    /// be given the printer's `machine_max_*` envelope before it plans a single
    /// block, and the start G-code has to land in `prepare_time` so that the
    /// model time we report is comparable with OrcaSlicer's
    /// `model printing time`.
    #[test]
    fn the_estimator_is_given_the_machine_limits_and_bills_the_start_gcode_to_prepare() {
        let gcode = export(p1s_config());

        let mut unconfigured = GCodeProcessor::new();
        unconfigured.process_buffer(&gcode);
        unconfigured.finalize();
        let bare = unconfigured.result().print_statistics.modes[0].time;

        let mut configured = GCodeProcessor::new();
        crate::gcode::export::init_gcode_processor(&gcode, &mut configured);
        // `GCodeProcessor::s_IsBBLPrinter = print->is_BBL_printer()`: the P1S
        // export writes the Bambu Lab tag set, which the footer cannot say.
        configured.is_bbl_printer = true;
        configured.process_buffer(&gcode);
        configured.finalize();
        let stats = &configured.result().print_statistics.modes[0];

        assert!(
            (stats.time - bare).abs() > 1.0,
            "the machine limits made no difference: {bare} vs {}",
            stats.time
        );
        assert!(
            stats.prepare_time > 1.0,
            "the start G-code was not billed to the prepare stage ({} s)",
            stats.prepare_time
        );
        assert!(
            stats.time > stats.prepare_time,
            "model time must be positive: {} - {}",
            stats.time,
            stats.prepare_time
        );
    }

    /// Count the retraction commands: a `G1` that moves E backwards and nothing
    /// else. The un-retraction is a positive E of the same shape, and the wipe
    /// is a `G1` with X/Y on it, so neither is counted twice here.
    fn retraction_count(gcode: &str) -> usize {
        gcode
            .lines()
            .filter(|line| {
                let line = line.split(';').next().unwrap_or("").trim();
                line.starts_with("G1 ")
                    && !line.contains(" X")
                    && !line.contains(" Y")
                    && line
                        .split_whitespace()
                        .find_map(|w| w.strip_prefix('E'))
                        .and_then(|v| v.parse::<f64>().ok())
                        .is_some_and(|e| e < 0.)
            })
            .count()
    }

    /// `reduce_infill_retraction` -- `GCode::needs_retraction`'s third branch,
    /// by way of `RetractWhenCrossingPerimeters`.
    ///
    /// The option ships enabled in all 56 accuracy fixture profiles and was read
    /// by nothing, which put this port's retraction count around 42% above the
    /// oracle's across the corpus. The cube is the case where the answer is
    /// checkable to the command: OrcaSlicer 2.3.2's own
    /// `M1_P1_calibration_cube_20mm_PLA_15m26s.gcode` contains **201**
    /// retractions and so, now, does this.
    ///
    /// The control is the same slice with the option off. It must be higher --
    /// that is the whole claim -- and it is what makes the 201 mean something:
    /// a port that skipped retractions for an unrelated reason would match the
    /// oracle with the option off too.
    #[test]
    fn reduce_infill_retraction_skips_the_travels_that_stay_inside_the_part() {
        fn retractions(reduce: bool) -> usize {
            let mut config = p1s_config();
            config.set_key_value(
                "reduce_infill_retraction",
                crate::config::ConfigOption::Bool(reduce),
            );
            retraction_count(&export(config))
        }

        let on = retractions(true);
        let off = retractions(false);
        assert!(
            on < off,
            "reduce_infill_retraction changed nothing: {on} retractions with it on, {off} with it off"
        );
        assert_eq!(
            on, 201,
            "OrcaSlicer 2.3.2 emits 201 retractions on this model and profile;              this slice emits {on} (control, option off: {off})"
        );
    }
}

/// The spiral vase filter, end to end: the `P10` profile trio the accuracy
/// harness uses for `M8-P10` (`spiral_mode = 1`) against the vase cylinder it
/// was captured with.
#[cfg(test)]
mod spiral_vase_end_to_end {
    use std::path::PathBuf;

    use super::end_to_end::{fixture_dir, load_profile_chain};
    use crate::gcode::export::GCodeGenerator;
    use crate::model::{LoadStrategy, Model};
    use crate::print::Print;
    use crate::print_config::DynamicPrintConfig;

    fn acceptance_profile_dir() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/acceptance/profiles")
    }

    fn spiral_config() -> DynamicPrintConfig {
        let root = acceptance_profile_dir();
        let mut config = DynamicPrintConfig::full_print_config();
        load_profile_chain(&mut config, &root.join("machine"), "P1S_0.4_nozzle_QUO145");
        load_profile_chain(&mut config, &root.join("process"), "P10_Spiral_0.20mm");
        load_profile_chain(&mut config, &root.join("filament"), "Generic_PLA_QUO145");
        config
    }

    fn vase_cylinder() -> Model {
        let path = fixture_dir().join("M8_solid_vase_cylinder.stl");
        let mut model = Model::read_from_file(&path, None, None, LoadStrategy::add_default_instances())
            .unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        if model.objects[0].instances.is_empty() {
            model.objects[0].add_instance();
        }
        model.objects[0].ensure_on_bed(false);
        model
    }

    /// The XY length of every extruding move, in order, from the first layer
    /// change on.
    fn extruding_move_lengths(gcode: &str) -> Vec<f64> {
        let body = match gcode
            .find(";LAYER_CHANGE")
            .or_else(|| gcode.find("; CHANGE_LAYER"))
        {
            Some(i) => &gcode[i..],
            None => gcode,
        };
        let (mut x, mut y) = (f64::NAN, f64::NAN);
        let mut out = Vec::new();
        for line in body.lines() {
            let line = line.trim_start();
            if !(line.starts_with("G1 ") || line.starts_with("G0 ")) {
                continue;
            }
            let (mut nx, mut ny) = (x, y);
            let mut extruding = false;
            for word in line.split(';').next().unwrap_or("").split_whitespace() {
                if let Some(v) = word.strip_prefix('X') {
                    nx = v.parse::<f64>().unwrap_or(nx);
                } else if let Some(v) = word.strip_prefix('Y') {
                    ny = v.parse::<f64>().unwrap_or(ny);
                } else if let Some(v) = word.strip_prefix('E') {
                    extruding = v.parse::<f64>().map(|e| e > 0.).unwrap_or(false);
                }
            }
            if extruding && x.is_finite() && y.is_finite() {
                out.push(((nx - x).powi(2) + (ny - y).powi(2)).sqrt());
            }
            x = nx;
            y = ny;
        }
        out
    }

    /// The Z of every extruding move, in order, from the first layer change on.
    fn extruding_move_zs(gcode: &str) -> Vec<f64> {
        let body = match gcode
            .find(";LAYER_CHANGE")
            .or_else(|| gcode.find("; CHANGE_LAYER"))
        {
            Some(i) => &gcode[i..],
            None => gcode,
        };
        let mut z = 0.0f64;
        let mut out = Vec::new();
        for line in body.lines() {
            let line = line.trim_start();
            if !(line.starts_with("G1 ") || line.starts_with("G0 ")) {
                continue;
            }
            let mut extruding = false;
            let mut moved_xy = false;
            for word in line.split(';').next().unwrap_or("").split_whitespace() {
                if let Some(v) = word.strip_prefix('Z') {
                    if let Ok(parsed) = v.parse::<f64>() {
                        z = parsed;
                    }
                } else if let Some(v) = word.strip_prefix('E') {
                    extruding = v.parse::<f64>().map(|e| e > 0.).unwrap_or(false);
                } else if word.starts_with('X') || word.starts_with('Y') {
                    moved_xy = true;
                }
            }
            if extruding && moved_xy {
                out.push(z);
            }
        }
        out
    }

    /// Without the spiral vase filter the vase prints as a stack of flat loops:
    /// Z is constant across a whole layer and steps once per layer change. With
    /// it, Z rises on essentially every extruding move and never steps back.
    #[test]
    fn a_spiral_vase_profile_ramps_z_continuously() {
        let model = vase_cylinder();
        let mut print = Print::new();
        print.apply(&model, spiral_config());
        let err = print.validate(None);
        assert!(err.is_empty(), "validate: {}", err.string);
        print.process().expect("process");
        let mut g = GCodeGenerator::new();
        let gcode = g.export_to_string(&print).expect("export_to_string");

        let zs = extruding_move_zs(&gcode);
        assert!(zs.len() > 1000, "only {} extruding moves", zs.len());

        // Z never goes backwards over the spiralled body.
        for w in zs.windows(2) {
            assert!(w[1] >= w[0] - 1e-9, "Z stepped down from {} to {}", w[0], w[1]);
        }

        // No per-layer Z step: the ramp changes Z far more often than once per
        // layer. A flat-layer export has as many distinct Z values as layers.
        let layers = gcode
            .lines()
            .filter(|l| l.starts_with(";LAYER_CHANGE") || l.starts_with("; CHANGE_LAYER"))
            .count();
        assert!(layers > 100, "expected a tall vase, got {layers} layers");
        let mut changes = 0usize;
        for w in zs.windows(2) {
            if (w[1] - w[0]).abs() > 1e-9 {
                changes += 1;
            }
        }
        assert!(
            changes > 10 * layers,
            "Z changed {changes} times over {layers} layers -- that is a per-layer step, not a ramp"
        );

        // The filter must ramp the moves, not thin them out. The fixture's
        // 30 mm cylinder is discretised to ~1.9 mm segments and arc fitting is
        // off in spiral mode, so no extruding move can be long. A filter that
        // drops moves (for instance because its `GCodeReader` is in the wrong
        // E mode and so misreads which `G1`s extrude) leaves the survivors
        // spanning several segments each, and their unchanged `E` then
        // under-extrudes by the same factor.
        // Measured over the spiralled body only: the flat bottom shell below it
        // is solid infill, whose lines run the full 30 mm across the cylinder.
        let starts: Vec<usize> = gcode.match_indices(";LAYER_CHANGE").map(|(i, _)| i).collect();
        let body = &gcode[starts[6]..*starts.last().expect("layer changes")];
        let longest = extruding_move_lengths(body).into_iter().fold(0.0f64, f64::max);
        assert!(
            longest < 5.0,
            "longest extruding move is {longest:.2} mm; the filter is dropping points"
        );
    }
}

// ---------------------------------------------------------------------------
// the scarf joint seam, end to end
// ---------------------------------------------------------------------------

/// The `seam_slope_*` / `scarf_*` family, driven through the whole pipeline.
///
/// The 56 accuracy fixtures all ship `seam_slope_type = none`, so nothing in
/// that set exercises this. These tests turn it on by hand and check both
/// directions: that the feature does something, and that leaving it off changes
/// nothing at all.
mod scarf_seam {
    use super::end_to_end::{ender3_s1_config, export, fixture_dir};
    use crate::config::{ConfigOption, FloatOrPercent};
    use crate::model::{LoadStrategy, Model};
    use crate::print::Print;
    use crate::print_config::{DynamicPrintConfig, SeamPosition, SeamScarfType};

    /// One extruding move, as the tests below read it back off the wire.
    #[derive(Debug, Clone, Copy)]
    struct Move {
        z: f64,
        /// `true` when the move itself carried a `Z` word: a scarf ramp changes
        /// Z on every segment, so only a ramp produces `G1 X.. Y.. Z.. E..`.
        z_on_the_move: bool,
        e: f64,
    }

    /// Every extruding `G1` of the file, with the Z it was laid down at.
    fn extruding_moves(gcode: &str) -> Vec<Move> {
        let mut z = 0.0f64;
        let mut out = Vec::new();
        for line in gcode.lines() {
            let line = line.trim_start();
            if !(line.starts_with("G1 ") || line.starts_with("G0 ")) {
                continue;
            }
            let mut e = None;
            let mut z_here = false;
            for word in line.split(';').next().unwrap_or("").split_whitespace() {
                if let Some(v) = word.strip_prefix('Z') {
                    if let Ok(parsed) = v.parse::<f64>() {
                        z = parsed;
                        z_here = true;
                    }
                } else if let Some(v) = word.strip_prefix('E') {
                    e = v.parse::<f64>().ok();
                }
            }
            if let Some(e) = e {
                if e > 0. {
                    out.push(Move {
                        z,
                        z_on_the_move: z_here,
                        e,
                    });
                }
            }
        }
        out
    }

    /// The runs of consecutive extruding moves that carry their own Z: one run
    /// per scarf ramp, rising or falling.
    ///
    /// A scarf loop emits *two* such runs. The rising one (`starts`) climbs a
    /// layer height in Z; the falling one (`ends`) holds Z at the nominal layer
    /// height and drops the extrusion rate instead — but it is still an
    /// `ExtrusionPathSloped`, so it too puts a `Z` word on every move.
    fn ramps(gcode: &str) -> Vec<Vec<Move>> {
        let mut out: Vec<Vec<Move>> = Vec::new();
        let mut current: Vec<Move> = Vec::new();
        for m in extruding_moves(gcode) {
            if m.z_on_the_move {
                current.push(m);
            } else if !current.is_empty() {
                out.push(std::mem::take(&mut current));
            }
        }
        if !current.is_empty() {
            out.push(current);
        }
        out
    }

    /// Only the runs that actually climb: the `starts` half of each scarf.
    fn rising_ramps(gcode: &str) -> Vec<Vec<Move>> {
        ramps(gcode)
            .into_iter()
            .filter(|r| r.len() >= 2 && r[r.len() - 1].z > r[0].z)
            .collect()
    }

    fn config_with(overrides: &[(&str, ConfigOption)]) -> DynamicPrintConfig {
        let mut config = ender3_s1_config();
        for (key, value) in overrides {
            config.set_key_value(key, value.clone());
        }
        config
    }

    /// A scarf-enabled configuration: every wall gets a joint, unconditionally.
    fn scarf_config(extra: &[(&str, ConfigOption)]) -> DynamicPrintConfig {
        let mut base: Vec<(&str, ConfigOption)> = vec![
            ("seam_slope_type", ConfigOption::enum_value(SeamScarfType::All)),
            ("seam_slope_conditional", ConfigOption::Bool(false)),
            // A fixed seam, so that the ramps land in the same place run to run.
            ("seam_position", ConfigOption::enum_value(SeamPosition::Rear)),
        ];
        base.extend(extra.iter().cloned());
        config_with(&base)
    }

    /// The negative half of the proof: with `seam_slope_type` at its default the
    /// export is byte-for-byte what it was before the scarf branch existed, and
    /// setting it explicitly to `None` changes nothing either.
    #[test]
    fn with_the_scarf_off_the_output_is_unchanged() {
        let baseline = export(ender3_s1_config());
        let explicit_none = export(config_with(&[(
            "seam_slope_type",
            ConfigOption::enum_value(SeamScarfType::None),
        )]));
        assert_eq!(
            baseline, explicit_none,
            "`seam_slope_type = none` is not the same output as leaving it unset"
        );

        // The export is deterministic, so the comparison above means something.
        assert_eq!(
            baseline,
            export(ender3_s1_config()),
            "the export is not deterministic"
        );

        // And nothing in it ramps: no extruding move carries its own Z.
        assert!(
            ramps(&baseline).is_empty(),
            "the scarf is off but {} ramps were emitted",
            ramps(&baseline).len()
        );
    }

    /// The positive half: switching `seam_slope_type` on produces sloped loops
    /// where the same model previously produced ordinary ones.
    #[test]
    fn with_the_scarf_on_the_walls_ramp_in_z() {
        let plain = export(config_with(&[(
            "seam_position",
            ConfigOption::enum_value(SeamPosition::Rear),
        )]));
        let scarfed = export(scarf_config(&[]));
        assert_ne!(plain, scarfed, "`seam_slope_type = all` changed nothing");

        // Z never falls back inside a ramp, whichever half it is.
        let all = ramps(&scarfed);
        for (i, ramp) in all.iter().enumerate() {
            for w in ramp.windows(2) {
                assert!(
                    w[1].z >= w[0].z - 1e-9,
                    "ramp {i} falls back in Z: {} then {}",
                    w[0].z,
                    w[1].z
                );
            }
        }

        // One rising ramp per layer that has an external wall, and the cube has
        // one on every layer above the bottom (the bottom layer is excluded by
        // `layer_id() > 0`).
        let rising = rising_ramps(&scarfed);
        assert!(
            rising.len() >= 99,
            "a 100-layer cube emitted only {} rising ramps",
            rising.len()
        );
        // The falling halves are there too, at a flat Z.
        assert!(
            all.len() >= 2 * rising.len() - 2,
            "{} ramps in total for {} rising ones: the falling halves are missing",
            all.len(),
            rising.len()
        );

        // A ramp climbs exactly one layer height and no more: it starts on the
        // previous layer's top surface and finishes at this layer's nominal Z.
        let layer_height = 0.2;
        for (i, ramp) in rising.iter().enumerate() {
            let rise = ramp[ramp.len() - 1].z - ramp[0].z;
            assert!(
                rise <= layer_height + 1e-6,
                "rising ramp {i} climbs {rise} mm, more than the {layer_height} mm layer"
            );
        }
    }

    /// `seam_slope_start_height` sets the foot of the ramp. At the default of 0
    /// the ramp starts a full layer below the nominal Z; at 50% it starts half a
    /// layer below, so it rises half as far.
    #[test]
    fn seam_slope_start_height_sets_the_foot_of_the_ramp() {
        let rise_of = |cfg| {
            let gcode = export(cfg);
            let ramps = rising_ramps(&gcode);
            assert!(!ramps.is_empty(), "no rising ramps were emitted");
            // The median rise, so that a clipped ramp at the end of the file
            // cannot decide the answer.
            let mut rises: Vec<f64> = ramps.iter().map(|r| r[r.len() - 1].z - r[0].z).collect();
            rises.sort_by(|a, b| a.partial_cmp(b).unwrap());
            rises[rises.len() / 2]
        };

        let from_the_bottom = rise_of(scarf_config(&[(
            "seam_slope_start_height",
            ConfigOption::FloatOrPercent(FloatOrPercent::new(0., false)),
        )]));
        let from_half_way = rise_of(scarf_config(&[(
            "seam_slope_start_height",
            ConfigOption::FloatOrPercent(FloatOrPercent::new(50., true)),
        )]));

        // 0.2 mm layers: the whole layer, then half of it. The ramp's first
        // *emitted* point is one segment in, so allow a segment's worth of slack.
        assert!(
            from_the_bottom > from_half_way * 1.5,
            "a ramp from the bottom rises {from_the_bottom} mm, one from half way {from_half_way} mm"
        );
    }

    /// `seam_slope_steps` sets how finely the ramp is discretised.
    #[test]
    fn seam_slope_steps_sets_the_number_of_moves_in_a_ramp() {
        let moves_per_ramp = |steps: i32| {
            let gcode = export(scarf_config(&[("seam_slope_steps", ConfigOption::Int(steps))]));
            let ramps = rising_ramps(&gcode);
            assert!(!ramps.is_empty());
            let mut lens: Vec<usize> = ramps.iter().map(Vec::len).collect();
            lens.sort_unstable();
            lens[lens.len() / 2]
        };
        let coarse = moves_per_ramp(4);
        let fine = moves_per_ramp(32);
        assert!(
            fine > coarse,
            "32 steps gave {fine} moves per ramp, 4 steps gave {coarse}"
        );
    }

    /// `scarf_joint_flow_ratio` scales the plastic laid in the joint, and
    /// nothing else: halve it and the ramps extrude visibly less.
    #[test]
    fn scarf_joint_flow_ratio_scales_the_extrusion_in_the_joint() {
        let ramp_e = |ratio: f64| {
            let gcode = export(scarf_config(&[(
                "scarf_joint_flow_ratio",
                ConfigOption::Float(ratio),
            )]));
            // Absolute E, so a move's `E` word is a position, not a delta:
            // difference consecutive moves inside each ramp.
            let mut total = 0.0f64;
            for ramp in rising_ramps(&gcode) {
                for w in ramp.windows(2) {
                    let d = w[1].e - w[0].e;
                    if d > 0. {
                        total += d;
                    }
                }
            }
            total
        };
        let full = ramp_e(1.0);
        let half = ramp_e(0.5);
        assert!(full > 0., "the ramps extruded nothing at all");
        assert!(
            (half / full - 0.5).abs() < 0.05,
            "halving scarf_joint_flow_ratio moved the ramp extrusion from {full} to {half}"
        );
    }

    /// `seam_slope_conditional` + `scarf_angle_threshold`: a loop whose corner
    /// is sharper than the threshold gets no scarf.
    ///
    /// The calibration cube's corners turn through 90 degrees. At the default
    /// threshold of 155 degrees that is far too sharp to hide a joint in, so the
    /// conditional gate refuses; drop the threshold under 90 and the same cube
    /// is accepted. Same model, same seam, one integer apart.
    #[test]
    fn the_conditional_gate_refuses_a_corner_sharper_than_the_threshold() {
        let with_threshold = |degrees: i32| {
            let gcode = export(scarf_config(&[
                ("seam_slope_conditional", ConfigOption::Bool(true)),
                ("scarf_angle_threshold", ConfigOption::Int(degrees)),
                // Keep the overhang gate out of the way: it is the *other*
                // half of the conditional test.
                ("scarf_overhang_threshold", ConfigOption::Percent(0.)),
            ]));
            rising_ramps(&gcode).len()
        };

        // 155 degrees, the shipped default: the cube's 90 degree corners fail.
        assert_eq!(
            with_threshold(155),
            0,
            "a 90 degree corner was scarfed at a 155 degree smoothness threshold"
        );
        // 30 degrees: a 90 degree corner is comfortably smoother than that, so
        // the same cube is scarfed on every layer above the bottom.
        let at_30 = with_threshold(30);
        assert!(
            at_30 >= 99,
            "the cube was scarfed on only {at_30} layers at a 30 degree threshold"
        );
    }

    /// Turning the scarf on for inner walls too must reach more loops than the
    /// outer-wall-only default, and `external` must not touch holes.
    #[test]
    fn seam_slope_inner_walls_and_the_type_select_which_loops_are_scarfed() {
        let outer_only = rising_ramps(&export(scarf_config(&[]))).len();
        let with_inner = rising_ramps(&export(scarf_config(&[(
            "seam_slope_inner_walls",
            ConfigOption::Bool(true),
        )])))
        .len();
        assert!(
            with_inner > outer_only,
            "seam_slope_inner_walls added no ramps ({outer_only} -> {with_inner})"
        );

        // The cube has no holes, so `external` and `all` must agree on it.
        let external = rising_ramps(&export(config_with(&[
            (
                "seam_slope_type",
                ConfigOption::enum_value(SeamScarfType::External),
            ),
            ("seam_slope_conditional", ConfigOption::Bool(false)),
            ("seam_position", ConfigOption::enum_value(SeamPosition::Rear)),
        ])))
        .len();
        assert_eq!(external, outer_only, "a solid cube has no holes to disagree over");
    }

    /// `wipe_on_loops` was inert: the option parsed and did nothing. It now
    /// emits its move inwards at the end of every external loop.
    #[test]
    fn wipe_on_loops_emits_a_move_inwards() {
        // "move inwards before travel" is a comment; the writer emits it only
        // under `gcode_comments`, as upstream does.
        let comments = ("gcode_comments", ConfigOption::Bool(true));
        let off = export(config_with(std::slice::from_ref(&comments)));
        let on = export(config_with(&[
            comments,
            ("wipe_on_loops", ConfigOption::Bool(true)),
        ]));
        assert_ne!(off, on, "wipe_on_loops changed nothing");
        assert_eq!(
            off.matches("move inwards before travel").count(),
            0,
            "the move inwards was emitted with wipe_on_loops off"
        );
        assert!(
            on.matches("move inwards before travel").count() >= 100,
            "wipe_on_loops emitted only {} moves inwards over 100 layers",
            on.matches("move inwards before travel").count()
        );
    }

    // -----------------------------------------------------------------------
    // Aligned vs AlignedBack
    // -----------------------------------------------------------------------

    /// The Bambu P1S profile is not needed here; the dome slices fine on the
    /// Ender profile and is the shape that separates the two aligned modes.
    fn dome_print(seam_position: SeamPosition) -> Print {
        let path = fixture_dir().join("M10_dome.stl");
        let mut model = Model::read_from_file(&path, None, None, LoadStrategy::add_default_instances())
            .unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        if model.objects[0].instances.is_empty() {
            model.objects[0].add_instance();
        }
        model.objects[0].ensure_on_bed(false);

        let mut config = ender3_s1_config();
        // Keep the profile's own start G-code out of the way: this test only
        // reads seam coordinates.
        for key in [
            "machine_start_gcode",
            "machine_end_gcode",
            "layer_change_gcode",
            "before_layer_change_gcode",
        ] {
            config.set_key_value(key, ConfigOption::String(String::new()));
        }
        config.set_key_value("seam_position", ConfigOption::enum_value(seam_position));

        let mut print = Print::new();
        print.apply(&model, config);
        let err = print.validate(None);
        assert!(err.is_empty(), "validate: {}", err.string);
        print.process().expect("process");
        print
    }

    /// `spAligned` and `spAlignedBack` differ by exactly one term upstream: the
    /// back mode adds a `front_adjustment` to each sample's visibility, which
    /// penalises facets whose normal points towards -Y. On a shape with corners
    /// the angle term swamps that and both modes land on the same corner, which
    /// is why a cube cannot tell them apart — and why a previous measurement saw
    /// four modes report an identical seam drift.
    ///
    /// The dome has no corners, so the visibility term decides, and the two
    /// modes must part company.
    #[test]
    fn aligned_and_aligned_back_are_genuinely_distinct() {
        use crate::gcode::seam_placer::SeamPlacer;
        use crate::libslic3r::unscale;
        use crate::point::Point;

        let seams_for = |seam_position| {
            let print = dome_print(seam_position);
            let mut placer = SeamPlacer::new();
            placer.init(&print);
            let mut out: Vec<(f64, f64)> = Vec::new();
            let layer_count = print.objects()[0].layers().len();
            for layer_idx in 0..layer_count {
                let ctx = placer.layer_context(&print, 0, layer_idx);
                let mut loops = Vec::new();
                for region in print.objects()[0].layers()[layer_idx].regions() {
                    for e in &region.perimeters.entities {
                        collect_external_loops(e, &mut loops);
                    }
                }
                let Some(original) = loops.first() else { continue };
                let mut placed = original.clone();
                placer.place_seam(&ctx, &mut placed, Point::new(0, 0));
                let seam = placed.first_point();
                out.push((unscale(seam.x), unscale(seam.y)));
            }
            assert!(out.len() > 20, "the dome should slice into many layers");
            out
        };

        let aligned = seams_for(SeamPosition::Aligned);
        let aligned_back = seams_for(SeamPosition::AlignedBack);
        assert_eq!(aligned.len(), aligned_back.len());

        // They must not be the same sequence of points.
        let differing = aligned
            .iter()
            .zip(&aligned_back)
            .filter(|(a, b)| (a.0 - b.0).abs() > 1e-6 || (a.1 - b.1).abs() > 1e-6)
            .count();
        assert!(
            differing * 2 > aligned.len(),
            "spAligned and spAlignedBack put the seam in the same place on {} of {} layers: \
             the AlignedBack front_adjustment is not reaching the visibility model",
            aligned.len() - differing,
            aligned.len()
        );

        // And the difference has the documented direction: AlignedBack pushes
        // the seam towards +Y, away from the viewer at the front.
        let mean_y = |s: &[(f64, f64)]| s.iter().map(|p| p.1).sum::<f64>() / s.len() as f64;
        assert!(
            mean_y(&aligned_back) > mean_y(&aligned),
            "AlignedBack's mean seam Y ({}) is not behind Aligned's ({})",
            mean_y(&aligned_back),
            mean_y(&aligned)
        );
    }

    fn collect_external_loops(
        entity: &crate::extrusion_entity::ExtrusionEntity,
        out: &mut Vec<crate::extrusion_entity::ExtrusionLoop>,
    ) {
        use crate::extrusion_entity::ExtrusionEntity;
        use crate::extrusion_role::ExtrusionRole;
        match entity {
            ExtrusionEntity::Collection(c) => {
                for e in &c.entities {
                    collect_external_loops(e, out);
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
}

/// `filament_start_gcode`: the filament profile's own custom start sequence.
///
/// It reaches the file from exactly one place on a single-filament print --
/// the block `_do_export` runs right after the machine start G-code
/// (GCode.cpp:2805-2815) -- and `GCode::set_extruder`'s single-extruder branch
/// is a second, structurally unreachable, copy. Both are pinned here.
mod filament_start_gcode {
    use super::end_to_end::{export, p1s_config};
    use super::*;

    const MARKER: &str = "M117 QUO_FILAMENT_START_MARKER";

    fn export_with_filament_start(start: &str) -> String {
        let mut config = p1s_config();
        config.set_key_value(
            "filament_start_gcode",
            ConfigOption::strings(vec![start.to_string()]),
        );
        export(config)
    }

    /// The template is emitted, once, between the machine start G-code and the
    /// `;VT0` marker that closes the block.
    #[test]
    fn a_filament_profiles_start_gcode_reaches_the_exported_file() {
        let gcode = export_with_filament_start(MARKER);

        // Emitted once as a command. (The config footer echoes the key's
        // *value* as `; filament_start_gcode = ...`, which is a comment, not an
        // emission, so whole lines are counted.)
        assert_eq!(
            gcode.lines().filter(|l| l.trim() == MARKER).count(),
            1,
            "the filament start G-code must be emitted exactly once"
        );
        let marker_at = gcode.find(MARKER).expect("the marker is in the file");
        let vt_at = gcode.find("\n;VT0\n").expect("the `;VT0` marker is in the file");
        assert!(
            marker_at < vt_at,
            "the filament start G-code must precede `;VT0` ({marker_at} vs {vt_at})"
        );

        // The machine start G-code comes first: its last command is the vendor
        // template's, and it is behind us by the time the marker is written.
        // `M975 S1 ; turn on mech mode supression` is the P1S template's tail.
        let machine_tail = gcode
            .find("turn on mech mode supression")
            .expect("the P1S machine start G-code is in the file");
        assert!(
            machine_tail < marker_at,
            "the filament start G-code must follow the machine start G-code"
        );

        // And nothing else is interleaved: the marker is the line immediately
        // before `;VT0`.
        let between = &gcode[marker_at + MARKER.len()..vt_at];
        assert_eq!(
            between.trim(),
            "",
            "unexpected output between the filament start G-code and `;VT0`: {between:?}"
        );
    }

    /// An empty template emits nothing at all -- not a blank line, not a
    /// comment. Upstream's `GCodeOutputStream::writeln` returns early on an
    /// empty string, so `;VT0` lands directly on the machine start G-code.
    #[test]
    fn an_empty_filament_start_gcode_emits_nothing() {
        let empty = export_with_filament_start("");
        let vt_at = empty.find("\n;VT0\n").expect("the `;VT0` marker is in the file");
        let machine_tail = empty
            .find("turn on mech mode supression")
            .expect("the P1S machine start G-code is in the file");
        let between = &empty[machine_tail..vt_at];
        // Only the remainder of that one line separates them.
        assert_eq!(
            between.lines().filter(|l| !l.trim().is_empty()).count(),
            1,
            "an empty filament_start_gcode emitted something: {between:?}"
        );
    }

    /// `GCode::set_extruder`'s single-extruder branch, in isolation: the
    /// filament start G-code, then the pressure advance, then the `T` command.
    ///
    /// The branch cannot fire from `export_to_string` (see `set_extruder`'s own
    /// note), so it is driven directly. Two filament diameters make
    /// `GCodeWriter::toolchange` emit the `T` on a non-BBL printer, which is
    /// what gives the ordering something to be measured against.
    #[test]
    fn the_single_extruder_branch_orders_start_gcode_then_pa_then_the_tool_change() {
        let mut pc = PrintConfig::defaults();
        for (k, v) in [
            (
                "gcode_flavor",
                ConfigOption::enum_value(crate::print_config::GCodeFlavor::MarlinLegacy),
            ),
            ("filament_diameter", ConfigOption::floats(vec![1.75, 1.75])),
            (
                "filament_start_gcode",
                ConfigOption::strings(vec![MARKER.to_string()]),
            ),
            ("enable_pressure_advance", ConfigOption::bools(vec![1])),
            ("pressure_advance", ConfigOption::floats(vec![0.042])),
        ] {
            assert!(pc.set_option(k, v), "`{k}` is not a PrintConfig key");
        }
        let mut g = GCodeGenerator::new();
        g.apply_print_config(&pc);
        g.set_extruders(&[0]);
        let gcode = g.set_extruder(0, 0.);

        let start = gcode.find(MARKER).unwrap_or_else(|| panic!("{gcode:?}"));
        let pa = gcode.find("M900 K0.042").unwrap_or_else(|| panic!("{gcode:?}"));
        let tool = gcode.find("\nT0").unwrap_or_else(|| panic!("{gcode:?}"));
        assert!(
            start < pa && pa < tool,
            "expected filament start G-code, then M900, then T0: {gcode:?}"
        );
    }
}

/// `;_EXTERNAL_PERIMETER`: the half of `_extrude`'s cooling comment that tells
/// [`crate::gcode::cooling_buffer`] which `G1 F` line is an outer wall.
///
/// Nothing consumes the marker in the file itself -- the cooling buffer strips
/// it -- so it is pinned through the one option that depends on it,
/// `dont_slow_down_outer_wall`, and through the emitted feedrates on a real
/// sliced print rather than a read-back of the config.
mod external_perimeter_marker {
    use super::end_to_end::{calibration_cube_model, ender3_s1_config};
    use super::*;
    use crate::gcode::export::GCodeGenerator;
    use crate::print::Print;

    /// Slice the cube with the cooling slowdown forced on hard: a
    /// `slow_down_layer_time` no layer of a 20 mm cube can reach means every
    /// layer is slowed towards `slow_down_min_speed`.
    fn export_with_outer_wall_protection(dont_slow_down_outer_wall: bool) -> String {
        let mut config = ender3_s1_config();
        for (k, v) in [
            ("slow_down_layer_time", ConfigOption::floats(vec![600.])),
            ("slow_down_min_speed", ConfigOption::floats(vec![5.])),
            ("slow_down_for_layer_cooling", ConfigOption::bools(vec![1])),
            (
                "dont_slow_down_outer_wall",
                ConfigOption::bools(vec![u8::from(dont_slow_down_outer_wall)]),
            ),
        ] {
            config.set_key_value(k, v);
        }
        let model = calibration_cube_model();
        let mut print = Print::new();
        print.apply(&model, config);
        let err = print.validate(None);
        assert!(err.is_empty(), "validate: {}", err.string);
        print.process().expect("process");
        let mut g = GCodeGenerator::new();
        g.export_to_string(&print).expect("export_to_string")
    }

    /// Every `F` word on an extruding `G1`, in order, in mm/min.
    fn extruding_feedrates(gcode: &str) -> Vec<f64> {
        let mut out = Vec::new();
        let mut pending_f: Option<f64> = None;
        for line in gcode.lines() {
            let line = line.split(';').next().unwrap_or("").trim();
            if !line.starts_with("G1 ") {
                continue;
            }
            let mut f = None;
            let mut extrudes = false;
            for word in line.split_whitespace().skip(1) {
                if let Some(v) = word.strip_prefix('F') {
                    f = v.parse::<f64>().ok();
                } else if let Some(v) = word.strip_prefix('E') {
                    extrudes = v.parse::<f64>().map(|e| e > 0.).unwrap_or(false);
                }
            }
            if let Some(f) = f {
                pending_f = Some(f);
            }
            if extrudes {
                if let Some(f) = pending_f {
                    out.push(f);
                }
            }
        }
        out
    }

    /// The cooling buffer does slow the print down, so the comparison below has
    /// something to see: without the marker both halves were identical.
    #[test]
    fn dont_slow_down_outer_wall_changes_the_emitted_feedrates() {
        let slowed = export_with_outer_wall_protection(false);
        let protected = export_with_outer_wall_protection(true);

        assert_ne!(
            slowed, protected,
            "toggling dont_slow_down_outer_wall changed nothing in the output: \
             the `;_EXTERNAL_PERIMETER` marker is not reaching the cooling buffer"
        );

        let a = extruding_feedrates(&slowed);
        let b = extruding_feedrates(&protected);
        assert_eq!(a.len(), b.len(), "the option must change feedrates, not geometry");
        let differing = a.iter().zip(&b).filter(|(x, y)| (**x - **y).abs() > 1e-9).count();
        assert!(
            differing > 0,
            "no extruding feedrate moved when dont_slow_down_outer_wall was turned on"
        );
        // And the direction is the documented one: protecting the outer wall
        // can only leave a move *faster*, never slower, because the option's
        // whole effect is to take those lines out of the slowdown.
        let faster = a.iter().zip(&b).filter(|(x, y)| **y > **x + 1e-9).count();
        let slower = a.iter().zip(&b).filter(|(x, y)| **y < **x - 1e-9).count();
        assert!(
            faster > 0 && slower == 0,
            "expected only speed-ups when the outer wall is protected,              got {faster} faster and {slower} slower of {}",
            a.len()
        );
    }

    /// The marker never survives into the file: `CoolingBuffer` removes it
    /// alongside `;_EXTRUDE_SET_SPEED`.
    #[test]
    fn the_marker_is_stripped_before_the_gcode_is_written() {
        let gcode = export_with_outer_wall_protection(true);
        assert!(
            !gcode.contains(";_EXTERNAL_PERIMETER"),
            "the marker leaked into the file"
        );
        assert!(
            !gcode.contains(";_EXTRUDE_SET_SPEED"),
            "the marker leaked into the file"
        );
    }
}

/// The skirt and the brim are extruded with `m_config.support_speed.value`,
/// which is what upstream passes at GCode.cpp:4028/4031 and 4899/4946 -- not
/// `-1`, and so not the role table's `_ => inner_wall_speed` fallback.
#[test]
fn the_skirt_and_brim_are_extruded_at_the_support_speed() {
    let mut g = generator();
    assert!(g.config.set_option("support_speed", ConfigOption::Float(42.)));
    assert!(g.config.set_option("inner_wall_speed", ConfigOption::Float(60.)));
    assert!(g.config.set_option("skirt_speed", ConfigOption::Float(0.)));
    // Off the first layer, so `initial_layer_speed` does not mask the value.
    g.layer_index = 7;

    let support_speed = g.config.support_speed();
    assert_eq!(support_speed, 42.);
    for role in [ExtrusionRole::Skirt, ExtrusionRole::Brim] {
        let path = square_path(role);
        assert_eq!(
            g.speed_for_given(&path, false, support_speed),
            42.,
            "{role:?} must be laid at support_speed"
        );
        // And that is a different number from what the role table would have
        // given it, which is the whole of the defect.
        assert_eq!(g.speed_for(&path), 60.);
    }
}

/// Upstream's `if (speed == -1)` guards only the per-role lookup table: a
/// caller-supplied speed still goes through everything after it. Pinned for the
/// three stages that can move it.
#[test]
fn an_explicit_speed_still_runs_the_rest_of_the_speed_ladder() {
    let mut g = generator();
    let skirt = square_path(ExtrusionRole::Skirt);
    assert!(g
        .config
        .set_option("initial_layer_speed", ConfigOption::Float(25.)));
    assert!(g.config.set_option("skirt_speed", ConfigOption::Float(0.)));
    assert!(g
        .config
        .set_option("filament_max_volumetric_speed", ConfigOption::floats(vec![0.])));

    // Nothing in the way: the explicit speed is what comes out.
    g.layer_index = 7;
    assert_eq!(g.speed_for_given(&skirt, false, 42.), 42.);

    // The first-layer override still binds.
    g.layer_index = 0;
    g.writer.set_is_first_layer(true);
    assert_eq!(g.speed_for_given(&skirt, false, 42.), 25.);

    // `skirt_speed` is applied after it, so it still wins.
    assert!(g.config.set_option("skirt_speed", ConfigOption::Float(12.)));
    assert_eq!(g.speed_for_given(&skirt, false, 42.), 12.);

    // And the volumetric cap still clamps it. `square_path` is 0.5 x 0.2 mm at
    // 0.4 mm nozzle; `mm3_per_mm` comes from the path, so the cap is read back
    // from the same numbers rather than assumed.
    assert!(g.config.set_option("skirt_speed", ConfigOption::Float(0.)));
    g.layer_index = 7;
    g.writer.set_is_first_layer(false);
    assert!(g
        .config
        .set_option("filament_max_volumetric_speed", ConfigOption::floats(vec![1.])));
    let capped = g.speed_for_given(&skirt, false, 42.);
    assert!(capped < 42., "the volumetric cap did not bind: {capped}");
}

/// The other half of the skirt speed: what `process_layer` actually emits.
///
/// `support_speed` is *masked* on a real print -- the skirt is a first-layer
/// extrusion, so `on_first_layer()` overrides it with `initial_layer_speed` a
/// few lines later, and `skirt_speed` overrides that in turn. That masking is
/// the reason the corpus does not move when the call site is corrected, and it
/// is only true because an explicit speed still runs the whole post-table
/// ladder; this pins both ends of that.
mod skirt_speed_end_to_end {
    use super::end_to_end::{calibration_cube_model, ender3_s1_config};
    use super::*;
    use crate::gcode::export::GCodeGenerator;
    use crate::print::Print;

    fn export_with_skirt(skirt_speed: f64) -> String {
        let mut config = ender3_s1_config();
        // `skirt_feedrates` finds the skirt by its `; skirt` move comment, which
        // exists only under `gcode_comments`.
        config.set_key_value("gcode_comments", ConfigOption::Bool(true));
        config.set_key_value("skirt_loops", ConfigOption::Int(2));
        config.set_key_value("skirt_height", ConfigOption::Int(1));
        config.set_key_value("initial_layer_speed", ConfigOption::Float(25.));
        config.set_key_value("support_speed", ConfigOption::Float(42.));
        config.set_key_value("skirt_speed", ConfigOption::Float(skirt_speed));
        let model = calibration_cube_model();
        let mut print = Print::new();
        print.apply(&model, config);
        let err = print.validate(None);
        assert!(err.is_empty(), "validate: {}", err.string);
        print.process().expect("process");
        let mut g = GCodeGenerator::new();
        g.export_to_string(&print).expect("export_to_string")
    }

    /// The feedrates of the extruding moves `_extrude` labelled `; skirt`,
    /// tracking `F` modally the way the printer does.
    fn skirt_feedrates(gcode: &str) -> Vec<f64> {
        let mut out = Vec::new();
        let mut f = None;
        for line in gcode.lines() {
            let (code, comment) = match line.split_once(';') {
                Some((c, m)) => (c.trim(), m.trim()),
                None => (line.trim(), ""),
            };
            if !code.starts_with("G1 ") {
                continue;
            }
            let mut extrudes = false;
            for word in code.split_whitespace().skip(1) {
                if let Some(v) = word.strip_prefix('F') {
                    f = v.parse::<f64>().ok();
                } else if let Some(v) = word.strip_prefix('E') {
                    extrudes = v.parse::<f64>().map(|e| e > 0.).unwrap_or(false);
                }
            }
            if extrudes && comment == "skirt" {
                if let Some(f) = f {
                    out.push(f);
                }
            }
        }
        out
    }

    #[test]
    fn the_first_layer_override_masks_the_support_speed_and_skirt_speed_lifts_it() {
        let masked = export_with_skirt(0.);
        let rates = skirt_feedrates(&masked);
        assert!(!rates.is_empty(), "no skirt was emitted");
        // `initial_layer_speed` (25 mm/s), not `support_speed` (42) and not the
        // role table's inner-wall fallback.
        for f in &rates {
            assert!((f - 25. * 60.).abs() < 1e-6, "skirt feedrate {f}, expected 1500");
        }

        // `skirt_speed` is applied after the first-layer override, so it is the
        // one thing that can take the mask off again.
        let overridden = export_with_skirt(17.);
        let rates = skirt_feedrates(&overridden);
        assert!(!rates.is_empty(), "no skirt was emitted");
        for f in &rates {
            assert!((f - 17. * 60.).abs() < 1e-6, "skirt feedrate {f}, expected 1020");
        }
    }
}

/// The post-write chain (`gcode/post_processor.rs`) and its opt-in.
///
/// The defect these pin: `run_post_process_scripts` and `gcode_add_line_number`
/// were both unreachable in production. The only caller of the first was
/// `GCodeGenerator::do_export`, which nothing outside the tests runs -- the CLI
/// renders through `export_to_string` and writes its own file -- and the second
/// had no caller at all. Both now go through
/// [`crate::gcode::export::post_process_gcode_file`], and the CLI's path calls
/// it after its own `std::fs::write`.
#[cfg(test)]
mod post_processing {
    use std::path::PathBuf;

    use super::end_to_end::fixture_dir;
    use crate::gcode::export::post_process_gcode_file;
    use crate::print_config::DynamicPrintConfig;

    fn scratch(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!(
            "slic3d_pp_{}_{}_{:?}",
            name,
            std::process::id(),
            std::thread::current().id()
        ));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).expect("scratch dir");
        d
    }

    /// The CLI's own export path -- `pipeline::slice_to_gcode` with a
    /// `gcode_output` -- runs the chain over the file it wrote.
    ///
    /// `gcode_add_line_number` is the half that is observable in the file, so it
    /// is what this measures: with it set every line of the exported G-code is
    /// `N<n> `-prefixed, which can only happen if
    /// `post_processor::gcode_add_line_number` ran on the CLI's path.
    ///
    /// The profile chain is the real P1S fixture trio: the machine directory is
    /// copied into a scratch dir (the fixtures are pinned to the OrcaSlicer
    /// ground truth and are never edited) and one extra child profile is written
    /// there carrying the two options.
    #[test]
    fn the_chain_runs_on_the_cli_export_path_and_the_script_hook_stays_opt_out() {
        let dir = scratch("cli");
        let machine_dir = dir.join("machine");
        std::fs::create_dir_all(&machine_dir).unwrap();
        let src_machine = fixture_dir().join("profiles").join("machine");
        for entry in std::fs::read_dir(&src_machine).unwrap() {
            let entry = entry.unwrap();
            if entry.path().extension().is_some_and(|e| e == "json") {
                std::fs::copy(entry.path(), machine_dir.join(entry.file_name())).unwrap();
            }
        }

        // A script that would leave a trace if it were ever spawned. It must not
        // be: `post_process` runs a user-configured executable and the CLI has
        // no flag that allows it.
        let marker = dir.join("the_script_ran");
        let script = format!("touch '{}'", marker.display());
        let child = serde_json::json!({
            "type": "machine",
            "name": "PP test",
            "inherits": "Bambu_Lab_P1S_0.4_nozzle",
            "from": "system",
            "instantiation": "true",
            "gcode_add_line_number": "1",
            "post_process": [script],
        });
        let machine = machine_dir.join("PP_test.json");
        std::fs::write(&machine, serde_json::to_string_pretty(&child).unwrap()).unwrap();

        let profiles = fixture_dir().join("profiles");
        let out = dir.join("out.gcode");
        let req = crate::pipeline::Request {
            model_path: fixture_dir().join("M1_calibration_cube_20mm.stl"),
            machine_profile: machine,
            process_profile: profiles.join("process").join("0.20mm_Standard_BBL_X1C.json"),
            filament_profile: profiles.join("filament").join("Generic_PLA.json"),
            gcode_output: Some(out.clone()),
            verbose: false,
        };
        crate::pipeline::slice_to_gcode(&req).expect("slice_to_gcode");

        let text = std::fs::read_to_string(&out).expect("the CLI wrote a G-code file");
        let lines: Vec<&str> = text.lines().collect();
        assert!(
            lines.len() > 100,
            "suspiciously short export: {} lines",
            lines.len()
        );
        for (i, line) in lines.iter().enumerate() {
            let expected = format!("N{} ", i + 1);
            assert!(
                line.starts_with(&expected),
                "line {} was not numbered by the post-processing chain: {line:?}",
                i + 1
            );
        }

        assert!(
            !marker.exists(),
            "the post_process script was executed without the opt-in"
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// The CLI's own export path substitutes the `file_start_gcode` tags before
    /// it writes the file.
    ///
    /// The defect this pins: `pipeline::slice_to_gcode` wrote its G-code file
    /// and ran the post-write script chain *before* it replayed the buffer
    /// through the G-code processor, so
    /// `GCodeProcessor::substitute_inline_placeholders` -- which can only run
    /// once the replay is finished, because the print time and the filament
    /// total are not known until then -- had nothing left to affect. The two
    /// `@...@` tags `file_start_gcode` binds therefore reached the customer's
    /// file verbatim. Upstream's order is `do_export` -> `finalize(true)` (the
    /// processor's own post-process pass) -> the `post_process` script chain
    /// (GCode.cpp:2136, then `BackgroundSlicingProcess`).
    ///
    /// Run against the old order this fails on the first assert: the file still
    /// carries `@PRINT_TIME_SEC@`.
    #[test]
    fn the_cli_substitutes_the_file_start_gcode_tags_before_it_writes() {
        let dir = scratch("inline");
        let machine_dir = dir.join("machine");
        std::fs::create_dir_all(&machine_dir).unwrap();
        let src_machine = fixture_dir().join("profiles").join("machine");
        for entry in std::fs::read_dir(&src_machine).unwrap() {
            let entry = entry.unwrap();
            if entry.path().extension().is_some_and(|e| e == "json") {
                std::fs::copy(entry.path(), machine_dir.join(entry.file_name())).unwrap();
            }
        }
        let child = serde_json::json!({
            "type": "machine",
            "name": "Inline tag test",
            "inherits": "Bambu_Lab_P1S_0.4_nozzle",
            "from": "system",
            "instantiation": "true",
            "file_start_gcode": "; SECONDS={print_time_sec} METRES={used_filament_length}",
        });
        let machine = machine_dir.join("Inline_tag_test.json");
        std::fs::write(&machine, serde_json::to_string_pretty(&child).unwrap()).unwrap();

        let profiles = fixture_dir().join("profiles");
        let out = dir.join("out.gcode");
        let req = crate::pipeline::Request {
            model_path: fixture_dir().join("M1_calibration_cube_20mm.stl"),
            machine_profile: machine,
            process_profile: profiles.join("process").join("0.20mm_Standard_BBL_X1C.json"),
            filament_profile: profiles.join("filament").join("Generic_PLA.json"),
            gcode_output: Some(out.clone()),
            verbose: false,
        };
        let response = crate::pipeline::slice_to_gcode(&req).expect("slice_to_gcode");

        let text = std::fs::read_to_string(&out).expect("the CLI wrote a G-code file");
        assert!(
            !text.contains("@PRINT_TIME_SEC@"),
            "the print-time tag reached the written file"
        );
        assert!(
            !text.contains("@USED_FILAMENT_LENGTH@"),
            "the filament-length tag reached the written file"
        );

        let line = text
            .lines()
            .find(|l| l.starts_with("; SECONDS="))
            .expect("the rendered file_start_gcode line");
        let rest = line.strip_prefix("; SECONDS=").unwrap();
        let (secs, metres) = rest.split_once(" METRES=").expect("both tags on the line");
        let secs: f64 = secs.parse().expect("the seconds were substituted by a number");
        let metres: f64 = metres.parse().expect("the metres were substituted by a number");

        // The substituted figures are the processor's own totals: the Normal
        // machine's whole-file time in seconds, and the filament length in
        // metres (upstream divides the summed mm by 1000).
        assert!(
            (secs - response.total_time_seconds).abs() < 0.01,
            "substituted {secs} s against the processor's {} s",
            response.total_time_seconds
        );
        assert!(
            (metres - response.filament_used_mm / 1000.).abs() < 0.01,
            "substituted {metres} m against the processor's {} m",
            response.filament_used_mm / 1000.
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// The same chain applied directly: the scripts are seen and reported, the
    /// line numbering is applied, and nothing is spawned while `allow_scripts`
    /// is clear.
    ///
    /// This is the half the CLI test cannot show, because `slice_to_gcode` does
    /// not return the outcome: `post_process` really is reaching
    /// `run_post_process_scripts` rather than being dropped somewhere earlier.
    #[test]
    fn the_scripts_are_collected_but_never_spawned_unless_allowed() {
        let dir = scratch("direct");
        let gcode = dir.join("a.gcode");
        std::fs::write(&gcode, "G1 X0\nG1 X1\n").unwrap();
        let marker = dir.join("ran");

        let mut cfg = DynamicPrintConfig::new();
        cfg.set_key_value(
            "post_process",
            crate::config::ConfigOption::Strings(vec![format!("touch '{}'", marker.display())]),
        );
        cfg.set_key_value("gcode_add_line_number", crate::config::ConfigOption::Bool(true));

        let outcome = post_process_gcode_file(&gcode, &gcode.to_string_lossy(), &cfg, false).unwrap();
        assert!(outcome.ran, "the chain saw the post_process option");
        assert_eq!(
            outcome.scripts.len(),
            1,
            "the script was collected: {:?}",
            outcome.scripts
        );
        assert!(outcome.execution_skipped, "the spawn was withheld");
        assert!(!marker.exists(), "the script ran without the opt-in");
        // The line numbering is not gated -- it spawns nothing.
        assert_eq!(std::fs::read_to_string(&gcode).unwrap(), "N1 G1 X0\nN2 G1 X1\n");

        // And with the option off, the numbering leaves the file alone.
        std::fs::write(&gcode, "G1 X0\n").unwrap();
        cfg.set_key_value("gcode_add_line_number", crate::config::ConfigOption::Bool(false));
        post_process_gcode_file(&gcode, &gcode.to_string_lossy(), &cfg, false).unwrap();
        assert_eq!(std::fs::read_to_string(&gcode).unwrap(), "G1 X0\n");
        let _ = std::fs::remove_dir_all(&dir);
    }
}

/// How pressure advance actually reaches an exported file, and why the
/// reachability harness reads `MISSING`.
///
/// `GCodeWriter::set_pressure_advance` -- the only thing that formats an `M900`
/// from the `pressure_advance` option -- is called from four places upstream
/// (`GCode.cpp` 1025, 1155, 4208, 7094/7346). Three are out of this port's
/// reach: 1025 and 1155 are `WipeTowerIntegration`, 4208 is the PA calibration
/// tower, and 7094 sits behind `set_extruder`'s `need_toolchange` guard, which
/// `_do_export` has already made false by calling `init_extruder`
/// (`GCode.cpp:2805`). **Upstream therefore emits no `M900` of its own on a
/// single-filament print either.**
///
/// It reaches real files through the *profile*: 51 of OrcaSlicer's shipped
/// filament profiles and 27 of its machine profiles put the `M900` in their
/// `filament_start_gcode` / `machine_start_gcode` template, and
/// `Lulzbot/machine/Lulzbot Taz Pro S 0.5 nozzle.json` writes it as
/// `{if enable_pressure_advance == 1}M900 K{pressure_advance[0]}`, reading the
/// two options through the placeholder parser rather than through the exporter.
///
/// These tests pin that route, which is the one users get.
///
/// The Lulzbot line is reproduced here with the two fixes it needs to render at
/// all -- and *both* of those are upstream's rules, not this port's:
///
/// * `enable_pressure_advance` with no index throws "Referencing a vector
///   variable when scalar is expected". Upstream allows an indexless vector
///   reference for `coFloats` only (`PlaceholderParser.cpp:1099-1120`); every
///   other type, `coBools` included, hits the `default:` throw at `:1119`. This
///   port has the same rule at `placeholder_parser.rs:2170-2182`.
/// * `enable_pressure_advance[0] == 1` throws "Cannot compare the types.":
///   `==` accepts numeric/numeric, bool/bool or anything-with-a-string, and
///   `numeric_type()` is `TYPE_INT || TYPE_DOUBLE` only
///   (`PlaceholderParser.cpp:264, 564-593`).
///
/// So that shipped vendor profile does not render upstream either. It is cited
/// above as evidence of intent -- a vendor reading these two options through
/// the template -- not as a working example.
#[cfg(test)]
mod pressure_advance_reaches_the_file_through_the_template {
    use super::end_to_end::{export, p1s_config};
    use crate::config::ConfigOption;
    use crate::print_config::DynamicPrintConfig;

    /// The Lulzbot template, in the shape that actually renders.
    const TEMPLATE: &str =
        "{if enable_pressure_advance[0]}M900 K{pressure_advance[0]}; set pressure advance{endif}";

    /// The emitted `M900` *commands*, not every mention of the string: the
    /// `CONFIG_BLOCK` footer echoes `filament_start_gcode` back verbatim, so the
    /// unrendered template text is in the file whether it fired or not.
    fn m900_lines(gcode: &str) -> Vec<&str> {
        gcode
            .lines()
            .map(str::trim_start)
            .filter(|l| l.starts_with("M900"))
            .collect()
    }

    fn config_with(enabled: bool, value: f64) -> DynamicPrintConfig {
        let mut cfg = p1s_config();
        cfg.set_key_value(
            "enable_pressure_advance",
            ConfigOption::Bools {
                values: vec![u8::from(enabled)],
                nullable: false,
            },
        );
        cfg.set_key_value(
            "pressure_advance",
            ConfigOption::Floats {
                values: vec![value],
                nullable: false,
            },
        );
        cfg.set_key_value(
            "filament_start_gcode",
            ConfigOption::Strings(vec![TEMPLATE.to_string()]),
        );
        cfg
    }

    /// With the option on, the rendered `filament_start_gcode` puts the
    /// configured value in the file -- and this is the port's own preamble
    /// doing it (`_do_export`'s `GCode.cpp:2805` block), not `set_extruder`.
    /// On a Bambu Lab printer OrcaSlicer 2.3.2 follows it with the writer's own
    /// `M900 ... L1000 M10` for the initial filament (upstream c2c796ef2).
    #[test]
    fn the_template_emits_m900_with_the_configured_value() {
        let gcode = export(config_with(true, 0.045));
        let m900 = m900_lines(&gcode);
        assert_eq!(
            m900.len(),
            2,
            "expected the template's M900 and the writer's, got {m900:?}"
        );
        assert!(m900[0].starts_with("M900 K0.045;"), "{:?}", m900[0]);
        assert!(m900[1].starts_with("M900 K0.045 L1000 M10"), "{:?}", m900[1]);
    }

    /// The control. With `enable_pressure_advance = 0` the same template
    /// renders to nothing, so the signature is falsifiable rather than
    /// trivially true.
    #[test]
    fn the_template_emits_nothing_with_the_option_off() {
        let gcode = export(config_with(false, 0.045));
        assert!(
            m900_lines(&gcode).is_empty(),
            "M900 reached the file with enable_pressure_advance = 0: {:?}",
            m900_lines(&gcode)
        );
    }

    /// And the value is the option's, not a constant baked into the template.
    #[test]
    fn the_value_tracks_the_option() {
        let gcode = export(config_with(true, 0.02));
        let m900 = m900_lines(&gcode);
        assert_eq!(m900.len(), 2, "{m900:?}");
        assert!(m900[1].starts_with("M900 K0.02 L1000"), "{:?}", m900[1]);
        assert!(
            m900[0].starts_with("M900 K0.02"),
            "the rendered K is not the option's value: {:?}",
            m900[0]
        );
    }
}

/// `GCode::needs_retraction`'s support arm: the two skips, and the cast that
/// gates them.
///
/// This is a unit test rather than a slice on purpose. The branch is ported and
/// it is *reached* on the corpus's support cases -- 142 times on `M2-P5` -- but
/// since `Fill::connect_base_support` landed it declines to skip every one of
/// them, because a connected support ladder does not make the nozzle hop
/// between rungs. An end-to-end assertion would therefore read the same with
/// the branch deleted, which is worth saying plainly: the first version of this
/// test was exactly that, and passed with the arm stubbed out.
#[test]
fn the_support_island_skips_and_the_layer_cast_that_gates_them() {
    use crate::expolygon::ExPolygon;
    use crate::extrusion_role::ExtrusionRole;
    use crate::polygon::Polygon;
    use crate::polyline::Polyline;

    fn square(cx: f64, cy: f64, side: f64) -> ExPolygon {
        let h = side / 2.;
        let mut contour = Polygon::new();
        contour.points = [
            (cx - h, cy - h),
            (cx + h, cy - h),
            (cx + h, cy + h),
            (cx - h, cy + h),
        ]
        .iter()
        .map(|&(x, y)| Point::new_scale(x, y))
        .collect();
        ExPolygon {
            contour,
            holes: Vec::new(),
        }
    }
    fn travel(a: (f64, f64), b: (f64, f64)) -> Polyline {
        Polyline::from_points(vec![Point::new_scale(a.0, a.1), Point::new_scale(b.0, b.1)])
    }

    // Long enough to clear `retraction_minimum_travel`, so the answer is the
    // support arm's and not the early length return's.
    let inside = travel((-5., -5.), (5., 5.));
    let leaving = travel((-5., -5.), (40., 5.));
    let island = square(0., 0., 20.);
    let far_blob = square(60., 0., 20.);

    let case = |islands: Vec<ExPolygon>,
                base: Vec<ExPolygon>,
                tree: bool,
                object_layer: bool,
                role: ExtrusionRole,
                t: &Polyline| {
        let mut g = GCodeGenerator::new();
        g.set_support_layer_for_test(islands, base, tree, object_layer);
        g.needs_retraction(t, role).0
    };

    // The skip: a support travel that never leaves one island.
    assert!(
        !case(
            vec![island.clone()],
            vec![],
            false,
            false,
            ExtrusionRole::SupportMaterial,
            &inside
        ),
        "a travel inside a support island must not retract"
    );
    // Same geometry, a travel that leaves it. This is what makes the line above
    // mean something.
    assert!(
        case(
            vec![island.clone()],
            vec![],
            false,
            false,
            ExtrusionRole::SupportMaterial,
            &leaving
        ),
        "a travel that leaves the island must retract"
    );
    // `erSupportTransition` is in upstream's test; every other role is not, and
    // an infill travel over a support island is not the same thing.
    assert!(
        !case(
            vec![island.clone()],
            vec![],
            false,
            false,
            ExtrusionRole::SupportTransition,
            &inside
        ),
        "SupportTransition is in the role test upstream"
    );
    assert!(
        case(
            vec![island.clone()],
            vec![],
            false,
            false,
            ExtrusionRole::SolidInfill,
            &inside
        ),
        "the arm is gated on the support roles only"
    );
    // The `dynamic_cast`: `m_layer` is the object layer where there is one, so a
    // layer carrying both object and support is not a `SupportLayer` and the arm
    // does not apply. Tree support hits this on every layer.
    assert!(
        case(
            vec![island.clone()],
            vec![],
            false,
            true,
            ExtrusionRole::SupportMaterial,
            &inside
        ),
        "on a layer with an object part the cast fails and the skip must not apply"
    );
    // The second skip, `base_areas`, is for tree support only.
    assert!(
        !case(
            vec![far_blob.clone()],
            vec![island.clone()],
            true,
            false,
            ExtrusionRole::SupportMaterial,
            &inside
        ),
        "a tree support's base_areas skip the retraction too"
    );
    assert!(
        case(
            vec![far_blob],
            vec![island],
            false,
            false,
            ExtrusionRole::SupportMaterial,
            &inside
        ),
        "base_areas are read only when the support type is stInnerTree"
    );
}

// -- per-role flow ratios -------------------------------------------------------

/// The `E` of the first side of [`square_path`], read off the emitted text.
/// The generator uses absolute E, so it is also that side's `dE`.
fn first_side_e(gcode: &str) -> f64 {
    let line = gcode
        .lines()
        .find(|l| l.starts_with("G1 X10 Y0 E"))
        .unwrap_or_else(|| panic!("no first side in:\n{gcode}"));
    line["G1 X10 Y0 E".len()..]
        .split_whitespace()
        .next()
        .unwrap()
        .parse()
        .unwrap()
}

/// `dE` of one 10 mm side of [`square_path`] at a flow multiplier of 1:
/// `0.5 mm3/mm / (pi/4 * 1.75^2) * 10`.
const SQUARE_SIDE_E: f64 = 0.5 / (0.25 * std::f64::consts::PI * 1.75 * 1.75) * 10.;

/// A fresh [`generator`] with `options` set, extruding one [`square_path`] of
/// `role`; returns the first side's `dE`. `first_layer` puts the generator on
/// layer 0.
fn square_e(role: ExtrusionRole, first_layer: bool, options: &[(&str, ConfigOption)]) -> f64 {
    let mut g = generator();
    for (k, v) in options {
        assert!(
            g.config.set_option(k, v.clone()),
            "`{k}` is not a FullPrintConfig key"
        );
    }
    if first_layer {
        g.writer.set_is_first_layer(true);
        g.layer_index = 0;
    }
    g.set_last_pos(Point::new_scale(0., 0.));
    first_side_e(&g.extrude_path(&square_path(role), "test", -1.))
}

fn assert_e(actual: f64, multiplier: f64, what: &str) {
    let expected = SQUARE_SIDE_E * multiplier;
    // The writer rounds E to five decimals.
    assert!(
        (actual - expected).abs() < 1e-5,
        "{what}: E {actual}, expected {expected} (x{multiplier})"
    );
}

/// `set_other_flow_ratios` and its nine ratios (GCode.cpp:5950-5973): each role
/// gets exactly its own ratio, `erSupportTransition` and the roles without a
/// ratio get none, and the master gate off makes every one of them inert.
#[test]
fn set_other_flow_ratios_scales_each_role_by_its_own_ratio() {
    use ExtrusionRole::*;
    let ratios = [
        ("outer_wall_flow_ratio", 0.91),
        ("inner_wall_flow_ratio", 0.92),
        ("overhang_flow_ratio", 0.93),
        ("sparse_infill_flow_ratio", 0.94),
        ("internal_solid_infill_flow_ratio", 0.95),
        ("gap_fill_flow_ratio", 0.96),
        ("support_flow_ratio", 0.97),
        ("support_interface_flow_ratio", 0.98),
        ("first_layer_flow_ratio", 0.5),
    ];
    let options = |gate: bool| {
        let mut o: Vec<(&str, ConfigOption)> = ratios
            .iter()
            .map(|(k, v)| (*k, ConfigOption::Float(*v)))
            .collect();
        o.push(("set_other_flow_ratios", ConfigOption::Bool(gate)));
        o
    };
    for (role, multiplier) in [
        (ExternalPerimeter, 0.91),
        (Perimeter, 0.92),
        (OverhangPerimeter, 0.93),
        (InternalInfill, 0.94),
        (SolidInfill, 0.95),
        (GapFill, 0.96),
        (SupportMaterial, 0.97),
        (SupportMaterialInterface, 0.98),
        (SupportTransition, 1.),
        (TopSolidInfill, 1.),
        (BridgeInfill, 1.),
        (Ironing, 1.),
    ] {
        assert_e(
            square_e(role, false, &options(true)),
            multiplier,
            &format!("{role:?} gate on"),
        );
        assert_e(
            square_e(role, false, &options(false)),
            1.,
            &format!("{role:?} gate off"),
        );
    }
}

/// `first_layer_flow_ratio` composes with the role ratio on layer 0, spares the
/// brim and the skirt, and is dead above layer 0 and with the gate off.
#[test]
fn first_layer_flow_ratio_composes_with_the_role_ratio_and_spares_skirt_and_brim() {
    use ExtrusionRole::*;
    let on = [
        ("set_other_flow_ratios", ConfigOption::Bool(true)),
        ("outer_wall_flow_ratio", ConfigOption::Float(0.8)),
        ("first_layer_flow_ratio", ConfigOption::Float(1.25)),
    ];
    assert_e(
        square_e(ExternalPerimeter, true, &on),
        0.8 * 1.25,
        "outer wall, layer 0",
    );
    assert_e(
        square_e(ExternalPerimeter, false, &on),
        0.8,
        "outer wall, above layer 0",
    );
    assert_e(
        square_e(BottomSurface, true, &on),
        1.25,
        "bottom surface, layer 0",
    );
    assert_e(square_e(Skirt, true, &on), 1., "skirt, layer 0");
    assert_e(square_e(Brim, true, &on), 1., "brim, layer 0");
    let off = [
        ("set_other_flow_ratios", ConfigOption::Bool(false)),
        ("outer_wall_flow_ratio", ConfigOption::Float(0.8)),
        ("first_layer_flow_ratio", ConfigOption::Float(1.25)),
    ];
    assert_e(
        square_e(ExternalPerimeter, true, &off),
        1.,
        "outer wall, layer 0, gate off",
    );
}

/// The ungated half of the chain reaches the E axis too: `print_flow_ratio`
/// on every role, and the one `else if` arm of `top_solid_infill_flow_ratio`
/// / `bottom_solid_infill_flow_ratio` / `internal_bridge_flow`. This port
/// used to apply those to the volumetric speed cap only. `filament_flow_ratio`
/// is divided back out of `e_per_mm`, so it moves E exactly once.
#[test]
fn the_ungated_flow_ratios_reach_the_extrusion() {
    use ExtrusionRole::*;
    let o = [
        ("print_flow_ratio", ConfigOption::Float(0.9)),
        ("top_solid_infill_flow_ratio", ConfigOption::Float(0.8)),
        ("bottom_solid_infill_flow_ratio", ConfigOption::Float(0.7)),
        ("internal_bridge_flow", ConfigOption::Float(0.6)),
        ("filament_flow_ratio", ConfigOption::floats(vec![1.0])),
    ];
    assert_e(square_e(Perimeter, false, &o), 0.9, "print_flow_ratio");
    assert_e(square_e(TopSolidInfill, false, &o), 0.9 * 0.8, "top surface");
    assert_e(square_e(BottomSurface, false, &o), 0.9 * 0.7, "bottom surface");
    assert_e(
        square_e(InternalBridgeInfill, false, &o),
        0.9 * 0.6,
        "internal bridge",
    );
}

// -- per-role jerk -------------------------------------------------------------

/// The `M205 X.. Y..` one [`square_path`] of `role` emits, or `None`.
fn square_jerk_line(role: ExtrusionRole, first_layer: bool, options: &[(&str, f64)]) -> Option<String> {
    let mut g = generator();
    for (k, v) in options {
        assert!(g.config.set_option(k, ConfigOption::Float(*v)), "`{k}`");
    }
    if first_layer {
        g.writer.set_is_first_layer(true);
        g.layer_index = 0;
    }
    g.set_last_pos(Point::new_scale(0., 0.));
    g.extrude_path(&square_path(role), "test", -1.)
        .lines()
        .find(|l| l.starts_with("M205"))
        // `full_gcode_comment` is process-global and other tests turn it on.
        .map(|l| l.split(" ;").next().unwrap().to_owned())
}

/// The jerk ladder of `GCode::_extrude` (GCode.cpp:5908-5923): each role takes
/// its own jerk, a top surface prefers `top_surface_jerk` over `infill_jerk`,
/// layer 0 prefers `initial_layer_jerk` over all of them, a zero role jerk
/// falls back to `default_jerk`, and `default_jerk = 0` silences the lot.
#[test]
fn each_extrusion_role_is_emitted_at_its_configured_jerk() {
    use ExtrusionRole::*;
    let all = [
        ("default_jerk", 8.),
        ("initial_layer_jerk", 7.),
        ("outer_wall_jerk", 3.),
        ("inner_wall_jerk", 4.),
        ("top_surface_jerk", 5.),
        ("infill_jerk", 6.),
    ];
    for (role, expected) in [
        (ExternalPerimeter, "M205 X3 Y3"),
        (Perimeter, "M205 X4 Y4"),
        (TopSolidInfill, "M205 X5 Y5"),
        (InternalInfill, "M205 X6 Y6"),
        (SolidInfill, "M205 X6 Y6"),
        (BottomSurface, "M205 X6 Y6"),
        (BridgeInfill, "M205 X6 Y6"),
        (GapFill, "M205 X8 Y8"),
        (SupportMaterial, "M205 X8 Y8"),
        (OverhangPerimeter, "M205 X8 Y8"),
    ] {
        assert_eq!(
            square_jerk_line(role, false, &all).as_deref(),
            Some(expected),
            "{role:?}"
        );
        assert_eq!(
            square_jerk_line(role, true, &all).as_deref(),
            Some("M205 X7 Y7"),
            "{role:?} on layer 0"
        );
    }

    // A zero role jerk falls through to the default ...
    let no_top = [
        ("default_jerk", 8.),
        ("top_surface_jerk", 0.),
        ("infill_jerk", 6.),
    ];
    assert_eq!(
        square_jerk_line(TopSolidInfill, false, &no_top).as_deref(),
        Some("M205 X6 Y6"),
        "a top surface without its own jerk is still infill"
    );
    let none = [
        ("default_jerk", 8.),
        ("outer_wall_jerk", 0.),
        ("inner_wall_jerk", 0.),
        ("top_surface_jerk", 0.),
        ("infill_jerk", 0.),
    ];
    assert_eq!(
        square_jerk_line(ExternalPerimeter, false, &none).as_deref(),
        Some("M205 X8 Y8")
    );

    // ... and `default_jerk = 0` is the master gate.
    let mut gated = all;
    gated[0].1 = 0.;
    for role in [ExternalPerimeter, Perimeter, TopSolidInfill, InternalInfill] {
        assert!(square_jerk_line(role, false, &gated).is_none(), "{role:?}");
    }
}

// -- resonance avoidance and the adaptive volumetric speed ---------------------

/// A fresh [`generator`] with `options` set.
fn generator_with(options: &[(&str, ConfigOption)]) -> GCodeGenerator {
    let mut g = generator();
    for (k, v) in options {
        assert!(
            g.config.set_option(k, v.clone()),
            "`{k}` is not a FullPrintConfig key"
        );
    }
    g
}

/// The resonance-avoidance clamp of `GCode::_extrude` (GCode.cpp:6071-6097):
/// outer walls only, a speed above `max_resonance_avoidance_speed` escapes it,
/// one at or below is pulled down to `min_resonance_avoidance_speed`, and one
/// already slower than that stays slower.
#[test]
fn resonance_avoidance_clamps_outer_walls_inside_its_band() {
    let outer = square_path(ExtrusionRole::ExternalPerimeter);
    let inner = square_path(ExtrusionRole::Perimeter);
    let band = |on: bool, outer_speed: f64| {
        generator_with(&[
            ("resonance_avoidance", ConfigOption::Bool(on)),
            ("min_resonance_avoidance_speed", ConfigOption::Float(20.)),
            ("max_resonance_avoidance_speed", ConfigOption::Float(120.)),
            ("outer_wall_speed", ConfigOption::Float(outer_speed)),
            ("inner_wall_speed", ConfigOption::Float(60.)),
        ])
    };
    assert_eq!(band(true, 30.).speed_for(&outer), 20.);
    assert_eq!(band(false, 30.).speed_for(&outer), 30., "the gate");
    assert_eq!(band(true, 30.).speed_for(&inner), 60., "outer walls only");
    assert_eq!(band(true, 120.).speed_for(&outer), 20., "`<=` max is inside");
    assert_eq!(band(true, 120.5).speed_for(&outer), 120.5, "above max escapes");
    assert_eq!(band(true, 15.).speed_for(&outer), 15., "never raises a speed");
}

/// `ref_speed` is stashed *after* the volumetric cap, not before: a 150 mm/s
/// wall capped to 100 mm/s by the filament is inside a 120 mm/s band, and is
/// clamped, although its configured speed is above the band.
#[test]
fn resonance_avoidance_tests_the_already_capped_speed() {
    let outer = square_path(ExtrusionRole::ExternalPerimeter);
    let g = generator_with(&[
        ("resonance_avoidance", ConfigOption::Bool(true)),
        ("min_resonance_avoidance_speed", ConfigOption::Float(20.)),
        ("max_resonance_avoidance_speed", ConfigOption::Float(120.)),
        ("outer_wall_speed", ConfigOption::Float(150.)),
        // 50 mm3/s over 0.5 mm3/mm caps the wall at 100 mm/s.
        ("filament_max_volumetric_speed", ConfigOption::floats(vec![50.])),
    ]);
    assert_eq!(g.speed_for(&outer), 20.);
}

/// `filament_adaptive_volumetric_speed` (GCode.cpp:6019-6027) lowers the
/// volumetric limit to the fitted surface, but only for the `speed == 0`
/// fallback: a role with a configured speed is capped by the plain limit.
#[test]
fn adaptive_volumetric_speed_feeds_only_the_zero_speed_fallback() {
    let infill = square_path(ExtrusionRole::InternalInfill);
    let outer = square_path(ExtrusionRole::ExternalPerimeter);
    // At h = 0.2, w = 0.4: 1*0.04 + 2*0.16 + 3*0.08 + 4*0.2 + 5*0.4 + 0.5 = 3.9 mm3/s.
    let g = |adaptive: bool, coefficients: &str| {
        generator_with(&[
            ("sparse_infill_speed", ConfigOption::Float(0.)),
            ("outer_wall_speed", ConfigOption::Float(300.)),
            ("filament_max_volumetric_speed", ConfigOption::floats(vec![10.])),
            (
                "filament_adaptive_volumetric_speed",
                ConfigOption::bools(vec![u8::from(adaptive)]),
            ),
            (
                "volumetric_speed_coefficients",
                ConfigOption::strings([coefficients]),
            ),
        ])
    };
    let fitted = g(true, "1 2 3 4 5 0.5").speed_for(&infill);
    // `path.height` and `path.width` are `float`s, upstream too.
    assert!((fitted - 3.9 / 0.5).abs() < 1e-6, "{fitted}");
    assert_eq!(g(false, "1 2 3 4 5 0.5").speed_for(&infill), 20., "the gate");
    assert_eq!(g(true, "0 0 0 0 0 0").speed_for(&infill), 20., "all zero: no fit");
    assert_eq!(g(true, "1 2 3 4 5").speed_for(&infill), 20., "five: no fit");
    assert_eq!(g(true, "").speed_for(&infill), 20., "the shipped default");
    assert_eq!(
        g(true, "0 0 0 0 0 50").speed_for(&infill),
        20.,
        "a fit above the limit"
    );
    assert_eq!(
        g(true, "1 2 3 4 5 0.5").speed_for(&outer),
        20.,
        "a configured speed ignores the fit"
    );
}

#[test]
fn calc_max_volumetric_speed_reads_six_space_separated_coefficients() {
    assert_eq!(calc_max_volumetric_speed(0.2, 0.4, ""), f64::MAX);
    assert_eq!(calc_max_volumetric_speed(0.2, 0.4, "0 0 0 0 0 0"), f64::MAX);
    assert_eq!(calc_max_volumetric_speed(0.2, 0.4, "1 2 3 4 5"), f64::MAX);
    assert_eq!(calc_max_volumetric_speed(0.2, 0.4, "1 2 3 4 5 6 7"), f64::MAX);
    // An unconvertible token is dropped, not counted.
    assert_eq!(calc_max_volumetric_speed(1., 1., "1 2 x 3 4 5 6"), 21.);
    assert_eq!(calc_max_volumetric_speed(1., 1., "1  2 3 4 5 6 "), 21.);
    let v = calc_max_volumetric_speed(0.2, 0.4, "1 2 3 4 5 0.5");
    assert!((v - 3.9).abs() < 1e-12, "{v}");
}

// -- extrude_loop: small perimeters and wipe_before_external_loop --------------

/// A closed square loop of one path, `side` mm wide with its lower-left corner
/// at (`at`, `at`), counter-clockwise, starting at that corner.
fn square_loop(role: ExtrusionRole, at: f64, side: f64) -> ExtrusionLoop {
    let mut p = ExtrusionPath::new(role, 0.5, 0.4, 0.2);
    p.polyline = Polyline {
        fitting_result: Vec::new(),
        points: vec![
            Point::new_scale(at, at),
            Point::new_scale(at + side, at),
            Point::new_scale(at + side, at + side),
            Point::new_scale(at, at + side),
            Point::new_scale(at, at),
        ],
    };
    let mut l = ExtrusionLoop::new(crate::extrusion_entity::ExtrusionLoopRole::Default);
    l.paths.push(p);
    l
}

/// The feedrates of every `G1 F..` line, in mm/s.
fn set_speeds(gcode: &str) -> Vec<f64> {
    gcode
        .lines()
        .filter_map(|l| l.strip_prefix("G1 F"))
        .map(|f| f.split_whitespace().next().unwrap().parse::<f64>().unwrap() / 60.)
        .collect()
}

/// `small_perimeter_threshold` is a radius: a loop no longer than the
/// circumference of that circle takes `small_perimeter_speed` -- absolute, a
/// percentage of `outer_wall_speed`, or half of it when 0 -- but only when the
/// caller asked for the role speed (`-1`), and never on an overhang.
#[test]
fn small_perimeter_threshold_selects_the_loops_that_get_the_small_perimeter_speed() {
    use crate::config::FloatOrPercent;
    let speed_of = |role: ExtrusionRole, side: f64, threshold: f64, sps: FloatOrPercent, speed: f64| {
        let mut g = generator_with(&[
            ("small_perimeter_threshold", ConfigOption::Float(threshold)),
            ("small_perimeter_speed", ConfigOption::FloatOrPercent(sps)),
            ("outer_wall_speed", ConfigOption::Float(30.)),
            ("inner_wall_speed", ConfigOption::Float(60.)),
            ("bridge_speed", ConfigOption::Float(25.)),
        ]);
        g.set_last_pos(Point::new_scale(0., 0.));
        set_speeds(&g.extrude_loop(&square_loop(role, 0., side), "perimeter", speed))
    };
    let zero = FloatOrPercent::new(0., false);
    let abs10 = FloatOrPercent::new(10., false);
    // A 2 mm square is 8 mm around; a 2 mm radius circle is 12.57 mm around.
    assert_eq!(
        speed_of(ExtrusionRole::ExternalPerimeter, 2., 2., zero, -1.),
        vec![15.]
    );
    assert_eq!(
        speed_of(ExtrusionRole::Perimeter, 2., 2., zero, -1.),
        vec![15.],
        "any wall, outer-wall based"
    );
    assert_eq!(speed_of(ExtrusionRole::Perimeter, 2., 2., abs10, -1.), vec![10.]);
    assert_eq!(
        speed_of(
            ExtrusionRole::Perimeter,
            2.,
            2.,
            FloatOrPercent::new(50., true),
            -1.
        ),
        vec![15.]
    );
    assert_eq!(
        speed_of(ExtrusionRole::Perimeter, 2., 1., abs10, -1.),
        vec![60.],
        "8 mm > 6.28 mm"
    );
    assert_eq!(
        speed_of(ExtrusionRole::Perimeter, 2., 0., abs10, -1.),
        vec![60.],
        "the default threshold"
    );
    assert_eq!(
        speed_of(ExtrusionRole::Perimeter, 2., 2., abs10, 40.),
        vec![40.],
        "an explicit speed"
    );
    assert_eq!(
        speed_of(ExtrusionRole::OverhangPerimeter, 2., 2., abs10, -1.),
        vec![25.],
        "an overhang"
    );
}

/// `wipe_before_external_loop` (GCode.cpp:5325-5395): with a neighbouring
/// inner wall inside a nozzle diameter of the de-retraction point, the outer
/// wall starts with a travel to that point inside the part and a non-extruding
/// move onto the seam. Without a neighbour -- a lone wall, or one too far in --
/// or with the option off, nothing changes.
#[test]
fn wipe_before_external_loop_steps_inside_before_the_seam() {
    let outer = square_loop(ExtrusionRole::ExternalPerimeter, 0., 10.);
    let emit = |on: bool, region: &[ExtrusionEntity]| {
        let mut g = generator_with(&[("wipe_before_external_loop", ConfigOption::Bool(on))]);
        g.set_last_pos(Point::new_scale(5., 5.));
        g.extrude_loop_ex(&outer, "perimeter", -1., region, None)
    };
    let near = [
        ExtrusionEntity::Loop(outer.clone()),
        ExtrusionEntity::Loop(square_loop(ExtrusionRole::Perimeter, 0.45, 9.1)),
    ];
    let far = [
        ExtrusionEntity::Loop(outer.clone()),
        ExtrusionEntity::Loop(square_loop(ExtrusionRole::Perimeter, 2., 6.)),
    ];
    let off = emit(false, &near);
    let on = emit(true, &near);
    // The seam is the loop's first point (0, 0). The 0.04 mm seam gap leaves
    // the last point at (0, 0.04), so the step runs 0.4 mm up the left edge and
    // is turned a third of the 90 degree corner, -30 degrees, into the part:
    // (0.4 sin 30, 0.4 cos 30) = (0.2, 0.34641).
    let first = |g: &str| g.lines().next().unwrap().to_owned();
    assert!(first(&on).starts_with("G1 X.2 Y.346 "), "{on}");
    assert!(first(&off).starts_with("G1 X0 Y0 "), "{off}");
    let dry_moves_to_the_seam = |g: &str| {
        g.lines()
            .filter(|l| l.starts_with("G1 X0 Y0") && !l.contains(" E"))
            .count()
    };
    assert_eq!(dry_moves_to_the_seam(&on), 1, "{on}");
    assert_eq!(
        on.matches(" E").count(),
        off.matches(" E").count(),
        "the move must not extrude"
    );
    assert_eq!(emit(true, &far), off, "no inner wall within a nozzle diameter");
    assert_eq!(emit(true, &near[..1]), off, "a lone wall");
    let inner = square_loop(ExtrusionRole::Perimeter, 0.45, 9.1);
    let mut g = generator_with(&[("wipe_before_external_loop", ConfigOption::Bool(true))]);
    g.set_last_pos(Point::new_scale(5., 5.));
    let mut g_off = generator_with(&[("wipe_before_external_loop", ConfigOption::Bool(false))]);
    g_off.set_last_pos(Point::new_scale(5., 5.));
    assert_eq!(
        g.extrude_loop_ex(&inner, "perimeter", -1., &near, None),
        g_off.extrude_loop_ex(&inner, "perimeter", -1., &near, None),
        "inner walls are never stepped into"
    );
}

// -- the skirt ladder: skirt_height, draft shield, start angle -----------------

/// `Skirt::find_start_point`: the point at `start_angle` degrees on the circle
/// through the corners of the loop's bounding box.
#[test]
fn skirt_find_start_point_walks_the_bounding_circle() {
    let l = square_loop(ExtrusionRole::Skirt, 0., 10.);
    let at = |deg: f32| skirt_find_start_point(&l, deg);
    // Centre (5, 5), radius 5 * sqrt(2).
    assert_eq!(at(-135.), Point::new_scale(0., 0.));
    assert_eq!(at(45.), Point::new_scale(10., 10.));
    assert_eq!(at(135.), Point::new_scale(0., 10.));
    let east = at(0.);
    assert_eq!(east.y, Point::new_scale(0., 5.).y);
    assert_eq!(east.x, (5e6 + 50_f64.sqrt() * 1e6).round() as CoordT);
}

mod skirt_ladder_end_to_end {
    use super::end_to_end::{calibration_cube_model, ender3_s1_config};
    use super::*;
    use crate::print::Print;
    use crate::print_config::DraftShield;

    fn export_with(options: &[(&str, ConfigOption)]) -> String {
        let mut config = ender3_s1_config();
        for (k, v) in options {
            config.set_key_value(k, v.clone());
        }
        let model = calibration_cube_model();
        let mut print = Print::new();
        print.apply(&model, config);
        let err = print.validate(None);
        assert!(err.is_empty(), "validate: {}", err.string);
        print.process().expect("process");
        GCodeGenerator::new()
            .export_to_string(&print)
            .expect("export_to_string")
    }

    /// The motion commands of the file as (layer, role, from, to, extruding),
    /// the role taken from the `;TYPE:` tags and the layer from `;LAYER_CHANGE`.
    fn moves(gcode: &str) -> Vec<(usize, String, (f64, f64), (f64, f64), bool)> {
        let (mut layer, mut role) = (0usize, String::new());
        let (mut x, mut y) = (0f64, 0f64);
        let mut seen_layer = false;
        let mut out = Vec::new();
        for line in gcode.lines() {
            if line.starts_with(";LAYER_CHANGE") {
                if seen_layer {
                    layer += 1;
                }
                seen_layer = true;
                continue;
            }
            if let Some(r) = line.strip_prefix(";TYPE:") {
                role = r.to_owned();
                continue;
            }
            let code = line.split(';').next().unwrap().trim();
            if !(code.starts_with("G1 ") || code.starts_with("G0 ")) {
                continue;
            }
            let (mut nx, mut ny, mut e) = (x, y, 0f64);
            for w in code.split_whitespace().skip(1) {
                let v = || w[1..].parse::<f64>().unwrap_or(0.);
                match w.as_bytes()[0] {
                    b'X' => nx = v(),
                    b'Y' => ny = v(),
                    b'E' => e = v(),
                    _ => {}
                }
            }
            out.push((layer, role.clone(), (x, y), (nx, ny), e > 0.));
            x = nx;
            y = ny;
        }
        out
    }

    /// Extruded skirt length per layer, mm.
    fn skirt_mm_per_layer(gcode: &str) -> Vec<f64> {
        let mut out = Vec::new();
        for (layer, role, a, b, extruding) in moves(gcode) {
            if out.len() <= layer {
                out.resize(layer + 1, 0.);
            }
            if extruding && role == "Skirt" {
                out[layer] += ((b.0 - a.0).powi(2) + (b.1 - a.1).powi(2)).sqrt();
            }
        }
        out
    }

    /// `skirt_height` layers get a skirt, each re-flowed to its own height;
    /// before the ladder was ported only layer 0 had one.
    #[test]
    fn skirt_height_lays_the_skirt_on_that_many_layers() {
        let mm = skirt_mm_per_layer(&export_with(&[
            ("skirt_loops", ConfigOption::Int(2)),
            ("skirt_height", ConfigOption::Int(3)),
        ]));
        assert!(mm[0] > 100., "{mm:?}");
        for l in 1..3 {
            assert!((mm[l] - mm[0]).abs() < 0.01 * mm[0], "layer {l}: {mm:?}");
        }
        assert!(mm[3..].iter().all(|&v| v == 0.), "{mm:?}");
    }

    /// The smallest X any extruded skirt move reaches, per layer: the outermost
    /// loop's left edge.
    fn skirt_min_x_per_layer(gcode: &str) -> Vec<f64> {
        let mut out = Vec::new();
        for (layer, role, a, b, extruding) in moves(gcode) {
            if out.len() <= layer {
                out.resize(layer + 1, f64::MAX);
            }
            if extruding && role == "Skirt" {
                out[layer] = out[layer].min(a.0).min(b.0);
            }
        }
        out
    }

    /// A draft shield keeps the skirt going to the top; `single_loop_draft_shield`
    /// reduces every layer above the first to one loop, `loops.second - 1`.
    /// `Print::_make_skirt` reverses the loops so the outermost prints first,
    /// which makes that last one the *innermost* loop.
    #[test]
    fn single_loop_draft_shield_keeps_one_loop_above_the_first_layer() {
        let shield = |single: bool| {
            export_with(&[
                ("skirt_loops", ConfigOption::Int(3)),
                ("skirt_height", ConfigOption::Int(1)),
                ("draft_shield", ConfigOption::enum_value(DraftShield::Enabled)),
                ("single_loop_draft_shield", ConfigOption::Bool(single)),
            ])
        };
        let single_gcode = shield(true);
        let full = skirt_mm_per_layer(&shield(false));
        let single = skirt_mm_per_layer(&single_gcode);
        let min_x = skirt_min_x_per_layer(&single_gcode);
        // Three loops: the innermost sits two spacings inside the outermost.
        assert!(
            min_x[1..]
                .iter()
                .all(|&x| x - min_x[0] > 0.5 && x - min_x[0] < 1.),
            "the one loop kept is the innermost: {min_x:?}"
        );
        let top = full.len() - 1;
        assert!(full[top] > 0.9 * full[0], "the shield reaches the top: {full:?}");
        assert!((single[0] - full[0]).abs() < 1e-6, "layer 0 keeps every loop");
        for l in [1, top / 2, top] {
            let ratio = single[l] / full[l];
            assert!(
                ratio > 0.3 && ratio < 0.4,
                "layer {l}: one loop of three, got {ratio}"
            );
        }
    }

    /// `skirt_start_angle` picks where the first skirt loop starts on layer 0.
    #[test]
    fn skirt_start_angle_moves_the_start_of_the_first_skirt_loop() {
        let start = |deg: f64| {
            moves(&export_with(&[
                ("skirt_loops", ConfigOption::Int(2)),
                ("skirt_start_angle", ConfigOption::Float(deg)),
            ]))
            .into_iter()
            .find(|m| m.1 == "Skirt" && m.4)
            .map(|m| m.2)
            .unwrap()
        };
        // The cube sits at the bed centre; the skirt loop surrounds it.
        let (sw, ne) = (start(-135.), start(45.));
        assert!(sw.0 < ne.0 - 20. && sw.1 < ne.1 - 20., "{sw:?} vs {ne:?}");
    }
}

// -- small-area infill flow compensation ---------------------------------------

/// `GCode::_needSAFC` and the per-move step: the gate, the pattern test with
/// upstream's `&&`/`||` precedence, and the role filter of `modify_flow`.
#[test]
fn small_area_flow_compensation_follows_need_safc() {
    use crate::gcode::small_area_infill_flow_compensator::SmallAreaInfillFlowCompensator;
    use crate::print_config::InfillPattern;
    let model: Vec<String> = [
        "0,0",
        "
0.2,0.4444",
        "
0.4,0.6145",
        "
10,1",
    ]
    .iter()
    .map(|s| (*s).to_owned())
    .collect();
    let make = |on: bool, internal: InfillPattern, bottom: InfillPattern| {
        let mut g = generator_with(&[
            ("small_area_infill_flow_compensation", ConfigOption::Bool(on)),
            (
                "internal_solid_infill_pattern",
                ConfigOption::enum_value(internal),
            ),
            (
                "top_surface_pattern",
                ConfigOption::enum_value(InfillPattern::MonotonicLine),
            ),
            ("bottom_surface_pattern", ConfigOption::enum_value(bottom)),
        ]);
        g.small_area_infill_flow_compensator = Some(SmallAreaInfillFlowCompensator::new(&model));
        g
    };
    let de_of = |g: &GCodeGenerator, role: ExtrusionRole| {
        g.small_area_flow_compensation(&square_path(role), 0.2, 1., "").0
    };
    let g = make(true, InfillPattern::Rectilinear, InfillPattern::Concentric);
    assert!((de_of(&g, ExtrusionRole::SolidInfill) - 0.4444).abs() < 1e-9);
    assert!((de_of(&g, ExtrusionRole::TopSolidInfill) - 0.4444).abs() < 1e-9);
    assert_eq!(de_of(&g, ExtrusionRole::InternalInfill), 1., "not a SAFC role");
    assert_eq!(
        de_of(&g, ExtrusionRole::BottomSurface),
        1.,
        "concentric bottom, above layer 0"
    );
    assert_eq!(
        de_of(
            &make(false, InfillPattern::Rectilinear, InfillPattern::Monotonic),
            ExtrusionRole::SolidInfill
        ),
        1.,
        "the gate"
    );
    assert_eq!(
        de_of(
            &make(true, InfillPattern::Gyroid, InfillPattern::Concentric),
            ExtrusionRole::SolidInfill
        ),
        1.,
        "a curved internal solid pattern"
    );
    // On layer 0 a line-pattern bottom surface admits every role -- including
    // a solid infill whose own pattern is not a line pattern.
    let mut g = make(true, InfillPattern::Gyroid, InfillPattern::Monotonic);
    g.layer_index = 0;
    assert!((de_of(&g, ExtrusionRole::BottomSurface) - 0.4444).abs() < 1e-9);
    assert!((de_of(&g, ExtrusionRole::SolidInfill) - 0.4444).abs() < 1e-9);
    // No compensator: nothing, whatever the switch says.
    let mut g = make(true, InfillPattern::Rectilinear, InfillPattern::Monotonic);
    g.small_area_infill_flow_compensator = None;
    assert_eq!(de_of(&g, ExtrusionRole::SolidInfill), 1.);
}

/// `file_start_gcode` (GCode.cpp:2482-2493), new with the v2.3.2 pin, and the
/// two `GCodeProcessor` tags it binds.
///
/// The defect these pin: the option was baselined `gcode-text-only` in
/// `docs/OPTIONS.md`, so nothing emitted it. Wiring it is eight lines, but the
/// `{print_time_sec}` and `{used_filament_length}` it advertises are rendered as
/// `@PRINT_TIME_SEC@` / `@USED_FILAMENT_LENGTH@` and substituted only after the
/// whole file has been replayed -- so emitting it without the substitution
/// would have shipped the placeholder text to a printer.
#[cfg(test)]
mod file_start_gcode {
    use super::end_to_end::{calibration_cube_model, ender3_s1_config};
    use crate::config::ConfigOption;
    use crate::gcode::export::GCodeGenerator;
    use crate::print::Print;
    use crate::print_config::DynamicPrintConfig;

    fn config_with(template: &str) -> DynamicPrintConfig {
        let mut c = ender3_s1_config();
        c.set_key_value("file_start_gcode", ConfigOption::String(template.to_string()));
        c
    }

    fn processed(config: DynamicPrintConfig) -> Print {
        let model = calibration_cube_model();
        let mut print = Print::new();
        let is_bbl = crate::pipeline::is_bbl_vendor_preset(&config, std::path::Path::new(""));
        print.apply(&model, config);
        print.set_bbl_printer(is_bbl);
        let err = print.validate(None);
        assert!(err.is_empty(), "validate: {}", err.string);
        print.process().expect("process");
        print
    }

    fn scratch(name: &str) -> std::path::PathBuf {
        let d = std::env::temp_dir().join(format!(
            "slic3d_fsg_{}_{}_{:?}",
            name,
            std::process::id(),
            std::thread::current().id()
        ));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).expect("scratch dir");
        d
    }

    #[test]
    fn the_template_is_the_very_first_thing_in_the_file() {
        let print = processed(config_with("; metadata line\n"));
        let gcode = GCodeGenerator::new().export_to_string(&print).expect("export");
        let first = gcode.lines().next().expect("a first line");
        assert_eq!(
            first, "; metadata line",
            "file_start_gcode goes out before `; generated by`, got {first:?}"
        );
        // And it is the only copy: exactly one render, not one per layer. The
        // `; file_start_gcode = ; metadata line` row of the CONFIG_BLOCK footer
        // is a different line, so count whole lines.
        assert_eq!(gcode.lines().filter(|l| *l == "; metadata line").count(), 1);
    }

    #[test]
    fn an_empty_template_writes_nothing_at_all() {
        let print = processed(config_with(""));
        let gcode = GCodeGenerator::new().export_to_string(&print).expect("export");
        assert!(
            gcode.starts_with("; generated by OrcaSlicer"),
            "an empty template must not even add a blank line: {:?}",
            &gcode[..40.min(gcode.len())]
        );
    }

    /// `file.writeln`: the newline is added only when the render lacks one, so a
    /// template that already ends in `\n` does not gain a blank line.
    #[test]
    fn the_trailing_newline_is_added_once_either_way() {
        for templ in ["; a", "; a\n"] {
            let print = processed(config_with(templ));
            let gcode = GCodeGenerator::new().export_to_string(&print).expect("export");
            assert!(
                gcode.starts_with("; a\n; generated by OrcaSlicer"),
                "{templ:?} produced {:?}",
                &gcode[..40.min(gcode.len())]
            );
        }
    }

    /// `export_to_string` alone leaves the tags in place -- it has no statistics
    /// to put there yet -- and `do_export` replaces them with numbers, because
    /// it has replayed the file first.
    #[test]
    fn the_two_variables_are_tags_until_do_export_substitutes_them() {
        let templ = "; T={print_time_sec} L={used_filament_length}\n";

        let print = processed(config_with(templ));
        let raw = GCodeGenerator::new().export_to_string(&print).expect("export");
        assert_eq!(
            raw.lines().next().unwrap(),
            "; T=@PRINT_TIME_SEC@ L=@USED_FILAMENT_LENGTH@",
            "the template must render to the processor's tags, not to 0"
        );

        let path = scratch("sub").join("out.gcode");
        let result = GCodeGenerator::new().do_export(&print, &path).expect("do_export");
        let written = std::fs::read_to_string(&path).expect("the written file");
        let first = written.lines().next().unwrap();
        assert!(
            !first.contains('@'),
            "do_export must substitute both tags, got {first:?}"
        );

        // The numbers are the statistics the same run computed, to 2 decimals.
        let stats = result
            .print_statistics
            .mode(crate::gcode::gcode_processor::result::ETimeMode::Normal);
        let mm: f64 = result.filament_used_mm().iter().sum();
        assert!(
            stats.time > 0.0 && mm > 0.0,
            "the cube has to take time and filament"
        );
        assert_eq!(
            first,
            format!("; T={:.2} L={:.2}", stats.time, mm / 1000.0),
            "substituted values must be the print time in seconds and the length in metres"
        );
    }
}

/// The timelapse stop's own text (`insert_timelapse_gcode`,
/// GCode.cpp:4901-4960) and the `;_SET_FAN_SPEED_CHANGING_LAYER` marker
/// (GCode.cpp:4472).
///
/// The defect these pin: `insert_timelapse_gcode` returned `String::new()` and
/// nothing wrote the fan-speed marker, so every BBL export was missing one
/// `SKIPPABLE` block and one marker per layer -- 60 of each on the `M10-P13`
/// ground truth, which emits 61 `; SKIPPABLE_START` (60 layers plus the
/// `CONFIG_BLOCK` row that echoes the template) and 60 markers.
///
/// `TimelapsePosPicker` was recorded as the blocker. It was not: of v2.3.2's
/// machine profiles exactly two (`Bambu Lab H2D`, `Bambu Lab H2D Pro`)
/// reference any of `timelapse_pos_x` / `timelapse_pos_y` /
/// `has_timelapse_safe_pos`, and the corpus is 51 P1S + 5 Ender-3 S1. See
/// `GCodeGenerator::insert_timelapse_gcode`.
#[cfg(test)]
mod timelapse_template {
    use super::end_to_end::{ender3_s1_config, export, p1s_config};
    use crate::config::ConfigOption;
    use crate::print_config::DynamicPrintConfig;

    /// The 20 mm cube at 0.20 mm: 100 layers, so 100 stops and 100 markers.
    const LAYERS: usize = 100;

    fn count_lines(gcode: &str, exact: &str) -> usize {
        gcode.lines().filter(|l| *l == exact).count()
    }

    #[test]
    fn a_bbl_export_carries_one_timelapse_block_and_one_marker_per_layer() {
        let gcode = export(p1s_config());
        assert_eq!(
            count_lines(&gcode, "; SKIPPABLE_START"),
            LAYERS,
            "one timelapse stop per layer"
        );
        assert_eq!(count_lines(&gcode, "; SKIPPABLE_END"), LAYERS);
        assert_eq!(count_lines(&gcode, "; SKIPTYPE: timelapse"), LAYERS);
        assert_eq!(
            count_lines(&gcode, ";_SET_FAN_SPEED_CHANGING_LAYER"),
            LAYERS,
            "the marker is unconditional, one per layer"
        );
    }

    /// The whole rendered block, against the one the OrcaSlicer 2.3.2 ground
    /// truth writes for a `timelapse_type = 0` P1S layer
    /// (`M10_P13_dome_PLA_11m40s.gcode:917-928`). The oddities are the
    /// template's and must survive: the `{if ...}` line leaves a bare leading
    /// space before its comment, and the `{endif}` line leaves a blank line.
    #[test]
    fn the_rendered_block_matches_the_ground_truths_text() {
        let gcode = export(p1s_config());
        let lines: Vec<&str> = gcode.lines().collect();
        let at = lines
            .iter()
            .position(|l| *l == "; SKIPPABLE_START")
            .expect("a timelapse block");
        let block: Vec<&str> = lines[at - 1..at + 11].to_vec();
        assert_eq!(
            block,
            vec![
                ";========Date 20250206========",
                "; SKIPPABLE_START",
                "; SKIPTYPE: timelapse",
                "M622.1 S1 ; for prev firmware, default turned on",
                "M1002 judge_flag timelapse_record_flag",
                "M622 J1",
                " ; timelapse without wipe tower",
                "M971 S11 C10 O0",
                "M1004 S5 P1  ; external shutter",
                "",
                "M623",
                "; SKIPPABLE_END",
            ]
        );
    }

    /// `;_SET_FAN_SPEED_CHANGING_LAYER` goes out *after* `layer_change_gcode`
    /// and *before* the timelapse stop, which is the order the ground truth
    /// has (`M991 S0 P0`, then the marker, then `; SKIPPABLE_START`).
    #[test]
    fn the_marker_sits_between_the_layer_change_gcode_and_the_stop() {
        let gcode = export(p1s_config());
        let lines: Vec<&str> = gcode.lines().collect();
        let marker = lines
            .iter()
            .position(|l| *l == ";_SET_FAN_SPEED_CHANGING_LAYER")
            .expect("the marker");
        // The P1S `layer_change_gcode` ends with `M991 S0 P<n> ;notify layer change`.
        let notify = lines[..marker]
            .iter()
            .rposition(|l| l.starts_with("M991 S0 P"))
            .expect("the layer-change notify line");
        let stop = lines[marker..]
            .iter()
            .position(|l| *l == "; SKIPPABLE_START")
            .expect("the stop after the marker");
        assert!(notify < marker, "the marker follows layer_change_gcode");
        assert!(stop > 0, "the stop follows the marker");
    }

    /// A machine with an empty `time_lapse_gcode` -- the Ender-3 S1 fixture --
    /// still gets the marker, which is unconditional, and no stop.
    #[test]
    fn a_machine_without_a_template_gets_the_marker_but_no_stop() {
        let gcode = export(ender3_s1_config());
        assert_eq!(count_lines(&gcode, ";_SET_FAN_SPEED_CHANGING_LAYER"), LAYERS);
        assert_eq!(count_lines(&gcode, "; SKIPPABLE_START"), 0);
    }

    /// The non-BBL site (GCode.cpp:4450-4458): a machine that is *not* a Bambu
    /// Lab printer renders the template right after the layer change.
    ///
    /// **Preserved quirk.** It renders *twice* per layer on the Ender-3 S1
    /// fixture, and that is upstream's own behaviour, not a double-emission
    /// here. The two sites are independent: the `!is_BBL_Printer()` one at
    /// GCode.cpp:4450, and the traditional stop, whose gate
    /// (`need_insert_timelapse_gcode_for_traditional`, GCode.cpp:4433-4435) is
    /// `(is_BBL_Printer() || !time_lapse_gcode.empty())` **and**
    /// `(is_i3_printer || is_multi_extruder)` -- and the Ender-3 S1 is
    /// `printer_structure = i3`. Neither gate excludes the other, so a non-BBL
    /// i3 printer with a template gets both.
    #[test]
    fn a_non_bbl_machine_renders_the_template_at_the_layer_change() {
        let mut cfg: DynamicPrintConfig = ender3_s1_config();
        cfg.set_key_value(
            "time_lapse_gcode",
            ConfigOption::String("; a non-bbl stop at {layer_num}\n".to_string()),
        );
        let gcode = export(cfg);
        assert_eq!(
            gcode
                .lines()
                .filter(|l| l.starts_with("; a non-bbl stop at "))
                .count(),
            2 * LAYERS,
            "the layer-change site and the traditional stop both fire on an i3"
        );
        // `layer_num` is the generator's layer index, so the first layer's
        // render says 0 and they are all distinct.
        assert!(
            gcode.contains("; a non-bbl stop at 0\n"),
            "layer_num must be bound"
        );
        assert!(gcode.contains(&format!("; a non-bbl stop at {}\n", LAYERS - 1)));
    }

    /// `layer_change_gcode` is offered `most_used_physical_extruder_id`
    /// (GCode.cpp:4462) but **not** `max_layer_z`: upstream writes `max_layer_z`
    /// into the override on the line after the render returns, so it never
    /// reaches the template.
    #[test]
    fn layer_change_gcode_gets_the_physical_extruder_but_not_max_layer_z() {
        let mut cfg = ender3_s1_config();
        cfg.set_key_value(
            "layer_change_gcode",
            ConfigOption::String("; e={most_used_physical_extruder_id}\n".to_string()),
        );
        let gcode = export(cfg);
        assert_eq!(
            gcode.lines().filter(|l| *l == "; e=0").count(),
            LAYERS,
            "most_used_physical_extruder_id must render, got {:?}",
            gcode
                .lines()
                .filter(|l| l.starts_with("; e=") || l.contains("Failed processing"))
                .take(3)
                .collect::<Vec<_>>()
        );

        // And `max_layer_z` does not resolve, so the render fails and
        // `check_placeholder_parser_failed` turns the whole export into an
        // error -- which is what upstream does with a template it cannot
        // process too.
        let mut cfg = ender3_s1_config();
        cfg.set_key_value(
            "layer_change_gcode",
            ConfigOption::String("; z={max_layer_z}\n".to_string()),
        );
        let err = export_err(cfg);
        assert!(
            err.contains("layer_change_gcode") && err.contains("Not a variable name: max_layer_z"),
            "max_layer_z must NOT resolve in layer_change_gcode \
             (GCode.cpp:4469 writes it only after the render returns): {err}"
        );

        // The same template does resolve where upstream offers the variable.
        let mut cfg = ender3_s1_config();
        cfg.set_key_value(
            "before_layer_change_gcode",
            ConfigOption::String("; z={max_layer_z}\n".to_string()),
        );
        let gcode = export(cfg);
        assert_eq!(
            gcode.lines().filter(|l| l.starts_with("; z=")).count(),
            LAYERS,
            "before_layer_change_gcode is given max_layer_z (GCode.cpp:4420)"
        );
    }

    /// `export` panics on a failed template; this returns the message instead.
    fn export_err(config: DynamicPrintConfig) -> String {
        use crate::gcode::export::GCodeGenerator;
        use crate::print::Print;

        let model = super::end_to_end::calibration_cube_model();
        let mut print = Print::new();
        let is_bbl = crate::pipeline::is_bbl_vendor_preset(&config, std::path::Path::new(""));
        print.apply(&model, config);
        print.set_bbl_printer(is_bbl);
        assert!(print.validate(None).is_empty());
        print.process().expect("process");
        match GCodeGenerator::new().export_to_string(&print) {
            Ok(_) => panic!("the export was expected to fail"),
            Err(e) => format!("{e:?}"),
        }
    }
}

/// `custom_gcode_sets_temperature` (GCode.cpp:515-575), the parser that decides
/// whether the exporter has to write the first layer's temperatures itself.
#[cfg(test)]
mod custom_gcode_sets_temperature {
    use crate::gcode::export::custom_gcode_sets_temperature as f;

    #[test]
    fn an_m140_with_a_value_is_found_and_its_value_read() {
        assert_eq!(f("M140 S55 ;set bed temp\n", 140, 190, false), (true, 55));
        assert_eq!(f("M190 S60\n", 140, 190, false), (true, 60));
    }

    /// An `M`-code counts as soon as its number matches, before any `S` word is
    /// parsed -- so a bare `M140` is "set by G-code" with no temperature.
    #[test]
    fn a_bare_mcode_counts_but_reports_no_temperature() {
        assert_eq!(f("M140\n", 140, 190, false), (true, -1));
    }

    #[test]
    fn an_unrelated_mcode_or_a_comment_is_not_a_match() {
        assert_eq!(f("M104 S220\n", 140, 190, false), (false, -1));
        assert_eq!(f("; M140 S55\n", 140, 190, false), (false, -1));
        assert_eq!(f("", 140, 190, false), (false, -1));
        // The `S` must be on the M-code's own line.
        assert_eq!(f("M140 ; a comment\nS55\n", 140, 190, false), (true, -1));
    }

    /// Other words on the line are skipped, and the last `S` wins.
    #[test]
    fn words_before_the_s_are_skipped() {
        assert_eq!(f("M140 P0 S55 R1\n", 140, 190, false), (true, 55));
        assert_eq!(f("M140 S10 S55\n", 140, 190, false), (true, 55));
        assert_eq!(f("   \tM140 S55\n", 140, 190, false), (true, 55));
    }

    /// `include_g10` is the RepRapFirmware dialect. A `G10` counts only once an
    /// `S` value has been parsed -- "G10 can be used for other reasons" -- where
    /// an `M` counts on its code alone.
    #[test]
    fn g10_counts_only_with_a_value_and_only_when_requested() {
        assert_eq!(f("G10 S200\n", 104, 109, true), (true, 200));
        assert_eq!(f("G10 P0\n", 104, 109, true), (false, -1));
        assert_eq!(f("G10 S200\n", 104, 109, false), (false, -1));
    }

    /// Only the *first* matching line's temperature is not special: the parser
    /// keeps walking, so a later line overwrites it.
    #[test]
    fn the_last_matching_line_wins() {
        assert_eq!(f("M140 S55\nG1 X1\nM190 S70\n", 140, 190, false), (true, 70));
    }
}

/// `process_layer`'s `!first_layer && !m_second_layer_things_done` block
/// (GCode.cpp:4562-4608), and the `_print_first_layer_bed_temperature` priming
/// it depends on (GCode.cpp:3887-3913).
///
/// Every expectation below was checked against OrcaSlicer 2.3.2 itself with
/// `tools/orca_oracle.py` on profiles that make each piece fire; the corpus
/// cannot see any of it except the acceleration reset, because no fixture
/// changes a temperature or sets `scan_first_layer`.
#[cfg(test)]
mod second_layer_things {
    use super::end_to_end::{export, p1s_config};
    use crate::config::ConfigOption;
    use crate::print_config::DynamicPrintConfig;

    fn with(pairs: &[(&str, ConfigOption)]) -> DynamicPrintConfig {
        let mut c = p1s_config();
        for (k, v) in pairs {
            c.set_key_value(k, v.clone());
        }
        c
    }

    fn count(gcode: &str, exact: &str) -> usize {
        gcode.lines().filter(|l| *l == exact).count()
    }

    /// The nozzle transition: `nozzle_temperature` differs from
    /// `nozzle_temperature_initial_layer`, so the second layer re-commands it.
    /// Oracle (`--set filament:nozzle_temperature=215
    /// --set filament:nozzle_temperature_initial_layer=240`):
    /// `M104 S215 ; set nozzle temperature`, once.
    #[test]
    fn the_nozzle_temperature_is_re_commanded_once_at_the_second_layer() {
        let gcode = export(with(&[
            ("nozzle_temperature", ConfigOption::ints(vec![215])),
            ("nozzle_temperature_initial_layer", ConfigOption::ints(vec![240])),
        ]));
        assert_eq!(
            count(&gcode, "M104 S215 ; set nozzle temperature"),
            1,
            "exactly one transition, on the second layer"
        );

        // Equal temperatures: nothing to transition to.
        let gcode = export(with(&[
            ("nozzle_temperature", ConfigOption::ints(vec![240])),
            ("nozzle_temperature_initial_layer", ConfigOption::ints(vec![240])),
        ]));
        assert_eq!(count(&gcode, "M104 S240 ; set nozzle temperature"), 0);

        // `temperature > 0` is the other guard.
        let gcode = export(with(&[
            ("nozzle_temperature", ConfigOption::ints(vec![0])),
            ("nozzle_temperature_initial_layer", ConfigOption::ints(vec![240])),
        ]));
        assert_eq!(count(&gcode, "M104 S0 ; set nozzle temperature"), 0);
    }

    /// The bed reset, and the priming that keeps it honest.
    ///
    /// Oracle (`--set filament:hot_plate_temp=45
    /// --set filament:hot_plate_temp_initial_layer=65`): one
    /// `M140 S45 ; set bed temperature` at the second layer. With the two equal
    /// -- which is every fixture -- the oracle emits *nothing*, because
    /// `_print_first_layer_bed_temperature` primed the writer with the value the
    /// start template already wrote.
    #[test]
    fn the_bed_is_reset_only_when_it_actually_changes() {
        // The plate type picks which key pair is read. The fixture does not set
        // `curr_bed_type`, so it is the default `Cool Plate` here, where the
        // oracle probe ran on `High Temp Plate` (`hot_plate_temp`); the
        // mechanism is the same pair of keys either way.
        let plate = (
            "curr_bed_type",
            ConfigOption::enum_value(crate::print_config::BedType::Pc),
        );
        let gcode = export(with(&[
            plate.clone(),
            ("cool_plate_temp", ConfigOption::ints(vec![45])),
            ("cool_plate_temp_initial_layer", ConfigOption::ints(vec![65])),
        ]));
        assert_eq!(count(&gcode, "M140 S45 ; set bed temperature"), 1);

        let gcode = export(with(&[
            plate,
            ("cool_plate_temp", ConfigOption::ints(vec![55])),
            ("cool_plate_temp_initial_layer", ConfigOption::ints(vec![55])),
        ]));
        assert_eq!(
            count(&gcode, "M140 S55 ; set bed temperature"),
            0,
            "the writer was primed by _print_first_layer_bed_temperature, so this is a no-op"
        );
        // The start template's own line is still there, and is the only one.
        assert_eq!(
            gcode.lines().filter(|l| l.starts_with("M140 S")).count(),
            2,
            "the template's M140 and the end G-code's M140 S0, nothing else"
        );
    }

    /// The acceleration and jerk resets, both gated on the *initial-layer*
    /// override having been non-zero as well. The P1S fixture has
    /// `default_acceleration = 10000`, `initial_layer_acceleration = 500`,
    /// `default_jerk = 0` and `initial_layer_jerk = 9`, so the oracle's own
    /// corpus files reset the acceleration at the second layer and never the
    /// jerk -- `M1_P1_calibration_cube_20mm_PLA_15m26s.gcode` has
    /// `;_SET_FAN_SPEED_CHANGING_LAYER` followed by `M204 S10000`.
    #[test]
    fn the_acceleration_and_jerk_resets_follow_their_initial_layer_overrides() {
        let gcode = export(p1s_config());
        let lines: Vec<&str> = gcode.lines().collect();
        // The second layer's marker is the second one in the file.
        let marker = lines
            .iter()
            .enumerate()
            .filter(|(_, l)| **l == ";_SET_FAN_SPEED_CHANGING_LAYER")
            .nth(1)
            .expect("a second layer")
            .0;
        assert_eq!(
            lines[marker + 1],
            "M204 S10000",
            "the reset is the first thing after the marker on layer 2"
        );
        // `default_jerk = 0` in the fixture, so no M205 goes with it.
        assert!(!lines[marker + 2].starts_with("M205 "), "{:?}", lines[marker + 2]);

        // Both jerks set: the oracle emits `M205 X7 Y7 Z3 E2.5` right after the
        // acceleration reset (`--set process:default_jerk=7
        // --set process:initial_layer_jerk=9`).
        let gcode = export(with(&[
            ("default_jerk", ConfigOption::Float(7.0)),
            ("initial_layer_jerk", ConfigOption::Float(9.0)),
        ]));
        let lines: Vec<&str> = gcode.lines().collect();
        let marker = lines
            .iter()
            .enumerate()
            .filter(|(_, l)| **l == ";_SET_FAN_SPEED_CHANGING_LAYER")
            .nth(1)
            .expect("a second layer")
            .0;
        assert_eq!(lines[marker + 1], "M204 S10000");
        assert_eq!(lines[marker + 2], "M205 X7 Y7 Z3 E2.5");

        // `initial_layer_acceleration = 0`: the first layer never left
        // `default_acceleration`, so there is nothing to undo and the reset is
        // skipped -- the next line is the Z move instead.
        let gcode = export(with(&[("initial_layer_acceleration", ConfigOption::Float(0.0))]));
        let lines: Vec<&str> = gcode.lines().collect();
        let marker = lines
            .iter()
            .enumerate()
            .filter(|(_, l)| **l == ";_SET_FAN_SPEED_CHANGING_LAYER")
            .nth(1)
            .expect("a second layer")
            .0;
        assert!(
            !lines[marker + 1].starts_with("M204 "),
            "the gate did not hold: {:?}",
            &lines[marker + 1..marker + 3]
        );
    }

    /// `scan_first_layer` on a Bambu Lab printer. Oracle
    /// (`--set machine:scan_first_layer=1`): `M976 S1 P1 ; scan model before
    /// printing 2nd layer` then `M400 P100`, between the marker and the
    /// acceleration reset, once.
    #[test]
    fn scan_first_layer_inspects_before_the_second_layer() {
        let gcode = export(with(&[("scan_first_layer", ConfigOption::Bool(true))]));
        let lines: Vec<&str> = gcode.lines().collect();
        let at = lines
            .iter()
            .position(|l| *l == "M976 S1 P1 ; scan model before printing 2nd layer")
            .expect("the inspection pass");
        assert_eq!(lines[at + 1], "M400 P100");
        assert_eq!(lines[at - 1], ";_SET_FAN_SPEED_CHANGING_LAYER");
        assert_eq!(
            count(&gcode, "M976 S1 P1 ; scan model before printing 2nd layer"),
            1,
            "once, not once per layer"
        );

        // Off by default in the fixture.
        assert_eq!(
            count(
                &export(p1s_config()),
                "M976 S1 P1 ; scan model before printing 2nd layer"
            ),
            0
        );
    }
}
