//! `Print::_make_wipe_tower` (BBL generator) end to end against an OrcaSlicer
//! 2.3.2 oracle.
//!
//! The fixture `tests/fixtures/wipe_tower/two_cubes_P1S_PLA_PLA_prime_tower.gcode`
//! was produced by `tools/orca_oracle.py` (see `tests/fixtures/wipe_tower/README.md`
//! for the exact command): two 20 mm cubes on a Bambu Lab P1S, the first on
//! filament 1 and the second on filament 2, prime tower on.
//!
//! `gcode::wipe_tower`'s own tests drive the generator from a hand-built plan
//! and match every tower line of this oracle. These tests go through `Print`:
//! slicing two objects, `ToolOrdering`, `WipingExtrusions` and
//! `_make_wipe_tower`, and still match every tower line.
//!
//! History: they were `#[ignore]`d until `perimeter_generator` read the wall
//! filament's nozzle through `get_at` (f097a12) and `print_object` indexed its
//! per-object region lists by the per-object id (51775a1).

use crate::config::ConfigOption;
use crate::gcode::wipe_tower::test_oracle::{
    assert_same_lines, is_tower_line, oracle_dynamic_config, oracle_tower_lines, our_tower_lines,
};
use crate::model::{LoadStrategy, Model};
use crate::point::{Vec2f, Vec3d};
use crate::print::Print;
use crate::print_config::DynamicPrintConfig;
use std::collections::BTreeMap;
use std::path::PathBuf;

fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn oracle_gcode() -> String {
    let path = repo_root().join("tests/fixtures/wipe_tower/two_cubes_P1S_PLA_PLA_prime_tower.gcode");
    std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()))
}

/// The config OrcaSlicer actually sliced with: every `; key = value` of the
/// oracle's CONFIG_BLOCK over the full default config.
fn oracle_config(gcode: &str) -> DynamicPrintConfig {
    oracle_dynamic_config(gcode)
}

/// Two calibration cubes where the oracle placed them: two objects, filament 1
/// centred at (117, 128) and filament 2 at (139, 128), exactly as the OrcaSlicer
/// CLI arranged the two STLs. (The object G-code's Y is 2 mm lower because the
/// P1S `extruder_offset` is `0x2`.)
fn two_cube_model() -> Model {
    let path = repo_root().join("tests/fixtures/accuracy_validation/M1_calibration_cube_20mm.stl");
    let mut model = Model::read_from_file(&path, None, None, LoadStrategy::add_default_instances())
        .unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let first = model.objects[0].clone();
    model.add_object_from(&first);
    for (i, (x, extruder)) in [(117.0, 1), (139.0, 2)].into_iter().enumerate() {
        let obj = &mut model.objects[i];
        if obj.instances.is_empty() {
            obj.add_instance();
        }
        obj.config.set_key_value("extruder", ConfigOption::Int(extruder));
        obj.ensure_on_bed(false);
        let c = obj.bounding_box_exact().center();
        obj.translate_instances(Vec3d::new(x - c.x, 128.0 - c.y, 0.0));
    }
    model
}

fn sliced_print(gcode: &str) -> Print {
    let model = two_cube_model();
    let mut print = Print::new();
    // Upstream's CLI sets this from `printer_model` (OrcaSlicer.cpp:5891-5904).
    print.set_bbl_printer(true);
    print.apply(&model, oracle_config(gcode));
    let err = print.validate(None);
    assert!(err.is_empty(), "validate: {}", err.string);
    print.process().expect("process");
    print
}

#[test]
fn the_print_plans_one_tool_change_per_layer_like_orca() {
    let gcode = oracle_gcode();
    let print = sliced_print(&gcode);
    let wtd = print.wipe_tower_data();

    let oracle_changes = gcode.matches("; CP TOOLCHANGE START").count();
    let ours: usize = wtd
        .tool_changes
        .iter()
        .flatten()
        .map(|t| t.gcode.matches("; CP TOOLCHANGE START").count())
        .sum();
    assert_eq!(oracle_changes, 100, "the fixture is the two-cube oracle");
    assert_eq!(ours, oracle_changes, "tool changes on the tower");
    assert_eq!(wtd.number_of_toolchanges, 100);
    assert_eq!(wtd.tool_changes.len(), 100, "one result vector per tower layer");
    assert!(wtd.final_purge.is_some());
}

#[test]
fn the_print_tower_matches_the_orca_oracle_line_for_line() {
    let gcode = oracle_gcode();
    let print = sliced_print(&gcode);
    let config = print.config();
    let wtd = print.wipe_tower_data();
    let translation = Vec2f::new(
        config.wipe_tower_x()[0] as f32 + wtd.rib_offset.x,
        config.wipe_tower_y()[0] as f32 + wtd.rib_offset.y,
    );
    let angle = config.wipe_tower_rotation_angle() as f32 / 180.0 * std::f32::consts::PI;
    let off = config.extruder_offset()[0];
    let ours = our_tower_lines(
        &wtd.tool_changes,
        translation,
        angle,
        Vec2f::new(off.x as f32, off.y as f32),
    );
    assert_same_lines(&oracle_tower_lines(&gcode), &ours);
}

/// Per-filament extrusion on the tower: the oracle's tower lines, attributed by
/// the last `T<n>` before them, against `WipeTowerData::used_filament`.
#[test]
fn the_print_tower_uses_the_same_filament_per_extruder_as_orca() {
    let gcode = oracle_gcode();
    let print = sliced_print(&gcode);

    let mut oracle_e: BTreeMap<usize, f64> = BTreeMap::new();
    let mut tool = 0usize;
    for l in gcode.lines().map(|l| l.trim_end_matches('\r')) {
        if let Some(t) = l.strip_prefix('T') {
            if let Ok(n) = t.trim().parse::<usize>() {
                if n < 16 {
                    tool = n;
                }
            }
        }
        if is_tower_line(l) {
            for tok in l.split_whitespace() {
                if let Some(e) = tok.strip_prefix('E') {
                    *oracle_e.entry(tool).or_default() += e.parse::<f64>().unwrap_or(0.0);
                }
            }
        }
    }

    let used = &print.wipe_tower_data().used_filament;
    assert_eq!(used.len(), 2);
    for (t, &o) in &oracle_e {
        let ours = used[*t] as f64;
        assert!(
            (ours - o).abs() / o.max(1e-9) < 0.001,
            "filament {t}: tower used {ours:.3} mm, oracle tower lines {o:.3} mm"
        );
    }
}

/// One cube whose walls print with filament 1 and whose infill prints with
/// filament 2: a two-filament print within a single object.
fn infill_on_filament_2_model() -> Model {
    let path = repo_root().join("tests/fixtures/accuracy_validation/M1_calibration_cube_20mm.stl");
    let mut model = Model::read_from_file(&path, None, None, LoadStrategy::add_default_instances())
        .unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let obj = &mut model.objects[0];
    if obj.instances.is_empty() {
        obj.add_instance();
    }
    obj.config
        .set_key_value("sparse_infill_filament", ConfigOption::Int(2));
    obj.config
        .set_key_value("solid_infill_filament", ConfigOption::Int(2));
    obj.ensure_on_bed(false);
    let c = obj.bounding_box_exact().center();
    obj.translate_instances(Vec3d::new(128.0 - c.x, 128.0 - c.y, 0.0));
    model
}

fn sliced_infill_print(flush_into_infill: bool) -> Print {
    sliced_infill_print_on(true, flush_into_infill)
}

fn sliced_infill_print_on(bbl: bool, flush_into_infill: bool) -> Print {
    let gcode = oracle_gcode();
    let mut config = oracle_config(&gcode);
    config.set_key_value("flush_into_infill", ConfigOption::Bool(flush_into_infill));
    let mut print = Print::new();
    print.set_bbl_printer(bbl);
    // Twice, as the GUI's background process does: `Print::apply` counts the
    // used filaments before this model's regions exist (PrintApply.cpp:1121
    // and :1599), sees only the volumes' extruder (1) and turns the prime
    // tower off; the second apply sees the regions' infill filament.
    let model = infill_on_filament_2_model();
    print.apply(&model, config.clone());
    print.apply(&model, config);
    let err = print.validate(None);
    assert!(err.is_empty(), "validate: {}", err.string);
    print.process().expect("process");
    print
}

/// `d58d9be07`: the generator is chosen by `Print::wipe_tower_type()`, not by
/// the vendor.
///
/// The discriminator is `ToolOrdering`'s priming reorder, which
/// `_make_wipe_tower` asks for only on the `WipeTower2` path: it moves the first
/// printing filament to the end of `all_extruders` so it is primed last
/// (ToolOrdering.cpp:891-900). The BBL `WipeTower` does not prime, so the order
/// stays as collected.
///
/// Before this, selection was `!is_bbl_printer()`, which gives the same answer
/// for every profile that leaves `wipe_tower_type` at its `type2` default --
/// which is every profile in `tests/fixtures` -- and the wrong one for any
/// profile that asks for `type1`.
#[test]
fn the_tower_generator_follows_wipe_tower_type_not_the_vendor() {
    use crate::print_config::WipeTowerType;

    fn primed_last(print: &Print) -> bool {
        let to = print.tool_ordering();
        to.all_extruders().last().copied() == to.layer_tools()[0].extruders.first().copied()
            && to.all_extruders().len() > 1
    }

    fn sliced(bbl: bool, ty: WipeTowerType) -> Print {
        let gcode = oracle_gcode();
        let mut config = oracle_config(&gcode);
        config.set_key_value("flush_into_infill", ConfigOption::Bool(false));
        config.set_key_value("wipe_tower_type", ConfigOption::enum_value(ty));
        let mut print = Print::new();
        print.set_bbl_printer(bbl);
        let model = infill_on_filament_2_model();
        print.apply(&model, config.clone());
        print.apply(&model, config);
        assert!(print.validate(None).is_empty());
        assert_eq!(print.is_bbl_printer(), bbl, "set_bbl_printer survived apply");
        print.process().expect("process");
        print
    }

    // A BBL machine is pinned to Type1 whatever the option says.
    let bbl_t2 = sliced(true, WipeTowerType::Type2);
    assert_eq!(bbl_t2.wipe_tower_type(), WipeTowerType::Type1);
    assert!(!primed_last(&bbl_t2), "the BBL tower does not prime");

    // A non-BBL machine takes the option. `type2` is the default and is the
    // answer the vendor sniff used to give.
    let other_t2 = sliced(false, WipeTowerType::Type2);
    assert_eq!(other_t2.wipe_tower_type(), WipeTowerType::Type2);
    assert!(primed_last(&other_t2), "the WipeTower2 path primes");

    // ...and `type1` now gets the BBL generator on a printer the vendor sniff
    // would have sent to WipeTower2.
    let other_t1 = sliced(false, WipeTowerType::Type1);
    assert_eq!(other_t1.wipe_tower_type(), WipeTowerType::Type1);
    assert!(
        !primed_last(&other_t1),
        "`wipe_tower_type = type1` on a non-BBL printer must take the BBL tower"
    );
}

/// `Print::process` builds the tool ordering, plans a tool change for every
/// layer that needs both filaments, and the tower accounts filament to both.
#[test]
fn a_two_filament_print_runs_the_bbl_tower_through_print() {
    let print = sliced_infill_print(false);
    assert!(print.has_wipe_tower());
    let to = print.tool_ordering();
    assert_eq!(to.all_extruders(), &[0, 1]);

    let wtd = print.wipe_tower_data();
    assert!(!wtd.tool_changes.is_empty());
    // Every change of filament between consecutive tools is one tool change.
    let mut expected = 0;
    let mut prev: Option<u32> = None;
    for lt in to.layer_tools() {
        for &e in &lt.extruders {
            if prev.is_some_and(|p| p != e) {
                expected += 1;
            }
            prev = Some(e);
        }
    }
    let planned: usize = wtd
        .tool_changes
        .iter()
        .flatten()
        .map(|t| t.gcode.matches("; CP TOOLCHANGE START").count())
        .sum();
    assert!(expected > 0);
    assert_eq!(planned, expected, "one tower tool change per filament switch");
    assert_eq!(wtd.number_of_toolchanges as usize, expected);
    assert!(wtd.final_purge.is_some());
    assert_eq!(wtd.used_filament.len(), 2);
    assert!(
        wtd.used_filament.iter().all(|&u| u > 0.0),
        "{:?}",
        wtd.used_filament
    );
    // The P1S flush matrix is derived from the filament colours by the pipeline
    // (0,64,120,0 at flush_multiplier 0.3); no case overrides it.
    let purge = wtd.purge_volume_per_filament(2);
    assert!(purge.iter().all(|&p| p > 0.0), "{purge:?}");
    assert!(wtd.bottom.as_ref().is_some_and(|b| b.points.len() == 4));
}

/// `flush_into_infill` lets the sparse infill absorb purge: some infill is
/// reassigned to the incoming filament and less is purged off the tower.
#[test]
fn flush_into_infill_moves_purge_into_the_sparse_infill() {
    let off = sliced_infill_print(false);
    let on = sliced_infill_print(true);
    let total = |p: &Print| -> f32 { p.wipe_tower_data().purge_volume_per_filament(2).iter().sum() };
    assert!(
        off.tool_ordering()
            .layer_tools()
            .iter()
            .all(|lt| !lt.wiping_extrusions().is_anything_overridden()),
        "nothing is overridden with the option off"
    );
    assert!(
        on.tool_ordering()
            .layer_tools()
            .iter()
            .any(|lt| lt.wiping_extrusions().is_anything_overridden()),
        "some infill is reassigned with the option on"
    );
    assert!(
        total(&on) < total(&off),
        "purge on {} vs off {}",
        total(&on),
        total(&off)
    );
}

/// The same print on a printer that is not a Bambu Lab one goes through
/// `WipeTower2` (Print.cpp:3257-3359): priming, one tool change per filament
/// switch, the cone/rectangle tower heights and the final unload.
#[test]
fn a_two_filament_print_runs_the_prusa_tower_through_print() {
    let print = sliced_infill_print_on(false, false);
    assert!(print.has_wipe_tower());
    let to = print.tool_ordering();
    // `prime_multi_material` reorders the set so the first printing
    // filament is primed last (ToolOrdering.cpp:891-900).
    assert_eq!(
        to.all_extruders().last().copied(),
        to.layer_tools()[0].extruders.first().copied()
    );
    let mut all = to.all_extruders().to_vec();
    all.sort_unstable();
    assert_eq!(all, vec![0, 1]);
    let wtd = print.wipe_tower_data();
    assert!(!wtd.tool_changes.is_empty());
    let planned: usize = wtd
        .tool_changes
        .iter()
        .flatten()
        .map(|t| t.gcode.matches("; CP TOOLCHANGE START").count())
        .sum();
    assert!(planned > 0);
    assert_eq!(planned as i32, wtd.number_of_toolchanges);
    assert!(!wtd.z_and_depth_pairs.is_empty());
    assert!(
        wtd.height > 0.0 && wtd.depth > 0.0,
        "height {} depth {}",
        wtd.height,
        wtd.depth
    );
    assert!(wtd.final_purge.is_some());
    assert!(
        wtd.used_filament.iter().all(|&u| u > 0.0),
        "{:?}",
        wtd.used_filament
    );
    // The corners feed the skirt and the first-layer hull: the four footprint
    // corners plus forty cone points.
    assert_eq!(print.first_layer_wipe_tower_corners(true).len(), 44);
}

/// The flush a BBL printer extrudes into its purge chute at every tool change,
/// against the oracle's `; FLUSH_START`..`; FLUSH_END` blocks (less the fixed
/// 2 mm compensation block of the P1S `change_filament_gcode`).
#[test]
fn bbl_purge_lengths_match_the_orca_flush_blocks() {
    use crate::gcode::wipe_tower::test_oracle::planned_two_cube_tower;
    use crate::print::wipe_tower::bbl_purge_length;
    use crate::print_config::{ConfigBase, PrintConfig};

    let gcode = oracle_gcode();
    let mut config = PrintConfig::defaults();
    config.apply(&oracle_config(&gcode), true).expect("config");
    let mut wt = planned_two_cube_tower(&config);
    let mut tool_changes = Vec::new();
    wt.generate_new(&mut tool_changes);
    let ours: Vec<f32> = tool_changes
        .iter()
        .flatten()
        .filter(|t| t.is_tool_change)
        .map(|t| bbl_purge_length(t, &config))
        .collect();

    let mut oracle: Vec<f64> = Vec::new();
    let mut in_flush = false;
    let mut current = 0.0f64;
    let mut per_change = 0.0f64;
    let mut seen_change = false;
    for l in gcode.lines().map(|l| l.trim_end_matches('\r')) {
        if let Some(t) = l.strip_prefix('T') {
            if t.trim().parse::<usize>().is_ok_and(|n| n < 16) {
                if seen_change {
                    oracle.push(per_change - 2.0);
                }
                seen_change = true;
                per_change = 0.0;
            }
        }
        if l.starts_with("; FLUSH_START") {
            in_flush = true;
            current = 0.0;
        } else if l.starts_with("; FLUSH_END") {
            in_flush = false;
            per_change += current;
        } else if in_flush {
            for tok in l.split_whitespace() {
                if let Some(e) = tok.strip_prefix('E') {
                    current += e.parse::<f64>().unwrap_or(0.0);
                }
            }
        }
    }
    if seen_change {
        oracle.push(per_change - 2.0);
    }
    // (The start G-code's `T[initial_extruder]` is indented, so only the 100
    // tool changes count.)
    assert_eq!(ours.len(), oracle.len());
    for (i, (o, u)) in oracle.iter().zip(ours.iter()).enumerate() {
        assert!(
            (o - *u as f64).abs() < 1e-3,
            "tool change {i}: oracle flush {o:.4} mm, ours {u:.4} mm"
        );
    }
}

/// `Print::is_BBL_printer()` decides which tower generator runs. The CLI sets it
/// from `printer_model` (OrcaSlicer.cpp:5889-5904), and so does the pipeline.
#[test]
fn the_pipeline_marks_bambu_lab_printers_from_printer_model() {
    use crate::pipeline::{build_config, is_bbl_vendor_preset};
    let fixtures = repo_root().join("tests/fixtures/accuracy_validation/profiles");
    let p1s = fixtures.join("machine/Bambu_Lab_P1S_0.4_nozzle.json");
    let config = build_config(
        &p1s,
        &fixtures.join("process/0.20mm_Standard_BBL_X1C.json"),
        &fixtures.join("filament/Generic_PLA.json"),
    )
    .expect("P1S config");
    assert!(is_bbl_vendor_preset(&config, &p1s));

    let ender = fixtures.join("creality_machine/Creality_Ender3_S1_0.4_nozzle.json");
    let config = build_config(
        &ender,
        &fixtures.join("creality_process/0.20mm_Standard_Creality_Ender3S1.json"),
        &fixtures.join("creality_filament/Generic_PLA.json"),
    )
    .expect("Ender-3 S1 config");
    assert!(!is_bbl_vendor_preset(&config, &ender));
}

// ---------------------------------------------------------------------------
// The whole CLI path: pipeline -> Print -> exporter -> G-code processor
// ---------------------------------------------------------------------------

/// One of the two oracle cases, as the `slic3d` CLI is asked to slice it (the
/// command lines are in `tests/fixtures/wipe_tower/README.md`).
struct CliCase {
    oracle: &'static str,
    tag: &'static str,
    machine: &'static str,
    process: &'static str,
    filament: &'static str,
    positions: [(f64, f64); 2],
    overrides: &'static [(&'static str, &'static str)],
    is_bbl: bool,
}

const P1S_CASE: CliCase = CliCase {
    oracle: "two_cubes_P1S_PLA_PLA_prime_tower.gcode",
    tag: "p1s",
    machine: "machine/Bambu_Lab_P1S_0.4_nozzle.json",
    process: "process/0.20mm_Standard_BBL_X1C.json",
    filament: "filament/Generic_PLA.json",
    positions: [(117.0, 128.0), (139.0, 128.0)],
    overrides: &[
        ("filament_colour", "#F2754E;#FF0000"),
        ("wipe_tower_x", "165"),
        ("wipe_tower_y", "239.357"),
        ("curr_bed_type", "High Temp Plate"),
    ],
    is_bbl: true,
};

const ENDER_CASE: CliCase = CliCase {
    oracle: "two_cubes_Ender3S1_semm_PLA_PLA_prime_tower.gcode",
    tag: "ender3s1",
    machine: "creality_machine/Creality_Ender3_S1_0.4_nozzle.json",
    process: "creality_process/0.20mm_Standard_Creality_Ender3S1.json",
    filament: "creality_filament/Generic_PLA.json",
    positions: [(110.0, 121.0), (110.0, 99.0)],
    overrides: &[
        ("filament_colour", "#F2754E;#FF0000"),
        ("wipe_tower_x", "61"),
        ("wipe_tower_y", "205.632"),
        ("single_extruder_multi_material", "1"),
        ("enable_prime_tower", "1"),
        ("curr_bed_type", "High Temp Plate"),
        // The fixture process leaf says `"35%"` for this float; OrcaSlicer
        // falls back to the option default (30) where this port keeps the
        // parent profile's 15. See the README.
        ("initial_layer_speed", "30"),
    ],
    is_bbl: false,
};

/// The Ender-3 S1 case with `single_extruder_multi_material_priming` on: both
/// filaments are primed in a strip along the front edge of the bed before the
/// first layer, which is the only fixture that reaches `WipeTower2::prime`.
///
/// This case is why the flush matrix must not be handed over pre-multiplied.
/// `WipeTower2::prime` purges `wipe_volumes[i][j]` unmultiplied --
/// `Print::_make_wipe_tower` hands the matrix straight to the constructor
/// (Print.cpp:3320-3335) -- while a tool change multiplies the same number by
/// `flush_multiplier` (Print.cpp:3363-3364). All three cases used to override
/// the matrix, two of them with the footer's already-multiplied figures at a
/// multiplier of 1; that matches every tool change and under-purges the priming
/// by the same factor, leaving filament 1 at 8418 mm against the oracle's 8507.
///
/// No case overrides it now: `pipeline.rs` derives the matrix from the two
/// filament colours through `flush_vol_calc::calc_flush_volumes_matrix`, as
/// OrcaSlicer does, which is both less fixture and more accurate -- the P1S
/// case went from 5191.04 mm to 5191.94 mm against an oracle of 5191.95, and
/// its tolerance here is 1e-5 where it used to be 5e-4.
const ENDER_PRIMING_CASE: CliCase = CliCase {
    oracle: "two_cubes_Ender3S1_semm_priming_PLA_PLA_prime_tower.gcode",
    tag: "ender3s1-priming",
    overrides: &[
        ("filament_colour", "#F2754E;#FF0000"),
        ("wipe_tower_x", "61"),
        ("wipe_tower_y", "205.632"),
        ("single_extruder_multi_material", "1"),
        ("enable_prime_tower", "1"),
        ("single_extruder_multi_material_priming", "1"),
        ("curr_bed_type", "High Temp Plate"),
        ("initial_layer_speed", "30"),
    ],
    ..ENDER_CASE
};

/// Model time (total less the prepare stage), filament per extruder and
/// filament changes, as the G-code processor reads them out of a file.
fn processor_stats(gcode: &str, is_bbl: bool) -> (f64, Vec<f64>, usize) {
    use crate::gcode::gcode_processor::result::ETimeMode;
    use crate::gcode::gcode_processor::GCodeProcessor;
    let mut p = GCodeProcessor::new();
    crate::gcode::export::init_gcode_processor(gcode, &mut p);
    p.is_bbl_printer = is_bbl;
    p.process_buffer(gcode);
    p.finalize();
    let r = p.result();
    let s = r.print_statistics.mode(ETimeMode::Normal);
    // Both fixtures load 1.75 mm filament.
    let area = std::f64::consts::PI * 0.875 * 0.875;
    let mm = r
        .print_statistics
        .total_volumes_per_extruder
        .values()
        .map(|v| v / area)
        .collect();
    (
        (s.time - s.prepare_time) as f64,
        mm,
        r.print_statistics.total_filament_changes as usize,
    )
}

fn slice_cli_case(case: &CliCase) -> (crate::pipeline::Response, String) {
    use crate::pipeline::{slice_to_gcode_ex, MultiMaterial, Request};
    let fixtures = repo_root().join("tests/fixtures/accuracy_validation");
    let profiles = fixtures.join("profiles");
    let stl = fixtures.join("M1_calibration_cube_20mm.stl");
    let out = std::env::temp_dir().join(format!(
        "slic3d-wipe-tower-{}-{}.gcode",
        std::process::id(),
        case.tag
    ));
    let req = Request {
        model_path: stl.clone(),
        machine_profile: profiles.join(case.machine),
        process_profile: profiles.join(case.process),
        filament_profile: profiles.join(case.filament),
        gcode_output: Some(out.clone()),
        verbose: false,
    };
    let mm = MultiMaterial {
        extra_model_paths: vec![stl],
        extra_filament_profiles: vec![profiles.join(case.filament)],
        object_filaments: vec![1, 2],
        object_positions: case.positions.to_vec(),
        config_overrides: case
            .overrides
            .iter()
            .map(|(k, v)| (k.to_string(), v.to_string()))
            .collect(),
    };
    let response = slice_to_gcode_ex(&req, &mm).expect("slice_to_gcode_ex");
    let gcode = std::fs::read_to_string(&out).expect("the CLI path wrote the G-code");
    let _ = std::fs::remove_file(&out);
    (response, gcode)
}

/// A two-filament print comes out of the CLI path with OrcaSlicer's tool
/// changes, tower lines, filament per extruder and model time. Returns how many
/// tower lines differ in their effective feedrate only.
fn assert_cli_case_matches_the_oracle(case: &CliCase, max_filament_rel: f64, max_time_rel: f64) -> usize {
    use crate::gcode::wipe_tower::test_oracle::with_effective_feedrate;
    let oracle = std::fs::read_to_string(repo_root().join("tests/fixtures/wipe_tower").join(case.oracle))
        .expect("oracle fixture");
    let (response, ours) = slice_cli_case(case);

    // The processor, run on the oracle file, reproduces OrcaSlicer's own
    // footer, so both sides are measured with the same instrument.
    let (oracle_time, oracle_mm, oracle_changes) = processor_stats(&oracle, case.is_bbl);
    // Filament changes, counted by the same instrument on both files, rather
    // than against a fixed 100: priming adds one change per filament ahead of
    // the first layer, so the number is a property of the case.
    assert_eq!(response.tool_changes, oracle_changes, "filament changes");
    assert_eq!(response.layer_count, 100);
    let ours_mm: Vec<f64> = response
        .filament_used_mm_per_extruder
        .iter()
        .map(|(_, v)| *v)
        .collect();
    assert_eq!(ours_mm.len(), 2, "{ours_mm:?}");
    for (i, (o, u)) in oracle_mm.iter().zip(&ours_mm).enumerate() {
        assert!(
            ((u - o) / o).abs() < max_filament_rel,
            "filament {}: ours {u:.2} mm, oracle {o:.2} mm",
            i + 1
        );
    }
    let time = response.print_time_seconds;
    assert!(
        ((time - oracle_time) / oracle_time).abs() < max_time_rel,
        "model time: ours {time:.1} s, oracle {oracle_time:.1} s"
    );

    // Every tower line of the file, in order.
    let a = with_effective_feedrate(&oracle_tower_lines(&oracle));
    let b = with_effective_feedrate(&oracle_tower_lines(&ours));
    assert_eq!(a.len(), b.len(), "tower lines");
    // Feedrates aside, a line matches exactly, or it is a travel whose X/Y
    // differs in the third decimal: the Prusa-style tower's `never_skip` travels
    // round `float` once in the tower and once in the exporter, and OrcaSlicer's
    // two rounding steps land 0.001 mm off ours on a few of them: 48 in the
    // Ender-3 S1 file, where `gcode::wipe_tower2`'s own oracle test, which
    // compares the tower without the exporter's second rounding, sees 20.
    let tokens = |l: &String| -> Vec<String> {
        l.split_whitespace()
            .filter(|t| !t.starts_with('F'))
            .map(str::to_string)
            .collect()
    };
    let mut near_misses = 0;
    for (i, (x, y)) in a.iter().zip(&b).enumerate() {
        let (tx, ty) = (tokens(x), tokens(y));
        if tx == ty {
            continue;
        }
        let travel = !tx.iter().any(|t| t.starts_with('E'));
        let close = travel
            && tx.len() == ty.len()
            && tx.iter().zip(&ty).all(|(p, q)| {
                p == q
                    || (p[..1] == q[..1]
                        && matches!(&p[..1], "X" | "Y")
                        && match (p[1..].parse::<f64>(), q[1..].parse::<f64>()) {
                            (Ok(u), Ok(v)) => (u - v).abs() <= 0.0015,
                            _ => false,
                        })
            });
        assert!(close, "tower line {i}: oracle {x:?}, ours {y:?}");
        near_misses += 1;
    }
    assert!(near_misses <= 50, "{near_misses} travels off by 0.001 mm");
    a.iter().zip(&b).filter(|(x, y)| x != y).count()
}

/// Bambu Lab P1S, `WipeTower`: every one of the 4375 tower lines of the
/// exported file equals OrcaSlicer's, feedrates included; filament per extruder
/// within 0.05 % and the model time within 0.2 %.
#[test]
fn the_p1s_two_filament_cli_export_matches_the_orca_oracle() {
    let feedrate_differences = assert_cli_case_matches_the_oracle(&P1S_CASE, 1e-5, 2e-3);
    assert_eq!(feedrate_differences, 0);
}

/// Creality Ender-3 S1, `WipeTower2`: the 7123 tower moves are OrcaSlicer's,
/// 48 travels to within 0.001 mm; at most 200 of them (the two moves into the
/// tower at every tool change) carry a different effective feedrate, because
/// OrcaSlicer 2.3.2 lifts along a spiral before that travel where the pinned
/// commit's `retract()` lifts straight up. Filament per extruder within 0.1 %.
/// Model time within 0.7 %: 8399 s against 8449 s, of which 32 s are those
/// 200 spiral lifts (the oracle with them straightened measures 8416.5 s).
#[test]
fn the_ender3s1_two_filament_cli_export_matches_the_orca_oracle() {
    let feedrate_differences = assert_cli_case_matches_the_oracle(&ENDER_CASE, 5e-4, 7e-3);
    assert!(feedrate_differences <= 200, "{feedrate_differences}");
}

/// `single_extruder_multi_material_priming` end to end: the only case that
/// reaches `WipeTower2::prime`, so it is the only one that pins the priming
/// strip's purge volumes, its two extra tool changes and the filament they cost.
#[test]
fn the_ender3s1_priming_cli_export_matches_the_orca_oracle() {
    let feedrate_differences = assert_cli_case_matches_the_oracle(&ENDER_PRIMING_CASE, 5e-4, 7e-3);
    assert!(feedrate_differences <= 200, "{feedrate_differences}");
}

// ---------------------------------------------------------------------------
// Which plate is being sliced
// ---------------------------------------------------------------------------

/// `wipe_tower_x` / `wipe_tower_y` are per-plate vectors read at
/// `Print::get_plate_index()`, and that index is the whole reason
/// `footer_parity.py --check` still reports a `wipe_tower_y` row on 24 corpus
/// cases: the oracle echoes `get_at(plate_index)` and a `Print` stuck on plate
/// 0 echoes the first element. The index therefore has to be settable, and
/// setting it has to move the tower.
///
/// The five values are case `M1-P17`'s own
/// (`238.316,242.357,241.474,242.357,242.357`), whose oracle footer prints
/// `242.357`; plate 0 is the one index that cannot produce it.
#[test]
fn the_plate_index_selects_the_plate_s_wipe_tower_offset() {
    const PLATE_Y: [f64; 5] = [238.316, 242.357, 241.474, 242.357, 242.357];

    fn tower_origin_y(plate: i32) -> f64 {
        let mut config = DynamicPrintConfig::new();
        config.set_key_value("wipe_tower_x", ConfigOption::floats([165.0; 5]));
        config.set_key_value("wipe_tower_y", ConfigOption::floats(PLATE_Y));
        let mut print = Print::new();
        print.apply(&Model::new(), config);
        print.set_plate_index(plate);
        // `wipe_tower_data` is still default here, so the footprint's corners are
        // the plate offset itself; `false` skips the "is there a tower" guard.
        let corners = print.first_layer_wipe_tower_corners(false);
        assert!(!corners.is_empty(), "plate {plate}: no corners");
        crate::libslic3r::unscale(corners[0].y)
    }

    // The default is upstream's `m_plate_index{0}`.
    assert_eq!(Print::new().get_plate_index(), 0);

    for (plate, want) in PLATE_Y.iter().copied().enumerate() {
        let mut print = Print::new();
        print.set_plate_index(plate as i32);
        assert_eq!(print.get_plate_index(), plate);
        // Upstream keeps `PrintBase::m_plate_index` and `Model::curr_plate_index`
        // in step (PartPlate.cpp:2186-2192, 4634; OrcaSlicer.cpp:5597).
        assert_eq!(print.model.curr_plate_index, plate as i32);
        assert!(
            (tower_origin_y(plate as i32) - want).abs() < 1e-6,
            "plate {plate}: tower y {} wanted {want}",
            tower_origin_y(plate as i32),
        );
    }

    // Only plate 0 reproduces the first element, which is why the hardcoded 0
    // showed up as a footer difference and not as a passing coincidence.
    assert!((tower_origin_y(0) - 238.316).abs() < 1e-6);
    assert!((tower_origin_y(1) - 238.316).abs() > 1.0);

    // Upstream stores the index signed; a negative one never reaches a slice and
    // must not wrap round when it is used to index the per-plate vectors.
    let mut print = Print::new();
    print.set_plate_index(-1);
    assert_eq!(print.get_plate_index(), 0);
}
