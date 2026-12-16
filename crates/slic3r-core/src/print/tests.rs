//! Tests for [`crate::print`]: the step machinery, `Print::apply`'s incrementality
//! and an end-to-end slice of a real fixture with a real profile trio.
//!
//! # What is ported from `tests/fff_print`
//!
//! Upstream's `tests/fff_print` suite is mostly about generated extrusions
//! (`test_perimeters.cpp`, `test_fill.cpp`, `test_gcode*.cpp`, `test_skirt_brim.cpp`,
//! `test_support_material.cpp`, `test_cooling.cpp`, `test_custom_gcode.cpp`,
//! `test_avoid_crossing_perimeters.cpp`, `test_extrusion_entity.cpp`), none of
//! which this wave produces yet — those are skipped and belong with the
//! perimeter / fill / support / G-code waves.
//!
//! What is in scope here is `test_print.cpp` (`Print::apply` / step invalidation)
//! and the slicing half of `test_printobject.cpp` / `test_model.cpp`. Its
//! scenarios are reproduced against the Orca option names:
//!
//! * "add object" / "re-apply an unchanged model" -> [`reapplying_an_unchanged_model_changes_nothing`].
//! * "modify a print setting" -> [`changing_layer_height_invalidates_the_slice_step`]
//!   and [`changing_a_gcode_only_setting_keeps_the_slice_done`].
//! * The `Print::validate` error strings -> [`validate_rejects_a_layer_height_above_the_nozzle_diameter`].

use std::path::{Path, PathBuf};

use crate::config::{ConfigOption, ForwardCompatibilitySubstitutionRule};
use crate::model::{LoadStrategy, Model};
use crate::print::{ApplyStatus, Print, PrintObjectStep};
use crate::print_config::{ConfigBase, DynamicPrintConfig};

// ---------------------------------------------------------------------------
// Fixtures
// ---------------------------------------------------------------------------

fn fixture_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures/accuracy_validation")
}

/// Load a profile and every profile it `inherits` from, parent first, so a child
/// key overrides its parent's. The `inherits` value names a sibling `.json`.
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

/// The machine / process / filament trio of the Ender 3 S1 fixture set, resolved
/// over the full default config.
fn ender3_s1_config() -> DynamicPrintConfig {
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

/// The 20 mm calibration cube, centered on the bed with one printable instance.
fn calibration_cube_model() -> Model {
    let path = fixture_dir().join("M1_calibration_cube_20mm.stl");
    let mut model = Model::read_from_file(&path, None, None, LoadStrategy::add_default_instances())
        .unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    assert_eq!(model.objects.len(), 1);
    if model.objects[0].instances.is_empty() {
        model.objects[0].add_instance();
    }
    // Drop the object onto the bed so the first slicing plane is above z = 0.
    model.objects[0].ensure_on_bed(false);
    model
}

/// `Print::apply` + `Print::validate`, panicking on a validation error.
fn applied_print() -> Print {
    let model = calibration_cube_model();
    let mut print = Print::new();
    print.apply(&model, ender3_s1_config());
    let err = print.validate(None);
    assert!(err.is_empty(), "validate: {}", err.string);
    print
}

// ---------------------------------------------------------------------------
// apply()
// ---------------------------------------------------------------------------

#[test]
fn applying_a_fresh_model_creates_one_object_and_one_region() {
    let print = applied_print();
    assert_eq!(print.objects().len(), 1);
    assert_eq!(print.objects()[0].instances().len(), 1);
    // A single-volume object with no modifiers produces exactly one region.
    assert_eq!(print.print_regions().len(), 1);
    assert_eq!(print.print_regions()[0].print_region_id(), 0);
    assert_eq!(print.shared_regions().len(), 1);
    assert_eq!(print.objects()[0].shared_regions_id(), Some(0));
    assert_eq!(print.object_all_regions(&print.objects()[0]).len(), 1);
    // The slicing parameters were recomputed by apply().
    assert!(print.objects()[0].slicing_parameters().valid);
    assert_eq!(print.objects()[0].slicing_parameters().layer_height, 0.2);
}

#[test]
fn applying_a_fresh_model_reports_invalidated() {
    let model = calibration_cube_model();
    let mut print = Print::new();
    let status = print.apply(&model, ender3_s1_config());
    assert_ne!(status, ApplyStatus::Unchanged);
}

#[test]
fn reapplying_an_unchanged_model_changes_nothing() {
    let model = calibration_cube_model();
    let config = ender3_s1_config();
    let mut print = Print::new();
    print.apply(&model, config.clone());
    // Run the slice step so there is a `DONE` milestone to preserve.
    print.object_slice(0).expect("slice");
    assert!(print.objects()[0].is_step_done(PrintObjectStep::Slice));
    let layers_before = print.objects()[0].layer_count();

    let status = print.apply(&model, config);
    assert_eq!(
        status,
        ApplyStatus::Unchanged,
        "re-applying the same model and config must be a no-op"
    );
    assert!(
        print.objects()[0].is_step_done(PrintObjectStep::Slice),
        "posSlice must stay DONE"
    );
    assert_eq!(print.objects()[0].layer_count(), layers_before);
    assert_eq!(print.objects().len(), 1);
    assert_eq!(print.print_regions().len(), 1);
}

#[test]
fn changing_a_gcode_only_setting_keeps_the_slice_done() {
    let model = calibration_cube_model();
    let config = ender3_s1_config();
    let mut print = Print::new();
    print.apply(&model, config.clone());
    print.object_slice(0).expect("slice");

    // "machine_start_gcode" is in `steps_gcode`: it invalidates psGCodeExport only.
    let mut config2 = config;
    config2.set_key_value(
        "machine_start_gcode",
        ConfigOption::string("G28 ; a different start"),
    );
    let status = print.apply(&model, config2);
    assert_ne!(status, ApplyStatus::Unchanged);
    assert!(
        print.objects()[0].is_step_done(PrintObjectStep::Slice),
        "a G-code-only setting must not invalidate posSlice"
    );
}

#[test]
fn changing_layer_height_invalidates_the_slice_step() {
    let model = calibration_cube_model();
    let config = ender3_s1_config();
    let mut print = Print::new();
    print.apply(&model, config.clone());
    print.object_slice(0).expect("slice");
    assert!(print.objects()[0].is_step_done(PrintObjectStep::Slice));

    // "layer_height" is a PrintObjectConfig key: the object config diff routes it
    // through PrintObject::invalidate_state_by_config_options -> posSlice.
    let mut config2 = config;
    config2.set_key_value("layer_height", ConfigOption::Float(0.1));
    let status = print.apply(&model, config2);
    assert_eq!(status, ApplyStatus::Invalidated);
    assert!(
        !print.objects()[0].is_step_done(PrintObjectStep::Slice),
        "changing the layer height must invalidate posSlice"
    );
    assert!((print.objects()[0].slicing_parameters().layer_height - 0.1).abs() < 1e-12);
}

#[test]
fn changing_a_region_setting_invalidates_only_the_infill_chain() {
    let model = calibration_cube_model();
    let config = ender3_s1_config();
    let mut print = Print::new();
    print.apply(&model, config.clone());
    // Drive the object through posSlice and mark the later steps done by hand so
    // the invalidation can be observed without the (stubbed) generators.
    print.object_prepare_infill(0).expect("prepare_infill");
    assert!(print.objects()[0].is_step_done(PrintObjectStep::Slice));
    assert!(print.objects()[0].is_step_done(PrintObjectStep::Perimeters));
    assert!(print.objects()[0].is_step_done(PrintObjectStep::PrepareInfill));

    // "top_shell_thickness" is a PrintRegionConfig key that invalidates
    // posPrepareInfill: the region config changes, so the region is updated in
    // place by verify_update_print_object_regions rather than reshuffled.
    let mut config2 = config;
    config2.set_key_value("top_shell_thickness", ConfigOption::Float(1.2));
    let status = print.apply(&model, config2);
    assert_eq!(status, ApplyStatus::Invalidated);
    assert!(
        print.objects()[0].is_step_done(PrintObjectStep::Slice),
        "a region setting must not invalidate posSlice"
    );
    assert!(
        !print.objects()[0].is_step_done(PrintObjectStep::PrepareInfill),
        "posPrepareInfill must be invalidated"
    );
    // The region was updated in place, not split.
    assert_eq!(print.print_regions().len(), 1);
    assert!(
        (print.print_regions()[0].config().top_shell_thickness() - 1.2).abs() < 1e-12,
        "the region config carries the new value"
    );
}

#[test]
fn applying_a_second_instance_reuses_the_regions() {
    let mut model = calibration_cube_model();
    let config = ender3_s1_config();
    let mut print = Print::new();
    print.apply(&model, config.clone());
    assert_eq!(print.objects()[0].instances().len(), 1);

    // A second instance with the same trafo but a different XY offset joins the
    // same PrintObject; the trafo's XY translation is zeroed by
    // print_objects_from_model_object.
    let inst = model.objects[0].instances[0].clone();
    model.objects[0].instances.push(inst);
    model.objects[0].instances[1].set_new_unique_id();
    let offset = model.objects[0].instances[1].get_offset();
    model.objects[0].instances[1].set_offset(offset + crate::point::Vec3d::new(40., 0., 0.));

    print.apply(&model, config);
    assert_eq!(print.objects().len(), 1, "one PrintObject, two instances");
    assert_eq!(print.objects()[0].instances().len(), 2);
    assert_eq!(print.print_regions().len(), 1);
}

#[test]
fn clearing_the_model_drops_the_objects_and_the_shared_regions() {
    let model = calibration_cube_model();
    let config = ender3_s1_config();
    let mut print = Print::new();
    print.apply(&model, config.clone());
    assert_eq!(print.shared_regions().len(), 1);

    let mut empty = model.clone();
    empty.objects.clear();
    print.apply(&empty, config);
    assert!(print.objects().is_empty());
    assert!(
        print.shared_regions().is_empty(),
        "the unreferenced PrintObjectRegions must be swept"
    );
}

// ---------------------------------------------------------------------------
// validate()
// ---------------------------------------------------------------------------

#[test]
fn validate_accepts_the_fixture_profile() {
    let print = applied_print();
    assert!(print.validate(None).is_empty());
}

#[test]
fn validate_rejects_a_layer_height_above_the_nozzle_diameter() {
    let model = calibration_cube_model();
    let mut config = ender3_s1_config();
    // 0.5 mm layers through a 0.4 mm nozzle.
    config.set_key_value("layer_height", ConfigOption::Float(0.5));
    let mut print = Print::new();
    print.apply(&model, config);
    let err = print.validate(None);
    // The string is matched by the CLI; it must stay verbatim.
    assert_eq!(err.string, "Layer height cannot exceed nozzle diameter.");
    assert_eq!(err.opt_key, "layer_height");
}

#[test]
fn validate_rejects_an_object_taller_than_the_build_volume() {
    let model = calibration_cube_model();
    let mut config = ender3_s1_config();
    config.set_key_value("printable_height", ConfigOption::Float(5.));
    let mut print = Print::new();
    print.apply(&model, config);
    let err = print.validate(None);
    assert!(
        err.string.contains("exceeds the maximum build volume height"),
        "unexpected message: {}",
        err.string
    );
}

#[test]
fn validate_of_an_empty_print_is_ok() {
    let print = Print::new();
    assert!(print.validate(None).is_empty());
}

// ---------------------------------------------------------------------------
// End-to-end slicing
// ---------------------------------------------------------------------------

#[test]
fn slicing_the_calibration_cube_produces_a_hundred_layers() {
    let mut print = applied_print();
    print.object_slice(0).expect("posSlice");

    let object = &print.objects()[0];
    assert!(object.is_step_done(PrintObjectStep::Slice));

    // A 20 mm cube at a 0.2 mm layer height with a 0.2 mm initial layer.
    assert_eq!(
        object.layer_count(),
        100,
        "20 mm / 0.2 mm; got print_z {:?}..{:?}",
        object.layers().first().map(|l| l.print_z),
        object.layers().last().map(|l| l.print_z),
    );
    assert!((object.layers()[0].print_z - 0.2).abs() < 1e-9);
    assert!((object.layers()[99].print_z - 20.0).abs() < 1e-9);
    for layer in object.layers() {
        assert!((layer.height - 0.2).abs() < 1e-9, "layer {} height", layer.id());
    }

    // Every layer is one 20x20 mm island. The elephant foot compensation shrinks
    // the first layer, so the area is only checked to be close.
    for (i, layer) in object.layers().iter().enumerate() {
        assert_eq!(layer.lslices.len(), 1, "layer {i}: one island");
        let area = crate::libslic3r::unscale(crate::libslic3r::unscale(crate::expolygon::area(
            &layer.lslices[0],
        ) as i64) as i64);
        assert!(
            (area - 400.0).abs() < 4.0,
            "layer {i}: area {area} mm^2, expected ~400"
        );
        assert_eq!(layer.regions().len(), 1);
        assert_eq!(layer.regions()[0].region_id(), 0);
        assert!(!layer.regions()[0].get_slices().surfaces.is_empty());
    }

    // The layers are linked by index.
    assert_eq!(object.layers()[0].lower_layer, None);
    assert_eq!(object.layers()[0].upper_layer, Some(1));
    assert_eq!(object.layers()[99].upper_layer, None);
    assert_eq!(object.layers()[99].lower_layer, Some(98));
}

#[test]
fn process_walks_every_milestone_to_done() {
    let mut print = applied_print();
    print.process().expect("process");
    let object = &print.objects()[0];
    for step in PrintObjectStep::ALL {
        assert!(object.is_step_done(step), "{step:?} is not done");
    }
    assert!(print.is_step_done(crate::print::PrintStep::WipeTower));
    assert!(print.is_step_done(crate::print::PrintStep::SkirtBrim));
    assert!(print.is_step_done(crate::print::PrintStep::ConflictCheck));
    // psGCodeExport belongs to the exporter and is not entered by process().
    assert!(!print.is_step_done(crate::print::PrintStep::GCodeExport));
    assert_eq!(object.layer_count(), 100);
}

#[test]
fn process_is_idempotent() {
    let mut print = applied_print();
    print.process().expect("process");
    let layers = print.objects()[0].layer_count();
    print.process().expect("process again");
    assert_eq!(print.objects()[0].layer_count(), layers);
}

// ---------------------------------------------------------------------------
// Cancellation
// ---------------------------------------------------------------------------

#[test]
fn a_cancelled_print_stops_at_the_first_milestone() {
    let mut print = applied_print();
    print.controller().cancel();
    let err = print.process().expect_err("cancelled");
    assert!(crate::print::base::is_canceled(&err));
    assert!(!print.objects()[0].is_step_done(PrintObjectStep::Slice));
}

// ---------------------------------------------------------------------------
// Extruders / geometry
// ---------------------------------------------------------------------------

#[test]
fn a_single_material_print_uses_one_extruder() {
    let print = applied_print();
    assert_eq!(print.extruders(false), vec![0]);
    assert_eq!(print.num_object_instances(), 1);
    assert!((print.max_allowed_layer_height() - 0.4).abs() < 1e-12);
}

#[test]
fn the_bounding_box_of_the_cube_is_twenty_millimetres_wide() {
    let print = applied_print();
    let bb = print.bounding_box();
    let size = bb.size();
    let w = crate::libslic3r::unscale(size.x);
    let h = crate::libslic3r::unscale(size.y);
    assert!((w - 20.).abs() < 0.1, "width {w}");
    assert!((h - 20.).abs() < 0.1, "height {h}");
}

// ---------------------------------------------------------------------------
// detect_surfaces_type
// ---------------------------------------------------------------------------

#[test]
fn prepare_infill_types_the_cube_bottom_middle_and_top() {
    use crate::surface::SurfaceType;

    let mut print = applied_print();
    print.object_prepare_infill(0).expect("posPrepareInfill");
    let object = &print.objects()[0];
    assert!(object.is_step_done(PrintObjectStep::PrepareInfill));
    assert_eq!(object.layer_count(), 100);

    let types_of = |i: usize| -> Vec<SurfaceType> {
        let mut t: Vec<SurfaceType> = object.layers()[i].regions()[0]
            .slices
            .surfaces
            .iter()
            .map(|s| s.surface_type)
            .collect();
        t.sort_by_key(|s| *s as usize);
        t.dedup();
        t
    };

    // The first layer has no lower layer, so every surface of it is stBottom.
    assert_eq!(types_of(0), vec![SurfaceType::Bottom]);
    // The last layer has no upper layer, so every surface of it is stTop.
    assert_eq!(types_of(99), vec![SurfaceType::Top]);
    // A prismatic cube has neither top nor bottom in between.
    for i in 1..99 {
        assert_eq!(types_of(i), vec![SurfaceType::Internal], "layer {i}");
    }

    // `slices_to_fill_surfaces_clipped` trims the typed slices by
    // `LayerRegion::fill_expolygons`, which only the perimeter generator fills
    // in. posPerimeters is now live, so both are non-empty on every layer.
    for (i, layer) in object.layers().iter().enumerate() {
        assert!(
            !layer.regions()[0].fill_expolygons.is_empty(),
            "layer {i}: posPerimeters left no fill boundary"
        );
        assert!(
            !layer.regions()[0].fill_surfaces.surfaces.is_empty(),
            "layer {i}: no fill surfaces"
        );
    }
}

#[test]
fn prepare_infill_is_idempotent_across_a_re_slice() {
    let mut print = applied_print();
    print.object_prepare_infill(0).expect("posPrepareInfill");
    let types_before: Vec<usize> = print.objects()[0]
        .layers()
        .iter()
        .map(|l| l.regions()[0].slices.surfaces.len())
        .collect();

    // Invalidate posPrepareInfill only; `m_typed_slices` is still set, so the
    // second run takes the `restore_untyped_slices_no_extra_perimeters()` path.
    print.invalidate_object_step(0, PrintObjectStep::PrepareInfill);
    print.object_prepare_infill(0).expect("posPrepareInfill again");
    let types_after: Vec<usize> = print.objects()[0]
        .layers()
        .iter()
        .map(|l| l.regions()[0].slices.surfaces.len())
        .collect();
    assert_eq!(types_before, types_after);
}

// ---------------------------------------------------------------------------
// End to end: process() on the calibration cube
// ---------------------------------------------------------------------------
//
// This is the payoff test for the pipeline wiring. `tests/fff_print`'s
// `test_printobject.cpp` "Print object: generates loops" scenario is the closest
// upstream analogue, but it asserts on Perl-era accessors; the shape asserted
// here is the same — every layer carries perimeter loops, the internal layers
// carry infill, and the shell layers are solid.

use crate::extrusion_entity::ExtrusionEntity;
use crate::extrusion_entity_collection::ExtrusionEntityCollection;
use crate::surface::SurfaceType;

/// The number of `ExtrusionLoop`s reachable from a collection, at any nesting
/// depth. The classic perimeter generator emits one collection per island, each
/// holding that island's loops (plus, with thin walls, `ExtrusionMultiPath`s).
fn total_len(coll: &ExtrusionEntityCollection) -> f64 {
    fn walk(entities: &[ExtrusionEntity], out: &mut f64) {
        for e in entities {
            match e {
                ExtrusionEntity::Collection(c) => walk(&c.entities, out),
                ExtrusionEntity::Path(p) => *out += crate::multipoint::length(&p.polyline.points),
                ExtrusionEntity::MultiPath(m) => {
                    for p in &m.paths {
                        *out += crate::multipoint::length(&p.polyline.points)
                    }
                }
                ExtrusionEntity::Loop(l) => {
                    for p in &l.paths {
                        *out += crate::multipoint::length(&p.polyline.points)
                    }
                }
            }
        }
    }
    let mut n = 0.;
    walk(&coll.entities, &mut n);
    n
}

fn count_paths(coll: &ExtrusionEntityCollection) -> usize {
    fn walk(entities: &[ExtrusionEntity], out: &mut usize) {
        for e in entities {
            match e {
                ExtrusionEntity::Collection(c) => walk(&c.entities, out),
                ExtrusionEntity::Path(_) => *out += 1,
                ExtrusionEntity::MultiPath(m) => *out += m.paths.len(),
                ExtrusionEntity::Loop(l) => *out += l.paths.len(),
            }
        }
    }
    let mut n = 0;
    walk(&coll.entities, &mut n);
    n
}

fn count_loops(coll: &ExtrusionEntityCollection) -> usize {
    fn walk(entities: &[ExtrusionEntity], out: &mut usize) {
        for e in entities {
            match e {
                ExtrusionEntity::Collection(c) => walk(&c.entities, out),
                ExtrusionEntity::Loop(_) => *out += 1,
                ExtrusionEntity::Path(_) | ExtrusionEntity::MultiPath(_) => {}
            }
        }
    }
    let mut n = 0;
    walk(&coll.entities, &mut n);
    n
}

/// The Ender 3 S1 / 0.20 mm Standard trio: `wall_loops = 2`,
/// `top_shell_layers = 7`, `bottom_shell_layers = 5`,
/// `sparse_infill_density = 15 %`.
#[test]
fn process_the_calibration_cube_produces_walls_and_infill_on_every_layer() {
    let mut print = applied_print();
    // Guard the expectations against a profile change.
    let region_config = print.print_regions()[0].config().clone();
    assert_eq!(region_config.wall_loops(), 2);
    assert_eq!(region_config.top_shell_layers(), 7);
    assert_eq!(region_config.bottom_shell_layers(), 5);
    assert!((region_config.sparse_infill_density() - 15.).abs() < 1e-9);

    print.process().expect("process");
    let object = &print.objects()[0];
    assert_eq!(object.layer_count(), 100);
    // Every posPerimeters .. posIroning milestone ran.
    for step in [
        PrintObjectStep::Perimeters,
        PrintObjectStep::PrepareInfill,
        PrintObjectStep::Infill,
        PrintObjectStep::Ironing,
    ] {
        assert!(object.is_step_done(step), "{step:?} not done");
    }

    let n = object.layer_count();
    for (i, layer) in object.layers().iter().enumerate() {
        let lr = &layer.regions()[0];
        // The cube is a single island per layer, so `wall_loops` loops.
        assert_eq!(
            count_loops(&lr.perimeters),
            region_config.wall_loops() as usize,
            "layer {i}: wrong wall count"
        );
        assert!(!lr.fills.entities.is_empty(), "layer {i}: no infill extrusions");
        // The extrusions must have real length, not just be empty containers.
        let perim_len = crate::libslic3r::unscale_(total_len(&lr.perimeters));
        let fill_len = crate::libslic3r::unscale_(total_len(&lr.fills));
        // Two loops around a ~19 mm square inset by the wall spacing.
        assert!(
            (140.0..165.0).contains(&perim_len),
            "layer {i}: perimeter length {perim_len:.1} mm out of range"
        );
        assert!(
            fill_len > 100.0,
            "layer {i}: infill length {fill_len:.1} mm is too short"
        );
        assert!(count_paths(&lr.fills) > 0, "layer {i}: no infill paths");

        let types: Vec<SurfaceType> = lr.fill_surfaces.surfaces.iter().map(|s| s.surface_type).collect();
        assert!(!types.is_empty(), "layer {i}: no fill surfaces");
        // `detect_surfaces_type` + `discover_horizontal_shells` make the bottom
        // `bottom_shell_layers` and the top `top_shell_layers` solid; a prismatic
        // cube has sparse infill in between.
        let is_bottom_shell = i < region_config.bottom_shell_layers() as usize;
        let is_top_shell = i + (region_config.top_shell_layers() as usize) >= n;
        let has_sparse = types.contains(&SurfaceType::Internal);
        let has_solid = types.iter().any(|t| {
            matches!(
                t,
                SurfaceType::Top
                    | SurfaceType::Bottom
                    | SurfaceType::BottomBridge
                    | SurfaceType::InternalSolid
                    // `bridge_over_infill` retypes the first solid layer above
                    // sparse infill; it is still a solid (bridged) shell.
                    | SurfaceType::InternalBridge
            )
        });
        if is_bottom_shell || is_top_shell {
            assert!(has_solid, "layer {i}: shell layer is not solid ({types:?})");
            // A solid 18.5 mm square at 0.45 mm spacing is roughly 760 mm of
            // extrusion; a sparse 15 % layer is a fraction of that.
            assert!(
                fill_len > 500.0,
                "layer {i}: solid shell only has {fill_len:.1} mm of infill"
            );
        } else {
            assert!(
                has_sparse,
                "layer {i}: internal layer has no sparse infill ({types:?})"
            );
            assert!(
                fill_len < 500.0,
                "layer {i}: sparse layer has {fill_len:.1} mm of infill, that is solid"
            );
        }
    }

    // The first layer is all bottom and the last all top, as
    // `prepare_infill_types_the_cube_bottom_middle_and_top` already asserts on
    // `slices`; here the *fill* surfaces must agree.
    let first_types: Vec<SurfaceType> = object.layers()[0].regions()[0]
        .fill_surfaces
        .surfaces
        .iter()
        .map(|s| s.surface_type)
        .collect();
    assert!(first_types
        .iter()
        .all(|t| matches!(t, SurfaceType::Bottom | SurfaceType::BottomBridge)));
    let last_types: Vec<SurfaceType> = object.layers()[n - 1].regions()[0]
        .fill_surfaces
        .surfaces
        .iter()
        .map(|s| s.surface_type)
        .collect();
    assert!(last_types.iter().all(|t| *t == SurfaceType::Top));
}

/// `skirt_loops = 2`, `skirt_height = 2` in the fixture process profile, so
/// `psSkirtBrim` must produce two skirt loops around the cube.
#[test]
fn process_generates_the_configured_skirt() {
    let mut print = applied_print();
    assert_eq!(print.config().skirt_loops(), 2);
    print.process().expect("process");
    assert_eq!(count_loops(print.skirt()), 2, "expected one loop per skirt_loops");
    // The skirt hull feeds the first-layer convex hull.
    assert!(!print.first_layer_convex_hull().points.is_empty());
}

/// A brim is generated when `brim_type` / `brim_width` ask for one. The fixture
/// profile ships `brim_type = None`, so the test overrides both.
#[test]
fn process_generates_a_brim_when_the_config_asks_for_one() {
    let model = calibration_cube_model();
    let mut config = ender3_s1_config();
    config.set_key_value(
        "brim_type",
        ConfigOption::enum_value(crate::print_config::BrimType::OuterOnly),
    );
    config.set_key_value("brim_width", ConfigOption::Float(5.0));
    let mut print = Print::new();
    print.apply(&model, config);
    let err = print.validate(None);
    assert!(err.is_empty(), "validate: {}", err.string);
    assert!(print.has_brim());
    assert!(print.objects()[0].has_brim());

    print.process().expect("process");
    assert_eq!(print.brim_map().len(), 1, "one brim collection per object");
    let brim = print.brim_map().values().next().unwrap();
    assert!(!brim.entities.is_empty(), "the brim carries no extrusions");
    // With `brim_type = NoBrim` nothing is generated.
    let mut print2 = applied_print();
    print2.process().expect("process");
    assert!(print2.brim_map().is_empty());
}

/// `tests/fff_print/test_skirt_brim.cpp`, "Original Slic3r Skirt/Brim tests" ->
/// "brim width to 1 with layer_width of 0.5" -> "2 brim lines": with a 1 mm brim
/// and a 0.5 mm first-layer line width, `Print::get_brimMap()` holds exactly two
/// entities in total.
///
/// # What is skipped from `test_skirt_brim.cpp`
///
/// Every other scenario there asserts on the *G-code* — it slices to a buffer and
/// walks it with a `GCodeReader` looking for extrusions at the support-material
/// speed ("Skirt height is honored", "Brim is generated", "Skirt area is smaller
/// than the brim", "Gcode generates", the two extruder-assignment scenarios,
/// "Large minimum skirt length"). The G-code generator is another agent's file in
/// this wave, so they belong with it. The two "brim ears" scenarios are `#if 0`
/// upstream and are skipped for the same reason upstream skips them.
#[test]
fn a_one_millimetre_brim_at_half_millimetre_line_width_is_two_lines() {
    let model = calibration_cube_model();
    let mut config = ender3_s1_config();
    config.set_key_value(
        "brim_type",
        ConfigOption::enum_value(crate::print_config::BrimType::OuterOnly),
    );
    config.set_key_value("brim_width", ConfigOption::Float(1.0));
    config.set_key_value("skirt_loops", ConfigOption::Int(0));
    config.set_key_value(
        "initial_layer_line_width",
        ConfigOption::FloatOrPercent(crate::config::FloatOrPercent::new(0.5, false)),
    );
    let mut print = Print::new();
    print.apply(&model, config);
    print.process().expect("process");

    let total_entities: usize = print.brim_map().values().map(|b| b.entities.len()).sum();
    assert_eq!(total_entities, 2, "expected two brim lines");
}
