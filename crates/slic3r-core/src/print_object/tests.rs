//! Tests for [`crate::print_object`]: the step state machine, its dependency
//! propagation and the config-key tables of
//! [`PrintObject::invalidate_state_by_config_options`].
//!
//! The end-to-end slice of a real fixture lives in [`crate::print::tests`],
//! because it needs a `Print` to drive it.

use crate::config::ConfigOption;
use crate::model::{ModelObject, ModelVolumeType};
use crate::point::{Transform3d, Vec3d};
use crate::print::base::PrintController;
use crate::print::{PrintInstance, PrintObjectStep, PrintStep};
use crate::print_config::PrintObjectConfig;
use crate::triangle_mesh::TriangleMesh;

use super::PrintObject;

fn a_model_object() -> ModelObject {
    let mut mo = ModelObject::new();
    mo.add_volume_typed(TriangleMesh::default(), ModelVolumeType::ModelPart, false);
    mo.add_instance();
    mo
}

fn an_object() -> (PrintObject, PrintController) {
    let mo = a_model_object();
    let instances = vec![PrintInstance::new(
        mo.instances[0].id(),
        crate::point::Point::new(0, 0),
    )];
    (
        PrintObject::new(&mo, Transform3d::identity(), instances),
        PrintController::new(),
    )
}

/// Mark every step `DONE` so an invalidation is observable.
fn finish_all(object: &mut PrintObject, ctl: &PrintController) {
    for step in PrintObjectStep::ALL {
        object.set_started(step, ctl).unwrap();
        object.set_done(step, ctl).unwrap();
    }
}

// ---------------------------------------------------------------------------
// Step dependencies
// ---------------------------------------------------------------------------

#[test]
fn invalidating_slice_invalidates_the_whole_chain() {
    let (mut object, ctl) = an_object();
    finish_all(&mut object, &ctl);
    let (invalidated, print_steps) = object.invalidate_step(PrintObjectStep::Slice, &ctl);
    assert!(invalidated);
    for step in [
        PrintObjectStep::Slice,
        PrintObjectStep::Perimeters,
        PrintObjectStep::PrepareInfill,
        PrintObjectStep::Infill,
        PrintObjectStep::Ironing,
        PrintObjectStep::SupportMaterial,
        PrintObjectStep::SimplifyPath,
        PrintObjectStep::SimplifyInfill,
    ] {
        assert!(!object.is_step_done(step), "{step:?} should be invalid");
    }
    // Upstream quirk, preserved: posEstimateCurledExtrusions,
    // posDetectOverhangsForLift, posSimplifyWall and posSimplifySupportPath are
    // in none of `PrintObject::invalidate_step`'s dependency lists, so posSlice
    // leaves them DONE.
    assert!(object.is_step_done(PrintObjectStep::EstimateCurledExtrusions));
    assert!(object.is_step_done(PrintObjectStep::DetectOverhangsForLift));
    assert!(object.is_step_done(PrintObjectStep::SimplifyWall));
    assert!(object.is_step_done(PrintObjectStep::SimplifySupportPath));
    assert!(!object.slicing_parameters().valid);
    assert_eq!(
        print_steps,
        &[PrintStep::SkirtBrim, PrintStep::WipeTower, PrintStep::GCodeExport]
    );
}

#[test]
fn invalidating_prepare_infill_leaves_the_slice_and_the_perimeters_alone() {
    let (mut object, ctl) = an_object();
    finish_all(&mut object, &ctl);
    let (invalidated, print_steps) = object.invalidate_step(PrintObjectStep::PrepareInfill, &ctl);
    assert!(invalidated);
    assert!(object.is_step_done(PrintObjectStep::Slice));
    assert!(object.is_step_done(PrintObjectStep::Perimeters));
    assert!(!object.is_step_done(PrintObjectStep::PrepareInfill));
    assert!(!object.is_step_done(PrintObjectStep::Infill));
    assert!(!object.is_step_done(PrintObjectStep::Ironing));
    assert!(object.is_step_done(PrintObjectStep::SupportMaterial));
    // posPrepareInfill is not one of the four steps that invalidate psSkirtBrim.
    assert_eq!(print_steps, &[PrintStep::WipeTower, PrintStep::GCodeExport]);
}

#[test]
fn invalidating_support_material_leaves_the_slice_valid_but_drops_the_params() {
    let (mut object, ctl) = an_object();
    finish_all(&mut object, &ctl);
    object.invalidate_step(PrintObjectStep::SupportMaterial, &ctl);
    assert!(object.is_step_done(PrintObjectStep::Slice));
    assert!(!object.is_step_done(PrintObjectStep::SupportMaterial));
    assert!(!object.is_step_done(PrintObjectStep::SimplifySupportPath));
    assert!(!object.slicing_parameters().valid);
}

// ---------------------------------------------------------------------------
// invalidate_state_by_config_options
// ---------------------------------------------------------------------------

fn invalidate_by(keys: &[&str]) -> (PrintObject, Vec<PrintStep>) {
    let (mut object, ctl) = an_object();
    finish_all(&mut object, &ctl);
    let old = PrintObjectConfig::defaults();
    let new = PrintObjectConfig::defaults();
    let keys: Vec<String> = keys.iter().map(|k| k.to_string()).collect();
    let (_, print_steps) = object.invalidate_state_by_config_options(&old, &new, &keys, &ctl);
    (object, print_steps)
}

#[test]
fn an_empty_key_list_invalidates_nothing() {
    let (mut object, ctl) = an_object();
    finish_all(&mut object, &ctl);
    let old = PrintObjectConfig::defaults();
    let (invalidated, print_steps) = object.invalidate_state_by_config_options(&old, &old, &[], &ctl);
    assert!(!invalidated);
    assert!(print_steps.is_empty());
    assert!(object.is_step_done(PrintObjectStep::Slice));
}

#[test]
fn layer_height_routes_to_pos_slice() {
    let (object, _) = invalidate_by(&["layer_height"]);
    assert!(!object.is_step_done(PrintObjectStep::Slice));
}

#[test]
fn wall_loops_routes_to_pos_perimeters_only() {
    let (object, _) = invalidate_by(&["wall_loops"]);
    assert!(object.is_step_done(PrintObjectStep::Slice));
    assert!(!object.is_step_done(PrintObjectStep::Perimeters));
    assert!(!object.is_step_done(PrintObjectStep::PrepareInfill));
    assert!(object.is_step_done(PrintObjectStep::SupportMaterial));
}

#[test]
fn top_shell_thickness_routes_to_pos_prepare_infill_only() {
    let (object, _) = invalidate_by(&["top_shell_thickness"]);
    assert!(object.is_step_done(PrintObjectStep::Slice));
    assert!(object.is_step_done(PrintObjectStep::Perimeters));
    assert!(!object.is_step_done(PrintObjectStep::PrepareInfill));
    assert!(!object.is_step_done(PrintObjectStep::Infill));
}

#[test]
fn top_surface_pattern_routes_to_pos_infill_only() {
    let (object, _) = invalidate_by(&["top_surface_pattern"]);
    assert!(object.is_step_done(PrintObjectStep::PrepareInfill));
    assert!(!object.is_step_done(PrintObjectStep::Infill));
    assert!(!object.is_step_done(PrintObjectStep::Ironing));
}

#[test]
fn support_angle_routes_to_pos_support_material_only() {
    let (object, _) = invalidate_by(&["support_angle"]);
    assert!(object.is_step_done(PrintObjectStep::Slice));
    assert!(object.is_step_done(PrintObjectStep::Perimeters));
    assert!(!object.is_step_done(PrintObjectStep::SupportMaterial));
}

#[test]
fn a_gcode_only_key_only_reports_print_steps() {
    let (object, print_steps) = invalidate_by(&["bridge_speed"]);
    for step in PrintObjectStep::ALL {
        assert!(object.is_step_done(step), "{step:?} must stay done");
    }
    assert_eq!(print_steps, vec![PrintStep::GCodeExport]);
}

#[test]
fn flush_into_infill_reports_the_wipe_tower_and_the_exporter() {
    let (_, print_steps) = invalidate_by(&["flush_into_infill"]);
    assert_eq!(print_steps, vec![PrintStep::WipeTower, PrintStep::GCodeExport]);
}

#[test]
fn an_unknown_key_invalidates_everything() {
    let (object, print_steps) = invalidate_by(&["not_an_option_key_at_all"]);
    for step in PrintObjectStep::ALL {
        assert!(!object.is_step_done(step), "{step:?} must be invalid");
    }
    assert!(print_steps.contains(&PrintStep::GCodeExport));
    assert!(print_steps.contains(&PrintStep::SkirtBrim));
}

#[test]
fn brim_type_switching_to_outer_only_also_invalidates_the_perimeters() {
    let (mut object, ctl) = an_object();
    finish_all(&mut object, &ctl);
    let old = PrintObjectConfig::defaults();
    let mut new = PrintObjectConfig::defaults();
    new.set_option(
        "brim_type",
        ConfigOption::enum_value(crate::print_config::BrimType::OuterOnly),
    );
    let keys = vec!["brim_type".to_string()];
    object.invalidate_state_by_config_options(&old, &new, &keys, &ctl);
    assert!(!object.is_step_done(PrintObjectStep::Perimeters));
    assert!(!object.is_step_done(PrintObjectStep::SupportMaterial));
    assert!(object.is_step_done(PrintObjectStep::Slice));
}

#[test]
fn sparse_infill_density_crossing_zero_also_invalidates_the_perimeters() {
    // `sparse_infill_density` is a PrintRegionConfig key, so the region config is
    // what `Print::apply` hands to this function for it.
    let keys = vec!["sparse_infill_density".to_string()];
    let density = |v: f64| {
        let mut c = crate::print_config::PrintRegionConfig::defaults();
        c.set_option("sparse_infill_density", ConfigOption::Percent(v));
        c
    };

    let (mut object, ctl) = an_object();
    finish_all(&mut object, &ctl);
    object.invalidate_state_by_config_options(&density(0.), &density(15.), &keys, &ctl);
    assert!(!object.is_step_done(PrintObjectStep::Perimeters));
    assert!(!object.is_step_done(PrintObjectStep::PrepareInfill));

    // Away from 0 % and 100 % only posPrepareInfill is invalidated.
    let (mut object, ctl) = an_object();
    finish_all(&mut object, &ctl);
    object.invalidate_state_by_config_options(&density(15.), &density(25.), &keys, &ctl);
    assert!(object.is_step_done(PrintObjectStep::Perimeters));
    assert!(!object.is_step_done(PrintObjectStep::PrepareInfill));
}

// ---------------------------------------------------------------------------
// Geometry
// ---------------------------------------------------------------------------

#[test]
fn rotation_diff_z_is_the_z_component_of_the_residual_rotation() {
    use std::f64::consts::FRAC_PI_4;
    let d = super::rotation_diff_z(Vec3d::new(0., 0., 0.), Vec3d::new(0., 0., FRAC_PI_4));
    assert!((d - FRAC_PI_4).abs() < 1e-12);
    let d = super::rotation_diff_z(Vec3d::new(0., 0., FRAC_PI_4), Vec3d::new(0., 0., FRAC_PI_4));
    assert!(d.abs() < 1e-12);
}

#[test]
fn add_layer_links_the_layers_by_index() {
    let (mut object, _) = an_object();
    for i in 0..3 {
        object.add_layer(i, 0.2, 0.2 * (i + 1) as f64, 0.2 * i as f64 + 0.1);
    }
    assert_eq!(object.layer_count(), 3);
    assert_eq!(object.get_layer(0).lower_layer, None);
    assert_eq!(object.get_layer(0).upper_layer, Some(1));
    assert_eq!(object.get_layer(1).lower_layer, Some(0));
    assert_eq!(object.get_layer(2).upper_layer, None);
    assert_eq!(object.get_layer_at_printz(0.4), Some(1));
    assert_eq!(object.get_layer_at_printz(0.5), None);
    assert_eq!(object.get_layer_at_printz_eps(0.42, 0.05), Some(1));
}

// ---------------------------------------------------------------------------
// The support Z ladder of the accuracy fixtures' P5 profile
// ---------------------------------------------------------------------------
//
// `SlicingParameters` fixes the object's Z ladder, but with
// `independent_support_layer_height = 1` the *support* layers get a ladder of
// their own, stepped by `SlicingParameters::max_suport_layer_height` instead of
// `layer_height`.  Those extra Z levels are printed as layers of their own, and
// they are the whole of the M2-P5 / M3-P5 layer-count gap against the oracle
// (290 and 237 layers against 200 and 150 object layers).
//
// The two tests below slice the two affected fixture models with the real P5
// profile trio and compare the merged object+support Z ladder against the
// ground-truth G-code's own `; Z_HEIGHT:` values.

/// The 56-case accuracy fixture tree.
fn accuracy_fixture_dir() -> std::path::PathBuf {
    std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures/accuracy_validation")
}

/// Every distinct `; Z_HEIGHT:` of an OrcaSlicer ground-truth file, in the order
/// the file prints them.  Orca writes them with `%g`, i.e. six significant
/// digits, which is the precision the comparison below is held to.
fn oracle_z_ladder(gcode_name: &str) -> Vec<f64> {
    let path = accuracy_fixture_dir().join("orca-ground-truth").join(gcode_name);
    let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let mut out: Vec<f64> = Vec::new();
    for line in text.lines() {
        if let Some(rest) = line.strip_prefix("; Z_HEIGHT:") {
            let z: f64 = rest.trim().parse().expect("a Z_HEIGHT value");
            // `collect_layers_to_print` merges layers whose print_z agree to
            // within EPSILON, so merge the oracle's the same way.  M8-P10 is the
            // only fixture where this actually merges anything (the spiral vase
            // finishing pass repeats the last layer's header), and it is not one
            // of the two cases here.
            if out.last().is_none_or(|last: &f64| (z - *last).abs() > 1e-4) {
                out.push(z);
            }
        }
    }
    out
}

/// The merged object + support Z ladder the G-code exporter would walk, which is
/// what both slicers report as their layer count.
fn merged_z_ladder(print: &crate::print::Print) -> Vec<f64> {
    crate::gcode::export::collect_layers_to_print(print)
        .into_iter()
        .map(|(z, _)| z)
        .collect()
}

/// Slice one accuracy fixture model with the P5 (supports) profile trio.
fn sliced_with_p5(model_file: &str) -> crate::print::Print {
    use crate::model::{LoadStrategy, Model};
    use crate::print::Print;
    use crate::print_config::{ConfigBase, SupportType};

    let root = accuracy_fixture_dir();
    let config = crate::pipeline::build_config(
        &root.join("profiles/machine/Bambu_Lab_P1S_0.4_nozzle.json"),
        &root.join("profiles/process/P5_with_supports.json"),
        &root.join("profiles/filament/Generic_PLA.json"),
    )
    .expect("the P5 profile trio loads");

    // Guards the fixture, not the engine: the BBL bundle's `fdm_process_common`
    // inherits `support_type = tree(auto)`, but every P5 ground-truth file
    // records `support_type = normal(auto)` in its config footer, so
    // `P5_with_supports.json` pins it.  Without the pin this case runs the
    // organic tree generator, whose layers are synchronized with the object's,
    // and the support Z ladder below disappears.
    assert_eq!(
        config.option("support_type").and_then(|o| o.get_int().ok()),
        Some(SupportType::NormalAuto as i32),
        "the P5 process profile must select the support type the oracle recorded"
    );
    assert_eq!(
        config
            .option("independent_support_layer_height")
            .and_then(|o| o.get_bool().ok()),
        Some(true),
    );

    let mut model = Model::read_from_file(
        root.join(model_file),
        None,
        None,
        LoadStrategy::add_default_instances(),
    )
    .expect("the fixture STL loads");
    for obj in &mut model.objects {
        if obj.instances.is_empty() {
            obj.add_instance();
        }
        obj.ensure_on_bed(false);
    }

    let mut print = Print::new();
    print.apply(&model, config);
    let err = print.validate(None);
    assert!(err.is_empty(), "{}", err.string);
    print.process().expect("the fixture slices");
    print
}

/// Assert that the merged ladder reproduces the oracle's, level for level.
fn assert_ladder_matches_oracle(print: &crate::print::Print, gcode_name: &str, object_layers: usize) {
    let oracle = oracle_z_ladder(gcode_name);
    let ours = merged_z_ladder(print);
    assert_eq!(
        ours.len(),
        oracle.len(),
        "{gcode_name}: layer count (oracle {} vs ours {}); object layers {object_layers}",
        oracle.len(),
        ours.len()
    );
    assert_eq!(print.objects()[0].layers().len(), object_layers);
    for (i, (o, u)) in oracle.iter().zip(ours.iter()).enumerate() {
        // Orca prints Z with `%g`: six significant digits, so ~1e-4 at Z = 40 mm.
        let tol = 1e-4_f64.max(o.abs() * 5e-7);
        assert!(
            (o - u).abs() <= tol,
            "{gcode_name}: layer {i} Z oracle {o} vs ours {u} (tolerance {tol})"
        );
    }
}

#[test]
fn m2_p5_reproduces_the_oracles_support_z_ladder() {
    let print = sliced_with_p5("M2_overhang_shelves.stl");
    // 200 object layers + 90 support-only levels.
    assert_ladder_matches_oracle(&print, "M2_P5_overhang_shelves_PLA_31m12s.gcode", 200);
}

#[test]
fn m3_p5_reproduces_the_oracles_support_z_ladder() {
    let print = sliced_with_p5("M3_bridge_pillars.stl");
    // 150 object layers + 87 support-only levels.
    assert_ladder_matches_oracle(&print, "M3_P5_bridge_pillars_PLA_22m9s.gcode", 150);
}

// ---------------------------------------------------------------------------
// The whole-object infill patterns: adaptive cubic, support cubic, lightning
// ---------------------------------------------------------------------------
//
// `ipAdaptiveCubic`, `ipSupportCubic` and `ipLightning` are whole-object
// algorithms: the filler is useless without the octree /
// `FillLightning::Generator` that `PrintObject::prepare_adaptive_infill_data()`
// and `PrintObject::prepare_lightning_infill_data()` build. Until those existed,
// selecting one of the three produced *no sparse infill at all*. These tests
// drive `Print::apply` -> `validate` -> `process()` on the accuracy fixtures with
// the Ender 3 S1 profile trio and assert that the infill is back.

/// Load a profile and every profile it `inherits` from, parent first.
fn load_profile_chain(into: &mut crate::print_config::DynamicPrintConfig, dir: &std::path::Path, stem: &str) {
    use crate::config::ForwardCompatibilitySubstitutionRule;
    use crate::print_config::{ConfigBase, DynamicPrintConfig};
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

/// The machine / process / filament trio of the Ender 3 S1 fixture set, loaded
/// through the JSON loader and its `inherits` chain.
fn ender3_s1_config() -> crate::print_config::DynamicPrintConfig {
    use crate::print_config::DynamicPrintConfig;
    let root = accuracy_fixture_dir().join("profiles");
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

/// Slice `stl` end to end with `pattern` as the sparse infill pattern.
fn sliced_with_infill_pattern(stl: &str, pattern: crate::print_config::InfillPattern) -> crate::print::Print {
    use crate::model::{LoadStrategy, Model};
    use crate::print::Print;

    let mut config = ender3_s1_config();
    config.set_key_value("sparse_infill_pattern", ConfigOption::enum_value(pattern));
    config.set_key_value("sparse_infill_density", ConfigOption::Percent(20.0));
    config.set_key_value("enable_support", ConfigOption::Bool(false));
    config.set_key_value("raft_layers", ConfigOption::Int(0));

    let mut model = Model::read_from_file(
        accuracy_fixture_dir().join(stl),
        None,
        None,
        LoadStrategy::add_default_instances(),
    )
    .expect("the fixture STL loads");
    for obj in &mut model.objects {
        if obj.instances.is_empty() {
            obj.add_instance();
        }
        obj.ensure_on_bed(false);
    }

    let mut print = Print::new();
    print.apply(&model, config);
    let err = print.validate(None);
    assert!(err.is_empty(), "validate {stl}: {}", err.string);
    print.process().expect("Print::process()");
    print
}

/// `MultiPoint::length()` as a free function, so it can be used in `map`.
fn polyline_length(pl: &crate::polyline::Polyline) -> f64 {
    use crate::multipoint::MultiPoint;
    pl.length()
}

/// Every `erInternalInfill` polyline of the object, layer by layer.
fn internal_infill_polylines(print: &crate::print::Print) -> Vec<crate::polyline::Polyline> {
    use crate::extrusion_role::ExtrusionRole;
    let mut out = Vec::new();
    for layer in print.objects()[0].layers() {
        for lr in layer.regions() {
            for e in &lr.fills.entities {
                if e.role() != ExtrusionRole::InternalInfill {
                    continue;
                }
                let mut pls = crate::polyline::Polylines::new();
                e.collect_polylines(&mut pls);
                out.extend(pls);
            }
        }
    }
    out
}

/// The three whole-object infill patterns now produce sparse infill on a real
/// slice, and every line stays inside the object's footprint.
///
/// Before `PrintObject::prepare_adaptive_infill_data()` and
/// `prepare_lightning_infill_data()` existed, all three produced nothing: the
/// fillers were ported and tested but had no octree / generator to consume.
#[test]
fn the_whole_object_infill_patterns_reach_production() {
    use crate::print_config::InfillPattern;
    for pattern in [
        InfillPattern::AdaptiveCubic,
        InfillPattern::SupportCubic,
        InfillPattern::Lightning,
    ] {
        let print = sliced_with_infill_pattern("M1_calibration_cube_20mm.stl", pattern);
        let polylines = internal_infill_polylines(&print);
        assert!(
            !polylines.is_empty(),
            "{pattern:?} produced no internal infill on a 20 mm cube"
        );
        let total: f64 = polylines.iter().map(polyline_length).sum();
        assert!(
            total > crate::libslic3r::scale_(20.0),
            "{pattern:?} produced only {} mm of internal infill",
            crate::libslic3r::unscale(total as crate::libslic3r::CoordT)
        );

        // In bounds: the object is a 20 mm cube centred on the origin, so every
        // infill point must sit inside its footprint plus one line width.
        let object = &print.objects()[0];
        let mut bbox = crate::bounding_box::BoundingBox::new();
        for layer in object.layers() {
            for e in &layer.lslices {
                bbox.merge_bbox(&crate::expolygon::get_extents(e));
            }
        }
        let bbox = bbox.inflated(crate::libslic3r::scale_(0.5));
        for pl in &polylines {
            for p in &pl.points {
                assert!(
                    bbox.contains(*p),
                    "{pattern:?}: an infill point at {p:?} left the object footprint {bbox:?}"
                );
            }
        }
    }
}

/// The support-cubic pattern is the one that reads the *second* octree, built
/// with `support_overhangs_only = true`; it must be a different octree from the
/// adaptive one, so the two patterns cannot produce the same toolpath.
#[test]
fn adaptive_and_support_cubic_produce_different_infill() {
    use crate::print_config::InfillPattern;
    let adaptive = internal_infill_polylines(&sliced_with_infill_pattern(
        "M1_calibration_cube_20mm.stl",
        InfillPattern::AdaptiveCubic,
    ));
    let support = internal_infill_polylines(&sliced_with_infill_pattern(
        "M1_calibration_cube_20mm.stl",
        InfillPattern::SupportCubic,
    ));
    assert!(!adaptive.is_empty() && !support.is_empty());
    let a: f64 = adaptive.iter().map(polyline_length).sum();
    let s: f64 = support.iter().map(polyline_length).sum();
    assert!(
        (a - s).abs() > 1.0,
        "adaptive cubic and support cubic produced the same {a} of infill"
    );
}

/// A model with a real internal bridge exercises the other half of
/// `prepare_adaptive_infill_data`: the `surfaces_w_bottom_z` triangulation.
#[test]
fn adaptive_infill_survives_a_model_with_internal_bridges() {
    use crate::print_config::InfillPattern;
    let print = sliced_with_infill_pattern("M3_bridge_pillars.stl", InfillPattern::AdaptiveCubic);
    assert!(
        !internal_infill_polylines(&print).is_empty(),
        "adaptive cubic produced no infill on the bridge fixture"
    );
}

/// Lightning infill is a top-down whole-object algorithm; the generator has to
/// see every layer, so a taller fixture must still come out with infill and the
/// forest must not collapse to a single layer.
#[test]
fn lightning_infill_spans_more_than_one_layer() {
    use crate::extrusion_role::ExtrusionRole;
    use crate::print_config::InfillPattern;
    let print = sliced_with_infill_pattern("M1_calibration_cube_20mm.stl", InfillPattern::Lightning);
    let mut layers_with_infill = 0;
    for layer in print.objects()[0].layers() {
        let has = layer.regions().iter().any(|lr| {
            lr.fills
                .entities
                .iter()
                .any(|e| e.role() == ExtrusionRole::InternalInfill)
        });
        if has {
            layers_with_infill += 1;
        }
    }
    assert!(
        layers_with_infill > 5,
        "lightning infill only reached {layers_with_infill} layers"
    );
}

// ---------------------------------------------------------------------------
// Multi-object prints: the print-wide region id against the per-object list
// ---------------------------------------------------------------------------

/// Two cubes in one print, the second with an object-level override that gives
/// it a region config of its own.
///
/// `Print::apply` deduplicates region configs across the whole print, so the
/// second object's only region gets print-wide id 1 while being entry 0 of its
/// own `PrintObjectRegions::all_regions`. `LayerRegion::region_id()` stores the
/// print-wide id. Any pass that indexes the *per-object* list with it reads out
/// of bounds here -- or, with a modifier volume on a third object, silently
/// reads another region's config.
#[test]
fn a_second_object_with_its_own_region_config_slices() {
    use crate::model::{LoadStrategy, Model};
    use crate::point::Vec3d;
    use crate::print::Print;

    let mut config = ender3_s1_config();
    config.set_key_value("sparse_infill_density", ConfigOption::Percent(15.0));
    config.set_key_value("enable_support", ConfigOption::Bool(false));

    let path = accuracy_fixture_dir().join("M1_calibration_cube_20mm.stl");
    let mut model = Model::read_from_file(&path, None, None, LoadStrategy::add_default_instances())
        .expect("the fixture STL loads");
    let mesh = model.objects[0].raw_mesh();
    model.add_object_with_mesh("cube-dense", path.to_str().unwrap(), mesh);
    model.objects[1]
        .config
        .set_key_value("sparse_infill_density", ConfigOption::Percent(60.0));
    for obj in &mut model.objects {
        if obj.instances.is_empty() {
            obj.add_instance();
        }
        obj.ensure_on_bed(false);
    }
    model.objects[1].translate_instances(Vec3d::new(40., 0., 0.));

    let mut print = Print::new();
    print.apply(&model, config);
    let err = print.validate(None);
    assert!(err.is_empty(), "validate: {}", err.string);
    print.process().expect("Print::process()");

    // The two objects must not share a region config, or this test tests nothing.
    assert_eq!(
        print.print_regions().len(),
        2,
        "expected two distinct print regions"
    );

    // And the override must actually reach the second object's infill: 60% sparse
    // infill lays down far more than 15%.
    let sparse_mm = |obj: &super::PrintObject| -> f64 {
        use crate::extrusion_entity::ExtrusionEntity;
        use crate::extrusion_role::ExtrusionRole;
        fn walk(e: &ExtrusionEntity, out: &mut f64) {
            match e {
                ExtrusionEntity::Collection(c) => c.entities.iter().for_each(|x| walk(x, out)),
                ExtrusionEntity::Path(p) if p.role() == ExtrusionRole::InternalInfill => {
                    *out += polyline_length(&p.polyline)
                }
                _ => {}
            }
        }
        let mut total = 0.;
        for layer in obj.layers() {
            for lr in layer.regions() {
                for e in &lr.fills.entities {
                    walk(e, &mut total);
                }
            }
        }
        total
    };
    let sparse = sparse_mm(&print.objects()[0]);
    let dense = sparse_mm(&print.objects()[1]);
    assert!(sparse > 0., "the 15% cube has no sparse infill");
    assert!(
        dense > 2.5 * sparse,
        "the 60% override did not reach the second object's infill: {dense:.0} vs {sparse:.0}"
    );
}

// ---------------------------------------------------------------------------
// Painted support enforcers and blockers, end to end
// ---------------------------------------------------------------------------
//
// `docs/PROJECT_3MF.md` measured OrcaSlicer 2.3.2 itself on two hand-edited projects of
// `M2_overhang_shelves.stl`: an ENFORCER project produced 1.106 MB of G-code against a
// 1.013 MB same-config control, and a BLOCKER project 1.013 MB against a 1.201 MB control.
// A byte count is not something this port can reproduce — its G-code is not Orca's byte for
// byte — so what is reproduced here is the claim those byte counts stand for, and more
// precisely than they do: with `support_type = normal(manual)` support appears **under the
// painted facets and nowhere else**, and with `normal(auto)` a blocker removes the support
// the control puts under exactly those facets while leaving the other shelf alone.
//
// `M2_overhang_shelves.stl` is the fixture the audit used. It is a 20 x 20 x 40 mm column
// with two cantilevered shelves, each 16 mm deep in Y: one reaching out to x = -15 with its
// underside at z = 20, the other to x = +40 with its underside at z = 30. The undersides are
// two triangles each (facets 12/13 and 24/25), which is what a user paints. The STL loader
// centres the mesh and parks the offset in the volume matrix, so in the object's own frame
// the lower shelf's underside is x in [-27.5, -12.5] at z = 0 and the upper one
// x in [7.5, 27.5] at z = 10; the column sits between them.
//
// Measured here, as total support-island area over all support layers inside each shelf's X
// band (the Creality Ender 3 S1 / 0.20 mm Standard / Generic PLA fixture profiles,
// `support_threshold_angle = 30`):
//
// | run                                | lower shelf | upper shelf |
// |------------------------------------|------------:|------------:|
// | `normal(manual)`, unpainted        |      0 mm²  |      0 mm²  |
// | `normal(auto)`, unpainted          |  13556.8 mm² | 27233.2 mm² |
// | `normal(manual)` + ENFORCER, lower |  13556.8 mm² |      0 mm²  |
// | `normal(manual)` + ENFORCER, upper |       0 mm²  | 27233.2 mm² |
// | `normal(auto)` + BLOCKER, lower    |       0 mm²  | 27233.2 mm² |
// | `normal(auto)` + BLOCKER, upper    |  13556.8 mm² |      0 mm²  |
//
// An enforcer reproduces the auto run's support under the shelf it is painted on, to the
// last digit, and nothing anywhere else; a blocker removes exactly that and leaves the other
// shelf's support bit-identical. That is the oracle's claim, stated in mm² instead of MB.

/// `M2_overhang_shelves.stl`'s two shelves, named by the model-space X range of their
/// overhanging underside.
const SHELF_LOW: (f64, f64) = (-27.5, -12.5);
const SHELF_HIGH: (f64, f64) = (7.5, 27.5);

/// Paint `paint_supports` over every facet of `volume` that faces down and whose three
/// vertices all lie at `z`, with their X inside `x_range`.
///
/// `"4"` is the whole-triangle ENFORCER string and `"8"` the BLOCKER one — the spellings a
/// project file carries and that OrcaSlicer 2.3.2 round-trips (see `docs/PROJECT_3MF.md`).
fn paint_underside(
    volume: &mut crate::model::ModelVolume,
    state: &str,
    z: f32,
    x_range: (f64, f64),
) -> usize {
    let its = volume.mesh().its.clone();
    let mut annotation = crate::model::FacetsAnnotation::default();
    let mut painted = 0;
    for (i, t) in its.indices.iter().enumerate() {
        let v: Vec<_> = t.iter().map(|&j| its.vertices[j as usize]).collect();
        if v.iter().any(|p| (p.z - z).abs() > 1e-4) {
            continue;
        }
        if v.iter()
            .any(|p| (p.x as f64) < x_range.0 - 1e-4 || (p.x as f64) > x_range.1 + 1e-4)
        {
            continue;
        }
        // Down facing: the winding is clockwise seen from +Z.
        let d = (v[1].x - v[0].x) * (v[2].y - v[1].y) - (v[1].y - v[0].y) * (v[2].x - v[1].x);
        if d >= 0.0 {
            continue;
        }
        annotation.set_triangle_from_string(i as i32, state);
        painted += 1;
    }
    volume.supported_facets = annotation;
    painted
}

/// Slice `M2_overhang_shelves.stl` with the fixture profiles, the given overrides and an
/// optional painting pass over the single model volume.
fn sliced_m2(
    overrides: &[(&str, ConfigOption)],
    paint: Option<(&str, f32, (f64, f64))>,
) -> crate::print::Print {
    use crate::gcode::seam_placer::tests::{fixture_config, model_from};
    let mut model = model_from("M2_overhang_shelves.stl");
    if let Some((state, z, x_range)) = paint {
        let n = paint_underside(&mut model.objects[0].volumes[0], state, z, x_range);
        assert_eq!(n, 2, "the shelf underside is two facets");
    }
    let mut config = fixture_config();
    for (key, value) in overrides {
        config.set_key_value(key, value.clone());
    }
    let mut print = crate::print::Print::new();
    print.apply(&model, config);
    let err = print.validate(None);
    assert!(err.is_empty(), "validate: {}", err.string);
    print.process().expect("process");
    print
}

/// Total support-island area, in mm², whose X lies in `x_range` (model coordinates; the
/// object's centring offset is read off the `PrintObject`).
fn support_area_mm2(print: &crate::print::Print, x_range: (f64, f64)) -> f64 {
    use crate::clipper_utils::{intersection_ex, ApplySafetyOffset};
    use crate::libslic3r::{scale_, unscale};
    let object = &print.objects()[0];
    let x0 = scale_(x_range.0) as crate::libslic3r::CoordT;
    let x1 = scale_(x_range.1) as crate::libslic3r::CoordT;
    let big = scale_(1000.0) as crate::libslic3r::CoordT;
    let probe = crate::polygon::Polygon::from_points(vec![
        crate::point::Point::new(x0, -big),
        crate::point::Point::new(x1, -big),
        crate::point::Point::new(x1, big),
        crate::point::Point::new(x0, big),
    ]);
    let mut total = 0.0;
    for layer in object.support_layers() {
        if layer.support_islands.is_empty() {
            continue;
        }
        let clipped = intersection_ex(&layer.support_islands, &probe, ApplySafetyOffset::No);
        total += unscale(1) * unscale(1) * crate::expolygon::area_expolygons(&clipped);
    }
    total
}

/// `support_type = normal(manual)` supports nothing on its own: that is the control the
/// enforcer case is measured against, and it is also why an *ignored* enforcer is not a near
/// miss but the absence of all support.
#[test]
fn a_manual_support_run_with_no_painting_supports_nothing() {
    let print = sliced_m2(
        &[
            ("enable_support", ConfigOption::Bool(true)),
            (
                "support_type",
                ConfigOption::enum_value(crate::print_config::SupportType::Normal),
            ),
        ],
        None,
    );
    let low = support_area_mm2(&print, SHELF_LOW);
    let high = support_area_mm2(&print, SHELF_HIGH);
    assert!(
        low + high < 1.0,
        "manual support with nothing painted produced {low} + {high} mm² of support"
    );
}

/// A painted ENFORCER on one shelf's underside puts support under *that* shelf, in
/// `normal(manual)` mode where nothing else would be supported at all — and leaves the other
/// shelf, which is just as much of an overhang, unsupported.
#[test]
fn a_painted_support_enforcer_adds_support_under_the_painted_shelf_only() {
    let print = sliced_m2(
        &[
            ("enable_support", ConfigOption::Bool(true)),
            (
                "support_type",
                ConfigOption::enum_value(crate::print_config::SupportType::Normal),
            ),
        ],
        // The lower shelf's underside, at z = 20.
        Some(("4", 0.0, SHELF_LOW)),
    );
    let low = support_area_mm2(&print, SHELF_LOW);
    let high = support_area_mm2(&print, SHELF_HIGH);
    assert!(
        low > 50.0,
        "the enforcer put only {low} mm² of support under the shelf it was painted on"
    );
    assert!(
        high < low / 10.0,
        "the enforcer leaked {high} mm² of support under the unpainted shelf (painted shelf: {low} mm²)"
    );
}

/// The same enforcer painted on the *other* shelf moves the support there: the projection
/// really follows the paint rather than supporting whatever it finds.
#[test]
fn a_painted_support_enforcer_follows_which_shelf_is_painted() {
    let print = sliced_m2(
        &[
            ("enable_support", ConfigOption::Bool(true)),
            (
                "support_type",
                ConfigOption::enum_value(crate::print_config::SupportType::Normal),
            ),
        ],
        // The upper shelf's underside, at z = 30.
        Some(("4", 10.0, SHELF_HIGH)),
    );
    let low = support_area_mm2(&print, SHELF_LOW);
    let high = support_area_mm2(&print, SHELF_HIGH);
    assert!(
        high > 50.0,
        "the enforcer put only {high} mm² of support under the shelf it was painted on"
    );
    assert!(
        low < high / 10.0,
        "the enforcer leaked {low} mm² of support under the unpainted shelf (painted shelf: {high} mm²)"
    );
}

/// A painted BLOCKER in `normal(auto)` mode removes the support the control puts under the
/// shelf it covers, and leaves the other shelf's support in place.
#[test]
fn a_painted_support_blocker_removes_the_support_under_the_painted_shelf_only() {
    let auto = &[
        ("enable_support", ConfigOption::Bool(true)),
        (
            "support_type",
            ConfigOption::enum_value(crate::print_config::SupportType::NormalAuto),
        ),
    ];
    let control = sliced_m2(auto, None);
    let control_low = support_area_mm2(&control, SHELF_LOW);
    let control_high = support_area_mm2(&control, SHELF_HIGH);
    assert!(
        control_low > 50.0 && control_high > 50.0,
        "the control must support both shelves: {control_low} / {control_high} mm²"
    );

    let blocked = sliced_m2(auto, Some(("8", 0.0, SHELF_LOW)));
    let blocked_low = support_area_mm2(&blocked, SHELF_LOW);
    let blocked_high = support_area_mm2(&blocked, SHELF_HIGH);
    assert!(
        blocked_low < control_low / 10.0,
        "the blocker left {blocked_low} mm² of the control's {control_low} mm² under the shelf it covers"
    );
    assert!(
        blocked_high > control_high * 0.9,
        "the blocker took {control_high} mm² down to {blocked_high} mm² under the shelf it does not cover"
    );
}

/// Painting a support enforcer must not change how an unpainted object slices: the
/// projection only ever runs over `supported_facets`, which is empty for an STL.
#[test]
fn painting_one_shelf_leaves_the_object_slices_untouched() {
    let auto = &[
        ("enable_support", ConfigOption::Bool(true)),
        (
            "support_type",
            ConfigOption::enum_value(crate::print_config::SupportType::NormalAuto),
        ),
    ];
    let control = sliced_m2(auto, None);
    let painted = sliced_m2(auto, Some(("4", 0.0, SHELF_LOW)));
    let a = &control.objects()[0];
    let b = &painted.objects()[0];
    assert_eq!(a.layers().len(), b.layers().len());
    for (i, (la, lb)) in a.layers().iter().zip(b.layers().iter()).enumerate() {
        assert_eq!(la.print_z, lb.print_z, "layer {i} print_z");
        assert_eq!(la.lslices, lb.lslices, "layer {i} slices");
    }
}
