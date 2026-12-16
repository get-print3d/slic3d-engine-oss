//! Tests for the ported `PrintConfigDef` option table, the legacy migrations and
//! the static / dynamic configuration stores.
//!
//! The upstream Catch2 suite is `tests/libslic3r/test_config.cpp`. It predates
//! Orca's key renaming, so most of its option keys (`perimeters`,
//! `perimeter_extrusion_width`, `first_layer_extrusion_width`, `bed_temperature`,
//! `perimeter_speed`, `end_gcode`) no longer exist in this option table; each
//! scenario is ported with the Orca key that replaced it, noted in place.

use std::collections::BTreeSet;
use std::path::PathBuf;

use crate::config::{
    ConfigOption, ConfigOptionMode, ConfigOptionType, ConfigSubstitutionContext, FloatOrPercent,
    ForwardCompatibilitySubstitutionRule,
};

use super::dynamic::{ConfigBase, DynamicPrintConfig};
use super::enums::*;
use super::statics::{FullPrintConfig, StaticConfigClass};
use super::{handle_legacy, print_config_def};

fn substitutions() -> ConfigSubstitutionContext {
    ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::Disable)
}

fn fixture_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures/accuracy_validation/profiles")
}

// ---------------------------------------------------------------------------
// The option table itself
// ---------------------------------------------------------------------------

#[test]
fn option_table_size_and_shape() {
    let def = print_config_def();
    // 599 distinct keys from the textual `this->add()` calls of
    // init_common_params()/init_fff_params() (`preset_names`,
    // `outer_wall_acceleration`, `retract_lift_above` and `retract_lift_below`
    // are each added twice upstream; `ConfigDef::add()` returns the existing
    // definition, so the second call only edits the first one), plus the 12
    // machine-limit options of the XYZE loop and the 16 nullable `filament_*`
    // extruder overrides.
    //
    // 581 before the v2.3.2 pin bump: it added 18 keys to `PrintConfigDef`
    // (`brim_use_efc_outline`, `enable_power_loss_recovery`, the two
    // `enable_tower_interface_*`, the four `filament_ironing_*`, the five
    // `filament_tower_*`, `file_start_gcode`, `ironing_angle_fixed`,
    // `printer_agent`, `support_object_skip_flush`, `wipe_tower_type`) and
    // removed none. `print_time_sec` and `used_filament_length` were added
    // upstream too, but to `PrintStatisticsConfigDef`, which this port does
    // not define.
    assert_eq!(def.len(), 599 + 12 + 16);
    for (key, d) in &def.config_def().options {
        assert!(
            d.create_default_option().is_ok(),
            "{key}: cannot create a default"
        );
        assert_eq!(d.opt_key, *key);
        assert_ne!(d.ty, ConfigOptionType::None, "{key}");
    }
}

#[test]
fn spot_check_defaults_against_the_cpp_table() {
    let def = print_config_def();
    let f = |key: &str| -> f64 {
        def.get(key)
            .unwrap_or_else(|| panic!("{key}"))
            .default_value
            .as_ref()
            .unwrap()
            .get_float()
            .unwrap()
    };
    let i = |key: &str| -> i32 {
        def.get(key)
            .unwrap_or_else(|| panic!("{key}"))
            .default_value
            .as_ref()
            .unwrap()
            .get_int()
            .unwrap()
    };
    let b = |key: &str| -> bool {
        def.get(key)
            .unwrap_or_else(|| panic!("{key}"))
            .default_value
            .as_ref()
            .unwrap()
            .get_bool()
            .unwrap()
    };
    let s = |key: &str| -> String {
        def.get(key)
            .unwrap_or_else(|| panic!("{key}"))
            .default_value
            .as_ref()
            .unwrap()
            .serialize()
            .unwrap()
    };

    // Scalars.
    assert_eq!(f("layer_height"), 0.2);
    assert_eq!(f("initial_layer_print_height"), 0.2);
    assert_eq!(i("wall_loops"), 2);
    assert_eq!(i("top_shell_layers"), 4);
    assert_eq!(i("bottom_shell_layers"), 3);
    assert_eq!(f("elefant_foot_compensation"), 0.0);
    assert_eq!(i("elefant_foot_compensation_layers"), 1);
    assert_eq!(f("printable_height"), 100.0);
    assert_eq!(f("bridge_flow"), 1.0);
    assert_eq!(f("outer_wall_speed"), 60.0);
    assert_eq!(f("inner_wall_speed"), 60.0);
    assert_eq!(f("travel_speed"), 120.0);
    assert_eq!(i("skirt_height"), 1);
    assert!(!b("spiral_mode"));
    assert!(!b("enable_support"));
    assert!(!b("gcode_comments"));
    assert!(b("gcode_label_objects"));
    assert!(b("detect_narrow_internal_solid_infill"));

    // Percent / FloatOrPercent.
    assert_eq!(s("sparse_infill_density"), "20%");
    assert_eq!(s("min_bead_width"), "85%");
    assert_eq!(s("initial_layer_min_bead_width"), "85%");
    // `0` means "derive from line_width".
    assert_eq!(s("outer_wall_line_width"), "0");
    assert_eq!(s("infill_anchor"), "400%");

    // Vectors.
    assert_eq!(s("nozzle_diameter"), "0.4");
    assert_eq!(s("filament_diameter"), "1.75");
    assert_eq!(s("printable_area"), "0x0,200x0,200x200,0x200");

    // Enums serialize back to their upstream key.
    assert_eq!(s("sparse_infill_pattern"), "crosshatch");
    assert_eq!(s("top_surface_pattern"), "monotonicline");
    assert_eq!(s("bottom_surface_pattern"), "monotonic");
    assert_eq!(s("seam_position"), "aligned");
    assert_eq!(s("wall_generator"), "arachne");
    assert_eq!(s("brim_type"), "auto_brim");

    // A key added twice keeps the *last* definition's values, because
    // `ConfigDef::add()` reuses the existing entry.
    assert_eq!(f("outer_wall_acceleration"), 500.0);
}

#[test]
fn option_types_are_exact() {
    use ConfigOptionType as T;
    let def = print_config_def();
    for (key, want) in [
        ("wall_loops", T::Int),
        ("layer_height", T::Float),
        ("outer_wall_line_width", T::FloatOrPercent),
        ("sparse_infill_density", T::Percent),
        ("filament_diameter", T::Floats),
        ("nozzle_diameter", T::Floats),
        ("nozzle_temperature", T::Ints),
        ("spiral_mode", T::Bool),
        ("wipe", T::Bools),
        ("filament_type", T::Strings),
        ("printable_area", T::Points),
        ("extruder_printable_area", T::PointsGroups),
        ("sparse_infill_pattern", T::Enum),
        ("z_hop_types", T::Enums),
        ("bed_mesh_min", T::Point),
        ("machine_start_gcode", T::String),
    ] {
        assert_eq!(def.get(key).unwrap_or_else(|| panic!("{key}")).ty, want, "{key}");
    }
}

#[test]
fn min_max_and_ratio_over_are_carried_over() {
    let def = print_config_def();
    let d = def.get("outer_wall_line_width").unwrap();
    assert_eq!(d.ratio_over, "nozzle_diameter");
    assert_eq!(d.min, 0.0);
    assert_eq!(d.max, 1000.0);
    assert_eq!(d.max_literal, 10.0);

    // The `max_temp` local of init_fff_params() is 1500.
    assert_eq!(def.get("chamber_temperature").unwrap().max, 1500.0);

    // Unset bounds stay at the numeric limits -- `-FLT_MAX` / `FLT_MAX` since
    // `dc27345b0`, not `INT_MIN` / `INT_MAX`.
    let d = def.get("machine_start_gcode").unwrap();
    assert_eq!((d.min, d.max), (-f32::MAX, f32::MAX));
}

/// `ConfigOptionDef::min` / `max` were `int` until v2.3.2, so a float literal
/// such as `def->min = 0.5` truncated towards zero on assignment and the bound
/// did nothing at all. `dc27345b0` made them `float`. This pins the nine bounds
/// `PrintConfig.cpp` writes fractionally; before the bump every one of them
/// read as its truncated integer.
#[test]
fn fractional_min_max_literals_survive() {
    let def = print_config_def();
    let min_of = |k: &str| def.get(k).unwrap().min;
    let max_of = |k: &str| def.get(k).unwrap().max;

    assert_eq!(min_of("fuzzy_skin_scale"), 0.1f32); // `def->min = 0.1f`
    assert_eq!(min_of("fuzzy_skin_persistence"), 0.01f32);
    assert_eq!(min_of("fuzzy_skin_point_distance"), 0.01f32);
    assert_eq!(min_of("interlocking_beam_width"), 0.01f32);
    assert_eq!(min_of("print_flow_ratio"), 0.01f32);
    assert_eq!(min_of("tree_support_tip_diameter"), 0.1f32); // `def->min = 0.1f`
    assert_eq!(
        min_of("max_volumetric_extrusion_rate_slope_segment_length"),
        0.5f32
    );
    assert_eq!(max_of("default_junction_deviation"), 0.5f32);
    assert_eq!(max_of("machine_max_junction_deviation"), 0.5f32);

    // Integral bounds are unaffected.
    assert_eq!(max_of("bridge_flow"), 2.0);
    assert_eq!(max_of("min_length_factor"), 25.0);
}

/// `ConfigOptionDef::is_value_valid` (Config.cpp:103-118, OrcaSlicer v2.3.2).
#[test]
fn is_value_valid_honours_the_three_upstream_quirks() {
    let def = print_config_def();

    // `fuzzy_skin_point_distance`: min 0.01, max 5.
    let d = def.get("fuzzy_skin_point_distance").unwrap();
    assert!(d.is_value_valid(0.3));
    assert!(!d.is_value_valid(0.0));
    assert!(!d.is_value_valid(6.0));
    // Within 1e-4 of a bound is accepted even though it is outside it.
    assert!(d.is_value_valid(0.009_95));
    assert!(d.is_value_valid(5.000_05));
    // ...but 1e-3 outside is not.
    assert!(!d.is_value_valid(0.009));
    assert!(!d.is_value_valid(5.001));

    // `min == 0` rejects negatives ahead of the tolerance, so -1e-9 fails
    // against `min = 0` where it would have passed against `min = 0.0001`.
    let zero_min = def.get("bridge_flow").unwrap();
    assert_eq!(zero_min.min, 0.0);
    assert!(!zero_min.is_value_valid(-1e-9));
    assert!(zero_min.is_value_valid(0.0));

    // NaN is the nil marker: valid for a nullable option, invalid otherwise.
    let nullable = def.get("filament_ironing_spacing").unwrap();
    assert!(nullable.nullable);
    assert!(nullable.is_value_valid(f64::NAN));
    assert!(!zero_min.nullable);
    assert!(!zero_min.is_value_valid(f64::NAN));

    // An option with no bounds accepts anything finite.
    let unbounded = def.get("machine_start_gcode").unwrap();
    assert!(unbounded.is_value_valid(-1e30));
    assert!(unbounded.is_value_valid(1e30));
}

#[test]
fn nullable_filament_overrides_mirror_their_extruder_option() {
    let def = print_config_def();
    for key in super::defs::FILAMENT_EXTRUDER_OVERRIDE_KEYS {
        let raw = key.strip_prefix("filament_").unwrap();
        let src = def.get(raw).unwrap_or_else(|| panic!("{raw}"));
        let ovr = def.get(key).unwrap_or_else(|| panic!("{key}"));
        assert!(ovr.nullable, "{key} must be nullable");
        assert_eq!(ovr.ty, src.ty, "{key}");
        assert_eq!(ovr.min, src.min, "{key}");
        assert_eq!(ovr.max, src.max, "{key}");
        assert!(ovr.default_value.as_ref().unwrap().nullable(), "{key}");
    }
    // The four keys that stay visible in simple mode.
    assert_eq!(
        def.get("filament_retraction_length").unwrap().mode,
        ConfigOptionMode::Simple
    );
    assert_eq!(
        def.get("filament_wipe_distance").unwrap().mode,
        ConfigOptionMode::Advanced
    );
}

#[test]
fn machine_limit_axes_are_generated_for_xyze() {
    let def = print_config_def();
    let ser = |k: &str| {
        def.get(k)
            .unwrap_or_else(|| panic!("{k}"))
            .default_value
            .as_ref()
            .unwrap()
            .serialize()
            .unwrap()
    };
    for (axis, feed, acc, jerk) in [
        ("x", "500,200", "1000,1000", "10,10"),
        ("y", "500,200", "1000,1000", "10,10"),
        ("z", "12,12", "500,200", "0.2,0.4"),
        ("e", "120,120", "5000,5000", "2.5,2.5"),
    ] {
        assert_eq!(ser(&format!("machine_max_speed_{axis}")), feed);
        assert_eq!(ser(&format!("machine_max_acceleration_{axis}")), acc);
        assert_eq!(ser(&format!("machine_max_jerk_{axis}")), jerk);
    }
}

#[test]
fn extruder_option_keys_and_the_uncalled_filament_list() {
    let def = print_config_def();
    assert!(def
        .extruder_option_keys()
        .contains(&"nozzle_diameter".to_string()));
    assert!(def.extruder_retract_keys().windows(2).all(|w| w[0] <= w[1]));
    // Upstream quirk: the PrintConfigDef constructor never calls
    // init_filament_option_keys(), so both filament lists stay empty.
    assert!(def.filament_option_keys().is_empty());
    assert!(def.filament_retract_keys().is_empty());
    // Calling it explicitly fills them in.
    let mut own = super::PrintConfigDef::new();
    own.init_filament_option_keys();
    assert_eq!(own.filament_option_keys().len(), 24);
    assert_eq!(own.filament_retract_keys().len(), 16);
}

// ---------------------------------------------------------------------------
// FullPrintConfig / the static classes
// ---------------------------------------------------------------------------

#[test]
fn full_print_config_keys_are_all_defined() {
    let def = print_config_def();
    let cfg = FullPrintConfig::defaults();
    let keys = cfg.keys();
    assert!(!keys.is_empty());
    for key in &keys {
        assert!(def.has(key), "FullPrintConfig key `{key}` has no definition");
        // Each key is initialized from the definition's default value.
        assert_eq!(
            cfg.option(key).unwrap(),
            &def.get(key).unwrap().create_default_option().unwrap(),
            "{key}"
        );
    }
    // Upstream `StaticCache::finalize()` iterates the definition map, so members
    // without a definition never make it into keys(). Exactly six upstream
    // members are in that position.
    let members: BTreeSet<&str> = StaticConfigClass::FullPrint.members().iter().copied().collect();
    let undefined: Vec<&str> = members.iter().copied().filter(|m| !def.has(m)).collect();
    assert_eq!(
        undefined,
        vec![
            "bbl_bed_temperature_gcode",
            "filament_colour_new",
            "ironing_direction",
            "thumbnail_size",
            "wall_infill_order",
            "wipe_tower_per_color_wipe",
        ]
    );
    assert_eq!(keys.len(), members.len() - undefined.len());
}

#[test]
fn the_subclass_key_sets_are_contained_in_full_print_config() {
    let full: BTreeSet<String> = FullPrintConfig::keys_ref().iter().cloned().collect();
    for class in [
        StaticConfigClass::PrintObject,
        StaticConfigClass::PrintRegion,
        StaticConfigClass::MachineEnvelope,
        StaticConfigClass::GCode,
        StaticConfigClass::Print,
    ] {
        for k in class.keys() {
            assert!(full.contains(k), "{k} is not in FullPrintConfig");
        }
    }
    // PrintConfig is the union of MachineEnvelopeConfig, GCodeConfig and its own.
    let print: BTreeSet<&String> = StaticConfigClass::Print.keys().iter().collect();
    for class in [StaticConfigClass::MachineEnvelope, StaticConfigClass::GCode] {
        for k in class.keys() {
            assert!(print.contains(k), "{k} is not in PrintConfig");
        }
    }
}

#[test]
fn typed_accessors_read_the_defaults() {
    let cfg = FullPrintConfig::defaults();
    assert_eq!(cfg.layer_height(), 0.2);
    assert_eq!(cfg.wall_loops(), 2);
    assert_eq!(cfg.sparse_infill_density(), 20.0);
    assert_eq!(cfg.nozzle_diameter(), &[0.4]);
    assert_eq!(cfg.filament_diameter(), &[1.75]);
    assert_eq!(cfg.sparse_infill_pattern(), InfillPattern::CrossHatch);
    assert_eq!(cfg.gcode_flavor(), GCodeFlavor::MarlinLegacy);
    assert_eq!(cfg.seam_position(), SeamPosition::Aligned);
    assert_eq!(cfg.bridge_flow(), 1.0);
    assert!(!cfg.spiral_mode());
    assert_eq!(cfg.outer_wall_line_width(), FloatOrPercent::new(0., false));
}

#[test]
fn defaults_validate_cleanly() {
    let cfg = FullPrintConfig::defaults();
    let errors = super::validate(&cfg, false);
    assert!(errors.is_empty(), "{errors:?}");
}

// ---------------------------------------------------------------------------
// test_config.cpp: "Generic config validation performs as expected."
// ---------------------------------------------------------------------------

#[test]
fn validation_accepts_a_percentage_line_width() {
    // Upstream: `perimeter_extrusion_width` = "250%".
    let mut config = DynamicPrintConfig::full_print_config();
    config
        .set_deserialize("outer_wall_line_width", "250%", &mut substitutions())
        .unwrap();
    assert!(config.validate(false).is_empty());
}

#[test]
fn validation_rejects_a_negative_line_width() {
    // Upstream: `perimeter_extrusion_width` = -10.
    let mut config = DynamicPrintConfig::full_print_config();
    config.set_key_value(
        "outer_wall_line_width",
        ConfigOption::FloatOrPercent(FloatOrPercent::new(-10., false)),
    );
    let errors = config.validate(false);
    assert!(!errors.is_empty());
    assert!(errors.contains_key("outer_wall_line_width"), "{errors:?}");
}

#[test]
fn validation_rejects_negative_wall_loops() {
    // Upstream: `perimeters` = -10.
    let mut config = DynamicPrintConfig::full_print_config();
    config.set_key_value("wall_loops", ConfigOption::Int(-10));
    let errors = config.validate(false);
    assert_eq!(
        errors.get("wall_loops").map(String::as_str),
        Some("invalid value -10")
    );
}

#[test]
fn validate_error_strings_are_verbatim() {
    // The CLI pattern-matches these, so the exact spelling matters.
    let mut cfg = FullPrintConfig::defaults();
    cfg.set_option("layer_height", ConfigOption::Float(0.));
    let errors = super::validate(&cfg, false);
    assert_eq!(
        errors.get("layer_height").map(String::as_str),
        Some("invalid value 0.000000")
    );

    let mut cfg = FullPrintConfig::defaults();
    cfg.set_option("spiral_mode", ConfigOption::Bool(true));
    let errors = super::validate(&cfg, true);
    assert_eq!(
        errors.get("wall_loops").map(String::as_str),
        Some("Invalid value when spiral vase mode is enabled: 2")
    );
    assert_eq!(
        errors.get("sparse_infill_density").map(String::as_str),
        Some("Invalid value when spiral vase mode is enabled: 20.000000")
    );

    let mut cfg = FullPrintConfig::defaults();
    cfg.set_option("use_firmware_retraction", ConfigOption::Bool(true));
    cfg.set_option("gcode_flavor", ConfigOption::enum_value(GCodeFlavor::NoExtrusion));
    let errors = super::validate(&cfg, false);
    assert_eq!(
        errors.get("use_firmware_retraction").map(String::as_str),
        Some(
            "--use-firmware-retraction is only supported by Klipper, Marlin, Smoothie, \
             RepRapFirmware, Repetier and Machinekit firmware"
        )
    );

    // The out-of-range branch.
    let mut cfg = FullPrintConfig::defaults();
    cfg.set_option("wall_loops", ConfigOption::Int(2000));
    let errors = super::validate(&cfg, false);
    // `std::to_string(optdef->min)` is `%f` on a `float` since `dc27345b0`
    // made the bounds floats, so the range reads `[0.000000,1000.000000]`
    // where it used to read `[0,1000]`.
    assert_eq!(
        errors.get("wall_loops").map(String::as_str),
        Some("2000 not in range [0.000000,1000.000000]")
    );
}

// ---------------------------------------------------------------------------
// test_config.cpp: "Config accessor functions perform as expected."
// ---------------------------------------------------------------------------

#[test]
fn boolean_option_round_trip() {
    let mut config = DynamicPrintConfig::full_print_config();
    config.set_key_value("gcode_comments", ConfigOption::Bool(true));
    assert!(config.option("gcode_comments").unwrap().get_bool().unwrap());

    // A string "1" deserializes to true.
    config
        .set_deserialize("gcode_comments", "1", &mut substitutions())
        .unwrap();
    assert!(config.option("gcode_comments").unwrap().get_bool().unwrap());

    // Something other than 0/1 fails, and the value is unchanged.
    config
        .set_deserialize("gcode_comments", "0", &mut substitutions())
        .unwrap();
    assert!(config
        .set_deserialize("gcode_comments", "Z", &mut substitutions())
        .is_err());
    assert!(!config.option("gcode_comments").unwrap().get_bool().unwrap());
}

#[test]
fn numeric_option_from_a_serialized_string() {
    // Upstream: `bed_temperature` = "100".
    let mut config = DynamicPrintConfig::full_print_config();
    config
        .set_deserialize("hot_plate_temp", "100", &mut substitutions())
        .unwrap();
    assert_eq!(
        config.option("hot_plate_temp").unwrap().get_int_at(0).unwrap(),
        100
    );
}

#[test]
fn a_non_numeric_value_is_rejected_and_leaves_the_value_alone() {
    // Upstream: `perimeter_speed` = "zzzz", default 60.
    let mut config = DynamicPrintConfig::full_print_config();
    assert!(config
        .set_deserialize("inner_wall_speed", "zzzz", &mut substitutions())
        .is_err());
    assert_eq!(
        config.option("inner_wall_speed").unwrap().get_float().unwrap(),
        60.0
    );
}

#[test]
fn float_or_percent_from_strings() {
    // Upstream: `first_layer_extrusion_width`.
    let mut config = DynamicPrintConfig::full_print_config();
    config
        .set_deserialize("initial_layer_line_width", "100%", &mut substitutions())
        .unwrap();
    let ConfigOption::FloatOrPercent(v) = config.option("initial_layer_line_width").unwrap() else {
        panic!("wrong type")
    };
    assert!(v.percent);
    assert_eq!(v.value, 100.);

    config
        .set_deserialize("initial_layer_line_width", "100", &mut substitutions())
        .unwrap();
    let ConfigOption::FloatOrPercent(v) = config.option("initial_layer_line_width").unwrap() else {
        panic!("wrong type")
    };
    assert!(!v.percent);
    assert_eq!(v.value, 100.);
}

#[test]
fn an_unknown_option_is_rejected() {
    let mut config = DynamicPrintConfig::full_print_config();
    assert!(matches!(
        config.set_deserialize_raw("deadbeef_invalid_option", "1", &mut substitutions(), false),
        Err(crate::config::ConfigError::UnknownOption(_))
    ));
    assert!(config.option("deadbeef_invalid_option").is_none());
}

#[test]
fn getters_return_the_default_of_an_unset_option() {
    // Upstream asserts layer_height == 0.3 for PrusaSlicer; Orca's default is 0.2.
    let config = DynamicPrintConfig::full_print_config();
    assert_eq!(config.option("layer_height").unwrap().get_float().unwrap(), 0.2);
    assert_eq!(config.option("raft_layers").unwrap().get_int().unwrap(), 0);
    assert!(!config.option("enable_support").unwrap().get_bool().unwrap());
}

#[test]
fn aliases_resolve_on_deserialize() {
    // `inner_wall_speed` carries the legacy alias `perimeter_feed_rate`.
    let mut config = DynamicPrintConfig::full_print_config();
    config
        .set_deserialize_raw("perimeter_feed_rate", "42", &mut substitutions(), false)
        .unwrap();
    assert_eq!(
        config.option("inner_wall_speed").unwrap().get_float().unwrap(),
        42.0
    );
}

#[test]
fn apply_diff_and_equals() {
    let a = DynamicPrintConfig::full_print_config();
    let mut b = a.clone();
    assert!(a.diff(&b).is_empty());
    assert!(a.equals(&b, None));
    b.set_key_value("layer_height", ConfigOption::Float(0.3));
    assert_eq!(a.diff(&b), vec!["layer_height".to_string()]);
    let mut skip = BTreeSet::new();
    skip.insert("layer_height".to_string());
    assert!(a.equals(&b, Some(&skip)));

    let mut c = DynamicPrintConfig::new();
    c.apply(&b, true).unwrap();
    assert_eq!(c.option("layer_height").unwrap().get_float().unwrap(), 0.3);
}

#[test]
fn get_abs_value_follows_ratio_over() {
    let mut config = DynamicPrintConfig::full_print_config();
    config.set_key_value(
        "line_width",
        ConfigOption::FloatOrPercent(FloatOrPercent::new(0.42, false)),
    );
    assert_eq!(config.get_abs_value("line_width").unwrap(), 0.42);

    // An Orca addition: a `*_line_width` of 0 falls back to `line_width`.
    config.set_key_value(
        "inner_wall_line_width",
        ConfigOption::FloatOrPercent(FloatOrPercent::new(0., false)),
    );
    assert_eq!(config.get_abs_value("inner_wall_line_width").unwrap(), 0.42);

    // The two-argument form takes the ratio explicitly.
    assert_eq!(
        config.get_abs_value_over("outer_wall_line_width", 0.4).unwrap(),
        0.
    );
    config.set_key_value(
        "outer_wall_line_width",
        ConfigOption::FloatOrPercent(FloatOrPercent::new(50., true)),
    );
    assert_eq!(
        config.get_abs_value_over("outer_wall_line_width", 0.4).unwrap(),
        0.2
    );
}

#[test]
fn set_num_extruders_resizes_the_per_extruder_vectors() {
    let mut config = DynamicPrintConfig::full_print_config();
    assert_eq!(config.option("nozzle_diameter").unwrap().size(), 1);
    config.set_num_extruders(3).unwrap();
    assert_eq!(config.option("nozzle_diameter").unwrap().size(), 3);
    // Upstream `resize()` duplicates the first value, not the last.
    assert_eq!(
        config.option("nozzle_diameter").unwrap().get_float_at(2).unwrap(),
        0.4
    );
}

#[test]
fn normalize_fdm_spiral_mode() {
    let mut config = DynamicPrintConfig::full_print_config();
    config.set_key_value("spiral_mode", ConfigOption::Bool(true));
    config.set_key_value("wall_loops", ConfigOption::Int(3));
    config.set_key_value("top_shell_layers", ConfigOption::Int(5));
    config.set_key_value("sparse_infill_density", ConfigOption::Percent(20.));
    config.normalize_fdm(1);
    assert_eq!(config.option("wall_loops").unwrap().get_int().unwrap(), 1);
    assert_eq!(config.option("top_shell_layers").unwrap().get_int().unwrap(), 0);
    assert_eq!(
        config
            .option("sparse_infill_density")
            .unwrap()
            .get_float()
            .unwrap(),
        0.
    );
    assert!(!config.option("alternate_extra_wall").unwrap().get_bool().unwrap());
}

#[test]
fn normalize_fdm_propagates_the_extruder_to_the_filament_options() {
    let mut config = DynamicPrintConfig::new();
    config.set_key_value("extruder", ConfigOption::Int(2));
    config.normalize_fdm(0);
    assert!(!config.has("extruder"));
    assert_eq!(
        config
            .option("sparse_infill_filament")
            .unwrap()
            .get_int()
            .unwrap(),
        2
    );
    assert_eq!(config.option("wall_filament").unwrap().get_int().unwrap(), 2);
    // solid_infill_filament follows sparse_infill_filament.
    assert_eq!(
        config.option("solid_infill_filament").unwrap().get_int().unwrap(),
        2
    );
    // Support filaments are deliberately not propagated.
    assert!(!config.has("support_filament"));
}

#[test]
fn normalize_fdm_2_reports_the_keys_it_changed() {
    let mut config = DynamicPrintConfig::full_print_config();
    config.set_key_value("enable_prime_tower", ConfigOption::Bool(true));
    // A single filament disables the prime tower.
    let changed = config.normalize_fdm_2(1, 1);
    assert_eq!(changed, vec!["enable_prime_tower".to_string()]);
    assert!(!config.option("enable_prime_tower").unwrap().get_bool().unwrap());
}

// ---------------------------------------------------------------------------
// handle_legacy
// ---------------------------------------------------------------------------

fn legacy(key: &str, value: &str) -> (String, String) {
    let mut k = key.to_string();
    let mut v = value.to_string();
    handle_legacy(&mut k, &mut v);
    (k, v)
}

#[test]
fn handle_legacy_renames_keys() {
    assert_eq!(legacy("enable_wipe_tower", "1").0, "enable_prime_tower");
    assert_eq!(legacy("wipe_tower_width", "60").0, "prime_tower_width");
    assert_eq!(legacy("tool_change_gcode", "").0, "change_filament_gcode");
    assert_eq!(legacy("infill_extruder", "1").0, "sparse_infill_filament");
    assert_eq!(legacy("perimeter_extruder", "1").0, "wall_filament");
    assert_eq!(legacy("support_material_angle", "0").0, "support_angle");
    assert_eq!(legacy("cooling", "1").0, "slow_down_for_layer_cooling");
    assert_eq!(legacy("sparse_infill_anchor", "2").0, "infill_anchor");
    assert_eq!(legacy("chamber_temperatures", "0").0, "chamber_temperature");
    assert_eq!(
        legacy("counterbole_hole_bridging", "none").0,
        "counterbore_hole_bridging"
    );
    assert_eq!(
        legacy("extruder_clearance_max_radius", "45").0,
        "extruder_clearance_radius"
    );
    assert_eq!(
        legacy("initial_layer_flow_ratio", "1").0,
        "bottom_solid_infill_flow_ratio"
    );
}

#[test]
fn handle_legacy_migrates_values() {
    // "0" used to be None and "2" Traditional; now "0" is Traditional.
    assert_eq!(
        legacy("timelapse_type", "2"),
        ("timelapse_type".into(), "0".into())
    );
    assert_eq!(
        legacy("support_type", "normal"),
        ("support_type".into(), "normal(manual)".into())
    );
    assert_eq!(
        legacy("support_type", "hybrid(auto)"),
        ("support_type".into(), "tree(auto)".into())
    );
    assert_eq!(
        legacy("support_base_pattern", "none"),
        ("support_base_pattern".into(), "hollow".into())
    );
    assert_eq!(
        legacy("overhang_fan_threshold", "5%"),
        ("overhang_fan_threshold".into(), "10%".into())
    );
    assert_eq!(
        legacy("draft_shield", "limited"),
        ("draft_shield".into(), "disabled".into())
    );
    assert_eq!(
        legacy("ensure_vertical_shell_thickness", "1"),
        ("ensure_vertical_shell_thickness".into(), "ensure_all".into())
    );
    assert_eq!(
        legacy("ensure_vertical_shell_thickness", "0"),
        ("ensure_vertical_shell_thickness".into(), "ensure_moderate".into())
    );
    assert_eq!(
        legacy("sparse_infill_pattern", "zig-zag"),
        ("sparse_infill_pattern".into(), "rectilinear".into())
    );
    assert_eq!(
        legacy("extruder_type", "DirectDrive"),
        ("extruder_type".into(), "Direct Drive".into())
    );
    assert_eq!(
        legacy("nozzle_volume_type", "Normal"),
        ("nozzle_volume_type".into(), "Standard".into())
    );
    // A renamed key with a value migration.
    assert_eq!(
        legacy("rotate_solid_infill_direction", "1"),
        ("solid_infill_rotate_template".into(), "0,90".into())
    );
    assert_eq!(
        legacy("prime_tower_rib_wall", "1"),
        ("wipe_tower_wall_type".into(), "rib".into())
    );
    // `wall_infill_order` maps onto `wall_sequence`.
    assert_eq!(
        legacy("wall_infill_order", "infill/outer wall/inner wall"),
        ("wall_sequence".into(), "outer wall/inner wall".into())
    );
}

#[test]
fn handle_legacy_drops_obsolete_and_unknown_keys() {
    // Obsolete keys are cleared.
    assert_eq!(legacy("max_print_speed", "200").0, "");
    assert_eq!(legacy("silent_mode", "1").0, "");
    assert_eq!(legacy("bed_temperature", "60").0, "");
    // So are keys that have no definition.
    assert_eq!(legacy("deadbeef_invalid_option", "1").0, "");
    // A first-layer percentage that must now be absolute is dropped.
    assert_eq!(legacy("initial_layer_speed", "50%").0, "");
    // The same key with an absolute value survives.
    assert_eq!(legacy("initial_layer_speed", "50").0, "initial_layer_speed");
    // A defined key is left alone.
    assert_eq!(
        legacy("layer_height", "0.2"),
        ("layer_height".into(), "0.2".into())
    );
}

#[test]
fn handle_legacy_composite_derives_the_wiping_matrix_flag() {
    use super::legacy::handle_legacy_composite;
    // A 2x2 matrix with the pre-2.7.3 defaults: zeros on the diagonal, 140 elsewhere.
    let mut cfg = DynamicPrintConfig::new();
    cfg.set_key_value(
        "wiping_volumes_matrix",
        ConfigOption::floats(vec![0., 140., 140., 0.]),
    );
    handle_legacy_composite(&mut cfg);
    assert!(!cfg
        .option("wiping_volumes_use_custom_matrix")
        .unwrap()
        .get_bool()
        .unwrap());

    // A non-default off-diagonal value means the matrix was customized.
    let mut cfg = DynamicPrintConfig::new();
    cfg.set_key_value(
        "wiping_volumes_matrix",
        ConfigOption::floats(vec![0., 200., 140., 0.]),
    );
    handle_legacy_composite(&mut cfg);
    assert!(cfg
        .option("wiping_volumes_use_custom_matrix")
        .unwrap()
        .get_bool()
        .unwrap());
}

// ---------------------------------------------------------------------------
// The JSON profile loader against the accuracy-validation fixtures
// ---------------------------------------------------------------------------

#[test]
fn load_a_process_profile_fixture() {
    let path = fixture_dir().join("creality_process/0.20mm_Standard_Creality_Ender3S1.json");
    let mut cfg = DynamicPrintConfig::new();
    let res = cfg
        .load_from_json_file(&path, ForwardCompatibilitySubstitutionRule::Enable)
        .unwrap_or_else(|e| panic!("{}: {e}", path.display()));

    // The metadata keys are reported separately, not stored as options.
    assert_eq!(res.key_values.get("type").map(String::as_str), Some("process"));
    assert!(res.key_values.contains_key("name"));
    assert!(!cfg.has("name"));

    // Real values from the file.
    assert_eq!(cfg.option("layer_height").unwrap().get_float().unwrap(), 0.2);
    assert_eq!(cfg.option("wall_loops").unwrap().get_int().unwrap(), 2);
    assert_eq!(
        cfg.option("sparse_infill_density").unwrap().get_float().unwrap(),
        15.0
    );
    assert_eq!(
        cfg.option("sparse_infill_pattern").unwrap().get_int().unwrap(),
        InfillPattern::CrossHatch as i32
    );
    assert_eq!(
        cfg.option("initial_layer_print_height")
            .unwrap()
            .get_float()
            .unwrap(),
        0.2
    );
}

#[test]
fn load_a_machine_profile_fixture_with_array_values() {
    let path = fixture_dir().join("creality_machine/Creality_Ender3_S1_0.4_nozzle.json");
    let mut cfg = DynamicPrintConfig::new();
    cfg.load_from_json_file(&path, ForwardCompatibilitySubstitutionRule::Enable)
        .unwrap_or_else(|e| panic!("{}: {e}", path.display()));

    // A `coPoints` option arrives as a JSON array of "XxY" strings.
    let printable_area = cfg.option("printable_area").unwrap();
    assert_eq!(printable_area.size(), 4);
    assert_eq!(printable_area.serialize().unwrap(), "0x0,220x0,220x220,0x220");
}

#[test]
fn load_a_filament_profile_fixture() {
    let path = fixture_dir().join("filament/F2_diameter_2.85.json");
    let mut cfg = DynamicPrintConfig::new();
    cfg.load_from_json_file(&path, ForwardCompatibilitySubstitutionRule::Enable)
        .unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    assert_eq!(
        cfg.option("filament_diameter").unwrap().get_float_at(0).unwrap(),
        2.85
    );
}

#[test]
fn every_fixture_profile_loads() {
    let root = fixture_dir();
    let mut count = 0;
    let mut stack = vec![root];
    while let Some(dir) = stack.pop() {
        for entry in std::fs::read_dir(&dir).unwrap() {
            let path = entry.unwrap().path();
            if path.is_dir() {
                stack.push(path);
            } else if path.extension().is_some_and(|e| e == "json") {
                let mut cfg = DynamicPrintConfig::new();
                cfg.load_from_json_file(&path, ForwardCompatibilitySubstitutionRule::Enable)
                    .unwrap_or_else(|e| panic!("{}: {e}", path.display()));
                count += 1;
            }
        }
    }
    assert!(count >= 20, "only {count} fixture profiles were found");
}

#[test]
fn a_layered_process_profile_reaches_a_valid_config() {
    // fdm_process_common -> fdm_process_creality_common -> the concrete profile,
    // applied in inheritance order, is what a preset bundle would do.
    let root = fixture_dir().join("creality_process");
    let mut cfg = DynamicPrintConfig::full_print_config();
    for name in [
        "fdm_process_common.json",
        "fdm_process_creality_common.json",
        "0.20mm_Standard_Creality_Ender3S1.json",
    ] {
        cfg.load_from_json_file(root.join(name), ForwardCompatibilitySubstitutionRule::Enable)
            .unwrap_or_else(|e| panic!("{name}: {e}"));
    }
    assert_eq!(cfg.option("layer_height").unwrap().get_float().unwrap(), 0.2);
    assert_eq!(cfg.option("wall_loops").unwrap().get_int().unwrap(), 2);
}

// ---------------------------------------------------------------------------
// full_fff_config(): the preset layer's contribution to the key set
// ---------------------------------------------------------------------------

/// `PresetBundle::full_fff_config()` carries every key of
/// `Preset::{print,filament,printer}_options()` and `s_project_options`, because
/// each preset config is `apply_only(FullPrintConfig::defaults(), <its list>)`
/// and `apply_only` creates a listed key from the def whether or not the source
/// has it. `full_print_config()` is only the `FullPrintConfig::defaults()` part,
/// so these keys are exactly what the two differ by -- and they are the keys the
/// G-code footer was missing.
#[test]
fn full_fff_config_adds_the_preset_only_keys() {
    use crate::print_config::preset_options as po;

    let plain = DynamicPrintConfig::full_print_config();
    let full = DynamicPrintConfig::full_fff_config();

    // A key from each of the four lists that `FullPrintConfig` does not declare.
    for (key, list) in [
        ("printer_agent", "printer"),
        ("host_type", "printer"),
        ("thumbnails_format", "printer"),
        ("pellet_flow_coefficient", "filament"),
        ("filament_colour_type", "project"),
        ("filament_multi_colour", "project"),
    ] {
        assert!(
            !plain.has(key),
            "{key} ({list}) must be absent from full_print_config"
        );
        assert!(full.has(key), "{key} ({list}) must be present in full_fff_config");
    }

    // And every name in every list is present, which is the actual contract.
    let mut lists: Vec<String> = Vec::new();
    for l in [
        po::PRESET_PRINT_OPTIONS,
        po::PRESET_FILAMENT_OPTIONS,
        po::PROJECT_OPTIONS,
    ] {
        lists.extend(l.iter().map(|s| s.to_string()));
    }
    lists.extend(po::preset_printer_options());
    for key in &lists {
        assert!(
            full.has(key),
            "{key} is in a preset option list but not in the config"
        );
    }

    // Nothing was *lost*: every `full_print_config` key is still there.
    for key in plain.keys() {
        assert!(full.has(&key), "{key} went missing");
    }
}

/// "Set all the nullable values to nils" (PresetBundle.cpp:262-272).
///
/// `init_fff_params`' trailing loop gives each `filament_*` extruder override
/// the *extruder* option's values as its definition default, not a nil
/// (PrintConfig.cpp:6770-6775), so seeding `Preset::filament_options()` without
/// this step leaves them holding real numbers. `append_full_config` only skips
/// an option that `is_nil()`, so those would be printed into the footer where
/// the oracle prints nothing -- five of them were, before this was ported.
#[test]
fn full_fff_config_nils_the_filament_extruder_overrides() {
    let full = DynamicPrintConfig::full_fff_config();
    for key in super::defs::FILAMENT_EXTRUDER_OVERRIDE_KEYS {
        let opt = full
            .option(key)
            .unwrap_or_else(|| panic!("{key} must be present"));
        assert!(opt.nullable(), "{key} must be nullable");
        assert!(opt.is_nil(), "{key} must be nil, is {:?}", opt.serialize());
    }
    // The extruder options they override keep their real values: nilling the
    // filament side must not reach through to the printer side.
    assert!(!full.option("retract_lift_above").unwrap().is_nil());
    assert!(!full.option("retraction_length").unwrap().is_nil());
}

/// `ConfigBase::apply_only` creates each listed key from this config's own
/// definition *before* looking for it in the source (Config.cpp:461-499), so a
/// key the source does not have still ends up present at its def default. The
/// port had the two steps inverted, which is what made the preset lists
/// unusable as a seed.
#[test]
fn apply_only_creates_a_key_the_source_does_not_have() {
    let defaults = super::statics::FullPrintConfig::defaults();
    assert!(
        !defaults.has("printer_agent"),
        "the premise: FullPrintConfig declares no such member"
    );
    assert!(
        print_config_def().has("printer_agent"),
        "the premise: PrintConfigDef does define it"
    );

    let mut cfg = DynamicPrintConfig::new();
    cfg.apply_only(&defaults, &["printer_agent".to_string()], true)
        .expect("apply_only");
    assert_eq!(
        cfg.option("printer_agent").map(|o| o.serialize().unwrap()),
        Some(String::new()),
        "created from PrintConfigDef's default, not skipped"
    );

    // A key neither side defines is still skipped under ignore_nonexistent,
    // and is an error without it.
    let mut cfg = DynamicPrintConfig::new();
    cfg.apply_only(&defaults, &["no_such_option".to_string()], true)
        .expect("ignored");
    assert!(!cfg.has("no_such_option"));
    assert!(cfg
        .apply_only(&defaults, &["no_such_option".to_string()], false)
        .is_err());

    // And a key the source *does* have is copied, not left at the default.
    let mut cfg = DynamicPrintConfig::new();
    cfg.apply_only(&defaults, &["layer_height".to_string()], true)
        .expect("apply_only");
    assert_eq!(cfg.option("layer_height").unwrap().get_float().unwrap(), 0.2);
}
