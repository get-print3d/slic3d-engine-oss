//! The `PrintConfigDef` option table of libslic3r/PrintConfig.cpp
//! (OrcaSlicer v2.3.2): `init_common_params()` and `init_fff_params()`.
//!
//! Every `this->add(key, type)` of the upstream constructor is reproduced here in
//! upstream order, with its exact key, option type, default value, `min`/`max`
//! (which are `int` upstream, so a float literal such as `def->min = 0.01`
//! truncates to `0`), `max_literal`, `ratio_over`, `mode`, `nullable` flag and
//! `enum_values` list. GUI-only members (label, tooltip, sidetext, gui_type,
//! enum_labels, full_width, height, readonly, ...) are not ported - AGENTS.md
//! rule 5. `init_sla_params()` is not ported either (SLA is out of scope).

use crate::config::{
    ConfigDef, ConfigEnum, ConfigOption, ConfigOptionMode, ConfigOptionType as T, FloatOrPercent,
    PrinterTechnology, NOCLI,
};
use crate::point::Vec2d;

use super::enums::*;

pub fn init_common_params(def: &mut ConfigDef) {
    def.add("printer_technology", T::Enum)
        .set_enum_keys_map(*PrinterTechnology::enum_map())
        .set_enum_values(&["FFF", "SLA"])
        .set_default_value(ConfigOption::enum_value(PrinterTechnology::Fff));

    def.add("printable_area", T::Points)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::points(vec![
            Vec2d::new(0.0, 0.0),
            Vec2d::new(200.0, 0.0),
            Vec2d::new(200.0, 200.0),
            Vec2d::new(0.0, 200.0),
        ]));

    def.add("extruder_printable_area", T::PointsGroups)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::PointsGroups(vec![]));

    def.add("bed_exclude_area", T::Points)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::points(vec![Vec2d::new(0.0, 0.0)]));

    def.add("bed_custom_texture", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::string(""));

    def.add("bed_custom_model", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::string(""));

    def.add("elefant_foot_compensation", T::Float)
        .set_category("Quality")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("elefant_foot_compensation_layers", T::Int)
        .set_category("Quality")
        .set_min(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Int(1));

    def.add("layer_height", T::Float)
        .set_category("Quality")
        .set_min(0)
        .set_default_value(ConfigOption::Float(0.2));

    def.add("printable_height", T::Float)
        .set_min(0)
        .set_max(214700)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::Float(100.0));

    def.add("extruder_printable_height", T::Floats)
        .set_min(0)
        .set_max(1000)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats_nullable(vec![0.0]));

    def.add("preferred_orientation", T::Float)
        .set_min(-360)
        .set_max(360)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("preset_names", T::Strings)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::Strings(Vec::new()));

    def.add("bbl_use_printhost", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::Bool(false));

    // Orca: the agent string the printer host is told about; GUI/network only,
    // `nocli`, and read by no slicing code.
    def.add("printer_agent", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::string(""));

    def.add("print_host", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::string(""));

    def.add("print_host_webui", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::string(""));

    def.add("printhost_apikey", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::string(""));

    def.add("printhost_port", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::string(""));

    def.add("printhost_cafile", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::string(""));

    def.add("printhost_user", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::string(""));

    def.add("printhost_password", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::string(""));

    def.add("printhost_ssl_ignore_revoke", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::Bool(false));

    def.add("preset_names", T::Strings)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Strings(Vec::new()));

    def.add("printhost_authorization_type", T::Enum)
        .set_enum_keys_map(*AuthorizationType::enum_map())
        .set_enum_values(&["key", "user"])
        .set_mode(ConfigOptionMode::Advanced)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::enum_value(AuthorizationType::KeyPassword));

    def.add("preset_name", T::String)
        .set_default_value(ConfigOption::string(""));
}

pub fn init_fff_params(def: &mut ConfigDef) {
    def.add("reduce_crossing_wall", T::Bool)
        .set_category("Quality")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("max_travel_detour_distance", T::FloatOrPercent)
        .set_category("Quality")
        .set_min(0)
        .set_max_literal(1000.0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(0.0, false)));

    def.add("supertack_plate_temp", T::Ints)
        .set_min(0)
        .set_max(120)
        .set_default_value(ConfigOption::ints(vec![35]));

    def.add("cool_plate_temp", T::Ints)
        .set_min(0)
        .set_max(300)
        .set_default_value(ConfigOption::ints(vec![35]));

    def.add("textured_cool_plate_temp", T::Ints)
        .set_min(0)
        .set_max(300)
        .set_default_value(ConfigOption::ints(vec![40]));

    def.add("eng_plate_temp", T::Ints)
        .set_min(0)
        .set_max(300)
        .set_default_value(ConfigOption::ints(vec![45]));

    def.add("hot_plate_temp", T::Ints)
        .set_min(0)
        .set_max(300)
        .set_default_value(ConfigOption::ints(vec![45]));

    def.add("textured_plate_temp", T::Ints)
        .set_min(0)
        .set_max(300)
        .set_default_value(ConfigOption::ints(vec![45]));

    def.add("supertack_plate_temp_initial_layer", T::Ints)
        .set_min(0)
        .set_max(120)
        .set_default_value(ConfigOption::ints(vec![35]));

    def.add("cool_plate_temp_initial_layer", T::Ints)
        .set_min(0)
        .set_max(120)
        .set_default_value(ConfigOption::ints(vec![35]));

    def.add("textured_cool_plate_temp_initial_layer", T::Ints)
        .set_min(0)
        .set_max(120)
        .set_default_value(ConfigOption::ints(vec![40]));

    def.add("eng_plate_temp_initial_layer", T::Ints)
        .set_min(0)
        .set_max(300)
        .set_default_value(ConfigOption::ints(vec![45]));

    def.add("hot_plate_temp_initial_layer", T::Ints)
        .set_max(300)
        .set_default_value(ConfigOption::ints(vec![45]));

    def.add("textured_plate_temp_initial_layer", T::Ints)
        .set_min(0)
        .set_max(300)
        .set_default_value(ConfigOption::ints(vec![45]));

    def.add("curr_bed_type", T::Enum)
        .set_enum_keys_map(*BedType::enum_map())
        .set_enum_values(&[
            "Cool Plate",
            "Engineering Plate",
            "High Temp Plate",
            "Textured PEI Plate",
            "Textured Cool Plate",
            "SuperTack Plate",
        ])
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::enum_value(BedType::Pc));

    def.add("default_bed_type", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::string(""));

    def.add("first_layer_print_sequence", T::Ints)
        .set_min(0)
        .set_max(16)
        .set_default_value(ConfigOption::ints(vec![0]));

    def.add("other_layers_print_sequence", T::Ints)
        .set_min(0)
        .set_max(16)
        .set_default_value(ConfigOption::ints(vec![0]));

    def.add("other_layers_print_sequence_nums", T::Int)
        .set_default_value(ConfigOption::Int(0));

    def.add("first_layer_sequence_choice", T::Enum)
        .set_category("Quality")
        .set_enum_keys_map(*LayerSeq::enum_map())
        .set_enum_values(&["Auto", "Customize"])
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::enum_value(LayerSeq::Auto));

    def.add("other_layers_sequence_choice", T::Enum)
        .set_category("Quality")
        .set_enum_keys_map(*LayerSeq::enum_map())
        .set_enum_values(&["Auto", "Customize"])
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::enum_value(LayerSeq::Auto));

    def.add("before_layer_change_gcode", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::string(""));

    def.add("bottom_shell_layers", T::Int)
        .set_category("Strength")
        .set_min(0)
        .set_default_value(ConfigOption::Int(3));

    def.add("bottom_shell_thickness", T::Float)
        .set_category("Strength")
        .set_min(0)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("gap_fill_target", T::Enum)
        .set_category("Strength")
        .set_enum_keys_map(*GapFillTarget::enum_map())
        .set_enum_values(&["everywhere", "topbottom", "nowhere"])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enum_value(GapFillTarget::Nowhere));

    def.add("enable_overhang_bridge_fan", T::Bools)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::bools(vec![1]));

    def.add("overhang_fan_speed", T::Ints)
        .set_min(0)
        .set_max(100)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::ints(vec![100]));

    def.add("overhang_fan_threshold", T::Enums)
        .set_enum_keys_map(*OverhangFanThreshold::enum_map())
        .set_enum_values(&["0%", "10%", "25%", "50%", "75%", "95%"])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enums([OverhangFanThreshold::Bridge]));

    def.add("bridge_angle", T::Float)
        .set_category("Strength")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("internal_bridge_angle", T::Float)
        .set_category("Strength")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("bridge_density", T::Percent)
        .set_category("Strength")
        .set_min(10)
        .set_max(120)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Percent(100.0));

    def.add("internal_bridge_density", T::Percent)
        .set_category("Strength")
        .set_min(10)
        .set_max(100)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Percent(100.0));

    def.add("bridge_flow", T::Float)
        .set_category("Quality")
        .set_min(0)
        .set_max(2)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(1.0));

    def.add("internal_bridge_flow", T::Float)
        .set_category("Quality")
        .set_min(0)
        .set_max(2)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(1.0));

    def.add("top_solid_infill_flow_ratio", T::Float)
        .set_category("Advanced")
        .set_min(0)
        .set_max(2)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(1.0));

    def.add("bottom_solid_infill_flow_ratio", T::Float)
        .set_category("Advanced")
        .set_min(0)
        .set_max(2)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(1.0));

    def.add("set_other_flow_ratios", T::Bool)
        .set_category("Advanced")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("first_layer_flow_ratio", T::Float)
        .set_category("Advanced")
        .set_min(0)
        .set_max(2)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(1.0));

    def.add("outer_wall_flow_ratio", T::Float)
        .set_category("Advanced")
        .set_min(0)
        .set_max(2)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(1.0));

    def.add("inner_wall_flow_ratio", T::Float)
        .set_category("Advanced")
        .set_min(0)
        .set_max(2)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(1.0));

    def.add("overhang_flow_ratio", T::Float)
        .set_category("Advanced")
        .set_min(0)
        .set_max(2)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(1.0));

    def.add("sparse_infill_flow_ratio", T::Float)
        .set_category("Advanced")
        .set_min(0)
        .set_max(2)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(1.0));

    def.add("internal_solid_infill_flow_ratio", T::Float)
        .set_category("Advanced")
        .set_min(0)
        .set_max(2)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(1.0));

    def.add("gap_fill_flow_ratio", T::Float)
        .set_category("Advanced")
        .set_min(0)
        .set_max(2)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(1.0));

    def.add("support_flow_ratio", T::Float)
        .set_category("Advanced")
        .set_min(0)
        .set_max(2)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(1.0));

    def.add("support_interface_flow_ratio", T::Float)
        .set_category("Advanced")
        .set_min(0)
        .set_max(2)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(1.0));

    def.add("precise_outer_wall", T::Bool)
        .set_category("Quality")
        .set_default_value(ConfigOption::Bool(true));

    def.add("only_one_wall_top", T::Bool)
        .set_category("Quality")
        .set_default_value(ConfigOption::Bool(false));

    def.add("min_width_top_surface", T::FloatOrPercent)
        .set_category("Quality")
        .set_ratio_over("inner_wall_line_width")
        .set_min(0)
        .set_max_literal(15.0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(300.0, true)));

    def.add("only_one_wall_first_layer", T::Bool)
        .set_category("Quality")
        .set_default_value(ConfigOption::Bool(false));

    def.add("extra_perimeters_on_overhangs", T::Bool)
        .set_category("Quality")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("overhang_reverse", T::Bool)
        .set_category("Quality")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("overhang_reverse_internal_only", T::Bool)
        .set_category("Quality")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("counterbore_hole_bridging", T::Enum)
        .set_category("Quality")
        .set_enum_keys_map(*CounterboreHoleBridgingOption::enum_map())
        .set_enum_values(&["none", "partiallybridge", "sacrificiallayer"])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enum_value(CounterboreHoleBridgingOption::None));

    def.add("overhang_reverse_threshold", T::FloatOrPercent)
        .set_category("Quality")
        .set_ratio_over("line_width")
        .set_min(0)
        .set_max_literal(20.0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(50.0, true)));

    def.add("enable_overhang_speed", T::Bool)
        .set_category("Speed")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(true));

    def.add("slowdown_for_curled_perimeters", T::Bool)
        .set_category("Speed")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(true));

    def.add("overhang_1_4_speed", T::FloatOrPercent)
        .set_category("Speed")
        .set_ratio_over("outer_wall_speed")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(0.0, false)));

    def.add("overhang_2_4_speed", T::FloatOrPercent)
        .set_category("Speed")
        .set_ratio_over("outer_wall_speed")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(0.0, false)));

    def.add("overhang_3_4_speed", T::FloatOrPercent)
        .set_category("Speed")
        .set_ratio_over("outer_wall_speed")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(0.0, false)));

    def.add("overhang_4_4_speed", T::FloatOrPercent)
        .set_category("Speed")
        .set_ratio_over("outer_wall_speed")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(0.0, false)));

    def.add("bridge_speed", T::Float)
        .set_category("Speed")
        .set_min(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(25.0));

    def.add("internal_bridge_speed", T::FloatOrPercent)
        .set_category("Speed")
        .set_ratio_over("bridge_speed")
        .set_min(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(150.0, true)));

    def.add("brim_width", T::Float)
        .set_category("Support")
        .set_min(0)
        .set_max(100)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("brim_type", T::Enum)
        .set_category("Support")
        .set_enum_keys_map(*BrimType::enum_map())
        .set_enum_values(&[
            "auto_brim",
            "brim_ears",
            "painted",
            "outer_only",
            "inner_only",
            "outer_and_inner",
            "no_brim",
        ])
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::enum_value(BrimType::AutoBrim));

    def.add("brim_object_gap", T::Float)
        .set_category("Support")
        .set_min(0)
        .set_max(2)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    // Orca `3dc80593b`: take the brim outline from the elephant-foot-compensated
    // first layer instead of the raw slice. `brim.rs` has no such path yet; see
    // `docs/PIN_V232_DELTA.md` item 4.
    def.add("brim_use_efc_outline", T::Bool)
        .set_category("Support")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("brim_ears", T::Bool)
        .set_category("Support")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("brim_ears_max_angle", T::Float)
        .set_category("Support")
        .set_min(0)
        .set_max(180)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(125.0));

    def.add("brim_ears_detection_length", T::Float)
        .set_category("Support")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(1.0));

    def.add("compatible_printers", T::Strings)
        .set_mode(ConfigOptionMode::Advanced)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::Strings(Vec::new()));

    def.add("upward_compatible_machine", T::Strings)
        .set_mode(ConfigOptionMode::Advanced)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::Strings(Vec::new()));

    def.add("compatible_printers_condition", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::string(""));

    def.add("compatible_prints", T::Strings)
        .set_mode(ConfigOptionMode::Advanced)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::Strings(Vec::new()));

    def.add("compatible_prints_condition", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::string(""));

    def.add("compatible_machine_expression_group", T::Strings)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::Strings(Vec::new()));

    def.add("compatible_process_expression_group", T::Strings)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::Strings(Vec::new()));

    def.add("different_settings_to_system", T::Strings)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::Strings(Vec::new()));

    def.add("print_compatible_printers", T::Strings)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::Strings(Vec::new()));

    def.add("print_sequence", T::Enum)
        .set_enum_keys_map(*PrintSequence::enum_map())
        .set_enum_values(&["by layer", "by object"])
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::enum_value(PrintSequence::ByLayer));

    def.add("print_order", T::Enum)
        .set_enum_keys_map(*PrintOrder::enum_map())
        .set_enum_values(&["default", "as_obj_list"])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enum_value(PrintOrder::Default));

    def.add("slow_down_for_layer_cooling", T::Bools)
        .set_default_value(ConfigOption::bools(vec![1]));

    def.add("default_acceleration", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(500.0));

    def.add("default_filament_profile", T::Strings)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::Strings(Vec::new()));

    def.add("default_print_profile", T::String)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::string(""));

    def.add("activate_air_filtration", T::Bools)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::bools(vec![0]));

    def.add("during_print_exhaust_fan_speed", T::Ints)
        .set_min(0)
        .set_max(100)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::ints(vec![60]));

    def.add("complete_print_exhaust_fan_speed", T::Ints)
        .set_min(0)
        .set_max(100)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::ints(vec![80]));

    def.add("close_fan_the_first_x_layers", T::Ints)
        .set_min(0)
        .set_max(1000)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::ints(vec![1]));

    def.add("bridge_no_support", T::Bool)
        .set_category("Support")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("thick_bridges", T::Bool)
        .set_category("Quality")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("thick_internal_bridges", T::Bool)
        .set_category("Quality")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(true));

    def.add("enable_extra_bridge_layer", T::Enum)
        .set_category("Quality")
        .set_enum_keys_map(*EnableExtraBridgeLayer::enum_map())
        .set_enum_values(&[
            "disabled",
            "external_bridge_only",
            "internal_bridge_only",
            "apply_to_all",
        ])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enum_value(EnableExtraBridgeLayer::Disabled));

    def.add("dont_filter_internal_bridges", T::Enum)
        .set_category("Quality")
        .set_enum_keys_map(*InternalBridgeFilter::enum_map())
        .set_enum_values(&["disabled", "limited", "nofilter"])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enum_value(InternalBridgeFilter::Disabled));

    def.add("max_bridge_length", T::Float)
        .set_category("Support")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(10.0));

    def.add("machine_end_gcode", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::string(
            "M104 S0 ; turn off temperature\nG28 X0 ; home X axis\nM84 ; disable motors\n",
        ));

    def.add("printing_by_object_gcode", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::string(""));

    def.add("filament_end_gcode", T::Strings)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::strings([" "]));

    def.add("ensure_vertical_shell_thickness", T::Enum)
        .set_category("Strength")
        .set_enum_keys_map(*EnsureVerticalShellThickness::enum_map())
        .set_enum_values(&["none", "ensure_critical_only", "ensure_moderate", "ensure_all"])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enum_value(EnsureVerticalShellThickness::All));

    def.add("top_surface_pattern", T::Enum)
        .set_category("Strength")
        .set_enum_keys_map(*InfillPattern::enum_map())
        .set_enum_values(&[
            "monotonic",
            "monotonicline",
            "rectilinear",
            "alignedrectilinear",
            "concentric",
            "hilbertcurve",
            "archimedeanchords",
            "octagramspiral",
        ])
        .set_default_value(ConfigOption::enum_value(InfillPattern::MonotonicLine));

    def.add("bottom_surface_pattern", T::Enum)
        .set_category("Strength")
        .set_enum_keys_map(*InfillPattern::enum_map())
        .set_enum_values(&[
            "monotonic",
            "monotonicline",
            "rectilinear",
            "alignedrectilinear",
            "concentric",
            "hilbertcurve",
            "archimedeanchords",
            "octagramspiral",
        ])
        .set_default_value(ConfigOption::enum_value(InfillPattern::Monotonic));

    def.add("internal_solid_infill_pattern", T::Enum)
        .set_category("Strength")
        .set_enum_keys_map(*InfillPattern::enum_map())
        .set_enum_values(&[
            "monotonic",
            "monotonicline",
            "rectilinear",
            "alignedrectilinear",
            "concentric",
            "hilbertcurve",
            "archimedeanchords",
            "octagramspiral",
        ])
        .set_default_value(ConfigOption::enum_value(InfillPattern::Monotonic));

    def.add("outer_wall_line_width", T::FloatOrPercent)
        .set_category("Quality")
        .set_ratio_over("nozzle_diameter")
        .set_min(0)
        .set_max(1000)
        .set_max_literal(10.0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(0.0, false)));

    def.add("outer_wall_speed", T::Float)
        .set_category("Speed")
        .set_min(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(60.0));

    def.add("small_perimeter_speed", T::FloatOrPercent)
        .set_category("Speed")
        .set_ratio_over("outer_wall_speed")
        .set_min(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(50.0, true)));

    def.add("small_perimeter_threshold", T::Float)
        .set_category("Speed")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("wall_sequence", T::Enum)
        .set_category("Quality")
        .set_enum_keys_map(*WallSequence::enum_map())
        .set_enum_values(&[
            "inner wall/outer wall",
            "outer wall/inner wall",
            "inner-outer-inner wall",
        ])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enum_value(WallSequence::InnerOuter));

    def.add("is_infill_first", T::Bool)
        .set_category("Quality")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("wall_direction", T::Enum)
        .set_category("Quality")
        .set_enum_keys_map(*WallDirection::enum_map())
        .set_enum_values(&["auto", "ccw", "cw"])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enum_value(WallDirection::Auto));

    def.add("extruder", T::Int)
        .set_category("Extruders")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced);

    def.add("extruder_clearance_height_to_rod", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(40.0));

    def.add("extruder_clearance_height_to_lid", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(120.0));

    def.add("extruder_clearance_radius", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(40.0));

    def.add("nozzle_height", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::Float(2.5));

    def.add("bed_mesh_min", T::Point)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Point(Vec2d::new(-99999.0, -99999.0)));

    def.add("bed_mesh_max", T::Point)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Point(Vec2d::new(99999.0, 99999.0)));

    def.add("bed_mesh_probe_distance", T::Point)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Point(Vec2d::new(50.0, 50.0)));

    def.add("adaptive_bed_mesh_margin", T::Float)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("grab_length", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::floats(vec![0.0]));

    def.add("extruder_colour", T::Strings)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::strings([""]));

    def.add("extruder_offset", T::Points)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::points(vec![Vec2d::new(0.0, 0.0)]));

    def.add_nullable("filament_flow_ratio", T::Floats)
        .set_max(2)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats_nullable(vec![1.0]));

    def.add("print_flow_ratio", T::Float)
        .set_min(0.01f32)
        .set_max(2)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(1.0));

    def.add("enable_pressure_advance", T::Bools)
        .set_default_value(ConfigOption::bools(vec![0]));

    def.add("pressure_advance", T::Floats)
        .set_max(2)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![0.02]));

    def.add("adaptive_pressure_advance", T::Bools)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::bools(vec![0]));

    def.add("adaptive_pressure_advance_model", T::Strings)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::strings(["0,0,0\n0,0,0"]));

    def.add("adaptive_pressure_advance_overhangs", T::Bools)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::bools(vec![0]));

    def.add("adaptive_pressure_advance_bridges", T::Floats)
        .set_max(2)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![0.0]));

    def.add("line_width", T::FloatOrPercent)
        .set_category("Quality")
        .set_ratio_over("nozzle_diameter")
        .set_min(0)
        .set_max(1000)
        .set_max_literal(10.0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(0.0, false)));

    def.add("reduce_fan_stop_start_freq", T::Bools)
        .set_default_value(ConfigOption::bools(vec![0]));

    def.add("dont_slow_down_outer_wall", T::Bools)
        .set_default_value(ConfigOption::bools(vec![0]));

    def.add("fan_cooling_layer_time", T::Floats)
        .set_min(0)
        .set_max(1000)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::floats(vec![60.0]));

    def.add("default_filament_colour", T::Strings)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::strings([""]));

    def.add("filament_colour", T::Strings)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::strings(["#F2754E"]));

    def.add("filament_notes", T::Strings)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::strings([""]));

    def.add("filament_multi_colour", T::Strings)
        .set_default_value(ConfigOption::strings([""]));

    def.add("filament_colour_type", T::Strings)
        .set_default_value(ConfigOption::strings(["1"]));

    def.add("required_nozzle_HRC", T::Ints)
        .set_min(0)
        .set_max(500)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::ints(vec![0]));

    def.add("filament_map", T::Ints)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::ints(vec![1]));

    def.add("physical_extruder_map", T::Ints)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::ints(vec![0]));

    def.add("filament_map_mode", T::Enum)
        .set_enum_keys_map(*FilamentMapMode::enum_map())
        .set_enum_values(&["Auto For Flush", "Auto For Match", "Manual", "Default"])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enum_value(FilamentMapMode::AutoForFlush));

    def.add_nullable("filament_flush_temp", T::Ints)
        .set_min(0)
        .set_max(1500)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::ints_nullable(vec![0]));

    def.add_nullable("filament_flush_volumetric_speed", T::Floats)
        .set_min(0)
        .set_max(200)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats_nullable(vec![0.0]));

    def.add("filament_max_volumetric_speed", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![2.0]));

    def.add("machine_load_filament_time", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("machine_unload_filament_time", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("machine_tool_change_time", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    // BBS `ca34800ca`: a skipped object also skips the filament-change flush it
    // would have caused.
    def.add("support_object_skip_flush", T::Bool)
        .set_default_value(ConfigOption::Bool(false));

    // `479fbc85c` changed the default from `by_first_filament` to
    // `by_highest_temp` and promoted the option out of developer mode. This
    // decides which filament's bed temperature reaches `M140`/`M190`, so it
    // changes emitted G-code on any print whose filaments disagree; a
    // single-filament print cannot see it.
    def.add("bed_temperature_formula", T::Enum)
        .set_enum_keys_map(*BedTempFormula::enum_map())
        .set_enum_values(&["by_first_filament", "by_highest_temp"])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enum_value(BedTempFormula::HighestTemp));

    def.add_nullable("nozzle_flush_dataset", T::Ints)
        .set_default_value(ConfigOption::ints_nullable(vec![0]));

    def.add("filament_diameter", T::Floats)
        .set_min(0)
        .set_default_value(ConfigOption::floats(vec![1.75]));

    def.add("pellet_flow_coefficient", T::Floats)
        .set_min(0)
        .set_default_value(ConfigOption::floats(vec![0.4157]));

    // `48b85b37d` moved adaptive flow rate to developer mode.
    def.add_nullable("filament_adaptive_volumetric_speed", T::Bools)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::bools_nullable(vec![0]));

    def.add("volumetric_speed_coefficients", T::Strings)
        .set_default_value(ConfigOption::strings([""]));

    def.add("filament_shrink", T::Percents)
        .set_ratio_over("")
        .set_min(50)
        .set_max(150)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::percents(vec![100.0]));

    def.add("filament_shrinkage_compensation_z", T::Percents)
        .set_ratio_over("")
        .set_min(50)
        .set_max(150)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::percents(vec![100.0]));

    def.add("filament_adhesiveness_category", T::Ints)
        .set_min(0)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::ints(vec![0]));

    def.add("filament_loading_speed", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![28.0]));

    def.add("filament_loading_speed_start", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![3.0]));

    def.add("filament_unloading_speed", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![90.0]));

    def.add("filament_unloading_speed_start", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![100.0]));

    def.add("filament_toolchange_delay", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![0.0]));

    def.add("filament_cooling_moves", T::Ints)
        .set_max(20)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::ints(vec![4]));

    def.add("filament_stamping_loading_speed", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![0.0]));

    def.add("filament_stamping_distance", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![0.0]));

    def.add("filament_cooling_initial_speed", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![2.2]));

    def.add("filament_minimal_purge_on_wipe_tower", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![15.0]));

    // Orca `769fc137c` / `cd5c8f2ad`: the wipe-tower interface features ported
    // from Bambu Studio. All five are per-filament vectors read by the tower
    // generators, which do not read them yet; see `docs/PIN_V232_DELTA.md`
    // item 3.
    def.add("filament_tower_interface_pre_extrusion_dist", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![10.]));

    def.add("filament_tower_interface_pre_extrusion_length", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![0.]));

    def.add("filament_tower_ironing_area", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![4.]));

    def.add("filament_tower_interface_purge_volume", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![20.]));

    def.add("filament_tower_interface_print_temp", T::Ints)
        .set_min(-1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::ints(vec![-1]));

    def.add("filament_cooling_final_speed", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![3.4]));

    def.add("filament_ramming_parameters", T::Strings)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::strings(["120 100 6.6 6.8 7.2 7.6 7.9 8.2 8.7 9.4 9.9 10.0| 0.05 6.6 0.45 6.8 0.95 7.8 1.45 8.3 1.95 9.7 2.45 10 2.95 7.6 3.45 7.6 3.95 7.6 4.45 7.6 4.95 7.6"]));

    def.add("filament_multitool_ramming", T::Bools)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::bools(vec![0]));

    def.add("filament_multitool_ramming_volume", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![10.0]));

    def.add("filament_multitool_ramming_flow", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![10.0]));

    def.add("filament_density", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![0.0]));

    def.add("filament_type", T::Strings)
        .set_enum_values(MATERIAL_TYPE_NAMES)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::strings(["PLA"]));

    def.add("filament_soluble", T::Bools)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::bools(vec![0]));

    def.add("filament_change_length", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![10.0]));

    def.add("filament_is_support", T::Bools)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::bools(vec![0]));

    def.add("filament_printable", T::Ints)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::ints(vec![3]));

    def.add("temperature_vitrification", T::Ints)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::ints(vec![100]));

    def.add("filament_cost", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![0.0]));

    def.add("filament_settings_id", T::Strings)
        .set_default_value(ConfigOption::strings([""]));

    def.add("filament_ids", T::Strings)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::Strings(Vec::new()));

    def.add("filament_vendor", T::Strings)
        .set_mode(ConfigOptionMode::Advanced)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::strings(["(Undefined)"]));

    def.add("infill_direction", T::Float)
        .set_category("Strength")
        .set_min(0)
        .set_max(360)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(45.0));

    def.add("solid_infill_direction", T::Float)
        .set_category("Strength")
        .set_min(0)
        .set_max(360)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(45.0));

    def.add("sparse_infill_density", T::Percent)
        .set_category("Strength")
        .set_min(0)
        .set_max(100)
        .set_default_value(ConfigOption::Percent(20.0));

    def.add("align_infill_direction_to_model", T::Bool)
        .set_category("Strength")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("extra_solid_infills", T::String)
        .set_category("Strength")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::string(""));

    def.add("fill_multiline", T::Int)
        .set_min(1)
        // Maximum number of lines for infill pattern.
        .set_max(10)
        .set_default_value(ConfigOption::Int(1));

    def.add("sparse_infill_pattern", T::Enum)
        .set_category("Strength")
        .set_enum_keys_map(*InfillPattern::enum_map())
        .set_enum_values(&[
            "rectilinear",
            "alignedrectilinear",
            "zigzag",
            "crosszag",
            "lockedzag",
            "line",
            "grid",
            "triangles",
            "tri-hexagon",
            "cubic",
            "adaptivecubic",
            "quartercubic",
            "supportcubic",
            "lightning",
            "honeycomb",
            "3dhoneycomb",
            "lateral-honeycomb",
            "lateral-lattice",
            "crosshatch",
            "tpmsd",
            "tpmsfk",
            "gyroid",
            "concentric",
            "hilbertcurve",
            "archimedeanchords",
            "octagramspiral",
        ])
        .set_default_value(ConfigOption::enum_value(InfillPattern::CrossHatch));

    def.add("lateral_lattice_angle_1", T::Float)
        .set_category("Strength")
        .set_min(-75)
        .set_max(75)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(-45.0));

    def.add("lateral_lattice_angle_2", T::Float)
        .set_category("Strength")
        .set_min(-75)
        .set_max(75)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(45.0));

    def.add("infill_overhang_angle", T::Float)
        .set_category("Strength")
        .set_min(15)
        .set_max(75)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(60.0));

    def.add("infill_anchor", T::FloatOrPercent)
        .set_category("Strength")
        .set_enum_values(&["0", "1", "2", "5", "10", "1000"])
        .set_ratio_over("sparse_infill_line_width")
        .set_max_literal(1000.0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(400.0, true)));

    def.add("infill_anchor_max", T::FloatOrPercent)
        .set_category("Strength")
        .set_enum_values(&["0", "1", "2", "5", "10", "1000"])
        .set_ratio_over("sparse_infill_line_width")
        .set_max_literal(1000.0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(20.0, false)));

    def.add("outer_wall_acceleration", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(10000.0));

    def.add("inner_wall_acceleration", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(10000.0));

    def.add("travel_acceleration", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(10000.0));

    def.add("top_surface_acceleration", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(500.0));

    def.add("outer_wall_acceleration", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(500.0));

    def.add("bridge_acceleration", T::FloatOrPercent)
        .set_ratio_over("outer_wall_acceleration")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(50.0, true)));

    def.add("sparse_infill_acceleration", T::FloatOrPercent)
        .set_ratio_over("default_acceleration")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(100.0, true)));

    def.add("internal_solid_infill_acceleration", T::FloatOrPercent)
        .set_ratio_over("default_acceleration")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(100.0, true)));

    def.add("initial_layer_acceleration", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(300.0));

    def.add("accel_to_decel_enable", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(true));

    def.add("accel_to_decel_factor", T::Percent)
        .set_min(1)
        .set_max(100)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Percent(50.0));

    def.add("default_jerk", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("default_junction_deviation", T::Float)
        .set_min(0.0f32)
        .set_max(0.5f32)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("outer_wall_jerk", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(9.0));

    def.add("inner_wall_jerk", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(9.0));

    def.add("top_surface_jerk", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(9.0));

    def.add("infill_jerk", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(9.0));

    def.add("initial_layer_jerk", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(9.0));

    def.add("travel_jerk", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(12.0));

    def.add("initial_layer_line_width", T::FloatOrPercent)
        .set_category("Quality")
        .set_ratio_over("nozzle_diameter")
        .set_min(0)
        .set_max(1000)
        .set_max_literal(10.0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(0.0, false)));

    def.add("initial_layer_print_height", T::Float)
        .set_category("Quality")
        .set_min(0)
        .set_default_value(ConfigOption::Float(0.2));

    def.add("initial_layer_speed", T::Float)
        .set_min(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(30.0));

    def.add("initial_layer_infill_speed", T::Float)
        .set_min(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(60.0));

    def.add("initial_layer_travel_speed", T::FloatOrPercent)
        .set_category("Speed")
        .set_ratio_over("travel_speed")
        .set_min(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(100.0, true)));

    def.add("slow_down_layers", T::Int)
        .set_category("Speed")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Int(0));

    def.add("nozzle_temperature_initial_layer", T::Ints)
        .set_min(0)
        .set_max(1500)
        .set_default_value(ConfigOption::ints(vec![200]));

    def.add("full_fan_speed_layer", T::Ints)
        .set_min(0)
        .set_max(1000)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::ints(vec![0]));

    def.add("support_material_interface_fan_speed", T::Ints)
        .set_min(-1)
        .set_max(100)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::ints(vec![-1]));

    def.add("internal_bridge_fan_speed", T::Ints)
        .set_min(-1)
        .set_max(100)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::ints(vec![-1]));

    def.add("ironing_fan_speed", T::Ints)
        .set_min(-1)
        .set_max(100)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::ints(vec![-1]));

    // Orca `c0c1ddfda`: per-filament overrides of the four ironing settings.
    // Nullable, nil by default, so a filament that sets none changes nothing.
    // `Fill.cpp` / `FillBase.cpp` consume them upstream; our fill does not yet.
    def.add_nullable("filament_ironing_flow", T::Percents)
        .set_category("Quality")
        .set_min(0)
        .set_max(100)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::percents_nullable(vec![f64::NAN]));

    def.add_nullable("filament_ironing_spacing", T::Floats)
        .set_category("Quality")
        .set_min(0)
        .set_max(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats_nullable(vec![f64::NAN]));

    def.add_nullable("filament_ironing_inset", T::Floats)
        .set_category("Quality")
        .set_min(0)
        .set_max(100)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats_nullable(vec![f64::NAN]));

    def.add_nullable("filament_ironing_speed", T::Floats)
        .set_category("Speed")
        .set_min(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats_nullable(vec![f64::NAN]));

    // `b37f68d77` appended `disabled_fuzzy` and made it the default;
    // `72db7fa4d` relabelled `none` "Painted only". See
    // [`FuzzySkinType`][crate::print_config::FuzzySkinType] for what the two
    // now mean apart.
    def.add("fuzzy_skin", T::Enum)
        .set_category("Others")
        .set_enum_keys_map(*FuzzySkinType::enum_map())
        .set_enum_values(&["none", "external", "all", "allwalls", "disabled_fuzzy"])
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::enum_value(FuzzySkinType::DisabledFuzzy));

    def.add("fuzzy_skin_thickness", T::Float)
        .set_category("Others")
        .set_min(0)
        .set_max(1)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::Float(0.2));

    def.add("fuzzy_skin_point_distance", T::Float)
        .set_category("Others")
        // Upstream comment: "point distance cannot be 0! Otherwise we get
        // infinite loop + OOM due to infinite line division". The bound was
        // written before v2.3.2 too, but `ConfigOptionDef::min` was an `int`
        // then, so `0.01` truncated to `0` and the guard did nothing.
        .set_min(0.01f32)
        .set_max(5.0f32)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::Float(0.3));

    def.add("fuzzy_skin_first_layer", T::Bool)
        .set_category("Others")
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::Bool(false));

    def.add("fuzzy_skin_mode", T::Enum)
        .set_category("Others")
        .set_enum_keys_map(*FuzzySkinMode::enum_map())
        .set_enum_values(&["displacement", "extrusion", "combined"])
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::enum_value(FuzzySkinMode::Displacement));

    def.add("fuzzy_skin_noise_type", T::Enum)
        .set_category("Others")
        .set_enum_keys_map(*NoiseType::enum_map())
        .set_enum_values(&["classic", "perlin", "billow", "ridgedmulti", "voronoi"])
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::enum_value(NoiseType::Classic));

    def.add("fuzzy_skin_scale", T::Float)
        .set_category("Others")
        .set_min(0.1f32)
        .set_max(500)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(1.0));

    def.add("fuzzy_skin_octaves", T::Int)
        .set_category("Others")
        .set_min(1)
        .set_max(10)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Int(4));

    def.add("fuzzy_skin_persistence", T::Float)
        .set_category("Others")
        .set_min(0.01f32)
        .set_max(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.5));

    def.add("filter_out_gap_fill", T::Float)
        .set_category("Layers and Perimeters")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("gap_infill_speed", T::Float)
        .set_category("Speed")
        .set_min(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(30.0));

    def.add("precise_z_height", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("enable_arc_fitting", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("gcode_add_line_number", T::Bool)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::Bool(false));

    def.add("scan_first_layer", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    // Orca `5c547ea4a` / `7c91459c3`: was a bool, is now a three-state enum.
    // `GCodeWriter` emits the enable/disable command; see
    // `print_config::legacy` for the bool migration.
    def.add("enable_power_loss_recovery", T::Enum)
        .set_enum_keys_map(*PowerLossRecoveryMode::enum_map())
        .set_enum_values(&["printer_configuration", "enable", "disable"])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enum_value(
            PowerLossRecoveryMode::PrinterConfiguration,
        ));

    def.add_nullable("nozzle_type", T::Enums)
        .set_enum_keys_map(*NozzleType::enum_map())
        .set_enum_values(&[
            "undefine",
            "hardened_steel",
            "stainless_steel",
            "tungsten_carbide",
            "brass",
        ])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Enums {
            values: vec![NozzleType::Undefine as i32],
            nullable: true,
            keys: Some(*NozzleType::enum_map()),
        });

    def.add("nozzle_hrc", T::Int)
        .set_min(0)
        .set_max(500)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::Int(0));

    def.add("printer_structure", T::Enum)
        .set_enum_keys_map(*PrinterStructure::enum_map())
        .set_enum_values(&["undefine", "corexy", "i3", "hbot", "delta"])
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::enum_value(PrinterStructure::Undefine));

    def.add("best_object_pos", T::Point)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Point(Vec2d::new(0.5, 0.5)));

    def.add("auxiliary_fan", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("fan_speedup_time", T::Float)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("fan_speedup_overhangs", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(true));

    def.add("fan_kickstart", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("time_cost", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("support_chamber_temp_control", T::Bool)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::Bool(true));

    def.add("support_air_filtration", T::Bool)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::Bool(true));

    def.add("gcode_flavor", T::Enum)
        .set_enum_keys_map(*GCodeFlavor::enum_map())
        .set_enum_values(&["marlin", "klipper", "reprapfirmware", "marlin2"])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enum_value(GCodeFlavor::MarlinLegacy));

    def.add("pellet_modded_printer", T::Bool)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::Bool(false));

    def.add("support_multi_bed_types", T::Bool)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::Bool(false));

    def.add("gcode_label_objects", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(true));

    def.add("exclude_object", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("gcode_comments", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("infill_combination", T::Bool)
        .set_category("Strength")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("infill_shift_step", T::Float)
        .set_category("Strength")
        .set_min(0)
        .set_max(10)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.4));

    def.add("sparse_infill_rotate_template", T::String)
        .set_category("Strength")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::string(""));

    def.add("solid_infill_rotate_template", T::String)
        .set_category("Strength")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::string(""));

    def.add("skeleton_infill_density", T::Percent)
        .set_category("Strength")
        .set_min(0)
        .set_max(100)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Percent(25.0));

    def.add("skin_infill_density", T::Percent)
        .set_category("Strength")
        .set_min(0)
        .set_max(100)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Percent(25.0));

    def.add("skin_infill_depth", T::Float)
        .set_category("Strength")
        .set_min(0)
        .set_max(100)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(2.0));

    def.add("infill_lock_depth", T::Float)
        .set_category("Strength")
        .set_min(0)
        .set_max(100)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(1.0));

    def.add("skin_infill_line_width", T::FloatOrPercent)
        .set_category("Strength")
        .set_ratio_over("nozzle_diameter")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(100.0, true)));

    def.add("skeleton_infill_line_width", T::FloatOrPercent)
        .set_category("Strength")
        .set_ratio_over("nozzle_diameter")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(100.0, true)));

    def.add("symmetric_infill_y_axis", T::Bool)
        .set_category("Strength")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("infill_combination_max_layer_height", T::FloatOrPercent)
        .set_category("Strength")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(100.0, true)));

    def.add("enable_wrapping_detection", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("wrapping_detection_layers", T::Int)
        .set_min(0)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::Int(20));

    def.add("wrapping_exclude_area", T::Points)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::points(vec![]));

    def.add("sparse_infill_filament", T::Int)
        .set_category("Extruders")
        .set_min(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Int(1));

    def.add("sparse_infill_line_width", T::FloatOrPercent)
        .set_category("Quality")
        .set_ratio_over("nozzle_diameter")
        .set_min(0)
        .set_max(1000)
        .set_max_literal(10.0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(0.0, false)));

    def.add("infill_wall_overlap", T::Percent)
        .set_category("Strength")
        .set_ratio_over("inner_wall_line_width")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Percent(15.0));

    def.add("top_bottom_infill_wall_overlap", T::Percent)
        .set_category("Strength")
        .set_ratio_over("inner_wall_line_width")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Percent(25.0));

    def.add("sparse_infill_speed", T::Float)
        .set_category("Speed")
        .set_min(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(100.0));

    def.add("inherits", T::String)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::string(""));

    def.add("inherits_group", T::Strings)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::Strings(Vec::new()));

    def.add("interface_shells", T::Bool)
        .set_category("Quality")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("mmu_segmented_region_max_width", T::Float)
        .set_category("Advanced")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("mmu_segmented_region_interlocking_depth", T::Float)
        .set_category("Advanced")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("interlocking_beam", T::Bool)
        .set_category("Advanced")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("interlocking_beam_width", T::Float)
        .set_category("Advanced")
        .set_min(0.01f32)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.8));

    def.add("interlocking_orientation", T::Float)
        .set_category("Advanced")
        .set_min(0)
        .set_max(360)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(22.5));

    def.add("interlocking_beam_layer_count", T::Int)
        .set_category("Advanced")
        .set_min(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Int(2));

    def.add("interlocking_depth", T::Int)
        .set_category("Advanced")
        .set_min(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Int(2));

    def.add("interlocking_boundary_avoidance", T::Int)
        .set_category("Advanced")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Int(2));

    def.add("calib_flowrate_topinfill_special_order", T::Bool)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::Bool(false));

    def.add("ironing_type", T::Enum)
        .set_category("Quality")
        .set_enum_keys_map(*IroningType::enum_map())
        .set_enum_values(&["no ironing", "top", "topmost", "solid"])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enum_value(IroningType::NoIroning));

    def.add("ironing_pattern", T::Enum)
        .set_category("Quality")
        .set_enum_keys_map(*InfillPattern::enum_map())
        .set_enum_values(&["rectilinear", "concentric"])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enum_value(InfillPattern::Rectilinear));

    def.add("ironing_flow", T::Percent)
        .set_category("Quality")
        .set_ratio_over("layer_height")
        .set_min(0)
        .set_max(100)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Percent(10.0));

    def.add("ironing_spacing", T::Float)
        .set_category("Quality")
        .set_min(0)
        .set_max(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.1));

    def.add("ironing_inset", T::Float)
        .set_category("Quality")
        .set_min(0)
        .set_max(100)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("ironing_speed", T::Float)
        .set_category("Quality")
        .set_min(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(20.0));

    def.add("ironing_angle", T::Float)
        .set_category("Quality")
        .set_min(0)
        .set_max(359)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    // Orca `c6e4ac1c4`: treat `ironing_angle` as an absolute angle rather than
    // one relative to the fill direction.
    def.add("ironing_angle_fixed", T::Bool)
        .set_category("Quality")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("layer_change_gcode", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::string(""));

    def.add("time_lapse_gcode", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::string(""));

    def.add("wrapping_detection_gcode", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::string(""));

    def.add("silent_mode", T::Bool)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::Bool(false));

    def.add("emit_machine_limits_to_gcode", T::Bool)
        .set_category("Machine limits")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(true));

    def.add("machine_pause_gcode", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::string(""));

    def.add("template_custom_gcode", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::string(""));

    def.add("small_area_infill_flow_compensation", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("small_area_infill_flow_compensation_model", T::Strings)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::strings([
            "0,0",
            "\n0.2,0.4444",
            "\n0.4,0.6145",
            "\n0.6,0.7059",
            "\n0.8,0.7619",
            "\n1.5,0.8571",
            "\n2,0.8889",
            "\n3,0.9231",
            "\n5,0.9520",
            "\n10,1",
        ]));

    def.add("has_scarf_joint_seam", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    // Upstream inlines the XYZE machine-limit loop here.
    init_machine_limits(def);

    def.add("machine_max_junction_deviation", T::Floats)
        .set_category("Machine limits")
        .set_min(0.0f32)
        .set_max(0.5f32)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![0.01]));

    def.add("machine_min_extruding_rate", T::Floats)
        .set_category("Machine limits")
        .set_min(0)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::floats(vec![0.0, 0.0]));

    def.add("machine_min_travel_rate", T::Floats)
        .set_category("Machine limits")
        .set_min(0)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::floats(vec![0.0, 0.0]));

    def.add("machine_max_acceleration_extruding", T::Floats)
        .set_category("Machine limits")
        .set_min(0)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::floats(vec![1500.0, 1250.0]));

    def.add("machine_max_acceleration_retracting", T::Floats)
        .set_category("Machine limits")
        .set_min(0)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::floats(vec![1500.0, 1250.0]));

    def.add("machine_max_acceleration_travel", T::Floats)
        .set_category("Machine limits")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![0.0, 0.0]));

    def.add("resonance_avoidance", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("min_resonance_avoidance_speed", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(70.0));

    def.add("max_resonance_avoidance_speed", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(120.0));

    def.add("fan_max_speed", T::Floats)
        .set_min(0)
        .set_max(100)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::floats(vec![100.0]));

    def.add("max_layer_height", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![0.0]));

    def.add("max_volumetric_extrusion_rate_slope", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("max_volumetric_extrusion_rate_slope_segment_length", T::Float)
        .set_min(0.5f32)
        .set_max(5)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(3.0));

    def.add("extrusion_rate_smoothing_external_perimeter_only", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("fan_min_speed", T::Floats)
        .set_min(0)
        .set_max(100)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::floats(vec![20.0]));

    def.add("additional_cooling_fan_speed", T::Ints)
        .set_min(0)
        .set_max(100)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::ints(vec![0]));

    def.add("min_layer_height", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![0.07]));

    def.add("slow_down_min_speed", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![10.0]));

    def.add("nozzle_diameter", T::Floats)
        .set_max(100)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![0.4]));

    def.add("notes", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::string(""));

    def.add("host_type", T::Enum)
        .set_enum_keys_map(*PrintHostType::enum_map())
        .set_enum_values(&[
            "prusalink",
            "prusaconnect",
            "octoprint",
            "duet",
            "flashair",
            "astrobox",
            "repetier",
            "mks",
            "esp3d",
            "crealityprint",
            "obico",
            "flashforge",
            "simplyprint",
            "elegoolink",
        ])
        .set_mode(ConfigOptionMode::Advanced)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::enum_value(PrintHostType::OctoPrint));

    def.add_nullable("nozzle_volume", T::Floats)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats_nullable(vec![0.0]));

    def.add("cooling_tube_retraction", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(91.5));

    def.add("cooling_tube_length", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(5.0));

    def.add("high_current_on_filament_swap", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("parking_pos_retraction", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(92.0));

    def.add("extra_loading_move", T::Float)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(-2.0));

    def.add("start_end_points", T::Points)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::points(vec![
            Vec2d::new(30.0, -3.0),
            Vec2d::new(54.0, 245.0),
        ]));

    def.add("reduce_infill_retraction", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("ooze_prevention", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("filename_format", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::string(
            "{input_filename_base}_{filament_type[initial_tool]}_{print_time}.gcode",
        ));

    def.add("make_overhang_printable", T::Bool)
        .set_category("Quality")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("make_overhang_printable_angle", T::Float)
        .set_category("Quality")
        .set_min(0)
        .set_max(90)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(55.0));

    def.add("make_overhang_printable_hole_size", T::Float)
        .set_category("Quality")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("detect_overhang_wall", T::Bool)
        .set_category("Quality")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(true));

    def.add("wall_filament", T::Int)
        .set_category("Extruders")
        .set_min(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Int(1));

    def.add("inner_wall_line_width", T::FloatOrPercent)
        .set_category("Quality")
        .set_ratio_over("nozzle_diameter")
        .set_min(0)
        .set_max(1000)
        .set_max_literal(10.0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(0.0, false)));

    def.add("inner_wall_speed", T::Float)
        .set_category("Speed")
        .set_min(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_aliases(&["perimeter_feed_rate"])
        .set_default_value(ConfigOption::Float(60.0));

    def.add("wall_loops", T::Int)
        .set_category("Strength")
        .set_min(0)
        .set_max(1000)
        .set_default_value(ConfigOption::Int(2));

    def.add("alternate_extra_wall", T::Bool)
        .set_category("Strength")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("post_process", T::Strings)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Strings(Vec::new()));

    def.add("printer_model", T::String)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::string(""));

    def.add("printer_notes", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::string(""));

    def.add("printer_variant", T::String)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::string(""));

    def.add("print_settings_id", T::String)
        .set_default_value(ConfigOption::string(""));

    def.add("printer_settings_id", T::String)
        .set_default_value(ConfigOption::string(""));

    def.add("raft_contact_distance", T::Float)
        .set_category("Support")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.1));

    def.add("raft_expansion", T::Float)
        .set_category("Support")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(1.5));

    def.add("raft_first_layer_density", T::Percent)
        .set_category("Support")
        .set_min(10)
        .set_max(100)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Percent(90.0));

    def.add("raft_first_layer_expansion", T::Float)
        .set_category("Support")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(2.0));

    def.add("raft_layers", T::Int)
        .set_category("Support")
        .set_min(0)
        .set_max(100)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Int(0));

    def.add("resolution", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.01));

    def.add("retraction_minimum_travel", T::Floats)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![2.0]));

    def.add("retract_before_wipe", T::Percents)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::percents(vec![100.0]));

    def.add("retract_when_changing_layer", T::Bools)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::bools(vec![0]));

    def.add("retraction_length", T::Floats)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::floats(vec![0.8]));

    def.add("enable_long_retraction_when_cut", T::Int)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::Int(0));

    def.add("long_retractions_when_cut", T::Bools)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::bools(vec![0]));

    def.add("retraction_distances_when_cut", T::Floats)
        .set_min(10)
        .set_max(18)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::floats(vec![18.0]));

    def.add_nullable("long_retractions_when_ec", T::Bools)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::bools_nullable(vec![0]));

    def.add_nullable("retraction_distances_when_ec", T::Floats)
        .set_min(0)
        .set_max(10)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats_nullable(vec![10.0]));

    def.add("retract_length_toolchange", T::Floats)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![10.0]));

    def.add("z_hop", T::Floats)
        .set_min(0)
        .set_max(5)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::floats(vec![0.4]));

    def.add("retract_lift_above", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![0.0]));

    def.add("retract_lift_below", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![0.0]));

    def.add("z_hop_types", T::Enums)
        .set_enum_keys_map(*ZHopType::enum_map())
        .set_enum_values(&["Auto Lift", "Normal Lift", "Slope Lift", "Spiral Lift"])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enums([ZHopType::Slope]));

    def.add("travel_slope", T::Floats)
        .set_min(1)
        .set_max(90)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![3.0]));

    def.add("retract_lift_above", T::Floats)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![0.0]));

    def.add("retract_lift_below", T::Floats)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![0.0]));

    def.add("retract_lift_enforce", T::Enums)
        .set_enum_keys_map(*RetractLiftEnforceType::enum_map())
        .set_enum_values(&["All Surfaces", "Top Only", "Bottom Only", "Top and Bottom"])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enums([RetractLiftEnforceType::AllSurfaces]));

    def.add("extruder_type", T::Enums)
        .set_enum_keys_map(*ExtruderType::enum_map())
        .set_enum_values(&["Direct Drive", "Bowden"])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enums([ExtruderType::DirectDrive]));

    def.add("nozzle_volume_type", T::Enums)
        .set_enum_keys_map(*NozzleVolumeType::enum_map())
        .set_enum_values(&["Standard", "High Flow"])
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::enums([NozzleVolumeType::Standard]));

    def.add("default_nozzle_volume_type", T::Enums)
        .set_enum_keys_map(*NozzleVolumeType::enum_map())
        .set_enum_values(&["Standard", "High Flow"])
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::enums([NozzleVolumeType::Standard]));

    def.add("extruder_variant_list", T::Strings)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::strings(["Direct Drive Standard"]));

    def.add("extruder_ams_count", T::Strings)
        .set_default_value(ConfigOption::Strings(Vec::new()));

    def.add("printer_extruder_id", T::Ints)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::ints(vec![1]));

    def.add("printer_extruder_variant", T::Strings)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::strings(["Direct Drive Standard"]));

    def.add("master_extruder_id", T::Int)
        .set_default_value(ConfigOption::Int(1));

    def.add("print_extruder_id", T::Ints)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::ints(vec![1]));

    def.add("print_extruder_variant", T::Strings)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::strings(["Direct Drive Standard"]));

    def.add("filament_extruder_variant", T::Strings)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::strings(["Direct Drive Standard"]));

    def.add("filament_self_index", T::Ints)
        .set_cli(NOCLI)
        .set_default_value(ConfigOption::ints(vec![1]));

    def.add("retract_restart_extra", T::Floats)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![0.0]));

    def.add("retract_restart_extra_toolchange", T::Floats)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![0.0]));

    def.add("retraction_speed", T::Floats)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![30.0]));

    def.add("deretraction_speed", T::Floats)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![0.0]));

    def.add("use_firmware_retraction", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("bbl_calib_mark_logo", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(true));

    def.add("disable_m73", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("seam_position", T::Enum)
        .set_category("Quality")
        .set_enum_keys_map(*SeamPosition::enum_map())
        .set_enum_values(&["nearest", "aligned", "aligned_back", "back", "random"])
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::enum_value(SeamPosition::Aligned));

    def.add("staggered_inner_seams", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("seam_gap", T::FloatOrPercent)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(10.0, true)));

    def.add("seam_slope_type", T::Enum)
        .set_enum_keys_map(*SeamScarfType::enum_map())
        .set_enum_values(&["none", "external", "all"])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enum_value(SeamScarfType::None));

    def.add("seam_slope_conditional", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("scarf_angle_threshold", T::Int)
        .set_min(0)
        .set_max(180)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Int(155));

    def.add("scarf_overhang_threshold", T::Percent)
        .set_category("Quality")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Percent(40.0));

    def.add("scarf_joint_speed", T::FloatOrPercent)
        .set_category("Quality")
        .set_min(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(100.0, true)));

    def.add("scarf_joint_flow_ratio", T::Float)
        .set_max(2)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::Float(1.0));

    def.add("seam_slope_start_height", T::FloatOrPercent)
        .set_ratio_over("layer_height")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(0.0, false)));

    def.add("seam_slope_entire_loop", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("seam_slope_min_length", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(20.0));

    def.add("seam_slope_steps", T::Int)
        .set_min(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Int(10));

    def.add("seam_slope_inner_walls", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("role_based_wipe_speed", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(true));

    def.add("wipe_on_loops", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("wipe_before_external_loop", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("wipe_speed", T::FloatOrPercent)
        .set_ratio_over("travel_speed")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(80.0, true)));

    def.add("skirt_distance", T::Float)
        .set_min(0)
        .set_max(60)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(2.0));

    def.add("skirt_start_angle", T::Float)
        .set_min(-180)
        .set_max(180)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(-135.0));

    def.add("skirt_height", T::Int)
        .set_max(10000)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::Int(1));

    def.add("single_loop_draft_shield", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("draft_shield", T::Enum)
        .set_enum_keys_map(*DraftShield::enum_map())
        .set_enum_values(&["disabled", "enabled"])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enum_value(DraftShield::Disabled));

    def.add("skirt_type", T::Enum)
        .set_enum_keys_map(*SkirtType::enum_map())
        .set_enum_values(&["combined", "perobject"])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enum_value(SkirtType::Combined));

    def.add("skirt_loops", T::Int)
        .set_min(0)
        .set_max(10)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::Int(1));

    def.add("skirt_speed", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(50.0));

    def.add("min_skirt_length", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("slow_down_layer_time", T::Floats)
        .set_min(0)
        .set_max(1000)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::floats(vec![5.0]));

    def.add("minimum_sparse_infill_area", T::Float)
        .set_category("Strength")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(15.0));

    def.add("solid_infill_filament", T::Int)
        .set_category("Extruders")
        .set_min(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Int(1));

    def.add("internal_solid_infill_line_width", T::FloatOrPercent)
        .set_category("Quality")
        .set_ratio_over("nozzle_diameter")
        .set_min(0)
        .set_max(1000)
        .set_max_literal(10.0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(0.0, false)));

    def.add("internal_solid_infill_speed", T::Float)
        .set_category("Speed")
        .set_min(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(100.0));

    def.add("spiral_mode", T::Bool)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::Bool(false));

    def.add("spiral_mode_smooth", T::Bool)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::Bool(false));

    def.add("spiral_mode_max_xy_smoothing", T::FloatOrPercent)
        .set_ratio_over("nozzle_diameter")
        .set_min(0)
        .set_max(1000)
        .set_max_literal(10.0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(200.0, true)));

    def.add("spiral_starting_flow_ratio", T::Float)
        .set_min(0)
        .set_max(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("spiral_finishing_flow_ratio", T::Float)
        .set_min(0)
        .set_max(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("timelapse_type", T::Enum)
        .set_enum_keys_map(*TimelapseType::enum_map())
        .set_enum_values(&["0", "1"])
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::enum_value(TimelapseType::Traditional));

    def.add("standby_temperature_delta", T::Int)
        .set_min(-1500)
        .set_max(1500)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Int(-5));

    def.add("preheat_time", T::Float)
        .set_min(0)
        .set_max(120)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(30.0));

    def.add("preheat_steps", T::Int)
        .set_min(1)
        .set_max(10)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::Int(1));

    // Orca `2f2f0df6a`: custom G-code emitted before everything else, for
    // firmware that reads metadata from the first lines of the file. It
    // supports the `{print_time_sec}` and `{used_filament_length}`
    // placeholders, which are `PrintStatisticsConfigDef` keys this port does
    // not define (see `docs/PIN_V232_DELTA.md`).
    def.add("file_start_gcode", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::string(""));

    def.add("machine_start_gcode", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::string(
            "G28 ; home all axes\nG1 Z5 F5000 ; lift nozzle\n",
        ));

    def.add("filament_start_gcode", T::Strings)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::strings([" "]));

    def.add("single_extruder_multi_material", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(true));

    def.add("manual_filament_change", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    // Orca `d58d9be07`: picks the wipe-tower generator explicitly, where the
    // choice used to be made by sniffing the printer vendor. **Our exporter
    // still sniffs the vendor and ignores this key** -- see
    // `docs/PIN_V232_DELTA.md` item 3.
    def.add("wipe_tower_type", T::Enum)
        .set_enum_keys_map(*WipeTowerType::enum_map())
        .set_enum_values(&["type1", "type2"])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enum_value(WipeTowerType::Type2));

    def.add("purge_in_prime_tower", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(true));

    def.add("enable_filament_ramming", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(true));

    def.add("wipe_tower_no_sparse_layers", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("single_extruder_multi_material_priming", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("slice_closing_radius", T::Float)
        .set_category("Quality")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.049));

    def.add("slicing_mode", T::Enum)
        .set_category("Other")
        .set_enum_keys_map(*SlicingMode::enum_map())
        .set_enum_values(&["regular", "even_odd", "close_holes"])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enum_value(SlicingMode::Regular));

    def.add("z_offset", T::Float)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("enable_support", T::Bool)
        .set_category("Support")
        .set_default_value(ConfigOption::Bool(false));

    def.add("support_type", T::Enum)
        .set_category("Support")
        .set_enum_keys_map(*SupportType::enum_map())
        .set_enum_values(&["normal(auto)", "tree(auto)", "normal(manual)", "tree(manual)"])
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::enum_value(SupportType::NormalAuto));

    def.add("support_object_xy_distance", T::Float)
        .set_category("Support")
        .set_min(0)
        .set_max(10)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.35));

    def.add("support_object_first_layer_gap", T::Float)
        .set_category("Support")
        .set_min(0)
        .set_max(10)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.2));

    def.add("support_angle", T::Float)
        .set_category("Support")
        .set_min(0)
        .set_max(359)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("support_on_build_plate_only", T::Bool)
        .set_category("Support")
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::Bool(false));

    def.add("support_critical_regions_only", T::Bool)
        .set_category("Support")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("support_remove_small_overhang", T::Bool)
        .set_category("Support")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(true));

    def.add("support_top_z_distance", T::Float)
        .set_category("Support")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.2));

    def.add("support_bottom_z_distance", T::Float)
        .set_category("Support")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.2));

    def.add("enforce_support_layers", T::Int)
        .set_category("Support")
        .set_min(0)
        .set_max(5000)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::Int(0));

    def.add("support_filament", T::Int)
        .set_category("Support")
        .set_min(0)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::Int(0));

    def.add("support_interface_not_for_body", T::Bool)
        .set_category("Support")
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::Bool(true));

    def.add("support_line_width", T::FloatOrPercent)
        .set_category("Quality")
        .set_ratio_over("nozzle_diameter")
        .set_min(0)
        .set_max(1000)
        .set_max_literal(10.0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(0.0, false)));

    def.add("support_interface_loop_pattern", T::Bool)
        .set_category("Support")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("support_interface_filament", T::Int)
        .set_category("Support")
        .set_min(0)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::Int(0));

    def.add("support_interface_top_layers", T::Int)
        .set_category("Support")
        .set_enum_values(&["0", "1", "2", "3"])
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Int(3));

    def.add("support_interface_bottom_layers", T::Int)
        .set_category("Support")
        .set_enum_values(&["-1", "0", "1", "2", "3"])
        .set_min(-1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Int(0));

    def.add("support_interface_spacing", T::Float)
        .set_category("Support")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.5));

    def.add("support_bottom_interface_spacing", T::Float)
        .set_category("Support")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.5));

    def.add("support_interface_speed", T::Float)
        .set_category("Speed")
        .set_min(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(80.0));

    def.add("support_base_pattern", T::Enum)
        .set_category("Support")
        .set_enum_keys_map(*SupportMaterialPattern::enum_map())
        .set_enum_values(&[
            "default",
            "rectilinear",
            "rectilinear-grid",
            "honeycomb",
            "lightning",
            "hollow",
        ])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enum_value(SupportMaterialPattern::Default));

    def.add("support_interface_pattern", T::Enum)
        .set_category("Support")
        .set_enum_keys_map(*SupportMaterialInterfacePattern::enum_map())
        .set_enum_values(&[
            "auto",
            "rectilinear",
            "concentric",
            "rectilinear_interlaced",
            "grid",
        ])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enum_value(SupportMaterialInterfacePattern::Auto));

    def.add("support_base_pattern_spacing", T::Float)
        .set_category("Support")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(2.5));

    def.add("support_expansion", T::Float)
        .set_category("Support")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("support_speed", T::Float)
        .set_category("Speed")
        .set_min(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(80.0));

    def.add("support_style", T::Enum)
        .set_category("Support")
        .set_enum_keys_map(*SupportMaterialStyle::enum_map())
        .set_enum_values(&[
            "default",
            "grid",
            "snug",
            "organic",
            "tree_slim",
            "tree_strong",
            "tree_hybrid",
        ])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enum_value(SupportMaterialStyle::Default));

    def.add("independent_support_layer_height", T::Bool)
        .set_category("Support")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(true));

    def.add("support_threshold_angle", T::Int)
        .set_category("Support")
        .set_min(0)
        .set_max(90)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::Int(30));

    def.add("support_threshold_overlap", T::FloatOrPercent)
        .set_category("Support")
        .set_min(0)
        .set_max(100)
        .set_max_literal(0.5)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(50.0, true)));

    def.add("tree_support_branch_angle", T::Float)
        .set_category("Support")
        .set_min(0)
        .set_max(60)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(40.0));

    def.add("tree_support_branch_angle_organic", T::Float)
        .set_category("Support")
        .set_min(0)
        .set_max(60)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(40.0));

    def.add("tree_support_angle_slow", T::Float)
        .set_category("Support")
        .set_min(10)
        .set_max(85)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(25.0));

    def.add("tree_support_branch_distance", T::Float)
        .set_category("Support")
        .set_min(1)
        .set_max(10)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(5.0));

    def.add("tree_support_branch_distance_organic", T::Float)
        .set_category("Support")
        .set_min(1)
        .set_max(10)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(1.0));

    def.add("tree_support_top_rate", T::Percent)
        .set_category("Support")
        .set_min(5)
        .set_max_literal(35.0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Percent(30.0));

    def.add("tree_support_auto_brim", T::Bool)
        .set_category("Quality")
        .set_default_value(ConfigOption::Bool(true));

    def.add("tree_support_brim_width", T::Float)
        .set_category("Quality")
        .set_min(0)
        .set_default_value(ConfigOption::Float(3.0));

    def.add("tree_support_tip_diameter", T::Float)
        .set_category("Support")
        .set_min(0.1f32)
        .set_max(100)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.8));

    def.add("tree_support_branch_diameter", T::Float)
        .set_category("Support")
        .set_min(1)
        .set_max(10)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(5.0));

    def.add("tree_support_branch_diameter_angle", T::Float)
        .set_category("Support")
        .set_min(0)
        .set_max(15)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(5.0));

    def.add("tree_support_branch_diameter_organic", T::Float)
        .set_category("Support")
        .set_min(1)
        .set_max(10)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(2.0));

    def.add("tree_support_wall_count", T::Int)
        .set_category("Support")
        .set_min(0)
        .set_max(2)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Int(0));

    def.add("tree_support_with_infill", T::Bool)
        .set_category("Support")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("support_ironing", T::Bool)
        .set_category("Support")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("support_ironing_pattern", T::Enum)
        .set_category("Support")
        .set_enum_keys_map(*InfillPattern::enum_map())
        .set_enum_values(&["rectilinear", "concentric"])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enum_value(InfillPattern::Rectilinear));

    def.add("support_ironing_flow", T::Percent)
        .set_category("Support")
        .set_ratio_over("layer_height")
        .set_min(0)
        .set_max(100)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Percent(10.0));

    def.add("support_ironing_spacing", T::Float)
        .set_category("Support")
        .set_min(0)
        .set_max(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.1));

    def.add("activate_chamber_temp_control", T::Bools)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::bools(vec![0]));

    def.add("chamber_temperature", T::Ints)
        .set_min(0)
        .set_max(1500)
        .set_default_value(ConfigOption::ints(vec![0]));

    def.add("nozzle_temperature", T::Ints)
        .set_min(0)
        .set_max(1500)
        .set_default_value(ConfigOption::ints(vec![200]));

    def.add("nozzle_temperature_range_low", T::Ints)
        .set_min(0)
        .set_max(1500)
        .set_default_value(ConfigOption::ints(vec![190]));

    def.add("nozzle_temperature_range_high", T::Ints)
        .set_min(0)
        .set_max(1500)
        .set_default_value(ConfigOption::ints(vec![240]));

    def.add("head_wrap_detect_zone", T::Points)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::points(vec![]));

    def.add("detect_thin_wall", T::Bool)
        .set_category("Strength")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("change_filament_gcode", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::string(""));

    def.add("change_extrusion_role_gcode", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::string(""));

    def.add("top_surface_line_width", T::FloatOrPercent)
        .set_category("Quality")
        .set_ratio_over("nozzle_diameter")
        .set_min(0)
        .set_max(1000)
        .set_max_literal(10.0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(0.0, false)));

    def.add("top_surface_speed", T::Float)
        .set_category("Speed")
        .set_min(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(100.0));

    def.add("top_shell_layers", T::Int)
        .set_category("Strength")
        .set_min(0)
        .set_default_value(ConfigOption::Int(4));

    def.add("top_shell_thickness", T::Float)
        .set_category("Strength")
        .set_min(0)
        .set_default_value(ConfigOption::Float(0.6));

    def.add("top_surface_density", T::Percent)
        .set_category("Strength")
        .set_min(0)
        .set_max(100)
        .set_default_value(ConfigOption::Percent(100.0));

    def.add("bottom_surface_density", T::Percent)
        .set_category("Strength")
        .set_min(10)
        .set_max(100)
        .set_default_value(ConfigOption::Percent(100.0));

    def.add("travel_speed", T::Float)
        .set_min(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(120.0));

    def.add("travel_speed_z", T::Float)
        .set_min(0)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("wipe", T::Bools)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::bools(vec![0]));

    def.add("wipe_distance", T::Floats)
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::floats(vec![1.0]));

    def.add("enable_prime_tower", T::Bool)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::Bool(false));

    def.add("prime_tower_enable_framework", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("flush_volumes_vector", T::Floats)
        .set_default_value(ConfigOption::floats(vec![
            140.0, 140.0, 140.0, 140.0, 140.0, 140.0, 140.0, 140.0,
        ]));

    def.add("flush_volumes_matrix", T::Floats)
        .set_default_value(ConfigOption::floats(vec![
            0.0, 280.0, 280.0, 280.0, 280.0, 0.0, 280.0, 280.0, 280.0, 280.0, 0.0, 280.0, 280.0, 280.0,
            280.0, 0.0,
        ]));

    def.add("flush_multiplier", T::Floats)
        .set_default_value(ConfigOption::floats(vec![0.3]));

    def.add("prime_volume", T::Float)
        .set_min(1)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::Float(45.0));

    def.add("wipe_tower_x", T::Floats)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::floats(vec![15.0]));

    def.add("wipe_tower_y", T::Floats)
        .set_mode(ConfigOptionMode::Develop)
        .set_default_value(ConfigOption::floats(vec![220.0]));

    def.add("prime_tower_width", T::Float)
        .set_min(2)
        .set_mode(ConfigOptionMode::Simple)
        .set_default_value(ConfigOption::Float(60.0));

    def.add("wipe_tower_rotation_angle", T::Float)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("prime_tower_brim_width", T::Float)
        .set_enum_values(&["-1"])
        .set_min(-1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(3.0));

    def.add("wipe_tower_cone_angle", T::Float)
        .set_min(0)
        .set_max(90)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(30.0));

    def.add("wipe_tower_max_purge_speed", T::Float)
        .set_min(10)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(90.0));

    def.add("wipe_tower_wall_type", T::Enum)
        .set_enum_keys_map(*WipeTowerWallType::enum_map())
        .set_enum_values(&["rectangle", "cone", "rib"])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enum_value(WipeTowerWallType::Rectangle));

    def.add("wipe_tower_extra_rib_length", T::Float)
        .set_max(300)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("wipe_tower_rib_width", T::Float)
        .set_min(0)
        .set_max(300)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(8.0));

    def.add("wipe_tower_fillet_wall", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(true));

    def.add("wipe_tower_filament", T::Int)
        .set_category("Extruders")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Int(0));

    def.add("wiping_volumes_extruders", T::Floats)
        .set_default_value(ConfigOption::floats(vec![
            70.0, 70.0, 70.0, 70.0, 70.0, 70.0, 70.0, 70.0, 70.0, 70.0,
        ]));

    def.add("prime_tower_skip_points", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(true));

    def.add("prime_tower_flat_ironing", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    // Orca `769fc137c`: the two switches for the wipe-tower interface features
    // whose per-filament parameters are the `filament_tower_interface_*` keys.
    def.add("enable_tower_interface_features", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("enable_tower_interface_cooldown_during_tower", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("prime_tower_infill_gap", T::Percent)
        .set_min(100)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Percent(150.0));

    def.add("flush_into_infill", T::Bool)
        .set_category("Flush options")
        .set_default_value(ConfigOption::Bool(false));

    def.add("flush_into_support", T::Bool)
        .set_category("Flush options")
        .set_default_value(ConfigOption::Bool(true));

    def.add("flush_into_objects", T::Bool)
        .set_category("Flush options")
        .set_default_value(ConfigOption::Bool(false));

    def.add("wipe_tower_bridging", T::Float)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(10.0));

    def.add("wipe_tower_extra_spacing", T::Percent)
        .set_min(100)
        .set_max(300)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Percent(100.0));

    def.add("wipe_tower_extra_flow", T::Percent)
        .set_min(100)
        .set_max(300)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Percent(100.0));

    def.add("idle_temperature", T::Ints)
        .set_min(0)
        .set_max(1500)
        .set_default_value(ConfigOption::ints(vec![0]));

    def.add("xy_hole_compensation", T::Float)
        .set_category("Quality")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("xy_contour_compensation", T::Float)
        .set_category("Quality")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.0));

    def.add("hole_to_polyhole", T::Bool)
        .set_category("Quality")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(false));

    def.add("hole_to_polyhole_threshold", T::FloatOrPercent)
        .set_category("Quality")
        .set_max_literal(10.0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::FloatOrPercent(FloatOrPercent::new(0.01, false)));

    def.add("hole_to_polyhole_twisted", T::Bool)
        .set_category("Quality")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(true));

    def.add("thumbnails", T::String)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::string("48x48/PNG,300x300/PNG"));

    def.add("thumbnails_format", T::Enum)
        .set_enum_keys_map(*GCodeThumbnailsFormat::enum_map())
        .set_enum_values(&["PNG", "JPG", "QOI", "BTT_TFT", "COLPIC"])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enum_value(GCodeThumbnailsFormat::Png));

    def.add("use_relative_e_distances", T::Bool)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(true));

    def.add("wall_generator", T::Enum)
        .set_category("Quality")
        .set_enum_keys_map(*PerimeterGeneratorType::enum_map())
        .set_enum_values(&["classic", "arachne"])
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::enum_value(PerimeterGeneratorType::Arachne));

    def.add("wall_transition_length", T::Percent)
        .set_category("Quality")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Percent(100.0));

    def.add("wall_transition_filter_deviation", T::Percent)
        .set_category("Quality")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Percent(25.0));

    def.add("wall_transition_angle", T::Float)
        .set_category("Quality")
        .set_min(1)
        .set_max(59)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(10.0));

    def.add("wall_distribution_count", T::Int)
        .set_category("Quality")
        .set_min(1)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Int(1));

    def.add("min_feature_size", T::Percent)
        .set_category("Quality")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Percent(25.0));

    def.add("min_length_factor", T::Float)
        .set_category("Quality")
        .set_min(0)
        .set_max(25)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Float(0.5));

    def.add("initial_layer_min_bead_width", T::Percent)
        .set_category("Quality")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Percent(85.0));

    def.add("min_bead_width", T::Percent)
        .set_category("Quality")
        .set_min(0)
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Percent(85.0));

    // Upstream inlines the filament_* override loop here.
    init_filament_extruder_overrides(def);

    def.add("detect_narrow_internal_solid_infill", T::Bool)
        .set_category("Strength")
        .set_mode(ConfigOptionMode::Advanced)
        .set_default_value(ConfigOption::Bool(true));
}

// ---------------------------------------------------------------------------
// Loop-generated definitions of `init_fff_params()`
// ---------------------------------------------------------------------------

/// `MaterialType::all()` (libslic3r/MaterialType.cpp), used only to populate the
/// `enum_values` combo-box hints of the `coStrings` option `filament_type`.
pub const MATERIAL_TYPE_NAMES: &[&str] = &[
    "ABS",
    "ABS-CF",
    "ABS-GF",
    "ASA",
    "ASA-CF",
    "ASA-GF",
    "ASA-AERO",
    "BVOH",
    "EVA",
    "FLEX",
    "HIPS",
    "PA",
    "PA-CF",
    "PA-GF",
    "PA6",
    "PA6-CF",
    "PA6-GF",
    "PA11",
    "PA11-CF",
    "PA11-GF",
    "PA12",
    "PA12-CF",
    "PA12-GF",
    "PAHT",
    "PAHT-CF",
    "PAHT-GF",
    "PC",
    "PC-ABS",
    "PC-CF",
    "PC-PBT",
    "PCL",
    "PCTG",
    "PE",
    "PE-CF",
    "PE-GF",
    "PEI-1010",
    "PEI-1010-CF",
    "PEI-1010-GF",
    "PEI-9085",
    "PEI-9085-CF",
    "PEI-9085-GF",
    "PEEK",
    "PEEK-CF",
    "PEEK-GF",
    "PEKK",
    "PEKK-CF",
    "PES",
    "PET",
    "PET-CF",
    "PET-GF",
    "PETG",
    "PETG-CF",
    "PETG-GF",
    "PHA",
    "PI",
    "PLA",
    "PLA-AERO",
    "PLA-CF",
    "POM",
    "PP",
    "PP-CF",
    "PP-GF",
    "PPA-CF",
    "PPA-GF",
    "PPS",
    "PPS-CF",
    "PPSU",
    "PSU",
    "PVA",
    "PVB",
    "PVDF",
    "SBS",
    "TPI",
    "TPU",
];

/// The XYZE machine-limit options (`M203` / `M201` / `M205`), generated by the
/// `AxisDefault` loop of `init_fff_params()`. Each axis carries two values: the
/// first is the "normal" limit, the second the "stealth"/silent-mode limit.
fn init_machine_limits(def: &mut ConfigDef) {
    struct AxisDefault {
        name: &'static str,
        max_feedrate: [f64; 2],
        max_acceleration: [f64; 2],
        max_jerk: [f64; 2],
    }
    let axes = [
        AxisDefault {
            name: "x",
            max_feedrate: [500., 200.],
            max_acceleration: [1000., 1000.],
            max_jerk: [10., 10.],
        },
        AxisDefault {
            name: "y",
            max_feedrate: [500., 200.],
            max_acceleration: [1000., 1000.],
            max_jerk: [10., 10.],
        },
        AxisDefault {
            name: "z",
            max_feedrate: [12., 12.],
            max_acceleration: [500., 200.],
            max_jerk: [0.2, 0.4],
        },
        AxisDefault {
            name: "e",
            max_feedrate: [120., 120.],
            max_acceleration: [5000., 5000.],
            max_jerk: [2.5, 2.5],
        },
    ];
    for axis in &axes {
        // Machine feedrate limits for the XYZE axes (M203).
        def.add(&format!("machine_max_speed_{}", axis.name), T::Floats)
            .set_category("Machine limits")
            .set_min(0)
            .set_mode(ConfigOptionMode::Simple)
            .set_default_value(ConfigOption::floats(axis.max_feedrate.to_vec()));
        // Machine acceleration limits for the XYZE axes (M201).
        def.add(&format!("machine_max_acceleration_{}", axis.name), T::Floats)
            .set_category("Machine limits")
            .set_min(0)
            .set_mode(ConfigOptionMode::Simple)
            .set_default_value(ConfigOption::floats(axis.max_acceleration.to_vec()));
        // Machine jerk limits for the XYZE axes (M205).
        def.add(&format!("machine_max_jerk_{}", axis.name), T::Floats)
            .set_category("Machine limits")
            .set_min(0)
            .set_mode(ConfigOptionMode::Simple)
            .set_default_value(ConfigOption::floats(axis.max_jerk.to_vec()));
    }
}

/// Upstream `filament_extruder_override_keys`: the extruder retract options a
/// filament profile may override. Each becomes a *nullable* copy of the extruder
/// option of the same name minus the `filament_` prefix.
pub const FILAMENT_EXTRUDER_OVERRIDE_KEYS: &[&str] = &[
    // floats
    "filament_retraction_length",
    "filament_z_hop",
    "filament_z_hop_types",
    "filament_retract_lift_above",
    "filament_retract_lift_below",
    "filament_retract_lift_enforce",
    "filament_retraction_speed",
    "filament_deretraction_speed",
    "filament_retract_restart_extra",
    "filament_retraction_minimum_travel",
    // BBS: floats
    "filament_wipe_distance",
    // bools
    "filament_retract_when_changing_layer",
    "filament_wipe",
    // percents
    "filament_retract_before_wipe",
    "filament_long_retractions_when_cut",
    "filament_retraction_distances_when_cut",
];

/// Declare the retract values for the filament profile, overriding the printer's
/// extruder profile (the trailing loop of `init_fff_params()`).
fn init_filament_extruder_overrides(def: &mut ConfigDef) {
    for opt_key in FILAMENT_EXTRUDER_OVERRIDE_KEYS {
        const FILAMENT_PREFIX: &str = "filament_";
        let at = opt_key.find(FILAMENT_PREFIX).expect("filament_ prefix");
        let extruder_raw_key = &opt_key[at + FILAMENT_PREFIX.len()..];
        let src = def
            .get(extruder_raw_key)
            .unwrap_or_else(|| panic!("no extruder option `{extruder_raw_key}`"))
            .clone();
        // Upstream copies the source option's *non-nullable* default and re-wraps
        // its values in the matching `...Nullable` class; anything else asserts.
        let default_value = match &src.default_value {
            Some(ConfigOption::Floats { values, .. }) => ConfigOption::floats_nullable(values.clone()),
            Some(ConfigOption::Percents { values, .. }) => ConfigOption::percents_nullable(values.clone()),
            Some(ConfigOption::Bools { values, .. }) => ConfigOption::bools_nullable(values.clone()),
            Some(ConfigOption::Enums { values, keys, .. }) => ConfigOption::Enums {
                values: values.clone(),
                nullable: true,
                keys: *keys,
            },
            other => unreachable!("{opt_key}: unexpected default {other:?}"),
        };
        let d = def.add_nullable(opt_key, src.ty);
        d.enum_keys_map = src.enum_keys_map;
        d.enum_values = src.enum_values.clone();
        d.min = src.min;
        d.max = src.max;
        // BBS: the filament-level retract settings that stay visible in simple mode.
        d.mode = if matches!(
            *opt_key,
            "filament_retraction_length"
                | "filament_z_hop"
                | "filament_long_retractions_when_cut"
                | "filament_retraction_distances_when_cut"
        ) {
            ConfigOptionMode::Simple
        } else {
            ConfigOptionMode::Advanced
        };
        d.set_default_value(default_value);
    }
}
