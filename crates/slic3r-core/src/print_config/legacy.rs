//! Port of `PrintConfigDef::handle_legacy()` and
//! `PrintConfigDef::handle_legacy_composite()` from libslic3r/PrintConfig.cpp
//! (OrcaSlicer v2.3.2): the key renames and value migrations applied while a
//! profile is read, and the whole-document conversions applied afterwards.

use std::collections::BTreeSet;

use crate::config::ConfigOption;

use super::dynamic::{ConfigBase, DynamicPrintConfig};
use super::print_config_def;

/// `SplitStringAndRemoveDuplicateElement()`: split on `separator`, dropping
/// duplicates. The upstream loop appends the separator to the input first, so a
/// trailing separator does not produce an extra empty element, but a leading or
/// doubled separator does produce an empty one.
fn split_string_and_remove_duplicate_element(str: &str, separator: &str) -> BTreeSet<String> {
    let mut result = BTreeSet::new();
    if str.is_empty() {
        return result;
    }
    let strs = format!("{str}{separator}");
    let mut i = 0usize;
    let bytes = strs.len();
    while i < bytes {
        match strs[i..].find(separator) {
            Some(rel) => {
                let pos = i + rel;
                result.insert(strs[i..pos].to_string());
                i = pos + separator.len();
            }
            None => break,
        }
    }
    result
}

/// `ReplaceString()`.
fn replace_string(resource_str: &mut String, old_str: &str, new_str: &str) {
    if old_str.is_empty() {
        return;
    }
    *resource_str = resource_str.replace(old_str, new_str);
}

/// The obsolete configuration keys `handle_legacy()` silently drops.
const IGNORE: &[&str] = &[
    "acceleration",
    "scale",
    "rotate",
    "duplicate",
    "duplicate_grid",
    "bed_size",
    "print_center",
    "g0",
    "wipe_tower_per_color_wipe",
    "support_sharp_tails",
    "support_remove_small_overhangs",
    "support_with_sheath",
    "tree_support_collision_resolution",
    "tree_support_with_infill",
    "max_volumetric_speed",
    "max_print_speed",
    "support_closing_radius",
    "remove_freq_sweep",
    "remove_bed_leveling",
    "remove_extrusion_calibration",
    "support_transition_line_width",
    "support_transition_speed",
    "bed_temperature",
    "bed_temperature_initial_layer",
    "can_switch_nozzle_type",
    "can_add_auxiliary_fan",
    "extra_flush_volume",
    "spaghetti_detector",
    "adaptive_layer_height",
    "z_hop_type",
    "z_lift_type",
    "bed_temperature_difference",
    "long_retraction_when_cut",
    "retraction_distance_when_cut",
    "internal_bridge_support_thickness",
    "top_area_threshold",
    "reduce_wall_solid_infill",
    "filament_load_time",
    "filament_unload_time",
    "smooth_coefficient",
    "overhang_totally_speed",
    "silent_mode",
    "overhang_speed_classic",
    "filament_prime_volume",
];

/// `PrintConfigDef::handle_legacy(opt_key, value)`. Both are modified in place;
/// an empty `opt_key` on return means "drop this key".
pub fn handle_legacy(opt_key: &mut String, value: &mut String) {
    // BBS: handle legacy options
    if opt_key == "enable_wipe_tower" {
        *opt_key = "enable_prime_tower".into();
    } else if opt_key == "wipe_tower_width" {
        *opt_key = "prime_tower_width".into();
    } else if opt_key == "wiping_volume" {
        *opt_key = "prime_volume".into();
    } else if opt_key == "wipe_tower_brim_width" {
        *opt_key = "prime_tower_brim_width".into();
    } else if opt_key == "tool_change_gcode" {
        *opt_key = "change_filament_gcode".into();
    } else if opt_key == "bridge_fan_speed" {
        *opt_key = "overhang_fan_speed".into();
    } else if opt_key == "infill_extruder" {
        *opt_key = "sparse_infill_filament".into();
    } else if opt_key == "solid_infill_extruder" {
        *opt_key = "solid_infill_filament".into();
    } else if opt_key == "perimeter_extruder" {
        *opt_key = "wall_filament".into();
    } else if opt_key == "wipe_tower_extruder" {
        *opt_key = "wipe_tower_filament".into();
    } else if opt_key == "support_material_extruder" {
        *opt_key = "support_filament".into();
    } else if opt_key == "support_material_interface_extruder" {
        *opt_key = "support_interface_filament".into();
    } else if opt_key == "support_material_angle" {
        *opt_key = "support_angle".into();
    } else if opt_key == "support_material_enforce_layers" {
        *opt_key = "enforce_support_layers".into();
    } else if matches!(
        opt_key.as_str(),
        "initial_layer_print_height"
            | "initial_layer_speed"
            | "internal_solid_infill_speed"
            | "top_surface_speed"
            | "support_interface_speed"
            | "outer_wall_speed"
            | "support_object_xy_distance"
    ) && value.contains('%')
    {
        // BBS: this is an old profile in which the value was expressed as a
        // percentage, but these key/values must now be absolute. Reset to the
        // default value by erasing the key, to avoid a parsing error.
        opt_key.clear();
    } else if opt_key == "inherits_cummulative" {
        *opt_key = "inherits_group".into();
    } else if opt_key == "compatible_printers_condition_cummulative" {
        *opt_key = "compatible_machine_expression_group".into();
    } else if opt_key == "compatible_prints_condition_cummulative" {
        *opt_key = "compatible_process_expression_group".into();
    } else if opt_key == "cooling" {
        *opt_key = "slow_down_for_layer_cooling".into();
    } else if opt_key == "timelapse_no_toolhead" {
        *opt_key = "timelapse_type".into();
    } else if opt_key == "timelapse_type" && value == "2" {
        // In the old files "0" was None and "2" Traditional; in the new files "0"
        // is Traditional, so "2" is erased.
        *value = "0".into();
    } else if opt_key == "support_type" && value == "normal" {
        *value = "normal(manual)".into();
    } else if opt_key == "support_type" && value == "tree" {
        *value = "tree(manual)".into();
    } else if opt_key == "support_type" && value == "hybrid(auto)" {
        *value = "tree(auto)".into();
    } else if opt_key == "support_base_pattern" && value == "none" {
        *value = "hollow".into();
    } else if opt_key == "different_settings_to_system" {
        let copy_value: String = value.chars().filter(|c| *c != '"').collect();
        let split_keys = split_string_and_remove_duplicate_element(&copy_value, ";");
        for split_key in split_keys {
            let mut copy_key = split_key.clone();
            let mut copy_value = String::new();
            handle_legacy(&mut copy_key, &mut copy_value);
            if copy_key != split_key {
                replace_string(value, &split_key, &copy_key);
            }
        }
    } else if opt_key == "overhang_fan_threshold" && value == "5%" {
        *value = "10%".into();
    } else if opt_key == "wall_infill_order" {
        if value == "inner wall/outer wall/infill" || value == "infill/inner wall/outer wall" {
            *opt_key = "wall_sequence".into();
            *value = "inner wall/outer wall".into();
        } else if value == "outer wall/inner wall/infill" || value == "infill/outer wall/inner wall" {
            *opt_key = "wall_sequence".into();
            *value = "outer wall/inner wall".into();
        } else if value == "inner-outer-inner wall/infill" {
            *opt_key = "wall_sequence".into();
            *value = "inner-outer-inner wall".into();
        } else {
            *opt_key = "wall_sequence".into();
        }
    } else if matches!(
        opt_key.as_str(),
        "nozzle_volume_type"
            | "default_nozzle_volume_type"
            | "printer_extruder_variant"
            | "print_extruder_variant"
            | "filament_extruder_variant"
            | "extruder_variant_list"
    ) {
        replace_string(value, "Normal", "Standard");
        replace_string(value, "Big Traffic", "High Flow");
    } else if opt_key == "extruder_type" {
        replace_string(value, "DirectDrive", "Direct Drive");
    } else if opt_key == "enable_power_loss_recovery" {
        // `5c547ea4a` / `7c91459c3` turned the bool into a three-state enum.
        // A profile written before that carries `0`/`1`; `boost::iequals`
        // also accepts `true`/`false` in any case, and anything else is left
        // alone so an already-migrated value passes through.
        if value == "1" || value.eq_ignore_ascii_case("true") {
            *value = "enable".into();
        } else if value == "0" || value.eq_ignore_ascii_case("false") {
            *value = "disable".into();
        }
    } else if opt_key == "ensure_vertical_shell_thickness" {
        if value == "1" {
            *value = "ensure_all".into();
        } else if value == "0" {
            *value = "ensure_moderate".into();
        }
    } else if opt_key == "rotate_solid_infill_direction" {
        *opt_key = "solid_infill_rotate_template".into();
        if value == "1" {
            *value = "0,90".into();
        } else if value == "0" {
            *value = "0".into();
        }
    } else if opt_key == "sparse_infill_anchor" {
        *opt_key = "infill_anchor".into();
    } else if opt_key == "sparse_infill_anchor_max" {
        *opt_key = "infill_anchor_max".into();
    } else if opt_key == "chamber_temperatures" {
        *opt_key = "chamber_temperature".into();
    } else if opt_key == "thumbnail_size" {
        *opt_key = "thumbnails".into();
    } else if opt_key == "top_one_wall_type" && value != "none" {
        *opt_key = "only_one_wall_top".into();
        *value = "1".into();
    } else if opt_key == "initial_layer_flow_ratio" {
        *opt_key = "bottom_solid_infill_flow_ratio".into();
    } else if opt_key == "ironing_direction" {
        *opt_key = "ironing_angle".into();
    } else if opt_key == "ironing_angle" && value.starts_with('-') {
        *value = "0".into();
    } else if opt_key == "counterbole_hole_bridging" {
        *opt_key = "counterbore_hole_bridging".into();
    } else if opt_key == "draft_shield" && value == "limited" {
        *value = "disabled".into();
    } else if matches!(
        opt_key.as_str(),
        "sparse_infill_pattern"
            | "top_surface_pattern"
            | "bottom_surface_pattern"
            | "internal_solid_infill_pattern"
            | "ironing_pattern"
            | "support_ironing_pattern"
    ) && value == "zig-zag"
    {
        *value = "rectilinear".into();
    } else if opt_key == "filament_map_mode" {
        if value == "Auto" {
            *value = "Auto For Flush".into();
        }
    } else if opt_key == "filament_type" {
        let mut type_list: Vec<String> = Vec::new();
        let mut rebuild_value = false;
        for token in getline_split(value, ';') {
            let mut token = token.to_string();
            if token.len() >= 2 && token.starts_with('"') && token.ends_with('"') {
                token = token[1..token.len() - 1].to_string();
            }
            if token == "ASA-Aero" {
                token = "ASA-AERO".to_string();
                rebuild_value = true;
            }
            type_list.push(token);
        }
        if rebuild_value {
            value.clear();
            for (idx, t) in type_list.iter().enumerate() {
                if idx != 0 {
                    value.push(';');
                }
                value.push('"');
                value.push_str(t);
                value.push('"');
            }
        }
    }
    // Orca: rename the wipe tower rib related options.
    else if opt_key == "prime_tower_rib_wall" {
        if value == "1" {
            *opt_key = "wipe_tower_wall_type".into();
            *value = "rib".into();
        } else {
            opt_key.clear();
        }
    } else if opt_key == "prime_tower_extra_rib_length" {
        *opt_key = "wipe_tower_extra_rib_length".into();
    } else if opt_key == "prime_tower_rib_width" {
        *opt_key = "wipe_tower_rib_width".into();
    } else if opt_key == "prime_tower_fillet_wall" {
        *opt_key = "wipe_tower_fillet_wall".into();
    } else if opt_key == "extruder_clearance_max_radius" {
        *opt_key = "extruder_clearance_radius".into();
    } else if opt_key == "machine_switch_extruder_time" {
        *opt_key = "machine_tool_change_time".into();
    }

    if IGNORE.contains(&opt_key.as_str()) {
        opt_key.clear();
        return;
    }

    if !print_config_def().has(opt_key) {
        opt_key.clear();
    }
}

/// `std::getline(ss, token, sep)` semantics.
fn getline_split(s: &str, sep: char) -> Vec<&str> {
    if s.is_empty() {
        return Vec::new();
    }
    let mut out: Vec<&str> = s.split(sep).collect();
    if s.ends_with(sep) {
        out.pop();
    }
    out
}

/// `PrintConfigDef::handle_legacy_composite(config)`: conversions that need the
/// whole document, run once the config has been loaded.
pub fn handle_legacy_composite(config: &mut DynamicPrintConfig) {
    // The `thumbnails` / `thumbnails_format` merge needs `GCodeThumbnails`, which
    // is a GUI-side helper; only the second conversion is reachable headless.
    // not ported: thumbnails list normalization (GCode/Thumbnails.hpp is GUI-only)

    if config.has("wiping_volumes_matrix") && !config.has("wiping_volumes_use_custom_matrix") {
        // Some pre-2.7.3 config, where wiping_volumes_matrix was always used.
        // 2.7.3 introduced an option to use defaults derived from the config; if the
        // matrix holds only default values, switch to the default behaviour. The
        // defaults were zeros on the diagonal and 140 everywhere else.
        let matrix: Vec<f64> = match config.option("wiping_volumes_matrix") {
            Some(ConfigOption::Floats { values, .. }) => values.clone(),
            _ => Vec::new(),
        };
        let num_of_extruders = ((matrix.len() as f64).sqrt() + 0.5) as usize;
        let mut i: i64 = -1;
        let mut custom = false;
        for (j, v) in matrix.iter().enumerate() {
            if num_of_extruders > 0 && j % num_of_extruders == 0 {
                i += 1;
            }
            if num_of_extruders > 0 && i != (j % num_of_extruders) as i64 && !is_approx(*v, 140.) {
                custom = true;
                break;
            }
        }
        config.set_key_value("wiping_volumes_use_custom_matrix", ConfigOption::Bool(custom));
    }
}

/// `is_approx(a, b)` with libslic3r's default `EPSILON` precision.
fn is_approx(a: f64, b: f64) -> bool {
    crate::libslic3r::is_approx_f64(a, b, crate::libslic3r::EPSILON)
}
