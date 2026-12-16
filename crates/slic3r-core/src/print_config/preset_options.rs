//! The option-name lists of libslic3r/Preset.cpp and libslic3r/PresetBundle.cpp
//! (OrcaSlicer v2.3.2).
//!
//! `docs/PORT_PLAN.md` puts `Preset`/`PresetBundle` out of scope: the headless
//! path builds its configuration from JSON profiles and never touches a preset
//! collection, a vendor bundle or the wizard. These five arrays are the one part
//! of those two files it does reach, and leaving them out had a visible cost.
//!
//! # Why they are needed at all
//!
//! Upstream's G-code footer is `append_full_config(print.full_print_config())`,
//! and `full_print_config` is the `DynamicPrintConfig` that
//! `PresetBundle::full_fff_config()` assembled (PresetBundle.cpp:3039-3046):
//!
//! ```text
//! out.apply(FullPrintConfig::defaults());
//! out.apply(prints.get_edited_preset().config);
//! out.apply(filaments.default_preset().config);
//! out.apply(printers.get_edited_preset().config);
//! out.apply(project_config);
//! ```
//!
//! Every one of those preset configs is a `DynamicPrintConfig` built by
//! `PresetCollection::add_default_preset` as
//! `config.apply_only(FullPrintConfig::defaults(), <its option list>)`
//! (Preset.cpp:1198-1205), and `project_config` likewise as
//! `apply_only(FullPrintConfig::defaults(), s_project_options)`
//! (PresetBundle.cpp:307). `ConfigBase::apply_only` *creates* each listed key
//! from `PrintConfigDef` before it looks for it in the source
//! (Config.cpp:461-499), so a preset config carries every key in its own list
//! **even when `FullPrintConfig` has no such member**.
//!
//! So upstream's footer key set is
//!
//! ```text
//! FullPrintConfig::defaults().keys()
//!   u Preset::print_options() u Preset::filament_options() u Preset::printer_options()
//!   u s_project_options
//! ```
//!
//! and this port's was only the first line, because it seeded from
//! `FullPrintConfig::defaults()` alone. The 46 keys in the difference are keys
//! `PrintConfigDef` defines and no `PRINT_CONFIG_CLASS_DEFINE` declares --
//! `printer_agent`, `host_type`, `thumbnails_format`, `pellet_flow_coefficient`
//! and the rest -- which could therefore never appear in our footer whatever
//! the profile said. That was twelve of the sixteen rows
//! `tools/footer_parity.py` had left; all twelve are gone, and no new
//! difference appeared.
//!
//! `DynamicPrintConfig::full_fff_config` is where the four lists are applied,
//! and it carries one more piece of `PresetBundle`'s constructor with them:
//! "Set all the nullable values to nils" (PresetBundle.cpp:262-272). Without
//! that, five of the sixteen `filament_*` extruder overrides arrive non-nil --
//! their definition default is the *extruder* option's values, not a nil
//! (PrintConfig.cpp:6770-6775) -- and the footer then prints keys the oracle
//! omits, because `append_full_config` skips an option that `is_nil()`.
//!
//! # These are the lists the GUI uses, and the corpus was sliced by the GUI
//!
//! Worth knowing before changing any of this: OrcaSlicer has **two** config
//! assemblies, and they do not agree on the key set.
//!
//! * The GUI hands `Print::apply` `PresetBundle::full_config()`, i.e. the
//!   `full_fff_config()` above, whose keys are the union written out there.
//! * The CLI never builds a `PresetBundle`. `m_print_config` starts *empty*,
//!   accumulates whatever the `--load-settings` JSONs carry, and is then
//!   squared with a static `FullPrintConfig` by
//!   `fff_print_config.apply(m_print_config, true); m_print_config.apply(fff_print_config, true);`
//!   (OrcaSlicer.cpp:3524-3537). So the CLI's key set is
//!   *profile keys u FullPrintConfig members* -- the preset option lists do not
//!   enter into it.
//!
//! The 56 ground-truth files were produced by importing the
//! `.orca_printer` bundles into the OrcaSlicer GUI and slicing there (see
//! `tests/fixtures/accuracy_validation/build_orca_bundle.py`), which is why
//! their footers carry `host_type = octoprint`, `thumbnails_format = PNG` and
//! `pellet_flow_coefficient = 0.4157` -- values no profile in the fixtures
//! mentions. Matching them means following the GUI's assembly, which is what
//! this module exists for.
//!
//! # What is *not* here
//!
//! The SLA lists (`s_Preset_sla_*`) are skipped under AGENTS.md rule 5.
//! `PhysicalPrinter::printer_options()` is a print-host concept with no
//! headless meaning. Everything else in those two files -- preset collections,
//! inheritance resolution, vendor bundles, the wizard, dirty-option tracking --
//! stays out of scope.

use super::print_config_def;

/// `s_Preset_print_options` (Preset.cpp:890-959).
pub const PRESET_PRINT_OPTIONS: &[&str] = &[
    "layer_height",
    "initial_layer_print_height",
    "wall_loops",
    "alternate_extra_wall",
    "slice_closing_radius",
    "spiral_mode",
    "spiral_mode_smooth",
    "spiral_mode_max_xy_smoothing",
    "spiral_starting_flow_ratio",
    "spiral_finishing_flow_ratio",
    "slicing_mode",
    "top_shell_layers",
    "top_shell_thickness",
    "top_surface_density",
    "bottom_surface_density",
    "bottom_shell_layers",
    "bottom_shell_thickness",
    "extra_perimeters_on_overhangs",
    "ensure_vertical_shell_thickness",
    "reduce_crossing_wall",
    "detect_thin_wall",
    "detect_overhang_wall",
    "overhang_reverse",
    "overhang_reverse_threshold",
    "overhang_reverse_internal_only",
    "wall_direction",
    "seam_position",
    "staggered_inner_seams",
    "wall_sequence",
    "is_infill_first",
    "sparse_infill_density",
    "fill_multiline",
    "sparse_infill_pattern",
    "lateral_lattice_angle_1",
    "lateral_lattice_angle_2",
    "infill_overhang_angle",
    "top_surface_pattern",
    "bottom_surface_pattern",
    "infill_direction",
    "solid_infill_direction",
    "counterbore_hole_bridging",
    "infill_shift_step",
    "sparse_infill_rotate_template",
    "solid_infill_rotate_template",
    "symmetric_infill_y_axis",
    "skeleton_infill_density",
    "infill_lock_depth",
    "skin_infill_depth",
    "skin_infill_density",
    "align_infill_direction_to_model",
    "extra_solid_infills",
    "minimum_sparse_infill_area",
    "reduce_infill_retraction",
    "internal_solid_infill_pattern",
    "gap_fill_target",
    "ironing_type",
    "ironing_pattern",
    "ironing_flow",
    "ironing_speed",
    "ironing_spacing",
    "ironing_angle",
    "ironing_angle_fixed",
    "ironing_inset",
    "support_ironing",
    "support_ironing_pattern",
    "support_ironing_flow",
    "support_ironing_spacing",
    "max_travel_detour_distance",
    "fuzzy_skin",
    "fuzzy_skin_thickness",
    "fuzzy_skin_point_distance",
    "fuzzy_skin_first_layer",
    "fuzzy_skin_noise_type",
    "fuzzy_skin_mode",
    "fuzzy_skin_scale",
    "fuzzy_skin_octaves",
    "fuzzy_skin_persistence",
    "max_volumetric_extrusion_rate_slope",
    "max_volumetric_extrusion_rate_slope_segment_length",
    "extrusion_rate_smoothing_external_perimeter_only",
    "inner_wall_speed",
    "outer_wall_speed",
    "sparse_infill_speed",
    "internal_solid_infill_speed",
    "top_surface_speed",
    "support_speed",
    "support_object_xy_distance",
    "support_object_first_layer_gap",
    "support_interface_speed",
    "bridge_speed",
    "internal_bridge_speed",
    "gap_infill_speed",
    "travel_speed",
    "travel_speed_z",
    "initial_layer_speed",
    "outer_wall_acceleration",
    "initial_layer_acceleration",
    "top_surface_acceleration",
    "default_acceleration",
    "skirt_type",
    "skirt_loops",
    "skirt_speed",
    "min_skirt_length",
    "skirt_distance",
    "skirt_start_angle",
    "skirt_height",
    "single_loop_draft_shield",
    "draft_shield",
    "brim_width",
    "brim_object_gap",
    "brim_use_efc_outline",
    "brim_type",
    "brim_ears_max_angle",
    "brim_ears_detection_length",
    "enable_support",
    "support_type",
    "support_threshold_angle",
    "support_threshold_overlap",
    "enforce_support_layers",
    "raft_layers",
    "raft_first_layer_density",
    "raft_first_layer_expansion",
    "raft_contact_distance",
    "raft_expansion",
    "support_base_pattern",
    "support_base_pattern_spacing",
    "support_expansion",
    "support_style",
    "print_extruder_id",
    "print_extruder_variant",
    "independent_support_layer_height",
    "support_angle",
    "support_interface_top_layers",
    "support_interface_bottom_layers",
    "support_interface_pattern",
    "support_interface_spacing",
    "support_interface_loop_pattern",
    "support_top_z_distance",
    "support_on_build_plate_only",
    "support_critical_regions_only",
    "bridge_no_support",
    "thick_bridges",
    "thick_internal_bridges",
    "dont_filter_internal_bridges",
    "enable_extra_bridge_layer",
    "max_bridge_length",
    "print_sequence",
    "print_order",
    "support_remove_small_overhang",
    "filename_format",
    "wall_filament",
    "support_bottom_z_distance",
    "sparse_infill_filament",
    "solid_infill_filament",
    "support_filament",
    "support_interface_filament",
    "support_interface_not_for_body",
    "ooze_prevention",
    "standby_temperature_delta",
    "preheat_time",
    "preheat_steps",
    "interface_shells",
    "line_width",
    "initial_layer_line_width",
    "inner_wall_line_width",
    "outer_wall_line_width",
    "sparse_infill_line_width",
    "internal_solid_infill_line_width",
    "skin_infill_line_width",
    "skeleton_infill_line_width",
    "top_surface_line_width",
    "support_line_width",
    "infill_wall_overlap",
    "top_bottom_infill_wall_overlap",
    "bridge_flow",
    "internal_bridge_flow",
    "elefant_foot_compensation",
    "elefant_foot_compensation_layers",
    "xy_contour_compensation",
    "xy_hole_compensation",
    "resolution",
    "enable_prime_tower",
    "prime_tower_enable_framework",
    "prime_tower_width",
    "prime_tower_brim_width",
    "prime_tower_skip_points",
    "prime_volume",
    "prime_tower_infill_gap",
    "prime_tower_flat_ironing",
    "enable_tower_interface_features",
    "enable_tower_interface_cooldown_during_tower",
    "wipe_tower_no_sparse_layers",
    "compatible_printers",
    "compatible_printers_condition",
    "inherits",
    "flush_into_infill",
    "flush_into_objects",
    "flush_into_support",
    "tree_support_branch_angle",
    "tree_support_angle_slow",
    "tree_support_wall_count",
    "tree_support_top_rate",
    "tree_support_branch_distance",
    "tree_support_tip_diameter",
    "tree_support_branch_diameter",
    "tree_support_branch_diameter_angle",
    "detect_narrow_internal_solid_infill",
    "gcode_add_line_number",
    "enable_arc_fitting",
    "precise_z_height",
    "infill_combination",
    "infill_combination_max_layer_height",
    "support_bottom_interface_spacing",
    "enable_overhang_speed",
    "slowdown_for_curled_perimeters",
    "overhang_1_4_speed",
    "overhang_2_4_speed",
    "overhang_3_4_speed",
    "overhang_4_4_speed",
    "initial_layer_infill_speed",
    "only_one_wall_top",
    "timelapse_type",
    "wall_generator",
    "wall_transition_length",
    "wall_transition_filter_deviation",
    "wall_transition_angle",
    "wall_distribution_count",
    "min_feature_size",
    "min_bead_width",
    "post_process",
    "min_length_factor",
    "small_perimeter_speed",
    "small_perimeter_threshold",
    "bridge_angle",
    "internal_bridge_angle",
    "filter_out_gap_fill",
    "travel_acceleration",
    "inner_wall_acceleration",
    "min_width_top_surface",
    "default_jerk",
    "outer_wall_jerk",
    "inner_wall_jerk",
    "infill_jerk",
    "top_surface_jerk",
    "initial_layer_jerk",
    "travel_jerk",
    "default_junction_deviation",
    "top_solid_infill_flow_ratio",
    "bottom_solid_infill_flow_ratio",
    "only_one_wall_first_layer",
    "print_flow_ratio",
    "seam_gap",
    "set_other_flow_ratios",
    "first_layer_flow_ratio",
    "outer_wall_flow_ratio",
    "inner_wall_flow_ratio",
    "overhang_flow_ratio",
    "sparse_infill_flow_ratio",
    "internal_solid_infill_flow_ratio",
    "gap_fill_flow_ratio",
    "support_flow_ratio",
    "support_interface_flow_ratio",
    "role_based_wipe_speed",
    "wipe_speed",
    "accel_to_decel_enable",
    "accel_to_decel_factor",
    "wipe_on_loops",
    "wipe_before_external_loop",
    "bridge_density",
    "internal_bridge_density",
    "precise_outer_wall",
    "bridge_acceleration",
    "sparse_infill_acceleration",
    "internal_solid_infill_acceleration",
    "tree_support_auto_brim",
    "tree_support_brim_width",
    "gcode_comments",
    "gcode_label_objects",
    "initial_layer_travel_speed",
    "exclude_object",
    "slow_down_layers",
    "infill_anchor",
    "infill_anchor_max",
    "initial_layer_min_bead_width",
    "make_overhang_printable",
    "make_overhang_printable_angle",
    "make_overhang_printable_hole_size",
    "notes",
    "wipe_tower_cone_angle",
    "wipe_tower_extra_spacing",
    "wipe_tower_max_purge_speed",
    "wipe_tower_wall_type",
    "wipe_tower_extra_rib_length",
    "wipe_tower_rib_width",
    "wipe_tower_fillet_wall",
    "wipe_tower_filament",
    "wiping_volumes_extruders",
    "wipe_tower_bridging",
    "wipe_tower_extra_flow",
    "single_extruder_multi_material_priming",
    "wipe_tower_rotation_angle",
    "tree_support_branch_distance_organic",
    "tree_support_branch_diameter_organic",
    "tree_support_branch_angle_organic",
    "hole_to_polyhole",
    "hole_to_polyhole_threshold",
    "hole_to_polyhole_twisted",
    "mmu_segmented_region_max_width",
    "mmu_segmented_region_interlocking_depth",
    "small_area_infill_flow_compensation",
    "small_area_infill_flow_compensation_model",
    "enable_wrapping_detection",
    "seam_slope_type",
    "seam_slope_conditional",
    "scarf_angle_threshold",
    "scarf_joint_speed",
    "scarf_joint_flow_ratio",
    "seam_slope_start_height",
    "seam_slope_entire_loop",
    "seam_slope_min_length",
    "seam_slope_steps",
    "seam_slope_inner_walls",
    "scarf_overhang_threshold",
    "interlocking_beam",
    "interlocking_orientation",
    "interlocking_beam_layer_count",
    "interlocking_depth",
    "interlocking_boundary_avoidance",
    "interlocking_beam_width",
    "calib_flowrate_topinfill_special_order",
];

/// `s_Preset_filament_options` (Preset.cpp:960-999).
pub const PRESET_FILAMENT_OPTIONS: &[&str] = &[
    "default_filament_colour",
    "required_nozzle_HRC",
    "filament_diameter",
    "pellet_flow_coefficient",
    "volumetric_speed_coefficients",
    "filament_type",
    "filament_soluble",
    "filament_is_support",
    "filament_printable",
    "filament_max_volumetric_speed",
    "filament_adaptive_volumetric_speed",
    "filament_flow_ratio",
    "filament_density",
    "filament_adhesiveness_category",
    "filament_cost",
    "filament_minimal_purge_on_wipe_tower",
    "filament_tower_interface_pre_extrusion_dist",
    "filament_tower_interface_pre_extrusion_length",
    "filament_tower_ironing_area",
    "filament_tower_interface_purge_volume",
    "filament_tower_interface_print_temp",
    "nozzle_temperature",
    "nozzle_temperature_initial_layer",
    "cool_plate_temp",
    "textured_cool_plate_temp",
    "eng_plate_temp",
    "hot_plate_temp",
    "textured_plate_temp",
    "cool_plate_temp_initial_layer",
    "textured_cool_plate_temp_initial_layer",
    "eng_plate_temp_initial_layer",
    "hot_plate_temp_initial_layer",
    "textured_plate_temp_initial_layer",
    "supertack_plate_temp_initial_layer",
    "supertack_plate_temp",
    "temperature_vitrification",
    "reduce_fan_stop_start_freq",
    "dont_slow_down_outer_wall",
    "slow_down_for_layer_cooling",
    "fan_min_speed",
    "fan_max_speed",
    "enable_overhang_bridge_fan",
    "overhang_fan_speed",
    "overhang_fan_threshold",
    "close_fan_the_first_x_layers",
    "full_fan_speed_layer",
    "fan_cooling_layer_time",
    "slow_down_layer_time",
    "slow_down_min_speed",
    "filament_start_gcode",
    "filament_end_gcode",
    "activate_air_filtration",
    "during_print_exhaust_fan_speed",
    "complete_print_exhaust_fan_speed",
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
    "filament_retract_when_changing_layer",
    "filament_wipe",
    "filament_retract_before_wipe",
    "filament_vendor",
    "compatible_prints",
    "compatible_prints_condition",
    "compatible_printers",
    "compatible_printers_condition",
    "inherits",
    "filament_wipe_distance",
    "additional_cooling_fan_speed",
    "nozzle_temperature_range_low",
    "nozzle_temperature_range_high",
    "filament_extruder_variant",
    "enable_pressure_advance",
    "pressure_advance",
    "adaptive_pressure_advance",
    "adaptive_pressure_advance_model",
    "adaptive_pressure_advance_overhangs",
    "adaptive_pressure_advance_bridges",
    "chamber_temperature",
    "filament_shrink",
    "filament_shrinkage_compensation_z",
    "support_material_interface_fan_speed",
    "internal_bridge_fan_speed",
    "filament_notes",
    "ironing_fan_speed",
    "filament_ironing_flow",
    "filament_ironing_spacing",
    "filament_ironing_inset",
    "filament_ironing_speed",
    "filament_loading_speed",
    "filament_loading_speed_start",
    "filament_unloading_speed",
    "filament_unloading_speed_start",
    "filament_toolchange_delay",
    "filament_cooling_moves",
    "filament_stamping_loading_speed",
    "filament_stamping_distance",
    "filament_cooling_initial_speed",
    "filament_cooling_final_speed",
    "filament_ramming_parameters",
    "filament_multitool_ramming",
    "filament_multitool_ramming_volume",
    "filament_multitool_ramming_flow",
    "activate_chamber_temp_control",
    "filament_long_retractions_when_cut",
    "filament_retraction_distances_when_cut",
    "idle_temperature",
    "filament_change_length",
    "filament_flush_volumetric_speed",
    "filament_flush_temp",
    "long_retractions_when_ec",
    "retraction_distances_when_ec",
];

/// `s_Preset_machine_limits_options` (Preset.cpp:1000-1010).
pub const PRESET_MACHINE_LIMITS_OPTIONS: &[&str] = &[
    "machine_max_acceleration_extruding",
    "machine_max_acceleration_retracting",
    "machine_max_acceleration_travel",
    "machine_max_acceleration_x",
    "machine_max_acceleration_y",
    "machine_max_acceleration_z",
    "machine_max_acceleration_e",
    "machine_max_speed_x",
    "machine_max_speed_y",
    "machine_max_speed_z",
    "machine_max_speed_e",
    "machine_min_extruding_rate",
    "machine_min_travel_rate",
    "machine_max_jerk_x",
    "machine_max_jerk_y",
    "machine_max_jerk_z",
    "machine_max_jerk_e",
    "machine_max_junction_deviation",
    "resonance_avoidance",
    "min_resonance_avoidance_speed",
    "max_resonance_avoidance_speed",
];

/// `s_Preset_printer_options` (Preset.cpp:1011-1036), **without** the two lists
/// `Preset::printer_options()` appends. Use [`preset_printer_options`].
pub const PRESET_PRINTER_OPTIONS_BASE: &[&str] = &[
    "printer_technology",
    "printable_area",
    "extruder_printable_area",
    "bed_exclude_area",
    "bed_custom_texture",
    "bed_custom_model",
    "gcode_flavor",
    "fan_kickstart",
    "fan_speedup_time",
    "fan_speedup_overhangs",
    "single_extruder_multi_material",
    "manual_filament_change",
    "file_start_gcode",
    "machine_start_gcode",
    "machine_end_gcode",
    "before_layer_change_gcode",
    "printing_by_object_gcode",
    "layer_change_gcode",
    "time_lapse_gcode",
    "wrapping_detection_gcode",
    "change_filament_gcode",
    "change_extrusion_role_gcode",
    "printer_model",
    "printer_variant",
    "printer_extruder_id",
    "printer_extruder_variant",
    "extruder_variant_list",
    "default_nozzle_volume_type",
    "printable_height",
    "extruder_printable_height",
    "extruder_clearance_radius",
    "extruder_clearance_height_to_lid",
    "extruder_clearance_height_to_rod",
    "nozzle_height",
    "master_extruder_id",
    "default_print_profile",
    "inherits",
    "silent_mode",
    "scan_first_layer",
    "enable_power_loss_recovery",
    "wrapping_detection_layers",
    "wrapping_exclude_area",
    "machine_load_filament_time",
    "machine_unload_filament_time",
    "machine_tool_change_time",
    "time_cost",
    "machine_pause_gcode",
    "template_custom_gcode",
    "nozzle_type",
    "nozzle_hrc",
    "auxiliary_fan",
    "nozzle_volume",
    "upward_compatible_machine",
    "z_hop_types",
    "travel_slope",
    "retract_lift_enforce",
    "support_chamber_temp_control",
    "support_air_filtration",
    "printer_structure",
    "best_object_pos",
    "head_wrap_detect_zone",
    "host_type",
    "print_host",
    "printhost_apikey",
    "bbl_use_printhost",
    "printer_agent",
    "print_host_webui",
    "printhost_cafile",
    "printhost_port",
    "printhost_authorization_type",
    "printhost_user",
    "printhost_password",
    "printhost_ssl_ignore_revoke",
    "thumbnails",
    "thumbnails_format",
    "use_relative_e_distances",
    "extruder_type",
    "use_firmware_retraction",
    "printer_notes",
    "grab_length",
    "support_object_skip_flush",
    "physical_extruder_map",
    "cooling_tube_retraction",
    "cooling_tube_length",
    "high_current_on_filament_swap",
    "parking_pos_retraction",
    "extra_loading_move",
    "wipe_tower_type",
    "purge_in_prime_tower",
    "enable_filament_ramming",
    "z_offset",
    "disable_m73",
    "preferred_orientation",
    "emit_machine_limits_to_gcode",
    "pellet_modded_printer",
    "support_multi_bed_types",
    "default_bed_type",
    "bed_mesh_min",
    "bed_mesh_max",
    "bed_mesh_probe_distance",
    "adaptive_bed_mesh_margin",
    "enable_long_retraction_when_cut",
    "long_retractions_when_cut",
    "retraction_distances_when_cut",
    "bed_temperature_formula",
    "nozzle_flush_dataset",
];

/// `s_project_options` (PresetBundle.cpp:37-52).
pub const PROJECT_OPTIONS: &[&str] = &[
    "flush_volumes_vector",
    "flush_volumes_matrix",
    "filament_colour",
    "filament_colour_type",
    "filament_multi_colour",
    "wipe_tower_x",
    "wipe_tower_y",
    "wipe_tower_rotation_angle",
    "curr_bed_type",
    "flush_multiplier",
    "nozzle_volume_type",
    "filament_map_mode",
    "filament_map",
];

/// `Preset::printer_options()` (Preset.cpp:1135-1144): the base list, then
/// `s_Preset_machine_limits_options`, then
/// `Preset::nozzle_options()` = `print_config_def.extruder_option_keys()`.
///
/// Duplicates are left in, as upstream's `append` leaves them in: the result is
/// only ever used as a key list to iterate.
pub fn preset_printer_options() -> Vec<String> {
    let mut out: Vec<String> = PRESET_PRINTER_OPTIONS_BASE
        .iter()
        .map(|s| s.to_string())
        .collect();
    out.extend(PRESET_MACHINE_LIMITS_OPTIONS.iter().map(|s| s.to_string()));
    out.extend(print_config_def().extruder_option_keys().iter().cloned());
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every name in every list has to be a key `PrintConfigDef` defines.
    /// Upstream's `apply_only` would silently skip one that is not (its
    /// `this->option(opt_key, true)` returns null and `ignore_nonexistent` is
    /// true at both call sites), so a typo here would cost a footer key and no
    /// error.
    #[test]
    fn every_listed_option_is_defined() {
        let def = print_config_def();
        for (name, list) in [
            ("print", PRESET_PRINT_OPTIONS.to_vec()),
            ("filament", PRESET_FILAMENT_OPTIONS.to_vec()),
            ("machine_limits", PRESET_MACHINE_LIMITS_OPTIONS.to_vec()),
            ("printer_base", PRESET_PRINTER_OPTIONS_BASE.to_vec()),
            ("project", PROJECT_OPTIONS.to_vec()),
        ] {
            for key in list {
                assert!(def.has(key), "{name}: {key} is not a PrintConfigDef key");
            }
        }
        for key in preset_printer_options() {
            assert!(
                def.has(&key),
                "printer_options: {key} is not a PrintConfigDef key"
            );
        }
    }

    /// The lists are long enough that a dropped line would not be obvious, and
    /// `every_listed_option_is_defined` cannot see a *missing* name. These
    /// counts are the upstream array lengths at v2.3.2.
    #[test]
    fn the_lists_are_the_length_upstream_declares() {
        assert_eq!(PRESET_PRINT_OPTIONS.len(), 330);
        assert_eq!(PRESET_FILAMENT_OPTIONS.len(), 118);
        assert_eq!(PRESET_MACHINE_LIMITS_OPTIONS.len(), 21);
        assert_eq!(PRESET_PRINTER_OPTIONS_BASE.len(), 106);
        assert_eq!(PROJECT_OPTIONS.len(), 13);
    }

    /// `Preset::printer_options()` is the concatenation of three lists, and the
    /// third is derived, so pin that it is actually appended.
    #[test]
    fn printer_options_appends_machine_limits_and_the_nozzle_options() {
        let all = preset_printer_options();
        assert!(all.iter().any(|k| k == "printer_technology"), "base");
        assert!(
            all.iter().any(|k| k == "machine_max_junction_deviation"),
            "machine limits"
        );
        // `nozzle_options()` is `extruder_option_keys()`; `extruder_offset` is
        // in that list and in neither of the other two.
        assert!(all.iter().any(|k| k == "extruder_offset"), "nozzle options");
        assert!(!PRESET_PRINTER_OPTIONS_BASE.contains(&"extruder_offset"));
        assert!(!PRESET_MACHINE_LIMITS_OPTIONS.contains(&"extruder_offset"));
    }
}
