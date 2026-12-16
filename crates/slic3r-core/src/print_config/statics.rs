//! Port of the `StaticPrintConfig` classes of libslic3r/PrintConfig.hpp and of the
//! free `validate(FullPrintConfig)` of PrintConfig.cpp (OrcaSlicer v2.3.2).
//!
//! Upstream declares each class with the `PRINT_CONFIG_CLASS_DEFINE` macro over a
//! `((ConfigOptionXxx, key))` sequence, and a static cache turns those members
//! into a key -> option map at start-up (`StaticCache::finalize()`); the class's
//! `keys()` is the intersection of its member names with `print_config_def`, in
//! the definition map's (lexicographic) order, and each key is initialized from
//! the definition's default value.
//!
//! The port keeps one storage type, [`StaticPrintConfig`], parametrized by the
//! [`StaticConfigClass`] whose member list it carries, and wraps it in one newtype
//! per upstream class. Every member is declared exactly once, with its upstream
//! option type, in the `*_MEMBERS` tables and the matching typed accessor below.
//!
//! Divergence worth knowing: upstream a member access on the wrong class is a
//! compile error; here every accessor is available on every class and reading a
//! key outside the class's own key set yields the option table's default value.
//!
//! Six members are declared upstream but have no entry in `print_config_def`
//! (`bbl_bed_temperature_gcode`, `filament_colour_new`, `ironing_direction`,
//! `thumbnail_size`, `wall_infill_order`, `wipe_tower_per_color_wipe`). Upstream
//! `finalize()` skips them because it iterates the definition map, so they never
//! appear in `keys()` and never receive a default; the same holds here.
//!
//! The SLA classes (`SLAPrintConfig`, `SLAPrintObjectConfig`, `SLAMaterialConfig`,
//! `SLAPrinterConfig`, `SLAFullPrintConfig`) are not ported.

use std::collections::BTreeMap;
use std::sync::OnceLock;

use crate::config::{ConfigDef, ConfigEnum, ConfigOption, ConfigResult, FloatOrPercent};
use crate::libslic3r::{scaling_factor, MAX_LINE_WIDTH_MULTIPLIER};
use crate::point::Vec2d;

use super::dynamic::ConfigBase;
use super::enums::*;
use super::print_config_def;

// ---------------------------------------------------------------------------
// Member tables
// ---------------------------------------------------------------------------

/// The declared members of upstream's `PrintObjectConfig`.
pub const PRINT_OBJECT_CONFIG_MEMBERS: &[&str] = &[
    "brim_object_gap",
    "brim_use_efc_outline",
    "brim_type",
    "brim_width",
    "brim_ears_detection_length",
    "brim_ears_max_angle",
    "skirt_start_angle",
    "bridge_no_support",
    "elefant_foot_compensation",
    "elefant_foot_compensation_layers",
    "max_bridge_length",
    "line_width",
    "interface_shells",
    "layer_height",
    "mmu_segmented_region_max_width",
    "mmu_segmented_region_interlocking_depth",
    "raft_contact_distance",
    "raft_expansion",
    "raft_first_layer_density",
    "raft_first_layer_expansion",
    "raft_layers",
    "seam_position",
    "staggered_inner_seams",
    "slice_closing_radius",
    "slicing_mode",
    "enable_support",
    "support_type",
    "support_angle",
    "support_on_build_plate_only",
    "support_critical_regions_only",
    "support_remove_small_overhang",
    "support_top_z_distance",
    "support_bottom_z_distance",
    "enforce_support_layers",
    "support_filament",
    "support_line_width",
    "support_interface_not_for_body",
    "support_interface_loop_pattern",
    "support_interface_filament",
    "support_interface_top_layers",
    "support_interface_bottom_layers",
    "support_interface_spacing",
    "support_interface_speed",
    "support_base_pattern",
    "support_interface_pattern",
    "support_base_pattern_spacing",
    "support_expansion",
    "support_speed",
    "support_style",
    "set_other_flow_ratios",
    "support_flow_ratio",
    "support_interface_flow_ratio",
    "thick_bridges",
    "thick_internal_bridges",
    "dont_filter_internal_bridges",
    "enable_extra_bridge_layer",
    "internal_bridge_density",
    "support_threshold_angle",
    "support_threshold_overlap",
    "support_object_xy_distance",
    "support_object_first_layer_gap",
    "support_ironing",
    "support_ironing_pattern",
    "support_ironing_flow",
    "support_ironing_spacing",
    "xy_hole_compensation",
    "xy_contour_compensation",
    "flush_into_objects",
    "flush_into_infill",
    "flush_into_support",
    "tree_support_branch_distance",
    "tree_support_tip_diameter",
    "tree_support_branch_diameter",
    "tree_support_branch_angle",
    "tree_support_branch_diameter_angle",
    "tree_support_angle_slow",
    "tree_support_wall_count",
    "tree_support_auto_brim",
    "tree_support_brim_width",
    "detect_narrow_internal_solid_infill",
    "support_bottom_interface_spacing",
    "wall_generator",
    "wall_transition_length",
    "wall_transition_filter_deviation",
    "wall_transition_angle",
    "wall_distribution_count",
    "min_feature_size",
    "initial_layer_min_bead_width",
    "min_bead_width",
    "make_overhang_printable_angle",
    "make_overhang_printable_hole_size",
    "tree_support_branch_distance_organic",
    "tree_support_top_rate",
    "tree_support_branch_diameter_organic",
    "tree_support_branch_angle_organic",
    "gap_fill_target",
    "min_length_factor",
    "default_acceleration",
    "outer_wall_acceleration",
    "inner_wall_acceleration",
    "top_surface_acceleration",
    "initial_layer_acceleration",
    "bridge_acceleration",
    "travel_acceleration",
    "sparse_infill_acceleration",
    "internal_solid_infill_acceleration",
    "default_jerk",
    "outer_wall_jerk",
    "inner_wall_jerk",
    "infill_jerk",
    "top_surface_jerk",
    "initial_layer_jerk",
    "travel_jerk",
    "precise_z_height",
    "default_junction_deviation",
    "interlocking_beam",
    "interlocking_beam_width",
    "interlocking_orientation",
    "interlocking_beam_layer_count",
    "interlocking_depth",
    "interlocking_boundary_avoidance",
    "calib_flowrate_topinfill_special_order",
];

/// The declared members of upstream's `PrintRegionConfig`.
pub const PRINT_REGION_CONFIG_MEMBERS: &[&str] = &[
    "print_extruder_id",
    "print_extruder_variant",
    "bottom_shell_layers",
    "bottom_shell_thickness",
    "bridge_angle",
    "internal_bridge_angle",
    "bridge_flow",
    "internal_bridge_flow",
    "bridge_speed",
    "internal_bridge_speed",
    "ensure_vertical_shell_thickness",
    "top_surface_density",
    "bottom_surface_density",
    "top_surface_pattern",
    "bottom_surface_pattern",
    "internal_solid_infill_pattern",
    "outer_wall_line_width",
    "outer_wall_speed",
    "infill_direction",
    "solid_infill_direction",
    "solid_infill_rotate_template",
    "symmetric_infill_y_axis",
    "infill_shift_step",
    "sparse_infill_rotate_template",
    "sparse_infill_density",
    "sparse_infill_pattern",
    "lateral_lattice_angle_1",
    "lateral_lattice_angle_2",
    "infill_overhang_angle",
    "align_infill_direction_to_model",
    "extra_solid_infills",
    "fuzzy_skin",
    "fuzzy_skin_thickness",
    "fuzzy_skin_point_distance",
    "fuzzy_skin_first_layer",
    "fuzzy_skin_noise_type",
    "fuzzy_skin_mode",
    "fuzzy_skin_scale",
    "fuzzy_skin_octaves",
    "fuzzy_skin_persistence",
    "gap_infill_speed",
    "sparse_infill_filament",
    "sparse_infill_line_width",
    "infill_wall_overlap",
    "top_bottom_infill_wall_overlap",
    "sparse_infill_speed",
    "skeleton_infill_density",
    "skin_infill_density",
    "infill_lock_depth",
    "skin_infill_depth",
    "skin_infill_line_width",
    "skeleton_infill_line_width",
    "infill_combination",
    "infill_combination_max_layer_height",
    "fill_multiline",
    "ironing_type",
    "ironing_pattern",
    "ironing_flow",
    "ironing_spacing",
    "ironing_inset",
    "ironing_direction",
    "ironing_speed",
    "ironing_angle",
    "ironing_angle_fixed",
    "filament_ironing_flow",
    "filament_ironing_spacing",
    "filament_ironing_inset",
    "filament_ironing_speed",
    "detect_overhang_wall",
    "wall_filament",
    "inner_wall_line_width",
    "inner_wall_speed",
    "wall_loops",
    "alternate_extra_wall",
    "minimum_sparse_infill_area",
    "solid_infill_filament",
    "internal_solid_infill_line_width",
    "internal_solid_infill_speed",
    "detect_thin_wall",
    "top_surface_line_width",
    "top_shell_layers",
    "top_shell_thickness",
    "top_surface_speed",
    "enable_overhang_speed",
    "overhang_1_4_speed",
    "overhang_2_4_speed",
    "overhang_3_4_speed",
    "overhang_4_4_speed",
    "only_one_wall_top",
    "min_width_top_surface",
    "only_one_wall_first_layer",
    "print_flow_ratio",
    "seam_gap",
    "role_based_wipe_speed",
    "wipe_speed",
    "wipe_on_loops",
    "wipe_before_external_loop",
    "wall_infill_order",
    "precise_outer_wall",
    "bridge_density",
    "filter_out_gap_fill",
    "small_perimeter_speed",
    "small_perimeter_threshold",
    "top_solid_infill_flow_ratio",
    "bottom_solid_infill_flow_ratio",
    "infill_anchor",
    "infill_anchor_max",
    "make_overhang_printable",
    "extra_perimeters_on_overhangs",
    "slowdown_for_curled_perimeters",
    "hole_to_polyhole",
    "hole_to_polyhole_threshold",
    "hole_to_polyhole_twisted",
    "overhang_reverse",
    "overhang_reverse_internal_only",
    "overhang_reverse_threshold",
    "counterbore_hole_bridging",
    "wall_sequence",
    "is_infill_first",
    "small_area_infill_flow_compensation",
    "wall_direction",
    "first_layer_flow_ratio",
    "outer_wall_flow_ratio",
    "inner_wall_flow_ratio",
    "overhang_flow_ratio",
    "sparse_infill_flow_ratio",
    "internal_solid_infill_flow_ratio",
    "gap_fill_flow_ratio",
    "seam_slope_type",
    "seam_slope_conditional",
    "scarf_angle_threshold",
    "seam_slope_start_height",
    "seam_slope_entire_loop",
    "seam_slope_min_length",
    "seam_slope_steps",
    "seam_slope_inner_walls",
    "scarf_joint_speed",
    "scarf_joint_flow_ratio",
    "scarf_overhang_threshold",
];

/// The declared members of upstream's `MachineEnvelopeConfig`.
pub const MACHINE_ENVELOPE_CONFIG_MEMBERS: &[&str] = &[
    "emit_machine_limits_to_gcode",
    "machine_max_acceleration_x",
    "machine_max_acceleration_y",
    "machine_max_acceleration_z",
    "machine_max_acceleration_e",
    "machine_max_speed_x",
    "machine_max_speed_y",
    "machine_max_speed_z",
    "machine_max_speed_e",
    "machine_max_acceleration_extruding",
    "machine_max_acceleration_retracting",
    "machine_max_acceleration_travel",
    "machine_max_jerk_x",
    "machine_max_jerk_y",
    "machine_max_jerk_z",
    "machine_max_jerk_e",
    "machine_max_junction_deviation",
    "machine_min_travel_rate",
    "machine_min_extruding_rate",
    "resonance_avoidance",
    "min_resonance_avoidance_speed",
    "max_resonance_avoidance_speed",
];

/// The declared members of upstream's `GCodeConfig`.
pub const GCODE_CONFIG_MEMBERS: &[&str] = &[
    "before_layer_change_gcode",
    "printing_by_object_gcode",
    "deretraction_speed",
    "enable_arc_fitting",
    "machine_end_gcode",
    "filament_end_gcode",
    "filament_flow_ratio",
    "enable_pressure_advance",
    "pressure_advance",
    "adaptive_pressure_advance",
    "adaptive_pressure_advance_overhangs",
    "adaptive_pressure_advance_model",
    "adaptive_pressure_advance_bridges",
    "fan_kickstart",
    "fan_speedup_overhangs",
    "fan_speedup_time",
    "filament_diameter",
    "filament_adaptive_volumetric_speed",
    "volumetric_speed_coefficients",
    "filament_adhesiveness_category",
    "filament_density",
    "filament_type",
    "filament_soluble",
    "filament_ids",
    "filament_colour",
    "filament_vendor",
    "filament_is_support",
    "filament_printable",
    "filament_change_length",
    "filament_cost",
    "default_filament_colour",
    "temperature_vitrification",
    "filament_max_volumetric_speed",
    "required_nozzle_HRC",
    "filament_map_mode",
    "filament_map",
    "filament_extruder_variant",
    "bed_temperature_formula",
    "physical_extruder_map",
    "nozzle_flush_dataset",
    "filament_flush_volumetric_speed",
    "filament_flush_temp",
    "scan_first_layer",
    "enable_power_loss_recovery",
    "enable_wrapping_detection",
    "wrapping_detection_layers",
    "wrapping_exclude_area",
    "thumbnail_size",
    "gcode_add_line_number",
    "bbl_bed_temperature_gcode",
    "gcode_flavor",
    "time_cost",
    "layer_change_gcode",
    "time_lapse_gcode",
    "wrapping_detection_gcode",
    "max_volumetric_extrusion_rate_slope",
    "max_volumetric_extrusion_rate_slope_segment_length",
    "extrusion_rate_smoothing_external_perimeter_only",
    "retract_before_wipe",
    "retraction_length",
    "retract_length_toolchange",
    "enable_long_retraction_when_cut",
    "retraction_distances_when_cut",
    "long_retractions_when_cut",
    "retraction_distances_when_ec",
    "long_retractions_when_ec",
    "z_hop",
    "z_hop_types",
    "travel_slope",
    "retract_lift_above",
    "retract_lift_below",
    "retract_lift_enforce",
    "retract_restart_extra",
    "retract_restart_extra_toolchange",
    "retraction_speed",
    "file_start_gcode",
    "machine_start_gcode",
    "filament_start_gcode",
    "single_extruder_multi_material",
    "manual_filament_change",
    "single_extruder_multi_material_priming",
    "wipe_tower_no_sparse_layers",
    "change_filament_gcode",
    "change_extrusion_role_gcode",
    "travel_speed",
    "travel_speed_z",
    "silent_mode",
    "machine_pause_gcode",
    "template_custom_gcode",
    "nozzle_type",
    "nozzle_hrc",
    "auxiliary_fan",
    "support_air_filtration",
    "printer_structure",
    "support_chamber_temp_control",
    "extruder_type",
    "nozzle_volume_type",
    "extruder_ams_count",
    "printer_extruder_id",
    "master_extruder_id",
    "printer_extruder_variant",
    "use_firmware_retraction",
    "use_relative_e_distances",
    "accel_to_decel_enable",
    "accel_to_decel_factor",
    "initial_layer_travel_speed",
    "bbl_calib_mark_logo",
    "disable_m73",
    "cooling_tube_retraction",
    "cooling_tube_length",
    "high_current_on_filament_swap",
    "parking_pos_retraction",
    "extra_loading_move",
    "machine_load_filament_time",
    "machine_tool_change_time",
    "support_object_skip_flush",
    "machine_unload_filament_time",
    "filament_loading_speed",
    "filament_loading_speed_start",
    "filament_unloading_speed",
    "filament_unloading_speed_start",
    "filament_toolchange_delay",
    "filament_cooling_moves",
    "filament_cooling_initial_speed",
    "filament_minimal_purge_on_wipe_tower",
    "filament_tower_interface_pre_extrusion_dist",
    "filament_tower_interface_pre_extrusion_length",
    "filament_tower_ironing_area",
    "filament_tower_interface_purge_volume",
    "filament_tower_interface_print_temp",
    "filament_cooling_final_speed",
    "filament_ramming_parameters",
    "filament_multitool_ramming",
    "filament_multitool_ramming_volume",
    "filament_multitool_ramming_flow",
    "filament_stamping_loading_speed",
    "filament_stamping_distance",
    "wipe_tower_type",
    "purge_in_prime_tower",
    "enable_filament_ramming",
    "support_multi_bed_types",
    "small_area_infill_flow_compensation_model",
    "has_scarf_joint_seam",
];

/// The declared members of upstream's `PrintConfig`.
pub const PRINT_CONFIG_MEMBERS: &[&str] = &[
    "emit_machine_limits_to_gcode",
    "machine_max_acceleration_x",
    "machine_max_acceleration_y",
    "machine_max_acceleration_z",
    "machine_max_acceleration_e",
    "machine_max_speed_x",
    "machine_max_speed_y",
    "machine_max_speed_z",
    "machine_max_speed_e",
    "machine_max_acceleration_extruding",
    "machine_max_acceleration_retracting",
    "machine_max_acceleration_travel",
    "machine_max_jerk_x",
    "machine_max_jerk_y",
    "machine_max_jerk_z",
    "machine_max_jerk_e",
    "machine_max_junction_deviation",
    "machine_min_travel_rate",
    "machine_min_extruding_rate",
    "resonance_avoidance",
    "min_resonance_avoidance_speed",
    "max_resonance_avoidance_speed",
    "before_layer_change_gcode",
    "printing_by_object_gcode",
    "deretraction_speed",
    "enable_arc_fitting",
    "machine_end_gcode",
    "filament_end_gcode",
    "filament_flow_ratio",
    "enable_pressure_advance",
    "pressure_advance",
    "adaptive_pressure_advance",
    "adaptive_pressure_advance_overhangs",
    "adaptive_pressure_advance_model",
    "adaptive_pressure_advance_bridges",
    "fan_kickstart",
    "fan_speedup_overhangs",
    "fan_speedup_time",
    "filament_diameter",
    "filament_adaptive_volumetric_speed",
    "volumetric_speed_coefficients",
    "filament_adhesiveness_category",
    "filament_density",
    "filament_type",
    "filament_soluble",
    "filament_ids",
    "filament_colour",
    "filament_vendor",
    "filament_is_support",
    "filament_printable",
    "filament_change_length",
    "filament_cost",
    "default_filament_colour",
    "temperature_vitrification",
    "filament_max_volumetric_speed",
    "required_nozzle_HRC",
    "filament_map_mode",
    "filament_map",
    "filament_extruder_variant",
    "bed_temperature_formula",
    "physical_extruder_map",
    "nozzle_flush_dataset",
    "filament_flush_volumetric_speed",
    "filament_flush_temp",
    "scan_first_layer",
    "enable_power_loss_recovery",
    "enable_wrapping_detection",
    "wrapping_detection_layers",
    "wrapping_exclude_area",
    "thumbnail_size",
    "gcode_add_line_number",
    "bbl_bed_temperature_gcode",
    "gcode_flavor",
    "time_cost",
    "layer_change_gcode",
    "time_lapse_gcode",
    "wrapping_detection_gcode",
    "max_volumetric_extrusion_rate_slope",
    "max_volumetric_extrusion_rate_slope_segment_length",
    "extrusion_rate_smoothing_external_perimeter_only",
    "retract_before_wipe",
    "retraction_length",
    "retract_length_toolchange",
    "enable_long_retraction_when_cut",
    "retraction_distances_when_cut",
    "long_retractions_when_cut",
    "retraction_distances_when_ec",
    "long_retractions_when_ec",
    "z_hop",
    "z_hop_types",
    "travel_slope",
    "retract_lift_above",
    "retract_lift_below",
    "retract_lift_enforce",
    "retract_restart_extra",
    "retract_restart_extra_toolchange",
    "retraction_speed",
    "file_start_gcode",
    "machine_start_gcode",
    "filament_start_gcode",
    "single_extruder_multi_material",
    "manual_filament_change",
    "single_extruder_multi_material_priming",
    "wipe_tower_no_sparse_layers",
    "change_filament_gcode",
    "change_extrusion_role_gcode",
    "travel_speed",
    "travel_speed_z",
    "silent_mode",
    "machine_pause_gcode",
    "template_custom_gcode",
    "nozzle_type",
    "nozzle_hrc",
    "auxiliary_fan",
    "support_air_filtration",
    "printer_structure",
    "support_chamber_temp_control",
    "extruder_type",
    "nozzle_volume_type",
    "extruder_ams_count",
    "printer_extruder_id",
    "master_extruder_id",
    "printer_extruder_variant",
    "use_firmware_retraction",
    "use_relative_e_distances",
    "accel_to_decel_enable",
    "accel_to_decel_factor",
    "initial_layer_travel_speed",
    "bbl_calib_mark_logo",
    "disable_m73",
    "cooling_tube_retraction",
    "cooling_tube_length",
    "high_current_on_filament_swap",
    "parking_pos_retraction",
    "extra_loading_move",
    "machine_load_filament_time",
    "machine_tool_change_time",
    "support_object_skip_flush",
    "machine_unload_filament_time",
    "filament_loading_speed",
    "filament_loading_speed_start",
    "filament_unloading_speed",
    "filament_unloading_speed_start",
    "filament_toolchange_delay",
    "filament_cooling_moves",
    "filament_cooling_initial_speed",
    "filament_minimal_purge_on_wipe_tower",
    "filament_tower_interface_pre_extrusion_dist",
    "filament_tower_interface_pre_extrusion_length",
    "filament_tower_ironing_area",
    "filament_tower_interface_purge_volume",
    "filament_tower_interface_print_temp",
    "filament_cooling_final_speed",
    "filament_ramming_parameters",
    "filament_multitool_ramming",
    "filament_multitool_ramming_volume",
    "filament_multitool_ramming_flow",
    "filament_stamping_loading_speed",
    "filament_stamping_distance",
    "wipe_tower_type",
    "purge_in_prime_tower",
    "enable_filament_ramming",
    "support_multi_bed_types",
    "small_area_infill_flow_compensation_model",
    "has_scarf_joint_seam",
    "additional_cooling_fan_speed",
    "reduce_crossing_wall",
    "max_travel_detour_distance",
    "printable_area",
    "extruder_printable_area",
    "bed_exclude_area",
    "head_wrap_detect_zone",
    "bed_custom_texture",
    "bed_custom_model",
    "curr_bed_type",
    "cool_plate_temp",
    "textured_cool_plate_temp",
    "supertack_plate_temp",
    "eng_plate_temp",
    "hot_plate_temp",
    "textured_plate_temp",
    "supertack_plate_temp_initial_layer",
    "cool_plate_temp_initial_layer",
    "textured_cool_plate_temp_initial_layer",
    "eng_plate_temp_initial_layer",
    "hot_plate_temp_initial_layer",
    "textured_plate_temp_initial_layer",
    "enable_overhang_bridge_fan",
    "overhang_fan_speed",
    "overhang_fan_threshold",
    "print_sequence",
    "print_order",
    "first_layer_print_sequence",
    "other_layers_print_sequence",
    "other_layers_print_sequence_nums",
    "slow_down_for_layer_cooling",
    "close_fan_the_first_x_layers",
    "draft_shield",
    "extruder_clearance_height_to_rod",
    "extruder_clearance_height_to_lid",
    "extruder_clearance_radius",
    "nozzle_height",
    "extruder_colour",
    "extruder_offset",
    "reduce_fan_stop_start_freq",
    "dont_slow_down_outer_wall",
    "fan_cooling_layer_time",
    "activate_air_filtration",
    "during_print_exhaust_fan_speed",
    "complete_print_exhaust_fan_speed",
    "initial_layer_line_width",
    "initial_layer_print_height",
    "initial_layer_speed",
    "initial_layer_infill_speed",
    "nozzle_temperature_initial_layer",
    "full_fan_speed_layer",
    "fan_max_speed",
    "max_layer_height",
    "fan_min_speed",
    "min_layer_height",
    "printable_height",
    "extruder_printable_height",
    "best_object_pos",
    "slow_down_min_speed",
    "nozzle_diameter",
    "reduce_infill_retraction",
    "ooze_prevention",
    "filename_format",
    "post_process",
    "printer_model",
    "resolution",
    "retraction_minimum_travel",
    "retract_when_changing_layer",
    "skirt_distance",
    "skirt_height",
    "skirt_loops",
    "skirt_type",
    "skirt_speed",
    "single_loop_draft_shield",
    "min_skirt_length",
    "slow_down_layer_time",
    "spiral_mode",
    "spiral_mode_smooth",
    "spiral_mode_max_xy_smoothing",
    "spiral_finishing_flow_ratio",
    "spiral_starting_flow_ratio",
    "standby_temperature_delta",
    "preheat_time",
    "preheat_steps",
    "nozzle_temperature",
    "wipe",
    "nozzle_temperature_range_low",
    "nozzle_temperature_range_high",
    "wipe_distance",
    "enable_prime_tower",
    "prime_tower_enable_framework",
    "wipe_tower_x",
    "wipe_tower_y",
    "prime_tower_width",
    "wipe_tower_per_color_wipe",
    "wipe_tower_rotation_angle",
    "prime_tower_brim_width",
    "prime_tower_infill_gap",
    "prime_tower_skip_points",
    "prime_tower_flat_ironing",
    "enable_tower_interface_features",
    "enable_tower_interface_cooldown_during_tower",
    "wipe_tower_bridging",
    "wipe_tower_extra_flow",
    "flush_volumes_matrix",
    "flush_volumes_vector",
    "wipe_tower_cone_angle",
    "wipe_tower_extra_spacing",
    "wipe_tower_max_purge_speed",
    "wipe_tower_wall_type",
    "wipe_tower_extra_rib_length",
    "wipe_tower_rib_width",
    "wipe_tower_fillet_wall",
    "wipe_tower_filament",
    "wiping_volumes_extruders",
    "idle_temperature",
    "prime_volume",
    "flush_multiplier",
    "z_offset",
    "filament_colour_new",
    "nozzle_volume",
    "start_end_points",
    "timelapse_type",
    "thumbnails",
    "independent_support_layer_height",
    "filament_shrink",
    "filament_shrinkage_compensation_z",
    "gcode_label_objects",
    "exclude_object",
    "grab_length",
    "gcode_comments",
    "slow_down_layers",
    "support_material_interface_fan_speed",
    "internal_bridge_fan_speed",
    "ironing_fan_speed",
    "filament_notes",
    "notes",
    "printer_notes",
    "activate_chamber_temp_control",
    "chamber_temperature",
    "preferred_orientation",
    "bed_mesh_min",
    "bed_mesh_max",
    "bed_mesh_probe_distance",
    "adaptive_bed_mesh_margin",
];

/// The declared members of upstream's `FullPrintConfig`.
pub const FULL_PRINT_CONFIG_MEMBERS: &[&str] = &[
    "brim_object_gap",
    "brim_use_efc_outline",
    "brim_type",
    "brim_width",
    "brim_ears_detection_length",
    "brim_ears_max_angle",
    "skirt_start_angle",
    "bridge_no_support",
    "elefant_foot_compensation",
    "elefant_foot_compensation_layers",
    "max_bridge_length",
    "line_width",
    "interface_shells",
    "layer_height",
    "mmu_segmented_region_max_width",
    "mmu_segmented_region_interlocking_depth",
    "raft_contact_distance",
    "raft_expansion",
    "raft_first_layer_density",
    "raft_first_layer_expansion",
    "raft_layers",
    "seam_position",
    "staggered_inner_seams",
    "slice_closing_radius",
    "slicing_mode",
    "enable_support",
    "support_type",
    "support_angle",
    "support_on_build_plate_only",
    "support_critical_regions_only",
    "support_remove_small_overhang",
    "support_top_z_distance",
    "support_bottom_z_distance",
    "enforce_support_layers",
    "support_filament",
    "support_line_width",
    "support_interface_not_for_body",
    "support_interface_loop_pattern",
    "support_interface_filament",
    "support_interface_top_layers",
    "support_interface_bottom_layers",
    "support_interface_spacing",
    "support_interface_speed",
    "support_base_pattern",
    "support_interface_pattern",
    "support_base_pattern_spacing",
    "support_expansion",
    "support_speed",
    "support_style",
    "thick_bridges",
    "thick_internal_bridges",
    "dont_filter_internal_bridges",
    "enable_extra_bridge_layer",
    "internal_bridge_density",
    "support_threshold_angle",
    "support_threshold_overlap",
    "support_object_xy_distance",
    "support_object_first_layer_gap",
    "support_ironing",
    "support_ironing_pattern",
    "support_ironing_flow",
    "support_ironing_spacing",
    "xy_hole_compensation",
    "xy_contour_compensation",
    "flush_into_objects",
    "flush_into_infill",
    "flush_into_support",
    "tree_support_branch_distance",
    "tree_support_tip_diameter",
    "tree_support_branch_diameter",
    "tree_support_branch_angle",
    "tree_support_branch_diameter_angle",
    "tree_support_angle_slow",
    "tree_support_wall_count",
    "tree_support_auto_brim",
    "tree_support_brim_width",
    "detect_narrow_internal_solid_infill",
    "support_bottom_interface_spacing",
    "wall_generator",
    "wall_transition_length",
    "wall_transition_filter_deviation",
    "wall_transition_angle",
    "wall_distribution_count",
    "min_feature_size",
    "initial_layer_min_bead_width",
    "min_bead_width",
    "make_overhang_printable_angle",
    "make_overhang_printable_hole_size",
    "tree_support_branch_distance_organic",
    "tree_support_top_rate",
    "tree_support_branch_diameter_organic",
    "tree_support_branch_angle_organic",
    "gap_fill_target",
    "min_length_factor",
    "default_acceleration",
    "outer_wall_acceleration",
    "inner_wall_acceleration",
    "top_surface_acceleration",
    "initial_layer_acceleration",
    "bridge_acceleration",
    "travel_acceleration",
    "sparse_infill_acceleration",
    "internal_solid_infill_acceleration",
    "default_jerk",
    "outer_wall_jerk",
    "inner_wall_jerk",
    "infill_jerk",
    "top_surface_jerk",
    "initial_layer_jerk",
    "travel_jerk",
    "precise_z_height",
    "default_junction_deviation",
    "interlocking_beam",
    "interlocking_beam_width",
    "interlocking_orientation",
    "interlocking_beam_layer_count",
    "interlocking_depth",
    "interlocking_boundary_avoidance",
    "calib_flowrate_topinfill_special_order",
    "print_extruder_id",
    "print_extruder_variant",
    "bottom_shell_layers",
    "bottom_shell_thickness",
    "bridge_angle",
    "internal_bridge_angle",
    "bridge_flow",
    "internal_bridge_flow",
    "bridge_speed",
    "internal_bridge_speed",
    "ensure_vertical_shell_thickness",
    "top_surface_density",
    "bottom_surface_density",
    "top_surface_pattern",
    "bottom_surface_pattern",
    "internal_solid_infill_pattern",
    "outer_wall_line_width",
    "outer_wall_speed",
    "infill_direction",
    "solid_infill_direction",
    "solid_infill_rotate_template",
    "symmetric_infill_y_axis",
    "infill_shift_step",
    "sparse_infill_rotate_template",
    "sparse_infill_density",
    "sparse_infill_pattern",
    "lateral_lattice_angle_1",
    "lateral_lattice_angle_2",
    "infill_overhang_angle",
    "align_infill_direction_to_model",
    "extra_solid_infills",
    "fuzzy_skin",
    "fuzzy_skin_thickness",
    "fuzzy_skin_point_distance",
    "fuzzy_skin_first_layer",
    "fuzzy_skin_noise_type",
    "fuzzy_skin_mode",
    "fuzzy_skin_scale",
    "fuzzy_skin_octaves",
    "fuzzy_skin_persistence",
    "gap_infill_speed",
    "sparse_infill_filament",
    "sparse_infill_line_width",
    "infill_wall_overlap",
    "top_bottom_infill_wall_overlap",
    "sparse_infill_speed",
    "skeleton_infill_density",
    "skin_infill_density",
    "infill_lock_depth",
    "skin_infill_depth",
    "skin_infill_line_width",
    "skeleton_infill_line_width",
    "infill_combination",
    "infill_combination_max_layer_height",
    "fill_multiline",
    "ironing_type",
    "ironing_pattern",
    "ironing_flow",
    "ironing_spacing",
    "ironing_inset",
    "ironing_direction",
    "ironing_speed",
    "ironing_angle",
    "ironing_angle_fixed",
    "filament_ironing_flow",
    "filament_ironing_spacing",
    "filament_ironing_inset",
    "filament_ironing_speed",
    "detect_overhang_wall",
    "wall_filament",
    "inner_wall_line_width",
    "inner_wall_speed",
    "wall_loops",
    "alternate_extra_wall",
    "minimum_sparse_infill_area",
    "solid_infill_filament",
    "internal_solid_infill_line_width",
    "internal_solid_infill_speed",
    "detect_thin_wall",
    "top_surface_line_width",
    "top_shell_layers",
    "top_shell_thickness",
    "top_surface_speed",
    "enable_overhang_speed",
    "overhang_1_4_speed",
    "overhang_2_4_speed",
    "overhang_3_4_speed",
    "overhang_4_4_speed",
    "only_one_wall_top",
    "min_width_top_surface",
    "only_one_wall_first_layer",
    "print_flow_ratio",
    "seam_gap",
    "role_based_wipe_speed",
    "wipe_speed",
    "wipe_on_loops",
    "wipe_before_external_loop",
    "wall_infill_order",
    "precise_outer_wall",
    "bridge_density",
    "filter_out_gap_fill",
    "small_perimeter_speed",
    "small_perimeter_threshold",
    "top_solid_infill_flow_ratio",
    "bottom_solid_infill_flow_ratio",
    "infill_anchor",
    "infill_anchor_max",
    "make_overhang_printable",
    "extra_perimeters_on_overhangs",
    "slowdown_for_curled_perimeters",
    "hole_to_polyhole",
    "hole_to_polyhole_threshold",
    "hole_to_polyhole_twisted",
    "overhang_reverse",
    "overhang_reverse_internal_only",
    "overhang_reverse_threshold",
    "counterbore_hole_bridging",
    "wall_sequence",
    "is_infill_first",
    "small_area_infill_flow_compensation",
    "wall_direction",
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
    "seam_slope_type",
    "seam_slope_conditional",
    "scarf_angle_threshold",
    "seam_slope_start_height",
    "seam_slope_entire_loop",
    "seam_slope_min_length",
    "seam_slope_steps",
    "seam_slope_inner_walls",
    "scarf_joint_speed",
    "scarf_joint_flow_ratio",
    "scarf_overhang_threshold",
    "additional_cooling_fan_speed",
    "reduce_crossing_wall",
    "max_travel_detour_distance",
    "printable_area",
    "extruder_printable_area",
    "bed_exclude_area",
    "head_wrap_detect_zone",
    "bed_custom_texture",
    "bed_custom_model",
    "curr_bed_type",
    "cool_plate_temp",
    "textured_cool_plate_temp",
    "supertack_plate_temp",
    "eng_plate_temp",
    "hot_plate_temp",
    "textured_plate_temp",
    "supertack_plate_temp_initial_layer",
    "cool_plate_temp_initial_layer",
    "textured_cool_plate_temp_initial_layer",
    "eng_plate_temp_initial_layer",
    "hot_plate_temp_initial_layer",
    "textured_plate_temp_initial_layer",
    "enable_overhang_bridge_fan",
    "overhang_fan_speed",
    "overhang_fan_threshold",
    "print_sequence",
    "print_order",
    "first_layer_print_sequence",
    "other_layers_print_sequence",
    "other_layers_print_sequence_nums",
    "slow_down_for_layer_cooling",
    "close_fan_the_first_x_layers",
    "draft_shield",
    "extruder_clearance_height_to_rod",
    "extruder_clearance_height_to_lid",
    "extruder_clearance_radius",
    "nozzle_height",
    "extruder_colour",
    "extruder_offset",
    "reduce_fan_stop_start_freq",
    "dont_slow_down_outer_wall",
    "fan_cooling_layer_time",
    "activate_air_filtration",
    "during_print_exhaust_fan_speed",
    "complete_print_exhaust_fan_speed",
    "initial_layer_line_width",
    "initial_layer_print_height",
    "initial_layer_speed",
    "initial_layer_infill_speed",
    "nozzle_temperature_initial_layer",
    "full_fan_speed_layer",
    "fan_max_speed",
    "max_layer_height",
    "fan_min_speed",
    "min_layer_height",
    "printable_height",
    "extruder_printable_height",
    "best_object_pos",
    "slow_down_min_speed",
    "nozzle_diameter",
    "reduce_infill_retraction",
    "ooze_prevention",
    "filename_format",
    "post_process",
    "printer_model",
    "resolution",
    "retraction_minimum_travel",
    "retract_when_changing_layer",
    "skirt_distance",
    "skirt_height",
    "skirt_loops",
    "skirt_type",
    "skirt_speed",
    "single_loop_draft_shield",
    "min_skirt_length",
    "slow_down_layer_time",
    "spiral_mode",
    "spiral_mode_smooth",
    "spiral_mode_max_xy_smoothing",
    "spiral_finishing_flow_ratio",
    "spiral_starting_flow_ratio",
    "standby_temperature_delta",
    "preheat_time",
    "preheat_steps",
    "nozzle_temperature",
    "wipe",
    "nozzle_temperature_range_low",
    "nozzle_temperature_range_high",
    "wipe_distance",
    "enable_prime_tower",
    "prime_tower_enable_framework",
    "wipe_tower_x",
    "wipe_tower_y",
    "prime_tower_width",
    "wipe_tower_per_color_wipe",
    "wipe_tower_rotation_angle",
    "prime_tower_brim_width",
    "prime_tower_infill_gap",
    "prime_tower_skip_points",
    "prime_tower_flat_ironing",
    "enable_tower_interface_features",
    "enable_tower_interface_cooldown_during_tower",
    "wipe_tower_bridging",
    "wipe_tower_extra_flow",
    "flush_volumes_matrix",
    "flush_volumes_vector",
    "wipe_tower_cone_angle",
    "wipe_tower_extra_spacing",
    "wipe_tower_max_purge_speed",
    "wipe_tower_wall_type",
    "wipe_tower_extra_rib_length",
    "wipe_tower_rib_width",
    "wipe_tower_fillet_wall",
    "wipe_tower_filament",
    "wiping_volumes_extruders",
    "idle_temperature",
    "prime_volume",
    "flush_multiplier",
    "z_offset",
    "filament_colour_new",
    "nozzle_volume",
    "start_end_points",
    "timelapse_type",
    "thumbnails",
    "independent_support_layer_height",
    "filament_shrink",
    "filament_shrinkage_compensation_z",
    "gcode_label_objects",
    "exclude_object",
    "grab_length",
    "gcode_comments",
    "slow_down_layers",
    "support_material_interface_fan_speed",
    "internal_bridge_fan_speed",
    "ironing_fan_speed",
    "filament_notes",
    "notes",
    "printer_notes",
    "activate_chamber_temp_control",
    "chamber_temperature",
    "preferred_orientation",
    "bed_mesh_min",
    "bed_mesh_max",
    "bed_mesh_probe_distance",
    "adaptive_bed_mesh_margin",
    "emit_machine_limits_to_gcode",
    "machine_max_acceleration_x",
    "machine_max_acceleration_y",
    "machine_max_acceleration_z",
    "machine_max_acceleration_e",
    "machine_max_speed_x",
    "machine_max_speed_y",
    "machine_max_speed_z",
    "machine_max_speed_e",
    "machine_max_acceleration_extruding",
    "machine_max_acceleration_retracting",
    "machine_max_acceleration_travel",
    "machine_max_jerk_x",
    "machine_max_jerk_y",
    "machine_max_jerk_z",
    "machine_max_jerk_e",
    "machine_max_junction_deviation",
    "machine_min_travel_rate",
    "machine_min_extruding_rate",
    "resonance_avoidance",
    "min_resonance_avoidance_speed",
    "max_resonance_avoidance_speed",
    "before_layer_change_gcode",
    "printing_by_object_gcode",
    "deretraction_speed",
    "enable_arc_fitting",
    "machine_end_gcode",
    "filament_end_gcode",
    "filament_flow_ratio",
    "enable_pressure_advance",
    "pressure_advance",
    "adaptive_pressure_advance",
    "adaptive_pressure_advance_overhangs",
    "adaptive_pressure_advance_model",
    "adaptive_pressure_advance_bridges",
    "fan_kickstart",
    "fan_speedup_overhangs",
    "fan_speedup_time",
    "filament_diameter",
    "filament_adaptive_volumetric_speed",
    "volumetric_speed_coefficients",
    "filament_adhesiveness_category",
    "filament_density",
    "filament_type",
    "filament_soluble",
    "filament_ids",
    "filament_colour",
    "filament_vendor",
    "filament_is_support",
    "filament_printable",
    "filament_change_length",
    "filament_cost",
    "default_filament_colour",
    "temperature_vitrification",
    "filament_max_volumetric_speed",
    "required_nozzle_HRC",
    "filament_map_mode",
    "filament_map",
    "filament_extruder_variant",
    "bed_temperature_formula",
    "physical_extruder_map",
    "nozzle_flush_dataset",
    "filament_flush_volumetric_speed",
    "filament_flush_temp",
    "scan_first_layer",
    "enable_power_loss_recovery",
    "enable_wrapping_detection",
    "wrapping_detection_layers",
    "wrapping_exclude_area",
    "thumbnail_size",
    "gcode_add_line_number",
    "bbl_bed_temperature_gcode",
    "gcode_flavor",
    "time_cost",
    "layer_change_gcode",
    "time_lapse_gcode",
    "wrapping_detection_gcode",
    "max_volumetric_extrusion_rate_slope",
    "max_volumetric_extrusion_rate_slope_segment_length",
    "extrusion_rate_smoothing_external_perimeter_only",
    "retract_before_wipe",
    "retraction_length",
    "retract_length_toolchange",
    "enable_long_retraction_when_cut",
    "retraction_distances_when_cut",
    "long_retractions_when_cut",
    "retraction_distances_when_ec",
    "long_retractions_when_ec",
    "z_hop",
    "z_hop_types",
    "travel_slope",
    "retract_lift_above",
    "retract_lift_below",
    "retract_lift_enforce",
    "retract_restart_extra",
    "retract_restart_extra_toolchange",
    "retraction_speed",
    "file_start_gcode",
    "machine_start_gcode",
    "filament_start_gcode",
    "single_extruder_multi_material",
    "manual_filament_change",
    "single_extruder_multi_material_priming",
    "wipe_tower_no_sparse_layers",
    "change_filament_gcode",
    "change_extrusion_role_gcode",
    "travel_speed",
    "travel_speed_z",
    "silent_mode",
    "machine_pause_gcode",
    "template_custom_gcode",
    "nozzle_type",
    "nozzle_hrc",
    "auxiliary_fan",
    "support_air_filtration",
    "printer_structure",
    "support_chamber_temp_control",
    "extruder_type",
    "nozzle_volume_type",
    "extruder_ams_count",
    "printer_extruder_id",
    "master_extruder_id",
    "printer_extruder_variant",
    "use_firmware_retraction",
    "use_relative_e_distances",
    "accel_to_decel_enable",
    "accel_to_decel_factor",
    "initial_layer_travel_speed",
    "bbl_calib_mark_logo",
    "disable_m73",
    "cooling_tube_retraction",
    "cooling_tube_length",
    "high_current_on_filament_swap",
    "parking_pos_retraction",
    "extra_loading_move",
    "machine_load_filament_time",
    "machine_tool_change_time",
    "support_object_skip_flush",
    "machine_unload_filament_time",
    "filament_loading_speed",
    "filament_loading_speed_start",
    "filament_unloading_speed",
    "filament_unloading_speed_start",
    "filament_toolchange_delay",
    "filament_cooling_moves",
    "filament_cooling_initial_speed",
    "filament_minimal_purge_on_wipe_tower",
    "filament_tower_interface_pre_extrusion_dist",
    "filament_tower_interface_pre_extrusion_length",
    "filament_tower_ironing_area",
    "filament_tower_interface_purge_volume",
    "filament_tower_interface_print_temp",
    "filament_cooling_final_speed",
    "filament_ramming_parameters",
    "filament_multitool_ramming",
    "filament_multitool_ramming_volume",
    "filament_multitool_ramming_flow",
    "filament_stamping_loading_speed",
    "filament_stamping_distance",
    "wipe_tower_type",
    "purge_in_prime_tower",
    "enable_filament_ramming",
    "support_multi_bed_types",
    "small_area_infill_flow_compensation_model",
    "has_scarf_joint_seam",
];

/// The `StaticPrintConfig` subclasses of the FFF pipeline.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum StaticConfigClass {
    PrintObject,
    PrintRegion,
    MachineEnvelope,
    GCode,
    Print,
    FullPrint,
}

impl StaticConfigClass {
    /// The names declared by the `PRINT_CONFIG_CLASS_DEFINE` sequence, including
    /// those inherited from the parent classes.
    pub fn members(self) -> &'static [&'static str] {
        match self {
            StaticConfigClass::PrintObject => PRINT_OBJECT_CONFIG_MEMBERS,
            StaticConfigClass::PrintRegion => PRINT_REGION_CONFIG_MEMBERS,
            StaticConfigClass::MachineEnvelope => MACHINE_ENVELOPE_CONFIG_MEMBERS,
            StaticConfigClass::GCode => GCODE_CONFIG_MEMBERS,
            StaticConfigClass::Print => PRINT_CONFIG_MEMBERS,
            StaticConfigClass::FullPrint => FULL_PRINT_CONFIG_MEMBERS,
        }
    }

    /// `StaticCache::keys()`: the members that `print_config_def` defines, in the
    /// definition map's order.
    pub fn keys(self) -> &'static [String] {
        static CACHE: OnceLock<BTreeMap<usize, Vec<String>>> = OnceLock::new();
        let cache = CACHE.get_or_init(|| {
            let def = print_config_def().config_def();
            let mut m = BTreeMap::new();
            for (i, class) in [
                StaticConfigClass::PrintObject,
                StaticConfigClass::PrintRegion,
                StaticConfigClass::MachineEnvelope,
                StaticConfigClass::GCode,
                StaticConfigClass::Print,
                StaticConfigClass::FullPrint,
            ]
            .into_iter()
            .enumerate()
            {
                let members = class.members();
                let keys: Vec<String> = def
                    .options
                    .keys()
                    .filter(|k| members.contains(&k.as_str()))
                    .cloned()
                    .collect();
                m.insert(i, keys);
            }
            m
        });
        let idx = match self {
            StaticConfigClass::PrintObject => 0,
            StaticConfigClass::PrintRegion => 1,
            StaticConfigClass::MachineEnvelope => 2,
            StaticConfigClass::GCode => 3,
            StaticConfigClass::Print => 4,
            StaticConfigClass::FullPrint => 5,
        };
        &cache[&idx]
    }
}

// ---------------------------------------------------------------------------
// StaticPrintConfig
// ---------------------------------------------------------------------------

/// `Slic3r::StaticPrintConfig`: a fixed-key configuration store bound to
/// `print_config_def`.
#[derive(Debug, Clone, PartialEq)]
pub struct StaticPrintConfig {
    class: StaticConfigClass,
    values: BTreeMap<String, ConfigOption>,
}

/// The default value of every defined option, used when an accessor is called for
/// a key outside the class's own key set.
fn all_defaults() -> &'static BTreeMap<String, ConfigOption> {
    static ALL: OnceLock<BTreeMap<String, ConfigOption>> = OnceLock::new();
    ALL.get_or_init(|| {
        let def = print_config_def().config_def();
        def.options
            .iter()
            .filter_map(|(k, d)| d.create_default_option().ok().map(|o| (k.clone(), o)))
            .collect()
    })
}

impl StaticPrintConfig {
    /// `StaticCache::finalize()`: the class's keys, each set to its definition's
    /// default value.
    pub fn defaults_of(class: StaticConfigClass) -> Self {
        let all = all_defaults();
        let values = class
            .keys()
            .iter()
            .filter_map(|k| all.get(k).map(|o| (k.clone(), o.clone())))
            .collect();
        Self { class, values }
    }

    pub fn class(&self) -> StaticConfigClass {
        self.class
    }

    /// Read an option, falling back to the option table's default.
    fn opt(&self, key: &str) -> &ConfigOption {
        self.values
            .get(key)
            .or_else(|| all_defaults().get(key))
            .unwrap_or_else(|| panic!("no definition for option `{key}`"))
    }

    fn floats(&self, key: &str) -> &[f64] {
        match self.opt(key) {
            ConfigOption::Floats { values, .. } | ConfigOption::Percents { values, .. } => values,
            _ => &[],
        }
    }
    fn ints(&self, key: &str) -> &[i32] {
        match self.opt(key) {
            ConfigOption::Ints { values, .. } | ConfigOption::Enums { values, .. } => values,
            _ => &[],
        }
    }
    fn bools(&self, key: &str) -> &[u8] {
        match self.opt(key) {
            ConfigOption::Bools { values, .. } => values,
            _ => &[],
        }
    }
    fn strings(&self, key: &str) -> &[String] {
        match self.opt(key) {
            ConfigOption::Strings(v) => v,
            _ => &[],
        }
    }
    fn points(&self, key: &str) -> &[Vec2d] {
        match self.opt(key) {
            ConfigOption::Points(v) => v,
            _ => &[],
        }
    }
    fn points_groups(&self, key: &str) -> &[Vec<Vec2d>] {
        match self.opt(key) {
            ConfigOption::PointsGroups(v) => v,
            _ => &[],
        }
    }
    fn floats_or_percents(&self, key: &str) -> &[FloatOrPercent] {
        match self.opt(key) {
            ConfigOption::FloatsOrPercents { values, .. } => values,
            _ => &[],
        }
    }
    /// Read a `coEnum` member. The stored value always comes from the option
    /// table, so it always maps back to a variant.
    /// Overwrite one of the class's keys. Keys the class does not declare are
    /// ignored, as `StaticCache::optptr()` returns null for them upstream.
    pub fn set_option(&mut self, key: &str, value: ConfigOption) -> bool {
        if let Some(slot) = self.values.get_mut(key) {
            *slot = value;
            true
        } else {
            false
        }
    }

    fn enum_at<T: ConfigEnum>(&self, key: &str) -> T {
        let v = self.opt(key).get_int().unwrap_or(0);
        T::from_i32(v).unwrap_or_else(|| panic!("option `{key}`: enum value {v} out of range"))
    }

    // -- PrintObjectConfig ----
    /// `PrintObjectConfig::brim_object_gap` (`ConfigOptionFloat`).
    pub fn brim_object_gap(&self) -> f64 {
        self.opt("brim_object_gap").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::brim_use_efc_outline` (`ConfigOptionBool`).
    pub fn brim_use_efc_outline(&self) -> bool {
        self.opt("brim_use_efc_outline").get_bool().unwrap_or_default()
    }
    /// `PrintObjectConfig::brim_type` (`ConfigOptionEnum<BrimType>`).
    pub fn brim_type(&self) -> BrimType {
        self.enum_at("brim_type")
    }
    /// `PrintObjectConfig::brim_width` (`ConfigOptionFloat`).
    pub fn brim_width(&self) -> f64 {
        self.opt("brim_width").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::brim_ears_detection_length` (`ConfigOptionFloat`).
    pub fn brim_ears_detection_length(&self) -> f64 {
        self.opt("brim_ears_detection_length")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::brim_ears_max_angle` (`ConfigOptionFloat`).
    pub fn brim_ears_max_angle(&self) -> f64 {
        self.opt("brim_ears_max_angle").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::skirt_start_angle` (`ConfigOptionFloat`).
    pub fn skirt_start_angle(&self) -> f64 {
        self.opt("skirt_start_angle").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::bridge_no_support` (`ConfigOptionBool`).
    pub fn bridge_no_support(&self) -> bool {
        self.opt("bridge_no_support").get_bool().unwrap_or_default()
    }
    /// `PrintObjectConfig::elefant_foot_compensation` (`ConfigOptionFloat`).
    pub fn elefant_foot_compensation(&self) -> f64 {
        self.opt("elefant_foot_compensation")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::elefant_foot_compensation_layers` (`ConfigOptionInt`).
    pub fn elefant_foot_compensation_layers(&self) -> i32 {
        self.opt("elefant_foot_compensation_layers")
            .get_int()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::max_bridge_length` (`ConfigOptionFloat`).
    pub fn max_bridge_length(&self) -> f64 {
        self.opt("max_bridge_length").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::line_width` (`ConfigOptionFloatOrPercent`).
    pub fn line_width(&self) -> FloatOrPercent {
        match self.opt("line_width") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintObjectConfig::interface_shells` (`ConfigOptionBool`).
    pub fn interface_shells(&self) -> bool {
        self.opt("interface_shells").get_bool().unwrap_or_default()
    }
    /// `PrintObjectConfig::layer_height` (`ConfigOptionFloat`).
    pub fn layer_height(&self) -> f64 {
        self.opt("layer_height").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::mmu_segmented_region_max_width` (`ConfigOptionFloat`).
    pub fn mmu_segmented_region_max_width(&self) -> f64 {
        self.opt("mmu_segmented_region_max_width")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::mmu_segmented_region_interlocking_depth` (`ConfigOptionFloat`).
    pub fn mmu_segmented_region_interlocking_depth(&self) -> f64 {
        self.opt("mmu_segmented_region_interlocking_depth")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::raft_contact_distance` (`ConfigOptionFloat`).
    pub fn raft_contact_distance(&self) -> f64 {
        self.opt("raft_contact_distance").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::raft_expansion` (`ConfigOptionFloat`).
    pub fn raft_expansion(&self) -> f64 {
        self.opt("raft_expansion").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::raft_first_layer_density` (`ConfigOptionPercent`).
    pub fn raft_first_layer_density(&self) -> f64 {
        self.opt("raft_first_layer_density")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::raft_first_layer_expansion` (`ConfigOptionFloat`).
    pub fn raft_first_layer_expansion(&self) -> f64 {
        self.opt("raft_first_layer_expansion")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::raft_layers` (`ConfigOptionInt`).
    pub fn raft_layers(&self) -> i32 {
        self.opt("raft_layers").get_int().unwrap_or_default()
    }
    /// `PrintObjectConfig::seam_position` (`ConfigOptionEnum<SeamPosition>`).
    pub fn seam_position(&self) -> SeamPosition {
        self.enum_at("seam_position")
    }
    /// `PrintObjectConfig::staggered_inner_seams` (`ConfigOptionBool`).
    pub fn staggered_inner_seams(&self) -> bool {
        self.opt("staggered_inner_seams").get_bool().unwrap_or_default()
    }
    /// `PrintObjectConfig::slice_closing_radius` (`ConfigOptionFloat`).
    pub fn slice_closing_radius(&self) -> f64 {
        self.opt("slice_closing_radius").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::slicing_mode` (`ConfigOptionEnum<SlicingMode>`).
    pub fn slicing_mode(&self) -> SlicingMode {
        self.enum_at("slicing_mode")
    }
    /// `PrintObjectConfig::enable_support` (`ConfigOptionBool`).
    pub fn enable_support(&self) -> bool {
        self.opt("enable_support").get_bool().unwrap_or_default()
    }
    /// `PrintObjectConfig::support_type` (`ConfigOptionEnum<SupportType>`).
    pub fn support_type(&self) -> SupportType {
        self.enum_at("support_type")
    }
    /// `PrintObjectConfig::support_angle` (`ConfigOptionFloat`).
    pub fn support_angle(&self) -> f64 {
        self.opt("support_angle").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::support_on_build_plate_only` (`ConfigOptionBool`).
    pub fn support_on_build_plate_only(&self) -> bool {
        self.opt("support_on_build_plate_only")
            .get_bool()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::support_critical_regions_only` (`ConfigOptionBool`).
    pub fn support_critical_regions_only(&self) -> bool {
        self.opt("support_critical_regions_only")
            .get_bool()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::support_remove_small_overhang` (`ConfigOptionBool`).
    pub fn support_remove_small_overhang(&self) -> bool {
        self.opt("support_remove_small_overhang")
            .get_bool()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::support_top_z_distance` (`ConfigOptionFloat`).
    pub fn support_top_z_distance(&self) -> f64 {
        self.opt("support_top_z_distance").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::support_bottom_z_distance` (`ConfigOptionFloat`).
    pub fn support_bottom_z_distance(&self) -> f64 {
        self.opt("support_bottom_z_distance")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::enforce_support_layers` (`ConfigOptionInt`).
    pub fn enforce_support_layers(&self) -> i32 {
        self.opt("enforce_support_layers").get_int().unwrap_or_default()
    }
    /// `PrintObjectConfig::support_filament` (`ConfigOptionInt`).
    pub fn support_filament(&self) -> i32 {
        self.opt("support_filament").get_int().unwrap_or_default()
    }
    /// `PrintObjectConfig::support_line_width` (`ConfigOptionFloatOrPercent`).
    pub fn support_line_width(&self) -> FloatOrPercent {
        match self.opt("support_line_width") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintObjectConfig::support_interface_not_for_body` (`ConfigOptionBool`).
    pub fn support_interface_not_for_body(&self) -> bool {
        self.opt("support_interface_not_for_body")
            .get_bool()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::support_interface_loop_pattern` (`ConfigOptionBool`).
    pub fn support_interface_loop_pattern(&self) -> bool {
        self.opt("support_interface_loop_pattern")
            .get_bool()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::support_interface_filament` (`ConfigOptionInt`).
    pub fn support_interface_filament(&self) -> i32 {
        self.opt("support_interface_filament")
            .get_int()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::support_interface_top_layers` (`ConfigOptionInt`).
    pub fn support_interface_top_layers(&self) -> i32 {
        self.opt("support_interface_top_layers")
            .get_int()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::support_interface_bottom_layers` (`ConfigOptionInt`).
    pub fn support_interface_bottom_layers(&self) -> i32 {
        self.opt("support_interface_bottom_layers")
            .get_int()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::support_interface_spacing` (`ConfigOptionFloat`).
    pub fn support_interface_spacing(&self) -> f64 {
        self.opt("support_interface_spacing")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::support_interface_speed` (`ConfigOptionFloat`).
    pub fn support_interface_speed(&self) -> f64 {
        self.opt("support_interface_speed")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::support_base_pattern` (`ConfigOptionEnum<SupportMaterialPattern>`).
    pub fn support_base_pattern(&self) -> SupportMaterialPattern {
        self.enum_at("support_base_pattern")
    }
    /// `PrintObjectConfig::support_interface_pattern` (`ConfigOptionEnum<SupportMaterialInterfacePattern>`).
    pub fn support_interface_pattern(&self) -> SupportMaterialInterfacePattern {
        self.enum_at("support_interface_pattern")
    }
    /// `PrintObjectConfig::support_base_pattern_spacing` (`ConfigOptionFloat`).
    pub fn support_base_pattern_spacing(&self) -> f64 {
        self.opt("support_base_pattern_spacing")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::support_expansion` (`ConfigOptionFloat`).
    pub fn support_expansion(&self) -> f64 {
        self.opt("support_expansion").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::support_speed` (`ConfigOptionFloat`).
    pub fn support_speed(&self) -> f64 {
        self.opt("support_speed").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::support_style` (`ConfigOptionEnum<SupportMaterialStyle>`).
    pub fn support_style(&self) -> SupportMaterialStyle {
        self.enum_at("support_style")
    }
    /// `PrintObjectConfig::thick_bridges` (`ConfigOptionBool`).
    pub fn thick_bridges(&self) -> bool {
        self.opt("thick_bridges").get_bool().unwrap_or_default()
    }
    /// `PrintObjectConfig::thick_internal_bridges` (`ConfigOptionBool`).
    pub fn thick_internal_bridges(&self) -> bool {
        self.opt("thick_internal_bridges").get_bool().unwrap_or_default()
    }
    /// `PrintObjectConfig::dont_filter_internal_bridges` (`ConfigOptionEnum<InternalBridgeFilter>`).
    pub fn dont_filter_internal_bridges(&self) -> InternalBridgeFilter {
        self.enum_at("dont_filter_internal_bridges")
    }
    /// `PrintObjectConfig::enable_extra_bridge_layer` (`ConfigOptionEnum<EnableExtraBridgeLayer>`).
    pub fn enable_extra_bridge_layer(&self) -> EnableExtraBridgeLayer {
        self.enum_at("enable_extra_bridge_layer")
    }
    /// `PrintObjectConfig::internal_bridge_density` (`ConfigOptionPercent`).
    pub fn internal_bridge_density(&self) -> f64 {
        self.opt("internal_bridge_density")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::support_threshold_angle` (`ConfigOptionInt`).
    pub fn support_threshold_angle(&self) -> i32 {
        self.opt("support_threshold_angle").get_int().unwrap_or_default()
    }
    /// `PrintObjectConfig::support_threshold_overlap` (`ConfigOptionFloatOrPercent`).
    pub fn support_threshold_overlap(&self) -> FloatOrPercent {
        match self.opt("support_threshold_overlap") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintObjectConfig::support_object_xy_distance` (`ConfigOptionFloat`).
    pub fn support_object_xy_distance(&self) -> f64 {
        self.opt("support_object_xy_distance")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::support_object_first_layer_gap` (`ConfigOptionFloat`).
    pub fn support_object_first_layer_gap(&self) -> f64 {
        self.opt("support_object_first_layer_gap")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::support_ironing` (`ConfigOptionBool`).
    pub fn support_ironing(&self) -> bool {
        self.opt("support_ironing").get_bool().unwrap_or_default()
    }
    /// `PrintObjectConfig::support_ironing_pattern` (`ConfigOptionEnum<InfillPattern>`).
    pub fn support_ironing_pattern(&self) -> InfillPattern {
        self.enum_at("support_ironing_pattern")
    }
    /// `PrintObjectConfig::support_ironing_flow` (`ConfigOptionPercent`).
    pub fn support_ironing_flow(&self) -> f64 {
        self.opt("support_ironing_flow").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::support_ironing_spacing` (`ConfigOptionFloat`).
    pub fn support_ironing_spacing(&self) -> f64 {
        self.opt("support_ironing_spacing")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::xy_hole_compensation` (`ConfigOptionFloat`).
    pub fn xy_hole_compensation(&self) -> f64 {
        self.opt("xy_hole_compensation").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::xy_contour_compensation` (`ConfigOptionFloat`).
    pub fn xy_contour_compensation(&self) -> f64 {
        self.opt("xy_contour_compensation")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::flush_into_objects` (`ConfigOptionBool`).
    pub fn flush_into_objects(&self) -> bool {
        self.opt("flush_into_objects").get_bool().unwrap_or_default()
    }
    /// `PrintObjectConfig::flush_into_infill` (`ConfigOptionBool`).
    pub fn flush_into_infill(&self) -> bool {
        self.opt("flush_into_infill").get_bool().unwrap_or_default()
    }
    /// `PrintObjectConfig::flush_into_support` (`ConfigOptionBool`).
    pub fn flush_into_support(&self) -> bool {
        self.opt("flush_into_support").get_bool().unwrap_or_default()
    }
    /// `PrintObjectConfig::tree_support_branch_distance` (`ConfigOptionFloat`).
    pub fn tree_support_branch_distance(&self) -> f64 {
        self.opt("tree_support_branch_distance")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::tree_support_tip_diameter` (`ConfigOptionFloat`).
    pub fn tree_support_tip_diameter(&self) -> f64 {
        self.opt("tree_support_tip_diameter")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::tree_support_branch_diameter` (`ConfigOptionFloat`).
    pub fn tree_support_branch_diameter(&self) -> f64 {
        self.opt("tree_support_branch_diameter")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::tree_support_branch_angle` (`ConfigOptionFloat`).
    pub fn tree_support_branch_angle(&self) -> f64 {
        self.opt("tree_support_branch_angle")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::tree_support_branch_diameter_angle` (`ConfigOptionFloat`).
    pub fn tree_support_branch_diameter_angle(&self) -> f64 {
        self.opt("tree_support_branch_diameter_angle")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::tree_support_angle_slow` (`ConfigOptionFloat`).
    pub fn tree_support_angle_slow(&self) -> f64 {
        self.opt("tree_support_angle_slow")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::tree_support_wall_count` (`ConfigOptionInt`).
    pub fn tree_support_wall_count(&self) -> i32 {
        self.opt("tree_support_wall_count").get_int().unwrap_or_default()
    }
    /// `PrintObjectConfig::tree_support_auto_brim` (`ConfigOptionBool`).
    pub fn tree_support_auto_brim(&self) -> bool {
        self.opt("tree_support_auto_brim").get_bool().unwrap_or_default()
    }
    /// `PrintObjectConfig::tree_support_brim_width` (`ConfigOptionFloat`).
    pub fn tree_support_brim_width(&self) -> f64 {
        self.opt("tree_support_brim_width")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::detect_narrow_internal_solid_infill` (`ConfigOptionBool`).
    pub fn detect_narrow_internal_solid_infill(&self) -> bool {
        self.opt("detect_narrow_internal_solid_infill")
            .get_bool()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::support_bottom_interface_spacing` (`ConfigOptionFloat`).
    pub fn support_bottom_interface_spacing(&self) -> f64 {
        self.opt("support_bottom_interface_spacing")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::wall_generator` (`ConfigOptionEnum<PerimeterGeneratorType>`).
    pub fn wall_generator(&self) -> PerimeterGeneratorType {
        self.enum_at("wall_generator")
    }
    /// `PrintObjectConfig::wall_transition_length` (`ConfigOptionPercent`).
    pub fn wall_transition_length(&self) -> f64 {
        self.opt("wall_transition_length").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::wall_transition_filter_deviation` (`ConfigOptionPercent`).
    pub fn wall_transition_filter_deviation(&self) -> f64 {
        self.opt("wall_transition_filter_deviation")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::wall_transition_angle` (`ConfigOptionFloat`).
    pub fn wall_transition_angle(&self) -> f64 {
        self.opt("wall_transition_angle").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::wall_distribution_count` (`ConfigOptionInt`).
    pub fn wall_distribution_count(&self) -> i32 {
        self.opt("wall_distribution_count").get_int().unwrap_or_default()
    }
    /// `PrintObjectConfig::min_feature_size` (`ConfigOptionPercent`).
    pub fn min_feature_size(&self) -> f64 {
        self.opt("min_feature_size").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::initial_layer_min_bead_width` (`ConfigOptionPercent`).
    pub fn initial_layer_min_bead_width(&self) -> f64 {
        self.opt("initial_layer_min_bead_width")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::min_bead_width` (`ConfigOptionPercent`).
    pub fn min_bead_width(&self) -> f64 {
        self.opt("min_bead_width").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::make_overhang_printable_angle` (`ConfigOptionFloat`).
    pub fn make_overhang_printable_angle(&self) -> f64 {
        self.opt("make_overhang_printable_angle")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::make_overhang_printable_hole_size` (`ConfigOptionFloat`).
    pub fn make_overhang_printable_hole_size(&self) -> f64 {
        self.opt("make_overhang_printable_hole_size")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::tree_support_branch_distance_organic` (`ConfigOptionFloat`).
    pub fn tree_support_branch_distance_organic(&self) -> f64 {
        self.opt("tree_support_branch_distance_organic")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::tree_support_top_rate` (`ConfigOptionPercent`).
    pub fn tree_support_top_rate(&self) -> f64 {
        self.opt("tree_support_top_rate").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::tree_support_branch_diameter_organic` (`ConfigOptionFloat`).
    pub fn tree_support_branch_diameter_organic(&self) -> f64 {
        self.opt("tree_support_branch_diameter_organic")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::tree_support_branch_angle_organic` (`ConfigOptionFloat`).
    pub fn tree_support_branch_angle_organic(&self) -> f64 {
        self.opt("tree_support_branch_angle_organic")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::gap_fill_target` (`ConfigOptionEnum<GapFillTarget>`).
    pub fn gap_fill_target(&self) -> GapFillTarget {
        self.enum_at("gap_fill_target")
    }
    /// `PrintObjectConfig::min_length_factor` (`ConfigOptionFloat`).
    pub fn min_length_factor(&self) -> f64 {
        self.opt("min_length_factor").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::default_acceleration` (`ConfigOptionFloat`).
    pub fn default_acceleration(&self) -> f64 {
        self.opt("default_acceleration").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::outer_wall_acceleration` (`ConfigOptionFloat`).
    pub fn outer_wall_acceleration(&self) -> f64 {
        self.opt("outer_wall_acceleration")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::inner_wall_acceleration` (`ConfigOptionFloat`).
    pub fn inner_wall_acceleration(&self) -> f64 {
        self.opt("inner_wall_acceleration")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::top_surface_acceleration` (`ConfigOptionFloat`).
    pub fn top_surface_acceleration(&self) -> f64 {
        self.opt("top_surface_acceleration")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::initial_layer_acceleration` (`ConfigOptionFloat`).
    pub fn initial_layer_acceleration(&self) -> f64 {
        self.opt("initial_layer_acceleration")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::bridge_acceleration` (`ConfigOptionFloatOrPercent`).
    pub fn bridge_acceleration(&self) -> FloatOrPercent {
        match self.opt("bridge_acceleration") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintObjectConfig::travel_acceleration` (`ConfigOptionFloat`).
    pub fn travel_acceleration(&self) -> f64 {
        self.opt("travel_acceleration").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::sparse_infill_acceleration` (`ConfigOptionFloatOrPercent`).
    pub fn sparse_infill_acceleration(&self) -> FloatOrPercent {
        match self.opt("sparse_infill_acceleration") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintObjectConfig::internal_solid_infill_acceleration` (`ConfigOptionFloatOrPercent`).
    pub fn internal_solid_infill_acceleration(&self) -> FloatOrPercent {
        match self.opt("internal_solid_infill_acceleration") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintObjectConfig::default_jerk` (`ConfigOptionFloat`).
    pub fn default_jerk(&self) -> f64 {
        self.opt("default_jerk").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::outer_wall_jerk` (`ConfigOptionFloat`).
    pub fn outer_wall_jerk(&self) -> f64 {
        self.opt("outer_wall_jerk").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::inner_wall_jerk` (`ConfigOptionFloat`).
    pub fn inner_wall_jerk(&self) -> f64 {
        self.opt("inner_wall_jerk").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::infill_jerk` (`ConfigOptionFloat`).
    pub fn infill_jerk(&self) -> f64 {
        self.opt("infill_jerk").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::top_surface_jerk` (`ConfigOptionFloat`).
    pub fn top_surface_jerk(&self) -> f64 {
        self.opt("top_surface_jerk").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::initial_layer_jerk` (`ConfigOptionFloat`).
    pub fn initial_layer_jerk(&self) -> f64 {
        self.opt("initial_layer_jerk").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::travel_jerk` (`ConfigOptionFloat`).
    pub fn travel_jerk(&self) -> f64 {
        self.opt("travel_jerk").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::precise_z_height` (`ConfigOptionBool`).
    pub fn precise_z_height(&self) -> bool {
        self.opt("precise_z_height").get_bool().unwrap_or_default()
    }
    /// `PrintObjectConfig::default_junction_deviation` (`ConfigOptionFloat`).
    pub fn default_junction_deviation(&self) -> f64 {
        self.opt("default_junction_deviation")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::interlocking_beam` (`ConfigOptionBool`).
    pub fn interlocking_beam(&self) -> bool {
        self.opt("interlocking_beam").get_bool().unwrap_or_default()
    }
    /// `PrintObjectConfig::interlocking_beam_width` (`ConfigOptionFloat`).
    pub fn interlocking_beam_width(&self) -> f64 {
        self.opt("interlocking_beam_width")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::interlocking_orientation` (`ConfigOptionFloat`).
    pub fn interlocking_orientation(&self) -> f64 {
        self.opt("interlocking_orientation")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::interlocking_beam_layer_count` (`ConfigOptionInt`).
    pub fn interlocking_beam_layer_count(&self) -> i32 {
        self.opt("interlocking_beam_layer_count")
            .get_int()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::interlocking_depth` (`ConfigOptionInt`).
    pub fn interlocking_depth(&self) -> i32 {
        self.opt("interlocking_depth").get_int().unwrap_or_default()
    }
    /// `PrintObjectConfig::interlocking_boundary_avoidance` (`ConfigOptionInt`).
    pub fn interlocking_boundary_avoidance(&self) -> i32 {
        self.opt("interlocking_boundary_avoidance")
            .get_int()
            .unwrap_or_default()
    }
    /// `PrintObjectConfig::calib_flowrate_topinfill_special_order` (`ConfigOptionBool`).
    pub fn calib_flowrate_topinfill_special_order(&self) -> bool {
        self.opt("calib_flowrate_topinfill_special_order")
            .get_bool()
            .unwrap_or_default()
    }
    // -- PrintRegionConfig ----
    /// `PrintRegionConfig::print_extruder_id` (`ConfigOptionInts`).
    pub fn print_extruder_id(&self) -> &[i32] {
        self.ints("print_extruder_id")
    }
    /// `PrintRegionConfig::print_extruder_variant` (`ConfigOptionStrings`).
    pub fn print_extruder_variant(&self) -> &[String] {
        self.strings("print_extruder_variant")
    }
    /// `PrintRegionConfig::bottom_shell_layers` (`ConfigOptionInt`).
    pub fn bottom_shell_layers(&self) -> i32 {
        self.opt("bottom_shell_layers").get_int().unwrap_or_default()
    }
    /// `PrintRegionConfig::bottom_shell_thickness` (`ConfigOptionFloat`).
    pub fn bottom_shell_thickness(&self) -> f64 {
        self.opt("bottom_shell_thickness").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::bridge_angle` (`ConfigOptionFloat`).
    pub fn bridge_angle(&self) -> f64 {
        self.opt("bridge_angle").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::internal_bridge_angle` (`ConfigOptionFloat`).
    pub fn internal_bridge_angle(&self) -> f64 {
        self.opt("internal_bridge_angle").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::bridge_flow` (`ConfigOptionFloat`).
    pub fn bridge_flow(&self) -> f64 {
        self.opt("bridge_flow").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::internal_bridge_flow` (`ConfigOptionFloat`).
    pub fn internal_bridge_flow(&self) -> f64 {
        self.opt("internal_bridge_flow").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::bridge_speed` (`ConfigOptionFloat`).
    pub fn bridge_speed(&self) -> f64 {
        self.opt("bridge_speed").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::internal_bridge_speed` (`ConfigOptionFloatOrPercent`).
    pub fn internal_bridge_speed(&self) -> FloatOrPercent {
        match self.opt("internal_bridge_speed") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintRegionConfig::ensure_vertical_shell_thickness` (`ConfigOptionEnum<EnsureVerticalShellThickness>`).
    pub fn ensure_vertical_shell_thickness(&self) -> EnsureVerticalShellThickness {
        self.enum_at("ensure_vertical_shell_thickness")
    }
    /// `PrintRegionConfig::top_surface_density` (`ConfigOptionPercent`).
    pub fn top_surface_density(&self) -> f64 {
        self.opt("top_surface_density").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::bottom_surface_density` (`ConfigOptionPercent`).
    pub fn bottom_surface_density(&self) -> f64 {
        self.opt("bottom_surface_density").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::top_surface_pattern` (`ConfigOptionEnum<InfillPattern>`).
    pub fn top_surface_pattern(&self) -> InfillPattern {
        self.enum_at("top_surface_pattern")
    }
    /// `PrintRegionConfig::bottom_surface_pattern` (`ConfigOptionEnum<InfillPattern>`).
    pub fn bottom_surface_pattern(&self) -> InfillPattern {
        self.enum_at("bottom_surface_pattern")
    }
    /// `PrintRegionConfig::internal_solid_infill_pattern` (`ConfigOptionEnum<InfillPattern>`).
    pub fn internal_solid_infill_pattern(&self) -> InfillPattern {
        self.enum_at("internal_solid_infill_pattern")
    }
    /// `PrintRegionConfig::outer_wall_line_width` (`ConfigOptionFloatOrPercent`).
    pub fn outer_wall_line_width(&self) -> FloatOrPercent {
        match self.opt("outer_wall_line_width") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintRegionConfig::outer_wall_speed` (`ConfigOptionFloat`).
    pub fn outer_wall_speed(&self) -> f64 {
        self.opt("outer_wall_speed").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::infill_direction` (`ConfigOptionFloat`).
    pub fn infill_direction(&self) -> f64 {
        self.opt("infill_direction").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::solid_infill_direction` (`ConfigOptionFloat`).
    pub fn solid_infill_direction(&self) -> f64 {
        self.opt("solid_infill_direction").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::solid_infill_rotate_template` (`ConfigOptionString`).
    pub fn solid_infill_rotate_template(&self) -> &str {
        match self.opt("solid_infill_rotate_template") {
            ConfigOption::String(s) => s,
            _ => "",
        }
    }
    /// `PrintRegionConfig::symmetric_infill_y_axis` (`ConfigOptionBool`).
    pub fn symmetric_infill_y_axis(&self) -> bool {
        self.opt("symmetric_infill_y_axis").get_bool().unwrap_or_default()
    }
    /// `PrintRegionConfig::infill_shift_step` (`ConfigOptionFloat`).
    pub fn infill_shift_step(&self) -> f64 {
        self.opt("infill_shift_step").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::sparse_infill_rotate_template` (`ConfigOptionString`).
    pub fn sparse_infill_rotate_template(&self) -> &str {
        match self.opt("sparse_infill_rotate_template") {
            ConfigOption::String(s) => s,
            _ => "",
        }
    }
    /// `PrintRegionConfig::sparse_infill_density` (`ConfigOptionPercent`).
    pub fn sparse_infill_density(&self) -> f64 {
        self.opt("sparse_infill_density").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::sparse_infill_pattern` (`ConfigOptionEnum<InfillPattern>`).
    pub fn sparse_infill_pattern(&self) -> InfillPattern {
        self.enum_at("sparse_infill_pattern")
    }
    /// `PrintRegionConfig::lateral_lattice_angle_1` (`ConfigOptionFloat`).
    pub fn lateral_lattice_angle_1(&self) -> f64 {
        self.opt("lateral_lattice_angle_1")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintRegionConfig::lateral_lattice_angle_2` (`ConfigOptionFloat`).
    pub fn lateral_lattice_angle_2(&self) -> f64 {
        self.opt("lateral_lattice_angle_2")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintRegionConfig::infill_overhang_angle` (`ConfigOptionFloat`).
    pub fn infill_overhang_angle(&self) -> f64 {
        self.opt("infill_overhang_angle").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::align_infill_direction_to_model` (`ConfigOptionBool`).
    pub fn align_infill_direction_to_model(&self) -> bool {
        self.opt("align_infill_direction_to_model")
            .get_bool()
            .unwrap_or_default()
    }
    /// `PrintRegionConfig::extra_solid_infills` (`ConfigOptionString`).
    pub fn extra_solid_infills(&self) -> &str {
        match self.opt("extra_solid_infills") {
            ConfigOption::String(s) => s,
            _ => "",
        }
    }
    /// `PrintRegionConfig::fuzzy_skin` (`ConfigOptionEnum<FuzzySkinType>`).
    pub fn fuzzy_skin(&self) -> FuzzySkinType {
        self.enum_at("fuzzy_skin")
    }
    /// `PrintRegionConfig::fuzzy_skin_thickness` (`ConfigOptionFloat`).
    pub fn fuzzy_skin_thickness(&self) -> f64 {
        self.opt("fuzzy_skin_thickness").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::fuzzy_skin_point_distance` (`ConfigOptionFloat`).
    pub fn fuzzy_skin_point_distance(&self) -> f64 {
        self.opt("fuzzy_skin_point_distance")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintRegionConfig::fuzzy_skin_first_layer` (`ConfigOptionBool`).
    pub fn fuzzy_skin_first_layer(&self) -> bool {
        self.opt("fuzzy_skin_first_layer").get_bool().unwrap_or_default()
    }
    /// `PrintRegionConfig::fuzzy_skin_noise_type` (`ConfigOptionEnum<NoiseType>`).
    pub fn fuzzy_skin_noise_type(&self) -> NoiseType {
        self.enum_at("fuzzy_skin_noise_type")
    }
    /// `PrintRegionConfig::fuzzy_skin_mode` (`ConfigOptionEnum<FuzzySkinMode>`).
    pub fn fuzzy_skin_mode(&self) -> FuzzySkinMode {
        self.enum_at("fuzzy_skin_mode")
    }
    /// `PrintRegionConfig::fuzzy_skin_scale` (`ConfigOptionFloat`).
    pub fn fuzzy_skin_scale(&self) -> f64 {
        self.opt("fuzzy_skin_scale").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::fuzzy_skin_octaves` (`ConfigOptionInt`).
    pub fn fuzzy_skin_octaves(&self) -> i32 {
        self.opt("fuzzy_skin_octaves").get_int().unwrap_or_default()
    }
    /// `PrintRegionConfig::fuzzy_skin_persistence` (`ConfigOptionFloat`).
    pub fn fuzzy_skin_persistence(&self) -> f64 {
        self.opt("fuzzy_skin_persistence").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::gap_infill_speed` (`ConfigOptionFloat`).
    pub fn gap_infill_speed(&self) -> f64 {
        self.opt("gap_infill_speed").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::sparse_infill_filament` (`ConfigOptionInt`).
    pub fn sparse_infill_filament(&self) -> i32 {
        self.opt("sparse_infill_filament").get_int().unwrap_or_default()
    }
    /// `PrintRegionConfig::sparse_infill_line_width` (`ConfigOptionFloatOrPercent`).
    pub fn sparse_infill_line_width(&self) -> FloatOrPercent {
        match self.opt("sparse_infill_line_width") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintRegionConfig::infill_wall_overlap` (`ConfigOptionPercent`).
    pub fn infill_wall_overlap(&self) -> f64 {
        self.opt("infill_wall_overlap").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::top_bottom_infill_wall_overlap` (`ConfigOptionPercent`).
    pub fn top_bottom_infill_wall_overlap(&self) -> f64 {
        self.opt("top_bottom_infill_wall_overlap")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintRegionConfig::sparse_infill_speed` (`ConfigOptionFloat`).
    pub fn sparse_infill_speed(&self) -> f64 {
        self.opt("sparse_infill_speed").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::skeleton_infill_density` (`ConfigOptionPercent`).
    pub fn skeleton_infill_density(&self) -> f64 {
        self.opt("skeleton_infill_density")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintRegionConfig::skin_infill_density` (`ConfigOptionPercent`).
    pub fn skin_infill_density(&self) -> f64 {
        self.opt("skin_infill_density").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::infill_lock_depth` (`ConfigOptionFloat`).
    pub fn infill_lock_depth(&self) -> f64 {
        self.opt("infill_lock_depth").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::skin_infill_depth` (`ConfigOptionFloat`).
    pub fn skin_infill_depth(&self) -> f64 {
        self.opt("skin_infill_depth").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::skin_infill_line_width` (`ConfigOptionFloatOrPercent`).
    pub fn skin_infill_line_width(&self) -> FloatOrPercent {
        match self.opt("skin_infill_line_width") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintRegionConfig::skeleton_infill_line_width` (`ConfigOptionFloatOrPercent`).
    pub fn skeleton_infill_line_width(&self) -> FloatOrPercent {
        match self.opt("skeleton_infill_line_width") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintRegionConfig::infill_combination` (`ConfigOptionBool`).
    pub fn infill_combination(&self) -> bool {
        self.opt("infill_combination").get_bool().unwrap_or_default()
    }
    /// `PrintRegionConfig::infill_combination_max_layer_height` (`ConfigOptionFloatOrPercent`).
    pub fn infill_combination_max_layer_height(&self) -> FloatOrPercent {
        match self.opt("infill_combination_max_layer_height") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintRegionConfig::fill_multiline` (`ConfigOptionInt`).
    pub fn fill_multiline(&self) -> i32 {
        self.opt("fill_multiline").get_int().unwrap_or_default()
    }
    /// `PrintRegionConfig::ironing_type` (`ConfigOptionEnum<IroningType>`).
    pub fn ironing_type(&self) -> IroningType {
        self.enum_at("ironing_type")
    }
    /// `PrintRegionConfig::ironing_pattern` (`ConfigOptionEnum<InfillPattern>`).
    pub fn ironing_pattern(&self) -> InfillPattern {
        self.enum_at("ironing_pattern")
    }
    /// `PrintRegionConfig::ironing_flow` (`ConfigOptionPercent`).
    pub fn ironing_flow(&self) -> f64 {
        self.opt("ironing_flow").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::ironing_spacing` (`ConfigOptionFloat`).
    pub fn ironing_spacing(&self) -> f64 {
        self.opt("ironing_spacing").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::ironing_inset` (`ConfigOptionFloat`).
    pub fn ironing_inset(&self) -> f64 {
        self.opt("ironing_inset").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::ironing_direction` (`ConfigOptionFloat`).
    pub fn ironing_direction(&self) -> f64 {
        self.opt("ironing_direction").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::ironing_speed` (`ConfigOptionFloat`).
    pub fn ironing_speed(&self) -> f64 {
        self.opt("ironing_speed").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::ironing_angle` (`ConfigOptionFloat`).
    pub fn ironing_angle(&self) -> f64 {
        self.opt("ironing_angle").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::ironing_angle_fixed` (`ConfigOptionBool`).
    pub fn ironing_angle_fixed(&self) -> bool {
        self.opt("ironing_angle_fixed").get_bool().unwrap_or_default()
    }
    /// `PrintRegionConfig::filament_ironing_flow` (`ConfigOptionPercentsNullable`).
    pub fn filament_ironing_flow(&self) -> &[f64] {
        self.floats("filament_ironing_flow")
    }
    /// `PrintRegionConfig::filament_ironing_spacing` (`ConfigOptionFloatsNullable`).
    pub fn filament_ironing_spacing(&self) -> &[f64] {
        self.floats("filament_ironing_spacing")
    }
    /// `PrintRegionConfig::filament_ironing_inset` (`ConfigOptionFloatsNullable`).
    pub fn filament_ironing_inset(&self) -> &[f64] {
        self.floats("filament_ironing_inset")
    }
    /// `PrintRegionConfig::filament_ironing_speed` (`ConfigOptionFloatsNullable`).
    pub fn filament_ironing_speed(&self) -> &[f64] {
        self.floats("filament_ironing_speed")
    }
    /// `PrintRegionConfig::detect_overhang_wall` (`ConfigOptionBool`).
    pub fn detect_overhang_wall(&self) -> bool {
        self.opt("detect_overhang_wall").get_bool().unwrap_or_default()
    }
    /// `PrintRegionConfig::wall_filament` (`ConfigOptionInt`).
    pub fn wall_filament(&self) -> i32 {
        self.opt("wall_filament").get_int().unwrap_or_default()
    }
    /// `PrintRegionConfig::inner_wall_line_width` (`ConfigOptionFloatOrPercent`).
    pub fn inner_wall_line_width(&self) -> FloatOrPercent {
        match self.opt("inner_wall_line_width") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintRegionConfig::inner_wall_speed` (`ConfigOptionFloat`).
    pub fn inner_wall_speed(&self) -> f64 {
        self.opt("inner_wall_speed").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::wall_loops` (`ConfigOptionInt`).
    pub fn wall_loops(&self) -> i32 {
        self.opt("wall_loops").get_int().unwrap_or_default()
    }
    /// `PrintRegionConfig::alternate_extra_wall` (`ConfigOptionBool`).
    pub fn alternate_extra_wall(&self) -> bool {
        self.opt("alternate_extra_wall").get_bool().unwrap_or_default()
    }
    /// `PrintRegionConfig::minimum_sparse_infill_area` (`ConfigOptionFloat`).
    pub fn minimum_sparse_infill_area(&self) -> f64 {
        self.opt("minimum_sparse_infill_area")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintRegionConfig::solid_infill_filament` (`ConfigOptionInt`).
    pub fn solid_infill_filament(&self) -> i32 {
        self.opt("solid_infill_filament").get_int().unwrap_or_default()
    }
    /// `PrintRegionConfig::internal_solid_infill_line_width` (`ConfigOptionFloatOrPercent`).
    pub fn internal_solid_infill_line_width(&self) -> FloatOrPercent {
        match self.opt("internal_solid_infill_line_width") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintRegionConfig::internal_solid_infill_speed` (`ConfigOptionFloat`).
    pub fn internal_solid_infill_speed(&self) -> f64 {
        self.opt("internal_solid_infill_speed")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintRegionConfig::detect_thin_wall` (`ConfigOptionBool`).
    pub fn detect_thin_wall(&self) -> bool {
        self.opt("detect_thin_wall").get_bool().unwrap_or_default()
    }
    /// `PrintRegionConfig::top_surface_line_width` (`ConfigOptionFloatOrPercent`).
    pub fn top_surface_line_width(&self) -> FloatOrPercent {
        match self.opt("top_surface_line_width") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintRegionConfig::top_shell_layers` (`ConfigOptionInt`).
    pub fn top_shell_layers(&self) -> i32 {
        self.opt("top_shell_layers").get_int().unwrap_or_default()
    }
    /// `PrintRegionConfig::top_shell_thickness` (`ConfigOptionFloat`).
    pub fn top_shell_thickness(&self) -> f64 {
        self.opt("top_shell_thickness").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::top_surface_speed` (`ConfigOptionFloat`).
    pub fn top_surface_speed(&self) -> f64 {
        self.opt("top_surface_speed").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::enable_overhang_speed` (`ConfigOptionBool`).
    pub fn enable_overhang_speed(&self) -> bool {
        self.opt("enable_overhang_speed").get_bool().unwrap_or_default()
    }
    /// `PrintRegionConfig::overhang_1_4_speed` (`ConfigOptionFloatOrPercent`).
    pub fn overhang_1_4_speed(&self) -> FloatOrPercent {
        match self.opt("overhang_1_4_speed") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintRegionConfig::overhang_2_4_speed` (`ConfigOptionFloatOrPercent`).
    pub fn overhang_2_4_speed(&self) -> FloatOrPercent {
        match self.opt("overhang_2_4_speed") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintRegionConfig::overhang_3_4_speed` (`ConfigOptionFloatOrPercent`).
    pub fn overhang_3_4_speed(&self) -> FloatOrPercent {
        match self.opt("overhang_3_4_speed") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintRegionConfig::overhang_4_4_speed` (`ConfigOptionFloatOrPercent`).
    pub fn overhang_4_4_speed(&self) -> FloatOrPercent {
        match self.opt("overhang_4_4_speed") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintRegionConfig::only_one_wall_top` (`ConfigOptionBool`).
    pub fn only_one_wall_top(&self) -> bool {
        self.opt("only_one_wall_top").get_bool().unwrap_or_default()
    }
    /// `PrintRegionConfig::min_width_top_surface` (`ConfigOptionFloatOrPercent`).
    pub fn min_width_top_surface(&self) -> FloatOrPercent {
        match self.opt("min_width_top_surface") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintRegionConfig::only_one_wall_first_layer` (`ConfigOptionBool`).
    pub fn only_one_wall_first_layer(&self) -> bool {
        self.opt("only_one_wall_first_layer")
            .get_bool()
            .unwrap_or_default()
    }
    /// `PrintRegionConfig::print_flow_ratio` (`ConfigOptionFloat`).
    pub fn print_flow_ratio(&self) -> f64 {
        self.opt("print_flow_ratio").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::seam_gap` (`ConfigOptionFloatOrPercent`).
    pub fn seam_gap(&self) -> FloatOrPercent {
        match self.opt("seam_gap") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintRegionConfig::role_based_wipe_speed` (`ConfigOptionBool`).
    pub fn role_based_wipe_speed(&self) -> bool {
        self.opt("role_based_wipe_speed").get_bool().unwrap_or_default()
    }
    /// `PrintRegionConfig::wipe_speed` (`ConfigOptionFloatOrPercent`).
    pub fn wipe_speed(&self) -> FloatOrPercent {
        match self.opt("wipe_speed") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintRegionConfig::wipe_on_loops` (`ConfigOptionBool`).
    pub fn wipe_on_loops(&self) -> bool {
        self.opt("wipe_on_loops").get_bool().unwrap_or_default()
    }
    /// `PrintRegionConfig::wipe_before_external_loop` (`ConfigOptionBool`).
    pub fn wipe_before_external_loop(&self) -> bool {
        self.opt("wipe_before_external_loop")
            .get_bool()
            .unwrap_or_default()
    }
    /// `PrintRegionConfig::wall_infill_order` (`ConfigOptionEnum<WallInfillOrder>`).
    pub fn wall_infill_order(&self) -> WallInfillOrder {
        self.enum_at("wall_infill_order")
    }
    /// `PrintRegionConfig::precise_outer_wall` (`ConfigOptionBool`).
    pub fn precise_outer_wall(&self) -> bool {
        self.opt("precise_outer_wall").get_bool().unwrap_or_default()
    }
    /// `PrintRegionConfig::bridge_density` (`ConfigOptionPercent`).
    pub fn bridge_density(&self) -> f64 {
        self.opt("bridge_density").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::filter_out_gap_fill` (`ConfigOptionFloat`).
    pub fn filter_out_gap_fill(&self) -> f64 {
        self.opt("filter_out_gap_fill").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::small_perimeter_speed` (`ConfigOptionFloatOrPercent`).
    pub fn small_perimeter_speed(&self) -> FloatOrPercent {
        match self.opt("small_perimeter_speed") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintRegionConfig::small_perimeter_threshold` (`ConfigOptionFloat`).
    pub fn small_perimeter_threshold(&self) -> f64 {
        self.opt("small_perimeter_threshold")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintRegionConfig::top_solid_infill_flow_ratio` (`ConfigOptionFloat`).
    pub fn top_solid_infill_flow_ratio(&self) -> f64 {
        self.opt("top_solid_infill_flow_ratio")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintRegionConfig::bottom_solid_infill_flow_ratio` (`ConfigOptionFloat`).
    pub fn bottom_solid_infill_flow_ratio(&self) -> f64 {
        self.opt("bottom_solid_infill_flow_ratio")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintRegionConfig::infill_anchor` (`ConfigOptionFloatOrPercent`).
    pub fn infill_anchor(&self) -> FloatOrPercent {
        match self.opt("infill_anchor") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintRegionConfig::infill_anchor_max` (`ConfigOptionFloatOrPercent`).
    pub fn infill_anchor_max(&self) -> FloatOrPercent {
        match self.opt("infill_anchor_max") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintRegionConfig::make_overhang_printable` (`ConfigOptionBool`).
    pub fn make_overhang_printable(&self) -> bool {
        self.opt("make_overhang_printable").get_bool().unwrap_or_default()
    }
    /// `PrintRegionConfig::extra_perimeters_on_overhangs` (`ConfigOptionBool`).
    pub fn extra_perimeters_on_overhangs(&self) -> bool {
        self.opt("extra_perimeters_on_overhangs")
            .get_bool()
            .unwrap_or_default()
    }
    /// `PrintRegionConfig::slowdown_for_curled_perimeters` (`ConfigOptionBool`).
    pub fn slowdown_for_curled_perimeters(&self) -> bool {
        self.opt("slowdown_for_curled_perimeters")
            .get_bool()
            .unwrap_or_default()
    }
    /// `PrintRegionConfig::hole_to_polyhole` (`ConfigOptionBool`).
    pub fn hole_to_polyhole(&self) -> bool {
        self.opt("hole_to_polyhole").get_bool().unwrap_or_default()
    }
    /// `PrintRegionConfig::hole_to_polyhole_threshold` (`ConfigOptionFloatOrPercent`).
    pub fn hole_to_polyhole_threshold(&self) -> FloatOrPercent {
        match self.opt("hole_to_polyhole_threshold") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintRegionConfig::hole_to_polyhole_twisted` (`ConfigOptionBool`).
    pub fn hole_to_polyhole_twisted(&self) -> bool {
        self.opt("hole_to_polyhole_twisted")
            .get_bool()
            .unwrap_or_default()
    }
    /// `PrintRegionConfig::overhang_reverse` (`ConfigOptionBool`).
    pub fn overhang_reverse(&self) -> bool {
        self.opt("overhang_reverse").get_bool().unwrap_or_default()
    }
    /// `PrintRegionConfig::overhang_reverse_internal_only` (`ConfigOptionBool`).
    pub fn overhang_reverse_internal_only(&self) -> bool {
        self.opt("overhang_reverse_internal_only")
            .get_bool()
            .unwrap_or_default()
    }
    /// `PrintRegionConfig::overhang_reverse_threshold` (`ConfigOptionFloatOrPercent`).
    pub fn overhang_reverse_threshold(&self) -> FloatOrPercent {
        match self.opt("overhang_reverse_threshold") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintRegionConfig::counterbore_hole_bridging` (`ConfigOptionEnum<CounterboreHoleBridgingOption>`).
    pub fn counterbore_hole_bridging(&self) -> CounterboreHoleBridgingOption {
        self.enum_at("counterbore_hole_bridging")
    }
    /// `PrintRegionConfig::wall_sequence` (`ConfigOptionEnum<WallSequence>`).
    pub fn wall_sequence(&self) -> WallSequence {
        self.enum_at("wall_sequence")
    }
    /// `PrintRegionConfig::is_infill_first` (`ConfigOptionBool`).
    pub fn is_infill_first(&self) -> bool {
        self.opt("is_infill_first").get_bool().unwrap_or_default()
    }
    /// `PrintRegionConfig::small_area_infill_flow_compensation` (`ConfigOptionBool`).
    pub fn small_area_infill_flow_compensation(&self) -> bool {
        self.opt("small_area_infill_flow_compensation")
            .get_bool()
            .unwrap_or_default()
    }
    /// `PrintRegionConfig::wall_direction` (`ConfigOptionEnum<WallDirection>`).
    pub fn wall_direction(&self) -> WallDirection {
        self.enum_at("wall_direction")
    }
    /// `PrintObjectConfig::set_other_flow_ratios` (`ConfigOptionBool`).
    pub fn set_other_flow_ratios(&self) -> bool {
        self.opt("set_other_flow_ratios").get_bool().unwrap_or_default()
    }
    /// `PrintRegionConfig::first_layer_flow_ratio` (`ConfigOptionFloat`).
    pub fn first_layer_flow_ratio(&self) -> f64 {
        self.opt("first_layer_flow_ratio").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::outer_wall_flow_ratio` (`ConfigOptionFloat`).
    pub fn outer_wall_flow_ratio(&self) -> f64 {
        self.opt("outer_wall_flow_ratio").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::inner_wall_flow_ratio` (`ConfigOptionFloat`).
    pub fn inner_wall_flow_ratio(&self) -> f64 {
        self.opt("inner_wall_flow_ratio").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::overhang_flow_ratio` (`ConfigOptionFloat`).
    pub fn overhang_flow_ratio(&self) -> f64 {
        self.opt("overhang_flow_ratio").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::sparse_infill_flow_ratio` (`ConfigOptionFloat`).
    pub fn sparse_infill_flow_ratio(&self) -> f64 {
        self.opt("sparse_infill_flow_ratio")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintRegionConfig::internal_solid_infill_flow_ratio` (`ConfigOptionFloat`).
    pub fn internal_solid_infill_flow_ratio(&self) -> f64 {
        self.opt("internal_solid_infill_flow_ratio")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintRegionConfig::gap_fill_flow_ratio` (`ConfigOptionFloat`).
    pub fn gap_fill_flow_ratio(&self) -> f64 {
        self.opt("gap_fill_flow_ratio").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::support_flow_ratio` (`ConfigOptionFloat`).
    pub fn support_flow_ratio(&self) -> f64 {
        self.opt("support_flow_ratio").get_float().unwrap_or_default()
    }
    /// `PrintObjectConfig::support_interface_flow_ratio` (`ConfigOptionFloat`).
    pub fn support_interface_flow_ratio(&self) -> f64 {
        self.opt("support_interface_flow_ratio")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintRegionConfig::seam_slope_type` (`ConfigOptionEnum<SeamScarfType>`).
    pub fn seam_slope_type(&self) -> SeamScarfType {
        self.enum_at("seam_slope_type")
    }
    /// `PrintRegionConfig::seam_slope_conditional` (`ConfigOptionBool`).
    pub fn seam_slope_conditional(&self) -> bool {
        self.opt("seam_slope_conditional").get_bool().unwrap_or_default()
    }
    /// `PrintRegionConfig::scarf_angle_threshold` (`ConfigOptionInt`).
    pub fn scarf_angle_threshold(&self) -> i32 {
        self.opt("scarf_angle_threshold").get_int().unwrap_or_default()
    }
    /// `PrintRegionConfig::seam_slope_start_height` (`ConfigOptionFloatOrPercent`).
    pub fn seam_slope_start_height(&self) -> FloatOrPercent {
        match self.opt("seam_slope_start_height") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintRegionConfig::seam_slope_entire_loop` (`ConfigOptionBool`).
    pub fn seam_slope_entire_loop(&self) -> bool {
        self.opt("seam_slope_entire_loop").get_bool().unwrap_or_default()
    }
    /// `PrintRegionConfig::seam_slope_min_length` (`ConfigOptionFloat`).
    pub fn seam_slope_min_length(&self) -> f64 {
        self.opt("seam_slope_min_length").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::seam_slope_steps` (`ConfigOptionInt`).
    pub fn seam_slope_steps(&self) -> i32 {
        self.opt("seam_slope_steps").get_int().unwrap_or_default()
    }
    /// `PrintRegionConfig::seam_slope_inner_walls` (`ConfigOptionBool`).
    pub fn seam_slope_inner_walls(&self) -> bool {
        self.opt("seam_slope_inner_walls").get_bool().unwrap_or_default()
    }
    /// `PrintRegionConfig::scarf_joint_speed` (`ConfigOptionFloatOrPercent`).
    pub fn scarf_joint_speed(&self) -> FloatOrPercent {
        match self.opt("scarf_joint_speed") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintRegionConfig::scarf_joint_flow_ratio` (`ConfigOptionFloat`).
    pub fn scarf_joint_flow_ratio(&self) -> f64 {
        self.opt("scarf_joint_flow_ratio").get_float().unwrap_or_default()
    }
    /// `PrintRegionConfig::scarf_overhang_threshold` (`ConfigOptionPercent`).
    pub fn scarf_overhang_threshold(&self) -> f64 {
        self.opt("scarf_overhang_threshold")
            .get_float()
            .unwrap_or_default()
    }
    // -- MachineEnvelopeConfig ----
    /// `MachineEnvelopeConfig::emit_machine_limits_to_gcode` (`ConfigOptionBool`).
    pub fn emit_machine_limits_to_gcode(&self) -> bool {
        self.opt("emit_machine_limits_to_gcode")
            .get_bool()
            .unwrap_or_default()
    }
    /// `MachineEnvelopeConfig::machine_max_acceleration_x` (`ConfigOptionFloats`).
    pub fn machine_max_acceleration_x(&self) -> &[f64] {
        self.floats("machine_max_acceleration_x")
    }
    /// `MachineEnvelopeConfig::machine_max_acceleration_y` (`ConfigOptionFloats`).
    pub fn machine_max_acceleration_y(&self) -> &[f64] {
        self.floats("machine_max_acceleration_y")
    }
    /// `MachineEnvelopeConfig::machine_max_acceleration_z` (`ConfigOptionFloats`).
    pub fn machine_max_acceleration_z(&self) -> &[f64] {
        self.floats("machine_max_acceleration_z")
    }
    /// `MachineEnvelopeConfig::machine_max_acceleration_e` (`ConfigOptionFloats`).
    pub fn machine_max_acceleration_e(&self) -> &[f64] {
        self.floats("machine_max_acceleration_e")
    }
    /// `MachineEnvelopeConfig::machine_max_speed_x` (`ConfigOptionFloats`).
    pub fn machine_max_speed_x(&self) -> &[f64] {
        self.floats("machine_max_speed_x")
    }
    /// `MachineEnvelopeConfig::machine_max_speed_y` (`ConfigOptionFloats`).
    pub fn machine_max_speed_y(&self) -> &[f64] {
        self.floats("machine_max_speed_y")
    }
    /// `MachineEnvelopeConfig::machine_max_speed_z` (`ConfigOptionFloats`).
    pub fn machine_max_speed_z(&self) -> &[f64] {
        self.floats("machine_max_speed_z")
    }
    /// `MachineEnvelopeConfig::machine_max_speed_e` (`ConfigOptionFloats`).
    pub fn machine_max_speed_e(&self) -> &[f64] {
        self.floats("machine_max_speed_e")
    }
    /// `MachineEnvelopeConfig::machine_max_acceleration_extruding` (`ConfigOptionFloats`).
    pub fn machine_max_acceleration_extruding(&self) -> &[f64] {
        self.floats("machine_max_acceleration_extruding")
    }
    /// `MachineEnvelopeConfig::machine_max_acceleration_retracting` (`ConfigOptionFloats`).
    pub fn machine_max_acceleration_retracting(&self) -> &[f64] {
        self.floats("machine_max_acceleration_retracting")
    }
    /// `MachineEnvelopeConfig::machine_max_acceleration_travel` (`ConfigOptionFloats`).
    pub fn machine_max_acceleration_travel(&self) -> &[f64] {
        self.floats("machine_max_acceleration_travel")
    }
    /// `MachineEnvelopeConfig::machine_max_jerk_x` (`ConfigOptionFloats`).
    pub fn machine_max_jerk_x(&self) -> &[f64] {
        self.floats("machine_max_jerk_x")
    }
    /// `MachineEnvelopeConfig::machine_max_jerk_y` (`ConfigOptionFloats`).
    pub fn machine_max_jerk_y(&self) -> &[f64] {
        self.floats("machine_max_jerk_y")
    }
    /// `MachineEnvelopeConfig::machine_max_jerk_z` (`ConfigOptionFloats`).
    pub fn machine_max_jerk_z(&self) -> &[f64] {
        self.floats("machine_max_jerk_z")
    }
    /// `MachineEnvelopeConfig::machine_max_jerk_e` (`ConfigOptionFloats`).
    pub fn machine_max_jerk_e(&self) -> &[f64] {
        self.floats("machine_max_jerk_e")
    }
    /// `MachineEnvelopeConfig::machine_max_junction_deviation` (`ConfigOptionFloats`).
    pub fn machine_max_junction_deviation(&self) -> &[f64] {
        self.floats("machine_max_junction_deviation")
    }
    /// `MachineEnvelopeConfig::machine_min_travel_rate` (`ConfigOptionFloats`).
    pub fn machine_min_travel_rate(&self) -> &[f64] {
        self.floats("machine_min_travel_rate")
    }
    /// `MachineEnvelopeConfig::machine_min_extruding_rate` (`ConfigOptionFloats`).
    pub fn machine_min_extruding_rate(&self) -> &[f64] {
        self.floats("machine_min_extruding_rate")
    }
    /// `MachineEnvelopeConfig::resonance_avoidance` (`ConfigOptionBool`).
    pub fn resonance_avoidance(&self) -> bool {
        self.opt("resonance_avoidance").get_bool().unwrap_or_default()
    }
    /// `MachineEnvelopeConfig::min_resonance_avoidance_speed` (`ConfigOptionFloat`).
    pub fn min_resonance_avoidance_speed(&self) -> f64 {
        self.opt("min_resonance_avoidance_speed")
            .get_float()
            .unwrap_or_default()
    }
    /// `MachineEnvelopeConfig::max_resonance_avoidance_speed` (`ConfigOptionFloat`).
    pub fn max_resonance_avoidance_speed(&self) -> f64 {
        self.opt("max_resonance_avoidance_speed")
            .get_float()
            .unwrap_or_default()
    }
    // -- GCodeConfig ----
    /// `GCodeConfig::before_layer_change_gcode` (`ConfigOptionString`).
    pub fn before_layer_change_gcode(&self) -> &str {
        match self.opt("before_layer_change_gcode") {
            ConfigOption::String(s) => s,
            _ => "",
        }
    }
    /// `GCodeConfig::printing_by_object_gcode` (`ConfigOptionString`).
    pub fn printing_by_object_gcode(&self) -> &str {
        match self.opt("printing_by_object_gcode") {
            ConfigOption::String(s) => s,
            _ => "",
        }
    }
    /// `GCodeConfig::deretraction_speed` (`ConfigOptionFloats`).
    pub fn deretraction_speed(&self) -> &[f64] {
        self.floats("deretraction_speed")
    }
    /// `GCodeConfig::enable_arc_fitting` (`ConfigOptionBool`).
    pub fn enable_arc_fitting(&self) -> bool {
        self.opt("enable_arc_fitting").get_bool().unwrap_or_default()
    }
    /// `GCodeConfig::machine_end_gcode` (`ConfigOptionString`).
    pub fn machine_end_gcode(&self) -> &str {
        match self.opt("machine_end_gcode") {
            ConfigOption::String(s) => s,
            _ => "",
        }
    }
    /// `GCodeConfig::filament_end_gcode` (`ConfigOptionStrings`).
    pub fn filament_end_gcode(&self) -> &[String] {
        self.strings("filament_end_gcode")
    }
    /// `GCodeConfig::filament_flow_ratio` (`ConfigOptionFloatsNullable`).
    pub fn filament_flow_ratio(&self) -> &[f64] {
        self.floats("filament_flow_ratio")
    }
    /// `GCodeConfig::enable_pressure_advance` (`ConfigOptionBools`).
    pub fn enable_pressure_advance(&self) -> &[u8] {
        self.bools("enable_pressure_advance")
    }
    /// `GCodeConfig::pressure_advance` (`ConfigOptionFloats`).
    pub fn pressure_advance(&self) -> &[f64] {
        self.floats("pressure_advance")
    }
    /// `GCodeConfig::adaptive_pressure_advance` (`ConfigOptionBools`).
    pub fn adaptive_pressure_advance(&self) -> &[u8] {
        self.bools("adaptive_pressure_advance")
    }
    /// `GCodeConfig::adaptive_pressure_advance_overhangs` (`ConfigOptionBools`).
    pub fn adaptive_pressure_advance_overhangs(&self) -> &[u8] {
        self.bools("adaptive_pressure_advance_overhangs")
    }
    /// `GCodeConfig::adaptive_pressure_advance_model` (`ConfigOptionStrings`).
    pub fn adaptive_pressure_advance_model(&self) -> &[String] {
        self.strings("adaptive_pressure_advance_model")
    }
    /// `GCodeConfig::adaptive_pressure_advance_bridges` (`ConfigOptionFloats`).
    pub fn adaptive_pressure_advance_bridges(&self) -> &[f64] {
        self.floats("adaptive_pressure_advance_bridges")
    }
    /// `GCodeConfig::fan_kickstart` (`ConfigOptionFloat`).
    pub fn fan_kickstart(&self) -> f64 {
        self.opt("fan_kickstart").get_float().unwrap_or_default()
    }
    /// `GCodeConfig::fan_speedup_overhangs` (`ConfigOptionBool`).
    pub fn fan_speedup_overhangs(&self) -> bool {
        self.opt("fan_speedup_overhangs").get_bool().unwrap_or_default()
    }
    /// `GCodeConfig::fan_speedup_time` (`ConfigOptionFloat`).
    pub fn fan_speedup_time(&self) -> f64 {
        self.opt("fan_speedup_time").get_float().unwrap_or_default()
    }
    /// `GCodeConfig::filament_diameter` (`ConfigOptionFloats`).
    pub fn filament_diameter(&self) -> &[f64] {
        self.floats("filament_diameter")
    }
    /// `GCodeConfig::filament_adaptive_volumetric_speed` (`ConfigOptionBoolsNullable`).
    pub fn filament_adaptive_volumetric_speed(&self) -> &[u8] {
        self.bools("filament_adaptive_volumetric_speed")
    }
    /// `GCodeConfig::volumetric_speed_coefficients` (`ConfigOptionStrings`).
    pub fn volumetric_speed_coefficients(&self) -> &[String] {
        self.strings("volumetric_speed_coefficients")
    }
    /// `GCodeConfig::filament_adhesiveness_category` (`ConfigOptionInts`).
    pub fn filament_adhesiveness_category(&self) -> &[i32] {
        self.ints("filament_adhesiveness_category")
    }
    /// `GCodeConfig::filament_density` (`ConfigOptionFloats`).
    pub fn filament_density(&self) -> &[f64] {
        self.floats("filament_density")
    }
    /// `GCodeConfig::filament_type` (`ConfigOptionStrings`).
    pub fn filament_type(&self) -> &[String] {
        self.strings("filament_type")
    }
    /// `GCodeConfig::filament_soluble` (`ConfigOptionBools`).
    pub fn filament_soluble(&self) -> &[u8] {
        self.bools("filament_soluble")
    }
    /// `GCodeConfig::filament_ids` (`ConfigOptionStrings`).
    pub fn filament_ids(&self) -> &[String] {
        self.strings("filament_ids")
    }
    /// `GCodeConfig::filament_colour` (`ConfigOptionStrings`).
    pub fn filament_colour(&self) -> &[String] {
        self.strings("filament_colour")
    }
    /// `GCodeConfig::filament_vendor` (`ConfigOptionStrings`).
    pub fn filament_vendor(&self) -> &[String] {
        self.strings("filament_vendor")
    }
    /// `GCodeConfig::filament_is_support` (`ConfigOptionBools`).
    pub fn filament_is_support(&self) -> &[u8] {
        self.bools("filament_is_support")
    }
    /// `GCodeConfig::filament_printable` (`ConfigOptionInts`).
    pub fn filament_printable(&self) -> &[i32] {
        self.ints("filament_printable")
    }
    /// `GCodeConfig::filament_change_length` (`ConfigOptionFloats`).
    pub fn filament_change_length(&self) -> &[f64] {
        self.floats("filament_change_length")
    }
    /// `GCodeConfig::filament_cost` (`ConfigOptionFloats`).
    pub fn filament_cost(&self) -> &[f64] {
        self.floats("filament_cost")
    }
    /// `GCodeConfig::default_filament_colour` (`ConfigOptionStrings`).
    pub fn default_filament_colour(&self) -> &[String] {
        self.strings("default_filament_colour")
    }
    /// `GCodeConfig::temperature_vitrification` (`ConfigOptionInts`).
    pub fn temperature_vitrification(&self) -> &[i32] {
        self.ints("temperature_vitrification")
    }
    /// `GCodeConfig::filament_max_volumetric_speed` (`ConfigOptionFloats`).
    pub fn filament_max_volumetric_speed(&self) -> &[f64] {
        self.floats("filament_max_volumetric_speed")
    }
    /// `GCodeConfig::required_nozzle_HRC` (`ConfigOptionInts`).
    #[allow(non_snake_case)] // upstream member name
    pub fn required_nozzle_HRC(&self) -> &[i32] {
        self.ints("required_nozzle_HRC")
    }
    /// `GCodeConfig::filament_map_mode` (`ConfigOptionEnum<FilamentMapMode>`).
    pub fn filament_map_mode(&self) -> FilamentMapMode {
        self.enum_at("filament_map_mode")
    }
    /// `GCodeConfig::filament_map` (`ConfigOptionInts`).
    pub fn filament_map(&self) -> &[i32] {
        self.ints("filament_map")
    }
    /// `GCodeConfig::filament_extruder_variant` (`ConfigOptionStrings`).
    pub fn filament_extruder_variant(&self) -> &[String] {
        self.strings("filament_extruder_variant")
    }
    /// `GCodeConfig::bed_temperature_formula` (`ConfigOptionEnum<BedTempFormula>`).
    pub fn bed_temperature_formula(&self) -> BedTempFormula {
        self.enum_at("bed_temperature_formula")
    }
    /// `GCodeConfig::physical_extruder_map` (`ConfigOptionInts`).
    pub fn physical_extruder_map(&self) -> &[i32] {
        self.ints("physical_extruder_map")
    }
    /// `GCodeConfig::nozzle_flush_dataset` (`ConfigOptionIntsNullable`).
    pub fn nozzle_flush_dataset(&self) -> &[i32] {
        self.ints("nozzle_flush_dataset")
    }
    /// `GCodeConfig::filament_flush_volumetric_speed` (`ConfigOptionFloatsNullable`).
    pub fn filament_flush_volumetric_speed(&self) -> &[f64] {
        self.floats("filament_flush_volumetric_speed")
    }
    /// `GCodeConfig::filament_flush_temp` (`ConfigOptionIntsNullable`).
    pub fn filament_flush_temp(&self) -> &[i32] {
        self.ints("filament_flush_temp")
    }
    /// `GCodeConfig::scan_first_layer` (`ConfigOptionBool`).
    pub fn scan_first_layer(&self) -> bool {
        self.opt("scan_first_layer").get_bool().unwrap_or_default()
    }
    /// `GCodeConfig::enable_power_loss_recovery`
    /// (`ConfigOptionEnum<PowerLossRecoveryMode>`).
    ///
    /// Was a `ConfigOptionBool` before v2.3.2; see `print_config::legacy` for
    /// the migration of the old `0`/`1` text.
    pub fn enable_power_loss_recovery(&self) -> PowerLossRecoveryMode {
        self.enum_at("enable_power_loss_recovery")
    }
    /// `GCodeConfig::enable_wrapping_detection` (`ConfigOptionBool`).
    pub fn enable_wrapping_detection(&self) -> bool {
        self.opt("enable_wrapping_detection")
            .get_bool()
            .unwrap_or_default()
    }
    /// `GCodeConfig::wrapping_detection_layers` (`ConfigOptionInt`).
    pub fn wrapping_detection_layers(&self) -> i32 {
        self.opt("wrapping_detection_layers")
            .get_int()
            .unwrap_or_default()
    }
    /// `GCodeConfig::wrapping_exclude_area` (`ConfigOptionPoints`).
    pub fn wrapping_exclude_area(&self) -> &[Vec2d] {
        self.points("wrapping_exclude_area")
    }
    /// `GCodeConfig::thumbnail_size` (`ConfigOptionPoints`).
    pub fn thumbnail_size(&self) -> &[Vec2d] {
        self.points("thumbnail_size")
    }
    /// `GCodeConfig::gcode_add_line_number` (`ConfigOptionBool`).
    pub fn gcode_add_line_number(&self) -> bool {
        self.opt("gcode_add_line_number").get_bool().unwrap_or_default()
    }
    /// `GCodeConfig::bbl_bed_temperature_gcode` (`ConfigOptionBool`).
    pub fn bbl_bed_temperature_gcode(&self) -> bool {
        self.opt("bbl_bed_temperature_gcode")
            .get_bool()
            .unwrap_or_default()
    }
    /// `GCodeConfig::gcode_flavor` (`ConfigOptionEnum<GCodeFlavor>`).
    pub fn gcode_flavor(&self) -> GCodeFlavor {
        self.enum_at("gcode_flavor")
    }
    /// `GCodeConfig::time_cost` (`ConfigOptionFloat`).
    pub fn time_cost(&self) -> f64 {
        self.opt("time_cost").get_float().unwrap_or_default()
    }
    /// `GCodeConfig::layer_change_gcode` (`ConfigOptionString`).
    pub fn layer_change_gcode(&self) -> &str {
        match self.opt("layer_change_gcode") {
            ConfigOption::String(s) => s,
            _ => "",
        }
    }
    /// `GCodeConfig::time_lapse_gcode` (`ConfigOptionString`).
    pub fn time_lapse_gcode(&self) -> &str {
        match self.opt("time_lapse_gcode") {
            ConfigOption::String(s) => s,
            _ => "",
        }
    }
    /// `GCodeConfig::wrapping_detection_gcode` (`ConfigOptionString`).
    pub fn wrapping_detection_gcode(&self) -> &str {
        match self.opt("wrapping_detection_gcode") {
            ConfigOption::String(s) => s,
            _ => "",
        }
    }
    /// `GCodeConfig::max_volumetric_extrusion_rate_slope` (`ConfigOptionFloat`).
    pub fn max_volumetric_extrusion_rate_slope(&self) -> f64 {
        self.opt("max_volumetric_extrusion_rate_slope")
            .get_float()
            .unwrap_or_default()
    }
    /// `GCodeConfig::max_volumetric_extrusion_rate_slope_segment_length` (`ConfigOptionFloat`).
    pub fn max_volumetric_extrusion_rate_slope_segment_length(&self) -> f64 {
        self.opt("max_volumetric_extrusion_rate_slope_segment_length")
            .get_float()
            .unwrap_or_default()
    }
    /// `GCodeConfig::extrusion_rate_smoothing_external_perimeter_only` (`ConfigOptionBool`).
    pub fn extrusion_rate_smoothing_external_perimeter_only(&self) -> bool {
        self.opt("extrusion_rate_smoothing_external_perimeter_only")
            .get_bool()
            .unwrap_or_default()
    }
    /// `GCodeConfig::retract_before_wipe` (`ConfigOptionPercents`).
    pub fn retract_before_wipe(&self) -> &[f64] {
        self.floats("retract_before_wipe")
    }
    /// `GCodeConfig::retraction_length` (`ConfigOptionFloats`).
    pub fn retraction_length(&self) -> &[f64] {
        self.floats("retraction_length")
    }
    /// `GCodeConfig::retract_length_toolchange` (`ConfigOptionFloats`).
    pub fn retract_length_toolchange(&self) -> &[f64] {
        self.floats("retract_length_toolchange")
    }
    /// `GCodeConfig::enable_long_retraction_when_cut` (`ConfigOptionInt`).
    pub fn enable_long_retraction_when_cut(&self) -> i32 {
        self.opt("enable_long_retraction_when_cut")
            .get_int()
            .unwrap_or_default()
    }
    /// `GCodeConfig::retraction_distances_when_cut` (`ConfigOptionFloats`).
    pub fn retraction_distances_when_cut(&self) -> &[f64] {
        self.floats("retraction_distances_when_cut")
    }
    /// `GCodeConfig::long_retractions_when_cut` (`ConfigOptionBools`).
    pub fn long_retractions_when_cut(&self) -> &[u8] {
        self.bools("long_retractions_when_cut")
    }
    /// `GCodeConfig::retraction_distances_when_ec` (`ConfigOptionFloatsNullable`).
    pub fn retraction_distances_when_ec(&self) -> &[f64] {
        self.floats("retraction_distances_when_ec")
    }
    /// `GCodeConfig::long_retractions_when_ec` (`ConfigOptionBoolsNullable`).
    pub fn long_retractions_when_ec(&self) -> &[u8] {
        self.bools("long_retractions_when_ec")
    }
    /// `GCodeConfig::z_hop` (`ConfigOptionFloats`).
    pub fn z_hop(&self) -> &[f64] {
        self.floats("z_hop")
    }
    /// `GCodeConfig::z_hop_types` (`ConfigOptionEnumsGeneric`).
    pub fn z_hop_types(&self) -> &[i32] {
        self.ints("z_hop_types")
    }
    /// `GCodeConfig::travel_slope` (`ConfigOptionFloats`).
    pub fn travel_slope(&self) -> &[f64] {
        self.floats("travel_slope")
    }
    /// `GCodeConfig::retract_lift_above` (`ConfigOptionFloats`).
    pub fn retract_lift_above(&self) -> &[f64] {
        self.floats("retract_lift_above")
    }
    /// `GCodeConfig::retract_lift_below` (`ConfigOptionFloats`).
    pub fn retract_lift_below(&self) -> &[f64] {
        self.floats("retract_lift_below")
    }
    /// `GCodeConfig::retract_lift_enforce` (`ConfigOptionEnumsGeneric`).
    pub fn retract_lift_enforce(&self) -> &[i32] {
        self.ints("retract_lift_enforce")
    }
    /// `GCodeConfig::retract_restart_extra` (`ConfigOptionFloats`).
    pub fn retract_restart_extra(&self) -> &[f64] {
        self.floats("retract_restart_extra")
    }
    /// `GCodeConfig::retract_restart_extra_toolchange` (`ConfigOptionFloats`).
    pub fn retract_restart_extra_toolchange(&self) -> &[f64] {
        self.floats("retract_restart_extra_toolchange")
    }
    /// `GCodeConfig::retraction_speed` (`ConfigOptionFloats`).
    pub fn retraction_speed(&self) -> &[f64] {
        self.floats("retraction_speed")
    }
    /// `GCodeConfig::machine_start_gcode` (`ConfigOptionString`).
    pub fn machine_start_gcode(&self) -> &str {
        match self.opt("machine_start_gcode") {
            ConfigOption::String(s) => s,
            _ => "",
        }
    }
    /// `GCodeConfig::file_start_gcode` (`ConfigOptionString`).
    ///
    /// Emitted ahead of everything else so firmware can read metadata from the
    /// first lines of the file. Not emitted by `gcode::export` yet.
    pub fn file_start_gcode(&self) -> &str {
        match self.opt("file_start_gcode") {
            ConfigOption::String(s) => s,
            _ => "",
        }
    }
    /// `GCodeConfig::filament_start_gcode` (`ConfigOptionStrings`).
    pub fn filament_start_gcode(&self) -> &[String] {
        self.strings("filament_start_gcode")
    }
    /// `GCodeConfig::single_extruder_multi_material` (`ConfigOptionBool`).
    pub fn single_extruder_multi_material(&self) -> bool {
        self.opt("single_extruder_multi_material")
            .get_bool()
            .unwrap_or_default()
    }
    /// `GCodeConfig::manual_filament_change` (`ConfigOptionBool`).
    pub fn manual_filament_change(&self) -> bool {
        self.opt("manual_filament_change").get_bool().unwrap_or_default()
    }
    /// `GCodeConfig::single_extruder_multi_material_priming` (`ConfigOptionBool`).
    pub fn single_extruder_multi_material_priming(&self) -> bool {
        self.opt("single_extruder_multi_material_priming")
            .get_bool()
            .unwrap_or_default()
    }
    /// `GCodeConfig::wipe_tower_no_sparse_layers` (`ConfigOptionBool`).
    pub fn wipe_tower_no_sparse_layers(&self) -> bool {
        self.opt("wipe_tower_no_sparse_layers")
            .get_bool()
            .unwrap_or_default()
    }
    /// `GCodeConfig::change_filament_gcode` (`ConfigOptionString`).
    pub fn change_filament_gcode(&self) -> &str {
        match self.opt("change_filament_gcode") {
            ConfigOption::String(s) => s,
            _ => "",
        }
    }
    /// `GCodeConfig::change_extrusion_role_gcode` (`ConfigOptionString`).
    pub fn change_extrusion_role_gcode(&self) -> &str {
        match self.opt("change_extrusion_role_gcode") {
            ConfigOption::String(s) => s,
            _ => "",
        }
    }
    /// `GCodeConfig::travel_speed` (`ConfigOptionFloat`).
    pub fn travel_speed(&self) -> f64 {
        self.opt("travel_speed").get_float().unwrap_or_default()
    }
    /// `GCodeConfig::travel_speed_z` (`ConfigOptionFloat`).
    pub fn travel_speed_z(&self) -> f64 {
        self.opt("travel_speed_z").get_float().unwrap_or_default()
    }
    /// `GCodeConfig::silent_mode` (`ConfigOptionBool`).
    pub fn silent_mode(&self) -> bool {
        self.opt("silent_mode").get_bool().unwrap_or_default()
    }
    /// `GCodeConfig::machine_pause_gcode` (`ConfigOptionString`).
    pub fn machine_pause_gcode(&self) -> &str {
        match self.opt("machine_pause_gcode") {
            ConfigOption::String(s) => s,
            _ => "",
        }
    }
    /// `GCodeConfig::template_custom_gcode` (`ConfigOptionString`).
    pub fn template_custom_gcode(&self) -> &str {
        match self.opt("template_custom_gcode") {
            ConfigOption::String(s) => s,
            _ => "",
        }
    }
    /// `GCodeConfig::nozzle_type` (`ConfigOptionEnumsGenericNullable`).
    pub fn nozzle_type(&self) -> &[i32] {
        self.ints("nozzle_type")
    }
    /// `GCodeConfig::nozzle_hrc` (`ConfigOptionInt`).
    pub fn nozzle_hrc(&self) -> i32 {
        self.opt("nozzle_hrc").get_int().unwrap_or_default()
    }
    /// `GCodeConfig::auxiliary_fan` (`ConfigOptionBool`).
    pub fn auxiliary_fan(&self) -> bool {
        self.opt("auxiliary_fan").get_bool().unwrap_or_default()
    }
    /// `GCodeConfig::support_air_filtration` (`ConfigOptionBool`).
    pub fn support_air_filtration(&self) -> bool {
        self.opt("support_air_filtration").get_bool().unwrap_or_default()
    }
    /// `GCodeConfig::printer_structure` (`ConfigOptionEnum<PrinterStructure>`).
    pub fn printer_structure(&self) -> PrinterStructure {
        self.enum_at("printer_structure")
    }
    /// `GCodeConfig::support_chamber_temp_control` (`ConfigOptionBool`).
    pub fn support_chamber_temp_control(&self) -> bool {
        self.opt("support_chamber_temp_control")
            .get_bool()
            .unwrap_or_default()
    }
    /// `GCodeConfig::extruder_type` (`ConfigOptionEnumsGeneric`).
    pub fn extruder_type(&self) -> &[i32] {
        self.ints("extruder_type")
    }
    /// `GCodeConfig::nozzle_volume_type` (`ConfigOptionEnumsGeneric`).
    pub fn nozzle_volume_type(&self) -> &[i32] {
        self.ints("nozzle_volume_type")
    }
    /// `GCodeConfig::extruder_ams_count` (`ConfigOptionStrings`).
    pub fn extruder_ams_count(&self) -> &[String] {
        self.strings("extruder_ams_count")
    }
    /// `GCodeConfig::printer_extruder_id` (`ConfigOptionInts`).
    pub fn printer_extruder_id(&self) -> &[i32] {
        self.ints("printer_extruder_id")
    }
    /// `GCodeConfig::master_extruder_id` (`ConfigOptionInt`).
    pub fn master_extruder_id(&self) -> i32 {
        self.opt("master_extruder_id").get_int().unwrap_or_default()
    }
    /// `GCodeConfig::printer_extruder_variant` (`ConfigOptionStrings`).
    pub fn printer_extruder_variant(&self) -> &[String] {
        self.strings("printer_extruder_variant")
    }
    /// `GCodeConfig::use_firmware_retraction` (`ConfigOptionBool`).
    pub fn use_firmware_retraction(&self) -> bool {
        self.opt("use_firmware_retraction").get_bool().unwrap_or_default()
    }
    /// `GCodeConfig::use_relative_e_distances` (`ConfigOptionBool`).
    pub fn use_relative_e_distances(&self) -> bool {
        self.opt("use_relative_e_distances")
            .get_bool()
            .unwrap_or_default()
    }
    /// `GCodeConfig::accel_to_decel_enable` (`ConfigOptionBool`).
    pub fn accel_to_decel_enable(&self) -> bool {
        self.opt("accel_to_decel_enable").get_bool().unwrap_or_default()
    }
    /// `GCodeConfig::accel_to_decel_factor` (`ConfigOptionPercent`).
    pub fn accel_to_decel_factor(&self) -> f64 {
        self.opt("accel_to_decel_factor").get_float().unwrap_or_default()
    }
    /// `GCodeConfig::initial_layer_travel_speed` (`ConfigOptionFloatOrPercent`).
    pub fn initial_layer_travel_speed(&self) -> FloatOrPercent {
        match self.opt("initial_layer_travel_speed") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `GCodeConfig::bbl_calib_mark_logo` (`ConfigOptionBool`).
    pub fn bbl_calib_mark_logo(&self) -> bool {
        self.opt("bbl_calib_mark_logo").get_bool().unwrap_or_default()
    }
    /// `GCodeConfig::disable_m73` (`ConfigOptionBool`).
    pub fn disable_m73(&self) -> bool {
        self.opt("disable_m73").get_bool().unwrap_or_default()
    }
    /// `GCodeConfig::cooling_tube_retraction` (`ConfigOptionFloat`).
    pub fn cooling_tube_retraction(&self) -> f64 {
        self.opt("cooling_tube_retraction")
            .get_float()
            .unwrap_or_default()
    }
    /// `GCodeConfig::cooling_tube_length` (`ConfigOptionFloat`).
    pub fn cooling_tube_length(&self) -> f64 {
        self.opt("cooling_tube_length").get_float().unwrap_or_default()
    }
    /// `GCodeConfig::high_current_on_filament_swap` (`ConfigOptionBool`).
    pub fn high_current_on_filament_swap(&self) -> bool {
        self.opt("high_current_on_filament_swap")
            .get_bool()
            .unwrap_or_default()
    }
    /// `GCodeConfig::parking_pos_retraction` (`ConfigOptionFloat`).
    pub fn parking_pos_retraction(&self) -> f64 {
        self.opt("parking_pos_retraction").get_float().unwrap_or_default()
    }
    /// `GCodeConfig::extra_loading_move` (`ConfigOptionFloat`).
    pub fn extra_loading_move(&self) -> f64 {
        self.opt("extra_loading_move").get_float().unwrap_or_default()
    }
    /// `GCodeConfig::machine_load_filament_time` (`ConfigOptionFloat`).
    pub fn machine_load_filament_time(&self) -> f64 {
        self.opt("machine_load_filament_time")
            .get_float()
            .unwrap_or_default()
    }
    /// `GCodeConfig::machine_tool_change_time` (`ConfigOptionFloat`).
    pub fn machine_tool_change_time(&self) -> f64 {
        self.opt("machine_tool_change_time")
            .get_float()
            .unwrap_or_default()
    }
    /// `GCodeConfig::support_object_skip_flush` (`ConfigOptionBool`).
    pub fn support_object_skip_flush(&self) -> bool {
        self.opt("support_object_skip_flush")
            .get_bool()
            .unwrap_or_default()
    }
    /// `GCodeConfig::machine_unload_filament_time` (`ConfigOptionFloat`).
    pub fn machine_unload_filament_time(&self) -> f64 {
        self.opt("machine_unload_filament_time")
            .get_float()
            .unwrap_or_default()
    }
    /// `GCodeConfig::filament_loading_speed` (`ConfigOptionFloats`).
    pub fn filament_loading_speed(&self) -> &[f64] {
        self.floats("filament_loading_speed")
    }
    /// `GCodeConfig::filament_loading_speed_start` (`ConfigOptionFloats`).
    pub fn filament_loading_speed_start(&self) -> &[f64] {
        self.floats("filament_loading_speed_start")
    }
    /// `GCodeConfig::filament_unloading_speed` (`ConfigOptionFloats`).
    pub fn filament_unloading_speed(&self) -> &[f64] {
        self.floats("filament_unloading_speed")
    }
    /// `GCodeConfig::filament_unloading_speed_start` (`ConfigOptionFloats`).
    pub fn filament_unloading_speed_start(&self) -> &[f64] {
        self.floats("filament_unloading_speed_start")
    }
    /// `GCodeConfig::filament_toolchange_delay` (`ConfigOptionFloats`).
    pub fn filament_toolchange_delay(&self) -> &[f64] {
        self.floats("filament_toolchange_delay")
    }
    /// `GCodeConfig::filament_cooling_moves` (`ConfigOptionInts`).
    pub fn filament_cooling_moves(&self) -> &[i32] {
        self.ints("filament_cooling_moves")
    }
    /// `GCodeConfig::filament_cooling_initial_speed` (`ConfigOptionFloats`).
    pub fn filament_cooling_initial_speed(&self) -> &[f64] {
        self.floats("filament_cooling_initial_speed")
    }
    /// `GCodeConfig::filament_minimal_purge_on_wipe_tower` (`ConfigOptionFloats`).
    pub fn filament_minimal_purge_on_wipe_tower(&self) -> &[f64] {
        self.floats("filament_minimal_purge_on_wipe_tower")
    }
    /// `GCodeConfig::filament_tower_interface_pre_extrusion_dist` (`ConfigOptionFloats`).
    pub fn filament_tower_interface_pre_extrusion_dist(&self) -> &[f64] {
        self.floats("filament_tower_interface_pre_extrusion_dist")
    }
    /// `GCodeConfig::filament_tower_interface_pre_extrusion_length` (`ConfigOptionFloats`).
    pub fn filament_tower_interface_pre_extrusion_length(&self) -> &[f64] {
        self.floats("filament_tower_interface_pre_extrusion_length")
    }
    /// `GCodeConfig::filament_tower_ironing_area` (`ConfigOptionFloats`).
    pub fn filament_tower_ironing_area(&self) -> &[f64] {
        self.floats("filament_tower_ironing_area")
    }
    /// `GCodeConfig::filament_tower_interface_purge_volume` (`ConfigOptionFloats`).
    pub fn filament_tower_interface_purge_volume(&self) -> &[f64] {
        self.floats("filament_tower_interface_purge_volume")
    }
    /// `GCodeConfig::filament_tower_interface_print_temp` (`ConfigOptionInts`).
    pub fn filament_tower_interface_print_temp(&self) -> &[i32] {
        self.ints("filament_tower_interface_print_temp")
    }
    /// `GCodeConfig::filament_cooling_final_speed` (`ConfigOptionFloats`).
    pub fn filament_cooling_final_speed(&self) -> &[f64] {
        self.floats("filament_cooling_final_speed")
    }
    /// `GCodeConfig::filament_ramming_parameters` (`ConfigOptionStrings`).
    pub fn filament_ramming_parameters(&self) -> &[String] {
        self.strings("filament_ramming_parameters")
    }
    /// `GCodeConfig::filament_multitool_ramming` (`ConfigOptionBools`).
    pub fn filament_multitool_ramming(&self) -> &[u8] {
        self.bools("filament_multitool_ramming")
    }
    /// `GCodeConfig::filament_multitool_ramming_volume` (`ConfigOptionFloats`).
    pub fn filament_multitool_ramming_volume(&self) -> &[f64] {
        self.floats("filament_multitool_ramming_volume")
    }
    /// `GCodeConfig::filament_multitool_ramming_flow` (`ConfigOptionFloats`).
    pub fn filament_multitool_ramming_flow(&self) -> &[f64] {
        self.floats("filament_multitool_ramming_flow")
    }
    /// `GCodeConfig::filament_stamping_loading_speed` (`ConfigOptionFloats`).
    pub fn filament_stamping_loading_speed(&self) -> &[f64] {
        self.floats("filament_stamping_loading_speed")
    }
    /// `GCodeConfig::filament_stamping_distance` (`ConfigOptionFloats`).
    pub fn filament_stamping_distance(&self) -> &[f64] {
        self.floats("filament_stamping_distance")
    }
    /// `GCodeConfig::purge_in_prime_tower` (`ConfigOptionBool`).
    pub fn purge_in_prime_tower(&self) -> bool {
        self.opt("purge_in_prime_tower").get_bool().unwrap_or_default()
    }
    /// `GCodeConfig::wipe_tower_type` (`ConfigOptionEnum<WipeTowerType>`).
    ///
    /// Picks the wipe-tower generator. **Nothing reads this yet**: both
    /// `print::wipe_tower` and `gcode::export::wipe_tower_integration` still
    /// choose on the printer vendor, as upstream did before `d58d9be07`. See
    /// `docs/PIN_V232_DELTA.md` item 3.
    pub fn wipe_tower_type(&self) -> WipeTowerType {
        self.enum_at("wipe_tower_type")
    }
    /// `GCodeConfig::enable_filament_ramming` (`ConfigOptionBool`).
    pub fn enable_filament_ramming(&self) -> bool {
        self.opt("enable_filament_ramming").get_bool().unwrap_or_default()
    }
    /// `GCodeConfig::support_multi_bed_types` (`ConfigOptionBool`).
    pub fn support_multi_bed_types(&self) -> bool {
        self.opt("support_multi_bed_types").get_bool().unwrap_or_default()
    }
    /// `GCodeConfig::small_area_infill_flow_compensation_model` (`ConfigOptionStrings`).
    pub fn small_area_infill_flow_compensation_model(&self) -> &[String] {
        self.strings("small_area_infill_flow_compensation_model")
    }
    /// `GCodeConfig::has_scarf_joint_seam` (`ConfigOptionBool`).
    pub fn has_scarf_joint_seam(&self) -> bool {
        self.opt("has_scarf_joint_seam").get_bool().unwrap_or_default()
    }
    // -- PrintConfig ----
    /// `PrintConfig::additional_cooling_fan_speed` (`ConfigOptionInts`).
    pub fn additional_cooling_fan_speed(&self) -> &[i32] {
        self.ints("additional_cooling_fan_speed")
    }
    /// `PrintConfig::reduce_crossing_wall` (`ConfigOptionBool`).
    pub fn reduce_crossing_wall(&self) -> bool {
        self.opt("reduce_crossing_wall").get_bool().unwrap_or_default()
    }
    /// `PrintConfig::max_travel_detour_distance` (`ConfigOptionFloatOrPercent`).
    pub fn max_travel_detour_distance(&self) -> FloatOrPercent {
        match self.opt("max_travel_detour_distance") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintConfig::printable_area` (`ConfigOptionPoints`).
    pub fn printable_area(&self) -> &[Vec2d] {
        self.points("printable_area")
    }
    /// `PrintConfig::extruder_printable_area` (`ConfigOptionPointsGroups`).
    pub fn extruder_printable_area(&self) -> &[Vec<Vec2d>] {
        self.points_groups("extruder_printable_area")
    }
    /// `PrintConfig::bed_exclude_area` (`ConfigOptionPoints`).
    pub fn bed_exclude_area(&self) -> &[Vec2d] {
        self.points("bed_exclude_area")
    }
    /// `PrintConfig::head_wrap_detect_zone` (`ConfigOptionPoints`).
    pub fn head_wrap_detect_zone(&self) -> &[Vec2d] {
        self.points("head_wrap_detect_zone")
    }
    /// `PrintConfig::bed_custom_texture` (`ConfigOptionString`).
    pub fn bed_custom_texture(&self) -> &str {
        match self.opt("bed_custom_texture") {
            ConfigOption::String(s) => s,
            _ => "",
        }
    }
    /// `PrintConfig::bed_custom_model` (`ConfigOptionString`).
    pub fn bed_custom_model(&self) -> &str {
        match self.opt("bed_custom_model") {
            ConfigOption::String(s) => s,
            _ => "",
        }
    }
    /// `PrintConfig::curr_bed_type` (`ConfigOptionEnum<BedType>`).
    pub fn curr_bed_type(&self) -> BedType {
        self.enum_at("curr_bed_type")
    }
    /// `PrintConfig::cool_plate_temp` (`ConfigOptionInts`).
    pub fn cool_plate_temp(&self) -> &[i32] {
        self.ints("cool_plate_temp")
    }
    /// `PrintConfig::textured_cool_plate_temp` (`ConfigOptionInts`).
    pub fn textured_cool_plate_temp(&self) -> &[i32] {
        self.ints("textured_cool_plate_temp")
    }
    /// `PrintConfig::supertack_plate_temp` (`ConfigOptionInts`).
    pub fn supertack_plate_temp(&self) -> &[i32] {
        self.ints("supertack_plate_temp")
    }
    /// `PrintConfig::eng_plate_temp` (`ConfigOptionInts`).
    pub fn eng_plate_temp(&self) -> &[i32] {
        self.ints("eng_plate_temp")
    }
    /// `PrintConfig::hot_plate_temp` (`ConfigOptionInts`).
    pub fn hot_plate_temp(&self) -> &[i32] {
        self.ints("hot_plate_temp")
    }
    /// `PrintConfig::textured_plate_temp` (`ConfigOptionInts`).
    pub fn textured_plate_temp(&self) -> &[i32] {
        self.ints("textured_plate_temp")
    }
    /// `PrintConfig::supertack_plate_temp_initial_layer` (`ConfigOptionInts`).
    pub fn supertack_plate_temp_initial_layer(&self) -> &[i32] {
        self.ints("supertack_plate_temp_initial_layer")
    }
    /// `PrintConfig::cool_plate_temp_initial_layer` (`ConfigOptionInts`).
    pub fn cool_plate_temp_initial_layer(&self) -> &[i32] {
        self.ints("cool_plate_temp_initial_layer")
    }
    /// `PrintConfig::textured_cool_plate_temp_initial_layer` (`ConfigOptionInts`).
    pub fn textured_cool_plate_temp_initial_layer(&self) -> &[i32] {
        self.ints("textured_cool_plate_temp_initial_layer")
    }
    /// `PrintConfig::eng_plate_temp_initial_layer` (`ConfigOptionInts`).
    pub fn eng_plate_temp_initial_layer(&self) -> &[i32] {
        self.ints("eng_plate_temp_initial_layer")
    }
    /// `PrintConfig::hot_plate_temp_initial_layer` (`ConfigOptionInts`).
    pub fn hot_plate_temp_initial_layer(&self) -> &[i32] {
        self.ints("hot_plate_temp_initial_layer")
    }
    /// `PrintConfig::textured_plate_temp_initial_layer` (`ConfigOptionInts`).
    pub fn textured_plate_temp_initial_layer(&self) -> &[i32] {
        self.ints("textured_plate_temp_initial_layer")
    }
    /// `PrintConfig::enable_overhang_bridge_fan` (`ConfigOptionBools`).
    pub fn enable_overhang_bridge_fan(&self) -> &[u8] {
        self.bools("enable_overhang_bridge_fan")
    }
    /// `PrintConfig::overhang_fan_speed` (`ConfigOptionInts`).
    pub fn overhang_fan_speed(&self) -> &[i32] {
        self.ints("overhang_fan_speed")
    }
    /// `PrintConfig::overhang_fan_threshold` (`ConfigOptionEnumsGeneric`).
    pub fn overhang_fan_threshold(&self) -> &[i32] {
        self.ints("overhang_fan_threshold")
    }
    /// `PrintConfig::print_sequence` (`ConfigOptionEnum<PrintSequence>`).
    pub fn print_sequence(&self) -> PrintSequence {
        self.enum_at("print_sequence")
    }
    /// `PrintConfig::print_order` (`ConfigOptionEnum<PrintOrder>`).
    pub fn print_order(&self) -> PrintOrder {
        self.enum_at("print_order")
    }
    /// `PrintConfig::first_layer_print_sequence` (`ConfigOptionInts`).
    pub fn first_layer_print_sequence(&self) -> &[i32] {
        self.ints("first_layer_print_sequence")
    }
    /// `PrintConfig::other_layers_print_sequence` (`ConfigOptionInts`).
    pub fn other_layers_print_sequence(&self) -> &[i32] {
        self.ints("other_layers_print_sequence")
    }
    /// `PrintConfig::other_layers_print_sequence_nums` (`ConfigOptionInt`).
    pub fn other_layers_print_sequence_nums(&self) -> i32 {
        self.opt("other_layers_print_sequence_nums")
            .get_int()
            .unwrap_or_default()
    }
    /// `PrintConfig::slow_down_for_layer_cooling` (`ConfigOptionBools`).
    pub fn slow_down_for_layer_cooling(&self) -> &[u8] {
        self.bools("slow_down_for_layer_cooling")
    }
    /// `PrintConfig::close_fan_the_first_x_layers` (`ConfigOptionInts`).
    pub fn close_fan_the_first_x_layers(&self) -> &[i32] {
        self.ints("close_fan_the_first_x_layers")
    }
    /// `PrintConfig::draft_shield` (`ConfigOptionEnum<DraftShield>`).
    pub fn draft_shield(&self) -> DraftShield {
        self.enum_at("draft_shield")
    }
    /// `PrintConfig::extruder_clearance_height_to_rod` (`ConfigOptionFloat`).
    pub fn extruder_clearance_height_to_rod(&self) -> f64 {
        self.opt("extruder_clearance_height_to_rod")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintConfig::extruder_clearance_height_to_lid` (`ConfigOptionFloat`).
    pub fn extruder_clearance_height_to_lid(&self) -> f64 {
        self.opt("extruder_clearance_height_to_lid")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintConfig::extruder_clearance_radius` (`ConfigOptionFloat`).
    pub fn extruder_clearance_radius(&self) -> f64 {
        self.opt("extruder_clearance_radius")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintConfig::nozzle_height` (`ConfigOptionFloat`).
    pub fn nozzle_height(&self) -> f64 {
        self.opt("nozzle_height").get_float().unwrap_or_default()
    }
    /// `PrintConfig::extruder_colour` (`ConfigOptionStrings`).
    pub fn extruder_colour(&self) -> &[String] {
        self.strings("extruder_colour")
    }
    /// `PrintConfig::extruder_offset` (`ConfigOptionPoints`).
    pub fn extruder_offset(&self) -> &[Vec2d] {
        self.points("extruder_offset")
    }
    /// `PrintConfig::reduce_fan_stop_start_freq` (`ConfigOptionBools`).
    pub fn reduce_fan_stop_start_freq(&self) -> &[u8] {
        self.bools("reduce_fan_stop_start_freq")
    }
    /// `PrintConfig::dont_slow_down_outer_wall` (`ConfigOptionBools`).
    pub fn dont_slow_down_outer_wall(&self) -> &[u8] {
        self.bools("dont_slow_down_outer_wall")
    }
    /// `PrintConfig::fan_cooling_layer_time` (`ConfigOptionFloats`).
    pub fn fan_cooling_layer_time(&self) -> &[f64] {
        self.floats("fan_cooling_layer_time")
    }
    /// `PrintConfig::activate_air_filtration` (`ConfigOptionBools`).
    pub fn activate_air_filtration(&self) -> &[u8] {
        self.bools("activate_air_filtration")
    }
    /// `PrintConfig::during_print_exhaust_fan_speed` (`ConfigOptionInts`).
    pub fn during_print_exhaust_fan_speed(&self) -> &[i32] {
        self.ints("during_print_exhaust_fan_speed")
    }
    /// `PrintConfig::complete_print_exhaust_fan_speed` (`ConfigOptionInts`).
    pub fn complete_print_exhaust_fan_speed(&self) -> &[i32] {
        self.ints("complete_print_exhaust_fan_speed")
    }
    /// `PrintConfig::initial_layer_line_width` (`ConfigOptionFloatOrPercent`).
    pub fn initial_layer_line_width(&self) -> FloatOrPercent {
        match self.opt("initial_layer_line_width") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintConfig::initial_layer_print_height` (`ConfigOptionFloat`).
    pub fn initial_layer_print_height(&self) -> f64 {
        self.opt("initial_layer_print_height")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintConfig::initial_layer_speed` (`ConfigOptionFloat`).
    pub fn initial_layer_speed(&self) -> f64 {
        self.opt("initial_layer_speed").get_float().unwrap_or_default()
    }
    /// `PrintConfig::initial_layer_infill_speed` (`ConfigOptionFloat`).
    pub fn initial_layer_infill_speed(&self) -> f64 {
        self.opt("initial_layer_infill_speed")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintConfig::nozzle_temperature_initial_layer` (`ConfigOptionInts`).
    pub fn nozzle_temperature_initial_layer(&self) -> &[i32] {
        self.ints("nozzle_temperature_initial_layer")
    }
    /// `PrintConfig::full_fan_speed_layer` (`ConfigOptionInts`).
    pub fn full_fan_speed_layer(&self) -> &[i32] {
        self.ints("full_fan_speed_layer")
    }
    /// `PrintConfig::fan_max_speed` (`ConfigOptionFloats`).
    pub fn fan_max_speed(&self) -> &[f64] {
        self.floats("fan_max_speed")
    }
    /// `PrintConfig::max_layer_height` (`ConfigOptionFloats`).
    pub fn max_layer_height(&self) -> &[f64] {
        self.floats("max_layer_height")
    }
    /// `PrintConfig::fan_min_speed` (`ConfigOptionFloats`).
    pub fn fan_min_speed(&self) -> &[f64] {
        self.floats("fan_min_speed")
    }
    /// `PrintConfig::min_layer_height` (`ConfigOptionFloats`).
    pub fn min_layer_height(&self) -> &[f64] {
        self.floats("min_layer_height")
    }
    /// `PrintConfig::printable_height` (`ConfigOptionFloat`).
    pub fn printable_height(&self) -> f64 {
        self.opt("printable_height").get_float().unwrap_or_default()
    }
    /// `PrintConfig::extruder_printable_height` (`ConfigOptionFloatsNullable`).
    pub fn extruder_printable_height(&self) -> &[f64] {
        self.floats("extruder_printable_height")
    }
    /// `PrintConfig::best_object_pos` (`ConfigOptionPoint`).
    pub fn best_object_pos(&self) -> Vec2d {
        match self.opt("best_object_pos") {
            ConfigOption::Point(p) => *p,
            _ => Vec2d::new(0., 0.),
        }
    }
    /// `PrintConfig::slow_down_min_speed` (`ConfigOptionFloats`).
    pub fn slow_down_min_speed(&self) -> &[f64] {
        self.floats("slow_down_min_speed")
    }
    /// `PrintConfig::nozzle_diameter` (`ConfigOptionFloats`).
    pub fn nozzle_diameter(&self) -> &[f64] {
        self.floats("nozzle_diameter")
    }
    /// `PrintConfig::reduce_infill_retraction` (`ConfigOptionBool`).
    pub fn reduce_infill_retraction(&self) -> bool {
        self.opt("reduce_infill_retraction")
            .get_bool()
            .unwrap_or_default()
    }
    /// `PrintConfig::ooze_prevention` (`ConfigOptionBool`).
    pub fn ooze_prevention(&self) -> bool {
        self.opt("ooze_prevention").get_bool().unwrap_or_default()
    }
    /// `PrintConfig::filename_format` (`ConfigOptionString`).
    pub fn filename_format(&self) -> &str {
        match self.opt("filename_format") {
            ConfigOption::String(s) => s,
            _ => "",
        }
    }
    /// `PrintConfig::post_process` (`ConfigOptionStrings`).
    pub fn post_process(&self) -> &[String] {
        self.strings("post_process")
    }
    /// `PrintConfig::printer_model` (`ConfigOptionString`).
    pub fn printer_model(&self) -> &str {
        match self.opt("printer_model") {
            ConfigOption::String(s) => s,
            _ => "",
        }
    }
    /// `PrintConfig::resolution` (`ConfigOptionFloat`).
    pub fn resolution(&self) -> f64 {
        self.opt("resolution").get_float().unwrap_or_default()
    }
    /// `PrintConfig::retraction_minimum_travel` (`ConfigOptionFloats`).
    pub fn retraction_minimum_travel(&self) -> &[f64] {
        self.floats("retraction_minimum_travel")
    }
    /// `PrintConfig::retract_when_changing_layer` (`ConfigOptionBools`).
    pub fn retract_when_changing_layer(&self) -> &[u8] {
        self.bools("retract_when_changing_layer")
    }
    /// `PrintConfig::skirt_distance` (`ConfigOptionFloat`).
    pub fn skirt_distance(&self) -> f64 {
        self.opt("skirt_distance").get_float().unwrap_or_default()
    }
    /// `PrintConfig::skirt_height` (`ConfigOptionInt`).
    pub fn skirt_height(&self) -> i32 {
        self.opt("skirt_height").get_int().unwrap_or_default()
    }
    /// `PrintConfig::skirt_loops` (`ConfigOptionInt`).
    pub fn skirt_loops(&self) -> i32 {
        self.opt("skirt_loops").get_int().unwrap_or_default()
    }
    /// `PrintConfig::skirt_type` (`ConfigOptionEnum<SkirtType>`).
    pub fn skirt_type(&self) -> SkirtType {
        self.enum_at("skirt_type")
    }
    /// `PrintConfig::skirt_speed` (`ConfigOptionFloat`).
    pub fn skirt_speed(&self) -> f64 {
        self.opt("skirt_speed").get_float().unwrap_or_default()
    }
    /// `PrintConfig::single_loop_draft_shield` (`ConfigOptionBool`).
    pub fn single_loop_draft_shield(&self) -> bool {
        self.opt("single_loop_draft_shield")
            .get_bool()
            .unwrap_or_default()
    }
    /// `PrintConfig::min_skirt_length` (`ConfigOptionFloat`).
    pub fn min_skirt_length(&self) -> f64 {
        self.opt("min_skirt_length").get_float().unwrap_or_default()
    }
    /// `PrintConfig::slow_down_layer_time` (`ConfigOptionFloats`).
    pub fn slow_down_layer_time(&self) -> &[f64] {
        self.floats("slow_down_layer_time")
    }
    /// `PrintConfig::spiral_mode` (`ConfigOptionBool`).
    pub fn spiral_mode(&self) -> bool {
        self.opt("spiral_mode").get_bool().unwrap_or_default()
    }
    /// `PrintConfig::spiral_mode_smooth` (`ConfigOptionBool`).
    pub fn spiral_mode_smooth(&self) -> bool {
        self.opt("spiral_mode_smooth").get_bool().unwrap_or_default()
    }
    /// `PrintConfig::spiral_mode_max_xy_smoothing` (`ConfigOptionFloatOrPercent`).
    pub fn spiral_mode_max_xy_smoothing(&self) -> FloatOrPercent {
        match self.opt("spiral_mode_max_xy_smoothing") {
            ConfigOption::FloatOrPercent(v) => *v,
            _ => FloatOrPercent::default(),
        }
    }
    /// `PrintConfig::spiral_finishing_flow_ratio` (`ConfigOptionFloat`).
    pub fn spiral_finishing_flow_ratio(&self) -> f64 {
        self.opt("spiral_finishing_flow_ratio")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintConfig::spiral_starting_flow_ratio` (`ConfigOptionFloat`).
    pub fn spiral_starting_flow_ratio(&self) -> f64 {
        self.opt("spiral_starting_flow_ratio")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintConfig::standby_temperature_delta` (`ConfigOptionInt`).
    pub fn standby_temperature_delta(&self) -> i32 {
        self.opt("standby_temperature_delta")
            .get_int()
            .unwrap_or_default()
    }
    /// `PrintConfig::preheat_time` (`ConfigOptionFloat`).
    pub fn preheat_time(&self) -> f64 {
        self.opt("preheat_time").get_float().unwrap_or_default()
    }
    /// `PrintConfig::preheat_steps` (`ConfigOptionInt`).
    pub fn preheat_steps(&self) -> i32 {
        self.opt("preheat_steps").get_int().unwrap_or_default()
    }
    /// `PrintConfig::nozzle_temperature` (`ConfigOptionInts`).
    pub fn nozzle_temperature(&self) -> &[i32] {
        self.ints("nozzle_temperature")
    }
    /// `PrintConfig::wipe` (`ConfigOptionBools`).
    pub fn wipe(&self) -> &[u8] {
        self.bools("wipe")
    }
    /// `PrintConfig::nozzle_temperature_range_low` (`ConfigOptionInts`).
    pub fn nozzle_temperature_range_low(&self) -> &[i32] {
        self.ints("nozzle_temperature_range_low")
    }
    /// `PrintConfig::nozzle_temperature_range_high` (`ConfigOptionInts`).
    pub fn nozzle_temperature_range_high(&self) -> &[i32] {
        self.ints("nozzle_temperature_range_high")
    }
    /// `PrintConfig::wipe_distance` (`ConfigOptionFloats`).
    pub fn wipe_distance(&self) -> &[f64] {
        self.floats("wipe_distance")
    }
    /// `PrintConfig::enable_prime_tower` (`ConfigOptionBool`).
    pub fn enable_prime_tower(&self) -> bool {
        self.opt("enable_prime_tower").get_bool().unwrap_or_default()
    }
    /// `PrintConfig::prime_tower_enable_framework` (`ConfigOptionBool`).
    pub fn prime_tower_enable_framework(&self) -> bool {
        self.opt("prime_tower_enable_framework")
            .get_bool()
            .unwrap_or_default()
    }
    /// `PrintConfig::wipe_tower_x` (`ConfigOptionFloats`).
    pub fn wipe_tower_x(&self) -> &[f64] {
        self.floats("wipe_tower_x")
    }
    /// `PrintConfig::wipe_tower_y` (`ConfigOptionFloats`).
    pub fn wipe_tower_y(&self) -> &[f64] {
        self.floats("wipe_tower_y")
    }
    /// `PrintConfig::prime_tower_width` (`ConfigOptionFloat`).
    pub fn prime_tower_width(&self) -> f64 {
        self.opt("prime_tower_width").get_float().unwrap_or_default()
    }
    /// `PrintConfig::wipe_tower_per_color_wipe` (`ConfigOptionFloat`).
    pub fn wipe_tower_per_color_wipe(&self) -> f64 {
        self.opt("wipe_tower_per_color_wipe")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintConfig::wipe_tower_rotation_angle` (`ConfigOptionFloat`).
    pub fn wipe_tower_rotation_angle(&self) -> f64 {
        self.opt("wipe_tower_rotation_angle")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintConfig::prime_tower_brim_width` (`ConfigOptionFloat`).
    pub fn prime_tower_brim_width(&self) -> f64 {
        self.opt("prime_tower_brim_width").get_float().unwrap_or_default()
    }
    /// `PrintConfig::prime_tower_infill_gap` (`ConfigOptionPercent`).
    pub fn prime_tower_infill_gap(&self) -> f64 {
        self.opt("prime_tower_infill_gap").get_float().unwrap_or_default()
    }
    /// `PrintConfig::prime_tower_skip_points` (`ConfigOptionBool`).
    pub fn prime_tower_skip_points(&self) -> bool {
        self.opt("prime_tower_skip_points").get_bool().unwrap_or_default()
    }
    /// `PrintConfig::prime_tower_flat_ironing` (`ConfigOptionBool`).
    pub fn prime_tower_flat_ironing(&self) -> bool {
        self.opt("prime_tower_flat_ironing")
            .get_bool()
            .unwrap_or_default()
    }
    /// `PrintConfig::enable_tower_interface_features` (`ConfigOptionBool`).
    pub fn enable_tower_interface_features(&self) -> bool {
        self.opt("enable_tower_interface_features")
            .get_bool()
            .unwrap_or_default()
    }
    /// `PrintConfig::enable_tower_interface_cooldown_during_tower` (`ConfigOptionBool`).
    pub fn enable_tower_interface_cooldown_during_tower(&self) -> bool {
        self.opt("enable_tower_interface_cooldown_during_tower")
            .get_bool()
            .unwrap_or_default()
    }
    /// `PrintConfig::wipe_tower_bridging` (`ConfigOptionFloat`).
    pub fn wipe_tower_bridging(&self) -> f64 {
        self.opt("wipe_tower_bridging").get_float().unwrap_or_default()
    }
    /// `PrintConfig::wipe_tower_extra_flow` (`ConfigOptionPercent`).
    pub fn wipe_tower_extra_flow(&self) -> f64 {
        self.opt("wipe_tower_extra_flow").get_float().unwrap_or_default()
    }
    /// `PrintConfig::flush_volumes_matrix` (`ConfigOptionFloats`).
    pub fn flush_volumes_matrix(&self) -> &[f64] {
        self.floats("flush_volumes_matrix")
    }
    /// `PrintConfig::flush_volumes_vector` (`ConfigOptionFloats`).
    pub fn flush_volumes_vector(&self) -> &[f64] {
        self.floats("flush_volumes_vector")
    }
    /// `PrintConfig::wipe_tower_cone_angle` (`ConfigOptionFloat`).
    pub fn wipe_tower_cone_angle(&self) -> f64 {
        self.opt("wipe_tower_cone_angle").get_float().unwrap_or_default()
    }
    /// `PrintConfig::wipe_tower_extra_spacing` (`ConfigOptionPercent`).
    pub fn wipe_tower_extra_spacing(&self) -> f64 {
        self.opt("wipe_tower_extra_spacing")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintConfig::wipe_tower_max_purge_speed` (`ConfigOptionFloat`).
    pub fn wipe_tower_max_purge_speed(&self) -> f64 {
        self.opt("wipe_tower_max_purge_speed")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintConfig::wipe_tower_wall_type` (`ConfigOptionEnum<WipeTowerWallType>`).
    pub fn wipe_tower_wall_type(&self) -> WipeTowerWallType {
        self.enum_at("wipe_tower_wall_type")
    }
    /// `PrintConfig::wipe_tower_extra_rib_length` (`ConfigOptionFloat`).
    pub fn wipe_tower_extra_rib_length(&self) -> f64 {
        self.opt("wipe_tower_extra_rib_length")
            .get_float()
            .unwrap_or_default()
    }
    /// `PrintConfig::wipe_tower_rib_width` (`ConfigOptionFloat`).
    pub fn wipe_tower_rib_width(&self) -> f64 {
        self.opt("wipe_tower_rib_width").get_float().unwrap_or_default()
    }
    /// `PrintConfig::wipe_tower_fillet_wall` (`ConfigOptionBool`).
    pub fn wipe_tower_fillet_wall(&self) -> bool {
        self.opt("wipe_tower_fillet_wall").get_bool().unwrap_or_default()
    }
    /// `PrintConfig::wipe_tower_filament` (`ConfigOptionInt`).
    pub fn wipe_tower_filament(&self) -> i32 {
        self.opt("wipe_tower_filament").get_int().unwrap_or_default()
    }
    /// `PrintConfig::wiping_volumes_extruders` (`ConfigOptionFloats`).
    pub fn wiping_volumes_extruders(&self) -> &[f64] {
        self.floats("wiping_volumes_extruders")
    }
    /// `PrintConfig::idle_temperature` (`ConfigOptionInts`).
    pub fn idle_temperature(&self) -> &[i32] {
        self.ints("idle_temperature")
    }
    /// `PrintConfig::prime_volume` (`ConfigOptionFloat`).
    pub fn prime_volume(&self) -> f64 {
        self.opt("prime_volume").get_float().unwrap_or_default()
    }
    /// `PrintConfig::flush_multiplier` (`ConfigOptionFloats`).
    pub fn flush_multiplier(&self) -> &[f64] {
        self.floats("flush_multiplier")
    }
    /// `PrintConfig::z_offset` (`ConfigOptionFloat`).
    pub fn z_offset(&self) -> f64 {
        self.opt("z_offset").get_float().unwrap_or_default()
    }
    /// `PrintConfig::filament_colour_new` (`ConfigOptionFloats`).
    pub fn filament_colour_new(&self) -> &[f64] {
        self.floats("filament_colour_new")
    }
    /// `PrintConfig::nozzle_volume` (`ConfigOptionFloatsNullable`).
    pub fn nozzle_volume(&self) -> &[f64] {
        self.floats("nozzle_volume")
    }
    /// `PrintConfig::start_end_points` (`ConfigOptionPoints`).
    pub fn start_end_points(&self) -> &[Vec2d] {
        self.points("start_end_points")
    }
    /// `PrintConfig::timelapse_type` (`ConfigOptionEnum<TimelapseType>`).
    pub fn timelapse_type(&self) -> TimelapseType {
        self.enum_at("timelapse_type")
    }
    /// `PrintConfig::thumbnails` (`ConfigOptionString`).
    pub fn thumbnails(&self) -> &str {
        match self.opt("thumbnails") {
            ConfigOption::String(s) => s,
            _ => "",
        }
    }
    /// `PrintConfig::independent_support_layer_height` (`ConfigOptionBool`).
    pub fn independent_support_layer_height(&self) -> bool {
        self.opt("independent_support_layer_height")
            .get_bool()
            .unwrap_or_default()
    }
    /// `PrintConfig::filament_shrink` (`ConfigOptionPercents`).
    pub fn filament_shrink(&self) -> &[f64] {
        self.floats("filament_shrink")
    }
    /// `PrintConfig::filament_shrinkage_compensation_z` (`ConfigOptionPercents`).
    pub fn filament_shrinkage_compensation_z(&self) -> &[f64] {
        self.floats("filament_shrinkage_compensation_z")
    }
    /// `PrintConfig::gcode_label_objects` (`ConfigOptionBool`).
    pub fn gcode_label_objects(&self) -> bool {
        self.opt("gcode_label_objects").get_bool().unwrap_or_default()
    }
    /// `PrintConfig::exclude_object` (`ConfigOptionBool`).
    pub fn exclude_object(&self) -> bool {
        self.opt("exclude_object").get_bool().unwrap_or_default()
    }
    /// `PrintConfig::grab_length` (`ConfigOptionFloats`).
    pub fn grab_length(&self) -> &[f64] {
        self.floats("grab_length")
    }
    /// `PrintConfig::gcode_comments` (`ConfigOptionBool`).
    pub fn gcode_comments(&self) -> bool {
        self.opt("gcode_comments").get_bool().unwrap_or_default()
    }
    /// `PrintConfig::slow_down_layers` (`ConfigOptionInt`).
    pub fn slow_down_layers(&self) -> i32 {
        self.opt("slow_down_layers").get_int().unwrap_or_default()
    }
    /// `PrintConfig::support_material_interface_fan_speed` (`ConfigOptionInts`).
    pub fn support_material_interface_fan_speed(&self) -> &[i32] {
        self.ints("support_material_interface_fan_speed")
    }
    /// `PrintConfig::internal_bridge_fan_speed` (`ConfigOptionInts`).
    pub fn internal_bridge_fan_speed(&self) -> &[i32] {
        self.ints("internal_bridge_fan_speed")
    }
    /// `PrintConfig::ironing_fan_speed` (`ConfigOptionInts`).
    pub fn ironing_fan_speed(&self) -> &[i32] {
        self.ints("ironing_fan_speed")
    }
    /// `PrintConfig::filament_notes` (`ConfigOptionStrings`).
    pub fn filament_notes(&self) -> &[String] {
        self.strings("filament_notes")
    }
    /// `PrintConfig::notes` (`ConfigOptionString`).
    pub fn notes(&self) -> &str {
        match self.opt("notes") {
            ConfigOption::String(s) => s,
            _ => "",
        }
    }
    /// `PrintConfig::printer_notes` (`ConfigOptionString`).
    pub fn printer_notes(&self) -> &str {
        match self.opt("printer_notes") {
            ConfigOption::String(s) => s,
            _ => "",
        }
    }
    /// `PrintConfig::activate_chamber_temp_control` (`ConfigOptionBools`).
    pub fn activate_chamber_temp_control(&self) -> &[u8] {
        self.bools("activate_chamber_temp_control")
    }
    /// `PrintConfig::chamber_temperature` (`ConfigOptionInts`).
    pub fn chamber_temperature(&self) -> &[i32] {
        self.ints("chamber_temperature")
    }
    /// `PrintConfig::preferred_orientation` (`ConfigOptionFloat`).
    pub fn preferred_orientation(&self) -> f64 {
        self.opt("preferred_orientation").get_float().unwrap_or_default()
    }
    /// `PrintConfig::bed_mesh_min` (`ConfigOptionPoint`).
    pub fn bed_mesh_min(&self) -> Vec2d {
        match self.opt("bed_mesh_min") {
            ConfigOption::Point(p) => *p,
            _ => Vec2d::new(0., 0.),
        }
    }
    /// `PrintConfig::bed_mesh_max` (`ConfigOptionPoint`).
    pub fn bed_mesh_max(&self) -> Vec2d {
        match self.opt("bed_mesh_max") {
            ConfigOption::Point(p) => *p,
            _ => Vec2d::new(0., 0.),
        }
    }
    /// `PrintConfig::bed_mesh_probe_distance` (`ConfigOptionPoint`).
    pub fn bed_mesh_probe_distance(&self) -> Vec2d {
        match self.opt("bed_mesh_probe_distance") {
            ConfigOption::Point(p) => *p,
            _ => Vec2d::new(0., 0.),
        }
    }
    /// `PrintConfig::adaptive_bed_mesh_margin` (`ConfigOptionFloat`).
    pub fn adaptive_bed_mesh_margin(&self) -> f64 {
        self.opt("adaptive_bed_mesh_margin")
            .get_float()
            .unwrap_or_default()
    }
}

impl ConfigBase for StaticPrintConfig {
    fn def(&self) -> Option<&'static ConfigDef> {
        Some(print_config_def().config_def())
    }
    fn keys(&self) -> Vec<String> {
        self.class.keys().to_vec()
    }
    fn option(&self, opt_key: &str) -> Option<&ConfigOption> {
        self.values.get(opt_key)
    }
    /// `StaticCache::optptr()` ignores `create`: a static config can only hold the
    /// keys its class declares.
    fn option_mut(&mut self, opt_key: &str, _create: bool) -> Option<&mut ConfigOption> {
        self.values.get_mut(opt_key)
    }
    fn handle_legacy(&self, opt_key: &mut String, value: &mut String) {
        super::legacy::handle_legacy(opt_key, value);
    }
}

macro_rules! static_config_class {
    ($(#[$meta:meta])* $name:ident, $class:expr) => {
        $(#[$meta])*
        #[derive(Debug, Clone, PartialEq)]
        pub struct $name(pub StaticPrintConfig);

        impl $name {
            /// `CLASS_NAME::defaults()`.
            pub fn defaults() -> Self {
                Self(StaticPrintConfig::defaults_of($class))
            }
            /// `CLASS_NAME::keys()`.
            pub fn keys_ref() -> &'static [String] {
                $class.keys()
            }
        }

        impl Default for $name {
            /// `CLASS_NAME::CLASS_NAME()`: a copy of the cached defaults.
            fn default() -> Self {
                Self::defaults()
            }
        }

        impl std::ops::Deref for $name {
            type Target = StaticPrintConfig;
            fn deref(&self) -> &StaticPrintConfig {
                &self.0
            }
        }

        impl std::ops::DerefMut for $name {
            fn deref_mut(&mut self) -> &mut StaticPrintConfig {
                &mut self.0
            }
        }

        impl ConfigBase for $name {
            fn def(&self) -> Option<&'static ConfigDef> {
                self.0.def()
            }
            fn keys(&self) -> Vec<String> {
                self.0.keys()
            }
            fn option(&self, opt_key: &str) -> Option<&ConfigOption> {
                self.0.option(opt_key)
            }
            fn option_mut(&mut self, opt_key: &str, create: bool) -> Option<&mut ConfigOption> {
                self.0.option_mut(opt_key, create)
            }
            fn handle_legacy(&self, opt_key: &mut String, value: &mut String) {
                self.0.handle_legacy(opt_key, value)
            }
        }
    };
}

static_config_class!(
    /// `PrintObjectConfig`, mapped to Perl as `Slic3r::Config::PrintObject`.
    PrintObjectConfig,
    StaticConfigClass::PrintObject
);
static_config_class!(
    /// `PrintRegionConfig`, mapped to Perl as `Slic3r::Config::PrintRegion`.
    PrintRegionConfig,
    StaticConfigClass::PrintRegion
);
static_config_class!(
    /// `MachineEnvelopeConfig`: the M201/M203/M204/M205 machine limits.
    MachineEnvelopeConfig,
    StaticConfigClass::MachineEnvelope
);
static_config_class!(
    /// `GCodeConfig`, mapped to Perl as `Slic3r::Config::GCode`.
    GCodeConfig,
    StaticConfigClass::GCode
);
static_config_class!(
    /// `PrintConfig : MachineEnvelopeConfig, GCodeConfig`.
    PrintConfig,
    StaticConfigClass::Print
);
static_config_class!(
    /// `FullPrintConfig : PrintObjectConfig, PrintRegionConfig, PrintConfig`.
    FullPrintConfig,
    StaticConfigClass::FullPrint
);

// ---------------------------------------------------------------------------
// validate()
// ---------------------------------------------------------------------------

/// `Slic3r::validate(const FullPrintConfig&, bool under_cli)`.
///
/// The error strings are reproduced verbatim (including the trailing space of
/// `"invalid value "`), because the CLI pattern-matches them. Numbers are
/// formatted like `std::to_string`, i.e. `%f` with six decimals for floating
/// point values and plain decimal for integers.
pub fn validate(cfg: &FullPrintConfig, under_cli: bool) -> BTreeMap<String, String> {
    let mut error_message: BTreeMap<String, String> = BTreeMap::new();
    let mut emplace = |k: &str, v: String| {
        error_message.entry(k.to_string()).or_insert(v);
    };

    // --layer-height
    let layer_height = cfg.get_abs_value("layer_height").unwrap_or(0.);
    // Upstream spells this as two `if`/`else if` branches with the same body: a
    // non-positive layer height, or one that is not a multiple of SCALING_FACTOR.
    if layer_height <= 0. || (layer_height % scaling_factor()).abs() > 1e-4 {
        emplace("layer_height", invalid_value_f(layer_height));
    }

    // --first-layer-height
    if cfg.initial_layer_print_height() <= 0. {
        emplace(
            "initial_layer_print_height",
            invalid_value_f(cfg.initial_layer_print_height()),
        );
    }

    // --filament-diameter
    if cfg.filament_diameter().iter().any(|fd| *fd < 1.) {
        emplace(
            "filament_diameter",
            invalid_value_s(cfg.opt_serialize("filament_diameter")),
        );
    }

    // --nozzle-diameter
    if cfg.nozzle_diameter().iter().any(|nd| *nd < 0.005) {
        emplace(
            "nozzle_diameter",
            invalid_value_s(cfg.opt_serialize("nozzle_diameter")),
        );
    }

    // --perimeters
    if cfg.wall_loops() < 0 {
        emplace("wall_loops", invalid_value_i(cfg.wall_loops()));
    }

    // --solid-layers
    if cfg.top_shell_layers() < 0 {
        emplace("top_shell_layers", invalid_value_i(cfg.top_shell_layers()));
    }
    if cfg.bottom_shell_layers() < 0 {
        emplace("bottom_shell_layers", invalid_value_i(cfg.bottom_shell_layers()));
    }

    if cfg.use_firmware_retraction()
        && !matches!(
            cfg.gcode_flavor(),
            GCodeFlavor::Klipper
                | GCodeFlavor::Smoothie
                | GCodeFlavor::RepRapSprinter
                | GCodeFlavor::RepRapFirmware
                | GCodeFlavor::MarlinLegacy
                | GCodeFlavor::MarlinFirmware
                | GCodeFlavor::Machinekit
                | GCodeFlavor::Repetier
        )
    {
        emplace(
            "use_firmware_retraction",
            "--use-firmware-retraction is only supported by Klipper, Marlin, Smoothie, \
             RepRapFirmware, Repetier and Machinekit firmware"
                .to_string(),
        );
    }

    if cfg.use_firmware_retraction() && cfg.wipe().iter().any(|w| *w != 0) {
        emplace(
            "use_firmware_retraction",
            "--use-firmware-retraction is not compatible with --wipe".to_string(),
        );
    }

    // --gcode-flavor
    check_enum_value(&mut error_message, cfg, "gcode_flavor");
    // --fill-pattern
    check_enum_value(&mut error_message, cfg, "sparse_infill_pattern");
    // --top-fill-pattern
    check_enum_value(&mut error_message, cfg, "top_surface_pattern");
    // --bottom-fill-pattern
    check_enum_value(&mut error_message, cfg, "bottom_surface_pattern");
    // --soild-fill-pattern
    check_enum_value(&mut error_message, cfg, "internal_solid_infill_pattern");

    let mut emplace = |k: &str, v: String| {
        error_message.entry(k.to_string()).or_insert(v);
    };

    // --skirt-height
    if cfg.skirt_height() < 0 {
        emplace("skirt_height", invalid_value_i(cfg.skirt_height()));
    }

    // --bridge-flow-ratio
    if cfg.bridge_flow() <= 0. {
        emplace("bridge_flow", invalid_value_f(cfg.bridge_flow()));
    }
    // Upstream repeats the `bridge_flow` test but reports `internal_bridge_flow`.
    if cfg.bridge_flow() <= 0. {
        emplace(
            "internal_bridge_flow",
            invalid_value_f(cfg.internal_bridge_flow()),
        );
    }

    // extruder clearance
    if cfg.extruder_clearance_radius() <= 0. {
        emplace(
            "extruder_clearance_radius",
            invalid_value_f(cfg.extruder_clearance_radius()),
        );
    }
    if cfg.extruder_clearance_height_to_rod() <= 0. {
        emplace(
            "extruder_clearance_height_to_rod",
            invalid_value_f(cfg.extruder_clearance_height_to_rod()),
        );
    }
    if cfg.extruder_clearance_height_to_lid() <= 0. {
        emplace(
            "extruder_clearance_height_to_lid",
            invalid_value_f(cfg.extruder_clearance_height_to_lid()),
        );
    }
    if cfg.nozzle_height() <= 0. {
        emplace("nozzle_height", invalid_value_f(cfg.nozzle_height()));
    }

    // --extrusion-multiplier
    if cfg.filament_flow_ratio().iter().any(|em| *em <= 0.) {
        emplace(
            "filament_flow_ratio",
            invalid_value_s(cfg.opt_serialize("filament_flow_ratio")),
        );
    }

    // --spiral-vase
    // For the non-CLI case a dialog offers the spiral mode correction instead.
    if cfg.spiral_mode() && under_cli {
        // Note that we might want to have more than one perimeter on the bottom
        // solid layers.
        if cfg.wall_loops() != 1 {
            emplace("wall_loops", spiral_value_i(cfg.wall_loops()));
        }
        if cfg.sparse_infill_density() > 0. {
            emplace(
                "sparse_infill_density",
                spiral_value_f(cfg.sparse_infill_density()),
            );
        }
        if cfg.top_shell_layers() > 0 {
            emplace("top_shell_layers", spiral_value_i(cfg.top_shell_layers()));
        }
        if cfg.enable_support() {
            emplace("enable_support", spiral_value_i(i32::from(cfg.enable_support())));
        }
        if cfg.enforce_support_layers() > 0 {
            emplace(
                "enforce_support_layers",
                spiral_value_i(cfg.enforce_support_layers()),
            );
        }
    }

    // extrusion widths
    {
        let max_nozzle_diameter = cfg.nozzle_diameter().iter().fold(0.0f64, |acc, d| acc.max(*d));
        const WIDTHS: &[&str] = &[
            "outer_wall_line_width",
            "inner_wall_line_width",
            "sparse_infill_line_width",
            "internal_solid_infill_line_width",
            "top_surface_line_width",
            "support_line_width",
            "initial_layer_line_width",
            "skin_infill_line_width",
            "skeleton_infill_line_width",
        ];
        for key in WIDTHS {
            let w = cfg.get_abs_value_over(key, max_nozzle_diameter).unwrap_or(0.);
            if w > f64::from(MAX_LINE_WIDTH_MULTIPLIER) * max_nozzle_diameter {
                // Upstream reports `get_abs_value(key)`, not the value it compared.
                let reported = cfg.get_abs_value(key).unwrap_or(0.);
                emplace(key, format!("too large line width {}", to_string_f(reported)));
            }
        }
    }

    // Out of range validation of numeric values.
    for opt_key in cfg.keys() {
        let (Some(opt), Some(optdef)) = (cfg.option(&opt_key), print_config_def().get(&opt_key)) else {
            continue;
        };
        // `dc27345b0` replaced the four open-coded `v < min || v > max` tests
        // with `ConfigOptionDef::is_value_valid`, which is not an equivalent
        // rewrite: it admits a value within 1e-4 of either bound, treats NaN
        // as valid for a nullable option, and rejects negatives against
        // `min == 0` ahead of that tolerance. See
        // `ConfigOptionDef::is_value_valid`.
        let out_of_range = match opt {
            ConfigOption::Float(v) | ConfigOption::Percent(v) => !optdef.is_value_valid(*v),
            ConfigOption::FloatOrPercent(v) => !optdef.is_value_valid(v.value),
            ConfigOption::Floats { values, .. } | ConfigOption::Percents { values, .. } => {
                values.iter().any(|v| !optdef.is_value_valid(*v))
            }
            ConfigOption::Int(v) => !optdef.is_value_valid(f64::from(*v)),
            ConfigOption::Ints { values, .. } => values.iter().any(|v| !optdef.is_value_valid(f64::from(*v))),
            _ => false,
        };
        if out_of_range {
            let serialized = opt.serialize().unwrap_or_default();
            // `std::to_string(float)` is `%f`: six digits after the point.
            emplace(
                &opt_key,
                format!(
                    "{serialized} not in range [{},{}]",
                    to_string_f(f64::from(optdef.min)),
                    to_string_f(f64::from(optdef.max))
                ),
            );
        }
    }

    // The configuration is valid.
    error_message
}

fn check_enum_value(error_message: &mut BTreeMap<String, String>, cfg: &FullPrintConfig, key: &str) {
    let serialized = cfg.opt_serialize(key).unwrap_or_default();
    let ok = print_config_def()
        .get(key)
        .is_some_and(|d| d.has_enum_value(&serialized));
    if !ok {
        error_message
            .entry(key.to_string())
            .or_insert_with(|| format!("invalid value {serialized}"));
    }
}

/// `std::to_string(double)`: `%f`, six digits after the decimal point.
fn to_string_f(v: f64) -> String {
    format!("{v:.6}")
}

fn invalid_value_f(v: f64) -> String {
    format!("invalid value {}", to_string_f(v))
}

fn invalid_value_i(v: i32) -> String {
    format!("invalid value {v}")
}

fn invalid_value_s(v: ConfigResult<String>) -> String {
    format!("invalid value {}", v.unwrap_or_default())
}

fn spiral_value_i(v: i32) -> String {
    format!("Invalid value when spiral vase mode is enabled: {v}")
}

fn spiral_value_f(v: f64) -> String {
    format!(
        "Invalid value when spiral vase mode is enabled: {}",
        to_string_f(v)
    )
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::ConfigOptionType;
    use crate::print_config::print_config_def;

    /// The fifteen accessors a real slice calls and no test did, with the
    /// `PRINT_CONFIG_CLASS_DEFINE` declaration each was written from
    /// (`third_party/OrcaSlicer/src/libslic3r/PrintConfig.hpp`) and the default
    /// `init_fff_params()` gives it (`PrintConfig.cpp`).
    ///
    /// The accessors are one-liners of the shape
    /// `self.opt("some_key").get_float()`, which makes them look too small to
    /// test. They are not, because both halves can be wrong silently:
    ///
    /// * a mistyped or copy-pasted **key** still compiles, and `opt()` falls
    ///   back to the option table's default for it, so the accessor returns a
    ///   plausible number that simply never changes with the profile;
    /// * a **getter** that does not match the option's storage
    ///   (`get_float()` on a `Bool`, say) returns `unwrap_or_default()`, i.e.
    ///   `0.0`, for every profile on earth.
    ///
    /// Both produce a slicer that reads a setting as its default forever. The
    /// three checks below — declared type, upstream default, and a round trip
    /// through a non-default value — catch each of them.
    const CHECKED: &[(&str, ConfigOptionType)] = {
        use ConfigOptionType as T;
        &[
            ("infill_lock_depth", T::Float),
            ("infill_shift_step", T::Float),
            ("ironing_angle", T::Float),
            ("ironing_flow", T::Percent),
            ("ironing_inset", T::Float),
            ("ironing_pattern", T::Enum),
            ("ironing_spacing", T::Float),
            ("ironing_speed", T::Float),
            ("raft_expansion", T::Float),
            ("skeleton_infill_density", T::Percent),
            ("skeleton_infill_line_width", T::FloatOrPercent),
            ("skin_infill_density", T::Percent),
            ("skin_infill_depth", T::Float),
            ("skin_infill_line_width", T::FloatOrPercent),
            ("symmetric_infill_y_axis", T::Bool),
        ]
    };

    #[test]
    fn the_checked_options_have_their_upstream_types() {
        let def = print_config_def();
        for (key, want) in CHECKED {
            let d = def
                .get(key)
                .unwrap_or_else(|| panic!("`{key}` is not in print_config_def()"));
            assert_eq!(d.ty, *want, "{key}");
        }
    }

    #[test]
    fn the_checked_options_are_declared_by_a_class_that_reaches_them() {
        // An accessor on a key the class does not declare reads the option
        // table's default and never the profile's value — the divergence the
        // module doc warns about. `raft_expansion` belongs to
        // `PrintObjectConfig` and the other fourteen to `PrintRegionConfig`;
        // all fifteen must be in `FullPrintConfig`.
        let object: Vec<&str> = PrintObjectConfig::keys_ref().iter().map(|s| s.as_str()).collect();
        let region: Vec<&str> = PrintRegionConfig::keys_ref().iter().map(|s| s.as_str()).collect();
        let full: Vec<&str> = FullPrintConfig::keys_ref().iter().map(|s| s.as_str()).collect();
        for (key, _) in CHECKED {
            assert!(full.contains(key), "`{key}` is not a FullPrintConfig key");
            let owner = if *key == "raft_expansion" {
                &object
            } else {
                &region
            };
            assert!(owner.contains(key), "`{key}` is not declared by its own class");
        }
    }

    #[test]
    fn the_checked_accessors_read_their_upstream_defaults() {
        // Transcribed from `init_fff_params()`; see PrintConfig.cpp lines 3519,
        // 3558, 3571, 3581, 3591, 3601, 3611, 3619, 3837, 3849, 3859, 3869,
        // 3878, 3888 and 4512. An accessor pointed at the wrong key almost
        // always lands on a neighbour with a different default.
        let c = FullPrintConfig::defaults();
        assert_eq!(c.infill_lock_depth(), 1.0);
        assert_eq!(c.infill_shift_step(), 0.4);
        assert_eq!(c.ironing_angle(), 0.0);
        assert_eq!(c.ironing_flow(), 10.0);
        assert_eq!(c.ironing_inset(), 0.0);
        assert_eq!(c.ironing_pattern(), InfillPattern::Rectilinear);
        assert_eq!(c.ironing_spacing(), 0.1);
        assert_eq!(c.ironing_speed(), 20.0);
        assert_eq!(c.raft_expansion(), 1.5);
        assert_eq!(c.skeleton_infill_density(), 25.0);
        assert_eq!(c.skeleton_infill_line_width(), FloatOrPercent::new(100.0, true));
        assert_eq!(c.skin_infill_density(), 25.0);
        assert_eq!(c.skin_infill_depth(), 2.0);
        assert_eq!(c.skin_infill_line_width(), FloatOrPercent::new(100.0, true));
        assert!(!c.symmetric_infill_y_axis());
    }

    #[test]
    fn the_checked_accessors_round_trip_a_non_default_value() {
        // The defaults test above cannot tell a correct accessor from one whose
        // key collides with a neighbour that happens to share a default — and
        // `ironing_angle` / `ironing_inset` (both 0.0) and the
        // `skin_infill_*` / `skeleton_infill_*` pairs (identical defaults and
        // types) are exactly that. So set each key, one at a time, to a value
        // no other key here holds, and require the accessor to see it and its
        // look-alike not to move.
        fn probe(mutate: impl FnOnce(&mut FullPrintConfig)) -> FullPrintConfig {
            let mut c = FullPrintConfig::defaults();
            mutate(&mut c);
            c
        }

        let c = probe(|c| {
            c.set_option("infill_lock_depth", ConfigOption::Float(3.25));
        });
        assert_eq!(c.infill_lock_depth(), 3.25);
        assert_eq!(c.skin_infill_depth(), 2.0, "the neighbouring key moved");

        let c = probe(|c| {
            c.set_option("skin_infill_depth", ConfigOption::Float(7.5));
        });
        assert_eq!(c.skin_infill_depth(), 7.5);
        assert_eq!(c.infill_lock_depth(), 1.0, "the neighbouring key moved");

        let c = probe(|c| {
            c.set_option("infill_shift_step", ConfigOption::Float(0.9));
        });
        assert_eq!(c.infill_shift_step(), 0.9);

        let c = probe(|c| {
            c.set_option("ironing_angle", ConfigOption::Float(45.0));
        });
        assert_eq!(c.ironing_angle(), 45.0);
        assert_eq!(
            c.ironing_inset(),
            0.0,
            "ironing_inset shares ironing_angle's default"
        );

        let c = probe(|c| {
            c.set_option("ironing_inset", ConfigOption::Float(0.35));
        });
        assert_eq!(c.ironing_inset(), 0.35);
        assert_eq!(
            c.ironing_angle(),
            0.0,
            "ironing_angle shares ironing_inset's default"
        );

        let c = probe(|c| {
            c.set_option("ironing_flow", ConfigOption::Percent(85.0));
        });
        assert_eq!(c.ironing_flow(), 85.0);

        let c = probe(|c| {
            c.set_option(
                "ironing_pattern",
                ConfigOption::enum_value(InfillPattern::Monotonic),
            );
        });
        assert_eq!(c.ironing_pattern(), InfillPattern::Monotonic);

        let c = probe(|c| {
            c.set_option("ironing_spacing", ConfigOption::Float(0.15));
        });
        assert_eq!(c.ironing_spacing(), 0.15);

        let c = probe(|c| {
            c.set_option("ironing_speed", ConfigOption::Float(33.0));
        });
        assert_eq!(c.ironing_speed(), 33.0);

        let c = probe(|c| {
            c.set_option("raft_expansion", ConfigOption::Float(2.75));
        });
        assert_eq!(c.raft_expansion(), 2.75);

        // The skin / skeleton pairs are declared next to each other, share
        // their types and their defaults, and are the likeliest copy-paste in
        // the file. Set one of each pair and require the other to hold still.
        let c = probe(|c| {
            c.set_option("skeleton_infill_density", ConfigOption::Percent(60.0));
        });
        assert_eq!(c.skeleton_infill_density(), 60.0);
        assert_eq!(c.skin_infill_density(), 25.0, "skin picked up skeleton's value");

        let c = probe(|c| {
            c.set_option("skin_infill_density", ConfigOption::Percent(40.0));
        });
        assert_eq!(c.skin_infill_density(), 40.0);
        assert_eq!(
            c.skeleton_infill_density(),
            25.0,
            "skeleton picked up skin's value"
        );

        let c = probe(|c| {
            c.set_option(
                "skeleton_infill_line_width",
                ConfigOption::FloatOrPercent(FloatOrPercent::new(0.5, false)),
            );
        });
        assert_eq!(c.skeleton_infill_line_width(), FloatOrPercent::new(0.5, false));
        assert_eq!(
            c.skin_infill_line_width(),
            FloatOrPercent::new(100.0, true),
            "skin picked up skeleton's width"
        );

        let c = probe(|c| {
            c.set_option(
                "skin_infill_line_width",
                ConfigOption::FloatOrPercent(FloatOrPercent::new(0.6, false)),
            );
        });
        assert_eq!(c.skin_infill_line_width(), FloatOrPercent::new(0.6, false));
        assert_eq!(
            c.skeleton_infill_line_width(),
            FloatOrPercent::new(100.0, true),
            "skeleton picked up skin's width"
        );

        let c = probe(|c| {
            c.set_option("symmetric_infill_y_axis", ConfigOption::Bool(true));
        });
        assert!(c.symmetric_infill_y_axis());
    }

    #[test]
    fn a_percent_accessor_does_not_silently_read_zero() {
        // `ConfigOptionPercent` is stored in the `Float` variant upstream and
        // here, so `get_float()` is right for it — but `get_float()` on a
        // `Bool` is not, and returns `unwrap_or_default()`. This is the test
        // that the `Percent` accessors above are reading a numeric option and
        // not falling through the `unwrap_or_default()` arm: a fall-through
        // cannot produce 25.0.
        let c = FullPrintConfig::defaults();
        assert_ne!(c.skin_infill_density(), 0.0);
        assert_ne!(c.skeleton_infill_density(), 0.0);
        assert_ne!(c.ironing_flow(), 0.0);

        // And the fall-through really is silent, which is why it needs a test:
        // a Bool read as a Float yields 0.0 rather than a panic.
        let mut c = FullPrintConfig::defaults();
        c.set_option("skin_infill_density", ConfigOption::Bool(true));
        assert_eq!(c.skin_infill_density(), 0.0);
    }
}
