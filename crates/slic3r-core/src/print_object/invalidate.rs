//! `PrintObject::invalidate_state_by_config_options()` from
//! libslic3r/PrintObject.cpp (OrcaSlicer v2.3.2).
//!
//! Upstream this sits next to the rest of `PrintObject`; it lives in its own
//! module here because it is one long option-key table and because
//! [`crate::print::apply`] is its only caller.
//!
//! # What changes in the port
//!
//! Upstream reaches into the owning `Print` for `m_print->invalidate_step(...)`.
//! A `PrintObject` has no back-pointer here, so the `Print` steps that would be
//! invalidated are *returned* to the caller, exactly as
//! [`crate::print_object::PrintObject::invalidate_step`] does.
//!
//! The `#if 0` block guarding the `bottom_shell_layers` / `top_shell_layers`
//! extruder-count and spiral-vase special cases is not ported (it is disabled
//! upstream); the enclosing branch invalidates `posSlice`, which is what actually
//! runs.

use crate::config::ConfigEnum;
use crate::print::base::PrintController;
use crate::print::{PrintObjectStep, PrintStep};
use crate::print_config::{BrimType, ConfigBase};

use super::PrintObject;

/// `ConfigOptionEnum<BrimType>` read off a config that may not carry the key.
fn brim_type_of(config: &dyn ConfigBase, opt_key: &str) -> Option<BrimType> {
    config
        .option(opt_key)
        .and_then(|o| o.get_int().ok())
        .and_then(BrimType::from_i32)
}

fn float_of(config: &dyn ConfigBase, opt_key: &str) -> Option<f64> {
    config.option(opt_key).and_then(|o| o.get_float().ok())
}

impl PrintObject {
    /// `PrintObject::invalidate_state_by_config_options(old_config, new_config, opt_keys)`.
    ///
    /// Returns whether anything was invalidated and which of the *owning*
    /// `Print`'s steps the caller must invalidate on this object's behalf.
    pub fn invalidate_state_by_config_options(
        &mut self,
        old_config: &dyn ConfigBase,
        new_config: &dyn ConfigBase,
        opt_keys: &[String],
        ctl: &PrintController,
    ) -> (bool, Vec<PrintStep>) {
        let mut print_steps: Vec<PrintStep> = Vec::new();
        if opt_keys.is_empty() {
            return (false, print_steps);
        }

        let mut steps: Vec<PrintObjectStep> = Vec::new();
        let mut invalidated = false;

        for opt_key in opt_keys {
            match opt_key.as_str() {
                "brim_width"
                | "brim_object_gap"
                | "brim_type"
                | "brim_ears_max_angle"
                | "brim_ears_detection_length"
                // BBS: brim generation depends on printing speed.
                | "outer_wall_speed"
                | "small_perimeter_speed"
                | "small_perimeter_threshold"
                | "sparse_infill_speed"
                | "inner_wall_speed"
                | "support_speed"
                | "internal_solid_infill_speed"
                | "top_surface_speed" => {
                    // Brim is printed below supports, support invalidates brim and skirt.
                    steps.push(PrintObjectStep::SupportMaterial);
                    if opt_key == "brim_type" {
                        // BBS: when switching to a manual brim the object must have
                        // a brim, so the perimeters have to be regenerated to make
                        // the wall order of the first layer outer-first.
                        let old_brim_type = brim_type_of(old_config, opt_key);
                        let new_brim_type = brim_type_of(new_config, opt_key);
                        if old_brim_type == Some(BrimType::OuterOnly)
                            || new_brim_type == Some(BrimType::OuterOnly)
                        {
                            steps.push(PrintObjectStep::Perimeters);
                        }
                    }
                }
                "wall_loops"
                | "alternate_extra_wall"
                | "top_one_wall_type"
                | "min_width_top_surface"
                | "only_one_wall_first_layer"
                | "extra_perimeters_on_overhangs"
                | "detect_overhang_wall"
                | "inner_wall_line_width"
                | "infill_wall_overlap"
                | "top_bottom_infill_wall_overlap"
                | "seam_gap"
                | "role_based_wipe_speed"
                | "wipe_on_loops"
                | "wipe_speed" => steps.push(PrintObjectStep::Perimeters),
                "small_area_infill_flow_compensation_model" => steps.push(PrintObjectStep::Slice),
                "gap_infill_speed" | "filter_out_gap_fill" => {
                    // Upstream quirk, preserved: the guard reads
                    // `opt_key == "filter_out_gap_fill" && opt_key == "gap_infill_speed" && ...`,
                    // which can never hold, so `posSlice` is never reached from
                    // here. The `is_gap_fill_changed_state_due_to_speed()` helper
                    // upstream declares is dead for the same reason.
                    steps.push(PrintObjectStep::Perimeters);
                }
                "layer_height"
                | "mmu_segmented_region_max_width"
                | "mmu_segmented_region_interlocking_depth"
                | "raft_layers"
                | "raft_contact_distance"
                | "slice_closing_radius"
                | "slicing_mode"
                | "slowdown_for_curled_perimeters"
                | "make_overhang_printable"
                | "make_overhang_printable_angle"
                | "make_overhang_printable_hole_size"
                | "interlocking_beam"
                | "interlocking_orientation"
                | "interlocking_beam_layer_count"
                | "interlocking_depth"
                | "interlocking_boundary_avoidance"
                | "interlocking_beam_width" => steps.push(PrintObjectStep::Slice),
                "elefant_foot_compensation"
                | "elefant_foot_compensation_layers"
                | "support_top_z_distance"
                | "support_bottom_z_distance"
                | "xy_hole_compensation"
                | "xy_contour_compensation"
                // BBS: the following params affect bottomBridge surface type detection.
                | "bridge_no_support"
                | "max_bridge_length"
                | "support_critical_regions_only"
                | "hole_to_polyhole"
                | "hole_to_polyhole_threshold"
                | "hole_to_polyhole_twisted" => steps.push(PrintObjectStep::Slice),
                // `support_type` and `support_interface_top_layers` appear in both
                // the posSlice list and the posSupportMaterial list upstream; the
                // first `else if` wins, so they invalidate posSlice only.
                "support_type" | "support_interface_top_layers" => steps.push(PrintObjectStep::Slice),
                "enable_support" => {
                    steps.push(PrintObjectStep::SupportMaterial);
                    if self.config.support_top_z_distance() == 0. {
                        // Enabling / disabling supports while a soluble support
                        // interface is enabled changes the bridging logic (bridging
                        // enabled without supports, disabled with supports). Reset
                        // everything. See GH #1482 for details.
                        steps.push(PrintObjectStep::Slice);
                    }
                }
                "support_angle"
                | "support_on_build_plate_only"
                | "support_remove_small_overhang"
                | "enforce_support_layers"
                | "support_filament"
                | "support_line_width"
                | "support_interface_bottom_layers"
                | "support_interface_pattern"
                | "support_interface_loop_pattern"
                | "support_interface_filament"
                | "support_interface_not_for_body"
                | "support_interface_spacing"
                | "support_bottom_interface_spacing"
                | "support_base_pattern"
                | "support_style"
                | "support_object_xy_distance"
                | "support_object_first_layer_gap"
                | "support_base_pattern_spacing"
                | "support_expansion"
                | "independent_support_layer_height"
                | "support_threshold_angle"
                | "support_threshold_overlap"
                | "support_ironing"
                | "support_ironing_pattern"
                | "support_ironing_flow"
                | "support_ironing_spacing"
                | "raft_expansion"
                | "raft_first_layer_density"
                | "raft_first_layer_expansion"
                | "tree_support_auto_brim"
                | "tree_support_brim_width"
                | "tree_support_top_rate"
                | "tree_support_branch_distance"
                | "tree_support_branch_distance_organic"
                | "tree_support_tip_diameter"
                | "tree_support_branch_diameter"
                | "tree_support_branch_diameter_organic"
                | "tree_support_branch_diameter_angle"
                | "tree_support_branch_angle"
                | "tree_support_branch_angle_organic"
                | "tree_support_angle_slow"
                | "tree_support_wall_count" => steps.push(PrintObjectStep::SupportMaterial),
                // `initial_layer_line_width` is listed in three of upstream's
                // branches; the perimeters branch is the first one that matches.
                "initial_layer_line_width" => steps.push(PrintObjectStep::Perimeters),
                "bottom_shell_layers" | "top_shell_layers" => steps.push(PrintObjectStep::Slice),
                "interface_shells"
                | "infill_multiline"
                | "infill_combination"
                | "infill_combination_max_layer_height"
                | "bottom_shell_thickness"
                | "top_shell_thickness"
                | "minimum_sparse_infill_area"
                | "sparse_infill_filament"
                | "solid_infill_filament"
                | "sparse_infill_line_width"
                | "skin_infill_line_width"
                | "skeleton_infill_line_width"
                | "infill_direction"
                | "solid_infill_direction"
                | "align_infill_direction_to_model"
                | "extra_solid_infills"
                | "ensure_vertical_shell_thickness"
                | "bridge_angle"
                | "internal_bridge_angle"
                | "bridge_density"
                | "internal_bridge_density" => steps.push(PrintObjectStep::PrepareInfill),
                "top_surface_pattern"
                | "bottom_surface_pattern"
                | "internal_solid_infill_pattern"
                | "external_fill_link_max_length"
                | "infill_anchor"
                | "infill_anchor_max"
                | "top_surface_line_width"
                | "top_surface_density"
                | "bottom_surface_density"
                | "small_area_infill_flow_compensation"
                | "lateral_lattice_angle_1"
                | "lateral_lattice_angle_2"
                | "infill_overhang_angle" => steps.push(PrintObjectStep::Infill),
                "sparse_infill_pattern"
                | "symmetric_infill_y_axis"
                | "infill_shift_step"
                | "sparse_infill_rotate_template"
                | "solid_infill_rotate_template"
                | "skeleton_infill_density"
                | "skin_infill_density"
                | "infill_lock_depth"
                | "skin_infill_depth" => steps.push(PrintObjectStep::PrepareInfill),
                "sparse_infill_density" => {
                    // One likely wants to reslice only when switching between zero
                    // infill (to simulate a boolean difference), normal infill and
                    // 100 % (solid) infill.
                    let old_density = float_of(old_config, opt_key).unwrap_or(0.);
                    let new_density = float_of(new_config, opt_key).unwrap_or(0.);
                    // FIXME (upstream) Vojtech is not quite sure about the 100 %
                    // here, maybe it is not needed.
                    let approx = |a: f64, b: f64| crate::libslic3r::is_approx_f64(a, b, crate::libslic3r::EPSILON);
                    if approx(old_density, 0.)
                        || approx(old_density, 100.)
                        || approx(new_density, 0.)
                        || approx(new_density, 100.)
                    {
                        steps.push(PrintObjectStep::Perimeters);
                    }
                    steps.push(PrintObjectStep::PrepareInfill);
                }
                "internal_solid_infill_line_width" => {
                    // This value is used for calculating the perimeter / infill
                    // overlap, thus the perimeters need to be recalculated.
                    steps.push(PrintObjectStep::Perimeters);
                    steps.push(PrintObjectStep::PrepareInfill);
                }
                "outer_wall_line_width"
                | "wall_filament"
                | "fuzzy_skin"
                | "fuzzy_skin_thickness"
                | "fuzzy_skin_point_distance"
                | "fuzzy_skin_first_layer"
                | "fuzzy_skin_mode"
                | "fuzzy_skin_noise_type"
                | "fuzzy_skin_scale"
                | "fuzzy_skin_octaves"
                | "fuzzy_skin_persistence"
                | "overhang_reverse"
                | "overhang_reverse_internal_only"
                | "overhang_reverse_threshold"
                | "wall_direction"
                | "enable_overhang_speed"
                | "detect_thin_wall"
                | "precise_outer_wall" => {
                    steps.push(PrintObjectStep::Perimeters);
                    steps.push(PrintObjectStep::SupportMaterial);
                }
                "bridge_flow" | "internal_bridge_flow" => {
                    if self.config.support_top_z_distance() > 0. {
                        // Only invalidate due to bridging if bridging is enabled.
                        // If "support_top_z_distance" is modified later, the
                        // complete PrintObject is invalidated anyway.
                        steps.push(PrintObjectStep::Perimeters);
                        steps.push(PrintObjectStep::Infill);
                        steps.push(PrintObjectStep::SupportMaterial);
                    }
                }
                "wall_generator"
                | "wall_transition_length"
                | "wall_transition_filter_deviation"
                | "wall_transition_angle"
                | "wall_distribution_count"
                | "min_feature_size"
                | "min_length_factor"
                | "min_bead_width" => steps.push(PrintObjectStep::Slice),
                "seam_position"
                | "seam_slope_type"
                | "seam_slope_conditional"
                | "scarf_angle_threshold"
                | "scarf_overhang_threshold"
                | "scarf_joint_speed"
                | "scarf_joint_flow_ratio"
                | "seam_slope_start_height"
                | "seam_slope_entire_loop"
                | "seam_slope_min_length"
                | "seam_slope_steps"
                | "seam_slope_inner_walls"
                | "support_interface_speed"
                | "overhang_1_4_speed"
                | "overhang_2_4_speed"
                | "overhang_3_4_speed"
                | "overhang_4_4_speed"
                | "bridge_speed"
                | "internal_bridge_speed"
                | "bed_mesh_min"
                | "bed_mesh_max"
                | "adaptive_bed_mesh_margin"
                | "bed_mesh_probe_distance" => print_steps.push(PrintStep::GCodeExport),
                "flush_into_infill" | "flush_into_objects" | "flush_into_support" => {
                    print_steps.push(PrintStep::WipeTower);
                    print_steps.push(PrintStep::GCodeExport);
                }
                _ => {
                    // For legacy, if we cannot handle this option let's invalidate
                    // all steps. Upstream's `PrintObject::invalidate_all_steps()`
                    // also invalidates every `Print` step; without a back-pointer
                    // that half is returned to the caller.
                    self.invalidate_all_steps(ctl);
                    invalidated = true;
                    print_steps.extend_from_slice(&[
                        PrintStep::WipeTower,
                        PrintStep::SkirtBrim,
                        PrintStep::GCodeExport,
                        PrintStep::ConflictCheck,
                    ]);
                }
            }
        }

        steps.sort_unstable_by_key(|s| *s as usize);
        steps.dedup();
        for step in steps {
            let (inv, ps) = self.invalidate_step(step, ctl);
            invalidated |= inv;
            print_steps.extend_from_slice(ps);
        }
        (invalidated, print_steps)
    }
}
