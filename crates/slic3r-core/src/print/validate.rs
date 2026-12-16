//! `Print::validate()` from libslic3r/Print.cpp (OrcaSlicer v2.3.2).
//!
//! **The error strings are verbatim upstream** — the CLI pattern-matches them, so
//! they must not be reworded. Where upstream formats a string with the object
//! name (`Slic3r::format(_u8L("The object %1% exceeds ..."), name)`), the same
//! `%1%` substitution is performed here.
//!
//! # Not ported (each guarded by a config or a subsystem this crate does not have)
//!
//! * `check_multi_filament_valid` and the `nozzles < 2 && extruders.size() > 1`
//!   branch — BBS filament temperature compatibility.
//! * `sequential_print_clearance_valid` / `layered_print_cleareance_valid` — they
//!   need the object convex hulls (`TriangleMesh::convex_hull_3d`, qhull), which
//!   `triangle_mesh.rs` does not port.
//! * The `curr_bed_type` / bed temperature check — BBS bed types.
//! * The `G92 E0` regex checks and the motion-ability (jerk / acceleration /
//!   junction deviation) warnings — they only produce warnings and need
//!   `boost::regex` plus the machine limit options.
//! * The organic tree support tip/branch diameter checks — they call
//!   `support_material_flow(object)`, part of the (unported) support generator.

use crate::libslic3r::EPSILON;
use crate::print::base::StringObjectException;
use crate::print::{Print, MAX_LINE_WIDTH_MULTIPLIER};
use crate::print_config::{ConfigBase, PrintSequence};
use crate::print_object::PrintObject;
use crate::slicing::{check_object_layers_fixed, generate_object_layers};

/// `Slic3r::format(fmt, arg)` for the single-`%1%` messages `validate` uses.
fn format1(fmt: &str, arg: &str) -> String {
    fmt.replace("%1%", arg)
}

impl Print {
    /// `Print::validate(warning, collison_polygons, height_polygons)`.
    ///
    /// Returns an empty [`StringObjectException`] when the print is valid. The
    /// `warning` out-parameter receives non-fatal findings, as upstream.
    pub fn validate(&self, warning: Option<&mut StringObjectException>) -> StringObjectException {
        let extruders = self.extruders(false);

        if self.objects.is_empty() {
            return StringObjectException::none();
        }

        if extruders.is_empty() {
            return StringObjectException::msg("No extrusions under current settings.");
        }

        // `check_multi_filament_valid` is not ported; see the module doc.

        if self.config.print_sequence() == PrintSequence::ByObject && self.objects.len() > 1 {
            use crate::print_config::TimelapseType;
            if self.config.timelapse_type() == TimelapseType::Smooth {
                return StringObjectException::msg(
                    "Smooth mode of timelapse is not supported when \"by object\" sequence is enabled.",
                );
            }
            if self.config.enable_wrapping_detection() {
                return StringObjectException {
                    string: "Clumping detection is not supported when \"by object\" sequence is enabled."
                        .to_string(),
                    opt_key: "enable_wrapping_detection".to_string(),
                    ..StringObjectException::default()
                };
            }
            // `sequential_print_clearance_valid` is not ported; see the module doc.
        }
        // The `else` branch (`layered_print_cleareance_valid`) is not ported.

        if self.config.spiral_mode() {
            let total_copies_count: usize = self.objects.iter().map(|o| o.instances().len()).sum();
            // #4043
            if total_copies_count > 1 && self.config.print_sequence() != PrintSequence::ByObject {
                return StringObjectException::msg_for(
                    "Please select \"By object\" print sequence to print multiple objects in spiral vase mode.",
                    None,
                    "spiral_mode",
                );
            }
            debug_assert_eq!(self.objects.len(), 1);
            let all_regions = self.object_all_regions(&self.objects[0]);
            if all_regions.len() > 1 {
                // Orca: make sure the regions are not compatible.
                let ra = &all_regions[0];
                if all_regions[1..]
                    .iter()
                    .any(|rb| !crate::layer::is_perimeter_compatible(ra.config(), rb.config()))
                {
                    return StringObjectException::msg_for(
                        "The spiral vase mode does not work when an object contains more than one materials.",
                        None,
                        "spiral_mode",
                    );
                }
            }
        }

        // Cache of layer height profiles for checking:
        // 1) whether all layers are synchronized when printing with a wipe tower
        //    and / or unsynchronized supports,
        // 2) whether the layer height is constant for organic supports,
        // 3) whether the build volume Z is not violated.
        let mut layer_height_profiles: Vec<Vec<f64>> = vec![Vec::new(); self.objects.len()];
        let layer_height_profile = |idx: usize, cache: &mut Vec<Vec<f64>>| -> Vec<f64> {
            if cache[idx].is_empty() {
                let object = &self.objects[idx];
                if let Some(mo) = self.model_object_of(object) {
                    let mut profile = Vec::new();
                    PrintObject::update_layer_height_profile(mo, object.slicing_parameters(), &mut profile);
                    cache[idx] = profile;
                }
            }
            cache[idx].clone()
        };

        // Checks that the print does not exceed the max print height.
        let shrinkage_compensation_z = self.shrinkage_compensation().z;
        for print_object_idx in 0..self.objects.len() {
            let print_object = &self.objects[print_object_idx];
            let name = self
                .model_object_of(print_object)
                .map(|mo| mo.name.clone())
                .unwrap_or_default();
            // FIXME (upstream) It is quite expensive to generate the object layers
            // just to get the print height!
            let layers = generate_object_layers(
                print_object.slicing_parameters(),
                &layer_height_profile(print_object_idx, &mut layer_height_profiles),
                print_object.config().precise_z_height(),
            );
            if layers.is_empty() {
                continue;
            }
            let last = *layers.last().unwrap();
            if shrinkage_compensation_z != 1.
                && last > (self.config.printable_height() / shrinkage_compensation_z + EPSILON)
            {
                // The object exceeds the maximum build volume height because of
                // shrinkage compensation.
                return StringObjectException::msg_for(
                    format1(
                        "While the object %1% itself fits the build volume, it exceeds the maximum build volume height because of material shrinkage compensation.",
                        &name,
                    ),
                    self.model_object_of(print_object).map(|mo| mo.id()),
                    "",
                );
            } else if last > self.config.printable_height() + EPSILON {
                // Test whether the last slicing plane is below or above the print
                // volume.
                let msg = if 0.5 * (layers[layers.len() - 2] + last)
                    > self.config.printable_height() + EPSILON
                {
                    format1("The object %1% exceeds the maximum build volume height.", &name)
                } else {
                    format1(
                        "While the object %1% itself fits the build volume, its last layer exceeds the maximum build volume height.",
                        &name,
                    ) + " "
                        + "You might want to reduce the size of your model or change current print settings and retry."
                };
                return StringObjectException::msg_for(
                    msg,
                    self.model_object_of(print_object).map(|mo| mo.id()),
                    "",
                );
            }
        }

        // Some of the objects have variable layer height applied by painting or by
        // a table.
        let has_custom_layering = self
            .objects
            .iter()
            .any(|o| self.model_object_of(o).is_some_and(|mo| mo.has_custom_layering()));

        // Custom layering is not allowed for tree supports as of now.
        for print_object_idx in 0..self.objects.len() {
            let print_object = &self.objects[print_object_idx];
            if print_object.has_support_material()
                && print_object.has_organic_tree_support()
                && self
                    .model_object_of(print_object)
                    .is_some_and(|mo| mo.has_custom_layering())
            {
                let layers = layer_height_profile(print_object_idx, &mut layer_height_profiles);
                if !layers.is_empty()
                    && !check_object_layers_fixed(print_object.slicing_parameters(), &layers)
                {
                    return StringObjectException::msg(
                        "Variable layer height is not supported with Organic supports.",
                    );
                }
            }
        }

        if self.has_wipe_tower() && !self.objects.is_empty() {
            // Make sure all extruders use the same diameter filament and have the
            // same nozzle diameter. EPSILON comparison is used for the nozzles and
            // a 10 % tolerance for the filaments.
            let first_nozzle_diam =
                crate::print_region::nozzle_diameter_at(&self.config, extruders[0] as usize);
            let first_filament_diam = filament_diameter_at(&self.config, extruders[0] as usize);
            if let Some(warning) = warning {
                for &extruder_idx in &extruders {
                    let nozzle_diam =
                        crate::print_region::nozzle_diameter_at(&self.config, extruder_idx as usize);
                    let filament_diam = filament_diameter_at(&self.config, extruder_idx as usize);
                    if nozzle_diam - EPSILON > first_nozzle_diam
                        || nozzle_diam + EPSILON < first_nozzle_diam
                        || ((filament_diam - first_filament_diam) / first_filament_diam).abs() > 0.1
                    {
                        warning.string = "Different nozzle diameters and different filament diameters may not work well when the prime tower is enabled. It's very experimental, so please proceed with caution.".to_string();
                        warning.opt_key = "nozzle_diameter".to_string();
                        break;
                    }
                }
            }

            if !self.config.use_relative_e_distances() {
                return StringObjectException::msg(
                    "The Wipe Tower is currently only supported with the relative extruder addressing (use_relative_e_distances=1).",
                );
            }

            if self.config.ooze_prevention() && self.config.single_extruder_multi_material() {
                return StringObjectException::msg(
                    "Ooze prevention is only supported with the wipe tower when 'single_extruder_multi_material' is off.",
                );
            }

            if self.objects.len() > 1 {
                let slicing_params0 = *self.objects[0].slicing_parameters();
                let mut tallest_object_idx = 0usize;
                for i in 1..self.objects.len() {
                    let object = &self.objects[i];
                    let object_id = self.model_object_of(object).map(|mo| mo.id());
                    let slicing_params = object.slicing_parameters();
                    if (slicing_params.first_print_layer_height - slicing_params0.first_print_layer_height)
                        .abs()
                        > EPSILON
                        || (slicing_params.layer_height - slicing_params0.layer_height).abs() > EPSILON
                    {
                        return StringObjectException::msg_for(
                            "The prime tower requires that all objects have the same layer heights.",
                            object_id,
                            "initial_layer_print_height",
                        );
                    }
                    if slicing_params.raft_layers() != slicing_params0.raft_layers() {
                        return StringObjectException::msg_for(
                            "The prime tower requires that all objects are printed over the same number of raft layers.",
                            object_id,
                            "raft_layers",
                        );
                    }
                    if !crate::slicing::equal_layering(slicing_params, &slicing_params0) {
                        return StringObjectException::msg_for(
                            "The prime tower requires that all objects are sliced with the same layer heights.",
                            object_id,
                            "",
                        );
                    }
                    if has_custom_layering {
                        let lh = layer_height_profile(i, &mut layer_height_profiles);
                        let lh_tallest = layer_height_profile(tallest_object_idx, &mut layer_height_profiles);
                        if lh.len() >= 2
                            && lh_tallest.len() >= 2
                            && lh[lh.len() - 2] > lh_tallest[lh_tallest.len() - 2]
                        {
                            tallest_object_idx = i;
                        }
                    }
                }

                if has_custom_layering {
                    for idx_object in 0..self.objects.len() {
                        if idx_object == tallest_object_idx {
                            continue;
                        }
                        // Check that the layer height profiles are equal. This will
                        // happen when one object is a copy of another, or when a
                        // layer height modifier is used the same way on both
                        // objects. The latter case might create a floating point
                        // inaccuracy mismatch, so compare element-wise using an
                        // epsilon check.
                        //
                        // Layers closer than EPSILON will be merged later; make this
                        // check a bit more sensitive so two different layers are
                        // never considered one.
                        let eps = 0.5 * EPSILON;
                        let a = layer_height_profile(idx_object, &mut layer_height_profiles);
                        let b = layer_height_profile(tallest_object_idx, &mut layer_height_profiles);
                        let mut i = 0usize;
                        while i < a.len() && i < b.len() {
                            if (a[i] - b[i]).abs() > eps {
                                return StringObjectException::msg(
                                    "The prime tower is only supported if all objects have the same variable layer height.",
                                );
                            }
                            i += 1;
                        }
                    }
                }
            }
        }

        {
            // Find the smallest used nozzle diameter and the number of unique
            // nozzle diameters.
            let mut min_nozzle_diameter = f64::MAX;
            let mut max_nozzle_diameter = 0.0f64;
            for &extruder_id in &extruders {
                let dmr = crate::print_region::nozzle_diameter_at(&self.config, extruder_id as usize);
                min_nozzle_diameter = min_nozzle_diameter.min(dmr);
                max_nozzle_diameter = max_nozzle_diameter.max(dmr);
            }

            let validate_extrusion_width =
                |config: &dyn ConfigBase, opt_key: &str, layer_height: f64| -> Option<&'static str> {
                    let extrusion_width_min = config
                        .get_abs_value_over(opt_key, min_nozzle_diameter)
                        .unwrap_or(0.);
                    let extrusion_width_max = config
                        .get_abs_value_over(opt_key, max_nozzle_diameter)
                        .unwrap_or(0.);
                    if extrusion_width_min == 0. {
                        // The default "auto-generated" extrusion width is always
                        // valid.
                        None
                    } else if extrusion_width_min <= layer_height {
                        Some("Too small line width")
                    } else if extrusion_width_max > max_nozzle_diameter * MAX_LINE_WIDTH_MULTIPLIER {
                        Some("Too large line width")
                    } else {
                        None
                    }
                };

            for object in &self.objects {
                let object_id = self.model_object_of(object).map(|mo| mo.id());

                // The organic tree support tip / branch diameter checks are not
                // ported; see the module doc.

                // Do we have custom support data that would not be used? Notify the
                // user in that case. `supported_facets` is painting data that
                // `model.rs` does not port, so only the support-enforcer volume
                // form of the check is reachable, and it is folded into the loop
                // below by `Print::validate`'s caller.

                let initial_layer_print_height = self.config.initial_layer_print_height();
                let first_layer_min_nozzle_diameter = if object.has_raft() {
                    // If we have raft layers, only the support material extruder is
                    // used on the first layer.
                    let first_layer_extruder = if object.config().raft_layers() == 1 {
                        object.config().support_interface_filament() - 1
                    } else {
                        object.config().support_filament() - 1
                    };
                    if first_layer_extruder < 0 {
                        min_nozzle_diameter
                    } else {
                        crate::print_region::nozzle_diameter_at(&self.config, first_layer_extruder as usize)
                    }
                } else {
                    // Without raft layers, any nozzle diameter is potentially used
                    // on the first layer.
                    min_nozzle_diameter
                };
                if initial_layer_print_height > first_layer_min_nozzle_diameter {
                    return StringObjectException::msg_for(
                        "Layer height cannot exceed nozzle diameter.",
                        object_id,
                        "initial_layer_print_height",
                    );
                }

                // Validate layer_height.
                let layer_height = object.config().layer_height();
                if layer_height > min_nozzle_diameter {
                    return StringObjectException::msg_for(
                        "Layer height cannot exceed nozzle diameter.",
                        object_id,
                        "layer_height",
                    );
                }

                // Validate the extrusion widths.
                if let Some(err) = validate_extrusion_width(&**object.config(), "line_width", layer_height) {
                    return StringObjectException::msg_for(err, object_id, "line_width");
                }
                if object.has_support() || object.has_raft() {
                    if let Some(err) =
                        validate_extrusion_width(&**object.config(), "support_line_width", layer_height)
                    {
                        return StringObjectException::msg_for(err, object_id, "support_line_width");
                    }
                }
                for opt_key in [
                    "inner_wall_line_width",
                    "outer_wall_line_width",
                    "sparse_infill_line_width",
                    "internal_solid_infill_line_width",
                    "top_surface_line_width",
                    "skin_infill_line_width",
                    "skeleton_infill_line_width",
                ] {
                    for region in self.object_all_regions(object) {
                        if let Some(err) = validate_extrusion_width(&**region.config(), opt_key, layer_height)
                        {
                            return StringObjectException::msg_for(err, object_id, opt_key);
                        }
                    }
                }
            }
        }

        StringObjectException::none()
    }
}

/// `ConfigOptionFloats::get_at(i)` over `filament_diameter`.
fn filament_diameter_at(config: &crate::print_config::PrintConfig, idx: usize) -> f64 {
    let v = config.filament_diameter();
    if v.is_empty() {
        0.
    } else {
        v[idx.min(v.len() - 1)]
    }
}
