//! `SlicingParameters::create_from_config`, `min_layer_height_from_nozzle`,
//! `max_layer_height_from_nozzle` and `layer_height_profile_from_ranges` from
//! libslic3r/Slicing.cpp (OrcaSlicer v2.3.2).
//!
//! These four functions belong to `Slicing.cpp` and would live in
//! [`crate::slicing`], but they take a `PrintConfig` / `PrintObjectConfig` /
//! `t_layer_config_ranges`, and `slicing` sits *below* `print_config` and `model`
//! in this crate's module order (see the layering in `lib.rs`). They are
//! therefore hosted here, next to their only caller
//! ([`crate::print_object::PrintObject::update_slicing_parameters`]); the doc
//! comment on `slicing.rs` already records them as deferred for this reason.

use crate::libslic3r::EPSILON;
use crate::model::LayerConfigRanges;
use crate::point::Vec3d;
use crate::print_config::{ConfigBase, PrintConfig, PrintObjectConfig};
use crate::slicing::{SlicingParameters, MIN_LAYER_HEIGHT, MIN_LAYER_HEIGHT_DEFAULT};

/// `ConfigOptionFloats::get_at(i)`: clamps to the last element, returns 0 for an
/// empty vector.
fn at(v: &[f64], idx: usize) -> f64 {
    if v.is_empty() {
        0.
    } else {
        v[idx.min(v.len() - 1)]
    }
}

/// `min_layer_height_from_nozzle(print_config, idx_nozzle)`: minimum layer height
/// for the variable layer height algorithm.
///
/// Upstream quirk, preserved: `idx_nozzle` is 1-based and `idx_nozzle - 1` is
/// passed to `ConfigOptionFloats::get_at`, so `idx_nozzle == 0` underflows to
/// `SIZE_MAX` and `get_at` clamps to the *last* element.
pub fn min_layer_height_from_nozzle(print_config: &PrintConfig, idx_nozzle: i32) -> f64 {
    let idx = (idx_nozzle as i64 - 1) as usize;
    let min_layer_height = at(print_config.min_layer_height(), idx);
    if min_layer_height == 0. {
        MIN_LAYER_HEIGHT_DEFAULT
    } else {
        f64::max(MIN_LAYER_HEIGHT, min_layer_height)
    }
}

/// `max_layer_height_from_nozzle(print_config, idx_nozzle)`: maximum layer height
/// for the variable layer height algorithm, 3/4 of a nozzle diameter by default;
/// it may not be smaller than the minimum layer height.
pub fn max_layer_height_from_nozzle(print_config: &PrintConfig, idx_nozzle: i32) -> f64 {
    let idx = (idx_nozzle as i64 - 1) as usize;
    let min_layer_height = min_layer_height_from_nozzle(print_config, idx_nozzle);
    let max_layer_height = at(print_config.max_layer_height(), idx);
    let nozzle_dmr = at(print_config.nozzle_diameter(), idx);
    f64::max(
        min_layer_height,
        if max_layer_height == 0. {
            0.75 * nozzle_dmr
        } else {
            max_layer_height
        },
    )
}

/// `SlicingParameters::create_from_config(print_config, object_config, object_height, object_extruders, object_shrinkage_compensation)`.
pub fn create_from_config(
    print_config: &PrintConfig,
    object_config: &PrintObjectConfig,
    object_height: f64,
    object_extruders: &[u32],
    object_shrinkage_compensation: Vec3d,
) -> SlicingParameters {
    let initial_layer_print_height = if print_config.initial_layer_print_height() <= 0. {
        object_config.layer_height()
    } else {
        print_config.initial_layer_print_height()
    };
    // If `support_filament == 0` resp. `support_interface_filament == 0`,
    // `nozzle_diameter.get_at(size_t(-1))` returns the 0th nozzle diameter, which
    // is consistent with the requirement that support will not trigger a tool
    // change but use the current nozzle instead. In that case all the nozzles have
    // to be of the same diameter.
    let support_material_extruder_dmr = at(
        print_config.nozzle_diameter(),
        (object_config.support_filament() as i64 - 1) as usize,
    );
    let support_material_interface_extruder_dmr = at(
        print_config.nozzle_diameter(),
        (object_config.support_interface_filament() as i64 - 1) as usize,
    );
    let soluble_interface = object_config.support_top_z_distance() == 0.;

    let mut params = SlicingParameters {
        layer_height: object_config.layer_height(),
        first_print_layer_height: initial_layer_print_height,
        first_object_layer_height: initial_layer_print_height,
        object_print_z_min: 0.,
        // Orca: XYZ filament compensation.
        object_print_z_max: object_height * object_shrinkage_compensation.z,
        object_print_z_uncompensated_max: object_height,
        ..SlicingParameters::default()
    };
    params.object_shrinkage_compensation_z = object_shrinkage_compensation.z;
    params.base_raft_layers = object_config.raft_layers().max(0) as usize;
    params.soluble_interface = soluble_interface;

    // Minimum / maximum of the minimum layer height over all extruders.
    params.min_layer_height = MIN_LAYER_HEIGHT;
    params.max_layer_height = f64::MAX;
    if object_config.enable_support()
        || params.base_raft_layers > 0
        || object_config.enforce_support_layers() > 0
    {
        // Has some form of support. Add the support layers to the minimum /
        // maximum layer height limits.
        params.min_layer_height = f64::max(
            min_layer_height_from_nozzle(print_config, object_config.support_filament()),
            min_layer_height_from_nozzle(print_config, object_config.support_interface_filament()),
        );
        params.max_layer_height = f64::min(
            max_layer_height_from_nozzle(print_config, object_config.support_filament()),
            max_layer_height_from_nozzle(print_config, object_config.support_interface_filament()),
        );
        params.max_suport_layer_height = params.max_layer_height;
    }
    if object_extruders.is_empty() {
        params.min_layer_height = f64::max(
            params.min_layer_height,
            min_layer_height_from_nozzle(print_config, 0),
        );
        params.max_layer_height = f64::min(
            params.max_layer_height,
            max_layer_height_from_nozzle(print_config, 0),
        );
    } else {
        for &extruder_id in object_extruders {
            params.min_layer_height = f64::max(
                params.min_layer_height,
                min_layer_height_from_nozzle(print_config, extruder_id as i32),
            );
            params.max_layer_height = f64::min(
                params.max_layer_height,
                max_layer_height_from_nozzle(print_config, extruder_id as i32),
            );
        }
    }
    params.min_layer_height = f64::min(params.min_layer_height, params.layer_height);
    params.max_layer_height = f64::max(params.max_layer_height, params.layer_height);

    if !soluble_interface {
        params.gap_raft_object = object_config.raft_contact_distance();
        // BBS.
        params.gap_object_support = object_config.support_bottom_z_distance();
        params.gap_support_object = object_config.support_top_z_distance();

        if !print_config.independent_support_layer_height() {
            let lh = object_config.layer_height();
            params.gap_raft_object = (params.gap_raft_object / lh + EPSILON).round() * lh;
            params.gap_object_support = (params.gap_object_support / lh + EPSILON).round() * lh;
            params.gap_support_object = (params.gap_support_object / lh + EPSILON).round() * lh;
        }
    }

    if params.base_raft_layers > 0 {
        params.interface_raft_layers = params.base_raft_layers.div_ceil(2);
        params.base_raft_layers -= params.interface_raft_layers;
        // Use as large as possible layer height for the intermediate raft layers.
        params.base_raft_layer_height = f64::max(params.layer_height, 0.75 * support_material_extruder_dmr);
        params.interface_raft_layer_height = f64::max(
            params.layer_height,
            0.75 * support_material_interface_extruder_dmr,
        );
        params.first_object_layer_bridging = false;
        params.contact_raft_layer_height = f64::max(
            params.layer_height,
            0.75 * support_material_interface_extruder_dmr,
        );
        params.first_object_layer_height = params.layer_height;
    }

    if params.has_raft() {
        // Raise the first object layer Z by the thickness of the raft itself plus
        // the extra distance required by the support material logic.
        // FIXME (upstream) The last raft layer is the contact layer, which shall be
        // printed with a bridging flow for ease of separation. Currently it is not.
        if params.raft_layers() == 1 {
            // There is only the contact layer.
            params.contact_raft_layer_height = initial_layer_print_height;
            params.raft_contact_top_z = initial_layer_print_height;
        } else {
            debug_assert!(params.base_raft_layers > 0);
            debug_assert!(params.interface_raft_layers > 0);
            // The number of base raft layers is decreased by the first layer.
            params.raft_base_top_z = initial_layer_print_height
                + (params.base_raft_layers - 1) as f64 * params.base_raft_layer_height;
            // The number of interface raft layers is decreased by the contact layer.
            params.raft_interface_top_z = params.raft_base_top_z
                + (params.interface_raft_layers - 1) as f64 * params.interface_raft_layer_height;
            params.raft_contact_top_z = params.raft_interface_top_z + params.contact_raft_layer_height;
        }
        let print_z = params.raft_contact_top_z + params.gap_raft_object;
        params.object_print_z_min = print_z;
        params.object_print_z_max += print_z;
        params.object_print_z_uncompensated_max += print_z;
    }

    params.valid = true;
    params
}

/// `PrintObject::slicing_parameters(full_config, model_object, object_max_z, object_shrinkage_compensation)`
/// (the static overload used by `Print::validate`).
///
/// It rebuilds the three static configs out of a `DynamicPrintConfig`, folds the
/// `ModelObject` overrides onto them and collects the object's extruders, then
/// calls `create_from_config`.
pub fn slicing_parameters_from_config(
    full_config: &crate::print_config::DynamicPrintConfig,
    model_object: &crate::model::ModelObject,
    object_max_z: f64,
    object_shrinkage_compensation: Vec3d,
) -> SlicingParameters {
    use crate::print_config::{BrimType, PrintRegionConfig};
    use crate::print_region::PrintRegion;

    let mut print_config = PrintConfig::defaults();
    let mut object_config = PrintObjectConfig::defaults();
    let mut default_region_config = PrintRegionConfig::defaults();
    let _ = print_config.apply(full_config, true);
    let _ = object_config.apply(full_config, true);
    let _ = default_region_config.apply(full_config, true);
    // BBS.
    let filament_extruders = print_config.filament_diameter().len();
    object_config = super::object_config_from_model_object(&object_config, model_object, filament_extruders);

    let has_brim = object_config.brim_type() != BrimType::NoBrim && object_config.brim_width() > 0.;
    let mut object_extruders: Vec<u32> = Vec::new();
    for model_volume in &model_object.volumes {
        if model_volume.is_model_part() {
            PrintRegion::collect_object_printing_extruders_static(
                &print_config,
                &super::region_config_from_model_volume(
                    &default_region_config,
                    None,
                    model_object,
                    model_volume,
                    filament_extruders,
                ),
                has_brim,
                &mut object_extruders,
            );
            for range_config in model_object.layer_config_ranges.values() {
                if range_config.has("wall_filament")
                    || range_config.has("sparse_infill_filament")
                    || range_config.has("solid_infill_filament")
                {
                    PrintRegion::collect_object_printing_extruders_static(
                        &print_config,
                        &super::region_config_from_model_volume(
                            &default_region_config,
                            Some(range_config.get()),
                            model_object,
                            model_volume,
                            filament_extruders,
                        ),
                        has_brim,
                        &mut object_extruders,
                    );
                }
            }
        }
    }
    object_extruders.sort_unstable();
    object_extruders.dedup();
    // FIXME (upstream) add painting extruders.

    let object_max_z = if object_max_z <= 0. {
        model_object
            .raw_bounding_box()
            .map(|bb| bb.size().z)
            .unwrap_or(0.)
    } else {
        object_max_z
    };
    create_from_config(
        &print_config,
        &object_config,
        object_max_z,
        &object_extruders,
        object_shrinkage_compensation,
    )
}

/// `layer_height_profile_from_ranges(slicing_params, layer_config_ranges)`.
///
/// Converts `layer_config_ranges` to a layer height profile. Both are referenced
/// to z = 0, meaning the raft layers are not accounted for in the height profile
/// and the printed object may be lifted by the raft thickness at G-code
/// generation time.
pub fn layer_height_profile_from_ranges(
    slicing_params: &SlicingParameters,
    layer_config_ranges: &LayerConfigRanges,
) -> Vec<f64> {
    // 1) If there are any height ranges, trim one by the other to make them
    // non-overlapping. Insert the 1st layer if fixed.
    let mut ranges_non_overlapping: Vec<((f64, f64), f64)> =
        Vec::with_capacity(layer_config_ranges.len() * 4);
    if slicing_params.first_object_layer_height_fixed() {
        ranges_non_overlapping.push((
            (0., slicing_params.first_object_layer_height),
            slicing_params.first_object_layer_height,
        ));
    }
    // The height ranges are sorted lexicographically by low / high layer boundaries.
    for (range, cfg) in layer_config_ranges.iter() {
        let mut lo = range.0;
        let hi = f64::min(range.1, slicing_params.object_print_z_height());
        let Some(height) = cfg.get().option("layer_height").and_then(|o| o.get_float().ok()) else {
            continue;
        };
        if let Some(last) = ranges_non_overlapping.last() {
            // Trim the current low with the last high.
            lo = f64::max(lo, last.0 .1);
        }
        if lo + EPSILON < hi {
            // Ignore too narrow ranges.
            ranges_non_overlapping.push(((lo, hi), height));
        }
    }

    // 2) Convert the trimmed ranges to a height profile, filling in the undefined
    // intervals between z = 0 and the object top with `slicing_params.layer_height`.
    let mut layer_height_profile: Vec<f64> = Vec::new();

    fn last_z(p: &[f64]) -> f64 {
        if p.is_empty() {
            0.
        } else {
            p[p.len() - 2]
        }
    }
    fn is_approx(a: f64, b: f64) -> bool {
        (a - b).abs() < EPSILON
    }
    fn lh_append(p: &mut Vec<f64>, z: f64, layer_height: f64) {
        if !p.is_empty() {
            let last_z_matches = is_approx(p[p.len() - 2], z);
            let last_h_matches = is_approx(p[p.len() - 1], layer_height);
            if last_h_matches {
                if last_z_matches {
                    // Drop a duplicate.
                    return;
                }
                if p.len() >= 4 && is_approx(p[p.len() - 3], layer_height) {
                    // Third repetition of the same layer_height. Update z of the
                    // last entry.
                    let n = p.len();
                    p[n - 2] = z;
                    return;
                }
            }
        }
        p.push(z);
        p.push(layer_height);
    }

    for ((lo, hi), height) in ranges_non_overlapping {
        let z = last_z(&layer_height_profile);
        if lo > z + EPSILON {
            // Insert a step of normal layer height.
            lh_append(&mut layer_height_profile, z, slicing_params.layer_height);
            lh_append(&mut layer_height_profile, lo, slicing_params.layer_height);
        }
        // Insert a step of the overridden layer height.
        lh_append(&mut layer_height_profile, lo, height);
        lh_append(&mut layer_height_profile, hi, height);
    }

    let z = last_z(&layer_height_profile);
    if z < slicing_params.object_print_z_uncompensated_height() {
        // Insert a step of normal layer height up to the object top.
        lh_append(&mut layer_height_profile, z, slicing_params.layer_height);
        lh_append(
            &mut layer_height_profile,
            slicing_params.object_print_z_uncompensated_height(),
            slicing_params.layer_height,
        );
    }

    layer_height_profile
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::ConfigOption;

    fn defaults() -> (PrintConfig, PrintObjectConfig) {
        (PrintConfig::defaults(), PrintObjectConfig::defaults())
    }

    #[test]
    fn a_plain_object_gets_a_valid_parameter_set() {
        let (pc, oc) = defaults();
        let p = create_from_config(&pc, &oc, 20., &[0], Vec3d::new(1., 1., 1.));
        assert!(p.valid);
        assert_eq!(p.raft_layers(), 0);
        assert!((p.object_print_z_max - 20.).abs() < 1e-12);
        assert_eq!(p.object_print_z_min, 0.);
        assert!((p.layer_height - oc.layer_height()).abs() < 1e-12);
    }

    #[test]
    fn shrinkage_compensation_scales_the_object_height() {
        let (pc, oc) = defaults();
        let p = create_from_config(&pc, &oc, 20., &[0], Vec3d::new(1., 1., 1.01));
        assert!((p.object_print_z_max - 20.2).abs() < 1e-9);
        // The uncompensated height is the raw one.
        assert!((p.object_print_z_uncompensated_max - 20.).abs() < 1e-12);
    }

    #[test]
    fn a_raft_lifts_the_object() {
        let (pc, mut oc) = defaults();
        oc.set_option("raft_layers", ConfigOption::Int(4));
        let p = create_from_config(&pc, &oc, 20., &[0], Vec3d::new(1., 1., 1.));
        assert!(p.has_raft());
        assert_eq!(p.raft_layers(), 4);
        // interface_raft_layers = (4 + 1) / 2 = 2, base = 4 - 2 = 2.
        assert_eq!(p.interface_raft_layers, 2);
        assert_eq!(p.base_raft_layers, 2);
        assert!(p.object_print_z_min > 0.);
        assert!((p.object_print_z_max - (20. + p.object_print_z_min)).abs() < 1e-9);
    }

    #[test]
    fn a_single_raft_layer_is_only_the_contact_layer() {
        let (pc, mut oc) = defaults();
        oc.set_option("raft_layers", ConfigOption::Int(1));
        let p = create_from_config(&pc, &oc, 20., &[0], Vec3d::new(1., 1., 1.));
        assert_eq!(p.raft_layers(), 1);
        assert!((p.raft_contact_top_z - pc.initial_layer_print_height()).abs() < 1e-12);
    }

    #[test]
    fn min_layer_height_from_nozzle_underflows_to_the_last_element() {
        let pc = PrintConfig::defaults();
        // idx_nozzle == 0 underflows to SIZE_MAX and get_at() clamps to the last
        // element; with a single-extruder default that is element zero.
        let a = min_layer_height_from_nozzle(&pc, 0);
        let b = min_layer_height_from_nozzle(&pc, pc.min_layer_height().len() as i32);
        assert_eq!(a, b);
    }

    #[test]
    fn max_layer_height_defaults_to_three_quarters_of_the_nozzle() {
        let mut pc = PrintConfig::defaults();
        pc.set_option("max_layer_height", ConfigOption::floats(vec![0.]));
        pc.set_option("nozzle_diameter", ConfigOption::floats(vec![0.4]));
        pc.set_option("min_layer_height", ConfigOption::floats(vec![0.08]));
        assert!((max_layer_height_from_nozzle(&pc, 1) - 0.3).abs() < 1e-12);
    }

    #[test]
    fn an_empty_range_table_yields_a_two_point_profile() {
        let (pc, oc) = defaults();
        let p = create_from_config(&pc, &oc, 20., &[0], Vec3d::new(1., 1., 1.));
        let profile = layer_height_profile_from_ranges(&p, &LayerConfigRanges::new());
        assert_eq!(profile.len() % 2, 0);
        assert!(!profile.is_empty());
        assert_eq!(profile[0], 0.);
        assert!((profile[profile.len() - 2] - p.object_print_z_uncompensated_height()).abs() < 1e-9);
        // Every height in the profile is the regular layer height.
        for h in profile.chunks(2) {
            assert!((h[1] - p.layer_height).abs() < 1e-12);
        }
    }

    #[test]
    fn a_range_override_shows_up_in_the_profile() {
        let (pc, oc) = defaults();
        let p = create_from_config(&pc, &oc, 20., &[0], Vec3d::new(1., 1., 1.));
        let mut ranges = LayerConfigRanges::new();
        let mut cfg = crate::model::ModelConfigObject::new();
        cfg.set_key_value("layer_height", ConfigOption::Float(0.1));
        ranges.insert(crate::model::LayerHeightRangeKey(5., 10.), cfg);
        let profile = layer_height_profile_from_ranges(&p, &ranges);
        assert!(profile.chunks(2).any(|h| (h[1] - 0.1).abs() < 1e-12));
        assert_eq!(profile.len() % 2, 0);
    }
}
