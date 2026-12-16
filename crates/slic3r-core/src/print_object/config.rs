//! Per-object and per-region configuration resolution, from
//! libslic3r/PrintObject.cpp (OrcaSlicer v2.3.2):
//! `object_config_from_model_object`, `apply_to_print_region_config` and
//! `region_config_from_model_volume`.
//!
//! These are the functions `Print::apply` uses to fold the `ModelObject` /
//! `ModelVolume` / layer-range overrides onto the `Print`'s defaults.

use crate::config::ConfigOption;
use crate::model::{ModelObject, ModelVolume};
use crate::print_config::{
    ConfigBase, DynamicPrintConfig, FuzzySkinType, PrintObjectConfig, PrintRegionConfig,
};

/// `clamp_exturder_to_default(opt, num_extruders)` (`PrintConfig.cpp`, upstream's
/// spelling of "extruder").
///
/// Clamp an invalid extruder index to the default extruder (index 1). Note that
/// the *zero* value is left alone: it means "current extruder".
fn clamp_extruder_to_default(config: &mut dyn ConfigBase, key: &str, num_extruders: usize) {
    let v = config.option(key).and_then(|o| o.get_int().ok()).unwrap_or(0);
    if v > num_extruders as i32 {
        // Ignore the extruder index, use the default extruder.
        if let Some(o) = config.option_mut(key, false) {
            *o = ConfigOption::Int(1);
        }
    }
}

/// `PrintObject::object_config_from_model_object(default_object_config, object, num_extruders)`.
pub fn object_config_from_model_object(
    default_object_config: &PrintObjectConfig,
    object: &ModelObject,
    num_extruders: usize,
) -> PrintObjectConfig {
    let mut config = default_object_config.clone();
    {
        let mut src_normalized = object.config.get().clone();
        src_normalized.normalize_fdm(1);
        let _ = config.apply(&src_normalized, true);
    }
    // Clamp invalid extruders to the default extruder (with index 1).
    clamp_extruder_to_default(&mut config, "support_filament", num_extruders);
    clamp_extruder_to_default(&mut config, "support_interface_filament", num_extruders);
    config
}

/// `key_extruder`.
const KEY_EXTRUDER: &str = "extruder";
/// `keys_extruders`.
const KEYS_EXTRUDERS: [&str; 3] = ["sparse_infill_filament", "solid_infill_filament", "wall_filament"];

/// `apply_to_print_region_config(out, in)`.
fn apply_to_print_region_config(out: &mut PrintRegionConfig, input: &DynamicPrintConfig) {
    // 1) Copy the "extruder" key to sparse_infill_filament and wall_filament.
    if let Some(opt_extruder) = input.option(KEY_EXTRUDER) {
        if let Ok(extruder) = opt_extruder.get_int() {
            if extruder != 0 {
                // Not a default extruder.
                out.set_option("sparse_infill_filament", ConfigOption::Int(extruder));
                out.set_option("solid_infill_filament", ConfigOption::Int(extruder));
                out.set_option("wall_filament", ConfigOption::Int(extruder));
            }
        }
    }
    // 2) Copy the rest of the values.
    //
    // Upstream iterates `in`'s `std::map` in key order; `DynamicPrintConfig::keys()`
    // is likewise sorted, so the evaluation order matches.
    for key in input.keys() {
        if key == KEY_EXTRUDER {
            continue;
        }
        let Some(src) = input.option(&key) else { continue };
        if out.option(&key).is_none() {
            // `out.option(key, false)` returned null: not a PrintRegionConfig key.
            continue;
        }
        if KEYS_EXTRUDERS.contains(&key.as_str()) {
            // Ignore "default" extruders.
            if let Ok(extruder) = src.get_int() {
                if extruder > 0 {
                    out.set_option(&key, ConfigOption::Int(extruder));
                }
            }
        } else {
            out.set_option(&key, src.clone());
        }
    }
}

/// `region_config_from_model_volume(default_or_parent_region_config, layer_range_config, volume, num_extruders)`.
///
/// `volume.material()->config` is not consulted: `model.rs` keeps materials in
/// `Model::materials` rather than reachable from a `ModelVolume`, and the volume
/// carries its material only by id. The `model_object` argument gives the
/// `ModelObject`-level override that upstream reaches through
/// `volume.get_object()->config`.
pub fn region_config_from_model_volume(
    default_or_parent_region_config: &PrintRegionConfig,
    layer_range_config: Option<&DynamicPrintConfig>,
    model_object: &ModelObject,
    volume: &ModelVolume,
    num_extruders: usize,
) -> PrintRegionConfig {
    let mut config = default_or_parent_region_config.clone();
    if volume.is_model_part() {
        // `default_or_parent_region_config` contains the Print's PrintRegionConfig.
        // Override with the ModelObject's PrintRegionConfig values.
        apply_to_print_region_config(&mut config, model_object.config.get());
    } else {
        // `default_or_parent_region_config` contains the parent PrintRegion config,
        // which already contains the ModelVolume's config.
    }
    apply_to_print_region_config(&mut config, volume.config.get());
    if let Some(layer_range_config) = layer_range_config {
        // Not applicable to modifiers.
        debug_assert!(volume.is_model_part());
        apply_to_print_region_config(&mut config, layer_range_config);
    }
    // Clamp invalid extruders to the default extruder (with index 1).
    clamp_extruder_to_default(&mut config, "sparse_infill_filament", num_extruders);
    clamp_extruder_to_default(&mut config, "wall_filament", num_extruders);
    clamp_extruder_to_default(&mut config, "solid_infill_filament", num_extruders);

    let density = config.sparse_infill_density();
    if density < 0.00011 {
        // Switch off infill for very low infill rates; this also avoids a division
        // by zero in the infill generator for these very low rates. See GH #5910.
        config.set_option("sparse_infill_density", ConfigOption::Percent(0.));
    } else {
        config.set_option("sparse_infill_density", ConfigOption::Percent(density.min(100.)));
    }
    if config.fuzzy_skin() != FuzzySkinType::None
        && (config.fuzzy_skin_point_distance() < 0.01 || config.fuzzy_skin_thickness() < 0.001)
    {
        config.set_option("fuzzy_skin", ConfigOption::enum_value(FuzzySkinType::None));
    }
    config
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{Model, ModelVolumeType};
    use crate::triangle_mesh::TriangleMesh;

    fn a_model_object_with_one_part() -> ModelObject {
        let mut mo = ModelObject::new();
        mo.add_volume_typed(TriangleMesh::default(), ModelVolumeType::ModelPart, false);
        mo
    }

    #[test]
    fn object_config_starts_from_the_defaults() {
        let default_object_config = PrintObjectConfig::defaults();
        let mo = a_model_object_with_one_part();
        let cfg = object_config_from_model_object(&default_object_config, &mo, 1);
        assert_eq!(cfg.layer_height(), default_object_config.layer_height());
    }

    #[test]
    fn object_config_takes_the_model_objects_override() {
        let default_object_config = PrintObjectConfig::defaults();
        let mut mo = a_model_object_with_one_part();
        mo.config.set_key_value("layer_height", ConfigOption::Float(0.3));
        let cfg = object_config_from_model_object(&default_object_config, &mo, 1);
        assert!((cfg.layer_height() - 0.3).abs() < 1e-12);
    }

    #[test]
    fn an_out_of_range_support_filament_is_clamped_to_one() {
        let default_object_config = PrintObjectConfig::defaults();
        let mut mo = a_model_object_with_one_part();
        mo.config.set_key_value("support_filament", ConfigOption::Int(7));
        let cfg = object_config_from_model_object(&default_object_config, &mo, 2);
        assert_eq!(cfg.support_filament(), 1);
    }

    #[test]
    fn the_extruder_key_fans_out_to_the_three_filament_keys() {
        let default_region_config = PrintRegionConfig::defaults();
        let mut mo = a_model_object_with_one_part();
        mo.config.set_key_value("extruder", ConfigOption::Int(3));
        let volume = mo.volumes[0].clone();
        let cfg = region_config_from_model_volume(&default_region_config, None, &mo, &volume, 4);
        assert_eq!(cfg.wall_filament(), 3);
        assert_eq!(cfg.solid_infill_filament(), 3);
        assert_eq!(cfg.sparse_infill_filament(), 3);
    }

    #[test]
    fn a_very_low_infill_density_is_switched_off() {
        let mut default_region_config = PrintRegionConfig::defaults();
        default_region_config.set_option("sparse_infill_density", ConfigOption::Percent(0.00005));
        let mo = a_model_object_with_one_part();
        let volume = mo.volumes[0].clone();
        let cfg = region_config_from_model_volume(&default_region_config, None, &mo, &volume, 1);
        assert_eq!(cfg.sparse_infill_density(), 0.);
    }

    #[test]
    fn infill_density_is_capped_at_100_percent() {
        let mut default_region_config = PrintRegionConfig::defaults();
        default_region_config.set_option("sparse_infill_density", ConfigOption::Percent(250.));
        let mo = a_model_object_with_one_part();
        let volume = mo.volumes[0].clone();
        let cfg = region_config_from_model_volume(&default_region_config, None, &mo, &volume, 1);
        assert_eq!(cfg.sparse_infill_density(), 100.);
    }

    #[test]
    fn a_layer_range_config_overrides_the_object() {
        let default_region_config = PrintRegionConfig::defaults();
        let mo = a_model_object_with_one_part();
        let volume = mo.volumes[0].clone();
        let mut range = DynamicPrintConfig::new();
        range.set_key_value("wall_loops", ConfigOption::Int(9));
        let cfg = region_config_from_model_volume(&default_region_config, Some(&range), &mo, &volume, 1);
        assert_eq!(cfg.wall_loops(), 9);
    }

    #[test]
    fn a_zero_filament_key_is_ignored_as_the_default_extruder() {
        let mut default_region_config = PrintRegionConfig::defaults();
        default_region_config.set_option("wall_filament", ConfigOption::Int(2));
        let mo = a_model_object_with_one_part();
        let mut volume = mo.volumes[0].clone();
        volume.config.set_key_value("wall_filament", ConfigOption::Int(0));
        let cfg = region_config_from_model_volume(&default_region_config, None, &mo, &volume, 4);
        // Upstream skips a non-positive extruder rather than writing it through.
        assert_eq!(cfg.wall_filament(), 2);
        let _ = Model::new();
    }
}
