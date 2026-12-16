//! Port of libslic3r/PrintRegion.cpp and the `PrintRegion` class declared in
//! libslic3r/Print.hpp (OrcaSlicer v2.3.2).
//!
//! # Ownership model
//!
//! Upstream a `PrintRegion` lives in `Print::m_print_regions` (a vector of
//! `std::unique_ptr`) and every `LayerRegion` holds a `const PrintRegion*` into
//! it, while `PrintRegion::flow()` reaches back to the `PrintObject` that is
//! asking. This port keeps `PrintRegion` a plain value type:
//!
//! * `print_region_id` is the index into the owner's `Vec<PrintRegion>` (the
//!   `Print`, next wave); `-1` means "not registered yet", as upstream.
//! * `print_object_region_id` is the index into the `PrintObject`'s own region
//!   list, likewise `-1` when unset.
//! * [`LayerRegion`](crate::layer_region::LayerRegion) stores that index, not a
//!   pointer, and every method that needs the region takes `&PrintRegion`.
//! * [`PrintRegion::flow`] takes the two configs and the nozzle diameter it needs
//!   explicitly instead of reaching through `object.print()->config()`. The
//!   `PrintObject`-shaped convenience wrapper lands with `PrintObject`.
//!
//! `m_ref_cnt` and the `print_region_ref_*` friend helpers are not ported: they
//! exist so that `Print::apply()` can garbage-collect unreferenced regions out of
//! a `std::vector<std::unique_ptr<PrintRegion>>`, which is a `Print` concern.

use crate::flow::{Flow, FlowResult, FlowRole};
use crate::libslic3r::CoordF;
use crate::print_config::{ConfigBase, PrintConfig, PrintObjectConfig, PrintRegionConfig};

/// `Slic3r::PrintRegion`.
#[derive(Debug, Clone)]
pub struct PrintRegion {
    config: PrintRegionConfig,
    config_hash: u64,
    print_region_id: i32,
    print_object_region_id: i32,
}

impl Default for PrintRegion {
    /// `PrintRegion() = default`.
    fn default() -> Self {
        let config = PrintRegionConfig::defaults();
        let config_hash = config_hash_of(&config);
        Self {
            config,
            config_hash,
            print_region_id: -1,
            print_object_region_id: -1,
        }
    }
}

/// `ConfigBase::hash()`.
///
/// Upstream is `boost::hash_combine` over `ConfigOption::hash()` of every key, in
/// `keys()` order. `ConfigOption::hash()` is not ported in this crate's config
/// module, so this hashes the option's *serialised* form instead. The hash is
/// only ever used as a cheap pre-filter in front of a full `config()` comparison
/// (see [`PrintRegion::eq`]), so any function that is stable and agrees with
/// equality is correct; the numeric values differ from upstream's.
pub fn config_hash_of(config: &PrintRegionConfig) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    for key in config.keys() {
        if let Ok(s) = config.opt_serialize(&key) {
            key.hash(&mut hasher);
            s.hash(&mut hasher);
        }
    }
    hasher.finish()
}

impl PrintRegion {
    /// `PrintRegion(const PrintRegionConfig &config)`.
    pub fn new(config: PrintRegionConfig) -> Self {
        let config_hash = config_hash_of(&config);
        Self {
            config,
            config_hash,
            print_region_id: -1,
            print_object_region_id: -1,
        }
    }

    /// `PrintRegion(config, config_hash, print_object_region_id = -1)`.
    pub fn with_hash(config: PrintRegionConfig, config_hash: u64, print_object_region_id: i32) -> Self {
        Self {
            config,
            config_hash,
            print_region_id: -1,
            print_object_region_id,
        }
    }

    /// `PrintRegion::config()`.
    #[inline]
    pub fn config(&self) -> &PrintRegionConfig {
        &self.config
    }

    /// `PrintRegion::config_hash()`.
    #[inline]
    pub fn config_hash(&self) -> u64 {
        self.config_hash
    }

    /// `PrintRegion::print_region_id()`: this region's index in
    /// `Print::m_print_regions`.
    #[inline]
    pub fn print_region_id(&self) -> i32 {
        self.print_region_id
    }

    /// `Print`-side setter for [`PrintRegion::print_region_id`]. Upstream assigns
    /// it through the `friend Print` declaration.
    #[inline]
    pub fn set_print_region_id(&mut self, id: i32) {
        self.print_region_id = id;
    }

    /// `PrintRegion::print_object_region_id()`: this region's index in the owning
    /// `PrintObject`'s region list.
    #[inline]
    pub fn print_object_region_id(&self) -> i32 {
        self.print_object_region_id
    }

    #[inline]
    pub fn set_print_object_region_id(&mut self, id: i32) {
        self.print_object_region_id = id;
    }

    /// `PrintRegion::set_config()`: replaces the config *and* refreshes the hash.
    pub fn set_config(&mut self, config: PrintRegionConfig) {
        self.config = config;
        self.config_hash = config_hash_of(&self.config);
    }

    /// `PrintRegion::extruder(role)`: the 1-based extruder identifier for this
    /// region and role.
    ///
    /// Upstream throws `Slic3r::InvalidArgument("Unknown role")` for any role
    /// other than the five listed; this returns `None` for those.
    pub fn extruder(&self, role: FlowRole) -> Option<u32> {
        let extruder = match role {
            FlowRole::Perimeter | FlowRole::ExternalPerimeter => self.config.wall_filament(),
            FlowRole::Infill => self.config.sparse_infill_filament(),
            FlowRole::SolidInfill | FlowRole::TopSolidInfill => self.config.solid_infill_filament(),
            _ => return None,
        };
        Some(extruder as u32)
    }

    /// `PrintRegion::flow(const PrintObject&, FlowRole, double layer_height, bool first_layer)`.
    ///
    /// The `PrintObject` is decomposed into the two things upstream reads out of
    /// it: the `PrintConfig` of its `Print` and its own `PrintObjectConfig` (for
    /// the `line_width` fallback). Nozzle diameters come from `print_config`.
    ///
    /// Upstream quirk, preserved: `this->extruder(role) - 1` may underflow to
    /// `SIZE_MAX`, and `ConfigOptionFloats::get_at()` then falls back to element
    /// zero. [`nozzle_diameter_at`] reproduces that clamping.
    pub fn flow(
        &self,
        print_config: &PrintConfig,
        object_config: &PrintObjectConfig,
        role: FlowRole,
        layer_height: f64,
        first_layer: bool,
    ) -> FlowResult<Flow> {
        // Get the extrusion width from the configuration (it might be an absolute
        // value, a percent value, or zero for auto).
        let mut config_width = if first_layer && print_config.initial_layer_line_width().value > 0.0 {
            print_config.initial_layer_line_width()
        } else {
            match role {
                FlowRole::ExternalPerimeter => self.config.outer_wall_line_width(),
                FlowRole::Perimeter => self.config.inner_wall_line_width(),
                FlowRole::Infill => self.config.sparse_infill_line_width(),
                FlowRole::SolidInfill => self.config.internal_solid_infill_line_width(),
                FlowRole::TopSolidInfill => self.config.top_surface_line_width(),
                _ => return Err(crate::flow::FlowError::InvalidArgument("Unknown role".into())),
            }
        };

        if config_width.value == 0.0 {
            config_width = object_config.line_width();
        }

        // Get the configured nozzle diameter for the extruder associated to the
        // requested flow role.
        let extruder = self
            .extruder(role)
            .ok_or_else(|| crate::flow::FlowError::InvalidArgument("Unknown role".into()))?;
        let nozzle_diameter = nozzle_diameter_at(print_config, extruder.wrapping_sub(1) as usize) as f32;
        Flow::new_from_config_width(role, config_width, nozzle_diameter, layer_height as f32)
    }

    /// `PrintRegion::nozzle_dmr_avg(print_config)`: the average diameter of the
    /// nozzles participating in extruding this region.
    pub fn nozzle_dmr_avg(&self, print_config: &PrintConfig) -> CoordF {
        (nozzle_diameter_at(print_config, (self.config.wall_filament() as i64 - 1) as usize)
            + nozzle_diameter_at(
                print_config,
                (self.config.sparse_infill_filament() as i64 - 1) as usize,
            )
            + nozzle_diameter_at(
                print_config,
                (self.config.solid_infill_filament() as i64 - 1) as usize,
            ))
            / 3.0
    }

    /// `PrintRegion::bridging_height_avg(print_config)`.
    pub fn bridging_height_avg(&self, print_config: &PrintConfig) -> CoordF {
        self.nozzle_dmr_avg(print_config) * self.config.bridge_flow().sqrt()
    }

    /// `PrintRegion::bridging_flow(role, thick_bridge)`.
    ///
    /// Upstream declares this on `LayerRegion`, not `PrintRegion`, because it
    /// needs the layer height for the non-thick variant. This region-level form
    /// takes the layer height explicitly so that `LayerRegion::bridging_flow` is a
    /// one-liner over it.
    pub fn bridging_flow(
        &self,
        print_config: &PrintConfig,
        object_config: &PrintObjectConfig,
        role: FlowRole,
        layer_height: f64,
        first_layer: bool,
        thick_bridge: bool,
    ) -> FlowResult<Flow> {
        let extruder = self
            .extruder(role)
            .ok_or_else(|| crate::flow::FlowError::InvalidArgument("Unknown role".into()))?;
        let nozzle_diameter = nozzle_diameter_at(print_config, extruder.wrapping_sub(1) as usize) as f32;
        if thick_bridge {
            // The old Slic3r way (different from all other slicers): rounded
            // extrusions with the default bridge spacing.
            Ok(Flow::bridging_flow(
                (self.config.bridge_flow().sqrt() as f32) * nozzle_diameter,
                nozzle_diameter,
            ))
        } else {
            // The same way as other slicers: normal extrusions, `bridge_flow`
            // applied while maintaining the original spacing.
            self.flow(print_config, object_config, role, layer_height, first_layer)?
                .with_flow_ratio(self.config.bridge_flow())
        }
    }

    /// `PrintRegion::collect_object_printing_extruders(print_config, region_config, has_brim, object_extruders)`
    /// (the static overload).
    ///
    /// Collects 0-based extruder indices. These checks mirror the logic the GUI
    /// uses to enable / disable the extruder selection fields.
    pub fn collect_object_printing_extruders_static(
        print_config: &PrintConfig,
        region_config: &PrintRegionConfig,
        has_brim: bool,
        object_extruders: &mut Vec<u32>,
    ) {
        let num_extruders = print_config.filament_diameter().len() as i32;
        let mut emplace_extruder = |extruder_id: i32| {
            let i = extruder_id.max(1) - 1;
            object_extruders.push(if i >= num_extruders { 0 } else { i as u32 });
        };
        if region_config.wall_loops() > 0 || has_brim {
            emplace_extruder(region_config.wall_filament());
        }
        if region_config.sparse_infill_density() > 0.0 {
            emplace_extruder(region_config.sparse_infill_filament());
        }
        if region_config.top_shell_layers() > 0 || region_config.bottom_shell_layers() > 0 {
            emplace_extruder(region_config.solid_infill_filament());
        }
    }

    /// `PrintRegion::collect_object_printing_extruders(const Print&, object_extruders)`.
    pub fn collect_object_printing_extruders(
        &self,
        print_config: &PrintConfig,
        has_brim: bool,
        object_extruders: &mut Vec<u32>,
    ) {
        // A `PrintRegion` used by some `PrintObject` must have all its extruders
        // set to an existing printer extruder; if not, `Print::apply()` is broken.
        debug_assert!(self.config.wall_filament() <= print_config.filament_diameter().len() as i32);
        debug_assert!(self.config.sparse_infill_filament() <= print_config.filament_diameter().len() as i32);
        debug_assert!(self.config.solid_infill_filament() <= print_config.filament_diameter().len() as i32);
        Self::collect_object_printing_extruders_static(
            print_config,
            &self.config,
            has_brim,
            object_extruders,
        );
    }
}

/// `print_config.nozzle_diameter.get_at(i)` (Config.hpp:610-614): an index past
/// the end reads `values.front()`, so an underflowed `extruder - 1`
/// (`size_t(-1)` for extruder 0, "don't care") reads the first nozzle.
/// Upstream asserts the vector is non-empty; an empty one reads 0 here.
pub fn nozzle_diameter_at(print_config: &PrintConfig, idx: usize) -> f64 {
    let v = print_config.nozzle_diameter();
    if idx < v.len() {
        v[idx]
    } else {
        v.first().copied().unwrap_or(0.0)
    }
}

/// `inline bool operator==(const PrintRegion &lhs, const PrintRegion &rhs)`.
impl PartialEq for PrintRegion {
    fn eq(&self, other: &Self) -> bool {
        self.config_hash == other.config_hash && self.config == other.config
    }
}

impl Eq for PrintRegion {}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::ConfigOption;

    #[test]
    fn default_region_has_unset_ids() {
        let r = PrintRegion::default();
        assert_eq!(r.print_region_id(), -1);
        assert_eq!(r.print_object_region_id(), -1);
    }

    #[test]
    fn config_hash_tracks_the_config() {
        let mut a = PrintRegion::default();
        let b = PrintRegion::default();
        assert_eq!(a.config_hash(), b.config_hash());
        assert_eq!(a, b);

        let mut cfg = a.config().clone();
        cfg.set_option("wall_loops", ConfigOption::Int(7));
        a.set_config(cfg);
        assert_ne!(a.config_hash(), b.config_hash());
        assert_ne!(a, b);
    }

    #[test]
    fn extruder_maps_roles_to_filaments() {
        let mut cfg = PrintRegionConfig::defaults();
        cfg.set_option("wall_filament", ConfigOption::Int(2));
        cfg.set_option("sparse_infill_filament", ConfigOption::Int(3));
        cfg.set_option("solid_infill_filament", ConfigOption::Int(4));
        let r = PrintRegion::new(cfg);
        assert_eq!(r.extruder(FlowRole::Perimeter), Some(2));
        assert_eq!(r.extruder(FlowRole::ExternalPerimeter), Some(2));
        assert_eq!(r.extruder(FlowRole::Infill), Some(3));
        assert_eq!(r.extruder(FlowRole::SolidInfill), Some(4));
        assert_eq!(r.extruder(FlowRole::TopSolidInfill), Some(4));
        // Upstream throws for anything else.
        assert_eq!(r.extruder(FlowRole::SupportMaterial), None);
    }

    #[test]
    fn flow_uses_the_role_specific_line_width() {
        let print_config = PrintConfig::defaults();
        let object_config = PrintObjectConfig::defaults();
        let region = PrintRegion::default();
        let f = region
            .flow(&print_config, &object_config, FlowRole::Perimeter, 0.2, false)
            .expect("flow");
        assert!(f.width() > 0.0);
        assert!((f.height() - 0.2).abs() < 1e-6);
    }

    /// `ConfigOptionVector::get_at` (Config.hpp:613) returns `values.front()` for
    /// an index past the end, including the `size_t(-1)` that `extruder - 1`
    /// underflows to for extruder 0. Two different nozzles, so reading the last
    /// element (what this port used to do) is distinguishable.
    #[test]
    fn nozzle_diameter_at_falls_back_to_the_first_nozzle() {
        use crate::config::ConfigOption;
        let mut print_config = PrintConfig::defaults();
        assert!(print_config.set_option("nozzle_diameter", ConfigOption::floats(vec![0.4, 0.6])));
        assert_eq!(nozzle_diameter_at(&print_config, 0), 0.4);
        assert_eq!(nozzle_diameter_at(&print_config, 1), 0.6);
        assert_eq!(nozzle_diameter_at(&print_config, 2), 0.4);
        assert_eq!(nozzle_diameter_at(&print_config, usize::MAX), 0.4);
    }

    #[test]
    fn bridging_flow_thick_uses_the_bridge_diameter() {
        let print_config = PrintConfig::defaults();
        let object_config = PrintObjectConfig::defaults();
        let region = PrintRegion::default();
        let thick = region
            .bridging_flow(
                &print_config,
                &object_config,
                FlowRole::Perimeter,
                0.2,
                false,
                true,
            )
            .expect("bridging flow");
        // A thick bridge is a round extrusion: width == height.
        assert!((thick.width() - thick.height()).abs() < 1e-6);
    }

    #[test]
    fn nozzle_dmr_avg_averages_the_three_filaments() {
        let print_config = PrintConfig::defaults();
        let region = PrintRegion::default();
        let avg = region.nozzle_dmr_avg(&print_config);
        assert!(avg > 0.0);
        // All three default to filament 1, so the average is that diameter.
        assert!((avg - nozzle_diameter_at(&print_config, 0)).abs() < 1e-9);
    }
}
