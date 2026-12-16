//! Port of libslic3r/PrintConfig.{hpp,cpp} (OrcaSlicer v2.3.2): the print
//! configuration enums, the `PrintConfigDef` option table every profile file is
//! read against, the legacy key/value migrations, the static configuration
//! classes and `DynamicPrintConfig`.
//!
//! Layout
//!
//! * [`enums`] - the `s_keys_map_*` enums and their string maps.
//! * [`defs`] - `PrintConfigDef::init_common_params()` / `init_fff_params()`.
//! * [`legacy`] - `PrintConfigDef::handle_legacy{,_composite}()`.
//! * [`statics`] - `StaticPrintConfig` and its six FFF subclasses, plus the
//!   free `validate(FullPrintConfig)` function.
//! * [`dynamic`] - `ConfigBase` / `DynamicConfig` / `DynamicPrintConfig` and the
//!   JSON profile loader.
//!
//! Not ported: `init_sla_params()` and the SLA static classes (SLA is out of
//! scope, AGENTS.md rule 5), and the CLI-only definition classes
//! `CLIActionsConfigDef`, `CLITransformConfigDef`, `CLIMiscConfigDef`,
//! `PrintStatisticsConfigDef` and the other placeholder-parser help tables
//! (they only describe command-line switches and GUI placeholders).

pub mod defs;
pub mod dynamic;
pub mod enums;
pub mod legacy;
pub mod preset_options;
pub mod statics;

#[cfg(test)]
mod tests;

use std::sync::OnceLock;

use crate::config::{ConfigDef, ConfigOptionDef, PrinterTechnology};

pub use dynamic::{ConfigBase, DynamicConfig, DynamicPrintConfig};
pub use enums::*;
pub use legacy::{handle_legacy, handle_legacy_composite};
pub use statics::{
    validate, FullPrintConfig, GCodeConfig, MachineEnvelopeConfig, PrintConfig, PrintObjectConfig,
    PrintRegionConfig, StaticConfigClass, StaticPrintConfig,
};

/// `PrintConfigDef`: every configuration option of the slicer, with its type and
/// default value. Does not store actual values.
#[derive(Debug, Clone)]
pub struct PrintConfigDef {
    def: ConfigDef,
    extruder_option_keys: Vec<String>,
    extruder_retract_keys: Vec<String>,
    filament_option_keys: Vec<String>,
    filament_retract_keys: Vec<String>,
}

impl Default for PrintConfigDef {
    fn default() -> Self {
        Self::new()
    }
}

impl PrintConfigDef {
    /// `PrintConfigDef::PrintConfigDef()`.
    pub fn new() -> Self {
        let mut def = ConfigDef::new();
        defs::init_common_params(&mut def);
        assign_printer_technology_to_unknown(&mut def, PrinterTechnology::Any);
        defs::init_fff_params(&mut def);
        let mut out = Self {
            def,
            extruder_option_keys: Vec::new(),
            extruder_retract_keys: Vec::new(),
            filament_option_keys: Vec::new(),
            filament_retract_keys: Vec::new(),
        };
        out.init_extruder_option_keys();
        assign_printer_technology_to_unknown(&mut out.def, PrinterTechnology::Fff);
        // `init_sla_params()` is not ported; the `assign_printer_technology_to_unknown(ptSLA)`
        // that follows it upstream therefore has nothing left to assign.
        //
        // Upstream never calls `init_filament_option_keys()` from this constructor
        // (it is dead code there, so `filament_option_keys()` returns an empty list
        // and `DynamicPrintConfig::set_num_filaments()` is a no-op). The quirk is
        // reproduced: call [`PrintConfigDef::init_filament_option_keys`] explicitly
        // if you want the lists populated.
        out
    }

    /// `ConfigDef` view: option definitions by key.
    pub fn config_def(&self) -> &ConfigDef {
        &self.def
    }

    pub fn has(&self, opt_key: &str) -> bool {
        self.def.has(opt_key)
    }

    pub fn get(&self, opt_key: &str) -> Option<&ConfigOptionDef> {
        self.def.get(opt_key)
    }

    pub fn keys(&self) -> Vec<String> {
        self.def.keys()
    }

    pub fn len(&self) -> usize {
        self.def.len()
    }

    pub fn is_empty(&self) -> bool {
        self.def.is_empty()
    }

    /// Array options growing with the number of extruders.
    pub fn extruder_option_keys(&self) -> &[String] {
        &self.extruder_option_keys
    }

    /// Options defining the extruder retract properties. Sorted lexicographically.
    pub fn extruder_retract_keys(&self) -> &[String] {
        &self.extruder_retract_keys
    }

    /// BBS: array options growing with the number of filaments.
    pub fn filament_option_keys(&self) -> &[String] {
        &self.filament_option_keys
    }

    pub fn filament_retract_keys(&self) -> &[String] {
        &self.filament_retract_keys
    }

    /// `PrintConfigDef::init_extruder_option_keys()`.
    fn init_extruder_option_keys(&mut self) {
        // ConfigOptionFloats, ConfigOptionPercents, ConfigOptionBools, ConfigOptionStrings
        self.extruder_option_keys = strings(&[
            "extruder_type",
            "nozzle_diameter",
            "default_nozzle_volume_type",
            "min_layer_height",
            "max_layer_height",
            "extruder_offset",
            "retraction_length",
            "z_hop",
            "z_hop_types",
            "travel_slope",
            "retract_lift_above",
            "retract_lift_below",
            "retract_lift_enforce",
            "retraction_speed",
            "deretraction_speed",
            "retract_before_wipe",
            "retract_restart_extra",
            "retraction_minimum_travel",
            "wipe",
            "wipe_distance",
            "retract_when_changing_layer",
            "retract_length_toolchange",
            "retract_restart_extra_toolchange",
            "extruder_colour",
            "default_filament_profile",
            "retraction_distances_when_cut",
            "long_retractions_when_cut",
        ]);
        self.extruder_retract_keys = strings(&[
            "deretraction_speed",
            "long_retractions_when_cut",
            "retract_before_wipe",
            "retract_lift_above",
            "retract_lift_below",
            "retract_lift_enforce",
            "retract_restart_extra",
            "retract_when_changing_layer",
            "retraction_distances_when_cut",
            "retraction_length",
            "retraction_minimum_travel",
            "retraction_speed",
            "travel_slope",
            "wipe",
            "wipe_distance",
            "z_hop",
            "z_hop_types",
        ]);
        debug_assert!(self.extruder_retract_keys.windows(2).all(|w| w[0] <= w[1]));
    }

    /// `PrintConfigDef::init_filament_option_keys()`. Dead code upstream - the
    /// constructor never calls it - so it is exposed here instead of being run.
    pub fn init_filament_option_keys(&mut self) {
        self.filament_option_keys = strings(&[
            "filament_diameter",
            "min_layer_height",
            "max_layer_height",
            "volumetric_speed_coefficients",
            "retraction_length",
            "z_hop",
            "z_hop_types",
            "retract_lift_above",
            "retract_lift_below",
            "retract_lift_enforce",
            "retraction_speed",
            "deretraction_speed",
            "retract_before_wipe",
            "retract_restart_extra",
            "retraction_minimum_travel",
            "wipe",
            "wipe_distance",
            "retract_when_changing_layer",
            "retract_length_toolchange",
            "retract_restart_extra_toolchange",
            "filament_colour",
            "default_filament_profile",
            "retraction_distances_when_cut",
            "long_retractions_when_cut",
        ]);
        self.filament_retract_keys = strings(&[
            "deretraction_speed",
            "long_retractions_when_cut",
            "retract_before_wipe",
            "retract_lift_above",
            "retract_lift_below",
            "retract_lift_enforce",
            "retract_restart_extra",
            "retract_when_changing_layer",
            "retraction_distances_when_cut",
            "retraction_length",
            "retraction_minimum_travel",
            "retraction_speed",
            "wipe",
            "wipe_distance",
            "z_hop",
            "z_hop_types",
        ]);
        debug_assert!(self.filament_retract_keys.windows(2).all(|w| w[0] <= w[1]));
    }
}

fn strings(v: &[&str]) -> Vec<String> {
    v.iter().map(|s| s.to_string()).collect()
}

/// `assign_printer_technology_to_unknown()`.
fn assign_printer_technology_to_unknown(def: &mut ConfigDef, printer_technology: PrinterTechnology) {
    for kvp in def.options.values_mut() {
        if kvp.printer_technology == PrinterTechnology::Unknown {
            kvp.printer_technology = printer_technology;
        }
    }
}

/// `const PrintConfigDef print_config_def;` - the one and only global definition
/// of the slicer configuration options.
pub fn print_config_def() -> &'static PrintConfigDef {
    static DEF: OnceLock<PrintConfigDef> = OnceLock::new();
    DEF.get_or_init(PrintConfigDef::new)
}

/// `min_object_distance()`: minimum object distance for arrangement.
pub fn min_object_distance(cfg: &dyn ConfigBase) -> f64 {
    let printer_technology = match cfg.option("printer_technology") {
        Some(opt) => match opt.get_int() {
            Ok(0) => PrinterTechnology::Fff,
            Ok(1) => PrinterTechnology::Sla,
            _ => PrinterTechnology::Unknown,
        },
        None => PrinterTechnology::Unknown,
    };
    if printer_technology == PrinterTechnology::Sla {
        return 6.;
    }
    // BBS: duplicate_distance seems to be useless
    const DUPLICATE_DISTANCE: f64 = 6.;
    let ecr_opt = cfg
        .option("extruder_clearance_radius")
        .and_then(|o| o.get_float().ok());
    let co_opt = cfg.option("print_sequence").and_then(|o| o.get_int().ok());
    match (ecr_opt, co_opt) {
        (Some(ecr), Some(seq)) if seq == PrintSequence::ByObject as i32 && ecr > DUPLICATE_DISTANCE => ecr,
        (Some(_), Some(_)) => DUPLICATE_DISTANCE,
        _ => 0.,
    }
}
