//! Port of the `ConfigBase` / `DynamicConfig` layer of libslic3r/Config.{hpp,cpp}
//! and of `DynamicPrintConfig` from libslic3r/PrintConfig.{hpp,cpp}
//! (OrcaSlicer v2.3.2), together with the BBL/Orca JSON profile loader.
//!
//! `crate::config` owns the option *values* and their grammars; this module owns
//! the *stores* built on top of them: the key-to-option map, `set_deserialize`
//! with its forward-compatibility substitutions, `apply` / `diff` / `equals`, the
//! `get_abs_value` ratio chain and the profile loader.

use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

use crate::config::{
    ConfigDef, ConfigError, ConfigOption, ConfigOptionType, ConfigResult, ConfigSubstitution,
    ConfigSubstitutionContext, DeserializationResult, DeserializationSubstitution,
    ForwardCompatibilitySubstitutionRule,
};

use super::enums::SupportMaterialStyle;
use super::{legacy, print_config_def};

// ---------------------------------------------------------------------------
// ConfigBase
// ---------------------------------------------------------------------------

/// `Slic3r::ConfigBase`. Object safe: `option<T>()` templates of the C++ side are
/// replaced by the typed getters of [`ConfigOption`].
pub trait ConfigBase {
    /// `ConfigBase::def()`.
    fn def(&self) -> Option<&'static ConfigDef>;
    /// `ConfigBase::keys()`.
    fn keys(&self) -> Vec<String>;
    /// `ConfigBase::optptr()` (const).
    fn option(&self, opt_key: &str) -> Option<&ConfigOption>;
    /// `ConfigBase::optptr(opt_key, create)`.
    fn option_mut(&mut self, opt_key: &str, create: bool) -> Option<&mut ConfigOption>;
    /// `StaticPrintConfig::handle_legacy()` - the hook `set_deserialize` runs
    /// before looking a key up. The default is `ConfigBase`'s no-op.
    fn handle_legacy(&self, _opt_key: &mut String, _value: &mut String) {}
    /// `ConfigBase::handle_legacy_composite()`.
    fn handle_legacy_composite(&mut self) {}

    fn has(&self, opt_key: &str) -> bool {
        self.option(opt_key).is_some()
    }

    /// `ConfigBase::opt_serialize()`.
    fn opt_serialize(&self, opt_key: &str) -> ConfigResult<String> {
        match self.option(opt_key) {
            Some(opt) => opt.serialize(),
            None => Err(ConfigError::UnknownOption(opt_key.to_string())),
        }
    }

    /// `ConfigBase::get_abs_value(opt_key)`: resolve a possibly relative value
    /// through the `ratio_over` chain of the option definition.
    fn get_abs_value(&self, opt_key: &str) -> ConfigResult<f64> {
        let raw_opt = self.option(opt_key).ok_or_else(|| {
            ConfigError::configuration(format!(
                "You can't define an option that need {opt_key} without defining it!"
            ))
        })?;
        match raw_opt {
            ConfigOption::Float(v) => return Ok(*v),
            ConfigOption::Int(v) => return Ok(f64::from(*v)),
            ConfigOption::Bool(v) => return Ok(if *v { 1. } else { 0. }),
            _ => {}
        }
        let percent_value = match raw_opt {
            ConfigOption::FloatOrPercent(v) => {
                // Orca: an unset `*_line_width` falls back to the global `line_width`.
                if v.value == 0. && opt_key.ends_with("_line_width") {
                    return self.get_abs_value("line_width");
                }
                if !v.percent {
                    return Ok(v.value);
                }
                v.value
            }
            ConfigOption::Percent(v) => *v,
            _ => {
                return Err(ConfigError::configuration(
                    "ConfigBase::get_abs_value(): Not a valid option type for get_abs_value()",
                ))
            }
        };
        let def = self
            .def()
            .ok_or_else(|| ConfigError::NoDefinition(opt_key.to_string()))?;
        let opt_def = def
            .get(opt_key)
            .ok_or_else(|| ConfigError::NoDefinition(opt_key.to_string()))?;
        if opt_def.ratio_over.is_empty() {
            // `cast_opt->get_abs_value(1)`.
            return Ok(percent_value / 100.);
        }
        let over = self.get_abs_value(opt_def.ratio_over)?;
        Ok(percent_value * over / 100.)
    }

    /// `ConfigBase::get_abs_value(opt_key, ratio_over)`.
    fn get_abs_value_over(&self, opt_key: &str, ratio_over: f64) -> ConfigResult<f64> {
        match self.option(opt_key) {
            Some(ConfigOption::FloatOrPercent(v)) => Ok(v.get_abs_value(ratio_over)),
            _ => Err(ConfigError::configuration(
                "ConfigBase::get_abs_value(): opt_key is not of coFloatOrPercent",
            )),
        }
    }

    /// `ConfigBase::set_deserialize_raw()`.
    fn set_deserialize_raw(
        &mut self,
        opt_key_src: &str,
        value: &str,
        substitutions: &mut ConfigSubstitutionContext,
        append: bool,
    ) -> ConfigResult<bool> {
        let def = self
            .def()
            .ok_or_else(|| ConfigError::NoDefinition(opt_key_src.to_string()))?;
        let (opt_key, optdef) = match def.resolve(opt_key_src) {
            Some((k, d)) => (k.to_string(), d.clone()),
            None => return Err(ConfigError::UnknownOption(opt_key_src.to_string())),
        };

        if !optdef.shortcut.is_empty() {
            // Aliasing, for example "solid_layers" to "top_shell_layers" and
            // "bottom_shell_layers".
            for shortcut in &optdef.shortcut {
                if !self.set_deserialize_raw(shortcut, value, substitutions, append)? {
                    return Ok(false);
                }
            }
            return Ok(true);
        }

        let rule = substitutions.rule;
        let opt = self
            .option_mut(&opt_key, true)
            .ok_or_else(|| ConfigError::UnknownOption(opt_key.clone()))?;
        let mut success;
        let mut substituted = false;
        if optdef.ty == ConfigOptionType::Bools && rule != ForwardCompatibilitySubstitutionRule::Disable {
            // FIXME (upstream): special handling of vectors of bools.
            let mut default_value = DeserializationSubstitution::DefaultsToFalse;
            if let Some(ConfigOption::Bools { values, .. }) = &optdef.default_value {
                // A "per extruder" default holds exactly one value.
                if values.len() == 1 && values[0] == 1 {
                    default_value = DeserializationSubstitution::DefaultsToTrue;
                }
            }
            let result = opt.deserialize_bools_with_substitutions(value, append, default_value)?;
            success = result != DeserializationResult::Failed;
            substituted = result == DeserializationResult::Substituted;
        } else {
            success = opt.deserialize(value, append)?;
            if !success
                && rule != ForwardCompatibilitySubstitutionRule::Disable
                // Only allow substituting an enum value by another enum value, or a
                // boolean by an enum value: enum values may be added in the future
                // and booleans may be converted to enums.
                && matches!(
                    optdef.ty,
                    ConfigOptionType::Enum | ConfigOptionType::Enums | ConfigOptionType::Bool
                )
            {
                if optdef.ty == ConfigOptionType::Bool {
                    *opt = ConfigOption::Bool(crate::config::enum_looks_like_true_value(value));
                } else if let Some(dv) = &optdef.default_value {
                    opt.set(dv)?;
                }
                success = true;
                substituted = true;
            }
        }

        if substituted
            && matches!(
                rule,
                ForwardCompatibilitySubstitutionRule::Enable
                    | ForwardCompatibilitySubstitutionRule::EnableSystemSilent
            )
        {
            let new_value = opt.clone();
            substitutions.substitutions.push(ConfigSubstitution {
                opt_key: opt_key.clone(),
                old_value: value.to_string(),
                new_value,
            });
        }
        Ok(success)
    }

    /// `ConfigBase::set_deserialize_nothrow()`: runs `handle_legacy` first and
    /// silently drops keys it clears.
    fn set_deserialize_nothrow(
        &mut self,
        opt_key_src: &str,
        value_src: &str,
        substitutions: &mut ConfigSubstitutionContext,
        append: bool,
    ) -> bool {
        let mut opt_key = opt_key_src.to_string();
        let mut value = value_src.to_string();
        // Both opt_key and value may be modified by handle_legacy().
        self.handle_legacy(&mut opt_key, &mut value);
        if opt_key.is_empty() {
            // Ignore the option.
            return true;
        }
        self.set_deserialize_raw(&opt_key, &value, substitutions, append)
            .unwrap_or(false)
    }

    /// `ConfigBase::set_deserialize()`.
    fn set_deserialize(
        &mut self,
        opt_key: &str,
        value: &str,
        substitutions: &mut ConfigSubstitutionContext,
    ) -> ConfigResult<()> {
        if !self.set_deserialize_nothrow(opt_key, value, substitutions, false) {
            return Err(ConfigError::BadOptionValue(format!(
                "Invalid value provided for parameter {opt_key}: {value}"
            )));
        }
        Ok(())
    }

    /// `ConfigBase::apply_only()`.
    fn apply_only(
        &mut self,
        other: &dyn ConfigBase,
        keys: &[String],
        ignore_nonexistent: bool,
    ) -> ConfigResult<()> {
        for opt_key in keys {
            // `ConfigOption *my_opt = this->option(opt_key, true);`
            // (Config.cpp:468). **The key is created from this config's own
            // definition first, and only then looked for in `other`.** The
            // order is load-bearing: when `other` does not have the key, the
            // key still ends up present, holding `PrintConfigDef`'s default.
            // Upstream's own comment on that case is "The key was not found in
            // the source config, therefore it will not be initialized!" --
            // meaning not *re*-initialized, not absent.
            //
            // This port had the two steps the other way round and skipped the
            // key entirely when `other` lacked it, which is why
            // `full_print_config()` could not carry a key that `PrintConfigDef`
            // defines and `FullPrintConfig` does not declare (`printer_agent`,
            // `host_type`, `thumbnails_format`, ...). That cost twelve rows in
            // `tools/footer_parity.py`. See `print_config::preset_options`.
            //
            // Not ported: the `key#index` branch (Config.cpp:472-487), which
            // assigns one element of a vector option from a key like
            // `wipe_tower_x#2`. No profile or project this port reads uses that
            // spelling, and `print_config_def` has no `#` keys to create.
            if self.option_mut(opt_key, true).is_none() {
                if !ignore_nonexistent {
                    return Err(ConfigError::UnknownOption(opt_key.clone()));
                }
                continue;
            }
            let Some(other_opt) = other.option(opt_key).cloned() else {
                continue;
            };
            if let Some(my_opt) = self.option_mut(opt_key, true) {
                my_opt.set(&other_opt)?;
            }
        }
        Ok(())
    }

    /// `ConfigBase::apply()`.
    fn apply(&mut self, other: &dyn ConfigBase, ignore_nonexistent: bool) -> ConfigResult<()> {
        self.apply_only(other, &other.keys(), ignore_nonexistent)
    }

    /// `ConfigBase::equals()`.
    fn equals(&self, other: &dyn ConfigBase, skipped_keys: Option<&BTreeSet<String>>) -> bool {
        self.diff(other)
            .iter()
            .all(|k| skipped_keys.is_some_and(|s| s.contains(k)))
    }

    /// `ConfigBase::diff()`: keys that are in both configs and differ.
    fn diff(&self, other: &dyn ConfigBase) -> Vec<String> {
        let mut out = Vec::new();
        for opt_key in self.keys() {
            if let (Some(this_opt), Some(other_opt)) = (self.option(&opt_key), other.option(&opt_key)) {
                if this_opt.ty() == other_opt.ty() && !(this_opt == other_opt) {
                    out.push(opt_key);
                }
            }
        }
        out
    }

    /// `ConfigBase::equal()`: keys that are in both configs and are equal.
    fn equal(&self, other: &dyn ConfigBase) -> Vec<String> {
        let mut out = Vec::new();
        for opt_key in self.keys() {
            if let (Some(this_opt), Some(other_opt)) = (self.option(&opt_key), other.option(&opt_key)) {
                if this_opt.ty() == other_opt.ty() && (this_opt == other_opt) {
                    out.push(opt_key);
                }
            }
        }
        out
    }

    /// `ConfigBase::null_nullables()`.
    fn null_nullables(&mut self) {
        for opt_key in self.keys() {
            if let Some(opt) = self.option_mut(&opt_key, false) {
                if opt.nullable() {
                    let n = opt.size();
                    for i in 0..n {
                        opt.set_at_to_nil(i);
                    }
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// DynamicConfig
// ---------------------------------------------------------------------------

/// `Slic3r::DynamicConfig`: a key -> option map with an optional definition.
#[derive(Debug, Clone, Default)]
pub struct DynamicConfig {
    pub options: BTreeMap<String, ConfigOption>,
    def: Option<&'static ConfigDef>,
}

impl DynamicConfig {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn with_def(def: &'static ConfigDef) -> Self {
        Self {
            options: BTreeMap::new(),
            def: Some(def),
        }
    }

    /// `DynamicConfig::erase()`.
    pub fn erase(&mut self, opt_key: &str) -> bool {
        self.options.remove(opt_key).is_some()
    }

    /// `DynamicConfig::clear()`.
    pub fn clear(&mut self) {
        self.options.clear();
    }

    /// `DynamicConfig::set_key_value()`.
    pub fn set_key_value(&mut self, opt_key: &str, opt: ConfigOption) {
        self.options.insert(opt_key.to_string(), opt);
    }

    pub fn is_empty(&self) -> bool {
        self.options.is_empty()
    }
}

impl ConfigBase for DynamicConfig {
    fn def(&self) -> Option<&'static ConfigDef> {
        self.def
    }
    fn keys(&self) -> Vec<String> {
        self.options.keys().cloned().collect()
    }
    fn option(&self, opt_key: &str) -> Option<&ConfigOption> {
        self.options.get(opt_key)
    }
    fn option_mut(&mut self, opt_key: &str, create: bool) -> Option<&mut ConfigOption> {
        if !self.options.contains_key(opt_key) {
            if !create {
                return None;
            }
            let def = self.def?;
            let optdef = def.get(opt_key)?;
            let opt = optdef.create_default_option().ok()?;
            self.options.insert(opt_key.to_string(), opt);
        }
        self.options.get_mut(opt_key)
    }
}

// ---------------------------------------------------------------------------
// DynamicPrintConfig
// ---------------------------------------------------------------------------

/// `Slic3r::DynamicPrintConfig`: a `DynamicConfig` bound to `print_config_def`.
#[derive(Debug, Clone, Default)]
pub struct DynamicPrintConfig {
    inner: DynamicConfig,
}

impl std::ops::Deref for DynamicPrintConfig {
    type Target = DynamicConfig;
    fn deref(&self) -> &DynamicConfig {
        &self.inner
    }
}

impl std::ops::DerefMut for DynamicPrintConfig {
    fn deref_mut(&mut self) -> &mut DynamicConfig {
        &mut self.inner
    }
}

impl ConfigBase for DynamicPrintConfig {
    fn def(&self) -> Option<&'static ConfigDef> {
        Some(print_config_def().config_def())
    }
    fn keys(&self) -> Vec<String> {
        self.inner.keys()
    }
    fn option(&self, opt_key: &str) -> Option<&ConfigOption> {
        self.inner.option(opt_key)
    }
    fn option_mut(&mut self, opt_key: &str, create: bool) -> Option<&mut ConfigOption> {
        if !self.inner.options.contains_key(opt_key) {
            if !create {
                return None;
            }
            let optdef = print_config_def().get(opt_key)?;
            let opt = optdef.create_default_option().ok()?;
            self.inner.options.insert(opt_key.to_string(), opt);
        }
        self.inner.options.get_mut(opt_key)
    }
    fn handle_legacy(&self, opt_key: &mut String, value: &mut String) {
        legacy::handle_legacy(opt_key, value);
    }
    fn handle_legacy_composite(&mut self) {
        legacy::handle_legacy_composite(self);
    }
}

impl DynamicPrintConfig {
    pub fn new() -> Self {
        Self::default()
    }

    /// `DynamicPrintConfig::full_print_config()`.
    pub fn full_print_config() -> Self {
        let mut out = Self::new();
        let defaults = super::statics::FullPrintConfig::defaults();
        out.apply(&defaults, true).expect("full print config defaults");
        out
    }

    /// The key set of `PresetBundle::full_fff_config()`
    /// (PresetBundle.cpp:3039-3046), which is what upstream's G-code footer is
    /// written from.
    ///
    /// [`Self::full_print_config`] is only the first of its five `apply` calls.
    /// The other four apply the print, filament and printer presets and the
    /// project config, and each of those is itself
    /// `apply_only(FullPrintConfig::defaults(), <its option list>)`
    /// (Preset.cpp:1198-1205, PresetBundle.cpp:307) -- which, because
    /// `apply_only` creates each listed key from `PrintConfigDef` before
    /// looking for it in the source, leaves every key of every list present at
    /// its definition default.
    ///
    /// So this is `FullPrintConfig::defaults()` plus the four option lists at
    /// their defaults. It is deliberately *not* `full_print_config()` itself:
    /// that function is faithful to `DynamicPrintConfig::full_print_config()`,
    /// which really is `FullPrintConfig::defaults()` alone, and the extra keys
    /// come from the preset layer this port does not otherwise have.
    ///
    /// Nothing here reads a preset *file*: the values are all defaults, and the
    /// pipeline then applies the JSON profiles over them exactly as before.
    pub fn full_fff_config() -> Self {
        use super::preset_options as po;
        let mut out = Self::full_print_config();
        let defaults = super::statics::FullPrintConfig::defaults();
        // `ignore_nonexistent = true`: upstream's call sites pass it, and a name
        // no longer in `print_config_def` has to be skipped rather than panic.
        // `preset_options`' own test asserts there are none.
        fn seed(out: &mut DynamicPrintConfig, defaults: &super::statics::FullPrintConfig, keys: Vec<String>) {
            out.apply_only(defaults, &keys, true)
                .expect("ignore_nonexistent cannot fail");
        }
        let strs = |l: &[&str]| -> Vec<String> { l.iter().map(|s| s.to_string()).collect() };
        seed(&mut out, &defaults, strs(po::PRESET_PRINT_OPTIONS));
        seed(&mut out, &defaults, strs(po::PRESET_FILAMENT_OPTIONS));
        // "Set all the nullable values to nils." (PresetBundle.cpp:262-272.)
        //
        // Without this the sixteen `filament_*` extruder overrides arrive
        // **non-nil**: `init_fff_params`' trailing loop gives each one the
        // *extruder* option's values as its definition default
        // (PrintConfig.cpp:6770-6775), not a nil, so creating the key from the
        // def leaves `filament_retract_lift_above = 18` rather than `nil`. The
        // constructor of `PresetBundle` walks the default filament preset
        // immediately after building it and deserialises every nullable key in
        // `filament_extruder_override_keys` to `"nil"`.
        //
        // This is what keeps all sixteen out of the G-code footer, since
        // `append_full_config` skips an option that `is_nil()`. Porting the
        // option lists without it put five of them in ours and not the
        // oracle's -- the five whose definition default is non-nil and which
        // the fixture filament profiles do not mention.
        for opt_key in super::defs::FILAMENT_EXTRUDER_OVERRIDE_KEYS {
            let is_nullable = out.option(opt_key).is_some_and(|o| o.nullable());
            if !is_nullable {
                continue;
            }
            if let Some(opt) = out.option_mut(opt_key, false) {
                opt.deserialize("nil", false)
                    .expect("nil is a valid nullable value");
            }
        }
        seed(&mut out, &defaults, po::preset_printer_options());
        seed(&mut out, &defaults, strs(po::PROJECT_OPTIONS));
        out
    }

    /// `DynamicPrintConfig::new_from_defaults_keys()`.
    pub fn new_from_defaults_keys(keys: &[String]) -> Self {
        let mut out = Self::new();
        let defaults = super::statics::FullPrintConfig::defaults();
        out.apply_only(&defaults, keys, true)
            .expect("defaults for the requested keys");
        out
    }

    /// `DynamicPrintConfig::normalize_fdm(used_filaments)`.
    pub fn normalize_fdm(&mut self, used_filaments: i32) {
        self.normalize_fdm_1();
        self.normalize_fdm_prime_tower(used_filaments);
    }

    /// `DynamicPrintConfig::normalize_fdm_1()` - the first half of `normalize_fdm`.
    pub fn normalize_fdm_1(&mut self) {
        if self.has("extruder") {
            let extruder = self
                .option("extruder")
                .and_then(|o| o.get_int().ok())
                .unwrap_or(0);
            self.inner.erase("extruder");
            if extruder != 0 {
                if !self.has("sparse_infill_filament") {
                    if let Some(o) = self.option_mut("sparse_infill_filament", true) {
                        *o = ConfigOption::Int(extruder);
                    }
                }
                if !self.has("wall_filament") {
                    if let Some(o) = self.option_mut("wall_filament", true) {
                        *o = ConfigOption::Int(extruder);
                    }
                }
                // Upstream deliberately does not propagate the current extruder to
                // the support filaments.
            }
        }

        if !self.has("solid_infill_filament") && self.has("sparse_infill_filament") {
            let v = self
                .option("sparse_infill_filament")
                .and_then(|o| o.get_int().ok())
                .unwrap_or(0);
            if let Some(o) = self.option_mut("solid_infill_filament", true) {
                *o = ConfigOption::Int(v);
            }
        }

        let spiral_mode = self
            .option("spiral_mode")
            .and_then(|o| o.get_bool().ok())
            .unwrap_or(false);
        if self.has("spiral_mode") && spiral_mode {
            // This should actually be done only on the spiral layers instead of all.
            if let Some(ConfigOption::Bools { values, .. }) =
                self.option_mut("retract_when_changing_layer", true)
            {
                values.iter_mut().for_each(|v| *v = 0);
            }
            // Disable retract on layer change also for filament overrides.
            if let Some(ConfigOption::Bools { values, .. }) =
                self.option_mut("filament_retract_when_changing_layer", true)
            {
                values.iter_mut().for_each(|v| *v = 0);
            }
            if let Some(o) = self.option_mut("wall_loops", true) {
                *o = ConfigOption::Int(1);
            }
            if let Some(o) = self.option_mut("alternate_extra_wall", true) {
                *o = ConfigOption::Bool(false);
            }
            if let Some(o) = self.option_mut("top_shell_layers", true) {
                *o = ConfigOption::Int(0);
            }
            if let Some(o) = self.option_mut("sparse_infill_density", true) {
                *o = ConfigOption::Percent(0.);
            }
        }

        if let Some(ConfigOption::Float(v)) = self.option_mut("resolution", false) {
            // Resolution will be above 1um.
            *v = v.max(0.001);
        }
    }

    /// The prime-tower half of `normalize_fdm()`.
    fn normalize_fdm_prime_tower(&mut self, used_filaments: i32) {
        if used_filaments <= 0 || !self.has("enable_prime_tower") {
            return;
        }
        let is_smooth_timelapse = self
            .option("timelapse_type")
            .and_then(|o| o.get_int().ok())
            .is_some_and(|v| v == super::enums::TimelapseType::Smooth as i32);
        let by_object = self
            .option("print_sequence")
            .and_then(|o| o.get_int().ok())
            .is_some_and(|v| v == super::enums::PrintSequence::ByObject as i32);
        if !is_smooth_timelapse && (used_filaments == 1 || by_object) {
            if let Some(o) = self.option_mut("enable_prime_tower", false) {
                *o = ConfigOption::Bool(false);
            }
        }
        let ept = self
            .option("enable_prime_tower")
            .and_then(|o| o.get_bool().ok())
            .unwrap_or(false);
        if ept {
            if let Some(o) = self.option_mut("independent_support_layer_height", true) {
                *o = ConfigOption::Bool(false);
            }
        }
    }

    /// `DynamicPrintConfig::normalize_fdm_2(num_objects, used_filaments)`:
    /// returns the keys it changed.
    pub fn normalize_fdm_2(&mut self, num_objects: i32, used_filaments: i32) -> Vec<String> {
        let mut changed_keys = Vec::new();
        if used_filaments <= 0 || !self.has("enable_prime_tower") {
            return changed_keys;
        }
        let is_smooth_timelapse = self
            .option("timelapse_type")
            .and_then(|o| o.get_int().ok())
            .is_some_and(|v| v == super::enums::TimelapseType::Smooth as i32);
        let by_object = self
            .option("print_sequence")
            .and_then(|o| o.get_int().ok())
            .is_some_and(|v| v == super::enums::PrintSequence::ByObject as i32);
        let enable_wrapping = self
            .option("enable_wrapping_detection")
            .and_then(|o| o.get_bool().ok())
            .unwrap_or(false);
        let mut ept = self
            .option("enable_prime_tower")
            .and_then(|o| o.get_bool().ok())
            .unwrap_or(false);
        if !is_smooth_timelapse
            && !enable_wrapping
            && (used_filaments == 1 || (by_object && num_objects > 1))
            && ept
        {
            if let Some(o) = self.option_mut("enable_prime_tower", false) {
                *o = ConfigOption::Bool(false);
            }
            ept = false;
            changed_keys.push("enable_prime_tower".to_string());
        }
        if ept {
            let islh = self
                .option("independent_support_layer_height")
                .and_then(|o| o.get_bool().ok());
            let islh = match islh {
                Some(v) => v,
                None => {
                    if let Some(o) = self.option_mut("independent_support_layer_height", true) {
                        o.get_bool().unwrap_or(false)
                    } else {
                        return changed_keys;
                    }
                }
            };
            if islh {
                if let Some(o) = self.option_mut("independent_support_layer_height", true) {
                    *o = ConfigOption::Bool(false);
                }
                changed_keys.push("independent_support_layer_height".to_string());
            }
        }
        changed_keys
    }

    /// `DynamicPrintConfig::set_num_extruders()`.
    pub fn set_num_extruders(&mut self, num_extruders: usize) -> ConfigResult<()> {
        let defaults = super::statics::FullPrintConfig::defaults();
        for key in print_config_def().extruder_option_keys().to_vec() {
            // Don't resize this field, it is shown to the user on the printer
            // profile's "Dependencies" page.
            if key == "default_filament_profile" {
                continue;
            }
            let n = self.get_parameter_size(&key, num_extruders);
            let default = defaults.option(&key).cloned();
            if let Some(opt) = self.option_mut(&key, false) {
                if opt.is_vector() {
                    opt.resize(n, default.as_ref())?;
                }
            }
        }
        Ok(())
    }

    /// `DynamicPrintConfig::set_num_filaments()`. Note that upstream's
    /// `filament_option_keys()` is empty (see [`super::PrintConfigDef`]), so this
    /// is a no-op unless the list has been populated explicitly.
    pub fn set_num_filaments(&mut self, num_filaments: usize) -> ConfigResult<()> {
        let defaults = super::statics::FullPrintConfig::defaults();
        for key in print_config_def().filament_option_keys().to_vec() {
            if key == "default_filament_profile" {
                continue;
            }
            let default = defaults.option(&key).cloned();
            if let Some(opt) = self.option_mut(&key, false) {
                if opt.is_vector() {
                    opt.resize(num_filaments, default.as_ref())?;
                }
            }
        }
        Ok(())
    }

    /// `DynamicPrintConfig::get_parameter_size()`.
    pub fn get_parameter_size(&self, param_name: &str, extruder_nums: usize) -> usize {
        const DEFAULT_PARAM_LENGTH: usize = 1;
        let len_of = |k: &str| self.option(k).map(|o| o.size()).unwrap_or(DEFAULT_PARAM_LENGTH);
        let filament_variant_length = len_of("filament_extruder_variant");
        let process_variant_length = len_of("print_extruder_variant");
        let machine_variant_length = len_of("printer_extruder_variant");

        if PRINTER_OPTIONS_WITH_VARIANT_1.contains(&param_name) {
            machine_variant_length
        } else if PRINTER_OPTIONS_WITH_VARIANT_2.contains(&param_name) {
            machine_variant_length * 2
        } else if FILAMENT_OPTIONS_WITH_VARIANT.contains(&param_name) {
            filament_variant_length
        } else if PRINT_OPTIONS_WITH_VARIANT.contains(&param_name) {
            process_variant_length
        } else {
            extruder_nums
        }
    }

    /// `DynamicPrintConfig::support_different_extruders(extruder_count)`: the
    /// extruder count (the size of `nozzle_diameter`) and whether the printer's
    /// `extruder_variant_list` names more than one variant over all extruders.
    /// A single-nozzle Bambu Lab printer that offers a Standard and a High Flow
    /// hotend is such a printer: its per-variant vectors carry one entry per
    /// variant, not per extruder.
    pub fn support_different_extruders(&self) -> (bool, usize) {
        let mut variant_set: BTreeSet<&str> = BTreeSet::new();
        let mut extruder_count = 0;
        if let Some(ConfigOption::Floats {
            values: nozzle_diameters,
            ..
        }) = self.option("nozzle_diameter")
        {
            let size = nozzle_diameters.len();
            extruder_count = size;
            if let Some(ConfigOption::Strings(extruder_variants)) = self.option("extruder_variant_list") {
                for index in 0..size {
                    let Some(variant) = vector_get_at(extruder_variants, index) else {
                        break;
                    };
                    variant_set.extend(split_token_compress(variant, ','));
                }
            }
        }
        (variant_set.len() > 1, extruder_count)
    }

    /// `DynamicPrintConfig::get_index_for_extruder()`: the position in
    /// `variant_name` of the entry for `extruder_type` / `nozzle_volume_type`
    /// (whose `id_name` entry is `extruder_or_filament_id`, when `id_name` names
    /// an `Ints` option), times `stride`; -1 when there is none.
    pub fn get_index_for_extruder(
        &self,
        extruder_or_filament_id: i32,
        id_name: &str,
        extruder_type: i32,
        nozzle_volume_type: i32,
        variant_name: &str,
        stride: usize,
    ) -> i32 {
        let mut ret = -1;
        let id_opt = if id_name.is_empty() {
            None
        } else {
            match self.option(id_name) {
                Some(ConfigOption::Ints { values, .. }) => Some(values),
                _ => None,
            }
        };
        if let Some(ConfigOption::Strings(variants)) = self.option(variant_name) {
            let extruder_variant = get_extruder_variant_string(extruder_type, nozzle_volume_type);
            for (index, variant) in variants.iter().enumerate() {
                if extruder_variant == *variant {
                    if let Some(ids) = id_opt {
                        if vector_get_at(ids, index) == Some(&extruder_or_filament_id) {
                            ret = (index * stride) as i32;
                            break;
                        }
                    } else {
                        ret = (index * stride) as i32;
                        break;
                    }
                }
            }
        }
        ret
    }

    /// `DynamicPrintConfig::update_values_to_printer_extruders(printer_config,
    /// key_set, id_name, variant_name, stride)` with upstream's default
    /// `extruder_id = 0`: shrink every per-variant vector of `key_set` to the
    /// entries (`stride` values each) of the variant each physical extruder
    /// actually carries, as selected by `extruder_type` / `nozzle_volume_type`.
    /// Does nothing on a printer with one extruder and one variant.
    ///
    /// `printer_config` is `None` when it is `self`, which is how `Print::apply`
    /// calls it. The variant index is looked up in `self` *per call*, so a
    /// second call over the same `variant_name` sees the first call's shrunk
    /// `printer_extruder_variant`, exactly as the in-place upstream calls do.
    ///
    /// Not ported: the `extruder_id > 0` branch, used only by
    /// `PresetBundle::full_fff_config` on a lone filament preset.
    pub fn update_values_to_printer_extruders(
        &mut self,
        printer_config: Option<&DynamicPrintConfig>,
        key_set: &[&str],
        id_name: &str,
        variant_name: &str,
        stride: usize,
    ) {
        let printer = printer_config.unwrap_or(self);
        let (different_extruder, extruder_count) = printer.support_different_extruders();
        if !(extruder_count > 1 || different_extruder) {
            return;
        }
        let extruder_types = enum_values_of(printer, "extruder_type");
        let nozzle_volume_types = enum_values_of(printer, "nozzle_volume_type");
        let mut variant_index = vec![0usize; extruder_count];
        for (e_index, slot) in variant_index.iter_mut().enumerate() {
            let extruder_type = vector_get_at(&extruder_types, e_index).copied().unwrap_or(0);
            let nozzle_volume_type = vector_get_at(&nozzle_volume_types, e_index).copied().unwrap_or(0);
            let index = self.get_index_for_extruder(
                e_index as i32 + 1,
                id_name,
                extruder_type,
                nozzle_volume_type,
                variant_name,
                1,
            );
            // "for some updates happens in a invalid state (caused by popup
            // window) we need to avoid crash"
            *slot = if index < 0 { 0 } else { index as usize };
        }
        let picks: Vec<usize> = variant_index
            .iter()
            .flat_map(|&v| (0..stride).map(move |i| v * stride + i))
            .collect();
        for key in key_set {
            if let Some(opt) = self.option_mut(key, false) {
                pick_vector_elements(opt, &picks);
            }
        }
    }

    /// `DynamicPrintConfig::update_values_to_printer_extruders_for_multiple_filaments`:
    /// one entry per filament of every vector of `key_set`, taken from the
    /// variant that matches the extruder the filament is mapped to
    /// (`filament_map`) and whose `id_name` entry is the filament's own index.
    pub fn update_values_to_printer_extruders_for_multiple_filaments(
        &mut self,
        printer_config: Option<&DynamicPrintConfig>,
        key_set: &[&str],
        id_name: &str,
        variant_name: &str,
    ) {
        let printer = printer_config.unwrap_or(self);
        let (different_extruder, extruder_count) = printer.support_different_extruders();
        if !(extruder_count > 1 || different_extruder) {
            return;
        }
        let filament_maps = match printer.option("filament_map") {
            Some(ConfigOption::Ints { values, .. }) => values.clone(),
            _ => Vec::new(),
        };
        let extruder_types = enum_values_of(printer, "extruder_type");
        let nozzle_volume_types = enum_values_of(printer, "nozzle_volume_type");
        let opt_ids = if id_name.is_empty() {
            None
        } else {
            match self.option(id_name) {
                Some(ConfigOption::Ints { values, .. }) => Some(values.clone()),
                _ => None,
            }
        };
        let mut variant_index = vec![0usize; filament_maps.len()];
        for (f_index, slot) in variant_index.iter_mut().enumerate() {
            let extruder = (filament_maps[f_index] - 1).max(0) as usize;
            let extruder_type = vector_get_at(&extruder_types, extruder).copied().unwrap_or(0);
            let nozzle_volume_type = vector_get_at(&nozzle_volume_types, extruder)
                .copied()
                .unwrap_or(0);
            let index = self.get_index_for_extruder(
                f_index as i32 + 1,
                id_name,
                extruder_type,
                nozzle_volume_type,
                variant_name,
                1,
            );
            *slot = if index >= 0 {
                index as usize
            } else {
                opt_ids
                    .as_ref()
                    .and_then(|ids| ids.iter().position(|&id| id == f_index as i32 + 1))
                    .unwrap_or(0)
            };
        }
        for key in key_set {
            if let Some(opt) = self.option_mut(key, false) {
                pick_vector_elements(opt, &variant_index);
            }
        }
    }

    /// `DynamicPrintConfig::validate(under_cli)`: full print config validation,
    /// keyed by option name.
    pub fn validate(&self, under_cli: bool) -> BTreeMap<String, String> {
        // Full print config is initialized from the defaults.
        let printer_technology = self
            .option("printer_technology")
            .and_then(|o| o.get_int().ok())
            .unwrap_or(0);
        if printer_technology != 0 {
            // FIXME (upstream): no validation on SLA data.
            return BTreeMap::new();
        }
        let mut fpc = super::statics::FullPrintConfig::defaults();
        let _ = fpc.apply(self, true);
        super::statics::validate(&fpc, under_cli)
    }

    // -- JSON profile loading -----------------------------------------------

    /// `ConfigBase::load_from_json(file)`: load a BBL/Orca profile JSON.
    ///
    /// The non-option metadata keys (`name`, `from`, `version`, `inherits`, ...)
    /// are returned separately instead of being stored as options.
    pub fn load_from_json_file(
        &mut self,
        file: impl AsRef<Path>,
        compatibility_rule: ForwardCompatibilitySubstitutionRule,
    ) -> ConfigResult<JsonLoadResult> {
        let data = std::fs::read_to_string(file.as_ref())
            .map_err(|e| ConfigError::Io(format!("ifstreamError: {e}")))?;
        self.load_from_json_str(&data, compatibility_rule)
    }

    /// `ConfigBase::load_from_json()` operating on an in-memory document.
    pub fn load_from_json_str(
        &mut self,
        data: &str,
        compatibility_rule: ForwardCompatibilitySubstitutionRule,
    ) -> ConfigResult<JsonLoadResult> {
        let j: serde_json::Value =
            serde_json::from_str(data).map_err(|e| ConfigError::Io(format!("JsonParseError: {e}")))?;
        let obj = j
            .as_object()
            .ok_or_else(|| ConfigError::Io("JsonParseError: not an object".into()))?;
        let mut out = JsonLoadResult {
            key_values: BTreeMap::new(),
            substitutions: ConfigSubstitutionContext::new(compatibility_rule),
        };
        let mut new_support_style = false;
        let mut is_infill_first = false;

        for (key, value) in obj {
            let lower = key.to_ascii_lowercase();
            if JSON_METADATA_KEYS.contains(&lower.as_str()) {
                if lower != "is_custom" {
                    if let Some(s) = value.as_str() {
                        out.key_values.insert(lower, s.to_string());
                    }
                }
                continue;
            }
            if let Some(s) = value.as_str() {
                self.set_deserialize(key, s, &mut out.substitutions)?;
                // Some logic for special values.
                if key == "support_type" && s == "hybrid(auto)" {
                    new_support_style = true;
                } else if key == "wall_infill_order"
                    && (s == "infill/outer wall/inner wall" || s == "infill/inner wall/outer wall")
                {
                    is_infill_first = true;
                }
            } else if let Some(arr) = value.as_array() {
                let mut opt_key = key.clone();
                let mut value_str = String::new();
                self.handle_legacy(&mut opt_key, &mut value_str);
                if opt_key.is_empty() {
                    // BBS: record these options.
                    out.substitutions.unrecognized_keys.push(key.clone());
                    continue;
                }
                let optdef = self.def().and_then(|d| d.resolve(&opt_key));
                let (single_sep, escape_string_type) = match optdef.map(|(_, d)| d.ty) {
                    Some(ConfigOptionType::Strings) => (';', true),
                    Some(ConfigOptionType::PointsGroups) => ('#', false),
                    _ => (',', false),
                };
                if let Some((resolved, _)) = optdef {
                    opt_key = resolved.to_string();
                }
                let mut value_str = String::new();
                if !parse_str_arr(arr, single_sep, '#', escape_string_type, &mut value_str) {
                    // Upstream logs and breaks out of the whole loop.
                    break;
                }
                self.set_deserialize(&opt_key, &value_str, &mut out.substitutions)?;
            }
            // Anything else "should not happen" upstream and is skipped.
        }

        if new_support_style {
            if let Some(o) = self.option_mut("support_style", true) {
                *o = ConfigOption::enum_value(SupportMaterialStyle::TreeHybrid);
            }
        }
        if is_infill_first {
            if let Some(o) = self.option_mut("is_infill_first", true) {
                *o = ConfigOption::Bool(true);
            }
        }

        // Do legacy conversion on a completely loaded dictionary.
        self.handle_legacy_composite();
        Ok(out)
    }
}

/// The non-option top level keys of a BBL/Orca profile JSON.
const JSON_METADATA_KEYS: &[&str] = &[
    "version",
    "is_custom",
    "name",
    "url",
    "type",
    "setting_id",
    "filament_id",
    "from",
    "description",
    "instantiation",
    "inherits",
    "renamed_from",
];

/// What [`DynamicPrintConfig::load_from_json_str`] reports besides the options.
#[derive(Debug, Clone)]
pub struct JsonLoadResult {
    /// Metadata keys (`name`, `from`, `inherits`, ...).
    pub key_values: BTreeMap<String, String>,
    pub substitutions: ConfigSubstitutionContext,
}

/// Upstream's `parse_str_arr` lambda: flatten a (at most two deep) JSON array of
/// strings into the flat serialized form the option grammar expects.
fn parse_str_arr(
    arr: &[serde_json::Value],
    single_sep: char,
    array_sep: char,
    escape_string_style: bool,
    value_str: &mut String,
) -> bool {
    // Must have a consistent type name.
    let mut consistent_type: Option<&'static str> = None;
    for v in arr {
        let t = json_type_name(v);
        match consistent_type {
            None => consistent_type = Some(t),
            Some(c) if c != t => return false,
            _ => {}
        }
    }
    let mut first = true;
    for v in arr {
        if let Some(inner) = v.as_array() {
            if !first {
                value_str.push(array_sep);
            } else {
                first = false;
            }
            if !parse_str_arr(inner, single_sep, array_sep, escape_string_style, value_str) {
                return false;
            }
        } else if let Some(s) = v.as_str() {
            if !first {
                value_str.push(single_sep);
            } else {
                first = false;
            }
            if escape_string_style {
                value_str.push('"');
                value_str.push_str(&crate::config::escape_string_cstyle(s));
                value_str.push('"');
            } else {
                value_str.push_str(s);
            }
        } else {
            // Should not happen.
            return false;
        }
    }
    true
}

/// `ConfigOptionVector<T>::get_at(i)`: element `i`, or the first element past
/// the end. `None` only for an empty vector (an assertion upstream).
fn vector_get_at<T>(values: &[T], i: usize) -> Option<&T> {
    values.get(i).or_else(|| values.first())
}

/// `boost::split(out, s, boost::is_any_of(sep), boost::token_compress_on)`:
/// adjacent separators count as one, so an empty token survives only at either
/// end.
fn split_token_compress(s: &str, sep: char) -> Vec<&str> {
    let tokens: Vec<&str> = s.split(sep).collect();
    let last = tokens.len() - 1;
    tokens
        .into_iter()
        .enumerate()
        .filter(|&(i, t)| !t.is_empty() || i == 0 || i == last)
        .map(|(_, t)| t)
        .collect()
}

/// `get_extruder_variant_string(extruder_type, nozzle_volume_type)`:
/// `"Direct Drive Standard"` and friends; empty for an out-of-range enum.
pub fn get_extruder_variant_string(extruder_type: i32, nozzle_volume_type: i32) -> String {
    use super::enums::{ExtruderType, NozzleVolumeType};
    use crate::config::ConfigEnum;
    match (
        ExtruderType::enum_map().name_of(extruder_type),
        NozzleVolumeType::enum_map().name_of(nozzle_volume_type),
    ) {
        (Some(e), Some(n)) => format!("{e} {n}"),
        _ => String::new(),
    }
}

fn enum_values_of(config: &DynamicPrintConfig, key: &str) -> Vec<i32> {
    match config.option(key) {
        Some(ConfigOption::Enums { values, .. }) => values.clone(),
        _ => Vec::new(),
    }
}

/// The per-type body of the `update_values_to_printer_extruders*` switch:
/// `opt->values[k] = opt->get_at(picks[k])`. Upstream handles strings, ints,
/// floats, percents, floats-or-percents, bools and enums, and logs and skips
/// any other type; so does this.
fn pick_vector_elements(opt: &mut ConfigOption, picks: &[usize]) {
    fn pick<T: Clone>(values: &mut Vec<T>, picks: &[usize]) {
        if values.is_empty() {
            return;
        }
        let new_values: Vec<T> = picks
            .iter()
            .map(|&i| vector_get_at(values, i).cloned().expect("non-empty"))
            .collect();
        *values = new_values;
    }
    match opt {
        ConfigOption::Strings(values) => pick(values, picks),
        ConfigOption::Ints { values, .. } | ConfigOption::Enums { values, .. } => pick(values, picks),
        ConfigOption::Floats { values, .. } | ConfigOption::Percents { values, .. } => pick(values, picks),
        ConfigOption::FloatsOrPercents { values, .. } => pick(values, picks),
        ConfigOption::Bools { values, .. } => pick(values, picks),
        _ => {}
    }
}

fn json_type_name(v: &serde_json::Value) -> &'static str {
    match v {
        serde_json::Value::Null => "null",
        serde_json::Value::Bool(_) => "boolean",
        // nlohmann's `type_name()` reports "number" for both integers and floats.
        serde_json::Value::Number(_) => "number",
        serde_json::Value::String(_) => "string",
        serde_json::Value::Array(_) => "array",
        serde_json::Value::Object(_) => "object",
    }
}

// ---------------------------------------------------------------------------
// Per-variant option key sets (PrintConfig.cpp, right after `print_config_def`)
// ---------------------------------------------------------------------------
//
// Upstream keeps these as `std::set<std::string>`; almost every speed/acceleration
// entry of `print_options_with_variant` is commented out there, and the two lists
// below reproduce exactly what is left enabled.

/// `print_options_with_variant`.
pub const PRINT_OPTIONS_WITH_VARIANT: &[&str] = &[
    "print_extruder_id",      // coInts
    "print_extruder_variant", // coStrings
];

/// `filament_options_with_variant`.
pub const FILAMENT_OPTIONS_WITH_VARIANT: &[&str] = &[
    "filament_flow_ratio",
    "filament_max_volumetric_speed",
    "filament_extruder_variant",
    "filament_retraction_length",
    "filament_z_hop",
    "filament_z_hop_types",
    "filament_retract_restart_extra",
    "filament_retraction_speed",
    "filament_deretraction_speed",
    "filament_retraction_minimum_travel",
    "filament_retract_when_changing_layer",
    "filament_wipe",
    // BBS
    "filament_wipe_distance",
    "filament_retract_before_wipe",
    "filament_long_retractions_when_cut",
    "filament_retraction_distances_when_cut",
    "long_retractions_when_ec",
    "retraction_distances_when_ec",
    "nozzle_temperature_initial_layer",
    "nozzle_temperature",
    "filament_flush_volumetric_speed",
    "filament_flush_temp",
    "volumetric_speed_coefficients",
    "filament_adaptive_volumetric_speed",
];

/// `printer_extruder_options`: parameters sized by the number of extruders.
pub const PRINTER_EXTRUDER_OPTIONS: &[&str] = &[
    "extruder_type",
    "nozzle_diameter",
    "default_nozzle_volume_type",
    "extruder_printable_area",
    "extruder_printable_height",
    "min_layer_height",
    "max_layer_height",
];

/// `printer_options_with_variant_1`. `nozzle_volume` is listed twice upstream;
/// it is a `std::set`, so the duplicate is a no-op and is kept here for the diff.
pub const PRINTER_OPTIONS_WITH_VARIANT_1: &[&str] = &[
    "nozzle_volume",
    "retraction_length",
    "z_hop",
    "travel_slope",
    "retract_lift_above",
    "retract_lift_below",
    "retract_lift_enforce",
    "z_hop_types",
    "retraction_speed",
    "deretraction_speed",
    "retraction_minimum_travel",
    "retract_when_changing_layer",
    "wipe",
    "wipe_distance",
    "retract_before_wipe",
    "retract_length_toolchange",
    "retract_restart_extra",
    "retract_restart_extra_toolchange",
    "long_retractions_when_cut",
    "retraction_distances_when_cut",
    "nozzle_volume",
    "nozzle_type",
    "printer_extruder_id",
    "printer_extruder_variant",
    "nozzle_flush_dataset",
];

/// `printer_options_with_variant_2`: the options that also carry a silent-mode value.
pub const PRINTER_OPTIONS_WITH_VARIANT_2: &[&str] = &[
    "machine_max_acceleration_x",
    "machine_max_acceleration_y",
    "machine_max_acceleration_z",
    "machine_max_acceleration_e",
    "machine_max_acceleration_extruding",
    "machine_max_acceleration_retracting",
    "machine_max_acceleration_travel",
    "machine_max_speed_x",
    "machine_max_speed_y",
    "machine_max_speed_z",
    "machine_max_speed_e",
    "machine_max_jerk_x",
    "machine_max_jerk_y",
    "machine_max_jerk_z",
    "machine_max_jerk_e",
];

#[cfg(test)]
mod variant_tests {
    use super::*;

    #[test]
    fn split_compresses_adjacent_separators_like_boost() {
        assert_eq!(split_token_compress("a,b", ','), ["a", "b"]);
        assert_eq!(split_token_compress("a,,b", ','), ["a", "b"]);
        assert_eq!(split_token_compress(",a", ','), ["", "a"]);
        assert_eq!(split_token_compress("a,,", ','), ["a", ""]);
        assert_eq!(split_token_compress("", ','), [""]);
    }

    #[test]
    fn variant_strings_are_the_enum_names_joined_by_a_space() {
        assert_eq!(get_extruder_variant_string(0, 0), "Direct Drive Standard");
        assert_eq!(get_extruder_variant_string(1, 1), "Bowden High Flow");
        assert_eq!(get_extruder_variant_string(2, 0), "");
    }

    #[test]
    fn different_extruders_counts_variants_over_all_extruders() {
        let mut cfg = DynamicPrintConfig::full_print_config();
        cfg.set_key_value("nozzle_diameter", ConfigOption::floats(vec![0.4]));
        cfg.set_key_value(
            "extruder_variant_list",
            ConfigOption::Strings(vec!["Direct Drive Standard".into()]),
        );
        assert_eq!(cfg.support_different_extruders(), (false, 1));
        cfg.set_key_value(
            "extruder_variant_list",
            ConfigOption::Strings(vec!["Direct Drive Standard,Direct Drive High Flow".into()]),
        );
        assert_eq!(cfg.support_different_extruders(), (true, 1));
        // Only the first `nozzle_diameter.size()` entries are looked at.
        cfg.set_key_value(
            "extruder_variant_list",
            ConfigOption::Strings(vec!["Direct Drive Standard".into(), "Bowden Standard".into()]),
        );
        assert_eq!(cfg.support_different_extruders(), (false, 1));
    }

    #[test]
    fn index_for_extruder_matches_variant_and_id_and_scales_by_stride() {
        let mut cfg = DynamicPrintConfig::full_print_config();
        cfg.set_key_value(
            "printer_extruder_variant",
            ConfigOption::Strings(vec![
                "Direct Drive Standard".into(),
                "Direct Drive High Flow".into(),
            ]),
        );
        cfg.set_key_value("printer_extruder_id", ConfigOption::ints(vec![1, 1]));
        let idx = |cfg: &DynamicPrintConfig, id, nvt, stride| {
            cfg.get_index_for_extruder(
                id,
                "printer_extruder_id",
                0,
                nvt,
                "printer_extruder_variant",
                stride,
            )
        };
        assert_eq!(idx(&cfg, 1, 0, 1), 0);
        assert_eq!(idx(&cfg, 1, 1, 1), 1);
        assert_eq!(idx(&cfg, 1, 1, 2), 2);
        assert_eq!(idx(&cfg, 2, 1, 1), -1);
        // No id option: the first variant match wins.
        assert_eq!(
            cfg.get_index_for_extruder(2, "", 0, 1, "printer_extruder_variant", 1),
            1
        );
    }
}
