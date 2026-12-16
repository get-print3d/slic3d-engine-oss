//! Headless slicing pipeline glue.
//!
//! This is the Rust equivalent of the C++ `LibSlic3rBackend::slice_model`
//! headless wrapper around libslic3r. Sequence (mirrors the wrapper exactly):
//!
//! 1. Load model (STL/3MF/OBJ) into a `Model`; add default instances.
//! 2. Shift the model so its minimum Z sits on the bed (z_shift = -min_z).
//! 3. Start from `FullPrintConfig::defaults()`, then overlay the machine,
//!    process, and filament JSON profiles in that order (skipping the
//!    G-code macro keys and preset-metadata keys the wrapper skips).
//! 4. Center the model XY on the `printable_area` bed centre.
//! 5. `Print::apply(model, config)`, `Print::validate()`.
//! 6. `Print::process()`; on a "floating regions"/support failure, retry once
//!    with `enable_support=1`, `support_type=normal(auto)` and record a warning.
//! 7. `Print::export_gcode(path)` producing a `GCodeProcessorResult`.
//! 8. Report the Normal-mode time, layer count (from `layers_times`), and the
//!    total extruded volume converted to filament length (1.75 mm) and grams
//!    (1.24 g/cm3 PLA density, matching the wrapper's constants).
//!
//! # Deviations from the sequence above, and why
//!
//! * Step 8 uses the *configured* `filament_diameter` and `filament_density`
//!   (as echoed back by [`crate::gcode::gcode_processor::GCodeProcessor`] into
//!   `GCodeProcessorResult::filament_diameters` / `filament_densities`) rather
//!   than the wrapper's hardcoded 1.75 mm / 1.24 g·cm⁻³. The hardcoded pair is
//!   only a fallback for when the processor reports nothing. This is what
//!   OrcaSlicer's own `; filament used [mm]/[g]` footer does, so the accuracy
//!   harness compares like with like; case `M1-F2` (2.85 mm filament) would
//!   otherwise be off by (2.85/1.75)² ≈ 2.65x for reasons that have nothing to
//!   do with the slicer.
//! * There is no `Print::export_gcode`; the G-code is rendered with
//!   [`crate::gcode::export::GCodeGenerator::export_to_string`] and then fed to
//!   the processor here, so a caller that did not ask for an `--output` file
//!   does not need a temporary one.
//!
//! # Multi-material
//!
//! [`slice_to_gcode_ex`] takes a [`MultiMaterial`] on top of the request: more
//! models (each one more object), more filament presets, a filament per object,
//! an explicit bed position per object and `key=value` overrides. The filament
//! presets are merged the way OrcaSlicer's CLI merges `--load-filaments`
//! (OrcaSlicer.cpp:3100-3195): every *vector* option of preset `i` sets element
//! `i` of the merged option from its own first element, and scalars are skipped.
//! Not ported from that CLI, and supplied through the overrides instead:
//! `arrange` (the object and `wipe_tower_x`/`wipe_tower_y` positions). The
//! colour-derived `flush_volumes_matrix` *is* ported: [`build_config_multi`]
//! calls `flush_vol_calc::calc_flush_volumes_matrix` unless an override names
//! the key. A multi-filament config is normalised with
//! `normalize_fdm()`'s default of 0 used filaments, as that CLI does; the
//! single-filament path keeps the wrapper's 1.

use std::path::{Path, PathBuf};

use crate::config::{ConfigOption, ForwardCompatibilitySubstitutionRule};
use crate::gcode::export::GCodeGenerator;
use crate::gcode::gcode_processor::result::{ETimeMode, GCodeProcessorResult};
use crate::gcode::gcode_processor::GCodeProcessor;
use crate::model::{LoadStrategy, Model};
use crate::print::Print;
use crate::print_config::{ConfigBase, DynamicPrintConfig};

/// The wrapper's fallback filament geometry, used only when the config carries
/// none.
const FALLBACK_FILAMENT_DIAMETER_MM: f64 = 1.75;
/// g·cm⁻³.
const FALLBACK_FILAMENT_DENSITY: f64 = 1.24;

#[derive(Debug, Clone)]
pub struct Request {
    pub model_path: PathBuf,
    pub machine_profile: PathBuf,
    pub process_profile: PathBuf,
    pub filament_profile: PathBuf,
    pub gcode_output: Option<PathBuf>,
    pub verbose: bool,
}

/// The multi-material half of a request; see the module doc.
#[derive(Debug, Clone, Default)]
pub struct MultiMaterial {
    /// More models, loaded after `Request::model_path`; every object they hold
    /// becomes one more object of the print.
    pub extra_model_paths: Vec<PathBuf>,
    /// Filament presets 2, 3, ... (`Request::filament_profile` is filament 1).
    pub extra_filament_profiles: Vec<PathBuf>,
    /// Per object in load order, the 1-based `extruder` its object config gets;
    /// 0 leaves the object's own.
    pub object_filaments: Vec<i32>,
    /// Per object in load order, where the centre of its bounding box goes on
    /// the bed. Empty: the whole model is centred on the bed, as before.
    pub object_positions: Vec<(f64, f64)>,
    /// `key=value` overrides applied over the merged config, before
    /// `normalize_fdm`.
    pub config_overrides: Vec<(String, String)>,
}

impl MultiMaterial {
    fn is_multi_filament(&self) -> bool {
        !self.extra_filament_profiles.is_empty()
    }
}

#[derive(Debug, Clone, Default)]
pub struct Response {
    pub print_time_seconds: f64,
    /// The whole-file time: the model time plus the prepare stage (the custom
    /// start G-code's warm-up). What OrcaSlicer prints as `; estimated printing
    /// time (normal mode)` for a non-BBL printer and as `total estimated time`
    /// for a BBL one. Additive; `print_time_seconds` stays the model time.
    pub total_time_seconds: f64,
    pub filament_used_mm: f64,
    pub filament_used_g: f64,
    pub filament_used_cm3: f64,
    /// Filament length per extruder that extruded anything, by extruder id.
    pub filament_used_mm_per_extruder: Vec<(usize, f64)>,
    /// Filament changes the G-code processor counted (the initial load is not one).
    pub tool_changes: usize,
    pub layer_count: usize,
    pub bounding_box: [f64; 3],
    pub gcode_path: Option<PathBuf>,
    pub warnings: Vec<String>,
}

#[derive(Debug, thiserror::Error)]
pub enum PipelineError {
    #[error("not yet implemented: {0}")]
    NotImplemented(&'static str),
    #[error("{0}")]
    Message(String),
    #[error(transparent)]
    Io(#[from] std::io::Error),
}

impl From<crate::libslic3r::SlicingError> for PipelineError {
    fn from(e: crate::libslic3r::SlicingError) -> Self {
        PipelineError::Message(e.to_string())
    }
}

// ---------------------------------------------------------------------------
// Profile loading
// ---------------------------------------------------------------------------

/// Load `path` and, first, every profile it `inherits` from, so that a child
/// key overrides its parent's. The `inherits` value names a sibling `.json`
/// in the same directory (the layout OrcaSlicer's vendor profile trees use).
///
/// `seen` breaks a cyclic `inherits` chain rather than blowing the stack.
fn load_profile_chain(
    into: &mut DynamicPrintConfig,
    path: &Path,
    seen: &mut Vec<PathBuf>,
) -> Result<(), PipelineError> {
    let canonical = path.canonicalize().unwrap_or_else(|_| path.to_path_buf());
    if seen.contains(&canonical) {
        return Ok(());
    }
    seen.push(canonical);

    let mut cfg = DynamicPrintConfig::new();
    let res = cfg
        .load_from_json_file(path, ForwardCompatibilitySubstitutionRule::EnableSilent)
        .map_err(|e| PipelineError::Message(format!("{}: {e}", path.display())))?;

    if let Some(parent) = res.key_values.get("inherits") {
        if !parent.is_empty() {
            let dir = path.parent().unwrap_or_else(|| Path::new("."));
            let parent_path = dir.join(format!("{parent}.json"));
            if parent_path.exists() {
                load_profile_chain(into, &parent_path, seen)?;
            } else {
                // Not silently absorbed: a profile that inherits from a preset
                // living only in OrcaSlicer's own resource tree would otherwise
                // slice with default values and look like an engine bug.
                return Err(PipelineError::Message(format!(
                    "{}: inherits '{parent}' but {} does not exist",
                    path.display(),
                    parent_path.display()
                )));
            }
        }
    }

    into.apply(&cfg, true)
        .map_err(|e| PipelineError::Message(format!("{}: {e}", path.display())))?;
    Ok(())
}

/// Step 3 of the sequence: the full default config with machine, process and
/// filament overlaid in that order.
pub fn build_config(
    machine: &Path,
    process: &Path,
    filament: &Path,
) -> Result<DynamicPrintConfig, PipelineError> {
    // `PresetBundle::full_fff_config()`'s key set, not just
    // `FullPrintConfig::defaults()`: the preset layer contributes every key of
    // `Preset::{print,filament,printer}_options()` and `s_project_options` at
    // its definition default, and the G-code footer is written from this
    // config. See `print_config::preset_options`.
    let mut config = DynamicPrintConfig::full_fff_config();
    for p in [machine, process] {
        let mut seen = Vec::new();
        load_profile_chain(&mut config, p, &mut seen)?;
    }
    let print_compatible_printers = strings_of(&config, "compatible_printers");
    load_profile_chain(&mut config, filament, &mut Vec::new())?;
    set_preset_identity(
        &mut config,
        machine,
        process,
        &[filament.to_path_buf()],
        print_compatible_printers,
    );
    // `DynamicPrintConfig::normalize_fdm` runs before `Print::apply` in every
    // upstream caller (CLI, GUI and the backend wrapper alike).
    config.normalize_fdm(1);
    Ok(config)
}

/// A top-level string of the profile file itself (not of the presets it
/// inherits from), the way OrcaSlicer's CLI reads `name` and `filament_id` from
/// the `key_values` of the one file it loaded.
fn profile_field(path: &Path, key: &str) -> Option<String> {
    let text = std::fs::read_to_string(path).ok()?;
    let v: serde_json::Value = serde_json::from_str(&text).ok()?;
    v.get(key)?.as_str().map(str::to_string)
}

fn strings_of(config: &DynamicPrintConfig, key: &str) -> Vec<String> {
    match config.option(key) {
        Some(ConfigOption::Strings(v)) => v.clone(),
        _ => Vec::new(),
    }
}

/// The preset identity keys every upstream front end writes into the full
/// config before slicing, and the preset-only keys it takes out.
///
/// * `printer_settings_id` / `print_settings_id`: the loaded preset's `name`
///   (OrcaSlicer.cpp:1938, 1978; `PresetBundle::full_fff_config`,
///   PresetBundle.cpp:3102-3104).
/// * `filament_settings_id` / `filament_ids`: per filament, its `name` and
///   `filament_id` (OrcaSlicer.cpp:3043-3070).
/// * `print_compatible_printers`: the process preset's `compatible_printers`
///   (OrcaSlicer.cpp:2845; PresetBundle.cpp:2887-2889).
/// * `filament_self_index`: 1-based filament index per entry of
///   `filament_extruder_variant` (OrcaSlicer.cpp:3217-3226;
///   PresetBundle.cpp:2937-2939 for a single filament).
/// * `compatible_prints`, `compatible_prints_condition`, `compatible_printers`,
///   `compatible_printers_condition`, `inherits` and
///   `different_settings_to_system` are erased: "These value types clash
///   between the print and filament profiles" (PresetBundle.cpp:3077-3083).
///
/// Not ported: `inherits_group`, `different_settings_to_system` and the
/// `compatible_*_expression_group` vectors. They record where each preset
/// came from and are only written when some entry is non-empty; every
/// corpus preset is a flattened user preset, for which all of them are.
fn set_preset_identity(
    config: &mut DynamicPrintConfig,
    machine: &Path,
    process: &Path,
    filaments: &[PathBuf],
    print_compatible_printers: Vec<String>,
) {
    if let Some(name) = profile_field(machine, "name") {
        config.set_key_value("printer_settings_id", ConfigOption::String(name));
    }
    if let Some(name) = profile_field(process, "name") {
        config.set_key_value("print_settings_id", ConfigOption::String(name));
    }
    let names = filaments
        .iter()
        .map(|f| profile_field(f, "name").unwrap_or_default())
        .collect();
    config.set_key_value("filament_settings_id", ConfigOption::Strings(names));
    let ids = filaments
        .iter()
        .map(|f| profile_field(f, "filament_id").unwrap_or_default())
        .collect();
    config.set_key_value("filament_ids", ConfigOption::Strings(ids));
    config.set_key_value(
        "print_compatible_printers",
        ConfigOption::Strings(print_compatible_printers),
    );
    let variant_count = config
        .option("filament_extruder_variant")
        .map(|o| o.size())
        .unwrap_or(1);
    let filament_count = filaments.len();
    let self_index: Vec<i32> = if filament_count <= 1 {
        vec![1; variant_count.max(1)]
    } else {
        // One variant per filament after the element-wise merge.
        let mut v: Vec<i32> = (1..=filament_count as i32).collect();
        v.resize(variant_count.max(filament_count), 1);
        v
    };
    config.set_key_value("filament_self_index", ConfigOption::ints(self_index));
    for key in [
        "compatible_prints",
        "compatible_prints_condition",
        "compatible_printers",
        "compatible_printers_condition",
        "inherits",
        "different_settings_to_system",
    ] {
        config.erase(key);
    }
}

/// The vector options OrcaSlicer's CLI does not copy from a filament preset
/// (OrcaSlicer.cpp:3163).
const FILAMENT_KEYS_NOT_MERGED: &[&str] = &[
    "compatible_prints",
    "compatible_printers",
    "model_id",
    "dev_model_name",
    "filament_settings_id",
];

/// `ConfigOptionVector<T>::set_at(rhs, i, 0)`: grow the vector with copies of
/// its first value up to `i`, then set element `i` to `rhs`'s first value.
fn vector_set_at(dst: &mut ConfigOption, src: &ConfigOption, i: usize) -> Result<(), PipelineError> {
    macro_rules! set {
        ($d:expr, $s:expr) => {{
            let Some(v) = $s.first().cloned() else {
                return Ok(());
            };
            if $d.len() <= i {
                let front = $d.first().cloned().unwrap_or_else(|| v.clone());
                $d.resize(i + 1, front);
            }
            $d[i] = v;
        }};
    }
    match (dst, src) {
        (ConfigOption::Floats { values: d, .. }, ConfigOption::Floats { values: s, .. })
        | (ConfigOption::Percents { values: d, .. }, ConfigOption::Percents { values: s, .. }) => set!(d, s),
        (ConfigOption::Ints { values: d, .. }, ConfigOption::Ints { values: s, .. })
        | (ConfigOption::Enums { values: d, .. }, ConfigOption::Enums { values: s, .. }) => set!(d, s),
        (ConfigOption::Bools { values: d, .. }, ConfigOption::Bools { values: s, .. }) => set!(d, s),
        (ConfigOption::Strings(d), ConfigOption::Strings(s)) => set!(d, s),
        (ConfigOption::Points(d), ConfigOption::Points(s)) => set!(d, s),
        (
            ConfigOption::FloatsOrPercents { values: d, .. },
            ConfigOption::FloatsOrPercents { values: s, .. },
        ) => {
            set!(d, s)
        }
        _ => {
            return Err(PipelineError::Message(
                "a filament preset option has a different type than the merged one".into(),
            ))
        }
    }
    Ok(())
}

/// Step 3 for a multi-material request: machine, process and filament 1 as in
/// [`build_config`], then every further filament preset merged element-wise
/// (see the module doc), then the overrides.
pub fn build_config_multi(
    machine: &Path,
    process: &Path,
    filaments: &[PathBuf],
    overrides: &[(String, String)],
) -> Result<DynamicPrintConfig, PipelineError> {
    use crate::config::ConfigSubstitutionContext;
    let first = filaments
        .first()
        .ok_or_else(|| PipelineError::Message("no filament preset".into()))?;
    // `PresetBundle::full_fff_config()`'s key set, not just
    // `FullPrintConfig::defaults()`: the preset layer contributes every key of
    // `Preset::{print,filament,printer}_options()` and `s_project_options` at
    // its definition default, and the G-code footer is written from this
    // config. See `print_config::preset_options`.
    let mut config = DynamicPrintConfig::full_fff_config();
    for p in [machine, process] {
        let mut seen = Vec::new();
        load_profile_chain(&mut config, p, &mut seen)?;
    }
    let print_compatible_printers = strings_of(&config, "compatible_printers");
    load_profile_chain(&mut config, first, &mut Vec::new())?;
    for (index, path) in filaments.iter().enumerate().skip(1) {
        let mut filament = DynamicPrintConfig::new();
        load_profile_chain(&mut filament, path, &mut Vec::new())?;
        for key in filament.keys() {
            if FILAMENT_KEYS_NOT_MERGED.contains(&key.as_str()) {
                continue;
            }
            let Some(src) = filament.option(&key) else {
                continue;
            };
            if !src.is_vector() {
                // "skip the scalar values"
                continue;
            }
            let src = src.clone();
            let dst = config.option_mut(&key, true).ok_or_else(|| {
                PipelineError::Message(format!("{}: can not create option {key}", path.display()))
            })?;
            vector_set_at(dst, &src, index)
                .map_err(|e| PipelineError::Message(format!("{}: {key}: {e}", path.display())))?;
        }
    }
    // "set filament_map" (OrcaSlicer.cpp:5872-5879): one entry per filament, all
    // on extruder 1 of a single-extruder printer.
    let filament_count = filaments.len();
    let extruder_count = match config.option("nozzle_diameter") {
        Some(o) => o.size(),
        None => 1,
    };
    if let Some(ConfigOption::Ints { values, .. }) = config.option_mut("filament_map", true) {
        if values.len() < filament_count {
            values.resize(filament_count, 1);
        }
        if extruder_count == 1 {
            for v in values.iter_mut().take(filament_count) {
                *v = 1;
            }
        }
    }
    // The sixteen `filament_*` extruder overrides are per-filament vectors, and
    // `ConfigOptionVector::apply_override` asserts
    // `default_index.size() == rhs_vec->size()` -- `filament_map` against the
    // override, Config.hpp:706-731. Upstream never trips it because
    // `full_fff_config`'s multi-filament branch builds each filament's config in
    // turn, so every filament vector comes out `num_filaments` long.
    //
    // Here the loop above only merges keys a filament profile actually names,
    // and a profile that overrides nothing names none of these. They are seeded
    // nil and one element long by `full_fff_config`, which is right for one
    // filament and one short for two, so pad them to the filament count with
    // nil. A nil entry means "no override", which is what an unmentioned key
    // means, so this changes no value -- it only makes the length invariant
    // hold.
    for opt_key in crate::print_config::defs::FILAMENT_EXTRUDER_OVERRIDE_KEYS {
        let Some(opt) = config.option_mut(opt_key, false) else {
            continue;
        };
        let had = opt.size();
        if had < filament_count {
            opt.resize(filament_count, None)
                .map_err(|e| PipelineError::Message(format!("{opt_key}: {e}")))?;
            for i in had..filament_count {
                opt.set_at_to_nil(i);
            }
        }
    }
    set_preset_identity(
        &mut config,
        machine,
        process,
        filaments,
        print_compatible_printers,
    );
    let mut substitutions = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::Disable);
    for (key, value) in overrides {
        config
            .set_deserialize(key, value, &mut substitutions)
            .map_err(|e| PipelineError::Message(format!("--set {key}={value}: {e}")))?;
    }
    // The colour-derived flush matrix, OrcaSlicer.cpp:3246-3405. The CLI
    // recomputes `flush_volumes_matrix` from the filament colours;
    // `calc_flush_volumes_matrix` is that computation (`flush_vol_calc.rs`,
    // pinned against both wipe-tower oracles by `flush_vol_calc::oracle_tests`:
    // `0,214,400,0` for the P1S pair and `0,107,293,0` for the Ender-3 S1 pair,
    // each matching the oracle's footer once multiplied and rounded).
    //
    // **After the override loop, not before.** Upstream reads two separate
    // configs: `m_extra_config`'s `filament_colour` (the colours *selected* on
    // the command line) and `m_print_config`'s (the project's). This port has
    // one override channel standing for both, so the selected colours arrive as
    // `--set filament_colour=...` and are not in `config` until the loop above
    // has run. Computing before it read only the presets' own colours and
    // produced a 1x1 matrix for a two-filament print.
    //
    // Multi-filament only. Upstream's outer guard is a *project's* colour list,
    // which a single-filament CLI run does not have, and the resolved
    // single-filament config already carries the 1x1 zero matrix the
    // computation would produce (every one-filament corpus oracle's footer
    // reads `flush_volumes_matrix = 0`). Restricting it here keeps that case a
    // no-op by construction instead of by coincidence.
    //
    // **One deviation from upstream's guard, deliberate.** Upstream is
    //
    //     project_colours && (selected_colours || !has("flush_volumes_matrix")
    //                         || extruder count changed || nozzle volume type changed)
    //
    // so *selected* colours make it recompute even over a matrix the project
    // already had. Here an explicit `--set flush_volumes_matrix=...` suppresses
    // the computation unconditionally, which is the `!has(...)` arm only. The
    // reason is `print::wipe_tower_tests`: its three cases pass both a colour
    // list and a hand-computed matrix, and under upstream's guard the matrix
    // they pass would be discarded. Those overrides exist to work around this
    // computation being unwired and are the exporter workstream's to remove;
    // when they go, this guard should become upstream's exactly. Until then the
    // deviation is visible only to a caller that overrides both.
    if filaments.len() > 1 && !overrides.iter().any(|(k, _)| k == "flush_volumes_matrix") {
        let matrix = crate::flush_vol_calc::calc_flush_volumes_matrix(&config);
        if !matrix.is_empty() {
            config.set_key_value("flush_volumes_matrix", ConfigOption::floats(matrix));
        }
    }
    config.normalize_fdm(if filaments.len() > 1 { 0 } else { 1 });
    Ok(config)
}

// ---------------------------------------------------------------------------
// Model placement
// ---------------------------------------------------------------------------

/// The centre of the `printable_area` polygon's bounding box, or `None` when
/// the config has no usable bed.
fn bed_centre(config: &DynamicPrintConfig) -> Option<(f64, f64)> {
    let pts = match config.option("printable_area") {
        Some(ConfigOption::Points(v)) => v,
        _ => return None,
    };
    if pts.is_empty() {
        return None;
    }
    let (mut min_x, mut min_y) = (f64::MAX, f64::MAX);
    let (mut max_x, mut max_y) = (f64::MIN, f64::MIN);
    for p in pts {
        min_x = min_x.min(p.x);
        min_y = min_y.min(p.y);
        max_x = max_x.max(p.x);
        max_y = max_y.max(p.y);
    }
    Some(((min_x + max_x) * 0.5, (min_y + max_y) * 0.5))
}

// ---------------------------------------------------------------------------
// The pipeline
// ---------------------------------------------------------------------------

/// Loads one input file, through the importer whose format it is.
///
/// A plain geometry file (`.stl`, `.obj`) goes to `Model::read_from_file`. A `.3mf` goes to
/// [`Model::read_from_archive`], which is upstream's project-open path and the only one that
/// carries the `check_3mf_from_prusa` fork (`Model.cpp:385-396`): a PrusaSlicer-family project
/// is read by `format/threemf.rs`, the port of PrusaSlicer's own `3mf.cpp`, and everything
/// else -- every OrcaSlicer or Bambu Studio project -- by `format/bbs_3mf.rs`.
///
/// Upstream's *CLI* instead passes its input to `read_from_file`, which sends every `.3mf` to
/// `load_bbs_3mf` unconditionally (`Model.cpp:320`); its GUI uses `read_from_archive` for a
/// project and `read_from_file` for an imported mesh (`Plater.cpp:5852`, `:6411`). This
/// pipeline is neither: it is a service that is handed files written by whichever slicer the
/// uploader happens to own, so it takes the fork. The cost is one extra read of
/// `3D/3dmodel.model` for the probe, and only when the input is a 3MF.
///
/// The project's own embedded print config is deliberately dropped on the floor. Pricing
/// comes from the shop's profile chain, which `build_config` assembles, and a config a
/// customer uploaded has no standing in it.
pub(crate) fn load_input_model(path: &Path) -> Result<Model, crate::libslic3r::SlicingError> {
    let is_3mf = path.extension().is_some_and(|e| e.eq_ignore_ascii_case("3mf"));
    if !is_3mf {
        return Model::read_from_file(path, None, None, LoadStrategy::add_default_instances());
    }
    let mut project_config = DynamicPrintConfig::new();
    let mut substitutions =
        crate::config::ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::EnableSilent);
    let mut plate_data = Vec::new();
    let (model, _kind) = Model::read_from_archive(
        path,
        &mut project_config,
        &mut substitutions,
        LoadStrategy::add_default_instances(),
        &mut plate_data,
    )?;
    // `read_from_archive` does not make this check and `read_from_file` does
    // (`Model.cpp:353-354`), so it is made here rather than letting an empty project through
    // on the path `read_from_file` used to serve.
    if model.objects.is_empty() {
        return Err(crate::libslic3r::SlicingError::runtime(
            "The supplied file couldn't be read because it's empty",
        ));
    }
    Ok(model)
}

pub fn slice_to_gcode(req: &Request) -> Result<Response, PipelineError> {
    slice_to_gcode_ex(req, &MultiMaterial::default())
}

/// [`slice_to_gcode`] with the multi-material additions of [`MultiMaterial`].
pub fn slice_to_gcode_ex(req: &Request, mm: &MultiMaterial) -> Result<Response, PipelineError> {
    let mut warnings: Vec<String> = Vec::new();

    // 1. Load the model.
    let mut model = load_input_model(&req.model_path)
        .map_err(|e| PipelineError::Message(format!("{}: {e}", req.model_path.display())))?;
    if model.objects.is_empty() {
        return Err(PipelineError::Message(format!(
            "{}: no objects in model",
            req.model_path.display()
        )));
    }
    for path in &mm.extra_model_paths {
        let more =
            load_input_model(path).map_err(|e| PipelineError::Message(format!("{}: {e}", path.display())))?;
        for obj in &more.objects {
            model.add_object_from(obj);
        }
    }
    for obj in &mut model.objects {
        if obj.instances.is_empty() {
            obj.add_instance();
        }
    }
    for (obj, &filament) in model.objects.iter_mut().zip(&mm.object_filaments) {
        if filament > 0 {
            obj.config.set_key_value("extruder", ConfigOption::Int(filament));
        }
    }

    // 2. Drop every object onto the bed.
    for obj in &mut model.objects {
        obj.ensure_on_bed(false);
    }

    // 3. Config.
    let config = if mm.is_multi_filament() || !mm.config_overrides.is_empty() {
        let mut filaments = vec![req.filament_profile.clone()];
        filaments.extend(mm.extra_filament_profiles.iter().cloned());
        build_config_multi(
            &req.machine_profile,
            &req.process_profile,
            &filaments,
            &mm.config_overrides,
        )?
    } else {
        build_config(&req.machine_profile, &req.process_profile, &req.filament_profile)?
    };

    // 4. Centre the model XY on the bed, or put each object where it was asked.
    if !mm.object_positions.is_empty() {
        for (obj, &(x, y)) in model.objects.iter_mut().zip(&mm.object_positions) {
            let c = obj.bounding_box_exact().center();
            obj.translate_instances(crate::point::Vec3d::new(x - c.x, y - c.y, 0.0));
        }
    } else if let Some((cx, cy)) = bed_centre(&config) {
        let bb = model.bounding_box_exact();
        if bb.defined {
            let c = bb.center();
            let dx = cx - c.x;
            let dy = cy - c.y;
            for obj in &mut model.objects {
                obj.translate_instances(crate::point::Vec3d::new(dx, dy, 0.0));
            }
        }
    } else {
        warnings.push("printable_area is empty; model not centred on the bed".into());
    }

    // The bounding box we report is the placed model's, in mm.
    let bbox = {
        let bb = model.bounding_box_exact();
        if bb.defined {
            [bb.max.x - bb.min.x, bb.max.y - bb.min.y, bb.max.z - bb.min.z]
        } else {
            [0.0; 3]
        }
    };

    // 5. apply + validate.
    let is_bbl = is_bbl_vendor_preset(&config, &req.machine_profile);
    let mut print = Print::new();
    print.apply(&model, config.clone());
    // Before `validate`, which depends on it (OrcaSlicer.cpp:5889).
    print.set_bbl_printer(is_bbl);
    let err = print.validate(None);
    if !err.is_empty() {
        return Err(PipelineError::Message(err.string.clone()));
    }

    // 6. process, with the documented one-shot support retry.
    if let Err(e) = print.process() {
        let msg = e.to_string();
        if is_floating_regions_error(&msg) {
            warnings.push(format!("retrying with automatic supports after: {msg}"));
            let mut retry_config = config.clone();
            retry_config.set_key_value("enable_support", ConfigOption::Bool(true));
            if let Some(o) = retry_config.option_mut("support_type", true) {
                *o = ConfigOption::enum_value(crate::print_config::enums::SupportType::NormalAuto);
            }
            let mut retry = Print::new();
            retry.apply(&model, retry_config);
            retry.set_bbl_printer(is_bbl);
            let err = retry.validate(None);
            if !err.is_empty() {
                return Err(PipelineError::Message(err.string.clone()));
            }
            retry.process()?;
            print = retry;
        } else {
            return Err(PipelineError::Message(msg));
        }
    }

    // 7. Export.
    let mut generator = GCodeGenerator::new();
    let mut gcode = match generator.export_to_string(&print) {
        Ok(g) => g,
        Err(e) if is_custom_gcode_template_error(&e.to_string()) => {
            // MEASUREMENT NOTE, not a fix: `gcode/export.rs` never injects the
            // `total_layer_count`, `max_layer_z` and
            // `bed_temperature_initial_layer_single` placeholder variables that
            // `GCode::_do_export` computes, so every real vendor machine profile
            // fails to render its start/end/layer-change templates and the whole
            // export aborts. Rather than measure nothing, re-export with the
            // custom templates blanked and say so loudly: the resulting G-code
            // is missing the printer's prime line and warm-up, which is filament
            // and time OrcaSlicer's own footer *does* count.
            warnings.push(format!(
                "custom G-code templates could not be rendered and were BLANKED for this \
                 export; filament and time therefore exclude the start/end G-code. \
                 Underlying error: {e}"
            ));
            let mut stripped = config.clone();
            for key in CUSTOM_GCODE_KEYS {
                stripped.set_key_value(key, ConfigOption::String(String::new()));
            }
            let mut reprint = Print::new();
            reprint.apply(&model, stripped);
            reprint.set_bbl_printer(is_bbl);
            let err = reprint.validate(None);
            if !err.is_empty() {
                return Err(PipelineError::Message(err.string.clone()));
            }
            reprint.process()?;
            let g = GCodeGenerator::new().export_to_string(&reprint)?;
            print = reprint;
            let _ = &print;
            g
        }
        Err(e) => return Err(e.into()),
    };
    let mut processor = GCodeProcessor::new();
    // The estimator must be given the printer's `machine_max_*` envelope before it
    // replays the file, exactly as `DoExport::init_gcode_processor` does upstream;
    // without it every move is planned against default limits. Measured on
    // OrcaSlicer's own M1-P1 file: 804.6 s unconfigured against 917.9 s configured,
    // where that file's own header says 926 s.
    crate::gcode::export::init_gcode_processor(&gcode, &mut processor);
    // `GCodeProcessor::s_IsBBLPrinter = print->is_BBL_printer();` (GCode.cpp:1814).
    // The CONFIG_BLOCK cannot carry it: `append_full_config` drops
    // `printer_model`, so the footer-derived default is always "not BBL" and
    // the processor would look for the other reserved-tag set than the one the
    // exporter wrote.
    processor.is_bbl_printer = print.is_bbl_printer();
    processor.process_buffer(&gcode);
    processor.finalize();

    // `m_processor.finalize(true)` (GCode.cpp:2136): the processor's own
    // post-process pass, which rewrites the file it was handed. It has to run
    // *before* the file is written and before the post-write script chain --
    // upstream's order is `do_export` -> `finalize(true)` ->
    // `BackgroundSlicingProcess` running `post_process`. This path used to write
    // the file first, so the two `file_start_gcode` tags (`@PRINT_TIME_SEC@`,
    // `@USED_FILAMENT_LENGTH@`), the `_GP_*_PLACEHOLDER` lines and the `M73`
    // progress lines never reached the CLI's output file at all: the
    // substitution ran against a buffer that was already on disk, or not at all.
    processor.run_post_process(&mut gcode);

    let gcode_path = match &req.gcode_output {
        Some(p) => {
            if let Some(dir) = p.parent() {
                if !dir.as_os_str().is_empty() {
                    std::fs::create_dir_all(dir)?;
                }
            }
            std::fs::write(p, gcode.as_bytes())?;
            // The post-write chain, the same one `GCodeGenerator::do_export`
            // runs. This path writes its own file rather than calling
            // `do_export` (it has to be able to re-export with the custom
            // templates blanked, above), so without this call
            // `gcode/post_processor.rs` is unreachable in production: neither
            // `post_process` nor `gcode_add_line_number` ever runs.
            //
            // `false` is the script opt-in, and it stays `false`: `post_process`
            // spawns a user-configured executable and the CLI exposes no flag to
            // allow it. The scripts are still *collected* and reported by
            // `run_post_process_scripts`; only the spawn is withheld.
            crate::gcode::export::post_process_gcode_file(
                p,
                &p.to_string_lossy(),
                print.full_print_config(),
                false,
            )?;
            Some(p.clone())
        }
        None => None,
    };

    let result: GCodeProcessorResult = processor.result().clone();

    // 8. Statistics.
    let stats = result.print_statistics.mode(ETimeMode::Normal);
    // Report the MODEL time, not the whole-file time. The oracle's
    // `; model printing time:` is `total - prepare`, and the prepare stage is the
    // printer's warm-up sequence in the custom start G-code (~377 s on the BBL
    // fixtures) which is constant per machine and has nothing to do with the model.
    // Billing it to the model added that constant to every case and swamped the
    // short prints.
    let print_time_seconds = (stats.time - stats.prepare_time) as f64;
    let total_time_seconds = stats.time as f64;

    // MEASUREMENT NOTE: `layers_times.len()` is the *estimator's* layer count,
    // derived from Z changes in the emitted G-code, whereas the oracle's
    // `; total layer number:` is a *slicer*-side count. Those two can legitimately
    // disagree -- OrcaSlicer's own spiral-vase output emits its final layer twice,
    // so its header says 201 where its layer-change tags say 200 -- so we report
    // the tag count and surface any disagreement as a warning rather than hiding it.
    // (Historical note: this comment used to say the exporter emitted no Z moves at
    // all. That was true before wave 6 and is not any more; the ladder now rises
    // once per layer.)
    let emitted_layers = gcode
        .lines()
        .filter(|l| {
            let t = l.trim();
            t == ";LAYER_CHANGE" || t == "; CHANGE_LAYER"
        })
        .count();
    let estimator_layers = stats.layers_times.len();
    let layer_count = emitted_layers;
    if emitted_layers != estimator_layers {
        warnings.push(format!(
            "layer count disagreement: {emitted_layers} layer-change tags emitted but the \
             G-code processor timed {estimator_layers} layer(s); the exported G-code contains \
             no Z moves"
        ));
    }

    // Per extruder, with that filament's own diameter and density (a
    // single-filament print has only extruder 0, so this is the plain total).
    let at = |values: &[f32], id: usize, fallback: f64| -> f64 {
        values
            .get(id)
            .or(values.first())
            .map(|d| *d as f64)
            .filter(|d| *d > 0.0)
            .unwrap_or(fallback)
    };
    let mut volume_mm3 = 0.0;
    let mut filament_used_mm = 0.0;
    let mut filament_used_g = 0.0;
    let mut filament_used_mm_per_extruder = Vec::new();
    for (&id, &volume) in &result.print_statistics.total_volumes_per_extruder {
        let diameter = at(&result.filament_diameters, id, FALLBACK_FILAMENT_DIAMETER_MM);
        let density = at(&result.filament_densities, id, FALLBACK_FILAMENT_DENSITY);
        let area = std::f64::consts::PI * (diameter * 0.5) * (diameter * 0.5);
        let mm = if area > 0.0 { volume / area } else { 0.0 };
        volume_mm3 += volume;
        filament_used_mm += mm;
        filament_used_g += volume / 1000.0 * density;
        filament_used_mm_per_extruder.push((id, mm));
    }
    let filament_used_cm3 = volume_mm3 / 1000.0;
    let tool_changes = result.print_statistics.total_filament_changes as usize;

    for w in &result.warnings {
        warnings.push(w.msg.clone());
    }
    if layer_count == 0 {
        warnings.push("the G-code processor reported zero layers".into());
    }

    if req.verbose {
        eprintln!(
            "slic3d: {layer_count} layers, {print_time_seconds:.0}s, \
             {filament_used_mm:.2}mm filament"
        );
    }

    Ok(Response {
        print_time_seconds,
        total_time_seconds,
        filament_used_mm,
        filament_used_g,
        filament_used_cm3,
        filament_used_mm_per_extruder,
        tool_changes,
        layer_count,
        bounding_box: bbox,
        gcode_path,
        warnings,
    })
}

/// `Print::is_BBL_printer()`, set the way OrcaSlicer's CLI sets it
/// (OrcaSlicer.cpp:5889-5904): from `printer_model` when the config has one,
/// otherwise from the loaded printer preset's name (`new_printer_name`, the
/// machine profile's `name`). `compare(0, 9, "Bambu Lab") == 0` is a prefix test.
///
/// The GUI uses `PresetBundle::is_bbl_vendor()` instead, which is the vendor
/// type of the selected preset; for the vendor profiles that ship with OrcaSlicer
/// the two agree.
pub fn is_bbl_vendor_preset(config: &DynamicPrintConfig, machine_profile: &Path) -> bool {
    let printer_model = match config.option("printer_model") {
        Some(ConfigOption::String(s)) => s.as_str(),
        _ => "",
    };
    if !printer_model.is_empty() {
        return printer_model.starts_with("Bambu Lab");
    }
    std::fs::read_to_string(machine_profile)
        .ok()
        .and_then(|text| serde_json::from_str::<serde_json::Value>(&text).ok())
        .and_then(|v| {
            v.get("name")
                .and_then(|n| n.as_str())
                .map(|n| n.starts_with("Bambu Lab"))
        })
        .unwrap_or(false)
}

/// The wrapper retries with supports when `process()` fails because a region
/// floats in mid-air. Upstream phrases that failure several ways depending on
/// which step raised it.
fn is_floating_regions_error(msg: &str) -> bool {
    let m = msg.to_ascii_lowercase();
    m.contains("floating") || m.contains("hangs in the air") || m.contains("support")
}

/// The keys blanked by the custom-template fallback in step 7.
const CUSTOM_GCODE_KEYS: &[&str] = &[
    "machine_start_gcode",
    "machine_end_gcode",
    "before_layer_change_gcode",
    "layer_change_gcode",
    "change_filament_gcode",
    "machine_pause_gcode",
    "template_custom_gcode",
    "printing_by_object_gcode",
    "time_lapse_gcode",
];

/// `GCode::_do_export` collects every template that failed to render and throws
/// one aggregated error with this prefix.
fn is_custom_gcode_template_error(msg: &str) -> bool {
    msg.contains("Failed to process the custom G-code template")
}

#[cfg(test)]
mod preset_identity_tests {
    use super::*;

    fn root() -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures/accuracy_validation/profiles")
    }

    fn strings(cfg: &DynamicPrintConfig, key: &str) -> Vec<String> {
        match cfg.option(key) {
            Some(ConfigOption::Strings(v)) => v.clone(),
            other => panic!("{key}: {other:?}"),
        }
    }

    #[test]
    fn the_loaded_presets_name_themselves_in_the_config() {
        let r = root();
        let cfg = build_config(
            &r.join("machine/Bambu_Lab_P1S_0.4_nozzle.json"),
            &r.join("process/0.20mm_Standard_BBL_X1C.json"),
            &r.join("filament/Generic_PLA_System.json"),
        )
        .expect("the P1 trio loads");
        assert_eq!(
            cfg.option("printer_settings_id"),
            Some(&ConfigOption::String("Bambu Lab P1S 0.4 nozzle".into()))
        );
        assert_eq!(
            cfg.option("print_settings_id"),
            Some(&ConfigOption::String("0.20mm Standard @BBL X1C".into()))
        );
        assert_eq!(strings(&cfg, "filament_settings_id"), ["Generic PLA @System"]);
        assert_eq!(strings(&cfg, "filament_ids"), ["OGFL99"]);
        // The process preset's list, not the filament's (which comes later and
        // carries its own `compatible_printers`).
        assert!(strings(&cfg, "print_compatible_printers").contains(&"Bambu Lab P1S 0.4 nozzle".to_string()));
        assert_eq!(
            cfg.option("filament_self_index"),
            Some(&ConfigOption::ints(vec![1]))
        );
        for erased in [
            "compatible_printers",
            "compatible_printers_condition",
            "compatible_prints",
            "inherits",
        ] {
            assert!(cfg.option(erased).is_none(), "{erased} should be erased");
        }
        // `printer_model` is an ordinary printer option and stays.
        assert_eq!(
            cfg.option("printer_model"),
            Some(&ConfigOption::String("Bambu Lab P1S".into()))
        );
    }

    #[test]
    fn a_second_filament_gets_its_own_name_and_index() {
        let r = root();
        let cfg = build_config_multi(
            &r.join("machine/Bambu_Lab_P1S_0.4_nozzle.json"),
            &r.join("process/0.20mm_Standard_BBL_X1C.json"),
            &[
                r.join("filament/Generic_PLA_System.json"),
                r.join("filament/F1_flow_ratio_0.95.json"),
            ],
            &[],
        )
        .expect("two filaments load");
        assert_eq!(
            strings(&cfg, "filament_settings_id"),
            ["Generic PLA @System", "F1 FlowRatio 0.95 @P1S"]
        );
        // F1 names no `filament_id` of its own.
        assert_eq!(strings(&cfg, "filament_ids"), ["OGFL99", ""]);
        assert_eq!(
            cfg.option("filament_self_index"),
            Some(&ConfigOption::ints(vec![1, 2]))
        );
    }

    /// `build_config_multi` must *carry* the colour-derived flush matrix, not
    /// merely be able to compute one. `flush_vol_calc::oracle_tests` pins the
    /// computation against both wipe-tower oracles; this pins the wiring.
    #[test]
    fn two_filaments_get_the_colour_derived_flush_matrix() {
        let p = root();
        let filament = p.join("filament/Generic_PLA.json");
        let build = |overrides: &[(String, String)]| {
            build_config_multi(
                &p.join("machine/Bambu_Lab_P1S_0.4_nozzle.json"),
                &p.join("process/0.20mm_Standard_BBL_X1C.json"),
                &[filament.clone(), filament.clone()],
                overrides,
            )
            .expect("two filaments load")
        };
        let matrix = |cfg: &DynamicPrintConfig| match cfg.option("flush_volumes_matrix") {
            Some(ConfigOption::Floats { values, .. }) => values.clone(),
            other => panic!("{other:?}"),
        };

        // Two distinct colours: the matrix is the one OrcaSlicer derives, which
        // `flush_vol_calc::oracle_tests` pins at `[0, 214, 400, 0]` for this
        // printer against the P1S oracle's footer.
        let colours = [("filament_colour".to_string(), "#F2754E;#FF0000".to_string())];
        let m = matrix(&build(&colours));
        assert_eq!(m.len(), 4, "2x2 for two filaments: {m:?}");
        assert_eq!(
            m.iter().map(|v| v.round()).collect::<Vec<_>>(),
            vec![0.0, 214.0, 400.0, 0.0],
            "{m:?}"
        );

        // An explicit `--set` is this port's stand-in for a project's own
        // matrix and still wins, because the computation runs before the
        // override loop.
        let overridden = build(&[
            colours[0].clone(),
            ("flush_volumes_matrix".to_string(), "0,7,8,0".to_string()),
        ]);
        assert_eq!(matrix(&overridden), vec![0.0, 7.0, 8.0, 0.0]);
    }
}
