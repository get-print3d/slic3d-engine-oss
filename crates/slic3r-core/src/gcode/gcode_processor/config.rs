//! Configuration inputs of the G-code processor.
//!
//! Upstream `GCodeProcessor::apply_config` reads from `PrintConfig` (pipeline
//! path) or from a `DynamicPrintConfig` loaded out of the G-code footer
//! (viewer path). The `config` / `print_config` modules are ported
//! concurrently, so this file defines a plain [`GCodeProcessorConfig`] that
//! holds exactly the option values those two overloads consume, together with
//! a parser for OrcaSlicer's `; CONFIG_BLOCK_START ... ; CONFIG_BLOCK_END`
//! footer (`ConfigBase::load_from_gcode_file`, restricted to the keys used
//! here). A later wave adds `From<&PrintConfig>`.

use crate::point::Vec2d;

/// `GCodeFlavor` (libslic3r/PrintConfig.hpp), same variant order.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(u8)]
pub enum GCodeFlavor {
    #[default]
    MarlinLegacy,
    Klipper,
    RepRapFirmware,
    MarlinFirmware,
    RepRapSprinter,
    Repetier,
    Teacup,
    MakerWare,
    Sailfish,
    Mach3,
    Machinekit,
    Smoothie,
    NoExtrusion,
}

impl GCodeFlavor {
    /// Config key -> flavor (`s_keys_map_GCodeFlavor`).
    pub fn from_key(key: &str) -> Option<GCodeFlavor> {
        Some(match key {
            "marlin" => GCodeFlavor::MarlinLegacy,
            "reprap" => GCodeFlavor::RepRapSprinter,
            "reprapfirmware" => GCodeFlavor::RepRapFirmware,
            "repetier" => GCodeFlavor::Repetier,
            "teacup" => GCodeFlavor::Teacup,
            "makerware" => GCodeFlavor::MakerWare,
            "marlin2" => GCodeFlavor::MarlinFirmware,
            "sailfish" => GCodeFlavor::Sailfish,
            "klipper" => GCodeFlavor::Klipper,
            "smoothie" => GCodeFlavor::Smoothie,
            "mach3" => GCodeFlavor::Mach3,
            "machinekit" => GCodeFlavor::Machinekit,
            "no-extrusion" => GCodeFlavor::NoExtrusion,
            _ => return None,
        })
    }

    pub fn key(self) -> &'static str {
        match self {
            GCodeFlavor::MarlinLegacy => "marlin",
            GCodeFlavor::RepRapSprinter => "reprap",
            GCodeFlavor::RepRapFirmware => "reprapfirmware",
            GCodeFlavor::Repetier => "repetier",
            GCodeFlavor::Teacup => "teacup",
            GCodeFlavor::MakerWare => "makerware",
            GCodeFlavor::MarlinFirmware => "marlin2",
            GCodeFlavor::Sailfish => "sailfish",
            GCodeFlavor::Klipper => "klipper",
            GCodeFlavor::Smoothie => "smoothie",
            GCodeFlavor::Mach3 => "mach3",
            GCodeFlavor::Machinekit => "machinekit",
            GCodeFlavor::NoExtrusion => "no-extrusion",
        }
    }

    /// `GCodeWriter::supports_separate_travel_acceleration` (GCodeWriter.cpp);
    /// duplicated here until `gcode_writer` is ported.
    pub fn supports_separate_travel_acceleration(self) -> bool {
        matches!(
            self,
            GCodeFlavor::Repetier | GCodeFlavor::MarlinFirmware | GCodeFlavor::RepRapFirmware
        )
    }
}

/// `NozzleType` (PrintConfig.hpp).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(u8)]
pub enum NozzleType {
    #[default]
    Undefine,
    HardenedSteel,
    StainlessSteel,
    TungstenCarbide,
    Brass,
}

impl NozzleType {
    pub fn from_key(key: &str) -> NozzleType {
        match key {
            "hardened_steel" => NozzleType::HardenedSteel,
            "stainless_steel" => NozzleType::StainlessSteel,
            "tungsten_carbide" => NozzleType::TungstenCarbide,
            "brass" => NozzleType::Brass,
            _ => NozzleType::Undefine,
        }
    }

    /// `Print::get_hrc_by_nozzle_type`, with the table of
    /// `resources/info/nozzle_info.json` embedded.
    pub fn hrc(self) -> i32 {
        match self {
            NozzleType::HardenedSteel => 55,
            NozzleType::StainlessSteel => 20,
            NozzleType::TungstenCarbide => 85,
            NozzleType::Brass => 2,
            NozzleType::Undefine => 0,
        }
    }
}

/// `BedType` (PrintConfig.hpp).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(u8)]
pub enum BedType {
    Default = 0,
    PC,
    EP,
    PEI,
    PTE,
    PCT,
    SuperTack,
    #[default]
    Count,
}

impl BedType {
    pub fn from_key(key: &str) -> BedType {
        match key {
            "Default Plate" => BedType::Default,
            "Supertack Plate" => BedType::SuperTack,
            "Cool Plate" => BedType::PC,
            "Engineering Plate" => BedType::EP,
            "High Temp Plate" => BedType::PEI,
            "Textured PEI Plate" => BedType::PTE,
            "Textured Cool Plate" => BedType::PCT,
            _ => BedType::Count,
        }
    }
}

/// `MachineEnvelopeConfig` (PrintConfig.hpp): the firmware limits, two values
/// per option (normal, stealth) as `ConfigOptionFloats`.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct MachineEnvelopeConfig {
    pub machine_max_acceleration_x: Vec<f64>,
    pub machine_max_acceleration_y: Vec<f64>,
    pub machine_max_acceleration_z: Vec<f64>,
    pub machine_max_acceleration_e: Vec<f64>,
    pub machine_max_acceleration_extruding: Vec<f64>,
    pub machine_max_acceleration_retracting: Vec<f64>,
    pub machine_max_acceleration_travel: Vec<f64>,
    pub machine_max_speed_x: Vec<f64>,
    pub machine_max_speed_y: Vec<f64>,
    pub machine_max_speed_z: Vec<f64>,
    pub machine_max_speed_e: Vec<f64>,
    pub machine_max_jerk_x: Vec<f64>,
    pub machine_max_jerk_y: Vec<f64>,
    pub machine_max_jerk_z: Vec<f64>,
    pub machine_max_jerk_e: Vec<f64>,
    pub machine_max_junction_deviation: Vec<f64>,
    pub machine_min_extruding_rate: Vec<f64>,
    pub machine_min_travel_rate: Vec<f64>,
}

/// Everything `GCodeProcessor::apply_config` (both overloads) and
/// `GCodeReader::apply_config` read. Vector options keep upstream
/// `ConfigOptionVector::get_at` semantics (index, else first value).
#[derive(Debug, Clone, PartialEq)]
pub struct GCodeProcessorConfig {
    pub gcode_flavor: GCodeFlavor,
    /// Stand-in for the process-global `GCodeProcessor::s_IsBBLPrinter`
    /// (upstream sets it from `Print::is_BBL_printer()` before export). It
    /// selects the reserved comment tag set (`; FEATURE: ` vs `;TYPE:`) and
    /// the header time format. Defaults to `true` like the upstream static.
    pub is_bbl_printer: bool,
    pub single_extruder_multi_material: bool,
    pub silent_mode: bool,
    pub disable_m73: bool,
    pub printer_notes: String,
    pub printer_model: String,
    pub preheat_time: f64,
    pub preheat_steps: i32,

    // filaments
    pub filament_diameter: Vec<f64>,
    pub filament_density: Vec<f64>,
    pub filament_cost: Vec<f64>,
    pub filament_type: Vec<String>,
    pub filament_colour: Vec<String>,
    pub filament_is_support: Vec<bool>,
    pub filament_settings_id: Vec<String>,
    pub required_nozzle_hrc: Vec<i32>,
    pub temperature_vitrification: Vec<i32>,
    pub nozzle_temperature: Vec<i32>,
    pub nozzle_temperature_initial_layer: Vec<i32>,
    /// 1-based extruder index per filament (`filament_map`).
    pub filament_map: Vec<i32>,
    pub master_extruder_id: i32,

    // extruders / nozzles
    pub extruder_offset: Vec<Vec2d>,
    pub nozzle_diameter: Vec<f64>,
    pub nozzle_volume: Vec<f64>,
    pub nozzle_type: Vec<NozzleType>,
    pub nozzle_hrc: i32,
    pub physical_extruder_map: Vec<i32>,

    // bed
    pub printable_area: Vec<Vec2d>,
    pub bed_exclude_area: Vec<Vec2d>,
    pub wrapping_exclude_area: Vec<Vec2d>,
    pub printable_height: f64,
    pub curr_bed_type: BedType,

    // machine limits and times
    pub machine_limits: MachineEnvelopeConfig,
    pub machine_load_filament_time: f64,
    pub machine_unload_filament_time: f64,
    pub machine_tool_change_time: f64,

    // print
    pub initial_layer_print_height: f64,
    pub layer_height: f64,
    pub spiral_mode: bool,
    pub has_scarf_joint_seam: bool,
    pub manual_filament_change: bool,
    pub z_offset: f64,
    pub use_relative_e_distances: bool,
    pub retraction_length: Vec<f64>,
    pub retraction_speed: Vec<f64>,
    pub deretraction_speed: Vec<f64>,
    pub retract_restart_extra: Vec<f64>,
    pub wipe_tower_x: Vec<f64>,
    pub wipe_tower_y: Vec<f64>,

    // ids
    pub print_settings_id: String,
    pub printer_settings_id: String,
}

impl Default for GCodeProcessorConfig {
    /// Defaults follow `FullPrintConfig::defaults()` for the options used here.
    fn default() -> Self {
        Self {
            gcode_flavor: GCodeFlavor::MarlinLegacy,
            is_bbl_printer: true,
            single_extruder_multi_material: false,
            silent_mode: false,
            disable_m73: false,
            printer_notes: String::new(),
            printer_model: String::new(),
            preheat_time: 0.0,
            preheat_steps: 1,
            filament_diameter: vec![1.75],
            filament_density: vec![1.24],
            filament_cost: vec![20.0],
            filament_type: vec!["PLA".to_string()],
            filament_colour: vec!["#F2754E".to_string()],
            filament_is_support: vec![false],
            filament_settings_id: vec![String::new()],
            required_nozzle_hrc: vec![0],
            temperature_vitrification: vec![0],
            nozzle_temperature: vec![220],
            nozzle_temperature_initial_layer: vec![220],
            filament_map: vec![1],
            master_extruder_id: 1,
            extruder_offset: vec![Vec2d::new(0.0, 0.0)],
            nozzle_diameter: vec![0.4],
            nozzle_volume: vec![0.0],
            nozzle_type: vec![NozzleType::Undefine],
            nozzle_hrc: 0,
            physical_extruder_map: vec![0],
            printable_area: vec![
                Vec2d::new(0.0, 0.0),
                Vec2d::new(200.0, 0.0),
                Vec2d::new(200.0, 200.0),
                Vec2d::new(0.0, 200.0),
            ],
            bed_exclude_area: Vec::new(),
            wrapping_exclude_area: Vec::new(),
            printable_height: 100.0,
            curr_bed_type: BedType::Count,
            machine_limits: MachineEnvelopeConfig {
                machine_max_acceleration_x: vec![500.0, 1000.0],
                machine_max_acceleration_y: vec![500.0, 1000.0],
                machine_max_acceleration_z: vec![100.0, 200.0],
                machine_max_acceleration_e: vec![5000.0, 5000.0],
                machine_max_acceleration_extruding: vec![1500.0, 1250.0],
                machine_max_acceleration_retracting: vec![1500.0, 1250.0],
                machine_max_acceleration_travel: vec![1500.0, 1250.0],
                machine_max_speed_x: vec![500.0, 200.0],
                machine_max_speed_y: vec![500.0, 200.0],
                machine_max_speed_z: vec![12.0, 12.0],
                machine_max_speed_e: vec![120.0, 120.0],
                machine_max_jerk_x: vec![10.0, 10.0],
                machine_max_jerk_y: vec![10.0, 10.0],
                machine_max_jerk_z: vec![0.2, 0.4],
                machine_max_jerk_e: vec![2.5, 2.5],
                machine_max_junction_deviation: vec![0.0],
                machine_min_extruding_rate: vec![0.0, 0.0],
                machine_min_travel_rate: vec![0.0, 0.0],
            },
            machine_load_filament_time: 0.0,
            machine_unload_filament_time: 0.0,
            machine_tool_change_time: 0.0,
            initial_layer_print_height: 0.2,
            layer_height: 0.2,
            spiral_mode: false,
            has_scarf_joint_seam: false,
            manual_filament_change: false,
            z_offset: 0.0,
            use_relative_e_distances: false,
            retraction_length: vec![0.8],
            retraction_speed: vec![30.0],
            deretraction_speed: vec![0.0],
            retract_restart_extra: vec![0.0],
            wipe_tower_x: vec![165.0],
            wipe_tower_y: vec![250.0],
            print_settings_id: String::new(),
            printer_settings_id: String::new(),
        }
    }
}

/// `is_XL_printer(cfg)` (PrintConfig.cpp).
pub fn is_xl_printer(printer_notes: &str) -> bool {
    printer_notes.contains("PRINTER_VENDOR_PRUSA3D") && printer_notes.contains("PRINTER_MODEL_XL")
}

// ---------------------------------------------------------------------------
// Footer parsing
// ---------------------------------------------------------------------------

/// `unescape_string_cstyle` (Config.cpp).
pub fn unescape_string_cstyle(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    let mut it = s.chars();
    while let Some(c) = it.next() {
        if c == '\\' {
            match it.next() {
                None => break,
                Some('r') => out.push('\r'),
                Some('n') => out.push('\n'),
                Some(o) => out.push(o),
            }
        } else {
            out.push(c);
        }
    }
    out
}

/// `unescape_strings_cstyle` (Config.cpp): a `;`-separated list where items
/// may be double-quoted with C-style escapes.
pub fn unescape_strings_cstyle(s: &str) -> Vec<String> {
    let mut out = Vec::new();
    if s.is_empty() {
        return out;
    }
    let b = s.as_bytes();
    let mut i = 0usize;
    loop {
        // Skip white spaces.
        while i < b.len() && (b[i] == b' ' || b[i] == b'\t') {
            i += 1;
        }
        if i == b.len() {
            break;
        }
        let mut buf = Vec::new();
        if b[i] == b'"' {
            // Quoted string.
            i += 1;
            loop {
                if i == b.len() {
                    // unterminated: keep what we have
                    break;
                }
                let c = b[i];
                if c == b'"' {
                    i += 1;
                    break;
                }
                if c == b'\\' {
                    i += 1;
                    if i == b.len() {
                        break;
                    }
                    match b[i] {
                        b'r' => buf.push(b'\r'),
                        b'n' => buf.push(b'\n'),
                        o => buf.push(o),
                    }
                } else {
                    buf.push(c);
                }
                i += 1;
            }
            out.push(String::from_utf8_lossy(&buf).into_owned());
            // Skip white spaces, expect ';' or end.
            while i < b.len() && (b[i] == b' ' || b[i] == b'\t') {
                i += 1;
            }
            if i == b.len() {
                break;
            }
            if b[i] == b';' {
                i += 1;
            }
        } else {
            // Unquoted string: up to ';'.
            while i < b.len() && b[i] != b';' {
                buf.push(b[i]);
                i += 1;
            }
            out.push(String::from_utf8_lossy(&buf).into_owned());
            if i == b.len() {
                break;
            }
            i += 1; // skip ';'
        }
    }
    out
}

fn parse_f64_list(v: &str) -> Vec<f64> {
    v.split(',')
        .map(|s| s.trim())
        .filter(|s| !s.is_empty())
        .filter_map(|s| s.trim_end_matches('%').parse::<f64>().ok())
        .collect()
}

fn parse_i32_list(v: &str) -> Vec<i32> {
    v.split(',')
        .map(|s| s.trim())
        .filter(|s| !s.is_empty())
        .filter_map(|s| s.parse::<f64>().ok().map(|f| f as i32))
        .collect()
}

fn parse_bool_list(v: &str) -> Vec<bool> {
    v.split(',')
        .map(|s| s.trim())
        .filter(|s| !s.is_empty())
        .map(|s| s == "1" || s.eq_ignore_ascii_case("true"))
        .collect()
}

fn parse_bool(v: &str) -> bool {
    let t = v.trim();
    t == "1" || t.eq_ignore_ascii_case("true")
}

fn parse_f64(v: &str) -> Option<f64> {
    v.trim().trim_end_matches('%').parse::<f64>().ok()
}

/// `ConfigOptionPoints::deserialize`: `x0xy0,x1xy1,...`.
fn parse_points(v: &str) -> Vec<Vec2d> {
    let mut out = Vec::new();
    for item in v.split(',') {
        let item = item.trim();
        if item.is_empty() {
            continue;
        }
        let mut parts = item.splitn(2, 'x');
        let x = parts.next().and_then(|s| s.trim().parse::<f64>().ok());
        let y = parts.next().and_then(|s| s.trim().parse::<f64>().ok());
        if let (Some(x), Some(y)) = (x, y) {
            out.push(Vec2d::new(x, y));
        }
    }
    out
}

/// A single string option (`ConfigOptionString::deserialize`): quoted values
/// are unescaped, otherwise taken verbatim.
fn parse_string(v: &str) -> String {
    let t = v.trim();
    if t.len() >= 2 && t.starts_with('"') && t.ends_with('"') {
        unescape_string_cstyle(&t[1..t.len() - 1])
    } else {
        unescape_string_cstyle(t)
    }
}

/// Extracts the `key = value` pairs of the `; CONFIG_BLOCK_START` ...
/// `; CONFIG_BLOCK_END` block. If no block markers are present, every
/// `; key = value` line of the buffer is considered (legacy layout).
pub fn extract_config_block(gcode: &str) -> Vec<(String, String)> {
    let mut pairs = Vec::new();
    let has_block = gcode.contains("; CONFIG_BLOCK_START");
    let mut inside = !has_block;
    for line in gcode.lines() {
        let line = line.trim_end_matches('\r');
        if has_block {
            if line.starts_with("; CONFIG_BLOCK_START") {
                inside = true;
                continue;
            }
            if line.starts_with("; CONFIG_BLOCK_END") {
                break;
            }
            if !inside {
                continue;
            }
        }
        if line.len() < 4 || !line.starts_with("; ") {
            continue;
        }
        let body = &line[2..];
        let Some(sep) = body.find(" = ") else {
            continue;
        };
        let key = &body[..sep];
        if key.is_empty()
            || !key.as_bytes()[0].is_ascii_alphabetic()
            || !key.bytes().all(|c| c.is_ascii_alphanumeric() || c == b'_')
        {
            continue;
        }
        pairs.push((key.to_string(), body[sep + 3..].to_string()));
    }
    pairs
}

impl GCodeProcessorConfig {
    /// Builds a config from an OrcaSlicer G-code buffer containing a
    /// `; CONFIG_BLOCK_START` footer. Unknown keys are ignored; keys that are
    /// missing keep their defaults.
    pub fn from_gcode_footer(gcode: &str) -> GCodeProcessorConfig {
        let mut cfg = GCodeProcessorConfig::default();
        cfg.apply_config_from_gcode_footer(gcode);
        cfg
    }

    /// Applies the footer key/value pairs of `gcode` onto `self`.
    pub fn apply_config_from_gcode_footer(&mut self, gcode: &str) {
        for (key, value) in extract_config_block(gcode) {
            self.apply_key_value(&key, &value);
        }
        // `s_IsBBLPrinter` is not a config option; upstream derives it from
        // the vendor of the selected printer preset.
        self.is_bbl_printer = self.printer_model.starts_with("Bambu Lab");
    }

    /// Applies one `key = value` pair (footer syntax). Returns true if the key
    /// is one of the options consumed by the processor.
    pub fn apply_key_value(&mut self, key: &str, value: &str) -> bool {
        let ml = &mut self.machine_limits;
        match key {
            "gcode_flavor" => {
                if let Some(f) = GCodeFlavor::from_key(value.trim()) {
                    self.gcode_flavor = f;
                }
            }
            "single_extruder_multi_material" => self.single_extruder_multi_material = parse_bool(value),
            "silent_mode" => self.silent_mode = parse_bool(value),
            "disable_m73" => self.disable_m73 = parse_bool(value),
            "printer_notes" => self.printer_notes = parse_string(value),
            "printer_model" => self.printer_model = parse_string(value),
            "preheat_time" => self.preheat_time = parse_f64(value).unwrap_or(self.preheat_time),
            "preheat_steps" => {
                self.preheat_steps = parse_f64(value).map(|v| v as i32).unwrap_or(self.preheat_steps)
            }
            "filament_diameter" => self.filament_diameter = parse_f64_list(value),
            "filament_density" => self.filament_density = parse_f64_list(value),
            "filament_cost" => self.filament_cost = parse_f64_list(value),
            "filament_type" => self.filament_type = unescape_strings_cstyle(value),
            "filament_colour" => self.filament_colour = unescape_strings_cstyle(value),
            "filament_is_support" => self.filament_is_support = parse_bool_list(value),
            "filament_settings_id" => self.filament_settings_id = unescape_strings_cstyle(value),
            "required_nozzle_HRC" => self.required_nozzle_hrc = parse_i32_list(value),
            "temperature_vitrification" => self.temperature_vitrification = parse_i32_list(value),
            "nozzle_temperature" => self.nozzle_temperature = parse_i32_list(value),
            "nozzle_temperature_initial_layer" => {
                self.nozzle_temperature_initial_layer = parse_i32_list(value)
            }
            "filament_map" => self.filament_map = parse_i32_list(value),
            "master_extruder_id" => self.master_extruder_id = parse_f64(value).map(|v| v as i32).unwrap_or(1),
            "extruder_offset" => self.extruder_offset = parse_points(value),
            "nozzle_diameter" => self.nozzle_diameter = parse_f64_list(value),
            "nozzle_volume" => self.nozzle_volume = parse_f64_list(value),
            "nozzle_type" => {
                self.nozzle_type = unescape_strings_cstyle(value)
                    .iter()
                    .flat_map(|s| s.split(','))
                    .map(|s| NozzleType::from_key(s.trim()))
                    .collect()
            }
            "nozzle_hrc" => self.nozzle_hrc = parse_f64(value).map(|v| v as i32).unwrap_or(0),
            "physical_extruder_map" => self.physical_extruder_map = parse_i32_list(value),
            "printable_area" => self.printable_area = parse_points(value),
            "bed_exclude_area" => self.bed_exclude_area = parse_points(value),
            "wrapping_exclude_area" => self.wrapping_exclude_area = parse_points(value),
            "printable_height" => self.printable_height = parse_f64(value).unwrap_or(self.printable_height),
            "curr_bed_type" => self.curr_bed_type = BedType::from_key(value.trim()),
            "machine_max_acceleration_x" => ml.machine_max_acceleration_x = parse_f64_list(value),
            "machine_max_acceleration_y" => ml.machine_max_acceleration_y = parse_f64_list(value),
            "machine_max_acceleration_z" => ml.machine_max_acceleration_z = parse_f64_list(value),
            "machine_max_acceleration_e" => ml.machine_max_acceleration_e = parse_f64_list(value),
            "machine_max_acceleration_extruding" => {
                ml.machine_max_acceleration_extruding = parse_f64_list(value)
            }
            "machine_max_acceleration_retracting" => {
                ml.machine_max_acceleration_retracting = parse_f64_list(value)
            }
            "machine_max_acceleration_travel" => ml.machine_max_acceleration_travel = parse_f64_list(value),
            "machine_max_speed_x" => ml.machine_max_speed_x = parse_f64_list(value),
            "machine_max_speed_y" => ml.machine_max_speed_y = parse_f64_list(value),
            "machine_max_speed_z" => ml.machine_max_speed_z = parse_f64_list(value),
            "machine_max_speed_e" => ml.machine_max_speed_e = parse_f64_list(value),
            "machine_max_jerk_x" => ml.machine_max_jerk_x = parse_f64_list(value),
            "machine_max_jerk_y" => ml.machine_max_jerk_y = parse_f64_list(value),
            "machine_max_jerk_z" => ml.machine_max_jerk_z = parse_f64_list(value),
            "machine_max_jerk_e" => ml.machine_max_jerk_e = parse_f64_list(value),
            "machine_max_junction_deviation" => ml.machine_max_junction_deviation = parse_f64_list(value),
            "machine_min_extruding_rate" => ml.machine_min_extruding_rate = parse_f64_list(value),
            "machine_min_travel_rate" => ml.machine_min_travel_rate = parse_f64_list(value),
            "machine_load_filament_time" => self.machine_load_filament_time = parse_f64(value).unwrap_or(0.0),
            "machine_unload_filament_time" => {
                self.machine_unload_filament_time = parse_f64(value).unwrap_or(0.0)
            }
            "machine_tool_change_time" => self.machine_tool_change_time = parse_f64(value).unwrap_or(0.0),
            "initial_layer_print_height" => {
                self.initial_layer_print_height = parse_f64(value).unwrap_or(self.initial_layer_print_height)
            }
            "layer_height" => self.layer_height = parse_f64(value).unwrap_or(self.layer_height),
            "spiral_mode" => self.spiral_mode = parse_bool(value),
            "has_scarf_joint_seam" => self.has_scarf_joint_seam = parse_bool(value),
            "manual_filament_change" => self.manual_filament_change = parse_bool(value),
            "z_offset" => self.z_offset = parse_f64(value).unwrap_or(0.0),
            "use_relative_e_distances" => self.use_relative_e_distances = parse_bool(value),
            "retraction_length" => self.retraction_length = parse_f64_list(value),
            "retraction_speed" => self.retraction_speed = parse_f64_list(value),
            "deretraction_speed" => self.deretraction_speed = parse_f64_list(value),
            "retract_restart_extra" => self.retract_restart_extra = parse_f64_list(value),
            "wipe_tower_x" => self.wipe_tower_x = parse_f64_list(value),
            "wipe_tower_y" => self.wipe_tower_y = parse_f64_list(value),
            "print_settings_id" => self.print_settings_id = parse_string(value),
            "printer_settings_id" => self.printer_settings_id = parse_string(value),
            _ => return false,
        }
        true
    }

    /// Number of filaments (`filament_diameter.values.size()`).
    pub fn filament_count(&self) -> usize {
        self.filament_diameter.len()
    }

    /// The reader-side subset (`GCodeReader::apply_config`).
    pub fn reader_config(&self) -> super::super::gcode_reader::GCodeReaderConfig {
        super::super::gcode_reader::GCodeReaderConfig {
            use_relative_e_distances: self.use_relative_e_distances,
            retraction_length: self.retraction_length.clone(),
            retraction_speed: self.retraction_speed.clone(),
            deretraction_speed: self.deretraction_speed.clone(),
            retract_restart_extra: self.retract_restart_extra.clone(),
            filament_colour: self.filament_colour.clone(),
            filament_is_support: self.filament_is_support.clone(),
            filament_type: self.filament_type.clone(),
            filament_map: self.filament_map.clone(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_footer_block() {
        let g = "; HEADER_BLOCK_START\n; x\n; HEADER_BLOCK_END\nG1 X1\n; CONFIG_BLOCK_START\n; gcode_flavor = marlin2\n; machine_max_acceleration_x = 20000,20000\n; extruder_offset = 0x2\n; printable_area = 0x0,256x0,256x256,0x256\n; filament_settings_id = \"Generic PLA @System\"\n; filament_colour = #26A69A;#FFFFFF\n; printer_model = Bambu Lab P1S\n; machine_start_gcode = M104 S75\\nG28\n; silent_mode = 1\n; wipe_tower_x = 165.000\n; wipe_tower_x = 165\n; CONFIG_BLOCK_END\n";
        let cfg = GCodeProcessorConfig::from_gcode_footer(g);
        assert_eq!(cfg.gcode_flavor, GCodeFlavor::MarlinFirmware);
        assert_eq!(
            cfg.machine_limits.machine_max_acceleration_x,
            vec![20000.0, 20000.0]
        );
        assert_eq!(cfg.extruder_offset, vec![Vec2d::new(0.0, 2.0)]);
        assert_eq!(cfg.printable_area.len(), 4);
        assert_eq!(cfg.filament_settings_id, vec!["Generic PLA @System".to_string()]);
        assert_eq!(
            cfg.filament_colour,
            vec!["#26A69A".to_string(), "#FFFFFF".to_string()]
        );
        assert!(cfg.is_bbl_printer);
        assert!(cfg.silent_mode);
        assert_eq!(cfg.wipe_tower_x, vec![165.0]);
    }

    #[test]
    fn non_bbl_and_defaults() {
        let cfg = GCodeProcessorConfig::from_gcode_footer(
            "; CONFIG_BLOCK_START\n; printer_model = Creality Ender-3 S1\n; CONFIG_BLOCK_END\n",
        );
        assert!(!cfg.is_bbl_printer);
        assert_eq!(cfg.gcode_flavor, GCodeFlavor::MarlinLegacy);
        assert_eq!(cfg.filament_count(), 1);
        assert_eq!(
            unescape_strings_cstyle("\"a;b\";c"),
            vec!["a;b".to_string(), "c".to_string()]
        );
        assert!(GCodeFlavor::MarlinFirmware.supports_separate_travel_acceleration());
        assert!(!GCodeFlavor::MarlinLegacy.supports_separate_travel_acceleration());
    }
}
