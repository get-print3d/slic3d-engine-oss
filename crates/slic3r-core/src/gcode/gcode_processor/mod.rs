//! Port of libslic3r/GCode/GCodeProcessor.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! The G-code *reading* side of libslic3r: it replays a finished G-code file
//! through a firmware simulation and produces
//!
//! * the print time per [`ETimeMode`] (Normal / Stealth), split per layer, per
//!   [`EMoveType`] and per [`ExtrusionRole`],
//! * the extruded filament volume per extruder (and hence length, weight, cost),
//! * the move list used by the G-code viewer.
//!
//! # Differences from upstream
//!
//! * The configuration comes from the standalone [`config::GCodeProcessorConfig`]
//!   (parsed from the G-code's own `; CONFIG_BLOCK_START` footer) instead of
//!   `PrintConfig` / `DynamicPrintConfig`; a `From<&PrintConfig>` bridge is
//!   added by a later wave. `apply_config` mirrors the `DynamicPrintConfig`
//!   overload, which is the one the standalone (viewer) path uses.
//! * `s_IsBBLPrinter` is a process-global static upstream; here it is the
//!   [`GCodeProcessor::is_bbl_printer`] field, defaulted from the printer model.
//! * `run_post_process()` is ported, in [`post_process`]: the
//!   `_GP_*_PLACEHOLDER` line replacement, the first/last `M73` pair, the
//!   `M73 P`/`M73 C` insertion, the `; filament used [...]` rewrite and
//!   `ExportLines`. It rewrites a G-code buffer rather than a temporary file,
//!   which is the shape the rest of this port's post-processing takes;
//!   [`GCodeProcessor::substitute_inline_placeholders`] remains as that pass's
//!   inline-tag lambda on its own. Left out of it, with the reasons in that
//!   module's doc: `process_line_T` / the `M104` preheat backtracing, and
//!   upstream's two dead locals `format_line_exhaust_fan_control` and
//!   `total_g_wipe_tower`, which v2.3.2 declares and never uses -- so the
//!   "exhaust-fan lines" an earlier version of this doc called missing are not
//!   in upstream's output either. See `docs/LEDGER.md`.
//! * The GUI-only paths (`check_multi_extruder_gcode_valid`,
//!   `update_slice_warnings`, Cura / Simplify3D / CraftWare / ideaMaker /
//!   KISSlicer tag dialects, `ExportLines` backtracing for M104 preheating)
//!   are not ported.

// Upstream walks the axes as `for (unsigned char a = X; a <= E; ++a)` and indexes the
// per-axis arrays (delta_pos, axis_feedrate, abs_axis_feedrate, the machine limits) with
// that counter. Keeping the same index-based shape is what makes these functions
// readable against the C++; rewriting them as zipped iterators would obscure the
// correspondence for no behavioural gain.
#![allow(clippy::needless_range_loop)]

pub mod arc;
pub mod config;
pub mod post_process;
pub mod result;
pub mod time;

use crate::extrusion_role::{self, ExtrusionRole};
use crate::gcode::custom_gcode;
use crate::gcode::gcode_reader::{self, GCodeLine, GCodeReader, GCodeReaderConfig, E, F, X, Y, Z};
use crate::libslic3r::EPSILON;
use crate::point::{Vec2d, Vec2f, Vec3d, Vec3f};
use std::collections::BTreeMap;

use config::{GCodeFlavor, GCodeProcessorConfig};
use result::{
    EMovePathType, EMoveType, ETimeMode, GCodeProcessorResult, MoveVertex, DEFAULT_FILAMENT_COST,
    DEFAULT_FILAMENT_DENSITY, DEFAULT_FILAMENT_DIAMETER, DEFAULT_FILAMENT_HRC,
    DEFAULT_FILAMENT_VITRIFICATION_TEMPERATURE, MIN_EXTRUDERS_COUNT, TIME_MODE_COUNT,
};
use time::{
    get_option_value, max_allowable_speed, set_option_value, TimeBlock, TimeMachine, TimeProcessor,
    DEFAULT_ACCELERATION, DEFAULT_RETRACT_ACCELERATION, DEFAULT_TRAVEL_ACCELERATION,
};

pub use result::{get_bbl_time_dhms, get_time_dhms};

// ---------------------------------------------------------------------------
// File-scope constants (GCodeProcessor.cpp)
// ---------------------------------------------------------------------------

const DEFAULT_TOOLPATH_WIDTH: f32 = 0.4;
const DEFAULT_TOOLPATH_HEIGHT: f32 = 0.2;

/// `GCodeProcessor::G1DiscretizationOrigin` (GCodeProcessor.hpp:914-917):
/// whether `process_G1` was reached from a real `G1` line or from one of the
/// segments `process_G2_G3` discretises an arc into.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum G1DiscretizationOrigin {
    G1,
    G2G3,
}

const INCHES_TO_MM: f32 = 25.4;
const MMMIN_TO_MMSEC: f32 = 1.0 / 60.0;
/// 0.0125mm tolerance for drawing an arc.
const DRAW_ARC_TOLERANCE: f32 = 0.0125;

/// `MAXIMUM_EXTRUDER_NUMBER` (libslic3r.h).
const MAXIMUM_EXTRUDER_NUMBER: usize = 64;

/// `GCodeProcessor::Wipe_Width`.
pub const WIPE_WIDTH: f32 = 0.05;
/// `GCodeProcessor::Wipe_Height`.
pub const WIPE_HEIGHT: f32 = 0.05;

/// Sentinel for "no extruder / no filament selected" (`(unsigned char)(-1)`).
const NO_ID: u8 = 255;

// ---------------------------------------------------------------------------
// Reserved comment tags
// ---------------------------------------------------------------------------

/// `GCodeProcessor::ETags`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(usize)]
pub enum ETags {
    Role = 0,
    WipeStart,
    WipeEnd,
    Height,
    Width,
    LayerChange,
    ColorChange,
    PausePrint,
    CustomCode,
    FirstLineM73Placeholder,
    LastLineM73Placeholder,
    EstimatedPrintingTimePlaceholder,
    TotalLayerNumberPlaceholder,
    ManualToolChange,
    DuringPrintExhaustFan,
    WipeTowerStart,
    WipeTowerEnd,
    PaChange,
    PrintTimeSecPlaceholder,
    UsedFilamentLengthPlaceholder,
}

/// `GCodeProcessor::Reserved_Tags` (BBL printers).
pub const RESERVED_TAGS: [&str; 20] = [
    " FEATURE: ",
    " WIPE_START",
    " WIPE_END",
    " LAYER_HEIGHT: ",
    " LINE_WIDTH: ",
    " CHANGE_LAYER",
    " COLOR_CHANGE",
    " PAUSE_PRINTING",
    " CUSTOM_GCODE",
    "_GP_FIRST_LINE_M73_PLACEHOLDER",
    "_GP_LAST_LINE_M73_PLACEHOLDER",
    "_GP_ESTIMATED_PRINTING_TIME_PLACEHOLDER",
    "_GP_TOTAL_LAYER_NUMBER_PLACEHOLDER",
    " MANUAL_TOOL_CHANGE ",
    "_DURING_PRINT_EXHAUST_FAN",
    " WIPE_TOWER_START",
    " WIPE_TOWER_END",
    " PA_CHANGE:",
    "@PRINT_TIME_SEC@",
    "@USED_FILAMENT_LENGTH@",
];

/// `GCodeProcessor::Reserved_Tags_compatible` (everybody else).
pub const RESERVED_TAGS_COMPATIBLE: [&str; 20] = [
    "TYPE:",
    "WIPE_START",
    "WIPE_END",
    "HEIGHT:",
    "WIDTH:",
    "LAYER_CHANGE",
    "COLOR_CHANGE",
    "PAUSE_PRINT",
    "CUSTOM_GCODE",
    "_GP_FIRST_LINE_M73_PLACEHOLDER",
    "_GP_LAST_LINE_M73_PLACEHOLDER",
    "_GP_ESTIMATED_PRINTING_TIME_PLACEHOLDER",
    "_GP_TOTAL_LAYER_NUMBER_PLACEHOLDER",
    " MANUAL_TOOL_CHANGE ",
    "_DURING_PRINT_EXHAUST_FAN",
    " WIPE_TOWER_START",
    " WIPE_TOWER_END",
    " PA_CHANGE:",
    "@PRINT_TIME_SEC@",
    "@USED_FILAMENT_LENGTH@",
];

pub const FLUSH_START_TAG: &str = " FLUSH_START";
pub const FLUSH_END_TAG: &str = " FLUSH_END";
pub const VFLUSH_START_TAG: &str = " VFLUSH_START";
pub const VFLUSH_END_TAG: &str = " VFLUSH_END";
/// Orca: external device purge tag.
pub const EXTERNAL_PURGE_TAG: &str = " EXTERNAL_PURGE";

/// `GCodeProcessor::Producers`.
const PRODUCERS: [(EProducer, &str); 3] = [
    (EProducer::OrcaSlicer, "generated by OrcaSlicer"),
    (EProducer::OrcaSlicer, "generated by BambuStudio"),
    (EProducer::OrcaSlicer, "BambuStudio"),
];

/// `GCodeProcessor::EProducer`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum EProducer {
    #[default]
    Unknown,
    OrcaSlicer,
}

// ---------------------------------------------------------------------------
// Small helper structs
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum EUnits {
    #[default]
    Millimeters,
    Inches,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum EPositioningType {
    #[default]
    Absolute,
    Relative,
}

/// `GCodeProcessor::CachedPosition`.
#[derive(Debug, Clone, Copy, PartialEq)]
struct CachedPosition {
    position: [f64; 4],
    feedrate: f32,
}

impl Default for CachedPosition {
    fn default() -> Self {
        CachedPosition {
            position: [f32::MAX as f64; 4],
            feedrate: f32::MAX,
        }
    }
}

/// `GCodeProcessor::CpColor`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct CpColor {
    counter: u8,
    current: u8,
}

/// `GCodeProcessor::SeamsDetector`.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
struct SeamsDetector {
    active: bool,
    first_vertex: Option<Vec3f>,
}

impl SeamsDetector {
    fn activate(&mut self, active: bool) {
        if self.active != active {
            self.active = active;
            if self.active {
                self.first_vertex = None;
            }
        }
    }
}

/// `GCodeProcessor::UsedFilaments` -- filament volumes per color change, per
/// filament and per role.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct UsedFilaments {
    pub color_change_cache: f64,
    pub volumes_per_color_change: Vec<f64>,
    pub model_extrude_cache: f64,
    pub model_volumes_per_filament: BTreeMap<usize, f64>,
    pub wipe_tower_cache: f64,
    pub wipe_tower_volumes_per_filament: BTreeMap<usize, f64>,
    pub support_volume_cache: f64,
    pub support_volumes_per_filament: BTreeMap<usize, f64>,
    pub flush_per_filament: BTreeMap<usize, f64>,
    pub total_volume_cache: f64,
    pub total_volumes_per_filament: BTreeMap<usize, f64>,
    pub role_cache: f64,
    pub filaments_per_role: BTreeMap<ExtrusionRole, (f64, f64)>,
}

impl UsedFilaments {
    fn reset(&mut self) {
        *self = UsedFilaments::default();
    }

    fn increase_support_caches(&mut self, extruded_volume: f64) {
        self.support_volume_cache += extruded_volume;
        self.role_cache += extruded_volume;
        self.total_volume_cache += extruded_volume;
    }

    fn increase_model_caches(&mut self, extruded_volume: f64) {
        self.color_change_cache += extruded_volume;
        self.model_extrude_cache += extruded_volume;
        self.role_cache += extruded_volume;
        self.total_volume_cache += extruded_volume;
    }

    fn increase_wipe_tower_caches(&mut self, extruded_volume: f64) {
        self.wipe_tower_cache += extruded_volume;
        self.role_cache += extruded_volume;
        self.total_volume_cache += extruded_volume;
    }

    fn process_color_change_cache(&mut self) {
        if self.color_change_cache != 0.0 {
            self.volumes_per_color_change.push(self.color_change_cache);
            self.color_change_cache = 0.0;
        }
    }

    fn process_total_volume_cache(&mut self, filament_id: usize) {
        if self.total_volume_cache != 0.0 {
            *self.total_volumes_per_filament.entry(filament_id).or_insert(0.0) += self.total_volume_cache;
            self.total_volume_cache = 0.0;
        }
    }

    fn process_model_cache(&mut self, filament_id: usize) {
        if self.model_extrude_cache != 0.0 {
            *self.model_volumes_per_filament.entry(filament_id).or_insert(0.0) += self.model_extrude_cache;
            self.model_extrude_cache = 0.0;
        }
    }

    fn process_wipe_tower_cache(&mut self, filament_id: usize) {
        if self.wipe_tower_cache != 0.0 {
            *self
                .wipe_tower_volumes_per_filament
                .entry(filament_id)
                .or_insert(0.0) += self.wipe_tower_cache;
            self.wipe_tower_cache = 0.0;
        }
    }

    fn process_support_cache(&mut self, filament_id: usize) {
        if self.support_volume_cache != 0.0 {
            *self
                .support_volumes_per_filament
                .entry(filament_id)
                .or_insert(0.0) += self.support_volume_cache;
            self.support_volume_cache = 0.0;
        }
    }

    fn update_flush_per_filament(&mut self, filament_id: usize, flush_volume: f64) {
        if flush_volume != 0.0 {
            *self.flush_per_filament.entry(filament_id).or_insert(0.0) += flush_volume;
            *self.total_volumes_per_filament.entry(filament_id).or_insert(0.0) += flush_volume;
        }
    }

    fn process_role_cache(&mut self, filament_diameter: f64, filament_density: f64, role: ExtrusionRole) {
        if self.role_cache != 0.0 {
            let s = std::f64::consts::PI * (0.5 * filament_diameter) * (0.5 * filament_diameter);
            let first = self.role_cache / s * 0.001;
            let second = self.role_cache * filament_density * 0.001;
            let e = self.filaments_per_role.entry(role).or_insert((0.0, 0.0));
            e.0 += first;
            e.1 += second;
            self.role_cache = 0.0;
        }
    }
}

// ---------------------------------------------------------------------------
// The processor
// ---------------------------------------------------------------------------

/// `Slic3r::GCodeProcessor`.
pub struct GCodeProcessor {
    parser_config: GCodeReaderConfig,
    parser: GCodeReader,

    units: EUnits,
    global_positioning_type: EPositioningType,
    e_local_positioning_type: EPositioningType,
    extruder_offsets: Vec<Vec3f>,
    flavor: GCodeFlavor,
    nozzle_volume: Vec<f32>,

    /// mm; `AxisCoords` = `std::array<double, 4>`
    start_position: [f64; 4],
    end_position: [f64; 4],
    origin: [f64; 4],
    cached_position: CachedPosition,

    wiping: bool,
    flushing: bool,
    virtual_flushing: bool,
    wipe_tower: bool,
    object_label_id: i32,
    print_z: f32,
    remaining_volume: Vec<f32>,
    filament_nozzle_temp: Vec<f32>,
    filament_nozzle_temp_first_layer: Vec<f32>,
    physical_extruder_map: Vec<i32>,
    manual_filament_change: bool,

    x_offset: f64,
    y_offset: f64,

    line_id: u32,
    last_line_id: u32,
    feedrate: f32,
    width: f32,
    height: f32,
    forced_width: f32,
    forced_height: f32,
    mm3_per_mm: f32,
    travel_dist: f32,
    fan_speed: f32,
    z_offset: f32,

    extrusion_role: ExtrusionRole,
    filament_maps: Vec<i32>,
    last_filament_id: Vec<u8>,
    filament_id: Vec<u8>,
    extruder_id: u8,
    extruder_colors: Vec<u8>,
    extruder_temps: Vec<f32>,
    is_xl_printer: bool,
    highest_bed_temp: i32,
    extruded_last_z: f32,
    first_layer_height: f32,
    zero_layer_height: f32,
    processing_start_custom_gcode: bool,
    g1_line_id: u32,
    layer_id: u32,
    cp_color: CpColor,
    seams_detector: SeamsDetector,
    options_z_corrector: (Option<usize>, Option<usize>),
    last_default_color_id: usize,
    detect_layer_based_on_tag: bool,
    seams_count: usize,
    measure_g29_time: bool,
    single_extruder_multi_material: bool,
    preheat_time: f32,
    preheat_steps: i32,
    disable_m73: bool,

    producer: EProducer,

    /// Stand-in for the `GCodeProcessor::s_IsBBLPrinter` process-global.
    pub is_bbl_printer: bool,

    time_processor: TimeProcessor,
    used_filaments: UsedFilaments,
    result: GCodeProcessorResult,
}

impl Default for GCodeProcessor {
    fn default() -> Self {
        Self::new()
    }
}

impl GCodeProcessor {
    /// `GCodeProcessor::GCodeProcessor()`.
    pub fn new() -> Self {
        let mut p = GCodeProcessor {
            parser_config: GCodeReaderConfig::default(),
            parser: GCodeReader::new(),
            units: EUnits::Millimeters,
            global_positioning_type: EPositioningType::Absolute,
            e_local_positioning_type: EPositioningType::Absolute,
            extruder_offsets: Vec::new(),
            flavor: GCodeFlavor::RepRapSprinter,
            nozzle_volume: Vec::new(),
            start_position: [0.0; 4],
            end_position: [0.0; 4],
            origin: [0.0; 4],
            cached_position: CachedPosition::default(),
            wiping: false,
            flushing: false,
            virtual_flushing: false,
            wipe_tower: false,
            object_label_id: -1,
            print_z: 0.0,
            remaining_volume: Vec::new(),
            filament_nozzle_temp: Vec::new(),
            filament_nozzle_temp_first_layer: Vec::new(),
            physical_extruder_map: Vec::new(),
            manual_filament_change: false,
            x_offset: 0.0,
            y_offset: 0.0,
            line_id: 0,
            last_line_id: 0,
            feedrate: 0.0,
            width: 0.0,
            height: 0.0,
            forced_width: 0.0,
            forced_height: 0.0,
            mm3_per_mm: 0.0,
            travel_dist: 0.0,
            fan_speed: 0.0,
            z_offset: 0.0,
            extrusion_role: ExtrusionRole::None,
            filament_maps: Vec::new(),
            last_filament_id: Vec::new(),
            filament_id: Vec::new(),
            extruder_id: NO_ID,
            extruder_colors: Vec::new(),
            extruder_temps: Vec::new(),
            is_xl_printer: false,
            highest_bed_temp: 0,
            extruded_last_z: 0.0,
            first_layer_height: 0.0,
            zero_layer_height: 0.0,
            processing_start_custom_gcode: false,
            g1_line_id: 0,
            layer_id: 0,
            cp_color: CpColor::default(),
            seams_detector: SeamsDetector::default(),
            options_z_corrector: (None, None),
            last_default_color_id: 0,
            detect_layer_based_on_tag: false,
            seams_count: 0,
            measure_g29_time: false,
            single_extruder_multi_material: false,
            preheat_time: 0.0,
            preheat_steps: 1,
            disable_m73: false,
            producer: EProducer::Unknown,
            is_bbl_printer: true,
            time_processor: TimeProcessor::default(),
            used_filaments: UsedFilaments::default(),
            result: GCodeProcessorResult::default(),
        };
        p.reset();
        p.time_processor.machines[0].line_m73_main_mask = "M73 P%s R%s\n".to_string();
        p.time_processor.machines[0].line_m73_stop_mask = "M73 C%s\n".to_string();
        p.time_processor.machines[1].line_m73_main_mask = "M73 Q%s S%s\n".to_string();
        p.time_processor.machines[1].line_m73_stop_mask = "M73 D%s\n".to_string();
        p
    }

    /// `GCodeProcessor::reset()`.
    pub fn reset(&mut self) {
        self.units = EUnits::Millimeters;
        self.global_positioning_type = EPositioningType::Absolute;
        self.e_local_positioning_type = EPositioningType::Absolute;
        self.extruder_offsets = vec![Vec3f::new(0.0, 0.0, 0.0); MIN_EXTRUDERS_COUNT];
        self.flavor = GCodeFlavor::RepRapSprinter;
        self.nozzle_volume = vec![0.0; MAXIMUM_EXTRUDER_NUMBER];

        self.start_position = [0.0; 4];
        self.end_position = [0.0; 4];
        self.origin = [0.0; 4];
        self.cached_position = CachedPosition::default();
        self.wiping = false;
        self.flushing = false;
        self.virtual_flushing = false;
        self.wipe_tower = false;
        self.remaining_volume = vec![0.0; MAXIMUM_EXTRUDER_NUMBER];

        self.line_id = 0;
        self.last_line_id = 0;
        self.feedrate = 0.0;
        self.width = 0.0;
        self.height = 0.0;
        self.forced_width = 0.0;
        self.forced_height = 0.0;
        self.mm3_per_mm = 0.0;
        self.travel_dist = 0.0;
        self.fan_speed = 0.0;
        self.z_offset = 0.0;

        self.extrusion_role = ExtrusionRole::None;

        self.filament_id = vec![NO_ID; MAXIMUM_EXTRUDER_NUMBER];
        self.last_filament_id = vec![NO_ID; MAXIMUM_EXTRUDER_NUMBER];
        self.extruder_id = NO_ID;
        self.extruder_colors = (0..MIN_EXTRUDERS_COUNT as u8).collect();
        self.extruder_temps = vec![0.0; MIN_EXTRUDERS_COUNT];
        self.physical_extruder_map.clear();

        self.highest_bed_temp = 0;
        self.extruded_last_z = 0.0;
        self.zero_layer_height = 0.0;
        self.first_layer_height = 0.0;
        self.processing_start_custom_gcode = false;
        self.g1_line_id = 0;
        self.layer_id = 0;
        self.cp_color = CpColor::default();

        self.producer = EProducer::Unknown;

        self.time_processor.reset();
        self.used_filaments.reset();

        self.result.reset();
        self.result.id += 1;

        self.last_default_color_id = 0;
        self.options_z_corrector = (None, None);
        self.detect_layer_based_on_tag = false;
        self.seams_count = 0;
        self.seams_detector = SeamsDetector::default();
        self.measure_g29_time = false;
        self.preheat_time = 0.0;
        self.preheat_steps = 1;
        self.object_label_id = -1;
        self.print_z = 0.0;
    }

    // -- accessors ---------------------------------------------------------

    pub fn result(&self) -> &GCodeProcessorResult {
        &self.result
    }
    pub fn into_result(self) -> GCodeProcessorResult {
        self.result
    }
    /// Number of layers seen (`m_layer_id`), i.e. the value written into
    /// `; total layer number:`.
    pub fn layer_count(&self) -> u32 {
        self.layer_id
    }
    pub fn producer(&self) -> EProducer {
        self.producer
    }
    pub fn time_machine(&self, mode: ETimeMode) -> &TimeMachine {
        &self.time_processor.machines[mode.index()]
    }

    /// `GCodeProcessor::get_time`.
    pub fn get_time(&self, mode: ETimeMode) -> f32 {
        self.time_processor.machines[mode.index()].time
    }
    /// `GCodeProcessor::get_prepare_time`.
    pub fn get_prepare_time(&self, mode: ETimeMode) -> f32 {
        self.time_processor.machines[mode.index()].prepare_time
    }
    /// `GCodeProcessor::get_layers_time`.
    pub fn get_layers_time(&self, mode: ETimeMode) -> Vec<f32> {
        self.time_processor.machines[mode.index()].layers_time.clone()
    }
    /// `GCodeProcessor::get_moves_time`: only the non-zero entries.
    pub fn get_moves_time(&self, mode: ETimeMode) -> Vec<(EMoveType, f32)> {
        let m = &self.time_processor.machines[mode.index()];
        m.moves_time
            .iter()
            .enumerate()
            .filter(|(_, &t)| t > 0.0)
            .map(|(i, &t)| (EMoveType::from_index(i), t))
            .collect()
    }
    /// `GCodeProcessor::get_roles_time`: only the non-zero entries.
    pub fn get_roles_time(&self, mode: ETimeMode) -> Vec<(ExtrusionRole, f32)> {
        let m = &self.time_processor.machines[mode.index()];
        m.roles_time
            .iter()
            .enumerate()
            .filter(|(_, &t)| t > 0.0)
            .map(|(i, &t)| (ExtrusionRole::from_index(i), t))
            .collect()
    }
    /// `GCodeProcessor::get_custom_gcode_times`.
    pub fn get_custom_gcode_times(
        &self,
        mode: ETimeMode,
        include_remaining: bool,
    ) -> Vec<(custom_gcode::Type, (f32, f32))> {
        let machine = &self.time_processor.machines[mode.index()];
        let mut total_time = 0.0f32;
        let mut ret = Vec::new();
        for &(type_, time) in &machine.gcode_time.times {
            let remaining = if include_remaining {
                machine.time - total_time
            } else {
                0.0
            };
            ret.push((type_, (time, remaining)));
            total_time += time;
        }
        ret
    }

    /// `GCodeProcessor::enable_stealth_time_estimator`.
    pub fn enable_stealth_time_estimator(&mut self, enabled: bool) {
        self.time_processor.machines[ETimeMode::Stealth.index()].enabled = enabled;
    }
    pub fn is_stealth_time_estimator_enabled(&self) -> bool {
        self.time_processor.machines[ETimeMode::Stealth.index()].enabled
    }
    /// `GCodeProcessor::enable_machine_envelope_processing`.
    pub fn enable_machine_envelope_processing(&mut self, enabled: bool) {
        self.time_processor.machine_envelope_processing_enabled = enabled;
    }
    /// `GCodeProcessor::set_xy_offset`.
    pub fn set_xy_offset(&mut self, x: f64, y: f64) {
        self.x_offset = x;
        self.y_offset = y;
    }
    /// Orca: only start a new layer on `ETags::Layer_Change`.
    pub fn detect_layer_based_on_tag(&mut self, enabled: bool) {
        self.detect_layer_based_on_tag = enabled;
    }

    #[inline]
    fn reserved_tag(&self, tag: ETags) -> &'static str {
        if self.is_bbl_printer {
            RESERVED_TAGS[tag as usize]
        } else {
            RESERVED_TAGS_COMPATIBLE[tag as usize]
        }
    }

    // -- configuration -----------------------------------------------------

    /// `GCodeProcessor::apply_config(const DynamicPrintConfig&)`, reading from
    /// the standalone [`GCodeProcessorConfig`].
    pub fn apply_config(&mut self, config: &GCodeProcessorConfig) {
        self.parser_config = config.reader_config();
        self.parser.apply_config(&self.parser_config);

        self.is_bbl_printer = config.is_bbl_printer;

        self.nozzle_volume = config.nozzle_volume.iter().map(|&v| v as f32).collect();
        self.result.nozzle_hrc = config.nozzle_hrc;
        self.physical_extruder_map = config.physical_extruder_map.clone();
        self.result.nozzle_type = config.nozzle_type.clone();
        self.flavor = config.gcode_flavor;

        self.result.printable_area = config.printable_area.clone();
        self.result.bed_exclude_area = config.bed_exclude_area.clone();
        self.result.wrapping_exclude_area = config.wrapping_exclude_area.clone();

        self.result.settings_ids.print = config.print_settings_id.clone();
        self.result.settings_ids.filament = config.filament_settings_id.clone();
        self.result.settings_ids.printer = config.printer_settings_id.clone();

        let filaments_count = config.filament_diameter.len();
        self.result.filaments_count = filaments_count;

        self.result.filament_diameters = config.filament_diameter.iter().map(|&v| v as f32).collect();
        while self.result.filament_diameters.len() < filaments_count {
            self.result.filament_diameters.push(DEFAULT_FILAMENT_DIAMETER);
        }
        self.result.required_nozzle_hrc = config.required_nozzle_hrc.clone();
        while self.result.required_nozzle_hrc.len() < filaments_count {
            self.result.required_nozzle_hrc.push(DEFAULT_FILAMENT_HRC);
        }
        self.result.filament_densities = config.filament_density.iter().map(|&v| v as f32).collect();
        while self.result.filament_densities.len() < filaments_count {
            self.result.filament_densities.push(DEFAULT_FILAMENT_DENSITY);
        }
        // 1-based in the config, 0-based here
        self.filament_maps = config.filament_map.iter().map(|&v| v - 1).collect();
        self.result.filament_maps = config.filament_map.clone();

        self.result.filament_costs = config.filament_cost.iter().map(|&v| v as f32).collect();
        while self.result.filament_costs.len() < filaments_count {
            self.result.filament_costs.push(DEFAULT_FILAMENT_COST);
        }
        self.result.filament_vitrification_temperature = config.temperature_vitrification.clone();
        while self.result.filament_vitrification_temperature.len() < filaments_count {
            self.result
                .filament_vitrification_temperature
                .push(DEFAULT_FILAMENT_VITRIFICATION_TEMPERATURE);
        }

        // BBS: for single extruder multi material, only use the offset of the first extruder
        if !config.extruder_offset.is_empty() {
            if config.single_extruder_multi_material {
                let o = config.extruder_offset[0];
                self.extruder_offsets = vec![Vec3f::new(o.x as f32, o.y as f32, 0.0); filaments_count];
            } else {
                self.extruder_offsets = config
                    .extruder_offset
                    .iter()
                    .map(|o| Vec3f::new(o.x as f32, o.y as f32, 0.0))
                    .collect();
            }
        }
        while self.extruder_offsets.len() < filaments_count {
            self.extruder_offsets.push(Vec3f::new(0.0, 0.0, 0.0));
        }

        if config.filament_colour.len() == self.result.extruder_colors.len() {
            for i in 0..self.result.extruder_colors.len() {
                if self.result.extruder_colors[i].is_empty() {
                    self.result.extruder_colors[i] = config.filament_colour[i].clone();
                }
            }
        }
        while self.result.extruder_colors.len() < filaments_count {
            self.result.extruder_colors.push(String::new());
        }
        for c in self.result.extruder_colors.iter_mut() {
            if c.is_empty() {
                *c = "#FF8000".to_string();
            }
        }
        self.extruder_colors = (0..self.result.extruder_colors.len() as u8).collect();
        self.extruder_temps = vec![0.0; filaments_count];
        self.filament_nozzle_temp = config.nozzle_temperature.iter().map(|&v| v as f32).collect();
        self.filament_nozzle_temp_first_layer = config
            .nozzle_temperature_initial_layer
            .iter()
            .map(|&v| v as f32)
            .collect();

        self.time_processor.filament_load_times = config.machine_load_filament_time as f32;
        self.time_processor.filament_unload_times = config.machine_unload_filament_time as f32;
        self.time_processor.machine_tool_change_time = config.machine_tool_change_time as f32;

        if matches!(
            self.flavor,
            GCodeFlavor::MarlinLegacy | GCodeFlavor::MarlinFirmware | GCodeFlavor::Klipper
        ) {
            let src = &config.machine_limits;
            let dst = &mut self.time_processor.machine_limits;
            dst.machine_max_acceleration_x = src.machine_max_acceleration_x.clone();
            dst.machine_max_acceleration_y = src.machine_max_acceleration_y.clone();
            dst.machine_max_acceleration_z = src.machine_max_acceleration_z.clone();
            dst.machine_max_acceleration_e = src.machine_max_acceleration_e.clone();
            dst.machine_max_speed_x = src.machine_max_speed_x.clone();
            dst.machine_max_speed_y = src.machine_max_speed_y.clone();
            dst.machine_max_speed_z = src.machine_max_speed_z.clone();
            dst.machine_max_speed_e = src.machine_max_speed_e.clone();
            dst.machine_max_jerk_x = src.machine_max_jerk_x.clone();
            dst.machine_max_jerk_y = src.machine_max_jerk_y.clone();
            dst.machine_max_jerk_z = src.machine_max_jerk_z.clone();
            dst.machine_max_jerk_e = src.machine_max_jerk_e.clone();
            dst.machine_max_junction_deviation = src.machine_max_junction_deviation.clone();
            dst.machine_max_acceleration_extruding = src.machine_max_acceleration_extruding.clone();
            dst.machine_max_acceleration_retracting = src.machine_max_acceleration_retracting.clone();
            // Legacy Marlin (and Klipper) have no separate travel acceleration,
            // they use the 'extruding' value instead.
            dst.machine_max_acceleration_travel =
                if matches!(self.flavor, GCodeFlavor::MarlinLegacy | GCodeFlavor::Klipper) {
                    src.machine_max_acceleration_extruding.clone()
                } else {
                    src.machine_max_acceleration_travel.clone()
                };
            dst.machine_min_extruding_rate = src.machine_min_extruding_rate.clone();
            dst.machine_min_travel_rate = src.machine_min_travel_rate.clone();
        }

        for i in 0..TIME_MODE_COUNT {
            let limits = &self.time_processor.machine_limits;
            let max_acceleration = get_option_value(&limits.machine_max_acceleration_extruding, i);
            let max_retract_acceleration = get_option_value(&limits.machine_max_acceleration_retracting, i);
            let max_travel_acceleration = get_option_value(&limits.machine_max_acceleration_travel, i);
            let m = &mut self.time_processor.machines[i];
            m.max_acceleration = max_acceleration;
            m.acceleration = if max_acceleration > 0.0 {
                max_acceleration
            } else {
                DEFAULT_ACCELERATION
            };
            m.max_retract_acceleration = max_retract_acceleration;
            m.retract_acceleration = if max_retract_acceleration > 0.0 {
                max_retract_acceleration
            } else {
                DEFAULT_RETRACT_ACCELERATION
            };
            m.max_travel_acceleration = max_travel_acceleration;
            m.travel_acceleration = if max_travel_acceleration > 0.0 {
                max_travel_acceleration
            } else {
                DEFAULT_TRAVEL_ACCELERATION
            };
        }

        if matches!(
            self.flavor,
            GCodeFlavor::MarlinLegacy | GCodeFlavor::MarlinFirmware
        ) && config.silent_mode
            && self
                .time_processor
                .machine_limits
                .machine_max_acceleration_x
                .len()
                > 1
        {
            self.enable_stealth_time_estimator(true);
        }

        self.first_layer_height = config.initial_layer_print_height.abs() as f32;
        self.result.printable_height = config.printable_height as f32;
        self.detect_layer_based_on_tag = config.spiral_mode || config.has_scarf_joint_seam;
        self.result.bed_type = config.curr_bed_type;
        self.z_offset = config.z_offset as f32;

        // Not read by the DynamicPrintConfig overload upstream, but harmless
        // and needed by the post-processing pass:
        self.single_extruder_multi_material = config.single_extruder_multi_material;
        self.manual_filament_change = config.manual_filament_change;
        self.disable_m73 = config.disable_m73;
        self.preheat_time = config.preheat_time as f32;
        self.preheat_steps = config.preheat_steps.max(1);
        self.is_xl_printer = config::is_xl_printer(&config.printer_notes);

        // `init_filament_maps_and_nozzle_type_when_import_only_gcode()`
        if self.filament_maps.is_empty() {
            self.filament_maps = vec![0; MAXIMUM_EXTRUDER_NUMBER];
        }
    }

    // -- entry points ------------------------------------------------------

    /// `GCodeProcessor::process_file`: configure from the buffer's own footer,
    /// then replay it. `finalize(false)` is called at the end.
    pub fn process_gcode(&mut self, gcode: &str) {
        // Pre-processing: detect the producer.
        for line in gcode.lines() {
            let l = line.trim_start_matches([' ', '\t']);
            if let Some(comment) = l.strip_prefix(';') {
                let comment = comment.trim_start_matches([' ', '\t']).trim_end();
                if comment.is_empty() {
                    continue;
                }
                if self.producer == EProducer::Unknown {
                    if self.detect_producer(comment) {
                        break;
                    }
                } else if comment.contains("CONFIG_BLOCK_END") {
                    break;
                }
            }
        }

        if self.producer == EProducer::OrcaSlicer {
            let cfg = GCodeProcessorConfig::from_gcode_footer(gcode);
            self.apply_config(&cfg);
        }

        self.result.id += 1;
        // 1st move must be a dummy move
        self.result.moves.push(MoveVertex::default());

        self.parse_and_process(gcode, true);

        // Don't post-process the G-code to update time stamps.
        self.finalize();
    }

    /// Reads `path` and runs [`GCodeProcessor::process_gcode`] on it.
    pub fn process_file(&mut self, path: &std::path::Path) -> std::io::Result<()> {
        let bytes = std::fs::read(path)?;
        let text = String::from_utf8_lossy(&bytes).into_owned();
        self.result.filename = path.to_string_lossy().into_owned();
        self.process_gcode(&text);
        Ok(())
    }

    /// `GCodeProcessor::initialize(filename)`: streaming interface.
    pub fn initialize(&mut self, filename: &str) {
        self.result.filename = filename.to_string();
        self.result.id += 1;
        self.result.moves.push(MoveVertex::default());
    }

    /// `GCodeProcessor::process_buffer`: streaming interface (producers disabled).
    pub fn process_buffer(&mut self, buffer: &str) {
        self.parse_and_process(buffer, false);
    }

    fn parse_and_process(&mut self, buffer: &str, producers_enabled: bool) {
        let bytes = buffer.as_bytes();
        let mut gline = GCodeLine::new();
        let mut ptr = 0usize;
        while ptr < bytes.len() {
            gline.reset();
            // `parse_file_internal` skips an optional leading `N<number>` word.
            let mut begin = gcode_reader::skip_whitespaces(bytes, ptr);
            if gcode_reader::at(bytes, begin).eq_ignore_ascii_case(&b'N') {
                begin = gcode_reader::skip_word(bytes, begin);
                begin = gcode_reader::skip_whitespaces(bytes, begin);
            }
            let next = self.parser.parse_line(bytes, begin, &mut gline, &mut |_, _| {});
            debug_assert!(next > ptr);
            ptr = next;
            self.process_gcode_line(&gline, producers_enabled);
        }
    }

    /// `GCodeProcessor::finalize(false)`.
    pub fn finalize(&mut self) {
        // update width/height of wipe moves
        for move_ in self.result.moves.iter_mut() {
            if move_.type_ == EMoveType::Wipe {
                move_.width = WIPE_WIDTH;
                move_.height = WIPE_HEIGHT;
            }
        }

        // process the time blocks
        for i in 0..TIME_MODE_COUNT {
            let machine = &mut self.time_processor.machines[i];
            machine.calculate_time(0, 0.0);
            if machine.gcode_time.needed && machine.gcode_time.cache != 0.0 {
                let cache = machine.gcode_time.cache;
                machine
                    .gcode_time
                    .times
                    .push((custom_gcode::Type::ColorChange, cache));
            }
        }

        let filament_id = self.get_filament_id(true).max(0) as usize;
        let (diameter, density) = self.filament_diameter_density(filament_id);
        let role = self.extrusion_role;
        self.used_filaments.process_color_change_cache();
        self.used_filaments.process_model_cache(filament_id);
        self.used_filaments.process_role_cache(diameter, density, role);
        self.used_filaments.process_wipe_tower_cache(filament_id);
        self.used_filaments.process_support_cache(filament_id);
        self.used_filaments.process_total_volume_cache(filament_id);

        self.update_estimated_times_stats();

        let prepare_time = self.result.print_statistics.modes[ETimeMode::Normal.index()]
            .roles_times
            .iter()
            .find(|(r, _)| *r == ExtrusionRole::Custom)
            .map(|(_, t)| *t)
            .unwrap_or(0.0);

        // update layer durations for the moves
        let layer_times = self.result.print_statistics.modes[ETimeMode::Normal.index()]
            .layers_times
            .clone();
        for m in self.result.moves.iter_mut() {
            let layer_id = m.layer_duration as usize;
            if layer_id > 0 && layer_times.len() > layer_id - 1 {
                m.layer_duration = if layer_id == 1 {
                    f32::max(0.0, layer_times[layer_id - 1] - prepare_time)
                } else {
                    layer_times[layer_id - 1]
                };
            } else {
                m.layer_duration = 0.0;
            }
        }
    }

    /// `run_post_process`'s `process_inline_placeholders` lambda
    /// (GCodeProcessor.cpp:1109-1142): substitutes the two `@...@` tags
    /// `file_start_gcode` can bind, in place, in one line of the output file.
    ///
    /// `@PRINT_TIME_SEC@` becomes the Normal time machine's total time in
    /// seconds and `@USED_FILAMENT_LENGTH@` the whole print's filament length in
    /// **metres** (upstream divides the summed mm by 1000), both `%.2f`.
    /// Returns whether anything was replaced, as the lambda does.
    ///
    /// Upstream re-searches from `pos + strlen(buf)` -- past the *replacement*,
    /// not past the placeholder -- which is kept here even though a formatted
    /// number can never contain the tag again.
    ///
    /// Called only through [`Self::substitute_inline_placeholders`], which is
    /// the standalone form of this one lambda; the whole pass, including the
    /// `M73` insertion, the `_GP_*_PLACEHOLDER` lines and the
    /// `; filament used` rewrite, is [`Self::run_post_process`].
    fn process_inline_placeholders(&self, gcode_line: &mut String) -> bool {
        let mut processed = false;

        let print_time_placeholder = self.reserved_tag(ETags::PrintTimeSecPlaceholder);
        let used_filament_placeholder = self.reserved_tag(ETags::UsedFilamentLengthPlaceholder);

        // Replace print_time_sec
        let mut pos = gcode_line.find(print_time_placeholder);
        while let Some(at) = pos {
            let print_time_sec = self.time_processor.machines[ETimeMode::Normal.index()].time;
            let buf = format!("{:.2}", print_time_sec);
            gcode_line.replace_range(at..at + print_time_placeholder.len(), &buf);
            processed = true;
            pos = gcode_line[at + buf.len()..]
                .find(print_time_placeholder)
                .map(|p| p + at + buf.len());
        }

        // Replace used_filament_length
        let mut pos = gcode_line.find(used_filament_placeholder);
        while let Some(at) = pos {
            let total_filament_mm: f64 = self.result.filament_used_mm().iter().sum();
            // "Convert mm to m"
            let used_filament_length = total_filament_mm / 1000.0;
            let buf = format!("{:.2}", used_filament_length);
            gcode_line.replace_range(at..at + used_filament_placeholder.len(), &buf);
            processed = true;
            pos = gcode_line[at + buf.len()..]
                .find(used_filament_placeholder)
                .map(|p| p + at + buf.len());
        }

        processed
    }

    /// Apply [`Self::process_inline_placeholders`] to a whole G-code buffer,
    /// line by line, the way `run_post_process`'s read loop does
    /// (GCodeProcessor.cpp:1360-1361). Returns whether anything was replaced.
    ///
    /// Upstream reaches the lambda only for a line that
    /// `process_placeholders` did not consume, but neither a `_GP_*` placeholder
    /// line nor a `; filament used` line can carry an `@...@` tag, so walking
    /// every line reaches the same file. This rewrites a buffer instead of a
    /// temporary file, which is the shape the rest of this port's
    /// post-processing takes.
    ///
    /// Call it after [`Self::finalize`]: the time and the filament totals it
    /// reads are only final then. Prefer [`Self::run_post_process`], which is
    /// the whole pass; this is kept for a caller that wants only the `@...@`
    /// tags substituted and nothing else about the file changed.
    pub fn substitute_inline_placeholders(&self, gcode: &mut String) -> bool {
        if !gcode.contains(self.reserved_tag(ETags::PrintTimeSecPlaceholder))
            && !gcode.contains(self.reserved_tag(ETags::UsedFilamentLengthPlaceholder))
        {
            return false;
        }
        let mut processed = false;
        let mut out = String::with_capacity(gcode.len());
        let mut rest: &str = gcode;
        while !rest.is_empty() {
            let (line, tail) = match rest.find('\n') {
                Some(i) => rest.split_at(i + 1),
                None => (rest, ""),
            };
            let mut line = line.to_string();
            processed |= self.process_inline_placeholders(&mut line);
            out.push_str(&line);
            rest = tail;
        }
        *gcode = out;
        processed
    }

    /// `GCodeProcessor::update_estimated_times_stats`.
    fn update_estimated_times_stats(&mut self) {
        for mode in [ETimeMode::Normal, ETimeMode::Stealth] {
            if mode == ETimeMode::Stealth && !self.time_processor.machines[mode.index()].enabled {
                self.result.print_statistics.modes[mode.index()].reset();
                continue;
            }
            let data = result::StatisticsMode {
                time: self.get_time(mode),
                prepare_time: self.get_prepare_time(mode),
                custom_gcode_times: self.get_custom_gcode_times(mode, true),
                moves_times: self.get_moves_time(mode),
                roles_times: self.get_roles_time(mode),
                layers_times: self.get_layers_time(mode),
            };
            self.result.print_statistics.modes[mode.index()] = data;
        }

        let uf = &self.used_filaments;
        let stats = &mut self.result.print_statistics;
        stats.volumes_per_color_change = uf.volumes_per_color_change.clone();
        stats.model_volumes_per_extruder = uf.model_volumes_per_filament.clone();
        stats.wipe_tower_volumes_per_extruder = uf.wipe_tower_volumes_per_filament.clone();
        stats.support_volumes_per_extruder = uf.support_volumes_per_filament.clone();
        stats.flush_per_filament = uf.flush_per_filament.clone();
        stats.used_filaments_per_role = uf.filaments_per_role.clone();
        stats.total_volumes_per_extruder = uf.total_volumes_per_filament.clone();
    }

    fn detect_producer(&mut self, comment: &str) -> bool {
        for (id, search_string) in PRODUCERS {
            if comment.contains(search_string) {
                self.producer = id;
                return true;
            }
        }
        false
    }

    // -- line dispatch -----------------------------------------------------

    /// `GCodeProcessor::process_gcode_line`.
    pub fn process_gcode_line(&mut self, line: &GCodeLine, producers_enabled: bool) {
        self.line_id += 1;

        // update start position
        self.start_position = self.end_position;

        let cmd = line.cmd().to_string();
        if self.flavor == GCodeFlavor::Klipper && cmd.eq_ignore_ascii_case("SET_VELOCITY_LIMIT") {
            self.process_set_velocity_limit(line);
            return;
        }

        if cmd.len() > 1 {
            self.process_command(&cmd, line);
        } else {
            let comment = line.raw();
            if comment.len() > 2 && comment.starts_with(';') {
                // only a `;V{cmd}` comment is a virtual command
                let comment_content = &comment[1..];
                let first = comment_content.as_bytes()[0];
                if first == b'V' || first == b'v' {
                    let new_line = GCodeReader::parse_single_line(comment_content);
                    let new_cmd = new_line.cmd().to_string();
                    if new_cmd.len() > 1 {
                        self.process_command(&new_cmd, &new_line);
                    }
                } else {
                    let content = comment_content.to_string();
                    self.process_tags(&content, producers_enabled);
                }
            }
        }
    }

    /// Equivalent of `CommandProcessor::process_comand`: the trie only holds
    /// the exact upper-case and lower-case spellings of each command, and `T`
    /// is registered with `early_quit`, i.e. it matches any command of length
    /// >= 2 starting with `T`/`t`.
    fn process_command(&mut self, cmd: &str, line: &GCodeLine) -> bool {
        if cmd.len() >= 2 && (cmd.starts_with('T') || cmd.starts_with('t')) {
            self.process_t_str(cmd);
            return true;
        }
        let upper = cmd.to_ascii_uppercase();
        // Mixed-case spellings are not registered in the trie.
        if cmd != upper && cmd != cmd.to_ascii_lowercase() {
            return false;
        }
        match upper.as_str() {
            "G0" => self.process_g1(line),
            "G1" => self.process_g1(line),
            "G2" => self.process_g2_g3(line, true),
            "G3" => self.process_g2_g3(line, false),
            "G4" => self.process_g4(line),
            "G10" => self.process_g10(),
            "G11" => self.process_g11(),
            "G20" => self.units = EUnits::Inches,
            "G21" => self.units = EUnits::Millimeters,
            "G22" => self.store_move_vertex(EMoveType::Retract, EMovePathType::NoopMove),
            "G23" => self.store_move_vertex(EMoveType::Unretract, EMovePathType::NoopMove),
            "G28" => self.process_g28(line),
            "G29" => self.process_g29(),
            "G90" => self.global_positioning_type = EPositioningType::Absolute,
            "G91" => self.global_positioning_type = EPositioningType::Relative,
            "G92" => self.process_g92(line),
            "M1" => self.simulate_st_synchronize(0.0),
            "M82" => self.e_local_positioning_type = EPositioningType::Absolute,
            "M83" => self.e_local_positioning_type = EPositioningType::Relative,
            "M104" | "VM104" => self.process_m104(line),
            "M106" => self.process_m106(line),
            "M107" => self.fan_speed = 0.0,
            "M108" => self.process_m108(line),
            "M109" | "VM109" => self.process_m109(line),
            "M132" => self.process_m132(line),
            "M135" => self.process_m135(line),
            "M140" | "M190" => self.process_bed_temperature(line),
            "M191" => self.process_m191(line),
            "M201" => self.process_m201(line),
            "M203" => self.process_m203(line),
            "M204" => self.process_m204(line),
            "M205" => self.process_m205(line),
            "M221" => self.process_m221(line),
            "M400" => self.process_m400(line),
            "M401" => self.process_m401(),
            "M402" => self.process_m402(line),
            "M566" => self.process_m566(line),
            "M622" => self.process_m622(line),
            "M623" => self.measure_g29_time = false,
            "M702" => self.process_m702(line),
            "M1020" => self.process_m1020(line),
            "SYNC" => self.process_sync(line),
            "VG1" => self.process_vg1(line),
            _ => return false,
        }
        true
    }

    // -- comment tags ------------------------------------------------------

    /// `GCodeProcessor::process_tags`.
    fn process_tags(&mut self, comment: &str, producers_enabled: bool) {
        // The OrcaSlicer producer tag handler (`process_bambuslicer_tags`)
        // always returns false, and the other dialects are not ported.
        let _ = producers_enabled;

        // extrusion role tag
        let role_tag = self.reserved_tag(ETags::Role);
        if let Some(rest) = comment.strip_prefix(role_tag) {
            let role = extrusion_role::string_to_role(rest);
            self.set_extrusion_role(role);
            if self.extrusion_role == ExtrusionRole::ExternalPerimeter {
                self.seams_detector.activate(true);
            }
            self.processing_start_custom_gcode =
                self.extrusion_role == ExtrusionRole::Custom && self.g1_line_id == 0;
            return;
        }

        // ; OBJECT_ID start / end
        if comment.starts_with(" start printing object") {
            self.object_label_id = parse_after_colon_i32(comment).unwrap_or(-1);
            return;
        }
        if comment.starts_with(" stop printing object") {
            self.object_label_id = -1;
            return;
        }
        if comment.starts_with(" Z_HEIGHT:") {
            self.print_z = parse_after_colon_f32(comment).unwrap_or(0.0);
            return;
        }

        if comment.starts_with(self.reserved_tag(ETags::WipeStart)) {
            self.wiping = true;
            return;
        }
        if comment.starts_with(self.reserved_tag(ETags::WipeEnd)) {
            self.wiping = false;
            return;
        }
        if comment.starts_with(self.reserved_tag(ETags::WipeTowerStart)) {
            self.wipe_tower = true;
            return;
        }
        if comment.starts_with(self.reserved_tag(ETags::WipeTowerEnd)) {
            self.wipe_tower = false;
            let id = self.get_filament_id(true).max(0) as usize;
            self.used_filaments.process_wipe_tower_cache(id);
            return;
        }
        if comment.starts_with(FLUSH_START_TAG) {
            self.flushing = true;
            return;
        }
        if comment.starts_with(FLUSH_END_TAG) {
            self.flushing = false;
            return;
        }
        if comment.starts_with(VFLUSH_START_TAG) {
            self.virtual_flushing = true;
            return;
        }
        if comment.starts_with(VFLUSH_END_TAG) {
            self.virtual_flushing = false;
            return;
        }
        // Orca: purge performed by an external device
        if comment.starts_with(EXTERNAL_PURGE_TAG) {
            if let Some(de) = find_decimal_number(comment) {
                let filament_id = self.get_filament_id(true).max(0) as usize;
                let (diameter, _) = self.filament_diameter_density(filament_id);
                let filament_radius = 0.5 * diameter as f32;
                let area = std::f32::consts::PI * filament_radius * filament_radius;
                self.used_filaments
                    .update_flush_per_filament(filament_id, (area * de) as f64);
            }
            return;
        }

        if self.producer == EProducer::OrcaSlicer || self.producer == EProducer::Unknown {
            let height_tag = self.reserved_tag(ETags::Height);
            if let Some(rest) = comment.strip_prefix(height_tag) {
                if let Ok(v) = rest.parse::<f32>() {
                    self.forced_height = v;
                }
                return;
            }
            let width_tag = self.reserved_tag(ETags::Width);
            if let Some(rest) = comment.strip_prefix(width_tag) {
                if let Ok(v) = rest.parse::<f32>() {
                    self.forced_width = v;
                }
                return;
            }
            let mtc = self.reserved_tag(ETags::ManualToolChange);
            if self.manual_filament_change {
                if let Some(rest) = comment.strip_prefix(mtc) {
                    if rest.starts_with('T') {
                        let cmd = rest.to_string();
                        self.process_t_str(&cmd);
                    }
                }
            }
        }

        // color change tag
        let color_change_tag = self.reserved_tag(ETags::ColorChange);
        if comment.starts_with(color_change_tag) {
            self.process_color_change_tag(comment);
            return;
        }

        // pause print tag
        if comment == self.reserved_tag(ETags::PausePrint) {
            self.store_move_vertex(EMoveType::PausePrint, EMovePathType::NoopMove);
            let item = custom_gcode::Item::new(
                self.end_position[2],
                custom_gcode::Type::PausePrint,
                self.get_filament_id(true) + 1,
                "",
                "",
            );
            self.result.custom_gcode_per_print_z.push(item);
            self.options_z_corrector_set();
            self.process_custom_gcode_time(custom_gcode::Type::PausePrint);
            return;
        }

        // custom code tag
        if comment == self.reserved_tag(ETags::CustomCode) {
            self.store_move_vertex(EMoveType::CustomGCode, EMovePathType::NoopMove);
            let item = custom_gcode::Item::new(
                self.end_position[2],
                custom_gcode::Type::Custom,
                self.get_filament_id(true) + 1,
                "",
                "",
            );
            self.result.custom_gcode_per_print_z.push(item);
            self.options_z_corrector_set();
            return;
        }

        // layer change tag
        if comment == self.reserved_tag(ETags::LayerChange) {
            self.layer_id += 1;
            if self.detect_layer_based_on_tag {
                if self.result.moves.is_empty() || self.result.spiral_vase_layers.is_empty() {
                    self.result.spiral_vase_layers.push((f32::MAX, (0, 0)));
                } else {
                    let move_id = self.result.moves.len() - 1 - self.seams_count;
                    if let Some(last) = self.result.spiral_vase_layers.last_mut() {
                        last.1 .1 = move_id;
                    }
                    self.result
                        .spiral_vase_layers
                        .push((f32::MAX, (move_id, move_id)));
                }
            }
        }
    }

    fn process_color_change_tag(&mut self, comment: &str) {
        const DEFAULT_COLORS: [&str; 6] = ["#0B2C7A", "#1C8891", "#AAF200", "#F5CE0A", "#D16830", "#942616"];
        let mut filament_id: u8 = 0;
        let mut color = DEFAULT_COLORS[0].to_string();

        let tokens: Vec<&str> = comment.split(',').filter(|s| !s.is_empty()).collect();
        if tokens.len() > 1 && tokens[1].starts_with('T') {
            match tokens[1][1..].parse::<i32>() {
                Ok(eid) if (0..=255).contains(&eid) => filament_id = eid as u8,
                _ => return,
            }
        }
        if tokens.len() > 2 {
            if is_valid_hex_color(tokens[2]) {
                color = tokens[2].to_string();
            }
        } else {
            color = DEFAULT_COLORS[self.last_default_color_id].to_string();
            self.last_default_color_id += 1;
            if self.last_default_color_id == DEFAULT_COLORS.len() {
                self.last_default_color_id = 0;
            }
        }

        if (filament_id as usize) < self.extruder_colors.len() {
            self.extruder_colors[filament_id as usize] =
                self.extruder_offsets.len() as u8 + self.cp_color.counter;
        }
        self.cp_color.counter = self.cp_color.counter.wrapping_add(1);
        if self.cp_color.counter == u8::MAX {
            self.cp_color.counter = 0;
        }

        if self.get_filament_id(true) == filament_id as i32 {
            self.cp_color.current = self.extruder_colors[filament_id as usize];
            self.store_move_vertex(EMoveType::ColorChange, EMovePathType::NoopMove);
            let item = custom_gcode::Item::new(
                self.end_position[2],
                custom_gcode::Type::ColorChange,
                filament_id as i32 + 1,
                color,
                "",
            );
            self.result.custom_gcode_per_print_z.push(item);
            self.options_z_corrector_set();
            self.process_custom_gcode_time(custom_gcode::Type::ColorChange);
            self.process_filaments(custom_gcode::Type::ColorChange);
        }
    }

    // -- OptionsZCorrector -------------------------------------------------

    fn options_z_corrector_set(&mut self) {
        self.options_z_corrector = (
            Some(self.result.moves.len() - 1),
            Some(self.result.custom_gcode_per_print_z.len() - 1),
        );
    }

    /// `OptionsZCorrector::update`.
    fn options_z_corrector_update(&mut self, height: f32) {
        let (Some(move_id), Some(gcode_id)) = self.options_z_corrector else {
            return;
        };
        let position = self.result.moves.last().unwrap().position;
        let mut moved = self.result.moves[move_id].clone();
        moved.position = position;
        moved.height = height;
        self.result.moves.push(moved);
        self.result.moves.remove(move_id);
        self.result.custom_gcode_per_print_z[gcode_id].print_z = position.z as f64;
        self.options_z_corrector = (None, None);
    }

    // -- helpers -----------------------------------------------------------

    fn set_extrusion_role(&mut self, role: ExtrusionRole) {
        let filament_id = self.get_filament_id(true).max(0) as usize;
        let (diameter, density) = self.filament_diameter_density(filament_id);
        let old_role = self.extrusion_role;
        self.used_filaments
            .process_role_cache(diameter, density, old_role);
        self.extrusion_role = role;
    }

    fn filament_diameter_density(&self, filament_id: usize) -> (f64, f64) {
        let d = *self
            .result
            .filament_diameters
            .get(filament_id)
            .unwrap_or_else(|| self.result.filament_diameters.last().unwrap());
        let rho = *self
            .result
            .filament_densities
            .get(filament_id)
            .unwrap_or_else(|| self.result.filament_densities.last().unwrap());
        (d as f64, rho as f64)
    }

    /// `GCodeProcessor::get_extruder_id`.
    fn get_extruder_id(&self, force_initialize: bool) -> i32 {
        if self.extruder_id == NO_ID {
            if force_initialize {
                0
            } else {
                -1
            }
        } else {
            self.extruder_id as i32
        }
    }

    /// `GCodeProcessor::get_filament_id`.
    fn get_filament_id(&self, force_initialize: bool) -> i32 {
        let extruder_id = self.get_extruder_id(force_initialize);
        if extruder_id == -1 {
            return if force_initialize { 0 } else { -1 };
        }
        if self.filament_id[extruder_id as usize] == NO_ID {
            return if force_initialize { 0 } else { -1 };
        }
        self.filament_id[extruder_id as usize] as i32
    }

    /// `GCodeProcessor::get_last_filament_id`.
    fn get_last_filament_id(&self, force_initialize: bool) -> i32 {
        let extruder_id = self.get_extruder_id(force_initialize);
        if extruder_id == -1 {
            return if force_initialize { 0 } else { -1 };
        }
        if self.last_filament_id[extruder_id as usize] == NO_ID {
            return if force_initialize { 0 } else { -1 };
        }
        self.last_filament_id[extruder_id as usize] as i32
    }

    #[inline]
    fn minimum_feedrate(&self, mode: usize, feedrate: f32) -> f32 {
        let v = &self.time_processor.machine_limits.machine_min_extruding_rate;
        if v.is_empty() {
            feedrate
        } else {
            f32::max(feedrate, get_option_value(v, mode))
        }
    }

    #[inline]
    fn minimum_travel_feedrate(&self, mode: usize, feedrate: f32) -> f32 {
        let v = &self.time_processor.machine_limits.machine_min_travel_rate;
        if v.is_empty() {
            feedrate
        } else {
            f32::max(feedrate, get_option_value(v, mode))
        }
    }

    #[inline]
    fn get_axis_max_feedrate(&self, mode: usize, axis: usize, extruder_id: i32) -> f32 {
        let matched_pos = (extruder_id as usize).wrapping_mul(2);
        let l = &self.time_processor.machine_limits;
        match axis {
            X => get_option_value(&l.machine_max_speed_x, matched_pos + mode),
            Y => get_option_value(&l.machine_max_speed_y, matched_pos + mode),
            Z => get_option_value(&l.machine_max_speed_z, matched_pos + mode),
            E => get_option_value(&l.machine_max_speed_e, matched_pos + mode),
            _ => 0.0,
        }
    }

    #[inline]
    fn get_axis_max_acceleration(&self, mode: usize, axis: usize, extruder_id: i32) -> f32 {
        let matched_pos = (extruder_id as usize).wrapping_mul(2);
        let l = &self.time_processor.machine_limits;
        match axis {
            X => get_option_value(&l.machine_max_acceleration_x, matched_pos + mode),
            Y => get_option_value(&l.machine_max_acceleration_y, matched_pos + mode),
            Z => get_option_value(&l.machine_max_acceleration_z, matched_pos + mode),
            E => get_option_value(&l.machine_max_acceleration_e, matched_pos + mode),
            _ => 0.0,
        }
    }

    #[inline]
    fn get_axis_max_jerk(&self, mode: usize, axis: usize) -> f32 {
        let l = &self.time_processor.machine_limits;
        match axis {
            X => get_option_value(&l.machine_max_jerk_x, mode),
            Y => get_option_value(&l.machine_max_jerk_y, mode),
            Z => get_option_value(&l.machine_max_jerk_z, mode),
            E => get_option_value(&l.machine_max_jerk_e, mode),
            _ => 0.0,
        }
    }

    #[inline]
    fn get_xyz_max_jerk(&self, mode: usize) -> Vec3f {
        Vec3f::new(
            self.get_axis_max_jerk(mode, X),
            self.get_axis_max_jerk(mode, Y),
            self.get_axis_max_jerk(mode, Z),
        )
    }

    #[inline]
    fn get_acceleration(&self, mode: usize) -> f32 {
        self.time_processor.machines[mode].acceleration
    }
    #[inline]
    fn get_retract_acceleration(&self, mode: usize) -> f32 {
        self.time_processor.machines[mode].retract_acceleration
    }
    #[inline]
    fn get_travel_acceleration(&self, mode: usize) -> f32 {
        self.time_processor.machines[mode].travel_acceleration
    }
    fn set_acceleration(&mut self, mode: usize, value: f32) {
        let m = &mut self.time_processor.machines[mode];
        m.acceleration = if m.max_acceleration == 0.0 {
            value
        } else {
            f32::min(value, m.max_acceleration)
        };
    }
    fn set_retract_acceleration(&mut self, mode: usize, value: f32) {
        let m = &mut self.time_processor.machines[mode];
        m.retract_acceleration = if m.max_retract_acceleration == 0.0 {
            value
        } else {
            f32::min(value, m.max_retract_acceleration)
        };
    }
    fn set_travel_acceleration(&mut self, mode: usize, value: f32) {
        let m = &mut self.time_processor.machines[mode];
        m.travel_acceleration = if m.max_travel_acceleration == 0.0 {
            value
        } else {
            f32::min(value, m.max_travel_acceleration)
        };
    }

    fn get_filament_load_time(&self) -> f32 {
        if self.time_processor.extruder_unloaded {
            0.0
        } else {
            self.time_processor.filament_load_times
        }
    }
    fn get_filament_unload_time(&self) -> f32 {
        if self.time_processor.extruder_unloaded {
            0.0
        } else {
            self.time_processor.filament_unload_times
        }
    }

    /// `GCodeProcessor::simulate_st_synchronize`.
    fn simulate_st_synchronize(&mut self, additional_time: f32) {
        for m in self.time_processor.machines.iter_mut() {
            m.simulate_st_synchronize(additional_time);
        }
    }

    /// `GCodeProcessor::process_custom_gcode_time`.
    fn process_custom_gcode_time(&mut self, code: custom_gcode::Type) {
        for m in self.time_processor.machines.iter_mut() {
            if !m.enabled {
                continue;
            }
            m.gcode_time.needed = true;
            m.simulate_st_synchronize(0.0);
            if m.gcode_time.cache != 0.0 {
                let cache = m.gcode_time.cache;
                m.gcode_time.times.push((code, cache));
                m.gcode_time.cache = 0.0;
            }
        }
    }

    /// `GCodeProcessor::process_filaments`.
    fn process_filaments(&mut self, code: custom_gcode::Type) {
        if code == custom_gcode::Type::ColorChange {
            self.used_filaments.process_color_change_cache();
        }
        if code == custom_gcode::Type::ToolChange {
            let id = self.get_filament_id(true).max(0) as usize;
            self.used_filaments.process_model_cache(id);
            self.used_filaments.process_support_cache(id);
            self.used_filaments.process_total_volume_cache(id);
            let last_extruder_id = self.get_extruder_id(true).max(0) as usize;
            if last_extruder_id < self.remaining_volume.len() && last_extruder_id < self.nozzle_volume.len() {
                self.remaining_volume[last_extruder_id] = self.nozzle_volume[last_extruder_id];
            }
        }
    }

    // -- moves -------------------------------------------------------------

    #[inline]
    fn absolute_position(&self, axis: usize, line: &GCodeLine) -> f64 {
        let mut is_relative = self.global_positioning_type == EPositioningType::Relative;
        if axis == E {
            is_relative |= self.e_local_positioning_type == EPositioningType::Relative;
        }
        if line.has(axis) {
            let scale = if self.units == EUnits::Inches {
                INCHES_TO_MM
            } else {
                1.0
            };
            let ret = line.value(axis) * scale;
            if is_relative {
                self.start_position[axis] + ret as f64
            } else {
                self.origin[axis] + ret as f64
            }
        } else {
            self.start_position[axis]
        }
    }

    /// The `extract_absolute_position_on_axis` *lambda* of the axes-based
    /// `process_G1` (GCodeProcessor.cpp:3751-3766), which takes the value
    /// already extracted as an `optional<double>` instead of a G-code line.
    #[inline]
    fn absolute_position_value(&self, axis: usize, value: Option<f64>) -> f64 {
        let mut is_relative = self.global_positioning_type == EPositioningType::Relative;
        if axis == E {
            is_relative |= self.e_local_positioning_type == EPositioningType::Relative;
        }
        match value {
            Some(v) => {
                let lengths_scale_factor = if self.units == EUnits::Inches {
                    INCHES_TO_MM as f64
                } else {
                    1.0
                };
                let ret = v * lengths_scale_factor;
                if is_relative {
                    self.start_position[axis] + ret
                } else {
                    self.origin[axis] + ret
                }
            }
            None => self.start_position[axis],
        }
    }

    fn move_type(&self, delta_pos: &[f64; 4]) -> EMoveType {
        if self.wiping {
            EMoveType::Wipe
        } else if delta_pos[E] < 0.0 {
            if delta_pos[X] != 0.0 || delta_pos[Y] != 0.0 || delta_pos[Z] != 0.0 {
                EMoveType::Travel
            } else {
                EMoveType::Retract
            }
        } else if delta_pos[E] > 0.0 {
            if delta_pos[X] == 0.0 && delta_pos[Y] == 0.0 {
                if delta_pos[Z] == 0.0 {
                    EMoveType::Unretract
                } else {
                    EMoveType::Travel
                }
            } else {
                EMoveType::Extrude
            }
        } else if delta_pos[X] != 0.0 || delta_pos[Y] != 0.0 || delta_pos[Z] != 0.0 {
            EMoveType::Travel
        } else {
            EMoveType::Noop
        }
    }

    /// `GCodeProcessor::process_G1` (and `process_G0`).
    /// `GCodeProcessor::process_G1(line, remaining_internal_g1_lines)`
    /// (GCodeProcessor.cpp:3714-3724): extract the axes from the line and hand
    /// over to the axes-based overload. Upstream drops
    /// `remaining_internal_g1_lines` here -- only the `G2`/`G3` discretisation
    /// passes it, and that goes through the axes-based overload directly -- so
    /// the parameter is not carried over.
    fn process_g1(&mut self, line: &GCodeLine) {
        let mut g1_axes: [Option<f64>; 4] = [None; 4];
        if line.has_x() {
            g1_axes[X] = Some(line.x() as f64);
        }
        if line.has_y() {
            g1_axes[Y] = Some(line.y() as f64);
        }
        if line.has_z() {
            g1_axes[Z] = Some(line.z() as f64);
        }
        if line.has_e() {
            g1_axes[E] = Some(line.e() as f64);
        }
        let g1_feedrate = if line.has_f() { Some(line.f() as f64) } else { None };
        self.process_g1_axes(&g1_axes, g1_feedrate, G1DiscretizationOrigin::G1, None);
    }

    /// `GCodeProcessor::process_G1(axes, feedrate, origin, remaining_internal_g1_lines)`
    /// (GCodeProcessor.cpp:3726).
    fn process_g1_axes(
        &mut self,
        axes: &[Option<f64>; 4],
        feedrate: Option<f64>,
        origin: G1DiscretizationOrigin,
        remaining_internal_g1_lines: Option<u32>,
    ) {
        let filament_id = self.get_filament_id(true).max(0) as usize;
        let last_filament_id = self.get_last_filament_id(true).max(0) as usize;
        let (filament_diameter, filament_density) = self.filament_diameter_density(filament_id);
        let filament_diameter = filament_diameter as f32;
        let filament_radius = 0.5 * filament_diameter;
        let area_filament_cross_section = std::f32::consts::PI * filament_radius * filament_radius;

        self.g1_line_id += 1;

        // enable processing of lines M201/M203/M204/M205
        self.time_processor.machine_envelope_processing_enabled = true;

        // updates axes positions from line
        for a in X..=E {
            self.end_position[a] = self.absolute_position_value(a, axes[a]);
        }

        // updates feedrate from line, if present
        if let Some(f) = feedrate {
            self.feedrate = (f * MMMIN_TO_MMSEC as f64) as f32;
        }

        let mut max_abs_delta = 0.0f32;
        let mut delta_pos = [0.0f64; 4];
        for a in X..=E {
            delta_pos[a] = self.end_position[a] - self.start_position[a];
            max_abs_delta = f32::max(max_abs_delta, delta_pos[a].abs() as f32);
        }

        // no displacement, return
        if max_abs_delta == 0.0 {
            return;
        }

        let type_ = self.move_type(&delta_pos);
        if type_ == EMoveType::Extrude {
            let delta_xyz =
                (delta_pos[X] * delta_pos[X] + delta_pos[Y] * delta_pos[Y] + delta_pos[Z] * delta_pos[Z])
                    .sqrt() as f32;
            self.travel_dist = delta_xyz;
            let volume_extruded_filament = area_filament_cross_section * delta_pos[E] as f32;
            let area_toolpath_cross_section = volume_extruded_filament / delta_xyz;

            match self.extrusion_role {
                ExtrusionRole::SupportMaterial
                | ExtrusionRole::SupportMaterialInterface
                | ExtrusionRole::SupportTransition => self
                    .used_filaments
                    .increase_support_caches(volume_extruded_filament as f64),
                ExtrusionRole::WipeTower => self
                    .used_filaments
                    .increase_wipe_tower_caches(volume_extruded_filament as f64),
                _ => self
                    .used_filaments
                    .increase_model_caches(volume_extruded_filament as f64),
            }
            self.mm3_per_mm = area_toolpath_cross_section;

            if self.forced_height > 0.0 {
                self.height = self.forced_height;
            } else if origin == G1DiscretizationOrigin::G1
                && self.end_position[Z] > (self.extruded_last_z as f64) + EPSILON
            {
                // A `G2`/`G3` segment inherits the height of the arc it came
                // from; only a real `G1` line starts a new layer.
                self.height = (self.end_position[Z] - self.extruded_last_z as f64) as f32;
            }
            if self.height == 0.0 {
                self.height = DEFAULT_TOOLPATH_HEIGHT;
            }
            if self.end_position[Z] == 0.0 {
                self.end_position[Z] = self.height as f64;
            }
            if origin == G1DiscretizationOrigin::G1 {
                self.extruded_last_z = self.end_position[Z] as f32;
            }
            let h = self.height;
            self.options_z_corrector_update(h);

            let de = delta_pos[E] as f32;
            if self.forced_width > 0.0 {
                self.width = self.forced_width;
            } else if self.extrusion_role == ExtrusionRole::ExternalPerimeter {
                // cross section: rectangle
                self.width = de
                    * (std::f64::consts::PI
                        * (1.05 * filament_radius as f64)
                        * (1.05 * filament_radius as f64)) as f32
                    / (delta_xyz * self.height);
            } else if matches!(
                self.extrusion_role,
                ExtrusionRole::BridgeInfill | ExtrusionRole::InternalBridgeInfill | ExtrusionRole::None
            ) {
                // cross section: circle
                self.width = filament_diameter * (de / delta_xyz).sqrt();
            } else {
                // cross section: rectangle + 2 semicircles
                self.width = de
                    * (std::f64::consts::PI * (filament_radius as f64) * (filament_radius as f64)) as f32
                    / (delta_xyz * self.height)
                    + (1.0 - 0.25 * std::f64::consts::PI) as f32 * self.height;
            }
            if self.width == 0.0 {
                self.width = DEFAULT_TOOLPATH_WIDTH;
            }
            self.width = f32::min(self.width, f32::max(2.0, 4.0 * self.height));
        } else if type_ == EMoveType::Unretract && self.flushing {
            let extruder_id = self.get_extruder_id(true).max(0) as usize;
            let volume_flushed_filament = area_filament_cross_section * delta_pos[E] as f32;
            if self.remaining_volume[extruder_id] > volume_flushed_filament {
                self.used_filaments
                    .update_flush_per_filament(last_filament_id, volume_flushed_filament as f64);
                self.remaining_volume[extruder_id] -= volume_flushed_filament;
            } else {
                let rem = self.remaining_volume[extruder_id];
                self.used_filaments
                    .update_flush_per_filament(last_filament_id, rem as f64);
                self.used_filaments
                    .update_flush_per_filament(filament_id, (volume_flushed_filament - rem) as f64);
                self.remaining_volume[extruder_id] = 0.0;
            }
        }

        // ---- time estimate section ----
        let sq_xyz_length =
            (delta_pos[X] * delta_pos[X] + delta_pos[Y] * delta_pos[Y] + delta_pos[Z] * delta_pos[Z]) as f32;
        let distance = if sq_xyz_length > 0.0 {
            sq_xyz_length.sqrt()
        } else {
            delta_pos[E].abs() as f32
        };
        let is_extrusion_only_move =
            delta_pos[X] == 0.0 && delta_pos[Y] == 0.0 && delta_pos[Z] == 0.0 && delta_pos[E] != 0.0;
        let inv_distance = 1.0f32 / distance;

        for i in 0..TIME_MODE_COUNT {
            if !self.time_processor.machines[i].enabled {
                continue;
            }

            let mut curr = self.time_processor.machines[i].curr;
            let prev = self.time_processor.machines[i].prev;

            curr.feedrate = if delta_pos[E] == 0.0 {
                self.minimum_travel_feedrate(i, self.feedrate)
            } else {
                self.minimum_feedrate(i, self.feedrate)
            };

            curr.enter_direction = Vec3f::new(delta_pos[X] as f32, delta_pos[Y] as f32, delta_pos[Z] as f32);
            let norm = arc::norm3(curr.enter_direction);
            if !is_extrusion_only_move {
                curr.enter_direction = Vec3f::new(
                    curr.enter_direction.x / norm,
                    curr.enter_direction.y / norm,
                    curr.enter_direction.z / norm,
                );
            }
            curr.exit_direction = curr.enter_direction;

            let mut block = TimeBlock {
                move_type: type_,
                role: if type_ != EMoveType::Travel || self.extrusion_role == ExtrusionRole::Custom {
                    self.extrusion_role
                } else {
                    ExtrusionRole::None
                },
                distance,
                g1_line_id: self.g1_line_id,
                remaining_internal_g1_lines: remaining_internal_g1_lines.unwrap_or(0),
                layer_id: self.layer_id.max(1),
                ..Default::default()
            };
            block.flags.prepare_stage = self.processing_start_custom_gcode;

            // BBS: limit the cruise according to centripetal acceleration
            if (prev.exit_direction.x != 0.0 || prev.exit_direction.y != 0.0)
                && (curr.enter_direction.x != 0.0 || curr.enter_direction.y != 0.0)
            {
                let v1 = arc::normalize3(Vec3f::new(prev.exit_direction.x, prev.exit_direction.y, 0.0));
                let v2 = arc::normalize3(Vec3f::new(curr.enter_direction.x, curr.enter_direction.y, 0.0));
                let norm_diff = arc::norm3(Vec3f::new(v2.x - v1.x, v2.y - v1.y, 0.0));
                if norm_diff < 0.5 && norm_diff > 0.00001 {
                    let dot = v1.x * v2.x + v1.y * v2.y;
                    let cross = v1.x * v2.y - v1.y * v2.x;
                    let angle = (cross as f64).atan2(dot as f64) as f32;
                    let sin_theta_2 = ((1.0 - angle.cos()) * 0.5).sqrt();
                    let r = ((delta_pos[X] * delta_pos[X] + delta_pos[Y] * delta_pos[Y]).sqrt() as f32) * 0.5
                        / sin_theta_2;
                    let acc = self.get_acceleration(i);
                    curr.feedrate = f32::min(curr.feedrate, (acc * r).sqrt());
                }
            }

            // calculates block cruise feedrate
            let mut min_feedrate_factor = 1.0f32;
            for a in X..=E {
                curr.axis_feedrate[a] = curr.feedrate as f64 * delta_pos[a] * inv_distance as f64;
                if a == E {
                    curr.axis_feedrate[a] *=
                        self.time_processor.machines[i].extrude_factor_override_percentage as f64;
                }
                curr.abs_axis_feedrate[a] = curr.axis_feedrate[a].abs();
                if curr.abs_axis_feedrate[a] != 0.0 {
                    let axis_max_feedrate = self.get_axis_max_feedrate(i, a, self.extruder_id as i32);
                    if axis_max_feedrate != 0.0 {
                        min_feedrate_factor = f32::min(
                            min_feedrate_factor,
                            (axis_max_feedrate as f64 / curr.abs_axis_feedrate[a]) as f32,
                        );
                    }
                }
            }
            curr.feedrate *= min_feedrate_factor;
            block.feedrate_profile.cruise = curr.feedrate;
            if min_feedrate_factor < 1.0 {
                for a in X..=E {
                    curr.axis_feedrate[a] *= min_feedrate_factor as f64;
                    curr.abs_axis_feedrate[a] *= min_feedrate_factor as f64;
                }
            }

            // calculates block acceleration
            let mut acceleration = if type_ == EMoveType::Travel {
                self.get_travel_acceleration(i)
            } else if is_extrusion_only_move {
                self.get_retract_acceleration(i)
            } else {
                self.get_acceleration(i)
            };
            for a in X..=E {
                let axis_max_acceleration = self.get_axis_max_acceleration(i, a, self.extruder_id as i32);
                if acceleration as f64 * delta_pos[a].abs() * inv_distance as f64
                    > axis_max_acceleration as f64
                {
                    acceleration =
                        (axis_max_acceleration as f64 / (delta_pos[a].abs() * inv_distance as f64)) as f32;
                }
            }
            block.acceleration = acceleration;

            // calculates block exit feedrate
            curr.safe_feedrate = block.feedrate_profile.cruise;
            for a in X..=E {
                let axis_max_jerk = self.get_axis_max_jerk(i, a);
                if curr.abs_axis_feedrate[a] > axis_max_jerk as f64 {
                    curr.safe_feedrate = f32::min(curr.safe_feedrate, axis_max_jerk);
                }
            }
            block.feedrate_profile.exit = curr.safe_feedrate;

            let vmax_junction = self.compute_vmax_junction(i, &block, &curr, &prev);

            let v_allowable = max_allowable_speed(-acceleration, curr.safe_feedrate, block.distance);
            block.feedrate_profile.entry = f32::min(vmax_junction, v_allowable);
            block.max_entry_speed = vmax_junction;
            block.flags.nominal_length = block.feedrate_profile.cruise <= v_allowable;
            block.flags.recalculate = true;
            block.safe_feedrate = curr.safe_feedrate;

            block.calculate_trapezoid();

            let machine = &mut self.time_processor.machines[i];
            machine.prev = curr;
            machine.curr = curr;
            machine.blocks.push(block);

            if machine.blocks.len() > time::Planner::REFRESH_THRESHOLD {
                machine.calculate_time(time::Planner::QUEUE_SIZE, 0.0);
            }
        }

        self.update_seams_detector(type_, filament_id);
        self.update_spiral_vase_layers(delta_pos[Z], type_);
        let _ = filament_density;

        // store move
        self.store_move_vertex(type_, EMovePathType::NoopMove);
    }

    /// The common junction-speed (jerk) computation of G1 / VG1 / G2-G3.
    fn compute_vmax_junction(
        &self,
        i: usize,
        block: &TimeBlock,
        curr: &time::State,
        prev: &time::State,
    ) -> f32 {
        const PREVIOUS_FEEDRATE_THRESHOLD: f32 = 0.0001;
        let mut vmax_junction = curr.safe_feedrate;
        if !self.time_processor.machines[i].blocks.is_empty() && prev.feedrate > PREVIOUS_FEEDRATE_THRESHOLD {
            let prev_speed_larger = prev.feedrate > block.feedrate_profile.cruise;
            let smaller_speed_factor = if prev_speed_larger {
                block.feedrate_profile.cruise / prev.feedrate
            } else {
                prev.feedrate / block.feedrate_profile.cruise
            };
            vmax_junction = if prev_speed_larger {
                block.feedrate_profile.cruise
            } else {
                prev.feedrate
            };

            let mut v_factor = 1.0f32;
            let mut limited = false;

            for a in X..=E {
                if a == X {
                    let mut exit_v = Vec3f::new(
                        prev.feedrate * prev.exit_direction.x,
                        prev.feedrate * prev.exit_direction.y,
                        prev.feedrate * prev.exit_direction.z,
                    );
                    if prev_speed_larger {
                        exit_v = Vec3f::new(
                            exit_v.x * smaller_speed_factor,
                            exit_v.y * smaller_speed_factor,
                            exit_v.z * smaller_speed_factor,
                        );
                    }
                    let entry_v = Vec3f::new(
                        block.feedrate_profile.cruise * curr.enter_direction.x,
                        block.feedrate_profile.cruise * curr.enter_direction.y,
                        block.feedrate_profile.cruise * curr.enter_direction.z,
                    );
                    let mut jerk_v = Vec3f::new(
                        (entry_v.x - exit_v.x).abs(),
                        (entry_v.y - exit_v.y).abs(),
                        (entry_v.z - exit_v.z).abs(),
                    );
                    let max_xyz_jerk_v = self.get_xyz_max_jerk(i);
                    let jerk_arr = [jerk_v.x, jerk_v.y, jerk_v.z];
                    let max_arr = [max_xyz_jerk_v.x, max_xyz_jerk_v.y, max_xyz_jerk_v.z];
                    let mut jerk_cur = jerk_arr;
                    for k in 0..3 {
                        if jerk_cur[k] > max_arr[k] {
                            v_factor *= max_arr[k] / jerk_cur[k];
                            for item in jerk_cur.iter_mut() {
                                *item *= v_factor;
                            }
                            limited = true;
                        }
                    }
                    jerk_v = Vec3f::new(jerk_cur[0], jerk_cur[1], jerk_cur[2]);
                    let _ = jerk_v;
                } else if a == Y || a == Z {
                    continue;
                } else {
                    let mut v_exit = prev.axis_feedrate[a] as f32;
                    let mut v_entry = curr.axis_feedrate[a] as f32;
                    if prev_speed_larger {
                        v_exit *= smaller_speed_factor;
                    }
                    if limited {
                        v_exit *= v_factor;
                        v_entry *= v_factor;
                    }
                    let jerk = if v_exit > v_entry {
                        if v_entry > 0.0 || v_exit < 0.0 {
                            v_exit - v_entry
                        } else {
                            f32::max(v_exit, -v_entry)
                        }
                    } else if v_entry < 0.0 || v_exit > 0.0 {
                        v_entry - v_exit
                    } else {
                        f32::max(-v_exit, v_entry)
                    };
                    let axis_max_jerk = self.get_axis_max_jerk(i, a);
                    if jerk > axis_max_jerk {
                        v_factor *= axis_max_jerk / jerk;
                        limited = true;
                    }
                }
            }

            if limited {
                vmax_junction *= v_factor;
            }

            let vmax_junction_threshold = vmax_junction * 0.99;
            // Not coasting: the machine will stop and start anyway.
            if prev.safe_feedrate > vmax_junction_threshold && curr.safe_feedrate > vmax_junction_threshold {
                vmax_junction = curr.safe_feedrate;
            }
        }
        vmax_junction
    }

    fn update_seams_detector(&mut self, type_: EMoveType, filament_id: usize) {
        let plate_offset = Vec3f::new(self.x_offset as f32, self.y_offset as f32, 0.0);
        let eo = self.extruder_offsets[filament_id.min(self.extruder_offsets.len() - 1)];
        // Upstream reads `m_result.moves.back()` unconditionally, which is undefined
        // behaviour on the very first move of a buffer processed without a preceding
        // `initialize()`: the seam detector runs before `store_move_vertex` has pushed
        // anything. There is no defined upstream behaviour to reproduce, so take the
        // benign reading -- with no previous move there is no seam to update yet.
        let Some(last) = self.result.moves.last() else {
            return;
        };
        let back = last.position;
        let new_pos = Vec3f::new(
            back.x - eo.x - plate_offset.x,
            back.y - eo.y - plate_offset.y,
            back.z - eo.z - plate_offset.z,
        );

        if self.seams_detector.active {
            if type_ == EMoveType::Extrude && self.extrusion_role == ExtrusionRole::ExternalPerimeter {
                if self.seams_detector.first_vertex.is_none() {
                    self.seams_detector.first_vertex = Some(new_pos);
                } else if self.detect_layer_based_on_tag {
                    let first_vertex = self.seams_detector.first_vertex.unwrap();
                    if new_pos.z > first_vertex.z {
                        self.seams_detector.first_vertex = Some(new_pos);
                    }
                }
            } else if (type_ != EMoveType::Extrude
                || (self.extrusion_role != ExtrusionRole::ExternalPerimeter
                    && self.extrusion_role != ExtrusionRole::OverhangPerimeter))
                && self.seams_detector.first_vertex.is_some()
            {
                let curr_pos = [self.end_position[X], self.end_position[Y], self.end_position[Z]];
                let first_vertex = self.seams_detector.first_vertex.unwrap();
                let d = Vec3f::new(
                    new_pos.x - first_vertex.x,
                    new_pos.y - first_vertex.y,
                    new_pos.z - first_vertex.z,
                );
                if d.x * d.x + d.y * d.y + d.z * d.z < 0.0625 {
                    self.end_position[X] = (0.5 * (new_pos.x + first_vertex.x)) as f64;
                    self.end_position[Y] = (0.5 * (new_pos.y + first_vertex.y)) as f64;
                    self.end_position[Z] = (0.5 * (new_pos.z + first_vertex.z) + self.z_offset) as f64;
                    self.store_move_vertex(EMoveType::Seam, EMovePathType::NoopMove);
                    self.end_position[X] = curr_pos[0];
                    self.end_position[Y] = curr_pos[1];
                    self.end_position[Z] = curr_pos[2];
                }
                self.seams_detector.activate(false);
            }
        } else if type_ == EMoveType::Extrude && self.extrusion_role == ExtrusionRole::ExternalPerimeter {
            self.seams_detector.activate(true);
            self.seams_detector.first_vertex = Some(new_pos);
        }
    }

    fn update_spiral_vase_layers(&mut self, delta_z: f64, type_: EMoveType) {
        if self.detect_layer_based_on_tag && !self.result.spiral_vase_layers.is_empty() {
            if delta_z >= 0.0 && type_ == EMoveType::Extrude {
                let current_z = self.end_position[Z] as f32;
                let last = self.result.spiral_vase_layers.last_mut().unwrap();
                if last.0 == f32::MAX {
                    last.0 = current_z;
                } else {
                    last.0 = f32::max(last.0, current_z);
                }
            }
            if !self.result.moves.is_empty() {
                let id = self.result.moves.len() - 1 - self.seams_count;
                self.result.spiral_vase_layers.last_mut().unwrap().1 .1 = id;
            }
        }
    }

    /// `GCodeProcessor::process_VG1`: like `process_G1` but the move is not stored.
    fn process_vg1(&mut self, line: &GCodeLine) {
        // The upstream implementation is a near-verbatim copy of process_G1
        // that (a) uses m_virtual_flushing instead of m_flushing and (b) does
        // not call store_move_vertex(). Re-using process_G1 would store the
        // move, so the flags are swapped around the call instead.
        let saved_flushing = self.flushing;
        self.flushing = self.virtual_flushing;
        let moves_len = self.result.moves.len();
        self.process_g1(line);
        self.flushing = saved_flushing;
        // do not save the move
        if self.result.moves.len() > moves_len {
            self.result.moves.truncate(moves_len);
        }
    }

    /// `GCodeProcessor::process_G2_G3` (GCodeProcessor.cpp:4448-4746).
    ///
    /// v2.3.2 replaced the pin's single-block arc estimate (one `TimeBlock`
    /// per `G2`/`G3`, with the cruise feedrate capped by the centripetal
    /// acceleration) with the firmware's own arc discretisation: the arc is
    /// split into `G1` segments and each segment is planned as an ordinary
    /// `G1` block, which is what the firmware itself does and what the time in
    /// OrcaSlicer's own G-code header is computed from.
    ///
    /// Two discretisations, picked by the G-code flavor:
    ///
    /// * `gcfMarlinFirmware`: `plan_arc()` of Prusa-Firmware-Buddy's Marlin,
    ///   which sizes the segments from the deviation, the feedrate and two
    ///   absolute bounds;
    /// * everything else: `mc_arc()` of Prusa-Firmware, with the segment count
    ///   from [`arc::arc_discretization_steps`] at a 0.0125 mm tolerance.
    ///
    /// Neither reads `P`, the full-turn repeat count BBL printers write on a
    /// layer-change lift: a `G2`/`G3` whose end point is its start point is
    /// taken to be exactly one full circle.
    fn process_g2_g3(&mut self, line: &GCodeLine, clockwise: bool) {
        #[derive(PartialEq, Eq)]
        enum EFitting {
            None,
            IJ,
            R,
        }
        let mut fitting = EFitting::None;
        let mut has_i = false;
        let mut has_j = false;
        if line.has_char(b'R') {
            fitting = EFitting::R;
        } else {
            has_i = line.has_char(b'I');
            has_j = line.has_char(b'J');
            if has_i || has_j {
                fitting = EFitting::IJ;
            }
        }

        if fitting == EFitting::None {
            return;
        }

        // Upstream derives `area_filament_cross_section` here and hands it to
        // `extract_absolute_position_on_axis` and `adjust_target`; both use it
        // only in their commented-out `m_use_volumetric_e` branches, so it is
        // not computed.
        let mut end_position = self.start_position;
        for a in X..=E {
            end_position[a] = self.absolute_position(a, line);
        }

        // relative center
        let mut rel_center = Vec3f::new(0.0, 0.0, 0.0);
        if fitting == EFitting::R {
            let Some(r) = line.has_value(b'R') else {
                return;
            };
            if r == 0.0 {
                return;
            }
            let c = arc::arc_center(
                Vec2f::new(self.start_position[X] as f32, self.start_position[Y] as f32),
                Vec2f::new(end_position[X] as f32, end_position[Y] as f32),
                r,
                !clockwise,
            );
            rel_center.x = c.x - self.start_position[X] as f32;
            rel_center.y = c.y - self.start_position[Y] as f32;
        } else {
            debug_assert!(fitting == EFitting::IJ);
            if has_i {
                match line.has_value(b'I') {
                    Some(v) => rel_center.x = v,
                    None => return,
                }
            }
            if has_j {
                match line.has_value(b'J') {
                    Some(v) => rel_center.y = v,
                    None => return,
                }
            }
        }

        // scale center, if needed
        if self.units == EUnits::Inches {
            rel_center *= INCHES_TO_MM;
        }

        // The `Arc` local struct of upstream, flattened: `start`, `end` and
        // `center` as `Vec3d`, the rest as the values derived from them.
        let arc_start = Vec3d::new(
            self.start_position[X],
            self.start_position[Y],
            self.start_position[Z],
        );
        let arc_center =
            arc_start + Vec3d::new(rel_center.x as f64, rel_center.y as f64, rel_center.z as f64);
        let arc_end = Vec3d::new(end_position[X], end_position[Y], end_position[Z]);
        let delta_x = arc_end.x - arc_start.x;
        let delta_y = arc_end.y - arc_start.y;
        let delta_z = arc_end.z - arc_start.z;
        let rel_arc_start = arc_start - arc_center;
        let rel_arc_end = arc_end - arc_center;
        let start_radius = rel_arc_start.norm();

        // radii: upstream notices a start/end radius mismatch above 0.001 and
        // leaves a "what to do ???", so there is nothing to port.

        // updates feedrate from line
        let feedrate: Option<f32> = if line.has_f() {
            // `m_feed_multiply.current` is 1.0 upstream too (the field is unused).
            Some(1.0 * line.f() * MMMIN_TO_MMSEC)
        } else {
            None
        };

        // updates extrusion from line
        let extrusion: Option<f32> = if line.has_e() {
            Some((end_position[E] - self.start_position[E]) as f32)
        } else {
            None
        };

        // arc angle
        let angle = if delta_x.abs() < EPSILON && delta_y.abs() < EPSILON {
            // is_full_circle()
            2.0 * std::f64::consts::PI
        } else {
            let mut angle = (rel_arc_start.x * rel_arc_end.y - rel_arc_start.y * rel_arc_end.x)
                .atan2(rel_arc_start.x * rel_arc_end.x + rel_arc_start.y * rel_arc_end.y);
            if angle < 0.0 {
                angle += 2.0 * std::f64::consts::PI;
            }
            if clockwise {
                angle -= 2.0 * std::f64::consts::PI;
            }
            angle
        };

        let length = angle * start_radius;
        let travel_length = (length * length + delta_z * delta_z).sqrt();
        if travel_length < 0.001 {
            return;
        }

        if self.flavor == GCodeFlavor::MarlinFirmware {
            // calculate arc segments
            // reference:
            // Prusa-Firmware-Buddy\lib\Marlin\Marlin\src\gcode\motion\G2_G3.cpp - plan_arc()
            const MAX_ARC_DEVIATION: f32 = 0.02;
            const MIN_ARC_SEGMENTS_PER_SEC: f32 = 50.0;
            const MIN_ARC_SEGMENT_MM: f32 = 0.1;
            const MAX_ARC_SEGMENT_MM: f32 = 2.0;
            let feedrate_mm_s = feedrate.unwrap_or(self.feedrate);
            let radius_mm = arc::norm3(rel_center);
            let segment_mm = f32::min(
                (8.0 * radius_mm * MAX_ARC_DEVIATION).sqrt(),
                feedrate_mm_s * (1.0 / MIN_ARC_SEGMENTS_PER_SEC),
            )
            .clamp(MIN_ARC_SEGMENT_MM, MAX_ARC_SEGMENT_MM);
            let flat_mm = (radius_mm as f64 * angle.abs()) as f32;
            let segments = usize::max((flat_mm / segment_mm + 0.8) as usize, 1);

            let mut prev_target = self.start_position;

            if segments > 1 {
                let inv_segments = 1.0f32 / segments as f32;
                let theta_per_segment = angle as f32 * inv_segments;
                let cos_t = theta_per_segment.cos();
                let sin_t = theta_per_segment.sin();
                let z_per_segment = (delta_z * inv_segments as f64) as f32;
                let extruder_per_segment = extrusion.map_or(0.0, |e| e * inv_segments);

                const N_ARC_CORRECTION: usize = 25;
                let mut arc_recalc_count = N_ARC_CORRECTION;

                let mut rvec = Vec2f::new(-rel_center.x, -rel_center.y);
                let mut arc_target = [0.0f64, 0.0f64, self.start_position[Z], self.start_position[E]];
                for i in 1..segments {
                    // `if (--arc_recalc_count)`
                    arc_recalc_count -= 1;
                    if arc_recalc_count != 0 {
                        // Apply vector rotation matrix to previous rvec.a / 1
                        let r_new_y = rvec.x * sin_t + rvec.y * cos_t;
                        rvec.x = rvec.x * cos_t - rvec.y * sin_t;
                        rvec.y = r_new_y;
                    } else {
                        arc_recalc_count = N_ARC_CORRECTION;
                        // Arc correction to radius vector. Computed only every
                        // N_ARC_CORRECTION increments. Compute exact location by
                        // applying the transformation matrix from the initial
                        // radius vector (= -offset).
                        let ti = i as f32 * theta_per_segment;
                        let cos_ti = ti.cos();
                        let sin_ti = ti.sin();
                        rvec.x = -rel_center.x * cos_ti + rel_center.y * sin_ti;
                        rvec.y = -rel_center.x * sin_ti - rel_center.y * cos_ti;
                    }

                    // Update arc_target location
                    arc_target[X] = arc_center.x + rvec.x as f64;
                    arc_target[Y] = arc_center.y + rvec.y as f64;
                    arc_target[Z] += z_per_segment as f64;
                    arc_target[E] += extruder_per_segment as f64;

                    // this is required because we are skipping the call to
                    // process_gcode_line()
                    self.start_position = self.end_position;
                    let target = self.adjust_arc_target(&arc_target, &prev_target);
                    self.internal_only_g1_line(
                        &target,
                        z_per_segment != 0.0,
                        if i == 1 { feedrate } else { None },
                        extrusion,
                        Some((segments - i) as u32),
                    );
                    prev_target = arc_target;
                }
            }

            // Ensure last segment arrives at target location.
            self.start_position = self.end_position;
            let target = self.adjust_arc_target(&end_position, &prev_target);
            self.internal_only_g1_line(
                &target,
                delta_z != 0.0,
                if segments == 1 { feedrate } else { None },
                extrusion,
                None,
            );
        } else {
            // calculate arc segments
            // reference:
            // Prusa-Firmware\Firmware\motion_control.cpp - mc_arc()
            const GCODE_ARC_TOLERANCE: f64 = 0.0125;
            let segments = arc::arc_discretization_steps(start_radius, angle.abs(), GCODE_ARC_TOLERANCE);

            let inv_segment = 1.0 / segments as f64;
            let theta_per_segment = angle * inv_segment;
            let z_per_segment = delta_z * inv_segment;
            let extruder_per_segment = extrusion.map_or(0.0, |e| e as f64 * inv_segment);
            let sq_theta_per_segment = theta_per_segment * theta_per_segment;
            let cos_t = 1.0 - 0.5 * sq_theta_per_segment;
            let sin_t = theta_per_segment - sq_theta_per_segment * theta_per_segment / 6.0;

            let mut prev_target = self.start_position;
            let mut arc_target = [0.0f64; 4];

            // Initialize the linear axis
            arc_target[Z] = self.start_position[Z];

            // Initialize the extruder axis
            arc_target[E] = self.start_position[E];

            const N_ARC_CORRECTION: usize = 25;
            let mut curr_rel_arc_start = rel_arc_start;
            let mut count: usize = N_ARC_CORRECTION;

            for i in 1..segments {
                // `if (count-- == 0)`: the counter wraps on the reset iteration,
                // which is harmless because that branch assigns it straight away.
                let correct = count == 0;
                count = count.wrapping_sub(1);
                if correct {
                    let cos_ti = (i as f64 * theta_per_segment).cos();
                    let sin_ti = (i as f64 * theta_per_segment).sin();
                    curr_rel_arc_start.x = -(rel_center.x as f64) * cos_ti + (rel_center.y as f64) * sin_ti;
                    curr_rel_arc_start.y = -(rel_center.x as f64) * sin_ti - (rel_center.y as f64) * cos_ti;
                    count = N_ARC_CORRECTION;
                } else {
                    // `const float r_axisi = ...`: upstream rounds the rotated
                    // ordinate to `float` before storing it back into the
                    // `double` vector, and that rounding is part of the result.
                    let r_axisi = (curr_rel_arc_start.x * sin_t + curr_rel_arc_start.y * cos_t) as f32;
                    curr_rel_arc_start.x = curr_rel_arc_start.x * cos_t - curr_rel_arc_start.y * sin_t;
                    curr_rel_arc_start.y = r_axisi as f64;
                }

                // Update arc_target location
                arc_target[X] = arc_center.x + curr_rel_arc_start.x;
                arc_target[Y] = arc_center.y + curr_rel_arc_start.y;
                arc_target[Z] += z_per_segment;
                arc_target[E] += extruder_per_segment;

                // this is required because we are skipping the call to
                // process_gcode_line()
                self.start_position = self.end_position;
                let target = self.adjust_arc_target(&arc_target, &prev_target);
                self.internal_only_g1_line(
                    &target,
                    z_per_segment != 0.0,
                    if i == 1 { feedrate } else { None },
                    extrusion,
                    Some((segments - i) as u32),
                );
                prev_target = arc_target;
            }

            // Ensure last segment arrives at target location.
            self.start_position = self.end_position;
            let target = self.adjust_arc_target(&end_position, &prev_target);
            self.internal_only_g1_line(
                &target,
                delta_z != 0.0,
                if segments == 1 { feedrate } else { None },
                extrusion,
                None,
            );
        }
    }

    /// The `adjust_target` lambda of `process_G2_G3` (GCodeProcessor.cpp:4578-4596):
    /// turn an absolute arc segment target back into what a `G1` line carrying
    /// it would have said, so that `process_G1` re-derives the same absolute
    /// position.
    fn adjust_arc_target(&self, target: &[f64; 4], prev_position: &[f64; 4]) -> [f64; 4] {
        let mut ret = *target;
        if self.global_positioning_type == EPositioningType::Relative {
            for a in X..=E {
                ret[a] -= prev_position[a];
            }
        } else if self.e_local_positioning_type == EPositioningType::Relative {
            ret[E] -= prev_position[E];
        }

        let lengths_scale_factor = if self.units == EUnits::Inches {
            INCHES_TO_MM as f64
        } else {
            1.0
        };
        for a in X..=E {
            ret[a] /= lengths_scale_factor;
        }
        ret
    }

    /// The `internal_only_g1_line` lambda of `process_G2_G3`
    /// (GCodeProcessor.cpp:4598-4609).
    fn internal_only_g1_line(
        &mut self,
        target: &[f64; 4],
        has_z: bool,
        feedrate: Option<f32>,
        extrusion: Option<f32>,
        remaining_internal_g1_lines: Option<u32>,
    ) {
        let mut g1_axes = [Some(target[X]), Some(target[Y]), None, None];
        let mut g1_feedrate = None;
        if has_z {
            g1_axes[Z] = Some(target[Z]);
        }
        if extrusion.is_some() {
            g1_axes[E] = Some(target[E]);
        }
        if let Some(f) = feedrate {
            g1_feedrate = Some(f as f64 / MMMIN_TO_MMSEC as f64);
        }
        self.process_g1_axes(
            &g1_axes,
            g1_feedrate,
            G1DiscretizationOrigin::G2G3,
            remaining_internal_g1_lines,
        );
    }

    /// `GCodeProcessor::store_move_vertex`.
    fn store_move_vertex(&mut self, type_: EMoveType, path_type: EMovePathType) {
        let filament_id = self.get_filament_id(true).max(0) as usize;
        self.last_line_id = match type_ {
            EMoveType::ColorChange | EMoveType::PausePrint | EMoveType::CustomGCode => self.line_id + 1,
            EMoveType::Seam => self.last_line_id,
            _ => self.line_id,
        };

        let eo = self.extruder_offsets[filament_id.min(self.extruder_offsets.len() - 1)];

        // v2.3.2 discretises every `G2`/`G3` into `G1` segments before it
        // reaches here, so no arc move is ever stored and the arc fields of
        // the vertex (which upstream dropped along with the arc planning) stay
        // at their defaults.
        let position = Vec3f::new(
            self.end_position[X] as f32 + self.x_offset as f32 + eo.x,
            self.end_position[Y] as f32 + self.y_offset as f32 + eo.y,
            (if self.processing_start_custom_gcode {
                self.first_layer_height
            } else {
                self.end_position[Z] as f32 - self.z_offset
            }) + eo.z,
        );

        self.result.moves.push(MoveVertex {
            gcode_id: self.last_line_id,
            type_,
            extrusion_role: self.extrusion_role,
            extruder_id: filament_id as u8,
            cp_color_id: self.cp_color.current,
            position,
            delta_extruder: (self.end_position[E] - self.start_position[E]) as f32,
            feedrate: self.feedrate,
            width: self.width,
            height: self.height,
            mm3_per_mm: self.mm3_per_mm,
            travel_dist: self.travel_dist,
            fan_speed: self.fan_speed,
            temperature: *self.extruder_temps.get(filament_id).unwrap_or(&0.0),
            time: self.result.moves.len() as f32,
            layer_duration: self.layer_id as f32,
            move_path_type: path_type,
            arc_center_position: Vec3f::new(0.0, 0.0, 0.0),
            interpolation_points: Vec::new(),
            object_label_id: self.object_label_id,
            print_z: self.print_z,
        });

        if type_ == EMoveType::Seam {
            self.seams_count += 1;
        }

        // stores stop time placeholders for later use
        if type_ == EMoveType::ColorChange || type_ == EMoveType::PausePrint {
            let g1_line_id = self.g1_line_id;
            for m in self.time_processor.machines.iter_mut() {
                if !m.enabled {
                    continue;
                }
                m.stop_times.push(time::StopTime {
                    g1_line_id,
                    elapsed_time: 0.0,
                });
            }
        }
    }

    // -- individual commands ----------------------------------------------

    fn process_g4(&mut self, line: &GCodeLine) {
        let value_s = line.has_value(b'S');
        let value_p = line.has_value(b'P');
        if value_s.is_some() || value_p.is_some() {
            let t = value_s.unwrap_or(0.0) + value_p.unwrap_or(0.0) * 0.001;
            self.simulate_st_synchronize(t);
        }
    }

    fn process_g29(&mut self) {
        // BBS: hardcoded 260 seconds for G29
        const VALUE_S: f32 = 260.0;
        if self.is_bbl_printer {
            if self.measure_g29_time {
                self.simulate_st_synchronize(VALUE_S);
            }
        } else {
            self.simulate_st_synchronize(VALUE_S);
        }
    }

    fn process_g10(&mut self) {
        let id = self.extruder_id as usize;
        let mut g10 = GCodeLine::new();
        g10.set(
            E,
            -gcode_reader::get_at(&self.parser_config.retraction_length, id) as f32,
            3,
        );
        g10.set(
            F,
            gcode_reader::get_at(&self.parser_config.retraction_speed, id) as f32 * 60.0,
            3,
        );
        self.process_g1(&g10);
    }

    fn process_g11(&mut self) {
        let id = self.extruder_id as usize;
        let mut g11 = GCodeLine::new();
        g11.set(
            E,
            (gcode_reader::get_at(&self.parser_config.retraction_length, id)
                + gcode_reader::get_at(&self.parser_config.retract_restart_extra, id)) as f32,
            3,
        );
        g11.set(
            F,
            gcode_reader::get_at(&self.parser_config.deretraction_speed, id) as f32 * 60.0,
            3,
        );
        self.process_g1(&g11);
    }

    fn process_g28(&mut self, line: &GCodeLine) {
        let mut raw = line.cmd().to_string();
        let mut found = false;
        if line.has_char(b'X') {
            raw.push_str(" X0");
            found = true;
        }
        if line.has_char(b'Y') {
            raw.push_str(" Y0");
            found = true;
        }
        if line.has_char(b'Z') {
            raw.push_str(" Z0");
            found = true;
        }
        if !found {
            raw.push_str(" X0  Y0  Z0");
        }
        let new_line = GCodeReader::parse_single_line(&raw);
        self.process_g1(&new_line);
    }

    fn process_g92(&mut self, line: &GCodeLine) {
        let scale = if self.units == EUnits::Inches {
            INCHES_TO_MM
        } else {
            1.0
        };
        let mut any_found = false;

        if line.has_x() {
            self.origin[X] = self.end_position[X] - (line.x() * scale) as f64;
            any_found = true;
        }
        if line.has_y() {
            self.origin[Y] = self.end_position[Y] - (line.y() * scale) as f64;
            any_found = true;
        }
        if line.has_z() {
            self.origin[Z] = self.end_position[Z] - (line.z() * scale) as f64;
            any_found = true;
        }
        if line.has_e() {
            self.end_position[E] = (line.e() * scale) as f64;
            any_found = true;
        } else {
            self.simulate_st_synchronize(0.0);
        }

        if !any_found && !line.has_unknown_axis() {
            for a in X..=E {
                self.origin[a] = self.end_position[a];
            }
        }
    }

    fn process_m104(&mut self, line: &GCodeLine) {
        let filament_id = self.get_filament_id(true).max(0) as usize;
        if let Some(new_temp) = line.has_value(b'S') {
            if filament_id < self.extruder_temps.len() {
                self.extruder_temps[filament_id] = new_temp;
            }
        }
    }

    fn process_m106(&mut self, line: &GCodeLine) {
        // BBS: both M106 P1 and M106 address the part cooling fan.
        if !line.has_char(b'P') || line.p() == 1.0 {
            self.fan_speed = match line.has_value(b'S') {
                Some(v) => (100.0 / 255.0) * v,
                None => 100.0,
            };
        }
    }

    fn process_m108(&mut self, line: &GCodeLine) {
        // Used by Sailfish to change the active tool.
        if self.flavor != GCodeFlavor::Sailfish {
            return;
        }
        let raw = line.raw().to_string();
        if let Some(pos) = raw.find('T') {
            let cmd = raw[pos..].to_string();
            self.process_t_str(&cmd);
        }
    }

    fn process_m109(&mut self, line: &GCodeLine) {
        let filament_id = self.get_filament_id(true).max(0) as usize;
        if let Some(new_temp) = line.has_value(b'R') {
            if let Some(val) = line.has_value(b'T') {
                let eid = val as usize;
                if eid < self.extruder_temps.len() {
                    self.extruder_temps[eid] = new_temp;
                }
            } else if filament_id < self.extruder_temps.len() {
                self.extruder_temps[filament_id] = new_temp;
            }
        } else if let Some(new_temp) = line.has_value(b'S') {
            if filament_id < self.extruder_temps.len() {
                self.extruder_temps[filament_id] = new_temp;
            }
        }
    }

    fn process_m132(&mut self, line: &GCodeLine) {
        if line.has_char(b'X') {
            self.origin[X] = 0.0;
        }
        if line.has_char(b'Y') {
            self.origin[Y] = 0.0;
        }
        if line.has_char(b'Z') {
            self.origin[Z] = 0.0;
        }
        if line.has_char(b'E') {
            self.origin[E] = 0.0;
        }
    }

    fn process_m135(&mut self, line: &GCodeLine) {
        // Used by MakerWare to change the active tool.
        if self.flavor != GCodeFlavor::MakerWare {
            return;
        }
        let raw = line.raw().to_string();
        if let Some(pos) = raw.find('T') {
            let cmd = raw[pos..].to_string();
            self.process_t_str(&cmd);
        }
    }

    /// `process_M140` / `process_M190`: both only track the highest bed temperature.
    fn process_bed_temperature(&mut self, line: &GCodeLine) {
        if let Some(new_temp) = line.has_value(b'S') {
            self.highest_bed_temp = self.highest_bed_temp.max(new_temp as i32);
        }
    }

    fn process_m191(&mut self, line: &GCodeLine) {
        const WAIT_CHAMBER_TEMP_TIME: f32 = 720.0;
        if let Some(chamber_temp) = line.has_value(b'S') {
            if chamber_temp > 40.0 {
                self.simulate_st_synchronize(WAIT_CHAMBER_TEMP_TIME);
            }
        }
    }

    fn process_m201(&mut self, line: &GCodeLine) {
        let factor = if !matches!(
            self.flavor,
            GCodeFlavor::RepRapSprinter | GCodeFlavor::RepRapFirmware
        ) && self.units == EUnits::Inches
        {
            INCHES_TO_MM
        } else {
            1.0
        };
        let indx_limit = self
            .time_processor
            .machine_limits
            .machine_max_acceleration_x
            .len()
            / 2;
        let envelope = self.time_processor.machine_envelope_processing_enabled;
        let mut index = 0;
        while index < indx_limit {
            for i in 0..TIME_MODE_COUNT {
                if i == 0 || envelope {
                    let l = &mut self.time_processor.machine_limits;
                    if line.has_x() {
                        set_option_value(&mut l.machine_max_acceleration_x, index + i, line.x() * factor);
                    }
                    if line.has_y() {
                        set_option_value(&mut l.machine_max_acceleration_y, index + i, line.y() * factor);
                    }
                    if line.has_z() {
                        set_option_value(&mut l.machine_max_acceleration_z, index + i, line.z() * factor);
                    }
                    if line.has_e() {
                        set_option_value(&mut l.machine_max_acceleration_e, index + i, line.e() * factor);
                    }
                }
            }
            index += 2;
        }
    }

    fn process_m203(&mut self, line: &GCodeLine) {
        if self.flavor == GCodeFlavor::Repetier {
            return;
        }
        let factor = if matches!(
            self.flavor,
            GCodeFlavor::MarlinLegacy
                | GCodeFlavor::MarlinFirmware
                | GCodeFlavor::Smoothie
                | GCodeFlavor::Klipper
        ) {
            1.0
        } else {
            MMMIN_TO_MMSEC
        };
        let indx_limit = self.time_processor.machine_limits.machine_max_speed_x.len() / 2;
        let envelope = self.time_processor.machine_envelope_processing_enabled;
        let mut index = 0;
        while index < indx_limit {
            for i in 0..TIME_MODE_COUNT {
                if i == 0 || envelope {
                    let l = &mut self.time_processor.machine_limits;
                    if line.has_x() {
                        set_option_value(&mut l.machine_max_speed_x, index + i, line.x() * factor);
                    }
                    if line.has_y() {
                        set_option_value(&mut l.machine_max_speed_y, index + i, line.y() * factor);
                    }
                    if line.has_z() {
                        set_option_value(&mut l.machine_max_speed_z, index + i, line.z() * factor);
                    }
                    if line.has_e() {
                        set_option_value(&mut l.machine_max_speed_e, index + i, line.e() * factor);
                    }
                }
            }
            index += 2;
        }
    }

    fn process_m204(&mut self, line: &GCodeLine) {
        let envelope = self.time_processor.machine_envelope_processing_enabled;
        for i in 0..TIME_MODE_COUNT {
            if i != 0 && !envelope {
                continue;
            }
            if let Some(value) = line.has_value(b'S') {
                // Legacy acceleration format (legacy Marlin, MK2/MK3 firmware).
                self.set_acceleration(i, value);
                self.set_travel_acceleration(i, value);
                if let Some(t) = line.has_value(b'T') {
                    self.set_retract_acceleration(i, t);
                }
            } else {
                // New acceleration format, compatible with upstream Marlin.
                if let Some(p) = line.has_value(b'P') {
                    self.set_acceleration(i, p);
                }
                if let Some(r) = line.has_value(b'R') {
                    self.set_retract_acceleration(i, r);
                }
                if let Some(t) = line.has_value(b'T') {
                    self.set_travel_acceleration(i, t);
                }
            }
        }
    }

    fn process_m205(&mut self, line: &GCodeLine) {
        let envelope = self.time_processor.machine_envelope_processing_enabled;
        for i in 0..TIME_MODE_COUNT {
            if i != 0 && !envelope {
                continue;
            }
            let l = &mut self.time_processor.machine_limits;
            if line.has_x() {
                let max_jerk = line.x();
                set_option_value(&mut l.machine_max_jerk_x, i, max_jerk);
                set_option_value(&mut l.machine_max_jerk_y, i, max_jerk);
            }
            if line.has_y() {
                set_option_value(&mut l.machine_max_jerk_y, i, line.y());
            }
            if line.has_z() {
                set_option_value(&mut l.machine_max_jerk_z, i, line.z());
            }
            if line.has_e() {
                set_option_value(&mut l.machine_max_jerk_e, i, line.e());
            }
            if let Some(v) = line.has_value(b'S') {
                set_option_value(&mut l.machine_min_extruding_rate, i, v);
            }
            if let Some(v) = line.has_value(b'T') {
                set_option_value(&mut l.machine_min_travel_rate, i, v);
            }
        }
    }

    /// Klipper `SET_VELOCITY_LIMIT`.
    fn process_set_velocity_limit(&mut self, line: &GCodeLine) {
        let raw = line.raw().to_string();
        if let Some(jerk) = parse_kv_number(&raw, "SQUARE_CORNER_VELOCITY") {
            for i in 0..TIME_MODE_COUNT {
                let l = &mut self.time_processor.machine_limits;
                set_option_value(&mut l.machine_max_jerk_x, i, jerk);
                set_option_value(&mut l.machine_max_jerk_y, i, jerk);
            }
        }
        if let Some(accl) = parse_kv_number(&raw, "ACCEL") {
            for i in 0..TIME_MODE_COUNT {
                self.set_acceleration(i, accl);
                self.set_travel_acceleration(i, accl);
            }
        }
        if let Some(speed) = parse_kv_number(&raw, "VELOCITY") {
            for i in 0..TIME_MODE_COUNT {
                let l = &mut self.time_processor.machine_limits;
                set_option_value(&mut l.machine_max_speed_x, i, speed);
                set_option_value(&mut l.machine_max_speed_y, i, speed);
            }
        }
    }

    fn process_m221(&mut self, line: &GCodeLine) {
        let value_s = line.has_value(b'S');
        let value_t = line.has_value(b'T');
        if let (Some(s), None) = (value_s, value_t) {
            let s = s * 0.01;
            for m in self.time_processor.machines.iter_mut() {
                m.extrude_factor_override_percentage = s;
            }
        }
    }

    fn process_m622(&mut self, line: &GCodeLine) {
        if let Some(value_j) = line.has_value(b'J') {
            if value_j.round() as i32 == 1 && !self.measure_g29_time {
                self.measure_g29_time = true;
            }
        }
    }

    fn process_m400(&mut self, line: &GCodeLine) {
        let value_s = line.has_value(b'S');
        let value_p = line.has_value(b'P');
        if value_s.is_some() || value_p.is_some() {
            let t = value_s.unwrap_or(0.0) + value_p.unwrap_or(0.0) * 0.001;
            self.simulate_st_synchronize(t);
        }
    }

    fn process_m401(&mut self) {
        if self.flavor != GCodeFlavor::Repetier {
            return;
        }
        self.cached_position.position = self.start_position;
        self.cached_position.feedrate = self.feedrate;
    }

    fn process_m402(&mut self, line: &GCodeLine) {
        if self.flavor != GCodeFlavor::Repetier {
            return;
        }
        let has_xyz = !(line.has_char(b'X') || line.has_char(b'Y') || line.has_char(b'Z'));
        for a in X..=Z {
            if has_xyz || line.has(a) {
                let p = self.cached_position.position[a];
                if p != f32::MAX as f64 {
                    self.start_position[a] = p;
                }
            }
        }
        let p = self.cached_position.position[E];
        if p != f32::MAX as f64 {
            self.start_position[E] = p;
        }
        // `line.has_value(4, p)` -- axis index 4 is F
        let f = line.has_value(b'F').unwrap_or(self.cached_position.feedrate);
        if f != f32::MAX {
            self.feedrate = f;
        }
    }

    fn process_m566(&mut self, line: &GCodeLine) {
        for i in 0..TIME_MODE_COUNT {
            let l = &mut self.time_processor.machine_limits;
            if line.has_x() {
                set_option_value(&mut l.machine_max_jerk_x, i, line.x() * MMMIN_TO_MMSEC);
            }
            if line.has_y() {
                set_option_value(&mut l.machine_max_jerk_y, i, line.y() * MMMIN_TO_MMSEC);
            }
            if line.has_z() {
                set_option_value(&mut l.machine_max_jerk_z, i, line.z() * MMMIN_TO_MMSEC);
            }
            if line.has_e() {
                set_option_value(&mut l.machine_max_jerk_e, i, line.e() * MMMIN_TO_MMSEC);
            }
        }
    }

    fn process_m702(&mut self, line: &GCodeLine) {
        if line.has_char(b'C') {
            // MK3 MMU2: unload and park the active filament.
            self.time_processor.extruder_unloaded = true;
            let t = self.get_filament_unload_time();
            self.simulate_st_synchronize(t);
        }
    }

    fn process_sync(&mut self, line: &GCodeLine) {
        if let Some(t) = line.has_value(b'T') {
            self.simulate_st_synchronize(t);
        }
    }

    fn process_m1020(&mut self, line: &GCodeLine) {
        let raw = line.raw();
        if raw.len() > 5 {
            let s = &raw[7.min(raw.len())..];
            let s = s.trim();
            if s.is_empty() {
                return;
            }
            if let Ok(eid) = s.parse::<i32>() {
                if (0..=254).contains(&eid) {
                    self.process_filament_change(eid);
                }
            }
        }
    }

    /// `GCodeProcessor::process_T(const std::string_view)`.
    fn process_t_str(&mut self, command: &str) {
        // `std::from_chars` parses an unsigned int and fails on a non-digit.
        let digits: String = command[1..].chars().take_while(|c| c.is_ascii_digit()).collect();
        if digits.is_empty() {
            return;
        }
        let eid: u32 = match digits.parse() {
            Ok(v) => v,
            Err(_) => return,
        };
        if command.len() > 1 {
            if eid > 254 {
                // BBS: T255, T1000 and T1100 are special commands and cost no time
                return;
            }
            self.process_filament_change(eid as i32);
        }
    }

    /// `GCodeProcessor::process_filament_change`.
    fn process_filament_change(&mut self, id: i32) {
        let prev_extruder_id = self.get_extruder_id(false);
        let prev_filament_id = self.get_filament_id(false);
        let next_extruder_id = *self.filament_maps.get(id as usize).unwrap_or(&0);
        let next_filament_id = id;
        let mut extra_time = 0.0f32;

        if prev_filament_id == next_filament_id {
            return;
        }

        if prev_extruder_id != -1 {
            self.last_filament_id[prev_extruder_id as usize] = prev_filament_id as u8;
        }

        if prev_extruder_id == next_extruder_id {
            // don't need an extruder change
            self.process_filaments(custom_gcode::Type::ToolChange);
            self.filament_id[next_extruder_id as usize] = next_filament_id as u8;
            self.result.print_statistics.total_filament_changes += 1;
            extra_time += self.get_filament_unload_time();
            self.time_processor.extruder_unloaded = false;
            extra_time += self.get_filament_load_time();
        } else if prev_extruder_id == -1 {
            // initialize
            self.extruder_id = next_extruder_id as u8;
            self.filament_id[next_extruder_id as usize] = next_filament_id as u8;
            self.time_processor.extruder_unloaded = false;
            extra_time += self.get_filament_load_time();
        } else {
            // first process the cache generated by the last extruder
            self.process_filaments(custom_gcode::Type::ToolChange);
            self.extruder_id = next_extruder_id as u8;
            if self.last_filament_id[next_extruder_id as usize] == NO_ID {
                // no filament in the current extruder
                self.filament_id[next_extruder_id as usize] = next_filament_id as u8;
                self.time_processor.extruder_unloaded = false;
                extra_time += self.get_filament_load_time();
            } else if self.last_filament_id[next_extruder_id as usize] != next_filament_id as u8 {
                self.filament_id[next_extruder_id as usize] = next_filament_id as u8;
                self.result.print_statistics.total_filament_changes += 1;
                extra_time += self.get_filament_unload_time();
                self.time_processor.extruder_unloaded = false;
                extra_time += self.get_filament_load_time();
            }
            self.result.print_statistics.total_extruder_changes += 1;
            extra_time += self.time_processor.machine_tool_change_time;
        }

        if let Some(&c) = self.extruder_colors.get(next_filament_id as usize) {
            self.cp_color.current = c;
        }
        self.simulate_st_synchronize(extra_time);
        // store tool change move
        self.store_move_vertex(EMoveType::ToolChange, EMovePathType::NoopMove);
    }
}

// ---------------------------------------------------------------------------
// small parsing helpers
// ---------------------------------------------------------------------------

/// `get_object_label_id`: everything after the first ':' parsed as an int.
fn parse_after_colon_i32(comment: &str) -> Option<i32> {
    let pos = comment.find(':')?;
    let s = comment[pos + 1..].trim();
    // `std::stoi` accepts a numeric prefix
    let digits: String = s
        .char_indices()
        .take_while(|(i, c)| c.is_ascii_digit() || (*i == 0 && (*c == '-' || *c == '+')))
        .map(|(_, c)| c)
        .collect();
    digits.parse().ok()
}

/// `get_z_height`: everything after the first ':' parsed as a float.
fn parse_after_colon_f32(comment: &str) -> Option<f32> {
    let pos = comment.find(':')?;
    comment[pos + 1..].trim().parse().ok()
}

/// The `std::regex(R"(\d+\.\d+)")` search of the `EXTERNAL_PURGE` tag.
fn find_decimal_number(s: &str) -> Option<f32> {
    let b = s.as_bytes();
    let mut i = 0;
    while i < b.len() {
        if b[i].is_ascii_digit() {
            let start = i;
            while i < b.len() && b[i].is_ascii_digit() {
                i += 1;
            }
            if i < b.len() && b[i] == b'.' && i + 1 < b.len() && b[i + 1].is_ascii_digit() {
                i += 1;
                while i < b.len() && b[i].is_ascii_digit() {
                    i += 1;
                }
                return s[start..i].parse().ok();
            }
        } else {
            i += 1;
        }
    }
    None
}

/// `std::regex("\\s<KEY>\\s*=\\s*([0-9]*\\.*[0-9]*)")`.
fn parse_kv_number(raw: &str, key: &str) -> Option<f32> {
    let mut search_from = 0usize;
    while let Some(rel) = raw[search_from..].find(key) {
        let pos = search_from + rel;
        search_from = pos + key.len();
        // the regex requires a whitespace before the key
        if pos == 0 || !raw.as_bytes()[pos - 1].is_ascii_whitespace() {
            continue;
        }
        let rest = raw[pos + key.len()..].trim_start();
        let Some(rest) = rest.strip_prefix('=') else {
            continue;
        };
        let rest = rest.trim_start();
        let num: String = rest
            .chars()
            .take_while(|c| c.is_ascii_digit() || *c == '.')
            .collect();
        if let Ok(v) = num.parse::<f32>() {
            return Some(v);
        }
    }
    None
}

fn is_valid_hex_color(color: &str) -> bool {
    color.len() == 7 && color.starts_with('#') && color[1..].bytes().all(|c| c.is_ascii_hexdigit())
}

/// Re-export so callers do not need the `point` module for bed shapes.
pub type BedShape = Vec<Vec2d>;

#[cfg(test)]
mod tests;
