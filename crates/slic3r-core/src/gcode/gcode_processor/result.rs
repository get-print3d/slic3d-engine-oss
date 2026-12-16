//! The output side of libslic3r/GCode/GCodeProcessor.hpp: `EMoveType`,
//! `GCodeProcessorResult` (with `MoveVertex`) and `PrintEstimatedStatistics`.

use crate::extrusion_role::{ExtrusionRole, EXTRUSION_ROLE_COUNT};
use crate::gcode::custom_gcode;
use crate::gcode::gcode_processor::config::{BedType, NozzleType};
use crate::point::{Vec2d, Vec3f};
use std::collections::BTreeMap;

/// `EMoveType`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, PartialOrd, Ord)]
#[repr(u8)]
pub enum EMoveType {
    #[default]
    Noop = 0,
    Retract,
    Unretract,
    Seam,
    ToolChange,
    ColorChange,
    PausePrint,
    CustomGCode,
    Travel,
    Wipe,
    Extrude,
    Count,
}

/// `static_cast<size_t>(EMoveType::Count)`.
pub const MOVE_TYPE_COUNT: usize = EMoveType::Count as usize;

impl EMoveType {
    pub const ALL: [EMoveType; MOVE_TYPE_COUNT] = [
        EMoveType::Noop,
        EMoveType::Retract,
        EMoveType::Unretract,
        EMoveType::Seam,
        EMoveType::ToolChange,
        EMoveType::ColorChange,
        EMoveType::PausePrint,
        EMoveType::CustomGCode,
        EMoveType::Travel,
        EMoveType::Wipe,
        EMoveType::Extrude,
    ];

    #[inline]
    pub fn from_index(i: usize) -> EMoveType {
        if i < MOVE_TYPE_COUNT {
            Self::ALL[i]
        } else {
            EMoveType::Count
        }
    }

    #[inline]
    pub fn index(self) -> usize {
        self as usize
    }
}

/// `EMovePathType` (libslic3r/GCodeReader.hpp).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(u8)]
pub enum EMovePathType {
    #[default]
    NoopMove = 0,
    LinearMove,
    ArcMoveCw,
    ArcMoveCcw,
    Count,
}

/// `PrintEstimatedStatistics::ETimeMode`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, PartialOrd, Ord)]
#[repr(u8)]
pub enum ETimeMode {
    #[default]
    Normal = 0,
    Stealth = 1,
}

/// `static_cast<size_t>(ETimeMode::Count)`.
pub const TIME_MODE_COUNT: usize = 2;

impl ETimeMode {
    pub const ALL: [ETimeMode; TIME_MODE_COUNT] = [ETimeMode::Normal, ETimeMode::Stealth];

    #[inline]
    pub fn index(self) -> usize {
        self as usize
    }
}

/// `GCodeProcessorResult::MoveVertex`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MoveVertex {
    pub gcode_id: u32,
    pub type_: EMoveType,
    pub extrusion_role: ExtrusionRole,
    pub extruder_id: u8,
    pub cp_color_id: u8,
    /// mm
    pub position: Vec3f,
    /// mm
    pub delta_extruder: f32,
    /// mm/s
    pub feedrate: f32,
    /// mm
    pub width: f32,
    /// mm
    pub height: f32,
    pub mm3_per_mm: f32,
    /// mm
    pub travel_dist: f32,
    /// percentage
    pub fan_speed: f32,
    /// Celsius degrees
    pub temperature: f32,
    /// s
    pub time: f32,
    /// s (holds the layer id until `finalize()` converts it)
    pub layer_duration: f32,

    // BBS: arc move related data
    pub move_path_type: EMovePathType,
    /// mm
    pub arc_center_position: Vec3f,
    /// interpolation points of arc for drawing
    pub interpolation_points: Vec<Vec3f>,
    pub object_label_id: i32,
    pub print_z: f32,
}

impl MoveVertex {
    #[inline]
    pub fn volumetric_rate(&self) -> f32 {
        self.feedrate * self.mm3_per_mm
    }
    #[inline]
    pub fn is_arc_move(&self) -> bool {
        matches!(
            self.move_path_type,
            EMovePathType::ArcMoveCcw | EMovePathType::ArcMoveCw
        )
    }
    #[inline]
    pub fn is_arc_move_with_interpolation_points(&self) -> bool {
        self.is_arc_move() && !self.interpolation_points.is_empty()
    }
}

/// `GCodeProcessorResult::SettingsIds`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SettingsIds {
    pub print: String,
    pub filament: Vec<String>,
    pub printer: String,
}

/// `PrintEstimatedStatistics::Mode`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct StatisticsMode {
    /// s
    pub time: f32,
    /// s
    pub prepare_time: f32,
    /// `(code, (time, remaining time))`
    pub custom_gcode_times: Vec<(custom_gcode::Type, (f32, f32))>,
    pub moves_times: Vec<(EMoveType, f32)>,
    pub roles_times: Vec<(ExtrusionRole, f32)>,
    pub layers_times: Vec<f32>,
}

impl StatisticsMode {
    pub fn reset(&mut self) {
        *self = StatisticsMode::default();
    }
}

/// `PrintEstimatedStatistics`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PrintEstimatedStatistics {
    pub volumes_per_color_change: Vec<f64>,
    pub model_volumes_per_extruder: BTreeMap<usize, f64>,
    pub wipe_tower_volumes_per_extruder: BTreeMap<usize, f64>,
    pub support_volumes_per_extruder: BTreeMap<usize, f64>,
    pub total_volumes_per_extruder: BTreeMap<usize, f64>,
    /// BBS: the flush amount of every filament
    pub flush_per_filament: BTreeMap<usize, f64>,
    /// role -> (length in m, weight in g)
    pub used_filaments_per_role: BTreeMap<ExtrusionRole, (f64, f64)>,
    pub modes: [StatisticsMode; TIME_MODE_COUNT],
    pub total_filament_changes: u32,
    pub total_extruder_changes: u32,
}

impl PrintEstimatedStatistics {
    pub fn reset(&mut self) {
        *self = PrintEstimatedStatistics::default();
    }

    #[inline]
    pub fn mode(&self, mode: ETimeMode) -> &StatisticsMode {
        &self.modes[mode.index()]
    }
}

/// `GCodeProcessorResult::SliceWarning`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SliceWarning {
    /// 0: normal tips, 1: warning; 2: error
    pub level: i32,
    pub msg: String,
    pub error_code: String,
    pub params: Vec<String>,
}

/// `MIN_EXTRUDERS_COUNT`.
pub const MIN_EXTRUDERS_COUNT: usize = 5;
pub const DEFAULT_FILAMENT_DIAMETER: f32 = 1.75;
pub const DEFAULT_FILAMENT_HRC: i32 = 0;
pub const DEFAULT_FILAMENT_DENSITY: f32 = 1.245;
pub const DEFAULT_FILAMENT_COST: f32 = 29.99;
pub const DEFAULT_FILAMENT_VITRIFICATION_TEMPERATURE: i32 = 0;

/// `GCodeProcessorResult`. The GUI-only members (`conflict_result`,
/// `gcode_check_result`, `layer_filaments`, ...) are omitted; everything the
/// statistics engine produces is here.
#[derive(Debug, Clone, PartialEq)]
pub struct GCodeProcessorResult {
    pub filename: String,
    pub id: u32,
    pub moves: Vec<MoveVertex>,
    /// Positions of ends of lines of the final G-code.
    pub lines_ends: Vec<usize>,
    pub printable_area: Vec<Vec2d>,
    pub bed_exclude_area: Vec<Vec2d>,
    pub wrapping_exclude_area: Vec<Vec2d>,
    pub toolpath_outside: bool,
    pub label_object_enabled: bool,
    pub long_retraction_when_cut: bool,
    pub timelapse_warning_code: i32,
    pub support_traditional_timelapse: bool,
    pub printable_height: f32,
    pub settings_ids: SettingsIds,
    pub filaments_count: usize,
    pub backtrace_enabled: bool,
    pub extruder_colors: Vec<String>,
    pub filament_diameters: Vec<f32>,
    pub required_nozzle_hrc: Vec<i32>,
    pub filament_densities: Vec<f32>,
    pub filament_costs: Vec<f32>,
    pub filament_vitrification_temperature: Vec<i32>,
    pub filament_maps: Vec<i32>,
    pub print_statistics: PrintEstimatedStatistics,
    pub custom_gcode_per_print_z: Vec<custom_gcode::Item>,
    /// `(print_z, (first move id, last move id))`
    pub spiral_vase_layers: Vec<(f32, (usize, usize))>,
    pub warnings: Vec<SliceWarning>,
    pub nozzle_hrc: i32,
    pub nozzle_type: Vec<NozzleType>,
    pub bed_type: BedType,
}

impl Default for GCodeProcessorResult {
    fn default() -> Self {
        let mut r = GCodeProcessorResult {
            filename: String::new(),
            id: 0,
            moves: Vec::new(),
            lines_ends: Vec::new(),
            printable_area: Vec::new(),
            bed_exclude_area: Vec::new(),
            wrapping_exclude_area: Vec::new(),
            toolpath_outside: false,
            label_object_enabled: false,
            long_retraction_when_cut: false,
            timelapse_warning_code: 0,
            support_traditional_timelapse: true,
            printable_height: 0.0,
            settings_ids: SettingsIds::default(),
            filaments_count: 0,
            backtrace_enabled: false,
            extruder_colors: Vec::new(),
            filament_diameters: Vec::new(),
            required_nozzle_hrc: Vec::new(),
            filament_densities: Vec::new(),
            filament_costs: Vec::new(),
            filament_vitrification_temperature: Vec::new(),
            filament_maps: Vec::new(),
            print_statistics: PrintEstimatedStatistics::default(),
            custom_gcode_per_print_z: Vec::new(),
            spiral_vase_layers: Vec::new(),
            warnings: Vec::new(),
            nozzle_hrc: 0,
            nozzle_type: Vec::new(),
            bed_type: BedType::Count,
        };
        r.reset();
        r
    }
}

impl GCodeProcessorResult {
    /// `GCodeProcessorResult::reset()`.
    pub fn reset(&mut self) {
        self.moves.clear();
        self.lines_ends.clear();
        self.printable_area.clear();
        self.bed_exclude_area.clear();
        self.wrapping_exclude_area.clear();
        self.toolpath_outside = false;
        self.label_object_enabled = false;
        self.long_retraction_when_cut = false;
        self.timelapse_warning_code = 0;
        self.printable_height = 0.0;
        self.settings_ids = SettingsIds::default();
        self.filaments_count = 0;
        self.backtrace_enabled = false;
        self.extruder_colors.clear();
        self.filament_diameters = vec![DEFAULT_FILAMENT_DIAMETER; MIN_EXTRUDERS_COUNT];
        self.required_nozzle_hrc = vec![DEFAULT_FILAMENT_HRC; MIN_EXTRUDERS_COUNT];
        self.filament_densities = vec![DEFAULT_FILAMENT_DENSITY; MIN_EXTRUDERS_COUNT];
        self.filament_costs = vec![DEFAULT_FILAMENT_COST; MIN_EXTRUDERS_COUNT];
        self.custom_gcode_per_print_z.clear();
        self.spiral_vase_layers.clear();
        self.warnings.clear();
        self.print_statistics.reset();
    }

    /// Length in mm of the filament used by extruder `id`, as written into the
    /// `; filament used [mm]` line by `run_post_process()`.
    pub fn filament_used_mm(&self) -> Vec<f64> {
        let mut out = vec![0.0; self.filaments_count];
        for (&id, &volume) in &self.print_statistics.total_volumes_per_extruder {
            if id < out.len() {
                let d = self.filament_diameters[id] as f64;
                out[id] = volume / (std::f64::consts::PI * (0.5 * d) * (0.5 * d));
            }
        }
        out
    }

    /// Volume in cm3 per extruder (`; filament used [cm3]`).
    pub fn filament_used_cm3(&self) -> Vec<f64> {
        let mut out = vec![0.0; self.filaments_count];
        for (&id, &volume) in &self.print_statistics.total_volumes_per_extruder {
            if id < out.len() {
                out[id] = volume * 0.001;
            }
        }
        out
    }

    /// Weight in g per extruder (`; filament used [g]`).
    pub fn filament_used_g(&self) -> Vec<f64> {
        let cm3 = self.filament_used_cm3();
        cm3.iter()
            .enumerate()
            .map(|(i, v)| v * self.filament_densities[i] as f64)
            .collect()
    }

    /// Cost per extruder (`; filament cost`).
    pub fn filament_cost(&self) -> Vec<f64> {
        let g = self.filament_used_g();
        g.iter()
            .enumerate()
            .map(|(i, v)| v * self.filament_costs[i] as f64 * 0.001)
            .collect()
    }
}

/// `Slic3r::get_time_dhms` (libslic3r/Utils.hpp): `DDd HHh MMm SSs`.
pub fn get_time_dhms(time_in_secs: f32) -> String {
    let mut t = time_in_secs;
    let days = (t / 86400.0) as i32;
    t -= days as f32 * 86400.0;
    let hours = (t / 3600.0) as i32;
    t -= hours as f32 * 3600.0;
    let minutes = (t / 60.0) as i32;
    t -= minutes as f32 * 60.0;

    if days > 0 {
        format!("{}d {}h {}m {}s", days, hours, minutes, t as i32)
    } else if hours > 0 {
        format!("{}h {}m {}s", hours, minutes, t as i32)
    } else if minutes > 0 {
        format!("{}m {}s", minutes, t as i32)
    } else if t > 1.0 {
        format!("{}s", t as i32)
    } else {
        // `sprintf("%fs", ...)`
        format!("{:.6}s", t)
    }
}

/// `Slic3r::get_bbl_time_dhms`, used for the `; model printing time:` and
/// `; total estimated time:` header lines of BBL printers.
pub fn get_bbl_time_dhms(time_in_secs: f32) -> String {
    let mut t = time_in_secs;
    let days = (t / 86400.0) as i32;
    t -= days as f32 * 86400.0;
    let hours = (t / 3600.0) as i32;
    t -= hours as f32 * 3600.0;
    let minutes = (t / 60.0) as i32;
    t -= minutes as f32 * 60.0;

    if days > 0 {
        format!("{}d {}h {}m", days, hours, minutes)
    } else if hours > 0 {
        format!("{}h {}m", hours, minutes)
    } else if minutes > 0 {
        format!("{}m {}s", minutes, t as i32)
    } else {
        format!("{}s", t as i32)
    }
}

/// Number of roles, re-exported for array sizing.
pub const ROLE_COUNT: usize = EXTRUSION_ROLE_COUNT;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn time_formatting() {
        assert_eq!(get_time_dhms(926.0), "15m 26s");
        assert_eq!(get_time_dhms(3661.0), "1h 1m 1s");
        assert_eq!(get_time_dhms(90061.0), "1d 1h 1m 1s");
        assert_eq!(get_time_dhms(5.0), "5s");
        assert_eq!(get_bbl_time_dhms(4500.0), "1h 15m");
        assert_eq!(get_bbl_time_dhms(549.0), "9m 9s");
    }

    #[test]
    fn move_type_indices() {
        assert_eq!(MOVE_TYPE_COUNT, 11);
        assert_eq!(EMoveType::from_index(10), EMoveType::Extrude);
        assert_eq!(EMoveType::Extrude.index(), 10);
    }
}
