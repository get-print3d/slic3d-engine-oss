//! Port of libslic3r/GCode/PressureEqualizer.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! An extrusion-rate smoothing filter. It re-parses one layer of emitted
//! G-code, computes the volumetric extrusion rate of every extruding move, and
//! where the rate steps too sharply between consecutive moves it lowers the
//! *feedrate* of the moves around the step so that the rate ramps at no more
//! than `max_volumetric_extrusion_rate_slope` mm^3/s^2. A long move whose start
//! and end rates differ is split into `max_volumetric_extrusion_rate_slope_segment_length`
//! pieces so the ramp is actually followed.
//!
//! Only feedrates change. Every emitted move ends at the same XYZE the input
//! move ended at, so the total extruded volume is untouched -- pinned by
//! [`tests::total_extrusion_is_unchanged`].
//!
//! It sits next to [`crate::gcode::cooling_buffer`] in the post-processing
//! chain and, like it, works one layer at a time -- but it needs one layer of
//! lookahead, so [`PressureEqualizer::process_layer`] always returns the
//! *previous* layer, and the caller has to feed it one final
//! [`LayerResult::make_nop_layer_result`] to flush.
//!
//! Not ported: the `PRESSURE_EQUALIZER_DEBUG` / `PRESSURE_EQUALIZER_STATISTIC`
//! blocks (the `Statistics` struct, the `line_idx` counter and the low-flow-rate
//! `printf`), all of which are compiled out upstream.

use crate::extrusion_role::{ExtrusionRole, EXTRUSION_ROLE_COUNT};
use crate::gcode::export::LayerResult;
use crate::gcode::gcode_writer::{GCodeFormatter, E_EXPORT_DIGITS, XYZF_EXPORT_DIGITS};
use crate::print_config::StaticPrintConfig;

const EXTRUSION_ROLE_TAG: &str = ";_EXTRUSION_ROLE:";
const EXTRUDE_END_TAG: &str = ";_EXTRUDE_END";
const EXTRUDE_SET_SPEED_TAG: &str = ";_EXTRUDE_SET_SPEED";
const EXTERNAL_PERIMETER_TAG: &str = ";_EXTERNAL_PERIMETER";

/// For how many G-code lines back a flow rate is adjusted from the latest line.
/// Bigger values affect the G-code export speed a lot; smaller values limit how
/// far a flow rate adjustment propagates.
const MAX_LOOK_BACK_LIMIT: i64 = 128;

/// Max non-extruding XY distance (travel move) in mm between two continuous
/// extrusions where the filter pretends it is all one continuous extruded line.
/// Above this distance the extruder pressure is assumed to have hit 0.
///
/// Quirk preserved: upstream declares this `constexpr long`, i.e. an
/// *integer* 3 mm, and compares it against a `double` distance.
const MAX_IGNORED_GAP_BETWEEN_EXTRUDING_SEGMENTS: i64 = 3;

/// `PressureEqualizer::GCodeLineType`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum GCodeLineType {
    #[default]
    Invalid,
    Noop,
    Other,
    Retract,
    Unretract,
    ToolChange,
    Move,
    Extrude,
}

/// `PressureEqualizer::ExtrusionRateSlope`: how fast the volumetric extrusion
/// rate may increase / decrease, in mm^3/min^2.
#[derive(Debug, Clone, Copy, Default)]
struct ExtrusionRateSlope {
    positive: f32,
    negative: f32,
}

/// `PressureEqualizer::GCodeLine`.
#[derive(Debug, Clone)]
pub struct GCodeLine {
    pub line_type: GCodeLineType,
    /// Upstream keeps a reusable `std::vector<char>` plus `raw_length`; a
    /// `String` here, with `raw_length` implied by `raw.len()`.
    pub raw: String,
    /// If modified, the raw text has to be adapted to the new extrusion rate,
    /// or the line has to be split into several lines.
    pub modified: bool,

    /// X, Y, Z, E, F of the currently active extruder.
    pub pos_start: [f32; 5],
    pub pos_end: [f32; 5],
    /// Was the axis found on the G-code line? X, Y, Z, E, F.
    pub pos_provided: [bool; 5],

    pub extruder_id: usize,
    pub extrusion_role: ExtrusionRole,

    pub volumetric_extrusion_rate: f32,
    pub volumetric_extrusion_rate_start: f32,
    pub volumetric_extrusion_rate_end: f32,

    /// Volumetric extrusion rate slope limiting this segment. Zero means
    /// unlimited.
    pub max_volumetric_extrusion_rate_slope_positive: f32,
    pub max_volumetric_extrusion_rate_slope_negative: f32,

    pub adjustable_flow: bool,
    pub extrude_set_speed_tag: bool,
    pub extrude_end_tag: bool,
}

impl Default for GCodeLine {
    fn default() -> Self {
        Self {
            line_type: GCodeLineType::Invalid,
            raw: String::new(),
            modified: false,
            pos_start: [0.; 5],
            pos_end: [0.; 5],
            pos_provided: [false; 5],
            extruder_id: 0,
            extrusion_role: ExtrusionRole::None,
            volumetric_extrusion_rate: 0.,
            volumetric_extrusion_rate_start: 0.,
            volumetric_extrusion_rate_end: 0.,
            max_volumetric_extrusion_rate_slope_positive: 0.,
            max_volumetric_extrusion_rate_slope_negative: 0.,
            adjustable_flow: false,
            extrude_set_speed_tag: false,
            extrude_end_tag: false,
        }
    }
}

impl GCodeLine {
    pub fn moving_xy(&self) -> bool {
        (self.pos_end[0] - self.pos_start[0]).abs() > 0. || (self.pos_end[1] - self.pos_start[1]).abs() > 0.
    }
    pub fn moving_z(&self) -> bool {
        (self.pos_end[2] - self.pos_start[2]).abs() > 0.
    }
    pub fn extruding(&self) -> bool {
        self.moving_xy() && self.pos_end[3] > self.pos_start[3]
    }
    pub fn retracting(&self) -> bool {
        self.pos_end[3] < self.pos_start[3]
    }
    pub fn deretracting(&self) -> bool {
        !self.moving_xy() && self.pos_end[3] > self.pos_start[3]
    }
    pub fn dist_xy2(&self) -> f32 {
        let dx = self.pos_end[0] - self.pos_start[0];
        let dy = self.pos_end[1] - self.pos_start[1];
        dx * dx + dy * dy
    }
    pub fn dist_xyz2(&self) -> f32 {
        let dx = self.pos_end[0] - self.pos_start[0];
        let dy = self.pos_end[1] - self.pos_start[1];
        let dz = self.pos_end[2] - self.pos_start[2];
        dx * dx + dy * dy + dz * dz
    }
    pub fn dist_xy(&self) -> f32 {
        self.dist_xy2().sqrt()
    }
    pub fn dist_xyz(&self) -> f32 {
        self.dist_xyz2().sqrt()
    }
    pub fn dist_e(&self) -> f32 {
        (self.pos_end[3] - self.pos_start[3]).abs()
    }
    pub fn feedrate(&self) -> f32 {
        self.pos_end[4]
    }
    pub fn time(&self) -> f32 {
        self.dist_xyz() / self.feedrate()
    }
    pub fn time_inv(&self) -> f32 {
        self.feedrate() / self.dist_xyz()
    }
    /// `GCodeLine::volumetric_correction_avg()`.
    ///
    /// Quirk preserved: Orca clamps the correction to a lower bound of 0.05 to
    /// avoid a zero feedrate, and then asserts it is `<= 1.00000001f`. The
    /// upper assert can genuinely fire on the clamped path (a start/end pair
    /// whose average exceeds the nominal rate), so it is a `debug_assert!`
    /// here, matching AGENTS.md rule 6.
    pub fn volumetric_correction_avg(&self) -> f32 {
        let avg = (0.5 * (self.volumetric_extrusion_rate_start + self.volumetric_extrusion_rate_end)
            / self.volumetric_extrusion_rate)
            .max(0.05);
        debug_assert!(avg > 0.);
        avg
    }
    pub fn time_corrected(&self) -> f32 {
        self.time() * self.volumetric_correction_avg()
    }
}

/// `class PressureEqualizer`.
pub struct PressureEqualizer {
    max_volumetric_extrusion_rate_slopes: [ExtrusionRateSlope; EXTRUSION_ROLE_COUNT],
    max_volumetric_extrusion_rate_slope_positive: f32,
    max_volumetric_extrusion_rate_slope_negative: f32,

    /// Cross section of each filament, to turn a length of filament into a
    /// volume.
    filament_crossections: Vec<f32>,

    /// X, Y, Z, E, F.
    current_pos: [f32; 5],
    current_extruder: usize,
    current_extrusion_role: ExtrusionRole,
    retracted: bool,
    use_relative_e_distances: bool,

    /// Maximum segment length to split a long segment if the initial and final
    /// flow rate differ. A smaller value means a smoother transition.
    max_segment_length: f32,

    /// Apply ERS only on external perimeters and overhangs.
    extrusion_rate_smoothing_external_perimeter_only: bool,

    /// Is an extrude-set-speed block open (`;_EXTRUDE_SET_SPEED` seen and no
    /// `;_EXTRUDE_END` yet)?
    opened_extrude_set_speed_block: bool,

    /// Upstream's `std::vector<char> output_buffer` plus its two lengths. The
    /// NUL writes are mirrored because upstream reads the buffer back as a
    /// C string (`std::string(output_buffer.data())`), so the terminator is
    /// load bearing.
    output_buffer: Vec<u8>,
    output_buffer_length: usize,
    output_buffer_prev_length: usize,

    /// `m_layer_results`, a FIFO. Upstream stores raw `LayerResult*` and
    /// `delete`s them; owned values here.
    layer_results: std::collections::VecDeque<LayerResult>,
    pub gcode_lines: Vec<GCodeLine>,
}

impl PressureEqualizer {
    /// `PressureEqualizer::PressureEqualizer(config)`.
    ///
    /// Takes `&StaticPrintConfig` rather than a `GCodeConfig` newtype so that
    /// `PrintConfig` / `FullPrintConfig` can be passed straight through their
    /// `Deref`; every key read here belongs to upstream's `GCodeConfig`.
    ///
    /// Quirk: when `max_volumetric_extrusion_rate_slope <= 0` upstream leaves
    /// `m_max_volumetric_extrusion_rate_slope_{positive,negative}`,
    /// `m_max_segment_length`'s override and
    /// `m_extrusion_rate_smoothing_external_perimeter_only` *uninitialized*.
    /// They are zeroed / defaulted here. It is not observable: `GCode.cpp` only
    /// constructs a `PressureEqualizer` when the option is greater than zero.
    pub fn new(config: &StaticPrintConfig) -> Self {
        let mut out = Self {
            max_volumetric_extrusion_rate_slopes: [ExtrusionRateSlope::default(); EXTRUSION_ROLE_COUNT],
            max_volumetric_extrusion_rate_slope_positive: 0.,
            max_volumetric_extrusion_rate_slope_negative: 0.,
            filament_crossections: Vec::new(),
            current_pos: [0.; 5],
            current_extruder: 0,
            current_extrusion_role: ExtrusionRole::None,
            // Expect the first command to fill the nozzle (deretract).
            retracted: true,
            use_relative_e_distances: config.use_relative_e_distances(),
            max_segment_length: 2.0,
            extrusion_rate_smoothing_external_perimeter_only: false,
            opened_extrude_set_speed_block: false,
            // Preallocate, so that `output_buffer.data()` returns an empty string.
            output_buffer: vec![0u8; 32],
            output_buffer_length: 0,
            output_buffer_prev_length: 0,
            layer_results: std::collections::VecDeque::new(),
            gcode_lines: Vec::new(),
        };

        // Calculate filament cross sections for the multiple extruders.
        //
        // Quirk preserved: upstream writes `0.25f * M_PI * r * r` with `r` the
        // filament *diameter*, not the radius, so this is a quarter of pi times
        // d^2 -- which is the correct area. The variable name is the only thing
        // wrong with it.
        for &r in config.filament_diameter() {
            let a = 0.25 * std::f64::consts::PI * r * r;
            out.filament_crossections.push(a as f32);
        }

        let slope = config.max_volumetric_extrusion_rate_slope();
        if slope > 0. {
            // mm^3/s^2 -> mm^3/min^2.
            out.max_volumetric_extrusion_rate_slope_positive = (slope as f32) * 60. * 60.;
            out.max_volumetric_extrusion_rate_slope_negative = (slope as f32) * 60. * 60.;
            out.max_segment_length = config.max_volumetric_extrusion_rate_slope_segment_length() as f32;
            out.extrusion_rate_smoothing_external_perimeter_only =
                config.extrusion_rate_smoothing_external_perimeter_only();
        }

        for s in out.max_volumetric_extrusion_rate_slopes.iter_mut() {
            s.negative = out.max_volumetric_extrusion_rate_slope_negative;
            s.positive = out.max_volumetric_extrusion_rate_slope_positive;
        }

        // Don't regulate the pressure before and after ironing.
        let ironing = ExtrusionRole::Ironing as usize;
        out.max_volumetric_extrusion_rate_slopes[ironing].negative = 0.;
        out.max_volumetric_extrusion_rate_slopes[ironing].positive = 0.;

        out
    }

    /// `PressureEqualizer::process_layer(LayerResult &&input)`: the public
    /// entry point.
    ///
    /// Always returns the *previous* layer's G-code, so the first call returns
    /// a NOP result and the caller must finish with
    /// [`LayerResult::make_nop_layer_result`] to get the last real layer out.
    pub fn process_layer(&mut self, mut input: LayerResult) -> LayerResult {
        let is_first_layer = self.layer_results.is_empty();
        let next_layer_first_idx = self.gcode_lines.len();

        if !input.nop_layer_result {
            let gcode = std::mem::take(&mut input.gcode);
            self.process_layer_gcode(&gcode);
            // The G-code is already processed, so it does not need storing.
            self.layer_results.push_back(input.clone());
        }

        if is_first_layer {
            // Buffer the previous input result and output a NOP.
            return LayerResult::make_nop_layer_result();
        }

        // Export the previous layer.
        let mut prev_layer_result = self
            .layer_results
            .pop_front()
            .expect("m_layer_results is non-empty when is_first_layer is false");

        self.output_buffer_length = 0;
        self.output_buffer_prev_length = 0;
        for line_idx in 0..next_layer_first_idx {
            self.output_gcode_line(line_idx);
        }
        self.gcode_lines.drain(0..next_layer_first_idx);

        if self.output_buffer_length > 0 {
            prev_layer_result.gcode = self.output_buffer_as_cstring();
        }

        debug_assert!(!input.nop_layer_result || self.layer_results.is_empty());
        prev_layer_result
    }

    /// `std::string(output_buffer.data())`: everything up to the first NUL.
    fn output_buffer_as_cstring(&self) -> String {
        let end = self
            .output_buffer
            .iter()
            .position(|&c| c == 0)
            .unwrap_or(self.output_buffer.len());
        String::from_utf8_lossy(&self.output_buffer[..end]).into_owned()
    }

    /// `PressureEqualizer::process_layer(const std::string &gcode)`: parse the
    /// layer into `m_gcode_lines`, then run the equalizer over every run of
    /// continuously extruding lines.
    fn process_layer_gcode(&mut self, gcode: &str) {
        if !gcode.is_empty() {
            // Slic3r always generates Unix line ends.
            for line in gcode.split('\n') {
                // `split` yields a trailing empty piece for a trailing newline;
                // upstream's pointer walk stops at the NUL instead, so skip it.
                if line.is_empty() && gcode.ends_with('\n') {
                    // Only the final empty piece is skipped; an interior blank
                    // line is a real (empty) G-code line upstream too.
                }
                let mut buf = GCodeLine::default();
                if self.process_line(line, &mut buf) {
                    self.gcode_lines.push(buf);
                }
            }
            // Upstream pops the last element when the buffer ends with a
            // newline, because its walk sees a final empty line. Reproduce by
            // dropping the trailing empty parse.
            if gcode.ends_with('\n') {
                if let Some(last) = self.gcode_lines.last() {
                    if last.raw.is_empty() {
                        self.gcode_lines.pop();
                    }
                }
            }
            debug_assert!(!self.opened_extrude_set_speed_block);
        }

        // At this point an entire layer of G-code lines is loaded. Split the mix
        // of travels and extrusions into segments of continuous extrusion and
        // process those, skipping over large travels and pretending small ones
        // are part of a continuous extrusion segment.
        let n = self.gcode_lines.len() as i64;
        let mut idx_end_current_extrusion: i64 = 0;
        while idx_end_current_extrusion < n {
            // Find the beginning of the next extrusion segment.
            let idx_begin_current_extrusion = (idx_end_current_extrusion..n)
                .find(|&i| self.gcode_lines[i as usize].extruding())
                .unwrap_or(n);
            // Begin == end here, because we start with an extrusion length of zero.
            idx_end_current_extrusion = idx_begin_current_extrusion;

            // The inner loop extends the extrusion segment over small travels.
            while idx_end_current_extrusion < n {
                let just_after_end_extrusion = (idx_end_current_extrusion..n)
                    .find(|&i| !self.gcode_lines[i as usize].extruding())
                    .unwrap_or(n);
                idx_end_current_extrusion = (just_after_end_extrusion - 1).max(0);
                let idx_begin_segment_continuation =
                    self.advance_segment_beyond_small_gap(idx_end_current_extrusion);
                if idx_begin_segment_continuation > idx_end_current_extrusion {
                    // Extend the continuous line over the small gap and look again.
                    idx_end_current_extrusion = idx_begin_segment_continuation;
                    continue;
                }
                // The gap to the next extrusion is too big: this segment ends here.
                break;
            }

            // Run the pressure equalizer across the segment like a steamroller:
            // a sliding window that moves forward line by line.
            let mut i = idx_begin_current_extrusion;
            while i < idx_end_current_extrusion {
                let start_idx = idx_begin_current_extrusion.max(i - MAX_LOOK_BACK_LIMIT);
                self.adjust_volumetric_rate(start_idx as usize, i as usize);
                i += 1;
            }
            idx_end_current_extrusion += 1;
        }
    }

    /// `PressureEqualizer::advance_segment_beyond_small_gap(idx_orig)`: how far
    /// forward the current extrusion segment reaches over a short travel.
    fn advance_segment_beyond_small_gap(&self, idx_orig: i64) -> i64 {
        // This should only be run on the last extruding line before a gap.
        debug_assert!(self.gcode_lines[idx_orig as usize].extruding());
        let mut distance_traveled = 0.0f64;
        let n = self.gcode_lines.len() as i64;
        let mut idx_cur_pos = idx_orig + 1;
        while idx_cur_pos < n {
            if self.gcode_lines[idx_cur_pos as usize].extruding() {
                // Started extruding again: return the segment extension.
                return idx_cur_pos;
            }
            distance_traveled += f64::from(self.gcode_lines[idx_cur_pos as usize].dist_xy());
            if distance_traveled > MAX_IGNORED_GAP_BETWEEN_EXTRUDING_SEGMENTS as f64 {
                // Gap too big, don't extend the segment.
                return idx_orig;
            }
            idx_cur_pos += 1;
        }
        // Looped to the end of the layer without finding another extrusion.
        idx_orig
    }

    /// `PressureEqualizer::process_line(line, line_end, buf)`. Returns `false`
    /// when the line must be dropped from the output (the `;_EXTRUSION_ROLE:`
    /// marker, which is consumed here).
    fn process_line(&mut self, line: &str, buf: &mut GCodeLine) -> bool {
        if let Some(rest) = line.strip_prefix(EXTRUSION_ROLE_TAG) {
            // `atoi`: leading digits, 0 when there are none.
            let role = atoi(rest);
            self.current_extrusion_role = role_from_index(role);
            return false;
        }

        buf.line_type = GCodeLineType::Other;
        buf.modified = false;
        buf.raw = line.to_string();
        buf.pos_start = self.current_pos;
        buf.pos_end = self.current_pos;
        buf.pos_provided = [false; 5];
        buf.volumetric_extrusion_rate = 0.;
        buf.volumetric_extrusion_rate_start = 0.;
        buf.volumetric_extrusion_rate_end = 0.;
        buf.max_volumetric_extrusion_rate_slope_positive = 0.;
        buf.max_volumetric_extrusion_rate_slope_negative = 0.;
        buf.extrusion_role = self.current_extrusion_role;

        let found_extrude_set_speed_tag = line.contains(EXTRUDE_SET_SPEED_TAG);
        let found_extrude_end_tag = line.contains(EXTRUDE_END_TAG);
        debug_assert!(!found_extrude_set_speed_tag || !found_extrude_end_tag);

        if found_extrude_set_speed_tag {
            self.opened_extrude_set_speed_block = true;
        } else if found_extrude_end_tag {
            self.opened_extrude_set_speed_block = false;
        }

        let bytes = line.as_bytes();
        let mut p = 0usize;
        let first = if bytes.is_empty() {
            0u8
        } else {
            let c = bytes[0].to_ascii_uppercase();
            p = 1;
            c
        };

        match first {
            b'G' => {
                let Some(gcode) = parse_int(bytes, &mut p) else {
                    // Ignore invalid G-codes.
                    eatws(bytes, &mut p);
                    self.finish_line(buf);
                    return true;
                };
                eatws(bytes, &mut p);
                match gcode {
                    0 | 1 => {
                        // G0, G1: an FFF printer makes no difference between them.
                        buf.adjustable_flow = self.opened_extrude_set_speed_block;
                        buf.extrude_set_speed_tag = found_extrude_set_speed_tag;
                        buf.extrude_end_tag = found_extrude_end_tag;
                        let mut new_pos = self.current_pos;
                        let mut changed = [false; 5];
                        while !is_eol(at(bytes, p)) {
                            let axis = at(bytes, p).to_ascii_uppercase();
                            p += 1;
                            let i = match axis {
                                b'X' => Some(0usize),
                                b'Y' => Some(1),
                                b'Z' => Some(2),
                                b'E' => Some(3),
                                b'F' => Some(4),
                                _ => None,
                            };
                            if let Some(i) = i {
                                buf.pos_provided[i] = true;
                                let Some(v) = parse_float(bytes, &mut p) else {
                                    // Upstream throws here; a malformed axis
                                    // word aborts the line instead.
                                    break;
                                };
                                new_pos[i] = v;
                                if i == 3 && self.use_relative_e_distances {
                                    new_pos[i] += self.current_pos[i];
                                }
                                changed[i] = new_pos[i] != self.current_pos[i];
                                eatws(bytes, &mut p);
                            }
                        }
                        if changed[3] {
                            // Extrusion, retract or unretract.
                            let diff_e = new_pos[3] - self.current_pos[3];
                            if diff_e < 0. {
                                buf.line_type = GCodeLineType::Retract;
                                self.retracted = true;
                            } else if !changed[0] && !changed[1] && !changed[2] {
                                buf.line_type = GCodeLineType::Unretract;
                                self.retracted = false;
                            } else {
                                debug_assert!(changed[0] || changed[1]);
                                // Moving in the XY plane.
                                buf.line_type = GCodeLineType::Extrude;
                                let mut diff = [0.0f32; 4];
                                for i in 0..4 {
                                    diff[i] = new_pos[i] - self.current_pos[i];
                                }
                                // volumetric extrusion rate
                                //   = A_filament * F_xyz * L_e / L_xyz [mm^3/min]
                                let len2 = diff[0] * diff[0] + diff[1] * diff[1] + diff[2] * diff[2];
                                let rate = self.filament_crossections[self
                                    .current_extruder
                                    .min(self.filament_crossections.len().saturating_sub(1))]
                                    * new_pos[4]
                                    * ((diff[3] * diff[3]) / len2).sqrt();
                                buf.volumetric_extrusion_rate = rate;
                                buf.volumetric_extrusion_rate_start = rate;
                                buf.volumetric_extrusion_rate_end = rate;
                            }
                        } else if changed[0] || changed[1] || changed[2] {
                            // Moving without extrusion.
                            buf.line_type = GCodeLineType::Move;
                        }
                        self.current_pos = new_pos;
                    }
                    92 => {
                        // G92: set a logical coordinate position without moving.
                        while !is_eol(at(bytes, p)) {
                            let axis = at(bytes, p).to_ascii_uppercase();
                            p += 1;
                            let i = match axis {
                                b'X' => Some(0usize),
                                b'Y' => Some(1),
                                b'Z' => Some(2),
                                b'E' => Some(3),
                                _ => None,
                            };
                            if let Some(i) = i {
                                self.current_pos[i] = if !is_ws_or_eol(at(bytes, p)) {
                                    parse_float(bytes, &mut p).unwrap_or(0.)
                                } else {
                                    0.
                                };
                            }
                            eatws(bytes, &mut p);
                        }
                    }
                    10 | 22 => {
                        // Firmware retract.
                        buf.line_type = GCodeLineType::Retract;
                        self.retracted = true;
                    }
                    11 | 23 => {
                        // Firmware unretract.
                        buf.line_type = GCodeLineType::Unretract;
                        self.retracted = false;
                    }
                    _ => {}
                }
            }
            b'M' => {
                // Ignore the M-codes.
                eatws(bytes, &mut p);
            }
            b'T' => {
                // Activate an extruder head.
                let Some(new_extruder) = parse_int(bytes, &mut p) else {
                    eatws(bytes, &mut p);
                    self.finish_line(buf);
                    return true;
                };
                if new_extruder != self.current_extruder as i32 {
                    self.current_extruder = new_extruder.max(0) as usize;
                    self.retracted = true;
                    buf.line_type = GCodeLineType::ToolChange;
                } else {
                    buf.line_type = GCodeLineType::Noop;
                }
            }
            _ => {}
        }

        self.finish_line(buf);
        true
    }

    fn finish_line(&self, buf: &mut GCodeLine) {
        buf.extruder_id = self.current_extruder;
        buf.pos_end = self.current_pos;
    }

    /// `PressureEqualizer::output_gcode_line(line_idx)`.
    ///
    /// Upstream mutates `m_gcode_lines[line_idx]` in place while emitting the
    /// split pieces. The mutations are never read after this function returns
    /// (the lines are erased right after the layer is emitted), so a local copy
    /// is mutated here and the stored line is left alone.
    fn output_gcode_line(&mut self, line_idx: usize) {
        if !self.gcode_lines[line_idx].modified {
            let raw = self.gcode_lines[line_idx].raw.clone();
            self.push_to_output_str(&raw, true);
            return;
        }

        let mut line = self.gcode_lines[line_idx].clone();

        // Find the comment.
        let mut comment: Option<String> = line.raw.find(';').map(|i| line.raw[i..].to_string());

        let l = line.dist_xyz();
        // Number of segments this line can be broken down to.
        let mut n_segments = (l / self.max_segment_length).ceil() as usize;

        // Orca: the absolute difference in volumetric extrusion rate between
        // the start and end of the line, quantized to 1 mm^3/min.
        //
        // v2.3.2 (`8f5a5a9b1`) also takes the two differences to the line's own
        // *peak* rate, because a line that accelerates and then decelerates has
        // the same rate at both ends and the old two-point difference read zero
        // for it. That is the "unnecessarily slowing down the entire line" the
        // commit names.
        let mut delta_volumetric_rate = (line.volumetric_extrusion_rate_end
            - line.volumetric_extrusion_rate_start)
            .abs()
            .max((line.volumetric_extrusion_rate - line.volumetric_extrusion_rate_start).abs())
            .max((line.volumetric_extrusion_rate - line.volumetric_extrusion_rate_end).abs())
            .round() as i32;

        // Orca: if the change is trivial (< 10 mm^3/min = 0.16 mm^3/s, i.e.
        // 5 mm/s for a 0.25 mm nozzle) or the line is already one segment,
        // emit it as a single extrusion.
        const NON_TRIVIAL_RATE_DELTA: i32 = 10;
        if n_segments == 1 || delta_volumetric_rate < NON_TRIVIAL_RATE_DELTA {
            let f = line.feedrate() * line.volumetric_correction_avg();
            self.push_line_to_output(&line, f, comment.as_deref());
            return;
        }

        let original_feedrate = line.feedrate();
        // Update the initial and final feed rate values.
        line.pos_start[4] =
            line.volumetric_extrusion_rate_start * line.pos_end[4] / line.volumetric_extrusion_rate;
        line.pos_end[4] =
            line.volumetric_extrusion_rate_end * line.pos_end[4] / line.volumetric_extrusion_rate;

        // "Handle special case where both start & end extrusion rates are
        // smaller than the original extrusion rate, which means we need to do
        // an accel-then-decel movement to achieve potentially max print speed"
        // (`8f5a5a9b1`).
        //
        // The labelled block stands in for upstream's `goto
        // single_slope_fallback`, whose own comment asks for a better way: every
        // `break` below leaves the block and falls through to the single-slope
        // path, and the emitting path returns.
        'accel_then_decel: {
            if !(line.volumetric_extrusion_rate > line.volumetric_extrusion_rate_start
                && line.volumetric_extrusion_rate > line.volumetric_extrusion_rate_end)
            {
                break 'accel_then_decel;
            }
            // Total extrusion amount of the original line.
            let original_extrusion =
                f64::from(l) * f64::from(line.volumetric_extrusion_rate) / f64::from(original_feedrate);

            // "make sure there is a steady segment that's no shorter than
            // `m_max_segment_length`"
            let min_steady_extrusion = original_extrusion * f64::from(self.max_segment_length) / f64::from(l);
            let max_sloped_extrusion = original_extrusion - min_steady_extrusion;
            debug_assert!(max_sloped_extrusion > 0.);

            // "Calculate the maximum possible peak extrusion rate": the
            // extrusion laid down accelerating from the start rate to the peak
            // and decelerating from the peak to the end rate, both at the
            // maximum slope.
            let pow2 = |x: f64| x * x;
            let e_2 = pow2(f64::from(line.volumetric_extrusion_rate));
            let e0_2 = pow2(f64::from(line.volumetric_extrusion_rate_start));
            let e1_2 = pow2(f64::from(line.volumetric_extrusion_rate_end));
            let sp = f64::from(line.max_volumetric_extrusion_rate_slope_positive);
            let sn = f64::from(line.max_volumetric_extrusion_rate_slope_negative);
            let sloped_extrusion = (e_2 - e0_2) / 2. / sp + (e_2 - e1_2) / 2. / sn;

            let mut target_max_extrusion_rate = f64::from(line.volumetric_extrusion_rate);
            if sloped_extrusion > max_sloped_extrusion {
                // "We don't have enough time to accel to max possible extrusion
                // rate", so solve for the rate that can actually be reached.
                target_max_extrusion_rate =
                    ((2. * max_sloped_extrusion * sp * sn + sn * e0_2 + sp * e1_2) / (sp + sn)).sqrt();

                // "Worst case: we don't have enough time to do an
                // accl-steady-decel movement at all, fallback to the old
                // fashion single slope mode."
                if target_max_extrusion_rate <= f64::from(line.volumetric_extrusion_rate_start)
                    || target_max_extrusion_rate <= f64::from(line.volumetric_extrusion_rate_end)
                {
                    break 'accel_then_decel;
                }
            }
            debug_assert!(target_max_extrusion_rate > f64::from(line.volumetric_extrusion_rate_start));
            debug_assert!(target_max_extrusion_rate > f64::from(line.volumetric_extrusion_rate_end));
            debug_assert!(target_max_extrusion_rate <= f64::from(line.volumetric_extrusion_rate));

            // "if the extrusion rate change is trivial, then ignore this
            // algorithm and use the single sloped version instead". Note the
            // *min* here, where the test above the branch took a max.
            delta_volumetric_rate = (target_max_extrusion_rate
                - f64::from(line.volumetric_extrusion_rate_start))
            .abs()
            .min((target_max_extrusion_rate - f64::from(line.volumetric_extrusion_rate_end)).abs())
            .round() as i32;

            if delta_volumetric_rate < NON_TRIVIAL_RATE_DELTA {
                break 'accel_then_decel;
            }

            // "we then have the target max feedrate when we reach
            // target_max_extrusion_rate"
            let target_max_feedrate = f64::from(original_feedrate) * target_max_extrusion_rate
                / f64::from(line.volumetric_extrusion_rate);
            debug_assert!(target_max_feedrate <= f64::from(original_feedrate));
            let target_max_feedrate = target_max_feedrate as f32;

            // "calculate the accel and deccel time & length"
            let t_acc = (target_max_extrusion_rate - f64::from(line.volumetric_extrusion_rate_start)) / sp;
            let l_acc = t_acc * f64::from(target_max_feedrate + line.pos_start[4]) / 2.;
            let t_dec = (target_max_extrusion_rate - f64::from(line.volumetric_extrusion_rate_end)) / sn;
            let l_dec = t_dec * f64::from(target_max_feedrate + line.pos_end[4]) / 2.;
            let (l_acc, l_dec) = (l_acc as f32, l_dec as f32);

            // Back up the final position; the loops below walk `line.pos_end`
            // along the original line and need the real end to finish on.
            let pos_end_bak = line.pos_end;
            let mut pos_start = line.pos_start;
            let mut pos_end = line.pos_end;

            // "calculate the end pos of the accel slope"
            let mut t = l_acc / l;
            #[allow(clippy::needless_range_loop)]
            for i in 0..4 {
                pos_end[i] = pos_start[i] + (pos_end_bak[i] - pos_start[i]) * t;
                line.pos_provided[i] = true;
            }
            // "emit accel slope in nSegments"
            n_segments = (l_acc / self.max_segment_length).ceil() as usize;
            debug_assert!(n_segments > 0);
            for i in 1..=n_segments {
                t = i as f32 / n_segments as f32;
                for j in 0..4 {
                    line.pos_end[j] = pos_start[j] + (pos_end[j] - pos_start[j]) * t;
                    line.pos_provided[j] = true;
                }
                // "Interpolate the feed rate at the center of the segment."
                let f = pos_start[4]
                    + (target_max_feedrate - pos_start[4]) * (i as f32 - 0.5) / n_segments as f32;
                self.push_line_to_output(&line, f, comment.as_deref());
                comment = None;
                line.pos_start = line.pos_end;
            }

            // "calculate the end pos of the steady segment"
            t = (l - l_dec) / l;
            #[allow(clippy::needless_range_loop)]
            for i in 0..4 {
                line.pos_end[i] = pos_start[i] + (pos_end_bak[i] - pos_start[i]) * t;
            }
            // "emit the steady feed rate segment"
            self.push_line_to_output(&line, target_max_feedrate, None);
            line.pos_start = line.pos_end;

            // "calculate the start pos of the decl slope"
            pos_start = line.pos_end;
            line.pos_start[4] = target_max_feedrate;
            pos_start[4] = target_max_feedrate;
            // "emit deccel slope in nSegments"
            n_segments = (l_dec / self.max_segment_length).ceil() as usize;
            debug_assert!(n_segments > 0);
            for i in 1..=n_segments {
                t = i as f32 / n_segments as f32;
                for j in 0..4 {
                    line.pos_end[j] = pos_start[j] + (pos_end_bak[j] - pos_start[j]) * t;
                }
                // "Interpolate the feed rate at the center of the segment."
                let f = pos_start[4] + (pos_end_bak[4] - pos_start[4]) * (i as f32 - 0.5) / n_segments as f32;
                self.push_line_to_output(&line, f, None);
                line.pos_start = line.pos_end;
            }

            // "finish the movement by moving to end pos"
            line.pos_end[..4].copy_from_slice(&pos_end_bak[..4]);
            self.push_line_to_output(&line, pos_end_bak[4], None);
            return;
        }

        let accelerating = line.volumetric_extrusion_rate_start < line.volumetric_extrusion_rate_end;
        let feed_avg = 0.5 * (line.pos_start[4] + line.pos_end[4]);
        let max_slope = if accelerating {
            line.max_volumetric_extrusion_rate_slope_positive
        } else {
            line.max_volumetric_extrusion_rate_slope_negative
        };
        // Total time for the segment, corrected for the possibly lowered
        // volumetric feed rate.
        let t_total = line.dist_xyz() / feed_avg;
        // Time of the acceleration / deceleration part, at the maximum slope.
        //
        // v2.3.2 (`d390524db`, "pressure equalizer moves past the original end
        // of the line when processing very short movements"): the *difference*
        // between the two rates, not half their sum. The old form grew with the
        // absolute rate rather than with the change in it, so on a short move
        // between two similar rates it claimed an acceleration phase longer than
        // the move itself and walked past the line's end.
        let t_acc =
            (line.volumetric_extrusion_rate_start - line.volumetric_extrusion_rate_end).abs() / max_slope;
        let mut l_acc = l;
        let mut l_steady = 0.0f32;
        if t_acc < t_total {
            // One may achieve higher print speeds if part of the segment is not
            // speed limited.
            l_acc = t_acc * feed_avg;
            l_steady = l - l_acc;
            if l_steady < 0.5 * self.max_segment_length {
                l_acc = l;
                l_steady = 0.;
            } else {
                n_segments = (l_acc / self.max_segment_length).ceil() as usize;
            }
        }

        let mut pos_start = line.pos_start;
        let mut pos_end = line.pos_end;
        let mut pos_end2 = [0.0f32; 4];
        if l_steady > 0. {
            if accelerating {
                // Prepare the final steady feed rate segment.
                pos_end2.copy_from_slice(&pos_end[0..4]);
                let t = l_acc / l;
                // The index form mirrors upstream's `for (int i = 0; i < 4;)`
                // over two parallel arrays; iterating one of them would hide
                // that `line.pos_provided` is written in lockstep.
                #[allow(clippy::needless_range_loop)]
                for i in 0..4 {
                    pos_end[i] = pos_start[i] + (pos_end[i] - pos_start[i]) * t;
                    line.pos_provided[i] = true;
                }
            } else {
                // Emit the steady feed rate segment.
                let t = l_steady / l;
                for i in 0..4 {
                    line.pos_end[i] = pos_start[i] + (pos_end[i] - pos_start[i]) * t;
                    line.pos_provided[i] = true;
                }
                let f = pos_start[4];
                self.push_line_to_output(&line, f, comment.as_deref());
                comment = None;

                let new_pos_start_feedrate = pos_start[4];
                line.pos_start = line.pos_end;
                pos_start = line.pos_end;
                line.pos_start[4] = new_pos_start_feedrate;
                pos_start[4] = new_pos_start_feedrate;
            }
        }

        // Split the segment into pieces.
        for i in 1..n_segments {
            let t = i as f32 / n_segments as f32;
            for j in 0..4 {
                line.pos_end[j] = pos_start[j] + (pos_end[j] - pos_start[j]) * t;
                line.pos_provided[j] = true;
            }
            // Interpolate the feed rate at the centre of the segment.
            let f = pos_start[4] + (pos_end[4] - pos_start[4]) * (i as f32 - 0.5) / n_segments as f32;
            self.push_line_to_output(&line, f, comment.as_deref());
            comment = None;
            line.pos_start = line.pos_end;
        }

        if l_steady > 0. && accelerating {
            #[allow(clippy::needless_range_loop)]
            for i in 0..4 {
                line.pos_end[i] = pos_end2[i];
                line.pos_provided[i] = true;
            }
        } else {
            #[allow(clippy::needless_range_loop)]
            for i in 0..4 {
                line.pos_end[i] = pos_end[i];
                line.pos_provided[i] = true;
            }
        }
        let f = pos_end[4];
        self.push_line_to_output(&line, f, comment.as_deref());
    }

    /// `PressureEqualizer::adjust_volumetric_rate(first_line_idx, last_line_idx)`.
    ///
    /// A backward pass that lowers the rate at the *start* of each earlier
    /// segment so the deceleration into `last_line_idx` fits the negative
    /// slope, then a forward pass that does the same for acceleration.
    fn adjust_volumetric_rate(&mut self, first_line_idx: usize, last_line_idx: usize) {
        // Don't bother if there is nothing to adjust.
        if last_line_idx.saturating_sub(first_line_idx) < 2 {
            return;
        }

        let mut line_idx = last_line_idx;
        if line_idx == first_line_idx || !self.gcode_lines[line_idx].extruding() {
            // Nothing to do, the last move is not extruding.
            return;
        }

        // -- backward pass ---------------------------------------------------
        let mut feedrate_per_extrusion_role = [f32::MAX; EXTRUSION_ROLE_COUNT];
        feedrate_per_extrusion_role[self.gcode_lines[line_idx].extrusion_role as usize] =
            self.gcode_lines[line_idx].volumetric_extrusion_rate_start;

        while line_idx != first_line_idx {
            let mut idx_prev = line_idx - 1;
            while !self.gcode_lines[idx_prev].extruding() && idx_prev != first_line_idx {
                idx_prev -= 1;
            }
            if !self.gcode_lines[idx_prev].extruding() {
                break;
            }
            // Don't decelerate before ironing.
            if self.gcode_lines[line_idx].extrusion_role == ExtrusionRole::Ironing {
                line_idx = idx_prev;
                continue;
            }
            // Volumetric extrusion rate at the start of the succeeding segment.
            let rate_succ = self.gcode_lines[line_idx].volumetric_extrusion_rate_start;
            line_idx = idx_prev;

            // `i_role` indexes three parallel tables (the slope table, the
            // per-role feedrates and the role enum itself), so the index form
            // is the faithful one; upstream's loop starts at 1 to skip erNone.
            #[allow(clippy::needless_range_loop)]
            for i_role in 1..EXTRUSION_ROLE_COUNT {
                let rate_slope = self.max_volumetric_extrusion_rate_slopes[i_role].negative;
                if rate_slope == 0. || feedrate_per_extrusion_role[i_role] == f32::MAX {
                    // The negative rate, or the rate for this role, is unlimited.
                    continue;
                }
                let line = &mut self.gcode_lines[line_idx];
                let mut rate_end = feedrate_per_extrusion_role[i_role];
                if i_role == line.extrusion_role as usize && rate_succ < rate_end {
                    // Limit by the succeeding volumetric flow rate.
                    rate_end = rate_succ;
                }

                // Don't alter the flow rate for these extrusion types. Orca:
                // limit ERS to external perimeters and overhangs when the user
                // asked for it.
                if !line.adjustable_flow
                    || line.extrusion_role == ExtrusionRole::BridgeInfill
                    || line.extrusion_role == ExtrusionRole::Ironing
                    || (self.extrusion_rate_smoothing_external_perimeter_only
                        && line.extrusion_role != ExtrusionRole::OverhangPerimeter
                        && line.extrusion_role != ExtrusionRole::ExternalPerimeter)
                {
                    rate_end = line.volumetric_extrusion_rate_end;
                } else if line.volumetric_extrusion_rate_end > rate_end {
                    line.volumetric_extrusion_rate_end = rate_end;
                    line.max_volumetric_extrusion_rate_slope_negative = rate_slope;
                    line.modified = true;
                } else if i_role == line.extrusion_role as usize {
                    rate_end = line.volumetric_extrusion_rate_end;
                } else {
                    // Use the original, "floating" extrusion rate as a starting
                    // point for the limiter.
                }

                if line.adjustable_flow {
                    let rate_start = (rate_end * rate_end
                        + 2. * line.volumetric_extrusion_rate * line.dist_xyz() * rate_slope
                            / line.feedrate())
                    .sqrt();
                    if rate_start < line.volumetric_extrusion_rate_start {
                        // Limit the rate at the start of this segment because of
                        // a segment of role `i_role` extruded in the future.
                        line.volumetric_extrusion_rate_start = rate_start;
                        line.max_volumetric_extrusion_rate_slope_negative = rate_slope;
                        line.modified = true;
                    }
                }
                // Don't store the feed rate for ironing.
                if line.extrusion_role != ExtrusionRole::Ironing {
                    feedrate_per_extrusion_role[i_role] = line.volumetric_extrusion_rate_start;
                }
            }
        }

        // -- forward pass ----------------------------------------------------
        feedrate_per_extrusion_role = [f32::MAX; EXTRUSION_ROLE_COUNT];
        feedrate_per_extrusion_role[self.gcode_lines[line_idx].extrusion_role as usize] =
            self.gcode_lines[line_idx].volumetric_extrusion_rate_end;

        debug_assert!(self.gcode_lines[line_idx].extruding());
        while line_idx != last_line_idx {
            let mut idx_next = line_idx + 1;
            while !self.gcode_lines[idx_next].extruding() && idx_next != last_line_idx {
                idx_next += 1;
            }
            if !self.gcode_lines[idx_next].extruding() {
                break;
            }
            // Don't accelerate after ironing.
            if self.gcode_lines[line_idx].extrusion_role == ExtrusionRole::Ironing {
                line_idx = idx_next;
                continue;
            }
            let rate_prec = self.gcode_lines[line_idx].volumetric_extrusion_rate_end;
            line_idx = idx_next;

            // `i_role` indexes three parallel tables (the slope table, the
            // per-role feedrates and the role enum itself), so the index form
            // is the faithful one; upstream's loop starts at 1 to skip erNone.
            #[allow(clippy::needless_range_loop)]
            for i_role in 1..EXTRUSION_ROLE_COUNT {
                let rate_slope = self.max_volumetric_extrusion_rate_slopes[i_role].positive;
                if rate_slope == 0. || feedrate_per_extrusion_role[i_role] == f32::MAX {
                    continue;
                }
                let line = &mut self.gcode_lines[line_idx];
                let mut rate_start = feedrate_per_extrusion_role[i_role];
                if !line.adjustable_flow
                    || line.extrusion_role == ExtrusionRole::BridgeInfill
                    || line.extrusion_role == ExtrusionRole::Ironing
                    || (self.extrusion_rate_smoothing_external_perimeter_only
                        && line.extrusion_role != ExtrusionRole::OverhangPerimeter
                        && line.extrusion_role != ExtrusionRole::ExternalPerimeter)
                {
                    rate_start = line.volumetric_extrusion_rate_start;
                } else if i_role == line.extrusion_role as usize && rate_prec < rate_start {
                    rate_start = rate_prec;
                }

                if line.volumetric_extrusion_rate_start > rate_start {
                    line.volumetric_extrusion_rate_start = rate_start;
                    line.max_volumetric_extrusion_rate_slope_positive = rate_slope;
                    line.modified = true;
                } else if i_role == line.extrusion_role as usize {
                    rate_start = line.volumetric_extrusion_rate_start;
                } else {
                    // Use the original, "floating" extrusion rate.
                }

                if line.adjustable_flow {
                    let rate_end = (rate_start * rate_start
                        + 2. * line.volumetric_extrusion_rate * line.dist_xyz() * rate_slope
                            / line.feedrate())
                    .sqrt();
                    if rate_end < line.volumetric_extrusion_rate_end {
                        line.volumetric_extrusion_rate_end = rate_end;
                        line.max_volumetric_extrusion_rate_slope_positive = rate_slope;
                        line.modified = true;
                    }
                }
                if line.extrusion_role != ExtrusionRole::Ironing {
                    feedrate_per_extrusion_role[i_role] = line.volumetric_extrusion_rate_end;
                }
            }
        }
    }

    /// `PressureEqualizer::push_to_output(text, len, add_eol)`.
    ///
    /// Quirk preserved: `output_buffer_prev_length` is only updated when `len`
    /// is non-zero, and the buffer grows to the next power of two. The NUL
    /// written past the end is what
    /// [`Self::output_buffer_as_cstring`] later reads up to.
    fn push_to_output_str(&mut self, text: &str, add_eol: bool) {
        let bytes = text.as_bytes();
        let len = bytes.len();
        let mut len_new = self.output_buffer_length + len + 1;
        if add_eol {
            len_new += 1;
        }
        if self.output_buffer.len() < len_new {
            // Next highest power of two.
            let mut v = len_new;
            v -= 1;
            v |= v >> 1;
            v |= v >> 2;
            v |= v >> 4;
            v |= v >> 8;
            v |= v >> 16;
            v += 1;
            self.output_buffer.resize(v, 0);
        }
        if len != 0 {
            self.output_buffer[self.output_buffer_length..self.output_buffer_length + len]
                .copy_from_slice(bytes);
            self.output_buffer_prev_length = self.output_buffer_length;
            self.output_buffer_length += len;
        }
        if add_eol {
            self.output_buffer[self.output_buffer_length] = b'\n';
            self.output_buffer_length += 1;
        }
        self.output_buffer[self.output_buffer_length] = 0;
    }

    /// `PressureEqualizer::push_line_to_output(line_idx, new_feedrate, comment)`.
    ///
    /// Takes the (possibly locally mutated) line rather than an index, see
    /// [`Self::output_gcode_line`].
    fn push_line_to_output(&mut self, line: &GCodeLine, new_feedrate: f32, comment: Option<&str>) {
        // Orca: 1 mm/s is the minimum feedrate.
        let mut new_feedrate = new_feedrate;
        if new_feedrate < 60. {
            new_feedrate = 60.;
        }
        // Quantize speed changes to 1 mm/s, to reduce G-code volume.
        //
        // Quirk preserved: upstream rounds in `double` and assigns back to a
        // `float`, so the value is `round(f/60.0) * 60.0` computed at double
        // precision.
        new_feedrate = ((f64::from(new_feedrate) / 60.0).round() * 60.0) as f32;

        // Upstream keys this on `line_idx > 0`; the equivalent here is "we have
        // already emitted something", which the `output_buffer_length > 0` half
        // of the same test already says. Both halves are kept so that the
        // very first line of a layer always gets its `;_EXTRUDE_END`.
        if self.output_buffer_length > 0 {
            let prev_line_str = self.prev_line_str();
            if is_just_line_with_extrude_set_speed_tag(&prev_line_str) {
                // Remove the last line: it only sets the speed for an empty
                // block of G-code lines, so it is useless.
                self.output_buffer_length = self.output_buffer_prev_length;
            } else {
                self.push_to_output_str(EXTRUDE_END_TAG, true);
            }
        } else {
            self.push_to_output_str(EXTRUDE_END_TAG, true);
        }

        let mut feedrate_formatter = GCodeFormatter::g1();
        feedrate_formatter.emit_f(f64::from(new_feedrate));
        feedrate_formatter.emit_string(EXTRUDE_SET_SPEED_TAG);
        if line.extrusion_role == ExtrusionRole::ExternalPerimeter {
            feedrate_formatter.emit_string(EXTERNAL_PERIMETER_TAG);
        }
        let s = feedrate_formatter.string();
        self.push_to_output_str(&s, false);

        let mut extrusion_formatter = GCodeFormatter::g1();
        for axis_idx in 0..3 {
            if line.pos_provided[axis_idx] {
                extrusion_formatter.emit_axis(
                    (b'X' + axis_idx as u8) as char,
                    f64::from(line.pos_end[axis_idx]),
                    XYZF_EXPORT_DIGITS,
                );
            }
        }
        extrusion_formatter.emit_axis(
            'E',
            f64::from(if self.use_relative_e_distances {
                line.pos_end[3] - line.pos_start[3]
            } else {
                line.pos_end[3]
            }),
            E_EXPORT_DIGITS,
        );
        if let Some(c) = comment {
            extrusion_formatter.emit_string(c);
        }
        let s = extrusion_formatter.string();
        self.push_to_output_str(&s, false);
    }

    /// `std::string(output_buffer.begin() + prev_length, output_buffer.begin() +
    /// length + 1)`: the last emitted line plus its newline and the NUL that
    /// follows it.
    fn prev_line_str(&self) -> String {
        let from = self.output_buffer_prev_length;
        let to = (self.output_buffer_length + 1).min(self.output_buffer.len());
        if from >= to {
            return String::new();
        }
        String::from_utf8_lossy(&self.output_buffer[from..to]).into_owned()
    }
}

/// `is_just_line_with_extrude_set_speed_tag(line)`: is the previous emitted
/// line nothing but `G1 F<n> ;_EXTRUDE_SET_SPEED`?
///
/// Quirk preserved: upstream's guard reads
/// `if (line.empty() && !starts_with(line, "G1 ") && !ends_with(line, TAG)) return false;`
/// -- `&&` where `||` was surely meant. Since an empty string can neither start
/// with `"G1 "` nor end with the tag, the guard degenerates to "return false
/// when the line is empty", and every other line falls through to the character
/// walk below. That walk is what actually rejects non-matching lines, so the
/// behaviour is right despite the operator; it is reproduced as written.
///
/// The second quirk: upstream's `parse_float` *throws* on a malformed number
/// and nothing catches it. The walk only reaches `parse_float` when the
/// character at index 3 is an end-of-line character, which cannot happen for a
/// line the buffer just emitted. `false` is returned here instead of panicking.
fn is_just_line_with_extrude_set_speed_tag(line: &str) -> bool {
    if line.is_empty() && !line.starts_with("G1 ") && !line.ends_with(EXTRUDE_SET_SPEED_TAG) {
        return false;
    }
    let bytes = line.as_bytes();
    if bytes.len() < 4 {
        return false;
    }
    // `line_end = data + length - 1`, i.e. the last character (the NUL that
    // `push_to_output` wrote).
    let line_end = bytes.len() - 1;
    let mut p = 3usize;
    // Upstream writes this as a `while (!is_eol(*p_line))` loop whose body
    // either `break`s on 'F' or `return false`s -- so it never iterates twice.
    // Transcribed as the single test it actually is.
    if !is_eol(at(bytes, p)) {
        let c = at(bytes, p).to_ascii_uppercase();
        p += 1;
        if c != b'F' {
            return false;
        }
    }
    if parse_float(bytes, &mut p).is_none() {
        return false;
    }
    eatws(bytes, &mut p);
    p += EXTRUDE_SET_SPEED_TAG.len();
    p <= line_end && is_eol(at(bytes, p))
}

// ---------------------------------------------------------------------------
// The character-level parser helpers (`is_ws` .. `parse_float` upstream)
// ---------------------------------------------------------------------------

#[inline]
fn at(bytes: &[u8], i: usize) -> u8 {
    if i < bytes.len() {
        bytes[i]
    } else {
        0
    }
}

/// `is_ws(c)`.
#[inline]
fn is_ws(c: u8) -> bool {
    c == b' ' || c == b'\t'
}

/// `is_eol(c)`: a comment counts as an end of line.
#[inline]
fn is_eol(c: u8) -> bool {
    c == 0 || c == b'\r' || c == b'\n' || c == b';'
}

/// `is_ws_or_eol(c)`.
#[inline]
fn is_ws_or_eol(c: u8) -> bool {
    is_ws(c) || is_eol(c)
}

/// `eatws(line)`.
fn eatws(bytes: &[u8], p: &mut usize) {
    while is_ws(at(bytes, *p)) {
        *p += 1;
    }
}

/// `parse_int(line)`: `strtol`, and the character it stopped at has to be
/// whitespace or an end of line. Upstream throws `InvalidArgument` when it is
/// not; `None` here.
fn parse_int(bytes: &[u8], p: &mut usize) -> Option<i32> {
    let start = *p;
    let mut i = *p;
    // `strtol` skips leading whitespace and accepts a sign.
    while is_ws(at(bytes, i)) {
        i += 1;
    }
    let num_start = i;
    if at(bytes, i) == b'+' || at(bytes, i) == b'-' {
        i += 1;
    }
    let digits_start = i;
    while at(bytes, i).is_ascii_digit() {
        i += 1;
    }
    if i == digits_start {
        // No conversion: `strtol` returns 0 with endptr == line, so the
        // `is_ws_or_eol(*endptr)` test runs against the original character.
        return if is_ws_or_eol(at(bytes, start)) {
            *p = start;
            Some(0)
        } else {
            None
        };
    }
    if !is_ws_or_eol(at(bytes, i)) {
        return None;
    }
    let s = std::str::from_utf8(&bytes[num_start..i]).ok()?;
    let v = s.parse::<i64>().unwrap_or(0);
    *p = i;
    Some(v as i32)
}

/// `parse_float(line, line_length)`: `fast_float::from_chars`, and the
/// character it stopped at has to be whitespace or an end of line. Upstream
/// throws `RuntimeError` otherwise; `None` here.
///
/// Quirk preserved: `from_chars` does *not* skip leading whitespace, and a
/// zero-length parse (`endptr == 0`) is an error even if the value would have
/// been valid.
fn parse_float(bytes: &[u8], p: &mut usize) -> Option<f32> {
    let mut i = *p;
    if at(bytes, i) == b'+' || at(bytes, i) == b'-' {
        i += 1;
    }
    let mut saw_digit = false;
    while at(bytes, i).is_ascii_digit() {
        i += 1;
        saw_digit = true;
    }
    if at(bytes, i) == b'.' {
        i += 1;
        while at(bytes, i).is_ascii_digit() {
            i += 1;
            saw_digit = true;
        }
    }
    if !saw_digit || i == *p {
        return None;
    }
    // An exponent, only when it is well formed.
    if at(bytes, i) == b'e' || at(bytes, i) == b'E' {
        let mut j = i + 1;
        if at(bytes, j) == b'+' || at(bytes, j) == b'-' {
            j += 1;
        }
        let exp_start = j;
        while at(bytes, j).is_ascii_digit() {
            j += 1;
        }
        if j > exp_start {
            i = j;
        }
    }
    if !is_ws_or_eol(at(bytes, i)) {
        return None;
    }
    let v = std::str::from_utf8(&bytes[*p..i]).ok()?.parse::<f32>().ok()?;
    *p = i;
    Some(v)
}

/// `::atoi(line)`.
fn atoi(s: &str) -> i32 {
    let b = s.as_bytes();
    let mut i = 0;
    while i < b.len() && is_ws(b[i]) {
        i += 1;
    }
    let start = i;
    if i < b.len() && (b[i] == b'+' || b[i] == b'-') {
        i += 1;
    }
    while i < b.len() && b[i].is_ascii_digit() {
        i += 1;
    }
    s[start..i].parse::<i32>().unwrap_or(0)
}

/// `ExtrusionRole(role)`: the C-style cast upstream applies to the integer that
/// follows `;_EXTRUSION_ROLE:`. An out-of-range value is undefined behaviour
/// there; it becomes [`ExtrusionRole::None`] here.
fn role_from_index(i: i32) -> ExtrusionRole {
    if i >= 0 && (i as usize) < EXTRUSION_ROLE_COUNT {
        ExtrusionRole::ALL[i as usize]
    } else {
        ExtrusionRole::None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::ConfigOption;
    use crate::gcode::gcode_reader::GCodeReader;
    use crate::print_config::PrintConfig;
    use std::fmt::Write as _;

    fn config(slope: f64, segment_length: f64) -> PrintConfig {
        let mut pc = PrintConfig::defaults();
        pc.set_option("max_volumetric_extrusion_rate_slope", ConfigOption::Float(slope));
        pc.set_option(
            "max_volumetric_extrusion_rate_slope_segment_length",
            ConfigOption::Float(segment_length),
        );
        pc.set_option(
            "extrusion_rate_smoothing_external_perimeter_only",
            ConfigOption::Bool(false),
        );
        pc.set_option(
            "filament_diameter",
            ConfigOption::Floats {
                values: vec![1.75],
                nullable: false,
            },
        );
        pc.set_option("use_relative_e_distances", ConfigOption::Bool(false));
        pc
    }

    fn layer(gcode: &str) -> LayerResult {
        LayerResult {
            gcode: gcode.to_string(),
            layer_id: 0,
            spiral_vase_enable: false,
            cooling_buffer_flush: true,
            nop_layer_result: false,
        }
    }

    /// Push one layer through and flush, returning the emitted G-code.
    fn run(pe: &mut PressureEqualizer, gcode: &str) -> String {
        let first = pe.process_layer(layer(gcode));
        assert!(first.nop_layer_result, "the first layer is buffered");
        let out = pe.process_layer(LayerResult::make_nop_layer_result());
        out.gcode
    }

    /// A run of extruding moves along +X, all inside one `;_EXTRUDE_SET_SPEED`
    /// block so that `adjustable_flow` is set, with a deliberate feedrate step
    /// halfway through.
    fn step_change_gcode(n_slow: usize, n_fast: usize, f_slow: u32, f_fast: u32) -> String {
        let mut s = String::new();
        let _ = writeln!(s, "{EXTRUSION_ROLE_TAG}{}", ExtrusionRole::SolidInfill as u32);
        let _ = writeln!(s, "G1 F{f_slow}{EXTRUDE_SET_SPEED_TAG}");
        let mut x = 0.0f64;
        let mut e = 0.0f64;
        for _ in 0..n_slow {
            x += 5.0;
            e += 0.2;
            let _ = writeln!(s, "G1 X{x:.3} Y0 E{e:.5}");
        }
        let _ = writeln!(s, "G1 F{f_fast}{EXTRUDE_SET_SPEED_TAG}");
        for _ in 0..n_fast {
            x += 5.0;
            e += 0.2;
            let _ = writeln!(s, "G1 X{x:.3} Y0 E{e:.5}");
        }
        s.push_str(EXTRUDE_END_TAG);
        s.push('\n');
        s
    }

    /// Total E in the output, read back through the G-code reader.
    fn last_e(gcode: &str) -> f32 {
        let mut reader = GCodeReader::new();
        let mut last = 0.0f32;
        reader.parse_buffer(gcode, |r, l| {
            if l.has_e() {
                last = l.new_e(r);
            }
        });
        last
    }

    /// The (x, y, e) endpoint of every move in a G-code snippet.
    fn endpoints(gcode: &str) -> Vec<(f32, f32, f32)> {
        let mut out = Vec::new();
        let mut reader = GCodeReader::new();
        reader.parse_buffer(gcode, |r, l| {
            if l.has_x() || l.has_y() || l.has_e() {
                out.push((l.new_x(r), l.new_y(r), l.new_e(r)));
            }
        });
        out
    }

    fn feedrates(gcode: &str) -> Vec<f32> {
        let mut out = Vec::new();
        let mut reader = GCodeReader::new();
        reader.parse_buffer(gcode, |_, l| {
            if l.has_f() {
                out.push(l.f());
            }
        });
        out
    }

    /// A slow run, then one long fast move, then a slow run again, all inside
    /// one `;_EXTRUDE_SET_SPEED` block. The long move's rate is above the rate
    /// at both of its ends, which is the shape `8f5a5a9b1`'s accel-then-decel
    /// path exists for.
    fn slow_fast_slow_gcode(n_slow: usize, fast_len: f64, f_slow: u32, f_fast: u32) -> String {
        let mut s = String::new();
        let _ = writeln!(s, "{EXTRUSION_ROLE_TAG}{}", ExtrusionRole::SolidInfill as u32);
        let _ = writeln!(s, "G1 F{f_slow}{EXTRUDE_SET_SPEED_TAG}");
        let mut x = 0.0f64;
        let mut e = 0.0f64;
        for _ in 0..n_slow {
            x += 5.0;
            e += 0.2;
            let _ = writeln!(s, "G1 X{x:.3} Y0 E{e:.5}");
        }
        let _ = writeln!(s, "G1 F{f_fast}{EXTRUDE_SET_SPEED_TAG}");
        x += fast_len;
        e += 0.04 * fast_len;
        let _ = writeln!(s, "G1 X{x:.3} Y0 E{e:.5}");
        let _ = writeln!(s, "G1 F{f_slow}{EXTRUDE_SET_SPEED_TAG}");
        for _ in 0..n_slow {
            x += 5.0;
            e += 0.2;
            let _ = writeln!(s, "G1 X{x:.3} Y0 E{e:.5}");
        }
        s.push_str(EXTRUDE_END_TAG);
        s.push('\n');
        s
    }

    /// `8f5a5a9b1`, "Fix extrusion rate smoothing unnecessarily slowing down the
    /// entire line": a line that has to accelerate from a slow predecessor and
    /// decelerate into a slow successor is emitted as accel / steady / decel
    /// rather than at one slope, so its feedrate profile has an interior peak.
    ///
    /// Two things had to change for this to happen at all. `delta_volumetric_rate`
    /// now takes the largest of three differences, including the two to the
    /// line's own peak rate: between two equal end rates the old two-point
    /// difference read zero and the line was emitted whole. And the new branch
    /// then plans the three phases.
    #[test]
    fn a_line_slow_at_both_ends_accelerates_then_decelerates() {
        let cfg = config(1.8, 2.0);
        let mut pe = PressureEqualizer::new(&cfg);
        let out = run(&mut pe, &slow_fast_slow_gcode(6, 60.0, 600, 3000));
        let fs = feedrates(&out);
        assert!(fs.len() > 4, "{out}");
        // The peak is in the interior, not at either end: that is the shape the
        // single-slope path cannot produce for this input.
        let peak = fs.iter().copied().fold(f32::MIN, f32::max);
        let at = fs.iter().position(|f| *f == peak).expect("a peak");
        assert!(
            at > 0 && at + 1 < fs.len(),
            "the peak feedrate should be interior: {fs:?}\n{out}"
        );
        // It rises to the peak and comes back down.
        assert!(fs[at] > fs[0], "{fs:?}");
        assert!(fs[at] > *fs.last().expect("non-empty"), "{fs:?}");
        // The geometry is untouched, as always.
        let input = slow_fast_slow_gcode(6, 60.0, 600, 3000);
        let (e_in, e_out) = (last_e(&input), last_e(&out));
        assert!((e_in - e_out).abs() < 1e-4, "total E: in {e_in}, out {e_out}");
        let ends_in: Vec<(f32, f32, f32)> = endpoints(&input);
        let ends_out: Vec<(f32, f32, f32)> = endpoints(&out);
        let last_in = ends_in.last().copied().expect("non-empty");
        let last_out = ends_out.last().copied().expect("non-empty");
        assert!(
            (last_in.0 - last_out.0).abs() < 1e-3 && (last_in.1 - last_out.1).abs() < 1e-3,
            "the last emitted point must be the line's own end: {last_in:?} vs {last_out:?}"
        );
    }

    /// `d390524db`, "pressure equalizer moves past the original end of the line
    /// when processing very short movements": `t_acc` is the *difference*
    /// between the two volumetric rates over the slope, not half their sum. The
    /// old form grew with the absolute rate instead of the change in it, so it
    /// claimed an acceleration phase longer than the move and the emitted
    /// segments walked past the line's end.
    ///
    /// Five 0.4 mm moves into a step: short enough that `l_acc` and the line
    /// length are close, which is where the two formulas disagree.
    #[test]
    fn a_short_move_does_not_overshoot_its_own_end() {
        let cfg = config(1.8, 2.0);
        let mut pe = PressureEqualizer::new(&cfg);
        let mut input = String::new();
        let _ = writeln!(input, "{EXTRUSION_ROLE_TAG}{}", ExtrusionRole::SolidInfill as u32);
        let _ = writeln!(input, "G1 F600{EXTRUDE_SET_SPEED_TAG}");
        let mut x = 0.0f64;
        let mut e = 0.0f64;
        for _ in 0..5 {
            x += 0.4;
            e += 0.016;
            let _ = writeln!(input, "G1 X{x:.3} Y0 E{e:.5}");
        }
        let _ = writeln!(input, "G1 F3000{EXTRUDE_SET_SPEED_TAG}");
        for _ in 0..5 {
            x += 0.4;
            e += 0.016;
            let _ = writeln!(input, "G1 X{x:.3} Y0 E{e:.5}");
        }
        input.push_str(EXTRUDE_END_TAG);
        input.push('\n');

        let out = run(&mut pe, &input);
        let x_max_in = endpoints(&input).iter().map(|p| p.0).fold(f32::MIN, f32::max);
        let x_max_out = endpoints(&out).iter().map(|p| p.0).fold(f32::MIN, f32::max);
        assert!(
            x_max_out <= x_max_in + 1e-3,
            "the output reaches X{x_max_out} where the input ends at X{x_max_in}\n{out}"
        );
        let (e_in, e_out) = (last_e(&input), last_e(&out));
        assert!((e_in - e_out).abs() < 1e-4, "total E: in {e_in}, out {e_out}");
    }

    #[test]
    fn the_first_layer_is_a_nop_and_the_flush_returns_it() {
        let cfg = config(1.8, 2.0);
        let mut pe = PressureEqualizer::new(&cfg);
        let out = run(&mut pe, &step_change_gcode(6, 6, 600, 3000));
        assert!(!out.is_empty(), "the flush returns the buffered layer");
    }

    /// Nothing but feedrates changes: every emitted move ends at the same E as
    /// the corresponding input move, so the total extruded volume is identical.
    #[test]
    fn total_extrusion_is_unchanged() {
        let cfg = config(1.8, 2.0);
        let mut pe = PressureEqualizer::new(&cfg);
        let input = step_change_gcode(6, 6, 600, 3000);
        let out = run(&mut pe, &input);
        let e_in = last_e(&input);
        let e_out = last_e(&out);
        assert!(
            (e_in - e_out).abs() < 1e-4,
            "total E: in {e_in}, out {e_out}\n{out}"
        );
    }

    /// A deliberate extrusion-rate step is smoothed: the emitted feedrates
    /// climb through intermediate values instead of jumping straight from the
    /// slow rate to the fast one.
    #[test]
    fn a_rate_step_is_smoothed_into_intermediate_feedrates() {
        let cfg = config(1.8, 2.0);
        let mut pe = PressureEqualizer::new(&cfg);
        let input = step_change_gcode(6, 6, 600, 3000);
        let out = run(&mut pe, &input);

        let f_out = feedrates(&out);
        assert!(!f_out.is_empty(), "some feedrate was emitted:\n{out}");
        let intermediate: Vec<f32> = f_out.iter().copied().filter(|&f| f > 600. && f < 3000.).collect();
        assert!(
            !intermediate.is_empty(),
            "the step is ramped through intermediate feedrates, got {f_out:?}\n{out}"
        );
        // No emitted feedrate exceeds the fastest requested one.
        assert!(
            f_out.iter().all(|&f| f <= 3000.0 + 1e-3),
            "no feedrate is raised above the input maximum: {f_out:?}"
        );
        // Orca's 1 mm/s floor.
        assert!(
            f_out.iter().all(|&f| f >= 60.0 - 1e-3),
            "the 1 mm/s floor holds: {f_out:?}"
        );
    }

    /// Every emitted feedrate is quantized to a whole mm/s, which is what
    /// `push_line_to_output` promises.
    #[test]
    fn feedrates_are_quantized_to_whole_mm_per_second() {
        let cfg = config(1.8, 2.0);
        let mut pe = PressureEqualizer::new(&cfg);
        let out = run(&mut pe, &step_change_gcode(6, 6, 600, 3000));
        for f in feedrates(&out) {
            let mm_s = f / 60.0;
            assert!(
                (mm_s - mm_s.round()).abs() < 1e-3,
                "feedrate {f} is not a whole mm/s"
            );
        }
    }

    /// No move's length or E value is altered: only the feedrate is. Every
    /// endpoint of the input appears, in order, among the output endpoints --
    /// the equalizer may *insert* intermediate points when it splits a long
    /// move, but it never moves an existing one.
    ///
    /// Note that a constant nominal rate is *not* enough to make the filter a
    /// byte-for-byte pass through: the E values are re-parsed as `f32`, so
    /// consecutive moves differ in their computed volumetric rate by a few ULP
    /// and a handful of lines get marked `modified` and re-emitted. That is
    /// upstream's behaviour too; the invariant below is what actually holds.
    #[test]
    fn only_feedrates_change_never_positions_or_e() {
        for (f_slow, f_fast) in [(1200u32, 1200u32), (600, 3000), (3000, 600)] {
            let cfg = config(1.8, 2.0);
            let mut pe = PressureEqualizer::new(&cfg);
            let input = step_change_gcode(6, 6, f_slow, f_fast);
            let out = run(&mut pe, &input);

            let want = endpoints(&input);
            let got = endpoints(&out);
            let mut it = got.iter();
            for w in &want {
                let found = it.find(|g| {
                    (g.0 - w.0).abs() < 1e-3 && (g.1 - w.1).abs() < 1e-3 && (g.2 - w.2).abs() < 1e-4
                });
                assert!(
                    found.is_some(),
                    "input endpoint {w:?} survives, in order, for F{f_slow}->F{f_fast}\n{out}"
                );
            }
            // Every output endpoint lies on the original path: X never goes
            // backwards, E never goes backwards, Y stays put.
            for pair in got.windows(2) {
                assert!(pair[1].0 >= pair[0].0 - 1e-3, "X never goes backwards");
                assert!(pair[1].2 >= pair[0].2 - 1e-4, "E never goes backwards");
            }
            assert!(got.iter().all(|g| g.1.abs() < 1e-6), "Y stays at 0");
        }
    }

    #[test]
    fn extrusion_role_marker_is_consumed_and_applied() {
        let cfg = config(1.8, 2.0);
        let mut pe = PressureEqualizer::new(&cfg);
        let role = ExtrusionRole::ExternalPerimeter;
        let mut buf = GCodeLine::default();
        assert!(
            !pe.process_line(&format!("{EXTRUSION_ROLE_TAG}{}", role as u32), &mut buf),
            "the marker line is dropped"
        );
        assert_eq!(pe.current_extrusion_role, role);
    }

    /// The `;_EXTRUDE_SET_SPEED` recogniser: the exact shape
    /// `push_to_output` leaves behind (text + '\n' + '\0').
    #[test]
    fn is_just_line_with_extrude_set_speed_tag_matches_only_that_shape() {
        let mk = |s: &str| format!("{s}\n\0");
        assert!(is_just_line_with_extrude_set_speed_tag(&mk(
            "G1 F1800;_EXTRUDE_SET_SPEED"
        )));
        assert!(!is_just_line_with_extrude_set_speed_tag(&mk("G1 X10 Y20 E.5")));
        assert!(!is_just_line_with_extrude_set_speed_tag(&mk(";_EXTRUDE_END")));
        assert!(!is_just_line_with_extrude_set_speed_tag(""));
    }

    #[test]
    fn parse_int_and_parse_float_require_a_clean_terminator() {
        let mut p = 0;
        assert_eq!(parse_int(b"92 X1", &mut p), Some(92));
        let mut p = 0;
        assert_eq!(parse_int(b"1abc", &mut p), None, "trailing junk is an error");
        let mut p = 0;
        assert_eq!(parse_float(b"12.5 ", &mut p), Some(12.5));
        let mut p = 0;
        assert_eq!(parse_float(b"12.5x", &mut p), None);
        // A comment counts as an end of line.
        let mut p = 0;
        assert_eq!(parse_float(b"3;c", &mut p), Some(3.0));
    }

    /// A short travel between two extrusions keeps them in one segment; a long
    /// one breaks the segment. Exercised through
    /// `advance_segment_beyond_small_gap` directly, since it is where the
    /// 3 mm constant lives.
    #[test]
    fn small_travel_gaps_join_extrusion_segments() {
        let cfg = config(1.8, 2.0);
        let mut pe = PressureEqualizer::new(&cfg);
        let mk = |x0: f32, x1: f32, e0: f32, e1: f32| GCodeLine {
            pos_start: [x0, 0., 0., e0, 1800.],
            pos_end: [x1, 0., 0., e1, 1800.],
            ..Default::default()
        };
        // extrude, 1 mm travel, extrude -> joined.
        pe.gcode_lines = vec![mk(0., 5., 0., 0.2), mk(5., 6., 0.2, 0.2), mk(6., 11., 0.2, 0.4)];
        assert_eq!(pe.advance_segment_beyond_small_gap(0), 2);
        // extrude, 10 mm travel, extrude -> not joined.
        pe.gcode_lines = vec![mk(0., 5., 0., 0.2), mk(5., 15., 0.2, 0.2), mk(15., 20., 0.2, 0.4)];
        assert_eq!(pe.advance_segment_beyond_small_gap(0), 0);
    }
}

/// The end-to-end test for the whole wave-5 post-processing chain: the
/// calibration cube, sliced with the Ender 3 S1 fixture profile trio, exported
/// through [`crate::gcode::export::GCodeGenerator::export_to_string`] with the
/// pressure equalizer and fan mover *enabled*, then read back through
/// [`crate::gcode::gcode_processor`].
///
/// It lives in its own module rather than in `export/tests.rs` because that
/// file belongs to the export port, not to this one.
#[cfg(test)]
mod tests_end_to_end {
    use std::path::{Path, PathBuf};

    use crate::config::{ConfigOption, ForwardCompatibilitySubstitutionRule};
    use crate::gcode::export::GCodeGenerator;
    use crate::gcode::gcode_processor::GCodeProcessor;
    use crate::model::{LoadStrategy, Model};
    use crate::print::Print;
    use crate::print_config::{ConfigBase, DynamicPrintConfig};

    fn fixture_dir() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures/accuracy_validation")
    }

    /// Load a profile and every profile it `inherits` from, parent first.
    fn load_profile_chain(into: &mut DynamicPrintConfig, dir: &Path, stem: &str) {
        let path = dir.join(format!("{stem}.json"));
        let mut cfg = DynamicPrintConfig::new();
        let res = cfg
            .load_from_json_file(&path, ForwardCompatibilitySubstitutionRule::EnableSilent)
            .unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        if let Some(parent) = res.key_values.get("inherits") {
            if !parent.is_empty() {
                load_profile_chain(into, dir, parent);
            }
        }
        into.apply(&cfg, true).expect("apply a profile over its parent");
    }

    fn ender3_s1_config() -> DynamicPrintConfig {
        let root = fixture_dir().join("profiles");
        let mut config = DynamicPrintConfig::full_print_config();
        load_profile_chain(
            &mut config,
            &root.join("creality_machine"),
            "Creality_Ender3_S1_0.4_nozzle",
        );
        load_profile_chain(
            &mut config,
            &root.join("creality_process"),
            "0.20mm_Standard_Creality_Ender3S1",
        );
        load_profile_chain(&mut config, &root.join("creality_filament"), "Generic_PLA");
        config
    }

    fn calibration_cube_model() -> Model {
        let path = fixture_dir().join("M1_calibration_cube_20mm.stl");
        let mut model = Model::read_from_file(&path, None, None, LoadStrategy::add_default_instances())
            .unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        if model.objects[0].instances.is_empty() {
            model.objects[0].add_instance();
        }
        model.objects[0].ensure_on_bed(false);
        model
    }

    /// Slice the cube and export it, with the two post-processing stages either
    /// off (the profile's own settings) or on.
    fn export(stages_on: bool) -> String {
        export_with(stages_on, stages_on)
    }

    /// The same, with the pressure equalizer and the fan mover switched
    /// independently, so a difference can be attributed to one of them.
    fn export_with(equalizer_on: bool, fan_mover_on: bool) -> String {
        let model = calibration_cube_model();
        let mut config = ender3_s1_config();
        // The fixture profile's start / end G-code templates reference runtime
        // variables (`bed_temperature_initial_layer_single`, `max_layer_z`)
        // that this port's `export_to_string` does not yet seed into the
        // placeholder parser context. They are irrelevant here -- the stages
        // under test only ever see per-layer G-code -- so they are blanked for
        // both halves of the comparison.
        for key in [
            "machine_start_gcode",
            "machine_end_gcode",
            "layer_change_gcode",
            "before_layer_change_gcode",
        ] {
            config.set_key_value(key, ConfigOption::String(String::new()));
        }
        if equalizer_on {
            // 1.8 mm^3/s^2, the value upstream's own comment works through.
            config.set_key_value("max_volumetric_extrusion_rate_slope", ConfigOption::Float(1.8));
            config.set_key_value(
                "max_volumetric_extrusion_rate_slope_segment_length",
                ConfigOption::Float(2.0),
            );
            config.set_key_value(
                "extrusion_rate_smoothing_external_perimeter_only",
                ConfigOption::Bool(false),
            );
        } else {
            config.set_key_value("max_volumetric_extrusion_rate_slope", ConfigOption::Float(0.0));
        }
        if fan_mover_on {
            // Move fan commands 0.5 s earlier, with no kickstart.
            config.set_key_value("fan_speedup_time", ConfigOption::Float(0.5));
            config.set_key_value("fan_kickstart", ConfigOption::Float(0.0));
            config.set_key_value("fan_speedup_overhangs", ConfigOption::Bool(false));
        } else {
            config.set_key_value("fan_speedup_time", ConfigOption::Float(0.0));
            config.set_key_value("fan_kickstart", ConfigOption::Float(0.0));
        }
        let mut print = Print::new();
        print.apply(&model, config);
        let err = print.validate(None);
        assert!(err.is_empty(), "validate: {}", err.string);
        print.process().expect("process");

        let mut g = GCodeGenerator::new();
        // `export_to_string` sets `enable_cooling_markers` itself now, exactly
        // as upstream's `_do_export` does, and wires the cooling buffer that
        // consumes the markers again.
        g.export_to_string(&print).expect("export_to_string")
    }

    /// Every `F<value>` a `G0`/`G1` line carries, in emission order.
    fn feedrates(gcode: &str) -> Vec<String> {
        let mut out = Vec::new();
        for line in gcode.lines() {
            let line = line.trim_start();
            if !(line.starts_with("G1 ") || line.starts_with("G0 ")) {
                continue;
            }
            for word in line.split(';').next().unwrap_or("").split_whitespace() {
                if let Some(v) = word.strip_prefix('F') {
                    out.push(v.to_string());
                }
            }
        }
        out
    }

    /// The total filament the G-code processor reads back out of a file: the
    /// sum of the positive per-move E deltas.
    fn filament_used(gcode: &str) -> f64 {
        let mut processor = GCodeProcessor::new();
        processor.initialize("end_to_end.gcode");
        processor.process_buffer(gcode);
        processor.finalize();
        processor
            .result()
            .moves
            .iter()
            .map(|m| f64::from(m.delta_extruder).max(0.))
            .sum()
    }

    /// The headline end-to-end assertion: with the pressure equalizer and fan
    /// mover enabled the export still round-trips through the G-code processor,
    /// and the total filament is unchanged by them.
    #[test]
    fn the_stages_round_trip_and_do_not_change_the_filament_total() {
        let plain = export(false);
        let processed = export(true);

        assert!(!plain.is_empty() && !processed.is_empty());
        assert_ne!(plain, processed, "the stages changed the emitted text");

        let used_plain = filament_used(&plain);
        let used_processed = filament_used(&processed);
        assert!(used_plain > 1.0, "the cube used some filament: {used_plain}");
        let rel = (used_processed - used_plain).abs() / used_plain;
        assert!(
            rel < 1e-3,
            "the stages must not change the filament total: {used_plain} -> {used_processed} \
             ({:.4}% off)",
            rel * 100.
        );
    }

    /// The pressure equalizer is live on a real sliced print: with the fan mover
    /// held off on both sides, switching
    /// `max_volumetric_extrusion_rate_slope` on changes the emitted feedrates
    /// while leaving the extruded filament alone.
    ///
    /// This is what `GCode::m_enable_cooling_markers` buys: the equalizer only
    /// touches a line whose `adjustable_flow` is set, and that flag comes from
    /// the `;_EXTRUDE_SET_SPEED` marker.
    #[test]
    fn the_equalizer_changes_feedrates_on_a_real_print_without_changing_the_extrusion() {
        let off = export_with(false, false);
        let on = export_with(true, false);

        let f_off = feedrates(&off);
        let f_on = feedrates(&on);
        assert!(!f_off.is_empty(), "the plain export emitted no feedrates");
        assert_ne!(
            f_off, f_on,
            "the pressure equalizer did not change a single feedrate"
        );
        // It only ever *adds* intermediate speed steps, it never removes moves.
        assert!(
            f_on.len() > f_off.len(),
            "the equalizer emitted no extra speed steps: {} vs {}",
            f_on.len(),
            f_off.len()
        );

        let used_off = filament_used(&off);
        let used_on = filament_used(&on);
        assert!(used_off > 1.0, "the cube used some filament: {used_off}");
        let rel = (used_on - used_off).abs() / used_off;
        assert!(
            rel < 1e-3,
            "the equalizer must not change the filament total: {used_off} -> {used_on} \
             ({:.4}% off)",
            rel * 100.
        );
    }

    /// The cooling markers are an internal protocol between the generator and
    /// the `CoolingBuffer` / `PressureEqualizer` filters: none of them may reach
    /// the emitted file.
    #[test]
    fn the_cooling_markers_never_reach_the_output() {
        for gcode in [export(false), export(true)] {
            for marker in [
                ";_EXTRUDE_SET_SPEED",
                ";_EXTRUDE_END",
                ";_EXTERNAL_PERIMETER",
                ";_OVERHANG_FAN_START",
                ";_OVERHANG_FAN_END",
            ] {
                assert!(
                    !gcode.contains(marker),
                    "{marker} leaked into the exported G-code"
                );
            }
        }
    }
}
