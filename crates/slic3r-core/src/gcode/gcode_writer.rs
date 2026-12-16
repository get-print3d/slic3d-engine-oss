//! Port of libslic3r/GCodeWriter.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! The low-level G-code emitter: every line the slicer writes for a motion,
//! a temperature, a fan or a retraction goes through here. Byte-for-byte
//! fidelity with upstream matters more in this module than anywhere else in
//! the port, so [`GCodeFormatter::emit_axis`] is a literal transcription of the
//! upstream buffer surgery rather than a `format!` rewrite - including its
//! visible quirks (see the tests at the bottom of this file).
//!
//! Not ported: nothing. Every member of `GCodeWriter` is here.

use crate::gcode::extruder::{Extruder, SharedFilamentState};
use crate::gcode::gcode_processor::{ETags, RESERVED_TAGS_COMPATIBLE};
use crate::libslic3r::{is_approx_f64, EPSILON, MAXIMUM_EXTRUDER_NUMBER, PI};
use crate::point::{Vec2d, Vec3d};
use crate::print_config::{ConfigBase, GCodeConfig, GCodeFlavor, PowerLossRecoveryMode, PrintConfig};

/// `enum LiftType` (PrintConfig.hpp).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum LiftType {
    #[default]
    NormalLift,
    SpiralLift,
    LazyLift,
}

/// `GCodeWriter::supports_separate_travel_acceleration(flavor)`.
pub fn supports_separate_travel_acceleration(flavor: GCodeFlavor) -> bool {
    matches!(
        flavor,
        GCodeFlavor::Repetier | GCodeFlavor::MarlinFirmware | GCodeFlavor::RepRapFirmware
    )
}

/// `GCodeWriter::Acceleration`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Acceleration {
    Travel,
    Print,
}

// ---------------------------------------------------------------------------
// GCodeFormatter
// ---------------------------------------------------------------------------

/// `GCodeFormatter::XYZF_EXPORT_DIGITS`.
pub const XYZF_EXPORT_DIGITS: usize = 3;
/// `GCodeFormatter::E_EXPORT_DIGITS`.
pub const E_EXPORT_DIGITS: usize = 5;

/// `GCodeFormatter::pow_10`.
const POW_10: [f64; 10] = [
    1.,
    10.,
    100.,
    1000.,
    10000.,
    100000.,
    1000000.,
    10000000.,
    100000000.,
    1000000000.,
];
/// `GCodeFormatter::pow_10_inv`.
// The leading `1. / 1.` is upstream's, kept so the table reads as the literal
// reciprocal of `POW_10`.
#[allow(clippy::eq_op)]
const POW_10_INV: [f64; 10] = [
    1. / 1.,
    1. / 10.,
    1. / 100.,
    1. / 1000.,
    1. / 10000.,
    1. / 100000.,
    1. / 1000000.,
    1. / 10000000.,
    1. / 100000000.,
    1. / 1000000000.,
];

/// `GCodeFormatter::quantize(v, ndigits)`.
#[inline]
pub fn quantize(v: f64, ndigits: usize) -> f64 {
    (v * POW_10[ndigits]).round() * POW_10_INV[ndigits]
}

/// `GCodeFormatter::quantize_xyzf(v)`.
#[inline]
pub fn quantize_xyzf(v: f64) -> f64 {
    quantize(v, XYZF_EXPORT_DIGITS)
}

/// `GCodeFormatter::quantize_e(v)`.
#[inline]
pub fn quantize_e(v: f64) -> f64 {
    quantize(v, E_EXPORT_DIGITS)
}

/// `class GCodeFormatter`: the fixed-point number formatter every motion command
/// is built with.
///
/// Upstream writes into a 256 byte stack buffer through a `char*`; here the
/// buffer is a `Vec<u8>` and the write cursor is an index, but the pointer
/// arithmetic of [`Self::emit_axis`] is transcribed step for step because its
/// output has two visible quirks that are part of the G-code contract:
///
/// * values with no integer part lose their leading zero - `0.5` is emitted as
///   `.5`, not `0.5` (this is why real PrusaSlicer/OrcaSlicer G-code contains
///   `E.03248`);
/// * trailing fractional zeros are trimmed, and a value that trims away to
///   nothing is emitted as a bare `0`.
#[derive(Debug, Clone)]
pub struct GCodeFormatter {
    buf: Vec<u8>,
}

impl Default for GCodeFormatter {
    fn default() -> Self {
        Self::new()
    }
}

impl GCodeFormatter {
    /// `GCodeFormatter::GCodeFormatter()`.
    pub fn new() -> Self {
        Self {
            buf: Vec::with_capacity(64),
        }
    }

    /// `GCodeG1Formatter::GCodeG1Formatter()`.
    pub fn g1() -> Self {
        Self { buf: b"G1".to_vec() }
    }

    /// `GCodeG2G3Formatter::GCodeG2G3Formatter(is_ccw)`.
    pub fn g2g3(is_ccw: bool) -> Self {
        Self {
            buf: if is_ccw { b"G3".to_vec() } else { b"G2".to_vec() },
        }
    }

    /// `GCodeFormatter::emit_axis(axis, v, digits)`.
    ///
    /// Literal transcription of the upstream in-place buffer edit. Preserved
    /// quirks, pinned by [`tests::emit_axis_matches_upstream_formatting`]:
    /// the leading zero of a value below 1 is dropped, trailing fractional
    /// zeros are trimmed, and an all-zero result collapses to `0`.
    pub fn emit_axis(&mut self, axis: char, v: f64, digits: usize) {
        debug_assert!(digits <= 9);
        self.buf.push(b' ');
        self.buf.push(axis as u8);

        let base = self.buf.len();
        let v_int = (v * POW_10[digits]).round() as i64;
        self.buf.extend_from_slice(v_int.to_string().as_bytes());
        let mut ptr = self.buf.len();
        let written_digits = (ptr - base) - usize::from(v_int < 0);

        if written_digits < digits {
            // Number is smaller than 10^digits, so that we will pad it with zeros.
            let remaining = digits - written_digits;
            self.buf.resize(ptr + remaining, 0);
            // Move all newly inserted chars by `remaining` to allocate space for
            // padding with zeros.
            for i in (0..written_digits).rev() {
                self.buf[ptr - written_digits + remaining + i] = self.buf[ptr - written_digits + i];
            }
            for i in 0..remaining {
                self.buf[ptr - written_digits + i] = b'0';
            }
            ptr += remaining;
        }

        // Move all newly inserted chars by one to allocate space for a decimal point.
        if self.buf.len() < ptr + 1 {
            self.buf.resize(ptr + 1, 0);
        }
        for i in (0..digits).rev() {
            self.buf[ptr - digits + 1 + i] = self.buf[ptr - digits + i];
        }
        self.buf[ptr - digits] = b'.';

        for _ in 0..digits {
            if self.buf[ptr] != b'0' {
                break;
            }
            ptr -= 1;
        }
        if self.buf[ptr] == b'.' {
            ptr -= 1;
        }
        if ptr + 1 == base || self.buf[ptr] == b'-' {
            ptr += 1;
            self.buf[ptr] = b'0';
        }
        ptr += 1;
        self.buf.truncate(ptr);
    }

    /// `GCodeFormatter::emit_xy(point)`.
    pub fn emit_xy(&mut self, point: Vec2d) {
        self.emit_axis('X', point.x, XYZF_EXPORT_DIGITS);
        self.emit_axis('Y', point.y, XYZF_EXPORT_DIGITS);
    }

    /// `GCodeFormatter::emit_xyz(point)`.
    pub fn emit_xyz(&mut self, point: Vec3d) {
        self.emit_axis('X', point.x, XYZF_EXPORT_DIGITS);
        self.emit_axis('Y', point.y, XYZF_EXPORT_DIGITS);
        self.emit_z(point.z);
    }

    /// `GCodeFormatter::emit_z(z)`.
    pub fn emit_z(&mut self, z: f64) {
        self.emit_axis('Z', z, XYZF_EXPORT_DIGITS);
    }

    /// `GCodeFormatter::emit_e(v)`.
    pub fn emit_e(&mut self, v: f64) {
        self.emit_axis('E', v, E_EXPORT_DIGITS);
    }

    /// `GCodeFormatter::emit_f(speed)`.
    pub fn emit_f(&mut self, speed: f64) {
        self.emit_axis('F', speed, XYZF_EXPORT_DIGITS);
    }

    /// `GCodeFormatter::emit_ij(point)`.
    pub fn emit_ij(&mut self, point: Vec2d) {
        self.emit_axis('I', point.x, XYZF_EXPORT_DIGITS);
        self.emit_axis('J', point.y, XYZF_EXPORT_DIGITS);
    }

    /// `GCodeFormatter::emit_string(s)`.
    pub fn emit_string(&mut self, s: &str) {
        self.buf.extend_from_slice(s.as_bytes());
    }

    /// `GCodeFormatter::emit_comment(allow_comments, comment)`.
    pub fn emit_comment(&mut self, allow_comments: bool, comment: &str) {
        if allow_comments && !comment.is_empty() {
            self.buf.extend_from_slice(b" ; ");
            self.emit_string(comment);
        }
    }

    /// `GCodeFormatter::string()`: terminate the line and take the buffer.
    pub fn string(mut self) -> String {
        self.buf.push(b'\n');
        String::from_utf8(self.buf).expect("G-code formatter emitted non-UTF-8")
    }
}

// ---------------------------------------------------------------------------
// GCodeWriter
// ---------------------------------------------------------------------------

/// `class GCodeWriter`.
#[derive(Debug, Clone)]
pub struct GCodeWriter {
    /// `GCodeWriter::config`.
    pub config: GCodeConfig,
    /// `GCodeWriter::full_gcode_comment` (GCodeWriter.cpp:19).
    ///
    /// A mutable `static` upstream, initialised `true` and overwritten from
    /// `gcode_comments` at the top of `GCode::do_export` (GCode.cpp:1805). It is
    /// per writer here, set by the exporter at the same point. That is the same
    /// value for every line a given export writes -- which is all upstream's
    /// static ever achieves -- without a process-wide global that two exports on
    /// two threads (every `cargo test` run) would race on. It used to be exactly
    /// such an atomic, left at `true` and never written, so every export carried
    /// upstream's debug comments whatever `gcode_comments` said: 307 `; travel` /
    /// `; move to` comments on the M1-P1 cube against OrcaSlicer's 11.
    pub full_gcode_comment: bool,
    /// `GCodeWriter::multiple_extruders`.
    pub multiple_extruders: bool,

    /// `GCodeWriter::m_filament_extruders`, sorted by filament id.
    filament_extruders: Vec<Extruder>,
    /// The `static` share-E vectors of `Extruder`; see [`SharedFilamentState`].
    shared: SharedFilamentState,
    /// `GCodeWriter::m_single_extruder_multi_material`.
    single_extruder_multi_material: bool,
    /// `GCodeWriter::m_curr_filament_extruder`: for each physical extruder, the
    /// index into `filament_extruders` of the filament currently loaded in it.
    curr_filament_extruder: Vec<Option<usize>>,
    /// `GCodeWriter::m_curr_extruder_id` (-1 becomes `None`).
    curr_extruder_id: Option<usize>,

    last_acceleration: u32,
    last_travel_acceleration: u32,
    max_travel_acceleration: u32,
    max_acceleration: u32,
    max_jerk_x: f64,
    max_jerk_y: f64,
    last_jerk: f64,
    max_jerk_z: f64,
    max_jerk_e: f64,
    max_junction_deviation: f64,

    last_bed_temperature: i32,
    last_bed_temperature_reached: bool,
    lifted: f64,
    to_lift: f64,
    to_lift_type: LiftType,
    pos: Vec3d,
    /// `GCodeWriter::m_is_current_pos_clear`.
    is_current_pos_clear: bool,
    x_offset: f64,
    y_offset: f64,
    /// `GCodeWriter::m_resolution`: "Orca: slicing resolution in mm", set from
    /// `PrintConfig::resolution` by [`GCodeWriter::apply_print_config`]. Only
    /// [`GCodeWriter::_spiral_travel_to_z`] reads it. Upstream's member
    /// initialiser is `0.01`, which is *not* the `resolution` option's default
    /// (`0.0125`); a writer that never sees a print config keeps the 0.01.
    resolution: f64,

    gcode_label_objects_start: String,
    gcode_label_objects_end: String,

    is_bbl_printers: bool,
    current_speed: f64,
    is_first_layer: bool,
}

impl Default for GCodeWriter {
    fn default() -> Self {
        Self::new()
    }
}

impl GCodeWriter {
    /// `GCodeWriter::GCodeWriter()`.
    pub fn new() -> Self {
        Self {
            config: GCodeConfig::defaults(),
            full_gcode_comment: true,
            multiple_extruders: false,
            filament_extruders: Vec::new(),
            shared: SharedFilamentState::new(),
            single_extruder_multi_material: false,
            curr_filament_extruder: vec![None; MAXIMUM_EXTRUDER_NUMBER],
            curr_extruder_id: None,
            last_acceleration: 0,
            last_travel_acceleration: 0,
            max_travel_acceleration: 0,
            max_acceleration: 0,
            max_jerk_x: 0.,
            max_jerk_y: 0.,
            last_jerk: 0.,
            max_jerk_z: 0.,
            max_jerk_e: 0.,
            max_junction_deviation: 0.,
            last_bed_temperature: 0,
            last_bed_temperature_reached: true,
            lifted: 0.,
            to_lift: 0.,
            to_lift_type: LiftType::NormalLift,
            pos: Vec3d::zero(),
            is_current_pos_clear: false,
            x_offset: 0.,
            y_offset: 0.,
            resolution: 0.01,
            gcode_label_objects_start: String::new(),
            gcode_label_objects_end: String::new(),
            is_bbl_printers: false,
            current_speed: 3600.,
            is_first_layer: true,
        }
    }

    // -- extruder accessors ------------------------------------------------

    /// `GCodeWriter::filament(extruder_id)`.
    #[inline]
    pub fn filament_at(&self, extruder_id: usize) -> Option<&Extruder> {
        debug_assert!(extruder_id < self.curr_filament_extruder.len());
        self.curr_filament_extruder[extruder_id].map(|i| &self.filament_extruders[i])
    }

    /// `GCodeWriter::filament()`.
    #[inline]
    pub fn filament(&self) -> Option<&Extruder> {
        self.curr_extruder_id.and_then(|e| self.filament_at(e))
    }

    /// `GCodeWriter::filament()` (non-const).
    #[inline]
    fn filament_mut(&mut self) -> Option<(&mut Extruder, &mut SharedFilamentState)> {
        let idx = self
            .curr_extruder_id
            .and_then(|e| self.curr_filament_extruder[e])?;
        Some((&mut self.filament_extruders[idx], &mut self.shared))
    }

    /// `Extruder::E()` of the current filament, or 0 when there is none.
    #[inline]
    pub fn filament_e(&self) -> f64 {
        self.filament().map(|f| f.e(&self.shared)).unwrap_or(0.)
    }

    /// The shared single-extruder-multi-material E state.
    #[inline]
    pub fn shared_state(&self) -> &SharedFilamentState {
        &self.shared
    }

    /// `GCodeWriter::extruders()`.
    #[inline]
    pub fn extruders(&self) -> &[Extruder] {
        &self.filament_extruders
    }

    /// `GCodeWriter::extruder_ids()`.
    pub fn extruder_ids(&self) -> Vec<u32> {
        self.filament_extruders.iter().map(|e| e.id()).collect()
    }

    /// `GCodeWriter::get_position()`.
    #[inline]
    pub fn get_position(&self) -> Vec3d {
        self.pos
    }

    /// `GCodeWriter::set_position(in)`.
    #[inline]
    pub fn set_position(&mut self, p: Vec3d) {
        self.pos = p;
    }

    /// `GCodeWriter::get_zhop()`.
    #[inline]
    pub fn get_zhop(&self) -> f64 {
        self.lifted
    }

    /// `GCodeWriter::set_xy_offset(x, y)`.
    #[inline]
    pub fn set_xy_offset(&mut self, x: f64, y: f64) {
        self.x_offset = x;
        self.y_offset = y;
    }

    /// `GCodeWriter::get_xy_offset()`.
    #[inline]
    pub fn get_xy_offset(&self) -> Vec2d {
        Vec2d::new(self.x_offset, self.y_offset)
    }

    /// `GCodeWriter::set_current_position_clear(clear)`.
    #[inline]
    pub fn set_current_position_clear(&mut self, clear: bool) {
        self.is_current_pos_clear = clear;
    }

    /// `GCodeWriter::is_current_position_clear()`.
    #[inline]
    pub fn is_current_position_clear(&self) -> bool {
        self.is_current_pos_clear
    }

    /// `GCodeWriter::set_is_bbl_machine(bval)`.
    #[inline]
    pub fn set_is_bbl_machine(&mut self, v: bool) {
        self.is_bbl_printers = v;
    }

    /// `GCodeWriter::is_bbl_printers()`.
    #[inline]
    pub fn is_bbl_printers(&self) -> bool {
        self.is_bbl_printers
    }

    /// `GCodeWriter::set_is_first_layer(bval)`.
    #[inline]
    pub fn set_is_first_layer(&mut self, v: bool) {
        self.is_first_layer = v;
    }

    /// `GCodeWriter::get_gcode_flavor()`.
    #[inline]
    pub fn gcode_flavor(&self) -> GCodeFlavor {
        self.config.gcode_flavor()
    }

    /// `GCodeWriter::get_current_speed()`, in mm/minute.
    #[inline]
    pub fn get_current_speed(&self) -> f64 {
        self.current_speed
    }

    // -- configuration -----------------------------------------------------

    /// `GCodeWriter::apply_print_config(print_config)`.
    pub fn apply_print_config(&mut self, print_config: &PrintConfig) {
        let _ = self.config.apply(&**print_config, true);
        self.single_extruder_multi_material = print_config.single_extruder_multi_material();
        let flavor = print_config.gcode_flavor();
        let use_mach_limits = matches!(
            flavor,
            GCodeFlavor::MarlinLegacy
                | GCodeFlavor::MarlinFirmware
                | GCodeFlavor::Klipper
                | GCodeFlavor::RepRapFirmware
        );
        // `std::lrint` rounds half to even; `f64::round_ties_even` is the exact
        // match for the default rounding mode.
        self.max_acceleration = if use_mach_limits {
            front(print_config.machine_max_acceleration_extruding()).round_ties_even() as u32
        } else {
            0
        };
        self.max_travel_acceleration = if use_mach_limits && supports_separate_travel_acceleration(flavor) {
            front(print_config.machine_max_acceleration_travel()).round() as u32
        } else {
            0
        };
        if use_mach_limits {
            self.max_jerk_x = front(print_config.machine_max_jerk_x()).round_ties_even();
            self.max_jerk_y = front(print_config.machine_max_jerk_y()).round_ties_even();
            self.max_junction_deviation = front(print_config.machine_max_junction_deviation());
        }
        self.max_jerk_z = front(print_config.machine_max_jerk_z());
        self.max_jerk_e = front(print_config.machine_max_jerk_e());
        self.resolution = print_config.resolution();
    }

    /// `GCodeWriter::set_extruders(extruder_ids)`.
    pub fn set_extruders(&mut self, mut extruder_ids: Vec<u32>) {
        extruder_ids.sort_unstable();
        self.filament_extruders.clear();
        // ORCA: Reset current extruder ID and clear pointers to prevent dangling
        // pointers when extruders are recreated. (The port holds indices, not
        // pointers, so this is a stale-index reset rather than a use-after-free
        // fix - but it is still observable: a second `set_extruders` left
        // `need_toolchange` answering against the old table.)
        self.curr_extruder_id = None;
        self.curr_filament_extruder.iter_mut().for_each(|e| *e = None);
        self.filament_extruders.reserve(extruder_ids.len());
        let share = self.config.single_extruder_multi_material();
        for &id in &extruder_ids {
            let e = Extruder::new(id, &self.config, share);
            self.filament_extruders.push(e);
        }
        if share {
            // `Extruder::reset()` zeroes the shared vectors once per construction.
            self.shared = SharedFilamentState::new();
        }
        // We enable support for multiple extruders if any extruder greater than 0
        // is used (even if the print only uses that one), since we need to output
        // Tx commands. The first extruder has index 0.
        self.multiple_extruders = extruder_ids.iter().copied().max().unwrap_or(0) > 0;
    }

    // -- preamble / postamble ---------------------------------------------

    /// `GCodeWriter::preamble()`.
    pub fn preamble(&mut self) -> String {
        let mut gcode = String::new();
        let flavor = self.config.gcode_flavor();
        if flavor != GCodeFlavor::MakerWare {
            gcode.push_str("G90\n");
            gcode.push_str("G21\n");
        }
        if matches!(
            flavor,
            GCodeFlavor::RepRapSprinter
                | GCodeFlavor::RepRapFirmware
                | GCodeFlavor::MarlinLegacy
                | GCodeFlavor::MarlinFirmware
                | GCodeFlavor::Teacup
                | GCodeFlavor::Repetier
                | GCodeFlavor::Smoothie
                | GCodeFlavor::Klipper
        ) {
            if self.config.use_relative_e_distances() {
                gcode.push_str("M83 ; use relative distances for extrusion\n");
            } else {
                gcode.push_str("M82 ; use absolute distances for extrusion\n");
            }
            gcode.push_str(&self.reset_e(true));
        }
        gcode
    }

    /// `GCodeWriter::postamble()`.
    pub fn postamble(&self) -> String {
        if self.config.gcode_flavor() == GCodeFlavor::Machinekit {
            "M2 ; end of program\n".to_string()
        } else {
            String::new()
        }
    }

    // -- temperature -------------------------------------------------------

    /// `GCodeWriter::set_temperature(temperature, flavor, wait, tool, comment)`
    /// (the static overload).
    pub fn set_temperature_flavor(
        temperature: u32,
        flavor: GCodeFlavor,
        wait: bool,
        tool: i32,
        comment: &str,
    ) -> String {
        if wait && matches!(flavor, GCodeFlavor::MakerWare | GCodeFlavor::Sailfish) {
            return String::new();
        }

        let mut comment = comment.to_string();
        let code = if wait && flavor != GCodeFlavor::Teacup && flavor != GCodeFlavor::RepRapFirmware {
            if comment.is_empty() {
                comment = "set nozzle temperature and wait for it to be reached".to_string();
            }
            "M109"
        } else {
            // M104 is deprecated on RepRapFirmware
            let code = if flavor == GCodeFlavor::RepRapFirmware {
                "G10"
            } else {
                "M104"
            };
            if comment.is_empty() {
                comment = "set nozzle temperature".to_string();
            }
            code
        };

        let mut gcode = String::new();
        gcode.push_str(code);
        gcode.push(' ');
        if matches!(flavor, GCodeFlavor::Mach3 | GCodeFlavor::Machinekit) {
            gcode.push('P');
        } else {
            gcode.push('S');
        }
        gcode.push_str(&temperature.to_string());
        if tool != -1 {
            if flavor == GCodeFlavor::RepRapFirmware {
                gcode.push_str(&format!(" P{tool}"));
            } else {
                gcode.push_str(&format!(" T{tool}"));
            }
        }
        gcode.push_str(&format!(" ; {comment}\n"));

        if (flavor == GCodeFlavor::Teacup || flavor == GCodeFlavor::RepRapFirmware) && wait {
            gcode.push_str("M116 ; wait for temperature to be reached\n");
        }
        gcode
    }

    /// `GCodeWriter::set_temperature(temperature, wait, tool)`.
    pub fn set_temperature(&self, temperature: u32, wait: bool, tool: i32) -> String {
        // set tool to -1 to make sure we won't emit a T parameter for a single
        // extruder or a SEMM machine
        let tool = if !self.multiple_extruders || self.single_extruder_multi_material {
            -1
        } else {
            tool
        };
        Self::set_temperature_flavor(temperature, self.config.gcode_flavor(), wait, tool, "")
    }

    /// `GCodeWriter::set_bed_temperature(temperature, wait)`.
    pub fn set_bed_temperature(&mut self, temperature: i32, wait: bool) -> String {
        if temperature == self.last_bed_temperature && (!wait || self.last_bed_temperature_reached) {
            return String::new();
        }
        self.last_bed_temperature = temperature;
        self.last_bed_temperature_reached = wait;

        let (code, comment) = if wait {
            ("M190", "set bed temperature and wait for it to be reached")
        } else {
            ("M140", "set bed temperature")
        };
        format!("{code} S{temperature} ; {comment}\n")
    }

    /// `GCodeWriter::set_chamber_temperature(temperature, wait)`.
    pub fn set_chamber_temperature(&self, temperature: i32, wait: bool) -> String {
        let mut gcode = String::new();
        if wait {
            // Orca: should we let the M191 command turn on the auxiliary fan?
            if self.config.auxiliary_fan() {
                gcode.push_str("M106 P2 S255 \n");
            }
            gcode.push_str(&format!(
                "M191 S{temperature} ;set chamber_temperature and wait for it to be reached\n"
            ));
            if self.config.auxiliary_fan() {
                gcode.push_str("M106 P2 S0 \n");
            }
        } else {
            gcode.push_str(&format!("M141 S{temperature};set chamber_temperature\n"));
        }
        gcode
    }

    // -- acceleration / jerk ----------------------------------------------

    /// `GCodeWriter::set_print_acceleration(acceleration)`.
    pub fn set_print_acceleration(&mut self, acceleration: u32) -> String {
        self.set_acceleration_internal(Acceleration::Print, acceleration)
    }

    /// `GCodeWriter::set_travel_acceleration(acceleration)`.
    pub fn set_travel_acceleration(&mut self, acceleration: u32) -> String {
        self.set_acceleration_internal(Acceleration::Travel, acceleration)
    }

    /// `GCodeWriter::set_acceleration_internal(type, acceleration)`.
    fn set_acceleration_internal(&mut self, type_: Acceleration, acceleration: u32) -> String {
        // Clamp the acceleration to the allowed maximum.
        let mut acceleration = acceleration;
        if type_ == Acceleration::Print && self.max_acceleration > 0 && acceleration > self.max_acceleration {
            acceleration = self.max_acceleration;
        }
        if type_ == Acceleration::Travel
            && self.max_travel_acceleration > 0
            && acceleration > self.max_travel_acceleration
        {
            acceleration = self.max_travel_acceleration;
        }

        // Are we setting travel acceleration for a flavour that supports separate
        // travel and print acceleration?
        let separate_travel = type_ == Acceleration::Travel
            && supports_separate_travel_acceleration(self.config.gcode_flavor());

        let last_value = if separate_travel {
            self.last_travel_acceleration
        } else {
            self.last_acceleration
        };
        if acceleration == 0 || acceleration == last_value {
            return String::new();
        }
        if separate_travel {
            self.last_travel_acceleration = acceleration;
        } else {
            self.last_acceleration = acceleration;
        }

        let mut gcode = String::new();
        match self.config.gcode_flavor() {
            GCodeFlavor::Repetier => {
                gcode.push_str(if separate_travel { "M202 X" } else { "M201 X" });
                gcode.push_str(&acceleration.to_string());
                gcode.push_str(&format!(" Y{acceleration}"));
            }
            GCodeFlavor::RepRapFirmware | GCodeFlavor::MarlinFirmware => {
                gcode.push_str(if separate_travel { "M204 T" } else { "M204 P" });
                gcode.push_str(&acceleration.to_string());
            }
            GCodeFlavor::Klipper => {
                gcode.push_str(&format!("SET_VELOCITY_LIMIT ACCEL={acceleration}"));
                if self.config.accel_to_decel_enable() {
                    let v = f64::from(acceleration) * self.config.accel_to_decel_factor() / 100.;
                    gcode.push_str(&format!(" ACCEL_TO_DECEL={}", ostream_double(v)));
                    if self.full_gcode_comment {
                        gcode.push_str(" ; adjust ACCEL_TO_DECEL");
                    }
                }
            }
            _ => {
                gcode.push_str(&format!("M204 S{acceleration}"));
            }
        }
        if self.full_gcode_comment {
            gcode.push_str(" ; adjust acceleration");
        }
        gcode.push('\n');
        gcode
    }

    /// `GCodeWriter::set_jerk_xy(jerk)`.
    pub fn set_jerk_xy(&mut self, jerk: f64) -> String {
        // `is_approx(jerk, m_last_jerk)` uses EPSILON = 1e-4.
        if jerk < 0.01 || is_approx_f64(jerk, self.last_jerk, EPSILON) {
            return String::new();
        }
        self.last_jerk = jerk;

        let mut gcode = String::new();
        if self.config.gcode_flavor() == GCodeFlavor::Klipper {
            let mut jerk = jerk;
            if self.max_jerk_x > 0. && jerk > self.max_jerk_x {
                jerk = self.max_jerk_x;
            }
            if self.max_jerk_y > 0. && jerk > self.max_jerk_y {
                jerk = self.max_jerk_y;
            }
            gcode.push_str(&format!(
                "SET_VELOCITY_LIMIT SQUARE_CORNER_VELOCITY={}",
                ostream_double(jerk)
            ));
        } else {
            let mut jerk_x = jerk;
            let mut jerk_y = jerk;
            if self.max_jerk_x > 0. && jerk > self.max_jerk_x {
                jerk_x = self.max_jerk_x;
            }
            if self.max_jerk_y > 0. && jerk > self.max_jerk_y {
                jerk_y = self.max_jerk_y;
            }
            gcode.push_str(&format!(
                "M205 X{} Y{}",
                ostream_double(jerk_x),
                ostream_double(jerk_y)
            ));
        }

        if self.is_bbl_printers {
            // `std::setprecision(2)` with the stream still in the default
            // (non-fixed) float format: two *significant* digits.
            gcode.push_str(&format!(
                " Z{} E{}",
                ostream_double_prec(self.max_jerk_z, 2),
                ostream_double_prec(self.max_jerk_e, 2)
            ));
        }
        if self.full_gcode_comment {
            gcode.push_str(" ; adjust jerk");
        }
        gcode.push('\n');
        gcode
    }

    /// `GCodeWriter::set_accel_and_jerk(acceleration, jerk)`. Klipper only.
    pub fn set_accel_and_jerk(
        &mut self,
        acceleration: u32,
        jerk: f64,
    ) -> Result<String, crate::libslic3r::SlicingError> {
        if self.config.gcode_flavor() != GCodeFlavor::Klipper {
            return Err(crate::libslic3r::SlicingError::runtime(
                "set_accel_and_jerk() is only supported by Klipper",
            ));
        }
        let mut acceleration = acceleration;
        if self.max_acceleration > 0 && acceleration > self.max_acceleration {
            acceleration = self.max_acceleration;
        }

        let mut is_empty = true;
        let mut gcode = String::from("SET_VELOCITY_LIMIT");
        if acceleration != 0 && acceleration != self.last_acceleration {
            gcode.push_str(&format!(" ACCEL={acceleration}"));
            if self.config.accel_to_decel_enable() {
                let v = f64::from(acceleration) * self.config.accel_to_decel_factor() / 100.;
                gcode.push_str(&format!(" ACCEL_TO_DECEL={}", ostream_double(v)));
            }
            self.last_acceleration = acceleration;
            is_empty = false;
        }
        let mut jerk = jerk;
        if self.max_jerk_x > 0. && jerk > self.max_jerk_x {
            jerk = self.max_jerk_x;
        }
        if self.max_jerk_y > 0. && jerk > self.max_jerk_y {
            jerk = self.max_jerk_y;
        }
        if jerk > 0.01 && !is_approx_f64(jerk, self.last_jerk, EPSILON) {
            gcode.push_str(&format!(" SQUARE_CORNER_VELOCITY={}", ostream_double(jerk)));
            self.last_jerk = jerk;
            is_empty = false;
        }
        if is_empty {
            return Ok(String::new());
        }
        if self.full_gcode_comment {
            gcode.push_str(" ; adjust VELOCITY_LIMIT(accel/jerk)");
        }
        gcode.push('\n');
        Ok(gcode)
    }

    /// `GCodeWriter::set_junction_deviation(junction_deviation)`.
    pub fn set_junction_deviation(&self, junction_deviation: f64) -> String {
        let mut gcode = String::new();
        if self.config.gcode_flavor() == GCodeFlavor::MarlinFirmware
            && junction_deviation > 0.
            && self.max_junction_deviation > 0.
        {
            let v = if junction_deviation <= self.max_junction_deviation {
                junction_deviation
            } else {
                self.max_junction_deviation
            };
            gcode.push_str(&format!("M205 J{v:.3}"));
            if self.full_gcode_comment {
                gcode.push_str(" ; Junction Deviation");
            }
            gcode.push('\n');
        }
        gcode
    }

    /// `GCodeWriter::set_pressure_advance(pa)`.
    pub fn set_pressure_advance(&self, pa: f64) -> String {
        if pa < 0. {
            return String::new();
        }
        let pa_s = ostream_double_prec(pa, 4);
        if self.is_bbl_printers {
            // SoftFever: set L1000 to use the linear model.
            format!("M900 K{pa_s} L1000 M10 ; Override pressure advance value\n")
        } else {
            match self.config.gcode_flavor() {
                GCodeFlavor::Klipper => {
                    format!("SET_PRESSURE_ADVANCE ADVANCE={pa_s}; Override pressure advance value\n")
                }
                GCodeFlavor::RepRapFirmware => {
                    format!("M572 D0 S{pa_s}; Override pressure advance value\n")
                }
                _ => format!("M900 K{pa_s}; Override pressure advance value\n"),
            }
        }
    }

    /// `GCodeWriter::set_input_shaping(axis, damp, freq, type)`.
    pub fn set_input_shaping(
        &self,
        axis: char,
        damp: f32,
        freq: f32,
        type_: &str,
    ) -> Result<String, crate::libslic3r::SlicingError> {
        use crate::libslic3r::SlicingError;
        if self.config.gcode_flavor() == GCodeFlavor::MarlinLegacy {
            return Err(SlicingError::runtime(
                "Input shaping is not supported by Marlin < 2.1.2.\nCheck your firmware version and update your G-code flavor to \u{b4}Marlin 2\u{b4}",
            ));
        }
        if freq < 0.0 || !(0.0..=1.0).contains(&damp) || !matches!(axis, 'X' | 'Y' | 'Z' | 'A') {
            return Err(SlicingError::runtime(format!(
                "Invalid input shaping parameters: freq={}, damp={}",
                to_string_f32(freq),
                to_string_f32(damp)
            )));
        }
        let mut gcode = String::new();
        match self.config.gcode_flavor() {
            GCodeFlavor::Klipper => {
                gcode.push_str("SET_INPUT_SHAPER");
                if !type_.is_empty() && type_ != "Default" {
                    gcode.push_str(&format!(" SHAPER_TYPE={type_}"));
                }
                if axis != 'A' {
                    if freq > 0.0 {
                        gcode.push_str(&format!(" SHAPER_FREQ_{axis}={freq:.2}"));
                    }
                    if damp > 0.0 {
                        gcode.push_str(&format!(" DAMPING_RATIO_{axis}={damp:.3}"));
                    }
                } else {
                    if freq > 0.0 {
                        gcode.push_str(&format!(" SHAPER_FREQ_X={freq:.2} SHAPER_FREQ_Y={freq:.2}"));
                    }
                    if damp > 0.0 {
                        gcode.push_str(&format!(" DAMPING_RATIO_X={damp:.3} DAMPING_RATIO_Y={damp:.3}"));
                    }
                }
            }
            GCodeFlavor::RepRapFirmware => {
                gcode.push_str("M593");
                if !type_.is_empty() && type_ != "Default" && type_ != "DAA" {
                    gcode.push_str(&format!(" P\"{type_}\""));
                }
                if freq > 0.0 {
                    gcode.push_str(&format!(" F{freq:.2}"));
                }
                if damp > 0.0 {
                    gcode.push_str(&format!(" S{damp:.3}"));
                }
            }
            GCodeFlavor::MarlinFirmware => {
                gcode.push_str("M593");
                if axis != 'A' {
                    gcode.push_str(&format!(" {axis}"));
                }
                if freq > 0.0 {
                    gcode.push_str(&format!(" F{freq:.2}"));
                }
                if damp > 0.0 {
                    gcode.push_str(&format!(" D{damp:.3}"));
                }
            }
            _ => {
                return Err(SlicingError::runtime(
                    "Input shaping is only supported by Klipper, RepRapFirmware and Marlin 2",
                ))
            }
        }
        if self.full_gcode_comment {
            gcode.push_str(" ; Override input shaping");
        }
        gcode.push('\n');
        Ok(gcode)
    }

    // -- extruder axis -----------------------------------------------------

    /// `GCodeWriter::reset_e(force)`.
    pub fn reset_e(&mut self, force: bool) -> String {
        if matches!(
            self.config.gcode_flavor(),
            GCodeFlavor::Mach3 | GCodeFlavor::MakerWare | GCodeFlavor::Sailfish
        ) {
            return String::new();
        }

        if let Some((ext, shared)) = self.filament_mut() {
            // `is_zero(E())` uses EPSILON.
            if ext.e(shared).abs() < EPSILON && !force {
                return String::new();
            }
            ext.reset_e(shared);
        }

        if !self.config.use_relative_e_distances() {
            let mut gcode = String::from("G92 E0");
            if self.full_gcode_comment {
                gcode.push_str(" ; reset extrusion distance");
            }
            gcode.push('\n');
            gcode
        } else {
            String::new()
        }
    }

    /// `GCodeWriter::enable_power_loss_recovery(mode)` (GCodeWriter.cpp:451-471,
    /// new in `7c91459c3` / `5c547ea4a`).
    ///
    /// `PrinterConfiguration` means "do not touch it", so it writes nothing, and
    /// so does any flavour that is neither a BBL machine nor Marlin firmware -
    /// the option is silently inert on, say, Klipper.
    pub fn enable_power_loss_recovery(&self, mode: PowerLossRecoveryMode) -> String {
        if mode == PowerLossRecoveryMode::PrinterConfiguration {
            return String::new();
        }

        let enable = mode == PowerLossRecoveryMode::Enable;

        let mut gcode = if self.is_bbl_printers {
            format!("M1003 S{}", if enable { "1" } else { "0" })
        } else if self.config.gcode_flavor() == GCodeFlavor::MarlinFirmware {
            format!("M413 S{}", if enable { "1" } else { "0" })
        } else {
            return String::new();
        };
        if self.full_gcode_comment {
            gcode.push_str(" ; set Power-loss Recovery");
        }
        gcode.push('\n');
        gcode
    }

    /// `GCodeWriter::update_progress(num, tot, allow_100)`.
    pub fn update_progress(&self, num: u32, tot: u32, allow_100: bool) -> String {
        if !matches!(
            self.config.gcode_flavor(),
            GCodeFlavor::MakerWare | GCodeFlavor::Sailfish
        ) {
            return String::new();
        }
        if self.config.disable_m73() {
            return String::new();
        }
        let mut percent = (100.0 * f64::from(num) / f64::from(tot) + 0.5).floor() as u32;
        if !allow_100 {
            percent = percent.min(99);
        }
        let mut gcode = format!("M73 P{percent}");
        if self.full_gcode_comment {
            gcode.push_str(" ; update progress");
        }
        gcode.push('\n');
        gcode
    }

    // -- tool changes ------------------------------------------------------

    /// `GCodeWriter::toolchange_prefix()`.
    pub fn toolchange_prefix(&self) -> String {
        if self.config.manual_filament_change() {
            // `GCodeProcessor::reserved_tag(ETags::Manual_Tool_Change)`: the static
            // accessor upstream reads the non-BBL table.
            format!(";{}T", RESERVED_TAGS_COMPATIBLE[ETags::ManualToolChange as usize])
        } else {
            match self.config.gcode_flavor() {
                GCodeFlavor::MakerWare => "M135 T".to_string(),
                GCodeFlavor::Sailfish => "M108 T".to_string(),
                _ => "T".to_string(),
            }
        }
    }

    /// `lower_bound_by_predicate` over `m_filament_extruders` on the filament id.
    fn find_filament(&self, filament_id: u32) -> Option<usize> {
        let idx = self.filament_extruders.partition_point(|e| e.id() < filament_id);
        (idx < self.filament_extruders.len() && self.filament_extruders[idx].id() == filament_id)
            .then_some(idx)
    }

    /// `GCodeWriter::toolchange(filament_id)`.
    pub fn toolchange(&mut self, filament_id: u32) -> String {
        let idx = match self.find_filament(filament_id) {
            Some(i) => i,
            None => {
                debug_assert!(false, "toolchange() to an unknown filament id");
                return String::new();
            }
        };
        let extruder_id = self.filament_extruders[idx].extruder_id() as usize;
        self.curr_extruder_id = Some(extruder_id);
        self.curr_filament_extruder[extruder_id] = Some(idx);

        let mut gcode = String::new();
        if self.multiple_extruders || (self.config.filament_diameter().len() > 1 && !self.is_bbl_printers()) {
            if self.is_bbl_printers {
                gcode.push_str(&format!("M1020 S{filament_id}"));
            } else {
                gcode.push_str(&format!("{}{filament_id}", self.toolchange_prefix()));
            }
            if self.full_gcode_comment {
                gcode.push_str(" ; change extruder");
            }
            gcode.push('\n');
            let reset = self.reset_e(true);
            gcode.push_str(&reset);
        }
        gcode
    }

    /// `GCodeWriter::set_extruder(filament_id)`.
    pub fn set_extruder(&mut self, filament_id: u32) -> String {
        if self.need_toolchange(filament_id) {
            self.toolchange(filament_id)
        } else {
            String::new()
        }
    }

    /// `GCodeWriter::init_extruder(filament_id)`.
    pub fn init_extruder(&mut self, filament_id: u32) {
        if self.curr_extruder_id.is_none() {
            if let Some(idx) = self.find_filament(filament_id) {
                let extruder_id = self.filament_extruders[idx].extruder_id() as usize;
                self.curr_extruder_id = Some(extruder_id);
                self.curr_filament_extruder[extruder_id] = Some(idx);
            }
        }
    }

    /// `GCodeWriter::need_toolchange(filament_id)`.
    pub fn need_toolchange(&self, filament_id: u32) -> bool {
        match self.filament() {
            None => true,
            Some(f) => f.id() != filament_id,
        }
    }

    // -- motion ------------------------------------------------------------

    /// `GCodeWriter::set_speed(F, comment, cooling_marker)`.
    pub fn set_speed(&mut self, f: f64, comment: &str, cooling_marker: &str) -> String {
        debug_assert!(f > 0.);
        debug_assert!(f < 100000.);
        self.current_speed = f;
        let mut w = GCodeFormatter::g1();
        w.emit_f(f);
        w.emit_comment(self.full_gcode_comment, comment);
        w.emit_string(cooling_marker);
        w.string()
    }

    /// The travel feedrate used by `travel_to_*`, in mm/s.
    fn travel_speed(&self) -> f64 {
        if self.is_first_layer {
            self.config
                .get_abs_value("initial_layer_travel_speed")
                .unwrap_or(0.)
        } else {
            self.config.travel_speed()
        }
    }

    /// `GCodeWriter::travel_to_xy(point, comment)`.
    pub fn travel_to_xy(&mut self, point: Vec2d, comment: &str) -> String {
        self.pos.x = point.x;
        self.pos.y = point.y;
        self.set_current_position_clear(true);
        // BBS: take the plate offset into consideration
        let point_on_plate = Vec2d::new(point.x - self.x_offset, point.y - self.y_offset);

        let mut w = GCodeFormatter::g1();
        w.emit_xy(point_on_plate);
        w.emit_f(self.travel_speed() * 60.0);
        w.emit_comment(self.full_gcode_comment, comment);
        w.string()
    }

    /// `GCodeWriter::travel_to_xyz(point, comment, force_z)`.
    pub fn travel_to_xyz(&mut self, point: Vec3d, comment: &str, force_z: bool) -> String {
        //  If target Z is lower than current Z but higher than nominal Z we don't
        //  perform the Z move but only move in the XY plane and adjust the nominal
        //  Z by reducing the lift amount that will be used for unlift.
        let mut dest_point = point;
        let travel_speed = self.travel_speed();
        // BBS: a z_hop needs to be handled when travelling
        if self.to_lift.abs() > EPSILON {
            debug_assert!(self.lifted.abs() < EPSILON);
            // BBS: don't do a real lift if the current position is exactly the
            // target. This usually happens when the last extrusion line is short
            // and the end of the wipe coincides with the target point by chance.
            if (!self.is_current_position_clear() || self.pos != dest_point)
                && self.to_lift + self.pos.z > point.z
            {
                self.lifted = self.to_lift + self.pos.z - point.z;
                dest_point.z = self.to_lift + self.pos.z;
            }
            self.to_lift = 0.;

            let mut slop_move = String::new();
            // BBS: minus the plate offset
            let source = Vec3d::new(self.pos.x - self.x_offset, self.pos.y - self.y_offset, self.pos.z);
            let target = Vec3d::new(
                dest_point.x - self.x_offset,
                dest_point.y - self.y_offset,
                dest_point.z,
            );
            let delta = target - source;
            let delta_no_z = Vec2d::new(delta.x, delta.y);
            // BBS: no slope travel the first time (we don't know the source
            // position), and none when the XY distance is exactly zero.
            if delta.z > 0. && delta_no_z.norm() != 0.0 {
                let travel_slope = self.filament().map(|f| f.travel_slope()).unwrap_or(0.);
                if self.to_lift_type == LiftType::SpiralLift && self.is_current_position_clear() {
                    // BBS: todo: check the arc move is all inside the bed area,
                    // if not, use a lazy lift.
                    let radius = delta.z / (2. * PI * travel_slope.atan());
                    let ij = delta_no_z.normalized() * radius;
                    let ij_offset = Vec2d::new(-ij.y, ij.x);
                    slop_move = self._spiral_travel_to_z(target.z, ij_offset, "spiral lift Z");
                } else if self.to_lift_type == LiftType::LazyLift
                    && self.is_current_position_clear()
                    && delta.z.atan2(delta_no_z.norm()) < travel_slope
                {
                    // BBS: check whether we can travel like
                    //   _____
                    //  /       to raise Z early and avoid hitting a warped place
                    //          when the travel is long.
                    let temp = delta_no_z.normalized() * (delta.z / travel_slope.tan());
                    let slope_top_point = Vec3d::new(temp.x, temp.y, delta.z) + source;
                    let mut w0 = GCodeFormatter::g1();
                    w0.emit_xyz(slope_top_point);
                    w0.emit_f(travel_speed * 60.0);
                    w0.emit_comment(self.full_gcode_comment, comment);
                    slop_move = w0.string();
                } else if self.to_lift_type == LiftType::NormalLift {
                    slop_move = self._travel_to_z(target.z, "normal lift Z");
                }
            }

            let xy_z_move = {
                let mut w0 = GCodeFormatter::g1();
                if self.is_current_position_clear() {
                    w0.emit_xyz(target);
                    w0.emit_f(travel_speed * 60.0);
                    w0.emit_comment(self.full_gcode_comment, comment);
                    w0.string()
                } else {
                    w0.emit_xy(Vec2d::new(target.x, target.y));
                    w0.emit_f(travel_speed * 60.0);
                    w0.emit_comment(self.full_gcode_comment, comment);
                    let head = w0.string();
                    head + &self._travel_to_z(target.z, comment)
                }
            };
            self.pos = dest_point;
            self.set_current_position_clear(true);
            return slop_move + &xy_z_move;
        } else if !force_z && !self.will_move_z(point.z) {
            let nominal_z = self.pos.z - self.lifted;
            self.lifted -= point.z - nominal_z;
            // In case that z_hop == layer_height we could end up with almost zero
            // in m_lifted and a retract could be skipped.
            if self.lifted.abs() < EPSILON {
                self.lifted = 0.;
            }
            self.set_current_position_clear(true);
            return self.travel_to_xy(Vec2d::new(point.x, point.y), "");
        } else {
            // In all the other cases, we perform an actual XYZ move and cancel the lift.
            self.lifted = 0.;
        }

        // BBS: take the plate offset into consideration
        let point_on_plate = Vec3d::new(
            dest_point.x - self.x_offset,
            dest_point.y - self.y_offset,
            dest_point.z,
        );
        let out_string = if !self.is_current_position_clear() {
            // force an XY move first, then Z, after a filament change
            let mut w = GCodeFormatter::g1();
            w.emit_xy(Vec2d::new(point_on_plate.x, point_on_plate.y));
            w.emit_f(self.config.travel_speed() * 60.0);
            w.emit_comment(self.full_gcode_comment, comment);
            let head = w.string();
            head + &self._travel_to_z(point_on_plate.z, comment)
        } else {
            let mut w = GCodeFormatter::g1();
            w.emit_xyz(point_on_plate);
            w.emit_f(self.config.travel_speed() * 60.0);
            w.emit_comment(self.full_gcode_comment, comment);
            w.string()
        };

        self.pos = dest_point;
        self.set_current_position_clear(true);
        out_string
    }

    /// `GCodeWriter::travel_to_z(z, comment, force)`.
    pub fn travel_to_z(&mut self, z: f64, comment: &str, force: bool) -> String {
        //  If target Z is lower than current Z but higher than nominal Z we don't
        //  perform the move but only adjust the nominal Z by reducing the lift
        //  amount that will be used for unlift.
        if !force && !self.will_move_z(z) {
            let nominal_z = self.pos.z - self.lifted;
            self.lifted -= z - nominal_z;
            if self.lifted.abs() < EPSILON {
                self.lifted = 0.;
            }
            return String::new();
        }
        // In all the other cases, we perform an actual Z move and cancel the lift.
        self.lifted = 0.;
        self._travel_to_z(z, comment)
    }

    /// `GCodeWriter::_travel_to_z(z, comment)`.
    fn _travel_to_z(&mut self, z: f64, comment: &str) -> String {
        self.pos.z = z;
        let mut speed = self.config.travel_speed_z();
        if speed == 0. {
            speed = self.travel_speed();
        }
        let mut w = GCodeFormatter::g1();
        w.emit_z(z);
        w.emit_f(speed * 60.0);
        w.emit_comment(self.full_gcode_comment, comment);
        w.string()
    }

    /// `GCodeWriter::_spiral_travel_to_z(z, ij_offset, comment)`.
    ///
    /// Two shapes, chosen by `enable_arc_fitting`:
    ///
    /// * arc fitting on: `G17` plus one CCW `G3 Z.. I.. J.. P1 F..` full turn.
    /// * arc fitting off: the same helix written out as linear segments, because
    ///   a firmware that is not being given arcs elsewhere should not be given
    ///   one here either.
    ///
    /// The segment count is derived from the slicing `resolution` (upstream
    /// `f9d551929`, "Scale emulated spiral Z-hop segments based on slicing
    /// resolution"): 16 segments at a 0.01 mm reference resolution, scaled
    /// inversely and clamped to `[4, 24]`. At the `resolution` default of
    /// 0.0125 that is `round(16 * 0.01 / 0.0125) = round(12.8) = 13`.
    ///
    /// The linear branch writes through a bare `ostringstream`, not a
    /// [`GCodeFormatter`], so its coordinates carry `ostream`'s default six
    /// significant digits rather than the three/five-decimal quantisation every
    /// other motion line in the file uses. That is upstream's, and it is visible
    /// in the ground truth (`Z0.430769` on `M10-P13`), so it is reproduced with
    /// [`ostream_double`] rather than "fixed".
    fn _spiral_travel_to_z(&mut self, z: f64, ij_offset: Vec2d, comment: &str) -> String {
        let mut speed = self.config.travel_speed_z();
        if speed == 0. {
            speed = self.travel_speed();
        }

        let output = if !self.config.enable_arc_fitting() {
            // Orca: if arc fitting is disabled, approximate the arc with small
            // linear segments.
            let mut oss = String::new();
            let z_start = self.pos.z; // starting Z height

            // ----------------------------------------------------------------
            // Determine number of segments based on Resolution
            // ----------------------------------------------------------------
            let ref_resolution = 0.01; // reference resolution in mm
            let ref_segments = 16.0; // reference number of segments at reference resolution

            // number of linear segments to use for approximating the arc, clamp between 4 and 24
            let segments = ((ref_segments * (ref_resolution / self.resolution)).round() as i32).clamp(4, 24);
            // ----------------------------------------------------------------

            let px = self.pos.x - self.x_offset; // take plate offset into consideration
            let py = self.pos.y - self.y_offset; // take plate offset into consideration
            let cx = px + ij_offset.x; // center x
            let cy = py + ij_offset.y; // center y
            let radius = ij_offset.norm(); // radius
            let a0 = (py - cy).atan2(px - cx); // start angle
            let delta = 2.0 * PI; // CCW full circle

            if self.full_gcode_comment {
                oss.push(';');
                oss.push_str(comment);
                oss.push('\n');
            }

            // set feedrate
            oss.push_str("G1 F");
            oss.push_str(&ostream_double(speed * 60.0));
            oss.push('\n');

            // approximate the arc with small linear segments (without the last
            // point which is added later to ensure exactness)
            for i in 1..segments {
                let t = f64::from(i) / f64::from(segments); // parametric position along arc
                let a = a0 + delta * t; // CCW arc param
                let x = cx + radius * a.cos(); // point on circle
                let y = cy + radius * a.sin(); // point on circle
                let zz = z_start + (z - z_start) * t; // interpolated Z height

                oss.push_str("G1 X");
                oss.push_str(&ostream_double(x));
                oss.push_str(" Y");
                oss.push_str(&ostream_double(y));
                oss.push_str(" Z");
                oss.push_str(&ostream_double(zz));
                oss.push('\n');
            }

            // final point to ensure exactness
            oss.push_str("G1 X");
            oss.push_str(&ostream_double(px));
            oss.push_str(" Y");
            oss.push_str(&ostream_double(py));
            oss.push_str(" Z");
            oss.push_str(&ostream_double(z));
            oss.push('\n');
            oss
        } else {
            // Orca: if arc fitting is enabled emit a G2/G3 command for the spiral lift
            let mut out = String::from("G17");
            out.push_str(if self.full_gcode_comment {
                " ; XY plane for arc\n"
            } else {
                "\n"
            });

            let mut w = GCodeFormatter::g2g3(true);
            w.emit_z(z);
            w.emit_ij(ij_offset);
            w.emit_string(" P1 ");
            w.emit_f(speed * 60.0);
            w.emit_comment(self.full_gcode_comment, comment);

            out.push_str(&w.string());
            out
        };

        self.pos.z = z;
        output
    }

    /// `GCodeWriter::will_move_z(z)`.
    pub fn will_move_z(&self, z: f64) -> bool {
        // If target Z is lower than current Z but higher than nominal Z we don't
        // perform an actual Z move.
        if self.lifted > 0. {
            let nominal_z = self.pos.z - self.lifted;
            if z >= nominal_z && z <= self.pos.z {
                return false;
            }
        } else if (self.pos.z - z).abs() < EPSILON {
            // BBS: don't move Z if it is the same as the target Z.
            return false;
        }
        true
    }

    /// `GCodeWriter::extrude_to_xy(point, dE, comment, force_no_extrusion)`.
    pub fn extrude_to_xy(
        &mut self,
        point: Vec2d,
        de: f64,
        comment: &str,
        force_no_extrusion: bool,
    ) -> String {
        self.pos.x = point.x;
        self.pos.y = point.y;
        let force_no_extrusion = force_no_extrusion || de.abs() <= f64::EPSILON;

        if !force_no_extrusion {
            if let Some((ext, shared)) = self.filament_mut() {
                ext.extrude(de, shared);
            }
        }
        let point_on_plate = Vec2d::new(point.x - self.x_offset, point.y - self.y_offset);
        let e = self.filament_e();

        let mut w = GCodeFormatter::g1();
        w.emit_xy(point_on_plate);
        if !force_no_extrusion {
            w.emit_e(e);
        }
        w.emit_comment(self.full_gcode_comment, comment);
        w.string()
    }

    /// `GCodeWriter::extrude_arc_to_xy(point, center_offset, dE, is_ccw, comment, force_no_extrusion)`.
    #[allow(clippy::too_many_arguments)]
    pub fn extrude_arc_to_xy(
        &mut self,
        point: Vec2d,
        center_offset: Vec2d,
        de: f64,
        is_ccw: bool,
        comment: &str,
        force_no_extrusion: bool,
    ) -> String {
        self.pos.x = point.x;
        self.pos.y = point.y;
        if !force_no_extrusion {
            if let Some((ext, shared)) = self.filament_mut() {
                ext.extrude(de, shared);
            }
        }
        let point_on_plate = Vec2d::new(point.x - self.x_offset, point.y - self.y_offset);
        let e = self.filament_e();

        let mut w = GCodeFormatter::g2g3(is_ccw);
        w.emit_xy(point_on_plate);
        w.emit_ij(center_offset);
        if !force_no_extrusion {
            w.emit_e(e);
        }
        w.emit_comment(self.full_gcode_comment, comment);
        w.string()
    }

    /// `GCodeWriter::extrude_to_xyz(point, dE, comment, force_no_extrusion)`.
    pub fn extrude_to_xyz(
        &mut self,
        point: Vec3d,
        de: f64,
        comment: &str,
        force_no_extrusion: bool,
    ) -> String {
        self.pos = point;
        self.lifted = 0.;
        if !force_no_extrusion {
            if let Some((ext, shared)) = self.filament_mut() {
                ext.extrude(de, shared);
            }
        }
        let point_on_plate = Vec3d::new(point.x - self.x_offset, point.y - self.y_offset, point.z);
        let e = self.filament_e();

        let mut w = GCodeFormatter::g1();
        w.emit_xyz(point_on_plate);
        if !force_no_extrusion {
            w.emit_e(e);
        }
        w.emit_comment(self.full_gcode_comment, comment);
        w.string()
    }

    // -- retraction --------------------------------------------------------

    /// `GCodeWriter::retract(before_wipe, retract_length)`.
    pub fn retract(&mut self, before_wipe: bool, retract_length: f64) -> String {
        let Some(f) = self.filament() else {
            return String::new();
        };
        let factor = if before_wipe { f.retract_before_wipe() } else { 1. };
        debug_assert!((0. ..=1. + EPSILON).contains(&factor));
        let length = if retract_length > EPSILON {
            retract_length
        } else {
            factor * f.retraction_length()
        };
        let restart_extra = factor * f.retract_restart_extra();
        self._retract(length, restart_extra, "retract")
    }

    /// `GCodeWriter::retract_for_toolchange(before_wipe, retract_length)`.
    pub fn retract_for_toolchange(&mut self, before_wipe: bool, retract_length: f64) -> String {
        let Some(f) = self.filament() else {
            return String::new();
        };
        let factor = if before_wipe { f.retract_before_wipe() } else { 1. };
        debug_assert!((0. ..=1. + EPSILON).contains(&factor));
        let length = if retract_length > EPSILON {
            retract_length
        } else {
            factor * f.retract_length_toolchange()
        };
        let restart_extra = factor * f.retract_restart_extra_toolchange();
        self._retract(length, restart_extra, "retract for toolchange")
    }

    /// `GCodeWriter::_retract(length, restart_extra, comment)`.
    fn _retract(&mut self, length: f64, restart_extra: f64, comment: &str) -> String {
        //  If firmware retraction is enabled, we use a fake value of 1 since we
        //  ignore the actual configured retract_length which might be 0, in which
        //  case the retraction logic gets skipped.
        let length = if self.config.use_firmware_retraction() {
            1.
        } else {
            length
        };

        let mut gcode = String::new();
        let (de, e, retract_speed) = match self.filament_mut() {
            Some((ext, shared)) => {
                let de = ext.retract(length, restart_extra, shared);
                (de, ext.e(shared), ext.retract_speed())
            }
            None => (0., 0., 0),
        };
        if de.abs() >= EPSILON {
            if self.config.use_firmware_retraction() {
                gcode = if self.config.gcode_flavor() == GCodeFlavor::Machinekit {
                    "G22 ; retract\n".to_string()
                } else {
                    "G10 ; retract\n".to_string()
                };
            } else {
                let mut w = GCodeFormatter::g1();
                w.emit_e(e);
                w.emit_f(f64::from(retract_speed) * 60.);
                w.emit_comment(self.full_gcode_comment, comment);
                gcode = w.string();
            }
        }
        if self.config.gcode_flavor() == GCodeFlavor::MakerWare {
            gcode.push_str("M103 ; extruder off\n");
        }
        gcode
    }

    /// `GCodeWriter::unretract()`.
    ///
    /// Upstream quirk preserved: the comment passed to `emit_comment` is already
    /// prefixed with `" ; "`, and `emit_comment` prefixes it again, so the emitted
    /// line ends with `` ;  ; unretract``. Pinned by
    /// [`tests::unretract_emits_the_upstream_double_comment`].
    pub fn unretract(&mut self) -> String {
        let mut gcode = String::new();
        if self.config.gcode_flavor() == GCodeFlavor::MakerWare {
            gcode = "M101 ; extruder on\n".to_string();
        }

        let (de, e, deretract_speed) = match self.filament_mut() {
            Some((ext, shared)) => {
                let de = ext.unretract(shared);
                (de, ext.e(shared), ext.deretract_speed())
            }
            None => (0., 0., 0),
        };
        if de.abs() >= EPSILON {
            if self.config.use_firmware_retraction() {
                gcode.push_str(if self.config.gcode_flavor() == GCodeFlavor::Machinekit {
                    "G23 ; unretract\n"
                } else {
                    "G11 ; unretract\n"
                });
                let reset = self.reset_e(false);
                gcode.push_str(&reset);
            } else {
                // use G1 instead of G0 because G0 would blend the restart with the
                // previous travel move
                let mut w = GCodeFormatter::g1();
                w.emit_e(e);
                w.emit_f(f64::from(deretract_speed) * 60.);
                w.emit_comment(self.full_gcode_comment, " ; unretract");
                gcode.push_str(&w.string());
            }
        }
        gcode
    }

    // -- Z hop -------------------------------------------------------------

    /// `GCodeWriter::lazy_lift(lift_type, spiral_vase)` (renamed from `lift` in
    /// v2.3.2 when [`GCodeWriter::eager_lift`] arrived beside it: "record a lift
    /// request, do realy lift in next travel").
    ///
    /// The port keeps the old name because `print/apply.rs`'s tests call it and
    /// that file belongs to another owner; the rename is cosmetic.
    ///
    /// If this is called more than once before `unlift()`, it will not perform
    /// subsequent lifts, even if Z was raised manually (i.e. with `travel_to_z()`)
    /// and `m_lifted` was thus reduced.
    pub fn lift(&mut self, lift_type: LiftType, spiral_vase: bool) -> String {
        // check whether the above/below conditions are met
        let mut target_lift = 0.;
        if let Some(f) = self.filament() {
            let extruder_id = f.extruder_id() as usize;
            let filament_id = f.id() as usize;
            let above = get_at_slice(self.config.retract_lift_above(), extruder_id);
            let below = get_at_slice(self.config.retract_lift_below(), extruder_id);
            if self.pos.z >= above && (below == 0. || self.pos.z <= below) {
                target_lift = get_at_slice(self.config.z_hop(), filament_id);
            }
        }
        if self.lifted == 0. && self.to_lift == 0. && target_lift > 0. {
            if spiral_vase {
                self.lifted = target_lift;
                let z = self.pos.z + target_lift;
                return self._travel_to_z(z, "lift Z");
            } else {
                self.to_lift = target_lift;
                self.to_lift_type = lift_type;
            }
        }
        String::new()
    }

    /// `GCodeWriter::eager_lift(type)` (GCodeWriter.cpp:591-623, new in
    /// `21399999f`): "immediately execute an undelayed lift move with a spiral
    /// lift pattern designed specifically for subsequent gcode injection (e.g.
    /// timelapse)".
    ///
    /// The difference from [`GCodeWriter::lift`] that shows in the file is the
    /// spiral's centre. The lazy lift happens inside the *next* travel, so its
    /// `I`/`J` is perpendicular to that travel's direction and varies layer to
    /// layer; the eager lift has no travel to align to, so upstream pins the
    /// centre "a radius distance to the right (y=0)" and every layer change gets
    /// the same `I<radius> J0`. That constant is the signature in the ground
    /// truth (`G3 Z.8 I1.217 J0 P1  F30000`, repeated at every layer change of
    /// `M10-P14`).
    ///
    /// Two upstream quirks are kept. `m_lifted` is assigned `target_lift`
    /// unconditionally at the end, so a `SpiralLift` on an unknown position (the
    /// `is_current_position_clear()` half of the first branch) records a lift it
    /// never performed and the matching `unlift()` will drive Z *down*. And
    /// unlike [`GCodeWriter::lift`], there is no `m_lifted == 0 && m_to_lift == 0`
    /// guard: calling this twice lifts twice.
    pub fn eager_lift(&mut self, lift_type: LiftType) -> String {
        let mut lift_move = String::new();
        let mut target_lift = 0.;
        {
            //BBS
            if let Some(f) = self.filament() {
                let extruder_id = f.extruder_id() as usize;
                let filament_id = f.id() as usize;
                let above = get_at_slice(self.config.retract_lift_above(), extruder_id);
                let below = get_at_slice(self.config.retract_lift_below(), extruder_id);
                if self.pos.z >= above && (self.pos.z <= below || below == 0.) {
                    target_lift = get_at_slice(self.config.z_hop(), filament_id);
                }
            }
        }

        // BBS: spiral lift only safe with known position
        // TODO: check the arc will move within bed area
        if lift_type == LiftType::SpiralLift && self.is_current_position_clear() {
            let travel_slope = self.filament().map(|f| f.travel_slope()).unwrap_or(0.);
            let radius = target_lift / (2. * PI * travel_slope.atan());
            // static spiral alignment when no move in x,y plane.
            // spiral centra is a radius distance to the right (y=0)
            let ij_offset = Vec2d::new(radius, 0.);
            if target_lift > 0. {
                let z = self.pos.z + target_lift;
                lift_move = self._spiral_travel_to_z(z, ij_offset, "spiral lift Z");
            }
        }
        //BBS: if position is unknown use normal lift
        else if target_lift > 0. {
            let z = self.pos.z + target_lift;
            lift_move = self._travel_to_z(z, "normal lift Z");
        }
        self.lifted = target_lift;
        self.to_lift = 0.;
        lift_move
    }

    /// `GCodeWriter::unlift()`.
    pub fn unlift(&mut self) -> String {
        let mut gcode = String::new();
        if self.lifted > 0. {
            let z = self.pos.z - self.lifted;
            gcode.push_str(&self._travel_to_z(z, "restore layer Z"));
            self.lifted = 0.;
        }
        self.to_lift = 0.;
        gcode
    }

    // -- fans --------------------------------------------------------------

    /// `GCodeWriter::set_fan(gcode_flavor, speed)` (the static overload).
    ///
    /// `full_gcode_comment` is the static upstream reads here; it is a parameter
    /// because this port keeps that flag on the writer, and this overload has
    /// none. Pass the owning writer's value.
    pub fn set_fan_flavor(gcode_flavor: GCodeFlavor, speed: u32, full_gcode_comment: bool) -> String {
        let mut gcode = String::new();
        if speed == 0 {
            match gcode_flavor {
                GCodeFlavor::Teacup => gcode.push_str("M106 S0"),
                GCodeFlavor::MakerWare | GCodeFlavor::Sailfish => gcode.push_str("M127"),
                _ => gcode.push_str("M106 S0"),
            }
            if full_gcode_comment {
                gcode.push_str(" ; disable fan");
            }
            gcode.push('\n');
        } else {
            match gcode_flavor {
                GCodeFlavor::MakerWare | GCodeFlavor::Sailfish => gcode.push_str("M126"),
                GCodeFlavor::Mach3 | GCodeFlavor::Machinekit => {
                    gcode.push_str(&format!("M106 P{}", (255.5 * f64::from(speed) / 100.0) as u32))
                }
                _ => gcode.push_str(&format!("M106 S{}", (255.5 * f64::from(speed) / 100.0) as u32)),
            }
            if full_gcode_comment {
                gcode.push_str(" ; enable fan");
            }
            gcode.push('\n');
        }
        gcode
    }

    /// `GCodeWriter::set_fan(speed)`.
    pub fn set_fan(&self, speed: u32) -> String {
        Self::set_fan_flavor(self.config.gcode_flavor(), speed, self.full_gcode_comment)
    }

    /// `GCodeWriter::set_additional_fan(speed)`. `full_gcode_comment` as for
    /// [`Self::set_fan_flavor`].
    pub fn set_additional_fan(speed: u32, full_gcode_comment: bool) -> String {
        let mut gcode = format!("M106 P2 S{}", (255.0 * f64::from(speed) / 100.0) as i32);
        if full_gcode_comment {
            if speed == 0 {
                gcode.push_str(" ; disable additional fan ");
            } else {
                gcode.push_str(" ; enable additional fan ");
            }
        }
        gcode.push('\n');
        gcode
    }

    /// `GCodeWriter::set_exhaust_fan(speed, add_eol)`.
    pub fn set_exhaust_fan(speed: i32, add_eol: bool) -> String {
        let mut gcode = format!("M106 P3 S{}", (f64::from(speed) / 100.0 * 255.) as i32);
        if add_eol {
            gcode.push('\n');
        }
        gcode
    }

    // -- object labels -----------------------------------------------------

    /// `GCodeWriter::set_object_start_str(start_string)`.
    #[inline]
    pub fn set_object_start_str(&mut self, s: String) {
        self.gcode_label_objects_start = s;
    }

    /// `GCodeWriter::is_object_start_str_empty()`.
    #[inline]
    pub fn is_object_start_str_empty(&self) -> bool {
        self.gcode_label_objects_start.is_empty()
    }

    /// `GCodeWriter::set_object_end_str(end_string)`.
    #[inline]
    pub fn set_object_end_str(&mut self, s: String) {
        self.gcode_label_objects_end = s;
    }

    /// `GCodeWriter::is_object_end_str_empty()`.
    #[inline]
    pub fn is_object_end_str_empty(&self) -> bool {
        self.gcode_label_objects_end.is_empty()
    }

    /// `GCodeWriter::add_object_start_labels(gcode)`.
    pub fn add_object_start_labels(&mut self, gcode: &mut String) {
        if !self.gcode_label_objects_start.is_empty() {
            gcode.push_str(&self.gcode_label_objects_start);
            self.gcode_label_objects_start.clear();
        }
    }

    /// `GCodeWriter::add_object_end_labels(gcode)`.
    pub fn add_object_end_labels(&mut self, gcode: &mut String) {
        if !self.gcode_label_objects_end.is_empty() {
            gcode.push_str(&self.gcode_label_objects_end);
            self.gcode_label_objects_end.clear();
            // Orca: reset E so that the E value remains correct after skipping
            // the object.
            if !self.config.use_relative_e_distances() {
                let reset = self.reset_e(true);
                gcode.push_str(&reset);
            }
        }
    }

    /// `GCodeWriter::add_object_change_labels(gcode)`.
    pub fn add_object_change_labels(&mut self, gcode: &mut String) {
        self.add_object_end_labels(gcode);
        self.add_object_start_labels(gcode);
    }
}

/// `ConfigOptionVector::values.front()`, tolerating an empty vector.
fn front(values: &[f64]) -> f64 {
    values.first().copied().unwrap_or(0.)
}

/// `ConfigOptionVector::get_at(i)`.
fn get_at_slice(values: &[f64], i: usize) -> f64 {
    if values.is_empty() {
        0.
    } else {
        values[i.min(values.len() - 1)]
    }
}

/// `std::ostream << double` with the default format: up to 6 significant digits,
/// switching to scientific notation outside `[1e-5, 1e6)`, with trailing zeros
/// removed.
pub fn ostream_double(v: f64) -> String {
    ostream_double_prec(v, 6)
}

/// `std::ostream << std::setprecision(p) << double`, i.e. `printf("%.*g", p, v)`.
pub fn ostream_double_prec(v: f64, precision: usize) -> String {
    if v == 0. {
        return "0".to_string();
    }
    if !v.is_finite() {
        return if v.is_nan() {
            "nan".to_string()
        } else if v > 0. {
            "inf".to_string()
        } else {
            "-inf".to_string()
        };
    }
    let exp = v.abs().log10().floor() as i32;
    // `%g` uses scientific notation when the exponent is < -4 or >= precision.
    if exp < -4 || exp >= precision as i32 {
        let mantissa_digits = precision.saturating_sub(1);
        let s = format!("{v:.*e}", mantissa_digits);
        // Rust writes `1.5e3`; C writes `1.5e+03`.
        let (mantissa, e) = s.split_once('e').unwrap_or((s.as_str(), "0"));
        let mantissa = trim_trailing_zeros(mantissa);
        let ev: i32 = e.parse().unwrap_or(0);
        format!("{}e{}{:02}", mantissa, if ev < 0 { '-' } else { '+' }, ev.abs())
    } else {
        let decimals = (precision as i32 - 1 - exp).max(0) as usize;
        trim_trailing_zeros(&format!("{v:.*}", decimals))
    }
}

fn trim_trailing_zeros(s: &str) -> String {
    if !s.contains('.') {
        return s.to_string();
    }
    let s = s.trim_end_matches('0');
    s.trim_end_matches('.').to_string()
}

/// `std::to_string(float)`: `%f` with six decimals.
fn to_string_f32(v: f32) -> String {
    format!("{:.6}", v)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Ported from the number-formatting expectations embedded in
    /// `tests/fff_print/test_gcodewriter.cpp` plus hand-computed cases that pin
    /// the two visible quirks of `GCodeFormatter::emit_axis`.
    #[test]
    fn emit_axis_matches_upstream_formatting() {
        fn xyz(v: f64) -> String {
            let mut w = GCodeFormatter::new();
            w.emit_axis('X', v, XYZF_EXPORT_DIGITS);
            w.string().trim_end().to_string()
        }
        fn e(v: f64) -> String {
            let mut w = GCodeFormatter::new();
            w.emit_e(v);
            w.string().trim_end().to_string()
        }

        assert_eq!(xyz(0.), " X0");
        assert_eq!(xyz(1.), " X1");
        assert_eq!(xyz(-1.), " X-1");
        assert_eq!(xyz(123.456), " X123.456");
        assert_eq!(xyz(123.4567), " X123.457", "rounds to three digits");
        assert_eq!(xyz(10.), " X10");
        assert_eq!(xyz(10.5), " X10.5", "trailing zeros are trimmed");
        // The leading zero is dropped for values below 1. This is why real
        // OrcaSlicer G-code contains `E.03248`.
        assert_eq!(xyz(0.5), " X.5");
        assert_eq!(xyz(-0.5), " X-.5");
        assert_eq!(xyz(0.001), " X.001");
        // Below the quantisation step everything collapses to a bare `0`.
        assert_eq!(xyz(0.0001), " X0");
        assert_eq!(xyz(-0.0001), " X0");
        assert_eq!(e(0.03248), " E.03248");
        assert_eq!(e(1.5), " E1.5");
        assert_eq!(e(-2.00001), " E-2.00001");
    }

    #[test]
    fn quantize_matches_the_export_digits() {
        assert!((quantize_xyzf(1.23456) - 1.235).abs() < 1e-12);
        // 123457 * 1e-5 is not exactly 1.23457 in binary floating point.
        assert!((quantize_e(1.234567) - 1.23457).abs() < 1e-12);
    }

    #[test]
    fn g1_formatter_builds_a_full_move() {
        let mut w = GCodeFormatter::g1();
        w.emit_xy(Vec2d::new(10.0, 20.5));
        w.emit_e(1.25);
        w.emit_f(1800.);
        w.emit_comment(true, "perimeter");
        assert_eq!(w.string(), "G1 X10 Y20.5 E1.25 F1800 ; perimeter\n");
    }

    #[test]
    fn g2g3_formatter_selects_the_direction() {
        let mut w = GCodeFormatter::g2g3(true);
        w.emit_xy(Vec2d::new(1., 2.));
        w.emit_ij(Vec2d::new(0.5, -0.5));
        assert_eq!(w.string(), "G3 X1 Y2 I.5 J-.5\n");
        let mut w = GCodeFormatter::g2g3(false);
        w.emit_xy(Vec2d::new(1., 2.));
        assert_eq!(w.string(), "G2 X1 Y2\n");
    }

    #[test]
    fn emit_comment_is_suppressed_when_comments_are_off() {
        let mut w = GCodeFormatter::g1();
        w.emit_f(600.);
        w.emit_comment(false, "hidden");
        assert_eq!(w.string(), "G1 F600\n");
    }

    fn writer_for(flavor: GCodeFlavor) -> GCodeWriter {
        let mut pc = PrintConfig::defaults();
        pc.set_option("gcode_flavor", crate::config::ConfigOption::enum_value(flavor));
        let mut w = GCodeWriter::new();
        w.apply_print_config(&pc);
        w.set_extruders(vec![0]);
        w.init_extruder(0);
        w
    }

    #[test]
    fn preamble_matches_marlin() {
        let mut pc = PrintConfig::defaults();
        pc.set_option(
            "gcode_flavor",
            crate::config::ConfigOption::enum_value(GCodeFlavor::MarlinLegacy),
        );
        // The option table defaults to relative E; pin the absolute-E branch,
        // which is the one that emits the `G92 E0` reset.
        pc.set_option(
            "use_relative_e_distances",
            crate::config::ConfigOption::Bool(false),
        );
        let mut w = GCodeWriter::new();
        w.apply_print_config(&pc);
        w.set_extruders(vec![0]);
        w.init_extruder(0);
        let pre = w.preamble();
        assert!(pre.starts_with("G90\nG21\n"), "{pre}");
        assert!(
            pre.contains("M82 ; use absolute distances for extrusion\n"),
            "{pre}"
        );
        assert!(pre.contains("G92 E0 ; reset extrusion distance\n"), "{pre}");
    }

    #[test]
    fn postamble_only_for_machinekit() {
        let w = writer_for(GCodeFlavor::MarlinLegacy);
        assert_eq!(w.postamble(), "");
        let w = writer_for(GCodeFlavor::Machinekit);
        assert_eq!(w.postamble(), "M2 ; end of program\n");
    }

    #[test]
    fn set_temperature_variants() {
        assert_eq!(
            GCodeWriter::set_temperature_flavor(200, GCodeFlavor::MarlinLegacy, false, -1, ""),
            "M104 S200 ; set nozzle temperature\n"
        );
        assert_eq!(
            GCodeWriter::set_temperature_flavor(200, GCodeFlavor::MarlinLegacy, true, -1, ""),
            "M109 S200 ; set nozzle temperature and wait for it to be reached\n"
        );
        assert_eq!(
            GCodeWriter::set_temperature_flavor(200, GCodeFlavor::MarlinLegacy, true, 1, ""),
            "M109 S200 T1 ; set nozzle temperature and wait for it to be reached\n"
        );
        // RepRapFirmware uses G10 and an explicit M116 wait.
        assert_eq!(
            GCodeWriter::set_temperature_flavor(200, GCodeFlavor::RepRapFirmware, true, 2, ""),
            "G10 S200 P2 ; set nozzle temperature\nM116 ; wait for temperature to be reached\n"
        );
        // Wait is a no-op on MakerWare / Sailfish.
        assert_eq!(
            GCodeWriter::set_temperature_flavor(200, GCodeFlavor::MakerWare, true, -1, ""),
            ""
        );
    }

    #[test]
    fn set_bed_temperature_is_deduplicated() {
        let mut w = writer_for(GCodeFlavor::MarlinLegacy);
        assert_eq!(
            w.set_bed_temperature(60, false),
            "M140 S60 ; set bed temperature\n"
        );
        // Same temperature, no wait -> nothing.
        assert_eq!(w.set_bed_temperature(60, false), "");
        // Same temperature but now waiting -> emitted again.
        assert_eq!(
            w.set_bed_temperature(60, true),
            "M190 S60 ; set bed temperature and wait for it to be reached\n"
        );
        assert_eq!(w.set_bed_temperature(60, true), "");
    }

    #[test]
    fn set_fan_maps_percent_to_pwm() {
        assert_eq!(
            GCodeWriter::set_fan_flavor(GCodeFlavor::MarlinLegacy, 0, true),
            "M106 S0 ; disable fan\n"
        );
        assert_eq!(
            GCodeWriter::set_fan_flavor(GCodeFlavor::MarlinLegacy, 100, true),
            "M106 S255 ; enable fan\n"
        );
        assert_eq!(
            GCodeWriter::set_fan_flavor(GCodeFlavor::MarlinLegacy, 50, true),
            "M106 S127 ; enable fan\n"
        );
        assert_eq!(
            GCodeWriter::set_fan_flavor(GCodeFlavor::Sailfish, 50, true),
            "M126 ; enable fan\n"
        );
    }

    #[test]
    fn travel_to_xy_emits_the_travel_feedrate() {
        let mut w = writer_for(GCodeFlavor::MarlinLegacy);
        w.set_is_first_layer(false);
        let speed = w.config.travel_speed();
        let g = w.travel_to_xy(Vec2d::new(10., 20.), "travel");
        assert_eq!(
            g,
            format!("G1 X10 Y20 F{} ; travel\n", {
                let mut f = GCodeFormatter::new();
                f.emit_f(speed * 60.);
                f.string()
                    .trim_start()
                    .trim_start_matches('F')
                    .trim_end()
                    .to_string()
            })
        );
        assert_eq!(w.get_position().x, 10.);
        assert_eq!(w.get_position().y, 20.);
    }

    #[test]
    fn will_move_z_respects_the_lift() {
        let mut w = writer_for(GCodeFlavor::MarlinLegacy);
        w.set_position(Vec3d::new(0., 0., 0.2));
        assert!(!w.will_move_z(0.2), "same Z is not a move");
        assert!(w.will_move_z(0.4));
    }

    /// Upstream passes an already-prefixed comment to `emit_comment`, which then
    /// prefixes it a second time. The doubled `` ;  ; `` is in real OrcaSlicer
    /// output, so the port keeps it.
    #[test]
    fn unretract_emits_the_upstream_double_comment() {
        let mut w = writer_for(GCodeFlavor::MarlinLegacy);
        // Retract, then unretract.
        let r = w.retract(false, 0.8);
        assert!(r.starts_with("G1 E-"), "{r}");
        let u = w.unretract();
        assert!(u.contains(" ;  ; unretract"), "{u}");
    }

    #[test]
    fn reset_e_is_skipped_for_relative_distances() {
        let mut pc = PrintConfig::defaults();
        pc.set_option(
            "use_relative_e_distances",
            crate::config::ConfigOption::Bool(true),
        );
        let mut w = GCodeWriter::new();
        w.apply_print_config(&pc);
        w.set_extruders(vec![0]);
        w.init_extruder(0);
        assert_eq!(w.reset_e(true), "");
    }

    #[test]
    fn toolchange_is_silent_on_a_single_extruder() {
        let mut w = writer_for(GCodeFlavor::MarlinLegacy);
        assert!(!w.multiple_extruders);
        // filament_diameter defaults to a single value -> no T command.
        let g = w.toolchange(0);
        assert_eq!(g, "");
    }

    #[test]
    fn set_speed_records_the_current_feedrate() {
        let mut w = writer_for(GCodeFlavor::MarlinLegacy);
        assert_eq!(w.set_speed(1800., "", ""), "G1 F1800\n");
        assert_eq!(w.get_current_speed(), 1800.);
        assert_eq!(
            w.set_speed(1800., "cool", ";_EXTRUDE_SET_SPEED"),
            "G1 F1800 ; cool;_EXTRUDE_SET_SPEED\n"
        );
    }

    /// A writer positioned exactly where `M10-P13`'s second layer change
    /// happens, with that case's `enable_arc_fitting = 0` and the `resolution`
    /// default.
    fn spiral_writer(enable_arc_fitting: bool, resolution: f64) -> GCodeWriter {
        let mut pc = PrintConfig::defaults();
        pc.set_option(
            "enable_arc_fitting",
            crate::config::ConfigOption::Bool(enable_arc_fitting),
        );
        pc.set_option("resolution", crate::config::ConfigOption::Float(resolution));
        // 500 mm/s -> F30000, the feedrate in the ground truth.
        pc.set_option("travel_speed_z", crate::config::ConfigOption::Float(500.));
        let mut w = GCodeWriter::new();
        w.apply_print_config(&pc);
        w.set_extruders(vec![0]);
        w.init_extruder(0);
        w.set_is_first_layer(false);
        // `GCodeWriter::full_gcode_comment` is a static initialised to `true`,
        // but the exporter assigns `gcode_comments` over it, and that is `0` in
        // every BBL profile in the corpus.
        w.full_gcode_comment = false;
        w.set_position(Vec3d::new(119.526, 132.084, 0.4));
        w
    }

    /// `f9d551929`: with arc fitting off the spiral lift is written as a helix of
    /// linear segments, 13 of them at the `resolution` default of 0.0125 mm.
    ///
    /// The expected text is the shape `M10_P13_dome_PLA_11m40s.gcode` carries at
    /// its layer changes (13 `G1 X.. Y.. Z..` lines after one `G1 F30000`, Z
    /// stepping 0.4 -> 0.8 in thirteenths, six significant digits). The last two
    /// coordinate digits differ from the fixture only because this test feeds the
    /// radius the fixture's `G3 I1.217 J0` *prints*, which is the real radius
    /// already rounded to three decimals; the end-to-end check is the accuracy
    /// corpus.
    #[test]
    fn spiral_lift_is_linearised_when_arc_fitting_is_off() {
        let mut w = spiral_writer(false, 0.0125);
        let g = w._spiral_travel_to_z(0.8, Vec2d::new(1.217, 0.), "spiral lift Z");
        assert_eq!(
            g,
            concat!(
                "G1 F30000\n",
                "G1 X119.665 Y131.518 Z0.430769\n",
                "G1 X120.052 Y131.082 Z0.461538\n",
                "G1 X120.596 Y130.876 Z0.492308\n",
                "G1 X121.175 Y130.946 Z0.523077\n",
                "G1 X121.654 Y131.277 Z0.553846\n",
                "G1 X121.925 Y131.793 Z0.584615\n",
                "G1 X121.925 Y132.375 Z0.615385\n",
                "G1 X121.654 Y132.891 Z0.646154\n",
                "G1 X121.175 Y133.222 Z0.676923\n",
                "G1 X120.596 Y133.292 Z0.707692\n",
                "G1 X120.052 Y133.086 Z0.738462\n",
                "G1 X119.665 Y132.65 Z0.769231\n",
                "G1 X119.526 Y132.084 Z0.8\n",
            )
        );
        // The helix ends back at the XY it started from, and Z has advanced.
        assert_eq!(w.get_position().z, 0.8);
        assert_eq!(w.get_position().x, 119.526);
    }

    /// The segment count scales as `round(16 * 0.01 / resolution)` and clamps to
    /// `[4, 24]`. Counting `G1 X` lines counts segments: the loop writes
    /// `segments - 1` of them and the exact end point is the last.
    #[test]
    fn spiral_lift_segment_count_scales_with_resolution_and_clamps() {
        fn segments(resolution: f64) -> usize {
            let mut w = spiral_writer(false, resolution);
            w._spiral_travel_to_z(0.8, Vec2d::new(1.217, 0.), "")
                .lines()
                .filter(|l| l.starts_with("G1 X"))
                .count()
        }
        assert_eq!(segments(0.01), 16, "the reference resolution");
        assert_eq!(segments(0.0125), 13, "the `resolution` option's default");
        assert_eq!(segments(0.005), 24, "clamped up from 32");
        assert_eq!(segments(0.002), 24, "clamped up from 80");
        assert_eq!(segments(0.05), 4, "clamped down from 3");
        assert_eq!(segments(1.0), 4, "clamped down from 0");
        // Exactly on the lower clamp boundary: round(16 * 0.01 / 0.04) = 4.
        assert_eq!(segments(0.04), 4);
    }

    /// A writer that never saw a print config keeps upstream's member
    /// initialiser, 0.01 mm, not the `resolution` option's 0.0125 default.
    #[test]
    fn spiral_lift_resolution_defaults_to_the_member_initialiser() {
        assert_eq!(GCodeWriter::new().resolution, 0.01);
        assert_eq!(spiral_writer(false, 0.0125).resolution, 0.0125);
    }

    /// With arc fitting on it is still one `G17` plus one CCW `G3`, and the
    /// `G17` carries upstream's comment only when comments are on.
    #[test]
    fn spiral_lift_stays_an_arc_when_arc_fitting_is_on() {
        let mut w = spiral_writer(true, 0.0125);
        let g = w._spiral_travel_to_z(0.8, Vec2d::new(1.217, 0.), "spiral lift Z");
        assert_eq!(g, "G17\nG3 Z.8 I1.217 J0 P1  F30000\n");
        assert_eq!(w.get_position().z, 0.8);

        let mut w = spiral_writer(true, 0.0125);
        w.full_gcode_comment = true;
        let g = w._spiral_travel_to_z(0.8, Vec2d::new(1.217, 0.), "spiral lift Z");
        assert_eq!(
            g,
            "G17 ; XY plane for arc\nG3 Z.8 I1.217 J0 P1  F30000 ; spiral lift Z\n"
        );
    }

    /// The linear branch's comment is a bare `;comment` line, written before the
    /// feedrate and with no space after the semicolon - unlike every other
    /// comment in the file, which `emit_comment` writes as ` ; comment`.
    #[test]
    fn spiral_lift_linear_comment_is_upstreams_odd_one() {
        let mut w = spiral_writer(false, 0.05);
        w.full_gcode_comment = true;
        let g = w._spiral_travel_to_z(0.8, Vec2d::new(1.217, 0.), "spiral lift Z");
        assert!(g.starts_with(";spiral lift Z\nG1 F30000\n"), "{g}");
    }

    /// `enable_power_loss_recovery` is `M1003 S<0|1>` on a BBL machine, `M413
    /// S<0|1>` on Marlin firmware, and nothing anywhere else - including on
    /// Marlin *legacy*, which has no such command.
    #[test]
    fn power_loss_recovery_is_per_flavour() {
        let mut w = writer_for(GCodeFlavor::MarlinFirmware);
        w.full_gcode_comment = false;
        assert_eq!(
            w.enable_power_loss_recovery(PowerLossRecoveryMode::PrinterConfiguration),
            "",
            "`printer_configuration` means do not touch it"
        );
        assert_eq!(
            w.enable_power_loss_recovery(PowerLossRecoveryMode::Enable),
            "M413 S1\n"
        );
        assert_eq!(
            w.enable_power_loss_recovery(PowerLossRecoveryMode::Disable),
            "M413 S0\n"
        );

        // The BBL branch wins over the flavour.
        w.set_is_bbl_machine(true);
        assert_eq!(
            w.enable_power_loss_recovery(PowerLossRecoveryMode::Enable),
            "M1003 S1\n"
        );
        assert_eq!(
            w.enable_power_loss_recovery(PowerLossRecoveryMode::Disable),
            "M1003 S0\n"
        );
        w.full_gcode_comment = true;
        assert_eq!(
            w.enable_power_loss_recovery(PowerLossRecoveryMode::Enable),
            "M1003 S1 ; set Power-loss Recovery\n"
        );

        // Anything else is silent, whatever the mode.
        let mut w = writer_for(GCodeFlavor::MarlinLegacy);
        w.full_gcode_comment = false;
        assert_eq!(w.enable_power_loss_recovery(PowerLossRecoveryMode::Enable), "");
        let mut w = writer_for(GCodeFlavor::Klipper);
        w.full_gcode_comment = false;
        assert_eq!(w.enable_power_loss_recovery(PowerLossRecoveryMode::Disable), "");
    }

    /// The eager lift puts the spiral's centre a radius to the right, with no
    /// reference to any travel direction - the difference from the lazy lift
    /// that the ground truth's constant `I1.217 J0` shows.
    #[test]
    fn eager_lift_centres_the_spiral_to_the_right() {
        fn w_at(pos: Vec3d, pos_clear: bool) -> GCodeWriter {
            let mut pc = PrintConfig::defaults();
            pc.set_option("enable_arc_fitting", crate::config::ConfigOption::Bool(true));
            pc.set_option("travel_speed_z", crate::config::ConfigOption::Float(500.));
            pc.set_option("z_hop", crate::config::ConfigOption::floats(vec![0.4]));
            pc.set_option(
                "retract_lift_above",
                crate::config::ConfigOption::floats(vec![0.]),
            );
            pc.set_option(
                "retract_lift_below",
                crate::config::ConfigOption::floats(vec![0.]),
            );
            let mut w = GCodeWriter::new();
            w.apply_print_config(&pc);
            w.set_extruders(vec![0]);
            w.init_extruder(0);
            w.full_gcode_comment = false;
            w.set_is_first_layer(false);
            w.set_position(pos);
            w.set_current_position_clear(pos_clear);
            w
        }

        let mut w = w_at(Vec3d::new(119.526, 132.084, 0.4), true);
        let g = w.eager_lift(LiftType::SpiralLift);
        // J is always zero, whatever the writer's XY, and Z is pos.z + z_hop.
        assert!(g.starts_with("G17\nG3 Z.8 I"), "{g}");
        assert!(g.contains(" J0 P1  F30000\n"), "{g}");
        assert_eq!(w.get_position().z, 0.8);
        assert_eq!(w.get_zhop(), 0.4, "the lift is recorded for unlift()");

        // The same I/J from a different XY: it does not depend on where the head
        // has been, which is exactly what the lazy lift does depend on.
        let mut w2 = w_at(Vec3d::new(10., 250., 0.4), true);
        assert_eq!(w2.eager_lift(LiftType::SpiralLift), g);

        // Without a known position it falls back to a plain Z move.
        let mut w3 = w_at(Vec3d::new(119.526, 132.084, 0.4), false);
        assert_eq!(w3.eager_lift(LiftType::SpiralLift), "G1 Z.8 F30000\n");
    }

    #[test]
    fn ostream_double_matches_the_default_stream_format() {
        assert_eq!(ostream_double(0.), "0");
        assert_eq!(ostream_double(1.), "1");
        assert_eq!(ostream_double(2500.), "2500");
        assert_eq!(ostream_double(0.5), "0.5");
        assert_eq!(ostream_double(1234567.), "1.23457e+06");
        assert_eq!(ostream_double_prec(0.0123456, 2), "0.012");
    }
}
