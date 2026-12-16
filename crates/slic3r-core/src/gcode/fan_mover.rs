//! Port of libslic3r/GCode/FanMover.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! A time-shifting buffer for fan commands. The part cooling fan needs a
//! fraction of a second to spin up, so a `M106` emitted exactly where the
//! slicer decided the fan should change arrives late on the part. This filter
//! buffers `nb_seconds_delay` worth of moves and re-emits each fan *speed-up*
//! that many seconds earlier, splitting the `G1` it lands inside if needed.
//! With `kickstart > 0` it additionally emits a full-speed `M106 S255` burst
//! for a speed-proportional duration before dropping back to the requested
//! speed.
//!
//! Only speed-*ups* are moved: a slow-down travels with the rest of the buffer
//! and comes out in place. That asymmetry is upstream's, see
//! `if (m_back_buffer_fan_speed < fan_speed)` in `_process_gcode_line`.

use std::fmt::Write as _;

use crate::extrusion_role::{string_to_role, ExtrusionRole};
use crate::gcode::gcode_reader::{GCodeLine, GCodeReader, E, X, Y, Z};
use crate::gcode::gcode_writer::GCodeWriter;
use crate::libslic3r::EPSILON;
use crate::print_config::GCodeFlavor;

/// `class BufferData`: one buffered G-code line plus the motion it performs.
#[derive(Debug, Clone)]
pub struct BufferData {
    pub raw: String,
    pub time: f32,
    pub fan_speed: i16,
    pub is_kickstart: bool,
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub e: f32,
    pub dx: f32,
    pub dy: f32,
    pub dz: f32,
    pub de: f32,
}

impl BufferData {
    /// `BufferData::BufferData(line, time, fan_speed, is_kickstart)`.
    ///
    /// Upstream's fourth parameter is declared `float is_kickstart` and
    /// implicitly converted to `bool`; the call sites only ever pass `true` /
    /// `false`, so it is a plain `bool` here.
    pub fn new(line: impl Into<String>, time: f32, fan_speed: i16, is_kickstart: bool) -> Self {
        let mut raw: String = line.into();
        // Upstream: "avoid double \n".
        if raw.ends_with('\n') {
            raw.pop();
        }
        Self {
            raw,
            time,
            fan_speed,
            is_kickstart,
            x: 0.,
            y: 0.,
            z: 0.,
            e: 0.,
            dx: 0.,
            dy: 0.,
            dz: 0.,
            de: 0.,
        }
    }
}

/// `is_end_of_word(c)`. Kept for parity with upstream; it is unused there too
/// (the `regex_fan_speed` member it belonged to is never applied either).
#[allow(dead_code)]
fn is_end_of_word(c: char) -> bool {
    c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == '\0'
}

/// `get_axis_value(line, axis)`: `strtod` right after the first ` <axis>`
/// occurrence, `NAN` when the axis is absent or unparsable.
///
/// Quirk preserved: the needle is *space* + axis letter, so an axis word at
/// the very start of a line ("X10") is not found, and a letter inside a
/// comment is. Upstream relies on both: every line it feeds here starts with a
/// command word.
pub fn get_axis_value(line: &str, axis: char) -> f32 {
    let mut needle = [b' ', 0];
    needle[1] = axis as u8;
    let needle = std::str::from_utf8(&needle).unwrap_or(" X");
    let Some(pos) = line.find(needle) else {
        return f32::NAN;
    };
    let pos = pos + 2;
    parse_leading_f64(&line[pos..]).map_or(f32::NAN, |v| v as f32)
}

/// `strtod` semantics: skip leading whitespace, parse the longest valid float
/// prefix, and report failure when nothing was consumed.
fn parse_leading_f64(s: &str) -> Option<f64> {
    let bytes = s.as_bytes();
    let mut i = 0;
    while i < bytes.len() && (bytes[i] as char).is_whitespace() {
        i += 1;
    }
    let start = i;
    if i < bytes.len() && (bytes[i] == b'+' || bytes[i] == b'-') {
        i += 1;
    }
    let mut saw_digit = false;
    while i < bytes.len() && bytes[i].is_ascii_digit() {
        i += 1;
        saw_digit = true;
    }
    if i < bytes.len() && bytes[i] == b'.' {
        i += 1;
        while i < bytes.len() && bytes[i].is_ascii_digit() {
            i += 1;
            saw_digit = true;
        }
    }
    if !saw_digit {
        return None;
    }
    // Exponent, only if it is well formed.
    if i < bytes.len() && (bytes[i] == b'e' || bytes[i] == b'E') {
        let mut j = i + 1;
        if j < bytes.len() && (bytes[j] == b'+' || bytes[j] == b'-') {
            j += 1;
        }
        let exp_start = j;
        while j < bytes.len() && bytes[j].is_ascii_digit() {
            j += 1;
        }
        if j > exp_start {
            i = j;
        }
    }
    s[start..i].parse::<f64>().ok()
}

/// `change_axis_value(line, axis, new_value, decimal_digits)`: rewrites the
/// numeric field of ` <axis>` in place, to a fixed number of decimals.
///
/// Quirk preserved: upstream computes the end of the field as
/// `min(find(' ', pos + 1), find(';', pos + 1))` -- `std::string::npos` is the
/// maximum `size_t`, so when neither is found the field runs to the end of the
/// string, which `replace` clamps. It also unconditionally does
/// `line.find(match) + 2` without checking for `npos`; we return the line
/// unchanged in that case instead of wrapping around.
pub fn change_axis_value(line: &mut String, axis: char, new_value: f32, decimal_digits: usize) {
    let mut needle = [b' ', 0];
    needle[1] = axis as u8;
    let Ok(needle) = std::str::from_utf8(&needle) else {
        return;
    };
    let Some(found) = line.find(needle) else {
        return;
    };
    let pos = found + 2;
    let tail = &line[pos.min(line.len())..];
    // `find(' ', pos + 1)` / `find(';', pos + 1)`: the search starts one
    // character *after* pos, so a field that is empty at pos keeps its first
    // character. Mirrored by offsetting the sub-search by 1.
    let rel = if tail.len() > 1 {
        let sub = &tail[1..];
        let sp = sub.find(' ').map(|i| i + 1);
        let sc = sub.find(';').map(|i| i + 1);
        match (sp, sc) {
            (Some(a), Some(b)) => a.min(b),
            (Some(a), None) => a,
            (None, Some(b)) => b,
            (None, None) => tail.len(),
        }
    } else {
        tail.len()
    };
    let end = pos + rel;
    let replacement = format!("{new_value:.decimal_digits$}");
    line.replace_range(pos..end.min(line.len()), &replacement);
}

/// `get_fan_speed(line, flavor)`: the fan speed a `M106`/`M107`/`M127`/`M126`
/// sets, or `-1` for anything else.
///
/// Quirk preserved: on the generic branch a `M106` carrying any `P` other than
/// `P1` is *ignored* (returns -1) -- `P2` is the auxiliary fan on Bambu
/// machines. `NaN` compares false against `1.0`, so a bare `M106 S255` (no `P`)
/// falls through to the `S` read as intended.
pub fn get_fan_speed(line: &str, flavor: GCodeFlavor) -> i16 {
    let starts_with = |p: &str| line.len() >= p.len() && &line[..p.len()] == p;
    if starts_with("M106") {
        if flavor == GCodeFlavor::Mach3 || flavor == GCodeFlavor::Machinekit {
            get_axis_value(line, 'P') as i16
        } else {
            let idx = get_axis_value(line, 'P');
            if !idx.is_nan() && idx != 1.0 {
                return -1;
            }
            get_axis_value(line, 'S') as i16
        }
    } else if starts_with("M127") || starts_with("M107") {
        0
    } else if (flavor == GCodeFlavor::MakerWare || flavor == GCodeFlavor::Sailfish) && starts_with("M126") {
        get_axis_value(line, 'T') as i16
    } else {
        -1
    }
}

/// `class FanMover`.
///
/// Not ported: the `regex_fan_speed` member (`"S[0-9]+"`), which upstream
/// constructs but never uses.
pub struct FanMover {
    nb_seconds_delay: f32,
    /// `with_D_option`: upstream stores it and never reads it. Kept for parity.
    #[allow(dead_code)]
    with_d_option: bool,
    relative_e: bool,
    only_overhangs: bool,
    kickstart: f32,

    parser: GCodeReader,
    flavor: GCodeFlavor,
    /// The owning writer's `full_gcode_comment` (upstream's static), taken at
    /// construction for the fan commands this filter writes.
    full_gcode_comment: bool,

    /// Current value at the back of the buffer, while parsing a new line.
    current_role: ExtrusionRole,
    /// In unit/second.
    current_speed: f64,
    is_custom_gcode: bool,
    current_extruder: u16,

    /// Values for when a line is emitted (front of the buffer).
    front_buffer_fan_speed: i32,
    back_buffer_fan_speed: i32,
    current_kickstart: BufferData,

    buffer: Vec<BufferData>,
    buffer_time_size: f64,

    /// The output of `process_gcode()`.
    process_output: String,
}

impl FanMover {
    /// `FanMover::FanMover(writer, nb_seconds_delay, with_D_option, relative_e,
    /// only_overhangs, kickstart)`.
    pub fn new(
        writer: &GCodeWriter,
        nb_seconds_delay: f32,
        with_d_option: bool,
        relative_e: bool,
        only_overhangs: bool,
        kickstart: f32,
    ) -> Self {
        let mut parser = GCodeReader::new();
        let mut reader_config = parser.get_config();
        reader_config.use_relative_e_distances = writer.config.use_relative_e_distances();
        parser.apply_config(&reader_config);
        Self {
            // Upstream: `nb_seconds_delay > 0 ? max(0.01f, nb_seconds_delay) : 0`.
            nb_seconds_delay: if nb_seconds_delay > 0. {
                nb_seconds_delay.max(0.01)
            } else {
                0.
            },
            with_d_option,
            relative_e,
            only_overhangs,
            kickstart,
            parser,
            flavor: writer.config.gcode_flavor(),
            full_gcode_comment: writer.full_gcode_comment,
            current_role: ExtrusionRole::Custom,
            current_speed: 1000. / 60.0,
            is_custom_gcode: false,
            current_extruder: 0,
            front_buffer_fan_speed: 0,
            back_buffer_fan_speed: 0,
            current_kickstart: BufferData::new("", -1., 0, false),
            buffer: Vec::new(),
            buffer_time_size: 0.,
            process_output: String::new(),
        }
    }

    /// `FanMover::process_gcode(gcode, flush)`: adds `gcode` to the analysis and
    /// returns whatever the buffer is ready to release.
    pub fn process_gcode(&mut self, gcode: &str, flush: bool) -> String {
        self.process_output.clear();

        // Upstream: "recompute buffer time to recover from rounding".
        self.buffer_time_size = 0.;
        for data in &self.buffer {
            self.buffer_time_size += f64::from(data.time);
        }

        if !gcode.is_empty() {
            // The parser borrows `self`, so drive it over an owned reader and
            // hand the lines back one at a time. Upstream's lambda captures
            // `this` and does the same thing.
            let mut parser = std::mem::take(&mut self.parser);
            let mut lines: Vec<(GCodeLine, ReaderState)> = Vec::new();
            parser.parse_buffer(gcode, |reader, line| {
                lines.push((line.clone(), ReaderState::capture(reader, line)));
            });
            self.parser = parser;
            for (line, state) in lines {
                self.process_gcode_line(&line, &state);
            }
        }

        if flush {
            while !self.buffer.is_empty() {
                let raw = self.buffer[0].raw.clone();
                self.process_output.push_str(&raw);
                self.process_output.push('\n');
                self.remove_from_buffer(0);
            }
        }

        std::mem::take(&mut self.process_output)
    }

    /// `FanMover::put_in_buffer(data)`.
    fn put_in_buffer(&mut self, data: BufferData) -> usize {
        self.buffer_time_size += f64::from(data.time);
        self.buffer.push(data);
        self.buffer.len() - 1
    }

    /// `FanMover::remove_from_buffer(it)`.
    fn remove_from_buffer(&mut self, idx: usize) {
        self.buffer_time_size -= f64::from(self.buffer[idx].time);
        self.buffer.remove(idx);
    }

    /// `FanMover::_set_fan(speed)`.
    fn set_fan(&self, speed: i16) -> String {
        GCodeWriter::set_fan_flavor(self.flavor, speed.max(0) as u32, self.full_gcode_comment)
    }

    /// `FanMover::_put_in_middle_G1(item_to_split, nb_sec, line_to_write)`:
    /// inserts `line_to_write` into the buffer `nb_sec` into the move at
    /// `idx`, splitting that move in two when the split point is not within
    /// 10% of either end.
    fn put_in_middle_g1(&mut self, idx: usize, nb_sec: f32, line_to_write: BufferData) {
        debug_assert!(idx < self.buffer.len());
        let item_time = self.buffer[idx].time;
        if nb_sec > item_time * 0.9 {
            // Doesn't really need to be split, print it after.
            self.buffer.insert(idx + 1, line_to_write);
        } else if nb_sec < item_time * 0.1 {
            // Doesn't really need to be split, print it before. Also taken when
            // `item_time == 0`.
            self.buffer.insert(idx, line_to_write);
        } else if self.buffer[idx].raw.len() > 2 && self.buffer[idx].raw.starts_with("G1 ") {
            let percent = nb_sec / item_time;
            let mut before = self.buffer[idx].clone();
            before.time *= percent;
            {
                let item = &mut self.buffer[idx];
                item.time *= 1. - percent;
                if item.dx != 0. {
                    before.dx = item.dx * percent;
                    item.x += before.dx;
                    item.dx *= 1. - percent;
                    change_axis_value(&mut before.raw, 'X', before.x + before.dx, 3);
                }
                if item.dy != 0. {
                    before.dy = item.dy * percent;
                    item.y += before.dy;
                    item.dy *= 1. - percent;
                    change_axis_value(&mut before.raw, 'Y', before.y + before.dy, 3);
                }
                if item.dz != 0. {
                    before.dz = item.dz * percent;
                    item.z += before.dz;
                    item.dz *= 1. - percent;
                    change_axis_value(&mut before.raw, 'Z', before.z + before.dz, 3);
                }
                if item.de != 0. {
                    if self.relative_e {
                        before.de = item.de * percent;
                        change_axis_value(&mut before.raw, 'E', before.de, 5);
                        item.de *= 1. - percent;
                        let de = item.de;
                        change_axis_value(&mut item.raw, 'E', de, 5);
                    } else {
                        before.de = item.de * percent;
                        item.e += before.de;
                        item.de *= 1. - percent;
                        change_axis_value(&mut before.raw, 'E', before.e + before.de, 5);
                    }
                }
            }
            // Add `before`, then `line_to_write`, then the modified data.
            self.buffer.insert(idx, line_to_write);
            self.buffer.insert(idx, before);
        } else {
            // Not a G1, print it before.
            self.buffer.insert(idx, line_to_write);
        }
    }

    /// `FanMover::_print_in_middle_G1(line_to_split, nb_sec, line_to_write)`:
    /// the same split, but straight into the output rather than the buffer.
    ///
    /// Quirk preserved: the 10% / 90% tests are *swapped* relative to
    /// `_put_in_middle_G1` -- here `nb_sec < time * 0.1` prints the split line
    /// first and the fan command after. That is upstream's code as written.
    fn print_in_middle_g1(&mut self, idx: usize, nb_sec: f32, line_to_write: &str) {
        let time = self.buffer[idx].time;
        let write_with_nl = |out: &mut String, s: &str| {
            out.push_str(s);
            if !s.ends_with('\n') {
                out.push('\n');
            }
        };
        if nb_sec < time * 0.1 {
            let raw = self.buffer[idx].raw.clone();
            self.process_output.push_str(&raw);
            self.process_output.push('\n');
            write_with_nl(&mut self.process_output, line_to_write);
        } else if nb_sec > time * 0.9 {
            write_with_nl(&mut self.process_output, line_to_write);
            let raw = self.buffer[idx].raw.clone();
            self.process_output.push_str(&raw);
            self.process_output.push('\n');
        } else if self.buffer[idx].raw.len() > 2 && self.buffer[idx].raw.starts_with("G1 ") {
            let percent = nb_sec / time;
            let d = self.buffer[idx].clone();
            let mut before = d.raw.clone();
            if d.dx != 0. {
                change_axis_value(&mut before, 'X', d.x + d.dx * percent, 3);
            }
            if d.dy != 0. {
                change_axis_value(&mut before, 'Y', d.y + d.dy * percent, 3);
            }
            if d.dz != 0. {
                change_axis_value(&mut before, 'Z', d.z + d.dz * percent, 3);
            }
            if d.de != 0. {
                if self.relative_e {
                    change_axis_value(&mut before, 'E', d.de * percent, 5);
                    let after = &mut self.buffer[idx].raw;
                    change_axis_value(after, 'E', d.de * (1. - percent), 5);
                } else {
                    change_axis_value(&mut before, 'E', d.e + d.de * percent, 5);
                }
            }
            self.process_output.push_str(&before);
            self.process_output.push('\n');
            write_with_nl(&mut self.process_output, line_to_write);
            let raw = self.buffer[idx].raw.clone();
            self.process_output.push_str(&raw);
            self.process_output.push('\n');
        } else {
            // Not a G1, print it before.
            write_with_nl(&mut self.process_output, line_to_write);
            let raw = self.buffer[idx].raw.clone();
            self.process_output.push_str(&raw);
            self.process_output.push('\n');
        }
    }

    /// `FanMover::_remove_slow_fan(min_speed, past_sec)`: drops every buffered
    /// fan command slower than `min_speed` within the first `past_sec` of the
    /// buffer, so that a step-up is not undone by a stale slow-down.
    fn remove_slow_fan(&mut self, min_speed: i16, mut past_sec: f32) {
        let mut i = 0usize;
        while i < self.buffer.len() && past_sec > 0. {
            past_sec -= self.buffer[i].time;
            if self.buffer[i].fan_speed >= 0 && self.buffer[i].fan_speed < min_speed {
                self.remove_from_buffer(i);
            } else {
                i += 1;
            }
        }
    }

    /// `FanMover::_process_T(command)`.
    fn process_t(&mut self, command: &str) {
        if command.len() > 1 {
            match command[1..].parse::<i32>() {
                Ok(eid) if (0..=255).contains(&eid) => {
                    self.current_extruder = eid as u16;
                }
                parsed => {
                    let eid = parsed.unwrap_or(0);
                    let flavor = self.flavor;
                    // MMU2 V2 specific: Tx / Tc / T? are not tool selects.
                    if (flavor == GCodeFlavor::MarlinLegacy || flavor == GCodeFlavor::MarlinFirmware)
                        && (command == "Tx" || command == "Tc" || command == "T?")
                    {
                        return;
                    }
                    // T-1 deselects all tools on RepRap firmwares.
                    if (flavor != GCodeFlavor::RepRapFirmware && flavor != GCodeFlavor::RepRapSprinter)
                        || eid != -1
                    {
                        self.current_extruder = 0;
                    }
                }
            }
        }
    }

    /// `FanMover::_process_gcode_line(reader, line)`.
    fn process_gcode_line(&mut self, line: &GCodeLine, state: &ReaderState) {
        let mut need_flush = false;
        let cmd = line.cmd().to_string();
        let mut time = 0.0f64;
        let mut fan_speed: i16 = -1;
        if cmd.len() > 1 {
            if line.has_f() {
                self.current_speed = f64::from(line.f()) / 60.0;
            }
            match cmd.as_bytes()[0].to_ascii_uppercase() {
                b'T' => self.process_t(&cmd),
                b'G' => {
                    // `::atoi(&cmd[1])`: leading digits, 0 when there are none.
                    let n = atoi(&cmd[1..]);
                    if n == 1 || n == 0 {
                        let distx = f64::from(state.dist_x);
                        let disty = f64::from(state.dist_y);
                        let distz = f64::from(state.dist_z);
                        let mut dist = distx * distx + disty * disty + distz * distz;
                        if dist > 0. {
                            dist = dist.sqrt();
                            time = dist / self.current_speed;
                        }
                    }
                }
                b'M' => {
                    fan_speed = get_fan_speed(line.raw(), self.flavor);
                    if fan_speed >= 0 {
                        const FAN_BASELINE: f64 = 255.0;
                        // Integer division, exactly as upstream: the fan speed
                        // becomes a percentage, truncated.
                        fan_speed = (100 * i32::from(fan_speed) / FAN_BASELINE as i32) as i16;
                        // A speed change stops any kickstart revert in flight.
                        self.current_kickstart.time = -1.;
                        if !self.is_custom_gcode {
                            if self.back_buffer_fan_speed < i32::from(fan_speed) {
                                time = self.handle_fan_speedup(line, fan_speed);
                            }
                            self.back_buffer_fan_speed = i32::from(fan_speed);
                        } else {
                            // Have to flush the buffer to avoid erasing a fan
                            // command.
                            need_flush = true;
                        }
                    }
                }
                _ => {}
            }
        } else if line.raw().starts_with(';') {
            let raw = line.raw();
            if raw.len() > 10 && raw.starts_with(";TYPE:") {
                self.current_role = string_to_role(&raw[6..]);
            }
            if raw.len() > 16 && raw.starts_with("; custom gcode") {
                self.is_custom_gcode = !raw.starts_with("; custom gcode end");
            }
        }

        if time >= 0. {
            let idx = self.put_in_buffer(BufferData::new(line.raw(), time as f32, fan_speed, false));
            {
                let new_data = &mut self.buffer[idx];
                if line.has(X) {
                    new_data.x = state.x;
                    new_data.dx = state.dist_x;
                }
                if line.has(Y) {
                    new_data.y = state.y;
                    new_data.dy = state.dist_y;
                }
                if line.has(Z) {
                    new_data.z = state.z;
                    new_data.dz = state.dist_z;
                }
                if line.has(E) {
                    new_data.e = state.e;
                    new_data.de = if self.relative_e { line.e() } else { state.dist_e };
                }
            }

            if self.current_kickstart.time > 0. && time > 0. {
                self.current_kickstart.time -= time as f32;
                if self.current_kickstart.time < 0. {
                    let last = self.buffer.len() - 1;
                    let data = BufferData::new(
                        self.current_kickstart.raw.clone(),
                        0.,
                        self.current_kickstart.fan_speed,
                        true,
                    );
                    self.put_in_middle_g1(last, time as f32 + self.current_kickstart.time, data);
                }
            }
        }

        // Puts the line back into the G-code; if the buffer is too big, flush it.
        if time >= 0. {
            while !self.buffer.is_empty()
                && (need_flush
                    || self.buffer_time_size - f64::from(self.buffer[0].time)
                        > f64::from(self.nb_seconds_delay) - EPSILON)
            {
                let front = self.buffer[0].clone();
                if front.fan_speed < 0
                    || i32::from(front.fan_speed) != self.front_buffer_fan_speed
                    || front.is_kickstart
                {
                    if front.is_kickstart && i32::from(front.fan_speed) < self.front_buffer_fan_speed {
                        // You have to slow down, not kickstart: rewrite the speed.
                        let s = self.set_fan(front.fan_speed);
                        self.process_output.push_str(&s);
                        self.front_buffer_fan_speed = i32::from(front.fan_speed);
                    } else {
                        self.process_output.push_str(&front.raw);
                        self.process_output.push('\n');
                        if front.fan_speed >= 0 {
                            // The only place a fan speed is set while printing
                            // from the buffer: when `fan_speed >= 0`, `time == 0`.
                            self.front_buffer_fan_speed = i32::from(front.fan_speed);
                        }
                    }
                }
                self.remove_from_buffer(0);
            }
        }

        let mut sum = 0.0f64;
        for data in &self.buffer {
            sum += f64::from(data.time);
        }
        debug_assert!((self.buffer_time_size - sum).abs() < 0.01);
    }

    /// The `m_back_buffer_fan_speed < fan_speed` branch of
    /// `_process_gcode_line`, split out for readability. Returns the `time`
    /// the caller should carry on with (`-1` means "do not buffer this line").
    fn handle_fan_speedup(&mut self, line: &GCodeLine, fan_speed: i16) -> f64 {
        const FAN_BASELINE: f64 = 255.0;
        let mut time = 0.0f64;
        if self.nb_seconds_delay > 0.
            && (!self.only_overhangs || self.current_role == ExtrusionRole::OverhangPerimeter)
        {
            // Don't put this command in the queue; it has to go into the past.
            time = -1.;
            if self.kickstart > 0. && i32::from(fan_speed) > self.front_buffer_fan_speed {
                // Stop the current kickstart, it is not relevant any more.
                if self.current_kickstart.time > 0. {
                    self.current_kickstart.time = -1.;
                }
                // First erase everything slower than this value...
                self.remove_slow_fan(fan_speed, self.buffer_time_size as f32 + 1.);
                // ...then everything slower than the kickstart.
                self.remove_slow_fan(FAN_BASELINE as i16, self.kickstart);
                // Print me.
                if !self.buffer.is_empty()
                    && (self.buffer_time_size - f64::from(self.buffer[0].time) * 0.1)
                        > f64::from(self.nb_seconds_delay)
                {
                    let at = (self.buffer_time_size - f64::from(self.nb_seconds_delay)) as f32;
                    let full = self.set_fan(100);
                    self.print_in_middle_g1(0, at, &full);
                    self.remove_from_buffer(0);
                } else {
                    let full = self.set_fan(100);
                    self.process_output.push_str(&full);
                }
                // Write it into the queue if possible.
                let kickstart_duration =
                    self.kickstart * (f32::from(fan_speed) - self.front_buffer_fan_speed as f32) / 100.;
                let mut time_count = kickstart_duration;
                let mut i = 0usize;
                while i < self.buffer.len() && time_count > 0. {
                    time_count -= self.buffer[i].time;
                    if time_count < 0. {
                        let at = self.buffer[i].time + time_count;
                        let data = BufferData::new(line.raw().to_string(), 0., fan_speed, true);
                        self.put_in_middle_g1(i, at, data);
                        break;
                    }
                    i += 1;
                }
                if time_count > 0. {
                    // Can't place it in the buffer, use `m_current_kickstart`.
                    self.current_kickstart.fan_speed = fan_speed;
                    self.current_kickstart.time = time_count;
                    self.current_kickstart.raw = line.raw().to_string();
                }
                self.front_buffer_fan_speed = i32::from(fan_speed);
            } else {
                // First erase everything slower than this value.
                self.remove_slow_fan(fan_speed, self.buffer_time_size as f32 + 1.);
                // Then write the fan command.
                if !self.buffer.is_empty()
                    && (self.buffer_time_size - f64::from(self.buffer[0].time) * 0.1)
                        > f64::from(self.nb_seconds_delay)
                {
                    let at = (self.buffer_time_size - f64::from(self.nb_seconds_delay)) as f32;
                    let raw = line.raw().to_string();
                    self.print_in_middle_g1(0, at, &raw);
                    self.remove_from_buffer(0);
                } else {
                    let _ = writeln!(self.process_output, "{}", line.raw());
                }
                self.front_buffer_fan_speed = i32::from(fan_speed);
            }
        } else if self.kickstart <= 0. {
            // Nothing to do; `time` stays 0 so the line goes into the buffer
            // like any other.
        } else if self.current_kickstart.time > 0. {
            // Cherry-pick this one.
            if self.back_buffer_fan_speed >= i32::from(fan_speed) {
                // Stop the kickstart; this line prints just after, as time >= 0.
                self.current_kickstart.time = -1.;
            } else {
                // Add some duration to the kickstart and use it for me.
                let kickstart_duration =
                    self.kickstart * (f32::from(fan_speed) - self.back_buffer_fan_speed as f32) / 100.;
                self.current_kickstart.fan_speed = fan_speed;
                self.current_kickstart.time += kickstart_duration;
                self.current_kickstart.raw = line.raw().to_string();
                // I'm printed by `m_current_kickstart`.
                time = -1.;
            }
        } else if self.back_buffer_fan_speed < i32::from(fan_speed) - 10 {
            // Only kickstart if the change is more than 10%.
            time = -1.;
            let kickstart_duration =
                self.kickstart * (f32::from(fan_speed) - self.back_buffer_fan_speed as f32) / 100.;
            // Emit the full-speed burst now...
            let full = self.set_fan(100);
            self.put_in_buffer(BufferData::new(full, 0., fan_speed, true));
            // ...and queue the requested speed for `kickstart_duration` later.
            self.current_kickstart.fan_speed = fan_speed;
            self.current_kickstart.time = kickstart_duration;
            self.current_kickstart.raw = line.raw().to_string();
        }
        time
    }
}

/// `::atoi(s)`: the leading integer, 0 when there is none.
fn atoi(s: &str) -> i32 {
    let b = s.as_bytes();
    let mut i = 0;
    while i < b.len() && (b[i] as char).is_whitespace() {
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

/// The reader-derived values upstream reads straight off the `GCodeReader`
/// inside the parse callback. They have to be captured there because our parse
/// loop hands the lines back after the borrow ends.
#[derive(Debug, Clone, Copy, Default)]
struct ReaderState {
    x: f32,
    y: f32,
    z: f32,
    e: f32,
    dist_x: f32,
    dist_y: f32,
    dist_z: f32,
    dist_e: f32,
}

impl ReaderState {
    fn capture(reader: &GCodeReader, line: &GCodeLine) -> Self {
        Self {
            x: reader.x(),
            y: reader.y(),
            z: reader.z(),
            e: reader.e(),
            dist_x: line.dist_x(reader),
            dist_y: line.dist_y(reader),
            dist_z: line.dist_z(reader),
            dist_e: line.dist_e(reader),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::print_config::{GCodeFlavor, PrintConfig};

    fn writer(flavor: GCodeFlavor) -> GCodeWriter {
        let mut pc = PrintConfig::defaults();
        pc.set_option("gcode_flavor", crate::config::ConfigOption::enum_value(flavor));
        let mut w = GCodeWriter::new();
        w.apply_print_config(&pc);
        w.set_extruders(vec![0]);
        w.init_extruder(0);
        w
    }

    /// A straight line of G1 moves at F1800 (= 30 mm/s), each 30 mm long, so
    /// each takes exactly one second.
    fn one_second_moves(n: usize) -> String {
        let mut s = String::new();
        for i in 1..=n {
            let _ = writeln!(s, "G1 X{}.000 Y0.000 E{}.00000 F1800", i * 30, i);
        }
        s
    }

    #[test]
    fn get_fan_speed_reads_m106_and_m107() {
        assert_eq!(
            get_fan_speed("M106 S255", GCodeFlavor::MarlinLegacy),
            255,
            "bare M106 reads S"
        );
        assert_eq!(get_fan_speed("M107", GCodeFlavor::MarlinLegacy), 0);
        assert_eq!(get_fan_speed("G1 X10", GCodeFlavor::MarlinLegacy), -1);
        // Quirk: P2 (auxiliary fan) is ignored, P1 is the part cooling fan.
        assert_eq!(get_fan_speed("M106 P2 S255", GCodeFlavor::MarlinLegacy), -1);
        assert_eq!(get_fan_speed("M106 P1 S128", GCodeFlavor::MarlinLegacy), 128);
    }

    #[test]
    fn change_axis_value_rewrites_only_that_field() {
        let mut l = String::from("G1 X10.000 Y20.000 E1.00000 F1800");
        change_axis_value(&mut l, 'X', 5.5, 3);
        assert_eq!(l, "G1 X5.500 Y20.000 E1.00000 F1800");
        change_axis_value(&mut l, 'E', 0.25, 5);
        assert_eq!(l, "G1 X5.500 Y20.000 E0.25000 F1800");
    }

    #[test]
    fn get_axis_value_needs_the_leading_space() {
        // Quirk: the needle is " X", so a line that *starts* with the axis
        // letter does not match.
        assert!(get_axis_value("X10", 'X').is_nan());
        assert_eq!(get_axis_value("G1 X10.5", 'X'), 10.5);
    }

    /// The headline behaviour: a fan speed-up is emitted earlier by
    /// `nb_seconds_delay`, and the fan command count is unchanged.
    #[test]
    fn fan_command_is_moved_earlier_and_not_duplicated() {
        let w = writer(GCodeFlavor::MarlinLegacy);
        // 2 s of delay, no kickstart.
        let mut fm = FanMover::new(&w, 2.0, false, false, false, 0.0);
        let mut input = one_second_moves(6);
        input.push_str("M106 S255\n");
        input.push_str(&{
            let mut s = String::new();
            for i in 7..=10 {
                let _ = writeln!(s, "G1 X{}.000 Y0.000 E{}.00000 F1800", i * 30, i);
            }
            s
        });
        let out = fm.process_gcode(&input, true);

        let fans_in = input.lines().filter(|l| l.starts_with("M106")).count();
        let fans_out = out.lines().filter(|l| l.starts_with("M106")).count();
        assert_eq!(fans_in, 1);
        assert_eq!(fans_out, 1, "fan command count is preserved:\n{out}");

        let idx_in = input.lines().position(|l| l.starts_with("M106")).unwrap();
        let idx_out = out.lines().position(|l| l.starts_with("M106")).unwrap();
        assert!(
            idx_out < idx_in,
            "the fan command moved earlier ({idx_out} < {idx_in}):\n{out}"
        );
        // 2 s of delay at 1 s per move: two moves earlier.
        assert_eq!(idx_out, idx_in - 2, "moved by the configured delay:\n{out}");
    }

    /// With `nb_seconds_delay == 0` and no kickstart the filter is a pass
    /// through: every line comes out, in order.
    #[test]
    fn zero_delay_is_a_pass_through() {
        let w = writer(GCodeFlavor::MarlinLegacy);
        let mut fm = FanMover::new(&w, 0.0, false, false, false, 0.0);
        let mut input = one_second_moves(3);
        input.push_str("M106 S255\n");
        input.push_str(&one_second_moves(2));
        let out = fm.process_gcode(&input, true);
        let in_lines: Vec<&str> = input.lines().collect();
        let out_lines: Vec<&str> = out.lines().collect();
        assert_eq!(in_lines, out_lines, "pass through:\n{out}");
    }

    /// Kickstart emits a full-speed burst before the requested speed; the
    /// requested speed still shows up exactly once.
    #[test]
    fn kickstart_emits_a_full_speed_burst() {
        let w = writer(GCodeFlavor::MarlinLegacy);
        // No delay, 1 s of kickstart: the `kickstart <= 0` branch is skipped
        // and the `back_buffer < fan_speed - 10` branch fires.
        let mut fm = FanMover::new(&w, 0.0, false, false, false, 1.0);
        let mut input = one_second_moves(2);
        input.push_str("M106 S128\n");
        input.push_str(&one_second_moves(4));
        let out = fm.process_gcode(&input, true);
        let fans: Vec<&str> = out.lines().filter(|l| l.starts_with("M106")).collect();
        assert_eq!(fans.len(), 2, "burst + requested speed:\n{out}");
        // The burst goes through `GCodeWriter::set_fan`, so it carries the
        // writer's trailing comment; the requested speed is re-emitted as the
        // caller's own raw line.
        assert!(
            fans[0].starts_with("M106 S255"),
            "the burst is full speed: {}",
            fans[0]
        );
        assert_eq!(fans[1], "M106 S128", "the original line, verbatim");
    }

    /// No move is lost and the extrusion total is untouched: the filter only
    /// ever reorders, or splits a G1 into two halves whose E values still sum
    /// to the original.
    #[test]
    fn total_extrusion_is_preserved() {
        let w = writer(GCodeFlavor::MarlinLegacy);
        let mut fm = FanMover::new(&w, 1.5, false, false, false, 0.0);
        let mut input = one_second_moves(5);
        input.push_str("M106 S255\n");
        input.push_str(&{
            let mut s = String::new();
            for i in 6..=9 {
                let _ = writeln!(s, "G1 X{}.000 Y0.000 E{}.00000 F1800", i * 30, i);
            }
            s
        });
        let out = fm.process_gcode(&input, true);
        // Absolute E: the last E in the output is the total.
        let last_e = out
            .lines()
            .filter_map(|l| {
                let v = get_axis_value(l, 'E');
                (!v.is_nan()).then_some(v)
            })
            .next_back()
            .unwrap();
        assert!((last_e - 9.0).abs() < 1e-4, "total E preserved: {last_e}");
    }
}
