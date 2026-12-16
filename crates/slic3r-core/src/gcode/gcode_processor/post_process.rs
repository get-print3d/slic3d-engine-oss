//! Port of `GCodeProcessor::run_post_process()` and its `ExportLines` helper
//! (libslic3r/GCode/GCodeProcessor.cpp, OrcaSlicer v2.3.2).
//!
//! The second pass over a finished G-code file. Everything here runs *after*
//! the whole file has been replayed by [`super::GCodeProcessor::process_buffer`]
//! and [`super::GCodeProcessor::finalize`], because every figure it writes --
//! the print time, the filament totals, the layer count, the `M73` progress --
//! is only final then. Upstream reads the written file, writes a
//! `.postprocess` sibling and renames it over the original; this port rewrites
//! the buffer in place, which is the shape the rest of the port's
//! post-processing takes (see [`super::GCodeProcessor::substitute_inline_placeholders`],
//! which is this pass's inline-tag lambda on its own).
//!
//! What the pass does, in upstream's order per line:
//!
//! 1. `ExportLines::update` -- advances the per-line elapsed-time cursor.
//! 2. `process_placeholders` -- replaces a whole `;_GP_*_PLACEHOLDER` line with
//!    the real header lines (estimated time, first-layer time, total layer
//!    number) or with the first/last `M73` pair.
//! 3. `process_used_filament` -- rewrites the `; filament used [...] =` footer
//!    lines with the replay's own totals.
//! 4. `process_inline_placeholders` -- the `@PRINT_TIME_SEC@` /
//!    `@USED_FILAMENT_LENGTH@` tags, anywhere on any line.
//! 5. `process_line_move` -- inserts the `M73 P<pct> R<min>` progress lines and
//!    the `M73 C<min>` remaining-time-to-next-stop lines after each move.
//!
//! # Differences from upstream
//!
//! * `ExportLines` is constructed with
//!   [`EWriteType::BySize`] unless `result.backtrace_enabled`, exactly as
//!   upstream, but the `ByTime` arm is the only consumer of the backtracing
//!   machinery and `insert_lines` / `process_line_T` (the `M104` preheat
//!   insertion for XL and non-SEMM multi-filament printers) are **not ported**;
//!   a file that would need them is passed through unchanged and the pass
//!   records it. `backtrace_enabled` is
//!   `ooze_prevention && preheat_time > 0 && (XL || (!single_extruder_multi_material && filament_count > 1))`
//!   (GCodeProcessor.cpp:1946), which no case in the corpus satisfies.
//! * Upstream declares `format_line_exhaust_fan_control` and
//!   `total_g_wipe_tower` in `run_post_process` and then never uses either.
//!   Both are dead in v2.3.2 and are not ported; the fan lines this port's
//!   module doc used to call missing do not exist in upstream's output.
//! * `is_temporary_decoration` is `return false;` upstream -- a stub kept for
//!   the commented-out example above it. It is a `const` here.
//! * Upstream's `m_statistics` (the `NDEBUG`-gated cache accounting) is a
//!   debugging aid with no effect on the output and is not ported.

use std::collections::VecDeque;

use super::result::{get_time_dhms, ETimeMode, GCodeProcessorResult, TIME_MODE_COUNT};
use super::time::TimeMachine;
use super::{ETags, GCodeProcessor};
use crate::gcode::gcode_reader::GCodeLine;

/// `PrintStatistics::FilamentUsedMmMask` and friends (Print.cpp:3611-3627).
/// No trailing space: `process_used_filament` appends `" %.2f"` per value.
const FILAMENT_USED_MM_MASK: &str = "; filament used [mm] =";
const FILAMENT_USED_G_MASK: &str = "; filament used [g] =";
const TOTAL_FILAMENT_USED_G_MASK: &str = "; total filament used [g] =";
const FILAMENT_USED_CM3_MASK: &str = "; filament used [cm3] =";
const FILAMENT_COST_MASK: &str = "; filament cost =";
const TOTAL_FILAMENT_COST_MASK: &str = "; total filament cost =";

/// `is_temporary_decoration`, which is `return false;` in v2.3.2.
const IS_TEMPORARY_DECORATION: bool = false;

/// `time_in_minutes`: `int((time_in_seconds + 0.5f) / 60.0f)`, truncating.
fn time_in_minutes(time_in_seconds: f32) -> i32 {
    debug_assert!(time_in_seconds >= 0.0);
    ((time_in_seconds + 0.5) / 60.0) as i32
}

/// `time_in_last_minute`: `time_in_seconds / 60.0f`.
fn time_in_last_minute(time_in_seconds: f32) -> f32 {
    debug_assert!(time_in_seconds <= 60.0);
    time_in_seconds / 60.0
}

/// `Slic3r::float_to_string_decimal_point(value, 2)`.
fn format_time_float(time: f32) -> String {
    format!("{:.2}", time)
}

/// `sprintf(buf, mask, a)` for the single-`%s` M73 stop masks (`"M73 C%s\n"`).
fn fill_mask_1(mask: &str, a: &str) -> String {
    match mask.find("%s") {
        Some(at) => {
            let mut out = String::with_capacity(mask.len() + a.len());
            out.push_str(&mask[..at]);
            out.push_str(a);
            out.push_str(&mask[at + 2..]);
            out
        }
        None => mask.to_string(),
    }
}

/// `sprintf(buf, mask, a, b)` for the two-`%s` M73 main masks
/// (`"M73 P%s R%s\n"`).
fn fill_mask_2(mask: &str, a: &str, b: &str) -> String {
    fill_mask_1(&fill_mask_1(mask, a), b)
}

/// `std::upper_bound(stop_times.begin(), stop_times.end(), value, value < t.elapsed_time)`:
/// the first index whose `elapsed_time` is strictly greater than `value`.
fn upper_bound_stop(stop_times: &[super::time::StopTime], value: f32) -> usize {
    // `!(value < x)` rather than `x <= value`: the two differ on a NaN
    // `elapsed_time`, and upstream's comparator is the negated `<`.
    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    stop_times.partition_point(|t| !(value < t.elapsed_time))
}

// ---------------------------------------------------------------------------
// ExportLines
// ---------------------------------------------------------------------------

/// `ExportLines::LineData`.
struct LineData {
    line: String,
    times: [f32; TIME_MODE_COUNT],
}

/// `ExportLines::EWriteType`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum EWriteType {
    ByTime,
    BySize,
}

/// `ExportLines`: the write-behind cache the pass appends to, which both keeps
/// the output in order and -- in the `ByTime` mode this port does not drive --
/// gives `insert_lines` a window to backtrack into.
///
/// It holds its own copy of the time machines. Upstream captures
/// `m_time_processor` by const reference while `run_post_process` mutates
/// `m_result`; a borrow of both at once is not expressible here, and the
/// machines' only large member is `g1_times_cache` (one 12-byte item per move),
/// so the copy is cheap.
struct ExportLines {
    write_type: EWriteType,
    machines: Vec<TimeMachine>,
    lines: VecDeque<LineData>,
    /// `m_times`: the elapsed time at the move most recently seen by `update`.
    times: [f32; TIME_MODE_COUNT],
    times_cache_id: usize,
    size: usize,
    out_file_pos: usize,
    /// `m_gcode_lines_map`: (input line id, output line id) per input line.
    gcode_lines_map: Vec<(usize, usize)>,
    added_lines_counter: usize,
}

impl ExportLines {
    fn new(write_type: EWriteType, machines: Vec<TimeMachine>) -> Self {
        ExportLines {
            write_type,
            machines,
            lines: VecDeque::new(),
            times: [0.0; TIME_MODE_COUNT],
            times_cache_id: 0,
            size: 0,
            out_file_pos: 0,
            gcode_lines_map: Vec::new(),
            added_lines_counter: 0,
        }
    }

    /// `ExportLines::update(line, lines_counter, g1_lines_counter)`. Returns the
    /// number of internal `G1` lines a `G2`/`G3` was discretised into.
    fn update(&mut self, line: &str, lines_counter: usize, g1_lines_counter: usize) -> u32 {
        let mut ret = 0u32;
        self.gcode_lines_map.push((lines_counter, 0));

        let is_g2_g3 = GCodeLine::cmd_is_str(line, "G2") || GCodeLine::cmd_is_str(line, "G3");
        let counted = GCodeLine::cmd_is_str(line, "G0")
            || GCodeLine::cmd_is_str(line, "G1")
            || is_g2_g3
            || GCodeLine::cmd_is_str(line, "G28");
        if !counted {
            return ret;
        }
        // Upstream takes `g1_lines_counter` by value and pre-increments it.
        let mut g1_lines_counter = g1_lines_counter + 1;

        let len = self.machines[ETimeMode::Normal.index()].g1_times_cache.len();
        // `it` and `m_times_cache_id` advance together upstream, so one index
        // stands for both.
        while self.times_cache_id < len
            && (self.machines[ETimeMode::Normal.index()].g1_times_cache[self.times_cache_id].id as usize)
                < g1_lines_counter
        {
            self.times_cache_id += 1;
        }

        if self.times_cache_id >= len
            || (self.machines[ETimeMode::Normal.index()].g1_times_cache[self.times_cache_id].id as usize)
                > g1_lines_counter
        {
            return ret;
        }

        // "search for internal G1 lines"
        if is_g2_g3 {
            while self.times_cache_id < len
                && self.machines[ETimeMode::Normal.index()].g1_times_cache[self.times_cache_id]
                    .remaining_internal_g1_lines
                    > 0
            {
                self.times_cache_id += 1;
                g1_lines_counter += 1;
                ret += 1;
            }
        }

        if self.times_cache_id < len
            && (self.machines[ETimeMode::Normal.index()].g1_times_cache[self.times_cache_id].id as usize)
                == g1_lines_counter
        {
            self.times[ETimeMode::Normal.index()] =
                self.machines[ETimeMode::Normal.index()].g1_times_cache[self.times_cache_id].elapsed_time;
            let stealth = &self.machines[ETimeMode::Stealth.index()].g1_times_cache;
            if !stealth.is_empty() {
                self.times[ETimeMode::Stealth.index()] = stealth[self.times_cache_id].elapsed_time;
            }
        }

        ret
    }

    /// `ExportLines::append_line(line, ignore_from_move)`.
    fn append_line(&mut self, line: &str, ignore_from_move: bool) {
        if line.is_empty() {
            return;
        }
        self.lines.push_back(LineData {
            line: line.to_string(),
            times: self.times,
        });
        self.size += line.len();
        self.added_lines_counter += 1;
        if !ignore_from_move {
            debug_assert!(!self.gcode_lines_map.is_empty());
            if let Some(last) = self.gcode_lines_map.last_mut() {
                last.1 = self.added_lines_counter;
            }
        }
    }

    /// `ExportLines::write(out, backtrace_time, result, out_path)`, appending to
    /// a buffer instead of a file.
    fn write(&mut self, out: &mut String, backtrace_time: f32, lines_ends: &mut Vec<usize>) {
        if self.lines.is_empty() {
            return;
        }
        let mut out_string = String::new();
        match self.write_type {
            EWriteType::ByTime => {
                while self.lines.front().is_some_and(|d| {
                    d.times[ETimeMode::Normal.index()]
                        < self.times[ETimeMode::Normal.index()] - backtrace_time
                }) {
                    let data = self.lines.pop_front().unwrap();
                    out_string.push_str(&data.line);
                    self.size -= data.line.len();
                }
            }
            EWriteType::BySize => {
                if self.size > 65535 {
                    while let Some(data) = self.lines.pop_front() {
                        out_string.push_str(&data.line);
                    }
                    self.size = 0;
                }
            }
        }
        self.write_to_buffer(out, &out_string, lines_ends);
    }

    /// `ExportLines::flush(out, result, out_path)`.
    fn flush(&mut self, out: &mut String, lines_ends: &mut Vec<usize>) {
        let mut out_string = String::new();
        while let Some(data) = self.lines.pop_front() {
            out_string.push_str(&data.line);
        }
        self.size = 0;
        self.write_to_buffer(out, &out_string, lines_ends);
    }

    /// `write_to_file` plus `update_lines_ends_and_out_file_pos`
    /// (GCodeProcessor.cpp:626-634).
    fn write_to_buffer(&mut self, out: &mut String, out_string: &str, lines_ends: &mut Vec<usize>) {
        if out_string.is_empty() {
            return;
        }
        out.push_str(out_string);
        for (i, b) in out_string.bytes().enumerate() {
            if b == b'\n' {
                lines_ends.push(self.out_file_pos + i + 1);
            }
        }
        self.out_file_pos += out_string.len();
    }

    /// `ExportLines::synchronize_moves(result)`: remaps every move's
    /// `gcode_id` from the input file's line numbering to the output file's.
    fn synchronize_moves(&self, result: &mut GCodeProcessorResult) {
        let mut it = 0usize;
        for move_vertex in result.moves.iter_mut() {
            while it < self.gcode_lines_map.len()
                && self.gcode_lines_map[it].0 < move_vertex.gcode_id as usize
            {
                it += 1;
            }
            if it < self.gcode_lines_map.len() && self.gcode_lines_map[it].0 == move_vertex.gcode_id as usize
            {
                move_vertex.gcode_id = self.gcode_lines_map[it].1 as u32;
            }
        }
    }
}

// ---------------------------------------------------------------------------
// The per-line lambdas
// ---------------------------------------------------------------------------

/// Everything `run_post_process`'s lambdas read but never write: the reserved
/// tags, the printer kind, the layer count and the per-filament totals.
struct PostProcessCtx {
    disable_m73: bool,
    is_bbl_printer: bool,
    layer_id: u32,
    tag_first_line_m73: &'static str,
    tag_last_line_m73: &'static str,
    tag_estimated_printing_time: &'static str,
    tag_total_layer_number: &'static str,
    tag_print_time_sec: &'static str,
    tag_used_filament_length: &'static str,
    filament_mm: Vec<f64>,
    filament_cm3: Vec<f64>,
    filament_g: Vec<f64>,
    filament_cost: Vec<f64>,
    filament_total_g: f64,
    filament_total_cost: f64,
    /// The Normal/Stealth `(time, prepare_time, enabled)` triples the header
    /// lines are written from.
    machine_times: [(f32, f32, bool); TIME_MODE_COUNT],
}

impl PostProcessCtx {
    /// `format_line_M73_main(mask, percent, time)`.
    fn format_line_m73_main(&self, mask: &str, percent: i32, time: i32) -> String {
        if self.disable_m73 {
            return String::new();
        }
        fill_mask_2(mask, &percent.to_string(), &time.to_string())
    }

    /// `format_line_M73_stop_int(mask, time)`.
    fn format_line_m73_stop_int(&self, mask: &str, time: i32) -> String {
        if self.disable_m73 {
            return String::new();
        }
        fill_mask_1(mask, &time.to_string())
    }

    /// `format_line_M73_stop_float(mask, time)`. Upstream's version is *not*
    /// gated on `m_disable_m73`.
    fn format_line_m73_stop_float(&self, mask: &str, time: f32) -> String {
        fill_mask_1(mask, &format_time_float(time))
    }

    /// `process_placeholders(gcode_line)` (GCodeProcessor.cpp:1010-1077).
    ///
    /// Returns whether the line was consumed; the caller clears it when it was.
    fn process_placeholders(
        &self,
        gcode_line: &str,
        export_line: &mut ExportLines,
        last_exported_stop: &mut [i32; TIME_MODE_COUNT],
    ) -> bool {
        let mut processed = false;

        // "remove trailing '\n'": upstream drops the final character
        // unconditionally, whatever it is, and keeps a `\r` before it. A CRLF
        // file therefore never matches a placeholder here -- a quirk, kept.
        if gcode_line.is_empty() {
            return false;
        }
        let line = &gcode_line[..gcode_line.len() - 1];

        if line.len() > 1 {
            // `line.substr(1)`: drops the leading ';'.
            let line = &line[1..];
            if line == self.tag_first_line_m73 || line == self.tag_last_line_m73 {
                let is_first = line == self.tag_first_line_m73;
                for i in 0..TIME_MODE_COUNT {
                    let (time, _prepare, enabled) = self.machine_times[i];
                    if !enabled {
                        continue;
                    }
                    let main_mask = export_line.machines[i].line_m73_main_mask.clone();
                    let stop_mask = export_line.machines[i].line_m73_stop_mask.clone();
                    // "export pair <percent, remaining time>"
                    let text = self.format_line_m73_main(
                        &main_mask,
                        if is_first { 0 } else { 100 },
                        if is_first { time_in_minutes(time) } else { 0 },
                    );
                    export_line.append_line(&text, false);
                    processed = true;

                    // "export remaining time to next printer stop"
                    if is_first {
                        let first_stop = export_line.machines[i].stop_times.first().copied();
                        if let Some(stop) = first_stop {
                            let to_export_stop = time_in_minutes(stop.elapsed_time);
                            let text = self.format_line_m73_stop_int(&stop_mask, to_export_stop);
                            export_line.append_line(&text, false);
                            last_exported_stop[i] = to_export_stop;
                        }
                    }
                }
            } else if line == self.tag_estimated_printing_time {
                for i in 0..TIME_MODE_COUNT {
                    let (time, prepare, enabled) = self.machine_times[i];
                    if i == ETimeMode::Normal.index() || enabled {
                        let text = if !self.is_bbl_printer {
                            // "Orca: compatibility with klipper_estimator"
                            format!(
                                "; estimated printing time ({} mode) = {}\n",
                                if i == ETimeMode::Normal.index() {
                                    "normal"
                                } else {
                                    "silent"
                                },
                                get_time_dhms(time)
                            )
                        } else {
                            format!(
                                "; model printing time: {}; total estimated time: {}\n",
                                get_time_dhms(time - prepare),
                                get_time_dhms(time)
                            )
                        };
                        export_line.append_line(&text, false);
                    }
                }
                for i in 0..TIME_MODE_COUNT {
                    let (_time, prepare, enabled) = self.machine_times[i];
                    if i == ETimeMode::Normal.index() || enabled {
                        let text = format!(
                            "; estimated first layer printing time ({} mode) = {}\n",
                            if i == ETimeMode::Normal.index() {
                                "normal"
                            } else {
                                "silent"
                            },
                            get_time_dhms(prepare)
                        );
                        export_line.append_line(&text, false);
                        processed = true;
                    }
                }
            } else if line == self.tag_total_layer_number {
                // "Orca: write total layer number, this is used by Bambu
                // printers only as of now"
                let text = format!("; total layer number: {}\n", self.layer_id);
                export_line.append_line(&text, false);
                processed = true;
            }
        }

        processed
    }

    /// `process_used_filament(gcode_line)`: rewrites each `; filament used ...`
    /// footer line with the replay's own per-filament totals.
    fn process_used_filament(&self, gcode_line: &mut String) -> bool {
        // "Prefilter for parsing speed."
        let b = gcode_line.as_bytes();
        if b.len() < 8 || b[0] != b';' || b[1] != b' ' {
            return false;
        }
        if b[2] != b'f' && b[2] != b't' {
            return false;
        }

        fn process_tag(gcode_line: &mut String, tag: &str, values: &[f64]) -> bool {
            if !gcode_line.starts_with(tag) {
                return false;
            }
            let mut out = String::from(tag);
            for (i, v) in values.iter().enumerate() {
                if i == values.len() - 1 {
                    out.push_str(&format!(" {:.2}\n", v));
                } else {
                    out.push_str(&format!(" {:.2},", v));
                }
            }
            *gcode_line = out;
            true
        }

        // Upstream's `ret |= process_tag(...)` evaluates every arm.
        let mut ret = false;
        ret |= process_tag(gcode_line, FILAMENT_USED_MM_MASK, &self.filament_mm);
        ret |= process_tag(gcode_line, FILAMENT_USED_G_MASK, &self.filament_g);
        ret |= process_tag(gcode_line, TOTAL_FILAMENT_USED_G_MASK, &[self.filament_total_g]);
        ret |= process_tag(gcode_line, FILAMENT_USED_CM3_MASK, &self.filament_cm3);
        ret |= process_tag(gcode_line, FILAMENT_COST_MASK, &self.filament_cost);
        ret |= process_tag(gcode_line, TOTAL_FILAMENT_COST_MASK, &[self.filament_total_cost]);
        ret
    }

    /// `process_inline_placeholders(gcode_line)`.
    ///
    /// The same lambda [`GCodeProcessor::process_inline_placeholders`] already
    /// carried; here it reads the `filament_mm` vector this pass computed, which
    /// is what upstream's capture does.
    fn process_inline_placeholders(&self, gcode_line: &mut String) -> bool {
        let mut processed = false;

        let mut pos = gcode_line.find(self.tag_print_time_sec);
        while let Some(at) = pos {
            let print_time_sec = self.machine_times[ETimeMode::Normal.index()].0;
            let buf = format!("{:.2}", print_time_sec);
            gcode_line.replace_range(at..at + self.tag_print_time_sec.len(), &buf);
            processed = true;
            pos = gcode_line[at + buf.len()..]
                .find(self.tag_print_time_sec)
                .map(|p| p + at + buf.len());
        }

        let mut pos = gcode_line.find(self.tag_used_filament_length);
        while let Some(at) = pos {
            let total_filament_mm: f64 = self.filament_mm.iter().sum();
            // "Convert mm to m"
            let used_filament_length = total_filament_mm / 1000.0;
            let buf = format!("{:.2}", used_filament_length);
            gcode_line.replace_range(at..at + self.tag_used_filament_length.len(), &buf);
            processed = true;
            pos = gcode_line[at + buf.len()..]
                .find(self.tag_used_filament_length)
                .map(|p| p + at + buf.len());
        }

        processed
    }

    /// `process_line_move(g1_lines_counter)`: the `M73` progress pair and the
    /// `M73 C` remaining-time-to-next-stop line that belong after this move.
    #[allow(clippy::too_many_arguments)]
    fn process_line_move(
        &self,
        g1_lines_counter: usize,
        g1_times_cache_it: &mut [usize; TIME_MODE_COUNT],
        last_exported_main: &mut [(i32, i32); TIME_MODE_COUNT],
        last_exported_stop: &mut [i32; TIME_MODE_COUNT],
        export_line: &mut ExportLines,
    ) {
        for i in 0..TIME_MODE_COUNT {
            if !export_line.machines[i].enabled {
                continue;
            }
            let cache_len = export_line.machines[i].g1_times_cache.len();
            // "Skip all machine.g1_times_cache below g1_lines_counter."
            while g1_times_cache_it[i] < cache_len
                && (export_line.machines[i].g1_times_cache[g1_times_cache_it[i]].id as usize)
                    < g1_lines_counter
            {
                g1_times_cache_it[i] += 1;
            }
            if g1_times_cache_it[i] >= cache_len
                || (export_line.machines[i].g1_times_cache[g1_times_cache_it[i]].id as usize)
                    != g1_lines_counter
            {
                continue;
            }

            let it = g1_times_cache_it[i];
            let item = export_line.machines[i].g1_times_cache[it];
            let machine_time = export_line.machines[i].time;
            let main_mask = export_line.machines[i].line_m73_main_mask.clone();
            let stop_mask = export_line.machines[i].line_m73_stop_mask.clone();

            // "export pair <percent, remaining time>"
            let to_export_main = (
                (100.0 * item.elapsed_time / machine_time) as i32,
                time_in_minutes(machine_time - item.elapsed_time),
            );
            if last_exported_main[i] != to_export_main {
                let text = self.format_line_m73_main(&main_mask, to_export_main.0, to_export_main.1);
                export_line.append_line(&text, true);
                last_exported_main[i] = to_export_main;
            }

            // "export remaining time to next printer stop"
            let stop_times = export_line.machines[i].stop_times.clone();
            let it_stop = upper_bound_stop(&stop_times, item.elapsed_time);
            if it_stop >= stop_times.len() {
                continue;
            }
            let to_export_stop = time_in_minutes(stop_times[it_stop].elapsed_time - item.elapsed_time);
            if last_exported_stop[i] == to_export_stop {
                continue;
            }
            if to_export_stop > 0 {
                // Upstream re-tests the condition it has just taken; kept.
                if last_exported_stop[i] != to_export_stop {
                    let text = self.format_line_m73_stop_int(&stop_mask, to_export_stop);
                    export_line.append_line(&text, true);
                    last_exported_stop[i] = to_export_stop;
                }
            } else {
                let cache = &export_line.machines[i].g1_times_cache;
                let next_it = it + 1;
                let mut is_last = next_it >= cache.len();
                if next_it < cache.len() {
                    let next_item = cache[next_it];
                    let next_it_stop = upper_bound_stop(&stop_times, next_item.elapsed_time);
                    is_last |= next_it_stop != it_stop;

                    let time_float_str = format_time_float(time_in_last_minute(
                        stop_times[it_stop].elapsed_time - item.elapsed_time,
                    ));
                    let next_time_float_str = format_time_float(time_in_last_minute(
                        stop_times[it_stop].elapsed_time - next_item.elapsed_time,
                    ));
                    is_last |= time_float_str.parse::<f64>().unwrap_or(0.0) > 0.0
                        && next_time_float_str.parse::<f64>().unwrap_or(0.0) == 0.0;
                }

                if is_last {
                    let text = if it_stop == stop_times.len() - 1 {
                        self.format_line_m73_stop_int(&stop_mask, to_export_stop)
                    } else {
                        self.format_line_m73_stop_float(
                            &stop_mask,
                            time_in_last_minute(stop_times[it_stop].elapsed_time - item.elapsed_time),
                        )
                    };
                    export_line.append_line(&text, true);
                    last_exported_stop[i] = to_export_stop;
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// run_post_process
// ---------------------------------------------------------------------------

impl GCodeProcessor {
    /// `GCodeProcessor::run_post_process()`, rewriting `gcode` in place.
    ///
    /// Call it after [`Self::finalize`]: every figure it writes is only final
    /// then. It subsumes [`Self::substitute_inline_placeholders`], which is this
    /// pass's `process_inline_placeholders` lambda on its own.
    pub fn run_post_process(&mut self, gcode: &mut String) {
        let n = self.result.filaments_count;
        let mut filament_mm = vec![0.0f64; n];
        let mut filament_cm3 = vec![0.0f64; n];
        let mut filament_g = vec![0.0f64; n];
        let mut filament_cost = vec![0.0f64; n];
        let mut filament_total_g = 0.0f64;
        let mut filament_total_cost = 0.0f64;
        for (&id, &volume) in &self.result.print_statistics.total_volumes_per_extruder {
            // Upstream indexes `filament_mm[id]` unguarded; a file whose
            // `; filament:` count disagrees with its own volumes would be
            // out-of-bounds there, so the guard is ours.
            if id >= n {
                continue;
            }
            let diameter = self.result.filament_diameters[id] as f64;
            filament_mm[id] = volume / (std::f64::consts::PI * (0.5 * diameter) * (0.5 * diameter));
            filament_cm3[id] = volume * 0.001;
            filament_g[id] = filament_cm3[id] * self.result.filament_densities[id] as f64;
            filament_cost[id] = filament_g[id] * self.result.filament_costs[id] as f64 * 0.001;
            filament_total_g += filament_g[id];
            filament_total_cost += filament_cost[id];
        }

        let mut machine_times = [(0.0f32, 0.0f32, false); TIME_MODE_COUNT];
        for i in 0..TIME_MODE_COUNT {
            let m = &self.time_processor.machines[i];
            machine_times[i] = (m.time, m.prepare_time, m.enabled);
        }

        let ctx = PostProcessCtx {
            disable_m73: self.disable_m73,
            is_bbl_printer: self.is_bbl_printer,
            layer_id: self.layer_id,
            tag_first_line_m73: self.reserved_tag(ETags::FirstLineM73Placeholder),
            tag_last_line_m73: self.reserved_tag(ETags::LastLineM73Placeholder),
            tag_estimated_printing_time: self.reserved_tag(ETags::EstimatedPrintingTimePlaceholder),
            tag_total_layer_number: self.reserved_tag(ETags::TotalLayerNumberPlaceholder),
            tag_print_time_sec: self.reserved_tag(ETags::PrintTimeSecPlaceholder),
            tag_used_filament_length: self.reserved_tag(ETags::UsedFilamentLengthPlaceholder),
            filament_mm,
            filament_cm3,
            filament_g,
            filament_cost,
            filament_total_g,
            filament_total_cost,
            machine_times,
        };

        // "keeps track of last exported pair <percent, remaining time>"
        let mut last_exported_main = [(0i32, 0i32); TIME_MODE_COUNT];
        let mut last_exported_stop = [0i32; TIME_MODE_COUNT];
        for i in 0..TIME_MODE_COUNT {
            last_exported_main[i] = (0, time_in_minutes(ctx.machine_times[i].0));
            last_exported_stop[i] = time_in_minutes(ctx.machine_times[i].0);
        }

        let backtrace_enabled = self.result.backtrace_enabled;
        let mut skipped_preheat_insertion = false;
        let write_type = if backtrace_enabled {
            EWriteType::ByTime
        } else {
            EWriteType::BySize
        };
        let mut export_line = ExportLines::new(write_type, self.time_processor.machines.to_vec());

        // "Iterators for the normal and silent cached time estimate entry
        // recently processed, used by process_line_G1."
        let mut g1_times_cache_it = [0usize; TIME_MODE_COUNT];

        let mut lines_ends: Vec<usize> = Vec::new();
        let mut out = String::with_capacity(gcode.len());
        let mut g1_lines_counter = 0usize;
        let mut line_id = 0usize;
        // "In case there are multiple sources of backtracing, keeps track of the
        // longest backtrack time needed to flush the backtrace cache
        // accordingly."
        let max_backtrace_time = 120.0f32;

        let src = std::mem::take(gcode);
        let bytes = src.as_bytes();
        let mut it = 0usize;
        while it < bytes.len() {
            // Find end of line, then take the `\r` and/or `\n` with it, exactly
            // as upstream's buffered reader does.
            let mut it_end = it;
            while it_end < bytes.len() && bytes[it_end] != b'\r' && bytes[it_end] != b'\n' {
                it_end += 1;
            }
            if it_end < bytes.len() && bytes[it_end] == b'\r' {
                it_end += 1;
            }
            if it_end < bytes.len() && bytes[it_end] == b'\n' {
                it_end += 1;
            }
            let mut gcode_line = src[it..it_end].to_string();
            it = it_end;

            line_id += 1;
            let internal_g1_lines_counter = export_line.update(&gcode_line, line_id, g1_lines_counter);
            // "replace placeholder lines"
            let mut processed =
                ctx.process_placeholders(&gcode_line, &mut export_line, &mut last_exported_stop);
            if processed {
                gcode_line.clear();
            }
            if !processed {
                processed = ctx.process_used_filament(&mut gcode_line);
            }
            if !gcode_line.is_empty() {
                ctx.process_inline_placeholders(&mut gcode_line);
            }
            if !processed && !IS_TEMPORARY_DECORATION {
                if GCodeLine::cmd_is_str(&gcode_line, "G0") || GCodeLine::cmd_is_str(&gcode_line, "G1") {
                    export_line.append_line(&gcode_line, false);
                    // "add lines M73 where needed"
                    ctx.process_line_move(
                        g1_lines_counter,
                        &mut g1_times_cache_it,
                        &mut last_exported_main,
                        &mut last_exported_stop,
                        &mut export_line,
                    );
                    g1_lines_counter += 1;
                    gcode_line.clear();
                } else if GCodeLine::cmd_is_str(&gcode_line, "G2") || GCodeLine::cmd_is_str(&gcode_line, "G3")
                {
                    export_line.append_line(&gcode_line, false);
                    ctx.process_line_move(
                        g1_lines_counter + internal_g1_lines_counter as usize,
                        &mut g1_times_cache_it,
                        &mut last_exported_main,
                        &mut last_exported_stop,
                        &mut export_line,
                    );
                    g1_lines_counter += 1 + internal_g1_lines_counter as usize;
                    gcode_line.clear();
                } else if GCodeLine::cmd_is_str(&gcode_line, "G28") {
                    g1_lines_counter += 1;
                } else if backtrace_enabled && GCodeLine::cmd_starts_with(&gcode_line, "T") {
                    // not ported: `process_line_T`, the `M104` preheat
                    // insertion, which needs `ExportLines::insert_lines` and its
                    // backtracing window. Unreachable for every profile in the
                    // corpus (see the module doc); the line falls through
                    // unchanged below, and the file is reported once.
                    skipped_preheat_insertion = true;
                }
            }

            if !gcode_line.is_empty() {
                export_line.append_line(&gcode_line, false);
            }
            export_line.write(&mut out, 1.1 * max_backtrace_time, &mut lines_ends);
        }

        export_line.flush(&mut out, &mut lines_ends);

        self.result.lines_ends = lines_ends;
        export_line.synchronize_moves(&mut self.result);
        if skipped_preheat_insertion {
            self.result.warnings.push(super::result::SliceWarning {
                level: 1,
                msg: "G-code post-processing: the M104 preheat insertion (process_line_T) is \
                      not ported, so this file's tool changes carry no preheat lines"
                    .to_string(),
                error_code: String::new(),
                params: Vec::new(),
            });
        }
        *gcode = out;
    }
}
