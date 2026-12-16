//! Port of libslic3r/GCode/CoolingBuffer.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! A standalone G-code filter that controls print cooling. The G-code is
//! processed per layer: once a layer is collected, the fan start / stop commands
//! are edited into it and the extrusion moves are slowed down so the layer takes
//! at least `slow_down_layer_time` seconds.
//!
//! The slow-down engine is ported in full, including the two-stage strategy:
//! the *non-proportional* slow down, which equalises feedrates across extruders
//! by repeatedly lowering the fastest moves
//! ([`extruder_range_slow_down_non_proportional`] and
//! [`new_feedrate_to_reach_time_stretch`]), and the *proportional* fallback used
//! once every adjustable move already sits at the same feedrate.
//!
//! Not ported, and inert here: the
//! `;_SUPP_INTERFACE_FAN_*`, `;_INTERNAL_BRIDGE_FAN_*` and `;_IRONING_FAN_*`
//! role-based fan markers, which [`crate::gcode::export`] does not emit yet.
//! Their line types are still recognised so the markers are stripped rather
//! than leaked into the output.

use crate::gcode::gcode_writer::GCodeWriter;
use crate::point::Vec3f;
use crate::print_config::PrintConfig;

/// `CoolingLine::Type`.
mod line_type {
    pub const SET_TOOL: u32 = 1 << 0;
    pub const EXTRUDE_END: u32 = 1 << 1;
    pub const OVERHANG_FAN_START: u32 = 1 << 2;
    pub const OVERHANG_FAN_END: u32 = 1 << 3;
    pub const G0: u32 = 1 << 4;
    pub const G1: u32 = 1 << 5;
    pub const ADJUSTABLE: u32 = 1 << 6;
    pub const EXTERNAL_PERIMETER: u32 = 1 << 7;
    /// The line sets a feedrate.
    pub const HAS_F: u32 = 1 << 8;
    pub const WIPE: u32 = 1 << 9;
    pub const G4: u32 = 1 << 10;
    pub const G92: u32 = 1 << 11;
    pub const G2: u32 = 1 << 12;
    pub const G3: u32 = 1 << 13;
    pub const FORCE_RESUME_FAN: u32 = 1 << 14;
    pub const SUPPORT_INTERFACE_FAN_START: u32 = 1 << 15;
    pub const SUPPORT_INTERFACE_FAN_END: u32 = 1 << 16;
    pub const INTERNAL_BRIDGE_FAN_START: u32 = 1 << 17;
    pub const INTERNAL_BRIDGE_FAN_END: u32 = 1 << 18;
    pub const IRONING_FAN_START: u32 = 1 << 19;
    pub const IRONING_FAN_END: u32 = 1 << 20;
}

use line_type as lt;

/// `FLT_MAX`, used as the "no minimum speed, so no bound on the slow down"
/// sentinel of `CoolingLine::time_max`.
const FLT_MAX: f32 = f32::MAX;

/// `struct CoolingLine`.
#[derive(Debug, Clone)]
struct CoolingLine {
    ty: u32,
    /// Start of this line in the G-code snippet, in bytes.
    line_start: usize,
    /// End of this line in the G-code snippet, in bytes.
    line_end: usize,
    /// XY Euclidian length of this segment.
    length: f32,
    /// Current feedrate, possibly adjusted.
    feedrate: f32,
    /// Current duration of this segment.
    time: f32,
    /// Maximum duration of this segment.
    time_max: f32,
    /// If marked with the "slowdown" flag, the line has been slowed down.
    slowdown: bool,
}

impl CoolingLine {
    fn new(ty: u32, line_start: usize, line_end: usize) -> Self {
        Self {
            ty,
            line_start,
            line_end,
            length: 0.,
            feedrate: 0.,
            time: 0.,
            time_max: 0.,
            slowdown: false,
        }
    }

    /// `CoolingLine::adjustable(slowdown_external_perimeters)`.
    fn adjustable_ext(&self, slowdown_external_perimeters: bool) -> bool {
        (self.ty & lt::ADJUSTABLE) != 0
            && ((self.ty & lt::EXTERNAL_PERIMETER) == 0 || slowdown_external_perimeters)
            && self.time < self.time_max
    }

    /// `CoolingLine::adjustable()`.
    fn adjustable(&self) -> bool {
        (self.ty & lt::ADJUSTABLE) != 0 && self.time < self.time_max
    }
}

/// `struct PerExtruderAdjustments`.
#[derive(Debug, Clone, Default)]
struct PerExtruderAdjustments {
    /// Extruder for which the G-code will be adjusted.
    extruder_id: u32,
    /// Is the cooling slow down logic enabled for this extruder's material?
    cooling_slow_down_enabled: bool,
    /// Slow down the print to `slow_down_min_speed` if the total layer time is
    /// below `slow_down_layer_time`.
    slow_down_layer_time: f32,
    /// Minimum print speed allowed for this extruder.
    slow_down_min_speed: f32,
    /// Orca: per-filament "don't slow down the outer wall".
    dont_slow_down_outer_wall: bool,

    lines: Vec<CoolingLine>,
    /// Number of adjustable lines, at the start of `lines`. Set by
    /// [`Self::sort_lines_by_decreasing_feedrate`].
    n_lines_adjustable: usize,
    /// Non-adjustable time of the lines from `n_lines_adjustable` on.
    time_non_adjustable: f32,
    /// Current total time for this extruder.
    time_total: f32,
    /// Maximum time for this extruder, when the maximum slow down is applied.
    time_maximum: f32,

    /// Temporaries for processing the slow down; both go from 0 to
    /// `n_lines_adjustable`.
    idx_line_begin: usize,
    idx_line_end: usize,
}

impl PerExtruderAdjustments {
    /// `PerExtruderAdjustments::elapsed_time_total()`.
    fn elapsed_time_total(&self) -> f32 {
        self.lines.iter().map(|l| l.time).sum()
    }

    /// `PerExtruderAdjustments::maximum_time_after_slowdown(slowdown_external_perimeters)`.
    fn maximum_time_after_slowdown(&self, slowdown_external_perimeters: bool) -> f32 {
        let mut time_total = 0.;
        for line in &self.lines {
            if line.adjustable_ext(slowdown_external_perimeters) {
                if line.time_max == FLT_MAX {
                    return FLT_MAX;
                }
                time_total += line.time_max;
            } else {
                time_total += line.time;
            }
        }
        time_total
    }

    /// `PerExtruderAdjustments::adjustable_time(slowdown_external_perimeters)`.
    fn adjustable_time(&self, slowdown_external_perimeters: bool) -> f32 {
        self.lines
            .iter()
            .filter(|l| l.adjustable_ext(slowdown_external_perimeters))
            .map(|l| l.time)
            .sum()
    }

    /// `PerExtruderAdjustments::slowdown_to_minimum_feedrate(slowdown_external_perimeters)`.
    fn slowdown_to_minimum_feedrate(&mut self, slowdown_external_perimeters: bool) -> f32 {
        let mut time_total = 0.;
        for line in &mut self.lines {
            if line.adjustable_ext(slowdown_external_perimeters) {
                debug_assert!(line.time_max >= 0. && line.time_max < FLT_MAX);
                line.slowdown = true;
                line.time = line.time_max;
                if line.time > 0. {
                    line.feedrate = line.length / line.time;
                }
            }
            time_total += line.time;
        }
        self.time_total = time_total;
        time_total
    }

    /// `PerExtruderAdjustments::slow_down_proportional(factor, slowdown_external_perimeters)`.
    fn slow_down_proportional(&mut self, factor: f32, slowdown_external_perimeters: bool) -> f32 {
        debug_assert!(factor >= 1.);
        let mut time_total = 0.;
        for line in &mut self.lines {
            if line.adjustable_ext(slowdown_external_perimeters) {
                line.slowdown = true;
                line.time = line.time_max.min(line.time * factor);
                if line.time > 0. {
                    line.feedrate = line.length / line.time;
                }
            }
            time_total += line.time;
        }
        self.time_total = time_total;
        time_total
    }

    /// `PerExtruderAdjustments::sort_lines_by_decreasing_feedrate()`: adjustable
    /// lines first, higher feedrate first.
    ///
    /// The comparator is upstream's verbatim, including the fact that it is not
    /// a strict weak ordering when both lines are adjustable and their feedrates
    /// are equal; `sort_by` with a total order on the same key is equivalent and
    /// avoids the UB C++'s `std::sort` risks here.
    fn sort_lines_by_decreasing_feedrate(&mut self) {
        self.lines.sort_by(|l1, l2| {
            let a1 = l1.adjustable();
            let a2 = l2.adjustable();
            if a1 == a2 {
                l2.feedrate
                    .partial_cmp(&l1.feedrate)
                    .unwrap_or(std::cmp::Ordering::Equal)
            } else if a1 {
                std::cmp::Ordering::Less
            } else {
                std::cmp::Ordering::Greater
            }
        });
        self.n_lines_adjustable = 0;
        while self.n_lines_adjustable < self.lines.len() && self.lines[self.n_lines_adjustable].adjustable() {
            self.n_lines_adjustable += 1;
        }
        self.time_non_adjustable = self.lines[self.n_lines_adjustable..].iter().map(|l| l.time).sum();
    }

    /// `PerExtruderAdjustments::time_stretch_when_slowing_down_to_feedrate(min_feedrate)`.
    fn time_stretch_when_slowing_down_to_feedrate(&self, min_feedrate: f32) -> f32 {
        let mut time_stretch = 0.;
        for line in &self.lines[..self.n_lines_adjustable] {
            if line.feedrate > min_feedrate {
                time_stretch += line.time * (line.feedrate / min_feedrate - 1.);
            }
        }
        time_stretch
    }

    /// `PerExtruderAdjustments::slow_down_to_feedrate(min_feedrate)`.
    fn slow_down_to_feedrate(&mut self, min_feedrate: f32) {
        let mut time_total = 0.;
        for i in 0..self.n_lines_adjustable {
            let line = &mut self.lines[i];
            if line.feedrate > min_feedrate {
                line.time *= (line.feedrate / min_feedrate).max(1.);
                line.feedrate = min_feedrate;
                line.slowdown = true;
            }
            time_total += line.time;
        }
        // Upstream only sums the adjustable prefix here, leaving
        // `time_non_adjustable` out of `time_total`; reproduced verbatim.
        self.time_total = time_total;
    }
}

/// `new_feedrate_to_reach_time_stretch(it_begin, it_end, min_feedrate, time_stretch, max_iter)`.
///
/// Iteratively solves for the feedrate that, applied to every adjustable move
/// currently faster than it, stretches the total time by exactly `time_stretch`.
fn new_feedrate_to_reach_time_stretch(
    adjs: &[&PerExtruderAdjustments],
    mut min_feedrate: f32,
    time_stretch: f32,
    max_iter: usize,
) -> f32 {
    let mut new_feedrate = min_feedrate;
    for _ in 0..max_iter {
        let mut nomin = 0.0f64;
        let mut denom = f64::from(time_stretch);
        for adj in adjs {
            for line in &adj.lines[..adj.n_lines_adjustable] {
                if line.feedrate > min_feedrate {
                    nomin += f64::from(line.time) * f64::from(line.feedrate);
                    denom += f64::from(line.time);
                }
            }
        }
        if denom < 0. {
            return min_feedrate;
        }
        new_feedrate = (nomin / denom) as f32;
        if new_feedrate < min_feedrate + f32::EPSILON {
            return new_feedrate;
        }
        // Some of the segments taken into account are now slower than
        // `new_feedrate`, which makes it lower than it should be. Re-run with a
        // higher `min_feedrate` so those segments drop out of the sum.
        let mut not_finished = false;
        'outer: for adj in adjs {
            for line in &adj.lines[..adj.n_lines_adjustable] {
                if line.feedrate > min_feedrate && line.feedrate < new_feedrate {
                    not_finished = true;
                    break 'outer;
                }
            }
        }
        if !not_finished {
            return new_feedrate;
        }
        min_feedrate = new_feedrate;
    }
    new_feedrate
}

/// `extruder_range_slow_down_non_proportional(it_begin, it_end, time_stretch)`.
///
/// Slow down a range of extruders to their layer time by repeatedly taking the
/// fastest still-adjustable feedrate down to the next one, so that all the
/// extruders end up with comparable feedrates rather than each being scaled by
/// the same factor.
fn extruder_range_slow_down_non_proportional(
    adjs: &mut [&mut PerExtruderAdjustments],
    mut time_stretch: f32,
) {
    // Find the next highest adjustable feedrate among the extruders.
    let mut feedrate = 0.0f32;
    for adj in adjs.iter_mut() {
        adj.idx_line_begin = 0;
        adj.idx_line_end = 0;
        if adj.idx_line_begin < adj.n_lines_adjustable && adj.lines[adj.idx_line_begin].feedrate > feedrate {
            feedrate = adj.lines[adj.idx_line_begin].feedrate;
        }
    }
    if feedrate <= 0. {
        return;
    }
    // Sort by slow_down_min_speed, maximum speed first.
    let mut order: Vec<usize> = (0..adjs.len()).collect();
    order.sort_by(|&a, &b| {
        adjs[b]
            .slow_down_min_speed
            .partial_cmp(&adjs[a].slow_down_min_speed)
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    const EPSILON: f32 = 1e-4;
    loop {
        // For each extruder, find the span of lines with a feedrate close to `feedrate`.
        for &i in &order {
            let adj = &mut adjs[i];
            adj.idx_line_end = adj.idx_line_begin;
            while adj.idx_line_end < adj.n_lines_adjustable
                && adj.lines[adj.idx_line_end].feedrate > feedrate - EPSILON
            {
                adj.idx_line_end += 1;
            }
        }
        // Find the next highest adjustable feedrate among the extruders.
        let mut feedrate_next = 0.0f32;
        for &i in &order {
            let adj = &adjs[i];
            if adj.idx_line_end < adj.n_lines_adjustable
                && adj.lines[adj.idx_line_end].feedrate > feedrate_next
            {
                feedrate_next = adj.lines[adj.idx_line_end].feedrate;
            }
        }
        // Slow down, limited by max(feedrate_next, slow_down_min_speed).
        let mut k = 0usize;
        while k < order.len() {
            let i = order[k];
            if adjs[i].slow_down_min_speed == 0. {
                // All the adjustable speeds are now lowered to the same speed
                // and the minimum speed is zero: finish proportionally.
                let mut time_adjustable = 0.;
                for &j in &order[k..] {
                    time_adjustable += adjs[j].adjustable_time(true);
                }
                if time_adjustable <= 0. {
                    return;
                }
                let rate = (time_adjustable + time_stretch) / time_adjustable;
                for &j in &order[k..].to_vec() {
                    adjs[j].slow_down_proportional(rate, true);
                }
                return;
            }
            let mut feedrate_limit = feedrate_next.max(adjs[i].slow_down_min_speed);
            let mut done = false;
            let mut time_stretch_max = 0.;
            for &j in &order[k..] {
                time_stretch_max += adjs[j].time_stretch_when_slowing_down_to_feedrate(feedrate_limit);
            }
            if time_stretch_max >= time_stretch {
                let slice: Vec<&PerExtruderAdjustments> = order[k..].iter().map(|&j| &*adjs[j]).collect();
                feedrate_limit = new_feedrate_to_reach_time_stretch(&slice, feedrate_limit, time_stretch, 20);
                done = true;
            } else {
                time_stretch -= time_stretch_max;
            }
            for &j in &order[k..].to_vec() {
                adjs[j].slow_down_to_feedrate(feedrate_limit);
            }
            if done {
                return;
            }
            // Skip the other extruders with nearly the same slow_down_min_speed,
            // as they have been processed already.
            let base = adjs[i].slow_down_min_speed;
            let mut next = k + 1;
            while next < order.len() && adjs[order[next]].slow_down_min_speed > base - EPSILON {
                next += 1;
            }
            k = next;
        }
        if feedrate_next == 0. {
            // There are no other extrusions available for slow down.
            break;
        }
        for &i in &order {
            adjs[i].idx_line_begin = adjs[i].idx_line_end;
        }
        feedrate = feedrate_next;
    }
}

/// `class CoolingBuffer`.
pub struct CoolingBuffer {
    /// G-code snippet cached for the support layers preceding an object layer.
    gcode: String,
    /// `X, Y, Z, E, F, I, J`.
    current_pos: [f32; 7],
    /// Current known fan speed, or -1 if not known yet.
    fan_speed: i32,
    additional_fan_speed: i32,
    current_fan_speed: i32,
    /// Printing extruder IDs, zero based.
    extruder_ids: Vec<u32>,
    /// Highest of `extruder_ids` plus 1.
    num_extruders: u32,
    toolchange_prefix: String,
    config: PrintConfig,
    current_extruder: u32,
    /// The owning writer's `full_gcode_comment` (upstream's static), taken at
    /// construction for the fan commands this buffer writes.
    full_gcode_comment: bool,
}

impl CoolingBuffer {
    /// `CoolingBuffer::CoolingBuffer(gcodegen)`.
    pub fn new(config: PrintConfig, writer: &GCodeWriter) -> Self {
        let mut out = Self {
            gcode: String::new(),
            current_pos: [0.; 7],
            fan_speed: -1,
            additional_fan_speed: -1,
            current_fan_speed: -1,
            extruder_ids: Vec::new(),
            num_extruders: 0,
            toolchange_prefix: writer.toolchange_prefix(),
            config,
            current_extruder: 0,
            full_gcode_comment: writer.full_gcode_comment,
        };
        out.reset(writer.get_position());
        for e in writer.extruders() {
            out.num_extruders = out.num_extruders.max(e.id() + 1);
            out.extruder_ids.push(e.id());
        }
        out
    }

    /// `CoolingBuffer::reset(position)`.
    pub fn reset(&mut self, position: crate::point::Vec3d) {
        self.current_pos = [0.; 7];
        self.current_pos[0] = position.x as f32;
        self.current_pos[1] = position.y as f32;
        self.current_pos[2] = position.z as f32;
        self.current_pos[4] = self.config.travel_speed() as f32;
        self.fan_speed = -1;
        self.additional_fan_speed = -1;
        self.current_fan_speed = -1;
    }

    /// `CoolingBuffer::set_current_extruder(extruder_id)`.
    pub fn set_current_extruder(&mut self, extruder_id: u32) {
        self.current_extruder = extruder_id;
    }

    /// `CoolingBuffer::process_layer(gcode, layer_id, flush)`.
    ///
    /// Support layers are accumulated until the object layer they belong to is
    /// handed over with `flush == true`; only then is the cool down computed,
    /// over the whole accumulated snippet.
    pub fn process_layer(&mut self, gcode: &str, layer_id: usize, flush: bool) -> String {
        // Upstream spells this as `if (m_gcode.empty()) m_gcode = std::move(gcode);
        // else m_gcode += gcode;` - a move-vs-append optimisation that is a plain
        // append here.
        self.gcode.push_str(gcode);
        if !flush {
            return String::new();
        }
        let source = std::mem::take(&mut self.gcode);
        let mut per_extruder_adjustments = self.parse_layer_gcode(&source);
        let layer_time_stretched = calculate_layer_slowdown(&mut per_extruder_adjustments);
        self.apply_layer_cooldown(&source, layer_id, layer_time_stretched, &per_extruder_adjustments)
    }

    fn get_at_f(&self, values: &[f64], id: u32) -> f32 {
        if values.is_empty() {
            0.
        } else {
            values[(id as usize).min(values.len() - 1)] as f32
        }
    }
    fn get_at_i(&self, values: &[i32], id: u32) -> i32 {
        if values.is_empty() {
            0
        } else {
            values[(id as usize).min(values.len() - 1)]
        }
    }
    fn get_at_b(&self, values: &[u8], id: u32) -> bool {
        !values.is_empty() && values[(id as usize).min(values.len() - 1)] != 0
    }

    /// `CoolingBuffer::parse_layer_gcode(gcode, current_pos)`.
    fn parse_layer_gcode(&mut self, gcode: &str) -> Vec<PerExtruderAdjustments> {
        let mut per_extruder_adjustments: Vec<PerExtruderAdjustments> =
            vec![PerExtruderAdjustments::default(); self.extruder_ids.len()];
        let mut map_extruder_to_adjustment = vec![0usize; self.num_extruders.max(1) as usize];
        for (i, &extruder_id) in self.extruder_ids.iter().enumerate() {
            let adj = &mut per_extruder_adjustments[i];
            adj.extruder_id = extruder_id;
            adj.cooling_slow_down_enabled =
                self.get_at_b(self.config.slow_down_for_layer_cooling(), extruder_id);
            adj.slow_down_layer_time = self.get_at_f(self.config.slow_down_layer_time(), extruder_id);
            adj.slow_down_min_speed = self.get_at_f(self.config.slow_down_min_speed(), extruder_id);
            adj.dont_slow_down_outer_wall =
                self.get_at_b(self.config.dont_slow_down_outer_wall(), extruder_id);
            map_extruder_to_adjustment[extruder_id as usize] = i;
        }

        let use_relative_e = self.config.use_relative_e_distances();
        let mut current_extruder = self.current_extruder;
        let mut cur = map_extruder_to_adjustment[current_extruder as usize];
        // Index of an existing `CoolingLine` of the current adjustment holding
        // the feedrate setting command for a sequence of extrusion moves.
        let mut active_speed_modifier: Option<usize> = None;
        // Orca: whether we had our first extrusion in this layer. Time of any
        // movement before it is excluded from the layer time.
        let mut layer_had_extrusion = false;

        let bytes = gcode.as_bytes();
        let mut pos = 0usize;
        while pos < bytes.len() {
            let line_start = pos;
            let mut end = pos;
            while end < bytes.len() && bytes[end] != b'\n' {
                end += 1;
            }
            let sline = &gcode[line_start..end];
            let line_end = if end < bytes.len() { end + 1 } else { end };
            pos = line_end;

            let mut line = CoolingLine::new(0, line_start, line_end);
            if sline.starts_with("G0 ") {
                line.ty = lt::G0;
            } else if sline.starts_with("G1 ") {
                line.ty = lt::G1;
            } else if sline.starts_with("G92 ") {
                line.ty = lt::G92;
            } else if sline.starts_with("G2 ") {
                line.ty = lt::G2;
            } else if sline.starts_with("G3 ") {
                line.ty = lt::G3;
            }

            if line.ty != 0 {
                let mut new_pos = self.current_pos;
                parse_axes(&sline[3..], &mut line, &mut new_pos, self.current_pos);

                let external_perimeter = sline.contains(";_EXTERNAL_PERIMETER");
                let wipe = sline.contains(";_WIPE");
                if external_perimeter {
                    line.ty |= lt::EXTERNAL_PERIMETER;
                }
                if wipe {
                    line.ty |= lt::WIPE;
                }
                let sets_speed = sline.contains(";_EXTRUDE_SET_SPEED");
                if sets_speed {
                    layer_had_extrusion = true;
                }
                // Orca: "don't slow down the outer wall" works by not marking
                // the external perimeter adjustable, so the slow down ignores it.
                let adjust_external =
                    !(per_extruder_adjustments[cur].dont_slow_down_outer_wall && external_perimeter);
                if sets_speed && !wipe && adjust_external {
                    line.ty |= lt::ADJUSTABLE;
                    active_speed_modifier = Some(per_extruder_adjustments[cur].lines.len());
                }
                if (line.ty & lt::G92) == 0 {
                    if use_relative_e {
                        // Reset the extruder accumulator.
                        self.current_pos[3] = 0.;
                    }
                    let mut dif = [0.0f32; 4];
                    for i in 0..4 {
                        dif[i] = new_pos[i] - self.current_pos[i];
                    }
                    // "BBS: support to calculate length of arc". `parse_axes`
                    // has already turned the relative `I`/`J` offsets into an
                    // absolute arc centre in `new_pos[5..7]`.
                    let dxy2 = if (line.ty & (lt::G2 | lt::G3)) != 0 {
                        let start = Vec3f::new(self.current_pos[0], self.current_pos[1], 0.);
                        let end = Vec3f::new(new_pos[0], new_pos[1], 0.);
                        let center = Vec3f::new(new_pos[5], new_pos[6], 0.);
                        let is_ccw = (line.ty & lt::G3) != 0;
                        let dxy =
                            crate::gcode::gcode_processor::arc::calc_arc_length(start, end, center, is_ccw);
                        dxy * dxy
                    } else {
                        dif[0] * dif[0] + dif[1] * dif[1]
                    };
                    let dxyz2 = dxy2 + dif[2] * dif[2];
                    if dxyz2 > 0. {
                        line.length = dxyz2.sqrt();
                    } else if dif[3].abs() > 0. {
                        line.length = dif[3].abs();
                    }
                    line.feedrate = new_pos[4];
                    if line.length > 0. && line.feedrate > 0. {
                        line.time = line.length / line.feedrate;
                    }
                    line.time_max = line.time;
                    if (line.ty & lt::ADJUSTABLE) != 0 || active_speed_modifier.is_some() {
                        let min_speed = per_extruder_adjustments[cur].slow_down_min_speed;
                        line.time_max = if min_speed == 0. {
                            FLT_MAX
                        } else {
                            line.time.max(line.length / min_speed)
                        };
                    }
                    if let Some(sm_idx) = active_speed_modifier {
                        let is_move = (line.ty & (lt::G1 | lt::G2 | lt::G3)) != 0;
                        if sm_idx < per_extruder_adjustments[cur].lines.len() && is_move {
                            // Inside a ";_EXTRUDE_SET_SPEED" block there must be
                            // no G1 Fxx entry: the block's speed modifier owns
                            // the feedrate, and accumulates the block's totals.
                            let sm = &mut per_extruder_adjustments[cur].lines[sm_idx];
                            sm.length += line.length;
                            sm.time += line.time;
                            if sm.time_max != FLT_MAX {
                                if line.time_max == FLT_MAX {
                                    sm.time_max = FLT_MAX;
                                } else {
                                    sm.time_max += line.time_max;
                                }
                            }
                            // Don't store this line.
                            line.ty = 0;
                        }
                    }
                }
                self.current_pos = new_pos;
            } else if sline.starts_with(";_EXTRUDE_END") {
                line.ty = lt::EXTRUDE_END;
                active_speed_modifier = None;
            } else if !self.toolchange_prefix.is_empty() && sline.starts_with(&self.toolchange_prefix) {
                let rest = &sline[self.toolchange_prefix.len()..];
                let digits: String = rest.chars().take_while(|c| c.is_ascii_digit()).collect();
                if let Ok(new_extruder) = digits.parse::<u32>() {
                    // Only change extruder when the number is meaningful: a user
                    // could supply an out of range index through custom G-code.
                    if (new_extruder as usize) < map_extruder_to_adjustment.len()
                        && new_extruder != current_extruder
                    {
                        line.ty = lt::SET_TOOL;
                        current_extruder = new_extruder;
                        cur = map_extruder_to_adjustment[current_extruder as usize];
                    }
                }
            } else if sline.starts_with(";_OVERHANG_FAN_START") {
                line.ty = lt::OVERHANG_FAN_START;
            } else if sline.starts_with(";_OVERHANG_FAN_END") {
                line.ty = lt::OVERHANG_FAN_END;
            } else if sline.starts_with(";_INTERNAL_BRIDGE_FAN_START") {
                line.ty = lt::INTERNAL_BRIDGE_FAN_START;
            } else if sline.starts_with(";_INTERNAL_BRIDGE_FAN_END") {
                line.ty = lt::INTERNAL_BRIDGE_FAN_END;
            } else if sline.starts_with(";_SUPP_INTERFACE_FAN_START") {
                line.ty = lt::SUPPORT_INTERFACE_FAN_START;
            } else if sline.starts_with(";_SUPP_INTERFACE_FAN_END") {
                line.ty = lt::SUPPORT_INTERFACE_FAN_END;
            } else if sline.starts_with(";_IRONING_FAN_START") {
                line.ty = lt::IRONING_FAN_START;
            } else if sline.starts_with(";_IRONING_FAN_END") {
                line.ty = lt::IRONING_FAN_END;
            } else if sline.starts_with("G4 ") {
                // Parse the wait time.
                line.ty = lt::G4;
                let t = find_param(sline, 'S', 3)
                    .or_else(|| find_param(sline, 'P', 3).map(|v| v * 0.001))
                    .unwrap_or(0.);
                line.time = t as f32;
                line.time_max = line.time;
            } else if sline.starts_with(";_FORCE_RESUME_FAN_SPEED") {
                line.ty = lt::FORCE_RESUME_FAN;
            }

            // Orca: exclude everything before this layer's first extrusion from
            // the layer time.
            if !layer_had_extrusion {
                line.time = 0.;
                line.time_max = 0.;
            }

            if line.ty != 0 {
                per_extruder_adjustments[cur].lines.push(line);
            }
        }

        per_extruder_adjustments
    }

    /// `CoolingBuffer::apply_layer_cooldown(gcode, layer_id, layer_time, per_extruder_adjustments)`.
    ///
    /// Ported: the fan speed selection (`close_fan_the_first_x_layers`, the
    /// `slow_down_layer_time` / `fan_cooling_layer_time` interpolation, the
    /// `full_fan_speed_layer` ramp), all four role-based fan markers
    /// (`;_OVERHANG_FAN_*`, `;_INTERNAL_BRIDGE_FAN_*`, `;_SUPP_INTERFACE_FAN_*`,
    /// `;_IRONING_FAN_*`) with upstream's deferred application, and the feedrate
    /// rewriting / cooling-marker stripping of the source lines.
    fn apply_layer_cooldown(
        &mut self,
        gcode: &str,
        layer_id: usize,
        layer_time: f32,
        per_extruder_adjustments: &[PerExtruderAdjustments],
    ) -> String {
        // First sort the adjustment lines of the multiple extruders by their
        // position in the source G-code.
        let mut lines: Vec<&CoolingLine> = per_extruder_adjustments
            .iter()
            .flat_map(|a| a.lines.iter())
            .collect();
        lines.sort_by_key(|l| l.line_start);

        let mut new_gcode = String::with_capacity(gcode.len() * 2);
        let mut overhang_fan_control = false;
        #[allow(unused_assignments)]
        let mut overhang_fan_speed = 0i32;
        // ORCA: separate internal-bridge / support-interface / ironing fan
        // speeds. Each is "-1 disables", and the internal bridge additionally
        // falls back to the overhang fan for backwards compatibility -- which is
        // exactly what the accuracy fixtures' `internal_bridge_fan_speed = -1`
        // selects, so that default is not a no-op.
        // Declared without an initialiser: both arms of the
        // `close_fan_the_first_x_layers` test below assign all six.
        let mut internal_bridge_fan_control: bool;
        let mut internal_bridge_fan_speed: i32;
        let supp_interface_fan_control: bool;
        let supp_interface_fan_speed: i32;
        let ironing_fan_control: bool;
        let ironing_fan_speed: i32;

        let flavor = self.config.gcode_flavor();
        let full_gcode_comment = self.full_gcode_comment;
        let set_fan =
            |speed: i32| GCodeWriter::set_fan_flavor(flavor, speed.max(0) as u32, full_gcode_comment);

        // `change_extruder_set_fan`, inlined for the single call site.
        let e = self.current_extruder;
        let fan_min_speed = self.get_at_f(self.config.fan_min_speed(), e);
        let mut fan_speed_new = if self.get_at_b(self.config.reduce_fan_stop_start_freq(), e) {
            fan_min_speed
        } else {
            0.
        };
        let additional_fan_speed_new = self.get_at_i(self.config.additional_cooling_fan_speed(), e);
        let mut close_fan_the_first_x_layers = self.get_at_i(self.config.close_fan_the_first_x_layers(), e);
        let full_fan_speed_layer = self.get_at_i(self.config.full_fan_speed_layer(), e);
        if close_fan_the_first_x_layers <= 0 && full_fan_speed_layer > 0 {
            // When ramping the fan up from `close_fan_the_first_x_layers` to
            // `full_fan_speed_layer`, force the former above zero so there is a
            // zero fan speed at least on the first layer.
            close_fan_the_first_x_layers = 1;
        }
        if layer_id as i32 >= close_fan_the_first_x_layers {
            let fan_max_speed = self.get_at_f(self.config.fan_max_speed(), e);
            let slow_down_layer_time = self.get_at_f(self.config.slow_down_layer_time(), e);
            let fan_cooling_layer_time = self.get_at_f(self.config.fan_cooling_layer_time(), e);
            // BBS: always enable the fan speed interpolation by layer time.
            if layer_time < slow_down_layer_time {
                // Layer time very short: enable the fan at full throttle.
                fan_speed_new = fan_max_speed;
            } else if layer_time < fan_cooling_layer_time {
                // Layer time quite short: interpolate.
                let t = f64::from(layer_time - slow_down_layer_time)
                    / f64::from(fan_cooling_layer_time - slow_down_layer_time);
                fan_speed_new = ((t * f64::from(fan_min_speed) + (1. - t) * f64::from(fan_max_speed)).floor()
                    + 0.5) as f32;
            }
            overhang_fan_speed = self.get_at_i(self.config.overhang_fan_speed(), e);
            if (layer_id as i32) + 1 < full_fan_speed_layer {
                let factor = (layer_id as i32 + 1 - close_fan_the_first_x_layers) as f32
                    / (full_fan_speed_layer - close_fan_the_first_x_layers) as f32;
                fan_speed_new = (fan_speed_new * factor + 0.5).floor().clamp(0., 255.);
                overhang_fan_speed = ((overhang_fan_speed as f32 * factor + 0.5) as i32).clamp(0, 255);
            }
            overhang_fan_control = overhang_fan_speed as f32 > fan_speed_new;

            supp_interface_fan_speed = self.get_at_i(self.config.support_material_interface_fan_speed(), e);
            supp_interface_fan_control = supp_interface_fan_speed >= 0;

            internal_bridge_fan_speed = self.get_at_i(self.config.internal_bridge_fan_speed(), e);
            internal_bridge_fan_control = internal_bridge_fan_speed >= 0;
            // ORCA: -1, the default, means "use the overhang fan settings".
            if internal_bridge_fan_speed < 0 {
                internal_bridge_fan_speed = overhang_fan_speed;
                internal_bridge_fan_control = overhang_fan_control;
            }

            ironing_fan_speed = self.get_at_i(self.config.ironing_fan_speed(), e);
            ironing_fan_control = ironing_fan_speed >= 0;
        } else {
            fan_speed_new = 0.;
            overhang_fan_speed = 0;
            supp_interface_fan_control = false;
            supp_interface_fan_speed = 0;
            internal_bridge_fan_control = false;
            internal_bridge_fan_speed = 0;
            ironing_fan_control = false;
            ironing_fan_speed = 0;
        }
        if !overhang_fan_control {
            overhang_fan_speed = 0;
        }
        let fan_speed_new = fan_speed_new as i32;
        let mut need_set_fan = false;
        if fan_speed_new != self.fan_speed {
            self.fan_speed = fan_speed_new;
            need_set_fan = true;
        }
        if additional_fan_speed_new != self.additional_fan_speed {
            self.additional_fan_speed = additional_fan_speed_new;
        }

        let mut pos = 0usize;
        // `int current_feedrate = 0` (CoolingBuffer.cpp:820): the last `F` value
        // this layer actually wrote, in mm/min, so a line asking for the same one
        // can drop its `F` word. See [`Self::rewrite_motion_line`].
        let mut current_feedrate = 0i32;
        // `std::unordered_map<int, bool> fan_speed_change_requests`: which
        // role-based fan is currently asking for its own speed.
        //
        // Two things matter here and both are upstream's. The request is
        // *deferred*: it is recorded when the marker is seen and applied after
        // that line's own text has been written, so a `;_OVERHANG_FAN_END`
        // immediately followed by a `;_OVERHANG_FAN_START` collapses into a
        // single `M106` instead of two. And when several requests are live at
        // once the ladder below picks exactly one, in this order: overhang,
        // internal bridge, support interface, ironing, force-resume, base.
        let (mut req_overhang, mut req_internal_bridge) = (false, false);
        let (mut req_supp_interface, mut req_ironing) = (false, false);
        let mut req_force_resume = false;
        // Divergence kept from before this change: upstream's
        // `change_extruder_set_fan(true)` writes the layer's base fan speed into
        // `new_gcode` before the loop begins, i.e. ahead of the layer-change
        // G-code; this port writes it at the first cooling line instead. Only
        // the `M106`'s position in the layer preamble differs.
        let mut need_set_base_fan = need_set_fan;
        need_set_fan = false;
        for line in lines {
            if line.line_start > pos {
                new_gcode.push_str(&gcode[pos..line.line_start]);
            }
            if need_set_base_fan {
                new_gcode.push_str(&set_fan(self.fan_speed));
                self.current_fan_speed = self.fan_speed;
                need_set_base_fan = false;
            }
            let src = &gcode[line.line_start..line.line_end];
            if line.ty & lt::OVERHANG_FAN_START != 0 {
                if overhang_fan_control && !req_overhang {
                    req_overhang = true;
                    need_set_fan = true;
                }
            } else if line.ty & lt::OVERHANG_FAN_END != 0 {
                if overhang_fan_control {
                    req_overhang = false;
                }
                need_set_fan = true;
            } else if line.ty & lt::INTERNAL_BRIDGE_FAN_START != 0 {
                if internal_bridge_fan_control && !req_internal_bridge {
                    req_internal_bridge = true;
                    need_set_fan = true;
                }
            } else if line.ty & lt::INTERNAL_BRIDGE_FAN_END != 0 {
                if internal_bridge_fan_control {
                    req_internal_bridge = false;
                }
                need_set_fan = true;
            } else if line.ty & lt::SUPPORT_INTERFACE_FAN_START != 0 {
                if supp_interface_fan_control && !req_supp_interface {
                    req_supp_interface = true;
                    need_set_fan = true;
                }
            } else if line.ty & lt::SUPPORT_INTERFACE_FAN_END != 0 && req_supp_interface {
                if supp_interface_fan_control {
                    req_supp_interface = false;
                }
                need_set_fan = true;
            } else if line.ty & lt::IRONING_FAN_START != 0 {
                if ironing_fan_control && !req_ironing {
                    req_ironing = true;
                    need_set_fan = true;
                }
            } else if line.ty & lt::IRONING_FAN_END != 0 && req_ironing {
                if ironing_fan_control {
                    req_ironing = false;
                }
                need_set_fan = true;
            } else if line.ty & lt::FORCE_RESUME_FAN != 0 {
                if self.fan_speed != -1
                    && !(req_overhang || req_internal_bridge || req_supp_interface || req_ironing)
                {
                    req_force_resume = true;
                    need_set_fan = true;
                }
            } else if line.ty & lt::EXTRUDE_END != 0 {
                // The marker itself is dropped from the output.
            } else if line.ty & (lt::ADJUSTABLE | lt::EXTERNAL_PERIMETER | lt::WIPE | lt::HAS_F) != 0 {
                rewrite_motion_line(&mut new_gcode, src, line, &mut current_feedrate);
            } else {
                new_gcode.push_str(src);
            }
            if need_set_fan {
                // Upstream updates `m_current_fan_speed` in the four role arms
                // only: the force-resume arm restores what it holds and the base
                // arm deliberately leaves it alone, so a `;_FORCE_RESUME_FAN`
                // after a plain fan change still resumes the last *role* speed.
                if req_overhang {
                    new_gcode.push_str(&set_fan(overhang_fan_speed));
                    self.current_fan_speed = overhang_fan_speed;
                } else if req_internal_bridge {
                    new_gcode.push_str(&set_fan(internal_bridge_fan_speed));
                    self.current_fan_speed = internal_bridge_fan_speed;
                } else if req_supp_interface {
                    new_gcode.push_str(&set_fan(supp_interface_fan_speed));
                    self.current_fan_speed = supp_interface_fan_speed;
                } else if req_ironing {
                    new_gcode.push_str(&set_fan(ironing_fan_speed));
                    self.current_fan_speed = ironing_fan_speed;
                } else if req_force_resume && self.current_fan_speed != -1 {
                    new_gcode.push_str(&set_fan(self.current_fan_speed));
                    req_force_resume = false;
                } else {
                    new_gcode.push_str(&set_fan(self.fan_speed));
                }
                need_set_fan = false;
            }
            pos = line.line_end;
        }
        if pos < gcode.len() {
            new_gcode.push_str(&gcode[pos..]);
        }
        new_gcode
    }
}

/// `CoolingBuffer::calculate_layer_slowdown(per_extruder_adjustments)`.
fn calculate_layer_slowdown(per_extruder_adjustments: &mut [PerExtruderAdjustments]) -> f32 {
    // Only take entries which are adjustable (cooling enabled and non-zero
    // stretchable time); collect the total print time of the rest.
    let mut elapsed_time_total0 = 0.0f32;
    let mut by_slowdown_time: Vec<usize> = Vec::new();
    for (i, adj) in per_extruder_adjustments.iter_mut().enumerate() {
        adj.time_total = adj.elapsed_time_total();
        adj.time_maximum = adj.maximum_time_after_slowdown(true);
        if adj.cooling_slow_down_enabled && !adj.lines.is_empty() {
            by_slowdown_time.push(i);
            // Sorts the lines, and sets `time_non_adjustable`.
            adj.sort_lines_by_decreasing_feedrate();
        } else {
            elapsed_time_total0 += adj.elapsed_time_total();
        }
    }
    by_slowdown_time.sort_by(|&a, &b| {
        per_extruder_adjustments[a]
            .slow_down_layer_time
            .partial_cmp(&per_extruder_adjustments[b].slow_down_layer_time)
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    for k in 0..by_slowdown_time.len() {
        // The current adjusted elapsed time over the not yet finalised extruders.
        let mut total = elapsed_time_total0;
        for &i in &by_slowdown_time[k..] {
            total += per_extruder_adjustments[i].time_total;
        }
        // Upstream's 0.1% slack on the target layer time.
        let slow_down_layer_time = per_extruder_adjustments[by_slowdown_time[k]].slow_down_layer_time * 1.001;
        if total <= slow_down_layer_time {
            // Sum the maximum slow down time as if everything, including the
            // external perimeters, were slowed down.
            let mut max_time = elapsed_time_total0;
            for &i in &by_slowdown_time[k..] {
                max_time += per_extruder_adjustments[i].time_maximum;
            }
            if max_time > slow_down_layer_time {
                let idxs: Vec<usize> = by_slowdown_time[k..].to_vec();
                let mut refs = collect_disjoint_mut(per_extruder_adjustments, &idxs);
                extruder_range_slow_down_non_proportional(&mut refs, slow_down_layer_time - total);
            } else {
                // Slow down to the maximum possible.
                for &i in &by_slowdown_time[k..] {
                    per_extruder_adjustments[i].slowdown_to_minimum_feedrate(true);
                }
            }
        }
        elapsed_time_total0 += per_extruder_adjustments[by_slowdown_time[k]].elapsed_time_total();
    }

    elapsed_time_total0
}

/// Borrow the entries of `all` named by the (strictly increasing, unique)
/// indices in `idxs` mutably at the same time.
fn collect_disjoint_mut<'a>(
    all: &'a mut [PerExtruderAdjustments],
    idxs: &[usize],
) -> Vec<&'a mut PerExtruderAdjustments> {
    debug_assert!(idxs.windows(2).all(|w| w[0] < w[1]));
    let mut out: Vec<&mut PerExtruderAdjustments> = Vec::with_capacity(idxs.len());
    let mut rest = all;
    let mut consumed = 0usize;
    for &i in idxs {
        let (_, tail) = rest.split_at_mut(i - consumed);
        let (head, tail) = tail.split_first_mut().expect("index in range");
        out.push(head);
        consumed = i + 1;
        rest = tail;
    }
    out
}

/// The axis-word scanner of `parse_layer_gcode`: `X Y Z` -> 0..2, `E` -> 3,
/// `F` -> 4 (converted from mm/min to mm/s), `I`/`J` -> 5/6 (relative to the
/// current XY, since they are an arc centre offset).
fn parse_axes(rest: &str, line: &mut CoolingLine, new_pos: &mut [f32; 7], current_pos: [f32; 7]) {
    let b = rest.as_bytes();
    let mut i = 0usize;
    loop {
        while i < b.len() && (b[i] == b' ' || b[i] == b'\t') {
            i += 1;
        }
        if i >= b.len() || b[i] == b';' {
            break;
        }
        let axis = match b[i] {
            c @ b'X'..=b'Z' => Some((c - b'X') as usize),
            b'E' => Some(3),
            b'F' => Some(4),
            b'I' => Some(5),
            b'J' => Some(6),
            _ => None,
        };
        if let Some(axis) = axis {
            let start = i + 1;
            let mut j = start;
            while j < b.len() && b[j] != b' ' && b[j] != b'\t' && b[j] != b';' {
                j += 1;
            }
            // `atof` stops at the first character it cannot use and yields 0 on
            // no conversion; `parse` is stricter, so fall back to 0.
            let v: f32 = rest[start..j].parse().unwrap_or(0.);
            new_pos[axis] = v;
            if axis == 4 {
                // Convert mm/min to mm/sec.
                new_pos[4] /= 60.;
                if (line.ty & lt::G92) == 0 {
                    // This G0/G1 line sets the feedrate; the mark is used to
                    // reduce duplicate F calls.
                    line.ty |= lt::HAS_F;
                }
            } else if axis == 5 || axis == 6 {
                // BBS: the arc centre is relative to the current position.
                new_pos[axis] += current_pos[axis - 5];
            }
        }
        // Skip this word.
        while i < b.len() && b[i] != b' ' && b[i] != b'\t' {
            i += 1;
        }
    }
}

/// `atof(sline.c_str() + pos + 1)` for a single named parameter.
fn find_param(sline: &str, name: char, from: usize) -> Option<f64> {
    let idx = sline[from..].find(name)? + from;
    let rest = &sline[idx + 1..];
    let end = rest
        .find(|c: char| !(c.is_ascii_digit() || c == '.' || c == '-' || c == '+'))
        .unwrap_or(rest.len());
    rest[..end].parse().ok()
}

/// `CoolingBuffer::apply_layer_cooldown`'s `TYPE_ADJUSTABLE | TYPE_EXTERNAL_PERIMETER
/// | TYPE_WIPE | TYPE_HAS_F` arm (CoolingBuffer.cpp:898-976).
///
/// This is where OrcaSlicer's output loses its redundant `F` words, and it is the
/// reason the ground truth has bare `G1 X.. Y..` travels and bare `G1 Z..` lifts
/// where every writer in `gcode_writer.rs` emits an `F`: the writer always writes
/// one, and the cooling buffer takes it back out when it repeats the value the
/// layer is already running at. Four outcomes, in upstream's order:
///
/// * the feedrate is unchanged *and* the line either carries a speed modifier or
///   does not move the head -> the whole line goes, comment included;
/// * the feedrate is unchanged on a line that does move -> only the `F` word
///   goes, and if nothing but `G0`/`G1` would be left the line goes too;
/// * the line is being slowed down -> the `F` value is overwritten;
/// * otherwise -> the line is emitted without its comment and becomes the new
///   current feedrate.
///
/// `src` is the whole source line including its newline, as upstream's
/// `[line_start, line_end)` is.
fn rewrite_motion_line(new_gcode: &mut String, src: &str, line: &CoolingLine, current_feedrate: &mut i32) {
    use std::fmt::Write as _;
    let b = src.as_bytes();
    // "Find the start of a comment, or roll to the end of line."
    let mut end = src.find(';').unwrap_or(src.len());
    // "Find the 'F' word." `strstr(line_start + 2, " F") + 2`, which upstream
    // asserts is non-null; a line carrying any of these types always has one.
    let fpos = src.get(2..).and_then(|t| t.find(" F")).map(|i| i + 2 + 2);
    // Modify the F word of the current G-code line.
    let mut modify = false;
    // Remove the F word from the current G-code line.
    let mut remove = false;
    let new_feedrate: i32 = if line.slowdown {
        (60. * f64::from(line.feedrate) + 0.5).floor() as i32
    } else {
        fpos.map_or(0, |p| atoi(&src[p..]))
    };
    if new_feedrate == *current_feedrate {
        if line.ty & (lt::ADJUSTABLE | lt::EXTERNAL_PERIMETER | lt::WIPE) != 0 || line.length == 0. {
            // "Feedrate does not change and this line does not move the print
            // head. Skip the complete G-code line including the G-code comment."
            end = src.len();
        } else {
            // "Remove the feedrate from the G0/G1 line. The G-code line may
            // become empty!"
            remove = true;
        }
    } else if line.slowdown {
        // "The F value will be overwritten."
        modify = true;
    } else {
        // "The F value is different from current_feedrate, but not slowed down,
        // thus the G-code line will not be modified. Emit the line without the
        // comment."
        new_gcode.push_str(&src[..end]);
        *current_feedrate = new_feedrate;
    }
    if modify || remove {
        let fpos = fpos.expect("a line of one of these types carries an F word");
        if modify {
            // "Replace the feedrate."
            new_gcode.push_str(&src[..fpos]);
            *current_feedrate = new_feedrate;
            let _ = write!(new_gcode, "{current_feedrate}");
        } else {
            // "Remove the feedrate word." Roll the pointer back before the `F`,
            // over the whitespace that separated it.
            let mut f = fpos - 2;
            while f > 0 && (b[f] == b' ' || b[f] == b'\t') {
                f -= 1;
            }
            if f == 1 && b[0] == b'G' && (b[1] == b'1' || b[1] == b'0') {
                // BBS: only "G1" or "G0" would remain after removing the `F`
                // part, so do not save it.
            } else {
                // "Append up to the F word, without the trailing whitespace."
                new_gcode.push_str(&src[..=f]);
            }
        }
        // "Skip the non-whitespaces of the F parameter up [to] the comment or
        // end of line."
        let mut p = fpos;
        while p != end && b[p] != b' ' && b[p] != b';' && b[p] != b'\n' {
            p += 1;
        }
        if p < end {
            // "The G-code line is not empty yet. Emit the rest of it."
            new_gcode.push_str(&src[p..end]);
        } else if remove && new_gcode == "G1" {
            // "The G-code line only contained the F word, now it is empty.
            // Remove it completely including the comments." Upstream compares the
            // *whole* accumulated buffer to "G1", so this only ever fires on the
            // very first line of a layer; kept as it stands.
            new_gcode.truncate(new_gcode.len() - 2);
            end = src.len();
        }
    }
    // "Process the rest of the line."
    if end < src.len() {
        if line.ty & (lt::ADJUSTABLE | lt::EXTERNAL_PERIMETER | lt::WIPE) != 0 {
            // "Process comments, remove ";_EXTRUDE_SET_SPEED",
            // ";_EXTERNAL_PERIMETER", ";_WIPE"."
            let mut comment = src[end..].replace(";_EXTRUDE_SET_SPEED", "");
            if line.ty & lt::EXTERNAL_PERIMETER != 0 {
                comment = comment.replace(";_EXTERNAL_PERIMETER", "");
            }
            if line.ty & lt::WIPE != 0 {
                comment = comment.replace(";_WIPE", "");
            }
            new_gcode.push_str(&comment);
        } else {
            // "Just attach the rest of the source line."
            new_gcode.push_str(&src[end..]);
        }
    }
}

/// `atoi`: the leading optionally-signed decimal run, or 0.
fn atoi(s: &str) -> i32 {
    let t = s.trim_start();
    let end = t
        .char_indices()
        .position(|(i, c)| !(c.is_ascii_digit() || (i == 0 && (c == '-' || c == '+'))))
        .unwrap_or(t.len());
    t[..end].parse().unwrap_or(0)
}

/// Replace the `F` word of a motion line with `new_feedrate`, and strip the
/// cooling markers from its comment. The feedrate is written as an integer,
/// matching upstream's `sprintf("%d", int(current_feedrate))`.
fn rewrite_feedrate(src: &str, new_feedrate: f32) -> String {
    let stripped = strip_cooling_markers(src);
    let trimmed = stripped.trim_end_matches('\n');
    let mut out = String::with_capacity(trimmed.len() + 12);
    let mut wrote_f = false;
    for (i, word) in trimmed.split(' ').enumerate() {
        if i > 0 {
            out.push(' ');
        }
        if word.starts_with('F') && !wrote_f {
            let _ = std::fmt::Write::write_fmt(&mut out, format_args!("F{}", new_feedrate as i32));
            wrote_f = true;
        } else {
            out.push_str(word);
        }
    }
    if !wrote_f {
        let _ = std::fmt::Write::write_fmt(&mut out, format_args!(" F{}", new_feedrate as i32));
    }
    out.push('\n');
    out
}

/// Remove `;_EXTRUDE_SET_SPEED`, `;_EXTERNAL_PERIMETER` and `;_WIPE` from a line.
fn strip_cooling_markers(src: &str) -> String {
    src.replace(";_EXTRUDE_SET_SPEED", "")
        .replace(";_EXTERNAL_PERIMETER", "")
        .replace(";_WIPE", "")
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `rewrite_motion_line`'s four outcomes. The expectations are the shapes
    /// the ground truth carries: `M4_P4_*.gcode` has 408 bare `G1 F<n>` lines
    /// where this port used to write 932, and every `G1 X.. Y..` travel and
    /// `G1 Z..` lift that repeats the running feedrate is bare.
    #[test]
    fn a_repeated_feedrate_loses_its_f_word() {
        fn run(
            src: &str,
            ty: u32,
            length: f32,
            feedrate: f32,
            slowdown: bool,
            mut cur: i32,
        ) -> (String, i32) {
            let line = CoolingLine {
                ty,
                line_start: 0,
                line_end: src.len(),
                length,
                feedrate,
                time: 0.,
                time_max: 0.,
                slowdown,
            };
            let mut out = String::new();
            rewrite_motion_line(&mut out, src, &line, &mut cur);
            (out, cur)
        }

        // 1. A new feedrate: the line survives, its comment does not, and it
        //    becomes the current feedrate.
        let (out, cur) = run(
            "G1 X10 Y20 F9000 ; travel\n",
            lt::G1 | lt::HAS_F,
            22.3,
            150.,
            false,
            0,
        );
        assert_eq!(out, "G1 X10 Y20 F9000 ; travel\n");
        assert_eq!(cur, 9000);

        // 2. The same feedrate on a line that moves: the `F` word goes, the move
        //    stays, and the feedrate is unchanged.
        let (out, cur) = run("G1 X10 Y20 F9000\n", lt::G1 | lt::HAS_F, 22.3, 150., false, 9000);
        assert_eq!(out, "G1 X10 Y20\n");
        assert_eq!(cur, 9000);
        // The same on a bare Z lift, which is the other shape the oracle shows.
        let (out, _) = run("G1 Z.8 F9000\n", lt::G1 | lt::HAS_F, 0.4, 150., false, 9000);
        assert_eq!(out, "G1 Z.8\n");

        // 3. The same feedrate on a line that does *not* move: the whole line
        //    goes, including the comment. This is the redundant `G1 F<n>`.
        let (out, _) = run(
            "G1 F9000 ; nothing new\n",
            lt::G1 | lt::HAS_F,
            0.,
            150.,
            false,
            9000,
        );
        assert_eq!(out, "");

        // 4. A slowed-down line: the `F` value is overwritten with
        //    `floor(60 * feedrate + 0.5)` and the cooling markers go with the
        //    comment.
        let (out, cur) = run(
            "G1 X10 Y20 E.5 F1800 ;_EXTRUDE_SET_SPEED\n",
            lt::ADJUSTABLE | lt::G1 | lt::HAS_F,
            22.3,
            12.5,
            true,
            9000,
        );
        assert_eq!(out, "G1 X10 Y20 E.5 F750 \n");
        assert_eq!(cur, 750);

        // A speed-modifier line whose feedrate has not changed goes entirely,
        // marker and all, even though it moves.
        let (out, _) = run(
            "G1 X10 Y20 E.5 F1800 ;_EXTRUDE_SET_SPEED\n",
            lt::ADJUSTABLE | lt::G1 | lt::HAS_F,
            22.3,
            30.,
            false,
            1800,
        );
        assert_eq!(out, "");
    }

    fn adj(times: &[(f32, f32, f32)], min_speed: f32) -> PerExtruderAdjustments {
        // (length, feedrate, time_max_factor)
        let mut a = PerExtruderAdjustments {
            cooling_slow_down_enabled: true,
            slow_down_layer_time: 100.,
            slow_down_min_speed: min_speed,
            ..Default::default()
        };
        for &(length, feedrate, time_max) in times {
            a.lines.push(CoolingLine {
                ty: lt::ADJUSTABLE | lt::G1,
                line_start: 0,
                line_end: 0,
                length,
                feedrate,
                time: length / feedrate,
                time_max,
                slowdown: false,
            });
        }
        a
    }

    /// A buffer whose fan ladder is fully open: no closed first layers, no ramp,
    /// a base fan of 40% and an overhang fan of 100%.
    fn fan_buffer(internal_bridge: i32, ironing: i32) -> CoolingBuffer {
        use crate::config::ConfigOption;
        let mut cfg = PrintConfig::default();
        let set = |cfg: &mut PrintConfig, k: &str, v: ConfigOption| {
            assert!(cfg.set_option(k, v), "unknown key {k}");
        };
        set(
            &mut cfg,
            "close_fan_the_first_x_layers",
            ConfigOption::Ints {
                values: vec![0],
                nullable: false,
            },
        );
        set(
            &mut cfg,
            "full_fan_speed_layer",
            ConfigOption::Ints {
                values: vec![0],
                nullable: false,
            },
        );
        set(
            &mut cfg,
            "fan_min_speed",
            ConfigOption::Floats {
                values: vec![40.],
                nullable: false,
            },
        );
        set(
            &mut cfg,
            "fan_max_speed",
            ConfigOption::Floats {
                values: vec![40.],
                nullable: false,
            },
        );
        set(
            &mut cfg,
            "reduce_fan_stop_start_freq",
            ConfigOption::Bools {
                values: vec![1],
                nullable: false,
            },
        );
        set(
            &mut cfg,
            "overhang_fan_speed",
            ConfigOption::Ints {
                values: vec![100],
                nullable: false,
            },
        );
        set(
            &mut cfg,
            "internal_bridge_fan_speed",
            ConfigOption::Ints {
                values: vec![internal_bridge],
                nullable: false,
            },
        );
        set(
            &mut cfg,
            "ironing_fan_speed",
            ConfigOption::Ints {
                values: vec![ironing],
                nullable: false,
            },
        );
        let writer = GCodeWriter::new();
        let mut buf = CoolingBuffer::new(cfg, &writer);
        // A bare `GCodeWriter` has no extruders; `parse_layer_gcode` indexes its
        // per-extruder table by id, so register the one this test prints with.
        buf.extruder_ids = vec![0];
        buf.num_extruders = 1;
        buf
    }

    /// Every `M106 S<n>` in the emitted G-code, as the 0..255 value it carries.
    fn fan_values(gcode: &str) -> Vec<i32> {
        gcode
            .lines()
            .filter_map(|l| l.strip_prefix("M106 S"))
            .filter_map(|rest| rest.split_whitespace().next())
            .filter_map(|v| v.parse::<f32>().ok())
            .map(|v| v.round() as i32)
            .collect()
    }

    const INTERNAL_BRIDGE_LAYER: &str = "\
;_INTERNAL_BRIDGE_FAN_START
G1 X10 Y0 E1 F1800
;_INTERNAL_BRIDGE_FAN_END
G1 X20 Y0 E1 F1800
";

    const IRONING_LAYER: &str = "\
;_IRONING_FAN_START
G1 X10 Y0 E1 F1800
;_IRONING_FAN_END
G1 X20 Y0 E1 F1800
";

    /// `internal_bridge_fan_speed` reaches the output: the default `-1` falls
    /// back to the overhang fan (100), and an explicit 20 is used instead.
    #[test]
    fn internal_bridge_fan_speed_drives_the_m106_over_an_internal_bridge() {
        // 255 * 100 / 100 = 255 is the overhang fan; 255 * 40 / 100 = 102 the base.
        let fallback = fan_values(&fan_buffer(-1, -1).process_layer(INTERNAL_BRIDGE_LAYER, 5, true));
        let explicit = fan_values(&fan_buffer(20, -1).process_layer(INTERNAL_BRIDGE_LAYER, 5, true));
        assert!(
            fallback.contains(&255),
            "-1 should fall back to the overhang fan: {fallback:?}"
        );
        assert!(
            !explicit.contains(&255) && explicit.contains(&51),
            "an explicit 20% should be used instead of the overhang fan: {explicit:?}"
        );
    }

    /// `ironing_fan_speed` reaches the output: `-1` disables the marker entirely
    /// (the base fan keeps running), a non-negative value sets its own speed.
    #[test]
    fn ironing_fan_speed_drives_the_m106_over_an_ironing_pass() {
        let off = fan_values(&fan_buffer(-1, -1).process_layer(IRONING_LAYER, 5, true));
        let on = fan_values(&fan_buffer(-1, 60).process_layer(IRONING_LAYER, 5, true));
        assert!(
            off.iter().all(|&v| v == 102),
            "ironing_fan_speed = -1 should leave the base fan alone: {off:?}"
        );
        // 255 * 60 / 100 = 153.
        assert!(
            on.contains(&153),
            "ironing_fan_speed = 60 should set its own fan speed: {on:?}"
        );
    }

    #[test]
    fn elapsed_and_adjustable_time() {
        let a = adj(&[(100., 50., 10.), (100., 25., 10.)], 10.);
        // 2 s + 4 s
        assert!((a.elapsed_time_total() - 6.).abs() < 1e-5);
        assert!((a.adjustable_time(true) - 6.).abs() < 1e-5);
    }

    #[test]
    fn slowdown_to_minimum_feedrate_uses_time_max() {
        let mut a = adj(&[(100., 50., 10.), (100., 25., 8.)], 10.);
        let total = a.slowdown_to_minimum_feedrate(true);
        assert!((total - 18.).abs() < 1e-5);
        assert!(a.lines.iter().all(|l| l.slowdown));
        assert!((a.lines[0].feedrate - 10.).abs() < 1e-5);
    }

    #[test]
    fn slow_down_proportional_is_clamped_by_time_max() {
        let mut a = adj(&[(100., 50., 3.), (100., 25., 100.)], 10.);
        // 2 s and 4 s; a factor of 4 would give 8 s and 16 s, but the first line
        // is capped at its 3 s time_max.
        let total = a.slow_down_proportional(4., true);
        assert!((a.lines[0].time - 3.).abs() < 1e-5);
        assert!((a.lines[1].time - 16.).abs() < 1e-5);
        assert!((total - 19.).abs() < 1e-5);
    }

    #[test]
    fn sort_lines_by_decreasing_feedrate_puts_adjustables_first() {
        let mut a = adj(&[(100., 20., 100.), (100., 60., 100.), (100., 40., 100.)], 10.);
        // Make the middle line non-adjustable by exhausting its time_max.
        a.lines[1].time_max = a.lines[1].time;
        a.sort_lines_by_decreasing_feedrate();
        assert_eq!(a.n_lines_adjustable, 2);
        assert!(a.lines[0].feedrate > a.lines[1].feedrate);
        assert!(!a.lines[2].adjustable());
    }

    #[test]
    fn external_perimeters_are_excluded_when_asked() {
        let mut a = adj(&[(100., 50., 100.)], 10.);
        a.lines[0].ty |= lt::EXTERNAL_PERIMETER;
        assert!(a.lines[0].adjustable_ext(true));
        assert!(!a.lines[0].adjustable_ext(false));
    }

    #[test]
    fn time_stretch_when_slowing_down_to_feedrate() {
        let mut a = adj(&[(100., 50., 100.)], 10.);
        a.sort_lines_by_decreasing_feedrate();
        // 2 s at 50 mm/s; at 25 mm/s it becomes 4 s, a stretch of 2 s.
        assert!((a.time_stretch_when_slowing_down_to_feedrate(25.) - 2.).abs() < 1e-5);
    }

    #[test]
    fn calculate_layer_slowdown_stretches_a_fast_layer() {
        // One extruder, 1 s of extrusion, a 10 s minimum layer time, a 5 mm/s
        // minimum speed: the layer can be stretched to 20 s, so it lands on 10 s.
        let mut a = adj(&[(100., 100., 20.)], 5.);
        a.slow_down_layer_time = 10.;
        let mut all = vec![a];
        let total = calculate_layer_slowdown(&mut all);
        assert!(
            (total - 10.01).abs() < 0.05,
            "expected ~10 s (with upstream's 0.1% slack), got {total}"
        );
        assert!(all[0].lines[0].slowdown);
    }

    #[test]
    fn calculate_layer_slowdown_leaves_a_slow_layer_alone() {
        let mut a = adj(&[(100., 5., 100.)], 1.);
        a.slow_down_layer_time = 10.;
        let mut all = vec![a];
        let total = calculate_layer_slowdown(&mut all);
        assert!((total - 20.).abs() < 1e-4, "already above the threshold: {total}");
        assert!(!all[0].lines[0].slowdown);
    }

    #[test]
    fn parse_axes_reads_the_words_and_converts_the_feedrate() {
        let mut line = CoolingLine::new(super::lt::G1, 0, 0);
        let mut new_pos = [0.0f32; 7];
        parse_axes("X10 Y20 E1.5 F1800", &mut line, &mut new_pos, [0.; 7]);
        assert_eq!(new_pos[0], 10.);
        assert_eq!(new_pos[1], 20.);
        assert_eq!(new_pos[3], 1.5);
        assert_eq!(new_pos[4], 30., "1800 mm/min is 30 mm/s");
        assert!(line.ty & super::lt::HAS_F != 0);
    }

    #[test]
    fn strip_and_rewrite() {
        assert_eq!(
            strip_cooling_markers("G1 F1800;_EXTRUDE_SET_SPEED\n"),
            "G1 F1800\n"
        );
        assert_eq!(rewrite_feedrate("G1 F1800\n", 900.), "G1 F900\n");
        assert_eq!(
            rewrite_feedrate("G1 X10 Y0 E1 ; perimeter\n", 900.),
            "G1 X10 Y0 E1 ; perimeter F900\n",
            "a line with no F word gets one appended"
        );
    }

    #[test]
    fn find_param_reads_g4_dwells() {
        assert_eq!(find_param("G4 S2.5", 'S', 3), Some(2.5));
        assert_eq!(find_param("G4 P500", 'P', 3), Some(500.));
        assert_eq!(find_param("G4 S2", 'P', 3), None);
    }
}
