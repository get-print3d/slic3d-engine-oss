//! The trapezoidal motion planner of libslic3r/GCode/GCodeProcessor.cpp
//! (OrcaSlicer v2.3.2): `Trapezoid`, `TimeBlock`, `TimeMachine`,
//! `TimeProcessor` and the forward / reverse planner passes.
//!
//! This is a firmware simulation: every G0/G1/G2/G3 becomes a [`TimeBlock`]
//! with an entry / cruise / exit feedrate profile; once
//! [`Planner::REFRESH_THRESHOLD`] blocks have accumulated the queue is planned
//! (forward pass, reverse pass, trapezoid recalculation) and the times of all
//! but the last [`Planner::QUEUE_SIZE`] blocks are accumulated.

use crate::extrusion_role::{ExtrusionRole, EXTRUSION_ROLE_COUNT};
use crate::gcode::custom_gcode;
use crate::gcode::gcode_processor::config::MachineEnvelopeConfig;
use crate::gcode::gcode_processor::result::{EMoveType, MOVE_TYPE_COUNT, TIME_MODE_COUNT};
use crate::point::Vec3f;

/// `DEFAULT_ACCELERATION` (Prusa Firmware 1_75mm_MK2).
pub const DEFAULT_ACCELERATION: f32 = 1500.0;
/// `DEFAULT_RETRACT_ACCELERATION`.
pub const DEFAULT_RETRACT_ACCELERATION: f32 = 1500.0;
/// `DEFAULT_TRAVEL_ACCELERATION`.
pub const DEFAULT_TRAVEL_ACCELERATION: f32 = 1250.0;

/// `TimeProcessor::Planner`.
pub struct Planner;

impl Planner {
    /// Size of the firmware planner queue.
    pub const QUEUE_SIZE: usize = 64;
    /// The number of accumulated blocks after which the queue is planned.
    pub const REFRESH_THRESHOLD: usize = Planner::QUEUE_SIZE * 4;
}

#[inline]
fn sqr(v: f32) -> f32 {
    v * v
}

/// `estimated_acceleration_distance`.
#[inline]
pub fn estimated_acceleration_distance(initial_rate: f32, target_rate: f32, acceleration: f32) -> f32 {
    if acceleration == 0.0 {
        0.0
    } else {
        (sqr(target_rate) - sqr(initial_rate)) / (2.0 * acceleration)
    }
}

/// `intersection_distance`.
#[inline]
pub fn intersection_distance(initial_rate: f32, final_rate: f32, acceleration: f32, distance: f32) -> f32 {
    if acceleration == 0.0 {
        0.0
    } else {
        (2.0 * acceleration * distance - sqr(initial_rate) + sqr(final_rate)) / (4.0 * acceleration)
    }
}

/// `speed_from_distance`.
#[inline]
pub fn speed_from_distance(initial_feedrate: f32, distance: f32, acceleration: f32) -> f32 {
    // to avoid invalid negative numbers due to numerical errors
    let value = f32::max(0.0, sqr(initial_feedrate) + 2.0 * acceleration * distance);
    value.sqrt()
}

/// Maximum allowable speed at this point when `target_velocity` must be
/// reachable using `acceleration` within `distance`.
#[inline]
pub fn max_allowable_speed(acceleration: f32, target_velocity: f32, distance: f32) -> f32 {
    let value = f32::max(0.0, sqr(target_velocity) - 2.0 * acceleration * distance);
    value.sqrt()
}

/// `acceleration_time_from_distance`.
#[inline]
pub fn acceleration_time_from_distance(initial_feedrate: f32, distance: f32, acceleration: f32) -> f32 {
    if acceleration != 0.0 {
        (speed_from_distance(initial_feedrate, distance, acceleration) - initial_feedrate) / acceleration
    } else {
        0.0
    }
}

/// `GCodeProcessor::FeedrateProfile`, mm/s.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FeedrateProfile {
    pub entry: f32,
    pub cruise: f32,
    pub exit: f32,
}

/// `GCodeProcessor::Trapezoid`.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Trapezoid {
    /// mm
    pub accelerate_until: f32,
    /// mm
    pub decelerate_after: f32,
    /// mm/s
    pub cruise_feedrate: f32,
}

impl Trapezoid {
    #[inline]
    pub fn acceleration_time(&self, entry_feedrate: f32, acceleration: f32) -> f32 {
        acceleration_time_from_distance(entry_feedrate, self.accelerate_until, acceleration)
    }
    #[inline]
    pub fn cruise_time(&self) -> f32 {
        if self.cruise_feedrate != 0.0 {
            self.cruise_distance() / self.cruise_feedrate
        } else {
            0.0
        }
    }
    #[inline]
    pub fn deceleration_time(&self, distance: f32, acceleration: f32) -> f32 {
        acceleration_time_from_distance(
            self.cruise_feedrate,
            distance - self.decelerate_after,
            -acceleration,
        )
    }
    #[inline]
    pub fn cruise_distance(&self) -> f32 {
        self.decelerate_after - self.accelerate_until
    }
}

/// `GCodeProcessor::TimeBlock::Flags`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct TimeBlockFlags {
    pub recalculate: bool,
    pub nominal_length: bool,
    pub prepare_stage: bool,
}

/// `GCodeProcessor::TimeBlock`.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct TimeBlock {
    pub move_type: EMoveType,
    pub role: ExtrusionRole,
    pub g1_line_id: u32,
    pub remaining_internal_g1_lines: u32,
    pub layer_id: u32,
    /// mm
    pub distance: f32,
    /// mm/s^2
    pub acceleration: f32,
    /// mm/s
    pub max_entry_speed: f32,
    /// mm/s
    pub safe_feedrate: f32,
    pub flags: TimeBlockFlags,
    pub feedrate_profile: FeedrateProfile,
    pub trapezoid: Trapezoid,
}

impl TimeBlock {
    /// `TimeBlock::calculate_trapezoid()`.
    pub fn calculate_trapezoid(&mut self) {
        self.trapezoid.cruise_feedrate = self.feedrate_profile.cruise;

        let mut accelerate_distance = f32::max(
            0.0,
            estimated_acceleration_distance(
                self.feedrate_profile.entry,
                self.feedrate_profile.cruise,
                self.acceleration,
            ),
        );
        let decelerate_distance = f32::max(
            0.0,
            estimated_acceleration_distance(
                self.feedrate_profile.cruise,
                self.feedrate_profile.exit,
                -self.acceleration,
            ),
        );
        let mut cruise_distance = self.distance - accelerate_distance - decelerate_distance;

        // Not enough space to reach the nominal feedrate: no cruising, use
        // intersection_distance() to find where to abort acceleration.
        if cruise_distance < 0.0 {
            accelerate_distance = intersection_distance(
                self.feedrate_profile.entry,
                self.feedrate_profile.exit,
                self.acceleration,
                self.distance,
            )
            .clamp(0.0, self.distance);
            cruise_distance = 0.0;
            self.trapezoid.cruise_feedrate = speed_from_distance(
                self.feedrate_profile.entry,
                accelerate_distance,
                self.acceleration,
            );
        }

        self.trapezoid.accelerate_until = accelerate_distance;
        self.trapezoid.decelerate_after = accelerate_distance + cruise_distance;
    }

    /// `TimeBlock::time()`.
    pub fn time(&self) -> f32 {
        self.trapezoid
            .acceleration_time(self.feedrate_profile.entry, self.acceleration)
            + self.trapezoid.cruise_time()
            + self.trapezoid.deceleration_time(self.distance, self.acceleration)
    }
}

/// `TimeMachine::State`. `axis_feedrate` / `abs_axis_feedrate` are
/// `AxisCoords`, i.e. `std::array<double, 4>` upstream.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct State {
    /// mm/s
    pub feedrate: f32,
    /// mm/s
    pub safe_feedrate: f32,
    /// mm/s per X-Y-Z-E axis (X-Y hold the in-plane feedrate for G2/G3)
    pub axis_feedrate: [f64; 4],
    /// mm/s
    pub abs_axis_feedrate: [f64; 4],
    /// unit vector of the enter speed in x-y-z space
    pub enter_direction: Vec3f,
    /// unit vector of the exit speed in x-y-z space
    pub exit_direction: Vec3f,
}

/// `TimeMachine::CustomGCodeTime`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CustomGCodeTime {
    pub needed: bool,
    pub cache: f32,
    pub times: Vec<(custom_gcode::Type, f32)>,
}

/// `TimeMachine::G1LinesCacheItem`.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct G1LinesCacheItem {
    pub id: u32,
    pub remaining_internal_g1_lines: u32,
    pub elapsed_time: f32,
}

/// `TimeMachine::StopTime`.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct StopTime {
    pub g1_line_id: u32,
    pub elapsed_time: f32,
}

/// `GCodeProcessor::TimeMachine`: one firmware simulation (Normal or Stealth).
#[derive(Debug, Clone, PartialEq)]
pub struct TimeMachine {
    pub enabled: bool,
    /// mm/s^2
    pub acceleration: f32,
    /// hard limit for the acceleration, to which the firmware will clamp
    pub max_acceleration: f32,
    pub retract_acceleration: f32,
    pub max_retract_acceleration: f32,
    pub travel_acceleration: f32,
    pub max_travel_acceleration: f32,
    pub extrude_factor_override_percentage: f32,
    /// s
    pub time: f32,
    pub stop_times: Vec<StopTime>,
    pub line_m73_main_mask: String,
    pub line_m73_stop_mask: String,
    pub curr: State,
    pub prev: State,
    pub gcode_time: CustomGCodeTime,
    pub blocks: Vec<TimeBlock>,
    pub g1_times_cache: Vec<G1LinesCacheItem>,
    pub moves_time: [f32; MOVE_TYPE_COUNT],
    pub roles_time: [f32; EXTRUSION_ROLE_COUNT],
    pub layers_time: Vec<f32>,
    /// BBS: prepare stage time before printing the model (start G-code)
    pub prepare_time: f32,
}

impl Default for TimeMachine {
    fn default() -> Self {
        let mut m = TimeMachine {
            enabled: false,
            acceleration: 0.0,
            max_acceleration: 0.0,
            retract_acceleration: 0.0,
            max_retract_acceleration: 0.0,
            travel_acceleration: 0.0,
            max_travel_acceleration: 0.0,
            extrude_factor_override_percentage: 1.0,
            time: 0.0,
            stop_times: Vec::new(),
            line_m73_main_mask: String::new(),
            line_m73_stop_mask: String::new(),
            curr: State::default(),
            prev: State::default(),
            gcode_time: CustomGCodeTime::default(),
            blocks: Vec::new(),
            g1_times_cache: Vec::new(),
            moves_time: [0.0; MOVE_TYPE_COUNT],
            roles_time: [0.0; EXTRUSION_ROLE_COUNT],
            layers_time: Vec::new(),
            prepare_time: 0.0,
        };
        m.reset();
        m
    }
}

impl TimeMachine {
    /// `TimeMachine::reset()`. The M73 masks are *not* reset (they are set once
    /// in the `GCodeProcessor` constructor, before `reset()` is called).
    pub fn reset(&mut self) {
        self.enabled = false;
        self.acceleration = 0.0;
        self.max_acceleration = 0.0;
        self.retract_acceleration = 0.0;
        self.max_retract_acceleration = 0.0;
        self.travel_acceleration = 0.0;
        self.max_travel_acceleration = 0.0;
        self.extrude_factor_override_percentage = 1.0;
        self.time = 0.0;
        self.stop_times.clear();
        self.curr = State::default();
        self.prev = State::default();
        self.gcode_time = CustomGCodeTime::default();
        self.blocks.clear();
        self.g1_times_cache.clear();
        self.moves_time = [0.0; MOVE_TYPE_COUNT];
        self.roles_time = [0.0; EXTRUSION_ROLE_COUNT];
        self.layers_time.clear();
        self.prepare_time = 0.0;
    }

    /// Simulates the firmware `st_synchronize()` call.
    pub fn simulate_st_synchronize(&mut self, additional_time: f32) {
        if !self.enabled {
            return;
        }
        self.calculate_time(0, additional_time);
    }

    /// `TimeMachine::calculate_time(keep_last_n_blocks, additional_time)`.
    pub fn calculate_time(&mut self, keep_last_n_blocks: usize, additional_time: f32) {
        if !self.enabled || self.blocks.len() < 2 {
            return;
        }
        debug_assert!(keep_last_n_blocks <= self.blocks.len());

        // forward_pass
        for i in 0..self.blocks.len() - 1 {
            let (prev_slice, curr_slice) = self.blocks.split_at_mut(i + 1);
            planner_forward_pass_kernel(&mut prev_slice[i], &mut curr_slice[0]);
        }

        // reverse_pass
        for i in (1..self.blocks.len()).rev() {
            let (curr_slice, next_slice) = self.blocks.split_at_mut(i);
            planner_reverse_pass_kernel(&mut curr_slice[i - 1], &mut next_slice[0]);
        }

        recalculate_trapezoids(&mut self.blocks);

        let n_blocks_process = self.blocks.len() - keep_last_n_blocks;
        for i in 0..n_blocks_process {
            let block = self.blocks[i];
            let mut block_time = block.time();
            if i == 0 {
                block_time += additional_time;
            }

            self.time += block_time;
            self.gcode_time.cache += block_time;
            // BBS: don't count travel of the start G-code into the travel time
            if !block.flags.prepare_stage || block.move_type != EMoveType::Travel {
                self.moves_time[block.move_type.index()] += block_time;
            }
            self.roles_time[block.role.index()] += block_time;
            let layer_id = block.layer_id as usize;
            if layer_id >= self.layers_time.len() {
                self.layers_time.resize(layer_id, 0.0);
            }
            self.layers_time[layer_id - 1] += block_time;
            if block.flags.prepare_stage {
                self.prepare_time += block_time;
            }
            self.g1_times_cache.push(G1LinesCacheItem {
                id: block.g1_line_id,
                remaining_internal_g1_lines: block.remaining_internal_g1_lines,
                elapsed_time: self.time,
            });
            // update times for remaining time to printer stop placeholders
            let pos = self
                .stop_times
                .partition_point(|t| t.g1_line_id < block.g1_line_id);
            if pos < self.stop_times.len() && self.stop_times[pos].g1_line_id == block.g1_line_id {
                self.stop_times[pos].elapsed_time = self.time;
            }
        }

        if keep_last_n_blocks != 0 {
            self.blocks.drain(..n_blocks_process);
        } else {
            self.blocks.clear();
        }
    }
}

/// `planner_forward_pass_kernel`.
fn planner_forward_pass_kernel(prev: &mut TimeBlock, curr: &mut TimeBlock) {
    // If the previous block is an acceleration block, but it is not long enough
    // to complete the full speed change within the block, we need to adjust the
    // entry speed accordingly.
    if !prev.flags.nominal_length && prev.feedrate_profile.entry < curr.feedrate_profile.entry {
        let entry_speed = f32::min(
            curr.feedrate_profile.entry,
            max_allowable_speed(-prev.acceleration, prev.feedrate_profile.entry, prev.distance),
        );
        // Check for junction speed change
        if curr.feedrate_profile.entry != entry_speed {
            curr.feedrate_profile.entry = entry_speed;
            curr.flags.recalculate = true;
        }
    }
}

/// `planner_reverse_pass_kernel`.
fn planner_reverse_pass_kernel(curr: &mut TimeBlock, next: &mut TimeBlock) {
    // If entry speed is already at the maximum entry speed, no need to recheck.
    if curr.feedrate_profile.entry != curr.max_entry_speed {
        if !curr.flags.nominal_length && curr.max_entry_speed > next.feedrate_profile.entry {
            curr.feedrate_profile.entry = f32::min(
                curr.max_entry_speed,
                max_allowable_speed(-curr.acceleration, next.feedrate_profile.entry, curr.distance),
            );
        } else {
            curr.feedrate_profile.entry = curr.max_entry_speed;
        }
        curr.flags.recalculate = true;
    }
}

/// `recalculate_trapezoids`.
fn recalculate_trapezoids(blocks: &mut [TimeBlock]) {
    for i in 0..blocks.len() {
        if i == 0 {
            continue;
        }
        // curr = blocks[i - 1], next = blocks[i]
        if blocks[i - 1].flags.recalculate || blocks[i].flags.recalculate {
            let mut block = blocks[i - 1];
            block.feedrate_profile.exit = blocks[i].feedrate_profile.entry;
            block.calculate_trapezoid();
            blocks[i - 1].trapezoid = block.trapezoid;
            // Reset current only to ensure the next trapezoid is computed.
            blocks[i - 1].flags.recalculate = false;
        }
    }

    // Last/newest block in buffer. Always recalculated.
    if let Some(last) = blocks.last().copied() {
        let mut block = last;
        block.feedrate_profile.exit = last.safe_feedrate;
        block.calculate_trapezoid();
        let n = blocks.len();
        blocks[n - 1].trapezoid = block.trapezoid;
        blocks[n - 1].flags.recalculate = false;
    }
}

/// `GCodeProcessor::TimeProcessor`.
#[derive(Debug, Clone, PartialEq)]
pub struct TimeProcessor {
    /// `true` means no filament is loaded yet (MK3 MMU2).
    pub extruder_unloaded: bool,
    /// allows skipping the M201/M203/M204/M205 lines generated by
    /// `GCode::print_machine_envelope()` for non-Normal time estimate modes
    pub machine_envelope_processing_enabled: bool,
    pub machine_limits: MachineEnvelopeConfig,
    pub filament_load_times: f32,
    pub filament_unload_times: f32,
    /// Orca: time for a tool change
    pub machine_tool_change_time: f32,
    pub machines: [TimeMachine; TIME_MODE_COUNT],
}

impl Default for TimeProcessor {
    fn default() -> Self {
        let mut p = TimeProcessor {
            extruder_unloaded: true,
            machine_envelope_processing_enabled: false,
            machine_limits: MachineEnvelopeConfig::default(),
            filament_load_times: 0.0,
            filament_unload_times: 0.0,
            machine_tool_change_time: 0.0,
            machines: [TimeMachine::default(), TimeMachine::default()],
        };
        p.reset();
        p
    }
}

impl TimeProcessor {
    /// `TimeProcessor::reset()`.
    pub fn reset(&mut self) {
        self.extruder_unloaded = true;
        self.machine_envelope_processing_enabled = false;
        self.machine_limits = MachineEnvelopeConfig::default();
        self.filament_load_times = 0.0;
        self.filament_unload_times = 0.0;
        self.machine_tool_change_time = 0.0;
        for m in self.machines.iter_mut() {
            m.reset();
        }
        self.machines[0].enabled = true;
    }
}

/// `get_option_value(const ConfigOptionFloats&, size_t)`: `values[id]` if in
/// range, else the last value; 0 for an empty option.
#[inline]
pub fn get_option_value(values: &[f64], id: usize) -> f32 {
    if values.is_empty() {
        0.0
    } else if id < values.len() {
        values[id] as f32
    } else {
        *values.last().unwrap() as f32
    }
}

/// `set_option_value(ConfigOptionFloats&, size_t, float)`: a no-op when out of range.
#[inline]
pub fn set_option_value(values: &mut [f64], id: usize, value: f32) {
    if id < values.len() {
        values[id] = value as f64;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn block(distance: f32, cruise: f32, acceleration: f32) -> TimeBlock {
        let mut b = TimeBlock {
            distance,
            acceleration,
            layer_id: 1,
            feedrate_profile: FeedrateProfile {
                entry: 0.0,
                cruise,
                exit: 0.0,
            },
            ..Default::default()
        };
        b.calculate_trapezoid();
        b
    }

    /// Full trapezoid: accelerate 0 -> 60 mm/s at 1000 mm/s^2 (1.8 mm, 0.06 s),
    /// cruise 96.4 mm (1.606666.. s), decelerate 1.8 mm (0.06 s).
    #[test]
    fn trapezoid_with_cruise_phase() {
        let b = block(100.0, 60.0, 1000.0);
        assert!(
            (b.trapezoid.accelerate_until - 1.8).abs() < 1e-4,
            "{:?}",
            b.trapezoid
        );
        assert!(
            (b.trapezoid.decelerate_after - 98.2).abs() < 1e-4,
            "{:?}",
            b.trapezoid
        );
        assert!((b.trapezoid.cruise_feedrate - 60.0).abs() < 1e-5);
        let expected = 0.06 + (100.0 - 3.6) / 60.0 + 0.06;
        assert!((b.time() - expected).abs() < 1e-5, "{} vs {}", b.time(), expected);
    }

    /// Triangle profile: the nominal feedrate is never reached.
    /// distance 1 mm, a = 1000 => peak speed sqrt(a * d) = sqrt(1000) mm/s,
    /// time = 2 * sqrt(d / a) * ... => 2 * sqrt(2 * 0.5 / 1000).
    #[test]
    fn trapezoid_triangle_profile() {
        let b = block(1.0, 1000.0, 1000.0);
        assert!(
            (b.trapezoid.accelerate_until - 0.5).abs() < 1e-5,
            "{:?}",
            b.trapezoid
        );
        assert!((b.trapezoid.cruise_distance()).abs() < 1e-6);
        let peak = (1000.0f32 * 1.0).sqrt(); // sqrt(2 * a * d/2)
        assert!(
            (b.trapezoid.cruise_feedrate - peak).abs() < 1e-2,
            "{:?}",
            b.trapezoid
        );
        let expected = 2.0 * peak / 1000.0;
        assert!((b.time() - expected).abs() < 1e-5, "{} vs {}", b.time(), expected);
    }

    /// Zero acceleration: the block cruises for its whole length.
    #[test]
    fn zero_acceleration_is_pure_cruise() {
        let b = block(10.0, 50.0, 0.0);
        assert!((b.time() - 10.0 / 50.0).abs() < 1e-6);
    }

    /// A single block is never planned (`blocks.size() < 2`); two identical
    /// blocks are, and the last one always decelerates to its safe feedrate.
    #[test]
    fn calculate_time_needs_two_blocks() {
        let mut m = TimeMachine {
            enabled: true,
            ..Default::default()
        };
        m.blocks.push(block(100.0, 60.0, 1000.0));
        m.calculate_time(0, 0.0);
        assert_eq!(m.time, 0.0);
        assert_eq!(m.blocks.len(), 1);

        m.blocks.push(block(100.0, 60.0, 1000.0));
        m.calculate_time(0, 0.0);
        assert!(m.blocks.is_empty());
        // first block now exits at the entry speed of the second (0 here, as
        // safe_feedrate defaults to 0), so both keep the full trapezoid time
        let one = 0.06 + (100.0 - 3.6) / 60.0 + 0.06;
        assert!((m.time - 2.0 * one).abs() < 1e-4, "{}", m.time);
        assert_eq!(m.layers_time.len(), 1);
        assert!((m.layers_time[0] - m.time).abs() < 1e-6);
        assert_eq!(m.g1_times_cache.len(), 2);
    }

    /// `additional_time` is added to the first processed block only.
    #[test]
    fn simulate_st_synchronize_adds_time() {
        let mut m = TimeMachine {
            enabled: true,
            ..Default::default()
        };
        m.blocks.push(block(10.0, 50.0, 0.0));
        m.blocks.push(block(10.0, 50.0, 0.0));
        m.simulate_st_synchronize(5.0);
        assert!((m.time - (0.2 + 0.2 + 5.0)).abs() < 1e-5, "{}", m.time);
    }

    #[test]
    fn option_value_helpers() {
        assert_eq!(get_option_value(&[], 0), 0.0);
        assert_eq!(get_option_value(&[500.0, 200.0], 0), 500.0);
        assert_eq!(get_option_value(&[500.0, 200.0], 1), 200.0);
        // out of range -> back()
        assert_eq!(get_option_value(&[500.0, 200.0], 510), 200.0);
        let mut v = vec![1.0, 2.0];
        set_option_value(&mut v, 5, 9.0);
        assert_eq!(v, vec![1.0, 2.0]);
        set_option_value(&mut v, 1, 9.0);
        assert_eq!(v, vec![1.0, 9.0]);
    }
}
