//! Port of libslic3r/GCode/WipeTower.{hpp,cpp} (OrcaSlicer v2.3.2): the
//! Bambu-style prime tower generator, used when `Print::is_BBL_printer()`.
//!
//! The Prusa-derived generator every other printer uses lives in
//! [`super::wipe_tower2`]; it shares the result types defined here
//! ([`ToolChangeResult`], [`Extrusion`], [`NozzleChangeResult`],
//! [`BoxCoordinates`]) exactly as upstream `WipeTower2` shares
//! `WipeTower::ToolChangeResult`.
//!
//! # What upstream calls, and therefore what is ported
//!
//! `Print::_make_wipe_tower` (Print.cpp:3126-3257) drives this module on a BBL
//! printer: the constructor, `set_has_tpu_filament`, `set_filament_map`,
//! `set_extruder` per filament, `plan_toolchange` per layer/tool change,
//! `set_used_filament_ids`, `set_filament_categories`, `generate_new`, then
//! `set_layer` + `tool_change(-1)` for the final purge, and the getters. That
//! reaches the "new" generator: `plan_tower_new`, `generate_wipe_tower_blocks`,
//! `update_all_layer_depth`, `tool_change_new`, `nozzle_change_new`,
//! `finish_layer_new`, `finish_block`, `finish_block_solid`,
//! `toolchange_wipe_new`, `generate_support_wall_new`, `generate_rib_polygon`,
//! `get_wall_skip_points`, `only_generate_out_wall`, the writer and the static
//! geometry helpers they use. The legacy `tool_change` is reached only with
//! `tool == -1` (the final purge), where it emits the start/end frame and
//! nothing between: `toolchange_Unload` is compiled out upstream (`#if 0`).
//!
//! # Not ported (unreachable from `Print`, or GUI-only)
//!
//! * `generate`, `plan_tower`, `save_on_last_wipe`, `finish_layer`,
//!   `generate_support_wall`, `nozzle_change` and the non-final-purge half of
//!   `tool_change` (`toolchange_Wipe`, `toolchange_Load`): the legacy generator,
//!   which `Print` stopped calling for BBL printers in favour of `generate_new`
//!   (Print.cpp:3220). `prime` returns an empty vector upstream.
//! * `its_make_rib_tower`, `its_make_rib_brim` (`WipeTowerData::construct_mesh`,
//!   preview meshes) and `move_box_inside_box` (GUI): not ported: GUI-only.
//!   [`WipeTower::rib_section`], the 2D footprint, *is* ported because
//!   `Print.cpp:997` reads it for the skirt.
//! * `chamfer_polygon`, `rounding_rectangle`: file-static and never called.
//!
//! # Platform quirk preserved
//!
//! `generate_wipe_tower_blocks` iterates a `std::unordered_map<int, float>` to
//! create the tower's blocks, so the order of blocks along Y (and every
//! coordinate after it) follows the standard library's hash-table iteration
//! order. The oracle this port is checked against is the Windows (MSVC) build,
//! so [`MsvcIntMapOrder`] reproduces MSVC's order. A Linux build of OrcaSlicer
//! can order multi-category towers differently.
//!
//! # Exporter integration contract
//!
//! Upstream `GCode::_do_export` wraps `Print::wipe_tower_data()` in a
//! `WipeTowerIntegration` (GCode.hpp:75-158), ported as
//! `gcode::export::wipe_tower_integration`. Everything that object reads is
//! produced here or by `print::WipeTowerData`:
//!
//! * `tool_changes: Vec<Vec<ToolChangeResult>>`, one inner vector per wipe-tower
//!   layer, in print order. `WipeTowerIntegration::tool_change(gcodegen,
//!   extruder_id, finish_layer)` consumes `tool_changes[m_layer_idx]
//!   [m_tool_change_idx++]`; `next_layer()` advances `m_layer_idx`. Each
//!   result's `gcode` is in **tower-local coordinates**: `append_tcr` /
//!   `post_process_wipe_tower_moves` rotate by `wipe_tower_rotation_angle` and
//!   translate by `(wipe_tower_x, wipe_tower_y)[plate]` + the plate origin
//!   (`rib_offset` too, for a rib wall) and apply the extruder offset. `start_pos`,
//!   `end_pos`, `tool_change_start_pos`, `wipe_path` and
//!   `nozzle_change_result.*` are in the same local frame.
//! * The placeholders `[filament_end_gcode]`, `[change_filament_gcode]` and
//!   `[filament_start_gcode]` inside `gcode` are replaced by the exporter with
//!   the rendered custom G-code (`toolchange_Change`, below).
//! * `is_finish_first` tells `append_tcr` to travel to the tower before running
//!   `change_filament_gcode`; `purge_volume` feeds `flush_length_*` placeholders;
//!   `print_z` / `layer_height` drive the Z the result is emitted at.
//! * `final_purge: ToolChangeResult` (`WipeTowerIntegration::finalize`) and
//!   `priming` (empty for this generator; the exporter must tolerate it, upstream
//!   dereferences a null pointer there at GCode.cpp:3013 and never reads it).
//! * `used_filament: Vec<f32>` (mm of filament per extruder on the tower,
//!   `WipeTowerIntegration::used_filament_length`), `number_of_toolchanges`
//!   (the `total_toolchanges` placeholder), `depth`, `brim_width`, `bbx`,
//!   `rib_offset` (`set_wipe_tower_depth` / `set_wipe_tower_bbx` /
//!   `set_rib_offset`).
//!
//! The G-code processor does not need the exporter to classify the tower's
//! filament: the writer tags every block with `; FEATURE: Prime tower` and
//! `; WIPE_TOWER_START`/`END`, which `GCodeProcessor` already reads.

use std::collections::{BTreeMap, HashMap, HashSet};

use crate::bounding_box::{BoundingBox, BoundingBoxf};
use crate::clipper_utils::{offset, union_};
use crate::extrusion_role::{role_to_string, ExtrusionRole};
use crate::gcode::arc_fitter::circle::{ArcDirection, ArcSegment};
use crate::gcode::arc_fitter::{do_arc_fitting_and_simplify, EMovePathType, PathFittingData};
use crate::gcode::gcode_processor::{ETags, RESERVED_TAGS};
use crate::libslic3r::{scaling_factor, CoordT, EPSILON, PI};
use crate::line::Line;
use crate::multipoint::{douglas_peucker, MultiPoint};
use crate::point::{cross2, Point, Vec2d, Vec2f, Vec3d};
use crate::polygon::{get_extents as get_extents_polygon, to_polyline, Polygon};
use crate::polyline::{get_extents_polylines, Polyline, Polylines};
use crate::print_config::{GCodeFlavor, PrintConfig, TimelapseType, WipeTowerWallType};

// ---------------------------------------------------------------------------
// File-static constants (WipeTower.cpp:19-39)
// ---------------------------------------------------------------------------

const FLAT_IRON_AREA: f32 = 4.0;
const FLAT_IRON_SPEED: f32 = 10.0 * 60.0;
const WIPE_TOWER_WALL_INFILL_OVERLAP: f64 = 0.0;
const WIPE_TOWER_RESOLUTION: f64 = 0.1;
const ARC_FIT_SIZE: i32 = 20;

/// `WT_SIMPLIFY_TOLERANCE_SCALED` (`0.001 / SCALING_FACTOR`).
fn wt_simplify_tolerance_scaled() -> f64 {
    0.001 / scaling_factor()
}
/// `SCALED_WIPE_TOWER_RESOLUTION`.
fn scaled_wipe_tower_resolution() -> f64 {
    WIPE_TOWER_RESOLUTION / scaling_factor()
}

#[inline]
fn align_round(value: f32, base: f32) -> f32 {
    (value / base).round() * base
}
#[inline]
fn align_ceil(value: f32, base: f32) -> f32 {
    (value / base).ceil() * base
}
#[inline]
fn align_floor(value: f32, base: f32) -> f32 {
    (value / base).floor() * base
}

/// `ConfigOptionVector::get_at(i)`: out of range reads element 0.
#[inline]
fn get_at<T: Copy + Default>(values: &[T], i: usize) -> T {
    if i < values.len() {
        values[i]
    } else {
        values.first().copied().unwrap_or_default()
    }
}

/// `GCodeProcessor::reserved_tag(tag)` with `s_IsBBLPrinter == true`, which the
/// `WipeTowerWriter` constructor forces (WipeTower.cpp:539).
#[inline]
fn tag(t: ETags) -> &'static str {
    RESERVED_TAGS[t as usize]
}

/// `std::to_string(double)`: `%f`.
#[inline]
fn std_to_string_f(v: f64) -> String {
    format!("{v:.6}")
}

/// `Slic3r::float_to_string_decimal_point(value, precision)` with a precision:
/// `std::to_chars(..., chars_format::fixed, precision)` on Windows.
#[inline]
fn fixed(v: f64, precision: usize) -> String {
    format!("{v:.precision$}")
}

// --- scaled / unscaled with upstream's float semantics (Point.hpp:523-576) ---

/// `scaled(Vec2f)`: float division by `float(SCALING_FACTOR)`, then a truncating
/// cast to `coord_t`.
#[inline]
fn scaled_vec2f(v: Vec2f) -> Point {
    let sf = scaling_factor() as f32;
    Point::new((v.x / sf) as CoordT, (v.y / sf) as CoordT)
}
/// `scaled(Vec2d)`.
#[inline]
fn scaled_vec2d(v: Vec2d) -> Point {
    let sf = scaling_factor();
    Point::new((v.x / sf) as CoordT, (v.y / sf) as CoordT)
}
/// `scaled(float)`.
#[inline]
fn scaled_f32(v: f32) -> CoordT {
    (v / scaling_factor() as f32) as CoordT
}
/// `scaled(double)`.
#[inline]
fn scaled_f64(v: f64) -> CoordT {
    (v / scaling_factor()) as CoordT
}
/// `unscaled<float>(Point)`.
#[inline]
fn unscaled_f(p: Point) -> Vec2f {
    let sf = scaling_factor() as f32;
    Vec2f::new(p.x as f32 * sf, p.y as f32 * sf)
}
/// `unscaled(Point)` / `unscale(Point)`: `Vec2d`.
#[inline]
fn unscaled_d(p: Point) -> Vec2d {
    let sf = scaling_factor();
    Vec2d::new(p.x as f64 * sf, p.y as f64 * sf)
}
/// `unscaled<float>(coord_t)`.
#[inline]
fn unscaled_f_scalar(v: f64) -> f32 {
    v as f32 * scaling_factor() as f32
}
/// `Point::new_scale(Vec2f)`: `coord_t(v.x() / SCALING_FACTOR)` in double.
#[inline]
fn new_scale_vec2f(v: Vec2f) -> Point {
    Point::new_scale(v.x as f64, v.y as f64)
}
/// `Vec2f.norm()` (Eigen, float).
#[inline]
fn norm_f(v: Vec2f) -> f32 {
    (v.x * v.x + v.y * v.y).sqrt()
}
/// `Vec2f.squaredNorm()`.
#[inline]
fn squared_norm_f(v: Vec2f) -> f32 {
    v.x * v.x + v.y * v.y
}
/// `Vec2f.normalized()` (Eigen: unchanged when the norm is zero).
#[inline]
fn normalized_f(v: Vec2f) -> Vec2f {
    let n2 = squared_norm_f(v);
    if n2 > 0.0 {
        let n = n2.sqrt();
        Vec2f::new(v.x / n, v.y / n)
    } else {
        v
    }
}

/// `is_approx(float, float)` with the default epsilon `EPSILON`.
#[inline]
fn is_approx_f(a: f32, b: f32) -> bool {
    ((a - b) as f64).abs() < EPSILON
}

// ---------------------------------------------------------------------------
// Shared result types (WipeTower.hpp:35-158)
// ---------------------------------------------------------------------------

/// `WipeTower::Extrusion`: one preview segment end.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Extrusion {
    /// End position of this extrusion.
    pub pos: Vec2f,
    /// Width of a squished extrusion, corrected for the roundings of the
    /// squished extrusions. Zero for a travel move.
    pub width: f32,
    /// Current extruder index.
    pub tool: u32,
}

impl Extrusion {
    pub fn new(pos: Vec2f, width: f32, tool: u32) -> Self {
        Self { pos, width, tool }
    }
}

/// `WipeTower::NozzleChangeResult`.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct NozzleChangeResult {
    pub gcode: String,
    /// Rotated.
    pub start_pos: Vec2f,
    pub end_pos: Vec2f,
    /// Not rotated.
    pub origin_start_pos: Vec2f,
    pub wipe_path: Vec<Vec2f>,
}

/// `WipeTower::ToolChangeResult`: one self-contained block of tower G-code.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ToolChangeResult {
    /// Print height of this tool change.
    pub print_z: f32,
    pub layer_height: f32,
    /// G-code section to be included into the output G-code, in tower-local
    /// coordinates (see the module doc).
    pub gcode: String,
    /// For path preview.
    pub extrusions: Vec<Extrusion>,
    /// Initial position, at which the wipe tower starts its action.
    pub start_pos: Vec2f,
    /// Last point, at which the normal G-code generator shall continue.
    pub end_pos: Vec2f,
    /// Time elapsed over this tool change (a rough estimate).
    pub elapsed_time: f32,
    /// Is this a priming extrusion? (If so, the rotation & translation are not
    /// applied later.)
    pub priming: bool,
    pub is_tool_change: bool,
    pub tool_change_start_pos: Vec2f,
    /// A polyline the normal G-code generator can wipe along.
    pub wipe_path: Vec<Vec2f>,
    /// BBS.
    pub purge_volume: f32,
    /// Initial tool.
    pub initial_tool: i32,
    /// New tool.
    pub new_tool: i32,
    /// BBS: when a finish-layer block precedes the tool change, the exporter
    /// has to travel to the tower before running `change_filament_gcode`.
    pub is_finish_first: bool,
    pub nozzle_change_result: NozzleChangeResult,
    pub force_travel: bool,
}

impl ToolChangeResult {
    /// `ToolChangeResult::total_extrusion_length_in_plane()`.
    pub fn total_extrusion_length_in_plane(&self) -> f32 {
        let mut e_length = 0.0f32;
        for i in 1..self.extrusions.len() {
            let e = &self.extrusions[i];
            if e.width > 0.0 {
                let v = e.pos - self.extrusions[i - 1].pos;
                e_length += norm_f(v);
            }
        }
        e_length
    }
}

/// `WipeTower::box_coordinates`.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct BoxCoordinates {
    /// Left down.
    pub ld: Vec2f,
    /// Left up.
    pub lu: Vec2f,
    /// Right down.
    pub rd: Vec2f,
    /// Right up.
    pub ru: Vec2f,
}

impl BoxCoordinates {
    pub fn new(left: f32, bottom: f32, width: f32, height: f32) -> Self {
        Self {
            ld: Vec2f::new(left, bottom),
            lu: Vec2f::new(left, bottom + height),
            rd: Vec2f::new(left + width, bottom),
            ru: Vec2f::new(left + width, bottom + height),
        }
    }
    pub fn from_pos(pos: Vec2f, width: f32, height: f32) -> Self {
        Self::new(pos.x, pos.y, width, height)
    }
    pub fn translate(&mut self, shift: Vec2f) {
        self.ld += shift;
        self.lu += shift;
        self.rd += shift;
        self.ru += shift;
    }
    pub fn expand(&mut self, offset: f32) {
        self.expand_xy(offset, offset);
    }
    pub fn expand_xy(&mut self, offset_x: f32, offset_y: f32) {
        self.ld += Vec2f::new(-offset_x, -offset_y);
        self.lu += Vec2f::new(-offset_x, offset_y);
        self.rd += Vec2f::new(offset_x, -offset_y);
        self.ru += Vec2f::new(offset_x, offset_y);
    }
}

/// `WipeTower::FilamentParameters`.
#[derive(Debug, Clone, PartialEq)]
pub struct FilamentParameters {
    pub material: String,
    pub category: i32,
    pub is_soluble: bool,
    pub is_support: bool,
    pub nozzle_temperature: i32,
    pub nozzle_temperature_initial_layer: i32,
    pub max_e_speed: f32,
    pub nozzle_diameter: f32,
    pub filament_area: f32,
    pub retract_length: f32,
    pub retract_speed: f32,
    pub wipe_dist: f32,
}

impl Default for FilamentParameters {
    fn default() -> Self {
        Self {
            material: "PLA".into(),
            category: 0,
            is_soluble: false,
            is_support: false,
            nozzle_temperature: 0,
            nozzle_temperature_initial_layer: 0,
            max_e_speed: f32::MAX,
            nozzle_diameter: 0.0,
            filament_area: 0.0,
            retract_length: 0.0,
            retract_speed: 0.0,
            wipe_dist: 0.0,
        }
    }
}

/// `WipeTower::WipeTowerBlock`.
#[derive(Debug, Clone, PartialEq)]
pub struct WipeTowerBlock {
    pub block_id: i32,
    pub filament_adhesiveness_category: i32,
    pub layer_depths: Vec<f32>,
    pub solid_infill: Vec<bool>,
    /// The start pos of the finish frame for every layer.
    pub finish_depth: Vec<f32>,
    pub depth: f32,
    pub start_depth: f32,
    pub cur_depth: f32,
    pub last_filament_change_id: i32,
    pub last_nozzle_change_id: i32,
}

impl Default for WipeTowerBlock {
    fn default() -> Self {
        Self {
            block_id: 0,
            filament_adhesiveness_category: 0,
            layer_depths: Vec::new(),
            solid_infill: Vec::new(),
            // `std::vector<float> finish_depth{0}` is a one-element vector.
            finish_depth: vec![0.0],
            depth: 0.0,
            start_depth: 0.0,
            cur_depth: 0.0,
            last_filament_change_id: -1,
            last_nozzle_change_id: -1,
        }
    }
}

/// `WipeTower::BlockDepthInfo`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BlockDepthInfo {
    pub category: i32,
    pub depth: f32,
    pub nozzle_change_depth: f32,
}

impl Default for BlockDepthInfo {
    fn default() -> Self {
        Self {
            category: -1,
            depth: 0.0,
            nozzle_change_depth: 0.0,
        }
    }
}

/// `WipeTowerInfo::ToolChange`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ToolChangeInfo {
    pub old_tool: usize,
    pub new_tool: usize,
    pub required_depth: f32,
    pub ramming_depth: f32,
    pub first_wipe_line: f32,
    pub wipe_volume: f32,
    pub wipe_length: f32,
    pub nozzle_change_depth: f32,
    /// BBS.
    pub purge_volume: f32,
}

/// `WipeTower::WipeTowerInfo`: tool changes planned for one layer.
#[derive(Debug, Clone, PartialEq)]
pub struct WipeTowerInfo {
    /// z position of the layer.
    pub z: f32,
    /// Layer height.
    pub height: f32,
    /// Depth of the layer based on all layers above.
    pub depth: f32,
    pub extra_spacing: f32,
    pub extruder_fill: bool,
    pub tool_changes: Vec<ToolChangeInfo>,
}

impl WipeTowerInfo {
    fn new(z_par: f32, layer_height_par: f32) -> Self {
        Self {
            z: z_par,
            height: layer_height_par,
            depth: 0.0,
            extra_spacing: 1.0,
            extruder_fill: true,
            tool_changes: Vec::new(),
        }
    }
    /// `toolchanges_depth()`.
    pub fn toolchanges_depth(&self) -> f32 {
        let mut sum = 0.0f32;
        for a in &self.tool_changes {
            sum += a.required_depth;
        }
        sum
    }
}

// ---------------------------------------------------------------------------
// MSVC `std::unordered_map<int, T>` iteration order
// ---------------------------------------------------------------------------

/// Reproduces the iteration order of MSVC's `std::unordered_map<int, T>` for a
/// map that only ever gains keys (no erase), which is how
/// `generate_wipe_tower_blocks` uses it.
///
/// MSVC keeps every element on one doubly linked list and, per bucket, the first
/// and last node of that bucket's run. A new key whose bucket is empty is
/// appended to the end of the list; a new key whose bucket already holds nodes
/// is inserted *before the first node of that bucket* (`_Hash::_Find_last`
/// walks the bucket backwards and returns `_Bucket_lo` as the insertion point).
/// The hash is FNV-1a over the key's four bytes; the table starts with 8
/// buckets and rehashes when the ninth key arrives. The rehash is not modelled:
/// with more than eight distinct keys this falls back to insertion order, which
/// is noted where it is used.
#[derive(Debug, Clone, Default)]
pub struct MsvcIntMapOrder<T> {
    /// (key, value) in iteration order.
    entries: Vec<(i32, T)>,
}

impl<T: Default + Clone> MsvcIntMapOrder<T> {
    fn fnv1a_i32(key: i32) -> u64 {
        let mut val: u64 = 14695981039346656037;
        for b in key.to_le_bytes() {
            val ^= b as u64;
            val = val.wrapping_mul(1099511628211);
        }
        val
    }

    fn bucket(key: i32) -> u64 {
        Self::fnv1a_i32(key) & 7
    }

    /// `operator[]`.
    pub fn entry(&mut self, key: i32) -> &mut T {
        if let Some(i) = self.entries.iter().position(|(k, _)| *k == key) {
            return &mut self.entries[i].1;
        }
        let pos = if self.entries.len() >= 8 {
            self.entries.len()
        } else {
            let b = Self::bucket(key);
            match self.entries.iter().position(|(k, _)| Self::bucket(*k) == b) {
                Some(first_of_bucket) => first_of_bucket,
                None => self.entries.len(),
            }
        };
        self.entries.insert(pos, (key, T::default()));
        &mut self.entries[pos].1
    }

    pub fn get(&self, key: i32) -> Option<&T> {
        self.entries.iter().find(|(k, _)| *k == key).map(|(_, v)| v)
    }

    pub fn iter(&self) -> impl Iterator<Item = &(i32, T)> {
        self.entries.iter()
    }
}

// ---------------------------------------------------------------------------
// File-static geometry helpers (WipeTower.cpp:104-518)
// ---------------------------------------------------------------------------

/// The arc sampling shared by `rounding_polygon` and `extrude_arc_explicit`:
/// `ARC_FIT_SIZE` points from the arc start, with upstream's float angle.
fn arc_sample(arc: &ArcSegment, j: i32, n: i32) -> Point {
    // `float cur_angle = arc.polar_start_theta + (float)j/n * arc.angle_radians;`
    let mut cur_angle: f32 =
        (arc.polar_start_theta + (j as f32 / n as f32) as f64 * arc.angle_radians) as f32;
    if cur_angle as f64 > 2.0 * PI {
        cur_angle = (cur_angle as f64 - 2.0 * PI) as f32;
    } else if cur_angle < 0.0 {
        cur_angle = (cur_angle as f64 + 2.0 * PI) as f32;
    }
    // `Point{arc.radius * std::cos(cur_angle), ...}`: float cos, double product,
    // rounded by Point's double constructor.
    arc.center()
        + Point::from_f64(
            arc.radius() * cur_angle.cos() as f64,
            arc.radius() * cur_angle.sin() as f64,
        )
}

/// `WipeTower::rounding_polygon(polygon, rounding = 2., angle_tol = 30deg)`.
pub fn rounding_polygon(polygon: &Polygon) -> Polygon {
    rounding_polygon_with(polygon, 2.0, 30.0 / 180.0 * PI)
}

fn rounding_polygon_with(polygon: &Polygon, rounding: f64, angle_tol: f64) -> Polygon {
    if polygon.points.len() < 3 {
        return polygon.clone();
    }
    let mut res = Polygon::new();
    res.points.reserve(polygon.points.len() * 2);
    let m = polygon.points.len() as i64;
    let cos_angle_tol = angle_tol.cos().abs();

    for i in 0..m {
        let a = unscaled_d(polygon.points[((i - 1 + m) % m) as usize]);
        let b = unscaled_d(polygon.points[i as usize]);
        let c = unscaled_d(polygon.points[((i + 1) % m) as usize]);
        let ab_len = (a - b).norm();
        let bc_len = (b - c).norm();
        let ab = (b - a) / ab_len;
        let bc = (c - b) / bc_len;
        debug_assert!(ab_len != 0.0);
        debug_assert!(bc_len != 0.0);
        let mut cosangle: f32 = ab.dot(bc) as f32;
        cosangle = cosangle.clamp(-1.0, 1.0);
        let is_ccw = cross2(ab, bc) > 0.0;
        if (cosangle as f64).abs() < cos_angle_tol {
            let real_rounding_dis: f32 = rounding.min(ab_len / 2.1).min(bc_len / 2.1) as f32;
            let left = b - ab * real_rounding_dis as f64;
            let right = b + bc * real_rounding_dis as f64;
            {
                let half_angle: f32 = cosangle.acos() / 2.0;
                let mut dir = (right - left).normalized();
                dir = Vec2d::new(-dir.y, dir.x);
                dir = if is_ccw { dir } else { -dir };
                // `real_rounding_dis / sin(half_angle)`: float / float(sin(float)).
                let dis = (real_rounding_dis / half_angle.sin()) as f64;
                let center = b + dir * dis;
                let radius = (left - center).norm();
                let arc = ArcSegment::new(
                    scaled_vec2d(center),
                    scaled_f64(radius) as f64,
                    scaled_vec2d(left),
                    scaled_vec2d(right),
                    if is_ccw {
                        ArcDirection::Ccw
                    } else {
                        ArcDirection::Cw
                    },
                );
                let n = ARC_FIT_SIZE;
                for j in 0..n {
                    res.points.push(arc_sample(&arc, j, n));
                }
            }
            res.points.push(scaled_vec2d(right));
        } else {
            res.points.push(polygon.points[i as usize]);
        }
    }
    res.remove_duplicate_points();
    res.points.shrink_to_fit();
    res
}

/// `ray_intersetion_line(a, v1, b, c)`.
fn ray_intersetion_line(a: Vec2f, v1: Vec2f, b: Vec2f, c: Vec2f) -> Option<Vec2f> {
    let v2 = c - b;
    let denom: f64 = (v1.x * v2.y - v1.y * v2.x) as f64;
    if denom.abs() < EPSILON {
        return None;
    }
    let v12 = a - b;
    let nume_a: f64 = (v2.x * v12.y - v2.y * v12.x) as f64;
    let nume_b: f64 = (v1.x * v12.y - v1.y * v12.x) as f64;
    let t1 = nume_a / denom;
    let t2 = nume_b / denom;
    if t1 >= 0.0 && (0.0..=1.0).contains(&t2) {
        // `Vec2f res = a + t1 * v1;` -- double * Vec2f promotes the scalar to
        // float in Eigen.
        let t1f = t1 as f32;
        return Some(a + v1 * t1f);
    }
    None
}

/// `generate_rectange(line, offset)`.
fn generate_rectange(line: &Line, offset: CoordT) -> Polygon {
    let p1 = line.a;
    let p2 = line.b;
    let dx = (p2.x - p1.x) as f64;
    let dy = (p2.y - p1.y) as f64;
    let length = (dx * dx + dy * dy).sqrt();
    let ux = dx / length;
    let uy = dy / length;
    let vx = -uy;
    let vy = ux;
    let ox = vx * offset as f64;
    let oy = vy * offset as f64;
    // `Points rect; rect[0] = {p1.x() + ox, p1.y() + oy};` -- a braced
    // `Point{double, double}`, which rounds.
    let rect = vec![
        Point::from_f64(p1.x as f64 + ox, p1.y as f64 + oy),
        Point::from_f64(p1.x as f64 - ox, p1.y as f64 - oy),
        Point::from_f64(p2.x as f64 - ox, p2.y as f64 - oy),
        Point::from_f64(p2.x as f64 + ox, p2.y as f64 + oy),
    ];
    Polygon::from_points(rect)
}

/// `struct Segment`.
#[derive(Debug, Clone, Copy)]
struct Segment {
    start: Vec2f,
    end: Vec2f,
    is_arc: bool,
    arcsegment: ArcSegment,
}

impl Segment {
    fn new(start: Vec2f, end: Vec2f) -> Self {
        Self {
            start,
            end,
            is_arc: false,
            arcsegment: ArcSegment::default(),
        }
    }
}

#[derive(Debug, Clone, Copy, Default)]
struct IntersectionInfo {
    pos: Vec2f,
    idx: i32,
    /// gap_pair idx
    pair_idx: i32,
    dis_from_idx: f32,
    is_forward: bool,
}

#[derive(Debug, Clone, Copy)]
struct PointWithFlag {
    pos: Vec2f,
    pair_idx: i32,
    is_forward: bool,
}

/// `move_point_along_polygon(points, startPoint, startIdx, offset, forward, pair_idx)`.
fn move_point_along_polygon(
    points: &[Vec2f],
    start_point: Vec2f,
    start_idx: i32,
    offset: f32,
    forward: bool,
    pair_idx: i32,
) -> IntersectionInfo {
    let mut remaining_distance = offset;
    let mut res = IntersectionInfo::default();
    let m = points.len() as i32;
    if forward {
        let next = (start_idx + 1) % m;
        remaining_distance -= norm_f(points[next as usize] - start_point);
        if remaining_distance <= 0.0 {
            res.idx = start_idx;
            res.pos = start_point + normalized_f(points[next as usize] - start_point) * offset;
            res.pair_idx = pair_idx;
            res.dis_from_idx = norm_f(points[start_idx as usize] - res.pos);
            return res;
        } else {
            let mut i = (start_idx + 1) % m;
            while i != start_idx {
                let segment_length = norm_f(points[((i + 1) % m) as usize] - points[i as usize]);
                if remaining_distance <= segment_length {
                    let ratio = remaining_distance / segment_length;
                    res.idx = i;
                    res.pos =
                        points[i as usize] + (points[((i + 1) % m) as usize] - points[i as usize]) * ratio;
                    res.dis_from_idx = remaining_distance;
                    res.pair_idx = pair_idx;
                    return res;
                }
                remaining_distance -= segment_length;
                i = (i + 1) % m;
            }
            res.idx = (start_idx - 1 + m) % m;
            res.pos = points[start_idx as usize];
            res.pair_idx = pair_idx;
            res.dis_from_idx = norm_f(res.pos - points[res.idx as usize]);
        }
    } else {
        let next = (start_idx + 1) % m;
        remaining_distance -= norm_f(points[start_idx as usize] - start_point);
        if remaining_distance <= 0.0 {
            res.idx = start_idx;
            res.pos = start_point - normalized_f(points[next as usize] - points[start_idx as usize]) * offset;
            res.dis_from_idx = norm_f(res.pos - points[start_idx as usize]);
            res.pair_idx = pair_idx;
            return res;
        }
        let mut i = (start_idx - 1 + m) % m;
        while i != start_idx {
            let segment_length = norm_f(points[((i + 1) % m) as usize] - points[i as usize]);
            if remaining_distance <= segment_length {
                let ratio = remaining_distance / segment_length;
                res.idx = i;
                res.pos = points[((i + 1) % m) as usize]
                    - (points[((i + 1) % m) as usize] - points[i as usize]) * ratio;
                res.dis_from_idx = segment_length - remaining_distance;
                res.pair_idx = pair_idx;
                return res;
            }
            remaining_distance -= segment_length;
            i = (i - 1 + m) % m;
        }
        res.idx = start_idx;
        res.pos = points[res.idx as usize];
        res.pair_idx = pair_idx;
        res.dis_from_idx = 0.0;
    }
    res
}

/// `insert_points(pl, idx, pos, pair_idx, is_forward)`.
fn insert_points(pl: &mut Vec<PointWithFlag>, idx: i32, pos: Vec2f, pair_idx: i32, is_forward: bool) {
    let next = ((idx + 1) as usize) % pl.len();
    let pos1 = pl[idx as usize].pos;
    let pos2 = pl[next].pos;
    if (squared_norm_f(pos - pos1) as f64) < EPSILON {
        pl[idx as usize].pair_idx = pair_idx;
        pl[idx as usize].is_forward = is_forward;
    } else if (squared_norm_f(pos - pos2) as f64) < EPSILON {
        pl[next].pair_idx = pair_idx;
        pl[next].is_forward = is_forward;
    } else {
        pl.insert(
            idx as usize + 1,
            PointWithFlag {
                pos,
                pair_idx,
                is_forward,
            },
        );
    }
}

/// `remove_points_from_polygon(polygon, skip_points, range, is_left, insert_skip_pg)`.
fn remove_points_from_polygon(
    polygon: &Polygon,
    skip_points: &[Vec2f],
    range: f64,
    is_left: bool,
    insert_skip_pg: &mut Polygon,
) -> Polylines {
    debug_assert!(polygon.points.len() > 2);
    let mut result = Polylines::new();
    let mut new_pl: Vec<PointWithFlag> = Vec::new();
    let mut inter_info: Vec<IntersectionInfo> = Vec::new();
    let ray = if is_left {
        Vec2f::new(-1.0, 0.0)
    } else {
        Vec2f::new(1.0, 0.0)
    };
    let polygon_box = get_extents_polygon(polygon);
    let anchor_point = if is_left {
        Point::new(polygon_box.max.x, polygon_box.min.y)
    } else {
        polygon_box.min
    };
    let mut points: Vec<Vec2f> = Vec::with_capacity(polygon.points.len());
    {
        let idx = polygon.closest_point_index(anchor_point).unwrap_or(0);
        let tmp_poly = polygon.split_at_index(idx);
        for p in &tmp_poly.points {
            // `unscale(p).cast<float>()`: double unscale, then float.
            let d = unscaled_d(*p);
            points.push(Vec2f::new(d.x as f32, d.y as f32));
        }
        points.pop();
    }

    for (i, sp) in skip_points.iter().enumerate() {
        for j in 0..points.len() {
            let p1 = points[j];
            let p2 = points[(j + 1) % points.len()];
            if let Some(inter_pos) = ray_intersetion_line(*sp, ray, p1, p2) {
                let mut forward =
                    move_point_along_polygon(&points, inter_pos, j as i32, range as f32, true, i as i32);
                let mut backward =
                    move_point_along_polygon(&points, inter_pos, j as i32, range as f32, false, i as i32);
                backward.is_forward = false;
                forward.is_forward = true;
                inter_info.push(backward);
                inter_info.push(forward);
                break;
            }
        }
    }

    // Insert point to new_pl.
    for p in &points {
        // `new_pl.push_back({p, -1})`: is_forward value-initialised to false.
        new_pl.push(PointWithFlag {
            pos: *p,
            pair_idx: -1,
            is_forward: false,
        });
    }
    // `std::sort` with this comparator; ties (same idx and distance) have no
    // defined order upstream, a stable sort keeps them in push order.
    inter_info.sort_by(|lhs, rhs| {
        if rhs.idx == lhs.idx {
            lhs.dis_from_idx
                .partial_cmp(&rhs.dis_from_idx)
                .unwrap_or(std::cmp::Ordering::Equal)
        } else {
            lhs.idx.cmp(&rhs.idx)
        }
    });
    for i in (0..inter_info.len()).rev() {
        insert_points(
            &mut new_pl,
            inter_info[i].idx,
            inter_info[i].pos,
            inter_info[i].pair_idx,
            inter_info[i].is_forward,
        );
    }

    {
        // Set insert_pg for wipe_path.
        for p in &new_pl {
            insert_skip_pg.points.push(scaled_vec2f(p.pos));
        }
    }

    let beg = 0usize;
    let mut skip = true;
    let mut i = beg;
    let mut pl = Polyline::new();
    let n = new_pl.len();

    loop {
        if skip || new_pl[i].pair_idx == -1 {
            pl.points.push(scaled_vec2f(new_pl[i].pos));
            i = (i + 1) % n;
            skip = false;
        } else {
            if !pl.points.is_empty() {
                pl.points.push(scaled_vec2f(new_pl[i].pos));
                result.push(pl.clone());
                pl.points.clear();
            }
            let mut left = new_pl[i].pair_idx;
            let mut j = (i + 1) % n;
            while j != beg && new_pl[j].pair_idx != left {
                if new_pl[j].pair_idx != -1 && !new_pl[j].is_forward {
                    left = new_pl[j].pair_idx;
                }
                j = (j + 1) % n;
            }
            i = j;
            skip = true;
        }
        if i == beg {
            break;
        }
    }

    if !pl.points.is_empty() {
        if new_pl[i].pair_idx == -1 {
            pl.points.push(scaled_vec2f(new_pl[i].pos));
        }
        result.push(pl);
    }
    result
}

/// `contrust_gap_for_skip_points(polygon, skip_points, wt_width, gap_length, insert_skip_polygon)`.
fn contrust_gap_for_skip_points(
    polygon: &Polygon,
    skip_points: &[Vec2f],
    wt_width: f32,
    gap_length: f32,
    insert_skip_polygon: &mut Polygon,
) -> Polylines {
    if skip_points.is_empty() {
        *insert_skip_polygon = polygon.clone();
        return vec![to_polyline(polygon)];
    }
    let mut is_left = false;
    let pt = skip_points[0];
    if pt.x.abs() < wt_width / 2.0 {
        is_left = true;
    }
    remove_points_from_polygon(
        polygon,
        skip_points,
        gap_length as f64,
        is_left,
        insert_skip_polygon,
    )
}

/// `generate_rectange_polygon(wt_box_min, wt_box_max)`.
fn generate_rectange_polygon(wt_box_min: Vec2f, wt_box_max: Vec2f) -> Polygon {
    let mut res = Polygon::new();
    res.points.push(scaled_vec2f(wt_box_min));
    res.points
        .push(scaled_vec2f(Vec2f::new(wt_box_max.x, wt_box_min.y)));
    res.points.push(scaled_vec2f(wt_box_max));
    res.points
        .push(scaled_vec2f(Vec2f::new(wt_box_min.x, wt_box_max.y)));
    res
}

/// `static bool is_valid_gcode(const std::string &gcode)`: does the string hold
/// any line that is not blank or a comment? Only lines terminated by `\n` count.
pub fn is_valid_gcode(gcode: &str) -> bool {
    let bytes = gcode.as_bytes();
    let str_size = bytes.len();
    let mut start_index = 0usize;
    let mut end_index = 0usize;
    while end_index < str_size {
        if bytes[end_index] != b'\n' {
            end_index += 1;
            continue;
        }
        if end_index > start_index {
            let line_str = &gcode[start_index..end_index];
            let line_str = line_str.trim_matches(' ');
            if !line_str.is_empty() && !line_str.starts_with(';') {
                return true;
            }
        }
        start_index = end_index + 1;
        end_index = start_index;
    }
    false
}

/// `Polyline::simplify_by_fitting_arc(tolerance)`: the polyline and the fitting
/// side table `Polyline::fitting_result` this port does not carry on `Polyline`.
fn simplify_by_fitting_arc(pl: &mut Polyline, tolerance: f64) -> Vec<PathFittingData> {
    do_arc_fitting_and_simplify(&mut pl.points, tolerance)
}

/// Split fitted polylines into the `Segment` list the writer walks
/// (WipeTower.cpp:907-919 and 1143-1159).
fn segments_from_fitting(pl: &Polyline, fitting_result: &[PathFittingData], out: &mut Vec<Segment>) {
    for fr in fitting_result {
        if fr.path_type == EMovePathType::LinearMove {
            for j in fr.start_point_index..fr.end_point_index {
                out.push(Segment::new(
                    unscaled_f(pl.points[j]),
                    unscaled_f(pl.points[j + 1]),
                ));
            }
        } else {
            let beg = fr.start_point_index;
            let end = fr.end_point_index;
            let mut s = Segment::new(unscaled_f(pl.points[beg]), unscaled_f(pl.points[end]));
            s.is_arc = true;
            s.arcsegment = fr.arc_data;
            out.push(s);
        }
    }
}

// ---------------------------------------------------------------------------
// WipeTowerWriter (WipeTower.cpp:520-1263)
// ---------------------------------------------------------------------------

/// `class WipeTowerWriter`: accumulates one block of tower G-code.
///
/// Upstream holds a reference to the tower's `m_filpar`; the writer here keeps a
/// copy of the two fields it reads (filament 0's cross-section and each
/// filament's `max_e_speed`) so the tower can be mutated while a writer is live.
#[derive(Debug, Clone)]
pub struct WipeTowerWriter {
    start_pos: Vec2f,
    current_pos: Vec2f,
    wipe_path: Vec<Vec2f>,
    current_z: f32,
    current_feedrate: f32,
    current_tool: usize,
    layer_height: f32,
    extrusion_flow: f32,
    preview_suppressed: bool,
    gcode: String,
    extrusions: Vec<Extrusion>,
    elapsed_time: f32,
    internal_angle: f32,
    y_shift: f32,
    wipe_tower_width: f32,
    wipe_tower_depth: f32,
    last_fan_speed: u32,
    used_filament_length: f32,
    gcode_flavor: GCodeFlavor,
    filament_area0: f32,
    max_e_speed: Vec<f32>,
}

impl WipeTowerWriter {
    pub fn new(
        layer_height: f32,
        line_width: f32,
        flavor: GCodeFlavor,
        filpar: &[FilamentParameters],
    ) -> Self {
        let mut w = Self {
            start_pos: Vec2f::default(),
            current_pos: Vec2f::new(f32::MAX, f32::MAX),
            wipe_path: Vec::new(),
            current_z: 0.0,
            current_feedrate: 0.0,
            current_tool: 0,
            layer_height,
            extrusion_flow: 0.0,
            preview_suppressed: false,
            gcode: String::new(),
            extrusions: Vec::new(),
            elapsed_time: 0.0,
            internal_angle: 0.0,
            y_shift: 0.0,
            wipe_tower_width: 0.0,
            wipe_tower_depth: 0.0,
            last_fan_speed: 0,
            used_filament_length: 0.0,
            gcode_flavor: flavor,
            filament_area0: filpar.first().map(|f| f.filament_area).unwrap_or(0.0),
            max_e_speed: filpar.iter().map(|f| f.max_e_speed).collect(),
        };
        // Adds tags for the analyzer: don't rely on it knowing the layer height.
        w.gcode += &format!(
            ";{}{}\n",
            tag(ETags::Height),
            std_to_string_f(layer_height as f64)
        );
        w.gcode += &format!(
            ";{}{}\n",
            tag(ETags::Role),
            role_to_string(ExtrusionRole::WipeTower)
        );
        w.change_analyzer_line_width(line_width);
        w
    }

    pub fn change_analyzer_line_width(&mut self, line_width: f32) -> &mut Self {
        self.gcode += &format!(";{}{}\n", tag(ETags::Width), std_to_string_f(line_width as f64));
        self
    }

    pub fn set_initial_position(
        &mut self,
        pos: Vec2f,
        width: f32,
        depth: f32,
        internal_angle: f32,
    ) -> &mut Self {
        self.wipe_tower_width = width;
        self.wipe_tower_depth = depth;
        self.internal_angle = internal_angle;
        self.start_pos = self.rotate(pos);
        self.current_pos = pos;
        self
    }

    pub fn set_initial_tool(&mut self, tool: usize) -> &mut Self {
        self.current_tool = tool;
        self
    }

    pub fn set_z(&mut self, z: f32) -> &mut Self {
        self.current_z = z;
        self
    }

    pub fn set_extrusion_flow(&mut self, flow: f32) -> &mut Self {
        self.extrusion_flow = flow;
        self
    }

    pub fn set_y_shift(&mut self, shift: f32) -> &mut Self {
        self.current_pos.y -= shift - self.y_shift;
        self.y_shift = shift;
        self
    }

    pub fn disable_linear_advance(&mut self) -> &mut Self {
        match self.gcode_flavor {
            GCodeFlavor::Klipper => self.gcode += "SET_PRESSURE_ADVANCE ADVANCE=0\n",
            GCodeFlavor::RepRapFirmware => {
                self.gcode += &format!("M572 D{} S0\n", self.current_tool);
            }
            _ => self.gcode += "M900 K0\n",
        }
        self
    }

    pub fn suppress_preview(&mut self) -> &mut Self {
        self.preview_suppressed = true;
        self
    }
    pub fn resume_preview(&mut self) -> &mut Self {
        self.preview_suppressed = false;
        self
    }

    pub fn feedrate(&mut self, f: f32) -> &mut Self {
        if f != self.current_feedrate {
            let s = self.set_format_f(f);
            self.gcode += "G1";
            self.gcode += &s;
            self.gcode += "\n";
            self.current_feedrate = f;
        }
        self
    }

    pub fn gcode(&self) -> &str {
        &self.gcode
    }
    pub fn extrusions(&self) -> &[Extrusion] {
        &self.extrusions
    }
    pub fn x(&self) -> f32 {
        self.current_pos.x
    }
    pub fn y(&self) -> f32 {
        self.current_pos.y
    }
    pub fn pos(&self) -> Vec2f {
        self.current_pos
    }
    pub fn start_pos_rotated(&self) -> Vec2f {
        self.start_pos
    }
    pub fn pos_rotated(&self) -> Vec2f {
        self.rotate(self.current_pos)
    }
    pub fn elapsed_time(&self) -> f32 {
        self.elapsed_time
    }
    pub fn get_and_reset_used_filament_length(&mut self) -> f32 {
        let temp = self.used_filament_length;
        self.used_filament_length = 0.0;
        temp
    }

    /// Extrude with an explicitly provided amount of extrusion.
    pub fn extrude_explicit(
        &mut self,
        x: f32,
        y: f32,
        e: f32,
        f: f32,
        record_length: bool,
        limit_volumetric_flow: bool,
    ) -> &mut Self {
        if x == self.current_pos.x
            && y == self.current_pos.y
            && e == 0.0
            && (f == 0.0 || f == self.current_feedrate)
        {
            // Neither extrusion nor a travel move.
            return self;
        }

        let dx = x - self.current_pos.x;
        let dy = y - self.current_pos.y;
        let len = (dx * dx + dy * dy).sqrt();
        if record_length {
            self.used_filament_length += e;
        }

        // Now do the "internal rotation" with respect to the wipe tower center.
        let rotated_current_pos = self.pos_rotated();
        let rot = self.rotate(Vec2f::new(x, y));

        if !self.preview_suppressed && e > 0.0 && len > 0.0 {
            let mut width = e * self.filament_area0 / (len * self.layer_height);
            // Correct for the roundings of a squished extrusion.
            width += self.layer_height * (1.0 - PI / 4.0) as f32;
            if self.extrusions.last().map(|x| x.pos) != Some(rotated_current_pos) {
                self.extrusions
                    .push(Extrusion::new(rotated_current_pos, 0.0, self.current_tool as u32));
            }
            self.extrusions
                .push(Extrusion::new(rot, width, self.current_tool as u32));
        }

        self.gcode += "G1";
        if (rot.x - rotated_current_pos.x).abs() > EPSILON as f32 {
            let s = self.set_format_x(rot.x);
            self.gcode += &s;
        }
        if (rot.y - rotated_current_pos.y).abs() > EPSILON as f32 {
            let s = self.set_format_y(rot.y);
            self.gcode += &s;
        }

        if e != 0.0 {
            self.gcode += &Self::set_format_e(e);
        }

        let mut f = f;
        if f != 0.0 && f != self.current_feedrate {
            if limit_volumetric_flow {
                let e_speed = e / ((if len == 0.0 { e.abs() } else { len }) / f * 60.0);
                f /= 1.0f32.max(e_speed / self.max_e_speed[self.current_tool]);
            }
            let s = self.set_format_f(f);
            self.gcode += &s;
        }

        self.current_pos.x = x;
        self.current_pos.y = y;

        // Update the elapsed time with a rough estimate.
        self.elapsed_time += (if len == 0.0 { e.abs() } else { len }) / self.current_feedrate * 60.0;
        self.gcode += "\n";
        self
    }

    /// Extrude an arc with an explicitly provided amount of extrusion.
    pub fn extrude_arc_explicit(
        &mut self,
        arc: &ArcSegment,
        f: f32,
        record_length: bool,
        limit_volumetric_flow: bool,
    ) -> &mut Self {
        let end = unscaled_d(arc.end_point);
        let x = end.x as f32;
        let y = end.y as f32;
        let len = unscaled_f_scalar(arc.length);
        let e = len * self.extrusion_flow;
        if (len as f64) < EPSILON && e == 0.0 && (f == 0.0 || f == self.current_feedrate) {
            // Neither extrusion nor a travel move.
            return self;
        }
        if record_length {
            self.used_filament_length += e;
        }

        let rotated_current_pos = self.pos_rotated();
        let rot = self.rotate(Vec2f::new(x, y));

        if !self.preview_suppressed && e > 0.0 && len > 0.0 {
            let mut width = e * self.filament_area0 / (len * self.layer_height);
            width += self.layer_height * (1.0 - PI / 4.0) as f32;
            if self.extrusions.last().map(|x| x.pos) != Some(rotated_current_pos) {
                self.extrusions
                    .push(Extrusion::new(rotated_current_pos, 0.0, self.current_tool as u32));
            }
            let n = ARC_FIT_SIZE;
            for j in 0..n {
                let tmp = arc_sample(arc, j, n);
                let r = self.rotate(unscaled_f(tmp));
                self.extrusions
                    .push(Extrusion::new(r, width, self.current_tool as u32));
            }
            self.extrusions
                .push(Extrusion::new(rot, width, self.current_tool as u32));
        }
        self.gcode += if arc.direction == ArcDirection::Ccw {
            "G3"
        } else {
            "G2"
        };
        let center_offset = self.rotate(unscaled_f(arc.center())) - rotated_current_pos;
        let sx = self.set_format_x(rot.x);
        self.gcode += &sx;
        let sy = self.set_format_y(rot.y);
        self.gcode += &sy;
        self.gcode += &format!(" I{}", fixed(center_offset.x as f64, 3));
        self.gcode += &format!(" J{}", fixed(center_offset.y as f64, 3));

        if e != 0.0 {
            self.gcode += &Self::set_format_e(e);
        }

        let mut f = f;
        if f != 0.0 && f != self.current_feedrate {
            if limit_volumetric_flow {
                let e_speed = e / ((if len == 0.0 { e.abs() } else { len }) / f * 60.0);
                f /= 1.0f32.max(e_speed / self.max_e_speed[self.current_tool]);
            }
            let s = self.set_format_f(f);
            self.gcode += &s;
        }

        self.current_pos.x = x;
        self.current_pos.y = y;

        self.elapsed_time += (if len == 0.0 { e.abs() } else { len }) / self.current_feedrate * 60.0;
        self.gcode += "\n";
        self
    }

    /// `extrude_explicit(const Vec2f &dest, e, f, record_length, limit_volumetric_flow)`.
    ///
    /// Quirk preserved: upstream forwards only `record_length`, so
    /// `limit_volumetric_flow` is always `true` through this overload.
    pub fn extrude_explicit_to(&mut self, dest: Vec2f, e: f32, f: f32, record_length: bool) -> &mut Self {
        self.extrude_explicit(dest.x, dest.y, e, f, record_length, true)
    }

    /// Travel to a new XY position. `f == 0` means use the current value.
    pub fn travel(&mut self, x: f32, y: f32, f: f32) -> &mut Self {
        self.extrude_explicit(x, y, 0.0, f, false, true)
    }

    pub fn travel_to(&mut self, dest: Vec2f, f: f32) -> &mut Self {
        self.extrude_explicit(dest.x, dest.y, 0.0, f, false, true)
    }

    /// Extrude a line from the current position to x, y with the extrusion
    /// amount given by the extrusion flow.
    pub fn extrude(&mut self, x: f32, y: f32, f: f32) -> &mut Self {
        let dx = x - self.current_pos.x;
        let dy = y - self.current_pos.y;
        let e = (dx * dx + dy * dy).sqrt() * self.extrusion_flow;
        self.extrude_explicit(x, y, e, f, true, true)
    }

    pub fn extrude_arc(&mut self, arc: &ArcSegment, f: f32) -> &mut Self {
        self.extrude_arc_explicit(arc, f, true, true)
    }

    pub fn extrude_to(&mut self, dest: Vec2f, f: f32) -> &mut Self {
        self.extrude(dest.x, dest.y, f)
    }

    /// `rectangle(ld, width, height, f)`.
    pub fn rectangle(&mut self, ld: Vec2f, width: f32, height: f32, f: f32) -> &mut Self {
        let corners = [
            ld,
            ld + Vec2f::new(width, 0.0),
            ld + Vec2f::new(width, height),
            ld + Vec2f::new(0.0, height),
        ];
        let mut index_of_closest = 0usize;
        if self.x() - ld.x > ld.x + width - self.x() {
            // Closer to the right.
            index_of_closest = 1;
        }
        if self.y() - ld.y > ld.y + height - self.y() {
            // Closer to the top.
            index_of_closest = if index_of_closest == 0 { 3 } else { 2 };
        }

        let cy = self.y();
        self.travel(corners[index_of_closest].x, cy, 0.0);
        let cx = self.x();
        self.travel(cx, corners[index_of_closest].y, 0.0);

        let mut i = index_of_closest;
        loop {
            i += 1;
            if i == 4 {
                i = 0;
            }
            self.extrude_to(corners[i], f);
            if i == index_of_closest {
                break;
            }
        }
        self
    }

    /// `rectangle(const box_coordinates&, f)`.
    pub fn rectangle_box(&mut self, bx: &BoxCoordinates, f: f32) -> &mut Self {
        self.rectangle(
            Vec2f::new(bx.ld.x, bx.ld.y),
            bx.ru.x - bx.lu.x,
            bx.ru.y - bx.rd.y,
            f,
        );
        self
    }

    /// `polygon(wall_polygon, f)`.
    pub fn polygon(&mut self, wall_polygon: &Polygon, f: f32) -> &mut Self {
        let mut pl = to_polyline(wall_polygon);
        pl.points = douglas_peucker(&pl.points, wt_simplify_tolerance_scaled());
        let fitting = simplify_by_fitting_arc(&mut pl, scaled_wipe_tower_resolution());

        let mut segments: Vec<Segment> = Vec::new();
        segments_from_fitting(&pl, &fitting, &mut segments);

        let index_of_closest = self.get_closet_idx(&segments);
        if index_of_closest < 0 {
            return self;
        }
        let mut i = index_of_closest as usize;
        self.travel_to(segments[i].start, 0.0);
        if segments[i].is_arc {
            let arc = segments[i].arcsegment;
            self.extrude_arc(&arc, f);
        } else {
            self.extrude_to(segments[i].end, f);
        }
        loop {
            i = (i + 1) % segments.len();
            if i == index_of_closest as usize {
                break;
            }
            if segments[i].is_arc {
                let arc = segments[i].arcsegment;
                self.extrude_arc(&arc, f);
            } else {
                self.extrude_to(segments[i].end, f);
            }
        }
        self
    }

    /// The `get_closet_idx` lambda shared by `polygon` and `generate_path`.
    fn get_closet_idx(&self, corners: &[Segment]) -> i32 {
        let anchor = Vec2f::new(self.current_pos.x, self.current_pos.y);
        let mut closest_index = -1;
        let mut min_distance = f32::MAX;
        for (i, c) in corners.iter().enumerate() {
            let distance = squared_norm_f(c.start - anchor);
            if distance < min_distance {
                min_distance = distance;
                closest_index = i as i32;
            }
        }
        closest_index
    }

    pub fn load(&mut self, e: f32, f: f32) -> &mut Self {
        if e == 0.0 && (f == 0.0 || f == self.current_feedrate) {
            return self;
        }
        self.gcode += "G1";
        if e != 0.0 {
            self.gcode += &Self::set_format_e(e);
        }
        if f != 0.0 && f != self.current_feedrate {
            let s = self.set_format_f(f);
            self.gcode += &s;
        }
        self.gcode += "\n";
        self
    }

    pub fn retract(&mut self, e: f32, f: f32) -> &mut Self {
        self.load(-e, f)
    }

    /// Elevate the extruder head above the current print_z position.
    pub fn z_hop(&mut self, hop: f32, f: f32) -> &mut Self {
        self.gcode += &format!("G1 Z{}", fixed((self.current_z + hop) as f64, 3));
        if f != 0.0 && f != self.current_feedrate {
            let s = self.set_format_f(f);
            self.gcode += &s;
        }
        self.gcode += "\n";
        self
    }

    pub fn set_tool(&mut self, tool: usize) -> &mut Self {
        self.current_tool = tool;
        self
    }

    /// Set extruder temperature, don't wait by default.
    pub fn set_extruder_temp(&mut self, temperature: i32, wait: bool) -> &mut Self {
        self.gcode += &format!("M{} S{}\n", if wait { 109 } else { 104 }, temperature);
        self
    }

    /// Wait for a period of time (seconds).
    pub fn wait(&mut self, time: f32) -> &mut Self {
        if time == 0.0 {
            return self;
        }
        self.gcode += &format!("G4 S{}\n", fixed(time as f64, 3));
        self
    }

    /// Set speed factor override percentage.
    pub fn speed_override(&mut self, speed: i32) -> &mut Self {
        self.gcode += &format!("M220 S{speed}\n");
        self
    }

    /// BBS: BBL machines don't support speed backup (`#if 0` upstream).
    pub fn speed_override_backup(&mut self) -> &mut Self {
        self
    }

    /// BBS: BBL machines don't support speed restore (`#if 0` upstream).
    pub fn speed_override_restore(&mut self) -> &mut Self {
        self
    }

    pub fn flush_planner_queue(&mut self) -> &mut Self {
        self.gcode += "G4 S0\n";
        self
    }

    /// Reset the internal extruder counter.
    pub fn reset_extruder(&mut self) -> &mut Self {
        self.gcode += "G92 E0\n";
        self
    }

    pub fn comment_with_value(&mut self, comment: &str, value: i64) -> &mut Self {
        self.gcode += &format!(";{comment}{value}\n");
        self
    }

    pub fn set_fan(&mut self, speed: u32) -> &mut Self {
        if speed == self.last_fan_speed {
            return self;
        }
        if speed == 0 {
            self.gcode += "M107\n";
        } else {
            self.gcode += &format!("M106 S{}\n", (255.0 * speed as f64 / 100.0) as u32);
        }
        self.last_fan_speed = speed;
        self
    }

    pub fn append(&mut self, text: &str) -> &mut Self {
        self.gcode += text;
        self
    }

    pub fn wipe_path(&self) -> &[Vec2f] {
        &self.wipe_path
    }

    pub fn add_wipe_point(&mut self, pt: Vec2f) -> &mut Self {
        let r = self.rotate(pt);
        self.wipe_path.push(r);
        self
    }

    pub fn add_wipe_point_xy(&mut self, x: f32, y: f32) -> &mut Self {
        self.add_wipe_point(Vec2f::new(x, y))
    }

    /// `add_wipe_path(polygon, wipe_dist)`.
    pub fn add_wipe_path(&mut self, polygon: &Polygon, wipe_dist: f64) -> &mut Self {
        let mut wipe_dist = wipe_dist;
        let closest_idx = polygon
            .closest_point_index(scaled_vec2f(self.current_pos))
            .unwrap_or(0);
        let mut wipe_path = polygon.split_at_index(closest_idx);
        wipe_path.reverse();
        for i in 0..wipe_path.points.len() {
            if wipe_dist < EPSILON {
                break;
            }
            self.add_wipe_point(unscaled_f(wipe_path.points[i]));
            if i != 0 {
                wipe_dist -= (unscaled_d(wipe_path.points[i]) - unscaled_d(wipe_path.points[i - 1])).norm();
            }
        }
        self
    }

    /// `generate_path(pls, feedrate, retract_length, retract_speed, used_fillet)`.
    pub fn generate_path(
        &mut self,
        pls: &mut Polylines,
        feedrate: f32,
        retract_length: f32,
        retract_speed: f32,
    ) {
        let mut fittings: Vec<Vec<PathFittingData>> = Vec::with_capacity(pls.len());
        for pl in pls.iter_mut() {
            fittings.push(simplify_by_fitting_arc(pl, scaled_wipe_tower_resolution()));
        }

        let mut segments: Vec<Segment> = Vec::new();
        for (pl, fitting) in pls.iter().zip(fittings.iter()) {
            if pl.points.len() < 2 {
                continue;
            }
            segments_from_fitting(pl, fitting, &mut segments);
        }
        let index_of_closest = self.get_closet_idx(&segments);
        if index_of_closest < 0 {
            return;
        }
        let mut i = index_of_closest as usize;
        self.travel_to(segments[i].start, 0.0);
        if segments[i].is_arc {
            let arc = segments[i].arcsegment;
            self.extrude_arc(&arc, feedrate);
        } else {
            self.extrude_to(segments[i].end, feedrate);
        }
        loop {
            i = (i + 1) % segments.len();
            if i == index_of_closest as usize {
                break;
            }
            let dx = segments[i].start.x - self.current_pos.x;
            let dy = segments[i].start.y - self.current_pos.y;
            let len = (dx * dx + dy * dy).sqrt();
            if len as f64 > EPSILON {
                self.retract(retract_length, retract_speed);
                self.travel_to(segments[i].start, 600.0);
                self.retract(-retract_length, retract_speed);
            }
            if segments[i].is_arc {
                let arc = segments[i].arcsegment;
                self.extrude_arc(&arc, feedrate);
            } else {
                self.extrude_to(segments[i].end, feedrate);
            }
        }
    }

    /// `spiral_flat_ironing(center, area, step_length, feedrate)`.
    pub fn spiral_flat_ironing(&mut self, center: Vec2f, area: f32, step_length: f32, feedrate: f32) {
        let edge_length = area.sqrt();
        let mut box_max = center + Vec2f::new(step_length, step_length);
        let mut box_min = center - Vec2f::new(step_length, step_length);
        let mut n = (edge_length / step_length / 2.0).ceil() as i32;
        debug_assert!(n > 0);
        while n > 0 {
            n -= 1;
            let cy = self.current_pos.y;
            self.travel(box_max.x, cy, feedrate);
            let cx = self.current_pos.x;
            self.travel(cx, box_max.y, feedrate);
            let cy = self.current_pos.y;
            self.travel(box_min.x, cy, feedrate);
            let cx = self.current_pos.x;
            self.travel(cx, box_min.y, feedrate);

            box_max += Vec2f::new(step_length, step_length);
            box_min -= Vec2f::new(step_length, step_length);
        }
    }

    fn set_format_x(&mut self, x: f32) -> String {
        self.current_pos.x = x;
        format!(" X{}", fixed(x as f64, 3))
    }

    fn set_format_y(&mut self, y: f32) -> String {
        self.current_pos.y = y;
        format!(" Y{}", fixed(y as f64, 3))
    }

    fn set_format_e(e: f32) -> String {
        format!(" E{}", fixed(e as f64, 4))
    }

    /// `sprintf(buf, " F%d", int(floor(f + 0.5f)))`.
    fn set_format_f(&mut self, f: f32) -> String {
        self.current_feedrate = f;
        format!(" F{}", (f + 0.5).floor() as i32)
    }

    /// Rotate the point around the center of the wipe tower by the internal
    /// angle (degrees).
    fn rotate(&self, mut pt: Vec2f) -> Vec2f {
        pt.x -= self.wipe_tower_width / 2.0;
        pt.y += self.y_shift - self.wipe_tower_depth / 2.0;
        let angle: f64 = (self.internal_angle * (PI / 180.0) as f32) as f64;
        let c = angle.cos();
        let s = angle.sin();
        Vec2f::new(
            (pt.x as f64 * c - pt.y as f64 * s) as f32 + self.wipe_tower_width / 2.0,
            (pt.x as f64 * s + pt.y as f64 * c) as f32 + self.wipe_tower_depth / 2.0,
        )
    }
}

// ---------------------------------------------------------------------------
// WipeTower (WipeTower.hpp:23-582, WipeTower.cpp:1267-4437)
// ---------------------------------------------------------------------------

/// Height -> minimum depth table (`WipeTower::min_depth_per_height`).
pub const MIN_DEPTH_PER_HEIGHT: [(f32, f32); 4] = [(5.0, 5.0), (100.0, 20.0), (250.0, 40.0), (350.0, 60.0)];

/// `const double wrapping_wipe_tower_depth = 10;` (BBS).
const WRAPPING_WIPE_TOWER_DEPTH: f64 = 10.0;

/// `std::map<float, Polylines>` key: print_z, ordered numerically.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ZKey(pub f32);
impl Eq for ZKey {}
impl PartialOrd for ZKey {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}
impl Ord for ZKey {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.0.total_cmp(&other.0)
    }
}

/// A fill-in direction. `set_layer` always resets it to `Normal`; `Reversed`
/// is kept because every y-shift expression upstream still tests for it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(dead_code)]
enum WipeShape {
    Normal,
    Reversed,
}

/// `class WipeTower` (BBS).
#[derive(Debug, Clone)]
pub struct WipeTower {
    pub used_filament_ids: Vec<i32>,
    pub filament_categories: Vec<i32>,
    pub all_layers_depth: Vec<Vec<BlockDepthInfo>>,
    pub wipe_tower_blocks: Vec<WipeTowerBlock>,
    /// Upstream `WipeTowerBlock* m_cur_block`, as an index.
    cur_block: Option<usize>,

    slice_used_filaments: i32,
    enable_wrapping_detection: bool,
    enable_timelapse_print: bool,
    /// Left front corner of the wipe tower in mm.
    wipe_tower_pos: Vec2f,
    wipe_tower_width: f32,
    wipe_tower_depth: f32,
    wipe_tower_height: f32,
    /// Width of the brim (mm) from the config.
    wipe_tower_brim_width: f32,
    /// Width of the brim (mm) after generation.
    wipe_tower_brim_width_real: f32,
    internal_rotation: f32,
    /// y shift passed to the writer.
    y_shift: f32,
    /// Current Z position.
    z_pos: f32,
    /// Current layer height.
    layer_height: f32,
    travel_speed: f32,
    first_layer_speed: f32,
    /// `size_t(-1)` when not set.
    first_layer_idx: usize,

    filaments_change_length: Vec<f64>,
    cur_layer_id: usize,
    nozzle_change_result: NozzleChangeResult,
    filament_map: Vec<i32>,
    has_tpu_filament: bool,
    is_multi_extruder: bool,
    use_gap_wall: bool,
    use_rib_wall: bool,
    rib_length: f32,
    rib_width: f32,
    extra_rib_length: f32,
    used_fillet: bool,
    rib_offset: Vec2f,
    tower_framework: bool,

    bridging: f32,
    no_sparse_layers: bool,
    adhesion: bool,
    gcode_flavor: GCodeFlavor,

    /// Width of an extrusion line, also a perimeter spacing for 100% infill.
    perimeter_width: f32,
    nozzle_change_perimeter_width: f32,
    /// Derived from the perimeter width, layer height and filament diameter.
    extrusion_flow: f32,

    /// Extruder specific parameters.
    filpar: Vec<FilamentParameters>,

    /// Layer change counter for the output statistics.
    num_layer_changes: u32,
    /// Tool change counter for the output statistics.
    num_tool_changes: u32,
    current_shape: WipeShape,
    current_tool: usize,

    /// Current y position at the wipe tower.
    depth_traversed: f32,
    current_layer_finished: bool,
    left_to_right: bool,
    extra_spacing: f32,
    tpu_fixed_spacing: f32,
    wall_skip_points: Vec<Vec2f>,
    outer_wall: BTreeMap<ZKey, Polylines>,
    flat_ironing: bool,

    /// Information about all layers and tool changes (filled by `plan_toolchange`).
    plan: Vec<WipeTowerInfo>,
    /// Upstream `m_layer_info` iterator into `m_plan`, as an index.
    layer_info: usize,

    /// Used filament length per extruder.
    used_filament_length: Vec<f32>,
}

/// `Width_To_Nozzle_Ratio`: desired line width in multiples of nozzle diameter.
const WIDTH_TO_NOZZLE_RATIO: f32 = 1.25;
/// `WT_EPSILON`.
const WT_EPSILON: f32 = 1e-3;

impl WipeTower {
    /// `WipeTower::never_skip_tag()`.
    pub fn never_skip_tag() -> &'static str {
        "_GCODE_WIPE_TOWER_NEVER_SKIP_TAG"
    }

    /// `WipeTower::get_limit_depth_by_height(max_height)`.
    pub fn get_limit_depth_by_height(max_height: f32) -> f32 {
        let mut min_wipe_tower_depth = 0.0f32;
        let table = &MIN_DEPTH_PER_HEIGHT;
        let mut it = 0usize;
        while it < table.len() {
            let curr = table[it];
            // Lower than the first member.
            if curr.0 >= max_height {
                min_wipe_tower_depth = curr.1;
                break;
            }
            it += 1;
            // The last member: use its depth.
            if it == table.len() {
                min_wipe_tower_depth = curr.1;
                break;
            }
            // Between this and the next member: interpolate linearly.
            let next = table[it];
            if next.0 > max_height {
                let height_diff = next.0 - curr.0;
                let min_depth_base = curr.1;
                let depth_diff = next.1 - curr.1;
                min_wipe_tower_depth = min_depth_base + (max_height - curr.0) / height_diff * depth_diff;
                break;
            }
        }
        min_wipe_tower_depth
    }

    /// `WipeTower::get_auto_brim_by_height(max_height)`.
    pub fn get_auto_brim_by_height(max_height: f32) -> f32 {
        if max_height < 100.0 {
            return max_height / 100.0 * 8.0;
        }
        8.0
    }

    /// `WipeTower::rib_section(width, depth, rib_length, rib_width, fillet_wall)`:
    /// the 2D footprint of a rib-walled tower.
    pub fn rib_section(
        width: f32,
        depth: f32,
        rib_length: f32,
        rib_width: f32,
        fillet_wall: bool,
    ) -> Polygon {
        let mut res = Polygon::new();
        res.points.resize(16, Point::default());
        let theta = (width / depth).atan();
        let costheta = theta.cos();
        let sintheta = theta.sin();
        let w = rib_width / 2.0;
        let diag = (width * width + depth * depth).sqrt();
        let l = (rib_length - diag) / 2.0;
        let diag_dir1 = normalized_f(Vec2f::new(width, depth));
        let diag_dir1_perp = Vec2f::new(-diag_dir1.y, diag_dir1.x);
        let diag_dir2 = normalized_f(Vec2f::new(-width, depth));
        let diag_dir2_perp = Vec2f::new(-diag_dir2.y, diag_dir2.x);
        let p = [
            Vec2f::new(0.0, 0.0),
            Vec2f::new(width, 0.0),
            Vec2f::new(width, depth),
            Vec2f::new(0.0, depth),
        ];
        res.points[0] = scaled_vec2f(Vec2f::new(p[0].x, p[0].y + w / sintheta));
        res.points[1] = scaled_vec2f(p[0] - diag_dir1 * l + diag_dir1_perp * w);
        res.points[2] = scaled_vec2f(p[0] - diag_dir1 * l - diag_dir1_perp * w);
        res.points[3] = scaled_vec2f(Vec2f::new(p[0].x + w / costheta, p[0].y));

        res.points[4] = scaled_vec2f(Vec2f::new(p[1].x - w / costheta, p[1].y));
        res.points[5] = scaled_vec2f(p[1] - diag_dir2 * l + diag_dir2_perp * w);
        res.points[6] = scaled_vec2f(p[1] - diag_dir2 * l - diag_dir2_perp * w);
        res.points[7] = scaled_vec2f(Vec2f::new(p[1].x, p[1].y + w / sintheta));

        res.points[8] = scaled_vec2f(Vec2f::new(p[2].x, p[2].y - w / sintheta));
        res.points[9] = scaled_vec2f(p[2] + diag_dir1 * l - diag_dir1_perp * w);
        res.points[10] = scaled_vec2f(p[2] + diag_dir1 * l + diag_dir1_perp * w);
        res.points[11] = scaled_vec2f(Vec2f::new(p[2].x - w / costheta, p[2].y));

        res.points[12] = scaled_vec2f(Vec2f::new(p[3].x + w / costheta, p[3].y));
        res.points[13] = scaled_vec2f(p[3] + diag_dir2 * l - diag_dir2_perp * w);
        res.points[14] = scaled_vec2f(p[3] + diag_dir2 * l + diag_dir2_perp * w);
        res.points[15] = scaled_vec2f(Vec2f::new(p[3].x, p[3].y - w / sintheta));
        res.remove_duplicate_points();
        if fillet_wall {
            res = rounding_polygon(&res);
        }
        res.points.shrink_to_fit();
        res
    }

    /// `WipeTower(config, plate_idx, plate_origin, initial_tool, wipe_tower_height,
    /// slice_used_filaments)`.
    pub fn new(
        config: &PrintConfig,
        plate_idx: usize,
        _plate_origin: Vec3d,
        initial_tool: usize,
        wipe_tower_height: f32,
        slice_used_filaments: &[u32],
    ) -> Self {
        let mut wt = Self {
            used_filament_ids: Vec::new(),
            filament_categories: Vec::new(),
            all_layers_depth: Vec::new(),
            wipe_tower_blocks: Vec::new(),
            cur_block: None,
            slice_used_filaments: slice_used_filaments.len() as i32,
            // `m_wrapping_detection_layers` (upstream: `int(value && size > 2)`,
            // a bool) is read only by the legacy `plan_tower`, not ported.
            enable_wrapping_detection: config.enable_wrapping_detection(),
            enable_timelapse_print: config.timelapse_type() == TimelapseType::Smooth,
            wipe_tower_pos: Vec2f::new(
                get_at(config.wipe_tower_x(), plate_idx) as f32,
                get_at(config.wipe_tower_y(), plate_idx) as f32,
            ),
            wipe_tower_width: config.prime_tower_width() as f32,
            wipe_tower_depth: 0.0,
            wipe_tower_height,
            wipe_tower_brim_width: config.prime_tower_brim_width() as f32,
            wipe_tower_brim_width_real: 0.0,
            internal_rotation: 0.0,
            y_shift: 0.0,
            z_pos: 0.0,
            layer_height: 0.0,
            travel_speed: config.travel_speed() as f32,
            first_layer_speed: 0.0,
            first_layer_idx: usize::MAX,
            filaments_change_length: config.filament_change_length().to_vec(),
            cur_layer_id: 0,
            nozzle_change_result: NozzleChangeResult::default(),
            filament_map: Vec::new(),
            has_tpu_filament: false,
            is_multi_extruder: config.nozzle_diameter().len() > 1,
            use_gap_wall: config.prime_tower_skip_points(),
            use_rib_wall: config.wipe_tower_wall_type() == WipeTowerWallType::Rib,
            rib_length: 0.0,
            rib_width: config.wipe_tower_rib_width() as f32,
            extra_rib_length: config.wipe_tower_extra_rib_length() as f32,
            used_fillet: config.wipe_tower_fillet_wall(),
            rib_offset: Vec2f::new(0.0, 0.0),
            tower_framework: config.prime_tower_enable_framework(),
            // `m_bridging(float(config.wipe_tower_bridging))` is commented out
            // upstream in favour of a constant.
            bridging: 10.0,
            no_sparse_layers: config.wipe_tower_no_sparse_layers(),
            adhesion: true,
            gcode_flavor: config.gcode_flavor(),
            perimeter_width: 0.4 * WIDTH_TO_NOZZLE_RATIO,
            nozzle_change_perimeter_width: 0.4 * WIDTH_TO_NOZZLE_RATIO,
            extrusion_flow: 0.038,
            filpar: Vec::new(),
            num_layer_changes: 0,
            num_tool_changes: 0,
            current_shape: WipeShape::Normal,
            current_tool: initial_tool,
            depth_traversed: 0.0,
            current_layer_finished: false,
            left_to_right: true,
            extra_spacing: (config.prime_tower_infill_gap() as f32) / 100.0,
            tpu_fixed_spacing: 2.0,
            wall_skip_points: Vec::new(),
            outer_wall: BTreeMap::new(),
            flat_ironing: config.prime_tower_flat_ironing(),
            plan: Vec::new(),
            layer_info: 0,
            used_filament_length: Vec::new(),
        };
        wt.flat_ironing = wt.flat_ironing && wt.use_gap_wall;
        // Read the absolute value of the first layer speed.
        let default_speed = 60.0f32;
        wt.first_layer_speed = config.initial_layer_speed() as f32;
        if wt.first_layer_speed == 0.0 {
            wt.first_layer_speed = default_speed / 2.0;
        }
        // The bed shape / bottom-left corner upstream computes next is read only
        // by the legacy priming, which is not ported.
        wt
    }

    /// `set_extruder(idx, config)`: the extruder & material properties.
    pub fn set_extruder(&mut self, idx: usize, config: &PrintConfig) {
        self.filpar.push(FilamentParameters::default());
        debug_assert_eq!(self.filpar.len() - 1, idx);

        let material = config
            .filament_type()
            .get(idx)
            .or_else(|| config.filament_type().first())
            .cloned()
            .unwrap_or_default();
        self.filpar[idx].material = material;
        self.filpar[idx].is_soluble = get_at(config.filament_soluble(), idx) != 0;
        self.filpar[idx].is_support = get_at(config.filament_is_support(), idx) != 0;
        self.filpar[idx].nozzle_temperature = get_at(config.nozzle_temperature(), idx);
        self.filpar[idx].nozzle_temperature_initial_layer =
            get_at(config.nozzle_temperature_initial_layer(), idx);
        self.filpar[idx].category = get_at(config.filament_adhesiveness_category(), idx);

        // `float((M_PI/4.f) * pow(diameter, 2))`.
        self.filpar[idx].filament_area =
            ((PI / 4.0) * get_at(config.filament_diameter(), idx).powi(2)) as f32;
        let nozzle_diameter = get_at(config.nozzle_diameter(), idx) as f32;
        self.filpar[idx].nozzle_diameter = nozzle_diameter;

        let max_vol_speed = get_at(config.filament_max_volumetric_speed(), idx) as f32;
        if max_vol_speed != 0.0 {
            self.filpar[idx].max_e_speed = max_vol_speed / self.filament_area();
        }

        // All extruders are now assumed to have the same diameter.
        self.perimeter_width = nozzle_diameter * WIDTH_TO_NOZZLE_RATIO;
        self.nozzle_change_perimeter_width = 2.0 * self.perimeter_width;

        let new_len = self.used_filament_length.len().max(idx + 1);
        self.used_filament_length.resize(new_len, 0.0);

        self.filpar[idx].retract_length = get_at(config.retraction_length(), idx) as f32;
        self.filpar[idx].retract_speed = get_at(config.retraction_speed(), idx) as f32;
        self.filpar[idx].wipe_dist = get_at(config.wipe_distance(), idx) as f32;
    }

    /// `filament_area()`: all extruders are assumed to have the same filament
    /// diameter.
    fn filament_area(&self) -> f32 {
        self.filpar[0].filament_area
    }

    /// `extrusion_flow(layer_height)`: a negative height returns the current flow.
    pub fn extrusion_flow(&self, layer_height: f32) -> f32 {
        if layer_height < 0.0 {
            return self.extrusion_flow;
        }
        layer_height * (self.perimeter_width - layer_height * (1.0 - PI as f32 / 4.0)) / self.filament_area()
    }

    /// `nozzle_change_extrusion_flow(layer_height)`.
    pub fn nozzle_change_extrusion_flow(&self, layer_height: f32) -> f32 {
        if layer_height < 0.0 {
            return self.extrusion_flow;
        }
        layer_height * (self.nozzle_change_perimeter_width - layer_height * (1.0 - PI as f32 / 4.0))
            / self.filament_area()
    }

    /// `volume_to_length(volume, line_width, layer_height)`.
    fn volume_to_length(volume: f32, line_width: f32, layer_height: f32) -> f32 {
        0.0f32.max(volume / (layer_height * (line_width - layer_height * (1.0 - PI as f32 / 4.0))))
    }

    pub fn get_extrusion_flow(&self) -> f32 {
        self.extrusion_flow
    }
    pub fn get_depth(&self) -> f32 {
        self.wipe_tower_depth
    }
    pub fn get_brim_width(&self) -> f32 {
        self.wipe_tower_brim_width_real
    }
    /// `get_bbx()`: the first (lowest) layer's outer wall, including the brim.
    pub fn get_bbx(&self) -> BoundingBoxf {
        let Some((_, first)) = self.outer_wall.iter().next() else {
            // `BoundingBoxf({Vec2d(0,0)})`.
            return BoundingBoxf::from_points(&[Vec2d::new(0.0, 0.0)]);
        };
        let bx = get_extents_polylines(first);
        let mut res = BoundingBoxf::new();
        res.min = unscaled_d(bx.min);
        res.max = unscaled_d(bx.max);
        res.defined = true;
        res
    }
    pub fn get_outer_wall(&self) -> &BTreeMap<ZKey, Polylines> {
        &self.outer_wall
    }
    pub fn get_height(&self) -> f32 {
        self.wipe_tower_height
    }
    pub fn get_layer_height(&self) -> f32 {
        self.layer_height
    }
    pub fn get_rib_length(&self) -> f32 {
        self.rib_length
    }
    pub fn get_rib_width(&self) -> f32 {
        self.rib_width
    }
    pub fn get_rib_offset(&self) -> Vec2f {
        self.rib_offset
    }
    /// The wipe tower position (left front corner, mm).
    pub fn position(&self) -> Vec2f {
        self.wipe_tower_pos
    }
    pub fn width(&self) -> f32 {
        self.wipe_tower_width
    }
    /// Is the current layer finished?
    pub fn layer_finished(&self) -> bool {
        self.current_layer_finished
    }
    pub fn get_used_filament(&self) -> Vec<f32> {
        self.used_filament_length.clone()
    }
    pub fn get_number_of_toolchanges(&self) -> i32 {
        self.num_tool_changes as i32
    }
    pub fn set_filament_map(&mut self, filament_map: Vec<i32>) {
        self.filament_map = filament_map;
    }
    pub fn set_has_tpu_filament(&mut self, has_tpu: bool) {
        self.has_tpu_filament = has_tpu;
    }
    pub fn has_tpu_filament(&self) -> bool {
        self.has_tpu_filament
    }
    pub fn set_used_filament_ids(&mut self, used_filament_ids: Vec<i32>) {
        self.used_filament_ids = used_filament_ids;
    }
    pub fn set_filament_categories(&mut self, filament_categories: Vec<i32>) {
        self.filament_categories = filament_categories;
    }
    /// `set_last_layer_extruder_fill(extruder_fill)`.
    pub fn set_last_layer_extruder_fill(&mut self, extruder_fill: bool) {
        if let Some(last) = self.plan.last_mut() {
            last.extruder_fill = extruder_fill;
        }
    }
    /// The planned layers, for tests and diagnostics.
    pub fn plan(&self) -> &[WipeTowerInfo] {
        &self.plan
    }

    fn is_first_layer(&self) -> bool {
        self.layer_info == self.first_layer_idx
    }

    /// `*m_layer_info`.
    fn li(&self) -> &WipeTowerInfo {
        &self.plan[self.layer_info]
    }

    /// `set_layer(print_z, layer_height, max_tool_changes, is_first_layer, is_last_layer)`.
    pub fn set_layer(
        &mut self,
        print_z: f32,
        layer_height: f32,
        _max_tool_changes: usize,
        is_first_layer: bool,
        _is_last_layer: bool,
    ) {
        self.z_pos = print_z;
        self.layer_height = layer_height;
        self.depth_traversed = 0.0;
        self.current_layer_finished = false;
        self.current_shape = WipeShape::Normal;
        if is_first_layer {
            self.num_layer_changes = 0;
            self.num_tool_changes = 0;
        } else {
            self.num_layer_changes += 1;
        }

        // Extrusion flow from the desired line width, nozzle diameter, filament
        // diameter and layer height.
        self.extrusion_flow = self.extrusion_flow(layer_height);

        // Advance the layer_info iterator, making sure we got it right.
        while !self.plan.is_empty()
            && self.plan[self.layer_info].z < print_z - WT_EPSILON
            && self.layer_info + 1 != self.plan.len()
        {
            self.layer_info += 1;
        }
    }

    /// `is_tpu_filament(filament_id)`.
    fn is_tpu_filament(&self, filament_id: usize) -> bool {
        self.filpar[filament_id].material == "TPU"
    }

    /// `construct_tcr(writer, priming, old_tool, is_finish, is_tool_change, purge_volume)`.
    fn construct_tcr(
        &self,
        writer: WipeTowerWriter,
        priming: bool,
        old_tool: usize,
        is_finish: bool,
        is_tool_change: bool,
        purge_volume: f32,
    ) -> ToolChangeResult {
        let start_pos = writer.start_pos_rotated();
        let end_pos = if priming {
            writer.pos()
        } else {
            writer.pos_rotated()
        };
        ToolChangeResult {
            priming,
            initial_tool: old_tool as i32,
            new_tool: self.current_tool as i32,
            print_z: self.z_pos,
            layer_height: self.layer_height,
            elapsed_time: writer.elapsed_time(),
            start_pos,
            end_pos,
            gcode: writer.gcode,
            extrusions: writer.extrusions,
            wipe_path: writer.wipe_path,
            is_finish_first: is_finish,
            nozzle_change_result: self.nozzle_change_result.clone(),
            is_tool_change,
            tool_change_start_pos: if is_tool_change {
                start_pos
            } else {
                Vec2f::new(0.0, 0.0)
            },
            purge_volume,
            force_travel: false,
        }
    }

    /// `construct_block_tcr(writer, priming, filament_id, is_finish, purge_volume)`.
    fn construct_block_tcr(
        &self,
        writer: WipeTowerWriter,
        priming: bool,
        filament_id: usize,
        is_finish: bool,
        purge_volume: f32,
    ) -> ToolChangeResult {
        let start_pos = writer.start_pos_rotated();
        let end_pos = if priming {
            writer.pos()
        } else {
            writer.pos_rotated()
        };
        ToolChangeResult {
            priming,
            initial_tool: filament_id as i32,
            new_tool: filament_id as i32,
            print_z: self.z_pos,
            layer_height: self.layer_height,
            elapsed_time: writer.elapsed_time(),
            start_pos,
            end_pos,
            gcode: writer.gcode,
            extrusions: writer.extrusions,
            wipe_path: writer.wipe_path,
            is_finish_first: is_finish,
            is_tool_change: false,
            tool_change_start_pos: Vec2f::new(0.0, 0.0),
            purge_volume,
            nozzle_change_result: NozzleChangeResult::default(),
            force_travel: false,
        }
    }

    fn new_writer(&self, layer_height: f32, line_width: f32) -> WipeTowerWriter {
        WipeTowerWriter::new(layer_height, line_width, self.gcode_flavor, &self.filpar)
    }

    /// `plan_toolchange(z_par, layer_height_par, old_tool, new_tool, wipe_volume, purge_volume)`:
    /// append a tool change to `m_plan` and reserve its depth on the tower.
    pub fn plan_toolchange(
        &mut self,
        z_par: f32,
        layer_height_par: f32,
        old_tool: usize,
        new_tool: usize,
        wipe_volume: f32,
        purge_volume: f32,
    ) {
        debug_assert!(self.plan.is_empty() || self.plan.last().unwrap().z <= z_par + WT_EPSILON);

        // A new layer: add it to the plan first.
        if self.plan.is_empty() || self.plan.last().unwrap().z + WT_EPSILON < z_par {
            self.plan.push(WipeTowerInfo::new(z_par, layer_height_par));
        }

        if self.first_layer_idx == usize::MAX && (!self.no_sparse_layers || old_tool != new_tool) {
            self.first_layer_idx = self.plan.len() - 1;
        }

        if old_tool == new_tool {
            // A new layer without tool changes: done.
            return;
        }

        // An actual tool change: calculate the depth to reserve on the tower.
        let mut depth = 0.0f32;
        let width = self.wipe_tower_width - 2.0 * self.perimeter_width;

        // BBS: if the wipe tower is too narrow the depth would be infinite.
        if width as f64 <= EPSILON {
            return;
        }

        let length_to_extrude = Self::volume_to_length(wipe_volume, self.perimeter_width, layer_height_par);
        depth += (length_to_extrude / width).ceil() * self.perimeter_width;

        let mut nozzle_change_depth = 0.0f32;
        if !self.filament_map.is_empty() && self.filament_map[old_tool] != self.filament_map[new_tool] {
            let e_flow = self.nozzle_change_extrusion_flow(layer_height_par) as f64;
            let length = self.filaments_change_length[old_tool] / e_flow;
            let nozzle_change_line_count =
                (length / (self.wipe_tower_width - 2.0 * self.nozzle_change_perimeter_width) as f64) as i32
                    + 1;
            if self.has_tpu_filament() {
                nozzle_change_depth = self.tpu_fixed_spacing
                    * nozzle_change_line_count as f32
                    * self.nozzle_change_perimeter_width;
            } else {
                nozzle_change_depth = nozzle_change_line_count as f32 * self.nozzle_change_perimeter_width;
            }
            depth += nozzle_change_depth;
        }
        let tool_change = ToolChangeInfo {
            old_tool,
            new_tool,
            required_depth: depth,
            ramming_depth: 0.0,
            first_wipe_line: 0.0,
            wipe_volume,
            wipe_length: length_to_extrude,
            nozzle_change_depth,
            purge_volume,
        };
        self.plan.last_mut().unwrap().tool_changes.push(tool_change);
    }

    /// `get_next_pos(cleaning_box, wipe_length)`.
    fn get_next_pos(&self, cleaning_box: &BoxCoordinates, wipe_length: f32) -> Vec2f {
        let xl = cleaning_box.ld.x;
        let xr = cleaning_box.rd.x;
        let line_count = (wipe_length / (xr - xl)) as i32;

        let dy = self.li().extra_spacing * self.perimeter_width;
        let y_offset = line_count as f32 * dy;
        let pos_offset = Vec2f::new(0.0, self.depth_traversed);

        let index = self.cur_layer_id % 4;
        let offset = Vec2f::new(0.0, 0.0);
        match index % 4 {
            0 => offset + cleaning_box.ld + pos_offset,
            1 => -offset + cleaning_box.rd + pos_offset + Vec2f::new(0.0, y_offset),
            2 => -offset + cleaning_box.rd + pos_offset,
            _ => offset + cleaning_box.ld + pos_offset + Vec2f::new(0.0, y_offset),
        }
    }

    /// `align_perimeter(perimeter_box)`.
    fn align_perimeter(&self, perimeter_box: &BoxCoordinates) -> BoxCoordinates {
        let mut aligned_box = *perimeter_box;

        let spacing = self.extra_spacing * self.perimeter_width;
        // `perimeter_box.lu(1) - m_perimeter_width - EPSILON`: float - float - double.
        let mut up: f32 = ((perimeter_box.lu.y - self.perimeter_width) as f64 - EPSILON) as f32;
        up = align_ceil(up, spacing);
        up += self.perimeter_width;
        up = up.min(self.wipe_tower_depth);

        let mut down: f32 = ((perimeter_box.ld.y - self.perimeter_width) as f64 + EPSILON) as f32;
        down = align_floor(down, spacing);
        down += self.perimeter_width;
        down = down.max(-self.y_shift);

        aligned_box.lu.y = up;
        aligned_box.ru.y = up;
        aligned_box.ld.y = down;
        aligned_box.rd.y = down;
        aligned_box
    }

    /// `tool_change((unsigned int)-1)`: the final purge.
    ///
    /// Upstream's `tool_change` for a real tool belongs to the legacy generator
    /// (see the module doc). With `tool == -1` everything between the frame
    /// comments is `toolchange_Unload`, which is `#if 0` for BBL printers, so
    /// this is the whole reachable body.
    pub fn final_purge(&mut self) -> ToolChangeResult {
        self.nozzle_change_result.gcode.clear();
        // The filament-map test needs `tool < m_filament_map.size()`: false for -1.

        let old_tool = self.current_tool;
        let wipe_depth = 0.0f32;
        let nozzle_change_depth = 0.0f32;
        let purge_volume = 0.0f32;

        let mut writer = self.new_writer(self.layer_height, self.perimeter_width);
        writer
            .set_extrusion_flow(self.extrusion_flow)
            .set_z(self.z_pos)
            .set_initial_tool(self.current_tool)
            .set_y_shift(self.y_shift)
            .append(";--------------------\n; CP TOOLCHANGE START\n")
            .comment_with_value(" toolchange #", self.num_tool_changes as i64 + 1);

        writer.speed_override_backup();
        writer.speed_override(100);

        // `toolchange_Unload(...)`: compiled out for BBL printers.

        self.depth_traversed += wipe_depth - nozzle_change_depth;

        writer.speed_override_restore();
        writer
            .feedrate(self.travel_speed * 60.0)
            .flush_planner_queue()
            .reset_extruder()
            .append("; CP TOOLCHANGE END\n;------------------\n\n\n");

        if self.current_tool < self.used_filament_length.len() {
            let used = writer.get_and_reset_used_filament_length();
            self.used_filament_length[self.current_tool] += used;
        }

        self.construct_tcr(writer, false, old_tool, false, true, purge_volume)
    }

    /// `toolchange_Change(writer, new_tool, new_material)`: switch the tool.
    ///
    /// The custom G-code blocks are placeholders the exporter substitutes.
    fn toolchange_change(&mut self, writer: &mut WipeTowerWriter, new_tool: usize) {
        // Ask the writer how much of the old filament we consumed.
        if self.current_tool < self.used_filament_length.len() {
            let used = writer.get_and_reset_used_filament_length();
            self.used_filament_length[self.current_tool] += used;
        }

        writer.append("[filament_end_gcode]\n");
        writer.append("[change_filament_gcode]\n");

        // BBS: the travel is done in GCode::append_tcr() for lazy_lift.

        // The Tn command is inserted later, only if the user does not provide a
        // custom tool change G-code.
        writer.set_tool(new_tool);
        writer.append("[filament_start_gcode]\n");

        writer.flush_planner_queue();
        self.current_tool = new_tool;
    }

    // -----------------------------------------------------------------------
    // The writer helpers that read tower state (WipeTower.cpp:808-880)
    // -----------------------------------------------------------------------

    /// `WipeTowerWriter::rectangle_fill_box(wipe_tower, ld, width, height, f)`.
    fn writer_rectangle_fill_box_ld(
        &self,
        writer: &mut WipeTowerWriter,
        ld: Vec2f,
        width: f32,
        height: f32,
        f: f32,
    ) {
        let need_change_flow = self.need_thick_bridge_flow(ld.y);

        let corners = [
            ld,
            ld + Vec2f::new(width, 0.0),
            ld + Vec2f::new(width, height),
            ld + Vec2f::new(0.0, height),
        ];
        let mut index_of_closest = 0usize;
        if writer.x() - ld.x > ld.x + width - writer.x() {
            // Closer to the right.
            index_of_closest = 1;
        }
        if writer.y() - ld.y > ld.y + height - writer.y() {
            // Closer to the top.
            index_of_closest = if index_of_closest == 0 { 3 } else { 2 };
        }

        let cy = writer.y();
        writer.travel(corners[index_of_closest].x, cy, 0.0);
        let cx = writer.x();
        writer.travel(cx, corners[index_of_closest].y, 0.0);

        let mut i = index_of_closest;
        let mut flow_changed = false;
        loop {
            i += 1;
            if i == 4 {
                i = 0;
            }
            if need_change_flow {
                if i == 1 {
                    // Bridge flow in the bridge area, with a note for the G-code
                    // checker when the flow changes.
                    writer.set_extrusion_flow(self.extrusion_flow(0.2));
                    writer.append(&format!(";{}{}\n", tag(ETags::Height), std_to_string_f(0.2)));
                    flow_changed = true;
                } else if i == 2 && flow_changed {
                    writer.set_extrusion_flow(self.get_extrusion_flow());
                    writer.append(&format!(
                        ";{}{}\n",
                        tag(ETags::Height),
                        std_to_string_f(writer.layer_height as f64)
                    ));
                }
            }
            writer.extrude_to(corners[i], f);
            if i == index_of_closest {
                break;
            }
        }
    }

    /// `WipeTowerWriter::line(wipe_tower, p0, p1, f)`.
    fn writer_line(&self, writer: &mut WipeTowerWriter, mut p0: Vec2f, mut p1: Vec2f, f: f32) {
        let need_change_flow = self.need_thick_bridge_flow(p0.y);
        if need_change_flow {
            writer.set_extrusion_flow(self.extrusion_flow(0.2));
            writer.append(&format!(";{}{}\n", tag(ETags::Height), std_to_string_f(0.2)));
        }
        if (writer.x() - p0.x).abs() > (writer.x() - p1.x).abs() {
            std::mem::swap(&mut p0, &mut p1);
        }
        let cy = writer.y();
        writer.travel(p0.x, cy, 0.0);
        let cx = writer.x();
        writer.travel(cx, p0.y, 0.0);
        writer.extrude_to(p1, f);
        if need_change_flow {
            writer.set_extrusion_flow(self.get_extrusion_flow());
            writer.append(&format!(
                ";{}{}\n",
                tag(ETags::Height),
                std_to_string_f(writer.layer_height as f64)
            ));
        }
    }

    /// `WipeTowerWriter::rectangle_fill_box(wipe_tower, fill_box, finish_rect_wipe_path, f)`.
    fn writer_rectangle_fill_box(
        &self,
        writer: &mut WipeTowerWriter,
        fill_box: &BoxCoordinates,
        finish_rect_wipe_path: &mut Vec<Vec2f>,
        f: f32,
    ) {
        let width = fill_box.rd.x - fill_box.ld.x;
        let height = fill_box.ru.y - fill_box.rd.y;
        if height > self.perimeter_width - WT_EPSILON {
            self.writer_rectangle_fill_box_ld(writer, fill_box.ld, width, height, f);
            let pos = writer.pos();
            let target = if pos == fill_box.ld {
                fill_box.rd
            } else if pos == fill_box.rd {
                fill_box.ru
            } else if pos == fill_box.ru {
                fill_box.lu
            } else {
                fill_box.ld
            };
            finish_rect_wipe_path.push(writer.pos());
            finish_rect_wipe_path.push(target);
        } else if height > WT_EPSILON {
            // Quirk preserved: upstream's `line(this, ld, rd)` passes no feedrate.
            self.writer_line(writer, fill_box.ld, fill_box.rd, 0.0);
            let target = if writer.pos() == fill_box.ld {
                fill_box.rd
            } else {
                fill_box.ld
            };
            finish_rect_wipe_path.push(writer.pos());
            finish_rect_wipe_path.push(target);
        }
    }

    // -----------------------------------------------------------------------
    // The block generator (WipeTower.cpp:2718-4437)
    // -----------------------------------------------------------------------

    /// `get_wall_skip_points(layer)`: where the gap wall leaves a gap for each
    /// tool change's start.
    fn get_wall_skip_points(&mut self, layer: &WipeTowerInfo) {
        self.wall_skip_points.clear();
        let mut cur_block_depth: HashMap<i32, f32> = HashMap::new();
        for tool_change in &layer.tool_changes {
            let old_filament = tool_change.old_tool;
            let new_filament = tool_change.new_tool;
            let mut spacing = self.li().extra_spacing;
            if self.has_tpu_filament() && self.li().extra_spacing < self.tpu_fixed_spacing {
                spacing = 1.0;
            }
            let nozzle_change_depth = tool_change.nozzle_change_depth * spacing;
            let new_cat = self.filpar[new_filament].category;
            let Some(block_idx) = self.get_block_by_category_ro(new_cat) else {
                continue;
            };
            let wipe_depth = (tool_change.wipe_length / (self.wipe_tower_width - 2.0 * self.perimeter_width))
                .ceil()
                * self.perimeter_width
                * layer.extra_spacing;
            let block_start_depth = self.wipe_tower_blocks[block_idx].start_depth;
            let mut process_depth = *cur_block_depth.entry(new_cat).or_insert(block_start_depth);
            if !self.filament_map.is_empty()
                && new_filament < self.filament_map.len()
                && self.filament_map[old_filament] != self.filament_map[new_filament]
            {
                if self.filament_categories[new_filament] == self.filament_categories[old_filament] {
                    process_depth += nozzle_change_depth;
                } else {
                    let old_cat = self.filpar[old_filament].category;
                    if let std::collections::hash_map::Entry::Vacant(e) = cur_block_depth.entry(old_cat) {
                        let Some(old_block) = self.get_block_by_category_ro(old_cat) else {
                            continue;
                        };
                        e.insert(self.wipe_tower_blocks[old_block].start_depth);
                    }
                    *cur_block_depth.get_mut(&old_cat).unwrap() += nozzle_change_depth;
                }
            }
            {
                let index = self.cur_layer_id % 4;
                let res = match index % 4 {
                    0 => Vec2f::new(0.0, process_depth),
                    1 => Vec2f::new(
                        self.wipe_tower_width,
                        process_depth + wipe_depth - layer.extra_spacing * self.perimeter_width,
                    ),
                    2 => Vec2f::new(self.wipe_tower_width, process_depth),
                    _ => Vec2f::new(
                        0.0,
                        process_depth + wipe_depth - layer.extra_spacing * self.perimeter_width,
                    ),
                };
                self.wall_skip_points.push(res);
            }
            cur_block_depth.insert(
                new_cat,
                process_depth + tool_change.required_depth
                    - tool_change.nozzle_change_depth * layer.extra_spacing,
            );
        }
    }

    /// `tool_change_new(new_tool, solid_toolchange, solid_nozzlechange)`.
    fn tool_change_new(
        &mut self,
        new_tool: usize,
        solid_toolchange: bool,
        solid_nozzlechange: bool,
    ) -> ToolChangeResult {
        self.nozzle_change_result.gcode.clear();
        if !self.filament_map.is_empty()
            && new_tool < self.filament_map.len()
            && self.filament_map[self.current_tool] != self.filament_map[new_tool]
        {
            self.nozzle_change_result =
                self.nozzle_change_new(self.current_tool, new_tool, solid_nozzlechange);
        }

        let old_tool = self.current_tool;
        let mut wipe_depth = 0.0f32;
        let mut wipe_length = 0.0f32;
        let mut purge_volume = 0.0f32;
        let mut nozzle_change_depth = 0.0f32;
        let mut nozzle_change_line_count = 0i32;

        for b in &self.li().tool_changes {
            if b.new_tool == new_tool {
                wipe_length = b.wipe_length;
                wipe_depth = b.required_depth;
                purge_volume = b.purge_volume;
                nozzle_change_depth = b.nozzle_change_depth;
                if self.has_tpu_filament() {
                    nozzle_change_line_count = (((b.nozzle_change_depth + WT_EPSILON)
                        / self.nozzle_change_perimeter_width)
                        / 2.0) as i32;
                } else {
                    nozzle_change_line_count =
                        ((b.nozzle_change_depth + WT_EPSILON) / self.nozzle_change_perimeter_width) as i32;
                }
                break;
            }
        }

        let Some(block) = self.get_block_by_category_ro(self.filpar[new_tool].category) else {
            debug_assert!(false, "tool_change_new: no block for the new filament's category");
            return ToolChangeResult::default();
        };
        self.cur_block = Some(block);
        let cleaning_box = BoxCoordinates::from_pos(
            Vec2f::new(self.perimeter_width, self.wipe_tower_blocks[block].cur_depth),
            self.wipe_tower_width - 2.0 * self.perimeter_width,
            wipe_depth - self.li().extra_spacing * nozzle_change_depth,
        );

        let mut writer = self.new_writer(self.layer_height, self.perimeter_width);
        let y_shift = self.y_shift
            + if self.current_shape == WipeShape::Reversed {
                self.li().depth - self.li().toolchanges_depth()
            } else {
                0.0
            };
        writer
            .set_extrusion_flow(self.extrusion_flow)
            .set_z(self.z_pos)
            .set_initial_tool(self.current_tool)
            .set_y_shift(y_shift)
            .append(";--------------------\n; CP TOOLCHANGE START\n")
            .comment_with_value(" toolchange #", self.num_tool_changes as i64 + 1);

        let from_material = if self.current_tool < self.filpar.len() {
            self.filpar[self.current_tool].material.clone()
        } else {
            "(NONE)".to_string()
        };
        writer
            .append(&format!(
                "; material : {} -> {}\n",
                from_material, self.filpar[new_tool].material
            ))
            .append(";--------------------\n");

        writer.speed_override_backup();
        writer.speed_override(100);

        {
            let initial_position = self.get_next_pos(&cleaning_box, wipe_length);
            writer.set_initial_position(
                initial_position,
                self.wipe_tower_width,
                self.wipe_tower_depth,
                self.internal_rotation,
            );

            writer.append(&format!(";{}\n", tag(ETags::WipeTowerStart)));
            // `toolchange_Unload`: compiled out for BBL printers.
            self.toolchange_change(&mut writer, new_tool);
            // `toolchange_Load`: compiled out for BBL printers.

            if self.is_multi_extruder && self.is_tpu_filament(new_tool) {
                let mut dy = self.li().extra_spacing * self.nozzle_change_perimeter_width;
                if self.li().extra_spacing < self.tpu_fixed_spacing {
                    dy = self.tpu_fixed_spacing * self.nozzle_change_perimeter_width;
                }

                let mut nozzle_change_speed = 60.0 * self.filpar[new_tool].max_e_speed / self.extrusion_flow;
                nozzle_change_speed *= 0.25;

                let xl = cleaning_box.ld.x;
                let xr = cleaning_box.rd.x;

                let start_pos = self.nozzle_change_result.origin_start_pos
                    + Vec2f::new(0.0, self.nozzle_change_perimeter_width);
                let mut left_to_right = true;
                let tpu_line_count = (nozzle_change_line_count + 2 - 1) / 2;

                writer.travel_to(start_pos, 0.0);

                let mut i = 0;
                loop {
                    let cy = writer.y();
                    if left_to_right {
                        writer.travel(xr - self.perimeter_width, cy, nozzle_change_speed);
                    } else {
                        writer.travel(xl + self.perimeter_width, cy, nozzle_change_speed);
                    }
                    if i == tpu_line_count - 1 {
                        break;
                    }
                    let (cx, cy) = (writer.x(), writer.y());
                    writer.travel(cx, cy + dy, 0.0);
                    left_to_right = !left_to_right;
                    i += 1;
                }
                writer.travel_to(initial_position, 0.0);
            }

            self.toolchange_wipe_new(&mut writer, &cleaning_box, wipe_length, solid_toolchange);

            writer.append(&format!(";{}\n", tag(ETags::WipeTowerEnd)));
            self.num_tool_changes += 1;
        }

        let extra_spacing = self.li().extra_spacing;
        self.wipe_tower_blocks[block].cur_depth += wipe_depth - nozzle_change_depth * extra_spacing;
        self.wipe_tower_blocks[block].last_filament_change_id = new_tool as i32;

        // BBS
        writer.speed_override_restore();
        writer
            .feedrate(self.travel_speed * 60.0)
            .flush_planner_queue()
            .reset_extruder()
            .append("; CP TOOLCHANGE END\n;------------------\n\n\n");

        // Ask the writer how much material was consumed.
        if self.current_tool < self.used_filament_length.len() {
            let used = writer.get_and_reset_used_filament_length();
            self.used_filament_length[self.current_tool] += used;
        }

        self.construct_tcr(writer, false, old_tool, false, true, purge_volume)
    }

    /// `nozzle_change_new(old_filament_id, new_filament_id, solid_infill)`.
    fn nozzle_change_new(
        &mut self,
        old_filament_id: usize,
        new_filament_id: usize,
        solid_infill: bool,
    ) -> NozzleChangeResult {
        let mut nozzle_change_line_count = 0i32;
        for b in &self.li().tool_changes {
            if b.new_tool == new_filament_id {
                if self.has_tpu_filament() {
                    nozzle_change_line_count = (((b.nozzle_change_depth + WT_EPSILON)
                        / self.nozzle_change_perimeter_width)
                        / 2.0) as i32;
                } else {
                    nozzle_change_line_count =
                        ((b.nozzle_change_depth + WT_EPSILON) / self.nozzle_change_perimeter_width) as i32;
                }
                break;
            }
        }

        let nz_extrusion_flow = self.nozzle_change_extrusion_flow(self.layer_height);
        let mut nozzle_change_speed = 60.0 * self.filpar[self.current_tool].max_e_speed / nz_extrusion_flow;
        // If the contact layers belong to different categories, slow down.
        nozzle_change_speed = if solid_infill {
            40.0 * 60.0
        } else {
            nozzle_change_speed
        };

        if self.is_tpu_filament(self.current_tool) {
            nozzle_change_speed *= 0.25;
        }
        // Limit the bridge speed by the added flow.
        let bridge_speed = (60.0 * self.filpar[self.current_tool].max_e_speed
            / self.nozzle_change_extrusion_flow(0.2))
        .min(nozzle_change_speed);

        let mut writer = self.new_writer(self.layer_height, self.nozzle_change_perimeter_width);
        let y_shift = self.y_shift
            + if self.current_shape == WipeShape::Reversed {
                self.li().depth - self.li().toolchanges_depth()
            } else {
                0.0
            };
        writer
            .set_extrusion_flow(nz_extrusion_flow)
            .set_z(self.z_pos)
            .set_initial_tool(self.current_tool)
            .set_y_shift(y_shift)
            .append("; Nozzle change start\n");

        let Some(block) = self.get_block_by_category_ro(self.filpar[old_filament_id].category) else {
            debug_assert!(
                false,
                "nozzle_change_new: no block for the old filament's category"
            );
            return NozzleChangeResult::default();
        };
        self.cur_block = Some(block);
        let mut dy = self.li().extra_spacing * self.nozzle_change_perimeter_width;
        if self.has_tpu_filament() && self.extra_spacing < self.tpu_fixed_spacing {
            dy = self.tpu_fixed_spacing * self.nozzle_change_perimeter_width;
        }

        let x_offset =
            self.perimeter_width + (self.nozzle_change_perimeter_width - self.perimeter_width) / 2.0;
        let cleaning_box = BoxCoordinates::from_pos(
            Vec2f::new(
                x_offset,
                self.wipe_tower_blocks[block].cur_depth
                    + (self.nozzle_change_perimeter_width - self.perimeter_width) / 2.0,
            ),
            self.wipe_tower_width - 2.0 * x_offset,
            nozzle_change_line_count as f32 * dy
                - (self.nozzle_change_perimeter_width - self.perimeter_width) / 2.0,
        );

        let initial_position = cleaning_box.ld;
        writer.set_initial_position(
            initial_position,
            self.wipe_tower_width,
            self.wipe_tower_depth,
            self.internal_rotation,
        );

        let xl = cleaning_box.ld.x;
        let xr = cleaning_box.rd.x;
        dy = if solid_infill {
            self.nozzle_change_perimeter_width
        } else {
            dy
        };
        nozzle_change_line_count = if solid_infill {
            i32::MAX
        } else {
            nozzle_change_line_count
        };
        self.left_to_right = true;
        let mut real_nozzle_change_line_count = 0i32;
        let mut need_change_flow = false;
        let mut i = 0i32;
        loop {
            if self.need_thick_bridge_flow(writer.pos().y) {
                writer.set_extrusion_flow(self.nozzle_change_extrusion_flow(0.2));
                writer.append(&format!(";{}{}\n", tag(ETags::Height), std_to_string_f(0.2)));
                need_change_flow = true;
            }
            let speed = if need_change_flow {
                bridge_speed
            } else {
                nozzle_change_speed
            };
            let cy = writer.y();
            if self.left_to_right {
                writer.extrude(
                    (xr as f64 + WIPE_TOWER_WALL_INFILL_OVERLAP * self.perimeter_width as f64) as f32,
                    cy,
                    speed,
                );
            } else {
                writer.extrude(
                    (xl as f64 - WIPE_TOWER_WALL_INFILL_OVERLAP * self.perimeter_width as f64) as f32,
                    cy,
                    speed,
                );
            }
            real_nozzle_change_line_count += 1;
            if i == nozzle_change_line_count.wrapping_sub(1) {
                break;
            }
            if ((writer.y() + dy - cleaning_box.ru.y
                + (self.nozzle_change_perimeter_width + self.perimeter_width) / 2.0) as f64)
                > EPSILON as f32 as f64
            {
                break;
            }
            if need_change_flow {
                writer.set_extrusion_flow(self.nozzle_change_extrusion_flow(self.layer_height));
                writer.append(&format!(
                    ";{}{}\n",
                    tag(ETags::Height),
                    std_to_string_f(self.layer_height as f64)
                ));
                need_change_flow = false;
            }
            let (cx, cy) = (writer.x(), writer.y());
            writer.extrude(cx, cy + dy, nozzle_change_speed);
            self.left_to_right = !self.left_to_right;
            i += 1;
        }
        if need_change_flow {
            writer.append(&format!(
                ";{}{}\n",
                tag(ETags::Height),
                std_to_string_f(self.layer_height as f64)
            ));
        }
        writer.set_extrusion_flow(nz_extrusion_flow);
        self.wipe_tower_blocks[block].cur_depth += real_nozzle_change_line_count as f32 * dy;
        self.wipe_tower_blocks[block].last_nozzle_change_id = old_filament_id as i32;

        let mut result = NozzleChangeResult::default();
        if self.is_tpu_filament(self.current_tool) {
            let mut left_to_right = !self.left_to_right;
            let tpu_line_count = (real_nozzle_change_line_count + 2 - 1) / 2;
            nozzle_change_speed *= 2.0;
            let (cx, cy) = (writer.x(), writer.y());
            writer.travel(cx, cy - self.nozzle_change_perimeter_width, 0.0);

            let mut i = 0;
            loop {
                let cy = writer.y();
                if left_to_right {
                    writer.travel(xr - self.perimeter_width, cy, nozzle_change_speed);
                } else {
                    writer.travel(xl + self.perimeter_width, cy, nozzle_change_speed);
                }
                if i == tpu_line_count - 1 {
                    break;
                }
                let (cx, cy) = (writer.x(), writer.y());
                writer.travel(cx, cy - dy, 0.0);
                left_to_right = !left_to_right;
                i += 1;
            }
        } else {
            result.wipe_path.push(writer.pos_rotated());
            if self.left_to_right {
                result.wipe_path.push(Vec2f::new(0.0, writer.pos_rotated().y));
            } else {
                result
                    .wipe_path
                    .push(Vec2f::new(self.wipe_tower_width, writer.pos_rotated().y));
            }
        }

        writer.append("; Nozzle change end\n");

        result.start_pos = writer.start_pos_rotated();
        result.origin_start_pos = initial_position;
        result.end_pos = writer.pos_rotated();
        result.gcode = writer.gcode;
        result
    }

    /// The sparse-or-solid infill shared verbatim by `finish_layer_new` and
    /// `finish_block` (WipeTower.cpp:3052-3102 and 3221-3270).
    fn extrude_grid(
        &self,
        writer: &mut WipeTowerWriter,
        fill_box: &BoxCoordinates,
        first_layer: bool,
        feedrate: f32,
        finish_rect_wipe_path: &mut Vec<Vec2f>,
    ) {
        let dy = fill_box.lu.y - fill_box.ld.y - self.perimeter_width;
        let mut left = fill_box.lu.x + 2.0 * self.perimeter_width;
        let mut right = fill_box.ru.x - 2.0 * self.perimeter_width;
        writer
            .travel_to(fill_box.ld + Vec2f::new(self.perimeter_width * 2.0, 0.0), 0.0)
            .append(";--------------------\n; CP EMPTY GRID START\n")
            .comment_with_value(" layer #", self.num_layer_changes as i64 + 1);

        // Is there a soluble filament wiped/rammed at the next layer? If so, the
        // infill should not be sparse.
        let mut solid_infill = if self.layer_info + 1 == self.plan.len() {
            false
        } else {
            self.plan[self.layer_info + 1]
                .tool_changes
                .iter()
                .any(|tch| self.filpar[tch.new_tool].is_soluble || self.filpar[tch.old_tool].is_soluble)
        };
        solid_infill |= first_layer && self.adhesion;

        if solid_infill {
            // 1 = solid, 2 = every other line, etc.
            let mut sparse_factor = 1.5f32;
            if first_layer {
                // The infill should touch the perimeters.
                left -= self.perimeter_width;
                right += self.perimeter_width;
                sparse_factor = 1.0;
            }
            let mut y = fill_box.ld.y + self.perimeter_width;
            let n = (dy / (self.perimeter_width * sparse_factor)) as i32;
            let spacing = (dy - self.perimeter_width) / (n - 1) as f32;
            for i in 0..n {
                let cx = writer.x();
                writer.extrude(cx, y, feedrate);
                writer.extrude(if i % 2 != 0 { left } else { right }, y, 0.0);
                y += spacing;
            }
            let cx = writer.x();
            writer.extrude(cx, fill_box.lu.y, 0.0);
        } else {
            // An inverse U at the left of the region, then the sparse infill.
            writer.extrude_to(
                fill_box.lu + Vec2f::new(self.perimeter_width * 2.0, 0.0),
                feedrate,
            );

            let n = 1 + ((right - left) / self.bridging) as i32;
            let dx = (right - left) / n as f32;
            for i in 1..=n {
                let x = left + dx * i as f32;
                let cy = writer.y();
                writer.travel(x, cy, 0.0);
                writer.extrude(x, if i % 2 != 0 { fill_box.rd.y } else { fill_box.ru.y }, 0.0);
            }

            finish_rect_wipe_path.clear();
            // BBS: the wipe path for this case: only with the finish rectangle.
            finish_rect_wipe_path.push(writer.pos());
            finish_rect_wipe_path.push(Vec2f::new(
                left + dx * n as f32,
                if n % 2 != 0 { fill_box.ru.y } else { fill_box.rd.y },
            ));
        }

        writer.append("; CP EMPTY GRID END\n;------------------\n\n\n\n\n\n\n");
    }

    /// The sparse-layer feedrate every finish function computes.
    fn finish_feedrate(&self, first_layer: bool, filament_id: usize) -> f32 {
        if first_layer {
            (self.first_layer_speed * 60.0).min(5400.0)
        } else {
            (60.0 * self.filpar[filament_id].max_e_speed / self.extrusion_flow).min(5400.0)
        }
    }

    /// `finish_layer_new(extrude_perimeter, extrude_fill, extrude_fill_wall)`.
    fn finish_layer_new(
        &mut self,
        extrude_perimeter: bool,
        extrude_fill: bool,
        extrude_fill_wall: bool,
    ) -> ToolChangeResult {
        debug_assert!(!self.layer_finished());
        self.current_layer_finished = true;

        let mut writer = self.new_writer(self.layer_height, self.perimeter_width);
        let y_shift = self.y_shift
            - if self.current_shape == WipeShape::Reversed {
                self.li().toolchanges_depth()
            } else {
                0.0
            };
        writer
            .set_extrusion_flow(self.extrusion_flow)
            .set_z(self.z_pos)
            .set_initial_tool(self.current_tool)
            .set_y_shift(y_shift);

        writer.append(&format!(";{}\n", tag(ETags::WipeTowerStart)));

        // Slow down on the first layer. BBS: 90 mm/s perimeters elsewhere.
        let first_layer = self.is_first_layer();
        let feedrate = self.finish_feedrate(first_layer, self.current_tool);

        let mut fill_box_depth = self.wipe_tower_depth - 2.0 * self.perimeter_width;
        if self.wipe_tower_blocks.len() == 1 {
            fill_box_depth = self.li().depth - 2.0 * self.perimeter_width;
        }
        let fill_box = BoxCoordinates::from_pos(
            Vec2f::new(self.perimeter_width, self.perimeter_width),
            self.wipe_tower_width - 2.0 * self.perimeter_width,
            fill_box_depth,
        );

        writer.set_initial_position(
            if self.left_to_right {
                fill_box.ru
            } else {
                fill_box.lu
            },
            self.wipe_tower_width,
            self.wipe_tower_depth,
            self.internal_rotation,
        );

        let toolchanges_on_layer = self.li().toolchanges_depth() > WT_EPSILON;

        let mut finish_rect_wipe_path: Vec<Vec2f> = Vec::new();
        if extrude_fill_wall {
            // The inner perimeter of the sparse section, if there is space for it.
            if fill_box.ru.y - fill_box.rd.y > WT_EPSILON {
                self.writer_rectangle_fill_box(&mut writer, &fill_box, &mut finish_rect_wipe_path, feedrate);
            }
        }

        // Extrude infill to support the material printed above.
        let dy = fill_box.lu.y - fill_box.ld.y - self.perimeter_width;
        if extrude_fill && dy > self.perimeter_width {
            self.extrude_grid(
                &mut writer,
                &fill_box,
                first_layer,
                feedrate,
                &mut finish_rect_wipe_path,
            );
        }

        // The outer perimeter (always). BBS
        let mut wipe_tower_depth = self.wipe_tower_depth;
        if self.wipe_tower_blocks.len() == 1 {
            wipe_tower_depth = self.li().depth + self.perimeter_width;
        }
        let mut wt_box =
            BoxCoordinates::from_pos(Vec2f::new(0.0, 0.0), self.wipe_tower_width, wipe_tower_depth);
        wt_box = self.align_perimeter(&wt_box);

        let mut outer_wall = self.generate_support_wall_new(
            &mut writer,
            &wt_box,
            feedrate as f64,
            first_layer,
            self.use_rib_wall,
            extrude_perimeter,
            self.use_gap_wall,
        );
        if extrude_perimeter {
            let mut shift_polyline = to_polyline(&outer_wall);
            shift_polyline.translate_xy(0.0, scaled_f32(self.y_shift) as f64);
            self.outer_wall
                .entry(ZKey(self.z_pos))
                .or_default()
                .push(shift_polyline);
        }
        // Brim chamfer.
        let spacing = self.perimeter_width - self.layer_height * (1.0 - PI / 4.0) as f32;
        // How many perimeters shall the brim have?
        let mut loops_num = ((self.wipe_tower_brim_width + spacing / 2.0) / spacing) as i32;
        let max_chamfer_width = 3.0f32;
        if !first_layer {
            // Stop printing the chamfer if the depth changes.
            if self.li().depth != self.plan[0].depth {
                loops_num = 0;
            } else {
                // Limit the chamfer width to 3 mm.
                let chamfer_loops_num = (max_chamfer_width / spacing) as i32;
                let dist_to_1st = self.layer_info as i64 - self.first_layer_idx as i64;
                loops_num = (loops_num.min(chamfer_loops_num) as i64 - dist_to_1st) as i32;
            }
        }

        if loops_num > 0 {
            for _ in 0..loops_num {
                outer_wall = offset(&outer_wall, scaled_f32(spacing) as f32)
                    .into_iter()
                    .next()
                    .unwrap_or_default();
                writer.polygon(&outer_wall, feedrate);
                self.outer_wall
                    .entry(ZKey(self.z_pos))
                    .or_default()
                    .push(to_polyline(&outer_wall));
            }

            if first_layer {
                // Save the actual brim width for the Print object (skirt and the
                // preview box).
                self.wipe_tower_brim_width_real = loops_num as f32 * spacing + spacing / 2.0;
            }
        }

        if extrude_perimeter || loops_num > 0 {
            let wipe_dist = self.filpar[self.current_tool].wipe_dist as f64;
            writer.add_wipe_path(&outer_wall, wipe_dist);
        } else {
            // Prepare the future wipe: the box holds the rectangle extruded last (ccw).
            let pos = writer.pos();
            let mut target = if pos == wt_box.ld {
                wt_box.rd
            } else if pos == wt_box.rd {
                wt_box.ru
            } else if pos == wt_box.ru {
                wt_box.lu
            } else {
                wt_box.ld
            };

            // BBS: the wipe path for this case: only with the finish rectangle.
            if finish_rect_wipe_path.len() == 2 && finish_rect_wipe_path[0] == writer.pos() {
                target = finish_rect_wipe_path[1];
            }

            let p = writer.pos();
            writer.add_wipe_point(p).add_wipe_point(target);
        }
        writer.append(&format!(";{}\n", tag(ETags::WipeTowerEnd)));

        // How much material was consumed? Skipped on a sparse layer when sparse
        // layers are not printed.
        if (!self.no_sparse_layers || toolchanges_on_layer)
            && self.current_tool < self.used_filament_length.len()
        {
            let used = writer.get_and_reset_used_filament_length();
            self.used_filament_length[self.current_tool] += used;
        }

        self.nozzle_change_result.gcode.clear();
        let cur = self.current_tool;
        self.construct_tcr(writer, false, cur, true, false, 0.0)
    }

    /// `finish_block(block, filament_id, extrude_fill)`.
    fn finish_block(
        &mut self,
        block: &WipeTowerBlock,
        filament_id: usize,
        extrude_fill: bool,
    ) -> ToolChangeResult {
        let mut writer = self.new_writer(self.layer_height, self.perimeter_width);
        let y_shift = self.y_shift
            - if self.current_shape == WipeShape::Reversed {
                self.li().toolchanges_depth()
            } else {
                0.0
            };
        writer
            .set_extrusion_flow(self.extrusion_flow)
            .set_z(self.z_pos)
            .set_initial_tool(filament_id)
            .set_y_shift(y_shift);

        writer.append(&format!(";{}\n", tag(ETags::WipeTowerStart)));

        let first_layer = self.is_first_layer();
        let feedrate = self.finish_feedrate(first_layer, filament_id);

        let fill_box = BoxCoordinates::from_pos(
            Vec2f::new(self.perimeter_width, block.cur_depth),
            self.wipe_tower_width - 2.0 * self.perimeter_width,
            block.start_depth + block.layer_depths[self.cur_layer_id]
                - block.cur_depth
                - self.perimeter_width,
        );

        writer.set_initial_position(
            if self.left_to_right {
                fill_box.ru
            } else {
                fill_box.lu
            },
            self.wipe_tower_width,
            self.wipe_tower_depth,
            self.internal_rotation,
        );

        let toolchanges_on_layer = self.li().toolchanges_depth() > WT_EPSILON;

        let mut finish_rect_wipe_path: Vec<Vec2f> = Vec::new();
        // The inner perimeter of the sparse section, if there is space for it.
        if fill_box.ru.y - fill_box.rd.y > WT_EPSILON {
            self.writer_rectangle_fill_box(&mut writer, &fill_box, &mut finish_rect_wipe_path, feedrate);
        }

        let dy = fill_box.lu.y - fill_box.ld.y - self.perimeter_width;
        if extrude_fill && dy > self.perimeter_width {
            self.extrude_grid(
                &mut writer,
                &fill_box,
                first_layer,
                feedrate,
                &mut finish_rect_wipe_path,
            );
        }

        // The outer perimeter. BBS
        let mut wt_box = BoxCoordinates::from_pos(
            Vec2f::new(0.0, 0.0),
            self.wipe_tower_width,
            self.li().depth + self.perimeter_width,
        );
        wt_box = self.align_perimeter(&wt_box);

        let pos = writer.pos();
        let mut target = if pos == wt_box.ld {
            wt_box.rd
        } else if pos == wt_box.rd {
            wt_box.ru
        } else if pos == wt_box.ru {
            wt_box.lu
        } else {
            wt_box.ld
        };

        if finish_rect_wipe_path.len() == 2 && finish_rect_wipe_path[0] == writer.pos() {
            target = finish_rect_wipe_path[1];
        }

        let p = writer.pos();
        writer.add_wipe_point(p).add_wipe_point(target);

        writer.append(&format!(";{}\n", tag(ETags::WipeTowerEnd)));

        if (!self.no_sparse_layers || toolchanges_on_layer) && filament_id < self.used_filament_length.len() {
            let used = writer.get_and_reset_used_filament_length();
            self.used_filament_length[filament_id] += used;
        }

        self.construct_block_tcr(writer, false, filament_id, true, 0.0)
    }

    /// `finish_block_solid(block, filament_id, extrude_fill, interface_solid)`.
    fn finish_block_solid(
        &mut self,
        block: &WipeTowerBlock,
        filament_id: usize,
        _extrude_fill: bool,
        interface_solid: bool,
    ) -> ToolChangeResult {
        let mut layer_height = self.layer_height;
        let mut e_flow = self.extrusion_flow;
        if self.cur_layer_id > 1
            && !block.solid_infill[self.cur_layer_id - 1]
            && self.extrusion_flow < self.extrusion_flow(0.2)
        {
            layer_height = 0.2;
            e_flow = self.extrusion_flow(0.2);
        }

        let mut writer = self.new_writer(layer_height, self.perimeter_width);
        let y_shift = self.y_shift
            - if self.current_shape == WipeShape::Reversed {
                self.li().toolchanges_depth()
            } else {
                0.0
            };
        writer
            .set_extrusion_flow(e_flow)
            .set_z(self.z_pos)
            .set_initial_tool(filament_id)
            .set_y_shift(y_shift);

        writer.append(&format!(";{}\n", tag(ETags::WipeTowerStart)));

        let first_layer = self.is_first_layer();
        let mut feedrate = self.finish_feedrate(first_layer, filament_id);
        feedrate = if interface_solid { 20.0 * 60.0 } else { feedrate };
        let fill_box = BoxCoordinates::from_pos(
            Vec2f::new(self.perimeter_width, block.cur_depth),
            self.wipe_tower_width - 2.0 * self.perimeter_width,
            block.start_depth + block.layer_depths[self.cur_layer_id]
                - block.cur_depth
                - self.perimeter_width,
        );

        writer.set_initial_position(
            if self.left_to_right {
                fill_box.rd
            } else {
                fill_box.ld
            },
            self.wipe_tower_width,
            self.wipe_tower_depth,
            self.internal_rotation,
        );
        self.left_to_right = !self.left_to_right;
        let toolchanges_on_layer = self.li().toolchanges_depth() > WT_EPSILON;

        let dy = fill_box.lu.y - fill_box.ld.y;
        let left = fill_box.lu.x;
        let right = fill_box.ru.x;
        {
            writer
                .append(";--------------------\n; CP EMPTY GRID START\n")
                .comment_with_value(" layer #", self.num_layer_changes as i64 + 1);

            let mut y = fill_box.ld.y;
            // `(dy + 0.25 * m_perimeter_width) / m_perimeter_width + 1` in double.
            let n =
                ((dy as f64 + 0.25 * self.perimeter_width as f64) / self.perimeter_width as f64 + 1.0) as i32;
            let spacing = self.perimeter_width;
            let mut i = 0;
            while i < n {
                let cy = writer.y();
                writer.extrude(if self.left_to_right { right } else { left }, cy, feedrate);
                if i == n - 1 {
                    let p = writer.pos();
                    let t = Vec2f::new(if self.left_to_right { left } else { right }, writer.y());
                    writer.add_wipe_point(p).add_wipe_point(t);
                    break;
                }
                self.left_to_right = !self.left_to_right;
                y += spacing;
                let cx = writer.x();
                writer.extrude(cx, y, feedrate);
                i += 1;
            }

            writer.append("; CP EMPTY GRID END\n;------------------\n\n\n\n\n\n\n");
        }

        writer.append(&format!(";{}\n", tag(ETags::WipeTowerEnd)));

        if (!self.no_sparse_layers || toolchanges_on_layer) && filament_id < self.used_filament_length.len() {
            let used = writer.get_and_reset_used_filament_length();
            self.used_filament_length[filament_id] += used;
        }

        self.construct_block_tcr(writer, false, filament_id, true, 0.0)
    }

    /// `toolchange_wipe_new(writer, cleaning_box, wipe_length, solid_tool_toolchange)`.
    fn toolchange_wipe_new(
        &mut self,
        writer: &mut WipeTowerWriter,
        cleaning_box: &BoxCoordinates,
        wipe_length: f32,
        solid_tool_toolchange: bool,
    ) {
        let first = self.is_first_layer();
        writer
            .set_extrusion_flow(self.extrusion_flow * if first { 1.15 } else { 1.0 })
            .append("; CP TOOLCHANGE WIPE\n");

        if !self.nozzle_change_result.gcode.is_empty() {
            writer.change_analyzer_line_width(self.perimeter_width);
        }

        // BBS: a note for the G-code checker: when the flow changes, the width
        // follows.
        if first {
            writer.append(&format!(
                ";{}{}\n",
                tag(ETags::Width),
                std_to_string_f(1.15 * self.perimeter_width as f64)
            ));
        }
        let retract_length = self.filpar[self.current_tool].retract_length;
        let retract_speed = self.filpar[self.current_tool].retract_speed * 60.0;

        let xl = cleaning_box.ld.x;
        let xr = cleaning_box.rd.x;

        let mut x_to_wipe = wipe_length;
        let dy = if solid_tool_toolchange {
            self.perimeter_width
        } else {
            self.li().extra_spacing * self.perimeter_width
        };
        x_to_wipe = if solid_tool_toolchange {
            f32::MAX
        } else {
            x_to_wipe
        };
        let mut target_speed = if first {
            (self.first_layer_speed * 60.0).min(4800.0)
        } else {
            4800.0
        };
        target_speed = if solid_tool_toolchange {
            20.0 * 60.0
        } else {
            target_speed
        };
        let mut wipe_speed = 0.33 * target_speed;

        self.left_to_right = (self.cur_layer_id + 3) % 4 >= 2;

        let is_from_up = self.cur_layer_id % 2 == 1;

        let xr_ov = (xr as f64 + WIPE_TOWER_WALL_INFILL_OVERLAP * self.perimeter_width as f64) as f32;
        let xl_ov = (xl as f64 - WIPE_TOWER_WALL_INFILL_OVERLAP * self.perimeter_width as f64) as f32;

        // Now the wiping itself.
        let mut i = 0;
        loop {
            if i != 0 {
                if wipe_speed < 0.34 * target_speed {
                    wipe_speed = 0.375 * target_speed;
                } else if (wipe_speed as f64) < 0.377 * target_speed as f64 {
                    wipe_speed = 0.458 * target_speed;
                } else if wipe_speed < 0.46 * target_speed {
                    wipe_speed = 0.875 * target_speed;
                } else {
                    wipe_speed = target_speed.min(wipe_speed + 50.0);
                }
            }

            let need_change_flow = self.need_thick_bridge_flow(writer.y());
            // BBS: bridge flow in the bridging area.
            if need_change_flow {
                writer.set_extrusion_flow(self.extrusion_flow(0.2));
                writer.append(&format!(";{}{}\n", tag(ETags::Height), std_to_string_f(0.2)));
            }

            let mut ironing_length = 3.0f32;
            if i == 0 && self.use_gap_wall {
                // BBS: ironing after the extrusion starts.
                if self.left_to_right {
                    let dx = xr_ov - writer.pos().x;
                    if dx.abs() < ironing_length {
                        ironing_length = dx.abs();
                    }
                    let (cx, cy) = (writer.x(), writer.y());
                    writer.extrude(cx + ironing_length, cy, wipe_speed);
                    writer.retract(retract_length, retract_speed);
                    let (cx, cy) = (writer.x(), writer.y());
                    writer.travel((cx as f64 - 1.5 * ironing_length as f64) as f32, cy, 600.0);
                    if self.flat_ironing {
                        let (cx, cy) = (writer.x(), writer.y());
                        writer.travel(cx + 0.5 * ironing_length, cy, 240.0);
                        let pos = Vec2f::new(writer.x() + 1.0 * ironing_length, writer.y());
                        let p = writer.pos();
                        writer.spiral_flat_ironing(p, FLAT_IRON_AREA, self.perimeter_width, FLAT_IRON_SPEED);
                        writer.travel_to(pos, wipe_speed);
                    } else {
                        let (cx, cy) = (writer.x(), writer.y());
                        writer.travel((cx as f64 + 1.5 * ironing_length as f64) as f32, cy, 240.0);
                    }
                    writer.retract(-retract_length, retract_speed);
                    let cy = writer.y();
                    writer.extrude(xr_ov, cy, wipe_speed);
                } else {
                    let dx = xl_ov - writer.pos().x;
                    if dx.abs() < ironing_length {
                        ironing_length = dx.abs();
                    }
                    let (cx, cy) = (writer.x(), writer.y());
                    writer.extrude(cx - ironing_length, cy, wipe_speed);
                    writer.retract(retract_length, retract_speed);
                    let (cx, cy) = (writer.x(), writer.y());
                    writer.travel((cx as f64 + 1.5 * ironing_length as f64) as f32, cy, 600.0);
                    if self.flat_ironing {
                        let (cx, cy) = (writer.x(), writer.y());
                        writer.travel(cx - 0.5 * ironing_length, cy, 240.0);
                        let pos = Vec2f::new(writer.x() - 1.0 * ironing_length, writer.y());
                        let p = writer.pos();
                        writer.spiral_flat_ironing(p, FLAT_IRON_AREA, self.perimeter_width, FLAT_IRON_SPEED);
                        writer.travel_to(pos, wipe_speed);
                    } else {
                        let (cx, cy) = (writer.x(), writer.y());
                        writer.travel((cx as f64 - 1.5 * ironing_length as f64) as f32, cy, 240.0);
                    }
                    writer.retract(-retract_length, retract_speed);
                    let cy = writer.y();
                    writer.extrude(xl_ov, cy, wipe_speed);
                }
            } else {
                let cy = writer.y();
                if self.left_to_right {
                    writer.extrude(xr_ov, cy, wipe_speed);
                } else {
                    writer.extrude(xl_ov, cy, wipe_speed);
                }
            }

            // BBS: recover the flow in the non-bridging area.
            if need_change_flow {
                writer.set_extrusion_flow(self.extrusion_flow);
                writer.append(&format!(
                    ";{}{}\n",
                    tag(ETags::Height),
                    std_to_string_f(self.layer_height as f64)
                ));
            }

            // `writer.y() + dy - float(EPSILON) > cleaning_box.lu.y() - m_perimeter_width`
            if !is_from_up && (writer.y() + dy - EPSILON as f32 > cleaning_box.lu.y - self.perimeter_width) {
                // In case the next line would not fit.
                break;
            }

            // The top of the cleaning box cannot hold wiring, the bottom can.
            if is_from_up && (writer.y() - dy + EPSILON as f32) < cleaning_box.ld.y {
                break;
            }

            x_to_wipe -= xr - xl;
            if x_to_wipe < WT_EPSILON {
                break;
            }
            // Step to the next line.
            let (cx, cy) = (writer.x(), writer.y());
            if is_from_up {
                writer.extrude(cx, cy - dy, 0.0);
            } else {
                writer.extrude(cx, cy + dy, 0.0);
            }

            self.left_to_right = !self.left_to_right;
            i += 1;
        }

        let (cx, cy) = (writer.x(), writer.y());
        writer.add_wipe_point_xy(cx, cy).add_wipe_point_xy(
            if !self.left_to_right {
                self.wipe_tower_width
            } else {
                0.0
            },
            cy,
        );

        if self.layer_info != self.plan.len()
            && self.li().tool_changes.last().map(|t| t.new_tool) != Some(self.current_tool)
        {
            self.left_to_right = !self.left_to_right;
        }

        writer.set_extrusion_flow(self.extrusion_flow);
        // BBS: the note for the G-code checker when the flow changed.
        if first {
            writer.append(&format!(
                ";{}{}\n",
                tag(ETags::Width),
                std_to_string_f(self.perimeter_width as f64)
            ));
        }
    }

    /// `get_block_by_category(category, false)`.
    fn get_block_by_category_ro(&self, filament_adhesiveness_category: i32) -> Option<usize> {
        self.wipe_tower_blocks
            .iter()
            .position(|b| b.filament_adhesiveness_category == filament_adhesiveness_category)
    }

    /// `get_block_by_category(category, true)`.
    fn get_block_by_category_create(&mut self, filament_adhesiveness_category: i32) -> usize {
        if let Some(i) = self.get_block_by_category_ro(filament_adhesiveness_category) {
            return i;
        }
        let new_block = WipeTowerBlock {
            block_id: self.wipe_tower_blocks.len() as i32,
            filament_adhesiveness_category,
            ..Default::default()
        };
        self.wipe_tower_blocks.push(new_block);
        self.wipe_tower_blocks.len() - 1
    }

    /// `add_depth_to_block(filament_id, category, depth, is_nozzle_change)`.
    fn add_depth_to_block(
        &mut self,
        filament_adhesiveness_category: i32,
        depth: f32,
        is_nozzle_change: bool,
    ) {
        let layer_depth = &mut self.all_layers_depth[self.cur_layer_id];
        if let Some(item) = layer_depth
            .iter_mut()
            .find(|item| item.category == filament_adhesiveness_category)
        {
            item.depth += depth;
            if is_nozzle_change {
                item.nozzle_change_depth += depth;
            }
        } else {
            let mut new_block = BlockDepthInfo {
                category: filament_adhesiveness_category,
                depth,
                ..Default::default()
            };
            if is_nozzle_change {
                new_block.nozzle_change_depth += depth;
            }
            layer_depth.push(new_block);
        }
    }

    /// `get_filament_category(filament_id)`.
    fn get_filament_category(&self, filament_id: usize) -> i32 {
        if filament_id >= self.filament_categories.len() {
            return 0;
        }
        self.filament_categories[filament_id]
    }

    /// `is_in_same_extruder(filament_id_1, filament_id_2)`.
    fn is_in_same_extruder(&self, filament_id_1: usize, filament_id_2: usize) -> bool {
        if filament_id_1 >= self.filament_map.len() || filament_id_2 >= self.filament_map.len() {
            return true;
        }
        self.filament_map[filament_id_1] == self.filament_map[filament_id_2]
    }

    /// `reset_block_status()`.
    fn reset_block_status(&mut self) {
        for block in &mut self.wipe_tower_blocks {
            block.cur_depth = block.start_depth;
            block.last_filament_change_id = -1;
            block.last_nozzle_change_id = -1;
        }
    }

    /// `update_all_layer_depth(wipe_tower_depth)`.
    fn update_all_layer_depth(&mut self, wipe_tower_depth: f32) {
        self.wipe_tower_depth = 0.0;
        let start_offset = self.perimeter_width;
        let mut start_depth = start_offset;
        let extra_spacing = self.extra_spacing;
        for bi in 0..self.wipe_tower_blocks.len() {
            let block = &mut self.wipe_tower_blocks[bi];
            block.depth *= extra_spacing;
            block.start_depth = start_depth;
            start_depth += block.depth;
            self.wipe_tower_depth += block.depth;

            for layer_depth in &mut block.layer_depths {
                *layer_depth *= extra_spacing;
            }

            // Quirk preserved: this sits inside the per-block loop upstream, so
            // every plan depth is scaled once per block.
            for plan_info in &mut self.plan {
                plan_info.depth *= extra_spacing;
            }
        }
        if self.wipe_tower_depth > 0.0 {
            self.wipe_tower_depth += start_offset;
        }

        if self.enable_wrapping_detection || self.enable_timelapse_print {
            if is_approx_f(self.wipe_tower_depth, 0.0) {
                self.wipe_tower_depth = wipe_tower_depth;
            }
            for plan_info in &mut self.plan {
                plan_info.depth = self.wipe_tower_depth;
            }
        }
    }

    /// `generate_wipe_tower_blocks()`.
    fn generate_wipe_tower_blocks(&mut self) {
        // 1. Generate all layer depths.
        self.all_layers_depth.clear();
        self.all_layers_depth.resize(self.plan.len(), Vec::new());
        self.cur_layer_id = 0;
        for li in 0..self.plan.len() {
            let tool_changes = self.plan[li].tool_changes.clone();
            for tool_change in &tool_changes {
                if self.is_in_same_extruder(tool_change.old_tool, tool_change.new_tool) {
                    let cat = self.get_filament_category(tool_change.new_tool);
                    self.add_depth_to_block(cat, tool_change.required_depth, false);
                } else {
                    let old_cat = self.get_filament_category(tool_change.old_tool);
                    self.add_depth_to_block(old_cat, tool_change.nozzle_change_depth, true);
                    let new_cat = self.get_filament_category(tool_change.new_tool);
                    self.add_depth_to_block(
                        new_cat,
                        tool_change.required_depth - tool_change.nozzle_change_depth,
                        false,
                    );
                }
            }
            self.cur_layer_id += 1;
        }

        // 2. Per layer, category -> depth (`std::unordered_map<int, float>`).
        let mut all_layer_category_to_depth: Vec<MsvcIntMapOrder<f32>> =
            vec![MsvcIntMapOrder::default(); self.plan.len()];
        for (layer_id, layer_blocks) in self.all_layers_depth.iter().enumerate() {
            for block in layer_blocks {
                *all_layer_category_to_depth[layer_id].entry(block.category) = block.depth;
            }
        }

        // 3. Generate the wipe tower blocks, in hash-map iteration order.
        self.wipe_tower_blocks.clear();
        let n_layers = all_layer_category_to_depth.len();
        for (layer_id, layer_category_depths) in all_layer_category_to_depth.iter().enumerate() {
            let entries: Vec<(i32, f32)> = layer_category_depths.iter().copied().collect();
            for (category, depth) in entries {
                let bi = self.get_block_by_category_create(category);
                let block = &mut self.wipe_tower_blocks[bi];
                if block.layer_depths.is_empty() {
                    block.layer_depths.resize(n_layers, 0.0);
                    block.solid_infill.resize(n_layers, false);
                    block.finish_depth.resize(n_layers, 0.0);
                }
                block.depth = block.depth.max(depth);
                block.layer_depths[layer_id] = depth;
            }
        }

        // Add the solid infill flag.
        let solid_infill_layer = 4usize;
        for bi in 0..self.wipe_tower_blocks.len() {
            let category = self.wipe_tower_blocks[bi].filament_adhesiveness_category;
            for layer_id in 0..n_layers {
                // `operator[]` inserts a zero for a missing key.
                let here = *all_layer_category_to_depth[layer_id].entry(category);
                if is_approx_f(here, 0.0) {
                    let mut layer_count = solid_infill_layer;
                    while layer_count > 0 {
                        if layer_id + layer_count < n_layers {
                            let up = *all_layer_category_to_depth[layer_id + layer_count].entry(category);
                            if !is_approx_f(up, 0.0) {
                                self.wipe_tower_blocks[bi].solid_infill[layer_id] = true;
                                break;
                            }
                        }
                        layer_count -= 1;
                    }
                }
            }
        }

        // 4. The real depth of every layer.
        for layer_id in (0..self.plan.len()).rev() {
            self.plan[layer_id].depth = 0.0;
            for block in &mut self.wipe_tower_blocks {
                if layer_id < self.plan.len() - 1 {
                    block.layer_depths[layer_id] =
                        block.layer_depths[layer_id].max(block.layer_depths[layer_id + 1]);
                }
                self.plan[layer_id].depth += block.layer_depths[layer_id];
            }
        }

        if self.tower_framework {
            for layer_id in 1..self.plan.len() {
                self.plan[layer_id].depth = 0.0;
                for block in &mut self.wipe_tower_blocks {
                    block.layer_depths[layer_id] = block.layer_depths[0];
                    self.plan[layer_id].depth += block.layer_depths[layer_id];
                }
            }
        }
    }

    /// `plan_tower_new()`.
    fn plan_tower_new(&mut self) {
        if self.wipe_tower_brim_width < 0.0 {
            self.wipe_tower_brim_width = Self::get_auto_brim_by_height(self.wipe_tower_height);
        }
        if self.use_rib_wall {
            // Recalculate the wipe tower width and the layers' depth.
            self.generate_wipe_tower_blocks();
            let mut max_depth = 0.0f32;
            for t in &self.wipe_tower_blocks {
                max_depth += t.depth;
            }
            max_depth += self.perimeter_width;
            let square_width = align_ceil(
                (max_depth * self.wipe_tower_width * self.extra_spacing).sqrt(),
                self.perimeter_width,
            );
            self.wipe_tower_width = square_width;
            let width = self.wipe_tower_width - 2.0 * self.perimeter_width;
            for idx in 0..self.plan.len() {
                let height = self.plan[idx].height;
                for tci in 0..self.plan[idx].tool_changes.len() {
                    let tc = self.plan[idx].tool_changes[tci];
                    let length_to_extrude = tc.wipe_length;
                    let mut depth = (length_to_extrude / width).ceil() * self.perimeter_width;
                    let mut nozzle_change_depth = 0.0f32;
                    if !self.filament_map.is_empty()
                        && self.filament_map[tc.old_tool] != self.filament_map[tc.new_tool]
                    {
                        let e_flow = self.nozzle_change_extrusion_flow(height) as f64;
                        let length = self.filaments_change_length[tc.old_tool] / e_flow;
                        let nozzle_change_line_count = (length
                            / (self.wipe_tower_width - 2.0 * self.nozzle_change_perimeter_width) as f64)
                            as i32
                            + 1;
                        if self.has_tpu_filament() {
                            nozzle_change_depth = self.tpu_fixed_spacing
                                * nozzle_change_line_count as f32
                                * self.nozzle_change_perimeter_width;
                        } else {
                            nozzle_change_depth =
                                nozzle_change_line_count as f32 * self.nozzle_change_perimeter_width;
                        }
                        depth += nozzle_change_depth;
                    }
                    let t = &mut self.plan[idx].tool_changes[tci];
                    t.nozzle_change_depth = nozzle_change_depth;
                    t.required_depth = depth;
                }
            }
        }

        self.generate_wipe_tower_blocks();

        let mut max_depth = 0.0f32;
        for block in &self.wipe_tower_blocks {
            max_depth += block.depth;
        }

        let min_wipe_tower_depth = Self::get_limit_depth_by_height(self.wipe_tower_height);

        // Only to get m_extra_spacing.
        {
            if self.enable_wrapping_detection && (max_depth as f64) < EPSILON {
                max_depth = WRAPPING_WIPE_TOWER_DEPTH as f32;
                if self.use_rib_wall {
                    self.wipe_tower_width = max_depth;
                }
            }

            if self.enable_timelapse_print && (max_depth as f64) < EPSILON {
                max_depth = min_wipe_tower_depth;
                if self.use_rib_wall {
                    self.wipe_tower_width = max_depth;
                }
            }

            if (max_depth as f64 + EPSILON) < min_wipe_tower_depth as f64 {
                // With a rib wall there is no need for the extra spacing.
                if self.use_rib_wall {
                    self.rib_length = self.rib_length.max(min_wipe_tower_depth * (2.0f64).sqrt() as f32);
                } else {
                    self.extra_spacing = (min_wipe_tower_depth / max_depth).max(self.extra_spacing);
                }
            }

            for idx in 0..self.plan.len() {
                let height = self.plan[idx].height;
                if idx == 0 && (self.extra_spacing as f64) > 1.0 + EPSILON {
                    // Apply a solid fill on the first layer.
                    self.plan[idx].extra_spacing = 1.0;
                    for tci in 0..self.plan[idx].tool_changes.len() {
                        let tc = self.plan[idx].tool_changes[tci];
                        let x_to_wipe = Self::volume_to_length(tc.wipe_volume, self.perimeter_width, height);
                        let line_len = self.wipe_tower_width - 2.0 * self.perimeter_width;
                        let mut x_to_wipe_new = x_to_wipe * self.extra_spacing;
                        x_to_wipe_new = (x_to_wipe_new / line_len).floor() * line_len;
                        x_to_wipe_new = x_to_wipe_new.max(x_to_wipe);

                        let line_count = ((x_to_wipe_new - WT_EPSILON) / line_len).ceil() as i32;
                        // The nozzle change length.
                        let nozzle_change_line_count = ((tc.nozzle_change_depth + WT_EPSILON)
                            / self.nozzle_change_perimeter_width)
                            as i32;

                        let t = &mut self.plan[idx].tool_changes[tci];
                        t.required_depth = line_count as f32 * self.perimeter_width
                            + nozzle_change_line_count as f32 * self.nozzle_change_perimeter_width;
                        // `wipe_volume = x_to_wipe_new / x_to_wipe * wipe_volume`.
                        t.wipe_volume *= x_to_wipe_new / x_to_wipe;
                        t.wipe_length = x_to_wipe_new;
                    }
                } else {
                    self.plan[idx].extra_spacing = self.extra_spacing;
                    for tci in 0..self.plan[idx].tool_changes.len() {
                        let es = self.extra_spacing;
                        let pw = self.perimeter_width;
                        let t = &mut self.plan[idx].tool_changes[tci];
                        t.required_depth *= es;
                        t.wipe_length = Self::volume_to_length(t.wipe_volume, pw, height);
                    }
                }
            }
        }

        self.update_all_layer_depth(max_depth);
        let diag = (self.wipe_tower_depth * self.wipe_tower_depth
            + self.wipe_tower_width * self.wipe_tower_width)
            .sqrt();
        self.rib_length = self.rib_length.max(diag);
        self.rib_length += self.extra_rib_length;
        self.rib_length = 0.0f32.max(self.rib_length);
        // The rib walls must stay attached to the infill.
        self.rib_width = self
            .rib_width
            .min(self.wipe_tower_depth.min(self.wipe_tower_width) / 2.0);
    }

    /// `get_wall_filament_for_all_layer()`: the filament printing the wall on
    /// the most layers, within the most common category.
    fn get_wall_filament_for_all_layer(&self) -> i32 {
        let mut category_counts: BTreeMap<i32, i32> = BTreeMap::new();
        let mut filament_counts: BTreeMap<i32, i32> = BTreeMap::new();
        let mut current_tool = self.current_tool as i32;
        for layer in &self.plan {
            if layer.tool_changes.is_empty() {
                *filament_counts.entry(current_tool).or_insert(0) += 1;
                *category_counts
                    .entry(self.get_filament_category(current_tool as usize))
                    .or_insert(0) += 1;
                continue;
            }
            let mut used_tools: HashSet<i32> = HashSet::new();
            let mut used_category: HashSet<i32> = HashSet::new();
            for (i, tc) in layer.tool_changes.iter().enumerate() {
                if i == 0 {
                    *filament_counts.entry(tc.old_tool as i32).or_insert(0) += 1;
                    *category_counts
                        .entry(self.get_filament_category(tc.old_tool))
                        .or_insert(0) += 1;
                    used_tools.insert(tc.old_tool as i32);
                    used_category.insert(self.get_filament_category(tc.old_tool));
                }
                if !used_category.contains(&self.get_filament_category(tc.new_tool)) {
                    *category_counts
                        .entry(self.get_filament_category(tc.new_tool))
                        .or_insert(0) += 1;
                }
                if !used_tools.contains(&(tc.new_tool as i32)) {
                    *filament_counts.entry(tc.new_tool as i32).or_insert(0) += 1;
                }
                used_tools.insert(tc.new_tool as i32);
                used_category.insert(self.get_filament_category(tc.new_tool));
            }
            current_tool = layer
                .tool_changes
                .last()
                .map(|t| t.new_tool as i32)
                .unwrap_or(current_tool);
        }

        let mut selected_category = -1;
        let mut selected_count = 0;
        for (&category, &count) in &category_counts {
            if count > selected_count {
                selected_category = category;
                selected_count = count;
            }
        }

        let mut filament_id = -1;
        let mut filament_count = 0;
        for (&id, &count) in &filament_counts {
            if self.filament_categories[id as usize] == selected_category && count > filament_count {
                filament_id = id;
                filament_count = count;
            }
        }
        filament_id
    }

    /// `m_filpar[id].category` for the `int` ids `generate_new` passes around;
    /// `-1` (no wall filament found) reads as no category.
    fn category_of(&self, filament_id: i32) -> Option<i32> {
        if filament_id < 0 {
            None
        } else {
            self.filpar.get(filament_id as usize).map(|f| f.category)
        }
    }

    /// `generate_new(result)`: generate every wipe tower layer.
    pub fn generate_new(&mut self, result: &mut Vec<Vec<ToolChangeResult>>) {
        if self.plan.is_empty() {
            return;
        }
        // The real wipe tower height.
        self.wipe_tower_height = self.plan.last().unwrap().z;
        self.plan_tower_new();

        self.layer_info = 0;

        for layer in &self.plan {
            if let Some(first) = layer.tool_changes.first() {
                self.current_tool = first.old_tool;
                break;
            }
        }

        // Reset the used filament statistics.
        for used in &mut self.used_filament_length {
            *used = 0.0;
        }

        let wall_filament = self.get_wall_filament_for_all_layer();

        let mut layer_result: Vec<ToolChangeResult> = Vec::new();
        // The contact surface of different bonded materials is solid.
        let mut solid_blocks_id: HashSet<usize> = HashSet::new();
        let plan_len = self.plan.len();
        for plan_idx in 0..plan_len {
            let layer = self.plan[plan_idx].clone();
            self.reset_block_status();
            // Upstream's `index++` runs for every planned layer, skipped or not.
            self.cur_layer_id = plan_idx;
            let is_last = layer.z == self.plan.last().unwrap().z;
            self.set_layer(layer.z, layer.height, 0, false, is_last);

            if self.li().depth < self.perimeter_width {
                continue;
            }

            if self.wipe_tower_blocks.len() == 1
                && self.li().depth < self.wipe_tower_depth - self.perimeter_width
            {
                // Align the y shift to the perimeter width.
                let dy = self.extra_spacing * self.perimeter_width;
                self.y_shift = (self.wipe_tower_depth - self.li().depth) / 2.0;
                self.y_shift = align_round(self.y_shift, dy);
            }

            self.get_wall_skip_points(&layer);

            let mut finish_layer_tcr = ToolChangeResult::default();
            let mut timelapse_wall = ToolChangeResult::default();

            let wall_filament_category = self.category_of(wall_filament);
            let wall_idx: i32 = {
                // `get_wall_filament_for_this_layer`.
                if layer.tool_changes.is_empty() {
                    -1
                } else {
                    let mut candidate_id = -1i32;
                    let mut found = None;
                    for (idx, tc) in layer.tool_changes.iter().enumerate() {
                        if idx == 0 {
                            if tc.old_tool as i32 == wall_filament {
                                found = Some(wall_filament);
                                break;
                            } else if Some(self.filpar[tc.old_tool].category) == wall_filament_category {
                                candidate_id = tc.old_tool as i32;
                            }
                        }
                        if tc.new_tool as i32 == wall_filament {
                            found = Some(wall_filament);
                            break;
                        }
                        if candidate_id == -1
                            && Some(self.filpar[tc.new_tool].category) == wall_filament_category
                        {
                            candidate_id = tc.new_tool as i32;
                        }
                    }
                    match found {
                        Some(w) => w,
                        None if candidate_id == -1 => layer.tool_changes[0].new_tool as i32,
                        None => candidate_id,
                    }
                }
            };
            let mut wall_idx = wall_idx;

            let only_generate_wall = self.enable_timelapse_print
                || (self.enable_wrapping_detection && self.slice_used_filaments <= 1);
            // This layer has no tool change.
            if wall_idx == -1 {
                let cur_cat = self.filament_categories[self.current_tool];
                let need_insert_solid_infill = self.wipe_tower_blocks.iter().any(|b| {
                    b.solid_infill[self.cur_layer_id] && b.filament_adhesiveness_category != cur_cat
                });

                if need_insert_solid_infill {
                    wall_idx = self.current_tool as i32;
                } else {
                    if only_generate_wall {
                        timelapse_wall = self.only_generate_out_wall(true);
                    }
                    finish_layer_tcr = self.finish_layer_new(!only_generate_wall, layer.extruder_fill, true);
                    let cur = self.cur_layer_id;
                    for block in &mut self.wipe_tower_blocks {
                        block.finish_depth[cur] = block.start_depth;
                    }
                }
            }

            // Generate the tool changes.
            let mut insert_finish_layer_idx: i32 = -1;
            if wall_idx != -1 && only_generate_wall {
                timelapse_wall = self.only_generate_out_wall(true);
            }
            for (i, tc) in layer.tool_changes.iter().enumerate() {
                if i == 0 && tc.old_tool as i32 == wall_idx {
                    finish_layer_tcr = self.finish_layer_new(!only_generate_wall, false, false);
                }
                let id = self
                    .get_block_by_category_ro(self.filpar[tc.new_tool].category)
                    .unwrap_or(self.wipe_tower_blocks.len());
                let solid_toolchange = solid_blocks_id.contains(&id);

                let id2 = self
                    .get_block_by_category_ro(self.filpar[tc.old_tool].category)
                    .unwrap_or(self.wipe_tower_blocks.len());
                let solid_nozzlechange = solid_blocks_id.contains(&id2);
                let tcr = self.tool_change_new(tc.new_tool, solid_toolchange, solid_nozzlechange);
                layer_result.push(tcr);

                if i == 0 && tc.old_tool as i32 == wall_idx {
                } else if tc.new_tool as i32 == wall_idx {
                    finish_layer_tcr = self.finish_layer_new(!only_generate_wall, false, false);
                    insert_finish_layer_idx = i as i32;
                }
            }

            let mut next_solid_blocks_id: HashSet<usize> = HashSet::new();
            // Insert the finish blocks.
            if wall_idx != -1 {
                if layer.tool_changes.is_empty() {
                    finish_layer_tcr = self.finish_layer_new(!only_generate_wall, false, false);
                }

                for bi in 0..self.wipe_tower_blocks.len() {
                    let cur = self.cur_layer_id;
                    {
                        let block = &mut self.wipe_tower_blocks[bi];
                        block.finish_depth[cur] = block.start_depth + block.depth;
                        if (block.cur_depth as f64 + EPSILON)
                            >= (block.start_depth + block.layer_depths[cur] - self.perimeter_width) as f64
                        {
                            continue;
                        }
                    }
                    let block = self.wipe_tower_blocks[bi].clone();
                    let mut interface_solid = solid_blocks_id.contains(&bi);
                    let mut finish_layer_filament: i32 = -1;
                    if block.last_filament_change_id != -1 {
                        finish_layer_filament = block.last_filament_change_id;
                    } else if block.last_nozzle_change_id != -1 {
                        finish_layer_filament = block.last_nozzle_change_id;
                    }

                    if let Some(front) = layer.tool_changes.first() {
                        let last_layer_finish_block =
                            self.get_block_by_category_ro(self.get_filament_category(front.old_tool));
                        if let Some(lb) = last_layer_finish_block {
                            if self.wipe_tower_blocks[lb].block_id == block.block_id
                                && finish_layer_filament == -1
                            {
                                finish_layer_filament = front.old_tool as i32;
                            }
                        }
                    }

                    if finish_layer_filament == -1 {
                        finish_layer_filament = wall_idx;
                    }

                    let finish_block_tcr;
                    let solid_here = block.solid_infill[cur]
                        && block.filament_adhesiveness_category
                            != self.filament_categories[finish_layer_filament as usize];
                    if interface_solid || solid_here {
                        // Only slow down at the interface itself.
                        interface_solid = interface_solid && !solid_here;
                        if !interface_solid {
                            next_solid_blocks_id.insert(bi);
                        }
                        finish_block_tcr = self.finish_block_solid(
                            &block,
                            finish_layer_filament as usize,
                            layer.extruder_fill,
                            interface_solid,
                        );
                        let b = &mut self.wipe_tower_blocks[bi];
                        b.finish_depth[cur] = b.start_depth + b.depth;
                    } else {
                        finish_block_tcr =
                            self.finish_block(&block, finish_layer_filament as usize, layer.extruder_fill);
                        let b = &mut self.wipe_tower_blocks[bi];
                        b.finish_depth[cur] = b.cur_depth;
                    }

                    let mut has_inserted = false;
                    if let Some(fc) = layer_result
                        .iter()
                        .position(|item| item.new_tool == finish_layer_filament)
                    {
                        layer_result[fc] = merge_tcr(&layer_result[fc], &finish_block_tcr);
                        has_inserted = true;
                    }

                    if block.last_filament_change_id == -1 && !has_inserted {
                        if let Some(nc) = layer_result
                            .iter()
                            .position(|item| item.initial_tool == finish_layer_filament)
                        {
                            layer_result[nc] = merge_tcr(&finish_block_tcr, &layer_result[nc]);
                            has_inserted = true;
                        }
                    }

                    if !has_inserted && !finish_block_tcr.gcode.is_empty() {
                        finish_layer_tcr = merge_tcr(&finish_layer_tcr, &finish_block_tcr);
                    }
                }
            }
            // Record the contact layers of different categories.
            solid_blocks_id = next_solid_blocks_id;
            if layer_result.is_empty() {
                // Nothing to merge finish_layer with.
                layer_result.push(finish_layer_tcr);
            } else if is_valid_gcode(&finish_layer_tcr.gcode) {
                if insert_finish_layer_idx == -1 {
                    layer_result[0] = merge_tcr(&finish_layer_tcr, &layer_result[0]);
                } else {
                    let k = insert_finish_layer_idx as usize;
                    layer_result[k] = merge_tcr(&layer_result[k], &finish_layer_tcr);
                }
            }

            if only_generate_wall && !timelapse_wall.gcode.is_empty() {
                layer_result.insert(0, timelapse_wall);
            }
            result.push(std::mem::take(&mut layer_result));
        }
        debug_assert_eq!(self.outer_wall.len(), self.plan.len());
    }

    /// `only_generate_out_wall(is_new_mode)`: the timelapse / wrapping-detection
    /// wall on its own.
    fn only_generate_out_wall(&mut self, is_new_mode: bool) -> ToolChangeResult {
        let old_tool = self.current_tool;

        let mut writer = self.new_writer(self.layer_height, self.perimeter_width);
        let y_shift = self.y_shift
            - if self.current_shape == WipeShape::Reversed {
                self.li().toolchanges_depth()
            } else {
                0.0
            };
        writer
            .set_extrusion_flow(self.extrusion_flow)
            .set_z(self.z_pos)
            .set_initial_tool(self.current_tool)
            .set_y_shift(y_shift);

        let first_layer = self.is_first_layer();
        let feedrate = self.finish_feedrate(first_layer, self.current_tool);
        let fill_box_y = self.li().toolchanges_depth() + self.perimeter_width;
        let fill_box = BoxCoordinates::from_pos(
            Vec2f::new(self.perimeter_width, fill_box_y),
            self.wipe_tower_width - 2.0 * self.perimeter_width,
            self.li().depth - fill_box_y,
        );

        writer.set_initial_position(
            if self.left_to_right {
                fill_box.ru
            } else {
                fill_box.lu
            },
            self.wipe_tower_width,
            self.wipe_tower_depth,
            self.internal_rotation,
        );

        let toolchanges_on_layer = self.li().toolchanges_depth() > WT_EPSILON;

        writer.append(&format!(";{}\n", tag(ETags::WipeTowerStart)));

        let mut wipe_tower_depth = self.li().depth + self.perimeter_width;
        if is_new_mode && (self.enable_timelapse_print || self.enable_wrapping_detection) {
            wipe_tower_depth = self.wipe_tower_depth;
        }
        let mut wt_box = BoxCoordinates::from_pos(
            Vec2f::new(
                0.0,
                if self.current_shape == WipeShape::Reversed {
                    self.li().toolchanges_depth()
                } else {
                    0.0
                },
            ),
            self.wipe_tower_width,
            wipe_tower_depth,
        );
        wt_box = self.align_perimeter(&wt_box);
        let outer_wall = self.generate_support_wall_new(
            &mut writer,
            &wt_box,
            feedrate as f64,
            first_layer,
            self.use_rib_wall,
            true,
            self.use_gap_wall,
        );
        self.outer_wall
            .entry(ZKey(self.z_pos))
            .or_default()
            .push(to_polyline(&outer_wall));

        let wipe_dist = self.filpar[self.current_tool].wipe_dist as f64;
        writer.add_wipe_path(&outer_wall, wipe_dist);
        writer.append(&format!(";{}\n", tag(ETags::WipeTowerEnd)));

        if (!self.no_sparse_layers || toolchanges_on_layer)
            && self.current_tool < self.used_filament_length.len()
        {
            let used = writer.get_and_reset_used_filament_length();
            self.used_filament_length[self.current_tool] += used;
        }

        self.construct_tcr(writer, false, old_tool, true, false, 0.0)
    }

    /// `generate_rib_polygon(wt_box)`.
    fn generate_rib_polygon(&self, wt_box: &BoxCoordinates) -> Polygon {
        let get_current_layer_rib_len = |cur_height: f32, max_height: f32, max_len: f32| -> f32 {
            (max_height - cur_height).abs() / max_height * max_len
        };
        let diagonal_width: CoordT = scaled_f32(self.rib_width) / 2;
        let a = self.wipe_tower_width;
        let b = self.wipe_tower_depth;
        let mut line_1 = Line::new(
            new_scale_vec2f(Vec2f::new(0.0, 0.0)),
            new_scale_vec2f(Vec2f::new(a, b)),
        );
        let mut line_2 = Line::new(
            new_scale_vec2f(Vec2f::new(a, 0.0)),
            new_scale_vec2f(Vec2f::new(0.0, b)),
        );
        let mut diagonal_extra_length: f32 =
            0.0f32.max(self.rib_length - (line_1.length() * scaling_factor()) as f32) / 2.0;
        diagonal_extra_length = scaled_f32(get_current_layer_rib_len(
            self.z_pos,
            self.wipe_tower_height,
            diagonal_extra_length,
        )) as f32;
        let y_shift = Point::new(0, scaled_f32(self.y_shift));

        line_1.extend(diagonal_extra_length as f64);
        line_2.extend(diagonal_extra_length as f64);
        line_1.translate(-y_shift);
        line_2.translate(-y_shift);

        let poly_1 = generate_rectange(&line_1, diagonal_width);
        let poly_2 = generate_rectange(&line_2, diagonal_width);
        let mut poly = Polygon::new();
        poly.points.push(new_scale_vec2f(wt_box.ld));
        poly.points.push(new_scale_vec2f(wt_box.rd));
        poly.points.push(new_scale_vec2f(wt_box.ru));
        poly.points.push(new_scale_vec2f(wt_box.lu));

        let p_1_2 = union_(&vec![poly_1, poly_2, poly][..]);
        p_1_2.into_iter().next().unwrap_or_default()
    }

    /// `generate_support_wall_new(writer, wt_box, feedrate, first_layer, rib_wall,
    /// extrude_perimeter, skip_points)`: the outer wall, with gaps at the skip
    /// points when the gap wall is on.
    #[allow(clippy::too_many_arguments)]
    fn generate_support_wall_new(
        &mut self,
        writer: &mut WipeTowerWriter,
        wt_box: &BoxCoordinates,
        feedrate: f64,
        _first_layer: bool,
        rib_wall: bool,
        extrude_perimeter: bool,
        skip_points: bool,
    ) -> Polygon {
        let retract_length = self.filpar[self.current_tool].retract_length;
        let retract_speed = self.filpar[self.current_tool].retract_speed * 60.0;
        let mut wall_polygon = if rib_wall {
            self.generate_rib_polygon(wt_box)
        } else {
            generate_rectange_polygon(wt_box.ld, wt_box.ru)
        };
        let mut result_wall = Polylines::new();
        let mut insert_skip_polygon = Polygon::new();
        if self.used_fillet {
            if !rib_wall && (self.y_shift as f64) > EPSILON {
                // Nothing: the fillet would leave it floating.
            } else {
                wall_polygon = if rib_wall {
                    rounding_polygon(&wall_polygon)
                } else {
                    wall_polygon
                };
                let wt_box_polygon = generate_rectange_polygon(wt_box.ld, wt_box.ru);
                wall_polygon = union_(&vec![wall_polygon, wt_box_polygon][..])
                    .into_iter()
                    .next()
                    .unwrap_or_default();
            }
        }
        if !extrude_perimeter {
            return wall_polygon;
        }

        if skip_points {
            result_wall = contrust_gap_for_skip_points(
                &wall_polygon,
                &self.wall_skip_points,
                self.wipe_tower_width,
                2.5 * self.perimeter_width,
                &mut insert_skip_polygon,
            );
        } else {
            result_wall.push(to_polyline(&wall_polygon));
            insert_skip_polygon = wall_polygon;
        }
        writer.generate_path(&mut result_wall, feedrate as f32, retract_length, retract_speed);
        if self.cur_layer_id == 0 {
            let bbox: BoundingBox = get_extents_polylines(&result_wall);
            self.rib_offset = Vec2f::new(
                -unscaled_f_scalar(bbox.min.x as f64),
                -unscaled_f_scalar(bbox.min.y as f64),
            );
        }

        insert_skip_polygon
    }

    /// `get_floating_area(start_pos_y, end_pos_y)`.
    fn get_floating_area(&self) -> Option<(f32, f32)> {
        if self.layer_info == 0 || self.layer_info - 1 == 0 {
            return None;
        }
        let block = &self.wipe_tower_blocks[self.cur_block?];
        let end_pos_y = block.start_depth + block.depth - self.perimeter_width;
        let start_pos_y = block.finish_depth[self.cur_layer_id - 1];
        Some((start_pos_y, end_pos_y))
    }

    /// `need_thick_bridge_flow(pos_y)`.
    pub fn need_thick_bridge_flow(&self, pos_y: f32) -> bool {
        if self.layer_height as f64 >= 0.2 {
            return false;
        }
        if let Some((y_min, y_max)) = self.get_floating_area() {
            return pos_y > y_min && pos_y < y_max;
        }
        false
    }
}

/// `static merge_tcr(first, second)`.
fn merge_tcr(first: &ToolChangeResult, second: &ToolChangeResult) -> ToolChangeResult {
    debug_assert_eq!(first.new_tool, second.initial_tool);
    let mut out = first.clone();
    if (norm_f(first.end_pos - second.start_pos) as f64) > EPSILON as f32 as f64 {
        let travel_gcode = format!(
            "G1 X{} Y{} F5400\n",
            fixed(second.start_pos.x as f64, 3),
            fixed(second.start_pos.y as f64, 3)
        );
        let mut need_insert_travel = true;
        if second.is_tool_change
            && is_approx_f(second.start_pos.x, second.tool_change_start_pos.x)
            && is_approx_f(second.start_pos.y, second.tool_change_start_pos.y)
        {
            // The travel is inserted in GCode.cpp.
            need_insert_travel = false;
        }

        if need_insert_travel {
            out.gcode += &travel_gcode;
        }
    }
    out.gcode += &second.gcode;
    out.extrusions.extend_from_slice(&second.extrusions);
    out.end_pos = second.end_pos;
    out.wipe_path = second.wipe_path.clone();
    out.initial_tool = first.initial_tool;
    out.new_tool = second.new_tool;

    if !first.nozzle_change_result.gcode.is_empty() {
        out.nozzle_change_result = first.nozzle_change_result.clone();
    } else if !second.nozzle_change_result.gcode.is_empty() {
        out.nozzle_change_result = second.nozzle_change_result.clone();
    }

    if first.is_tool_change {
        out.is_tool_change = true;
        out.tool_change_start_pos = first.tool_change_start_pos;
    } else if second.is_tool_change {
        out.is_tool_change = true;
        out.tool_change_start_pos = second.tool_change_start_pos;
    } else {
        out.is_tool_change = false;
    }

    // BBS
    out.purge_volume += second.purge_volume;
    out
}

/// Helpers shared by the oracle tests here and in `print::wipe_tower_tests`:
/// the exporter's tower post-process, re-applied to our results so they can be
/// compared with OrcaSlicer's G-code line for line.
#[cfg(test)]
pub(crate) mod test_oracle {
    use super::{ToolChangeResult, WipeTower};
    use crate::config::{ConfigOption, ConfigSubstitutionContext, ForwardCompatibilitySubstitutionRule};
    use crate::gcode::gcode_processor::config::extract_config_block;
    use crate::point::Vec2f;
    use crate::point::Vec3d;
    use crate::print_config::PrintConfig;
    use crate::print_config::{ConfigBase, DynamicPrintConfig};

    /// The config an OrcaSlicer G-code file was sliced with: its CONFIG_BLOCK
    /// over the full default config, with one correction undone.
    ///
    /// `GCode::append_full_config` (GCode.cpp:5107-5130) writes
    /// `flush_volumes_matrix` *multiplied by* `flush_multiplier`; `Print` works
    /// with the unmultiplied matrix and multiplies it itself. Reading the block
    /// back verbatim would apply the multiplier twice.
    pub(crate) fn oracle_dynamic_config(gcode: &str) -> DynamicPrintConfig {
        let mut config = DynamicPrintConfig::full_print_config();
        let mut ctx = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::EnableSilent);
        for (k, v) in extract_config_block(gcode) {
            // Keys this port does not define (GUI/network presets) are skipped.
            let _ = config.set_deserialize(&k, &v, &mut ctx);
        }
        let multipliers: Vec<f64> = match config.option("flush_multiplier") {
            Some(ConfigOption::Floats { values, .. }) => values.clone(),
            _ => Vec::new(),
        };
        if let Some(ConfigOption::Floats { values: m, .. }) = config.option_mut("flush_volumes_matrix", false)
        {
            if !multipliers.is_empty() && m.len() % multipliers.len() == 0 {
                let per = m.len() / multipliers.len();
                for (i, v) in m.iter_mut().enumerate() {
                    let k = multipliers[i / per];
                    if k != 0.0 {
                        *v /= k;
                    }
                }
            }
        }
        config
    }

    /// `WipeTowerIntegration::post_process_wipe_tower_moves(tcr, translation, angle)`
    /// (GCode.cpp:1184-1264) for a single-extruder multi-material printer:
    /// rotate and translate every `G1`/`G2`/`G3` X/Y, drop a repeated position,
    /// and restart position tracking after `[change_filament_gcode]`.
    pub(crate) fn post_process_wipe_tower_moves(
        tcr: &ToolChangeResult,
        translation: Vec2f,
        angle: f32,
        extruder_offset: Vec2f,
    ) -> String {
        let mut out = String::new();
        let mut pos = tcr.start_pos;
        let (s, c) = (angle.sin(), angle.cos());
        let trans_pos = |p: Vec2f| {
            Vec2f::new(
                c * p.x - s * p.y + translation.x,
                s * p.x + c * p.y + translation.y,
            )
        };
        let mut old_pos = Vec2f::new(-1000.1, -1000.1);
        for raw in tcr.gcode.split('\n') {
            let mut line = raw.to_string();
            if line.starts_with("G1 ") || line.starts_with("G2 ") || line.starts_with("G3 ") {
                let start = line[..3].to_string();
                // `line.erase(it, it + tag.size())`: the count is a position plus
                // the tag length, so everything from the tag on goes.
                let mut never_skip = false;
                if let Some(it) = line.find(super::WipeTower::never_skip_tag()) {
                    never_skip = true;
                    line.truncate(it);
                }
                let mut rest = String::new();
                let chars: Vec<char> = line.chars().collect();
                let mut i = 0;
                while i < chars.len() {
                    let ch = chars[i];
                    if ch == 'X' || ch == 'Y' {
                        let mut j = i + 1;
                        while j < chars.len()
                            && (chars[j].is_ascii_digit() || chars[j] == '.' || chars[j] == '-')
                        {
                            j += 1;
                        }
                        let v: f32 = chars[i + 1..j].iter().collect::<String>().parse().unwrap_or(0.0);
                        if ch == 'X' {
                            pos.x = v;
                        } else {
                            pos.y = v;
                        }
                        i = j;
                    } else {
                        rest.push(ch);
                        i += 1;
                    }
                }
                let transformed = trans_pos(pos);
                if transformed != old_pos || never_skip {
                    let mut head = start.clone();
                    if transformed.x != old_pos.x || never_skip {
                        head += &format!(" X{:.3}", (transformed.x - extruder_offset.x) as f64);
                    }
                    if transformed.y != old_pos.y || never_skip {
                        head += &format!(" Y{:.3}", (transformed.y - extruder_offset.y) as f64);
                    }
                    head.push(' ');
                    line = head + &rest[3..];
                    old_pos = transformed;
                }
            }
            if line == "[change_filament_gcode]" {
                old_pos = Vec2f::new(-1000.1, -1000.1);
                pos = tcr.tool_change_start_pos;
            }
            out += &line;
            out.push('\n');
        }
        out
    }

    /// Is this a line the tower wrote? Post-processed tower moves start
    /// `G1  X` (two spaces); the tower writer's own retracts carry four
    /// decimals (`G1 E-0.8000 F1800`), which the exporter's writer never prints.
    pub(crate) fn is_tower_line(line: &str) -> bool {
        if line.starts_with("G1  ") || line.starts_with("G2  ") || line.starts_with("G3  ") {
            return true;
        }
        if let Some(rest) = line.strip_prefix("G1 E") {
            let num = rest.split(' ').next().unwrap_or("");
            return num.split('.').nth(1).is_some_and(|d| d.len() == 4);
        }
        false
    }

    pub(crate) fn normalize(line: &str) -> String {
        line.split_whitespace().collect::<Vec<_>>().join(" ")
    }

    /// The tower lines of an OrcaSlicer G-code file, in order.
    pub(crate) fn oracle_tower_lines(gcode: &str) -> Vec<String> {
        gcode
            .lines()
            .map(|l| l.trim_end_matches('\r'))
            .filter(|l| is_tower_line(l))
            .map(normalize)
            .collect()
    }

    /// The tower lines of our results, post-processed as the exporter would.
    pub(crate) fn our_tower_lines(
        tool_changes: &[Vec<ToolChangeResult>],
        translation: Vec2f,
        angle: f32,
        extruder_offset: Vec2f,
    ) -> Vec<String> {
        let mut out = Vec::new();
        for layer in tool_changes {
            for tcr in layer {
                let g = post_process_wipe_tower_moves(tcr, translation, angle, extruder_offset);
                out.extend(g.lines().filter(|l| is_tower_line(l)).map(normalize));
            }
        }
        out
    }

    /// Rewrite every line's feedrate as the *effective* one: the exporter's
    /// cooling buffer drops an `F` equal to the stream's current feedrate (a
    /// tower block that follows a merge travel at `F5400` loses the `F5400` of
    /// its first extrusion), which is a property of the exporter, not of the
    /// tower. Carrying the last `F` forward makes both sides comparable.
    pub(crate) fn with_effective_feedrate(lines: &[String]) -> Vec<String> {
        let mut cur = String::new();
        lines
            .iter()
            .map(|l| {
                let mut toks: Vec<&str> = Vec::new();
                for t in l.split_whitespace() {
                    if let Some(f) = t.strip_prefix('F') {
                        cur = f.to_string();
                    } else {
                        toks.push(t);
                    }
                }
                format!("{} F{}", toks.join(" "), cur)
            })
            .collect()
    }

    /// Plan the two-cube print the way `Print::_make_wipe_tower` does for a
    /// BBL printer (Print.cpp:3160-3199), from the tool order the oracle
    /// followed: layer 1 prints filament 0 then 1, every later layer starts on
    /// the filament the previous one ended with. Nothing is overridable
    /// (`flush_into_infill` / `flush_into_objects` are off), so the purge is
    /// the flush matrix times `flush_multiplier`, less `grab_length * 2.4`.
    pub(crate) fn planned_two_cube_tower(config: &PrintConfig) -> WipeTower {
        let layers = 100usize;
        let mut wt = WipeTower::new(config, 0, Vec3d::zero(), 0, (layers as f64 * 0.2) as f32, &[0, 1]);
        wt.set_has_tpu_filament(false);
        wt.set_filament_map(config.filament_map().to_vec());
        for i in 0..2 {
            wt.set_extruder(i, config);
        }
        let n = 2usize;
        let fm: Vec<f32> = config.flush_volumes_matrix().iter().map(|&v| v as f32).collect();
        let mut current = 0usize;
        for l in 0..layers {
            let z = (0.2 * (l + 1) as f64) as f32;
            let order: [usize; 2] = if l % 2 == 0 { [0, 1] } else { [1, 0] };
            wt.plan_toolchange(z, 0.2, current, current, 0.0, 0.0);
            for f in order {
                if f == current {
                    continue;
                }
                let mut purge = fm[current * n + f];
                purge = (purge as f64 * config.flush_multiplier()[0]) as f32;
                let grab = (config.grab_length()[0] * 2.4) as f32;
                purge = 0.0f32.max(purge - grab);
                wt.plan_toolchange(z, 0.2, current, f, config.prime_volume() as f32, purge);
                current = f;
            }
        }
        wt.set_used_filament_ids(vec![0, 1]);
        wt.set_filament_categories(config.filament_adhesiveness_category().to_vec());
        wt
    }

    /// Panic with the first differing window, or when the lengths differ.
    pub(crate) fn assert_same_lines(oracle: &[String], ours: &[String]) {
        let oracle = &with_effective_feedrate(oracle)[..];
        let ours = &with_effective_feedrate(ours)[..];
        if let Some(i) = oracle.iter().zip(ours.iter()).position(|(a, b)| a != b) {
            let lo = i.saturating_sub(6);
            panic!(
                "first difference at tower line {i} of {} (ours {}):\n  oracle: {:#?}\n  ours:   {:#?}",
                oracle.len(),
                ours.len(),
                &oracle[lo..(i + 4).min(oracle.len())],
                &ours[lo..(i + 4).min(ours.len())]
            );
        }
        assert_eq!(ours.len(), oracle.len(), "same number of tower lines");
    }
}

#[cfg(test)]
mod tests {
    use super::test_oracle::*;
    use super::*;
    use crate::print_config::ConfigBase;

    fn oracle_gcode() -> String {
        let path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../tests/fixtures/wipe_tower/two_cubes_P1S_PLA_PLA_prime_tower.gcode");
        std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()))
    }

    /// The `PrintConfig` OrcaSlicer sliced the oracle with.
    fn oracle_print_config(gcode: &str) -> PrintConfig {
        let dynamic = oracle_dynamic_config(gcode);
        let mut config = PrintConfig::defaults();
        config.apply(&dynamic, true).expect("apply the oracle config");
        config
    }

    #[test]
    fn the_tower_geometry_helpers_match_upstream_tables() {
        // `min_depth_per_height` interpolation (WipeTower.cpp:1322-1360).
        assert_eq!(WipeTower::get_limit_depth_by_height(3.0), 5.0);
        assert_eq!(WipeTower::get_limit_depth_by_height(5.0), 5.0);
        assert!((WipeTower::get_limit_depth_by_height(52.5) - 12.5).abs() < 1e-4);
        assert_eq!(WipeTower::get_limit_depth_by_height(100.0), 20.0);
        assert!((WipeTower::get_limit_depth_by_height(175.0) - 30.0).abs() < 1e-4);
        assert_eq!(WipeTower::get_limit_depth_by_height(1000.0), 60.0);
        assert_eq!(WipeTower::get_auto_brim_by_height(50.0), 4.0);
        assert_eq!(WipeTower::get_auto_brim_by_height(150.0), 8.0);
    }

    #[test]
    fn is_valid_gcode_ignores_comments_blank_lines_and_an_unterminated_tail() {
        assert!(!is_valid_gcode(""));
        assert!(!is_valid_gcode("; comment\n   \n"));
        assert!(is_valid_gcode("; comment\n  G1 X1\n"));
        assert!(!is_valid_gcode("G1 X1"), "only newline-terminated lines count");
    }

    #[test]
    fn the_msvc_map_order_puts_a_colliding_key_before_its_bucket() {
        let mut m: MsvcIntMapOrder<f32> = MsvcIntMapOrder::default();
        let b = MsvcIntMapOrder::<f32>::bucket;
        let a = 0;
        let same = (1..1000).find(|&k| b(k) == b(a)).unwrap();
        let other = (1..1000).find(|&k| b(k) != b(a)).unwrap();
        *m.entry(a) = 1.0;
        *m.entry(other) = 2.0;
        *m.entry(same) = 3.0;
        let keys: Vec<i32> = m.iter().map(|(k, _)| *k).collect();
        assert_eq!(keys, vec![same, a, other]);
    }

    #[test]
    fn plan_toolchange_reserves_whole_lines_of_depth() {
        let gcode = oracle_gcode();
        let config = oracle_print_config(&gcode);
        let wt = planned_two_cube_tower(&config);
        assert_eq!(wt.plan().len(), 100);
        let tc = wt.plan()[0].tool_changes[0];
        assert_eq!((tc.old_tool, tc.new_tool), (0, 1));
        // 45 mm^3 at 0.2 mm on a 0.5 mm line, 34 mm wide: ceil(length / 34) lines.
        let flow_area = 0.2f32 * (0.5 - 0.2 * (1.0 - PI as f32 / 4.0));
        let length = 45.0 / flow_area;
        assert!((tc.wipe_length - length).abs() < 1e-3);
        assert_eq!(tc.required_depth, (length / 34.0).ceil() * 0.5);
        // The CONFIG_BLOCK's 64 is the matrix already multiplied by 0.3.
        assert!((tc.purge_volume - 64.0).abs() < 1e-3, "{}", tc.purge_volume);
    }

    /// The generator's tower lines, post-processed as the exporter would, are
    /// OrcaSlicer 2.3.2's line for line.
    #[test]
    fn the_bbl_generator_matches_the_orca_oracle_line_for_line() {
        let gcode = oracle_gcode();
        let config = oracle_print_config(&gcode);
        let mut wt = planned_two_cube_tower(&config);
        let mut tool_changes = Vec::new();
        wt.generate_new(&mut tool_changes);
        assert_eq!(tool_changes.len(), 100);

        let translation = Vec2f::new(
            config.wipe_tower_x()[0] as f32 + wt.get_rib_offset().x,
            config.wipe_tower_y()[0] as f32 + wt.get_rib_offset().y,
        );
        let angle = config.wipe_tower_rotation_angle() as f32 / 180.0 * std::f32::consts::PI;
        let off = config.extruder_offset()[0];
        let ours = our_tower_lines(
            &tool_changes,
            translation,
            angle,
            Vec2f::new(off.x as f32, off.y as f32),
        );
        let oracle = oracle_tower_lines(&gcode);
        assert_same_lines(&oracle, &ours);
    }
}
