//! Port of libslic3r/GCode/WipeTower2.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! The Prusa-derived prime tower generator `Print::_make_wipe_tower` constructs
//! for every printer that is *not* a Bambu Lab one (Print.cpp:3257-3359). It
//! produces the same result types as the BBS generator in [`super::wipe_tower`]
//! ([`ToolChangeResult`], [`Extrusion`], [`BoxCoordinates`]), exactly as
//! upstream `WipeTower2` shares `WipeTower::ToolChangeResult`.
//!
//! # What `Print` calls, and therefore what is ported
//!
//! The constructor, [`WipeTower2::set_extruder`] per filament,
//! [`WipeTower2::prime`], [`WipeTower2::plan_toolchange`] per layer / tool
//! change, [`WipeTower2::generate`], then [`WipeTower2::set_layer`] +
//! [`WipeTower2::tool_change`] with no tool for the final unload, and the
//! getters. The statics [`WipeTower2::get_wipe_tower_cone_base`] and
//! [`WipeTower2::extract_wipe_volumes`] are called from Print.cpp:2691 and
//! :3043. That reaches the whole generator: the writer
//! ([`WipeTowerWriter2`]), `construct_tcr`, `toolchange_Unload` / `Change` /
//! `Load` / `Wipe` (ramming, cooling and stamping moves), `finish_layer`,
//! `plan_tower`, `save_on_last_wipe` (it *is* called: five times from
//! `generate`, WipeTower2.cpp:2257, and its side effects on the generator
//! state carry into the final pass), `merge_tcr`,
//! `first_toolchange_to_nonsoluble`, the rib / rectangle wall
//! (`generate_support_rib_wall`, `generate_rib_polygon`) and the stabilization
//! cone (`generate_support_cone_wall`, with its monotonic-line infill on the
//! first layer).
//!
//! # Not ported
//!
//! * `chamfer_polygon`, `rounding_rectangle`, `remove_points_from_segment`,
//!   `scale_polygon`, `unscale_polygon`, `is_valid_gcode`, `align_round`,
//!   `align_ceil`, `align_floor`, `flat_iron_area`, `flat_iron_speed`,
//!   `wipe_tower_wall_infill_overlap`, `WT_SIMPLIFY_TOLERANCE_SCALED` and
//!   `nozzle_diameter_to_nozzle_change_width`: file-static in WipeTower2.cpp and
//!   never used by it (copies of the BBS helpers).
//! * `remove_points_from_polygon`, `move_point_along_polygon`, `insert_points`
//!   and `ray_intersetion_line`: only reached from `contrust_gap_for_skip_points`
//!   with a non-empty skip-point list, but its only caller passes
//!   `std::vector<Vec2f>()` (WipeTower2.cpp:2410), and `generate_support_rib_wall`
//!   is itself only called with `skip_points == false`. The empty-list branch is
//!   ported inline.
//! * `rounding_polygon` is not re-ported: it is byte-for-byte the BBS helper,
//!   which [`super::wipe_tower::rounding_polygon`] already ports and exports.
//! * `ENABLE_GCODE_VIEWER_DATA_CHECKING` (`change_analyzer_mm3_per_mm`): a
//!   compile-time debug switch that is off in release builds.
//!
//! # Quirks preserved
//!
//! * The writer's constructor sets the global `GCodeProcessor::s_IsBBLPrinter =
//!   false` (WipeTower2.cpp:582) and then reads `reserved_tag`, so every tag this
//!   module writes comes from `Reserved_Tags_compatible` (`;HEIGHT:`, `;TYPE:`,
//!   `;WIDTH:`); this port reads [`RESERVED_TAGS_COMPATIBLE`] directly. The
//!   global side effect itself (which also flips later `reserved_tag` calls
//!   in the same process) is not emulated.
//! * The analyzer tags are written with `ostream << float` (`%g`, six
//!   significant digits), not with `std::to_string` as the BBS writer does.
//! * `WipeTowerWriter2`'s constructor never stores `enable_arc_fitting` (the
//!   initializer is commented out, WipeTower2.cpp:578), so `generate_path` never
//!   fits arcs and `extrude_arc` is never reached; both are ported anyway.
//! * `extrude_explicit(const Vec2f&, ...)` forwards only `record_length`, so the
//!   volumetric flow limit is always on through that overload; `cool()` passes
//!   `false` as the *feedrate* of its second move.
//! * `prime` indexes `wipe_volumes[tools[idx_tool-1]]` for the last tool, which
//!   is out of bounds when only one tool is primed; this port reads 0 there.
//! * `toolchange_Wipe` compares against `0.377 * target_speed` in double while
//!   its neighbours compare in float.
//! * `set_layer` advances the layer iterator *before* testing `is_first_layer`
//!   (the BBS generator does it after).

use crate::bounding_box::BoundingBoxf;
use crate::clipper_utils::{diff_ex, offset, offset_ex, union_, ApplySafetyOffset};
use crate::config::format_double;
use crate::expolygon::{get_extents as get_extents_expolygon, ExPolygon};
use crate::extrusion_role::{role_to_string, ExtrusionRole};
use crate::fill::fill_base::{new_from_type, FillParams};
use crate::gcode::arc_fitter::circle::{ArcDirection, ArcSegment};
use crate::gcode::arc_fitter::{do_arc_fitting_and_simplify, EMovePathType};
use crate::gcode::gcode_processor::{ETags, RESERVED_TAGS_COMPATIBLE};
use crate::libslic3r::{scale_, scaling_factor, CoordT, EPSILON, PI};
use crate::line::Line;
use crate::multipoint::MultiPoint;
use crate::point::{Point, Vec2d, Vec2f, Vec3d};
use crate::polygon::{to_polyline, Polygon};
use crate::polyline::Polylines;
use crate::print_config::{GCodeFlavor, InfillPattern, PrintConfig, PrintRegionConfig, WipeTowerWallType};
use crate::surface::{Surface, SurfaceType};

use super::wipe_tower::{rounding_polygon, BoxCoordinates, Extrusion, ToolChangeResult};

// ---------------------------------------------------------------------------
// File-static constants and helpers (WipeTower2.cpp:27-556)
// ---------------------------------------------------------------------------

/// `WIPE_TOWER_RESOLUTION`.
const WIPE_TOWER_RESOLUTION: f64 = 0.1;
/// `arc_fit_size`.
const ARC_FIT_SIZE: i32 = 20;

/// `SCALED_WIPE_TOWER_RESOLUTION` (`WIPE_TOWER_RESOLUTION / SCALING_FACTOR`).
fn scaled_wipe_tower_resolution() -> f64 {
    WIPE_TOWER_RESOLUTION / scaling_factor()
}

/// `enum class LimitFlow`: which volumetric limit `extrude_arc_explicit`
/// applies.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LimitFlow {
    None,
    LimitPrintFlow,
    LimitRammingFlow,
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

/// `ConfigOptionStrings::get_at(i)`.
#[inline]
fn get_at_str(values: &[String], i: usize) -> String {
    values
        .get(i)
        .or_else(|| values.first())
        .cloned()
        .unwrap_or_default()
}

/// `GCodeProcessor::reserved_tag(tag)` after the writer forced
/// `s_IsBBLPrinter = false` (WipeTower2.cpp:582).
#[inline]
fn tag(t: ETags) -> &'static str {
    RESERVED_TAGS_COMPATIBLE[t as usize]
}

/// `Slic3r::float_to_string_decimal_point(value, precision)` with a precision:
/// `std::to_chars(..., chars_format::fixed, precision)` on Windows.
///
/// Non-finite values are spelled as MSVC's `to_chars` spells them (`inf`,
/// `-inf`, `nan`, and `-nan(ind)` for the default negative NaN of `0.f/0.f`).
#[inline]
fn fixed(v: f64, precision: usize) -> String {
    if v.is_nan() {
        return if v.is_sign_negative() {
            "-nan(ind)".into()
        } else {
            "nan".into()
        };
    }
    if v.is_infinite() {
        return if v < 0.0 { "-inf".into() } else { "inf".into() };
    }
    format!("{v:.precision$}")
}

/// `int(double)` as MSVC x64 compiles it (`cvttsd2si`): truncation, with NaN
/// and out-of-range values becoming `INT_MIN` instead of saturating.
#[inline]
fn c_int_cast(v: f64) -> i32 {
    if v.is_nan() || v >= 2147483648.0 || v <= -2147483649.0 {
        i32::MIN
    } else {
        v as i32
    }
}

/// `std::min(a, b)`: `(b < a) ? b : a`, which keeps `a` when either is NaN.
#[inline]
fn std_min(a: f32, b: f32) -> f32 {
    if b < a {
        b
    } else {
        a
    }
}

/// `std::max(a, b)`: `(a < b) ? b : a`.
#[inline]
fn std_max(a: f32, b: f32) -> f32 {
    if a < b {
        b
    } else {
        a
    }
}

/// `std::clamp(v, lo, hi)`: `(v < lo) ? lo : (hi < v) ? hi : v`, which (unlike
/// `f32::clamp`) does not panic when `lo > hi`.
#[inline]
fn std_clamp(v: f32, lo: f32, hi: f32) -> f32 {
    if v < lo {
        lo
    } else if hi < v {
        hi
    } else {
        v
    }
}

/// `Geometry::deg2rad<float>`: `float(PI) * angle / float(180.0)`.
#[inline]
fn deg2rad_f(angle: f32) -> f32 {
    PI as f32 * angle / 180.0
}

/// `Geometry::deg2rad<double>`.
#[inline]
fn deg2rad_d(angle: f64) -> f64 {
    PI * angle / 180.0
}

// --- scaled / unscaled with upstream's float semantics (Point.hpp:522-576) ---

/// `scaled(Vec2f)`: float division by `float(SCALING_FACTOR)`, then a truncating
/// cast to `coord_t`.
#[inline]
fn scaled_vec2f(v: Vec2f) -> Point {
    let sf = scaling_factor() as f32;
    Point::new((v.x / sf) as CoordT, (v.y / sf) as CoordT)
}
/// `scaled(float)`.
#[inline]
fn scaled_f32(v: f32) -> CoordT {
    (v / scaling_factor() as f32) as CoordT
}
/// `unscaled<float>(Point)`.
#[inline]
fn unscaled_f(p: Point) -> Vec2f {
    let sf = scaling_factor() as f32;
    Vec2f::new(p.x as f32 * sf, p.y as f32 * sf)
}
/// `unscale(Point)` / `unscaled(Point)`: `Vec2d`.
#[inline]
fn unscaled_d(p: Point) -> Vec2d {
    let sf = scaling_factor();
    Vec2d::new(p.x as f64 * sf, p.y as f64 * sf)
}
/// `unscale(Point).cast<float>()`: double unscale, then narrowed.
#[inline]
fn unscale_cast_f(p: Point) -> Vec2f {
    let d = unscaled_d(p);
    Vec2f::new(d.x as f32, d.y as f32)
}
/// `unscaled<float>(double)`: `float(v) * float(SCALING_FACTOR)`.
#[inline]
fn unscaled_f_scalar(v: f64) -> f32 {
    v as f32 * scaling_factor() as f32
}
/// `Point::new_scale(Vec2f)`: `coord_t(v.x() / SCALING_FACTOR)` in double.
#[inline]
fn new_scale_vec2f(v: Vec2f) -> Point {
    Point::new_scale(v.x as f64, v.y as f64)
}
/// `Vec2f.squaredNorm()`.
#[inline]
fn squared_norm_f(v: Vec2f) -> f32 {
    v.x * v.x + v.y * v.y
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
    // `rect[0] = {p1.x() + ox, p1.y() + oy};`: a braced `Point{double, double}`,
    // which rounds.
    let rect = vec![
        Point::from_f64(p1.x as f64 + ox, p1.y as f64 + oy),
        Point::from_f64(p1.x as f64 - ox, p1.y as f64 - oy),
        Point::from_f64(p2.x as f64 - ox, p2.y as f64 - oy),
        Point::from_f64(p2.x as f64 + ox, p2.y as f64 + oy),
    ];
    Polygon::from_points(rect)
}

/// `struct Segment`: one piece of a wall path, straight or an arc.
#[derive(Debug, Clone, Copy)]
struct Segment {
    start: Vec2f,
    end: Vec2f,
    is_arc: bool,
    arcsegment: ArcSegment,
}

impl Segment {
    /// `Segment(const Vec2f& s, const Vec2f& e)`.
    fn new(start: Vec2f, end: Vec2f) -> Self {
        Self {
            start,
            end,
            is_arc: false,
            arcsegment: ArcSegment::default(),
        }
    }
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

/// `volume_to_length(volume, line_width, layer_height)`: length of an extrusion
/// line that extrudes the given volume.
fn volume_to_length(volume: f32, line_width: f32, layer_height: f32) -> f32 {
    0.0f32.max(volume / (layer_height * (line_width - layer_height * (1.0 - PI as f32 / 4.0))))
}

/// `length_to_volume(length, line_width, layer_height)`.
fn length_to_volume(length: f32, line_width: f32, layer_height: f32) -> f32 {
    0.0f32.max(length * layer_height * (line_width - layer_height * (1.0 - PI as f32 / 4.0)))
}

/// `get_wipe_depth(volume, layer_height, perimeter_width, extra_flow,
/// extra_spacing, width)`: the tower depth a purge of `volume` needs.
fn get_wipe_depth(
    volume: f32,
    layer_height: f32,
    perimeter_width: f32,
    extra_flow: f32,
    extra_spacing: f32,
    width: f32,
) -> f32 {
    let mut length_to_extrude = volume_to_length(volume, perimeter_width, layer_height) / extra_flow;
    length_to_extrude = length_to_extrude.max(0.0);
    ((length_to_extrude / width) as i32 + 1) as f32 * perimeter_width * extra_spacing
}

/// The arc sampling of `extrude_arc_explicit`: point `j` of `n` from the arc
/// start, with upstream's float angle.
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

/// Emulates `std::istringstream >> float` on MSVC for `set_extruder`'s ramming
/// parameters: skip whitespace; at end of stream the extraction fails and leaves
/// the value untouched; otherwise the longest float prefix is parsed, and a
/// token with no digits stores `0` and fails. Once failed, every later
/// extraction fails without touching its value.
struct FloatStream<'s> {
    text: &'s str,
    pos: usize,
    failed: bool,
}

impl<'s> FloatStream<'s> {
    fn new(text: &'s str) -> Self {
        Self {
            text,
            pos: 0,
            failed: false,
        }
    }

    /// `stream >> value`; returns whether the extraction succeeded.
    fn extract(&mut self, value: &mut f32) -> bool {
        if self.failed {
            return false;
        }
        let b = self.text.as_bytes();
        let mut i = self.pos;
        while i < b.len() && b[i].is_ascii_whitespace() {
            i += 1;
        }
        if i == b.len() {
            // The sentry fails: eofbit | failbit, value unmodified.
            self.pos = i;
            self.failed = true;
            return false;
        }
        let start = i;
        if b[i] == b'+' || b[i] == b'-' {
            i += 1;
        }
        let mut digits = 0;
        while i < b.len() && b[i].is_ascii_digit() {
            i += 1;
            digits += 1;
        }
        if i < b.len() && b[i] == b'.' {
            i += 1;
            while i < b.len() && b[i].is_ascii_digit() {
                i += 1;
                digits += 1;
            }
        }
        if digits == 0 {
            *value = 0.0;
            self.pos = i;
            self.failed = true;
            return false;
        }
        if i < b.len() && (b[i] == b'e' || b[i] == b'E') {
            let mut j = i + 1;
            if j < b.len() && (b[j] == b'+' || b[j] == b'-') {
                j += 1;
            }
            let mut edigits = 0;
            while j < b.len() && b[j].is_ascii_digit() {
                j += 1;
                edigits += 1;
            }
            if edigits > 0 {
                i = j;
            }
        }
        self.pos = i;
        match self.text[start..i].parse::<f32>() {
            Ok(v) if v.is_finite() => {
                *value = v;
                true
            }
            _ => {
                *value = 0.0;
                self.failed = true;
                false
            }
        }
    }
}

// ---------------------------------------------------------------------------
// WipeTowerWriter2 (WipeTower2.cpp:561-1196)
// ---------------------------------------------------------------------------

/// `class WipeTowerWriter2`: accumulates one block of tower G-code.
///
/// Upstream holds a reference to the tower's `m_filpar`; the writer here keeps a
/// copy of the two fields it reads (filament 0's cross-section and each
/// filament's `max_e_speed`) so the tower can be mutated while a writer is live.
#[derive(Debug, Clone)]
pub struct WipeTowerWriter2 {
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
    /// Always `false`: upstream's constructor never stores its argument.
    enable_arc_fitting: bool,
    filament_area0: f32,
    max_e_speed: Vec<f32>,
}

impl WipeTowerWriter2 {
    /// `WipeTowerWriter2(layer_height, line_width, flavor, filament_parameters,
    /// enable_arc_fitting)`.
    pub fn new(
        layer_height: f32,
        line_width: f32,
        flavor: GCodeFlavor,
        filpar: &[FilamentParameters],
        _enable_arc_fitting: bool,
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
            // `m_enable_arc_fitting(enable_arc_fitting)` is commented out
            // upstream (WipeTower2.cpp:578).
            enable_arc_fitting: false,
            filament_area0: filpar.first().map(|f| f.filament_area).unwrap_or(0.0),
            max_e_speed: filpar.iter().map(|f| f.max_e_speed).collect(),
        };
        // Adds tags for the analyzer: don't rely on it knowing the layer height.
        // `str << ... << m_layer_height`: a float through an ostream.
        w.gcode += &format!(";{}{}\n", tag(ETags::Height), format_double(layer_height as f64));
        w.gcode += &format!(
            ";{}{}\n",
            tag(ETags::Role),
            role_to_string(ExtrusionRole::WipeTower)
        );
        w.change_analyzer_line_width(line_width);
        w
    }

    /// `change_analyzer_line_width(line_width)`.
    pub fn change_analyzer_line_width(&mut self, line_width: f32) -> &mut Self {
        self.gcode += &format!(";{}{}\n", tag(ETags::Width), format_double(line_width as f64));
        self
    }

    /// `set_initial_position(pos, width = 0, depth = 0, internal_angle = 0)`.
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

    /// `set_position(pos)`.
    pub fn set_position(&mut self, pos: Vec2f) -> &mut Self {
        self.current_pos = pos;
        self
    }

    /// `set_initial_tool(tool)`.
    pub fn set_initial_tool(&mut self, tool: usize) -> &mut Self {
        self.current_tool = tool;
        self
    }

    /// `set_z(z)`.
    pub fn set_z(&mut self, z: f32) -> &mut Self {
        self.current_z = z;
        self
    }

    /// `set_extrusion_flow(flow)`.
    pub fn set_extrusion_flow(&mut self, flow: f32) -> &mut Self {
        self.extrusion_flow = flow;
        self
    }

    /// `set_y_shift(shift)`.
    pub fn set_y_shift(&mut self, shift: f32) -> &mut Self {
        self.current_pos.y -= shift - self.y_shift;
        self.y_shift = shift;
        self
    }

    /// `disable_linear_advance()`.
    pub fn disable_linear_advance(&mut self) -> &mut Self {
        match self.gcode_flavor {
            GCodeFlavor::RepRapSprinter | GCodeFlavor::RepRapFirmware => {
                self.gcode += &format!("M572 D{} S0\n", self.current_tool);
            }
            GCodeFlavor::Klipper => self.gcode += "SET_PRESSURE_ADVANCE ADVANCE=0\n",
            _ => self.gcode += "M900 K0\n",
        }
        self
    }

    /// `switch_filament_monitoring(enable)`.
    pub fn switch_filament_monitoring(&mut self, enable: bool) -> &mut Self {
        self.gcode += "G4 S0\nM591 ";
        self.gcode += if enable { "R" } else { "S0" };
        self.gcode += "\n";
        self
    }

    /// `suppress_preview()`: the following moves are not shown as extrusions.
    pub fn suppress_preview(&mut self) -> &mut Self {
        self.preview_suppressed = true;
        self
    }

    /// `resume_preview()`.
    pub fn resume_preview(&mut self) -> &mut Self {
        self.preview_suppressed = false;
        self
    }

    /// `feedrate(f)`.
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

    /// `gcode()`.
    pub fn gcode(&self) -> &str {
        &self.gcode
    }
    /// `extrusions()`.
    pub fn extrusions(&self) -> &[Extrusion] {
        &self.extrusions
    }
    /// `x()`.
    pub fn x(&self) -> f32 {
        self.current_pos.x
    }
    /// `y()`.
    pub fn y(&self) -> f32 {
        self.current_pos.y
    }
    /// `pos()`.
    pub fn pos(&self) -> Vec2f {
        self.current_pos
    }
    /// `start_pos_rotated()`.
    pub fn start_pos_rotated(&self) -> Vec2f {
        self.start_pos
    }
    /// `pos_rotated()`.
    pub fn pos_rotated(&self) -> Vec2f {
        self.rotate(self.current_pos)
    }
    /// `elapsed_time()`.
    pub fn elapsed_time(&self) -> f32 {
        self.elapsed_time
    }
    /// `get_and_reset_used_filament_length()`.
    pub fn get_and_reset_used_filament_length(&mut self) -> f32 {
        let temp = self.used_filament_length;
        self.used_filament_length = 0.0;
        temp
    }

    /// `m_filpar[tool].max_e_speed`.
    fn max_e_speed_of(&self, tool: usize) -> f32 {
        self.max_e_speed.get(tool).copied().unwrap_or(f32::MAX)
    }

    /// `extrude_explicit(x, y, e, f = 0, record_length = false,
    /// limit_volumetric_flow = true)`.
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
            // Width of a squished extrusion, corrected for the roundings of the
            // squished extrusions.
            let mut width = e * self.filament_area0 / (len * self.layer_height);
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
                f /= 1.0f32.max(e_speed / self.max_e_speed_of(self.current_tool));
            }
            let s = self.set_format_f(f);
            self.gcode += &s;
        }

        // Append a newline if at least one of X, Y, E, F was written; otherwise
        // remove the "G1" (WipeTower2.cpp:713).
        if !self.gcode.ends_with("G1") {
            self.gcode += "\n";
        } else {
            let n = self.gcode.len();
            self.gcode.truncate(n - 2);
        }

        self.current_pos.x = x;
        self.current_pos.y = y;

        // Update the elapsed time with a rough estimate.
        self.elapsed_time += (if len == 0.0 { e.abs() } else { len }) / self.current_feedrate * 60.0;
        self
    }

    /// `extrude_explicit(const Vec2f &dest, e, f, record_length,
    /// limit_volumetric_flow)`.
    ///
    /// Quirk preserved: upstream forwards only `record_length`, so the volumetric
    /// limit is always on through this overload.
    pub fn extrude_explicit_to(&mut self, dest: Vec2f, e: f32, f: f32, record_length: bool) -> &mut Self {
        self.extrude_explicit(dest.x, dest.y, e, f, record_length, true)
    }

    /// `travel(x, y, f = 0)`: `f == 0` keeps the current feedrate.
    pub fn travel(&mut self, x: f32, y: f32, f: f32) -> &mut Self {
        self.extrude_explicit(x, y, 0.0, f, false, true)
    }

    /// `travel(const Vec2f &dest, f = 0)`.
    pub fn travel_to(&mut self, dest: Vec2f, f: f32) -> &mut Self {
        self.extrude_explicit(dest.x, dest.y, 0.0, f, false, true)
    }

    /// `extrude(x, y, f = 0)`: a line with the writer's extrusion flow.
    pub fn extrude(&mut self, x: f32, y: f32, f: f32) -> &mut Self {
        let dx = x - self.current_pos.x;
        let dy = y - self.current_pos.y;
        let e = (dx * dx + dy * dy).sqrt() * self.extrusion_flow;
        self.extrude_explicit(x, y, e, f, true, true)
    }

    /// `extrude(const Vec2f &dest, f = 0)`.
    pub fn extrude_to(&mut self, dest: Vec2f, f: f32) -> &mut Self {
        self.extrude(dest.x, dest.y, f)
    }

    /// `rectangle(ld, width, height, f = 0)`.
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

        // Travel to the closest corner.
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

    /// `rectangle(const box_coordinates&, f = 0)`.
    pub fn rectangle_box(&mut self, bx: &BoxCoordinates, f: f32) -> &mut Self {
        self.rectangle(
            Vec2f::new(bx.ld.x, bx.ld.y),
            bx.ru.x - bx.lu.x,
            bx.ru.y - bx.rd.y,
            f,
        );
        self
    }

    /// `load(e, f = 0)`.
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

    /// `retract(e, f = 0)`.
    pub fn retract(&mut self, e: f32, f: f32) -> &mut Self {
        self.load(-e, f)
    }

    /// `load_move_x_advanced(farthest_x, loading_dist, loading_speed,
    /// max_x_speed = 50)`: load while moving towards `farthest_x`, shortening the
    /// move if the X speed would exceed `max_x_speed`.
    pub fn load_move_x_advanced(
        &mut self,
        farthest_x: f32,
        loading_dist: f32,
        loading_speed: f32,
        max_x_speed: f32,
    ) -> &mut Self {
        // Time that the move must take.
        let time = (loading_dist / loading_speed).abs();
        // Max x-distance that we can travel.
        let mut x_distance = (farthest_x - self.x()).abs();
        // x-speed to do it in that time.
        let mut x_speed = x_distance / time;

        if x_speed > max_x_speed {
            // Necessary x_speed is too high: shorten the distance.
            x_distance = max_x_speed * time;
            x_speed = max_x_speed;
        }

        let end_point = self.x() + (if farthest_x > self.x() { 1.0 } else { -1.0 }) * x_distance;
        let y = self.y();
        self.extrude_explicit(end_point, y, loading_dist, x_speed * 60.0, false, false)
    }

    /// `load_move_x_advanced_there_and_back(farthest_x, e_dist, e_speed,
    /// x_speed)`: respects both the loading speed and the X speed.
    pub fn load_move_x_advanced_there_and_back(
        &mut self,
        farthest_x: f32,
        e_dist: f32,
        e_speed: f32,
        x_speed: f32,
    ) -> &mut Self {
        let old_x = self.x();
        // Time that the whole move must take.
        let time = (e_dist / e_speed).abs();
        // Max x-distance that we can travel.
        let x_max_dist = (farthest_x - self.x()).abs();
        // Total x-distance to travel during the move.
        let x_dist = x_speed * time;
        // How many there-and-back moves.
        let n = (x_dist / (2.0 * x_max_dist) + 1.0) as i32;
        // Actual / required distance if the move is not shortened.
        let r = (2 * n) as f32 * x_max_dist / x_dist;

        let end_point = self.x() + (if farthest_x > self.x() { 1.0 } else { -1.0 }) * x_max_dist / r;
        for _ in 0..n {
            let y = self.y();
            self.extrude_explicit(
                end_point,
                y,
                e_dist / (2.0 * n as f32),
                x_speed * 60.0,
                false,
                false,
            );
            let y = self.y();
            self.extrude_explicit(old_x, y, e_dist / (2.0 * n as f32), x_speed * 60.0, false, false);
        }
        self
    }

    /// `z_hop(hop, f = 0)`: elevate the extruder above the current print_z.
    pub fn z_hop(&mut self, hop: f32, f: f32) -> &mut Self {
        self.gcode += &format!("G1 Z{}", fixed((self.current_z + hop) as f64, 3));
        if f != 0.0 && f != self.current_feedrate {
            let s = self.set_format_f(f);
            self.gcode += &s;
        }
        self.gcode += "\n";
        self
    }

    /// `z_hop_reset(f = 0)`.
    pub fn z_hop_reset(&mut self, f: f32) -> &mut Self {
        self.z_hop(0.0, f)
    }

    /// `ram(x1, x2, dy, e0, e, f)`: move to `x1, +dy`, extrude quickly `e` to `x2`.
    pub fn ram(&mut self, x1: f32, x2: f32, dy: f32, e0: f32, e: f32, f: f32) -> &mut Self {
        let y = self.current_pos.y + dy;
        self.extrude_explicit(x1, y, e0, f, true, false);
        let y = self.current_pos.y;
        self.extrude_explicit(x2, y, e, 0.0, true, false);
        self
    }

    /// `cool(x1, x2, e1, e2, f)`.
    ///
    /// Quirk preserved: the second move passes `false` as its feedrate
    /// (`extrude_explicit(x2, y, e2, false, false)`), so it keeps the current
    /// feedrate, records no length and keeps the volumetric limit on.
    pub fn cool(&mut self, x1: f32, x2: f32, e1: f32, e2: f32, f: f32) -> &mut Self {
        let y = self.current_pos.y;
        self.extrude_explicit(x1, y, e1, f, false, false);
        let y = self.current_pos.y;
        self.extrude_explicit(x2, y, e2, 0.0, false, true);
        self
    }

    /// `set_tool(tool)`.
    pub fn set_tool(&mut self, tool: usize) -> &mut Self {
        self.current_tool = tool;
        self
    }

    /// `set_extruder_temp(temperature, wait = false)`.
    pub fn set_extruder_temp(&mut self, temperature: i32, wait: bool) -> &mut Self {
        // To flush the planner queue.
        self.gcode += "G4 S0\n";
        self.gcode += &format!("M{} S{}\n", if wait { 109 } else { 104 }, temperature);
        self
    }

    /// `wait(time)`: dwell for `time` seconds.
    pub fn wait(&mut self, time: f32) -> &mut Self {
        if time == 0.0 {
            return self;
        }
        self.gcode += &format!("G4 S{}\n", fixed(time as f64, 3));
        self
    }

    /// `speed_override(speed)`.
    pub fn speed_override(&mut self, speed: i32) -> &mut Self {
        self.gcode += &format!("M220 S{speed}\n");
        self
    }

    /// `speed_override_backup()`: Marlin only.
    pub fn speed_override_backup(&mut self) -> &mut Self {
        if matches!(
            self.gcode_flavor,
            GCodeFlavor::MarlinLegacy | GCodeFlavor::MarlinFirmware
        ) {
            self.gcode += "M220 B\n";
        }
        self
    }

    /// `speed_override_restore()`: Marlin only.
    pub fn speed_override_restore(&mut self) -> &mut Self {
        if matches!(
            self.gcode_flavor,
            GCodeFlavor::MarlinLegacy | GCodeFlavor::MarlinFirmware
        ) {
            self.gcode += "M220 R\n";
        }
        self
    }

    /// `set_extruder_trimpot(current)`.
    pub fn set_extruder_trimpot(&mut self, current: i32) -> &mut Self {
        if self.gcode_flavor == GCodeFlavor::Klipper {
            return self;
        }
        if matches!(
            self.gcode_flavor,
            GCodeFlavor::RepRapSprinter | GCodeFlavor::RepRapFirmware
        ) {
            self.gcode += "M906 E";
        } else {
            self.gcode += "M907 E";
        }
        self.gcode += &format!("{current}\n");
        self
    }

    /// `flush_planner_queue()`.
    pub fn flush_planner_queue(&mut self) -> &mut Self {
        self.gcode += "G4 S0\n";
        self
    }

    /// `reset_extruder()`.
    pub fn reset_extruder(&mut self) -> &mut Self {
        self.gcode += "G92 E0\n";
        self
    }

    /// `comment_with_value(comment, value)`.
    pub fn comment_with_value(&mut self, comment: &str, value: i32) -> &mut Self {
        self.gcode += &format!(";{comment}{value}\n");
        self
    }

    /// `set_fan(speed)`.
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

    /// `append(text)`.
    pub fn append(&mut self, text: &str) -> &mut Self {
        self.gcode += text;
        self
    }

    /// `wipe_path()`.
    pub fn wipe_path(&self) -> &[Vec2f] {
        &self.wipe_path
    }

    /// `add_wipe_point(pt)`.
    pub fn add_wipe_point(&mut self, pt: Vec2f) -> &mut Self {
        let r = self.rotate(pt);
        self.wipe_path.push(r);
        self
    }

    /// `add_wipe_point(x, y)`.
    pub fn add_wipe_point_xy(&mut self, x: f32, y: f32) -> &mut Self {
        self.add_wipe_point(Vec2f::new(x, y))
    }

    /// `extrude_arc_explicit(arc, f = 0, record_length = false,
    /// limit_flow = LimitPrintFlow)`.
    pub fn extrude_arc_explicit(
        &mut self,
        arc: &ArcSegment,
        f: f32,
        record_length: bool,
        limit_flow: LimitFlow,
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
            if limit_flow != LimitFlow::None {
                let e_speed = e / ((if len == 0.0 { e.abs() } else { len }) / f * 60.0);
                let tmp = self.max_e_speed_of(self.current_tool);
                f /= 1.0f32.max(e_speed / tmp);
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

    /// `extrude_arc(arc, f = 0, limit_flow = LimitPrintFlow)`: note that, unlike
    /// the BBS writer, it does not record the extruded length.
    pub fn extrude_arc(&mut self, arc: &ArcSegment, f: f32, limit_flow: LimitFlow) -> &mut Self {
        self.extrude_arc_explicit(arc, f, false, limit_flow)
    }

    /// The `get_closet_idx` lambda of `generate_path`.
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

    /// `generate_path(pls, feedrate, retract_length, retract_speed,
    /// used_fillet)`: extrude the polylines as one loop starting at the segment
    /// closest to the nozzle, with a retracted travel across every gap.
    pub fn generate_path(
        &mut self,
        pls: &mut Polylines,
        feedrate: f32,
        retract_length: f32,
        retract_speed: f32,
        _used_fillet: bool,
    ) {
        let mut segments: Vec<Segment> = Vec::new();
        if self.enable_arc_fitting {
            let mut fittings = Vec::with_capacity(pls.len());
            for pl in pls.iter_mut() {
                fittings.push(do_arc_fitting_and_simplify(
                    &mut pl.points,
                    scaled_wipe_tower_resolution(),
                ));
            }

            for (pl, fitting) in pls.iter().zip(fittings.iter()) {
                if pl.points.len() < 2 {
                    continue;
                }
                for fr in fitting {
                    if fr.path_type == EMovePathType::LinearMove {
                        for j in fr.start_point_index..fr.end_point_index {
                            segments.push(Segment::new(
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
                        segments.push(s);
                    }
                }
            }
            for pl in pls.iter_mut() {
                pl.simplify(scaled_wipe_tower_resolution());
            }
        } else {
            for pl in pls.iter() {
                if pl.points.len() < 2 {
                    continue;
                }
                for w in pl.points.windows(2) {
                    segments.push(Segment::new(unscaled_f(w[0]), unscaled_f(w[1])));
                }
            }
        }

        let index_of_closest = self.get_closet_idx(&segments);
        if index_of_closest < 0 {
            // Upstream indexes `segments[-1]` here; nothing to extrude.
            return;
        }
        let mut i = index_of_closest as usize;
        // Travel to the closest point.
        self.travel_to(segments[i].start, 0.0);
        if segments[i].is_arc {
            let arc = segments[i].arcsegment;
            self.extrude_arc(&arc, feedrate, LimitFlow::LimitPrintFlow);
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
                self.extrude_arc(&arc, feedrate, LimitFlow::LimitPrintFlow);
            } else {
                self.extrude_to(segments[i].end, feedrate);
            }
        }
    }

    /// `set_format_X(x)`.
    fn set_format_x(&mut self, x: f32) -> String {
        self.current_pos.x = x;
        format!(" X{}", fixed(x as f64, 3))
    }

    /// `set_format_Y(y)`.
    fn set_format_y(&mut self, y: f32) -> String {
        self.current_pos.y = y;
        format!(" Y{}", fixed(y as f64, 3))
    }

    /// `set_format_E(e)`.
    fn set_format_e(e: f32) -> String {
        format!(" E{}", fixed(e as f64, 4))
    }

    /// `set_format_F(f)`: `sprintf(buf, " F%d", int(floor(f + 0.5f)))`.
    fn set_format_f(&mut self, f: f32) -> String {
        self.current_feedrate = f;
        format!(" F{}", c_int_cast((f + 0.5).floor() as f64))
    }

    /// `rotate(pt)`: rotate around the center of the wipe tower by the internal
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
// WipeTower2 (WipeTower2.hpp:21-348, WipeTower2.cpp:1200-2532)
// ---------------------------------------------------------------------------

/// `WipeTower2::FilamentParameters`.
#[derive(Debug, Clone, PartialEq)]
pub struct FilamentParameters {
    pub material: String,
    pub is_soluble: bool,
    pub temperature: i32,
    pub first_layer_temperature: i32,
    pub loading_speed: f32,
    pub loading_speed_start: f32,
    pub unloading_speed: f32,
    pub unloading_speed_start: f32,
    pub delay: f32,
    pub filament_stamping_loading_speed: f32,
    pub filament_stamping_distance: f32,
    pub cooling_moves: i32,
    pub cooling_initial_speed: f32,
    pub cooling_final_speed: f32,
    pub ramming_line_width_multiplicator: f32,
    pub ramming_step_multiplicator: f32,
    pub max_e_speed: f32,
    pub ramming_speed: Vec<f32>,
    pub nozzle_diameter: f32,
    pub filament_area: f32,
    pub multitool_ramming: bool,
    pub multitool_ramming_time: f32,
    pub filament_minimal_purge_on_wipe_tower: f32,
    pub retract_length: f32,
    pub retract_speed: f32,
}

impl Default for FilamentParameters {
    /// `FilamentParameters()`: value-initialised, so the members without a
    /// default initializer (`nozzle_diameter`, `filament_area`,
    /// `multitool_ramming`, `retract_*`) are zero.
    fn default() -> Self {
        Self {
            material: "PLA".into(),
            is_soluble: false,
            temperature: 0,
            first_layer_temperature: 0,
            loading_speed: 0.0,
            loading_speed_start: 0.0,
            unloading_speed: 0.0,
            unloading_speed_start: 0.0,
            delay: 0.0,
            filament_stamping_loading_speed: 0.0,
            filament_stamping_distance: 0.0,
            cooling_moves: 0,
            cooling_initial_speed: 0.0,
            cooling_final_speed: 0.0,
            ramming_line_width_multiplicator: 1.0,
            ramming_step_multiplicator: 1.0,
            max_e_speed: f32::MAX,
            ramming_speed: Vec::new(),
            nozzle_diameter: 0.0,
            filament_area: 0.0,
            multitool_ramming: false,
            multitool_ramming_time: 0.0,
            filament_minimal_purge_on_wipe_tower: 0.0,
            retract_length: 0.0,
            retract_speed: 0.0,
        }
    }
}

/// `WipeTowerInfo::ToolChange`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ToolChange {
    pub old_tool: usize,
    pub new_tool: usize,
    pub required_depth: f32,
    pub ramming_depth: f32,
    pub first_wipe_line: f32,
    pub wipe_volume: f32,
    pub wipe_volume_total: f32,
}

impl ToolChange {
    /// `ToolChange(old, newtool, depth, ramming_depth, fwl, wv)`.
    fn new(old: usize, newtool: usize, depth: f32, ramming_depth: f32, fwl: f32, wv: f32) -> Self {
        Self {
            old_tool: old,
            new_tool: newtool,
            required_depth: depth,
            ramming_depth,
            first_wipe_line: fwl,
            wipe_volume: wv,
            wipe_volume_total: wv,
        }
    }
}

/// `WipeTower2::WipeTowerInfo`: tool changes planned for one layer.
#[derive(Debug, Clone, PartialEq)]
pub struct WipeTowerInfo {
    /// z position of the layer.
    pub z: f32,
    /// Layer height.
    pub height: f32,
    /// Depth of the layer based on all layers above.
    pub depth: f32,
    pub tool_changes: Vec<ToolChange>,
}

impl WipeTowerInfo {
    /// `WipeTowerInfo(z_par, layer_height_par)`.
    fn new(z_par: f32, layer_height_par: f32) -> Self {
        Self {
            z: z_par,
            height: layer_height_par,
            depth: 0.0,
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

/// `enum wipe_shape`: a fill-in direction. `set_layer` always resets it to
/// `Normal`; `Reversed` is kept because the y-shift expressions still test it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(dead_code)]
enum WipeShape {
    Normal,
    Reversed,
}

/// The anonymous bed-shape enum of `WipeTower2`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BedShape {
    Rectangular,
    Circular,
    Custom,
}

/// `Width_To_Nozzle_Ratio`: desired line width in multiples of nozzle diameter.
const WIDTH_TO_NOZZLE_RATIO: f32 = 1.25;
/// `WT_EPSILON`.
const WT_EPSILON: f32 = 1e-3;

/// `class WipeTower2`.
#[derive(Debug, Clone)]
pub struct WipeTower2 {
    /// Are we using a single extruder multimaterial printer?
    semm: bool,
    enable_filament_ramming: bool,
    is_mk4mmu3: bool,
    /// Left front corner of the wipe tower in mm.
    wipe_tower_pos: Vec2f,
    wipe_tower_width: f32,
    wipe_tower_depth: f32,
    wipe_tower_height: f32,
    wipe_tower_cone_angle: f32,
    /// Width of the brim (mm) from the config.
    wipe_tower_brim_width: f32,
    /// Width of the brim (mm) after generation.
    wipe_tower_brim_width_real: f32,
    /// Stored from the config but never read upstream.
    #[allow(dead_code)]
    wipe_tower_rotation_angle: f32,
    internal_rotation: f32,
    /// y shift passed to the writer.
    y_shift: f32,
    /// Current Z position.
    z_pos: f32,
    /// Current layer height.
    layer_height: f32,
    /// Maximum number of color changes per layer (never set upstream).
    max_color_changes: usize,
    /// The last temperature set, so it is not emitted again when unchanged.
    old_temperature: i32,
    travel_speed: f32,
    infill_speed: f32,
    wipe_tower_max_purge_speed: f32,
    perimeter_speed: f32,
    first_layer_speed: f32,
    /// `size_t(-1)` when not set.
    first_layer_idx: usize,

    wall_type: i32,
    used_fillet: bool,
    rib_width: f32,
    extra_rib_length: f32,
    rib_length: f32,

    enable_arc_fitting: bool,

    cooling_tube_retraction: f32,
    cooling_tube_length: f32,
    parking_pos_retraction: f32,
    extra_loading_move: f32,
    bridging: f32,
    no_sparse_layers: bool,
    set_extruder_trimpot: bool,
    adhesion: bool,
    gcode_flavor: GCodeFlavor,

    bed_shape: BedShape,
    /// Width of the bed bounding box.
    bed_width: f32,
    /// Bottom-left corner (rectangular beds).
    bed_bottom_left: Vec2f,

    /// Width of an extrusion line, also a perimeter spacing for 100% infill.
    perimeter_width: f32,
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
    wipe_volumes: Vec<Vec<f32>>,

    /// Current y position at the wipe tower.
    depth_traversed: f32,
    current_layer_finished: bool,
    left_to_right: bool,
    extra_flow: f32,
    extra_spacing_wipe: f32,
    extra_spacing_ramming: f32,

    /// Information about all layers and tool changes (filled by `plan_toolchange`).
    plan: Vec<WipeTowerInfo>,
    /// Upstream `m_layer_info` iterator into `m_plan`, as an index
    /// (`plan.len()` is `m_plan.end()`).
    layer_info: usize,

    /// Height of all extruded layers, not counting the layers later removed by
    /// "no_sparse_layers".
    current_height: f32,

    /// Used filament length per extruder.
    used_filament_length: Vec<f32>,
    used_filament_length_until_layer: Vec<(f32, Vec<f32>)>,
}

impl WipeTower2 {
    /// `WipeTower2::never_skip_tag()`.
    pub fn never_skip_tag() -> &'static str {
        "_GCODE_WIPE_TOWER_NEVER_SKIP_TAG"
    }

    /// `WipeTower2::get_wipe_tower_cone_base(width, height, depth, angle_deg)`:
    /// the radius and x-scaling of the stabilizing cone base.
    pub fn get_wipe_tower_cone_base(width: f64, height: f64, depth: f64, angle_deg: f64) -> (f64, f64) {
        let r = deg2rad_d(angle_deg / 2.0).tan() * height;
        let fake_width = 0.66 * width;
        let diag = (fake_width / 2.0).hypot(depth / 2.0);
        let mut support_scale = 1.0;
        if r > diag {
            let w = fake_width;
            let sin = 0.5 * depth / diag;
            let tan = depth / w;
            let t = (r - diag) * sin;
            support_scale = (w / 2.0 + t / tan + t * tan) / (w / 2.0);
        }
        (r, support_scale)
    }

    /// `WipeTower2::extract_wipe_volumes(config)`: `wipe_volumes[from][to]`.
    pub fn extract_wipe_volumes(config: &PrintConfig) -> Vec<Vec<f32>> {
        // Get the wiping matrix to get the number of extruders and convert
        // vector<double> to vector<float>.
        let mut wiping_matrix: Vec<f32> = config.flush_volumes_matrix().iter().map(|v| *v as f32).collect();
        let scale: f64 = get_at(config.flush_multiplier(), 0);

        // The values shall only be used when SEMM is enabled. The purging for
        // other printers is determined by filament_minimal_purge_on_wipe_tower.
        if !config.purge_in_prime_tower() || !config.single_extruder_multi_material() {
            wiping_matrix.iter_mut().for_each(|v| *v = 0.0);
        }

        // Extract purging volumes for each extruder pair.
        let mut wipe_volumes: Vec<Vec<f32>> = Vec::new();
        let number_of_extruders = ((wiping_matrix.len() as f64).sqrt() + EPSILON) as u32 as usize;
        for i in 0..number_of_extruders {
            wipe_volumes.push(wiping_matrix[i * number_of_extruders..(i + 1) * number_of_extruders].to_vec());
        }

        // Also include filament_minimal_purge_on_wipe_tower (for the preview).
        let min_purge = config.filament_minimal_purge_on_wipe_tower();
        for row in wipe_volumes.iter_mut() {
            for (j, v) in row.iter_mut().enumerate() {
                // `std::max<float>(float * double, double)`.
                let scaled = (*v as f64 * scale) as f32;
                *v = scaled.max(get_at(min_purge, j) as f32);
            }
        }

        wipe_volumes
    }

    /// `WipeTower2(config, default_region_config, plate_idx, plate_origin,
    /// wiping_matrix, initial_tool)`.
    pub fn new(
        config: &PrintConfig,
        default_region_config: &PrintRegionConfig,
        plate_idx: usize,
        _plate_origin: Vec3d,
        wiping_matrix: Vec<Vec<f32>>,
        initial_tool: usize,
    ) -> Self {
        let mut wt = Self {
            semm: config.single_extruder_multi_material(),
            enable_filament_ramming: config.enable_filament_ramming(),
            is_mk4mmu3: false,
            wipe_tower_pos: Vec2f::new(
                get_at(config.wipe_tower_x(), plate_idx) as f32,
                get_at(config.wipe_tower_y(), plate_idx) as f32,
            ),
            wipe_tower_width: config.prime_tower_width() as f32,
            wipe_tower_depth: 0.0,
            wipe_tower_height: 0.0,
            wipe_tower_cone_angle: config.wipe_tower_cone_angle() as f32,
            wipe_tower_brim_width: config.prime_tower_brim_width() as f32,
            wipe_tower_brim_width_real: 0.0,
            wipe_tower_rotation_angle: config.wipe_tower_rotation_angle() as f32,
            internal_rotation: 0.0,
            y_shift: 0.0,
            z_pos: 0.0,
            layer_height: 0.0,
            max_color_changes: 0,
            old_temperature: -1,
            travel_speed: config.travel_speed() as f32,
            infill_speed: default_region_config.sparse_infill_speed() as f32,
            wipe_tower_max_purge_speed: config.wipe_tower_max_purge_speed() as f32,
            perimeter_speed: default_region_config.inner_wall_speed() as f32,
            first_layer_speed: 0.0,
            first_layer_idx: usize::MAX,
            wall_type: config.wipe_tower_wall_type() as i32,
            used_fillet: config.wipe_tower_fillet_wall(),
            rib_width: config.wipe_tower_rib_width() as f32,
            extra_rib_length: config.wipe_tower_extra_rib_length() as f32,
            rib_length: 0.0,
            enable_arc_fitting: config.enable_arc_fitting(),
            cooling_tube_retraction: 0.0,
            cooling_tube_length: 0.0,
            parking_pos_retraction: 0.0,
            extra_loading_move: 0.0,
            bridging: config.wipe_tower_bridging() as f32,
            no_sparse_layers: config.wipe_tower_no_sparse_layers(),
            set_extruder_trimpot: false,
            adhesion: true,
            gcode_flavor: config.gcode_flavor(),
            bed_shape: BedShape::Rectangular,
            bed_width: 0.0,
            bed_bottom_left: Vec2f::default(),
            perimeter_width: 0.4 * WIDTH_TO_NOZZLE_RATIO,
            extrusion_flow: 0.038,
            filpar: Vec::new(),
            num_layer_changes: 0,
            num_tool_changes: 0,
            current_shape: WipeShape::Normal,
            current_tool: initial_tool,
            wipe_volumes: wiping_matrix,
            depth_traversed: 0.0,
            current_layer_finished: false,
            left_to_right: true,
            extra_flow: (config.wipe_tower_extra_flow() / 100.0) as f32,
            extra_spacing_wipe: (config.wipe_tower_extra_spacing() / 100.0 * config.wipe_tower_extra_flow()
                / 100.0) as f32,
            extra_spacing_ramming: (config.wipe_tower_extra_spacing() / 100.0) as f32,
            plan: Vec::new(),
            layer_info: 0,
            current_height: 0.0,
            used_filament_length: Vec::new(),
            used_filament_length_until_layer: Vec::new(),
        };

        // Read the absolute value of the first layer speed; if given as a
        // percentage, the following default is taken over.
        let default_speed = 60.0f32;
        wt.first_layer_speed = config.initial_layer_speed() as f32;
        if wt.first_layer_speed == 0.0 {
            // Just to make sure autospeed doesn't break it.
            wt.first_layer_speed = default_speed / 2.0;
        }

        // Autospeed may be used...
        if wt.infill_speed == 0.0 {
            wt.infill_speed = 80.0;
        }
        if wt.perimeter_speed == 0.0 {
            wt.perimeter_speed = 80.0;
        }

        // If this is a single extruder MM printer, we will use all the SE-specific
        // config values. Otherwise, the defaults will be used to turn off the SE
        // stuff.
        if wt.semm {
            wt.cooling_tube_retraction = config.cooling_tube_retraction() as f32;
            wt.cooling_tube_length = config.cooling_tube_length() as f32;
            wt.parking_pos_retraction = config.parking_pos_retraction() as f32;
            wt.extra_loading_move = config.extra_loading_move() as f32;
            wt.set_extruder_trimpot = config.high_current_on_filament_swap();
        }

        // `boost::icontains`.
        let notes = config.printer_notes().to_ascii_lowercase();
        wt.is_mk4mmu3 = notes.contains("printer_model_mk4") && notes.contains("mmu");

        // Where the priming lines should be: a very naive test that does not
        // detect parallelograms etc.
        let bed_points = config.printable_area();
        let bb = BoundingBoxf::from_points(bed_points);
        wt.bed_width = bb.size().x as f32;
        wt.bed_shape = if bed_points.len() == 4 {
            BedShape::Rectangular
        } else {
            BedShape::Circular
        };

        if wt.bed_shape == BedShape::Circular {
            // This may still be a custom bed: check that the points are roughly on
            // a circle.
            let r2 = (wt.bed_width as f64 / 2.0).powf(2.0);
            let lim2 = (wt.bed_width as f64 / 10.0).powf(2.0);
            let center = bb.center();
            for pt in bed_points {
                if ((pt.x - center.x).powf(2.0) + (pt.y - center.y).powf(2.0) - r2).abs() > lim2 {
                    wt.bed_shape = BedShape::Custom;
                    break;
                }
            }
        }

        wt.bed_bottom_left = if wt.bed_shape == BedShape::Rectangular {
            Vec2f::new(bed_points[0].x as f32, bed_points[0].y as f32)
        } else {
            Vec2f::new(0.0, 0.0)
        };
        wt
    }

    /// `set_extruder(idx, config)`: the extruder and material properties.
    pub fn set_extruder(&mut self, idx: usize, config: &PrintConfig) {
        self.filpar.push(FilamentParameters::default());
        debug_assert_eq!(self.filpar.len() - 1, idx);

        self.filpar[idx].material = get_at_str(config.filament_type(), idx);
        self.filpar[idx].is_soluble = get_at(config.filament_soluble(), idx) != 0;
        self.filpar[idx].temperature = get_at(config.nozzle_temperature(), idx);
        self.filpar[idx].first_layer_temperature = get_at(config.nozzle_temperature_initial_layer(), idx);
        self.filpar[idx].filament_minimal_purge_on_wipe_tower =
            get_at(config.filament_minimal_purge_on_wipe_tower(), idx) as f32;

        // If this is a single extruder MM printer, we will use all the SE-specific
        // config values. Otherwise, the defaults will be used to turn off the SE
        // stuff.
        if self.semm {
            let fp = &mut self.filpar[idx];
            fp.loading_speed = get_at(config.filament_loading_speed(), idx) as f32;
            fp.loading_speed_start = get_at(config.filament_loading_speed_start(), idx) as f32;
            fp.unloading_speed = get_at(config.filament_unloading_speed(), idx) as f32;
            fp.unloading_speed_start = get_at(config.filament_unloading_speed_start(), idx) as f32;
            fp.delay = get_at(config.filament_toolchange_delay(), idx) as f32;
            fp.cooling_moves = get_at(config.filament_cooling_moves(), idx);
            fp.cooling_initial_speed = get_at(config.filament_cooling_initial_speed(), idx) as f32;
            fp.cooling_final_speed = get_at(config.filament_cooling_final_speed(), idx) as f32;
            fp.filament_stamping_loading_speed = get_at(config.filament_stamping_loading_speed(), idx) as f32;
            fp.filament_stamping_distance = get_at(config.filament_stamping_distance(), idx) as f32;
        }

        // `float((M_PI/4.f) * pow(diameter, 2))`: all extruders are assumed to
        // have the same filament diameter at this point.
        self.filpar[idx].filament_area =
            ((PI / 4.0) * get_at(config.filament_diameter(), idx).powi(2)) as f32;
        let nozzle_diameter = get_at(config.nozzle_diameter(), idx) as f32;
        // To be used in future with (non-single) multiextruder MM.
        self.filpar[idx].nozzle_diameter = nozzle_diameter;

        let max_vol_speed = get_at(config.filament_max_volumetric_speed(), idx) as f32;
        if max_vol_speed != 0.0 {
            self.filpar[idx].max_e_speed = max_vol_speed / self.filament_area();
        }

        // All extruders are now assumed to have the same diameter.
        self.perimeter_width = nozzle_diameter * WIDTH_TO_NOZZLE_RATIO;

        if self.semm {
            let params = get_at_str(config.filament_ramming_parameters(), idx);
            let fp = &mut self.filpar[idx];
            let mut stream = FloatStream::new(&params);
            // `stream >> ramming_line_width_multiplicator >> ramming_step_multiplicator;`
            stream.extract(&mut fp.ramming_line_width_multiplicator);
            stream.extract(&mut fp.ramming_step_multiplicator);
            fp.ramming_line_width_multiplicator /= 100.0;
            fp.ramming_step_multiplicator /= 100.0;
            let mut speed = 0.0f32;
            while stream.extract(&mut speed) {
                fp.ramming_speed.push(speed);
            }
            // ramming_speed now contains speeds to be used for every 0.25 s piece
            // of the ramming line.
        } else {
            // The same variables are used internally, with a different
            // correspondence to the configuration options.
            let vol = get_at(config.filament_multitool_ramming_volume(), idx) as f32;
            let flow = get_at(config.filament_multitool_ramming_flow(), idx) as f32;
            let fp = &mut self.filpar[idx];
            fp.multitool_ramming =
                get_at(config.filament_multitool_ramming(), idx) != 0 && vol > 0.0 && flow > 0.0;
            fp.ramming_line_width_multiplicator = 2.0;
            fp.ramming_step_multiplicator = 1.0;

            // The ramming speed vector holds just one value (flow); the time is
            // calculated and saved separately.
            fp.ramming_speed.push(flow);
            fp.multitool_ramming_time = if flow > 0.0 { vol / flow } else { 0.0 };
        }

        // Make sure the vector is big enough so we don't have to check later.
        let new_len = self.used_filament_length.len().max(idx + 1);
        self.used_filament_length.resize(new_len, 0.0);

        self.filpar[idx].retract_length = get_at(config.retraction_length(), idx) as f32;
        self.filpar[idx].retract_speed = get_at(config.retraction_speed(), idx) as f32;
    }

    /// `filament_area()`: all extruders are assumed to have the same filament
    /// diameter.
    fn filament_area(&self) -> f32 {
        self.filpar.first().map(|f| f.filament_area).unwrap_or(0.0)
    }

    /// `extrusion_flow(layer_height = -1)`: a negative height returns the
    /// current flow.
    fn extrusion_flow(&self, layer_height: f32) -> f32 {
        if layer_height < 0.0 {
            return self.extrusion_flow;
        }
        layer_height * (self.perimeter_width - layer_height * (1.0 - PI as f32 / 4.0)) / self.filament_area()
    }

    /// `get_depth()`.
    pub fn get_depth(&self) -> f32 {
        self.wipe_tower_depth
    }
    /// `get_brim_width()`.
    pub fn get_brim_width(&self) -> f32 {
        self.wipe_tower_brim_width_real
    }
    /// `get_wipe_tower_height()`.
    pub fn get_wipe_tower_height(&self) -> f32 {
        self.wipe_tower_height
    }
    /// `position()`: the wipe tower position (left front corner, mm).
    pub fn position(&self) -> Vec2f {
        self.wipe_tower_pos
    }
    /// `width()`.
    pub fn width(&self) -> f32 {
        self.wipe_tower_width
    }
    /// `finished()`: no more tool changes or wipe tower prints.
    pub fn finished(&self) -> bool {
        self.max_color_changes == 0
    }
    /// `layer_finished()`: is the current layer finished?
    pub fn layer_finished(&self) -> bool {
        self.current_layer_finished
    }
    /// `get_used_filament()`.
    pub fn get_used_filament(&self) -> Vec<f32> {
        self.used_filament_length.clone()
    }
    /// `get_used_filament_until_layer()`.
    pub fn get_used_filament_until_layer(&self) -> Vec<(f32, Vec<f32>)> {
        self.used_filament_length_until_layer.clone()
    }
    /// `get_number_of_toolchanges()`.
    pub fn get_number_of_toolchanges(&self) -> i32 {
        self.num_tool_changes as i32
    }
    /// The planned layers, for tests and diagnostics.
    pub fn plan(&self) -> &[WipeTowerInfo] {
        &self.plan
    }

    /// `is_first_layer()`.
    fn is_first_layer(&self) -> bool {
        self.layer_info == self.first_layer_idx
    }

    /// `set_layer(print_z, layer_height, max_tool_changes, is_first_layer
    /// (obsolete), is_last_layer)`: switch to the next layer.
    pub fn set_layer(
        &mut self,
        print_z: f32,
        layer_height: f32,
        _max_tool_changes: usize,
        _is_first_layer: bool,
        _is_last_layer: bool,
    ) {
        self.z_pos = print_z;
        self.layer_height = layer_height;
        self.depth_traversed = 0.0;
        self.current_layer_finished = false;

        // Advance the layer_info iterator, making sure we got it right.
        while !self.plan.is_empty()
            && self.layer_info < self.plan.len()
            && self.plan[self.layer_info].z < print_z - WT_EPSILON
            && self.layer_info + 1 != self.plan.len()
        {
            self.layer_info += 1;
        }

        self.current_shape = WipeShape::Normal;
        if self.is_first_layer() {
            self.num_layer_changes = 0;
            self.num_tool_changes = 0;
        } else {
            self.num_layer_changes += 1;
        }

        // Extrusion flow from the desired line width, nozzle diameter, filament
        // diameter and layer height.
        self.extrusion_flow = self.extrusion_flow(layer_height);
    }

    /// `construct_tcr(writer, priming, old_tool, is_finish)`.
    fn construct_tcr(
        &self,
        writer: WipeTowerWriter2,
        priming: bool,
        old_tool: usize,
        is_finish: bool,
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
            // Upstream at v2.3.2 leaves `tool_change_start_pos` uninitialised
            // here, and `post_process_wipe_tower_moves` reads it after
            // `[change_filament_gcode]`. v2.3.2 (the oracle build) initialises it
            // to `start_pos` ("ORCA: Always initialize the tool_change_start_pos
            // with a valid position"); that is the only defined behaviour, and
            // it is what the oracle's G-code shows.
            tool_change_start_pos: start_pos,
            ..Default::default()
        }
    }

    /// A fresh writer with the tower's filament parameters.
    fn new_writer(&self) -> WipeTowerWriter2 {
        WipeTowerWriter2::new(
            self.layer_height,
            self.perimeter_width,
            self.gcode_flavor,
            &self.filpar,
            self.enable_arc_fitting,
        )
    }
}

// ---------------------------------------------------------------------------
// Generator (WipeTower2.cpp:1374-2532)
// ---------------------------------------------------------------------------

/// The anonymous `enum Type` of `generate_support_cone_wall`: how a boundary
/// point of the stabilization cone is annotated.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ConeType {
    Arc,
    Corner,
    ArcStart,
    ArcEnd,
}

impl WipeTower2 {
    /// `prime(first_layer_height, tools, last_wipe_inside_wipe_tower)`: G-code to
    /// prime the nozzles at the front edge of the print bed, one result per
    /// tool. The last tool is not unloaded but wiped until it is pure.
    pub fn prime(
        &mut self,
        initial_layer_print_height: f32,
        tools: &[u32],
        _last_wipe_inside_wipe_tower: bool,
    ) -> Vec<ToolChangeResult> {
        self.set_layer(
            initial_layer_print_height,
            initial_layer_print_height,
            tools.len(),
            true,
            false,
        );
        let Some(&first_tool) = tools.first() else {
            // Upstream dereferences `tools.front()` of an empty vector.
            return Vec::new();
        };
        self.current_tool = first_tool as usize;

        // `std::min(0.9f * m_bed_width / tools.size(), 60.f)`.
        let prime_section_width = std_min(0.9f32 * self.bed_width / tools.len() as f32, 60.0);
        let mut cleaning_box = BoxCoordinates::from_pos(
            Vec2f::new(0.02 * self.bed_width, 0.01 + self.perimeter_width / 2.0),
            prime_section_width,
            100.0,
        );
        if self.bed_shape == BedShape::Circular {
            cleaning_box = BoxCoordinates::from_pos(Vec2f::new(0.0, 0.0), prime_section_width, 100.0);
            let total_width_half = tools.len() as f32 * prime_section_width / 2.0;
            // `std::pow(float, float)` is `powf`.
            let dy = std_max(
                0.0,
                (self.bed_width / 2.0).powf(2.0) - (1.05f32 * total_width_half).powf(2.0),
            )
            .sqrt();
            cleaning_box.translate(Vec2f::new(-total_width_half, -dy));
        } else {
            cleaning_box.translate(self.bed_bottom_left);
        }

        let mut results: Vec<ToolChangeResult> = Vec::new();

        // Iterate over all priming tool changes and push the respective results.
        for idx_tool in 0..tools.len() {
            let old_tool = self.current_tool;

            let mut writer = self.new_writer();
            writer
                .set_extrusion_flow(self.extrusion_flow)
                .set_z(self.z_pos)
                .set_initial_tool(self.current_tool);

            if idx_tool == 0 {
                // This is the first tool change: initiate priming.
                writer
                    .append(";--------------------\n; CP PRIMING START\n")
                    .append(";--------------------\n")
                    .speed_override_backup()
                    .speed_override(100)
                    // Always move to the starting position.
                    .set_initial_position(Vec2f::new(0.0, 0.0), 0.0, 0.0, 0.0)
                    .travel_to(cleaning_box.ld, 7200.0);
                if self.set_extruder_trimpot {
                    // Increase the extruder driver current to allow fast ramming.
                    writer.set_extruder_trimpot(750);
                }
            } else {
                let end_pos = results.last().map(|r| r.end_pos).unwrap_or_default();
                writer.set_initial_position(end_pos, 0.0, 0.0, 0.0);
            }

            let tool = tools[idx_tool] as usize;
            self.left_to_right = true;
            // Select the tool, set a speed override for soluble and flex materials.
            let material = self.filpar[tool].material.clone();
            self.toolchange_change(&mut writer, tool, &material);
            // Prime the tool.
            self.toolchange_load(&mut writer, &cleaning_box);
            if idx_tool + 1 == tools.len() {
                // The last tool should not be unloaded, but it should be wiped
                // enough to become of a pure color. `tools[idx_tool-1]` is out of
                // bounds upstream when only one tool is primed.
                let wipe_volume = if idx_tool == 0 {
                    0.0
                } else {
                    self.wipe_volumes
                        .get(tools[idx_tool - 1] as usize)
                        .and_then(|row| row.get(tool))
                        .copied()
                        .unwrap_or(0.0)
                };
                self.toolchange_wipe(&mut writer, &cleaning_box, wipe_volume);
            } else {
                // Ram the hot material out of the melt zone, retract the filament
                // into the cooling tubes and let it cool.
                self.toolchange_wipe(&mut writer, &cleaning_box, 20.0);
                let mut bx = cleaning_box;
                bx.translate(Vec2f::new(
                    0.0,
                    writer.y() - cleaning_box.ld.y + self.perimeter_width,
                ));
                let cur = self.current_tool;
                let current_material = self.filpar[cur].material.clone();
                let old_temperature = self.filpar[cur].first_layer_temperature;
                let new_temperature = self.filpar[tools[idx_tool + 1] as usize].first_layer_temperature;
                self.toolchange_unload(
                    &mut writer,
                    &bx,
                    &current_material,
                    old_temperature,
                    new_temperature,
                );
                cleaning_box.translate(Vec2f::new(prime_section_width, 0.0));
                writer.travel_to(cleaning_box.ld, 7200.0);
            }
            self.num_tool_changes += 1;

            // Ask our writer about how much material was consumed.
            if self.current_tool < self.used_filament_length.len() {
                let used = writer.get_and_reset_used_filament_length();
                self.used_filament_length[self.current_tool] += used;
            }

            // This is the last priming tool change: finish priming.
            if idx_tool + 1 == tools.len() {
                // Reset the extruder current to a normal value.
                if self.set_extruder_trimpot {
                    writer.set_extruder_trimpot(550);
                }
                writer
                    .speed_override_restore()
                    .feedrate(self.travel_speed * 60.0)
                    .flush_planner_queue()
                    .reset_extruder()
                    .append("; CP PRIMING END\n;------------------\n\n\n");
            }

            results.push(self.construct_tcr(writer, true, old_tool, true));
        }

        // If the priming is turned off in config, the temperature changing commands
        // will not actually appear in the output G-code: do not remember them.
        self.old_temperature = -1;

        results
    }

    /// `tool_change(new_tool)`: G-code for a tool change and the final print
    /// head position. `None` is upstream's `(unsigned int)(-1)`: unload only
    /// (the final purge Print requests after `generate`).
    pub fn tool_change(&mut self, tool: Option<usize>) -> ToolChangeResult {
        let old_tool = self.current_tool;

        let mut wipe_area = 0.0f32;
        let mut wipe_volume = 0.0f32;

        // Find this tool change's info. Otherwise we are going to unload only, and
        // the layer iterator would be invalid.
        if let Some(t) = tool {
            if let Some(li) = self.plan.get(self.layer_info) {
                for b in &li.tool_changes {
                    if b.new_tool == t {
                        wipe_volume = b.wipe_volume;
                        wipe_area = b.required_depth;
                        break;
                    }
                }
            }
        }

        let pw = self.perimeter_width;
        let cleaning_box = BoxCoordinates::from_pos(
            Vec2f::new(pw / 2.0, pw / 2.0),
            self.wipe_tower_width - pw,
            if tool.is_some() {
                wipe_area + self.depth_traversed - 0.5 * pw
            } else {
                self.wipe_tower_depth - pw
            },
        );

        // `m_y_shift + (tool != -1 && m_current_shape == SHAPE_REVERSED ?
        // depth - toolchanges_depth : 0)`.
        let y_shift_extra = match (tool, self.plan.get(self.layer_info)) {
            (Some(_), Some(li)) if self.current_shape == WipeShape::Reversed => {
                li.depth - li.toolchanges_depth()
            }
            _ => 0.0,
        };
        let mut writer = self.new_writer();
        writer
            .set_extrusion_flow(self.extrusion_flow)
            .set_z(self.z_pos)
            .set_initial_tool(self.current_tool)
            .set_y_shift(self.y_shift + y_shift_extra)
            .append(";--------------------\n; CP TOOLCHANGE START\n");

        if let Some(t) = tool {
            // The number is zero-based.
            writer.comment_with_value(" toolchange #", self.num_tool_changes.wrapping_add(1) as i32);
            let from = if self.current_tool < self.filpar.len() {
                self.filpar[self.current_tool].material.clone()
            } else {
                "(NONE)".to_string()
            };
            writer
                .append(&format!("; material : {} -> {}\n", from, self.filpar[t].material))
                .append(";--------------------\n");
            writer.append(&format!(";{}\n", tag(ETags::WipeTowerStart)));
        }

        writer.speed_override_backup();
        writer.speed_override(100);

        let initial_position = cleaning_box.ld + Vec2f::new(0.0, self.depth_traversed);
        writer.set_initial_position(
            initial_position,
            self.wipe_tower_width,
            self.wipe_tower_depth,
            self.internal_rotation,
        );

        // Increase the extruder driver current to allow fast ramming.
        if self.set_extruder_trimpot {
            writer.set_extruder_trimpot(750);
        }

        // Ram the hot material out of the melt zone, retract the filament into the
        // cooling tubes and let it cool.
        let cur = self.current_tool;
        if let Some(t) = tool {
            // This is not the last change.
            let first = self.is_first_layer();
            let new_tool_temp = if first {
                self.filpar[t].first_layer_temperature
            } else {
                self.filpar[t].temperature
            };
            let current_material = self.filpar[cur].material.clone();
            let old_temp = if first {
                self.filpar[cur].first_layer_temperature
            } else {
                self.filpar[cur].temperature
            };
            self.toolchange_unload(
                &mut writer,
                &cleaning_box,
                &current_material,
                old_temp,
                new_tool_temp,
            );
            // Change the tool, set a speed override for soluble and flex materials.
            let new_material = self.filpar[t].material.clone();
            self.toolchange_change(&mut writer, t, &new_material);
            self.toolchange_load(&mut writer, &cleaning_box);
            // Cooling and loading were done a bit down the road.
            let (x, y) = (writer.x(), writer.y() - self.perimeter_width);
            writer.travel(x, y, 0.0);
            // Wipe the newly loaded filament until the end of the assigned wipe area.
            self.toolchange_wipe(&mut writer, &cleaning_box, wipe_volume);
            writer.append(&format!(";{}\n", tag(ETags::WipeTowerEnd)));
            self.num_tool_changes += 1;
        } else {
            let current_material = self.filpar[cur].material.clone();
            let temp = self.filpar[cur].temperature;
            self.toolchange_unload(&mut writer, &cleaning_box, &current_material, temp, temp);
        }

        self.depth_traversed += wipe_area;

        if self.set_extruder_trimpot {
            // Reset the extruder current to a normal value.
            writer.set_extruder_trimpot(550);
        }
        writer.speed_override_restore();
        writer
            .feedrate(self.travel_speed * 60.0)
            .flush_planner_queue()
            .reset_extruder()
            .append("; CP TOOLCHANGE END\n;------------------\n\n\n");

        // Ask our writer about how much material was consumed.
        if self.current_tool < self.used_filament_length.len() {
            let used = writer.get_and_reset_used_filament_length();
            self.used_filament_length[self.current_tool] += used;
        }

        self.construct_tcr(writer, false, old_tool, false)
    }

    /// `toolchange_Unload(writer, cleaning_box, current_material, old_temperature,
    /// new_temperature)`: ram the hot material out of the melt zone, retract the
    /// filament into the cooling tubes and let it cool.
    fn toolchange_unload(
        &mut self,
        writer: &mut WipeTowerWriter2,
        cleaning_box: &BoxCoordinates,
        _current_material: &str,
        old_temperature: i32,
        new_temperature: i32,
    ) {
        let pw = self.perimeter_width;
        let xl = cleaning_box.ld.x + 1.0 * pw;
        let xr = cleaning_box.rd.x - 1.0 * pw;

        let fp = self.filpar[self.current_tool].clone();
        // Desired ramming line thickness.
        let line_width = pw * fp.ramming_line_width_multiplicator;
        // Spacing between lines in mm.
        let y_step = line_width * fp.ramming_step_multiplicator * self.extra_spacing_ramming;

        let ramming_start_pos = Vec2f::new(xl, cleaning_box.ld.y + self.depth_traversed + y_step / 2.0);

        writer
            .append("; CP TOOLCHANGE UNLOAD\n")
            .change_analyzer_line_width(line_width);

        // Iterates through ramming_speed.
        let mut i = 0usize;
        // Current direction of ramming.
        self.left_to_right = true;
        // Distance to the next turnaround.
        let mut remaining = xr - xl;
        // E move done from each segment.
        let mut e_done = 0.0f32;

        // Orca: ram when SEMM and ramming is enabled, or on a multi tool head when
        // ramming is enabled for the tool.
        let do_ramming = (self.semm && self.enable_filament_ramming) || fp.multitool_ramming;
        let cold_ramming = self.is_mk4mmu3;

        if do_ramming {
            // Move to the starting position.
            writer.travel_to(ramming_start_pos, 0.0);
            if !self.is_mk4mmu3 {
                writer.disable_linear_advance();
            }
            if cold_ramming {
                writer.set_extruder_temp(old_temperature - 20, false);
            }
        } else {
            writer.set_position(ramming_start_pos);
        }

        // If the ending point of the ram would end up in mid air, align it with the
        // end of the wipe tower.
        let li = self.layer_info;
        if do_ramming && li > 0 && li < self.plan.len() && (li - 1 != 0 || !self.adhesion) {
            // The y of the center of the previous sparse infill border.
            let mut sparse_beginning_y = 0.0f32;
            if self.current_shape == WipeShape::Reversed {
                sparse_beginning_y += (self.plan[li - 1].depth - self.plan[li - 1].toolchanges_depth())
                    - (self.plan[li].depth - self.plan[li].toolchanges_depth());
            } else {
                sparse_beginning_y += self.plan[li - 1].toolchanges_depth() + pw;
            }

            let mut sum_of_depths = 0.0f32;
            // Find this tool change.
            for k in 0..self.plan[li].tool_changes.len() {
                let tch = self.plan[li].tool_changes[k];
                if tch.old_tool == self.current_tool {
                    sum_of_depths += tch.ramming_depth;
                    let mut ramming_end_y = sum_of_depths;
                    // Center of the final ramming line.
                    ramming_end_y -= (y_step / self.extra_spacing_ramming - pw) / 2.0;

                    if (self.current_shape == WipeShape::Reversed
                        && ramming_end_y < sparse_beginning_y - 0.5 * pw)
                        || (self.current_shape == WipeShape::Normal
                            && ramming_end_y > sparse_beginning_y + 0.5 * pw)
                    {
                        let y = writer.y();
                        writer.extrude(xl + tch.first_wipe_line - 1.0 * pw, y, 0.0);
                        remaining -= tch.first_wipe_line - 1.0 * pw;
                    }
                    break;
                }
                sum_of_depths += tch.required_depth;
            }
        }

        if self.is_mk4mmu3 {
            writer.switch_filament_monitoring(false);
            writer.wait(1.5);
        }

        // Now the ramming itself.
        while do_ramming && i < fp.ramming_speed.len() {
            // The time step differs for SEMM ramming and MM ramming (see
            // `set_extruder`).
            let time_step = if self.semm {
                0.25f32
            } else {
                fp.multitool_ramming_time
            };

            let x = volume_to_length(fp.ramming_speed[i] * time_step, line_width, self.layer_height);
            // Transform volume per second to an E move.
            let e = fp.ramming_speed[i] * time_step / self.filament_area();
            // Distance to travel for either the next time_step, or to the next
            // turnaround.
            let dist = std_min(x - e_done, remaining);
            let actual_time = dist / x * time_step;
            let wx = writer.x();
            writer.ram(
                wx,
                wx + (if self.left_to_right { 1.0 } else { -1.0 }) * dist,
                0.0,
                0.0,
                e * (dist / x),
                dist / (actual_time / 60.0),
            );
            remaining -= dist;

            if remaining < WT_EPSILON {
                // We reached a turning point.
                let (tx, ty) = (writer.x(), writer.y() + y_step);
                writer.travel(tx, ty, 7200.0);
                self.left_to_right = !self.left_to_right;
                remaining = xr - xl;
            }
            // Subtract what was actually done.
            e_done += dist;
            if e_done > x - WT_EPSILON {
                // Current segment finished.
                i += 1;
                e_done = 0.0;
            }
        }
        let end_of_ramming = Vec2f::new(writer.x(), writer.y());
        // So the next lines are not affected by ramming_line_width_multiplier.
        writer.change_analyzer_line_width(pw);

        // Retraction.
        if self.enable_filament_ramming {
            writer.append("; Ramming start\n");
        }

        // Upstream initialises `old_x` and `turning_point` here; both are
        // overwritten before they are read, in the cooling block below.
        if self.enable_filament_ramming
            && self.semm
            && (self.cooling_tube_retraction != 0.0 || self.cooling_tube_length != 0.0)
        {
            writer.append("; Retract(unload)\n");
            // The 15 mm is reserved for the first part after ramming.
            let total_retraction_distance =
                self.cooling_tube_retraction + self.cooling_tube_length / 2.0 - 15.0;
            writer
                .suppress_preview()
                // Feedrate 5000 mm/min = 83 mm/s.
                .retract(15.0, fp.unloading_speed_start * 60.0)
                .retract(0.70 * total_retraction_distance, 1.0 * fp.unloading_speed * 60.0)
                .retract(0.20 * total_retraction_distance, 0.5 * fp.unloading_speed * 60.0)
                .retract(0.10 * total_retraction_distance, 0.3 * fp.unloading_speed * 60.0)
                .resume_preview();
        }

        let number_of_cooling_moves = fp.cooling_moves;
        let cooling_will_happen = self.enable_filament_ramming
            && self.semm
            && number_of_cooling_moves > 0
            && self.cooling_tube_length != 0.0;
        let mut change_temp_later = false;

        // The wipe tower should only change temperature with single extruder MM.
        // Otherwise all temperatures are already set, and the temperature could be
        // changed for the wrong extruder.
        if self.semm
            && new_temperature != 0
            && (new_temperature != self.old_temperature || self.is_first_layer() || cold_ramming)
        {
            // Set the extruder temperature, but don't wait. If the required
            // temperature is the same as last time, don't emit the M104 again;
            // always change temperatures on the first layer.
            if cold_ramming && cooling_will_happen {
                change_temp_later = true;
            } else {
                writer.set_extruder_temp(new_temperature, false);
            }
            self.old_temperature = new_temperature;
        }

        // Cooling.
        if cooling_will_happen {
            writer.append("; Cooling\n");
            let initial_speed = fp.cooling_initial_speed;
            let final_speed = fp.cooling_final_speed;

            let speed_inc = (final_speed - initial_speed) / (2.0 * number_of_cooling_moves as f32 - 1.0);

            if self.is_mk4mmu3 {
                writer.disable_linear_advance();
            }

            let (tx, ty) = (writer.x(), writer.y() + y_step);
            writer.suppress_preview().travel(tx, ty, 0.0);
            let old_x = writer.x();
            let turning_point = if xr - old_x > old_x - xl { xr } else { xl };
            let stamping_dist_e = fp.filament_stamping_distance + self.cooling_tube_length / 2.0;

            for ci in 0..number_of_cooling_moves {
                // Stamping: happens after every cooling move except for the last one.
                if ci > 0 && fp.filament_stamping_distance != 0.0 {
                    // The stamping turning point shall be no farther than 20 mm from
                    // the current nozzle position.
                    let stamping_turning_point = std_clamp(
                        old_x + 20.0 * (if turning_point - old_x > 0.0 { 1.0 } else { -1.0 }),
                        xl,
                        xr,
                    );

                    // Only the last 5 mm are done with the fast x travel, to spread
                    // possible blobs along the whole wipe tower.
                    if stamping_dist_e > 5.0 {
                        let cent = writer.x();
                        writer.load_move_x_advanced(
                            stamping_turning_point,
                            stamping_dist_e - 5.0,
                            fp.filament_stamping_loading_speed,
                            200.0,
                        );
                        writer.load_move_x_advanced(
                            cent,
                            5.0,
                            fp.filament_stamping_loading_speed,
                            self.travel_speed,
                        );
                        let y = writer.y();
                        writer.travel(cent, y, 0.0);
                    } else {
                        writer.load_move_x_advanced_there_and_back(
                            stamping_turning_point,
                            stamping_dist_e,
                            fp.filament_stamping_loading_speed,
                            self.travel_speed,
                        );
                    }

                    // Retract while the print head is stationary, so a blob is not
                    // dragged along.
                    writer.retract(stamping_dist_e, fp.unloading_speed * 60.0);
                }

                if ci == number_of_cooling_moves - 1 && change_temp_later {
                    // With cold ramming, change the temperature before the last
                    // cooling move.
                    writer.set_extruder_temp(new_temperature, false);
                }

                let mut speed = initial_speed + speed_inc * 2.0 * ci as f32;
                writer.load_move_x_advanced(turning_point, self.cooling_tube_length, speed, 50.0);
                speed += speed_inc;
                writer.load_move_x_advanced(old_x, -self.cooling_tube_length, speed, 50.0);
            }
        }

        if self.enable_filament_ramming && self.semm {
            writer.append("; Cooling park\n");
            // Wait if necessary.
            writer.wait(fp.delay);
            // We should be at the beginning of the cooling tube again: move to the
            // parking position.
            let e =
                -self.cooling_tube_length / 2.0 + self.parking_pos_retraction - self.cooling_tube_retraction;
            if e != 0.0 {
                writer.retract(e, 2000.0);
            }
        }

        if self.enable_filament_ramming {
            writer.append("; Ramming end\n");
        }

        // Align ramming and future wiping extrusions, so the future y-steps can be
        // uniform from the start. The perimeter width is later subtracted; it is
        // there to not load while moving over just extruded material.
        let pos = Vec2f::new(
            end_of_ramming.x,
            end_of_ramming.y + (y_step / self.extra_spacing_ramming - pw) / 2.0 + pw,
        );
        if do_ramming {
            writer.travel_to(pos, 2400.0);
        } else {
            writer.set_position(pos);
        }

        writer.resume_preview().flush_planner_queue();
    }

    /// `toolchange_Change(writer, new_tool, new_material)`: change the tool. The
    /// custom G-code goes in as the `[change_filament_gcode]` placeholder, which
    /// the exporter substitutes later.
    fn toolchange_change(&mut self, writer: &mut WipeTowerWriter2, new_tool: usize, _new_material: &str) {
        // Ask the writer about how much of the old filament we consumed.
        if self.current_tool < self.used_filament_length.len() {
            let used = writer.get_and_reset_used_filament_length();
            self.used_filament_length[self.current_tool] += used;
        }

        // This is where we want to place the custom gcodes; placeholders are
        // substituted by the actual gcodes when the G-code is generated.
        writer.append("[change_filament_gcode]\n");

        if self.is_mk4mmu3 {
            writer.switch_filament_monitoring(true);
        }

        // Travel to where we assume we are. Custom tool change G-code could have
        // left the extruder somewhere; tell the postprocessor we absolutely want
        // this move. `float_to_string_decimal_point(x)` without a precision is
        // `to_chars(general, 6)`, i.e. `%g`.
        let current_pos = writer.pos_rotated();
        writer.feedrate(self.travel_speed * 60.0).append(&format!(
            "G1 X{} Y{}{}\n",
            format_double(current_pos.x as f64),
            format_double(current_pos.y as f64),
            Self::never_skip_tag()
        ));

        writer.append("[deretraction_from_wipe_tower_generator]");

        // The Tn command is inserted later, only if the user does not provide a
        // custom tool change G-code. This outputs nothing.
        writer.set_tool(new_tool);

        writer.flush_planner_queue();
        self.current_tool = new_tool;
    }

    /// `toolchange_Load(writer, cleaning_box)`: load the filament while moving
    /// left / right, so the excess material does not create a blob.
    fn toolchange_load(&mut self, writer: &mut WipeTowerWriter2, cleaning_box: &BoxCoordinates) {
        if self.semm
            && self.enable_filament_ramming
            && (self.parking_pos_retraction != 0.0 || self.extra_loading_move != 0.0)
        {
            let xl = cleaning_box.ld.x + self.perimeter_width * 0.75;
            let xr = cleaning_box.rd.x - self.perimeter_width * 0.75;
            // The nozzle is in place to do the first wiping moves; remember it.
            let oldx = writer.x();

            let turning_point = if oldx - xl < xr - oldx { xr } else { xl };
            let edist = self.parking_pos_retraction + self.extra_loading_move;

            let fp = &self.filpar[self.current_tool];
            writer
                .append("; CP TOOLCHANGE LOAD\n")
                .suppress_preview()
                .load(0.2 * edist, 60.0 * fp.loading_speed_start)
                // Fast phase.
                .load_move_x_advanced(turning_point, 0.7 * edist, fp.loading_speed, 50.0)
                // Super slow.
                .load_move_x_advanced(oldx, 0.1 * edist, 0.1 * fp.loading_speed, 50.0);
            // In case the last move was shortened to limit the x feedrate.
            let y = writer.y();
            writer.travel(oldx, y, 0.0).resume_preview();

            // Reset the extruder current to the normal value.
            if self.set_extruder_trimpot {
                writer.set_extruder_trimpot(550);
            }
        }
    }

    /// `toolchange_Wipe(writer, cleaning_box, wipe_volume)`: wipe the newly loaded
    /// filament until the end of the assigned wipe area.
    fn toolchange_wipe(
        &mut self,
        writer: &mut WipeTowerWriter2,
        cleaning_box: &BoxCoordinates,
        wipe_volume: f32,
    ) {
        let first = self.is_first_layer();
        let pw = self.perimeter_width;
        // Increase flow on the first layer, slow down print.
        writer
            .set_extrusion_flow(self.extrusion_flow * (if first { 1.18 } else { 1.0 }))
            .append("; CP TOOLCHANGE WIPE\n");
        let xl = cleaning_box.ld.x;
        let xr = cleaning_box.rd.x;

        writer.set_extrusion_flow(self.extrusion_flow * self.extra_flow);
        let line_width = pw * self.extra_flow;
        writer.change_analyzer_line_width(line_width);

        // x_to_wipe and traversed_x make sure it always wipes at least the ordered
        // volume, even if it means violating the box.
        let mut x_to_wipe = volume_to_length(wipe_volume, pw, self.layer_height) / self.extra_flow;
        // Don't use the extra spacing for the first layer, but do use the spacing
        // resulting from increased flow.
        let dy = (if first {
            self.extra_flow
        } else {
            self.extra_spacing_wipe
        }) * pw;

        // If sparse layers are excluded, one or fewer tool changes means it is
        // still the first layer, too: slow down.
        let target_speed = if first || (self.num_tool_changes <= 1 && self.no_sparse_layers) {
            self.first_layer_speed * 60.0
        } else {
            std_min(self.wipe_tower_max_purge_speed * 60.0, self.infill_speed * 60.0)
        };
        let mut wipe_speed = 0.33f32 * target_speed;

        // If there is less than 2.5 * line_width to the edge, advance straightaway
        // (there is likely a blob anyway).
        if (if self.left_to_right {
            xr - writer.x()
        } else {
            writer.x() - xl
        }) < 2.5 * line_width
        {
            let y = writer.y() + dy;
            writer.travel(
                if self.left_to_right {
                    xr - line_width
                } else {
                    xl + line_width
                },
                y,
                0.0,
            );
            self.left_to_right = !self.left_to_right;
        }

        // Now the wiping itself.
        let mut i: i32 = 0;
        loop {
            if i != 0 {
                if wipe_speed < 0.34 * target_speed {
                    wipe_speed = 0.375 * target_speed;
                } else if (wipe_speed as f64) < 0.377 * target_speed as f64 {
                    // A double comparison upstream (`0.377` has no `f` suffix).
                    wipe_speed = 0.458 * target_speed;
                } else if wipe_speed < 0.46 * target_speed {
                    wipe_speed = 0.875 * target_speed;
                } else {
                    wipe_speed = std_min(target_speed, wipe_speed + 50.0);
                }
            }

            let mut traversed_x = writer.x();
            let y = writer.y();
            if self.left_to_right {
                writer.extrude(
                    xr - (if i % 4 == 0 { 0.0 } else { 1.5 * line_width }),
                    y,
                    wipe_speed,
                );
            } else {
                writer.extrude(
                    xl + (if i % 4 == 1 { 0.0 } else { 1.5 * line_width }),
                    y,
                    wipe_speed,
                );
            }

            if writer.y() + EPSILON as f32 > cleaning_box.lu.y - 0.5 * line_width {
                // In case the next line would not fit.
                break;
            }

            traversed_x -= writer.x();
            x_to_wipe -= traversed_x.abs();
            if x_to_wipe < WT_EPSILON {
                let y = writer.y();
                writer.travel(
                    if self.left_to_right {
                        xl + 1.5 * line_width
                    } else {
                        xr - 1.5 * line_width
                    },
                    y,
                    7200.0,
                );
                break;
            }
            // Stepping to the next line.
            let sign = if i % 4 == 0 {
                -1.0
            } else if i % 4 == 1 {
                1.0
            } else {
                0.0
            };
            let (nx, ny) = (writer.x() + sign * 1.5 * line_width, writer.y() + dy);
            writer.extrude(nx, ny, 0.0);
            self.left_to_right = !self.left_to_right;
            i += 1;
        }

        // We may be going back to the model: wipe the nozzle. If this is followed
        // by finish_layer, this wipe path will be overwritten.
        let (x, y) = (writer.x(), writer.y());
        writer
            .add_wipe_point_xy(x, y)
            .add_wipe_point_xy(x, y - dy)
            .add_wipe_point_xy(
                if !self.left_to_right {
                    self.wipe_tower_width
                } else {
                    0.0
                },
                y - dy,
            );

        // `m_layer_info->tool_changes.back()` is undefined upstream on an empty
        // layer; that never happens because wiping only follows a planned change.
        if let Some(last) = self
            .plan
            .get(self.layer_info)
            .and_then(|li| li.tool_changes.last())
        {
            if self.current_tool != last.new_tool {
                self.left_to_right = !self.left_to_right;
            }
        }

        // Reset the extrusion flow.
        writer.set_extrusion_flow(self.extrusion_flow);
        writer.change_analyzer_line_width(pw);
    }

    /// `finish_layer()`: fill the unfilled space with a sparse infill, then the
    /// wall (rib / rectangle or cone) and, on the first layer, the brim. Call
    /// only if `layer_finished()` is false.
    pub fn finish_layer(&mut self) -> ToolChangeResult {
        debug_assert!(!self.layer_finished());
        self.current_layer_finished = true;

        let old_tool = self.current_tool;
        let li_idx = self.layer_info;
        let li_depth = self.plan[li_idx].depth;
        let li_height = self.plan[li_idx].height;
        let tcd = self.plan[li_idx].toolchanges_depth();
        let pw = self.perimeter_width;

        let mut writer = self.new_writer();
        writer
            .set_extrusion_flow(self.extrusion_flow)
            .set_z(self.z_pos)
            .set_initial_tool(self.current_tool)
            .set_y_shift(
                self.y_shift
                    - (if self.current_shape == WipeShape::Reversed {
                        tcd
                    } else {
                        0.0
                    }),
            );

        // Slow down on the first layer. If sparse layers are excluded, one or fewer
        // tool changes means it is still the first layer, too.
        let first_layer = self.is_first_layer() || (self.num_tool_changes <= 1 && self.no_sparse_layers);
        let mut feedrate = if first_layer {
            self.first_layer_speed * 60.0
        } else {
            std_min(self.wipe_tower_max_purge_speed * 60.0, self.infill_speed * 60.0)
        };
        let current_depth = li_depth - tcd;
        let fill_box = BoxCoordinates::from_pos(
            Vec2f::new(pw, li_depth - (current_depth - pw)),
            self.wipe_tower_width - 2.0 * pw,
            current_depth - pw,
        );

        // So there is never a diagonal travel.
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

        let toolchanges_on_layer = tcd > WT_EPSILON;

        // Inner perimeter of the sparse section, if there is space for it.
        if fill_box.ru.y - fill_box.rd.y > pw - WT_EPSILON {
            writer.rectangle(
                fill_box.ld,
                fill_box.rd.x - fill_box.ld.x,
                fill_box.ru.y - fill_box.rd.y,
                feedrate,
            );
        }

        // We are in one of the corners: travel to ld along the perimeter.
        if writer.x() as f64 > fill_box.ld.x as f64 + EPSILON {
            let y = writer.y();
            writer.travel(fill_box.ld.x, y, 0.0);
        }
        if writer.y() as f64 > fill_box.ld.y as f64 + EPSILON {
            let x = writer.x();
            writer.travel(x, fill_box.ld.y, 0.0);
        }

        // Extrude infill to support the material to be printed above.
        let dy = fill_box.lu.y - fill_box.ld.y - pw;
        let mut left = fill_box.lu.x + 2.0 * pw;
        let mut right = fill_box.ru.x - 2.0 * pw;
        if dy > pw {
            writer
                .travel_to(fill_box.ld + Vec2f::new(pw * 2.0, 0.0), 0.0)
                .append(";--------------------\n; CP EMPTY GRID START\n")
                .comment_with_value(" layer #", self.num_layer_changes.wrapping_add(1) as i32);

            // Is there a soluble filament wiped / rammed at the next layer? If so,
            // the infill should not be sparse.
            let mut solid_infill = if li_idx + 1 >= self.plan.len() {
                false
            } else {
                self.plan[li_idx + 1]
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
                    left -= pw;
                    right += pw;
                    sparse_factor = 1.0;
                }
                let mut y = fill_box.ld.y + pw;
                let n = (dy / (pw * sparse_factor)) as i32;
                let spacing = (dy - pw) / (n - 1) as f32;
                for i in 0..n {
                    let x = writer.x();
                    writer
                        .extrude(x, y, feedrate)
                        .extrude(if i % 2 != 0 { left } else { right }, y, 0.0);
                    y += spacing;
                }
                let x = writer.x();
                writer.extrude(x, fill_box.lu.y, 0.0);
            } else {
                // Extrude an inverse U at the left of the region and the sparse
                // infill.
                writer.extrude_to(fill_box.lu + Vec2f::new(pw * 2.0, 0.0), feedrate);

                let n = 1 + ((right - left) / self.bridging) as i32;
                let dx = (right - left) / n as f32;
                for i in 1..=n {
                    let x = left + dx * i as f32;
                    let y = writer.y();
                    writer.travel(x, y, 0.0);
                    writer.extrude(x, if i % 2 != 0 { fill_box.rd.y } else { fill_box.ru.y }, 0.0);
                }
            }

            writer.append("; CP EMPTY GRID END\n;------------------\n\n\n\n\n\n\n");
        }

        // `m_perimeter_width - m_layer_height*float(1.-M_PI_4)`.
        let spacing = pw - self.layer_height * (1.0 - std::f64::consts::FRAC_PI_4) as f32;
        feedrate = if first_layer {
            self.first_layer_speed * 60.0
        } else {
            std_min(
                self.wipe_tower_max_purge_speed * 60.0,
                self.perimeter_speed * 60.0,
            )
        };

        let mut poly = if self.wall_type == WipeTowerWallType::Cone as i32 {
            let wt_box = BoxCoordinates::from_pos(
                Vec2f::new(
                    0.0,
                    if self.current_shape == WipeShape::Reversed {
                        tcd
                    } else {
                        0.0
                    },
                ),
                self.wipe_tower_width,
                li_depth + pw,
            );
            // Outer contour (always).
            let infill_cone =
                first_layer && self.wipe_tower_width > 2.0 * spacing && self.wipe_tower_depth > 2.0 * spacing;
            self.generate_support_cone_wall(&mut writer, &wt_box, feedrate as f64, infill_cone, spacing)
        } else {
            let wt_box = BoxCoordinates::from_pos(Vec2f::new(0.0, 0.0), self.wipe_tower_width, li_depth + pw);
            let rib_wall = self.wall_type == WipeTowerWallType::Rib as i32;
            self.generate_support_rib_wall(
                &mut writer,
                &wt_box,
                feedrate as f64,
                first_layer,
                rib_wall,
                true,
                false,
            )
        };

        // Brim (first layer only).
        if first_layer {
            writer.append("; WIPE_TOWER_BRIM_START\n");
            let loops_num = ((self.wipe_tower_brim_width + spacing / 2.0) / spacing) as usize;

            for _ in 0..loops_num {
                // `offset(poly, scale_(spacing)).front()`.
                let Some(grown) = offset(&poly, scale_(spacing as f64) as f32).into_iter().next() else {
                    break;
                };
                poly = grown;
                let Some(cp) =
                    poly.closest_point_index(Point::new_scale(writer.x() as f64, writer.y() as f64))
                else {
                    break;
                };
                writer.travel_to(unscale_cast_f(poly.points[cp]), 0.0);
                let mut i = cp + 1;
                loop {
                    if i == poly.points.len() {
                        i = 0;
                    }
                    writer.extrude_to(unscale_cast_f(poly.points[i]), 0.0);
                    if i == cp {
                        break;
                    }
                    i += 1;
                }
            }
            writer.append("; WIPE_TOWER_BRIM_END\n");
            // Save the actual brim width, passed to Print for the skirt and the
            // preview box.
            self.wipe_tower_brim_width_real = loops_num as f32 * spacing;
        }

        // Now prepare the future wipe.
        if let Some(i) = poly.closest_point_index(Point::new_scale(writer.x() as f64, writer.y() as f64)) {
            let p = writer.pos();
            writer.add_wipe_point(p);
            let prev = if i == 0 { poly.points.len() - 1 } else { i - 1 };
            writer.add_wipe_point(unscale_cast_f(poly.points[prev]));
        }

        // Ask our writer about how much material was consumed. Skip this if the
        // layer is sparse and the option to not print sparse layers is enabled.
        if !self.no_sparse_layers || toolchanges_on_layer || first_layer {
            if self.current_tool < self.used_filament_length.len() {
                let used = writer.get_and_reset_used_filament_length();
                self.used_filament_length[self.current_tool] += used;
            }
            self.current_height += li_height;
        }

        self.construct_tcr(writer, false, old_tool, true)
    }

    /// `plan_toolchange(z_par, layer_height_par, old_tool, new_tool, wipe_volume)`:
    /// append a tool change to `m_plan` (entries ordered in z) and reserve its
    /// depth on the tower.
    pub fn plan_toolchange(
        &mut self,
        z_par: f32,
        layer_height_par: f32,
        old_tool: usize,
        new_tool: usize,
        wipe_volume: f32,
    ) {
        // Refuses to add a layer below the last one.
        debug_assert!(self.plan.last().is_none_or(|l| l.z <= z_par + WT_EPSILON));

        // A new layer: add it to the plan first.
        if self.plan.last().is_none_or(|l| l.z + WT_EPSILON < z_par) {
            self.plan.push(WipeTowerInfo::new(z_par, layer_height_par));
        }

        if self.first_layer_idx == usize::MAX
            && (!self.no_sparse_layers || old_tool != new_tool || self.plan.len() == 1)
        {
            self.first_layer_idx = self.plan.len() - 1;
        }

        if old_tool == new_tool {
            // A new layer without tool changes: done.
            return;
        }

        // An actual tool change: calculate the depth to reserve on the tower.
        let pw = self.perimeter_width;
        let width = self.wipe_tower_width - 3.0 * pw;
        let fp = &self.filpar[old_tool];
        // `std::accumulate(..., 0.f)`.
        let mut ramming_sum = 0.0f32;
        for s in &fp.ramming_speed {
            ramming_sum += *s;
        }
        let length_to_extrude = volume_to_length(
            0.25 * ramming_sum,
            pw * fp.ramming_line_width_multiplicator,
            layer_height_par,
        );
        // Orca: the ramming depth is 0 if ramming is disabled.
        let ramming_depth = if self.enable_filament_ramming {
            ((length_to_extrude / width) as i32 + 1) as f32
                * (pw * fp.ramming_line_width_multiplicator * fp.ramming_step_multiplicator)
                * self.extra_spacing_ramming
        } else {
            0.0
        };
        let first_wipe_line =
            -(width * ((length_to_extrude / width) - ((length_to_extrude / width) as i32) as f32) - width);

        let first_wipe_volume = length_to_volume(first_wipe_line, pw * self.extra_flow, layer_height_par);
        let wiping_depth = get_wipe_depth(
            wipe_volume - first_wipe_volume,
            layer_height_par,
            pw,
            self.extra_flow,
            self.extra_spacing_wipe,
            width,
        );

        let tc = ToolChange::new(
            old_tool,
            new_tool,
            ramming_depth + wiping_depth,
            ramming_depth,
            first_wipe_line,
            wipe_volume,
        );
        if let Some(last) = self.plan.last_mut() {
            last.tool_changes.push(tc);
        }
    }

    /// `plan_tower()`: the maximum depth over all layers
    /// (`m_wipe_tower_depth`), propagated downwards.
    fn plan_tower(&mut self) {
        let pw = self.perimeter_width;
        self.wipe_tower_depth = 0.0;
        for layer in &mut self.plan {
            layer.depth = 0.0;
        }
        self.wipe_tower_height = self.plan.last().map_or(0.0, |l| l.z);
        self.current_height = 0.0;

        for layer_index in (0..self.plan.len()).rev() {
            let this_layer_depth = std_max(
                self.plan[layer_index].depth,
                self.plan[layer_index].toolchanges_depth(),
            );
            self.plan[layer_index].depth = this_layer_depth;

            if this_layer_depth > self.wipe_tower_depth - pw {
                self.wipe_tower_depth = this_layer_depth + pw;
            }

            for i in (0..layer_index).rev() {
                if self.plan[i].depth - this_layer_depth < 2.0 * pw {
                    self.plan[i].depth = this_layer_depth;
                }
            }
        }
    }

    /// `save_on_last_wipe()`: go through the plan, calculate the border and
    /// finish_layer extrusions and subtract them from the last wipe. It runs the
    /// generator for real, so its side effects (direction, counters, used
    /// filament, brim width) persist into `generate`'s final pass.
    fn save_on_last_wipe(&mut self) {
        let pw = self.perimeter_width;
        self.layer_info = 0;
        while self.layer_info < self.plan.len() {
            let z = self.plan[self.layer_info].z;
            let height = self.plan[self.layer_info].height;
            let front_z = self.plan[0].z;
            let back_z = self.plan[self.plan.len() - 1].z;
            self.set_layer(z, height, 0, z == front_z, z == back_z);
            let li = self.layer_info;
            if self.plan[li].tool_changes.is_empty() {
                // We have no way to save anything on an empty layer.
                self.layer_info += 1;
                continue;
            }

            // Which tool change will the finish_layer extrusions be subtracted from?
            let idx = self.first_toolchange_to_nonsoluble(&self.plan[li].tool_changes);

            if idx == -1 {
                // In this case, finish_layer will be called at the very beginning.
                self.finish_layer().total_extrusion_length_in_plane();
            }

            let n = self.plan[li].tool_changes.len();
            for i in 0..n {
                let new_tool = self.plan[li].tool_changes[i].new_tool;
                self.tool_change(Some(new_tool));

                if i as i32 == idx {
                    // The width we draw into.
                    let width = self.wipe_tower_width - 3.0 * pw;
                    let li_height = self.plan[li].height;

                    let volume_to_save = length_to_volume(
                        self.finish_layer().total_extrusion_length_in_plane(),
                        pw,
                        li_height,
                    );
                    let toolchange = self.plan[li].tool_changes[i];
                    let volume_left_to_wipe = std_max(
                        self.filpar[toolchange.new_tool].filament_minimal_purge_on_wipe_tower,
                        toolchange.wipe_volume_total - volume_to_save,
                    );
                    let volume_we_need_depth_for = std_max(
                        0.0,
                        volume_left_to_wipe
                            - length_to_volume(toolchange.first_wipe_line, pw * self.extra_flow, li_height),
                    );
                    let depth_to_wipe = get_wipe_depth(
                        volume_we_need_depth_for,
                        li_height,
                        pw,
                        self.extra_flow,
                        self.extra_spacing_wipe,
                        width,
                    );

                    let tc = &mut self.plan[li].tool_changes[i];
                    tc.required_depth = tc.ramming_depth + depth_to_wipe;
                    tc.wipe_volume = volume_left_to_wipe;
                }
            }
            self.layer_info += 1;
        }
    }

    /// `first_toolchange_to_nonsoluble(tool_changes)`: index of the first tool
    /// change to a non-soluble extruder, or -1.
    ///
    /// Orca: soluble tool changes count as well, so this is 0 for any non-empty
    /// layer (WipeTower2.cpp:2219).
    fn first_toolchange_to_nonsoluble(&self, tool_changes: &[ToolChange]) -> i32 {
        if tool_changes.is_empty() {
            -1
        } else {
            0
        }
    }

    /// `generate(result)`: plan the tower, then generate every layer, appending
    /// one result vector per planned layer.
    pub fn generate(&mut self, result: &mut Vec<Vec<ToolChangeResult>>) {
        if self.plan.is_empty() {
            return;
        }

        self.plan_tower();
        for _ in 0..5 {
            self.save_on_last_wipe();
            self.plan_tower();
        }

        // `std::max({m_rib_length, sqrt(depth^2 + width^2)})`: float `sqrt`.
        self.rib_length = std_max(
            self.rib_length,
            (self.wipe_tower_depth * self.wipe_tower_depth + self.wipe_tower_width * self.wipe_tower_width)
                .sqrt(),
        );
        self.rib_length += self.extra_rib_length;
        self.rib_length = std_max(0.0, self.rib_length);
        // Ensure the rib wall of the wipe tower is attached to the infill.
        self.rib_width = std_min(
            self.rib_width,
            std_min(self.wipe_tower_depth, self.wipe_tower_width) / 2.0,
        );

        self.layer_info = 0;
        self.current_height = 0.0;

        // We don't know which extruder to start with: set it according to the first
        // tool change.
        if let Some(tc) = self.plan.iter().find_map(|l| l.tool_changes.first()) {
            self.current_tool = tc.old_tool;
        }

        // Reset the used filament stats.
        self.used_filament_length.iter_mut().for_each(|v| *v = 0.0);
        debug_assert!(self.used_filament_length_until_layer.is_empty());
        self.used_filament_length_until_layer
            .push((0.0, self.used_filament_length.clone()));

        // Reset the last temperature written in the G-code.
        self.old_temperature = -1;

        for layer_idx in 0..self.plan.len() {
            let layer = self.plan[layer_idx].clone();
            let back_z = self.plan[self.plan.len() - 1].z;
            let mut layer_result: Vec<ToolChangeResult> = Vec::new();
            self.set_layer(layer.z, layer.height, 0, false, layer.z == back_z);
            self.internal_rotation += 180.0;

            let li_depth = self.plan[self.layer_info].depth;
            if li_depth < self.wipe_tower_depth - self.perimeter_width {
                self.y_shift = (self.wipe_tower_depth - li_depth - self.perimeter_width) / 2.0;
            }

            let idx = self.first_toolchange_to_nonsoluble(&layer.tool_changes);
            let mut finish_layer_tcr = ToolChangeResult::default();

            if idx == -1 {
                // No tool change switching to a non-soluble filament: finish_layer
                // is called at the very beginning.
                finish_layer_tcr = self.finish_layer();
            }

            for (i, tc) in layer.tool_changes.iter().enumerate() {
                layer_result.push(self.tool_change(Some(tc.new_tool)));
                if i as i32 == idx {
                    // finish_layer is called after this tool change.
                    finish_layer_tcr = self.finish_layer();
                }
            }

            if layer_result.is_empty() {
                // There is nothing to merge finish_layer with.
                layer_result.push(finish_layer_tcr);
            } else if idx == -1 {
                layer_result[0] = merge_tcr(&finish_layer_tcr, &layer_result[0]);
                layer_result[0].force_travel = true;
            } else {
                let i = idx as usize;
                layer_result[i] = merge_tcr(&layer_result[i], &finish_layer_tcr);
            }

            result.push(layer_result);

            let needs_new = self
                .used_filament_length_until_layer
                .last()
                .is_none_or(|(z, _)| *z != layer.z);
            if needs_new {
                self.used_filament_length_until_layer.push((0.0, Vec::new()));
            }
            if let Some(last) = self.used_filament_length_until_layer.last_mut() {
                *last = (layer.z, self.used_filament_length.clone());
            }
        }
    }

    /// `get_z_and_depth_pairs()`: the tower depth as a step function of z.
    pub fn get_z_and_depth_pairs(&self) -> Vec<(f32, f32)> {
        let mut out: Vec<(f32, f32)> = vec![(0.0, self.wipe_tower_depth)];
        for wti in &self.plan {
            debug_assert!(wti.depth < wti.depth + WT_EPSILON);
            if wti.depth < out[out.len() - 1].1 - WT_EPSILON {
                out.push((wti.z, wti.depth));
            }
        }
        if out[out.len() - 1].0 < self.wipe_tower_height - WT_EPSILON {
            out.push((self.wipe_tower_height, 0.0));
        }
        out
    }

    /// `generate_rib_polygon(wt_box)`: the box united with the two diagonal ribs,
    /// whose overhang shrinks linearly to zero at the top of the tower.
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
        // `(float) unscaled(line_1.length())`.
        let mut diagonal_extra_length: f32 =
            std_max(0.0, self.rib_length - (line_1.length() * scaling_factor()) as f32) / 2.0;
        // `scaled(float)` is a `coord_t`, stored back into a float.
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

    /// `generate_support_rib_wall(writer, wt_box, feedrate, first_layer, rib_wall,
    /// extrude_perimeter, skip_points)`: the outer wall, a rectangle or the rib
    /// polygon, optionally filleted. Returns the polygon the brim grows from.
    #[allow(clippy::too_many_arguments)]
    fn generate_support_rib_wall(
        &mut self,
        writer: &mut WipeTowerWriter2,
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
        if self.used_fillet {
            // A rectangle wall with a y shift gets nothing: the fillet would leave
            // it suspended.
            let suspended = !rib_wall && (self.y_shift as f64) > EPSILON;
            if !suspended {
                // The rectangle wall is not rounded.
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

        // With `skip_points`, upstream calls `contrust_gap_for_skip_points(
        // wall_polygon, std::vector<Vec2f>(), ...)`, which for an empty skip list
        // returns the whole polygon as one polyline: both branches are the same.
        let _ = skip_points;
        result_wall.push(to_polyline(&wall_polygon));
        let insert_skip_polygon = wall_polygon;
        writer.generate_path(
            &mut result_wall,
            feedrate as f32,
            retract_length,
            retract_speed,
            self.used_fillet,
        );

        insert_skip_polygon
    }

    /// `generate_support_cone_wall(writer, wt_box, feedrate, infill_cone,
    /// spacing)`: the rectangle with the stabilization cone's arcs on both long
    /// sides, and (first layer) the monotonic infill between cone and box.
    fn generate_support_cone_wall(
        &mut self,
        writer: &mut WipeTowerWriter2,
        wt_box: &BoxCoordinates,
        feedrate: f64,
        infill_cone: bool,
        spacing: f32,
    ) -> Polygon {
        let (_r_base, support_scale) = Self::get_wipe_tower_cone_base(
            self.wipe_tower_width as f64,
            self.wipe_tower_height as f64,
            self.wipe_tower_depth as f64,
            self.wipe_tower_cone_angle as f64,
        );

        let li = &self.plan[self.layer_info];
        // The former should work in both cases, but upstream stays on the safe side.
        let z: f64 = if self.no_sparse_layers {
            (self.current_height + li.height) as f64
        } else {
            li.z as f64
        };

        // `std::tan(Geometry::deg2rad(float))` is a float tangent.
        let r: f64 =
            deg2rad_f(self.wipe_tower_cone_angle / 2.0).tan() as f64 * (self.wipe_tower_height as f64 - z);
        let center = (wt_box.lu + wt_box.rd) / 2.0;
        let w: f64 = (wt_box.lu.y - wt_box.ld.y) as f64;

        // First generate the vector of annotated points forming the boundary.
        let mut pts: Vec<(Vec2f, ConeType)> = vec![(wt_box.ru, ConeType::Corner)];
        let alpha_start = ((0.5 * w) / r).asin();
        if !alpha_start.is_nan() && r > 0.5 * w + 0.01 {
            let mut alpha = alpha_start;
            while alpha < PI - alpha_start + 0.001 {
                pts.push((
                    Vec2f::new(
                        (center.x as f64 + r * alpha.cos() / support_scale) as f32,
                        (center.y as f64 + r * alpha.sin()) as f32,
                    ),
                    if alpha == alpha_start {
                        ConeType::ArcStart
                    } else {
                        ConeType::Arc
                    },
                ));
                alpha += (PI - 2.0 * alpha_start) / 40.0;
            }
            if let Some(last) = pts.last_mut() {
                last.1 = ConeType::ArcEnd;
            }
        }
        pts.push((wt_box.lu, ConeType::Corner));
        pts.push((wt_box.ld, ConeType::Corner));
        // `i == int(pts.size()) - 3` re-reads the growing size, so only the first
        // mirrored point is an ArcStart.
        let mut i = pts.len() as i32 - 3;
        while i > 0 {
            let kind = if i == pts.len() as i32 - 3 {
                ConeType::ArcStart
            } else if i == 1 {
                ConeType::ArcEnd
            } else {
                ConeType::Arc
            };
            let p = pts[i as usize].0;
            pts.push((Vec2f::new(p.x, 2.0 * center.y - p.y), kind));
            i -= 1;
        }
        pts.push((wt_box.rd, ConeType::Corner));

        // Create a polygon from the points.
        let mut poly = Polygon::new();
        for (pt, _) in &pts {
            poly.points.push(new_scale_vec2f(*pt));
        }

        // Prepare the polygons to be filled by infill.
        let mut polylines = Polylines::new();
        if infill_cone && self.wipe_tower_width > 2.0 * spacing && self.wipe_tower_depth > 2.0 * spacing {
            let wt_contour0 = ExPolygon::from_contour(poly.clone());
            let wt_rectangle0 = Polygon::from_points(vec![
                new_scale_vec2f(wt_box.ld),
                new_scale_vec2f(wt_box.rd),
                new_scale_vec2f(wt_box.ru),
                new_scale_vec2f(wt_box.lu),
            ]);
            let delta = scale_(-spacing as f64 / 2.0) as f32;
            let wt_rectangle = offset(&wt_rectangle0, delta).into_iter().next();
            let wt_contour = offset_ex(&wt_contour0, delta).into_iter().next();
            if let (Some(wt_rectangle), Some(wt_contour)) = (wt_rectangle, wt_contour) {
                let infill_areas = diff_ex(&wt_contour, &wt_rectangle, ApplySafetyOffset::No);
                if infill_areas.len() == 2 {
                    let y0 = infill_areas[0].contour.points.first().map_or(0, |p| p.y);
                    let y1 = infill_areas[1].contour.points.first().map_or(0, |p| p.y);
                    let bottom_expoly = if y0 < y1 {
                        &infill_areas[0]
                    } else {
                        &infill_areas[1]
                    };
                    if let Some(mut filler) = new_from_type(InfillPattern::MonotonicLine) {
                        filler.base_mut().angle = deg2rad_f(45.0);
                        filler.base_mut().spacing = spacing as f64;
                        let params = FillParams {
                            density: 1.0,
                            ..Default::default()
                        };
                        let surface = Surface::with_expolygon(SurfaceType::Bottom, bottom_expoly.clone());
                        filler.base_mut().bounding_box = get_extents_expolygon(bottom_expoly);
                        polylines = filler.fill_surface(&surface, &params);
                        let front_x = polylines.first().and_then(|p| p.points.first()).map(|p| p.x);
                        let back_x = polylines.last().and_then(|p| p.points.last()).map(|p| p.x);
                        if let (Some(fx), Some(bx)) = (front_x, back_x) {
                            if fx > bx {
                                polylines.reverse();
                                for p in polylines.iter_mut() {
                                    p.reverse();
                                }
                            }
                        }
                    }
                }
            }
        }

        // Find the closest corner and travel to it.
        let mut start_i = 0usize;
        let mut min_dist = f64::MAX;
        let wpos = Vec2f::new(writer.x(), writer.y());
        for (k, (pt, kind)) in pts.iter().enumerate() {
            if *kind == ConeType::Corner {
                let dist = squared_norm_f(*pt - wpos) as f64;
                if dist < min_dist {
                    min_dist = dist;
                    start_i = k;
                }
            }
        }
        writer.travel_to(pts[start_i].0, 0.0);

        // Now actually extrude the boundary (and possibly the infill).
        let mut i = if start_i + 1 == pts.len() { 0 } else { start_i + 1 };
        while i != start_i {
            writer.extrude_to(pts[i].0, feedrate as f32);
            if pts[i].1 == ConeType::ArcEnd {
                if let Some(front) = polylines.first().and_then(|p| p.points.first()) {
                    // Extrude the infill and travel back to where we were.
                    let front_y = unscaled_d(*front).y;
                    let mirror = ((pts[i].0.y - center.y) as f64 * (front_y - center.y as f64)) < 0.0;
                    let sign: f32 = if mirror { 1.0 } else { -1.0 };
                    for line in &polylines {
                        let Some(first) = line.points.first() else {
                            continue;
                        };
                        writer.travel_to(center - (unscale_cast_f(*first) - center) * sign, 0.0);
                        for p in &line.points {
                            writer.extrude_to(center - (unscale_cast_f(*p) - center) * sign, 0.0);
                        }
                    }
                    writer.travel_to(pts[i].0, 0.0);
                }
            }
            i += 1;
            if i == pts.len() {
                i = 0;
            }
        }
        writer.extrude_to(pts[start_i].0, feedrate as f32);
        poly
    }
}

/// `static merge_tcr(first, second)`: `second` appended to `first`, with a
/// travel between them when they do not meet.
fn merge_tcr(first: &ToolChangeResult, second: &ToolChangeResult) -> ToolChangeResult {
    debug_assert_eq!(first.new_tool, second.initial_tool);
    let mut out = first.clone();
    if first.end_pos != second.start_pos {
        out.gcode += &format!(
            "G1 X{} Y{} F7200\n",
            fixed(second.start_pos.x as f64, 3),
            fixed(second.start_pos.y as f64, 3)
        );
    }
    out.gcode += &second.gcode;
    out.extrusions.extend_from_slice(&second.extrusions);
    out.end_pos = second.end_pos;
    out.wipe_path = second.wipe_path.clone();
    out.initial_tool = first.initial_tool;
    out.new_tool = second.new_tool;
    out
}

#[cfg(test)]
mod tests {
    //! No upstream Catch2 suite covers the wipe tower; these pin the formulas
    //! and the structure of the generated blocks.

    use super::*;
    use crate::config::ConfigOption;

    fn set(pc: &mut PrintConfig, key: &str, value: ConfigOption) {
        assert!(pc.set_option(key, value), "`{key}` is not a PrintConfig key");
    }

    /// A two-filament, non-SEMM (tool changer) printer with multitool ramming.
    fn two_filament_config(wall: WipeTowerWallType) -> PrintConfig {
        let mut pc = PrintConfig::defaults();
        set(
            &mut pc,
            "single_extruder_multi_material",
            ConfigOption::Bool(false),
        );
        set(&mut pc, "enable_filament_ramming", ConfigOption::Bool(true));
        set(&mut pc, "purge_in_prime_tower", ConfigOption::Bool(true));
        set(&mut pc, "prime_tower_width", ConfigOption::Float(60.0));
        set(&mut pc, "prime_tower_brim_width", ConfigOption::Float(3.0));
        set(&mut pc, "wipe_tower_extra_flow", ConfigOption::Percent(100.0));
        set(&mut pc, "wipe_tower_extra_spacing", ConfigOption::Percent(100.0));
        set(&mut pc, "wipe_tower_bridging", ConfigOption::Float(10.0));
        set(&mut pc, "wipe_tower_cone_angle", ConfigOption::Float(178.0));
        set(&mut pc, "wipe_tower_wall_type", ConfigOption::enum_value(wall));
        set(&mut pc, "wipe_tower_no_sparse_layers", ConfigOption::Bool(false));
        set(&mut pc, "initial_layer_speed", ConfigOption::Float(30.0));
        set(&mut pc, "travel_speed", ConfigOption::Float(150.0));
        set(
            &mut pc,
            "gcode_flavor",
            ConfigOption::enum_value(GCodeFlavor::MarlinFirmware),
        );
        set(
            &mut pc,
            "printable_area",
            ConfigOption::Points(vec![
                Vec2d::new(0.0, 0.0),
                Vec2d::new(250.0, 0.0),
                Vec2d::new(250.0, 210.0),
                Vec2d::new(0.0, 210.0),
            ]),
        );
        set(&mut pc, "nozzle_diameter", ConfigOption::floats(vec![0.4, 0.4]));
        set(
            &mut pc,
            "filament_diameter",
            ConfigOption::floats(vec![1.75, 1.75]),
        );
        set(
            &mut pc,
            "filament_max_volumetric_speed",
            ConfigOption::floats(vec![0.0, 0.0]),
        );
        set(&mut pc, "filament_type", ConfigOption::strings(["PLA", "PETG"]));
        set(&mut pc, "filament_soluble", ConfigOption::bools(vec![0, 0]));
        set(&mut pc, "nozzle_temperature", ConfigOption::ints(vec![210, 240]));
        set(
            &mut pc,
            "nozzle_temperature_initial_layer",
            ConfigOption::ints(vec![215, 245]),
        );
        set(
            &mut pc,
            "filament_minimal_purge_on_wipe_tower",
            ConfigOption::floats(vec![15.0, 15.0]),
        );
        set(
            &mut pc,
            "filament_multitool_ramming",
            ConfigOption::bools(vec![1, 1]),
        );
        set(
            &mut pc,
            "filament_multitool_ramming_volume",
            ConfigOption::floats(vec![10.0, 10.0]),
        );
        set(
            &mut pc,
            "filament_multitool_ramming_flow",
            ConfigOption::floats(vec![10.0, 10.0]),
        );
        set(&mut pc, "retraction_length", ConfigOption::floats(vec![0.8, 0.8]));
        set(
            &mut pc,
            "retraction_speed",
            ConfigOption::floats(vec![30.0, 30.0]),
        );
        pc
    }

    fn region_config() -> PrintRegionConfig {
        let mut rc = PrintRegionConfig::defaults();
        assert!(rc.set_option("sparse_infill_speed", ConfigOption::Float(100.0)));
        assert!(rc.set_option("inner_wall_speed", ConfigOption::Float(60.0)));
        rc
    }

    fn tower(pc: &PrintConfig, wipe_volumes: Vec<Vec<f32>>) -> WipeTower2 {
        let rc = region_config();
        let mut wt = WipeTower2::new(pc, &rc, 0, Vec3d::new(0.0, 0.0, 0.0), wipe_volumes, 0);
        wt.set_extruder(0, pc);
        wt.set_extruder(1, pc);
        wt
    }

    #[test]
    fn wipe_tower2_cone_base_matches_the_formula() {
        // R = tan(15 deg) * 100 = 26.7949...; fake_width = 39.6, diag =
        // hypot(19.8, 15) = 24.8404... < R, so the base is widened:
        // (w/2 + t/tan + t*tan) / (w/2) with t = (R - diag) * 15/diag and
        // tan = 30/39.6.
        let (r, scale) = WipeTower2::get_wipe_tower_cone_base(60.0, 100.0, 30.0, 30.0);
        assert!((r - 26.794_919_243_112_27).abs() < 1e-12, "R = {r}");
        assert!((scale - 1.1238484863709164).abs() < 1e-12, "scale = {scale}");

        // A short tower: R = 2.679... < diag, no widening.
        let (r, scale) = WipeTower2::get_wipe_tower_cone_base(60.0, 10.0, 30.0, 30.0);
        assert!((r - 2.679491924311227).abs() < 1e-12, "R = {r}");
        assert_eq!(scale, 1.0);
    }

    #[test]
    fn wipe_tower2_extract_wipe_volumes_scales_and_clamps() {
        let mut pc = two_filament_config(WipeTowerWallType::Rectangle);
        set(
            &mut pc,
            "flush_volumes_matrix",
            ConfigOption::floats(vec![0.0, 140.0, 120.0, 0.0]),
        );
        set(&mut pc, "flush_multiplier", ConfigOption::floats(vec![0.5]));
        set(
            &mut pc,
            "filament_minimal_purge_on_wipe_tower",
            ConfigOption::floats(vec![15.0, 20.0]),
        );

        // Not SEMM: the matrix is zeroed and only the minimal purge remains.
        assert_eq!(
            WipeTower2::extract_wipe_volumes(&pc),
            vec![vec![15.0, 20.0], vec![15.0, 20.0]]
        );

        // SEMM with purging in the tower: scaled by the multiplier, clamped from
        // below by the destination filament's minimal purge.
        set(
            &mut pc,
            "single_extruder_multi_material",
            ConfigOption::Bool(true),
        );
        assert_eq!(
            WipeTower2::extract_wipe_volumes(&pc),
            vec![vec![15.0, 70.0], vec![60.0, 20.0]]
        );
    }

    #[test]
    fn wipe_tower2_plan_toolchange_reserves_ramming_and_wipe_depth() {
        let pc = two_filament_config(WipeTowerWallType::Rectangle);
        let mut wt = tower(&pc, vec![vec![0.0, 140.0], vec![140.0, 0.0]]);
        wt.plan_toolchange(0.2, 0.2, 0, 0, 0.0);
        wt.plan_toolchange(0.2, 0.2, 0, 1, 140.0);
        wt.plan_toolchange(0.4, 0.2, 1, 1, 0.0);

        let plan = wt.plan();
        assert_eq!(plan.len(), 2, "same z merges into one layer");
        assert!(plan[1].tool_changes.is_empty());
        assert_eq!(plan[0].tool_changes.len(), 1);
        let tc = plan[0].tool_changes[0];
        assert_eq!((tc.old_tool, tc.new_tool), (0, 1));
        // Perimeter width 0.5, drawable width 60 - 3 * 0.5 = 58.5. Multitool
        // ramming: 0.25 * 10 mm3 at a 1.0 mm line (multiplier 2) is 13.0606 mm,
        // one line, so the ramming depth is 1 * 1.0 mm and the first wipe line is
        // 58.5 - 13.0606 = 45.4394 mm (4.1539 mm3). The remaining 135.846 mm3 is
        // 1486.0 mm of 0.5 mm line: 26 lines of 0.5 mm = 13 mm.
        assert!((tc.ramming_depth - 1.0).abs() < 1e-5, "{tc:?}");
        assert!((tc.first_wipe_line - 45.439_434).abs() < 1e-3, "{tc:?}");
        assert!((tc.required_depth - 14.0).abs() < 1e-5, "{tc:?}");
        assert_eq!(tc.wipe_volume, 140.0);
        assert_eq!(tc.wipe_volume_total, 140.0);
    }

    #[test]
    fn wipe_tower2_ramming_parameters_parse_like_an_istream() {
        let mut pc = two_filament_config(WipeTowerWallType::Rectangle);
        set(
            &mut pc,
            "single_extruder_multi_material",
            ConfigOption::Bool(true),
        );
        set(
            &mut pc,
            "filament_ramming_parameters",
            ConfigOption::strings(["120 100 6.6 6.8| 7", ""]),
        );
        let wt = tower(&pc, vec![vec![0.0; 2]; 2]);
        let f0 = &wt.filpar[0];
        assert!((f0.ramming_line_width_multiplicator - 1.2).abs() < 1e-6);
        assert!((f0.ramming_step_multiplicator - 1.0).abs() < 1e-6);
        // "6.8|" stops at the '|', the next extraction fails and ends the loop.
        assert_eq!(f0.ramming_speed, vec![6.6, 6.8]);
        // An empty stream leaves the defaults (1.0) untouched, then divides.
        let f1 = &wt.filpar[1];
        assert!((f1.ramming_line_width_multiplicator - 0.01).abs() < 1e-7);
        assert!(f1.ramming_speed.is_empty());
    }

    /// Plans three layers (a change 0 -> 1, a change 1 -> 0, a sparse layer),
    /// primes, generates and runs the final unload.
    fn run_two_filament_plan(
        wall: WipeTowerWallType,
    ) -> (WipeTower2, Vec<ToolChangeResult>, Vec<Vec<ToolChangeResult>>) {
        let pc = two_filament_config(wall);
        let wipe_volumes = vec![vec![0.0, 140.0], vec![140.0, 0.0]];
        let mut wt = tower(&pc, wipe_volumes);
        let priming = wt.prime(0.2, &[0, 1], false);

        let mut current = 1usize;
        for (z, next) in [(0.2f32, 0usize), (0.4, 1), (0.6, 1)] {
            wt.plan_toolchange(z, 0.2, current, current, 0.0);
            if next != current {
                wt.plan_toolchange(z, 0.2, current, next, 140.0);
                current = next;
            }
        }
        let mut result = Vec::new();
        wt.generate(&mut result);
        (wt, priming, result)
    }

    #[test]
    fn wipe_tower2_generate_two_filaments() {
        let (mut wt, priming, result) = run_two_filament_plan(WipeTowerWallType::Rectangle);

        assert_eq!(priming.len(), 2);
        assert!(priming[0].gcode.contains("; CP PRIMING START"));
        assert!(priming[1].gcode.contains("; CP PRIMING END"));
        assert!(priming.iter().all(|r| r.priming));

        // One result vector per planned layer.
        assert_eq!(result.len(), 3);
        for (layer, z) in result.iter().zip([0.2f32, 0.4, 0.6]) {
            assert_eq!(layer.len(), 1, "one block per layer at z = {z}");
            assert_eq!(layer[0].print_z, z);
            assert!(layer[0]
                .gcode
                .starts_with(";HEIGHT:0.2\n;TYPE:Prime tower\n;WIDTH:0.5\n"));
        }
        for (layer, (from, to)) in result[..2].iter().zip([(1, 0), (0, 1)]) {
            let g = &layer[0].gcode;
            assert!(g.contains("; CP TOOLCHANGE START"), "{g}");
            assert!(g.contains("; CP TOOLCHANGE END"), "{g}");
            assert!(g.contains("[change_filament_gcode]\n"), "{g}");
            assert!(g.contains("; WIPE_TOWER_START\n") && g.contains("; WIPE_TOWER_END\n"));
            assert!(g.contains(WipeTower2::never_skip_tag()));
            // The finish-layer block is merged after the tool change.
            assert!(
                g.find("; CP TOOLCHANGE END").unwrap()
                    < g.find("; CP EMPTY GRID START").unwrap_or(usize::MAX)
            );
            assert_eq!((layer[0].initial_tool, layer[0].new_tool), (from, to));
        }
        assert!(result[0][0].gcode.contains("; WIPE_TOWER_BRIM_START"));
        assert!(wt.get_brim_width() > 0.0);
        // The sparse top layer has no tool change, only the finish-layer block.
        let top = &result[2][0].gcode;
        assert!(!top.contains("; CP TOOLCHANGE START"));
        assert!(top.contains(" E"));

        let used = wt.get_used_filament();
        assert_eq!(used.len(), 2);
        assert!(used[0] > 0.0 && used[1] > 0.0, "{used:?}");
        assert_eq!(wt.get_number_of_toolchanges(), 2);
        assert!(wt.get_depth() > 1.0);
        assert!((wt.get_wipe_tower_height() - 0.6).abs() < 1e-6);
        let pairs = wt.get_z_and_depth_pairs();
        assert_eq!(pairs[0], (0.0, wt.get_depth()));
        assert!(pairs.last().unwrap().0 <= wt.get_wipe_tower_height());

        // The final unload: frame, no filament change.
        assert!(wt.layer_finished());
        wt.set_layer(0.8, 0.2, 0, false, true);
        let final_purge = wt.tool_change(None);
        assert!(final_purge.gcode.contains("; CP TOOLCHANGE START"));
        assert!(final_purge.gcode.contains("; CP TOOLCHANGE END"));
        assert!(!final_purge.gcode.contains("[change_filament_gcode]"));
        assert!(!final_purge.gcode.contains("; WIPE_TOWER_START"));
    }

    #[test]
    fn wipe_tower2_generate_rib_and_cone_walls() {
        for wall in [WipeTowerWallType::Rib, WipeTowerWallType::Cone] {
            let (wt, _, result) = run_two_filament_plan(wall);
            assert_eq!(result.len(), 3, "{wall:?}");
            // The walls are extruded: every layer block moves and extrudes.
            for layer in &result {
                assert!(layer[0].gcode.contains(" E"), "{wall:?}");
                assert!(!layer[0].extrusions.is_empty(), "{wall:?}");
            }
            let used = wt.get_used_filament();
            assert!(used[0] > 0.0 && used[1] > 0.0, "{wall:?} {used:?}");
        }
    }

    #[test]
    fn wipe_tower2_writer_formats_like_upstream() {
        let filpar = vec![FilamentParameters {
            filament_area: (PI / 4.0 * 1.75 * 1.75) as f32,
            ..Default::default()
        }];
        let mut w = WipeTowerWriter2::new(0.2, 0.45, GCodeFlavor::Klipper, &filpar, true);
        w.set_initial_position(Vec2f::new(0.0, 0.0), 0.0, 0.0, 0.0)
            .set_extrusion_flow(0.05)
            .travel(10.0, 0.0, 7200.0)
            .extrude(10.0, 5.0, 1234.4)
            .disable_linear_advance()
            .wait(1.5)
            .speed_override_backup();
        // A no-op move with a new feedrate writes only the F word.
        w.travel(10.0, 5.0, 600.0);
        assert_eq!(
            w.gcode(),
            ";HEIGHT:0.2\n;TYPE:Prime tower\n;WIDTH:0.45\n\
             G1 X10.000 F7200\n\
             G1 Y5.000 E0.2500 F1234\n\
             SET_PRESSURE_ADVANCE ADVANCE=0\n\
             G4 S1.500\n\
             G1 F600\n"
        );
        assert_eq!(c_int_cast(f64::NAN), i32::MIN);
        assert_eq!(fixed(f64::NAN.copysign(-1.0), 3), "-nan(ind)");
    }
}

/// `WipeTower2` against an OrcaSlicer 2.3.2 oracle: the Ender-3 S1 two-cube
/// print in `tests/fixtures/wipe_tower` (single-extruder multi-material, purge
/// in the prime tower, ramming and cooling on).
#[cfg(test)]
mod oracle_tests {
    use super::*;
    use crate::gcode::wipe_tower::test_oracle::{
        normalize, oracle_dynamic_config, post_process_wipe_tower_moves,
    };
    use crate::print_config::{ConfigBase, PrintRegionConfig};

    fn oracle_gcode() -> String {
        let path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../tests/fixtures/wipe_tower/two_cubes_Ender3S1_semm_PLA_PLA_prime_tower.gcode");
        std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()))
    }

    fn oracle_configs(gcode: &str) -> (PrintConfig, PrintRegionConfig) {
        let dynamic = oracle_dynamic_config(gcode);
        let mut config = PrintConfig::defaults();
        config.apply(&dynamic, true).expect("print config");
        let mut region = PrintRegionConfig::defaults();
        region.apply(&dynamic, true).expect("region config");
        (config, region)
    }

    /// A tower line with its feedrate removed: `G1  X..`/`Y..` moves, `G1 E`
    /// with the writer's four decimals, nothing else. Feedrates are dropped on
    /// both sides because the exporter re-emits or suppresses them around the
    /// tower (see `test_oracle::with_effective_feedrate`) and this generator
    /// writes feedrate-only `G1 F` lines the exporter's own lines interleave with.
    fn tower_move(line: &str) -> Option<String> {
        let keep = line.starts_with("G1  ")
            || line
                .strip_prefix("G1 E")
                .and_then(|r| r.split(' ').next())
                .is_some_and(|n| n.split('.').nth(1).is_some_and(|d| d.len() == 4));
        if !keep {
            return None;
        }
        let n = normalize(line);
        let toks: Vec<&str> = n.split(' ').filter(|t| !t.starts_with('F')).collect();
        (toks.len() > 1).then(|| toks.join(" "))
    }

    /// Plan the print the way the non-BBL branch of `Print::_make_wipe_tower`
    /// does (Print.cpp:3258-3320), with the tool order the oracle followed:
    /// filament 0 prints first (so `all_extruders` is `[1, 0]` after the
    /// priming reorder), one change per layer, alternating.
    fn planned_tower(
        config: &PrintConfig,
        region: &PrintRegionConfig,
    ) -> (WipeTower2, Vec<ToolChangeResult>) {
        let n = 2usize;
        let fm: Vec<f32> = config.flush_volumes_matrix().iter().map(|&v| v as f32).collect();
        let wipe_volumes: Vec<Vec<f32>> = (0..n).map(|i| fm[i * n..(i + 1) * n].to_vec()).collect();
        let mut wt = WipeTower2::new(config, region, 0, Vec3d::zero(), wipe_volumes.clone(), 1);
        for i in 0..n {
            wt.set_extruder(i, config);
        }
        let all_extruders = [1u32, 0];
        let priming = wt.prime(config.initial_layer_print_height() as f32, &all_extruders, false);

        let minimal = |e: usize| config.filament_minimal_purge_on_wipe_tower()[e] as f32;
        let mut current = 0usize;
        for l in 0..100usize {
            let z = (0.2 * (l + 1) as f64) as f32;
            let order: [usize; 2] = if l % 2 == 0 { [0, 1] } else { [1, 0] };
            wt.plan_toolchange(z, 0.2, current, current, 0.0);
            for e in order {
                if (l == 0 && e == 0) || e != current {
                    let mut v = wipe_volumes[current][e];
                    v = (v as f64 * config.flush_multiplier()[0]) as f32;
                    v -= minimal(e);
                    // `mark_wiping_extrusions`: nothing is overridable.
                    v = 0.0f32.max(v);
                    v += minimal(e);
                    wt.plan_toolchange(z, 0.2, current, e, v);
                    current = e;
                }
            }
        }
        (wt, priming)
    }

    #[test]
    fn the_prusa_generator_matches_the_orca_oracle_move_for_move() {
        let gcode = oracle_gcode();
        let (config, region) = oracle_configs(&gcode);
        let (mut wt, priming) = planned_tower(&config, &region);
        let mut tool_changes = Vec::new();
        wt.generate(&mut tool_changes);
        assert_eq!(tool_changes.len(), 100);

        let origin = Vec2f::new(config.wipe_tower_x()[0] as f32, config.wipe_tower_y()[0] as f32);
        let angle = config.wipe_tower_rotation_angle() as f32 / 180.0 * std::f32::consts::PI;
        let off = config.extruder_offset()[0];
        let offset = Vec2f::new(off.x as f32, off.y as f32);
        // (line, came from a feedrate-only `G1 F` line). The exporter turns such
        // a line after `[change_filament_gcode]` into a travel to
        // `tool_change_start_pos` (GCode.cpp:1245-1262), which upstream at the
        // pinned commit never initialises; v2.3.2 rounds that position in its own
        // arithmetic. Those lines are exporter artefacts, so they are aligned
        // but not compared.
        let mut ours: Vec<(String, bool)> = Vec::new();
        // The fixture's CONFIG_BLOCK turns SEMM priming off, so the exporter did
        // not emit the priming results (GCode.cpp `WipeTowerIntegration::prime`).
        // (The option is named only in prose here on purpose: a test assertion
        // on it would read as "consumed" to `tools/option_audit.py`.)
        assert!(!gcode.contains("_multi_material_priming = 1"));
        let _ = &priming;
        // The final unload, as `_make_wipe_tower` plans it (Print.cpp:3338-3351):
        // the tower reaches the last layer, so purge there or one layer higher.
        let last_z = wt.plan().last().unwrap().z;
        if wt.layer_finished() {
            wt.set_layer(((last_z as f64) + 0.2) as f32, 0.2, 0, false, true);
        }
        let final_purge = wt.tool_change(None);
        for tcr in tool_changes.iter().flatten().chain(std::iter::once(&final_purge)) {
            let g = post_process_wipe_tower_moves(tcr, origin, angle, offset);
            for (raw, out) in tcr.gcode.split('\n').zip(g.split('\n')) {
                if let Some(m) = tower_move(out) {
                    let feedrate_only = raw
                        .strip_prefix("G1 F")
                        .is_some_and(|f| !f.is_empty() && f.bytes().all(|b| b.is_ascii_digit()));
                    ours.push((m, feedrate_only));
                }
            }
        }
        let oracle: Vec<String> = gcode
            .lines()
            .map(|l| l.trim_end_matches('\r'))
            .filter_map(tower_move)
            .collect();

        // Exact text, except that a travel's X/Y may differ by one unit in the
        // third decimal: the never-skip travel of `toolchange_Change` prints its
        // position with `%g` and the exporter re-parses and re-adds it in
        // float, so float noise in the writer's accumulated Y (`Y2.89999`
        // against `Y2.9`) can show as a 0.001 mm rounding difference on a
        // travel line. E values must match exactly.
        let mut near_misses = 0usize;
        let mut same = |a: &str, b: &str| -> bool {
            if a == b {
                return true;
            }
            let ta: Vec<&str> = a.split(' ').collect();
            let tb: Vec<&str> = b.split(' ').collect();
            // Travels only: an extrusion's endpoints must match exactly.
            let is_travel = !ta.iter().any(|t| t.starts_with('E'));
            let ok = is_travel
                && ta.len() == tb.len()
                && ta.iter().zip(tb.iter()).all(|(x, y)| {
                    if x == y {
                        return true;
                    }
                    let (Some(cx), Some(cy)) = (x.chars().next(), y.chars().next()) else {
                        return false;
                    };
                    if cx != cy || (cx != 'X' && cx != 'Y') {
                        return false;
                    }
                    match (x[1..].parse::<f64>(), y[1..].parse::<f64>()) {
                        (Ok(vx), Ok(vy)) => (vx - vy).abs() <= 0.0015,
                        _ => false,
                    }
                });
            if ok {
                near_misses += 1;
            }
            ok
        };
        let first_diff = oracle
            .iter()
            .zip(ours.iter())
            .position(|(a, (b, artefact))| !artefact && !same(a, b));
        if let Some(i) = first_diff {
            let lo = i.saturating_sub(6);
            let ours_window: Vec<&String> =
                ours[lo..(i + 4).min(ours.len())].iter().map(|(l, _)| l).collect();
            panic!(
                "first difference at tower move {i} of {} (ours {}):\n  oracle: {:#?}\n  ours:   {:#?}",
                oracle.len(),
                ours.len(),
                &oracle[lo..(i + 4).min(oracle.len())],
                ours_window
            );
        }
        assert_eq!(ours.len(), oracle.len());
        eprintln!(
            "wipe_tower2 oracle: {} tower moves, {near_misses} within 0.0015 mm but not textually equal",
            oracle.len()
        );
        // 20 at the time of writing, all the never-skip travel of `toolchange_Change`.
        assert!(
            near_misses <= 25,
            "{near_misses} travels differ in the third decimal"
        );
    }
}
