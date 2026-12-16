//! Port of libslic3r/Fill/Fill.{hpp,cpp} (OrcaSlicer v2.3.2): the driver
//! that turns one [`crate::layer::Layer`]'s fill surfaces into extrusions.
//!
//! # Shape of the API
//!
//! Upstream this is `Layer::make_fills(...)`, a `friend` of `Layer` that reaches
//! back through `layer.object()->print()->config()` for everything it needs.
//! `layer.rs` deliberately keeps no back-pointers (read the ownership notes at
//! the top of that file), so the two entry points here take what they use:
//!
//! * [`group_fills`] takes the layer's regions, the `PrintRegion` table they
//!   index into, and a [`FillContext`] carrying the layer scalars and the two
//!   configs;
//! * [`make_fill`] takes the same plus the object bounding box, and returns the
//!   per-region [`crate::extrusion_entity::ExtrusionEntities`] that
//!   `Layer::make_fills` assigns into `LayerRegion::fills`.
//!
//! So `Layer::make_fills` becomes, on the `layer.rs` side:
//!
//! ```ignore
//! pub fn make_fills(&mut self, regions: &[PrintRegion], bbox: &BoundingBox,
//!                   print_config: &PrintConfig, object_config: &PrintObjectConfig) {
//!     for layerm in &mut self.regions { layerm.fills.clear(); }
//!     let ctx = crate::fill::fill::FillContext {
//!         layer_id: self.id(), print_z: self.print_z, height: self.height,
//!         print_config, object_config,
//!     };
//!     let per_region = crate::fill::fill::make_fill(&self.regions, regions, bbox, &ctx);
//!     for (layerm, entities) in self.regions.iter_mut().zip(per_region) {
//!         layerm.fills.entities.extend(entities);
//!     }
//!     // then the thin-fill unpacking, see `append_thin_fills`.
//! }
//! ```
//!
//! # Not ported
//!
//! * (ported) `split_solid_surface` / `filter_vibrating_extrusions` / `LineNode` — the
//!   narrow-region detector behind `detect_narrow_internal_solid_infill`. See
//!   [`split_solid_surface`].
//! * `export_group_fills_to_svg` — debug SVG output.
//! * `Layer::generate_sparse_infill_polylines_for_anchoring` — it is a trimmed
//!   copy of [`make_fill`] that keeps polylines instead of extrusions and is only
//!   read by `bridge_detector`, which is another agent's file in this wave.
//! * `Slic3r::Filler` (`Fill.hpp`) — an interface class to Perl.

use std::cmp::Ordering;

use crate::aabb_tree_lines::LinesDistancer;
use crate::bounding_box::BoundingBox;
use crate::clipper_utils::{
    clip_clipper_polygons_with_subject_bbox_expolygons, diff, diff_ex, expand, intersection, intersection_ex,
    offset_ex, opening, shrink, union_ex, union_ex_two, union_safety_offset_ex, ApplySafetyOffset,
    DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT,
};
use crate::expolygon::{self, ExPolygon, ExPolygons};
use crate::extrusion_entity::{ExtrusionEntities, ExtrusionEntity};
use crate::extrusion_entity_collection::ExtrusionEntityCollection;
use crate::extrusion_role::ExtrusionRole;
use crate::flow::{Flow, FlowRole};
use crate::layer_region::{LayerContext, LayerRegion};
use crate::libslic3r::{scale_, scaled, CoordF, CoordT, EPSILON};
use crate::line::{Line, Lines};
use crate::point::{Point, Points, Transform3d};
use crate::polygon::{polygons_append, Polygon, Polygons};
use crate::polyline::Polylines;
use crate::print_config::{InfillPattern, PrintConfig, PrintObjectConfig};
use crate::print_region::PrintRegion;
use crate::surface::{Surface, SurfaceType};

use super::fill_base::{new_from_type, use_bridge_flow, FillParams, LockRegionParam};

/// The three whole-object structures `Layer::make_fills` and
/// `Layer::generate_sparse_infill_polylines_for_anchoring` take as raw pointers
/// upstream, built once per object by
/// `PrintObject::prepare_adaptive_infill_data()` and
/// `PrintObject::prepare_lightning_infill_data()`.
///
/// `Default` is all-`None`, which is the `nullptr` upstream passes when the
/// object uses none of the three patterns.
#[derive(Clone, Copy, Default)]
pub struct ObjectFillData<'a> {
    /// `m_adaptive_fill_octrees.first`, for `ipAdaptiveCubic`.
    pub adaptive_fill_octree: Option<&'a super::fill_adaptive::Octree>,
    /// `m_adaptive_fill_octrees.second`, for `ipSupportCubic`.
    pub support_fill_octree: Option<&'a super::fill_adaptive::Octree>,
    /// `m_lightning_generator`, for `ipLightning`.
    pub lightning_generator: Option<&'a super::lightning::generator::Generator>,
    /// The object's layer stack, which `calculate_infill_rotation_angle` reads
    /// through `layer.object()` to evaluate a rotation-template metalanguage.
    /// `None` makes a metalanguage template fall back to the fixed angle.
    pub rotation_template: Option<&'a RotationTemplateObject>,
}

/// Everything [`make_fill`] and [`group_fills`] need from the `Layer` and the
/// `PrintObject` that upstream reaches through back-pointers.
#[derive(Clone, Copy)]
pub struct FillContext<'a> {
    /// `Layer::id()`.
    pub layer_id: usize,
    /// `Layer::print_z`.
    pub print_z: CoordF,
    /// `Layer::height`.
    pub height: CoordF,
    /// `PrintObject::print()->config()`.
    pub print_config: &'a PrintConfig,
    /// `PrintObject::config()`.
    pub object_config: &'a PrintObjectConfig,
    /// The octrees and the lightning generator, `None` until
    /// `PrintObject::prepare_*_infill_data()` has run.
    pub object_fill_data: ObjectFillData<'a>,
    /// `PrintObject::trafo()`. Read only by `align_infill_direction_to_model`,
    /// which adds the transform's Z rotation to the infill angle; the identity
    /// contributes nothing, so a caller with no object may leave it default.
    pub object_trafo: Transform3d,
}

impl<'a> FillContext<'a> {
    /// `calculate_infill_rotation_angle(layer.object(), layer.id(), fixed, template)`.
    fn infill_rotation_angle(&self, fixed_infill_angle: f64, template_string: &str) -> f64 {
        calculate_infill_rotation_angle_for_object(
            self.object_fill_data.rotation_template,
            self.layer_id,
            fixed_infill_angle,
            template_string,
        )
    }

    fn layer_context(&self) -> LayerContext<'a> {
        LayerContext {
            layer_id: self.layer_id,
            height: self.height,
            print_z: self.print_z,
            print_config: self.print_config,
            object_config: self.object_config,
        }
    }
}

// ---------------------------------------------------------------------------
// SurfaceFillParams
// ---------------------------------------------------------------------------

/// `Slic3r::SurfaceFillParams`.
#[derive(Debug, Clone, PartialEq)]
pub struct SurfaceFillParams {
    /// Zero based extruder ID.
    pub extruder: u32,
    /// Infill pattern, adjusted for the density etc.
    pub pattern: InfillPattern,

    // FillBase
    /// In unscaled coordinates.
    pub spacing: CoordF,
    /// Infill / perimeter overlap, in unscaled coordinates.
    pub overlap: CoordF,
    /// Angle as provided by the region config, in radians.
    pub angle: f32,
    /// Orca: `is_using_template_angle`.
    pub is_using_template_angle: bool,
    /// Is bridging used for this fill? Bridging parameters may be used even if
    /// `flow.bridge()` is not set.
    pub bridge: bool,
    /// Non-negative for a bridge.
    pub bridge_angle: f32,

    // FillParams
    pub density: f32,
    /// Infill line multiplier count.
    pub multiline: i32,
    /// Length of the infill anchor along the perimeter line. 1000 mm is roughly
    /// the maximum length line that fits into a 32 bit `coord_t`.
    pub anchor_length: f32,
    pub anchor_length_max: f32,

    /// Width, height of extrusion, nozzle diameter, is bridge. For the output,
    /// for the fill generator.
    pub flow: Flow,
    /// For the output.
    pub extrusion_role: ExtrusionRole,

    /// Index of this entry in a linear vector.
    pub idx: usize,
    // infill speed settings
    pub sparse_infill_speed: f32,
    pub top_surface_speed: f32,
    pub solid_infill_speed: f32,

    // Params for lattice infill angles
    pub lateral_lattice_angle_1: f32,
    pub lateral_lattice_angle_2: f32,
    pub infill_lock_depth: f32,
    pub skin_infill_depth: f32,
    pub symmetric_infill_y_axis: bool,

    /// Params for lateral honeycomb.
    pub infill_overhang_angle: f32,
}

impl Default for SurfaceFillParams {
    fn default() -> Self {
        SurfaceFillParams {
            extruder: 0,
            // `InfillPattern(0)`, i.e. `ipMonotonic` — every call site assigns
            // a real pattern before use, but the default must still match
            // upstream's, because `SurfaceFillParams::cmp_upstream` orders on it.
            pattern: InfillPattern::Monotonic,
            spacing: 0.0,
            overlap: 0.0,
            angle: 0.0,
            is_using_template_angle: false,
            bridge: false,
            bridge_angle: 0.0,
            density: 0.0,
            multiline: 1,
            anchor_length: 1000.0,
            anchor_length_max: 1000.0,
            flow: Flow::default(),
            extrusion_role: ExtrusionRole::None,
            idx: 0,
            sparse_infill_speed: 0.0,
            top_surface_speed: 0.0,
            solid_infill_speed: 0.0,
            lateral_lattice_angle_1: 0.0,
            lateral_lattice_angle_2: 0.0,
            infill_lock_depth: 0.0,
            skin_infill_depth: 0.0,
            symmetric_infill_y_axis: false,
            infill_overhang_angle: 60.0,
        }
    }
}

/// One `RETURN_COMPARE_NON_EQUAL(KEY)` step of `SurfaceFillParams::operator<`.
///
/// Preserved quirk: upstream compares raw `float`/`double` members with `<` and
/// `>`, so a NaN would make the ordering non-strict and `std::set` would
/// misbehave. `partial_cmp(...).unwrap_or(Ordering::Equal)` reproduces the "no
/// key preference" outcome that `!(a<b) && !(a>b)` gives for a NaN, without
/// panicking. No member here is ever a NaN in practice.
#[inline]
fn cmp_f<T: PartialOrd>(a: T, b: T) -> Ordering {
    a.partial_cmp(&b).unwrap_or(Ordering::Equal)
}

impl SurfaceFillParams {
    /// `SurfaceFillParams::operator<`, as an [`Ordering`].
    ///
    /// `idx` is deliberately not part of it: upstream assigns it *after* the set
    /// is built, mutating the set's keys through a `const_cast`, which is only
    /// sound because `idx` is not read by the comparator.
    pub fn cmp_upstream(&self, rhs: &Self) -> Ordering {
        // Sort first by *decreasing* bridging angle, so that the bridges are
        // processed with priority when trimming one layer by the other.
        match cmp_f(rhs.bridge_angle, self.bridge_angle) {
            Ordering::Equal => {}
            o => return o,
        }
        macro_rules! step {
            ($e:expr) => {
                match cmp_f($e(self), $e(rhs)) {
                    Ordering::Equal => {}
                    o => return o,
                }
            };
        }
        step!(|s: &Self| s.extruder);
        step!(|s: &Self| s.pattern as u32);
        step!(|s: &Self| s.spacing);
        step!(|s: &Self| s.overlap);
        step!(|s: &Self| s.angle);
        step!(|s: &Self| s.is_using_template_angle);
        step!(|s: &Self| s.density);
        step!(|s: &Self| s.multiline);
        step!(|s: &Self| s.anchor_length);
        step!(|s: &Self| s.anchor_length_max);
        step!(|s: &Self| s.flow.width());
        step!(|s: &Self| s.flow.height());
        step!(|s: &Self| s.flow.nozzle_diameter());
        step!(|s: &Self| s.bridge as u32);
        step!(|s: &Self| s.extrusion_role as u32);
        step!(|s: &Self| s.sparse_infill_speed);
        step!(|s: &Self| s.top_surface_speed);
        step!(|s: &Self| s.solid_infill_speed);
        step!(|s: &Self| s.lateral_lattice_angle_1);
        step!(|s: &Self| s.lateral_lattice_angle_2);
        step!(|s: &Self| s.symmetric_infill_y_axis);
        step!(|s: &Self| s.infill_lock_depth);
        step!(|s: &Self| s.skin_infill_depth);
        step!(|s: &Self| s.infill_overhang_angle);
        Ordering::Equal
    }

    /// `SurfaceFillParams::operator==`.
    ///
    /// Note that this is *not* `cmp_upstream(..) == Equal`: `operator==` also
    /// compares `bridge_angle` and the whole `Flow`, while `operator<` compares
    /// only the flow's width, height and nozzle diameter. The `std::set` upstream
    /// keys on `operator<` alone, so [`cmp_upstream`](Self::cmp_upstream) is what
    /// decides whether two surfaces share a fill.
    pub fn eq_upstream(&self, rhs: &Self) -> bool {
        self.extruder == rhs.extruder
            && self.pattern == rhs.pattern
            && self.spacing == rhs.spacing
            && self.overlap == rhs.overlap
            && self.angle == rhs.angle
            && self.is_using_template_angle == rhs.is_using_template_angle
            && self.bridge == rhs.bridge
            && self.bridge_angle == rhs.bridge_angle
            && self.density == rhs.density
            && self.multiline == rhs.multiline
            && self.anchor_length == rhs.anchor_length
            && self.anchor_length_max == rhs.anchor_length_max
            && self.flow == rhs.flow
            && self.extrusion_role == rhs.extrusion_role
            && self.sparse_infill_speed == rhs.sparse_infill_speed
            && self.top_surface_speed == rhs.top_surface_speed
            && self.solid_infill_speed == rhs.solid_infill_speed
            && self.lateral_lattice_angle_1 == rhs.lateral_lattice_angle_1
            && self.lateral_lattice_angle_2 == rhs.lateral_lattice_angle_2
            && self.infill_lock_depth == rhs.infill_lock_depth
            && self.skin_infill_depth == rhs.skin_infill_depth
            && self.infill_overhang_angle == rhs.infill_overhang_angle
    }
}

/// `Slic3r::SurfaceFill`.
#[derive(Debug, Clone)]
pub struct SurfaceFill {
    pub region_id: usize,
    pub surface: Surface,
    pub expolygons: ExPolygons,
    pub params: SurfaceFillParams,
    /// BBS.
    pub region_id_group: Vec<usize>,
    pub no_overlap_expolygons: ExPolygons,
}

impl SurfaceFill {
    /// `SurfaceFill::SurfaceFill(const SurfaceFillParams&)`.
    pub fn new(params: SurfaceFillParams) -> Self {
        SurfaceFill {
            region_id: usize::MAX,
            // `Surface(stCount, ExPolygon())`: `stCount` is one past the
            // last enumerator, used upstream as "unset". `SurfaceType` here has
            // no such variant, so `Perimeter` — the last one, i.e. the same
            // integer minus one — would be a lie; `Internal` is never compared
            // against before `group_fills` overwrites the whole surface.
            surface: Surface::with_expolygon(SurfaceType::Internal, ExPolygon::default()),
            expolygons: ExPolygons::new(),
            params,
            region_id_group: Vec::new(),
            no_overlap_expolygons: ExPolygons::new(),
        }
    }
}

// ---------------------------------------------------------------------------
// calculate_infill_rotation_angle
// ---------------------------------------------------------------------------

/// The pieces of a `PrintObject` that `calculate_infill_rotation_angle`'s
/// rotation-template metalanguage reads (Fill.cpp:52-217): every layer's
/// `bottom_z()`, `slice_z` and `print_z`, `object->height()`,
/// `object->config().layer_height`, and
/// `object->print()->default_region_config().{bottom,top}_shell_layers`.
///
/// Built once per object; the evaluator replays the stack from layer 0 on every
/// call, exactly as upstream does.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct RotationTemplateObject {
    /// `(bottom_z(), slice_z, print_z)` of `object->get_layer(i)`, in order.
    pub layers: Vec<(CoordF, CoordF, CoordF)>,
    /// `PrintObject::height()`, scaled.
    pub height: crate::libslic3r::CoordT,
    /// `object->config().layer_height`.
    pub layer_height: CoordF,
    /// `print()->default_region_config().bottom_shell_layers`.
    pub bottom_shell_layers: i32,
    /// `print()->default_region_config().top_shell_layers`.
    pub top_shell_layers: i32,
}

impl RotationTemplateObject {
    /// Collect the stack from an object's layers.
    pub fn from_layers(
        layers: &[crate::layer::Layer],
        height: crate::libslic3r::CoordT,
        layer_height: CoordF,
        bottom_shell_layers: i32,
        top_shell_layers: i32,
    ) -> Self {
        RotationTemplateObject {
            layers: layers
                .iter()
                .map(|l| (l.bottom_z(), l.slice_z, l.print_z))
                .collect(),
            height,
            layer_height,
            bottom_shell_layers,
            top_shell_layers,
        }
    }
}

/// C `strtod(s, &end)` over a NUL-terminated byte string: returns the value and
/// the index one past the parsed text (`start` when nothing converts). Accepts
/// what the C runtime does: leading whitespace, a sign, decimal digits with an
/// optional point and exponent, `0x` hexadecimal with an optional binary
/// exponent, `inf` / `infinity` and `nan`.
fn c_strtod(s: &[u8], start: usize) -> (f64, usize) {
    let at = |i: usize| s.get(i).copied().unwrap_or(0);
    let mut i = start;
    while matches!(at(i), b' ' | b'\t' | b'\n' | b'\r' | 0x0b | 0x0c) {
        i += 1;
    }
    let mut neg = false;
    if at(i) == b'+' || at(i) == b'-' {
        neg = at(i) == b'-';
        i += 1;
    }
    let lower = |j: usize, word: &[u8]| (0..word.len()).all(|k| at(j + k).to_ascii_lowercase() == word[k]);
    let sign = |v: f64| if neg { -v } else { v };
    if lower(i, b"infinity") {
        return (sign(f64::INFINITY), i + 8);
    }
    if lower(i, b"inf") {
        return (sign(f64::INFINITY), i + 3);
    }
    if lower(i, b"nan") {
        return (f64::NAN, i + 3);
    }
    if at(i) == b'0'
        && (at(i + 1) | 0x20) == b'x'
        && (at(i + 2).is_ascii_hexdigit() || (at(i + 2) == b'.' && at(i + 3).is_ascii_hexdigit()))
    {
        let mut j = i + 2;
        let mut mant = 0.0f64;
        let mut exp: i64 = 0;
        while at(j).is_ascii_hexdigit() {
            mant = mant * 16.0 + (at(j) as char).to_digit(16).unwrap() as f64;
            j += 1;
        }
        if at(j) == b'.' {
            j += 1;
            while at(j).is_ascii_hexdigit() {
                mant = mant * 16.0 + (at(j) as char).to_digit(16).unwrap() as f64;
                exp -= 4;
                j += 1;
            }
        }
        if (at(j) | 0x20) == b'p' {
            let mut k = j + 1;
            let mut eneg = false;
            if at(k) == b'+' || at(k) == b'-' {
                eneg = at(k) == b'-';
                k += 1;
            }
            if at(k).is_ascii_digit() {
                let mut e: i64 = 0;
                while at(k).is_ascii_digit() {
                    e = (e * 10 + (at(k) - b'0') as i64).min(1 << 20);
                    k += 1;
                }
                exp += if eneg { -e } else { e };
                j = k;
            }
        }
        return (sign(mant * 2f64.powi(exp.clamp(-100_000, 100_000) as i32)), j);
    }
    let digits_start = i;
    let mut j = i;
    let mut saw_digit = false;
    while at(j).is_ascii_digit() {
        j += 1;
        saw_digit = true;
    }
    if at(j) == b'.' {
        j += 1;
        while at(j).is_ascii_digit() {
            j += 1;
            saw_digit = true;
        }
    }
    if !saw_digit {
        return (0.0, start);
    }
    if (at(j) | 0x20) == b'e' {
        let mut k = j + 1;
        if at(k) == b'+' || at(k) == b'-' {
            k += 1;
        }
        if at(k).is_ascii_digit() {
            while at(k).is_ascii_digit() {
                k += 1;
            }
            j = k;
        }
    }
    let text = std::str::from_utf8(&s[digits_start..j]).unwrap_or("0");
    // A bare "5." or ".5" parses in Rust as in C.
    let v: f64 = text.parse().unwrap_or(0.0);
    (sign(v), j)
}

/// C `strtol(s, &end, 0)` over a NUL-terminated byte string, narrowed to the
/// `int` it is assigned to upstream. Base 0: `0x` hexadecimal, a leading `0`
/// octal, decimal otherwise. With no digits, returns 0 and `end == start`.
fn c_strtol_base0(s: &[u8], start: usize) -> (i32, usize) {
    let at = |i: usize| s.get(i).copied().unwrap_or(0);
    let mut i = start;
    while matches!(at(i), b' ' | b'\t' | b'\n' | b'\r' | 0x0b | 0x0c) {
        i += 1;
    }
    let mut neg = false;
    if at(i) == b'+' || at(i) == b'-' {
        neg = at(i) == b'-';
        i += 1;
    }
    let (base, mut j) = if at(i) == b'0' && (at(i + 1) | 0x20) == b'x' && at(i + 2).is_ascii_hexdigit() {
        (16, i + 2)
    } else if at(i) == b'0' {
        (8, i)
    } else {
        (10, i)
    };
    let first = j;
    // `long` is 32 bits on the Windows build the oracle comes from; it clamps
    // at LONG_MIN / LONG_MAX.
    let mut v: i64 = 0;
    while let Some(d) = (at(j) as char).to_digit(base) {
        v = (v * base as i64 + d as i64).min(i32::MAX as i64 + 1);
        j += 1;
    }
    if j == first {
        return (0, start);
    }
    let v = if neg {
        (-v).max(i32::MIN as i64)
    } else {
        v.min(i32::MAX as i64)
    };
    (v as i32, j)
}

thread_local! {
    /// The MSVC CRT's `rand()` state, which is per thread and starts at 1.
    static MSVC_RAND_STATE: std::cell::Cell<u32> = const { std::cell::Cell::new(1) };
}

/// MSVC `rand()` (the CRT the OrcaSlicer 2.3.2 Windows oracle links):
/// `state = state * 214013 + 2531011; return (state >> 16) & 0x7fff`.
fn msvc_rand() -> i32 {
    MSVC_RAND_STATE.with(|s| {
        let next = s.get().wrapping_mul(214_013).wrapping_add(2_531_011);
        s.set(next);
        ((next >> 16) & 0x7fff) as i32
    })
}

/// MSVC `RAND_MAX`.
const MSVC_RAND_MAX: f64 = 32767.0;

/// `calculate_infill_rotation_angle(object, layer_id, fixed_infill_angle,
/// template_string)` (Fill.cpp:52), without an object: the metalanguage branch
/// needs the object's layer stack, so here it falls back to the fixed angle.
/// See [`calculate_infill_rotation_angle_for_object`].
pub fn calculate_infill_rotation_angle(
    layer_id: usize,
    fixed_infill_angle: f64,
    template_string: &str,
) -> f64 {
    calculate_infill_rotation_angle_for_object(None, layer_id, fixed_infill_angle, template_string)
}

/// `calculate_infill_rotation_angle(object, layer_id, fixed_infill_angle,
/// template_string)` (Fill.cpp:52-217), in radians.
///
/// * An empty template returns `deg2rad(fixed_infill_angle)`.
/// * A template containing any of `+-%*@'"cm/NnZz$LlUuQq~^|#` is the rotation
///   metalanguage, evaluated by replaying `object`'s layer stack from layer 0
///   to `layer_id` (grammar in the upstream comment, Fill.cpp:25-51). With
///   `object == None` that branch falls back to the fixed angle.
/// * Anything else is a comma / whitespace separated angle list indexed by
///   `layer_id % len`.
///
/// Upstream quirks kept: `strtol` for the `*Z` repeat count moves the parse
/// cursor to just after the count, so text between the angle and the `*` is
/// skipped; a `%` length is `steps * object->height() * 1e-8` (percent of the
/// scaled height); the `~` and `^` joints call the C runtime's `rand()`, which
/// is emulated as MSVC's per-thread generator and is therefore as
/// order-dependent as upstream's; a range of zero height divides by zero and
/// yields a non-finite angle, as upstream does.
// Upstream resets `angle_add`, `angle_steps` and `absolute` before every read
// of them; the dead stores are kept line for line.
#[allow(unused_assignments)]
pub fn calculate_infill_rotation_angle_for_object(
    object: Option<&RotationTemplateObject>,
    layer_id: usize,
    fixed_infill_angle: f64,
    template_string: &str,
) -> f64 {
    use crate::geometry::deg2rad;
    use std::f64::consts::PI;

    if template_string.is_empty() {
        return deg2rad(fixed_infill_angle);
    }
    const SEARCH_STRING: &[u8] = b"/NnZz$LlUuQq~^|#";
    let is_metalanguage = template_string.bytes().any(|c| {
        matches!(c, b'+' | b'-' | b'%' | b'*' | b'@' | b'\'' | b'"' | b'c' | b'm')
            || SEARCH_STRING.contains(&c)
    });
    if is_metalanguage {
        let Some(object) = object else {
            return deg2rad(fixed_infill_angle);
        };
        if object.layers.is_empty() {
            return deg2rad(fixed_infill_angle);
        }
        let layer = |i: usize| object.layers[i];
        // Upstream quirk: `layer_id` is `Layer::id()`, which counts the raft
        // layers (PrintObjectSlice.cpp:30), while `get_layer(i)` indexes the
        // object's own layers; with a raft the replay therefore reads
        // `raft_layers` layers ahead and runs past the stack (undefined
        // behaviour) on the top ones. The index is clamped to the last layer.
        let layer_id = layer_id.min(object.layers.len() - 1);
        let n_layers = object.layers.len() as i32;

        // `std::sregex_token_iterator(template, regex("[\\s,]+"), -1)`: the
        // pieces between delimiter runs, with an empty leading piece and no
        // empty trailing one. Each is NUL-terminated for the C parsing below.
        let mut tk: Vec<Vec<u8>> = Vec::new();
        {
            let bytes = template_string.as_bytes();
            let is_delim = |c: u8| matches!(c, b' ' | b'\t' | b'\n' | b'\r' | 0x0b | 0x0c | b',');
            let mut piece_start = 0usize;
            let mut i = 0usize;
            let mut any_match = false;
            while i < bytes.len() {
                if is_delim(bytes[i]) {
                    let mut j = i;
                    while j < bytes.len() && is_delim(bytes[j]) {
                        j += 1;
                    }
                    tk.push(bytes[piece_start..i].to_vec());
                    any_match = true;
                    piece_start = j;
                    i = j;
                } else {
                    i += 1;
                }
            }
            if !any_match || piece_start < bytes.len() {
                tk.push(bytes[piece_start..].to_vec());
            }
            for t in tk.iter_mut() {
                t.push(0);
            }
        }

        let mut angle = 0.0f64;
        let mut t: usize = 0;
        let mut repeats: i32 = 0;
        let mut angle_add: f64 = 0.;
        let mut angle_steps: f64 = 1.;
        let mut angle_start: f64 = 0.;
        let mut limit_fill_z = layer(0).0;
        let mut start_fill_z = limit_fill_z;
        let mut noop = false;
        let mut fill_form: Option<usize> = None;
        let mut absolute = false;
        let mut negative = false;
        let mut stop = vec![false; tk.len()];

        let mut i: usize = 0;
        while i <= layer_id {
            let (fill_z, slice_z, _) = layer(i);

            if limit_fill_z < slice_z {
                if repeats != 0 {
                    // if repeats > 0 then restore parameters for new iteration
                    limit_fill_z += limit_fill_z - start_fill_z;
                    start_fill_z = fill_z;
                    repeats -= 1;
                } else {
                    start_fill_z = fill_z;
                    limit_fill_z = layer(i).2;
                    // Solid handling removed: this function only computes rotation.
                    fill_form = None;
                    loop {
                        if !stop[t] {
                            noop = false;
                            absolute = false;
                            negative = false;
                            angle_start += angle_add;
                            angle_add = 0.;
                            angle_steps = 1.;
                            repeats = 1;
                            let tok = &tk[t];
                            let at = |k: usize| tok.get(k).copied().unwrap_or(0);
                            if tok.contains(&b'!') {
                                // this is an one-time instruction
                                stop[t] = true;
                            }

                            let mut cs = 0usize;
                            if at(cs).is_ascii_digit() {
                                // absolute/relative
                                absolute = true;
                            }

                            // read angle parameter
                            (angle_add, cs) = c_strtod(tok, cs);

                            if at(cs) == b'%' {
                                // percentage of angles
                                angle_add *= 3.6;
                                cs += 1;
                            }

                            // overall angle_cycles
                            if let Some(tit) = tok[..tok.len() - 1].iter().position(|&c| c == b'*') {
                                (repeats, cs) = c_strtol_base0(tok, tit + 1);
                            }

                            if repeats != 0 {
                                // run if overall cycles greater than 0
                                if at(cs) == b'B' {
                                    angle_steps = object.bottom_shell_layers as f64;
                                } else if at(cs) == b'T' {
                                    angle_steps = object.top_shell_layers as f64;
                                } else {
                                    fill_form = SEARCH_STRING.iter().position(|&c| c == at(cs) && c != 0);
                                    if fill_form.is_some() {
                                        cs += 1;
                                    }

                                    // negative parameter
                                    negative = at(cs) == b'-';
                                    let (v, end) = c_strtod(tok, cs);
                                    angle_steps = v.abs();
                                    cs = end;

                                    if angle_steps != 0. && at(cs) != 0 && at(cs) != b'!' {
                                        if at(cs) == b'%' {
                                            // value in the percents of fill_z
                                            limit_fill_z = angle_steps * object.height as f64 * 1e-8;
                                        } else if at(cs) == b'#' {
                                            // value in the feet
                                            limit_fill_z = angle_steps * object.layer_height;
                                        } else if at(cs) == b'\'' {
                                            // value in the feet
                                            limit_fill_z = angle_steps * 12. * 25.4;
                                        } else if at(cs) == b'"' {
                                            // value in the inches
                                            limit_fill_z = angle_steps * 25.4;
                                        } else if at(cs) == b'c' {
                                            // value in centimeters
                                            limit_fill_z = angle_steps * 10.;
                                        } else if at(cs) == b'm' {
                                            if at(cs + 1) == b'm' {
                                                // value in the millimeters
                                                limit_fill_z = angle_steps * 1.;
                                            } else {
                                                limit_fill_z = angle_steps * 1000.;
                                            }
                                        }
                                        limit_fill_z += fill_z;
                                        // limit_fill_z has already count
                                        angle_steps = 0.;
                                    }
                                }
                                if angle_steps != 0. {
                                    // if limit_fill_z does not setting by lenght method. Get count the
                                    // layer id above model height
                                    if fill_form.is_none() && !absolute {
                                        angle_add *= angle_steps as i32 as f64;
                                    }
                                    // `int idx = i + std::max(angle_steps - 1, 0.)`: a double, truncated.
                                    let idx = (i as f64 + f64::max(angle_steps - 1., 0.)) as i32;
                                    let sdx = i32::max(0, idx - n_layers);
                                    let idx = i32::min(idx, n_layers - 1);
                                    limit_fill_z = layer(idx as usize).2 + sdx as f64 * object.layer_height;
                                }
                                repeats = i32::max(repeats - 1, 0);
                            } else {
                                // set the dumb cycle
                                noop = true;
                            }
                            if absolute {
                                // is absolute
                                angle_start = angle_add;
                                angle_add = 0.;
                            }
                        }
                        t += 1;
                        if t >= tk.len() {
                            t = 0;
                        }
                        let again = if stop.iter().all(|&v| v) {
                            false
                        } else {
                            (if t != 0 { noop } else { false }) || stop[t]
                        };
                        if !again {
                            break;
                        }
                    }
                }
            }
            let top_z = layer(i).2;
            let mut negvalue = (if negative {
                limit_fill_z - top_z
            } else {
                top_z - start_fill_z
            }) / (limit_fill_z - start_fill_z);

            match fill_form {
                None | Some(0) => {}                                              // /-joint, linear
                Some(1) => negvalue -= (negvalue * PI * 2.).sin() / (PI * 2.), // N-joint, sinus, vertical start
                Some(2) => negvalue -= (negvalue * PI * 2.).sin() / (PI * 4.), // n-joint, sinus, vertical start, lazy
                Some(3) => negvalue += (negvalue * PI * 2.).sin() / (PI * 2.), // Z-joint, sinus, horizontal start
                Some(4) => negvalue += (negvalue * PI * 2.).sin() / (PI * 4.), // z-joint, sinus, horizontal start, lazy
                Some(5) => negvalue = (negvalue * 2. - 1.).asin() / PI + 0.5,  // $-joint, arcsin
                Some(6) => negvalue = (negvalue * PI / 2.).sin(), // L-joint, quarter of circle, horizontal start
                Some(7) => negvalue = 1. - (negvalue * PI / 2.).cos(), // l-joint, quarter of circle, vertical start
                Some(8) => negvalue = 1. - (1. - negvalue).powi(2),    // U-joint, squared, x2
                Some(9) => negvalue = (1. - negvalue).powi(2),         // u-joint, squared, x2 inverse
                Some(10) => negvalue = 1. - (1. - negvalue).powi(3),   // Q-joint, cubic, x3
                Some(11) => negvalue = (1. - negvalue).powi(3),        // q-joint, cubic, x3 inverse
                Some(12) => negvalue = msvc_rand() as f64 / MSVC_RAND_MAX, // ~-joint, random, fill the whole angle
                Some(13) => negvalue += msvc_rand() as f64 / MSVC_RAND_MAX - 0.5, // ^-joint, pseudorandom
                Some(14) => negvalue = 0.5, // |-joint, like #-joint but placed at middle angle
                Some(15) => negvalue = if negative { 0. } else { 1. }, // #-joint, vertical at the end angle
                Some(_) => {}
            }
            angle = deg2rad(angle_start + angle_add * negvalue);
            i += 1;
        }
        return angle;
    }
    // `ConfigOptionFloats::deserialize(template)`.
    let angles: Vec<f64> = template_string
        .split([',', ' ', '\t', '\n'])
        .filter(|s| !s.is_empty())
        .filter_map(|s| s.trim().parse::<f64>().ok())
        .collect();
    if angles.is_empty() {
        return deg2rad(fixed_infill_angle);
    }
    deg2rad(angles[layer_id % angles.len()])
}

/// `float(0.01 * surface_fill.params.density)` (Fill.cpp:1240, 1421): the
/// product is taken in double and narrowed once. Multiplying in `f32` instead
/// rounds low for most whole percentages (30% gives 0.29999998 against 0.3),
/// which moves every density-derived line spacing and flips
/// `FillCrossHatch`'s `density < 0.3` branch.
pub(crate) fn fill_density_from_percent(percent: f32) -> f32 {
    (0.01 * percent as f64) as f32
}

/// The `align_infill_direction_to_model` term of `group_fills`:
///
/// ```cpp
/// auto m = layer.object()->trafo().matrix();
/// params.angle += atan2((float) m(1, 0), (float) m(0, 0));
/// ```
///
/// i.e. the Z rotation of the object's transform, which rotates the infill with
/// the model instead of leaving it aligned to the bed. Upstream narrows both
/// matrix entries to `float` *before* `atan2`, and adds the result to a `float`
/// angle, so the whole term is computed in single precision; that is preserved
/// here rather than computed in `f64` and rounded, because the two differ in the
/// last bits of the angle and the angle drives every infill line's direction.
///
/// A pure translation or a Z-only scale leaves `m(1,0) = 0` and `m(0,0) > 0`, so
/// the term is exactly `0` — which is why an unrotated object sees no change.
/// A mirrored or negatively scaled object is *not* special-cased upstream: the
/// raw matrix entries go straight into `atan2`.
pub fn object_trafo_rotation_z(trafo: &Transform3d) -> f32 {
    (trafo.linear.m[1][0] as f32).atan2(trafo.linear.m[0][0] as f32)
}

// ---------------------------------------------------------------------------
// Narrow solid infill detection
// ---------------------------------------------------------------------------

/// `_MAX_LINE_LENGTH_TO_FILTER()`: 4 mm, scaled.
fn max_line_length_to_filter() -> f64 {
    scale_(4.0)
}

/// `const constexpr size_t MAX_SKIPS_ALLOWED = 2;` — a skip means propagation
/// through a long line.
const MAX_SKIPS_ALLOWED: i32 = 2;
/// `const constexpr size_t MIN_DEPTH_FOR_LINE_REMOVING = 5;`
const MIN_DEPTH_FOR_LINE_REMOVING: i32 = 5;

/// `LineNode::State`.
#[derive(Debug, Clone, Copy, Default)]
struct LineNodeState {
    /// The total number of long lines visited before this node was reached. We
    /// just need the minimum number of all possible paths to decide whether we
    /// can remove the line or not.
    min_skips_taken: i32,
    /// The total number of short lines visited before this node was reached.
    total_short_lines: i32,
    /// Some initial line is touching some long line. This information is
    /// propagated to neighbours.
    initial_touches_long_lines: bool,
    initialized: bool,
}

/// `struct LineNode`, with the `LineNode *` neighbour lists replaced by indices
/// into the neighbouring section's node vector.
#[derive(Debug, Clone)]
struct LineNode {
    line: Line,
    /// Indices into section `i + 1` that overlap this line in Y.
    next_section_overlapping_lines: Vec<usize>,
    /// Indices into section `i - 1` that overlap this line in Y.
    prev_section_overlapping_lines: Vec<usize>,
    is_removed: bool,
    state: LineNodeState,
}

impl LineNode {
    fn new(line: Line) -> Self {
        Self {
            line,
            next_section_overlapping_lines: Vec::new(),
            prev_section_overlapping_lines: Vec::new(),
            is_removed: false,
            state: LineNodeState::default(),
        }
    }
}

/// `are_lines_overlapping_in_y_axes(first_line, second_line)`.
#[inline]
fn are_lines_overlapping_in_y_axes(first_line: &Line, second_line: &Line) -> bool {
    (second_line.a.y <= first_line.a.y && first_line.a.y <= second_line.b.y)
        || (second_line.a.y <= first_line.b.y && first_line.b.y <= second_line.b.y)
        || (first_line.a.y <= second_line.a.y && second_line.a.y <= first_line.b.y)
        || (first_line.a.y <= second_line.b.y && second_line.b.y <= first_line.b.y)
}

/// `LineNode::is_initial_line_touching_long_lines()`.
fn is_initial_line_touching_long_lines(sections: &[Vec<LineNode>], sec: usize, idx: usize) -> bool {
    let node = &sections[sec][idx];
    if node.prev_section_overlapping_lines.is_empty() {
        return false;
    }
    node.prev_section_overlapping_lines
        .iter()
        .any(|&p| sections[sec - 1][p].state.initial_touches_long_lines)
}

/// `LineNode::is_touching_long_lines_in_previous_layer()`.
fn is_touching_long_lines_in_previous_layer(sections: &[Vec<LineNode>], sec: usize, idx: usize) -> bool {
    let node = &sections[sec][idx];
    if node.prev_section_overlapping_lines.is_empty() {
        return false;
    }
    let max_line_length_to_filter = max_line_length_to_filter();
    node.prev_section_overlapping_lines.iter().any(|&p| {
        let n = &sections[sec - 1][p];
        !n.is_removed && n.line.length() >= max_line_length_to_filter
    })
}

/// `LineNode::has_next_layer_neighbours()`.
fn has_next_layer_neighbours(sections: &[Vec<LineNode>], sec: usize, idx: usize) -> bool {
    let node = &sections[sec][idx];
    if node.next_section_overlapping_lines.is_empty() {
        return false;
    }
    node.next_section_overlapping_lines
        .iter()
        .any(|&n| !sections[sec + 1][n].is_removed)
}

/// `can_line_note_be_removed(line_node)` (upstream's spelling of "node"
/// included).
fn can_line_node_be_removed(sections: &[Vec<LineNode>], sec: usize, idx: usize) -> bool {
    let node = &sections[sec][idx];
    node.line.length() < max_line_length_to_filter()
        && (node.state.total_short_lines > MIN_DEPTH_FOR_LINE_REMOVING
            || (!is_initial_line_touching_long_lines(sections, sec, idx)
                && !has_next_layer_neighbours(sections, sec, idx)))
}

/// `propagate_line_node_remove(line_node)`: remove the node and propagate its
/// removal to the previous sections.
fn propagate_line_node_remove(sections: &mut [Vec<LineNode>], sec: usize, idx: usize) {
    let mut queue: std::collections::VecDeque<(usize, usize)> = std::collections::VecDeque::new();
    if sec > 0 {
        for &p in &sections[sec][idx].prev_section_overlapping_lines {
            if sections[sec - 1][p].is_removed {
                continue;
            }
            queue.push_back((sec - 1, p));
        }
    }

    while let Some((s, i)) = queue.pop_front() {
        if can_line_node_be_removed(sections, s, i) {
            sections[s][i].is_removed = true;
            if s > 0 {
                let prevs = std::mem::take(&mut sections[s][i].prev_section_overlapping_lines);
                for &p in &prevs {
                    if sections[s - 1][p].is_removed {
                        continue;
                    }
                    queue.push_back((s - 1, p));
                }
                sections[s][i].prev_section_overlapping_lines = prevs;
            }
        }
    }
}

/// `filter_vibrating_extrusions(lines_sections)`: drop the short extrusions that
/// would make the printer vibrate.
///
/// Based on PrusaSlicer's anti-vibration algorithm from `FillEnsuring.cpp`, as
/// upstream's own comment says.
///
/// **Upstream quirk, preserved.** When a neighbour's state was already filled,
/// upstream updates it with
///
/// ```text
/// neighbour->state.min_skips_taken = max(neighbour->state.min_skips_taken, neighbour_total_short_lines);
/// neighbour->state.min_skips_taken = min(neighbour->state.min_skips_taken, neighbour_min_skips_taken);
/// ```
///
/// The first line assigns a *short line count* into `min_skips_taken` — by the
/// comment above it ("maximize the possibility of removing this node") the first
/// statement was meant to write `total_short_lines`. As written,
/// `total_short_lines` is only ever set on the first visit of a node, and
/// `min_skips_taken` ends up as `min(max(skips, shorts), skips')`. Pinned by
/// `filter_vibrating_extrusions_updates_min_skips_from_the_short_line_count`.
fn filter_vibrating_extrusions(lines_sections: &[Lines]) -> Vec<Lines> {
    // Initialize all line nodes.
    let mut sections: Vec<Vec<LineNode>> = lines_sections
        .iter()
        .map(|lines| lines.iter().map(|l| LineNode::new(*l)).collect())
        .collect();

    // Precalculate for each line node which line nodes in the previous and next
    // section this line node overlaps.
    for sec in 0..sections.len() {
        if sec > 0 {
            for i in 0..sections[sec].len() {
                let curr = sections[sec][i].line;
                let mut prev_overlap = Vec::new();
                for (j, prev) in sections[sec - 1].iter().enumerate() {
                    if are_lines_overlapping_in_y_axes(&curr, &prev.line) {
                        prev_overlap.push(j);
                    }
                }
                sections[sec][i].prev_section_overlapping_lines = prev_overlap;
            }
        }
        if sec + 1 < sections.len() {
            for i in 0..sections[sec].len() {
                let curr = sections[sec][i].line;
                let mut next_overlap = Vec::new();
                for (j, next) in sections[sec + 1].iter().enumerate() {
                    if are_lines_overlapping_in_y_axes(&curr, &next.line) {
                        next_overlap.push(j);
                    }
                }
                sections[sec][i].next_section_overlapping_lines = next_overlap;
            }
        }
    }

    let max_line_length_to_filter = max_line_length_to_filter();
    // Select each section as the initial lines section and propagate line node
    // states from this initial lines section to the last lines section. During
    // this propagation, we remove those lines that meet the conditions for their
    // removal. When some line is removed, we propagate this removal to previous
    // layers.
    for initial_line_section_idx in 0..sections.len() {
        // Start from non-removed short lines.
        for i in 0..sections[initial_line_section_idx].len() {
            let node = &sections[initial_line_section_idx][i];
            if node.is_removed || node.line.length() >= max_line_length_to_filter {
                continue;
            }
            let touches = is_touching_long_lines_in_previous_layer(&sections, initial_line_section_idx, i);
            let node = &mut sections[initial_line_section_idx][i];
            node.state = LineNodeState {
                min_skips_taken: 0,
                total_short_lines: 1,
                initial_touches_long_lines: touches,
                initialized: true,
            };
        }

        // Iterate from the initial lines section until the last lines section.
        for p in initial_line_section_idx..sections.len() {
            // Before we propagate node states into the next lines section, we
            // reset the state of all line nodes in it.
            if p + 1 < sections.len() {
                for node in sections[p + 1].iter_mut() {
                    node.state = LineNodeState::default();
                }
            }

            for i in 0..sections[p].len() {
                let (is_removed, state) = {
                    let n = &sections[p][i];
                    (n.is_removed, n.state)
                };
                if is_removed || !state.initialized {
                    continue;
                }

                // The neighbour list is immutable for the duration of this loop;
                // moving it out keeps the borrow checker happy without a copy.
                let next_list = std::mem::take(&mut sections[p][i].next_section_overlapping_lines);
                for &j in &next_list {
                    let neighbour = &sections[p + 1][j];
                    if neighbour.is_removed {
                        continue;
                    }
                    let is_short_line = neighbour.line.length() < max_line_length_to_filter;
                    let is_skip_allowed = state.min_skips_taken < MAX_SKIPS_ALLOWED;
                    if !is_short_line && !is_skip_allowed {
                        continue;
                    }
                    let neighbour_total_short_lines = state.total_short_lines + i32::from(is_short_line);
                    let neighbour_min_skips_taken = state.min_skips_taken + i32::from(!is_short_line);

                    let neighbour = &mut sections[p + 1][j];
                    if neighbour.state.initialized {
                        // When the state of the node was previously filled, then we
                        // need to update the data in such a way that will maximize
                        // the possibility of removing this node. (See the quirk
                        // note on this function: the first of these two lines
                        // writes a short-line count into `min_skips_taken`.)
                        neighbour.state.min_skips_taken =
                            neighbour.state.min_skips_taken.max(neighbour_total_short_lines);
                        neighbour.state.min_skips_taken =
                            neighbour.state.min_skips_taken.min(neighbour_min_skips_taken);

                        // We will keep updating the neighbour's
                        // `initial_touches_long_lines` until it is equal to false.
                        if neighbour.state.initial_touches_long_lines {
                            neighbour.state.initial_touches_long_lines = state.initial_touches_long_lines;
                        }
                    } else {
                        neighbour.state.total_short_lines = neighbour_total_short_lines;
                        neighbour.state.min_skips_taken = neighbour_min_skips_taken;
                        neighbour.state.initial_touches_long_lines = state.initial_touches_long_lines;
                        neighbour.state.initialized = true;
                    }
                }
                sections[p][i].next_section_overlapping_lines = next_list;

                if can_line_node_be_removed(&sections, p, i) {
                    // Remove the current node and propagate its removal to the
                    // previous sections.
                    sections[p][i].is_removed = true;
                    propagate_line_node_remove(&mut sections, p, i);
                }
            }
        }
    }

    // Create lines sections without the filtered-out lines.
    sections
        .iter()
        .map(|section| section.iter().filter(|n| !n.is_removed).map(|n| n.line).collect())
        .collect()
}

/// `Point{double, double}`: `Slic3r::Point`'s floating point constructor rounds
/// with `lrint`, i.e. half to even, not half away from zero.
#[inline]
fn point_from_f64_lrint(x: f64, y: f64) -> Point {
    Point::new(x.round_ties_even() as CoordT, y.round_ties_even() as CoordT)
}

/// `split_solid_surface(layer_id, fill, normal_infill, narrow_infill)`: BBS's
/// narrow-region detector.
///
/// It rasterises the solid surface into vertical sections one extrusion apart,
/// throws away the sections that would make the head vibrate
/// ([`filter_vibrating_extrusions`]), rebuilds a polygon out of what is left and
/// calls that the "normal" infill; whatever the original surface has left over is
/// "narrow" and gets the `ipConcentricInternal` pattern instead. It only runs
/// when `PrintObjectConfig::detect_narrow_internal_solid_infill` is on and only
/// for the four straight-line patterns.
///
/// # Deliberately preserved upstream quirks
///
/// * The candidate loop dereferences `candidates_begin` — the *first* candidate —
///   in every one of its six uses, including `used_segments.insert()`, even
///   though it iterates `candidate`. So a section is always joined to the first
///   overlapping candidate and only the first candidate is ever marked used. The
///   sibling copy of this loop in `PrintObject::bridge_over_infill` uses
///   `candidate` throughout. Pinned by
///   `split_solid_surface_always_joins_the_first_candidate`.
/// * `constexpr double connect_extrusions = true;` is a `bool` declared as a
///   `double`, so it is `1.0` and the two `connect_extrusions && ...` tests are
///   always taken.
/// * One extra vertical line is appended past `n_vlines` and never read: the
///   section loop runs to `n_vlines` and `polygon_sections` has `n_vlines`
///   entries.
fn split_solid_surface(
    layer_id: usize,
    fill: &SurfaceFill,
    normal_infill: &mut ExPolygons,
    narrow_infill: &mut ExPolygons,
) {
    debug_assert!(fill.surface.surface_type == SurfaceType::InternalSolid);

    match fill.params.pattern {
        // Only straight line based infill is supported.
        InfillPattern::Rectilinear
        | InfillPattern::Monotonic
        | InfillPattern::MonotonicLine
        | InfillPattern::AlignedRectilinear => {}
        // For all other types, don't split.
        _ => return,
    }

    // Areas that are filled with normal infill.
    let mut normal_fill_areas = Polygons::new();

    /// `constexpr double connect_extrusions = true;` — see the quirk note.
    const CONNECT_EXTRUSIONS: bool = true;

    let scaled_spacing = scaled(fill.params.spacing);
    let distance_limit_reconnection = 2.0 * scaled_spacing as f64;
    let squared_distance_limit_reconnection = distance_limit_reconnection * distance_limit_reconnection;
    // Calculate the infill direction, see `Fill::_infill_direction`.
    let mut base_angle = fill.params.angle as f64 + std::f64::consts::FRAC_PI_2;
    // For patterns other than ipAlignedRectilinear the angle is alternated.
    if fill.params.pattern != InfillPattern::AlignedRectilinear {
        let idx = layer_id / fill.surface.thickness_layers.max(1) as usize;
        base_angle += if idx & 1 != 0 {
            std::f64::consts::FRAC_PI_2
        } else {
            0.
        };
    }
    let aligning_angle = -base_angle + std::f64::consts::PI;

    for expolygon in &fill.expolygons {
        let mut filled_area = expolygon::to_polygons(expolygon);
        crate::polygon::polygons_rotate(&mut filled_area, aligning_angle);
        let bb = crate::polygon::get_extents_polygons(&filled_area);

        let mut inner_area = intersection(
            &filled_area,
            &opening(
                &filled_area,
                (2 * scaled_spacing) as f32,
                (3 * scaled_spacing) as f32,
                DEFAULT_JOIN_TYPE,
                DEFAULT_MITER_LIMIT,
            ),
            ApplySafetyOffset::No,
        );
        inner_area = shrink(
            &inner_area,
            (scaled_spacing as f64 * 0.5 - scale_(fill.params.overlap)) as f32,
        );

        let area_walls = LinesDistancer::new(crate::polygon::to_lines_polygons(&inner_area));

        let n_vlines = ((bb.max.x - bb.min.x + scaled_spacing - 1) / scaled_spacing).max(0) as usize;
        let y_min = bb.min.y;
        let y_max = bb.max.y;
        let mut vertical_lines: Vec<Line> = Vec::with_capacity(n_vlines + 1);
        for i in 0..n_vlines {
            let x = (bb.min.x as f64 + i as f64 * scaled_spacing as f64) as CoordT;
            vertical_lines.push(Line {
                a: Point::new(x, y_min),
                b: Point::new(x, y_max),
            });
        }
        if let Some(&last) = vertical_lines.last() {
            // Never read: the section loop below stops at `n_vlines`.
            let x = (bb.min.x as f64 + n_vlines as f64 * scaled_spacing as f64 + scaled_spacing as f64 * 0.5)
                as CoordT;
            let _ = last;
            vertical_lines.push(Line {
                a: Point::new(x, y_min),
                b: Point::new(x, y_max),
            });
        }

        let mut polygon_sections: Vec<Lines> = vec![Lines::new(); n_vlines];
        for i in 0..n_vlines {
            let intersections = area_walls.intersections_with_line(&vertical_lines[i], true);
            for intersection_idx in 0..intersections.len().saturating_sub(1) {
                let a = intersections[intersection_idx].0;
                let b = intersections[intersection_idx + 1].0;
                if area_walls.outside((a + b) / 2) < 0 && (a.y - b.y).abs() > scaled_spacing {
                    polygon_sections[i].push(Line { a, b });
                }
            }
        }

        let polygon_sections = filter_vibrating_extrusions(&polygon_sections);

        // Reconstruct the polygon from the polygon sections.
        let mut reconstructed_area = Polygons::new();
        {
            struct TracedPoly {
                lows: Points,
                highs: Points,
            }

            let mut polygon_sections_w_width = polygon_sections;
            for slice in polygon_sections_w_width.iter_mut() {
                for l in slice.iter_mut() {
                    let half = point_from_f64_lrint(0.0, 0.5 * scaled_spacing as f64);
                    l.a -= half;
                    l.b += half;
                }
            }

            let mut current_traced_polys: Vec<TracedPoly> = Vec::new();
            for polygon_slice in &polygon_sections_w_width {
                let mut used_segments = vec![false; polygon_slice.len()];
                for traced_poly in current_traced_polys.iter_mut() {
                    let low = *traced_poly.lows.last().unwrap();
                    let high = *traced_poly.highs.last().unwrap();
                    let candidates_begin = polygon_slice
                        .iter()
                        .position(|seg| seg.b.y > low.y)
                        .unwrap_or(polygon_slice.len());
                    let candidates_end = polygon_slice
                        .iter()
                        .position(|seg| seg.a.y > high.y)
                        .unwrap_or(polygon_slice.len());

                    let mut segment_added = false;
                    let mut candidate_idx = candidates_begin;
                    while candidate_idx < candidates_end && !segment_added {
                        if used_segments[candidate_idx] {
                            candidate_idx += 1;
                            continue;
                        }
                        // Upstream reads `candidates_begin`, not `candidate`; see
                        // the quirk note on this function.
                        let first = polygon_slice[candidates_begin];

                        if CONNECT_EXTRUSIONS
                            && (*traced_poly.lows.last().unwrap() - first.a)
                                .to_vec2d()
                                .squared_norm()
                                < squared_distance_limit_reconnection
                        {
                            traced_poly.lows.push(first.a);
                        } else {
                            let back = *traced_poly.lows.last().unwrap();
                            traced_poly.lows.push(back + Point::new(scaled_spacing / 2, 0));
                            traced_poly.lows.push(first.a - Point::new(scaled_spacing / 2, 0));
                            traced_poly.lows.push(first.a);
                        }

                        if CONNECT_EXTRUSIONS
                            && (*traced_poly.highs.last().unwrap() - first.b)
                                .to_vec2d()
                                .squared_norm()
                                < squared_distance_limit_reconnection
                        {
                            traced_poly.highs.push(first.b);
                        } else {
                            let back = *traced_poly.highs.last().unwrap();
                            traced_poly.highs.push(back + Point::new(scaled_spacing / 2, 0));
                            traced_poly
                                .highs
                                .push(first.b - Point::new(scaled_spacing / 2, 0));
                            traced_poly.highs.push(first.b);
                        }
                        segment_added = true;
                        if candidates_begin < used_segments.len() {
                            used_segments[candidates_begin] = true;
                        }
                        candidate_idx += 1;
                    }

                    if !segment_added {
                        // Zero or multiple overlapping segments. Resolving this is
                        // nontrivial, so we just close this polygon and maybe open
                        // several new ones. This will hopefully happen much less
                        // often.
                        let low_back = *traced_poly.lows.last().unwrap();
                        let high_back = *traced_poly.highs.last().unwrap();
                        traced_poly
                            .lows
                            .push(low_back + Point::new(scaled_spacing / 2, 0));
                        traced_poly
                            .highs
                            .push(high_back + Point::new(scaled_spacing / 2, 0));
                        let mut new_poly = std::mem::take(&mut traced_poly.lows);
                        new_poly.extend(traced_poly.highs.iter().rev().copied());
                        reconstructed_area.push(Polygon::from_points(new_poly));
                        traced_poly.lows.clear();
                        traced_poly.highs.clear();
                    }
                }

                current_traced_polys.retain(|tp| !tp.lows.is_empty());

                for (segment_idx, segment) in polygon_slice.iter().enumerate() {
                    if !used_segments[segment_idx] {
                        current_traced_polys.push(TracedPoly {
                            lows: vec![segment.a - Point::new(scaled_spacing / 2, 0), segment.a],
                            highs: vec![segment.b - Point::new(scaled_spacing / 2, 0), segment.b],
                        });
                    }
                }
            }

            // Add the polys that were not closed.
            for traced_poly in current_traced_polys.iter_mut() {
                let mut new_poly = std::mem::take(&mut traced_poly.lows);
                new_poly.extend(traced_poly.highs.iter().rev().copied());
                reconstructed_area.push(Polygon::from_points(new_poly));
            }
        }

        polygons_append(&mut normal_fill_areas, &reconstructed_area);
    }

    crate::polygon::polygons_rotate(&mut normal_fill_areas, -aligning_angle);

    // Do the split.
    let mut normal_fill_areas_ex = union_safety_offset_ex(&normal_fill_areas);
    let mut narrow_fill_areas = diff_ex(&fill.expolygons, &normal_fill_areas_ex, ApplySafetyOffset::No);

    // Merge the very small areas, smaller than a single line width, back into the
    // normal infill if they touch it.
    let mut iter = 0;
    while iter < narrow_fill_areas.len() {
        let shrunk_expoly = offset_ex(&narrow_fill_areas[iter], -scaled_spacing as f32 * 0.5);
        if shrunk_expoly.is_empty() {
            // Too small! Check whether it touches any normal infill.
            let expanded_expoly = offset_ex(&narrow_fill_areas[iter], scaled_spacing as f32 * 0.3);
            let normal_fill_area_clipped = clip_clipper_polygons_with_subject_bbox_expolygons(
                &normal_fill_areas_ex,
                &crate::expolygon::get_extents_expolygons(&expanded_expoly),
                // `get_entire_polygons` defaults to false upstream.
                false,
            );
            let touch_check =
                intersection_ex(&normal_fill_area_clipped, &expanded_expoly, ApplySafetyOffset::No);
            if !touch_check.is_empty() {
                normal_fill_areas_ex.push(narrow_fill_areas.remove(iter));
                continue;
            }
        }
        iter += 1;
    }

    if narrow_fill_areas.is_empty() {
        // No split needed.
        return;
    }

    // Expand the normal infills a little bit to avoid gaps between the normal and
    // the narrow infills.
    *normal_infill = intersection_ex(
        &offset_ex(&normal_fill_areas_ex, scaled_spacing as f32 * 0.1),
        &fill.expolygons,
        ApplySafetyOffset::No,
    );
    *narrow_infill = narrow_fill_areas;
}

// ---------------------------------------------------------------------------
// group_fills
// ---------------------------------------------------------------------------

/// `group_fills(const Layer&, LockRegionParam&)`.
///
/// `layer_regions` is `Layer::regions()`; `regions` is the `Print`'s region
/// table, indexed by `LayerRegion::print_object_region_id()`.
pub fn group_fills(
    layer_regions: &[LayerRegion],
    regions: &[PrintRegion],
    ctx: &FillContext<'_>,
    lock_param: &mut LockRegionParam,
) -> Vec<SurfaceFill> {
    let layer_ctx = ctx.layer_context();
    let object_config = ctx.object_config;

    // Fill in a map of a region & surface to SurfaceFillParams. Upstream uses a
    // `std::set<SurfaceFillParams>` keyed by `operator<`; here it is a Vec kept
    // sorted by `cmp_upstream`, which iterates in the same order and answers
    // `find` identically.
    let mut set_surface_params: Vec<SurfaceFillParams> = Vec::new();
    // `region_to_surface_params[region_id][surface_idx]` = index into
    // `set_surface_params`, or `None` for the surfaces that were skipped.
    let mut region_to_surface_params: Vec<Vec<Option<SurfaceFillParams>>> =
        vec![Vec::new(); layer_regions.len()];
    let mut has_internal_voids = false;

    // `std::map<Flow, ExPolygons>::find` / `insert`: `Flow::operator<` compares
    // `mm3_per_mm()` only, so two flows of equal cross-section are one key (the
    // first one inserted is kept), and the map iterates in ascending
    // `mm3_per_mm`. The list is kept sorted the same way.
    fn append_flow_param(params: &mut Vec<(Flow, ExPolygons)>, flow: Flow, exp: &ExPolygon) {
        let key = |f: &Flow| f.mm3_per_mm().unwrap_or(0.0);
        let k = key(&flow);
        let pos = params.partition_point(|(f, _)| key(f) < k);
        if pos < params.len() && k >= key(&params[pos].0) {
            params[pos].1.push(exp.clone());
        } else {
            params.insert(pos, (flow, vec![exp.clone()]));
        }
    }
    // `std::map<float, ExPolygons>`: ascending density.
    fn append_density_param(params: &mut Vec<(f32, ExPolygons)>, density: f32, exp: &ExPolygon) {
        let pos = params.partition_point(|(d, _)| *d < density);
        if pos < params.len() && density >= params[pos].0 {
            params[pos].1.push(exp.clone());
        } else {
            params.insert(pos, (density, vec![exp.clone()]));
        }
    }

    for (region_id, layerm) in layer_regions.iter().enumerate() {
        region_to_surface_params[region_id] = vec![None; layerm.fill_surfaces.surfaces.len()];
        let region = &regions[layerm.print_object_region_id()];
        let region_config = region.config();

        for (surface_idx, surface) in layerm.fill_surfaces.surfaces.iter().enumerate() {
            if surface.surface_type == SurfaceType::InternalVoid {
                has_internal_voids = true;
                continue;
            }
            let mut params = SurfaceFillParams {
                ..SurfaceFillParams::default()
            };
            let flow_role = if surface.is_top() {
                FlowRole::TopSolidInfill
            } else if surface.is_solid() {
                FlowRole::SolidInfill
            } else {
                FlowRole::Infill
            };
            let is_bridge = ctx.layer_id > 0 && surface.is_bridge();
            params.extruder = region.extruder(flow_role).unwrap_or(0);
            params.pattern = region_config.sparse_infill_pattern();
            params.density = region_config.sparse_infill_density() as f32;
            params.lateral_lattice_angle_1 = region_config.lateral_lattice_angle_1() as f32;
            params.lateral_lattice_angle_2 = region_config.lateral_lattice_angle_2() as f32;
            params.infill_overhang_angle = region_config.infill_overhang_angle() as f32;
            if params.pattern == InfillPattern::LockedZag {
                params.infill_lock_depth = scale_(region_config.infill_lock_depth()) as f32;
                params.skin_infill_depth = scale_(region_config.skin_infill_depth()) as f32;
            }
            if matches!(
                params.pattern,
                InfillPattern::CrossZag | InfillPattern::LockedZag | InfillPattern::ZigZag
            ) {
                params.symmetric_infill_y_axis = region_config.symmetric_infill_y_axis();
            }

            if surface.is_solid() {
                if surface.is_external() && !is_bridge {
                    if surface.is_top() {
                        params.pattern = region_config.top_surface_pattern();
                        params.density = region_config.top_surface_density() as f32;
                    } else {
                        // Surface is bottom.
                        params.pattern = region_config.bottom_surface_pattern();
                        params.density = region_config.bottom_surface_density() as f32;
                    }
                } else if surface.is_solid_infill() {
                    params.pattern = region_config.internal_solid_infill_pattern();
                    params.density = 100.0;
                } else {
                    params.pattern = if matches!(
                        region_config.top_surface_pattern(),
                        InfillPattern::Monotonic | InfillPattern::MonotonicLine
                    ) {
                        InfillPattern::Monotonic
                    } else {
                        InfillPattern::Rectilinear
                    };
                    params.density = 100.0;
                }
            } else if params.density <= 0.0 {
                continue;
            }

            params.extrusion_role = ExtrusionRole::InternalInfill;
            if is_bridge {
                params.extrusion_role = if surface.is_internal_bridge() {
                    ExtrusionRole::InternalBridgeInfill
                } else {
                    ExtrusionRole::BridgeInfill
                };
            } else if surface.is_solid() {
                params.extrusion_role = if surface.is_top() {
                    ExtrusionRole::TopSolidInfill
                } else if surface.is_bottom() {
                    ExtrusionRole::BottomSurface
                } else {
                    ExtrusionRole::SolidInfill
                };
            }
            // Orca: apply fill multiline only for sparse infill.
            params.multiline = if params.extrusion_role == ExtrusionRole::InternalInfill {
                region_config.fill_multiline()
            } else {
                1
            };

            if params.extrusion_role == ExtrusionRole::InternalInfill {
                params.angle = ctx.infill_rotation_angle(
                    region_config.infill_direction(),
                    region_config.sparse_infill_rotate_template(),
                ) as f32;
                params.is_using_template_angle = !region_config.sparse_infill_rotate_template().is_empty();
            } else {
                params.angle = ctx.infill_rotation_angle(
                    region_config.solid_infill_direction(),
                    region_config.solid_infill_rotate_template(),
                ) as f32;
                params.is_using_template_angle = !region_config.solid_infill_rotate_template().is_empty();
            }
            params.bridge_angle = surface.bridge_angle as f32;

            if region_config.align_infill_direction_to_model() {
                params.angle += object_trafo_rotation_z(&ctx.object_trafo);
            }

            // Calculate the actual flow we'll be using for this infill.
            params.bridge = is_bridge || use_bridge_flow(params.pattern);
            let is_thick_bridge = surface.is_bridge()
                && if surface.is_internal_bridge() {
                    object_config.thick_internal_bridges()
                } else {
                    object_config.thick_bridges()
                };
            let flow = if params.bridge {
                // Orca: enable thick bridge based on config.
                layerm.bridging_flow(region, &layer_ctx, flow_role, is_thick_bridge)
            } else {
                let h = if surface.thickness == -1.0 {
                    ctx.height
                } else {
                    surface.thickness
                };
                layerm.flow_at_height(region, &layer_ctx, flow_role, h)
            };
            let Ok(flow) = flow else { continue };
            params.flow = flow;

            // record speed params
            if !params.bridge {
                if params.extrusion_role == ExtrusionRole::InternalInfill {
                    params.sparse_infill_speed = region_config.sparse_infill_speed() as f32;
                } else if params.extrusion_role == ExtrusionRole::TopSolidInfill {
                    params.top_surface_speed = region_config.top_surface_speed() as f32;
                } else if params.extrusion_role == ExtrusionRole::SolidInfill {
                    params.solid_infill_speed = region_config.internal_solid_infill_speed() as f32;
                }
            }

            // Calculate flow spacing for infill pattern generation.
            if surface.is_solid() || is_bridge {
                params.spacing = params.flow.spacing() as CoordF;
                // Don't limit the anchor length for solid or bridging infill.
                params.anchor_length = 1000.0;
                params.anchor_length_max = 1000.0;
            } else {
                // Internal infill. The infill line spacing is calculated
                // independently of the current layer height and 1st layer
                // status, so that internal infill is aligned over all layers of
                // the current region.
                let spacing_flow = region.flow(
                    ctx.print_config,
                    object_config,
                    FlowRole::Infill,
                    object_config.layer_height(),
                    false,
                );
                let Ok(spacing_flow) = spacing_flow else {
                    continue;
                };
                params.spacing = spacing_flow.spacing() as CoordF;
                // Anchor a sparse infill to the inner perimeters.
                let anchor = region_config.infill_anchor();
                params.anchor_length = if anchor.percent {
                    (anchor.value * 0.01 * params.spacing) as f32
                } else {
                    anchor.value as f32
                };
                let anchor_max = region_config.infill_anchor_max();
                params.anchor_length_max = if anchor_max.percent {
                    (anchor_max.value * 0.01 * params.spacing) as f32
                } else {
                    anchor_max.value as f32
                };
                params.anchor_length = params.anchor_length.min(params.anchor_length_max);
            }

            // get locked region param
            if params.pattern == InfillPattern::LockedZag {
                let nozzle_diameter = ctx
                    .print_config
                    .nozzle_diameter()
                    .get(params.extruder.saturating_sub(1) as usize)
                    .copied()
                    .unwrap_or(0.4) as f32;
                let h = if surface.thickness == -1.0 {
                    ctx.height
                } else {
                    surface.thickness
                } as f32;
                let skin_flow = if params.bridge {
                    Ok(params.flow)
                } else {
                    Flow::new_from_config_width(
                        flow_role,
                        region_config.skin_infill_line_width(),
                        nozzle_diameter,
                        h,
                    )
                };
                if let Ok(skin_flow) = skin_flow {
                    append_flow_param(&mut lock_param.skin_flow_params, skin_flow, &surface.expolygon);
                }
                let skeleton_flow = if params.bridge {
                    Ok(params.flow)
                } else {
                    Flow::new_from_config_width(
                        flow_role,
                        region_config.skeleton_infill_line_width(),
                        nozzle_diameter,
                        h,
                    )
                };
                if let Ok(skeleton_flow) = skeleton_flow {
                    append_flow_param(
                        &mut lock_param.skeleton_flow_params,
                        skeleton_flow,
                        &surface.expolygon,
                    );
                }
                append_density_param(
                    &mut lock_param.skin_density_params,
                    (0.01 * region_config.skin_infill_density()) as f32,
                    &surface.expolygon,
                );
                append_density_param(
                    &mut lock_param.skeleton_density_params,
                    (0.01 * region_config.skeleton_infill_density()) as f32,
                    &surface.expolygon,
                );
            }

            // `set_surface_params.insert(params)`, keyed by `operator<`. An
            // insert shifts every position to its right, so the key itself is
            // recorded per surface and resolved once the set is final; storing
            // the position at insert time would dangle.
            if let Err(insert_at) = set_surface_params.binary_search_by(|probe| probe.cmp_upstream(&params)) {
                set_surface_params.insert(insert_at, params.clone());
            }
            region_to_surface_params[region_id][surface_idx] = Some(params);
        }
    }

    let mut surface_fills: Vec<SurfaceFill> = Vec::with_capacity(set_surface_params.len());
    for (i, params) in set_surface_params.iter().enumerate() {
        let mut p = params.clone();
        p.idx = i;
        surface_fills.push(SurfaceFill::new(p));
    }

    for (region_id, layerm) in layer_regions.iter().enumerate() {
        for (surface_idx, surface) in layerm.fill_surfaces.surfaces.iter().enumerate() {
            if surface.surface_type == SurfaceType::InternalVoid {
                continue;
            }
            let Some(key) = region_to_surface_params[region_id][surface_idx].as_ref() else {
                continue;
            };
            let Ok(idx) = set_surface_params.binary_search_by(|probe| probe.cmp_upstream(key)) else {
                continue;
            };
            let fill = &mut surface_fills[idx];
            if fill.region_id == usize::MAX {
                fill.region_id = region_id;
                fill.surface = surface.clone();
                let ex = std::mem::take(&mut fill.surface.expolygon);
                fill.expolygons.push(ex);
                // BBS
                fill.region_id_group.push(region_id);
                fill.no_overlap_expolygons = layerm.fill_no_overlap_expolygons.clone();
            } else {
                fill.expolygons.push(surface.expolygon.clone());
                // BBS
                if !fill.region_id_group.contains(&region_id) {
                    fill.region_id_group.push(region_id);
                    fill.no_overlap_expolygons =
                        union_ex_two(&fill.no_overlap_expolygons, &layerm.fill_no_overlap_expolygons);
                }
            }
        }
    }

    {
        let mut all_polygons = Polygons::new();
        let n = surface_fills.len();
        for i in 0..n {
            if surface_fills[i].expolygons.is_empty() {
                continue;
            }
            if surface_fills[i].expolygons.len() > 1 || !all_polygons.is_empty() {
                let polys =
                    expolygon::to_polygons_expolygons(&std::mem::take(&mut surface_fills[i].expolygons));
                // Make a union of polygons, use a safety offset, subtract the
                // preceding polygons. Bridges are processed first (see
                // `SurfaceFillParams::cmp_upstream`).
                surface_fills[i].expolygons = if all_polygons.is_empty() {
                    union_safety_offset_ex(&polys)
                } else {
                    diff_ex(&polys, &all_polygons, ApplySafetyOffset::Yes)
                };
                polygons_append(&mut all_polygons, &polys);
            } else if i + 1 != n {
                polygons_append(
                    &mut all_polygons,
                    &expolygon::to_polygons_expolygons(&surface_fills[i].expolygons),
                );
            }
        }
    }

    // We need to detect any narrow surfaces that might collapse when adding
    // spacing below. Such narrow surfaces are often generated in sloping walls
    // by `bridge_over_infill()` and `combine_infill()` as a result of the
    // subtraction of the combinable area from the layer infill area, which
    // leaves small areas near the perimeters. We grow such regions by
    // overlapping them with the void (if any).
    if has_internal_voids {
        let mut distance_between_surfaces: CoordT = 0;
        let mut surfaces_polygons = Polygons::new();
        let mut voids = Polygons::new();
        let mut region_internal_infill: Option<usize> = None;
        let mut region_solid_infill: Option<usize> = None;
        let mut region_some_infill: Option<usize> = None;
        for surface_fill in surface_fills.iter() {
            if surface_fill.expolygons.is_empty() {
                continue;
            }
            distance_between_surfaces =
                distance_between_surfaces.max(surface_fill.params.flow.scaled_spacing());
            let target = if surface_fill.surface.surface_type == SurfaceType::InternalVoid {
                &mut voids
            } else {
                &mut surfaces_polygons
            };
            polygons_append(
                target,
                &expolygon::to_polygons_expolygons(&surface_fill.expolygons),
            );
            if surface_fill.surface.surface_type == SurfaceType::InternalSolid {
                region_internal_infill = Some(surface_fill.region_id);
            }
            if surface_fill.surface.is_solid() {
                region_solid_infill = Some(surface_fill.region_id);
            }
            if surface_fill.surface.surface_type != SurfaceType::InternalVoid {
                region_some_infill = Some(surface_fill.region_id);
            }
        }
        if !voids.is_empty() && !surfaces_polygons.is_empty() {
            // First clip the voids by the printing polygons, as the voids were
            // ignored by the loop above during mutual clipping.
            let voids = diff(&voids, &surfaces_polygons, ApplySafetyOffset::No);
            // Corners of infill regions which would not be filled with an
            // extrusion path with a radius of distance_between_surfaces/2.
            let collapsed = diff(
                &surfaces_polygons,
                &opening(
                    &surfaces_polygons,
                    (distance_between_surfaces / 2) as f32,
                    (distance_between_surfaces / 2) as f32 + crate::clipper_utils::CLIPPER_SAFETY_OFFSET,
                    DEFAULT_JOIN_TYPE,
                    DEFAULT_MITER_LIMIT,
                ),
                ApplySafetyOffset::No,
            );
            // FIXME (upstream): why are the voids added to `collapsed` here?
            // (the `polygons_append(voids, collapsed)` is commented out upstream)
            let mut extensions = intersection_ex(
                &expand(&collapsed, distance_between_surfaces as f32),
                &voids,
                ApplySafetyOffset::Yes,
            );
            // Now find an internal infill SurfaceFill to add these extrusions to.
            let region_id = region_internal_infill
                .or(region_solid_infill)
                .or(region_some_infill)
                .unwrap_or(0);
            let layerm = &layer_regions[region_id];
            let region = &regions[layerm.print_object_region_id()];
            let internal_solid_fill = surface_fills.iter().position(|sf| {
                sf.surface.surface_type == SurfaceType::InternalSolid
                    && (ctx.height - sf.params.flow.height() as CoordF).abs() < EPSILON
            });
            match internal_solid_fill {
                None => {
                    // Produce another solid fill.
                    let region_config = region.config();
                    let top_pattern = region_config.top_surface_pattern();
                    let mut params = SurfaceFillParams {
                        extruder: region.extruder(FlowRole::SolidInfill).unwrap_or(0),
                        pattern: if matches!(
                            top_pattern,
                            InfillPattern::Monotonic | InfillPattern::MonotonicLine
                        ) {
                            top_pattern
                        } else {
                            InfillPattern::Rectilinear
                        },
                        density: 100.0,
                        extrusion_role: ExtrusionRole::SolidInfill,
                        angle: ctx.infill_rotation_angle(
                            region_config.solid_infill_direction(),
                            region_config.solid_infill_rotate_template(),
                        ) as f32,
                        is_using_template_angle: !region_config.solid_infill_rotate_template().is_empty(),
                        ..SurfaceFillParams::default()
                    };
                    if let Ok(flow) = layerm.flow(region, &layer_ctx, FlowRole::SolidInfill) {
                        params.flow = flow;
                        params.spacing = flow.spacing() as CoordF;
                        let mut sf = SurfaceFill::new(params);
                        sf.surface.surface_type = SurfaceType::InternalSolid;
                        sf.surface.thickness = ctx.height;
                        sf.expolygons = extensions;
                        surface_fills.push(sf);
                    }
                }
                Some(i) => {
                    extensions.append(&mut surface_fills[i].expolygons);
                    surface_fills[i].expolygons = union_ex(&extensions);
                }
            }
        }
    }

    // BBS: detect narrow internal solid infill areas and use the
    // ipConcentricInternal pattern instead. See [`split_solid_surface`] for why
    // this currently never fires.
    if object_config.detect_narrow_internal_solid_infill() {
        let surface_fills_size = surface_fills.len();
        for i in 0..surface_fills_size {
            if surface_fills[i].surface.surface_type != SurfaceType::InternalSolid {
                continue;
            }
            let mut normal_infill = ExPolygons::new();
            let mut narrow_infill = ExPolygons::new();
            split_solid_surface(
                ctx.layer_id,
                &surface_fills[i],
                &mut normal_infill,
                &mut narrow_infill,
            );
            if narrow_infill.is_empty() {
                // BBS: has no narrow expolygon.
                continue;
            } else if normal_infill.is_empty() {
                // BBS: all expolygons are narrow, directly change the pattern.
                surface_fills[i].params.pattern = InfillPattern::ConcentricInternal;
            } else {
                // BBS: some expolygons are narrow: split and rearrange.
                let mut params = surface_fills[i].params.clone();
                params.pattern = InfillPattern::ConcentricInternal;
                let mut sf = SurfaceFill::new(params);
                sf.region_id = surface_fills[i].region_id;
                sf.surface.surface_type = SurfaceType::InternalSolid;
                sf.surface.thickness = surface_fills[i].surface.thickness;
                sf.region_id_group = surface_fills[i].region_id_group.clone();
                sf.no_overlap_expolygons = surface_fills[i].no_overlap_expolygons.clone();
                sf.expolygons = narrow_infill;
                surface_fills.push(sf);
                surface_fills[i].expolygons = normal_infill;
            }
        }
    }

    surface_fills
}

// ---------------------------------------------------------------------------
// make_fill: the body of Layer::make_fills
// ---------------------------------------------------------------------------

/// `Layer::make_fills(adaptive_fill_octree, support_fill_octree, lightning_generator)`.
///
/// Returns one [`ExtrusionEntities`] per entry of `layer_regions`, in the same
/// order, holding what upstream appends to `LayerRegion::fills.entities`. The
/// caller (`Layer::make_fills`) clears `fills` first and then extends each
/// region's collection with its vector, followed by [`append_thin_fills`].
///
/// The octree / lightning-generator arguments are omitted: both generators are
/// deferred (see [`super::fill_adaptive`] and [`super::lightning`]), and neither
/// type exists to pass yet. When they land, they join [`FillContext`].
pub fn make_fill(
    layer_regions: &[LayerRegion],
    regions: &[PrintRegion],
    bbox: &BoundingBox,
    ctx: &FillContext<'_>,
) -> Vec<ExtrusionEntities> {
    let mut out: Vec<ExtrusionEntities> = vec![ExtrusionEntities::new(); layer_regions.len()];
    let mut lock_param = LockRegionParam::default();
    let mut surface_fills = group_fills(layer_regions, regions, ctx, &mut lock_param);
    let resolution = ctx.print_config.resolution();

    for surface_fill in surface_fills.iter_mut() {
        // Upstream indexes `m_regions[surface_fill.region_id]` unconditionally.
        // `group_fills`'s "produce another solid fill" branch (the internal-void
        // extension) pushes a `SurfaceFill` whose `region_id` is still
        // `size_t(-1)`, so that indexing is out of bounds whenever that branch
        // fires — a latent upstream bug rather than a deliberate behaviour.
        // Skipping such a fill is the only defined thing to do; it also cannot
        // change the output of any input where upstream does not already have
        // undefined behaviour.
        if surface_fill.region_id >= layer_regions.len() {
            continue;
        }
        // Create the filler object.
        let Some(mut f) = new_from_type(surface_fill.params.pattern) else {
            continue;
        };
        {
            let base = f.base_mut();
            base.set_bounding_box(bbox);
            base.layer_id = ctx.layer_id;
            base.z = ctx.print_z;
            base.angle = surface_fill.params.angle;
            base.is_using_template_angle = surface_fill.params.is_using_template_angle;
            base.print_config = Some(ctx.print_config);
            base.print_object_config = Some(ctx.object_config);
        }
        // `f->adapt_fill_octree = (pattern == ipSupportCubic) ? support_fill_octree
        // : adaptive_fill_octree;` followed by the `ipLightning` cast.
        f.set_adaptive_octree(if surface_fill.params.pattern == InfillPattern::SupportCubic {
            ctx.object_fill_data.support_fill_octree
        } else {
            ctx.object_fill_data.adaptive_fill_octree
        });
        if surface_fill.params.pattern == InfillPattern::Lightning {
            f.set_lightning_generator(ctx.object_fill_data.lightning_generator);
        }

        // Calculate flow spacing for infill pattern generation.
        let using_internal_flow = !surface_fill.surface.is_solid() && !surface_fill.params.bridge;
        let mut link_max_length = 0.0f64;
        if !surface_fill.params.bridge && surface_fill.params.density > 80.0 {
            // 80%
            link_max_length = 3.0 * f.base().spacing;
        }

        let layerm = &layer_regions[surface_fill.region_id];
        let region = &regions[layerm.print_object_region_id()];
        let region_config = region.config();

        {
            let base = f.base_mut();
            // Maximum length of the perimeter segment linking two infill lines.
            base.link_max_length = scale_(link_max_length) as CoordT;
            // Used by the concentric infill pattern to clip the loops to create
            // extrusion paths.
            base.loop_clipping = scale_(
                region_config
                    .seam_gap()
                    .get_abs_value(surface_fill.params.flow.nozzle_diameter() as f64),
            ) as CoordT;
        }

        // Apply half spacing using this flow's own spacing and generate infill.
        let mut params = FillParams {
            density: fill_density_from_percent(surface_fill.params.density),
            multiline: surface_fill.params.multiline,
            // `surface_fill.params.dont_adjust` upstream, commented out there too.
            dont_adjust: false,
            anchor_length: surface_fill.params.anchor_length,
            anchor_length_max: surface_fill.params.anchor_length_max,
            resolution,
            use_arachne: matches!(
                surface_fill.params.pattern,
                InfillPattern::Concentric | InfillPattern::ConcentricInternal
            ),
            layer_height: ctx.height,
            lateral_lattice_angle_1: surface_fill.params.lateral_lattice_angle_1 as CoordF,
            lateral_lattice_angle_2: surface_fill.params.lateral_lattice_angle_2 as CoordF,
            infill_overhang_angle: surface_fill.params.infill_overhang_angle,
            // BBS
            flow: surface_fill.params.flow,
            extrusion_role: surface_fill.params.extrusion_role,
            using_internal_flow,
            no_extrusion_overlap: surface_fill.params.overlap as f32,
            config: Some(region_config),
            pattern: surface_fill.params.pattern,
            ..FillParams::default()
        };

        if surface_fill.params.pattern == InfillPattern::LockedZag {
            params.locked_zag = true;
            params.infill_lock_depth = surface_fill.params.infill_lock_depth;
            params.skin_infill_depth = surface_fill.params.skin_infill_depth;
            f.set_lock_region_param(&lock_param);
        }
        if matches!(
            surface_fill.params.pattern,
            InfillPattern::CrossZag | InfillPattern::LockedZag
        ) {
            let layer_id = ctx.layer_id;
            // `float horiz_move -= scale_(...) * (layer_id / 2)`: the product is a
            // double and the compound assignment narrows only the result.
            let shift = scale_(region_config.infill_shift_step()) * (layer_id / 2) as f64;
            if layer_id % 2 == 0 {
                params.horiz_move = (params.horiz_move as f64 - shift) as f32;
            } else {
                params.horiz_move = (params.horiz_move as f64 + shift) as f32;
            }
            params.symmetric_infill_y_axis = surface_fill.params.symmetric_infill_y_axis;
        }
        if surface_fill.params.pattern == InfillPattern::Grid {
            params.can_reverse = false;
        }

        let expolygons = std::mem::take(&mut surface_fill.expolygons);
        for mut expoly in expolygons {
            f.base_mut().no_overlap_expolygons = intersection_ex(
                &surface_fill.no_overlap_expolygons,
                std::slice::from_ref(&expoly),
                ApplySafetyOffset::Yes,
            );
            if params.symmetric_infill_y_axis {
                params.symmetric_y_axis = f.base().extended_object_bounding_box().center().x;
                expoly.symmetric_y(params.symmetric_y_axis);
            }

            // Spacing is modified by the filler to indicate adjustments. Reset
            // it for each expolygon.
            f.base_mut().spacing = surface_fill.params.spacing;
            surface_fill.surface.expolygon = expoly;

            if surface_fill.params.bridge
                && surface_fill.surface.is_external()
                && surface_fill.params.density > 99.0
            {
                // `bridge_density.get_abs_value(1.0)` = `1.0 * value / 100` (Config.hpp:1154).
                params.density = (1.0 * region_config.bridge_density() / 100.0) as f32;
                params.dont_adjust = true;
            }
            if surface_fill.surface.is_internal_bridge() {
                params.density = (1.0 * ctx.object_config.internal_bridge_density() / 100.0) as f32;
                params.dont_adjust = true;
            }
            // BBS: make fill
            f.fill_surface_extrusion(&surface_fill.surface, &params, &mut out[surface_fill.region_id]);
        }
    }

    out
}

/// `Layer::generate_sparse_infill_polylines_for_anchoring(adaptive_fill_octree,
/// support_fill_octree, lightning_generator)`.
///
/// A trimmed copy of [`make_fill`] that keeps the *polylines* of the sparse
/// (`stInternal`) fills instead of turning them into extrusions.
/// `PrintObject::bridge_over_infill` calls it on the layer *below* a bridge
/// candidate and uses the result as the anchor set: the sparse infill lines the
/// bridge can be pinned to.
///
/// Differences from `make_fill`, all upstream:
///
/// * only `stInternal` surface fills are visited;
/// * `ipCount`, `ipSupportBase` and `ipConcentricInternal` are skipped. The
///   remaining patterns are enumerated in a `switch` whose arms all `break`, and
///   `ipQuarterCubic` is absent from that enumeration — with no `default` label
///   it simply falls out of the `switch` and is processed like the rest;
/// * `layer_id` is the *raft-corrected* index `this->id() - get_layer(0)->id()`,
///   not `Layer::id()`;
/// * `FillParams` is left at its defaults except for the eleven fields set here,
///   so `use_arachne` is `false` even for the concentric patterns and `flow`,
///   `extrusion_role` and `config` stay unset (nothing on the `fill_surface`
///   path reads them);
/// * `Fill::no_overlap_expolygons` is not populated.
///
/// `InfillFailedException` is swallowed per expolygon upstream; the Rust
/// `fill_surface` reports a failure by returning no polylines, so there is
/// nothing to catch.
///
/// The octrees and the lightning generator arrive through
/// [`FillContext::object_fill_data`], exactly as upstream's three raw pointer
/// arguments do.
pub fn generate_sparse_infill_polylines_for_anchoring(
    layer_regions: &[LayerRegion],
    regions: &[PrintRegion],
    bbox: &BoundingBox,
    ctx: &FillContext<'_>,
    first_layer_id: usize,
) -> Polylines {
    let mut lock_param = LockRegionParam::default();
    let mut surface_fills = group_fills(layer_regions, regions, ctx, &mut lock_param);
    let resolution = ctx.print_config.resolution();

    let mut sparse_infill_polylines = Polylines::new();

    for surface_fill in surface_fills.iter_mut() {
        if surface_fill.surface.surface_type != SurfaceType::Internal {
            continue;
        }
        match surface_fill.params.pattern {
            InfillPattern::Count | InfillPattern::SupportBase | InfillPattern::ConcentricInternal => continue,
            _ => {}
        }
        // See the `region_id == size_t(-1)` note in `make_fill`.
        if surface_fill.region_id >= layer_regions.len() {
            continue;
        }

        // Create the filler object.
        let Some(mut f) = new_from_type(surface_fill.params.pattern) else {
            continue;
        };
        {
            let base = f.base_mut();
            base.set_bounding_box(bbox);
            // We need to subtract raft layers.
            base.layer_id = ctx.layer_id - first_layer_id;
            base.z = ctx.print_z;
            base.angle = surface_fill.params.angle;
            base.is_using_template_angle = surface_fill.params.is_using_template_angle;
            base.print_config = Some(ctx.print_config);
            base.print_object_config = Some(ctx.object_config);
        }
        // `f->adapt_fill_octree = ...` and the `ipLightning` cast, as in
        // `make_fill`.
        f.set_adaptive_octree(if surface_fill.params.pattern == InfillPattern::SupportCubic {
            ctx.object_fill_data.support_fill_octree
        } else {
            ctx.object_fill_data.adaptive_fill_octree
        });
        if surface_fill.params.pattern == InfillPattern::Lightning {
            f.set_lightning_generator(ctx.object_fill_data.lightning_generator);
        }

        // Calculate flow spacing for infill pattern generation.
        let mut link_max_length = 0.0f64;
        if !surface_fill.params.bridge && surface_fill.params.density > 80.0 {
            // 80%
            link_max_length = 3.0 * f.base().spacing;
        }

        let layerm = &layer_regions[surface_fill.region_id];
        let region_config = regions[layerm.print_object_region_id()].config();
        {
            let base = f.base_mut();
            // Maximum length of the perimeter segment linking two infill lines.
            base.link_max_length = scale_(link_max_length) as CoordT;
            // Used by the concentric infill pattern to clip the loops to create
            // extrusion paths.
            base.loop_clipping = scale_(
                region_config
                    .seam_gap()
                    .get_abs_value(surface_fill.params.flow.nozzle_diameter() as f64),
            ) as CoordT;
        }

        // Apply half spacing using this flow's own spacing and generate infill.
        let params = FillParams {
            density: fill_density_from_percent(surface_fill.params.density),
            dont_adjust: false,
            anchor_length: surface_fill.params.anchor_length,
            anchor_length_max: surface_fill.params.anchor_length_max,
            resolution,
            use_arachne: false,
            layer_height: ctx.height,
            lateral_lattice_angle_1: surface_fill.params.lateral_lattice_angle_1 as CoordF,
            lateral_lattice_angle_2: surface_fill.params.lateral_lattice_angle_2 as CoordF,
            infill_overhang_angle: surface_fill.params.infill_overhang_angle,
            multiline: surface_fill.params.multiline,
            ..FillParams::default()
        };

        let expolygons = std::mem::take(&mut surface_fill.expolygons);
        for expoly in expolygons {
            // Spacing is modified by the filler to indicate adjustments. Reset
            // it for each expolygon.
            f.base_mut().spacing = surface_fill.params.spacing;
            surface_fill.surface.expolygon = expoly;
            let polylines = f.fill_surface(&surface_fill.surface, &params);
            sparse_infill_polylines.extend(polylines);
        }
    }

    sparse_infill_polylines
}

/// The tail of `Layer::make_fills`: unpack each region's thin fills into their
/// own single-entity collections and append them to that region's `fills`.
///
/// Upstream's comment asks why the paths are unpacked; the answer is that the
/// G-code generator asserts every entry of `LayerRegion::fills` is an
/// `ExtrusionEntityCollection`.
pub fn append_thin_fills(thin_fills: &ExtrusionEntityCollection, fills: &mut ExtrusionEntities) {
    for thin_fill in &thin_fills.entities {
        let mut collection = ExtrusionEntityCollection::new();
        collection.entities.push(thin_fill.clone());
        fills.push(ExtrusionEntity::Collection(collection));
    }
}

// ---------------------------------------------------------------------------
// make_ironing
// ---------------------------------------------------------------------------

/// `Layer::make_ironing()`'s `IroningParams`.
///
/// `layerm` upstream is a `LayerRegion*`; here it is the index of that region
/// inside `layer_regions`.
#[derive(Debug, Clone, Copy, PartialEq)]
struct IroningParams {
    pattern: InfillPattern,
    extruder: i32,
    just_infill: bool,
    /// Spacing of the ironing lines, also used to calculate the extrusion flow.
    line_spacing: CoordF,
    /// Height of the extrusion, used to calculate the extrusion flow.
    height: CoordF,
    speed: CoordF,
    angle: CoordF,
    is_using_template_angle: bool,
    inset: CoordF,
    layerm: usize,
}

impl IroningParams {
    /// `IroningParams::operator<`.
    ///
    /// Preserved quirk: neither `pattern` nor `layerm` is part of the ordering,
    /// although `operator==` *does* compare `pattern`. `std::sort` therefore
    /// groups by everything except the pattern, and the `ironing_params ==
    /// by_extruder[j]` run-detection inside [`make_ironing`] then splits a run
    /// again wherever the pattern differs — so two regions that agree on
    /// everything but the pattern land adjacent but are ironed separately.
    fn cmp_upstream(&self, rhs: &Self) -> Ordering {
        macro_rules! step {
            ($e:expr) => {
                match cmp_f($e(self), $e(rhs)) {
                    Ordering::Equal => {}
                    o => return o,
                }
            };
        }
        step!(|s: &Self| s.extruder);
        step!(|s: &Self| s.just_infill);
        step!(|s: &Self| s.line_spacing);
        step!(|s: &Self| s.height);
        step!(|s: &Self| s.speed);
        step!(|s: &Self| s.angle);
        step!(|s: &Self| s.is_using_template_angle);
        step!(|s: &Self| s.inset);
        Ordering::Equal
    }

    /// `IroningParams::operator==`.
    fn eq_upstream(&self, rhs: &Self) -> bool {
        self.extruder == rhs.extruder
            && self.just_infill == rhs.just_infill
            && self.line_spacing == rhs.line_spacing
            && self.height == rhs.height
            && self.speed == rhs.speed
            && self.angle == rhs.angle
            && self.is_using_template_angle == rhs.is_using_template_angle
            && self.pattern == rhs.pattern
            && self.inset == rhs.inset
    }
}

/// `Layer::make_ironing()`: create ironing extrusions over the top surfaces.
///
/// `LayerRegion::slices` contains surfaces marked with `SurfaceType`; here we
/// collect the top surfaces extruded with the same extruder, because a surface
/// is ironed with the same extruder so as not to contaminate the print with
/// another material leaking from the nozzle.
///
/// Returns one [`ExtrusionEntities`] per entry of `layer_regions`, to be
/// appended to that region's `fills` — the same convention as [`make_fill`].
/// `lslices` is `Layer::lslices`, and `upper_layer_exists` is
/// `layer->upper_layer != nullptr` (only `IroningType::TopmostOnly` reads it).
pub fn make_ironing(
    layer_regions: &[LayerRegion],
    regions: &[PrintRegion],
    lslices: &ExPolygons,
    bbox: &BoundingBox,
    upper_layer_exists: bool,
    ctx: &FillContext<'_>,
) -> Vec<ExtrusionEntities> {
    use crate::extrusion_entity::extrusion_entities_append_paths;
    use crate::print_config::IroningType;

    let mut out: Vec<ExtrusionEntities> = vec![ExtrusionEntities::new(); layer_regions.len()];
    let mut by_extruder: Vec<IroningParams> = Vec::new();
    let default_layer_height = ctx.object_config.layer_height();
    let spiral_mode = ctx.print_config.spiral_mode();

    // First classify the regions based on the extruder used.
    for (region_id, layerm) in layer_regions.iter().enumerate() {
        if layerm.slices.surfaces.is_empty() {
            continue;
        }
        let config = regions[layerm.print_object_region_id()].config();
        let ironing_type = config.ironing_type();
        let mut extruder = -1;
        if ironing_type != IroningType::NoIroning
            && (ironing_type == IroningType::AllSolid
                || ((config.top_shell_layers() > 0 || (spiral_mode && config.bottom_shell_layers() > 1))
                    && (ironing_type == IroningType::TopSurfaces
                        || (ironing_type == IroningType::TopmostOnly && !upper_layer_exists))))
        {
            // Both branches of upstream's `wall_filament == solid_infill_filament
            // || wall_loops == 0` test assign the same value; the comments say
            // one irons the whole face and the other just the infill, but the
            // code does not distinguish them (and `just_infill` is a documented
            // upstream TODO). Kept as the one assignment it actually is.
            extruder = config.solid_infill_filament();
        }
        if extruder != -1 {
            by_extruder.push(IroningParams {
                // TODO (upstream): `just_infill` is currently not used.
                just_infill: false,
                line_spacing: config.ironing_spacing(),
                inset: config.ironing_inset(),
                height: default_layer_height * 0.01 * config.ironing_flow(),
                speed: config.ironing_speed(),
                angle: ctx.infill_rotation_angle(
                    config.solid_infill_direction(),
                    config.solid_infill_rotate_template(),
                ) + config.ironing_angle() * std::f64::consts::PI / 180.0,
                is_using_template_angle: !config.solid_infill_rotate_template().is_empty(),
                pattern: config.ironing_pattern(),
                extruder,
                layerm: region_id,
            });
        }
    }
    // `std::sort(by_extruder)` on `IroningParams::operator<` (Fill.cpp:1575).
    // The comparator ignores `pattern` and `layerm`, so two regions that agree
    // on everything else tie, and the order decides which region's `fills` the
    // ironing collection lands in and - because the `ironing_params ==
    // by_extruder[j]` run detection splits on `pattern` - where the runs break.
    // `msvc_sort_by` leaves the ties where the Windows build of OrcaSlicer 2.3.2
    // leaves them. No corpus case can arbitrate it: all 56 record
    // `ironing_type = no ironing`, so `by_extruder` is empty in every one.
    crate::algorithm::msvc_sort::msvc_sort_by(&mut by_extruder, |l, r| l.cmp_upstream(r) == Ordering::Less);

    let fill_params = FillParams {
        density: 1.0,
        monotonic: true,
        ..FillParams::default()
    };
    let mut f_pattern = InfillPattern::Rectilinear;
    let mut f = match new_from_type(f_pattern) {
        Some(f) => f,
        None => return out,
    };
    {
        let base = f.base_mut();
        base.set_bounding_box(bbox);
        base.layer_id = ctx.layer_id;
        base.z = ctx.print_z;
        base.overlap = 0.0;
    }

    let mut i = 0usize;
    while i < by_extruder.len() {
        let ironing_params = by_extruder[i];
        // Create the filler object.
        if f_pattern != ironing_params.pattern {
            f_pattern = ironing_params.pattern;
            f = match new_from_type(f_pattern) {
                Some(f) => f,
                None => break,
            };
            let base = f.base_mut();
            base.set_bounding_box(bbox);
            base.layer_id = ctx.layer_id;
            base.z = ctx.print_z;
            base.overlap = 0.0;
        }

        // Find the span of regions equivalent to this ironing operation.
        let mut j = i + 1;
        while j < by_extruder.len() && ironing_params.eq_upstream(&by_extruder[j]) {
            j += 1;
        }

        // Create the ironing extrusions for regions <i, j).
        let nozzle_dmr = ctx
            .print_config
            .nozzle_diameter()
            .get((ironing_params.extruder - 1).max(0) as usize)
            .copied()
            .unwrap_or(0.4);
        let ironing_areas: ExPolygons = if ironing_params.just_infill {
            // TODO (upstream): `just_infill` is currently not used.
            ExPolygons::new()
        } else {
            // Infill and perimeter. Merge the top surfaces with the same ironing
            // parameters.
            let mut polys = Polygons::new();
            let mut infills = Polygons::new();
            for k in i..j {
                let p = &by_extruder[k];
                let layerm = &layer_regions[p.layerm];
                let region_config = regions[layerm.print_object_region_id()].config();
                let iron_everything = region_config.ironing_type() == IroningType::AllSolid;
                let mut iron_completely = iron_everything;
                if iron_everything {
                    // Check whether there is any non-solid hole in the regions.
                    let internal_infill_solid = region_config.sparse_infill_density() > 95.0;
                    for surface in &layerm.fill_surfaces.surfaces {
                        if (!internal_infill_solid && surface.surface_type == SurfaceType::Internal)
                            || surface.surface_type == SurfaceType::InternalBridge
                            || surface.surface_type == SurfaceType::InternalVoid
                        {
                            // Some fill region is not quite solid. Don't iron
                            // over the whole surface.
                            iron_completely = false;
                            break;
                        }
                    }
                }
                if iron_completely {
                    // Iron everything. This is likely only good for solid
                    // transparent objects.
                    for surface in &layerm.slices.surfaces {
                        polygons_append(&mut polys, &expolygon::to_polygons(&surface.expolygon));
                    }
                } else {
                    for surface in &layerm.slices.surfaces {
                        // stBottomBridge is not ironed on purpose, as it would
                        // likely destroy the bridges.
                        if (surface.surface_type == SurfaceType::Top
                            && (region_config.top_shell_layers() > 0 || spiral_mode))
                            || (iron_everything
                                && surface.surface_type == SurfaceType::Bottom
                                && region_config.bottom_shell_layers() > 0)
                        {
                            polygons_append(&mut polys, &expolygon::to_polygons(&surface.expolygon));
                        }
                    }
                }
                if iron_everything && !iron_completely {
                    // Add solid fill surfaces. This may not be ideal, as one
                    // will not iron perimeters touching these solid fill
                    // surfaces, but it is likely better than nothing.
                    for surface in &layerm.fill_surfaces.surfaces {
                        if surface.surface_type == SurfaceType::InternalSolid {
                            polygons_append(&mut infills, &expolygon::to_polygons(&surface.expolygon));
                        }
                    }
                }
            }

            if !infills.is_empty() || j > i + 1 {
                // Ironing over more than a single region or over solid internal
                // infill. For IroningType::AllSolid only: add the solid infill
                // areas for layers that contain some non-ironable infill (sparse
                // infill, bridge infill).
                if !infills.is_empty() {
                    polygons_append(&mut polys, &infills);
                }
                polys = crate::clipper_utils::union_safety_offset(&polys);
            }
            // Trim the top surfaces with half the nozzle diameter.
            // BBS: ironing inset.
            let ironing_areas_offset = if ironing_params.inset == 0.0 {
                scale_(0.5 * nozzle_dmr)
            } else {
                scale_(ironing_params.inset)
            };
            intersection_ex(
                &polys,
                &crate::clipper_utils::offset(lslices, -ironing_areas_offset as f32),
                ApplySafetyOffset::No,
            )
        };

        // Configure the filler object.
        {
            let base = f.base_mut();
            base.spacing = ironing_params.line_spacing;
            base.angle = ironing_params.angle as f32;
            base.is_using_template_angle = ironing_params.is_using_template_angle;
            base.link_max_length = scale_(3.0 * base.spacing) as CoordT;
        }
        let spacing = f.base().spacing;
        let extrusion_height = ironing_params.height * spacing / nozzle_dmr;
        let extrusion_width =
            Flow::rounded_rectangle_extrusion_width_from_spacing(nozzle_dmr as f32, extrusion_height as f32);
        let flow_mm3_per_mm = nozzle_dmr * extrusion_height;
        let mut surface_fill = Surface::with_expolygon(SurfaceType::Top, ExPolygon::default());
        for expoly in ironing_areas {
            surface_fill.expolygon = expoly;
            // Upstream catches `InfillFailedException` here and drops the
            // surface; the ported fillers never signal failure that way (see
            // `fill_base::InfillFailedException`), so an empty result is the
            // whole of it.
            let polylines = f.fill_surface(&surface_fill, &fill_params);
            if !polylines.is_empty() {
                // Save into the layer.
                let mut eec = ExtrusionEntityCollection::new();
                // Don't sort the ironing infill lines as they are monotonically
                // ordered.
                eec.no_sort = true;
                extrusion_entities_append_paths(
                    &mut eec.entities,
                    polylines,
                    ExtrusionRole::Ironing,
                    flow_mm3_per_mm,
                    extrusion_width,
                    extrusion_height as f32,
                    true,
                );
                out[ironing_params.layerm].push(ExtrusionEntity::Collection(eec));
            }
        }

        // Regions up to j were processed.
        i = j;
    }

    out
}
