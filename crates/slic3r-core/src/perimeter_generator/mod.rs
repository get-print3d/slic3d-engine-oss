//! Port of libslic3r/PerimeterGenerator.{hpp,cpp} (OrcaSlicer v2.3.2): the
//! wall (perimeter) generator, in both its flavours.
//!
//! * [`PerimeterGenerator::process_classic`] — the concentric-offset generator.
//!   Fixed-width loops produced by repeatedly insetting the island, arranged into
//!   a contour/hole hierarchy ([`PerimeterGeneratorLoop`]) and emitted depth
//!   first.
//! * [`PerimeterGenerator::process_arachne`] — the variable-width generator,
//!   driven by [`crate::arachne::WallToolPaths`].
//!
//! Both write into the same four outputs ([`PerimeterGeneratorOutput`]) and are
//! reached through [`make_perimeters`], which is what
//! `LayerRegion::make_perimeters` (and through it `Layer::make_perimeters`) calls.
//!
//! # Ownership
//!
//! Upstream's `PerimeterGenerator` holds raw pointers to its inputs *and* to its
//! four outputs, and the member functions write through them. Rust cannot hold
//! `&mut` to four things owned by the caller across a `&self` method, so the
//! outputs are collected in an owned [`PerimeterGeneratorOutput`] that the caller
//! merges. Nothing about the algorithm changes: the order in which entities are
//! appended is exactly upstream's.
//!
//! Upstream `const LayerRegionPtrs *compatible_regions` is only ever read for
//! `region->region().config()` and `region->slices.surfaces` (in
//! `group_region_by_fuzzify`), so it arrives here as
//! [`PerimeterGenerator::compatible_regions`], a slice of those two pieces.
//!
//! # Not ported
//!
//! * `export_perimeters_to_svg` / the `ARACHNE_DEBUG`, `EXTRA_PERIM_DEBUG_FILES`
//!   and `GAPS_OF_PERIMETER_DEBUG_TO_SVG` blocks — debug SVG output.
//! * The commented-out `to_draw`, `chbNoPeri` and upper-slices-hole blocks in
//!   [`PerimeterGenerator::process_no_bridge`], and their `std::cout` tracing.
//! * `ExtrusionLoopSloped` / the scarf-joint seam: upstream does not build one
//!   here, it builds it in `GCode::extrude_loop`; see [`SCARF_SEAM_NOTE`].

pub mod fuzzy_skin;
pub mod libnoise;

#[cfg(test)]
mod tests;

use std::collections::{HashMap, HashSet};

use crate::arachne::extrusion_line::{ExtrusionLine, VariableWidthLines};
use crate::arachne::wall_tool_paths::{make_paths_params, WallToolPaths};
use crate::bounding_box::BoundingBox;
use crate::clipper_utils::{
    clip_clipper_polygons_with_subject_bbox, clip_clipper_polygons_with_subject_bbox_expolygons,
    diff as cu_diff, diff_ex as cu_diff_ex, diff_pl, diff_pl_closed, expand, intersection as cu_intersection,
    intersection_ex as cu_intersection_ex, intersection_pl, intersection_ppl, offset,
    offset2_ex as cu_offset2_ex, offset_ex, offset_ex_jt, opening_ex as cu_opening_ex, shrink, union_,
    union_ex, union_ex_two, ApplySafetyOffset, AsPaths, ExPolygonSource, CLIPPER_SAFETY_OFFSET,
    DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT,
};
use crate::expolygon::{keep_largest_contour_only, ExPolygon, ExPolygons};
use crate::extrusion_entity::{
    extrusion_paths_append, ExtrusionEntity, ExtrusionLoop, ExtrusionMultiPath, ExtrusionPath, ExtrusionPaths,
};
use crate::extrusion_entity_collection::ExtrusionEntityCollection;
use crate::extrusion_role::{ExtrusionLoopRole, ExtrusionRole};
use crate::flow::{Flow, FlowRole};
use crate::libslic3r::{
    scale_, scaled_epsilon, unscale, CoordF, CoordT, BRIDGE_INFILL_MARGIN, EXTERNAL_INFILL_MARGIN,
    INSET_OVERLAP_TOLERANCE,
};
use crate::multipoint::MultiPoint;
use crate::point::{Point, Points};
use crate::polygon::{self, Polygon, Polygons};
use crate::polyline::{Polyline, Polylines, ThickPolyline, ThickPolylines};
use crate::print_config::{
    BrimType, CounterboreHoleBridgingOption, PerimeterGeneratorType, PrintConfig, PrintObjectConfig,
    PrintRegionConfig, WallDirection, WallSequence,
};
use crate::shortest_path::{chain_and_reorder_extrusion_paths, chain_expolygons, chain_extrusion_entities};
use crate::surface::{Surface, SurfaceType, Surfaces};
use crate::surface_collection::SurfaceCollection;

use fuzzy_skin::{
    apply_fuzzy_skin_extrusion, apply_fuzzy_skin_polygon, group_region_by_fuzzify, FuzzifyRegions,
};

// ---------------------------------------------------------------------------
// Upstream default-argument overloads
// ---------------------------------------------------------------------------
//
// libslic3r declares `diff_ex(subject, clip, do_safety_offset = ApplySafetyOffset::No)`
// and `offset2_ex(expolygons, delta1, delta2, joinType = jtMiter, miterLimit = 3.)`.
// The port spells every argument out, so these thin wrappers restore the default
// forms and keep the call sites below readable as a diff against the C++.

/// `diff_ex(subject, clip)`.
#[inline]
fn diff_ex<S: AsPaths + ?Sized, C: AsPaths + ?Sized>(subject: &S, clip: &C) -> ExPolygons {
    cu_diff_ex(subject, clip, ApplySafetyOffset::No)
}

/// `diff(subject, clip)`.
#[inline]
fn diff<S: AsPaths + ?Sized, C: AsPaths + ?Sized>(subject: &S, clip: &C) -> Polygons {
    cu_diff(subject, clip, ApplySafetyOffset::No)
}

/// `intersection(subject, clip)`.
#[inline]
fn intersection<S: AsPaths + ?Sized, C: AsPaths + ?Sized>(subject: &S, clip: &C) -> Polygons {
    cu_intersection(subject, clip, ApplySafetyOffset::No)
}

/// `intersection_ex(subject, clip)`.
#[inline]
fn intersection_ex<S: AsPaths + ?Sized, C: AsPaths + ?Sized>(subject: &S, clip: &C) -> ExPolygons {
    cu_intersection_ex(subject, clip, ApplySafetyOffset::No)
}

/// `offset2_ex(expolygons, delta1, delta2)`.
#[inline]
fn offset2_ex<S: ExPolygonSource + ?Sized>(src: &S, delta1: f32, delta2: f32) -> ExPolygons {
    cu_offset2_ex(src, delta1, delta2, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT)
}

/// `opening_ex(expolygons, delta)`.
#[inline]
fn opening_ex<S: ExPolygonSource + ?Sized>(src: &S, delta: f32) -> ExPolygons {
    cu_opening_ex(src, delta, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT)
}

/// `ConfigOptionPercent::get_abs_value(ratio_over)`. The typed accessors in
/// `print_config` return the bare percentage for a `coPercent` member, so the
/// `ratio_over * value / 100` that `ConfigOptionPercent` applies is spelled here.
#[inline]
fn percent_abs(percent: f64, ratio_over: f64) -> f64 {
    ratio_over * percent / 100.0
}

// ---------------------------------------------------------------------------
// File-scope constants (top of PerimeterGenerator.cpp)
// ---------------------------------------------------------------------------

/// `static const int overhang_sampling_number = 6;`
const OVERHANG_SAMPLING_NUMBER: i32 = 6;

/// `static const double narrow_loop_length_threshold = 10;`
const NARROW_LOOP_LENGTH_THRESHOLD: f64 = 10.0;

/// BBS: when the width of an expolygon is smaller than
/// `ext_perimeter_width + ext_perimeter_spacing * (1 - SMALLER_EXT_INSET_OVERLAP_TOLERANCE)`
/// we think it's a small detail area and will generate a smaller line width for it.
const SMALLER_EXT_INSET_OVERLAP_TOLERANCE: f64 = 0.22;

/// `#define EXTRA_PERIMETER_OFFSET_PARAMETERS ClipperLib::jtSquare, 0.`
const EXTRA_PERIMETER_OFFSET_JOIN: slic3r_clipper::JoinType = slic3r_clipper::JoinType::Square;
const EXTRA_PERIMETER_OFFSET_MITER: f64 = 0.;

/// The scarf-joint seam.
///
/// Nothing to do here, and that is the whole answer: `PerimeterGenerator.cpp`
/// at v2.3.2 never mentions `seam_slope_type` and never constructs an
/// `ExtrusionLoopSloped`. A grep of the pinned tree finds the entire scarf
/// feature in `GCode.cpp` — `GCode::extrude_loop` builds the sloped loop out of
/// the plain one it is handed, and `GCode::_extrude` emits it.
///
/// So this generator emits ordinary [`ExtrusionLoop`]s and is correct to. The
/// port of the feature lives in [`crate::extrusion_entity::ExtrusionLoopSloped`]
/// and [`crate::gcode::export::GCodeGenerator::extrude_loop`]; this note stays
/// only so that the next reader does not go looking for it here.
pub const SCARF_SEAM_NOTE: &str = "scarf seam is applied downstream of PerimeterGenerator";

// ---------------------------------------------------------------------------
// PerimeterGeneratorLoop
// ---------------------------------------------------------------------------

/// `Slic3r::PerimeterGeneratorLoop`: a node in the hierarchy of perimeters.
#[derive(Debug, Clone)]
pub struct PerimeterGeneratorLoop {
    /// Polygon of this contour.
    pub polygon: Polygon,
    /// Is it a contour or a hole?
    pub is_contour: bool,
    /// BBS: is this perimeter using the smaller width?
    pub is_smaller_width_perimeter: bool,
    /// Depth in the hierarchy. An external perimeter has depth 0; it may be both
    /// a contour and a hole.
    pub depth: u16,
    /// Children contours, which may be both CCW and CW oriented (outer contours
    /// or holes).
    pub children: Vec<PerimeterGeneratorLoop>,
}

pub type PerimeterGeneratorLoops = Vec<PerimeterGeneratorLoop>;

impl PerimeterGeneratorLoop {
    pub fn new(polygon: Polygon, depth: u16, is_contour: bool, is_small_width_perimeter: bool) -> Self {
        Self {
            polygon,
            is_contour,
            is_smaller_width_perimeter: is_small_width_perimeter,
            depth,
            children: Vec::new(),
        }
    }

    /// `PerimeterGeneratorLoop::is_external()`.
    #[inline]
    pub fn is_external(&self) -> bool {
        self.depth == 0
    }

    /// `PerimeterGeneratorLoop::is_internal_contour()`: "An internal contour is a
    /// contour containing no other contours". Note that it looks only one level
    /// down, at its direct children.
    pub fn is_internal_contour(&self) -> bool {
        if !self.is_contour {
            return false;
        }
        !self.children.iter().any(|l| l.is_contour)
    }
}

// ---------------------------------------------------------------------------
// Inputs / outputs
// ---------------------------------------------------------------------------

/// One entry of upstream's `const LayerRegionPtrs *compatible_regions`, reduced
/// to the two members `group_region_by_fuzzify` reads.
#[derive(Debug, Clone, Copy)]
pub struct CompatibleRegion<'a> {
    /// `region->region().config()`.
    pub config: &'a PrintRegionConfig,
    /// `region->slices.surfaces`.
    pub slices: &'a [Surface],
}

/// The four output pointers of `PerimeterGenerator`, owned.
///
/// Upstream: `ExtrusionEntityCollection *loops`, `*gap_fill`,
/// `SurfaceCollection *fill_surfaces`, `ExPolygons *fill_no_overlap`.
#[derive(Debug, Clone, Default)]
pub struct PerimeterGeneratorOutput {
    /// Loops with the external thin walls.
    pub loops: ExtrusionEntityCollection,
    /// Gaps without the thin walls.
    pub gap_fill: ExtrusionEntityCollection,
    /// Infills without the gap fills.
    pub fill_surfaces: SurfaceCollection,
    /// BBS: the no-overlap infill area.
    pub fill_no_overlap: ExPolygons,
}

/// `Slic3r::PerimeterGenerator`.
///
/// Field order and names follow the upstream class; the four output pointers are
/// replaced by [`PerimeterGeneratorOutput`] (see the module doc).
pub struct PerimeterGenerator<'a> {
    // -- Inputs -------------------------------------------------------------
    pub slices: &'a SurfaceCollection,
    pub compatible_regions: Vec<CompatibleRegion<'a>>,
    pub upper_slices: Option<&'a ExPolygons>,
    pub upper_slices_same_region: Option<&'a SurfaceCollection>,
    pub lower_slices: Option<&'a ExPolygons>,
    pub layer_height: f64,
    /// Upstream initializes this to `-1` and `LayerRegion::make_perimeters` then
    /// assigns `m_layer->id()`, so it really is signed.
    pub layer_id: i32,
    pub slice_z: CoordF,
    pub perimeter_flow: Flow,
    pub ext_perimeter_flow: Flow,
    pub overhang_flow: Flow,
    pub solid_infill_flow: Flow,
    pub config: &'a PrintRegionConfig,
    pub object_config: &'a PrintObjectConfig,
    pub print_config: &'a PrintConfig,

    // -- Scratch, public upstream ------------------------------------------
    /// BBS: the flow used for a smaller external perimeter on a small area.
    pub smaller_ext_perimeter_flow: Flow,
    pub m_lower_polygons_series: Vec<Polygons>,
    pub m_external_lower_polygons_series: Vec<Polygons>,
    pub m_smaller_external_lower_polygons_series: Vec<Polygons>,

    pub has_fuzzy_skin: bool,
    pub has_fuzzy_hole: bool,
    pub regions_by_fuzzify: FuzzifyRegions,

    // -- Private ------------------------------------------------------------
    m_spiral_vase: bool,
    m_scaled_resolution: f64,
    m_ext_mm3_per_mm: f64,
    m_mm3_per_mm: f64,
    m_mm3_per_mm_overhang: f64,
    /// BBS.
    m_ext_mm3_per_mm_smaller_width: f64,
    m_lower_slices_polygons: Polygons,

    // -- Outputs ------------------------------------------------------------
    pub out: PerimeterGeneratorOutput,
}

impl<'a> PerimeterGenerator<'a> {
    /// The upstream constructor. `flow` seeds all four flows, exactly as the
    /// member initializer list does; `LayerRegion::make_perimeters` then
    /// overwrites three of them.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        slices: &'a SurfaceCollection,
        compatible_regions: Vec<CompatibleRegion<'a>>,
        layer_height: f64,
        slice_z: CoordF,
        flow: Flow,
        config: &'a PrintRegionConfig,
        object_config: &'a PrintObjectConfig,
        print_config: &'a PrintConfig,
        spiral_mode: bool,
    ) -> Self {
        Self {
            slices,
            compatible_regions,
            upper_slices: None,
            upper_slices_same_region: None,
            lower_slices: None,
            layer_height,
            layer_id: -1,
            slice_z,
            perimeter_flow: flow,
            ext_perimeter_flow: flow,
            overhang_flow: flow,
            solid_infill_flow: flow,
            config,
            object_config,
            print_config,
            smaller_ext_perimeter_flow: flow,
            m_lower_polygons_series: Vec::new(),
            m_external_lower_polygons_series: Vec::new(),
            m_smaller_external_lower_polygons_series: Vec::new(),
            has_fuzzy_skin: false,
            has_fuzzy_hole: false,
            regions_by_fuzzify: FuzzifyRegions::new(),
            m_spiral_vase: spiral_mode,
            // `scaled<double>(print_config->resolution.value > EPSILON ? ... : EPSILON)`.
            m_scaled_resolution: scale_(if print_config.resolution() > crate::libslic3r::EPSILON {
                print_config.resolution()
            } else {
                crate::libslic3r::EPSILON
            }),
            m_ext_mm3_per_mm: -1.,
            m_mm3_per_mm: -1.,
            m_mm3_per_mm_overhang: -1.,
            m_ext_mm3_per_mm_smaller_width: -1.,
            m_lower_slices_polygons: Polygons::new(),
            out: PerimeterGeneratorOutput::default(),
        }
    }

    #[inline]
    pub fn ext_mm3_per_mm(&self) -> f64 {
        self.m_ext_mm3_per_mm
    }
    #[inline]
    pub fn mm3_per_mm(&self) -> f64 {
        self.m_mm3_per_mm
    }
    #[inline]
    pub fn mm3_per_mm_overhang(&self) -> f64 {
        self.m_mm3_per_mm_overhang
    }
    /// BBS.
    #[inline]
    pub fn smaller_width_ext_mm3_per_mm(&self) -> f64 {
        self.m_ext_mm3_per_mm_smaller_width
    }
    #[inline]
    pub fn lower_slices_polygons(&self) -> &Polygons {
        &self.m_lower_slices_polygons
    }

    /// `print_config->nozzle_diameter.get_at(config->wall_filament - 1)`.
    ///
    /// `ConfigOptionVector::get_at` returns the first value when the index is
    /// past the end. On a single-nozzle multi-material printer
    /// `nozzle_diameter` has one entry while `wall_filament` can be 2 or more,
    /// so indexing the slice directly panicked for every filament-2 wall.
    fn wall_filament_nozzle_diameter(&self) -> f64 {
        let values = self.print_config.nozzle_diameter();
        // `wall_filament - 1` is an `int` converted to `size_t` upstream, so 0
        // wraps to a huge index and falls back to the front as well.
        let idx = (self.config.wall_filament() - 1) as usize;
        if idx >= values.len() {
            values[0]
        } else {
            values[idx]
        }
    }

    /// `PerimeterGenerator::generate_lower_polygons_series(float width)`.
    ///
    /// Preserved quirk: `offset_series` is `reserve(2)`-ed and then filled with
    /// exactly two entries, even though the sampling number is 6; the first is
    /// `start + (end - start) / (n - 1) / 2`, not an even sampling. The
    /// `assert(overhang_sampling_number >= 3)` is kept as a `debug_assert!`.
    pub fn generate_lower_polygons_series(&self, width: f32) -> Vec<Polygons> {
        let nozzle_diameter = self.wall_filament_nozzle_diameter() as f32;
        let start_offset = -0.5 * width;
        let end_offset = 0.5 * nozzle_diameter;

        const _: () = assert!(OVERHANG_SAMPLING_NUMBER >= 3);
        // `reserve(2)` then exactly two pushes, even though the sampling number
        // is 6; see the doc comment.
        let offset_series: Vec<f32> = vec![
            start_offset + 0.5 * (end_offset - start_offset) / (OVERHANG_SAMPLING_NUMBER - 1) as f32,
            end_offset,
        ];

        let mut lower_polygons_series: Vec<Polygons> = Vec::new();
        let Some(lower_slices) = self.lower_slices else {
            return lower_polygons_series;
        };
        for off in &offset_series {
            lower_polygons_series.push(offset(lower_slices, scale_(*off as f64) as f32));
        }
        lower_polygons_series
    }
}

// ---------------------------------------------------------------------------
// detect_steep_overhang (file-static template)
// ---------------------------------------------------------------------------

/// The `_T extrusion` template parameter of `detect_steep_overhang<_T>`.
///
/// Upstream instantiates the template twice, and the instantiation is *not*
/// cosmetic: it decides which `diff_pl` overload the body resolves to, and hence
/// whether the subject's closing edge takes part in the clip. Rust cannot
/// overload, so the distinction is spelled out here instead of being lost in a
/// conversion at the call site.
enum SteepOverhangSubject<'a> {
    /// `detect_steep_overhang(..., Polygons{polygon}, ...)` in `process_classic`:
    /// resolves to `diff_pl(const Polygons&, const Polygons&)`, i.e.
    /// `_clipper_pl_closed`, which duplicates each contour's first point.
    ClosedContours(&'a [Polygon]),
    /// `detect_steep_overhang(..., be_clipped, ...)` in `process_arachne`, where
    /// `be_clipped` is a `Polylines`: resolves to
    /// `diff_pl(const Polylines&, const Polygons&)`, i.e. `_clipper_pl_open`.
    OpenPolylines(&'a [Polyline]),
}

/// `detect_steep_overhang<_T>(config, is_contour, extrusion_bboxs, extrusion_width, extrusion, lower_slices, ...)`.
///
/// Preserved quirk: a `threshold` below `EPSILON` is the "reverse on every even
/// (from the GUI's point of view) layer" special case and short-circuits to
/// `true` *without looking at the geometry at all*.
fn detect_steep_overhang(
    config: &PrintRegionConfig,
    is_contour: bool,
    extrusion_bboxs: &BoundingBox,
    extrusion_width: f64,
    extrusion: SteepOverhangSubject<'_>,
    lower_slices: Option<&ExPolygons>,
    steep_overhang_contour: &mut bool,
    steep_overhang_hole: &mut bool,
) -> bool {
    let threshold = config.overhang_reverse_threshold().get_abs_value(extrusion_width);
    // Special case: reverse on every even (from GUI POV) layer.
    if threshold < crate::libslic3r::EPSILON {
        if is_contour {
            *steep_overhang_contour = true;
        } else {
            *steep_overhang_hole = true;
        }
        return true;
    }

    let empty = ExPolygons::new();
    let lower = lower_slices.unwrap_or(&empty);
    let lower_slcier_chopped =
        clip_clipper_polygons_with_subject_bbox_expolygons(lower, extrusion_bboxs, true);

    // All we need to check is whether we have lines outside `threshold`.
    let off = threshold - 0.5 * extrusion_width;
    let limiton_polygons = offset(&lower_slcier_chopped, scale_(off) as f32);
    // `diff_pl(extrusion, limiton_polygons)`: which overload this is depends on
    // `_T`. See `SteepOverhangSubject`.
    let remain_polylines = match extrusion {
        SteepOverhangSubject::ClosedContours(polygons) => diff_pl_closed(polygons, &limiton_polygons),
        SteepOverhangSubject::OpenPolylines(polylines) => diff_pl(polylines, &limiton_polygons),
    };
    if !remain_polylines.is_empty() {
        if is_contour {
            *steep_overhang_contour = true;
        } else {
            *steep_overhang_hole = true;
        }
        return true;
    }

    false
}

// ---------------------------------------------------------------------------
// Medial axis
// ---------------------------------------------------------------------------

/// `ExPolygon::medial_axis(double min_width, double max_width, ThickPolylines*)`.
///
/// Thin-wall detection and gap fill both go through here: a feature narrower
/// than one extrusion width has no perimeter loop of its own and is emitted
/// solely as a medial-axis extrusion, sized from the widths this returns.
fn medial_axis_thick(ex: &ExPolygon, min_width: f64, max_width: f64) -> ThickPolylines {
    ex.medial_axis_thick(min_width, max_width)
}

// ---------------------------------------------------------------------------
// traverse_loops (classic)
// ---------------------------------------------------------------------------

/// `traverse_loops(const PerimeterGenerator&, const PerimeterGeneratorLoops&, ThickPolylines&, bool&, bool&)`.
///
/// Order matters here and is preserved exactly:
///
/// 1. every loop at this level becomes one [`ExtrusionLoop`], appended in the
///    order the loops appear;
/// 2. the thin walls (first recursion level only — `thin_walls` is cleared after
///    use) are appended *after* them;
/// 3. the whole level is chained from `(0, 0)` with
///    [`chain_extrusion_entities`], and the chain order decides the output;
/// 4. a contour emits *children first, then itself*; a hole emits *itself first,
///    then children*.
fn traverse_loops(
    pg: &PerimeterGenerator<'_>,
    loops: &PerimeterGeneratorLoops,
    thin_walls: &mut ThickPolylines,
    steep_overhang_contour: &mut bool,
    steep_overhang_hole: &mut bool,
) -> ExtrusionEntityCollection {
    // loops is an arrayref of ::Loop objects; turn each one into an ExtrusionLoop.
    let mut coll = ExtrusionEntityCollection::new();

    // Detect steep overhangs. Only calculate the overhang degree on even (from
    // GUI POV) layers.
    let overhangs_reverse = pg.config.overhang_reverse() && pg.layer_id % 2 == 1;

    for lp in loops.iter() {
        let is_external = lp.is_external();
        let is_small_width = lp.is_smaller_width_perimeter;

        let role = if is_external {
            ExtrusionRole::ExternalPerimeter
        } else {
            ExtrusionRole::Perimeter
        };
        let loop_role = if lp.is_internal_contour() {
            // Note that we set the loop role to ContourInternalPerimeter also
            // when the loop is both internal and external (i.e. there's only one
            // contour loop).
            ExtrusionLoopRole::Internal
        } else if lp.is_contour {
            ExtrusionLoopRole::Default
        } else {
            ExtrusionLoopRole::Hole
        };

        // BBS: get the lower polygons series, width and mm3_per_mm.
        let (lower_polygons_series, extrusion_mm3_per_mm, extrusion_width): (&Vec<Polygons>, f64, f32) =
            if is_external {
                if is_small_width {
                    // BBS: smaller width external perimeter.
                    (
                        &pg.m_smaller_external_lower_polygons_series,
                        pg.smaller_width_ext_mm3_per_mm(),
                        pg.smaller_ext_perimeter_flow.width(),
                    )
                } else {
                    // BBS: normal external perimeter.
                    (
                        &pg.m_external_lower_polygons_series,
                        pg.ext_mm3_per_mm(),
                        pg.ext_perimeter_flow.width(),
                    )
                }
            } else {
                // BBS: normal perimeter.
                (
                    &pg.m_lower_polygons_series,
                    pg.mm3_per_mm(),
                    pg.perimeter_flow.width(),
                )
            };

        // Apply fuzzy skin if it is enabled for at least some part of the polygon.
        let polygon = apply_fuzzy_skin_polygon(
            &lp.polygon,
            &pg.regions_by_fuzzify,
            pg.slice_z,
            pg.layer_id,
            lp.depth as usize,
            lp.is_contour,
        );

        let mut paths: ExtrusionPaths = ExtrusionPaths::new();
        if pg.config.detect_overhang_wall() && pg.layer_id > pg.object_config.raft_layers() {
            // Detect overhanging / bridging perimeters. Get non-100%-overhang
            // paths by intersecting this loop with the grown lower slices.
            let mut bbox = BoundingBox::from_points(&polygon.points);
            bbox.offset(scaled_epsilon());

            // Always reverse extrusion if using fuzzy skin.
            if overhangs_reverse && pg.has_fuzzy_skin {
                if lp.is_contour {
                    *steep_overhang_contour = true;
                } else if pg.has_fuzzy_hole {
                    *steep_overhang_hole = true;
                }
            }
            // Detect steep overhang; skip the check if we already found one.
            let found_steep_overhang =
                (lp.is_contour && *steep_overhang_contour) || (!lp.is_contour && *steep_overhang_hole);
            if overhangs_reverse && !found_steep_overhang {
                detect_steep_overhang(
                    pg.config,
                    lp.is_contour,
                    &bbox,
                    extrusion_width as f64,
                    SteepOverhangSubject::ClosedContours(std::slice::from_ref(&polygon)),
                    pg.lower_slices,
                    steep_overhang_contour,
                    steep_overhang_hole,
                );
            }

            let empty = Polygons::new();
            let back = lower_polygons_series.last().unwrap_or(&empty);
            let lower_polygons_series_clipped = clip_clipper_polygons_with_subject_bbox(back, &bbox);

            // The subject is a *closed* contour, so these must go through the
            // closed-subject clipper family. Upstream writes
            // `intersection_pl({polygon}, ...)` / `diff_pl({polygon}, ...)`, where
            // the braces build a `Polygons` and therefore select the
            // `(const Polygons&, const Polygons&)` overloads, which forward to
            // `_clipper_pl_closed`: the first point of each contour is duplicated
            // at the end before clipping, and the fragments are recombined
            // afterwards. This port cannot overload, so the closed-subject family
            // has different names (`intersection_ppl` / `diff_pl_closed`).
            //
            // Do not "simplify" these back to `intersection_pl` / `diff_pl`: both
            // families are generic over `AsPaths`, which `Polygon` implements, so
            // the open-subject versions compile here without a murmur and silently
            // drop the contour's closing edge — 25 % of a square's length, and the
            // reason every perimeter loop used to come out unclosed (which then
            // trips `ExtrusionLoop::last_point`'s `debug_assert!`).
            // See `closed_subject_clipping_keeps_the_closing_edge_open_subject_drops_it`.
            let subject = std::slice::from_ref(&polygon);
            let inside_polines = intersection_ppl(subject, &lower_polygons_series_clipped);
            let remain_polines = diff_pl_closed(subject, &lower_polygons_series_clipped);

            if !inside_polines.is_empty() {
                extrusion_paths_append(
                    &mut paths,
                    inside_polines,
                    role,
                    extrusion_mm3_per_mm,
                    extrusion_width,
                    pg.layer_height as f32,
                );
            }

            // Get 100% overhang paths by checking what parts of this loop fall
            // outside the grown lower slices (thus where the distance between the
            // loop centerline and the original lower slices is >= half the nozzle
            // diameter).
            if !remain_polines.is_empty() {
                extrusion_paths_append(
                    &mut paths,
                    remain_polines,
                    ExtrusionRole::OverhangPerimeter,
                    pg.mm3_per_mm_overhang(),
                    pg.overhang_flow.width(),
                    pg.overhang_flow.height(),
                );
            }

            // Reapply the nearest point search for the starting point. We allow
            // polyline reversal because Clipper may have randomly reversed
            // polylines during clipping.
            if paths.is_empty() {
                continue;
            }
            let start = paths[0].first_point();
            chain_and_reorder_extrusion_paths(&mut paths, Some(start));
        } else {
            if overhangs_reverse && pg.layer_id > pg.object_config.raft_layers() {
                // Always reverse if detect overhang wall is not enabled.
                *steep_overhang_contour = true;
                *steep_overhang_hole = true;
            }

            let mut path = ExtrusionPath::with_role(role);
            // BBS.
            path.polyline = polygon.split_at_first_point();
            path.mm3_per_mm = extrusion_mm3_per_mm;
            path.width = extrusion_width;
            path.height = pg.layer_height as f32;
            paths.push(path);
        }

        coll.append_entity(ExtrusionEntity::Loop(ExtrusionLoop::from_paths(paths, loop_role)));
    }

    // Append thin walls to the nearest-neighbor search (only for first iteration).
    if !thin_walls.is_empty() {
        crate::fill::variable_width::variable_width(
            thin_walls,
            ExtrusionRole::ExternalPerimeter,
            &pg.ext_perimeter_flow,
            &mut coll.entities,
        );
        thin_walls.clear();
    }

    // Traverse children and build the final collection.
    let zero_point = Point::new(0, 0);
    let chain = chain_extrusion_entities(&coll.entities, Some(zero_point));
    let mut out = ExtrusionEntityCollection::new();
    // Upstream nulls out `coll.entities[idx]` as it moves them; here the entity
    // is taken out of an `Option` slot for the same "moved from" semantics.
    let mut slots: Vec<Option<ExtrusionEntity>> = coll.entities.into_iter().map(Some).collect();
    for &(idx, reversed) in &chain {
        let entity = slots[idx].take().expect("chain visited an entity twice");
        if idx >= loops.len() {
            // This is a thin wall.
            let mut e = entity;
            if reversed {
                e.reverse();
            }
            out.entities.push(e);
        } else {
            let lp = &loops[idx];
            debug_assert!(thin_walls.is_empty());
            let children = traverse_loops(
                pg,
                &lp.children,
                thin_walls,
                steep_overhang_contour,
                steep_overhang_hole,
            );
            let ExtrusionEntity::Loop(mut eloop) = entity else {
                unreachable!("a loop slot must hold an ExtrusionLoop")
            };
            eloop.make_counter_clockwise();
            // `eloop->inset_idx = loop.depth`. `ExtrusionLoop` has no `inset_idx`
            // of its own in this port (upstream it is on the `ExtrusionEntity`
            // base); it is written onto every path of the loop instead, and
            // `entity_inset_idx` reads it back.
            for p in &mut eloop.paths {
                p.inset_idx = lp.depth as i32;
            }
            if lp.is_contour {
                out.entities.extend(children.entities);
                out.entities.push(ExtrusionEntity::Loop(eloop));
            } else {
                out.entities.push(ExtrusionEntity::Loop(eloop));
                out.entities.extend(children.entities);
            }
        }
    }
    out
}

/// Upstream's `ExtrusionEntity::inset_idx`, which this port stores per
/// [`ExtrusionPath`]; see `traverse_loops`.
fn entity_inset_idx(e: &ExtrusionEntity) -> i32 {
    match e {
        ExtrusionEntity::Path(p) => p.inset_idx,
        ExtrusionEntity::MultiPath(m) => m.paths.first().map_or(-1, |p| p.inset_idx),
        ExtrusionEntity::Loop(l) => l.paths.first().map_or(-1, |p| p.inset_idx),
        ExtrusionEntity::Collection(c) => c.entities.first().map_or(-1, entity_inset_idx),
    }
}

// ---------------------------------------------------------------------------
// reorient_perimeters
// ---------------------------------------------------------------------------

/// `reorient_perimeters(ExtrusionEntityCollection&, bool, bool, bool)`.
///
/// Preserved quirk: `(loop_role() & elrHole) == elrHole` is a *bit* test on the
/// loop role, so it also matches roles that merely have the hole bit set.
fn reorient_perimeters(
    entities: &mut ExtrusionEntityCollection,
    steep_overhang_contour: bool,
    steep_overhang_hole: bool,
    reverse_internal_only: bool,
) {
    if !(steep_overhang_hole || steep_overhang_contour) {
        return;
    }
    for entity in &mut entities.entities {
        if let ExtrusionEntity::Loop(eloop) = entity {
            // Only reverse when needed.
            let is_hole =
                (eloop.loop_role() as i32 & ExtrusionLoopRole::Hole as i32) == ExtrusionLoopRole::Hole as i32;
            let need_reverse = if is_hole {
                steep_overhang_hole
            } else {
                steep_overhang_contour
            };

            let mut is_external = false;
            if reverse_internal_only {
                for path in &eloop.paths {
                    if path.role() == ExtrusionRole::ExternalPerimeter {
                        is_external = true;
                        break;
                    }
                }
            }

            if need_reverse && !is_external {
                eloop.make_clockwise();
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Gap fill helpers
// ---------------------------------------------------------------------------

/// The "collapse" step of the gap fill block of `process_classic`.
///
/// Factored out of `process_classic` so that the gap *regions* can be checked in
/// isolation from the medial axis that turns them into paths; the body is
/// upstream's, unchanged, including the `//FIXME offset2 would be enough and
/// cheaper`.
pub fn collapse_gaps(gaps: &ExPolygons, perimeter_width: CoordT, perimeter_spacing: CoordT) -> ExPolygons {
    let min = 0.2 * perimeter_width as f64 * (1. - INSET_OVERLAP_TOLERANCE);
    let max = 2. * perimeter_spacing as f64;
    diff_ex(
        &opening_ex(gaps, (min / 2.) as f32),
        &offset2_ex(
            gaps,
            -(max / 2.) as f32,
            (max / 2. + CLIPPER_SAFETY_OFFSET as f64) as f32,
        ),
    )
}

// ---------------------------------------------------------------------------
// process_classic
// ---------------------------------------------------------------------------

impl PerimeterGenerator<'_> {
    /// `PerimeterGenerator::process_classic()`.
    pub fn process_classic(&mut self) {
        let grouping = group_region_by_fuzzify(
            &self
                .compatible_regions
                .iter()
                .map(|r| (r.config, r.slices))
                .collect::<Vec<_>>(),
        );
        self.regions_by_fuzzify = grouping.regions_by_fuzzify;
        self.has_fuzzy_skin = grouping.has_fuzzy_skin;
        self.has_fuzzy_hole = grouping.has_fuzzy_hole;

        // other perimeters
        self.m_mm3_per_mm = self.perimeter_flow.mm3_per_mm().unwrap_or(0.);
        let perimeter_width = self.perimeter_flow.scaled_width();
        let perimeter_spacing = self.perimeter_flow.scaled_spacing();

        // external perimeters
        self.m_ext_mm3_per_mm = self.ext_perimeter_flow.mm3_per_mm().unwrap_or(0.);
        let ext_perimeter_width = self.ext_perimeter_flow.scaled_width();
        let ext_perimeter_spacing = self.ext_perimeter_flow.scaled_spacing();
        // Orca: ignore precise_outer_wall if wall_sequence is not InnerOuter.
        let ext_perimeter_spacing2: CoordT = if self.config.precise_outer_wall()
            && self.config.wall_sequence() == WallSequence::InnerOuter
        {
            scale_(0.5 * (self.ext_perimeter_flow.width() + self.perimeter_flow.width()) as f64) as CoordT
        } else {
            scale_(0.5 * (self.ext_perimeter_flow.spacing() + self.perimeter_flow.spacing()) as f64) as CoordT
        };

        // overhang perimeters
        self.m_mm3_per_mm_overhang = self.overhang_flow.mm3_per_mm().unwrap_or(0.);

        // solid infill
        let solid_infill_spacing = self.solid_infill_flow.scaled_spacing();

        // Prepare grown lower layer slices for overhang detection. We consider
        // overhang any part where the entire nozzle diameter is not supported by
        // the lower layer, so we take the lower slices and offset them by half
        // the nozzle diameter used in the current layer.
        if let Some(lower_slices) = self.lower_slices {
            if self.config.detect_overhang_wall() {
                let nozzle_diameter = self.wall_filament_nozzle_diameter();
                self.m_lower_slices_polygons = offset(lower_slices, scale_(nozzle_diameter / 2.) as f32);
            }
        }

        // Calculate the minimum required spacing between two adjacent traces.
        // This should be equal to the nominal flow spacing but we experiment with
        // some tolerance in order to avoid triggering the medial axis when some
        // squishing might work. Loops are still spaced by the entire flow
        // spacing; this only applies to collapsing parts.
        //
        // For `ext_min_spacing` we use the `ext_perimeter_spacing` calculated for
        // two adjacent external loops (which is the correct way) instead of using
        // `ext_perimeter_spacing2`, which is the spacing between external and
        // internal; that is not correct and would make the collapsing (thus the
        // detail resolution) depend on the internal flow, which is unrelated.
        let min_spacing = (perimeter_spacing as f64 * (1. - INSET_OVERLAP_TOLERANCE)) as CoordT;
        let ext_min_spacing = (ext_perimeter_spacing as f64 * (1. - INSET_OVERLAP_TOLERANCE)) as CoordT;
        let has_gap_fill = self.config.gap_infill_speed() > 0.;

        // BBS: this flow is for a smaller external perimeter on a small area.
        let ext_min_spacing_smaller =
            (ext_perimeter_spacing as f64 * (1. - SMALLER_EXT_INSET_OVERLAP_TOLERANCE)) as CoordT;
        self.smaller_ext_perimeter_flow = self.ext_perimeter_flow;
        // BBS: to be checked.
        self.smaller_ext_perimeter_flow = self
            .smaller_ext_perimeter_flow
            .with_width(
                (crate::libslic3r::scaling_factor()
                    * (ext_perimeter_width as f64
                        - 0.5 * SMALLER_EXT_INSET_OVERLAP_TOLERANCE * ext_perimeter_spacing as f64))
                    as f32,
            )
            .unwrap_or(self.smaller_ext_perimeter_flow);
        self.m_ext_mm3_per_mm_smaller_width = self.smaller_ext_perimeter_flow.mm3_per_mm().unwrap_or(0.);

        // Prepare grown lower layer slices for overhang detection.
        self.m_lower_polygons_series = self.generate_lower_polygons_series(self.perimeter_flow.width());
        if ext_perimeter_width == perimeter_width {
            self.m_external_lower_polygons_series = self.m_lower_polygons_series.clone();
        } else {
            self.m_external_lower_polygons_series =
                self.generate_lower_polygons_series(self.ext_perimeter_flow.width());
        }
        self.m_smaller_external_lower_polygons_series =
            self.generate_lower_polygons_series(self.smaller_ext_perimeter_flow.width());

        // We need to process each island separately because we might have
        // different extra perimeters for each one.
        let mut all_surfaces: Surfaces = self.slices.surfaces.clone();

        self.process_no_bridge(&mut all_surfaces, perimeter_spacing, ext_perimeter_width);

        // BBS: don't simplify too much, which influences arc fitting when
        // exporting G-code if arc fitting is enabled.
        let surface_simplify_resolution = if self.print_config.enable_arc_fitting() && !self.has_fuzzy_skin {
            0.2 * self.m_scaled_resolution
        } else {
            self.m_scaled_resolution
        };

        // BBS: reorder the surfaces to reduce the travel time.
        let surface_exp: ExPolygons = all_surfaces.iter().map(|s| s.expolygon.clone()).collect();
        let surface_order = chain_expolygons(&surface_exp);
        for &order_idx in &surface_order {
            let surface = all_surfaces[order_idx].clone();
            // Detect how many perimeters must be generated for this island.
            // 0-indexed loops.
            let mut loop_number = self.config.wall_loops() + surface.extra_perimeters as i32 - 1;
            let sparse_infill_density = self.config.sparse_infill_density() as i32;
            // Add an alternating extra wall.
            if self.config.alternate_extra_wall()
                && self.layer_id % 2 == 1
                && !self.m_spiral_vase
                && sparse_infill_density > 0
            {
                loop_number += 1;
            }
            if self.layer_id == self.object_config.raft_layers() && self.config.only_one_wall_first_layer() {
                loop_number = 0;
            }
            // Set the topmost layer to be one wall.
            if loop_number > 0 && self.config.only_one_wall_top() && self.upper_slices.is_none() {
                loop_number = 0;
            }

            let mut last: ExPolygons = union_ex(&surface.expolygon.simplify_p(surface_simplify_resolution));
            let mut gaps: ExPolygons = ExPolygons::new();
            let mut top_fills: ExPolygons = ExPolygons::new();
            let mut fill_clip: ExPolygons = ExPolygons::new();

            if loop_number >= 0 {
                // In case no perimeters are to be generated, `loop_number` will
                // equal -1.
                // depth => loops
                let mut contours: Vec<PerimeterGeneratorLoops> =
                    vec![PerimeterGeneratorLoops::new(); loop_number as usize + 1];
                let mut holes: Vec<PerimeterGeneratorLoops> =
                    vec![PerimeterGeneratorLoops::new(); loop_number as usize + 1];
                let mut thin_walls: ThickPolylines = ThickPolylines::new();

                // We loop one time more than needed in order to find gaps after
                // the last perimeter was applied.
                let mut i: i32 = 0;
                loop {
                    // Calculate the next onion shell of perimeters.
                    let mut offsets: ExPolygons = ExPolygons::new();
                    let mut offsets_with_smaller_width: ExPolygons = ExPolygons::new();
                    if i == 0 {
                        // Look for thin walls.
                        if self.config.detect_thin_wall() {
                            // The minimum thickness of a single loop is
                            // ext_width/2 + ext_spacing/2 + spacing/2 + width/2.
                            offsets = offset2_ex(
                                &last,
                                -((ext_perimeter_width as f64 / 2. + ext_min_spacing as f64 / 2. - 1.)
                                    as f32),
                                (ext_min_spacing as f64 / 2. - 1.) as f32,
                            );
                            // The following offset2 ensures almost nothing in
                            // `thin_walls` is narrower than `min_width` (actually,
                            // something larger than that still may exist due to
                            // mitering or other causes).
                            let min_width =
                                scale_(self.ext_perimeter_flow.nozzle_diameter() as f64 / 3.) as CoordT;
                            let expp = opening_ex(
                                // Medial axis requires non-overlapping geometry.
                                &diff_ex(
                                    &last,
                                    &offset(
                                        &offsets,
                                        ext_perimeter_width as f32 / 2. + CLIPPER_SAFETY_OFFSET,
                                    ),
                                ),
                                min_width as f32 / 2.,
                            );
                            // The maximum thickness of our thin wall area is equal
                            // to the minimum thickness of a single loop.
                            for ex in &expp {
                                thin_walls.extend(medial_axis_thick(
                                    ex,
                                    min_width as f64,
                                    (ext_perimeter_width + ext_perimeter_spacing2) as f64,
                                ));
                            }
                        } else {
                            let ext_perimeter_smaller_width = self.smaller_ext_perimeter_flow.scaled_width();
                            for expolygon in &last {
                                // BBS: judge whether it's a narrow but not too
                                // long island, which is hard to place two lines in.
                                let expolys: ExPolygons = vec![expolygon.clone()];
                                let offset_result = offset2_ex(
                                    &expolys,
                                    -((ext_perimeter_width as f64 / 2. + ext_min_spacing_smaller as f64 / 2.)
                                        as f32),
                                    (ext_min_spacing_smaller as f64 / 2.) as f32,
                                );
                                if offset_result.is_empty()
                                    && expolygon.area()
                                        < (ext_perimeter_width + ext_min_spacing_smaller) as f64
                                            * scale_(NARROW_LOOP_LENGTH_THRESHOLD)
                                {
                                    // BBS: for a narrow external loop, use a
                                    // smaller line width.
                                    let temp_result = offset_ex(
                                        std::slice::from_ref(expolygon),
                                        -(ext_perimeter_smaller_width as f32 / 2.),
                                    );
                                    offsets_with_smaller_width.extend(temp_result);
                                } else {
                                    // BBS: for a non-narrow loop, use the normal
                                    // external perimeter line width.
                                    let temp_result = offset_ex(
                                        std::slice::from_ref(expolygon),
                                        -(ext_perimeter_width as f32 / 2.),
                                    );
                                    offsets.extend(temp_result);
                                }
                            }
                        }
                        if self.m_spiral_vase && (offsets.len() > 1 || offsets_with_smaller_width.len() > 1) {
                            // Remove all but the largest area polygon.
                            keep_largest_contour_only(&mut offsets);
                            // BBS
                            if offsets.is_empty() {
                                // BBS: only have the small width loop, then keep
                                // the largest in spiral vase mode.
                                keep_largest_contour_only(&mut offsets_with_smaller_width);
                            } else {
                                // BBS: have a large area, clean the small width loop.
                                offsets_with_smaller_width.clear();
                            }
                        }
                    } else {
                        //FIXME Is this offset correct if the line width of the
                        // inner perimeters differs from the line width of the infill?
                        let distance = if i == 1 {
                            ext_perimeter_spacing2
                        } else {
                            perimeter_spacing
                        };
                        // BBS: for the internal perimeter we should "enable" the
                        // thin wall strategy, in which offset2 is used to remove
                        // too-close lines, so that gap fill can be used for such
                        // internal narrow areas in the following handling.
                        offsets = offset2_ex(
                            &last,
                            -((distance as f64 + min_spacing as f64 / 2. - 1.) as f32),
                            (min_spacing as f64 / 2. - 1.) as f32,
                        );
                        // Look for gaps.
                        if has_gap_fill {
                            // Not using a safety offset here would "detect" very
                            // narrow gaps (but still long enough to escape the
                            // area threshold) that gap fill won't be able to fill
                            // but we'd still remove from the infill area.
                            gaps.extend(diff_ex(
                                &offset(&last, -(0.5 * distance as f64) as f32),
                                &offset(&offsets, (0.5 * distance as f64 + 10.) as f32),
                            ));
                        }
                    }

                    if offsets.is_empty() && offsets_with_smaller_width.is_empty() {
                        // Store the number of loops actually generated.
                        loop_number = i - 1;
                        // No region left to be filled in.
                        last.clear();
                        break;
                    } else if i > loop_number {
                        // If i > loop_number, we were looking just for gaps.
                        break;
                    }

                    {
                        for expolygon in &offsets {
                            // The outer contour may overlap with an inner contour,
                            // an inner contour may overlap with another inner
                            // contour, the outer contour may overlap with itself.
                            //FIXME evaluate the overlaps, annotate each point with
                            // an overlap depth, compensate for the depth of
                            // intersection.
                            contours[i as usize].push(PerimeterGeneratorLoop::new(
                                expolygon.contour.clone(),
                                i as u16,
                                true,
                                false,
                            ));

                            if !expolygon.holes.is_empty() {
                                holes[i as usize].reserve(expolygon.holes.len());
                                for hole in &expolygon.holes {
                                    holes[i as usize].push(PerimeterGeneratorLoop::new(
                                        hole.clone(),
                                        i as u16,
                                        false,
                                        false,
                                    ));
                                }
                            }
                        }

                        // BBS: save the perimeter loops which use the smaller width.
                        if i == 0 {
                            for expolygon in &offsets_with_smaller_width {
                                contours[i as usize].push(PerimeterGeneratorLoop::new(
                                    expolygon.contour.clone(),
                                    i as u16,
                                    true,
                                    true,
                                ));
                                if !expolygon.holes.is_empty() {
                                    holes[i as usize].reserve(expolygon.holes.len());
                                    for hole in &expolygon.holes {
                                        holes[i as usize].push(PerimeterGeneratorLoop::new(
                                            hole.clone(),
                                            i as u16,
                                            false,
                                            true,
                                        ));
                                    }
                                }
                            }
                        }
                    }

                    last = offsets;

                    // BBS: refer to superslicer. Store the surface for top infill
                    // if only_one_wall_top.
                    if i == 0
                        && i != loop_number
                        && self.config.only_one_wall_top()
                        && !surface.is_bridge()
                        && self.upper_slices.is_some()
                    {
                        let (nt, tf, fc) = self.split_top_surfaces(&last, &top_fills);
                        top_fills = tf;
                        last = nt;
                        fill_clip = fc;
                    }

                    if i == loop_number && (!has_gap_fill || self.config.sparse_infill_density() == 0.) {
                        // The last run of this loop is executed to collect gaps
                        // for gap fill. As the gap fill is either disabled or not...
                        break;
                    }

                    i += 1;
                }

                // Nest loops: holes first.
                nest_holes(&mut holes, &mut contours, loop_number);
                // Nest contour loops.
                nest_contours(&mut contours, loop_number);

                // At this point, all loops should be in contours[0].
                let mut steep_overhang_contour = false;
                let mut steep_overhang_hole = false;
                let wall_direction = self.config.wall_direction();
                if wall_direction != WallDirection::Auto {
                    // Skip steep overhang detection if the wall direction is specified.
                    steep_overhang_contour = true;
                    steep_overhang_hole = true;
                }
                let first_level = std::mem::take(&mut contours[0]);
                let mut entities = traverse_loops(
                    self,
                    &first_level,
                    &mut thin_walls,
                    &mut steep_overhang_contour,
                    &mut steep_overhang_hole,
                );
                // All walls are counter-clockwise initially, so we don't need to
                // reorient them if that's what we want.
                if wall_direction != WallDirection::CounterClockwise {
                    reorient_perimeters(
                        &mut entities,
                        steep_overhang_contour,
                        steep_overhang_hole,
                        // Reverse internal only if the wall direction is auto.
                        self.config.overhang_reverse_internal_only() && wall_direction == WallDirection::Auto,
                    );
                }

                // If a brim will be printed, reverse the order of perimeters so
                // that we continue inwards after having finished the brim.
                // TODO: add test for perimeter order
                let is_outer_wall_first = self.config.wall_sequence() == WallSequence::OuterInner;
                if is_outer_wall_first
                    // BBS: always print the outer wall first when there indeed is a brim.
                    || (self.layer_id == 0
                        && self.object_config.brim_type() == BrimType::OuterOnly
                        && self.object_config.brim_width() > 0.)
                {
                    entities.reverse();
                } else if self.config.wall_sequence() == WallSequence::InnerOuterInner && self.layer_id > 0 {
                    // Orca: sandwich mode. Apply after the 1st layer.
                    // Reverse all entities - order them from external to internal.
                    entities.reverse();
                    if entities.entities.len() > 2 {
                        // 3 walls minimum needed to do inner-outer-inner ordering.
                        sandwich_reorder_classic(&mut entities);
                    }
                }

                // Append perimeters for this slice as a collection.
                if !entities.is_empty() {
                    self.out
                        .loops
                        .append_entity(ExtrusionEntity::Collection(entities));
                }
            } // for each loop of an island

            // Fill gaps.
            if !gaps.is_empty() {
                let gaps_ex = collapse_gaps(&gaps, perimeter_width, perimeter_spacing);
                let min = 0.2 * perimeter_width as f64 * (1. - INSET_OVERLAP_TOLERANCE);
                let max = 2. * perimeter_spacing as f64;
                let mut polylines: ThickPolylines = ThickPolylines::new();
                for ex in &gaps_ex {
                    // BBS: use DP simplify to avoid duplicated points and
                    // accelerate the medial-axis calculation as well.
                    let mut ex = ex.clone();
                    ex.douglas_peucker(surface_simplify_resolution);
                    polylines.extend(medial_axis_thick(&ex, min, max));
                }
                // not ported: GAPS_OF_PERIMETER_DEBUG_TO_SVG.

                // SoftFever: filter out tiny gap fills.
                let filter_out = scale_(self.config.filter_out_gap_fill());
                polylines.retain(|p| p.length() >= filter_out);

                if !polylines.is_empty() {
                    let mut gap_fill = ExtrusionEntityCollection::new();
                    crate::fill::variable_width::variable_width(
                        &polylines,
                        ExtrusionRole::GapFill,
                        &self.solid_infill_flow,
                        &mut gap_fill.entities,
                    );
                    // Make sure we don't infill narrow parts that are already
                    // gap-filled (we only consider this surface's gaps to reduce
                    // the diff() complexity). Growing actual extrusions ensures
                    // that gaps not filled by the medial axis are not subtracted
                    // from fill surfaces (they might be too short gaps that the
                    // medial axis skips but infill might join with other infill
                    // regions and use zigzag).
                    //FIXME Vojtech: This grows by a rounded extrusion width, not
                    // by line spacing, therefore it may cover the area, but not
                    // the volume.
                    let mut covered = Polygons::new();
                    gap_fill.polygons_covered_by_width(&mut covered, 10.);
                    last = diff_ex(&last, &covered);
                    self.out.gap_fill.entities.extend(gap_fill.entities);
                }
            }

            // Create one more offset to be used as the boundary for fill: we
            // offset by half the perimeter spacing (to get to the actual infill
            // boundary) and then we offset back and forth by half the infill
            // spacing to only consider the non-collapsing regions.
            let mut inset: CoordT = if loop_number < 0 {
                0
            } else if loop_number == 0 {
                // one loop
                ext_perimeter_spacing / 2
            } else {
                // two or more loops
                perimeter_spacing / 2
            };

            // Only apply the infill overlap if we actually have one perimeter.
            let mut infill_peri_overlap: CoordT = 0;
            let mut top_infill_peri_overlap: CoordT = 0;
            if inset > 0 {
                let over = unscale(inset + solid_infill_spacing / 2);
                if self.layer_id == 0 || self.upper_slices.is_none() {
                    infill_peri_overlap =
                        scale_(percent_abs(self.config.top_bottom_infill_wall_overlap(), over)) as CoordT;
                } else {
                    infill_peri_overlap =
                        scale_(percent_abs(self.config.infill_wall_overlap(), over)) as CoordT;
                    top_infill_peri_overlap =
                        scale_(percent_abs(self.config.top_bottom_infill_wall_overlap(), over)) as CoordT;
                }
                inset -= infill_peri_overlap;
            }

            // Simplify the infill contours according to the resolution.
            let mut pp = Polygons::new();
            for ex in &last {
                ex.simplify_p_into(self.m_scaled_resolution, &mut pp);
            }
            let not_filled_exp = union_ex(&pp);
            // Collapse too narrow infill areas.
            let min_perimeter_infill_spacing =
                (solid_infill_spacing as f64 * (1. - INSET_OVERLAP_TOLERANCE)) as CoordT;

            let mut infill_exp = offset2_ex(
                &not_filled_exp,
                (-inset as f64 - min_perimeter_infill_spacing as f64 / 2.) as f32,
                (min_perimeter_infill_spacing as f64 / 2.) as f32,
            );
            // Append infill areas to fill_surfaces. If there are any top_fills,
            // grow them by ext_perimeter_spacing/2 to have the real un-anchored fill.
            let top_infill_exp = intersection_ex(
                &fill_clip,
                &offset_ex(&top_fills, (ext_perimeter_spacing / 2) as f32),
            );
            if !top_fills.is_empty() {
                infill_exp = union_ex_two(
                    &infill_exp,
                    &offset_ex(&top_infill_exp, top_infill_peri_overlap as f32),
                );
            }
            self.out
                .fill_surfaces
                .append_expolygons(&infill_exp, SurfaceType::Internal);

            self.apply_extra_perimeters(&mut infill_exp);

            // BBS: get the no-overlap infill expolygons.
            {
                let mut poly_without_overlap: ExPolygons =
                    if min_perimeter_infill_spacing / 2 > infill_peri_overlap {
                        offset2_ex(
                            &not_filled_exp,
                            (-inset as f64 - min_perimeter_infill_spacing as f64 / 2.) as f32,
                            (min_perimeter_infill_spacing / 2 - infill_peri_overlap) as f32,
                        )
                    } else {
                        offset_ex(&not_filled_exp, (-inset - infill_peri_overlap) as f32)
                    };
                if !top_fills.is_empty() {
                    poly_without_overlap = union_ex_two(&poly_without_overlap, &top_infill_exp);
                }
                self.out.fill_no_overlap.extend(poly_without_overlap);
            }
        } // for each island
    }
}

/// The "nest loops: holes first" block of `process_classic`.
///
/// Preserved quirk: a hole first looks for a *deeper* hole to be a child of
/// (`t` ascending from `d + 1`), and only if none contains it does it look for a
/// contour, scanning contours from the *innermost* depth outwards
/// (`t` descending from `loop_number`). The erase-and-step-back
/// (`holes_d.erase(begin + i); --i;`) is what the `while` here reproduces.
fn nest_holes(
    holes: &mut [PerimeterGeneratorLoops],
    contours: &mut [PerimeterGeneratorLoops],
    loop_number: i32,
) {
    for d in 0..=loop_number.max(-1) {
        if d < 0 {
            continue;
        }
        let d = d as usize;
        let mut i = 0usize;
        while i < holes[d].len() {
            let first_point = holes[d][i].polygon.points[0];
            let mut placed = false;
            // Find the hole loop that contains this one, if any.
            'outer: for t in (d + 1)..=(loop_number.max(0) as usize) {
                if t >= holes.len() {
                    break;
                }
                for j in 0..holes[t].len() {
                    if holes[t][j].polygon.contains(first_point) {
                        let lp = holes[d].remove(i);
                        holes[t][j].children.push(lp);
                        placed = true;
                        break 'outer;
                    }
                }
            }
            if !placed {
                // If no hole contains this hole, find the contour loop that
                // contains it.
                'outer2: for t in (0..=(loop_number.max(0) as usize)).rev() {
                    if t >= contours.len() {
                        continue;
                    }
                    for j in 0..contours[t].len() {
                        if contours[t][j].polygon.contains(first_point) {
                            let lp = holes[d].remove(i);
                            contours[t][j].children.push(lp);
                            placed = true;
                            break 'outer2;
                        }
                    }
                }
            }
            if !placed {
                i += 1;
            }
        }
    }
}

/// The "nest contour loops" block of `process_classic`: depth descending, each
/// contour re-parented onto the outermost contour that contains it.
fn nest_contours(contours: &mut [PerimeterGeneratorLoops], loop_number: i32) {
    let mut d = loop_number;
    while d >= 1 {
        let du = d as usize;
        let mut i = 0usize;
        while i < contours[du].len() {
            let first_point = contours[du][i].polygon.points[0];
            let mut placed = false;
            for t in (0..du).rev() {
                for j in 0..contours[t].len() {
                    if contours[t][j].polygon.contains(first_point) {
                        let lp = contours[du].remove(i);
                        contours[t][j].children.push(lp);
                        placed = true;
                        break;
                    }
                }
                if placed {
                    break;
                }
            }
            if !placed {
                i += 1;
            }
        }
        d -= 1;
    }
}

/// The inner-outer-inner ("sandwich mode") reordering of `process_classic`,
/// operating on the already-reversed entity list.
///
/// This is a mechanical transcription of upstream's two-phase index shuffle: a
/// first pass that pulls every `inset_idx == 1` wall ahead of the
/// `inset_idx >= 2` ones per island, then the island-by-island
/// inside-out/outside-in interleave.
fn sandwich_reorder_classic(entities: &mut ExtrusionEntityCollection) {
    // Phase 1: bring the first internal perimeters ahead of the second internal ones.
    let mut reordered = ExtrusionEntityCollection::new();
    let mut skipped = ExtrusionEntityCollection::new();
    let mut found_second_internal = false;
    for e in &entities.entities {
        match entity_inset_idx(e) {
            0 => {
                // External perimeter. New island: move the skipped extrusions to
                // the reordered array.
                if found_second_internal {
                    reordered.entities.append(&mut skipped.entities);
                }
                reordered.entities.push(e.clone());
            }
            1 => reordered.entities.push(e.clone()),
            _ => {
                skipped.entities.push(e.clone());
                found_second_internal = true;
            }
        }
    }
    if entities.entities.len() > reordered.entities.len() {
        // We didn't find any more islands, so move the remaining skipped
        // perimeters to the reordered extrusions list.
        reordered.entities.append(&mut skipped.entities);
    }

    // Phase 2: the sandwich interleave.
    let mut position: i32 = 0;
    while (position as usize) < reordered.entities.len() {
        let (mut outer, mut first_internal, mut second_internal) = (-1i32, -1i32, -1i32);
        let mut current_perimeter: i32 = -1;
        let mut max_internal = reordered.entities.len() as i32 - 1;
        let mut arr_i = position;
        while (arr_i as usize) < reordered.entities.len() {
            match entity_inset_idx(&reordered.entities[arr_i as usize]) {
                0 => {
                    if outer == -1 {
                        outer = arr_i;
                    }
                }
                1 => {
                    if first_internal == -1 && arr_i > outer && outer != -1 {
                        first_internal = arr_i;
                    }
                }
                2 if second_internal == -1 && arr_i > first_internal && outer != -1 => {
                    second_internal = arr_i;
                }
                _ => {}
            }
            if outer > -1
                && first_internal > -1
                && second_internal > -1
                && entity_inset_idx(&reordered.entities[arr_i as usize]) == 0
            {
                // Found a new external perimeter after we've found all three
                // perimeters to re-order: we entered a new island.
                arr_i -= 1;
                max_internal = arr_i;
                break;
            }
            arr_i += 1;
        }

        if outer > -1 && first_internal > -1 && second_internal > -1 {
            let mut inner_outer: Vec<ExtrusionEntity> = Vec::new();
            // Go inside out towards the external perimeter (perimeters in reverse
            // order) and store all internal perimeters until the first one
            // identified with inset index 2.
            let mut arr_j = max_internal;
            while arr_j >= position {
                if arr_j >= second_internal {
                    inner_outer.push(reordered.entities[arr_j as usize].clone());
                    current_perimeter += 1;
                }
                arr_j -= 1;
            }
            let _ = current_perimeter;
            // Go outside in and map the remaining perimeters (external and first
            // internal wall(s)) using the outside-in wall order.
            for arr_j in position..second_internal {
                inner_outer.push(reordered.entities[arr_j as usize].clone());
            }
            // Replace the perimeter array with the new re-ordered array.
            for arr_j in position..=max_internal {
                let src = (arr_j - position) as usize;
                if src < inner_outer.len() && (arr_j as usize) < entities.entities.len() {
                    entities.entities[arr_j as usize] = inner_outer[src].clone();
                }
            }
        } else {
            break;
        }
        // Go to the next perimeter from the current position to continue scanning
        // for external walls in the same island.
        position = arr_i + 1;
    }
}

// ---------------------------------------------------------------------------
// split_top_surfaces / process_no_bridge / apply_extra_perimeters
// ---------------------------------------------------------------------------

impl PerimeterGenerator<'_> {
    /// `PerimeterGenerator::split_top_surfaces(orig_polygons, top_fills, non_top_polygons, fill_clip)`.
    ///
    /// Returns `(non_top_polygons, top_fills, fill_clip)`; upstream writes them
    /// through three out-parameters and calls it as
    /// `split_top_surfaces(last, top_fills, last, fill_clip)`, i.e. `last` is
    /// both `orig_polygons` and `non_top_polygons`.
    ///
    /// Preserved quirks:
    ///
    /// * `offset_top_surface` is computed and then conditionally reduced by
    ///   *almost the same expression*; when the condition fails it is set to 0.
    /// * `min_width_top_surface` has a floor of `ext_perimeter_spacing / 2 + 10`
    ///   in *scaled* units — the bare `+ 10` is upstream's.
    /// * `bridge_checker` stays empty when there is no lower layer, so
    ///   `delete_bridge` degenerates to `orig_polygons`.
    fn split_top_surfaces(
        &self,
        orig_polygons: &ExPolygons,
        top_fills_in: &ExPolygons,
    ) -> (ExPolygons, ExPolygons, ExPolygons) {
        // other perimeters
        let perimeter_width = self.perimeter_flow.scaled_width();
        let perimeter_spacing = self.perimeter_flow.scaled_spacing();

        // external perimeters
        let ext_perimeter_width = self.ext_perimeter_flow.scaled_width();
        let ext_perimeter_spacing = self.ext_perimeter_flow.scaled_spacing();

        let has_gap_fill = self.config.gap_infill_speed() > 0.;

        // Split the polygons with top / not_top; get the offset from the solid
        // surface anchor.
        let wall_loops = self.config.wall_loops();
        let mut offset_top_surface = scale_(
            0.9 * if wall_loops == 0 {
                0.
            } else {
                unscale(ext_perimeter_width + perimeter_spacing * (wall_loops - 1) as CoordT)
            },
        ) as CoordT;
        // If possible, try to not push the extra perimeters inside the sparse infill.
        let reduce = 0.9
            * if wall_loops <= 1 {
                0.
            } else {
                (perimeter_spacing * (wall_loops - 1) as CoordT) as f64
            };
        if (offset_top_surface as f64) > reduce {
            offset_top_surface -= reduce as CoordT;
        } else {
            offset_top_surface = 0;
        }

        // Don't take too thin areas into account; get the bounding box of `last`.
        let mut last_box = crate::expolygon::get_extents_expolygons(orig_polygons);
        last_box.offset(scaled_epsilon());

        // Skip if the exposed area is smaller than "min_width_top_surface".
        let min_width_top_surface = (ext_perimeter_spacing as f64 / 2. + 10.).max(scale_(
            self.config
                .min_width_top_surface()
                .get_abs_value(unscale(perimeter_width)),
        ));

        // Get the polygons above the polygon of this layer.
        let mut upper_polygons_series_clipped = if self.object_config.interface_shells() {
            let upper_slicer_same_region = self
                .upper_slices_same_region
                .map(|sc| crate::surface::to_expolygons(&sc.surfaces))
                .unwrap_or_default();
            clip_clipper_polygons_with_subject_bbox_expolygons(&upper_slicer_same_region, &last_box, false)
        } else {
            let empty = ExPolygons::new();
            clip_clipper_polygons_with_subject_bbox_expolygons(
                self.upper_slices.unwrap_or(&empty),
                &last_box,
                false,
            )
        };
        upper_polygons_series_clipped = offset(&upper_polygons_series_clipped, min_width_top_surface as f32);

        // Set the clip to a virtual "second perimeter".
        let mut fill_clip = offset_ex(orig_polygons, -(ext_perimeter_spacing as f32));
        // Get the real top surface.
        let mut bridge_checker: ExPolygons = ExPolygons::new();
        let nozzle_diameter = self.wall_filament_nozzle_diameter();
        // Check whether the surface is a bridge or not.
        if let Some(lower_slices) = self.lower_slices {
            // BBS: get the polygons below the polygon of this layer.
            let lower_polygons_series_clipped =
                clip_clipper_polygons_with_subject_bbox_expolygons(lower_slices, &last_box, false);
            let bridge_offset = (ext_perimeter_spacing as f64).max(perimeter_width as f64);
            // SoftFever: improve bridging.
            let bridge_margin = (scale_(crate::libslic3r::BRIDGE_INFILL_MARGIN) as f32)
                .min(scale_(nozzle_diameter * crate::libslic3r::BRIDGE_INFILL_MARGIN / 0.4) as f32);
            bridge_checker = offset_ex(
                &diff_ex_safety(orig_polygons, &lower_polygons_series_clipped),
                (1.5 * bridge_offset + bridge_margin as f64 + perimeter_spacing as f64 / 2.) as f32,
            );
        }
        let delete_bridge = diff_ex_safety(orig_polygons, &bridge_checker);

        let mut top_polygons = diff_ex_safety(&delete_bridge, &upper_polygons_series_clipped);
        // Get the not-top surface, from the "real top" but enlarged by
        // external_infill_margin (and the min_width_top_surface we removed a bit
        // before).
        let temp_gap = diff_ex(&top_polygons, &fill_clip);
        let inner_polygons = diff_ex_safety(
            orig_polygons,
            &offset_ex(
                &top_polygons,
                (offset_top_surface as f64 + min_width_top_surface - ext_perimeter_spacing as f64 / 2.)
                    as f32,
            ),
        );
        // Get the enlarged top surface, by using inner_polygons instead of
        // upper_slices, and clip it so that it is exactly the polygons to fill.
        top_polygons = diff_ex_safety(&fill_clip, &inner_polygons);
        // Increase by half a perimeter the inner space to fill the frontier
        // between last and stored.
        let top_fills = union_ex_two(top_fills_in, &top_polygons);
        // Set the clip to the external wall but go back inside by
        // infill_extrusion_width/2 to be sure the extrusion won't go outside even
        // with a 100% overlap.
        let mut infill_spacing_unscaled = self
            .config
            .sparse_infill_line_width()
            .get_abs_value(nozzle_diameter);
        if infill_spacing_unscaled == 0. {
            infill_spacing_unscaled =
                Flow::auto_extrusion_width(FlowRole::Infill, nozzle_diameter as f32) as f64;
        }
        fill_clip = offset_ex(
            orig_polygons,
            (ext_perimeter_spacing as f64 / 2. - scale_(infill_spacing_unscaled / 2.)) as f32,
        );

        let mut non_top_polygons = intersection_ex(&inner_polygons, orig_polygons);
        if has_gap_fill {
            non_top_polygons = union_ex_two(&non_top_polygons, &temp_gap);
        }
        // not ported: the commented-out SVG dump.
        (non_top_polygons, top_fills, fill_clip)
    }

    /// `PerimeterGenerator::process_no_bridge(Surfaces&, coord_t, coord_t)`:
    /// "Orca: sacrificial bridge layer algorithm ported from SuperSlicer".
    ///
    /// This is the only live caller of [`crate::bridge_detector::BridgeDetector`]
    /// in libslic3r: upstream's other one, `LayerRegion.cpp:793`, sits in the
    /// disabled `#else` half of `process_external_surfaces`. It runs only when
    /// `counterbore_hole_bridging != chbNone`, which is off by default, so a
    /// default profile still never constructs a `BridgeDetector`.
    ///
    /// Upstream's `ExPolygonCollection lower_island(support)` has no counterpart:
    /// the collection is a bare wrapper around an `ExPolygons` and the only thing
    /// read off it is `.expolygons`, so `support` is passed straight through.
    ///
    /// Upstream quirks, preserved:
    ///
    /// * `if (!unsupported.empty())` is tested twice, the second time inside the
    ///   first, where it cannot be false.
    /// * `int numploy = 0;` is declared, never read. Not ported; named here so a
    ///   diff against the C++ still lines up.
    /// * `bool first = true; ... first = false;` in the `chbBridges` loop is
    ///   likewise never read. Not ported.
    /// * The `chbFilled` branch re-tests `counterbore_hole_bridging == chbFilled`
    ///   inside a branch it has already entered; upstream's `chbNoPeri` arm that
    ///   made the outer test wider is commented out.
    /// * Both index walks decrement a `size_t` that may be `0`, wrapping to
    ///   `SIZE_MAX` so that the loop's own `++` brings it back to `0`, i.e. "do
    ///   not advance". They are spelled as "do not advance" here; the wrap is not
    ///   observable.
    /// * `surface` is a raw pointer upstream, re-seated after an erase that moves
    ///   the surface being processed. Here it is the index `surface_idx`, which
    ///   needs no re-seating, but the `surface_idx--` that accompanies the
    ///   re-seat is still applied.
    ///
    /// Not ported: the commented-out `to_draw` / `chbNoPeri` / upper-slices-hole
    /// blocks and their `std::cout` tracing.
    fn process_no_bridge(
        &mut self,
        all_surfaces: &mut Surfaces,
        perimeter_spacing: CoordT,
        ext_perimeter_width: CoordT,
    ) {
        // Store surface for bridge infill to avoid unsupported perimeters (but
        // the first one, this one is always good).
        //
        // `if (counterbore_hole_bridging != chbNone && lower_slices != nullptr && !lower_slices->empty())`
        if self.config.counterbore_hole_bridging() == CounterboreHoleBridgingOption::None {
            return;
        }
        let Some(lower_slices) = self.lower_slices else {
            return;
        };
        if lower_slices.is_empty() {
            return;
        }
        let counterbore = self.config.counterbore_hole_bridging();
        let bridged_infill_margin = scale_(BRIDGE_INFILL_MARGIN) as CoordF;

        let mut surface_idx = 0usize;
        while surface_idx < all_surfaces.len() {
            let mut last: ExPolygons = vec![all_surfaces[surface_idx].expolygon.clone()];
            // Compute our unsupported surface.
            let unsupported = diff_ex_safety(&last, lower_slices);
            if !unsupported.is_empty() {
                // Remove small overhangs.
                let mut unsupported_filtered =
                    offset2_ex(&unsupported, -perimeter_spacing as f32, perimeter_spacing as f32);
                if !unsupported_filtered.is_empty() {
                    // Extract only the useful part of the lower layer. The safety
                    // offset is really needed here.
                    let support = diff_ex_safety(&last, &unsupported);
                    // `if (!unsupported.empty())` a second time; see the doc comment.
                    if !unsupported.is_empty() {
                        // Only consider the part that can be bridged (really, by
                        // the bridge algorithm): first, separate into islands (ie,
                        // each ExPolygon). Only consider the bottom layer that
                        // intersects `unsupported`, to be sure it is only on our
                        // island.
                        //
                        // `ExPolygonCollection lower_island(support);` -> `support`.
                        let mut bridgeable: ExPolygons = ExPolygons::new();
                        for unsupported_island in unsupported_filtered.iter() {
                            // A detector per island.
                            let mut detector = crate::bridge_detector::BridgeDetector::new(
                                unsupported_island.clone(),
                                &support,
                                perimeter_spacing,
                            );
                            if detector.detect_angle(crate::geometry::deg2rad(self.config.bridge_angle())) {
                                crate::expolygon::expolygons_append(
                                    &mut bridgeable,
                                    &union_ex(&detector.coverage(-1., true)),
                                );
                            }
                        }
                        if !bridgeable.is_empty() {
                            // Check if we get everything or just the bridgeable area.
                            if counterbore == CounterboreHoleBridgingOption::Filled {
                                self.no_bridge_filter_convex_islands(
                                    &mut unsupported_filtered,
                                    &bridgeable,
                                    &last,
                                    perimeter_spacing,
                                    bridged_infill_margin,
                                );
                                unsupported_filtered = intersection_ex(
                                    &last,
                                    &offset2_ex(
                                        &unsupported_filtered,
                                        -(perimeter_spacing as f32) / 2.,
                                        bridged_infill_margin as f32 + perimeter_spacing as f32 / 2.,
                                    ),
                                );
                                // See the doc comment: this re-test can only be true.
                                if counterbore == CounterboreHoleBridgingOption::Filled {
                                    surface_idx = no_bridge_punch_holes(
                                        all_surfaces,
                                        &mut unsupported_filtered,
                                        surface_idx,
                                        perimeter_spacing,
                                        bridged_infill_margin,
                                    );
                                }
                                // Upstream TODO: add other polys as holes inside
                                // this one (-margin).
                            } else if counterbore == CounterboreHoleBridgingOption::Bridges {
                                no_bridge_carve_bridges(
                                    &mut unsupported_filtered,
                                    &mut last,
                                    &bridgeable,
                                    perimeter_spacing,
                                    ext_perimeter_width,
                                    bridged_infill_margin,
                                );
                            } else {
                                unsupported_filtered.clear();
                            }
                        } else {
                            unsupported_filtered.clear();
                        }
                    }

                    if !unsupported_filtered.is_empty() {
                        // Add this directly to the infill list. This will avoid
                        // throwing wrong offsets into good polygons.
                        self.out
                            .fill_surfaces
                            .append_expolygons(&unsupported_filtered, SurfaceType::Internal);

                        // Store the results.
                        last = diff_ex_safety(&last, &unsupported_filtered);
                        // Remove "thin air" polygons (note: it assumes that all
                        // polygons below will be extruded).
                        let mut i = 0usize;
                        while i < last.len() {
                            if intersection_ex(&support, std::slice::from_ref(&last[i])).is_empty() {
                                self.out
                                    .fill_surfaces
                                    .append_expolygons(std::slice::from_ref(&last[i]), SurfaceType::Internal);
                                last.remove(i);
                            } else {
                                i += 1;
                            }
                        }
                    }
                }
            }
            if last.is_empty() {
                all_surfaces.remove(surface_idx);
                // `surface_idx--` then the loop's `++`: do not advance.
            } else {
                all_surfaces[surface_idx].expolygon = last[0].clone();
                for expoly in last.iter().skip(1) {
                    let templ = Surface::from_template(&all_surfaces[surface_idx], expoly.clone());
                    all_surfaces.push(templ);
                }
                surface_idx += 1;
            }
        }
    }

    /// The `chbFilled` island filter of
    /// [`PerimeterGenerator::process_no_bridge`]: drop every unsupported island
    /// that is not a convex, actually-bridgeable, non-overhanging blob.
    ///
    /// Split out of the C++ only because the nesting there is ten levels deep;
    /// the body is a straight transcription.
    fn no_bridge_filter_convex_islands(
        &self,
        unsupported_filtered: &mut ExPolygons,
        bridgeable: &ExPolygons,
        last: &ExPolygons,
        perimeter_spacing: CoordT,
        bridged_infill_margin: CoordF,
    ) {
        let mut i = 0usize;
        while i < unsupported_filtered.len() {
            let poly_unsupp = unsupported_filtered[i].clone();
            let contour_simplified = polygon_simplify(&poly_unsupp.contour, perimeter_spacing as f64);
            let mut poly_unsupp_bigger = poly_unsupp.clone();
            let contour_bigger = offset(&poly_unsupp_bigger.contour, bridged_infill_margin as f32);
            if contour_bigger.len() == 1 {
                poly_unsupp_bigger.contour = contour_bigger[0].clone();
            }

            // Check convex, has some bridge, not overhang.
            let keep = contour_simplified.len() == 1
                && contour_bigger.len() == 1
                && contour_simplified[0].concave_points(0.).is_empty()
                && !intersection_ex(bridgeable, std::slice::from_ref(&poly_unsupp)).is_empty()
                && cu_diff_ex(
                    std::slice::from_ref(&poly_unsupp_bigger),
                    &union_ex_two(
                        last,
                        &offset_ex(
                            bridgeable,
                            bridged_infill_margin as f32 + perimeter_spacing as f32 / 2.,
                        ),
                    ),
                    ApplySafetyOffset::Yes,
                )
                .is_empty();
            if keep {
                // Ok, keep it.
                i += 1;
            } else {
                unsupported_filtered.remove(i);
            }
        }
    }

    /// `PerimeterGenerator::apply_extra_perimeters(ExPolygons& infill_area)`.
    fn apply_extra_perimeters(&mut self, infill_area: &mut ExPolygons) {
        if self.m_spiral_vase
            || self.lower_slices.is_none()
            || !self.config.detect_overhang_wall()
            || !self.config.extra_perimeters_on_overhangs()
            || self.config.wall_loops() <= 0
            || self.layer_id <= self.object_config.raft_layers()
        {
            return;
        }
        // Generate extra perimeters on overhang areas, and cut them to these
        // parts only, to save print time and material.
        let (extra_perimeters, filled_area) = generate_extra_perimeters_over_overhangs(
            infill_area.clone(),
            &self.m_lower_slices_polygons,
            self.config.wall_loops(),
            &self.overhang_flow,
        );
        if extra_perimeters.is_empty() {
            return;
        }

        // `this->loops->entities.back()` is the island collection appended by
        // `process_classic` / `process_arachne` just above.
        let Some(ExtrusionEntity::Collection(this_islands_perimeters)) = self.out.loops.entities.last_mut()
        else {
            return;
        };
        let mut new_perimeters = ExtrusionEntityCollection::new();
        new_perimeters.no_sort = this_islands_perimeters.no_sort;
        for paths in &extra_perimeters {
            new_perimeters.append_paths(paths);
        }
        new_perimeters
            .entities
            .append(&mut this_islands_perimeters.entities);
        std::mem::swap(this_islands_perimeters, &mut new_perimeters);

        let orig_surfaces = std::mem::take(&mut self.out.fill_surfaces);
        for surface in &orig_surfaces.surfaces {
            let new_surfaces = diff_ex(std::slice::from_ref(&surface.expolygon), &filled_area);
            self.out
                .fill_surfaces
                .append_expolygons_templ(&new_surfaces, surface);
        }
    }
}

/// `Polygon::simplify(double tolerance)`.
///
/// Not a `polygon.rs` export: that module belongs to another agent this wave, so
/// the four lines live here (AGENTS.md rule 9). Move them to
/// [`crate::polygon::Polygon`] when it is free; this helper is then redundant.
///
/// Upstream quirk, preserved: the first point is repeated at the end so that
/// Douglas-Peucker runs over the closing edge too, then popped again.
fn polygon_simplify(poly: &Polygon, tolerance: f64) -> Polygons {
    // "Works on CCW polygons only, CW contour will be reoriented to CCW by
    // Clipper's simplify_polygons()!"
    debug_assert!(poly.is_counter_clockwise());
    let mut points = poly.points.clone();
    points.push(points[0]);
    let mut p = Polygon::from_points(crate::multipoint::douglas_peucker(&points, tolerance));
    p.points.pop();
    crate::clipper_utils::simplify_polygons(std::slice::from_ref(&p))
}

/// The `chbFilled` hole-punching pass of
/// [`PerimeterGenerator::process_no_bridge`].
///
/// Every unsupported island loses its holes; any *other* surface that was sitting
/// inside one of those holes is shrunk back out of the way and re-added as a hole
/// of the island, so that the sacrificial layer does not print over it. A shrink
/// that splits a surface in two replaces it with both halves at the end of
/// `all_surfaces`.
///
/// Returns the possibly-adjusted `surface_idx`: upstream re-seats its `surface`
/// pointer and decrements the index when the erase happened before it.
fn no_bridge_punch_holes(
    all_surfaces: &mut Surfaces,
    unsupported_filtered: &mut ExPolygons,
    mut surface_idx: usize,
    perimeter_spacing: CoordT,
    bridged_infill_margin: CoordF,
) -> usize {
    for expol in unsupported_filtered.iter_mut() {
        // Check if the holes will not be covered by the upper layer.
        //
        // Upstream TODO, and its whole `upper_slices` experiment, is commented
        // out there; only the unconditional `expol.holes.clear()` runs.
        expol.holes.clear();

        // Detect inside volume.
        let mut surface_idx_other = 0usize;
        while surface_idx_other < all_surfaces.len() {
            if surface_idx == surface_idx_other {
                surface_idx_other += 1;
                continue;
            }
            let intersects = !intersection_ex(
                std::slice::from_ref(&*expol),
                std::slice::from_ref(&all_surfaces[surface_idx_other].expolygon),
            )
            .is_empty();
            if !intersects {
                surface_idx_other += 1;
                continue;
            }
            // This means that `other_surf` was inside an `expol` hole; as we
            // removed them, we need to add a new one.
            let new_poly = offset2_ex(
                std::slice::from_ref(&all_surfaces[surface_idx_other].expolygon),
                -(bridged_infill_margin as f32) - perimeter_spacing as f32,
                perimeter_spacing as f32,
            );
            if new_poly.len() == 1 {
                all_surfaces[surface_idx_other].expolygon = new_poly[0].clone();
                let mut hole = new_poly[0].contour.clone();
                hole.make_clockwise();
                expol.holes.push(hole);
                surface_idx_other += 1;
            } else {
                // `new_poly.len() == 0` takes this branch too, with an empty
                // loop: the surface is erased and nothing replaces it.
                for new in &new_poly {
                    let new_surf = Surface::from_template(&all_surfaces[surface_idx_other], new.clone());
                    all_surfaces.push(new_surf);
                    let mut hole = new.contour.clone();
                    hole.make_clockwise();
                    expol.holes.push(hole);
                }
                all_surfaces.remove(surface_idx_other);
                if surface_idx_other < surface_idx {
                    surface_idx -= 1;
                }
                // `surface_idx_other--` then the loop's `++`: do not advance.
            }
        }
    }
    surface_idx
}

/// The `chbBridges` pass of [`PerimeterGenerator::process_no_bridge`]: keep only
/// the part of each unsupported island a bridge can actually reach, grow it back
/// out by the bridged-infill margin without letting it spill into the
/// unbridgeable remainder, and cut the island out of `last`.
fn no_bridge_carve_bridges(
    unsupported_filtered: &mut ExPolygons,
    last: &mut ExPolygons,
    bridgeable: &ExPolygons,
    perimeter_spacing: CoordT,
    ext_perimeter_width: CoordT,
    bridged_infill_margin: CoordF,
) {
    let ext_perimeter_width_f = ext_perimeter_width as f32;
    // Simplify to avoid most of the artefacts from printing lines.
    let mut bridgeable_simplified: ExPolygons = ExPolygons::new();
    for poly in bridgeable {
        poly.simplify_into(perimeter_spacing as f64, &mut bridgeable_simplified);
    }
    bridgeable_simplified = offset2_ex(
        &bridgeable_simplified,
        -ext_perimeter_width_f,
        ext_perimeter_width_f,
    );
    // Upstream then has a run of commented-out alternatives and four FIXMEs; not
    // ported.

    let mut unbridgeable: ExPolygons = unsupported_filtered.clone();
    for expol in unbridgeable.iter_mut() {
        expol.holes.clear();
    }
    unbridgeable = diff_ex(&unbridgeable, &bridgeable_simplified);
    unbridgeable = offset2_ex(
        &unbridgeable,
        -ext_perimeter_width_f * 2.,
        ext_perimeter_width_f * 2.,
    );
    let mut bridges_temp = offset2_ex(
        &cu_intersection_ex(
            last,
            &diff_ex(unsupported_filtered, &unbridgeable),
            ApplySafetyOffset::Yes,
        ),
        -ext_perimeter_width_f / 4.,
        ext_perimeter_width_f / 4.,
    );
    // Remove the overhangs section from the surface polygons.
    let reference: ExPolygons = last.clone();
    *last = diff_ex(last, unsupported_filtered);
    let mut offset_to_do = bridged_infill_margin;
    // Upstream's `bool first` is written twice and never read; not ported.
    unbridgeable = diff_ex(&unbridgeable, &offset_ex(&bridges_temp, ext_perimeter_width_f));
    while offset_to_do > ext_perimeter_width as f64 * 1.5 {
        unbridgeable = cu_offset2_ex(
            &unbridgeable,
            -ext_perimeter_width_f / 4.,
            ext_perimeter_width_f * 2.25,
            slic3r_clipper::JoinType::Square,
            DEFAULT_MITER_LIMIT,
        );
        bridges_temp = diff_ex(&bridges_temp, &unbridgeable);
        bridges_temp = offset_ex_jt(
            &bridges_temp,
            ext_perimeter_width_f,
            slic3r_clipper::JoinType::Miter,
            6.,
        );
        unbridgeable = diff_ex(&unbridgeable, &offset_ex(&bridges_temp, ext_perimeter_width_f));
        offset_to_do -= ext_perimeter_width as f64;
    }
    unbridgeable = offset_ex_jt(
        &unbridgeable,
        ext_perimeter_width_f + offset_to_do as f32,
        slic3r_clipper::JoinType::Square,
        DEFAULT_MITER_LIMIT,
    );
    bridges_temp = diff_ex(&bridges_temp, &unbridgeable);
    *unsupported_filtered = offset_ex(&bridges_temp, offset_to_do as f32);
    *unsupported_filtered = intersection_ex(unsupported_filtered, &reference);
}

/// `diff_ex(subject, clip, ApplySafetyOffset::Yes)`.
fn diff_ex_safety<C: AsPaths + ?Sized>(subject: &ExPolygons, clip: &C) -> ExPolygons {
    cu_diff_ex(subject, clip, ApplySafetyOffset::Yes)
}

// ---------------------------------------------------------------------------
// Extra perimeters over overhangs (ported from PrusaSlicer, author Pavel Mikus)
// ---------------------------------------------------------------------------

/// `paths_touch(const ExtrusionPath&, const ExtrusionPath&, double limit_distance)`.
///
/// Upstream uses `AABBTreeLines::LinesDistancer`, which is not ported; the same
/// predicate ("at least one point of one path is within `limit_distance` of the
/// other path") is computed by a direct scan. This is O(n*m) instead of
/// O(n log m) but yields the same answer.
fn paths_touch(path_one: &ExtrusionPath, path_two: &ExtrusionPath, limit_distance: f64) -> bool {
    let lines_two = path_two.as_polyline().lines();
    for pt in &path_one.polyline.points {
        if min_distance_to_lines(*pt, &lines_two) < limit_distance {
            return true;
        }
    }
    let lines_one = path_one.as_polyline().lines();
    for pt in &path_two.polyline.points {
        if min_distance_to_lines(*pt, &lines_one) < limit_distance {
            return true;
        }
    }
    false
}

/// `LinesDistancer::distance_from_lines<false>(point)`: the unsigned distance
/// from a point to the closest of a set of segments.
fn min_distance_to_lines(p: Point, lines: &[crate::line::Line]) -> f64 {
    let mut best = f64::MAX;
    for l in lines {
        let d = l.distance_to(p);
        if d < best {
            best = d;
        }
    }
    best
}

/// `reconnect_polylines(const Polylines&, double limit_distance)`.
///
/// Preserved quirk: the four endpoint tests compare *squared* norms against
/// `limit_distance * limit_distance`, and the third branch reverses twice.
/// Upstream collects the survivors out of an `unordered_map`, so its output order
/// is unspecified; this keeps them in ascending index order, which is
/// deterministic.
fn reconnect_polylines(polylines: &Polylines, limit_distance: f64) -> Polylines {
    if polylines.is_empty() {
        return polylines.clone();
    }
    let limit_sq = limit_distance * limit_distance;

    let mut connected: HashMap<usize, Polyline> = HashMap::with_capacity(polylines.len());
    for (i, pl) in polylines.iter().enumerate() {
        if !pl.points.is_empty() {
            connected.insert(i, pl.clone());
        }
    }

    for a in 0..polylines.len() {
        if !connected.contains_key(&a) {
            continue;
        }
        for b in (a + 1)..polylines.len() {
            if !connected.contains_key(&b) {
                continue;
            }
            let base = connected[&a].clone();
            let next = connected[&b].clone();
            let d = |p: Point, q: Point| (p - q).to_vec2d().squared_norm();
            let (bl, bf) = (*base.last_point(), *base.first_point());
            let (nl, nf) = (*next.last_point(), *next.first_point());
            let merged = if d(bl, nf) < limit_sq {
                let mut m = base;
                m.append_polyline(&next);
                Some(m)
            } else if d(bl, nl) < limit_sq {
                let mut m = base;
                m.points.extend(next.points.iter().rev().copied());
                Some(m)
            } else if d(bf, nl) < limit_sq {
                let mut m = next;
                m.append_polyline(&base);
                m.reverse();
                Some(m)
            } else if d(bf, nf) < limit_sq {
                let mut m = base;
                m.reverse();
                m.append_polyline(&next);
                m.reverse();
                Some(m)
            } else {
                None
            };
            if let Some(m) = merged {
                connected.insert(a, m);
                connected.remove(&b);
            }
        }
    }

    let mut keys: Vec<usize> = connected.keys().copied().collect();
    keys.sort_unstable();
    keys.into_iter().map(|k| connected.remove(&k).unwrap()).collect()
}

/// `sort_extra_perimeters(const ExtrusionPaths&, int index_of_first_unanchored, double extrusion_spacing)`.
///
/// Preserved quirks, both upstream bugs that change the output and so must be
/// kept:
///
/// * the inner "pick the next path" rescan starts at `next_idx + 1` *after*
///   `next_idx` has been reset to `null_idx` (`size_t(-1)`), so `next_idx + 1`
///   wraps to 0 and the scan really starts from the beginning;
/// * `dependencies[next_idx].insert(null_idx)` marks a path as consumed by
///   giving it a dependency on a non-existent path.
fn sort_extra_perimeters(
    extra_perims: &ExtrusionPaths,
    index_of_first_unanchored: usize,
    extrusion_spacing: f64,
) -> ExtrusionPaths {
    if extra_perims.is_empty() {
        return ExtrusionPaths::new();
    }
    const NULL_IDX: usize = usize::MAX;

    let mut dependencies: Vec<HashSet<usize>> = vec![HashSet::new(); extra_perims.len()];
    for path_idx in 0..extra_perims.len() {
        for prev_path_idx in 0..path_idx {
            if paths_touch(
                &extra_perims[path_idx],
                &extra_perims[prev_path_idx],
                extrusion_spacing * 1.5,
            ) {
                dependencies[path_idx].insert(prev_path_idx);
            }
        }
    }

    let mut processed = vec![false; extra_perims.len()];
    for p in processed.iter_mut().take(index_of_first_unanchored) {
        *p = true;
    }

    for _ in index_of_first_unanchored..extra_perims.len() {
        let mut change = false;
        for path_idx in index_of_first_unanchored..extra_perims.len() {
            if processed[path_idx] {
                continue;
            }
            let has_processed_dep = dependencies[path_idx].iter().any(|&dep| processed[dep]);
            if has_processed_dep {
                let unprocessed: Vec<usize> = dependencies[path_idx]
                    .iter()
                    .copied()
                    .filter(|&it| !processed[it])
                    .collect();
                for it in unprocessed {
                    dependencies[it].insert(path_idx);
                    dependencies[path_idx].remove(&it);
                }
                processed[path_idx] = true;
                change = true;
            }
        }
        if !change {
            break;
        }
    }

    let mut current_point = extra_perims[0].first_point();
    let mut sorted_paths: ExtrusionPaths = ExtrusionPaths::new();
    let mut next_idx = NULL_IDX;
    let mut reverse = false;
    loop {
        if next_idx == NULL_IDX {
            // Find the next path index to print.
            let mut dist = f64::MAX;
            for path_idx in 0..extra_perims.len() {
                if !dependencies[path_idx].is_empty() {
                    continue;
                }
                let path = &extra_perims[path_idx];
                let dist_a = (path.first_point() - current_point).to_vec2d().squared_norm();
                if dist_a < dist {
                    dist = dist_a;
                    next_idx = path_idx;
                    reverse = false;
                }
                let dist_b = (path.last_point() - current_point).to_vec2d().squared_norm();
                if dist_b < dist {
                    dist = dist_b;
                    next_idx = path_idx;
                    reverse = true;
                }
            }
            if next_idx == NULL_IDX {
                break;
            }
        } else {
            let mut path = extra_perims[next_idx].clone();
            if reverse {
                path.reverse();
            }
            sorted_paths.push(path);
            debug_assert!(dependencies[next_idx].is_empty());
            dependencies[next_idx].insert(NULL_IDX);
            current_point = sorted_paths.last().unwrap().last_point();
            let consumed = next_idx;
            for deps in dependencies.iter_mut() {
                deps.remove(&consumed);
            }
            let mut dist = f64::MAX;
            next_idx = NULL_IDX;

            // Upstream bug, preserved: `next_idx` was just reset, so
            // `next_idx + 1` wraps around to 0 and the scan covers everything.
            let start = next_idx.wrapping_add(1);
            for path_idx in start..extra_perims.len() {
                if !dependencies[path_idx].is_empty() {
                    continue;
                }
                let next_path = &extra_perims[path_idx];
                let dist_a = (next_path.first_point() - current_point)
                    .to_vec2d()
                    .squared_norm();
                if dist_a < dist {
                    dist = dist_a;
                    next_idx = path_idx;
                    reverse = false;
                }
                let dist_b = (next_path.last_point() - current_point).to_vec2d().squared_norm();
                if dist_b < dist {
                    dist = dist_b;
                    next_idx = path_idx;
                    reverse = true;
                }
            }
            if dist > scale_(5.0) {
                next_idx = NULL_IDX;
            }
        }
    }

    let mut reconnected: ExtrusionPaths = ExtrusionPaths::with_capacity(sorted_paths.len());
    for path in &sorted_paths {
        let joinable = reconnected.last().is_some_and(|last| {
            (last.last_point() - path.first_point()).to_vec2d().squared_norm()
                < extrusion_spacing * extrusion_spacing * 4.0
        });
        if joinable {
            let pts = path.polyline.points.clone();
            reconnected.last_mut().unwrap().polyline.points.extend(pts);
        } else {
            reconnected.push(path.clone());
        }
    }

    reconnected
        .into_iter()
        .filter(|p| p.length() > 3. * extrusion_spacing)
        .collect()
}

/// `generate_extra_perimeters_over_overhangs(...)`.
///
/// Returns `(extra_perims, filled_area)`; upstream returns a `std::tuple`.
///
/// Both halves of upstream's "is this overhang worth perimeter-ing at all" test
/// are live: the `unbridgeable_area` area test and the
/// `unsupp_dist < total_length(real_overhang) * 0.2` test, the latter through
/// [`crate::bridge_detector::detect_bridging_direction_polygons`]
/// (`detect_bridging_direction(const Polygons&, const Polygons&)`).
fn generate_extra_perimeters_over_overhangs(
    infill_area: ExPolygons,
    lower_slices_polygons: &Polygons,
    perimeter_count: i32,
    overhang_flow: &Flow,
) -> (Vec<ExtrusionPaths>, Polygons) {
    let anchors_size: CoordT = (scale_(EXTERNAL_INFILL_MARGIN) as CoordT)
        .min(overhang_flow.scaled_spacing() * (perimeter_count as CoordT + 1));

    let infill_area_bb = crate::expolygon::get_extents_expolygons(&infill_area).inflated(scaled_epsilon());
    let optimized_lower_slices =
        clip_clipper_polygons_with_subject_bbox(lower_slices_polygons, &infill_area_bb);
    let overhangs = diff(&infill_area, &optimized_lower_slices);

    if overhangs.is_empty() {
        return (Vec::new(), Polygons::new());
    }

    let lower_layer_lines = polygon::to_lines_polygons(&optimized_lower_slices);
    let anchors = intersection(&infill_area, &optimized_lower_slices);
    let inset_anchors = diff(
        &anchors,
        &crate::clipper_utils::expand_jt(
            &overhangs,
            anchors_size as f32 + 0.1 * overhang_flow.scaled_width() as f32,
            EXTRA_PERIMETER_OFFSET_JOIN,
            EXTRA_PERIMETER_OFFSET_MITER,
        ),
    );
    let inset_overhang_area = diff(&infill_area, &inset_anchors);

    let mut inset_overhang_area_left_unfilled: Polygons = Polygons::new();
    let mut extra_perims: Vec<ExtrusionPaths> = Vec::new();

    for overhang in &union_ex(&inset_overhang_area) {
        let overhang_to_cover = crate::expolygon::to_polygons(overhang);
        let expanded_overhang_to_cover =
            expand(&overhang_to_cover, 1.1 * overhang_flow.scaled_spacing() as f32);
        let shrinked_overhang_to_cover =
            shrink(&overhang_to_cover, 0.1 * overhang_flow.scaled_spacing() as f32);

        let real_overhang = intersection(&overhang_to_cover, &overhangs);
        if real_overhang.is_empty() {
            inset_overhang_area_left_unfilled.extend(overhang_to_cover);
            continue;
        }
        let mut overhang_region: ExtrusionPaths = ExtrusionPaths::new();

        let anchoring = intersection(&expanded_overhang_to_cover, &inset_anchors);
        let mut perimeter_polygon = offset(
            &union_(&{
                let mut v = expand(&overhang_to_cover, 0.1 * overhang_flow.scaled_spacing() as f32);
                v.extend(anchoring.iter().cloned());
                v
            }),
            -overhang_flow.scaled_spacing() as f32 * 0.6,
        );

        let anchoring_convex_hull = crate::geometry::convex_hull::convex_hull_polygons(&anchoring);
        let unbridgeable_area = polygon::area_polygons(&diff(
            &real_overhang,
            std::slice::from_ref(&anchoring_convex_hull),
        ));

        // `auto [dir, unsupp_dist] = detect_bridging_direction(real_overhang, anchors);`
        //
        // `dir` is discarded: upstream reads it only inside the
        // `EXTRA_PERIM_DEBUG_FILES` SVG block, which is not ported. `unsupp_dist`
        // is the cost of the best bridging direction, i.e. how much of the
        // overhang's floating edge a bridge in that direction still cannot span,
        // and it is the second half of the skip test below.
        let (_dir, unsupp_dist) =
            crate::bridge_detector::detect_bridging_direction_polygons(&real_overhang, &anchors);

        // not ported: the `EXTRA_PERIM_DEBUG_FILES` SVG dump.

        let skip_extra_perimeters = unbridgeable_area < 0.2 * polygon::area_polygons(&real_overhang)
            && unsupp_dist < polygon::total_length(&real_overhang) * 0.2;

        if skip_extra_perimeters {
            inset_overhang_area_left_unfilled.extend(overhang_to_cover.iter().cloned());
            perimeter_polygon.clear();
        } else {
            // Fill the overhang with perimeters.
            let mut continuation_loops = 2i32;
            while continuation_loops >= 0 {
                let prev = perimeter_polygon.clone();
                // Prepare the next perimeter lines.
                let perimeter = intersection_pl(
                    &polygon::to_polylines(&perimeter_polygon),
                    &shrinked_overhang_to_cover,
                );

                // Do not add the perimeter to the result yet: first check if
                // perimeter_polygon is not empty after shrinking - this would mean
                // that the polygon was possibly too small for a full perimeter
                // loop, and in that case try gap fill first.
                perimeter_polygon = union_(&{
                    let mut v = perimeter_polygon;
                    v.extend(anchoring.iter().cloned());
                    v
                });
                perimeter_polygon = intersection(
                    &offset(&perimeter_polygon, -overhang_flow.scaled_spacing() as f32),
                    &expanded_overhang_to_cover,
                );

                if perimeter_polygon.is_empty() {
                    // Fill possible gaps of a single extrusion width.
                    let shrinked = intersection(
                        &offset(&prev, -0.3 * overhang_flow.scaled_spacing() as f32),
                        &expanded_overhang_to_cover,
                    );
                    if !shrinked.is_empty() {
                        extrusion_paths_append(
                            &mut overhang_region,
                            reconnect_polylines(&perimeter, overhang_flow.scaled_spacing() as f64),
                            ExtrusionRole::OverhangPerimeter,
                            overhang_flow.mm3_per_mm().unwrap_or(0.),
                            overhang_flow.width(),
                            overhang_flow.height(),
                        );
                    }

                    let mut fills: Polylines = Polylines::new();
                    let gap: ExPolygons = if shrinked.is_empty() {
                        offset_ex(&prev, overhang_flow.scaled_spacing() as f32 * 0.5)
                    } else {
                        union_ex(&shrinked)
                    };

                    for ep in &gap {
                        fills.extend(ep.medial_axis(
                            0.75 * overhang_flow.scaled_width() as f64,
                            3.0 * overhang_flow.scaled_spacing() as f64,
                        ));
                    }
                    if !fills.is_empty() {
                        fills = intersection_pl(&fills, &shrinked_overhang_to_cover);
                        extrusion_paths_append(
                            &mut overhang_region,
                            reconnect_polylines(&fills, overhang_flow.scaled_spacing() as f64),
                            ExtrusionRole::OverhangPerimeter,
                            overhang_flow.mm3_per_mm().unwrap_or(0.),
                            overhang_flow.width(),
                            overhang_flow.height(),
                        );
                    }
                    break;
                } else {
                    extrusion_paths_append(
                        &mut overhang_region,
                        reconnect_polylines(&perimeter, overhang_flow.scaled_spacing() as f64),
                        ExtrusionRole::OverhangPerimeter,
                        overhang_flow.mm3_per_mm().unwrap_or(0.),
                        overhang_flow.width(),
                        overhang_flow.height(),
                    );
                }

                if intersection(&perimeter_polygon, &real_overhang).is_empty() {
                    continuation_loops -= 1;
                }

                if prev == perimeter_polygon {
                    break;
                }
            }

            perimeter_polygon = expand(&perimeter_polygon, 0.5 * overhang_flow.scaled_spacing() as f32);
            perimeter_polygon = union_(&{
                let mut v = perimeter_polygon;
                v.extend(anchoring.iter().cloned());
                v
            });
            inset_overhang_area_left_unfilled.extend(perimeter_polygon);

            overhang_region.retain(|p| !p.is_empty());

            if !overhang_region.is_empty() {
                // There is a special case where the first (or last) generated
                // overhang perimeter eats all the anchor space. When this happens,
                // the first overhang perimeter is also a closed loop and needs a
                // special check instead of the simple `is_anchored` lambda, which
                // checks only the first and last point (not very useful on a
                // closed polyline).
                let first_overhang_is_closed_and_anchored = overhang_region[0].first_point()
                    == overhang_region[0].last_point()
                    && !intersection_pl(
                        std::slice::from_ref(&overhang_region[0].polyline),
                        &optimized_lower_slices,
                    )
                    .is_empty();

                let is_anchored = |path: &ExtrusionPath| -> bool {
                    signed_distance_from_lines(
                        path.first_point(),
                        &lower_layer_lines,
                        &optimized_lower_slices,
                    ) <= 0.
                        || signed_distance_from_lines(
                            path.last_point(),
                            &lower_layer_lines,
                            &optimized_lower_slices,
                        ) <= 0.
                };
                if !first_overhang_is_closed_and_anchored {
                    overhang_region.reverse();
                } else {
                    // Upstream bug, preserved: the `if` assigns the *comparison*
                    // to `d` (`double d = lower... < min_dist`), so `d` is 0 or 1
                    // and the rotation almost always lands on index 0.
                    let mut min_dist_idx = 0usize;
                    let mut min_dist = f64::MAX;
                    for i in 0..overhang_region[0].polyline.points.len() {
                        let p = overhang_region[0].polyline.points[i];
                        let d = if signed_distance_from_lines(p, &lower_layer_lines, &optimized_lower_slices)
                            < min_dist
                        {
                            1.0
                        } else {
                            0.0
                        };
                        if d < min_dist {
                            min_dist = d;
                            min_dist_idx = i;
                        }
                    }
                    overhang_region[0].polyline.points.rotate_left(min_dist_idx);
                }
                // std::stable_partition(begin, end, is_anchored)
                let (anchored, unanchored): (Vec<ExtrusionPath>, Vec<ExtrusionPath>) =
                    overhang_region.iter().cloned().partition(&is_anchored);
                let index_of_first_unanchored = anchored.len();
                overhang_region = anchored;
                overhang_region.extend(unanchored);
                overhang_region = sort_extra_perimeters(
                    &overhang_region,
                    index_of_first_unanchored,
                    overhang_flow.scaled_spacing() as f64,
                );
            }
            extra_perims.push(overhang_region);
        }
    }

    inset_overhang_area_left_unfilled = union_(&inset_overhang_area_left_unfilled);
    (
        extra_perims,
        diff(&inset_overhang_area, &inset_overhang_area_left_unfilled),
    )
}

/// `LinesDistancer::distance_from_lines<true>(point)`: negative inside the
/// polygons, positive outside.
fn signed_distance_from_lines(p: Point, lines: &[crate::line::Line], polygons: &Polygons) -> f64 {
    let d = min_distance_to_lines(p, lines);
    if polygon::contains_polygons(polygons, p, true) {
        -d
    } else {
        d
    }
}

// ---------------------------------------------------------------------------
// clip_extrusion (Arachne)
// ---------------------------------------------------------------------------

/// `clip_extrusion(const ClipperLib_Z::Path& subject, const ClipperLib_Z::Paths& clip, ClipType)`.
///
/// The Z coordinate of every point carries the *extrusion width* at that point,
/// so the `ZFillFunction` interpolates it linearly along the subject edge. Both
/// halves are preserved:
///
/// * the callback prefers `e1`, and falls back to `e2` when `e1`'s endpoints both
///   have `z <= 0` (which is how a clip-polygon edge, whose Z is 0, is skipped);
/// * the post-pass repairs the "sporadic" points that still came out with `z == 0`
///   by projecting them back onto the nearest subject edge and interpolating.
///   Upstream's `if (subject.size() <= 2) continue;` guard is kept, which leaves
///   such a point at width 0.
fn clip_extrusion(
    subject: &crate::clipper_utils::ZPath,
    clip: &crate::clipper_utils::ZPaths,
    clip_type: slic3r_clipper::ClipType,
) -> crate::clipper_utils::ZPaths {
    use slic3r_clipper::{IntPointZ, PolyFillType, PolyTree, PolyType};

    let mut clipped_paths: crate::clipper_utils::ZPaths = {
        let mut clipper = slic3r_clipper::Clipper::<IntPointZ>::new();
        clipper.set_z_fill_function(
            |e1bot: &IntPointZ,
             e1top: &IntPointZ,
             e2bot: &IntPointZ,
             e2top: &IntPointZ,
             pt: &mut IntPointZ| {
                let (mut start, mut end) = (*e1bot, *e1top);
                if start.z <= 0 && end.z <= 0 {
                    start = *e2bot;
                    end = *e2top;
                }
                debug_assert!(start.z >= 0 && end.z >= 0);
                // Interpolate the extrusion line width.
                let dx = (end.x - start.x) as f64;
                let dy = (end.y - start.y) as f64;
                let length_sqr = dx * dx + dy * dy;
                let px = (pt.x - start.x) as f64;
                let py = (pt.y - start.y) as f64;
                let dist_sqr = px * px + py * py;
                let t = (dist_sqr / length_sqr).sqrt();
                pt.z = start.z + ((end.z - start.z) as f64 * t) as CoordT;
            },
        );
        clipper
            .add_path(subject, PolyType::Subject, false)
            .expect("ClipperLib: AddPath failed");
        clipper
            .add_paths(clip, PolyType::Clip, true)
            .expect("ClipperLib: AddPaths failed");
        let mut clipped_polytree: PolyTree<IntPointZ> = PolyTree::new();
        clipper
            .execute_poly_tree(
                clip_type,
                &mut clipped_polytree,
                PolyFillType::NonZero,
                PolyFillType::NonZero,
            )
            .expect("ClipperLib: Execute failed");
        slic3r_clipper::poly_tree_into_paths(clipped_polytree)
    };

    // A clipped path could contain vertices from the clip with a Z coordinate
    // equal to zero. For those vertices we must assign a value based on the
    // subject. This happens only in sporadic cases.
    for path in &mut clipped_paths {
        for c_pt in path.iter_mut() {
            if c_pt.z != 0 {
                continue;
            }
            // Find the corresponding line on which this point is located and
            // compute the line width (Z coordinate).
            if subject.len() <= 2 {
                continue;
            }
            let pt = Point::new(c_pt.x, c_pt.y);
            let mut projected_pt_min = Point::new(0, 0);
            let mut it_min = 0usize;
            let mut dist_sqr_min = f64::MAX;
            let mut prev = Point::new(subject[0].x, subject[0].y);
            #[allow(clippy::needless_range_loop)]
            for it in 1..subject.len() {
                let curr = Point::new(subject[it].x, subject[it].y);
                let projected_pt = pt.projection_onto_line(&crate::line::Line::new(prev, curr));
                let dist_sqr = (projected_pt - pt).to_vec2d().squared_norm();
                if dist_sqr < dist_sqr_min {
                    dist_sqr_min = dist_sqr;
                    projected_pt_min = projected_pt;
                    it_min = it - 1;
                }
                prev = curr;
            }
            debug_assert!(it_min + 1 < subject.len());
            let pt_a = Point::new(subject[it_min].x, subject[it_min].y);
            let pt_b = Point::new(subject[it_min + 1].x, subject[it_min + 1].y);
            let line_len = (pt_b - pt_a).to_vec2d().norm();
            let dist = (projected_pt_min - pt_a).to_vec2d().norm();
            c_pt.z = (subject[it_min].z as f64
                + (dist / line_len) * (subject[it_min + 1].z - subject[it_min].z) as f64)
                as CoordT;
        }
    }

    clipped_paths
}

// ---------------------------------------------------------------------------
// thick_polyline_to_multi_path (VariableWidth.cpp) and its two wrappers
// ---------------------------------------------------------------------------

/// `thick_polyline_to_multi_path(const ThickPolyline&, ExtrusionRole, const Flow&, float tolerance, float merge_tolerance)`.
///
/// Ported here rather than in `fill/variable_width.rs`: that module explicitly
/// leaves this function out because `PerimeterGenerator` is its only caller (see
/// its "Not ported" note). Move it to the crate-root `variable_width` module when
/// that module exists.
///
/// Preserved quirks:
///
/// * a segment shorter than `SCALED_EPSILON` is *absorbed* into whichever of the
///   three neighbours exists (current path, next line, last finished path), in
///   that order, and dropped when none does;
/// * the two `--i; continue;` re-visits (after splitting a segment with a large
///   width delta, and after starting a new path because the width jumped) are
///   inside a `for (...; ++i)` loop, so they re-examine the *same* index;
/// * an `erOverhangPerimeter` on a bridge flow keeps the bridge flow verbatim
///   instead of deriving a width from the junction widths.
fn thick_polyline_to_multi_path(
    thick_polyline: &ThickPolyline,
    role: ExtrusionRole,
    flow: &Flow,
    tolerance: f32,
    merge_tolerance: f32,
) -> ExtrusionMultiPath {
    let mut multi_path = ExtrusionMultiPath::new();
    let mut path = ExtrusionPath::with_role(role);
    let mut lines = thick_polyline.thicklines();

    let mut i: i64 = 0;
    while i < lines.len() as i64 {
        let line = lines[i as usize];
        debug_assert!(line.a_width >= scaled_epsilon() && line.b_width >= scaled_epsilon());

        let line_len = line.line().length();
        if line_len < scaled_epsilon() {
            // The line is so tiny that we don't care about its width when we
            // connect it to another line.
            if !path.polyline.points.is_empty() {
                // If the variable path is non-empty, connect this tiny line to it.
                *path.polyline.points.last_mut().unwrap() = line.b;
            } else if (i + 1) < lines.len() as i64 {
                // If there is at least one following line, connect this tiny line to it.
                lines[(i + 1) as usize].a = line.a;
            } else if let Some(last) = multi_path.paths.last_mut() {
                // Connect this tiny line to the last finished path.
                *last.polyline.points.last_mut().unwrap() = line.b;
            }
            // If any of the above isn't satisfied, then remove this tiny line.
            i += 1;
            continue;
        }

        let mut thickness_delta = (line.a_width - line.b_width).abs();
        if thickness_delta > tolerance as f64 {
            let segments = (thickness_delta / tolerance as f64).ceil() as usize;
            let seg_len = line_len / segments as f64;
            let mut pp: Points = Points::new();
            let mut width: Vec<f64> = Vec::new();
            {
                pp.push(line.a);
                width.push(line.a_width);
                let dir = (line.b - line.a).to_vec2d().normalized();
                for j in 1..segments {
                    let d = dir * (j as f64 * seg_len);
                    pp.push(Point::new(
                        (line.a.x as f64 + d.x) as CoordT,
                        (line.a.y as f64 + d.y) as CoordT,
                    ));
                    let w = line.a_width + (j as f64 * seg_len) * (line.b_width - line.a_width) / line_len;
                    width.push(w);
                    width.push(w);
                }
                pp.push(line.b);
                width.push(line.b_width);
                debug_assert_eq!(pp.len(), segments + 1);
                debug_assert_eq!(width.len(), segments * 2);
            }

            // Delete this line and insert the new ones.
            lines.remove(i as usize);
            for j in 0..segments {
                lines.insert(
                    i as usize + j,
                    crate::line::ThickLine::new(pp[j], pp[j + 1], width[2 * j], width[2 * j + 1]),
                );
            }
            // Upstream's `--i; continue;` inside `for (...; ++i)`: revisit the
            // same index.
            continue;
        }

        let w = line.a_width.max(line.b_width);
        let new_flow = if role == ExtrusionRole::OverhangPerimeter && flow.bridge() {
            *flow
        } else {
            flow.with_width(
                crate::libslic3r::unscale_(w) as f32
                    + flow.height() * (1. - 0.25 * std::f64::consts::PI) as f32,
            )
            .unwrap_or(*flow)
        };
        if path.polyline.points.is_empty() {
            path.polyline.points.push(line.a);
            path.polyline.points.push(line.b);
            // Convert from spacing to extrusion width based on the extrusion
            // model of a square extrusion ended with semicircles.
            path.mm3_per_mm = new_flow.mm3_per_mm().unwrap_or(0.);
            path.width = new_flow.width();
            path.height = new_flow.height();
        } else {
            debug_assert!(path.width as f64 >= crate::libslic3r::EPSILON);
            thickness_delta = scale_((path.width - new_flow.width()).abs() as f64);
            if thickness_delta <= merge_tolerance as f64 {
                // The width difference between this line and the current flow
                // (of the previous line) width is within the accepted tolerance.
                path.polyline.points.push(line.b);
            } else {
                // We need to initialize a new line.
                multi_path
                    .paths
                    .push(std::mem::replace(&mut path, ExtrusionPath::with_role(role)));
                // Upstream's `--i;` before the `for`'s `++i`: revisit the same index.
                continue;
            }
        }
        i += 1;
    }
    if path.polyline.is_valid() {
        multi_path.paths.push(path);
    }
    multi_path
}

/// `extrusion_paths_append(ExtrusionPaths&, const ClipperLib_Z::Paths&, ExtrusionRole, const Flow&)`
/// (Arachne/utils/ExtrusionLine.cpp).
fn extrusion_paths_append_zpaths(
    dst: &mut ExtrusionPaths,
    extrusion_paths: &crate::clipper_utils::ZPaths,
    role: ExtrusionRole,
    flow: &Flow,
) {
    for extrusion_path in extrusion_paths {
        if extrusion_path.len() < 2 {
            continue;
        }
        let junctions: Vec<crate::arachne::extrusion_junction::ExtrusionJunction> = extrusion_path
            .iter()
            .map(|p| crate::arachne::extrusion_junction::ExtrusionJunction::new(Point::new(p.x, p.y), p.z, 0))
            .collect();
        let thick_polyline = crate::arachne::extrusion_line::to_thick_polyline(&junctions);
        dst.extend(
            thick_polyline_to_multi_path(
                &thick_polyline,
                role,
                flow,
                scale_(0.05) as f32,
                scaled_epsilon() as f32,
            )
            .paths,
        );
    }
}

/// `extrusion_paths_append(ExtrusionPaths&, const Arachne::ExtrusionLine&, ExtrusionRole, const Flow&)`.
fn extrusion_paths_append_extrusion_line(
    dst: &mut ExtrusionPaths,
    extrusion: &ExtrusionLine,
    role: ExtrusionRole,
    flow: &Flow,
) {
    if extrusion.junctions.len() < 2 {
        return;
    }
    let thick_polyline = crate::arachne::extrusion_line::to_thick_polyline(&extrusion.junctions);
    dst.extend(
        thick_polyline_to_multi_path(
            &thick_polyline,
            role,
            flow,
            scale_(0.05) as f32,
            scaled_epsilon() as f32,
        )
        .paths,
    );
}

// ---------------------------------------------------------------------------
// traverse_extrusions (Arachne)
// ---------------------------------------------------------------------------

/// `struct PerimeterGeneratorArachneExtrusion`.
///
/// Upstream keeps a raw `Arachne::ExtrusionLine*` into the `perimeters` vector so
/// that `apply_fuzzy_skin` can mutate the line in place. Here the ordering pass
/// works on indices into an owned `Vec<ExtrusionLine>` for the same effect.
#[derive(Debug, Clone, Copy)]
struct PerimeterGeneratorArachneExtrusion {
    extrusion: usize,
    /// Indicates whether a closed `ExtrusionLine` is a contour or a hole. Used
    /// only when the `ExtrusionLine` is a closed loop.
    is_contour: bool,
}

/// `traverse_extrusions(const PerimeterGenerator&, std::vector<PerimeterGeneratorArachneExtrusion>&, bool&, bool&)`.
fn traverse_extrusions(
    pg: &PerimeterGenerator<'_>,
    all_extrusions: &mut [ExtrusionLine],
    pg_extrusions: &[PerimeterGeneratorArachneExtrusion],
    steep_overhang_contour: &mut bool,
    steep_overhang_hole: &mut bool,
) -> ExtrusionEntityCollection {
    // Detect steep overhangs. Only calculate the overhang degree on even (from
    // GUI POV) layers.
    let overhangs_reverse = pg.config.overhang_reverse() && pg.layer_id % 2 == 1;

    let mut extrusion_coll = ExtrusionEntityCollection::new();
    for pg_extrusion in pg_extrusions {
        let idx = pg_extrusion.extrusion;
        if all_extrusions[idx].is_empty() {
            continue;
        }

        let is_external = all_extrusions[idx].inset_idx == 0;
        let role = if is_external {
            ExtrusionRole::ExternalPerimeter
        } else {
            ExtrusionRole::Perimeter
        };

        let is_contour = !all_extrusions[idx].is_closed || pg_extrusion.is_contour;
        apply_fuzzy_skin_extrusion(
            &mut all_extrusions[idx],
            &pg.regions_by_fuzzify,
            pg.slice_z,
            pg.layer_id,
            is_contour,
        );
        let extrusion = &all_extrusions[idx];

        let mut paths: ExtrusionPaths = ExtrusionPaths::new();
        // Detect overhanging / bridging perimeters.
        if pg.config.detect_overhang_wall() && pg.layer_id > pg.object_config.raft_layers() {
            let mut extrusion_path: crate::clipper_utils::ZPath =
                crate::clipper_utils::ZPath::with_capacity(extrusion.junctions.len());
            let mut extrusion_path_bbox = BoundingBox::new();
            for ej in &extrusion.junctions {
                extrusion_path.push(slic3r_clipper::IntPointZ::new(ej.p.x, ej.p.y, ej.w));
                extrusion_path_bbox.merge(Point::new(ej.p.x, ej.p.y));
            }

            let mut lower_slices_paths: crate::clipper_utils::ZPaths =
                crate::clipper_utils::ZPaths::with_capacity(pg.lower_slices_polygons().len());
            {
                extrusion_path_bbox.offset(scaled_epsilon());
                for poly in pg.lower_slices_polygons() {
                    let clipped = crate::clipper_utils::clip_clipper_polygon_with_subject_bbox_points(
                        &poly.points,
                        &extrusion_path_bbox,
                    );
                    if !clipped.is_empty() {
                        lower_slices_paths.push(
                            clipped
                                .iter()
                                .map(|pt| slic3r_clipper::IntPointZ::new(pt.x, pt.y, 0))
                                .collect(),
                        );
                    }
                }
            }

            // Get the non-overhang paths by intersecting this loop with the grown
            // lower slices.
            extrusion_paths_append_zpaths(
                &mut paths,
                &clip_extrusion(
                    &extrusion_path,
                    &lower_slices_paths,
                    slic3r_clipper::ClipType::Intersection,
                ),
                role,
                if is_external {
                    &pg.ext_perimeter_flow
                } else {
                    &pg.perimeter_flow
                },
            );

            // Always reverse extrusion if using fuzzy skin.
            if overhangs_reverse && pg.has_fuzzy_skin {
                if pg_extrusion.is_contour {
                    *steep_overhang_contour = true;
                } else if pg.has_fuzzy_hole {
                    *steep_overhang_hole = true;
                }
            }
            // Detect steep overhang; skip the check if we already found one.
            let found_steep_overhang = (pg_extrusion.is_contour && *steep_overhang_contour)
                || (!pg_extrusion.is_contour && *steep_overhang_hole);
            if overhangs_reverse && !found_steep_overhang {
                // `std::map<double, ExtrusionPaths>` keyed on the path width, so
                // the groups are visited in ascending width order; `f32` has no
                // `Ord`, so the keys are sorted explicitly by `total_cmp`.
                let mut recognization_paths: Vec<(f32, Polylines)> = Vec::new();
                for path in &paths {
                    match recognization_paths.iter_mut().find(|(w, _)| *w == path.width) {
                        Some((_, v)) => v.push(path.polyline.clone()),
                        None => recognization_paths.push((path.width, vec![path.polyline.clone()])),
                    }
                }
                recognization_paths.sort_by(|a, b| a.0.total_cmp(&b.0));
                for (width, be_clipped) in &recognization_paths {
                    let extrusion_bboxs = crate::polyline::get_extents_polylines(be_clipped);
                    if detect_steep_overhang(
                        pg.config,
                        pg_extrusion.is_contour,
                        &extrusion_bboxs,
                        *width as f64,
                        SteepOverhangSubject::OpenPolylines(be_clipped),
                        pg.lower_slices,
                        steep_overhang_contour,
                        steep_overhang_hole,
                    ) {
                        break;
                    }
                }
            }

            // Get the overhang paths by checking what parts of this loop fall
            // outside the grown lower slices.
            extrusion_paths_append_zpaths(
                &mut paths,
                &clip_extrusion(
                    &extrusion_path,
                    &lower_slices_paths,
                    slic3r_clipper::ClipType::Difference,
                ),
                ExtrusionRole::OverhangPerimeter,
                &pg.overhang_flow,
            );

            // Reapply the nearest point search for the starting point. We allow
            // polyline reversal because Clipper may have randomly reversed
            // polylines during clipping. Arachne sometimes creates an extrusion
            // with zero length (just two identical endpoints).
            if !paths.is_empty() {
                let mut start_point = paths[0].first_point();
                if !extrusion.is_closed {
                    // Especially for an open extrusion we need to select a
                    // starting point that is at the start or the end of the
                    // extrusions to make one continuous line. Also, we prefer a
                    // non-overhang starting point.
                    //
                    // Upstream uses an `unordered_map<Point, PointInfo>` and then
                    // iterates it, so *which* single-occurrence overhang point it
                    // settles on is unspecified; insertion order is used here so
                    // the choice is deterministic. The `break` on the first
                    // non-overhang point makes that case order-independent anyway.
                    let mut order: Points = Points::new();
                    let mut occurrence: Vec<usize> = Vec::new();
                    let mut is_overhang: Vec<bool> = Vec::new();
                    for path in &paths {
                        let overhang = path.role() == ExtrusionRole::OverhangPerimeter;
                        for p in [*path.polyline.first_point(), *path.polyline.last_point()] {
                            let i = match order.iter().position(|q| *q == p) {
                                Some(i) => i,
                                None => {
                                    order.push(p);
                                    occurrence.push(0);
                                    is_overhang.push(false);
                                    order.len() - 1
                                }
                            };
                            occurrence[i] += 1;
                            if overhang {
                                is_overhang[i] = true;
                            }
                        }
                    }

                    // Prefer a non-overhang point as a starting point.
                    for (i, p) in order.iter().enumerate() {
                        if occurrence[i] == 1 {
                            start_point = *p;
                            if !is_overhang[i] {
                                break;
                            }
                        }
                    }
                }

                chain_and_reorder_extrusion_paths(&mut paths, Some(start_point));

                if overhangs_reverse {
                    for path in &paths {
                        if path.role() == ExtrusionRole::OverhangPerimeter {
                            if pg_extrusion.is_contour {
                                *steep_overhang_contour = true;
                            } else {
                                *steep_overhang_hole = true;
                            }
                            break;
                        }
                    }
                }
            }
        } else {
            if overhangs_reverse && pg.layer_id > pg.object_config.raft_layers() {
                // Always reverse if detect overhang wall is not enabled.
                *steep_overhang_contour = true;
                *steep_overhang_hole = true;
            }

            extrusion_paths_append_extrusion_line(
                &mut paths,
                extrusion,
                role,
                if is_external {
                    &pg.ext_perimeter_flow
                } else {
                    &pg.perimeter_flow
                },
            );
        }

        // Append the paths to the collection.
        if paths.is_empty() {
            continue;
        }
        let inset_idx = extrusion.inset_idx as i32;
        for p in &mut paths {
            // See `traverse_loops`: `inset_idx` lives on the path in this port.
            p.inset_idx = inset_idx;
        }
        if extrusion.is_closed {
            let mut extrusion_loop = ExtrusionLoop::from_paths(
                paths,
                if pg_extrusion.is_contour {
                    ExtrusionLoopRole::Default
                } else {
                    ExtrusionLoopRole::Hole
                },
            );
            extrusion_loop.make_counter_clockwise();
            // TODO(upstream): "it seems in practice that ExtrusionLoops
            // occasionally have significantly disconnected paths, triggering the
            // asserts below. Is this a problem?" - kept as `debug_assert!`s.
            extrusion_coll.append_entity(ExtrusionEntity::Loop(extrusion_loop));
        } else {
            // Because we are processing one ExtrusionLine, all ExtrusionPaths
            // should form one connected path. But there is a possibility that due
            // to numerical issues they do not.
            let mut it = paths.into_iter();
            let mut multi_path = ExtrusionMultiPath::new();
            multi_path.paths.push(it.next().unwrap());
            for p in it {
                if multi_path.paths.last().unwrap().last_point() != p.first_point() {
                    extrusion_coll.append_entity(ExtrusionEntity::MultiPath(std::mem::replace(
                        &mut multi_path,
                        ExtrusionMultiPath::new(),
                    )));
                }
                multi_path.paths.push(p);
            }
            extrusion_coll.append_entity(ExtrusionEntity::MultiPath(multi_path));
        }
    }

    extrusion_coll
}

// ---------------------------------------------------------------------------
// ORCA: inner-outer-inner wall ordering optimisation
// ---------------------------------------------------------------------------

/// `findAllTouchingPerimeters(entities, referenceIndices, threshold_external, threshold_internal, considered_inset_idx)`.
///
/// Upstream returns `std::vector<int>(touchingIndices.begin(), touchingIndices.end())`
/// out of an `unordered_set`, i.e. in an unspecified order that the caller then
/// perturbs with a single `iter_swap`. The set is collected in ascending index
/// order here so that the result is deterministic; the `max_element` swap the
/// caller applies is order-independent apart from ties.
fn find_all_touching_perimeters(
    lines: &[ExtrusionLine],
    entities: &[PerimeterGeneratorArachneExtrusion],
    reference_indices: &HashSet<usize>,
    threshold_external: CoordT,
    threshold_internal: CoordT,
    considered_inset_idx: usize,
) -> Vec<usize> {
    let mut touching: HashSet<usize> = HashSet::new();

    let mut refs: Vec<usize> = reference_indices.iter().copied().collect();
    refs.sort_unstable();
    for ref_idx in refs {
        let reference_entity = &entities[ref_idx];
        let reference_points = crate::arachne::extrusion_line::to_points(&lines[reference_entity.extrusion]);
        for (i, entity) in entities.iter().enumerate() {
            // Skip already considered references and the reference entity.
            if reference_indices.contains(&i) {
                continue;
            }
            let line = &lines[entity.extrusion];
            // Ignore inset index 0 (external) perimeters from the re-ordering
            // even if they are touching.
            if line.inset_idx == 0 {
                continue;
            }
            // Find inset-index perimeters that match the requested inset index.
            if line.inset_idx != considered_inset_idx {
                continue;
            }

            let points = crate::arachne::extrusion_line::to_points(line);
            let distance = crate::multipoint::minimum_distance_between_lines_defined_by_points(
                &reference_points,
                &points,
            );
            let threshold = if lines[reference_entity.extrusion].inset_idx == 0 {
                threshold_external
            } else {
                threshold_internal
            };
            if distance <= threshold as f64 {
                touching.insert(i);
            }
        }
    }
    let mut out: Vec<usize> = touching.into_iter().collect();
    out.sort_unstable();
    out
}

/// `reorderPerimetersByProximity(entities, threshold_external, threshold_internal)`.
fn reorder_perimeters_by_proximity(
    lines: &[ExtrusionLine],
    entities: Vec<PerimeterGeneratorArachneExtrusion>,
    threshold_external: CoordT,
    threshold_internal: CoordT,
) -> Vec<PerimeterGeneratorArachneExtrusion> {
    let mut reordered: Vec<PerimeterGeneratorArachneExtrusion> = Vec::new();
    let mut included: HashSet<usize> = HashSet::new();

    for ref_idx in 0..entities.len() {
        if lines[entities[ref_idx].extrusion].inset_idx != 0 || included.contains(&ref_idx) {
            continue;
        }
        // reorderFromReference(ref_idx)
        let mut first_level_indices: HashSet<usize> = HashSet::new();
        first_level_indices.insert(ref_idx);

        let mut first_level_touching = find_all_touching_perimeters(
            lines,
            &entities,
            &first_level_indices,
            threshold_external,
            threshold_internal,
            1,
        );
        // Bring the largest first-level perimeter to the front: "The longest
        // first neighbour is most likely the dominant proximate perimeter, hence
        // printing it immediately after the external perimeter should speed
        // things up." Upstream swaps it to `end() - 1`.
        if !first_level_touching.is_empty() {
            let max_pos = max_by_length(lines, &entities, &first_level_touching);
            let last = first_level_touching.len() - 1;
            first_level_touching.swap(max_pos, last);
        }
        reordered.push(entities[ref_idx]);
        included.insert(ref_idx);

        for &idx in &first_level_touching {
            if !included.contains(&idx) {
                reordered.push(entities[idx]);
                included.insert(idx);
            }
        }

        // Loop through all inset indices above 1.
        let mut current_inset_index = 2usize;
        loop {
            let current_level_indices: HashSet<usize> = first_level_touching.iter().copied().collect();
            let mut current_level_touching = find_all_touching_perimeters(
                lines,
                &entities,
                &current_level_indices,
                threshold_external,
                threshold_internal,
                current_inset_index,
            );

            if current_level_touching.is_empty() {
                break;
            }

            current_level_touching.retain(|idx| !included.contains(idx));

            // Bring the largest current-level perimeter to the *front* (upstream
            // swaps with `begin()`, unlike the first level which swaps with the
            // end).
            if !current_level_touching.is_empty() {
                let max_pos = max_by_length(lines, &entities, &current_level_touching);
                current_level_touching.swap(max_pos, 0);
            }

            for &idx in &current_level_touching {
                if !included.contains(&idx) {
                    reordered.push(entities[idx]);
                    included.insert(idx);
                }
            }

            first_level_touching = current_level_touching;
            current_inset_index += 1;
        }
    }

    // Append any remaining entities that were not included.
    for (i, e) in entities.iter().enumerate() {
        if !included.contains(&i) {
            reordered.push(*e);
        }
    }

    reordered
}

/// `std::max_element(.., [](a, b) { return len(a) < len(b); })`: the *last*
/// maximum, since `max_element` returns the first of the equal maxima under a
/// strict `<` comparator - `Iterator::max_by_key` also returns the last, so the
/// scan below reproduces `max_element`'s "first of the maxima" instead.
fn max_by_length(
    lines: &[ExtrusionLine],
    entities: &[PerimeterGeneratorArachneExtrusion],
    idxs: &[usize],
) -> usize {
    let mut best = 0usize;
    let mut best_len = lines[entities[idxs[0]].extrusion].get_length();
    for (pos, &i) in idxs.iter().enumerate().skip(1) {
        let l = lines[entities[i].extrusion].get_length();
        if best_len < l {
            best = pos;
            best_len = l;
        }
    }
    best
}

/// `bringContoursToFront(std::vector<PerimeterGeneratorArachneExtrusion>&)`:
/// a stable partition that moves every external-perimeter contour to the front.
fn bring_contours_to_front(
    lines: &[ExtrusionLine],
    ordered_extrusions: &mut Vec<PerimeterGeneratorArachneExtrusion>,
) {
    let (front, back): (Vec<_>, Vec<_>) = ordered_extrusions.iter().partition(|e| {
        let l = &lines[e.extrusion];
        l.is_contour() && l.inset_idx == 0
    });
    *ordered_extrusions = front;
    ordered_extrusions.extend(back);
}

// ---------------------------------------------------------------------------
// process_arachne
// ---------------------------------------------------------------------------

impl PerimeterGenerator<'_> {
    /// `PerimeterGenerator::add_infill_contour_for_arachne(...)` (BBS).
    #[allow(clippy::too_many_arguments)]
    pub fn add_infill_contour_for_arachne(
        &mut self,
        mut infill_contour: ExPolygons,
        loops: i32,
        ext_perimeter_spacing: CoordT,
        perimeter_spacing: CoordT,
        min_perimeter_infill_spacing: CoordT,
        spacing: CoordT,
        is_inner_part: bool,
    ) {
        if offset_ex(&infill_contour, -(spacing as f32 / 2.)).is_empty() {
            // Infill region is too small, so let's filter it out.
            infill_contour.clear();
        }

        // Create one more offset to be used as the boundary for fill: we offset
        // by half the perimeter spacing (to get to the actual infill boundary)
        // and then we offset back and forth by half the infill spacing to only
        // consider the non-collapsing regions.
        let mut insert: CoordT = if loops < 0 { 0 } else { ext_perimeter_spacing };
        if is_inner_part || loops > 0 {
            insert = perimeter_spacing;
        }

        insert = scale_(percent_abs(self.config.infill_wall_overlap(), unscale(insert))) as CoordT;

        let mut inner_pp = Polygons::new();
        for ex in &infill_contour {
            ex.simplify_p_into(self.m_scaled_resolution, &mut inner_pp);
        }

        self.out.fill_surfaces.append_expolygons(
            &offset2_ex(
                &union_ex(&inner_pp),
                -(min_perimeter_infill_spacing as f32 / 2.),
                insert as f32 + min_perimeter_infill_spacing as f32 / 2.,
            ),
            SurfaceType::Internal,
        );

        self.out.fill_no_overlap.extend(offset2_ex(
            &union_ex(&inner_pp),
            -(min_perimeter_infill_spacing as f32 / 2.),
            min_perimeter_infill_spacing as f32 / 2.,
        ));
    }

    /// `PerimeterGenerator::process_arachne()`.
    ///
    /// "Thanks, Cura developers, for implementing an algorithm for generating
    /// perimeters with variable width (Arachne) that is based on the paper
    /// 'A framework for adaptive width control of dense contour-parallel
    /// toolpaths in fused deposition modeling'."
    pub fn process_arachne(&mut self) {
        let grouping = group_region_by_fuzzify(
            &self
                .compatible_regions
                .iter()
                .map(|r| (r.config, r.slices))
                .collect::<Vec<_>>(),
        );
        self.regions_by_fuzzify = grouping.regions_by_fuzzify;
        self.has_fuzzy_skin = grouping.has_fuzzy_skin;
        self.has_fuzzy_hole = grouping.has_fuzzy_hole;

        // other perimeters
        self.m_mm3_per_mm = self.perimeter_flow.mm3_per_mm().unwrap_or(0.);
        let perimeter_spacing = self.perimeter_flow.scaled_spacing();

        // external perimeters
        self.m_ext_mm3_per_mm = self.ext_perimeter_flow.mm3_per_mm().unwrap_or(0.);
        let ext_perimeter_width = self.ext_perimeter_flow.scaled_width();
        let ext_perimeter_spacing = self.ext_perimeter_flow.scaled_spacing();
        let ext_perimeter_spacing2 =
            scale_(0.5 * (self.ext_perimeter_flow.spacing() + self.perimeter_flow.spacing()) as f64)
                as CoordT;
        // overhang perimeters
        self.m_mm3_per_mm_overhang = self.overhang_flow.mm3_per_mm().unwrap_or(0.);

        // solid infill
        let solid_infill_spacing = self.solid_infill_flow.scaled_spacing();

        // Prepare grown lower layer slices for overhang detection.
        if let Some(lower_slices) = self.lower_slices {
            if self.config.detect_overhang_wall() {
                let nozzle_diameter = self.wall_filament_nozzle_diameter();
                self.m_lower_slices_polygons = offset(lower_slices, scale_(nozzle_diameter / 2.) as f32);
            }
        }

        let mut all_surfaces: Surfaces = self.slices.surfaces.clone();

        self.process_no_bridge(&mut all_surfaces, perimeter_spacing, ext_perimeter_width);
        // BBS: don't simplify too much, which influences arc fitting when
        // exporting G-code if arc fitting is enabled.
        let surface_simplify_resolution = if self.print_config.enable_arc_fitting() && !self.has_fuzzy_skin {
            0.2 * self.m_scaled_resolution
        } else {
            self.m_scaled_resolution
        };

        // We need to process each island separately because we might have
        // different extra perimeters for each one.
        for surface in &all_surfaces.clone() {
            let bead_width_0 = ext_perimeter_spacing;
            // Detect how many perimeters must be generated for this island.
            // 0-indexed loops.
            let mut loop_number = self.config.wall_loops() + surface.extra_perimeters as i32 - 1;
            let sparse_infill_density = self.config.sparse_infill_density() as i32;
            // Add an alternating extra wall.
            if self.config.alternate_extra_wall()
                && self.layer_id % 2 == 1
                && !self.m_spiral_vase
                && sparse_infill_density > 0
            {
                loop_number += 1;
            }

            // Set the bottommost layer to be one wall.
            let is_bottom_layer = self.layer_id == self.object_config.raft_layers();
            if is_bottom_layer && self.config.only_one_wall_first_layer() {
                loop_number = 0;
            }

            // Orca: set the topmost layer to be one wall according to the config.
            let is_topmost_layer = self.upper_slices.is_none();
            if is_topmost_layer && loop_number > 0 && self.config.only_one_wall_top() {
                loop_number = 0;
            }

            let apply_precise_outer_wall =
                self.config.precise_outer_wall() && self.config.wall_sequence() == WallSequence::InnerOuter;
            // Orca: properly adjust the offset for the outer wall if
            // precise_outer_wall is enabled.
            let last = offset_ex(
                &surface.expolygon.simplify_p(surface_simplify_resolution),
                if apply_precise_outer_wall {
                    -((ext_perimeter_width - ext_perimeter_spacing) as f32)
                } else {
                    -((ext_perimeter_width as f64 / 2. - ext_perimeter_spacing as f64 / 2.) as f32)
                },
            );

            let mut input_params = make_paths_params(self.layer_id, self.object_config, self.print_config);
            // Set `is_top_or_bottom_layer` for adjusting the short-wall removal
            // sensitivity.
            input_params.is_top_or_bottom_layer = is_bottom_layer || is_topmost_layer;

            let wall_0_inset: CoordT = if apply_precise_outer_wall {
                -(ext_perimeter_width / 2 - ext_perimeter_spacing / 2)
            } else {
                0
            };

            // PS: one wall top surface for Arachne. Calculate how many inner
            // loops remain when TopSurfaces is selected.
            let mut top_expolygons: ExPolygons = ExPolygons::new();
            let inner_loop_number = if self.config.only_one_wall_top() && self.upper_slices.is_some() {
                loop_number - 1
            } else {
                -1
            };

            // Set one perimeter when TopSurfaces is selected.
            if self.config.only_one_wall_top() && loop_number > 0 {
                loop_number = 0;
            }

            let input_params_tmp = input_params;

            let last_p: Polygons = crate::expolygon::to_polygons_expolygons(&last);
            let mut wall_tool_paths = WallToolPaths::new(
                last_p.clone(),
                bead_width_0,
                perimeter_spacing,
                (loop_number + 1).max(0) as usize,
                wall_0_inset,
                self.layer_height,
                input_params_tmp,
            );
            let mut perimeters: Vec<VariableWidthLines> = match wall_tool_paths.get_tool_paths() {
                Ok(p) => p.clone(),
                Err(_) => Vec::new(),
            };
            let mut infill_contour: ExPolygons = match wall_tool_paths.get_inner_contour() {
                Ok(c) => union_ex(c),
                Err(_) => ExPolygons::new(),
            };

            // Check if there are some remaining perimeters to generate (the
            // number of perimeters is greater than one together with the
            // single-perimeter-on-top-surface feature enabled).
            if inner_loop_number >= 0 {
                debug_assert!(self.upper_slices.is_some());

                // Infill contour bounding box.
                let mut infill_contour_bbox = crate::expolygon::get_extents_expolygons(&infill_contour);
                infill_contour_bbox.offset(scaled_epsilon());

                let perimeter_width = self.perimeter_flow.scaled_width();

                // Get top ExPolygons from the current infill contour.
                let upper_slices_clipped = if self.object_config.interface_shells() {
                    let upper_slicer_same_region = self
                        .upper_slices_same_region
                        .map(|sc| crate::surface::to_expolygons(&sc.surfaces))
                        .unwrap_or_default();
                    clip_clipper_polygons_with_subject_bbox_expolygons(
                        &upper_slicer_same_region,
                        &infill_contour_bbox,
                        false,
                    )
                } else {
                    let empty = ExPolygons::new();
                    clip_clipper_polygons_with_subject_bbox_expolygons(
                        self.upper_slices.unwrap_or(&empty),
                        &infill_contour_bbox,
                        false,
                    )
                };

                top_expolygons = diff_ex(&infill_contour, &upper_slices_clipped);

                if !top_expolygons.is_empty() {
                    if let Some(lower_slices) = self.lower_slices {
                        let bridge_offset = CoordT::max(ext_perimeter_spacing, perimeter_width) as f32;
                        let lower_slices_clipped = clip_clipper_polygons_with_subject_bbox_expolygons(
                            lower_slices,
                            &infill_contour_bbox,
                            false,
                        );
                        let current_slices_bridges =
                            offset_ex(&diff_ex(&top_expolygons, &lower_slices_clipped), bridge_offset);

                        // Remove bridges from the top surface polygons.
                        top_expolygons = diff_ex(&top_expolygons, &current_slices_bridges);
                    }

                    // Filter out areas that are too thin and expand the top
                    // surface polygons a bit to hide the wall line.
                    // ORCA: skip if the top surface area is smaller than
                    // "min_width_top_surface".
                    let top_surface_min_width = (ext_perimeter_spacing as f32 / 4. + scale_(0.00001) as f32)
                        .max(
                            scale_(
                                self.config
                                    .min_width_top_surface()
                                    .get_abs_value(unscale(perimeter_width)),
                            ) as f32
                                / 4.,
                        );
                    // Shrink the polygon to remove the small areas, then expand
                    // it back out plus a margin to hide the wall line a little.
                    // ORCA: expand the polygon with half the perimeter width in
                    // addition to the contracted amount, not the full perimeter
                    // width as PS does, to enable thin lettering to print on the
                    // top surface without nozzle collisions.
                    top_expolygons = offset2_ex(
                        &top_expolygons,
                        -top_surface_min_width,
                        top_surface_min_width + perimeter_width as f32 * 0.85,
                    );

                    // Get the not-top ExPolygons (including bridges) from the
                    // current slices and the expanded real top ExPolygons
                    // (without bridges).
                    let not_top_expolygons = diff_ex(&infill_contour, &top_expolygons);
                    // Get the final top ExPolygons.
                    top_expolygons = intersection_ex(&top_expolygons, &infill_contour);

                    let not_top_polygons = crate::expolygon::to_polygons_expolygons(&offset_ex(
                        &not_top_expolygons,
                        wall_0_inset as f32,
                    ));
                    let mut inner_wall_tool_paths = WallToolPaths::new(
                        not_top_polygons,
                        perimeter_spacing,
                        perimeter_spacing,
                        (inner_loop_number + 1).max(0) as usize,
                        0,
                        self.layer_height,
                        input_params_tmp,
                    );
                    let mut inner_perimeters: Vec<VariableWidthLines> =
                        match inner_wall_tool_paths.get_tool_paths() {
                            Ok(p) => p.clone(),
                            Err(_) => Vec::new(),
                        };

                    // Recalculate the indexes of the inner perimeters before
                    // merging them.
                    if !perimeters.is_empty() {
                        for inner_perimeter in inner_perimeters.iter_mut() {
                            if inner_perimeter.is_empty() {
                                continue;
                            }
                            for el in inner_perimeter.iter_mut() {
                                el.inset_idx += 1;
                            }
                        }
                    }

                    perimeters.extend(inner_perimeters);
                    let inner_contour = match inner_wall_tool_paths.get_inner_contour() {
                        Ok(c) => c.clone(),
                        Err(_) => Polygons::new(),
                    };
                    infill_contour = union_ex_two(&top_expolygons, &inner_contour);
                } else {
                    // There is no top surface ExPolygon, so we call Arachne again
                    // with parameters like when the single perimeter feature is
                    // disabled.
                    let mut no_single_perimeter_tool_paths = WallToolPaths::new(
                        last_p.clone(),
                        bead_width_0,
                        perimeter_spacing,
                        (inner_loop_number + 2).max(0) as usize,
                        wall_0_inset,
                        self.layer_height,
                        input_params_tmp,
                    );
                    perimeters = match no_single_perimeter_tool_paths.get_tool_paths() {
                        Ok(p) => p.clone(),
                        Err(_) => Vec::new(),
                    };
                    infill_contour = match no_single_perimeter_tool_paths.get_inner_contour() {
                        Ok(c) => union_ex(c),
                        Err(_) => ExPolygons::new(),
                    };
                }
            }
            // PS

            loop_number = perimeters.len() as i32 - 1;
            // not ported: the ARACHNE_DEBUG SVG dump.

            // All closed ExtrusionLines should have the same first and last
            // point. But in rare cases Arachne produces an ExtrusionLine marked
            // as closed without the first and the last point being equal.
            debug_assert!(perimeters
                .iter()
                .all(|p| p.iter().all(|el| !el.is_closed
                    || el.junctions.first().map(|j| j.p) == el.junctions.last().map(|j| j.p))));

            let mut start_perimeter = perimeters.len() as i32 - 1;
            let mut end_perimeter = -1i32;
            let mut direction = -1i32;

            let mut is_outer_wall_first = self.config.wall_sequence() == WallSequence::OuterInner
                || self.config.wall_sequence() == WallSequence::InnerOuterInner;

            if self.layer_id == 0 {
                // Disable the inner-outer-inner algorithm after the first layer.
                is_outer_wall_first = self.config.wall_sequence() == WallSequence::OuterInner;
            }
            if is_outer_wall_first {
                start_perimeter = 0;
                end_perimeter = perimeters.len() as i32;
                direction = 1;
            }

            // Flatten the perimeters into one owned vector; upstream keeps raw
            // pointers into `perimeters` instead.
            let mut all_extrusions: Vec<ExtrusionLine> = Vec::new();
            let mut perimeter_idx = start_perimeter;
            while perimeter_idx != end_perimeter {
                if !perimeters[perimeter_idx as usize].is_empty() {
                    for wall in &perimeters[perimeter_idx as usize] {
                        all_extrusions.push(wall.clone());
                    }
                }
                perimeter_idx += direction;
            }

            // Find a topological order with the constraints from
            // `extrusions_constrains`. `blocked[i]` is how many extrusions
            // precede extrusion `i`; `blocking[i]` are the extrusions blocked by
            // `i`.
            let mut blocked: Vec<usize> = vec![0; all_extrusions.len()];
            let mut blocking: Vec<Vec<usize>> = vec![Vec::new(); all_extrusions.len()];

            let refs: Vec<&ExtrusionLine> = all_extrusions.iter().collect();
            let extrusions_constrains = WallToolPaths::get_region_order(&refs, is_outer_wall_first);
            // Upstream iterates an `unordered_set` here; the loop body is
            // commutative (an increment and a push), so only the order inside
            // each `blocking[i]` differs. It is sorted below to stay
            // deterministic.
            for &(before, after) in &extrusions_constrains {
                blocked[after] += 1;
                blocking[before].push(after);
            }
            for b in blocking.iter_mut() {
                b.sort_unstable();
            }

            let mut processed: Vec<bool> = vec![false; all_extrusions.len()];
            // Some starting position.
            let mut current_position = all_extrusions
                .first()
                .and_then(|e| e.junctions.first().map(|j| j.p))
                .unwrap_or(Point::new(0, 0));
            let mut ordered_extrusions: Vec<PerimeterGeneratorArachneExtrusion> =
                Vec::with_capacity(all_extrusions.len());

            while ordered_extrusions.len() < all_extrusions.len() {
                let mut best_candidate = 0usize;
                let mut best_distance_sqr = f64::MAX;
                let mut is_best_closed = false;

                let mut available_candidates: Vec<usize> = Vec::new();
                for candidate in 0..all_extrusions.len() {
                    if processed[candidate] || blocked[candidate] != 0 {
                        continue; // Not a valid candidate.
                    }
                    available_candidates.push(candidate);
                }

                // `std::sort` on `is_closed < is_closed`: open lines first.
                // Upstream's sort is not stable, but the comparator only ever
                // separates the two groups, so a stable sort is a superset of the
                // valid orders and is what is used here.
                available_candidates.sort_by_key(|&i| all_extrusions[i].is_closed);

                for &candidate_path_idx in &available_candidates {
                    let path = &all_extrusions[candidate_path_idx];

                    if path.junctions.is_empty() {
                        // No vertices in the path: we can't find the start
                        // position or really plan it in. Put it at the end.
                        if best_distance_sqr == f64::MAX {
                            best_candidate = candidate_path_idx;
                            is_best_closed = path.is_closed;
                        }
                        continue;
                    }

                    let candidate_position = path.junctions[0].p;
                    // Upstream names this `distance_sqr` but computes `.norm()`,
                    // i.e. the *un-squared* distance. Preserved: it only affects
                    // the scale of the comparison, not its outcome, but the
                    // `f64::MAX` sentinel test does depend on the value.
                    let distance_sqr = (current_position - candidate_position).to_vec2d().norm();
                    if distance_sqr < best_distance_sqr {
                        // Closer than the best candidate so far.
                        if path.is_closed
                            || (!path.is_closed && best_distance_sqr != f64::MAX)
                            || (!path.is_closed && !is_best_closed)
                        {
                            best_candidate = candidate_path_idx;
                            best_distance_sqr = distance_sqr;
                            is_best_closed = path.is_closed;
                        }
                    }
                }

                let is_contour = all_extrusions[best_candidate].is_contour();
                ordered_extrusions.push(PerimeterGeneratorArachneExtrusion {
                    extrusion: best_candidate,
                    is_contour,
                });
                processed[best_candidate] = true;
                for &unlocked_idx in &blocking[best_candidate] {
                    blocked[unlocked_idx] -= 1;
                }

                if !all_extrusions[best_candidate].junctions.is_empty() {
                    // If all paths were empty, the best path is still empty and
                    // we don't update the current position then.
                    current_position = if all_extrusions[best_candidate].is_closed {
                        // We end where we started.
                        all_extrusions[best_candidate].junctions[0].p
                    } else {
                        // Pick the other end from where we started.
                        all_extrusions[best_candidate].junctions.last().unwrap().p
                    };
                }
            }

            if self.config.wall_sequence() == WallSequence::InnerOuterInner && self.layer_id > 0 {
                // Only enable the inner-outer-inner algorithm after the first layer.
                if ordered_extrusions.len() > 2 {
                    // 3 walls minimum needed to do inner-outer-inner ordering.
                    sandwich_reorder_arachne(
                        &all_extrusions,
                        &mut ordered_extrusions,
                        &self.ext_perimeter_flow,
                        &self.perimeter_flow,
                        apply_precise_outer_wall,
                    );
                }
            }

            let mut steep_overhang_contour = false;
            let mut steep_overhang_hole = false;
            let wall_direction = self.config.wall_direction();
            if wall_direction != WallDirection::Auto {
                // Skip steep overhang detection if the wall direction is specified.
                steep_overhang_contour = true;
                steep_overhang_hole = true;
            }
            let mut extrusion_coll = traverse_extrusions(
                self,
                &mut all_extrusions,
                &ordered_extrusions,
                &mut steep_overhang_contour,
                &mut steep_overhang_hole,
            );
            if !extrusion_coll.is_empty() {
                // All walls are counter-clockwise initially, so we don't need to
                // reorient them if that's what we want.
                if wall_direction != WallDirection::CounterClockwise {
                    reorient_perimeters(
                        &mut extrusion_coll,
                        steep_overhang_contour,
                        steep_overhang_hole,
                        // Reverse internal only if the wall direction is auto.
                        self.config.overhang_reverse_internal_only() && wall_direction == WallDirection::Auto,
                    );
                }
                self.out
                    .loops
                    .append_entity(ExtrusionEntity::Collection(extrusion_coll));
            }

            let spacing = if perimeters.len() == 1 {
                ext_perimeter_spacing2
            } else {
                perimeter_spacing
            };

            if offset_ex(&infill_contour, -(spacing as f32 / 2.)).is_empty() {
                // Infill region is too small, so let's filter it out.
                infill_contour.clear();
            }

            // Create one more offset to be used as the boundary for fill.
            let mut inset: CoordT = if loop_number < 0 {
                0
            } else if loop_number == 0 {
                // one loop
                ext_perimeter_spacing
            } else {
                // two or more loops
                perimeter_spacing
            };
            let top_inset = scale_(percent_abs(
                self.config.top_bottom_infill_wall_overlap(),
                unscale(inset),
            )) as CoordT;

            inset = if is_topmost_layer || is_bottom_layer {
                scale_(percent_abs(
                    self.config.top_bottom_infill_wall_overlap(),
                    unscale(inset),
                )) as CoordT
            } else {
                scale_(percent_abs(self.config.infill_wall_overlap(), unscale(inset))) as CoordT
            };

            // Simplify the infill contours according to the resolution.
            let mut pp = Polygons::new();
            for ex in &infill_contour {
                ex.simplify_p_into(self.m_scaled_resolution, &mut pp);
            }
            let not_filled_exp = union_ex(&pp);
            // Collapse too narrow infill areas.
            let min_perimeter_infill_spacing =
                (solid_infill_spacing as f64 * (1. - INSET_OVERLAP_TOLERANCE)) as CoordT;

            let mut infill_exp = offset2_ex(
                &not_filled_exp,
                -(min_perimeter_infill_spacing as f32 / 2.),
                inset as f32 + min_perimeter_infill_spacing as f32 / 2.,
            );
            // Append infill areas to fill_surfaces.
            if !top_expolygons.is_empty() {
                infill_exp = union_ex_two(&infill_exp, &offset_ex(&top_expolygons, top_inset as f32));
            }
            self.out
                .fill_surfaces
                .append_expolygons(&infill_exp, SurfaceType::Internal);

            self.apply_extra_perimeters(&mut infill_exp);

            // BBS: get the no-overlap infill expolygons.
            {
                let mut poly_without_overlap = offset2_ex(
                    &not_filled_exp,
                    -(min_perimeter_infill_spacing as f32 / 2.),
                    min_perimeter_infill_spacing as f32 / 2.,
                );
                if !top_expolygons.is_empty() {
                    poly_without_overlap = union_ex_two(&poly_without_overlap, &top_expolygons);
                }
                self.out.fill_no_overlap.extend(poly_without_overlap);
            }
        }
    }
}

/// The inner-outer-inner ("sandwich mode") reordering of `process_arachne`.
///
/// A mechanical transcription of upstream's index shuffle. The one behavioural
/// difference from [`sandwich_reorder_classic`] is upstream's, not the port's:
/// here the "new island" break fires as soon as an external perimeter is found
/// after a *first* internal one, whereas the classic version also requires a
/// second internal one.
fn sandwich_reorder_arachne(
    lines: &[ExtrusionLine],
    ordered_extrusions: &mut Vec<PerimeterGeneratorArachneExtrusion>,
    ext_perimeter_flow: &Flow,
    perimeter_flow: &Flow,
    apply_precise_outer_wall: bool,
) {
    // To address any remaining scenarios where the outer perimeter contour is
    // not first on the list, as Arachne sometimes reorders the perimeters when
    // clustering for OI mode, which is the basis for IOI.
    bring_contours_to_front(lines, ordered_extrusions);

    // Get the searching thresholds. For an external perimeter we take the
    // external perimeter spacing/2 plus the internal perimeter spacing/2 and
    // expand by the factor for rounding errors. When precise wall is enabled,
    // the external perimeter full spacing is used.
    let threshold_external: CoordT = if apply_precise_outer_wall {
        // Precise outer wall => use "full external spacing".
        (ext_perimeter_flow.scaled_spacing() as f64 + perimeter_flow.scaled_spacing() as f64 / 2.0) as CoordT
    } else {
        // Normal => half ext spacing + half int spacing.
        (ext_perimeter_flow.scaled_spacing() as f64 / 2.0 + perimeter_flow.scaled_spacing() as f64 / 2.0)
            as CoordT
    };
    // For the internal perimeter threshold, the distance is the internal
    // perimeter spacing expanded by the factor to cover rounding errors.
    let threshold_internal: CoordT = perimeter_flow.scaled_spacing();

    // Re-order extrusions based on distance. The algorithm will aggressively
    // optimise for the appearance of the outermost perimeter.
    *ordered_extrusions = reorder_perimeters_by_proximity(
        lines,
        std::mem::take(ordered_extrusions),
        threshold_external,
        threshold_internal,
    );
    // Copy them into the reordered extrusions vector to allow the IOI operations
    // below to be performed without altering the base ordered extrusions list.
    let reordered_extrusions = ordered_extrusions.clone();

    let mut position: i32 = 0;
    while (position as usize) < reordered_extrusions.len() {
        let (mut outer, mut first_internal, mut second_internal) = (-1i32, -1i32, -1i32);
        let mut current_perimeter: i32 = -1;
        let mut max_internal = reordered_extrusions.len() as i32 - 1;
        let mut arr_i = position;
        while (arr_i as usize) < reordered_extrusions.len() {
            let inset_idx = lines[reordered_extrusions[arr_i as usize].extrusion].inset_idx;
            match inset_idx {
                0 => {
                    if outer == -1 {
                        outer = arr_i;
                    }
                }
                1 => {
                    if first_internal == -1 && arr_i > outer && outer != -1 {
                        first_internal = arr_i;
                    }
                }
                2 if second_internal == -1 && arr_i > first_internal && outer != -1 => {
                    second_internal = arr_i;
                }
                _ => {}
            }
            if outer > -1 && first_internal > -1 && inset_idx == 0 {
                // Found a new external perimeter after we've found at least a
                // first internal perimeter to re-order: we entered a new island.
                arr_i -= 1;
                max_internal = arr_i;
                break;
            }
            arr_i += 1;
        }

        if outer > -1 && first_internal > -1 && second_internal > -1 {
            // Found all three perimeters to re-order? If not, the perimeters
            // will be processed outside in.
            let mut inner_outer: Vec<PerimeterGeneratorArachneExtrusion> =
                Vec::with_capacity((max_internal - position + 1) as usize);
            // Go inside out towards the external perimeter (perimeters in
            // reverse order) and store all internal perimeters until the first
            // one identified with inset index 2.
            let mut arr_j = max_internal;
            while arr_j >= position {
                if arr_j >= second_internal {
                    inner_outer.push(reordered_extrusions[arr_j as usize]);
                    current_perimeter += 1;
                }
                arr_j -= 1;
            }
            let _ = current_perimeter;
            // Go outside in and map the remaining perimeters (external and first
            // internal wall(s)) using the outside-in wall order.
            for arr_j in position..second_internal {
                inner_outer.push(reordered_extrusions[arr_j as usize]);
            }
            // Replace the perimeter array with the new re-ordered array.
            for arr_j in position..=max_internal {
                let src = (arr_j - position) as usize;
                if src < inner_outer.len() && (arr_j as usize) < ordered_extrusions.len() {
                    ordered_extrusions[arr_j as usize] = inner_outer[src];
                }
            }
        }
        // Go to the next perimeter from the current position to continue
        // scanning for external walls in the same island.
        position = arr_i + 1;
    }
}

// ---------------------------------------------------------------------------
// Entry point
// ---------------------------------------------------------------------------

/// The inputs `LayerRegion::make_perimeters` resolves before running the
/// generator; see the doc comment on
/// [`crate::layer_region::LayerRegion::make_perimeters`], which lists exactly
/// this wiring.
pub struct MakePerimetersInput<'a> {
    pub slices: &'a SurfaceCollection,
    pub compatible_regions: Vec<CompatibleRegion<'a>>,
    pub upper_slices: Option<&'a ExPolygons>,
    pub upper_slices_same_region: Option<&'a SurfaceCollection>,
    pub lower_slices: Option<&'a ExPolygons>,
    pub layer_id: usize,
    pub layer_height: f64,
    pub slice_z: CoordF,
    pub perimeter_flow: Flow,
    pub ext_perimeter_flow: Flow,
    pub overhang_flow: Flow,
    pub solid_infill_flow: Flow,
    pub config: &'a PrintRegionConfig,
    pub object_config: &'a PrintObjectConfig,
    pub print_config: &'a PrintConfig,
    /// `print_config.spiral_mode && layer_id >= bottom_shell_layers && print_z >= bottom_shell_thickness - EPSILON`,
    /// which `LayerRegion::spiral_mode_at_layer` already computes.
    pub spiral_mode: bool,
}

/// The body of `LayerRegion::make_perimeters(...)`: build a
/// [`PerimeterGenerator`] and run the generator selected by
/// `PrintObjectConfig::wall_generator` (`Arachne` unless the classic generator is
/// selected, with spiral vase forcing the classic path as upstream does).
///
/// `Layer::make_perimeters` groups compatible regions and then calls this once
/// per group with the group's first region as the destination; the caller merges
/// the returned [`PerimeterGeneratorOutput`] into that `LayerRegion`.
pub fn make_perimeters(input: MakePerimetersInput<'_>) -> PerimeterGeneratorOutput {
    let mut g = PerimeterGenerator::new(
        input.slices,
        input.compatible_regions,
        input.layer_height,
        input.slice_z,
        input.perimeter_flow,
        input.config,
        input.object_config,
        input.print_config,
        input.spiral_mode,
    );
    g.layer_id = input.layer_id as i32;
    g.upper_slices = input.upper_slices;
    g.upper_slices_same_region = input.upper_slices_same_region;
    g.lower_slices = input.lower_slices;
    g.perimeter_flow = input.perimeter_flow;
    g.ext_perimeter_flow = input.ext_perimeter_flow;
    g.overhang_flow = input.overhang_flow;
    g.solid_infill_flow = input.solid_infill_flow;

    let arachne =
        input.object_config.wall_generator() == PerimeterGeneratorType::Arachne && !input.spiral_mode;
    if arachne {
        g.process_arachne();
    } else {
        g.process_classic();
    }
    g.out
}
