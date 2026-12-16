//! Port of libslic3r/Support/SupportMaterial.{hpp,cpp} (OrcaSlicer v2.3.2):
//! `PrintObjectSupportMaterial`, the CLASSIC (grid / snug) support generator.
//!
//! Ownership: the generator layers live in a
//! [`SupportGeneratorLayerStorage`] arena and are referenced by
//! [`SupportGeneratorLayerId`]; see [`crate::support`].
//!
//! The upstream class holds `const PrintObject*`, `const PrintConfig*` and
//! `const PrintObjectConfig*`. There are no back-pointers here, so
//! [`PrintObjectSupportMaterial::generate`] takes a [`SupportObjectView`] with
//! exactly the pieces of the `PrintObject` that the generator reads (and the two
//! `Layer` scratch fields it writes: `sharp_tails` and `cantilevers`).
//!
//! # Not ported
//!
//! * The `EdgeGrid` backend of `SupportGridPattern` (the `#else` branches of
//!   `SUPPORT_USE_AGG_RASTERIZER`). SupportMaterial.cpp:21 `#define`s
//!   `SUPPORT_USE_AGG_RASTERIZER`, so the live backend is the AGG rasterizer
//!   (`rasterize_polygons`, `contours_simplified`, `dilate_trimming_region`,
//!   `seed_fill_block`), and that is what is ported; the rasterizer itself is
//!   [`super::agg_rasterizer`].
//! * `#ifdef SLIC3R_DEBUG` SVG / PNG export and `SupportGridPattern::serialize`
//!   / `deserialize`.
//! * The commented-out `clip_by_pillars` / `clip_with_shape`.
//!
//! Nothing of the painting path is missing any more:
//! `object.project_and_append_custom_facets()` (`PrintObject.cpp:4301`) is
//! ported, and the enforcer / blocker layers reach [`SupportObjectView`] with
//! the painted facets already projected and appended. See
//! [`crate::print_object::PrintObject::support_enforcers_with_custom_facets`].

use std::collections::BTreeMap;

use crate::bounding_box::BoundingBox;
use crate::clipper_utils::{
    diff, diff_ex, expand, expand_jt, intersection, intersection_ex, offset, offset2, offset_ex, offset_jt,
    offset_polyline, union_, union_ex, ApplySafetyOffset, DEFAULT_END_TYPE, DEFAULT_LINE_JOIN_TYPE,
    DEFAULT_LINE_MITER_LIMIT,
};
use crate::expolygon::{
    get_extents_expolygons, overlaps, polygons_append_expolygon, polygons_append_expolygons, ExPolygon,
    ExPolygons,
};
use crate::extrusion_entity::{ExtrusionEntity, ExtrusionLoop};
use crate::extrusion_entity_collection::ExtrusionEntityCollection;
use crate::extrusion_role::ExtrusionRole;
use crate::flow::{Flow, FlowRole};
use crate::layer::{Layer, SupportLayer};
use crate::layer_region::LayerRegion;
use crate::libslic3r::{
    scale_, scaled, scaled_epsilon, unscale_, CoordF, CoordT, EPSILON, G_CONFIG_SUPPORT_SHARP_TAILS,
};
use crate::multipoint::MultiPoint;
use crate::mutable_polygon::smooth_outward_polygons;
use crate::point::{Point, Points, Vec3f};
use crate::polygon::{
    get_extents_polygons, polygons_append, polygons_reverse, remove_degenerate, remove_sticks_polygons,
    Polygon, Polygons,
};
use crate::print_config::{PrintConfig, PrintObjectConfig, SupportMaterialStyle, SupportType};
use crate::print_region::{nozzle_diameter_at, PrintRegion};
use crate::slicing::SlicingParameters;
use crate::surface::SurfaceType;

use super::support_common::{
    generate_interface_layers, generate_raft_base, generate_support_layers, generate_support_toolpaths,
    idx_higher_or_equal, idx_lower_or_equal, SupportLayerSpec, SUPPORT_SURFACES_JOIN_TYPE,
    SUPPORT_SURFACES_MITER_LIMIT,
};
use super::support_layer::{
    SupportGeneratorLayerId, SupportGeneratorLayerStorage, SupportGeneratorLayerType,
};
use super::support_parameters::SupportParameters;

/// `#define SUPPORT_MATERIAL_MARGIN 1.2`.
///
/// How much the support is extended around the actual contact area. Upstream
/// FIXME, preserved: it should depend on the nozzle diameter. Note that
/// `SupportCommon.cpp` uses 1.5 for the very same macro name — the two
/// translation units disagree, which is why both constants exist here.
pub const SUPPORT_MATERIAL_MARGIN: f64 = 1.2;

/// `#define NUM_MARGIN_STEPS 3`: increment used to reach the margin in steps, to
/// avoid trespassing thin objects. Only referenced from the `#if 0` block in
/// `detect_contacts`, kept for the record.
pub const NUM_MARGIN_STEPS: usize = 3;

/// `#define PILLAR_SIZE (2.5)` / `#define PILLAR_SPACING 10`: dimensions of the
/// tree-like structure of the (commented-out) `clip_by_pillars`.
pub const PILLAR_SIZE: f64 = 2.5;
pub const PILLAR_SPACING: f64 = 10.;

/// `static constexpr bool support_with_sheath = false;`
pub const SUPPORT_WITH_SHEATH: bool = false;

// BBS thresholds.
/// `length_thresh_well_supported = scale_(6)`: minimum 6 mm.
fn length_thresh_well_supported() -> f64 {
    scale_(6.)
}
/// `area_thresh_well_supported = SQ(length_thresh_well_supported)`: 6x6 = 36 mm^2.
fn area_thresh_well_supported() -> f64 {
    let l = length_thresh_well_supported();
    l * l
}
/// `sharp_tail_xy_gap = 0.2f`.
pub const SHARP_TAIL_XY_GAP: f64 = 0.2;
/// `no_overlap_xy_gap = 0.2f`.
pub const NO_OVERLAP_XY_GAP: f64 = 0.2;
/// `sharp_tail_max_support_height = 16.f`.
pub const SHARP_TAIL_MAX_SUPPORT_HEIGHT: f64 = 16.0;

// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------

fn to_polygons_ex(src: &[ExPolygon]) -> Polygons {
    let mut out = Polygons::new();
    polygons_append_expolygons(&mut out, src);
    out
}

fn to_polygons_one(src: &ExPolygon) -> Polygons {
    let mut out = Polygons::new();
    polygons_append_expolygon(&mut out, src);
    out
}

/// `expand(src, delta, SUPPORT_SURFACES_OFFSET_PARAMETERS)`.
#[inline]
fn sup_expand(src: &[Polygon], delta: f32) -> Polygons {
    expand_jt(
        src,
        delta,
        SUPPORT_SURFACES_JOIN_TYPE,
        SUPPORT_SURFACES_MITER_LIMIT,
    )
}

/// `offset(src, delta, SUPPORT_SURFACES_OFFSET_PARAMETERS)`.
#[inline]
fn sup_offset(src: &[Polygon], delta: f32) -> Polygons {
    offset_jt(
        src,
        delta,
        SUPPORT_SURFACES_JOIN_TYPE,
        SUPPORT_SURFACES_MITER_LIMIT,
    )
}

/// `offset(expolygons, delta, SUPPORT_SURFACES_OFFSET_PARAMETERS)`.
#[inline]
fn sup_offset_expolys(src: &[ExPolygon], delta: f32) -> Polygons {
    offset_jt(
        &to_polygons_ex(src),
        delta,
        SUPPORT_SURFACES_JOIN_TYPE,
        SUPPORT_SURFACES_MITER_LIMIT,
    )
}

/// `diff(a, b)` without a safety offset.
#[inline]
fn dif(a: &[Polygon], b: &[Polygon]) -> Polygons {
    diff(a, b, ApplySafetyOffset::No)
}

/// `intersection(a, b)` without a safety offset.
#[inline]
fn isect(a: &[Polygon], b: &[Polygon]) -> Polygons {
    intersection(a, b, ApplySafetyOffset::No)
}

/// `collect_region_slices_by_type(layer, surface_type)`.
pub fn collect_region_slices_by_type(layer: &Layer, surface_type: SurfaceType) -> Polygons {
    let mut out = Polygons::new();
    for region in layer.regions() {
        for surface in &region.slices.surfaces {
            if surface.surface_type == surface_type {
                polygons_append_expolygon(&mut out, &surface.expolygon);
            }
        }
    }
    out
}

/// `collect_slices_outer(layer)`: outer contours of all slices of this layer,
/// useful for calculating the support base with the holes filled.
pub fn collect_slices_outer(layer: &Layer) -> Polygons {
    layer.lslices.iter().map(|ex| ex.contour.clone()).collect()
}

// ---------------------------------------------------------------------------
// SupportGridParams / SupportGridPattern
// ---------------------------------------------------------------------------

/// `struct SupportGridParams`.
#[derive(Debug, Clone, Copy)]
pub struct SupportGridParams {
    pub style: SupportMaterialStyle,
    pub grid_resolution: f64,
    pub support_angle: f64,
    pub extrusion_width: f64,
    pub support_closing_radius: f64,
    pub expansion_to_slice: CoordT,
    pub expansion_to_propagate: CoordT,
}

impl SupportGridParams {
    /// `SupportGridParams(object_config, support_material_flow)`.
    pub fn new(object_config: &PrintObjectConfig, support_material_flow: &Flow) -> Self {
        Self {
            style: object_config.support_style(),
            grid_resolution: object_config.support_base_pattern_spacing()
                + support_material_flow.spacing() as f64,
            support_angle: (object_config.support_angle()).to_radians(),
            extrusion_width: support_material_flow.spacing() as f64,
            // Upstream: `object_config.support_closing_radius.value` is commented
            // out and hardcoded to 2.0.
            support_closing_radius: 2.0,
            expansion_to_slice: support_material_flow.scaled_spacing() as CoordT / 2 + 5,
            expansion_to_propagate: -3,
        }
    }
}

/// The polygons a [`SupportGridPattern`] works on, pre-rotated by
/// `-support_angle` for the grid style.
///
/// Upstream keeps `const Polygons *m_support_polygons` pointing either at the
/// caller's polygons or at the `m_support_polygons_rotated` member of the same
/// object. That is a self-reference, which safe Rust cannot express, so the
/// (possibly rotated) polygons are hoisted into this separate owner that the
/// caller keeps alive across the `SupportGridPattern`'s lifetime. The
/// `EdgeGrid::Grid` inside the pattern then borrows from here.
pub struct SupportGridSource {
    style: SupportMaterialStyle,
    support: Polygons,
    trimming: Polygons,
}

impl SupportGridSource {
    /// The style normalization plus the optional rotation of the
    /// `SupportGridPattern` constructor.
    pub fn new(
        support_polygons: &Polygons,
        trimming_polygons: &Polygons,
        params: &SupportGridParams,
    ) -> Self {
        let mut style = params.style;
        if style == SupportMaterialStyle::Default {
            style = SupportMaterialStyle::Grid;
        }
        if matches!(
            style,
            SupportMaterialStyle::TreeSlim
                | SupportMaterialStyle::TreeStrong
                | SupportMaterialStyle::TreeHybrid
                | SupportMaterialStyle::TreeOrganic
        ) {
            style = SupportMaterialStyle::Grid;
        }
        let mut support = support_polygons.clone();
        let mut trimming = trimming_polygons.clone();
        if style == SupportMaterialStyle::Grid && params.support_angle != 0. {
            // Create a copy of the rotated contours.
            crate::polygon::polygons_rotate(&mut support, -params.support_angle);
            crate::polygon::polygons_rotate(&mut trimming, -params.support_angle);
        }
        Self {
            style,
            support,
            trimming,
        }
    }
}

/// `rasterize_polygons` (SupportMaterial.cpp:170): paint `polygons` into a
/// `grid_size` gray8 buffer whose pixel (0, 0) has its lower left corner at
/// `left_bottom`, anti-aliased by AGG.
fn rasterize_polygons(
    grid_size: (i32, i32),
    pixel_size: f64,
    left_bottom: Point,
    polygons: &[Polygon],
) -> Vec<u8> {
    let convert_pt = |pt: &Point| {
        (
            (pt.x - left_bottom.x) as f64 / pixel_size,
            (pt.y - left_bottom.y) as f64 / pixel_size,
        )
    };
    let mut paths: Vec<Vec<(f64, f64)>> = Vec::with_capacity(polygons.len());
    for polygon in polygons {
        // Upstream dereferences `points.begin()` unconditionally.
        debug_assert!(!polygon.points.is_empty());
        if polygon.points.is_empty() {
            continue;
        }
        let mut path: Vec<(f64, f64)> = Vec::with_capacity(polygon.points.len() + 1);
        let pt_front = convert_pt(&polygon.points[0]);
        path.push(pt_front);
        for pt in &polygon.points[1..] {
            path.push(convert_pt(pt));
        }
        path.push(pt_front);
        paths.push(path);
    }
    super::agg_rasterizer::render_polygons_gray8(grid_size.0, grid_size.1, &paths)
}

/// `contours_simplified` (SupportMaterial.cpp:202), the AGG build's: trace the
/// boundaries of the non-zero cells of `grid` (which has its boundary pixels
/// unset), scale them back into the world, and move every corner by `offset`.
fn contours_simplified(
    grid_size: (i32, i32),
    pixel_size: f64,
    left_bottom: Point,
    grid: &[u8],
    offset: CoordT,
    fill_holes: bool,
) -> Polygons {
    debug_assert!(((2 * offset).abs() as f64) < pixel_size - 10.);
    let (gx, gy) = grid_size;

    // Fill in empty cells, which have a left / right neighbor filled.
    // Fill in empty cells, which have the top / bottom neighbor filled.
    let mut cell_inside_data: Vec<u8> = Vec::new();
    if fill_holes {
        cell_inside_data = grid.to_vec();
        for r in 1..gy - 1 {
            for c in 1..gx - 1 {
                let addr = (r * gx + c) as usize;
                if (grid[addr - 1] != 0 && grid[addr + 1] != 0)
                    || (grid[addr - gx as usize] != 0 && grid[addr + gx as usize] != 0)
                {
                    cell_inside_data[addr] = 1;
                }
            }
        }
    }
    let cell_inside: &[u8] = if fill_holes { &cell_inside_data } else { grid };

    // 1) Collect the lines.
    let mut lines: Vec<(Point, Point)> = Vec::new();
    let mut start_point_to_line_idx: Vec<(Point, i32)> = Vec::new();
    for r in 1..gy {
        for c in 1..gx {
            let addr = (r * gx + c) as usize;
            let left = cell_inside[addr - 1] != 0;
            let top = cell_inside[addr - gx as usize] != 0;
            let current = cell_inside[addr] != 0;
            let (c, r) = (c as CoordT, r as CoordT);
            if left != current {
                lines.push(if left {
                    (Point::new(c, r + 1), Point::new(c, r))
                } else {
                    (Point::new(c, r), Point::new(c, r + 1))
                });
                start_point_to_line_idx.push((lines[lines.len() - 1].0, lines.len() as i32 - 1));
            }
            if top != current {
                lines.push(if top {
                    (Point::new(c, r), Point::new(c + 1, r))
                } else {
                    (Point::new(c + 1, r), Point::new(c, r))
                });
                start_point_to_line_idx.push((lines[lines.len() - 1].0, lines.len() as i32 - 1));
            }
        }
    }
    // `std::sort` by the start point only (SupportMaterial.cpp:249). The line
    // index in `.1` is not in the comparator, so the two lines that start at a
    // grid corner where the boundary turns tie - the chaining loop below has a
    // branch for exactly that case, "This is a corner, where two lines meet
    // exactly" - and the order decides the walk: the `equal_range` is scanned
    // front to back, the first unprocessed line seeds `i_next`, a later one
    // replaces it only on a positive cross product, and reaching `i_candidate`
    // closes the loop. Swap two tied entries and a different line is taken, or
    // the loop closes a step earlier. `msvc_sort_by` leaves the ties where the
    // Windows build of OrcaSlicer 2.3.2 leaves them.
    crate::algorithm::msvc_sort::msvc_sort_by(&mut start_point_to_line_idx, |l, r| point_lex_lt(&l.0, &r.0));

    // 2) Chain the lines.
    let mut line_processed = vec![false; lines.len()];
    let mut out = Polygons::new();
    for i_candidate in 0..lines.len() as i32 {
        if line_processed[i_candidate as usize] {
            continue;
        }
        let mut poly = Polygon::default();
        line_processed[i_candidate as usize] = true;
        poly.points.push(lines[i_candidate as usize].1);
        let mut i_line_current = i_candidate;
        'chain: loop {
            let key = lines[i_line_current as usize].1;
            let lo = start_point_to_line_idx.partition_point(|e| point_lex_lt(&e.0, &key));
            let hi = start_point_to_line_idx.partition_point(|e| !point_lex_lt(&key, &e.0));
            // The interval has to be non empty, there shall be at least one line
            // continuing the current one.
            debug_assert!(lo != hi);
            let mut i_next: i32 = -1;
            for e in &start_point_to_line_idx[lo..hi] {
                if e.1 == i_candidate {
                    // closing the loop.
                    break 'chain;
                }
                if line_processed[e.1 as usize] {
                    continue;
                }
                if i_next == -1 {
                    i_next = e.1;
                } else {
                    // This is a corner, where two lines meet exactly. Pick the
                    // line, which encloses a smallest angle with the current edge.
                    let line_current = lines[i_line_current as usize];
                    let line_next = lines[e.1 as usize];
                    let v1 = line_current.1 - line_current.0;
                    let v2 = line_next.1 - line_next.0;
                    let cross: i64 = v1.x * v2.y - v2.x * v1.y;
                    if cross > 0 {
                        // This has to be a convex right angle. There is no better next line.
                        i_next = e.1;
                        break;
                    }
                }
            }
            line_processed[i_next as usize] = true;
            i_line_current = i_next;
            poly.points.push(lines[i_line_current as usize].1);
        }
        out.push(poly);
    }

    // 3) Scale the polygons back into world, shrink slightly and remove collinear points.
    for poly in out.iter_mut() {
        for p in poly.points.iter_mut() {
            // `Point::operator*=(double)` truncates.
            p.x = (p.x as f64 * pixel_size) as CoordT;
            p.y = (p.y as f64 * pixel_size) as CoordT;
            p.x += left_bottom.x;
            p.y += left_bottom.y;
        }
        // Shrink the contour slightly, so if the same contour gets discretized
        // and simplified again, one will get the same result.
        // Remove collinear points.
        let n = poly.points.len();
        let mut pts: Points = Vec::with_capacity(n);
        for j in 0..n {
            let j0 = if j == 0 { n - 1 } else { j - 1 };
            let j2 = if j + 1 == n { 0 } else { j + 1 };
            let v = poly.points[j2] - poly.points[j0];
            if v.x != 0 && v.y != 0 {
                // This is a corner point. Copy it to the output contour.
                let mut p = poly.points[j];
                p.y += if v.x < 0 { -offset } else { offset };
                p.x += if v.y > 0 { -offset } else { offset };
                pts.push(p);
            }
        }
        poly.points = pts;
    }
    out
}

/// `SupportGridPattern::dilate_trimming_region` (SupportMaterial.cpp:980):
/// unmask the boundary pixels of the trimming region (8-neighbourhood).
fn dilate_trimming_region(trimming: &[u8], grid_size: (i32, i32)) -> Vec<u8> {
    let gx = grid_size.0;
    let mut dilated = vec![0u8; trimming.len()];
    for r in 1..grid_size.1 - 1 {
        for c in 1..gx - 1 {
            let mut addr = (c + (r - 1) * gx) as usize;
            let mut b = trimming[addr - 1] != 0 && trimming[addr] != 0 && trimming[addr + 1] != 0;
            addr += gx as usize;
            b = b && trimming[addr - 1] != 0 && trimming[addr] != 0 && trimming[addr + 1] != 0;
            addr += gx as usize;
            b = b && trimming[addr - 1] != 0 && trimming[addr] != 0 && trimming[addr + 1] != 0;
            dilated[addr - gx as usize] = b as u8;
        }
    }
    dilated
}

/// `SupportGridPattern::seed_fill_block` (SupportMaterial.cpp:1001): seed fill
/// each (oversampling x oversampling) block up to the dilated trimming region.
fn seed_fill_block(
    grid: &mut [u8],
    grid_size: (i32, i32),
    trimming: &[u8],
    grid_blocks: (i32, i32),
    oversampling: i32,
) {
    let size = oversampling;
    let stride = grid_size.0;
    for block_r in 0..grid_blocks.1 {
        for block_c in 0..grid_blocks.0 {
            // Propagate the support pixels over the macro cell up to the trimming mask.
            let base = block_c * size + 1 + (block_r * size + 1) * stride;
            // PROPAGATION_STEP(offset)
            let mut step = |r: i32, c: i32, offset: i32| {
                let addr = base + r * stride + c;
                let addr2 = addr + offset;
                if grid[addr2 as usize] != 0 && trimming[addr as usize] == 0 && trimming[addr2 as usize] == 0
                {
                    grid[addr as usize] = 1;
                }
            };
            // Top to bottom propagation.
            for r in 0..size {
                if r > 0 {
                    for c in 0..size {
                        step(r, c, -stride);
                    }
                }
                for c in 1..size {
                    step(r, c, -1);
                }
                for c in (0..size - 1).rev() {
                    step(r, c, 1);
                }
            }
            // Bottom to top propagation.
            for r in (0..size - 1).rev() {
                for c in 0..size {
                    step(r, c, stride);
                }
                for c in 1..size {
                    step(r, c, -1);
                }
                for c in (0..size - 1).rev() {
                    step(r, c, 1);
                }
            }
        }
    }
}

/// `class SupportGridPattern`.
///
/// Stretches support islands into a grid (the `smsGrid` style) or merges them
/// morphologically (the `smsSnug` style).
pub struct SupportGridPattern<'a> {
    style: SupportMaterialStyle,
    src: &'a SupportGridSource,
    /// Angle in radians by which the whole support is rotated.
    support_angle: CoordF,
    /// X spacing of the support lines parallel with the Y axis.
    support_spacing: CoordF,
    extrusion_width: CoordF,
    /// For snug supports: the morphological closing radius of the support areas.
    support_material_closing_radius: CoordF,
    /// `m_bbox`, `m_pixel_size`, `m_grid_size` and `m_grid2` of the
    /// `SUPPORT_USE_AGG_RASTERIZER` build; `None` for the snug style.
    raster: Option<SupportRaster>,
}

/// The rasterized support grid of `SupportGridPattern` (SupportMaterial.cpp:676-705).
struct SupportRaster {
    bbox: BoundingBox,
    pixel_size: f64,
    grid_size: (i32, i32),
    grid2: Vec<u8>,
}

impl<'a> SupportGridPattern<'a> {
    /// `SupportGridPattern(support_polygons, trimming_polygons, params)`.
    pub fn new(src: &'a SupportGridSource, params: &SupportGridParams) -> Self {
        let mut out = Self {
            style: src.style,
            src,
            support_angle: params.support_angle,
            support_spacing: params.grid_resolution,
            extrusion_width: params.extrusion_width,
            support_material_closing_radius: params.support_closing_radius,
            raster: None,
        };
        if src.style == SupportMaterialStyle::Grid {
            // Prepare the grid data; it is reused when extracting support structures.
            //
            // Resolution of the sparse support grid.
            let grid_resolution = scale_(out.support_spacing) as CoordT;
            let mut bbox = get_extents_polygons(&src.support);
            bbox.offset(20.0);
            // Align the bounding box with the sparse support grid.
            bbox.align_to_grid(grid_resolution);

            // SupportMaterial.cpp:677-698, the `SUPPORT_USE_AGG_RASTERIZER` build.
            let mut m_bbox = bbox;
            // Oversample the grid to avoid leaking of supports through or around
            // the object walls. `int extrusion_width_scaled = scale_(...)`
            // truncates.
            let extrusion_width_scaled = scale_(params.extrusion_width) as i32;
            let oversampling =
                ((scale_(out.support_spacing) / (extrusion_width_scaled + 100) as f64) as i32).clamp(1, 8);
            let pixel_size = f64::max(
                (extrusion_width_scaled + 21) as f64,
                scale_(out.support_spacing / oversampling as f64),
            );
            // Add one empty column / row boundaries.
            m_bbox.offset(pixel_size);
            // Grid size fitting the support polygons plus one pixel boundary
            // around the polygons.
            let grid_size_raw = (
                ((m_bbox.max.x - m_bbox.min.x) as f64 / pixel_size).ceil() as i32,
                ((m_bbox.max.y - m_bbox.min.y) as f64 / pixel_size).ceil() as i32,
            );
            // Overlay macro blocks of (oversampling x oversampling) over the grid.
            let grid_blocks = (
                (grid_size_raw.0 + oversampling - 1 - 2) / oversampling,
                (grid_size_raw.1 + oversampling - 1 - 2) / oversampling,
            );
            // and resize the grid to fit the macro blocks + one pixel boundary.
            let grid_size = (grid_blocks.0 * oversampling + 2, grid_blocks.1 * oversampling + 2);
            debug_assert!(grid_size.0 >= grid_size_raw.0);
            debug_assert!(grid_size.1 >= grid_size_raw.1);
            let mut grid2 = rasterize_polygons(grid_size, pixel_size, m_bbox.min, &src.support);

            seed_fill_block(
                &mut grid2,
                grid_size,
                &dilate_trimming_region(
                    &rasterize_polygons(grid_size, pixel_size, m_bbox.min, &src.trimming),
                    grid_size,
                ),
                grid_blocks,
                oversampling,
            );
            out.raster = Some(SupportRaster {
                bbox: m_bbox,
                pixel_size,
                grid_size,
                grid2,
            });
        }
        out
    }

    fn support_polys(&self) -> &[Polygon] {
        &self.src.support
    }

    fn trimming_polys(&self) -> &[Polygon] {
        &self.src.trimming
    }

    /// `SupportGridPattern::extract_support(offset_in_grid, fill_holes)`.
    ///
    /// Extracts polygons from the grid, offsets them by `offset_in_grid`, and
    /// trims them by the trimming polygons. Trimming may split the extracted
    /// polygons into pieces; every piece that does not contain an island sample
    /// is dropped.
    pub fn extract_support(&self, offset_in_grid: CoordT, fill_holes: bool) -> Polygons {
        match self.style {
            SupportMaterialStyle::TreeSlim
            | SupportMaterialStyle::TreeStrong
            | SupportMaterialStyle::TreeHybrid
            | SupportMaterialStyle::TreeOrganic => {
                debug_assert!(false, "extract_support called for a tree support style");
                Polygons::new()
            }
            SupportMaterialStyle::Grid | SupportMaterialStyle::Default => {
                let raster = match self.raster.as_ref() {
                    Some(r) => r,
                    None => return Polygons::new(),
                };
                let support_polygons_simplified = contours_simplified(
                    raster.grid_size,
                    raster.pixel_size,
                    raster.bbox.min,
                    &raster.grid2,
                    offset_in_grid,
                    fill_holes,
                );

                let mut islands = diff_ex(
                    &support_polygons_simplified,
                    self.trimming_polys(),
                    ApplySafetyOffset::No,
                );

                let mut out = Polygons::new();

                // Sample a single point per input support polygon and keep it as
                // a reference, so the corresponding polygons can be identified if
                // they get split into parts by the trimming polygons. As
                // `offset_in_grid` may be negative, the support polygons may stick
                // slightly outside of the islands, so trim them with the islands.
                let samples = Self::island_samples(&if offset_in_grid > 0 {
                    // Expanding, thus the support polygons are all inside islands.
                    union_ex(self.support_polys())
                } else {
                    // Shrinking, thus the support polygons may be trimmed a tiny
                    // bit by the islands.
                    intersection_ex(self.support_polys(), &islands, ApplySafetyOffset::No)
                });

                let mut samples_inside: Vec<(Point, bool)> = Vec::new();
                for island in islands.iter_mut() {
                    let bbox = crate::polygon::get_extents(&island.contour);
                    // The samples are sorted lexicographically.
                    let lo = Point::new(bbox.min.x - 1, bbox.min.y - 1);
                    let hi = Point::new(bbox.max.x + 1, bbox.max.y + 1);
                    let it_lower = samples.partition_point(|p| point_lex_lt(p, &lo));
                    let it_upper = samples.partition_point(|p| !point_lex_lt(&hi, p));
                    samples_inside.clear();
                    for p in &samples[it_lower..it_upper] {
                        if bbox.contains(*p) {
                            samples_inside.push((*p, false));
                        }
                    }
                    if samples_inside.is_empty() {
                        continue;
                    }
                    // For all `samples_inside`, count the boundary crossings.
                    for i_contour in 0..=island.holes.len() {
                        let contour = if i_contour == 0 {
                            &island.contour
                        } else {
                            &island.holes[i_contour - 1]
                        };
                        if contour.points.is_empty() {
                            continue;
                        }
                        let pts = &contour.points;
                        let mut j = pts.len() - 1;
                        for i in 0..pts.len() {
                            // Upstream FIXME, preserved: this test is not
                            // numerically robust; in particular it does not handle
                            // horizontal segments at `y == point(1)` well.
                            for sample_inside in samples_inside.iter_mut() {
                                if (pts[i].y > sample_inside.0.y) != (pts[j].y > sample_inside.0.y) {
                                    let x1 = sample_inside.0.x as f64;
                                    let x2 = pts[i].x as f64
                                        + (pts[j].x - pts[i].x) as f64
                                            * (sample_inside.0.y - pts[i].y) as f64
                                            / (pts[j].y - pts[i].y) as f64;
                                    if x1 < x2 {
                                        sample_inside.1 = !sample_inside.1;
                                    }
                                }
                            }
                            j = i;
                        }
                    }
                    // If any sample is inside this island, add the island to the output.
                    if samples_inside.iter().any(|s| s.1) {
                        polygons_append_expolygon(&mut out, island);
                        island.contour.points.clear();
                        island.holes.clear();
                    }
                }

                if self.support_angle != 0. {
                    crate::polygon::polygons_rotate(&mut out, self.support_angle);
                }
                out
            }
            SupportMaterialStyle::Snug => {
                // Merge the support polygons by applying a morphological closing
                // and an inwards smoothing.
                let closing_distance = scale_(self.support_material_closing_radius) as f32;
                let smoothing_distance = scale_(self.extrusion_width) as CoordT;
                // Upstream FIXME, preserved (and the trimming variant is
                // commented out upstream): trimming with the object would make the
                // columns thinner but support interfaces may disappear.
                smooth_outward_polygons(
                    crate::clipper_utils::closing(
                        &self.src.support,
                        closing_distance,
                        closing_distance,
                        SUPPORT_SURFACES_JOIN_TYPE,
                        SUPPORT_SURFACES_MITER_LIMIT,
                    ),
                    smoothing_distance,
                )
            }
        }
    }

    /// `SupportGridPattern::island_samples(expolygons)`: sample one internal
    /// point per expolygon.
    ///
    /// Upstream FIXME, preserved: computing a complete offset just to get a
    /// single point is overkill, but at least it is robust.
    fn island_samples(expolygons: &[ExPolygon]) -> Vec<Point> {
        let mut pts: Vec<Point> = Vec::with_capacity(expolygons.len());
        for expoly in expolygons {
            if expoly.contour.points.len() > 2 {
                let polygons = offset_ex(expoly, -20.0);
                let polygons = to_polygons_ex(&polygons);
                for poly in &polygons {
                    if !poly.points.is_empty() {
                        // Take a small fixed number of samples of this polygon
                        // for robustness.
                        let num_points = poly.points.len();
                        let num_samples = num_points.min(4);
                        let stride = num_points / num_samples;
                        let mut i = 0;
                        while i < num_points {
                            pts.push(poly.points[i]);
                            i += stride;
                        }
                        break;
                    }
                }
            }
        }
        // Sort the points lexicographically so that a binary search can locate
        // the points inside a bounding box.
        pts.sort_by(|a, b| {
            if point_lex_lt(a, b) {
                std::cmp::Ordering::Less
            } else if point_lex_lt(b, a) {
                std::cmp::Ordering::Greater
            } else {
                std::cmp::Ordering::Equal
            }
        });
        pts
    }
}

/// `Point::operator<`: lexicographic by (x, y).
#[inline]
fn point_lex_lt(a: &Point, b: &Point) -> bool {
    a.x < b.x || (a.x == b.x && a.y < b.y)
}

// ---------------------------------------------------------------------------
// SupportMaterialInternal
// ---------------------------------------------------------------------------

/// The `SupportMaterialInternal` namespace.
pub mod internal {
    use super::*;

    /// `has_bridging_perimeters(const ExtrusionLoop&)`.
    pub fn loop_has_bridging_perimeters(l: &ExtrusionLoop) -> bool {
        for ep in &l.paths {
            if ep.role() == ExtrusionRole::OverhangPerimeter && !ep.polyline.points.is_empty() {
                return ep.size() >= if ep.is_closed() { 3 } else { 2 };
            }
        }
        false
    }

    /// `has_bridging_perimeters(const ExtrusionEntityCollection&)`.
    pub fn has_bridging_perimeters(perimeters: &ExtrusionEntityCollection) -> bool {
        for ee in &perimeters.entities {
            match ee {
                ExtrusionEntity::Collection(c) => {
                    for ee2 in &c.entities {
                        debug_assert!(!ee2.is_collection());
                        if let ExtrusionEntity::Loop(l) = ee2 {
                            if loop_has_bridging_perimeters(l) {
                                return true;
                            }
                        }
                    }
                }
                ExtrusionEntity::Loop(l) if loop_has_bridging_perimeters(l) => return true,
                _ => {}
            }
        }
        false
    }

    /// `has_bridging_fills(const ExtrusionEntityCollection&)`.
    pub fn has_bridging_fills(fills: &ExtrusionEntityCollection) -> bool {
        for ee in &fills.entities {
            // Upstream asserts that every entity of `fills` is a collection.
            if let ExtrusionEntity::Collection(c) = ee {
                for ee2 in &c.entities {
                    debug_assert!(!ee2.is_collection() && !ee2.is_loop());
                    if ee2.role() == ExtrusionRole::BridgeInfill
                        || ee2.role() == ExtrusionRole::InternalBridgeInfill
                    {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// `has_bridging_extrusions(const Layer&)`.
    pub fn has_bridging_extrusions(layer: &Layer) -> bool {
        for region in layer.regions() {
            if has_bridging_perimeters(&region.perimeters) {
                return true;
            }
            if region.fill_surfaces.has(SurfaceType::BottomBridge) && has_bridging_fills(&region.fills) {
                return true;
            }
        }
        false
    }

    /// `collect_bridging_perimeter_areas(const ExtrusionLoop&, expansion_scaled, out)`.
    pub fn collect_bridging_perimeter_areas_loop(
        l: &ExtrusionLoop,
        expansion_scaled: f32,
        out: &mut Polygons,
    ) {
        debug_assert!(expansion_scaled >= 0.);
        for ep in &l.paths {
            if ep.role() == ExtrusionRole::OverhangPerimeter && !ep.polyline.points.is_empty() {
                let exp = 0.5 * scale_(ep.width as f64) as f32 + expansion_scaled;
                if ep.is_closed() {
                    if ep.size() >= 3 {
                        // This is a complete loop. Add the outer contour first.
                        let mut points = ep.polyline.points.clone();
                        points.pop();
                        let mut poly = Polygon::from_points(points);
                        if poly.area() < 0. {
                            poly.points.reverse();
                        }
                        let src = std::slice::from_ref(&poly);
                        polygons_append(out, &sup_offset(src, exp));
                        let mut holes = sup_offset(src, -exp);
                        polygons_reverse(&mut holes);
                        polygons_append(out, &holes);
                    }
                } else if ep.size() >= 2 {
                    // Offset the polyline.
                    let thick = offset_polyline(
                        &ep.polyline,
                        exp,
                        DEFAULT_LINE_JOIN_TYPE,
                        DEFAULT_LINE_MITER_LIMIT,
                        DEFAULT_END_TYPE,
                    );
                    polygons_append(out, &thick);
                }
            }
        }
    }

    /// `collect_bridging_perimeter_areas(const ExtrusionEntityCollection&, expansion_scaled, out)`.
    pub fn collect_bridging_perimeter_areas(
        perimeters: &ExtrusionEntityCollection,
        expansion_scaled: f32,
        out: &mut Polygons,
    ) {
        for ee in &perimeters.entities {
            match ee {
                ExtrusionEntity::Collection(c) => {
                    for ee2 in &c.entities {
                        debug_assert!(!ee2.is_collection());
                        if let ExtrusionEntity::Loop(l) = ee2 {
                            collect_bridging_perimeter_areas_loop(l, expansion_scaled, out);
                        }
                    }
                }
                ExtrusionEntity::Loop(l) => collect_bridging_perimeter_areas_loop(l, expansion_scaled, out),
                _ => {}
            }
        }
    }

    /// `SupportMaterialInternal::remove_bridges_from_contacts(print_config, lower_layer, lower_layer_polygons, layerm, fw, contact_polygons)`.
    ///
    /// This is the `SupportMaterial.cpp` copy of the function; it differs from
    /// the `SupportCommon.cpp` one (ported as
    /// [`crate::support::support_common::remove_bridges_from_contacts`]) in that
    /// it takes `lower_layer_polygons` explicitly and uses the `thick_bridges`
    /// overload of `bridging_flow`.
    #[allow(clippy::too_many_arguments)]
    pub fn remove_bridges_from_contacts(
        print_config: &PrintConfig,
        object_config: &PrintObjectConfig,
        region: &PrintRegion,
        lower_layer: &Layer,
        lower_layer_polygons: &Polygons,
        layerm: &LayerRegion,
        layer_ctx: &crate::layer_region::LayerContext<'_>,
        fw: f32,
        contact_polygons: &mut Polygons,
    ) {
        // Compute the area of the bridging perimeters.
        let mut bridges: Polygons = Polygons::new();
        {
            // Surface supporting this layer, expanded by 0.5 * nozzle_diameter.
            //
            // Upstream FIXME, preserved: to mimic the perimeter generator's
            // decision one should use half the external perimeter width.
            let nozzle = nozzle_diameter_at(
                print_config,
                (region.config().wall_filament() - 1).max(0) as usize,
            );
            let lower_grown_slices = sup_expand(lower_layer_polygons, 0.5 * scale_(nozzle) as f32);
            // Trim the perimeters of this layer by the lower layer to get the
            // unsupported pieces of perimeters.
            let mut perimeter_polylines = crate::polyline::Polylines::new();
            layerm.perimeters.collect_polylines(&mut perimeter_polylines);
            let overhang_perimeters =
                crate::clipper_utils::diff_pl(&perimeter_polylines, &lower_grown_slices);

            let perimeter_bridge_flow = match layerm.bridging_flow(
                region,
                layer_ctx,
                FlowRole::Perimeter,
                object_config.thick_bridges(),
            ) {
                Ok(f) => f,
                Err(_) => return,
            };
            // Upstream FIXME, preserved: one may want to use a maximum of the
            // bridging flow width and the normal flow width.
            let w = 0.5
                * perimeter_bridge_flow
                    .scaled_width()
                    .max(perimeter_bridge_flow.scaled_spacing()) as f32
                + scaled(0.001) as f32;
            for mut polyline in overhang_perimeters {
                if polyline.is_straight() {
                    // This is a bridge.
                    polyline.extend_start(fw as f64);
                    polyline.extend_end(fw as f64);
                    // Is the straight perimeter segment supported at both sides?
                    let pts = [*polyline.first_point(), *polyline.last_point()];
                    let mut supported = [false, false];
                    let mut i = 0;
                    while i < lower_layer.lslices.len() && !(supported[0] && supported[1]) {
                        for j in 0..2 {
                            if !supported[j]
                                && lower_layer
                                    .lslices_bboxes
                                    .get(i)
                                    .map(|b| b.contains(pts[j]))
                                    .unwrap_or(false)
                                && lower_layer.lslices[i].contains(pts[j], true)
                            {
                                supported[j] = true;
                            }
                        }
                        i += 1;
                    }
                    if supported[0] && supported[1] {
                        // Offset a polyline into a thick line.
                        let thick = offset_polyline(
                            &polyline,
                            w,
                            DEFAULT_LINE_JOIN_TYPE,
                            DEFAULT_LINE_MITER_LIMIT,
                            DEFAULT_END_TYPE,
                        );
                        polygons_append(&mut bridges, &thick);
                    }
                }
            }
            bridges = union_(&bridges);
        }
        // Remove the entire bridges and only support the unsupported edges.
        for surface in &layerm.fill_surfaces.surfaces {
            if surface.surface_type == SurfaceType::BottomBridge && surface.bridge_angle >= 0.0 {
                polygons_append_expolygon(&mut bridges, &surface.expolygon);
            }
        }
        // Remove the unsupported ends of the bridges from the bridged areas.
        //
        // Upstream FIXME, preserved: add supports at regular intervals to support
        // long bridges.
        let unsupported = if layerm.unsupported_bridge_edges.is_empty() {
            Polygons::new()
        } else {
            crate::clipper_utils::offset_polylines(
                &layerm.unsupported_bridge_edges,
                scale_(SUPPORT_MATERIAL_MARGIN) as f32,
                SUPPORT_SURFACES_JOIN_TYPE,
                SUPPORT_SURFACES_MITER_LIMIT,
                DEFAULT_END_TYPE,
            )
        };
        bridges = dif(&bridges, &unsupported);
        // Remove the bridged areas from the supported areas.
        *contact_polygons =
            crate::clipper_utils::diff_clipped(contact_polygons, &bridges, ApplySafetyOffset::Yes);
    }
}

// ---------------------------------------------------------------------------
// The object view
// ---------------------------------------------------------------------------

/// The read-mostly slice of a `PrintObject` that the classic generator needs.
///
/// `layers` is `&mut` because `detect_overhangs` / `top_contact_layers` write the
/// BBS scratch fields `Layer::sharp_tails`, `Layer::sharp_tails_height` and
/// `Layer::cantilevers` (upstream mutates them through a `const Layer&`, which
/// only compiles because those members are effectively treated as mutable).
pub struct SupportObjectView<'a> {
    pub print_config: &'a PrintConfig,
    pub object_config: &'a PrintObjectConfig,
    pub slicing_params: &'a SlicingParameters,
    /// `PrintObject::layers()`.
    pub layers: &'a mut Vec<Layer>,
    /// The `Print`'s regions, indexed by `LayerRegion::region_id`.
    pub regions: &'a [PrintRegion],
    /// `PrintObject::slice_support_enforcers()` **with**
    /// `project_and_append_custom_facets(false, ENFORCER, ...)` already appended
    /// — the pair `SupportMaterial.cpp:1327-1333` builds, which
    /// [`crate::print_object::PrintObject::support_enforcers_with_custom_facets`]
    /// produces in one call. A painted support enforcer therefore arrives here.
    pub enforcers_layers: Vec<Polygons>,
    /// `PrintObject::slice_support_blockers()` with
    /// `project_and_append_custom_facets(false, BLOCKER, ...)` appended; see
    /// [`Self::enforcers_layers`].
    pub blockers_layers: Vec<Polygons>,
    /// `TreeSupport::m_vertical_enforcer_points` (`TreeSupport.hpp:413`): the
    /// `(centroid, unit normal)` pair of every **vertical** facet painted as an
    /// ENFORCER, which `slice_mesh_slabs` reports through its `vertical_points`
    /// out-parameter (`TriangleMeshSlicer.cpp:2136-2139`) and
    /// `project_and_append_custom_facets` forwards.
    ///
    /// A vertical facet projects into neither slab set, so these points are the
    /// *only* way a painted vertical wall reaches a support generator. Both
    /// coordinate conventions are upstream's: `x` / `y` are **scaled**
    /// coordinates held in an `f32` (`transform_mesh_vertices_for_slicing`
    /// pre-scales XY and leaves Z alone) and `z` is unscaled millimetres, so the
    /// normal is the cross product of two mixed-unit edges. Carried over
    /// unchanged.
    ///
    /// Only the BBS tree generator reads it:
    /// [`crate::support::tree_support::TreeSupport::generate_contact_points`]
    /// (`TreeSupport.cpp:3210-3221`, `:3336-3342`) and the organic path's
    /// overhang assembly (`TreeSupport3D.cpp:3405-3419`). The classic generator
    /// passes `nullptr` for it (`SupportMaterial.cpp:1332`) and ignores this
    /// field.
    pub vertical_enforcer_points: Vec<(Vec3f, Vec3f)>,
    /// `PrintObject::has_brim()`.
    pub has_brim: bool,
}

impl SupportObjectView<'_> {
    /// `PrintObject::total_layer_count()`.
    fn total_layer_count(&self) -> usize {
        self.layers.len() + self.slicing_params.raft_layers()
    }

    /// `PrintObject::layer_count()`.
    pub(super) fn layer_count(&self) -> usize {
        self.layers.len()
    }

    fn region_of(&self, layer_region: &LayerRegion) -> &PrintRegion {
        &self.regions[layer_region.print_object_region_id()]
    }
}

/// What [`PrintObjectSupportMaterial::generate`] produces.
pub struct SupportGeneratorOutput {
    /// The `SupportLayer`s to install into `PrintObject::support_layers`.
    pub support_layers: Vec<SupportLayer>,
    /// The layer arena, kept alive for inspection / tests.
    pub storage: SupportGeneratorLayerStorage,
    /// The specs that produced `support_layers`, in order.
    pub layer_specs: Vec<SupportLayerSpec>,
}

// ---------------------------------------------------------------------------
// PrintObjectSupportMaterial
// ---------------------------------------------------------------------------

/// `class PrintObjectSupportMaterial`.
///
/// Manages the raft and the supports for a single `PrintObject`.
pub struct PrintObjectSupportMaterial {
    slicing_params: SlicingParameters,
    support_params: SupportParameters,
}

impl PrintObjectSupportMaterial {
    /// `PrintObjectSupportMaterial(object, slicing_params)`.
    pub fn new(slicing_params: SlicingParameters, support_params: SupportParameters) -> Self {
        Self {
            slicing_params,
            support_params,
        }
    }

    /// `PrintObjectSupportMaterial::has_raft()`.
    pub fn has_raft(&self) -> bool {
        self.slicing_params.has_raft()
    }

    /// `PrintObjectSupportMaterial::has_support()`.
    pub fn has_support(&self, object_config: &PrintObjectConfig) -> bool {
        object_config.enable_support() || object_config.enforce_support_layers() != 0
    }

    /// `PrintObjectSupportMaterial::build_plate_only()`.
    pub fn build_plate_only(&self, object_config: &PrintObjectConfig) -> bool {
        self.has_support(object_config) && object_config.support_on_build_plate_only()
    }

    /// `PrintObjectSupportMaterial::synchronize_layers()`.
    ///
    /// BBS: the `m_slicing_params.soluble_interface &&` half of the condition is
    /// commented out upstream.
    pub fn synchronize_layers(&self, print_config: &PrintConfig) -> bool {
        !print_config.independent_support_layer_height()
    }

    /// `PrintObjectSupportMaterial::has_contact_loops()`.
    pub fn has_contact_loops(&self, object_config: &PrintObjectConfig) -> bool {
        object_config.support_interface_loop_pattern()
    }

    /// `PrintObjectSupportMaterial::generate(PrintObject &object)`.
    ///
    /// Generates the support material for the object. Returns the support layers
    /// with their extrusion paths and islands filled in, for the caller to move
    /// into the `PrintObject`.
    pub fn generate(&self, object: &mut SupportObjectView<'_>) -> SupportGeneratorOutput {
        let mut storage = SupportGeneratorLayerStorage::new();
        let empty = SupportGeneratorOutput {
            support_layers: Vec::new(),
            storage: SupportGeneratorLayerStorage::new(),
            layer_specs: Vec::new(),
        };

        // Per object layer projection of the object below the layer onto the print bed.
        let mut buildplate_covered = self.buildplate_covered(object);

        // Determine the top contact surfaces of the support, defined as
        // `contact = overhangs - clearance + margin`. If a raft is to be
        // generated, the 1st top contact layer contains the 1st object layer
        // silhouette without holes.
        let mut top_contacts = self.top_contact_layers(object, &buildplate_covered, &mut storage);
        if top_contacts.is_empty() {
            // Nothing is supported, no supports are generated.
            return empty;
        }

        // Determine the bottom contact surfaces of the supports over the top
        // surfaces of the object.
        let mut layer_support_areas: Vec<Polygons> = Vec::new();
        let bottom_contacts = self.bottom_contact_layers_and_layer_support_areas(
            object,
            &top_contacts,
            &mut buildplate_covered,
            &mut storage,
            &mut layer_support_areas,
        );

        // Allocate empty layers between the top / bottom support contact layers
        // as placeholders for the base and intermediate support layers.
        let mut intermediate_layers =
            self.raft_and_intermediate_support_layers(object, &bottom_contacts, &top_contacts, &mut storage);

        self.trim_support_layers_by_object(
            object,
            &top_contacts,
            self.slicing_params.gap_support_object,
            self.slicing_params.gap_object_support,
            self.support_params.gap_xy,
            &mut storage,
        );

        // Fill in the intermediate layers between the top / bottom support
        // contact layers and trim them by the object.
        self.generate_base_layers(
            object,
            &bottom_contacts,
            &top_contacts,
            &mut intermediate_layers,
            &layer_support_areas,
            &mut storage,
        );

        // The top and bottom contacts are thick slabs and may overlap, causing
        // over-extrusion and unwanted strong bonds to the object. Trim the top
        // contacts by their overlapping bottom contacts to leave a gap.
        self.trim_top_contacts_by_bottom_contacts(&bottom_contacts, &mut top_contacts, &mut storage);

        // Propagate the top / bottom contact layers to generate the interface
        // layers and the base interface layers.
        let mut empty_layers_a: Vec<SupportGeneratorLayerId> = Vec::new();
        let mut empty_layers_b: Vec<SupportGeneratorLayerId> = Vec::new();
        let (interface_layers, base_interface_layers) = generate_interface_layers(
            &self.support_params,
            &bottom_contacts,
            &top_contacts,
            &mut empty_layers_a,
            &mut empty_layers_b,
            &intermediate_layers,
            &mut storage,
        );

        // If a raft is to be generated, the 1st top contact layer contains the 1st
        // object layer silhouette with the holes filled, and there is also a 1st
        // intermediate layer containing the bases of the support columns. Inflate
        // those bases and create the raft base under the object.
        let first_layer_lslices = object
            .layers
            .first()
            .map(|l| l.lslices.clone())
            .unwrap_or_default();
        let raft_layers = generate_raft_base(
            object.object_config,
            object.has_brim,
            &first_layer_lslices,
            &self.support_params,
            &self.slicing_params,
            &top_contacts,
            &interface_layers,
            &base_interface_layers,
            &intermediate_layers,
            &mut storage,
        );

        let (_layers_sorted, layer_specs) = generate_support_layers(
            &raft_layers,
            &bottom_contacts,
            &top_contacts,
            &intermediate_layers,
            &interface_layers,
            &base_interface_layers,
            &mut storage,
        );

        // Install the support layers, then generate the actual toolpaths.
        let mut support_layers: Vec<SupportLayer> = layer_specs
            .iter()
            .map(|s| SupportLayer::new(s.id, s.interface_id, s.height, s.print_z, -1.))
            .collect();

        generate_support_toolpaths(
            &mut support_layers,
            object.object_config,
            &self.support_params,
            &self.slicing_params,
            &raft_layers,
            &bottom_contacts,
            &top_contacts,
            &intermediate_layers,
            &interface_layers,
            &base_interface_layers,
            &mut storage,
        );

        SupportGeneratorOutput {
            support_layers,
            storage,
            layer_specs,
        }
    }

    /// `PrintObjectSupportMaterial::buildplate_covered(object)`.
    ///
    /// Collects and unions all the surfaces below the current layer, when
    /// "support on build plate only" is enabled. Upstream FIXME, preserved: this
    /// is an inherently serial prefix-sum.
    fn buildplate_covered(&self, object: &SupportObjectView<'_>) -> Vec<Polygons> {
        if !self.build_plate_only(object.object_config) {
            return Vec::new();
        }
        let n = object.layers.len();
        let mut buildplate_covered: Vec<Polygons> = vec![Polygons::new(); n];
        for layer_id in 1..n {
            let lower_layer = &object.layers[layer_id - 1];
            // Merge the new slices with the preceding slices. The safety offset is
            // applied to the newly added polygons so that they connect with the
            // polygons collected before, but not during the union, which would
            // inflate the polygons over and over.
            let mut covered = buildplate_covered[layer_id - 1].clone();
            let grown = offset(&to_polygons_ex(&lower_layer.lslices), scale_(0.01) as f32);
            polygons_append(&mut covered, &grown);
            buildplate_covered[layer_id] = union_(&covered);
        }
        buildplate_covered
    }

    /// `PrintObjectSupportMaterial::top_contact_layers(object, buildplate_covered, layer_storage)`.
    fn top_contact_layers(
        &self,
        object: &mut SupportObjectView<'_>,
        buildplate_covered: &[Polygons],
        layer_storage: &mut SupportGeneratorLayerStorage,
    ) -> Vec<SupportGeneratorLayerId> {
        // BBS: a tree support is selected, so normal supports need not be
        // generated. Note that the following steps still run when the support is
        // disabled but the raft is enabled.
        if object.object_config.enable_support()
            && object.object_config.support_type() != SupportType::NormalAuto
            && object.object_config.support_type() != SupportType::Normal
        {
            return Vec::new();
        }

        // `SupportAnnotations`: expand the blockers a bit. Custom blockers produce
        // strips spanning just the projection between the two slices; subtracting
        // them as they are may leave unwanted narrow residues that would then be
        // supported.
        let mut blockers_layers = std::mem::take(&mut object.blockers_layers);
        for blocker in blockers_layers.iter_mut() {
            if !blocker.is_empty() {
                *blocker = expand(&union_(blocker), (1000. * scaled_epsilon()) as f32);
            }
        }
        let enforcers_layers = std::mem::take(&mut object.enforcers_layers);

        // Output layers, sorted by top Z.
        // If generating a raft only (no support), only calculate the top contact
        // areas for the 0th layer. Note that `layer_id < layer->id` when
        // `raft_layers > 0`, as `layer->id` incorporates the raft layers.
        let num_layers = if self.has_support(object.object_config) {
            object.layer_count()
        } else {
            1
        };
        // For each overhang layer two supporting layers may be generated: one for
        // the overhangs extruded with a bridging flow, and one for the overhangs
        // extruded with a normal flow.
        let mut contact_out: Vec<Option<SupportGeneratorLayerId>> = vec![None; num_layers * 2];

        let layer_id_start = if self.has_raft() { 0 } else { 1 };

        // The main part of the overhang detection is parallel upstream. Here it is
        // sequential because `detect_overhangs` writes `Layer::sharp_tails` /
        // `cantilevers` on the layer it inspects; the write is per layer, so the
        // result is the same either way.
        let mut overhangs_per_layers: Vec<ExPolygons> = vec![ExPolygons::new(); num_layers];
        #[allow(clippy::needless_range_loop)] // indexed to mirror upstream's `overhangs_per_layers[layer_id]`
        for layer_id in layer_id_start..num_layers {
            let lower_layer_polygons = if layer_id == 0 {
                Polygons::new()
            } else {
                to_polygons_ex(&object.layers[layer_id - 1].lslices)
            };
            overhangs_per_layers[layer_id] = detect_overhangs(
                object,
                layer_id,
                &lower_layer_polygons,
                &enforcers_layers,
                &blockers_layers,
                buildplate_covered,
            );
        }

        // Check whether the sharp tails should be extended higher.
        let detect_first_sharp_tail_only = false;
        let extrusion_width = object_line_width(object);
        let extrusion_width_scaled = scale_(extrusion_width);
        if object.object_config.support_type().is_auto()
            && G_CONFIG_SUPPORT_SHARP_TAILS
            && !detect_first_sharp_tail_only
        {
            for layer_nr in layer_id_start..num_layers {
                if layer_nr == 0 {
                    continue;
                }
                let lower_layer_sharptails = object.layers[layer_nr - 1].sharp_tails.clone();
                let lower_layer_sharptails_height = object.layers[layer_nr - 1].sharp_tails_height.clone();
                let lower_layer_lslices = object.layers[layer_nr - 1].lslices.clone();
                let lslices = object.layers[layer_nr].lslices.clone();
                let layer_height = object.layers[layer_nr].height;
                for expoly in &lslices {
                    let mut accum_height = layer_height;
                    // Upstream writes this as `do { ... } while (0)` with `break`
                    // as an early exit; the same shape as an immediately called
                    // closure that returns the verdict.
                    let is_sharp_tail = (|accum_height: &mut f64| {
                        // 2. Something below: check whether this is above a sharp
                        // tail region.
                        //
                        // 2.1 If there is no sharp tail below, this is a common region.
                        let supported_by_lower = intersection_ex(
                            std::slice::from_ref(expoly),
                            &lower_layer_sharptails,
                            ApplySafetyOffset::No,
                        );
                        if supported_by_lower.is_empty() {
                            return false;
                        }
                        // 2.2 If a sharp tail is below, check whether it supports
                        // this region enough. (Judging by area is not reliable;
                        // failure cases include a 45 degree rotated cube, which is
                        // why the area test is `#if 0`-ed out upstream.)
                        let bbox = get_extents_expolygons(&supported_by_lower);
                        let size = bbox.size();
                        if (size.x as f64) > length_thresh_well_supported()
                            && (size.y as f64) > length_thresh_well_supported()
                        {
                            return false;
                        }
                        // 2.3 Check whether the sharp tail exceeds the max height.
                        for i in 0..lower_layer_sharptails_height.len() {
                            if lower_layer_sharptails[i].overlaps(expoly) {
                                *accum_height += lower_layer_sharptails_height[i] as f64;
                                break;
                            }
                        }
                        if *accum_height > SHARP_TAIL_MAX_SUPPORT_HEIGHT {
                            return false;
                        }
                        // 2.4 If the area grows faster than the threshold it is
                        // connected to another part, or it has a sharp slope and
                        // will be auto supported.
                        let new_overhang_expolys = diff_ex(
                            std::slice::from_ref(expoly),
                            &lower_layer_sharptails,
                            ApplySafetyOffset::No,
                        );
                        let a = get_extents_expolygons(&new_overhang_expolys).size();
                        let b = get_extents_expolygons(&lower_layer_sharptails).size();
                        let size_diff = Point::new(a.x - b.x, a.y - b.y);
                        if (size_diff.x > scaled(5.) && size_diff.y > scaled(5.))
                            || !offset_ex(&new_overhang_expolys, (-5.0 * extrusion_width_scaled) as f32)
                                .is_empty()
                        {
                            return false;
                        }
                        // 2.5 Mark the expolygon as a sharp tail.
                        true
                    })(&mut accum_height);

                    if is_sharp_tail {
                        let mut overhang = diff_ex(
                            std::slice::from_ref(expoly),
                            &lower_layer_lslices,
                            ApplySafetyOffset::No,
                        );
                        object.layers[layer_nr].sharp_tails.push(expoly.clone());
                        object.layers[layer_nr]
                            .sharp_tails_height
                            .push(accum_height as f32);

                        // Apply the "support blockers".
                        if !blockers_layers.is_empty() && !blockers_layers[layer_nr].is_empty() {
                            overhang = diff_ex(&overhang, &blockers_layers[layer_nr], ApplySafetyOffset::No);
                        }
                        overhangs_per_layers[layer_nr].extend(overhang);
                    }
                }
            }
        }

        // BBS: group the overhang clusters and remove the small ones.
        if object.object_config.support_remove_small_overhang() {
            self.remove_small_overhangs(
                object,
                layer_id_start,
                num_layers,
                scale_(extrusion_width),
                &mut overhangs_per_layers,
            );
        }

        for layer_id in layer_id_start..num_layers {
            let overhang_polygons = to_polygons_ex(&overhangs_per_layers[layer_id]);
            let lower_layer_polygons = if layer_id == 0 {
                Polygons::new()
            } else {
                to_polygons_ex(&object.layers[layer_id - 1].lslices)
            };
            let mut slices_margin = SlicesMarginCache::default();

            let (contact_polygons, enforcer_polygons, no_interface_offset, overhang_polygons) =
                detect_contacts(
                    object,
                    layer_id,
                    overhang_polygons,
                    &lower_layer_polygons,
                    &enforcers_layers,
                    buildplate_covered,
                    &mut slices_margin,
                    self.support_params.gap_xy,
                );

            // Now apply the contact areas to the layer where they need to be made.
            if contact_polygons.is_empty() && overhang_polygons.is_empty() {
                continue;
            }
            // Allocate the two empty layers.
            let (new_layer, bridging_layer) = new_contact_layer(
                object,
                layer_id,
                &self.slicing_params,
                self.support_params.support_layer_height_min,
                layer_storage,
            );
            let Some(new_layer) = new_layer else { continue };
            // Fill the non-bridging layer with polygons.
            fill_contact_layer(
                new_layer,
                layer_id,
                &self.slicing_params,
                object.object_config,
                &slices_margin,
                overhang_polygons,
                &contact_polygons,
                enforcer_polygons,
                &self.support_params.support_material_flow,
                no_interface_offset,
                layer_storage,
            );
            // Insert the new layer even if no interface was generated: the support
            // angle may not be steep enough to require a dense interface, but a
            // sparse support is still useful for the object's stability.
            contact_out[layer_id * 2] = Some(new_layer);
            if let Some(bridging_layer) = bridging_layer {
                let (polygons, contact_polys, overhang_polys, enforcer_polys) = {
                    let l = layer_storage.get(new_layer);
                    (
                        l.polygons.clone(),
                        l.contact_polygons.clone(),
                        l.overhang_polygons.clone(),
                        l.enforcer_polygons.clone(),
                    )
                };
                let b = layer_storage.get_mut(bridging_layer);
                b.polygons = polygons;
                b.contact_polygons = contact_polys;
                b.overhang_polygons = overhang_polys;
                if enforcer_polys.is_some() {
                    b.enforcer_polygons = enforcer_polys;
                }
                contact_out[layer_id * 2 + 1] = Some(bridging_layer);
            }
        }

        // Compress `contact_out`, removing the null items.
        let mut contact_out: Vec<SupportGeneratorLayerId> = contact_out.into_iter().flatten().collect();

        // Merge close contact layers conservatively: if two layers are closer than
        // the minimum allowed print layer height, the top contact layer is merged
        // into the bottom contact layer.
        merge_contact_layers(
            &self.slicing_params,
            self.support_params.support_layer_height_min,
            &mut contact_out,
            layer_storage,
        );

        contact_out
    }

    /// The `support_remove_small_overhang` block of `top_contact_layers`.
    fn remove_small_overhangs(
        &self,
        object: &SupportObjectView<'_>,
        layer_id_start: usize,
        num_layers: usize,
        fw_scaled: f64,
        overhangs_per_layers: &mut [ExPolygons],
    ) {
        // Upstream keys the clusters by `ExPolygon*`; here an overhang is
        // addressed by its `(layer_id, index)` pair, which is stable because the
        // per-layer vectors are not resized during clustering.
        let mut clusters: Vec<OverhangCluster> = Vec::new();
        let mut removed_overhang: std::collections::HashSet<(usize, usize)> =
            std::collections::HashSet::new();

        #[allow(clippy::needless_range_loop)] // indexed to mirror upstream's `(layer_id, index)` cluster keys
        for layer_id in layer_id_start..num_layers {
            let cantilevers = object.layers[layer_id].cantilevers.clone();
            for idx in 0..overhangs_per_layers[layer_id].len() {
                let overhang = overhangs_per_layers[layer_id][idx].clone();
                let cluster_idx =
                    add_overhang(&mut clusters, &overhang, (layer_id, idx), layer_id, fw_scaled);
                if overlaps(std::slice::from_ref(&overhang), &cantilevers) {
                    clusters[cluster_idx].is_cantilever = true;
                }
            }
        }

        for cluster in clusters.iter_mut() {
            // 3. Check whether the small overhang is a sharp tail.
            cluster.is_sharp_tail = false;
            for layer_id in cluster.min_layer..=cluster.max_layer {
                if layer_id >= object.layers.len() {
                    break;
                }
                if overlaps(
                    &object.layers[layer_id].sharp_tails,
                    &cluster.merged_overhangs_dilated,
                ) {
                    cluster.is_sharp_tail = true;
                    break;
                }
            }

            if !cluster.is_sharp_tail && !cluster.is_cantilever {
                // 2. Check whether the overhang cluster is small.
                cluster.is_small_overhang = false;
                let erode1 = offset_ex(&cluster.merged_overhangs_dilated, -fw_scaled as f32);
                let bbox_sz = get_extents_expolygons(&erode1).size();
                if (bbox_sz.x as f64) < 2. * fw_scaled || (bbox_sz.y as f64) < 2. * fw_scaled {
                    cluster.is_small_overhang = true;
                }
            }

            // 5. Remove small overhangs.
            if cluster.is_small_overhang {
                for keys in cluster.layer_overhangs.values() {
                    for key in keys {
                        removed_overhang.insert(*key);
                    }
                }
            }
        }

        #[allow(clippy::needless_range_loop)] // the `(layer_id, idx)` pair is the cluster key
        for layer_id in layer_id_start..num_layers {
            for idx in 0..overhangs_per_layers[layer_id].len() {
                if removed_overhang.contains(&(layer_id, idx)) {
                    overhangs_per_layers[layer_id][idx].contour.points.clear();
                    overhangs_per_layers[layer_id][idx].holes.clear();
                }
            }
        }
    }

    /// `PrintObjectSupportMaterial::bottom_contact_layers_and_layer_support_areas(...)`.
    fn bottom_contact_layers_and_layer_support_areas(
        &self,
        object: &SupportObjectView<'_>,
        top_contacts: &[SupportGeneratorLayerId],
        buildplate_covered: &mut [Polygons],
        layer_storage: &mut SupportGeneratorLayerStorage,
        layer_support_areas: &mut Vec<Polygons>,
    ) -> Vec<SupportGeneratorLayerId> {
        if top_contacts.is_empty() {
            return Vec::new();
        }

        // Upstream FIXME, preserved (and left disabled): a higher
        // `expansion_to_slice` here, `support_material_flow.scaled_spacing() / 2 + 25`.
        let grid_params =
            SupportGridParams::new(object.object_config, &self.support_params.support_material_flow);
        let buildplate_only = !buildplate_covered.is_empty();

        // Allocate empty surface areas, one per object layer.
        *layer_support_areas = vec![Polygons::new(); object.total_layer_count()];

        let mut bottom_contacts: Vec<SupportGeneratorLayerId> = Vec::new();

        // Sum of the unsupported contact areas above the current layer's print_z.
        let mut overhangs_projection: Polygons = Polygons::new();
        // Sum of the unsupported enforcer contact areas above the current layer's
        // print_z. Only used when "supports on build plate only" is enabled
        // together with both automatic support and support enforcers.
        let mut enforcers_projection: Polygons = Polygons::new();
        // Last top contact layer visited when collecting the projections.
        let mut contact_idx = top_contacts.len() as i64 - 1;

        let total = object.total_layer_count() as i64;
        for layer_id in (0..(total - 1).max(0)).rev() {
            let layer_id = layer_id as usize;
            if layer_id >= object.layers.len() {
                continue;
            }
            let layer_print_z = object.layers[layer_id].print_z;
            // Collect the projections of all the contact areas above or at the
            // same level as this top surface.
            while contact_idx >= 0
                && layer_storage.get(top_contacts[contact_idx as usize]).print_z > layer_print_z - EPSILON
            {
                let id = top_contacts[contact_idx as usize];
                let mut polygons_new = Polygons::new();
                let mut enforcers_new = Polygons::new();
                // Consume the contact polygons: they are already expanded into a
                // grid form and they are a tiny bit smaller than the grid cells.
                {
                    let top_contact = layer_storage.get_mut(id);
                    if let Some(cp) = top_contact.contact_polygons.take() {
                        polygons_append(&mut polygons_new, &cp);
                    }
                    if let Some(ep) = top_contact.enforcer_polygons.take() {
                        polygons_append(&mut enforcers_new, &ep);
                    }
                }
                // These are the overhang surfaces: they touch the object and are
                // not expanded away from it. Use a slight positive offset to
                // overlap the touching regions.
                {
                    let top_contact = layer_storage.get(id);
                    if let Some(op) = top_contact.overhang_polygons.as_ref() {
                        polygons_append(&mut polygons_new, &expand(op, scaled_epsilon() as f32));
                    }
                }
                polygons_append(&mut overhangs_projection, &union_(&polygons_new));
                polygons_append(&mut enforcers_projection, &enforcers_new);
                contact_idx -= 1;
            }
            if overhangs_projection.is_empty() && enforcers_projection.is_empty() {
                continue;
            }

            let overhangs_projection_raw = union_(&std::mem::take(&mut overhangs_projection));
            let enforcers_projection_raw = union_(&std::mem::take(&mut enforcers_projection));

            let overhangs_for_bottom_contacts = if buildplate_only {
                &enforcers_projection_raw
            } else {
                &overhangs_projection_raw
            };
            if !overhangs_for_bottom_contacts.is_empty() {
                // Find the bottom contact layers above the top surfaces of this layer.
                if let Some(layer_new) = detect_bottom_contacts(
                    &self.slicing_params,
                    &self.support_params,
                    object,
                    layer_id,
                    top_contacts,
                    contact_idx.max(0) as usize,
                    layer_storage,
                    layer_support_areas,
                    overhangs_for_bottom_contacts,
                ) {
                    bottom_contacts.push(layer_new);
                }
            }

            let layer_buildplate_covered = if buildplate_covered.is_empty() {
                None
            } else {
                Some(std::mem::take(&mut buildplate_covered[layer_id]))
            };
            // Upstream FIXME, preserved (and left disabled): filter the propagated
            // support columns to two extrusions, overlapping by at most 20%.
            let (layer_support_area, projection) = project_support_to_grid(
                &object.layers[layer_id],
                &grid_params,
                &overhangs_projection_raw,
                layer_buildplate_covered,
            );
            layer_support_areas[layer_id] = layer_support_area;
            overhangs_projection = projection;

            let mut layer_support_area_enforcers = Polygons::new();
            if !enforcers_projection_raw.is_empty() {
                // Project the enforcer polygons downwards, don't trim them with the
                // "buildplate only" polygons.
                let (a, p) = project_support_to_grid(
                    &object.layers[layer_id],
                    &grid_params,
                    &enforcers_projection_raw,
                    None,
                );
                layer_support_area_enforcers = a;
                enforcers_projection = p;
            }

            if !layer_support_area_enforcers.is_empty() {
                if layer_support_areas[layer_id].is_empty() {
                    layer_support_areas[layer_id] = layer_support_area_enforcers;
                } else {
                    let mut joined = std::mem::take(&mut layer_support_areas[layer_id]);
                    joined.extend(layer_support_area_enforcers);
                    layer_support_areas[layer_id] = union_(&joined);
                }
            }
        }

        bottom_contacts.reverse();
        self.trim_support_layers_by_object(
            object,
            &bottom_contacts,
            self.slicing_params.gap_support_object,
            self.slicing_params.gap_object_support,
            self.support_params.gap_xy,
            layer_storage,
        );
        bottom_contacts
    }

    /// `PrintObjectSupportMaterial::trim_top_contacts_by_bottom_contacts(...)`.
    ///
    /// Trims the top contact layers with the bottom contact layers where they
    /// overlap, so there is enough vertical space for both.
    fn trim_top_contacts_by_bottom_contacts(
        &self,
        bottom_contacts: &[SupportGeneratorLayerId],
        top_contacts: &mut [SupportGeneratorLayerId],
        storage: &mut SupportGeneratorLayerStorage,
    ) {
        let mut idx_bottom_overlapping_first: i64 = -2;
        // Count downwards, the way `idx_lower_or_equal` caches the last index to
        // avoid a repeated binary search.
        for idx_top in (0..top_contacts.len()).rev() {
            let (top_bottom_z, top_print_z) = {
                let l = storage.get(top_contacts[idx_top]);
                (l.bottom_z, l.print_z)
            };
            // Find the first bottom layer overlapping with this top layer.
            idx_bottom_overlapping_first =
                idx_lower_or_equal(bottom_contacts, idx_bottom_overlapping_first, |id| {
                    storage.get(*id).bottom_print_z() - EPSILON <= top_bottom_z
                });
            let mut idx_bottom_overlapping = idx_bottom_overlapping_first;
            while idx_bottom_overlapping >= 0 {
                let bottom = bottom_contacts[idx_bottom_overlapping as usize];
                let (bottom_print_z, bottom_polygons) = {
                    let l = storage.get(bottom);
                    (l.print_z, l.polygons.clone())
                };
                debug_assert!(storage.get(bottom).bottom_print_z() - EPSILON <= top_bottom_z);
                if top_print_z < bottom_print_z + EPSILON {
                    // The layers overlap: trim the top layer with the bottom layer.
                    let trimmed = dif(&storage.get(top_contacts[idx_top]).polygons, &bottom_polygons);
                    storage.get_mut(top_contacts[idx_top]).polygons = trimmed;
                } else {
                    break;
                }
                idx_bottom_overlapping -= 1;
            }
        }
    }

    /// `PrintObjectSupportMaterial::raft_and_intermediate_support_layers(...)`.
    fn raft_and_intermediate_support_layers(
        &self,
        object: &SupportObjectView<'_>,
        bottom_contacts: &[SupportGeneratorLayerId],
        top_contacts: &[SupportGeneratorLayerId],
        layer_storage: &mut SupportGeneratorLayerStorage,
    ) -> Vec<SupportGeneratorLayerId> {
        let mut intermediate_layers: Vec<SupportGeneratorLayerId> = Vec::new();

        // Collect and sort the extremes (bottoms of the top contacts and tops of
        // the bottom contacts).
        let mut extremes: Vec<SupportGeneratorLayerId> =
            Vec::with_capacity(top_contacts.len() + bottom_contacts.len());
        extremes.extend_from_slice(top_contacts);
        extremes.extend_from_slice(bottom_contacts);
        if extremes.is_empty() {
            return intermediate_layers;
        }

        // `std::sort(extremes, layer_extreme_lower)` (SupportMaterial.cpp:2785):
        // if the layers are aligned, the top contact surface comes first. Two
        // top contacts, or two bottom contacts, at the same `extreme_z` tie, and
        // the loop below walks `extremes` in order and derives each intermediate
        // layer's span from consecutive entries, so the tie reaches the support
        // geometry. `msvc_sort_by` leaves the ties where the Windows build of
        // OrcaSlicer 2.3.2 leaves them.
        crate::algorithm::msvc_sort::msvc_sort_by(&mut extremes, |a, b| {
            let l1 = layer_storage.get(*a);
            let l2 = layer_storage.get(*b);
            let z1 = l1.extreme_z();
            let z2 = l2.extreme_z();
            z1 < z2
                || (z1 == z2
                    && l1.layer_type == SupportGeneratorLayerType::TopContact
                    && l2.layer_type == SupportGeneratorLayerType::BottomContact)
        });

        let synchronize = self.synchronize_layers(object.print_config);

        // Generate the intermediate layers. The first one is the same as the 1st
        // layer if there is no raft, or its bottom is aligned with the bottom of
        // the raft contact layer. Intermediate layers are always printed with a
        // normal extrusion flow (non-bridging).
        let mut idx_layer_object = 0usize;
        let mut idx_extreme_first = 0usize;
        if (layer_storage.get(extremes[0]).extreme_z() - self.slicing_params.raft_interface_top_z).abs()
            < EPSILON
        {
            // This is a raft contact layer, its height was decided in
            // `top_contact_layers()`. Ignore it here.
            debug_assert_eq!(
                layer_storage.get(extremes[0]).layer_type,
                SupportGeneratorLayerType::TopContact
            );
            idx_extreme_first = 1;
        }
        for idx_extreme in idx_extreme_first..extremes.len() {
            let extr2 = extremes[idx_extreme];
            let mut extr2z = layer_storage.get(extr2).extreme_z();
            if (extr2z - self.slicing_params.first_print_layer_height).abs() < EPSILON {
                // This is the bottom of a synchronized (or soluble) top contact
                // layer; its height was decided in `top_contact_layers()`.
                if intermediate_layers.is_empty()
                    || layer_storage
                        .get(*intermediate_layers.last().expect("non-empty"))
                        .print_z
                        < self.slicing_params.first_print_layer_height
                {
                    let id = layer_storage.allocate(SupportGeneratorLayerType::Intermediate);
                    let l = layer_storage.get_mut(id);
                    l.bottom_z = 0.;
                    l.print_z = self.slicing_params.first_print_layer_height;
                    l.height = self.slicing_params.first_print_layer_height;
                    intermediate_layers.push(id);
                }
                continue;
            }
            let extr1 = if idx_extreme == idx_extreme_first {
                None
            } else {
                Some(extremes[idx_extreme - 1])
            };
            // Fuse a support layer firmly to the raft top interface (not to the
            // raft contacts).
            let mut extr1z = match extr1 {
                None => self.slicing_params.raft_interface_top_z,
                Some(id) => layer_storage.get(id).extreme_z(),
            };
            if extr1z.abs() < EPSILON {
                // This layer interval starts with the 1st layer. Print the 1st
                // layer using the prescribed 1st layer thickness.
                let id = layer_storage.allocate(SupportGeneratorLayerType::Intermediate);
                extr1z = self.slicing_params.first_print_layer_height;
                let l = layer_storage.get_mut(id);
                l.bottom_z = 0.;
                l.print_z = extr1z;
                l.height = extr1z;
                intermediate_layers.push(id);
                // Continue printing the other layers up to extr2z.
            }
            let mut dist = extr2z - extr1z;
            debug_assert!(dist >= 0.);
            if dist == 0. {
                continue;
            }
            if synchronize {
                // Emit support layers synchronized with the object layers. Find
                // the first object layer whose print_z is in this support Z range.
                while idx_layer_object < object.layers.len()
                    && object.layers[idx_layer_object].print_z < extr1z + EPSILON
                {
                    idx_layer_object += 1;
                }
                if idx_layer_object == 0 && extr1z == self.slicing_params.raft_interface_top_z {
                    // Insert one base support layer below the object.
                    let id = layer_storage.allocate(SupportGeneratorLayerType::Intermediate);
                    let l = layer_storage.get_mut(id);
                    l.print_z = self.slicing_params.object_print_z_min;
                    l.bottom_z = self.slicing_params.raft_interface_top_z;
                    l.height = l.print_z - l.bottom_z;
                    intermediate_layers.push(id);
                }
                // Emit all the intermediate support layers synchronized with the
                // object layers up to extr2z.
                while idx_layer_object < object.layers.len()
                    && object.layers[idx_layer_object].print_z < extr2z + EPSILON
                {
                    let id = layer_storage.allocate(SupportGeneratorLayerType::Intermediate);
                    let print_z = object.layers[idx_layer_object].print_z;
                    let height = object.layers[idx_layer_object].height;
                    let bottom_z = if idx_layer_object > 0 {
                        object.layers[idx_layer_object - 1].print_z
                    } else {
                        print_z - height
                    };
                    let l = layer_storage.get_mut(id);
                    l.print_z = print_z;
                    l.height = height;
                    l.bottom_z = bottom_z;
                    intermediate_layers.push(id);
                    idx_layer_object += 1;
                }
            } else {
                // Insert intermediate layers.
                let mut n_layers_extra = (dist / self.slicing_params.max_suport_layer_height).ceil() as usize;
                debug_assert!(n_layers_extra > 0);
                let mut step = dist / n_layers_extra as CoordF;
                if let Some(e1) = extr1 {
                    let (e1_type, e1_print_z, e1_bottom_z, e1_height) = {
                        let l = layer_storage.get(e1);
                        (l.layer_type, l.print_z, l.bottom_z, l.height)
                    };
                    if e1_type == SupportGeneratorLayerType::TopContact
                        && e1_print_z + self.support_params.support_layer_height_min > e1_bottom_z + step
                    {
                        // The bottom extreme is the bottom of a top surface.
                        // Ensure that the gap between the 1st intermediate layer's
                        // print_z and `extr1->print_z` is not too small.
                        let id = layer_storage.allocate(SupportGeneratorLayerType::Intermediate);
                        extr1z = e1_print_z;
                        {
                            let l = layer_storage.get_mut(id);
                            l.bottom_z = e1_bottom_z;
                            l.print_z = e1_print_z;
                            l.height = e1_height;
                        }
                        intermediate_layers.push(id);
                        dist = extr2z - extr1z;
                        n_layers_extra = (dist / self.slicing_params.max_suport_layer_height).ceil() as usize;
                        if n_layers_extra == 0 {
                            continue;
                        }
                        // Continue printing the other layers up to extr2z.
                        step = dist / n_layers_extra as CoordF;
                    }
                }
                if !self.slicing_params.soluble_interface
                    && layer_storage.get(extr2).layer_type == SupportGeneratorLayerType::TopContact
                {
                    // This is a top interface layer which has no height assigned
                    // yet. Do it now.
                    let l = layer_storage.get_mut(extr2);
                    l.height = step;
                    l.bottom_z = l.print_z - step;
                    extr2z = l.bottom_z;
                    if n_layers_extra == 0 {
                        continue;
                    }
                    n_layers_extra -= 1;
                    if n_layers_extra == 0 {
                        continue;
                    }
                }
                let extr2z_large_steps = extr2z;
                // Take the largest allowed step in Z until `extr2z_large_steps`.
                for i in 0..n_layers_extra {
                    let prev_print_z = intermediate_layers
                        .last()
                        .map(|id| layer_storage.get(*id).print_z)
                        .unwrap_or(extr1z);
                    let id = layer_storage.allocate(SupportGeneratorLayerType::Intermediate);
                    let l = layer_storage.get_mut(id);
                    if i + 1 == n_layers_extra {
                        // Last intermediate layer: align it with
                        // `extr2z_large_steps` exactly.
                        l.bottom_z = if i == 0 { extr1z } else { prev_print_z };
                        l.print_z = extr2z_large_steps;
                        l.height = l.print_z - l.bottom_z;
                    } else {
                        l.height = step;
                        l.bottom_z = extr1z + i as CoordF * step;
                        l.print_z = l.bottom_z + step;
                    }
                    intermediate_layers.push(id);
                }
            }
        }

        intermediate_layers
    }

    /// `PrintObjectSupportMaterial::generate_base_layers(...)`.
    ///
    /// Fills in the intermediate layers with polygons and trims them by the object.
    fn generate_base_layers(
        &self,
        object: &SupportObjectView<'_>,
        bottom_contacts: &[SupportGeneratorLayerId],
        top_contacts: &[SupportGeneratorLayerId],
        intermediate_layers: &mut [SupportGeneratorLayerId],
        layer_support_areas: &[Polygons],
        storage: &mut SupportGeneratorLayerStorage,
    ) {
        if top_contacts.is_empty() {
            // No top contacts -> no intermediate layers will be produced.
            return;
        }

        // `-2` means not initialized yet, `-1` means initialized, decremented to 0
        // and then to -1.
        let mut idx_top_contact_above: i64 = -2;
        let mut idx_bottom_contact_overlapping: i64 = -2;
        let mut idx_object_layer_above: i64 = -2;
        // Counting down, the way `idx_lower_or_equal` caches indices to avoid a
        // repeated binary search over the complete sequence.
        for idx_intermediate in (0..intermediate_layers.len()).rev() {
            let inter_id = intermediate_layers[idx_intermediate];
            let (inter_print_z, inter_bottom_z, inter_bottom_print_z) = {
                let l = storage.get(inter_id);
                (l.print_z, l.bottom_z, l.bottom_print_z())
            };

            // New polygons for this intermediate layer.
            let mut polygons_new: Polygons;
            // Polygons to trim `polygons_new`.
            let mut polygons_trimming: Polygons = Polygons::new();

            // Use the precomputed `layer_support_areas`. "above" means above since
            // the last iteration, not above after this call.
            idx_object_layer_above =
                idx_lower_or_equal(object.layers, idx_object_layer_above, |layer: &Layer| {
                    layer.print_z <= inter_print_z + EPSILON
                });

            // Trim the base layer with any overlapping top layer. The cases:
            // 1) top.bottom_z >= base.top_z -> no overlap.
            // 2) base.bottom_z >= top.print_z -> no overlap.
            // 3) base.print_z > top.print_z && base.bottom_z >= top.bottom_z ->
            //    overlap, solved in generate_toolpaths() by reducing the base layer
            //    height where it overlaps the top layer. No trimming here.
            // 4) base.print_z > top.bottom_z && base.bottom_z < top.bottom_z ->
            //    base overlaps with top.bottom_z. This must not happen.
            // 5) base.print_z <= top.print_z && base.bottom_z >= top.bottom_z ->
            //    base is fully inside top. Trim base by top.
            idx_top_contact_above = idx_lower_or_equal(top_contacts, idx_top_contact_above, |id| {
                storage.get(*id).bottom_z <= inter_print_z - EPSILON
            });
            let mut idx_top_contact_overlapping = idx_top_contact_above;
            while idx_top_contact_overlapping >= 0 {
                let l = storage.get(top_contacts[idx_top_contact_overlapping as usize]);
                if l.print_z < inter_bottom_z + EPSILON {
                    break;
                }
                if inter_print_z <= l.print_z + EPSILON && inter_bottom_z >= l.bottom_z - EPSILON {
                    // Base is fully inside top. Trim base by top.
                    polygons_append(&mut polygons_trimming, &l.polygons.clone());
                }
                idx_top_contact_overlapping -= 1;
            }

            if idx_object_layer_above < 0 {
                // `layer_support_areas` is synchronized with the object layers and
                // contains the projections of the contact layers above them. This
                // intermediate layer is not above any object layer, so there is no
                // information about the towers supporting contact layers
                // intersecting the first object layer. Project them now.
                polygons_new = layer_support_areas.first().cloned().unwrap_or_default();
                let first_layer_z = object.layers.first().map(|l| l.print_z).unwrap_or(0.);
                let mut i = idx_top_contact_above + 1;
                while i < top_contacts.len() as i64 {
                    let contacts = storage.get(top_contacts[i as usize]);
                    if contacts.print_z > first_layer_z + EPSILON {
                        break;
                    }
                    polygons_append(&mut polygons_new, &contacts.polygons.clone());
                    i += 1;
                }
            } else {
                polygons_new = layer_support_areas
                    .get(idx_object_layer_above as usize)
                    .cloned()
                    .unwrap_or_default();
            }

            // Trim the base layer with any overlapping bottom layer, by the same
            // case analysis as above.
            idx_bottom_contact_overlapping =
                idx_lower_or_equal(bottom_contacts, idx_bottom_contact_overlapping, |id| {
                    storage.get(*id).bottom_print_z() <= inter_print_z - EPSILON
                });
            let mut i = idx_bottom_contact_overlapping;
            while i >= 0 {
                let l = storage.get(bottom_contacts[i as usize]);
                if l.print_z < inter_bottom_print_z + EPSILON {
                    break;
                }
                if inter_print_z <= l.print_z + EPSILON && inter_bottom_z >= l.bottom_print_z() - EPSILON {
                    // Base is fully inside bottom. Trim base by bottom.
                    polygons_append(&mut polygons_trimming, &l.polygons.clone());
                }
                i -= 1;
            }

            // Trim the polygons, store them.
            let l = storage.get_mut(inter_id);
            l.polygons = if polygons_trimming.is_empty() {
                polygons_new
            } else {
                // A safety offset to merge the touching source polygons.
                diff(&polygons_new, &polygons_trimming, ApplySafetyOffset::Yes)
            };
            l.layer_type = SupportGeneratorLayerType::Base;
        }

        self.trim_support_layers_by_object(
            object,
            intermediate_layers,
            self.slicing_params.gap_support_object,
            self.slicing_params.gap_object_support,
            self.support_params.gap_xy,
            storage,
        );
    }

    /// `PrintObjectSupportMaterial::trim_support_layers_by_object(...)`.
    ///
    /// Trims the support layers by the object to leave a defined gap between the
    /// support volume and the object.
    fn trim_support_layers_by_object(
        &self,
        object: &SupportObjectView<'_>,
        support_layers: &[SupportGeneratorLayerId],
        gap_extra_above: CoordF,
        gap_extra_below: CoordF,
        gap_xy: CoordF,
        storage: &mut SupportGeneratorLayerStorage,
    ) {
        let gap_xy_scaled = scale_(gap_xy) as f32;

        // Collect the non-empty layers to be processed.
        let nonempty_layers: Vec<SupportGeneratorLayerId> = support_layers
            .iter()
            .copied()
            .filter(|id| {
                let l = storage.get(*id);
                !l.polygons.is_empty() && l.print_z >= self.slicing_params.raft_contact_top_z + EPSILON
            })
            .collect();

        let mut idx_object_layer_overlapping = usize::MAX;
        for support_layer_id in nonempty_layers {
            let (support_print_z, support_bottom_z, support_bottom_print_z) = {
                let l = storage.get(support_layer_id);
                (l.print_z, l.bottom_z, l.bottom_print_z())
            };
            // Find the overlapping object layers, including the extra above /
            // below gap.
            let z_threshold = support_bottom_print_z - gap_extra_below + EPSILON;
            idx_object_layer_overlapping =
                idx_higher_or_equal(object.layers, idx_object_layer_overlapping, |layer: &Layer| {
                    layer.print_z >= z_threshold
                });

            // `is_layers_overlap`.
            let is_layers_overlap = |object_layer: &Layer, bridging_height: CoordF| -> bool {
                if (support_print_z - object_layer.print_z).abs() < EPSILON {
                    return true;
                }
                let object_lh = if bridging_height > EPSILON {
                    bridging_height
                } else {
                    object_layer.height
                };
                if support_print_z < object_layer.print_z
                    && support_print_z > object_layer.print_z - object_lh
                {
                    return true;
                }
                if support_print_z > object_layer.print_z && support_bottom_z < object_layer.print_z - EPSILON
                {
                    return true;
                }
                false
            };

            let mut polygons_trimming: Polygons = Polygons::new();
            let mut i = idx_object_layer_overlapping;
            while i < object.layers.len() {
                let object_layer = &object.layers[i];
                if object_layer.bottom_z() > support_print_z + gap_extra_above - EPSILON {
                    break;
                }
                let is_overlap = is_layers_overlap(object_layer, 0.);
                for expoly in &object_layer.lslices {
                    // BBS.
                    let is_sharptail = !intersection_ex(
                        std::slice::from_ref(expoly),
                        &object_layer.sharp_tails,
                        ApplySafetyOffset::No,
                    )
                    .is_empty();
                    let trimming_offset = if is_sharptail {
                        scale_(SHARP_TAIL_XY_GAP) as f32
                    } else if is_overlap {
                        gap_xy_scaled
                    } else {
                        scale_(NO_OVERLAP_XY_GAP) as f32
                    };
                    let grown = sup_offset(&to_polygons_one(expoly), trimming_offset);
                    polygons_append(&mut polygons_trimming, &grown);
                }
                i += 1;
            }
            if !self.slicing_params.soluble_interface && object.object_config.thick_bridges() {
                // Collect all the bottom surfaces which will be extruded with a
                // bridging flow.
                while i < object.layers.len() {
                    let object_layer = &object.layers[i];
                    let mut some_region_overlaps = false;
                    for region in object_layer.regions() {
                        let print_region = object.region_of(region);
                        let bridging_height = print_region.bridging_height_avg(object.print_config);
                        if object_layer.print_z - bridging_height
                            > support_print_z + gap_extra_above - EPSILON
                        {
                            break;
                        }
                        some_region_overlaps = true;

                        let is_overlap = is_layers_overlap(object_layer, bridging_height);
                        let trimming_offset = if is_overlap {
                            gap_xy_scaled
                        } else {
                            scale_(NO_OVERLAP_XY_GAP) as f32
                        };
                        let bottom_bridges: Polygons = region
                            .fill_surfaces
                            .filter_by_type(SurfaceType::BottomBridge)
                            .iter()
                            .flat_map(|s| to_polygons_one(&s.expolygon))
                            .collect();
                        polygons_append(
                            &mut polygons_trimming,
                            &sup_offset(&bottom_bridges, trimming_offset),
                        );
                        if print_region.config().detect_overhang_wall() {
                            // Add the bridging perimeters.
                            internal::collect_bridging_perimeter_areas(
                                &region.perimeters,
                                gap_xy_scaled,
                                &mut polygons_trimming,
                            );
                        }
                    }
                    if !some_region_overlaps {
                        break;
                    }
                    i += 1;
                }
            }

            // `layer->slices` contains the full shape of the layer including the
            // perimeter's width, and the support contains the full shape of the
            // support material including the width of its foremost extrusion, so a
            // gap equal to a full extrusion width is left.
            let trimmed = dif(&storage.get(support_layer_id).polygons, &polygons_trimming);
            storage.get_mut(support_layer_id).polygons = trimmed;
        }
    }
}

/// `m_object_config->line_width.get_abs_value(nozzle_diameter.get_at(support_interface_filament - 1))`.
fn object_line_width(object: &SupportObjectView<'_>) -> f64 {
    let nozzle = nozzle_diameter_at(
        object.print_config,
        (object.object_config.support_interface_filament() - 1) as usize,
    );
    object.object_config.line_width().get_abs_value(nozzle)
}

// ---------------------------------------------------------------------------
// SlicesMarginCache
// ---------------------------------------------------------------------------

/// `struct SlicesMarginCache`.
#[derive(Debug, Clone)]
pub struct SlicesMarginCache {
    pub offset: f32,
    /// Trimming polygons, possibly including the "build plate only" mask.
    pub polygons: Polygons,
    /// Trimming polygons without the "build plate only" mask. If empty, use
    /// [`SlicesMarginCache::polygons`].
    pub all_polygons: Polygons,
}

impl Default for SlicesMarginCache {
    fn default() -> Self {
        Self {
            offset: -1.,
            polygons: Polygons::new(),
            all_polygons: Polygons::new(),
        }
    }
}

// ---------------------------------------------------------------------------
// detect_overhangs
// ---------------------------------------------------------------------------

/// `detect_overhangs(layer, layer_id, lower_layer_polygons, print_config, object_config, annotations, gap_xy)`.
///
/// Returns the snug overhang areas of this layer, and fills in the layer's
/// `sharp_tails` / `sharp_tails_height` / `cantilevers` scratch fields.
fn detect_overhangs(
    object: &mut SupportObjectView<'_>,
    layer_id: usize,
    lower_layer_polygons: &Polygons,
    _enforcers_layers: &[Polygons],
    blockers_layers: &[Polygons],
    buildplate_covered: &[Polygons],
) -> ExPolygons {
    let print_config = object.print_config;
    let object_config = object.object_config;

    // Snug overhang polygons.
    let mut overhang_polygons: Polygons = Polygons::new();

    let auto_normal_support = object_config.support_type() == SupportType::NormalAuto;
    let buildplate_only = !buildplate_covered.is_empty();
    // If the user specified a custom angle threshold, convert it to radians. Zero
    // means automatic overhang detection; `+1` makes the threshold inclusive.
    let mut thresh_angle = if object_config.support_threshold_angle() > 0 {
        object_config.support_threshold_angle() as f64 + 1.
    } else {
        0.
    };
    // BBS: should be smaller than 90.
    thresh_angle = thresh_angle.min(89.);
    let threshold_rad = thresh_angle.to_radians();
    let xy_expansion = scale_(object_config.support_expansion());
    let mut lower_layer_offset: f32 = 0.;

    if layer_id == 0 {
        // Don't fill in the holes. The user may apply a higher `raft_expansion`
        // for a better 1st layer adhesion.
        let lslices = object.layers[0].lslices.clone();
        overhang_polygons = to_polygons_ex(&lslices);
        let height = object.layers[0].height;
        for slice in &lslices {
            let bbox_size = crate::expolygon::get_extents(slice).size();
            if G_CONFIG_SUPPORT_SHARP_TAILS
                && !((bbox_size.x as f64) > length_thresh_well_supported()
                    && (bbox_size.y as f64) > length_thresh_well_supported())
            {
                object.layers[0].sharp_tails.push(slice.clone());
                object.layers[0].sharp_tails_height.push(height as f32);
            }
        }
    } else if !object.layers[layer_id].regions().is_empty() {
        // Generate the overhang / contact polygons for non-raft layers.
        let lower_layer_height = object.layers[layer_id - 1].height;
        let lower_layer_lslices = object.layers[layer_id - 1].lslices.clone();
        let layer_height = object.layers[layer_id].height;
        let n_regions = object.layers[layer_id].regions().len();

        // The lower layer's `lslices` cannot be used directly, or some very sharp
        // tails would be missed. Filter out the areas whose diameter is smaller
        // than the extrusion width; do NOT use `offset2()` for this purpose.
        //
        // Upstream FIXME, preserved: with multiple regions of differing extrusion
        // width the following may not be right.
        let fw0 = {
            let ctx = object.layers[layer_id].context(print_config, object_config);
            let region0 = &object.layers[layer_id].regions()[0];
            object
                .regions
                .get(region0.print_object_region_id())
                .and_then(|r| region0.flow(r, &ctx, FlowRole::ExternalPerimeter).ok())
                .map(|f| f.scaled_width() as f32)
                .unwrap_or(0.)
        };
        let lower_layer_expolys: ExPolygons = lower_layer_lslices
            .iter()
            .filter(|ex| !offset_ex(*ex, -fw0 / 2.).is_empty())
            .cloned()
            .collect();

        let mut sharp_tails_new: ExPolygons = ExPolygons::new();
        let mut sharp_tails_heights_new: Vec<f32> = Vec::new();

        for region_idx in 0..n_regions {
            // Extrusion width accounts for the roundings of the extrudates; it is
            // the maximum width of the extrudate.
            let (fw, layerm_polygons, raw_slices) = {
                let ctx = object.layers[layer_id].context(print_config, object_config);
                let layerm = &object.layers[layer_id].regions()[region_idx];
                let region = &object.regions[layerm.print_object_region_id()];
                let fw = layerm
                    .flow(region, &ctx, FlowRole::ExternalPerimeter)
                    .map(|f| f.scaled_width() as f32)
                    .unwrap_or(0.);
                (
                    fw,
                    crate::surface::to_polygons_surfaces(&layerm.slices.surfaces),
                    layerm.raw_slices.clone(),
                )
            };
            lower_layer_offset = if layer_id < object_config.enforce_support_layers().max(0) as usize {
                // Enforce a full possible support, ignore the overhang angle.
                0.
            } else if threshold_rad > 0. {
                // Overhang defined by an angle.
                scale_(lower_layer_height / threshold_rad.tan()) as f32
            } else {
                // Overhang defined by overlap.
                fw - scale_(
                    object_config
                        .support_threshold_overlap()
                        .get_abs_value(unscale_(fw as f64)),
                ) as f32
            };
            // Overhang polygons for this layer and region.
            let mut diff_polygons: Polygons;
            if lower_layer_offset == 0. {
                // Support everything.
                diff_polygons = dif(&layerm_polygons, lower_layer_polygons);
                if buildplate_only {
                    // Don't support overhangs above the top surfaces. This is done
                    // before the contact surface is calculated by growing the
                    // overhang region.
                    diff_polygons = dif(&diff_polygons, &buildplate_covered[layer_id]);
                }
            } else if auto_normal_support {
                // Get the regions needing support, collapse very tiny spots.
                //
                // Upstream FIXME, preserved: cache the lower layer offset if this
                // layer has multiple regions.
                diff_polygons = dif(
                    &layerm_polygons,
                    &sup_expand(lower_layer_polygons, lower_layer_offset),
                );
                if buildplate_only && !buildplate_covered[layer_id].is_empty() {
                    diff_polygons = dif(&diff_polygons, &buildplate_covered[layer_id]);
                }
                if !diff_polygons.is_empty() {
                    // Offset the support regions back to a full overhang, restrict
                    // them to the full overhang. This increases the size of the
                    // supporting columns below, as they are calculated by
                    // propagating these contact surfaces downwards.
                    diff_polygons = dif(
                        &isect(&sup_expand(&diff_polygons, lower_layer_offset), &layerm_polygons),
                        lower_layer_polygons,
                    );
                }
                // Upstream FIXME, preserved: add user defined filtering here based
                // on a minimal area or a minimum radius.

                // BBS sharp tail detection.
                if G_CONFIG_SUPPORT_SHARP_TAILS {
                    for expoly in &raw_slices {
                        if offset_ex(expoly, -0.5 * fw).is_empty() {
                            continue;
                        }
                        let accum_height = layer_height;
                        // 1. Nothing below: check whether this is a sharp tail
                        // region. Use `lower_layer_expolys` without any offset,
                        // otherwise sharp tails near the main body are missed.
                        let mut is_sharp_tail = false;
                        if !overlaps(&offset_ex(expoly, 0.5 * fw), &lower_layer_expolys) {
                            is_sharp_tail = expoly.area() < area_thresh_well_supported()
                                && !offset_ex(expoly, -0.1 * fw).is_empty();
                        }
                        if is_sharp_tail {
                            let overhang = diff_ex(
                                std::slice::from_ref(expoly),
                                &lower_layer_expolys,
                                ApplySafetyOffset::No,
                            );
                            sharp_tails_new.push(expoly.clone());
                            sharp_tails_heights_new.push(accum_height as f32);
                            let overhang = offset_ex(&overhang, 0.05 * fw);
                            polygons_append(&mut diff_polygons, &to_polygons_ex(&overhang));
                        }
                    }
                }
            } else {
                diff_polygons = Polygons::new();
            }

            if diff_polygons.is_empty() {
                continue;
            }

            // Apply the "support blockers".
            if !blockers_layers.is_empty() && !blockers_layers[layer_id].is_empty() {
                let blocker = &blockers_layers[layer_id];
                diff_polygons = dif(&diff_polygons, blocker);
                let st = std::mem::take(&mut sharp_tails_new);
                sharp_tails_new = diff_ex(&st, blocker, ApplySafetyOffset::No);
                let st_existing = std::mem::take(&mut object.layers[layer_id].sharp_tails);
                object.layers[layer_id].sharp_tails = diff_ex(&st_existing, blocker, ApplySafetyOffset::No);
            }

            if object_config.bridge_no_support() {
                // Upstream FIXME, preserved: expensive, potentially not precise
                // enough; it misses gap fill extrusions, which bridge.
                let ctx = object.layers[layer_id].context(print_config, object_config);
                // Two immutable borrows of separate layers are needed; clone the
                // lower layer's shell rather than aliasing `object.layers`.
                let lower_layer = object.layers[layer_id - 1].clone();
                let layerm = object.layers[layer_id].regions()[region_idx].clone();
                let region = &object.regions[layerm.print_object_region_id()];
                internal::remove_bridges_from_contacts(
                    print_config,
                    object_config,
                    region,
                    &lower_layer,
                    lower_layer_polygons,
                    &layerm,
                    &ctx,
                    fw,
                    &mut diff_polygons,
                );
            }

            if diff_polygons.is_empty() || sup_offset(&diff_polygons, -0.1 * fw).is_empty() {
                continue;
            }

            if xy_expansion != 0. {
                diff_polygons = sup_expand(&diff_polygons, xy_expansion as f32);
            }

            polygons_append(&mut overhang_polygons, &diff_polygons);
        }

        object.layers[layer_id].sharp_tails.extend(sharp_tails_new);
        object.layers[layer_id]
            .sharp_tails_height
            .extend(sharp_tails_heights_new);
    }

    let overhang_areas = union_ex(&overhang_polygons);
    // Check for cantilevers.
    if layer_id > 0 {
        let lower_lslices = object.layers[layer_id - 1].lslices.clone();
        let fw = {
            let ctx = object.layers[layer_id].context(print_config, object_config);
            match object.layers[layer_id].regions().first() {
                Some(r0) => object
                    .regions
                    .get(r0.print_object_region_id())
                    .and_then(|r| r0.flow(r, &ctx, FlowRole::ExternalPerimeter).ok())
                    .map(|f| f.scaled_width() as f32)
                    .unwrap_or(0.),
                None => 0.,
            }
        };
        for poly in &overhang_areas {
            let cluster_boundary_ex = intersection_ex(
                std::slice::from_ref(poly),
                &to_polygons_ex(&offset_ex(
                    &lower_lslices,
                    fw.max(lower_layer_offset) + scale_(0.1) as f32,
                )),
                ApplySafetyOffset::No,
            );
            let cluster_boundary = to_polygons_ex(&cluster_boundary_ex);
            if cluster_boundary.is_empty() {
                continue;
            }
            let mut dist_max = 0.0f64;
            for pt in &poly.contour.points {
                let mut dist_pt = f64::MAX;
                for ply in &cluster_boundary {
                    dist_pt = dist_pt.min(ply.distance_to(*pt));
                }
                dist_max = dist_max.max(dist_pt);
            }
            if dist_max > scale_(3.) {
                // A cantilever: the farthest point is more than 3 mm away from the base.
                object.layers[layer_id].cantilevers.push(poly.clone());
            }
        }
    }

    overhang_areas
}

// ---------------------------------------------------------------------------
// detect_contacts
// ---------------------------------------------------------------------------

/// `detect_contacts(layer, layer_id, overhang_polygons, lower_layer_polygons, print_config, object_config, annotations, slices_margin, gap_xy)`.
///
/// Returns `(contact_polygons, enforcer_polygons, no_interface_offset,
/// overhang_polygons)`. `overhang_polygons` is returned because upstream takes it
/// by mutable reference and appends the enforcer polygons to it.
#[allow(clippy::too_many_arguments)]
fn detect_contacts(
    object: &SupportObjectView<'_>,
    layer_id: usize,
    mut overhang_polygons: Polygons,
    lower_layer_polygons: &Polygons,
    enforcers_layers: &[Polygons],
    buildplate_covered: &[Polygons],
    slices_margin: &mut SlicesMarginCache,
    gap_xy: CoordF,
) -> (Polygons, Polygons, f32, Polygons) {
    let print_config = object.print_config;
    let object_config = object.object_config;

    // Expanded for stability, trimmed by gap_xy.
    let mut contact_polygons: Polygons = Polygons::new();
    // Enforcers projected to the overhangs, trimmed.
    let mut enforcer_polygons: Polygons = Polygons::new();

    let buildplate_only = !buildplate_covered.is_empty();
    let mut no_interface_offset = 0.0f32;

    if layer_id == 0 {
        // Expand for better stability.
        contact_polygons = if object_config.raft_expansion() > 0. {
            expand(&overhang_polygons, scale_(object_config.raft_expansion()) as f32)
        } else {
            overhang_polygons.clone()
        };
        return (
            contact_polygons,
            enforcer_polygons,
            no_interface_offset,
            overhang_polygons,
        );
    }

    let layer = &object.layers[layer_id];
    if layer.regions().is_empty() {
        return (
            contact_polygons,
            enforcer_polygons,
            no_interface_offset,
            overhang_polygons,
        );
    }

    let has_enforcer = !enforcers_layers.is_empty() && !enforcers_layers[layer_id].is_empty();
    let lower_layer = &object.layers[layer_id - 1];

    let ctx = layer.context(print_config, object_config);
    no_interface_offset = layer
        .regions()
        .iter()
        .map(|layerm| {
            object
                .regions
                .get(layerm.print_object_region_id())
                .and_then(|r| layerm.flow(r, &ctx, FlowRole::ExternalPerimeter).ok())
                .map(|f| f.scaled_width() as f32)
                .unwrap_or(f32::MAX)
        })
        .fold(f32::MAX, f32::min);

    // `slices_margin_update`: cache the support trimming polygons derived from
    // the lower layer polygons, possibly merged with the "on build plate only"
    // trimming polygons.
    let slices_margin_update =
        |slices_margin: &mut SlicesMarginCache, slices_margin_offset: f32, no_interface_offset: f32| {
            if slices_margin.offset != slices_margin_offset {
                slices_margin.offset = slices_margin_offset;
                slices_margin.polygons = if slices_margin_offset == 0. {
                    lower_layer_polygons.clone()
                } else {
                    // Upstream comment, preserved: what is the purpose of
                    // `no_interface_offset`? Likely to not trim the contact layer by
                    // lower layer regions that are too thin to extrude.
                    offset2(
                        &lower_layer.lslices,
                        -no_interface_offset * 0.5,
                        slices_margin_offset + no_interface_offset * 0.5,
                        SUPPORT_SURFACES_JOIN_TYPE,
                        SUPPORT_SURFACES_MITER_LIMIT,
                    )
                };
                if buildplate_only && !buildplate_covered[layer_id].is_empty() {
                    if has_enforcer {
                        // Make a backup of the trimming polygons before enforcing
                        // "on build plate only".
                        slices_margin.all_polygons = slices_margin.polygons.clone();
                    }
                    // Trim the inflated contact surfaces by the top surfaces as well.
                    let mut joined = slices_margin.polygons.clone();
                    joined.extend(buildplate_covered[layer_id].iter().cloned());
                    slices_margin.polygons = union_(&joined);
                }
            }
        };

    // Upstream declares `lower_layer_offset` here and never assigns it, so
    // `std::min(lower_layer_offset, scale_(gap_xy))` below always picks zero.
    // Preserved: the slices margin offset is therefore always 0 in this function.
    let lower_layer_offset = 0.0f32;

    for layerm in layer.regions() {
        let layerm_polygons = crate::surface::to_polygons_surfaces(&layerm.slices.surfaces);
        // Overhang polygons for this layer and region.
        let mut diff_polygons = isect(&overhang_polygons, &layerm_polygons);
        if diff_polygons.is_empty() {
            continue;
        }
        // Define the required contact area with a max gap of half the upper
        // extrusion width and extend the area according to the configured margin.
        //
        // Upstream FIXMEs, preserved: 1) make the offset configurable, 2) make the
        // Z span configurable; one should trim with the layer span colliding with
        // the support layer, which may be lower than `lower_layer`, so the support
        // area needed may actually be bigger. For the same reason, the
        // non-bridging support area may be smaller than the bridging one.
        //
        // The `NUM_MARGIN_STEPS` loop is `#if 0`-ed out upstream in favour of a
        // plain difference.
        slices_margin_update(
            slices_margin,
            lower_layer_offset.min(scale_(gap_xy) as f32),
            no_interface_offset,
        );
        diff_polygons = dif(&diff_polygons, &slices_margin.polygons);
        polygons_append(&mut contact_polygons, &diff_polygons);
    }

    if has_enforcer {
        let enforcer_polygons_src = &enforcers_layers[layer_id];
        if !enforcer_polygons_src.is_empty() {
            // Enforce supports (as if with 90 degrees of slope) for the regions
            // covered by the enforcer meshes.
            enforcer_polygons = dif(
                &isect(&to_polygons_ex(&layer.lslices), enforcer_polygons_src),
                // Inflate just a tiny bit to avoid an intersection of the overhang
                // areas with the object.
                &sup_expand(lower_layer_polygons, 0.05 * no_interface_offset),
            );
            if !enforcer_polygons.is_empty() {
                polygons_append(&mut overhang_polygons, &enforcer_polygons);
                slices_margin_update(
                    slices_margin,
                    lower_layer_offset.min(scale_(gap_xy) as f32),
                    no_interface_offset,
                );
                let trimming = if slices_margin.all_polygons.is_empty() {
                    &slices_margin.polygons
                } else {
                    &slices_margin.all_polygons
                };
                polygons_append(&mut contact_polygons, &dif(&enforcer_polygons, trimming));
            }
        }
    }

    (
        contact_polygons,
        enforcer_polygons,
        no_interface_offset,
        overhang_polygons,
    )
}

// ---------------------------------------------------------------------------
// sync_gap_with_object_layer / new_contact_layer
// ---------------------------------------------------------------------------

/// `sync_gap_with_object_layer(layer, gap_support_object, is_top_contact)`.
///
/// Finds the object layer closest to `layer.bottom_z - gap_support_object` (top
/// contact) or to `layer.print_z + gap_object_support` (bottom contact).
/// Returns an index into `layers`.
pub fn sync_gap_with_object_layer(
    layers: &[Layer],
    layer_idx: usize,
    gap_support_object: CoordF,
    is_top_contact: bool,
) -> usize {
    let mut gap_synced = 0.0f64;
    if is_top_contact {
        let mut lower = if layer_idx > 0 { Some(layer_idx - 1) } else { None };
        let mut last_valid = lower;
        while let Some(li) = lower {
            if gap_synced >= gap_support_object {
                break;
            }
            last_valid = Some(li);
            gap_synced += layers[li].height;
            lower = if li > 0 { Some(li - 1) } else { None };
        }
        let Some(mut last_valid_idx) = last_valid else {
            return layer_idx;
        };
        // Maybe `gap_synced` is too large: find the nearest object layer (one
        // layer above may be better).
        if (gap_synced - layers[last_valid_idx].height - gap_support_object).abs()
            < (gap_synced - gap_support_object).abs()
        {
            gap_synced -= layers[last_valid_idx].height;
            if last_valid_idx + 1 < layers.len() {
                last_valid_idx += 1;
            }
        }
        let _ = gap_synced;
        // The layer just below the last valid gap layer.
        if last_valid_idx > 0 {
            last_valid_idx - 1
        } else {
            last_valid_idx
        }
    } else {
        let mut upper = if layer_idx + 1 < layers.len() {
            Some(layer_idx + 1)
        } else {
            None
        };
        let mut last_valid = upper;
        while let Some(ui) = upper {
            if gap_synced >= gap_support_object {
                break;
            }
            last_valid = Some(ui);
            gap_synced += layers[ui].height;
            upper = if ui + 1 < layers.len() { Some(ui + 1) } else { None };
        }
        let Some(mut last_valid_idx) = last_valid else {
            return layer_idx;
        };
        if (gap_synced - layers[last_valid_idx].height - gap_support_object).abs()
            < (gap_synced - gap_support_object).abs()
        {
            gap_synced -= layers[last_valid_idx].height;
            last_valid_idx = last_valid_idx.saturating_sub(1);
        }
        let _ = gap_synced;
        if gap_support_object > 0. {
            // The layer just above the last valid gap layer.
            if last_valid_idx + 1 < layers.len() {
                return last_valid_idx + 1;
            }
        }
        last_valid_idx
    }
}

/// `new_contact_layer(print_config, object_config, slicing_params, support_layer_height_min, layer, layer_storage)`.
///
/// Allocates one, possibly two, support contact layers. For "thick" overhangs one
/// layer supports the normal extrusions and the other the "thick" extrusions.
fn new_contact_layer(
    object: &SupportObjectView<'_>,
    layer_idx: usize,
    slicing_params: &SlicingParameters,
    support_layer_height_min: CoordF,
    layer_storage: &mut SupportGeneratorLayerStorage,
) -> (Option<SupportGeneratorLayerId>, Option<SupportGeneratorLayerId>) {
    let print_config = object.print_config;
    let object_config = object.object_config;
    let layer = &object.layers[layer_idx];

    let print_z: CoordF;
    let bottom_z: CoordF;
    let mut height: CoordF;
    let mut bridging_layer: Option<SupportGeneratorLayerId> = None;
    debug_assert!(layer.id() >= slicing_params.raft_layers());
    let layer_id = layer.id() - slicing_params.raft_layers();

    if layer_id == 0 {
        // This is a raft contact layer sitting directly on the print bed.
        debug_assert!(slicing_params.has_raft());
        print_z = slicing_params.raft_contact_top_z;
        bottom_z = slicing_params.raft_interface_top_z;
        height = slicing_params.contact_raft_layer_height;
    } else if slicing_params.soluble_interface {
        // Align the contact surface height with the layer immediately below the
        // supported layer; the interface layer is synchronized with the object.
        print_z = layer.bottom_z();
        height = object.layers[layer_idx - 1].height;
        bottom_z = if layer_id == 1 {
            slicing_params.object_print_z_min
        } else {
            object.layers[layer_idx - 2].print_z
        };
    } else {
        // BBS: adaptive layer heights need to be considered.
        let mut pz;
        if print_config.independent_support_layer_height() {
            pz = layer.bottom_z() - slicing_params.gap_support_object;
            height = 0.;
        } else {
            let synced =
                sync_gap_with_object_layer(object.layers, layer_idx, slicing_params.gap_support_object, true);
            pz = object.layers[synced].print_z;
            height = object.layers[synced].height;
        }
        let mut bz = pz - height;
        // Ignore this contact area if it is too low: a layer below the first layer
        // height may not stick well.
        if pz < slicing_params.first_print_layer_height - EPSILON {
            return (None, None);
        }
        let has_raft = slicing_params.raft_layers() > 1;
        let min_print_z = if has_raft {
            slicing_params.raft_contact_top_z
        } else {
            slicing_params.first_print_layer_height
        };
        if pz < min_print_z + support_layer_height_min {
            // Align the layer with the 1st layer height or the raft contact layer.
            // With an active raft, any contact layer below `raft_contact_top_z` is
            // brought up to it to extend the raft area.
            pz = min_print_z;
            bz = if has_raft {
                slicing_params.raft_interface_top_z
            } else {
                0.
            };
            height = if has_raft {
                slicing_params.contact_raft_layer_height
            } else {
                min_print_z
            };
        }
        // Otherwise the height of the top contact layer is not known yet: it is
        // printed with a normal flow and its height is set adaptively later.

        // The contact layer is printed with a normal flow, but it supports layers
        // printed with a bridging flow.
        if object_config.thick_bridges()
            && internal::has_bridging_extrusions(layer)
            && print_config.independent_support_layer_height()
        {
            let mut bridging_height = 0.0f64;
            let n = layer.regions().len();
            for region in layer.regions() {
                if let Some(r) = object.regions.get(region.print_object_region_id()) {
                    bridging_height += r.bridging_height_avg(print_config);
                }
            }
            if n > 0 {
                bridging_height /= n as CoordF;
            }
            // BBS: align the bridging height. Dead code upstream (the enclosing
            // `if` already requires `independent_support_layer_height`), preserved.
            if !print_config.independent_support_layer_height() {
                bridging_height = (bridging_height / object_config.layer_height() - EPSILON).ceil()
                    * object_config.layer_height();
            }
            let mut bridging_print_z = layer.print_z - bridging_height - slicing_params.gap_support_object;
            if bridging_print_z >= min_print_z {
                // Not below the first layer height means this layer is printable.
                if pz < min_print_z + support_layer_height_min {
                    bridging_print_z = min_print_z;
                }
                if bridging_print_z < pz - EPSILON {
                    let id = layer_storage.allocate(SupportGeneratorLayerType::TopContact);
                    let l = layer_storage.get_mut(id);
                    l.idx_object_layer_above = layer_id;
                    l.print_z = bridging_print_z;
                    if bridging_print_z == slicing_params.first_print_layer_height {
                        l.bottom_z = 0.;
                        l.height = slicing_params.first_print_layer_height;
                    } else {
                        // BBS: if `independent_support_layer_height` is not
                        // enabled the support layer height must equal the layer
                        // height (and adaptive layer height must be disabled).
                        l.height = if print_config.independent_support_layer_height() {
                            0.
                        } else {
                            object_config.layer_height()
                        };
                        // The height is not known yet.
                        l.bottom_z = bridging_print_z - l.height;
                    }
                    bridging_layer = Some(id);
                }
            }
        }
        print_z = pz;
        bottom_z = bz;
    }

    let id = layer_storage.allocate(SupportGeneratorLayerType::TopContact);
    let l = layer_storage.get_mut(id);
    l.idx_object_layer_above = layer_id;
    l.print_z = print_z;
    l.bottom_z = bottom_z;
    l.height = height;
    (Some(id), bridging_layer)
}

// ---------------------------------------------------------------------------
// fill_contact_layer
// ---------------------------------------------------------------------------

/// `fill_contact_layer(new_layer, layer_id, slicing_params, object_config, slices_margin, overhang_polygons, contact_polygons, enforcer_polygons, lower_layer_polygons, support_material_flow, no_interface_offset)`.
#[allow(clippy::too_many_arguments)]
fn fill_contact_layer(
    new_layer: SupportGeneratorLayerId,
    layer_id: usize,
    slicing_params: &SlicingParameters,
    object_config: &PrintObjectConfig,
    slices_margin: &SlicesMarginCache,
    overhang_polygons: Polygons,
    contact_polygons: &Polygons,
    enforcer_polygons: Polygons,
    support_material_flow: &Flow,
    no_interface_offset: f32,
    layer_storage: &mut SupportGeneratorLayerStorage,
) {
    let grid_params = SupportGridParams::new(object_config, support_material_flow);

    // `lower_layer_polygons_for_dense_interface` is a lazily evaluated cache
    // upstream; here it is only used inside `reduce_interfaces` branches, so it is
    // computed on demand by this closure.
    //
    // Upstream FIXME, preserved: the `no_interface_offset * 0.6f` offset is not
    // quite correct, one should derive it from an angle and therefore from the
    // layer height.
    let lower_layer_polygons_for_dense_interface = |src: &Polygons| -> Polygons {
        crate::clipper_utils::opening(
            src,
            no_interface_offset * 0.5,
            no_interface_offset * (0.6 + 0.5),
            SUPPORT_SURFACES_JOIN_TYPE,
            SUPPORT_SURFACES_MITER_LIMIT,
        )
    };

    // Stretch the support islands into a grid and trim them.
    let grid_src = SupportGridSource::new(contact_polygons, &slices_margin.polygons, &grid_params);
    let support_grid_pattern = SupportGridPattern::new(&grid_src, &grid_params);
    // 1) The contact polygons are projected down. To keep the interface and base
    // layers from growing, return a contour a tiny bit smaller than the grid cells.
    let contact = support_grid_pattern.extract_support(grid_params.expansion_to_propagate, true);
    layer_storage.get_mut(new_layer).contact_polygons = Some(contact.clone());

    // 2) Infill polygons, expanded by half the extrusion width plus a tiny extra.
    let reduce_interfaces = object_config.support_style() != SupportMaterialStyle::Snug
        && layer_id > 0
        && !slicing_params.soluble_interface;
    let mut polygons: Polygons = Polygons::new();
    if reduce_interfaces {
        // Reduce the amount of dense interfaces: do not generate dense interfaces
        // below overhangs with a 60% overhang of the extrusions.
        let lower_for_dense = lower_layer_polygons_for_dense_interface(&slices_margin.polygons);
        let mut dense_interface_polygons = dif(&overhang_polygons, &lower_for_dense);
        if !dense_interface_polygons.is_empty() {
            dense_interface_polygons = dif(
                // Regularize the contour.
                &expand(&dense_interface_polygons, no_interface_offset * 0.1),
                &slices_margin.polygons,
            );
            // Upstream FIXME, preserved: the regularization above may stretch the
            // dense interface polygons outside of the contact polygons, so some
            // dense interface areas would not get supported. Trim the excess with
            // the contact polygons (see upstream GH #4874).
            let dense_interface_polygons_trimmed = isect(&dense_interface_polygons, &contact);
            let src2 = SupportGridSource::new(
                &dense_interface_polygons_trimmed,
                &slices_margin.polygons,
                &grid_params,
            );
            let pattern2 = SupportGridPattern::new(&src2, &grid_params);
            polygons = pattern2.extract_support(grid_params.expansion_to_slice, false);
        }
    } else {
        polygons = support_grid_pattern.extract_support(grid_params.expansion_to_slice, true);
    }

    if !enforcer_polygons.is_empty() && !slices_margin.all_polygons.is_empty() && layer_id > 0 {
        // Support enforcers used together with support enforcers: they need to be
        // handled separately from the rest of the support.
        let src = SupportGridSource::new(&enforcer_polygons, &slices_margin.all_polygons, &grid_params);
        let pattern = SupportGridPattern::new(&src, &grid_params);
        let enforcer_contact = pattern.extract_support(grid_params.expansion_to_propagate, true);
        layer_storage.get_mut(new_layer).enforcer_polygons = Some(enforcer_contact.clone());
        let mut new_polygons = Polygons::new();
        let needs_union = !polygons.is_empty();
        if reduce_interfaces {
            let lower_for_dense = lower_layer_polygons_for_dense_interface(&slices_margin.polygons);
            let mut dense_interface_polygons = dif(&enforcer_polygons, &lower_for_dense);
            if !dense_interface_polygons.is_empty() {
                dense_interface_polygons = dif(
                    &expand(&dense_interface_polygons, no_interface_offset * 0.1),
                    &slices_margin.all_polygons,
                );
                let dense_interface_polygons_trimmed = isect(&dense_interface_polygons, &enforcer_contact);
                let src2 = SupportGridSource::new(
                    &dense_interface_polygons_trimmed,
                    &slices_margin.all_polygons,
                    &grid_params,
                );
                let pattern2 = SupportGridPattern::new(&src2, &grid_params);
                // Extend the polygons to extrude with the contact polygons of the
                // support enforcers.
                new_polygons = pattern2.extract_support(grid_params.expansion_to_slice, false);
            }
        } else {
            new_polygons = pattern.extract_support(grid_params.expansion_to_slice, true);
        }
        polygons.extend(new_polygons);
        if needs_union {
            polygons = union_(&polygons);
        }
    }

    // Store the overhang polygons: the path generator uses them for planning the
    // contact loops (`has_contact_loops()`). Compared to `polygons`, the overhang
    // polygons are snug.
    let l = layer_storage.get_mut(new_layer);
    l.polygons = polygons;
    l.overhang_polygons = Some(overhang_polygons);
    if !enforcer_polygons.is_empty() {
        l.enforcer_polygons = Some(enforcer_polygons);
    }
}

// ---------------------------------------------------------------------------
// merge_contact_layers
// ---------------------------------------------------------------------------

/// `merge_contact_layers(slicing_params, support_layer_height_min, layers)`.
///
/// Merges close contact layers conservatively: if two layers are closer than the
/// minimum allowed print layer height, the top contact layer is merged into the
/// bottom contact layer.
fn merge_contact_layers(
    slicing_params: &SlicingParameters,
    support_layer_height_min: CoordF,
    layers: &mut Vec<SupportGeneratorLayerId>,
    storage: &mut SupportGeneratorLayerStorage,
) {
    // Sort the layers: one layer may produce a bridging and a non-bridging contact
    // layer with different print_z (`std::sort` on `print_z`,
    // SupportMaterial.cpp:1981). Two contact layers at the *same* print_z tie,
    // and this routine merges each layer into its predecessor in list order, so
    // which of two tied layers survives the merge - and keeps its bridging flag
    // and polygons - depends on the tie order. `msvc_sort_by` leaves the ties
    // where the Windows build of OrcaSlicer 2.3.2 leaves them.
    crate::algorithm::msvc_sort::msvc_sort_by(layers, |a, b| {
        storage.get(*a).print_z < storage.get(*b).print_z
    });

    // `i` mirrors upstream's cursor; it is assigned in the block below before
    // the main loop reads it.
    let mut i;
    let mut k = 0usize;
    {
        // Find the span of layers to be printed at the first layer height.
        let mut j = 0usize;
        while j < layers.len()
            && storage.get(layers[j]).print_z
                < slicing_params.first_print_layer_height + support_layer_height_min - EPSILON
        {
            j += 1;
        }
        if j > 0 {
            // Merge the layers 0..j-1 into layers[0].
            for u in 1..j {
                let (dst, src) = storage.get_two_mut(layers[0], layers[u]);
                dst.merge(src);
            }
            // Snap the first layer to the 1st layer height.
            let dst = storage.get_mut(layers[0]);
            dst.print_z = slicing_params.first_print_layer_height;
            dst.height = slicing_params.first_print_layer_height;
            dst.bottom_z = 0.;
            k += 1;
        }
        i = j;
    }
    while i < layers.len() {
        // Find the span of layers closer than `support_layer_height_min`.
        let zmax = storage.get(layers[i]).print_z + support_layer_height_min + EPSILON;
        let mut j = i + 1;
        while j < layers.len() && storage.get(layers[j]).print_z < zmax {
            j += 1;
        }
        if i + 1 < j {
            for u in (i + 1)..j {
                let (dst, src) = storage.get_two_mut(layers[i], layers[u]);
                dst.merge(src);
            }
        }
        if k < i {
            layers[k] = layers[i];
        }
        i = j;
        k += 1;
    }
    layers.truncate(k);
}

// ---------------------------------------------------------------------------
// OverhangCluster
// ---------------------------------------------------------------------------

/// `struct OverhangCluster`.
///
/// Upstream stores `ExPolygon*`; here an overhang is addressed by its
/// `(layer_id, index)` key into the per-layer overhang vectors.
struct OverhangCluster {
    layer_overhangs: BTreeMap<usize, Vec<(usize, usize)>>,
    merged_overhangs_dilated: ExPolygons,
    min_layer: usize,
    max_layer: usize,
    offset_scaled: CoordF,
    is_cantilever: bool,
    is_sharp_tail: bool,
    is_small_overhang: bool,
}

impl OverhangCluster {
    fn new(overhang: &ExPolygon, key: (usize, usize), layer_nr: usize, offset_scaled: CoordF) -> Self {
        let mut out = Self {
            layer_overhangs: BTreeMap::new(),
            merged_overhangs_dilated: ExPolygons::new(),
            // Upstream seeds `min_layer = 1e7` and `max_layer = 0`; `insert`
            // immediately narrows both.
            min_layer: usize::MAX,
            max_layer: 0,
            offset_scaled,
            is_cantilever: false,
            is_sharp_tail: false,
            is_small_overhang: false,
        };
        out.insert(overhang, key, layer_nr);
        out
    }

    fn insert(&mut self, overhang_new: &ExPolygon, key: (usize, usize), layer_nr: usize) {
        self.layer_overhangs.entry(layer_nr).or_default().push(key);
        let overhang_dilated = if self.offset_scaled > EPSILON {
            offset_ex(overhang_new, self.offset_scaled as f32)
        } else {
            vec![overhang_new.clone()]
        };
        if !overhang_dilated.is_empty() {
            self.merged_overhangs_dilated = crate::clipper_utils::union_ex_two(
                &to_polygons_ex(&self.merged_overhangs_dilated),
                &to_polygons_ex(&overhang_dilated),
            );
        }
        self.min_layer = self.min_layer.min(layer_nr);
        self.max_layer = self.max_layer.max(layer_nr);
    }

    fn intersects(&self, overhang_new: &ExPolygon, layer_nr: usize) -> bool {
        if layer_nr < 1 {
            return false;
        }
        if layer_nr + 1 < self.min_layer || layer_nr > self.max_layer + 1 {
            return false;
        }
        let overhang_dilated = offset_ex(overhang_new, self.offset_scaled as f32);
        overlaps(&overhang_dilated, &self.merged_overhangs_dilated)
    }
}

/// `add_overhang(clusters, overhang, layer_nr, offset_scaled)`. Returns the index
/// of the cluster the overhang was added to.
fn add_overhang(
    clusters: &mut Vec<OverhangCluster>,
    overhang: &ExPolygon,
    key: (usize, usize),
    layer_nr: usize,
    offset_scaled: CoordF,
) -> usize {
    #[allow(clippy::needless_range_loop)] // the index is returned to the caller
    for i in 0..clusters.len() {
        if clusters[i].intersects(overhang, layer_nr) {
            clusters[i].insert(overhang, key, layer_nr);
            return i;
        }
    }
    clusters.push(OverhangCluster::new(overhang, key, layer_nr, offset_scaled));
    clusters.len() - 1
}

// ---------------------------------------------------------------------------
// detect_bottom_contacts / project_support_to_grid
// ---------------------------------------------------------------------------

/// `detect_bottom_contacts(slicing_params, support_params, object, layer, top_contacts, contact_idx, layer_storage, layer_support_areas, supports_projected)`.
///
/// Finds the bottom contact layers above the top surfaces of this layer.
#[allow(clippy::too_many_arguments)]
fn detect_bottom_contacts(
    slicing_params: &SlicingParameters,
    support_params: &SupportParameters,
    object: &SupportObjectView<'_>,
    layer_idx: usize,
    top_contacts: &[SupportGeneratorLayerId],
    contact_idx: usize,
    layer_storage: &mut SupportGeneratorLayerStorage,
    layer_support_areas: &mut [Polygons],
    supports_projected: &Polygons,
) -> Option<SupportGeneratorLayerId> {
    let layer = &object.layers[layer_idx];
    let top = collect_region_slices_by_type(layer, SurfaceType::Top);
    // Find whether any projection of the contact surfaces above `layer.print_z`,
    // not yet supported by any top surface above it, falls onto this top surface.
    // No safety offset: it was applied during the insertion of the polygons.
    if top.is_empty() {
        return None;
    }
    let mut touching = isect(&top, supports_projected);
    if touching.is_empty() {
        return None;
    }

    debug_assert!(layer.id() >= slicing_params.raft_layers());
    let layer_id = layer.id() - slicing_params.raft_layers();

    // Allocate a new bottom contact layer. Grow the top surfaces so that the
    // interface and support generation happen with some spacing from the object.
    let id = layer_storage.allocate(SupportGeneratorLayerType::BottomContact);
    let (mut new_height, mut new_print_z);
    if object.print_config.independent_support_layer_height() {
        let upper_idx = layer_idx + 1;
        let upper_height = object
            .layers
            .get(upper_idx)
            .map(|l| l.height)
            .unwrap_or(layer.height);
        let upper_print_z = object
            .layers
            .get(upper_idx)
            .map(|l| l.print_z)
            .unwrap_or(layer.print_z);
        // If the layer is extruded with no bridging flow, support just the normal
        // extrusions.
        new_height = if slicing_params.soluble_interface {
            // Align the interface layer with the object's layer height.
            upper_height
        } else {
            // Place a bridge flow interface layer or a normal flow interface layer
            // over the top surface.
            support_params.support_material_bottom_interface_flow.height() as CoordF
        };
        new_print_z = if slicing_params.soluble_interface {
            upper_print_z
        } else {
            layer.print_z + new_height + slicing_params.gap_object_support
        };
    } else {
        let upper =
            sync_gap_with_object_layer(object.layers, layer_idx, slicing_params.gap_object_support, false);
        new_height = object.layers[upper].height;
        new_print_z = object.layers[upper].print_z;
    }

    // Upstream FIXME, preserved: how much to inflate the bottom surface, as it is
    // extruded with a bridging flow? The line below uses a normal flow.
    let polygons = sup_expand(
        &touching,
        support_params.support_material_flow.scaled_width() as f32,
    );

    if !slicing_params.soluble_interface {
        // Walk the top surfaces, snap the top of the new bottom surface to the
        // closest top of a top surface, so that no support surface is generated
        // with a thickness lower than `support_layer_height_min`.
        let mut top_idx = contact_idx;
        while top_idx < top_contacts.len()
            && layer_storage.get(top_contacts[top_idx]).print_z
                < new_print_z + support_params.support_layer_height_min + EPSILON
        {
            let tc_print_z = layer_storage.get(top_contacts[top_idx]).print_z;
            if tc_print_z > new_print_z - support_params.support_layer_height_min - EPSILON {
                // A top layer close to the new bottom layer has been found.
                let diff = new_print_z - tc_print_z;
                if diff > 0. {
                    if new_height - diff > support_params.support_layer_height_min {
                        // The top contact layer is below this layer. Make the
                        // bridging layer thinner to align with the existing top layer.
                        new_print_z = tc_print_z;
                        new_height -= diff;
                    } else {
                        // BBS: the trimmed layer height would be smaller than
                        // `support_layer_height_min`. Walk to the next top contact
                        // layer.
                        top_idx += 1;
                        continue;
                    }
                } else {
                    // The top contact layer is above this layer. One may either
                    // make this layer thicker or thinner; making it thicker
                    // decreases the number of discrete layers at the price of
                    // extruding slightly too thick bridges.
                    new_print_z = tc_print_z;
                    new_height -= diff;
                }
                break;
            }
            top_idx += 1;
        }
    }

    {
        let l = layer_storage.get_mut(id);
        l.height = new_height;
        l.print_z = new_print_z;
        l.bottom_z = layer.print_z;
        l.idx_object_layer_below = layer_id;
        l.bridging = !slicing_params.soluble_interface && object.object_config.thick_bridges();
        l.polygons = polygons;
    }

    // Trim the already created base layers above the current layer intersecting
    // with the new bottom contacts layer.
    //
    // Upstream FIXME, preserved: this may no longer be needed, as the overlapping
    // base layers are trimmed by the bottom layers at the final stage.
    touching = expand(&touching, scaled_epsilon() as f32);
    let new_print_z = layer_storage.get(id).print_z;
    for layer_id_above in (layer_id + 1)..object.total_layer_count() {
        let Some(layer_above) = object.layers.get(layer_id_above) else {
            break;
        };
        if layer_above.print_z > new_print_z - EPSILON {
            break;
        }
        if let Some(above) = layer_support_areas.get_mut(layer_id_above) {
            if !above.is_empty() {
                *above = dif(above, &touching);
            }
        }
    }

    Some(id)
}

/// `project_support_to_grid(layer, grid_params, overhangs, layer_buildplate_covered)`.
///
/// Returns `(polygons to print, polygons to propagate downwards)`. Called twice:
/// first for the normal supports (possibly trimmed by "on build plate only"), and
/// second for the support enforcers, which are not trimmed by it.
fn project_support_to_grid(
    layer: &Layer,
    grid_params: &SupportGridParams,
    overhangs: &Polygons,
    layer_buildplate_covered: Option<Polygons>,
) -> (Polygons, Polygons) {
    // Remove the areas that touched, from the projection that continues on the
    // next, lower, top surfaces.
    let trimming = match layer_buildplate_covered {
        Some(p) => p,
        None => offset(&to_polygons_ex(&layer.lslices), scaled_epsilon() as f32),
    };
    let mut overhangs_projection = dif(overhangs, &trimming);

    remove_sticks_polygons(&mut overhangs_projection);
    remove_degenerate(&mut overhangs_projection);

    let grid_src = SupportGridSource::new(&overhangs_projection, &trimming, grid_params);
    let support_grid_pattern = SupportGridPattern::new(&grid_src, grid_params);

    // 1) Cache the slice of the support volume, expanded by 1/2 of the support
    // material flow spacing to allow the placement of a support zig-zag snake
    // along the grid lines.
    let first = support_grid_pattern.extract_support(grid_params.expansion_to_slice, true);
    // 2) The support polygons are projected down. To keep the interface and base
    // layers from growing, return a contour a tiny bit smaller than the grid cells.
    let second = support_grid_pattern.extract_support(grid_params.expansion_to_propagate, true);
    (first, second)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(x: f64, y: f64, s: f64) -> Polygon {
        Polygon::from_points(vec![
            Point::new_scale(x, y),
            Point::new_scale(x + s, y),
            Point::new_scale(x + s, y + s),
            Point::new_scale(x, y + s),
        ])
    }

    /// Upstream orders the island samples with `Point::operator<`, i.e.
    /// lexicographically by (x, y), and then binary searches them by bounding box.
    #[test]
    fn island_samples_are_sorted_lexicographically() {
        let ex = ExPolygon::from_contour(square(0., 0., 10.));
        let pts = SupportGridPattern::island_samples(std::slice::from_ref(&ex));
        assert!(!pts.is_empty());
        for w in pts.windows(2) {
            assert!(!point_lex_lt(&w[1], &w[0]), "samples must be sorted");
        }
    }

    /// The grid style stretches an island into the sparse grid and keeps it,
    /// because the island contains one of its own samples.
    #[test]
    fn extract_support_grid_keeps_an_island_with_a_sample() {
        let support = vec![square(0., 0., 10.)];
        let trimming: Polygons = Polygons::new();
        let params = SupportGridParams {
            style: SupportMaterialStyle::Grid,
            grid_resolution: 2.5,
            support_angle: 0.,
            extrusion_width: 0.4,
            support_closing_radius: 2.0,
            expansion_to_slice: 100,
            expansion_to_propagate: -3,
        };
        let src = SupportGridSource::new(&support, &trimming, &params);
        let pattern = SupportGridPattern::new(&src, &params);
        let out = pattern.extract_support(params.expansion_to_propagate, true);
        assert!(!out.is_empty(), "the island must survive the grid extraction");
    }

    /// Snug supports do not use the grid at all: they morphologically close the
    /// support polygons and smooth them outwards.
    #[test]
    fn extract_support_snug_closes_two_nearby_islands() {
        let support = vec![square(0., 0., 5.), square(5.5, 0., 5.)];
        let trimming: Polygons = Polygons::new();
        let params = SupportGridParams {
            style: SupportMaterialStyle::Snug,
            grid_resolution: 2.5,
            support_angle: 0.,
            extrusion_width: 0.4,
            support_closing_radius: 2.0,
            expansion_to_slice: 100,
            expansion_to_propagate: -3,
        };
        let src = SupportGridSource::new(&support, &trimming, &params);
        let pattern = SupportGridPattern::new(&src, &params);
        let out = pattern.extract_support(0, true);
        // A 2 mm closing radius bridges the 0.5 mm gap, so the two squares merge.
        assert_eq!(out.len(), 1);
    }

    #[test]
    fn support_grid_params_derive_the_expansions_from_the_flow() {
        let config = PrintObjectConfig::defaults();
        let flow = Flow::new_raw(0.42, 0.2, 0.375, 0.4, false);
        let p = SupportGridParams::new(&config, &flow);
        assert_eq!(p.expansion_to_propagate, -3);
        assert_eq!(p.expansion_to_slice, flow.scaled_spacing() as CoordT / 2 + 5);
        assert_eq!(p.support_closing_radius, 2.0);
    }
}
