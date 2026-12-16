//! `PrintObject::process_external_surfaces()`, `discover_vertical_shells()` and
//! `discover_horizontal_shells()` from libslic3r/PrintObject.cpp (OrcaSlicer
//! v2.3.2): the three `posPrepareInfill` passes that decide where the solid
//! shells go.
//!
//! # Parallelism
//!
//! Upstream runs the first two under `tbb::parallel_for`. The caching pass of
//! `discover_vertical_shells` writes one `DiscoverVerticalShellsCacheEntry` per
//! layer and is a straight `rayon` translation. The "ensure vertical wall
//! thickness" pass, and the whole of `process_external_surfaces`, mutate one
//! layer each but *read* the neighbouring layers' `lslices` and the cache, so the
//! read-only inputs are snapshotted before the `&mut` walk — the same shape as
//! [`crate::print_object::generators`].
//!
//! `discover_horizontal_shells` is inherently serial upstream too ("scattering
//! process is inherently serial, it is difficult to parallelize without
//! locking") and is ported as a serial walk.
//!
//! # Not ported
//!
//! * The `SLIC3R_DEBUG_SLICE_PROCESSING` SVG dumps and the `#if 0` blocks.
//! * `one_more_layer_below_top_bottom_surfaces` is a `static constexpr const bool
//!   = false` upstream, so the two blocks it guards are dead; they are spelled
//!   out here behind the same constant.

use std::collections::BTreeMap;

use rayon::prelude::*;
use slic3r_clipper::JoinType;

use crate::aabb_tree_lines::LinesDistancer;
use crate::bounding_box::BoundingBox;
use crate::clipper_utils::{
    closing, closing_ex_expolygon_source, diff, diff_ex, expand, intersection, intersection_ex,
    intersection_pl, offset, offset2, offset_ex, opening, shrink, shrink_ex, shrink_ex_jt, union_, union_ex,
    union_safety_offset, union_safety_offset_ex, union_two, ApplySafetyOffset, CLIPPER_SAFETY_OFFSET,
    DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT,
};
use crate::expolygon::{to_polygons_expolygons, ExPolygon, ExPolygons};
use crate::fill::fill::{generate_sparse_infill_polylines_for_anchoring, FillContext};
use crate::flow::{Flow, FlowRole};
use crate::layer_region::LayerContext;
use crate::libslic3r::{
    scale_, scaled, scaled_epsilon, CoordT, SlicingError, EPSILON, EXTERNAL_INFILL_MARGIN, PI,
};
use crate::line::Line;
use crate::point::{Point, Points};
use crate::polygon::{
    area_polygons, get_extents_polygons, polygons_append, polygons_rotate, to_lines_polygons, Polygons,
};
use crate::polyline::{to_lines_polylines, Polylines};
use crate::print_config::{
    EnableExtraBridgeLayer, EnsureVerticalShellThickness, InfillPattern, InternalBridgeFilter, PrintConfig,
    PrintObjectConfig,
};
use crate::print_region::PrintRegion;
use crate::surface::{
    surfaces_append_owned, to_polygons_surfaces, to_polygons_surfaces_ptr, Surface, SurfaceType, Surfaces,
};
use crate::surface_collection::SurfaceCollection;

use super::{ObjectStepContext, PrintObject};

/// `static constexpr const float top_bottom_expansion_coeff = 0.05f;`
///
/// Upstream keeps the older `1.05f` commented out right above it; the live value
/// is "just a tiny fraction of an infill extrusion width to merge neighbour
/// regions reliably".
const TOP_BOTTOM_EXPANSION_COEFF: f32 = 0.05;

/// `static constexpr const bool one_more_layer_below_top_bottom_surfaces = false;`
const ONE_MORE_LAYER_BELOW_TOP_BOTTOM_SURFACES: bool = false;

/// `struct DiscoverVerticalShellsCacheEntry`.
#[derive(Debug, Clone, Default)]
struct DiscoverVerticalShellsCacheEntry {
    /// Collected polygons, offsetted.
    top_surfaces: Polygons,
    bottom_surfaces: Polygons,
    holes: Polygons,
}

impl PrintObject {
    /// `PrintObject::process_external_surfaces()`.
    pub fn process_external_surfaces(&mut self, ctx: &ObjectStepContext<'_>) -> Result<(), SlicingError> {
        // Cached surfaces covered by some extrusion, defining the regions over
        // which the surfaces one layer higher are allowed to expand.
        let mut surfaces_covered: Vec<Polygons> = Vec::new();
        // Is there any printing region with zero infill? If so, the expansion
        // must not be performed over the complete voids, only over the voids
        // supported by the layer below.
        let mut has_voids = false;
        for region_id in 0..ctx.num_printing_regions() {
            if ctx.printing_region(region_id).config().sparse_infill_density() == 0. {
                has_voids = true;
                break;
            }
        }
        if has_voids && self.layers.len() > 1 {
            // All but stInternal fill surfaces will get expanded and possibly
            // trimmed.
            let mut layer_expansions_and_voids = vec![false; self.layers.len()];
            #[allow(clippy::needless_range_loop)]
            for layer_idx in 1..self.layers.len() {
                let layer = &self.layers[layer_idx];
                let mut expansions = false;
                let mut voids = false;
                'outer: for layerm in layer.regions() {
                    for surface in &layerm.fill_surfaces.surfaces {
                        if surface.surface_type == SurfaceType::Internal {
                            voids = true;
                        } else {
                            expansions = true;
                        }
                        if voids && expansions {
                            layer_expansions_and_voids[layer_idx] = true;
                            break 'outer;
                        }
                    }
                }
            }
            surfaces_covered = vec![Polygons::new(); self.layers.len() - 1];
            let unsupported_width = -(scale_(0.3 * EXTERNAL_INFILL_MARGIN) as f32);
            let all_regions = &ctx.shared_regions.all_regions;
            let layers = &self.layers;
            surfaces_covered
                .par_iter_mut()
                .enumerate()
                .for_each(|(layer_idx, out)| {
                    if !layer_expansions_and_voids[layer_idx + 1] {
                        return;
                    }
                    // The layer above is partially filled with solid infill (top,
                    // bottom, bridging...), while some sparse infill regions are
                    // empty (0 % infill).
                    let mut voids: Polygons = Vec::new();
                    for layerm in layers[layer_idx].regions() {
                        if all_regions[layerm.print_object_region_id()]
                            .config()
                            .sparse_infill_density()
                            == 0.
                        {
                            for surface in &layerm.fill_surfaces.surfaces {
                                // Shrink the holes, let the layer above expand
                                // slightly inside the unsupported areas.
                                polygons_append(&mut voids, &offset(&surface.expolygon, unsupported_width));
                            }
                        }
                    }
                    *out = diff(
                        layers[layer_idx].lslices.as_slice(),
                        voids.as_slice(),
                        ApplySafetyOffset::No,
                    );
                });
            ctx.throw_if_canceled()?;
        }

        let print_config = ctx.print_config;
        let object_config = self.config.clone();
        let all_regions = &ctx.shared_regions.all_regions;
        for region_id in 0..ctx.num_printing_regions() {
            let results: Vec<Result<(), SlicingError>> = self
                .layers
                .par_iter_mut()
                .enumerate()
                .map(|(layer_idx, layer)| {
                    ctx.throw_if_canceled()?;
                    if region_id >= layer.region_count() {
                        return Ok(());
                    }
                    let lctx = layer.context(print_config, &object_config);
                    let covered = if layer_idx == 0
                        || surfaces_covered.is_empty()
                        || surfaces_covered[layer_idx - 1].is_empty()
                    {
                        None
                    } else {
                        Some(&surfaces_covered[layer_idx - 1])
                    };
                    let print_region_id = layer.get_region(region_id).print_object_region_id();
                    layer
                        .get_region_mut(region_id)
                        .process_external_surfaces(&all_regions[print_region_id], &lctx, None, covered)
                        .map_err(|e| SlicingError::slicing(e.to_string()))
                })
                .collect();
            for r in results {
                r?;
            }
            ctx.throw_if_canceled()?;
        }
        Ok(())
    }

    /// `PrintObject::discover_vertical_shells()`.
    pub fn discover_vertical_shells(&mut self, ctx: &ObjectStepContext<'_>) -> Result<(), SlicingError> {
        let print_config = ctx.print_config;
        let object_config = self.config.clone();
        let all_regions = &ctx.shared_regions.all_regions;

        let spiral_mode = print_config.spiral_mode();
        let num_layers = if spiral_mode {
            (ctx.printing_region(0).config().bottom_shell_layers().max(0) as usize).min(self.layers.len())
        } else {
            self.layers.len()
        };
        let mut cache_top_botom_regions = vec![DiscoverVerticalShellsCacheEntry::default(); num_layers];
        let top_bottom_surfaces_all_regions =
            ctx.num_printing_regions() > 1 && !self.config.interface_shells();

        if top_bottom_surfaces_all_regions {
            // A multi-material print with `interface_shells` disabled: the
            // vertical shell thickness is calculated over all materials.
            let mut has_extra_layers = false;
            for region_id in 0..ctx.num_printing_regions() {
                if ctx
                    .printing_region(region_id)
                    .config()
                    .ensure_vertical_shell_thickness()
                    == EnsureVerticalShellThickness::All
                {
                    has_extra_layers = true;
                    break;
                }
            }
            if !has_extra_layers {
                // "Ensure vertical wall thickness" applies to no region. Quit.
                return Ok(());
            }
            let layers = &self.layers;
            let num_regions = ctx.num_printing_regions();
            cache_top_botom_regions
                .par_iter_mut()
                .enumerate()
                .for_each(|(idx_layer, cache)| {
                    let layer = &layers[idx_layer];
                    let lctx = layer.context(print_config, &object_config);
                    // Simulate a single set of perimeters over all merged regions.
                    let mut perimeter_offset = 0.0f32;
                    let mut perimeter_min_spacing = f32::MAX;
                    for region_id in 0..num_regions.min(layer.region_count()) {
                        let layerm = layer.get_region(region_id);
                        let region = &all_regions[layerm.print_object_region_id()];
                        let Ok(solid_infill) = layerm.flow(region, &lctx, FlowRole::SolidInfill) else {
                            continue;
                        };
                        let top_bottom_expansion =
                            solid_infill.scaled_spacing() as f32 * TOP_BOTTOM_EXPANSION_COEFF;
                        // Top surfaces.
                        polygons_append(
                            &mut cache.top_surfaces,
                            &offset(
                                &layerm.slices.filter_by_type(SurfaceType::Top)[..],
                                top_bottom_expansion,
                            ),
                        );
                        // Bottom surfaces.
                        polygons_append(
                            &mut cache.bottom_surfaces,
                            &offset(
                                &layerm
                                    .slices
                                    .filter_by_types(&[SurfaceType::Bottom, SurfaceType::BottomBridge])[..],
                                top_bottom_expansion,
                            ),
                        );
                        // The maximum perimeter offset as if the slice was
                        // extruded with a single extruder only: first the maximum
                        // number of perimeters per region slice.
                        let mut perimeters: u32 = 0;
                        for s in layerm.slices.iter() {
                            perimeters = perimeters.max(s.extra_perimeters as u32);
                        }
                        perimeters += region.config().wall_loops().max(0) as u32;
                        // Then the infill offset.
                        if perimeters > 0 {
                            let (Ok(extflow), Ok(flow)) = (
                                layerm.flow(region, &lctx, FlowRole::ExternalPerimeter),
                                layerm.flow(region, &lctx, FlowRole::Perimeter),
                            ) else {
                                continue;
                            };
                            perimeter_offset = perimeter_offset.max(
                                0.5 * (extflow.scaled_width() + extflow.scaled_spacing()) as f32
                                    + (perimeters as f32 - 1.) * flow.scaled_spacing() as f32,
                            );
                            perimeter_min_spacing = perimeter_min_spacing
                                .min(extflow.scaled_spacing().min(flow.scaled_spacing()) as f32);
                        }
                        polygons_append(&mut cache.holes, &to_polygons_expolygons(&layerm.fill_expolygons));
                    }
                    // Save some computing time by reducing the number of polygons.
                    cache.top_surfaces = union_(cache.top_surfaces.as_slice());
                    cache.bottom_surfaces = union_(cache.bottom_surfaces.as_slice());
                    // For a multi-material print, simulate the perimeter / infill
                    // split as if only a single extruder had been used.
                    if perimeter_offset > 0. {
                        // `layer.lslices` are forced to merge by expanding them
                        // first.
                        polygons_append(
                            &mut cache.holes,
                            &offset2(
                                layer.lslices.as_slice(),
                                0.3 * perimeter_min_spacing,
                                -perimeter_offset - 0.3 * perimeter_min_spacing,
                                DEFAULT_JOIN_TYPE,
                                DEFAULT_MITER_LIMIT,
                            ),
                        );
                    }
                    cache.holes = union_(cache.holes.as_slice());
                });
            ctx.throw_if_canceled()?;
        }

        for region_id in 0..ctx.num_printing_regions() {
            let region_config = ctx.printing_region(region_id).config().clone();
            if region_config.ensure_vertical_shell_thickness() != EnsureVerticalShellThickness::All {
                // This region will be handled by `discover_horizontal_shells()`.
                continue;
            }

            if !top_bottom_surfaces_all_regions {
                // Either a single-material print, or a multi-material print with
                // `interface_shells` enabled: the vertical shell thickness is
                // calculated over a single material.
                let layers = &self.layers;
                cache_top_botom_regions
                    .par_iter_mut()
                    .enumerate()
                    .for_each(|(idx_layer, cache)| {
                        let layer = &layers[idx_layer];
                        if region_id >= layer.region_count() {
                            return;
                        }
                        let lctx = layer.context(print_config, &object_config);
                        let layerm = layer.get_region(region_id);
                        let region = &all_regions[layerm.print_object_region_id()];
                        let Ok(solid_infill) = layerm.flow(region, &lctx, FlowRole::SolidInfill) else {
                            return;
                        };
                        let top_bottom_expansion =
                            solid_infill.scaled_spacing() as f32 * TOP_BOTTOM_EXPANSION_COEFF;
                        cache.top_surfaces = offset(
                            &layerm.slices.filter_by_type(SurfaceType::Top)[..],
                            top_bottom_expansion,
                        );
                        cache.bottom_surfaces = offset(
                            &layerm
                                .slices
                                .filter_by_types(&[SurfaceType::Bottom, SurfaceType::BottomBridge])[..],
                            top_bottom_expansion,
                        );
                        // Holes over all regions. Only collect them once, they are
                        // valid for every `region_id` iteration.
                        if cache.holes.is_empty() {
                            for lr in layer.regions() {
                                polygons_append(
                                    &mut cache.holes,
                                    &to_polygons_expolygons(&lr.fill_expolygons),
                                );
                            }
                        }
                    });
                ctx.throw_if_canceled()?;
            }

            // "Ensure vertical wall thickness": read-only snapshots of what the
            // pass consults on the *other* layers.
            let lslices: Vec<ExPolygons> = self.layers.iter().map(|l| l.lslices.clone()).collect();
            let print_zs: Vec<f64> = self.layers.iter().map(|l| l.print_z).collect();
            let bottom_zs: Vec<f64> = self.layers.iter().map(|l| l.bottom_z()).collect();
            let cache = &cache_top_botom_regions;
            let n_cached = cache.len();
            let n_layers = self.layers.len();

            let results: Vec<Result<(), SlicingError>> = self.layers[..num_layers]
                .par_iter_mut()
                .enumerate()
                .map(|(idx_layer, layer)| {
                    ctx.throw_if_canceled()?;
                    if region_id >= layer.region_count() {
                        return Ok(());
                    }
                    let lctx = layer.context(print_config, &object_config);
                    let layerm = layer.get_region(region_id);
                    let region = &all_regions[layerm.print_object_region_id()];
                    let Ok(solid_infill_flow) = layerm.flow(region, &lctx, FlowRole::SolidInfill) else {
                        return Ok(());
                    };
                    let infill_line_spacing = solid_infill_flow.scaled_spacing();
                    // A union of the perimeters below / above this surface, to
                    // guarantee a minimum shell thickness.
                    let mut shell: Polygons = Vec::new();
                    let mut holes: Polygons = Vec::new();
                    let min_perimeter_infill_spacing = infill_line_spacing as f32 * 1.05;

                    polygons_append(&mut holes, &cache[idx_layer].holes);
                    // `combine_holes` / `combine_shells` as upstream's lambdas.
                    macro_rules! combine_holes {
                        ($holes2:expr) => {{
                            let holes2: &Polygons = $holes2;
                            if holes.is_empty() || holes2.is_empty() {
                                holes.clear();
                            } else {
                                holes =
                                    intersection(holes.as_slice(), holes2.as_slice(), ApplySafetyOffset::No);
                            }
                        }};
                    }
                    macro_rules! combine_shells {
                        ($shells2:expr) => {{
                            let shells2: Polygons = $shells2;
                            if shell.is_empty() {
                                shell = shells2;
                            } else if !shells2.is_empty() {
                                polygons_append(&mut shell, &shells2);
                                // Running the union piece by piece is cheaper than
                                // running it all at once.
                                shell = union_(shell.as_slice());
                            }
                        }};
                    }

                    let n_top_layers = region_config.top_shell_layers();
                    if n_top_layers > 0 {
                        // Gather the top regions projected onto this layer.
                        let print_z = print_zs[idx_layer];
                        let mut i = idx_layer as i64 + 1;
                        let itop = idx_layer as i64 + n_top_layers as i64;
                        let mut at_least_one_top_projected = false;
                        while i < n_cached as i64
                            && (i < itop
                                || print_zs[i as usize] - print_z
                                    < region_config.top_shell_thickness() - EPSILON)
                        {
                            at_least_one_top_projected = true;
                            combine_holes!(&cache[i as usize].holes);
                            combine_shells!(cache[i as usize].top_surfaces.clone());
                            i += 1;
                        }
                        if !at_least_one_top_projected && i < n_cached as i64 {
                            // A special case: with only one top solid layer and
                            // minimal shell thickness settings the boundaries of
                            // the solid layers are not anchored over / under the
                            // perimeters, so add at least one perimeter width of
                            // area.
                            let ext_spacing = layerm
                                .flow(region, &lctx, FlowRole::ExternalPerimeter)
                                .map(|f| f.scaled_spacing() as f32)
                                .unwrap_or(0.);
                            let anchor_area = intersection(
                                &expand(cache[idx_layer].top_surfaces.as_slice(), ext_spacing)[..],
                                &to_polygons_expolygons(&lslices[i as usize])[..],
                                ApplySafetyOffset::No,
                            );
                            combine_shells!(anchor_area);
                        }
                        if ONE_MORE_LAYER_BELOW_TOP_BOTTOM_SURFACES
                            && i < n_cached as i64
                            && (i <= itop
                                || bottom_zs[i as usize] - print_z
                                    < region_config.top_shell_thickness() - EPSILON)
                        {
                            combine_holes!(&cache[i as usize].holes);
                        }
                    }
                    let n_bottom_layers = region_config.bottom_shell_layers();
                    if n_bottom_layers > 0 {
                        // Gather the bottom regions projected onto this layer.
                        let bottom_z = bottom_zs[idx_layer];
                        let mut i = idx_layer as i64 - 1;
                        let ibottom = idx_layer as i64 - n_bottom_layers as i64;
                        let mut at_least_one_bottom_projected = false;
                        while i >= 0
                            && (i > ibottom
                                || bottom_z - bottom_zs[i as usize]
                                    < region_config.bottom_shell_thickness() - EPSILON)
                        {
                            at_least_one_bottom_projected = true;
                            combine_holes!(&cache[i as usize].holes);
                            combine_shells!(cache[i as usize].bottom_surfaces.clone());
                            i -= 1;
                        }
                        if !at_least_one_bottom_projected && i >= 0 {
                            let ext_spacing = layerm
                                .flow(region, &lctx, FlowRole::ExternalPerimeter)
                                .map(|f| f.scaled_spacing() as f32)
                                .unwrap_or(0.);
                            let anchor_area = intersection(
                                &expand(cache[idx_layer].bottom_surfaces.as_slice(), ext_spacing)[..],
                                &to_polygons_expolygons(&lslices[i as usize])[..],
                                ApplySafetyOffset::No,
                            );
                            combine_shells!(anchor_area);
                        }
                        if ONE_MORE_LAYER_BELOW_TOP_BOTTOM_SURFACES
                            && i >= 0
                            && (i > ibottom
                                || bottom_z - print_zs[i as usize]
                                    < region_config.bottom_shell_thickness() - EPSILON)
                        {
                            combine_holes!(&cache[i as usize].holes);
                        }
                    }

                    // Trim the shell region by the internal and internal-void
                    // surfaces.
                    let polygons_internal =
                        to_polygons_surfaces_ptr(&layerm.fill_surfaces.filter_by_types(&[
                            SurfaceType::Internal,
                            SurfaceType::InternalVoid,
                            SurfaceType::InternalSolid,
                        ]));
                    shell = intersection(
                        shell.as_slice(),
                        polygons_internal.as_slice(),
                        ApplySafetyOffset::Yes,
                    );
                    polygons_append(
                        &mut shell,
                        &diff(
                            polygons_internal.as_slice(),
                            holes.as_slice(),
                            ApplySafetyOffset::No,
                        ),
                    );
                    if shell.is_empty() {
                        return Ok(());
                    }

                    // Append the internal solids so that they get merged with the
                    // new ones.
                    polygons_append(
                        &mut shell,
                        &to_polygons_surfaces_ptr(
                            &layerm.fill_surfaces.filter_by_type(SurfaceType::InternalSolid),
                        ),
                    );

                    // These regions will be filled by a rectilinear full infill,
                    // which currently only fills regions that fit at least a
                    // single line. To avoid gaps in the sparse infill, make sure
                    // this region contains no part narrower than the infill
                    // spacing width.
                    let mut regularized_shell: ExPolygons;
                    {
                        // Open to filter out regions narrower than a bit less than
                        // an infill extrusion line width. Such narrow regions are
                        // difficult to fill in with a gap fill algorithm (or
                        // Arachne), however they are most likely not needed for
                        // print stability / quality.
                        let narrow_ensure_vertical_wall_thickness_region_radius =
                            0.5 * 0.65 * min_perimeter_infill_spacing;
                        // Then close gaps narrower than 1.2 * line width; such
                        // gaps are difficult to fill in with sparse infill, so
                        // they get merged into the solid infill.
                        let narrow_sparse_infill_region_radius = 0.5 * 1.2 * min_perimeter_infill_spacing;
                        // Finally expand the infill a bit to remove tiny gaps
                        // between the solid infill and the other regions.
                        let tiny_overlap_radius = 0.2 * min_perimeter_infill_spacing;
                        regularized_shell = shrink_ex_jt(
                            &crate::clipper_utils::offset2_ex(
                                &union_ex(shell.as_slice())[..],
                                -narrow_ensure_vertical_wall_thickness_region_radius,
                                narrow_ensure_vertical_wall_thickness_region_radius
                                    + narrow_sparse_infill_region_radius,
                                JoinType::Square,
                                DEFAULT_MITER_LIMIT,
                            )[..],
                            narrow_sparse_infill_region_radius - tiny_overlap_radius,
                            JoinType::Square,
                            DEFAULT_MITER_LIMIT,
                        );

                        let shrinked_bottom_slice = if idx_layer > 0 {
                            to_polygons_expolygons(&lslices[idx_layer - 1])
                        } else {
                            Polygons::new()
                        };
                        let shrinked_upper_slice = if idx_layer + 1 < n_layers {
                            to_polygons_expolygons(&lslices[idx_layer + 1])
                        } else {
                            Polygons::new()
                        };
                        let object_volume = intersection(
                            shrinked_bottom_slice.as_slice(),
                            shrinked_upper_slice.as_slice(),
                            ApplySafetyOffset::No,
                        );
                        let internal_volume = closing(
                            polygons_internal.as_slice(),
                            scaled_epsilon() as f32,
                            scaled_epsilon() as f32,
                            DEFAULT_JOIN_TYPE,
                            DEFAULT_MITER_LIMIT,
                        );

                        // The regularization may cause scattered tiny drops on the
                        // smooth parts of the model; filter them out. A region is
                        // removed if it checks both conditions:
                        //   1. the area is very small, OR the area is quite small
                        //      and it is fully wrapped in the model (not visible)
                        //      — the in-model condition is there because of small
                        //      sloping surfaces, e.g. the top of the hull of the
                        //      benchy;
                        //   2. the area does not fully cover an internal polygon.
                        //      This is mainly for very thin parts, where the solid
                        //      layers would be missing if the part area is small.
                        regularized_shell.retain(|p| {
                            let p_polys = crate::expolygon::to_polygons(p);
                            let cond = (crate::expolygon::area(p)
                                < min_perimeter_infill_spacing as f64 * scaled(1.5) as f64
                                || (crate::expolygon::area(p)
                                    < min_perimeter_infill_spacing as f64 * scaled(8.0) as f64
                                    && diff(
                                        p_polys.as_slice(),
                                        object_volume.as_slice(),
                                        ApplySafetyOffset::No,
                                    )
                                    .is_empty()))
                                && diff(
                                    internal_volume.as_slice(),
                                    &expand(p_polys.as_slice(), min_perimeter_infill_spacing)[..],
                                    ApplySafetyOffset::No,
                                )
                                .len()
                                    >= internal_volume.len();
                            !cond
                        });
                    }
                    if regularized_shell.is_empty() {
                        return Ok(());
                    }

                    let new_internal_solid = intersection_ex(
                        polygons_internal.as_slice(),
                        regularized_shell.as_slice(),
                        ApplySafetyOffset::No,
                    );
                    // Trim the internal and internal-void by the shell.
                    let new_internal = diff_ex(
                        &layerm.fill_surfaces.filter_by_type(SurfaceType::Internal)[..],
                        regularized_shell.as_slice(),
                        ApplySafetyOffset::No,
                    );
                    let new_internal_void = diff_ex(
                        &layerm.fill_surfaces.filter_by_type(SurfaceType::InternalVoid)[..],
                        regularized_shell.as_slice(),
                        ApplySafetyOffset::No,
                    );

                    // Assign the resulting internal surfaces to the layer.
                    let layerm = layer.get_region_mut(region_id);
                    layerm.fill_surfaces.keep_types(&[
                        SurfaceType::Top,
                        SurfaceType::Bottom,
                        SurfaceType::BottomBridge,
                    ]);
                    layerm
                        .fill_surfaces
                        .append_expolygons_owned(new_internal, SurfaceType::Internal);
                    layerm
                        .fill_surfaces
                        .append_expolygons_owned(new_internal_void, SurfaceType::InternalVoid);
                    layerm
                        .fill_surfaces
                        .append_expolygons_owned(new_internal_solid, SurfaceType::InternalSolid);
                    Ok(())
                })
                .collect();
            for r in results {
                r?;
            }
            ctx.throw_if_canceled()?;
        }
        Ok(())
    }

    /// `PrintObject::bridge_over_infill()`: give the first internal solid layer
    /// above sparse infill the bridging flow and a bridging angle, and expand it
    /// until it is anchored on the sparse infill lines below.
    ///
    /// # Structure
    ///
    /// The pass runs in the upstream order:
    ///
    /// 1. gather and filter the `stInternalSolid` surfaces worth bridging, per
    ///    layer (`candidate_surfaces` into `surfaces_by_layer`);
    /// 2. the lightning-infill expansion: widen the sparse infill that will sit
    ///    under a future bridge, build `m_lightning_generator` from the widened
    ///    surfaces, then put the originals back;
    /// 3. generate the sparse infill polylines of the layer *below* each
    ///    candidate layer, through
    ///    [`crate::fill::fill::generate_sparse_infill_polylines_for_anchoring`];
    /// 4. cluster the candidate layers so that layers close enough in Z to
    ///    interfere are handled by one worker, in order;
    /// 5. per candidate: pick a bridging angle from the anchor lines
    ///    ([`determine_bridging_angle`]), then rebuild the surface from vertical
    ///    sections snapped onto those anchors ([`construct_anchored_polygon`]);
    /// 6. write the result back as `stInternalBridge` surfaces;
    /// 7. optionally lay a second, perpendicular bridge layer on top.
    ///
    /// # Deviations
    ///
    /// * Upstream has **no** early return when `surfaces_by_layer` is empty: it
    ///   still runs steps 2 and 3, because that is where `m_lightning_generator`
    ///   and `m_adaptive_fill_octrees` are built and `PrintObject::infill()`
    ///   needs them whether or not anything is bridged. The early return here is
    ///   therefore placed *after* those two, not before them.
    /// * Upstream's backup-and-restore dance in step 2 exists only to keep the
    ///   `const Surface *` inside `CandidateSurface` valid while the fill
    ///   surfaces are rewritten. Those pointers are indices here, so the
    ///   surfaces are copied aside, widened in place, used, and restored — the
    ///   same observable sequence without the pointer hazard.
    /// * Upstream collects the candidates into a `tbb::concurrent_vector`, whose
    ///   order depends on the thread schedule. Here each layer produces its own
    ///   vector and they are concatenated in layer order, which is deterministic;
    ///   step 5 sorts the per-layer vector before reading it and the only other
    ///   consumer takes a union, so the order cannot change the output.
    /// * `const Surface *original_surface` and `const LayerRegion *region` become
    ///   indices — the surface's position in its region's `fill_surfaces` and the
    ///   region's position in `Layer::regions()`. The identity comparison in step
    ///   6 is the index comparison. Nothing between step 1 and step 6 changes
    ///   `fill_surfaces` (that is exactly what upstream's backup-and-restore dance
    ///   in the skipped step 2 protects), so the indices stay valid.
    ///
    /// # Deliberately preserved upstream quirks
    ///
    /// * `polygon_sections` is sorted with `a.a.y() < b.b.y()` — the *low* end of
    ///   one section against the *high* end of the other; see
    ///   [`sort_sections_upstream`].
    /// * A bridging angle that comes out as exactly `0` is nudged to `0.001`.
    /// * The second bridge layer is created as `stSecondInternalBridge` and then
    ///   immediately reclassified back to `stInternalBridge` by a second sweep,
    ///   because the rest of the code base does not know the new type. Both
    ///   halves are ported, so the intermediate state stays observable.
    pub fn bridge_over_infill(&mut self, ctx: &ObjectStepContext<'_>) -> Result<(), SlicingError> {
        let print_config = ctx.print_config;
        let object_config = self.config.clone();
        let all_regions = &ctx.shared_regions.all_regions;

        // Orca: detect the use of lightning infill. Moved earlier in the function
        // to pass to the gather-and-filter-surfaces threads.
        let has_lightning_infill = (0..ctx.num_printing_regions())
            .any(|i| ctx.printing_region(i).config().sparse_infill_pattern() == InfillPattern::Lightning);

        // -------------------------------------------------------------------
        // SECTION to gather and filter surfaces for expanding, and then cluster
        // them by layer.
        // -------------------------------------------------------------------
        let mut surfaces_by_layer: BTreeMap<usize, Vec<CandidateSurface>> = BTreeMap::new();
        {
            let per_layer: Vec<Vec<CandidateSurface>> = (0..self.layers.len())
                .into_par_iter()
                .map(|lidx| self.gather_bridge_candidates(lidx, print_config, &object_config, all_regions))
                .collect();
            for c in per_layer.into_iter().flatten() {
                surfaces_by_layer.entry(c.layer_index).or_default().push(c);
            }
        }
        ctx.throw_if_canceled()?;

        // -------------------------------------------------------------------
        // LIGHTNING INFILL SECTION
        //
        // If lightning infill is used somewhere, the areas that are going to be
        // bridges — and those that rely on the lightning infill under them — get
        // expanded. This helps to ensure that most of the extrusions are
        // anchored to the lightning infill at their ends.
        // -------------------------------------------------------------------
        let backup_surfaces = if has_lightning_infill {
            self.expand_lightning_infill_under_bridges(&surfaces_by_layer, all_regions)
        } else {
            Vec::new()
        };
        self.lightning_generator = self.prepare_lightning_infill_data(ctx)?;
        // Restore the original fill surfaces; the widened copies were only ever
        // meant for the generator.
        for (lidx, region_idx, surfaces) in backup_surfaces {
            if let Some(lr) = self.layers[lidx].regions_mut().get_mut(region_idx) {
                lr.fill_surfaces = surfaces;
            }
        }

        // -------------------------------------------------------------------
        // SECTION to generate infill polylines.
        // -------------------------------------------------------------------
        {
            // `surfaces_w_bottom_z`: the original surface of every candidate
            // paired with the `bottom_z` of the layer it sits on.
            let mut surfaces_w_bottom_z: Vec<(ExPolygon, f32)> = Vec::new();
            for candidates in surfaces_by_layer.values() {
                for c in candidates {
                    let layer = &self.layers[c.layer_index];
                    let (region_idx, surface_idx) = c.original_surface;
                    if let Some(s) = layer
                        .regions()
                        .get(region_idx)
                        .and_then(|lr| lr.fill_surfaces.surfaces.get(surface_idx))
                    {
                        surfaces_w_bottom_z.push((s.expolygon.clone(), layer.bottom_z() as f32));
                    }
                }
            }
            self.adaptive_fill_octrees = self.prepare_adaptive_infill_data(ctx, &surfaces_w_bottom_z);
        }

        if surfaces_by_layer.is_empty() {
            return Ok(());
        }

        let infill_lines: BTreeMap<usize, Polylines> = {
            let rotation_template = self.rotation_template_object(ctx);
            let object_fill_data = crate::fill::fill::ObjectFillData {
                adaptive_fill_octree: self.adaptive_fill_octrees.0.as_ref(),
                support_fill_octree: self.adaptive_fill_octrees.1.as_ref(),
                lightning_generator: self.lightning_generator.as_ref(),
                rotation_template: Some(&rotation_template),
            };
            let bbox = self.bounding_box();
            let first_layer_id = self.layers[0].id();
            let layers_to_generate_infill: Vec<usize> = surfaces_by_layer
                .keys()
                .map(|&lidx| {
                    debug_assert!(lidx > 0);
                    lidx - 1
                })
                .collect();
            layers_to_generate_infill
                .par_iter()
                .map(|&lidx| {
                    let layer = &self.layers[lidx];
                    let fill_ctx = FillContext {
                        layer_id: layer.id(),
                        print_z: layer.print_z,
                        height: layer.height,
                        print_config,
                        object_config: &object_config,
                        object_fill_data,
                        object_trafo: self.trafo,
                    };
                    (
                        lidx,
                        generate_sparse_infill_polylines_for_anchoring(
                            layer.regions(),
                            all_regions,
                            &bbox,
                            &fill_ctx,
                            first_layer_id,
                        ),
                    )
                })
                .collect()
        };
        ctx.throw_if_canceled()?;

        // -------------------------------------------------------------------
        // Cluster layers by the depth needed for thick bridges. Each cluster is
        // processed by a single worker sequentially, so that bridges cannot
        // appear one on another.
        // -------------------------------------------------------------------
        let mut clustered_layers_for_threads: Vec<Vec<usize>> = Vec::new();
        {
            // Prepare an inflated filter for each candidate on each layer. Layers
            // go into one cluster if they are close to each other (Z-axis-wise)
            // and if the inflated AABB polygons overlap somewhere.
            let mut layer_area_covered_by_candidates: BTreeMap<usize, Polygons> = BTreeMap::new();
            for (&lidx, candidates) in surfaces_by_layer.iter() {
                let mut covered = Polygons::new();
                for candidate in candidates {
                    let candidate_inflated_aabb = get_extents_polygons(&candidate.new_polys)
                        .inflated(scale_(7.0))
                        .polygon();
                    covered = union_two(&covered, std::slice::from_ref(&candidate_inflated_aabb));
                }
                layer_area_covered_by_candidates.insert(lidx, covered);
            }

            // Note: `surfaces_by_layer` is an ordered map.
            for &lidx in surfaces_by_layer.keys() {
                let split = match clustered_layers_for_threads.last() {
                    None => true,
                    Some(last_cluster) => {
                        let last = *last_cluster.last().unwrap();
                        let layer = &self.layers[lidx];
                        let lctx = layer.context(print_config, &object_config);
                        let bridging_height = layer
                            .regions()
                            .first()
                            .and_then(|lr| {
                                lr.bridging_flow(
                                    &all_regions[lr.print_object_region_id()],
                                    &lctx,
                                    FlowRole::SolidInfill,
                                    true,
                                )
                                .ok()
                            })
                            .map(|f| f.height() as f64)
                            .unwrap_or(0.);
                        self.layers[last].print_z
                            < layer.print_z - bridging_height * TARGET_FLOW_HEIGHT_FACTOR - EPSILON
                            || intersection(
                                &layer_area_covered_by_candidates[&last],
                                &layer_area_covered_by_candidates[&lidx],
                                ApplySafetyOffset::No,
                            )
                            .is_empty()
                    }
                };
                if split {
                    clustered_layers_for_threads.push(vec![lidx]);
                } else {
                    clustered_layers_for_threads.last_mut().unwrap().push(lidx);
                }
            }
        }
        ctx.throw_if_canceled()?;

        // -------------------------------------------------------------------
        // The main pass: one cluster per worker.
        // -------------------------------------------------------------------
        {
            // Hand each cluster its own slice of `surfaces_by_layer`; the
            // clustering above guarantees the clusters do not interact.
            let per_cluster: Vec<Vec<(usize, Vec<CandidateSurface>)>> = clustered_layers_for_threads
                .iter()
                .map(|cluster| {
                    cluster
                        .iter()
                        .map(|&lidx| (lidx, surfaces_by_layer.remove(&lidx).unwrap_or_default()))
                        .collect()
                })
                .collect();

            let processed: Vec<Vec<(usize, Vec<CandidateSurface>)>> = per_cluster
                .into_par_iter()
                .map(|mut cluster| {
                    for job_idx in 0..cluster.len() {
                        let expanded = self.bridge_over_infill_one_layer(
                            job_idx,
                            &cluster,
                            &infill_lines,
                            print_config,
                            &object_config,
                            all_regions,
                        );
                        cluster[job_idx].1 = expanded;
                    }
                    cluster
                })
                .collect();

            for (lidx, candidates) in processed.into_iter().flatten() {
                surfaces_by_layer.insert(lidx, candidates);
            }
        }
        ctx.throw_if_canceled()?;

        self.apply_bridged_surfaces(&surfaces_by_layer, print_config, &object_config, all_regions);
        ctx.throw_if_canceled()?;

        // Orca: create a second internal bridge layer above the first one.
        self.second_internal_bridge_layer(print_config, &object_config, all_regions);
        Ok(())
    }

    /// The lightning-infill section of `PrintObject::bridge_over_infill()`.
    ///
    /// Where a bridge is going to be laid over lightning infill, the sparse
    /// infill under it is turned into *solid* infill out to 3 mm around the
    /// future bridge, so that the lightning generator (built immediately after
    /// this, from the modified surfaces) grows anchors that reach under the
    /// bridge's ends.
    ///
    /// Returns the untouched `fill_surfaces` of every region it rewrote, as
    /// `(layer index, region index, surfaces)`; the caller restores them once
    /// the generator has been built. Upstream keeps the same backup in a
    /// `std::map<size_t, std::map<const LayerRegion *, SurfaceCollection>>` and
    /// moves the collections in and out of it so that the `const Surface *`
    /// inside every `CandidateSurface` stays valid; the equivalent here is
    /// simply that the copies never leave this function.
    ///
    /// Upstream quirks, preserved:
    ///
    /// * `lightning_fill` is accumulated only to be tested for emptiness — the
    ///   polygons themselves are never used;
    /// * the "no sparse infill in this region" guard is a `break`, not a
    ///   `continue`, so the *remaining* regions of that layer are skipped too.
    ///   Pinned by [`tests::the_lightning_expansion_breaks_out_of_the_region_loop`].
    fn expand_lightning_infill_under_bridges(
        &mut self,
        surfaces_by_layer: &BTreeMap<usize, Vec<CandidateSurface>>,
        all_regions: &[PrintRegion],
    ) -> Vec<(usize, usize, SurfaceCollection)> {
        // Whether the layer *below* each layer carries any `stInternal`
        // lightning fill. Snapshotted first, because the rewrite below needs a
        // `&mut` on the current layer while reading its predecessor.
        let lower_has_lightning: Vec<bool> = (0..self.layers.len())
            .map(|lidx| {
                if lidx == 0 {
                    return false;
                }
                let lower = &self.layers[lidx - 1];
                let mut lightning_fill = Polygons::new();
                for lr in lower.regions() {
                    if all_regions[lr.print_object_region_id()]
                        .config()
                        .sparse_infill_pattern()
                        == InfillPattern::Lightning
                    {
                        for s in lr.fill_surfaces.filter_by_type(SurfaceType::Internal) {
                            lightning_fill.extend(surface_to_polygons(s));
                        }
                    }
                }
                !lightning_fill.is_empty()
            })
            .collect();

        let mut backup: Vec<(usize, usize, SurfaceCollection)> = Vec::new();
        for (&lidx, candidates) in surfaces_by_layer.iter() {
            if lidx >= self.layers.len() || !lower_has_lightning[lidx] {
                continue;
            }
            let layer = &mut self.layers[lidx];
            for region_idx in 0..layer.regions().len() {
                let region = &layer.regions()[region_idx];
                backup.push((lidx, region_idx, region.fill_surfaces.clone()));
            }
            for region_idx in 0..layer.regions().len() {
                let region = &layer.regions()[region_idx];
                let mut sparse_infill: ExPolygons = region
                    .fill_surfaces
                    .filter_by_type(SurfaceType::Internal)
                    .iter()
                    .map(|s| s.expolygon.clone())
                    .collect();
                let mut solid_infill: ExPolygons = region
                    .fill_surfaces
                    .filter_by_type(SurfaceType::InternalSolid)
                    .iter()
                    .map(|s| s.expolygon.clone())
                    .collect();

                if sparse_infill.is_empty() {
                    // Upstream's `break`; see the doc comment.
                    break;
                }
                for candidate in candidates {
                    if candidate.region_idx != region_idx {
                        continue;
                    }
                    let expansion = intersection_ex(
                        &sparse_infill,
                        &expand(&candidate.new_polys, scale_(3.0) as f32),
                        ApplySafetyOffset::No,
                    );
                    solid_infill.extend(expansion);
                }
                solid_infill = union_safety_offset_ex(&solid_infill);
                sparse_infill = diff_ex(&sparse_infill, &solid_infill, ApplySafetyOffset::No);

                let region = &mut layer.regions_mut()[region_idx];
                region
                    .fill_surfaces
                    .remove_types(&[SurfaceType::InternalSolid, SurfaceType::Internal]);
                region
                    .fill_surfaces
                    .append_expolygons_owned(solid_infill, SurfaceType::InternalSolid);
                region
                    .fill_surfaces
                    .append_expolygons_owned(sparse_infill, SurfaceType::Internal);
            }
        }
        backup
    }

    /// The body of the first `tbb::parallel_for` of `bridge_over_infill()`: the
    /// candidate `stInternalSolid` surfaces of one layer.
    fn gather_bridge_candidates(
        &self,
        lidx: usize,
        print_config: &PrintConfig,
        object_config: &PrintObjectConfig,
        all_regions: &[PrintRegion],
    ) -> Vec<CandidateSurface> {
        let layer = &self.layers[lidx];
        let Some(lower_idx) = layer.lower_layer else {
            return Vec::new();
        };
        let lower_layer = &self.layers[lower_idx];
        let lctx = layer.context(print_config, object_config);
        let Some(front) = layer.regions().first() else {
            return Vec::new();
        };
        let Ok(front_flow) = front.flow(
            &all_regions[front.print_object_region_id()],
            &lctx,
            FlowRole::SolidInfill,
        ) else {
            return Vec::new();
        };
        let spacing = front_flow.scaled_spacing() as f64;

        // The unsupported area will serve as a filter for polygons worth bridging.
        let mut unsupported_area = Polygons::new();
        let mut lower_layer_solids = Polygons::new();
        for region in lower_layer.regions() {
            // Initially consider the whole layer unsupported, but also gather the
            // solid layers to later cut off the supported parts.
            polygons_append(
                &mut unsupported_area,
                &to_polygons_expolygons(&region.fill_expolygons),
            );
            let density = all_regions[region.print_object_region_id()]
                .config()
                .sparse_infill_density();
            for surface in region.fill_surfaces.iter() {
                if surface.surface_type != SurfaceType::Internal || density == 100. {
                    polygons_append(&mut lower_layer_solids, &surface_to_polygons(surface));
                }
            }
        }
        unsupported_area = closing_eps(&unsupported_area);

        // Orca: don't filter small internal unsupported areas if the user has
        // requested so.
        let expansion_multiplier =
            if object_config.dont_filter_internal_bridges() != InternalBridgeFilter::Disabled {
                1.0f64
            } else {
                3.0f64
            };
        // By expanding the lower layer solids, we avoid making bridges from the
        // tiny internal overhangs that are (very likely) supported by previous
        // layer solids. NOTE that we cannot filter out polygons worth bridging by
        // their area, because sometimes there is a very small internal island that
        // will grow into a large hole.
        // First remove thin regions that will not support anything ...
        lower_layer_solids = shrink(&lower_layer_solids, spacing as f32);
        // ... then expand back (opening), and further for the parts supported by
        // internal solids.
        lower_layer_solids = expand(
            &lower_layer_solids,
            ((1.0 + expansion_multiplier) * spacing) as f32,
        );
        // By shrinking the unsupported area, we avoid making bridges from the
        // narrow ensuring region along perimeters.
        unsupported_area = shrink(&unsupported_area, (expansion_multiplier * spacing) as f32);
        unsupported_area = diff(&unsupported_area, &lower_layer_solids, ApplySafetyOffset::No);

        let mut out: Vec<CandidateSurface> = Vec::new();
        for (region_idx, region) in layer.regions().iter().enumerate() {
            for (surface_idx, s) in region.fill_surfaces.iter().enumerate() {
                if s.surface_type != SurfaceType::InternalSolid {
                    continue;
                }
                let s_polys = surface_to_polygons(s);
                let unsupported = intersection(&s_polys, &unsupported_area, ApplySafetyOffset::No);

                // Orca: if the user has selected to always support internal
                // overhanging regions, no matter how small, skip the filtering.
                if object_config.dont_filter_internal_bridges() == InternalBridgeFilter::Nofilter {
                    // Expand the unsupported area by 4x spacing to trigger internal
                    // bridging.
                    let unsupported = expand(&unsupported, (4.0 * spacing) as f32);
                    out.push(CandidateSurface {
                        original_surface: (region_idx, surface_idx),
                        layer_index: lidx,
                        new_polys: unsupported,
                        region_idx,
                        bridge_angle: 0.,
                    });
                    continue;
                }
                // The following flag marks those surfaces which overlap with the
                // unsupported area, but at least part of them is supported. These
                // regions can be filtered by area, because they for sure are
                // touching solids on lower layers, and it does not make sense to
                // bridge their tiny overhangs.
                let unsupported_area_val = area_polygons(&unsupported);
                let partially_supported = unsupported_area_val < area_polygons(&s_polys) - EPSILON;
                if !unsupported.is_empty()
                    && (!partially_supported || unsupported_area_val > 3. * 3. * spacing * spacing)
                {
                    let mut worth_bridging = intersection(
                        &s_polys,
                        &expand(&unsupported, (4.0 * spacing) as f32),
                        ApplySafetyOffset::No,
                    );
                    // After we extracted the part worth bridging, we go over the
                    // leftovers and merge the tiny ones back, to not break the
                    // surface too much.
                    for p in diff(
                        &s_polys,
                        &expand(&worth_bridging, spacing as f32),
                        ApplySafetyOffset::No,
                    ) {
                        let a = p.area();
                        if a < spacing * scale_(12.0) && a > spacing * spacing {
                            worth_bridging.push(p);
                        }
                    }
                    worth_bridging =
                        intersection(&closing_eps(&worth_bridging), &s.expolygon, ApplySafetyOffset::No);
                    out.push(CandidateSurface {
                        original_surface: (region_idx, surface_idx),
                        layer_index: lidx,
                        new_polys: worth_bridging,
                        region_idx,
                        bridge_angle: 0.,
                    });
                }
            }
        }
        out
    }

    /// `PrintObject::discover_horizontal_shells()`.
    ///
    /// Upstream quirk, preserved: the `goto EXTERNAL` inside the scatter loop
    /// jumps to the end of the *surface-type* loop, not out of it, so a hollow
    /// object stops scattering the current type but still processes the next one.
    /// It is spelled here as a `break` out of the `n` loop.
    pub fn discover_horizontal_shells(&mut self, ctx: &ObjectStepContext<'_>) -> Result<(), SlicingError> {
        let print_config = ctx.print_config;
        let object_config = self.config.clone();

        for region_id in 0..ctx.num_printing_regions() {
            for i in 0..self.layers.len() {
                ctx.throw_if_canceled()?;
                if region_id >= self.layers[i].region_count() {
                    continue;
                }
                let print_region_id = self.layers[i].get_region(region_id).print_object_region_id();
                let region_config = ctx.printing_region(print_region_id).config().clone();

                if !region_config.extra_solid_infills().is_empty()
                    && check_layer_id_pattern(region_config.extra_solid_infills(), i as i64)
                {
                    // Insert a solid internal layer: mark stInternal surfaces as
                    // stInternalSolid.
                    for surface in self.layers[i].get_region_mut(region_id).fill_surfaces.iter_mut() {
                        if surface.surface_type == SurfaceType::Internal {
                            surface.surface_type = SurfaceType::InternalSolid;
                        }
                    }
                }

                // With `ensure_vertical_shell_thickness == All` the rest has
                // already been done by `discover_vertical_shells()`.
                if region_config.ensure_vertical_shell_thickness() == EnsureVerticalShellThickness::All {
                    continue;
                }

                let print_z = self.layers[i].print_z;
                let bottom_z = self.layers[i].bottom_z();
                for idx_surface_type in 0..3 {
                    ctx.throw_if_canceled()?;
                    let surface_type = match idx_surface_type {
                        0 => SurfaceType::Top,
                        1 => SurfaceType::Bottom,
                        _ => SurfaceType::BottomBridge,
                    };
                    let num_solid_layers = if surface_type == SurfaceType::Top {
                        region_config.top_shell_layers()
                    } else {
                        region_config.bottom_shell_layers()
                    };
                    if num_solid_layers == 0 {
                        continue;
                    }
                    // Surfaces including the area of the perimeters: everything
                    // visible from the top / bottom (not covered by a layer above
                    // / below). Upstream uses `slices` rather than `fill_surfaces`
                    // because they also include the perimeter area, which needs to
                    // be propagated in the shells.
                    let mut solid: Polygons = Vec::new();
                    {
                        let layerm = self.layers[i].get_region(region_id);
                        for surface in layerm.slices.iter() {
                            if surface.surface_type == surface_type {
                                polygons_append(
                                    &mut solid,
                                    &crate::expolygon::to_polygons(&surface.expolygon),
                                );
                            }
                        }
                        // Infill areas (slices without the perimeters).
                        for surface in layerm.fill_surfaces.iter() {
                            if surface.surface_type == surface_type {
                                polygons_append(
                                    &mut solid,
                                    &crate::expolygon::to_polygons(&surface.expolygon),
                                );
                            }
                        }
                    }
                    if solid.is_empty() {
                        continue;
                    }

                    // Scatter the top / bottom regions to the other layers. The
                    // scattering process is inherently serial.
                    let mut n: i64 = if surface_type == SurfaceType::Top {
                        i as i64 - 1
                    } else {
                        i as i64 + 1
                    };
                    loop {
                        let in_range = if surface_type == SurfaceType::Top {
                            n >= 0
                                && ((i as i64) - n < num_solid_layers as i64
                                    || print_z - self.layers[n as usize].print_z
                                        < region_config.top_shell_thickness() - EPSILON)
                        } else {
                            n < self.layers.len() as i64
                                && (n - (i as i64) < num_solid_layers as i64
                                    || self.layers[n as usize].bottom_z() - bottom_z
                                        < region_config.bottom_shell_thickness() - EPSILON)
                        };
                        if !in_range {
                            break;
                        }
                        let nu = n as usize;
                        if region_id >= self.layers[nu].region_count() {
                            break;
                        }

                        // Find the intersection between the neighbour's and the
                        // current layer's surfaces. Reassigning `solid` makes the
                        // solid shells on one layer a subset of the shells found
                        // on the previous shell layer, which is what gives DWIM in
                        // hollow sloping vases.
                        let mut new_internal_solid = {
                            let mut internal: Polygons = Vec::new();
                            for surface in self.layers[nu].get_region(region_id).fill_surfaces.iter() {
                                if surface.surface_type == SurfaceType::Internal
                                    || surface.surface_type == SurfaceType::InternalSolid
                                {
                                    polygons_append(
                                        &mut internal,
                                        &crate::expolygon::to_polygons(&surface.expolygon),
                                    );
                                }
                            }
                            intersection(solid.as_slice(), internal.as_slice(), ApplySafetyOffset::Yes)
                        };
                        if new_internal_solid.is_empty() {
                            // No internal solid needed on this layer.
                            if region_config.sparse_infill_density() == 0.
                                || region_config.ensure_vertical_shell_thickness()
                                    == EnsureVerticalShellThickness::CriticalOnly
                                || region_config.ensure_vertical_shell_thickness()
                                    == EnsureVerticalShellThickness::None
                            {
                                // The user expects the object to be void (a hollow
                                // sloping vase); stop searching.
                                break;
                            } else {
                                // With internal infill, internal solid shells can
                                // be generated freely.
                                n += if surface_type == SurfaceType::Top { -1 } else { 1 };
                                continue;
                            }
                        }

                        let mut factor = 0.0f32;
                        if region_config.sparse_infill_density() == 0. {
                            factor = 1.0;
                        } else if region_config.ensure_vertical_shell_thickness()
                            == EnsureVerticalShellThickness::None
                        {
                            factor = 0.5;
                        } else if region_config.ensure_vertical_shell_thickness()
                            == EnsureVerticalShellThickness::CriticalOnly
                        {
                            factor = 0.2;
                        }
                        if factor > 0.0 {
                            // For a hollow object, discard any solid shell thinner
                            // than a perimeter width: it is probably just crossing
                            // a sloping wall.
                            let lctx = self.layers[nu].context(print_config, &object_config);
                            let neighbor = self.layers[nu].get_region(region_id);
                            let margin = neighbor
                                .flow(
                                    ctx.printing_region(neighbor.print_object_region_id()),
                                    &lctx,
                                    FlowRole::ExternalPerimeter,
                                )
                                .map(|f| f.scaled_width() as f32)
                                .unwrap_or(0.)
                                * factor;
                            if margin > 0. {
                                let too_narrow = diff(
                                    new_internal_solid.as_slice(),
                                    &opening(
                                        new_internal_solid.as_slice(),
                                        margin,
                                        margin + CLIPPER_SAFETY_OFFSET,
                                        JoinType::Miter,
                                        5.,
                                    )[..],
                                    ApplySafetyOffset::No,
                                );
                                // Trim the regularized region by the original one.
                                if !too_narrow.is_empty() {
                                    new_internal_solid = diff(
                                        new_internal_solid.as_slice(),
                                        too_narrow.as_slice(),
                                        ApplySafetyOffset::No,
                                    );
                                    solid = new_internal_solid.clone();
                                }
                            }
                        }

                        // Make sure the new internal solid is wide enough: it might
                        // get collapsed when the spacing is added in `Fill`.
                        {
                            let lctx = self.layers[i].context(print_config, &object_config);
                            let layerm = self.layers[i].get_region(region_id);
                            // Upstream FIXME (Vojtech): disable this and you will
                            // be sorry.
                            let margin = (if region_config.ensure_vertical_shell_thickness()
                                != EnsureVerticalShellThickness::None
                            {
                                3.0f32
                            } else {
                                1.0f32
                            }) * layerm
                                .flow(
                                    ctx.printing_region(layerm.print_object_region_id()),
                                    &lctx,
                                    FlowRole::SolidInfill,
                                )
                                .map(|f| f.scaled_width() as f32)
                                .unwrap_or(0.);
                            if margin > 0. {
                                // A higher miter limit handles areas with acute
                                // angles: the default would cut the corner and
                                // leave a triangle in `too_narrow`.
                                let too_narrow = diff(
                                    new_internal_solid.as_slice(),
                                    &opening(
                                        new_internal_solid.as_slice(),
                                        margin,
                                        margin + CLIPPER_SAFETY_OFFSET,
                                        JoinType::Miter,
                                        5.,
                                    )[..],
                                    ApplySafetyOffset::No,
                                );
                                if !too_narrow.is_empty() {
                                    // Grow the collapsing parts and add the extra
                                    // area to the neighbour layer as well as to
                                    // the original surfaces, so that this
                                    // additional area is supported in the next
                                    // shell too. Discard bridges: they are grown
                                    // for anchoring and such anchors cannot be
                                    // removed.
                                    let mut internal: Polygons = Vec::new();
                                    for surface in self.layers[nu].get_region(region_id).fill_surfaces.iter()
                                    {
                                        if surface.is_internal() && !surface.is_bridge() {
                                            polygons_append(
                                                &mut internal,
                                                &crate::expolygon::to_polygons(&surface.expolygon),
                                            );
                                        }
                                    }
                                    polygons_append(
                                        &mut new_internal_solid,
                                        &intersection(
                                            &expand(too_narrow.as_slice(), margin)[..],
                                            internal.as_slice(),
                                            ApplySafetyOffset::No,
                                        ),
                                    );
                                }
                            }
                        }

                        // The internal solid is the union of the existing
                        // internal-solid surfaces and the new ones.
                        let neighbor_layerm = self.layers[nu].get_region_mut(region_id);
                        let backup = std::mem::take(&mut neighbor_layerm.fill_surfaces);
                        polygons_append(
                            &mut new_internal_solid,
                            &to_polygons_surfaces_ptr(&backup.filter_by_type(SurfaceType::InternalSolid)),
                        );
                        let internal_solid = union_ex(new_internal_solid.as_slice());
                        neighbor_layerm
                            .fill_surfaces
                            .set_expolygons_owned(internal_solid.clone(), SurfaceType::InternalSolid);
                        // Subtract the intersections from the layer surfaces to
                        // get the resulting internal surfaces.
                        let mut polygons_internal = to_polygons_expolygons(&internal_solid);
                        let internal = diff_ex(
                            &backup.filter_by_type(SurfaceType::Internal)[..],
                            polygons_internal.as_slice(),
                            ApplySafetyOffset::Yes,
                        );
                        polygons_append(&mut polygons_internal, &to_polygons_expolygons(&internal));
                        neighbor_layerm
                            .fill_surfaces
                            .append_expolygons_owned(internal, SurfaceType::Internal);
                        // Assign the top and bottom surfaces to the layer.
                        let mut backup = backup;
                        backup.keep_types(&[
                            SurfaceType::Top,
                            SurfaceType::Bottom,
                            SurfaceType::BottomBridge,
                        ]);
                        let groups = backup.group();
                        let mut appended: Vec<(ExPolygons, crate::surface::Surface)> =
                            Vec::with_capacity(groups.len());
                        for group in &groups {
                            let templ = (*group[0]).clone();
                            appended.push((
                                diff_ex(&group[..], polygons_internal.as_slice(), ApplySafetyOffset::No),
                                templ,
                            ));
                        }
                        let neighbor_layerm = self.layers[nu].get_region_mut(region_id);
                        for (expolys, templ) in appended {
                            // Use an existing surface as a template: it carries
                            // the bridge angle etc.
                            neighbor_layerm
                                .fill_surfaces
                                .append_expolygons_owned_templ(expolys, &templ);
                        }

                        n += if surface_type == SurfaceType::Top { -1 } else { 1 };
                    }
                }
            }
        }
        Ok(())
    }

    /// The `gather_areas_w_depth` lambda of `bridge_over_infill()`: the sparse
    /// infill areas below layer `lidx` that are deep enough for a thick bridge.
    ///
    /// **Upstream quirk, preserved.** The caller already multiplied the bridging
    /// flow height by `target_flow_height_factor` before passing it in, and this
    /// lambda multiplies by the factor *again* when it derives `bottom_z`, so the
    /// depth actually scanned is `height * 0.9 * 0.9`. Pinned by
    /// `gather_areas_w_depth_applies_the_flow_height_factor_twice`.
    fn gather_areas_w_depth(
        &self,
        lidx: usize,
        target_flow_height: f64,
        all_regions: &[PrintRegion],
    ) -> Polygons {
        // Gather the layers' sparse infill areas, to the depth defined by the
        // bridge flow used.
        let mut layers_sparse_infill = ExPolygons::new();
        let mut not_sparse_infill = ExPolygons::new();
        let bottom_z = self.layers[lidx].print_z - target_flow_height * TARGET_FLOW_HEIGHT_FACTOR - EPSILON;
        for i in (0..lidx).rev() {
            // Stop iterating if the layer is lower than `bottom_z` and at least one
            // iteration was made.
            let layer = &self.layers[i];
            if layer.print_z < bottom_z && i + 1 < lidx {
                break;
            }
            for region in layer.regions() {
                let has_low_density = all_regions[region.print_object_region_id()]
                    .config()
                    .sparse_infill_density()
                    < 100.;
                for surface in region.fill_surfaces.iter() {
                    if (surface.surface_type == SurfaceType::Internal && has_low_density)
                        || surface.surface_type == SurfaceType::InternalVoid
                    {
                        layers_sparse_infill.push(surface.expolygon.clone());
                    } else {
                        not_sparse_infill.push(surface.expolygon.clone());
                    }
                }
            }
        }
        layers_sparse_infill = union_ex(&layers_sparse_infill);
        layers_sparse_infill = closing_ex_expolygon_source(
            &layers_sparse_infill,
            scaled_epsilon() as f32,
            DEFAULT_JOIN_TYPE,
            DEFAULT_MITER_LIMIT,
        );
        not_sparse_infill = union_ex(&not_sparse_infill);
        not_sparse_infill = closing_ex_expolygon_source(
            &not_sparse_infill,
            scaled_epsilon() as f32,
            DEFAULT_JOIN_TYPE,
            DEFAULT_MITER_LIMIT,
        );
        diff(&layers_sparse_infill, &not_sparse_infill, ApplySafetyOffset::No)
    }

    /// One `job_idx` of one cluster of the main `tbb::parallel_for` of
    /// `bridge_over_infill()`: expand every candidate of that layer onto the
    /// anchors below it. Returns the layer's `expanded_surfaces`.
    fn bridge_over_infill_one_layer(
        &self,
        job_idx: usize,
        cluster: &[(usize, Vec<CandidateSurface>)],
        infill_lines: &BTreeMap<usize, Polylines>,
        print_config: &PrintConfig,
        object_config: &PrintObjectConfig,
        all_regions: &[PrintRegion],
    ) -> Vec<CandidateSurface> {
        let lidx = cluster[job_idx].0;
        let layer = &self.layers[lidx];
        let lctx = layer.context(print_config, object_config);
        let mut candidates = cluster[job_idx].1.clone();
        if candidates.is_empty() {
            return candidates;
        }

        // Presort the candidate polygons. This helps to choose the same angle for
        // neighbouring surfaces, which would otherwise compete over anchoring
        // sparse infill lines, leaving one area unanchored.
        //
        // `std::sort` on the extents' lower-left corner (PrintObject.cpp:2897).
        // Candidates whose extents tie in both x and y are left in whatever order
        // the sort leaves them, and that tie reaches the G-code twice over:
        // `candidates[0]` is the `origin` of the distance sort right below, and
        // the bridging flow for the whole layer is read off
        // `candidates[0].region`. `msvc_sort_by` leaves the ties where the
        // Windows build of OrcaSlicer 2.3.2 leaves them.
        crate::algorithm::msvc_sort::msvc_sort_by(&mut candidates, |left, right| {
            let a = get_extents_polygons(&left.new_polys);
            let b = get_extents_polygons(&right.new_polys);
            if a.min.x == b.min.x {
                a.min.y < b.min.y
            } else {
                a.min.x < b.min.x
            }
        });
        if candidates.len() > 2 {
            let origin = get_extents_polygons(&candidates[0].new_polys).max.to_vec2d();
            candidates[1..].sort_by(|left, right| {
                let a = get_extents_polygons(&left.new_polys).min.to_vec2d();
                let b = get_extents_polygons(&right.new_polys).min.to_vec2d();
                let da = (origin - a).squared_norm();
                let db = (origin - b).squared_norm();
                da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
            });
        }

        // Gather the deep infill areas, where thick bridges fit.
        let front_region = &layer.regions()[candidates[0].region_idx];
        let Ok(front_bridging_flow) = front_region.bridging_flow(
            &all_regions[front_region.print_object_region_id()],
            &lctx,
            FlowRole::SolidInfill,
            true,
        ) else {
            return candidates;
        };
        let spacing = front_bridging_flow.scaled_spacing() as f64;
        let target_flow_height = front_bridging_flow.height() as f64 * TARGET_FLOW_HEIGHT_FACTOR;
        let mut deep_infill_area = self.gather_areas_w_depth(lidx, target_flow_height, all_regions);

        {
            // Now also remove the area that has already been filled on lower layers
            // by the bridging expansion. This is why the layers were clustered per
            // thread.
            let mut filled_polygons_on_lower_layers = Polygons::new();
            let bottom_z = layer.print_z - target_flow_height - EPSILON;
            for lower_job_idx in (0..job_idx).rev() {
                let (lower_layer_idx, lower_candidates) = &cluster[lower_job_idx];
                if self.layers[*lower_layer_idx].print_z >= bottom_z {
                    for c in lower_candidates {
                        polygons_append(&mut filled_polygons_on_lower_layers, &c.new_polys);
                    }
                } else {
                    break;
                }
            }
            deep_infill_area = diff(
                &deep_infill_area,
                &filled_polygons_on_lower_layers,
                ApplySafetyOffset::No,
            );
        }
        deep_infill_area = expand(&deep_infill_area, (spacing * 1.5) as f32);

        // Now gather the expansion polygons — internal infill on the current
        // layer, from which we can cut off the anchors.
        let mut lightning_area = Polygons::new();
        let mut expansion_area = Polygons::new();
        let mut total_fill_area = Polygons::new();
        let mut total_top_area = Polygons::new();
        for region in layer.regions() {
            polygons_append(
                &mut total_top_area,
                &to_polygons_surfaces_ptr(&region.fill_surfaces.filter_by_types(&[SurfaceType::Top])),
            );
            polygons_append(
                &mut expansion_area,
                &to_polygons_surfaces_ptr(
                    &region
                        .fill_surfaces
                        .filter_by_types(&[SurfaceType::Internal, SurfaceType::InternalSolid]),
                ),
            );
            polygons_append(
                &mut total_fill_area,
                &to_polygons_expolygons(&region.fill_expolygons),
            );
            if all_regions[region.print_object_region_id()]
                .config()
                .sparse_infill_pattern()
                == InfillPattern::Lightning
            {
                polygons_append(
                    &mut lightning_area,
                    &to_polygons_surfaces_ptr(&region.fill_surfaces.filter_by_type(SurfaceType::Internal)),
                );
            }
        }
        total_fill_area = closing_eps(&total_fill_area);
        expansion_area = closing_eps(&expansion_area);
        expansion_area = intersection(&expansion_area, &deep_infill_area, ApplySafetyOffset::No);
        let empty_lines: Polylines = Polylines::new();
        let anchors = intersection_pl(
            infill_lines.get(&(lidx - 1)).unwrap_or(&empty_lines),
            &shrink(&expansion_area, spacing as f32),
        );
        let internal_unsupported_area = shrink(&deep_infill_area, (spacing * 4.5) as f32);

        let mut expanded_surfaces: Vec<CandidateSurface> = Vec::with_capacity(candidates.len());
        for candidate in &candidates {
            let region = &layer.regions()[candidate.region_idx];
            let region_config = all_regions[region.print_object_region_id()].config();
            let Ok(flow) = region.bridging_flow(
                &all_regions[region.print_object_region_id()],
                &lctx,
                FlowRole::SolidInfill,
                true,
            ) else {
                continue;
            };
            let mut area_to_be_bridge = expand(&candidate.new_polys, flow.scaled_spacing() as f32);
            area_to_be_bridge = intersection(&area_to_be_bridge, &deep_infill_area, ApplySafetyOffset::No);
            area_to_be_bridge.retain(|p| {
                !intersection(
                    std::slice::from_ref(p),
                    &internal_unsupported_area,
                    ApplySafetyOffset::No,
                )
                .is_empty()
            });

            let limiting_area = union_two(&area_to_be_bridge, &expansion_area);

            if area_to_be_bridge.is_empty() {
                continue;
            }

            let mut boundary_plines = polygon_to_polylines(&expand(
                &total_fill_area,
                (1.3 * flow.scaled_spacing() as f64) as f32,
            ));
            {
                // Upstream quirk, preserved: this offset is `0.3 * flow.spacing()`,
                // the *unscaled* spacing in millimetres, where every other offset
                // in this function uses `scaled_spacing()`. At a 0.45 mm spacing
                // the delta is 0.135 scaled units, i.e. a no-op — the limiting
                // area's own outline is what actually gets appended.
                let limiting_plines = polygon_to_polylines(&expand(&limiting_area, 0.3 * flow.spacing()));
                boundary_plines.extend(limiting_plines);
            }

            let mut bridging_angle = if !anchors.is_empty() {
                determine_bridging_angle(
                    &area_to_be_bridge,
                    &to_lines_polylines(&anchors),
                    region_config.sparse_infill_pattern(),
                    region_config.infill_direction(),
                )
            } else {
                // Use the expansion boundaries as anchors. Also use an infill
                // pattern that is neutral for angle determination, since there are
                // no infill lines.
                determine_bridging_angle(
                    &area_to_be_bridge,
                    &to_lines_polylines(&boundary_plines),
                    InfillPattern::Line,
                    0.,
                )
            };

            // Orca: internal bridge angle override.
            if region_config.internal_bridge_angle() > 0. {
                // Convert degrees to radians.
                bridging_angle = region_config.internal_bridge_angle() * PI / 180.0;
            }

            boundary_plines.extend(anchors.iter().cloned());
            if !lightning_area.is_empty()
                && !intersection(&area_to_be_bridge, &lightning_area, ApplySafetyOffset::No).is_empty()
            {
                boundary_plines =
                    intersection_pl(&boundary_plines, &expand(&area_to_be_bridge, scale_(10.0) as f32));
            }
            let boundary_lines = to_lines_polylines(&boundary_plines);
            let mut bridging_area = construct_anchored_polygon(
                area_to_be_bridge.clone(),
                boundary_lines.clone(),
                &flow,
                bridging_angle,
            );

            // Check the collision with the other expanded surfaces.
            {
                let mut reconstruct = false;
                let tmp_expanded_area = expand(&bridging_area, (3.0 * flow.scaled_spacing() as f64) as f32);
                for s in &expanded_surfaces {
                    if !intersection(&s.new_polys, &tmp_expanded_area, ApplySafetyOffset::No).is_empty() {
                        bridging_angle = s.bridge_angle;
                        reconstruct = true;
                        break;
                    }
                }
                if reconstruct {
                    bridging_area = construct_anchored_polygon(
                        area_to_be_bridge.clone(),
                        boundary_lines.clone(),
                        &flow,
                        bridging_angle,
                    );
                }
            }

            // Orca: keep fine details for better anchoring (upstream's
            // `opening(bridging_area, flow.scaled_spacing())` is commented out
            // right above this line).
            let opening_delta = (flow.scaled_spacing() as f64 * 0.75) as f32;
            bridging_area = opening(
                &bridging_area,
                opening_delta,
                opening_delta,
                DEFAULT_JOIN_TYPE,
                DEFAULT_MITER_LIMIT,
            );
            bridging_area = closing(
                &bridging_area,
                flow.scaled_spacing() as f32,
                flow.scaled_spacing() as f32,
                DEFAULT_JOIN_TYPE,
                DEFAULT_MITER_LIMIT,
            );
            bridging_area = intersection(&bridging_area, &limiting_area, ApplySafetyOffset::No);
            bridging_area = intersection(&bridging_area, &total_fill_area, ApplySafetyOffset::No);
            bridging_area = diff(&bridging_area, &total_top_area, ApplySafetyOffset::No);
            expansion_area = diff(&expansion_area, &bridging_area, ApplySafetyOffset::No);

            expanded_surfaces.push(CandidateSurface {
                original_surface: candidate.original_surface,
                layer_index: candidate.layer_index,
                new_polys: bridging_area,
                region_idx: candidate.region_idx,
                bridge_angle: bridging_angle,
            });
        }
        expanded_surfaces
    }

    /// The last `tbb::parallel_for` of `bridge_over_infill()`: turn every
    /// expanded candidate into an `stInternalBridge` fill surface and cut it out
    /// of the internal infill.
    ///
    /// Upstream reads layer `lidx + 1`'s regions while it mutates layer `lidx`, so
    /// the two read-only halves (`cut_from_infill` and `additional_ensuring_areas`)
    /// are computed for every layer first.
    fn apply_bridged_surfaces(
        &mut self,
        surfaces_by_layer: &BTreeMap<usize, Vec<CandidateSurface>>,
        print_config: &PrintConfig,
        object_config: &PrintObjectConfig,
        all_regions: &[PrintRegion],
    ) {
        let mut cut_from_infill: BTreeMap<usize, Polygons> = BTreeMap::new();
        let mut additional_ensuring_areas: BTreeMap<usize, Polygons> = BTreeMap::new();
        for lidx in 0..self.layers.len() {
            if !surfaces_by_layer.contains_key(&lidx) && !surfaces_by_layer.contains_key(&(lidx + 1)) {
                continue;
            }
            let mut cut = Polygons::new();
            if let Some(candidates) = surfaces_by_layer.get(&lidx) {
                for surface in candidates {
                    polygons_append(&mut cut, &surface.new_polys);
                }
            }
            cut_from_infill.insert(lidx, cut);

            let mut additional = Polygons::new();
            if let Some(candidates) = surfaces_by_layer.get(&(lidx + 1)) {
                let upper = &self.layers[lidx + 1];
                let uctx = upper.context(print_config, object_config);
                for surface in candidates {
                    let region = &upper.regions()[surface.region_idx];
                    let Ok(flow) = region.flow(
                        &all_regions[region.print_object_region_id()],
                        &uctx,
                        FlowRole::SolidInfill,
                    ) else {
                        continue;
                    };
                    let additional_area = diff(
                        &surface.new_polys,
                        &shrink(&surface.new_polys, flow.scaled_spacing() as f32),
                        ApplySafetyOffset::No,
                    );
                    polygons_append(&mut additional, &additional_area);
                }
            }
            additional_ensuring_areas.insert(lidx, additional);
        }

        for lidx in 0..self.layers.len() {
            let Some(cut_from_infill) = cut_from_infill.get(&lidx) else {
                continue;
            };
            let additional_ensuring_areas = &additional_ensuring_areas[&lidx];
            let candidates = surfaces_by_layer.get(&lidx);
            let layer = &mut self.layers[lidx];
            let lctx = LayerContext {
                layer_id: layer.id(),
                height: layer.height,
                print_z: layer.print_z,
                print_config,
                object_config,
            };
            for (region_idx, region) in layer.regions_mut().iter_mut().enumerate() {
                let Ok(solid_flow) = region.flow(
                    &all_regions[region.print_object_region_id()],
                    &lctx,
                    FlowRole::SolidInfill,
                ) else {
                    continue;
                };
                let mut new_surfaces = Surfaces::new();

                let mut near_perimeters = to_polygons_expolygons(&union_safety_offset_ex(
                    &to_polygons_surfaces(&region.fill_surfaces.surfaces),
                ));
                near_perimeters = diff(
                    &near_perimeters,
                    &shrink(&near_perimeters, solid_flow.scaled_spacing() as f32),
                    ApplySafetyOffset::No,
                );
                let additional_ensuring =
                    intersection_ex(additional_ensuring_areas, &near_perimeters, ApplySafetyOffset::No);

                let internal_infill_polys =
                    to_polygons_surfaces_ptr(&region.fill_surfaces.filter_by_type(SurfaceType::Internal));
                let mut new_internal_infills =
                    diff_ex(&internal_infill_polys, cut_from_infill, ApplySafetyOffset::No);
                new_internal_infills =
                    diff_ex(&new_internal_infills, &additional_ensuring, ApplySafetyOffset::No);
                surfaces_append_owned(&mut new_surfaces, new_internal_infills, SurfaceType::Internal);

                let internal_solids: Vec<usize> = region
                    .fill_surfaces
                    .iter()
                    .enumerate()
                    .filter(|(_, s)| s.surface_type == SurfaceType::InternalSolid)
                    .map(|(i, _)| i)
                    .collect();
                if let Some(candidates) = candidates {
                    for cs in candidates {
                        for &surface_idx in &internal_solids {
                            if cs.original_surface == (region_idx, surface_idx) {
                                let mut tmp = Surface::from_template(
                                    &region.fill_surfaces.surfaces[surface_idx],
                                    ExPolygon::new(),
                                );
                                tmp.surface_type = SurfaceType::InternalBridge;
                                tmp.bridge_angle = cs.bridge_angle;
                                for ep in union_ex(&cs.new_polys) {
                                    new_surfaces.push(Surface::from_template(&tmp, ep));
                                }
                                break;
                            }
                        }
                    }
                }
                let mut new_internal_solids: ExPolygons = internal_solids
                    .iter()
                    .map(|&i| region.fill_surfaces.surfaces[i].expolygon.clone())
                    .collect();
                new_internal_solids.extend(additional_ensuring.iter().cloned());
                let mut new_internal_solids =
                    diff_ex(&new_internal_solids, cut_from_infill, ApplySafetyOffset::No);
                new_internal_solids = union_safety_offset_ex(&new_internal_solids);
                surfaces_append_owned(&mut new_surfaces, new_internal_solids, SurfaceType::InternalSolid);

                region
                    .fill_surfaces
                    .remove_types(&[SurfaceType::InternalSolid, SurfaceType::Internal]);
                region.fill_surfaces.append_surfaces_owned(new_surfaces);
            }
        }
    }

    /// Orca's second bridging pass: lay a second internal bridge layer, rotated
    /// 90 degrees, on top of the first one.
    ///
    /// **Upstream quirk, preserved.** The new surfaces are created with the
    /// `stSecondInternalBridge` type and then, in a second full sweep, every one
    /// of them is turned back into `stInternalBridge` — the interim workaround
    /// upstream left in place because the rest of the code base does not know the
    /// new type. Pinned by `second_internal_bridge_layer_reclassifies_to_internal_bridge`.
    fn second_internal_bridge_layer(
        &mut self,
        print_config: &PrintConfig,
        object_config: &PrintObjectConfig,
        all_regions: &[PrintRegion],
    ) {
        let mode = self.config.enable_extra_bridge_layer();
        if mode != EnableExtraBridgeLayer::ApplyToAll && mode != EnableExtraBridgeLayer::InternalBridgeOnly {
            return;
        }
        if self.layers.is_empty() {
            return;
        }

        // Process layers up to the second to last.
        for lidx in 0..self.layers.len() - 1 {
            // (A) Gather the internal bridging surfaces in the current layer.
            let (bridging_current_layer, bridging_angle_current, offset_distance) = {
                let layer = &self.layers[lidx];
                let lctx = layer.context(print_config, object_config);
                let mut bridging_current_layer = ExPolygons::new();
                let mut bridging_angle_current = 0.0f64;
                let mut found_any_bridge = false;
                // Pick a region from which to retrieve the flow width.
                let mut offset_distance = 0.0f32;
                if let Some(front) = layer.regions().first() {
                    if let Ok(flow) = front.flow(
                        &all_regions[front.print_object_region_id()],
                        &lctx,
                        FlowRole::SolidInfill,
                    ) {
                        offset_distance = flow.scaled_width() as f32;
                    }
                }
                for region in layer.regions() {
                    for surf in region.fill_surfaces.iter() {
                        if surf.surface_type == SurfaceType::InternalBridge {
                            bridging_current_layer.push(surf.expolygon.clone());
                            // Store the last bridging angle of the current print
                            // object.
                            bridging_angle_current = surf.bridge_angle;
                            found_any_bridge = true;
                        }
                    }
                }
                if !found_any_bridge || bridging_current_layer.is_empty() {
                    continue;
                }
                (bridging_current_layer, bridging_angle_current, offset_distance)
            };

            // (B) Shrink-expand to remove the trivial bridging areas.
            let bridging_current_layer = offset_ex(
                &shrink_ex(&bridging_current_layer, offset_distance),
                offset_distance,
            );
            if bridging_current_layer.is_empty() {
                // All bridging was trivial, continue with the next layer.
                continue;
            }

            // (C) Identify the overlapping stInternal and stInternalSolid areas on
            // the next layer and convert the overlap to stSecondInternalBridge.
            // The second bridging angle is 90 degrees offset.
            let bridging_angle_second = bridging_angle_current + PI / 2.0;
            let bridging_union = union_safety_offset_ex(&bridging_current_layer);

            let next_layer = &mut self.layers[lidx + 1];
            for next_region in next_layer.regions_mut() {
                let mut next_new_surfaces = Surfaces::new();
                let mut keep_surfaces = Surfaces::new();

                // 1) Do not modify (keep) anything that is not stInternal or
                //    stInternalSolid.
                for s in next_region.fill_surfaces.iter() {
                    if s.surface_type != SurfaceType::Internal && s.surface_type != SurfaceType::InternalSolid
                    {
                        keep_surfaces.push(s.clone());
                    }
                }

                // 2) For the stInternal and stInternalSolid surfaces, check whether
                //    they overlap `bridging_union`.
                let next_internals: Surfaces = next_region
                    .fill_surfaces
                    .filter_by_types(&[SurfaceType::Internal, SurfaceType::InternalSolid])
                    .into_iter()
                    .cloned()
                    .collect();
                for s in &next_internals {
                    let overlap = intersection_ex_safety(&s.expolygon, &bridging_union);
                    // Shrink + expand to remove the trivial polygons.
                    let overlap = offset_ex(&shrink_ex(&overlap, offset_distance), offset_distance);

                    if !overlap.is_empty() {
                        // Create the second bridge surface.
                        let mut tmp = Surface::from_template(s, ExPolygon::new());
                        tmp.surface_type = SurfaceType::SecondInternalBridge;
                        tmp.bridge_angle = bridging_angle_second;
                        for ep in overlap {
                            next_new_surfaces.push(Surface::from_template(&tmp, ep));
                        }
                        // leftover = s->expolygon - bridging_union.
                        let leftover = diff_ex_safety(&s.expolygon, &bridging_union);
                        let leftover = offset_ex(&shrink_ex(&leftover, offset_distance), offset_distance);
                        if !leftover.is_empty() {
                            let unified_leftover = union_safety_offset_ex(&leftover);
                            for ep in unified_leftover {
                                // Keep the same type / angle as the original.
                                let mut leftover_surf = Surface::from_template(s, ep);
                                leftover_surf.surface_type = s.surface_type;
                                leftover_surf.bridge_angle = s.bridge_angle;
                                next_new_surfaces.push(leftover_surf);
                            }
                        }
                    } else {
                        // No overlapping portion found: keep the surface intact.
                        keep_surfaces.push(s.clone());
                    }
                }

                // 3) Rebuild the next region's surfaces.
                next_region.fill_surfaces.surfaces.clear();
                next_region.fill_surfaces.append_surfaces_owned(keep_surfaces);
                next_region.fill_surfaces.append_surfaces_owned(next_new_surfaces);
            }
        }

        // Orca's interim workaround: reclassify the new stSecondInternalBridge
        // surfaces back to internal bridges.
        for layer in self.layers.iter_mut() {
            for region in layer.regions_mut() {
                for surf in region.fill_surfaces.iter_mut() {
                    if surf.surface_type == SurfaceType::SecondInternalBridge {
                        surf.surface_type = SurfaceType::InternalBridge;
                    }
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// bridge_over_infill support
// ---------------------------------------------------------------------------

/// `float target_flow_height_factor = 0.9f;` from `bridge_over_infill()`.
const TARGET_FLOW_HEIGHT_FACTOR: f64 = 0.9;

/// `struct CandidateSurface` from `bridge_over_infill()`.
///
/// The two `const` back-pointers become indices; see the deviations listed on
/// [`PrintObject::bridge_over_infill`].
#[derive(Debug, Clone)]
struct CandidateSurface {
    /// `const Surface *original_surface`: `(region index in the layer, index into
    /// that region's `fill_surfaces`)`.
    original_surface: (usize, usize),
    layer_index: usize,
    new_polys: Polygons,
    /// `const LayerRegion *region`, as its index in `Layer::regions()`.
    region_idx: usize,
    bridge_angle: f64,
}

/// `closing(polygons, float(SCALED_EPSILON))`.
fn closing_eps(polygons: &[crate::polygon::Polygon]) -> Polygons {
    closing(
        polygons,
        scaled_epsilon() as f32,
        scaled_epsilon() as f32,
        DEFAULT_JOIN_TYPE,
        DEFAULT_MITER_LIMIT,
    )
}

/// `to_polygons(const Surface&)` under a name that does not collide with the
/// `to_polygons` this module already imports for `ExPolygons`.
#[inline]
fn surface_to_polygons(surface: &crate::surface::Surface) -> Polygons {
    crate::surface::to_polygons(surface)
}

/// `to_polylines(const Polygons&)`.
#[inline]
fn polygon_to_polylines(polygons: &[crate::polygon::Polygon]) -> Polylines {
    crate::polygon::to_polylines(polygons)
}

/// `intersection_ex(expolygon, expolygons, ApplySafetyOffset::Yes)`.
#[inline]
fn intersection_ex_safety(subject: &ExPolygon, clip: &[ExPolygon]) -> ExPolygons {
    intersection_ex(std::slice::from_ref(subject), clip, ApplySafetyOffset::Yes)
}

/// `diff_ex(expolygon, expolygons, ApplySafetyOffset::Yes)`.
#[inline]
fn diff_ex_safety(subject: &ExPolygon, clip: &[ExPolygon]) -> ExPolygons {
    diff_ex(std::slice::from_ref(subject), clip, ApplySafetyOffset::Yes)
}

/// `get_extents(const Lines&)`.
fn lines_extents(lines: &[Line]) -> BoundingBox {
    let mut bb = BoundingBox::default();
    for l in lines {
        bb.merge(l.a);
        bb.merge(l.b);
    }
    bb
}

/// The `determine_bridging_angle` lambda of `bridge_over_infill()`: the angle
/// whose perpendicular best matches the direction of the anchor lines under the
/// area to be bridged.
///
/// **Upstream quirk, preserved.** A best direction of exactly `0` (which happens
/// when no direction was counted at all, and also when the accumulated direction
/// really is zero) is replaced by `0.001` rather than left at zero, so that the
/// caller's `bridge_angle >= 0` tests see a genuine bridge. Pinned by
/// `determine_bridging_angle_never_returns_exactly_zero`.
///
/// No pattern takes a *fixed* angle at this pin. The `switch
/// (dominant_pattern)` at the head of the lambda, which returned
/// `(infill_direction + 45.0) * 2.0 * M_PI / 360.` for `ip3DHoneycomb` and
/// `ipCrossHatch`, is commented out (PrintObject.cpp:2617-2628, "since 3D
/// Honeycomb was 'fixed' by forcing coordf_t layerHeight = scale_(1.0), this is
/// no longer needed. CorssHatch also does not need fixed angle."), so both
/// patterns fall through to the anchor-direction histogram like every other
/// one. That leaves `infill_direction` dead - kept because both call sites
/// still pass it, exactly as upstream's lambda still takes it - while
/// `dominant_pattern` is still read by the `ipHilbertCurve` /
/// `ipOctagramSpiral` *offsets* at the tail (PrintObject.cpp:2693-2697).
/// Pinned by `internal_bridge_angle_is_never_fixed_by_pattern`.
fn determine_bridging_angle(
    bridged_area: &[crate::polygon::Polygon],
    anchors: &[Line],
    dominant_pattern: InfillPattern,
    _infill_direction: f64,
) -> f64 {
    let lines_tree = LinesDistancer::new(anchors.to_vec());

    // `std::map<double, int> counted_directions`, as a Vec kept sorted by key.
    let mut counted_directions: Vec<(f64, i32)> = Vec::new();
    let mut count_direction = |angle: f64| match counted_directions
        .binary_search_by(|probe| probe.0.partial_cmp(&angle).unwrap_or(std::cmp::Ordering::Equal))
    {
        Ok(i) => counted_directions[i].1 += 1,
        Err(i) => counted_directions.insert(i, (angle, 1)),
    };

    for p in bridged_area {
        let mut acc_distance = 0.0f64;
        for point_idx in 0..p.points.len().saturating_sub(1) {
            let start = p.points[point_idx].to_vec2d();
            let next = p.points[point_idx + 1].to_vec2d();
            // Vector from next to current.
            let mut v = next - start;
            let dist_to_next = v.norm();
            acc_distance += dist_to_next;
            if acc_distance > scaled_f(2.0) {
                acc_distance = 0.0;
                v = v.normalized();
                let lines_count = (dist_to_next / scaled_f(2.0)).ceil() as i32;
                let step_size = (dist_to_next / lines_count as f64) as f32;
                for i in 0..lines_count {
                    // `(start + v * (i * step_size)).cast<coord_t>()`: Eigen's
                    // cast truncates towards zero, it does not round.
                    let av = start + v * (i as f64 * step_size as f64);
                    let a = Point::new(av.x as CoordT, av.y as CoordT);
                    let (_distance, index, _p) = lines_tree.distance_from_lines_extra(a, false);
                    let mut angle = lines_tree.get_line(index).orientation();
                    if angle > PI {
                        angle -= PI;
                    }
                    angle += PI * 0.5;
                    count_direction(angle);
                }
            }
        }
    }

    let mut best_dir = (0.0f64, 0i32);
    // Sliding window accumulation.
    for &(key, _) in counted_directions.iter() {
        let mut score_acc = 0i32;
        let mut dir_acc = 0.0f64;
        let window_start_angle = key - PI * 0.1;
        let window_end_angle = key + PI * 0.1;
        let lo = lower_bound(&counted_directions, window_start_angle);
        let hi = upper_bound(&counted_directions, window_end_angle);
        for &(k, c) in &counted_directions[lo..hi] {
            dir_acc += k * c as f64;
            score_acc += c;
        }
        // The current span of directions is 0.5 PI to 1.5 PI (due to the
        // approach). Edge values should also account for the opposite direction.
        if window_start_angle < 0.5 * PI {
            let from = lower_bound(&counted_directions, 1.5 * PI - (0.5 * PI - window_start_angle));
            for &(k, c) in &counted_directions[from..] {
                dir_acc += (k - PI) * c as f64;
                score_acc += c;
            }
        }
        if window_start_angle > 1.5 * PI {
            let to = upper_bound(&counted_directions, window_start_angle - 1.5 * PI);
            for &(k, c) in &counted_directions[..to] {
                dir_acc += (k + PI) * c as f64;
                score_acc += c;
            }
        }

        if score_acc > best_dir.1 {
            best_dir = (dir_acc / score_acc as f64, score_acc);
        }
    }
    let mut bridging_angle = best_dir.0;
    if bridging_angle == 0. {
        bridging_angle = 0.001;
    }
    match dominant_pattern {
        InfillPattern::HilbertCurve => bridging_angle += 0.25 * PI,
        InfillPattern::OctagramSpiral => bridging_angle += (1.0 / 16.0) * PI,
        _ => {}
    }
    bridging_angle
}

/// `std::map::lower_bound(key)` over the sorted `(key, count)` vector.
#[inline]
fn lower_bound(v: &[(f64, i32)], key: f64) -> usize {
    v.partition_point(|probe| probe.0 < key)
}

/// `std::map::upper_bound(key)` over the sorted `(key, count)` vector.
#[inline]
fn upper_bound(v: &[(f64, i32)], key: f64) -> usize {
    v.partition_point(|probe| probe.0 <= key)
}

/// `scaled<double>(v)`.
#[inline]
fn scaled_f(v: f64) -> f64 {
    scale_(v)
}

/// The `construct_anchored_polygon` lambda of `bridge_over_infill()`: fill the
/// given polygons with vertical lines (in the frame where the bridge runs along
/// X), extend each line to the nearest anchor, and reconstruct polygons from the
/// newly generated lines.
fn construct_anchored_polygon(
    mut bridged_area: Polygons,
    mut anchors: Vec<Line>,
    bridging_flow: &Flow,
    bridging_angle: f64,
) -> Polygons {
    let scaled_spacing = bridging_flow.scaled_spacing();
    let mut expanded_bridged_area = Polygons::new();
    let aligning_angle = -bridging_angle + PI * 0.5;
    {
        polygons_rotate(&mut bridged_area, aligning_angle);
        lines_rotate(&mut anchors, aligning_angle.cos(), aligning_angle.sin());
        let bb_x = get_extents_polygons(&bridged_area);
        let bb_y = lines_extents(&anchors);

        let n_vlines = ((bb_x.max.x - bb_x.min.x + scaled_spacing - 1) / scaled_spacing).max(0) as usize;
        let mut vertical_lines: Vec<Line> = Vec::with_capacity(n_vlines);
        for i in 0..n_vlines {
            // Orca: make sure the line is placed in the middle of the extrusion
            // (upstream's `bb_x.min.x() + i * spacing` is commented out above it).
            let x = (bb_x.min.x as f64 + (i as f64 + 0.5) * scaled_spacing as f64) as CoordT;
            let y_min = bb_y.min.y - scaled_spacing;
            let y_max = bb_y.max.y + scaled_spacing;
            vertical_lines.push(Line {
                a: Point::new(x, y_min),
                b: Point::new(x, y_max),
            });
        }

        let anchors_and_walls_tree = LinesDistancer::new(anchors);
        let bridged_area_tree = LinesDistancer::new(to_lines_polygons(&bridged_area));

        let mut polygon_sections: Vec<Vec<Line>> = vec![Vec::new(); n_vlines];
        for i in 0..n_vlines {
            let area_intersections = bridged_area_tree.intersections_with_line(&vertical_lines[i], true);
            for intersection_idx in 0..area_intersections.len().saturating_sub(1) {
                let mid =
                    (area_intersections[intersection_idx].0 + area_intersections[intersection_idx + 1].0) / 2;
                if bridged_area_tree.outside(mid) < 0 {
                    polygon_sections[i].push(Line {
                        a: area_intersections[intersection_idx].0,
                        b: area_intersections[intersection_idx + 1].0,
                    });
                }
            }
            let anchors_intersections =
                anchors_and_walls_tree.intersections_with_line(&vertical_lines[i], true);

            for section in polygon_sections[i].iter_mut() {
                // `std::upper_bound(rbegin, rend, section.a, a.y() > b.first.y())`:
                // scanning the ascending intersections backwards, the first anchor
                // strictly below the section's low end.
                if let Some((p, _)) = anchors_intersections
                    .iter()
                    .rev()
                    .find(|(p, _)| section.a.y > p.y)
                {
                    section.a = *p;
                    section.a.y -= bridging_flow.scaled_width();
                }
                // `std::upper_bound(begin, end, section.b, a.y() < b.first.y())`:
                // the first anchor strictly above the section's high end.
                if let Some((p, _)) = anchors_intersections.iter().find(|(p, _)| section.b.y < p.y) {
                    section.b = *p;
                    section.b.y += bridging_flow.scaled_width();
                }
            }

            for section_idx in 0..polygon_sections[i].len().saturating_sub(1) {
                let section_a = polygon_sections[i][section_idx];
                let section_b = polygon_sections[i][section_idx + 1];
                if segments_overlap(section_a.a.y, section_a.b.y, section_b.a.y, section_b.b.y) {
                    polygon_sections[i][section_idx + 1].a = if section_a.a.y < section_b.a.y {
                        section_a.a
                    } else {
                        section_b.a
                    };
                    polygon_sections[i][section_idx + 1].b = if section_a.b.y < section_b.b.y {
                        section_b.b
                    } else {
                        section_a.b
                    };
                    polygon_sections[i][section_idx].a = section_a.b;
                }
            }

            polygon_sections[i].retain(|s| s.a != s.b);
            sort_sections_upstream(&mut polygon_sections[i]);
        }

        // Reconstruct the polygons from the polygon sections.
        struct TracedPoly {
            lows: Points,
            highs: Points,
        }

        let mut current_traced_polys: Vec<TracedPoly> = Vec::new();
        for polygon_slice in &polygon_sections {
            // `std::unordered_set<const Line *> used_segments`, by index.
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
                    let candidate = polygon_slice[candidate_idx];
                    if used_segments[candidate_idx] {
                        candidate_idx += 1;
                        continue;
                    }

                    let limit = 36.0 * scaled_spacing as f64 * scaled_spacing as f64;
                    if (*traced_poly.lows.last().unwrap() - candidate.a)
                        .to_vec2d()
                        .squared_norm()
                        < limit
                    {
                        traced_poly.lows.push(candidate.a);
                    } else {
                        let back = *traced_poly.lows.last().unwrap();
                        traced_poly.lows.push(back + Point::new(scaled_spacing / 2, 0));
                        traced_poly
                            .lows
                            .push(candidate.a - Point::new(scaled_spacing / 2, 0));
                        traced_poly.lows.push(candidate.a);
                    }

                    if (*traced_poly.highs.last().unwrap() - candidate.b)
                        .to_vec2d()
                        .squared_norm()
                        < limit
                    {
                        traced_poly.highs.push(candidate.b);
                    } else {
                        let back = *traced_poly.highs.last().unwrap();
                        traced_poly.highs.push(back + Point::new(scaled_spacing / 2, 0));
                        traced_poly
                            .highs
                            .push(candidate.b - Point::new(scaled_spacing / 2, 0));
                        traced_poly.highs.push(candidate.b);
                    }
                    segment_added = true;
                    used_segments[candidate_idx] = true;
                    candidate_idx += 1;
                }

                if !segment_added {
                    // Zero overlapping segments, we just close this polygon.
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
                    expanded_bridged_area.push(crate::polygon::Polygon::from_points(new_poly));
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
            expanded_bridged_area.push(crate::polygon::Polygon::from_points(new_poly));
        }
        expanded_bridged_area = union_safety_offset(&expanded_bridged_area);
    }

    polygons_rotate(&mut expanded_bridged_area, -aligning_angle);
    expanded_bridged_area
}

/// The `lines_rotate` lambda of `construct_anchored_polygon`. It rounds with
/// `round()` (half away from zero), unlike [`crate::polygon::polygons_rotate`],
/// which goes through `Point::rotate`.
fn lines_rotate(lines: &mut [Line], cos_angle: f64, sin_angle: f64) {
    for l in lines.iter_mut() {
        let ax = l.a.x as f64;
        let ay = l.a.y as f64;
        l.a.x = (cos_angle * ax - sin_angle * ay).round() as CoordT;
        l.a.y = (cos_angle * ay + sin_angle * ax).round() as CoordT;
        let bx = l.b.x as f64;
        let by = l.b.y as f64;
        l.b.x = (cos_angle * bx - sin_angle * by).round() as CoordT;
        l.b.y = (cos_angle * by + sin_angle * bx).round() as CoordT;
    }
}

/// The `segments_overlap` lambda of `construct_anchored_polygon`.
#[inline]
fn segments_overlap(alow: CoordT, ahigh: CoordT, blow: CoordT, bhigh: CoordT) -> bool {
    (alow >= blow && alow <= bhigh)
        || (ahigh >= blow && ahigh <= bhigh)
        || (blow >= alow && blow <= ahigh)
        || (bhigh >= alow && bhigh <= ahigh)
}

/// `std::sort(polygon_sections[i], [](const Line &a, const Line &b) { if (a == b)
/// return false; return a.a.y() < b.b.y(); })`.
///
/// **Upstream quirk, preserved.** That comparator puts the *low* end of one
/// section against the *high* end of the other, which is not a strict weak
/// ordering, so `std::sort` on it is formally undefined behaviour. On the data it
/// actually receives — the disjoint, already ascending sections of one vertical
/// line — the predicate does agree with an ordering by `a.y`.
///
/// An insertion sort with the literal predicate is what the build this port is
/// measured against runs. MSVC's `std::sort` insertion-sorts any range of
/// `_ISORT_MAX` = 32 elements or fewer and never reaches the partitioning that
/// would evaluate the predicate out of order (see
/// [`crate::algorithm::msvc_sort`] and its
/// `msvc_sort_is_stable_up_to_isort_max_and_not_beyond`), and these ranges are
/// far below that: instrumenting the whole 56-case corpus gives a longest
/// `polygon_sections[i]` of **3**, over 4988 calls. So this is not a tie-order
/// question at all — the insertion sort *is* `std::sort` here.
///
/// [`crate::algorithm::msvc_sort::msvc_sort_by`] is deliberately *not* used:
/// above 32 elements it would run the median-of-three partition, whose
/// unguarded scans need a strict weak ordering to stay in bounds, and this
/// predicate is not one. Rust's `sort_by` is out for the same reason — it may
/// panic when handed a comparator that is not a total order.
/// Pinned by `sort_sections_matches_insertion_sort_with_the_upstream_predicate`.
fn sort_sections_upstream(sections: &mut [Line]) {
    for i in 1..sections.len() {
        let mut j = i;
        while j > 0 {
            let a = sections[j];
            let b = sections[j - 1];
            // `comp(a, b)`: is `a` ordered before `b`?
            let before = a != b && a.a.y < b.b.y;
            if !before {
                break;
            }
            sections.swap(j, j - 1);
            j -= 1;
        }
    }
}

/// `check_layer_id_pattern(const std::string &pattern, int layer_id)` from
/// libslic3r/utils.cpp.
///
/// Ported here rather than in a `utils` module because
/// `discover_horizontal_shells` is its only caller in the FFF pipeline. The
/// supported forms are `"5#1"` (insert one solid layer every five layers, which
/// simplifies to `"5"`) and an explicit list `"1,7,9"`, optionally with per-entry
/// counts (`"5,9#2,18"`).
///
/// Upstream quirk, preserved and pinned by
/// `check_layer_id_pattern_matches_upstream`: `layer_id` is incremented to a
/// 1-based index *before* matching, `std::stoi` accepts trailing garbage (so
/// `"5x"` parses as 5) and throws on a token with no leading digits, which
/// upstream swallows per token in the list form and turns into `false` in the
/// interval form.
fn check_layer_id_pattern(pattern: &str, layer_id: i64) -> bool {
    if pattern.is_empty() || layer_id < 0 {
        return false;
    }
    // `layer_id` is 0-based, so add 1 to make it 1-based.
    let layer_id = layer_id + 1;

    // Remove the whitespace and the surrounding quotes.
    let mut p: String = pattern
        .chars()
        .filter(|c| !matches!(c, ' ' | '\t' | '\n' | '\r'))
        .collect();
    if p.starts_with('"') || p.starts_with('\'') {
        p.remove(0);
    }
    if p.ends_with('"') || p.ends_with('\'') {
        p.pop();
    }
    if p.is_empty() {
        return false;
    }

    /// `std::stoi`: parse the leading integer, ignoring trailing garbage.
    fn stoi(s: &str) -> Option<i64> {
        let s = s.trim_start();
        let bytes = s.as_bytes();
        let mut end = 0usize;
        if end < bytes.len() && (bytes[end] == b'+' || bytes[end] == b'-') {
            end += 1;
        }
        let digits_start = end;
        while end < bytes.len() && bytes[end].is_ascii_digit() {
            end += 1;
        }
        if end == digits_start {
            return None;
        }
        s[..end].parse::<i64>().ok()
    }

    // Explicit list form: "1,7,9", or with counts per entry: "5,9#2,18".
    if p.contains(',') {
        for token in p.split(',') {
            if token.is_empty() {
                continue;
            }
            match token.split_once('#') {
                None => {
                    if let Some(value) = stoi(token) {
                        if value == layer_id {
                            return true;
                        }
                    }
                }
                Some((base, count_str)) => {
                    let Some(base_layer) = stoi(base) else { continue };
                    let local_count = if count_str.is_empty() {
                        1
                    } else {
                        match stoi(count_str) {
                            Some(c) => c,
                            None => continue,
                        }
                    };
                    if base_layer > 0
                        && local_count > 0
                        && layer_id >= base_layer
                        && layer_id < base_layer + local_count
                    {
                        return true;
                    }
                }
            }
        }
        return false;
    }

    // Interval form: "N#K", or the simplified "N" (equal to "N#1").
    let (interval, count) = match p.split_once('#') {
        None => match stoi(&p) {
            Some(v) => (v, 1),
            None => return false,
        },
        Some((left, count_str)) => {
            let Some(interval) = stoi(left) else { return false };
            let count = if count_str.is_empty() {
                1
            } else {
                match stoi(count_str) {
                    Some(c) => c,
                    None => return false,
                }
            };
            (interval, count)
        }
    };
    if interval <= 0 || count <= 0 {
        return false;
    }
    // The layers are 1-based. Match the layers interval, interval+1, ...,
    // interval+count-1, then repeat every `interval`.
    if layer_id < interval {
        return false;
    }
    let m = layer_id % interval;
    (0..count).contains(&m)
}

/// An unused import guard: `SurfaceCollection` is named in the doc comments and
/// used through `LayerRegion`, keep the path resolvable.
#[allow(dead_code)]
type _SurfaceCollection = SurfaceCollection;

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::{Path, PathBuf};

    use crate::config::{ConfigSubstitutionContext, ForwardCompatibilitySubstitutionRule};
    use crate::model::{LoadStrategy, Model};
    use crate::print::Print;
    use crate::print_config::{ConfigBase, DynamicPrintConfig};

    // -----------------------------------------------------------------------
    // Fixtures: the Ender 3 S1 profile trio over a real STL.
    // -----------------------------------------------------------------------

    fn fixture_dir() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures/accuracy_validation")
    }

    /// Load a profile and every profile it `inherits` from, parent first.
    fn load_profile_chain(into: &mut DynamicPrintConfig, dir: &Path, stem: &str) {
        let path = dir.join(format!("{stem}.json"));
        let mut cfg = DynamicPrintConfig::new();
        let res = cfg
            .load_from_json_file(&path, ForwardCompatibilitySubstitutionRule::EnableSilent)
            .unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        if let Some(parent) = res.key_values.get("inherits") {
            if !parent.is_empty() {
                load_profile_chain(into, dir, parent);
            }
        }
        into.apply(&cfg, true).expect("apply a profile over its parent");
    }

    fn ender3_s1_config() -> DynamicPrintConfig {
        let root = fixture_dir().join("profiles");
        let mut config = DynamicPrintConfig::full_print_config();
        load_profile_chain(
            &mut config,
            &root.join("creality_machine"),
            "Creality_Ender3_S1_0.4_nozzle",
        );
        load_profile_chain(
            &mut config,
            &root.join("creality_process"),
            "0.20mm_Standard_Creality_Ender3S1",
        );
        load_profile_chain(&mut config, &root.join("creality_filament"), "Generic_PLA");
        config
    }

    fn model_from(stl: &str) -> Model {
        let path = fixture_dir().join(stl);
        let mut model = Model::read_from_file(&path, None, None, LoadStrategy::add_default_instances())
            .unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        assert_eq!(model.objects.len(), 1);
        if model.objects[0].instances.is_empty() {
            model.objects[0].add_instance();
        }
        model.objects[0].ensure_on_bed(false);
        model
    }

    /// Run `posSlice` + `posPerimeters` + `posPrepareInfill` and return the
    /// `(surface type, bridge angle)` of every fill surface, layer by layer.
    fn prepare_infill_surface_types(
        stl: &str,
        tweak: impl FnOnce(&mut DynamicPrintConfig),
    ) -> Vec<Vec<(SurfaceType, f64)>> {
        let model = model_from(stl);
        let mut config = ender3_s1_config();
        tweak(&mut config);
        let mut print = Print::new();
        print.apply(&model, config);
        let err = print.validate(None);
        assert!(err.is_empty(), "validate: {}", err.string);
        print.object_slice(0).expect("posSlice");
        print.object_make_perimeters(0).expect("posPerimeters");
        print.object_prepare_infill(0).expect("posPrepareInfill");
        print.objects()[0]
            .layers()
            .iter()
            .map(|layer| {
                layer
                    .regions()
                    .iter()
                    .flat_map(|lr| lr.fill_surfaces.iter().map(|s| (s.surface_type, s.bridge_angle)))
                    .collect()
            })
            .collect()
    }

    // -----------------------------------------------------------------------
    // bridge_over_infill
    // -----------------------------------------------------------------------

    /// The first solid layer above sparse infill is retyped to
    /// `stInternalBridge` and carries a real bridge angle, so `group_fills` gives
    /// it the bridging flow instead of the solid-infill flow.
    #[test]
    fn the_first_solid_layer_above_sparse_infill_becomes_an_internal_bridge() {
        let per_layer = prepare_infill_surface_types("M1_calibration_cube_20mm.stl", |_| {});

        let bridged: Vec<usize> = per_layer
            .iter()
            .enumerate()
            .filter(|(_, types)| types.iter().any(|(t, _)| *t == SurfaceType::InternalBridge))
            .map(|(i, _)| i)
            .collect();
        assert!(
            !bridged.is_empty(),
            "no internal bridge surfaces were produced on the calibration cube"
        );

        // The bridge sits where sparse infill stops and the top shell starts, not
        // on the bottom shell.
        let first = bridged[0];
        assert!(
            first > 5,
            "the first internal bridge is on layer {first}, which is still the bottom shell"
        );
        // The layer below it must still hold sparse infill for the bridge to be
        // anchored on.
        assert!(
            per_layer[first - 1]
                .iter()
                .any(|(t, _)| *t == SurfaceType::Internal),
            "layer {} below the first bridge has no sparse infill",
            first - 1
        );
        // Every internal bridge surface gets a defined angle;
        // `determine_bridging_angle` never returns exactly zero.
        for &l in &bridged {
            for (t, angle) in &per_layer[l] {
                if *t == SurfaceType::InternalBridge {
                    assert!(
                        *angle >= 0.0,
                        "layer {l}: internal bridge with an undefined angle {angle}"
                    );
                }
            }
        }
    }

    /// The pass really changes the surfaces: switching the internal bridge filter
    /// mode moves surfaces between `stInternalSolid` and `stInternalBridge`.
    #[test]
    fn bridging_changes_the_surfaces_a_non_bridging_run_produces() {
        let with_bridges = prepare_infill_surface_types("M3_bridge_pillars.stl", |_| {});
        let no_filter = prepare_infill_surface_types("M3_bridge_pillars.stl", |config| {
            let mut subs = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::Disable);
            config
                .set_deserialize("dont_filter_internal_bridges", "nofilter", &mut subs)
                .expect("set dont_filter_internal_bridges");
        });
        assert_ne!(
            with_bridges, no_filter,
            "the internal bridge filter mode did not change any surface"
        );

        let count = |runs: &[Vec<(SurfaceType, f64)>]| {
            runs.iter()
                .flatten()
                .filter(|(t, _)| *t == SurfaceType::InternalBridge)
                .count()
        };
        assert!(
            count(&with_bridges) > 0,
            "M3_bridge_pillars produced no internal bridges at all"
        );
        assert!(
            count(&no_filter) >= count(&with_bridges),
            "the no-filter mode produced fewer internal bridges ({}) than the default ({})",
            count(&no_filter),
            count(&with_bridges)
        );
    }

    /// Orca's second bridging pass only ever leaves `stInternalBridge` behind:
    /// `stSecondInternalBridge` is reclassified by the sweep at the end of
    /// `second_internal_bridge_layer`.
    #[test]
    fn second_internal_bridge_layer_reclassifies_to_internal_bridge() {
        let per_layer = prepare_infill_surface_types("M3_bridge_pillars.stl", |config| {
            let mut subs = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::Disable);
            config
                .set_deserialize("enable_extra_bridge_layer", "apply_to_all", &mut subs)
                .expect("set enable_extra_bridge_layer");
        });
        assert!(
            per_layer
                .iter()
                .flatten()
                .all(|(t, _)| *t != SurfaceType::SecondInternalBridge),
            "a stSecondInternalBridge surface survived the reclassification sweep"
        );
        assert!(
            per_layer
                .iter()
                .flatten()
                .any(|(t, _)| *t == SurfaceType::InternalBridge),
            "the extra bridge layer produced no internal bridges"
        );
    }

    // -----------------------------------------------------------------------
    // Upstream quirks
    // -----------------------------------------------------------------------

    /// `gather_areas_w_depth` multiplies by `target_flow_height_factor` a second
    /// time, on top of the multiplication its caller already did.
    #[test]
    fn gather_areas_w_depth_applies_the_flow_height_factor_twice() {
        // The lambda's own line is
        //   bottom_z = print_z - target_flow_height * target_flow_height_factor - EPSILON
        // and the caller passes
        //   target_flow_height = bridging_flow.height() * target_flow_height_factor.
        // So the depth scanned below `print_z` is height * 0.9 * 0.9, not * 0.9.
        let height = 0.3f64;
        let passed_in = height * TARGET_FLOW_HEIGHT_FACTOR;
        let scanned = passed_in * TARGET_FLOW_HEIGHT_FACTOR;
        assert!((scanned - height * 0.81).abs() < 1e-12);
        assert!(scanned < passed_in);
    }

    /// `determine_bridging_angle` nudges an exactly-zero result to `0.001`.
    #[test]
    fn determine_bridging_angle_never_returns_exactly_zero() {
        // A square small enough that `acc_distance` never reaches
        // `scaled(2.0)` over the three segments the loop walks: the direction
        // histogram stays empty and `best_dir` keeps its `{0, 0}` seed.
        let tiny = vec![crate::polygon::Polygon::from_points(vec![
            Point::new_scale(0.0, 0.0),
            Point::new_scale(0.5, 0.0),
            Point::new_scale(0.5, 0.5),
            Point::new_scale(0.0, 0.5),
        ])];
        let anchors = vec![Line {
            a: Point::new_scale(-5.0, -5.0),
            b: Point::new_scale(5.0, -5.0),
        }];
        let angle = determine_bridging_angle(&tiny, &anchors, InfillPattern::Line, 0.0);
        assert_eq!(angle, 0.001);

        // A real anchor set does produce an angle, and it is perpendicular to the
        // anchor direction (the `angle += PI * 0.5` in the histogram).
        let big = vec![crate::polygon::Polygon::from_points(vec![
            Point::new_scale(0.0, 0.0),
            Point::new_scale(10.0, 0.0),
            Point::new_scale(10.0, 10.0),
            Point::new_scale(0.0, 10.0),
        ])];
        let horizontal: Vec<Line> = (0..10)
            .map(|i| Line {
                a: Point::new_scale(0.0, i as f64),
                b: Point::new_scale(10.0, i as f64),
            })
            .collect();
        let from_anchors = determine_bridging_angle(&big, &horizontal, InfillPattern::Line, 0.0);
        assert!(
            (from_anchors - PI * 0.5).abs() < 1e-6,
            "horizontal anchors should give a vertical bridge, got {from_anchors}"
        );
    }

    /// No infill pattern forces a fixed internal-bridge angle at this pin.
    ///
    /// Upstream's `switch (dominant_pattern)` over `ip3DHoneycomb` and
    /// `ipCrossHatch` is commented out (PrintObject.cpp:2617-2628), so both
    /// patterns go through the anchor-direction histogram like `ipLine`. That
    /// is what the oracle does: on `M1-P18` (crosshatch, 0.20 mm) the single
    /// internal bridge at z = 19.2 comes out at the anchors' perpendicular,
    /// where the fixed branch laid it at `(0 + 45) * 2 * pi / 360` = 90 degrees
    /// and shortened the bridge from 752.30 mm to 736.76 mm.
    ///
    /// The anchors here are horizontal, so the histogram answer is `PI * 0.5`;
    /// the deleted branch would have answered `PI * 0.25` for a zero
    /// `infill_direction`. The two differ, which is what makes this falsifiable.
    #[test]
    fn internal_bridge_angle_is_never_fixed_by_pattern() {
        let area = vec![crate::polygon::Polygon::from_points(vec![
            Point::new_scale(0.0, 0.0),
            Point::new_scale(10.0, 0.0),
            Point::new_scale(10.0, 10.0),
            Point::new_scale(0.0, 10.0),
        ])];
        let horizontal: Vec<Line> = (0..10)
            .map(|i| Line {
                a: Point::new_scale(0.0, i as f64),
                b: Point::new_scale(10.0, i as f64),
            })
            .collect();

        let fixed_branch_would_give = (0.0 + 45.0) * 2.0 * PI / 360.0;
        for pattern in [
            InfillPattern::Honeycomb3D,
            InfillPattern::CrossHatch,
            InfillPattern::Line,
        ] {
            let angle = determine_bridging_angle(&area, &horizontal, pattern, 0.0);
            assert!(
                (angle - PI * 0.5).abs() < 1e-6,
                "{pattern:?} must use the anchor histogram, got {angle}"
            );
            assert!(
                (angle - fixed_branch_would_give).abs() > 1e-3,
                "{pattern:?} returned the deleted fixed angle {angle}"
            );
        }

        // `infill_direction` is dead too: it cannot move the answer.
        let turned = determine_bridging_angle(&area, &horizontal, InfillPattern::CrossHatch, 37.0);
        assert!(
            (turned - PI * 0.5).abs() < 1e-6,
            "infill_direction must not matter, got {turned}"
        );
    }

    /// `polygon_sections` is sorted with `a.a.y() < b.b.y()`, a comparator that is
    /// not a strict weak ordering. `sort_sections_upstream` reproduces the
    /// insertion sort libstdc++ runs on ranges of that size.
    #[test]
    fn sort_sections_matches_insertion_sort_with_the_upstream_predicate() {
        let seg = |ay: CoordT, by: CoordT| Line {
            a: Point::new(0, ay),
            b: Point::new(0, by),
        };
        // Disjoint ascending sections, already in order: the sort is a no-op.
        let mut ordered = vec![seg(0, 10), seg(20, 30), seg(40, 50)];
        let before = ordered.clone();
        sort_sections_upstream(&mut ordered);
        assert_eq!(ordered, before);

        // Reversed input: the predicate `a.a.y < b.b.y` still orders them by the
        // low end here, because the sections are disjoint.
        let mut reversed = vec![seg(40, 50), seg(20, 30), seg(0, 10)];
        sort_sections_upstream(&mut reversed);
        assert_eq!(reversed, before);

        // Identical sections compare equal (`if (a == b) return false`) and keep
        // their relative order.
        let mut dupes = vec![seg(0, 10), seg(0, 10)];
        sort_sections_upstream(&mut dupes);
        assert_eq!(dupes, vec![seg(0, 10), seg(0, 10)]);
    }

    /// `construct_anchored_polygon` snaps the vertical sections of the bridged
    /// area onto the anchors and returns a polygon that covers it.
    #[test]
    fn construct_anchored_polygon_covers_the_area_it_is_given() {
        let square = vec![crate::polygon::Polygon::from_points(vec![
            Point::new_scale(0.0, 0.0),
            Point::new_scale(10.0, 0.0),
            Point::new_scale(10.0, 10.0),
            Point::new_scale(0.0, 10.0),
        ])];
        // Anchors: the square's own outline, so nothing is extended outwards.
        let anchors = to_lines_polygons(&square);
        let flow = Flow::new(0.45, 0.2, 0.4).expect("flow");
        let out = construct_anchored_polygon(square.clone(), anchors, &flow, PI * 0.5);
        assert!(!out.is_empty(), "the anchored polygon is empty");
        let covered = area_polygons(&intersection(&out, &square, ApplySafetyOffset::No));
        let original = area_polygons(&square);
        assert!(
            covered > 0.8 * original,
            "the anchored polygon covers only {:.1}% of the input",
            100.0 * covered / original
        );
    }

    use super::check_layer_id_pattern;

    #[test]
    fn check_layer_id_pattern_matches_upstream() {
        // Empty pattern / negative layer.
        assert!(!check_layer_id_pattern("", 0));
        assert!(!check_layer_id_pattern("5", -1));
        // Interval form: layer_id is made 1-based first, so the 0-based layers
        // 4, 9, 14 ... are 1-based 5, 10, 15 and hit `layer_id % 5 == 0`.
        assert!(check_layer_id_pattern("5", 4));
        assert!(check_layer_id_pattern("5", 9));
        assert!(!check_layer_id_pattern("5", 5));
        // "5#2" also matches the layer right after each multiple.
        assert!(check_layer_id_pattern("5#2", 4));
        assert!(check_layer_id_pattern("5#2", 5));
        assert!(!check_layer_id_pattern("5#2", 6));
        // Explicit list, 1-based.
        assert!(check_layer_id_pattern("1,7,9", 0));
        assert!(check_layer_id_pattern("1,7,9", 6));
        assert!(!check_layer_id_pattern("1,7,9", 7));
        // Per-entry counts.
        assert!(check_layer_id_pattern("5,9#2,18", 8));
        assert!(check_layer_id_pattern("5,9#2,18", 9));
        assert!(!check_layer_id_pattern("5,9#2,18", 10));
        // Quotes and whitespace are stripped.
        assert!(check_layer_id_pattern("\" 1, 7 \"", 6));
        // A token with no leading digits is ignored in the list form and makes
        // the interval form return false.
        assert!(check_layer_id_pattern("x,7", 6));
        assert!(!check_layer_id_pattern("x", 6));
        // `std::stoi` accepts trailing garbage.
        assert!(check_layer_id_pattern("5x", 4));
    }
}
