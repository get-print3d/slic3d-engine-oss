//! `PrintObject::clip_fill_surfaces()` and `PrintObject::combine_infill()` from
//! libslic3r/PrintObject.cpp (OrcaSlicer v2.3.2): the two `posPrepareInfill`
//! passes that only need geometry and the region configs.
//!
//! Both work on `LayerRegion::fill_surfaces`, which only the (still stubbed)
//! perimeter generator populates, so on today's pipeline they are reached but
//! have nothing to chew on. They are ported in full rather than stubbed because
//! neither needs a generator that is missing.

use slic3r_clipper::JoinType;

use crate::clipper_utils::{
    closing, diff, diff_ex, intersection, intersection_ex, offset, opening, ApplySafetyOffset,
    DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT,
};
use crate::expolygon::{to_polygons_expolygons, ExPolygons};
use crate::flow::FlowRole;
use crate::libslic3r::{scale_, scaled, SlicingError, EPSILON};
use crate::mutable_polygon::smooth_outward_polygons;
use crate::polygon::{polygons_append, Polygons};
use crate::print_config::InfillPattern;
use crate::surface::{to_polygons_surfaces_ptr, Surface, SurfaceType};

use super::{ObjectStepContext, PrintObject, INFILL_ONLY_WHERE_NEEDED};

impl PrintObject {
    /// `PrintObject::clip_fill_surfaces()`.
    ///
    /// Only active if `infill_only_where_needed`. This step trims the sparse
    /// infill so it acts as an internal support; it leaves all the other infill
    /// types intact. Here the internal surfaces and the perimeters have to be
    /// supported by the sparse infill.
    ///
    /// FIXME (upstream): the surfaces are supported by a sparse infill, but the
    /// sparse infill is only as large as the area to support, so it is likely not
    /// anchored correctly and will not work as intended. One also wishes the
    /// perimeters to be supported by a full infill.
    ///
    /// Upstream quirk, preserved: `PrintObject::infill_only_where_needed` is a
    /// `static bool` that BBS never sets, so this whole pass is dead. It is
    /// [`INFILL_ONLY_WHERE_NEEDED`] here, and the body is ported so flipping it
    /// works.
    pub fn clip_fill_surfaces(&mut self, ctx: &ObjectStepContext<'_>) -> Result<(), SlicingError> {
        if !INFILL_ONLY_WHERE_NEEDED {
            return Ok(());
        }
        let mut has_infill = false;
        for i in 0..ctx.num_printing_regions() {
            if ctx.printing_region(i).config().sparse_infill_density() > 0. {
                has_infill = true;
                break;
            }
        }
        if !has_infill {
            return Ok(());
        }

        let print_config = ctx.print_config;
        let object_config = self.config.clone();

        // We only want infill under ceilings; this is almost like an internal
        // support material. Proceed top-down, skipping the bottom layer.
        let mut upper_internal: Polygons = Vec::new();
        for layer_id in (1..self.layers.len()).rev() {
            // Detect the things that we need to support.
            // The cumulative fill surfaces, and the solid surfaces to be supported.
            let mut fill_surfaces: Polygons = Vec::new();
            let mut overhangs: Polygons = Vec::new();
            {
                let layer = &self.layers[layer_id];
                for layerm in layer.regions() {
                    for surface in &layerm.fill_surfaces.surfaces {
                        let polygons = crate::expolygon::to_polygons(&surface.expolygon);
                        if surface.is_solid() {
                            polygons_append(&mut overhangs, &polygons);
                        }
                        polygons_append(&mut fill_surfaces, &polygons);
                    }
                }
            }
            let mut lower_layer_fill_surfaces: Polygons = Vec::new();
            let mut lower_layer_internal_surfaces: Polygons = Vec::new();
            for layerm in self.layers[layer_id - 1].regions() {
                for surface in &layerm.fill_surfaces.surfaces {
                    let polygons = crate::expolygon::to_polygons(&surface.expolygon);
                    if surface.surface_type == SurfaceType::Internal
                        || surface.surface_type == SurfaceType::InternalVoid
                    {
                        polygons_append(&mut lower_layer_internal_surfaces, &polygons);
                    }
                    polygons_append(&mut lower_layer_fill_surfaces, &polygons);
                }
            }

            // We also need to support the perimeters when there is at least one
            // full unsupported loop.
            {
                let layer = &self.layers[layer_id];
                // The perimeter area is the difference between the slices and the
                // fill surfaces; only the area that is not supported by the lower
                // perimeters is considered.
                let perimeters = intersection(
                    &diff(&layer.lslices[..], &fill_surfaces[..], ApplySafetyOffset::No)[..],
                    &lower_layer_fill_surfaces[..],
                    ApplySafetyOffset::No,
                );
                // Only consider perimeter areas that are at least one extrusion
                // width thick.
                // FIXME (upstream) `offset2` eats out from both sides, while the
                // perimeters are created outside in. Should `pw` not be half of the
                // current value?
                let lctx = layer.context(print_config, &object_config);
                let mut pw = f32::MAX;
                for layerm in layer.regions() {
                    let region = ctx.printing_region(layerm.print_object_region_id());
                    if let Ok(flow) = layerm.flow(region, &lctx, FlowRole::Perimeter) {
                        pw = pw.min(flow.scaled_width() as f32);
                    }
                }
                // Append such thick perimeters to the areas that need support.
                if pw < f32::MAX {
                    polygons_append(
                        &mut overhangs,
                        &opening(&perimeters[..], pw, pw, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT),
                    );
                }
            }

            // Merge the new overhangs, find the new internal infill.
            polygons_append(&mut upper_internal, &overhangs);
            let closing_radius = scale_(2.) as f32;
            upper_internal = intersection(
                // Regularize the overhang regions so the infill areas do not become
                // excessively jagged.
                &smooth_outward_polygons(
                    closing(
                        &upper_internal[..],
                        closing_radius,
                        closing_radius,
                        JoinType::Square,
                        0.,
                    ),
                    scaled(0.1),
                )[..],
                &lower_layer_internal_surfaces[..],
                ApplySafetyOffset::No,
            );

            // Apply the new internal infill to the regions.
            for i in 0..self.layers[layer_id - 1].region_count() {
                let region_id = self.layers[layer_id - 1].get_region(i).print_object_region_id();
                if ctx.printing_region(region_id).config().sparse_infill_density() == 0. {
                    continue;
                }
                let layerm = self.layers[layer_id - 1].get_region_mut(i);
                let mut internal: Polygons = Vec::new();
                for surface in &layerm.fill_surfaces.surfaces {
                    if surface.surface_type == SurfaceType::Internal
                        || surface.surface_type == SurfaceType::InternalVoid
                    {
                        polygons_append(&mut internal, &crate::expolygon::to_polygons(&surface.expolygon));
                    }
                }
                layerm
                    .fill_surfaces
                    .remove_types(&[SurfaceType::Internal, SurfaceType::InternalVoid]);
                layerm.fill_surfaces.append_expolygons_owned(
                    intersection_ex(&internal[..], &upper_internal[..], ApplySafetyOffset::Yes),
                    SurfaceType::Internal,
                );
                layerm.fill_surfaces.append_expolygons_owned(
                    diff_ex(&internal[..], &upper_internal[..], ApplySafetyOffset::Yes),
                    SurfaceType::InternalVoid,
                );
                // If there are voids it means our internal infill is not adjacent to
                // the perimeters. In that case it would be nice to add a loop around
                // the infill to make it more robust and nicer. TODO (upstream).
            }
            ctx.throw_if_canceled()?;
        }
        Ok(())
    }

    /// `PrintObject::combine_infill()`: combine the fill surfaces to honour the
    /// "infill every N layers" option.
    pub fn combine_infill(&mut self, ctx: &ObjectStepContext<'_>) -> Result<(), SlicingError> {
        let print_config = ctx.print_config;
        let object_config = self.config.clone();

        // Work on each region separately.
        for region_id in 0..ctx.num_printing_regions() {
            let region_config = ctx.printing_region(region_id).config().clone();
            // BBS.
            if !region_config.infill_combination() || region_config.sparse_infill_density() == 0. {
                continue;
            }

            // Support internal solid infill when `sparse_infill_density` is 100 %.
            let use_solid_infill = (region_config.sparse_infill_density() - 100.).abs() < EPSILON;
            let surface_type = if use_solid_infill {
                SurfaceType::InternalSolid
            } else {
                SurfaceType::Internal
            };
            let infill_pattern = if use_solid_infill {
                region_config.internal_solid_infill_pattern()
            } else {
                region_config.sparse_infill_pattern()
            };

            // Limit the number of combined layers to the maximum height allowed by
            // this region's nozzle.
            // FIXME (upstream) limit the layer height to `max_layer_height`.
            let mut nozzle_diameter = f64::min(
                crate::print_region::nozzle_diameter_at(
                    print_config,
                    (region_config.sparse_infill_filament() as i64 - 1) as usize,
                ),
                crate::print_region::nozzle_diameter_at(
                    print_config,
                    (region_config.solid_infill_filament() as i64 - 1) as usize,
                ),
            );
            // Orca: limit the combination of infill to
            // `infill_combination_max_layer_height`.
            let infill_combination_max_layer_height = region_config
                .infill_combination_max_layer_height()
                .get_abs_value(nozzle_diameter);
            if infill_combination_max_layer_height > 0. {
                nozzle_diameter = nozzle_diameter.min(infill_combination_max_layer_height);
            }

            // Define the combinations.
            let mut combine: Vec<usize> = vec![0; self.layers.len()];
            {
                let mut current_height = 0.;
                let mut num_layers = 0usize;
                for layer_idx in 0..self.layers.len() {
                    let layer = &self.layers[layer_idx];
                    if layer.id() == 0 {
                        // Skip the first print layer (which may not be the first
                        // layer in the array because of a raft).
                        continue;
                    }
                    // Check whether combining this layer with the lower layers'
                    // buffer would exceed the max layer height or the max combined
                    // layer count.
                    // BBS: automatically calculate how many layers should be
                    // combined.
                    if current_height + layer.height >= nozzle_diameter + EPSILON {
                        // Append the combination to the lower layer.
                        combine[layer_idx - 1] = num_layers;
                        current_height = 0.;
                        num_layers = 0;
                    }
                    current_height += layer.height;
                    num_layers += 1;
                }
                // Append the lower layers (if any) to the uppermost layer.
                if let Some(last) = combine.last_mut() {
                    *last = num_layers;
                }
            }
            ctx.throw_if_canceled()?;

            // Loop through the layers to which we have assigned layers to combine.
            for (layer_idx, &num_layers) in combine.iter().enumerate() {
                if num_layers <= 1 {
                    continue;
                }
                // The indices of the LayerRegions to be combined.
                let first = layer_idx + 1 - num_layers;
                let layerms: Vec<usize> = (first..=layer_idx).collect();

                // We need to perform a multi-layer intersection, so split it into
                // pairs. Initialize the intersection with the candidates of the
                // lowest layer.
                let mut isect: ExPolygons = crate::surface::to_expolygons_surfaces_ptr(
                    &self.layers[layerms[0]]
                        .get_region(region_id)
                        .fill_surfaces
                        .filter_by_type(surface_type),
                );
                // Start looping from the second layer and intersect the current
                // intersection with it.
                for &i in &layerms[1..] {
                    let upper = to_polygons_surfaces_ptr(
                        &self.layers[i]
                            .get_region(region_id)
                            .fill_surfaces
                            .filter_by_type(surface_type),
                    );
                    isect = intersection_ex(&upper[..], &isect[..], ApplySafetyOffset::No);
                }
                let area_threshold = {
                    let layer = &self.layers[layerms[0]];
                    let lctx = layer.context(print_config, &object_config);
                    layer
                        .get_region(region_id)
                        .infill_area_threshold(ctx.printing_region(region_id), &lctx)
                        .unwrap_or(0.)
                };
                if !isect.is_empty() && area_threshold > 0. {
                    isect.retain(|expoly| crate::expolygon::area(expoly) > area_threshold);
                }
                if isect.is_empty() {
                    continue;
                }

                // `isect` now contains the regions that can be combined across the
                // full amount of layers, so remove those areas from all layers.
                let clearance_offset = {
                    let top = &self.layers[*layerms.last().unwrap()];
                    let lctx = top.context(print_config, &object_config);
                    let layerm = top.get_region(region_id);
                    let region = ctx.printing_region(region_id);
                    let perimeter = layerm
                        .flow(region, &lctx, FlowRole::Perimeter)
                        .map(|f| f.scaled_width() as f32)
                        .unwrap_or(0.);
                    let solid = layerm
                        .flow(region, &lctx, FlowRole::SolidInfill)
                        .map(|f| f.scaled_width() as f32)
                        .unwrap_or(0.);
                    // Because the fill areas for rectilinear and honeycomb are grown
                    // later to overlap the perimeters, we need to counteract that
                    // too.
                    let grown = matches!(
                        infill_pattern,
                        InfillPattern::Rectilinear
                            | InfillPattern::Monotonic
                            | InfillPattern::Grid
                            | InfillPattern::LateralLattice
                            | InfillPattern::Line
                            | InfillPattern::Honeycomb
                            | InfillPattern::LateralHoneycomb
                    );
                    0.5 * perimeter + (if grown { 1.5 } else { 0.5 }) * solid
                };
                let mut intersection_with_clearance: Polygons = Vec::with_capacity(isect.len());
                for expoly in &isect {
                    polygons_append(
                        &mut intersection_with_clearance,
                        &offset(
                            &to_polygons_expolygons(std::slice::from_ref(expoly))[..],
                            clearance_offset,
                        ),
                    );
                }

                let combined_thickness: f64 = layerms.iter().map(|&i| self.layers[i].height).sum();
                let n_layerms = layerms.len();
                for (k, &i) in layerms.iter().enumerate() {
                    let layerm = self.layers[i].get_region_mut(region_id);
                    let internal =
                        to_polygons_surfaces_ptr(&layerm.fill_surfaces.filter_by_type(surface_type));
                    layerm.fill_surfaces.remove_type(surface_type);
                    layerm.fill_surfaces.append_expolygons_owned(
                        diff_ex(
                            &internal[..],
                            &intersection_with_clearance[..],
                            ApplySafetyOffset::No,
                        ),
                        surface_type,
                    );
                    if k + 1 == n_layerms {
                        // Apply the surfaces back with an adjusted depth to the
                        // uppermost layer.
                        let mut templ = Surface::new(surface_type);
                        templ.thickness = combined_thickness;
                        templ.thickness_layers = n_layerms as u16;
                        layerm
                            .fill_surfaces
                            .append_expolygons_owned_templ(isect.clone(), &templ);
                    } else {
                        // Save the void surfaces.
                        layerm.fill_surfaces.append_expolygons_owned(
                            intersection_ex(
                                &internal[..],
                                &intersection_with_clearance[..],
                                ApplySafetyOffset::No,
                            ),
                            SurfaceType::InternalVoid,
                        );
                    }
                }
                ctx.throw_if_canceled()?;
            }
        }
        Ok(())
    }
}
