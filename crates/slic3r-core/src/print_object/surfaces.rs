//! `PrintObject::detect_surfaces_type()` from libslic3r/PrintObject.cpp
//! (OrcaSlicer v2.3.2), and the `posPrepareInfill` driver that runs it.
//!
//! This function analyzes the slices of a region (a [`SurfaceCollection`]). Each
//! region slice (an instance of `Surface`) is analyzed for whether it is
//! supported or whether it is a top surface. Initially all slices are
//! `stInternal`. They are compared against the top / bottom slices and regions
//! and classified into the following groups:
//!
//! * `stTop` — part of a region which is not covered by any upper layer. This
//!   surface will be filled with a top solid infill.
//! * `stBottomBridge` — part of a region which is not fully supported, but hangs
//!   in the air, or hangs loosely on a support or a raft.
//! * `stBottom` — part of a region which is not supported by the same region, but
//!   is supported either by another region or by a soluble interface layer.
//! * `stInternal` — part of a region which is supported by the same region type.
//!
//! If a part of a region is both `stBottom` and `stTop`, `stBottom` wins.
//!
//! # Not ported
//!
//! * The `interface_shells` branch's second `surfaces_append` (the `#if 0`-ed
//!   alternative for the bottom surfaces is skipped as upstream skips it; the
//!   live `#else` branch is what is ported).
//! * The `SLIC3R_DEBUG_SLICE_PROCESSING` SVG dumps.

use rayon::prelude::*;

use crate::clipper_utils::{
    diff_ex, intersection, intersection_ex, offset_ex, opening_ex, shrink_ex, union_safety_offset_ex,
    ApplySafetyOffset, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT,
};
use crate::expolygon::{to_polygons_expolygons, ExPolygons};
use crate::flow::FlowRole;
use crate::libslic3r::SlicingError;
use crate::polygon::{polygons_append, Polygons};
use crate::print::PrintObjectStep;
use crate::print_config::{
    CounterboreHoleBridgingOption, EnableExtraBridgeLayer, PrintConfig, PrintObjectConfig, SupportType,
};
use crate::surface::{
    surfaces_append_owned, surfaces_append_surfaces_owned, to_expolygons, Surface, SurfaceType, Surfaces,
};

use super::{ObjectStepContext, PrintObject};

impl PrintObject {
    /// `PrintObject::detect_surfaces_type()`.
    pub fn detect_surfaces_type(&mut self, ctx: &ObjectStepContext<'_>) -> Result<(), SlicingError> {
        // Interface shells: the intersecting parts are treated as self standing
        // objects supporting each other. Each of the objects will have a full
        // number of top / bottom layers, even if these top / bottom layers are
        // completely hidden inside a collective body of intersecting parts. This
        // is useful if one of the parts is to be dissolved, or if it is
        // transparent and the internal shells should be visible.
        let spiral_mode = ctx.print_config.spiral_mode();
        let interface_shells = !spiral_mode && self.config.interface_shells();
        let num_layers = if spiral_mode {
            (ctx.printing_region(0).config().bottom_shell_layers().max(0) as usize).min(self.layers.len())
        } else {
            self.layers.len()
        };

        // If we have soluble support material, don't bridge: the overhang will be
        // squished against a soluble layer separating the support from the print.
        //
        // BBS: the above logic only applies to normal (auto) support. The complete
        // logic is:
        // 1. has support, top z distance == 0 (soluble material), auto support;
        // 2. for normal (auto), `bridge_no_support` is off;
        // 3. for tree (auto), interface top layers == 0, max bridge length == 0 and
        //    `support_critical_regions_only` is false (only then is the bridge
        //    fully supported).
        let mut bottom_is_fully_supported = self.has_support()
            && self.config.support_top_z_distance() == 0.
            && self.config.support_type().is_auto();
        if self.config.support_type() == SupportType::NormalAuto {
            bottom_is_fully_supported &= !self.config.bridge_no_support();
        } else if self.config.support_type() == SupportType::TreeAuto {
            bottom_is_fully_supported &= self.config.support_interface_top_layers() > 0
                && self.config.max_bridge_length() == 0.
                && !self.config.support_critical_regions_only();
        }
        let surface_type_bottom_other = if bottom_is_fully_supported {
            SurfaceType::Bottom
        } else {
            SurfaceType::BottomBridge
        };

        let print_config: &PrintConfig = ctx.print_config;
        let object_config: PrintObjectConfig = self.config.clone();
        let n_regions = ctx.num_printing_regions();

        for region_id in 0..n_regions {
            // The `lslices` of every layer, read by the parallel pass below while
            // the layers themselves are mutated. They are cloned up front rather
            // than borrowed, which is what upstream's `Layer *upper_layer` /
            // `lower_layer` pointers give it for free.
            let lslices: Vec<ExPolygons> = self.layers.iter().map(|l| l.lslices.clone()).collect();
            let region_slices: Vec<Surfaces> = if interface_shells {
                self.layers
                    .iter()
                    .map(|l| l.get_region(region_id).slices.surfaces.clone())
                    .collect()
            } else {
                Vec::new()
            };

            // In spiral vase mode, reserve the last layer for the top surface if
            // more than one layer is planned for the vase bottom.
            let n_typed = if spiral_mode {
                if num_layers > 1 {
                    num_layers - 1
                } else {
                    num_layers
                }
            } else {
                self.layers.len()
            };

            let layer_count = self.layers.len();
            let out: Vec<(usize, Surfaces)> = self.layers[..n_typed]
                .par_iter()
                .enumerate()
                .map(|(idx_layer, layer)| {
                    let layerm = layer.get_region(region_id);
                    let region = ctx.printing_region(region_id);
                    let lctx = layer.context(print_config, &object_config);
                    // Collapse very narrow parts (the safety offset in the diff is
                    // not enough).
                    let offset = layerm
                        .flow(region, &lctx, FlowRole::ExternalPerimeter)
                        .map(|f| f.scaled_width() as f32 / 10.)
                        .unwrap_or(0.);

                    let mut layerm_slices_surfaces = to_expolygons(&layerm.slices.surfaces);
                    // `no_perimeter_full_bridge` allows bridges to be put where
                    // there is nothing, hence adding area to the slice; that is why
                    // we need to start from the result of the perimeter generator.
                    if region.config().counterbore_hole_bridging() == CounterboreHoleBridgingOption::Filled {
                        layerm_slices_surfaces = crate::clipper_utils::union_ex(
                            &[
                                layerm_slices_surfaces.clone(),
                                to_expolygons(&layerm.fill_surfaces.surfaces),
                            ]
                            .concat()[..],
                        );
                    }

                    // Find the top surfaces (the difference between the current
                    // surfaces of this layer and the upper one).
                    let mut top: Surfaces = Surfaces::new();
                    if idx_layer + 1 < layer_count {
                        let upper_slices = if interface_shells {
                            diff_ex(
                                &layerm_slices_surfaces[..],
                                &to_expolygons(&region_slices[idx_layer + 1])[..],
                                ApplySafetyOffset::Yes,
                            )
                        } else {
                            diff_ex(
                                &layerm_slices_surfaces[..],
                                &lslices[idx_layer + 1][..],
                                ApplySafetyOffset::Yes,
                            )
                        };
                        surfaces_append_owned(
                            &mut top,
                            opening_ex(&upper_slices[..], offset, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT),
                            SurfaceType::Top,
                        );
                    } else {
                        // No upper layer: all surfaces of this one are solid. The
                        // surfaces are cloned because the slices collection is about
                        // to be cleared.
                        top = layerm.slices.surfaces.clone();
                        for surface in &mut top {
                            surface.surface_type = SurfaceType::Top;
                        }
                    }

                    // Find the bottom surfaces (the difference between the current
                    // surfaces of this layer and the lower one).
                    let mut bottom: Surfaces = Surfaces::new();
                    if idx_layer > 0 {
                        // Any surface lying on the void is a true bottom bridge (an
                        // overhang).
                        surfaces_append_owned(
                            &mut bottom,
                            opening_ex(
                                &diff_ex(
                                    &layerm_slices_surfaces[..],
                                    &lslices[idx_layer - 1][..],
                                    ApplySafetyOffset::Yes,
                                )[..],
                                offset,
                                DEFAULT_JOIN_TYPE,
                                DEFAULT_MITER_LIMIT,
                            ),
                            surface_type_bottom_other,
                        );
                        if interface_shells {
                            // If the user requested internal shells, identify the
                            // surfaces lying on other slices not belonging to this
                            // region: any part of this layer lying on something
                            // else, excluding those lying on our own region.
                            let supported = intersection(
                                &layerm_slices_surfaces[..],
                                &lslices[idx_layer - 1][..],
                                ApplySafetyOffset::No,
                            );
                            surfaces_append_owned(
                                &mut bottom,
                                opening_ex(
                                    &diff_ex(
                                        &supported[..],
                                        &to_expolygons(&region_slices[idx_layer])[..],
                                        ApplySafetyOffset::Yes,
                                    )[..],
                                    offset,
                                    DEFAULT_JOIN_TYPE,
                                    DEFAULT_MITER_LIMIT,
                                ),
                                SurfaceType::Bottom,
                            );
                        }
                    } else {
                        // No lower layer: all surfaces of this one are solid.
                        bottom = layerm.slices.surfaces.clone();
                        for surface in &mut bottom {
                            surface.surface_type = SurfaceType::Bottom;
                        }
                    }

                    // If the object contained a thin membrane we could have
                    // overlapping bottom and top surfaces; intersect them to
                    // discover them and consider them bottom surfaces (to allow for
                    // bridge detection).
                    if !top.is_empty() && !bottom.is_empty() {
                        let cracks = intersection_ex(
                            &to_expolygons(&top)[..],
                            &to_expolygons(&bottom)[..],
                            ApplySafetyOffset::No,
                        );
                        if !cracks.is_empty() {
                            if idx_layer > 0 {
                                // Only detect small cracks for a non-first layer,
                                // because the first layer should always be bottom.
                                let small_crack_threshold = -(layerm
                                    .flow(region, &lctx, FlowRole::ExternalPerimeter)
                                    .map(|f| f.scaled_width() as f32)
                                    .unwrap_or(0.))
                                    * 1.5;
                                for crack in &cracks {
                                    if !offset_ex(std::slice::from_ref(crack), small_crack_threshold)
                                        .is_empty()
                                    {
                                        continue;
                                    }
                                    // For a small crack, if it is part of a large
                                    // bottom surface then it should be added to the
                                    // bottom as well.
                                    let part_of_a_large_bottom = bottom.iter().any(|s| {
                                        let se = &s.expolygon;
                                        diff_ex(
                                            std::slice::from_ref(crack),
                                            std::slice::from_ref(se),
                                            ApplySafetyOffset::Yes,
                                        )
                                        .is_empty()
                                            && crate::expolygon::area(se) > crate::expolygon::area(crack) * 2.
                                            && !offset_ex(
                                                &diff_ex(
                                                    std::slice::from_ref(se),
                                                    std::slice::from_ref(crack),
                                                    ApplySafetyOffset::No,
                                                )[..],
                                                small_crack_threshold,
                                            )
                                            .is_empty()
                                    });
                                    if part_of_a_large_bottom {
                                        continue;
                                    }
                                    // The crack is too small: leave it as part of the
                                    // top surface, remove it from the bottom surfaces.
                                    let grown =
                                        offset_ex(std::slice::from_ref(crack), -small_crack_threshold);
                                    let mut bot_tmp: Surfaces = Surfaces::new();
                                    for b in &bottom {
                                        surfaces_append_owned(
                                            &mut bot_tmp,
                                            diff_ex(
                                                std::slice::from_ref(&b.expolygon),
                                                &grown[..],
                                                ApplySafetyOffset::No,
                                            ),
                                            b.surface_type,
                                        );
                                    }
                                    bottom = bot_tmp;
                                }
                            }

                            let top_polygons = to_polygons_expolygons(&to_expolygons(&top));
                            top.clear();
                            surfaces_append_owned(
                                &mut top,
                                diff_ex(
                                    &top_polygons[..],
                                    &to_expolygons(&bottom)[..],
                                    ApplySafetyOffset::No,
                                ),
                                SurfaceType::Top,
                            );
                        }
                    }

                    // Save the surfaces to the layer.
                    let surfaces_prev_expolys = if interface_shells {
                        layerm_slices_surfaces
                    } else {
                        to_expolygons(&layerm.slices.surfaces)
                    };
                    let mut surfaces_out: Surfaces = Surfaces::new();
                    // Find the internal surfaces (the difference between the
                    // top/bottom surfaces and the others).
                    {
                        let mut topbottom: Polygons = to_polygons_expolygons(&to_expolygons(&top));
                        polygons_append(&mut topbottom, &to_polygons_expolygons(&to_expolygons(&bottom)));
                        surfaces_append_owned(
                            &mut surfaces_out,
                            diff_ex(&surfaces_prev_expolys[..], &topbottom[..], ApplySafetyOffset::No),
                            SurfaceType::Internal,
                        );
                    }
                    surfaces_append_surfaces_owned(&mut surfaces_out, top);
                    surfaces_append_surfaces_owned(&mut surfaces_out, bottom);
                    (idx_layer, surfaces_out)
                })
                .collect();
            ctx.throw_if_canceled()?;

            for (idx_layer, surfaces) in out {
                self.layers[idx_layer].get_region_mut(region_id).slices.surfaces = surfaces;
            }

            if spiral_mode {
                if num_layers > 1 {
                    // Turn the last bottom layer infill into a top infill, so it is
                    // extruded with a proper pattern.
                    self.layers[num_layers - 1]
                        .get_region_mut(region_id)
                        .slices
                        .set_type(SurfaceType::Top);
                }
                for i in num_layers..self.layers.len() {
                    self.layers[i]
                        .get_region_mut(region_id)
                        .slices
                        .set_type(SurfaceType::Internal);
                }
            }

            // Orca: create a *second* bridge layer above the first bridge layer.
            // The surface is flagged as `stInternalAfterExternalBridge`. The
            // algorithm only considers `stInternal` surfaces for
            // re-classification, leaving `stTop` unaffected.
            let extra = self.config.enable_extra_bridge_layer();
            if extra == EnableExtraBridgeLayer::ApplyToAll
                || extra == EnableExtraBridgeLayer::ExternalBridgeOnly
            {
                self.extra_bridge_layer(ctx, region_id)?;
            }

            // Fill in `layerm->fill_surfaces` by trimming `layerm->slices` by the
            // cumulative `layerm->fill_surfaces`.
            self.layers.par_iter_mut().for_each(|layer| {
                layer.get_region_mut(region_id).slices_to_fill_surfaces_clipped();
            });
            ctx.throw_if_canceled()?;
        }

        // Mark the object as having the region slices classified (typed, which also
        // means they are split based on whether they are supported, bridging, top
        // layers etc.).
        self.typed_slices = true;
        Ok(())
    }

    /// The Orca "second external bridge layer" pass of `detect_surfaces_type`.
    ///
    /// Upstream's interim workaround is preserved: the new
    /// `stInternalAfterExternalBridge` surfaces are reclassified back to
    /// `stBottomBridge` right afterwards, over *every* region — the inner
    /// `region_id` loop upstream shadows the outer one.
    fn extra_bridge_layer(
        &mut self,
        ctx: &ObjectStepContext<'_>,
        region_id: usize,
    ) -> Result<(), SlicingError> {
        let last = self.layers.len().saturating_sub(1);
        let print_config: &PrintConfig = ctx.print_config;
        let object_config = self.config.clone();
        let region = ctx.printing_region(region_id);

        // The bridge polygons and the filtering distance of every layer, collected
        // before the mutation pass so layer `i + 1` can read layer `i`.
        let precomputed: Vec<(Polygons, f32)> = (0..last)
            .into_par_iter()
            .map(|i| {
                let layer = &self.layers[i];
                let layerm = layer.get_region(region_id);
                let mut polygons_bridge: Polygons = Vec::new();
                for sbot in &layerm.slices.surfaces {
                    if sbot.surface_type == SurfaceType::BottomBridge {
                        polygons_append(
                            &mut polygons_bridge,
                            &to_polygons_expolygons(std::slice::from_ref(&sbot.expolygon)),
                        );
                    }
                }
                // Filtering parameters: filter out bridges that are less than two
                // external walls and 2*N internal perimeters wide. The number of
                // internal walls is clamped to a minimum of 0 as a safety
                // precaution.
                //
                // In pure bridges the walls are always printed separately as
                // overhang walls; here we care about the bridge infill, which is
                // the remainder of the bridge area minus the perimeter width on
                // both sides of the bridge itself.
                let lctx = layer.context(print_config, &object_config);
                let number_of_internal_walls = (region.config().wall_loops() - 1).max(0);
                let external = layerm
                    .flow(region, &lctx, FlowRole::ExternalPerimeter)
                    .map(|f| f.scaled_width() as f32)
                    .unwrap_or(0.);
                let internal = layerm
                    .flow(region, &lctx, FlowRole::Perimeter)
                    .map(|f| f.scaled_width() as f32)
                    .unwrap_or(0.);
                let offset_distance = external + internal * number_of_internal_walls as f32;
                (polygons_bridge, offset_distance)
            })
            .collect();
        ctx.throw_if_canceled()?;

        for (i, (polygons_bridge, offset_distance)) in precomputed.into_iter().enumerate() {
            // No bridge polygons found: continue to the next layer.
            if polygons_bridge.is_empty() {
                continue;
            }
            let top_surfs = &mut self.layers[i + 1].get_region_mut(region_id).slices.surfaces;
            let mut new_surfaces: Surfaces = Surfaces::with_capacity(top_surfs.len());
            for s_up in std::mem::take(top_surfs) {
                // Only reclassify `stInternal` polygons (what will later become
                // solid and sparse infill); leave the rest unaffected.
                if s_up.surface_type != SurfaceType::Internal {
                    new_surfaces.push(s_up);
                    continue;
                }
                // Identify the `stInternal` polygons that overlap the bridging
                // polygons on the layer underneath.
                let p_up = to_polygons_expolygons(std::slice::from_ref(&s_up.expolygon));
                let overlap = intersection_ex(&p_up[..], &polygons_bridge[..], ApplySafetyOffset::Yes);
                // Filter the candidate bridges by size: shrink, then expand back to
                // the original size.
                let overlap = offset_ex(&shrink_ex(&overlap[..], offset_distance)[..], offset_distance);
                // Subtract the filtered new bridge layer from the remaining internal
                // surfaces to create the new internal surface.
                let remainder = diff_ex(&p_up[..], &overlap[..], ApplySafetyOffset::Yes);
                // The remainder stays `stInternal`.
                for ex_remainder in union_safety_offset_ex(&remainder[..]) {
                    new_surfaces.push(Surface::with_expolygon(SurfaceType::Internal, ex_remainder));
                }
                // The overlapping portion becomes `stInternalAfterExternalBridge`.
                for ex_overlap in union_safety_offset_ex(&overlap[..]) {
                    new_surfaces.push(Surface::with_expolygon(
                        SurfaceType::InternalAfterExternalBridge,
                        ex_overlap,
                    ));
                }
            }
            self.layers[i + 1].get_region_mut(region_id).slices.surfaces = new_surfaces;
        }
        ctx.throw_if_canceled()?;

        // Orca interim workaround: for now the new `stInternalAfterExternalBridge`
        // surface is reclassified back to a bottom bridge. As a starting point this
        // improves bridging reliability, as it extrudes two external bridge layers.
        // TODO (upstream): implement a new surface type throughout the codebase.
        let n_regions = ctx.num_printing_regions();
        for rid in 0..n_regions {
            self.layers.par_iter_mut().for_each(|layer| {
                for s in layer.get_region_mut(rid).slices.surfaces.iter_mut() {
                    if s.surface_type == SurfaceType::InternalAfterExternalBridge {
                        s.surface_type = SurfaceType::BottomBridge;
                    }
                }
            });
        }
        Ok(())
    }

    /// `PrintObject::prepare_infill()` — the `posPrepareInfill` milestone.
    ///
    /// The passes that are not ported yet call clearly-marked stubs; see the table
    /// at the top of [`crate::print_object`].
    pub fn prepare_infill(&mut self, ctx: &ObjectStepContext<'_>) -> Result<(), SlicingError> {
        if !self.set_started(PrintObjectStep::PrepareInfill, ctx.ctl)? {
            return Ok(());
        }
        ctx.ctl.set_status(
            25,
            "Generating infill regions",
            crate::print::base::slicing_status_flags::DEFAULT,
        );
        if self.typed_slices {
            // To improve the robustness of detect_surfaces_type() when re-slicing
            // (working with typed slices), see GH issue #7442. The preceding step
            // (the perimeter generator) only modifies `extra_perimeters`, and the
            // extra perimeters are only used by discover_vertical_shells() with
            // more than a single region. If this step does not use
            // `Surface::extra_perimeters` or `Surface::extra_perimeters` is always
            // zero, it is safe to reset to the untyped slices before re-running
            // detect_surfaces_type().
            for layer in &mut self.layers {
                layer.restore_untyped_slices_no_extra_perimeters();
            }
            ctx.throw_if_canceled()?;
        }

        // This assigns a type (top / bottom / internal) to `layerm->slices`. The
        // classification of `layerm->slices` is then transferred onto
        // `layerm->fill_surfaces` by clipping `layerm->fill_surfaces` by the
        // cumulative area of the previous `layerm->fill_surfaces`.
        self.detect_surfaces_type(ctx)?;
        ctx.throw_if_canceled()?;

        // Decide what surfaces are to be filled. Here the stTop / stBottomBridge /
        // stBottom infill is turned into just stInternal if zero top / bottom
        // infill layers are configured. Also tiny stInternal surfaces are turned
        // into stInternalSolid.
        {
            let print_config: &PrintConfig = ctx.print_config;
            let object_config = self.config.clone();
            let shared = ctx.shared_regions;
            self.layers.par_iter_mut().for_each(|layer| {
                let lctx = layer.context(print_config, &object_config);
                for i in 0..layer.region_count() {
                    let region_id = layer.get_region(i).print_object_region_id();
                    let region = &shared.all_regions[region_id];
                    layer.get_region_mut(i).prepare_fill_surfaces(region, &lctx);
                }
            });
        }
        ctx.throw_if_canceled()?;

        // Add solid fills to ensure the shell's vertical thickness.
        self.discover_vertical_shells(ctx)?;
        ctx.throw_if_canceled()?;

        // Debugging output: dumped by `discover_horizontal_shells` upstream.
        // Orca moved `discover_horizontal_shells` before
        // `process_external_surfaces` so that bridges over holes can expand by
        // more than one perimeter.
        self.discover_horizontal_shells(ctx)?;
        ctx.throw_if_canceled()?;

        // Detect the bridges and the reverse bridges, and rearrange the top /
        // bottom / internal surfaces.
        self.process_external_surfaces(ctx)?;
        ctx.throw_if_canceled()?;

        // Only active if `infill_only_where_needed`. This step trims the sparse
        // infill so it acts as an internal support; it leaves all other infill
        // types intact.
        self.clip_fill_surfaces(ctx)?;
        ctx.throw_if_canceled()?;

        // `bridge_over_infill()` must run here, before `combine_infill`, because
        // it may need to remove only half of the combined infill.
        self.bridge_over_infill(ctx)?;
        ctx.throw_if_canceled()?;

        // Combine the fill surfaces to honour the "infill every N layers" option.
        self.combine_infill(ctx)?;
        ctx.throw_if_canceled()?;

        self.set_done(PrintObjectStep::PrepareInfill, ctx.ctl)?;
        Ok(())
    }
}
