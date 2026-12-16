//! `Print::process()` and the `Print`-level steps it drives, from
//! libslic3r/Print.cpp (OrcaSlicer v2.3.2).
//!
//! The sequencing is upstream's: every `PrintObject` walks `posSlice` ->
//! `posPerimeters` -> `posEstimateCurledExtrusions` -> `posPrepareInfill` ->
//! `posInfill` -> `posIroning` -> `posSupportMaterial` ->
//! `posDetectOverhangsForLift`, one milestone at a time across *all* objects,
//! and then the `Print` runs `psWipeTower` -> `psSkirtBrim` -> the simplify
//! steps -> `psConflictCheck`. `psGCodeExport` is entered by the exporter.
//!
//! Steps whose generator has not been ported yet call a clearly marked stub that
//! only moves the step state; they are listed in the table at the top of
//! [`crate::print_object`]. **They do not invent an algorithm.**

use slic3r_clipper::JoinType;

use crate::libslic3r::SlicingError;
use crate::model::ObjectId;
use crate::multipoint::MultiPoint;
use crate::point::Points;
use crate::polygon::{Polygon, Polygons};
use crate::print::base::slicing_status_flags;
use crate::print::{Print, PrintObjectStep, PrintStep};
use crate::print_config::{PrintRegionConfig, SupportMaterialStyle};
use crate::print_object::ObjectStepContext;
use crate::support::support_material::{PrintObjectSupportMaterial, SupportObjectView};
use crate::support::support_parameters::{SupportContext, SupportParameters};
use crate::support::tree_support_3d::generate_tree_support_3d;

impl Print {
    /// `PrintObject::invalidate_step(step)` including the propagation into the
    /// owning `Print` that the `PrintObject` cannot do itself (no back-pointer).
    pub fn invalidate_object_step(&mut self, object_idx: usize, step: PrintObjectStep) -> bool {
        let (mut invalidated, print_steps) = {
            let Print { objects, ctl, .. } = self;
            let (invalidated, steps) = objects[object_idx].invalidate_step(step, ctl);
            (invalidated, steps.to_vec())
        };
        invalidated |= self.invalidate_steps(&print_steps);
        invalidated
    }

    /// `PrintObject::invalidate_all_steps()` plus the `Print`-level propagation.
    pub fn invalidate_all_object_steps(&mut self, object_idx: usize) -> bool {
        let mut invalidated = {
            let Print { objects, ctl, .. } = self;
            objects[object_idx].invalidate_all_steps(ctl)
        };
        invalidated |= self.invalidate_all_steps();
        invalidated
    }

    /// Build the [`ObjectStepContext`] a `PrintObject` step needs, and hand it to
    /// `f` together with the object.
    ///
    /// This is the Rust stand-in for upstream's `PrintObject::m_print`
    /// back-pointer: the borrow of `Print` is split so that the object can be
    /// mutated while its config, regions and model object stay readable.
    fn with_object<R>(
        &mut self,
        object_idx: usize,
        f: impl FnOnce(&mut crate::print_object::PrintObject, &ObjectStepContext<'_>) -> R,
    ) -> Result<R, SlicingError> {
        let Print {
            objects,
            shared_regions,
            model,
            config,
            ctl,
            ..
        } = self;
        let object = &mut objects[object_idx];
        let Some(regions_id) = object.shared_regions_id() else {
            return Err(SlicingError::runtime(
                "PrintObject has no PrintObjectRegions; Print::apply() was not called",
            ));
        };
        let model_object_id = object.model_object_id();
        let Some(model_object) = model.objects.iter().find(|mo| mo.id() == model_object_id) else {
            return Err(SlicingError::runtime(
                "PrintObject references a ModelObject that is not in the Print's Model",
            ));
        };
        let ctx = ObjectStepContext {
            print_config: config,
            shared_regions: &shared_regions[regions_id],
            model_object,
            ctl,
        };
        Ok(f(object, &ctx))
    }

    /// `PrintObject::make_perimeters()`.
    ///
    /// It first runs `slice()` (upstream calls `make_perimeters` as the entry
    /// point for both milestones), then the perimeter generator; the body is
    /// [`crate::print_object::PrintObject::make_perimeters`].
    pub fn object_make_perimeters(&mut self, object_idx: usize) -> Result<(), SlicingError> {
        self.object_slice(object_idx)?;
        self.with_object(object_idx, |object, ctx| object.make_perimeters(ctx))?
    }

    /// `PrintObject::slice()` — the `posSlice` milestone.
    pub fn object_slice(&mut self, object_idx: usize) -> Result<(), SlicingError> {
        self.with_object(object_idx, |object, ctx| object.slice(ctx))?
    }

    /// `PrintObject::estimate_curled_extrusions()`.
    ///
    /// `SupportSpotsGenerator::estimate_malformations` is ported and this step
    /// really does fill `Layer::curled_lines`; the variable-speed overhang pass
    /// in `gcode/extrusion_processor.rs` reads them, so
    /// `slowdown_for_curled_perimeters` depends on this running.
    pub fn object_estimate_curled_extrusions(&mut self, object_idx: usize) -> Result<(), SlicingError> {
        self.with_object(object_idx, |object, ctx| {
            if !object.set_started(PrintObjectStep::EstimateCurledExtrusions, ctx.ctl)? {
                return Ok(());
            }
            object.estimate_curled_extrusions(ctx)?;
            // Upstream leaves its own `set_done` for this step commented out, so the
            // pass re-runs on every `process()`. Ours marks it done, which is harmless
            // because `estimate_malformations` clears `curled_lines` before refilling.
            object.set_done(PrintObjectStep::EstimateCurledExtrusions, ctx.ctl)?;
            Ok(())
        })?
    }

    /// `PrintObject::infill()`: `prepare_infill()` followed by the fill
    /// generator. The body is [`crate::print_object::PrintObject::infill`].
    pub fn object_infill(&mut self, object_idx: usize) -> Result<(), SlicingError> {
        self.object_prepare_infill(object_idx)?;
        self.with_object(object_idx, |object, ctx| object.infill(ctx))?
    }

    /// `PrintObject::prepare_infill()` — the `posPrepareInfill` milestone.
    ///
    /// The body lives in [`crate::print_object::PrintObject::prepare_infill`];
    /// `detect_surfaces_type` and `prepare_fill_surfaces` are live, the remaining
    /// passes are marked TODO there.
    pub fn object_prepare_infill(&mut self, object_idx: usize) -> Result<(), SlicingError> {
        self.object_make_perimeters(object_idx)?;
        self.with_object(object_idx, |object, ctx| object.prepare_infill(ctx))?
    }

    /// `PrintObject::ironing()`. The body is
    /// [`crate::print_object::PrintObject::ironing`].
    pub fn object_ironing(&mut self, object_idx: usize) -> Result<(), SlicingError> {
        self.with_object(object_idx, |object, ctx| object.ironing(ctx))?
    }

    /// `PrintObject::generate_support_material()`, including the
    /// `PrintObject::_generate_support_material()` dispatch it calls.
    ///
    /// Upstream splits the two: `generate_support_material()` owns the milestone
    /// and the `(has_support() && m_layers.size() > 1) || (has_raft() &&
    /// !m_layers.empty())` guard, `_generate_support_material()` is nothing but
    ///
    /// ```text
    /// if (is_tree(m_config.support_type.value)) { TreeSupport(...).generate(); }
    /// else { PrintObjectSupportMaterial(this, m_slicing_params).generate(*this); }
    /// ```
    ///
    /// and `TreeSupport::generate()` in turn forwards `smsTreeOrganic` straight
    /// to `generate_tree_support_3D`. Both halves are inlined here because the
    /// Rust generators return their layers instead of writing them into the
    /// object, so the caller has to install them.
    ///
    /// # Not ported
    ///
    /// The non-organic tree styles (`TreeSlim` / `TreeStrong` / `TreeHybrid`) are
    /// the BBS node-graph generator in [`crate::support::tree_support`], which is
    /// a TODO; such an object gets no support rather than an approximation. Every
    /// other combination is live.
    pub fn object_generate_support_material(&mut self, object_idx: usize) -> Result<(), SlicingError> {
        self.with_object(object_idx, |object, ctx| {
            if !object.set_started(PrintObjectStep::SupportMaterial, ctx.ctl)? {
                return Ok(());
            }
            object.clear_support_layers();
            // `PrintObject::generate_support_material()`'s own guard. Note that it
            // is *not* `has_support_material()`: a support needs a layer to hang
            // under, a raft only needs the object to exist.
            if (object.has_support() && object.layers().len() > 1)
                || (object.has_raft() && !object.layers().is_empty())
            {
                ctx.ctl
                    .set_status(45, "Generating support", slicing_status_flags::DEFAULT);

                // Everything the generators read out of the `PrintObject` that is
                // not `layers`, taken before `layers_mut()` locks the object.
                let regions: &[crate::print_region::PrintRegion] = &ctx.shared_regions.all_regions;
                let object_config = object.config().clone();
                let slicing_params = *object.slicing_parameters();
                let has_brim = object.has_brim();
                let support_type = object.config().support_type();
                // The BBS tree generator needs two things `SupportObjectView` does not
                // carry: the printable area mapped into object coordinates, and the
                // object's own bounding box. Both are read here, before `layers_mut()`
                // borrows the object.
                let object_bounding_box = object.bounding_box();
                let instance_shift = object
                    .instances()
                    .first()
                    .map(|i| i.shift)
                    .unwrap_or(crate::point::Point::new(0, 0));
                let object_extruders = object.object_extruders(ctx.print_config, regions, ctx.model_object);
                // `slice_support_{enforcers,blockers}()` plus
                // `project_and_append_custom_facets(false, {ENFORCER,BLOCKER}, ...)`,
                // which is what all three support generators compute from the
                // `PrintObject` before they start. Read here, before `layers_mut()`
                // borrows the object. The ENFORCER projection also yields
                // `TreeSupport::m_vertical_enforcer_points` (`TreeSupport.cpp:972-973`;
                // the BLOCKER call passes `nullptr`, `:974`). The classic generator
                // asks for it with `nullptr` (`SupportMaterial.cpp:1332`) and never
                // reads it, so collecting it unconditionally costs one `Vec` and keeps
                // one code path for all three styles.
                let mut vertical_enforcer_points: Vec<(crate::point::Vec3f, crate::point::Vec3f)> =
                    Vec::new();
                let enforcers_layers = object.support_enforcers_with_custom_facets(
                    ctx.model_object,
                    Some(&mut vertical_enforcer_points),
                );
                let blockers_layers = object.support_blockers_with_custom_facets(ctx.model_object);

                let region_configs: Vec<&PrintRegionConfig> = regions.iter().map(|r| r.config()).collect();
                let support_params = SupportParameters::new(&SupportContext {
                    print_config: ctx.print_config,
                    object_config: &object_config,
                    slicing_params: &slicing_params,
                    layers: object.layers(),
                    region_configs: &region_configs,
                    object_extruders: &object_extruders,
                })
                .map_err(|e| SlicingError::slicing(format!("support parameters: {e}")))?;

                // `SupportParameters::new` has already resolved `smsDefault` to the
                // concrete style, which is exactly what `TreeSupport::generate()`
                // switches on.
                let organic = support_params.support_style == SupportMaterialStyle::TreeOrganic;
                let support_layers = if support_type.is_tree() {
                    if organic {
                        let mut view = SupportObjectView {
                            print_config: ctx.print_config,
                            object_config: &object_config,
                            slicing_params: &slicing_params,
                            layers: object.layers_mut(),
                            regions,
                            enforcers_layers,
                            blockers_layers,
                            vertical_enforcer_points,
                            has_brim,
                        };
                        generate_tree_support_3d(&mut view, &support_params).support_layers
                    } else {
                        // TreeSlim / TreeStrong / TreeHybrid: the BBS node-graph
                        // generator, which keeps its own collision cache rather than
                        // sharing `tree_model_volumes` (upstream's USE_SUPPORT_3D is 0).
                        let env = crate::support::tree_support::TreeSupportEnvironment {
                            machine_border: crate::support::tree_support::machine_border(
                                ctx.print_config,
                                instance_shift,
                            ),
                            object_bounding_box,
                        };
                        let mut view = SupportObjectView {
                            print_config: ctx.print_config,
                            object_config: &object_config,
                            slicing_params: &slicing_params,
                            layers: object.layers_mut(),
                            regions,
                            enforcers_layers,
                            blockers_layers,
                            vertical_enforcer_points,
                            has_brim,
                        };
                        crate::support::tree_support::generate_tree_support(&mut view, &support_params, &env)
                            .support_layers
                    }
                } else {
                    let generator = PrintObjectSupportMaterial::new(slicing_params, support_params);
                    let mut view = SupportObjectView {
                        print_config: ctx.print_config,
                        object_config: &object_config,
                        slicing_params: &slicing_params,
                        layers: object.layers_mut(),
                        regions,
                        enforcers_layers,
                        blockers_layers,
                        vertical_enforcer_points,
                        has_brim,
                    };
                    generator.generate(&mut view).support_layers
                };
                *object.support_layers_mut() = support_layers;
                ctx.throw_if_canceled()?;
            }
            object.set_done(PrintObjectStep::SupportMaterial, ctx.ctl)?;
            Ok(())
        })?
    }

    /// `PrintObject::detect_overhangs_for_lift()`: the `posDetectOverhangsForLift`
    /// milestone. The body is
    /// [`crate::print_object::PrintObject::detect_overhangs_for_lift`].
    pub fn object_detect_overhangs_for_lift(&mut self, object_idx: usize) -> Result<(), SlicingError> {
        self.with_object(object_idx, |object, ctx| {
            if !object.set_started(PrintObjectStep::DetectOverhangsForLift, ctx.ctl)? {
                return Ok(());
            }
            object.detect_overhangs_for_lift(ctx.print_config);
            object.set_done(PrintObjectStep::DetectOverhangsForLift, ctx.ctl)?;
            Ok(())
        })?
    }

    /// `PrintObject::simplify_extrusion_path()`: the `posSimplifyWall`,
    /// `posSimplifyInfill` and `posSimplifySupportPath` milestones.
    ///
    /// The passes themselves are live (`Layer::simplify_*` are ported).
    pub fn object_simplify_extrusion_path(&mut self, object_idx: usize) -> Result<(), SlicingError> {
        self.with_object(object_idx, |object, ctx| {
            if object.set_started(PrintObjectStep::SimplifyWall, ctx.ctl)? {
                for layer in object.layers_mut() {
                    layer.simplify_wall_extrusion_path(ctx.print_config);
                }
                object.set_done(PrintObjectStep::SimplifyWall, ctx.ctl)?;
            }
            if object.set_started(PrintObjectStep::SimplifyInfill, ctx.ctl)? {
                for layer in object.layers_mut() {
                    layer.simplify_infill_extrusion_path(ctx.print_config);
                }
                object.set_done(PrintObjectStep::SimplifyInfill, ctx.ctl)?;
            }
            if object.set_started(PrintObjectStep::SimplifySupportPath, ctx.ctl)? {
                for layer in object.support_layers_mut() {
                    layer.simplify_support_extrusion_path(ctx.print_config);
                }
                object.set_done(PrintObjectStep::SimplifySupportPath, ctx.ctl)?;
            }
            if object.set_started(PrintObjectStep::SimplifyPath, ctx.ctl)? {
                object.set_done(PrintObjectStep::SimplifyPath, ctx.ctl)?;
            }
            Ok(())
        })?
    }

    /// `Print::_make_skirt()`.
    ///
    /// # Not ported
    ///
    /// * The `SkirtType::PerObject` branch writes `PrintObject::m_skirt`, a
    ///   member the port does not carry (nothing reads it yet — the G-code
    ///   generator is another agent's file). The combined branch below is the one
    ///   the default config takes; the per-object branch is flagged as a TODO
    ///   rather than silently folded into the combined skirt.
    ///
    /// Upstream quirk, preserved and pinned by
    /// `make_skirt_records_a_convex_hull_even_with_no_loops`: `distance` keeps
    /// growing across the loop *and* the `m_skirt_convex_hull` offset at the end
    /// uses the final `distance`, so an `stCombined` skirt with
    /// `skirt_loops == 0` still records a convex hull one half-spacing outside
    /// the object hull.
    fn make_skirt(&mut self) -> Result<(), SlicingError> {
        use crate::extrusion_entity::{ExtrusionEntity, ExtrusionLoop, ExtrusionPath};
        use crate::extrusion_role::{ExtrusionLoopRole, ExtrusionRole};
        use crate::libslic3r::{scale_, unscale_};
        use crate::print_config::{DraftShield, SkirtType};

        // Upstream's `_make_skirt` does *not* clear `m_skirt`,
        // `m_skirt_convex_hull` or `m_first_layer_convex_hull` — the `psSkirtBrim`
        // block does, once, before either generator runs. Clearing here would
        // wipe the brim's contribution to the first-layer hull when the skirt is
        // generated after the brim.
        if self.objects.is_empty() {
            return Ok(());
        }

        // How tall the skirt must be. `skirt_height` is expressed in layers, but
        // the objects may have different layer heights, so the `print_z` of the
        // highest layer involved is needed. Unless `has_infinite_skirt()`, the
        // actual skirt may not reach this value, since the print order of the
        // objects on each layer is not guaranteed; it is only guaranteed that a
        // skirt is prepended to the first `skirt_height` layers.
        let infinite = self.has_infinite_skirt();
        let mut skirt_height_z = 0.0f64;
        for object in &self.objects {
            if object.layer_count() == 0 {
                continue;
            }
            let skirt_layers = if infinite {
                object.layer_count()
            } else {
                (self.config.skirt_height().max(0) as usize).min(object.layer_count())
            };
            if skirt_layers == 0 {
                continue;
            }
            skirt_height_z = skirt_height_z.max(object.layers()[skirt_layers - 1].print_z);
        }

        // Collect the points from all the layers contained in the skirt height.
        let mut points: Points = Vec::new();
        for object in &self.objects {
            let mut object_points: Points = Vec::new();
            for layer in object.layers() {
                if layer.print_z > skirt_height_z {
                    break;
                }
                for expoly in &layer.lslices {
                    // Only the outer contour points; the holes are irrelevant for
                    // the convex hull.
                    object_points.extend_from_slice(&expoly.contour.points);
                }
            }
            // The support layers up to `skirt_height_z` contribute
            // `support_fills.collect_points()`.
            for layer in object.support_layers() {
                if layer.layer.print_z > skirt_height_z {
                    break;
                }
                layer.support_fills.collect_points(&mut object_points);
            }
            // Repeat the points for each object copy.
            for instance in object.instances() {
                points.extend(object_points.iter().map(|p| *p + instance.shift));
            }
        }

        // Include the wipe tower.
        points.extend(self.first_layer_wipe_tower_corners(true));

        // Unless the draft shield is enabled, include all the brims as well.
        if self.config.draft_shield() == DraftShield::Disabled {
            points.extend_from_slice(&self.first_layer_convex_hull.points);
        }

        if points.len() < 3 {
            // At least three points are required for a convex hull.
            return Ok(());
        }
        self.throw_if_canceled()?;
        let convex_hull = crate::geometry::convex_hull::convex_hull(points);

        // The skirt may be printed on several layers with distinct layer heights,
        // but the loops must be aligned, so the width / spacing cannot vary.
        // Upstream TODO: use each extruder's own flow.
        let initial_layer_print_height = self.skirt_first_layer_height();
        let Some(flow) = self.skirt_flow() else {
            return Ok(());
        };
        let flow = flow.map_err(|e| SlicingError::slicing(e.to_string()))?;
        let spacing = flow.spacing();
        let mm3_per_mm = flow
            .mm3_per_mm()
            .map_err(|e| SlicingError::slicing(e.to_string()))?;

        let mut extruders_e_per_mm: Vec<f64> = Vec::new();
        for extruder_id in self.extruders(false) {
            extruders_e_per_mm.push(skirt_e_per_mm(&self.config, extruder_id, mm3_per_mm));
        }
        if extruders_e_per_mm.is_empty() {
            extruders_e_per_mm.push(0.);
        }

        // The initial offset of the brim inner edge from the object (possible
        // with a support and a raft). The skirt touches the brim if the brim is
        // extruded.
        let mut distance = scale_(self.config.skirt_distance() - spacing as f64 / 2.) as f32;
        // Draw the outlines from outside to inside. Loop while there are fewer
        // skirts than required, or any extruder has not reached the minimum
        // length.
        let mut extruded_length = vec![0.0f64; extruders_e_per_mm.len()];
        if self.config.skirt_type() == SkirtType::Combined {
            let mut i = self.config.skirt_loops().max(0) as i64;
            let mut extruder_idx = 0usize;
            while i > 0 {
                i -= 1;
                self.throw_if_canceled()?;
                // Offset the skirt outside.
                distance += scale_(spacing as f64) as f32;
                // Generate the skirt centerline.
                let loop_polygon = {
                    // BBS: `skirt_distance` is the gap between the skirt and the
                    // outermost brim, so there is no need to add
                    // `max_brim_width`.
                    let loops =
                        crate::clipper_utils::offset_jt(&convex_hull, distance, JoinType::Round, scale_(0.1));
                    let loops = simplify_polygons_tolerance(&loops, scale_(0.05));
                    if loops.is_empty() {
                        break;
                    }
                    loops[0].clone()
                };
                // Extrude the skirt loop.
                let mut path = ExtrusionPath::new(
                    ExtrusionRole::Skirt,
                    // Both of these are overridden at G-code export time.
                    mm3_per_mm,
                    flow.width(),
                    initial_layer_print_height as f32,
                );
                path.polyline = loop_polygon.split_at_first_point();
                let eloop = ExtrusionLoop::from_path(path, ExtrusionLoopRole::Skirt);
                self.skirt.append_entity(ExtrusionEntity::Loop(eloop));
                if self.config.min_skirt_length() > 0. {
                    // The skirt length is limited: sum the total amount of
                    // filament length extruded, in mm.
                    extruded_length[extruder_idx] +=
                        unscale_(crate::multipoint::length(&loop_polygon.points))
                            * extruders_e_per_mm[extruder_idx];
                    if extruded_length[extruder_idx] < self.config.min_skirt_length() {
                        // Not extruded enough yet with the current extruder: add
                        // another loop.
                        if i == 0 {
                            i += 1;
                        }
                    } else {
                        // Enough extruded with the current extruder; extrude with
                        // the next one until the prescribed number of skirt loops
                        // is reached.
                        if extruder_idx + 1 < extruders_e_per_mm.len() {
                            extruder_idx += 1;
                        }
                    }
                }
                // Otherwise the skirt length is not limited and the skirt is
                // extruded with the 1st extruder only.
            }
        } else {
            self.skirt.clear();
        }
        // The loops were generated inside out; reverse so that the outermost
        // contour is printed first.
        self.skirt.reverse();

        // Remember the outer edge of the last skirt line extruded.
        for poly in crate::clipper_utils::offset_jt(
            &convex_hull,
            distance + 0.5 * scale_(spacing as f64) as f32,
            JoinType::Round,
            scale_(0.1),
        ) {
            self.skirt_convex_hull.extend(poly.points);
        }

        if self.config.skirt_type() == SkirtType::PerObject {
            // TODO(skirt-per-object): the per-object skirt writes
            // `PrintObject::m_skirt`, which the port does not carry; see the doc
            // comment.
        }
        Ok(())
    }

    /// `Print::_make_brim()`'s body: the `make_brim` call site in `Print.cpp`
    /// plus the first-layer convex hull it feeds.
    ///
    /// Upstream also runs `_make_skirt()` *before* the brim when the draft shield
    /// is enabled, "so the brim can be trimmed to make room for it"; the ordering
    /// is reproduced in [`Print::process`].
    fn make_brim(&mut self) {
        use crate::libslic3r::scale_;

        self.brim_map.clear();
        self.support_brim_map.clear();
        self.first_layer_convex_hull.points.clear();
        if !self.has_brim() {
            return;
        }
        let mut brim_map = std::mem::take(&mut self.brim_map);
        let mut support_brim_map = std::mem::take(&mut self.support_brim_map);
        let mut islands_area = crate::brim::make_brim(self, &mut brim_map, &mut support_brim_map);
        self.brim_map = brim_map;
        self.support_brim_map = support_brim_map;

        // `SCALED_RESOLUTION` = `scale_(RESOLUTION)` with `RESOLUTION = 0.0125`.
        for poly in islands_area.iter_mut() {
            poly.douglas_peucker(scale_(0.0125));
        }
        for poly in crate::clipper_utils::union_two(&self.first_layer_islands()[..], &islands_area[..]) {
            self.first_layer_convex_hull.points.extend(poly.points);
        }
    }

    /// `Print::first_layer_islands()`.
    pub fn first_layer_islands(&self) -> Polygons {
        use crate::layer::SupportInnerType;
        use crate::libslic3r::scaled_epsilon;

        let mut islands = Polygons::new();
        for object in &self.objects {
            let mut object_islands = Polygons::new();
            if let Some(layer) = object.layers().first() {
                for expoly in &layer.lslices {
                    object_islands.push(expoly.contour.clone());
                }
            }
            if let Some(support_layer) = object.support_layers().first() {
                match support_layer.support_type {
                    SupportInnerType::Normal => support_layer
                        .support_fills
                        .polygons_covered_by_spacing(&mut object_islands, scaled_epsilon() as f32),
                    SupportInnerType::Tree => {
                        for expoly in &support_layer.layer.lslices {
                            object_islands.push(expoly.contour.clone());
                        }
                    }
                }
            }
            islands.reserve(object_islands.len() * object.instances().len());
            for instance in object.instances() {
                for poly in &object_islands {
                    let mut poly = poly.clone();
                    poly.translate(instance.shift);
                    islands.push(poly);
                }
            }
        }
        islands
    }

    /// `Print::process(time_cost_with_cache, use_cache)`.
    ///
    /// The `use_cache` branch (BBS's "load the cached slice data" path) and the
    /// `is_print_object_the_same` de-duplication that assigns `m_shared_object`
    /// are not ported: they only avoid recomputing identical objects and they
    /// need the painting data to compare. Every object is therefore sliced.
    pub fn process(&mut self) -> Result<(), SlicingError> {
        if self.objects.is_empty() {
            return Ok(());
        }

        let n = self.objects.len();

        // Milestone by milestone across all objects, exactly as upstream.
        for i in 0..n {
            self.object_make_perimeters(i)?;
        }
        for i in 0..n {
            self.object_estimate_curled_extrusions(i)?;
        }
        for i in 0..n {
            self.object_infill(i)?;
        }
        for i in 0..n {
            self.object_ironing(i)?;
        }
        // Upstream runs the support generation under `tbb::parallel_for` over the
        // objects. It is sequential here: the generator borrows the `Print` for
        // its config and regions, and the results are per-object anyway, so this
        // can move to `rayon` without changing output whenever that borrow is
        // restructured.
        for i in 0..n {
            self.object_generate_support_material(i)?;
        }
        for i in 0..n {
            self.object_detect_overhangs_for_lift(i)?;
        }

        self.throw_if_canceled()?;

        // psWipeTower / psToolOrdering.
        if self.state.set_started(PrintStep::WipeTower, &self.ctl)? {
            self.process_wipe_tower_step()?;
            self.state.set_done(PrintStep::WipeTower, &self.ctl)?;
        }

        // psSkirtBrim / psSlicingFinished.
        if self.state.set_started(PrintStep::SkirtBrim, &self.ctl)? {
            self.ctl
                .set_status(70, "Generating skirt and brim", slicing_status_flags::DEFAULT);
            self.skirt.clear();
            self.skirt_convex_hull.clear();
            self.first_layer_convex_hull.points.clear();
            let draft_shield = self.config.draft_shield() != crate::print_config::DraftShield::Disabled;
            if self.has_skirt() && draft_shield {
                // With the draft shield active, generate the skirt first so that
                // the brim can be trimmed to make room for it.
                self.make_skirt()?;
            }
            self.make_brim();
            if self.has_skirt() && !draft_shield {
                // Without a draft shield the skirt is placed around the brim, so
                // the brim has to be ready first.
                debug_assert!(self.skirt.entities.is_empty());
                self.make_skirt()?;
            }
            self.finalize_first_layer_convex_hull();
            self.state.set_done(PrintStep::SkirtBrim, &self.ctl)?;
        }

        for i in 0..n {
            self.object_simplify_extrusion_path(i)?;
        }

        // psConflictCheck.
        if self.state.set_started(PrintStep::ConflictCheck, &self.ctl)? {
            // TODO(conflict-check): `ConflictChecker::find_inter_of_lines_in_diff_objs`
            // needs the generated extrusions and the wipe tower.
            self.state.set_done(PrintStep::ConflictCheck, &self.ctl)?;
        }

        self.throw_if_canceled()?;
        Ok(())
    }

    /// `Print::finalize_first_layer_convex_hull()`.
    fn finalize_first_layer_convex_hull(&mut self) {
        let mut pts = std::mem::take(&mut self.first_layer_convex_hull.points);
        pts.extend(self.skirt_convex_hull.iter().copied());
        // Upstream appends the tower's corners after its first-layer-islands
        // fallback (Print.cpp:2839-2846); that fallback is not ported here.
        pts.extend(self.first_layer_wipe_tower_corners(true));
        if pts.is_empty() {
            self.first_layer_convex_hull.points.clear();
            return;
        }
        self.first_layer_convex_hull = crate::geometry::convex_hull::convex_hull(pts);
    }

    /// `Print::print_object_ids()` for a single object id lookup used by the
    /// status callbacks.
    pub(crate) fn object_id_at(&self, idx: usize) -> ObjectId {
        self.objects[idx].id()
    }
}

/// `Geometry::simplify_polygons(polygons, tolerance, &retval)` from
/// libslic3r/Geometry.cpp.
///
/// Upstream quirk, preserved: the contour is closed by repeating the first point
/// before the Douglas-Peucker run and the duplicate is popped afterwards, so the
/// simplification never removes the polygon's first point.
fn simplify_polygons_tolerance(polygons: &[Polygon], tolerance: f64) -> Polygons {
    let mut pp = Polygons::with_capacity(polygons.len());
    for it in polygons {
        let mut pts = it.points.clone();
        if let Some(first) = pts.first().copied() {
            pts.push(first);
        }
        let mut pts = crate::multipoint::douglas_peucker(&pts, tolerance);
        pts.pop();
        pp.push(Polygon::from_points(pts));
    }
    crate::clipper_utils::simplify_polygons(&pp)
}

/// `Extruder(extruder_id, &m_config, m_config.single_extruder_multi_material).e_per_mm(mm3_per_mm)`
/// from `Print::_make_skirt`.
///
/// `PrintConfig` inherits `GCodeConfig` upstream; the port keeps them as separate
/// newtypes over `StaticPrintConfig`, so the `GCodeConfig` slice of the print
/// config is materialized with `ConfigBase::apply`.
fn skirt_e_per_mm(config: &crate::print_config::PrintConfig, extruder_id: u32, mm3_per_mm: f64) -> f64 {
    use crate::print_config::ConfigBase;
    let mut gcode_config = crate::print_config::GCodeConfig::defaults();
    let _ = gcode_config.apply(config, true);
    let e = crate::gcode::extruder::Extruder::new(
        extruder_id,
        &gcode_config,
        config.single_extruder_multi_material(),
    );
    e.e_per_mm(mm3_per_mm)
}
