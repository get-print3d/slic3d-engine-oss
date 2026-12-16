//! `PrintObject::make_perimeters()`, `PrintObject::infill()` and
//! `PrintObject::ironing()` from libslic3r/PrintObject.cpp (OrcaSlicer
//! v2.3.2): the three milestones that drive the per-layer generators.
//!
//! Upstream runs each of them under `tbb::parallel_for` over the layers. The
//! results are per-layer and therefore order independent, so `rayon` is used the
//! same way — with one caveat that shapes the code here:
//! `Layer::make_perimeters` reads the *neighbouring* layers' `lslices` (and one
//! of the upper layer's `LayerRegion::slices`), which upstream reaches through
//! the `upper_layer` / `lower_layer` raw pointers. The port keeps those as
//! indices into `PrintObject::layers`, so a `&mut` walk over the layers cannot
//! also borrow them. The neighbour inputs are therefore snapshotted *before* the
//! parallel walk (`lslices` and the region slices are not written by
//! `make_perimeters`, so the snapshot is exactly what upstream reads).

use rayon::prelude::*;

use crate::layer::LayerNeighbours;
use crate::libslic3r::SlicingError;
use crate::print::{base::slicing_status_flags, PrintObjectStep};

use super::{ObjectStepContext, PrintObject};

impl PrintObject {
    /// `PrintObject::make_perimeters()`, minus the `slice()` prerequisite (the
    /// `Print` sequences that; see [`crate::print::Print::object_make_perimeters`]).
    ///
    /// Upstream quirk, preserved and pinned by
    /// `extra_perimeters_pass_is_dead_upstream`: the "extra perimeters" pass that
    /// thickens the walls under a dome is guarded by an unconditional `continue`
    /// (`//BBS: remove extra_perimeters, always false`), so the whole loop body is
    /// dead. It is *not* ported, and `Surface::extra_perimeters` therefore stays
    /// zero — which is exactly what `PrintObject::prepare_infill`'s
    /// `restore_untyped_slices_no_extra_perimeters` shortcut already assumes.
    pub fn make_perimeters(&mut self, ctx: &ObjectStepContext<'_>) -> Result<(), SlicingError> {
        if !self.set_started(PrintObjectStep::Perimeters, ctx.ctl)? {
            return Ok(());
        }
        ctx.ctl
            .set_status(15, "Generating walls", slicing_status_flags::DEFAULT);

        // Revert the typed slices into untyped slices.
        if self.typed_slices {
            for layer in &mut self.layers {
                layer.restore_untyped_slices();
            }
            ctx.throw_if_canceled()?;
            self.typed_slices = false;
        }

        // Snapshot what `Layer::make_perimeters` reads from its neighbours; see
        // the module doc.
        let lslices: Vec<crate::expolygon::ExPolygons> =
            self.layers.iter().map(|l| l.lslices.clone()).collect();
        let region_slices: Vec<Vec<crate::surface_collection::SurfaceCollection>> = self
            .layers
            .iter()
            .map(|l| l.regions().iter().map(|r| r.slices.clone()).collect())
            .collect();

        let print_config = ctx.print_config;
        let object_config = self.config.clone();
        let all_regions = &ctx.shared_regions.all_regions;

        let results: Vec<Result<(), SlicingError>> = self
            .layers
            .par_iter_mut()
            .map(|layer| {
                ctx.throw_if_canceled()?;
                // `regions[i]` is the `PrintRegion` of `layer.regions()[i]`.
                let layer_regions: Vec<&crate::print_region::PrintRegion> = layer
                    .regions()
                    .iter()
                    .map(|lr| &all_regions[lr.print_object_region_id()])
                    .collect();
                let upper = layer.upper_layer;
                let neighbours = LayerNeighbours {
                    lower_lslices: layer.lower_layer.map(|i| &lslices[i]),
                    upper_lslices: upper.map(|i| &lslices[i]),
                    upper_region_slices: upper.map(|i| region_slices[i].as_slice()),
                };
                layer.make_perimeters(&layer_regions, print_config, &object_config, &neighbours)?;
                Ok(())
            })
            .collect();
        for r in results {
            r?;
        }
        ctx.throw_if_canceled()?;

        self.set_done(PrintObjectStep::Perimeters, ctx.ctl)?;
        Ok(())
    }

    /// `PrintObject::infill()`, minus the `prepare_infill()` prerequisite.
    ///
    /// The adaptive / support octrees and the lightning generator upstream
    /// passes into `Layer::make_fills` were built during `prepare_infill`, by
    /// `bridge_over_infill`; they are read straight off the object here, exactly
    /// as upstream reads `m_adaptive_fill_octrees` and `m_lightning_generator`.
    pub fn infill(&mut self, ctx: &ObjectStepContext<'_>) -> Result<(), SlicingError> {
        if !self.set_started(PrintObjectStep::Infill, ctx.ctl)? {
            return Ok(());
        }
        ctx.ctl
            .set_status(35, "Generating infill toolpath", slicing_status_flags::DEFAULT);

        let bbox = self.bounding_box();
        let print_config = ctx.print_config;
        let object_config = self.config.clone();
        let all_regions = &ctx.shared_regions.all_regions;
        let rotation_template = self.rotation_template_object(ctx);
        let object_fill_data = crate::fill::fill::ObjectFillData {
            adaptive_fill_octree: self.adaptive_fill_octrees.0.as_ref(),
            support_fill_octree: self.adaptive_fill_octrees.1.as_ref(),
            lightning_generator: self.lightning_generator.as_ref(),
            rotation_template: Some(&rotation_template),
        };
        // `layer.object()->trafo()`, for `align_infill_direction_to_model`.
        let object_trafo = self.trafo;

        let results: Vec<Result<(), SlicingError>> = self
            .layers
            .par_iter_mut()
            .map(|layer| {
                ctx.throw_if_canceled()?;
                layer.make_fills(
                    all_regions,
                    &bbox,
                    print_config,
                    &object_config,
                    object_fill_data,
                    object_trafo,
                );
                Ok(())
            })
            .collect();
        for r in results {
            r?;
        }
        ctx.throw_if_canceled()?;

        // Upstream note: we could free memory now, but this would make the step
        // not idempotent.
        self.set_done(PrintObjectStep::Infill, ctx.ctl)?;
        Ok(())
    }

    /// `PrintObject::estimate_curled_extrusions()`, minus the milestone
    /// bookkeeping the caller does.
    ///
    /// Fills `Layer::curled_lines` from
    /// [`crate::support::support_spots_generator::estimate_malformations`], but
    /// only when some printing region has `enable_overhang_speed` — the curled
    /// lines exist solely to slow the head down over them.
    ///
    /// # Upstream quirks, preserved
    ///
    /// * `float support_flow_width = support_material_flow(this, layer_height).width();`
    ///   is computed and never used: it was the argument of
    ///   `estimate_supports_malformations`, which is inside
    ///   `SupportSpotsGenerator`'s block comment. It is not ported.
    /// * `//this->set_done(posEstimateCurledExtrusions);` is commented out
    ///   upstream, so the milestone never completes and the pass re-runs on
    ///   every `process()`. `estimate_malformations` clears `curled_lines`
    ///   first, so re-running is idempotent. The caller in
    ///   `crate::print::process` does call `set_done`; that difference is the
    ///   caller's, not this function's.
    ///
    /// # Deviation
    ///
    /// Upstream reads the acceleration from `print()->default_object_config()`,
    /// the *print's* default `PrintObjectConfig`. `ObjectStepContext` carries
    /// only this object's resolved config, so `inner_wall_acceleration` comes
    /// from there; the two differ only for an object that overrides the key.
    pub fn estimate_curled_extrusions(&mut self, ctx: &ObjectStepContext<'_>) -> Result<(), SlicingError> {
        let any_overhang_speed =
            (0..ctx.num_printing_regions()).any(|i| ctx.printing_region(i).config().enable_overhang_speed());
        if !any_overhang_speed {
            return Ok(());
        }
        let params = crate::support::support_spots_generator::Params::new(
            ctx.print_config.filament_type(),
            self.config.inner_wall_acceleration() as f32,
            self.config.raft_layers(),
            self.config.brim_type(),
            self.config.brim_width() as f32,
        );
        let object_config = self.config.clone();
        crate::support::support_spots_generator::estimate_malformations(
            &mut self.layers,
            &ctx.shared_regions.all_regions,
            ctx.print_config,
            &object_config,
            &params,
        );
        ctx.throw_if_canceled()?;
        Ok(())
    }

    /// What `calculate_infill_rotation_angle` reads through `layer.object()`:
    /// the layer stack, `height()`, `config().layer_height` and
    /// `print()->default_region_config().{bottom,top}_shell_layers`.
    ///
    /// Deviation: `ObjectStepContext` carries no `Print::default_region_config()`,
    /// so the shell counts come from the object's first region, which is that
    /// config with the object's and its first volume's overrides applied. They
    /// differ only when a per-object or per-volume setting overrides
    /// `bottom_shell_layers` / `top_shell_layers`, and only the `B` / `T`
    /// template counts read them.
    pub(crate) fn rotation_template_object(
        &self,
        ctx: &ObjectStepContext<'_>,
    ) -> crate::fill::fill::RotationTemplateObject {
        let (bottom, top) = ctx
            .shared_regions
            .all_regions
            .first()
            .map(|r| (r.config().bottom_shell_layers(), r.config().top_shell_layers()))
            .unwrap_or((0, 0));
        crate::fill::fill::RotationTemplateObject::from_layers(
            &self.layers,
            self.height(),
            self.config.layer_height(),
            bottom,
            top,
        )
    }

    /// `PrintObject::ironing()`.
    pub fn ironing(&mut self, ctx: &ObjectStepContext<'_>) -> Result<(), SlicingError> {
        if !self.set_started(PrintObjectStep::Ironing, ctx.ctl)? {
            return Ok(());
        }
        let bbox = self.bounding_box();
        let print_config = ctx.print_config;
        let object_config = self.config.clone();
        let all_regions = &ctx.shared_regions.all_regions;
        let rotation_template = self.rotation_template_object(ctx);
        let object_fill_data = crate::fill::fill::ObjectFillData {
            rotation_template: Some(&rotation_template),
            ..Default::default()
        };

        // Ironing starts at layer 0 so that all surfaces can be ironed.
        let results: Vec<Result<(), SlicingError>> = self
            .layers
            .par_iter_mut()
            .map(|layer| {
                ctx.throw_if_canceled()?;
                layer.make_ironing(all_regions, &bbox, print_config, &object_config, object_fill_data);
                Ok(())
            })
            .collect();
        for r in results {
            r?;
        }
        ctx.throw_if_canceled()?;
        self.set_done(PrintObjectStep::Ironing, ctx.ctl)?;
        Ok(())
    }
}
