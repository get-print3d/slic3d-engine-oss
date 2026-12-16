//! Port of libslic3r/Fill/FillLightning.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! The filler itself is three lines; everything it needs lives in
//! [`super::lightning`].
//!
//! `build_generator(print_object, throw_on_cancel)` is not here: it is a
//! one-line forward to the generator's constructor, and that constructor's
//! `PrintObject` argument is what `PrintObject::prepare_lightning_infill_data()`
//! supplies. See [`super::lightning::generator`] for the exact call the
//! `PrintObject` side has to make.

use crate::expolygon::{to_polygons as expolygon_to_polygons, ExPolygon};
use crate::libslic3r::{scaled, CoordT};
use crate::point::Point;
use crate::polyline::Polylines;

use super::fill_base::{chain_or_connect_infill, multiline_fill, Fill, FillBase, FillParams};
use super::lightning::generator::Generator;

/// `Slic3r::FillLightning::Filler`.
#[derive(Debug, Clone, Default)]
pub struct Filler<'a> {
    pub base: FillBase<'a>,
    /// `FillLightning::Generator *generator`, built once per print object by
    /// `build_generator()`.
    ///
    /// TODO(print-object): still `None` in production — nothing calls
    /// `PrintObject::prepare_lightning_infill_data()` yet, so
    /// [`Fill::fill_surface_single`] below emits nothing. The generator itself is
    /// ported and tested.
    pub generator: Option<&'a Generator>,
}

impl<'a> Fill<'a> for Filler<'a> {
    fn base(&self) -> &FillBase<'a> {
        &self.base
    }
    fn base_mut(&mut self) -> &mut FillBase<'a> {
        &mut self.base
    }
    /// `dynamic_cast<FillLightning::Filler *>(f.get())->generator = ...` from
    /// `Layer::make_fills`.
    fn set_lightning_generator(&mut self, generator: Option<&'a Generator>) {
        self.generator = generator;
    }
    fn is_self_crossing(&self) -> bool {
        false
    }
    /// Let the G-code export reorder the infill lines.
    fn no_sort(&self) -> bool {
        false
    }

    /// `FillLightning::Filler::_fill_surface_single`.
    ///
    /// Upstream dereferences `generator` unconditionally; without one there are
    /// no trees for this layer and nothing can be emitted, so the surface is
    /// skipped rather than crashed on.
    fn fill_surface_single(
        &mut self,
        params: &FillParams<'a>,
        _thickness_layers: u16,
        _direction: (f32, Point),
        expolygon: ExPolygon,
        polylines_out: &mut Polylines,
    ) {
        let Some(generator) = self.generator else {
            return;
        };
        let Some((layer, forest)) = generator.trees_for_layer(self.base.layer_id) else {
            return;
        };
        let mut fill_lines = layer.convert_to_lines(
            forest,
            &expolygon_to_polygons(&expolygon),
            scaled(0.5 * self.base.spacing - self.base.overlap) as CoordT,
        );

        // Apply the multiline offset if needed.
        multiline_fill(&mut fill_lines, params, self.base.spacing as f32);

        chain_or_connect_infill(fill_lines, &expolygon, polylines_out, self.base.spacing, params);
    }
}
