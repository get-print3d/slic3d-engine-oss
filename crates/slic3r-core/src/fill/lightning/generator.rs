//! Port of libslic3r/Fill/Lightning/Generator.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! The whole-object half of lightning infill: it walks the print object from the
//! top down, computing the internal overhang each layer has to support and
//! growing the forest of trees that supports it.
//!
//! # Boundary with `PrintObject`
//!
//! Upstream's constructor is `Generator(const PrintObject&, throw_on_cancel)`
//! and it reaches through the object for four things: the print / object /
//! region configs, and the `stInternal` + `stInternalVoid` fill surfaces of every
//! layer. `PrintObject.cpp` is not in this module's scope, so the constructor is
//! split in two here:
//!
//! * [`GeneratorParams`] carries the four scalars the config chain produces, and
//!   [`GeneratorParams::from_config`] derives them exactly as the constructor
//!   does;
//! * [`Generator::new`] takes those parameters plus `infill_surfaces_per_layer`,
//!   the per-layer `Polygons` of `stInternal` and `stInternalVoid` fill surfaces,
//!   bottom layer first.
//!
//! **TODO(print-object): the caller that has to be written on the `PrintObject`
//! side is `PrintObject::prepare_lightning_infill_data()`, whose body is**
//!
//! ```text
//! FillLightning::Generator::new(
//!     FillLightning::GeneratorParams::from_config(
//!         /* max_nozzle_diameter */ *print().config().nozzle_diameter().iter().max(),
//!         /* sparse_infill_line_width */ region_config.sparse_infill_line_width(),
//!         /* line_width             */ config().line_width(),
//!         /* sparse_infill_density  */ region_config.sparse_infill_density(),
//!         /* layer_height           */ config().layer_height()),
//!     /* infill_surfaces_per_layer */ layers().iter().map(|layer|
//!         layer.regions().iter()
//!             .flat_map(|lr| lr.fill_surfaces.iter())
//!             .filter(|s| matches!(s.surface_type, SurfaceType::Internal | SurfaceType::InternalVoid))
//!             .flat_map(surface::to_polygons)
//!             .collect())
//!         .collect(),
//!     &throw_on_cancel)
//! ```
//!
//! where `region_config` is `shared_regions().all_regions.front().config()`, as
//! upstream's constructor spells it.
//!
//! # Not ported
//!
//! `Generator::generateTreesforSupport` and the second constructor it belongs to:
//! they are BBS's reuse of this generator for *support* material, driven from
//! `TreeSupport`, and are reached only from `support/**`.

use crate::bounding_box::BoundingBox;
use crate::clipper_utils::{diff, offset, ApplySafetyOffset};
use crate::edge_grid::Grid;
use crate::flow::{Flow, FlowRole};
use crate::libslic3r::{scaled, CoordT, SlicingError, EPSILON};
use crate::polygon::{get_extents_polygons, Polygons};

use super::layer::Layer;
use super::tree_node::{locator_cell_size, Forest};

/// The scalars `Generator::Generator(const PrintObject&, ...)` derives from the
/// config chain before it touches any geometry.
#[derive(Debug, Clone, Copy)]
pub struct GeneratorParams {
    /// `m_infill_extrusion_width`, scaled.
    pub infill_extrusion_width: f32,
    /// `m_supporting_radius`: how far each piece of infill can support skin in
    /// the layer above.
    pub supporting_radius: CoordT,
    /// `m_wall_supporting_radius`: how far a wall can support the wall above it.
    pub wall_supporting_radius: CoordT,
    /// `m_prune_length`: how far each piece of infill can support other infill in
    /// the layer above.
    pub prune_length: CoordT,
    /// `m_straightening_max_distance`: how far a line may be shifted in order to
    /// straighten it out.
    pub straightening_max_distance: CoordT,
}

impl GeneratorParams {
    /// The body of `Generator::Generator(const PrintObject&, ...)` down to
    /// `generateInitialInternalOverhangs`.
    ///
    /// `sparse_infill_line_width` and `line_width` are the *resolved* absolute
    /// values (`get_abs_value(max_nozzle_diameter)`), in millimetres.
    pub fn from_config(
        max_nozzle_diameter: f64,
        sparse_infill_line_width: f64,
        line_width: f64,
        sparse_infill_density: f64,
        layer_height: f64,
    ) -> Self {
        let default_infill_extrusion_width =
            Flow::auto_extrusion_width(FlowRole::Infill, max_nozzle_diameter as f32);
        // Note: there's not going to be a layer below the first one, so the
        // 'initial layer height' does not have to be taken into account.
        let layer_thickness = scaled(layer_height) as f64;

        let mut infill_extrusion_width = scaled(sparse_infill_line_width) as f32;
        // Orca: fix the lightning infill divide by zero when the infill line
        // width is set to 0. First try the default line width; if that is not
        // provided either, fall back on a sane default from the nozzle diameter.
        if (infill_extrusion_width as f64) < EPSILON {
            infill_extrusion_width = scaled(if line_width < EPSILON {
                default_infill_extrusion_width as f64
            } else {
                line_width
            }) as f32;
        }

        // `coord_t(m_infill_extrusion_width) * 100 / region_config.sparse_infill_density`:
        // the numerator truncates to `coord_t` first, then the whole quotient is
        // truncated again by the assignment.
        let supporting_radius =
            ((infill_extrusion_width as CoordT * 100) as f64 / sparse_infill_density) as CoordT;

        // 45 degrees each.
        let lightning_infill_overhang_angle = std::f64::consts::FRAC_PI_4;
        let lightning_infill_prune_angle = std::f64::consts::FRAC_PI_4;
        let lightning_infill_straightening_angle = std::f64::consts::FRAC_PI_4;

        Self {
            infill_extrusion_width,
            supporting_radius,
            wall_supporting_radius: (layer_thickness * lightning_infill_overhang_angle.tan()) as CoordT,
            prune_length: (layer_thickness * lightning_infill_prune_angle.tan()) as CoordT,
            straightening_max_distance: (layer_thickness * lightning_infill_straightening_angle.tan())
                as CoordT,
        }
    }
}

/// `Slic3r::FillLightning::Generator`.
#[derive(Debug, Clone)]
pub struct Generator {
    params: GeneratorParams,
    /// `m_overhang_per_layer`.
    overhang_per_layer: Vec<Polygons>,
    /// `m_lightning_layers`.
    lightning_layers: Vec<Layer>,
    /// `bboxs`.
    bboxs: Vec<BoundingBox>,
    /// The arena every `NodeSPtr` of every layer lives in.
    forest: Forest,
}

impl Generator {
    /// `Generator::Generator(const PrintObject&, throw_on_cancel_callback)`, with
    /// the `PrintObject` reduced to the data it actually reads. See the module
    /// doc for the call the `PrintObject` side has to make.
    ///
    /// `infill_surfaces_per_layer[i]` holds the `stInternal` and `stInternalVoid`
    /// fill surfaces of layer `i`, bottom layer first.
    pub fn new(
        params: GeneratorParams,
        infill_surfaces_per_layer: Vec<Polygons>,
        throw_on_cancel: &dyn Fn() -> Result<(), SlicingError>,
    ) -> Result<Self, SlicingError> {
        let mut generator = Generator {
            params,
            overhang_per_layer: Vec::new(),
            lightning_layers: Vec::new(),
            bboxs: Vec::new(),
            forest: Forest::new(),
        };
        generator.generate_initial_internal_overhangs(&infill_surfaces_per_layer, throw_on_cancel)?;
        generator.generate_trees(&infill_surfaces_per_layer, throw_on_cancel)?;
        Ok(generator)
    }

    /// `Generator::infilll_extrusion_width()` (upstream's spelling included).
    #[inline]
    pub fn infill_extrusion_width(&self) -> f32 {
        self.params.infill_extrusion_width
    }

    /// `Generator::Overhangs()`.
    #[inline]
    pub fn overhangs(&self) -> &[Polygons] {
        &self.overhang_per_layer
    }

    #[inline]
    pub fn layer_count(&self) -> usize {
        self.lightning_layers.len()
    }

    /// `Generator::getTreesForLayer(layer_id)`, plus the arena the returned
    /// layer's node indices point into.
    pub fn trees_for_layer(&self, layer_id: usize) -> Option<(&Layer, &Forest)> {
        self.lightning_layers
            .get(layer_id)
            .map(|layer| (layer, &self.forest))
    }

    /// `Generator::generateInitialInternalOverhangs(print_object, throw_on_cancel)`.
    fn generate_initial_internal_overhangs(
        &mut self,
        infill_surfaces_per_layer: &[Polygons],
        throw_on_cancel: &dyn Fn() -> Result<(), SlicingError>,
    ) -> Result<(), SlicingError> {
        self.overhang_per_layer = vec![Polygons::new(); infill_surfaces_per_layer.len()];

        let mut infill_area_above = Polygons::new();
        // Iterate from top to bottom, subtracting the overhang areas above from
        // the overhang areas on the layer below, to get only the overhang in the
        // top layer where it is overhanging.
        for layer_nr in (0..infill_surfaces_per_layer.len()).rev() {
            throw_on_cancel()?;
            let infill_area_here = infill_surfaces_per_layer[layer_nr].clone();

            // Remove the part of the infill area that is already supported by the
            // walls.
            let overhang = diff(
                &offset(&infill_area_here, -(self.params.wall_supporting_radius as f32)),
                &infill_area_above,
                ApplySafetyOffset::No,
            );

            self.overhang_per_layer[layer_nr] = overhang;
            infill_area_above = infill_area_here;
        }
        Ok(())
    }

    /// `Generator::generateTrees(print_object, throw_on_cancel)`.
    fn generate_trees(
        &mut self,
        infill_outlines: &[Polygons],
        throw_on_cancel: &dyn Fn() -> Result<(), SlicingError>,
    ) -> Result<(), SlicingError> {
        let locator_cell_size = locator_cell_size();
        self.lightning_layers = vec![Layer::default(); infill_outlines.len()];
        self.bboxs = vec![BoundingBox::default(); infill_outlines.len()];
        if infill_outlines.is_empty() {
            return Ok(());
        }

        // For various operations it is beneficial to quickly locate nearby
        // features on the polygon.
        let top_layer_id = infill_outlines.len() - 1;
        let mut outlines_locator: Grid<'_> = Grid::new();
        outlines_locator
            .set_bbox(get_extents_polygons(&infill_outlines[top_layer_id]).inflated(scaled_epsilon()));
        outlines_locator.create_from_polygons(&infill_outlines[top_layer_id], locator_cell_size);

        // For each layer from top to bottom.
        for layer_id in (0..=top_layer_id).rev() {
            throw_on_cancel()?;
            let current_outlines = &infill_outlines[layer_id];
            let current_outlines_bbox = get_extents_polygons(current_outlines);
            self.bboxs[layer_id] = current_outlines_bbox;

            // Register all trees propagated from the previous layer as
            // to-be-reconnected.
            let to_be_reconnected_tree_roots = self.lightning_layers[layer_id].tree_roots.clone();

            let mut current_lightning_layer = std::mem::take(&mut self.lightning_layers[layer_id]);
            current_lightning_layer.generate_new_trees(
                &mut self.forest,
                &self.overhang_per_layer[layer_id],
                current_outlines,
                &current_outlines_bbox,
                &outlines_locator,
                self.params.supporting_radius,
                self.params.wall_supporting_radius,
            );
            current_lightning_layer.reconnect_roots(
                &mut self.forest,
                &to_be_reconnected_tree_roots,
                current_outlines,
                &current_outlines_bbox,
                &outlines_locator,
                self.params.supporting_radius,
                self.params.wall_supporting_radius,
            );

            // Initialize the trees for the next lower layer from the current one.
            if layer_id == 0 {
                self.lightning_layers[layer_id] = current_lightning_layer;
                return Ok(());
            }

            let below_outlines = &infill_outlines[layer_id - 1];
            let mut below_outlines_bbox = get_extents_polygons(below_outlines).inflated(scaled_epsilon());
            if outlines_locator.bbox().defined {
                below_outlines_bbox.merge_bbox(outlines_locator.bbox());
            }
            if !current_lightning_layer.tree_roots.is_empty() {
                below_outlines_bbox.merge_bbox(
                    &self
                        .forest
                        .get_extents_roots(&current_lightning_layer.tree_roots)
                        .inflated(scaled_epsilon()),
                );
            }

            outlines_locator.set_bbox(below_outlines_bbox);
            outlines_locator.create_from_polygons(below_outlines, locator_cell_size);

            let mut lower_trees = std::mem::take(&mut self.lightning_layers[layer_id - 1].tree_roots);
            for &tree in &current_lightning_layer.tree_roots {
                self.forest.propagate_to_next_layer(
                    tree,
                    &mut lower_trees,
                    below_outlines,
                    &outlines_locator,
                    self.params.prune_length,
                    self.params.straightening_max_distance,
                    locator_cell_size / 2,
                );
            }
            self.lightning_layers[layer_id - 1].tree_roots = lower_trees;
            self.lightning_layers[layer_id] = current_lightning_layer;
        }
        Ok(())
    }
}

/// `SCALED_EPSILON` as the `coord_t` `BoundingBox::inflated` wants.
#[inline]
fn scaled_epsilon() -> f64 {
    crate::libslic3r::scaled_epsilon()
}
