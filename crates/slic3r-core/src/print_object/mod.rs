//! Port of libslic3r/PrintObject.cpp and the `PrintObject` class declared in
//! libslic3r/Print.hpp (OrcaSlicer v2.3.2). The slicing step
//! (`PrintObjectSlice.cpp`) lives in [`mod@slice`].
//!
//! # Ownership model
//!
//! See the table at the top of [`crate::print`]. In short:
//!
//! * `PrintObject` is owned **by value** by [`crate::print::Print`]; its index in
//!   `Print::objects` is its handle.
//! * `m_layers` / `m_support_layers` are `Vec<Layer>` / `Vec<SupportLayer>` owned
//!   by value, exactly as [`crate::layer`] asks for; `Layer::upper_layer` /
//!   `lower_layer` are indices linked by [`crate::layer::link_layers`].
//! * `m_print` (the back-pointer to the owning `Print`) is **not stored**.
//!   Everything upstream reaches through it — `print()->config()`,
//!   `print()->throw_if_canceled()`, `printing_region(i)` — arrives as an
//!   [`ObjectStepContext`], which the `Print` builds before entering a step.
//! * `m_shared_regions` becomes [`PrintObject::shared_regions_id`], an index into
//!   `Print::shared_regions`.
//! * `m_model_object` becomes [`PrintObject::model_object_id`]; the `ModelObject`
//!   body lives in `Print::model`.
//!
//! # Live vs stubbed pipeline steps
//!
//! | step | state |
//! |---|---|
//! | `posSlice` | **live** — [`PrintObject::slice`] |
//! | `posPerimeters` | **live** — [`PrintObject::make_perimeters`] |
//! | `posEstimateCurledExtrusions` | **live** — runs on `support_spots_generator` |
//! | `posPrepareInfill` | **live** — see [`PrintObject::prepare_infill`] and the table below |
//! | `posInfill`, `posIroning` | **live** — [`PrintObject::infill`] / [`PrintObject::ironing`] |
//! | `posSupportMaterial` | **live** — `support/`'s three generators, driven from `print/process.rs`; painted enforcers and blockers arrive through [`PrintObject::project_and_append_custom_facets`] |
//! | `posSimplifyPath` / `posSimplifyWall` / `posSimplifyInfill` / `posSimplifySupportPath` | **live** |
//! | `posDetectOverhangsForLift` | the step body is ported in `print_object/overhangs_for_lift.rs`; the call from `print/process.rs` and the lift-type choice in `gcode/export.rs` are not wired yet |
//!
//! Inside `posPrepareInfill`:
//!
//! | pass | state |
//! |---|---|
//! | `detect_surfaces_type` | **live** — [`PrintObject::detect_surfaces_type`] |
//! | `LayerRegion::prepare_fill_surfaces` | **live** (`layer_region.rs`) |
//! | `discover_vertical_shells` | **live** — [`PrintObject::discover_vertical_shells`] |
//! | `discover_horizontal_shells` | **live** — [`PrintObject::discover_horizontal_shells`] |
//! | `process_external_surfaces` | **live** — [`PrintObject::process_external_surfaces`] over `LayerRegion::process_external_surfaces` |
//! | `clip_fill_surfaces` | **live** — [`PrintObject::clip_fill_surfaces`]; dead in practice, see [`INFILL_ONLY_WHERE_NEEDED`] |
//! | `bridge_over_infill` | **live** (`shells.rs`) — see [`PrintObject::bridge_over_infill`] |
//! | `combine_infill` | **live** — [`PrintObject::combine_infill`] |
//!
//! Every `posPrepareInfill` pass downstream of `detect_surfaces_type` reads
//! `LayerRegion::fill_surfaces`, which is filled by trimming the typed slices
//! with `LayerRegion::fill_expolygons` — and only the perimeter generator
//! produces those. `posPerimeters` is now live, so they run on real input.
//!
//! # Not ported
//!
//! * `_transform_hole_to_polyholes`, `apply_conical_overhang`,
//!   `detect_overhangs_for_lift`, `is_support_necessary`,
//!   `remove_bridges_from_contacts`, `groupingVolumesForBrim` and the
//!   `firstLayerObjSliceByGroups` machinery: BBS features layered on top of the
//!   slice step, none of which the FFF pipeline needs to produce G-code.
//! * `apply_mm_segmentation` / `apply_fuzzy_skin_segmentation`: the painting data
//!   (`FacetsAnnotation`) is not ported in `model.rs`, so
//!   `is_mm_painted()` / `is_fuzzy_skin_painted()` are always false and both
//!   passes are unreachable. Called out at the top of [`mod@slice`].
//! * `detect_extruder_geometric_unprintables`, `get_first_layer_bbox`,
//!   `get_certain_layers`, `copy_layers_from_shared_object` and the
//!   `m_shared_object` de-duplication: BBS multi-plate / preview bookkeeping.
//! * `project_triangles_to_slabs`: the `seam == true` half of
//!   `project_and_append_custom_facets`, dead at this pin (every caller passes
//!   `false`). The `seam == false` half — painted support enforcers and blockers —
//!   is live, see [`PrintObject::project_and_append_custom_facets`].
//! * `prepare_adaptive_infill_data` / `prepare_lightning_infill_data` (Fill wave),
//!   `alloc_tree_support_preview_cache`.

pub mod slice;

use crate::bounding_box::BoundingBox;
use crate::layer::{zs_from_layers, Layer, SupportLayer};
use crate::libslic3r::{unscale, CoordF, SlicingError, EPSILON};
use crate::model::{ModelObject, ObjectId};
use crate::point::{Point, Transform3d, Vec3crd, Vec3d, Vec3f};
use crate::polygon::Polygons;
use crate::print::base::{PrintController, PrintState};
use crate::print::{PrintInstance, PrintInstances, PrintObjectRegions, PrintObjectStep};
use crate::print_config::{BrimType, ConfigBase, PrintConfig, PrintObjectConfig};
use crate::print_region::PrintRegion;
use crate::slicing::SlicingParameters;
use crate::triangle_mesh_slicer::slice_mesh_slabs;
use crate::triangle_selector::EnforcerBlockerType;

mod config;
mod generators;
pub mod infill_data;
mod infill_prep;
mod invalidate;
pub mod overhangs_for_lift;
mod shells;
mod slicing_params;
mod surfaces;

pub use config::{object_config_from_model_object, region_config_from_model_volume};
pub use infill_data::{triangulate_expolygon_3d, LightningGeneratorSlot};
pub use slice::{GroupedVolumeSlices, VolumeSlices};
pub use slicing_params::{
    layer_height_profile_from_ranges, max_layer_height_from_nozzle, min_layer_height_from_nozzle,
    slicing_parameters_from_config,
};

/// Everything a `PrintObject` step needs from its owning [`crate::print::Print`],
/// bundled so that `PrintObject` needs no back-pointer.
///
/// Upstream these are `m_print->config()`, `m_print->throw_if_canceled()` and
/// `m_shared_regions->all_regions`.
pub struct ObjectStepContext<'a> {
    /// `PrintObject::print()->config()`.
    pub print_config: &'a PrintConfig,
    /// `PrintObject::shared_regions()`.
    pub shared_regions: &'a PrintObjectRegions,
    /// The `ModelObject` this `PrintObject` was generated from.
    pub model_object: &'a ModelObject,
    /// The status / cancellation half of `PrintBase`.
    pub ctl: &'a PrintController,
}

impl ObjectStepContext<'_> {
    /// `PrintObject::printing_region(idx)`.
    #[inline]
    pub fn printing_region(&self, idx: usize) -> &PrintRegion {
        &self.shared_regions.all_regions[idx]
    }

    /// `PrintObject::num_printing_regions()`.
    #[inline]
    pub fn num_printing_regions(&self) -> usize {
        self.shared_regions.all_regions.len()
    }

    /// `PrintObject::print()->throw_if_canceled()`.
    #[inline]
    pub fn throw_if_canceled(&self) -> Result<(), SlicingError> {
        self.ctl.throw_if_canceled()
    }
}

/// `class PrintObject`.
#[derive(Debug)]
pub struct PrintObject {
    id: ObjectId,
    /// `PrintObjectBase::m_model_object`, by id — the body lives in `Print::model`.
    model_object_id: ObjectId,

    /// `m_size`: XYZ in scaled coordinates. The size might not be quite snug in
    /// the XY plane.
    pub(crate) size: Vec3crd,
    /// `m_max_z`.
    pub(crate) max_z: f64,
    pub(crate) config: PrintObjectConfig,
    /// `m_trafo`: translation in Z + rotation + scaling / mirroring.
    pub(crate) trafo: Transform3d,
    /// `m_instances`: `Point` objects in scaled G-code coordinates.
    pub(crate) instances: PrintInstances,
    /// `m_center_offset`: the mesh is centered before being thrown at Clipper so
    /// that Clipper's fixed coordinates require fewer bits. This is the adjustment
    /// of the object's coordinate system towards the `PrintObject`'s.
    pub(crate) center_offset: Point,

    /// `m_shared_regions`, as an index into `Print::shared_regions`.
    pub(crate) shared_regions_id: Option<usize>,

    pub(crate) slicing_params: SlicingParameters,
    /// `m_layers`, owned by value.
    pub(crate) layers: Vec<Layer>,
    /// `m_support_layers`, owned by value.
    pub(crate) support_layers: Vec<SupportLayer>,

    /// `m_typed_slices`: set once `LayerRegion::slices` has been split into
    /// top / internal / bottom, so the next `make_perimeters()` performs a
    /// `union()` before computing loops.
    pub(crate) typed_slices: bool,

    /// `firstLayerObjSliceByVolume`: the per-volume slices kept by BBS for the
    /// brim generator.
    pub(crate) first_layer_obj_slice_by_volume: Vec<slice::VolumeSlices>,
    /// `firstLayerObjSliceByGroups`: the first layer's slices grouped by the
    /// connected components of the object's volumes, produced by
    /// `groupingVolumesForBrim`. Only [`crate::brim`] reads it.
    pub(crate) first_layer_obj_groups: Vec<slice::GroupedVolumeSlices>,

    /// `m_adaptive_fill_octrees`: the adaptive-cubic and support-cubic octrees,
    /// built once per object by
    /// [`PrintObject::prepare_adaptive_infill_data`] inside `bridge_over_infill`
    /// and read by [`PrintObject::infill`].
    pub(crate) adaptive_fill_octrees: (
        Option<crate::fill::fill_adaptive::Octree>,
        Option<crate::fill::fill_adaptive::Octree>,
    ),
    /// `m_lightning_generator`, built by
    /// [`PrintObject::prepare_lightning_infill_data`] in the same place.
    pub(crate) lightning_generator: LightningGeneratorSlot,

    /// `m_state`.
    pub(crate) state: PrintState<PrintObjectStep>,

    /// SoftFever: object id.
    pub(crate) soft_fever_id: usize,
}

/// `PrintObject::clip_multipart_objects`.
///
/// A `static bool` upstream; the GUI never flips it, so it is a constant here.
pub const CLIP_MULTIPART_OBJECTS: bool = true;

/// `PrintObject::infill_only_where_needed`.
pub const INFILL_ONLY_WHERE_NEEDED: bool = false;

impl PrintObject {
    /// `PrintObject(Print*, ModelObject*, const Transform3d&, PrintInstances&&)`.
    ///
    /// The `Print*` argument is gone (no back-pointer) and the `ModelObject*`
    /// becomes its id plus the pieces of it the constructor reads.
    pub fn new(model_object: &ModelObject, trafo: Transform3d, instances: PrintInstances) -> Self {
        // The index of the ModelInstance the first PrintInstance was generated
        // from; upstream reads it through `instances.front().model_instance`.
        let first_instance_idx = instances
            .first()
            .and_then(|i| {
                model_object
                    .instances
                    .iter()
                    .position(|mi| mi.id() == i.model_instance_id)
            })
            .unwrap_or(0);
        let mut out = Self {
            id: crate::model::generate_new_object_id(),
            model_object_id: model_object.id(),
            size: Vec3crd::zero(),
            max_z: 0.,
            config: PrintObjectConfig::defaults(),
            trafo,
            instances: Vec::new(),
            center_offset: Point::new(0, 0),
            shared_regions_id: None,
            slicing_params: SlicingParameters::default(),
            layers: Vec::new(),
            support_layers: Vec::new(),
            typed_slices: false,
            adaptive_fill_octrees: (None, None),
            lightning_generator: LightningGeneratorSlot::default(),
            first_layer_obj_slice_by_volume: Vec::new(),
            first_layer_obj_groups: Vec::new(),
            state: PrintState::new(),
            soft_fever_id: 0,
        };
        if !model_object.instances.is_empty() {
            out.init_geometry(model_object, first_instance_idx);
        }
        out.set_instances_unchecked(instances);
        out
    }

    /// The body of upstream's `PrintObject` constructor that derives `m_size`,
    /// `m_center_offset` and the centering half of `m_trafo` from the transformed
    /// raw mesh bounding box.
    fn init_geometry(&mut self, model_object: &ModelObject, first_instance_idx: usize) {
        // The snug height and an approximate bounding box in XY.
        let Ok(mut bbox) = model_object.raw_bounding_box() else {
            return;
        };
        let mut bbox_center = bbox.center();

        // We may need to rotate the bbox / bbox_center from the original instance
        // to the current instance.
        let z_diff = rotation_diff_z(
            model_object.instances[0].get_rotation(),
            model_object.instances[first_instance_idx].get_rotation(),
        );
        if z_diff.abs() > EPSILON {
            let z_rot = crate::geometry::rotation_transform(Vec3d::new(0., 0., z_diff));
            bbox = bbox.transformed(&z_rot);
            bbox_center = z_rot.apply(bbox_center);
        }

        // Center of the transformed mesh (without translation).
        self.center_offset = Point::new(
            crate::libslic3r::scaled(bbox_center.x),
            crate::libslic3r::scaled(bbox_center.y),
        );
        // Size of the transformed mesh. This bounding box may not be snug in the
        // XY plane, but it is snug in Z.
        self.size = Vec3crd::new(
            crate::libslic3r::scaled(bbox.size().x),
            crate::libslic3r::scaled(bbox.size().y),
            crate::libslic3r::scaled(bbox.size().z),
        );
        self.max_z = crate::libslic3r::scale_(model_object.instance_bounding_box(0, false).max.z);
    }

    /// `ObjectBase::id()`.
    #[inline]
    pub fn id(&self) -> ObjectId {
        self.id
    }

    /// `PrintObjectBase::model_object()->id()`.
    #[inline]
    pub fn model_object_id(&self) -> ObjectId {
        self.model_object_id
    }

    /// `PrintObject::size()`.
    #[inline]
    pub fn size(&self) -> Vec3crd {
        self.size
    }

    /// `PrintObject::config()`.
    #[inline]
    pub fn config(&self) -> &PrintObjectConfig {
        &self.config
    }

    /// `PrintObject::config_apply(other, ignore_nonexistent)`.
    pub fn config_apply(&mut self, other: &PrintObjectConfig) {
        self.config = other.clone();
    }

    /// `PrintObject::config_apply_only(other, keys, ignore_nonexistent)`.
    pub fn config_apply_only(&mut self, other: &PrintObjectConfig, keys: &[String]) {
        for key in keys {
            if let Some(opt) = other.option(key) {
                self.config.set_option(key, opt.clone());
            }
        }
    }

    /// `PrintObject::configBrimWidth(m)`.
    pub fn config_brim_width(&mut self, m: f64) {
        self.config
            .set_option("brim_width", crate::config::ConfigOption::Float(m));
    }

    /// `PrintObject::trafo()`.
    #[inline]
    pub fn trafo(&self) -> &Transform3d {
        &self.trafo
    }

    /// `PrintObject::trafo_centered()`: the trafo with [`PrintObject::center_offset`]
    /// applied after the transformation, to center the object in XY before
    /// slicing.
    pub fn trafo_centered(&self) -> Transform3d {
        // `Transform3d::pretranslate(v)` is `Translation(v) * t`, i.e. it adds to
        // the translation column.
        let mut t = self.trafo;
        t.translation.x -= unscale(self.center_offset.x);
        t.translation.y -= unscale(self.center_offset.y);
        t
    }

    /// `PrintObject::center_offset()`.
    #[inline]
    pub fn center_offset(&self) -> Point {
        self.center_offset
    }

    /// `PrintObject::instances()`.
    #[inline]
    pub fn instances(&self) -> &[PrintInstance] {
        &self.instances
    }

    #[inline]
    pub fn instances_mut(&mut self) -> &mut PrintInstances {
        &mut self.instances
    }

    /// `PrintObject::bounding_box()`: used to align the object infill patterns
    /// and to calculate the attractor for the rear seam. May not be quite snug.
    pub fn bounding_box(&self) -> BoundingBox {
        BoundingBox::from_min_max(
            Point::new(-self.size.x / 2, -self.size.y / 2),
            Point::new(self.size.x / 2, self.size.y / 2),
        )
    }

    /// `PrintObject::height()`: snug, used for slicing, for sorting objects by
    /// height for sequential printing and for the vertical clearance check.
    #[inline]
    pub fn height(&self) -> crate::libslic3r::CoordT {
        self.size.z
    }

    /// `PrintObject::max_z()`.
    #[inline]
    pub fn max_z(&self) -> f64 {
        self.max_z
    }

    /// `PrintObject::shared_regions()`, as the index into `Print::shared_regions`.
    #[inline]
    pub fn shared_regions_id(&self) -> Option<usize> {
        self.shared_regions_id
    }

    #[inline]
    pub(crate) fn set_shared_regions_id(&mut self, id: Option<usize>) {
        self.shared_regions_id = id;
    }

    /// `PrintObject::firstLayerObjGroups()`: the first layer's slices grouped by
    /// volume connectivity, for the brim generator.
    #[inline]
    pub fn first_layer_obj_groups(&self) -> &[slice::GroupedVolumeSlices] {
        &self.first_layer_obj_groups
    }

    /// `PrintObject::firstLayerObjSlice()`.
    #[inline]
    pub fn first_layer_obj_slice(&self) -> &[slice::VolumeSlices] {
        &self.first_layer_obj_slice_by_volume
    }

    /// `PrintObject::slicing_parameters()`.
    #[inline]
    pub fn slicing_parameters(&self) -> &SlicingParameters {
        &self.slicing_params
    }

    /// `PrintObject::layers()`.
    #[inline]
    pub fn layers(&self) -> &[Layer] {
        &self.layers
    }

    /// `PrintObject::layers()` (the non-const overload).
    #[inline]
    pub fn layers_mut(&mut self) -> &mut Vec<Layer> {
        &mut self.layers
    }

    /// `PrintObject::support_layers()`.
    #[inline]
    pub fn support_layers(&self) -> &[SupportLayer] {
        &self.support_layers
    }

    #[inline]
    pub fn support_layers_mut(&mut self) -> &mut Vec<SupportLayer> {
        &mut self.support_layers
    }

    /// `PrintObject::layer_count()`.
    #[inline]
    pub fn layer_count(&self) -> usize {
        self.layers.len()
    }

    /// `PrintObject::support_layer_count()`.
    #[inline]
    pub fn support_layer_count(&self) -> usize {
        self.support_layers.len()
    }

    /// `PrintObject::total_layer_count()`: the total layer count including
    /// support layers. Not comparable with `Layer::id`, which has different
    /// semantics.
    #[inline]
    pub fn total_layer_count(&self) -> usize {
        self.layer_count() + self.support_layer_count()
    }

    /// `PrintObject::clear_layers()`.
    pub fn clear_layers(&mut self) {
        self.layers.clear();
    }

    /// `PrintObject::clear_support_layers()`.
    pub fn clear_support_layers(&mut self) {
        self.support_layers.clear();
    }

    /// `PrintObject::get_layer(idx)`.
    #[inline]
    pub fn get_layer(&self, idx: usize) -> &Layer {
        &self.layers[idx]
    }

    #[inline]
    pub fn get_layer_mut(&mut self, idx: usize) -> &mut Layer {
        &mut self.layers[idx]
    }

    /// `PrintObject::add_layer(id, height, print_z, slice_z)`: appends a layer and
    /// links it to the previous one. Returns its index.
    pub fn add_layer(&mut self, id: usize, height: CoordF, print_z: CoordF, slice_z: CoordF) -> usize {
        let idx = self.layers.len();
        self.layers.push(Layer::new(id, height, print_z, slice_z));
        if idx > 0 {
            self.layers[idx - 1].upper_layer = Some(idx);
            self.layers[idx].lower_layer = Some(idx - 1);
        }
        idx
    }

    /// `PrintObject::add_support_layer(id, interface_id, height, print_z)`.
    pub fn add_support_layer(
        &mut self,
        id: usize,
        interface_id: usize,
        height: CoordF,
        print_z: CoordF,
    ) -> usize {
        let idx = self.support_layers.len();
        self.support_layers
            .push(SupportLayer::new(id, interface_id, height, print_z, -1.));
        idx
    }

    /// `PrintObject::get_layer_at_printz(print_z)`: the layer exactly at
    /// `print_z`.
    pub fn get_layer_at_printz(&self, print_z: CoordF) -> Option<usize> {
        let idx = self.layers.partition_point(|l| l.print_z < print_z);
        (idx < self.layers.len() && self.layers[idx].print_z == print_z).then_some(idx)
    }

    /// `PrintObject::get_layer_at_printz(print_z, epsilon)`: the layer
    /// approximately at `print_z`.
    pub fn get_layer_at_printz_eps(&self, print_z: CoordF, epsilon: CoordF) -> Option<usize> {
        let bottom_z = print_z - epsilon;
        let idx = self.layers.partition_point(|l| l.print_z < bottom_z);
        (idx < self.layers.len() && self.layers[idx].print_z <= print_z + epsilon).then_some(idx)
    }

    /// `PrintObject::get_first_layer_bellow_printz(print_z, epsilon)`.
    pub fn get_first_layer_bellow_printz(&self, print_z: CoordF, epsilon: CoordF) -> Option<usize> {
        let limit = print_z + epsilon;
        let idx = self.layers.partition_point(|l| l.print_z < limit);
        (idx > 0).then(|| idx - 1)
    }

    /// `PrintObject::get_layer_at_bottomz(bottom_z, epsilon)`.
    pub fn get_layer_at_bottomz(&self, bottom_z: CoordF, epsilon: CoordF) -> Option<usize> {
        self.layers
            .iter()
            .position(|l| (l.print_z - l.height - bottom_z).abs() < epsilon)
    }

    // -----------------------------------------------------------------------
    // Predicates
    // -----------------------------------------------------------------------

    /// `PrintObject::has_support()`.
    #[inline]
    pub fn has_support(&self) -> bool {
        self.config.enable_support() || self.config.enforce_support_layers() > 0
    }

    /// `PrintObject::has_raft()`.
    #[inline]
    pub fn has_raft(&self) -> bool {
        self.config.raft_layers() > 0
    }

    /// `PrintObject::has_support_material()`.
    #[inline]
    pub fn has_support_material(&self) -> bool {
        self.has_support() || self.has_raft()
    }

    /// `PrintObject::has_brim()`.
    ///
    /// Upstream also accepts `btPainted` with a non-empty `ModelObject::brim_points`;
    /// `brim_points` is SLA/BBS painting data that `model.rs` does not port, so
    /// that disjunct is always false here.
    pub fn has_brim(&self) -> bool {
        ((self.config.brim_type() != BrimType::NoBrim && self.config.brim_width() > 0.)
            || self.config.brim_type() == BrimType::AutoBrim)
            && !self.has_raft()
    }

    /// `is_tree(config().support_type)` combined with the organic style test,
    /// used by `Print::validate`.
    pub fn has_organic_tree_support(&self) -> bool {
        use crate::print_config::SupportMaterialStyle;
        self.config.support_type().is_tree()
            && (self.config.support_style() == SupportMaterialStyle::TreeOrganic
                // Orca: use organic as default.
                || self.config.support_style() == SupportMaterialStyle::Default)
    }

    /// `PrintObject::is_mm_painted()`. Painting data is not ported (see the module
    /// doc of [`crate::model`]), so this is always false.
    #[inline]
    pub fn is_mm_painted(&self, model_object: &ModelObject) -> bool {
        model_object.is_mm_painted()
    }

    /// `PrintObject::is_fuzzy_skin_painted()`.
    #[inline]
    pub fn is_fuzzy_skin_painted(&self, model_object: &ModelObject) -> bool {
        model_object.is_fuzzy_skin_painted()
    }

    // -----------------------------------------------------------------------
    // Step state
    // -----------------------------------------------------------------------

    /// `PrintObjectBaseWithState::is_step_done(step)`.
    #[inline]
    pub fn is_step_done(&self, step: PrintObjectStep) -> bool {
        self.state.is_done(step)
    }

    /// `PrintObjectBaseWithState::set_started(step)`.
    pub fn set_started(
        &mut self,
        step: PrintObjectStep,
        ctl: &PrintController,
    ) -> Result<bool, SlicingError> {
        self.state.set_started(step, ctl)
    }

    /// `PrintObjectBaseWithState::set_done(step)`.
    pub fn set_done(
        &mut self,
        step: PrintObjectStep,
        ctl: &PrintController,
    ) -> Result<crate::print::base::TimeStamp, SlicingError> {
        self.state.set_done(step, ctl).map(|(ts, _)| ts)
    }

    /// `PrintObject::invalidate_step(step)`.
    ///
    /// Upstream also propagates into the owning `Print` (`psSkirtBrim`,
    /// `psGCodeExport`, …). Without a back-pointer the `PrintObject` cannot do
    /// that, so the propagation lives in
    /// [`crate::print::Print::invalidate_object_step`], which calls this and then
    /// invalidates the `Print` steps. This method returns which `Print` steps the
    /// caller must invalidate.
    pub fn invalidate_step(
        &mut self,
        step: PrintObjectStep,
        ctl: &PrintController,
    ) -> (bool, &'static [crate::print::PrintStep]) {
        use crate::print::PrintStep as PS;
        let mut invalidated = self.state.invalidate(step, ctl);

        // Propagate to dependent steps, exactly as upstream. Note that
        // `posEstimateCurledExtrusions`, `posDetectOverhangsForLift` and
        // `posSimplifyWall` are *not* in any of upstream's dependency lists — a
        // quirk preserved here rather than "fixed".
        match step {
            PrintObjectStep::Perimeters => {
                invalidated |= self.state.invalidate_multiple(
                    &[
                        PrintObjectStep::PrepareInfill,
                        PrintObjectStep::Infill,
                        PrintObjectStep::Ironing,
                        PrintObjectStep::SimplifyPath,
                        PrintObjectStep::SimplifyInfill,
                    ],
                    ctl,
                );
            }
            PrintObjectStep::PrepareInfill => {
                invalidated |= self.state.invalidate_multiple(
                    &[
                        PrintObjectStep::Infill,
                        PrintObjectStep::Ironing,
                        PrintObjectStep::SimplifyPath,
                        PrintObjectStep::SimplifyInfill,
                    ],
                    ctl,
                );
            }
            PrintObjectStep::Infill => {
                invalidated |= self
                    .state
                    .invalidate_multiple(&[PrintObjectStep::Ironing, PrintObjectStep::SimplifyInfill], ctl);
            }
            PrintObjectStep::Slice => {
                invalidated |= self.state.invalidate_multiple(
                    &[
                        PrintObjectStep::Perimeters,
                        PrintObjectStep::PrepareInfill,
                        PrintObjectStep::Infill,
                        PrintObjectStep::Ironing,
                        PrintObjectStep::SupportMaterial,
                        PrintObjectStep::SimplifyPath,
                        PrintObjectStep::SimplifyInfill,
                    ],
                    ctl,
                );
                self.slicing_params.valid = false;
            }
            PrintObjectStep::SupportMaterial => {
                invalidated |= self
                    .state
                    .invalidate_multiple(&[PrintObjectStep::SimplifySupportPath], ctl);
                self.slicing_params.valid = false;
            }
            _ => {}
        }

        // The `Print` steps the caller has to invalidate on our behalf. Upstream
        // adds `psSkirtBrim` only for the four steps whose output the skirt and
        // brim are built from; `psWipeTower` and `psGCodeExport` are invalidated
        // unconditionally.
        let print_steps: &'static [PS] = match step {
            PrintObjectStep::Perimeters
            | PrintObjectStep::Infill
            | PrintObjectStep::Slice
            | PrintObjectStep::SupportMaterial => &[PS::SkirtBrim, PS::WipeTower, PS::GCodeExport],
            _ => &[PS::WipeTower, PS::GCodeExport],
        };
        (invalidated, print_steps)
    }

    /// `PrintObject::invalidate_all_steps()`.
    pub fn invalidate_all_steps(&mut self, ctl: &PrintController) -> bool {
        // First invalidate the steps of this PrintObject.
        let invalidated = self.state.invalidate_all(ctl);
        // Then reset some of the depending values.
        self.slicing_params.valid = false;
        invalidated
    }

    /// `PrintObject::invalidate_all_steps_without_cancel()`.
    pub fn invalidate_all_steps_without_cancel(&mut self) -> bool {
        let invalidated = self.state.invalidate_all_without_cancel();
        self.slicing_params.valid = false;
        invalidated
    }

    /// `PrintObject::set_instances(instances)`.
    pub fn set_instances(&mut self, mut instances: PrintInstances) -> crate::print::ApplyStatus {
        use crate::print::ApplyStatus;
        for i in instances.iter_mut() {
            // Add the center offset, which will be subtracted from the mesh when
            // slicing.
            i.shift += self.center_offset;
        }
        // Invalidate and set copies.
        let mut equal = self.instances.len() == instances.len();
        if equal {
            for (a, b) in self.instances.iter().zip(instances.iter()) {
                if a.shift != b.shift {
                    equal = false;
                    break;
                }
            }
        }
        if equal {
            return ApplyStatus::Unchanged;
        }
        self.instances = instances;
        ApplyStatus::Changed
    }

    /// The constructor's variant of [`PrintObject::set_instances`], which never
    /// reports a status.
    fn set_instances_unchecked(&mut self, mut instances: PrintInstances) {
        for i in instances.iter_mut() {
            i.shift += self.center_offset;
        }
        self.instances = instances;
    }

    /// `PrintObject::update_slicing_parameters()`: recompute if
    /// `!m_slicing_params.valid`.
    ///
    /// `object_max_z` is upstream's `this->model_object()->max_z()`, i.e. the
    /// `ModelObject`'s height in **unscaled** millimetres — *not*
    /// [`PrintObject::max_z`], which upstream stores scaled and which no caller of
    /// `create_from_config` uses.
    pub fn update_slicing_parameters(
        &mut self,
        print_config: &PrintConfig,
        object_max_z: f64,
        object_extruders: &[u32],
        shrinkage_compensation: Vec3d,
    ) {
        if !self.slicing_params.valid {
            self.slicing_params = slicing_params::create_from_config(
                print_config,
                &self.config,
                object_max_z,
                object_extruders,
                shrinkage_compensation,
            );
        }
    }

    /// `PrintObject::update_layer_height_profile(model_object, slicing_parameters, layer_height_profile)`.
    ///
    /// Returns whether the profile was changed.
    pub fn update_layer_height_profile(
        model_object: &ModelObject,
        slicing_parameters: &SlicingParameters,
        layer_height_profile: &mut Vec<f64>,
    ) -> bool {
        let mut updated = false;

        if layer_height_profile.is_empty() {
            *layer_height_profile = model_object.layer_height_profile.get().to_vec();
            // The layer height returned is sampled with high density for the UI
            // layer height painting and smoothing tool to work.
            updated = true;
        }

        // Verify the layer_height_profile.
        if !layer_height_profile.is_empty()
            && (
                // Must not be of odd length.
                (layer_height_profile.len() & 1) != 0
                    // Last entry must be at the top of the object.
                    || (layer_height_profile[layer_height_profile.len() - 2]
                        - slicing_parameters.object_print_z_uncompensated_max
                        + slicing_parameters.object_print_z_min)
                        .abs()
                        > 1e-3
            )
        {
            layer_height_profile.clear();
        }

        if layer_height_profile.is_empty()
            || layer_height_profile[1] != slicing_parameters.first_object_layer_height
        {
            *layer_height_profile =
                layer_height_profile_from_ranges(slicing_parameters, &model_object.layer_config_ranges);
            // The layer height profile is already compressed.
            updated = true;
        }

        updated
    }

    /// `PrintObject::object_extruders()`: 0-based indices of extruders used to
    /// print the object (without brim, support and other helper extrusions).
    pub fn object_extruders(
        &self,
        print_config: &PrintConfig,
        all_regions: &[PrintRegion],
        model_object: &ModelObject,
    ) -> Vec<u32> {
        let mut extruders: Vec<u32> = Vec::with_capacity(all_regions.len() * 3);
        let has_brim = self.has_brim();
        // Orca: collect extruders from all regions.
        for region in all_regions {
            region.collect_object_printing_extruders(print_config, has_brim, &mut extruders);
        }
        for vi in 0..model_object.volumes.len() {
            let extruder = model_object.volume_extruder_id(vi);
            if extruder > 0 {
                extruders.push((extruder - 1) as u32);
            }
        }
        extruders.sort_unstable();
        extruders.dedup();
        extruders
    }

    /// `PrintObject::get_instances_shift_without_plate_offset()`.
    ///
    /// BBS subtracts the plate origin here; the plate machinery is not ported, so
    /// the shifts are returned unchanged.
    pub fn get_instances_shift_without_plate_offset(&self) -> Vec<Point> {
        self.instances.iter().map(|i| i.shift).collect()
    }

    /// `PrintObject::project_and_append_custom_facets(seam, type, out, vertical_points)`
    /// (`PrintObject.cpp:4301-4347`).
    ///
    /// Projects every model part's painted facets of `type_` onto the layer stack and
    /// appends the result to `out`, layer by layer. Support blockers and enforcers are
    /// *downward* facing painted areas projected upwards to their respective slicing
    /// plane, which is exactly [`slice_mesh_slabs`]'s `out_bottom`.
    ///
    /// `seam == true` would instead run `project_triangles_to_slabs`, which is **not
    /// ported**: the branch is dead at this pin — all three callers
    /// (`SupportMaterial.cpp:1332-1333`, `TreeSupport.cpp:973-974`,
    /// `TreeSupport3D.cpp:205-206`) pass `false`, and painted seams reach
    /// [`crate::gcode::seam_placer`] directly instead. Passing `true` therefore
    /// asserts rather than silently returning nothing.
    pub fn project_and_append_custom_facets(
        &self,
        model_object: &ModelObject,
        seam: bool,
        type_: EnforcerBlockerType,
        out: &mut Vec<Polygons>,
        mut vertical_points: Option<&mut Vec<(Vec3f, Vec3f)>>,
    ) {
        assert!(
            !seam,
            "project_and_append_custom_facets(seam = true) needs project_triangles_to_slabs, \
             which is not ported; the branch is dead at OrcaSlicer v2.3.2"
        );
        for mv in &model_object.volumes {
            if mv.is_model_part() {
                let custom_facets = mv.supported_facets.get_facets_strict(mv, type_);
                if !custom_facets.indices.is_empty() {
                    // Support blockers or enforcers. Project downward facing painted
                    // areas upwards to their respective slicing plane.
                    let mut projected: Vec<Polygons> = Vec::new();
                    slice_mesh_slabs(
                        &custom_facets,
                        &zs_from_layers(&self.layers),
                        &(self.trafo_centered() * *mv.get_matrix()),
                        None,
                        Some(&mut projected),
                        vertical_points.as_deref_mut(),
                        &|| {},
                    );
                    // Merge these projections with the output, layer by layer.
                    debug_assert!(!projected.is_empty());
                    debug_assert!(out.is_empty() || out.len() == projected.len());
                    if out.is_empty() {
                        *out = projected;
                    } else {
                        for (o, p) in out.iter_mut().zip(projected.iter_mut()) {
                            o.append(p);
                        }
                    }
                }
            }
        }
    }

    /// `object.slice_support_enforcers()` followed by
    /// `project_and_append_custom_facets(false, ENFORCER, …)`, which is what every one of
    /// the three support generators does with the pair (`SupportMaterial.cpp:1327-1333`,
    /// `TreeSupport.cpp:971-974`, `TreeSupport3D.cpp:203-206`).
    pub fn support_enforcers_with_custom_facets(
        &self,
        model_object: &ModelObject,
        vertical_points: Option<&mut Vec<(Vec3f, Vec3f)>>,
    ) -> Vec<Polygons> {
        let mut out = self.slice_support_enforcers(model_object);
        self.project_and_append_custom_facets(
            model_object,
            false,
            EnforcerBlockerType::ENFORCER,
            &mut out,
            vertical_points,
        );
        out
    }

    /// `object.slice_support_blockers()` followed by
    /// `project_and_append_custom_facets(false, BLOCKER, …)`. See
    /// [`PrintObject::support_enforcers_with_custom_facets`].
    pub fn support_blockers_with_custom_facets(&self, model_object: &ModelObject) -> Vec<Polygons> {
        let mut out = self.slice_support_blockers(model_object);
        self.project_and_append_custom_facets(
            model_object,
            false,
            EnforcerBlockerType::BLOCKER,
            &mut out,
            None,
        );
        out
    }
}

/// `Geometry::rotation_diff_z(rot_xyz_from, rot_xyz_to)`.
///
/// `geometry/mod.rs` lists this among its deferred functions, so it is hosted
/// here next to its only caller. Upstream builds the residual rotation
/// `rotation_xyz_diff(from, to)` as an `AngleAxisd` and asserts that its axis is
/// +/-Z; the same value is read straight off the residual matrix here, which is
/// exact under that assertion and does not need an eigen decomposition.
pub fn rotation_diff_z(rot_xyz_from: Vec3d, rot_xyz_to: Vec3d) -> f64 {
    let m = crate::geometry::rotation_transform(rot_xyz_to)
        * crate::geometry::rotation_transform(rot_xyz_from).inverse();
    let r = m.matrix();
    r[1][0].atan2(r[0][0])
}

/// `equal_layering(sp1, sp2)` is already ported in [`crate::slicing`]; re-exported
/// so `Print::validate` reads like upstream.
pub use crate::slicing::equal_layering;

#[cfg(test)]
mod tests;
