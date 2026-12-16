//! Port of libslic3r/Print.{hpp,cpp} (OrcaSlicer v2.3.2): [`PrintStep`],
//! [`PrintObjectStep`], [`PrintInstance`], [`PrintObjectRegions`] and the
//! [`Print`] driver itself. `Print::apply` lives in [`apply`] (upstream
//! `PrintApply.cpp`), the step-state machinery in [`base`] (upstream
//! `PrintBase.{hpp,cpp}`).
//!
//! # Ownership model (read this before building the G-code exporter on top)
//!
//! Upstream `Print` owns everything through raw pointers and every child holds a
//! back-pointer to its parent:
//!
//! | upstream | here |
//! |---|---|
//! | `PrintObjectPtrs m_objects` (owning `PrintObject*`) | [`Print::objects`], a `Vec<PrintObject>` owned **by value**; a `PrintObject` is addressed by its index |
//! | `PrintRegionPtrs m_print_regions` (borrowed pointers into `PrintObjectRegions::all_regions`) | [`Print::print_regions`], a `Vec<PrintRegion>` owned by value; `PrintRegion::print_region_id()` is the index into it |
//! | `PrintObject::m_shared_regions` (ref-counted `PrintObjectRegions*` shared by every `PrintObject` of one `ModelObject`) | [`Print::shared_regions`], a `Vec<PrintObjectRegions>` owned by the `Print`; [`PrintObject::shared_regions_id`] is the index. The `m_ref_cnt` / `ref_cnt_inc` / `ref_cnt_dec` pair is replaced by a sweep at the end of [`Print::apply`] that drops entries no `PrintObject` refers to any more |
//! | `PrintObject::m_print` (back-pointer to the owning `Print`) | **not stored.** Every `PrintObject` method that upstream writes as `this->print()->config()` takes the pieces it needs explicitly — see [`ObjectStepContext`](crate::print_object::ObjectStepContext) |
//! | `PrintRegion *VolumeRegion::region`, `const ModelVolume *model_volume`, `const BoundingBox *bbox` | indices / [`ObjectId`]s / a bbox by value inside [`PrintObjectRegions`] |
//! | `ObjectID` identity (`ObjectBase`) | unchanged: [`Print::id`], `PrintObject::model_object_id()` and [`crate::model::ObjectId`] throughout, so `Print::apply` still matches a background copy against the front-end model by id |
//!
//! The practical consequence for a caller (and for the G-code exporter): a
//! `PrintObject` never reaches back to its `Print`. Everything is driven from the
//! `Print`, which hands out `(&PrintConfig, &[PrintRegion])` alongside the object.
//! The API the exporter builds on is:
//!
//! ```ignore
//! let mut print = Print::new();
//! print.apply(&model, config)?;              // diffing + region assignment
//! print.validate(&mut warning)?;             // error strings, verbatim upstream
//! print.process()?;                          // the step driver
//! for object in print.objects() {            // &[PrintObject]
//!     for layer in object.layers() {         // &[Layer], linked by index
//!         for lr in layer.regions() {
//!             let region = &print.print_regions()[lr.region_id()];
//!             ...
//!         }
//!     }
//! }
//! ```
//!
//! # Not ported
//!
//! Everything downstream of the sliced layers, and everything GUI/BBS-specific:
//!
//! * `FakeWipeTower` (the wipe tower itself, `_make_wipe_tower`, and the tool
//!   ordering cache live in [`wipe_tower`]),
//!   `PrintStatistics`, `export_gcode`, `export_cached_data` /
//!   `load_cached_data`, the G-code conflict checker (`psConflictCheck`) and the
//!   calibration modes (`Calib_Params`). [`Print::process`] calls
//!   clearly-marked stubs where these would run.
//! * The BBS/Orca filament-map, filament-compatibility, bed-type, extruder-area
//!   and plate machinery: `check_multi_filaments_compatibility`,
//!   `get_filament_maps`, `get_physical_unprintable_filaments`,
//!   `get_extruder_printable_polygons`, `translate_to_print_space`,
//!   `sequential_print_clearance_valid`, `layered_print_cleareance_valid`.
//! * `min_object_distance` is already ported in
//!   [`crate::print_config::min_object_distance`]; it is re-exported here for the
//!   call sites that expect it on this module.

pub mod apply;
pub mod base;
pub mod wipe_tower;

use crate::bounding_box::BoundingBox;
use crate::extrusion_entity_collection::ExtrusionEntityCollection;
use crate::flow::{Flow, FlowResult, FlowRole};
use crate::libslic3r::{scale_, SlicingError, EPSILON};
use crate::model::{Model, ModelObject, ModelVolume, ObjectId};
use crate::point::{Point, Points, Transform3d, Vec3d, Vec3f};
use crate::polygon::Polygon;
use crate::print_config::{
    BrimType, ConfigBase, DraftShield, DynamicPrintConfig, PrintConfig, PrintObjectConfig, PrintRegionConfig,
};
use crate::print_object::PrintObject;
use crate::print_region::PrintRegion;

pub use crate::print_config::min_object_distance;
pub use base::{
    ApplyStatus, CancelStatus, PrintController, PrintState, SlicingNotificationType, SlicingStatus, State,
    StateWithTimeStamp, StringExceptionType, StringObjectException, WarningLevel,
};

/// `SUPPORT_MATERIAL_MARGIN` (`PrintObject.cpp`).
pub const SUPPORT_MATERIAL_MARGIN: f64 = 1.2;

/// `MAX_LINE_WIDTH_MULTIPLIER` (`Print.cpp`): the extrusion width may not exceed
/// this multiple of the largest nozzle diameter.
pub const MAX_LINE_WIDTH_MULTIPLIER: f64 = 2.5;

// ---------------------------------------------------------------------------
// Step enums
// ---------------------------------------------------------------------------

/// `enum PrintStep`: print step IDs for keeping track of the print state. The
/// `Print` steps are applied in this order.
///
/// Upstream aliases `psToolOrdering = psWipeTower` (the wipe tower calculates and
/// modifies the tool ordering, and the tool ordering is calculated even without a
/// wipe tower) and `psSlicingFinished = psSkirtBrim` (the last step before G-code
/// export). Rust cannot give two enum variants the same discriminant *and* a
/// distinct name, so the aliases are associated constants.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(usize)]
pub enum PrintStep {
    WipeTower = 0,
    SkirtBrim = 1,
    GCodeExport = 2,
    ConflictCheck = 3,
}

impl PrintStep {
    /// `psToolOrdering = psWipeTower`.
    pub const TOOL_ORDERING: PrintStep = PrintStep::WipeTower;
    /// `psSlicingFinished = psSkirtBrim`.
    pub const SLICING_FINISHED: PrintStep = PrintStep::SkirtBrim;
    /// `psCount`.
    pub const COUNT: usize = 4;
}

impl base::PrintStep for PrintStep {
    const COUNT: usize = PrintStep::COUNT;
    #[inline]
    fn index(self) -> usize {
        self as usize
    }
    fn from_index(i: usize) -> Self {
        match i {
            0 => PrintStep::WipeTower,
            1 => PrintStep::SkirtBrim,
            2 => PrintStep::GCodeExport,
            _ => PrintStep::ConflictCheck,
        }
    }
}

/// `enum PrintObjectStep`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(usize)]
pub enum PrintObjectStep {
    Slice = 0,
    Perimeters = 1,
    EstimateCurledExtrusions = 2,
    PrepareInfill = 3,
    Infill = 4,
    Ironing = 5,
    SupportMaterial = 6,
    SimplifyPath = 7,
    SimplifySupportPath = 8,
    /// BBS.
    DetectOverhangsForLift = 9,
    SimplifyWall = 10,
    SimplifyInfill = 11,
}

impl PrintObjectStep {
    /// `posCount`.
    pub const COUNT: usize = 12;
    /// Every step, in declaration (= execution) order.
    pub const ALL: [PrintObjectStep; Self::COUNT] = [
        PrintObjectStep::Slice,
        PrintObjectStep::Perimeters,
        PrintObjectStep::EstimateCurledExtrusions,
        PrintObjectStep::PrepareInfill,
        PrintObjectStep::Infill,
        PrintObjectStep::Ironing,
        PrintObjectStep::SupportMaterial,
        PrintObjectStep::SimplifyPath,
        PrintObjectStep::SimplifySupportPath,
        PrintObjectStep::DetectOverhangsForLift,
        PrintObjectStep::SimplifyWall,
        PrintObjectStep::SimplifyInfill,
    ];
}

impl base::PrintStep for PrintObjectStep {
    const COUNT: usize = PrintObjectStep::COUNT;
    #[inline]
    fn index(self) -> usize {
        self as usize
    }
    fn from_index(i: usize) -> Self {
        PrintObjectStep::ALL[i]
    }
}

// ---------------------------------------------------------------------------
// PrintInstance
// ---------------------------------------------------------------------------

/// `struct PrintInstance`: a single instance of a `PrintObject`.
///
/// As multiple `PrintObject`s may be generated for a single `ModelObject` (their
/// instances differ in rotation around Z), a `ModelObject`'s instances are
/// distributed among these multiple `PrintObject`s.
///
/// Upstream's `PrintObject *print_object` back-pointer is dropped (the owning
/// `PrintObject` holds the instance) and `const ModelInstance *model_instance`
/// becomes the instance's [`ObjectId`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PrintInstance {
    /// `model_instance->id()`: the source `ModelInstance` of the `ModelObject`
    /// this `PrintObject` was created for.
    pub model_instance_id: ObjectId,
    /// Shift of this instance's center into the world coordinates.
    pub shift: Point,
    /// SoftFever: instance id.
    pub id: usize,
    /// Orca: unique id used by the Marlin / RRF cancel-object feature.
    pub unique_id: usize,
}

impl PrintInstance {
    pub fn new(model_instance_id: ObjectId, shift: Point) -> Self {
        Self {
            model_instance_id,
            shift,
            id: 0,
            unique_id: 0,
        }
    }
}

pub type PrintInstances = Vec<PrintInstance>;

// ---------------------------------------------------------------------------
// PrintObjectRegions
// ---------------------------------------------------------------------------

/// `PrintObjectRegions::BoundingBox` (`Eigen::AlignedBox<float, 3>`).
///
/// Eigen's `AlignedBox` has no "is it set" flag: it is either constructed from a
/// point (min == max == that point) or default-constructed to an *empty* box
/// whose `min` is `+inf` and `max` is `-inf`. `extend` / `intersects` are
/// reproduced against that convention so that the empty box never intersects.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AlignedBoxf3 {
    pub min: Vec3f,
    pub max: Vec3f,
}

impl Default for AlignedBoxf3 {
    /// `Eigen::AlignedBox<float,3>()`: the empty box.
    fn default() -> Self {
        Self {
            min: Vec3f::new(f32::INFINITY, f32::INFINITY, f32::INFINITY),
            max: Vec3f::new(f32::NEG_INFINITY, f32::NEG_INFINITY, f32::NEG_INFINITY),
        }
    }
}

impl AlignedBoxf3 {
    /// `AlignedBox(p)`.
    pub fn from_point(p: Vec3f) -> Self {
        Self { min: p, max: p }
    }

    /// `AlignedBox::isEmpty()`.
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.min.x > self.max.x || self.min.y > self.max.y || self.min.z > self.max.z
    }

    /// `AlignedBox::extend(p)`.
    pub fn extend(&mut self, p: Vec3f) {
        self.min = self.min.cwise_min(p);
        self.max = self.max.cwise_max(p);
    }

    /// `AlignedBox::extend(box)`.
    pub fn extend_box(&mut self, o: &AlignedBoxf3) {
        self.min = self.min.cwise_min(o.min);
        self.max = self.max.cwise_max(o.max);
    }

    /// `AlignedBox::intersects(other)`.
    pub fn intersects(&self, o: &AlignedBoxf3) -> bool {
        self.min.x <= o.max.x
            && self.max.x >= o.min.x
            && self.min.y <= o.max.y
            && self.max.y >= o.min.y
            && self.min.z <= o.max.z
            && self.max.z >= o.min.z
    }

    /// `overlap_in_xy(l, r)` (`PrintObjectSlice.cpp`).
    pub fn overlap_in_xy(&self, o: &AlignedBoxf3) -> bool {
        !(self.max.x < o.min.x || self.min.x > o.max.x || self.max.y < o.min.y || self.min.y > o.max.y)
    }
}

/// `t_layer_height_range`.
pub type LayerHeightRange = (f64, f64);

/// `PrintObjectRegions::VolumeExtents`.
#[derive(Debug, Clone, Copy)]
pub struct VolumeExtents {
    pub volume_id: ObjectId,
    pub bbox: AlignedBoxf3,
}

/// `PrintObjectRegions::VolumeRegion`.
#[derive(Debug, Clone)]
pub struct VolumeRegion {
    /// `const ModelVolume *model_volume`, by id.
    pub model_volume_id: ObjectId,
    /// The volume's index in `ModelObject::volumes`, so the caller can reach the
    /// mesh without a linear search by id.
    pub model_volume_idx: usize,
    /// `ModelVolume::type()`, cached so region bookkeeping does not need the
    /// `ModelObject` at hand.
    pub model_volume_type: crate::model::ModelVolumeType,
    /// Index of a parent `VolumeRegion`, `-1` for none.
    pub parent: i32,
    /// Index into [`PrintObjectRegions::all_regions`]; `None` for a negative
    /// volume (upstream's null `PrintRegion*`).
    pub region: Option<usize>,
    /// Upstream keeps a `const BoundingBox*` into `VolumeExtents::bbox`; the box
    /// is 24 bytes, so it is stored by value here.
    pub bbox: AlignedBoxf3,
}

/// `PrintObjectRegions::PaintedRegion`.
#[derive(Debug, Clone, Copy)]
pub struct PaintedRegion {
    /// 1-based extruder identifier.
    pub extruder_id: u32,
    /// Index of a parent `VolumeRegion`.
    pub parent: i32,
    /// Index into [`PrintObjectRegions::all_regions`].
    pub region: usize,
}

/// `PrintObjectRegions::FuzzySkinPaintedRegion::ParentType`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FuzzySkinParentType {
    VolumeRegion,
    PaintedRegion,
}

/// `PrintObjectRegions::FuzzySkinPaintedRegion`.
#[derive(Debug, Clone, Copy)]
pub struct FuzzySkinPaintedRegion {
    pub parent_type: FuzzySkinParentType,
    /// Index of a parent `VolumeRegion` or `PaintedRegion`.
    pub parent: i32,
    /// Index into [`PrintObjectRegions::all_regions`].
    pub region: usize,
}

impl FuzzySkinPaintedRegion {
    /// `FuzzySkinPaintedRegion::parent_print_object_region(layer_range)`.
    pub fn parent_print_object_region(&self, layer_range: &LayerRangeRegions) -> Option<usize> {
        match self.parent_type {
            FuzzySkinParentType::VolumeRegion => layer_range.volume_regions[self.parent as usize].region,
            FuzzySkinParentType::PaintedRegion => {
                Some(layer_range.painted_regions[self.parent as usize].region)
            }
        }
    }
}

/// `PrintObjectRegions::LayerRangeRegions`: one slice over the `PrintObject`
/// (possibly the whole `PrintObject`) and a list of `ModelVolume`s and their
/// bounding boxes, possibly clipped by the layer height range.
#[derive(Debug, Clone, Default)]
pub struct LayerRangeRegions {
    pub layer_height_range: LayerHeightRange,
    /// Config of the layer range, `None` if there is just a single range with no
    /// config override. Upstream keeps a borrowed pointer into the associated
    /// `ModelObject`; this port stores a clone, because the `ModelObject` living
    /// in `Print::model` is mutated by `apply()` while these are alive.
    pub config: Option<DynamicPrintConfig>,
    /// Volumes sorted by `ModelVolume::id()`.
    pub volumes: Vec<VolumeExtents>,
    /// Sorted in the order of their source `ModelVolume`s, thus reflecting the
    /// order of region clipping, modifier overrides etc.
    pub volume_regions: Vec<VolumeRegion>,
    pub painted_regions: Vec<PaintedRegion>,
    pub fuzzy_skin_painted_regions: Vec<FuzzySkinPaintedRegion>,
}

impl LayerRangeRegions {
    /// `LayerRangeRegions::has_volume(id)`.
    pub fn has_volume(&self, id: ObjectId) -> bool {
        self.volumes.binary_search_by(|v| v.volume_id.cmp(&id)).is_ok()
    }

    /// `find_volume_extents(layer_range, volume)`.
    pub fn find_volume_extents(&self, id: ObjectId) -> Option<&AlignedBoxf3> {
        self.volumes
            .binary_search_by(|v| v.volume_id.cmp(&id))
            .ok()
            .map(|i| &self.volumes[i].bbox)
    }

    /// `find_modifier_volume_extents(layer_range, this_region_id)`: the bounding
    /// box of the top-most printable volume referenced by this modifier.
    pub fn find_modifier_volume_extents(&self, this_region_id: usize) -> AlignedBoxf3 {
        let this_region = &self.volume_regions[this_region_id];
        let mut out = *self
            .find_volume_extents(this_region.model_volume_id)
            .expect("VolumeRegion without VolumeExtents");
        if !mvt_is_model_part(this_region.model_volume_type) {
            let mut parent_region_id = this_region.parent;
            loop {
                debug_assert!(parent_region_id >= 0);
                let parent_region = &self.volume_regions[parent_region_id as usize];
                let parent_extents = self
                    .find_volume_extents(parent_region.model_volume_id)
                    .expect("parent VolumeRegion without VolumeExtents");
                out.extend_box(parent_extents);
                if mvt_is_model_part(parent_region.model_volume_type) {
                    break;
                }
                parent_region_id = parent_region.parent;
            }
        }
        out
    }
}

/// `class PrintObjectRegions`: an object split into layer ranges and regions with
/// their associated configurations, shared among the `PrintObject`s created for
/// the same `ModelObject`.
///
/// `m_ref_cnt` / `ref_cnt_inc` / `ref_cnt_dec` are not ported: the `Print` owns
/// the vector these live in and sweeps unreferenced entries at the end of
/// [`Print::apply`].
#[derive(Debug, Clone, Default)]
pub struct PrintObjectRegions {
    pub all_regions: Vec<PrintRegion>,
    pub layer_ranges: Vec<LayerRangeRegions>,
    /// Transformation of this `ModelObject` into one of the associated
    /// `PrintObject`s (all `PrintObject`s derived from a single `ModelObject`
    /// differ by a Z rotation only). Used to calculate [`VolumeExtents`].
    pub trafo_bboxes: Transform3d,
    pub cached_volume_ids: Vec<ObjectId>,
}

impl PrintObjectRegions {
    /// `PrintObjectRegions::clear()`.
    pub fn clear(&mut self) {
        self.all_regions.clear();
        self.layer_ranges.clear();
        self.cached_volume_ids.clear();
    }

    /// `layer_range_first(layer_ranges, z)` (`PrintObjectSlice.cpp`).
    pub fn layer_range_first(&self, z: f64) -> usize {
        let mut it = self.layer_ranges.partition_point(|lr| {
            lr.layer_height_range.1 < z && (lr.layer_height_range.1 - z).abs() > EPSILON
        });
        if it < self.layer_ranges.len()
            && z == self.layer_ranges[it].layer_height_range.1
            && it + 1 < self.layer_ranges.len()
            && self.layer_ranges[it + 1].layer_height_range.0 == z
        {
            it += 1;
        }
        it
    }

    /// `layer_range_next(layer_ranges, it, z)`.
    pub fn layer_range_next(&self, mut it: usize, z: f64) -> usize {
        while it < self.layer_ranges.len() && self.layer_ranges[it].layer_height_range.1 <= z + EPSILON {
            it += 1;
        }
        it
    }
}

// ---------------------------------------------------------------------------
// Print
// ---------------------------------------------------------------------------

/// `class Print`: the complete print tray with possibly multiple objects.
pub struct Print {
    id: ObjectId,

    /// `PrintBase::m_model`.
    pub(crate) model: Model,
    /// `PrintBase::m_full_print_config`.
    pub(crate) full_print_config: DynamicPrintConfig,
    /// `PrintBase::m_plate_index` (PrintBase.hpp:558): which plate of the project
    /// this `Print` is slicing, 0-based. Set through [`Print::set_plate_index`].
    pub(crate) plate_index: i32,

    pub(crate) config: PrintConfig,
    pub(crate) default_object_config: PrintObjectConfig,
    pub(crate) default_region_config: PrintRegionConfig,

    /// `Print::m_objects`, owned by value; the `PrintObject` index *is* its handle.
    pub(crate) objects: Vec<PrintObject>,
    /// `Print::m_print_regions`, owned by value; `PrintRegion::print_region_id()`
    /// is the index into this vector.
    pub(crate) print_regions: Vec<PrintRegion>,
    /// The `PrintObjectRegions` bodies that upstream ref-counts and shares between
    /// the `PrintObject`s of one `ModelObject`. See the module doc.
    pub(crate) shared_regions: Vec<PrintObjectRegions>,

    /// `Print::m_state`.
    pub(crate) state: PrintState<PrintStep>,
    /// The non-step half of `PrintBase`.
    pub(crate) ctl: PrintController,

    /// Ordered collections of extrusion paths to build skirt loops and brim.
    pub(crate) skirt: ExtrusionEntityCollection,
    /// BBS: brim extrusions collected per object, keyed by `ModelObject` id.
    pub(crate) brim_map: std::collections::BTreeMap<ObjectId, ExtrusionEntityCollection>,
    pub(crate) support_brim_map: std::collections::BTreeMap<ObjectId, ExtrusionEntityCollection>,
    /// Convex hull of the 1st layer extrusions.
    pub(crate) first_layer_convex_hull: Polygon,
    pub(crate) skirt_convex_hull: Points,

    /// SoftFever.
    pub(crate) is_bbl_printer: bool,
    /// BBS: plate origin.
    pub(crate) origin: Vec3d,
    /// BBS: modified count.
    pub(crate) modified_count: i32,
    /// BBS: whether support is used.
    pub(crate) support_used: bool,

    /// `Print::m_tool_ordering`: filled by the `psWipeTower` step on every
    /// by-layer print, with or without a wipe tower.
    pub(crate) tool_ordering: crate::gcode::tool_ordering::ToolOrdering,
    /// `Print::m_wipe_tower_data`.
    pub(crate) wipe_tower_data: wipe_tower::WipeTowerData,
}

impl Default for Print {
    fn default() -> Self {
        Self::new()
    }
}

impl std::fmt::Debug for Print {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Print")
            .field("id", &self.id)
            .field("objects", &self.objects.len())
            .field("print_regions", &self.print_regions.len())
            .field("shared_regions", &self.shared_regions.len())
            .finish()
    }
}

impl Print {
    /// `Print() = default`.
    pub fn new() -> Self {
        Self {
            id: crate::model::generate_new_object_id(),
            model: Model::new(),
            full_print_config: DynamicPrintConfig::new(),
            plate_index: 0,
            config: PrintConfig::defaults(),
            default_object_config: PrintObjectConfig::defaults(),
            default_region_config: PrintRegionConfig::defaults(),
            objects: Vec::new(),
            print_regions: Vec::new(),
            shared_regions: Vec::new(),
            state: PrintState::new(),
            ctl: PrintController::new(),
            skirt: ExtrusionEntityCollection::default(),
            brim_map: std::collections::BTreeMap::new(),
            support_brim_map: std::collections::BTreeMap::new(),
            first_layer_convex_hull: Polygon::new(),
            skirt_convex_hull: Points::new(),
            is_bbl_printer: false,
            origin: Vec3d::zero(),
            modified_count: 0,
            support_used: false,
            tool_ordering: crate::gcode::tool_ordering::ToolOrdering::default(),
            wipe_tower_data: wipe_tower::WipeTowerData::new(),
        }
    }

    /// `ObjectBase::id()`.
    #[inline]
    pub fn id(&self) -> ObjectId {
        self.id
    }

    /// `Print::technology()`: always `ptFFF` — SLA is out of scope.
    #[inline]
    pub fn technology(&self) -> crate::config::PrinterTechnology {
        crate::config::PrinterTechnology::Fff
    }

    /// `Print::clear()`.
    pub fn clear(&mut self) {
        // The following call should stop background processing if it is running.
        self.state.invalidate_all(&self.ctl);
        self.objects.clear();
        self.print_regions.clear();
        self.shared_regions.clear();
        self.model.clear_objects();
    }

    /// `Print::empty()`.
    #[inline]
    pub fn empty(&self) -> bool {
        self.objects.is_empty()
    }

    /// `PrintBase::model()`.
    #[inline]
    pub fn model(&self) -> &Model {
        &self.model
    }

    /// `PrintBase::full_print_config()`.
    #[inline]
    pub fn full_print_config(&self) -> &DynamicPrintConfig {
        &self.full_print_config
    }

    /// `Print::config()`.
    #[inline]
    pub fn config(&self) -> &PrintConfig {
        &self.config
    }

    /// `Print::default_object_config()`.
    #[inline]
    pub fn default_object_config(&self) -> &PrintObjectConfig {
        &self.default_object_config
    }

    /// `Print::default_region_config()`.
    #[inline]
    pub fn default_region_config(&self) -> &PrintRegionConfig {
        &self.default_region_config
    }

    /// `Print::objects()`.
    #[inline]
    pub fn objects(&self) -> &[PrintObject] {
        &self.objects
    }

    /// `Print::objects_mutable()`.
    #[inline]
    pub fn objects_mut(&mut self) -> &mut [PrintObject] {
        &mut self.objects
    }

    /// `Print::get_object(idx)`.
    #[inline]
    pub fn get_object(&self, idx: usize) -> &PrintObject {
        &self.objects[idx]
    }

    /// `Print::get_object(ObjectID)`: the index of the `PrintObject` whose
    /// `ModelObject` has this id.
    pub fn find_object_by_model_object_id(&self, id: ObjectId) -> Option<usize> {
        self.objects.iter().position(|o| o.model_object_id() == id)
    }

    /// `Print::num_print_regions()`.
    #[inline]
    pub fn num_print_regions(&self) -> usize {
        self.print_regions.len()
    }

    /// `Print::get_print_region(idx)`.
    #[inline]
    pub fn get_print_region(&self, idx: usize) -> &PrintRegion {
        &self.print_regions[idx]
    }

    /// `Print::m_print_regions` as a slice; `PrintRegion::print_region_id()` is
    /// the index into it and [`crate::layer_region::LayerRegion::region_id`]
    /// points here.
    #[inline]
    pub fn print_regions(&self) -> &[PrintRegion] {
        &self.print_regions
    }

    /// The `PrintObjectRegions` bodies. See the module doc for the ownership
    /// model that replaces upstream's `m_ref_cnt`.
    #[inline]
    pub fn shared_regions(&self) -> &[PrintObjectRegions] {
        &self.shared_regions
    }

    /// `Print::skirt()`.
    #[inline]
    pub fn skirt(&self) -> &ExtrusionEntityCollection {
        &self.skirt
    }

    /// `Print::get_brimMap()`.
    #[inline]
    pub fn brim_map(&self) -> &std::collections::BTreeMap<ObjectId, ExtrusionEntityCollection> {
        &self.brim_map
    }

    /// `Print::first_layer_convex_hull()`.
    #[inline]
    pub fn first_layer_convex_hull(&self) -> &Polygon {
        &self.first_layer_convex_hull
    }

    /// `Print::set_plate_origin(origin)`.
    #[inline]
    pub fn set_plate_origin(&mut self, origin: Vec3d) {
        self.origin = origin;
    }

    /// `Print::get_plate_origin()`.
    #[inline]
    pub fn get_plate_origin(&self) -> Vec3d {
        self.origin
    }

    /// `Print::is_BBL_printer()`.
    #[inline]
    pub fn is_bbl_printer(&self) -> bool {
        self.is_bbl_printer
    }

    #[inline]
    pub fn set_bbl_printer(&mut self, v: bool) {
        self.is_bbl_printer = v;
    }

    /// `Print::wipe_tower_type()` (Print.hpp:1069, new in `d58d9be07`).
    ///
    /// Which of the two tower generators this print uses:
    /// [`crate::gcode::wipe_tower::WipeTower`] for `Type1`,
    /// [`crate::gcode::wipe_tower2::WipeTower2`] for `Type2`. Before v2.3.2 the
    /// choice was made by sniffing the vendor -- BBL and QIDI took the `Type1`
    /// generator, everyone else `Type2` -- and v2.3.2 replaced that with the
    /// `wipe_tower_type` printer option, default `type2`, so any printer can ask
    /// for either. BBL machines stay hardcoded to `Type1`.
    ///
    /// This port never had the QIDI branch, so for a profile that leaves the
    /// option at its default this is the same answer the vendor sniff gave.
    #[inline]
    pub fn wipe_tower_type(&self) -> crate::print_config::WipeTowerType {
        if self.is_bbl_printer() {
            crate::print_config::WipeTowerType::Type1
        } else {
            self.config().wipe_tower_type()
        }
    }

    /// `Print::get_modified_count()`.
    #[inline]
    pub fn modified_count(&self) -> i32 {
        self.modified_count
    }

    /// `Print::is_support_used()`.
    #[inline]
    pub fn is_support_used(&self) -> bool {
        self.support_used
    }

    /// The controller carrying the status / cancel callbacks and the cancellation
    /// flag (upstream: the non-step half of `PrintBase`).
    #[inline]
    pub fn controller(&self) -> &PrintController {
        &self.ctl
    }

    #[inline]
    pub fn controller_mut(&mut self) -> &mut PrintController {
        &mut self.ctl
    }

    /// `PrintBase::throw_if_canceled()`.
    #[inline]
    pub fn throw_if_canceled(&self) -> Result<(), SlicingError> {
        self.ctl.throw_if_canceled()
    }

    // -----------------------------------------------------------------------
    // Step state
    // -----------------------------------------------------------------------

    /// `PrintBaseWithState::is_step_done(PrintStep)`.
    #[inline]
    pub fn is_step_done(&self, step: PrintStep) -> bool {
        self.state.is_done(step)
    }

    /// `Print::is_step_done(PrintObjectStep)`: true if the step is done on all
    /// objects and there is at least one object.
    pub fn is_object_step_done(&self, step: PrintObjectStep) -> bool {
        if self.objects.is_empty() {
            return false;
        }
        self.objects.iter().all(|o| o.is_step_done(step))
    }

    /// `Print::finished()`.
    #[inline]
    pub fn finished(&self) -> bool {
        self.is_step_done(PrintStep::GCodeExport)
    }

    /// `PrintBaseWithState::step_state_with_timestamp(step)`.
    #[inline]
    pub fn step_state_with_timestamp(&self, step: PrintStep) -> StateWithTimeStamp {
        self.state.state_with_timestamp(step)
    }

    /// `Print::invalidate_step(step)`: invalidates the step and its dependent
    /// steps in `Print`.
    pub fn invalidate_step(&mut self, step: PrintStep) -> bool {
        let mut invalidated = self.state.invalidate(step, &self.ctl);
        // Propagate to dependent steps.
        if step != PrintStep::GCodeExport {
            invalidated |= self.state.invalidate(PrintStep::GCodeExport, &self.ctl);
        }
        invalidated
    }

    /// `PrintBaseWithState::invalidate_steps(il)`.
    pub fn invalidate_steps(&mut self, steps: &[PrintStep]) -> bool {
        self.state.invalidate_multiple(steps, &self.ctl)
    }

    /// `PrintBaseWithState::invalidate_all_steps()`.
    pub fn invalidate_all_steps(&mut self) -> bool {
        self.state.invalidate_all(&self.ctl)
    }

    // -----------------------------------------------------------------------
    // Extruders
    // -----------------------------------------------------------------------

    /// `Print::object_extruders()`: 0-based indices of used extruders.
    pub fn object_extruders(&self) -> Vec<u32> {
        let mut extruders: Vec<u32> = Vec::with_capacity(self.print_regions.len() * self.objects.len() * 3);

        // Orca: collect extruders from all regions.
        for object in &self.objects {
            let has_brim = object.has_brim();
            for region in self.object_all_regions(object) {
                region.collect_object_printing_extruders(&self.config, has_brim, &mut extruders);
            }
        }

        for object in &self.objects {
            let Some(mo) = self.model_object_of(object) else {
                continue;
            };
            for (vi, mv) in mo.volumes.iter().enumerate() {
                let _ = mv;
                let extruder = mo.volume_extruder_id(vi);
                if extruder > 0 {
                    extruders.push((extruder - 1) as u32);
                }
            }
            // Layer range.
            for cfg in mo.layer_config_ranges.values() {
                if cfg.has("extruder") {
                    // BBS: a height range should not save the key "extruder" when
                    // the user did not change the filament (the value is the
                    // default 0), but it always does; guard against the underflow.
                    if let Some(v) = cfg.get().option("extruder").and_then(|o| o.get_int().ok()) {
                        if v > 0 {
                            extruders.push((v - 1) as u32);
                        }
                    }
                }
            }
        }
        sort_remove_duplicates(&mut extruders);
        extruders
    }

    /// `Print::support_material_extruders()`: 0-based indices of used extruders.
    pub fn support_material_extruders(&self) -> Vec<u32> {
        let mut extruders: Vec<u32> = Vec::new();
        let mut support_uses_current_extruder = false;
        let num_extruders = self.config.filament_diameter().len() as u32;

        for object in &self.objects {
            if object.has_support_material() {
                debug_assert!(object.config().support_filament() >= 0);
                if object.config().support_filament() == 0 {
                    support_uses_current_extruder = true;
                } else {
                    let i = (object.config().support_filament() - 1) as u32;
                    extruders.push(if i >= num_extruders { 0 } else { i });
                }
                debug_assert!(object.config().support_interface_filament() >= 0);
                if object.config().support_interface_filament() == 0 {
                    support_uses_current_extruder = true;
                } else {
                    let i = (object.config().support_interface_filament() - 1) as u32;
                    extruders.push(if i >= num_extruders { 0 } else { i });
                }
            }
        }

        if support_uses_current_extruder {
            // Add all object extruders to the support extruders as it is not known
            // which one will be used to print supports.
            extruders.extend(self.object_extruders());
        }

        sort_remove_duplicates(&mut extruders);
        extruders
    }

    /// `Print::extruders(conside_custom_gcode)`: 0-based indices of used
    /// extruders.
    ///
    /// The `conside_custom_gcode` branch reads
    /// `Model::plates_custom_gcodes`, which `model.rs` does not port (BBS plate
    /// data); it therefore contributes nothing here.
    pub fn extruders(&self, _conside_custom_gcode: bool) -> Vec<u32> {
        let mut extruders = self.object_extruders();
        extruders.extend(self.support_material_extruders());
        sort_remove_duplicates(&mut extruders);
        extruders
    }

    /// `Print::num_object_instances()`.
    pub fn num_object_instances(&self) -> u32 {
        self.objects.iter().map(|o| o.instances().len() as u32).sum()
    }

    /// `Print::max_allowed_layer_height()`.
    pub fn max_allowed_layer_height(&self) -> f64 {
        let mut nozzle_diameter_max = 0.;
        for extruder_id in self.extruders(false) {
            nozzle_diameter_max = f64::max(
                nozzle_diameter_max,
                crate::print_region::nozzle_diameter_at(&self.config, extruder_id as usize),
            );
        }
        nozzle_diameter_max
    }

    /// `Print::print_object_ids()`.
    pub fn print_object_ids(&self) -> Vec<ObjectId> {
        self.objects.iter().map(|o| o.id()).collect()
    }

    // -----------------------------------------------------------------------
    // Skirt / brim
    // -----------------------------------------------------------------------

    /// `Print::has_infinite_skirt()`.
    pub fn has_infinite_skirt(&self) -> bool {
        self.config.draft_shield() == DraftShield::Enabled && self.config.skirt_loops() > 0
    }

    /// `Print::has_skirt()`.
    pub fn has_skirt(&self) -> bool {
        self.config.skirt_height() > 0
    }

    /// `Print::has_brim()`.
    pub fn has_brim(&self) -> bool {
        self.objects.iter().any(|o| o.has_brim())
    }

    /// `Print::has_auto_brim()`.
    pub fn has_auto_brim(&self) -> bool {
        self.objects
            .iter()
            .any(|o| o.config().brim_type() == BrimType::AutoBrim)
    }

    /// `Print::has_support_material()`.
    pub fn has_support_material(&self) -> bool {
        self.objects.iter().any(|o| o.has_support_material())
    }

    /// `Print::skirt_first_layer_height()`.
    pub fn skirt_first_layer_height(&self) -> f64 {
        self.config.initial_layer_print_height()
    }

    /// `Print::brim_flow()`.
    ///
    /// Upstream dereferences `m_print_regions.front()` and `m_objects.front()`
    /// unconditionally; this returns `None` when either is empty rather than
    /// reading out of bounds.
    pub fn brim_flow(&self) -> Option<FlowResult<Flow>> {
        let region = self.print_regions.first()?;
        let object = self.objects.first()?;
        let mut width = self.config.initial_layer_line_width();
        if width.value <= 0. {
            width = region.config().inner_wall_line_width();
        }
        if width.value <= 0. {
            width = object.config().line_width();
        }
        // We currently use a random region's perimeter extruder. While this works
        // for most cases, we should probably consider all of the perimeter
        // extruders and take the one with, say, the smallest index. The same logic
        // should be applied to the code that selects the extruder during G-code
        // generation as well.
        Some(Flow::new_from_config_width(
            FlowRole::Perimeter,
            width,
            crate::print_region::nozzle_diameter_at(
                &self.config,
                (region.config().wall_filament() as i64 - 1) as usize,
            ) as f32,
            self.skirt_first_layer_height() as f32,
        ))
    }

    /// `Print::skirt_flow()`.
    pub fn skirt_flow(&self) -> Option<FlowResult<Flow>> {
        let object = self.objects.first()?;
        let mut width = self.config.initial_layer_line_width();
        if width.value <= 0. {
            width = object.config().line_width();
        }
        // We currently use a random object's support material extruder. While this
        // works for most cases, we should probably consider all of the support
        // material extruders and take the one with, say, the smallest index.
        Some(Flow::new_from_config_width(
            FlowRole::Perimeter,
            width,
            crate::print_region::nozzle_diameter_at(
                &self.config,
                (object.config().support_filament() as i64 - 1) as usize,
            ) as f32,
            self.skirt_first_layer_height() as f32,
        ))
    }

    // -----------------------------------------------------------------------
    // Geometry
    // -----------------------------------------------------------------------

    /// `Print::bounding_box()`: the bounding box of the objects placed in their
    /// copies' positions, without taking skirt / brim / support material into
    /// account. Scaled coordinates.
    ///
    /// Upstream this and [`Print::total_bounding_box`] sit inside an `#if 0`
    /// block; they are ported because the G-code exporter and the bed-shape
    /// checks want them, and because they are the documented meaning of
    /// "total bounding box".
    pub fn bounding_box(&self) -> BoundingBox {
        let mut bb = BoundingBox::new();
        for object in &self.objects {
            let obb = object.bounding_box();
            for instance in object.instances() {
                let mut b = obb;
                b.translate(instance.shift);
                bb.merge_bbox(&b);
            }
        }
        bb
    }

    /// `Print::total_bounding_box()`: the objects' bounding box grown by the
    /// widest of the perimeter half-width, the support margin, the brim and the
    /// skirt. Scaled coordinates.
    pub fn total_bounding_box(&self) -> BoundingBox {
        // Get the objects bounding box.
        let mut bb = self.bounding_box();
        if self.objects.is_empty() {
            return bb;
        }

        // We need to offset the objects bounding box by at least half the
        // perimeter extrusion width.
        let mut extra = self
            .objects
            .first()
            .and_then(|o| o.layers().first().map(|l| (o, l)))
            .and_then(|(object, layer)| {
                let lr = layer.regions().first()?;
                let region = self.print_regions.get(lr.region_id())?;
                let ctx = layer.context(&self.config, object.config());
                lr.flow(region, &ctx, FlowRole::Perimeter)
                    .ok()
                    .map(|f| f.width() as f64 / 2.)
            })
            .unwrap_or(0.);

        // Consider support material.
        if self.has_support_material() {
            extra = extra.max(SUPPORT_MATERIAL_MARGIN);
        }

        // Consider brim and skirt. `brim_width` is a per-object option in this
        // revision, so the default object config stands in for upstream's
        // `m_config.brim_width` (which no longer exists on `PrintConfig`; the
        // block is `#if 0`-ed out upstream for exactly that reason).
        let brim_width = self.default_object_config.brim_width();
        if brim_width > 0. {
            if let Some(Ok(brim_flow)) = self.brim_flow() {
                extra = extra.max(brim_width + brim_flow.width() as f64 / 2.);
            }
        }
        if self.has_skirt() {
            let mut skirts = self.config.skirt_loops();
            if skirts == 0 && self.has_infinite_skirt() {
                skirts = 1;
            }
            if let Some(Ok(skirt_flow)) = self.skirt_flow() {
                extra = extra.max(
                    brim_width
                        + self.config.skirt_distance()
                        + skirts as f64 * skirt_flow.spacing() as f64
                        + skirt_flow.width() as f64 / 2.,
                );
            }
        }

        if extra > 0. {
            bb.offset(scale_(extra));
        }
        bb
    }

    /// `Print::has_same_shrinkage_compensations()`.
    ///
    /// The filament shrinkage options are per-filament percentages; the print has
    /// "the same" compensation when every *used* filament agrees.
    pub fn has_same_shrinkage_compensations(&self) -> bool {
        let extruders = self.extruders(false);
        if extruders.is_empty() {
            return false;
        }
        let xy = self.config.filament_shrink();
        let z = self.config.filament_shrinkage_compensation_z();
        let at = |v: &[f64], i: usize| -> f64 {
            if v.is_empty() {
                100.
            } else {
                v[i.min(v.len() - 1)]
            }
        };
        let first = extruders[0] as usize;
        let (x0, z0) = (at(xy, first), at(z, first));
        extruders
            .iter()
            .all(|&e| at(xy, e as usize) == x0 && at(z, e as usize) == z0)
    }

    /// `Print::shrinkage_compensation()`: the per-axis scaling that compensates
    /// filament shrinkage. Returns `(1, 1, 1)` when the used filaments disagree,
    /// matching upstream's guard.
    pub fn shrinkage_compensation(&self) -> Vec3d {
        if !self.has_same_shrinkage_compensations() {
            return Vec3d::new(1., 1., 1.);
        }
        let extruders = self.extruders(false);
        let first = extruders[0] as usize;
        let at = |v: &[f64], i: usize| -> f64 {
            if v.is_empty() {
                100.
            } else {
                v[i.min(v.len() - 1)]
            }
        };
        let xy = 100. / at(self.config.filament_shrink(), first);
        let z = 100. / at(self.config.filament_shrinkage_compensation_z(), first);
        Vec3d::new(xy, xy, z)
    }

    // -----------------------------------------------------------------------
    // Region helpers
    // -----------------------------------------------------------------------

    /// `PrintObject::all_regions()`: every `PrintRegion` this `PrintObject`'s
    /// shared regions could produce.
    ///
    /// FIXME (upstream): this returns all *possible* regions before slicing, thus
    /// some of them may not be sliced in the end.
    pub fn object_all_regions(&self, object: &PrintObject) -> &[PrintRegion] {
        match object.shared_regions_id() {
            Some(idx) => &self.shared_regions[idx].all_regions,
            None => &[],
        }
    }

    /// `PrintObject::num_printing_regions()`.
    pub fn object_num_printing_regions(&self, object: &PrintObject) -> usize {
        self.object_all_regions(object).len()
    }

    /// The `ModelObject` a `PrintObject` was generated from
    /// (`PrintObjectBase::model_object()`).
    pub fn model_object_of(&self, object: &PrintObject) -> Option<&ModelObject> {
        self.model
            .objects
            .iter()
            .find(|mo| mo.id() == object.model_object_id())
    }

    /// The index of the `ModelObject` a `PrintObject` was generated from.
    pub fn model_object_idx_of(&self, object: &PrintObject) -> Option<usize> {
        self.model
            .objects
            .iter()
            .position(|mo| mo.id() == object.model_object_id())
    }

    /// `Print::auto_assign_extruders(model_object)`: assign a distinct extruder to
    /// every part of a multi-part object, as long as there are enough extruders.
    pub fn auto_assign_extruders(&self, model_object: &mut ModelObject) {
        // 1-based extruder identifier.
        let num_extruders = self.config.nozzle_diameter().len();
        if model_object.volumes.len() < num_extruders {
            for (extruder_id, volume) in (1..).zip(model_object.volumes.iter_mut()) {
                if !volume.config.has("extruder") || volume.config.extruder() == 0 {
                    volume
                        .config
                        .set_key_value("extruder", crate::config::ConfigOption::Int(extruder_id));
                }
            }
        }
    }
}

/// `sort_remove_duplicates(v)` (`libslic3r.h`).
fn sort_remove_duplicates<T: Ord>(v: &mut Vec<T>) {
    v.sort_unstable();
    v.dedup();
}

/// `transform3d_lower(lhs, rhs)` (`PrintApply.cpp`): lexicographic comparison of
/// the 16 matrix coefficients in Eigen's column-major storage order.
pub(crate) fn transform3d_lower(lhs: &Transform3d, rhs: &Transform3d) -> bool {
    let (lv, rv) = (transform3d_data(lhs), transform3d_data(rhs));
    for i in 0..16 {
        if lv[i] < rv[i] {
            return true;
        } else if lv[i] > rv[i] {
            return false;
        }
    }
    false
}

/// `transform3d_equal(lhs, rhs)` (`PrintApply.cpp`): exact coefficient equality.
pub(crate) fn transform3d_equal(lhs: &Transform3d, rhs: &Transform3d) -> bool {
    transform3d_data(lhs) == transform3d_data(rhs)
}

/// `Transform3d::data()`: the 16 coefficients in Eigen's column-major order.
pub(crate) fn transform3d_data(t: &Transform3d) -> [f64; 16] {
    let m = t.matrix();
    let mut out = [0.0f64; 16];
    for (col, o) in out.chunks_mut(4).enumerate() {
        for (row, v) in o.iter_mut().enumerate() {
            *v = m[row][col];
        }
    }
    out
}

/// `trafos_differ_in_rotation_by_z_and_mirroring_by_xy_only(t1, t2)`
/// (`PrintApply.cpp`).
pub(crate) fn trafos_differ_in_rotation_by_z_and_mirroring_by_xy_only(
    t1: &Transform3d,
    t2: &Transform3d,
) -> bool {
    let (d1, d2) = (transform3d_data(t1), transform3d_data(t2));
    if (d1[14] - d2[14]).abs() > EPSILON {
        // One of the objects is higher than the other above the build plate (or
        // below the build plate).
        return false;
    }
    // m = m2^-1 * m1 over the linear 3x3 blocks.
    let m1 = linear_block(&d1);
    let m2 = linear_block(&d2);
    let Some(m2inv) = invert3(&m2) else {
        return false;
    };
    let m = mul3(&m2inv, &m1);
    let z = [m[0][2], m[1][2], m[2][2]];
    if z[0].abs() > EPSILON || z[1].abs() > EPSILON || (z[2] - 1.).abs() > EPSILON {
        // Z direction or length changed.
        return false;
    }
    // Z still points in the same direction and it has the same length.
    let x = [m[0][0], m[1][0], m[2][0]];
    let y = [m[0][1], m[1][1], m[2][1]];
    if x[2].abs() > EPSILON || y[2].abs() > EPSILON {
        return false;
    }
    let lx2 = x[0] * x[0] + x[1] * x[1] + x[2] * x[2];
    let ly2 = y[0] * y[0] + y[1] * y[1] + y[2] * y[2];
    if lx2 - 1. > EPSILON * EPSILON || ly2 - 1. > EPSILON * EPSILON {
        return false;
    }
    // Verify whether the vectors x, y are still perpendicular.
    let d = x[0] * y[0] + x[1] * y[1] + x[2] * y[2];
    (d * d).abs() < EPSILON * lx2 * ly2
}

/// `t.matrix().block<3,3>(0,0)` as `[row][col]`.
fn linear_block(d: &[f64; 16]) -> [[f64; 3]; 3] {
    let mut m = [[0.0f64; 3]; 3];
    for (row, mrow) in m.iter_mut().enumerate() {
        for (col, v) in mrow.iter_mut().enumerate() {
            *v = d[col * 4 + row];
        }
    }
    m
}

fn mul3(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0f64; 3]; 3];
    for (i, orow) in out.iter_mut().enumerate() {
        for (j, o) in orow.iter_mut().enumerate() {
            *o = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
    out
}

fn invert3(m: &[[f64; 3]; 3]) -> Option<[[f64; 3]; 3]> {
    let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    if det == 0. {
        return None;
    }
    let inv_det = 1. / det;
    let mut out = [[0.0f64; 3]; 3];
    out[0][0] = (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * inv_det;
    out[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * inv_det;
    out[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * inv_det;
    out[1][0] = (m[1][2] * m[2][0] - m[1][0] * m[2][2]) * inv_det;
    out[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * inv_det;
    out[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * inv_det;
    out[2][0] = (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * inv_det;
    out[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * inv_det;
    out[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * inv_det;
    Some(out)
}

/// `model_volume_solid_or_modifier(mv)` (`PrintApply.cpp`).
pub(crate) fn model_volume_solid_or_modifier(mv: &ModelVolume) -> bool {
    use crate::model::ModelVolumeType::*;
    matches!(mv.volume_type(), ModelPart | NegativeVolume | ParameterModifier)
}

/// `ModelVolume::is_model_part()` lifted onto the type, because
/// [`VolumeRegion`] caches the type rather than borrowing the `ModelVolume`.
#[inline]
pub fn mvt_is_model_part(t: crate::model::ModelVolumeType) -> bool {
    t == crate::model::ModelVolumeType::ModelPart
}

/// `ModelVolume::is_modifier()` lifted onto the type.
#[inline]
pub fn mvt_is_modifier(t: crate::model::ModelVolumeType) -> bool {
    t == crate::model::ModelVolumeType::ParameterModifier
}

/// `ModelVolume::is_negative_volume()` lifted onto the type.
#[inline]
pub fn mvt_is_negative_volume(t: crate::model::ModelVolumeType) -> bool {
    t == crate::model::ModelVolumeType::NegativeVolume
}

mod process;
mod validate;

#[cfg(test)]
mod tests;
#[cfg(test)]
mod wipe_tower_tests;
