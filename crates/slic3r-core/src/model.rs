//! Port of libslic3r/Model.{hpp,cpp} (OrcaSlicer v2.3.2): the print bed content —
//! [`Model`], [`ModelObject`], [`ModelVolume`], [`ModelInstance`], [`ModelMaterial`], the
//! per-object / per-volume config overrides ([`ModelConfigObject`]) and the variable layer
//! height data ([`LayerHeightProfile`], [`LayerConfigRanges`]).
//!
//! # Ownership model
//!
//! Upstream is a graph of raw owning pointers with parent back-pointers: `Model` owns
//! `ModelObject*`, which owns `ModelVolume*` and `ModelInstance*`, and each child keeps a
//! `ModelObject* object` / `Model* m_model` pointer back up. That shape is not expressible
//! in safe Rust without reference counting, so the port uses **plain ownership downwards
//! and no back-pointers**:
//!
//! * [`Model`] owns `Vec<ModelObject>` and a `BTreeMap<String, ModelMaterial>`.
//! * [`ModelObject`] owns `Vec<ModelVolume>` and `Vec<ModelInstance>` by value.
//! * Children are addressed by index into those vectors.
//!
//! Identity is preserved exactly as upstream: every `ObjectBase`-derived class carries an
//! [`ObjectId`] handed out by a process-wide counter, so `Print::apply()` can still match a
//! background copy against the front-end model by id, and [`Model::delete_object_by_id`]
//! works. What changes is only *how you get to* a child: instead of
//! `volume->get_object()->get_model()->add_material(...)`, the few upstream methods that
//! walk back up the tree are hoisted onto the owner:
//!
//! | upstream                                            | here                                |
//! |-----------------------------------------------------|-------------------------------------|
//! | `ModelVolume::set_material_id(id)`                  | [`Model::set_volume_material_id`]   |
//! | `ModelVolume::material()`                           | [`Model::volume_material`]          |
//! | `ModelVolume::extruder_id()`                        | [`ModelObject::volume_extruder_id`] |
//! | `ModelObject::split()` (calls `m_model->add_object`)| [`Model::split_object`]             |
//!
//! Meshes are shared through `Arc<TriangleMesh>`, the direct analogue of upstream's
//! `std::shared_ptr<const TriangleMesh>` — `add_volume_with_shared_mesh` and the 3MF reader
//! both rely on the cheap clone.
//!
//! # Bounding box caches
//!
//! Upstream caches `bounding_box_approx`, `bounding_box_exact`, `raw_bounding_box`,
//! `raw_mesh_bounding_box` and the min/max Z in `mutable` members behind `&self` accessors.
//! Interior mutability would cost `ModelObject: Sync`, which the (rayon-based) pipeline
//! wants, so the caches are dropped and every accessor recomputes. Results are identical —
//! the cache is purely a speed optimisation — and [`ModelObject::invalidate_bounding_box`]
//! is kept as an (empty) call so ported call sites read like the original.
//!
//! One upstream behaviour is *not* reproducible without the cache and is called out at
//! [`ModelObject::min_z`].
//!
//! # Not ported
//!
//! * Cut / split-by-plane surgery: `CutObjectBase`, `CutConnector*`, `ModelVolume::CutInfo`,
//!   `invalidate_cut`, `delete_connectors`, `clone_for_cut`, `make_boolean`, `merge_volumes`.
//! * Emboss / text volumes (`TextConfiguration`, `EmbossShape`) and `ModelVolume::is_text` /
//!   `is_svg`.
//! * `FacetsAnnotation::exterior_facets` and the `FaceDetector` pass that fills it.
//!   The other four annotations are ported: see [`FacetsAnnotation`].
//! * SLA fields (`sla_support_points`, `sla_drain_holes`, `sla_points_status`, `brim_points`).
//! * Arrangement (`get_arrange_polygon`, `apply_arrange_result`, `duplicate_objects_grid`),
//!   the build-volume state machine (`update_print_volume_state`;
//!   `ModelInstanceEPrintVolumeState` is ported as data only) and everything BBS backup /
//!   plate / project related.
//! * `ModelWipeTower`, `ModelDesignInfo` / `ModelProfileInfo` / `ModelInfo`,
//!   `calib_pa_pattern`.
//! * `ModelInstance::get_auto_brim_width()`: dead upstream — the no-argument
//!   overload opens with `return 0.;` and the two-argument one has no other
//!   caller. The live auto-brim estimator is `Brim.cpp`'s
//!   `configBrimWidthByVolumeGroups`, ported in [`crate::brim`].
//!
//! # Statics
//!
//! `Model::extruderParamsMap` and `Model::printSpeedMap` are process-wide mutable
//! statics upstream, refilled from the full config immediately before every slice
//! (`OrcaSlicer.cpp` for the CLI, `Plater.cpp` for the GUI). [`ExtruderParams`] and
//! [`GlobalSpeedMap`] are ported as plain values built by
//! [`Model::set_extruder_params`] and [`Model::set_print_speed_table`], which the
//! caller threads through instead. `printSpeedMap.bed_poly` is not ported; see
//! [`GlobalSpeedMap`].
//! * `ModelVolume::calculate_convex_hull` and everything reading `m_convex_hull`
//!   (`get_convex_hull`, `instance_convex_hull_bounding_box`, `convex_hull_2d`): upstream
//!   calls qhull through `TriangleMesh::convex_hull_3d`, which `triangle_mesh` does not port.
//! * `convert_units`, `bake_xy_rotation_into_meshes`, `sort_volumes`, `print_info`,
//!   `propose_export_file_name_and_path`, `get_backup_path` and the cereal serialization.
//! * `Model::read_from_step` (OpenCASCADE). `read_from_archive` *is* ported, as the
//!   importer routing — see [`Model::read_from_archive`].

use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;

use slic3r_admesh::IndexedTriangleSet;

use crate::bounding_box::BoundingBoxf3;
use crate::config::{ConfigOption, ConfigSubstitutionContext};
use crate::geometry::{
    assemble_transform, extract_euler_angles, rotation_transform, scale_transform, Transformation,
};
use crate::libslic3r::{Axis, SlicingError, EPSILON};
use crate::point::{Matrix3d, Transform3d, Vec3d};
use crate::print_config::{ConfigBase, DynamicPrintConfig};
use crate::triangle_mesh::{axis_angle_rotation, TriangleMesh, TriangleMeshStats};
use crate::triangle_selector::{
    EnforcerBlockerType, TriangleBitStreamMapping, TriangleSelector, TriangleSplittingData,
};

/// `CustomGCode::Info`, the value side of [`Model::plates_custom_gcodes`].
pub use crate::gcode::custom_gcode::Info as CustomGCodeInfo;

/// `Slic3r::En3mfType`: which importer [`Model::read_from_archive`] used.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum En3mfType {
    #[default]
    FromPrusa,
    FromBbs,
    FromOther,
}

/// `SINKING_Z_THRESHOLD`.
pub const SINKING_Z_THRESHOLD: f64 = -0.001;
/// `SINKING_MIN_Z_THRESHOLD`.
pub const SINKING_MIN_Z_THRESHOLD: f64 = 0.05;

/// `volume_threshold_inches` (Model.cpp): `8.0 // 9 = 2*2*2`.
const VOLUME_THRESHOLD_INCHES: f32 = 8.0;
/// `volume_threshold_meters`: `0.008 = 0.2*0.2*0.2`.
const VOLUME_THRESHOLD_METERS: f32 = 0.008;
/// `zero_volume`.
const ZERO_VOLUME: f32 = 0.000_000_000_1;

// ---------------------------------------------------------------------------
// ObjectID / ObjectBase (ObjectID.hpp)
// ---------------------------------------------------------------------------

/// `Slic3r::ObjectID`. Valid IDs are strictly positive; `0` is the invalid ID.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct ObjectId(pub u64);

impl ObjectId {
    /// `ObjectID::valid()`.
    #[inline]
    pub fn valid(self) -> bool {
        self.0 != 0
    }
    /// `ObjectID::invalid()`.
    #[inline]
    pub fn invalid(self) -> bool {
        self.0 == 0
    }
}

/// `ObjectBase::s_last_id`. Upstream notes the counter is *not* thread safe because the
/// front end only ever allocates from the main thread; an atomic costs nothing here and
/// removes the caveat.
static LAST_OBJECT_ID: AtomicU64 = AtomicU64::new(0);

/// `ObjectBase::generate_new_id()`.
pub fn generate_new_object_id() -> ObjectId {
    ObjectId(LAST_OBJECT_ID.fetch_add(1, Ordering::Relaxed) + 1)
}

/// `ObjectWithTimestamp::Timestamp`.
pub type Timestamp = u64;

/// `ObjectWithTimestamp::s_last_timestamp`. The first timestamp is non-zero, as a zero
/// timestamp means "not reliable" to the Undo/Redo stack.
static LAST_TIMESTAMP: AtomicU64 = AtomicU64::new(1);

fn generate_new_timestamp() -> Timestamp {
    LAST_TIMESTAMP.fetch_add(1, Ordering::Relaxed) + 1
}

// ---------------------------------------------------------------------------
// LayerHeightProfile
// ---------------------------------------------------------------------------

/// `Slic3r::LayerHeightProfile`: the `<z, layer_height>` pairs packed into a 1D array,
/// carrying an `ObjectID` and a content timestamp.
#[derive(Clone, Debug)]
pub struct LayerHeightProfile {
    id: ObjectId,
    timestamp: Timestamp,
    data: Vec<f64>,
}

impl Default for LayerHeightProfile {
    fn default() -> Self {
        Self::new()
    }
}

impl LayerHeightProfile {
    /// Default constructor: assigns a unique ID.
    pub fn new() -> Self {
        LayerHeightProfile {
            id: generate_new_object_id(),
            timestamp: 1,
            data: Vec::new(),
        }
    }

    /// The `explicit LayerHeightProfile(int)` constructor: an invalid ID, to be replaced by
    /// one copied from elsewhere.
    pub fn new_invalid() -> Self {
        LayerHeightProfile {
            id: ObjectId(0),
            timestamp: 1,
            data: Vec::new(),
        }
    }

    #[inline]
    pub fn id(&self) -> ObjectId {
        self.id
    }

    pub fn set_new_unique_id(&mut self) {
        self.id = generate_new_object_id();
    }

    #[inline]
    pub fn timestamp(&self) -> Timestamp {
        self.timestamp
    }

    #[inline]
    pub fn timestamp_matches(&self, rhs: &LayerHeightProfile) -> bool {
        self.timestamp == rhs.timestamp
    }

    /// `ObjectWithTimestamp::touch()`.
    pub fn touch(&mut self) {
        self.timestamp = generate_new_timestamp();
    }

    /// `LayerHeightProfile::assign()`: assign the content if the timestamp differs, don't
    /// assign an `ObjectID`.
    pub fn assign(&mut self, rhs: &LayerHeightProfile) {
        if !self.timestamp_matches(rhs) {
            self.data = rhs.data.clone();
            self.timestamp = rhs.timestamp;
        }
    }

    /// `LayerHeightProfile::get()`.
    #[inline]
    pub fn get(&self) -> &[f64] {
        &self.data
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.data.is_empty()
    }

    /// `LayerHeightProfile::set()`: only touches when the data actually changes.
    pub fn set(&mut self, data: Vec<f64>) {
        if self.data != data {
            self.data = data;
            self.touch();
        }
    }

    pub fn clear(&mut self) {
        self.data.clear();
        self.touch();
    }
}

// ---------------------------------------------------------------------------
// FacetsAnnotation (Model.hpp)
// ---------------------------------------------------------------------------

/// `Slic3r::FacetsAnnotation` (`Model.hpp`, implementation at `Model.cpp:3406-3521`): one
/// volume's painted facets, held in the compact form a 3MF stores, plus an `ObjectID` and a
/// content timestamp (`ObjectWithTimestamp`) that `Print::apply` compares for invalidation.
///
/// The data is *not* decoded on load. Every query builds a
/// [`crate::triangle_selector::TriangleSelector`] over the volume's mesh, deserializes into
/// it and asks it — which is why the annotation can be copied around without the mesh, and
/// why `has_facets` can answer without one at all.
#[derive(Clone, Debug)]
pub struct FacetsAnnotation {
    id: ObjectId,
    timestamp: Timestamp,
    data: TriangleSplittingData,
}

impl Default for FacetsAnnotation {
    fn default() -> Self {
        Self::new()
    }
}

impl FacetsAnnotation {
    pub fn new() -> Self {
        FacetsAnnotation {
            id: generate_new_object_id(),
            timestamp: 1,
            data: TriangleSplittingData::new(),
        }
    }

    /// The `explicit FacetsAnnotation(int)` constructor: an invalid ID, to be replaced by one
    /// copied from elsewhere.
    pub fn new_invalid() -> Self {
        FacetsAnnotation {
            id: ObjectId(0),
            timestamp: 1,
            data: TriangleSplittingData::new(),
        }
    }

    #[inline]
    pub fn id(&self) -> ObjectId {
        self.id
    }

    pub fn set_new_unique_id(&mut self) {
        self.id = generate_new_object_id();
    }

    #[inline]
    pub fn timestamp(&self) -> Timestamp {
        self.timestamp
    }

    #[inline]
    pub fn timestamp_matches(&self, rhs: &FacetsAnnotation) -> bool {
        self.timestamp == rhs.timestamp
    }

    /// `ObjectWithTimestamp::touch()`.
    pub fn touch(&mut self) {
        self.timestamp = generate_new_timestamp();
    }

    /// `ObjectWithTimestamp::assign()`, used by `ModelObject::assign_copy`
    /// (`Model.cpp:1855-1858`): assign the content if the timestamp differs, don't assign an
    /// `ObjectID`.
    pub fn assign(&mut self, rhs: &FacetsAnnotation) {
        if !self.timestamp_matches(rhs) {
            self.data = rhs.data.clone();
            self.timestamp = rhs.timestamp;
        }
    }

    /// `FacetsAnnotation::get_data()`.
    #[inline]
    pub fn get_data(&self) -> &TriangleSplittingData {
        &self.data
    }

    /// Consume the annotation and hand back its data. Not an upstream member; it is what the
    /// tests need, since upstream builds the data in place.
    #[inline]
    pub fn into_data(self) -> TriangleSplittingData {
        self.data
    }

    /// `FacetsAnnotation::empty()`.
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.data.triangles_to_split.is_empty()
    }

    /// `FacetsAnnotation::reset()`.
    pub fn reset(&mut self) {
        self.data.triangles_to_split.clear();
        self.data.bitstream.clear();
        self.touch();
    }

    /// `FacetsAnnotation::equals()`.
    #[inline]
    pub fn equals(&self, other: &FacetsAnnotation) -> bool {
        self.data == other.data
    }

    /// `FacetsAnnotation::set(const TriangleSelector&)` with the data already serialized;
    /// only touches when the data actually changes, as upstream does.
    pub fn set_data(&mut self, data: TriangleSplittingData) -> bool {
        if self.data != data {
            self.data = data;
            self.touch();
            return true;
        }
        false
    }

    /// `FacetsAnnotation::get_facets(mv, type)`.
    pub fn get_facets(&self, mv: &ModelVolume, type_: EnforcerBlockerType) -> IndexedTriangleSet {
        let mut selector = TriangleSelector::new(mv.mesh());
        // "Reset of TriangleSelector is done inside TriangleSelector's constructor, so we
        // don't need it to perform it again in deserialize()."
        selector.deserialize(&self.data);
        selector.get_facets(type_)
    }

    /// `FacetsAnnotation::get_facets(mv, facets_per_type)` (the BBS overload).
    pub fn get_facets_per_type(&self, mv: &ModelVolume) -> Vec<IndexedTriangleSet> {
        let mut selector = TriangleSelector::new(mv.mesh());
        selector.deserialize(&self.data);
        selector.get_facets_per_type()
    }

    /// `FacetsAnnotation::get_facets_strict(mv, type)`.
    pub fn get_facets_strict(&self, mv: &ModelVolume, type_: EnforcerBlockerType) -> IndexedTriangleSet {
        let mut selector = TriangleSelector::new(mv.mesh());
        selector.deserialize(&self.data);
        selector.get_facets_strict(type_)
    }

    /// `FacetsAnnotation::has_facets(mv, type)` — which ignores `mv` upstream too: it calls
    /// the static `TriangleSelector::has_facets(m_data, type)`, a bit-stream walk that needs
    /// no mesh.
    pub fn has_facets(&self, type_: EnforcerBlockerType) -> bool {
        crate::triangle_selector::data_has_facets(&self.data, type_)
    }

    /// `FacetsAnnotation::get_triangle_as_string(triangle_idx)`: "Following function takes
    /// data from a triangle and encodes it as string of hexadecimal numbers (one digit per
    /// triangle). Used for 3MF export, changing it may break backwards compatibility !!!!!"
    ///
    /// Ported even though this crate does not write 3MF, because it is the inverse of
    /// [`Self::set_triangle_from_string`] and the only executable statement of what the
    /// archive's encoding is.
    pub fn get_triangle_as_string(&self, triangle_idx: i32) -> String {
        let tts = &self.data.triangles_to_split;
        // `std::lower_bound` on `triangle_idx`.
        let pos = tts.partition_point(|l| l.triangle_idx < triangle_idx);
        if pos >= tts.len() || tts[pos].triangle_idx != triangle_idx {
            return String::new();
        }
        let mut offset = tts[pos].bitstream_start_idx as usize;
        let end = if pos + 1 == tts.len() {
            self.data.bitstream.len()
        } else {
            tts[pos + 1].bitstream_start_idx as usize
        };
        let mut out = String::new();
        while offset < end {
            let mut next_code = 0u32;
            for i in (0..4).rev() {
                next_code <<= 1;
                next_code |= u32::from(self.data.bitstream[offset + i]);
            }
            offset += 4;
            debug_assert!(next_code <= 15);
            let digit = if next_code < 10 {
                (b'0' + next_code as u8) as char
            } else {
                (b'A' + (next_code - 10) as u8) as char
            };
            out.insert(0, digit);
        }
        out
    }

    /// `FacetsAnnotation::set_triangle_from_string(triangle_id, str)`: "Recover triangle
    /// splitting & state from string of hexadecimal values previously generated by
    /// `get_triangle_as_string`. Used to load from 3MF."
    ///
    /// The string is consumed **right to left**, each hexadecimal digit contributing four
    /// bits LSB first. Callers must append triangles in ascending index order; upstream
    /// asserts that, and both 3MF readers do it.
    pub fn set_triangle_from_string(&mut self, triangle_id: i32, s: &str) {
        debug_assert!(!s.is_empty());
        debug_assert!(self
            .data
            .triangles_to_split
            .last()
            .map(|l| l.triangle_idx < triangle_id)
            .unwrap_or(true));
        self.data.triangles_to_split.push(TriangleBitStreamMapping::new(
            triangle_id,
            self.data.bitstream.len() as i32,
        ));

        let bitstream_start_idx = self.data.bitstream.len();
        for ch in s.chars().rev() {
            let dec = match ch {
                '0'..='9' => ch as i32 - '0' as i32,
                'A'..='F' => 10 + (ch as i32 - 'A' as i32),
                _ => {
                    // Upstream `assert(false)` and leaves `dec` at 0.
                    debug_assert!(false, "non-hexadecimal digit in a paint attribute");
                    0
                }
            };
            for i in 0..4 {
                self.data.bitstream.push(dec & (1 << i) != 0);
            }
        }

        self.data.update_used_states(bitstream_start_idx);
    }

    /// `FacetsAnnotation::reserve(size)` / `shrink_to_fit()`: capacity hints upstream uses to
    /// avoid reallocating while a 3MF is read. They do not change the content.
    pub fn reserve(&mut self, triangles_count: usize) {
        self.data.triangles_to_split.reserve(triangles_count);
    }

    pub fn shrink_to_fit(&mut self) {
        self.data.triangles_to_split.shrink_to_fit();
        self.data.bitstream.shrink_to_fit();
    }
}

// ---------------------------------------------------------------------------
// ModelConfigObject (Model.hpp) on top of ModelConfig (PrintConfig.hpp)
// ---------------------------------------------------------------------------

/// `Slic3r::ModelConfigObject`, i.e. `ObjectBase` + `ModelConfig`: a [`DynamicPrintConfig`]
/// of per-object / per-volume overrides on top of the global configuration, plus a content
/// timestamp used by the Undo/Redo stack.
///
/// Upstream splits this over two classes only so that `ModelConfig` can be reused without
/// an `ObjectID`; nothing in the headless pipeline needs that split, so they are merged.
#[derive(Clone, Debug)]
pub struct ModelConfigObject {
    id: ObjectId,
    timestamp: Timestamp,
    data: DynamicPrintConfig,
}

impl Default for ModelConfigObject {
    fn default() -> Self {
        Self::new()
    }
}

impl ModelConfigObject {
    pub fn new() -> Self {
        ModelConfigObject {
            id: generate_new_object_id(),
            timestamp: 1,
            data: DynamicPrintConfig::new(),
        }
    }

    /// The `explicit ModelConfigObject(int)` constructor: an invalid ID.
    pub fn new_invalid() -> Self {
        ModelConfigObject {
            id: ObjectId(0),
            timestamp: 1,
            data: DynamicPrintConfig::new(),
        }
    }

    #[inline]
    pub fn id(&self) -> ObjectId {
        self.id
    }

    pub fn set_new_unique_id(&mut self) {
        self.id = generate_new_object_id();
    }

    /// `ModelConfig::timestamp()`.
    #[inline]
    pub fn timestamp(&self) -> Timestamp {
        self.timestamp
    }

    #[inline]
    pub fn timestamp_matches(&self, rhs: &ModelConfigObject) -> bool {
        self.timestamp == rhs.timestamp
    }

    /// `ModelConfig::touch()`. Not thread safe upstream; an atomic counter here.
    pub fn touch(&mut self) {
        self.timestamp = generate_new_timestamp();
    }

    /// `ModelConfig::reset()`: clears and bumps the timestamp, so the deleted state counts
    /// as a change from the Undo/Redo stack's perspective.
    pub fn reset(&mut self) {
        self.data.clear();
        self.touch();
    }

    /// `ModelConfig::assign_config(const ModelConfig&)`: assigns nothing when the
    /// timestamps already match.
    pub fn assign_config(&mut self, rhs: &ModelConfigObject) {
        if self.timestamp != rhs.timestamp {
            self.data = rhs.data.clone();
            self.timestamp = rhs.timestamp;
        }
    }

    /// `ModelConfig::assign_config(const DynamicPrintConfig&)`: assigns (and touches) only
    /// when the dictionaries differ.
    pub fn assign_dynamic_config(&mut self, rhs: DynamicPrintConfig) {
        if self.data.options != rhs.options {
            self.data = rhs;
            self.touch();
        }
    }

    /// `ModelConfig::apply(const ModelConfig&, bool)`.
    pub fn apply(&mut self, other: &ModelConfigObject, ignore_nonexistent: bool) {
        self.apply_config(&other.data, ignore_nonexistent);
    }

    /// `ModelConfig::apply(const ConfigBase&, bool)`.
    pub fn apply_config(&mut self, other: &dyn ConfigBase, ignore_nonexistent: bool) {
        let keys = other.keys();
        let _ = self.data.apply_only(other, &keys, ignore_nonexistent);
        self.touch();
    }

    /// `ModelConfig::apply_only()`.
    pub fn apply_only(&mut self, other: &dyn ConfigBase, keys: &[String], ignore_nonexistent: bool) {
        let _ = self.data.apply_only(other, keys, ignore_nonexistent);
        self.touch();
    }

    /// `ModelConfig::set_key_value()`.
    pub fn set_key_value(&mut self, opt_key: &str, opt: ConfigOption) {
        self.data.set_key_value(opt_key, opt);
        self.touch();
    }

    /// `ModelConfig::set_deserialize()`.
    ///
    /// Upstream lets a bad value throw out into the 3MF / AMF reader, which catches per
    /// key; `set_deserialize_nothrow` is that contract without unwinding.
    pub fn set_deserialize(
        &mut self,
        opt_key: &str,
        value: &str,
        substitutions: &mut ConfigSubstitutionContext,
    ) {
        self.data
            .set_deserialize_nothrow(opt_key, value, substitutions, false);
        self.touch();
    }

    /// `ModelConfig::erase()`.
    pub fn erase(&mut self, opt_key: &str) -> bool {
        let out = self.data.erase(opt_key);
        if out {
            self.touch();
        }
        out
    }

    /// `ModelConfig::get()`.
    #[inline]
    pub fn get(&self) -> &DynamicPrintConfig {
        &self.data
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.data.is_empty()
    }

    #[inline]
    pub fn size(&self) -> usize {
        self.data.options.len()
    }

    #[inline]
    pub fn keys(&self) -> Vec<String> {
        self.data.keys()
    }

    #[inline]
    pub fn has(&self, opt_key: &str) -> bool {
        self.data.has(opt_key)
    }

    #[inline]
    pub fn option(&self, opt_key: &str) -> Option<&ConfigOption> {
        self.data.option(opt_key)
    }

    /// `ModelConfig::opt_int()`.
    pub fn opt_int(&self, opt_key: &str) -> i32 {
        self.data
            .option(opt_key)
            .and_then(|o| o.get_int().ok())
            .unwrap_or(0)
    }

    /// `ModelConfig::extruder()`.
    #[inline]
    pub fn extruder(&self) -> i32 {
        self.opt_int("extruder")
    }

    /// `ModelConfig::opt_float()`.
    pub fn opt_float(&self, opt_key: &str) -> f64 {
        self.data
            .option(opt_key)
            .and_then(|o| o.get_float().ok())
            .unwrap_or(0.)
    }
}

// ---------------------------------------------------------------------------
// t_layer_config_ranges (Slicing.hpp)
// ---------------------------------------------------------------------------

/// `t_layer_height_range` (`std::pair<coordf_t, coordf_t>`) used as a `std::map` key.
///
/// `f64` is not `Ord`, so the pair is wrapped and ordered by `f64::total_cmp`, which agrees
/// with `std::pair`'s `operator<` for every value a layer range can hold (both bounds are
/// finite and non-negative).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LayerHeightRangeKey(pub f64, pub f64);

impl Eq for LayerHeightRangeKey {}

impl PartialOrd for LayerHeightRangeKey {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for LayerHeightRangeKey {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.0.total_cmp(&other.0).then(self.1.total_cmp(&other.1))
    }
}

/// `t_layer_config_ranges`.
pub type LayerConfigRanges = BTreeMap<LayerHeightRangeKey, ModelConfigObject>;

// ---------------------------------------------------------------------------
// Transformation accessors (Geometry.cpp)
// ---------------------------------------------------------------------------
//
// `geometry::Transformation` only ports the offset accessors; the rotation / scaling
// factor / mirror accessors need Eigen's `Transform::computeRotationScaling`, a 3x3 polar
// decomposition. They live here as free functions until `geometry` grows them, at which
// point these should be deleted and the calls redirected.

/// Cyclic Jacobi eigen decomposition of a symmetric 3x3 matrix. Returns
/// `(eigenvalues, eigenvectors_as_columns)`, unsorted.
fn jacobi_eigen_sym3(input: &Matrix3d) -> ([f64; 3], Matrix3d) {
    let mut a = input.m;
    let mut v = Matrix3d::identity().m;
    for _ in 0..64 {
        let off = a[0][1].abs() + a[0][2].abs() + a[1][2].abs();
        if off <= 1e-300 {
            break;
        }
        for &(p, q) in &[(0usize, 1usize), (0, 2), (1, 2)] {
            let apq = a[p][q];
            if apq.abs() <= 1e-300 {
                continue;
            }
            let theta = (a[q][q] - a[p][p]) / (2.0 * apq);
            let t = if theta == 0.0 {
                1.0
            } else {
                let sign = if theta >= 0.0 { 1.0 } else { -1.0 };
                sign / (theta.abs() + (theta * theta + 1.0).sqrt())
            };
            let c = 1.0 / (t * t + 1.0).sqrt();
            let s = t * c;
            // A <- J^T A J, with J the Givens rotation in the (p, q) plane.
            for row in a.iter_mut() {
                let akp = row[p];
                let akq = row[q];
                row[p] = c * akp - s * akq;
                row[q] = s * akp + c * akq;
            }
            {
                // `p < q` for every pair below, so the two rows can be split apart.
                let (head, tail) = a.split_at_mut(q);
                for (apk, aqk) in head[p].iter_mut().zip(tail[0].iter_mut()) {
                    let (old_p, old_q) = (*apk, *aqk);
                    *apk = c * old_p - s * old_q;
                    *aqk = s * old_p + c * old_q;
                }
            }
            // V <- V J.
            for row in v.iter_mut() {
                let vp = row[p];
                let vq = row[q];
                row[p] = c * vp - s * vq;
                row[q] = s * vp + c * vq;
            }
        }
    }
    ([a[0][0], a[1][1], a[2][2]], Matrix3d { m: v })
}

/// Singular value decomposition `m = u * diag(s) * v^T` with `s` sorted descending and
/// non-negative, matching `Eigen::JacobiSVD<Matrix3d>(ComputeFullU | ComputeFullV)`.
fn svd3(m: &Matrix3d) -> (Matrix3d, Vec3d, Matrix3d) {
    let mtm = m.transpose() * *m;
    let (eigenvalues, eigenvectors) = jacobi_eigen_sym3(&mtm);

    // Sort the singular values descending, permuting the right singular vectors with them.
    let mut order = [0usize, 1, 2];
    order.sort_by(|&i, &j| eigenvalues[j].total_cmp(&eigenvalues[i]));
    let mut s = [0.0f64; 3];
    let mut vcols = [Vec3d::zero(); 3];
    for (k, &i) in order.iter().enumerate() {
        s[k] = eigenvalues[i].max(0.0).sqrt();
        vcols[k] = eigenvectors.col(i);
    }

    // Left singular vectors: u_k = m * v_k / s_k, completing a degenerate basis with cross
    // products so that `u` stays orthonormal (Eigen completes it with Householder).
    let tol = s[0] * 1e-12;
    let mut ucols = [Vec3d::zero(); 3];
    let mut degenerate = [false; 3];
    for k in 0..3 {
        if s[k] > tol && s[k] > 0.0 {
            let u = *m * vcols[k];
            let n = u.norm();
            ucols[k] = Vec3d::new(u.x / n, u.y / n, u.z / n);
        } else {
            degenerate[k] = true;
        }
    }
    for k in 0..3 {
        if !degenerate[k] {
            continue;
        }
        let (a, b) = ((k + 1) % 3, (k + 2) % 3);
        let mut u = if !degenerate[a] && !degenerate[b] {
            ucols[a].cross(ucols[b])
        } else if !degenerate[a] {
            let alt = if ucols[a].x.abs() < 0.9 {
                Vec3d::new(1.0, 0.0, 0.0)
            } else {
                Vec3d::new(0.0, 1.0, 0.0)
            };
            ucols[a].cross(alt)
        } else {
            Vec3d::new(
                if k == 0 { 1.0 } else { 0.0 },
                if k == 1 { 1.0 } else { 0.0 },
                if k == 2 { 1.0 } else { 0.0 },
            )
        };
        let n = u.norm();
        if n > 0.0 {
            u = Vec3d::new(u.x / n, u.y / n, u.z / n);
        }
        ucols[k] = u;
        degenerate[k] = false;
    }

    let u = Matrix3d::from_rows(
        [ucols[0].x, ucols[1].x, ucols[2].x],
        [ucols[0].y, ucols[1].y, ucols[2].y],
        [ucols[0].z, ucols[1].z, ucols[2].z],
    );
    let v = Matrix3d::from_rows(
        [vcols[0].x, vcols[1].x, vcols[2].x],
        [vcols[0].y, vcols[1].y, vcols[2].y],
        [vcols[0].z, vcols[1].z, vcols[2].z],
    );
    (u, Vec3d::new(s[0], s[1], s[2]), v)
}

fn diagonal(d: Vec3d) -> Matrix3d {
    Matrix3d::from_rows([d.x, 0.0, 0.0], [0.0, d.y, 0.0], [0.0, 0.0, d.z])
}

/// `Eigen::Transform::computeRotationScaling(&rotation, &scaling)`: the polar decomposition
/// `linear = rotation * scaling`, where `rotation` is a proper rotation (`det == +1`) and
/// `scaling` is the symmetric `V S V^T`. A reflection in the input is therefore carried by a
/// negative *first* singular value inside `scaling`, exactly as Eigen does it
/// (`sv(0) *= x; m.col(0) /= x;`).
fn compute_rotation_scaling(linear: &Matrix3d) -> (Matrix3d, Matrix3d) {
    let (u, sv, v) = svd3(linear);
    let x = (u * v.transpose()).determinant();
    let x = if x < 0.0 { -1.0 } else { 1.0 };
    let scaling = v * diagonal(Vec3d::new(sv.x * x, sv.y, sv.z)) * v.transpose();
    let mut m = u.m;
    for row in m.iter_mut() {
        row[0] /= x;
    }
    let rotation = Matrix3d { m } * v.transpose();
    (rotation, scaling)
}

/// `Geometry::extract_rotation_matrix(trafo)`.
fn extract_rotation_matrix(trafo: &Transform3d) -> Matrix3d {
    compute_rotation_scaling(&trafo.linear).0
}

/// `Geometry::extract_scale(trafo)`.
fn extract_scale(trafo: &Transform3d) -> Matrix3d {
    compute_rotation_scaling(&trafo.linear).1
}

/// `Transformation::get_rotation()`.
pub fn transformation_get_rotation(t: &Transformation) -> Vec3d {
    extract_euler_angles(&extract_rotation_matrix(t.get_matrix()))
}

/// `Transformation::set_rotation(const Vec3d&)`.
pub fn transformation_set_rotation(t: &mut Transformation, rotation: Vec3d) {
    let offset = t.get_offset();
    let scale = extract_scale(t.get_matrix());
    let mut m = rotation_transform(rotation) * Transform3d::from_linear(scale);
    m.translation = offset;
    t.set_matrix(m);
}

/// `Transformation::get_scaling_factor()`.
///
/// Upstream quirk, preserved: it reads the *diagonal* of the symmetric scaling matrix
/// `V S V^T`, which is the true per-axis scale only when the transform has no skew. A
/// skewed matrix reports the diagonal anyway. Pinned by
/// `transformation_decomposition_round_trips`.
pub fn transformation_get_scaling_factor(t: &Transformation) -> Vec3d {
    let scale = extract_scale(t.get_matrix());
    Vec3d::new(scale.m[0][0].abs(), scale.m[1][1].abs(), scale.m[2][2].abs())
}

/// `Transformation::set_scaling_factor(const Vec3d&)`.
pub fn transformation_set_scaling_factor(t: &mut Transformation, scaling_factor: Vec3d) {
    debug_assert!(scaling_factor.x > 0.0 && scaling_factor.y > 0.0 && scaling_factor.z > 0.0);
    let offset = t.get_offset();
    let rotation = extract_rotation_matrix(t.get_matrix());
    let mut m = Transform3d::from_linear(rotation) * scale_transform(scaling_factor);
    m.translation = offset;
    t.set_matrix(m);
}

/// `Transformation::get_mirror()`.
pub fn transformation_get_mirror(t: &Transformation) -> Vec3d {
    let scale = extract_scale(t.get_matrix());
    Vec3d::new(
        scale.m[0][0] / scale.m[0][0].abs(),
        scale.m[1][1] / scale.m[1][1].abs(),
        scale.m[2][2] / scale.m[2][2].abs(),
    )
}

/// `Transformation::set_mirror(const Vec3d&)`.
pub fn transformation_set_mirror(t: &mut Transformation, mirror: Vec3d) {
    let mut copy = mirror;
    let abs_mirror = mirror.cwise_abs();
    for i in 0..3 {
        if abs_mirror[i] == 0.0 {
            copy[i] = 1.0;
        } else if abs_mirror[i] != 1.0 {
            copy[i] /= abs_mirror[i];
        }
    }
    let (rotation, mut scale) = compute_rotation_scaling(&t.get_matrix().linear);
    let curr_scales = Vec3d::new(scale.m[0][0], scale.m[1][1], scale.m[2][2]);
    let signs = curr_scales.cwise_product(copy);
    for i in 0..3 {
        if signs[i] < 0.0 {
            scale.m[i][i] = -scale.m[i][i];
        }
    }
    let offset = t.get_offset();
    let mut m = Transform3d::from_linear(rotation * scale);
    m.translation = offset;
    t.set_matrix(m);
}

fn axis_index(axis: Axis) -> usize {
    match axis {
        Axis::X => 0,
        Axis::Y => 1,
        _ => 2,
    }
}

fn unit_axis(axis: Axis) -> Vec3d {
    match axis {
        Axis::X => Vec3d::new(1.0, 0.0, 0.0),
        Axis::Y => Vec3d::new(0.0, 1.0, 0.0),
        _ => Vec3d::new(0.0, 0.0, 1.0),
    }
}

// ---------------------------------------------------------------------------
// ModelMaterial
// ---------------------------------------------------------------------------

/// `t_model_material_id`.
pub type ModelMaterialId = String;

/// `Slic3r::ModelMaterial`: a material shared across the `ModelObject`s of one `Model`.
#[derive(Clone, Debug)]
pub struct ModelMaterial {
    id: ObjectId,
    /// `attributes`: defined by the AMF file format, unused by the slicer itself.
    pub attributes: BTreeMap<String, String>,
    pub config: ModelConfigObject,
}

impl Default for ModelMaterial {
    fn default() -> Self {
        Self::new()
    }
}

impl ModelMaterial {
    pub fn new() -> Self {
        ModelMaterial {
            id: generate_new_object_id(),
            attributes: BTreeMap::new(),
            config: ModelConfigObject::new(),
        }
    }

    #[inline]
    pub fn id(&self) -> ObjectId {
        self.id
    }

    pub fn set_new_unique_id(&mut self) {
        self.id = generate_new_object_id();
        self.config.set_new_unique_id();
    }

    /// `ModelMaterial::apply()`: `std::map::insert` keeps the existing value on a duplicate
    /// key, so an attribute already present is *not* overwritten.
    pub fn apply(&mut self, attributes: &BTreeMap<String, String>) {
        for (k, v) in attributes {
            self.attributes.entry(k.clone()).or_insert_with(|| v.clone());
        }
    }
}

// ---------------------------------------------------------------------------
// ModelVolume
// ---------------------------------------------------------------------------

/// `Slic3r::ModelVolumeType`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(i32)]
pub enum ModelVolumeType {
    Invalid = -1,
    #[default]
    ModelPart = 0,
    NegativeVolume,
    ParameterModifier,
    SupportBlocker,
    SupportEnforcer,
}

impl ModelVolumeType {
    /// `ModelVolume::type_from_string()` (Model.cpp — the BBS names).
    ///
    /// Note there is a *second*, different `type_from_string` in `Format/3mf.cpp` that
    /// reads the PrusaSlicer names; that one is [`type_from_string_prusa`].
    pub fn from_string(s: &str) -> ModelVolumeType {
        match s {
            "normal_part" => ModelVolumeType::ModelPart,
            "negative_part" => ModelVolumeType::NegativeVolume,
            "modifier_part" => ModelVolumeType::ParameterModifier,
            "support_enforcer" => ModelVolumeType::SupportEnforcer,
            "support_blocker" => ModelVolumeType::SupportBlocker,
            // Default value if an invalid type string was received.
            _ => ModelVolumeType::ModelPart,
        }
    }

    /// `ModelVolume::type_to_string()`.
    pub fn as_str(self) -> &'static str {
        match self {
            ModelVolumeType::ModelPart => "normal_part",
            ModelVolumeType::NegativeVolume => "negative_part",
            ModelVolumeType::ParameterModifier => "modifier_part",
            ModelVolumeType::SupportEnforcer => "support_enforcer",
            ModelVolumeType::SupportBlocker => "support_blocker",
            // Upstream asserts and falls back to "normal_part".
            ModelVolumeType::Invalid => "normal_part",
        }
    }
}

/// `Slic3r::type_from_string()` from `Format/3mf.cpp`: the PrusaSlicer spelling of the
/// volume types, including the legacy `"1"` for a parameter modifier.
pub fn type_from_string_prusa(s: &str) -> ModelVolumeType {
    match s {
        // Legacy support.
        "1" => ModelVolumeType::ParameterModifier,
        "ModelPart" => ModelVolumeType::ModelPart,
        "NegativeVolume" => ModelVolumeType::NegativeVolume,
        "ParameterModifier" => ModelVolumeType::ParameterModifier,
        "SupportEnforcer" => ModelVolumeType::SupportEnforcer,
        "SupportBlocker" => ModelVolumeType::SupportBlocker,
        _ => ModelVolumeType::ModelPart,
    }
}

/// `ModelVolume::Source`: where this volume's mesh came from on disk, used by the "reload
/// from disk" command and written into 3MF.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ModelVolumeSource {
    pub input_file: String,
    pub object_idx: i32,
    pub volume_idx: i32,
    pub mesh_offset: Vec3d,
    pub transform: Transformation,
    pub is_converted_from_inches: bool,
    pub is_converted_from_meters: bool,
    pub is_from_builtin_objects: bool,
}

impl ModelVolumeSource {
    pub fn new() -> Self {
        ModelVolumeSource {
            input_file: String::new(),
            object_idx: -1,
            volume_idx: -1,
            mesh_offset: Vec3d::zero(),
            transform: Transformation::new(),
            is_converted_from_inches: false,
            is_converted_from_meters: false,
            is_from_builtin_objects: false,
        }
    }
}

/// `Slic3r::ModelVolume`: an object part or a modifier volume, with its own transformation
/// relative to the owning [`ModelObject`] and its own config overrides.
#[derive(Clone, Debug)]
pub struct ModelVolume {
    id: ObjectId,
    pub name: String,
    pub source: ModelVolumeSource,
    pub config: ModelConfigObject,
    mesh: Arc<TriangleMesh>,
    volume_type: ModelVolumeType,
    material_id: ModelMaterialId,
    transformation: Transformation,
    /// `m_is_splittable`: `-1` unknown, `0` no, `1` yes.
    is_splittable_cache: i32,
    /// `supported_facets`: "List of mesh facets to be supported/unsupported."
    pub supported_facets: FacetsAnnotation,
    /// `seam_facets`: "List of seam enforcers/blockers."
    pub seam_facets: FacetsAnnotation,
    /// `mmu_segmentation_facets`: "List of mesh facets painted for MMU segmentation." Read
    /// from `paint_color`, and unconsumed: the multi-material segmentation path is skipped.
    pub mmu_segmentation_facets: FacetsAnnotation,
    /// `fuzzy_skin_facets`: "List of mesh facets painted for fuzzy skin." Read from
    /// `paint_fuzzy_skin`, and deliberately unconsumed — see `docs/LEDGER.md`.
    pub fuzzy_skin_facets: FacetsAnnotation,
}

impl ModelVolume {
    /// `ModelVolume(ModelObject*, TriangleMesh&&, ModelVolumeType)`.
    ///
    /// Upstream also runs `calculate_convex_hull()` here when the mesh has more than one
    /// facet; the convex hull is not ported (qhull), so that call is dropped.
    pub fn new(mesh: TriangleMesh, volume_type: ModelVolumeType) -> Self {
        Self::new_shared(Arc::new(mesh), volume_type)
    }

    /// `ModelVolume(ModelObject*, const std::shared_ptr<const TriangleMesh>&, ModelVolumeType)`.
    pub fn new_shared(mesh: Arc<TriangleMesh>, volume_type: ModelVolumeType) -> Self {
        ModelVolume {
            id: generate_new_object_id(),
            name: String::new(),
            source: ModelVolumeSource::new(),
            config: ModelConfigObject::new(),
            mesh,
            volume_type,
            material_id: String::new(),
            transformation: Transformation::new(),
            is_splittable_cache: -1,
            supported_facets: FacetsAnnotation::new(),
            seam_facets: FacetsAnnotation::new(),
            mmu_segmentation_facets: FacetsAnnotation::new(),
            fuzzy_skin_facets: FacetsAnnotation::new(),
        }
    }

    #[inline]
    pub fn id(&self) -> ObjectId {
        self.id
    }

    /// `ModelVolume::set_new_unique_id()` (`Model.cpp:2766-2772`).
    pub fn set_new_unique_id(&mut self) {
        self.id = generate_new_object_id();
        self.config.set_new_unique_id();
        self.supported_facets.set_new_unique_id();
        self.seam_facets.set_new_unique_id();
        self.mmu_segmentation_facets.set_new_unique_id();
        self.fuzzy_skin_facets.set_new_unique_id();
    }

    /// `ModelVolume::assign_new_unique_ids_recursive()`.
    pub fn assign_new_unique_ids_recursive(&mut self) {
        self.set_new_unique_id();
    }

    #[inline]
    pub fn mesh(&self) -> &TriangleMesh {
        &self.mesh
    }

    /// `ModelVolume::get_mesh_shared_ptr()`.
    #[inline]
    pub fn mesh_ptr(&self) -> &Arc<TriangleMesh> {
        &self.mesh
    }

    pub fn set_mesh(&mut self, mesh: TriangleMesh) {
        self.mesh = Arc::new(mesh);
        self.is_splittable_cache = -1;
    }

    pub fn set_mesh_shared(&mut self, mesh: Arc<TriangleMesh>) {
        self.mesh = mesh;
        self.is_splittable_cache = -1;
    }

    pub fn reset_mesh(&mut self) {
        self.mesh = Arc::new(TriangleMesh::default());
        self.is_splittable_cache = -1;
    }

    #[inline]
    pub fn volume_type(&self) -> ModelVolumeType {
        self.volume_type
    }

    #[inline]
    pub fn set_type(&mut self, t: ModelVolumeType) {
        self.volume_type = t;
    }

    #[inline]
    pub fn is_model_part(&self) -> bool {
        self.volume_type == ModelVolumeType::ModelPart
    }
    #[inline]
    pub fn is_negative_volume(&self) -> bool {
        self.volume_type == ModelVolumeType::NegativeVolume
    }
    #[inline]
    pub fn is_modifier(&self) -> bool {
        self.volume_type == ModelVolumeType::ParameterModifier
    }
    #[inline]
    pub fn is_support_enforcer(&self) -> bool {
        self.volume_type == ModelVolumeType::SupportEnforcer
    }
    #[inline]
    pub fn is_support_blocker(&self) -> bool {
        self.volume_type == ModelVolumeType::SupportBlocker
    }
    #[inline]
    pub fn is_support_modifier(&self) -> bool {
        self.volume_type == ModelVolumeType::SupportBlocker
            || self.volume_type == ModelVolumeType::SupportEnforcer
    }

    /// `ModelVolume::is_fdm_support_painted()`: `! this->supported_facets.empty()`.
    #[inline]
    pub fn is_fdm_support_painted(&self) -> bool {
        !self.supported_facets.is_empty()
    }
    /// `ModelVolume::is_seam_painted()`.
    #[inline]
    pub fn is_seam_painted(&self) -> bool {
        !self.seam_facets.is_empty()
    }
    /// `ModelVolume::is_mm_painted()`.
    #[inline]
    pub fn is_mm_painted(&self) -> bool {
        !self.mmu_segmentation_facets.is_empty()
    }
    /// `ModelVolume::is_fuzzy_skin_painted()`.
    ///
    /// True for a project that carries `paint_fuzzy_skin`. Nothing consumes it: upstream's
    /// only consumer is `MultiMaterialSegmentation.cpp:2215`, which this port skips, so a
    /// painted-fuzzy-skin project is refused at load rather than silently sliced as if
    /// unpainted — see [`crate::format::bbs_3mf`].
    #[inline]
    pub fn is_fuzzy_skin_painted(&self) -> bool {
        !self.fuzzy_skin_facets.is_empty()
    }

    #[inline]
    pub fn material_id(&self) -> &str {
        &self.material_id
    }

    /// The bare half of `ModelVolume::set_material_id()`; the half that registers the
    /// material with the owning model is [`Model::set_volume_material_id`].
    #[inline]
    pub fn set_material_id_raw(&mut self, material_id: ModelMaterialId) {
        self.material_id = material_id;
    }

    /// `ModelVolume::is_splittable()`: `its_is_splittable` is expensive, so the answer is
    /// cached (upstream caches into a `mutable int`; here it needs `&mut self`).
    pub fn is_splittable(&mut self) -> bool {
        if self.is_splittable_cache == -1 {
            self.is_splittable_cache = i32::from(crate::triangle_mesh::its_is_splittable(&self.mesh.its));
        }
        self.is_splittable_cache == 1
    }

    /// `ModelVolume::get_repaired_errors_count()`.
    pub fn get_repaired_errors_count(&self) -> i32 {
        let stats = &self.mesh.stats().repaired_errors;
        stats.degenerate_facets
            + stats.edges_fixed
            + stats.facets_removed
            + stats.facets_reversed
            + stats.backwards_edges
    }

    // -- transformation ----------------------------------------------------

    #[inline]
    pub fn get_transformation(&self) -> &Transformation {
        &self.transformation
    }
    #[inline]
    pub fn set_transformation(&mut self, transformation: Transformation) {
        self.transformation = transformation;
    }
    #[inline]
    pub fn set_transformation_matrix(&mut self, trafo: Transform3d) {
        self.transformation.set_matrix(trafo);
    }
    #[inline]
    pub fn get_matrix(&self) -> &Transform3d {
        self.transformation.get_matrix()
    }
    #[inline]
    pub fn get_matrix_no_offset(&self) -> Transform3d {
        self.transformation.get_matrix_no_offset()
    }
    #[inline]
    pub fn get_offset(&self) -> Vec3d {
        self.transformation.get_offset()
    }
    #[inline]
    pub fn set_offset(&mut self, offset: Vec3d) {
        self.transformation.set_offset(offset);
    }
    #[inline]
    pub fn get_rotation(&self) -> Vec3d {
        transformation_get_rotation(&self.transformation)
    }
    #[inline]
    pub fn set_rotation(&mut self, rotation: Vec3d) {
        transformation_set_rotation(&mut self.transformation, rotation);
    }
    #[inline]
    pub fn get_scaling_factor(&self) -> Vec3d {
        transformation_get_scaling_factor(&self.transformation)
    }
    #[inline]
    pub fn set_scaling_factor(&mut self, scaling_factor: Vec3d) {
        transformation_set_scaling_factor(&mut self.transformation, scaling_factor);
    }
    #[inline]
    pub fn get_mirror(&self) -> Vec3d {
        transformation_get_mirror(&self.transformation)
    }
    #[inline]
    pub fn set_mirror(&mut self, mirror: Vec3d) {
        transformation_set_mirror(&mut self.transformation, mirror);
    }
    #[inline]
    pub fn is_left_handed(&self) -> bool {
        self.transformation.is_left_handed()
    }

    /// `ModelVolume::translate()`.
    #[inline]
    pub fn translate(&mut self, displacement: Vec3d) {
        self.set_offset(self.get_offset() + displacement);
    }

    /// `ModelVolume::scale()`.
    #[inline]
    pub fn scale(&mut self, scaling_factors: Vec3d) {
        self.set_scaling_factor(self.get_scaling_factor().cwise_product(scaling_factors));
    }

    /// `ModelVolume::rotate(double, Axis)`.
    pub fn rotate_axis(&mut self, angle: f64, axis: Axis) {
        match axis {
            Axis::X | Axis::Y | Axis::Z => self.rotate(angle, unit_axis(axis)),
            _ => {}
        }
    }

    /// `ModelVolume::rotate(double, const Vec3d&)`.
    pub fn rotate(&mut self, angle: f64, axis: Vec3d) {
        let m = axis_angle_rotation(axis, angle);
        self.set_rotation(self.get_rotation() + extract_euler_angles(&m.linear));
    }

    /// `ModelVolume::mirror(Axis)`.
    pub fn mirror(&mut self, axis: Axis) {
        let mut mirror = self.get_mirror();
        match axis {
            Axis::X | Axis::Y | Axis::Z => mirror[axis_index(axis)] *= -1.0,
            _ => return,
        }
        self.set_mirror(mirror);
    }

    /// `ModelVolume::scale_geometry_after_creation(const Vec3f&)`.
    ///
    /// May only be called while this volume's mesh is not shared. The convex hull half of
    /// the upstream body is dropped with the convex hull itself.
    pub fn scale_geometry_after_creation(&mut self, versor: Vec3d) {
        let mut mesh = (*self.mesh).clone();
        mesh.scale_versor(slic3r_admesh::Vertex::from_f64([versor.x, versor.y, versor.z]));
        self.mesh = Arc::new(mesh);
    }

    /// `ModelVolume::center_geometry_after_creation()`.
    ///
    /// Translates the mesh so that the origin of its vertices sits at the centre of its
    /// bounding box, and compensates with the volume transformation. May only be called
    /// just after creation, while the mesh is not shared yet.
    pub fn center_geometry_after_creation(&mut self, update_source_offset: bool) {
        let shift = self.mesh.bounding_box().center();
        // `!shift.isApprox(Vec3d::Zero())`: Eigen compares against zero exactly here,
        // because `isApprox` against a zero vector degenerates to an exact test.
        if shift != Vec3d::zero() {
            let mut mesh = (*self.mesh).clone();
            mesh.translate(-(shift.x as f32), -(shift.y as f32), -(shift.z as f32));
            mesh.set_init_shift(shift);
            self.mesh = Arc::new(mesh);
            self.translate(shift);
        }
        if update_source_offset {
            self.source.mesh_offset = shift;
        }
    }

    /// `ModelVolume::transform_this_mesh(const Transform3d&, bool)`.
    pub fn transform_this_mesh(&mut self, mesh_trafo: &Transform3d, fix_left_handed: bool) {
        let mut mesh = (*self.mesh).clone();
        mesh.transform(mesh_trafo, fix_left_handed);
        self.set_mesh(mesh);
        // Let the rest of the application know that the geometry changed.
        self.set_new_unique_id();
    }

    /// `ModelVolume::transform_this_mesh(const Matrix3d&, bool)`.
    pub fn transform_this_mesh_linear(&mut self, matrix: &Matrix3d, fix_left_handed: bool) {
        let mut mesh = (*self.mesh).clone();
        mesh.transform_linear(matrix, fix_left_handed);
        self.set_mesh(mesh);
        self.set_new_unique_id();
    }

    /// `ModelVolume::convert_from_imperial_units()`.
    pub fn convert_from_imperial_units(&mut self) {
        debug_assert!(!self.source.is_converted_from_meters);
        self.scale_geometry_after_creation(Vec3d::new(25.4, 25.4, 25.4));
        self.set_offset(Vec3d::zero());
        self.source.is_converted_from_inches = true;
    }

    /// `ModelVolume::convert_from_meters()`.
    pub fn convert_from_meters(&mut self) {
        debug_assert!(!self.source.is_converted_from_inches);
        self.scale_geometry_after_creation(Vec3d::new(1000.0, 1000.0, 1000.0));
        self.set_offset(Vec3d::zero());
        self.source.is_converted_from_meters = true;
    }
}

// ---------------------------------------------------------------------------
// ModelInstance
// ---------------------------------------------------------------------------

/// `ModelInstanceEPrintVolumeState`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum ModelInstanceEPrintVolumeState {
    #[default]
    Inside,
    Limited,
    PartlyOutside,
    FullyOutside,
}

/// `Slic3r::ModelInstance`: one placement of a [`ModelObject`] on the bed.
///
/// The assembly-view transformation (`m_assemble_transformation`, `m_offset_to_assembly`,
/// `rotate_assemble`) is not ported: it is the GUI's assembly view.
#[derive(Clone, Debug)]
pub struct ModelInstance {
    id: ObjectId,
    transformation: Transformation,
    /// Position of this instance with respect to the print volume; set by
    /// `Print::validate()` upstream.
    pub print_volume_state: ModelInstanceEPrintVolumeState,
    /// Whether or not this instance is printable.
    pub printable: bool,
    /// BBS `arrange_order` (`Model.hpp:1255`): the print order of this instance among the
    /// plate's instances, 1-based once assigned, `0` while unassigned.
    ///
    /// It is **not** stored in a project file — `bbs_3mf.cpp` never mentions it. It is
    /// runtime state, written by `Print::validate()`'s sequential-print clearance scan
    /// (`Print.cpp:881`) and by `sort_object_instances_by_model_order(print, true)`
    /// (`GCode.cpp:2342-2349`), and read back when `_do_export` orders instances
    /// (`GCode.cpp:2345`, `:2357`, `:2361`).
    pub arrange_order: i32,
    /// BBS `loaded_id`: the `identify_id` the project's `<plate>` recorded for this instance
    /// (`model_settings.config`), or `0`.
    pub loaded_id: usize,
    /// BBS `use_loaded_id_for_label`: when set and `loaded_id > 0`,
    /// [`ModelInstance::get_labeled_id`] reports `loaded_id` instead of the object ID, which
    /// is what `; printing object … id:N` prints.
    pub use_loaded_id_for_label: bool,
}

impl Default for ModelInstance {
    fn default() -> Self {
        Self::new()
    }
}

impl ModelInstance {
    /// `ModelInstance(ModelObject*)`.
    pub fn new() -> Self {
        ModelInstance {
            id: generate_new_object_id(),
            transformation: Transformation::new(),
            print_volume_state: ModelInstanceEPrintVolumeState::Inside,
            printable: true,
            arrange_order: 0,
            loaded_id: 0,
            use_loaded_id_for_label: false,
        }
    }

    /// `ModelInstance::get_labeled_id()` (`Model.hpp:1258-1264`).
    #[inline]
    pub fn get_labeled_id(&self) -> usize {
        if self.use_loaded_id_for_label && self.loaded_id > 0 {
            self.loaded_id
        } else {
            self.id.0 as usize
        }
    }

    /// `ModelInstance(ModelObject*, const ModelInstance&)`: copies the transformation and
    /// the printable flag, assigns a *new* unique ID and resets the print volume state.
    ///
    /// The BBS labels come along: upstream's copy is the compiler's over every non-`ObjectID`
    /// member, so a split-off instance keeps its plate identity, and `arrange_order` is
    /// reassigned before every use anyway.
    pub fn new_from(other: &ModelInstance) -> Self {
        ModelInstance {
            id: generate_new_object_id(),
            transformation: other.transformation,
            print_volume_state: ModelInstanceEPrintVolumeState::Inside,
            printable: other.printable,
            arrange_order: other.arrange_order,
            loaded_id: other.loaded_id,
            use_loaded_id_for_label: other.use_loaded_id_for_label,
        }
    }

    #[inline]
    pub fn id(&self) -> ObjectId {
        self.id
    }

    pub fn set_new_unique_id(&mut self) {
        self.id = generate_new_object_id();
    }

    #[inline]
    pub fn get_transformation(&self) -> &Transformation {
        &self.transformation
    }
    #[inline]
    pub fn set_transformation(&mut self, transformation: Transformation) {
        self.transformation = transformation;
    }
    #[inline]
    pub fn get_matrix(&self) -> &Transform3d {
        self.transformation.get_matrix()
    }
    #[inline]
    pub fn get_matrix_no_offset(&self) -> Transform3d {
        self.transformation.get_matrix_no_offset()
    }
    #[inline]
    pub fn get_offset(&self) -> Vec3d {
        self.transformation.get_offset()
    }
    #[inline]
    pub fn set_offset(&mut self, offset: Vec3d) {
        self.transformation.set_offset(offset);
    }
    #[inline]
    pub fn set_offset_axis(&mut self, axis: Axis, offset: f64) {
        self.transformation.set_offset_axis(axis_index(axis), offset);
    }
    #[inline]
    pub fn get_rotation(&self) -> Vec3d {
        transformation_get_rotation(&self.transformation)
    }
    #[inline]
    pub fn set_rotation(&mut self, rotation: Vec3d) {
        transformation_set_rotation(&mut self.transformation, rotation);
    }
    #[inline]
    pub fn get_scaling_factor(&self) -> Vec3d {
        transformation_get_scaling_factor(&self.transformation)
    }
    #[inline]
    pub fn set_scaling_factor(&mut self, scaling_factor: Vec3d) {
        transformation_set_scaling_factor(&mut self.transformation, scaling_factor);
    }
    #[inline]
    pub fn get_mirror(&self) -> Vec3d {
        transformation_get_mirror(&self.transformation)
    }
    #[inline]
    pub fn set_mirror(&mut self, mirror: Vec3d) {
        transformation_set_mirror(&mut self.transformation, mirror);
    }
    #[inline]
    pub fn is_left_handed(&self) -> bool {
        self.transformation.is_left_handed()
    }

    /// `ModelInstance::transform_mesh()`.
    pub fn transform_mesh(&self, mesh: &mut TriangleMesh, dont_translate: bool) {
        let m = if dont_translate {
            self.get_matrix_no_offset()
        } else {
            *self.get_matrix()
        };
        mesh.transform(&m, false);
    }

    /// `ModelInstance::transform_bounding_box()`: the result is no longer snug.
    pub fn transform_bounding_box(&self, bbox: &BoundingBoxf3, dont_translate: bool) -> BoundingBoxf3 {
        let m = if dont_translate {
            self.get_matrix_no_offset()
        } else {
            *self.get_matrix()
        };
        bbox.transformed(&m)
    }

    /// `ModelInstance::transform_vector()`.
    pub fn transform_vector(&self, v: Vec3d, dont_translate: bool) -> Vec3d {
        if dont_translate {
            self.get_matrix_no_offset().apply(v)
        } else {
            self.get_matrix().apply(v)
        }
    }

    /// `ModelInstance::transform_polygon()`: rotates around the polygon origin by the Z
    /// rotation and scales by the X / Y scaling factors. Upstream flags both steps with a
    /// `CHECK_ME`; they are ported as written.
    pub fn transform_polygon(&self, polygon: &mut crate::polygon::Polygon) {
        use crate::multipoint::MultiPoint;
        polygon.rotate(self.get_rotation().z);
        let s = self.get_scaling_factor();
        polygon.scale_xy(s.x, s.y);
    }
}

// ---------------------------------------------------------------------------
// ModelObject
// ---------------------------------------------------------------------------

/// `Slic3r::ModelObject`: a printable object made of one or more [`ModelVolume`]s and
/// placed on the bed by one or more [`ModelInstance`]s.
#[derive(Clone, Debug)]
pub struct ModelObject {
    id: ObjectId,
    pub name: String,
    /// BBS `module_name`, used for assembly.
    pub module_name: String,
    pub input_file: String,
    /// Instances of this object; each defines a placement on the print bed.
    pub instances: Vec<ModelInstance>,
    /// Printable and modifier volumes.
    pub volumes: Vec<ModelVolume>,
    /// Configuration specific to this object, overriding the global settings.
    pub config: ModelConfigObject,
    /// Variation of a layer thickness for spans of Z coordinates.
    pub layer_config_ranges: LayerConfigRanges,
    /// Profile of increasing Z to a layer height.
    pub layer_height_profile: LayerHeightProfile,
    /// Whether or not this object is printable.
    pub printable: bool,
    /// Total translation applied by [`ModelObject::center_around_origin`].
    pub origin_translation: Vec3d,
}

impl Default for ModelObject {
    fn default() -> Self {
        Self::new()
    }
}

impl ModelObject {
    /// `ModelObject(Model*)`.
    pub fn new() -> Self {
        ModelObject {
            id: generate_new_object_id(),
            name: String::new(),
            module_name: String::new(),
            input_file: String::new(),
            instances: Vec::new(),
            volumes: Vec::new(),
            config: ModelConfigObject::new(),
            layer_config_ranges: LayerConfigRanges::new(),
            layer_height_profile: LayerHeightProfile::new(),
            printable: true,
            origin_translation: Vec3d::zero(),
        }
    }

    #[inline]
    pub fn id(&self) -> ObjectId {
        self.id
    }

    /// `ModelObject::set_new_unique_id()`.
    pub fn set_new_unique_id(&mut self) {
        self.id = generate_new_object_id();
        self.config.set_new_unique_id();
        self.layer_height_profile.set_new_unique_id();
    }

    /// `ModelObject::assign_new_unique_ids_recursive()`.
    pub fn assign_new_unique_ids_recursive(&mut self) {
        self.set_new_unique_id();
        for v in &mut self.volumes {
            v.assign_new_unique_ids_recursive();
        }
        for i in &mut self.instances {
            i.set_new_unique_id();
        }
    }

    /// `ModelObject::new_clone()`: a copy with fresh IDs throughout.
    pub fn new_clone(other: &ModelObject) -> ModelObject {
        let mut out = other.clone();
        out.assign_new_unique_ids_recursive();
        out
    }

    /// `ModelObject::invalidate_bounding_box()`.
    ///
    /// The bounding box caches are not ported (see the module doc comment), so this is a
    /// no-op kept for call-site parity with upstream.
    #[inline]
    pub fn invalidate_bounding_box(&self) {}

    // -- volumes -----------------------------------------------------------

    /// `ModelObject::add_volume(const TriangleMesh&, bool modify_to_center_geometry)`.
    pub fn add_volume(&mut self, mesh: TriangleMesh, modify_to_center_geometry: bool) -> usize {
        self.add_volume_typed(mesh, ModelVolumeType::ModelPart, modify_to_center_geometry)
    }

    /// `ModelObject::add_volume(TriangleMesh&&, ModelVolumeType, bool)`. Returns the index
    /// of the new volume (upstream returns the pointer).
    pub fn add_volume_typed(
        &mut self,
        mesh: TriangleMesh,
        volume_type: ModelVolumeType,
        modify_to_center_geometry: bool,
    ) -> usize {
        let mut v = ModelVolume::new(mesh, volume_type);
        if modify_to_center_geometry {
            v.center_geometry_after_creation(true);
        }
        self.volumes.push(v);
        self.invalidate_bounding_box();
        self.volumes.len() - 1
    }

    /// `ModelObject::add_volume(const ModelVolume&, ModelVolumeType)`: copies the volume
    /// (including its ID and its shared mesh) and optionally overrides its type. The
    /// geometry is *not* re-centred: it already is, since the mesh is shared.
    pub fn add_volume_from(&mut self, other: &ModelVolume, volume_type: ModelVolumeType) -> usize {
        let mut v = other.clone();
        if volume_type != ModelVolumeType::Invalid && v.volume_type() != volume_type {
            v.set_type(volume_type);
        }
        self.volumes.push(v);
        self.volumes.len() - 1
    }

    /// `ModelObject::add_volume(const ModelVolume&, TriangleMesh&&)`: keeps the other
    /// volume's name / source / config / type / transformation but takes a new mesh, and
    /// therefore gets fresh IDs.
    pub fn add_volume_from_with_mesh(&mut self, other: &ModelVolume, mesh: TriangleMesh) -> usize {
        let mut v = other.clone();
        v.set_new_unique_id();
        v.set_mesh(mesh);
        v.center_geometry_after_creation(true);
        self.volumes.push(v);
        self.invalidate_bounding_box();
        self.volumes.len() - 1
    }

    /// `ModelObject::add_volume_with_shared_mesh()`.
    pub fn add_volume_with_shared_mesh(
        &mut self,
        other: &ModelVolume,
        volume_type: ModelVolumeType,
    ) -> usize {
        let mut v = ModelVolume::new_shared(Arc::clone(other.mesh_ptr()), ModelVolumeType::ModelPart);
        if volume_type != ModelVolumeType::Invalid && v.volume_type() != volume_type {
            v.set_type(volume_type);
        }
        self.volumes.push(v);
        self.volumes.len() - 1
    }

    /// `ModelObject::delete_volume()`.
    ///
    /// When exactly one volume is left, its transformation is collapsed into the instances,
    /// because a lone volume is then selected as a full instance and its own transform
    /// would be ignored.
    pub fn delete_volume(&mut self, idx: usize) {
        self.volumes.remove(idx);
        if self.volumes.len() == 1 {
            let v_t = *self.volumes[0].get_matrix();
            for inst in &mut self.instances {
                let m = *inst.get_matrix() * v_t;
                inst.set_transformation(Transformation::from_transform(m));
            }
            self.volumes[0].set_transformation(Transformation::new());
            self.volumes[0].set_new_unique_id();
        }
        self.invalidate_bounding_box();
    }

    /// `ModelObject::clear_volumes()`.
    pub fn clear_volumes(&mut self) {
        self.volumes.clear();
        self.invalidate_bounding_box();
    }

    #[inline]
    pub fn is_multiparts(&self) -> bool {
        self.volumes.len() > 1
    }

    /// `ModelObject::has_custom_layering()`.
    #[inline]
    pub fn has_custom_layering(&self) -> bool {
        !self.layer_config_ranges.is_empty() || !self.layer_height_profile.is_empty()
    }

    /// `ModelObject::is_fdm_support_painted()`.
    pub fn is_fdm_support_painted(&self) -> bool {
        self.volumes.iter().any(ModelVolume::is_fdm_support_painted)
    }
    /// `ModelObject::is_seam_painted()`.
    pub fn is_seam_painted(&self) -> bool {
        self.volumes.iter().any(ModelVolume::is_seam_painted)
    }
    /// `ModelObject::is_mm_painted()`.
    pub fn is_mm_painted(&self) -> bool {
        self.volumes.iter().any(ModelVolume::is_mm_painted)
    }
    /// `ModelObject::is_fuzzy_skin_painted()`.
    pub fn is_fuzzy_skin_painted(&self) -> bool {
        self.volumes.iter().any(ModelVolume::is_fuzzy_skin_painted)
    }

    /// `ModelVolume::extruder_id()`: the volume's own `extruder` override, else the
    /// object's, else `1`. Hoisted here because upstream reaches it through the volume's
    /// parent pointer.
    pub fn volume_extruder_id(&self, volume_idx: usize) -> i32 {
        let volume = &self.volumes[volume_idx];
        let mut opt = volume.config.option("extruder");
        if opt.is_none() || opt.and_then(|o| o.get_int().ok()) == Some(0) {
            opt = self.config.option("extruder");
        }
        match opt {
            None => 1,
            Some(o) => o.get_int().unwrap_or(0),
        }
    }

    // -- instances ---------------------------------------------------------

    /// `ModelObject::add_instance()`. Returns the index of the new instance.
    pub fn add_instance(&mut self) -> usize {
        self.instances.push(ModelInstance::new());
        self.invalidate_bounding_box();
        self.instances.len() - 1
    }

    /// `ModelObject::add_instance(const ModelInstance&)`.
    pub fn add_instance_from(&mut self, other: &ModelInstance) -> usize {
        self.instances.push(ModelInstance::new_from(other));
        self.invalidate_bounding_box();
        self.instances.len() - 1
    }

    /// `ModelObject::add_instance(offset, scaling_factor, rotation, mirror)`.
    ///
    /// Upstream sets the four components through the `Transformation` setters in that
    /// order, each of which re-composes the matrix; the composition is exactly
    /// `Geometry::assemble_transform`, which is what is used here.
    pub fn add_instance_with(
        &mut self,
        offset: Vec3d,
        scaling_factor: Vec3d,
        rotation: Vec3d,
        mirror: Vec3d,
    ) -> usize {
        let idx = self.add_instance();
        let t = assemble_transform(offset, rotation, scaling_factor, mirror);
        self.instances[idx].set_transformation(Transformation::from_transform(t));
        idx
    }

    /// `ModelObject::delete_instance()`.
    pub fn delete_instance(&mut self, idx: usize) {
        self.instances.remove(idx);
        self.invalidate_bounding_box();
    }

    /// `ModelObject::delete_last_instance()`.
    pub fn delete_last_instance(&mut self) {
        self.delete_instance(self.instances.len() - 1);
    }

    /// `ModelObject::clear_instances()`.
    pub fn clear_instances(&mut self) {
        self.instances.clear();
        self.invalidate_bounding_box();
    }

    // -- bounding boxes and meshes ----------------------------------------

    /// `ModelObject::bounding_box_approx()`: the transformed instances' bounding box.
    /// Approximate, because the raw mesh box is transformed rather than the vertices.
    pub fn bounding_box_approx(&self) -> BoundingBoxf3 {
        let raw_bbox = self.raw_mesh_bounding_box();
        let mut out = BoundingBoxf3::new();
        for i in &self.instances {
            out.merge_bbox(&i.transform_bounding_box(&raw_bbox, false));
        }
        out
    }

    /// `ModelObject::bounding_box_exact()`: snug, over all instances.
    pub fn bounding_box_exact(&self) -> BoundingBoxf3 {
        let mut out = BoundingBoxf3::new();
        for i in 0..self.instances.len() {
            out.merge_bbox(&self.instance_bounding_box(i, false));
        }
        out
    }

    /// `ModelObject::min_z()` via `ModelObject::update_min_max_z()`.
    ///
    /// Upstream quirk, *not* reproduced: `min_z()` short-circuits to the cached exact
    /// bounding box when that cache happens to be valid, which merges **all** instances,
    /// and otherwise falls into `update_min_max_z()`, which projects the model-part
    /// vertices through the **first** instance only. The result therefore depends on
    /// whether `bounding_box_exact()` was called earlier. This port always takes the
    /// `update_min_max_z()` path, matching the "All instances share the same min / max Z"
    /// comment at the upstream declaration.
    pub fn min_z(&self) -> f64 {
        self.min_max_z().0
    }

    /// `ModelObject::max_z()`. See [`ModelObject::min_z`].
    pub fn max_z(&self) -> f64 {
        self.min_max_z().1
    }

    /// `ModelObject::update_min_max_z()`.
    fn min_max_z(&self) -> (f64, f64) {
        debug_assert!(!self.instances.is_empty());
        if self.instances.is_empty() {
            return (0.0, 0.0);
        }
        let mat_instance = *self.instances[0].get_matrix();
        let mut global_min_z = f64::MAX;
        let mut global_max_z = -f64::MAX;
        for v in &self.volumes {
            if !v.is_model_part() {
                continue;
            }
            let m = mat_instance * *v.get_matrix();
            let row_z = m.linear.row(2);
            let shift_z = m.translation.z;
            let mut this_min_z = f64::MAX;
            let mut this_max_z = -f64::MAX;
            for p in &v.mesh().its.vertices {
                let z = row_z.dot(Vec3d::new(p.x as f64, p.y as f64, p.z as f64));
                this_min_z = this_min_z.min(z);
                this_max_z = this_max_z.max(z);
            }
            this_min_z += shift_z;
            this_max_z += shift_z;
            global_min_z = global_min_z.min(this_min_z);
            global_max_z = global_max_z.max(this_max_z);
        }
        (global_min_z, global_max_z)
    }

    /// `ModelObject::mesh()`: all transformed instances merged into one mesh.
    pub fn mesh(&self) -> TriangleMesh {
        let mut mesh = TriangleMesh::default();
        let raw_mesh = self.raw_mesh();
        for i in &self.instances {
            let mut m = raw_mesh.clone();
            i.transform_mesh(&mut m, false);
            mesh.merge(&m);
        }
        mesh
    }

    /// `ModelObject::raw_mesh()`: the untransformed sum of the non-modifier volumes.
    pub fn raw_mesh(&self) -> TriangleMesh {
        let mut mesh = TriangleMesh::default();
        for v in &self.volumes {
            if v.is_model_part() {
                let mut vol_mesh = v.mesh().clone();
                vol_mesh.transform(v.get_matrix(), false);
                mesh.merge(&vol_mesh);
            }
        }
        mesh
    }

    /// `ModelObject::raw_indexed_triangle_set()`: the same as [`ModelObject::raw_mesh`] but
    /// producing a lightweight `indexed_triangle_set`.
    pub fn raw_indexed_triangle_set(&self) -> IndexedTriangleSet {
        let mut out = IndexedTriangleSet::default();
        for v in &self.volumes {
            if !v.is_model_part() {
                continue;
            }
            let i = out.vertices.len();
            let j = out.indices.len();
            out.vertices.extend_from_slice(&v.mesh().its.vertices);
            out.indices.extend_from_slice(&v.mesh().its.indices);
            out.properties
                .resize(out.indices.len(), slic3r_admesh::FaceProperty::default());
            let m = v.get_matrix();
            for vertex in out.vertices[i..].iter_mut() {
                let p = m.apply(Vec3d::new(vertex.x as f64, vertex.y as f64, vertex.z as f64));
                *vertex = slic3r_admesh::Vertex::from_f64([p.x, p.y, p.z]);
            }
            if v.is_left_handed() {
                for face in out.indices[j..].iter_mut() {
                    face.swap(0, 1);
                }
            }
        }
        out
    }

    /// `ModelObject::raw_mesh_bounding_box()`: snug over the untransformed non-modifier
    /// volumes.
    pub fn raw_mesh_bounding_box(&self) -> BoundingBoxf3 {
        let mut out = BoundingBoxf3::new();
        for v in &self.volumes {
            if v.is_model_part() {
                out.merge_bbox(&v.mesh().transformed_bounding_box(v.get_matrix()));
            }
        }
        out
    }

    /// `ModelObject::full_raw_mesh_bounding_box()`: as above but including modifiers.
    pub fn full_raw_mesh_bounding_box(&self) -> BoundingBoxf3 {
        let mut out = BoundingBoxf3::new();
        for v in &self.volumes {
            out.merge_bbox(&v.mesh().transformed_bounding_box(v.get_matrix()));
        }
        out
    }

    /// `ModelObject::raw_bounding_box()`: a snug box around the transformed non-modifier
    /// volumes with the instance translation removed. Used for the actual slicing.
    pub fn raw_bounding_box(&self) -> Result<BoundingBoxf3, SlicingError> {
        if self.instances.is_empty() {
            return Err(SlicingError::InvalidArgument(
                "Can't call raw_bounding_box() with no instances".to_string(),
            ));
        }
        let inst_matrix = self.instances[0].get_matrix_no_offset();
        let mut out = BoundingBoxf3::new();
        for v in &self.volumes {
            if v.is_model_part() {
                out.merge_bbox(
                    &v.mesh()
                        .transformed_bounding_box(&(inst_matrix * *v.get_matrix())),
                );
            }
        }
        Ok(out)
    }

    /// `ModelObject::instance_bounding_box()`.
    pub fn instance_bounding_box(&self, instance_idx: usize, dont_translate: bool) -> BoundingBoxf3 {
        let instance = &self.instances[instance_idx];
        let inst_matrix = if dont_translate {
            instance.get_matrix_no_offset()
        } else {
            *instance.get_matrix()
        };
        let mut out = BoundingBoxf3::new();
        for v in &self.volumes {
            if v.is_model_part() {
                out.merge_bbox(
                    &v.mesh()
                        .transformed_bounding_box(&(inst_matrix * *v.get_matrix())),
                );
            }
        }
        out
    }

    /// A snug bounding box of the model-part volumes under an arbitrary world transform;
    /// upstream spells this `TriangleMesh::transformed_bounding_box(trafo * v->get_matrix())`
    /// inline at each call site.
    pub fn transformed_bounding_box(&self, trafo: &Transform3d) -> BoundingBoxf3 {
        let mut out = BoundingBoxf3::new();
        for v in &self.volumes {
            if v.is_model_part() {
                out.merge_bbox(&v.mesh().transformed_bounding_box(&(*trafo * *v.get_matrix())));
            }
        }
        out
    }

    // -- transformations ---------------------------------------------------

    /// `ModelObject::center_around_origin()`.
    pub fn center_around_origin(&mut self, include_modifiers: bool) {
        let bb = if include_modifiers {
            self.full_raw_mesh_bounding_box()
        } else {
            self.raw_mesh_bounding_box()
        };
        // Shift is the vector from the centre of the bounding box to the origin.
        let shift = -bb.center();
        self.translate(shift);
        self.origin_translation += shift;
    }

    /// `ModelObject::ensure_on_bed()`.
    pub fn ensure_on_bed(&mut self, allow_negative_z: bool) {
        let mut z_offset = 0.0;
        if allow_negative_z {
            if self.parts_count() == 1 {
                let (min_z, max_z) = self.min_max_z();
                if min_z >= SINKING_Z_THRESHOLD || max_z < 0.0 {
                    z_offset = -min_z;
                }
            } else {
                let max_z = self.max_z();
                if max_z < SINKING_MIN_Z_THRESHOLD {
                    z_offset = SINKING_MIN_Z_THRESHOLD - max_z;
                }
            }
        } else {
            z_offset = -self.min_z();
        }
        if z_offset != 0.0 {
            self.translate_instances(Vec3d::new(0.0, 0.0, z_offset));
        }
    }

    /// `ModelObject::translate_instances()`.
    pub fn translate_instances(&mut self, vector: Vec3d) {
        for i in 0..self.instances.len() {
            self.translate_instance(i, vector);
        }
    }

    /// `ModelObject::translate_instance()`.
    pub fn translate_instance(&mut self, instance_idx: usize, vector: Vec3d) {
        debug_assert!(instance_idx < self.instances.len());
        let i = &mut self.instances[instance_idx];
        i.set_offset(i.get_offset() + vector);
        self.invalidate_bounding_box();
    }

    /// `ModelObject::translate(const Vec3d&)`: translates the *volumes*, not the instances.
    pub fn translate(&mut self, vector: Vec3d) {
        for v in &mut self.volumes {
            v.translate(vector);
        }
    }

    /// `ModelObject::scale(const Vec3d&)`.
    pub fn scale(&mut self, versor: Vec3d) {
        for v in &mut self.volumes {
            v.scale(versor);
        }
        self.invalidate_bounding_box();
    }

    /// `ModelObject::scale(double)`.
    pub fn scale_uniform(&mut self, s: f64) {
        self.scale(Vec3d::new(s, s, s));
    }

    /// `ModelObject::scale_to_fit()`.
    pub fn scale_to_fit(&mut self, size: Vec3d) {
        let orig_size = self.bounding_box_exact().size();
        let factor = (size.x / orig_size.x).min((size.y / orig_size.y).min(size.z / orig_size.z));
        self.scale_uniform(factor);
    }

    /// `ModelObject::rotate(double, Axis)`.
    pub fn rotate_axis(&mut self, angle: f64, axis: Axis) {
        for v in &mut self.volumes {
            v.rotate_axis(angle, axis);
        }
        self.center_around_origin(true);
        self.invalidate_bounding_box();
    }

    /// `ModelObject::rotate(double, const Vec3d&)`.
    ///
    /// The `instances[i]->rotate_assemble(-angle, axis)` loop of the original updates the
    /// assembly-view transform, which is not ported.
    pub fn rotate(&mut self, angle: f64, axis: Vec3d) {
        for v in &mut self.volumes {
            v.rotate(angle, axis);
        }
        self.center_around_origin(true);
        self.invalidate_bounding_box();
    }

    /// `ModelObject::mirror(Axis)`.
    pub fn mirror(&mut self, axis: Axis) {
        for v in &mut self.volumes {
            v.mirror(axis);
        }
        self.invalidate_bounding_box();
    }

    /// `ModelObject::scale_mesh_after_creation()`. Only valid while the volume meshes are
    /// not shared.
    pub fn scale_mesh_after_creation(&mut self, scale: f64) {
        for v in &mut self.volumes {
            v.scale_geometry_after_creation(Vec3d::new(scale, scale, scale));
            let offset = v.get_offset();
            v.set_offset(Vec3d::new(scale, scale, scale).cwise_product(offset));
        }
        self.invalidate_bounding_box();
    }

    // -- statistics --------------------------------------------------------

    /// `ModelObject::materials_count()`.
    pub fn materials_count(&self) -> usize {
        let ids: BTreeSet<&str> = self.volumes.iter().map(ModelVolume::material_id).collect();
        ids.len()
    }

    /// `ModelObject::facets_count()`.
    pub fn facets_count(&self) -> usize {
        self.volumes
            .iter()
            .filter(|v| v.is_model_part())
            .map(|v| v.mesh().facets_count())
            .sum()
    }

    /// `ModelObject::parts_count()`.
    pub fn parts_count(&self) -> usize {
        self.volumes.iter().filter(|v| v.is_model_part()).count()
    }

    /// `ModelObject::has_solid_mesh()`.
    pub fn has_solid_mesh(&self) -> bool {
        self.volumes.iter().any(ModelVolume::is_model_part)
    }

    /// `ModelObject::get_object_stl_stats()`.
    pub fn get_object_stl_stats(&self) -> TriangleMeshStats {
        let mut full_stats = TriangleMeshStats {
            volume: 0.0,
            number_of_parts: 0,
            open_edges: 0,
            ..TriangleMeshStats::default()
        };
        for volume in &self.volumes {
            let stats = volume.mesh().stats();
            full_stats.open_edges += stats.open_edges;
            full_stats.repaired_errors.merge(&stats.repaired_errors);
            if volume.is_model_part() {
                // Note the multiplication order: upstream writes `volume * instance` here,
                // not the `instance * volume` used everywhere else. Only the determinant is
                // taken, so the two agree.
                let trans = if self.instances.is_empty() {
                    *volume.get_matrix()
                } else {
                    *volume.get_matrix() * *self.instances[0].get_matrix()
                };
                full_stats.volume += stats.volume * (trans.linear.determinant().abs() as f32);
                full_stats.number_of_parts += stats.number_of_parts;
            }
        }
        full_stats
    }

    /// `ModelObject::get_repaired_errors_count()`.
    pub fn get_repaired_errors_count(&self, vol_idx: i32) -> i32 {
        if vol_idx >= 0 {
            return self.volumes[vol_idx as usize].get_repaired_errors_count();
        }
        let stats = self.get_object_stl_stats().repaired_errors;
        stats.degenerate_facets
            + stats.edges_fixed
            + stats.facets_removed
            + stats.facets_reversed
            + stats.backwards_edges
    }

    /// `ModelObject::merge()`: flattens all volumes into a single one. A no-op when there
    /// is only one volume, because there would be nothing to merge.
    pub fn merge(&mut self) {
        if self.volumes.len() == 1 {
            return;
        }
        let mut mesh = TriangleMesh::default();
        for volume in &self.volumes {
            if !volume.mesh().is_empty() {
                mesh.merge(volume.mesh());
            }
        }
        self.clear_volumes();
        self.add_volume(mesh, true);
    }

    /// `ModelObject::get_export_filename()`: the input file path with its file name
    /// replaced by the object name, unless the object name is itself a path.
    pub fn get_export_filename(&self) -> String {
        let mut ret = self.input_file.clone();
        if !self.name.is_empty() {
            if ret.is_empty() {
                ret = self.name.clone();
            } else {
                let name_has_parent = Path::new(&self.name)
                    .parent()
                    .map(|p| !p.as_os_str().is_empty())
                    .unwrap_or(false);
                ret = if name_has_parent {
                    self.name.clone()
                } else {
                    Path::new(&ret)
                        .parent()
                        .unwrap_or_else(|| Path::new(""))
                        .join(&self.name)
                        .to_string_lossy()
                        .into_owned()
                };
            }
        }
        ret
    }
}

// ---------------------------------------------------------------------------
// Model
// ---------------------------------------------------------------------------

/// `LoadStrategy` — only the flag the headless reader honours is ported (the rest select
/// BBS backup / restore / gcode behaviour).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LoadStrategy {
    /// `LoadStrategy::AddDefaultInstances`.
    pub add_default_instances: bool,
}

impl LoadStrategy {
    /// The upstream default of `Model::read_from_file()`.
    pub fn add_default_instances() -> Self {
        LoadStrategy {
            add_default_instances: true,
        }
    }
}

/// `Slic3r::Model`: the print bed content.
#[derive(Clone, Debug)]
pub struct Model {
    id: ObjectId,
    /// Materials, referenced by objects through a [`ModelMaterialId`].
    pub materials: BTreeMap<ModelMaterialId, ModelMaterial>,
    /// Objects owned by this model.
    pub objects: Vec<ModelObject>,
    /// BBS `curr_plate_index`: which plate the pipeline is slicing, the key
    /// [`Model::get_curr_plate_custom_gcodes`] looks up.
    pub curr_plate_index: i32,
    /// BBS `plates_custom_gcodes`: the per-layer custom G-code of each plate, keyed by a
    /// **0-based** plate index (`bbs_3mf.cpp` stores `plate_id - 1`), read from
    /// `Metadata/custom_gcode_per_layer.xml`.
    ///
    /// This replaces PrusaSlicer's single `custom_gcode_per_print_z`, whose importer in
    /// `3mf.cpp` has its body commented out upstream. `Model::read_from_archive` runs
    /// `CustomGCode::check_mode_for_custom_gcode_per_print_z` over every entry
    /// (`Model.cpp:365-367`).
    pub plates_custom_gcodes: BTreeMap<i32, CustomGCodeInfo>,
}

impl Default for Model {
    fn default() -> Self {
        Self::new()
    }
}

impl Model {
    pub fn new() -> Self {
        Model {
            id: generate_new_object_id(),
            materials: BTreeMap::new(),
            objects: Vec::new(),
            curr_plate_index: 0,
            plates_custom_gcodes: BTreeMap::new(),
        }
    }

    /// `Model::get_curr_plate_custom_gcodes()` (`Model.hpp:1551-1556`): the current plate's
    /// per-layer custom G-code, or an empty `Info` when that plate has none.
    pub fn get_curr_plate_custom_gcodes(&self) -> CustomGCodeInfo {
        self.plates_custom_gcodes
            .get(&self.curr_plate_index)
            .cloned()
            .unwrap_or_default()
    }

    #[inline]
    pub fn id(&self) -> ObjectId {
        self.id
    }

    /// `Model::assign_new_unique_ids_recursive()`.
    pub fn assign_new_unique_ids_recursive(&mut self) {
        self.id = generate_new_object_id();
        for m in self.materials.values_mut() {
            m.set_new_unique_id();
        }
        for o in &mut self.objects {
            o.assign_new_unique_ids_recursive();
        }
    }

    // -- objects -----------------------------------------------------------

    /// `Model::add_object()`. Returns the index of the new object.
    pub fn add_object(&mut self) -> usize {
        self.objects.push(ModelObject::new());
        self.objects.len() - 1
    }

    /// `Model::add_object(const char *name, const char *path, TriangleMesh&&)`.
    pub fn add_object_with_mesh(&mut self, name: &str, path: &str, mesh: TriangleMesh) -> usize {
        let object_idx = self.objects.len();
        let mut new_object = ModelObject::new();
        new_object.name = name.to_string();
        new_object.input_file = path.to_string();
        let volume_idx = new_object.add_volume(mesh, true);
        new_object.volumes[volume_idx].name = name.to_string();
        new_object.volumes[volume_idx].source.input_file = path.to_string();
        new_object.volumes[volume_idx].source.object_idx = object_idx as i32;
        new_object.volumes[volume_idx].source.volume_idx = volume_idx as i32;
        // BBS: set the default extruder id to 1.
        if !new_object.config.has("extruder") || new_object.config.extruder() == 0 {
            new_object.config.set_key_value("extruder", ConfigOption::Int(1));
        }
        new_object.invalidate_bounding_box();
        self.objects.push(new_object);
        object_idx
    }

    /// `Model::add_object(const ModelObject&)`: a clone with fresh IDs.
    pub fn add_object_from(&mut self, other: &ModelObject) -> usize {
        let mut new_object = ModelObject::new_clone(other);
        // BBS: set the default extruder id to 1.
        if !new_object.config.has("extruder") || new_object.config.extruder() == 0 {
            new_object.config.set_key_value("extruder", ConfigOption::Int(1));
        }
        self.objects.push(new_object);
        self.objects.len() - 1
    }

    /// `Model::delete_object(size_t)`.
    pub fn delete_object(&mut self, idx: usize) {
        self.objects.remove(idx);
    }

    /// `Model::delete_object(ObjectID)`.
    pub fn delete_object_by_id(&mut self, id: ObjectId) -> bool {
        if let Some(idx) = self.objects.iter().position(|o| o.id() == id) {
            self.objects.remove(idx);
            return true;
        }
        false
    }

    /// `Model::clear_objects()`.
    pub fn clear_objects(&mut self) {
        self.objects.clear();
    }

    // -- materials ---------------------------------------------------------

    /// `Model::add_material()`: returns the existing material if there is one.
    pub fn add_material(&mut self, material_id: &str) -> &mut ModelMaterial {
        self.materials.entry(material_id.to_string()).or_default()
    }

    /// `Model::add_material(t_model_material_id, const ModelMaterial&)`: replaces the
    /// attributes and config of an existing material, keeping its ID.
    pub fn add_material_from(&mut self, material_id: &str, other: &ModelMaterial) {
        match self.materials.get_mut(material_id) {
            Some(existing) => {
                existing.attributes = other.attributes.clone();
                existing.config.assign_config(&other.config);
            }
            None => {
                let mut m = ModelMaterial::new();
                m.attributes = other.attributes.clone();
                m.config.assign_config(&other.config);
                self.materials.insert(material_id.to_string(), m);
            }
        }
    }

    /// `Model::get_material()`.
    #[inline]
    pub fn get_material(&self, material_id: &str) -> Option<&ModelMaterial> {
        self.materials.get(material_id)
    }

    /// `Model::delete_material()`.
    pub fn delete_material(&mut self, material_id: &str) {
        self.materials.remove(material_id);
    }

    /// `Model::clear_materials()`.
    pub fn clear_materials(&mut self) {
        self.materials.clear();
    }

    /// `ModelVolume::set_material_id()`: sets the id and makes sure it references an
    /// existing material. Hoisted from `ModelVolume` because it walks up to the model.
    pub fn set_volume_material_id(
        &mut self,
        object_idx: usize,
        volume_idx: usize,
        material_id: ModelMaterialId,
    ) {
        self.objects[object_idx].volumes[volume_idx].set_material_id_raw(material_id.clone());
        if !material_id.is_empty() {
            self.add_material(&material_id);
        }
    }

    /// `ModelVolume::material()`.
    pub fn volume_material(&self, object_idx: usize, volume_idx: usize) -> Option<&ModelMaterial> {
        self.get_material(self.objects[object_idx].volumes[volume_idx].material_id())
    }

    // -- geometry ----------------------------------------------------------

    /// `Model::add_default_instances()`: gives every object without one a default instance.
    pub fn add_default_instances(&mut self) -> bool {
        for o in &mut self.objects {
            if o.instances.is_empty() {
                o.add_instance();
            }
        }
        true
    }

    /// `Model::bounding_box_approx()`.
    pub fn bounding_box_approx(&self) -> BoundingBoxf3 {
        let mut bb = BoundingBoxf3::new();
        for o in &self.objects {
            bb.merge_bbox(&o.bounding_box_approx());
        }
        bb
    }

    /// `Model::bounding_box_exact()`.
    pub fn bounding_box_exact(&self) -> BoundingBoxf3 {
        let mut bb = BoundingBoxf3::new();
        for o in &self.objects {
            bb.merge_bbox(&o.bounding_box_exact());
        }
        bb
    }

    /// `Model::max_z()`: maximum height of all printable objects, floored at zero.
    pub fn max_z(&self) -> f64 {
        let mut z = 0.0f64;
        for o in &self.objects {
            z = z.max(o.max_z());
        }
        z
    }

    /// `Model::center_instances_around_point()`. Returns true when anything moved.
    pub fn center_instances_around_point(&mut self, point: crate::point::Vec2d) -> bool {
        let mut bb = BoundingBoxf3::new();
        for o in &self.objects {
            for i in 0..o.instances.len() {
                bb.merge_bbox(&o.instance_bounding_box(i, false));
            }
        }
        let center = bb.center();
        let shift2 = crate::point::Vec2d::new(point.x - center.x, point.y - center.y);
        if shift2.x.abs() < EPSILON && shift2.y.abs() < EPSILON {
            // No significant shift, don't do anything.
            return false;
        }
        let shift3 = Vec3d::new(shift2.x, shift2.y, 0.0);
        for o in &mut self.objects {
            for i in &mut o.instances {
                i.set_offset(i.get_offset() + shift3);
            }
            o.invalidate_bounding_box();
        }
        true
    }

    /// `Model::translate()`.
    pub fn translate(&mut self, x: f64, y: f64, z: f64) {
        for o in &mut self.objects {
            o.translate(Vec3d::new(x, y, z));
        }
    }

    /// `Model::mesh()`: flattens everything into a single mesh.
    pub fn mesh(&self) -> TriangleMesh {
        let mut mesh = TriangleMesh::default();
        for o in &self.objects {
            mesh.merge(&o.mesh());
        }
        mesh
    }

    /// `Model::adjust_min_z()`: makes sure the min Z of the model is not negative.
    pub fn adjust_min_z(&mut self) {
        if self.objects.is_empty() {
            return;
        }
        if self.bounding_box_exact().min.z < 0.0 {
            for obj in &mut self.objects {
                let obj_min_z = obj.min_z();
                if obj_min_z < 0.0 {
                    obj.translate_instances(Vec3d::new(0.0, 0.0, -obj_min_z));
                }
            }
        }
    }

    /// `Model::looks_like_multipart_object()`: several single-volume objects that do not
    /// share a common min Z were most likely meant to be one multi-part object.
    pub fn looks_like_multipart_object(&self) -> bool {
        if self.objects.len() <= 1 {
            return false;
        }
        let mut zmin = f64::MAX;
        for obj in &self.objects {
            if obj.volumes.len() > 1 || obj.config.keys().len() > 1 {
                return false;
            }
            let zmin_this = obj.min_z();
            if zmin == f64::MAX {
                zmin = zmin_this;
            } else if (zmin - zmin_this).abs() > EPSILON {
                // The objects don't share zmin.
                return true;
            }
        }
        false
    }

    /// `Model::looks_like_imperial_units()`.
    ///
    /// The cut-object branch of the original is dropped along with the cut feature.
    pub fn looks_like_imperial_units(&self) -> bool {
        if self.objects.is_empty() {
            return false;
        }
        self.objects
            .iter()
            .any(|obj| obj.get_object_stl_stats().volume < VOLUME_THRESHOLD_INCHES)
    }

    /// `Model::convert_from_imperial_units()`.
    pub fn convert_from_imperial_units(&mut self, only_small_volumes: bool) {
        const IN_TO_MM: f64 = 25.4;
        for obj in &mut self.objects {
            if !only_small_volumes || obj.get_object_stl_stats().volume < VOLUME_THRESHOLD_INCHES {
                obj.scale_mesh_after_creation(IN_TO_MM);
                for v in &mut obj.volumes {
                    debug_assert!(!v.source.is_converted_from_meters);
                    v.source.is_converted_from_inches = true;
                }
            }
        }
    }

    /// `Model::looks_like_saved_in_meters()`.
    pub fn looks_like_saved_in_meters(&self) -> bool {
        if self.objects.is_empty() {
            return false;
        }
        self.objects
            .iter()
            .any(|obj| obj.get_object_stl_stats().volume < VOLUME_THRESHOLD_METERS)
    }

    /// `Model::convert_from_meters()`.
    pub fn convert_from_meters(&mut self, only_small_volumes: bool) {
        const M_TO_MM: f64 = 1000.0;
        for obj in &mut self.objects {
            if !only_small_volumes || obj.get_object_stl_stats().volume < VOLUME_THRESHOLD_METERS {
                obj.scale_mesh_after_creation(M_TO_MM);
                for v in &mut obj.volumes {
                    debug_assert!(!v.source.is_converted_from_inches);
                    v.source.is_converted_from_meters = true;
                }
            }
        }
    }

    /// `Model::removed_objects_with_zero_volume()`.
    pub fn removed_objects_with_zero_volume(&mut self) -> i32 {
        if self.objects.is_empty() {
            return 0;
        }
        let mut removed = 0;
        for i in (0..self.objects.len()).rev() {
            if self.objects[i].get_object_stl_stats().volume < ZERO_VOLUME {
                self.delete_object(i);
                removed += 1;
            }
        }
        removed
    }

    /// `ModelObject::split()`: splits object `object_idx` into one new object per connected
    /// mesh part (single-volume object) or per volume (multi-volume object), appending them
    /// to this model. Returns the indices of the new objects.
    ///
    /// Hoisted onto `Model` because upstream reaches the model through the object's parent
    /// pointer. The `FaceDetector` exterior-face pass, the text-volume reset, the MMU
    /// segmentation transfer and the assembly-view bookkeeping of the original are not
    /// ported (their inputs are not ported either).
    pub fn split_object(&mut self, object_idx: usize) -> Vec<usize> {
        let mut new_objects = Vec::new();
        let is_multi_volume_object = self.objects[object_idx].volumes.len() > 1;

        // (volume index, meshes split out of it)
        let mut per_volume: Vec<(usize, Vec<TriangleMesh>)> = Vec::new();
        for volume_idx in 0..self.objects[object_idx].volumes.len() {
            let volume = &self.objects[object_idx].volumes[volume_idx];
            if volume.volume_type() != ModelVolumeType::ModelPart {
                continue;
            }
            if !is_multi_volume_object {
                let meshes: Vec<TriangleMesh> = volume
                    .mesh()
                    .split()
                    .into_iter()
                    .filter(|m| m.facets_count() >= 3)
                    .collect();
                per_volume.push((volume_idx, meshes));
            } else if volume.mesh().facets_count() >= 3 {
                per_volume.push((volume_idx, vec![volume.mesh().clone()]));
            }
        }

        for (volume_idx, meshes) in per_volume {
            let mut counter = 1usize;
            let mesh_count = meshes.len();
            for mesh in meshes {
                if mesh.facets_count() < 3 {
                    continue;
                }
                let new_idx = self.add_object();
                let (name, config, volume_config, instances, volume) = {
                    let src = &self.objects[object_idx];
                    let volume = &src.volumes[volume_idx];
                    let name = if mesh_count == 1 {
                        volume.name.clone()
                    } else {
                        let n = format!("{}_{}", src.name, counter);
                        counter += 1;
                        n
                    };
                    (
                        name,
                        src.config.clone(),
                        volume.config.clone(),
                        src.instances.clone(),
                        volume.clone(),
                    )
                };
                {
                    let new_object = &mut self.objects[new_idx];
                    new_object.name = name;
                    new_object.config.assign_config(&config);
                    new_object.config.apply(&volume_config, true);
                    for inst in &instances {
                        new_object.add_instance_from(inst);
                    }
                    let new_vol_idx = new_object.add_volume_from_with_mesh(&volume, mesh);
                    // BBS: clear the volume's config, it was already folded into the object.
                    new_object.volumes[new_vol_idx].config.reset();

                    let vol_offset = new_object.volumes[new_vol_idx].get_offset();
                    for inst in &mut new_object.instances {
                        let shift = inst.get_matrix_no_offset().apply_linear(vol_offset);
                        inst.set_offset(inst.get_offset() + shift);
                    }
                    new_object.volumes[new_vol_idx].set_offset(Vec3d::zero());
                    // Reset the source to disable "reload from disk".
                    new_object.volumes[new_vol_idx].source = ModelVolumeSource::new();
                }
                new_objects.push(new_idx);
            }
        }
        new_objects
    }

    // -- painting predicates ----------------------------------------------

    /// `Model::is_fdm_support_painted()`.
    pub fn is_fdm_support_painted(&self) -> bool {
        self.objects.iter().any(ModelObject::is_fdm_support_painted)
    }
    /// `Model::is_seam_painted()`.
    pub fn is_seam_painted(&self) -> bool {
        self.objects.iter().any(ModelObject::is_seam_painted)
    }
    /// `Model::is_mm_painted()`.
    pub fn is_mm_painted(&self) -> bool {
        self.objects.iter().any(ModelObject::is_mm_painted)
    }
    /// `Model::is_fuzzy_skin_painted()`.
    pub fn is_fuzzy_skin_painted(&self) -> bool {
        self.objects.iter().any(ModelObject::is_fuzzy_skin_painted)
    }

    // -- loading -----------------------------------------------------------

    /// `Model::read_from_file()`, reduced to the formats this crate reads: `.stl`, `.obj`
    /// and `.3mf`.
    ///
    /// `.oltp` (an STL behind a 256 byte custom header), `.amf`, `.svg`, `.step`, `.drc` and
    /// the macOS ModelIO formats are not ported. The `project_presets` / `Semver` /
    /// progress-callback outputs of the original are dropped with the GUI's project
    /// machinery; the plate list is available from [`Model::read_from_archive`].
    ///
    /// Note which importer the `.3mf` branch uses: upstream's `read_from_file` sends **every**
    /// `.3mf` to `load_bbs_3mf` (`Model.cpp:320`), not to `load_3mf`. The
    /// `check_3mf_from_prusa` fork lives in `read_from_archive` alone.
    pub fn read_from_file(
        input_file: impl AsRef<Path>,
        config: Option<&mut DynamicPrintConfig>,
        config_substitutions: Option<&mut ConfigSubstitutionContext>,
        options: LoadStrategy,
    ) -> Result<Model, SlicingError> {
        let path = input_file.as_ref();
        let name = path.to_string_lossy().to_lowercase();
        let mut model = Model::new();

        let mut temp_config = DynamicPrintConfig::new();
        let config = match config {
            Some(c) => c,
            None => &mut temp_config,
        };
        let mut temp_subs =
            ConfigSubstitutionContext::new(crate::config::ForwardCompatibilitySubstitutionRule::EnableSilent);
        let config_substitutions = match config_substitutions {
            Some(c) => c,
            None => &mut temp_subs,
        };

        if name.ends_with(".stl") {
            let loaded = crate::format::stl::load_stl(path, None)?;
            model.add_object_with_mesh(&loaded.object_name, &path.to_string_lossy(), loaded.mesh);
        } else if name.ends_with(".obj") {
            crate::format::obj::load_obj(path, &mut model, None)?;
        } else if name.ends_with(".3mf") {
            let mut plate_data = Vec::new();
            crate::format::bbs_3mf::load_bbs_3mf(
                path,
                config,
                config_substitutions,
                &mut model,
                &mut plate_data,
            )?;
        } else {
            return Err(SlicingError::runtime(
                "Unknown file format. Input file must have .stl, .obj, .amf(.xml) extension.",
            ));
        }

        if model.objects.is_empty() {
            return Err(SlicingError::runtime(
                "The supplied file couldn't be read because it's empty",
            ));
        }

        let input_file_str = path.to_string_lossy().into_owned();
        for o in &mut model.objects {
            o.input_file = input_file_str.clone();
        }

        if options.add_default_instances {
            model.add_default_instances();
        }

        Ok(model)
    }

    /// `Model::read_from_archive()` (`Model.cpp:374-430`): the routing that decides which
    /// 3MF importer a project goes through.
    ///
    /// `PrusaFileParser::check_3mf_from_prusa` is a cheap probe of `3D/3dmodel.model`'s
    /// `Application` metadata; only a file it recognises goes to
    /// [`crate::format::threemf::load_3mf`], and every other `.3mf` — i.e. every OrcaSlicer or
    /// Bambu Studio project — to [`crate::format::bbs_3mf::load_bbs_3mf`]. See
    /// `docs/PROJECT_3MF.md`.
    ///
    /// `.zip.amf` is not ported, so a non-`.3mf` input is an error rather than an AMF load.
    pub fn read_from_archive(
        input_file: impl AsRef<Path>,
        config: &mut DynamicPrintConfig,
        config_substitutions: &mut ConfigSubstitutionContext,
        options: LoadStrategy,
        plate_data: &mut Vec<crate::format::bbs_3mf::PlateData>,
    ) -> Result<(Model, En3mfType), SlicingError> {
        let path = input_file.as_ref();
        let name = path.to_string_lossy().to_lowercase();
        if !name.ends_with(".3mf") {
            return Err(SlicingError::runtime(
                "Unknown file format. Input file must have .3mf or .zip.amf extension.",
            ));
        }

        let mut model = Model::new();
        let out_file_type = if crate::format::bbs_3mf::check_3mf_from_prusa(path) {
            crate::format::threemf::load_3mf(path, config, config_substitutions, &mut model, true)?;
            En3mfType::FromPrusa
        } else {
            let result = crate::format::bbs_3mf::load_bbs_3mf(
                path,
                config,
                config_substitutions,
                &mut model,
                plate_data,
            )?;
            if result.is_bbl_3mf {
                En3mfType::FromBbs
            } else {
                En3mfType::FromOther
            }
        };

        let input_file_str = path.to_string_lossy().into_owned();
        for o in &mut model.objects {
            o.input_file = input_file_str.clone();
        }

        if options.add_default_instances {
            model.add_default_instances();
        }

        // `CustomGCode::check_mode_for_custom_gcode_per_print_z(plate_gcodes.second)` over
        // every plate (`Model.cpp:365-367`).
        for info in model.plates_custom_gcodes.values_mut() {
            crate::gcode::custom_gcode::check_mode_for_custom_gcode_per_print_z(info);
        }

        Ok((model, out_file_type))
    }

    /// `Model::load_from(Model&)`: upstream copies the design / backup metadata across when
    /// a model is replaced in place. None of that metadata is ported, so the port takes the
    /// objects and materials, which is what the remaining state is.
    pub fn load_from(&mut self, model: Model) {
        self.materials = model.materials;
        self.objects = model.objects;
    }
}

// ---------------------------------------------------------------------------
// ExtruderParams / GlobalSpeedMap (Model.hpp) and the auto-brim inputs
// ---------------------------------------------------------------------------

/// `std::max(a, b)` for `double`: `a < b ? b : a`.
///
/// Not `f64::max`, which returns the non-NaN operand. `std::max` propagates a NaN
/// in `a` and drops one in `b`, and the auto-brim estimator's inputs can go
/// non-finite (see [`Model::find_max_speed`]), so the difference is observable.
#[inline]
pub(crate) fn cpp_max(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}

/// `std::min(a, b)` for `double`: `b < a ? b : a`. See [`cpp_max`].
#[inline]
pub(crate) fn cpp_min(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

/// `struct ExtruderParams`: what the auto-brim estimator needs to know about one
/// (1-based) extruder.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ExtruderParams {
    /// `materialName`: the extruder's `filament_type`, e.g. `"PLA"`.
    pub material_name: String,
    /// `bedTemp`.
    pub bed_temp: i32,
    /// `heatEndTemp`.
    pub heat_end_temp: f64,
}

/// `struct GlobalSpeedMap`.
///
/// Upstream is a value-initialized static (`GlobalSpeedMap Model::printSpeedMap{}`),
/// so every field starts at `0`; [`Model::set_print_speed_table`] then writes all
/// of them **except `small_perimeter_speed`**, which upstream never assigns. That
/// zero is load-bearing in [`Model::find_max_speed`] and is preserved here — see
/// the note there.
///
/// `bed_poly` is not ported: its only reader is `Model::getBedPolygon()`, which
/// feeds the per-extruder printable-area trimming that `brim.rs` lists as skipped.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GlobalSpeedMap {
    /// `perimeterSpeed` (`inner_wall_speed`).
    pub perimeter_speed: f64,
    /// `externalPerimeterSpeed` (`outer_wall_speed`).
    pub external_perimeter_speed: f64,
    /// `infillSpeed` (`sparse_infill_speed`).
    pub infill_speed: f64,
    /// `solidInfillSpeed` (`internal_solid_infill_speed`).
    pub solid_infill_speed: f64,
    /// `topSolidInfillSpeed` (`top_surface_speed`).
    pub top_solid_infill_speed: f64,
    /// `supportSpeed` (`support_speed`).
    pub support_speed: f64,
    /// `smallPerimeterSpeed`. Never written by `setPrintSpeedTable`; stays `0`.
    pub small_perimeter_speed: f64,
    /// `maxSpeed`: the largest of the six speeds above.
    pub max_speed: f64,
}

impl Model {
    /// `Model::setPrintSpeedTable(config, print_config)`.
    ///
    /// Upstream keeps the result in the `Model::printSpeedMap` static, filled from
    /// the full `DynamicPrintConfig` right before `Print::process()` (the CLI does
    /// it in `OrcaSlicer.cpp`, the GUI in `Plater.cpp`). A process-wide mutable
    /// static is not portable to safe Rust, so this returns the table and callers
    /// thread it through; the value is identical because the config it reads is
    /// fixed for the duration of a slice.
    ///
    /// `maxSpeed` starts at `0` and each speed only raises it, so a config with
    /// none of the six keys yields `max_speed == 0`.
    ///
    /// Not ported: `bed_poly` and the `bed_exclude_area` subtraction — see
    /// [`GlobalSpeedMap`].
    pub fn set_print_speed_table(config: &dyn ConfigBase) -> GlobalSpeedMap {
        // `config.opt_float(key)` upstream; a key present with a non-float type
        // would be a `nullptr` dereference there, so a bad type is treated as
        // absent here.
        fn opt_float(config: &dyn ConfigBase, key: &str) -> Option<f64> {
            config.option(key).and_then(|o| o.get_float().ok())
        }

        let mut map = GlobalSpeedMap::default();
        if let Some(v) = opt_float(config, "inner_wall_speed") {
            map.perimeter_speed = v;
            if map.perimeter_speed > map.max_speed {
                map.max_speed = map.perimeter_speed;
            }
        }
        if let Some(v) = opt_float(config, "outer_wall_speed") {
            map.external_perimeter_speed = v;
            // Upstream quirk, preserved: this one key uses `std::max` while the
            // other five use an explicit `>` comparison. Same result.
            map.max_speed = cpp_max(map.max_speed, map.external_perimeter_speed);
        }
        if let Some(v) = opt_float(config, "sparse_infill_speed") {
            map.infill_speed = v;
            if map.infill_speed > map.max_speed {
                map.max_speed = map.infill_speed;
            }
        }
        if let Some(v) = opt_float(config, "internal_solid_infill_speed") {
            map.solid_infill_speed = v;
            if map.solid_infill_speed > map.max_speed {
                map.max_speed = map.solid_infill_speed;
            }
        }
        if let Some(v) = opt_float(config, "top_surface_speed") {
            map.top_solid_infill_speed = v;
            if map.top_solid_infill_speed > map.max_speed {
                map.max_speed = map.top_solid_infill_speed;
            }
        }
        if let Some(v) = opt_float(config, "support_speed") {
            map.support_speed = v;
            if map.support_speed > map.max_speed {
                map.max_speed = map.support_speed;
            }
        }
        map
    }

    /// `Model::setExtruderParams(config, extruders_count)`: the `filament_type` and
    /// `nozzle_temperature` of every extruder, keyed by the 1-based extruder id.
    ///
    /// Upstream quirk, preserved: extruder `0` is inserted as a copy of extruder
    /// `1`'s parameters *and* extruder `1` is inserted, so the map has
    /// `extruders_count + 1` entries and index `0` aliases index `1`. That alias is
    /// what makes `getadhesionCoeff` work for a volume whose `extruder_id()` came
    /// back `0`.
    ///
    /// Upstream quirk, preserved: `bedTemp` is always `35`. The `curr_bed_type`
    /// lookup that would set it is `#if 0`-ed out upstream ("Currently bed temp is
    /// not used for brim generation"), so nothing reads a real bed temperature.
    pub fn set_extruder_params(
        config: &dyn ConfigBase,
        extruders_count: usize,
    ) -> BTreeMap<usize, ExtruderParams> {
        let mut map: BTreeMap<usize, ExtruderParams> = BTreeMap::new();
        for i in 0..extruders_count {
            let mut material_name = String::new();
            let bed_temp = 35;
            let mut heat_end_temp = 0.0f64;
            if let Some(opt) = config.option("filament_type") {
                if let Ok(s) = opt.get_string_at(i) {
                    material_name = s.to_string();
                }
            }
            if let Some(opt) = config.option("nozzle_temperature") {
                if let Ok(v) = opt.get_int_at(i) {
                    heat_end_temp = f64::from(v);
                }
            }
            let params = ExtruderParams {
                material_name,
                bed_temp,
                heat_end_temp,
            };
            if i == 0 {
                map.insert(0, params.clone());
            }
            map.insert(i + 1, params);
        }
        map
    }

    /// `Model::findMaxSpeed(object)`: the object's maximum print speed, with its
    /// per-object config overrides applied on top of the global speed table.
    ///
    /// Upstream quirk, preserved: an object with *no* config keys at all returns
    /// `printSpeedMap.maxSpeed` directly and never sees `smallPerimeterSpeed`. An
    /// object with *any* key — even an unrelated one — takes the second path,
    /// where `smallPerimeterSpeed` participates in the maximum. `setPrintSpeedTable`
    /// never assigns `smallPerimeterSpeed`, so it is `0` and cannot raise the
    /// maximum, but it is folded in all the same. See [`GlobalSpeedMap`].
    ///
    /// Upstream quirk, preserved: `inner_wall_speed` also rescales the *external*
    /// perimeter speed by the global ratio, which divides by
    /// `printSpeedMap.perimeterSpeed`. When no `inner_wall_speed` was in the global
    /// config that divisor is `0` and the result is a non-finite value that then
    /// wins every `std::max`. Reproduced exactly rather than guarded.
    ///
    /// Upstream quirk, preserved: the object keys are visited in `keys()` order and
    /// `outer_wall_speed` is handled *after* `inner_wall_speed`, so when both are
    /// set the explicit `outer_wall_speed` wins over the rescaled one only because
    /// `keys()` is sorted alphabetically — `inner_wall_speed` precedes
    /// `outer_wall_speed`.
    pub fn find_max_speed(object: &ModelObject, speed_map: &GlobalSpeedMap) -> f64 {
        let object_keys = object.config.keys();
        let mut obj_max_speed = -1.0f64;
        if object_keys.is_empty() {
            return speed_map.max_speed;
        }
        let mut perimeter_speed_obj = speed_map.perimeter_speed;
        let mut external_perimeter_speed_obj = speed_map.external_perimeter_speed;
        let mut infill_speed_obj = speed_map.infill_speed;
        let mut solid_infill_speed_obj = speed_map.solid_infill_speed;
        let mut top_solid_infill_speed_obj = speed_map.top_solid_infill_speed;
        let mut support_speed_obj = speed_map.support_speed;
        let mut small_perimeter_speed_obj = speed_map.small_perimeter_speed;
        for object_key in &object_keys {
            let opt_float = || object.config.opt_float(object_key);
            match object_key.as_str() {
                "inner_wall_speed" => {
                    perimeter_speed_obj = opt_float();
                    external_perimeter_speed_obj =
                        speed_map.external_perimeter_speed / speed_map.perimeter_speed * perimeter_speed_obj;
                }
                "sparse_infill_speed" => infill_speed_obj = opt_float(),
                "internal_solid_infill_speed" => solid_infill_speed_obj = opt_float(),
                "top_surface_speed" => top_solid_infill_speed_obj = opt_float(),
                "support_speed" => support_speed_obj = opt_float(),
                "outer_wall_speed" => external_perimeter_speed_obj = opt_float(),
                "small_perimeter_speed" => small_perimeter_speed_obj = opt_float(),
                _ => {}
            }
        }
        // `std::max` nest, in upstream's order and association.
        obj_max_speed = cpp_max(
            perimeter_speed_obj,
            cpp_max(
                external_perimeter_speed_obj,
                cpp_max(
                    infill_speed_obj,
                    cpp_max(
                        solid_infill_speed_obj,
                        cpp_max(
                            top_solid_infill_speed_obj,
                            cpp_max(
                                support_speed_obj,
                                cpp_max(small_perimeter_speed_obj, obj_max_speed),
                            ),
                        ),
                    ),
                ),
            ),
        );
        if obj_max_speed <= 0. {
            obj_max_speed = 250.;
        }
        obj_max_speed
    }

    /// `Model::getThermalLength(const ModelVolume*)`: the reference thermal length
    /// of the filament loaded in the volume's extruder.
    ///
    /// Upstream reaches the extruder through `ModelVolume::extruder_id()`, which
    /// needs the volume's parent pointer; here the caller resolves it with
    /// [`ModelObject::volume_extruder_id`] and passes the id.
    pub fn get_thermal_length(extruder_id: i32, extruder_params: &BTreeMap<usize, ExtruderParams>) -> f64 {
        let thermal_length = crate::material_type::DEFAULT_THERMAL_LENGTH;
        if extruder_id < 0 {
            return thermal_length;
        }
        if let Some(params) = extruder_params.get(&(extruder_id as usize)) {
            // `get_thermal_length` writes the default before it looks the name up,
            // and upstream returns the written value only on a hit — on a miss it
            // falls through to the same default.
            let (found_length, found) = crate::material_type::get_thermal_length(&params.material_name);
            if found {
                return found_length;
            }
        }
        thermal_length
    }

    /// `Model::getThermalLength(const std::vector<ModelVolume*>)`: the shortest
    /// thermal length in a group of volumes.
    ///
    /// Upstream quirk, preserved: the running minimum starts at `1250.`, not at the
    /// 200 mm default of a single volume, so an *empty* group reports 1250 mm.
    pub fn get_thermal_length_of_group(
        extruder_ids: &[i32],
        extruder_params: &BTreeMap<usize, ExtruderParams>,
    ) -> f64 {
        let mut thermal_length = 1250.0f64;
        for &extruder_id in extruder_ids {
            thermal_length = cpp_min(
                thermal_length,
                Model::get_thermal_length(extruder_id, extruder_params),
            );
        }
        thermal_length
    }
}

// ---------------------------------------------------------------------------
// Free comparison helpers (Model.cpp)
// ---------------------------------------------------------------------------

/// `model_object_list_equal()`: the same number of objects with the same IDs in the same
/// order.
pub fn model_object_list_equal(model_old: &Model, model_new: &Model) -> bool {
    if model_old.objects.len() != model_new.objects.len() {
        return false;
    }
    model_old
        .objects
        .iter()
        .zip(model_new.objects.iter())
        .all(|(a, b)| a.id() == b.id())
}

/// `model_object_list_extended()`: the new model starts with the old one.
pub fn model_object_list_extended(model_old: &Model, model_new: &Model) -> bool {
    if model_old.objects.len() >= model_new.objects.len() {
        return false;
    }
    model_old
        .objects
        .iter()
        .zip(model_new.objects.iter())
        .all(|(a, b)| a.id() == b.id())
}

/// `model_volume_list_changed(old, new, types)`: whether the volumes of the two objects
/// that match `types` differ in identity, mesh or transformation.
pub fn model_volume_list_changed(
    model_object_old: &ModelObject,
    model_object_new: &ModelObject,
    types: &[ModelVolumeType],
) -> bool {
    let mut i_old = 0usize;
    let mut i_new = 0usize;
    loop {
        while i_old < model_object_old.volumes.len()
            && !types.contains(&model_object_old.volumes[i_old].volume_type())
        {
            i_old += 1;
        }
        while i_new < model_object_new.volumes.len()
            && !types.contains(&model_object_new.volumes[i_new].volume_type())
        {
            i_new += 1;
        }
        if i_old == model_object_old.volumes.len() {
            return i_new != model_object_new.volumes.len();
        }
        if i_new == model_object_new.volumes.len() {
            return true;
        }
        let mv_old = &model_object_old.volumes[i_old];
        let mv_new = &model_object_new.volumes[i_new];
        if mv_old.id() != mv_new.id() {
            return true;
        }
        if !Arc::ptr_eq(mv_old.mesh_ptr(), mv_new.mesh_ptr()) || mv_old.get_matrix() != mv_new.get_matrix() {
            return true;
        }
        i_old += 1;
        i_new += 1;
    }
}

/// `model_has_multi_part_objects()`.
pub fn model_has_multi_part_objects(model: &Model) -> bool {
    model.objects.iter().any(|o| o.volumes.len() > 1)
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::triangle_mesh::{its_make_cube, its_make_sphere};

    fn cube_mesh() -> TriangleMesh {
        TriangleMesh::from_its(its_make_cube(20.0, 20.0, 20.0))
    }

    #[test]
    fn object_ids_are_unique_and_valid() {
        let mut model = Model::new();
        let a = model.add_object();
        let b = model.add_object();
        assert!(model.objects[a].id().valid());
        assert!(model.objects[b].id().valid());
        assert_ne!(model.objects[a].id(), model.objects[b].id());
        assert_ne!(model.objects[a].id(), model.objects[a].config.id());
        assert_ne!(model.objects[a].id(), model.objects[a].layer_height_profile.id());
        assert!(ObjectId(0).invalid());
        assert!(ModelConfigObject::new_invalid().id().invalid());
        assert!(LayerHeightProfile::new_invalid().id().invalid());
    }

    #[test]
    fn add_object_with_mesh_sets_name_path_and_extruder() {
        let mut model = Model::new();
        let idx = model.add_object_with_mesh("cube", "/tmp/cube.stl", cube_mesh());
        let o = &model.objects[idx];
        assert_eq!(o.name, "cube");
        assert_eq!(o.input_file, "/tmp/cube.stl");
        assert_eq!(o.volumes.len(), 1);
        assert_eq!(o.volumes[0].name, "cube");
        assert_eq!(o.volumes[0].source.object_idx, 0);
        assert_eq!(o.volumes[0].source.volume_idx, 0);
        assert_eq!(o.config.extruder(), 1);
        // `add_volume` centred the geometry, so the mesh sits around the origin and the
        // volume offset carries the shift.
        let bb = o.volumes[0].mesh().bounding_box();
        assert!(bb.center().norm() < 1e-6);
        assert!((o.volumes[0].get_offset().z - 10.0).abs() < 1e-6);
    }

    #[test]
    fn add_default_instances_and_ensure_on_bed() {
        let mut model = Model::new();
        model.add_object_with_mesh("cube", "cube.stl", cube_mesh());
        assert!(model.objects[0].instances.is_empty());
        model.add_default_instances();
        assert_eq!(model.objects[0].instances.len(), 1);

        // `its_make_cube` spans 0..20, and `add_volume` compensated the centring with the
        // volume offset, so the object already sits on the bed.
        assert!(model.objects[0].min_z().abs() < 1e-9);
        // Sink it and check `ensure_on_bed` lifts it back.
        model.objects[0].translate_instances(Vec3d::new(0.0, 0.0, -3.5));
        assert!((model.objects[0].min_z() + 3.5).abs() < 1e-9);
        model.objects[0].ensure_on_bed(false);
        assert!(model.objects[0].min_z().abs() < 1e-9);
        assert!((model.objects[0].max_z() - 20.0).abs() < 1e-9);
    }

    #[test]
    fn bounding_boxes_of_a_translated_instance() {
        let mut model = Model::new();
        model.add_object_with_mesh("cube", "cube.stl", cube_mesh());
        model.add_default_instances();
        model.objects[0].instances[0].set_offset(Vec3d::new(5.0, 7.0, 0.0));

        let bb = model.bounding_box_exact();
        assert!((bb.min.x - 5.0).abs() < 1e-6, "{bb:?}");
        assert!((bb.max.x - 25.0).abs() < 1e-6, "{bb:?}");
        assert!((bb.min.y - 7.0).abs() < 1e-6, "{bb:?}");
        assert!((bb.max.y - 27.0).abs() < 1e-6, "{bb:?}");
        assert!(bb.min.z.abs() < 1e-6, "{bb:?}");
        assert!((bb.max.z - 20.0).abs() < 1e-6, "{bb:?}");

        // The approximate box transforms the raw box rather than the vertices; for an
        // axis-aligned instance the two agree.
        let bb2 = model.bounding_box_approx();
        assert!((bb.min.x - bb2.min.x).abs() < 1e-6);
        assert!((bb.max.z - bb2.max.z).abs() < 1e-6);
        assert!((model.max_z() - 20.0).abs() < 1e-6);
    }

    #[test]
    fn volumes_and_instances_can_be_deleted() {
        let mut model = Model::new();
        let idx = model.add_object_with_mesh("cube", "cube.stl", cube_mesh());
        model.objects[idx].add_volume(cube_mesh(), true);
        assert_eq!(model.objects[idx].volumes.len(), 2);
        assert!(model.objects[idx].is_multiparts());
        model.objects[idx].delete_volume(1);
        assert_eq!(model.objects[idx].volumes.len(), 1);
        // Collapsing the last volume's transform into the instances resets it.
        assert_eq!(model.objects[idx].volumes[0].get_offset(), Vec3d::zero());

        model.add_default_instances();
        model.objects[idx].add_instance();
        assert_eq!(model.objects[idx].instances.len(), 2);
        model.objects[idx].delete_last_instance();
        assert_eq!(model.objects[idx].instances.len(), 1);
        model.objects[idx].clear_instances();
        assert!(model.objects[idx].instances.is_empty());

        let id = model.objects[idx].id();
        assert!(model.delete_object_by_id(id));
        assert!(model.objects.is_empty());
    }

    #[test]
    fn volume_type_strings_round_trip() {
        for t in [
            ModelVolumeType::ModelPart,
            ModelVolumeType::NegativeVolume,
            ModelVolumeType::ParameterModifier,
            ModelVolumeType::SupportEnforcer,
            ModelVolumeType::SupportBlocker,
        ] {
            assert_eq!(ModelVolumeType::from_string(t.as_str()), t);
        }
        // Unknown strings fall back to a model part, as upstream does.
        assert_eq!(
            ModelVolumeType::from_string("nonsense"),
            ModelVolumeType::ModelPart
        );
        // The 3MF spelling is a separate table, including the legacy "1".
        assert_eq!(type_from_string_prusa("1"), ModelVolumeType::ParameterModifier);
        assert_eq!(
            type_from_string_prusa("SupportBlocker"),
            ModelVolumeType::SupportBlocker
        );
    }

    #[test]
    fn modifier_volumes_are_excluded_from_the_raw_mesh() {
        let mut object = ModelObject::new();
        object.add_volume(cube_mesh(), true);
        object.add_volume_typed(cube_mesh(), ModelVolumeType::ParameterModifier, true);
        assert_eq!(object.volumes.len(), 2);
        assert_eq!(object.parts_count(), 1);
        assert_eq!(object.facets_count(), 12);
        assert_eq!(object.raw_mesh().facets_count(), 12);
        assert_eq!(object.raw_indexed_triangle_set().indices.len(), 12);
        assert!(object.has_solid_mesh());
    }

    #[test]
    fn center_around_origin_records_the_shift() {
        let mut object = ModelObject::new();
        // add_volume(.., false) skips the centring, so the mesh keeps its 0..20 extents.
        object.add_volume(cube_mesh(), false);
        let bb = object.raw_mesh_bounding_box();
        assert!(bb.min.z.abs() < 1e-6);
        object.center_around_origin(true);
        let bb = object.raw_mesh_bounding_box();
        assert!((bb.min.z + 10.0).abs() < 1e-6);
        assert!((object.origin_translation.z + 10.0).abs() < 1e-6);
    }

    #[test]
    fn looks_like_multipart_object_needs_differing_min_z() {
        let mut model = Model::new();
        model.add_object_with_mesh("a", "a.stl", cube_mesh());
        model.add_object_with_mesh("b", "b.stl", cube_mesh());
        model.add_default_instances();
        // Both sit on the bed -> one object per file, not one multipart object.
        assert!(!model.looks_like_multipart_object());
        model.objects[1].translate_instances(Vec3d::new(0.0, 0.0, 20.0));
        assert!(model.looks_like_multipart_object());
    }

    #[test]
    fn split_object_yields_one_object_per_part() {
        let mut mesh = TriangleMesh::from_its(its_make_cube(10.0, 10.0, 10.0));
        let mut second = TriangleMesh::from_its(its_make_cube(10.0, 10.0, 10.0));
        second.translate(50.0, 0.0, 0.0);
        mesh.merge(&second);
        assert_eq!(mesh.facets_count(), 24);

        let mut model = Model::new();
        model.add_object_with_mesh("two_cubes", "two.stl", mesh);
        model.add_default_instances();
        let new_objects = model.split_object(0);
        assert_eq!(new_objects.len(), 2);
        for idx in new_objects {
            assert_eq!(model.objects[idx].volumes.len(), 1);
            assert_eq!(model.objects[idx].volumes[0].mesh().facets_count(), 12);
            assert_eq!(model.objects[idx].instances.len(), 1);
            assert_eq!(model.objects[idx].volumes[0].get_offset(), Vec3d::zero());
        }
    }

    #[test]
    fn model_config_object_timestamps_move_only_on_change() {
        let mut cfg = ModelConfigObject::new();
        let t0 = cfg.timestamp();
        cfg.set_key_value("extruder", ConfigOption::Int(2));
        let t1 = cfg.timestamp();
        assert!(t1 > t0);
        assert_eq!(cfg.extruder(), 2);
        assert!(cfg.has("extruder"));
        assert_eq!(cfg.size(), 1);
        assert!(cfg.erase("extruder"));
        assert!(cfg.timestamp() > t1);
        // Erasing a key that is not there does not bump the timestamp.
        let t2 = cfg.timestamp();
        assert!(!cfg.erase("extruder"));
        assert_eq!(cfg.timestamp(), t2);
        assert!(cfg.is_empty());
    }

    #[test]
    fn layer_height_profile_touches_only_on_change() {
        let mut p = LayerHeightProfile::new();
        assert!(p.is_empty());
        let t0 = p.timestamp();
        p.set(vec![0.0, 0.2, 10.0, 0.2]);
        assert!(p.timestamp() > t0);
        let t1 = p.timestamp();
        p.set(vec![0.0, 0.2, 10.0, 0.2]);
        assert_eq!(p.timestamp(), t1);
        assert_eq!(p.get().len(), 4);

        // `assign` copies only when the timestamps differ, and never copies the ID.
        let mut q = LayerHeightProfile::new();
        let q_id = q.id();
        q.assign(&p);
        assert_eq!(q.get(), p.get());
        assert_eq!(q.id(), q_id);
    }

    #[test]
    fn layer_config_ranges_are_ordered_by_the_low_bound() {
        let mut ranges = LayerConfigRanges::new();
        ranges.insert(LayerHeightRangeKey(2.0, 4.0), ModelConfigObject::new());
        ranges.insert(LayerHeightRangeKey(0.0, 2.0), ModelConfigObject::new());
        let keys: Vec<f64> = ranges.keys().map(|k| k.0).collect();
        assert_eq!(keys, vec![0.0, 2.0]);
    }

    /// The polar decomposition behind `Transformation::get_scaling_factor()` and friends.
    #[test]
    fn transformation_decomposition_round_trips() {
        let rotation = Vec3d::new(0.3, -0.7, 1.1);
        let scale = Vec3d::new(2.0, 3.0, 0.5);
        let offset = Vec3d::new(11.0, -4.0, 7.0);
        let t = Transformation::from_transform(assemble_transform(
            offset,
            rotation,
            scale,
            Vec3d::new(1.0, 1.0, 1.0),
        ));
        let s = transformation_get_scaling_factor(&t);
        assert!((s.x - 2.0).abs() < 1e-9, "{s:?}");
        assert!((s.y - 3.0).abs() < 1e-9, "{s:?}");
        assert!((s.z - 0.5).abs() < 1e-9, "{s:?}");
        let r = transformation_get_rotation(&t);
        assert!((r.x - rotation.x).abs() < 1e-9, "{r:?}");
        assert!((r.y - rotation.y).abs() < 1e-9, "{r:?}");
        assert!((r.z - rotation.z).abs() < 1e-9, "{r:?}");
        let m = transformation_get_mirror(&t);
        assert_eq!(m, Vec3d::new(1.0, 1.0, 1.0));
        assert!(!t.is_left_handed());
        assert_eq!(t.get_offset(), offset);
    }

    #[test]
    fn transformation_decomposition_detects_a_mirror() {
        let t = Transformation::from_transform(assemble_transform(
            Vec3d::zero(),
            Vec3d::new(0.0, 0.0, 0.4),
            Vec3d::new(1.0, 2.0, 3.0),
            Vec3d::new(-1.0, 1.0, 1.0),
        ));
        assert!(t.is_left_handed());
        let s = transformation_get_scaling_factor(&t);
        assert!((s.x - 1.0).abs() < 1e-9, "{s:?}");
        assert!((s.y - 2.0).abs() < 1e-9, "{s:?}");
        assert!((s.z - 3.0).abs() < 1e-9, "{s:?}");
    }

    #[test]
    fn volume_scale_and_rotate_go_through_the_decomposition() {
        let mut v = ModelVolume::new(cube_mesh(), ModelVolumeType::ModelPart);
        v.scale(Vec3d::new(2.0, 2.0, 2.0));
        let s = v.get_scaling_factor();
        assert!((s.x - 2.0).abs() < 1e-9 && (s.y - 2.0).abs() < 1e-9 && (s.z - 2.0).abs() < 1e-9);
        v.rotate_axis(std::f64::consts::FRAC_PI_2, Axis::Z);
        let r = v.get_rotation();
        assert!((r.z - std::f64::consts::FRAC_PI_2).abs() < 1e-9, "{r:?}");
        // Scaling survives the rotation.
        let s = v.get_scaling_factor();
        assert!((s.x - 2.0).abs() < 1e-9, "{s:?}");
        v.mirror(Axis::X);
        assert!(v.is_left_handed());
        v.translate(Vec3d::new(1.0, 2.0, 3.0));
        assert_eq!(v.get_offset(), Vec3d::new(1.0, 2.0, 3.0));
    }

    #[test]
    fn object_stl_stats_scale_the_volume_by_the_transform() {
        let mut object = ModelObject::new();
        object.add_volume(cube_mesh(), true);
        object.add_instance();
        let stats = object.get_object_stl_stats();
        assert_eq!(stats.number_of_parts, 1);
        assert!((stats.volume - 8000.0).abs() < 1.0, "{}", stats.volume);
        object.scale_uniform(2.0);
        let stats = object.get_object_stl_stats();
        assert!((stats.volume - 64000.0).abs() < 10.0, "{}", stats.volume);
    }

    #[test]
    fn model_mesh_merges_every_instance() {
        let mut model = Model::new();
        model.add_object_with_mesh(
            "sphere",
            "s.stl",
            TriangleMesh::from_its(its_make_sphere(5.0, 0.5)),
        );
        model.add_default_instances();
        let single = model.mesh().facets_count();
        model.objects[0].add_instance();
        model.objects[0].instances[1].set_offset(Vec3d::new(30.0, 0.0, 0.0));
        assert_eq!(model.mesh().facets_count(), 2 * single);
    }

    #[test]
    fn materials_are_shared_by_id() {
        let mut model = Model::new();
        let o = model.add_object_with_mesh("cube", "cube.stl", cube_mesh());
        model.set_volume_material_id(o, 0, "PLA".to_string());
        assert!(model.get_material("PLA").is_some());
        assert_eq!(model.objects[o].volumes[0].material_id(), "PLA");
        assert!(model.volume_material(o, 0).is_some());
        assert_eq!(model.objects[o].materials_count(), 1);
        model.delete_material("PLA");
        assert!(model.get_material("PLA").is_none());
    }

    #[test]
    fn object_list_comparisons() {
        let mut a = Model::new();
        a.add_object_with_mesh("x", "x.stl", cube_mesh());
        let mut b = a.clone();
        assert!(model_object_list_equal(&a, &b));
        assert!(!model_object_list_extended(&a, &b));
        b.add_object_with_mesh("y", "y.stl", cube_mesh());
        assert!(!model_object_list_equal(&a, &b));
        assert!(model_object_list_extended(&a, &b));
        assert!(!model_has_multi_part_objects(&b));
        a.objects[0].add_volume(cube_mesh(), true);
        assert!(model_has_multi_part_objects(&a));
        // The clone shares the mesh but has its own IDs, so the volume lists differ.
        assert!(model_volume_list_changed(
            &a.objects[0],
            &b.objects[0],
            &[ModelVolumeType::ModelPart]
        ));
    }

    #[test]
    fn raw_bounding_box_needs_an_instance() {
        let mut object = ModelObject::new();
        object.add_volume(cube_mesh(), true);
        assert!(object.raw_bounding_box().is_err());
        object.add_instance();
        let bb = object.raw_bounding_box().unwrap();
        assert!((bb.size().z - 20.0).abs() < 1e-6);
    }

    #[test]
    fn volume_extruder_id_falls_back_to_the_object_then_to_one() {
        let mut object = ModelObject::new();
        object.add_volume(cube_mesh(), true);
        assert_eq!(object.volume_extruder_id(0), 1);
        object.config.set_key_value("extruder", ConfigOption::Int(3));
        assert_eq!(object.volume_extruder_id(0), 3);
        object.volumes[0]
            .config
            .set_key_value("extruder", ConfigOption::Int(5));
        assert_eq!(object.volume_extruder_id(0), 5);
    }

    /// The `Model` half of `tests/libslic3r/test_stl.cpp`: `load_stl(path, &model)` leaves one
    /// object with one volume whose mesh is 20 mm on a side. Upstream reads fixture files with
    /// umlauts in the path and LF / CRLF / nonstandard ASCII variants from
    /// `tests/data/test_stl`, which is not vendored here; the readers themselves are covered
    /// by `slic3r-admesh`, so this checks the `Model` layer on top.
    #[test]
    fn load_stl_into_a_model_keeps_the_20mm_box() {
        let mut path = std::env::temp_dir();
        path.push("slic3d_engine_model_20mmbox.stl");
        crate::format::stl::store_stl(&path, &cube_mesh(), true).unwrap();

        let model = Model::read_from_file(&path, None, None, LoadStrategy::add_default_instances()).unwrap();
        assert_eq!(model.objects.len(), 1);
        assert_eq!(model.objects[0].volumes.len(), 1);
        let size = model.objects[0].volumes[0].mesh().size();
        assert!((size.x - 20.0).abs() < 1e-4, "{size:?}");
        assert!((size.y - 20.0).abs() < 1e-4, "{size:?}");
        assert!((size.z - 20.0).abs() < 1e-4, "{size:?}");
        assert_eq!(model.objects[0].name, path.file_name().unwrap().to_string_lossy());
        assert_eq!(model.objects[0].instances.len(), 1);
        let _ = std::fs::remove_file(&path);
    }

    /// Every accuracy-validation fixture loads into a one-object, one-volume `Model` whose
    /// raw bounding box matches its mesh, and `add_default_instances()` followed by
    /// `ensure_on_bed(false)` puts min Z at exactly zero — however the instance was sunk or
    /// lifted beforehand.
    #[test]
    fn accuracy_validation_stls_load_and_sit_on_the_bed() {
        let dir =
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures/accuracy_validation");
        let mut entries: Vec<std::path::PathBuf> = std::fs::read_dir(&dir)
            .unwrap_or_else(|e| panic!("{}: {e}", dir.display()))
            .filter_map(|e| e.ok().map(|e| e.path()))
            .filter(|p| p.extension().is_some_and(|e| e.eq_ignore_ascii_case("stl")))
            .collect();
        entries.sort();
        assert!(!entries.is_empty(), "no STL fixtures under {}", dir.display());

        for path in entries {
            let mut model = Model::read_from_file(
                &path,
                None,
                None,
                LoadStrategy {
                    add_default_instances: false,
                },
            )
            .unwrap_or_else(|e| panic!("{}: {e}", path.display()));

            let name = path.file_name().unwrap().to_string_lossy().into_owned();
            assert_eq!(model.objects.len(), 1, "{name}");
            assert_eq!(model.objects[0].volumes.len(), 1, "{name}");
            assert_eq!(model.objects[0].name, name, "{name}");
            assert_eq!(model.objects[0].input_file, path.to_string_lossy(), "{name}");
            assert!(model.objects[0].facets_count() > 0, "{name}");
            assert!(model.objects[0].instances.is_empty(), "{name}");

            // `add_volume` centred the geometry into the volume offset, so the raw mesh box
            // has the same size as the mesh's own box.
            let raw = model.objects[0].raw_mesh_bounding_box();
            let direct = model.objects[0].volumes[0].mesh().bounding_box().size();
            assert!((raw.size().x - direct.x).abs() < 1e-3, "{name}: {raw:?}");
            assert!((raw.size().y - direct.y).abs() < 1e-3, "{name}: {raw:?}");
            assert!((raw.size().z - direct.z).abs() < 1e-3, "{name}: {raw:?}");
            assert!(raw.size().z > 0.0, "{name}");

            assert!(model.add_default_instances());
            assert_eq!(model.objects[0].instances.len(), 1, "{name}");

            // Sink it well below the bed, then let ensure_on_bed lift it back.
            model.objects[0].translate_instances(Vec3d::new(0.0, 0.0, -37.5));
            model.objects[0].ensure_on_bed(false);
            assert!(
                model.objects[0].min_z().abs() < 1e-9,
                "{name}: min_z {}",
                model.objects[0].min_z()
            );
            assert!(
                (model.objects[0].max_z() - raw.size().z).abs() < 1e-3,
                "{name}: max_z {} vs {}",
                model.objects[0].max_z(),
                raw.size().z
            );
            // Lifting it lands back on the bed too.
            model.objects[0].translate_instances(Vec3d::new(0.0, 0.0, 12.25));
            model.objects[0].ensure_on_bed(false);
            assert!(model.objects[0].min_z().abs() < 1e-9, "{name}");
            assert!(model.bounding_box_exact().min.z.abs() < 1e-6, "{name}");
        }
    }
}
