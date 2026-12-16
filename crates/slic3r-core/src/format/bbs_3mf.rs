//! Port of libslic3r/Format/bbs_3mf.{hpp,cpp} (OrcaSlicer v2.3.2): the **read** half of the
//! BBS *project* container, i.e. `_BBS_3MF_Importer` reduced to what turns a `.3mf` written
//! by OrcaSlicer or Bambu Studio into a [`Model`], a [`DynamicPrintConfig`] and a list of
//! [`PlateData`].
//!
//! This is the importer OrcaSlicer actually uses for its own files.
//! `Model::read_from_archive` (`Model.cpp:385-396`) hands a `.3mf` to `load_3mf`
//! ([`crate::format::threemf`]) **only** when `PrusaFileParser::check_3mf_from_prusa` says
//! PrusaSlicer wrote it; everything else goes to `load_bbs_3mf`. See `docs/PROJECT_3MF.md`
//! for the audit that measured what the two containers carry and what this port reads.
//!
//! What is read out of the archive:
//!
//! | archive entry                               | what it carries                           |
//! |---------------------------------------------|-------------------------------------------|
//! | `_rels/.rels`                               | which part file is the root model         |
//! | `3D/_rels/3dmodel.model.rels`               | which part files hold the sub-models      |
//! | `3D/3dmodel.model`                          | objects, `<components p:path=…>`, `<build>` |
//! | `3D/Objects/*.model`                        | one mesh per part file, with the paint attributes on `<triangle>` |
//! | `Metadata/model_settings.config`            | per-object and per-part settings, part subtype, volume matrices, `mesh_stat`, plates, instances |
//! | `Metadata/project_settings.config`          | the whole print config, as JSON            |
//! | `Metadata/custom_gcode_per_layer.xml`       | per-layer custom G-code, per plate        |
//! | `Metadata/layer_heights_profile.txt`        | variable layer height profiles            |
//! | `Metadata/layer_config_ranges.xml`          | per-Z-range config overrides              |
//!
//! Note that **none of these names are the ones `3mf.cpp` uses**, and neither are the paint
//! attributes: `paint_supports` / `paint_seam` / `paint_fuzzy_skin` / `paint_color`
//! (`bbs_3mf.cpp:316-320`), not `slic3rpe:custom_supports` / `slic3rpe:custom_seam`.
//!
//! # Not ported
//!
//! * Writing (`_BBS_3MF_Exporter`, `store_bbs_3mf`) — this module is read-only.
//! * Backup and restore (`m_load_restore`, `m_backup_path`, `m_origin_file`), and with it the
//!   `OBJECT_UUID_SUFFIX` backup-id renumbering in `_handle_end_object`: it only runs when
//!   `m_load_restore` is set, which is the GUI's crash-recovery path.
//! * Progress reporting (`Import3mfProgressFn`), `BBLProject`, the project/design/profile
//!   info (`ModelDesignInfo`, `ModelProfileInfo`, `ModelInfo`), `m_model_id`, the country
//!   code and the encryption hooks.
//! * The embedded project presets (`Metadata/{print_setting_,process_settings_,
//!   filament_settings_,machine_settings_}*`): they feed the GUI's `PresetBundle`, and the
//!   survey in `docs/PROJECT_3MF.md` found no `print_setting_*` in 457 real files at all.
//! * Thumbnails, `Auxiliaries/`, `Metadata/plate_*.gcode`, `Metadata/plate_*.json`,
//!   `Metadata/slice_info.config`'s filament and warning rows, `Metadata/cut_information.xml`,
//!   `Metadata/brim_ear_points.txt`, the embossed-SVG shape files, `<assemble>`, `<text_info>`
//!   and the `slic3rpe:text` / `slic3rpe:shape` configurations — GUI data, or non-FDM
//!   (AGENTS.md rule 5). Each is skipped explicitly at its branch rather than by omission.
//! * `m_shared_meshes` / `MESH_SHARED_KEY` mesh sharing: `add_volume_with_shared_mesh` and
//!   `TriangleMesh::get_init_shift` exist in this port, but the shared-mesh branch is only
//!   reached for files written by the GUI's "copy as shared" and needs the exporter's side to
//!   be meaningful. The key is read and then ignored; see `shared_mesh_ignored`.
//! * `paint_fuzzy_skin` is read into `ModelVolume::fuzzy_skin_facets` and then **refused**,
//!   see [`load_bbs_3mf`]. `paint_supports` *is* acted on, see the same place.
//!
//! # Dependencies
//!
//! `zip` replaces `miniz`'s `mz_zip_reader_*` and `quick-xml` replaces `expat`, as in
//! [`crate::format::threemf`]: the SAX handler pairs become a single `match` on a pull event
//! stream and the `m_curr_*` members become locals. Upstream parses the sub-model part files
//! under `tbb::parallel_for` and merges them into one `std::map`; they are parsed in
//! `m_sub_model_paths` order here and merged into a [`BTreeMap`], which is the same map.

use std::collections::BTreeMap;
use std::path::Path;

use quick_xml::events::Event;
use slic3r_admesh::{FaceProperty, IndexedTriangleSet, Vertex};

use crate::config::{ConfigOption, ConfigSubstitutionContext, ForwardCompatibilitySubstitutionRule};
use crate::format::archive::{is_unsafe_entry_name, Archive};
use crate::gcode::custom_gcode::{
    self, Item as CustomGCodeItem, Mode as CustomGCodeMode, Type as CustomGCodeType,
};
use crate::geometry::Transformation;
use crate::libslic3r::SlicingError;
use crate::model::{LayerConfigRanges, LayerHeightRangeKey, Model, ModelConfigObject, ModelVolumeType};
use crate::point::{Matrix3d, Transform3d, Vec3d};
use crate::print_config::{ConfigBase, DynamicPrintConfig};
use crate::triangle_mesh::{RepairedMeshErrors, TriangleMesh};

// ---------------------------------------------------------------------------
// Constants (bbs_3mf.cpp:150-380)
// ---------------------------------------------------------------------------

/// `VERSION_BBS_3MF`.
pub const VERSION_BBS_3MF: u32 = 1;
/// `VERSION_BBS_3MF_COMPATIBLE`.
pub const VERSION_BBS_3MF_COMPATIBLE: u32 = 2;

/// `BBS_3MF_VERSION`: "compatible with prusa currently".
const BBS_3MF_VERSION: &str = "BambuStudio:3mfVersion";
/// `BBS_3MF_VERSION1`: "definition of the metadata name saved into .model file".
const BBS_3MF_VERSION1: &str = "bamboo_slicer:Version3mf";

const BBL_APPLICATION_TAG: &str = "Application";

const MODEL_FILE: &str = "3D/3dmodel.model";
const RELATIONSHIPS_FILE: &str = "_rels/.rels";
/// The 3MF Production extension's relationship part. Upstream only reads it as
/// `m_start_part_path` + `_rels/`, but `check_3mf_from_prusa` tests for this exact spelling
/// (`3mf.cpp:296`).
const SUB_RELATIONSHIPS_FILE: &str = "3D/_rels/3dmodel.model.rels";
const BBS_PROJECT_CONFIG_FILE: &str = "metadata/project_settings.config";
const BBS_MODEL_CONFIG_FILE: &str = "metadata/model_settings.config";
const BBS_LAYER_HEIGHTS_PROFILE_FILE: &str = "metadata/layer_heights_profile.txt";
const LAYER_CONFIG_RANGES_FILE: &str = "metadata/layer_config_ranges.xml";
const CUSTOM_GCODE_PER_PRINT_Z_FILE: &str = "metadata/custom_gcode_per_layer.xml";

/// The paint attributes. **Not** the `slic3rpe:` names `3mf.cpp` uses.
const CUSTOM_SUPPORTS_ATTR: &[u8] = b"paint_supports";
const CUSTOM_SEAM_ATTR: &[u8] = b"paint_seam";
const CUSTOM_FUZZY_SKIN_ATTR: &[u8] = b"paint_fuzzy_skin";
const MMU_SEGMENTATION_ATTR: &[u8] = b"paint_color";
const FACE_PROPERTY_ATTR: &[u8] = b"face_property";

// `model_settings.config` metadata keys.
const NAME_KEY: &str = "name";
const VOLUME_TYPE_KEY: &str = "volume_type";
const PART_TYPE_KEY: &str = "part_type";
const MATRIX_KEY: &str = "matrix";
const SOURCE_FILE_KEY: &str = "source_file";
const SOURCE_OBJECT_ID_KEY: &str = "source_object_id";
const SOURCE_VOLUME_ID_KEY: &str = "source_volume_id";
const SOURCE_OFFSET_X_KEY: &str = "source_offset_x";
const SOURCE_OFFSET_Y_KEY: &str = "source_offset_y";
const SOURCE_OFFSET_Z_KEY: &str = "source_offset_z";
const SOURCE_IN_INCHES: &str = "source_in_inches";
const SOURCE_IN_METERS: &str = "source_in_meters";
const MESH_SHARED_KEY: &str = "mesh_shared";

/// `MAX_RECURSIONS` of `_create_object_instance`.
const MAX_RECURSIONS: u32 = 10;

/// `BBS_VALID_OBJECT_TYPES` (`bbs_3mf.cpp:428-433`); an empty `type` attribute defaults to
/// `"model"` per the spec.
///
/// **Two** entries, not one: `3mf.cpp`'s list has only `"model"`, and taking that list instead
/// rejects every project with a negative volume, because that is how BambuStudio stores one —
/// `<object id="2" type="other">` in the part file. 5 of 50 real archives sampled from the
/// user's Downloads failed to load until this was fixed. `BBS_INVALID_OBJECT_TYPES`
/// (`"solidsupport"`, `"support"`, `"surface"`) is declared upstream and read by nothing.
const VALID_OBJECT_TYPES: [&str; 2] = ["model", "other"];

// ---------------------------------------------------------------------------
// Attribute helpers (bbs_3mf.cpp:480-620)
// ---------------------------------------------------------------------------
//
// Byte-for-byte the same semantics as `3mf.cpp`'s, which is why upstream has both: the two
// importers do not share a translation unit. Ported here so this module stands alone.

/// `bbs_get_attribute_value_string()`: a missing attribute reads as the empty string.
fn attr_string(e: &quick_xml::events::BytesStart<'_>, key: &[u8]) -> String {
    for a in e.attributes().flatten() {
        if a.key.as_ref() == key {
            return a
                .normalized_value(quick_xml::XmlVersion::Implicit1_0)
                .map(|v| v.into_owned())
                .unwrap_or_default();
        }
    }
    String::new()
}

/// `bbs_get_attribute_value_float()`: a missing or unparsable attribute reads as `0.0`.
fn attr_float(e: &quick_xml::events::BytesStart<'_>, key: &[u8]) -> f32 {
    parse_f64_prefix(&attr_string(e, key)) as f32
}

/// `bbs_get_attribute_value_int()`: `::atoi`, i.e. the longest integer prefix, `0` when there
/// is none.
fn attr_int(e: &quick_xml::events::BytesStart<'_>, key: &[u8]) -> i32 {
    parse_i32_prefix(&attr_string(e, key))
}

/// `bbs_get_attribute_value_bool()`: `::atoi(text)`, but **`true`** when the attribute is
/// absent — so a `<item>` without `printable` is printable.
fn attr_bool(e: &quick_xml::events::BytesStart<'_>, key: &[u8]) -> bool {
    for a in e.attributes().flatten() {
        if a.key.as_ref() == key {
            let s = a
                .normalized_value(quick_xml::XmlVersion::Implicit1_0)
                .unwrap_or_default();
            return parse_i32_prefix(&s) != 0;
        }
    }
    true
}

fn parse_i32_prefix(s: &str) -> i32 {
    let s = s.trim_start();
    let bytes = s.as_bytes();
    let mut end = 0;
    if end < bytes.len() && (bytes[end] == b'-' || bytes[end] == b'+') {
        end += 1;
    }
    let digits_start = end;
    while end < bytes.len() && bytes[end].is_ascii_digit() {
        end += 1;
    }
    if end == digits_start {
        return 0;
    }
    s[..end].parse::<i32>().unwrap_or(0)
}

/// The longest float prefix of `s`, `0.0` when there is none — `::atof` / `fast_float`.
fn parse_f64_prefix(s: &str) -> f64 {
    let s = s.trim_start();
    let bytes = s.as_bytes();
    let mut end = 0;
    if end < bytes.len() && (bytes[end] == b'-' || bytes[end] == b'+') {
        end += 1;
    }
    while end < bytes.len() && bytes[end].is_ascii_digit() {
        end += 1;
    }
    if end < bytes.len() && bytes[end] == b'.' {
        end += 1;
        while end < bytes.len() && bytes[end].is_ascii_digit() {
            end += 1;
        }
    }
    if end < bytes.len() && (bytes[end] == b'e' || bytes[end] == b'E') {
        let mut e = end + 1;
        if e < bytes.len() && (bytes[e] == b'-' || bytes[e] == b'+') {
            e += 1;
        }
        let digits = e;
        while e < bytes.len() && bytes[e].is_ascii_digit() {
            e += 1;
        }
        if e > digits {
            end = e;
        }
    }
    s[..end].parse::<f64>().unwrap_or(0.0)
}

/// `bbs_get_unit_factor()`: millimetres per 3MF unit; anything unknown defaults to
/// millimetres.
fn unit_factor(unit: &str) -> f32 {
    match unit {
        "micron" => 0.001,
        "centimeter" => 10.0,
        "inch" => 25.4,
        "foot" => 304.8,
        "meter" => 1000.0,
        _ => 1.0,
    }
}

/// `bbs_is_valid_object_type()`.
fn is_valid_object_type(t: &str) -> bool {
    t.is_empty() || VALID_OBJECT_TYPES.contains(&t)
}

/// `bbs_get_transform_from_3mf_specs_string()`: the 3MF `transform` attribute, 4x3 in
/// column-major order. Anything that is not exactly 12 whitespace-separated numbers yields
/// the identity.
fn transform_from_3mf_specs_string(mat_str: &str) -> Transform3d {
    if mat_str.is_empty() {
        return Transform3d::identity();
    }
    let elements: Vec<&str> = mat_str.split(' ').filter(|s| !s.is_empty()).collect();
    if elements.len() != 12 {
        return Transform3d::identity();
    }
    let mut linear = Matrix3d::identity();
    let mut translation = Vec3d::zero();
    let mut i = 0;
    for c in 0..4 {
        for r in 0..3 {
            let v = parse_f64_prefix(elements[i]);
            i += 1;
            if c == 3 {
                translation[r] = v;
            } else {
                linear.m[r][c] = v;
            }
        }
    }
    Transform3d { linear, translation }
}

/// `Slic3r::Geometry::transform3d_from_string()` (`Geometry.cpp`): the **16**-element
/// row-major form that `model_settings.config`'s `matrix` metadata uses — a different string
/// from the `transform` attribute above, and the reason both parsers exist.
pub fn transform3d_from_string(transform_str: &str) -> Transform3d {
    let mut linear = Matrix3d::identity();
    let mut translation = Vec3d::zero();
    if transform_str.is_empty() {
        return Transform3d { linear, translation };
    }
    // `boost::split(..., is_any_of(" "), token_compress_on)`.
    let elements: Vec<&str> = transform_str.split(' ').filter(|s| !s.is_empty()).collect();
    if elements.len() != 16 {
        return Transform3d { linear, translation };
    }
    let mut i = 0;
    for r in 0..4 {
        for c in 0..4 {
            let v = parse_f64_prefix(elements[i]);
            i += 1;
            // A `Transform3d` here is an affine transform: rows 0..3 columns 0..3 are the
            // linear part, column 3 the translation, and row 3 is the implied `0 0 0 1`.
            if r < 3 {
                if c < 3 {
                    linear.m[r][c] = v;
                } else {
                    translation[r] = v;
                }
            }
        }
    }
    Transform3d { linear, translation }
}

/// `Eigen::Vec3d::isApprox(other)` with the default precision: a **relative** comparison,
/// `(a - b).norm() <= prec * min(a.norm(), b.norm())`, with
/// `prec = NumTraits<double>::dummy_precision() = 1e-12`.
fn eigen_is_approx(a: Vec3d, b: Vec3d) -> bool {
    const PREC: f64 = 1e-12;
    let norm = |v: Vec3d| (v.x * v.x + v.y * v.y + v.z * v.z).sqrt();
    let d = Vec3d::new(a.x - b.x, a.y - b.y, a.z - b.z);
    norm(d) <= PREC * norm(a).min(norm(b))
}

fn is_approx_identity(t: &Transform3d, eps: f64) -> bool {
    for r in 0..3 {
        for c in 0..3 {
            let want = if r == c { 1.0 } else { 0.0 };
            if (t.linear.m[r][c] - want).abs() > eps {
                return false;
            }
        }
        if t.translation[r].abs() > eps {
            return false;
        }
    }
    true
}

// ---------------------------------------------------------------------------
// Importer state
// ---------------------------------------------------------------------------

/// `_BBS_3MF_Importer::Id`: `(part file path, object id)`. Objects in the root model carry an
/// empty path; objects in a `3D/Objects/*.model` part file carry that part's path, which is
/// exactly the `p:path` a `<component>` in the root model names.
type Id = (String, i32);

/// `_BBS_3MF_Importer::Component`.
#[derive(Clone, Debug)]
struct Component {
    object_id: Id,
    transform: Transform3d,
}

/// `_BBS_3MF_Importer::Geometry`. One `String` per triangle per attribute, as upstream: the
/// strings are almost all empty, and the painted ones are handed straight to
/// `FacetsAnnotation::set_triangle_from_string`.
#[derive(Clone, Debug, Default)]
struct Geometry {
    vertices: Vec<Vertex>,
    triangles: Vec<[i32; 3]>,
    custom_supports: Vec<String>,
    custom_seam: Vec<String>,
    mmu_segmentation: Vec<String>,
    fuzzy_skin: Vec<String>,
    face_properties: Vec<String>,
}

impl Geometry {
    fn is_empty(&self) -> bool {
        self.vertices.is_empty() || self.triangles.is_empty()
    }
}

/// `_BBS_3MF_Importer::CurrentObject`.
#[derive(Clone, Debug, Default)]
struct CurrentObject {
    /// "ID of the object inside the 3MF file, 1 based." `-1` until seen.
    id: i32,
    geometry: Geometry,
    components: Vec<Component>,
    name: String,
    uuid: String,
    /// `pid`: the colour group this object belongs to, `-1` for none.
    pid: i32,
}

/// `_BBS_3MF_Importer::ObjectMetadata::VolumeMetadata`.
#[derive(Clone, Debug)]
struct VolumeMetadata {
    first_triangle_id: u32,
    last_triangle_id: u32,
    subobject_id: i32,
    metadata: Vec<(String, String)>,
    mesh_stats: RepairedMeshErrors,
    part_type: ModelVolumeType,
}

impl VolumeMetadata {
    /// `VolumeMetadata(sub_id, type)`.
    fn from_subobject(sub_id: i32, part_type: ModelVolumeType) -> Self {
        VolumeMetadata {
            first_triangle_id: 0,
            last_triangle_id: 0,
            subobject_id: sub_id,
            metadata: Vec::new(),
            mesh_stats: RepairedMeshErrors::default(),
            part_type,
        }
    }

    /// `VolumeMetadata(first_triangle_id, last_triangle_id, type)`.
    fn from_triangle_range(first: u32, last: u32, part_type: ModelVolumeType) -> Self {
        VolumeMetadata {
            first_triangle_id: first,
            last_triangle_id: last,
            subobject_id: -1,
            metadata: Vec::new(),
            mesh_stats: RepairedMeshErrors::default(),
            part_type,
        }
    }
}

/// `_BBS_3MF_Importer::ObjectMetadata`.
#[derive(Clone, Debug, Default)]
struct ObjectMetadata {
    metadata: Vec<(String, String)>,
    volumes: Vec<VolumeMetadata>,
}

/// `Slic3r::PlateData`, reduced to the fields a headless slicer can act on.
///
/// Upstream's struct also carries the slice results the GUI caches per plate (filament usage,
/// prediction, weight, warnings, thumbnails, the pattern bounding box, skipped objects); none
/// of that is read here.
#[derive(Clone, Debug, Default)]
pub struct PlateData {
    /// `plate_index`, **0-based** in the result (the file stores a 1-based `plater_id`).
    pub plate_index: i32,
    pub plate_name: String,
    pub locked: bool,
    /// `obj_inst_map`: 3MF object id -> (instance index within the object, `identify_id`).
    pub obj_inst_map: BTreeMap<i32, (i32, usize)>,
    pub gcode_file: String,
    pub thumbnail_file: String,
    pub no_light_thumbnail_file: String,
    pub top_file: String,
    pub pick_file: String,
    pub pattern_bbox_file: String,
    /// The per-plate config overrides: `curr_bed_type`, `print_sequence`,
    /// `first_layer_print_sequence`, `other_layers_print_sequence`,
    /// `other_layers_print_sequence_nums`, `spiral_mode`, `filament_map_mode`,
    /// `filament_map`.
    pub config: DynamicPrintConfig,
}

/// `_BBS_3MF_Importer::Instance`: the model instance and the transform still to apply.
#[derive(Clone, Debug)]
struct PendingInstance {
    object_idx: usize,
    instance_idx: usize,
    transform: Transform3d,
}

#[derive(Default)]
struct Importer {
    /// `m_version`.
    version: u32,
    /// `m_is_bbl_3mf`: set by an `Application` metadata of `BambuStudio-` or `OrcaSlicer-`.
    is_bbl_3mf: bool,
    /// `m_unit_factor`.
    unit_factor: f32,
    /// `m_name`: the archive file stem, used to name a lone object of a third-party file.
    name: String,
    /// `m_start_part_path` from `_rels/.rels`.
    start_part_path: String,
    /// `m_sub_model_paths` from `3D/_rels/3dmodel.model.rels`.
    sub_model_paths: Vec<String>,
    /// `m_current_objects`: every object of every part file, keyed by [`Id`].
    current_objects: BTreeMap<Id, CurrentObject>,
    /// `m_objects`: [`Id`] -> 0-based index into `Model::objects`.
    objects: BTreeMap<Id, i32>,
    /// `m_index_paths`: object id -> the part file path it came from.
    index_paths: BTreeMap<i32, String>,
    /// `m_objects_metadata`, keyed by the 3MF object id.
    objects_metadata: BTreeMap<i32, ObjectMetadata>,
    /// `m_group_id_to_color` from `<m:colorgroup>` / `<m:color>`.
    group_id_to_color: BTreeMap<i32, String>,
    /// `m_layer_heights_profiles`, keyed by a **1-based** model object index.
    layer_heights_profiles: BTreeMap<i32, Vec<f64>>,
    /// `m_layer_config_ranges`, keyed by a **1-based** model object index.
    layer_config_ranges: BTreeMap<i32, LayerConfigRanges>,
    /// `m_plater_data`, keyed by the **1-based** `plater_id`.
    plater_data: BTreeMap<i32, PlateData>,
    /// `m_instances`.
    instances: Vec<PendingInstance>,
    /// `m_errors`, reported through `log_errors()` upstream.
    errors: Vec<String>,
    /// Set when a `mesh_shared` key was seen; see the module docs.
    shared_mesh_ignored: bool,
}

impl Importer {
    fn add_error(&mut self, error: impl Into<String>) {
        self.errors.push(error.into());
    }
}

/// What [`load_bbs_3mf`] reports besides the filled `Model` and config.
#[derive(Clone, Debug, Default)]
pub struct LoadBbs3mfResult {
    /// `is_bbl_3mf` out-parameter: OrcaSlicer or Bambu Studio wrote this file.
    pub is_bbl_3mf: bool,
    /// `m_version`, from the `BambuStudio:3mfVersion` metadata.
    pub version: u32,
    /// The errors `log_errors()` would have printed. Recoverable by construction: upstream
    /// logs and carries on for every one of them.
    pub errors: Vec<String>,
}

// ---------------------------------------------------------------------------
// Entry point
// ---------------------------------------------------------------------------

/// `load_bbs_3mf(path, config, config_substitutions, model, plate_data, project_presets,
/// is_bbl_3mf, file_version, proFn, options, project)`.
///
/// # Painted supports
///
/// `paint_supports` is read into [`crate::model::ModelVolume::supported_facets`] and **acted
/// on**: [`crate::print_object::PrintObject::project_and_append_custom_facets`] projects the
/// painted facets onto the layer stack with
/// [`crate::triangle_mesh_slicer::slice_mesh_slabs`], and the support step feeds the result
/// to all three support generators as their enforcer / blocker layers.
///
/// # Painted fuzzy skin
///
/// `paint_fuzzy_skin` is read into [`crate::model::ModelVolume::fuzzy_skin_facets`] and then
/// the load is **refused**. Upstream's only consumer of that annotation is
/// `MultiMaterialSegmentation.cpp:2215`, reached from `PrintObjectSlice.cpp:1200`, i.e. the
/// multi-material painting-segmentation path this port skips under AGENTS.md rule 5. Slicing
/// such a project would silently ignore the painting and produce a part without the fuzzy
/// surface the customer asked for, which for a quoting product is worse than a refusal. The
/// ledger row is `docs/LEDGER.md` -> `MultiMaterialSegmentation`.
pub fn load_bbs_3mf(
    path: impl AsRef<Path>,
    config: &mut DynamicPrintConfig,
    config_substitutions: &mut ConfigSubstitutionContext,
    model: &mut Model,
    plate_data_list: &mut Vec<PlateData>,
) -> Result<LoadBbs3mfResult, SlicingError> {
    let out = read_bbs_3mf(path, config, config_substitutions, model, plate_data_list)?;
    refuse_unsupported_painting(model)?;
    Ok(out)
}

/// The one kind of painting this port reads and then cannot act on. Refusing is deliberate:
/// slicing it as if unpainted produces a part — and a quote — that is wrong in a way the
/// customer cannot see.
fn refuse_unsupported_painting(model: &Model) -> Result<(), SlicingError> {
    // `paint_supports` is no longer refused: `slice_mesh_slabs` and
    // `PrintObject::project_and_append_custom_facets` (`PrintObject.cpp:4301-4347`) are
    // ported and wired into the support step, so an enforcer now adds support and a blocker
    // now removes it.
    //
    // `paint_fuzzy_skin`'s only consumer upstream is `MultiMaterialSegmentation.cpp:2215`,
    // reached from `PrintObjectSlice.cpp:1200` — the multi-material painting-segmentation path
    // this port skips under AGENTS.md rule 5. The user decided it stays unsupported; a
    // refusal is what keeps it from being dropped in silence.
    if model.is_fuzzy_skin_painted() {
        return Err(SlicingError::runtime(
            "This project has painted fuzzy skin, which this engine does not support. Painted fuzzy skin is only consumed by OrcaSlicer's multi-material painting-segmentation path, which is not ported, so slicing the project would silently drop the painting. See docs/PROJECT_3MF.md.",
        ));
    }
    Ok(())
}

/// `load_bbs_3mf` proper, without the refusals, so the tests can inspect what the reader
/// produced for a project the public entry point declines.
fn read_bbs_3mf(
    path: impl AsRef<Path>,
    config: &mut DynamicPrintConfig,
    config_substitutions: &mut ConfigSubstitutionContext,
    model: &mut Model,
    plate_data_list: &mut Vec<PlateData>,
) -> Result<LoadBbs3mfResult, SlicingError> {
    let path = path.as_ref();
    let mut importer = Importer {
        unit_factor: 1.0,
        name: path
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_default(),
        ..Importer::default()
    };

    // The container is opened through [`crate::format::archive`], which caps the entry count
    // and the decompressed size -- upstream bounds neither -- and refuses a traversing or
    // absolute entry name. See that module for the limits and the real-file survey behind
    // them.
    let mut archive = Archive::open(path)?;
    let entry_names: Vec<String> = archive.names().to_vec();

    // -- `_rels/.rels`: which part is the root model --------------------------
    let Some(rels) = find_entry(&entry_names, RELATIONSHIPS_FILE) else {
        return Err(SlicingError::runtime("File _rels/.rels not found from archive"));
    };
    let buffer = archive.read(rels)?;
    extract_relationships(&mut importer, &buffer);
    if importer.start_part_path.is_empty() {
        return Err(SlicingError::runtime("Archive does not name a root model part"));
    }

    // -- `3D/_rels/<root>.rels`: the Production-extension sub-models ----------
    //
    // `m_start_part_path` is absolute (`/3D/3dmodel.model`); upstream splices `_rels/` in
    // before the file name and appends `.rels`.
    {
        let p = &importer.start_part_path;
        let cut = p.rfind('/').map(|i| i + 1).unwrap_or(0);
        let mut sub_rels = String::with_capacity(p.len() + 12);
        sub_rels.push_str(&p[..cut]);
        sub_rels.push_str("_rels/");
        sub_rels.push_str(&p[cut..]);
        sub_rels.push_str(".rels");
        let sub_rels = sub_rels.strip_prefix('/').unwrap_or(&sub_rels).to_string();
        if let Some(i) = find_entry(&entry_names, &sub_rels) {
            let buffer = archive.read(i)?;
            extract_relationships(&mut importer, &buffer);
        }
        // "no submodule files found, use only one 3dmodel.model" otherwise.
    }

    // -- the sub-model part files, then the root model ------------------------
    //
    // Upstream runs the sub-model importers under `tbb::parallel_for` and merges their maps;
    // sequential insertion into a `BTreeMap` gives the same map.
    let sub_paths = importer.sub_model_paths.clone();
    for sub_path in &sub_paths {
        let normalized = sub_path.strip_prefix('/').unwrap_or(sub_path);
        let Some(i) = find_entry(&entry_names, normalized) else {
            importer.add_error(format!("File {sub_path} not found from archive"));
            return Err(SlicingError::runtime(format!(
                "Archive does not contain a valid model for {sub_path}"
            )));
        };
        let buffer = archive.read(i)?;
        extract_model_from_archive(&mut importer, None, sub_path, &buffer)?;
    }

    {
        let root = importer.start_part_path.clone();
        let normalized = root.strip_prefix('/').unwrap_or(&root).to_string();
        let Some(i) = find_entry(&entry_names, &normalized) else {
            return Err(SlicingError::runtime("Archive does not contain a valid model"));
        };
        let buffer = archive.read(i)?;
        // The root model is the only one that creates `ModelObject`s, through `<build>`.
        extract_model_from_archive(&mut importer, Some(model), "", &buffer)?;
    }

    // -- "we then loop again the entries to read other files stored in the archive" --
    for (i, name) in entry_names.iter().enumerate() {
        // Path-traversal guard. Upstream's four shapes, plus absolute paths, now live in
        // [`is_unsafe_entry_name`] so that `format/threemf.rs` gets the same guard.
        if is_unsafe_entry_name(name) {
            continue;
        }
        let lower = name.to_ascii_lowercase();
        if lower == BBS_LAYER_HEIGHTS_PROFILE_FILE {
            let buffer = archive.read(i)?;
            extract_layer_heights_profile_from_archive(&mut importer, &buffer);
        } else if lower == LAYER_CONFIG_RANGES_FILE {
            let buffer = archive.read(i)?;
            extract_layer_config_ranges_from_archive(&mut importer, config_substitutions, &buffer);
        } else if lower == BBS_PROJECT_CONFIG_FILE {
            let buffer = archive.read(i)?;
            extract_project_config_from_archive(&mut importer, config, config_substitutions, &buffer);
        } else if lower == CUSTOM_GCODE_PER_PRINT_Z_FILE {
            let buffer = archive.read(i)?;
            extract_custom_gcode_per_print_z_from_archive(&mut importer, model, &buffer);
        } else if lower == BBS_MODEL_CONFIG_FILE {
            let buffer = archive.read(i)?;
            if let Err(e) = extract_model_config_from_archive(&mut importer, &buffer) {
                // "if (m_is_bbl_3mf) { add_error(...); return false; }"
                if importer.is_bbl_3mf {
                    return Err(e);
                }
            }
        }
        // Every other entry is skipped: see the module docs for which and why.
    }

    // -- third-party files: one object per instance ---------------------------
    if !importer.is_bbl_3mf {
        // "if the 3mf was not produced by OrcaSlicer and there is more than one instance,
        // split the object in as many objects as instances"
        let objects: Vec<(Id, i32)> = importer.objects.iter().map(|(k, v)| (k.clone(), *v)).collect();
        for (id, object_idx) in objects {
            if object_idx >= model.objects.len() as i32 {
                return Err(SlicingError::runtime(format!(
                    "3rd 3mf, invalid object, id: {}",
                    id.1
                )));
            }
            let object_idx = object_idx as usize;
            if model.objects[object_idx].instances.len() <= 1 {
                continue;
            }
            if !importer.current_objects.contains_key(&id) {
                return Err(SlicingError::runtime(format!(
                    "3rd 3mf, can not find object, id {}",
                    id.1
                )));
            }
            let object_id_list = generate_current_object_list(&importer, &id);
            let volumes: Vec<VolumeMetadata> = object_id_list
                .iter()
                .map(|c| VolumeMetadata::from_subobject(c.object_id.1, ModelVolumeType::ModelPart))
                .collect();

            while model.objects[object_idx].instances.len() > 1 {
                let source = model.objects[object_idx].clone();
                let new_idx = model.add_object_from(&source);
                model.objects[new_idx].clear_instances();
                let last = model.objects[object_idx].instances.last().unwrap().clone();
                model.objects[new_idx].add_instance_from(&last);
                model.objects[object_idx].delete_last_instance();
                // `add_object_from` copies the volumes too; `_generate_volumes_new` insists
                // on an empty volume list, as upstream's `ModelObject`copy does not carry
                // them at this point.
                model.objects[new_idx].volumes.clear();
                generate_volumes_new(
                    &mut importer,
                    model,
                    new_idx,
                    &object_id_list,
                    &volumes,
                    config_substitutions,
                )?;
            }
        }
    }

    // -- colour groups become extruder ids ------------------------------------
    let mut color_group_id_to_extruder_id_map: BTreeMap<i32, i32> = BTreeMap::new();
    {
        let mut color_to_extruder_id_map: BTreeMap<String, i32> = BTreeMap::new();
        let mut extruder_id = 0;
        for (group, color) in &importer.group_id_to_color {
            if let Some(existing) = color_to_extruder_id_map.get(color) {
                color_group_id_to_extruder_id_map.insert(*group, *existing);
            } else {
                extruder_id += 1;
                color_to_extruder_id_map.insert(color.clone(), extruder_id);
                color_group_id_to_extruder_id_map.insert(*group, extruder_id);
            }
        }
    }

    // -- "begin to assemble objects" -----------------------------------------
    let objects: Vec<(Id, i32)> = importer.objects.iter().map(|(k, v)| (k.clone(), *v)).collect();
    for (id, object_idx) in objects {
        if object_idx >= model.objects.len() as i32 {
            return Err(SlicingError::runtime(format!("invalid object, id: {}", id.1)));
        }
        let object_idx = object_idx as usize;

        // Both maps are indexed by a 1-based model object index.
        if let Some(profile) = importer.layer_heights_profiles.get(&(object_idx as i32 + 1)) {
            model.objects[object_idx]
                .layer_height_profile
                .set(profile.clone());
        }
        if let Some(ranges) = importer.layer_config_ranges.get(&(object_idx as i32 + 1)) {
            model.objects[object_idx].layer_config_ranges = ranges.clone();
        }

        let object_id_list = generate_current_object_list(&importer, &id);

        let mut volumes: Vec<VolumeMetadata> = Vec::new();
        let obj_metadata = importer.objects_metadata.get(&id.1).cloned();
        if let Some(obj_metadata) = obj_metadata {
            // "config data has been found, this model was saved using slic3r pe"
            for (key, value) in &obj_metadata.metadata {
                if key == "name" {
                    model.objects[object_idx].name = value.clone();
                } else if key == "module" {
                    model.objects[object_idx].module_name = value.clone();
                } else {
                    model.objects[object_idx]
                        .config
                        .set_deserialize(key, value, config_substitutions);
                }
            }
            volumes = obj_metadata.volumes;
        } else {
            // "config data not found, this model was not saved using slic3r pe"
            for c in &object_id_list {
                volumes.push(VolumeMetadata::from_subobject(
                    c.object_id.1,
                    ModelVolumeType::ModelPart,
                ));
            }
            if let Some(current_object) = importer.current_objects.get(&id) {
                let name = current_object.name.clone();
                let pid = current_object.pid;
                model.objects[object_idx].name = if name.is_empty() {
                    format!("Object_{}", object_idx + 1)
                } else {
                    name
                };
                if let Some(extruder) = color_group_id_to_extruder_id_map.get(&pid) {
                    model.objects[object_idx]
                        .config
                        .set_key_value("extruder", ConfigOption::Int(*extruder));
                }
            }
        }

        generate_volumes_new(
            &mut importer,
            model,
            object_idx,
            &object_id_list,
            &volumes,
            config_substitutions,
        )?;
    }

    // -- "If instances contain a single volume, the volume offset should be 0,0,0" --
    for o in &mut model.objects {
        if o.volumes.len() == 1 {
            let vol_matrix = *o.volumes[0].get_transformation().get_matrix();
            let first_inst_matrix = *o.instances[0].get_transformation().get_matrix();
            let world_vol_offset = (first_inst_matrix * vol_matrix).translation;
            let world_inst_offset = first_inst_matrix.translation;
            if !eigen_is_approx(world_vol_offset, world_inst_offset) {
                for inst in o.instances.iter_mut() {
                    let inst_matrix = *inst.get_transformation().get_matrix();
                    inst.set_offset((inst_matrix * vol_matrix).translation);
                }
                o.volumes[0].set_offset(Vec3d::zero());
            }
        }
    }

    // -- the volume source back-reference ------------------------------------
    let input_file = path.to_string_lossy().into_owned();
    for (object_idx, o) in model.objects.iter_mut().enumerate() {
        for (volume_idx, v) in o.volumes.iter_mut().enumerate() {
            if v.source.input_file.is_empty() && v.volume_type() == ModelVolumeType::ModelPart {
                v.source.input_file = input_file.clone();
                if v.source.volume_idx == -1 {
                    v.source.volume_idx = volume_idx as i32;
                }
                if v.source.object_idx == -1 {
                    v.source.object_idx = object_idx as i32;
                }
            }
        }
    }

    // -- the extruder clamp ---------------------------------------------------
    let max_filament_id = match config.option("filament_settings_id") {
        Some(ConfigOption::Strings(v)) => v.len() as i32,
        _ => i32::MAX,
    };
    for mo in &mut model.objects {
        let extruder_id = match mo.config.option("extruder") {
            Some(ConfigOption::Int(v)) => *v,
            _ => 0,
        };
        if extruder_id == 0 || extruder_id > max_filament_id {
            mo.config.set_key_value("extruder", ConfigOption::Int(1));
        }
        if mo.volumes.len() == 1 {
            mo.volumes[0].config.erase("extruder");
        } else {
            for mv in &mut mo.volumes {
                let Some(&ConfigOption::Int(v)) = mv.config.option("extruder") else {
                    continue;
                };
                if v == 0 {
                    mv.config.erase("extruder");
                } else if v > max_filament_id {
                    mv.config.set_key_value("extruder", ConfigOption::Int(1));
                }
            }
        }
    }

    // -- the plates ----------------------------------------------------------
    plate_data_list.clear();
    plate_data_list.resize(importer.plater_data.len(), PlateData::default());
    let plater_data = std::mem::take(&mut importer.plater_data);
    let num_plates = plater_data.len() as i32;
    for (plater_id, mut plate) in plater_data {
        if plater_id > num_plates {
            return Err(SlicingError::runtime("invalid plate index"));
        }
        // `plate_index` in the result is 0-based; the file's `plater_id` is 1-based.
        plate.plate_index -= 1;
        let obj_inst_map = plate.obj_inst_map.clone();
        plate_data_list[(plater_id - 1) as usize] = plate;

        // "update the arrange order": the `identify_id` of each instance becomes its
        // `loaded_id`, which is what the object labels in the G-code report.
        for (obj_id, (inst_index, identify_id)) in obj_inst_map {
            let Some(part_path) = importer.index_paths.get(&obj_id) else {
                // "can not find object from plate's obj_map, skip this object"
                continue;
            };
            let temp_id: Id = (part_path.clone(), obj_id);
            let Some(&obj_index) = importer.objects.get(&temp_id) else {
                continue;
            };
            if obj_index < 0 || obj_index as usize >= model.objects.len() {
                continue;
            }
            let obj = &mut model.objects[obj_index as usize];
            if inst_index < 0 || inst_index as usize >= obj.instances.len() {
                continue;
            }
            obj.instances[inst_index as usize].loaded_id = identify_id;
        }
    }

    Ok(LoadBbs3mfResult {
        is_bbl_3mf: importer.is_bbl_3mf,
        version: importer.version,
        errors: importer.errors,
    })
}

/// `_extract_from_archive`'s lookup: a case-sensitive match on the UTF-8 entry name, with the
/// leading `/` of a relationship target stripped by the caller. Upstream also tries the
/// native encoding and the Zip unicode-path extra field; `zip` decodes names for us.
fn find_entry(entry_names: &[String], want: &str) -> Option<usize> {
    if let Some(i) = entry_names.iter().position(|n| n == want) {
        return Some(i);
    }
    // `_rels/.rels` and friends are matched case-insensitively by `iequals` upstream when the
    // second loop classifies entries; the direct lookups are case-sensitive. Fall back to a
    // case-insensitive match so a file that spells `Metadata` differently still loads.
    let want_lower = want.to_ascii_lowercase();
    entry_names
        .iter()
        .position(|n| n.to_ascii_lowercase() == want_lower)
}

// ---------------------------------------------------------------------------
// _rels/.rels and 3D/_rels/3dmodel.model.rels
// ---------------------------------------------------------------------------

/// `_handle_start_relationship()`.
///
/// Called for both relationship files, in that order, and the "first 3dmodel wins" rule is
/// what makes the root model the root: on the second file `m_start_part_path` is already set,
/// so every target there becomes a sub-model.
fn extract_relationships(importer: &mut Importer, buffer: &[u8]) {
    let text = String::from_utf8_lossy(buffer).into_owned();
    let mut reader = quick_xml::Reader::from_str(&text);
    reader.config_mut().trim_text(true);
    loop {
        match reader.read_event() {
            Ok(Event::Start(ref e)) | Ok(Event::Empty(ref e)) => {
                if e.name().as_ref() != b"Relationship" {
                    continue;
                }
                let path = attr_string(e, b"Target");
                let type_ = attr_string(e, b"Type");
                if type_.starts_with("http://schemas.microsoft.com/3dmanufacturing/")
                    && type_.ends_with("3dmodel")
                {
                    if importer.start_part_path.is_empty() {
                        importer.start_part_path = path;
                    } else {
                        importer.sub_model_paths.push(path);
                    }
                }
                // The thumbnail relationships (`…/thumbnail`, `cover-thumbnail-middle`,
                // `cover-thumbnail-small`) are read upstream and used only by the GUI.
            }
            Ok(Event::Eof) | Err(_) => break,
            _ => {}
        }
    }
}

// ---------------------------------------------------------------------------
// 3D/*.model
// ---------------------------------------------------------------------------

/// `_extract_model_from_archive()` with `_handle_{start,end}_model_xml_element`, and
/// `ObjectImporter::_extract_object_from_archive()` with
/// `_handle_object_{start,end}_*` — upstream's two handler sets, which differ only in which
/// map they fill and in that only the root one honours `<build>`.
///
/// `model` is `Some` for the root part file and `None` for a sub-model, which is upstream's
/// `m_load_model` / `ObjectImporter` split. `sub_model_path` is `""` for the root.
fn extract_model_from_archive(
    importer: &mut Importer,
    mut model: Option<&mut Model>,
    sub_model_path: &str,
    buffer: &[u8],
) -> Result<(), SlicingError> {
    if buffer.is_empty() {
        return Err(SlicingError::runtime("Found invalid data in the model file"));
    }
    let text = String::from_utf8_lossy(buffer).into_owned();
    let mut reader = quick_xml::Reader::from_str(&text);
    reader.config_mut().trim_text(false);

    let mut curr_object: Option<CurrentObject> = None;
    let mut curr_metadata_name = String::new();
    let mut curr_characters = String::new();
    let mut current_color_group = -1i32;
    // Each part file carries its own `unit` attribute; the root's also sets `m_unit_factor`.
    let mut local_unit_factor = 1.0f32;

    loop {
        let event = reader
            .read_event()
            .map_err(|e| SlicingError::runtime(format!("Error while parsing the model file: {e}")))?;
        match event {
            Event::Start(ref e) | Event::Empty(ref e) => {
                let empty = matches!(event, Event::Empty(_));
                match e.name().as_ref() {
                    b"model" => {
                        local_unit_factor = unit_factor(&attr_string(e, b"unit"));
                        if sub_model_path.is_empty() {
                            importer.unit_factor = local_unit_factor;
                        }
                    }
                    b"object" => {
                        // "reset current object data"
                        curr_object = None;
                        let object_type = attr_string(e, b"type");
                        if is_valid_object_type(&object_type) {
                            curr_object = Some(CurrentObject {
                                id: attr_int(e, b"id"),
                                name: attr_string(e, b"name"),
                                uuid: {
                                    let u = attr_string(e, b"p:UUID");
                                    if u.is_empty() {
                                        attr_string(e, b"p:uuid")
                                    } else {
                                        u
                                    }
                                },
                                pid: attr_int(e, b"pid"),
                                ..CurrentObject::default()
                            });
                        }
                        if empty {
                            end_object(importer, &mut curr_object, sub_model_path)?;
                        }
                    }
                    b"m:colorgroup" => current_color_group = attr_int(e, b"id"),
                    b"m:color" => {
                        let color = attr_string(e, b"color");
                        importer.group_id_to_color.insert(current_color_group, color);
                    }
                    b"mesh" => {
                        if let Some(o) = curr_object.as_mut() {
                            o.geometry = Geometry::default();
                        }
                    }
                    b"vertices" => {
                        if let Some(o) = curr_object.as_mut() {
                            o.geometry.vertices.clear();
                        }
                    }
                    b"vertex" => {
                        if let Some(o) = curr_object.as_mut() {
                            o.geometry.vertices.push(Vertex {
                                x: local_unit_factor * attr_float(e, b"x"),
                                y: local_unit_factor * attr_float(e, b"y"),
                                z: local_unit_factor * attr_float(e, b"z"),
                            });
                        }
                    }
                    b"triangles" => {
                        if let Some(o) = curr_object.as_mut() {
                            o.geometry.triangles.clear();
                        }
                    }
                    b"triangle" => {
                        if let Some(o) = curr_object.as_mut() {
                            o.geometry.triangles.push([
                                attr_int(e, b"v1"),
                                attr_int(e, b"v2"),
                                attr_int(e, b"v3"),
                            ]);
                            o.geometry
                                .custom_supports
                                .push(attr_string(e, CUSTOM_SUPPORTS_ATTR));
                            o.geometry.custom_seam.push(attr_string(e, CUSTOM_SEAM_ATTR));
                            o.geometry
                                .mmu_segmentation
                                .push(attr_string(e, MMU_SEGMENTATION_ATTR));
                            o.geometry.fuzzy_skin.push(attr_string(e, CUSTOM_FUZZY_SKIN_ATTR));
                            o.geometry
                                .face_properties
                                .push(attr_string(e, FACE_PROPERTY_ATTR));
                        }
                    }
                    b"components" => {
                        if let Some(o) = curr_object.as_mut() {
                            o.components.clear();
                        }
                    }
                    b"component" => {
                        // `xml_unescape` upstream; `normalized_value` already did it.
                        let p_path = attr_string(e, b"p:path");
                        let object_id = attr_int(e, b"objectid");
                        let transform = transform_from_3mf_specs_string(&attr_string(e, b"transform"));
                        if let Some(o) = curr_object.as_mut() {
                            // Root model: the component's own `p:path`, which is empty for a
                            // same-document reference — 6 of 457 real files do that. A
                            // sub-model: always its own path.
                            let key = if sub_model_path.is_empty() {
                                p_path
                            } else {
                                sub_model_path.to_string()
                            };
                            o.components.push(Component {
                                object_id: (key, object_id),
                                transform,
                            });
                        }
                    }
                    b"item" => {
                        // Only the root model's `<build>` creates instances; a sub-model's own
                        // `<build>` (45 of 390 real part files have one) must not.
                        if let Some(model) = model.as_deref_mut() {
                            let object_id = attr_int(e, b"objectid");
                            let p_path = attr_string(e, b"p:path");
                            let transform = transform_from_3mf_specs_string(&attr_string(e, b"transform"));
                            let printable = attr_bool(e, b"printable");
                            create_object_instance(
                                importer, model, &p_path, object_id, &transform, printable, 1,
                            )?;
                        }
                    }
                    b"metadata" => {
                        curr_characters.clear();
                        let name = attr_string(e, b"name");
                        if !name.is_empty() {
                            curr_metadata_name = name;
                        }
                        if empty {
                            end_metadata(importer, &curr_metadata_name, &curr_characters);
                        }
                    }
                    _ => {}
                }
            }
            Event::Text(ref e) => {
                curr_characters.push_str(
                    &e.xml_content(quick_xml::XmlVersion::Implicit1_0)
                        .unwrap_or_default(),
                );
            }
            Event::End(ref e) => match e.name().as_ref() {
                b"model" => {
                    if sub_model_path.is_empty() {
                        end_model(importer, model.as_deref_mut())?;
                    }
                }
                b"object" => end_object(importer, &mut curr_object, sub_model_path)?,
                b"metadata" => end_metadata(importer, &curr_metadata_name, &curr_characters),
                _ => {}
            },
            Event::Eof => break,
            _ => {}
        }
    }

    Ok(())
}

/// `_handle_end_object()` / `ObjectImporter::_handle_object_end_object()`.
fn end_object(
    importer: &mut Importer,
    curr_object: &mut Option<CurrentObject>,
    sub_model_path: &str,
) -> Result<(), SlicingError> {
    let Some(object) = curr_object.take() else {
        // An `<object>` of an unsupported `type` leaves `m_curr_object` null; upstream then
        // reports "Found invalid object" and fails. An object element never seen at all
        // cannot reach here.
        importer.add_error("Found invalid object");
        return Err(SlicingError::runtime("Found invalid object"));
    };
    if object.id == -1 {
        importer.add_error("Found invalid object");
        return Err(SlicingError::runtime("Found invalid object"));
    }
    let id: Id = (sub_model_path.to_string(), object.id);
    if importer.current_objects.contains_key(&id) {
        importer.add_error("Found object with duplicate id");
        return Err(SlicingError::runtime("Found object with duplicate id"));
    }
    importer.current_objects.insert(id, object);
    Ok(())
}

/// `_handle_end_metadata()`, reduced to the two keys that change how the file is read; the
/// rest feed `ModelInfo` / `ModelDesignInfo` / `ModelProfileInfo`, which are GUI data.
fn end_metadata(importer: &mut Importer, name: &str, characters: &str) {
    if name == BBS_3MF_VERSION || name == BBS_3MF_VERSION1 {
        importer.version = parse_i32_prefix(characters).max(0) as u32;
        // The version gate (`m_version > VERSION_BBS_3MF_COMPATIBLE` -> `version_error`) is
        // commented out upstream, so a newer file still loads.
    } else if name == BBL_APPLICATION_TAG {
        // "SLIC3R_APP_KEY - SoftFever_VERSION". The `Semver` of the generator is parsed
        // upstream and then only used by a version check Orca disabled ("Orca: skip version
        // check"), so only the flag is kept. Note the survey found `Application` absent in
        // 50 of 457 real files, and two incompatible version spellings.
        if characters.starts_with("BambuStudio-") || characters.starts_with("OrcaSlicer-") {
            importer.is_bbl_3mf = true;
        }
    }
    // The painting-version gates (`BBS_FDM_SUPPORTS_PAINTING_VERSION` and friends) are
    // commented out upstream: "currently use version 0, no need to load&&save this string".
}

/// `_handle_end_model()`: drop objects no build item instanced, build the index map, name a
/// lone third-party object after the file, then apply the pending instance transforms.
fn end_model(importer: &mut Importer, model: Option<&mut Model>) -> Result<(), SlicingError> {
    let Some(model) = model else {
        return Ok(());
    };

    // "deletes all non-built or non-instanced objects"
    let mut to_delete: Vec<usize> = Vec::new();
    for &object_idx in importer.objects.values() {
        if object_idx >= model.objects.len() as i32 {
            importer.add_error("Unable to find object");
            return Err(SlicingError::runtime("Unable to find object"));
        }
        if model.objects[object_idx as usize].instances.is_empty() {
            to_delete.push(object_idx as usize);
        }
    }
    // Upstream calls `Model::delete_object(ModelObject*)` inside the loop, which renumbers
    // `m_objects`' values behind its own back — a latent bug that cannot fire, because every
    // entry in `m_objects` was created with an instance by `_create_object_instance`. Deleting
    // back to front keeps the indices valid if it ever does.
    to_delete.sort_unstable();
    for idx in to_delete.into_iter().rev() {
        model.delete_object(idx);
        importer.objects.retain(|_, v| *v != idx as i32);
        for v in importer.objects.values_mut() {
            if *v > idx as i32 {
                *v -= 1;
            }
        }
    }

    // "construct the index maps"
    for id in importer.current_objects.keys() {
        importer.index_paths.insert(id.1, id.0.clone());
    }

    if !importer.is_bbl_3mf && model.objects.len() == 1 {
        // "if the 3mf was not produced by OrcaSlicer and there is only one object, set the
        // object name to match the filename"
        model.objects[0].name = importer.name.clone();
    }

    // "applies instances' matrices"
    for inst in &importer.instances {
        if inst.object_idx < model.objects.len()
            && inst.instance_idx < model.objects[inst.object_idx].instances.len()
        {
            apply_transform(
                &mut model.objects[inst.object_idx].instances[inst.instance_idx],
                &inst.transform,
            );
        }
    }

    Ok(())
}

/// `_apply_transform(instance, transform)`: "invalid scale value, return".
fn apply_transform(instance: &mut crate::model::ModelInstance, transform: &Transform3d) {
    let t = Transformation::from_transform(*transform);
    let s = crate::model::transformation_get_scaling_factor(&t);
    if s.x == 0.0 || s.y == 0.0 || s.z == 0.0 {
        return;
    }
    instance.set_transformation(t);
}

/// `_create_object_instance(path, object_id, transform, printable, recur_counter)`.
///
/// The recursive descent into `<components>` is commented out upstream — a BBS build item
/// always names an object that exists in `m_current_objects`, and the components are walked
/// later by `_generate_current_object_list` instead. `MAX_RECURSIONS` is therefore only ever
/// checked, never reached.
#[allow(clippy::too_many_arguments)]
fn create_object_instance(
    importer: &mut Importer,
    model: &mut Model,
    path: &str,
    object_id: i32,
    transform: &Transform3d,
    printable: bool,
    recur_counter: u32,
) -> Result<(), SlicingError> {
    if recur_counter > MAX_RECURSIONS {
        importer.add_error("Too many recursions");
        return Err(SlicingError::runtime("Too many recursions"));
    }

    let id: Id = (path.to_string(), object_id);
    if !importer.current_objects.contains_key(&id) {
        importer.add_error(format!("can not find object id {object_id} to builditem"));
        return Err(SlicingError::runtime(format!(
            "can not find object id {object_id} to builditem"
        )));
    }

    let object_index = match importer.objects.get(&id) {
        Some(&idx) => idx as usize,
        None => {
            // "add object"
            let object_index = model.add_object();
            importer.objects.insert(id, object_index as i32);
            object_index
        }
    };
    let instance_idx = model.objects[object_index].add_instance();
    model.objects[object_index].instances[instance_idx].printable = printable;
    importer.instances.push(PendingInstance {
        object_idx: object_index,
        instance_idx,
        transform: *transform,
    });
    Ok(())
}

/// `_generate_current_object_list(sub_objects, object_id, current_objects)`: flatten an
/// object's component tree, breadth first, into the leaf sub-objects that actually carry
/// geometry, each with the accumulated transform.
fn generate_current_object_list(importer: &Importer, object_id: &Id) -> Vec<Component> {
    let mut sub_objects: Vec<Component> = Vec::new();
    // `std::list<std::pair<Component, Transform3d>>`, pushed at the back and popped at the
    // front: breadth first, and the order the volumes end up in.
    let mut id_list: std::collections::VecDeque<(Component, Transform3d)> = std::collections::VecDeque::new();
    id_list.push_back((
        Component {
            object_id: object_id.clone(),
            transform: Transform3d::identity(),
        },
        Transform3d::identity(),
    ));

    while let Some((current_id, acc)) = id_list.pop_front() {
        if let Some(current_object) = importer.current_objects.get(&current_id.object_id) {
            if !current_object.components.is_empty() {
                for comp in &current_object.components {
                    id_list.push_back((comp.clone(), acc * comp.transform));
                }
            } else if !current_object.geometry.is_empty() {
                sub_objects.push(Component {
                    object_id: current_id.object_id.clone(),
                    transform: acc,
                });
            }
        }
    }
    sub_objects
}

/// `_generate_volumes_new(object, sub_objects, volumes, config_substitutions)`.
fn generate_volumes_new(
    importer: &mut Importer,
    model: &mut Model,
    model_object_idx: usize,
    sub_objects: &[Component],
    volumes: &[VolumeMetadata],
    config_substitutions: &mut ConfigSubstitutionContext,
) -> Result<(), SlicingError> {
    if !model.objects[model_object_idx].volumes.is_empty() {
        importer.add_error("object already built with parts");
        return Err(SlicingError::runtime("object already built with parts"));
    }

    let mut renamed_volumes_count = 0u32;
    let object_name = model.objects[model_object_idx].name.clone();

    for (index, sub_comp) in sub_objects.iter().enumerate() {
        let object_id = &sub_comp.object_id;
        let Some(sub_object) = importer.current_objects.get(object_id).cloned() else {
            importer.add_error(format!("sub_objects can not be found, id={}", object_id.1));
            return Err(SlicingError::runtime(format!(
                "sub_objects can not be found, id={}",
                object_id.1
            )));
        };

        // "find the volume metadata firstly": by position when the subobject ids line up,
        // otherwise by search.
        let default_volume_data = VolumeMetadata::from_subobject(sub_object.id, ModelVolumeType::ModelPart);
        let volume_data: &VolumeMetadata =
            if index < volumes.len() && volumes[index].subobject_id == sub_object.id {
                &volumes[index]
            } else {
                volumes
                    .iter()
                    .find(|v| v.subobject_id == sub_object.id)
                    .unwrap_or(&default_volume_data)
            };

        let mut volume_matrix_to_object = Transform3d::identity();
        let mut has_transform = false;
        {
            let mut found_count = 0;
            for (key, value) in &volume_data.metadata {
                if key == MATRIX_KEY {
                    volume_matrix_to_object = transform3d_from_string(value);
                    has_transform = !is_approx_identity(&volume_matrix_to_object, 1e-10);
                    found_count += 1;
                } else if key == MESH_SHARED_KEY {
                    // The shared-mesh branch is not ported; see the module docs.
                    importer.shared_mesh_ignored = true;
                    found_count += 1;
                }
                if found_count >= 2 {
                    break;
                }
            }
        }

        let triangles_count = sub_object.geometry.triangles.len();
        if triangles_count == 0 {
            importer.add_error(format!("found no trianges in the object {}", sub_object.id));
            return Err(SlicingError::runtime(format!(
                "found no trianges in the object {}",
                sub_object.id
            )));
        }

        // "splits volume out of imported geometry"
        let mut its = IndexedTriangleSet {
            indices: sub_object.geometry.triangles.clone(),
            ..IndexedTriangleSet::default()
        };
        for face in &its.indices {
            for &tri_id in face {
                if tri_id < 0 || tri_id >= sub_object.geometry.vertices.len() as i32 {
                    importer.add_error(format!("invalid vertex id in object {}", sub_object.id));
                    return Err(SlicingError::runtime(format!(
                        "invalid vertex id in object {}",
                        sub_object.id
                    )));
                }
            }
        }
        its.vertices = sub_object.geometry.vertices.clone();
        its.properties.clear();
        for prop_str in &sub_object.geometry.face_properties {
            let mut face_prop = FaceProperty::default();
            face_prop.from_string(prop_str);
            its.properties.push(face_prop);
        }

        let mut triangle_mesh = TriangleMesh::from_its_repaired(its, volume_data.mesh_stats);
        // "BBS: no need to multiply the instance matrix into the volume" — the branch that
        // bakes the instance transform into a third-party mesh is commented out upstream.
        if triangle_mesh.volume() < 0.0 {
            triangle_mesh.flip_triangles();
        }

        let volume_idx = model.objects[model_object_idx].add_volume(triangle_mesh, false);
        let volume = &mut model.objects[model_object_idx].volumes[volume_idx];

        // "stores the volume matrix taken from the metadata, if present"
        if has_transform {
            volume.source.transform = Transformation::from_transform(volume_matrix_to_object);
        }
        // `volume->calculate_convex_hull()` is not ported (qhull), as elsewhere in this crate.

        // "set transform from 3mf"
        let comp_transformation = Transformation::from_transform(sub_comp.transform);
        let combined = *comp_transformation.get_matrix() * *volume.get_transformation().get_matrix();
        volume.set_transformation(Transformation::from_transform(combined));

        // "recreate custom supports, seam and mmu segmentation from previously loaded
        // attribute"
        volume.supported_facets.reserve(triangles_count);
        volume.seam_facets.reserve(triangles_count);
        volume.mmu_segmentation_facets.reserve(triangles_count);
        volume.fuzzy_skin_facets.reserve(triangles_count);
        for i in 0..triangles_count {
            if let Some(s) = sub_object.geometry.custom_supports.get(i) {
                if !s.is_empty() {
                    volume.supported_facets.set_triangle_from_string(i as i32, s);
                }
            }
            if let Some(s) = sub_object.geometry.custom_seam.get(i) {
                if !s.is_empty() {
                    volume.seam_facets.set_triangle_from_string(i as i32, s);
                }
            }
            if let Some(s) = sub_object.geometry.mmu_segmentation.get(i) {
                if !s.is_empty() {
                    volume
                        .mmu_segmentation_facets
                        .set_triangle_from_string(i as i32, s);
                }
            }
            if let Some(s) = sub_object.geometry.fuzzy_skin.get(i) {
                if !s.is_empty() {
                    volume.fuzzy_skin_facets.set_triangle_from_string(i as i32, s);
                }
            }
        }
        volume.supported_facets.shrink_to_fit();
        volume.seam_facets.shrink_to_fit();
        volume.mmu_segmentation_facets.shrink_to_fit();
        volume.mmu_segmentation_facets.touch();
        volume.fuzzy_skin_facets.shrink_to_fit();
        volume.fuzzy_skin_facets.touch();

        volume.set_type(volume_data.part_type);

        // "apply the remaining volume's metadata"
        for (key, value) in &volume_data.metadata {
            match key.as_str() {
                NAME_KEY => volume.name = value.clone(),
                VOLUME_TYPE_KEY | PART_TYPE_KEY => volume.set_type(ModelVolumeType::from_string(value)),
                SOURCE_FILE_KEY => volume.source.input_file = value.clone(),
                SOURCE_OBJECT_ID_KEY => volume.source.object_idx = parse_i32_prefix(value),
                SOURCE_VOLUME_ID_KEY => volume.source.volume_idx = parse_i32_prefix(value),
                SOURCE_OFFSET_X_KEY => volume.source.mesh_offset.x = parse_f64_prefix(value),
                SOURCE_OFFSET_Y_KEY => volume.source.mesh_offset.y = parse_f64_prefix(value),
                SOURCE_OFFSET_Z_KEY => volume.source.mesh_offset.z = parse_f64_prefix(value),
                SOURCE_IN_INCHES => volume.source.is_converted_from_inches = value == "1",
                SOURCE_IN_METERS => volume.source.is_converted_from_meters = value == "1",
                MATRIX_KEY | MESH_SHARED_KEY => {}
                _ => volume.config.set_deserialize(key, value, config_substitutions),
            }
        }

        // "this may happen for 3mf saved by 3rd part softwares"
        if volume.name.is_empty() {
            volume.name = object_name.clone();
            if renamed_volumes_count > 0 {
                volume.name += &format!("_{}", renamed_volumes_count + 1);
            }
            renamed_volumes_count += 1;
        }
    }

    Ok(())
}

// ---------------------------------------------------------------------------
// Metadata/model_settings.config
// ---------------------------------------------------------------------------

/// `_handle_{start,end}_config_xml_element` over `Metadata/model_settings.config`.
///
/// `<config>` holds `<object id>` with `<metadata key value>` and `<part id subtype>` (with
/// their own metadata and a `<mesh_stat>` element), then `<plate>` with its metadata and one
/// `<model_instance>` per placed instance, then `<assemble>`.
fn extract_model_config_from_archive(importer: &mut Importer, buffer: &[u8]) -> Result<(), SlicingError> {
    if buffer.is_empty() {
        return Ok(());
    }
    let text = String::from_utf8_lossy(buffer).into_owned();
    let mut reader = quick_xml::Reader::from_str(&text);
    reader.config_mut().trim_text(true);

    // `m_curr_config`.
    let mut curr_object_id = -1i32;
    let mut curr_volume_id = -1i32;
    // `m_curr_plater` / `m_curr_instance`.
    let mut curr_plater: Option<PlateData> = None;
    let mut curr_instance = (-1i32, -1i32, 0usize); // (object_id, instance_id, identify_id)
                                                    // `m_parsing_slice_info` is false here: `slice_info.config` is not read by this port.

    loop {
        let event = reader.read_event().map_err(|e| {
            importer.add_error(format!("Error while parsing the model config: {e}"));
            SlicingError::runtime("Archive does not contain a valid model config")
        })?;
        match event {
            Event::Start(ref e) | Event::Empty(ref e) => {
                let empty = matches!(event, Event::Empty(_));
                match e.name().as_ref() {
                    b"object" => {
                        let object_id = attr_int(e, b"id");
                        if importer.objects_metadata.contains_key(&object_id) {
                            importer.add_error(format!(
                                "Duplicated object id: {object_id} in model_settings.config"
                            ));
                            return Err(SlicingError::runtime(
                                "Archive does not contain a valid model config",
                            ));
                        }
                        importer
                            .objects_metadata
                            .insert(object_id, ObjectMetadata::default());
                        curr_object_id = object_id;
                        if empty {
                            curr_object_id = -1;
                        }
                    }
                    // `<volume>` is the old spelling, `<part>` the current one; both land in
                    // `_handle_start_config_volume`.
                    b"volume" | b"part" => {
                        let Some(object) = importer.objects_metadata.get_mut(&curr_object_id) else {
                            importer.add_error(format!("can not find object for part, id {curr_object_id}"));
                            return Err(SlicingError::runtime(
                                "Archive does not contain a valid model config",
                            ));
                        };
                        curr_volume_id = object.volumes.len() as i32;
                        let first_triangle_id = attr_int(e, b"firstid") as u32;
                        let last_triangle_id = attr_int(e, b"lastid") as u32;
                        let part_type = ModelVolumeType::from_string(&attr_string(e, b"subtype"));
                        let subobject_id = attr_int(e, b"id");
                        if last_triangle_id > 0 {
                            object.volumes.push(VolumeMetadata::from_triangle_range(
                                first_triangle_id,
                                last_triangle_id,
                                part_type,
                            ));
                        } else {
                            object
                                .volumes
                                .push(VolumeMetadata::from_subobject(subobject_id, part_type));
                        }
                        if empty {
                            curr_volume_id = -1;
                        }
                    }
                    b"mesh_stat" => {
                        let Some(object) = importer.objects_metadata.get_mut(&curr_object_id) else {
                            importer.add_error(format!(
                                "can not find object for mesh_stats, id {curr_object_id}"
                            ));
                            return Err(SlicingError::runtime(
                                "Archive does not contain a valid model config",
                            ));
                        };
                        if curr_volume_id == -1 || (object.volumes.len() as i32 - 1) < curr_volume_id {
                            importer.add_error("can not find part for mesh_stats");
                            return Err(SlicingError::runtime(
                                "Archive does not contain a valid model config",
                            ));
                        }
                        object.volumes[curr_volume_id as usize].mesh_stats = RepairedMeshErrors {
                            edges_fixed: attr_int(e, b"edges_fixed"),
                            degenerate_facets: attr_int(e, b"degenerate_facets"),
                            facets_removed: attr_int(e, b"facets_removed"),
                            facets_reversed: attr_int(e, b"facets_reversed"),
                            backwards_edges: attr_int(e, b"backwards_edges"),
                        };
                    }
                    b"metadata" => {
                        let key = attr_string(e, b"key");
                        let value = attr_string(e, b"value");
                        if key.is_empty() {
                            continue;
                        }
                        if let Some(plate) = curr_plater.as_mut() {
                            plate_metadata(plate, &mut curr_instance, &key, &value);
                        } else {
                            let Some(object) = importer.objects_metadata.get_mut(&curr_object_id) else {
                                importer.add_error(format!(
                                    "Cannot find object for metadata, id {curr_object_id}"
                                ));
                                return Err(SlicingError::runtime(
                                    "Archive does not contain a valid model config",
                                ));
                            };
                            if curr_volume_id == -1 {
                                object.metadata.push((key, value));
                            } else if (curr_volume_id as usize) < object.volumes.len() {
                                object.volumes[curr_volume_id as usize]
                                    .metadata
                                    .push((key, value));
                            }
                        }
                    }
                    b"plate" => {
                        curr_plater = Some(PlateData::default());
                        if empty {
                            curr_plater = None;
                        }
                    }
                    b"model_instance" => {
                        if curr_plater.is_none() {
                            importer.add_error(
                                "_handle_start_config_plater_instance: don't find plate created before",
                            );
                            return Err(SlicingError::runtime(
                                "Archive does not contain a valid model config",
                            ));
                        }
                        if empty {
                            end_plater_instance(curr_plater.as_mut().unwrap(), &mut curr_instance);
                        }
                    }
                    // `<filament>`, `<warning>`, `<assemble>`, `<assemble_item>`,
                    // `<text_info>`, `<slic3rpe:text>` and `<slic3rpe:shape>` are handled
                    // upstream and carry GUI / slice-result data only.
                    _ => {}
                }
            }
            Event::End(ref e) => match e.name().as_ref() {
                b"object" => curr_object_id = -1,
                b"volume" | b"part" => curr_volume_id = -1,
                b"plate" => {
                    let Some(plate) = curr_plater.take() else {
                        importer.add_error("_handle_end_config_plater: don't find plate created before");
                        return Err(SlicingError::runtime(
                            "Archive does not contain a valid model config",
                        ));
                    };
                    importer.plater_data.insert(plate.plate_index, plate);
                }
                b"model_instance" => {
                    if let Some(plate) = curr_plater.as_mut() {
                        end_plater_instance(plate, &mut curr_instance);
                    }
                }
                _ => {}
            },
            Event::Eof => break,
            _ => {}
        }
    }

    Ok(())
}

/// The `m_curr_plater != nullptr` half of `_handle_start_config_metadata()`.
fn plate_metadata(plate: &mut PlateData, curr_instance: &mut (i32, i32, usize), key: &str, value: &str) {
    // `get_vector_from_string`: whitespace-separated ints, stopping at the first failure.
    let ints = |s: &str| -> Vec<i32> {
        let mut out = Vec::new();
        for tok in s.split_whitespace() {
            match tok.parse::<i32>() {
                Ok(v) => out.push(v),
                Err(_) => break,
            }
        }
        out
    };
    let mut subs = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::Disable);
    match key {
        "plater_id" => plate.plate_index = parse_i32_prefix(value),
        "plater_name" => plate.plate_name = value.to_string(),
        "locked" => plate.locked = value == "true",
        // Upstream converts through `ConfigOptionEnum<BedType>::from_string` /
        // `ConfigOptionEnum<PrintSequence>::from_string` and `set_key_value`;
        // `set_deserialize` runs the same keyword table.
        "bed_type" => {
            let _ = plate.config.set_deserialize("curr_bed_type", value, &mut subs);
        }
        "print_sequence" => {
            let _ = plate.config.set_deserialize("print_sequence", value, &mut subs);
        }
        "first_layer_print_sequence" => plate.config.set_key_value(
            "first_layer_print_sequence",
            ConfigOption::Ints {
                values: ints(value),
                nullable: false,
            },
        ),
        "other_layers_print_sequence" => plate.config.set_key_value(
            "other_layers_print_sequence",
            ConfigOption::Ints {
                values: ints(value),
                nullable: false,
            },
        ),
        "other_layers_print_sequence_nums" => plate.config.set_key_value(
            "other_layers_print_sequence_nums",
            ConfigOption::Int(parse_i32_prefix(value)),
        ),
        "spiral_mode" => plate
            .config
            .set_key_value("spiral_mode", ConfigOption::Bool(value == "true")),
        "filament_map_mode" => {
            // "handle old versions, only load manual params"
            if value != "Auto" {
                let _ = plate
                    .config
                    .set_deserialize("filament_map_mode", value, &mut subs);
            }
        }
        "filament_maps" => {
            let mut v = ints(value);
            for x in &mut v {
                if *x < 1 {
                    *x = 1;
                }
            }
            plate.config.set_key_value(
                "filament_map",
                ConfigOption::Ints {
                    values: v,
                    nullable: false,
                },
            );
        }
        "gcode_file" => plate.gcode_file = value.to_string(),
        "thumbnail_file" => plate.thumbnail_file = value.to_string(),
        "thumbnail_no_light_file" => plate.no_light_thumbnail_file = value.to_string(),
        "top_file" => plate.top_file = value.to_string(),
        "pick_file" => plate.pick_file = value.to_string(),
        "pattern_bbox_file" => plate.pattern_bbox_file = value.to_string(),
        "instance_id" => curr_instance.1 = parse_i32_prefix(value),
        "identify_id" => curr_instance.2 = parse_i32_prefix(value).max(0) as usize,
        "object_id" => curr_instance.0 = parse_i32_prefix(value),
        // `index` (`PLATE_IDX_ATTR`), `prediction`, `weight`, `outside`, `support_used`,
        // `label_object_enabled`, `printer_model_id`, `nozzle_diameters` and the
        // `filament_volume_maps` / `limit_filament_maps` keys only matter to the slice-result
        // cache and the GUI.
        _ => {}
    }
}

/// `_handle_end_config_plater_instance()`.
fn end_plater_instance(plate: &mut PlateData, curr_instance: &mut (i32, i32, usize)) {
    if curr_instance.0 == -1 || curr_instance.1 == -1 {
        // "skip this instance"
        *curr_instance = (-1, -1, 0);
        return;
    }
    plate
        .obj_inst_map
        .insert(curr_instance.0, (curr_instance.1, curr_instance.2));
    *curr_instance = (-1, -1, 0);
}

// ---------------------------------------------------------------------------
// Metadata/project_settings.config
// ---------------------------------------------------------------------------

/// `_extract_project_config_from_archive()`: `config.load_from_json(...)`.
///
/// Upstream extracts the entry to a temporary file first (so the GUI's backup can keep it) and
/// then parses that; this reads the bytes directly. `ForwardCompatibilitySubstitutionRule` is
/// upstream's `true` third argument to `load_from_json`, i.e. "load even if some values are
/// not understood".
fn extract_project_config_from_archive(
    importer: &mut Importer,
    config: &mut DynamicPrintConfig,
    config_substitutions: &mut ConfigSubstitutionContext,
    buffer: &[u8],
) {
    if buffer.is_empty() {
        return;
    }
    let text = String::from_utf8_lossy(buffer).into_owned();
    match config.load_from_json_str(&text, ForwardCompatibilitySubstitutionRule::EnableSilent) {
        Ok(result) => {
            config_substitutions
                .substitutions
                .extend(result.substitutions.substitutions);
        }
        Err(e) => importer.add_error(format!("Error load config from json:{e}")),
    }
}

// ---------------------------------------------------------------------------
// Metadata/layer_heights_profile.txt
// ---------------------------------------------------------------------------

/// `_extract_layer_heights_profile_config_from_archive()`: one `object_id=N|z;h;z;h;…` line
/// per object, with at least six values and an even count.
fn extract_layer_heights_profile_from_archive(importer: &mut Importer, buffer: &[u8]) {
    if buffer.is_empty() {
        return;
    }
    let mut text = String::from_utf8_lossy(buffer).into_owned();
    if text.ends_with('\n') {
        text.pop();
    }
    for object in text.split('\n') {
        let object_data: Vec<&str> = object.split('|').collect();
        if object_data.len() != 2 {
            importer.add_error("Error while reading object data");
            continue;
        }
        let object_data_id: Vec<&str> = object_data[0].split('=').collect();
        if object_data_id.len() != 2 {
            importer.add_error("Error while reading object id");
            continue;
        }
        let object_id = parse_i32_prefix(object_data_id[1]);
        if object_id == 0 {
            importer.add_error("Found invalid object id");
            continue;
        }
        if importer.layer_heights_profiles.contains_key(&object_id) {
            importer.add_error("Found duplicated layer heights profile");
            continue;
        }
        let object_data_profile: Vec<&str> = object_data[1].split(';').collect();
        if object_data_profile.len() <= 4 || object_data_profile.len() % 2 != 0 {
            importer.add_error("Found invalid layer heights profile");
            continue;
        }
        let profile: Vec<f64> = object_data_profile.iter().map(|v| parse_f64_prefix(v)).collect();
        importer.layer_heights_profiles.insert(object_id, profile);
    }
}

// ---------------------------------------------------------------------------
// Metadata/layer_config_ranges.xml
// ---------------------------------------------------------------------------

/// `_extract_layer_config_ranges_from_archive()`:
/// `<objects><object id><range min_z max_z><option opt_key>value</option>…`.
fn extract_layer_config_ranges_from_archive(
    importer: &mut Importer,
    config_substitutions: &mut ConfigSubstitutionContext,
    buffer: &[u8],
) {
    if buffer.is_empty() {
        return;
    }
    let text = String::from_utf8_lossy(buffer).into_owned();
    let mut reader = quick_xml::Reader::from_str(&text);
    reader.config_mut().trim_text(true);

    let mut obj_idx = -1i32;
    let mut config_ranges = LayerConfigRanges::new();
    let mut curr_range: Option<(f64, f64)> = None;
    let mut curr_config = ModelConfigObject::new();
    let mut curr_opt_key = String::new();
    let mut curr_value = String::new();

    loop {
        let Ok(event) = reader.read_event() else {
            importer.add_error("Error while reading layer config ranges data");
            return;
        };
        match event {
            Event::Start(ref e) | Event::Empty(ref e) => match e.name().as_ref() {
                b"object" => {
                    let raw = attr_string(e, b"id");
                    obj_idx = if raw.is_empty() {
                        -1
                    } else {
                        parse_i32_prefix(&raw)
                    };
                    config_ranges = LayerConfigRanges::new();
                    if obj_idx <= 0 {
                        importer.add_error("Found invalid object id");
                    }
                }
                b"range" => {
                    curr_range = Some((
                        parse_f64_prefix(&attr_string(e, b"min_z")),
                        parse_f64_prefix(&attr_string(e, b"max_z")),
                    ));
                    curr_config = ModelConfigObject::new();
                }
                b"option" => {
                    curr_opt_key = attr_string(e, b"opt_key");
                    curr_value.clear();
                    if matches!(event, Event::Empty(_)) && !curr_opt_key.is_empty() {
                        curr_config.set_deserialize(&curr_opt_key, "", config_substitutions);
                    }
                }
                _ => {}
            },
            Event::Text(ref e) => {
                curr_value.push_str(
                    &e.xml_content(quick_xml::XmlVersion::Implicit1_0)
                        .unwrap_or_default(),
                );
            }
            Event::End(ref e) => match e.name().as_ref() {
                b"option" => {
                    if !curr_opt_key.is_empty() {
                        curr_config.set_deserialize(&curr_opt_key, &curr_value, config_substitutions);
                    }
                    curr_opt_key.clear();
                    curr_value.clear();
                }
                b"range" => {
                    if let Some((min_z, max_z)) = curr_range.take() {
                        config_ranges.insert(
                            LayerHeightRangeKey(min_z, max_z),
                            std::mem::take(&mut curr_config),
                        );
                    }
                }
                b"object" => {
                    if obj_idx > 0 && !config_ranges.is_empty() {
                        importer
                            .layer_config_ranges
                            .insert(obj_idx, std::mem::take(&mut config_ranges));
                    }
                    obj_idx = -1;
                }
                _ => {}
            },
            Event::Eof => break,
            _ => {}
        }
    }
}

// ---------------------------------------------------------------------------
// Metadata/custom_gcode_per_layer.xml
// ---------------------------------------------------------------------------

/// `_extract_custom_gcode_per_print_z_from_archive()` -> `Model::plates_custom_gcodes`.
///
/// This is the **live** per-layer custom G-code chain: `3mf.cpp`'s equivalent importer has its
/// body commented out upstream.
///
/// Two shapes are accepted, and the difference matters — the audit's first attempt at this
/// case named the plate the way `model_settings.config` does and OrcaSlicer silently ignored
/// the whole file:
///
/// * `<custom_gcodes_per_layer><plate><plate_info id="N"/><layer …/>…<mode value="…"/>`,
///   where a `<plate>` whose `<plate_info>` is missing is **skipped entirely**; and
/// * no `<plate>` at all, in which case the whole tree is read as plate 1.
///
/// A `<layer>` with no `type` attribute is the pre-2.2.0 PrusaSlicer form: the type is then
/// inferred from `gcode` and `extra` comes from `color` (pause) or `gcode` (custom).
fn extract_custom_gcode_per_print_z_from_archive(importer: &mut Importer, model: &mut Model, buffer: &[u8]) {
    if buffer.is_empty() {
        return;
    }
    let text = String::from_utf8_lossy(buffer).into_owned();
    let mut reader = quick_xml::Reader::from_str(&text);
    reader.config_mut().trim_text(true);

    // "m_model->plates_custom_gcodes.clear();"
    model.plates_custom_gcodes.clear();

    // Upstream walks a `property_tree`, which has the whole document in hand before it decides
    // whether there is a `<plate>` element; a pull parser does not, so each `<plate>`'s items
    // are buffered until its `<plate_info>` is known, and a document with no `<plate>` at all
    // accumulates into plate 1.
    let mut has_plate_info = false;
    let mut in_plate = false;
    let mut plate_id = -1i32;
    let mut pending: Vec<CustomGCodeItem> = Vec::new();
    let mut pending_mode: Option<CustomGCodeMode> = None;
    // Items seen outside any `<plate>`, for the no-`<plate>` shape.
    let mut root_items: Vec<CustomGCodeItem> = Vec::new();
    let mut root_mode: Option<CustomGCodeMode> = None;

    let flush = |model: &mut Model,
                 plate_id: i32,
                 items: &mut Vec<CustomGCodeItem>,
                 mode: &mut Option<CustomGCodeMode>| {
        if plate_id == -1 {
            items.clear();
            *mode = None;
            return;
        }
        let entry = model.plates_custom_gcodes.entry(plate_id - 1).or_default();
        if let Some(m) = mode.take() {
            entry.mode = m;
        }
        entry.gcodes.append(items);
    };

    loop {
        let Ok(event) = reader.read_event() else {
            importer.add_error("Error while reading custom Gcodes per height data to buffer");
            return;
        };
        match event {
            Event::Start(ref e) | Event::Empty(ref e) => match e.name().as_ref() {
                b"plate" => {
                    in_plate = true;
                    has_plate_info = true;
                    plate_id = -1;
                    pending.clear();
                    pending_mode = None;
                }
                b"plate_info" => plate_id = attr_int(e, b"id"),
                b"mode" => {
                    let mode_str = attr_string(e, b"value");
                    let mode = if mode_str == custom_gcode::SINGLE_EXTRUDER_MODE {
                        CustomGCodeMode::SingleExtruder
                    } else if mode_str == custom_gcode::MULTI_AS_SINGLE_MODE {
                        CustomGCodeMode::MultiAsSingle
                    } else {
                        CustomGCodeMode::MultiExtruder
                    };
                    if in_plate {
                        pending_mode = Some(mode);
                    } else {
                        root_mode = Some(mode);
                    }
                }
                b"layer" => {
                    let print_z = parse_f64_prefix(&attr_string(e, b"top_z"));
                    let extruder = attr_int(e, b"extruder");
                    let color = attr_string(e, b"color");
                    let has_type = e.attributes().flatten().any(|a| a.key.as_ref() == b"type");
                    let (type_, extra) = if has_type {
                        (
                            custom_gcode_type_from_int(attr_int(e, b"type")),
                            attr_string(e, b"extra"),
                        )
                    } else {
                        // "It means that data was saved in old version (2.2.0 and older) of
                        // PrusaSlicer"
                        let gcode = attr_string(e, b"gcode");
                        let type_ = match gcode.as_str() {
                            "M600" => CustomGCodeType::ColorChange,
                            "M601" => CustomGCodeType::PausePrint,
                            "tool_change" => CustomGCodeType::ToolChange,
                            _ => CustomGCodeType::Custom,
                        };
                        let extra = match type_ {
                            CustomGCodeType::PausePrint => color.clone(),
                            CustomGCodeType::Custom => gcode,
                            _ => String::new(),
                        };
                        (type_, extra)
                    };
                    let item = CustomGCodeItem::new(print_z, type_, extruder, color, extra);
                    if in_plate {
                        pending.push(item);
                    } else {
                        root_items.push(item);
                    }
                }
                _ => {}
            },
            Event::End(ref e) => {
                if e.name().as_ref() == b"plate" {
                    flush(model, plate_id, &mut pending, &mut pending_mode);
                    in_plate = false;
                    plate_id = -1;
                }
            }
            Event::Eof => break,
            _ => {}
        }
    }

    if !has_plate_info {
        // "if (!has_plate_info) { int plate_id = 1; extract_code(plate_id, …); }"
        flush(model, 1, &mut root_items, &mut root_mode);
    }
}

/// `static_cast<CustomGCode::Type>(tree.get<int>("<xmlattr>.type"))`. An out-of-range value
/// is undefined behaviour upstream; it maps to `Unknown` here, which
/// `check_mode_for_custom_gcode_per_print_z` and the exporter both ignore.
fn custom_gcode_type_from_int(v: i32) -> CustomGCodeType {
    match v {
        0 => CustomGCodeType::ColorChange,
        1 => CustomGCodeType::PausePrint,
        2 => CustomGCodeType::ToolChange,
        3 => CustomGCodeType::Template,
        4 => CustomGCodeType::Custom,
        _ => CustomGCodeType::Unknown,
    }
}

/// `PrusaFileParser::check_3mf_from_prusa(filename)` (`bbs_3mf.cpp`), reduced to what the
/// routing in `Model::read_from_archive` needs.
///
/// Upstream (`3mf.cpp:287-324`) asks two questions, in this order:
///
/// 1. does the archive contain `3D/_rels/3dmodel.model.rels`? If it does, the answer is
///    **no** and the model XML is never parsed. That entry is the 3MF Production extension's
///    relationship part, i.e. the marker of a project whose geometry is externalised into
///    `3D/Objects/*.model` -- which is what OrcaSlicer and Bambu Studio write and what
///    PrusaSlicer does not. 390 of the 457 real archives surveyed in `docs/PROJECT_3MF.md`
///    have it; none of the four PrusaSlicer-family ones does.
/// 2. otherwise, stream `3D/3dmodel.model` through expat and look for a `<metadata>` whose
///    `name` **contains** `"Application"` and whose character data **contains**
///    `"PrusaSlicer"` (`_characters_handler` / `_start_element_handler`,
///    `3mf.cpp:326-342`).
///
/// Two upstream details that look like bugs and are kept because the routing is upstream's:
/// the handler pair registers no end-element callback, so once an `Application` key has been
/// seen `m_is_application_key` is never cleared and *every* later text node is tested too;
/// and the test is a substring search, so `"Not-PrusaSlicer"` counts. Both only ever widen
/// the answer.
///
/// Note what this does **not** recognise: `"SuperSlicer-2.4"` contains neither
/// `"PrusaSlicer"` nor the `Slic3r` spelling, so the two SuperSlicer projects in the survey
/// route to this reader, not to `3mf.cpp`'s -- even though they carry
/// `Metadata/Slic3r_PE.config`. That is upstream's behaviour and it is left alone: their
/// geometry is an inline `<mesh>` in the root document, which this reader reads, and the
/// embedded print config is not something a headless quote has any use for. `Application` is
/// absent altogether in 50 of 457 real files, so the answer for anything that is not
/// demonstrably PrusaSlicer is "no".
pub fn check_3mf_from_prusa(path: impl AsRef<Path>) -> bool {
    // A probe, not a load: anything unreadable, over the limits of
    // [`crate::format::archive`] or simply not a zip answers "no" and the file goes to this
    // reader, which then produces the error.
    let Ok(mut archive) = Archive::open(path.as_ref()) else {
        return false;
    };
    let names: Vec<String> = archive.names().to_vec();
    // "if (sub_index == -1)": a Production-extension project is never a PrusaSlicer file.
    if names.iter().any(|n| n == SUB_RELATIONSHIPS_FILE) {
        return false;
    }
    let Some(i) = find_entry(&names, MODEL_FILE) else {
        return false;
    };
    let Ok(buffer) = archive.read(i) else {
        return false;
    };
    let text = String::from_utf8_lossy(&buffer).into_owned();
    let mut reader = quick_xml::Reader::from_str(&text);
    reader.config_mut().trim_text(true);
    let mut in_application = false;
    loop {
        match reader.read_event() {
            Ok(Event::Start(ref e)) => {
                // Upstream never clears the flag, so it latches on the first `Application`
                // key and every later text node is tested as well.
                in_application |=
                    e.name().as_ref() == b"metadata" && attr_string(e, b"name").contains(BBL_APPLICATION_TAG);
            }
            Ok(Event::Text(ref e)) if in_application => {
                let v = e
                    .xml_content(quick_xml::XmlVersion::Implicit1_0)
                    .unwrap_or_default();
                if v.contains("PrusaSlicer") {
                    return true;
                }
            }
            Ok(Event::Eof) | Err(_) => return false,
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests;
