//! Port of libslic3r/Format/3mf.{hpp,cpp} (OrcaSlicer v2.3.2): the **read** half of the
//! 3MF importer, i.e. `_3MF_Importer` reduced to what is needed to turn a `.3mf` into a
//! [`Model`] plus a [`DynamicPrintConfig`].
//!
//! What is read out of the OPC/ZIP container:
//!
//! | archive entry                                     | what it carries                        |
//! |---------------------------------------------------|----------------------------------------|
//! | `3D/*.model`                                       | the 3MF core XML: objects, meshes, components, build items |
//! | `Metadata/Slic3r_PE_model.config`                  | per-object and per-volume config, volume names, volume matrices, mesh statistics |
//! | `Metadata/Slic3r_PE.config`                        | the print config, as `; key = value` G-code comments |
//! | `Metadata/Slic3r_PE_layer_heights_profile.txt`     | the variable layer height profiles     |
//! | `Metadata/Prusa_Slicer_layer_config_ranges.xml`    | the per-Z-range config overrides       |
//!
//! Note that OrcaSlicer's own `_load_model_from_file` has the four `Metadata/…` branches
//! other than the model config **commented out** — it routes its own files through
//! `bbs_3mf.cpp` instead. They are ported here because they are what a PrusaSlicer-written
//! 3MF actually carries and because the ported `Model` has the fields to receive them; the
//! commented-out state upstream is noted at each reader.
//!
//! # Not ported
//!
//! * Writing (`_3MF_Exporter`, `store_3mf`) — this module is read-only.
//! * `bbs_3mf.cpp` in its entirety: the BBS plate / project / assembly metadata, the
//!   `Metadata/model_settings.config` and `Metadata/plate_*.json` files, project presets,
//!   the `Semver` version gate and the `Import3mfProgressFn` progress reporting.
//! * Painting data: the `slic3rpe:custom_supports`, `slic3rpe:custom_seam`,
//!   `slic3rpe:mmu_segmentation` and `slic3rpe:fuzzy_skin` triangle attributes, and the
//!   `FdmSupportsPaintingVersion` / `SeamPaintingVersion` / `MmPaintingVersion` gates that
//!   guard them. `model` does not port `FacetsAnnotation`.
//! * SLA support points and drain holes (`Slic3r_PE_sla_*.txt`).
//! * Thumbnails, `[Content_Types].xml`, `_rels/.rels` and the custom G-code per print Z file.
//! * The `2.4.0-alpha2` vertex compaction workaround, which keys off the `Application`
//!   generator semver. (`PrusaFileParser::check_3mf_from_prusa`, the probe that decides
//!   whether a file comes *here* at all, is ported in [`crate::format::bbs_3mf`] alongside
//!   the reader it routes everything else to.)
//!
//! # Dependencies
//!
//! `zip` replaces `miniz`'s `mz_zip_reader_*`, and `quick-xml` replaces `expat`. Both are
//! pull-style, so the SAX handler pairs of the original (`_handle_start_*` /
//! `_handle_end_*`) become a single `match` on the event stream; the state they carried in
//! members (`m_curr_object`, `m_curr_config`, `m_curr_characters`) becomes locals.

use std::collections::BTreeMap;
use std::path::Path;

use quick_xml::events::Event;
use slic3r_admesh::{IndexedTriangleSet, Vertex};

use crate::config::ConfigSubstitutionContext;
use crate::format::archive::{is_unsafe_entry_name, Archive};
use crate::geometry::Transformation;
use crate::libslic3r::SlicingError;
use crate::model::{
    type_from_string_prusa, LayerConfigRanges, LayerHeightRangeKey, Model, ModelConfigObject, ModelVolumeType,
};
use crate::point::{Matrix3d, Transform3d, Vec3d};
use crate::print_config::{ConfigBase, DynamicPrintConfig};
use crate::triangle_mesh::{RepairedMeshErrors, TriangleMesh};

// ---------------------------------------------------------------------------
// Constants (3mf.cpp)
// ---------------------------------------------------------------------------

/// `VERSION_3MF`: the version this reader writes; files without a version are version 0.
pub const VERSION_3MF: u32 = 1;
/// `VERSION_3MF_COMPATIBLE`: the highest version this reader will still load.
pub const VERSION_3MF_COMPATIBLE: u32 = 2;

const SLIC3RPE_3MF_VERSION: &str = "slic3rpe:Version3mf";

const MODEL_FOLDER: &str = "3d/";
const MODEL_EXTENSION: &str = ".model";
const PRINT_CONFIG_FILE: &str = "metadata/slic3r_pe.config";
const MODEL_CONFIG_FILE: &str = "metadata/slic3r_pe_model.config";
const LAYER_HEIGHTS_PROFILE_FILE: &str = "metadata/slic3r_pe_layer_heights_profile.txt";
const LAYER_CONFIG_RANGES_FILE: &str = "metadata/prusa_slicer_layer_config_ranges.xml";

/// `VALID_OBJECT_TYPES`. An empty `type` attribute defaults to `"model"` per the spec.
const VALID_OBJECT_TYPES: [&str; 1] = ["model"];

// `Slic3r_PE_model.config` metadata keys.
const NAME_KEY: &str = "name";
const MODIFIER_KEY: &str = "modifier";
const VOLUME_TYPE_KEY: &str = "volume_type";
const MATRIX_KEY: &str = "matrix";
const SOURCE_FILE_KEY: &str = "source_file";
const SOURCE_OBJECT_ID_KEY: &str = "source_object_id";
const SOURCE_VOLUME_ID_KEY: &str = "source_volume_id";
const SOURCE_OFFSET_X_KEY: &str = "source_offset_x";
const SOURCE_OFFSET_Y_KEY: &str = "source_offset_y";
const SOURCE_OFFSET_Z_KEY: &str = "source_offset_z";
const SOURCE_IN_INCHES: &str = "source_in_inches";
const SOURCE_IN_METERS: &str = "source_in_meters";

/// `_3MF_Importer::_handle_start_config_metadata()` filters the model config keys it accepts
/// down to this list; everything else is silently dropped before it ever reaches
/// `set_deserialize`.
const VALID_CONFIG_KEYS: [&str; 11] = [
    "name",
    "volume_type",
    "matrix",
    "source_file",
    "source_object_id",
    "source_volume_id",
    "source_offset_x",
    "source_offset_y",
    "source_offset_z",
    "extruder",
    "modifier",
];

/// `MAX_RECURSIONS` of `_create_object_instance`.
const MAX_RECURSIONS: u32 = 10;

// ---------------------------------------------------------------------------
// Attribute helpers (3mf.cpp free functions)
// ---------------------------------------------------------------------------

/// `get_attribute_value_string()`: a missing attribute reads as the empty string.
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

/// `get_attribute_value_float()`: a missing or unparsable attribute reads as `0.0`.
///
/// Upstream uses `fast_float::from_chars`, which parses the longest valid prefix and leaves
/// the value at `0.0f` when there is none; `f32::from_str` on the trimmed prefix matches for
/// every value a 3MF can hold.
fn attr_float(e: &quick_xml::events::BytesStart<'_>, key: &[u8]) -> f32 {
    parse_f32_prefix(&attr_string(e, key))
}

/// `get_attribute_value_int()`: `boost::spirit::qi::int_`, i.e. the longest integer prefix,
/// `0` when there is none.
fn attr_int(e: &quick_xml::events::BytesStart<'_>, key: &[u8]) -> i32 {
    parse_i32_prefix(&attr_string(e, key))
}

/// `get_attribute_value_bool()`: `::atoi(text)` on the attribute, but **`true`** when the
/// attribute is absent — upstream quirk, so a build item without a `printable` attribute is
/// printable. Pinned by `build_item_without_printable_defaults_to_printable`.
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

fn parse_f32_prefix(s: &str) -> f32 {
    parse_f64_prefix(s) as f32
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
    // Exponent, only if it is complete.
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

/// `get_transform_from_3mf_specs_string()`.
///
/// 3MF stores matrices as 4x3 in column-major order; anything that is not exactly 12
/// whitespace-separated numbers yields the identity, as upstream does.
pub fn transform_from_3mf_specs_string(mat_str: &str) -> Transform3d {
    if mat_str.is_empty() {
        return Transform3d::identity();
    }
    let elements: Vec<&str> = mat_str.split(' ').filter(|s| !s.is_empty()).collect();
    if elements.len() != 12 {
        // Invalid data, return the identity matrix.
        return Transform3d::identity();
    }
    let mut linear = Matrix3d::identity();
    let mut translation = Vec3d::zero();
    let mut i = 0;
    for c in 0..4 {
        for r in 0..3 {
            let v = parse_f64_prefix(elements[i]);
            i += 1;
            if c < 3 {
                linear.m[r][c] = v;
            } else {
                translation[r] = v;
            }
        }
    }
    Transform3d { linear, translation }
}

/// `get_unit_factor()`: millimetres per 3MF unit; anything unknown defaults to millimetres.
pub fn unit_factor(unit: &str) -> f32 {
    match unit {
        "micron" => 0.001,
        "centimeter" => 10.0,
        "inch" => 25.4,
        "foot" => 304.8,
        "meter" => 1000.0,
        _ => 1.0,
    }
}

/// `is_valid_object_type()`: an empty type defaults to `"model"`.
fn is_valid_object_type(t: &str) -> bool {
    t.is_empty() || VALID_OBJECT_TYPES.contains(&t)
}

// ---------------------------------------------------------------------------
// Importer state (the `_3MF_Importer` members)
// ---------------------------------------------------------------------------

/// `_3MF_Importer::Component`.
#[derive(Clone, Debug)]
struct Component {
    object_id: i32,
    transform: Transform3d,
}

/// `_3MF_Importer::Geometry`. The four painting attribute vectors are not ported.
#[derive(Clone, Debug, Default)]
struct Geometry {
    vertices: Vec<Vertex>,
    triangles: Vec<[i32; 3]>,
}

impl Geometry {
    fn is_empty(&self) -> bool {
        self.vertices.is_empty() || self.triangles.is_empty()
    }
}

/// `_3MF_Importer::ObjectMetadata::VolumeMetadata`.
#[derive(Clone, Debug)]
struct VolumeMetadata {
    first_triangle_id: u32,
    last_triangle_id: u32,
    metadata: Vec<(String, String)>,
    mesh_stats: RepairedMeshErrors,
}

/// `_3MF_Importer::ObjectMetadata`.
#[derive(Clone, Debug, Default)]
struct ObjectMetadata {
    metadata: Vec<(String, String)>,
    volumes: Vec<VolumeMetadata>,
}

/// `_3MF_Importer::Instance`: the model instance and the transform still to apply to it.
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
    /// `m_check_version`.
    check_version: bool,
    /// `m_unit_factor`.
    unit_factor: f32,
    /// `m_name`: the archive file stem, used to name unnamed objects.
    name: String,
    /// `m_objects`: 1-based 3MF object id -> 0-based index into `Model::objects`.
    objects: BTreeMap<i32, i32>,
    /// `m_objects_aliases`.
    objects_aliases: BTreeMap<i32, Vec<Component>>,
    /// `m_geometries`.
    geometries: BTreeMap<i32, Geometry>,
    /// `m_objects_metadata`.
    objects_metadata: BTreeMap<i32, ObjectMetadata>,
    /// `m_layer_heights_profiles`, keyed by a **1-based** model object index.
    layer_heights_profiles: BTreeMap<i32, Vec<f64>>,
    /// `m_layer_config_ranges`, keyed by a **1-based** model object index.
    layer_config_ranges: BTreeMap<i32, LayerConfigRanges>,
    /// `m_instances`.
    instances: Vec<PendingInstance>,
    /// `m_errors`, reported through `log_errors()` upstream.
    errors: Vec<String>,
}

impl Importer {
    fn add_error(&mut self, error: impl Into<String>) {
        self.errors.push(error.into());
    }
}

// ---------------------------------------------------------------------------
// Entry point
// ---------------------------------------------------------------------------

/// `load_3mf(const char *path, DynamicPrintConfig&, ConfigSubstitutionContext&, Model*, bool check_version)`.
///
/// Reads `path` into `model`, filling `config` from `Metadata/Slic3r_PE.config` when the
/// archive has one.
pub fn load_3mf(
    path: impl AsRef<Path>,
    config: &mut DynamicPrintConfig,
    config_substitutions: &mut ConfigSubstitutionContext,
    model: &mut Model,
    check_version: bool,
) -> Result<(), SlicingError> {
    let path = path.as_ref();
    let mut importer = Importer {
        check_version,
        unit_factor: 1.0,
        name: path
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_default(),
        ..Importer::default()
    };

    // The container is opened through [`crate::format::archive`], which caps the entry count
    // and the decompressed size and refuses a traversing or absolute entry name. Upstream has
    // no such bound -- `3mf.cpp` hands every entry straight to miniz -- and this reader had no
    // path guard at all even though `bbs_3mf.cpp`'s classification loop has one. See that
    // module for the limits and for why none of them can reject a real project.
    let mut archive = Archive::open(path)?;
    let entry_names: Vec<String> = archive.names().to_vec();

    // Upstream loops the entries twice: first for `3D/*.model`, so that the version metadata
    // is known, then for everything else.
    for (i, name) in entry_names.iter().enumerate() {
        if is_unsafe_entry_name(name) {
            continue;
        }
        let lower = name.to_ascii_lowercase();
        if lower.starts_with(MODEL_FOLDER) && lower.ends_with(MODEL_EXTENSION) {
            let buffer = archive.read(i)?;
            extract_model_from_archive(&mut importer, model, &buffer)?;
        }
    }

    for (i, name) in entry_names.iter().enumerate() {
        if is_unsafe_entry_name(name) {
            continue;
        }
        let lower = name.to_ascii_lowercase();
        if lower == MODEL_CONFIG_FILE {
            let buffer = archive.read(i)?;
            extract_model_config_from_archive(&mut importer, &buffer)?;
        } else if lower == PRINT_CONFIG_FILE {
            // Upstream has this branch commented out (Orca reads its own config through
            // `bbs_3mf.cpp`); it is what a PrusaSlicer 3MF carries, so it is ported.
            let buffer = archive.read(i)?;
            extract_print_config_from_archive(config, config_substitutions, &buffer);
        } else if lower == LAYER_HEIGHTS_PROFILE_FILE {
            let buffer = archive.read(i)?;
            extract_layer_heights_profile_from_archive(&mut importer, &buffer);
        } else if lower == LAYER_CONFIG_RANGES_FILE {
            let buffer = archive.read(i)?;
            extract_layer_config_ranges_from_archive(&mut importer, config_substitutions, &buffer);
        }
    }

    // `_load_model_from_file` tail: version 0 archives with several instances per object are
    // split into one object per instance, so that the geometry can be baked in.
    if importer.version == 0 {
        let curr_models_count = model.objects.len();
        for i in 0..curr_models_count {
            if model.objects[i].instances.len() <= 1 {
                continue;
            }
            let geometry_id = importer
                .objects
                .iter()
                .find(|(_, &idx)| idx == i as i32)
                .map(|(&id, _)| id);
            let Some(geometry_id) = geometry_id else {
                return Err(SlicingError::runtime("Unable to find object geometry"));
            };
            if !importer.geometries.contains_key(&geometry_id) {
                return Err(SlicingError::runtime("Unable to find object geometry"));
            }
            let tri_count = importer.geometries[&geometry_id].triangles.len();
            let volumes = vec![VolumeMetadata {
                first_triangle_id: 0,
                last_triangle_id: tri_count as u32 - 1,
                metadata: Vec::new(),
                mesh_stats: RepairedMeshErrors::default(),
            }];
            while model.objects[i].instances.len() > 1 {
                let source = model.objects[i].clone();
                let new_idx = model.add_object_from(&source);
                model.objects[new_idx].clear_instances();
                let last = model.objects[i].instances.last().unwrap().clone();
                model.objects[new_idx].add_instance_from(&last);
                model.objects[i].delete_last_instance();
                let geometry = importer.geometries[&geometry_id].clone();
                generate_volumes(
                    &mut importer,
                    model,
                    new_idx,
                    &geometry,
                    &volumes,
                    config_substitutions,
                )?;
            }
        }
    }

    // Fold the per-object metadata and the geometry into volumes.
    let object_ids: Vec<(i32, i32)> = importer.objects.iter().map(|(&k, &v)| (k, v)).collect();
    for (object_id, model_object_idx) in object_ids {
        if model_object_idx >= model.objects.len() as i32 {
            return Err(SlicingError::runtime("Unable to find object"));
        }
        let model_object_idx = model_object_idx as usize;
        let Some(geometry) = importer.geometries.get(&object_id).cloned() else {
            return Err(SlicingError::runtime("Unable to find object geometry"));
        };

        // Both maps are indexed by a 1-based model object index.
        if let Some(profile) = importer
            .layer_heights_profiles
            .remove(&(model_object_idx as i32 + 1))
        {
            model.objects[model_object_idx].layer_height_profile.set(profile);
        }
        if let Some(ranges) = importer
            .layer_config_ranges
            .remove(&(model_object_idx as i32 + 1))
        {
            model.objects[model_object_idx].layer_config_ranges = ranges;
        }

        let volumes = match importer.objects_metadata.get(&object_id).cloned() {
            Some(obj_metadata) => {
                // Config data found: this model was saved by Slic3r PE.
                for (key, value) in &obj_metadata.metadata {
                    if key == "name" {
                        model.objects[model_object_idx].name = value.clone();
                    } else {
                        model.objects[model_object_idx].config.set_deserialize(
                            key,
                            value,
                            config_substitutions,
                        );
                    }
                }
                obj_metadata.volumes
            }
            None => {
                // No config data: add the entire geometry as a single volume.
                vec![VolumeMetadata {
                    first_triangle_id: 0,
                    last_triangle_id: geometry.triangles.len().saturating_sub(1) as u32,
                    metadata: Vec::new(),
                    mesh_stats: RepairedMeshErrors::default(),
                }]
            }
        };

        generate_volumes(
            &mut importer,
            model,
            model_object_idx,
            &geometry,
            &volumes,
            config_substitutions,
        )?;
    }

    // Record where each volume came from.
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

    // BBS: one object per instance.
    let object_size = model.objects.len();
    for obj_index in 0..object_size {
        while model.objects[obj_index].instances.len() > 1 {
            let source = model.objects[obj_index].clone();
            let new_idx = model.add_object_from(&source);
            model.objects[new_idx].clear_instances();
            let last = model.objects[obj_index].instances.last().unwrap().clone();
            model.objects[new_idx].add_instance_from(&last);
            model.objects[obj_index].delete_last_instance();
        }
    }

    Ok(())
}

// ---------------------------------------------------------------------------
// 3D/3dmodel.model
// ---------------------------------------------------------------------------

/// `_3MF_Importer::_extract_model_from_archive()` plus the whole SAX handler pair
/// `_handle_start_model_xml_element` / `_handle_end_model_xml_element`.
fn extract_model_from_archive(
    importer: &mut Importer,
    model: &mut Model,
    buffer: &[u8],
) -> Result<(), SlicingError> {
    if buffer.is_empty() {
        importer.add_error("Found invalid size");
        return Err(SlicingError::runtime("Archive does not contain a valid model"));
    }
    let text = String::from_utf8_lossy(buffer).into_owned();
    let mut reader = quick_xml::Reader::from_str(&text);
    reader.config_mut().trim_text(true);

    // `_3MF_Importer::CurrentObject`.
    let mut curr_object_id: i32 = -1;
    let mut curr_object_model_idx: i32 = -1;
    let mut curr_object_alive = false;
    let mut curr_geometry = Geometry::default();
    let mut curr_components: Vec<Component> = Vec::new();
    // `m_curr_metadata_name` / `m_curr_characters`.
    let mut curr_metadata_name = String::new();
    let mut curr_characters = String::new();

    loop {
        let event = reader
            .read_event()
            .map_err(|e| SlicingError::runtime(format!("Error parsing the model file: {e}")))?;
        match event {
            Event::Start(ref e) | Event::Empty(ref e) => {
                let empty = matches!(event, Event::Empty(_));
                match e.name().as_ref() {
                    b"model" => {
                        importer.unit_factor = unit_factor(&attr_string(e, b"unit"));
                    }
                    b"object" => {
                        // Reset the current object.
                        curr_object_id = -1;
                        curr_object_model_idx = -1;
                        curr_object_alive = false;
                        curr_geometry = Geometry::default();
                        curr_components.clear();
                        if is_valid_object_type(&attr_string(e, b"type")) {
                            curr_object_model_idx = model.objects.len() as i32;
                            let idx = model.add_object();
                            curr_object_alive = true;
                            let mut name = attr_string(e, b"name");
                            if name.is_empty() {
                                name = format!("{}_{}", importer.name, model.objects.len());
                            }
                            model.objects[idx].name = name;
                            curr_object_id = attr_int(e, b"id");
                        }
                    }
                    b"mesh" => {
                        curr_geometry = Geometry::default();
                    }
                    b"vertices" => {
                        curr_geometry.vertices.clear();
                    }
                    b"vertex" => {
                        // Missing values are zero.
                        curr_geometry.vertices.push(Vertex::new(
                            importer.unit_factor * attr_float(e, b"x"),
                            importer.unit_factor * attr_float(e, b"y"),
                            importer.unit_factor * attr_float(e, b"z"),
                        ));
                    }
                    b"triangles" => {
                        curr_geometry.triangles.clear();
                    }
                    b"triangle" => {
                        curr_geometry.triangles.push([
                            attr_int(e, b"v1"),
                            attr_int(e, b"v2"),
                            attr_int(e, b"v3"),
                        ]);
                    }
                    b"components" => {
                        curr_components.clear();
                    }
                    b"component" => {
                        let object_id = attr_int(e, b"objectid");
                        let transform = transform_from_3mf_specs_string(&attr_string(e, b"transform"));
                        if !importer.objects.contains_key(&object_id)
                            && !importer.objects_aliases.contains_key(&object_id)
                        {
                            importer.add_error("Found component with invalid object id");
                            return Err(SlicingError::runtime("Found component with invalid object id"));
                        }
                        curr_components.push(Component { object_id, transform });
                    }
                    b"item" => {
                        let object_id = attr_int(e, b"objectid");
                        let transform = transform_from_3mf_specs_string(&attr_string(e, b"transform"));
                        let printable = attr_bool(e, b"printable");
                        create_object_instance(importer, model, object_id, &transform, printable, 1)?;
                    }
                    b"metadata" => {
                        curr_characters.clear();
                        let name = attr_string(e, b"name");
                        if !name.is_empty() {
                            curr_metadata_name = name;
                        }
                        if empty {
                            handle_end_metadata(importer, &curr_metadata_name, &curr_characters)?;
                        }
                    }
                    _ => {}
                }
                if empty {
                    // `</object>` semantics for a self-closing `<object/>`.
                    if e.name().as_ref() == b"object" {
                        handle_end_object(
                            importer,
                            model,
                            curr_object_id,
                            curr_object_model_idx,
                            curr_object_alive,
                            &mut curr_geometry,
                            &curr_components,
                        )?;
                        curr_object_alive = false;
                    }
                }
            }
            Event::End(ref e) => match e.name().as_ref() {
                b"object" => {
                    handle_end_object(
                        importer,
                        model,
                        curr_object_id,
                        curr_object_model_idx,
                        curr_object_alive,
                        &mut curr_geometry,
                        &curr_components,
                    )?;
                    curr_object_alive = false;
                }
                b"metadata" => {
                    handle_end_metadata(importer, &curr_metadata_name, &curr_characters)?;
                }
                b"model" => {
                    handle_end_model(importer, model)?;
                }
                _ => {}
            },
            Event::Text(ref e) => {
                // `_handle_model_xml_characters`: accumulate into `m_curr_characters`.
                curr_characters.push_str(
                    &e.xml_content(quick_xml::XmlVersion::Implicit1_0)
                        .unwrap_or_default(),
                );
            }
            Event::Eof => break,
            _ => {}
        }
    }
    Ok(())
}

/// `_3MF_Importer::_handle_end_object()`.
fn handle_end_object(
    importer: &mut Importer,
    model: &mut Model,
    curr_object_id: i32,
    curr_object_model_idx: i32,
    curr_object_alive: bool,
    curr_geometry: &mut Geometry,
    curr_components: &[Component],
) -> Result<(), SlicingError> {
    if !curr_object_alive {
        return Ok(());
    }
    if curr_geometry.is_empty() {
        // No geometry defined: remove the object from the model again.
        model.delete_object(curr_object_model_idx as usize);
        if curr_components.is_empty() {
            // No components either -> an invalid object.
            importer.objects.remove(&curr_object_id);
            importer.objects_aliases.remove(&curr_object_id);
        } else {
            importer
                .objects_aliases
                .insert(curr_object_id, curr_components.to_vec());
        }
    } else {
        importer
            .geometries
            .insert(curr_object_id, std::mem::take(curr_geometry));
        if importer.objects.contains_key(&curr_object_id) {
            importer.add_error("Found object with duplicate id");
            return Err(SlicingError::runtime("Found object with duplicate id"));
        }
        importer.objects.insert(curr_object_id, curr_object_model_idx);
        // Aliases itself.
        importer.objects_aliases.insert(
            curr_object_id,
            vec![Component {
                object_id: curr_object_id,
                transform: Transform3d::identity(),
            }],
        );
    }
    Ok(())
}

/// `_3MF_Importer::_handle_end_metadata()`. The three painting-version gates are not ported
/// with the painting data; the `Application` generator semver is not parsed either (it only
/// selects the PrusaSlicer 2.4.0-alpha2 vertex compaction workaround).
fn handle_end_metadata(
    importer: &mut Importer,
    curr_metadata_name: &str,
    curr_characters: &str,
) -> Result<(), SlicingError> {
    if curr_metadata_name == SLIC3RPE_3MF_VERSION {
        importer.version = parse_i32_prefix(curr_characters).max(0) as u32;
        if importer.check_version && importer.version > VERSION_3MF_COMPATIBLE {
            return Err(SlicingError::runtime(
                "The selected 3mf file has been saved with a newer version of Slic3r and is not compatible.",
            ));
        }
    }
    Ok(())
}

/// `_3MF_Importer::_handle_end_model()`.
fn handle_end_model(importer: &mut Importer, model: &mut Model) -> Result<(), SlicingError> {
    // Delete all non-built or non-instanced objects. Upstream deletes by pointer while
    // iterating `m_objects`, which leaves the surviving indices in `m_objects` stale; the
    // port collects the indices first and renumbers `m_objects` afterwards so the map stays
    // usable, which is what the code that follows assumes.
    let mut to_delete: Vec<usize> = Vec::new();
    for &idx in importer.objects.values() {
        if idx < 0 || idx >= model.objects.len() as i32 {
            importer.add_error("Unable to find object");
            return Err(SlicingError::runtime("Unable to find object"));
        }
        if model.objects[idx as usize].instances.is_empty() {
            to_delete.push(idx as usize);
        }
    }
    to_delete.sort_unstable();
    to_delete.dedup();
    for &idx in to_delete.iter().rev() {
        model.delete_object(idx);
    }
    if !to_delete.is_empty() {
        importer
            .objects
            .retain(|_, idx| !to_delete.contains(&(*idx as usize)));
        for idx in importer.objects.values_mut() {
            let shift = to_delete.iter().filter(|&&d| d < *idx as usize).count();
            *idx -= shift as i32;
        }
        // The pending instances point at the model objects by index too.
        importer.instances.retain(|i| !to_delete.contains(&i.object_idx));
        for inst in importer.instances.iter_mut() {
            inst.object_idx -= to_delete.iter().filter(|&&d| d < inst.object_idx).count();
        }
    }

    if importer.version == 0 {
        // Not produced by Slic3r PE and a single object: name it after the file.
        if model.objects.len() == 1 {
            model.objects[0].name = importer.name.clone();
        }
    }

    // Apply the instances' matrices.
    for instance in importer.instances.iter() {
        let t = Transformation::from_transform(instance.transform);
        // `_apply_transform`: an invalid (zero) scale is dropped.
        let scale = crate::model::transformation_get_scaling_factor(&t);
        if scale.x == 0.0 || scale.y == 0.0 || scale.z == 0.0 {
            continue;
        }
        model.objects[instance.object_idx].instances[instance.instance_idx].set_transformation(t);
    }
    Ok(())
}

/// `_3MF_Importer::_create_object_instance()`.
fn create_object_instance(
    importer: &mut Importer,
    model: &mut Model,
    object_id: i32,
    transform: &Transform3d,
    printable: bool,
    recur_counter: u32,
) -> Result<(), SlicingError> {
    // Escape from circular aliasing.
    if recur_counter > MAX_RECURSIONS {
        importer.add_error("Too many recursions");
        return Err(SlicingError::runtime("Too many recursions"));
    }
    let Some(aliases) = importer.objects_aliases.get(&object_id).cloned() else {
        importer.add_error("Found item with invalid object id");
        return Err(SlicingError::runtime("Found item with invalid object id"));
    };

    if aliases.len() == 1 && aliases[0].object_id == object_id {
        // Aliasing itself.
        let Some(&model_object_idx) = importer.objects.get(&object_id) else {
            importer.add_error("Found invalid object");
            return Err(SlicingError::runtime("Found invalid object"));
        };
        if model_object_idx == -1 {
            importer.add_error("Found invalid object");
            return Err(SlicingError::runtime("Found invalid object"));
        }
        let object_idx = model_object_idx as usize;
        let instance_idx = model.objects[object_idx].add_instance();
        model.objects[object_idx].instances[instance_idx].printable = printable;
        importer.instances.push(PendingInstance {
            object_idx,
            instance_idx,
            transform: *transform,
        });
    } else {
        // Recursively process the nested components.
        for component in aliases {
            create_object_instance(
                importer,
                model,
                component.object_id,
                &(*transform * component.transform),
                printable,
                recur_counter + 1,
            )?;
        }
    }
    Ok(())
}

/// `_3MF_Importer::_generate_volumes()`.
fn generate_volumes(
    importer: &mut Importer,
    model: &mut Model,
    object_idx: usize,
    geometry: &Geometry,
    volumes: &[VolumeMetadata],
    config_substitutions: &mut ConfigSubstitutionContext,
) -> Result<(), SlicingError> {
    if !model.objects[object_idx].volumes.is_empty() {
        importer.add_error("Found invalid volumes count");
        return Err(SlicingError::runtime("Found invalid volumes count"));
    }

    let geo_tri_count = geometry.triangles.len() as u32;
    let mut renamed_volumes_count = 0usize;

    for volume_data in volumes {
        if geo_tri_count <= volume_data.first_triangle_id
            || geo_tri_count <= volume_data.last_triangle_id
            || volume_data.last_triangle_id < volume_data.first_triangle_id
        {
            importer.add_error("Found invalid triangle id");
            return Err(SlicingError::runtime("Found invalid triangle id"));
        }

        // Extract the volume transformation from the volume's metadata, if present.
        //
        // `MATRIX_KEY` is **not** the 3MF `transform` attribute: upstream parses it with
        // `Slic3r::Geometry::transform3d_from_string` (`3mf.cpp:2096`, `Geometry.cpp:731`),
        // which wants **16** space-separated numbers in row-major order, while
        // [`transform_from_3mf_specs_string`] is the 12-number column-major `transform`
        // attribute. Handing a `matrix` string to the latter silently returns the identity,
        // so a PrusaSlicer-family volume's local matrix was being dropped. The 16-number
        // parser lives next to the other BBS/Prusa string readers in
        // [`crate::format::bbs_3mf`], which pins both directions.
        let mut volume_matrix_to_object = Transform3d::identity();
        let mut has_transform = false;
        for (key, value) in &volume_data.metadata {
            if key == MATRIX_KEY {
                volume_matrix_to_object = crate::format::bbs_3mf::transform3d_from_string(value);
                has_transform = !is_approx_identity(&volume_matrix_to_object, 1e-10);
                break;
            }
        }

        // Split this volume out of the imported geometry.
        let mut indices: Vec<[i32; 3]> = geometry.triangles
            [volume_data.first_triangle_id as usize..=volume_data.last_triangle_id as usize]
            .to_vec();
        if indices.is_empty() {
            importer.add_error("An empty triangle mesh found");
            return Err(SlicingError::runtime("An empty triangle mesh found"));
        }

        let mut min_id = indices[0][0];
        let mut max_id = min_id;
        for face in &indices {
            for &tri_id in face {
                if tri_id < 0 || tri_id >= geometry.vertices.len() as i32 {
                    importer.add_error("Found invalid vertex id");
                    return Err(SlicingError::runtime("Found invalid vertex id"));
                }
                min_id = min_id.min(tri_id);
                max_id = max_id.max(tri_id);
            }
        }
        let vertices = geometry.vertices[min_id as usize..=max_id as usize].to_vec();
        // Rebase the indices onto the extracted vertex list.
        for face in indices.iter_mut() {
            for tri_id in face.iter_mut() {
                *tri_id -= min_id;
            }
        }

        let its = IndexedTriangleSet::new(indices, vertices);
        let mut triangle_mesh = TriangleMesh::from_its_repaired(its, volume_data.mesh_stats);

        if importer.version == 0 {
            // Not produced by Slic3r PE: with a single instance, bake the transformation
            // into the geometry so that "reload from disk" keeps working.
            if model.objects[object_idx].instances.len() == 1 {
                let m = *model.objects[object_idx].instances[0].get_matrix();
                triangle_mesh.transform(&m, false);
                model.objects[object_idx].instances[0].set_transformation(Transformation::new());
            }
        }
        if triangle_mesh.volume() < 0.0 {
            triangle_mesh.flip_triangles();
        }

        let volume_idx = model.objects[object_idx].add_volume(triangle_mesh, true);
        if has_transform {
            model.objects[object_idx].volumes[volume_idx].source.transform =
                Transformation::from_transform(volume_matrix_to_object);
        }

        // Apply the remaining volume metadata.
        let object_name = model.objects[object_idx].name.clone();
        let volume = &mut model.objects[object_idx].volumes[volume_idx];
        for (key, value) in &volume_data.metadata {
            match key.as_str() {
                NAME_KEY => volume.name = value.clone(),
                MODIFIER_KEY if value == "1" => volume.set_type(ModelVolumeType::ParameterModifier),
                VOLUME_TYPE_KEY => volume.set_type(type_from_string_prusa(value)),
                SOURCE_FILE_KEY => volume.source.input_file = value.clone(),
                SOURCE_OBJECT_ID_KEY => volume.source.object_idx = parse_i32_prefix(value),
                SOURCE_VOLUME_ID_KEY => volume.source.volume_idx = parse_i32_prefix(value),
                SOURCE_OFFSET_X_KEY => volume.source.mesh_offset.x = parse_f64_prefix(value),
                SOURCE_OFFSET_Y_KEY => volume.source.mesh_offset.y = parse_f64_prefix(value),
                SOURCE_OFFSET_Z_KEY => volume.source.mesh_offset.z = parse_f64_prefix(value),
                SOURCE_IN_INCHES => volume.source.is_converted_from_inches = value == "1",
                SOURCE_IN_METERS => volume.source.is_converted_from_meters = value == "1",
                MATRIX_KEY | MODIFIER_KEY => {}
                _ => volume.config.set_deserialize(key, value, config_substitutions),
            }
        }

        // This may happen for 3MFs saved by third-party software.
        if volume.name.is_empty() {
            volume.name = object_name;
            if renamed_volumes_count > 0 {
                volume.name += &format!("_{}", renamed_volumes_count + 1);
            }
            renamed_volumes_count += 1;
        }
    }

    Ok(())
}

/// `Transform3d::isApprox(Transform3d::Identity(), prec)`.
/// `transform.isApprox(Transform3d::Identity(), prec)`: Eigen's `isApprox` on the whole 4x4
/// matrix, which is **relative**, not element-wise —
/// `(a - b).squaredNorm() <= prec² · min(a.squaredNorm(), b.squaredNorm())`. The bottom row
/// `0 0 0 1` takes part in both norms.
fn is_approx_identity(t: &Transform3d, prec: f64) -> bool {
    let a = t.matrix();
    let identity = Transform3d::identity().matrix();
    let mut diff_sq = 0.0;
    let mut a_sq = 0.0;
    let mut i_sq = 0.0;
    for r in 0..4 {
        for c in 0..4 {
            let d = a[r][c] - identity[r][c];
            diff_sq += d * d;
            a_sq += a[r][c] * a[r][c];
            i_sq += identity[r][c] * identity[r][c];
        }
    }
    diff_sq <= prec * prec * a_sq.min(i_sq)
}

// ---------------------------------------------------------------------------
// Metadata/Slic3r_PE_model.config
// ---------------------------------------------------------------------------

/// `_3MF_Importer::_extract_model_config_from_archive()` plus its SAX handler pair.
fn extract_model_config_from_archive(importer: &mut Importer, buffer: &[u8]) -> Result<(), SlicingError> {
    if buffer.is_empty() {
        importer.add_error("Found invalid size");
        return Err(SlicingError::runtime(
            "Archive does not contain a valid model config",
        ));
    }
    let text = String::from_utf8_lossy(buffer).into_owned();
    let mut reader = quick_xml::Reader::from_str(&text);
    reader.config_mut().trim_text(true);

    // `_3MF_Importer::CurrentConfig`.
    let mut curr_object_id = 0i32;
    let mut curr_volume_id = 0i32;

    loop {
        let event = reader
            .read_event()
            .map_err(|e| SlicingError::runtime(format!("Error parsing the model config file: {e}")))?;
        match event {
            Event::Start(ref e) | Event::Empty(ref e) => match e.name().as_ref() {
                b"object" => {
                    let object_id = attr_int(e, b"id");
                    if importer.objects_metadata.contains_key(&object_id) {
                        importer.add_error("Found duplicated object id");
                        return Err(SlicingError::runtime("Found duplicated object id"));
                    }
                    importer
                        .objects_metadata
                        .insert(object_id, ObjectMetadata::default());
                    curr_object_id = object_id;
                }
                b"volume" => {
                    let Some(object) = importer.objects_metadata.get_mut(&curr_object_id) else {
                        importer.add_error("Cannot assign volume to a valid object");
                        return Err(SlicingError::runtime("Cannot assign volume to a valid object"));
                    };
                    curr_volume_id = object.volumes.len() as i32;
                    object.volumes.push(VolumeMetadata {
                        first_triangle_id: attr_int(e, b"firstid") as u32,
                        last_triangle_id: attr_int(e, b"lastid") as u32,
                        metadata: Vec::new(),
                        mesh_stats: RepairedMeshErrors::default(),
                    });
                }
                b"mesh" => {
                    let stats = RepairedMeshErrors {
                        edges_fixed: attr_int(e, b"edges_fixed"),
                        degenerate_facets: attr_int(e, b"degenerate_facets"),
                        facets_removed: attr_int(e, b"facets_removed"),
                        facets_reversed: attr_int(e, b"facets_reversed"),
                        backwards_edges: attr_int(e, b"backwards_edges"),
                    };
                    let Some(object) = importer.objects_metadata.get_mut(&curr_object_id) else {
                        importer.add_error("Cannot assign volume mesh to a valid object");
                        return Err(SlicingError::runtime(
                            "Cannot assign volume mesh to a valid object",
                        ));
                    };
                    let Some(volume) = object.volumes.last_mut() else {
                        importer.add_error("Cannot assign mesh to a valid olume");
                        return Err(SlicingError::runtime("Cannot assign mesh to a valid olume"));
                    };
                    volume.mesh_stats = stats;
                }
                b"metadata" => {
                    let ty = attr_string(e, b"type");
                    let key = attr_string(e, b"key");
                    let value = attr_string(e, b"value");
                    // Filter down to the Prusa model config keys.
                    if !VALID_CONFIG_KEYS.contains(&key.as_str()) {
                        continue;
                    }
                    let Some(object) = importer.objects_metadata.get_mut(&curr_object_id) else {
                        importer.add_error("Cannot assign metadata to valid object id");
                        return Err(SlicingError::runtime("Cannot assign metadata to valid object id"));
                    };
                    if ty == "object" {
                        object.metadata.push((key, value));
                    } else if ty == "volume" {
                        if (curr_volume_id as usize) < object.volumes.len() {
                            object.volumes[curr_volume_id as usize]
                                .metadata
                                .push((key, value));
                        }
                    } else {
                        importer.add_error("Found invalid metadata type");
                        return Err(SlicingError::runtime("Found invalid metadata type"));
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

// ---------------------------------------------------------------------------
// Metadata/Slic3r_PE.config
// ---------------------------------------------------------------------------

/// `_3MF_Importer::_extract_print_config_from_archive()`.
///
/// The config is stored as G-code comments, one `; key = value` per line; upstream calls
/// `ConfigBase::load_from_gcode_string_legacy`, which is not ported, so the (very small)
/// line format is handled here. `; generated by …` header lines and anything without an `=`
/// are skipped, exactly as the legacy loader does.
fn extract_print_config_from_archive(
    config: &mut DynamicPrintConfig,
    config_substitutions: &mut ConfigSubstitutionContext,
    buffer: &[u8],
) {
    let text = String::from_utf8_lossy(buffer);
    for line in text.lines() {
        let line = line.trim();
        let Some(rest) = line.strip_prefix(';') else {
            continue;
        };
        let rest = rest.trim_start();
        let Some(eq) = rest.find('=') else {
            continue;
        };
        let key = rest[..eq].trim();
        let value = rest[eq + 1..].trim();
        if key.is_empty() || key.contains(' ') {
            continue;
        }
        config.set_deserialize_nothrow(key, value, config_substitutions, false);
    }
}

// ---------------------------------------------------------------------------
// Metadata/Slic3r_PE_layer_heights_profile.txt
// ---------------------------------------------------------------------------

/// `_3MF_Importer::_extract_layer_heights_profile_config_from_archive()`.
///
/// One line per object: `object_id=<1-based index>|<z>;<height>;<z>;<height>…`. A profile with
/// four or fewer entries, or an odd number of them, is rejected.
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
// Metadata/Prusa_Slicer_layer_config_ranges.xml
// ---------------------------------------------------------------------------

/// `_3MF_Importer::_extract_layer_config_ranges_from_archive()`.
///
/// `<objects><object id="1"><range min_z=".." max_z=".."><option opt_key="..">value</option>
/// …</range>…</object>…</objects>`, read with `boost::property_tree` upstream.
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
                    obj_idx = {
                        let raw = attr_string(e, b"id");
                        if raw.is_empty() {
                            -1
                        } else {
                            parse_i32_prefix(&raw)
                        }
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
                        match importer.layer_config_ranges.entry(obj_idx) {
                            std::collections::btree_map::Entry::Occupied(_) => {
                                importer.add_error("Found duplicated layer config range");
                            }
                            std::collections::btree_map::Entry::Vacant(slot) => {
                                slot.insert(std::mem::take(&mut config_ranges));
                            }
                        }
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
// A minimal writer, for tests
// ---------------------------------------------------------------------------

/// Writes the smallest well-formed 3MF that [`load_3mf`] accepts: `3D/3dmodel.model` with one
/// object per mesh and one build item per instance.
///
/// This is **not** a port of `_3MF_Exporter` (writing is out of scope); it exists so the
/// reader can be round-tripped without vendoring a binary fixture. It emits no
/// `[Content_Types].xml` / `_rels/.rels`, which the reader does not look at.
#[cfg(test)]
fn store_minimal_3mf(path: &Path, meshes: &[(&TriangleMesh, Transform3d)]) -> std::io::Result<()> {
    use std::io::Write as _;

    let mut xml = String::new();
    xml.push_str("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
    xml.push_str("<model unit=\"millimeter\" xml:lang=\"en-US\">\n <resources>\n");
    for (i, (mesh, _)) in meshes.iter().enumerate() {
        xml.push_str(&format!(
            "  <object id=\"{}\" type=\"model\">\n   <mesh>\n    <vertices>\n",
            i + 1
        ));
        for v in &mesh.its.vertices {
            xml.push_str(&format!(
                "     <vertex x=\"{}\" y=\"{}\" z=\"{}\"/>\n",
                v.x, v.y, v.z
            ));
        }
        xml.push_str("    </vertices>\n    <triangles>\n");
        for t in &mesh.its.indices {
            xml.push_str(&format!(
                "     <triangle v1=\"{}\" v2=\"{}\" v3=\"{}\"/>\n",
                t[0], t[1], t[2]
            ));
        }
        xml.push_str("    </triangles>\n   </mesh>\n  </object>\n");
    }
    xml.push_str(" </resources>\n <build>\n");
    for (i, (_, trafo)) in meshes.iter().enumerate() {
        let m = &trafo.linear.m;
        let t = trafo.translation;
        // 3MF stores the matrix 4x3, column by column.
        xml.push_str(&format!(
            "  <item objectid=\"{}\" transform=\"{} {} {} {} {} {} {} {} {} {} {} {}\"/>\n",
            i + 1,
            m[0][0],
            m[1][0],
            m[2][0],
            m[0][1],
            m[1][1],
            m[2][1],
            m[0][2],
            m[1][2],
            m[2][2],
            t.x,
            t.y,
            t.z,
        ));
    }
    xml.push_str(" </build>\n</model>\n");

    let file = std::fs::File::create(path)?;
    let mut zw = zip::ZipWriter::new(file);
    let options: zip::write::FileOptions<'_, ()> =
        zip::write::FileOptions::default().compression_method(zip::CompressionMethod::Deflated);
    zw.start_file("3D/3dmodel.model", options)?;
    zw.write_all(xml.as_bytes())?;
    zw.finish()?;
    Ok(())
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::ForwardCompatibilitySubstitutionRule;
    use crate::model::LoadStrategy;
    use crate::triangle_mesh::its_make_cube;

    fn scratch(name: &str) -> std::path::PathBuf {
        let mut p = std::env::temp_dir();
        p.push(format!("slic3d_engine_3mf_{name}"));
        p
    }

    fn subs() -> ConfigSubstitutionContext {
        ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::EnableSilent)
    }

    #[test]
    fn unit_factors_match_the_spec_table() {
        assert_eq!(unit_factor("micron"), 0.001);
        assert_eq!(unit_factor("centimeter"), 10.0);
        assert_eq!(unit_factor("inch"), 25.4);
        assert_eq!(unit_factor("foot"), 304.8);
        assert_eq!(unit_factor("meter"), 1000.0);
        assert_eq!(unit_factor("millimeter"), 1.0);
        // Anything unknown (or absent) defaults to millimetres, per the specification.
        assert_eq!(unit_factor(""), 1.0);
        assert_eq!(unit_factor("furlong"), 1.0);
    }

    /// The 3MF core spec stores a 4x3 matrix in column-major order; upstream transposes it
    /// while reading. Anything that is not exactly 12 numbers yields the identity.
    /// The `matrix` metadata of a `<volume>` and the `transform` attribute of a
    /// `<component>` / `<item>` are two different strings with two different parsers, and
    /// each parser rejects the other's string by returning the identity — which is how a
    /// PrusaSlicer-family volume's local matrix came to be silently dropped.
    ///
    /// `matrix` is 16 numbers, row major (`3mf.cpp:3133` writes `matrix(r, c)` for
    /// `r, c in 0..4`; `Geometry.cpp:731` reads them back the same way). `transform` is 12
    /// numbers, column major (the 3MF specification's 4x3).
    #[test]
    fn the_volume_matrix_metadata_is_the_sixteen_number_row_major_form() {
        // A 90 degrees rotation about Z followed by a translation, so the test tells row
        // major from column major in the linear part as well as in the translation.
        let matrix_str = "0 -1 0 1 1 0 0 2 0 0 1 3 0 0 0 1";
        let t = crate::format::bbs_3mf::transform3d_from_string(matrix_str);
        assert_eq!(t.linear.row(0), Vec3d::new(0.0, -1.0, 0.0));
        assert_eq!(t.linear.row(1), Vec3d::new(1.0, 0.0, 0.0));
        assert_eq!(t.linear.row(2), Vec3d::new(0.0, 0.0, 1.0));
        assert_eq!(t.translation, Vec3d::new(1.0, 2.0, 3.0));

        // The 12-number parser does not understand it, and returns the identity.
        assert_eq!(
            transform_from_3mf_specs_string(matrix_str),
            Transform3d::identity()
        );
        // Nor the other way round: a `transform` attribute is not a `matrix` metadata.
        assert_eq!(
            crate::format::bbs_3mf::transform3d_from_string("1 0 0 0 1 0 0 0 1 10 20 30"),
            Transform3d::identity()
        );
    }

    /// `has_transform` comes from `volume_matrix_to_object.isApprox(Identity, 1e-10)`, and
    /// Eigen's `isApprox` is **relative**: it compares squared norms, so the tolerance on a
    /// single element is `prec * sqrt(min(a², i²))`, i.e. `2e-10` against the 4x4 identity —
    /// not the `1e-10` an element-wise comparison would use.
    #[test]
    fn is_approx_identity_is_eigens_relative_comparison() {
        let with = |d: f64| {
            let mut t = Transform3d::identity();
            t.translation.x = d;
            t
        };
        assert!(is_approx_identity(&Transform3d::identity(), 1e-10));
        // Inside the relative tolerance, outside an element-wise 1e-10 one.
        assert!(is_approx_identity(&with(1.5e-10), 1e-10));
        assert!(!is_approx_identity(&with(2.5e-10), 1e-10));
        assert!(!is_approx_identity(&with(1e-8), 1e-10));
    }

    #[test]
    fn transform_from_3mf_specs_string_transposes_and_falls_back() {
        let t = transform_from_3mf_specs_string("1 0 0 0 1 0 0 0 1 10 20 30");
        assert_eq!(t.linear, Matrix3d::identity());
        assert_eq!(t.translation, Vec3d::new(10.0, 20.0, 30.0));

        // A 90 degree rotation about Z: columns (0,1,0), (-1,0,0), (0,0,1).
        let t = transform_from_3mf_specs_string("0 1 0 -1 0 0 0 0 1 0 0 0");
        let v = t.apply(Vec3d::new(1.0, 0.0, 0.0));
        assert!((v.x - 0.0).abs() < 1e-12 && (v.y - 1.0).abs() < 1e-12);

        assert_eq!(transform_from_3mf_specs_string(""), Transform3d::identity());
        assert_eq!(transform_from_3mf_specs_string("1 2 3"), Transform3d::identity());
    }

    /// Upstream quirk: `get_attribute_value_bool` returns `true` when the attribute is
    /// missing, so a `<item>` without `printable` is printable.
    #[test]
    fn build_item_without_printable_defaults_to_printable() {
        let path = scratch("printable.3mf");
        let mesh = TriangleMesh::from_its(its_make_cube(10.0, 10.0, 10.0));
        store_minimal_3mf(&path, &[(&mesh, Transform3d::identity())]).unwrap();

        let mut model = Model::new();
        let mut cfg = DynamicPrintConfig::new();
        load_3mf(&path, &mut cfg, &mut subs(), &mut model, true).unwrap();
        assert_eq!(model.objects.len(), 1);
        assert_eq!(model.objects[0].instances.len(), 1);
        assert!(model.objects[0].instances[0].printable);
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn round_trip_a_single_cube() {
        let path = scratch("cube.3mf");
        let mesh = TriangleMesh::from_its(its_make_cube(20.0, 20.0, 20.0));
        store_minimal_3mf(&path, &[(&mesh, Transform3d::identity())]).unwrap();

        let mut model = Model::new();
        let mut cfg = DynamicPrintConfig::new();
        load_3mf(&path, &mut cfg, &mut subs(), &mut model, true).unwrap();

        assert_eq!(model.objects.len(), 1);
        assert_eq!(model.objects[0].volumes.len(), 1);
        assert_eq!(model.objects[0].volumes[0].mesh().facets_count(), 12);
        // No `Version3mf` metadata -> version 0 -> the object is named after the file stem.
        assert_eq!(model.objects[0].name, "slic3d_engine_3mf_cube");
        let bb = model.objects[0].bounding_box_exact();
        assert!((bb.size().x - 20.0).abs() < 1e-4, "{bb:?}");
        assert!((bb.size().z - 20.0).abs() < 1e-4, "{bb:?}");
        assert!(bb.min.z.abs() < 1e-4, "{bb:?}");
        let _ = std::fs::remove_file(&path);
    }

    /// Adapted from `tests/libslic3r/test_3mf.cpp`, "Export+Import geometry to/from 3mf file
    /// cycle": a model with a generic (rotated, scaled, mirrored, translated) instance
    /// transformation keeps its world vertex coordinates across a write/read cycle.
    ///
    /// Upstream writes with `store_3mf`, which is not ported; the minimal writer here does
    /// what the exporter does for geometry — object-space vertices plus the instance matrix
    /// on the build item — which is what makes the coordinates survive.
    #[test]
    fn world_vertex_coordinates_survive_a_write_read_cycle() {
        use crate::geometry::{assemble_transform, deg2rad};

        let path = scratch("world_coords.3mf");
        let mut src = Model::new();
        src.add_object_with_mesh(
            "prusa",
            "prusa.stl",
            TriangleMesh::from_its(its_make_cube(20.0, 30.0, 40.0)),
        );
        src.add_default_instances();
        src.objects[0].instances[0].set_transformation(Transformation::from_transform(assemble_transform(
            Vec3d::new(5.0, 10.0, 0.0),
            Vec3d::new(deg2rad(12.0), deg2rad(13.0), deg2rad(14.0)),
            Vec3d::new(0.9, 0.8, 0.7),
            Vec3d::new(1.0, -1.0, -1.0),
        )));

        let raw = src.objects[0].raw_mesh();
        let instance_matrix = *src.objects[0].instances[0].get_matrix();
        store_minimal_3mf(&path, &[(&raw, instance_matrix)]).unwrap();

        let mut dst = Model::new();
        let mut cfg = DynamicPrintConfig::new();
        load_3mf(&path, &mut cfg, &mut subs(), &mut dst, false).unwrap();

        let src_mesh = src.mesh();
        let dst_mesh = dst.mesh();
        assert_eq!(src_mesh.its.vertices.len(), dst_mesh.its.vertices.len());
        for (a, b) in src_mesh.its.vertices.iter().zip(dst_mesh.its.vertices.iter()) {
            assert!(
                (a.x - b.x).abs() < 1e-3 && (a.y - b.y).abs() < 1e-3 && (a.z - b.z).abs() < 1e-3,
                "{a:?} vs {b:?}"
            );
        }
        let _ = std::fs::remove_file(&path);
    }

    /// Adapted from `tests/libslic3r/test_3mf.cpp`, "Reading 3mf file": the volume matrix,
    /// the object / volume names and the per-object config in `Slic3r_PE_model.config` are
    /// read back.
    #[test]
    fn model_config_metadata_is_applied() {
        use std::io::{Read as _, Write as _};

        let path = scratch("model_config.3mf");
        let mesh = TriangleMesh::from_its(its_make_cube(8.0, 8.0, 8.0));
        store_minimal_3mf(&path, &[(&mesh, Transform3d::identity())]).unwrap();

        // Append the model config to the archive by rewriting it: the minimal writer only
        // emits the model part.
        {
            let bytes = std::fs::read(&path).unwrap();
            let mut src = zip::ZipArchive::new(std::io::Cursor::new(bytes)).unwrap();
            let mut model_xml = Vec::new();
            src.by_name("3D/3dmodel.model")
                .unwrap()
                .read_to_end(&mut model_xml)
                .unwrap();
            let file = std::fs::File::create(&path).unwrap();
            let mut zw = zip::ZipWriter::new(file);
            let options: zip::write::FileOptions<'_, ()> =
                zip::write::FileOptions::default().compression_method(zip::CompressionMethod::Deflated);
            zw.start_file("3D/3dmodel.model", options).unwrap();
            zw.write_all(&model_xml).unwrap();
            zw.start_file("Metadata/Slic3r_PE_model.config", options).unwrap();
            zw.write_all(
                br#"<?xml version="1.0" encoding="UTF-8"?>
<config>
 <object id="1">
  <metadata type="object" key="name" value="widget"/>
  <metadata type="object" key="extruder" value="3"/>
  <volume firstid="0" lastid="11">
   <metadata type="volume" key="name" value="body"/>
   <metadata type="volume" key="volume_type" value="ModelPart"/>
   <metadata type="volume" key="matrix" value="1 0 0 1 0 1 0 2 0 0 1 3 0 0 0 1"/>
   <mesh edges_fixed="2" degenerate_facets="1" facets_removed="0" facets_reversed="4" backwards_edges="5"/>
  </volume>
 </object>
</config>
"#,
            )
            .unwrap();
            zw.finish().unwrap();
        }

        let mut model = Model::new();
        let mut cfg = DynamicPrintConfig::new();
        load_3mf(&path, &mut cfg, &mut subs(), &mut model, true).unwrap();

        assert_eq!(model.objects.len(), 1);
        assert_eq!(model.objects[0].name, "widget");
        assert_eq!(model.objects[0].config.extruder(), 3);
        assert_eq!(model.objects[0].volumes.len(), 1);
        let volume = &model.objects[0].volumes[0];
        assert_eq!(volume.name, "body");
        assert_eq!(volume.volume_type(), ModelVolumeType::ModelPart);
        // The volume matrix lands in `source.transform`, not in the volume transformation:
        // 3MF version 1 stores the mesh already in object coordinates. The string is the
        // 16-number row-major form `3mf.cpp` writes, so the translation is column 3.
        assert_eq!(volume.source.transform.get_offset(), Vec3d::new(1.0, 2.0, 3.0));
        // The mesh statistics ride along on the `<mesh>` element.
        assert_eq!(volume.mesh().stats().repaired_errors.edges_fixed, 2);
        assert_eq!(volume.mesh().stats().repaired_errors.backwards_edges, 5);
        assert_eq!(volume.get_repaired_errors_count(), 12);
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn round_trip_two_objects_with_build_transforms() {
        let path = scratch("two.3mf");
        let a = TriangleMesh::from_its(its_make_cube(10.0, 10.0, 10.0));
        let b = TriangleMesh::from_its(its_make_cube(4.0, 4.0, 4.0));
        store_minimal_3mf(
            &path,
            &[
                (&a, Transform3d::identity()),
                (&b, Transform3d::from_translation(Vec3d::new(50.0, 0.0, 0.0))),
            ],
        )
        .unwrap();

        let mut model = Model::new();
        let mut cfg = DynamicPrintConfig::new();
        load_3mf(&path, &mut cfg, &mut subs(), &mut model, true).unwrap();

        assert_eq!(model.objects.len(), 2);
        let bb = model.bounding_box_exact();
        assert!((bb.min.x - 0.0).abs() < 1e-4, "{bb:?}");
        assert!((bb.max.x - 54.0).abs() < 1e-4, "{bb:?}");
        let _ = std::fs::remove_file(&path);
    }

    /// `Model::read_from_file` does **not** come here for a `.3mf`: upstream's sends every one
    /// to `load_bbs_3mf` (`Model.cpp:320`), and this port follows. The visible consequence is
    /// that the OPC relationship file is now mandatory, which `store_minimal_3mf` does not
    /// write — so a file this module reads happily is rejected through `read_from_file`.
    ///
    /// `format::bbs_3mf`'s own tests cover the reading; what is pinned here is the routing,
    /// because getting it backwards is exactly the bug `docs/PROJECT_3MF.md` documents.
    #[test]
    fn read_from_file_does_not_come_here_for_a_3mf() {
        let path = scratch("dispatch.3mf");
        let mesh = TriangleMesh::from_its(its_make_cube(6.0, 6.0, 6.0));
        store_minimal_3mf(&path, &[(&mesh, Transform3d::identity())]).unwrap();

        // Directly, this module reads it.
        let mut model = Model::new();
        let mut config = DynamicPrintConfig::new();
        let mut subs1 = subs();
        load_3mf(&path, &mut config, &mut subs1, &mut model, true).unwrap();
        assert_eq!(model.objects.len(), 1);

        // Through `read_from_file` it goes to the BBS importer, which insists on
        // `_rels/.rels` naming the root part, as upstream does.
        let e = Model::read_from_file(&path, None, None, LoadStrategy::add_default_instances()).unwrap_err();
        assert!(format!("{e:?}").contains("_rels/.rels"), "{e:?}");

        // And `read_from_archive`, which is where the `check_3mf_from_prusa` fork lives, sends
        // it to the same place: the minimal writer emits no `Application` metadata.
        let mut config = DynamicPrintConfig::new();
        let mut subs2 = subs();
        let mut plates = Vec::new();
        assert!(Model::read_from_archive(
            &path,
            &mut config,
            &mut subs2,
            LoadStrategy::add_default_instances(),
            &mut plates,
        )
        .is_err());

        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn layer_heights_profile_parsing() {
        let mut importer = Importer::default();
        extract_layer_heights_profile_from_archive(&mut importer, b"object_id=1|0;0.2;5;0.2;10;0.15\n");
        assert_eq!(importer.layer_heights_profiles.get(&1).map(|v| v.len()), Some(6));
        assert_eq!(importer.layer_heights_profiles[&1][1], 0.2);

        // Fewer than five entries is rejected.
        let mut importer = Importer::default();
        extract_layer_heights_profile_from_archive(&mut importer, b"object_id=1|0;0.2;5;0.2\n");
        assert!(importer.layer_heights_profiles.is_empty());
        assert_eq!(importer.errors.len(), 1);

        // An odd number of entries is rejected.
        let mut importer = Importer::default();
        extract_layer_heights_profile_from_archive(&mut importer, b"object_id=1|0;0.2;5;0.2;9\n");
        assert!(importer.layer_heights_profiles.is_empty());
    }

    #[test]
    fn layer_config_ranges_parsing() {
        let mut importer = Importer::default();
        let xml = br#"<objects>
  <object id="1">
    <range min_z="0" max_z="2">
      <option opt_key="layer_height">0.1</option>
    </range>
    <range min_z="2" max_z="5">
      <option opt_key="layer_height">0.3</option>
    </range>
  </object>
</objects>"#;
        extract_layer_config_ranges_from_archive(&mut importer, &mut subs(), xml);
        let ranges = importer.layer_config_ranges.get(&1).unwrap();
        assert_eq!(ranges.len(), 2);
        let first = ranges.get(&LayerHeightRangeKey(0.0, 2.0)).unwrap();
        assert!((first.opt_float("layer_height") - 0.1).abs() < 1e-12);
        let second = ranges.get(&LayerHeightRangeKey(2.0, 5.0)).unwrap();
        assert!((second.opt_float("layer_height") - 0.3).abs() < 1e-12);
    }

    #[test]
    fn print_config_is_read_from_gcode_comments() {
        let mut cfg = DynamicPrintConfig::new();
        extract_print_config_from_archive(
            &mut cfg,
            &mut subs(),
            b"; generated by PrusaSlicer\n; layer_height = 0.25\n; not a setting\n",
        );
        assert!(cfg.has("layer_height"));
        let v = cfg.option("layer_height").unwrap().get_float().unwrap();
        assert!((v - 0.25).abs() < 1e-12);
    }

    #[test]
    fn numeric_prefix_scanners_match_atoi_and_atof() {
        assert_eq!(parse_i32_prefix("12abc"), 12);
        assert_eq!(parse_i32_prefix("-3"), -3);
        assert_eq!(parse_i32_prefix("abc"), 0);
        assert_eq!(parse_i32_prefix(""), 0);
        assert!((parse_f64_prefix("1.5e2xyz") - 150.0).abs() < 1e-12);
        assert!((parse_f64_prefix("-0.25") + 0.25).abs() < 1e-12);
        assert_eq!(parse_f64_prefix("nan"), 0.0);
        // An incomplete exponent stops before the `e`, like `strtod` does.
        assert!((parse_f64_prefix("2e") - 2.0).abs() < 1e-12);
    }

    // -----------------------------------------------------------------------
    // Hostile archives
    //
    // Every 3MF this engine opens was uploaded by a stranger, and this module is now one of
    // the two readers one can reach (see `Model::read_from_archive`). The caps live in
    // `format/archive.rs`; what is pinned here is that *this* reader goes through them.
    // -----------------------------------------------------------------------

    /// Upstream's `3mf.cpp` has no path-traversal guard at all — `bbs_3mf.cpp`'s
    /// classification loop has one and this reader's entry filter
    /// (`starts_with("3d/") && ends_with(".model")`) happily matches `3d/../../x.model`.
    /// Nothing is extracted to disk, so the worst such an entry could do here is be parsed;
    /// it is refused anyway, because a reader that reads what it was told not to is a reader
    /// nobody can reason about.
    #[test]
    fn an_entry_name_that_escapes_the_archive_is_never_parsed() {
        use crate::format::archive::tests as archive_tests;

        let cube = TriangleMesh::from_its(its_make_cube(10.0, 10.0, 10.0));
        let honest = scratch("traversal_control.3mf");
        store_minimal_3mf(&honest, &[(&cube, Transform3d::identity())]).unwrap();
        let document = {
            let bytes = std::fs::read(&honest).unwrap();
            let mut src = zip::ZipArchive::new(std::io::Cursor::new(bytes)).unwrap();
            let mut xml = Vec::new();
            {
                use std::io::Read as _;
                src.by_name("3D/3dmodel.model")
                    .unwrap()
                    .read_to_end(&mut xml)
                    .unwrap();
            }
            xml
        };

        // The same document under a name that climbs out of the archive. The control above
        // proves the document itself loads, so a reader that finds no object here skipped the
        // entry rather than failing to parse it.
        let path = scratch("traversal.3mf");
        std::fs::write(
            &path,
            archive_tests::zip_of(
                &[("3D/../../../3dmodel.model", document.as_slice())],
                archive_tests::deflated(),
            ),
        )
        .unwrap();

        let mut model = Model::new();
        let mut cfg = DynamicPrintConfig::new();
        load_3mf(&path, &mut cfg, &mut subs(), &mut model, true).unwrap();
        assert!(
            model.objects.is_empty(),
            "a traversing entry name must not be parsed as a model"
        );
        let _ = std::fs::remove_file(&path);
        let _ = std::fs::remove_file(&honest);
    }

    /// The decompressed-size cap is reached through this reader, not only through
    /// `format::archive`'s own tests.
    #[test]
    fn a_lying_entry_size_is_refused_by_this_reader() {
        use crate::format::archive::tests as archive_tests;

        let path = scratch("bomb.3mf");
        std::fs::write(
            &path,
            archive_tests::declare_size(
                archive_tests::zip_of(
                    &[("3D/3dmodel.model", b"<model/>".as_slice())],
                    archive_tests::stored(),
                ),
                0x6000_0000,
            ),
        )
        .unwrap();

        let mut model = Model::new();
        let mut cfg = DynamicPrintConfig::new();
        let e = load_3mf(&path, &mut cfg, &mut subs(), &mut model, true).unwrap_err();
        assert!(format!("{e}").contains("declares"), "{e}");
        let _ = std::fs::remove_file(&path);
    }

    /// XXE and billion laughs are **not** reachable through `quick-xml` 0.41, and this is the
    /// measurement rather than the claim.
    ///
    /// The reader resolves attribute values with `Attribute::normalized_value`, which calls
    /// `normalized_value_with(version, 1, resolve_predefined_entity)`: a depth of **one** and
    /// a resolver that knows only `amp` / `lt` / `gt` / `apos` / `quot` and numeric character
    /// references. A `<!DOCTYPE>` is handed back as an opaque `Event::DocType` and its
    /// internal subset is never parsed, so a declared entity does not exist as far as the
    /// parser is concerned, and an unknown reference makes `normalized_value` return an error
    /// — which this reader turns into an empty value, exactly as a missing attribute.
    ///
    /// So: no entity table, no recursion, no `SYSTEM` fetch, and nothing to expand. The two
    /// payloads below are the classic ones; a parser with the defect would either read a file
    /// off this machine into an object name or take a very long time over `&lol9;`.
    #[test]
    fn the_xml_reader_expands_no_entities_at_all() {
        use std::io::Write as _;

        let path = scratch("entities.3mf");
        let mesh = TriangleMesh::from_its(its_make_cube(8.0, 8.0, 8.0));
        store_minimal_3mf(&path, &[(&mesh, Transform3d::identity())]).unwrap();
        let model_xml = {
            let bytes = std::fs::read(&path).unwrap();
            let mut src = zip::ZipArchive::new(std::io::Cursor::new(bytes)).unwrap();
            let mut xml = Vec::new();
            {
                use std::io::Read as _;
                src.by_name("3D/3dmodel.model")
                    .unwrap()
                    .read_to_end(&mut xml)
                    .unwrap();
            }
            xml
        };

        // `&xxe;` would be a local file and `&lol9;` would be 10^9 characters, if either
        // entity existed. They are put where this reader takes a value from: the object and
        // volume names in `Slic3r_PE_model.config`.
        let config = br#"<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE config [
  <!ENTITY xxe SYSTEM "file:///etc/passwd">
  <!ENTITY lol "lol">
  <!ENTITY lol1 "&lol;&lol;&lol;&lol;&lol;&lol;&lol;&lol;&lol;&lol;">
  <!ENTITY lol2 "&lol1;&lol1;&lol1;&lol1;&lol1;&lol1;&lol1;&lol1;&lol1;&lol1;">
  <!ENTITY lol3 "&lol2;&lol2;&lol2;&lol2;&lol2;&lol2;&lol2;&lol2;&lol2;&lol2;">
  <!ENTITY lol4 "&lol3;&lol3;&lol3;&lol3;&lol3;&lol3;&lol3;&lol3;&lol3;&lol3;">
  <!ENTITY lol5 "&lol4;&lol4;&lol4;&lol4;&lol4;&lol4;&lol4;&lol4;&lol4;&lol4;">
  <!ENTITY lol6 "&lol5;&lol5;&lol5;&lol5;&lol5;&lol5;&lol5;&lol5;&lol5;&lol5;">
  <!ENTITY lol7 "&lol6;&lol6;&lol6;&lol6;&lol6;&lol6;&lol6;&lol6;&lol6;&lol6;">
  <!ENTITY lol8 "&lol7;&lol7;&lol7;&lol7;&lol7;&lol7;&lol7;&lol7;&lol7;&lol7;">
  <!ENTITY lol9 "&lol8;&lol8;&lol8;&lol8;&lol8;&lol8;&lol8;&lol8;&lol8;&lol8;">
]>
<config>
 <object id="1">
  <metadata type="object" key="name" value="&xxe;"/>
  <volume firstid="0" lastid="11">
   <metadata type="volume" key="name" value="&lol9;"/>
  </volume>
 </object>
</config>
"#;
        {
            let file = std::fs::File::create(&path).unwrap();
            let mut zw = zip::ZipWriter::new(file);
            let options: zip::write::FileOptions<'_, ()> =
                zip::write::FileOptions::default().compression_method(zip::CompressionMethod::Deflated);
            zw.start_file("3D/3dmodel.model", options).unwrap();
            zw.write_all(&model_xml).unwrap();
            zw.start_file("Metadata/Slic3r_PE_model.config", options).unwrap();
            zw.write_all(config).unwrap();
            zw.finish().unwrap();
        }

        let mut model = Model::new();
        let mut cfg = DynamicPrintConfig::new();
        load_3mf(&path, &mut cfg, &mut subs(), &mut model, true).unwrap();
        assert_eq!(model.objects.len(), 1);
        // Neither reference resolved to anything, so both names are empty. What matters is
        // what they are *not*: a file off this machine, and a gigabyte of "lol".
        assert_eq!(model.objects[0].name, "");
        assert_eq!(model.objects[0].volumes[0].name, "");
        let _ = std::fs::remove_file(&path);
    }
}
