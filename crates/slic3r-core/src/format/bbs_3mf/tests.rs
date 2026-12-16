//! Tests for the BBS project reader.
//!
//! The shapes under test are the ones a real OrcaSlicer 2.3.2 export has, taken from the audit
//! in `docs/PROJECT_3MF.md`: the geometry lives in `3D/Objects/*.model` part files that the
//! root document reaches through `<components p:path=…>`, the settings live in
//! `Metadata/model_settings.config`, the print config is JSON in
//! `Metadata/project_settings.config`, and the paint sits on `<triangle>` as `paint_supports`
//! / `paint_seam` / `paint_fuzzy_skin` / `paint_color`. Every archive below is assembled from
//! those same strings, so no binary fixture is vendored; the audit's own projects, which
//! OrcaSlicer itself re-sliced and round-tripped, live in that document instead.

use std::io::Write as _;

use super::*;
use crate::config::ForwardCompatibilitySubstitutionRule;
use crate::triangle_selector::EnforcerBlockerType;

fn scratch(name: &str) -> std::path::PathBuf {
    let mut p = std::env::temp_dir();
    p.push(format!("slic3d_engine_bbs3mf_{name}.3mf"));
    p
}

// ---------------------------------------------------------------------------
// A minimal project writer, for tests
// ---------------------------------------------------------------------------

/// The part of a real export that matters to the reader, with the pieces each test varies.
///
/// This is **not** a port of `_BBS_3MF_Exporter` (writing is out of scope).
struct Project {
    /// `3D/3dmodel.model`.
    root: String,
    /// `(entry name, contents)` for the `3D/Objects/*.model` part files.
    parts: Vec<(String, String)>,
    /// Extra `Metadata/…` entries.
    extra: Vec<(String, String)>,
    /// Whether to write `3D/_rels/3dmodel.model.rels` naming every part.
    sub_rels: bool,
    /// Whether to write `_rels/.rels` naming the root part at all.
    root_rels: bool,
}

impl Project {
    fn write(&self, name: &str) -> std::path::PathBuf {
        let path = scratch(name);
        let file = std::fs::File::create(&path).unwrap();
        let mut zip = zip::ZipWriter::new(file);
        let opts: zip::write::FileOptions<'_, ()> =
            zip::write::FileOptions::default().compression_method(zip::CompressionMethod::Deflated);

        if self.root_rels {
            zip.start_file("_rels/.rels", opts).unwrap();
            zip.write_all(
                br#"<?xml version="1.0" encoding="UTF-8"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
 <Relationship Target="/3D/3dmodel.model" Id="rel-1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>
</Relationships>
"#,
            )
            .unwrap();
        }

        if self.sub_rels && !self.parts.is_empty() {
            let mut rels = String::from(
                "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">\n",
            );
            for (i, (entry, _)) in self.parts.iter().enumerate() {
                rels += &format!(
                    " <Relationship Target=\"/{entry}\" Id=\"rel-{}\" Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/>\n",
                    i + 1
                );
            }
            rels += "</Relationships>\n";
            zip.start_file("3D/_rels/3dmodel.model.rels", opts).unwrap();
            zip.write_all(rels.as_bytes()).unwrap();
        }

        zip.start_file("3D/3dmodel.model", opts).unwrap();
        zip.write_all(self.root.as_bytes()).unwrap();
        for (entry, body) in &self.parts {
            zip.start_file(entry.as_str(), opts).unwrap();
            zip.write_all(body.as_bytes()).unwrap();
        }
        for (entry, body) in &self.extra {
            zip.start_file(entry.as_str(), opts).unwrap();
            zip.write_all(body.as_bytes()).unwrap();
        }
        zip.finish().unwrap();
        path
    }
}

type Loaded = (Model, DynamicPrintConfig, Vec<PlateData>, LoadBbs3mfResult);

fn try_load(p: &Project, name: &str) -> Result<Loaded, SlicingError> {
    let path = p.write(name);
    let mut model = Model::new();
    let mut config = DynamicPrintConfig::new();
    let mut subs = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::EnableSilent);
    let mut plates = Vec::new();
    let r = load_bbs_3mf(&path, &mut config, &mut subs, &mut model, &mut plates)?;
    Ok((model, config, plates, r))
}

/// The reader without the painting refusals, so a project the public entry point declines can
/// still be inspected for *what it read*.
fn load_unchecked(p: &Project, name: &str) -> Loaded {
    let path = p.write(name);
    let mut model = Model::new();
    let mut config = DynamicPrintConfig::new();
    let mut subs = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::EnableSilent);
    let mut plates = Vec::new();
    let r = read_bbs_3mf(&path, &mut config, &mut subs, &mut model, &mut plates).unwrap();
    (model, config, plates, r)
}

fn load(p: &Project, name: &str) -> Loaded {
    try_load(p, name).unwrap()
}

fn object_body(object_id: i32, v: &[[f32; 3]], t: &[[i32; 3]], paint: &[(usize, &str)]) -> String {
    let mut s = format!("  <object id=\"{object_id}\" type=\"model\">\n   <mesh>\n    <vertices>\n");
    for p in v {
        s += &format!("     <vertex x=\"{}\" y=\"{}\" z=\"{}\"/>\n", p[0], p[1], p[2]);
    }
    s += "    </vertices>\n    <triangles>\n";
    for (i, tri) in t.iter().enumerate() {
        let attr = paint
            .iter()
            .find(|(idx, _)| *idx == i)
            .map(|(_, a)| format!(" {a}"))
            .unwrap_or_default();
        s += &format!(
            "     <triangle v1=\"{}\" v2=\"{}\" v3=\"{}\"{attr}/>\n",
            tri[0], tri[1], tri[2]
        );
    }
    s += "    </triangles>\n   </mesh>\n  </object>\n";
    s
}

/// A 20 mm cube centred on the origin, the shape of a real `3D/Objects/<name>.stl_N.model`.
/// `paint` maps a 0-based triangle index to a verbatim attribute spelling.
fn cube_part(object_id: i32, paint: &[(usize, &str)]) -> String {
    const V: [[f32; 3]; 8] = [
        [-10., -10., -10.],
        [10., 10., -10.],
        [10., -10., -10.],
        [-10., 10., -10.],
        [-10., -10., 10.],
        [10., -10., 10.],
        [10., 10., 10.],
        [-10., 10., 10.],
    ];
    const T: [[i32; 3]; 12] = [
        [0, 1, 2],
        [0, 3, 1],
        [4, 5, 6],
        [4, 6, 7],
        [0, 2, 5],
        [0, 5, 4],
        [1, 3, 7],
        [1, 7, 6],
        [0, 4, 7],
        [0, 7, 3],
        [2, 6, 5],
        [2, 1, 6],
    ];
    let mut s = String::from(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<model unit=\"millimeter\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\" xmlns:p=\"http://schemas.microsoft.com/3dmanufacturing/production/2015/06\">\n <metadata name=\"BambuStudio:3mfVersion\">1</metadata>\n <resources>\n",
    );
    s += &object_body(object_id, &V, &T, paint);
    s += " </resources>\n</model>\n";
    s
}

/// The root document of a real export: `<components p:path=…>` only, plus `<build>`.
fn root_with_components(objects: &[(i32, &str, i32)]) -> String {
    let mut s = String::from(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<model unit=\"millimeter\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\" xmlns:p=\"http://schemas.microsoft.com/3dmanufacturing/production/2015/06\" requiredextensions=\"p\">\n <metadata name=\"Application\">BambuStudio-2.3.2</metadata>\n <metadata name=\"BambuStudio:3mfVersion\">1</metadata>\n <resources>\n",
    );
    for (obj_id, part_path, sub_id) in objects {
        s += &format!("  <object id=\"{obj_id}\" type=\"model\">\n   <components>\n");
        s += &format!(
            "    <component p:path=\"{part_path}\" objectid=\"{sub_id}\" transform=\"1 0 0 0 1 0 0 0 1 10 10 10\"/>\n"
        );
        s += "   </components>\n  </object>\n";
    }
    s += " </resources>\n <build>\n";
    for (obj_id, _, _) in objects {
        s += &format!(
            "  <item objectid=\"{obj_id}\" transform=\"1 0 0 0 1 0 0 0 1 100 100 0\" printable=\"1\"/>\n"
        );
    }
    s += " </build>\n</model>\n";
    s
}

/// One cube in one part file: the smallest project shaped like a real one.
fn one_cube(paint: &[(usize, &str)]) -> Project {
    Project {
        root: root_with_components(&[(2, "/3D/Objects/cube.stl_1.model", 1)]),
        parts: vec![("3D/Objects/cube.stl_1.model".into(), cube_part(1, paint))],
        extra: Vec::new(),
        sub_rels: true,
        root_rels: true,
    }
}

// ---------------------------------------------------------------------------
// Geometry through the part-file indirection
// ---------------------------------------------------------------------------

#[test]
fn geometry_is_followed_into_the_object_part_file() {
    let (model, _, _, r) = load(&one_cube(&[]), "geom");
    assert!(r.is_bbl_3mf, "the Application metadata names BambuStudio");
    assert_eq!(r.version, 1);
    assert!(r.errors.is_empty(), "{:?}", r.errors);

    assert_eq!(model.objects.len(), 1);
    let o = &model.objects[0];
    assert_eq!(o.volumes.len(), 1);
    assert_eq!(o.volumes[0].mesh().facets_count(), 12);
    assert_eq!(o.volumes[0].mesh().its.vertices.len(), 8);
    assert_eq!(o.instances.len(), 1);
}

/// `format::threemf` cannot read this file at all — its entry filter matches the part file as
/// if it were a whole document, so the root's `<component>` resolves against nothing. That is
/// the measurement `docs/PROJECT_3MF.md` opens with, pinned here so the two readers cannot
/// quietly swap roles.
#[test]
fn the_prusa_importer_still_rejects_a_bbs_project() {
    let path = one_cube(&[]).write("prusa_rejects");
    let mut model = Model::new();
    let mut config = DynamicPrintConfig::new();
    let mut subs = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::EnableSilent);
    let e = crate::format::threemf::load_3mf(&path, &mut config, &mut subs, &mut model, true).unwrap_err();
    assert!(format!("{e:?}").contains("component"), "{e:?}");
}

/// A sub-model part file may carry its own `<build>` — 45 of 390 real part files do — and it
/// must not place instances.
#[test]
fn a_build_in_a_part_file_creates_no_instances() {
    let mut p = one_cube(&[]);
    p.parts[0].1 = p.parts[0].1.replace(
        "</model>",
        " <build>\n  <item objectid=\"1\" transform=\"1 0 0 0 1 0 0 0 1 9 9 9\"/>\n  <item objectid=\"1\"/>\n </build>\n</model>",
    );
    let (model, _, _, _) = load(&p, "part_build");
    assert_eq!(model.objects.len(), 1);
    assert_eq!(
        model.objects[0].instances.len(),
        1,
        "only the root document's <build> places instances"
    );
}

/// `<component>` with no `p:path`, referencing an object in the same document: 6 of 457 real
/// archives do this, mixing an inline `<mesh>` with `<components>`.
#[test]
fn a_component_without_p_path_resolves_in_the_same_document() {
    const V: [[f32; 3]; 4] = [[0., 0., 0.], [10., 0., 0.], [10., 10., 0.], [0., 0., 10.]];
    const T: [[i32; 3]; 4] = [[0, 1, 2], [0, 3, 1], [1, 3, 2], [0, 2, 3]];
    let root = format!(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<model unit=\"millimeter\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\" xmlns:p=\"http://schemas.microsoft.com/3dmanufacturing/production/2015/06\">\n <metadata name=\"Application\">BambuStudio-2.3.2</metadata>\n <resources>\n{}  <object id=\"2\" type=\"model\">\n   <components>\n    <component objectid=\"1\" transform=\"1 0 0 0 1 0 0 0 1 0 0 0\"/>\n   </components>\n  </object>\n </resources>\n <build>\n  <item objectid=\"2\" transform=\"1 0 0 0 1 0 0 0 1 50 50 0\"/>\n </build>\n</model>\n",
        object_body(1, &V, &T, &[])
    );
    let p = Project {
        root,
        parts: Vec::new(),
        extra: Vec::new(),
        sub_rels: false,
        root_rels: true,
    };
    let (model, _, _, _) = load(&p, "no_ppath");
    assert_eq!(model.objects.len(), 1);
    assert_eq!(model.objects[0].volumes.len(), 1);
    assert_eq!(model.objects[0].volumes[0].mesh().facets_count(), 4);
}

/// `bbs_get_attribute_value_bool` returns `true` for a *missing* attribute, so an `<item>`
/// without `printable` is printable.
#[test]
fn build_item_without_printable_defaults_to_printable() {
    let mut p = one_cube(&[]);
    p.root = p.root.replace(" printable=\"1\"", "");
    let (model, _, _, _) = load(&p, "printable_absent");
    assert!(model.objects[0].instances[0].printable);

    let mut p = one_cube(&[]);
    p.root = p.root.replace("printable=\"1\"", "printable=\"0\"");
    let (model, _, _, _) = load(&p, "printable_zero");
    assert!(!model.objects[0].instances[0].printable);
}

/// `type="other"` is how BambuStudio stores a negative volume, and `BBS_VALID_OBJECT_TYPES`
/// accepts it — unlike `3mf.cpp`'s one-entry list. Taking the wrong list rejected 5 of 50 real
/// archives sampled from the user's Downloads, every one of them a project with a negative
/// volume. A type upstream really does reject still fails the load, as upstream does.
#[test]
fn an_object_of_type_other_is_valid_and_a_support_type_is_not() {
    let mut p = one_cube(&[]);
    p.parts[0].1 = p.parts[0].1.replace("type=\"model\"", "type=\"other\"");
    let (model, _, _, _) = load(&p, "type_other");
    assert_eq!(model.objects.len(), 1);
    assert_eq!(model.objects[0].volumes[0].mesh().facets_count(), 12);

    let mut p = one_cube(&[]);
    p.parts[0].1 = p.parts[0].1.replace("type=\"model\"", "type=\"solidsupport\"");
    let e = try_load(&p, "type_support").unwrap_err();
    assert!(format!("{e:?}").contains("invalid object"), "{e:?}");
}

/// An empty `type` attribute defaults to `"model"` per the 3MF spec.
#[test]
fn an_object_with_no_type_is_a_model() {
    let mut p = one_cube(&[]);
    p.parts[0].1 = p.parts[0].1.replace(" type=\"model\"", "");
    let (model, _, _, _) = load(&p, "type_absent");
    assert_eq!(model.objects[0].volumes[0].mesh().facets_count(), 12);
}

#[test]
fn an_archive_without_the_root_relationship_is_rejected() {
    // Upstream: `if (m_start_part_path.empty()) return false;`.
    let mut p = one_cube(&[]);
    p.root_rels = false;
    assert!(try_load(&p, "no_rels").is_err());
}

// ---------------------------------------------------------------------------
// Metadata/model_settings.config
// ---------------------------------------------------------------------------

const MODEL_SETTINGS: &str = r#"<?xml version="1.0" encoding="UTF-8"?>
<config>
  <object id="2">
    <metadata key="name" value="the cube"/>
    <metadata key="extruder" value="1"/>
    <metadata key="wall_loops" value="4"/>
    <part id="1" subtype="modifier_part">
      <metadata key="name" value="mod"/>
      <metadata key="matrix" value="1 0 0 10 0 1 0 10 0 0 1 10 0 0 0 1"/>
      <metadata key="source_file" value="cube.stl"/>
      <metadata key="source_object_id" value="0"/>
      <metadata key="source_volume_id" value="3"/>
      <metadata key="source_offset_x" value="12.5"/>
      <metadata key="source_in_inches" value="1"/>
      <metadata key="sparse_infill_density" value="90%"/>
      <mesh_stat edges_fixed="2" degenerate_facets="3" facets_removed="4" facets_reversed="5" backwards_edges="6"/>
    </part>
  </object>
  <plate>
    <metadata key="plater_id" value="1"/>
    <metadata key="plater_name" value="first"/>
    <metadata key="locked" value="false"/>
    <metadata key="bed_type" value="High Temp Plate"/>
    <metadata key="print_sequence" value="by object"/>
    <metadata key="first_layer_print_sequence" value="3 1 2"/>
    <metadata key="gcode_file" value="Metadata/plate_1.gcode"/>
    <model_instance>
      <metadata key="object_id" value="2"/>
      <metadata key="instance_id" value="0"/>
      <metadata key="identify_id" value="47"/>
    </model_instance>
  </plate>
  <assemble>
  </assemble>
</config>
"#;

fn with_settings(settings: &str) -> Project {
    let mut p = one_cube(&[]);
    p.extra
        .push(("Metadata/model_settings.config".into(), settings.to_string()));
    p
}

#[test]
fn per_object_and_per_part_settings_reach_the_model() {
    let (model, _, _, r) = load(&with_settings(MODEL_SETTINGS), "settings");
    assert!(r.errors.is_empty(), "{:?}", r.errors);

    let o = &model.objects[0];
    assert_eq!(o.name, "the cube");
    assert_eq!(o.config.option("wall_loops"), Some(&ConfigOption::Int(4)));
    // `name` is handled specially and must not land in the config.
    assert!(!o.config.has("name"));

    let v = &o.volumes[0];
    assert_eq!(v.name, "mod");
    assert_eq!(
        v.volume_type(),
        ModelVolumeType::ParameterModifier,
        "subtype=\"modifier_part\""
    );
    assert!(v.config.has("sparse_infill_density"));
    // `matrix`, `source_*` and `mesh_stat` are not config keys.
    assert!(!v.config.has("matrix"));
    assert!(!v.config.has("source_file"));
    assert_eq!(v.source.input_file, "cube.stl");
    assert_eq!(v.source.object_idx, 0);
    assert_eq!(v.source.volume_idx, 3);
    assert_eq!(v.source.mesh_offset.x, 12.5);
    assert!(v.source.is_converted_from_inches);
    assert!(!v.source.is_converted_from_meters);
    // The `matrix` metadata becomes the volume's *source* transform.
    assert_eq!(v.source.transform.get_offset(), Vec3d::new(10., 10., 10.));

    let stats = v.mesh().stats().repaired_errors;
    assert_eq!(stats.edges_fixed, 2);
    assert_eq!(stats.degenerate_facets, 3);
    assert_eq!(stats.facets_removed, 4);
    assert_eq!(stats.facets_reversed, 5);
    assert_eq!(stats.backwards_edges, 6);
}

/// Each `subtype` spelling the survey found in the wild.
#[test]
fn every_part_subtype_in_the_wild_maps_to_a_volume_type() {
    for (subtype, want) in [
        ("normal_part", ModelVolumeType::ModelPart),
        ("negative_part", ModelVolumeType::NegativeVolume),
        ("modifier_part", ModelVolumeType::ParameterModifier),
        ("support_blocker", ModelVolumeType::SupportBlocker),
        ("support_enforcer", ModelVolumeType::SupportEnforcer),
        // Anything unrecognised, including an absent attribute, is a model part.
        ("", ModelVolumeType::ModelPart),
        ("nonsense", ModelVolumeType::ModelPart),
    ] {
        let settings = format!(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<config>\n  <object id=\"2\">\n    <part id=\"1\" subtype=\"{subtype}\">\n      <metadata key=\"name\" value=\"p\"/>\n    </part>\n  </object>\n</config>\n"
        );
        let (model, _, _, _) = load(&with_settings(&settings), "subtype");
        assert_eq!(
            model.objects[0].volumes[0].volume_type(),
            want,
            "subtype={subtype:?}"
        );
    }
}

/// The `matrix` metadata is 16 values row-major; the `transform` attribute is 12 column-major.
/// Using one parser for the other silently yields the identity.
#[test]
fn the_part_matrix_is_the_sixteen_value_row_major_form() {
    let t = transform3d_from_string("1 0 0 10 0 1 0 20 0 0 1 30 0 0 0 1");
    assert_eq!(t.translation, Vec3d::new(10., 20., 30.));
    assert_eq!(t.linear.m, Matrix3d::identity().m);

    // A 12-value string is not this form, so it reads as the identity, as upstream does.
    assert_eq!(
        transform3d_from_string("1 0 0 0 1 0 0 0 1 10 20 30").translation,
        Vec3d::zero()
    );
    // ... whereas the `transform` attribute's parser reads exactly that.
    assert_eq!(
        transform_from_3mf_specs_string("1 0 0 0 1 0 0 0 1 10 20 30").translation,
        Vec3d::new(10., 20., 30.)
    );
    // And the 16-value string is not the `transform` form either.
    assert_eq!(
        transform_from_3mf_specs_string("1 0 0 10 0 1 0 20 0 0 1 30 0 0 0 1").translation,
        Vec3d::zero()
    );
}

#[test]
fn plates_and_their_instance_maps_are_read() {
    let (model, _, plates, _) = load(&with_settings(MODEL_SETTINGS), "plates");

    assert_eq!(plates.len(), 1);
    let plate = &plates[0];
    // The file's `plater_id` is 1-based; `plate_index` in the result is 0-based.
    assert_eq!(plate.plate_index, 0);
    assert_eq!(plate.plate_name, "first");
    assert!(!plate.locked);
    assert_eq!(plate.gcode_file, "Metadata/plate_1.gcode");
    assert_eq!(plate.obj_inst_map.get(&2), Some(&(0, 47)));
    assert!(plate.config.has("curr_bed_type"), "bed_type -> curr_bed_type");
    assert!(plate.config.has("print_sequence"));
    assert_eq!(
        plate.config.option("first_layer_print_sequence"),
        Some(&ConfigOption::Ints {
            values: vec![3, 1, 2],
            nullable: false
        }),
        "the plate's int vectors are space separated, not comma separated"
    );

    // `identify_id` becomes the instance's `loaded_id`, which the G-code object labels report
    // through `get_labeled_id` — but only once `use_loaded_id_for_label` is set, which the
    // reader does not do.
    assert_eq!(model.objects[0].instances[0].loaded_id, 47);
    assert_eq!(
        model.objects[0].instances[0].get_labeled_id(),
        model.objects[0].instances[0].id().0 as usize
    );
}

/// An instance row missing `object_id` or `instance_id` is skipped, not an error.
#[test]
fn an_instance_without_ids_is_skipped() {
    let settings = r#"<?xml version="1.0" encoding="UTF-8"?>
<config>
  <plate>
    <metadata key="plater_id" value="1"/>
    <model_instance>
      <metadata key="identify_id" value="9"/>
    </model_instance>
    <model_instance>
      <metadata key="object_id" value="2"/>
      <metadata key="instance_id" value="0"/>
      <metadata key="identify_id" value="11"/>
    </model_instance>
  </plate>
</config>
"#;
    let (model, _, plates, _) = load(&with_settings(settings), "inst_skip");
    assert_eq!(plates[0].obj_inst_map.len(), 1);
    assert_eq!(plates[0].obj_inst_map.get(&2), Some(&(0, 11)));
    assert_eq!(model.objects[0].instances[0].loaded_id, 11);
}

#[test]
fn a_duplicate_object_id_in_model_settings_is_an_error_for_a_bbl_file() {
    let settings = r#"<?xml version="1.0" encoding="UTF-8"?>
<config>
  <object id="2"><part id="1" subtype="normal_part"><metadata key="name" value="a"/></part></object>
  <object id="2"><part id="1" subtype="normal_part"><metadata key="name" value="b"/></part></object>
</config>
"#;
    let e = try_load(&with_settings(settings), "dup_obj").unwrap_err();
    assert!(format!("{e:?}").contains("valid model config"), "{e:?}");
}

// ---------------------------------------------------------------------------
// Metadata/project_settings.config
// ---------------------------------------------------------------------------

#[test]
fn the_project_config_is_json_not_gcode_comments() {
    let mut p = one_cube(&[]);
    p.extra.push((
        "Metadata/project_settings.config".into(),
        r#"{"layer_height": "0.28", "wall_loops": "5", "sparse_infill_density": "35%"}"#.into(),
    ));
    let (_, config, _, r) = load(&p, "json_cfg");
    assert!(r.errors.is_empty(), "{:?}", r.errors);
    assert_eq!(config.option("layer_height"), Some(&ConfigOption::Float(0.28)));
    assert_eq!(config.option("wall_loops"), Some(&ConfigOption::Int(5)));

    // `Metadata/Slic3r_PE.config` is PrusaSlicer's name; this importer does not look for it.
    let mut p = one_cube(&[]);
    p.extra.push((
        "Metadata/Slic3r_PE.config".into(),
        "; layer_height = 0.28\n".into(),
    ));
    let (_, config, _, _) = load(&p, "pe_cfg_ignored");
    assert!(config.option("layer_height").is_none());
}

/// 7 of 403 real archives carry a stub `project_settings.config` of 17 to 45 keys. It must
/// load, not fail.
#[test]
fn a_stub_project_config_loads() {
    let mut p = one_cube(&[]);
    p.extra.push((
        "Metadata/project_settings.config".into(),
        r#"{"from": "project", "name": "draft", "layer_height": "0.3"}"#.into(),
    ));
    let (_, config, _, r) = load(&p, "stub_cfg");
    assert!(r.errors.is_empty(), "{:?}", r.errors);
    assert_eq!(config.option("layer_height"), Some(&ConfigOption::Float(0.3)));
}

/// With two filament ids, an object asking for extruder 5 is clamped to 1, and a single-volume
/// object's volume-level `extruder` is erased.
#[test]
fn the_extruder_clamp_follows_filament_settings_id() {
    let settings = r#"<?xml version="1.0" encoding="UTF-8"?>
<config>
  <object id="2">
    <metadata key="extruder" value="5"/>
    <part id="1" subtype="normal_part">
      <metadata key="name" value="p"/>
      <metadata key="extruder" value="4"/>
    </part>
  </object>
</config>
"#;
    let mut p = with_settings(settings);
    p.extra.push((
        "Metadata/project_settings.config".into(),
        r#"{"filament_settings_id": ["a", "b"]}"#.into(),
    ));
    let (model, _, _, _) = load(&p, "extruder_clamp");
    assert_eq!(
        model.objects[0].config.option("extruder"),
        Some(&ConfigOption::Int(1)),
        "5 > 2 filaments, so clamped to 1"
    );
    assert!(
        !model.objects[0].volumes[0].config.has("extruder"),
        "a single-volume object's volume extruder is erased"
    );
}

// ---------------------------------------------------------------------------
// The paint attributes
// ---------------------------------------------------------------------------

#[test]
fn painted_supports_are_read_from_paint_supports() {
    // `"4"` = ENFORCER, `"8"` = BLOCKER: the spellings OrcaSlicer 2.3.2 round-tripped in the
    // audit, where `"4"` under an overhang produced support and `"8"` removed it.
    let p = one_cube(&[
        (0, r#"paint_supports="4""#),
        (2, r#"paint_supports="8""#),
        (3, r#"paint_supports="8""#),
    ]);
    let (model, _, _, _) = load(&p, "paint_sup");
    let v = &model.objects[0].volumes[0];
    assert!(v.is_fdm_support_painted());
    assert!(!v.is_seam_painted());
    assert!(!v.is_fuzzy_skin_painted());
    assert_eq!(
        v.supported_facets
            .get_facets(v, EnforcerBlockerType::ENFORCER)
            .indices
            .len(),
        1
    );
    assert_eq!(
        v.supported_facets
            .get_facets(v, EnforcerBlockerType::BLOCKER)
            .indices
            .len(),
        2
    );
    assert!(v.supported_facets.has_facets(EnforcerBlockerType::ENFORCER));
    assert!(v.supported_facets.has_facets(EnforcerBlockerType::BLOCKER));
    assert!(model.is_fdm_support_painted());
}

#[test]
fn painted_seams_are_read_from_paint_seam() {
    let p = one_cube(&[(6, r#"paint_seam="4""#), (7, r#"paint_seam="8""#)]);
    let (model, _, _, _) = load(&p, "paint_seam");
    let v = &model.objects[0].volumes[0];
    assert!(v.is_seam_painted());
    assert!(!v.is_fdm_support_painted());
    assert_eq!(
        v.seam_facets
            .get_facets(v, EnforcerBlockerType::ENFORCER)
            .indices
            .len(),
        1
    );
    assert_eq!(
        v.seam_facets
            .get_facets(v, EnforcerBlockerType::BLOCKER)
            .indices
            .len(),
        1
    );
    assert!(model.is_seam_painted());
}

/// The `slic3rpe:` spellings `3mf.cpp` uses mean nothing in a BBS project.
#[test]
fn the_prusa_paint_attribute_names_are_ignored() {
    let p = one_cube(&[
        (0, r#"slic3rpe:custom_supports="4""#),
        (1, r#"slic3rpe:custom_seam="4""#),
    ]);
    let (model, _, _, _) = load(&p, "prusa_paint_names");
    assert!(!model.objects[0].volumes[0].is_fdm_support_painted());
    assert!(!model.objects[0].volumes[0].is_seam_painted());
}

#[test]
fn painted_fuzzy_skin_is_refused_rather_than_dropped() {
    let p = one_cube(&[(0, r#"paint_fuzzy_skin="4""#)]);
    let e = try_load(&p, "paint_fuzzy").unwrap_err();
    let msg = format!("{e:?}");
    assert!(msg.contains("painted fuzzy skin"), "{msg}");
    assert!(
        msg.contains("PROJECT_3MF"),
        "the message points at the audit: {msg}"
    );
    // The attribute *is* read; the refusal is a decision, not a parse failure.
    let (model, _, _, _) = load_unchecked(&p, "paint_fuzzy_unchecked");
    assert!(model.objects[0].volumes[0].is_fuzzy_skin_painted());
    assert_eq!(
        model.objects[0].volumes[0]
            .fuzzy_skin_facets
            .get_facets(&model.objects[0].volumes[0], EnforcerBlockerType::FUZZY_SKIN)
            .indices
            .len(),
        1
    );
}

/// A painted-support project loads: `slice_mesh_slabs` and
/// `project_and_append_custom_facets` are ported, so there is nothing left to refuse. The
/// behaviour that replaces the refusal is pinned in
/// `print_object::tests::a_painted_support_*`.
#[test]
fn a_painted_support_project_is_no_longer_refused() {
    let p = one_cube(&[(0, r#"paint_supports="8""#)]);
    let (model, _, _, _) = load(&p, "paint_sup_accepted");
    assert!(model.is_fdm_support_painted());
}

#[test]
fn painted_filament_is_read_and_left_alone() {
    let p = one_cube(&[(0, r#"paint_color="4""#)]);
    let (model, _, _, _) = load(&p, "paint_color");
    let v = &model.objects[0].volumes[0];
    assert!(v.is_mm_painted(), "paint_color lands in mmu_segmentation_facets");
    assert!(!v.is_fdm_support_painted());
    assert!(!v.is_seam_painted());
    // Nothing refuses it: the MMU segmentation path is skipped, and so is every consumer, so
    // the project still slices as a single-material part.
}

// ---------------------------------------------------------------------------
// Metadata/custom_gcode_per_layer.xml
// ---------------------------------------------------------------------------

fn with_custom_gcode(xml: &str) -> Project {
    let mut p = one_cube(&[]);
    p.extra
        .push(("Metadata/custom_gcode_per_layer.xml".into(), xml.to_string()));
    p
}

#[test]
fn per_layer_custom_gcode_is_keyed_by_plate_info_id() {
    let xml = r##"<?xml version="1.0" encoding="utf-8"?>
<custom_gcodes_per_layer>
<plate>
<plate_info id="4"/>
<layer top_z="101.2" type="1" extruder="1" color="" extra="" gcode="M400 U1"/>
<layer top_z="6.2" type="4" extruder="2" color="#FF0000" extra="M117 hi" gcode="M117 hi"/>
<mode value="SingleExtruder"/>
</plate>
</custom_gcodes_per_layer>
"##;
    let (model, _, _, _) = load(&with_custom_gcode(xml), "cg_plate4");

    // The key is 0-based: the file says plate 4.
    assert_eq!(model.plates_custom_gcodes.len(), 1);
    let info = &model.plates_custom_gcodes[&3];
    assert_eq!(info.mode, CustomGCodeMode::SingleExtruder);
    assert_eq!(info.gcodes.len(), 2);
    assert_eq!(info.gcodes[0].type_, CustomGCodeType::PausePrint);
    assert_eq!(info.gcodes[0].print_z, 101.2);
    assert_eq!(info.gcodes[1].type_, CustomGCodeType::Custom);
    assert_eq!(info.gcodes[1].extruder, 2);
    assert_eq!(info.gcodes[1].extra, "M117 hi");
    assert_eq!(info.gcodes[1].color, "#FF0000");
}

/// The failure the audit hit first: a `<plate>` that names its plate the way
/// `model_settings.config` does, with `<plater_id>`, leaves `plate_id` at -1 and OrcaSlicer
/// drops the whole plate without a word.
#[test]
fn a_plate_without_plate_info_is_skipped_as_upstream_does() {
    let xml = r#"<?xml version="1.0" encoding="utf-8"?>
<custom_gcodes_per_layer>
<plate>
<plater_id value="1"/>
<layer top_z="2.2" type="1" extruder="1" color="" extra="" gcode="M400 U1"/>
<mode value="SingleExtruder"/>
</plate>
</custom_gcodes_per_layer>
"#;
    let (model, _, _, _) = load(&with_custom_gcode(xml), "cg_no_info");
    assert!(
        model.plates_custom_gcodes.is_empty(),
        "upstream leaves plate_id == -1 and `continue`s"
    );
}

/// With no `<plate>` at all the whole tree is read as plate 1.
#[test]
fn a_file_without_any_plate_element_is_plate_one() {
    let xml = r#"<?xml version="1.0" encoding="utf-8"?>
<custom_gcodes_per_layer>
<layer top_z="2.2" type="1" extruder="1" color="" extra="" gcode="M400 U1"/>
<mode value="MultiAsSingle"/>
</custom_gcodes_per_layer>
"#;
    let (model, _, _, _) = load(&with_custom_gcode(xml), "cg_flat");
    let info = &model.plates_custom_gcodes[&0];
    assert_eq!(info.mode, CustomGCodeMode::MultiAsSingle);
    assert_eq!(info.gcodes.len(), 1);
}

/// A `<layer>` with no `type` is the pre-2.2.0 PrusaSlicer form: the type comes from `gcode`,
/// and `extra` from `color` for a pause or from `gcode` for a custom.
#[test]
fn a_layer_without_a_type_attribute_infers_it_from_gcode() {
    let xml = r#"<?xml version="1.0" encoding="utf-8"?>
<custom_gcodes_per_layer>
<plate>
<plate_info id="1"/>
<layer top_z="1" extruder="1" color="M600 msg" gcode="M601"/>
<layer top_z="2" extruder="1" color="" gcode="M600"/>
<layer top_z="3" extruder="1" color="" gcode="tool_change"/>
<layer top_z="4" extruder="1" color="" gcode="M117 custom"/>
<mode value="SingleExtruder"/>
</plate>
</custom_gcodes_per_layer>
"#;
    let (model, _, _, _) = load(&with_custom_gcode(xml), "cg_legacy");
    let g = &model.plates_custom_gcodes[&0].gcodes;
    assert_eq!(g[0].type_, CustomGCodeType::PausePrint);
    assert_eq!(g[0].extra, "M600 msg", "a pause takes `extra` from `color`");
    assert_eq!(g[1].type_, CustomGCodeType::ColorChange);
    assert_eq!(g[1].extra, "");
    assert_eq!(g[2].type_, CustomGCodeType::ToolChange);
    assert_eq!(g[3].type_, CustomGCodeType::Custom);
    assert_eq!(g[3].extra, "M117 custom", "a custom takes `extra` from `gcode`");
}

/// Plates with no `<layer>` happen (4 of 41 real files), and an unknown mode is
/// `MultiExtruder` upstream, not an error.
#[test]
fn an_empty_plate_and_an_unknown_mode_are_tolerated() {
    let xml = r#"<?xml version="1.0" encoding="utf-8"?>
<custom_gcodes_per_layer>
<plate>
<plate_info id="2"/>
<mode value="Something"/>
</plate>
</custom_gcodes_per_layer>
"#;
    let (model, _, _, _) = load(&with_custom_gcode(xml), "cg_empty");
    let info = &model.plates_custom_gcodes[&1];
    assert_eq!(info.mode, CustomGCodeMode::MultiExtruder);
    assert!(info.gcodes.is_empty());
}

// ---------------------------------------------------------------------------
// Metadata/layer_heights_profile.txt and layer_config_ranges.xml
// ---------------------------------------------------------------------------

#[test]
fn the_variable_layer_height_profile_is_read() {
    let mut p = one_cube(&[]);
    p.extra.push((
        "Metadata/layer_heights_profile.txt".into(),
        "object_id=1|0;0.2;5;0.2;5;0.1;10;0.1\n".into(),
    ));
    let (model, _, _, r) = load(&p, "lhp");
    assert!(r.errors.is_empty(), "{:?}", r.errors);
    assert_eq!(
        model.objects[0].layer_height_profile.get(),
        &[0.0, 0.2, 5.0, 0.2, 5.0, 0.1, 10.0, 0.1]
    );

    // Too few values, or an odd count, is rejected with an error and no profile.
    let mut p = one_cube(&[]);
    p.extra.push((
        "Metadata/layer_heights_profile.txt".into(),
        "object_id=1|0;0.2;5;0.2\n".into(),
    ));
    let (model, _, _, r) = load(&p, "lhp_short");
    assert!(model.objects[0].layer_height_profile.is_empty());
    assert_eq!(r.errors, vec!["Found invalid layer heights profile".to_string()]);
}

#[test]
fn the_per_z_config_ranges_are_read() {
    let mut p = one_cube(&[]);
    p.extra.push((
        "Metadata/layer_config_ranges.xml".into(),
        r#"<?xml version="1.0" encoding="UTF-8"?>
<objects>
 <object id="1">
  <range min_z="0" max_z="5">
   <option opt_key="layer_height">0.1</option>
  </range>
 </object>
</objects>
"#
        .into(),
    ));
    let (model, _, _, r) = load(&p, "lcr");
    assert!(r.errors.is_empty(), "{:?}", r.errors);
    let ranges = &model.objects[0].layer_config_ranges;
    assert_eq!(ranges.len(), 1);
    let (key, cfg) = ranges.iter().next().unwrap();
    assert_eq!((key.0, key.1), (0.0, 5.0));
    assert_eq!(cfg.option("layer_height"), Some(&ConfigOption::Float(0.1)));
}

// ---------------------------------------------------------------------------
// The routing
// ---------------------------------------------------------------------------

/// A single-document project, the shape the PrusaSlicer family writes: the geometry is an
/// inline `<mesh>` and there is no `3D/_rels/3dmodel.model.rels`. `app` is the
/// `<metadata name="Application">` value, or `None` for no such element at all — which is the
/// case in 50 of the 457 real archives surveyed in `docs/PROJECT_3MF.md`.
fn single_document(app: Option<&str>) -> Project {
    let mut root = String::from(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<model unit=\"millimeter\" xml:lang=\"en-US\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\" xmlns:slic3rpe=\"http://schemas.slic3r.org/3mf/2017/06\">\n <metadata name=\"slic3rpe:Version3mf\">1</metadata>\n",
    );
    if let Some(app) = app {
        root += &format!(" <metadata name=\"Application\">{app}</metadata>\n");
    }
    root += " <resources>\n";
    root += &object_body(
        1,
        &[[0., 0., 0.], [10., 0., 0.], [10., 10., 0.], [0., 0., 10.]],
        &[[0, 1, 2], [0, 1, 3], [1, 2, 3], [0, 3, 2]],
        &[],
    );
    root += " </resources>\n <build>\n  <item objectid=\"1\"/>\n </build>\n</model>\n";
    Project {
        root,
        parts: Vec::new(),
        extra: Vec::new(),
        sub_rels: false,
        root_rels: true,
    }
}

/// The probe is a port of `PrusaFileParser::check_3mf_from_prusa` (`3mf.cpp:287-324`) and
/// every answer here is upstream's, not a convenient one. The generator strings are the real
/// ones from the survey in `docs/PROJECT_3MF.md`.
#[test]
fn check_3mf_from_prusa_only_says_yes_for_prusaslicer() {
    // An OrcaSlicer / Bambu Studio project: a production-extension archive, whose generator
    // string says so too.
    let bbs = one_cube(&[]).write("probe_bbs");
    assert!(!check_3mf_from_prusa(&bbs));

    // The real thing. These are the two genuine PrusaSlicer files in the survey, and neither
    // has a sub-relationship part.
    for app in [
        "PrusaSlicer-2.5.0-beta1+win64",
        "PrusaSlicer-2.6.0-alpha3+42-win64",
    ] {
        assert!(
            check_3mf_from_prusa(single_document(Some(app)).write("probe_prusa")),
            "{app}"
        );
    }

    // Upstream tests with `find(…) != npos`, so the match is a substring and not a prefix.
    assert!(check_3mf_from_prusa(
        single_document(Some("Definitely not PrusaSlicer at all")).write("probe_substr")
    ));

    // `3D/_rels/3dmodel.model.rels` short-circuits the whole probe (`3mf.cpp:296-298`), so a
    // production-extension archive is not a PrusaSlicer file however it labels itself. 390 of
    // the 457 real archives carry that part, and not one of those is PrusaSlicer-family.
    let mut relabelled = one_cube(&[]);
    relabelled.root = relabelled
        .root
        .replace("BambuStudio-2.3.2", "PrusaSlicer-2.6.0+win64");
    assert!(!check_3mf_from_prusa(relabelled.write("probe_prod_ext")));

    // SuperSlicer is **not** recognised: `"SuperSlicer-2.4"` contains neither "PrusaSlicer"
    // nor the "Slic3r" spelling. Both SuperSlicer archives in the survey therefore route to
    // this reader even though they also write `Metadata/Slic3r_PE.config`. That is upstream's
    // behaviour, pinned here so that changing it would be a decision and not an accident.
    assert!(!check_3mf_from_prusa(
        single_document(Some("SuperSlicer-2.4")).write("probe_superslicer")
    ));

    // `Application` is absent in 50 of 457 real archives; those are not PrusaSlicer files.
    assert!(!check_3mf_from_prusa(single_document(None).write("probe_none")));

    // Not a zip at all, and a file that is not there: a probe never panics. It says "no" and
    // leaves the error to the reader it routes to.
    let junk = scratch("probe_junk");
    std::fs::write(&junk, b"not a zip").unwrap();
    assert!(!check_3mf_from_prusa(&junk));
    assert!(!check_3mf_from_prusa(scratch("probe_absent_file")));
}

/// The committed PrusaSlicer-family fixture must route to `format/threemf.rs`. The evidence is
/// a name only that reader can know: `Metadata/Slic3r_PE_model.config` is the file it reads
/// and `bbs_3mf.rs` does not, so the same archive through the BBS reader has no such name.
#[test]
fn read_from_archive_sends_a_prusa_project_to_the_prusa_reader() {
    use crate::model::{En3mfType, LoadStrategy};

    let fixture = prusa_fixture();
    let mut config = DynamicPrintConfig::new();
    let mut subs = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::EnableSilent);
    let mut plates = Vec::new();
    let (model, kind) = Model::read_from_archive(
        &fixture,
        &mut config,
        &mut subs,
        LoadStrategy::add_default_instances(),
        &mut plates,
    )
    .unwrap();
    assert_eq!(kind, En3mfType::FromPrusa);
    assert_eq!(model.objects.len(), 1);
    assert_eq!(
        model.objects[0].name, "prusa_family_cube",
        "the object name is in Metadata/Slic3r_PE_model.config, which only threemf.rs reads"
    );
    assert_eq!(model.objects[0].volumes[0].name, "prusa_family_volume");
    assert_eq!(model.objects[0].volumes[0].mesh().facets_count(), 12);

    // The same archive through this reader keeps the geometry and loses both names.
    let mut model2 = Model::new();
    let mut config2 = DynamicPrintConfig::new();
    let mut subs2 = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::EnableSilent);
    let mut plates2 = Vec::new();
    load_bbs_3mf(&fixture, &mut config2, &mut subs2, &mut model2, &mut plates2).unwrap();
    assert_eq!(model2.objects.len(), 1);
    assert_ne!(model2.objects[0].name, "prusa_family_cube");
    assert_ne!(model2.objects[0].volumes[0].name, "prusa_family_volume");
}

/// The same fork, through the function the CLI actually uses. `pipeline::slice_to_gcode_ex`
/// loads every input through `load_input_model`, so this is the path a customer upload takes;
/// before this change it was `Model::read_from_file`, which sends every `.3mf` to the BBS
/// reader and left `format/threemf.rs` unreachable in production.
///
/// Both halves are proved by something only one reader can produce: the PrusaSlicer project's
/// object name, which lives in `Metadata/Slic3r_PE_model.config`, and the BBS project's
/// geometry, which lives behind a `<component p:path=…>` indirection that `threemf.rs`
/// rejects outright (see `the_prusa_importer_still_rejects_a_bbs_project`).
#[test]
fn the_pipelines_loader_takes_the_same_fork() {
    let prusa = crate::pipeline::load_input_model(&prusa_fixture()).unwrap();
    assert_eq!(prusa.objects[0].name, "prusa_family_cube");

    let bbs_path = one_cube(&[]).write("pipeline_route_bbs");
    let bbs = crate::pipeline::load_input_model(&bbs_path).unwrap();
    assert_eq!(bbs.objects.len(), 1);
    assert_eq!(bbs.objects[0].volumes[0].mesh().facets_count(), 12);
    assert_ne!(bbs.objects[0].name, "prusa_family_cube");
}

/// The committed PrusaSlicer-family fixture, `tests/fixtures/models/prusa_project.3mf`,
/// generated by its sibling script — see that script for the container shape and why it is
/// not one of the owner's real files.
pub(crate) fn prusa_fixture() -> std::path::PathBuf {
    std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures/models/prusa_project.3mf")
}

#[test]
fn read_from_archive_routes_a_bbs_project_here() {
    use crate::model::{En3mfType, LoadStrategy};
    let path = one_cube(&[]).write("route_bbs");
    let mut config = DynamicPrintConfig::new();
    let mut subs = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::EnableSilent);
    let mut plates = Vec::new();
    let (model, kind) = Model::read_from_archive(
        &path,
        &mut config,
        &mut subs,
        LoadStrategy::add_default_instances(),
        &mut plates,
    )
    .unwrap();
    assert_eq!(kind, En3mfType::FromBbs);
    assert_eq!(model.objects.len(), 1);
    assert_eq!(model.objects[0].volumes[0].mesh().facets_count(), 12);
}

#[test]
fn read_from_file_reads_a_bbs_project_too() {
    use crate::model::LoadStrategy;
    // Upstream's `read_from_file` sends every `.3mf` here, not only the BBS ones.
    let path = one_cube(&[]).write("read_from_file");
    let model = Model::read_from_file(&path, None, None, LoadStrategy::add_default_instances()).unwrap();
    assert_eq!(model.objects.len(), 1);
    assert_eq!(model.objects[0].volumes[0].mesh().facets_count(), 12);
}

// ---------------------------------------------------------------------------
// Hostile archives
// ---------------------------------------------------------------------------

/// Both readers are reachable from an upload, so both must be behind the caps in
/// `format/archive.rs`. The companion is `format::threemf::tests::
/// a_lying_entry_size_is_refused_by_this_reader`.
#[test]
fn a_lying_entry_size_is_refused_by_this_reader_too() {
    use crate::format::archive::tests as archive_tests;

    let path = one_cube(&[]).write("bomb");
    let bytes = archive_tests::declare_size(std::fs::read(&path).unwrap(), 0x6000_0000);
    std::fs::write(&path, bytes).unwrap();

    let mut model = Model::new();
    let mut config = DynamicPrintConfig::new();
    let mut subs = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::EnableSilent);
    let mut plates = Vec::new();
    let e = load_bbs_3mf(&path, &mut config, &mut subs, &mut model, &mut plates).unwrap_err();
    assert!(format!("{e}").contains("declares"), "{e}");
}
