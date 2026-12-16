//! Integration tests for the classic support generator
//! ([`crate::support::support_material`]) against the real fixture geometry in
//! `tests/fixtures/accuracy_validation`.
//!
//! # What is ported from `tests/fff_print`
//!
//! Upstream's `tests/fff_print/test_support_material.cpp` has four scenarios:
//!
//! * *"support_layer_height_minimum"* — that every generated support layer is at
//!   least `support_layer_height_min` thick and that the contact layers snap to
//!   the first layer height. Reproduced by
//!   [`support_layers_are_never_thinner_than_the_configured_minimum`].
//! * *"forced support is generated"* (`enforce_support_layers`) — reproduced by
//!   [`support_is_generated_under_each_overhang_shelf`], which relies on the
//!   automatic overhang detection rather than the enforcer count, because the
//!   enforcer/blocker slicing path is a `PrintObject` concern.
//! * *"raft layers"* / *"soluble support"* — these drive
//!   `Print::apply` with option names that this port renames wholesale
//!   (`support_material_*` -> `support_*`), and they assert on the *number* of
//!   raft layers, which is `SlicingParameters`' job and is already covered
//!   there. **Skipped**, noted here.
//! * The Perl-era *"support_material_threshold"* sweep — **skipped**: it asserts
//!   on the raw overhang angle in a way that predates the BBS sharp-tail and
//!   cantilever passes, so it no longer describes this generator.
//!
//! Everything else in this file is a real-geometry check on the fixtures, which
//! is what the accuracy fixture set was built for.

use std::path::{Path, PathBuf};

use crate::clipper_utils::{intersection_ex, ApplySafetyOffset};
use crate::config::{ConfigOption, ForwardCompatibilitySubstitutionRule};
use crate::expolygon::{area_expolygons, ExPolygons};
use crate::layer::Layer;
use crate::libslic3r::{unscale, EPSILON};
use crate::model::{LoadStrategy, Model};
use crate::point::Point;
use crate::polygon::{Polygon, Polygons};
use crate::print::Print;
use crate::print_config::{
    ConfigBase, DynamicPrintConfig, PrintConfig, PrintObjectConfig, PrintRegionConfig,
    SupportMaterialPattern, SupportMaterialStyle, SupportType,
};
use crate::print_region::PrintRegion;
use crate::slicing::SlicingParameters;

use super::support_material::{PrintObjectSupportMaterial, SupportGeneratorOutput, SupportObjectView};
use super::support_parameters::{SupportContext, SupportParameters};

// ---------------------------------------------------------------------------
// Fixture plumbing
// ---------------------------------------------------------------------------

fn fixture_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures/accuracy_validation")
}

/// Load a profile and every profile it `inherits` from, parent first.
fn load_profile_chain(into: &mut DynamicPrintConfig, dir: &Path, stem: &str) {
    let path = dir.join(format!("{stem}.json"));
    let mut cfg = DynamicPrintConfig::new();
    let res = cfg
        .load_from_json_file(&path, ForwardCompatibilitySubstitutionRule::EnableSilent)
        .unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    if let Some(parent) = res.key_values.get("inherits") {
        if !parent.is_empty() {
            load_profile_chain(into, dir, parent);
        }
    }
    into.apply(&cfg, true).expect("apply a profile over its parent");
}

/// The machine / process / filament trio of the Ender 3 S1 fixture set.
fn ender3_s1_config() -> DynamicPrintConfig {
    let root = fixture_dir().join("profiles");
    let mut config = DynamicPrintConfig::full_print_config();
    load_profile_chain(
        &mut config,
        &root.join("creality_machine"),
        "Creality_Ender3_S1_0.4_nozzle",
    );
    load_profile_chain(
        &mut config,
        &root.join("creality_process"),
        "0.20mm_Standard_Creality_Ender3S1",
    );
    load_profile_chain(&mut config, &root.join("creality_filament"), "Generic_PLA");
    config
}

/// The corpus's `P5` trio (`tests/acceptance/orca_manifest.json`): the Bambu
/// Lab P1S machine, `P5_with_supports`, Generic PLA, exactly as the accuracy
/// harness hands them to the CLI.
fn p5_config() -> DynamicPrintConfig {
    let root = fixture_dir().join("profiles");
    let mut config = DynamicPrintConfig::full_print_config();
    load_profile_chain(&mut config, &root.join("machine"), "Bambu_Lab_P1S_0.4_nozzle");
    load_profile_chain(&mut config, &root.join("process"), "P5_with_supports");
    load_profile_chain(&mut config, &root.join("filament"), "Generic_PLA");
    config
}

/// Turn on classic grid supports with an unambiguous, fully specified geometry.
fn enable_grid_supports(config: &mut DynamicPrintConfig) {
    config.set_key_value("enable_support", ConfigOption::Bool(true));
    config.set_key_value("support_type", ConfigOption::enum_value(SupportType::NormalAuto));
    config.set_key_value(
        "support_style",
        ConfigOption::enum_value(SupportMaterialStyle::Grid),
    );
    config.set_key_value(
        "support_base_pattern",
        ConfigOption::enum_value(SupportMaterialPattern::Rectilinear),
    );
    // 0 means "detect automatically"; a fixed 45 degrees keeps the fixture
    // expectations stable regardless of the automatic heuristics.
    config.set_key_value("support_threshold_angle", ConfigOption::Int(45));
    config.set_key_value("support_interface_top_layers", ConfigOption::Int(2));
    config.set_key_value("support_interface_bottom_layers", ConfigOption::Int(2));
    config.set_key_value("support_top_z_distance", ConfigOption::Float(0.2));
    config.set_key_value("support_bottom_z_distance", ConfigOption::Float(0.2));
    config.set_key_value("support_object_xy_distance", ConfigOption::Float(0.35));
    config.set_key_value("support_base_pattern_spacing", ConfigOption::Float(2.5));
    config.set_key_value("raft_layers", ConfigOption::Int(0));
    config.set_key_value("independent_support_layer_height", ConfigOption::Bool(true));
    // Keep the small-overhang filter out of the way: the fixtures are deliberate
    // overhangs and the filter is a BBS heuristic, not the thing under test.
    config.set_key_value("support_remove_small_overhang", ConfigOption::Bool(false));
    config.set_key_value("support_on_build_plate_only", ConfigOption::Bool(false));
}

fn load_model(stl: &str) -> Model {
    let path = fixture_dir().join(stl);
    let mut model = Model::read_from_file(&path, None, None, LoadStrategy::add_default_instances())
        .unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    assert_eq!(model.objects.len(), 1, "{stl} must hold exactly one object");
    if model.objects[0].instances.is_empty() {
        model.objects[0].add_instance();
    }
    model.objects[0].ensure_on_bed(false);
    model
}

/// A sliced fixture plus everything the support generator needs from it.
struct SlicedFixture {
    print_config: PrintConfig,
    object_config: PrintObjectConfig,
    slicing_params: SlicingParameters,
    regions: Vec<PrintRegion>,
    layers: Vec<Layer>,
    /// `PrintObject::bounding_box()`, which
    /// [`crate::support::tree_support::generate_tree_support`] needs and
    /// [`SupportObjectView`] does not carry.
    object_bbox: crate::bounding_box::BoundingBox,
    /// `PrintObject::instances().front().shift`, which maps the bed polygon
    /// into the object's centred coordinate frame.
    instance_shift: Point,
    /// `TreeSupport::m_vertical_enforcer_points`. Empty for an STL (nothing is
    /// painted); the vertical-enforcer tests inject entries here, which is what
    /// `project_and_append_custom_facets` would hand the view for a painted
    /// vertical facet.
    vertical_enforcer_points: Vec<crate::point::Vec3f>,
}

impl SlicedFixture {
    fn slice(stl: &str, tweak: impl FnOnce(&mut DynamicPrintConfig)) -> Self {
        Self::slice_upto(stl, false, tweak)
    }

    /// `prepared` runs the pipeline through `posPrepareInfill`, which is what
    /// populates `LayerRegion::perimeters`, the `stBottomBridge` fill surfaces
    /// and `unsupported_bridge_edges` — everything `bridge_no_support` reads.
    fn slice_upto(stl: &str, prepared: bool, tweak: impl FnOnce(&mut DynamicPrintConfig)) -> Self {
        let mut config = ender3_s1_config();
        enable_grid_supports(&mut config);
        tweak(&mut config);
        Self::slice_with(stl, prepared, config)
    }

    /// Slice `stl` with exactly `config`.
    fn slice_with(stl: &str, prepared: bool, config: DynamicPrintConfig) -> Self {
        let model = load_model(stl);
        let mut print = Print::new();
        print.apply(&model, config);
        let err = print.validate(None);
        assert!(err.is_empty(), "validate {stl}: {}", err.string);
        if prepared {
            print.object_prepare_infill(0).expect("posPrepareInfill");
        } else {
            print.object_slice(0).expect("posSlice");
        }

        let print_config = print.config().clone();
        let regions: Vec<PrintRegion> = print.object_all_regions(&print.objects()[0]).to_vec();
        let object = &print.objects()[0];
        let object_config = object.config().clone();
        let slicing_params = *object.slicing_parameters();
        let layers = object.layers().to_vec();
        let object_bbox = object.bounding_box();
        let instance_shift = object
            .instances()
            .first()
            .map(|i| i.shift)
            .unwrap_or(Point::new(0, 0));
        assert!(!layers.is_empty(), "{stl} sliced to zero layers");
        Self {
            print_config,
            object_config,
            slicing_params,
            regions,
            layers,
            object_bbox,
            instance_shift,
            vertical_enforcer_points: Vec::new(),
        }
    }

    fn support_params(&self) -> SupportParameters {
        let region_configs: Vec<&PrintRegionConfig> = self.regions.iter().map(|r| r.config()).collect();
        let ctx = SupportContext {
            print_config: &self.print_config,
            object_config: &self.object_config,
            slicing_params: &self.slicing_params,
            layers: &self.layers,
            region_configs: &region_configs,
            object_extruders: &[],
        };
        SupportParameters::new(&ctx).expect("SupportParameters")
    }

    fn generate(&mut self) -> SupportGeneratorOutput {
        let support_params = self.support_params();
        let generator = PrintObjectSupportMaterial::new(self.slicing_params, support_params);
        let mut view = SupportObjectView {
            print_config: &self.print_config,
            object_config: &self.object_config,
            slicing_params: &self.slicing_params,
            layers: &mut self.layers,
            regions: &self.regions,
            enforcers_layers: Vec::new(),
            blockers_layers: Vec::new(),
            vertical_enforcer_points: Vec::new(),
            has_brim: false,
        };
        generator.generate(&mut view)
    }
}

// ---------------------------------------------------------------------------
// Small helpers over the generated support
// ---------------------------------------------------------------------------

/// Every `ExtrusionPath` of a support layer's fills, flattened.
fn support_paths(
    entities: &[crate::extrusion_entity::ExtrusionEntity],
    out: &mut Vec<crate::extrusion_entity::ExtrusionPath>,
) {
    use crate::extrusion_entity::ExtrusionEntity;
    for e in entities {
        match e {
            ExtrusionEntity::Path(p) => out.push(p.clone()),
            ExtrusionEntity::MultiPath(mp) => out.extend(mp.paths.iter().cloned()),
            ExtrusionEntity::Loop(l) => out.extend(l.paths.iter().cloned()),
            ExtrusionEntity::Collection(c) => support_paths(&c.entities, out),
        }
    }
}

/// Total extruded length of a support layer's fills, in mm.
fn support_fill_mm(layer: &crate::layer::SupportLayer) -> f64 {
    let mut paths = Vec::new();
    support_paths(&layer.support_fills.entities, &mut paths);
    use crate::multipoint::MultiPoint;
    paths.iter().map(|p| unscale(1) * p.polyline.length()).sum()
}

/// The union of every support island of a generated layer, in unscaled mm^2.
fn island_area_mm2(islands: &ExPolygons) -> f64 {
    let a = area_expolygons(islands);
    // `area` is in scaled^2 units; unscale twice.
    unscale(1) * unscale(1) * a
}

/// The object slices at the Z closest to `print_z`, or `None` if the support
/// layer sits above the object.
fn object_slices_at(layers: &[Layer], print_z: f64) -> Option<&ExPolygons> {
    let mut best: Option<(f64, &ExPolygons)> = None;
    for l in layers {
        let d = (l.print_z - print_z).abs();
        if d <= l.height * 0.5 + EPSILON && best.map(|(bd, _)| d < bd).unwrap_or(true) {
            best = Some((d, &l.lslices));
        }
    }
    best.map(|(_, s)| s)
}

fn support_layers_with_material(out: &SupportGeneratorOutput) -> Vec<(f64, f64)> {
    out.support_layers
        .iter()
        .filter(|l| !l.support_islands.is_empty())
        .map(|l| (l.layer.print_z, island_area_mm2(&l.support_islands)))
        .collect()
}

// ---------------------------------------------------------------------------
// M2_overhang_shelves: a column with two horizontal overhang shelves
// ---------------------------------------------------------------------------

/// The shelves of `M2_overhang_shelves.stl` protrude horizontally from a central
/// column, so each one is a flat, fully unsupported overhang and must be
/// supported from below.
#[test]
fn support_is_generated_under_each_overhang_shelf() {
    let mut f = SlicedFixture::slice("M2_overhang_shelves.stl", |_| {});
    let out = f.generate();
    let with_material = support_layers_with_material(&out);
    assert!(
        !with_material.is_empty(),
        "the overhang shelves must produce support layers"
    );

    // Find the Z of every shelf: a layer whose slice area jumps by more than
    // 30 mm^2 over its predecessor is the first layer of a shelf.
    let mut shelf_zs: Vec<f64> = Vec::new();
    let mut prev_area = 0.0f64;
    for l in &f.layers {
        let a = island_area_mm2(&l.lslices);
        if a > prev_area + 30.0 {
            shelf_zs.push(l.print_z);
        }
        prev_area = a;
    }
    assert!(
        shelf_zs.len() >= 2,
        "expected at least two shelves, found {shelf_zs:?}"
    );

    for z in &shelf_zs {
        if *z < f.slicing_params.first_print_layer_height + EPSILON {
            // The bed carries the first layer; nothing to support there.
            continue;
        }
        let supported_below = with_material
            .iter()
            .any(|(sz, _)| *sz < *z - EPSILON && *sz > *z - 5.0);
        assert!(
            supported_below,
            "no support in the 5 mm below the shelf at z = {z}; support layers: {:?}",
            with_material.iter().map(|(z, _)| *z).collect::<Vec<_>>()
        );
    }

    // No support may be generated in open air above the topmost shelf: the
    // highest support layer must stay below the top of the object.
    let object_top = f.layers.last().expect("non-empty").print_z;
    let highest_support = with_material.iter().map(|(z, _)| *z).fold(f64::MIN, f64::max);
    assert!(
        highest_support < object_top + EPSILON,
        "support at z = {highest_support} is above the object top {object_top}"
    );
}

/// The configured Z gap has to survive into the generated layers: no support
/// layer may print at the same Z as an object layer it is supposed to clear.
#[test]
fn support_keeps_the_configured_z_gap_from_the_object() {
    let mut f = SlicedFixture::slice("M2_overhang_shelves.stl", |_| {});
    let gap = f.slicing_params.gap_support_object;
    assert!(gap > 0., "the fixture config must request a top Z gap");
    let out = f.generate();

    for sl in &out.support_layers {
        if sl.support_islands.is_empty() {
            continue;
        }
        // The support island must not overlap an object slice at the same Z.
        if let Some(object_slices) = object_slices_at(&f.layers, sl.layer.print_z) {
            let overlap = intersection_ex(&sl.support_islands, object_slices, ApplySafetyOffset::No);
            let overlap_mm2 = island_area_mm2(&overlap);
            assert!(
                overlap_mm2 < 1e-6,
                "support at z = {} overlaps the object slice by {overlap_mm2} mm^2",
                sl.layer.print_z
            );
        }
    }
}

/// Every generated support layer must be at least `support_layer_height_min`
/// thick (upstream `tests/fff_print` "support_layer_height_minimum").
#[test]
fn support_layers_are_never_thinner_than_the_configured_minimum() {
    let mut f = SlicedFixture::slice("M2_overhang_shelves.stl", |_| {});
    let min_h = f.support_params().support_layer_height_min;
    let out = f.generate();
    assert!(!out.support_layers.is_empty());
    for sl in &out.support_layers {
        assert!(
            sl.layer.height >= min_h - EPSILON,
            "support layer at z = {} is {} thick, below the minimum {min_h}",
            sl.layer.print_z,
            sl.layer.height
        );
    }
}

/// The support layers are handed to the `PrintObject` sorted by a rising
/// `print_z` with unique heights, exactly as `generate_support_layers` promises.
#[test]
fn support_layers_are_sorted_and_indexed_consecutively() {
    let mut f = SlicedFixture::slice("M2_overhang_shelves.stl", |_| {});
    let out = f.generate();
    assert_eq!(out.support_layers.len(), out.layer_specs.len());
    for (i, sl) in out.support_layers.iter().enumerate() {
        assert_eq!(sl.layer.id(), i, "support layer ids must be consecutive");
        if i > 0 {
            let prev = out.support_layers[i - 1].layer.print_z;
            assert!(
                sl.layer.print_z > prev,
                "support layer {i} at z = {} does not rise above {prev}",
                sl.layer.print_z
            );
        }
    }
}

// ---------------------------------------------------------------------------
// M3_bridge_pillars: two pillars with a 30 mm bridging span
// ---------------------------------------------------------------------------

/// With `bridge_no_support` enabled the span between the two pillars of
/// `M3_bridge_pillars.stl` is a bridge and must NOT be supported; only the
/// pillars' own geometry may be.
#[test]
fn a_bridged_span_is_not_supported_when_bridging_is_enabled() {
    let mut with_bridges = SlicedFixture::slice_upto("M3_bridge_pillars.stl", true, |c| {
        c.set_key_value("bridge_no_support", ConfigOption::Bool(true));
        c.set_key_value("max_bridge_length", ConfigOption::Float(50.0));
    });
    let mut without_bridges = SlicedFixture::slice_upto("M3_bridge_pillars.stl", true, |c| {
        c.set_key_value("bridge_no_support", ConfigOption::Bool(false));
    });
    let deck_z = bridge_deck_z(&with_bridges.layers);

    let under_deck = |f: &mut SlicedFixture| -> f64 {
        f.generate()
            .support_layers
            .iter()
            .filter(|l| l.layer.print_z < deck_z - EPSILON && l.layer.print_z > deck_z - 10.0)
            .map(|l| island_area_mm2(&l.support_islands))
            .sum()
    };
    let bridged = under_deck(&mut with_bridges);
    let unbridged = under_deck(&mut without_bridges);
    assert!(
        unbridged > 0.,
        "the control run must support the span below the deck at z = {deck_z}"
    );
    assert!(
        bridged < unbridged,
        "`bridge_no_support` did not reduce the support under the bridged span:          {bridged} mm^2 with bridging vs {unbridged} mm^2 without"
    );
}

/// The Z of the bridge deck of `M3_bridge_pillars.stl`: the first layer whose
/// slice area jumps well above its predecessor's, where the two pillars become
/// one long bar.
fn bridge_deck_z(layers: &[Layer]) -> f64 {
    let mut prev_area = 0.0f64;
    for l in layers {
        let a = island_area_mm2(&l.lslices);
        if prev_area > 0. && a > prev_area * 1.5 {
            return l.print_z;
        }
        prev_area = a;
    }
    panic!("the bridge deck must be detectable from the slice areas");
}

/// Turning bridging off is the control for the previous test: the very same span
/// then *is* treated as an overhang.
#[test]
fn the_same_span_is_supported_when_bridging_is_disabled() {
    let mut with_bridges = SlicedFixture::slice_upto("M3_bridge_pillars.stl", true, |c| {
        c.set_key_value("bridge_no_support", ConfigOption::Bool(true));
        c.set_key_value("max_bridge_length", ConfigOption::Float(50.0));
    });
    let mut without_bridges = SlicedFixture::slice_upto("M3_bridge_pillars.stl", true, |c| {
        c.set_key_value("bridge_no_support", ConfigOption::Bool(false));
    });
    let a: f64 = with_bridges
        .generate()
        .support_layers
        .iter()
        .map(|l| island_area_mm2(&l.support_islands))
        .sum();
    let b: f64 = without_bridges
        .generate()
        .support_layers
        .iter()
        .map(|l| island_area_mm2(&l.support_islands))
        .sum();
    assert!(
        b > a,
        "disabling bridging must produce more support ({b} mm^2) than enabling it ({a} mm^2)"
    );
}

// ---------------------------------------------------------------------------
// M11_twin_pillar_cap: a cap whose centroid lies outside both pillars
// ---------------------------------------------------------------------------

/// The cap of `M11_twin_pillar_cap.stl` overhangs both pillars, so it is a
/// genuine overhang and must be supported.
#[test]
fn support_is_generated_under_the_twin_pillar_cap() {
    let mut f = SlicedFixture::slice("M11_twin_pillar_cap.stl", |c| {
        // The cap is a flat span; treat it as an overhang, not as a bridge, so
        // that this test exercises the overhang path.
        c.set_key_value("bridge_no_support", ConfigOption::Bool(false));
    });
    let out = f.generate();
    let total: f64 = out
        .support_layers
        .iter()
        .map(|l| island_area_mm2(&l.support_islands))
        .sum();
    assert!(total > 0., "the cap overhang must produce support material");

    // The cap is at z = 20 mm in the fixture; support must appear below it.
    let cap_z = f
        .layers
        .iter()
        .find(|l| island_area_mm2(&l.lslices) > 200.0)
        .map(|l| l.print_z);
    if let Some(cap_z) = cap_z {
        let below: f64 = out
            .support_layers
            .iter()
            .filter(|l| l.layer.print_z < cap_z - EPSILON)
            .map(|l| island_area_mm2(&l.support_islands))
            .sum();
        assert!(below > 0., "no support below the cap at z = {cap_z}");
    }
}

// ---------------------------------------------------------------------------
// General invariants
// ---------------------------------------------------------------------------

/// The support pattern must respect `support_base_pattern_spacing`: widening the
/// spacing must not increase the amount of extruded support material.
///
/// This used to count `support_fills.entities`, which was the same thing only
/// while every base support line was its own path. Since
/// `Fill::connect_base_support` landed, a sparse support is one long chain plus
/// the boundary loops and caps it needs, and a dense one is several shorter
/// chains, so the *path count* is no longer monotone in the spacing (5 mm
/// yields 146 paths against 1 mm's 140) while the extruded *length*, which is
/// what the sentence above claims, still is.
#[test]
fn a_wider_base_pattern_spacing_extrudes_no_more_material() {
    fn extruded_mm(spacing: f64) -> f64 {
        let mut f = SlicedFixture::slice("M2_overhang_shelves.stl", |c| {
            c.set_key_value("support_base_pattern_spacing", ConfigOption::Float(spacing));
        });
        let out = f.generate();
        out.support_layers.iter().map(support_fill_mm).sum()
    }
    let dense = extruded_mm(1.0);
    let sparse = extruded_mm(5.0);
    assert!(dense > 0., "a 1 mm spacing must extrude support material");
    assert!(
        sparse <= dense,
        "a 5 mm spacing extruded {sparse:.1} mm, more than the {dense:.1} mm of a 1 mm spacing"
    );
}

/// Support polygons must never intersect the object slices at the same Z, on any
/// of the three overhang fixtures.
#[test]
fn support_never_intersects_the_object_at_the_same_z() {
    for stl in [
        "M2_overhang_shelves.stl",
        "M3_bridge_pillars.stl",
        "M11_twin_pillar_cap.stl",
    ] {
        let mut f = SlicedFixture::slice(stl, |_| {});
        let out = f.generate();
        for sl in &out.support_layers {
            if sl.support_islands.is_empty() {
                continue;
            }
            let Some(object_slices) = object_slices_at(&f.layers, sl.layer.print_z) else {
                continue;
            };
            let overlap = intersection_ex(&sl.support_islands, object_slices, ApplySafetyOffset::No);
            assert!(
                island_area_mm2(&overlap) < 1e-6,
                "{stl}: support at z = {} intersects the object",
                sl.layer.print_z
            );
        }
    }
}

/// `docs/ACCURACY.md` finding 3.  The base support fill is anchored at the
/// **object origin**, not at the support island: `generate_support_toolpaths`
/// hands every filler a fixed 2 mm box centred on `(0, 0)`
/// (`BoundingBox bbox_object(Point(-scale_(1.), -scale_(1.0)), …)`,
/// libslic3r/Support/SupportCommon.cpp:1501, OrcaSlicer v2.3.2), and
/// `Fill::_infill_direction` then uses that box's centre as the grid reference
/// point.  The rungs of the rectilinear ladder therefore land on exact multiples
/// of the support line spacing measured from the object's centre, which is what
/// keeps them registered from layer to layer.
///
/// Pinned against the oracle rather than against our own arithmetic: in
/// `orca-ground-truth/M2_P5_overhang_shelves_PLA_31m12s.gcode` every
/// `; FEATURE: Support` row is a horizontal line at
/// Y = 117.369, 120.246, 123.123, **126.000**, 128.877, 131.754, 134.631 — a
/// 2.877 mm pitch (`support_base_pattern_spacing` 2.5 plus the support flow
/// spacing) with one rung exactly on Y = 126.000, and 126.000 is exactly the
/// centre of the object on that plate (its walls run 116.210 … 135.790).  So a
/// rung sits on the object origin and the rest are whole multiples of the pitch
/// away from it.
///
/// This is the half of finding 3 that is *not* broken: the shortfall measured
/// there is entirely material `Fill::connect_base_support` would add between and
/// beyond these rungs, never a rung in the wrong place.
#[test]
fn support_base_rows_are_anchored_at_the_object_origin() {
    use crate::extrusion_role::ExtrusionRole;
    use crate::libslic3r::{scale_, CoordT};

    let mut f = SlicedFixture::slice("M2_overhang_shelves.stl", |_| {});
    let params = f.support_params();
    let spacing = params.support_material_flow.spacing() as f64;
    // `FillSupportBase::fill_surface`: `line_spacing = coord_t(scale_(spacing) / params.density)`,
    // with `density = float(support_params.support_density)`.
    let density = params.support_density as f32;
    let line_spacing = (scale_(spacing) / density as f64) as CoordT;
    assert!(line_spacing > 0, "degenerate support line spacing");
    // The oracle's pitch is `support_base_pattern_spacing` plus the flow spacing;
    // `support_density` is defined so that `spacing / density` reproduces it.
    let expected_pitch = scale_(f.object_config.support_base_pattern_spacing() + spacing);
    assert!(
        (line_spacing as f64 - expected_pitch).abs() < 8.0,
        "support line spacing {line_spacing} is not support_base_pattern_spacing + flow spacing ({expected_pitch})"
    );

    let out = f.generate();

    let mut rows: Vec<CoordT> = Vec::new();
    for sl in &out.support_layers {
        // Skip the base flange: the first layer is filled with `ipRectilinear` at
        // its own spacing, rotated 90 degrees, and is deliberately not aligned
        // with the other layers.
        if sl.layer.print_z < 1.0 {
            continue;
        }
        let mut paths = Vec::new();
        support_paths(&sl.support_fills.entities, &mut paths);
        for p in &paths {
            if p.role() != ExtrusionRole::SupportMaterial {
                continue;
            }
            for w in p.polyline.points.windows(2) {
                // The base pattern runs along X at `support_angle` = 0, so a rung
                // is a horizontal segment and its Y is a grid position.
                if w[0].y == w[1].y && (w[1].x - w[0].x).abs() > scale_(1.0) as CoordT {
                    rows.push(w[0].y);
                }
            }
        }
    }
    rows.sort_unstable();
    rows.dedup();
    assert!(
        rows.len() >= 4,
        "expected several support rungs, got {}: {rows:?}",
        rows.len()
    );

    // A fill rung is a whole multiple of the line spacing away from the object
    // origin. One unit of slack absorbs the i64 rounding of the 90 degree
    // rotation `FillSupportBase` applies on the way out.
    let on_grid = |y: CoordT| {
        let k = (y as f64 / line_spacing as f64).round() as i64;
        (y - k * line_spacing).abs() <= 1
    };
    let (rungs, off_grid): (Vec<CoordT>, Vec<CoordT>) = rows.iter().partition(|y| on_grid(**y));
    assert!(
        rungs.len() >= 4,
        "expected several support rungs on the object-origin grid, got {rungs:?} \
         (off grid: {off_grid:?}); the filler's bounding box is no longer the 2 mm \
         box centred on the object origin"
    );
    // The ladder really is contiguous at that pitch, so the assertion above
    // cannot be satisfied by rungs that land on multiples by accident.
    let mut consecutive = 0usize;
    for w in rungs.windows(2) {
        if (w[1] - w[0] - line_spacing).abs() <= 2 {
            consecutive += 1;
        }
    }
    assert!(
        consecutive >= 3,
        "expected rungs one line spacing apart, got {rungs:?}"
    );
    // What is left off grid is the boundary line `Fill::connect_base_support`
    // draws along an island edge, of which there is at most one per edge against
    // a whole ladder of rungs. A structural bound, not a tuned one: if the grid
    // phase slipped, the rungs would stop landing on multiples of the line
    // spacing and would be counted on this side instead.
    assert!(
        off_grid.len() < rungs.len(),
        "{} support lines are off the object-origin grid against {} on it \
         ({off_grid:?} vs {rungs:?}); the rungs are no longer anchored at the \
         object origin",
        off_grid.len(),
        rungs.len()
    );
}

/// The XY length of `points` as G-code prints it: every coordinate rounded to
/// three decimals of a millimetre first. The object frame differs from the bed
/// frame by a whole number of millimetres, so the rounding commutes with it.
fn gcode_rounded_length_mm(points: &[Point]) -> f64 {
    let r = |v: i64| (unscale(v) * 1000.).round() / 1000.;
    points
        .windows(2)
        .map(|w| (r(w[1].x) - r(w[0].x)).hypot(r(w[1].y) - r(w[0].y)))
        .sum()
}

/// `docs/ACCURACY.md` finding 3: the support *base* ran long by one island
/// edge per island per layer, +456.96 mm on `M2-P5` and +581.08 mm on `M3-P5`.
///
/// The cause was upstream of `Fill::connect_base_support`, in the island
/// polygons themselves. SupportMaterial.cpp:21 `#define`s
/// `SUPPORT_USE_AGG_RASTERIZER`, so `SupportGridPattern` rasterizes the support
/// polygons with AGG onto a pixel grid of `max(extrusion_width + 21,
/// grid_resolution / oversampling)` (SupportMaterial.cpp:676-698) and traces
/// the island outlines on *that* lattice. The port had ported the `#else`
/// `EdgeGrid` backend, whose outlines sit on the `grid_resolution` lattice
/// instead. Both islands on `M2-P5` came out 16 nm narrower on one side than
/// upstream's, which put the last rectilinear rung 11 nm outside the island, so
/// `connect_base_support` had one rung fewer and closed the ladder with a cap
/// around the island corner (`line_spacing - line_half_width` = 2.688 mm too
/// long) where upstream draws a rung on the edge.
///
/// Pinned against the oracle, not our own arithmetic: the per-role path
/// lengths are the `; FEATURE: Support` and `; FEATURE: Support interface`
/// extruding XY lengths of
/// `orca-ground-truth/M2_P5_overhang_shelves_PLA_31m12s.gcode` (27 014.28 mm and
/// 2 392.35 mm) and of `M3_P5_bridge_pillars_PLA_22m9s.gcode` (15 452.45 mm and
/// 1 340.70 mm). The `EdgeGrid` backend gave 27 471.24 and 16 033.53 mm of base.
#[test]
fn support_base_and_interface_match_the_oracle_to_the_hundredth() {
    use crate::extrusion_role::ExtrusionRole;
    for (stl, base_mm, interface_mm) in [
        ("M2_overhang_shelves.stl", 27_014.28, 2_392.35),
        ("M3_bridge_pillars.stl", 15_452.45, 1_340.70),
    ] {
        let mut f = SlicedFixture::slice_with(stl, false, p5_config());
        let out = f.generate();
        let (mut base, mut interface) = (0.0f64, 0.0f64);
        for sl in &out.support_layers {
            let mut paths = Vec::new();
            support_paths(&sl.support_fills.entities, &mut paths);
            for p in &paths {
                let mm = gcode_rounded_length_mm(&p.polyline.points);
                match p.role() {
                    ExtrusionRole::SupportMaterial => base += mm,
                    ExtrusionRole::SupportMaterialInterface | ExtrusionRole::SupportTransition => {
                        interface += mm
                    }
                    _ => {}
                }
            }
        }
        eprintln!("{stl}: base {base:.3} mm, interface {interface:.3} mm");
        assert!(
            (base - base_mm).abs() < 0.05,
            "{stl}: support base is {base:.2} mm, the oracle's is {base_mm:.2} mm"
        );
        assert!(
            (interface - interface_mm).abs() < 0.05,
            "{stl}: support interface is {interface:.2} mm, the oracle's is {interface_mm:.2} mm"
        );
    }
}

/// A shape with no overhang at all must produce no support layers.
#[test]
fn a_plain_cube_produces_no_support() {
    let mut f = SlicedFixture::slice("M1_calibration_cube_20mm.stl", |_| {});
    let out = f.generate();
    let material: f64 = out
        .support_layers
        .iter()
        .map(|l| island_area_mm2(&l.support_islands))
        .sum();
    assert!(
        material < 1.0,
        "a plain cube generated {material} mm^2 of support"
    );
}

/// `Polygons` are the scaled type everywhere in this subsystem; guard the
/// unscaling used by the assertions above.
#[test]
fn island_area_helper_unscales_to_mm2() {
    let square: Polygons = vec![Polygon::from_points(vec![
        crate::point::Point::new_scale(0., 0.),
        crate::point::Point::new_scale(10., 0.),
        crate::point::Point::new_scale(10., 10.),
        crate::point::Point::new_scale(0., 10.),
    ])];
    let ex = crate::clipper_utils::union_ex(&square);
    assert!((island_area_mm2(&ex) - 100.0).abs() < 1e-6);
}

// ===========================================================================
// Organic tree support (`crate::support::tree_support_3d`)
// ===========================================================================
//
// # What is ported from `tests/fff_print`
//
// Nothing: at this pin `tests/fff_print/test_support_material.cpp` only
// exercises the classic generator, and the tree code has no tests of its own in
// `tests/libslic3r`. Everything below is a real-geometry check on the accuracy
// fixtures, which is what that fixture set exists for.
//
// The tests come in two flavours:
//
// * *node graph* tests, which drive the branch-growing half of the pipeline
//   (`generate_overhangs` -> `generate_initial_areas` -> `create_layer_pathing`
//   -> `create_nodes_from_area`) and assert on the resulting `move_bounds`;
// * *end to end* tests, which run [`generate_tree_support_3d`] and assert on the
//   emitted support layers.

use crate::libslic3r::scaled;
use crate::support::support_layer::SupportGeneratorLayerStorage;
use crate::support::tree_model_volumes::TreeModelVolumes;
use crate::support::tree_support_3d::{
    create_layer_pathing, create_nodes_from_area, generate_initial_areas, generate_support_infill_lines,
    generate_tree_support_3d, prepare_tree_support, safe_union, support_element_radius, SupportElements,
    TreeSupportOutput,
};
use crate::support::tree_support_common::{InterfacePlacer, TreeSupportSettings};

/// Turn on organic tree supports. `SupportType::TreeAuto` is what
/// `PrintObject::_generate_support_material` tests with `is_tree()`, and
/// `SupportMaterialStyle::TreeOrganic` is what `TreeSupport::generate()`
/// dispatches on.
fn enable_tree_supports(config: &mut DynamicPrintConfig) {
    config.set_key_value("enable_support", ConfigOption::Bool(true));
    config.set_key_value("support_type", ConfigOption::enum_value(SupportType::TreeAuto));
    config.set_key_value(
        "support_style",
        ConfigOption::enum_value(SupportMaterialStyle::TreeOrganic),
    );
    config.set_key_value("support_threshold_angle", ConfigOption::Int(45));
    config.set_key_value("support_interface_top_layers", ConfigOption::Int(2));
    config.set_key_value("support_interface_bottom_layers", ConfigOption::Int(0));
    config.set_key_value("support_top_z_distance", ConfigOption::Float(0.2));
    config.set_key_value("support_bottom_z_distance", ConfigOption::Float(0.2));
    config.set_key_value("support_object_xy_distance", ConfigOption::Float(0.35));
    config.set_key_value("raft_layers", ConfigOption::Int(0));
    config.set_key_value("independent_support_layer_height", ConfigOption::Bool(true));
    config.set_key_value("support_remove_small_overhang", ConfigOption::Bool(false));
    config.set_key_value("support_on_build_plate_only", ConfigOption::Bool(false));
}

/// The node graph plus the settings needed to interpret it.
struct TreeGraph {
    move_bounds: Vec<SupportElements>,
    config: TreeSupportSettings,
}

impl TreeGraph {
    fn node_count(&self) -> usize {
        self.move_bounds.iter().map(|l| l.len()).sum()
    }

    /// The layer indices that carry at least one placed branch node.
    fn layers_with_nodes(&self) -> Vec<usize> {
        self.move_bounds
            .iter()
            .enumerate()
            .filter(|(_, l)| l.iter().any(|e| e.state.result_on_layer_is_set()))
            .map(|(i, _)| i)
            .collect()
    }
}

impl SlicedFixture {
    /// Slice a fixture with organic tree supports enabled.
    fn slice_tree(stl: &str, prepared: bool, tweak: impl FnOnce(&mut DynamicPrintConfig)) -> Self {
        let model = load_model(stl);
        let mut config = ender3_s1_config();
        enable_tree_supports(&mut config);
        tweak(&mut config);
        let mut print = Print::new();
        print.apply(&model, config);
        let err = print.validate(None);
        assert!(err.is_empty(), "validate {stl}: {}", err.string);
        if prepared {
            print.object_prepare_infill(0).expect("posPrepareInfill");
        } else {
            print.object_slice(0).expect("posSlice");
        }

        let print_config = print.config().clone();
        let regions: Vec<PrintRegion> = print.object_all_regions(&print.objects()[0]).to_vec();
        let object = &print.objects()[0];
        let object_config = object.config().clone();
        let slicing_params = *object.slicing_parameters();
        let layers = object.layers().to_vec();
        let object_bbox = object.bounding_box();
        let instance_shift = object
            .instances()
            .first()
            .map(|i| i.shift)
            .unwrap_or(Point::new(0, 0));
        assert!(!layers.is_empty(), "{stl} sliced to zero layers");
        Self {
            print_config,
            object_config,
            slicing_params,
            regions,
            layers,
            object_bbox,
            instance_shift,
            vertical_enforcer_points: Vec::new(),
        }
    }

    fn tree_view(&mut self) -> SupportObjectView<'_> {
        SupportObjectView {
            print_config: &self.print_config,
            object_config: &self.object_config,
            slicing_params: &self.slicing_params,
            layers: &mut self.layers,
            regions: &self.regions,
            enforcers_layers: Vec::new(),
            blockers_layers: Vec::new(),
            // `(centroid, normal)`; the normal is `+X`, so `skin_direction`
            // comes out as `(1 / SCALING_FACTOR, 0)`.
            vertical_enforcer_points: self
                .vertical_enforcer_points
                .iter()
                .map(|&pt| (pt, crate::point::Vec3f::new(1.0, 0.0, 0.0)))
                .collect(),
            has_brim: false,
        }
    }

    /// Run the branch-growing half of the tree pipeline, exactly as
    /// `generate_support_areas` does before it calls `organic_draw_branches`.
    fn tree_graph(&mut self) -> TreeGraph {
        let support_params = self.support_params();
        let bed = crate::support::tree_support_3d::bed_polygon(&self.print_config);
        let mut view = self.tree_view();
        let mut prep = prepare_tree_support(&mut view, &bed, None);
        let mut move_bounds: Vec<SupportElements> = Vec::new();
        if prep.has_support && prep.num_support_layers > 0 {
            move_bounds = vec![SupportElements::new(); prep.num_support_layers];
            let mut layer_storage = SupportGeneratorLayerStorage::new();
            let mut placer = InterfacePlacer::new(
                view.slicing_params,
                &support_params,
                &prep.config,
                prep.num_support_layers,
            );
            generate_initial_areas(
                &view,
                &mut prep.volumes,
                &prep.config,
                &prep.overhangs,
                &mut move_bounds,
                &mut placer,
                &mut layer_storage,
            );
            create_layer_pathing(&mut prep.volumes, &prep.config, &mut move_bounds);
            create_nodes_from_area(&mut prep.volumes, &prep.config, &mut move_bounds);
        }
        let _: &mut TreeModelVolumes = &mut prep.volumes;
        TreeGraph {
            move_bounds,
            config: prep.config,
        }
    }

    fn generate_tree(&mut self) -> TreeSupportOutput {
        let support_params = self.support_params();
        let mut view = self.tree_view();
        generate_tree_support_3d(&mut view, &support_params)
    }
}

/// The support layers of a tree run that actually carry material.
fn tree_layers_with_material(out: &TreeSupportOutput) -> Vec<(f64, f64)> {
    out.support_layers
        .iter()
        .filter(|l| !l.support_islands.is_empty())
        .map(|l| (l.layer.print_z, island_area_mm2(&l.support_islands)))
        .collect()
}

/// The Z of every shelf of `M2_overhang_shelves.stl`: a layer whose slice area
/// jumps by more than 30 mm^2 over its predecessor starts a shelf.
fn shelf_zs(layers: &[Layer]) -> Vec<f64> {
    let mut out = Vec::new();
    let mut prev_area = 0.0f64;
    for l in layers {
        let a = island_area_mm2(&l.lslices);
        if a > prev_area + 30.0 {
            out.push(l.print_z);
        }
        prev_area = a;
    }
    out
}

// ---------------------------------------------------------------------------
// Node graph: M2_overhang_shelves
// ---------------------------------------------------------------------------

/// The shelves of `M2_overhang_shelves.stl` protrude horizontally from a central
/// column, so each one is a flat, fully unsupported overhang. The tree must grow
/// tips under both of them, and nothing above the object.
#[test]
fn tree_nodes_are_grown_under_each_overhang_shelf() {
    let mut f = SlicedFixture::slice_tree("M2_overhang_shelves.stl", false, |_| {});
    let shelves = shelf_zs(&f.layers);
    assert!(
        shelves.len() >= 2,
        "expected at least two shelves, found {shelves:?}"
    );
    let layer_h = f.slicing_params.layer_height;
    let first_h = f.slicing_params.first_print_layer_height;
    let graph = f.tree_graph();
    assert!(graph.node_count() > 0, "the shelves must produce tree nodes");

    let layers_with_nodes = graph.layers_with_nodes();
    let node_zs: Vec<f64> = layers_with_nodes
        .iter()
        .map(|i| first_h + (*i as f64) * layer_h)
        .collect();

    for z in &shelves {
        if *z < first_h + EPSILON {
            // The bed carries the first layer; nothing to support there.
            continue;
        }
        let supported_below = node_zs.iter().any(|nz| *nz < *z - EPSILON && *nz > *z - 5.0);
        assert!(
            supported_below,
            "no tree node in the 5 mm below the shelf at z = {z}; node layers: {layers_with_nodes:?}"
        );
    }

    // Nothing may be grown in open air above the object.
    let object_top = f.layers.last().expect("non-empty").print_z;
    let highest = node_zs.iter().fold(f64::MIN, |a, b| a.max(*b));
    assert!(
        highest < object_top + EPSILON,
        "a tree node at z = {highest} is above the object top {object_top}"
    );

    // The tree has to reach the build plate: the lowest layer carries nodes.
    assert_eq!(
        layers_with_nodes.first().copied(),
        Some(0),
        "the tree does not reach the build plate; node layers: {layers_with_nodes:?}"
    );
}

/// Upstream's own `#ifndef NDEBUG` tree-connectivity check in
/// `create_nodes_from_area`: every branch radius is positive, and a node's radius
/// is never smaller than that of the node above it (radii grow downward because
/// `support_element_radius` grows with `distance_to_top`). Nothing is asserted
/// about the radius shrinking downward — it never does.
#[test]
fn tree_branch_radii_are_positive_and_grow_downward() {
    let mut f = SlicedFixture::slice_tree("M2_overhang_shelves.stl", false, |_| {});
    let graph = f.tree_graph();
    let config = &graph.config;
    let mut checked_links = 0usize;
    let mut checked_nodes = 0usize;
    for layer_idx in 0..graph.move_bounds.len() {
        for elem in &graph.move_bounds[layer_idx] {
            assert!(!elem.state.deleted, "a deleted node survived the compaction");
            let r = support_element_radius(config, &elem.state);
            assert!(r > 0, "branch radius {r} at layer {layer_idx} is not positive");
            checked_nodes += 1;
            if layer_idx + 1 < graph.move_bounds.len() {
                for &iparent in &elem.parents {
                    let parent = &graph.move_bounds[layer_idx + 1][iparent as usize];
                    let rp = support_element_radius(config, &parent.state);
                    assert!(
                        r >= rp,
                        "radius shrinks downward: {r} at layer {layer_idx} vs {rp} above"
                    );
                    assert_eq!(
                        elem.state.result_on_layer_is_set(),
                        parent.state.result_on_layer_is_set(),
                        "a node and its parent disagree about having a placement"
                    );
                    checked_links += 1;
                }
            }
        }
    }
    assert!(checked_nodes > 0, "the tree graph is empty");
    assert!(checked_links > 0, "the tree graph has no parent links");
}

/// A plain 20 mm cube has no overhang at all, so the tree generator must grow
/// nothing.
#[test]
fn a_plain_cube_grows_no_tree_nodes() {
    let mut f = SlicedFixture::slice_tree("M1_calibration_cube_20mm.stl", false, |_| {});
    let graph = f.tree_graph();
    assert_eq!(graph.node_count(), 0, "a plain cube grew tree branch nodes");
}

// ---------------------------------------------------------------------------
// Node graph: M11_twin_pillar_cap
// ---------------------------------------------------------------------------

/// The Z at which the cap of `M11_twin_pillar_cap.stl` starts: the slice area
/// jumps when the two pillars become one slab.
fn twin_pillar_cap_z(layers: &[Layer]) -> f64 {
    let mut prev_area = 0.0f64;
    for l in layers {
        let a = island_area_mm2(&l.lslices);
        if prev_area > 0. && a > prev_area * 1.5 {
            return l.print_z;
        }
        prev_area = a;
    }
    panic!("the cap must be detectable from the slice areas");
}

/// The cap of `M11_twin_pillar_cap.stl` bridges two pillars and its centroid
/// lies outside both of them, so the middle of the cap is a genuine overhang.
#[test]
fn the_twin_pillar_cap_centroid_lies_outside_both_pillars() {
    let f = SlicedFixture::slice_tree("M11_twin_pillar_cap.stl", false, |_| {});
    let cap_z = twin_pillar_cap_z(&f.layers);
    let below = f
        .layers
        .iter()
        .rev()
        .find(|l| l.print_z < cap_z - EPSILON)
        .expect("a layer below the cap");
    let cap = f
        .layers
        .iter()
        .find(|l| (l.print_z - cap_z).abs() < EPSILON)
        .expect("the cap layer");
    let mut cx = 0.0f64;
    let mut cy = 0.0f64;
    let mut n = 0.0f64;
    for ex in &cap.lslices {
        let c = ex.contour.centroid();
        cx += unscale(c.x);
        cy += unscale(c.y);
        n += 1.;
    }
    let centroid = Point::new_scale(cx / n, cy / n);
    let inside_a_pillar = below.lslices.iter().any(|ex| ex.contains(centroid, true));
    assert!(
        !inside_a_pillar,
        "the cap centroid rests on a pillar; this fixture is not an overhang"
    );
}

/// Tree branches must reach the cap and be anchored below it.
#[test]
fn tree_support_reaches_the_twin_pillar_cap_and_is_anchored_below() {
    let mut f = SlicedFixture::slice_tree("M11_twin_pillar_cap.stl", false, |_| {});
    let cap_z = twin_pillar_cap_z(&f.layers);
    let out = f.generate_tree();
    let with_material = tree_layers_with_material(&out);
    assert!(
        !with_material.is_empty(),
        "the twin pillar cap must produce tree support"
    );

    // Branches reach the cap: there is support within 1 mm below it.
    let reaches_cap = with_material
        .iter()
        .any(|(z, _)| *z < cap_z - EPSILON && *z > cap_z - 1.0);
    assert!(
        reaches_cap,
        "no tree support within 1 mm below the cap at z = {cap_z}; support layers: {:?}",
        with_material.iter().map(|(z, _)| *z).collect::<Vec<_>>()
    );

    // ... and they are anchored below: support also exists in the bottom third of
    // the gap between the bed and the cap.
    let anchor_ceiling = f.slicing_params.first_print_layer_height + cap_z / 3.0;
    let anchored = with_material.iter().any(|(z, _)| *z <= anchor_ceiling);
    assert!(
        anchored,
        "tree support at the cap is not anchored below z = {anchor_ceiling}; support layers: {:?}",
        with_material.iter().map(|(z, _)| *z).collect::<Vec<_>>()
    );

    // The lowest support layer sits on the build plate.
    let lowest = with_material.iter().map(|(z, _)| *z).fold(f64::MAX, f64::min);
    assert!(
        lowest <= f.slicing_params.first_print_layer_height + f.slicing_params.layer_height + EPSILON,
        "the tree does not reach the build plate; lowest support layer at z = {lowest}"
    );
}

// ---------------------------------------------------------------------------
// End to end: the Z gap and the object clearance
// ---------------------------------------------------------------------------

/// The configured Z gap has to survive into the generated layers: no support
/// layer may overlap an object slice at the same Z.
#[test]
fn tree_support_keeps_the_configured_z_gap_from_the_object() {
    let mut f = SlicedFixture::slice_tree("M11_twin_pillar_cap.stl", false, |_| {});
    assert!(
        f.slicing_params.gap_support_object > 0.,
        "the fixture config must request a top Z gap"
    );
    let out = f.generate_tree();
    assert!(
        !tree_layers_with_material(&out).is_empty(),
        "nothing to check: the fixture produced no tree support"
    );

    for sl in &out.support_layers {
        if sl.support_islands.is_empty() {
            continue;
        }
        if let Some(object_slices) = object_slices_at(&f.layers, sl.layer.print_z) {
            let overlap = intersection_ex(&sl.support_islands, object_slices, ApplySafetyOffset::No);
            let overlap_mm2 = island_area_mm2(&overlap);
            assert!(
                overlap_mm2 < 1e-6,
                "tree support at z = {} overlaps the object slice by {overlap_mm2} mm^2",
                sl.layer.print_z
            );
        }
    }
}

/// The same clearance check across more than one fixture.
#[test]
fn tree_support_never_intersects_the_object_at_the_same_z() {
    for stl in ["M11_twin_pillar_cap.stl", "M10_dome.stl"] {
        let mut f = SlicedFixture::slice_tree(stl, false, |_| {});
        let out = f.generate_tree();
        for sl in &out.support_layers {
            if sl.support_islands.is_empty() {
                continue;
            }
            if let Some(object_slices) = object_slices_at(&f.layers, sl.layer.print_z) {
                let overlap = intersection_ex(&sl.support_islands, object_slices, ApplySafetyOffset::No);
                let overlap_mm2 = island_area_mm2(&overlap);
                assert!(
                    overlap_mm2 < 1e-6,
                    "{stl}: tree support at z = {} intersects the object by {overlap_mm2} mm^2",
                    sl.layer.print_z
                );
            }
        }
    }
}

/// A plain 20 mm cube must produce essentially no tree support.
#[test]
fn a_plain_cube_produces_no_tree_support() {
    let mut f = SlicedFixture::slice_tree("M1_calibration_cube_20mm.stl", false, |_| {});
    let out = f.generate_tree();
    let total: f64 = tree_layers_with_material(&out).iter().map(|(_, a)| *a).sum();
    assert!(total < 1.0, "a plain cube produced {total} mm^2 of tree support");
}

// ---------------------------------------------------------------------------
// M3_bridge_pillars: bridge_no_support
// ---------------------------------------------------------------------------

/// With `bridge_no_support` on, the deck of `M3_bridge_pillars.stl` is a bridge
/// and the span below it must attract less tree support than with bridging off.
/// Mirrors the classic generator's
/// `a_bridged_span_is_not_supported_when_bridging_is_enabled`, which is also
/// comparative: the pillars themselves have geometry of their own that is
/// supported either way.
#[test]
fn a_bridged_span_attracts_less_tree_support_than_an_unbridged_one() {
    let mut with_bridges = SlicedFixture::slice_tree("M3_bridge_pillars.stl", true, |c| {
        c.set_key_value("bridge_no_support", ConfigOption::Bool(true));
        c.set_key_value("max_bridge_length", ConfigOption::Float(50.0));
    });
    let mut without_bridges = SlicedFixture::slice_tree("M3_bridge_pillars.stl", true, |c| {
        c.set_key_value("bridge_no_support", ConfigOption::Bool(false));
    });
    let deck_z = bridge_deck_z(&with_bridges.layers);

    let under_deck = |f: &mut SlicedFixture| -> f64 {
        f.generate_tree()
            .support_layers
            .iter()
            .filter(|l| l.layer.print_z < deck_z - EPSILON && l.layer.print_z > deck_z - 10.0)
            .map(|l| island_area_mm2(&l.support_islands))
            .sum()
    };
    let bridged = under_deck(&mut with_bridges);
    let unbridged = under_deck(&mut without_bridges);
    assert!(
        unbridged > 0.,
        "the control run must support the span below the deck at z = {deck_z}"
    );
    assert!(
        bridged < unbridged,
        "`bridge_no_support` did not reduce the tree support under the bridged span: \
         {bridged} mm^2 with bridging vs {unbridged} mm^2 without"
    );
}

// ---------------------------------------------------------------------------
// Unit-level checks of the preserved upstream quirks
// ---------------------------------------------------------------------------

/// `generate_support_infill_lines` reproduces upstream's operator-precedence
/// bug: the interface angle is the *condition* of the ternary rather than a
/// summand, so the filler angle is only ever +-PI/4 and never includes
/// `support_params.interface_angle`.
#[test]
fn interface_filler_angle_reproduces_the_precedence_bug() {
    let f = SlicedFixture::slice_tree("M1_calibration_cube_20mm.stl", false, |_| {});
    let mut support_params = f.support_params();

    // A 10 x 10 mm square is wide enough for any filler to produce lines.
    let polys: Polygons = vec![Polygon::from_points(vec![
        Point::new_scale(0., 0.),
        Point::new_scale(10., 0.),
        Point::new_scale(10., 10.),
        Point::new_scale(0., 10.),
    ])];
    let spacing = scaled(1.0);

    // With a non-zero interface angle the ternary condition is true on both
    // parities, so both layers get the very same angle. A correct implementation
    // would rotate one of them by the interface angle instead.
    support_params.interface_angle = 0.5;
    let even = generate_support_infill_lines(&polys, &support_params, true, 0, spacing);
    let odd = generate_support_infill_lines(&polys, &support_params, true, 1, spacing);
    assert!(
        !even.is_empty() && !odd.is_empty(),
        "the filler produced no lines"
    );
    let bbox_even = crate::polygon::get_extents_polygons(&crate::polygon::to_polygons_from_polylines(&even));
    let bbox_odd = crate::polygon::get_extents_polygons(&crate::polygon::to_polygons_from_polylines(&odd));
    assert_eq!(
        bbox_even.size(),
        bbox_odd.size(),
        "the interface angle leaked into the filler angle"
    );

    // With interface_angle == 0 the parity alone decides the sign, so both
    // layers still produce lines - the bug is that the configured angle is never
    // part of the result.
    support_params.interface_angle = 0.0;
    let a = generate_support_infill_lines(&polys, &support_params, true, 0, spacing);
    let b = generate_support_infill_lines(&polys, &support_params, true, 1, spacing);
    assert!(!a.is_empty() && !b.is_empty());
}

/// `safe_union` must never turn a non-empty input into an empty output, even
/// when the input is a degenerate zero-area sliver that Clipper's union deletes.
///
/// Upstream's comment gives a six point example that loses vertices over
/// repeated unions; a single `union_` does not yet destroy it, so this uses the
/// end state of that process — three collinear points, which `union_` drops
/// outright.
#[test]
fn safe_union_recovers_an_area_destroying_union() {
    let sliver = Polygon::from_points(vec![
        Point::new(120410, 83599),
        Point::new(120399, 83618),
        Point::new(120384, 83643),
    ]);
    let input: Polygons = vec![sliver];
    assert!(
        crate::clipper_utils::union_(&input).is_empty(),
        "the fixture sliver must be destroyed by a plain union"
    );
    let out = safe_union(&input, &Polygons::new());
    assert!(
        !out.is_empty(),
        "safe_union must recover an area-destroying union"
    );
}

/// `create_layer_pathing`'s merge throttle divides bare integer constants by
/// *scaled* distances, so at the default 1e-6 scaling factor every term
/// truncates to zero and merging stays enabled on every layer.
#[test]
fn max_merge_every_x_layers_collapses_to_zero_at_the_default_scale() {
    use crate::support::tree_support_common::TreeSupportMeshGroupSettings;
    let mgs = TreeSupportMeshGroupSettings::default();
    let sp = SlicingParameters {
        layer_height: 0.2,
        first_object_layer_height: 0.2,
        ..Default::default()
    };
    let config = TreeSupportSettings::new(&mgs, &sp);
    let max_merge_every_x_layers = (5000 / config.maximum_move_distance.max(100))
        .min(1000 / config.maximum_move_distance_slow.max(20))
        .min(3000 / config.layer_height);
    assert_eq!(
        max_merge_every_x_layers, 0,
        "the merge throttle is expected to collapse to zero; \
         move {} slow {} layer_height {}",
        config.maximum_move_distance, config.maximum_move_distance_slow, config.layer_height
    );
}

/// The end-to-end counterpart of
/// [`tree_nodes_are_grown_under_each_overhang_shelf`].
///
/// This fixture is also the one that reaches
/// `crate::mutable_polygon::clip_narrow_corner`'s preserved `t >= 1` case
/// through `organic_draw_branches` -> `smooth_outward`; see
/// `clip_narrow_corner_shifts_past_p02_when_the_far_side_went_stale` for the
/// reduced fixture and the reasoning.
#[test]
fn tree_support_is_generated_under_each_overhang_shelf() {
    let mut f = SlicedFixture::slice_tree("M2_overhang_shelves.stl", false, |_| {});
    let shelves = shelf_zs(&f.layers);
    assert!(
        shelves.len() >= 2,
        "expected at least two shelves, found {shelves:?}"
    );
    let out = f.generate_tree();
    let with_material = tree_layers_with_material(&out);
    assert!(
        !with_material.is_empty(),
        "the overhang shelves must produce tree support layers"
    );
    for z in &shelves {
        if *z < f.slicing_params.first_print_layer_height + EPSILON {
            continue;
        }
        let supported_below = with_material
            .iter()
            .any(|(sz, _)| *sz < *z - EPSILON && *sz > *z - 5.0);
        assert!(
            supported_below,
            "no tree support in the 5 mm below the shelf at z = {z}"
        );
    }
    let object_top = f.layers.last().expect("non-empty").print_z;
    let highest_support = with_material.iter().map(|(z, _)| *z).fold(f64::MIN, f64::max);
    assert!(
        highest_support < object_top + EPSILON,
        "tree support at z = {highest_support} is above the object top {object_top}"
    );
}

// ===========================================================================
// End to end through `Print::process()`
// ===========================================================================
//
// The tests above drive the two generators directly. These drive the whole
// pipeline — `Print::apply` -> `Print::validate` -> `Print::process()` — which is
// the path a real slice takes, and the one that
// `Print::object_generate_support_material` sits on. Until that step gained
// `PrintObject::_generate_support_material()`'s dispatch it only cleared the
// support layers, so a real slice produced no support for any model however well
// the generators themselves were tested.

/// Slice `stl` end to end with support enabled and return the `Print`.
fn process_with_support(stl: &str, tweak: impl FnOnce(&mut DynamicPrintConfig)) -> Print {
    let model = load_model(stl);
    let mut config = ender3_s1_config();
    enable_grid_supports(&mut config);
    tweak(&mut config);
    let mut print = Print::new();
    print.apply(&model, config);
    let err = print.validate(None);
    assert!(err.is_empty(), "validate {stl}: {}", err.string);
    print.process().expect("Print::process()");
    print
}

/// Every support layer that carries extrusions, as `(print_z, path count)`.
fn processed_support_layers(print: &Print) -> Vec<(f64, usize)> {
    print.objects()[0]
        .support_layers()
        .iter()
        .filter(|l| !l.support_fills.entities.is_empty())
        .map(|l| (l.layer.print_z, l.support_fills.entities.len()))
        .collect()
}

/// The shared body of the two style-specific end-to-end tests: a real
/// `process()` run must install support layers that carry toolpaths, that rise
/// from the build plate to under the shelves, and that never sit above the
/// object.
fn assert_support_clears_the_shelves(print: &Print) {
    let object = &print.objects()[0];
    let layers = object.layers().to_vec();
    let shelves = shelf_zs(&layers);
    assert!(
        shelves.len() >= 2,
        "expected at least two shelves, found {shelves:?}"
    );

    let with_paths = processed_support_layers(print);
    assert!(
        !with_paths.is_empty(),
        "Print::process() installed no support toolpaths; support_layers = {}",
        object.support_layers().len()
    );

    let first_h = object.slicing_parameters().first_print_layer_height;
    for z in &shelves {
        if *z < first_h + EPSILON {
            // The bed carries the first layer; nothing to support there.
            continue;
        }
        assert!(
            with_paths
                .iter()
                .any(|(sz, _)| *sz < *z - EPSILON && *sz > *z - 5.0),
            "no support in the 5 mm below the shelf at z = {z}; support at {:?}",
            with_paths.iter().map(|(z, _)| *z).collect::<Vec<_>>()
        );
    }

    // The support clears the object in Z at both ends: it starts on the build
    // plate and stops below the top of the object.
    let lowest = with_paths.iter().map(|(z, _)| *z).fold(f64::MAX, f64::min);
    let highest = with_paths.iter().map(|(z, _)| *z).fold(f64::MIN, f64::max);
    let layer_h = object.slicing_parameters().layer_height;
    assert!(
        lowest <= first_h + layer_h + EPSILON,
        "the support does not reach the build plate; lowest layer at z = {lowest}"
    );
    let object_top = layers.last().expect("non-empty").print_z;
    assert!(
        highest < object_top + EPSILON,
        "support at z = {highest} is above the object top {object_top}"
    );
}

/// A full `Print::process()` with a classic (grid) support style installs
/// support layers on the `PrintObject`.
#[test]
fn process_generates_classic_support_layers() {
    let print = process_with_support("M2_overhang_shelves.stl", |_| {});
    assert_support_clears_the_shelves(&print);
}

/// The same, with the organic tree style. `SupportParameters` resolves
/// `smsDefault` to `smsTreeOrganic` for any `is_tree()` support type, which is
/// the branch `PrintObject::_generate_support_material()` hands to
/// `generate_tree_support_3d`.
#[test]
fn process_generates_tree_support_layers() {
    let print = process_with_support("M2_overhang_shelves.stl", |c| {
        c.set_key_value("support_type", ConfigOption::enum_value(SupportType::TreeAuto));
        c.set_key_value(
            "support_style",
            ConfigOption::enum_value(SupportMaterialStyle::TreeOrganic),
        );
    });
    assert_support_clears_the_shelves(&print);
}

/// The milestone is idempotent and honours its guard: with support disabled a
/// full `process()` installs nothing, and re-running `process()` does not
/// duplicate the layers of a run that did.
#[test]
fn process_installs_no_support_when_it_is_disabled() {
    let model = load_model("M2_overhang_shelves.stl");
    let mut config = ender3_s1_config();
    enable_grid_supports(&mut config);
    config.set_key_value("enable_support", ConfigOption::Bool(false));
    config.set_key_value("support_type", ConfigOption::enum_value(SupportType::Normal));
    config.set_key_value("raft_layers", ConfigOption::Int(0));
    let mut print = Print::new();
    print.apply(&model, config);
    assert!(print.validate(None).is_empty());
    print.process().expect("Print::process()");
    assert!(
        print.objects()[0].support_layers().is_empty(),
        "support was generated for an object that asked for none"
    );
}

/// `posSupportMaterial` is a milestone: a second `process()` must leave the same
/// layers behind rather than appending to them.
#[test]
fn re_processing_does_not_duplicate_support_layers() {
    let mut print = process_with_support("M2_overhang_shelves.stl", |_| {});
    let before: Vec<f64> = print.objects()[0]
        .support_layers()
        .iter()
        .map(|l| l.layer.print_z)
        .collect();
    assert!(!before.is_empty());
    print.process().expect("second Print::process()");
    let after: Vec<f64> = print.objects()[0]
        .support_layers()
        .iter()
        .map(|l| l.layer.print_z)
        .collect();
    assert_eq!(before, after);
}

// ===========================================================================
// The BBS non-organic tree styles (`crate::support::tree_support`)
// ===========================================================================
//
// `TreeSlim`, `TreeStrong` and `TreeHybrid` used to produce no support at all:
// `Print::object_generate_support_material` routed only `TreeOrganic` to a
// generator and left the other three with an empty layer vector. These tests
// drive `generate_tree_support` on the same `SupportObjectView` that
// `Print::object_generate_support_material` builds, so they exercise exactly
// what that dispatch will hand over.

use crate::support::tree_support::{
    generate_tree_support, is_support_necessary, machine_border, SupportNecessaryType,
    TreeSupportEnvironment, TreeSupportOutput as BbsTreeSupportOutput,
};

impl SlicedFixture {
    /// The environment `generate_tree_support` needs and
    /// [`SupportObjectView`] does not carry.
    fn bbs_env(&self) -> TreeSupportEnvironment {
        TreeSupportEnvironment {
            machine_border: machine_border(&self.print_config, self.instance_shift),
            object_bounding_box: self.object_bbox,
        }
    }

    fn generate_tree_bbs(&mut self) -> BbsTreeSupportOutput {
        let support_params = self.support_params();
        let env = self.bbs_env();
        let mut view = self.tree_view();
        generate_tree_support(&mut view, &support_params, &env)
    }
}

/// Slice `stl` with the BBS tree style `style` selected.
fn slice_bbs_tree(stl: &str, style: SupportMaterialStyle) -> SlicedFixture {
    SlicedFixture::slice_tree(stl, false, |c| {
        c.set_key_value("support_style", ConfigOption::enum_value(style));
    })
}

/// The three non-organic tree styles, in the order
/// `SupportMaterialStyle` declares them.
const BBS_TREE_STYLES: [SupportMaterialStyle; 3] = [
    SupportMaterialStyle::TreeSlim,
    SupportMaterialStyle::TreeStrong,
    SupportMaterialStyle::TreeHybrid,
];

/// Every support area of a BBS tree layer: base, roof, roof-1st-layer and
/// floor merged into one set. `TreeSupport` never fills `support_islands` —
/// that is the classic generator's field — so the areas have to be read from
/// the four vectors `draw_circles` writes.
fn bbs_layer_areas(layer: &crate::layer::SupportLayer) -> ExPolygons {
    let mut out = ExPolygons::new();
    out.extend(layer.base_areas.iter().cloned());
    out.extend(layer.roof_areas.iter().cloned());
    out.extend(layer.roof_1st_layer.iter().cloned());
    out.extend(layer.floor_areas.iter().cloned());
    crate::clipper_utils::union_ex(&out)
}

/// `(print_z, area in mm^2)` for every BBS tree support layer that carries
/// area.
fn bbs_layers_with_material(out: &BbsTreeSupportOutput) -> Vec<(f64, f64)> {
    out.support_layers
        .iter()
        .filter_map(|l| {
            let a = bbs_layer_areas(l);
            if a.is_empty() {
                None
            } else {
                Some((l.layer.print_z, island_area_mm2(&a)))
            }
        })
        .collect()
}

/// The three BBS tree styles each produce support under both shelves of
/// `M2_overhang_shelves.stl`, none of it in open air above the object.
///
/// This is the regression the whole port exists for: before
/// `crate::support::tree_support` landed, all three styles returned an empty
/// support layer vector.
#[test]
fn every_bbs_tree_style_supports_both_overhang_shelves() {
    for style in BBS_TREE_STYLES {
        let mut f = slice_bbs_tree("M2_overhang_shelves.stl", style);
        let shelves = shelf_zs(&f.layers);
        assert!(
            shelves.len() >= 2,
            "{style:?}: expected at least two shelves, found {shelves:?}"
        );
        let object_top = f.layers.last().expect("non-empty").print_z;
        let first_h = f.slicing_params.first_print_layer_height;
        let out = f.generate_tree_bbs();

        let with_material = bbs_layers_with_material(&out);
        assert!(
            !with_material.is_empty(),
            "{style:?}: the overhang shelves produced no tree support layers"
        );

        for z in &shelves {
            if *z < first_h + EPSILON {
                // The bed carries the first layer; nothing to support there.
                continue;
            }
            assert!(
                with_material
                    .iter()
                    .any(|(sz, _)| *sz < *z - EPSILON && *sz > *z - 5.0),
                "{style:?}: no tree support in the 5 mm below the shelf at z = {z}; \
                 support at {:?}",
                with_material.iter().map(|(z, _)| *z).collect::<Vec<_>>()
            );
        }

        let highest = with_material.iter().map(|(z, _)| *z).fold(f64::MIN, f64::max);
        assert!(
            highest < object_top + EPSILON,
            "{style:?}: tree support at z = {highest} floats above the object top {object_top}"
        );
    }
}

/// No BBS tree support area may overlap the object slice at the same Z: that
/// is what `support_object_xy_distance` and `support_top_z_distance` are for,
/// and `draw_circles` enforces it by subtracting `get_collision`.
#[test]
fn bbs_tree_support_never_intersects_the_object_at_the_same_z() {
    for style in BBS_TREE_STYLES {
        let mut f = slice_bbs_tree("M2_overhang_shelves.stl", style);
        let out = f.generate_tree_bbs();
        for sl in &out.support_layers {
            let areas = bbs_layer_areas(sl);
            if areas.is_empty() {
                continue;
            }
            let Some(object_slices) = object_slices_at(&f.layers, sl.layer.print_z) else {
                continue;
            };
            let overlap = intersection_ex(&areas, object_slices, ApplySafetyOffset::No);
            let overlap_mm2 = island_area_mm2(&overlap);
            assert!(
                overlap_mm2 < 1e-6,
                "{style:?}: tree support at z = {} intersects the object by {overlap_mm2} mm^2",
                sl.layer.print_z
            );
        }
    }
}

/// The branches of `M11_twin_pillar_cap.stl` must reach the cap and be
/// anchored on the build plate: support exists both in the 5 mm under the cap
/// and on the first layer.
#[test]
fn bbs_tree_support_reaches_the_twin_pillar_cap_and_is_anchored_to_the_bed() {
    for style in BBS_TREE_STYLES {
        let mut f = slice_bbs_tree("M11_twin_pillar_cap.stl", style);
        // The cap is the layer where the slice area jumps: the two pillars
        // suddenly become one bridge.
        let cap_z = shelf_zs(&f.layers)
            .into_iter()
            .find(|z| *z > f.slicing_params.first_print_layer_height + EPSILON)
            .expect("M11 must have a cap");
        let first_h = f.slicing_params.first_print_layer_height;
        let layer_h = f.slicing_params.layer_height;
        let out = f.generate_tree_bbs();
        let with_material = bbs_layers_with_material(&out);
        assert!(
            !with_material.is_empty(),
            "{style:?}: M11 produced no tree support"
        );

        assert!(
            with_material
                .iter()
                .any(|(z, _)| *z < cap_z - EPSILON && *z > cap_z - 5.0),
            "{style:?}: no tree support in the 5 mm below the cap at z = {cap_z}; \
             support at {:?}",
            with_material.iter().map(|(z, _)| *z).collect::<Vec<_>>()
        );

        let lowest = with_material.iter().map(|(z, _)| *z).fold(f64::MAX, f64::min);
        assert!(
            lowest <= first_h + layer_h + EPSILON,
            "{style:?}: the branches are not anchored to the bed; \
             lowest support layer at z = {lowest}"
        );
    }
}

/// A plain 20 mm cube has no overhang at all, so every BBS tree style must
/// produce essentially no support.
#[test]
fn a_plain_cube_produces_no_bbs_tree_support() {
    for style in BBS_TREE_STYLES {
        let mut f = slice_bbs_tree("M1_calibration_cube_20mm.stl", style);
        let out = f.generate_tree_bbs();
        let total: f64 = bbs_layers_with_material(&out).iter().map(|(_, a)| *a).sum();
        assert!(
            total < 1.0,
            "{style:?}: a plain cube produced {total} mm^2 of tree support"
        );
    }
}

/// `generate_toolpaths` turns the areas into extrusions: a shelf fixture must
/// come back with support layers that carry paths, not just polygons.
#[test]
fn bbs_tree_support_areas_are_turned_into_toolpaths() {
    for style in BBS_TREE_STYLES {
        let mut f = slice_bbs_tree("M2_overhang_shelves.stl", style);
        let out = f.generate_tree_bbs();
        let with_paths = out
            .support_layers
            .iter()
            .filter(|l| !l.support_fills.entities.is_empty())
            .count();
        assert!(
            with_paths > 0,
            "{style:?}: {} support layers but none carry toolpaths",
            out.support_layers.len()
        );
    }
}

/// `PrintObject::is_support_necessary()`: the shelf fixture is a floating
/// cantilever, the plain cube is not.
#[test]
fn is_support_necessary_flags_the_shelves_and_clears_the_cube() {
    let mut f = slice_bbs_tree("M2_overhang_shelves.stl", SupportMaterialStyle::TreeSlim);
    let support_params = f.support_params();
    let env = f.bbs_env();
    let mut view = f.tree_view();
    assert_ne!(
        is_support_necessary(&mut view, &support_params, &env),
        SupportNecessaryType::NoNeedSupport,
        "M2_overhang_shelves must need support"
    );

    let mut f = slice_bbs_tree("M1_calibration_cube_20mm.stl", SupportMaterialStyle::TreeSlim);
    let support_params = f.support_params();
    let env = f.bbs_env();
    let mut view = f.tree_view();
    assert_eq!(
        is_support_necessary(&mut view, &support_params, &env),
        SupportNecessaryType::NoNeedSupport,
        "a plain cube must not need support"
    );
}

// ---------------------------------------------------------------------------
// Pinned upstream quirks
// ---------------------------------------------------------------------------

/// `plan_layer_heights` calls `add_tree_support_layer(nr, print_z, height,
/// print_z)` — the `height` and `print_z` arguments are swapped relative to the
/// declaration. It is harmless only because `draw_circles` overwrites both
/// fields for every layer it visits, which is every layer this creates.
#[test]
fn plan_layer_heights_passes_print_z_as_height() {
    let mut f = slice_bbs_tree("M2_overhang_shelves.stl", SupportMaterialStyle::TreeSlim);
    let out = f.generate_tree_bbs();
    // After `draw_circles` the swap is invisible: every surviving layer's
    // height is a real layer height, never a print_z.
    let max_h = out
        .support_layers
        .iter()
        .map(|l| l.layer.height)
        .fold(0.0f64, f64::max);
    let layer_h = f.slicing_params.max_suport_layer_height;
    assert!(
        max_h <= layer_h + EPSILON,
        "a support layer kept print_z as its height: {max_h} > {layer_h}"
    );
    assert!(
        out.support_layers.iter().all(|l| l.layer.height > EPSILON),
        "draw_circles must drop the zero-height layers"
    );
}

// ===========================================================================
// SupportSpotsGenerator::estimate_malformations
// ===========================================================================
//
// `posEstimateCurledExtrusions` used to complete without doing anything, so
// `Layer::curled_lines` was empty on every model. These tests drive the ported
// `estimate_malformations` over real sliced geometry.

use crate::support::support_spots_generator::{estimate_malformations, Params as CurlParams};

impl SlicedFixture {
    /// Run `estimate_malformations` over this fixture's layers and return, per
    /// layer, how many curled lines it recorded.
    fn curled_line_counts(&mut self) -> Vec<usize> {
        let params = CurlParams::new(
            self.print_config.filament_type(),
            self.object_config.inner_wall_acceleration() as f32,
            self.object_config.raft_layers(),
            self.object_config.brim_type(),
            self.object_config.brim_width() as f32,
        );
        estimate_malformations(
            &mut self.layers,
            &self.regions,
            &self.print_config,
            &self.object_config,
            &params,
        );
        self.layers.iter().map(|l| l.curled_lines.len()).collect()
    }
}

/// A sloping wall curls: `M10_dome.stl` steps outward a fraction of a line
/// width per layer, which is exactly the `malformation_distance_factors`
/// window, so `estimate_malformations` must record curled lines on it.
/// A mild overhang curls: the deck edges of `M3_bridge_pillars.stl` jut out
/// over air by a fraction of a line width, which is exactly the
/// `malformation_distance_factors` window, so `estimate_malformations` records
/// curled lines there.
///
/// A *steep* overhang does not: the shelves of `M2_overhang_shelves.stl` jut out
/// by several millimetres, far past the window's upper factor of `1.1 *
/// flow_width`, and a dome only ever shrinks, so neither produces a curled line.
/// That is upstream's model — a 90 degree overhang is bridged, not curled.
#[test]
fn a_mild_overhang_records_curled_lines() {
    let mut f = SlicedFixture::slice_upto("M3_bridge_pillars.stl", true, |c| {
        c.set_key_value("enable_support", ConfigOption::Bool(false));
    });
    let counts = f.curled_line_counts();
    let total: usize = counts.iter().sum();
    assert!(
        total > 0,
        "the bridge deck must produce curled lines; per-layer counts {counts:?}"
    );
    // Every recorded line is above the tolerance and inside the object's
    // footprint.
    let mut bbox = crate::bounding_box::BoundingBox::new();
    for l in &f.layers {
        for e in &l.lslices {
            bbox.merge_bbox(&crate::expolygon::get_extents(e));
        }
    }
    let bbox = bbox.inflated(crate::libslic3r::scale_(1.0));
    for l in &f.layers {
        for cl in &l.curled_lines {
            assert!(
                cl.curled_height > 0.1,
                "a recorded line must exceed curling_tolerance_limit, got {}",
                cl.curled_height
            );
            assert!(bbox.contains(cl.a) && bbox.contains(cl.b));
        }
    }
    // The first layer has nothing below it, so it can never curl.
    assert_eq!(counts[0], 0, "the first layer cannot curl");
}

/// A plain cube has vertical walls: every external perimeter sits directly on
/// the one below, the distance is far below the low `malformation_distance_factor`
/// and nothing curls.
#[test]
fn a_vertical_wall_records_no_curled_lines() {
    let mut f = SlicedFixture::slice_upto("M1_calibration_cube_20mm.stl", true, |c| {
        c.set_key_value("enable_support", ConfigOption::Bool(false));
    });
    let counts = f.curled_line_counts();
    let total: usize = counts.iter().sum();
    assert_eq!(
        total, 0,
        "a 20 mm cube must not curl; per-layer counts {counts:?}"
    );
}

/// `estimate_malformations` clears `curled_lines` before it refills them, so
/// running it twice leaves the same result rather than doubling it. Upstream
/// relies on that: `PrintObject::estimate_curled_extrusions()` never calls
/// `set_done`, so the pass re-runs on every `process()`.
#[test]
fn estimate_malformations_is_idempotent() {
    let mut f = SlicedFixture::slice_upto("M3_bridge_pillars.stl", true, |c| {
        c.set_key_value("enable_support", ConfigOption::Bool(false));
    });
    let first = f.curled_line_counts();
    let second = f.curled_line_counts();
    assert_eq!(first, second);
}

// ---------------------------------------------------------------------------
// Painted vertical support enforcers: `m_vertical_enforcer_points`
// ---------------------------------------------------------------------------
//
// A painted facet that is *vertical* projects into neither slab set, so
// `slice_mesh_slabs` reports it only through its `vertical_points`
// out-parameter (`TriangleMeshSlicer.cpp:2136-2139`) and it reaches a support
// generator only as `TreeSupport::m_vertical_enforcer_points`. That makes these
// tests sharp: drop the field and a painted vertical wall has **no** effect at
// all, so every assertion below fails rather than drifting.
//
// The values injected here are what `project_and_append_custom_facets` would
// hand the view: XY already scaled and held in an `f32`, Z in millimetres.

use crate::point::Vec3f;
use crate::print_config::SupportMaterialInterfacePattern;
use crate::support::tree_support::{
    detect_overhangs_for_organic, SupportNodeId, SupportNodeStorage, TreeSupport,
};

/// Scaled X of the injected point: 1 mm. Exactly representable in `f32`, so the
/// consumers' truncating `as CoordT` is the identity on it.
const VE_X: f32 = 1_000_000.0;
/// Scaled Y of the injected point: 2 mm.
const VE_Y: f32 = 2_000_000.0;

impl SlicedFixture {
    /// Slice with the **BBS node-graph** tree generator rather than the organic
    /// one: `tree(manual)` + `tree_strong` is the pair that reaches
    /// [`TreeSupport::generate_contact_points`].
    fn slice_tree_bbs(stl: &str) -> Self {
        Self::slice_tree(stl, false, |c| {
            c.set_key_value("support_type", ConfigOption::enum_value(SupportType::Tree));
            c.set_key_value(
                "support_style",
                ConfigOption::enum_value(SupportMaterialStyle::TreeStrong),
            );
        })
    }

    /// `TreeSupport::generate()` up to and including `generate_contact_points`,
    /// in that order, handing back the node graph it seeded.
    fn tree_contact_points(&mut self) -> (Vec<Vec<SupportNodeId>>, SupportNodeStorage) {
        let support_params = self.support_params();
        let bbox = self.object_bbox;
        let border = machine_border(&self.print_config, self.instance_shift);
        let mut view = self.tree_view();
        let mut ts = TreeSupport::new(&view, &support_params, border);
        ts.detect_overhangs(&mut view, false);
        ts.create_tree_support_layers();
        ts.alloc_tree_support_data(&view);
        ts.generate_contact_points(&view, &bbox);
        (
            std::mem::take(&mut ts.contact_nodes),
            std::mem::take(&mut ts.nodes),
        )
    }

    /// The lowest object layer `L >= 1` that the automatic detection leaves
    /// without a contact node, so that an injected vertical-enforcer point at
    /// `zs[L]` is the *only* node on `contact_nodes[L - 1]`.
    fn first_bare_contact_layer(control: &[Vec<SupportNodeId>]) -> usize {
        (1..control.len())
            .find(|&l| control[l - 1].is_empty())
            .expect("some layer carries no contact node")
    }
}

/// One vertical-enforcer point seeds exactly one contact node, on the layer
/// `lower_bound` picks, at its own XY, and carries the four properties the call
/// site's defaulted arguments produce: a radius of **0** (upstream passes
/// `false` for `double radius`), `is_sharp_tail` (upstream fakes it so the
/// contact distance is 0), `add_interface = true` (the parameter's default), and
/// the scaled normal as `skin_direction`.
#[test]
fn a_vertical_enforcer_point_seeds_one_tree_contact_node_at_its_own_xy() {
    let mut f = SlicedFixture::slice_tree_bbs("M2_overhang_shelves.stl");
    let zs = crate::layer::zs_from_layers(&f.layers);
    let (control, _) = f.tree_contact_points();
    let layer_nr = SlicedFixture::first_bare_contact_layer(&control);

    f.vertical_enforcer_points = vec![Vec3f::new(VE_X, VE_Y, zs[layer_nr])];
    let (painted, nodes) = f.tree_contact_points();

    let seeded = &painted[layer_nr - 1];
    assert_eq!(
        seeded.len(),
        1,
        "one vertical enforcer point must seed one node on layer {}, got {}",
        layer_nr - 1,
        seeded.len()
    );
    let node = &nodes[seeded[0]];
    assert_eq!(
        node.position,
        Point::new(VE_X as crate::libslic3r::CoordT, VE_Y as crate::libslic3r::CoordT),
        "the node must sit at `to_2d(pt).cast<coord_t>()`; a `scaled()` here would be 1e6x out"
    );
    assert_eq!(node.radius, 0.0, "upstream passes `false` for `double radius`");
    assert!(
        node.is_sharp_tail,
        "upstream sets `is_sharp_tail = true` before each vertical-enforcer insert"
    );
    assert_eq!(
        node.skin_direction,
        Point::new(crate::libslic3r::scaled(1.0), 0),
        "skin_direction is `scaled(to_2d(normal))` of the facet's +X unit normal"
    );
    assert_eq!(
        node.support_roof_layers_below,
        f.object_config.support_interface_top_layers() + 2,
        "`add_interface` defaults to true, so roof_layers is support_roof_layers + 1"
    );
    assert_eq!(
        node.distance_to_top, -1,
        "a virtual contact node: -gap_layers, and the fixture's top z distance is non-zero"
    );

    // Nothing else moved.
    assert_eq!(control.len(), painted.len());
    for (l, (c, p)) in control.iter().zip(painted.iter()).enumerate() {
        if l != layer_nr - 1 {
            assert_eq!(c.len(), p.len(), "layer {l} gained or lost nodes");
        }
    }
}

/// `lower_bound` is bounds-checked at both ends (`layer_nr > 0 && layer_nr <
/// contact_nodes.size()`): a point below the first slice plane lands on index 0
/// and a point above the last one lands on `zs.size()`. Both are dropped.
#[test]
fn a_vertical_enforcer_point_outside_the_layer_stack_seeds_nothing() {
    let mut f = SlicedFixture::slice_tree_bbs("M2_overhang_shelves.stl");
    let zs = crate::layer::zs_from_layers(&f.layers);
    let (control, _) = f.tree_contact_points();
    let total = |g: &[Vec<SupportNodeId>]| g.iter().map(|l| l.len()).sum::<usize>();

    for (what, z) in [
        ("below the first slice plane", zs[0] - 1.0),
        ("exactly the first slice plane", zs[0]),
        ("above the last slice plane", zs[zs.len() - 1] + 1.0),
    ] {
        f.vertical_enforcer_points = vec![Vec3f::new(VE_X, VE_Y, z)];
        let (painted, _) = f.tree_contact_points();
        assert_eq!(
            total(&painted),
            total(&control),
            "a point {what} (z = {z}) must seed no node"
        );
    }
}

/// The organic path takes the same points as 0.5 mm circles appended to its
/// overhangs (`TreeSupport3D.cpp:3405-3419`). The segment count pins the
/// upstream quirk: `make_circle(scale_(0.5), SUPPORT_TREE_CIRCLE_RESOLUTION)`
/// passes the resolution constant `25` as `make_circle`'s **error**, in scaled
/// units, so the circle has `ceil(2*pi / (2*acos(1 - 25/500000)))` = 315
/// segments, not 25.
#[test]
fn the_organic_overhangs_gain_a_315_segment_circle_at_each_vertical_enforcer_point() {
    let mut f = SlicedFixture::slice_tree("M2_overhang_shelves.stl", false, |_| {});
    let zs = crate::layer::zs_from_layers(&f.layers);
    let support_params = f.support_params();
    let control = {
        let mut view = f.tree_view();
        detect_overhangs_for_organic(&mut view, &support_params)
    };
    // A layer in the lower quarter of the column, below the first shelf.
    let layer_nr = control.len() / 4;

    f.vertical_enforcer_points = vec![Vec3f::new(VE_X, VE_Y, zs[layer_nr])];
    let painted = {
        let mut view = f.tree_view();
        detect_overhangs_for_organic(&mut view, &support_params)
    };

    assert_eq!(control.len(), painted.len());
    for (l, (c, p)) in control.iter().zip(painted.iter()).enumerate() {
        let expected = c.len() + usize::from(l == layer_nr);
        assert_eq!(
            p.len(),
            expected,
            "layer {l}: {} polygons, expected {expected}",
            p.len()
        );
    }

    let circle = painted[layer_nr].last().expect("the appended circle");
    assert_eq!(
        circle.points.len(),
        315,
        "`SUPPORT_TREE_CIRCLE_RESOLUTION` is passed as make_circle's error, in scaled units"
    );
    let half = scaled(0.5);
    // Vertex 0 is `(cos 0 * radius, sin 0 * radius)` = `(radius, 0)` with no
    // rounding at all, translated by the point, so it is exact.
    assert_eq!(
        circle.points[0],
        Point::new(
            VE_X as crate::libslic3r::CoordT + half,
            VE_Y as crate::libslic3r::CoordT
        ),
        "the circle must be translated by `to_2d(pt).cast<coord_t>()`"
    );
    // The other vertices truncate toward zero, which costs at most one segment
    // sagitta (500000 * (1 - cos(pi/315)) = 25) on each side.
    let bb = crate::polygon::get_extents(circle);
    assert!(
        (bb.size().x - 2 * half).abs() <= 32 && (bb.size().y - 2 * half).abs() <= 32,
        "the circle must be 0.5 mm in radius, got {:?}",
        bb.size()
    );
}

/// The organic consumer writes straight into `out[layer_nr]`, so both halves of
/// its `layer_nr > 0 && layer_nr < layer_count()` guard are load-bearing there
/// (unlike the contact-point consumer, whose sampling loop starts at layer 1
/// and never reads bucket 0). A point on the first slice plane, or above the
/// last one, must add no circle to any layer.
#[test]
fn a_vertical_enforcer_point_outside_the_layer_stack_adds_no_organic_circle() {
    let mut f = SlicedFixture::slice_tree("M2_overhang_shelves.stl", false, |_| {});
    let zs = crate::layer::zs_from_layers(&f.layers);
    let support_params = f.support_params();
    let control: Vec<usize> = {
        let mut view = f.tree_view();
        detect_overhangs_for_organic(&mut view, &support_params)
            .iter()
            .map(|p| p.len())
            .collect()
    };

    for (what, z) in [
        ("below the first slice plane", zs[0] - 1.0),
        ("exactly the first slice plane", zs[0]),
        ("above the last slice plane", zs[zs.len() - 1] + 1.0),
    ] {
        f.vertical_enforcer_points = vec![Vec3f::new(VE_X, VE_Y, z)];
        let painted: Vec<usize> = {
            let mut view = f.tree_view();
            detect_overhangs_for_organic(&mut view, &support_params)
                .iter()
                .map(|p| p.len())
                .collect()
        };
        assert_eq!(
            painted, control,
            "a point {what} (z = {z}) must add no overhang polygon"
        );
    }
}

/// Paint `paint_supports = state` on every **vertical** facet of `volume` — the
/// facets whose three vertices project onto one 2D line, which is what
/// `slice_mesh_slabs` classifies as `FaceOrientation::Vertical`. Returns how
/// many were painted.
///
/// `"4"` is the whole-triangle ENFORCER string a project file carries.
fn paint_vertical_facets(volume: &mut crate::model::ModelVolume, state: &str) -> usize {
    let its = volume.mesh().its.clone();
    let mut annotation = crate::model::FacetsAnnotation::default();
    let mut painted = 0;
    for (i, t) in its.indices.iter().enumerate() {
        let v: Vec<_> = t.iter().map(|&j| its.vertices[j as usize]).collect();
        // The same test `slice_mesh_slabs` makes, in the same scaled integers.
        let s = 1.0 / crate::libslic3r::scaling_factor() as f32;
        let a = (
            (v[0].x * s) as crate::libslic3r::CoordT,
            (v[0].y * s) as crate::libslic3r::CoordT,
        );
        let b = (
            (v[1].x * s) as crate::libslic3r::CoordT,
            (v[1].y * s) as crate::libslic3r::CoordT,
        );
        let c = (
            (v[2].x * s) as crate::libslic3r::CoordT,
            (v[2].y * s) as crate::libslic3r::CoordT,
        );
        let d = (b.0 - a.0) * (c.1 - b.1) - (b.1 - a.1) * (c.0 - b.0);
        if d != 0 || v[0] == v[1] || v[0] == v[2] || v[1] == v[2] {
            continue;
        }
        annotation.set_triangle_from_string(i as i32, state);
        painted += 1;
    }
    volume.supported_facets = annotation;
    painted
}

/// Total support area over every support layer, in mm². The BBS node-graph
/// generator writes the tree fields (`base_areas` / `roof_areas` /
/// `roof_1st_layer` / `floor_areas`) rather than `support_islands`, which only
/// `generate_support_toolpaths` fills.
fn total_support_area_mm2(print: &Print) -> f64 {
    print.objects()[0]
        .support_layers()
        .iter()
        .map(|l| {
            island_area_mm2(&l.base_areas)
                + island_area_mm2(&l.roof_areas)
                + island_area_mm2(&l.roof_1st_layer)
                + island_area_mm2(&l.floor_areas)
        })
        .sum()
}

/// End to end, through `Print::process()` and therefore through the
/// `print/process.rs` wiring: a painted **vertical** wall is support-enforcing
/// only via `m_vertical_enforcer_points`. In `tree(manual)` the automatic
/// detection contributes nothing, so the control supports nothing at all and
/// every square millimetre measured here arrives through the new field.
#[test]
fn a_painted_vertical_enforcer_wall_makes_the_tree_generator_build_support() {
    let run = |paint: bool| {
        let mut model = load_model("M2_overhang_shelves.stl");
        if paint {
            let n = paint_vertical_facets(&mut model.objects[0].volumes[0], "4");
            assert!(n > 0, "the shelves model must have vertical facets to paint");
        }
        let mut config = ender3_s1_config();
        enable_tree_supports(&mut config);
        config.set_key_value("support_type", ConfigOption::enum_value(SupportType::Tree));
        config.set_key_value(
            "support_style",
            ConfigOption::enum_value(SupportMaterialStyle::TreeStrong),
        );
        let mut print = Print::new();
        print.apply(&model, config);
        let err = print.validate(None);
        assert!(err.is_empty(), "validate: {}", err.string);
        print.process().expect("process");
        total_support_area_mm2(&print)
    };

    let control = run(false);
    assert!(
        control < 1.0,
        "tree(manual) with nothing painted must support nothing, got {control} mm²"
    );
    let painted = run(true);
    assert!(
        painted > 50.0,
        "a painted vertical enforcer wall produced only {painted} mm² of support"
    );
}

// ---------------------------------------------------------------------------
// The `Support/*` half of the 05533a7fd3 -> v2.3.2 pin delta
// ---------------------------------------------------------------------------

/// `398c72dd6`, "fix crash when xy_dist = 0 for organic tree"
/// (`TreeModelVolumes.cpp:668`). `xy_min_distance` is
/// `min(support_xy_distance, support_xy_distance_overhang)`, so a zero
/// `support_object_xy_distance` takes it to 0; a radius-0 avoidance task then
/// has `move_step == 0` and `round_up_divide` divides by it. In C++ that is
/// undefined behaviour and in Rust it is a panic, which is what this test
/// catches.
#[test]
fn an_organic_tree_with_zero_xy_distance_does_not_divide_by_zero() {
    let mut f = SlicedFixture::slice_tree("M2_overhang_shelves.stl", false, |c| {
        c.set_key_value("support_object_xy_distance", ConfigOption::Float(0.0));
    });
    let out = f.generate_tree();
    assert!(
        !out.support_layers.is_empty(),
        "the shelves must still produce support layers with xy distance 0"
    );
}

/// `5093a3dab`, "Add Rectilinear Interlaced Support for Normal support type"
/// (`SupportCommon.cpp:1578-1581`). The hunk moves `smipRectilinearInterlaced`
/// ahead of the `smsGrid` test, so with the **grid** style an interlaced
/// interface now alternates its angle per interface layer instead of being
/// pinned to the fixed `interface_angle`. Grid + interlaced is the only
/// combination the hunk changes, and this walks the whole 2x3 matrix so that is
/// visible: before the hunk the first row's three entries were all
/// `interface_angle`.
#[test]
fn an_interlaced_interface_alternates_its_angle_even_under_the_grid_style() {
    use crate::support::support_common::support_interface_angle;
    let mut f = SlicedFixture::slice("M2_overhang_shelves.stl", |c| {
        c.set_key_value("enable_support", ConfigOption::Bool(true));
        c.set_key_value("support_type", ConfigOption::enum_value(SupportType::NormalAuto));
    });
    let params = f.support_params();
    let fixed = params.interface_angle;
    let even = params.raft_interface_angle(0);
    let odd = params.raft_interface_angle(1);
    assert_ne!(even, odd, "the raft interface angle must alternate at all");
    assert_ne!(fixed, even, "it must also differ from the fixed angle");

    for (style, pattern, want_even, want_odd, what) in [
        (
            SupportMaterialStyle::Grid,
            SupportMaterialInterfacePattern::RectilinearInterlaced,
            even,
            odd,
            "grid + interlaced is the case the hunk changed: alternating, not fixed",
        ),
        (
            SupportMaterialStyle::Grid,
            SupportMaterialInterfacePattern::Rectilinear,
            fixed,
            fixed,
            "grid + rectilinear stays fixed",
        ),
        (
            SupportMaterialStyle::Grid,
            SupportMaterialInterfacePattern::Auto,
            fixed,
            fixed,
            "grid + auto stays fixed",
        ),
        (
            SupportMaterialStyle::TreeOrganic,
            SupportMaterialInterfacePattern::RectilinearInterlaced,
            even,
            odd,
            "organic + interlaced alternates, as it already did",
        ),
        (
            SupportMaterialStyle::TreeOrganic,
            SupportMaterialInterfacePattern::Rectilinear,
            fixed,
            fixed,
            "organic + rectilinear stays fixed",
        ),
        (
            SupportMaterialStyle::TreeOrganic,
            SupportMaterialInterfacePattern::Auto,
            even,
            odd,
            "organic + auto alternates",
        ),
    ] {
        let mut params = params.clone();
        params.support_style = style;
        assert!(f
            .object_config
            .set_option("support_interface_pattern", ConfigOption::enum_value(pattern)));
        assert_eq!(
            support_interface_angle(&params, &f.object_config, 0),
            want_even,
            "{what} (interface_id 0)"
        );
        assert_eq!(
            support_interface_angle(&params, &f.object_config, 1),
            want_odd,
            "{what} (interface_id 1)"
        );
    }
}

/// `0c666da43` / `5e30783dc`, "Enabling base patterns (infill) for Organic
/// supports" (`SupportCommon.cpp:1748-1751`). The hollow single-sheath branch
/// is now reached only for `support_base_pattern` of hollow or default; any
/// other pattern falls through to the ordinary filler and becomes the base
/// infill. Before the hunk, every organic support was hollow whatever the
/// pattern said, so these two runs were identical.
#[test]
fn an_organic_support_takes_its_base_pattern_as_infill() {
    let fills = |pattern: SupportMaterialPattern| {
        let mut f = SlicedFixture::slice_tree("M2_overhang_shelves.stl", false, |c| {
            c.set_key_value("support_base_pattern", ConfigOption::enum_value(pattern));
        });
        let out = f.generate_tree();
        out.support_layers
            .iter()
            .map(|l| (support_fill_mm(l) * 1e6).round() as i64)
            .collect::<Vec<i64>>()
    };
    let hollow = fills(SupportMaterialPattern::None);
    let rectilinear = fills(SupportMaterialPattern::Rectilinear);
    let total = |v: &[i64]| v.iter().sum::<i64>();
    assert!(total(&hollow) > 0, "the hollow control must extrude some support");
    assert!(
        total(&rectilinear) > total(&hollow),
        "a rectilinear base must extrude more than a hollow one: {} vs {}",
        total(&rectilinear),
        total(&hollow)
    );
}

// ---------------------------------------------------------------------------
// `mirrored_sign`: a painted enforcer on a mirrored volume
// ---------------------------------------------------------------------------

/// Paint `paint_supports = state` on every down-facing facet of `volume` whose
/// three vertices lie at `z` with their X inside `x_range` (model coordinates,
/// before any volume transform). Returns how many were painted.
fn paint_underside_facets(
    volume: &mut crate::model::ModelVolume,
    state: &str,
    z: f32,
    x_range: (f64, f64),
) -> usize {
    let its = volume.mesh().its.clone();
    let mut annotation = crate::model::FacetsAnnotation::default();
    let mut painted = 0;
    for (i, t) in its.indices.iter().enumerate() {
        let v: Vec<_> = t.iter().map(|&j| its.vertices[j as usize]).collect();
        if v.iter().any(|q| (q.z - z).abs() > 1e-4) {
            continue;
        }
        if v.iter()
            .any(|q| (q.x as f64) < x_range.0 - 1e-4 || (q.x as f64) > x_range.1 + 1e-4)
        {
            continue;
        }
        // Down facing: the winding is clockwise seen from +Z.
        let d = (v[1].x - v[0].x) * (v[2].y - v[1].y) - (v[1].y - v[0].y) * (v[2].x - v[1].x);
        if d >= 0.0 {
            continue;
        }
        annotation.set_triangle_from_string(i as i32, state);
        painted += 1;
    }
    volume.supported_facets = annotation;
    painted
}

/// The model-space X band of the lower shelf of `M2_overhang_shelves.stl`, and
/// the band it lands in once the volume is mirrored in X.
const MIRROR_SHELF: (f64, f64) = (-27.5, -12.5);
const MIRROR_SHELF_MIRRORED: (f64, f64) = (12.5, 27.5);

/// Support-island area, in mm², inside a model-space X band.
fn support_area_in_x_band(print: &Print, x_range: (f64, f64)) -> f64 {
    use crate::libslic3r::scale_;
    let big = scale_(1000.0) as crate::libslic3r::CoordT;
    let probe = Polygon::from_points(vec![
        Point::new(scale_(x_range.0) as crate::libslic3r::CoordT, -big),
        Point::new(scale_(x_range.1) as crate::libslic3r::CoordT, -big),
        Point::new(scale_(x_range.1) as crate::libslic3r::CoordT, big),
        Point::new(scale_(x_range.0) as crate::libslic3r::CoordT, big),
    ]);
    print.objects()[0]
        .support_layers()
        .iter()
        .filter(|l| !l.support_islands.is_empty())
        .map(|l| {
            island_area_mm2(&intersection_ex(
                &l.support_islands,
                &probe,
                ApplySafetyOffset::No,
            ))
        })
        .sum()
}

/// What a painted support enforcer actually does on a **mirrored** volume.
///
/// `slice_mesh_slabs` compensates its 2D cross product with `mirrored_sign`
/// when the volume's transform has a negative determinant
/// (`TriangleMeshSlicer.cpp:2115`, `:2126`), so a mirrored volume's facets keep
/// the orientation their mesh winding gives them — which is what decides
/// whether a facet projects into the bottom slab at all. The loops are then
/// built from the mirrored geometry, so they come out **clockwise**, unlike the
/// seam path, which instead fixes the winding with
/// `its_transform(..., fix_left_handed = true)`.
///
/// Measured here: the loop really is clockwise, and it costs **nothing**. The
/// support is identical to the unmirrored run to the last digit, just in the
/// mirrored X band. The reason is
/// [`a_global_loop_reversal_does_not_change_a_clipper_union`]: every loop of the
/// projection is reversed together, and Clipper's non-zero union is invariant
/// under that, so the enforcers / blockers survive unchanged through the
/// `union_` / `intersection` / `diff` that all three support generators put
/// them through.
///
/// The latent risk this pins instead: a consumer that reads the orientation of
/// `enforcers_layers` / `blockers_layers` *directly* — `is_counter_clockwise`,
/// `make_counter_clockwise`, an `ExPolygon` built by orientation rather than by
/// `PolyTree` nesting, or an `area()` without `abs` — would be wrong for a
/// mirrored volume. Adding one makes this test fail.
#[test]
fn a_painted_enforcer_on_a_mirrored_volume_supports_the_same_area() {
    /// `(clockwise loops, loops in all, support area in the -X band, in the +X
    /// band, over the whole object)`.
    type Measured = (usize, usize, f64, f64, f64);
    let run = |mirror: bool| -> Measured {
        let mut model = load_model("M2_overhang_shelves.stl");
        let n = paint_underside_facets(&mut model.objects[0].volumes[0], "4", 0.0, MIRROR_SHELF);
        assert_eq!(n, 2, "the shelf underside is two facets");
        if mirror {
            model.objects[0].volumes[0].mirror(crate::libslic3r::Axis::X);
        }
        model.objects[0].ensure_on_bed(false);
        // `mirrored_sign` reads the determinant of `trafo_centered() *
        // mv.get_matrix()`; the instance stays rigid, so the volume's own
        // determinant decides it.
        let vol_det = model.objects[0].volumes[0].get_matrix().linear.determinant();
        let inst_det = model.objects[0].instances[0].get_matrix().linear.determinant();
        assert!(inst_det > 0.0, "the instance must stay unmirrored");
        assert_eq!(
            vol_det < 0.0,
            mirror,
            "the mirror must reach the volume matrix, which is what `mirrored_sign` reads"
        );

        let mut config = ender3_s1_config();
        config.set_key_value("enable_support", ConfigOption::Bool(true));
        config.set_key_value("support_type", ConfigOption::enum_value(SupportType::Normal));
        let mut print = Print::new();
        print.apply(&model, config);
        let err = print.validate(None);
        assert!(err.is_empty(), "validate: {}", err.string);
        print.process().expect("process");

        // The enforcer polygons exactly as the three generators receive them.
        let enforcers = print.objects()[0].support_enforcers_with_custom_facets(&model.objects[0], None);
        let loops: Vec<&Polygon> = enforcers.iter().flatten().collect();
        let clockwise = loops.iter().filter(|p| p.area() < 0.0).count();
        let total: f64 = print.objects()[0]
            .support_layers()
            .iter()
            .map(|l| island_area_mm2(&l.support_islands))
            .sum();
        (
            clockwise,
            loops.len(),
            support_area_in_x_band(&print, MIRROR_SHELF),
            support_area_in_x_band(&print, MIRROR_SHELF_MIRRORED),
            total,
        )
    };

    let plain = run(false);
    let mirrored = run(true);

    assert_eq!(
        (plain.0, plain.1),
        (0, 1),
        "the unmirrored projection must be one counter-clockwise loop"
    );
    assert_eq!(
        (mirrored.0, mirrored.1),
        (1, 1),
        "the mirrored projection must be one *clockwise* loop: that is the quirk"
    );
    assert!(
        plain.2 > 50.0,
        "the unmirrored control must support the painted shelf, got {} mm²",
        plain.2
    );
    assert!(
        plain.3 < 1.0 && mirrored.2 < 1.0,
        "support must follow the paint: {} / {} mm² in the wrong band",
        plain.3,
        mirrored.2
    );
    // The headline: a clockwise projection loses nothing. The residue is
    // 1e-6 relative, which is the mirrored vertices rounding differently in
    // `transform_mesh_vertices_for_slicing`'s f32 scaling, not the winding: a
    // lost or holed loop would cost the whole 13 556.8 mm2, not 0.02.
    let close = |a: f64, b: f64| (a - b).abs() <= 1e-5 * a.abs().max(b.abs()).max(1.0);
    assert!(
        close(mirrored.3, plain.2),
        "mirrored band {} vs unmirrored band {}",
        mirrored.3,
        plain.2
    );
    assert!(
        close(mirrored.4, plain.4),
        "mirrored total {} vs unmirrored total {}",
        mirrored.4,
        plain.4
    );
}

/// Why the clockwise projection above costs nothing: Clipper's non-zero union
/// resolves nesting by winding number, not by the sign of each loop, so
/// reversing *every* loop of a set leaves the union unchanged — contours stay
/// contours and holes stay holes. A mirrored volume reverses every loop of its
/// projection together, which is exactly this case.
///
/// This is the load-bearing half of the `mirrored_sign` argument, so it is
/// checked rather than asserted in prose.
#[test]
fn a_global_loop_reversal_does_not_change_a_clipper_union() {
    use crate::clipper_utils::union_ex;
    use crate::libslic3r::scale_;
    let sq = |half: f64, ccw: bool| {
        let h = scale_(half) as crate::libslic3r::CoordT;
        let mut pts = vec![
            Point::new(-h, -h),
            Point::new(h, -h),
            Point::new(h, h),
            Point::new(-h, h),
        ];
        if !ccw {
            pts.reverse();
        }
        Polygon::from_points(pts)
    };
    // A 20 mm square with a 10 mm square hole, and the same pair reversed.
    let upright = vec![sq(10.0, true), sq(5.0, false)];
    let reversed = vec![sq(10.0, false), sq(5.0, true)];

    let a = union_ex(&upright);
    let b = union_ex(&reversed);
    assert_eq!(a.len(), 1, "one island");
    assert_eq!(a.len(), b.len());
    assert_eq!(a[0].holes.len(), 1, "with one hole");
    assert_eq!(
        a[0].holes.len(),
        b[0].holes.len(),
        "the hole must survive the reversal"
    );
    assert_eq!(
        format!("{:.4}", island_area_mm2(&a)),
        format!("{:.4}", island_area_mm2(&b)),
        "reversing every loop must not change the union: {} vs {}",
        island_area_mm2(&a),
        island_area_mm2(&b)
    );
    assert_eq!(
        format!("{:.4}", island_area_mm2(&a)),
        format!("{:.4}", 400.0 - 100.0),
        "and the union must be the 20 mm square minus the 10 mm hole"
    );
}
