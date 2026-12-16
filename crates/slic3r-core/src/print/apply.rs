//! Port of libslic3r/PrintApply.cpp (OrcaSlicer v2.3.2): `Print::apply()`, the
//! diffing machinery that makes re-slicing incremental.
//!
//! `apply()` is handed the front end's `Model` and a full `DynamicPrintConfig` and
//! has to bring the back end's own copy of both in line with them while
//! invalidating *only* the milestones the changes actually affect. It does that
//! in five passes:
//!
//! 1. **Config diffing.** [`print_config_diffs`], [`full_print_config_diffs`] and
//!    `ConfigBase::diff` produce the changed keys of the `PrintConfig`, the full
//!    config, the default `PrintObjectConfig` and the default `PrintRegionConfig`.
//!    The `PrintConfig` keys are fed to
//!    [`Print::invalidate_state_by_config_options`].
//! 2. **`ModelObject` synchronisation.** [`ModelObjectStatusDb`] records, per
//!    `ModelObject` id, whether it is `Old` / `New` / `Moved` / `Deleted`, and how
//!    much of its [`PrintObjectRegions`] survives.
//! 3. **`PrintObject` synchronisation.** Volume lists, layer-range configs,
//!    object configs and instances are copied across; each change invalidates the
//!    narrowest step that upstream invalidates for it.
//! 4. **`PrintObject` generation.** [`print_objects_from_model_object`] groups the
//!    printable `ModelInstance`s by their trafo (instances of one `ModelObject`
//!    that differ by more than a Z rotation become separate `PrintObject`s);
//!    [`PrintObjectStatusDb`] matches them against the existing `PrintObject`s so
//!    an unchanged one is reused rather than re-sliced.
//! 5. **Region assignment.** [`verify_update_print_object_regions`] tries to keep
//!    the existing `PrintRegion`s (updating configs in place where a region is
//!    referenced exactly once); if regions would be merged or split,
//!    [`generate_print_object_regions`] rebuilds them from scratch. Finally
//!    `Print::print_regions` is rebuilt from the per-object regions, de-duplicated
//!    by config hash.
//!
//! # What changes in the port
//!
//! * Upstream's `PrintObjectRegions *` with `m_ref_cnt` becomes an index into
//!   `Print::shared_regions`, swept at the end of `apply()` (see the ownership
//!   table in [`crate::print`]).
//! * Upstream's `PrintObject *` pointers in [`PrintObjectStatus`] become indices
//!   into a temporary `Vec<Option<PrintObject>>` the old objects are moved into;
//!   a reused object is `take()`n out of it, a deleted one is simply dropped.
//! * `ModelObject::assign_copy` / `ModelObject::new_copy` are `Clone` here: a
//!   derived `clone()` copies the private `ObjectId` too, which is exactly the
//!   identity-preserving copy upstream performs.
//! * `PrintRegion::m_ref_cnt` inside `verify_update_print_object_regions` becomes
//!   a local `Vec<i32>` indexed by the region's position in `all_regions`.
//!
//! # Not ported
//!
//! * `filament_map_mode` / `extruder_ams_count` (the auto-assignment of filaments
//!   to physical extruders) and the per-plate `wipe_tower_x` / `wipe_tower_y`
//!   comparison. The plate index is not ported either (`m_plate_index` is always
//!   0 here), so those keys diff as plain options.
//!
//! `compute_filament_override_value` / `filament_overrides` *are* ported - see
//! [`compute_filament_override_value`]. They are not multi-material machinery:
//! every single-extruder print whose filament profile carries a `filament_*`
//! retract override (`filament_retraction_length`, `filament_z_hop`,
//! `filament_retraction_speed`, ...) depends on them, because that is how the
//! filament's value reaches the printer's `retraction_length` / `z_hop` /
//! `retraction_speed` that the G-code writer reads.
//! * `m_placeholder_parser` (G-code exporter), `m_ori_full_print_config` (read
//!   only by the automatic filament mapping),
//!   `custom_per_printz_gcodes_tool_changes_differ` and
//!   `is_printable_filament_changed` (multi-extruder printable areas), plus the
//!   `has_scarf_joint_seam` config write-back — all G-code-level or BBS-only.
//! * Painting: `painting_extruders` is always empty and `has_painted_fuzzy_skin`
//!   always false, because `ModelVolume`'s `FacetsAnnotation` members are not
//!   ported. `PaintedRegion` / `FuzzySkinPaintedRegion` generation is therefore
//!   unreachable, but the data structures are kept so it can be switched on later.
//!   **When it is switched on, carry `b37f68d77` with it.** v2.3.2 changed all
//!   three sites that promote a fuzzy-skin-painted region's config from
//!   `cfg.fuzzy_skin = FuzzySkinType::All` to
//!   `if cfg.fuzzy_skin != FuzzySkinType::DisabledFuzzy { cfg.fuzzy_skin = All }`
//!   (`PrintApply.cpp:842`, `:1084`, `:1093`), which is the whole of what
//!   `fuzzy_skin`'s new `disabled_fuzzy` default does: it is the switch that
//!   turns painted fuzzy skin off, where `none` now means "painted only".
//!   Nothing here can express it yet, so it is not ported, and that is why
//!   flipping the default measured as zero change on the corpus.
//! * `check_model_ids_validity` / `check_model_ids_equal` (`_DEBUG` only).

use std::collections::BTreeMap;

use slic3r_admesh::IndexedTriangleSet;

use crate::config::{ConfigOption, BOOLS_NIL, INTS_NIL};
use crate::gcode::custom_gcode::{Item as CustomGCodeItem, Type as CustomGCodeType};
use crate::libslic3r::EPSILON;
use crate::model::{
    model_object_list_equal, model_object_list_extended, model_volume_list_changed, Model, ModelObject,
    ModelVolume, ModelVolumeType, ObjectId,
};
use crate::point::{Point, Transform3d, Vec3d, Vec3f};
use crate::print::{
    model_volume_solid_or_modifier, mvt_is_model_part, mvt_is_modifier,
    trafos_differ_in_rotation_by_z_and_mirroring_by_xy_only, transform3d_equal, transform3d_lower,
    AlignedBoxf3, ApplyStatus, LayerHeightRange, LayerRangeRegions, Print, PrintInstance, PrintInstances,
    PrintObjectRegions, PrintObjectStep, PrintStep, VolumeExtents, VolumeRegion,
};
use crate::print_config::dynamic::{
    FILAMENT_OPTIONS_WITH_VARIANT, PRINTER_OPTIONS_WITH_VARIANT_1, PRINTER_OPTIONS_WITH_VARIANT_2,
    PRINT_OPTIONS_WITH_VARIANT,
};
use crate::print_config::{
    print_config_def, ConfigBase, DynamicPrintConfig, LongRetractionLevel, PrintObjectConfig,
    PrintRegionConfig,
};
use crate::print_object::{object_config_from_model_object, region_config_from_model_volume, PrintObject};
use crate::print_region::{config_hash_of, PrintRegion};

// ---------------------------------------------------------------------------
// Small helpers over the Model
// ---------------------------------------------------------------------------

/// `ModelInstance::is_printable()`.
///
/// Upstream reads `object->printable` through the instance's back-pointer; the
/// `ModelObject` is passed in here instead.
fn instance_is_printable(model_object: &ModelObject, instance_idx: usize) -> bool {
    use crate::model::ModelInstanceEPrintVolumeState::Inside;
    model_object.printable
        && model_object.instances[instance_idx].printable
        && model_object.instances[instance_idx].print_volume_state == Inside
}

/// `Transformation::get_matrix_with_applied_shrinkage_compensation(shrinkage_compensation)`
/// (`Geometry.cpp`).
fn matrix_with_applied_shrinkage_compensation(
    trafo: &Transform3d,
    shrinkage_compensation: Vec3d,
) -> Transform3d {
    let shrinkage_trafo = crate::geometry::scale_transform(shrinkage_compensation);
    let trafo_offset = trafo.translation;
    let trafo_offset_xy = Vec3d::new(trafo_offset.x, trafo_offset.y, 0.);

    let mut copy = *trafo;
    copy.translation.x = 0.;
    copy.translation.y = 0.;

    let mut trafo_after_shrinkage = shrinkage_trafo * copy;
    trafo_after_shrinkage.translation += trafo_offset_xy;
    trafo_after_shrinkage
}

/// `struct PrintObjectTrafoAndInstances`.
#[derive(Debug, Clone)]
pub struct PrintObjectTrafoAndInstances {
    pub trafo: Transform3d,
    pub instances: PrintInstances,
}

/// `print_objects_from_model_object(model_object, shrinkage_compensation)`: a list
/// of trafos and XY offsets for the printable instances of a `ModelObject`.
///
/// Upstream keeps a `std::set` ordered by `transform3d_lower`; the same ordering
/// is produced here by insertion into a sorted `Vec`.
pub fn print_objects_from_model_object(
    model_object: &ModelObject,
    shrinkage_compensation: Vec3d,
) -> Vec<PrintObjectTrafoAndInstances> {
    let mut trafos: Vec<PrintObjectTrafoAndInstances> = Vec::new();
    for index in 0..model_object.instances.len() {
        if !instance_is_printable(model_object, index) {
            continue;
        }
        let model_instance = &model_object.instances[index];
        // Orca: updated with XYZ filament shrinkage compensation.
        let mut trafo =
            matrix_with_applied_shrinkage_compensation(model_instance.get_matrix(), shrinkage_compensation);
        let shift = Point::new_scale(trafo.translation.x, trafo.translation.y);
        // Reset the XY axes of the transformation.
        trafo.translation.x = 0.;
        trafo.translation.y = 0.;
        // Search or insert a trafo.
        let mut pos = trafos.len();
        let mut found = false;
        for (i, t) in trafos.iter().enumerate() {
            if transform3d_lower(&trafo, &t.trafo) {
                pos = i;
                break;
            }
            if !transform3d_lower(&t.trafo, &trafo) {
                pos = i;
                found = true;
                break;
            }
        }
        if !found {
            trafos.insert(
                pos,
                PrintObjectTrafoAndInstances {
                    trafo,
                    instances: Vec::new(),
                },
            );
        }
        trafos[pos]
            .instances
            .push(PrintInstance::new(model_instance.id(), shift));
    }
    trafos
}

/// `layer_height_ranges_equal(lr1, lr2, check_layer_height)`: compare just the
/// layer ranges and their layer heights, not the associated configs.
fn layer_height_ranges_equal(
    lr1: &crate::model::LayerConfigRanges,
    lr2: &crate::model::LayerConfigRanges,
    check_layer_height: bool,
) -> bool {
    if lr1.len() != lr2.len() {
        return false;
    }
    for (kv1, kv2) in lr1.iter().zip(lr2.iter()) {
        if !kv2.1.has("layer_height") || !kv1.1.has("layer_height") {
            return false;
        }
        if (kv1.0 .0 - kv2.0 .0).abs() > EPSILON
            || (kv1.0 .1 - kv2.0 .1).abs() > EPSILON
            || (check_layer_height
                && (kv1.1.opt_float("layer_height") - kv2.1.opt_float("layer_height")).abs() > EPSILON)
        {
            return false;
        }
    }
    true
}

/// `model_volume_list_update_supports(dst, new)`: add or remove the support
/// modifier `ModelVolume`s of `dst` to match `new`, in the exact order and with
/// the same ids.
///
/// It is expected that `dst` already contains the non-support volumes of `new` in
/// the correct order.
fn model_volume_list_update_supports(model_object_dst: &mut ModelObject, model_object_new: &ModelObject) {
    let mut old_volumes: Vec<ModelVolume> = std::mem::take(&mut model_object_dst.volumes);
    old_volumes.sort_by_key(|v| v.id());
    let mut out: Vec<ModelVolume> = Vec::with_capacity(model_object_new.volumes.len());
    for model_volume_src in &model_object_new.volumes {
        match old_volumes.binary_search_by(|v| v.id().cmp(&model_volume_src.id())) {
            Ok(i) => {
                // The volume was found in the old list. Just copy it.
                let mut model_volume_dst = old_volumes[i].clone();
                if model_volume_dst.is_support_modifier() {
                    // For support modifiers, the type may have been switched from
                    // blocker to enforcer and vice versa.
                    model_volume_dst.set_type(model_volume_src.volume_type());
                    model_volume_dst.set_transformation(*model_volume_src.get_transformation());
                }
                out.push(model_volume_dst);
            }
            Err(_) => {
                // The volume was not found in the old list. Create a new copy.
                debug_assert!(model_volume_src.is_support_modifier());
                out.push(model_volume_src.clone());
            }
        }
    }
    // The old volumes that were not consumed were deleted from the new list;
    // dropping `old_volumes` releases them.
    model_object_dst.volumes = out;
}

/// `model_volume_list_copy_configs(dst, src, type)`.
fn model_volume_list_copy_configs(
    model_object_dst: &mut ModelObject,
    model_object_src: &ModelObject,
    ty: ModelVolumeType,
) {
    let (mut i_src, mut i_dst) = (0usize, 0usize);
    while i_src < model_object_src.volumes.len() && i_dst < model_object_dst.volumes.len() {
        if model_object_src.volumes[i_src].volume_type() != ty {
            i_src += 1;
            continue;
        }
        if model_object_dst.volumes[i_dst].volume_type() != ty {
            i_dst += 1;
            continue;
        }
        debug_assert_eq!(
            model_object_src.volumes[i_src].id(),
            model_object_dst.volumes[i_dst].id()
        );
        // Copy the ModelVolume data. The painting annotations (`supported_facets`,
        // `seam_facets`, `mmu_segmentation_facets`, `fuzzy_skin_facets`) and
        // `m_material_id` are not ported.
        model_object_dst.volumes[i_dst].name = model_object_src.volumes[i_src].name.clone();
        let cfg = model_object_src.volumes[i_src].config.clone();
        model_object_dst.volumes[i_dst].config.assign_config(&cfg);
        i_src += 1;
        i_dst += 1;
    }
}

/// `layer_height_ranges_copy_configs(lr_dst, lr_src)`.
fn layer_height_ranges_copy_configs(
    lr_dst: &mut crate::model::LayerConfigRanges,
    lr_src: &crate::model::LayerConfigRanges,
) {
    debug_assert_eq!(lr_dst.len(), lr_src.len());
    let src: Vec<_> = lr_src.values().cloned().collect();
    for (dst, s) in lr_dst.values_mut().zip(src) {
        *dst = s;
    }
}

// ---------------------------------------------------------------------------
// LayerRanges
// ---------------------------------------------------------------------------

/// `LayerRanges::LayerRange`.
#[derive(Debug, Clone, Default)]
pub struct LayerRange {
    pub layer_height_range: LayerHeightRange,
    /// Upstream borrows the config out of `ModelObject::layer_config_ranges`; the
    /// `ModelObject` is mutated while these are alive here, so a clone is stored.
    pub config: Option<DynamicPrintConfig>,
}

/// `class LayerRanges`: converts `ModelObject::layer_config_ranges` into a
/// continuous, non-overlapping, sorted vector of intervals and their configs.
#[derive(Debug, Clone, Default)]
pub struct LayerRanges {
    ranges: Vec<LayerRange>,
}

impl LayerRanges {
    /// `LayerRanges::assign(in)`.
    pub fn new(input: &crate::model::LayerConfigRanges) -> Self {
        let mut ranges: Vec<LayerRange> = Vec::with_capacity(input.len());
        // Input ranges are sorted lexicographically. The first range trims the
        // other ranges.
        let mut last_z = 0.0f64;
        for (range, cfg) in input.iter() {
            if range.1 > last_z {
                let min_z = range.0.max(0.);
                if min_z > last_z + EPSILON {
                    ranges.push(LayerRange {
                        layer_height_range: (last_z, min_z),
                        config: None,
                    });
                    last_z = min_z;
                }
                if range.1 > last_z + EPSILON {
                    ranges.push(LayerRange {
                        layer_height_range: (last_z, range.1),
                        config: Some(cfg.get().clone()),
                    });
                    last_z = range.1;
                }
            }
        }
        if ranges.is_empty() {
            ranges.push(LayerRange {
                layer_height_range: (0., f64::MAX),
                config: None,
            });
        } else if ranges.last().unwrap().config.is_none() {
            ranges.last_mut().unwrap().layer_height_range.1 = f64::MAX;
        } else {
            let start = ranges.last().unwrap().layer_height_range.1;
            ranges.push(LayerRange {
                layer_height_range: (start, f64::MAX),
                config: None,
            });
        }
        Self { ranges }
    }

    pub fn len(&self) -> usize {
        self.ranges.len()
    }

    pub fn is_empty(&self) -> bool {
        self.ranges.is_empty()
    }

    pub fn iter(&self) -> std::slice::Iter<'_, LayerRange> {
        self.ranges.iter()
    }
}

// ---------------------------------------------------------------------------
// Bounding boxes of transformed volumes
// ---------------------------------------------------------------------------

/// The `float` affine transform upstream builds with `m.cast<float>()`
/// (`Transform3f`).
#[derive(Debug, Clone, Copy)]
struct Trafo3f {
    linear: [[f32; 3]; 3],
    translation: Vec3f,
}

impl Trafo3f {
    #[inline]
    fn apply(&self, v: Vec3f) -> Vec3f {
        let l = &self.linear;
        Vec3f::new(
            l[0][0] * v.x + l[0][1] * v.y + l[0][2] * v.z + self.translation.x,
            l[1][0] * v.x + l[1][1] * v.y + l[1][2] * v.z + self.translation.y,
            l[2][0] * v.x + l[2][1] * v.y + l[2][2] * v.z + self.translation.z,
        )
    }
}

/// `trafo_for_bbox(object_trafo, volume_trafo)`: the composed trafo with its XY
/// translation zeroed, cast to `float`.
fn trafo_for_bbox(object_trafo: &Transform3d, volume_trafo: &Transform3d) -> Trafo3f {
    let m = *object_trafo * *volume_trafo;
    let l = &m.linear.m;
    Trafo3f {
        linear: [
            [l[0][0] as f32, l[0][1] as f32, l[0][2] as f32],
            [l[1][0] as f32, l[1][1] as f32, l[1][2] as f32],
            [l[2][0] as f32, l[2][1] as f32, l[2][2] as f32],
        ],
        translation: Vec3f::new(0., 0., m.translation.z as f32),
    }
}

#[inline]
fn vertex_to_vec3f(v: slic3r_admesh::Vertex) -> Vec3f {
    Vec3f::new(v.x, v.y, v.z)
}

/// `transformed_its_bbox2d(its, m, offset)`.
fn transformed_its_bbox2d(its: &IndexedTriangleSet, m: &Trafo3f, offset: f32) -> AlignedBoxf3 {
    debug_assert!(!its.indices.is_empty());
    if its.indices.is_empty() {
        return AlignedBoxf3::default();
    }
    let mut bbox =
        AlignedBoxf3::from_point(m.apply(vertex_to_vec3f(its.vertices[its.indices[0][0] as usize])));
    for tri in &its.indices {
        for &v in tri {
            bbox.extend(m.apply(vertex_to_vec3f(its.vertices[v as usize])));
        }
    }
    let eps = Vec3f::new(offset, offset, EPSILON as f32);
    bbox.min -= eps;
    bbox.max += eps;
    bbox
}

/// `transformed_its_bboxes_in_z_ranges(its, m, z_ranges, bboxes, offset)`.
fn transformed_its_bboxes_in_z_ranges(
    its: &IndexedTriangleSet,
    m: &Trafo3f,
    z_ranges: &[LayerHeightRange],
    bboxes: &mut Vec<(AlignedBoxf3, bool)>,
    offset: f32,
) {
    bboxes.clear();
    bboxes.resize(z_ranges.len(), (AlignedBoxf3::default(), false));
    for tri in &its.indices {
        let pts = [
            m.apply(vertex_to_vec3f(its.vertices[tri[0] as usize])),
            m.apply(vertex_to_vec3f(its.vertices[tri[1] as usize])),
            m.apply(vertex_to_vec3f(its.vertices[tri[2] as usize])),
        ];
        for (irange, z_range) in z_ranges.iter().enumerate() {
            let bbox = &mut bboxes[irange];
            let mut iprev = 2usize;
            for iedge in 0..3usize {
                let (mut p1, mut p2) = (pts[iprev], pts[iedge]);
                // Sort the edge points by Z.
                if p1.z > p2.z {
                    std::mem::swap(&mut p1, &mut p2);
                }
                if (p2.z as f64) <= z_range.0 || (p1.z as f64) >= z_range.1 {
                    // Out of this slab.
                } else if (p1.z as f64) < z_range.0 {
                    if (p2.z as f64) > z_range.1 {
                        // Two intersections.
                        let zspan = p2.z - p1.z;
                        let t1 = (z_range.0 as f32 - p1.z) / zspan;
                        let t2 = (z_range.1 as f32 - p1.z) / zspan;
                        let (vx, vy) = (p2.x - p1.x, p2.y - p1.y);
                        bbox_extend(bbox, Vec3f::new(p1.x + vx * t1, p1.y + vy * t1, z_range.0 as f32));
                        bbox_extend(bbox, Vec3f::new(p1.x + vx * t2, p1.y + vy * t2, z_range.1 as f32));
                    } else {
                        // Single intersection with the lower limit.
                        let t = (z_range.0 as f32 - p1.z) / (p2.z - p1.z);
                        let (vx, vy) = (p2.x - p1.x, p2.y - p1.y);
                        bbox_extend(bbox, Vec3f::new(p1.x + vx * t, p1.y + vy * t, z_range.0 as f32));
                        bbox_extend(bbox, p2);
                    }
                } else if (p2.z as f64) > z_range.1 {
                    // Single intersection with the upper limit.
                    let t = (z_range.1 as f32 - p1.z) / (p2.z - p1.z);
                    let (vx, vy) = (p2.x - p1.x, p2.y - p1.y);
                    bbox_extend(bbox, Vec3f::new(p1.x + vx * t, p1.y + vy * t, z_range.1 as f32));
                    bbox_extend(bbox, p1);
                } else {
                    // Both points are inside.
                    bbox_extend(bbox, p1);
                    bbox_extend(bbox, p2);
                }
                iprev = iedge;
            }
        }
    }

    let eps = Vec3f::new(offset, offset, EPSILON as f32);
    for bbox in bboxes.iter_mut() {
        bbox.0.min -= eps;
        bbox.0.max += eps;
    }
}

/// The `bbox_extend` lambda of [`transformed_its_bboxes_in_z_ranges`]: the second
/// half of the pair is the "has been set" flag Eigen's `AlignedBox` does not have.
#[inline]
fn bbox_extend(bbox: &mut (AlignedBoxf3, bool), p: Vec3f) {
    if bbox.1 {
        bbox.0.extend(p);
    } else {
        bbox.0.min = p;
        bbox.0.max = p;
        bbox.1 = true;
    }
}

/// `update_volume_bboxes(layer_ranges, cached_volume_ids, model_volumes, object_trafo, offset)`.
///
/// The output is sorted by `ModelVolume::id()`.
fn update_volume_bboxes(
    layer_ranges: &mut [LayerRangeRegions],
    cached_volume_ids: &mut Vec<ObjectId>,
    model_volumes: &[ModelVolume],
    object_trafo: &Transform3d,
    offset: f32,
) {
    // Indices of `model_volumes` sorted by their ObjectIDs.
    let mut sorted: Vec<usize> = (0..model_volumes.len()).collect();
    sorted.sort_by_key(|&i| model_volumes[i].id());

    if layer_ranges.len() == 1 {
        let layer_range = &mut layer_ranges[0];
        let volumes_old = std::mem::take(&mut layer_range.volumes);
        layer_range.volumes.reserve(model_volumes.len());
        for &i in &sorted {
            let model_volume = &model_volumes[i];
            if !model_volume_solid_or_modifier(model_volume) {
                continue;
            }
            if cached_volume_ids.binary_search(&model_volume.id()).is_ok() {
                if let Ok(j) = volumes_old.binary_search_by(|v| v.volume_id.cmp(&model_volume.id())) {
                    layer_range.volumes.push(volumes_old[j]);
                }
            } else {
                layer_range.volumes.push(VolumeExtents {
                    volume_id: model_volume.id(),
                    bbox: transformed_its_bbox2d(
                        &model_volume.mesh().its,
                        &trafo_for_bbox(object_trafo, model_volume.get_matrix()),
                        offset,
                    ),
                });
            }
        }
    } else {
        let mut volumes_old: Vec<Vec<VolumeExtents>> = Vec::new();
        if cached_volume_ids.is_empty() {
            for layer_range in layer_ranges.iter_mut() {
                layer_range.volumes.clear();
            }
        } else {
            volumes_old.reserve(layer_ranges.len());
            for layer_range in layer_ranges.iter_mut() {
                volumes_old.push(std::mem::take(&mut layer_range.volumes));
            }
        }

        let mut bboxes: Vec<(AlignedBoxf3, bool)> = Vec::new();
        let ranges: Vec<LayerHeightRange> = layer_ranges
            .iter()
            .map(|lr| {
                (
                    lr.layer_height_range.0 - EPSILON,
                    lr.layer_height_range.1 + EPSILON,
                )
            })
            .collect();
        for &i in &sorted {
            let model_volume = &model_volumes[i];
            if !model_volume_solid_or_modifier(model_volume) {
                continue;
            }
            if cached_volume_ids.binary_search(&model_volume.id()).is_ok() {
                for (ilayer, layer_range) in layer_ranges.iter_mut().enumerate() {
                    let vold = &volumes_old[ilayer];
                    if let Ok(j) = vold.binary_search_by(|v| v.volume_id.cmp(&model_volume.id())) {
                        layer_range.volumes.push(vold[j]);
                    }
                }
            } else {
                transformed_its_bboxes_in_z_ranges(
                    &model_volume.mesh().its,
                    &trafo_for_bbox(object_trafo, model_volume.get_matrix()),
                    &ranges,
                    &mut bboxes,
                    offset,
                );
                for (ilayer, layer_range) in layer_ranges.iter_mut().enumerate() {
                    if bboxes[ilayer].1 {
                        layer_range.volumes.push(VolumeExtents {
                            volume_id: model_volume.id(),
                            bbox: bboxes[ilayer].0,
                        });
                    }
                }
            }
        }
    }

    cached_volume_ids.clear();
    cached_volume_ids.reserve(model_volumes.len());
    for &i in &sorted {
        if model_volume_solid_or_modifier(&model_volumes[i]) {
            cached_volume_ids.push(model_volumes[i].id());
        }
    }
}

/// `print_objects_regions_invalidate_keep_some_volumes(print_object_regions, old_volumes, new_volumes)`.
///
/// The last `PrintObject` for these regions has been fully invalidated (deleted).
/// Keep the regions, but delete the volumes that were removed from `new_volumes`
/// or that rotated / scaled, so their bounding boxes have to be recalculated.
fn print_objects_regions_invalidate_keep_some_volumes(
    print_object_regions: &mut PrintObjectRegions,
    old_volumes: &[ModelVolume],
    new_volumes: &[ModelVolume],
) {
    print_object_regions.all_regions.clear();

    let mut old: Vec<usize> = (0..old_volumes.len()).collect();
    old.sort_by_key(|&i| old_volumes[i].id());
    let mut new: Vec<usize> = (0..new_volumes.len()).collect();
    new.sort_by_key(|&i| new_volumes[i].id());

    let mut i_cached_volume = 0usize;
    let mut last_cached_volume = 0usize;
    let mut i_old = 0usize;
    for &i_new in &new {
        let new_volume = &new_volumes[i_new];
        if !model_volume_solid_or_modifier(new_volume) {
            continue;
        }
        while i_old < old.len() && old_volumes[old[i_old]].id() < new_volume.id() {
            i_old += 1;
        }
        if i_old != old.len() && old_volumes[old[i_old]].id() == new_volume.id() {
            let old_volume = &old_volumes[old[i_old]];
            if old_volume.get_matrix() == new_volume.get_matrix() {
                // Reuse the volume.
                while i_cached_volume < print_object_regions.cached_volume_ids.len()
                    && print_object_regions.cached_volume_ids[i_cached_volume] < old_volume.id()
                {
                    i_cached_volume += 1;
                }
                debug_assert!(
                    i_cached_volume < print_object_regions.cached_volume_ids.len()
                        && print_object_regions.cached_volume_ids[i_cached_volume] == old_volume.id()
                );
                if i_cached_volume < print_object_regions.cached_volume_ids.len() {
                    print_object_regions.cached_volume_ids[last_cached_volume] =
                        print_object_regions.cached_volume_ids[i_cached_volume];
                    last_cached_volume += 1;
                    i_cached_volume += 1;
                }
            } else {
                // Don't reuse the volume.
            }
        }
    }
    print_object_regions
        .cached_volume_ids
        .truncate(last_cached_volume);
}

// ---------------------------------------------------------------------------
// Region verification / generation
// ---------------------------------------------------------------------------

/// `verify_update_print_object_regions(...)`: verify whether the `PrintRegion`s of
/// a `PrintObject` are still valid, possibly after updating the region configs.
///
/// `callback_invalidate` is called before a region config is replaced, so the
/// caller can stop background processing. Returns `false` if the object has to be
/// resliced because regions were merged or split.
pub fn verify_update_print_object_regions(
    model_object: &ModelObject,
    default_region_config: &PrintRegionConfig,
    num_extruders: usize,
    print_object_regions: &mut PrintObjectRegions,
    callback_invalidate: &mut dyn FnMut(&PrintRegionConfig, &PrintRegionConfig, &[String]),
) -> bool {
    let model_volumes = &model_object.volumes;
    // Indices into `model_volumes`, sorted by ModelVolume ID.
    let mut sorted: Vec<usize> = (0..model_volumes.len()).collect();
    sorted.sort_by_key(|&i| model_volumes[i].id());
    let find_volume = |id: ObjectId| -> Option<usize> {
        sorted
            .binary_search_by(|&i| model_volumes[i].id().cmp(&id))
            .ok()
            .map(|k| sorted[k])
    };

    // `PrintRegion::m_ref_cnt` is not a member here; the counts live in a local
    // vector indexed by the region's position in `all_regions`.
    let mut ref_cnt = vec![0i32; print_object_regions.all_regions.len()];

    // Verify and / or update the PrintRegions produced by ModelVolumes, layer
    // range modifiers and modifier volumes.
    for i_layer_range in 0..print_object_regions.layer_ranges.len() {
        // Each modifier ModelVolume intersecting this layer range shall be
        // referenced at least once if it intersects some printable ModelVolume at
        // this layer range, even if it does not modify that volume's configuration
        // yet. Remember whether a given modifier ModelVolume was visited already.
        let mut it_model_volume_modifier_last: Option<usize> = None;
        let n_volume_regions = print_object_regions.layer_ranges[i_layer_range]
            .volume_regions
            .len();
        for i_region in 0..n_volume_regions {
            let (mv_type, mv_id, parent, region_idx) = {
                let r = &print_object_regions.layer_ranges[i_layer_range].volume_regions[i_region];
                (r.model_volume_type, r.model_volume_id, r.parent, r.region)
            };
            if !(mvt_is_model_part(mv_type) || mvt_is_modifier(mv_type)) {
                continue;
            }
            let Some(it_model_volume) = find_volume(mv_id) else {
                debug_assert!(false, "VolumeRegion without a ModelVolume");
                continue;
            };
            if mvt_is_modifier(mv_type) && Some(it_model_volume) != it_model_volume_modifier_last {
                // A modifier ModelVolume is visited for the first time. A visited
                // modifier may not have had parent volume_regions created
                // overlapping with some model parts or modifiers if it did not
                // modify their properties. Now its configuration may have changed,
                // which may require new regions to be created.
                it_model_volume_modifier_last = Some(it_model_volume);
                let mut next_region_id = i_region as i32;
                let Some(bbox) = print_object_regions.layer_ranges[i_layer_range]
                    .find_volume_extents(mv_id)
                    .copied()
                else {
                    debug_assert!(false, "modifier VolumeRegion without VolumeExtents");
                    continue;
                };
                for parent_region_id in (0..i_region as i32).rev() {
                    let layer_range = &print_object_regions.layer_ranges[i_layer_range];
                    let parent_region = &layer_range.volume_regions[parent_region_id as usize];
                    debug_assert_ne!(parent_region.model_volume_id, mv_id);
                    if !(mvt_is_model_part(parent_region.model_volume_type)
                        || mvt_is_modifier(parent_region.model_volume_type))
                    {
                        continue;
                    }
                    // volume_regions are produced in decreasing order of parent
                    // volume_region ids. Some regions may not have been generated
                    // the last time by generate_print_object_regions().
                    if (next_region_id as usize) < layer_range.volume_regions.len()
                        && layer_range.volume_regions[next_region_id as usize].model_volume_id == mv_id
                        && layer_range.volume_regions[next_region_id as usize].parent == parent_region_id
                    {
                        // A parent region is already overridden.
                        next_region_id += 1;
                        continue;
                    }
                    let parent_bbox = layer_range.find_modifier_volume_extents(parent_region_id as usize);
                    if !parent_bbox.intersects(&bbox) {
                        continue;
                    }
                    // Such a parent region does not exist. If it is needed, then we
                    // need to reslice. Only create a new region for a modifier that
                    // actually modifies the config of its parent.
                    let Some(parent_region_idx) = parent_region.region else {
                        continue;
                    };
                    let parent_config = print_object_regions.all_regions[parent_region_idx]
                        .config()
                        .clone();
                    let config = region_config_from_model_volume(
                        &parent_config,
                        None,
                        model_object,
                        &model_volumes[it_model_volume],
                        num_extruders,
                    );
                    if config != parent_config {
                        // This modifier newly overrides a region which it did not
                        // before. We need to reslice.
                        return false;
                    }
                }
            }

            let Some(region_idx) = region_idx else {
                continue;
            };
            let cfg = if parent == -1 {
                let layer_range_config = print_object_regions.layer_ranges[i_layer_range].config.clone();
                region_config_from_model_volume(
                    default_region_config,
                    layer_range_config.as_ref(),
                    model_object,
                    &model_volumes[it_model_volume],
                    num_extruders,
                )
            } else {
                let parent_region_idx =
                    print_object_regions.layer_ranges[i_layer_range].volume_regions[parent as usize].region;
                let Some(parent_region_idx) = parent_region_idx else {
                    continue;
                };
                let parent_config = print_object_regions.all_regions[parent_region_idx]
                    .config()
                    .clone();
                region_config_from_model_volume(
                    &parent_config,
                    None,
                    model_object,
                    &model_volumes[it_model_volume],
                    num_extruders,
                )
            };
            if &cfg != print_object_regions.all_regions[region_idx].config() {
                // The region configuration changed.
                if ref_cnt[region_idx] == 0 {
                    // The region is referenced for the first time. Just change its
                    // parameters, after stopping the background process.
                    let mut config = print_object_regions.all_regions[region_idx].config().clone();
                    let diff = config.diff(&cfg);
                    callback_invalidate(&config, &cfg, &diff);
                    let _ = config.apply_only(&cfg, &diff, false);
                    print_object_regions.all_regions[region_idx].set_config(config);
                } else {
                    // The region is referenced multiple times, thus it is being
                    // split. We need to reslice.
                    return false;
                }
            }
            ref_cnt[region_idx] += 1;
        }
    }

    // The painted-region and fuzzy-skin-painted-region passes are unreachable:
    // painting data is not ported, so both lists are always empty. They are left
    // out rather than written against data that can never exist.
    debug_assert!(print_object_regions
        .layer_ranges
        .iter()
        .all(|lr| lr.painted_regions.is_empty() && lr.fuzzy_skin_painted_regions.is_empty()));

    // Lastly verify whether some regions were not merged.
    {
        let mut order: Vec<usize> = (0..print_object_regions.all_regions.len()).collect();
        order.sort_by_key(|&i| print_object_regions.all_regions[i].config_hash());
        for i in 0..order.len() {
            let hash = print_object_regions.all_regions[order[i]].config_hash();
            let mut j = i + 1;
            while j < order.len() && print_object_regions.all_regions[order[j]].config_hash() == hash {
                if print_object_regions.all_regions[order[i]].config()
                    == print_object_regions.all_regions[order[j]].config()
                {
                    // Regions were merged. We need to reslice.
                    return false;
                }
                j += 1;
            }
        }
    }

    true
}

/// `generate_print_object_regions(...)`: either a fresh `PrintObject`, or the
/// `PrintObject`'s regions were invalidated (merged, split) — generate the
/// `PrintRegion`s from scratch.
///
/// `reuse_old` corresponds to upstream's non-null `print_object_regions_old`; the
/// regions body is passed in by reference either way, so the flag says whether its
/// layer ranges and cached volume bounding boxes may be kept.
#[allow(clippy::too_many_arguments)]
pub fn generate_print_object_regions(
    print_object_regions: &mut PrintObjectRegions,
    reuse_old: bool,
    model_object: &ModelObject,
    model_layer_ranges: &LayerRanges,
    default_region_config: &PrintRegionConfig,
    trafo: &Transform3d,
    num_extruders: usize,
    xy_contour_compensation: f32,
) {
    let model_volumes = &model_object.volumes;
    print_object_regions.all_regions.clear();

    let reuse_old = reuse_old && !print_object_regions.layer_ranges.is_empty();

    if reuse_old {
        // Reuse the old bounding boxes of some ModelVolumes and their ranges.
        // Verify that the old ranges match the new ranges.
        debug_assert_eq!(model_layer_ranges.len(), print_object_regions.layer_ranges.len());
        for (i, range) in model_layer_ranges.iter().enumerate() {
            if i >= print_object_regions.layer_ranges.len() {
                break;
            }
            let r = &mut print_object_regions.layer_ranges[i];
            debug_assert_eq!(range.layer_height_range, r.layer_height_range);
            r.config = range.config.clone();
            r.volume_regions.clear();
            r.painted_regions.clear();
            r.fuzzy_skin_painted_regions.clear();
        }
    } else {
        print_object_regions.trafo_bboxes = *trafo;
        print_object_regions.layer_ranges.clear();
        print_object_regions
            .layer_ranges
            .reserve(model_layer_ranges.len());
        for range in model_layer_ranges.iter() {
            print_object_regions.layer_ranges.push(LayerRangeRegions {
                layer_height_range: range.layer_height_range,
                config: range.config.clone(),
                ..LayerRangeRegions::default()
            });
        }
    }

    // `is_mm_painted` is always false here (painting data is not ported), so the
    // offset is always `max(0, xy_contour_compensation)`.
    let trafo_bboxes = print_object_regions.trafo_bboxes;
    update_volume_bboxes(
        &mut print_object_regions.layer_ranges,
        &mut print_object_regions.cached_volume_ids,
        model_volumes,
        &trafo_bboxes,
        xy_contour_compensation.max(0.),
    );

    // `get_create_region(config)`: `region_set` is a set of indices into
    // `all_regions`, sorted by `(config_hash, config)`, exactly as upstream's
    // `std::vector<PrintRegion*> region_set` is.
    let mut region_set: Vec<usize> = Vec::new();
    let mut all_regions: Vec<PrintRegion> = Vec::new();

    // Chain the regions in the order they are stored in the volumes list.
    for (volume_id, volume) in model_volumes.iter().enumerate() {
        if !model_volume_solid_or_modifier(volume) {
            continue;
        }
        for i_layer_range in 0..print_object_regions.layer_ranges.len() {
            let Some(bbox) = print_object_regions.layer_ranges[i_layer_range]
                .find_volume_extents(volume.id())
                .copied()
            else {
                continue;
            };
            if volume.is_model_part() {
                // Add a model volume, assign an existing region or generate a new one.
                let layer_range_config = print_object_regions.layer_ranges[i_layer_range].config.clone();
                let config = region_config_from_model_volume(
                    default_region_config,
                    layer_range_config.as_ref(),
                    model_object,
                    volume,
                    num_extruders,
                );
                let region = get_create_region(config, &mut all_regions, &mut region_set);
                print_object_regions.layer_ranges[i_layer_range]
                    .volume_regions
                    .push(VolumeRegion {
                        model_volume_id: volume.id(),
                        model_volume_idx: volume_id,
                        model_volume_type: volume.volume_type(),
                        parent: -1,
                        region: Some(region),
                        bbox,
                    });
            } else if volume.is_negative_volume() {
                // Add a negative (subtractor) volume. Such a volume has neither a
                // region nor a parent volume assigned.
                print_object_regions.layer_ranges[i_layer_range]
                    .volume_regions
                    .push(VolumeRegion {
                        model_volume_id: volume.id(),
                        model_volume_idx: volume_id,
                        model_volume_type: volume.volume_type(),
                        parent: -1,
                        region: None,
                        bbox,
                    });
            } else {
                debug_assert!(volume.is_modifier());
                // Modifiers may be chained one over the other. Check for overlap,
                // merge the DynamicPrintConfigs.
                let mut added = false;
                let mut parent_model_part_id: i32 = -1;
                let n = print_object_regions.layer_ranges[i_layer_range]
                    .volume_regions
                    .len() as i32;
                for parent_region_id in (0..n).rev() {
                    let (parent_is_part, parent_is_modifier, parent_region_idx) = {
                        let layer_range = &print_object_regions.layer_ranges[i_layer_range];
                        let parent_region = &layer_range.volume_regions[parent_region_id as usize];
                        (
                            mvt_is_model_part(parent_region.model_volume_type),
                            mvt_is_modifier(parent_region.model_volume_type),
                            parent_region.region,
                        )
                    };
                    if !(parent_is_part || parent_is_modifier) {
                        continue;
                    }
                    let parent_bbox = print_object_regions.layer_ranges[i_layer_range]
                        .find_modifier_volume_extents(parent_region_id as usize);
                    if !parent_bbox.intersects(&bbox) {
                        continue;
                    }
                    let Some(parent_region_idx) = parent_region_idx else {
                        continue;
                    };
                    // Only create a new region for a modifier that actually modifies
                    // the config of its parent.
                    let parent_config = all_regions[parent_region_idx].config().clone();
                    let config = region_config_from_model_volume(
                        &parent_config,
                        None,
                        model_object,
                        volume,
                        num_extruders,
                    );
                    if config != parent_config {
                        added = true;
                        let region = get_create_region(config, &mut all_regions, &mut region_set);
                        print_object_regions.layer_ranges[i_layer_range]
                            .volume_regions
                            .push(VolumeRegion {
                                model_volume_id: volume.id(),
                                model_volume_idx: volume_id,
                                model_volume_type: volume.volume_type(),
                                parent: parent_region_id,
                                region: Some(region),
                                bbox,
                            });
                    } else if parent_model_part_id == -1 && parent_is_part {
                        parent_model_part_id = parent_region_id;
                    }
                }
                if !added && parent_model_part_id >= 0 {
                    // This modifier does not override any printable volume's
                    // configuration, however it may in the future. Store it so that
                    // verify_update_print_object_regions() handles it correctly if
                    // its configuration changes.
                    let region = print_object_regions.layer_ranges[i_layer_range].volume_regions
                        [parent_model_part_id as usize]
                        .region;
                    print_object_regions.layer_ranges[i_layer_range]
                        .volume_regions
                        .push(VolumeRegion {
                            model_volume_id: volume.id(),
                            model_volume_idx: volume_id,
                            model_volume_type: volume.volume_type(),
                            parent: parent_model_part_id,
                            region,
                            bbox,
                        });
                }
            }
        }
    }

    // The painting regions would be added here; `painting_extruders` is always
    // empty and `has_painted_fuzzy_skin` always false. See the module doc.

    print_object_regions.all_regions = all_regions;
}

/// The `get_create_region` lambda of [`generate_print_object_regions`]: look up a
/// region by `(config_hash, config)` in the sorted `region_set`, or append a new
/// one to `all_regions`.
fn get_create_region(
    config: PrintRegionConfig,
    all_regions: &mut Vec<PrintRegion>,
    region_set: &mut Vec<usize>,
) -> usize {
    let hash = config_hash_of(&config);
    let pos = region_set.partition_point(|&i| {
        let l = &all_regions[i];
        l.config_hash() < hash || (l.config_hash() == hash && config_less(l.config(), &config))
    });
    if pos < region_set.len() {
        let l = &all_regions[region_set[pos]];
        if l.config_hash() == hash && l.config() == &config {
            return region_set[pos];
        }
    }
    // Insert into a sorted array. It has O(n) complexity, but the calling
    // algorithm has an O(n^2*log(n)) complexity anyway.
    let idx = all_regions.len();
    all_regions.push(PrintRegion::with_hash(config, hash, idx as i32));
    region_set.insert(pos, idx);
    idx
}

/// `PrintRegionConfig::operator<` (`StaticPrintConfig`'s member-wise
/// comparison), used to order the region set inside [`get_create_region`].
///
/// Only regions whose config hashes are equal are ever compared with it, and the
/// result is used purely to keep the set ordered, so comparing the serialized
/// option values in key order is equivalent to upstream's member ordering.
fn config_less(l: &PrintRegionConfig, r: &PrintRegionConfig) -> bool {
    for key in PrintRegionConfig::keys_ref() {
        match (l.option(key), r.option(key)) {
            (Some(a), Some(b)) => {
                if a == b {
                    continue;
                }
                let sa = a.serialize().unwrap_or_default();
                let sb = b.serialize().unwrap_or_default();
                return sa < sb;
            }
            (None, Some(_)) => return true,
            (Some(_), None) => return false,
            (None, None) => continue,
        }
    }
    false
}

// ---------------------------------------------------------------------------
// Status bookkeeping
// ---------------------------------------------------------------------------

/// `ModelObjectStatus::Status`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ModelObjectStatusKind {
    Unknown,
    Old,
    New,
    Moved,
    Deleted,
}

/// `ModelObjectStatus::PrintObjectRegionsStatus`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PrintObjectRegionsStatus {
    Invalid,
    Valid,
    PartiallyValid,
}

/// `struct ModelObjectStatus`.
#[derive(Debug, Clone)]
pub struct ModelObjectStatus {
    pub status: ModelObjectStatusKind,
    /// `PrintObject`s to be generated for this `ModelObject`, with their base
    /// transformations.
    pub print_instances: Vec<PrintObjectTrafoAndInstances>,
    /// Index into `Print::shared_regions`; upstream a ref-counted pointer.
    pub print_object_regions: Option<usize>,
    pub print_object_regions_status: PrintObjectRegionsStatus,
}

impl ModelObjectStatus {
    fn new(status: ModelObjectStatusKind) -> Self {
        Self {
            status,
            print_instances: Vec::new(),
            print_object_regions: None,
            print_object_regions_status: PrintObjectRegionsStatus::Invalid,
        }
    }
}

/// `struct ModelObjectStatusDB`, keyed by `ModelObject::id()`.
#[derive(Debug, Default)]
pub struct ModelObjectStatusDb {
    db: BTreeMap<ObjectId, ModelObjectStatus>,
}

impl ModelObjectStatusDb {
    fn add(&mut self, id: ObjectId, status: ModelObjectStatusKind) {
        debug_assert!(!self.db.contains_key(&id));
        self.db.insert(id, ModelObjectStatus::new(status));
    }

    fn add_if_new(&mut self, id: ObjectId, status: ModelObjectStatusKind) -> bool {
        use std::collections::btree_map::Entry;
        match self.db.entry(id) {
            Entry::Occupied(_) => false,
            Entry::Vacant(e) => {
                e.insert(ModelObjectStatus::new(status));
                true
            }
        }
    }

    fn get(&self, id: ObjectId) -> &ModelObjectStatus {
        self.db.get(&id).expect("ModelObjectStatusDB::get")
    }

    fn get_mut(&mut self, id: ObjectId) -> &mut ModelObjectStatus {
        self.db.get_mut(&id).expect("ModelObjectStatusDB::get")
    }

    /// `ModelObjectStatusDB::reuse()`.
    fn reuse(&mut self, id: ObjectId) -> &mut ModelObjectStatus {
        let s = self.db.get_mut(&id).expect("ModelObjectStatusDB::reuse");
        debug_assert_ne!(s.status, ModelObjectStatusKind::Deleted);
        s
    }
}

/// `PrintObjectStatus::Status`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PrintObjectStatusKind {
    Unknown,
    Deleted,
    Reused,
    New,
}

/// `struct PrintObjectStatus`. Upstream's `PrintObject *print_object` becomes the
/// index of the object in the temporary `Vec<Option<PrintObject>>` the old objects
/// live in for the duration of `apply()`.
#[derive(Debug, Clone)]
pub struct PrintObjectStatus {
    pub model_object_id: ObjectId,
    pub print_object: usize,
    pub trafo: Transform3d,
    pub status: PrintObjectStatusKind,
}

/// `class PrintObjectStatusDB`: upstream's `std::multiset` keyed by the
/// `ModelObject` id.
#[derive(Debug, Default)]
pub struct PrintObjectStatusDb {
    db: Vec<PrintObjectStatus>,
}

impl PrintObjectStatusDb {
    fn new(objects: &[Option<PrintObject>]) -> Self {
        let mut db: Vec<PrintObjectStatus> = Vec::with_capacity(objects.len());
        for (i, slot) in objects.iter().enumerate() {
            if let Some(o) = slot {
                db.push(PrintObjectStatus {
                    model_object_id: o.model_object_id(),
                    print_object: i,
                    trafo: *o.trafo(),
                    status: PrintObjectStatusKind::Unknown,
                });
            }
        }
        db.sort_by_key(|s| s.model_object_id);
        Self { db }
    }

    /// `PrintObjectStatusDB::get_range(model_object)`, as indices into `db`.
    fn range(&self, model_object_id: ObjectId) -> Vec<usize> {
        self.db
            .iter()
            .enumerate()
            .filter(|(_, s)| s.model_object_id == model_object_id)
            .map(|(i, _)| i)
            .collect()
    }

    fn clear(&mut self) {
        self.db.clear();
    }
}

// ---------------------------------------------------------------------------
// Print::invalidate_state_by_config_options
// ---------------------------------------------------------------------------

/// `steps_gcode`: the option keys that influence the G-code generator only, or
/// that are just notes without influence on the generated G-code.
const STEPS_GCODE: &[&str] = &[
    "additional_cooling_fan_speed",
    "reduce_crossing_wall",
    "max_travel_detour_distance",
    "printable_area",
    "bed_exclude_area",
    "thumbnail_size",
    "before_layer_change_gcode",
    "enable_pressure_advance",
    "pressure_advance",
    "enable_overhang_bridge_fan",
    "overhang_fan_speed",
    "overhang_fan_threshold",
    "slow_down_for_layer_cooling",
    "default_acceleration",
    "deretraction_speed",
    "close_fan_the_first_x_layers",
    "machine_end_gcode",
    "printing_by_object_gcode",
    "filament_end_gcode",
    "post_process",
    "extruder_clearance_height_to_rod",
    "extruder_clearance_height_to_lid",
    "extruder_clearance_radius",
    "nozzle_height",
    "extruder_colour",
    "extruder_offset",
    "filament_flow_ratio",
    "reduce_fan_stop_start_freq",
    "dont_slow_down_outer_wall",
    "fan_cooling_layer_time",
    "full_fan_speed_layer",
    "fan_kickstart",
    "fan_speedup_overhangs",
    "fan_speedup_time",
    "filament_colour",
    "default_filament_colour",
    "filament_diameter",
    "volumetric_speed_coefficients",
    "filament_density",
    "filament_cost",
    "filament_notes",
    "outer_wall_acceleration",
    "inner_wall_acceleration",
    "initial_layer_acceleration",
    "top_surface_acceleration",
    "bridge_acceleration",
    "travel_acceleration",
    "sparse_infill_acceleration",
    "internal_solid_infill_acceleration",
    "supertack_plate_temp_initial_layer",
    "cool_plate_temp_initial_layer",
    "textured_cool_plate_temp_initial_layer",
    "eng_plate_temp_initial_layer",
    "hot_plate_temp_initial_layer",
    "textured_plate_temp_initial_layer",
    "gcode_add_line_number",
    "layer_change_gcode",
    "time_lapse_gcode",
    "wrapping_detection_gcode",
    "fan_min_speed",
    "fan_max_speed",
    "printable_height",
    "slow_down_min_speed",
    "max_volumetric_extrusion_rate_slope",
    "max_volumetric_extrusion_rate_slope_segment_length",
    "extrusion_rate_smoothing_external_perimeter_only",
    "reduce_infill_retraction",
    "filename_format",
    "retraction_minimum_travel",
    "retract_before_wipe",
    "retract_when_changing_layer",
    "retraction_length",
    "retract_length_toolchange",
    "z_hop",
    "travel_slope",
    "retract_lift_above",
    "retract_lift_below",
    "retract_lift_enforce",
    "retract_restart_extra",
    "retract_restart_extra_toolchange",
    "retraction_speed",
    "use_firmware_retraction",
    "slow_down_layer_time",
    "standby_temperature_delta",
    "preheat_time",
    "preheat_steps",
    "machine_start_gcode",
    "filament_start_gcode",
    "change_filament_gcode",
    "wipe",
    "wipe_distance",
    "curr_bed_type",
    "nozzle_volume",
    "nozzle_hrc",
    "required_nozzle_HRC",
    "upward_compatible_machine",
    "is_infill_first",
    "chamber_temperature",
    "thumbnails",
    "thumbnails_format",
    "seam_gap",
    "role_based_wipe_speed",
    "wipe_speed",
    "use_relative_e_distances",
    "accel_to_decel_enable",
    "accel_to_decel_factor",
    "wipe_on_loops",
    "gcode_comments",
    "gcode_label_objects",
    "exclude_object",
    "support_material_interface_fan_speed",
    "internal_bridge_fan_speed",
    "ironing_fan_speed",
    "single_extruder_multi_material_priming",
    "activate_air_filtration",
    "during_print_exhaust_fan_speed",
    "complete_print_exhaust_fan_speed",
    "activate_chamber_temp_control",
    "manual_filament_change",
    "disable_m73",
    "enable_long_retraction_when_cut",
    "long_retractions_when_cut",
    "retraction_distances_when_cut",
    "filament_long_retractions_when_cut",
    "filament_retraction_distances_when_cut",
    "grab_length",
    "bed_temperature_formula",
    "process_notes",
    "printer_notes",
];

/// The `psSkirtBrim`-invalidating keys.
const STEPS_SKIRT_BRIM: &[&str] = &[
    "skirt_type",
    "skirt_loops",
    "skirt_speed",
    "skirt_height",
    "min_skirt_length",
    "single_loop_draft_shield",
    "draft_shield",
    "skirt_distance",
    "skirt_start_angle",
    "ooze_prevention",
    "wipe_tower_x",
    "wipe_tower_y",
    "wipe_tower_rotation_angle",
];

/// The `posSlice`-invalidating keys.
const STEPS_SLICE: &[&str] = &[
    "initial_layer_print_height",
    "nozzle_diameter",
    "filament_shrink",
    "filament_shrinkage_compensation_z",
    "resolution",
    "precise_z_height",
    // Spiral Vase forces a different kind of slicing than the normal model: holes
    // are closed and only the largest area contour is kept at each layer, so
    // toggling it requires complete reslicing.
    "spiral_mode",
];

/// The `psWipeTower` + `psSkirtBrim`-invalidating keys.
const STEPS_WIPE_TOWER: &[&str] = &[
    "print_sequence",
    "filament_type",
    "nozzle_temperature_initial_layer",
    "filament_minimal_purge_on_wipe_tower",
    "filament_max_volumetric_speed",
    "filament_adaptive_volumetric_speed",
    "filament_loading_speed",
    "filament_loading_speed_start",
    "filament_unloading_speed",
    "filament_unloading_speed_start",
    "filament_toolchange_delay",
    "filament_cooling_moves",
    "filament_stamping_loading_speed",
    "filament_stamping_distance",
    "filament_cooling_initial_speed",
    "filament_cooling_final_speed",
    "filament_ramming_parameters",
    "filament_multitool_ramming",
    "filament_multitool_ramming_volume",
    "filament_multitool_ramming_flow",
    "gcode_flavor",
    "single_extruder_multi_material",
    "nozzle_temperature",
    "supertack_plate_temp",
    "cool_plate_temp",
    "textured_cool_plate_temp",
    "eng_plate_temp",
    "hot_plate_temp",
    "textured_plate_temp",
    "enable_prime_tower",
    "enable_wrapping_detection",
    "prime_tower_enable_framework",
    "prime_tower_width",
    "prime_tower_brim_width",
    "prime_tower_skip_points",
    "prime_tower_flat_ironing",
    "first_layer_print_sequence",
    "other_layers_print_sequence",
    "other_layers_print_sequence_nums",
    "extruder_ams_count",
    "filament_map_mode",
    "filament_map",
    "filament_adhesiveness_category",
    "wipe_tower_bridging",
    "wipe_tower_extra_flow",
    "wipe_tower_no_sparse_layers",
    "flush_volumes_matrix",
    "prime_volume",
    "flush_into_infill",
    "flush_into_support",
    "initial_layer_infill_speed",
    "travel_speed",
    "travel_speed_z",
    "initial_layer_speed",
    "initial_layer_travel_speed",
    "slow_down_layers",
    "idle_temperature",
    "wipe_tower_cone_angle",
    "wipe_tower_extra_spacing",
    "wipe_tower_max_purge_speed",
    "wipe_tower_wall_type",
    "wipe_tower_extra_rib_length",
    "wipe_tower_rib_width",
    "wipe_tower_fillet_wall",
    "wipe_tower_filament",
    "wiping_volumes_extruders",
    "enable_filament_ramming",
    "purge_in_prime_tower",
    "z_offset",
    "support_multi_bed_types",
];

/// The `psWipeTower` + `posSupportMaterial` + `posSimplifySupportPath`-invalidating keys.
const STEPS_SUPPORT_MATERIAL: &[&str] = &[
    "filament_soluble",
    "filament_is_support",
    "filament_printable",
    "filament_change_length",
    "independent_support_layer_height",
];

/// The keys invalidating the perimeter / infill / support chain plus `psSkirtBrim`.
const STEPS_PERIMETERS: &[&str] = &[
    "initial_layer_line_width",
    "min_layer_height",
    "max_layer_height",
    "enable_arc_fitting",
    "print_order",
    "wall_sequence",
];

impl Print {
    /// `Print::invalidate_state_by_config_options(new_config, opt_keys)`.
    ///
    /// The `new_config` argument is unused upstream too (it is commented out in
    /// the signature), so it is not taken here.
    pub fn invalidate_state_by_config_options(&mut self, opt_keys: &[String]) -> bool {
        if opt_keys.is_empty() {
            return false;
        }

        let mut steps: Vec<PrintStep> = Vec::new();
        let mut osteps: Vec<PrintObjectStep> = Vec::new();
        let mut invalidated = false;

        for opt_key in opt_keys {
            let key = opt_key.as_str();
            if STEPS_GCODE.contains(&key) {
                // These options only affect G-code export, or they are just notes
                // without influence on the generated G-code, so there is nothing to
                // invalidate.
                steps.push(PrintStep::GCodeExport);
            } else if STEPS_SKIRT_BRIM.contains(&key) {
                steps.push(PrintStep::SkirtBrim);
            } else if STEPS_SLICE.contains(&key) {
                osteps.push(PrintObjectStep::Slice);
            } else if STEPS_WIPE_TOWER.contains(&key) {
                steps.push(PrintStep::WipeTower);
                steps.push(PrintStep::SkirtBrim);
            } else if STEPS_SUPPORT_MATERIAL.contains(&key) {
                steps.push(PrintStep::WipeTower);
                // A soluble support interface / non-soluble base interface produces
                // non-soluble interface layers below soluble interface layers. Thus
                // switching between soluble / non-soluble interface layer material
                // may require recalculation of supports.
                // FIXME (upstream) Killing supports on any change of
                // "filament_soluble" is rough.
                osteps.push(PrintObjectStep::SupportMaterial);
                osteps.push(PrintObjectStep::SimplifySupportPath);
            } else if STEPS_PERIMETERS.contains(&key) {
                osteps.push(PrintObjectStep::Perimeters);
                osteps.push(PrintObjectStep::EstimateCurledExtrusions);
                osteps.push(PrintObjectStep::Infill);
                osteps.push(PrintObjectStep::SupportMaterial);
                osteps.push(PrintObjectStep::SimplifyPath);
                osteps.push(PrintObjectStep::SimplifyInfill);
                osteps.push(PrintObjectStep::SimplifySupportPath);
                steps.push(PrintStep::SkirtBrim);
            } else if key == "z_hop_types" {
                osteps.push(PrintObjectStep::DetectOverhangsForLift);
            } else {
                // For legacy, if we cannot handle this option let's invalidate all
                // steps.
                // FIXME (upstream) invalidate all steps of all objects as well?
                invalidated |= self.invalidate_all_steps();
                // Continue with the other opt_keys to possibly invalidate any
                // object-specific steps.
            }
        }

        steps.sort_unstable_by_key(|s| *s as usize);
        steps.dedup();
        for step in steps {
            invalidated |= self.invalidate_step(step);
        }
        osteps.sort_unstable_by_key(|s| *s as usize);
        osteps.dedup();
        for ostep in osteps {
            for idx in 0..self.objects.len() {
                invalidated |= self.invalidate_object_step(idx, ostep);
            }
        }

        invalidated
    }
}

// ---------------------------------------------------------------------------
// Config diffs
// ---------------------------------------------------------------------------

/// The `filament_` prefix that turns an extruder retract key into the filament
/// profile's override of it.
const FILAMENT_PREFIX: &str = "filament_";

/// `ConfigOption::apply_override(rhs, default_index)` (`Config.hpp`): fold a
/// filament profile's *nullable* override vector into a printer option.
///
/// Two implementations upstream, selected by the dynamic type:
///
/// * `ConfigOption::apply_override` (the scalar base) is a plain assignment that
///   reports whether anything changed.
/// * `ConfigOptionVector<T>::apply_override` merges per extruder: a `nil` entry
///   at index `i` keeps the printer's own value, a non-`nil` entry replaces it.
///
/// Upstream throws `ConfigurationError` when `self` is nullable or the two types
/// differ; neither can happen for the `extruder_retract_keys` pairs (the printer
/// option is never nullable and `filament_<key>` is declared as the nullable twin
/// of `<key>`), so the port reports "not modified" instead of unwinding.
fn config_option_apply_override(
    target: &mut ConfigOption,
    rhs: &ConfigOption,
    default_index: &[i32],
) -> bool {
    if !target.is_vector() {
        // `ConfigOption::apply_override()`, the scalar base implementation.
        if target == rhs {
            return false;
        }
        let _ = target.set(rhs);
        return true;
    }
    debug_assert!(!target.nullable(), "Cannot override a nullable ConfigOption.");
    if target.nullable() || target.ty() != rhs.ty() {
        return false;
    }
    if !rhs.nullable() {
        // Overriding a non-nullable object with another non-nullable object.
        if target == rhs {
            return false;
        }
        let _ = target.set(rhs);
        return true;
    }

    /// The body of the nullable branch, shared by the four vector payloads.
    fn merge<T: Clone>(
        values: &mut Vec<T>,
        rhs: &[T],
        is_nil: impl Fn(&T) -> bool,
        default_index: &[i32],
    ) -> bool {
        // `cnt < 1` (either side empty) means "nothing to override": this is what
        // makes the empty `retraction_distances_when_cut` placeholder below a no-op.
        if values.is_empty() || rhs.is_empty() {
            return false;
        }
        let default_value = values.clone();
        // Upstream resizes with `this->values.front()`, i.e. pads with the *first*
        // printer value rather than the last one.
        let pad = values[0].clone();
        values.resize(rhs.len(), pad);
        debug_assert_eq!(default_index.len(), rhs.len());
        let mut modified = false;
        for (i, r) in rhs.iter().enumerate() {
            if !is_nil(r) {
                values[i] = r.clone();
                modified = true;
            } else {
                // Upstream writes `default_index[i] - 1 < default_value.size()`,
                // an `int` compared against a `size_t`: a zero or negative map
                // entry converts to a huge unsigned value, fails the test and
                // falls through to `default_value[0]`. `filament_map` is 1-based,
                // so entry `i` names the physical extruder filament `i` sits on.
                let j = default_index.get(i).copied().unwrap_or(0) - 1;
                values[i] = if j >= 0 && (j as usize) < default_value.len() {
                    default_value[j as usize].clone()
                } else {
                    default_value[0].clone()
                };
            }
        }
        modified
    }

    match (target, rhs) {
        (ConfigOption::Floats { values, .. }, ConfigOption::Floats { values: rv, .. })
        | (ConfigOption::Percents { values, .. }, ConfigOption::Percents { values: rv, .. }) => {
            merge(values, rv, |v| v.is_nan(), default_index)
        }
        (ConfigOption::Ints { values, .. }, ConfigOption::Ints { values: rv, .. })
        | (ConfigOption::Enums { values, .. }, ConfigOption::Enums { values: rv, .. }) => {
            merge(values, rv, |v| *v == INTS_NIL, default_index)
        }
        (ConfigOption::Bools { values, .. }, ConfigOption::Bools { values: rv, .. }) => {
            merge(values, rv, |v| *v == BOOLS_NIL, default_index)
        }
        (
            ConfigOption::FloatsOrPercents { values, .. },
            ConfigOption::FloatsOrPercents { values: rv, .. },
        ) => merge(values, rv, |v| v.value.is_nan(), default_index),
        _ => false,
    }
}

/// `compute_filament_override_value(opt_key, opt_old_machine, opt_new_machine,
/// opt_new_filament, new_full_config, diff_keys, filament_overrides, f_maps)`
/// (`PrintConfig.cpp`).
///
/// Folds the filament profile's `filament_<opt_key>` override into the printer's
/// `<opt_key>`. When the merged value differs from the one the `Print` currently
/// holds, the key joins `diff_keys` (so the right steps are invalidated) and the
/// merged option is recorded in `filament_overrides`, which `Print::apply` copies
/// over `Print::config` *after* `apply_only(new_full_config, print_diff)` has
/// written the raw printer value.
///
/// This is not multi-material-only machinery: a single-extruder print whose
/// filament profile sets `filament_retraction_length` reaches the G-code writer
/// through exactly this path.
///
/// The sixteen keys this reads, one per entry of `extruder_retract_keys` that has
/// a `filament_` twin (the key name is assembled at run time, so this list is the
/// only place they are spelled out):
///
/// * `filament_retraction_length`, `filament_retraction_speed`,
///   `filament_deretraction_speed`, `filament_retraction_minimum_travel`
/// * `filament_z_hop`, `filament_z_hop_types`, `filament_retract_lift_above`,
///   `filament_retract_lift_below`, `filament_retract_lift_enforce`
/// * `filament_retract_restart_extra`, `filament_retract_before_wipe`,
///   `filament_retract_when_changing_layer`
/// * `filament_wipe`, `filament_wipe_distance`
/// * `filament_long_retractions_when_cut`,
///   `filament_retraction_distances_when_cut` (gated on
///   `enable_long_retraction_when_cut`, see below)
///
/// `travel_slope` is an `extruder_retract_key` with no `filament_travel_slope`
/// twin, so it diffs as a plain option.
#[allow(clippy::too_many_arguments)]
fn compute_filament_override_value(
    opt_key: &str,
    opt_old_machine: &ConfigOption,
    opt_new_machine: &ConfigOption,
    opt_new_filament: &ConfigOption,
    new_full_config: &DynamicPrintConfig,
    diff_keys: &mut Vec<String>,
    filament_overrides: &mut DynamicPrintConfig,
    f_maps: &[i32],
) {
    // `bool is_nil = opt_new_filament->is_nil();` upstream: computed, never read.
    // A fully `nil` override still goes through `apply_override`, which restores
    // the printer's own value per extruder - `nil` means "no override", not zero.

    // Upstream: "ugly code, for these params, we should ignore the value in
    // filament params". The two long-retraction keys only honour the filament
    // profile when `enable_long_retraction_when_cut` is at the filament level.
    let long_retraction_from_filament = new_full_config
        .option("enable_long_retraction_when_cut")
        .and_then(|o| o.get_int().ok())
        // Upstream dereferences the option unconditionally; a config without the
        // key is treated as `Disabled` here rather than crashing.
        .unwrap_or(LongRetractionLevel::Disabled as i32)
        == LongRetractionLevel::EnableFilament as i32;
    let replacement = if !long_retraction_from_filament && opt_key == "long_retractions_when_cut" {
        // An all-`nil` vector of the filament option's length: every entry falls
        // back to the printer's value, but the printer vector is still *resized*
        // to the filament count on the way through `apply_override`.
        Some(ConfigOption::bools_nullable(vec![
            BOOLS_NIL;
            opt_new_filament.size()
        ]))
    } else if !long_retraction_from_filament && opt_key == "retraction_distances_when_cut" {
        // QUIRK (upstream, preserved): this branch fills the *bools* local
        // (`opt_long_retraction_default`) with the nil padding and then points
        // `opt_new_filament` at `opt_retraction_distance_default`, which was never
        // touched and is therefore empty. An empty override makes `apply_override`
        // return early, so the filament value is ignored - the intended effect,
        // reached by accident. The observable difference from the sibling branch
        // above is that the printer vector is *not* resized to the filament count.
        Some(ConfigOption::floats_nullable(Vec::new()))
    } else {
        None
    };
    let opt_new_filament = replacement.as_ref().unwrap_or(opt_new_filament);

    let mut opt_copy = opt_new_machine.clone();
    config_option_apply_override(&mut opt_copy, opt_new_filament, f_maps);
    if *opt_old_machine != opt_copy {
        diff_keys.push(opt_key.to_string());
        filament_overrides.set_key_value(opt_key, opt_copy);
    }
}

/// `custom_per_printz_gcodes_tool_changes_differ(va, vb)` (PrintApply.cpp:188-217).
///
/// "Returns true if `va == vb` when all `CustomGCode` items that are not
/// `ToolChangeCode` are ignored." Two cursors walk the lists, each skipping any
/// item that is not a tool change, and the first mismatch -- a whole [`Item`]
/// comparison, not just its `print_z` and `extruder` -- or an early end on
/// either side means they differ.
fn custom_per_printz_gcodes_tool_changes_differ(va: &[CustomGCodeItem], vb: &[CustomGCodeItem]) -> bool {
    let (mut ia, mut ib) = (0usize, 0usize);
    while ia != va.len() || ib != vb.len() {
        if ia != va.len() && va[ia].type_ != CustomGCodeType::ToolChange {
            // Skip any CustomGCode items which are not tool changes.
            ia += 1;
            continue;
        }
        if ib != vb.len() && vb[ib].type_ != CustomGCodeType::ToolChange {
            ib += 1;
            continue;
        }
        if ia == va.len() || ib == vb.len() {
            // One list contains more tool changes than the other.
            return true;
        }
        debug_assert_eq!(va[ia].type_, CustomGCodeType::ToolChange);
        debug_assert_eq!(vb[ib].type_, CustomGCodeType::ToolChange);
        if va[ia] != vb[ib] {
            // The two tool changes differ.
            return true;
        }
        ia += 1;
        ib += 1;
    }
    // There is no change in the custom tool changes.
    false
}

/// `print_config_diffs(current_config, new_full_config, filament_overrides,
/// plate_index, filament_maps)`: collect the changes to the print config,
/// accounting for the filament profile's overrides of the extruder retract values.
///
/// The per-plate `wipe_tower_x` / `wipe_tower_y` branch is not ported (see the
/// module doc), so those keys diff as plain options.
pub fn print_config_diffs(
    current_config: &crate::print_config::PrintConfig,
    new_full_config: &DynamicPrintConfig,
    filament_overrides: &mut DynamicPrintConfig,
    filament_maps: &[i32],
) -> Vec<String> {
    let extruder_retract_keys = print_config_def().extruder_retract_keys();
    let mut print_diff = Vec::new();
    for opt_key in current_config.keys() {
        let Some(opt_old) = current_config.option(&opt_key) else {
            continue;
        };
        // FIXME (upstream) `opt_new` may be null when executing some test cases.
        let Some(opt_new) = new_full_config.option(&opt_key) else {
            continue;
        };
        // `std::binary_search(extruder_retract_keys...)`; the list is sorted.
        let opt_new_filament = if extruder_retract_keys
            .binary_search_by(|k| k.as_str().cmp(opt_key.as_str()))
            .is_ok()
        {
            new_full_config.option(&format!("{FILAMENT_PREFIX}{opt_key}"))
        } else {
            None
        };

        if let Some(opt_new_filament) = opt_new_filament {
            compute_filament_override_value(
                &opt_key,
                opt_old,
                opt_new,
                opt_new_filament,
                new_full_config,
                &mut print_diff,
                filament_overrides,
                filament_maps,
            );
        } else if opt_new != opt_old {
            print_diff.push(opt_key);
        }
    }
    print_diff
}

/// `new_full_config.option<ConfigOptionInts>("filament_map")->values`: the 1-based
/// physical extruder each filament is assigned to, passed down to
/// `apply_override` as the fallback index of a `nil` entry.
fn filament_maps_of(new_full_config: &DynamicPrintConfig) -> Vec<i32> {
    match new_full_config.option("filament_map") {
        Some(ConfigOption::Ints { values, .. }) => values.clone(),
        _ => Vec::new(),
    }
}

/// `full_print_config_diffs(current_full_config, new_full_config, plate_index)`:
/// prepare for storing the full print config into `new_full_config`, to be
/// exported into the G-code and used by the placeholder parser.
pub fn full_print_config_diffs(
    current_full_config: &DynamicPrintConfig,
    new_full_config: &DynamicPrintConfig,
) -> Vec<String> {
    let mut full_config_diff = Vec::new();
    for opt_key in new_full_config.keys() {
        let opt_old = current_full_config.option(&opt_key);
        let opt_new = new_full_config.option(&opt_key);
        if opt_old.is_none() || opt_old != opt_new {
            full_config_diff.push(opt_key);
        }
    }
    full_config_diff
}

// ---------------------------------------------------------------------------
// Print::apply
// ---------------------------------------------------------------------------

/// The `update_apply_status` accumulator of `Print::apply`.
struct ApplyStatusAcc(ApplyStatus);

impl ApplyStatusAcc {
    #[inline]
    fn update(&mut self, invalidated: bool) {
        let s = if invalidated {
            ApplyStatus::Invalidated
        } else {
            ApplyStatus::Changed
        };
        self.0 = self.0.max(s);
    }
}

impl Print {
    /// `Print::apply(model, new_full_config)`.
    pub fn apply(&mut self, model: &Model, mut new_full_config: DynamicPrintConfig) -> ApplyStatus {
        // Normalize the config.
        for key in ["print_settings_id", "filament_settings_id", "printer_settings_id"] {
            let _ = new_full_config.option_mut(key, true);
        }

        let used_filaments = self.extruders(true);
        new_full_config.normalize_fdm_1();
        let _changed_keys =
            new_full_config.normalize_fdm_2(self.objects.len() as i32, used_filaments.len() as i32);

        self.support_used = new_full_config
            .option("enable_support")
            .and_then(|o| o.get_bool().ok())
            .unwrap_or(false);

        // The `has_scarf_joint_seam` write-back is not ported; see the module doc.

        // Apply the extruder related values.
        new_full_config.update_values_to_printer_extruders(
            None,
            PRINTER_OPTIONS_WITH_VARIANT_1,
            "printer_extruder_id",
            "printer_extruder_variant",
            1,
        );
        new_full_config.update_values_to_printer_extruders(
            None,
            PRINTER_OPTIONS_WITH_VARIANT_2,
            "printer_extruder_id",
            "printer_extruder_variant",
            2,
        );
        // Update the print config related with variants.
        new_full_config.update_values_to_printer_extruders(
            None,
            PRINT_OPTIONS_WITH_VARIANT,
            "print_extruder_id",
            "print_extruder_variant",
            1,
        );
        // `m_ori_full_print_config = new_full_config;` is not ported: its only
        // reader is `update_filament_maps_to_config`, the automatic filament
        // mapping of multi-extruder printers.
        new_full_config.update_values_to_printer_extruders_for_multiple_filaments(
            None,
            FILAMENT_OPTIONS_WITH_VARIANT,
            "filament_self_index",
            "filament_extruder_variant",
        );

        // Find the modified keys of the various configs. Resolve the overrides of
        // the extruder retract values by the filament profile.
        let filament_maps = filament_maps_of(&new_full_config);
        let mut filament_overrides = DynamicPrintConfig::default();
        let print_diff = print_config_diffs(
            &self.config,
            &new_full_config,
            &mut filament_overrides,
            &filament_maps,
        );
        let full_config_diff = full_print_config_diffs(&self.full_print_config, &new_full_config);
        // Collect the changes to the object and region configs.
        let object_diff = self.default_object_config.diff(&new_full_config);
        let region_diff = self.default_region_config.diff(&new_full_config);

        // Do not use `ApplyStatus` directly as the max function is used when
        // updating apply_status.
        let mut acc = ApplyStatusAcc(ApplyStatus::Unchanged);
        if !(print_diff.is_empty() && object_diff.is_empty() && region_diff.is_empty()) {
            acc.update(false);
        }

        // The following call may stop the background processing.
        if !print_diff.is_empty() {
            let invalidated = self.invalidate_state_by_config_options(&print_diff);
            acc.update(invalidated);
        }

        let mut num_extruders = self.config.filament_diameter().len();
        let mut num_extruders_changed = false;
        if !full_config_diff.is_empty() {
            let invalidated = self.invalidate_step(PrintStep::GCodeExport);
            acc.update(invalidated);
            // It is safe to change m_config now, after the
            // invalidate_state_by_config_options() call above.
            let _ = self.config.apply_only(&new_full_config, &print_diff, true);
            // Some filament overrides may hold values that differ from
            // `new_full_config` but are equal to `Print::config`, so they have to be
            // written *after* the raw printer values above.
            let _ = self.config.apply(&filament_overrides, false);
            // Handle the changes to the object config defaults.
            let _ = self
                .default_object_config
                .apply_only(&new_full_config, &object_diff, true);
            // Handle the changes to the region config defaults.
            let _ = self
                .default_region_config
                .apply_only(&new_full_config, &region_diff, true);
            self.full_print_config = new_full_config.clone();
            if num_extruders != self.config.filament_diameter().len() {
                num_extruders = self.config.filament_diameter().len();
                num_extruders_changed = true;
            }
        }

        let mut model_object_status_db = ModelObjectStatusDb::default();

        // Upstream evaluates `this->shrinkage_compensation()` inside step 4, where
        // `m_objects` still holds the *old* PrintObjects and `m_config` already
        // holds the new filament options. The old objects are moved out of `self`
        // below, so the value is captured here, at the same point in the config
        // timeline and over the same object list.
        let shrinkage_compensation = self.shrinkage_compensation();

        // The old PrintObjects, moved out so a reused one can be handed to the new
        // list and a deleted one simply dropped.
        let mut old_objects: Vec<Option<PrintObject>> =
            std::mem::take(&mut self.objects).into_iter().map(Some).collect();
        let mut shared_regions = std::mem::take(&mut self.shared_regions);

        // 1) Synchronize model objects.
        let mut print_regions_reshuffled = false;
        if model.id() != self.model.id() {
            // Kill everything, initialize from scratch. Stop background processing.
            self.ctl.call_cancel_callback();
            let invalidated = self.state.invalidate_all(&self.ctl);
            acc.update(invalidated);
            for slot in old_objects.iter_mut() {
                let Some(mut object) = slot.take() else { continue };
                model_object_status_db.add(object.model_object_id(), ModelObjectStatusKind::Deleted);
                let invalidated = object.invalidate_all_steps(&self.ctl);
                acc.update(invalidated);
            }
            old_objects.clear();
            print_regions_reshuffled = true;
            self.model = model.clone();
            for model_object in &self.model.objects {
                model_object_status_db.add(model_object.id(), ModelObjectStatusKind::New);
            }
        } else {
            // BBS: "replace model custom gcode with current plate custom gcode"
            // (PrintApply.cpp:1287-1302). Upstream nests the whole
            // `model_object_list_*` chain below inside this `else`, so this runs
            // on every re-apply of the *same* model and not at all on a fresh
            // one -- a freshly loaded model takes the arm above, where
            // `self.model = model.clone()` has already copied both fields.
            self.model.curr_plate_index = model.curr_plate_index;
            let ours = self.model.get_curr_plate_custom_gcodes();
            let theirs = model.get_curr_plate_custom_gcodes();
            if ours != theirs {
                // A tool change is applied as a colour change on a
                // single-extruder printer, so the tool ordering does not need
                // invalidating there. Upstream's FIXME stands with it: the tool
                // ordering may be invalidated unnecessarily when
                // `custom_gcode_per_print_z.mode` does not apply to the active
                // print and is then reset, leaving it applicable but empty.
                let invalidated = if num_extruders_changed
                    || (num_extruders > 1
                        && custom_per_printz_gcodes_tool_changes_differ(&ours.gcodes, &theirs.gcodes))
                {
                    // The tool ordering and the wipe tower are no more valid.
                    self.invalidate_steps(&[PrintStep::WipeTower, PrintStep::GCodeExport])
                } else {
                    // No change in the tool changes stored in
                    // `custom_gcode_per_print_z`, so no need to update the tool
                    // ordering.
                    self.invalidate_step(PrintStep::GCodeExport)
                };
                acc.update(invalidated);
                self.model
                    .plates_custom_gcodes
                    .insert(self.model.curr_plate_index, theirs);
            }

            if model_object_list_equal(&self.model, model) {
                // The object list did not change.
                for model_object in &self.model.objects {
                    model_object_status_db.add(model_object.id(), ModelObjectStatusKind::Old);
                }
            } else if model_object_list_extended(&self.model, model) {
                // Add the new objects. Their volumes and configs will be synchronized
                // later.
                for model_object in &self.model.objects {
                    model_object_status_db.add(model_object.id(), ModelObjectStatusKind::Old);
                }
                for i in self.model.objects.len()..model.objects.len() {
                    model_object_status_db.add(model.objects[i].id(), ModelObjectStatusKind::New);
                    self.model.objects.push(model.objects[i].clone());
                }
            } else {
                // Reorder the objects, add the new objects. First stop background
                // processing before shuffling or deleting the PrintObjects.
                self.ctl.call_cancel_callback();
                let mut model_objects_old: Vec<Option<ModelObject>> = std::mem::take(&mut self.model.objects)
                    .into_iter()
                    .map(Some)
                    .collect();
                let mut order: Vec<usize> = (0..model_objects_old.len()).collect();
                order.sort_by_key(|&i| model_objects_old[i].as_ref().unwrap().id());
                self.model.objects.reserve(model.objects.len());
                for mobj in &model.objects {
                    let found = order
                        .binary_search_by(|&i| {
                            model_objects_old[i]
                                .as_ref()
                                .map(|o| o.id())
                                .unwrap_or(ObjectId(u64::MAX))
                                .cmp(&mobj.id())
                        })
                        .ok()
                        .map(|k| order[k]);
                    match found {
                        None => {
                            // New ModelObject added.
                            self.model.objects.push(mobj.clone());
                            model_object_status_db.add(mobj.id(), ModelObjectStatusKind::New);
                        }
                        Some(i) => {
                            // Existing ModelObject re-added (possibly moved in the list).
                            self.model.objects.push(model_objects_old[i].take().unwrap());
                            model_object_status_db.add(mobj.id(), ModelObjectStatusKind::Moved);
                        }
                    }
                }
                let mut deleted_any = false;
                for model_object in model_objects_old.iter().flatten() {
                    if model_object_status_db.add_if_new(model_object.id(), ModelObjectStatusKind::Deleted) {
                        deleted_any = true;
                    }
                }
                if deleted_any {
                    // Delete the PrintObjects of the deleted ModelObjects.
                    for slot in old_objects.iter_mut() {
                        let is_deleted = slot.as_ref().is_some_and(|o| {
                            model_object_status_db.get(o.model_object_id()).status
                                == ModelObjectStatusKind::Deleted
                        });
                        if is_deleted {
                            let mut object = slot.take().unwrap();
                            let invalidated = object.invalidate_all_steps(&self.ctl);
                            acc.update(invalidated);
                        }
                    }
                    print_regions_reshuffled = true;
                }
            }
        }

        // 2) Map print objects including their transformation matrices.
        let mut print_object_status_db = PrintObjectStatusDb::new(&old_objects);

        // 3) Synchronize ModelObjects & PrintObjects.
        const SOLID_OR_MODIFIER_TYPES: &[ModelVolumeType] = &[
            ModelVolumeType::ModelPart,
            ModelVolumeType::NegativeVolume,
            ModelVolumeType::ParameterModifier,
        ];
        for idx_model_object in 0..model.objects.len() {
            let model_object_id = self.model.objects[idx_model_object].id();
            let status_kind = model_object_status_db.get(model_object_id).status;
            if status_kind == ModelObjectStatusKind::New {
                // PrintObject instances will be added in the next loop.
                continue;
            }
            debug_assert!(
                status_kind == ModelObjectStatusKind::Old || status_kind == ModelObjectStatusKind::Moved
            );
            let model_object_new = &model.objects[idx_model_object];

            // Check whether a model part volume was added or removed, or whether
            // their transformations or order changed. Only volume IDs, types,
            // transformation matrices and their order are checked; configuration
            // and other parameters are NOT checked.
            //
            // `model_mmu_segmentation_data_changed` / `model_fuzzy_skin_data_changed`
            // need the painting data, which is not ported; both are constant false,
            // as is the `is_mm_painted() && num_extruders_changed` disjunct.
            let (
                solid_or_modifier_differ,
                supports_differ,
                layer_height_ranges_differ,
                model_origin_translation_differ,
                layer_height_profile_differ,
            ) = {
                let model_object = &self.model.objects[idx_model_object];
                (
                    model_volume_list_changed(model_object, model_object_new, SOLID_OR_MODIFIER_TYPES),
                    model_volume_list_changed(
                        model_object,
                        model_object_new,
                        &[ModelVolumeType::SupportBlocker],
                    ) || model_volume_list_changed(
                        model_object,
                        model_object_new,
                        &[ModelVolumeType::SupportEnforcer],
                    ),
                    !layer_height_ranges_equal(
                        &model_object.layer_config_ranges,
                        &model_object_new.layer_config_ranges,
                        model_object_new.layer_height_profile.is_empty(),
                    ),
                    model_object.origin_translation != model_object_new.origin_translation,
                    !model_object
                        .layer_height_profile
                        .timestamp_matches(&model_object_new.layer_height_profile),
                )
            };

            let print_objects_range = print_object_status_db.range(model_object_id);
            // The list can be empty if all instances are out of the print bed.
            // All PrintObjects in the range point at the same PrintObjectRegions.
            if let Some(&first) = print_objects_range.first() {
                let po_idx = print_object_status_db.db[first].print_object;
                let regions = old_objects[po_idx].as_ref().and_then(|o| o.shared_regions_id());
                model_object_status_db
                    .get_mut(model_object_id)
                    .print_object_regions = regions;
            }

            if solid_or_modifier_differ
                || model_origin_translation_differ
                || layer_height_ranges_differ
                || layer_height_profile_differ
            {
                // The very first step (the slicing step) is invalidated. One may
                // freely remove all associated PrintObjects.
                let regions = model_object_status_db.get(model_object_id).print_object_regions;
                let regions_status =
                    if regions.is_none() || model_origin_translation_differ || layer_height_ranges_differ {
                        // Drop print_object_regions.
                        PrintObjectRegionsStatus::Invalid
                    } else {
                        // Reuse the bounding boxes of print_object_regions for the
                        // ModelVolumes with unmodified transformation.
                        PrintObjectRegionsStatus::PartiallyValid
                    };
                model_object_status_db
                    .get_mut(model_object_id)
                    .print_object_regions_status = regions_status;
                for &i in &print_objects_range {
                    let po_idx = print_object_status_db.db[i].print_object;
                    if let Some(object) = old_objects[po_idx].as_mut() {
                        let invalidated = object.invalidate_all_steps(&self.ctl);
                        acc.update(invalidated);
                    }
                    print_object_status_db.db[i].status = PrintObjectStatusKind::Deleted;
                }
                if let Some(regions_idx) = regions {
                    if regions_status == PrintObjectRegionsStatus::PartiallyValid {
                        // Drop everything from PrintObjectRegions but those
                        // VolumeExtents that are still valid.
                        print_objects_regions_invalidate_keep_some_volumes(
                            &mut shared_regions[regions_idx],
                            &self.model.objects[idx_model_object].volumes,
                            &model_object_new.volumes,
                        );
                    } else {
                        shared_regions[regions_idx].clear();
                    }
                }
                // Copy the content of the ModelObject including its ID.
                self.model.objects[idx_model_object] = model_object_new.clone();
            } else {
                model_object_status_db
                    .get_mut(model_object_id)
                    .print_object_regions_status = PrintObjectRegionsStatus::Valid;
                if supports_differ {
                    // First stop background processing before shuffling or deleting
                    // the ModelVolumes in the ModelObject's list.
                    self.ctl.call_cancel_callback();
                    acc.update(false);
                    // Invalidate just the supports step.
                    for &i in &print_objects_range {
                        let po_idx = print_object_status_db.db[i].print_object;
                        if let Some(object) = old_objects[po_idx].as_mut() {
                            let (invalidated, print_steps) =
                                object.invalidate_step(PrintObjectStep::SupportMaterial, &self.ctl);
                            acc.update(invalidated);
                            let invalidated = self.state.invalidate_multiple(print_steps, &self.ctl);
                            acc.update(invalidated);
                        }
                    }
                    // Copy just the support volumes.
                    model_volume_list_update_supports(
                        &mut self.model.objects[idx_model_object],
                        model_object_new,
                    );
                }
                // `model_custom_supports_data_changed`, `model_custom_seam_data_changed`
                // and `model_brim_points_data_changed` need painting / brim-point
                // data that is not ported; all three are constant false.
            }

            if !solid_or_modifier_differ {
                // Synchronize the object's config.
                let object_config_changed = !self.model.objects[idx_model_object]
                    .config
                    .timestamp_matches(&model_object_new.config);
                if object_config_changed {
                    let cfg = model_object_new.config.clone();
                    self.model.objects[idx_model_object].config.assign_config(&cfg);
                }
                if !object_diff.is_empty() || object_config_changed || num_extruders_changed {
                    let new_config = object_config_from_model_object(
                        &self.default_object_config,
                        &self.model.objects[idx_model_object],
                        num_extruders,
                    );
                    for &i in &print_objects_range {
                        let po_idx = print_object_status_db.db[i].print_object;
                        let Some(object) = old_objects[po_idx].as_mut() else {
                            continue;
                        };
                        let diff = object.config().diff(&new_config);
                        if !diff.is_empty() {
                            let old_config = object.config().clone();
                            let (invalidated, print_steps) = object.invalidate_state_by_config_options(
                                &old_config,
                                &new_config,
                                &diff,
                                &self.ctl,
                            );
                            acc.update(invalidated);
                            let invalidated = self.state.invalidate_multiple(&print_steps, &self.ctl);
                            acc.update(invalidated);
                            object.config_apply_only(&new_config, &diff);
                        }
                    }
                }
                // Synchronize (just copy) the remaining data of the ModelVolumes.
                model_volume_list_copy_configs(
                    &mut self.model.objects[idx_model_object],
                    model_object_new,
                    ModelVolumeType::ModelPart,
                );
                model_volume_list_copy_configs(
                    &mut self.model.objects[idx_model_object],
                    model_object_new,
                    ModelVolumeType::ParameterModifier,
                );
                let src_ranges = model_object_new.layer_config_ranges.clone();
                layer_height_ranges_copy_configs(
                    &mut self.model.objects[idx_model_object].layer_config_ranges,
                    &src_ranges,
                );
                // Copy the ModelObject name, input_file and instances. The instances
                // are compared against the PrintObject instances in the next step.
                self.model.objects[idx_model_object].name = model_object_new.name.clone();
                self.model.objects[idx_model_object].input_file = model_object_new.input_file.clone();
                // Only refresh the ModelInstances if there is any change.
                let instances_relisted = {
                    let mo = &self.model.objects[idx_model_object];
                    mo.instances.len() != model_object_new.instances.len()
                        || !mo
                            .instances
                            .iter()
                            .zip(model_object_new.instances.iter())
                            .all(|(l, r)| l.id() == r.id())
                };
                if instances_relisted {
                    // The G-code generator accesses model_object.instances to
                    // generate the sequential print ordering matching the Plater
                    // object list.
                    let invalidated = self.invalidate_step(PrintStep::GCodeExport);
                    acc.update(invalidated);
                    let mo = &mut self.model.objects[idx_model_object];
                    mo.instances.clear();
                    mo.instances.extend(model_object_new.instances.iter().cloned());
                } else {
                    let instances_moved = {
                        let mo = &self.model.objects[idx_model_object];
                        !mo.instances
                            .iter()
                            .zip(model_object_new.instances.iter())
                            .all(|(l, r)| {
                                l.print_volume_state == r.print_volume_state
                                    && l.printable == r.printable
                                    && l.get_matrix() == r.get_matrix()
                            })
                    };
                    if instances_moved {
                        // If some of the instances changed, the bounding box of the
                        // updated ModelObject is likely no longer valid.
                        self.model.objects[idx_model_object].invalidate_bounding_box();
                        // Synchronize the content of the instances.
                        // `is_printable_filament_changed` is not ported.
                        let mo = &mut self.model.objects[idx_model_object];
                        for (old_instance, new_instance) in
                            mo.instances.iter_mut().zip(model_object_new.instances.iter())
                        {
                            old_instance.set_transformation(*new_instance.get_transformation());
                            old_instance.print_volume_state = new_instance.print_volume_state;
                            old_instance.printable = new_instance.printable;
                        }
                    }
                }
            }
        }

        // 4) Generate PrintObjects from ModelObjects and their instances.
        let mut print_objects_new: Vec<PrintObject> = Vec::new();
        let n_old_print_objects = print_object_status_db.db.len();
        {
            let mut new_objects = false;
            // Walk over all new model objects and check whether there are matching
            // PrintObjects.
            for idx_model_object in 0..self.model.objects.len() {
                let model_object_id = self.model.objects[idx_model_object].id();
                let print_instances = print_objects_from_model_object(
                    &self.model.objects[idx_model_object],
                    shrinkage_compensation,
                );
                model_object_status_db.reuse(model_object_id).print_instances = print_instances.clone();

                let mut old: Vec<usize> = print_object_status_db
                    .range(model_object_id)
                    .into_iter()
                    .filter(|&i| print_object_status_db.db[i].status != PrintObjectStatusKind::Deleted)
                    .collect();

                // Producing the config for a PrintObject on demand, cached in
                // `print_object_last`.
                let mut print_object_last: Option<PrintObjectConfig> = None;

                if old.is_empty() {
                    // Simple case, just generate new instances.
                    for pi in print_instances {
                        let mut print_object =
                            PrintObject::new(&self.model.objects[idx_model_object], pi.trafo, pi.instances);
                        let cfg = print_object_last.clone().unwrap_or_else(|| {
                            object_config_from_model_object(
                                &self.default_object_config,
                                &self.model.objects[idx_model_object],
                                num_extruders,
                            )
                        });
                        print_object.config_apply(&cfg);
                        print_object_last = Some(cfg);
                        print_objects_new.push(print_object);
                        new_objects = true;
                    }
                    continue;
                }

                // Complex case, try to merge the two lists. Sort the old ones
                // lexicographically by their trafos.
                old.sort_by(|&a, &b| {
                    let (ta, tb) = (
                        print_object_status_db.db[a].trafo,
                        print_object_status_db.db[b].trafo,
                    );
                    if transform3d_lower(&ta, &tb) {
                        std::cmp::Ordering::Less
                    } else if transform3d_lower(&tb, &ta) {
                        std::cmp::Ordering::Greater
                    } else {
                        std::cmp::Ordering::Equal
                    }
                });
                // Merge the old / new lists.
                let mut it_old = 0usize;
                for new_instances in print_instances {
                    while it_old < old.len()
                        && transform3d_lower(
                            &print_object_status_db.db[old[it_old]].trafo,
                            &new_instances.trafo,
                        )
                    {
                        it_old += 1;
                    }
                    if it_old == old.len()
                        || !transform3d_equal(
                            &print_object_status_db.db[old[it_old]].trafo,
                            &new_instances.trafo,
                        )
                    {
                        // This is a new instance (or a set of instances with the
                        // same trafo). Just add it.
                        let mut print_object = PrintObject::new(
                            &self.model.objects[idx_model_object],
                            new_instances.trafo,
                            new_instances.instances,
                        );
                        let cfg = print_object_last.clone().unwrap_or_else(|| {
                            object_config_from_model_object(
                                &self.default_object_config,
                                &self.model.objects[idx_model_object],
                                num_extruders,
                            )
                        });
                        print_object.config_apply(&cfg);
                        print_object_last = Some(cfg);
                        print_objects_new.push(print_object);
                        new_objects = true;
                        if it_old != old.len() {
                            print_object_status_db.db[old[it_old]].status = PrintObjectStatusKind::Deleted;
                        }
                    } else {
                        // The PrintObject already exists and the copies differ.
                        let po_idx = print_object_status_db.db[old[it_old]].print_object;
                        let Some(mut object) = old_objects[po_idx].take() else {
                            continue;
                        };
                        let status = object.set_instances(new_instances.instances);
                        if status != ApplyStatus::Unchanged {
                            acc.update(status == ApplyStatus::Invalidated);
                        }
                        print_object_last = Some(object.config().clone());
                        print_objects_new.push(object);
                        print_object_status_db.db[old[it_old]].status = PrintObjectStatusKind::Reused;
                    }
                }
            }

            // `m_objects != print_objects_new`: the object list changed unless every
            // old PrintObject was reused, in the same order, and nothing was added.
            let objects_changed = print_objects_new.len() != n_old_print_objects
                || print_object_status_db
                    .db
                    .iter()
                    .any(|s| s.status != PrintObjectStatusKind::Reused)
                || new_objects;
            if objects_changed {
                self.ctl.call_cancel_callback();
                let invalidated = self.state.invalidate_all(&self.ctl);
                acc.update(invalidated);
                // Delete the PrintObjects marked as Unknown or Deleted.
                let mut deleted_objects = false;
                for s in &print_object_status_db.db {
                    if s.status == PrintObjectStatusKind::Unknown
                        || s.status == PrintObjectStatusKind::Deleted
                    {
                        if let Some(mut object) = old_objects[s.print_object].take() {
                            let invalidated = object.invalidate_all_steps(&self.ctl);
                            acc.update(invalidated);
                        }
                        deleted_objects = true;
                    }
                }
                if new_objects || deleted_objects {
                    let invalidated = self.state.invalidate_multiple(
                        &[PrintStep::SkirtBrim, PrintStep::WipeTower, PrintStep::GCodeExport],
                        &self.ctl,
                    );
                    acc.update(invalidated);
                }
                if new_objects {
                    acc.update(false);
                }
                print_regions_reshuffled = true;
            }
            print_object_status_db.clear();
            drop(old_objects);
        }
        self.objects = print_objects_new;

        // BBS: an "enable_prime_tower" change forces a reslice.
        if print_diff.iter().any(|k| k == "enable_prime_tower") {
            for idx in 0..self.objects.len() {
                let invalidated = self.invalidate_object_step(idx, PrintObjectStep::Slice);
                acc.update(invalidated);
            }
        }

        // BBS: check the config again. `extruders()` walks the objects' regions, so
        // the shared regions have to be back on the `Print` for the call; they are
        // taken out again for the region pass below.
        self.shared_regions = shared_regions;
        let new_used_filaments = self.extruders(true).len() as i32;
        let mut shared_regions = std::mem::take(&mut self.shared_regions);
        let new_changed_keys = new_full_config.normalize_fdm_2(self.objects.len() as i32, new_used_filaments);
        if !new_changed_keys.is_empty() {
            acc.update(false);
            // The following call may stop the background processing.
            let invalidated = self.invalidate_state_by_config_options(&new_changed_keys);
            acc.update(invalidated);
            let invalidated = self.invalidate_step(PrintStep::GCodeExport);
            acc.update(invalidated);
            // It is also safe to change m_config now.
            let _ = self.config.apply_only(&new_full_config, &new_changed_keys, true);
            let _ = self
                .default_object_config
                .apply_only(&new_full_config, &new_changed_keys, true);
            let _ = self
                .default_region_config
                .apply_only(&new_full_config, &new_changed_keys, true);
            self.full_print_config = new_full_config;
        }

        // All regions now have distinct settings. Check whether applying the new
        // region config defaults we would get different regions; update the regions
        // or create them from scratch.
        let mut it_print_object = 0usize;
        while it_print_object < self.objects.len() {
            // Find the range of PrintObjects sharing the same associated ModelObject.
            let model_object_id = self.objects[it_print_object].model_object_id();
            let mut it_print_object_end = it_print_object + 1;
            while it_print_object_end < self.objects.len()
                && self.objects[it_print_object_end].model_object_id() == model_object_id
            {
                it_print_object_end += 1;
            }
            let Some(idx_model_object) = self
                .model
                .objects
                .iter()
                .position(|mo| mo.id() == model_object_id)
            else {
                it_print_object = it_print_object_end;
                continue;
            };

            let mut regions_idx = model_object_status_db.get(model_object_id).print_object_regions;
            if regions_idx.is_none() {
                shared_regions.push(PrintObjectRegions::default());
                regions_idx = Some(shared_regions.len() - 1);
                model_object_status_db
                    .get_mut(model_object_id)
                    .print_object_regions = regions_idx;
            }
            let regions_idx = regions_idx.unwrap();

            // `painting_extruders` is always empty; see the module doc.

            let mut regions_status = model_object_status_db
                .get(model_object_id)
                .print_object_regions_status;
            if regions_status == PrintObjectRegionsStatus::Valid {
                let first_trafo = model_object_status_db
                    .get(model_object_id)
                    .print_instances
                    .first()
                    .map(|pi| pi.trafo);
                let trafo_ok = first_trafo.is_some_and(|t| {
                    trafos_differ_in_rotation_by_z_and_mirroring_by_xy_only(
                        &shared_regions[regions_idx].trafo_bboxes,
                        &t,
                    )
                });
                if !trafo_ok {
                    // The trafo for the region & volume bounding boxes is no longer
                    // applicable.
                    for i in it_print_object..it_print_object_end {
                        if self.objects[i].shared_regions_id().is_some() {
                            let invalidated = self.objects[i].invalidate_all_steps(&self.ctl);
                            acc.update(invalidated);
                        }
                    }
                    shared_regions[regions_idx].clear();
                    regions_status = PrintObjectRegionsStatus::Invalid;
                    print_regions_reshuffled = true;
                } else {
                    // The callback upstream invalidates the objects in the range as
                    // the region configs are replaced. It cannot borrow `self`
                    // mutably here, so the calls are collected and replayed.
                    let mut pending: Vec<(Vec<String>, PrintRegionConfig, PrintRegionConfig)> = Vec::new();
                    let ok = {
                        let default_region_config = self.default_region_config.clone();
                        let model_object = &self.model.objects[idx_model_object];
                        let mut callback =
                            |old: &PrintRegionConfig, new: &PrintRegionConfig, diff: &[String]| {
                                pending.push((diff.to_vec(), old.clone(), new.clone()));
                            };
                        verify_update_print_object_regions(
                            model_object,
                            &default_region_config,
                            num_extruders,
                            &mut shared_regions[regions_idx],
                            &mut callback,
                        )
                    };
                    for (diff, old_config, new_config) in pending {
                        for i in it_print_object..it_print_object_end {
                            if self.objects[i].shared_regions_id().is_none() {
                                continue;
                            }
                            let (invalidated, print_steps) = self.objects[i]
                                .invalidate_state_by_config_options(
                                    &old_config,
                                    &new_config,
                                    &diff,
                                    &self.ctl,
                                );
                            acc.update(invalidated);
                            let invalidated = self.state.invalidate_multiple(&print_steps, &self.ctl);
                            acc.update(invalidated);
                        }
                    }
                    if !ok {
                        // Regions were reshuffled.
                        for i in it_print_object..it_print_object_end {
                            if self.objects[i].shared_regions_id().is_some() {
                                let invalidated = self.objects[i].invalidate_all_steps(&self.ctl);
                                acc.update(invalidated);
                            }
                        }
                        // At least reuse the layer ranges and the bounding boxes of
                        // the ModelVolumes.
                        regions_status = PrintObjectRegionsStatus::PartiallyValid;
                        print_regions_reshuffled = true;
                    }
                }
                model_object_status_db
                    .get_mut(model_object_id)
                    .print_object_regions_status = regions_status;
            }

            if regions_status != PrintObjectRegionsStatus::Valid {
                // Layer ranges with their associated configurations. Remove the
                // overlaps between the ranges and create the regions from scratch.
                let trafo = model_object_status_db
                    .get(model_object_id)
                    .print_instances
                    .first()
                    .map(|pi| pi.trafo)
                    .unwrap_or_else(Transform3d::identity);
                let layer_ranges =
                    LayerRanges::new(&self.model.objects[idx_model_object].layer_config_ranges);
                let default_region_config = self.default_region_config.clone();
                let xy_contour_compensation =
                    self.objects[it_print_object].config().xy_contour_compensation() as f32;
                generate_print_object_regions(
                    &mut shared_regions[regions_idx],
                    regions_status == PrintObjectRegionsStatus::PartiallyValid,
                    &self.model.objects[idx_model_object],
                    &layer_ranges,
                    &default_region_config,
                    &trafo,
                    num_extruders,
                    xy_contour_compensation,
                );
            }

            for i in it_print_object..it_print_object_end {
                match self.objects[i].shared_regions_id() {
                    Some(existing) => debug_assert_eq!(existing, regions_idx),
                    None => self.objects[i].set_shared_regions_id(Some(regions_idx)),
                }
            }
            it_print_object = it_print_object_end;
        }

        // Sweep the `PrintObjectRegions` no `PrintObject` refers to any more; this
        // replaces upstream's `m_ref_cnt` / `ref_cnt_dec`.
        {
            let mut used = vec![false; shared_regions.len()];
            for object in &self.objects {
                if let Some(idx) = object.shared_regions_id() {
                    used[idx] = true;
                }
            }
            let mut remap: Vec<Option<usize>> = vec![None; shared_regions.len()];
            let mut kept: Vec<PrintObjectRegions> = Vec::with_capacity(shared_regions.len());
            for (i, regions) in shared_regions.into_iter().enumerate() {
                if used[i] {
                    remap[i] = Some(kept.len());
                    kept.push(regions);
                }
            }
            for object in self.objects.iter_mut() {
                let new_id = object.shared_regions_id().and_then(|idx| remap[idx]);
                object.set_shared_regions_id(new_id);
            }
            self.shared_regions = kept;
        }

        if print_regions_reshuffled {
            // Update Print::m_print_regions from the objects.
            self.print_regions.clear();
            // `region_set` holds `(config_hash, shared_regions index, region index)`
            // of the regions already registered; upstream's `cmp` compares the hash
            // and then the config itself.
            let mut region_set: Vec<(u64, usize, usize)> = Vec::new();
            let mut last_regions: Option<usize> = None;
            let object_regions: Vec<Option<usize>> =
                self.objects.iter().map(|o| o.shared_regions_id()).collect();
            for regions_idx in object_regions.into_iter().flatten() {
                if last_regions == Some(regions_idx) {
                    continue;
                }
                last_regions = Some(regions_idx);
                for i in 0..self.shared_regions[regions_idx].all_regions.len() {
                    let hash = self.shared_regions[regions_idx].all_regions[i].config_hash();
                    let found = region_set
                        .iter()
                        .find(|&&(h, ri, rj)| {
                            h == hash
                                && self.shared_regions[ri].all_regions[rj].config()
                                    == self.shared_regions[regions_idx].all_regions[i].config()
                        })
                        .copied();
                    match found {
                        None => {
                            let print_region_id = self.print_regions.len() as i32;
                            self.shared_regions[regions_idx].all_regions[i]
                                .set_print_region_id(print_region_id);
                            let region = self.shared_regions[regions_idx].all_regions[i].clone();
                            self.print_regions.push(region);
                            region_set.push((hash, regions_idx, i));
                        }
                        Some((_, ri, rj)) => {
                            let id = self.shared_regions[ri].all_regions[rj].print_region_id();
                            self.shared_regions[regions_idx].all_regions[i].set_print_region_id(id);
                        }
                    }
                }
            }
        }

        // Upstream's `m_print_regions` holds *borrowed* `PrintRegion*`s into the
        // per-object `all_regions`, so a config updated in place by
        // `verify_update_print_object_regions` is visible through them. Here they
        // are owned copies, so they are re-synced from their owners by
        // `print_region_id`. When `print_regions_reshuffled` was set the loop above
        // has just written them and this is a no-op.
        for regions in &self.shared_regions {
            for region in &regions.all_regions {
                let id = region.print_region_id();
                if id >= 0 {
                    if let Some(slot) = self.print_regions.get_mut(id as usize) {
                        *slot = region.clone();
                    }
                }
            }
        }

        // Update the SlicingParameters of each object where they are not valid. If
        // they are not valid then it is ensured that PrintObject::m_slicing_params
        // is not in use (posSlice and posSupportMaterial were invalidated).
        let object_extruders = self.object_extruders();
        let shrinkage_compensation = self.shrinkage_compensation();
        let print_config = self.config.clone();
        let object_max_z: Vec<f64> = self
            .objects
            .iter()
            .map(|o| {
                self.model
                    .objects
                    .iter()
                    .find(|mo| mo.id() == o.model_object_id())
                    .map(|mo| mo.max_z())
                    .unwrap_or(0.)
            })
            .collect();
        let mut support_used = self.support_used;
        for (object, &max_z) in self.objects.iter_mut().zip(object_max_z.iter()) {
            object.update_slicing_parameters(&print_config, max_z, &object_extruders, shrinkage_compensation);
            support_used |= object.config().enable_support();
        }
        self.support_used = support_used;

        // BBS: add timestamp logic.
        if acc.0 != ApplyStatus::Unchanged {
            self.modified_count += 1;
        }
        acc.0
    }
}

// ---------------------------------------------------------------------------
// Tests: the filament profile's overrides of the extruder retract options
// ---------------------------------------------------------------------------

#[cfg(test)]
mod filament_override_tests {
    use super::*;
    use crate::gcode::gcode_writer::{GCodeWriter, LiftType};
    use crate::model::Model;
    use crate::print_config::PrintConfig;

    /// The full default config with an explicit, non-default printer retract set,
    /// so "the printer's value" is unambiguous in every assertion below.
    fn printer_config() -> DynamicPrintConfig {
        let mut cfg = DynamicPrintConfig::full_print_config();
        cfg.set_key_value("retraction_length", ConfigOption::floats(vec![0.8]));
        cfg.set_key_value("retraction_speed", ConfigOption::floats(vec![30.]));
        cfg.set_key_value("deretraction_speed", ConfigOption::floats(vec![30.]));
        cfg.set_key_value("z_hop", ConfigOption::floats(vec![0.4]));
        cfg.set_key_value("retract_lift_above", ConfigOption::floats(vec![0.]));
        cfg.set_key_value("retract_lift_below", ConfigOption::floats(vec![0.]));
        // Absolute E, so a single retraction from a fresh extruder emits the
        // retraction length verbatim.
        cfg.set_key_value("use_relative_e_distances", ConfigOption::Bool(false));
        cfg.set_key_value("use_firmware_retraction", ConfigOption::Bool(false));
        cfg
    }

    /// The printer config as `Print::apply` leaves it: this is the object every
    /// retract-reading site in `gcode/` looks at.
    fn applied_config(cfg: DynamicPrintConfig) -> PrintConfig {
        let model = Model::new();
        let mut print = Print::new();
        print.apply(&model, cfg);
        print.config().clone()
    }

    fn writer(pc: &PrintConfig) -> GCodeWriter {
        let mut w = GCodeWriter::new();
        w.apply_print_config(pc);
        w.set_extruders(vec![0]);
        w.init_extruder(0);
        w
    }

    /// The G-code one retraction emits, e.g. `G1 E-2 F1800 ; retract`. The writer
    /// formats doubles the way C++ `ostream` does, so 0.8 prints as `.8`.
    fn retract_gcode(pc: &PrintConfig) -> String {
        writer(pc).retract(false, 0.)
    }

    /// The G-code one Z hop emits, e.g. `G1 Z1 F...`.
    fn lift_gcode(pc: &PrintConfig) -> String {
        writer(pc).lift(LiftType::SpiralLift, true)
    }

    // -- filament_retraction_length ----------------------------------------

    #[test]
    fn filament_retraction_length_overrides_the_printer_value() {
        let mut cfg = printer_config();
        cfg.set_key_value(
            "filament_retraction_length",
            ConfigOption::floats_nullable(vec![2.0]),
        );
        let pc = applied_config(cfg);
        assert_eq!(pc.retraction_length(), &[2.0]);
        let gcode = retract_gcode(&pc);
        assert!(gcode.contains("E-2 "), "{gcode}");
    }

    #[test]
    fn removing_the_filament_retraction_length_falls_back_to_the_printer() {
        // `nil` is the "no override" value the stock filament profiles ship.
        let mut cfg = printer_config();
        cfg.set_key_value(
            "filament_retraction_length",
            ConfigOption::floats_nullable(vec![f64::NAN]),
        );
        let pc = applied_config(cfg);
        assert_eq!(pc.retraction_length(), &[0.8]);
        let gcode = retract_gcode(&pc);
        assert!(gcode.contains("E-.8 "), "{gcode}");
    }

    // -- filament_z_hop ----------------------------------------------------

    #[test]
    fn filament_z_hop_overrides_the_printer_value() {
        let mut cfg = printer_config();
        cfg.set_key_value("filament_z_hop", ConfigOption::floats_nullable(vec![1.0]));
        let pc = applied_config(cfg);
        assert_eq!(pc.z_hop(), &[1.0]);
        let gcode = lift_gcode(&pc);
        assert!(gcode.starts_with("G1 Z1 "), "{gcode}");
    }

    #[test]
    fn removing_the_filament_z_hop_falls_back_to_the_printer() {
        let mut cfg = printer_config();
        cfg.set_key_value("filament_z_hop", ConfigOption::floats_nullable(vec![f64::NAN]));
        let pc = applied_config(cfg);
        assert_eq!(pc.z_hop(), &[0.4]);
        let gcode = lift_gcode(&pc);
        assert!(gcode.starts_with("G1 Z.4 "), "{gcode}");
    }

    // -- filament_retraction_speed -----------------------------------------

    #[test]
    fn filament_retraction_speed_overrides_the_printer_value() {
        let mut cfg = printer_config();
        cfg.set_key_value(
            "filament_retraction_speed",
            ConfigOption::floats_nullable(vec![45.]),
        );
        let pc = applied_config(cfg);
        assert_eq!(pc.retraction_speed(), &[45.]);
        // `Extruder::retract_speed()` floors `speed + 0.5`; the writer emits mm/min.
        let gcode = retract_gcode(&pc);
        assert!(gcode.contains("F2700"), "{gcode}");
    }

    #[test]
    fn removing_the_filament_retraction_speed_falls_back_to_the_printer() {
        let mut cfg = printer_config();
        cfg.set_key_value(
            "filament_retraction_speed",
            ConfigOption::floats_nullable(vec![f64::NAN]),
        );
        let pc = applied_config(cfg);
        assert_eq!(pc.retraction_speed(), &[30.]);
        let gcode = retract_gcode(&pc);
        assert!(gcode.contains("F1800"), "{gcode}");
    }

    // -- `nil` means "no override", not zero -------------------------------

    #[test]
    fn a_nil_entry_means_no_override_rather_than_zero() {
        // Every retract key at once, all `nil`: the printer keeps every value.
        let mut cfg = printer_config();
        for key in crate::print_config::defs::FILAMENT_EXTRUDER_OVERRIDE_KEYS {
            let Some(opt) = cfg.option(key).cloned() else {
                continue;
            };
            let mut nulled = opt;
            for i in 0..nulled.size() {
                nulled.set_at_to_nil(i);
            }
            assert!(nulled.is_nil(), "{key} did not accept a nil value");
            cfg.set_key_value(key, nulled);
        }
        let pc = applied_config(cfg);
        assert_eq!(pc.retraction_length(), &[0.8]);
        assert_eq!(pc.retraction_speed(), &[30.]);
        assert_eq!(pc.z_hop(), &[0.4]);
        assert!(
            retract_gcode(&pc).contains("E-.8 "),
            "a nil override must not zero the retraction"
        );
    }

    #[test]
    fn a_nil_entry_keeps_the_printer_value_next_to_a_set_one() {
        // Two filaments, the first overridden and the second `nil`: per-extruder
        // indexing, not a whole-vector replacement.
        let mut cfg = printer_config();
        cfg.set_key_value("retraction_length", ConfigOption::floats(vec![0.8, 1.2]));
        cfg.set_key_value("filament_map", ConfigOption::ints(vec![1, 2]));
        cfg.set_key_value(
            "filament_retraction_length",
            ConfigOption::floats_nullable(vec![2.0, f64::NAN]),
        );
        let pc = applied_config(cfg);
        assert_eq!(pc.retraction_length(), &[2.0, 1.2]);
    }

    // -- invalidation ------------------------------------------------------

    #[test]
    fn a_changed_filament_override_lands_in_the_print_diff_under_the_printer_key() {
        let base = printer_config();
        let mut print = Print::new();
        print.apply(&Model::new(), base.clone());

        let mut changed = base;
        changed.set_key_value(
            "filament_retraction_length",
            ConfigOption::floats_nullable(vec![2.0]),
        );
        let mut overrides = DynamicPrintConfig::default();
        let diff = print_config_diffs(
            print.config(),
            &changed,
            &mut overrides,
            &filament_maps_of(&changed),
        );
        // The *printer* key is what is reported, because that is the key
        // `invalidate_state_by_config_options` and the G-code writer know about.
        assert!(
            diff.iter().any(|k| k == "retraction_length"),
            "expected `retraction_length` in {diff:?}"
        );
        assert!(!diff.iter().any(|k| k == "filament_retraction_length"));
        assert_eq!(
            overrides.option("retraction_length"),
            Some(&ConfigOption::floats(vec![2.0]))
        );
    }

    #[test]
    fn changing_a_filament_override_invalidates_the_gcode_export_step_only() {
        let base = printer_config();
        let mut print = Print::new();
        print.apply(&Model::new(), base.clone());

        // `retraction_length` is in `steps_gcode`, so upstream invalidates
        // psGCodeExport and nothing else.
        let mut changed = base.clone();
        changed.set_key_value(
            "filament_retraction_length",
            ConfigOption::floats_nullable(vec![2.0]),
        );
        let status = print.apply(&Model::new(), changed.clone());
        assert_ne!(status, ApplyStatus::Unchanged);
        assert_eq!(print.config().retraction_length(), &[2.0]);

        // Re-applying the same config is a no-op: the merged value already sits in
        // `Print::config`, so the key must not diff a second time.
        let mut overrides = DynamicPrintConfig::default();
        let diff = print_config_diffs(
            print.config(),
            &changed,
            &mut overrides,
            &filament_maps_of(&changed),
        );
        assert!(
            !diff.iter().any(|k| k == "retraction_length"),
            "a re-applied override must not diff again: {diff:?}"
        );
    }

    // -- the preserved upstream quirks -------------------------------------

    #[test]
    fn long_retraction_keys_ignore_the_filament_unless_enabled_at_filament_level() {
        let mut cfg = printer_config();
        cfg.set_key_value("long_retractions_when_cut", ConfigOption::bools(vec![0]));
        cfg.set_key_value("retraction_distances_when_cut", ConfigOption::floats(vec![18.]));
        cfg.set_key_value(
            "filament_long_retractions_when_cut",
            ConfigOption::bools_nullable(vec![1]),
        );
        cfg.set_key_value(
            "filament_retraction_distances_when_cut",
            ConfigOption::floats_nullable(vec![12.]),
        );

        // `enable_long_retraction_when_cut` defaults to `Disabled`: both filament
        // values are discarded.
        cfg.set_key_value(
            "enable_long_retraction_when_cut",
            ConfigOption::Int(LongRetractionLevel::Disabled as i32),
        );
        let pc = applied_config(cfg.clone());
        assert_eq!(pc.long_retractions_when_cut(), &[0]);
        assert_eq!(pc.retraction_distances_when_cut(), &[18.]);

        // At `EnableMachine` the filament is still ignored.
        cfg.set_key_value(
            "enable_long_retraction_when_cut",
            ConfigOption::Int(LongRetractionLevel::EnableMachine as i32),
        );
        let pc = applied_config(cfg.clone());
        assert_eq!(pc.long_retractions_when_cut(), &[0]);
        assert_eq!(pc.retraction_distances_when_cut(), &[18.]);

        // Only `EnableFilament` lets them through.
        cfg.set_key_value(
            "enable_long_retraction_when_cut",
            ConfigOption::Int(LongRetractionLevel::EnableFilament as i32),
        );
        let pc = applied_config(cfg);
        assert_eq!(pc.long_retractions_when_cut(), &[1]);
        assert_eq!(pc.retraction_distances_when_cut(), &[12.]);
    }

    #[test]
    fn the_discarded_long_retraction_override_still_resizes_but_the_distance_one_does_not() {
        // QUIRK (upstream, preserved): the ignored `long_retractions_when_cut`
        // override is replaced by an all-`nil` vector of the filament's length, so
        // the printer's vector is padded out to the filament count; the ignored
        // `retraction_distances_when_cut` override is replaced by an *empty*
        // vector (upstream fills the wrong local), so `apply_override` bails out
        // and the printer's vector keeps its own length.
        let mut cfg = printer_config();
        cfg.set_key_value(
            "enable_long_retraction_when_cut",
            ConfigOption::Int(LongRetractionLevel::Disabled as i32),
        );
        cfg.set_key_value("filament_map", ConfigOption::ints(vec![1, 1]));
        cfg.set_key_value("long_retractions_when_cut", ConfigOption::bools(vec![0]));
        cfg.set_key_value("retraction_distances_when_cut", ConfigOption::floats(vec![18.]));
        cfg.set_key_value(
            "filament_long_retractions_when_cut",
            ConfigOption::bools_nullable(vec![1, 1]),
        );
        cfg.set_key_value(
            "filament_retraction_distances_when_cut",
            ConfigOption::floats_nullable(vec![12., 12.]),
        );
        let pc = applied_config(cfg);
        assert_eq!(
            pc.long_retractions_when_cut(),
            &[0, 0],
            "the all-nil replacement pads the printer vector to the filament count"
        );
        assert_eq!(
            pc.retraction_distances_when_cut(),
            &[18.],
            "the empty replacement leaves the printer vector untouched"
        );
    }

    #[test]
    fn a_nil_entry_falls_back_through_filament_map_to_its_physical_extruder() {
        // `filament_map` is 1-based: filament 1 sits on physical extruder 2, so a
        // `nil` entry there restores the printer's *second* value.
        let mut target = ConfigOption::floats(vec![0.8, 1.4]);
        let rhs = ConfigOption::floats_nullable(vec![f64::NAN, f64::NAN]);
        assert!(!config_option_apply_override(&mut target, &rhs, &[1, 2]));
        assert_eq!(target, ConfigOption::floats(vec![0.8, 1.4]));

        // A map entry of 0 (or one past the end) falls through to the first value.
        let mut target = ConfigOption::floats(vec![0.8, 1.4]);
        assert!(!config_option_apply_override(&mut target, &rhs, &[0, 0]));
        assert_eq!(target, ConfigOption::floats(vec![0.8, 0.8]));
    }

    #[test]
    fn an_empty_override_is_a_no_op() {
        let mut target = ConfigOption::floats(vec![0.8]);
        let rhs = ConfigOption::floats_nullable(Vec::new());
        assert!(!config_option_apply_override(&mut target, &rhs, &[]));
        assert_eq!(target, ConfigOption::floats(vec![0.8]));
    }

    /// Every `extruder_retract_key` that has a `filament_` twin, paired with the
    /// printer option it overrides. The key names are assembled at run time in
    /// [`print_config_diffs`], so this table is the only place the sixteen
    /// filament keys are spelled out.
    const FILAMENT_TO_PRINTER_RETRACT_KEYS: &[(&str, &str)] = &[
        ("filament_deretraction_speed", "deretraction_speed"),
        ("filament_long_retractions_when_cut", "long_retractions_when_cut"),
        ("filament_retract_before_wipe", "retract_before_wipe"),
        ("filament_retract_lift_above", "retract_lift_above"),
        ("filament_retract_lift_below", "retract_lift_below"),
        ("filament_retract_lift_enforce", "retract_lift_enforce"),
        ("filament_retract_restart_extra", "retract_restart_extra"),
        (
            "filament_retract_when_changing_layer",
            "retract_when_changing_layer",
        ),
        (
            "filament_retraction_distances_when_cut",
            "retraction_distances_when_cut",
        ),
        ("filament_retraction_length", "retraction_length"),
        ("filament_retraction_minimum_travel", "retraction_minimum_travel"),
        ("filament_retraction_speed", "retraction_speed"),
        ("filament_wipe", "wipe"),
        ("filament_wipe_distance", "wipe_distance"),
        ("filament_z_hop", "z_hop"),
        ("filament_z_hop_types", "z_hop_types"),
    ];

    /// The nullable twin of `opt` holding one value that differs from `opt`'s.
    fn nullable_override_of(opt: &ConfigOption) -> ConfigOption {
        match opt {
            ConfigOption::Floats { values, .. } => ConfigOption::floats_nullable(vec![values[0] + 1.]),
            ConfigOption::Percents { values, .. } => ConfigOption::percents_nullable(vec![values[0] + 1.]),
            ConfigOption::Bools { values, .. } => {
                ConfigOption::bools_nullable(vec![u8::from(values[0] == 0)])
            }
            ConfigOption::Ints { values, .. } => ConfigOption::ints_nullable(vec![values[0] + 1]),
            ConfigOption::Enums { values, keys, .. } => ConfigOption::Enums {
                values: vec![values[0] + 1],
                nullable: true,
                keys: *keys,
            },
            other => panic!("unexpected printer option type {other:?}"),
        }
    }

    /// The first value of a vector option, widened so the four payload types can
    /// be compared with one assertion.
    fn first_value(opt: &ConfigOption) -> f64 {
        match opt {
            ConfigOption::Floats { values, .. } | ConfigOption::Percents { values, .. } => values[0],
            ConfigOption::Ints { values, .. } | ConfigOption::Enums { values, .. } => f64::from(values[0]),
            ConfigOption::Bools { values, .. } => f64::from(values[0]),
            other => panic!("unexpected option type {other:?}"),
        }
    }

    #[test]
    fn every_filament_retract_key_reaches_its_printer_option() {
        for (filament_key, printer_key) in FILAMENT_TO_PRINTER_RETRACT_KEYS {
            let mut cfg = printer_config();
            // The two long-retraction keys are only honoured at this level.
            cfg.set_key_value(
                "enable_long_retraction_when_cut",
                ConfigOption::Int(LongRetractionLevel::EnableFilament as i32),
            );
            let printer_opt = cfg
                .option(printer_key)
                .unwrap_or_else(|| panic!("no printer option `{printer_key}`"))
                .clone();
            let override_opt = nullable_override_of(&printer_opt);
            let expected = first_value(&override_opt);
            cfg.set_key_value(filament_key, override_opt);

            let pc = applied_config(cfg);
            let got = pc
                .option(printer_key)
                .unwrap_or_else(|| panic!("no applied option `{printer_key}`"));
            assert_eq!(
                first_value(got),
                expected,
                "`{filament_key}` did not reach `{printer_key}`"
            );
            assert!(
                !got.nullable(),
                "`{printer_key}` must stay non-nullable after the override"
            );
        }
    }
}

// ---------------------------------------------------------------------------
// Tests: the printer's extruder variants (PrintApply.cpp:1159-1165)
// ---------------------------------------------------------------------------

#[cfg(test)]
mod printer_variant_tests {
    use super::*;
    use crate::gcode::gcode_writer::GCodeWriter;
    use crate::model::Model;

    /// The shape of the Bambu Lab P1S 0.4 nozzle profile: one extruder, two
    /// hotend variants (Standard, High Flow), and every per-variant vector
    /// holding one entry per variant. The High Flow entries are made to differ
    /// here (the vendor profile repeats the Standard values), so the tests can
    /// tell which entry a reader got.
    fn p1s_like_config() -> DynamicPrintConfig {
        let mut cfg = DynamicPrintConfig::full_print_config();
        cfg.set_key_value("nozzle_diameter", ConfigOption::floats(vec![0.4]));
        cfg.set_key_value(
            "extruder_variant_list",
            ConfigOption::Strings(vec!["Direct Drive Standard,Direct Drive High Flow".into()]),
        );
        let variants = ConfigOption::Strings(vec![
            "Direct Drive Standard".into(),
            "Direct Drive High Flow".into(),
        ]);
        cfg.set_key_value("printer_extruder_variant", variants.clone());
        cfg.set_key_value("printer_extruder_id", ConfigOption::ints(vec![1, 1]));
        cfg.set_key_value("print_extruder_variant", variants);
        cfg.set_key_value("print_extruder_id", ConfigOption::ints(vec![1, 1]));
        cfg.set_key_value("retraction_length", ConfigOption::floats(vec![0.8, 1.6]));
        cfg.set_key_value("nozzle_volume", ConfigOption::floats(vec![107., 150.]));
        // Normal, silent for Standard; then normal, silent for High Flow.
        cfg.set_key_value(
            "machine_max_acceleration_z",
            ConfigOption::floats(vec![500., 200., 300., 100.]),
        );
        cfg.set_key_value("use_relative_e_distances", ConfigOption::Bool(false));
        cfg.set_key_value("use_firmware_retraction", ConfigOption::Bool(false));
        cfg
    }

    fn applied(cfg: DynamicPrintConfig) -> Print {
        let mut print = Print::new();
        print.apply(&Model::new(), cfg);
        print
    }

    fn floats<'a>(cfg: &'a DynamicPrintConfig, key: &str) -> &'a [f64] {
        match cfg.option(key) {
            Some(ConfigOption::Floats { values, .. }) => values,
            other => panic!("{key}: {other:?}"),
        }
    }

    #[test]
    fn a_standard_hotend_keeps_only_the_standard_entries() {
        let print = applied(p1s_like_config());
        let full = print.full_print_config();
        assert_eq!(floats(full, "retraction_length"), &[0.8]);
        assert_eq!(floats(full, "nozzle_volume"), &[107.]);
        // Stride 2: the (normal, silent) pair of the Standard variant.
        assert_eq!(floats(full, "machine_max_acceleration_z"), &[500., 200.]);
        assert_eq!(
            full.option("printer_extruder_variant"),
            Some(&ConfigOption::Strings(vec!["Direct Drive Standard".into()]))
        );
        assert_eq!(
            full.option("printer_extruder_id"),
            Some(&ConfigOption::ints(vec![1]))
        );
        assert_eq!(
            full.option("print_extruder_id"),
            Some(&ConfigOption::ints(vec![1]))
        );
        // The config the G-code generator reads is the shrunk one too.
        assert_eq!(print.config().retraction_length(), &[0.8]);
        assert_eq!(print.config().machine_max_acceleration_z(), &[500., 200.]);
    }

    #[test]
    fn a_high_flow_hotend_reads_the_high_flow_entries() {
        let mut cfg = p1s_like_config();
        cfg.set_key_value(
            "nozzle_volume_type",
            ConfigOption::enums([crate::print_config::NozzleVolumeType::HighFlow]),
        );
        let print = applied(cfg);
        assert_eq!(print.config().retraction_length(), &[1.6]);
        // Upstream's order, kept: the stride-2 call runs after the stride-1 call
        // has already shrunk `printer_extruder_variant` to [High Flow], so the
        // variant is found at index 0 and the machine limits take the *first*
        // (Standard) pair.
        assert_eq!(print.config().machine_max_acceleration_z(), &[500., 200.]);
        // The reading site: extruder 0's retraction is the High Flow hotend's.
        // Without the variant resolution it was element 0, the Standard one.
        let mut w = GCodeWriter::new();
        w.apply_print_config(print.config());
        w.set_extruders(vec![0]);
        w.init_extruder(0);
        let gcode = w.retract(false, 0.);
        assert!(gcode.contains("E-1.6 "), "{gcode}");
    }

    #[test]
    fn a_printer_with_one_variant_is_left_alone() {
        let mut cfg = p1s_like_config();
        cfg.set_key_value(
            "extruder_variant_list",
            ConfigOption::Strings(vec!["Direct Drive Standard".into()]),
        );
        let print = applied(cfg);
        assert_eq!(print.config().retraction_length(), &[0.8, 1.6]);
        assert_eq!(
            print.config().machine_max_acceleration_z(),
            &[500., 200., 300., 100.]
        );
    }
}

#[cfg(test)]
mod custom_gcode_tests {
    use super::*;
    use crate::gcode::custom_gcode::{Info, Item, Mode, Type};
    use crate::model::Model;

    fn tool_change(print_z: f64, extruder: i32) -> Item {
        Item::new(print_z, Type::ToolChange, extruder, "", "")
    }

    fn pause(print_z: f64, message: &str) -> Item {
        Item::new(print_z, Type::PausePrint, 1, "", message)
    }

    fn info(gcodes: Vec<Item>) -> Info {
        Info {
            mode: Mode::SingleExtruder,
            gcodes,
        }
    }

    /// A re-apply of the *same* model with the plate's custom G-code changed must
    /// carry it onto the `Print`. Before `PrintApply.cpp:1287-1302` was ported,
    /// `Print::apply`'s `else` arm ignored `plates_custom_gcodes` entirely, so a
    /// project whose per-layer G-code arrived on a second apply was silently
    /// dropped and `gcode::export`'s `assign_custom_gcodes` had nothing to read.
    #[test]
    fn a_reapply_carries_the_plates_custom_gcode_onto_the_print() {
        let mut model = Model::new();
        let cfg = DynamicPrintConfig::full_print_config();
        let mut print = Print::new();
        print.apply(&model, cfg.clone());
        assert!(
            print.model().get_curr_plate_custom_gcodes().gcodes.is_empty(),
            "nothing to carry yet"
        );

        let added = info(vec![pause(2.2, "halfway"), tool_change(6.2, 2)]);
        model.plates_custom_gcodes.insert(0, added.clone());

        // Same `Model`, so the same id: this takes `apply`'s `else` arm, where
        // `self.model = model.clone()` does *not* run.
        let status = print.apply(&model, cfg);
        assert_eq!(print.model().get_curr_plate_custom_gcodes(), added);
        assert_ne!(status, ApplyStatus::Unchanged);
    }

    /// `curr_plate_index` is copied before the lookup, so switching plate picks
    /// up that plate's list and not the old one's.
    #[test]
    fn a_reapply_follows_the_current_plate_index() {
        let mut model = Model::new();
        let plate0 = info(vec![pause(1.0, "plate 0")]);
        let plate1 = info(vec![pause(3.0, "plate 1")]);
        model.plates_custom_gcodes.insert(0, plate0.clone());
        model.plates_custom_gcodes.insert(1, plate1.clone());

        let cfg = DynamicPrintConfig::full_print_config();
        let mut print = Print::new();
        print.apply(&model, cfg.clone());
        assert_eq!(print.model().get_curr_plate_custom_gcodes(), plate0);

        model.curr_plate_index = 1;
        print.apply(&model, cfg);
        assert_eq!(print.model().curr_plate_index, 1);
        assert_eq!(print.model().get_curr_plate_custom_gcodes(), plate1);
    }

    /// Build the print the exporter's way and return it with the config, so the
    /// tests below can take the chain to different depths.
    fn processed_print_with_custom_gcode() -> Print {
        processed_print(true)
    }

    /// The same print with the plate's custom G-code list left empty: the
    /// control for anything that has to appear only because of an event.
    fn processed_print_without_custom_gcode() -> Print {
        processed_print(false)
    }

    fn processed_print(with_events: bool) -> Print {
        use crate::model::LoadStrategy;
        use std::path::PathBuf;

        let fixtures =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures/accuracy_validation");
        let profiles = fixtures.join("profiles");
        let cfg = crate::pipeline::build_config(
            &profiles.join("machine/Bambu_Lab_P1S_0.4_nozzle.json"),
            &profiles.join("process/0.20mm_Standard_BBL_X1C.json"),
            &profiles.join("filament/Generic_PLA.json"),
        )
        .expect("the P1S trio loads");

        let stl = fixtures.join("M1_calibration_cube_20mm.stl");
        let mut model = Model::read_from_file(&stl, None, None, LoadStrategy::add_default_instances())
            .unwrap_or_else(|e| panic!("{}: {e}", stl.display()));
        if model.objects[0].instances.is_empty() {
            model.objects[0].add_instance();
        }
        model.objects[0].ensure_on_bed(false);
        // Two events inside the cube's 20 mm, at layer boundaries of the 0.2 mm
        // profile: a pause and a custom line.
        model.plates_custom_gcodes.insert(
            0,
            info(if with_events {
                vec![
                    pause(2.2, "halfway"),
                    Item::new(6.2, Type::Custom, 1, "", "M117 halfway"),
                ]
            } else {
                vec![]
            }),
        );

        let mut print = Print::new();
        print.apply(&model, cfg);
        print.set_bbl_printer(true);
        let err = print.validate(None);
        assert!(err.is_empty(), "validate: {}", err.string);
        print.process().expect("process");
        print
    }

    /// The link this change closes: `gcode::export` hands
    /// `assign_custom_gcodes` the plate's real `Info`, so the two events land on
    /// the `LayerTools` of the layers they name.
    ///
    /// `export_to_string`'s `ToolOrdering` is local to it, so this rebuilds it
    /// exactly as `export_to_string` does -- including the argument that used to
    /// be `Info::default()` -- and inspects the result. If that argument goes
    /// back to `Info::default()`, every `custom_gcode` below is `None`.
    #[test]
    fn assign_custom_gcodes_receives_the_plates_real_info() {
        use crate::gcode::tool_ordering::ToolOrdering;

        let print = processed_print_with_custom_gcode();
        let info = print.model().get_curr_plate_custom_gcodes();
        assert_eq!(info.gcodes.len(), 2, "the model carries both events");

        let mut to = ToolOrdering::from_print(&print, None, false, None);
        to.sort_and_build_data(&print, None, false);
        to.assign_custom_gcodes(&print, &info);

        let tagged: Vec<(f64, usize)> = to
            .layer_tools()
            .iter()
            .filter_map(|lt| lt.custom_gcode.map(|i| (lt.print_z, i)))
            .collect();
        assert_eq!(tagged.len(), 2, "one LayerTools per event, got {tagged:?}");
        // `assign_custom_gcodes` walks from the last layer down, so the indices
        // are the events' own positions in `info.gcodes`.
        assert_eq!(tagged[0].1, 0);
        assert_eq!(tagged[1].1, 1);
        // Each event lands on the layer whose span contains its `print_z`.
        assert!((tagged[0].0 - 2.2).abs() < 0.2001, "{:?}", tagged);
        assert!((tagged[1].0 - 6.2).abs() < 0.2001, "{:?}", tagged);

        // And with an empty `Info` -- what the call site passed before this
        // change -- nothing is tagged at all.
        let mut empty = ToolOrdering::from_print(&print, None, false, None);
        empty.sort_and_build_data(&print, None, false);
        empty.assign_custom_gcodes(&print, &Info::default());
        assert!(empty.layer_tools().iter().all(|lt| lt.custom_gcode.is_none()));
    }

    /// The exporter half of the chain.
    /// `ProcessLayer::emit_custom_gcode_per_print_z` (GCode.cpp:4036-4120) is
    /// what turns a `LayerTools`' `custom_gcode` index into `M400 U1` for a
    /// pause, the `M600` colour change and the event's own text for `Custom`.
    /// It **is** ported, and this holds it there.
    ///
    /// The `M73 C*` lines that accompany those events are not the exporter's:
    /// they are inserted by the G-code processor's second pass over the finished
    /// file, from the stop times it records at the `; PAUSE_PRINTING` /
    /// `; COLOR_CHANGE` tags this emission writes. See
    /// `the_pause_event_produces_the_processors_m73_stop_lines` below, which
    /// takes the same print one step further.
    ///
    /// The oracle to check against, from `docs/PROJECT_3MF.md`: a project with
    /// `<layer top_z="2.2" type="1" .../>` and
    /// `<layer top_z="6.2" type="4" extra="M117 halfway" .../>` makes
    /// OrcaSlicer 2.3.2 emit `M400 U1`, `M117 halfway` and six `M73 C*` lines --
    /// 8 extra motion lines over the same project without them.
    #[test]
    fn the_plates_custom_gcode_reaches_the_exported_file() {
        use crate::gcode::export::GCodeGenerator;

        let print = processed_print_with_custom_gcode();
        let gcode = GCodeGenerator::new()
            .export_to_string(&print)
            .expect("export_to_string");
        assert!(
            gcode.contains("M117 halfway"),
            "the Custom event's own text must be emitted"
        );
        assert!(
            gcode.lines().any(|l| l.trim() == "M400 U1"),
            "the PausePrint event must emit the pause command"
        );
    }

    /// The other half of the same chain, and the part that was missing: the
    /// `M73 C<minutes>` countdown to the next printer stop.
    ///
    /// Nothing in the exporter writes those. The pause emission writes the
    /// `; PAUSE_PRINTING` tag; replaying the file turns that tag into a
    /// `StopTime` (`gcode_processor/mod.rs`, `store_move_vertex`); and
    /// `run_post_process`'s `process_line_move` then inserts one `M73 C` line
    /// per whole minute of remaining time to that stop, on top of the opening
    /// one the first-line `M73` placeholder produces
    /// (GCodeProcessor.cpp:1031, 1198-1221). Before `run_post_process` was
    /// ported, the processor recorded `line_m73_stop_mask` and `stop_times` and
    /// nothing read either, so a project with a pause in it got no stop
    /// countdown at all.
    ///
    /// What is asserted is the shape, not a line count: how many `M73 C` lines
    /// there are is how many whole minutes separate the pause from the moves
    /// before it, and that moves with the time estimate. The countdown has to be
    /// strictly decreasing, has to run out at the stop, and has to be absent
    /// from the same print without the pause.
    #[test]
    fn the_pause_event_produces_the_processors_m73_stop_lines() {
        use crate::gcode::export::GCodeGenerator;
        use crate::gcode::gcode_processor::GCodeProcessor;

        fn post_processed(print: &Print) -> String {
            let mut gcode = GCodeGenerator::new()
                .export_to_string(print)
                .expect("export_to_string");
            let mut processor = GCodeProcessor::new();
            crate::gcode::export::init_gcode_processor(&gcode, &mut processor);
            processor.is_bbl_printer = print.is_bbl_printer();
            processor.process_buffer(&gcode);
            processor.finalize();
            processor.run_post_process(&mut gcode);
            gcode
        }

        let with_pause = post_processed(&processed_print_with_custom_gcode());

        // `M73 C%s` is the Normal machine's stop mask; `M73 D%s` is Stealth's,
        // which is disabled here.
        let stops: Vec<&str> = with_pause
            .lines()
            .map(str::trim)
            .filter(|l| l.starts_with("M73 C"))
            .collect();
        assert!(
            stops.len() >= 2,
            "a project with a pause must get a stop countdown, got {stops:?}"
        );
        assert!(
            !with_pause.lines().any(|l| l.trim().starts_with("M73 D")),
            "the Stealth machine is disabled, so its stop mask must not be used"
        );

        let values: Vec<f64> = stops
            .iter()
            .map(|l| {
                l.trim_start_matches("M73 C")
                    .split_whitespace()
                    .next()
                    .unwrap()
                    .parse()
                    .unwrap_or_else(|e| panic!("{l:?}: {e}"))
            })
            .collect();
        for pair in values.windows(2) {
            assert!(
                pair[1] < pair[0],
                "the countdown to the stop must decrease: {values:?}"
            );
        }
        assert!(
            *values.last().unwrap() < 1.0,
            "the countdown must run out at the stop: {values:?}"
        );

        // The same print with the events removed: the stop mask is never used,
        // so no `M73 C` line exists at all. The `M73 P` progress lines still do,
        // which is what separates this from "the pass did not run".
        let plain = post_processed(&processed_print_without_custom_gcode());
        assert!(
            !plain.lines().any(|l| l.trim().starts_with("M73 C")),
            "a project with no stop must get no stop countdown"
        );
        assert!(
            plain.lines().any(|l| l.trim().starts_with("M73 P")),
            "the progress lines are still inserted"
        );
    }

    /// `custom_per_printz_gcodes_tool_changes_differ` (PrintApply.cpp:188-217):
    /// everything that is not a tool change is skipped on both sides.
    #[test]
    fn only_tool_changes_count_as_a_difference() {
        let a = [pause(1.0, "a"), tool_change(2.0, 1), pause(3.0, "b")];
        let b = [tool_change(2.0, 1)];
        assert!(
            !custom_per_printz_gcodes_tool_changes_differ(&a, &b),
            "the two pauses must be skipped on the left"
        );
        assert!(!custom_per_printz_gcodes_tool_changes_differ(&b, &a));
        // Nothing but non-tool-changes on either side: equal.
        assert!(!custom_per_printz_gcodes_tool_changes_differ(
            &[pause(1.0, "a")],
            &[pause(9.0, "z"), pause(9.5, "y")]
        ));
    }

    #[test]
    fn a_differing_tool_change_differs() {
        let base = [tool_change(2.0, 1)];
        // Same count, different extruder.
        assert!(custom_per_printz_gcodes_tool_changes_differ(
            &base,
            &[tool_change(2.0, 2)]
        ));
        // Same count, different z.
        assert!(custom_per_printz_gcodes_tool_changes_differ(
            &base,
            &[tool_change(2.5, 1)]
        ));
        // One side has more tool changes than the other, which is the
        // `it_a == va.end() || it_b == vb.end()` arm.
        assert!(custom_per_printz_gcodes_tool_changes_differ(
            &base,
            &[tool_change(2.0, 1), tool_change(4.0, 2)]
        ));
        assert!(custom_per_printz_gcodes_tool_changes_differ(
            &[tool_change(2.0, 1), tool_change(4.0, 2)],
            &base
        ));
        // Identical lists do not differ.
        assert!(!custom_per_printz_gcodes_tool_changes_differ(&base, &base));
        assert!(!custom_per_printz_gcodes_tool_changes_differ(&[], &[]));
    }
}
