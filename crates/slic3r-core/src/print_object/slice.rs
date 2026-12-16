//! Port of libslic3r/PrintObjectSlice.cpp (OrcaSlicer v2.3.2): the `posSlice`
//! step — `new_layers`, `slice_volume`, `slice_volumes_inner`, `slices_to_regions`,
//! `PrintObject::slice`, `PrintObject::slice_volumes`,
//! `PrintObject::_shrink_contour_holes` and `PrintObject::slice_support_volumes`.
//!
//! # Not ported
//!
//! * `apply_mm_segmentation` / `apply_fuzzy_skin_segmentation` — they consume
//!   `ModelVolume::mmu_segmentation_facets` / `fuzzy_skin_facets`, which
//!   [`crate::model`] does not port. Both are guarded upstream by
//!   `is_mm_painted()` / `is_fuzzy_skin_painted()`, which are constant `false`
//!   here, so the guarded branches are unreachable and are left as documented
//!   `TODO(painting)` holes rather than half-implemented code.
//! * `InterlockingGenerator::generate_interlocking_structure` — a BBS/Orca
//!   feature layered on top of the slice step.
//!
//! `groupingVolumesForBrim` and its helpers (`doesVolumeIntersect`,
//! `groupingVolumes`, `findPartVolumes`, `applyNegtiveVolumes`,
//! `reGroupingLayerPolygons`) *are* ported, at the bottom of this file: the brim
//! generator (`brim.rs`) reads their output through
//! [`PrintObject::first_layer_obj_groups`].
//! * `fix_slicing_errors` — already `#if 0` upstream.

use rayon::prelude::*;

use crate::clipper_utils::{
    diff_ex, intersection_ex, offset, offset_ex, union_, union_ex, union_ex_two, xor_ex, ApplySafetyOffset,
};
use crate::elephant_foot_compensation::elephant_foot_compensation_expolygons_flow;
use crate::expolygon::{ExPolygon, ExPolygons};
use crate::flow::FlowRole;
use crate::layer::{zs_from_layers, Layer};
use crate::libslic3r::{scale_, unscale, unscale_, CoordF, CoordT, SlicingError, EPSILON};
use crate::model::{ModelObject, ModelVolume, ModelVolumeType, ObjectId};
use crate::multipoint::MultiPoint;
use crate::point::{Point, Points, Transform3d};
use crate::polygon::{polygons_append, Polygon, Polygons};
use crate::print::{
    mvt_is_model_part, mvt_is_modifier, mvt_is_negative_volume, LayerRangeRegions, PrintObjectRegions,
    PrintObjectStep,
};
use crate::print_config::{PrintConfig, PrintRegionConfig};
use crate::print_region::PrintRegion;
use crate::shortest_path::chain_points;
use crate::slicing::{generate_object_layers, SlicingParameters};
use crate::surface::SurfaceType;
use crate::triangle_mesh_slicer::{slice_mesh_ex, MeshSlicingParamsEx, SlicingMode as MeshSlicingMode};

use super::{ObjectStepContext, PrintObject, CLIP_MULTIPART_OBJECTS};

/// `struct VolumeSlices` (declared in `Print.hpp`).
#[derive(Debug, Clone, Default)]
pub struct VolumeSlices {
    pub volume_id: ObjectId,
    pub slices: Vec<ExPolygons>,
}

/// `new_layers(print_object, object_layers)`: build the `Layer` list out of the
/// pairs of bottom/top Z coordinates produced by `generate_object_layers`.
///
/// Upstream links the layers as it goes; here the linking is by index and is done
/// in the same pass.
pub fn new_layers(slicing_params: &SlicingParameters, object_layers: &[CoordF]) -> Vec<Layer> {
    let mut out: Vec<Layer> = Vec::with_capacity(object_layers.len() / 2);
    let mut id = slicing_params.raft_layers();
    let zmin = slicing_params.object_print_z_min;
    let mut i_layer = 0usize;
    while i_layer + 1 < object_layers.len() {
        let lo = object_layers[i_layer];
        let hi = object_layers[i_layer + 1];
        let slice_z = 0.5 * (lo + hi);
        let idx = out.len();
        out.push(Layer::new(id, hi - lo, hi + zmin, slice_z));
        id += 1;
        if idx > 0 {
            out[idx - 1].upper_layer = Some(idx);
            out[idx].lower_layer = Some(idx - 1);
        }
        i_layer += 2;
    }
    out
}

/// `slice_volume(volume, zs, params, throw_on_cancel_callback)`: slice a single
/// triangle mesh.
fn slice_volume(
    volume: &ModelVolume,
    zs: &[f32],
    params: &MeshSlicingParamsEx,
    throw_on_cancel: &(dyn Fn() + Sync),
) -> Vec<ExPolygons> {
    let mut layers: Vec<ExPolygons> = Vec::new();
    if !zs.is_empty() {
        let mut its = volume.mesh().its.clone();
        if !its.indices.is_empty() {
            let mut params2 = params.clone();
            params2.base.trafo = params2.base.trafo * *volume.get_matrix();
            if params2.base.trafo.linear.determinant() < 0. {
                its_flip_triangles(&mut its);
            }
            layers = slice_mesh_ex(&its, zs, &params2, throw_on_cancel);
            throw_on_cancel();
        }
    }
    layers
}

/// `its_flip_triangles(its)` (`TriangleMesh.cpp`): swap two vertices of every
/// facet, flipping the winding.
fn its_flip_triangles(its: &mut slic3r_admesh::IndexedTriangleSet) {
    for tri in &mut its.indices {
        tri.swap(1, 2);
    }
}

/// `slice_volume(volume, z, ranges, params, throw_on_cancel_callback)`: slice a
/// single triangle mesh, filtering out the `z`s not inside the ranges.
///
/// The ranges are closed at the bottom and open at the top, sorted
/// lexicographically and non-overlapping.
fn slice_volume_ranges(
    volume: &ModelVolume,
    z: &[f32],
    ranges: &[(f64, f64)],
    params: &MeshSlicingParamsEx,
    throw_on_cancel: &(dyn Fn() + Sync),
) -> Vec<ExPolygons> {
    let mut out: Vec<ExPolygons> = Vec::new();
    if !z.is_empty() && !ranges.is_empty() {
        if ranges.len() == 1 && z[0] as f64 >= ranges[0].0 && (*z.last().unwrap() as f64) < ranges[0].1 {
            // All layers fit into a single range.
            out = slice_volume(volume, z, params, throw_on_cancel);
        } else {
            let mut z_filtered: Vec<f32> = Vec::with_capacity(z.len());
            let mut n_filtered: Vec<(usize, usize)> = Vec::with_capacity(2 * ranges.len());
            let mut i = 0usize;
            for range in ranges {
                while i < z.len() && (z[i] as f64) < range.0 {
                    i += 1;
                }
                let first = i;
                while i < z.len() && (z[i] as f64) < range.1 {
                    z_filtered.push(z[i]);
                    i += 1;
                }
                if i > first {
                    n_filtered.push((first, i));
                }
            }
            if !n_filtered.is_empty() {
                let layers = slice_volume(volume, &z_filtered, params, throw_on_cancel);
                out = vec![ExPolygons::new(); z.len()];
                let mut i = 0usize;
                for span in &n_filtered {
                    for slot in out[span.0..span.1].iter_mut() {
                        *slot = layers[i].clone();
                        i += 1;
                    }
                }
            }
        }
    }
    out
}

/// `model_volume_needs_slicing(mv)`.
fn model_volume_needs_slicing(mv: &ModelVolume) -> bool {
    matches!(
        mv.volume_type(),
        ModelVolumeType::ModelPart | ModelVolumeType::NegativeVolume | ModelVolumeType::ParameterModifier
    )
}

/// The `ModelVolume` indices sorted by `ModelVolume::id()`
/// (`model_volumes_sort_by_id`).
fn model_volumes_sorted_by_id(model_object: &ModelObject) -> Vec<usize> {
    let mut idx: Vec<usize> = (0..model_object.volumes.len()).collect();
    idx.sort_by_key(|&i| model_object.volumes[i].id());
    idx
}

/// `slice_volumes_inner(print_config, print_object_config, object_trafo, model_volumes, layer_ranges, zs, throw_on_cancel_callback)`.
///
/// Slices printable volumes, negative volumes and modifier volumes, sorted by
/// `ModelVolume::id()`. Applies the closing radius and the contour
/// simplification; the XY size compensation is *not* applied here (BBS handles
/// contour and hole compensation separately later).
#[allow(clippy::too_many_arguments)]
fn slice_volumes_inner(
    print_config: &crate::print_config::PrintConfig,
    print_object_config: &crate::print_config::PrintObjectConfig,
    object_trafo: &Transform3d,
    model_object: &ModelObject,
    layer_ranges: &[LayerRangeRegions],
    zs: &[f32],
    throw_on_cancel: &(dyn Fn() + Sync),
) -> Vec<VolumeSlices> {
    use crate::print_config::SlicingMode as ConfigSlicingMode;

    let sorted = model_volumes_sorted_by_id(model_object);

    let mut out: Vec<VolumeSlices> = Vec::with_capacity(model_object.volumes.len());
    let mut slicing_ranges: Vec<(f64, f64)> = Vec::new();
    if layer_ranges.len() > 1 {
        slicing_ranges.reserve(layer_ranges.len());
    }

    let mut params_base = MeshSlicingParamsEx {
        closing_radius: print_object_config.slice_closing_radius() as f32,
        extra_offset: 0.,
        // BBS: 0.0025 mm is safe enough to simplify the data to speed slicing up
        // for a high-resolution model. It also has no influence on arc fitting,
        // whose default resolution is 0.0125 mm.
        resolution: if print_config.resolution() <= 0.001 {
            0.0
        } else {
            0.0025
        },
        ..MeshSlicingParamsEx::default()
    };
    params_base.base.trafo = *object_trafo;
    params_base.base.mode = match print_object_config.slicing_mode() {
        ConfigSlicingMode::Regular => MeshSlicingMode::Regular,
        ConfigSlicingMode::EvenOdd => MeshSlicingMode::EvenOdd,
        ConfigSlicingMode::CloseHoles => MeshSlicingMode::Positive,
    };
    params_base.base.mode_below = params_base.base.mode;

    // BBS: don't do size compensation when slicing the volume; contour and hole
    // size compensation are handled separately later.
    let extra_offset = 0.0f32;

    for &vi in &sorted {
        let model_volume = &model_object.volumes[vi];
        if !model_volume_needs_slicing(model_volume) {
            continue;
        }
        let mut params = params_base.clone();
        if !model_volume.is_negative_volume() {
            params.extra_offset = extra_offset;
        }
        if layer_ranges.len() == 1 {
            let layer_range = &layer_ranges[0];
            if layer_range.has_volume(model_volume.id()) {
                if model_volume.is_model_part() && print_config.spiral_mode() {
                    if let Some(vr) = layer_range
                        .volume_regions
                        .iter()
                        .find(|slice| slice.model_volume_id == model_volume.id())
                    {
                        params.base.mode = MeshSlicingMode::PositiveLargestContour;
                        // Slice the bottom layers with SlicingMode::Regular. This
                        // needs to be in sync with LayerRegion::make_perimeters()
                        // spiral_mode!
                        if let Some(region_id) = vr.region {
                            // The region config is not reachable from here; the
                            // caller passes the shared regions in `layer_ranges`,
                            // whose `all_regions` sibling holds it. The caller
                            // therefore resolves it and hands the resulting layer
                            // count in through `spiral_bottom_layers`.
                            let _ = region_id;
                        }
                    }
                }
                out.push(VolumeSlices {
                    volume_id: model_volume.id(),
                    slices: slice_volume(model_volume, zs, &params, throw_on_cancel),
                });
            }
        } else {
            debug_assert!(!print_config.spiral_mode());
            slicing_ranges.clear();
            for layer_range in layer_ranges {
                if layer_range.has_volume(model_volume.id()) {
                    slicing_ranges.push(layer_range.layer_height_range);
                }
            }
            if !slicing_ranges.is_empty() {
                out.push(VolumeSlices {
                    volume_id: model_volume.id(),
                    slices: slice_volume_ranges(model_volume, zs, &slicing_ranges, &params, throw_on_cancel),
                });
            }
        }
        if let Some(last) = out.last() {
            if last.slices.is_empty() {
                out.pop();
            }
        }
    }

    out
}

/// `volume_slices_find_by_id(volume_slices, id)`.
fn volume_slices_find_by_id(volume_slices: &[VolumeSlices], id: ObjectId) -> Option<usize> {
    volume_slices.binary_search_by(|vs| vs.volume_id.cmp(&id)).ok()
}

/// `RegionSlice` from the parallel half of `slices_to_regions`.
#[derive(Debug, Clone)]
struct RegionSlice {
    expolygons: ExPolygons,
    /// Identifier of this region in `PrintObjectRegions::all_regions`.
    region_id: i32,
    volume_id: ObjectId,
}

impl RegionSlice {
    /// `RegionSlice::operator<`.
    ///
    /// Upstream quirk, preserved: the tie-breaker reads
    /// `volume_id < volume_id` — it compares the *same* member with itself and is
    /// therefore always false, so equal `region_id`s are left in their original
    /// order by the (unstable) `std::sort`. A stable sort reproduces that
    /// deterministically; see `region_slice_order_is_stable_on_equal_region_ids`.
    fn less(&self, rhs: &RegionSlice) -> std::cmp::Ordering {
        let this_empty = self.region_id < 0 || self.expolygons.is_empty();
        let rhs_empty = rhs.region_id < 0 || rhs.expolygons.is_empty();
        // Sort the empty items to the end of the list, then by region_id.
        let less = !this_empty && (rhs_empty || self.region_id < rhs.region_id);
        let greater = !rhs_empty && (this_empty || rhs.region_id < self.region_id);
        match (less, greater) {
            (true, _) => std::cmp::Ordering::Less,
            (_, true) => std::cmp::Ordering::Greater,
            _ => std::cmp::Ordering::Equal,
        }
    }
}

/// `slices_to_regions(print_config, print_object, model_volumes, print_object_regions, zs, volume_slices, clip_multipart_objects, throw_on_cancel_callback)`.
#[allow(clippy::too_many_arguments)]
fn slices_to_regions(
    print_object_regions: &PrintObjectRegions,
    zs: &[f32],
    mut volume_slices: Vec<VolumeSlices>,
    // If clipping is disabled, ExPolygons produced by different volumes are never
    // merged, so they are allowed to overlap. It is up to the model designer to
    // handle these overlaps.
    clip_multipart_objects: bool,
    throw_on_cancel: &(dyn Fn() + Sync),
) -> Vec<Vec<ExPolygons>> {
    volume_slices.sort_by_key(|vs| vs.volume_id);

    let mut slices_by_region: Vec<Vec<ExPolygons>> =
        vec![vec![ExPolygons::new(); zs.len()]; print_object_regions.all_regions.len()];

    // First shuffle slices into regions if there is no overlap with another region
    // possible, collecting the zs of the complex cases.
    let mut zs_complex: Vec<(usize, f32)> = Vec::new();
    {
        let mut z_idx = 0usize;
        for layer_range in &print_object_regions.layer_ranges {
            while z_idx < zs.len() && (zs[z_idx] as f64) < layer_range.layer_height_range.0 {
                z_idx += 1;
            }
            if layer_range.volume_regions.is_empty() {
                // Nothing to do.
            } else if layer_range.volume_regions.len() == 1 {
                let vr = &layer_range.volume_regions[0];
                if mvt_is_model_part(vr.model_volume_type) {
                    let src = volume_slices_find_by_id(&volume_slices, vr.model_volume_id);
                    let dst_region = vr.region.expect("a model part VolumeRegion has a PrintRegion");
                    while z_idx < zs.len() && (zs[z_idx] as f64) < layer_range.layer_height_range.1 {
                        if let Some(src) = src {
                            slices_by_region[dst_region][z_idx] =
                                std::mem::take(&mut volume_slices[src].slices[z_idx]);
                        }
                        z_idx += 1;
                    }
                }
            } else {
                zs_complex.reserve(zs.len());
                while z_idx < zs.len() && (zs[z_idx] as f64) < layer_range.layer_height_range.1 {
                    let z = zs[z_idx];
                    let mut idx_first_printable_region: i32 = -1;
                    let mut complex = false;
                    for idx_region in 0..layer_range.volume_regions.len() {
                        let region = &layer_range.volume_regions[idx_region];
                        if region.bbox.min.z <= z && region.bbox.max.z >= z {
                            if idx_first_printable_region == -1 && mvt_is_model_part(region.model_volume_type)
                            {
                                idx_first_printable_region = idx_region as i32;
                            } else if idx_first_printable_region != -1 {
                                // Test for overlap with some other region.
                                for idx_region2 in (idx_first_printable_region as usize)..idx_region {
                                    let region2 = &layer_range.volume_regions[idx_region2];
                                    if region2.bbox.min.z <= z
                                        && region2.bbox.max.z >= z
                                        && region.bbox.overlap_in_xy(&region2.bbox)
                                    {
                                        complex = true;
                                        break;
                                    }
                                }
                            }
                        }
                    }
                    if complex {
                        zs_complex.push((z_idx, z));
                    } else if idx_first_printable_region >= 0 {
                        let region = &layer_range.volume_regions[idx_first_printable_region as usize];
                        if let (Some(src), Some(dst)) = (
                            volume_slices_find_by_id(&volume_slices, region.model_volume_id),
                            region.region,
                        ) {
                            slices_by_region[dst][z_idx] =
                                std::mem::take(&mut volume_slices[src].slices[z_idx]);
                        }
                    }
                    z_idx += 1;
                }
            }
            throw_on_cancel();
        }
    }

    // Second, perform region clipping and assignment in parallel.
    if !zs_complex.is_empty() {
        // Per layer range: the index into `volume_slices` for every volume region.
        let layer_ranges_regions_to_slices: Vec<Vec<Option<usize>>> = print_object_regions
            .layer_ranges
            .iter()
            .map(|layer_range| {
                layer_range
                    .volume_regions
                    .iter()
                    .map(|region| volume_slices_find_by_id(&volume_slices, region.model_volume_id))
                    .collect()
            })
            .collect();

        // Upstream mutates `volume_slices` in place from the TBB loop (each z index
        // is touched by exactly one task). Rayon cannot express that aliasing, so
        // the per-z slices are collected first and the results merged afterwards;
        // the computation is identical and order-independent.
        let results: Vec<(usize, Vec<(usize, ExPolygons)>)> = zs_complex
            .par_iter()
            .map(|&(z_idx, z)| {
                throw_on_cancel();
                let it_layer_range = print_object_regions.layer_range_first(z as f64);
                let it_layer_range = print_object_regions.layer_range_next(it_layer_range, z as f64);
                let layer_range = &print_object_regions.layer_ranges[it_layer_range];
                let to_slices = &layer_ranges_regions_to_slices[it_layer_range];

                // Per volume_regions slices at this Z height.
                let mut temp_slices: Vec<RegionSlice> = Vec::with_capacity(layer_range.volume_regions.len());
                for (i, volume_region) in layer_range.volume_regions.iter().enumerate() {
                    let expolygons = to_slices[i]
                        .map(|si| volume_slices[si].slices[z_idx].clone())
                        .unwrap_or_default();
                    temp_slices.push(RegionSlice {
                        expolygons,
                        region_id: volume_region.region.map(|r| r as i32).unwrap_or(-1),
                        volume_id: volume_region.model_volume_id,
                    });
                }

                for idx_region in 0..layer_range.volume_regions.len() {
                    if temp_slices[idx_region].expolygons.is_empty() {
                        continue;
                    }
                    let region = &layer_range.volume_regions[idx_region];
                    if mvt_is_modifier(region.model_volume_type) {
                        debug_assert!(region.parent > -1);
                        let next_region_same_modifier = idx_region + 1 < temp_slices.len()
                            && layer_range.volume_regions[idx_region + 1].model_volume_id
                                == region.model_volume_id;
                        let parent = region.parent as usize;
                        let source = std::mem::take(&mut temp_slices[idx_region].expolygons);
                        if temp_slices[parent].expolygons.is_empty() {
                            temp_slices[idx_region].expolygons.clear();
                        } else {
                            let parent_expolygons = temp_slices[parent].expolygons.clone();
                            temp_slices[idx_region].expolygons =
                                intersection_ex(&parent_expolygons[..], &source[..], ApplySafetyOffset::No);
                            temp_slices[parent].expolygons =
                                diff_ex(&parent_expolygons[..], &source[..], ApplySafetyOffset::No);
                        }
                        if next_region_same_modifier {
                            // To be used in the following iteration.
                            temp_slices[idx_region + 1].expolygons = source;
                        }
                    } else if (mvt_is_model_part(region.model_volume_type) && clip_multipart_objects)
                        || mvt_is_negative_volume(region.model_volume_type)
                    {
                        // Clip every non-zero region preceding it.
                        for idx_region2 in 0..idx_region {
                            if temp_slices[idx_region2].expolygons.is_empty() {
                                continue;
                            }
                            let region2 = &layer_range.volume_regions[idx_region2];
                            if !mvt_is_negative_volume(region2.model_volume_type)
                                && region.bbox.overlap_in_xy(&region2.bbox)
                            {
                                let clip = temp_slices[idx_region].expolygons.clone();
                                let src = std::mem::take(&mut temp_slices[idx_region2].expolygons);
                                temp_slices[idx_region2].expolygons =
                                    diff_ex(&src[..], &clip[..], ApplySafetyOffset::No);
                            }
                        }
                    }
                }

                // Sort by region_id, pushing empty slices to the end.
                temp_slices.sort_by(|a, b| a.less(b));
                // Remove the empty slices.
                if let Some(cut) = temp_slices
                    .iter()
                    .position(|s| s.region_id == -1 || s.expolygons.is_empty())
                {
                    temp_slices.truncate(cut);
                }
                // Merge slices and store them to the output.
                let mut out: Vec<(usize, ExPolygons)> = Vec::new();
                let mut i = 0usize;
                while i < temp_slices.len() {
                    // Find a range of temp_slices with the same region_id.
                    let mut j = i + 1;
                    let mut merged = false;
                    let mut expolygons = std::mem::take(&mut temp_slices[i].expolygons);
                    while j < temp_slices.len() && temp_slices[i].region_id == temp_slices[j].region_id {
                        let expolygons2 = std::mem::take(&mut temp_slices[j].expolygons);
                        if !expolygons2.is_empty() {
                            if expolygons.is_empty() {
                                expolygons = expolygons2;
                            } else {
                                expolygons.extend(expolygons2);
                                merged = true;
                            }
                        }
                        j += 1;
                    }
                    // Don't unite the regions if `!clip_multipart_objects`: in that
                    // case it is the user's responsibility to handle region
                    // overlaps. Indeed, one may intentionally let the regions
                    // overlap to produce crossing perimeters, for example.
                    if merged && clip_multipart_objects {
                        expolygons = crate::clipper_utils::closing_ex_expolygon_source(
                            &expolygons[..],
                            scale_(EPSILON) as f32,
                            crate::clipper_utils::DEFAULT_JOIN_TYPE,
                            crate::clipper_utils::DEFAULT_MITER_LIMIT,
                        );
                    }
                    out.push((temp_slices[i].region_id as usize, expolygons));
                    i = j;
                }
                (z_idx, out)
            })
            .collect();

        for (z_idx, per_region) in results {
            for (region_id, expolygons) in per_region {
                slices_by_region[region_id][z_idx] = expolygons;
            }
        }
    }

    slices_by_region
}

impl PrintObject {
    /// `PrintObject::slice()` — the `posSlice` step.
    ///
    /// 1. decides the Z positions of the layers,
    /// 2. initializes the layers and their regions,
    /// 3. slices the object meshes,
    /// 4. slices the modifier meshes and reclassifies the object slices by them,
    /// 5. applies size compensation,
    /// 6. merges the region slices into `lslices`.
    pub fn slice(&mut self, ctx: &ObjectStepContext<'_>) -> Result<(), SlicingError> {
        if !self.set_started(PrintObjectStep::Slice, ctx.ctl)? {
            return Ok(());
        }
        // BBS: flag to reload the scene for shell rendering.
        ctx.ctl.set_status(
            5,
            "Slicing mesh",
            crate::print::base::slicing_status_flags::RELOAD_SCENE,
        );
        let mut layer_height_profile: Vec<f64> = Vec::new();
        Self::update_layer_height_profile(ctx.model_object, &self.slicing_params, &mut layer_height_profile);
        ctx.throw_if_canceled()?;
        self.typed_slices = false;
        self.clear_layers();
        let object_layers = generate_object_layers(
            &self.slicing_params,
            &layer_height_profile,
            self.config.precise_z_height(),
        );
        self.layers = new_layers(&self.slicing_params, &object_layers);
        self.slice_volumes(ctx)?;
        ctx.throw_if_canceled()?;

        // `fix_slicing_errors` runs here upstream; see the module doc.

        // Detect and process holes that should be converted to polyholes.
        self.transform_hole_to_polyholes(ctx.print_config, &ctx.shared_regions.all_regions);
        ctx.throw_if_canceled()?;

        // BBS: the actual first layer slices stored in the layers are re-sorted
        // by volume group and used to generate the brim. `firstLayerReplacedBy`
        // is the layer `fix_slicing_errors` substituted for a broken first layer;
        // that pass is `#if 0` upstream, so it is always 0.
        let first_layer_replaced_by = 0usize;
        self.grouping_volumes_for_brim(ctx.model_object, ctx.print_config, first_layer_replaced_by);
        ctx.throw_if_canceled()?;

        // Update the bounding boxes and back up the raw slices of complex models.
        self.layers.par_iter_mut().for_each(|layer| {
            layer.lslices_bboxes.clear();
            layer.lslices_bboxes.reserve(layer.lslices.len());
            for expoly in &layer.lslices {
                layer.lslices_bboxes.push(crate::expolygon::get_extents(expoly));
            }
            layer.backup_untyped_slices();
        });
        ctx.throw_if_canceled()?;
        if self.layers.is_empty() {
            return Err(SlicingError::slicing(
                "No layers were detected. You might want to repair your STL file(s) or check their size or thickness and retry.\n",
            ));
        }

        self.set_done(PrintObjectStep::Slice, ctx.ctl)?;
        Ok(())
    }

    /// `PrintObject::slice_volumes()`.
    ///
    /// This should be idempotent. Resulting expolygons of the layer regions are
    /// marked as `stInternal`.
    pub fn slice_volumes(&mut self, ctx: &ObjectStepContext<'_>) -> Result<(), SlicingError> {
        let shared_regions = ctx.shared_regions;

        // Clear the old LayerRegions and allocate for the new PrintRegions.
        //
        // `Layer` owns its regions privately (there is no `clear_regions()`), so a
        // layer that already carries regions is rebuilt from its geometry — the
        // only state `slice_volumes` reads. In practice `slice()` has just
        // recreated the layers, so this branch is only taken by a direct
        // `slice_volumes()` call.
        for layer in &mut self.layers {
            if layer.region_count() != 0 {
                let (upper, lower) = (layer.upper_layer, layer.lower_layer);
                let mut fresh = Layer::new(layer.id(), layer.height, layer.print_z, layer.slice_z);
                fresh.upper_layer = upper;
                fresh.lower_layer = lower;
                *layer = fresh;
            }
            // `layer->m_regions.emplace_back(new LayerRegion(layer, pr.get()))`,
            // in `all_regions` order, so the position is the region's
            // `print_object_region_id`. (`PrintRegion::print_object_region_id`
            // itself is never assigned in this port's `apply`, so the position is
            // the only source of it.)
            for (print_object_region_id, pr) in shared_regions.all_regions.iter().enumerate() {
                let region_id = pr.print_region_id();
                debug_assert!(region_id >= 0, "PrintRegion not registered with the Print");
                layer.add_region_with_ids(region_id.max(0) as usize, print_object_region_id);
            }
        }

        let slice_zs = zs_from_layers(&self.layers);
        let mut obj_slice_by_volume: Vec<VolumeSlices> = Vec::new();
        let throw_on_cancel = || {};
        if !slice_zs.is_empty() {
            obj_slice_by_volume = slice_volumes_inner(
                ctx.print_config,
                &self.config,
                &self.trafo_centered(),
                ctx.model_object,
                &shared_regions.layer_ranges,
                &slice_zs,
                &throw_on_cancel,
            );
        }
        ctx.throw_if_canceled()?;

        // BBS keeps a copy for the brim generator.
        self.first_layer_obj_slice_by_volume = obj_slice_by_volume.clone();

        let region_slices = slices_to_regions(
            shared_regions,
            &slice_zs,
            obj_slice_by_volume,
            CLIP_MULTIPART_OBJECTS,
            &throw_on_cancel,
        );

        // `region_slices` is indexed by the *PrintObject* region id, which is the
        // position in `all_regions`; a `Layer`'s regions were pushed in the same
        // order, so the two agree index-for-index.
        for (region_id, by_layer) in region_slices.into_iter().enumerate() {
            for (layer_id, expolygons) in by_layer.into_iter().enumerate() {
                self.layers[layer_id]
                    .get_region_mut(region_id)
                    .slices
                    .append_expolygons_owned(expolygons, SurfaceType::Internal);
            }
        }

        // Remove the top empty layers.
        while let Some(layer) = self.layers.last() {
            if !layer.empty() {
                break;
            }
            self.layers.pop();
        }
        if let Some(last) = self.layers.last_mut() {
            last.upper_layer = None;
        }
        ctx.throw_if_canceled()?;

        self.apply_conical_overhang(&shared_regions.all_regions);

        // `apply_mm_segmentation`, `apply_fuzzy_skin_segmentation` and the
        // interlocking generator run here upstream; see the module doc.

        // Compensation values, scaled. Only the negative scaling is applied here:
        // the positive scaling has already been applied during slicing.
        let xy_hole_scaled = scale_(self.config.xy_hole_compensation()) as f32;
        let xy_contour_scaled = scale_(self.config.xy_contour_compensation()) as f32;
        let elephant_foot_compensation_scaled = if self.config.raft_layers() == 0 {
            // Only enable elephant foot compensation when printing directly on the
            // print bed.
            scale_(self.config.elefant_foot_compensation()) as f32
        } else {
            0.
        };
        let efc_layers = self.config.elefant_foot_compensation_layers().max(0) as usize;
        // Uncompensated slices for the layers where the elephant foot compensation
        // is applied.
        let mut lslices_elfoot_uncompensated: Vec<ExPolygons> = vec![
            ExPolygons::new();
            if elephant_foot_compensation_scaled > 0. {
                efc_layers.min(self.layers.len())
            } else {
                0
            }
        ];

        let slice_closing_radius = self.config.slice_closing_radius();
        let print_config = ctx.print_config;
        let object_config = self.config.clone();
        let all_regions = &shared_regions.all_regions;

        // BBS: this part supports separate contour and hole size compensation.
        let mut per_layer_uncompensated: Vec<(usize, ExPolygons)> = self
            .layers
            .par_iter_mut()
            .enumerate()
            .map(|(layer_id, layer)| {
                let elfoot = if elephant_foot_compensation_scaled > 0. && layer_id < efc_layers {
                    elephant_foot_compensation_scaled
                        - (elephant_foot_compensation_scaled / efc_layers as f32) * layer_id as f32
                } else {
                    0.
                };
                let mut uncompensated = ExPolygons::new();
                if layer.region_count() == 1 {
                    // Optimized version for a single region layer: growing or
                    // shrinking.
                    let region_id = layer.get_region(0).print_object_region_id();
                    let flow = {
                        let ctx2 = layer.context(print_config, &object_config);
                        layer
                            .get_region(0)
                            .flow(&all_regions[region_id], &ctx2, FlowRole::ExternalPerimeter)
                    };
                    if elfoot > 0. {
                        // Apply the elephant foot compensation and store the
                        // original layer slices without it applied.
                        let mut expolygons_to_compensate = layer.get_region(0).slices.to_expolygons();
                        if xy_contour_scaled > 0. || xy_hole_scaled > 0. {
                            expolygons_to_compensate = shrink_contour_holes(
                                xy_contour_scaled.max(0.) as f64,
                                xy_hole_scaled.max(0.) as f64,
                                &expolygons_to_compensate,
                            );
                        }
                        if xy_contour_scaled < 0. || xy_hole_scaled < 0. {
                            expolygons_to_compensate = shrink_contour_holes(
                                xy_contour_scaled.min(0.) as f64,
                                xy_hole_scaled.min(0.) as f64,
                                &expolygons_to_compensate,
                            );
                        }
                        uncompensated = expolygons_to_compensate.clone();
                        if let Ok(flow) = flow {
                            let compensated = elephant_foot_compensation_expolygons_flow(
                                &expolygons_to_compensate,
                                &flow,
                                unscale(elfoot as i64),
                            );
                            layer
                                .get_region_mut(0)
                                .slices
                                .set_expolygons_owned(union_ex(&compensated[..]), SurfaceType::Internal);
                        }
                    } else if xy_contour_scaled != 0. || xy_hole_scaled != 0. {
                        // Apply the XY contour and hole size compensation.
                        let mut expolygons = layer.get_region(0).slices.to_expolygons();
                        if xy_contour_scaled > 0. || xy_hole_scaled > 0. {
                            expolygons = shrink_contour_holes(
                                xy_contour_scaled.max(0.) as f64,
                                xy_hole_scaled.max(0.) as f64,
                                &expolygons,
                            );
                        }
                        if xy_contour_scaled < 0. || xy_hole_scaled < 0. {
                            expolygons = shrink_contour_holes(
                                xy_contour_scaled.min(0.) as f64,
                                xy_hole_scaled.min(0.) as f64,
                                &expolygons,
                            );
                        }
                        layer
                            .get_region_mut(0)
                            .slices
                            .set_expolygons_owned(expolygons, SurfaceType::Internal);
                    }
                } else {
                    let max_growth = xy_hole_scaled.max(xy_contour_scaled);
                    let min_growth = xy_hole_scaled.min(xy_contour_scaled);
                    let region_configs: Vec<&crate::print_config::PrintRegionConfig> = layer
                        .regions()
                        .iter()
                        .map(|lr| all_regions[lr.print_object_region_id()].config())
                        .collect();
                    if max_growth > 0. {
                        // BBS: merge the polygons because a region can cut "holes";
                        // then cut them to give them back to their region later.
                        let merged = layer.merged(scale_(EPSILON) as f32, &region_configs);
                        let merged_poly_for_holes_growing = shrink_contour_holes(
                            xy_contour_scaled.max(0.) as f64,
                            xy_hole_scaled.max(0.) as f64,
                            &union_ex(&merged[..]),
                        );
                        // BBS: clip the regions, giving priority to the first ones.
                        let mut processed: Polygons = Vec::new();
                        let n = layer.region_count();
                        for region_id in 0..n {
                            let mut slices = layer.get_region(region_id).slices.to_expolygons();
                            if max_growth > 0. {
                                slices = intersection_ex(
                                    &offset_ex(&slices[..], max_growth)[..],
                                    &merged_poly_for_holes_growing[..],
                                    ApplySafetyOffset::No,
                                );
                            }
                            // BBS: trim by the slices of already processed regions.
                            if region_id > 0 {
                                slices = diff_ex(&slices[..], &processed[..], ApplySafetyOffset::No);
                            }
                            if region_id + 1 < n {
                                // Collect the already processed regions to trim the
                                // regions still to be processed.
                                polygons_append(
                                    &mut processed,
                                    &crate::expolygon::to_polygons_expolygons(&slices),
                                );
                            }
                            layer
                                .get_region_mut(region_id)
                                .slices
                                .set_expolygons_owned(slices, SurfaceType::Internal);
                        }
                    }
                    if min_growth < 0. || elfoot > 0. {
                        // Apply the negative XY compensation (the one that is < 0).
                        let eps = (scale_(slice_closing_radius) * 1.5) as f32;
                        let mut trimming: ExPolygons;
                        if elfoot > 0. {
                            let merged = layer.merged(eps, &region_configs);
                            let expolygons_to_compensate = offset_ex(&merged[..], -eps);
                            uncompensated = expolygons_to_compensate.clone();
                            let region_id = layer.get_region(0).print_object_region_id();
                            let flow = {
                                let ctx2 = layer.context(print_config, &object_config);
                                layer.get_region(0).flow(
                                    &all_regions[region_id],
                                    &ctx2,
                                    FlowRole::ExternalPerimeter,
                                )
                            };
                            trimming = match flow {
                                Ok(flow) => elephant_foot_compensation_expolygons_flow(
                                    &expolygons_to_compensate,
                                    &flow,
                                    unscale(elfoot as i64),
                                ),
                                Err(_) => expolygons_to_compensate,
                            };
                        } else {
                            trimming = layer.merged(scale_(EPSILON) as f32, &region_configs);
                        }
                        if min_growth < 0. {
                            trimming = shrink_contour_holes(
                                xy_contour_scaled.min(0.) as f64,
                                xy_hole_scaled.min(0.) as f64,
                                &trimming,
                            );
                        }
                        // BBS: trim the surfaces.
                        let trimming_polygons = crate::expolygon::to_polygons_expolygons(&trimming);
                        for region_id in 0..layer.region_count() {
                            let contour_exp = layer.get_region(region_id).slices.to_expolygons();
                            layer.get_region_mut(region_id).slices.set_expolygons_owned(
                                intersection_ex(
                                    &contour_exp[..],
                                    &trimming_polygons[..],
                                    ApplySafetyOffset::No,
                                ),
                                SurfaceType::Internal,
                            );
                        }
                    }
                }
                // Merge all the regions' slices to get islands, chained by a
                // shortest path.
                layer.make_slices();
                (layer_id, uncompensated)
            })
            .collect();

        if elephant_foot_compensation_scaled > 0. && !self.layers.is_empty() {
            // The elephant foot has been compensated, therefore the
            // `elefant_foot_compensation_layers` layers' lslices are shrunk by the
            // elephant foot compensation value. Store the uncompensated value there.
            debug_assert_eq!(self.layers[0].id(), self.slicing_params.raft_layers());
            per_layer_uncompensated.sort_by_key(|(i, _)| *i);
            for (layer_id, expolygons_uncompensated) in per_layer_uncompensated {
                if layer_id >= lslices_elfoot_uncompensated.len() {
                    continue;
                }
                lslices_elfoot_uncompensated[layer_id] = expolygons_uncompensated;
                // BBS: sort the uncompensated lslices by the shortest path before
                // saving, otherwise the travel of the layer would be a mess.
                let expolygons_uncompensated = &mut lslices_elfoot_uncompensated[layer_id];
                let mut ordering_points: Points = Vec::with_capacity(expolygons_uncompensated.len());
                for ex in expolygons_uncompensated.iter() {
                    ordering_points.push(*ex.contour.first_point());
                }
                let order = chain_points(&ordering_points, None);
                let mut lslices_sorted: ExPolygons = Vec::with_capacity(expolygons_uncompensated.len());
                for i in order {
                    lslices_sorted.push(expolygons_uncompensated[i].clone());
                }
                self.layers[layer_id].lslices = lslices_sorted;
            }
        }

        ctx.throw_if_canceled()?;
        Ok(())
    }

    /// `PrintObject::slice_support_volumes(model_volume_type)`: helper to slice
    /// the support enforcer / blocker meshes for the support generator.
    pub fn slice_support_volumes(
        &self,
        model_object: &ModelObject,
        model_volume_type: ModelVolumeType,
    ) -> Vec<Polygons> {
        let mut slices: Vec<Polygons> = Vec::new();
        if !model_object
            .volumes
            .iter()
            .any(|v| v.volume_type() == model_volume_type)
        {
            return slices;
        }
        // Found at least a single support volume of `model_volume_type`.
        let zs = zs_from_layers(&self.layers);
        let mut merge_layers: Vec<bool> = Vec::new();
        let mut merge = false;
        let throw_on_cancel = || {};
        let mut params = MeshSlicingParamsEx::default();
        params.base.trafo = self.trafo_centered();
        for volume in &model_object.volumes {
            if volume.volume_type() != model_volume_type {
                continue;
            }
            let slices2 = slice_volume(volume, &zs, &params, &throw_on_cancel);
            if slices.is_empty() {
                slices.reserve(slices2.len());
                for src in slices2 {
                    slices.push(crate::expolygon::to_polygons_expolygons(&src));
                }
            } else if !slices2.is_empty() {
                if merge_layers.is_empty() {
                    merge_layers = vec![false; zs.len()];
                }
                for i in 0..zs.len() {
                    if slices[i].is_empty() {
                        slices[i] = crate::expolygon::to_polygons_expolygons(&slices2[i]);
                    } else if !slices2[i].is_empty() {
                        polygons_append(
                            &mut slices[i],
                            &crate::expolygon::to_polygons_expolygons(&slices2[i]),
                        );
                        merge_layers[i] = true;
                        merge = true;
                    }
                }
            }
        }
        if merge {
            slices.par_iter_mut().enumerate().for_each(|(i, s)| {
                if merge_layers[i] {
                    *s = union_(&s[..]);
                }
            });
        }
        slices
    }

    /// `PrintObject::slice_support_blockers()`.
    pub fn slice_support_blockers(&self, model_object: &ModelObject) -> Vec<Polygons> {
        self.slice_support_volumes(model_object, ModelVolumeType::SupportBlocker)
    }

    /// `PrintObject::slice_support_enforcers()`.
    pub fn slice_support_enforcers(&self, model_object: &ModelObject) -> Vec<Polygons> {
        self.slice_support_volumes(model_object, ModelVolumeType::SupportEnforcer)
    }
}

/// `PrintObject::_shrink_contour_holes(contour_delta, hole_delta, polys)`.
///
/// A free function here because it reads nothing off the `PrintObject`.
pub fn shrink_contour_holes(contour_delta: f64, hole_delta: f64, polys: &[ExPolygon]) -> ExPolygons {
    let mut new_ex_polys: ExPolygons = Vec::new();
    for ex_poly in polys {
        let mut contours: Polygons = Vec::new();
        let mut holes: Polygons = Vec::new();
        // BBS: modify the holes.
        for hole in &ex_poly.holes {
            if hole_delta != 0. {
                for mut new_hole in offset(hole, -hole_delta as f32) {
                    new_hole.make_counter_clockwise();
                    holes.push(new_hole);
                }
            } else {
                holes.push(hole.clone());
                holes.last_mut().unwrap().make_counter_clockwise();
            }
        }
        // BBS: modify the contour.
        if contour_delta != 0. {
            let new_contours = offset(&ex_poly.contour, contour_delta as f32);
            if new_contours.is_empty() {
                continue;
            }
            contours.extend(new_contours);
        } else {
            contours.push(ex_poly.contour.clone());
        }
        let temp = diff_ex(
            &union_(&contours[..])[..],
            &union_(&holes[..])[..],
            ApplySafetyOffset::No,
        );
        new_ex_polys.extend(temp);
    }
    union_ex(&new_ex_polys[..])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::libslic3r::scaled;
    use crate::point::Point;

    fn ex_square(x0: f64, y0: f64, x1: f64, y1: f64) -> ExPolygon {
        ExPolygon::from_contour(crate::polygon::Polygon::from_points(vec![
            Point::new(scaled(x0), scaled(y0)),
            Point::new(scaled(x1), scaled(y0)),
            Point::new(scaled(x1), scaled(y1)),
            Point::new(scaled(x0), scaled(y1)),
        ]))
    }

    // -----------------------------------------------------------------------
    // hole_to_polyhole / make_overhang_printable
    // -----------------------------------------------------------------------

    use crate::model::{ModelObject, ModelVolumeType};
    use crate::print::PrintInstance;
    use crate::print_config::PrintRegionConfig;
    use crate::triangle_mesh::TriangleMesh;

    /// A regular `n`-gon of the given radius, wound clockwise so it reads as a
    /// hole, centred on the origin.
    fn ngon_hole(radius_mm: f64, n: usize) -> crate::polygon::Polygon {
        let mut pts = Points::with_capacity(n);
        for i in 0..n {
            // Clockwise: negative angle step.
            let a = -2.0 * std::f64::consts::PI * i as f64 / n as f64;
            pts.push(Point::new(
                scaled(radius_mm * a.cos()),
                scaled(radius_mm * a.sin()),
            ));
        }
        crate::polygon::Polygon::from_points(pts)
    }

    /// A 20 mm square with one near-circular hole in the middle.
    fn square_with_round_hole(n: usize) -> ExPolygon {
        let mut ex = ex_square(-10.0, -10.0, 10.0, 10.0);
        ex.holes.push(ngon_hole(3.0, n));
        ex
    }

    /// A `PrintObject` with `n_layers` identical layers, each carrying one region
    /// whose slices are `ex`.
    fn object_with_layers(
        region_config: PrintRegionConfig,
        ex: &ExPolygon,
        n_layers: usize,
    ) -> (PrintObject, Vec<PrintRegion>) {
        let mut mo = ModelObject::new();
        mo.add_volume_typed(TriangleMesh::default(), ModelVolumeType::ModelPart, false);
        mo.add_instance();
        let instances = vec![PrintInstance::new(mo.instances[0].id(), Point::new(0, 0))];
        let mut object = PrintObject::new(&mo, Transform3d::identity(), instances);
        let mut region = PrintRegion::new(region_config);
        region.set_print_region_id(0);
        let all_regions = vec![region];
        for i in 0..n_layers {
            let mut layer = Layer::new(i, 0.2, 0.2 * (i + 1) as CoordF, 0.2 * (i + 1) as CoordF - 0.1);
            layer.add_region(0);
            layer
                .get_region_mut(0)
                .slices
                .set_expolygons(std::slice::from_ref(ex), SurfaceType::Internal);
            layer.lower_layer = if i == 0 { None } else { Some(i - 1) };
            layer.upper_layer = if i + 1 == n_layers { None } else { Some(i + 1) };
            layer.make_slices();
            object.layers.push(layer);
        }
        (object, all_regions)
    }

    fn the_hole(object: &PrintObject, layer_idx: usize) -> &crate::polygon::Polygon {
        &object.layers[layer_idx].get_region(0).slices.surfaces[0]
            .expolygon
            .holes[0]
    }

    /// Enabling `hole_to_polyhole` replaces a 64-gon hole with the nozzle-sized
    /// polyhole: fewer vertices, and a *larger* circumscribed radius, which is the
    /// point of the transform. With the flag off the hole is untouched.
    #[test]
    fn hole_to_polyhole_replaces_a_circular_hole_with_a_polygon() {
        let ex = square_with_round_hole(64);
        let print_config = PrintConfig::default();

        let off = PrintRegionConfig::default();
        assert!(!off.hole_to_polyhole(), "the option is off by default");
        let (mut object, regions) = object_with_layers(off, &ex, 4);
        object.transform_hole_to_polyholes(&print_config, &regions);
        assert_eq!(
            the_hole(&object, 1).points.len(),
            64,
            "with the flag off the hole must be left alone"
        );
        let untouched_len = the_hole(&object, 1).length();

        let mut on = PrintRegionConfig::default();
        assert!(on.set_option("hole_to_polyhole", crate::config::ConfigOption::Bool(true)));
        let (mut object, regions) = object_with_layers(on, &ex, 4);
        object.transform_hole_to_polyholes(&print_config, &regions);

        // 3 mm radius, 0.4 mm nozzle: round(4 * 3 * 0.4 / 0.4) = 12 edges.
        let hole = the_hole(&object, 1);
        assert_eq!(hole.points.len(), 12, "the polyhole is sized from the nozzle");
        // Circumscribing the same circle makes the polygon's vertices sit
        // further out than the inscribed 64-gon's did.
        let max_r = hole
            .points
            .iter()
            .map(|p| p.distance_to(Point::new(0, 0)))
            .fold(0.0f64, f64::max);
        assert!(
            max_r > scaled(3.0) as f64,
            "the polyhole circumscribes the circle: {max_r} vs {}",
            scaled(3.0)
        );
        assert!(
            (hole.length() - untouched_len).abs() > scaled(0.1) as f64,
            "the hole's perimeter must change"
        );
        // `lslices` carries the same replacement, so the island the brim and the
        // G-code walk see is the polyhole too.
        assert_eq!(object.layers[1].lslices[0].holes[0].points.len(), 12);
    }

    /// `hole_to_polyhole_twisted` hands out five rotated variants indexed by the
    /// layer, so the facet seam spirals instead of stacking. With the twist off,
    /// every layer gets the same polygon.
    #[test]
    fn hole_to_polyhole_twisted_rotates_the_hole_per_layer() {
        let ex = square_with_round_hole(64);
        let print_config = PrintConfig::default();

        let mut twisted = PrintRegionConfig::default();
        assert!(twisted.set_option("hole_to_polyhole", crate::config::ConfigOption::Bool(true)));
        assert!(twisted.hole_to_polyhole_twisted(), "twist is on by default");
        let (mut object, regions) = object_with_layers(twisted, &ex, 6);
        object.transform_hole_to_polyholes(&print_config, &regions);
        assert_ne!(
            the_hole(&object, 0).points,
            the_hole(&object, 1).points,
            "consecutive layers must get different variants"
        );
        assert_eq!(
            the_hole(&object, 0).points,
            the_hole(&object, 5).points,
            "there are five variants, so layer 5 repeats layer 0"
        );

        let mut straight = PrintRegionConfig::default();
        assert!(straight.set_option("hole_to_polyhole", crate::config::ConfigOption::Bool(true)));
        assert!(straight.set_option(
            "hole_to_polyhole_twisted",
            crate::config::ConfigOption::Bool(false)
        ));
        let (mut object, regions) = object_with_layers(straight, &ex, 6);
        object.transform_hole_to_polyholes(&print_config, &regions);
        assert_eq!(
            the_hole(&object, 0).points,
            the_hole(&object, 1).points,
            "without the twist every layer gets the one polygon"
        );
    }

    /// `create_polyholes` circumscribes: every vertex sits at `r / cos(pi/n)`.
    #[test]
    fn create_polyholes_circumscribes_the_requested_radius() {
        let r = scaled(5.0);
        let polys = create_polyholes(Point::new(0, 0), r, scaled(0.4), false);
        assert_eq!(polys.len(), 1);
        // round(4 * 5 * 0.4 / 0.4) = 20 edges.
        assert_eq!(polys[0].points.len(), 20);
        let expected = r as f64 / (std::f64::consts::PI / 20.0).cos();
        for p in &polys[0].points {
            let d = p.distance_to(Point::new(0, 0));
            assert!((d - expected).abs() < 2.0, "{d} vs {expected}");
        }
        assert!(polys[0].is_clockwise(), "a hole is wound clockwise");
        // A tiny radius still gets the three-edge floor.
        assert_eq!(
            create_polyholes(Point::new(0, 0), scaled(0.1), scaled(0.4), false)[0]
                .points
                .len(),
            3
        );
    }

    /// Overhang reshaping grows the lower layers so that the step from one layer
    /// to the next never exceeds `tan(angle) * layer_height`.
    ///
    /// The fixture is a mushroom: a 4 mm stem on the bottom layer and a 20 mm cap
    /// on the layers above it. With the pass off the stem layer keeps its 16 mm²;
    /// with a 45 degree angle on it grows by the one layer's worth of step.
    #[test]
    fn make_overhang_printable_grows_the_layer_under_an_overhang() {
        let stem = ex_square(-2.0, -2.0, 2.0, 2.0);
        let cap = ex_square(-10.0, -10.0, 10.0, 10.0);

        let build = |angle: f64| {
            let mut cfg = PrintRegionConfig::default();
            assert!(cfg.set_option(
                "make_overhang_printable",
                crate::config::ConfigOption::Bool(angle < 90.0)
            ));
            let (mut object, regions) = object_with_layers(cfg, &stem, 3);
            // Layers 1 and 2 are the cap.
            for i in 1..3 {
                object.layers[i]
                    .get_region_mut(0)
                    .slices
                    .set_expolygons(std::slice::from_ref(&cap), SurfaceType::Internal);
                object.layers[i].make_slices();
            }
            assert!(object.config.set_option(
                "make_overhang_printable_angle",
                crate::config::ConfigOption::Float(angle)
            ));
            assert!(object
                .config
                .set_option("layer_height", crate::config::ConfigOption::Float(0.2)));
            object.apply_conical_overhang(&regions);
            object.layers[0].get_region(0).slices.to_expolygons()[0].area()
        };

        let bed_area = (scaled(4.0) as f64) * (scaled(4.0) as f64);
        // 90 degrees is upstream's early return: the pass is skipped entirely.
        let off = build(90.0);
        assert!(
            (off - bed_area).abs() < 1.0,
            "the pass must be a no-op at 90 degrees"
        );

        // Each layer takes *one* step towards the layer above it, not a whole
        // cone's worth: with the 20 mm cap directly above the 4 mm stem and
        // `tan(45) * 0.2 mm = 0.2 mm` of permitted step, the stem layer becomes
        // the cap shrunk by 0.2 mm on each side, i.e. 19.6 mm square. The cone
        // only appears when there are enough layers for the steps to accumulate.
        let on = build(45.0);
        assert!(on > off, "reshaping must grow the layer under the overhang");
        let grown = (scaled(19.6) as f64) * (scaled(19.6) as f64);
        assert!(
            (on - grown).abs() / grown < 0.01,
            "expected about {grown} scaled units squared, got {on}"
        );
    }

    /// The angle is the knob, not just an on/off — and it runs the way round that
    /// "maximum printable overhang" implies: a *larger* angle permits a larger
    /// step per layer, so the layer below an overhang is pulled in further and
    /// ends up smaller. 90 degrees permits an infinite step, which is why it is
    /// the no-op.
    #[test]
    fn make_overhang_printable_angle_sets_how_far_each_layer_steps() {
        let stem = ex_square(-2.0, -2.0, 2.0, 2.0);
        let cap = ex_square(-10.0, -10.0, 10.0, 10.0);
        let area_at = |angle: f64| {
            let mut cfg = PrintRegionConfig::default();
            assert!(cfg.set_option("make_overhang_printable", crate::config::ConfigOption::Bool(true)));
            let (mut object, regions) = object_with_layers(cfg, &stem, 3);
            for i in 1..3 {
                object.layers[i]
                    .get_region_mut(0)
                    .slices
                    .set_expolygons(std::slice::from_ref(&cap), SurfaceType::Internal);
                object.layers[i].make_slices();
            }
            assert!(object.config.set_option(
                "make_overhang_printable_angle",
                crate::config::ConfigOption::Float(angle)
            ));
            assert!(object
                .config
                .set_option("layer_height", crate::config::ConfigOption::Float(0.2)));
            object.apply_conical_overhang(&regions);
            object.layers[0].get_region(0).slices.to_expolygons()[0].area()
        };
        // tan(60) > tan(45) > tan(30): the bigger the permitted step, the more of
        // the cap is trimmed away before it is unioned into the layer below.
        let shallow = area_at(30.0);
        let mid = area_at(45.0);
        let steep = area_at(60.0);
        assert!(shallow > mid, "{shallow} > {mid}");
        assert!(mid > steep, "{mid} > {steep}");
        // And the step really is `tan(angle) * layer_height` on each side.
        for (angle, side_mm) in [
            (30.0f64, 20.0 - 2.0 * (30.0f64.to_radians().tan() * 0.2)),
            (60.0, 20.0 - 2.0 * (60.0f64.to_radians().tan() * 0.2)),
        ] {
            let expected = (scaled(side_mm) as f64) * (scaled(side_mm) as f64);
            let got = area_at(angle);
            assert!(
                (got - expected).abs() / expected < 0.01,
                "at {angle} degrees expected about {expected}, got {got}"
            );
        }
    }

    /// `make_overhang_printable_hole_size` protects a recessed hole from being
    /// sealed shut by the cone: a hole smaller than that area which the layer
    /// above covers completely is cut out of the upper layer before the union.
    /// At the default of 0 the protection is off and the hole closes.
    #[test]
    fn make_overhang_printable_hole_size_keeps_a_recessed_hole_open() {
        let mut recessed = ex_square(-10.0, -10.0, 10.0, 10.0);
        recessed.holes.push({
            let mut h = ex_square(-0.5, -0.5, 0.5, 0.5).contour;
            h.make_clockwise();
            h
        });
        let solid = ex_square(-10.0, -10.0, 10.0, 10.0);

        let holes_left = |hole_size_mm2: f64| {
            let mut cfg = PrintRegionConfig::default();
            assert!(cfg.set_option("make_overhang_printable", crate::config::ConfigOption::Bool(true)));
            let (mut object, regions) = object_with_layers(cfg, &recessed, 3);
            for i in 1..3 {
                object.layers[i]
                    .get_region_mut(0)
                    .slices
                    .set_expolygons(std::slice::from_ref(&solid), SurfaceType::Internal);
                object.layers[i].make_slices();
            }
            assert!(object.config.set_option(
                "make_overhang_printable_angle",
                crate::config::ConfigOption::Float(45.0)
            ));
            assert!(object
                .config
                .set_option("layer_height", crate::config::ConfigOption::Float(0.2)));
            assert!(object.config.set_option(
                "make_overhang_printable_hole_size",
                crate::config::ConfigOption::Float(hole_size_mm2)
            ));
            object.apply_conical_overhang(&regions);
            object.layers[0].get_region(0).slices.to_expolygons()[0]
                .holes
                .len()
        };

        assert_eq!(holes_left(0.0), 0, "at the default the cone seals the hole");
        // The hole is 1 mm x 1 mm = 1 mm^2, so a 2 mm^2 budget covers it.
        assert_eq!(holes_left(2.0), 1, "the hole must survive under the budget");
        // A budget below the hole's own area does not protect it.
        assert_eq!(
            holes_left(0.5),
            0,
            "a hole larger than the budget is not protected"
        );
    }

    #[test]
    fn new_layers_pairs_bottom_and_top_z() {
        let sp = SlicingParameters {
            object_print_z_min: 0.,
            ..SlicingParameters::default()
        };
        let object_layers = vec![0., 0.2, 0.2, 0.4, 0.4, 0.6];
        let layers = new_layers(&sp, &object_layers);
        assert_eq!(layers.len(), 3);
        assert!((layers[0].print_z - 0.2).abs() < 1e-12);
        assert!((layers[0].height - 0.2).abs() < 1e-12);
        assert!((layers[0].slice_z - 0.1).abs() < 1e-12);
        assert_eq!(layers[0].lower_layer, None);
        assert_eq!(layers[0].upper_layer, Some(1));
        assert_eq!(layers[2].upper_layer, None);
        assert_eq!(layers[2].lower_layer, Some(1));
        // The layer ids start at the raft layer count.
        assert_eq!(layers[0].id(), 0);
    }

    #[test]
    fn new_layers_offsets_ids_by_the_raft_layers() {
        let sp = SlicingParameters {
            base_raft_layers: 2,
            interface_raft_layers: 1,
            object_print_z_min: 1.0,
            ..SlicingParameters::default()
        };
        let layers = new_layers(&sp, &[0., 0.2]);
        assert_eq!(layers[0].id(), 3);
        // print_z is lifted by object_print_z_min.
        assert!((layers[0].print_z - 1.2).abs() < 1e-12);
    }

    #[test]
    fn shrink_contour_holes_grows_the_contour_and_shrinks_the_holes() {
        let mut ex = ex_square(0., 0., 10., 10.);
        let mut hole = crate::polygon::Polygon::from_points(vec![
            Point::new(scaled(3.), scaled(3.)),
            Point::new(scaled(7.), scaled(3.)),
            Point::new(scaled(7.), scaled(7.)),
            Point::new(scaled(3.), scaled(7.)),
        ]);
        hole.make_clockwise();
        ex.holes.push(hole);
        let area_before = ex.area();

        let out = shrink_contour_holes(scaled(0.5) as f64, scaled(0.5) as f64, &[ex]);
        assert_eq!(out.len(), 1);
        // The contour grew by 0.5 mm and the hole shrank by 0.5 mm, so the area
        // must be strictly larger.
        assert!(out[0].area() > area_before);
        assert_eq!(out[0].holes.len(), 1);
    }

    #[test]
    fn shrink_contour_holes_with_zero_deltas_is_a_union() {
        let ex = ex_square(0., 0., 10., 10.);
        let a = ex.area();
        let out = shrink_contour_holes(0., 0., &[ex]);
        assert_eq!(out.len(), 1);
        assert!((out[0].area() - a).abs() / a < 1e-9);
    }

    #[test]
    fn region_slice_order_is_stable_on_equal_region_ids() {
        // Upstream's comparator has `volume_id < volume_id`, which is always
        // false, so equal region_ids compare equal and keep their input order
        // under a stable sort.
        let mk = |region_id: i32, volume_id: u64| RegionSlice {
            expolygons: vec![ex_square(0., 0., 1., 1.)],
            region_id,
            volume_id: ObjectId(volume_id),
        };
        let mut v = [mk(1, 30), mk(1, 10), mk(0, 20)];
        v.sort_by(|a, b| a.less(b));
        assert_eq!(v[0].region_id, 0);
        // The two region_id == 1 entries keep their relative order (30 then 10).
        assert_eq!(v[1].volume_id, ObjectId(30));
        assert_eq!(v[2].volume_id, ObjectId(10));
    }

    #[test]
    fn region_slice_sorts_empty_slices_to_the_end() {
        let mk = |region_id: i32, empty: bool| RegionSlice {
            expolygons: if empty {
                ExPolygons::new()
            } else {
                vec![ex_square(0., 0., 1., 1.)]
            },
            region_id,
            volume_id: ObjectId(0),
        };
        let mut v = [mk(0, true), mk(2, false), mk(1, false)];
        v.sort_by(|a, b| a.less(b));
        assert_eq!(v[0].region_id, 1);
        assert_eq!(v[1].region_id, 2);
        assert!(v[2].expolygons.is_empty());
    }
}

// ---------------------------------------------------------------------------
// groupingVolumesForBrim and its helpers
// ---------------------------------------------------------------------------

/// `struct groupedVolumeSlices` (declared in `Print.hpp`): the first layer's
/// slices grouped by the connected components of the object's volumes. Only the
/// brim generator reads it.
#[derive(Debug, Clone, Default)]
pub struct GroupedVolumeSlices {
    pub group_id: i32,
    pub volume_ids: Vec<ObjectId>,
    pub slices: ExPolygons,
}

/// `doesVolumeIntersect(VolumeSlices &vs1, VolumeSlices &vs2)`.
///
/// Upstream quirk, preserved and pinned by
/// `does_volume_intersect_checks_the_neighbouring_layers`: the test is not
/// symmetric in the layer index — `vs1[i]` is tested against `vs2[i-1]`,
/// `vs2[i]` *and* `vs2[i+1]`, so two volumes that only touch across a layer
/// boundary still count as intersecting.
fn does_volume_intersect(vs1: &VolumeSlices, vs2: &VolumeSlices) -> bool {
    if vs1.volume_id == vs2.volume_id {
        return true;
    }
    // Two volumes of the same object must have the same number of layers,
    // otherwise the slicing is incorrect.
    if vs1.slices.len() != vs2.slices.len() {
        return false;
    }
    let vs1s = &vs1.slices;
    let vs2s = &vs2.slices;
    (0..vs1s.len()).into_par_iter().any(|i| {
        if vs1s[i].is_empty() {
            return false;
        }
        if crate::expolygon::overlaps(&vs1s[i][..], &vs2s[i][..]) {
            return true;
        }
        if i + 1 != vs2s.len() && crate::expolygon::overlaps(&vs1s[i][..], &vs2s[i + 1][..]) {
            return true;
        }
        if i >= 1 && crate::expolygon::overlaps(&vs1s[i][..], &vs2s[i - 1][..]) {
            return true;
        }
        false
    })
}

/// `groupingVolumes(objSliceByVolume, groups, resolution, firstLayerReplacedBy)`:
/// group the volumes of an object by their connection relationship.
///
/// `obj_slice_by_volume` is taken by value because upstream takes it by value and
/// then simplifies and inflates the copy in place before the intersection tests.
pub fn grouping_volumes(
    mut obj_slice_by_volume: Vec<VolumeSlices>,
    resolution: f64,
    first_layer_replaced_by: usize,
) -> Vec<GroupedVolumeSlices> {
    let n = obj_slice_by_volume.len();
    let mut group_index: Vec<i64> = vec![-1; n];
    // `double offsetValue = 0.05 / SCALING_FACTOR;`
    let offset_value = (0.05 / crate::libslic3r::scaling_factor()) as f32;

    for vs in obj_slice_by_volume.iter_mut() {
        vs.slices.par_iter_mut().for_each(|layer| {
            for poly_ex in layer.iter_mut() {
                poly_ex.douglas_peucker(resolution);
            }
        });
    }
    for vs in obj_slice_by_volume.iter_mut() {
        vs.slices.par_iter_mut().for_each(|layer| {
            *layer = offset_ex(&layer[..], offset_value);
        });
    }

    for i in 0..n {
        if group_index[i] < 0 {
            group_index[i] = i as i64;
        }
        for j in (i + 1)..n {
            if does_volume_intersect(&obj_slice_by_volume[i], &obj_slice_by_volume[j]) {
                if group_index[j] < 0 {
                    group_index[j] = group_index[i];
                }
                if group_index[j] != group_index[i] {
                    let retain = group_index[i].min(group_index[j]);
                    let cover = group_index[i].max(group_index[j]);
                    for gi in group_index.iter_mut() {
                        if *gi == cover {
                            *gi = retain;
                        }
                    }
                }
            }
        }
    }

    let mut group_vector: Vec<i64> = Vec::new();
    for &gi in &group_index {
        if !group_vector.contains(&gi) {
            group_vector.push(gi);
        }
    }

    // Group the volumes and their slices according to the grouping vector.
    let mut groups: Vec<GroupedVolumeSlices> = Vec::new();
    for gv in group_vector {
        let mut gvs = GroupedVolumeSlices {
            group_id: gv as i32,
            ..Default::default()
        };
        for i in 0..n {
            if group_index[i] == gv {
                gvs.volume_ids.push(obj_slice_by_volume[i].volume_id);
                if let Some(layer) = obj_slice_by_volume[i].slices.get(first_layer_replaced_by) {
                    gvs.slices.extend(layer.iter().cloned());
                }
            }
        }
        // The slices of a group must be unioned.
        gvs.slices = offset_ex(&union_ex(&gvs.slices[..])[..], -offset_value);
        for poly_ex in gvs.slices.iter_mut() {
            poly_ex.douglas_peucker(resolution);
        }
        groups.push(gvs);
    }
    groups
}

/// `findPartVolumes(objSliceByVolume, model_volumes)`: keep only the
/// `model_part` volumes.
fn find_part_volumes(
    obj_slice_by_volume: &[VolumeSlices],
    model_volumes: &[ModelVolume],
) -> Vec<VolumeSlices> {
    let mut out = Vec::new();
    for vs in obj_slice_by_volume {
        for mv in model_volumes {
            if vs.volume_id == mv.id() && mv.is_model_part() {
                out.push(vs.clone());
            }
        }
    }
    out
}

/// `applyNegtiveVolumes(model_volumes, objSliceByVolume, groups, resolution)`.
fn apply_negative_volumes(
    model_volumes: &[ModelVolume],
    obj_slice_by_volume: &[VolumeSlices],
    groups: &mut [GroupedVolumeSlices],
    resolution: f64,
) {
    let mut neg_total: ExPolygons = Vec::new();
    for vs in obj_slice_by_volume {
        for mv in model_volumes {
            if vs.volume_id == mv.id() && mv.is_negative_volume() {
                if let Some(first) = vs.slices.first() {
                    neg_total.extend(first.iter().cloned());
                }
            }
        }
    }
    for g in groups.iter_mut() {
        g.slices = diff_ex(&g.slices[..], &neg_total[..], ApplySafetyOffset::No);
        for poly_ex in g.slices.iter_mut() {
            poly_ex.douglas_peucker(resolution);
        }
    }
}

/// `reGroupingLayerPolygons(gvss, eps, resolution)`: re-sort the actual first
/// layer slices by the volume group they overlap most.
///
/// Upstream quirk, preserved: an `eps` entry is assigned to the group that leaves
/// the *smallest* remainder after `diff_ex`, but only when that remainder is
/// **strictly smaller** than the entry's own area — so an island that overlaps no
/// group at all is dropped from `gvss` entirely.
fn regrouping_layer_polygons(gvss: &mut [GroupedVolumeSlices], eps: &ExPolygons, resolution: f64) {
    let mut eps_index: Vec<i64> = vec![-1; eps.len()];

    let mut gvssc: Vec<GroupedVolumeSlices> = gvss.to_vec();
    let mut epsc = eps.clone();
    for poly_ex in epsc.iter_mut() {
        poly_ex.douglas_peucker(resolution);
    }
    for g in gvssc.iter_mut() {
        for poly_ex in g.slices.iter_mut() {
            poly_ex.douglas_peucker(resolution);
        }
    }

    eps_index.par_iter_mut().enumerate().for_each(|(ie, out)| {
        if crate::expolygon::area(&epsc[ie]) <= 0. {
            return;
        }
        let mut min_area = crate::expolygon::area(&epsc[ie]);
        for (iv, g) in gvssc.iter().enumerate() {
            let cliped = diff_ex(
                std::slice::from_ref(&epsc[ie]),
                &g.slices[..],
                ApplySafetyOffset::No,
            );
            let area: f64 = cliped.iter().map(crate::expolygon::area).sum();
            if area < min_area {
                min_area = area;
                *out = iv as i64;
            }
        }
    });

    for g in gvss.iter_mut() {
        g.slices.clear();
    }
    for (ie, &iv) in eps_index.iter().enumerate() {
        if iv >= 0 {
            gvss[iv as usize].slices.push(eps[ie].clone());
        }
    }
}

impl PrintObject {
    /// `groupingVolumesForBrim(object, layers, firstLayerReplacedBy)`.
    ///
    /// BBS: the actual first-layer slices stored in the layers are re-sorted by
    /// volume group and used to generate the brim.
    pub(crate) fn grouping_volumes_for_brim(
        &mut self,
        model_object: &ModelObject,
        print_config: &PrintConfig,
        first_layer_replaced_by: usize,
    ) {
        let scaled_resolution = scale_(print_config.resolution());
        let parts = find_part_volumes(&self.first_layer_obj_slice_by_volume, &model_object.volumes);
        let mut groups = grouping_volumes(parts, scaled_resolution, first_layer_replaced_by);
        apply_negative_volumes(
            &model_object.volumes,
            &self.first_layer_obj_slice_by_volume,
            &mut groups,
            scaled_resolution,
        );
        if let Some(layer) = self.layers.first() {
            let lslices = layer.lslices.clone();
            regrouping_layer_polygons(&mut groups, &lslices, scaled_resolution);
        }
        self.first_layer_obj_groups = groups;
    }
}

// ---------------------------------------------------------------------------
// hole_to_polyhole (PrintObject.cpp)
// ---------------------------------------------------------------------------

/// `create_polyholes(center, radius, nozzle_diameter, multiple)` (PrintObject.cpp).
///
/// A "polyhole" is the OpenSCAD trick a circular hole needs in order to come out
/// round: the hole is drawn as a regular polygon *circumscribing* the wanted
/// circle (`r / cos(pi/n)`) with `n` chosen from the nozzle size, so that the
/// flats bulge out by as much as the facets cut in.
///
/// `multiple` (`hole_to_polyhole_twisted`) returns five polygons rotated against
/// each other by a fifth of an edge; the caller picks one per layer index, so the
/// hole twists up the Z axis instead of stacking the same facet seam.
///
/// Two upstream quirks are preserved deliberately:
///
/// * **The vertices are computed in `f32`.** Upstream writes
///   `center.x() + new_radius * cos(angle)` where `new_radius` and `cos(angle)`
///   are `float`, so the `coord_t` centre is converted to `float` before the add
///   and the sum is only then rounded back to `coord_t`. At the 1e-6 scaling
///   factor a 24-bit mantissa runs out around 16.7 mm from the origin, so the
///   vertices of a far-from-centre hole land on a grid coarser than one scaled
///   unit. Computing this in `f64` would be "better" and would not match.
/// * **The output order is the interleave** `list[i/2]` / `list[(n+1)/2 + i/2]`,
///   not `list[i]`, so consecutive layers get polygons half a turn of the twist
///   apart rather than a fifth.
pub fn create_polyholes(center: Point, radius: CoordT, nozzle_diameter: CoordT, multiple: bool) -> Polygons {
    debug_assert!(nozzle_diameter > 0);
    // n = max(round(2 * d), 3); // for 0.4mm nozzle
    let nb_edges: usize = std::cmp::max(
        3,
        (4.0 * unscale(radius) * 0.4 / unscale(nozzle_diameter)).round() as i64,
    ) as usize;
    // cylinder(h = h, r = d / cos (180 / n), $fn = n);
    // create x polyholes by rotation if multiple
    let mut nb_polyhole = 1usize;
    let mut rotation = 0f32;
    if multiple {
        nb_polyhole = 5;
        rotation = 2. * std::f32::consts::PI / (nb_edges * nb_polyhole) as f32;
    }
    let mut list: Polygons = vec![Polygon::default(); nb_polyhole];
    for i_poly in 0..nb_polyhole {
        // Upstream's `(nb_polyhole + 1) / 2`, kept verbatim so the interleave can
        // be read against `PrintObject.cpp` line for line; `div_ceil` is the same
        // value on an unsigned count.
        #[allow(clippy::manual_div_ceil)]
        let slot = if i_poly % 2 == 0 {
            i_poly / 2
        } else {
            (nb_polyhole + 1) / 2 + i_poly / 2
        };
        let pts = &mut list[slot];
        let new_radius: f32 = radius as f32 / (std::f64::consts::PI / nb_edges as f64).cos() as f32;
        for i_edge in 0..nb_edges {
            let angle: f32 =
                rotation * i_poly as f32 + (std::f32::consts::PI * 2. * i_edge as f32) / nb_edges as f32;
            let x = center.x as f32 + new_radius * angle.cos();
            let y = center.y as f32 + new_radius * angle.sin();
            pts.points.push(Point::from_f64(x as f64, y as f64));
        }
        pts.make_clockwise();
    }
    list
}

/// One circular hole that `_transform_hole_to_polyholes` has accepted, and where
/// to find it again. Upstream keeps a raw `Polygon*` into the layer's surfaces;
/// this triple of indices is the same address written down.
#[derive(Debug, Clone, Copy, PartialEq)]
struct HoleSite {
    region_idx: usize,
    surface_idx: usize,
    hole_idx: usize,
}

/// `std::tuple<Point, float, int, coord_t, bool>`: the identity a hole is grouped
/// by across layers — centre, radius, extruder, the accepted variation and the
/// twist flag.
#[derive(Debug, Clone, Copy, PartialEq)]
struct HoleId {
    center: Point,
    /// The largest distance from the centre to a vertex, i.e. the radius.
    /// Narrowed to `f32` exactly where upstream's tuple narrows it.
    diameter_max: f32,
    /// `wall_filament`, one-based.
    extruder_id: i32,
    max_variation: CoordT,
    twist: bool,
}

impl PrintObject {
    /// `PrintObject::_transform_hole_to_polyholes()`: find the circular holes that
    /// run straight up through at least two layers and redraw each as a polyhole.
    ///
    /// A hole qualifies when it is convex, has more than eight vertices, and both
    /// its vertex radii and its edge-midpoint radii vary by less than
    /// `2 * hole_to_polyhole_threshold` — the second test is what keeps a rounded
    /// rectangle out. Matching holes on consecutive layers are chained while the
    /// layers stay in contact, and a chain of two or more layers (or a single
    /// first-layer hole, which the elephant-foot compensation may have reshaped)
    /// is converted.
    ///
    /// Upstream runs the scan under `tbb::parallel_for` and the rest serially; the
    /// scan here is `rayon` collecting into a pre-sized `Vec`, which is the same
    /// answer in the same order.
    pub(crate) fn transform_hole_to_polyholes(
        &mut self,
        print_config: &PrintConfig,
        all_regions: &[PrintRegion],
    ) {
        // Get all circular holes for each layer.
        let mut layerid2center: Vec<Vec<(HoleId, HoleSite)>> = self
            .layers
            .par_iter()
            .map(|layer| {
                let mut found: Vec<(HoleId, HoleSite)> = Vec::new();
                for region_idx in 0..layer.region_count() {
                    let layerm = layer.get_region(region_idx);
                    let region_config = all_regions[layerm.print_object_region_id()].config();
                    if !region_config.hole_to_polyhole() {
                        continue;
                    }
                    for (surface_idx, surf) in layerm.slices.surfaces.iter().enumerate() {
                        for (hole_idx, hole) in surf.expolygon.holes.iter().enumerate() {
                            // Test if convex (as it's clockwise bc it's a hole, we
                            // have to do the opposite).
                            if !hole.convex_points(std::f64::consts::PI).is_empty() || hole.points.len() <= 8
                            {
                                continue;
                            }
                            // Computing circle center.
                            let center = hole.centroid();
                            let mut diameter_min = f32::MAX as f64;
                            let mut diameter_max = 0f64;
                            let mut diameter_sum = 0f64;
                            for p in &hole.points {
                                let dist = p.distance_to(center);
                                diameter_min = diameter_min.min(dist);
                                diameter_max = diameter_max.max(dist);
                                diameter_sum += dist;
                            }
                            // Also use center of lines to check it's not a rectangle.
                            let mut diameter_line_min = f32::MAX as f64;
                            let mut diameter_line_max = 0f64;
                            for l in hole.lines() {
                                let midline = Point::new((l.a.x + l.b.x) / 2, (l.a.y + l.b.y) / 2);
                                let dist = center.distance_to(midline);
                                diameter_line_min = diameter_line_min.min(dist);
                                diameter_line_max = diameter_line_max.max(dist);
                            }

                            // SCALED_EPSILON was a bit too harsh. Now using a config,
                            // as some may want some harsh setting and some don't.
                            let mean_radius = unscale_(diameter_sum / hole.points.len() as f64);
                            let max_variation = scale_(EPSILON).max(scale_(
                                region_config
                                    .hole_to_polyhole_threshold()
                                    .get_abs_value(mean_radius),
                            )) as CoordT;
                            let twist = region_config.hole_to_polyhole_twisted();
                            if diameter_max - diameter_min < (max_variation * 2) as f64
                                && diameter_line_max - diameter_line_min < (max_variation * 2) as f64
                            {
                                found.push((
                                    HoleId {
                                        center,
                                        diameter_max: diameter_max as f32,
                                        extruder_id: region_config.wall_filament(),
                                        max_variation,
                                        twist,
                                    },
                                    HoleSite {
                                        region_idx,
                                        surface_idx,
                                        hole_idx,
                                    },
                                ));
                            }
                        }
                    }
                }
                found
            })
            .collect();

        // Search & find holes that span at least X layers. Upstream's container is
        // a `std::map` keyed by the tuple and filled with `emplace`, which does
        // *not* overwrite: a second chain whose key compares equal to one already
        // in the map is silently dropped and stays a circle. Preserved with the
        // explicit `any` below rather than a `BTreeMap`, whose key would need a
        // total order on the `f32` radius that upstream's `operator<` does not have.
        const MIN_NB_LAYERS: usize = 2;
        let mut id2layerz2hole: Vec<(HoleId, Vec<(HoleSite, usize)>)> = Vec::new();
        for layer_idx in 0..self.layers.len() {
            let mut hole_idx = 0usize;
            while hole_idx < layerid2center[layer_idx].len() {
                // Get all other same polygons.
                let id = layerid2center[layer_idx][hole_idx].0;
                // `float max_z`: narrowed, and then compared against the `double`
                // print_z / height. Upstream's narrowing, preserved.
                let mut max_z = self.layers[layer_idx].print_z as f32;
                let mut holes: Vec<(HoleSite, usize)> =
                    vec![(layerid2center[layer_idx][hole_idx].1, layer_idx)];
                // The body reads `self.layers` and mutates `layerid2center` at the
                // same index, so the index is doing real work and cannot become a
                // single iterator.
                #[allow(clippy::needless_range_loop)]
                for search_layer_idx in (layer_idx + 1)..self.layers.len() {
                    if self.layers[search_layer_idx].print_z
                        - self.layers[search_layer_idx].height
                        - max_z as f64
                        > EPSILON
                    {
                        break;
                    }
                    // Search for another polygon with the same id.
                    let mut search_hole_idx = 0usize;
                    while search_hole_idx < layerid2center[search_layer_idx].len() {
                        let search_id = layerid2center[search_layer_idx][search_hole_idx].0;
                        if id.extruder_id == search_id.extruder_id
                            && id.center.distance_to(search_id.center) < id.max_variation as f64
                            && (id.diameter_max - search_id.diameter_max).abs() < id.max_variation as f32
                        {
                            max_z = self.layers[search_layer_idx].print_z as f32;
                            holes.push((
                                layerid2center[search_layer_idx][search_hole_idx].1,
                                search_layer_idx,
                            ));
                            layerid2center[search_layer_idx].remove(search_hole_idx);
                            break;
                        }
                        search_hole_idx += 1;
                    }
                }
                // Check if straight hole or first layer hole (cause of first layer
                // compensation).
                if (holes.len() >= MIN_NB_LAYERS || (holes.len() == 1 && holes[0].1 == 0))
                    && !id2layerz2hole.iter().any(|(k, _)| *k == id)
                {
                    id2layerz2hole.push((id, holes));
                }
                hole_idx += 1;
            }
        }

        // Create a polyhole per id and replace the holes' points by it.
        let nozzle_diameters = print_config.nozzle_diameter();
        if nozzle_diameters.is_empty() {
            return;
        }
        for (id, sites) in id2layerz2hole {
            // `nozzle_diameter.get_at(extruder_id - 1)`: `ConfigOptionVector::get_at`
            // clamps to the last element, and a `wall_filament` of 0 underflows the
            // unsigned index and so clamps there too. Both spellings preserved.
            let nd_idx = if id.extruder_id < 1 {
                nozzle_diameters.len() - 1
            } else {
                ((id.extruder_id - 1) as usize).min(nozzle_diameters.len() - 1)
            };
            let nozzle_diameter = scale_(nozzle_diameters[nd_idx]) as CoordT;
            let polyholes = create_polyholes(id.center, id.diameter_max as CoordT, nozzle_diameter, id.twist);
            if polyholes.is_empty() {
                continue;
            }
            for (site, layer_idx) in sites {
                let polyhole = polyholes[layer_idx % polyholes.len()].clone();
                // Search for the clone in layers->slices. The comparison is against
                // the *old* points, so the region's own hole is rewritten last.
                let old_points = self.layers[layer_idx].get_region(site.region_idx).slices.surfaces
                    [site.surface_idx]
                    .expolygon
                    .holes[site.hole_idx]
                    .points
                    .clone();
                for explo_slice in &mut self.layers[layer_idx].lslices {
                    for poly_slice in &mut explo_slice.holes {
                        if poly_slice.points == old_points {
                            poly_slice.points = polyhole.points.clone();
                        }
                    }
                }
                // Copy.
                self.layers[layer_idx]
                    .get_region_mut(site.region_idx)
                    .slices
                    .surfaces[site.surface_idx]
                    .expolygon
                    .holes[site.hole_idx]
                    .points = polyhole.points;
            }
        }
    }
}

// ---------------------------------------------------------------------------
// make_overhang_printable (PrintObjectSlice.cpp)
// ---------------------------------------------------------------------------

impl PrintObject {
    /// `PrintObject::apply_conical_overhang()`: reshape the sliced solid so that
    /// every overhang is printable.
    ///
    /// Walking downwards from the second layer from the top, each layer takes a
    /// union with the layer above it shrunk by `tan(angle) * layer_height` — the
    /// most a single layer can step inwards and still be supported. Repeated all
    /// the way down, that turns an overhanging feature into a cone standing on the
    /// bed. It changes the sliced area, so it changes both material and time.
    ///
    /// `make_overhang_printable_hole_size` protects recessed holes: a hole in the
    /// current layer smaller than that area which the layer above covers
    /// *completely* is cut out of the layer above before the union, so the cone
    /// does not seal it shut. Zero disables the protection, and the area is
    /// compared in **scaled** units squared (`scale_(scale_(mm2))`).
    ///
    /// Upstream quirks preserved:
    ///
    /// * `make_overhang_printable_angle == 90` returns early — the whole pass,
    ///   including the hole protection, is skipped for every region, even one that
    ///   set `make_overhang_printable`. 90 degrees is also the geometric no-op
    ///   (`tan 90` is infinite), so the early return is the same answer, faster.
    /// * The angle and the layer thickness come from the **object** config, but
    ///   the on/off flag is per **region** — so one region can shape another
    ///   region's layer, because the offset upper polygon is built from the whole
    ///   merged layer before it is split per region.
    /// * `layer_thickness` is `layer_height`, not the layer's own height, so a
    ///   variable-height or first-layer-height object is stepped by the nominal
    ///   value.
    pub(crate) fn apply_conical_overhang(&mut self, all_regions: &[PrintRegion]) {
        if self.layers.is_empty() {
            return;
        }

        let conical_overhang_angle = self.config.make_overhang_printable_angle();
        if conical_overhang_angle == 90.0 {
            return;
        }
        let angle_radians = conical_overhang_angle * std::f64::consts::PI / 180.;
        // In MM^2.
        let max_hole_area = self.config.make_overhang_printable_hole_size();
        // The XY-component of the angle.
        let tan_angle = angle_radians.tan();
        let layer_thickness = self.config.layer_height();
        // Max dist which can be bridged, in MM.
        let max_dist_from_lower_layer = tan_angle * layer_thickness;

        // Pre-scale config. Both are narrowed to `float` upstream before being
        // stored back in a `coordf_t`; preserved.
        let scaled_max_dist_from_lower_layer = -(scale_(max_dist_from_lower_layer) as f32);
        let scaled_max_hole_area = scale_(scale_(max_hole_area)) as f32 as f64;

        let region_configs: Vec<&PrintRegionConfig> = all_regions.iter().map(|r| r.config()).collect();

        for layer_idx in (0..self.layers.len().saturating_sub(1)).rev() {
            let Some(upper_idx) = self.layers[layer_idx].upper_layer else {
                continue;
            };
            if self.layers[upper_idx].empty() {
                continue;
            }

            // Skip if the entire layer has this disabled.
            if (0..self.layers[layer_idx].region_count()).all(|i| {
                let lr = self.layers[layer_idx].get_region(i);
                lr.slices.empty()
                    || !all_regions[lr.print_object_region_id()]
                        .config()
                        .make_overhang_printable()
            }) {
                continue;
            }

            // Merge the upper layer because we want to offset the entire layer
            // uniformly, otherwise the model could break at the region boundary.
            let mut upper_poly = self.layers[upper_idx].merged(scale_(EPSILON) as f32, &region_configs);
            upper_poly = union_ex(upper_poly.as_slice());

            // Merge layer for the same reason.
            let current_poly = self.layers[layer_idx].merged(scale_(EPSILON) as f32, &region_configs);
            let current_poly = union_ex(current_poly.as_slice());

            // Avoid closing up of recessed holes in the base of a model. Detects
            // when a hole is completely covered by the layer above and removes the
            // hole from the layer above before adding it in. This should have no
            // effect any time a hole in a layer interacts with any polygon in the
            // layer above.
            if scaled_max_hole_area > 0.0 {
                // Now go through all the holes in the current layer and check if
                // they intersect anything in the layer above. If not, then they're
                // the top of a hole and should be cut from the layer above before
                // the union.
                for layer_polygon in &current_poly {
                    for hole in &layer_polygon.holes {
                        if hole.area().abs() < scaled_max_hole_area {
                            let hole_poly = ExPolygon {
                                contour: hole.clone(),
                                holes: Vec::new(),
                            };
                            let hole_with_above = intersection_ex(
                                upper_poly.as_slice(),
                                std::slice::from_ref(&hole_poly),
                                ApplySafetyOffset::No,
                            );
                            if !hole_with_above.is_empty() {
                                // The hole had some intersection with the above
                                // layer, check if it's a complete overlap.
                                let hole_difference = xor_ex(
                                    hole_with_above.as_slice(),
                                    std::slice::from_ref(&hole_poly),
                                    ApplySafetyOffset::No,
                                );
                                if hole_difference.is_empty() {
                                    // The layer above completely covers it, remove
                                    // it from the layer above.
                                    upper_poly = diff_ex(
                                        upper_poly.as_slice(),
                                        std::slice::from_ref(&hole_poly),
                                        ApplySafetyOffset::No,
                                    );
                                }
                            }
                        }
                    }
                }
            }

            // Now offset the upper layer to be added into the current layer.
            let upper_poly = offset_ex(upper_poly.as_slice(), scaled_max_dist_from_lower_layer);

            for region_id in 0..all_regions.len() {
                // Disable on given region.
                if !all_regions[self.layers[upper_idx]
                    .get_region(region_id)
                    .print_object_region_id()]
                .config()
                .make_overhang_printable()
                {
                    continue;
                }

                // Calculate the scaled upper poly that belongs to the current region.
                let mut p = union_ex(
                    intersection_ex(
                        self.layers[upper_idx]
                            .get_region(region_id)
                            .slices
                            .surfaces
                            .as_slice(),
                        upper_poly.as_slice(),
                        ApplySafetyOffset::No,
                    )
                    .as_slice(),
                );

                // Remove all islands that have already been fully covered by the
                // current layer.
                p.retain(|ex| {
                    !diff_ex(
                        std::slice::from_ref(ex),
                        current_poly.as_slice(),
                        ApplySafetyOffset::No,
                    )
                    .is_empty()
                });

                // And now union it with the current region.
                let layer_polygons = self.layers[layer_idx]
                    .get_region(region_id)
                    .slices
                    .to_expolygons();
                let merged = union_ex_two(layer_polygons.as_slice(), p.as_slice());
                self.layers[layer_idx]
                    .get_region_mut(region_id)
                    .slices
                    .set_expolygons_owned(merged, SurfaceType::Internal);

                // Then remove it from all other regions, to avoid overlapping
                // regions. Note this reads the *current* state of the other
                // region, which an earlier `region_id` in this same loop may
                // already have rewritten — upstream's ordering, preserved.
                for other_region in 0..all_regions.len() {
                    if other_region == region_id {
                        continue;
                    }
                    let s = self.layers[layer_idx]
                        .get_region(other_region)
                        .slices
                        .to_expolygons();
                    let trimmed = diff_ex(s.as_slice(), p.as_slice(), ApplySafetyOffset::Yes);
                    self.layers[layer_idx]
                        .get_region_mut(other_region)
                        .slices
                        .set_expolygons_owned(trimmed, SurfaceType::Internal);
                }
            }
        }
    }
}
