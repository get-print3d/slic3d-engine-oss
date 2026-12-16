//! Port of libslic3r/Support/SupportCommon.{hpp,cpp} (OrcaSlicer v2.3.2):
//! the layer / interface machinery shared by the classic and the tree support
//! generators, plus the toolpath emission.
//!
//! Ownership: see [`crate::support`]. Every `SupportGeneratorLayer*` becomes a
//! [`SupportGeneratorLayerId`] into a [`SupportGeneratorLayerStorage`].
//!
//! # Not ported
//!
//! * `#ifdef SLIC3R_DEBUG` SVG output (`dbg_index_to_color` and its callers).
//! * The commented-out `clip_by_pillars` / `clip_with_shape` Perl leftovers at
//!   the bottom of the file.

use std::collections::HashMap;

use slic3r_clipper::{ClipType, EndType, JoinType, PolyFillType, PolyType};

use crate::bounding_box::BoundingBox;
use crate::clipper_utils::{
    diff, diff_clipped, diff_ex, diff_pl, expand, expand_jt, intersection, intersection_pl, offset,
    offset2_ex, offset_ex, offset_ex_jt, offset_jt, offset_polyline, offset_polylines, opening, shrink_jt,
    union_, union_ex, union_safety_offset, union_safety_offset_ex, ApplySafetyOffset, ZPath,
    DEFAULT_END_TYPE, DEFAULT_JOIN_TYPE, DEFAULT_LINE_JOIN_TYPE, DEFAULT_LINE_MITER_LIMIT,
    DEFAULT_MITER_LIMIT,
};
use crate::expolygon::{polygons_append_expolygon, ExPolygon, ExPolygons};
use crate::extrusion_entity::{
    extrusion_entities_append_paths, ExtrusionEntities, ExtrusionEntity, ExtrusionMultiPath, ExtrusionPath,
};
use crate::extrusion_entity_collection::ExtrusionEntityCollection;
use crate::extrusion_role::ExtrusionRole;
use crate::fill::fill_base::{new_from_type, Fill, FillParams};
use crate::flow::Flow;
use crate::layer::SupportLayer;
use crate::libslic3r::{scale_, scaled, scaled_epsilon, CoordF, CoordT, EPSILON};
use crate::multipoint::MultiPoint;
use crate::mutable_polygon::smooth_outward_polygons;
use crate::point::{Point, Points};
use crate::polygon::{polygons_append, polygons_reverse, Polygon, Polygons};
use crate::polyline::{remove_degenerate, Polyline, Polylines};
use crate::print_config::{
    BrimType, InfillPattern, PrintObjectConfig, SupportMaterialInterfacePattern, SupportMaterialPattern,
    SupportMaterialStyle,
};
use crate::slicing::SlicingParameters;
use crate::surface::{Surface, SurfaceType};

use super::support_layer::{
    sort_layers_slot_order, stable_sort_layers_slot_order, SupportGeneratorLayer, SupportGeneratorLayerId,
    SupportGeneratorLayerStorage, SupportGeneratorLayerType,
};
use super::support_parameters::SupportParameters;

/// `#define SUPPORT_MATERIAL_MARGIN 1.5`: how much the support is extended
/// around the actual contact area.
///
/// Upstream FIXME, preserved: this should depend on the nozzle diameter.
pub const SUPPORT_MATERIAL_MARGIN: f64 = 1.5;

/// `#define SUPPORT_SURFACES_OFFSET_PARAMETERS ClipperLib::jtSquare, 0.`.
///
/// Two alternatives (`jtMiter, 3.` and `jtMiter, 1.5`) are commented out
/// upstream; the square join with a zero miter limit is the live one and every
/// support offset uses it.
pub const SUPPORT_SURFACES_JOIN_TYPE: JoinType = JoinType::Square;
pub const SUPPORT_SURFACES_MITER_LIMIT: f64 = 0.;

/// `expand(src, delta, SUPPORT_SURFACES_OFFSET_PARAMETERS)`.
#[inline]
pub fn support_expand(src: &[Polygon], delta: f32) -> Polygons {
    expand_jt(
        src,
        delta,
        SUPPORT_SURFACES_JOIN_TYPE,
        SUPPORT_SURFACES_MITER_LIMIT,
    )
}

/// `offset(src, delta, SUPPORT_SURFACES_OFFSET_PARAMETERS)`.
#[inline]
pub fn support_offset(src: &[Polygon], delta: f32) -> Polygons {
    offset_jt(
        src,
        delta,
        SUPPORT_SURFACES_JOIN_TYPE,
        SUPPORT_SURFACES_MITER_LIMIT,
    )
}

/// `offset_ex(src, delta, SUPPORT_SURFACES_OFFSET_PARAMETERS)`.
#[inline]
pub fn support_offset_ex(src: &[ExPolygon], delta: f32) -> ExPolygons {
    offset_ex_jt(
        src,
        delta,
        SUPPORT_SURFACES_JOIN_TYPE,
        SUPPORT_SURFACES_MITER_LIMIT,
    )
}

/// `closing(polygons, delta1, delta2, SUPPORT_SURFACES_OFFSET_PARAMETERS)`.
#[inline]
fn support_closing(src: &[Polygon], delta1: f32, delta2: f32) -> Polygons {
    crate::clipper_utils::closing(
        src,
        delta1,
        delta2,
        SUPPORT_SURFACES_JOIN_TYPE,
        SUPPORT_SURFACES_MITER_LIMIT,
    )
}

/// `closing_ex(polygons, delta)` with the default join parameters.
#[inline]
fn closing_ex_1(src: &[Polygon], delta: f32) -> ExPolygons {
    crate::clipper_utils::closing_ex(src, delta, delta, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT)
}

/// `closing_ex(polygons, delta1, delta2)` with the default join parameters.
#[inline]
fn closing_ex_2(src: &[Polygon], delta1: f32, delta2: f32) -> ExPolygons {
    crate::clipper_utils::closing_ex(src, delta1, delta2, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT)
}

// ---------------------------------------------------------------------------
// idx_higher_or_equal / idx_lower_or_equal
// ---------------------------------------------------------------------------

/// `idx_higher_or_equal(begin, end, idx, fn_higher_equal)`.
///
/// Find the first item whose Z is `>=` the caller's threshold; return `size` if
/// there is none. `idx == usize::MAX` (upstream `IndexType(-1)`) triggers a
/// binary search, any other value a linear upward scan.
///
/// Upstream quirk, preserved: the binary search narrows while
/// `idx_low + 1 < idx_high` and then tests `idx_low` and `idx_high` explicitly.
/// That is *not* a plain `lower_bound` — for a non-monotone predicate it can
/// settle on a different element — and the support generators rely on this exact
/// loop.
pub fn idx_higher_or_equal<T, F>(v: &[T], idx: usize, mut fn_higher_equal: F) -> usize
where
    F: FnMut(&T) -> bool,
{
    let size = v.len() as i64;
    if size == 0 {
        return 0;
    }
    if idx == usize::MAX {
        // First of the batch of layers per thread pool invocation: binary search.
        let mut idx_low: i64 = 0;
        let mut idx_high: i64 = (size - 1).max(0);
        while idx_low + 1 < idx_high {
            let idx_mid = (idx_low + idx_high) / 2;
            if fn_higher_equal(&v[idx_mid as usize]) {
                idx_high = idx_mid;
            } else {
                idx_low = idx_mid;
            }
        }
        if fn_higher_equal(&v[idx_low as usize]) {
            idx_low as usize
        } else if fn_higher_equal(&v[idx_high as usize]) {
            idx_high as usize
        } else {
            size as usize
        }
    } else {
        // For the other layers of the batch, search incrementally: cheaper.
        let mut i = idx;
        while (i as i64) < size && !fn_higher_equal(&v[i]) {
            i += 1;
        }
        i
    }
}

/// `idx_lower_or_equal(begin, end, idx, fn_lower_equal)`.
///
/// Find the last item whose Z is `<=` the caller's threshold, or `-1`. `idx < -1`
/// triggers a binary search, otherwise a linear downward scan.
pub fn idx_lower_or_equal<T, F>(v: &[T], idx: i64, mut fn_lower_equal: F) -> i64
where
    F: FnMut(&T) -> bool,
{
    let size = v.len() as i64;
    if size == 0 {
        return -1;
    }
    if idx < -1 {
        let mut idx_low: i64 = 0;
        let mut idx_high: i64 = (size - 1).max(0);
        while idx_low + 1 < idx_high {
            let idx_mid = (idx_low + idx_high) / 2;
            if fn_lower_equal(&v[idx_mid as usize]) {
                idx_low = idx_mid;
            } else {
                idx_high = idx_mid;
            }
        }
        if fn_lower_equal(&v[idx_high as usize]) {
            idx_high
        } else if fn_lower_equal(&v[idx_low as usize]) {
            idx_low
        } else {
            -1
        }
    } else {
        let mut i = idx;
        while i >= 0 && !fn_lower_equal(&v[i as usize]) {
            i -= 1;
        }
        i
    }
}

// ---------------------------------------------------------------------------
// remove_bridges_from_contacts
// ---------------------------------------------------------------------------

/// The pieces of a `LayerRegion` that [`remove_bridges_from_contacts`] reads.
///
/// Upstream takes `const LayerRegion&` and reaches into `layerm.region()
/// .config()`, `layerm.perimeters`, `layerm.fill_surfaces` and
/// `layerm.unsupported_bridge_edges`. There are no back-pointers here, so the
/// caller passes the pieces.
pub struct BridgeRemovalRegion<'a> {
    /// `nozzle_diameter.get_at(layerm.region().config().wall_filament - 1)`.
    pub wall_nozzle_diameter: f64,
    /// `layerm.perimeters.as_polylines()`.
    pub perimeter_polylines: Polylines,
    /// `layerm.bridging_flow(frPerimeter)`.
    pub perimeter_bridge_flow: Flow,
    /// `layerm.fill_surfaces.surfaces`.
    pub fill_surfaces: &'a [Surface],
    /// `layerm.unsupported_bridge_edges`.
    pub unsupported_bridge_edges: &'a Polylines,
}

/// `remove_bridges_from_contacts(print_config, lower_layer, layerm, fw, contact_polygons)`.
///
/// Removes bridges from the support contact areas; called when
/// `PrintObjectConfig::dont_support_bridges` is set.
pub fn remove_bridges_from_contacts(
    lower_layer_lslices: &ExPolygons,
    lower_layer_lslices_bboxes: &[BoundingBox],
    region: &BridgeRemovalRegion<'_>,
    fw: f32,
    contact_polygons: &mut Polygons,
) {
    // Compute the area of the bridging perimeters.
    let mut bridges: Polygons = Polygons::new();
    {
        // Surface supporting this layer, expanded by 0.5 * nozzle_diameter: this
        // kind of overhang is considered to be sufficiently supported.
        //
        // Upstream FIXME, preserved: to mimic the decision in the perimeter
        // generator one should use half the external perimeter width.
        let lower_grown_slices = expand_jt(
            lower_layer_lslices,
            0.5 * scale_(region.wall_nozzle_diameter) as f32,
            SUPPORT_SURFACES_JOIN_TYPE,
            SUPPORT_SURFACES_MITER_LIMIT,
        );
        // Trim the perimeters of this layer by the lower layer to get the
        // unsupported pieces of perimeters.
        //
        // Upstream FIXME, preserved: `split_at_first_point()` could split a
        // bridge mid-way.
        let overhang_perimeters = diff_pl(&region.perimeter_polylines, &lower_grown_slices);

        // Only consider straight overhangs whose endpoints are inside the layer's
        // slices, and convert the bridging polylines into polygons by inflating
        // them with their thickness. Since these are bridges we cannot assume the
        // width is larger than the spacing, so take the largest value and apply a
        // safety offset so that no gaps are left in between.
        let w = 0.5
            * region
                .perimeter_bridge_flow
                .scaled_width()
                .max(region.perimeter_bridge_flow.scaled_spacing()) as f32
            + scaled(0.001) as f32;
        for mut polyline in overhang_perimeters {
            if polyline.is_straight() {
                // This is a bridge.
                polyline.extend_start(fw as f64);
                polyline.extend_end(fw as f64);
                // Is the straight perimeter segment supported at both sides?
                let pts = [*polyline.first_point(), *polyline.last_point()];
                let mut supported = [false, false];
                let mut i = 0;
                while i < lower_layer_lslices.len() && !(supported[0] && supported[1]) {
                    for j in 0..2 {
                        if !supported[j]
                            && lower_layer_lslices_bboxes
                                .get(i)
                                .map(|b| b.contains(pts[j]))
                                .unwrap_or(false)
                            && lower_layer_lslices[i].contains(pts[j], true)
                        {
                            supported[j] = true;
                        }
                    }
                    i += 1;
                }
                if supported[0] && supported[1] {
                    // Offset a polyline into a thick line.
                    let thick = offset_polyline(
                        &polyline,
                        w,
                        DEFAULT_LINE_JOIN_TYPE,
                        DEFAULT_LINE_MITER_LIMIT,
                        DEFAULT_END_TYPE,
                    );
                    polygons_append(&mut bridges, &thick);
                }
            }
        }
        bridges = union_(&bridges);
    }
    // Remove the entire bridges and only support the unsupported edges.
    for surface in region.fill_surfaces {
        if surface.surface_type == SurfaceType::BottomBridge && surface.bridge_angle >= 0.0 {
            polygons_append_expolygon(&mut bridges, &surface.expolygon);
        }
    }
    // Remove the unsupported ends of the bridges from the bridged areas.
    //
    // Upstream FIXME, preserved: add supports at regular intervals to support
    // long bridges.
    if !region.unsupported_bridge_edges.is_empty() {
        let unsupported = offset_polylines(
            region.unsupported_bridge_edges,
            scale_(SUPPORT_MATERIAL_MARGIN) as f32,
            SUPPORT_SURFACES_JOIN_TYPE,
            SUPPORT_SURFACES_MITER_LIMIT,
            DEFAULT_END_TYPE,
        );
        bridges = diff(&bridges, &unsupported, ApplySafetyOffset::No);
    } else {
        bridges = diff(&bridges, &Polygons::new(), ApplySafetyOffset::No);
    }
    // Remove the bridged areas from the supported areas.
    *contact_polygons = diff_clipped(contact_polygons, &bridges, ApplySafetyOffset::Yes);
}

// ---------------------------------------------------------------------------
// generate_interface_layers
// ---------------------------------------------------------------------------

/// The work `insert_layer` produces for one intermediate layer, applied to the
/// storage after the parallel pass. See [`generate_interface_layers`].
struct InsertedLayer {
    /// `top_interface_layer` was non-null: reuse that slot instead of allocating.
    reuse: Option<SupportGeneratorLayerId>,
    layer_type: SupportGeneratorLayerType,
    polygons: Polygons,
}

struct InterfaceWork {
    /// The (possibly reduced) intermediate layer polygons.
    intermediate_polygons: Polygons,
    interface: Option<InsertedLayer>,
    base_interface: Option<InsertedLayer>,
    /// Layers whose polygons `insert_layer` consumed and cleared.
    cleared: Vec<SupportGeneratorLayerId>,
}

/// The body of the `insert_layer` lambda in `generate_interface_layers`.
#[allow(clippy::too_many_arguments)]
fn insert_interface_layer(
    intermediate_polygons: &mut Polygons,
    mut bottom: Polygons,
    top: Polygons,
    top_interface_polygons: Option<&Polygons>,
    top_interface_id: Option<SupportGeneratorLayerId>,
    subtract: Option<&Polygons>,
    layer_type: SupportGeneratorLayerType,
    smooth_supports: bool,
    closing_distance: f64,
    smoothing_distance: f64,
    minimum_island_radius: f64,
    cleared: &mut Vec<SupportGeneratorLayerId>,
) -> Option<InsertedLayer> {
    let has_top_interface = top_interface_polygons.map(|p| !p.is_empty()).unwrap_or(false);
    debug_assert!(!bottom.is_empty() || !top.is_empty() || has_top_interface);
    // Merge top into bottom, unite them with a safety offset.
    bottom.extend(top);
    // Merge the top / bottom interfaces. For snug supports, merge using the
    // closing distance and regularize (close concave corners).
    let merged = if smooth_supports {
        smooth_outward_polygons(
            support_closing(
                &bottom,
                (closing_distance + minimum_island_radius) as f32,
                closing_distance as f32,
            ),
            smoothing_distance as CoordT,
        )
    } else {
        union_safety_offset(&bottom)
    };
    bottom = intersection(&merged, &*intermediate_polygons, ApplySafetyOffset::No);
    if has_top_interface {
        // Don't trim the precomputed Organic supports top interface with the base
        // layer: it likely expands over multiple tree tips.
        let mut joined = top_interface_polygons.expect("checked above").clone();
        joined.extend(bottom);
        bottom = union_(&joined);
        cleared.push(top_interface_id.expect("has_top_interface implies an id"));
    }
    if bottom.is_empty() {
        return None;
    }
    // Upstream FIXME, preserved (and left disabled upstream too): remove
    // non-printable tiny islands, let them be printed using the base support.
    //   bottom = opening(std::move(bottom), minimum_island_radius);
    // Subtract the interface from the base regions.
    *intermediate_polygons = diff(&*intermediate_polygons, &bottom, ApplySafetyOffset::No);
    if let Some(sub) = subtract {
        // Trim the base interface layer with the interface layer.
        bottom = diff(&bottom, sub, ApplySafetyOffset::No);
    }
    Some(InsertedLayer {
        reuse: top_interface_id,
        layer_type,
        polygons: bottom,
    })
}

/// `generate_interface_layers(config, support_params, bottom_contacts, top_contacts, top_interface_layers, top_base_interface_layers, intermediate_layers, layer_storage)`.
///
/// Turns some of the base layers into interface and base interface layers. For
/// soluble interfaces with a non-soluble base, at most the first two interface
/// layers are printed with the base extruder to improve the adhesion of the
/// soluble filament to the base. For Organic supports, `top_interface_layers` and
/// `top_base_interface_layers` are merged with the interfaces produced here.
///
/// Returns `(interface_layers, base_interface_layers)`.
///
/// Upstream runs the per-intermediate-layer body under `tbb::parallel_for` while
/// allocating from a spin-locked layer storage. Here the body is split into a
/// pure per-index computation (which rayon may run in any order, collecting into
/// a pre-sized `Vec`) and a sequential apply pass over the storage, so the result
/// does not depend on the thread scheduling. The incremental `idx_*` cursors that
/// upstream carries across a thread's batch become a fresh binary search per
/// index — which is what upstream itself does for the first index of every batch,
/// and which yields the same answer.
///
/// Upstream quirk, preserved: when a `top_interface_layers` slot is reused, the
/// very same layer ends up both in the returned `interface_layers` and in
/// `top_interface_layers`, and `merge_remove_empty` then lists it twice.
#[allow(clippy::type_complexity)]
pub fn generate_interface_layers(
    support_params: &SupportParameters,
    bottom_contacts: &[SupportGeneratorLayerId],
    top_contacts: &[SupportGeneratorLayerId],
    top_interface_layers: &mut Vec<SupportGeneratorLayerId>,
    top_base_interface_layers: &mut Vec<SupportGeneratorLayerId>,
    intermediate_layers: &[SupportGeneratorLayerId],
    layer_storage: &mut SupportGeneratorLayerStorage,
) -> (Vec<SupportGeneratorLayerId>, Vec<SupportGeneratorLayerId>) {
    if intermediate_layers.is_empty() || !support_params.has_interfaces() {
        return (Vec::new(), Vec::new());
    }

    let snug_supports = support_params.support_style == SupportMaterialStyle::Snug;
    let smooth_supports = support_params.support_style != SupportMaterialStyle::Grid;
    let smoothing_distance = support_params.support_material_interface_flow.scaled_spacing() as f64 * 1.5;
    let minimum_island_radius = support_params.support_material_interface_flow.scaled_spacing() as f64
        / support_params.interface_density;
    // Upstream: `scaled<float>(config.support_material_closing_radius.value)`,
    // which is commented out in favour of the smoothing distance.
    let closing_distance = smoothing_distance;

    let num_intermediate = intermediate_layers.len();

    // --- Pure per-index computation. ---------------------------------------
    let works: Vec<InterfaceWork> = {
        let storage: &SupportGeneratorLayerStorage = layer_storage;
        let ti: &[SupportGeneratorLayerId] = top_interface_layers;
        let tbi: &[SupportGeneratorLayerId] = top_base_interface_layers;
        let compute = |idx_intermediate_layer: usize| -> InterfaceWork {
            let intermediate_layer = storage.get(intermediate_layers[idx_intermediate_layer]);
            let mut polygons_top_contact_projected_interface = Polygons::new();
            let mut polygons_top_contact_projected_base = Polygons::new();
            let mut polygons_bottom_contact_projected_interface = Polygons::new();
            let mut polygons_bottom_contact_projected_base = Polygons::new();
            if support_params.num_top_interface_layers > 0 {
                // Top Z of the slab over which the contact surfaces are collected.
                let top_z = storage
                    .get(
                        intermediate_layers[(num_intermediate - 1)
                            .min(idx_intermediate_layer + support_params.num_top_interface_layers - 1)],
                    )
                    .print_z;
                let mut top_interface_z = CoordF::MAX;
                if support_params.num_top_base_interface_layers > 0 {
                    // Some top base interface layers will be generated.
                    top_interface_z = if support_params.num_top_interface_layers_only() == 0 {
                        // Only base interface layers to generate.
                        -CoordF::MAX
                    } else {
                        storage
                            .get(
                                intermediate_layers[(num_intermediate - 1).min(
                                    idx_intermediate_layer + support_params.num_top_interface_layers_only()
                                        - 1,
                                )],
                            )
                            .print_z
                    };
                }
                let idx_top_contact_first = idx_higher_or_equal(top_contacts, usize::MAX, |id| {
                    storage.get(*id).print_z >= intermediate_layer.print_z
                });
                for id in top_contacts.iter().skip(idx_top_contact_first) {
                    let top_contact_layer = storage.get(*id);
                    // Upstream FIXME, preserved: maybe this adds one interface
                    // layer in excess.
                    if top_contact_layer.bottom_z - EPSILON > top_z {
                        break;
                    }
                    // For snug supports, project the overhang polygons covering
                    // the whole overhang so that they merge without a gap with the
                    // support polygons of the other layers. For grid supports the
                    // merging is done by the projection into the grid.
                    let src: &Polygons = if snug_supports {
                        match top_contact_layer.overhang_polygons.as_ref() {
                            Some(p) => p,
                            // Upstream dereferences unconditionally; a snug
                            // contact layer always carries overhang polygons.
                            None => &top_contact_layer.polygons,
                        }
                    } else {
                        &top_contact_layer.polygons
                    };
                    let dst = if top_contact_layer.bottom_z - EPSILON > top_interface_z {
                        &mut polygons_top_contact_projected_base
                    } else {
                        &mut polygons_top_contact_projected_interface
                    };
                    polygons_append(dst, src);
                }
            }
            if support_params.num_bottom_interface_layers > 0 {
                let bottom_z = storage
                    .get(
                        intermediate_layers[idx_intermediate_layer
                            .saturating_sub(support_params.num_bottom_interface_layers.saturating_sub(1))],
                    )
                    .bottom_z;
                let mut bottom_interface_z = -CoordF::MAX;
                if support_params.num_bottom_base_interface_layers > 0 {
                    bottom_interface_z = if support_params.num_bottom_interface_layers_only() == 0 {
                        CoordF::MAX
                    } else {
                        storage
                            .get(
                                intermediate_layers[idx_intermediate_layer
                                    .saturating_sub(support_params.num_bottom_interface_layers_only())],
                            )
                            .bottom_z
                    };
                }
                let idx_bottom_contact_first = idx_higher_or_equal(bottom_contacts, usize::MAX, |id| {
                    storage.get(*id).print_z >= bottom_z - EPSILON
                });
                for id in bottom_contacts.iter().skip(idx_bottom_contact_first) {
                    let bottom_contact_layer = storage.get(*id);
                    if bottom_contact_layer.print_z - EPSILON > intermediate_layer.bottom_z {
                        break;
                    }
                    let dst = if bottom_contact_layer.print_z - EPSILON > bottom_interface_z {
                        &mut polygons_bottom_contact_projected_interface
                    } else {
                        &mut polygons_bottom_contact_projected_base
                    };
                    polygons_append(dst, &bottom_contact_layer.polygons);
                }
            }

            // `resolve_same_layer`.
            let resolve_same_layer =
                |layers: &[SupportGeneratorLayerId], print_z: CoordF| -> Option<SupportGeneratorLayerId> {
                    if layers.is_empty() {
                        return None;
                    }
                    let idx = idx_higher_or_equal(layers, usize::MAX, |id| {
                        storage.get(*id).print_z > print_z - EPSILON
                    });
                    if idx < layers.len() && storage.get(layers[idx]).print_z < print_z + EPSILON {
                        Some(layers[idx])
                    } else {
                        None
                    }
                };
            let top_interface_layer = resolve_same_layer(ti, intermediate_layer.print_z);
            let top_base_interface_layer = resolve_same_layer(tbi, intermediate_layer.print_z);

            let mut work = InterfaceWork {
                intermediate_polygons: intermediate_layer.polygons.clone(),
                interface: None,
                base_interface: None,
                cleared: Vec::new(),
            };
            let ti_polys = top_interface_layer.map(|id| &storage.get(id).polygons);
            let tbi_polys = top_base_interface_layer.map(|id| &storage.get(id).polygons);
            if !polygons_bottom_contact_projected_interface.is_empty()
                || !polygons_top_contact_projected_interface.is_empty()
                || ti_polys.map(|p| !p.is_empty()).unwrap_or(false)
            {
                let layer_type = if polygons_top_contact_projected_interface.is_empty() {
                    SupportGeneratorLayerType::BottomInterface
                } else {
                    SupportGeneratorLayerType::TopInterface
                };
                work.interface = insert_interface_layer(
                    &mut work.intermediate_polygons,
                    polygons_bottom_contact_projected_interface,
                    polygons_top_contact_projected_interface,
                    ti_polys,
                    top_interface_layer,
                    None,
                    layer_type,
                    smooth_supports,
                    closing_distance,
                    smoothing_distance,
                    minimum_island_radius,
                    &mut work.cleared,
                );
            }
            if !polygons_bottom_contact_projected_base.is_empty()
                || !polygons_top_contact_projected_base.is_empty()
                || tbi_polys.map(|p| !p.is_empty()).unwrap_or(false)
            {
                let subtract = work.interface.as_ref().map(|l| l.polygons.clone());
                work.base_interface = insert_interface_layer(
                    &mut work.intermediate_polygons,
                    polygons_bottom_contact_projected_base,
                    polygons_top_contact_projected_base,
                    tbi_polys,
                    top_base_interface_layer,
                    subtract.as_ref(),
                    SupportGeneratorLayerType::Base,
                    smooth_supports,
                    closing_distance,
                    smoothing_distance,
                    minimum_island_radius,
                    &mut work.cleared,
                );
            }
            work
        };

        use rayon::prelude::*;
        (0..num_intermediate).into_par_iter().map(compute).collect()
    };

    // --- Sequential apply. -------------------------------------------------
    let mut interface_layers: Vec<Option<SupportGeneratorLayerId>> = vec![None; num_intermediate];
    let mut base_interface_layers: Vec<Option<SupportGeneratorLayerId>> =
        if support_params.has_base_interfaces() {
            vec![None; num_intermediate]
        } else {
            Vec::new()
        };
    for (idx, work) in works.into_iter().enumerate() {
        let inter_id = intermediate_layers[idx];
        let (print_z, bottom_z, height, bridging) = {
            let l = layer_storage.get(inter_id);
            (l.print_z, l.bottom_z, l.height, l.bridging)
        };
        layer_storage.get_mut(inter_id).polygons = work.intermediate_polygons;
        for cleared in work.cleared {
            layer_storage.get_mut(cleared).polygons.clear();
        }
        let apply =
            |storage: &mut SupportGeneratorLayerStorage, ins: InsertedLayer| -> SupportGeneratorLayerId {
                let id = match ins.reuse {
                    Some(id) => id,
                    None => storage.allocate(ins.layer_type),
                };
                let l = storage.get_mut(id);
                l.polygons = ins.polygons;
                l.print_z = print_z;
                l.bottom_z = bottom_z;
                l.height = height;
                l.bridging = bridging;
                id
            };
        if let Some(ins) = work.interface {
            interface_layers[idx] = Some(apply(layer_storage, ins));
        }
        if let Some(ins) = work.base_interface {
            let id = apply(layer_storage, ins);
            if !base_interface_layers.is_empty() {
                base_interface_layers[idx] = Some(id);
            }
        }
    }

    // `merge_remove_empty`.
    let out_interface = merge_remove_empty(interface_layers, top_interface_layers, layer_storage);
    let out_base_interface =
        merge_remove_empty(base_interface_layers, top_base_interface_layers, layer_storage);
    (out_interface, out_base_interface)
}

/// The `merge_remove_empty` lambda from `generate_interface_layers`.
///
/// Drops null / empty layers from both inputs and then `std::merge`s them by
/// `print_z`. `in2` is emptied, matching upstream's move-out semantics.
fn merge_remove_empty(
    in1: Vec<Option<SupportGeneratorLayerId>>,
    in2: &mut Vec<SupportGeneratorLayerId>,
    storage: &SupportGeneratorLayerStorage,
) -> Vec<SupportGeneratorLayerId> {
    let v1: Vec<SupportGeneratorLayerId> = in1
        .into_iter()
        .flatten()
        .filter(|id| !storage.get(*id).polygons.is_empty())
        .collect();
    let v2: Vec<SupportGeneratorLayerId> = std::mem::take(in2)
        .into_iter()
        .filter(|id| !storage.get(*id).polygons.is_empty())
        .collect();
    if v2.is_empty() {
        return v1;
    }
    if v1.is_empty() {
        return v2;
    }
    // `std::merge` with `l->print_z < r->print_z`: on a tie the element of the
    // first range comes first.
    let mut out = Vec::with_capacity(v1.len() + v2.len());
    let (mut i, mut j) = (0usize, 0usize);
    while i < v1.len() && j < v2.len() {
        if storage.get(v2[j]).print_z < storage.get(v1[i]).print_z {
            out.push(v2[j]);
            j += 1;
        } else {
            out.push(v1[i]);
            i += 1;
        }
    }
    out.extend_from_slice(&v1[i..]);
    out.extend_from_slice(&v2[j..]);
    out
}

// ---------------------------------------------------------------------------
// generate_raft_base
// ---------------------------------------------------------------------------

/// `to_polygons(const ExPolygon&)`.
fn expolygon_to_polygons(ex: &ExPolygon) -> Polygons {
    let mut out = Polygons::with_capacity(ex.holes.len() + 1);
    out.push(ex.contour.clone());
    out.extend(ex.holes.iter().cloned());
    out
}

/// `to_polygons(const ExPolygons&)`.
fn expolygons_to_polygons(src: &[ExPolygon]) -> Polygons {
    let mut out = Polygons::new();
    for ex in src {
        out.push(ex.contour.clone());
        out.extend(ex.holes.iter().cloned());
    }
    out
}

/// `generate_raft_base(object, support_params, slicing_params, top_contacts, interface_layers, base_interface_layers, base_layers, layer_storage)`.
///
/// Generates the raft layers and, when there is no raft, expands the 1st support
/// layer to improve support adhesion.
///
/// The `PrintObject` argument is decomposed into the three things upstream reads
/// from it: its config, whether it has a brim, and its first layer's `lslices`.
#[allow(clippy::too_many_arguments)]
pub fn generate_raft_base(
    object_config: &PrintObjectConfig,
    object_has_brim: bool,
    first_layer_lslices: &ExPolygons,
    support_params: &SupportParameters,
    slicing_params: &SlicingParameters,
    top_contacts: &[SupportGeneratorLayerId],
    interface_layers: &[SupportGeneratorLayerId],
    base_interface_layers: &[SupportGeneratorLayerId],
    base_layers: &[SupportGeneratorLayerId],
    layer_storage: &mut SupportGeneratorLayerStorage,
) -> Vec<SupportGeneratorLayerId> {
    // If there is a brim to be generated, calculate the trimming regions.
    let mut brim: Polygons = Polygons::new();
    if object_has_brim {
        // The object does not have a raft. Calculate the area covered by the brim.
        let brim_type = object_config.brim_type();
        let brim_outer = brim_type == BrimType::OuterOnly || brim_type == BrimType::OuterAndInner;
        let brim_inner = brim_type == BrimType::InnerOnly || brim_type == BrimType::OuterAndInner;
        // BBS: the raft and the brim share a pattern, so the brim can be
        // separated by the support raft.
        let brim_object_gap = scale_(object_config.brim_object_gap()) as f32;
        for ex in first_layer_lslices {
            if brim_outer && brim_inner {
                let grown = offset(&expolygon_to_polygons(ex), brim_object_gap);
                polygons_append(&mut brim, &grown);
            } else {
                if brim_outer {
                    let grown = offset_jt(
                        std::slice::from_ref(&ex.contour),
                        brim_object_gap,
                        JoinType::Round,
                        scale_(0.1),
                    );
                    polygons_append(&mut brim, &grown);
                } else {
                    brim.push(ex.contour.clone());
                }
                if brim_inner {
                    let mut holes = ex.holes.clone();
                    polygons_reverse(&mut holes);
                    let mut holes = shrink_jt(&holes, brim_object_gap, JoinType::Round, scale_(0.1));
                    polygons_reverse(&mut holes);
                    polygons_append(&mut brim, &holes);
                } else {
                    polygons_append(&mut brim, &ex.holes);
                }
            }
        }
        brim = union_(&brim);
    }

    // How much to inflate the support columns to be stable. This also applies to
    // the 1st layer if no raft layers are to be printed.
    let inflate_factor_fine = scale_(if slicing_params.raft_layers() > 1 {
        0.5
    } else {
        EPSILON
    }) as f32;
    let inflate_factor_1st_layer =
        (scale_(object_config.raft_first_layer_expansion()) as f32 - inflate_factor_fine).max(0.0);

    let mut contacts = top_contacts.first().copied();
    let mut interfaces = interface_layers.first().copied();
    let mut base_interfaces = base_interface_layers.first().copied();
    let mut columns_base = base_layers.first().copied();
    if let Some(id) = contacts {
        if layer_storage.get(id).print_z
            > slicing_params
                .first_print_layer_height
                .max(slicing_params.raft_contact_top_z)
                + EPSILON
        {
            // This is not the raft contact layer.
            contacts = None;
        }
    }
    for slot in [&mut interfaces, &mut base_interfaces, &mut columns_base] {
        if let Some(id) = *slot {
            if layer_storage.get(id).bottom_print_z() > slicing_params.raft_interface_top_z + EPSILON {
                // This is not the raft column base / interface layer.
                *slot = None;
            }
        }
    }

    let mut interface_polygons: Polygons = Polygons::new();
    for id in [contacts, interfaces, base_interfaces].into_iter().flatten() {
        let polys = &layer_storage.get(id).polygons;
        if !polys.is_empty() {
            let expanded = support_expand(polys, inflate_factor_fine);
            polygons_append(&mut interface_polygons, &expanded);
        }
    }

    let mut raft_layers: Vec<SupportGeneratorLayerId> = Vec::new();

    if slicing_params.raft_layers() > 1 {
        let mut base: Polygons = Polygons::new();
        let mut columns: Polygons = Polygons::new();
        let mut first_layer: Polygons = Polygons::new();
        if let Some(id) = columns_base {
            let cb = layer_storage.get(id);
            if cb.bottom_print_z() > slicing_params.raft_interface_top_z - EPSILON {
                // Classic supports with columns above the raft interface.
                base = cb.polygons.clone();
                columns = base.clone();
                if !interface_polygons.is_empty() {
                    // Trim the 1st layer columns with the inflated interface polygons.
                    columns = diff(&columns, &interface_polygons, ApplySafetyOffset::No);
                }
            } else {
                // Organic supports with a raft on the print bed.
                debug_assert!((cb.print_z - slicing_params.first_print_layer_height).abs() < EPSILON);
                first_layer = cb.polygons.clone();
            }
        }
        if !interface_polygons.is_empty() {
            // Merge the untrimmed columns base with the expanded raft interface,
            // for use as the support base and interface.
            let mut joined = base;
            joined.extend(interface_polygons.iter().cloned());
            base = union_(&joined);
        }
        // Do not add the raft contact layer, only the raft layers below it.
        // Insert the 1st layer.
        {
            let id = layer_storage.allocate(if slicing_params.base_raft_layers > 0 {
                SupportGeneratorLayerType::RaftBase
            } else {
                SupportGeneratorLayerType::RaftInterface
            });
            raft_layers.push(id);
            let mut joined = first_layer;
            joined.extend(base.iter().cloned());
            let unioned = union_(&joined);
            let polygons = if inflate_factor_1st_layer > 0. {
                expand(&unioned, inflate_factor_1st_layer)
            } else {
                unioned
            };
            let l = layer_storage.get_mut(id);
            l.print_z = slicing_params.first_print_layer_height;
            l.height = slicing_params.first_print_layer_height;
            l.bottom_z = 0.;
            l.polygons = polygons;
        }
        // Insert the base layers.
        for _ in 1..slicing_params.base_raft_layers {
            let print_z = layer_storage.get(*raft_layers.last().expect("non-empty")).print_z;
            let id = layer_storage.allocate(SupportGeneratorLayerType::RaftBase);
            raft_layers.push(id);
            let l = layer_storage.get_mut(id);
            l.print_z = print_z + slicing_params.base_raft_layer_height;
            l.height = slicing_params.base_raft_layer_height;
            l.bottom_z = print_z;
            l.polygons = base.clone();
        }
        // Insert the interface layers.
        for _ in 1..slicing_params.interface_raft_layers {
            let print_z = layer_storage.get(*raft_layers.last().expect("non-empty")).print_z;
            let id = layer_storage.allocate(SupportGeneratorLayerType::RaftInterface);
            raft_layers.push(id);
            let l = layer_storage.get_mut(id);
            l.print_z = print_z + slicing_params.interface_raft_layer_height;
            l.height = slicing_params.interface_raft_layer_height;
            l.bottom_z = print_z;
            l.polygons = interface_polygons.clone();
            // Upstream FIXME, preserved: `contact_polygons` is misused for the
            // support columns here, and `generate_support_toolpaths` reads it back.
            l.contact_polygons = Some(columns.clone());
        }
    } else {
        if let Some(id) = columns_base {
            // Expand the bases of the support columns in the 1st layer.
            //
            // BBS: if the first support layer intersects the object island it must
            // act like a brim unless in nobrim mode. `brim_object_gap` defaults to
            // 0, so it is no longer appropriate for the first support layer gap.
            let trimming = offset_jt(
                &expolygons_to_polygons(first_layer_lslices),
                scale_(support_params.gap_xy_first_layer) as f32,
                SUPPORT_SURFACES_JOIN_TYPE,
                SUPPORT_SURFACES_MITER_LIMIT,
            );
            let mut raft = layer_storage.get(id).polygons.clone();
            if inflate_factor_1st_layer as f64 > scaled_epsilon() {
                // Inflate in multiple steps to avoid leaking of the support 1st
                // layer through the object walls.
                let nsteps = 5.max(
                    (inflate_factor_1st_layer / support_params.first_layer_flow.scaled_width() as f32).ceil()
                        as i32,
                );
                let step = inflate_factor_1st_layer / nsteps as f32;
                for _ in 0..nsteps {
                    raft = diff(&expand(&raft, step), &trimming, ApplySafetyOffset::No);
                }
            } else {
                raft = diff(&raft, &trimming, ApplySafetyOffset::No);
            }
            layer_storage.get_mut(id).polygons = raft;
            if !interface_polygons.is_empty() {
                let trimmed = diff(
                    &layer_storage.get(id).polygons,
                    &interface_polygons,
                    ApplySafetyOffset::No,
                );
                layer_storage.get_mut(id).polygons = trimmed;
            }
        }
        if !brim.is_empty() {
            for id in [columns_base, contacts, interfaces, base_interfaces]
                .into_iter()
                .flatten()
            {
                let trimmed = diff(&layer_storage.get(id).polygons, &brim, ApplySafetyOffset::No);
                layer_storage.get_mut(id).polygons = trimmed;
            }
        }
    }

    raft_layers
}

// ---------------------------------------------------------------------------
// Fill helpers
// ---------------------------------------------------------------------------

/// `fill_expolygon_generate_paths(dst, expolygon, filler, fill_params, density, role, flow)`.
fn fill_expolygon_generate_paths<'a>(
    dst: &mut ExtrusionEntities,
    expolygon: ExPolygon,
    filler: &mut dyn Fill<'a>,
    fill_params: &FillParams<'a>,
    role: ExtrusionRole,
    flow: &Flow,
) {
    let surface = Surface::with_expolygon(SurfaceType::Internal, expolygon);
    debug_assert!(!fill_params.use_arachne);
    // Upstream catches `InfillFailedException` and emits nothing; the Rust
    // fillers do not throw, a failure surfaces as an empty polyline set.
    let polylines = filler.fill_surface(&surface, fill_params);
    extrusion_entities_append_paths(
        dst,
        polylines,
        role,
        flow.mm3_per_mm().unwrap_or(0.),
        flow.width(),
        flow.height(),
        true,
    );
}

/// `fill_expolygons_generate_paths(dst, expolygons, filler, fill_params, density, role, flow)`.
fn fill_expolygons_generate_paths_params<'a>(
    dst: &mut ExtrusionEntities,
    expolygons: ExPolygons,
    filler: &mut dyn Fill<'a>,
    fill_params: &FillParams<'a>,
    role: ExtrusionRole,
    flow: &Flow,
) {
    for expoly in expolygons {
        fill_expolygon_generate_paths(dst, expoly, filler, fill_params, role, flow);
    }
}

/// `fill_expolygons_generate_paths(dst, expolygons, filler, density, role, flow)`.
pub fn fill_expolygons_generate_paths(
    dst: &mut ExtrusionEntities,
    expolygons: ExPolygons,
    filler: &mut dyn Fill<'_>,
    density: f32,
    role: ExtrusionRole,
    flow: &Flow,
) {
    let fill_params = FillParams {
        density,
        dont_adjust: true,
        ..Default::default()
    };
    fill_expolygons_generate_paths_params(dst, expolygons, filler, &fill_params, role, flow);
}

/// `draw_perimeters(expoly, clip_length)`.
fn draw_perimeters(expoly: &ExPolygon, clip_length: f64) -> Polylines {
    let mut polylines = Polylines::with_capacity(expoly.holes.len() + 1);
    for i in 0..=expoly.holes.len() {
        let src = if i == 0 {
            &expoly.contour
        } else {
            &expoly.holes[i - 1]
        };
        if src.points.is_empty() {
            continue;
        }
        let mut pl = Polyline::from_points(src.points.clone());
        let first = pl.points[0];
        pl.points.push(first);
        if i > 0 {
            // It is a hole, reverse it so that all contours are CCW oriented.
            pl.reverse();
        }
        pl.clip_end(clip_length);
        polylines.push(pl);
    }
    polylines
}

// ---------------------------------------------------------------------------
// tree_supports_generate_paths
// ---------------------------------------------------------------------------

fn points_to_clipper(pts: &[Point]) -> Vec<slic3r_clipper::IntPoint> {
    pts.iter()
        .map(|p| slic3r_clipper::IntPoint::new(p.x, p.y))
        .collect()
}

/// `shrink_expolygon_with_contour_idx(expoly, delta, joinType, miterLimit, out)`.
///
/// Offsets the expolygon inside and annotates every output vertex with the index
/// of the source contour it came from (`Z = 0` for the outer contour, `Z = 1 +
/// hole index` for a hole, `Z = -1` at the intersection of two source contours).
/// Returns the number of expolygons collected (0 or 1).
fn shrink_expolygon_with_contour_idx(
    expoly: &ExPolygon,
    delta: f32,
    join_type: JoinType,
    miter_limit: f64,
    out: &mut Vec<ZPath>,
) -> i32 {
    debug_assert!(delta > 0.);
    fn append_paths_with_z(src: &[Vec<slic3r_clipper::IntPoint>], contour_idx: CoordT, dst: &mut Vec<ZPath>) {
        for contour in src {
            let mut tmp = ZPath::with_capacity(contour.len());
            for p in contour {
                tmp.push(slic3r_clipper::IntPointZ::new(p.x, p.y, contour_idx));
            }
            dst.push(tmp);
        }
    }

    // 1) Offset the outer contour.
    let mut contours: Vec<ZPath> = Vec::new();
    {
        let mut co = slic3r_clipper::ClipperOffset::<slic3r_clipper::IntPoint>::new();
        if join_type == JoinType::Round {
            co.arc_tolerance = miter_limit;
        } else {
            co.miter_limit = miter_limit;
        }
        co.shortest_edge_length = (delta * 0.005) as f64;
        co.add_path(
            &points_to_clipper(&expoly.contour.points),
            join_type,
            EndType::ClosedPolygon,
        );
        let mut contours_raw = Vec::new();
        if co.execute(&mut contours_raw, -(delta as f64)).is_err() || contours_raw.is_empty() {
            // No need to try to offset the holes.
            return 0;
        }
        append_paths_with_z(&contours_raw, 0, &mut contours);
    }

    if expoly.holes.is_empty() {
        // No need to subtract holes from the offsetted expolygon.
        out.append(&mut contours);
        return 1;
    }

    // 2) Offset the holes one by one, collect the offsetted holes.
    let mut holes: Vec<ZPath> = Vec::new();
    for (i, hole) in expoly.holes.iter().enumerate() {
        let mut co = slic3r_clipper::ClipperOffset::<slic3r_clipper::IntPoint>::new();
        if join_type == JoinType::Round {
            co.arc_tolerance = miter_limit;
        } else {
            co.miter_limit = miter_limit;
        }
        co.shortest_edge_length = (delta * 0.005) as f64;
        co.add_path(
            &points_to_clipper(&hole.points),
            join_type,
            EndType::ClosedPolygon,
        );
        let mut out2 = Vec::new();
        // `Execute` reorients the contours so that the outermost has a positive
        // area, so the output is CCW even though the input paths are CW; the
        // offset is applied after the reorientation, hence the reversed sign.
        if co.execute(&mut out2, delta as f64).is_err() {
            continue;
        }
        append_paths_with_z(&out2, 1 + i as CoordT, &mut holes);
    }

    // 3) Subtract the holes from the contours.
    if holes.is_empty() {
        // No hole remaining after an offset. Just copy the outer contour.
        out.append(&mut contours);
        return 1;
    }
    // Negative offset: the offsetted hole may intersect the outer contour.
    let mut clipper = slic3r_clipper::Clipper::<slic3r_clipper::IntPointZ>::new();
    clipper.set_z_fill_function(
        |_e1bot, _e1top, _e2bot, _e2top, pt: &mut slic3r_clipper::IntPointZ| {
            // Just mark the intersection.
            pt.z = -1;
        },
    );
    if clipper.add_paths(&contours, PolyType::Subject, true).is_err()
        || clipper.add_paths(&holes, PolyType::Clip, true).is_err()
    {
        return 0;
    }
    let mut output = Vec::new();
    let _ = clipper.execute(
        ClipType::Difference,
        &mut output,
        PolyFillType::NonZero,
        PolyFillType::NonZero,
    );
    if output.is_empty() {
        // The offsetted holes have eaten up the offsetted outer contour.
        return 0;
    }
    out.append(&mut output);
    1
}

/// `next_idx_modulo(i, container)`.
#[inline]
fn next_idx_modulo(i: usize, len: usize) -> usize {
    let j = i + 1;
    if j == len {
        0
    } else {
        j
    }
}

/// `ClipperLib_Z::Area(path)`.
fn zpath_area(path: &ZPath) -> f64 {
    if path.len() < 3 {
        return 0.;
    }
    let mut a = 0.0f64;
    let mut j = path.len() - 1;
    for i in 0..path.len() {
        a += (path[j].x as f64 + path[i].x as f64) * (path[j].y as f64 - path[i].y as f64);
        j = i;
    }
    -a * 0.5
}

/// `tree_supports_generate_paths(dst, polygons, flow, support_params)`.
///
/// Draws the branch walls of a tree support, adding a seam anchor cut from a
/// second, inward-offset loop so that the seam is hidden inside the branch.
pub fn tree_supports_generate_paths(
    dst: &mut ExtrusionEntities,
    polygons: &Polygons,
    flow: &Flow,
    support_params: &SupportParameters,
) {
    let spacing = flow.scaled_spacing() as f64;
    // Clip the sheath path so that the extruder does not land exactly on the
    // first point of the loop.
    let clip_length = spacing * 0.15;
    let anchor_length = spacing * 6.;
    let mut anchor_candidates: Vec<ZPath> = Vec::new();
    let scaled_eps = scaled_epsilon() as f32;
    for mut expoly in closing_ex_2(
        polygons,
        scaled_eps,
        scaled_eps + 0.5 * flow.scaled_width() as f32,
    ) {
        let mut eec: Option<ExtrusionEntityCollection> = None;
        let mut regions_to_draw_inner_wall: ExPolygons = vec![expoly.clone()];
        if support_params.tree_branch_diameter_double_wall_area_scaled > 0. {
            let area = expoly.area();
            if area > support_params.tree_branch_diameter_double_wall_area_scaled {
                let mut c = ExtrusionEntityCollection::default();
                // Don't reorder the internal / external loops of the same island,
                // always start with the internal loop.
                c.no_sort = true;
                // Make the tree branch stable by adding another perimeter.
                let level2 = offset2_ex(
                    std::slice::from_ref(&expoly),
                    -1.5 * flow.scaled_width() as f32,
                    0.5 * flow.scaled_width() as f32,
                    DEFAULT_JOIN_TYPE,
                    DEFAULT_MITER_LIMIT,
                );
                if !level2.is_empty() {
                    regions_to_draw_inner_wall = level2.clone();
                    extrusion_entities_append_paths(
                        &mut c.entities,
                        draw_perimeters(&expoly, clip_length),
                        ExtrusionRole::SupportMaterial,
                        flow.mm3_per_mm().unwrap_or(0.),
                        flow.width(),
                        flow.height(),
                        // Disable reversal of the path: always start with the
                        // anchor, always print CCW.
                        false,
                    );
                    expoly = level2[0].clone();
                    eec = Some(c);
                }
            }
        }
        let _ = &expoly;
        for expoly in &regions_to_draw_inner_wall {
            // Try to produce one more perimeter to place the seam anchor: first
            // generate a 2nd perimeter loop as a source of anchor candidates. The
            // candidate points are annotated with the index of the source contour,
            // or with -1 if they lie on an intersection.
            anchor_candidates.clear();
            shrink_expolygon_with_contour_idx(
                expoly,
                flow.scaled_width() as f32,
                DEFAULT_JOIN_TYPE,
                1.2,
                &mut anchor_candidates,
            );
            // Orient all contours CW.
            for path in &mut anchor_candidates {
                if zpath_area(path) > 0. {
                    path.reverse();
                }
            }

            // Draw the perimeters.
            let mut polylines = Polylines::with_capacity(expoly.holes.len() + 1);
            for idx_loop in 0..expoly.num_contours() {
                // Open the loop with a seam.
                let loop_ = expoly.contour_or_hole(idx_loop);
                if loop_.points.is_empty() {
                    continue;
                }
                let mut pl = Polyline::from_points(loop_.points.clone());
                // Orient all contours CW, because the anchor is added to the end
                // of the polyline while we want to start the loop with the anchor.
                if idx_loop == 0 {
                    // It is an outer contour.
                    pl.reverse();
                }
                let first = pl.points[0];
                pl.points.push(first);
                pl.clip_end(clip_length);
                if pl.points.len() < 2 {
                    continue;
                }
                // Find the foot of the seam point on `anchor_candidates`. Only
                // pick an anchor point that was created by offsetting the source
                // contour.
                let mut closest_contour: Option<usize> = None;
                let mut closest_point = (0.0f64, 0.0f64);
                let mut closest_point_idx: usize = 0;
                let mut closest_point_t = 0.0f64;
                let mut d2min = f64::MAX;
                let seam_pt = {
                    let p = *pl.points.last().expect("checked len >= 2");
                    (p.x as f64, p.y as f64)
                };
                let idx_loop_z = idx_loop as CoordT;
                for (ipath, path) in anchor_candidates.iter().enumerate() {
                    for i in 0..path.len() {
                        let j = next_idx_modulo(i, path.len());
                        if path[i].z == idx_loop_z || path[j].z == idx_loop_z {
                            let pi = (path[i].x as f64, path[i].y as f64);
                            let pj = (path[j].x as f64, path[j].y as f64);
                            let v = (pj.0 - pi.0, pj.1 - pi.1);
                            let w = (seam_pt.0 - pi.0, seam_pt.1 - pi.1);
                            let l2 = v.0 * v.0 + v.1 * v.1;
                            let t = if l2 == 0. {
                                0.
                            } else {
                                ((v.0 * w.0 + v.1 * w.1) / l2).clamp(0., 1.)
                            };
                            if (path[i].z == idx_loop_z || t > EPSILON)
                                && (path[j].z == idx_loop_z || t < 1. - EPSILON)
                            {
                                let fp = (pi.0 + v.0 * t, pi.1 + v.1 * t);
                                let d2 = (fp.0 - seam_pt.0).powi(2) + (fp.1 - seam_pt.1).powi(2);
                                if d2 < d2min {
                                    d2min = d2;
                                    closest_contour = Some(ipath);
                                    closest_point = fp;
                                    closest_point_idx = i;
                                    closest_point_t = t;
                                }
                            }
                        }
                    }
                }
                if d2min < (flow.scaled_width() as f64 * 3.).powi(2) {
                    // Try to cut an anchor from the closest contour. Both the
                    // contour and `pl` are CW oriented.
                    pl.points
                        .push(Point::new(closest_point.0 as CoordT, closest_point.1 as CoordT));
                    let path = &anchor_candidates[closest_contour.expect("d2min was updated")];
                    let mut remaining_length = anchor_length
                        - ((seam_pt.0 - closest_point.0).powi(2) + (seam_pt.1 - closest_point.1).powi(2))
                            .sqrt();
                    let mut i = closest_point_idx;
                    let mut j = next_idx_modulo(i, path.len());
                    let mut pi;
                    let mut pj = (path[j].x as f64, path[j].y as f64);
                    let pi0 = (path[i].x as f64, path[i].y as f64);
                    let mut v = (pj.0 - pi0.0, pj.1 - pi0.1);
                    let mut l = (v.0 * v.0 + v.1 * v.1).sqrt();
                    if remaining_length < (1. - closest_point_t) * l {
                        // Just trim the current line.
                        pl.points.push(Point::new(
                            (closest_point.0 + v.0 * (remaining_length / l)) as CoordT,
                            (closest_point.1 + v.1 * (remaining_length / l)) as CoordT,
                        ));
                    } else {
                        // Take the rest of the current line, continue with the others.
                        pl.points.push(Point::new(path[j].x, path[j].y));
                        pi = pj;
                        i = j;
                        while path[i].z == idx_loop_z && remaining_length > 0. {
                            j = next_idx_modulo(i, path.len());
                            pj = (path[j].x as f64, path[j].y as f64);
                            v = (pj.0 - pi.0, pj.1 - pi.1);
                            l = (v.0 * v.0 + v.1 * v.1).sqrt();
                            if i == closest_point_idx {
                                // Back at the first segment; most likely this
                                // should not happen and we may end the anchor.
                                break;
                            }
                            if remaining_length <= l {
                                pl.points.push(Point::new(
                                    (pi.0 + v.0 * (remaining_length / l)) as CoordT,
                                    (pi.1 + v.1 * (remaining_length / l)) as CoordT,
                                ));
                                break;
                            }
                            pl.points.push(Point::new(path[j].x, path[j].y));
                            remaining_length -= l;
                            i = j;
                            pi = pj;
                        }
                    }
                }
                // Start with the anchor.
                pl.reverse();
                polylines.push(pl);
            }

            let out = match eec.as_mut() {
                Some(c) => &mut c.entities,
                None => &mut *dst,
            };
            extrusion_entities_append_paths(
                out,
                polylines,
                ExtrusionRole::SupportMaterial,
                flow.mm3_per_mm().unwrap_or(0.),
                flow.width(),
                flow.height(),
                false,
            );
        }
        if let Some(mut c) = eec {
            c.entities.reverse();
            dst.push(ExtrusionEntity::Collection(c));
        }
    }
}

/// `fill_expolygons_with_sheath_generate_paths(dst, polygons, filler, density, role, flow, support_params, with_sheath, no_sort)`.
#[allow(clippy::too_many_arguments)]
pub fn fill_expolygons_with_sheath_generate_paths(
    dst: &mut ExtrusionEntities,
    polygons: &Polygons,
    filler: &mut dyn Fill<'_>,
    density: f32,
    role: ExtrusionRole,
    flow: &Flow,
    support_params: &SupportParameters,
    with_sheath: bool,
    no_sort: bool,
) {
    if polygons.is_empty() {
        return;
    }
    let scaled_eps = scaled_epsilon() as f32;
    if with_sheath {
        if density == 0. {
            tree_supports_generate_paths(dst, polygons, flow, support_params);
            return;
        }
    } else {
        fill_expolygons_generate_paths(
            dst,
            closing_ex_1(polygons, scaled_eps),
            filler,
            density,
            role,
            flow,
        );
        return;
    }

    let fill_params = FillParams {
        density,
        dont_adjust: true,
        ..Default::default()
    };

    let spacing = flow.scaled_spacing() as f64;
    // Clip the sheath path so that the extruder does not land exactly on the
    // first point of the loop.
    let clip_length = spacing * 0.15;

    for expoly in closing_ex_2(
        polygons,
        scaled_eps,
        scaled_eps + 0.5 * flow.scaled_width() as f32,
    ) {
        // Don't reorder the skirt and its infills.
        let mut eec = if no_sort {
            let mut c = ExtrusionEntityCollection::default();
            c.no_sort = true;
            Some(c)
        } else {
            None
        };
        {
            let out = match eec.as_mut() {
                Some(c) => &mut c.entities,
                None => &mut *dst,
            };
            extrusion_entities_append_paths(
                out,
                draw_perimeters(&expoly, clip_length),
                ExtrusionRole::SupportMaterial,
                flow.mm3_per_mm().unwrap_or(0.),
                flow.width(),
                flow.height(),
                true,
            );
            // Fill in the rest.
            fill_expolygons_generate_paths_params(
                out,
                offset_ex(&expoly, (-0.4 * spacing) as f32),
                filler,
                &fill_params,
                role,
                flow,
            );
        }
        if let Some(c) = eec {
            if !c.entities.is_empty() {
                dst.push(ExtrusionEntity::Collection(c));
            }
        }
    }
}

// ---------------------------------------------------------------------------
// SupportGeneratorLayerExtruded
// ---------------------------------------------------------------------------

/// `struct SupportGeneratorLayerExtruded`: a support layer, partially processed.
#[derive(Default)]
pub struct SupportGeneratorLayerExtruded {
    /// The source layer. It carries the height and extrusion type (bridging /
    /// non-bridging, extrusion height).
    pub layer: Option<SupportGeneratorLayerId>,
    /// Collected extrusions. They are exported sorted by the bottom height.
    pub extrusions: ExtrusionEntities,
    /// If the extrusions are non-empty, this may hold the rest of the area yet to
    /// be filled by additional support. Useful mainly for the loop interfaces,
    /// which are generated before the zig-zag infills.
    polygons_to_extrude: Option<Polygons>,
}

impl SupportGeneratorLayerExtruded {
    /// `SupportGeneratorLayerExtruded::empty()`.
    pub fn empty(&self, storage: &SupportGeneratorLayerStorage) -> bool {
        match self.layer {
            None => true,
            Some(id) => storage.get(id).polygons.is_empty(),
        }
    }

    /// `SupportGeneratorLayerExtruded::set_polygons_to_extrude()`.
    pub fn set_polygons_to_extrude(&mut self, polygons: Polygons) {
        self.polygons_to_extrude = Some(polygons);
    }

    /// `SupportGeneratorLayerExtruded::polygons_to_extrude()`.
    pub fn polygons_to_extrude<'a>(&'a self, storage: &'a SupportGeneratorLayerStorage) -> &'a Polygons {
        match &self.polygons_to_extrude {
            Some(p) => p,
            None => {
                &storage
                    .get(self.layer.expect("polygons_to_extrude on an empty layer"))
                    .polygons
            }
        }
    }

    /// `SupportGeneratorLayerExtruded::could_merge(other)`.
    pub fn could_merge(&self, other: &Self, storage: &SupportGeneratorLayerStorage) -> bool {
        if self.empty(storage) || other.empty(storage) {
            return false;
        }
        let a = storage.get(self.layer.expect("non-empty"));
        let b = storage.get(other.layer.expect("non-empty"));
        (a.height - b.height).abs() < EPSILON && a.bridging == b.bridging
    }

    /// `SupportGeneratorLayerExtruded::merge(other)`: merge the regions, perform
    /// a boolean union over the merged polygons.
    pub fn merge(&mut self, other: &mut Self, storage: &mut SupportGeneratorLayerStorage) {
        debug_assert!(self.could_merge(other, storage));
        let self_id = self.layer.expect("could_merge implies a layer");
        let other_id = other.layer.expect("could_merge implies a layer");
        // 1) Merge the rest polygons to extrude, if there are any.
        if let Some(other_ptx) = other.polygons_to_extrude.take() {
            if self.polygons_to_extrude.is_none() {
                // This layer has no extrusions generated yet if it has no
                // `polygons_to_extrude` (its area to extrude was not reduced yet).
                debug_assert!(self.extrusions.is_empty());
                self.polygons_to_extrude = Some(storage.get(self_id).polygons.clone());
            }
            let mut acc = self.polygons_to_extrude.take().expect("just set");
            acc.extend(other_ptx);
            self.polygons_to_extrude = Some(union_safety_offset(&acc));
        } else if self.polygons_to_extrude.is_some() {
            // The other layer has no extrusions generated yet.
            debug_assert!(other.extrusions.is_empty());
            let mut acc = self.polygons_to_extrude.take().expect("checked is_some");
            acc.extend(storage.get(other_id).polygons.iter().cloned());
            self.polygons_to_extrude = Some(union_safety_offset(&acc));
        }
        // 2) Merge the extrusions.
        self.extrusions.append(&mut other.extrusions);
        // 3) Merge the infill polygons.
        let other_polys = std::mem::take(&mut storage.get_mut(other_id).polygons);
        let mut acc = std::mem::take(&mut storage.get_mut(self_id).polygons);
        acc.extend(other_polys);
        storage.get_mut(self_id).polygons = union_safety_offset(&acc);
    }

    /// `SupportGeneratorLayerExtruded::polygons_append(dst)`.
    pub fn polygons_append_to(&self, dst: &mut Polygons, storage: &SupportGeneratorLayerStorage) {
        if let Some(id) = self.layer {
            let polys = &storage.get(id).polygons;
            if !polys.is_empty() {
                polygons_append(dst, polys);
            }
        }
    }

    /// The move-assignment `operator=`: take `other`'s layer, extrusions and
    /// pending polygons, leaving `other` empty.
    fn take_from(&mut self, other: &mut Self) {
        self.layer = other.layer.take();
        self.extrusions = std::mem::take(&mut other.extrusions);
        self.polygons_to_extrude = other.polygons_to_extrude.take();
    }
}

// ---------------------------------------------------------------------------
// LoopInterfaceProcessor
// ---------------------------------------------------------------------------

/// `struct LoopInterfaceProcessor`.
pub struct LoopInterfaceProcessor {
    pub n_contact_loops: i32,
    pub circle_radius: CoordF,
    pub circle_distance: CoordF,
    /// Shape of the top contact area: a hexagon of radius `circle_radius`.
    pub circle: Polygon,
}

impl LoopInterfaceProcessor {
    /// `LoopInterfaceProcessor(coordf_t circle_r)`.
    pub fn new(circle_r: CoordF) -> Self {
        let mut points = Points::with_capacity(6);
        for i in 0..6 {
            let angle = i as f64 * std::f64::consts::PI / 3.;
            points.push(Point::new(
                (circle_r * angle.cos()) as CoordT,
                (circle_r * angle.sin()) as CoordT,
            ));
        }
        Self {
            n_contact_loops: 0,
            circle_radius: circle_r,
            circle_distance: circle_r * 3.,
            circle: Polygon::from_points(points),
        }
    }

    /// `LoopInterfaceProcessor::generate(top_contact_layer, interface_flow_src)`.
    ///
    /// Generates the loop contacts at the top contact layer and trims that
    /// layer's polygons with the areas covered by the loops.
    pub fn generate(
        &self,
        top_contact_layer: &mut SupportGeneratorLayerExtruded,
        interface_flow_src: &Flow,
        storage: &mut SupportGeneratorLayerStorage,
    ) {
        if self.n_contact_loops == 0 || top_contact_layer.empty(storage) {
            return;
        }
        let layer_id = top_contact_layer.layer.expect("non-empty");
        let flow = match interface_flow_src.with_height(storage.get(layer_id).height as f32) {
            Ok(f) => f,
            Err(_) => return,
        };

        let overhang_polygons = storage
            .get_mut(layer_id)
            .overhang_polygons
            .take()
            .unwrap_or_default();

        // Generate the outermost loop: find the centerline of the external loop
        // (or of any other kind of extrusion, should the loop be skipped).
        let top_contact_expolygons = offset_ex(
            &union_ex(&storage.get(layer_id).polygons),
            -0.5 * flow.scaled_width() as f32,
        );

        let loops0: Polygons = {
            // Only consider the loops facing the overhang.
            let mut external_loops: Polygons = Polygons::new();
            // Holes in the external loops.
            let mut circles: Polygons = Polygons::new();
            let overhang_with_margin =
                offset(&union_ex(&overhang_polygons), 0.5 * flow.scaled_width() as f32);
            for it_contact_expoly in &top_contact_expolygons {
                // Store the circle centers placed for an expolygon so that no two
                // are closer than `circle_distance`.
                //
                // Upstream uses a `ClosestPointInRadiusLookup` grid keyed by the
                // circle centers; the linear scan below reaches the same
                // acceptance decision because that lookup is exact within its
                // radius, only slower on very long contours.
                let mut circle_centers: Points = Points::new();
                let mut center_last = Point::new(0, 0);
                for i_contour in 0..=it_contact_expoly.holes.len() {
                    let contour = if i_contour == 0 {
                        &it_contact_expoly.contour
                    } else {
                        &it_contact_expoly.holes[i_contour - 1]
                    };
                    if contour.points.is_empty() {
                        continue;
                    }
                    let mut seg_current_pt: Option<usize> = None;
                    let mut seg_current_t: CoordF = 0.;
                    if intersection_pl(&vec![contour.split_at_first_point()], &overhang_with_margin)
                        .is_empty()
                    {
                        continue;
                    }
                    // The contour is below the overhang at least to some extent.
                    //
                    // Upstream FIXME, preserved: ideally one would place the
                    // circles below the overhang only.
                    if circle_centers.is_empty() {
                        // Place the first circle.
                        seg_current_pt = Some(0);
                        seg_current_t = 0.;
                        center_last = contour.points[0];
                        circle_centers.push(center_last);
                    }
                    let mut idx = 1usize;
                    while idx < contour.points.len() {
                        // Is it possible to place a circle on this segment? Is it
                        // not too close to a circle already placed on this contour?
                        let p1 = contour.points[idx - 1];
                        let p2 = contour.points[idx];
                        // Intersection of the ray (p1, p2) with a circle placed at
                        // `center_last` with a radius of `circle_distance`.
                        let v_seg = (p2.x as f64 - p1.x as f64, p2.y as f64 - p1.y as f64);
                        let v_cntr = ((p1.x - center_last.x) as f64, (p1.y - center_last.y) as f64);
                        let a = v_seg.0 * v_seg.0 + v_seg.1 * v_seg.1;
                        let b = 2. * (v_seg.0 * v_cntr.0 + v_seg.1 * v_cntr.1);
                        let c = v_cntr.0 * v_cntr.0 + v_cntr.1 * v_cntr.1
                            - self.circle_distance * self.circle_distance;
                        let disc = b * b - 4. * a * c;
                        if disc > 0. {
                            // The circle intersects the ray. Avoid the parts of
                            // the segment inside the circle.
                            let t1 = (-b - disc.sqrt()) / (2. * a);
                            let t2 = (-b + disc.sqrt()) / (2. * a);
                            let t0 = if seg_current_pt == Some(idx - 1) {
                                seg_current_t
                            } else {
                                0.
                            };
                            // Take the lowest t in <t0, 1.>, excluding <t1, t2>.
                            let t = if t0 <= t1 {
                                t0
                            } else if t2 <= 1. {
                                t2
                            } else {
                                // Try the following segment.
                                seg_current_pt = None;
                                idx += 1;
                                continue;
                            };
                            seg_current_pt = Some(idx - 1);
                            seg_current_t = t;
                            center_last =
                                Point::new(p1.x + (v_seg.0 * t) as CoordT, p1.y + (v_seg.1 * t) as CoordT);
                            // It has been verified that the new point is far
                            // enough from `center_last`; ensure that it is far
                            // enough from all the centers.
                            let too_close = circle_centers.iter().any(|cc| {
                                let dx = (cc.x - center_last.x) as f64;
                                let dy = (cc.y - center_last.y) as f64;
                                (dx * dx + dy * dy).sqrt() < self.circle_distance - scaled_epsilon()
                            });
                            if too_close {
                                // Upstream re-tests the same segment (`--it; continue;`).
                                continue;
                            }
                        } else {
                            // All of the segment is outside the circle. Take the
                            // first point.
                            seg_current_pt = Some(idx - 1);
                            seg_current_t = 0.;
                            center_last = p1;
                        }
                        // Place the circle.
                        circle_centers.push(center_last);
                        idx += 1;
                    }
                    external_loops.push(contour.clone());
                    for center in &circle_centers {
                        let mut c = self.circle.clone();
                        c.translate(*center);
                        circles.push(c);
                    }
                }
            }
            // Apply a pattern to the external loops.
            diff(&external_loops, &circles, ApplySafetyOffset::No)
        };

        let mut loop_lines: Polylines = {
            // Make more loops.
            let mut loop_polygons = loops0.clone();
            for i in 1..self.n_contact_loops {
                let more = opening(
                    &loops0,
                    i as f32 * flow.scaled_spacing() as f32 + 0.5 * flow.scaled_spacing() as f32,
                    0.5 * flow.scaled_spacing() as f32,
                    DEFAULT_JOIN_TYPE,
                    DEFAULT_MITER_LIMIT,
                );
                polygons_append(&mut loop_polygons, &more);
            }
            // Clip such loops to the side oriented towards the object. Collect the
            // split points so that they can be recognized after the clipping; at
            // the split points the clipped pieces are stitched back together.
            let mut lines = Polylines::with_capacity(loop_polygons.len());
            let mut map_split_points: HashMap<Point, i32> = HashMap::new();
            for p in &loop_polygons {
                if p.points.is_empty() {
                    continue;
                }
                map_split_points.insert(*p.first_point(), -1);
                lines.push(p.split_at_first_point());
            }
            lines = intersection_pl(
                &lines,
                &expand(&overhang_polygons, scale_(SUPPORT_MATERIAL_MARGIN) as f32),
            );
            // Because a closed loop has been split into a line, `lines` may contain
            // continuous segments split into 2 pieces. Try to connect them.
            let mut i_line = 0usize;
            while i_line < lines.len() {
                if lines[i_line].points.is_empty() {
                    i_line += 1;
                    continue;
                }
                let first = *lines[i_line].first_point();
                let last = *lines[i_line].last_point();
                if let Some(slot) = map_split_points.get(&first).copied() {
                    // This is a stitching point. If `slot == -2`, multiple source
                    // polygons likely intersected at this point.
                    debug_assert_ne!(slot, -2);
                    if slot < 0 {
                        map_split_points.insert(first, i_line as i32);
                    } else {
                        let polyline = std::mem::take(&mut lines[i_line]);
                        let dst = slot as usize;
                        if *lines[dst].first_point() == first {
                            lines[dst].reverse();
                        }
                        lines[dst].append_slice(&polyline.points);
                        map_split_points.insert(first, -2);
                    }
                    i_line += 1;
                    continue;
                }
                if let Some(slot) = map_split_points.get(&last).copied() {
                    debug_assert_ne!(slot, -2);
                    if slot < 0 {
                        map_split_points.insert(last, i_line as i32);
                    } else {
                        let mut polyline = std::mem::take(&mut lines[i_line]);
                        let dst = slot as usize;
                        if *lines[dst].first_point() == last {
                            lines[dst].reverse();
                        }
                        polyline.reverse();
                        lines[dst].append_slice(&polyline.points);
                        map_split_points.insert(last, -2);
                    }
                }
                i_line += 1;
            }
            // Remove empty lines.
            remove_degenerate(&mut lines);
            lines
        };

        // Add the contact infill area to the interface area. Growing the loops by
        // `circle_radius` ensures that no tiny extrusions are left inside the
        // circles; it does create a very large gap between the loops and the
        // contact infill polygons, so maybe another solution should be found to
        // achieve both goals. The trimmed polygons are stored separately so that
        // the original infill area remains intact for "modulate by layer thickness".
        let loop_offset = if loop_lines.is_empty() {
            Polygons::new()
        } else {
            offset_polylines(
                &loop_lines,
                (self.circle_radius * 1.1) as f32,
                DEFAULT_LINE_JOIN_TYPE,
                DEFAULT_LINE_MITER_LIMIT,
                DEFAULT_END_TYPE,
            )
        };
        let trimmed = diff(
            &storage.get(layer_id).polygons,
            &loop_offset,
            ApplySafetyOffset::No,
        );
        top_contact_layer.set_polygons_to_extrude(trimmed);

        // Transform the loops into `ExtrusionPath` objects.
        extrusion_entities_append_paths(
            &mut top_contact_layer.extrusions,
            std::mem::take(&mut loop_lines),
            ExtrusionRole::SupportMaterialInterface,
            flow.mm3_per_mm().unwrap_or(0.),
            flow.width(),
            flow.height(),
            true,
        );
    }
}

// ---------------------------------------------------------------------------
// modulate_extrusion_by_overlapping_layers
// ---------------------------------------------------------------------------

/// One entry of `std::vector<ExtrusionPathFragment>`.
#[derive(Clone)]
struct ExtrusionPathFragment {
    polylines: Polylines,
    mm3_per_mm: f64,
    width: f32,
    height: f32,
}

/// `modulate_extrusion_by_overlapping_layers(extrusions_in_out, this_layer, overlapping_layers)`.
///
/// A bottom interface layer over an object is extruded in thin air and therefore
/// with a bridging flow, so as not to shrink excessively (the die swell effect).
/// The bottom interface spots are expanded a bit to anchor the thread; the
/// expanded regions may overlap other bottom interface layers and cause
/// over-extrusion. This modulates the extrusion height where the extrusions
/// overlap layers whose `print_z` lies inside this layer's slab.
fn modulate_extrusion_by_overlapping_layers(
    extrusions_in_out: &mut ExtrusionEntities,
    this_layer: &SupportGeneratorLayer,
    overlapping_layers: &[SupportGeneratorLayer],
) {
    let n_overlapping_layers = overlapping_layers.len();
    if n_overlapping_layers == 0 || extrusions_in_out.is_empty() {
        // The extrusions do not overlap with any other extrusion.
        return;
    }

    // Get the initial extrusion parameters.
    let (extrusion_role, extrusion_width, template_mm3_per_mm, template_height) = match &extrusions_in_out[0]
    {
        ExtrusionEntity::Path(p) => (p.role(), p.width, p.mm3_per_mm, p.height),
        // Upstream asserts that the first entity is an `ExtrusionPath`.
        _ => return,
    };

    // Split the extrusions by the overlapping layers, reducing their extrusion
    // rate. The last path fragment is from `this_layer`.
    let mut path_fragments: Vec<ExtrusionPathFragment> = vec![
        ExtrusionPathFragment {
            polylines: Polylines::new(),
            mm3_per_mm: template_mm3_per_mm,
            width: extrusion_width,
            height: template_height,
        };
        n_overlapping_layers + 1
    ];

    // End points of the original paths.
    let mut path_ends: Vec<(Point, Point)> = Vec::new();
    // Collect the paths of `this_layer`.
    {
        let src = std::mem::take(extrusions_in_out);
        let polylines = &mut path_fragments[n_overlapping_layers].polylines;
        for ee in src {
            if let ExtrusionEntity::Path(p) = ee {
                let pl = p.polyline;
                if pl.points.is_empty() {
                    continue;
                }
                path_ends.push((pl.points[0], *pl.points.last().expect("non-empty")));
                polylines.push(pl);
            }
        }
    }

    // Fragment the path segments by the overlapping layers. The overlapping
    // layers are sorted by an increasing `print_z`; trim by the highest first.
    for i_overlapping_layer in (0..n_overlapping_layers).rev() {
        let overlapping_layer = &overlapping_layers[i_overlapping_layer];
        let polygons_trimming = offset(
            &union_ex(&overlapping_layer.polygons),
            scale_(0.5 * extrusion_width as f64) as f32,
        );
        let last = n_overlapping_layers;
        let kept = intersection_pl(&path_fragments[last].polylines, &polygons_trimming);
        let rest = diff_pl(&path_fragments[last].polylines, &polygons_trimming);
        path_fragments[last].polylines = rest;
        let frag = &mut path_fragments[i_overlapping_layer];
        frag.polylines = kept;
        // Adjust the extrusion parameters for a reduced layer height and a
        // non-bridging flow (nozzle_dmr = -1, it does not matter).
        debug_assert!(this_layer.print_z > overlapping_layer.print_z);
        frag.height = (this_layer.print_z - overlapping_layer.print_z) as f32;
        frag.mm3_per_mm = Flow::new_raw(
            frag.width,
            frag.height,
            Flow::rounded_rectangle_extrusion_spacing(frag.width, frag.height).unwrap_or(frag.width),
            -1.,
            false,
        )
        .mm3_per_mm()
        .unwrap_or(0.);
    }

    // Chain the split segments using a nearly exact end point match, maintaining
    // the order of the segments. Upstream uses a `ClosestPointInRadiusLookup`
    // with a radius of 7 scaled units; the linear scan here makes the same
    // decision because it picks the same nearest end point within that radius.
    const SEARCH_RADIUS: CoordT = 7;
    let search_radius2 = (SEARCH_RADIUS * SEARCH_RADIUS) as f64;

    for (pt_start, pt_end) in path_ends {
        let mut pt_current = pt_start;
        let mut multipath = ExtrusionMultiPath::new();
        loop {
            // Find the closest fragment end point to `pt_current`.
            let mut best: Option<(usize, usize, bool)> = None;
            let mut best_d2 = f64::MAX;
            for (li, frag) in path_fragments.iter().enumerate() {
                for (pi, pl) in frag.polylines.iter().enumerate() {
                    if pl.points.len() < 2 {
                        continue;
                    }
                    for (is_start, p) in [
                        (true, pl.points[0]),
                        (false, *pl.points.last().expect("len >= 2")),
                    ] {
                        let d2 =
                            ((p.x - pt_current.x) as f64).powi(2) + ((p.y - pt_current.y) as f64).powi(2);
                        if d2 <= search_radius2 && d2 < best_d2 {
                            best_d2 = d2;
                            best = Some((li, pi, is_start));
                        }
                    }
                }
            }
            let Some((li, pi, is_start)) = best else {
                // No new fragment connecting to `pt_current` was found: end of path.
                break;
            };
            let frag_height = path_fragments[li].height;
            let frag_mm3 = path_fragments[li].mm3_per_mm;
            let frag_width = path_fragments[li].width;
            // Is the current path compatible with this fragment?
            let need_new_path = match multipath.paths.last() {
                None => true,
                Some(p) => p.height != frag_height || p.mm3_per_mm != frag_mm3,
            };
            if need_new_path {
                multipath.paths.push(ExtrusionPath::new(
                    extrusion_role,
                    frag_mm3,
                    frag_width,
                    frag_height,
                ));
            }
            let mut frag_polyline = std::mem::take(&mut path_fragments[li].polylines[pi]);
            // The Clipper library may flip the order of the clipped polylines
            // arbitrarily. Reverse the source polyline if connecting to its end.
            if !is_start {
                frag_polyline.reverse();
            }
            // Enforce an exact overlap of the end points of successive fragments.
            frag_polyline.points[0] = pt_current;
            let path = multipath.paths.last_mut().expect("just pushed or existing");
            // Don't repeat the first point.
            if !path.polyline.points.is_empty() {
                path.polyline.points.pop();
            }
            path.polyline.points.extend(frag_polyline.points);
            pt_current = *path
                .polyline
                .points
                .last()
                .expect("appended a non-empty fragment");
            if pt_current == pt_end {
                break;
            }
        }
        if !multipath.paths.is_empty() {
            if multipath.paths.len() == 1 {
                // This path was not fragmented.
                extrusions_in_out.push(ExtrusionEntity::Path(
                    multipath.paths.into_iter().next().expect("len 1"),
                ));
            } else {
                // This path was fragmented. Copy the collection as a whole object
                // so that the order inside the collection is not changed during
                // the chaining of `extrusions_in_out`.
                extrusions_in_out.push(ExtrusionEntity::MultiPath(multipath));
            }
        }
    }
    // If there are any non-consumed fragments, add them separately.
    //
    // Upstream FIXME, preserved: this shall not happen if Clipper works as
    // expected and all paths split into fragments could be re-connected.
    for frag in &mut path_fragments {
        let pls = std::mem::take(&mut frag.polylines);
        extrusion_entities_append_paths(
            extrusions_in_out,
            pls,
            extrusion_role,
            frag.mm3_per_mm,
            frag.width,
            frag.height,
            true,
        );
    }
}

/// `support_types_interface`: support layer types covered by some form of dense
/// interface.
const SUPPORT_TYPES_INTERFACE: [SupportGeneratorLayerType; 5] = [
    SupportGeneratorLayerType::RaftInterface,
    SupportGeneratorLayerType::BottomContact,
    SupportGeneratorLayerType::BottomInterface,
    SupportGeneratorLayerType::TopContact,
    SupportGeneratorLayerType::TopInterface,
];

// ---------------------------------------------------------------------------
// generate_support_layers
// ---------------------------------------------------------------------------

/// One `PrintObject::add_support_layer` call, produced by
/// [`generate_support_layers`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SupportLayerSpec {
    pub id: usize,
    pub interface_id: usize,
    pub height: CoordF,
    pub print_z: CoordF,
}

/// `generate_support_layers(object, raft_layers, bottom_contacts, top_contacts, intermediate_layers, interface_layers, base_interface_layers)`.
///
/// Collects every generator layer, deduplicates and sorts them, snaps nearly
/// equal `print_z` values together, and returns the sorted layer list plus the
/// `SupportLayer`s the caller must install into the `PrintObject`.
///
/// Upstream writes the support layers into the object as it goes; here it returns
/// the specs so that the caller (which owns the `PrintObject`) installs them,
/// keeping this module free of a `PrintObject` dependency.
#[allow(clippy::type_complexity)]
pub fn generate_support_layers(
    raft_layers: &[SupportGeneratorLayerId],
    bottom_contacts: &[SupportGeneratorLayerId],
    top_contacts: &[SupportGeneratorLayerId],
    intermediate_layers: &[SupportGeneratorLayerId],
    interface_layers: &[SupportGeneratorLayerId],
    base_interface_layers: &[SupportGeneratorLayerId],
    storage: &mut SupportGeneratorLayerStorage,
) -> (Vec<SupportGeneratorLayerId>, Vec<SupportLayerSpec>) {
    let mut layers_sorted: Vec<SupportGeneratorLayerId> = Vec::with_capacity(
        raft_layers.len()
            + bottom_contacts.len()
            + top_contacts.len()
            + intermediate_layers.len()
            + interface_layers.len()
            + base_interface_layers.len(),
    );
    for src in [
        raft_layers,
        bottom_contacts,
        top_contacts,
        intermediate_layers,
        interface_layers,
        base_interface_layers,
    ] {
        layers_sorted.extend_from_slice(src);
    }
    // Remove duplicated layers. Upstream sorts by pointer value and `unique`s;
    // sorting by id is the same relation over the arena.
    layers_sorted.sort_unstable();
    layers_sorted.dedup();

    // Sort the layers lexicographically by a rising print_z and a decreasing
    // height. Upstream is the unstable `std::sort` here
    // (SupportCommon.cpp:1345); see `sort_layers_slot_order`.
    sort_layers_slot_order(&mut layers_sorted, storage);

    let mut specs: Vec<SupportLayerSpec> = Vec::new();
    let mut layer_id = 0usize;
    let mut layer_id_interface = 0usize;
    let mut i = 0usize;
    while i < layers_sorted.len() {
        // Find the last layer with roughly the same print_z and the minimum layer
        // height of all of them. Due to floating point inaccuracies the print_z
        // may differ even where in theory it should not.
        let zmax = storage.get(layers_sorted[i]).print_z + EPSILON;
        let mut j = i + 1;
        while j < layers_sorted.len() && storage.get(layers_sorted[j]).print_z <= zmax {
            j += 1;
        }
        // Assign an average print_z to the set of layers with nearly equal print_z.
        let zavg = 0.5 * (storage.get(layers_sorted[i]).print_z + storage.get(layers_sorted[j - 1]).print_z);
        let mut height_min = storage.get(layers_sorted[i]).height;
        let mut empty = true;
        // For snug supports, layers where the direction of the support interface
        // shall change are accounted for.
        let mut num_interfaces = 0usize;
        let mut num_top_contacts = 0usize;
        let mut top_contact_bottom_z = 0.0f64;
        for id in layers_sorted.iter().take(j).skip(i) {
            let layer = storage.get_mut(*id);
            if !layer.polygons.is_empty() {
                empty = false;
                if SUPPORT_TYPES_INTERFACE.contains(&layer.layer_type) {
                    num_interfaces += 1;
                }
                if layer.layer_type == SupportGeneratorLayerType::TopContact {
                    num_top_contacts += 1;
                    debug_assert!(num_top_contacts <= 1);
                    // All top contact layers sharing this print_z shall also share bottom_z.
                    top_contact_bottom_z = layer.bottom_z;
                }
            }
            layer.print_z = zavg;
            height_min = height_min.min(layer.height);
        }
        if !empty {
            // The `upper_layer` / `lower_layer` pointers are left null on the
            // support layers upstream, as they are never used.
            let this_layer_contacts_only = num_top_contacts > 0 && num_top_contacts == num_interfaces;
            let mut this_layer_id_interface = layer_id_interface;
            if this_layer_contacts_only {
                // Find a supporting layer for its interface id.
                for other in specs.iter().rev() {
                    if (other.print_z - top_contact_bottom_z).abs() < EPSILON {
                        // `other` supports this top contact layer: assign it a
                        // different support interface direction.
                        this_layer_id_interface = other.interface_id + 1;
                    }
                }
            }
            specs.push(SupportLayerSpec {
                id: layer_id,
                interface_id: this_layer_id_interface,
                height: height_min,
                print_z: zavg,
            });
            layer_id += 1;
            if num_interfaces > 0 && !this_layer_contacts_only {
                layer_id_interface += 1;
            }
        }
        i = j;
    }
    (layers_sorted, specs)
}

// ---------------------------------------------------------------------------
// generate_support_toolpaths
// ---------------------------------------------------------------------------

/// `struct LayerCacheItem`.
struct LayerCacheItem {
    /// Index into the owning `LayerCache`'s five slots.
    slot: usize,
    overlapping: Vec<SupportGeneratorLayerId>,
}

/// `struct LayerCache`.
#[derive(Default)]
struct LayerCache {
    /// bottom_contact, top_contact, base, interface, base_interface — in the
    /// declaration order upstream uses.
    slots: [SupportGeneratorLayerExtruded; 5],
    nonempty: Vec<LayerCacheItem>,
    ironing_angle: f32,
    polys_to_iron: Polygons,
}

const SLOT_BOTTOM_CONTACT: usize = 0;
const SLOT_TOP_CONTACT: usize = 1;
const SLOT_BASE: usize = 2;
const SLOT_INTERFACE: usize = 3;
const SLOT_BASE_INTERFACE: usize = 4;

impl LayerCache {
    /// `LayerCache::add_nonempty_and_sort()`.
    fn add_nonempty_and_sort(&mut self, storage: &SupportGeneratorLayerStorage) {
        for slot in [
            SLOT_BOTTOM_CONTACT,
            SLOT_TOP_CONTACT,
            SLOT_INTERFACE,
            SLOT_BASE_INTERFACE,
            SLOT_BASE,
        ] {
            if !self.slots[slot].empty(storage) {
                self.nonempty.push(LayerCacheItem {
                    slot,
                    overlapping: Vec::new(),
                });
            }
        }
        // Sort the layers with the same print_z coordinate by their heights,
        // thickest first (`std::stable_sort` upstream, `sort_by` here).
        let heights: Vec<CoordF> = self
            .nonempty
            .iter()
            .map(|it| storage.get(self.slots[it.slot].layer.expect("non-empty")).height)
            .collect();
        let mut order: Vec<usize> = (0..self.nonempty.len()).collect();
        order.sort_by(|a, b| {
            heights[*b]
                .partial_cmp(&heights[*a])
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        let mut taken: Vec<Option<LayerCacheItem>> = self.nonempty.drain(..).map(Some).collect();
        let mut reordered: Vec<LayerCacheItem> = Vec::with_capacity(order.len());
        for idx in order {
            reordered.push(taken[idx].take().expect("each index used once"));
        }
        self.nonempty = reordered;
    }
}

/// `enum class InterfaceLayerType` from `generate_support_toolpaths`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum InterfaceLayerType {
    TopContact,
    BottomContact,
    RaftContact,
    Interface,
    InterfaceAsBase,
}

/// `generate_support_toolpaths(support_layers, config, support_params, slicing_params, raft_layers, bottom_contacts, top_contacts, intermediate_layers, interface_layers, base_interface_layers)`.
///
/// Produces the support G-code (as extrusions on the `SupportLayer`s). Used by
/// both the classic and the tree supports.
///
/// Upstream runs the passes under `tbb::parallel_for`; here they are sequential
/// loops. Every pass mutates the shared [`SupportGeneratorLayerStorage`] in place
/// (`merge` unions polygons, `LoopInterfaceProcessor::generate` takes
/// `overhang_polygons`), which cannot be split across threads without changing
/// the results.
#[allow(clippy::too_many_arguments)]
/// The interface fill angle `generate_support_toolpaths` uses for one support
/// layer (`SupportCommon.cpp:1578-1581`).
///
/// v2.3.2 `5093a3dab`, "Add Rectilinear Interlaced Support for Normal support
/// type", put `smipRectilinearInterlaced` **ahead** of the `smsGrid` test, so an
/// interlaced interface now alternates `raft_interface_angle` per interface
/// layer even under the grid style, where the old form pinned it to the fixed
/// `interface_angle`. Grid + interlaced is the only combination the hunk
/// changes, which is why this lives in a function of its own: it is not
/// separable from the rest of the toolpath generation any other way.
pub(super) fn support_interface_angle(
    support_params: &SupportParameters,
    config: &PrintObjectConfig,
    interface_id: usize,
) -> f32 {
    if config.support_interface_pattern() == SupportMaterialInterfacePattern::RectilinearInterlaced {
        support_params.raft_interface_angle(interface_id)
    } else if support_params.support_style == SupportMaterialStyle::Grid
        || config.support_interface_pattern() == SupportMaterialInterfacePattern::Rectilinear
    {
        support_params.interface_angle
    } else {
        support_params.raft_interface_angle(interface_id)
    }
}

pub fn generate_support_toolpaths(
    support_layers: &mut [SupportLayer],
    config: &PrintObjectConfig,
    support_params: &SupportParameters,
    slicing_params: &SlicingParameters,
    raft_layers: &[SupportGeneratorLayerId],
    bottom_contacts: &[SupportGeneratorLayerId],
    top_contacts: &[SupportGeneratorLayerId],
    intermediate_layers: &[SupportGeneratorLayerId],
    interface_layers: &[SupportGeneratorLayerId],
    base_interface_layers: &[SupportGeneratorLayerId],
    storage: &mut SupportGeneratorLayerStorage,
) {
    // `loop_interface_processor` with a given circle radius.
    let mut loop_interface_processor = LoopInterfaceProcessor::new(
        1.5 * support_params.support_material_interface_flow.scaled_width() as f64,
    );
    loop_interface_processor.n_contact_loops = i32::from(config.support_interface_loop_pattern());

    let mut angles: Vec<f32> = vec![support_params.base_angle];
    if config.support_base_pattern() == SupportMaterialPattern::RectilinearGrid {
        angles.push(support_params.interface_angle);
    }

    let bbox_object = BoundingBox::from_min_max(
        Point::new(-scaled(1.), -scaled(1.)),
        Point::new(scaled(1.), scaled(1.)),
    );

    // Upstream: `const coordf_t link_max_length_factor = 3.;` is commented out in
    // favour of zero, which disables the link length limit entirely.
    let link_max_length_factor: CoordF = 0.;

    // Insert the raft base layers.
    let n_raft_layers = support_layers
        .len()
        .min((slicing_params.raft_layers() as i64 - 1).max(0) as usize);

    for support_layer_id in 0..n_raft_layers {
        debug_assert!(support_layer_id < raft_layers.len());
        let raft_id = raft_layers[support_layer_id];
        let (raft_height, raft_polygons, raft_contact_polygons, raft_bridging) = {
            let l = storage.get(raft_id);
            (
                l.height,
                l.polygons.clone(),
                l.contact_polygons.clone(),
                l.bridging,
            )
        };
        let support_layer_print_z = support_layers[support_layer_id].layer.print_z;
        let interface_id = support_layers[support_layer_id].interface_id();

        let mut filler_interface =
            new_from_type(support_params.raft_interface_fill_pattern).expect("raft interface fill pattern");
        let mut filler_support = new_from_type(support_params.base_fill_pattern).expect("base fill pattern");
        filler_interface.base_mut().set_bounding_box(&bbox_object);
        filler_support.base_mut().set_bounding_box(&bbox_object);

        // Print the tree supports cutting through the raft, with the exception of
        // the 1st layer where a full support layer is printed below both the raft
        // and the trees. Trim the raft layers with the tree polygons.
        let tree_polygons: Polygons = if support_layer_id > 0
            && support_layer_id < intermediate_layers.len()
            && (storage.get(intermediate_layers[support_layer_id]).print_z - support_layer_print_z).abs()
                < EPSILON
        {
            storage
                .get(intermediate_layers[support_layer_id])
                .polygons
                .clone()
        } else {
            Polygons::new()
        };

        // Print the support base below the support columns, or the support base
        // for the support columns plus the contacts.
        if support_layer_id > 0 {
            let to_infill_polygons: Polygons = if support_layer_id < slicing_params.base_raft_layers {
                raft_polygons.clone()
            } else {
                // Upstream FIXME, preserved: `contact_polygons` is misused for the
                // support columns.
                raft_contact_polygons.clone().unwrap_or_default()
            };
            // Trees may cut through the raft layers down to the print bed.
            let flow = flow_with_height(&support_params.support_material_flow, raft_height as f32);
            debug_assert!(!raft_bridging);
            if !to_infill_polygons.is_empty() {
                let filler = filler_support.as_mut();
                filler.base_mut().angle = support_params.raft_angle_base;
                filler.base_mut().spacing = support_params.support_material_flow.spacing() as CoordF;
                filler.base_mut().link_max_length =
                    scaled(filler.base().spacing * link_max_length_factor / support_params.support_density);
                let regions = if tree_polygons.is_empty() {
                    to_infill_polygons
                } else {
                    diff(&to_infill_polygons, &tree_polygons, ApplySafetyOffset::No)
                };
                fill_expolygons_with_sheath_generate_paths(
                    &mut support_layers[support_layer_id].support_fills.entities,
                    &regions,
                    filler,
                    support_params.support_density as f32,
                    ExtrusionRole::SupportMaterial,
                    &flow,
                    support_params,
                    support_params.with_sheath,
                    false,
                );
            }
            if !tree_polygons.is_empty() {
                tree_supports_generate_paths(
                    &mut support_layers[support_layer_id].support_fills.entities,
                    &tree_polygons,
                    &flow,
                    support_params,
                );
            }
        }

        let mut flow = support_params.first_layer_flow;
        let density;
        {
            let filler = filler_interface.as_mut();
            if support_layer_id == 0 {
                // Base flange.
                filler.base_mut().angle = support_params.raft_angle_1st_layer;
                filler.base_mut().spacing = support_params.first_layer_flow.spacing() as CoordF;
                density = (config.raft_first_layer_density() * 0.01) as f32;
            } else if support_layer_id >= slicing_params.base_raft_layers {
                filler.base_mut().angle = support_params.raft_interface_angle(interface_id);
                // A constant spacing value guarantees that all layers are
                // correctly aligned, so `base_flow->spacing` is not used.
                filler.base_mut().spacing = support_params.support_material_flow.spacing() as CoordF;
                debug_assert!(!raft_bridging);
                flow = flow_with_height(&support_params.raft_interface_flow, raft_height as f32);
                density = support_params.raft_interface_density as f32;
            } else {
                continue;
            }
            filler.base_mut().link_max_length =
                scaled(filler.base().spacing * link_max_length_factor / density as f64);
        }
        let regions = if tree_polygons.is_empty() {
            raft_polygons
        } else {
            diff(&raft_polygons, &tree_polygons, ApplySafetyOffset::No)
        };
        fill_expolygons_with_sheath_generate_paths(
            &mut support_layers[support_layer_id].support_fills.entities,
            &regions,
            filler_interface.as_mut(),
            density,
            if support_layer_id < slicing_params.base_raft_layers {
                ExtrusionRole::SupportMaterial
            } else {
                ExtrusionRole::SupportMaterialInterface
            },
            &flow,
            support_params,
            // Sheath at the first layer.
            support_layer_id == 0,
            support_layer_id == 0,
        );
    }

    let mut layer_caches: Vec<LayerCache> =
        (0..support_layers.len()).map(|_| LayerCache::default()).collect();

    // Indices of the 1st layer in their respective container at the support layer height.
    let mut idx_layer_bottom_contact = usize::MAX;
    let mut idx_layer_top_contact = usize::MAX;
    let mut idx_layer_intermediate = usize::MAX;
    let mut idx_layer_interface = usize::MAX;
    let mut idx_layer_base_interface = usize::MAX;
    const FILL_TYPE_FIRST_LAYER: InfillPattern = InfillPattern::Rectilinear;
    let mut filler_interface =
        new_from_type(support_params.contact_fill_pattern).expect("contact fill pattern");
    // Filler for the 1st layer interface, if different from `filler_interface`.
    let mut filler_first_layer_ptr =
        if n_raft_layers == 0 && support_params.contact_fill_pattern != FILL_TYPE_FIRST_LAYER {
            new_from_type(FILL_TYPE_FIRST_LAYER)
        } else {
            None
        };
    // Filler for the raft contact layer, if different from `filler_interface`.
    let mut filler_raft_contact_ptr = if config.support_interface_top_layers() == 0 {
        new_from_type(support_params.raft_interface_fill_pattern)
    } else {
        None
    };
    // Filler for the base interface (soluble interface over a non-soluble base).
    let mut filler_base_interface = if base_interface_layers.is_empty() {
        None
    } else {
        new_from_type(
            if support_params.interface_density > 0.95 || support_params.with_sheath {
                InfillPattern::Rectilinear
            } else {
                InfillPattern::SupportBase
            },
        )
    };
    let mut filler_support = new_from_type(support_params.base_fill_pattern).expect("base fill pattern");
    filler_interface.base_mut().set_bounding_box(&bbox_object);
    if let Some(f) = filler_first_layer_ptr.as_mut() {
        f.base_mut().set_bounding_box(&bbox_object);
    }
    if let Some(f) = filler_raft_contact_ptr.as_mut() {
        f.base_mut().set_bounding_box(&bbox_object);
    }
    if let Some(f) = filler_base_interface.as_mut() {
        f.base_mut().set_bounding_box(&bbox_object);
    }
    filler_support.base_mut().set_bounding_box(&bbox_object);

    for support_layer_id in n_raft_layers..support_layers.len() {
        let support_layer_print_z = support_layers[support_layer_id].layer.print_z;
        let support_layer_interface_id = support_layers[support_layer_id].interface_id();
        let support_interface_angle =
            support_interface_angle(support_params, config, support_layer_interface_id);

        // Increment the layer indices to find a layer at `support_layer.print_z`.
        {
            let z = support_layer_print_z;
            let f = |id: &SupportGeneratorLayerId| storage.get(*id).print_z >= z - EPSILON;
            idx_layer_bottom_contact = idx_higher_or_equal(bottom_contacts, idx_layer_bottom_contact, f);
            idx_layer_top_contact = idx_higher_or_equal(top_contacts, idx_layer_top_contact, f);
            idx_layer_intermediate = idx_higher_or_equal(intermediate_layers, idx_layer_intermediate, f);
            idx_layer_interface = idx_higher_or_equal(interface_layers, idx_layer_interface, f);
            idx_layer_base_interface =
                idx_higher_or_equal(base_interface_layers, idx_layer_base_interface, f);
        }
        // Copy the layer references.
        {
            let cache = &mut layer_caches[support_layer_id];
            let mut pick = |src: &[SupportGeneratorLayerId], idx: usize, slot: usize| {
                if idx < src.len() && storage.get(src[idx]).print_z < support_layer_print_z + EPSILON {
                    cache.slots[slot].layer = Some(src[idx]);
                }
            };
            pick(bottom_contacts, idx_layer_bottom_contact, SLOT_BOTTOM_CONTACT);
            pick(top_contacts, idx_layer_top_contact, SLOT_TOP_CONTACT);
            pick(interface_layers, idx_layer_interface, SLOT_INTERFACE);
            pick(
                base_interface_layers,
                idx_layer_base_interface,
                SLOT_BASE_INTERFACE,
            );
            pick(intermediate_layers, idx_layer_intermediate, SLOT_BASE);
        }

        // This layer is a raft contact layer: any contact polygons at this layer
        // are raft contacts.
        let raft_layer = slicing_params.interface_raft_layers > 0
            && layer_caches[support_layer_id].slots[SLOT_TOP_CONTACT]
                .layer
                .is_some()
            && (storage
                .get(
                    layer_caches[support_layer_id].slots[SLOT_TOP_CONTACT]
                        .layer
                        .expect("checked"),
                )
                .print_z
                - slicing_params.raft_contact_top_z)
                .abs()
                < EPSILON;

        if config.support_interface_top_layers() == 0 {
            // If no top interface layers were requested, treat the contact layer
            // exactly as a generic base layer. Don't merge the raft contact layer.
            if support_params.can_merge_support_regions && !raft_layer {
                let cache = &mut layer_caches[support_layer_id];
                let (base, top) = split_two(&mut cache.slots, SLOT_BASE, SLOT_TOP_CONTACT);
                if base.could_merge(top, storage) {
                    base.merge(top, storage);
                } else if base.empty(storage) {
                    base.take_from(top);
                }
            }
        } else {
            if support_params.ironing
                && !layer_caches[support_layer_id].slots[SLOT_TOP_CONTACT].empty(storage)
            {
                // Orca: save the top surface to be ironed later.
                let polys = layer_caches[support_layer_id].slots[SLOT_TOP_CONTACT]
                    .polygons_to_extrude(storage)
                    .clone();
                layer_caches[support_layer_id].ironing_angle = support_interface_angle;
                layer_caches[support_layer_id].polys_to_iron = polys;
            }

            loop_interface_processor.generate(
                &mut layer_caches[support_layer_id].slots[SLOT_TOP_CONTACT],
                &support_params.support_material_interface_flow,
                storage,
            );
            // If no loops are allowed, treat the contact layer exactly as a
            // generic interface layer. Merge the interface layer into the top
            // contact layer, as the top contact layer is not synchronized and will
            // therefore be used to trim the other layers.
            let cache = &mut layer_caches[support_layer_id];
            let (top, inter) = split_two(&mut cache.slots, SLOT_TOP_CONTACT, SLOT_INTERFACE);
            if top.could_merge(inter, storage) && !raft_layer {
                top.merge(inter, storage);
            }
        }
        {
            let cache = &mut layer_caches[support_layer_id];
            if (config.support_interface_top_layers() == 0 || config.support_interface_bottom_layers() == 0)
                && support_params.can_merge_support_regions
            {
                let (base, bottom) = split_two(&mut cache.slots, SLOT_BASE, SLOT_BOTTOM_CONTACT);
                if base.could_merge(bottom, storage) {
                    base.merge(bottom, storage);
                } else if base.empty(storage)
                    && !bottom.empty(storage)
                    && !storage.get(bottom.layer.expect("non-empty")).bridging
                {
                    base.take_from(bottom);
                }
            } else {
                let merged_into_top = {
                    let (bottom, top) = split_two(&mut cache.slots, SLOT_BOTTOM_CONTACT, SLOT_TOP_CONTACT);
                    if bottom.could_merge(top, storage) && !raft_layer {
                        top.merge(bottom, storage);
                        true
                    } else {
                        false
                    }
                };
                if !merged_into_top {
                    let (bottom, inter) = split_two(&mut cache.slots, SLOT_BOTTOM_CONTACT, SLOT_INTERFACE);
                    if bottom.could_merge(inter, storage) {
                        bottom.merge(inter, storage);
                    }
                }
            }
        }

        // Top and bottom contacts, interface layers.
        let top_interfaces = config.support_interface_top_layers() != 0;
        let bottom_interfaces = top_interfaces && config.support_interface_bottom_layers() != 0;
        for (slot, kind) in [
            (
                SLOT_TOP_CONTACT,
                if raft_layer {
                    InterfaceLayerType::RaftContact
                } else if top_interfaces {
                    InterfaceLayerType::TopContact
                } else {
                    InterfaceLayerType::InterfaceAsBase
                },
            ),
            (
                SLOT_BOTTOM_CONTACT,
                if bottom_interfaces {
                    InterfaceLayerType::BottomContact
                } else {
                    InterfaceLayerType::InterfaceAsBase
                },
            ),
            (
                SLOT_INTERFACE,
                if top_interfaces {
                    InterfaceLayerType::Interface
                } else {
                    InterfaceLayerType::InterfaceAsBase
                },
            ),
        ] {
            let use_raft_contact_filler = kind == InterfaceLayerType::RaftContact;
            let filler: &mut dyn Fill<'_> = if use_raft_contact_filler {
                match filler_raft_contact_ptr.as_deref_mut() {
                    Some(f) => f,
                    None => filler_interface.as_mut(),
                }
            } else {
                filler_interface.as_mut()
            };
            extrude_interface(
                &mut layer_caches[support_layer_id].slots[slot],
                kind,
                storage,
                support_params,
                &angles,
                support_layer_id,
                support_layer_interface_id,
                support_interface_angle,
                link_max_length_factor,
                filler,
            );
        }

        // Base interface layers under soluble interfaces.
        if !layer_caches[support_layer_id].slots[SLOT_BASE_INTERFACE].empty(storage)
            && !layer_caches[support_layer_id].slots[SLOT_BASE_INTERFACE]
                .polygons_to_extrude(storage)
                .is_empty()
        {
            if let Some(filler) = filler_base_interface.as_mut() {
                let li = layer_caches[support_layer_id].slots[SLOT_BASE_INTERFACE]
                    .layer
                    .expect("non-empty");
                debug_assert!(!storage.get(li).bridging);
                // Upstream FIXME, preserved: bottom interfaces are extruded with
                // the bridging flow; some bridging layers have their height
                // slightly reduced, so the bridging flow does not quite apply.
                let interface_flow = support_params
                    .support_material_flow
                    .with_height(storage.get(li).height as f32)
                    .unwrap_or(support_params.support_material_flow);
                filler.base_mut().angle = support_interface_angle;
                filler.base_mut().spacing =
                    support_params.support_material_interface_flow.spacing() as CoordF;
                filler.base_mut().link_max_length =
                    scaled(filler.base().spacing * link_max_length_factor / support_params.interface_density);
                let polys = layer_caches[support_layer_id].slots[SLOT_BASE_INTERFACE]
                    .polygons_to_extrude(storage)
                    .clone();
                let mut out =
                    std::mem::take(&mut layer_caches[support_layer_id].slots[SLOT_BASE_INTERFACE].extrusions);
                fill_expolygons_generate_paths(
                    &mut out,
                    union_safety_offset_ex(&polys),
                    filler.as_mut(),
                    support_params.interface_density as f32,
                    ExtrusionRole::SupportMaterial,
                    &interface_flow,
                );
                layer_caches[support_layer_id].slots[SLOT_BASE_INTERFACE].extrusions = out;
            }
        }

        // Base support or flange.
        if !layer_caches[support_layer_id].slots[SLOT_BASE].empty(storage)
            && !layer_caches[support_layer_id].slots[SLOT_BASE]
                .polygons_to_extrude(storage)
                .is_empty()
        {
            let li = layer_caches[support_layer_id].slots[SLOT_BASE]
                .layer
                .expect("non-empty");
            let (base_height, base_bottom_z, base_bridging) = {
                let l = storage.get(li);
                (l.height, l.bottom_z, l.bridging)
            };
            debug_assert!(!base_bridging);
            let mut flow = support_params
                .support_material_flow
                .with_height(base_height as f32)
                .unwrap_or(support_params.support_material_flow);
            let mut density = support_params.support_density as f32;
            let mut sheath = support_params.with_sheath;
            let mut no_sort = false;
            let mut done = false;
            let mut use_first_layer_filler = false;
            if base_bottom_z < EPSILON {
                // Base flange (the 1st layer).
                use_first_layer_filler = true;
                density = (config.raft_first_layer_density() * 0.01) as f32;
                flow = support_params.first_layer_flow;
                sheath = true;
                no_sort = true;
            } else if support_params.support_style == SupportMaterialStyle::TreeOrganic
                && matches!(
                    config.support_base_pattern(),
                    SupportMaterialPattern::None | SupportMaterialPattern::Default
                )
            {
                // v2.3.2 `0c666da43` / `5e30783dc`, "Enabling base patterns
                // (infill) for Organic supports" (`SupportCommon.cpp:1748-1751`):
                // the hollow single-sheath branch is now a special case for the
                // *hollow* organic support only. With any other
                // `support_base_pattern` an organic support falls through to the
                // ordinary filler path below and gets that pattern as its base
                // infill.
                //
                // Orca: a special case for the hollow Organic supports.
                // Orca: if the tree supports are too tall, use a double wall to
                // make them stronger.
                let mut support_params2 = support_params.clone();
                if support_layer_print_z > 100.0 {
                    support_params2.tree_branch_diameter_double_wall_area_scaled = 0.1;
                }
                let polys = layer_caches[support_layer_id].slots[SLOT_BASE]
                    .polygons_to_extrude(storage)
                    .clone();
                let mut out = std::mem::take(&mut layer_caches[support_layer_id].slots[SLOT_BASE].extrusions);
                tree_supports_generate_paths(&mut out, &polys, &flow, &support_params2);
                layer_caches[support_layer_id].slots[SLOT_BASE].extrusions = out;
                done = true;
            }
            if !done {
                let filler: &mut dyn Fill<'_> = if use_first_layer_filler {
                    match filler_first_layer_ptr.as_deref_mut() {
                        Some(f) => f,
                        None => filler_interface.as_mut(),
                    }
                } else {
                    filler_support.as_mut()
                };
                if use_first_layer_filler {
                    filler.base_mut().angle = (config.support_angle() + 90.).to_radians() as f32;
                    // Use the proper spacing for the first layer, as its pattern
                    // does not need to be aligned to the other layers.
                    filler.base_mut().spacing = flow.spacing() as CoordF;
                } else {
                    filler.base_mut().angle = angles[support_layer_id % angles.len()];
                    // A constant spacing value guarantees that all layers are
                    // correctly aligned.
                    filler.base_mut().spacing = support_params.support_material_flow.spacing() as CoordF;
                }
                filler.base_mut().link_max_length =
                    scaled(filler.base().spacing * link_max_length_factor / density as f64);
                let polys = layer_caches[support_layer_id].slots[SLOT_BASE]
                    .polygons_to_extrude(storage)
                    .clone();
                let mut out = std::mem::take(&mut layer_caches[support_layer_id].slots[SLOT_BASE].extrusions);
                fill_expolygons_with_sheath_generate_paths(
                    &mut out,
                    &polys,
                    filler,
                    density,
                    ExtrusionRole::SupportMaterial,
                    &flow,
                    support_params,
                    sheath,
                    no_sort,
                );
                layer_caches[support_layer_id].slots[SLOT_BASE].extrusions = out;
            }
        }

        // Merge the base interface layers into the base layers to avoid
        // unnecessary retractions.
        {
            let cache = &mut layer_caches[support_layer_id];
            let (base, base_interface) = split_two(&mut cache.slots, SLOT_BASE, SLOT_BASE_INTERFACE);
            if !base.empty(storage)
                && !base_interface.empty(storage)
                && !base.polygons_to_extrude(storage).is_empty()
                && !base_interface.polygons_to_extrude(storage).is_empty()
                && base.could_merge(base_interface, storage)
            {
                base.merge(base_interface, storage);
            }
        }

        layer_caches[support_layer_id].add_nonempty_and_sort(storage);

        // Collect the support areas with this print_z into islands, as there is no
        // need for retraction over these islands.
        let mut polys: Polygons = Polygons::new();
        let n_items = layer_caches[support_layer_id].nonempty.len();
        for item_idx in 0..n_items {
            let slot = layer_caches[support_layer_id].nonempty[item_idx].slot;
            layer_caches[support_layer_id].slots[slot].polygons_append_to(&mut polys, storage);
            // The print_z of the top contact surfaces and the bottom_z of the
            // bottom contact surfaces are "free" in the sense that they are not
            // synchronized with the other support layers. As the top and bottom
            // contact surfaces are inflated for a better anchoring they may
            // partially overlap in Z with another support layer, leading to
            // over-extrusion; mitigate that by modulating the extrusion rate.
            let layer_id = layer_caches[support_layer_id].slots[slot]
                .layer
                .expect("non-empty");
            let (bottom_z, layer_type) = {
                let l = storage.get(layer_id);
                (l.bottom_print_z() + EPSILON, l.layer_type)
            };
            let mut overlapping: Vec<SupportGeneratorLayerId> = Vec::with_capacity(20);
            let add_overlapping = |layers: &[SupportGeneratorLayerId], idx_top: usize, out: &mut Vec<_>| {
                let mut i = idx_top.min(layers.len()) as i64 - 1;
                while i >= 0 && storage.get(layers[i as usize]).print_z > bottom_z {
                    out.push(layers[i as usize]);
                    i -= 1;
                }
            };
            add_overlapping(top_contacts, idx_layer_top_contact, &mut overlapping);
            if layer_type == SupportGeneratorLayerType::BottomContact {
                // A bottom contact layer may overlap with a base layer, which may
                // have been changed into an interface layer.
                add_overlapping(intermediate_layers, idx_layer_intermediate, &mut overlapping);
                add_overlapping(interface_layers, idx_layer_interface, &mut overlapping);
                add_overlapping(base_interface_layers, idx_layer_base_interface, &mut overlapping);
            }
            // Order the layers lexicographically by an increasing print_z and a
            // decreasing layer height. Upstream is `std::stable_sort` here
            // (SupportCommon.cpp:1808), unlike the `std::sort` over
            // `layers_sorted` above, so a tie keeps the order `add_overlapping`
            // built.
            stable_sort_layers_slot_order(&mut overlapping, storage);
            layer_caches[support_layer_id].nonempty[item_idx].overlapping = overlapping;
        }
        debug_assert!(support_layers[support_layer_id].support_islands.is_empty());
        if !polys.is_empty() {
            support_layers[support_layer_id].support_islands = union_ex(&polys);
        }
    }

    // Now modulate the support layer height.
    for support_layer_id in n_raft_layers..support_layers.len() {
        let items = std::mem::take(&mut layer_caches[support_layer_id].nonempty);
        // For all extrusion types at this print_z, ordered by a decreasing layer height:
        for item in items {
            let layer_id = layer_caches[support_layer_id].slots[item.slot]
                .layer
                .expect("non-empty");
            let this_layer = storage.get(layer_id).clone();
            let overlapping: Vec<SupportGeneratorLayer> = item
                .overlapping
                .iter()
                .map(|id| storage.get(*id).clone())
                .collect();
            let mut extrusions =
                std::mem::take(&mut layer_caches[support_layer_id].slots[item.slot].extrusions);
            // Trim the extrusion height from the bottom by the overlapping layers.
            modulate_extrusion_by_overlapping_layers(&mut extrusions, &this_layer, &overlapping);
            support_layers[support_layer_id]
                .support_fills
                .entities
                .append(&mut extrusions);
        }

        // Orca: generate the ironing toolpath for the contact layer.
        let polys_to_iron_src = std::mem::take(&mut layer_caches[support_layer_id].polys_to_iron);
        if !polys_to_iron_src.is_empty() {
            if let Some(mut f) = new_from_type(support_params.ironing_pattern) {
                f.base_mut().set_bounding_box(&bbox_object);
                f.base_mut().layer_id = support_layers[support_layer_id].layer.id();
                f.base_mut().z = support_layers[support_layer_id].layer.print_z;
                f.base_mut().overlap = 0.;
                f.base_mut().angle = layer_caches[support_layer_id].ironing_angle;
                f.base_mut().spacing = support_params.ironing_spacing as CoordF;
                f.base_mut().link_max_length = scaled(3. * f.base().spacing);

                let mut polys_to_iron = union_safety_offset_ex(&polys_to_iron_src);

                // Find the layer above that directly overlaps the current layer and
                // clip the overlapped part.
                if support_layer_id + 1 < support_layers.len() {
                    let upper = &support_layers[support_layer_id + 1];
                    if !upper.support_islands.is_empty()
                        && upper.layer.bottom_z() <= support_layers[support_layer_id].layer.print_z + EPSILON
                    {
                        polys_to_iron =
                            diff_ex(&polys_to_iron, &upper.support_islands, ApplySafetyOffset::No);
                    }
                }

                let mut out = std::mem::take(&mut support_layers[support_layer_id].support_fills.entities);
                fill_expolygons_generate_paths(
                    &mut out,
                    polys_to_iron,
                    f.as_mut(),
                    1.,
                    ExtrusionRole::Ironing,
                    &support_params.ironing_flow,
                );
                support_layers[support_layer_id].support_fills.entities = out;
            }
        }
    }
}

/// `Flow(float width, float height, float nozzle_diameter)`.
fn flow_with_height(src: &Flow, height: f32) -> Flow {
    Flow::new_raw(
        src.width(),
        height,
        Flow::rounded_rectangle_extrusion_spacing(src.width(), height).unwrap_or(src.width()),
        src.nozzle_diameter(),
        false,
    )
}

/// The `extrude_interface` lambda from `generate_support_toolpaths`.
#[allow(clippy::too_many_arguments)]
fn extrude_interface(
    layer_ex: &mut SupportGeneratorLayerExtruded,
    interface_layer_type: InterfaceLayerType,
    storage: &SupportGeneratorLayerStorage,
    support_params: &SupportParameters,
    angles: &[f32],
    support_layer_id: usize,
    support_layer_interface_id: usize,
    support_interface_angle: f32,
    link_max_length_factor: CoordF,
    filler: &mut dyn Fill<'_>,
) {
    if layer_ex.empty(storage) || layer_ex.polygons_to_extrude(storage).is_empty() {
        return;
    }
    let interface_as_base = interface_layer_type == InterfaceLayerType::InterfaceAsBase;
    let raft_contact = interface_layer_type == InterfaceLayerType::RaftContact;
    let li = layer_ex.layer.expect("non-empty");
    let (height, bridging) = {
        let l = storage.get(li);
        (l.height, l.bridging)
    };
    // Upstream FIXME, preserved: bottom interfaces are extruded with the bridging
    // flow, but some bridging layers have their height slightly reduced, so the
    // bridging flow does not quite apply.
    let interface_flow = if bridging {
        Flow::bridging_flow(
            height as f32,
            support_params
                .support_material_bottom_interface_flow
                .nozzle_diameter(),
        )
    } else {
        let src = if raft_contact {
            &support_params.raft_interface_flow
        } else if interface_as_base {
            &support_params.support_material_flow
        } else {
            &support_params.support_material_interface_flow
        };
        src.with_height(height as f32).unwrap_or(*src)
    };
    filler.base_mut().angle = if interface_as_base {
        // If zero interface layers are configured, use the same angle as for the
        // base layers.
        angles[support_layer_id % angles.len()]
    } else if raft_contact {
        support_params.raft_interface_angle(support_layer_interface_id)
    } else {
        support_interface_angle
    };
    let density = if raft_contact {
        support_params.raft_interface_density
    } else if interface_as_base {
        support_params.support_density
    } else {
        support_params.interface_density
    };
    filler.base_mut().spacing = if raft_contact {
        support_params.raft_interface_flow.spacing() as CoordF
    } else if interface_as_base {
        support_params.support_material_flow.spacing() as CoordF
    } else {
        support_params.support_material_interface_flow.spacing() as CoordF
    };
    filler.base_mut().link_max_length = scaled(filler.base().spacing * link_max_length_factor / density);
    let polys = layer_ex.polygons_to_extrude(storage).clone();
    let mut out = std::mem::take(&mut layer_ex.extrusions);
    fill_expolygons_generate_paths(
        &mut out,
        union_safety_offset_ex(&polys),
        filler,
        density as f32,
        if interface_as_base {
            ExtrusionRole::SupportMaterial
        } else {
            ExtrusionRole::SupportMaterialInterface
        },
        &interface_flow,
    );
    layer_ex.extrusions = out;
}

/// Borrow two distinct slots of a `LayerCache` at once.
fn split_two(
    slots: &mut [SupportGeneratorLayerExtruded; 5],
    a: usize,
    b: usize,
) -> (
    &mut SupportGeneratorLayerExtruded,
    &mut SupportGeneratorLayerExtruded,
) {
    assert_ne!(a, b);
    if a < b {
        let (lo, hi) = slots.split_at_mut(b);
        (&mut lo[a], &mut hi[0])
    } else {
        let (lo, hi) = slots.split_at_mut(a);
        (&mut hi[0], &mut lo[b])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn idx_higher_or_equal_binary_and_linear_agree() {
        let v: Vec<f64> = vec![0.0, 1.0, 2.0, 3.0, 4.0];
        for threshold in [-1.0, 0.0, 0.5, 2.0, 3.9, 4.0, 5.0] {
            let bin = idx_higher_or_equal(&v, usize::MAX, |z| *z >= threshold);
            let lin = idx_higher_or_equal(&v, 0, |z| *z >= threshold);
            assert_eq!(bin, lin, "threshold {threshold}");
        }
    }

    #[test]
    fn idx_higher_or_equal_returns_size_when_nothing_matches() {
        let v: Vec<f64> = vec![0.0, 1.0, 2.0];
        assert_eq!(idx_higher_or_equal(&v, usize::MAX, |z| *z >= 9.0), 3);
        assert_eq!(idx_higher_or_equal::<f64, _>(&[], usize::MAX, |_| true), 0);
    }

    #[test]
    fn idx_lower_or_equal_binary_and_linear_agree() {
        let v: Vec<f64> = vec![0.0, 1.0, 2.0, 3.0, 4.0];
        for threshold in [-1.0, 0.0, 0.5, 2.0, 3.9, 4.0, 5.0] {
            let bin = idx_lower_or_equal(&v, -2, |z| *z <= threshold);
            let lin = idx_lower_or_equal(&v, 4, |z| *z <= threshold);
            assert_eq!(bin, lin, "threshold {threshold}");
        }
        assert_eq!(idx_lower_or_equal(&v, -2, |z| *z <= -1.0), -1);
    }

    /// The hexagon `LoopInterfaceProcessor` stamps out at every circle center.
    #[test]
    fn loop_interface_processor_builds_a_hexagon() {
        let p = LoopInterfaceProcessor::new(1000.);
        assert_eq!(p.circle.points.len(), 6);
        assert_eq!(p.circle_distance, 3000.);
        assert_eq!(p.circle.points[0], Point::new(1000, 0));
    }

    #[test]
    fn zpath_area_matches_the_shoelace_formula() {
        let sq: ZPath = vec![
            slic3r_clipper::IntPointZ::new(0, 0, 0),
            slic3r_clipper::IntPointZ::new(10, 0, 0),
            slic3r_clipper::IntPointZ::new(10, 10, 0),
            slic3r_clipper::IntPointZ::new(0, 10, 0),
        ];
        assert_eq!(zpath_area(&sq), 100.0);
        let mut rev = sq.clone();
        rev.reverse();
        assert_eq!(zpath_area(&rev), -100.0);
    }
}
