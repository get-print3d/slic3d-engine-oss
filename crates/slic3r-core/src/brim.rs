//! Port of libslic3r/Brim.{hpp,cpp} (OrcaSlicer v2.3.2): the brim generator.
//!
//! The entry point is [`make_brim`], which BBS rewrote to produce one
//! [`ExtrusionEntityCollection`] *per object* (`brimMap` / `supportBrimMap`)
//! rather than a single `Print::m_brim`. It is driven from
//! [`crate::print::Print::process`]'s `psSkirtBrim` step.
//!
//! The shape of the generator:
//!
//! 1. [`outer_inner_brim_area`] walks the objects in print-extruder order and,
//!    per first-layer volume group, offsets the group's contour outwards
//!    ([`BrimType::OuterOnly`] and friends) and/or its reversed holes inwards
//!    ([`BrimType::InnerOnly`]) to produce the brim *area*, accumulating the
//!    areas that must stay free of brim (`no_brim_area`) as it goes;
//! 2. every object's brim area is trimmed by `no_brim_area` and a fragment
//!    survives only if it touches an object island or another brim fragment;
//! 3. [`make_brim_infill`] fills each surviving area with concentric loops
//!    ([`try_expolygon_offset`]), chains them and connects the open ends
//!    ([`connect_brim_lines`]).
//!
//! `btAutoBrim` does not use the configured `brim_width` at all: for every volume
//! group [`config_brim_width_by_volume_groups`] estimates one from the group's
//! second moment of area, its height, the filament's bed-adhesion coefficient and
//! the object's maximum print speed, and the answer is very often *zero* — a part
//! that will not tip needs no brim. See [`config_brim_width_by_volume_groups`] for
//! the arithmetic and the two thresholds that decide it.
//!
//! # Not ported
//!
//! * `getTemperatureFromExtruder(const PrintObject*)` and
//!   `configBrimWidthByVolumes` (the per-*volume* width estimate that consumes its
//!   `deltaT`): both are dead in this revision — nothing in the tree calls either,
//!   and the only auto-brim path, `configBrimWidthByVolumeGroups`, takes no
//!   temperature argument. `Model::setExtruderParams` reinforces this: its
//!   `curr_bed_type` lookup is `#if 0`-ed out with the comment that bed temperature
//!   is not used for brim generation, so `bedTemp` is the constant 35 and a ported
//!   `getTemperatureFromExtruder` could only ever return 35 or 0.
//! * `make_brim_ears(object, ...)`, the *painted* brim ears (`btPainted`): they
//!   read `ModelObject::brim_points`, an SLA-adjacent field that `model.rs` lists
//!   as not ported. `make_brim_ears_auto` (`btEar`) *is* ported.
//! * `make_inner_island_brim` / `make_inner_brim`: `static` helpers that this
//!   revision's `make_brim` no longer calls — BBS replaced them with
//!   `outer_inner_brim_area`. Dead code.
//! * The per-extruder printable-area trimming (`get_extruder_printable_polygons`
//!   / `get_filament_maps` / `Model::getBedPolygon`) and the fake-wipe-tower
//!   exclusion: multi-extruder plate bookkeeping with no ported counterpart. Both
//!   only *add* to `no_brim_area`, so skipping them can only leave brim where
//!   upstream would have trimmed it; flagged at the call site.
//! * `firstLayerObjectBrimBoundingBox`, a BBS preview cache with no reader here.
//! * `BRIM_DEBUG_TO_SVG`.

use std::collections::{BTreeMap, BTreeSet};

use slic3r_clipper::JoinType;

use crate::clipper_utils::{
    closing_ex_surfaces, diff_ex, expand, intersection_ex, offset, offset_ex_jt, union_pt_chained_outside_in,
    ApplySafetyOffset, DEFAULT_MITER_LIMIT,
};
use crate::edge_grid;
use crate::expolygon::{expolygons_append, ExPolygon, ExPolygons};
use crate::extrusion_entity::extrusion_entities_append_loops_and_paths;
use crate::extrusion_entity_collection::ExtrusionEntityCollection;
use crate::extrusion_role::ExtrusionRole;
use crate::flow::Flow;
use crate::geometry::segments_intersect;
use crate::libslic3r::{scale_, scaled, scaled_epsilon, scaling_factor, CoordT};
use crate::line::Line;
use crate::model::{cpp_max, cpp_min, ExtruderParams, ObjectId};
use crate::multipoint::{douglas_peucker, MultiPoint};
use crate::point::{Point, Points};
use crate::polygon::{polygons_append, polygons_reverse, Polygon, Polygons};
use crate::polyline::Polylines;
use crate::print::{Print, PrintInstance};
use crate::print_config::BrimType;
use crate::print_object::PrintObject;
use crate::shortest_path::chain_polylines;

/// `#define POLY_SIDE_COUNT 24 // for brim ear circle` (libslic3r.h).
pub const POLY_SIDE_COUNT: usize = 24;

/// `#define SCALED_RESOLUTION scale_(RESOLUTION)` with `#define RESOLUTION 0.0125`
/// (libslic3r.h): the offset resolution the brim offsets pass to Clipper.
#[inline]
fn scaled_resolution() -> f64 {
    scale_(0.0125)
}

// ---------------------------------------------------------------------------
// append_and_translate
// ---------------------------------------------------------------------------

/// `append_and_translate(ExPolygons &dst, const ExPolygons &src, const PrintInstance &instance)`.
fn append_and_translate_ex(dst: &mut ExPolygons, src: &ExPolygons, instance: &PrintInstance) {
    let dst_idx = dst.len();
    expolygons_append(dst, src);
    let shift = instance.shift;
    for ex in dst.iter_mut().skip(dst_idx) {
        ex.translate(shift);
    }
}

/// `append_and_translate(ExPolygons &dst, const ExPolygons &src, const PrintInstance &instance, const Print &print, std::map<ObjectID, ExPolygons> &brimAreaMap)`.
///
/// Upstream quirk, preserved: `dst` is only *read* here — the
/// `expolygons_append(dst, temp2)` that would grow it is commented out — so the
/// shifted source minus `dst` lands in `brimAreaMap[object]` and the caller's
/// `brim_area` is left alone.
fn append_and_translate_ex_to_map(
    dst: &ExPolygons,
    src: &ExPolygons,
    instance: &PrintInstance,
    object_id: ObjectId,
    brim_area_map: &mut BTreeMap<ObjectId, ExPolygons>,
) {
    let mut src_shifted = src.clone();
    let shift = instance.shift;
    for ex in src_shifted.iter_mut() {
        ex.translate(shift);
    }
    let src_shifted = diff_ex(src_shifted.as_slice(), dst.as_slice(), ApplySafetyOffset::No);
    let entry = brim_area_map.entry(object_id).or_default();
    expolygons_append(entry, &src_shifted);
}

/// `append_and_translate(Polygons &dst, const Polygons &src, const PrintInstance &instance)`.
fn append_and_translate_p(dst: &mut Polygons, src: &Polygons, instance: &PrintInstance) {
    let dst_idx = dst.len();
    polygons_append(dst, src);
    let shift = instance.shift;
    for poly in dst.iter_mut().skip(dst_idx) {
        poly.translate(shift);
    }
}

// ---------------------------------------------------------------------------
// Bottom layer helpers
// ---------------------------------------------------------------------------

/// `use_brim_efc_outline(const PrintObject &object)` (Brim.cpp:55-61, new in
/// `3dc80593b`).
///
/// "ORCA: Brim can follow the post-EFC outline when enabled." The brim is
/// normally laid against `Layer::lslices`, the *raw* first-layer slice; with
/// this on it is laid against the slice after elephant-foot compensation, which
/// is narrower, so the brim meets the part where the part actually is.
///
/// All four conditions matter: the option itself, a non-zero compensation, at
/// least one layer to apply it to, and no raft (a raft puts its own first layer
/// under the object, so there is no compensated object outline to follow).
fn use_brim_efc_outline(object: &PrintObject) -> bool {
    object.config().brim_use_efc_outline()
        && object.config().elefant_foot_compensation() > 0.
        && object.config().elefant_foot_compensation_layers() > 0
        && object.config().raft_layers() == 0
}

/// `get_print_object_bottom_layer_expolygons(const PrintObject &print_object)`:
/// the bottom layer after the elephant foot compensation.
pub fn get_print_object_bottom_layer_expolygons(print_object: &PrintObject) -> ExPolygons {
    let mut ex_polygons = ExPolygons::new();
    let Some(layer) = print_object.layers().first() else {
        return ex_polygons;
    };
    let eps = scaled_epsilon() as f32;
    for region in layer.regions() {
        ex_polygons.extend(closing_ex_surfaces(
            &region.slices.surfaces,
            eps,
            eps,
            JoinType::Miter,
            DEFAULT_MITER_LIMIT,
        ));
    }
    ex_polygons
}

// ---------------------------------------------------------------------------
// Brim ears
// ---------------------------------------------------------------------------

/// `make_brim_ears_auto(obj_expoly, size_ear, ear_detection_length, brim_ears_max_angle, is_outer_brim)`.
///
/// Upstream quirk, preserved and pinned by `brim_ears_auto_keeps_short_contours`:
/// the decimated contour replaces the original only when the decimation leaves
/// **more than four** points — "don't decimate if it's going to be below 4
/// points, as it's surely enough to fill everything anyway". The closing
/// duplicate is counted, so a square (5 points closed) is kept as it is.
pub fn make_brim_ears_auto(
    obj_expoly: &ExPolygons,
    size_ear: CoordT,
    ear_detection_length: CoordT,
    brim_ears_max_angle: f64,
    is_outer_brim: bool,
) -> ExPolygons {
    let mut mouse_ears_ex = ExPolygons::new();
    if size_ear <= 0 {
        return mouse_ears_ex;
    }
    // Detect the places to put the ears.
    let angle_threshold = (180. - brim_ears_max_angle) * std::f64::consts::PI / 180.0;
    let mut pt_ears: Points = Vec::new();
    for poly in obj_expoly {
        let mut decimated_polygon = poly.contour.clone();
        if ear_detection_length > 0 {
            let mut points = poly.contour.points.clone();
            if let Some(first) = points.first().copied() {
                points.push(first);
            }
            let mut points = douglas_peucker(&points, ear_detection_length as f64);
            if points.len() > 4 {
                points.pop();
                decimated_polygon.points = points;
            }
        }
        pt_ears.extend(if is_outer_brim {
            decimated_polygon.convex_points(angle_threshold)
        } else {
            decimated_polygon.concave_points(angle_threshold)
        });
    }

    // Create the ear pattern.
    let mut point_round = Polygon::new();
    for i in 0..POLY_SIDE_COUNT {
        let angle = (2.0 * std::f64::consts::PI * i as f64) / POLY_SIDE_COUNT as f64;
        point_round.points.push(Point::new(
            (size_ear as f64 * angle.cos()) as CoordT,
            (size_ear as f64 * angle.sin()) as CoordT,
        ));
    }
    // Create the ears.
    for pt in pt_ears {
        let mut contour = point_round.clone();
        contour.translate(pt);
        mouse_ears_ex.push(ExPolygon::from_contour(contour));
    }
    mouse_ears_ex
}

// ---------------------------------------------------------------------------
// outer_inner_brim_area
// ---------------------------------------------------------------------------

/// `struct brimWritten`: has this object's object / support brim been emitted?
#[derive(Debug, Clone, Copy)]
struct BrimWritten {
    obj: bool,
    /// The support half of the loop is inert here; see
    /// [`outer_inner_brim_area`].
    #[allow(dead_code)]
    sup: bool,
}

// ---------------------------------------------------------------------------
// The btAutoBrim estimator (Brim.cpp)
// ---------------------------------------------------------------------------

/// `getadhesionCoeff(const PrintObject* printObject)`: the bed-adhesion
/// coefficient of the filament the object's first layer is printed with.
///
/// The volumes are scanned against the set of extruders the first layer's regions
/// use for their *external perimeter*, and every match overwrites the answer — so
/// on a multi-material first layer the **last** matching volume wins, not the
/// smallest coefficient. Upstream quirk, preserved.
///
/// A volume that matches but whose extruder is missing from `extruder_params`
/// leaves the previous value standing, which is 1 until something matches.
fn get_adhesion_coeff(
    print: &Print,
    object: &PrintObject,
    extruder_params: &BTreeMap<usize, ExtruderParams>,
) -> f64 {
    let Some(model_object) = print.model_object_of(object) else {
        // Upstream indexes `instances()[0]` unconditionally and would fault; an
        // object with no `ModelObject` cannot happen after `Print::apply`.
        return 1.;
    };
    let mut extruders_first_layer: Vec<u32> = Vec::new();
    if let Some(first_layer) = object.layers().first() {
        for layer_region in first_layer.regions() {
            if layer_region.has_extrusions() {
                if let Some(extruder) = print.print_regions()[layer_region.region_id()]
                    .extruder(crate::flow::FlowRole::ExternalPerimeter)
                {
                    extruders_first_layer.push(extruder);
                }
            }
        }
    }
    let mut adhesion_coeff = 1.;
    for volume_idx in 0..model_object.volumes.len() {
        let volume_extruder_id = model_object.volume_extruder_id(volume_idx);
        for &extruder in &extruders_first_layer {
            if volume_extruder_id == extruder as i32 {
                if let Some(params) = extruder_params.get(&(volume_extruder_id as usize)) {
                    // `double adhesion_coefficient = 1.0;` then
                    // `MaterialType::get_adhesion_coefficient(...)`, whose return
                    // value is ignored: a miss leaves the 1.0 default in place.
                    let (coefficient, _found) =
                        crate::material_type::get_adhesion_coefficient(&params.material_name);
                    adhesion_coeff = coefficient;
                }
            }
        }
    }
    adhesion_coeff
}

/// `compSecondMoment(Polygon poly, Vec2d& sm)`: the second moment of area of a
/// polygon about the origin, as `(Ixx, Iyy)` in scaled units to the fourth power.
///
/// `None` is upstream's `false`, returned for a degenerate polygon of fewer than
/// three points, in which case `sm` is left at `(0, 0)` — the callers key off the
/// `bool`, not off `sm`.
///
/// The polygon is made counter-clockwise first, so a hole (stored clockwise)
/// yields a *positive* moment that [`comp_second_moment_expolygon`] then subtracts.
fn comp_second_moment_polygon(poly: &Polygon) -> Option<crate::point::Vec2d> {
    let mut poly = poly.clone();
    if poly.is_clockwise() {
        poly.make_counter_clockwise();
    }
    let mut sm = crate::point::Vec2d::new(0., 0.);
    if poly.points.len() >= 3 {
        let mut p1 = poly.points[poly.points.len() - 1].to_vec2d();
        for p in &poly.points {
            let p2 = p.to_vec2d();
            let a = crate::point::cross2(p1, p2);
            sm.x += (p1.y * p1.y + p1.y * p2.y + p2.y * p2.y) * a / 12.;
            sm.y += (p1.x * p1.x + p1.x * p2.x + p2.x * p2.x) * a / 12.;
            p1 = p2;
        }
        return Some(sm);
    }
    None
}

/// `struct ExPolyProp`: the area, centroid and centroidal second moment of one
/// expolygon. (Upstream spells the first field `aera`.)
#[derive(Clone, Copy, Debug)]
struct ExPolyProp {
    area: f64,
    centroid: crate::point::Vec2d,
    second_moment_of_area_respect_to_centroid: crate::point::Vec2d,
}

/// `compSecondMoment(const ExPolygon& expoly, ExPolyProp& expolyProp)`.
///
/// Holes contribute a negative area (they are stored clockwise, so
/// `Polygon::area()` is negative) and their moment is subtracted, then the whole
/// is shifted to the centroid by the parallel-axis theorem.
///
/// Upstream quirk, preserved: the centroid comes from `Polygon::centroid()`, which
/// **rounds to the integer scaled grid** before the moment is shifted onto it, so
/// the shift carries up to half a scaled unit of error. Faithful, not fixed.
fn comp_second_moment_expolygon(expoly: &ExPolygon) -> Option<ExPolyProp> {
    let mut area = expoly.contour.area();
    let contour_centroid = expoly.contour.centroid().to_vec2d();
    let mut cent = crate::point::Vec2d::new(contour_centroid.x * area, contour_centroid.y * area);
    let mut sm = comp_second_moment_polygon(&expoly.contour)?;

    for hole in &expoly.holes {
        let a = hole.area();
        area += hole.area();
        let hole_centroid = hole.centroid().to_vec2d();
        cent.x += hole_centroid.x * a;
        cent.y += hole_centroid.y * a;
        if let Some(smh) = comp_second_moment_polygon(hole) {
            sm.x += -smh.x;
            sm.y += -smh.y;
        }
    }

    cent.x /= area;
    cent.y /= area;
    sm.x -= cent.y * cent.y * area;
    sm.y -= cent.x * cent.x * area;
    Some(ExPolyProp {
        area,
        centroid: cent,
        second_moment_of_area_respect_to_centroid: sm,
    })
}

/// `compSecondMoment(const ExPolygons& expolys, double& smExpolysX, double& smExpolysY)`:
/// the second moment of a set of expolygons about their common centroid.
///
/// `None` is upstream's `false` — an empty input, or one where every expolygon was
/// degenerate.
fn comp_second_moment_expolygons(expolys: &ExPolygons) -> Option<(f64, f64)> {
    if expolys.is_empty() {
        return None;
    }
    let props: Vec<ExPolyProp> = expolys.iter().filter_map(comp_second_moment_expolygon).collect();
    if props.is_empty() {
        return None;
    }
    let mut total_area = 0.;
    let mut static_moment = crate::point::Vec2d::new(0., 0.);
    for prop in &props {
        total_area += prop.area;
        static_moment.x += prop.centroid.x * prop.area;
        static_moment.y += prop.centroid.y * prop.area;
    }
    let total_centroid_x = static_moment.x / total_area;
    let total_centroid_y = static_moment.y / total_area;

    let mut sm_expolys_x = 0.;
    let mut sm_expolys_y = 0.;
    for prop in &props {
        let delta_x = prop.centroid.x - total_centroid_x;
        let delta_y = prop.centroid.y - total_centroid_y;
        sm_expolys_x += prop.second_moment_of_area_respect_to_centroid.x + prop.area * delta_y * delta_y;
        sm_expolys_y += prop.second_moment_of_area_respect_to_centroid.y + prop.area * delta_x * delta_x;
    }
    Some((sm_expolys_x, sm_expolys_y))
}

/// `configBrimWidthByVolumeGroups(adhesion, maxSpeed, modelVolumePtrs, expolys, groupHeight)`:
/// **the auto-brim decision**. Returns `(brim width in mm, group height in mm)`.
///
/// The model is a part tipping about the edge of its own footprint. Two candidate
/// widths are formed and the larger is taken:
///
/// * a *tipping* term, `height / I * bbox_extent * height / 1920 * maxSpeed`,
///   which grows with height and print speed and falls with the second moment of
///   the footprint — a tall part on a small or slender base scores high;
/// * a *thermal* term, `diag * 8 / thermalLengthRef * min(height, 30) / 30`, which
///   grows with the footprint's diagonal and is normalised by the filament's
///   reference thermal length (200 mm for PLA, 100 mm for PETG, 1000 mm for TPU),
///   so a warp-prone filament over a large footprint scores high.
///
/// The result is clamped to 18 mm and to `1.5 * diag`, scaled by the filament's
/// adhesion coefficient, and then passed through **two thresholds that are the
/// whole point of the function**:
///
/// * `brim_width < 5 && brim_width < 1.5 * diag` collapses to **0** — "small brims
///   are omitted". This is what makes upstream lay no brim at all on ordinary
///   parts: a 20 mm calibration cube in PLA at 300 mm/s scores about 0.75 mm.
/// * `brim_width > 18` clamps back to 18 — "large brims are omitted", already
///   guaranteed by the `min` above except when `adhesion > 1` (PETG, PCTG) scales
///   it past the clamp.
///
/// Upstream quirk, preserved: `Ixx`/`Iyy` start at `-1e30` and stay there when the
/// group has no first-layer slices or every slice is degenerate. `height / -1e30`
/// is then a tiny negative number, the tipping term goes negative and loses the
/// `max`, so a degenerate group falls back to the thermal term alone.
///
/// Upstream quirk, preserved: the height is the merged bounding box of the
/// group's *model part* volumes only, and it is taken from the raw mesh through
/// `instances.front()` — so the first instance's transform decides the height for
/// every instance.
///
/// Not ported: the `BOOST_LOG_TRIVIAL(info)` trace of the intermediate terms.
fn config_brim_width_by_volume_groups(
    adhesion: f64,
    max_speed: f64,
    model_object: &crate::model::ModelObject,
    group_volume_idxs: &[usize],
    expolys: &ExPolygons,
    extruder_params: &BTreeMap<usize, ExtruderParams>,
) -> (f64, f64) {
    // Height of a group of volumes.
    let mut merged_bbx = crate::bounding_box::BoundingBoxf3::new();
    for &volume_idx in group_volume_idxs {
        let volume = &model_object.volumes[volume_idx];
        if volume.is_model_part() {
            let t = if !model_object.instances.is_empty() {
                *model_object.instances[0].get_matrix() * *volume.get_matrix()
            } else {
                *volume.get_matrix()
            };
            let bbox = volume.mesh().transformed_bounding_box(&t);
            merged_bbx.merge_bbox(&bbox);
        }
    }
    let bbox_size = merged_bbx.size();
    let height = bbox_size.z;
    let group_height = height;

    // Second moment of the expolygons of the first layer of the volume group.
    let mut ixx = -1.0e30;
    let mut iyy = -1.0e30;
    if !expolys.is_empty() {
        match comp_second_moment_expolygons(expolys) {
            Some((x, y)) => {
                ixx = x;
                iyy = y;
            }
            None => {
                ixx = -1.0e30;
                iyy = -1.0e30;
            }
        }
    }
    let sf = scaling_factor();
    ixx = ixx * sf * sf * sf * sf;
    iyy = iyy * sf * sf * sf * sf;

    // Bounding box of the expolygons of the first layer of the volume group.
    let mut bbox2 = crate::bounding_box::BoundingBox::new();
    for expoly in expolys {
        bbox2.merge_bbox(&crate::polygon::get_extents(&expoly.contour));
    }
    let bbox_x = bbox2.size().x as f64;
    let bbox_y = bbox2.size().y as f64;
    let thermal_length = (bbox_x * bbox_x + bbox_y * bbox_y).sqrt() * sf;
    let extruder_ids: Vec<i32> = group_volume_idxs
        .iter()
        .map(|&i| model_object.volume_extruder_id(i))
        .collect();
    let thermal_length_ref = crate::model::Model::get_thermal_length_of_group(&extruder_ids, extruder_params);

    let height_to_area = cpp_max(height / ixx * (bbox_y * sf), height / iyy * (bbox_x * sf)) * height / 1920.;
    let mut brim_width = adhesion
        * cpp_min(
            cpp_min(
                cpp_max(
                    height_to_area * max_speed,
                    thermal_length * 8. / thermal_length_ref * cpp_min(height, 30.) / 30.,
                ),
                18.,
            ),
            1.5 * thermal_length,
        );
    // BBS: small brims are omitted.
    if brim_width < 5. && brim_width < 1.5 * thermal_length {
        brim_width = 0.;
    }
    // BBS: large brims are omitted.
    if brim_width > 18. {
        brim_width = 18.;
    }

    (brim_width, group_height)
}

/// `outer_inner_brim_area(print, no_brim_offset, brimAreaMap, supportBrimAreaMap, objPrintVec, printExtruders)`.
///
/// `obj_print_vec` is upstream's `(object id, first-layer wall extruder + 1)`
/// pairs in print order and `print_extruders` the 0-based extruders used on the
/// first layer; both come from `ToolOrdering`, which is not ported — see
/// [`object_print_vec`] and [`print_extruders_first_layer`].
///
/// The support half of upstream's loop is a no-op in this port: the support
/// generator is a stub, so `PrintObject::support_layers()` is empty. Even
/// upstream the two `brim_area_support` blocks are commented out ("Brim will not
/// be generated for supports"), so the only thing that half contributes is
/// `no_brim_area`.
#[allow(clippy::too_many_arguments)]
fn outer_inner_brim_area(
    print: &Print,
    no_brim_offset: f32,
    brim_area_map: &mut BTreeMap<ObjectId, ExPolygons>,
    support_brim_area_map: &mut BTreeMap<ObjectId, ExPolygons>,
    obj_print_vec: &[(ObjectId, u32)],
    print_extruders: &[u32],
) -> ExPolygons {
    let Some(Ok(flow)) = print.brim_flow() else {
        return ExPolygons::new();
    };

    let mut brim_area = ExPolygons::new();
    let mut no_brim_area = ExPolygons::new();
    let mut holes = Polygons::new();

    let mut brim_to_write: BTreeMap<ObjectId, BrimWritten> = BTreeMap::new();
    for (id, _) in obj_print_vec {
        brim_to_write.insert(*id, BrimWritten { obj: true, sup: true });
    }

    // `Model::extruderParamsMap` / `Model::printSpeedMap`. Upstream fills these
    // process-wide statics from the full config immediately before
    // `Print::process()` (`OrcaSlicer.cpp` for the CLI); here they are built from
    // the same config at the one place that reads them. `filament_count` is the
    // number of filaments on the plate, i.e. the length of `filament_type`.
    let extruder_params = crate::model::Model::set_extruder_params(
        print.full_print_config(),
        print.config().filament_type().len(),
    );
    let print_speed_map = crate::model::Model::set_print_speed_table(print.full_print_config());

    let mut object_islands = ExPolygons::new();
    for extruder_no in print_extruders.iter().map(|e| e + 1) {
        for (object_id, object_extruder) in obj_print_vec {
            let Some(object) = print.objects().iter().find(|o| o.id() == *object_id) else {
                continue;
            };
            let brim_type = object.config().brim_type();
            let brim_offset = scale_(object.config().brim_object_gap()) as f32;
            let flow_width = flow.scaled_spacing() as f64 * scaling_factor();
            // `float brim_width` upstream: the configured width, which the
            // `btAutoBrim` branch below overwrites per volume group and which then
            // *persists* into the next group — so a group whose estimate is not
            // recomputed (an empty `groupVolumePtrs`) reuses the previous group's
            // width, not the configured one. Upstream quirk, preserved.
            let mut brim_width =
                scale_((object.config().brim_width() / flow_width / 2.).floor() * flow_width * 2.) as f32;
            let scaled_flow_width = flow.scaled_spacing() as f32;
            // `const float scaled_additional_brim_width = scale_(floor(5 / flowWidth / 2) * flowWidth * 2);`
            let scaled_additional_brim_width =
                scale_((5. / flow_width / 2.).floor() * flow_width * 2.) as f32;
            // `const float scaled_half_min_adh_length = scale_(1.1);` — half the
            // shortest area-to-perimeter ratio (1.1 mm) BBS considers enough
            // first-layer adhesion on its own.
            let scaled_half_min_adh_length = scale_(1.1) as f32;
            let has_brim_auto = brim_type == BrimType::AutoBrim;
            let use_auto_brim_ears = brim_type == BrimType::Ear;
            // `btPainted` needs `ModelObject::brim_points`; see the module doc.
            let use_brim_ears = false;
            let has_inner_brim = brim_type == BrimType::InnerOnly
                || brim_type == BrimType::OuterAndInner
                || use_auto_brim_ears
                || use_brim_ears;
            let has_outer_brim = brim_type == BrimType::OuterOnly
                || brim_type == BrimType::OuterAndInner
                || brim_type == BrimType::AutoBrim
                || use_auto_brim_ears
                || use_brim_ears;
            let ear_detection_length = scaled(object.config().brim_ears_detection_length());
            let brim_ears_max_angle = object.config().brim_ears_max_angle();
            // "ORCA: Select brim base slices from EFC-compensated outline when
            // enabled" (`3dc80593b`). Off -- the default -- this is
            // `object->layers().front()->lslices`, exactly what the whole
            // function used before v2.3.2, which is why the 1145-line diff
            // leaves the default path alone.
            let use_efc_outline = use_brim_efc_outline(object);
            let brim_slices: ExPolygons = if use_efc_outline {
                get_print_object_bottom_layer_expolygons(object)
            } else {
                object
                    .layers()
                    .first()
                    .map(|l| l.lslices.clone())
                    .unwrap_or_default()
            };

            let mut brim_area_object = ExPolygons::new();
            let mut no_brim_area_object = ExPolygons::new();
            let mut holes_object = Polygons::new();

            if *object_extruder == extruder_no && brim_to_write[object_id].obj {
                let adhesion = get_adhesion_coeff(print, object, &extruder_params);
                let max_speed = match print.model_object_of(object) {
                    Some(model_object) => crate::model::Model::find_max_speed(model_object, &print_speed_map),
                    None => print_speed_map.max_speed,
                };
                // BBS generates the brims per volume group;
                // `PrintObject::first_layer_obj_groups()` is what
                // `groupingVolumesForBrim` produced.
                for volume_group in object.first_layer_obj_groups() {
                    // Upstream resolves `volumeGroup.volume_ids` against the
                    // shared object's `ModelVolume*`s; `m_shared_object` is not
                    // ported, so this is always the object's own model object.
                    let model_object = print.model_object_of(object);
                    let group_volume_idxs: Vec<usize> = match model_object {
                        Some(model_object) => volume_group
                            .volume_ids
                            .iter()
                            .filter_map(|volume_id| {
                                model_object.volumes.iter().position(|v| v.id() == *volume_id)
                            })
                            .collect(),
                        None => Vec::new(),
                    };
                    if group_volume_idxs.is_empty() {
                        continue;
                    }
                    let mut group_height = 0.;
                    // Config brim width in auto-brim mode.
                    if has_brim_auto {
                        let (brim_width_raw, height) = config_brim_width_by_volume_groups(
                            adhesion,
                            max_speed,
                            model_object.expect("group_volume_idxs is non-empty"),
                            &group_volume_idxs,
                            &volume_group.slices,
                            &extruder_params,
                        );
                        group_height = height;
                        brim_width =
                            scale_((brim_width_raw / flow_width / 2.).floor() * flow_width * 2.) as f32;
                    }
                    // "ORCA: When using EFC outline, restrict per-volume-group
                    // slices to the EFC-adjusted bottom footprint to keep brim
                    // width heuristics consistent."
                    let volume_group_slices_efc: ExPolygons = if use_efc_outline {
                        intersection_ex(
                            brim_slices.as_slice(),
                            volume_group.slices.as_slice(),
                            ApplySafetyOffset::No,
                        )
                    } else {
                        ExPolygons::new()
                    };
                    let volume_group_slices: &ExPolygons = if use_efc_outline {
                        &volume_group_slices_efc
                    } else {
                        &volume_group.slices
                    };
                    for ex_poly in volume_group_slices {
                        // BBS: additional brim width will be added if the part's
                        // adhesion area is too small and no brim was generated.
                        let mut brim_width_mod =
                            if f64::from(brim_width) < scale_(5.) && has_brim_auto && group_height > 10. {
                                if (ex_poly.area() / ex_poly.contour.length())
                                    < f64::from(scaled_half_min_adh_length)
                                    && brim_width < scaled_flow_width
                                {
                                    brim_width + scaled_additional_brim_width
                                } else {
                                    brim_width
                                }
                            } else {
                                brim_width
                            };
                        // BBS: the brim width should be limited to the 1.5x
                        // bounding box size of a single polygon. (The comment says
                        // 1.5x; the code clamps to 1.0x the larger extent.)
                        if has_brim_auto {
                            let bbox2 = crate::polygon::get_extents(&ex_poly.contour);
                            let limit = std::cmp::max(bbox2.size().x, bbox2.size().y) as f32;
                            // `std::min`: `b < a ? b : a`.
                            if limit < brim_width_mod {
                                brim_width_mod = limit;
                            }
                        }
                        let brim_width_mod =
                            (brim_width_mod / scaled_flow_width / 2.).floor() * scaled_flow_width * 2.;

                        let mut ex_poly_holes_reversed = ex_poly.holes.clone();
                        polygons_reverse(&mut ex_poly_holes_reversed);

                        if has_outer_brim {
                            // BBS: the inner and outer boundaries are offset from
                            // the same polygon in case of a round-off error.
                            let inner_expoly = offset_ex_jt(
                                &ex_poly.contour,
                                brim_offset,
                                JoinType::Round,
                                scaled_resolution(),
                            );
                            let outer_expoly = if use_auto_brim_ears {
                                let size_ear =
                                    (brim_width_mod - brim_offset - flow.scaled_spacing() as f32) as CoordT;
                                make_brim_ears_auto(
                                    &inner_expoly,
                                    size_ear,
                                    ear_detection_length,
                                    brim_ears_max_angle,
                                    true,
                                )
                            } else {
                                offset_ex_jt(
                                    inner_expoly.as_slice(),
                                    brim_width_mod,
                                    JoinType::Round,
                                    scaled_resolution(),
                                )
                            };
                            expolygons_append(
                                &mut brim_area_object,
                                &diff_ex(
                                    outer_expoly.as_slice(),
                                    inner_expoly.as_slice(),
                                    ApplySafetyOffset::No,
                                ),
                            );
                        }
                        if has_inner_brim {
                            let inner_expoly = crate::clipper_utils::offset_ex(
                                ex_poly_holes_reversed.as_slice(),
                                -brim_width - brim_offset,
                            );
                            let outer_expoly = if use_auto_brim_ears {
                                let size_ear =
                                    (brim_width - brim_offset - flow.scaled_spacing() as f32) as CoordT;
                                make_brim_ears_auto(
                                    &crate::clipper_utils::offset_ex(
                                        ex_poly_holes_reversed.as_slice(),
                                        -brim_offset,
                                    ),
                                    size_ear,
                                    ear_detection_length,
                                    brim_ears_max_angle,
                                    false,
                                )
                            } else {
                                crate::clipper_utils::offset_ex(
                                    ex_poly_holes_reversed.as_slice(),
                                    -brim_offset,
                                )
                            };
                            expolygons_append(
                                &mut brim_area_object,
                                &intersection_ex(
                                    &diff_ex(
                                        outer_expoly.as_slice(),
                                        inner_expoly.as_slice(),
                                        ApplySafetyOffset::No,
                                    )[..],
                                    ex_poly_holes_reversed.as_slice(),
                                    ApplySafetyOffset::No,
                                ),
                            );
                        }
                        if !has_inner_brim {
                            // BBS: the brim should stay apart from the holes.
                            expolygons_append(
                                &mut no_brim_area_object,
                                &diff_ex(
                                    ex_poly_holes_reversed.as_slice(),
                                    &crate::clipper_utils::offset_ex(
                                        ex_poly_holes_reversed.as_slice(),
                                        -no_brim_offset,
                                    )[..],
                                    ApplySafetyOffset::No,
                                ),
                            );
                        }
                        if !has_outer_brim {
                            expolygons_append(
                                &mut no_brim_area_object,
                                &diff_ex(
                                    &offset(&ex_poly.contour, no_brim_offset)[..],
                                    ex_poly_holes_reversed.as_slice(),
                                    ApplySafetyOffset::No,
                                ),
                            );
                        }
                        polygons_append(&mut holes_object, &ex_poly_holes_reversed);
                    }
                }
                let object_island = offset_ex_jt(
                    brim_slices.as_slice(),
                    brim_offset,
                    JoinType::Round,
                    scaled_resolution(),
                );
                expolygons_append(&mut no_brim_area_object, &object_island);

                if let Some(w) = brim_to_write.get_mut(object_id) {
                    w.obj = false;
                }
                for instance in object.instances() {
                    if !brim_area_object.is_empty() {
                        append_and_translate_ex_to_map(
                            &brim_area,
                            &brim_area_object,
                            instance,
                            *object_id,
                            brim_area_map,
                        );
                    }
                    append_and_translate_ex(&mut no_brim_area, &no_brim_area_object, instance);
                    append_and_translate_p(&mut holes, &holes_object, instance);
                    append_and_translate_ex(&mut object_islands, &object_island, instance);
                }
                if let Some(area) = brim_area_map.get(object_id) {
                    let area = area.clone();
                    expolygons_append(&mut brim_area, &area);
                }
            }
            // The support half of the loop contributes nothing; see the doc.
        }
    }
    // `holes` is accumulated but never read by upstream's tail either.
    let _ = holes;

    // The per-extruder printable-area trimming and the fake wipe tower are not
    // ported; both only add to `no_brim_area` (see the module doc).
    let extruder_no_brim_area = no_brim_area;
    let object_ids: Vec<ObjectId> = print.objects().iter().map(|o| o.id()).collect();
    for id in &object_ids {
        if let Some(area) = brim_area_map.get(id) {
            let trimmed = diff_ex(
                area.as_slice(),
                extruder_no_brim_area.as_slice(),
                ApplySafetyOffset::No,
            );
            brim_area_map.insert(*id, trimmed);
        }
        if let Some(area) = support_brim_area_map.get(id) {
            let trimmed = diff_ex(
                area.as_slice(),
                extruder_no_brim_area.as_slice(),
                ApplySafetyOffset::No,
            );
            support_brim_area_map.insert(*id, trimmed);
        }
    }

    brim_area.clear();
    for id in &object_ids {
        // BBS: the brim must touch at least one object island or brim area.
        if !brim_area_map.contains_key(id) {
            continue;
        }
        // The other objects' brim areas.
        let mut other_ex_polys = ExPolygons::new();
        for other_id in &object_ids {
            if other_id != id {
                if let Some(a) = brim_area_map.get(other_id) {
                    let a = a.clone();
                    expolygons_append(&mut other_ex_polys, &a);
                }
            }
        }
        let temp_area = brim_area_map.remove(id).unwrap_or_default();
        let mut kept = ExPolygons::new();
        for ia in 0..temp_area.len() {
            // This object's other brim areas.
            let other_ex_poly: ExPolygons = temp_area
                .iter()
                .enumerate()
                .filter(|(iao, _)| *iao != ia)
                .map(|(_, ex)| ex.clone())
                .collect();
            let offseted_ta = offset_ex_jt(
                &temp_area[ia],
                flow.scaled_spacing() as f32 * 2.,
                JoinType::Round,
                scaled_resolution(),
            );
            if !intersection_ex(
                offseted_ta.as_slice(),
                object_islands.as_slice(),
                ApplySafetyOffset::No,
            )
            .is_empty()
                || !intersection_ex(
                    offseted_ta.as_slice(),
                    other_ex_poly.as_slice(),
                    ApplySafetyOffset::No,
                )
                .is_empty()
                || !intersection_ex(
                    offseted_ta.as_slice(),
                    other_ex_polys.as_slice(),
                    ApplySafetyOffset::No,
                )
                .is_empty()
            {
                kept.push(temp_area[ia].clone());
            }
        }
        expolygons_append(&mut brim_area, &kept);
        brim_area_map.insert(*id, kept);
    }
    brim_area
}

// ---------------------------------------------------------------------------
// Brim infill
// ---------------------------------------------------------------------------

/// `optimize_polylines_by_reversing(Polylines *polylines)`: flip the orientation
/// of the open polylines to minimize the travel distance.
fn optimize_polylines_by_reversing(polylines: &mut Polylines) {
    for poly_idx in 1..polylines.len() {
        let Some(prev_last) = polylines[poly_idx - 1].points.last().copied() else {
            continue;
        };
        let next = &polylines[poly_idx];
        if next.points.is_empty() || next.is_closed() {
            continue;
        }
        let dist_to_start = (next.points[0] - prev_last).norm();
        let dist_to_end = (*next.points.last().unwrap() - prev_last).norm();
        if dist_to_end < dist_to_start {
            polylines[poly_idx].reverse();
        }
    }
}

/// `connect_brim_lines(Polylines &&polylines, const Polygons &brim_area, float max_connection_length)`.
///
/// Connect the successive polylines when they are open and their ends are closer
/// than `max_connection_length`, provided the connecting segment does not cross a
/// brim centerline. Empty polylines are removed.
pub fn connect_brim_lines(
    mut polylines: Polylines,
    brim_area: &Polygons,
    max_connection_length: f32,
) -> Polylines {
    if polylines.is_empty() {
        return Polylines::new();
    }
    let mut bbox = crate::polyline::get_extents_polylines(&polylines);
    bbox.merge_bbox(&crate::polygon::get_extents_polygons(brim_area));
    let bbox = bbox.inflated(scaled_epsilon());

    // Upstream builds the grid straight over `polylines` and then mutates that
    // same vector (`append(prev.points, std::move(next.points))` reallocates the
    // buffer the grid's `Contour` points into). The grid is only ever meant to
    // describe the *original* centerlines, so the port snapshots them; that is
    // what upstream reads before its own buffers move, and it removes the
    // aliasing.
    let grid_polylines = polylines.clone();
    let mut grid = edge_grid::Grid::with_bbox(bbox);
    grid.create_from_polygons_and_polylines(brim_area, &grid_polylines, scale_(10.) as CoordT);

    // Skip the initial empty lines.
    let mut poly_idx = 0usize;
    while poly_idx < polylines.len() && polylines[poly_idx].points.is_empty() {
        poly_idx += 1;
    }
    if poly_idx >= polylines.len() {
        return Polylines::new();
    }
    poly_idx += 1;
    let mut end = poly_idx;
    let max_connection_length2 = (max_connection_length as f64) * (max_connection_length as f64);
    while poly_idx < polylines.len() {
        if !polylines[poly_idx].points.is_empty() {
            let mut connect = false;
            let prev_closed = polylines[end - 1].is_closed();
            let next_closed = polylines[poly_idx].is_closed();
            if !prev_closed && !next_closed {
                let a = *polylines[end - 1].points.last().unwrap();
                let b = polylines[poly_idx].points[0];
                let d = a - b;
                let dist2 = d.norm() * d.norm();
                if dist2 <= max_connection_length2 {
                    let mut brim_line = Line::new(a, b);
                    // Shrink the connection line to avoid collisions with the
                    // brim centerlines.
                    brim_line.extend(-scaled_epsilon());
                    connect = !grid_line_intersects(&grid, &brim_line);
                }
            }
            if connect {
                let next_points = std::mem::take(&mut polylines[poly_idx].points);
                polylines[end - 1].points.extend(next_points);
            } else {
                if end < poly_idx {
                    let taken = std::mem::take(&mut polylines[poly_idx]);
                    polylines[end] = taken;
                }
                end += 1;
            }
        }
        poly_idx += 1;
    }
    polylines.truncate(end);
    polylines
}

/// The `Visitor` of `connect_brim_lines`: does `brim_line` cross any segment
/// stored in the grid?
fn grid_line_intersects(grid: &edge_grid::Grid<'_>, brim_line: &Line) -> bool {
    let mut intersect = false;
    let mut visitor = |iy, ix| {
        // Called with the row and column of a grid cell intersected by the line.
        for it in grid.cell_data_range(iy, ix) {
            let (s0, s1) = grid.segment(*it);
            if segments_intersect(s0, s1, brim_line.a, brim_line.b) {
                intersect = true;
                return false;
            }
        }
        // Continue traversing the grid along the edge.
        true
    };
    grid.visit_cells_intersecting_line(brim_line.a, brim_line.b, &mut visitor);
    intersect
}

/// `tryExPolygonOffset(const ExPolygons islandAreaEx, const Print &print)`:
/// concentric loops filling the brim area.
///
/// Upstream quirk, preserved: the loop `for (size_t i = 0; !islands_ex.empty(); ++i)`
/// never reads `i` — it runs until the successive `-1.3` / `+0.3` spacing offsets
/// erode the area to nothing.
pub fn try_expolygon_offset(island_area_ex: &ExPolygons, flow: &Flow) -> Polygons {
    let mut loops = Polygons::new();
    // `double resolution = 0.0125 / SCALING_FACTOR;`
    let resolution = 0.0125 / scaling_factor();
    let mut islands_ex = island_area_ex.clone();
    for poly_ex in islands_ex.iter_mut() {
        poly_ex.douglas_peucker(resolution);
    }
    islands_ex = offset_ex_jt(
        islands_ex.as_slice(),
        -0.5 * flow.scaled_spacing() as f32,
        JoinType::Round,
        resolution,
    );
    while !islands_ex.is_empty() {
        for poly_ex in islands_ex.iter_mut() {
            poly_ex.douglas_peucker(resolution);
        }
        polygons_append(&mut loops, &crate::expolygon::to_polygons_expolygons(&islands_ex));
        islands_ex = offset_ex_jt(
            islands_ex.as_slice(),
            -1.3 * flow.scaled_spacing() as f32,
            JoinType::Round,
            resolution,
        );
        for poly_ex in islands_ex.iter_mut() {
            poly_ex.douglas_peucker(resolution);
        }
        islands_ex = offset_ex_jt(
            islands_ex.as_slice(),
            0.3 * flow.scaled_spacing() as f32,
            JoinType::Round,
            resolution,
        );
    }
    loops
}

/// `makeBrimInfill(const ExPolygons &singleBrimArea, const Print &print, const Polygons &islands_area)`.
///
/// Upstream quirk, preserved: `islands_area` is *unused* — the
/// `intersection_pl(..., islands_area)` that would consume it is commented out.
/// It is kept in the signature because upstream still passes it.
pub fn make_brim_infill(
    single_brim_area: &ExPolygons,
    flow: &Flow,
    first_layer_height: f64,
    _islands_area: &Polygons,
) -> ExtrusionEntityCollection {
    let loops = try_expolygon_offset(single_brim_area, flow);
    let loops = union_pt_chained_outside_in(&loops);

    // Upstream chains each polyline on its own under `tbb::parallel_for` and then
    // concatenates the per-level results in order, which is the same as chaining
    // each single-element list in sequence.
    let loops_pl = crate::polygon::to_polylines(&loops);
    let mut all_loops: Polylines = Vec::with_capacity(loops_pl.len());
    for pl in loops_pl {
        all_loops.extend(chain_polylines(vec![pl], None));
    }

    // Flip the orientation of the open polylines to minimize the travel distance.
    optimize_polylines_by_reversing(&mut all_loops);
    let all_loops = connect_brim_lines(
        all_loops,
        &expand(single_brim_area.as_slice(), scaled_epsilon() as f32),
        flow.scaled_spacing() as f32 * 2.,
    );

    // BBS finally applies the plate offset here; `Print::get_plate_origin()` is
    // multi-plate bookkeeping the port does not carry, and it is zero for a
    // single plate.
    let mut brim = ExtrusionEntityCollection::new();
    let mm3_per_mm = flow.mm3_per_mm().unwrap_or(0.);
    extrusion_entities_append_loops_and_paths(
        &mut brim.entities,
        all_loops,
        ExtrusionRole::Brim,
        mm3_per_mm,
        flow.width(),
        first_layer_height as f32,
    );
    brim
}

// ---------------------------------------------------------------------------
// make_brim
// ---------------------------------------------------------------------------

/// `make_brim(print, try_cancel, islands_area, brimMap, supportBrimMap, objPrintVec, printExtruders)`.
///
/// Returns `islands_area` — the brim area the caller merges into the final
/// first-layer convex hull — and fills `brim_map` / `support_brim_map`.
pub fn make_brim(
    print: &Print,
    brim_map: &mut BTreeMap<ObjectId, ExtrusionEntityCollection>,
    support_brim_map: &mut BTreeMap<ObjectId, ExtrusionEntityCollection>,
) -> Polygons {
    let Some(Ok(flow)) = print.brim_flow() else {
        return Polygons::new();
    };
    let obj_print_vec = object_print_vec(print);
    let print_extruders = print_extruders_first_layer(print);

    let mut brim_area_map: BTreeMap<ObjectId, ExPolygons> = BTreeMap::new();
    let mut support_brim_area_map: BTreeMap<ObjectId, ExPolygons> = BTreeMap::new();
    let islands_area_ex = outer_inner_brim_area(
        print,
        flow.scaled_spacing() as f32,
        &mut brim_area_map,
        &mut support_brim_area_map,
        &obj_print_vec,
        &print_extruders,
    );

    let islands_area = crate::expolygon::to_polygons_expolygons(&islands_area_ex);
    let first_layer_height = print.skirt_first_layer_height();
    for (id, area) in &brim_area_map {
        if !area.is_empty() {
            brim_map.insert(
                *id,
                make_brim_infill(area, &flow, first_layer_height, &islands_area),
            );
        }
    }
    for (id, area) in &support_brim_area_map {
        if !area.is_empty() {
            support_brim_map.insert(
                *id,
                make_brim_infill(area, &flow, first_layer_height, &islands_area),
            );
        }
    }
    islands_area
}

/// `objPrintVec` from `Print::_make_brim`'s call site: one `(object id,
/// first-layer wall extruder + 1)` pair per object, in print order.
///
/// Upstream builds the order from `chain_print_object_instances` /
/// `sort_object_instances_by_model_order` (`ToolOrdering`), then looks the
/// extruder up in `getObjectExtruderMap`. Only the *extruder* half is compared by
/// [`outer_inner_brim_area`]; the order decides which object claims an
/// overlapping brim area first. The port keeps `getObjectExtruderMap` faithful
/// and walks `Print::objects()`, which is `chain_print_object_instances`'s input
/// order.
pub fn object_print_vec(print: &Print) -> Vec<(ObjectId, u32)> {
    use crate::flow::FlowRole;
    let n_filaments = print.config().filament_diameter().len() as u32;
    let mut out = Vec::with_capacity(print.objects().len());
    for object in print.objects() {
        let shared = object
            .shared_regions_id()
            .and_then(|id| print.shared_regions().get(id));
        let mut first_extruder = n_filaments;
        if let Some(layer) = object.layers().first() {
            for layerm in layer.regions() {
                if layerm.has_extrusions() {
                    if let Some(region) =
                        shared.and_then(|s| s.all_regions.get(layerm.print_object_region_id()))
                    {
                        if let Some(e) = region.extruder(FlowRole::ExternalPerimeter) {
                            first_extruder = first_extruder.min(e);
                        }
                    }
                }
            }
        }
        out.push((object.id(), first_extruder));
    }
    out
}

/// `printExtruders` from `Print::_make_brim`'s call site: the extruders used on
/// the first layer, 0-based.
///
/// Upstream reads `tool_ordering.tools_for_layer(first_layer).extruders`.
/// `ToolOrdering` is not ported, so this falls back to every extruder the print
/// uses ([`Print::extruders`]) — a superset of the first layer's, which only
/// affects the order in which [`outer_inner_brim_area`]'s outer loop visits the
/// objects when several extruders are in play.
pub fn print_extruders_first_layer(print: &Print) -> Vec<u32> {
    let seen: BTreeSet<u32> = print.extruders(false).into_iter().collect();
    let mut out: Vec<u32> = seen.into_iter().collect();
    if out.is_empty() {
        out.push(0);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(cx: f64, cy: f64, s: f64) -> ExPolygon {
        let h = s / 2.;
        ExPolygon::from_contour(Polygon::from_points(vec![
            Point::new_scale(cx - h, cy - h),
            Point::new_scale(cx + h, cy - h),
            Point::new_scale(cx + h, cy + h),
            Point::new_scale(cx - h, cy + h),
        ]))
    }

    fn brim_flow() -> Flow {
        Flow::new(0.45, 0.2, 0.4).expect("flow")
    }

    #[test]
    fn try_expolygon_offset_fills_a_square_with_nested_loops() {
        let loops = try_expolygon_offset(&vec![square(0., 0., 10.)], &brim_flow());
        assert!(!loops.is_empty(), "no concentric loops");
        let areas: Vec<f64> = loops.iter().map(|p| p.area()).collect();
        assert!(
            areas.windows(2).all(|w| w[1] < w[0]),
            "loops are not nested: {areas:?}"
        );
    }

    #[test]
    fn brim_ears_auto_keeps_short_contours() {
        // A square decimates to 5 closed points, which is not > 4, so the
        // original contour is kept and every convex corner gets an ear.
        let ears = make_brim_ears_auto(&vec![square(0., 0., 20.)], scaled(1.), scaled(5.), 125., true);
        assert_eq!(ears.len(), 4, "one ear per convex corner");
        for ear in &ears {
            assert_eq!(ear.contour.points.len(), POLY_SIDE_COUNT);
        }
    }

    #[test]
    fn make_brim_ears_auto_is_empty_without_a_size() {
        assert!(make_brim_ears_auto(&vec![square(0., 0., 20.)], 0, scaled(5.), 125., true).is_empty());
    }

    #[test]
    fn make_brim_infill_emits_brim_extrusions() {
        let area =
            vec![diff_ex(
                &crate::clipper_utils::offset_ex(
                    std::slice::from_ref(&square(0., 0., 20.)),
                    scaled(3.) as f32,
                )[..],
                std::slice::from_ref(&square(0., 0., 20.)),
                ApplySafetyOffset::No,
            )
            .remove(0)];
        let brim = make_brim_infill(&area, &brim_flow(), 0.2, &Polygons::new());
        assert!(!brim.entities.is_empty(), "no brim extrusions");
    }

    // -----------------------------------------------------------------------
    // The btAutoBrim decision, against the OrcaSlicer ground truth
    // -----------------------------------------------------------------------
    //
    // The whole point of `config_brim_width_by_volume_groups` is *whether* a brim
    // exists, so the tests below slice real accuracy fixtures with the real BBL
    // P1S profile trio (which pins `brim_type = auto_brim`, `brim_width = 5`) and
    // compare against the brim OrcaSlicer actually laid in the matching
    // ground-truth file.
    //
    // Of the 56 ground-truth files, exactly six carry a `; FEATURE: Brim` block:
    // M6-P1, M6-P6, M6-P7 (tall pillar) and M11-P1, M11-P16, M12-P1 (twin pillar
    // cap). Everything else — the calibration cube included — gets none, because
    // the estimate falls under the "small brims are omitted" threshold.

    /// The 56-case accuracy fixture tree.
    fn accuracy_fixture_dir() -> std::path::PathBuf {
        std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures/accuracy_validation")
    }

    /// Slice one accuracy fixture model with the P1 (baseline BBL P1S) trio,
    /// loaded through the JSON loader so the whole `inherits` chain is applied.
    fn sliced_with_p1(model_file: &str) -> crate::print::Print {
        sliced_with_p1_filament(model_file, None)
    }

    /// As [`sliced_with_p1`], but with the filament's `filament_type` overridden
    /// after the profile chain is applied. That string is the *only* input the
    /// brim estimator's adhesion and thermal terms take from the filament, so
    /// swapping it is how the material is varied without touching anything else.
    fn sliced_with_p1_filament(model_file: &str, filament_type: Option<&str>) -> crate::print::Print {
        use crate::model::{LoadStrategy, Model};
        use crate::print::Print;
        use crate::print_config::ConfigBase;

        let root = accuracy_fixture_dir();
        #[allow(unused_mut)]
        let mut config = crate::pipeline::build_config(
            &root.join("profiles/machine/Bambu_Lab_P1S_0.4_nozzle.json"),
            &root.join("profiles/process/0.20mm_Standard_BBL_X1C.json"),
            &root.join("profiles/filament/Generic_PLA.json"),
        )
        .expect("the P1 profile trio loads");

        // Guards the fixture, not the engine: without `auto_brim` this test would
        // be measuring the configured width instead of the estimator, and without
        // `brim_width = 5` a regression to the old fallback would be invisible.
        assert_eq!(
            config.option("brim_type").and_then(|o| o.get_int().ok()),
            Some(BrimType::AutoBrim as i32),
            "the P1 process profile must select auto_brim, as the oracle records"
        );
        assert_eq!(
            config.option("brim_width").and_then(|o| o.get_float().ok()),
            Some(5.),
        );
        assert_eq!(
            config
                .option("filament_type")
                .and_then(|o| o.get_string_at(0).ok().map(str::to_string)),
            Some("PLA".to_string()),
            "the adhesion lookup is by filament type, and PLA must resolve in the table"
        );

        if let Some(ty) = filament_type {
            config.set_key_value(
                "filament_type",
                crate::config::ConfigOption::strings(vec![ty.to_string()]),
            );
        }

        let mut model = Model::read_from_file(
            root.join(model_file),
            None,
            None,
            LoadStrategy::add_default_instances(),
        )
        .expect("the fixture STL loads");
        for obj in &mut model.objects {
            if obj.instances.is_empty() {
                obj.add_instance();
            }
            obj.ensure_on_bed(false);
        }

        let mut print = Print::new();
        print.apply(&model, config);
        let err = print.validate(None);
        assert!(err.is_empty(), "{}", err.string);
        print.process().expect("the fixture slices");
        print
    }

    /// As [`sliced_with_p1`], with arbitrary config keys set after the profile
    /// chain is applied.
    fn sliced_with_p1_overrides(
        model_file: &str,
        overrides: &[(&str, crate::config::ConfigOption)],
    ) -> crate::print::Print {
        use crate::model::{LoadStrategy, Model};
        use crate::print::Print;

        let root = accuracy_fixture_dir();
        let mut config = crate::pipeline::build_config(
            &root.join("profiles/machine/Bambu_Lab_P1S_0.4_nozzle.json"),
            &root.join("profiles/process/0.20mm_Standard_BBL_X1C.json"),
            &root.join("profiles/filament/Generic_PLA.json"),
        )
        .expect("the P1 profile trio loads");
        for (key, value) in overrides {
            config.set_key_value(key, value.clone());
        }

        let mut model = Model::read_from_file(
            root.join(model_file),
            None,
            None,
            LoadStrategy::add_default_instances(),
        )
        .expect("the fixture STL loads");
        for obj in &mut model.objects {
            if obj.instances.is_empty() {
                obj.add_instance();
            }
            obj.ensure_on_bed(false);
        }

        let mut print = Print::new();
        print.apply(&model, config);
        let err = print.validate(None);
        assert!(err.is_empty(), "{}", err.string);
        print.process().expect("the fixture slices");
        print
    }

    /// Total extruded length of every brim entity the print produced, in mm.
    fn brim_length_mm(print: &crate::print::Print) -> f64 {
        fn sum(entities: &crate::extrusion_entity::ExtrusionEntities) -> f64 {
            entities
                .iter()
                .map(|e| match e {
                    crate::extrusion_entity::ExtrusionEntity::Collection(c) => sum(&c.entities),
                    other => other.length().unwrap_or(0.),
                })
                .sum()
        }
        print.brim_map().values().map(|c| sum(&c.entities)).sum::<f64>() * scaling_factor()
    }

    /// The XY length of every extruding move inside a `; FEATURE: Brim` /
    /// `;TYPE:Brim` block of a ground-truth G-code file, in mm.
    fn oracle_brim_length_mm(gcode_name: &str) -> f64 {
        let path = accuracy_fixture_dir().join("orca-ground-truth").join(gcode_name);
        let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        let (mut x, mut y) = (f64::NAN, f64::NAN);
        let mut in_brim = false;
        let mut total = 0.;
        for line in text.lines() {
            let s = line.trim();
            if s.starts_with(";TYPE:") || s.starts_with("; FEATURE:") {
                in_brim = s.starts_with(";TYPE:Brim") || s.starts_with("; FEATURE: Brim");
                continue;
            }
            if !s.starts_with("G1 ") && !s.starts_with("G0 ") {
                continue;
            }
            let (mut nx, mut ny, mut e) = (x, y, None);
            for tok in s.split_whitespace().skip(1) {
                let (head, tail) = tok.split_at(1);
                match head {
                    "X" => nx = tail.parse().unwrap_or(nx),
                    "Y" => ny = tail.parse().unwrap_or(ny),
                    "E" => e = tail.parse::<f64>().ok(),
                    _ => {}
                }
            }
            if in_brim && x.is_finite() && nx.is_finite() && e.is_some_and(|e| e > 0.) {
                total += ((nx - x).powi(2) + (ny - y).powi(2)).sqrt();
            }
            x = nx;
            y = ny;
        }
        total
    }

    /// `M1_calibration_cube_20mm.stl` at `brim_type = auto_brim`: the estimator
    /// must decide **no brim**, which is what OrcaSlicer decided.
    ///
    /// By hand, for this case: the footprint is a 20 mm square, so
    /// `Ixx = Iyy = 20^4 / 12 = 13333 mm^4`; the height is 20 mm and the P1S
    /// profile's fastest speed is `inner_wall_speed = 300`. The tipping term is
    /// `20 / 13333 * 20 * 20 / 1920 * 300 = 0.094 mm` and the thermal term is
    /// `sqrt(2) * 20 * 8 / 200 * 20 / 30 = 0.75 mm`, so `brim_width = 0.75 mm`,
    /// which is under 5 mm and under `1.5 * 28.3 mm` — "small brims are omitted",
    /// and the width collapses to zero. Before the estimator was ported this case
    /// laid 948.6 mm of brim from the configured `brim_width = 5`.
    #[test]
    fn m1_p1_auto_brim_lays_no_brim_as_the_oracle_does() {
        assert_eq!(
            oracle_brim_length_mm("M1_P1_calibration_cube_20mm_PLA_15m26s.gcode"),
            0.,
            "the oracle for this case must have no brim"
        );
        let print = sliced_with_p1("M1_calibration_cube_20mm.stl");
        assert_eq!(
            brim_length_mm(&print),
            0.,
            "auto_brim must lay no brim on a 20 mm cube"
        );
    }

    /// `brim_use_efc_outline` (`3dc80593b`): with it on, the brim is laid
    /// against the first layer *after* elephant-foot compensation rather than
    /// against the raw slice, so it meets the part where the compensated part
    /// actually is.
    ///
    /// The gate is four-way, and each conjunct is checked here: the option, a
    /// non-zero `elefant_foot_compensation`, a non-zero
    /// `elefant_foot_compensation_layers`, and no raft. With any one of them
    /// off the brim must be bit-for-bit the one the default path lays, which is
    /// the property that makes the 1145-line upstream diff safe -- 992 of those
    /// lines are deletions of a brim path Orca no longer calls.
    #[test]
    fn brim_use_efc_outline_follows_the_compensated_first_layer() {
        use crate::config::ConfigOption;

        // `M6_tall_pillar.stl` is the fixture that actually gets a brim under
        // the P1S profile's `auto_brim`, so it is the one where a change in the
        // outline can show.
        fn brim_with(overrides: &[(&str, ConfigOption)]) -> f64 {
            let print = sliced_with_p1_overrides("M6_tall_pillar.stl", overrides);
            brim_length_mm(&print)
        }

        let efc = |v: f64| ("elefant_foot_compensation", ConfigOption::Float(v));
        let efc_layers = |v: i32| ("elefant_foot_compensation_layers", ConfigOption::Int(v));
        let on = ("brim_use_efc_outline", ConfigOption::Bool(true));
        let off = ("brim_use_efc_outline", ConfigOption::Bool(false));

        // The baseline: compensation configured, the option off.
        let base = brim_with(&[off.clone(), efc(0.3), efc_layers(1)]);
        assert!(base > 0., "M6 must lay a brim for this test to measure anything");

        // The option on, with the other three conjuncts satisfied: the outline
        // the brim is laid against is a different polygon, so the brim is a
        // different length.
        let followed = brim_with(&[on.clone(), efc(0.3), efc_layers(1)]);
        assert_ne!(
            followed, base,
            "following the compensated outline must change the brim"
        );

        // Each remaining conjunct, on its own, puts it back to the baseline.
        assert_eq!(
            brim_with(&[on.clone(), efc(0.), efc_layers(1)]),
            base,
            "no compensation to follow"
        );
        assert_eq!(
            brim_with(&[on.clone(), efc(0.3), efc_layers(0)]),
            base,
            "no layer to compensate"
        );
        assert_eq!(
            brim_with(&[
                on.clone(),
                efc(0.3),
                efc_layers(1),
                ("raft_layers", ConfigOption::Int(3)),
            ]),
            brim_with(&[
                off.clone(),
                efc(0.3),
                efc_layers(1),
                ("raft_layers", ConfigOption::Int(3)),
            ]),
            "a raft puts its own layer under the object, so there is no compensated object outline"
        );
    }

    /// `M6_tall_pillar.stl` is one of the six fixtures where OrcaSlicer *does*
    /// lay an auto brim: tall and slender, so the tipping term wins. The width
    /// the estimator picks has to agree, not just its sign.
    #[test]
    fn m6_p1_auto_brim_lays_a_brim_of_the_oracles_length() {
        let oracle = oracle_brim_length_mm("M6_P1_tall_pillar_PLA_29m4s.gcode");
        assert!(oracle > 0., "the oracle for this case must have a brim");
        let print = sliced_with_p1("M6_tall_pillar.stl");
        let ours = brim_length_mm(&print);
        assert!(ours > 0., "auto_brim must lay a brim on the tall pillar");
        let delta = (ours - oracle) / oracle;
        assert!(
            delta.abs() < 0.05,
            "brim length: oracle {oracle:.1} mm vs ours {ours:.1} mm ({:+.1}%)",
            delta * 100.
        );
    }

    /// The filament reaches the auto-brim decision, and `filament_type` is the
    /// key it arrives on.
    ///
    /// `filament_adhesiveness_category` is **not** that key. Upstream reads that
    /// option only in `WipeTower` (and in `Print::_make_wipe_tower`, which hands
    /// it straight to `WipeTower::set_filament_categories`); `Brim.cpp`'s
    /// `getadhesionCoeff` looks the coefficient up in `MaterialType` by
    /// `filament_type`, which is what [`get_adhesion_coeff`] does here. Changing
    /// the category would correctly change nothing about the brim.
    ///
    /// The tall pillar is the case where the estimator does lay a brim. In PLA
    /// (adhesion 1.0, thermal length 200 mm) it matches the oracle. In TPU
    /// (adhesion 0.5, thermal length 1000 mm) both terms shrink -- the thermal one
    /// by 5x and then the whole answer by half -- and the brim shrinks with them.
    #[test]
    fn the_filaments_adhesion_reaches_the_auto_brim_decision() {
        // Guards the table the lookup reads, so a regression there is not read as
        // a regression in the estimator.
        assert_eq!(crate::material_type::get_adhesion_coefficient("PLA"), (1.0, true));
        assert_eq!(crate::material_type::get_adhesion_coefficient("TPU"), (0.5, true));
        assert_eq!(crate::material_type::get_thermal_length("PLA"), (200.0, true));
        assert_eq!(crate::material_type::get_thermal_length("TPU"), (1000.0, true));

        let pla = brim_length_mm(&sliced_with_p1_filament("M6_tall_pillar.stl", Some("PLA")));
        assert!(pla > 0., "PLA on the tall pillar must lay a brim");

        let tpu = brim_length_mm(&sliced_with_p1_filament("M6_tall_pillar.stl", Some("TPU")));
        assert!(
            tpu < pla,
            "a less adhesive, less warp-prone filament must not get the same brim: PLA {pla:.1} mm vs TPU {tpu:.1} mm"
        );
    }
}
