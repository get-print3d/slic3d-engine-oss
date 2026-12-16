//! Port of libslic3r/Algorithm/RegionExpansion.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! Expands source regions (for example bridges) into neighbouring boundary
//! regions by propagating a wavefront of Clipper offsets, clipped by the
//! boundary at every step.
//!
//! Deviation: upstream builds an `AABBTreeIndirect` over the bounding boxes of
//! the boundary expolygons to answer "which boundary contains this sample point".
//! `AABBTreeIndirect` is not ported, so [`sample_in_expolygons`] scans the
//! expolygons in index order instead. The tree traversal returns the *first* leaf
//! whose expolygon contains the sample, so the two agree whenever the boundary
//! expolygons do not overlap, which they do not: they come from a single
//! `union_ex`.

use slic3r_clipper::{
    self as clipper, ClipType, ClipperOffset, EndType, IntPoint, IntPointZ, JoinType, PolyFillType, PolyTree,
    PolyType,
};

use crate::clipper_utils::{
    self, ClipperPath, ClipperPaths, ZPath, ZPaths, CLIPPER_OFFSET_SHORTEST_EDGE_FACTOR,
};
use crate::expolygon::{ExPolygon, ExPolygons};
use crate::libslic3r::{scaled, CoordT};
use crate::point::{Point, Points};
use crate::polygon::{Polygon, Polygons};

/// `RegionExpansionParameters`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RegionExpansionParameters {
    /// Initial expansion of `src` to make the source regions intersect with the
    /// boundary regions just a bit.
    pub tiny_expansion: f32,
    /// How much to inflate the seed lines to produce the first wave area.
    pub initial_step: f32,
    /// How much to inflate the first wave area and the successive wave areas in
    /// each step.
    pub other_step: f32,
    /// Number of inflate steps after the initial step.
    pub num_other_steps: usize,
    /// Maximum inflation of seed contours over the boundary. Used to trim the
    /// boundary to speed up clipping during wave propagation.
    pub max_inflation: f32,
    /// Accuracy of the offsetter for wave propagation.
    pub arc_tolerance: f64,
    pub shortest_edge_length: f64,
}

/// `clipper_round_offset_error(offset, arc_tolerance)`: the radius discretization
/// error, following `ClipperOffset::DoOffset(double delta)`.
///
/// Upstream keeps it next to `RegionExpansionParameters::build`, where the call
/// that would use it is commented out; ported for completeness.
pub fn clipper_round_offset_error(offset: f64, arc_tolerance: f64) -> f64 {
    const DEF_ARC_TOLERANCE: f64 = 0.25;
    let y = if arc_tolerance <= 0.0 {
        DEF_ARC_TOLERANCE
    } else if arc_tolerance > offset * DEF_ARC_TOLERANCE {
        offset * DEF_ARC_TOLERANCE
    } else {
        arc_tolerance
    };
    let steps = f64::min(
        std::f64::consts::PI / (1.0 - y / offset).acos(),
        offset * std::f64::consts::PI,
    );
    offset * (1.0 - (std::f64::consts::PI / steps).cos())
}

impl RegionExpansionParameters {
    /// `RegionExpansionParameters::build(full_expansion, expansion_step, max_nr_expansion_steps)`.
    pub fn build(full_expansion: f32, expansion_step: f32, max_nr_expansion_steps: usize) -> Self {
        debug_assert!(full_expansion > 0.0);
        debug_assert!(expansion_step > 0.0);
        debug_assert!(max_nr_expansion_steps > 0);

        // The expansion should not be too tiny, but also small enough so that the
        // following expansion compensates for tiny_expansion and brings the wave
        // back to the boundary without producing ugly cusps where it touches it.
        let mut tiny_expansion = f32::min(0.25 * full_expansion, scaled(0.05) as f32);
        let mut nsteps = ((full_expansion - tiny_expansion) as f64 / expansion_step as f64).ceil() as usize;
        if max_nr_expansion_steps > 0 {
            nsteps = nsteps.min(max_nr_expansion_steps);
        }
        debug_assert!(nsteps > 0);
        let mut initial_step = (full_expansion - tiny_expansion) / nsteps as f32;
        if nsteps > 1 && 0.25 * initial_step < tiny_expansion {
            // Decrease the step size by lowering the number of steps.
            nsteps = std::cmp::max(
                1,
                ((full_expansion - tiny_expansion) as f64 / (4.0 * tiny_expansion as f64)).floor() as usize,
            );
            initial_step = (full_expansion - tiny_expansion) / nsteps as f32;
        }
        if 0.25 * initial_step < tiny_expansion || nsteps == 1 {
            tiny_expansion = 0.2 * full_expansion;
            initial_step = 0.8 * full_expansion;
        }

        RegionExpansionParameters {
            tiny_expansion,
            initial_step,
            other_step: initial_step,
            num_other_steps: nsteps - 1,
            // Maximum inflation of seed contours over the boundary. Used to trim
            // the boundary to speed up clipping during wave propagation. Needs to
            // be in sync with the offsetter accuracy. Clipper positive round
            // offset should rather offset less than more. Still a little bit of
            // additional offset was added.
            max_inflation: ((tiny_expansion as f64 + nsteps as f64 * initial_step as f64) * 1.1) as f32,
            // Accuracy of the offsetter for wave propagation.
            arc_tolerance: scaled(0.1) as f64,
            shortest_edge_length: initial_step as f64 * CLIPPER_OFFSET_SHORTEST_EDGE_FACTOR,
        }
    }
}

/// `WaveSeed`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct WaveSeed {
    pub src: u32,
    pub boundary: u32,
    pub path: Points,
}

/// `WaveSeeds`.
pub type WaveSeeds = Vec<WaveSeed>;

/// `lower_by_boundary_and_src(l, r)`.
#[inline]
pub fn lower_by_boundary_and_src(l: &WaveSeed, r: &WaveSeed) -> bool {
    l.boundary < r.boundary || (l.boundary == r.boundary && l.src < r.src)
}

/// `lower_by_src_and_boundary(l, r)`.
#[inline]
pub fn lower_by_src_and_boundary(l: &WaveSeed, r: &WaveSeed) -> bool {
    l.src < r.src || (l.src == r.src && l.boundary < r.boundary)
}

/// `RegionExpansion`.
#[derive(Clone, Debug, PartialEq)]
pub struct RegionExpansion {
    pub polygon: Polygon,
    pub src_id: u32,
    pub boundary_id: u32,
}

/// `RegionExpansionEx`.
#[derive(Clone, Debug, PartialEq)]
pub struct RegionExpansionEx {
    pub expolygon: ExPolygon,
    pub src_id: u32,
    pub boundary_id: u32,
}

#[inline]
fn zpoint(p: IntPoint, z: CoordT) -> IntPointZ {
    IntPointZ::new(p.x, p.y, z)
}

/// `to_zpaths<true>(ClipperLib::Paths, z)`: convert 2-D clipper paths, repeating
/// the first point at the end of each.
fn clipper_paths_to_zpaths_opened(paths: &[ClipperPath], z: CoordT) -> ZPaths {
    let mut out = ZPaths::with_capacity(paths.len());
    for path in paths {
        let mut zp = ZPath::with_capacity(path.len() + 1);
        for p in path {
            zp.push(zpoint(*p, z));
        }
        if !zp.is_empty() {
            zp.push(zp[0]);
        }
        out.push(zp);
    }
    out
}

/// `expolygons_to_zpaths_expanded_opened(src, expansion, base_idx)`.
///
/// Similar to `expolygons_to_zpaths()`, but each contour is expanded before being
/// converted to a zpath; the expanded contours are then opened (the first point is
/// repeated at the end).
fn expolygons_to_zpaths_expanded_opened(src: &[ExPolygon], expansion: f32, base_idx: &mut CoordT) -> ZPaths {
    let mut out = ZPaths::new();
    let mut offsetter: ClipperOffset<IntPoint> = ClipperOffset::new();
    offsetter.shortest_edge_length = expansion as f64 * CLIPPER_OFFSET_SHORTEST_EDGE_FACTOR;
    let mut expansion_cache = ClipperPaths::new();
    for expoly in src {
        for icontour in 0..expoly.num_contours() {
            // Execute reorients the contours so that the outer most contour has a
            // positive area. Thus the output contours will be CCW oriented even
            // though the input paths are CW oriented. Offset is applied after
            // contour reorientation, thus the signum of the offset value is
            // reversed.
            offsetter.clear();
            offsetter.add_path(
                &clipper_utils::slic3r_points_to_clipper_path(&expoly.contour_or_hole(icontour).points),
                JoinType::Square,
                EndType::ClosedPolygon,
            );
            expansion_cache.clear();
            offsetter
                .execute(
                    &mut expansion_cache,
                    if icontour == 0 {
                        expansion as f64
                    } else {
                        -(expansion as f64)
                    },
                )
                .expect("ClipperLib: offset failed");
            out.extend(clipper_paths_to_zpaths_opened(&expansion_cache, *base_idx));
        }
        *base_idx += 1;
    }
    out
}

/// `polylines_merge(PointsType&, bool, PointsType&&, bool)` for `ZPath`.
fn zpath_merge(dst: &mut ZPath, dst_first: bool, mut src: ZPath, src_first: bool) {
    if dst_first {
        if src_first {
            dst.reverse();
        } else {
            std::mem::swap(dst, &mut src);
        }
    } else if !src_first {
        src.reverse();
    }
    dst.append(&mut src);
}

/// `merge_splits(paths, splits)`.
///
/// Paths were created by splitting closed polygons into open paths and then
/// clipping them, so some pieces of the clipped polygons may now be split at the
/// ends of the source polygons. Those ends are sorted lexicographically in
/// `splits`; reconnect the split pieces.
fn merge_splits(paths: &mut ZPaths, splits: &mut [(IntPointZ, i64)]) {
    let mut i = 0usize;
    while i < paths.len() {
        let mut merged = false;
        if paths[i].len() >= 2 {
            let front = paths[i][0];
            let back = paths[i][paths[i].len() - 1];
            // The path before clipping was supposed to cross the clipping boundary
            // or be fully out of it. Thus the clipped contour is supposed to become
            // open, with one exception: the anchor expands into a closed hole.
            if front.x != back.x || front.y != back.y {
                // Look up the ends in "splits", possibly joining the contours;
                // "splits" maps into the other piece connected to the same end
                // point.
                let find_end = |splits: &[(IntPointZ, i64)], pt: &IntPointZ| -> Option<usize> {
                    let idx = splits.partition_point(|l| clipper_utils::zpoint_lower(&l.0, pt));
                    if idx != splits.len() && splits[idx].0 == *pt {
                        Some(idx)
                    } else {
                        None
                    }
                };
                let mut end = find_end(splits, &front);
                let mut end_front = true;
                if end.is_none() {
                    end_front = false;
                    end = find_end(splits, &back);
                }
                if let Some(e) = end {
                    // This segment ends at a split point of the source closed
                    // contour before clipping.
                    if splits[e].1 == -1 {
                        // Open end was found, not matched yet.
                        splits[e].1 = i as i64;
                    } else {
                        // Open end was found and matched with splits[e].1.
                        let other = splits[e].1 as usize;
                        let path = std::mem::take(&mut paths[i]);
                        let other_front_matches = paths[other][0] == splits[e].0;
                        let mut other_path = std::mem::take(&mut paths[other]);
                        zpath_merge(&mut other_path, other_front_matches, path, end_front);
                        paths[other] = other_path;
                        if i + 1 == paths.len() {
                            paths.pop();
                            break;
                        }
                        let last = paths.pop().expect("non empty");
                        paths[i] = last;
                        merged = true;
                    }
                }
            }
        }
        if !merged {
            i += 1;
        }
    }
}

/// `sample_in_expolygons(aabb_tree, expolygons, sample)`: the index of the first
/// expolygon whose bounding box contains `sample` and which contains it, or -1.
pub fn sample_in_expolygons(expolygons: &[ExPolygon], sample: Point) -> i32 {
    for (i, expoly) in expolygons.iter().enumerate() {
        if crate::polygon::get_extents(&expoly.contour).contains(sample) && expoly.contains(sample, true) {
            return i as i32;
        }
    }
    -1
}

/// `wave_seeds(src, boundary, tiny_expansion, sorted)`.
///
/// Expand `src` slightly outwards to intersect the boundaries, trim the offsetted
/// `src` polylines by the boundaries and return the trimmed paths annotated with
/// their origin (index of the source, index of the boundary region).
pub fn wave_seeds(src: &[ExPolygon], boundary: &[ExPolygon], tiny_expansion: f32, sorted: bool) -> WaveSeeds {
    debug_assert!(tiny_expansion > 0.0);

    if src.is_empty() || boundary.is_empty() {
        return WaveSeeds::new();
    }

    let mut segments: ZPaths;
    let intersections: Vec<(CoordT, CoordT)>;

    let idx_boundary_begin: CoordT = 1;
    let mut idx_boundary_end: CoordT = idx_boundary_begin;
    let idx_src_end: CoordT;

    {
        let mut visitor = clipper_utils::ClipperZIntersectionVisitor::new();
        let mut zsrc_splits: Vec<(IntPointZ, i64)>;
        {
            let mut zclipper = clipper::Clipper::<IntPointZ>::new();
            zclipper.set_z_fill_function(
                |e1bot: &IntPointZ,
                 e1top: &IntPointZ,
                 e2bot: &IntPointZ,
                 e2top: &IntPointZ,
                 pt: &mut IntPointZ| {
                    visitor.visit(e1bot, e1top, e2bot, e2top, pt);
                },
            );
            // As closed contours.
            let zboundary = clipper_utils::expolygons_to_zpaths(boundary, &mut idx_boundary_end, false);
            zclipper
                .add_paths(&zboundary, PolyType::Clip, true)
                .expect("ClipperLib: AddPaths failed");
            // As open contours.
            idx_src_end = {
                let mut idx = idx_boundary_end;
                let zsrc = expolygons_to_zpaths_expanded_opened(src, tiny_expansion, &mut idx);
                zclipper
                    .add_paths(&zsrc, PolyType::Subject, false)
                    .expect("ClipperLib: AddPaths failed");
                zsrc_splits = Vec::with_capacity(zsrc.len());
                for path in &zsrc {
                    debug_assert!(path.len() >= 2);
                    debug_assert!(path[0] == path[path.len() - 1]);
                    zsrc_splits.push((path[0], -1));
                }
                // `std::sort` on `zpoint_lower` of the start point only
                // (RegionExpansion.cpp:240). The `-1` second member is not in
                // the comparator, and `merge_splits` finds a split with
                // `lower_bound` on the same comparator, so two closed source
                // paths that start at the same point tie and the one found is
                // whichever the sort left first. `msvc_sort_by` leaves the ties
                // where the Windows build of OrcaSlicer 2.3.2 leaves them.
                crate::algorithm::msvc_sort::msvc_sort_by(&mut zsrc_splits, |l, r| {
                    clipper_utils::zpoint_lower(&l.0, &r.0)
                });
                idx
            };
            let mut polytree: PolyTree<IntPointZ> = PolyTree::new();
            zclipper
                .execute_poly_tree(
                    ClipType::Intersection,
                    &mut polytree,
                    PolyFillType::NonZero,
                    PolyFillType::NonZero,
                )
                .expect("ClipperLib: Execute failed");
            segments = clipper::poly_tree_into_paths(polytree);
        }
        merge_splits(&mut segments, &mut zsrc_splits);
        intersections = visitor.intersections().to_vec();
    }

    // Sort paths into their respective islands. Each src x boundary will be
    // processed (wave expanded) independently. Multiple pieces of a single src may
    // intersect the same boundary.
    let mut out = WaveSeeds::with_capacity(segments.len());
    for path in &segments {
        debug_assert!(path.len() >= 2);
        let mut front = path[0];
        let mut back = path[path.len() - 1];

        if front != back && front.z >= 0 && back.z >= 0 {
            // Very rare case when both endpoints intersect boundary ExPolygons in
            // existing points, so the ZFillFunction callback was not called.
            continue;
        } else if front == back && front.z < idx_boundary_end {
            // This should be a very rare exception; see upstream
            // https://github.com/prusa3d/PrusaSlicer/issues/12469. The segment is
            // open, yet its first point seems to be part of a boundary polygon.
            // Take the first point with a src polygon index.
            for point in path {
                if point.z >= idx_boundary_end {
                    front = *point;
                    back = *point;
                }
            }
        }

        let intersection_point_valid = |is: &(CoordT, CoordT)| {
            is.0 >= 1 && is.0 < idx_boundary_end && is.1 >= idx_boundary_end && is.1 < idx_src_end
        };
        let mut intersection: Option<(CoordT, CoordT)> = None;
        if front.z < 0 {
            let is = intersections[(-front.z - 1) as usize];
            if intersection_point_valid(&is) {
                intersection = Some(is);
            }
        }
        if intersection.is_none() && back.z < 0 {
            let is = intersections[(-back.z - 1) as usize];
            if intersection_point_valid(&is) {
                intersection = Some(is);
            }
        }
        if let Some(is) = intersection {
            // The path intersects the boundary contour at least at one side.
            out.push(WaveSeed {
                src: (is.1 - idx_boundary_end) as u32,
                boundary: (is.0 - 1) as u32,
                path: clipper_utils::from_zpath(path, false),
            });
        } else {
            // This should be a closed contour.
            debug_assert!(front == back && front.z >= idx_boundary_end && front.z < idx_src_end);
            // Find a source boundary expolygon of one sample of this closed path.
            let boundary_id = sample_in_expolygons(boundary, Point::new(front.x, front.y));
            debug_assert!(boundary_id >= 0);
            if boundary_id >= 0 {
                out.push(WaveSeed {
                    src: (front.z - idx_boundary_end) as u32,
                    boundary: boundary_id as u32,
                    path: clipper_utils::from_zpath(path, false),
                });
            }
        }
    }

    if sorted {
        // Sort the seeds by their intersection boundary and source contour
        // (`std::sort` on `lower_by_boundary_and_src`, RegionExpansion.cpp:325).
        // The seed's `path` is not in the comparator, so every pair of seeds that
        // shares a (boundary, src) ties - which is the normal case, one source
        // contour usually cuts a boundary in several places - and the wavefront
        // below walks the seeds of one (boundary, src) run in this order.
        // `msvc_sort_by` leaves the ties where the Windows build of OrcaSlicer
        // 2.3.2 leaves them.
        crate::algorithm::msvc_sort::msvc_sort_by(&mut out, |l, r| {
            l.boundary < r.boundary || (l.boundary == r.boundary && l.src < r.src)
        });
    }
    out
}

/// `wavefront_initial(co, polylines, offset)`.
fn wavefront_initial(
    co: &mut ClipperOffset<IntPoint>,
    polylines: &[ClipperPath],
    offset: f32,
) -> ClipperPaths {
    let mut out = ClipperPaths::with_capacity(polylines.len());
    let mut out_this = ClipperPaths::new();
    for path in polylines {
        debug_assert!(path.len() >= 2);
        co.clear();
        co.add_path(
            path,
            JoinType::Round,
            if path[0] == path[path.len() - 1] {
                EndType::ClosedLine
            } else {
                EndType::OpenRound
            },
        );
        co.execute(&mut out_this, offset as f64)
            .expect("ClipperLib: offset failed");
        out.append(&mut out_this);
    }
    out
}

/// `wavefront_step(co, polygons, offset)`.
///
/// Input polygons may consist of multiple expolygons, even nested expolygons.
/// After inflation some polygons may thus overlap, however the overlap is resolved
/// during the successive clipping operation, so it is not done here.
fn wavefront_step(co: &mut ClipperOffset<IntPoint>, polygons: &[ClipperPath], offset: f32) -> ClipperPaths {
    let mut out = ClipperPaths::with_capacity(polygons.len());
    let mut out_this = ClipperPaths::new();
    for polygon in polygons {
        co.clear();
        // Execute reorients the contours so that the outer most contour has a
        // positive area. Thus the output contours will be CCW oriented even though
        // the input paths are CW oriented. Offset is applied after contour
        // reorientation, thus the signum of the offset value is reversed.
        co.add_path(polygon, JoinType::Round, EndType::ClosedPolygon);
        let ccw = clipper::orientation(polygon);
        co.execute(&mut out_this, if ccw { offset as f64 } else { -(offset as f64) })
            .expect("ClipperLib: offset failed");
        if !ccw {
            // Reverse the resulting contours.
            for path in &mut out_this {
                path.reverse();
            }
        }
        out.append(&mut out_this);
    }
    out
}

/// `wavefront_clip(wavefront, clipping)`.
fn wavefront_clip(wavefront: &[ClipperPath], clipping: &[Polygon]) -> ClipperPaths {
    let mut clipper = clipper::Clipper::<IntPoint>::new();
    clipper
        .add_paths(wavefront, PolyType::Subject, true)
        .expect("ClipperLib: AddPaths failed");
    clipper
        .add_paths(
            clipper_utils::slic3r_multi_points_to_clipper_paths(clipping),
            PolyType::Clip,
            true,
        )
        .expect("ClipperLib: AddPaths failed");
    let mut out = ClipperPaths::new();
    clipper
        .execute(
            ClipType::Intersection,
            &mut out,
            PolyFillType::Positive,
            PolyFillType::Positive,
        )
        .expect("ClipperLib: Execute failed");
    out
}

/// `propagate_wave_from_boundary(co, seed, boundary, initial_step, other_step, num_other_steps, max_inflation)`.
#[allow(clippy::too_many_arguments)]
fn propagate_wave_from_boundary(
    co: &mut ClipperOffset<IntPoint>,
    seed: &[Points],
    boundary: &ExPolygon,
    initial_step: f32,
    other_step: f32,
    num_other_steps: usize,
    max_inflation: f32,
) -> Polygons {
    debug_assert!(!seed.is_empty() && seed[0].len() >= 2);
    let bbox = crate::point::get_extents_vec_of_points(seed, true).inflated(max_inflation as f64);
    let clipping = clipper_utils::clip_clipper_polygons_with_subject_bbox_expolygon(boundary, &bbox, false);
    let seed_paths: ClipperPaths = seed
        .iter()
        .map(|p| clipper_utils::slic3r_points_to_clipper_path(p))
        .collect();
    let mut polygons = wavefront_clip(&wavefront_initial(co, &seed_paths, initial_step), &clipping);
    // Now offset the remaining.
    for _ in 0..num_other_steps {
        polygons = wavefront_clip(&wavefront_step(co, &polygons, other_step), &clipping);
    }
    clipper_utils::clipper_paths_to_slic3r_polygons(&polygons)
}

/// `propagate_waves(seeds, boundary, params)`: the resulting regions are sorted by
/// boundary id and source id.
pub fn propagate_waves_from_seeds(
    seeds: &[WaveSeed],
    boundary: &[ExPolygon],
    params: &RegionExpansionParameters,
) -> Vec<RegionExpansion> {
    let mut out: Vec<RegionExpansion> = Vec::new();
    let mut co: ClipperOffset<IntPoint> = ClipperOffset::new();
    co.arc_tolerance = params.arc_tolerance;
    co.shortest_edge_length = params.shortest_edge_length;
    let mut i_seed = 0usize;
    while i_seed < seeds.len() {
        let mut it = i_seed;
        let mut paths: Vec<Points> = Vec::new();
        while it < seeds.len()
            && seeds[it].boundary == seeds[i_seed].boundary
            && seeds[it].src == seeds[i_seed].src
        {
            paths.push(seeds[it].path.clone());
            it += 1;
        }
        // Propagate the wavefront while clipping it with the trimmed boundary.
        // Collect the expanded polygons, merge them with the source polygons.
        for polygon in propagate_wave_from_boundary(
            &mut co,
            &paths,
            &boundary[seeds[i_seed].boundary as usize],
            params.initial_step,
            params.other_step,
            params.num_other_steps,
            params.max_inflation,
        ) {
            out.push(RegionExpansion {
                polygon,
                src_id: seeds[i_seed].src,
                boundary_id: seeds[i_seed].boundary,
            });
        }
        i_seed = it;
    }
    out
}

/// `propagate_waves(src, boundary, params)`.
pub fn propagate_waves_params(
    src: &[ExPolygon],
    boundary: &[ExPolygon],
    params: &RegionExpansionParameters,
) -> Vec<RegionExpansion> {
    propagate_waves_from_seeds(
        &wave_seeds(src, boundary, params.tiny_expansion, true),
        boundary,
        params,
    )
}

/// `propagate_waves(src, boundary, expansion, expansion_step, max_nr_steps)`.
pub fn propagate_waves(
    src: &[ExPolygon],
    boundary: &[ExPolygon],
    expansion: f32,
    expansion_step: f32,
    max_nr_steps: usize,
) -> Vec<RegionExpansion> {
    propagate_waves_params(
        src,
        boundary,
        &RegionExpansionParameters::build(expansion, expansion_step, max_nr_steps),
    )
}

/// `propagate_waves_ex(seeds, boundary, params)`: regions per source ExPolygon
/// expanded into the boundary.
pub fn propagate_waves_ex_from_seeds(
    seeds: &[WaveSeed],
    boundary: &[ExPolygon],
    params: &RegionExpansionParameters,
) -> Vec<RegionExpansionEx> {
    let mut expanded = propagate_waves_from_seeds(seeds, boundary, params);
    let mut out: Vec<RegionExpansionEx> = Vec::new();
    let mut i = 0usize;
    while i < expanded.len() {
        let mut i2 = i;
        let mut acc = Polygons::new();
        while i2 < expanded.len()
            && expanded[i2].boundary_id == expanded[i].boundary_id
            && expanded[i2].src_id == expanded[i].src_id
        {
            acc.push(std::mem::take(&mut expanded[i2].polygon));
            i2 += 1;
        }
        let size = i2 - i;
        if size == 1 {
            out.push(RegionExpansionEx {
                expolygon: ExPolygon::from_contour(acc.swap_remove(0)),
                src_id: expanded[i].src_id,
                boundary_id: expanded[i].boundary_id,
            });
        } else {
            let expolys = clipper_utils::union_ex(&acc);
            for ex in expolys {
                out.push(RegionExpansionEx {
                    expolygon: ex,
                    src_id: expanded[i].src_id,
                    boundary_id: expanded[i].boundary_id,
                });
            }
        }
        i = i2;
    }
    out
}

/// `propagate_waves_ex(src, boundary, full_expansion, expansion_step, max_nr_expansion_steps)`.
pub fn propagate_waves_ex(
    src: &[ExPolygon],
    boundary: &[ExPolygon],
    full_expansion: f32,
    expansion_step: f32,
    max_nr_expansion_steps: usize,
) -> Vec<RegionExpansionEx> {
    let params = RegionExpansionParameters::build(full_expansion, expansion_step, max_nr_expansion_steps);
    propagate_waves_ex_from_seeds(
        &wave_seeds(src, boundary, params.tiny_expansion, true),
        boundary,
        &params,
    )
}

/// `expand_expolygons(src, boundary, expansion, expansion_step, max_nr_steps)`.
pub fn expand_expolygons(
    src: &[ExPolygon],
    boundary: &[ExPolygon],
    expansion: f32,
    expansion_step: f32,
    max_nr_steps: usize,
) -> Vec<Polygons> {
    let mut out: Vec<Polygons> = vec![Polygons::new(); src.len()];
    for r in propagate_waves(src, boundary, expansion, expansion_step, max_nr_steps) {
        out[r.src_id as usize].push(r.polygon);
    }
    out
}

/// `merge_expansions_into_expolygons(src, expanded)`: merge `src` with the
/// expansions and return the merged expolygons.
pub fn merge_expansions_into_expolygons(
    mut src: ExPolygons,
    mut expanded: Vec<RegionExpansion>,
) -> ExPolygons {
    // Expanded regions will be merged into source regions, thus they are
    // re-sorted by source id (`std::sort` on `src_id`,
    // RegionExpansion.cpp:505). Every source with more than one expansion ties,
    // and the tie order is the order the polygons enter the union below, which
    // Clipper's output follows. `msvc_sort_by` leaves the ties where the Windows
    // build of OrcaSlicer 2.3.2 leaves them.
    crate::algorithm::msvc_sort::msvc_sort_by(&mut expanded, |l, r| l.src_id < r.src_id);
    let mut last: u32 = 0;
    let mut out = ExPolygons::with_capacity(src.len());
    let mut it = 0usize;
    while it < expanded.len() {
        while last < expanded[it].src_id {
            out.push(std::mem::take(&mut src[last as usize]));
            last += 1;
        }
        let mut acc = Polygons::new();
        debug_assert_eq!(expanded[it].src_id, last);
        while it < expanded.len() && expanded[it].src_id == last {
            acc.push(std::mem::take(&mut expanded[it].polygon));
            it += 1;
        }
        // Upstream FIXME: offset and merging could be more efficient, for example
        // one does not need to copy the source expolygon.
        let src_ex = std::mem::take(&mut src[last as usize]);
        last += 1;
        debug_assert!(!src_ex.contour.points.is_empty());
        let sample = src_ex.contour.points[0];
        acc.extend(crate::expolygon::into_polygons(src_ex));
        let mut merged = clipper_utils::union_safety_offset_ex(&acc);
        // Expanding one expolygon by waves should not change the connectivity of
        // the source expolygon: a single expolygon should be produced, possibly
        // with an increased number of holes.
        if merged.len() > 1 {
            // There is something wrong with the initial waves. Most likely the
            // bridge was not valid at all, or the boundary region was very close to
            // some bridge edge but not really touching. Pick only a single merged
            // expolygon, the one which contains a sample point of the source.
            let id = sample_in_expolygons(&merged, sample);
            debug_assert!(id != -1);
            if id != -1 {
                out.push(merged.swap_remove(id as usize));
            }
        } else if merged.len() == 1 {
            out.push(merged.swap_remove(0));
        }
    }
    while (last as usize) < src.len() {
        out.push(std::mem::take(&mut src[last as usize]));
        last += 1;
    }
    out
}

/// `expand_merge_expolygons(src, boundary, params)`.
pub fn expand_merge_expolygons(
    src: ExPolygons,
    boundary: &[ExPolygon],
    params: &RegionExpansionParameters,
) -> ExPolygons {
    // Expanded regions are sorted by boundary id and source id.
    let expanded = propagate_waves_params(&src, boundary, params);
    merge_expansions_into_expolygons(src, expanded)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::expolygon::area_expolygons;

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> ExPolygon {
        ExPolygon::from_contour(Polygon::from_points(vec![
            Point::new_scale(x0, y0),
            Point::new_scale(x1, y0),
            Point::new_scale(x1, y1),
            Point::new_scale(x0, y1),
        ]))
    }

    #[test]
    fn parameters_build_splits_the_expansion_into_steps() {
        let p = RegionExpansionParameters::build(scaled(2.0) as f32, scaled(0.5) as f32, 5);
        assert!(p.tiny_expansion > 0.0);
        assert!(p.initial_step > 0.0);
        assert_eq!(p.other_step, p.initial_step);
        // tiny_expansion plus every step covers the full expansion.
        let total = p.tiny_expansion + p.initial_step * (p.num_other_steps + 1) as f32;
        assert!((total - scaled(2.0) as f32).abs() < 1.0, "{total}");
        assert!(p.max_inflation > total * 1.05);
        assert_eq!(p.arc_tolerance, scaled(0.1) as f64);
    }

    #[test]
    fn parameters_build_falls_back_for_a_single_step() {
        // A single step forces the 20/80 split.
        let full = scaled(1.0) as f32;
        let p = RegionExpansionParameters::build(full, full, 1);
        assert_eq!(p.num_other_steps, 0);
        assert!((p.tiny_expansion - 0.2 * full).abs() < 1.0);
        assert!((p.initial_step - 0.8 * full).abs() < 1.0);
    }

    #[test]
    fn clipper_round_offset_error_is_positive_and_shrinks_with_tolerance() {
        let e1 = clipper_round_offset_error(1000.0, 0.25);
        let e2 = clipper_round_offset_error(1000.0, 100.0);
        assert!(e1 > 0.0 && e2 > 0.0);
        assert!(e1 < e2, "{e1} vs {e2}");
    }

    #[test]
    fn sample_in_expolygons_finds_the_container() {
        let exs = vec![rect(0.0, 0.0, 10.0, 10.0), rect(20.0, 0.0, 30.0, 10.0)];
        assert_eq!(sample_in_expolygons(&exs, Point::new_scale(5.0, 5.0)), 0);
        assert_eq!(sample_in_expolygons(&exs, Point::new_scale(25.0, 5.0)), 1);
        assert_eq!(sample_in_expolygons(&exs, Point::new_scale(15.0, 5.0)), -1);
    }

    #[test]
    fn wave_seeds_finds_the_touching_boundary() {
        // A source rectangle touching a boundary rectangle along x = 10.
        let src = vec![rect(0.0, 0.0, 10.0, 10.0)];
        let boundary = vec![rect(10.0, 0.0, 20.0, 10.0)];
        let seeds = wave_seeds(&src, &boundary, scaled(0.05) as f32, true);
        assert!(!seeds.is_empty());
        assert!(seeds.iter().all(|s| s.src == 0 && s.boundary == 0));
        assert!(seeds.iter().all(|s| s.path.len() >= 2));
    }

    #[test]
    fn wave_seeds_is_empty_without_a_boundary() {
        let src = vec![rect(0.0, 0.0, 10.0, 10.0)];
        assert!(wave_seeds(&src, &[], scaled(0.05) as f32, true).is_empty());
        assert!(wave_seeds(&[], &src, scaled(0.05) as f32, true).is_empty());
    }

    #[test]
    fn propagate_waves_expands_into_the_boundary() {
        let src = vec![rect(0.0, 0.0, 10.0, 10.0)];
        let boundary = vec![rect(10.0, 0.0, 20.0, 10.0)];
        let out = propagate_waves(&src, &boundary, scaled(2.0) as f32, scaled(0.5) as f32, 5);
        assert!(!out.is_empty());
        assert!(out.iter().all(|r| r.src_id == 0 && r.boundary_id == 0));
        let polys: Polygons = out.iter().map(|r| r.polygon.clone()).collect();
        let area = crate::polygon::area_polygons(&clipper_utils::union_(&polys));
        let s = scaled(1.0) as f64;
        // Roughly a 2 x 10 mm strip inside the boundary, minus the rounded corners.
        assert!(area > 10.0 * s * s, "expanded area {area}");
        assert!(area < 25.0 * s * s, "expanded area {area}");
        // The expansion stays inside the boundary.
        let outside = clipper_utils::diff(&polys, &boundary, crate::clipper_utils::ApplySafetyOffset::No);
        assert!(crate::polygon::area_polygons(&outside) < 0.01 * area);
    }

    #[test]
    fn expand_expolygons_indexes_by_source() {
        let src = vec![rect(0.0, 0.0, 10.0, 10.0), rect(40.0, 0.0, 50.0, 10.0)];
        let boundary = vec![rect(10.0, 0.0, 20.0, 10.0)];
        let out = expand_expolygons(&src, &boundary, scaled(2.0) as f32, scaled(0.5) as f32, 5);
        assert_eq!(out.len(), 2);
        assert!(!out[0].is_empty());
        // The second source does not touch the boundary at all.
        assert!(out[1].is_empty());
    }

    #[test]
    fn expand_merge_expolygons_keeps_one_expolygon_per_source() {
        let src = vec![rect(0.0, 0.0, 10.0, 10.0)];
        let boundary = vec![rect(10.0, 0.0, 20.0, 10.0)];
        let params = RegionExpansionParameters::build(scaled(2.0) as f32, scaled(0.5) as f32, 5);
        let before = area_expolygons(&src);
        let out = expand_merge_expolygons(src, &boundary, &params);
        assert_eq!(out.len(), 1);
        assert!(area_expolygons(&out) > before);
    }

    #[test]
    fn propagate_waves_ex_groups_by_source_and_boundary() {
        let src = vec![rect(0.0, 0.0, 10.0, 10.0)];
        let boundary = vec![rect(10.0, 0.0, 20.0, 10.0)];
        let out = propagate_waves_ex(&src, &boundary, scaled(2.0) as f32, scaled(0.5) as f32, 5);
        assert!(!out.is_empty());
        assert!(out.iter().all(|r| r.src_id == 0 && r.boundary_id == 0));
    }

    #[test]
    fn seed_orderings() {
        let a = WaveSeed {
            src: 0,
            boundary: 1,
            path: Points::new(),
        };
        let b = WaveSeed {
            src: 1,
            boundary: 0,
            path: Points::new(),
        };
        assert!(lower_by_boundary_and_src(&b, &a));
        assert!(lower_by_src_and_boundary(&a, &b));
    }
}
