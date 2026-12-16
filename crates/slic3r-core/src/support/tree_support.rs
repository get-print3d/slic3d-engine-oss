//! Port of libslic3r/Support/TreeSupport.{hpp,cpp} (OrcaSlicer v2.3.2) —
//! the BBS `TreeSupport` class: the **non-organic** tree styles `TreeSlim`,
//! `TreeStrong` and `TreeHybrid`, plus the sharp-tail / cantilever /
//! small-overhang detection that upstream also feeds to the organic generator.
//!
//! `TreeSupport::generate()` is the entry point `PrintObject::_generate_support_material()`
//! calls for every `is_tree(support_type)` object. Its first act is
//!
//! ```text
//! if (m_support_params.support_style == smsTreeOrganic) {
//!     generate_tree_support_3D(*m_object, this, this->throw_on_cancel);
//!     return;
//! }
//! ```
//!
//! so the organic style is handled entirely by [`super::tree_support_3d`]; this
//! module is everything the other three styles need. The two halves share
//! [`super::tree_support_common`] (settings, layer-Z helpers) but *not* the
//! volume caches: `TreeSupport3D` uses [`super::tree_model_volumes`] while the
//! BBS generator has its own, much smaller, [`TreeSupportData`] cache — the
//! `USE_SUPPORT_3D` switch that would have shared them is `0` upstream, and the
//! `#if USE_SUPPORT_3D` arms are therefore not ported.
//!
//! # Pipeline
//!
//! | upstream member | here |
//! |---|---|
//! | `TreeSupport::detect_overhangs` | [`TreeSupport::detect_overhangs`] |
//! | `TreeSupport::create_tree_support_layers` | [`TreeSupport::create_tree_support_layers`] |
//! | `TreeSupport::generate_contact_points` | [`TreeSupport::generate_contact_points`] |
//! | `TreeSupport::plan_layer_heights` | [`TreeSupport::plan_layer_heights`] |
//! | `TreeSupport::drop_nodes` | [`TreeSupport::drop_nodes`] |
//! | `TreeSupport::smooth_nodes` | [`TreeSupport::smooth_nodes`] |
//! | `TreeSupport::draw_circles` | [`TreeSupport::draw_circles`] |
//! | `TreeSupport::generate_toolpaths` | [`TreeSupport::generate_toolpaths`] |
//! | `TreeSupportData` | [`TreeSupportData`] |
//! | `SupportNode` | [`SupportNode`] in the [`SupportNodeStorage`] arena |
//! | `PrintObject::is_support_necessary` | [`is_support_necessary`] |
//! | `libnest2d::placers::EdgeCache` | [`EdgeCache`] |
//!
//! # Ownership model
//!
//! `super`'s index-arena rule applies to a **second** arena here:
//!
//! * [`SupportNodeStorage`] owns `Vec<SupportNode>` and hands out
//!   [`SupportNodeId`], mirroring upstream's `TreeSupportData::contact_nodes`
//!   (`vector<unique_ptr<SupportNode>>`, the sole owner) plus the raw
//!   `SupportNode*` that everything else passes around. Allocation only
//!   appends, so an id stays valid for the whole run.
//! * `TreeSupport::contact_nodes` (`vector<vector<SupportNode*>>`) becomes
//!   `Vec<Vec<SupportNodeId>>`.
//! * `SupportNode::{parent, child}` (`SupportNode*`, nullable) become
//!   `Option<SupportNodeId>`; `parents` and `merged_neighbours` become
//!   `Vec<SupportNodeId>` / `VecDeque<SupportNodeId>` (upstream uses a
//!   `std::list` and pushes at both ends).
//! * `std::map<const ExPolygon*, OverhangType>`, keyed on the address of an
//!   element of `Layer::loverhangs`, becomes [`TreeSupport::overhang_types`]:
//!   `Vec<Vec<OverhangType>>` indexed by `[object layer][index in loverhangs]`.
//! * The `Polygon *` keys of `draw_circles`'s `holePropagationInfos` become
//!   `(support layer index, area type, area index, hole index)`.
//!
//! The support layers upstream appends to `PrintObject::m_support_layers`
//! (`add_tree_support_layer`) are owned by the generator here and returned in
//! [`TreeSupportOutput::support_layers`], exactly as
//! [`super::tree_support_3d`] and [`super::support_material`] already do.
//!
//! # Deviations
//!
//! * **Determinism in `drop_nodes`.** Upstream's two node passes run under
//!   `tbb::parallel_for_each` with one global `tbb::spin_mutex` guarding every
//!   mutation, over a `std::vector` built from an `unordered_map`. Which node
//!   wins a `valid = false` race, and in which order new nodes land in the next
//!   layer, therefore depends on the thread schedule *and* the hash table
//!   layout — upstream's own output is not reproducible. Here the two passes
//!   run **sequentially in node insertion order** (see [`PointNodeMap`]), which
//!   is deterministic and is exactly what upstream produces on a single worker.
//! * **The wall-clock bail-out in `detect_overhangs`.** Upstream disables
//!   sharp-tail and small-overhang detection when the pass has been running for
//!   more than 30 s *or* when a layer produced more than 100 overhang
//!   expolygons, by writing shared `bool`s from inside a `parallel_for`. The
//!   timer term is dropped (a machine-speed-dependent branch cannot be
//!   reproduced); the `> 100` term is kept, both for the per-layer `continue`
//!   it triggers — which is deterministic and local — and, aggregated over all
//!   layers, for the two post-loop phases the flags gate.
//! * **The machine border** is passed in rather than derived. Upstream builds
//!   it from `get_bed_shape_with_excluded_area(print_config)` translated by
//!   `plate_origin - instances().front().shift`; neither the excluded area nor
//!   the instance shift is reachable through
//!   [`super::support_material::SupportObjectView`]. See
//!   [`generate_tree_support`] and [`machine_border`].
//! * **Painted enforcers / blockers** are fully wired. The sliced enforcers and
//!   blockers arrive through `SupportObjectView` with
//!   `project_and_append_custom_facets` already appended, and
//!   `m_vertical_enforcer_points` arrives as
//!   [`super::support_material::SupportObjectView::vertical_enforcer_points`],
//!   so the vertical-enforcer contact points of
//!   [`TreeSupport::generate_contact_points`] and the vertical-enforcer circles
//!   of [`detect_overhangs_for_organic`] are both produced.
//!
//! # Not ported
//!
//! * `TreeSupportProfiler`, `deleteDirectoryContents`, all
//!   `SUPPORT_TREE_DEBUG_TO_SVG` blocks and `spanning_tree_to_lines` (only the
//!   SVG dump uses it).
//! * `TreeSupport::move_bounds_to_contact_nodes`: it exists purely to rebuild
//!   the GUI's tree skeleton preview from the organic generator's output.
//! * `TreeSupport::insert_dropped_node`, `TreeSupportData::get_contours` and
//!   `find_closest_ex`: dead upstream (no caller).
//! * `TreeSupport::get_trim_support_regions`: declared and defined upstream but
//!   never called.
//! * The lightning **support** infill (`support_base_pattern = lightning`): it
//!   needs `FillLightning::Generator::generateTreesforSupport`, which
//!   [`crate::fill::lightning`] deliberately leaves unported. The branch walls
//!   are still emitted by `tree_supports_generate_paths`, so such a support is
//!   printable but has no infill inside the base areas. See
//!   [`TreeSupport::generate_toolpaths`].

use std::collections::{BTreeMap, HashMap, VecDeque};

use rayon::prelude::*;

use crate::bounding_box::BoundingBox;
use crate::clipper_utils::{
    diff, diff_clipped_ex_ex, diff_ex, intersection_ex, intersection_pl, offset, offset2_ex, offset_ex,
    offset_ex_jt, offset_jt, union_, union_ex, union_ex_two, ApplySafetyOffset,
};
use crate::expolygon::{
    self, expolygons_append_owned, expolygons_simplify, get_extents_expolygons, overlaps, projection_onto,
    to_polygons_expolygons, ExPolygon, ExPolygons,
};
use crate::extrusion_entity::{
    extrusion_entities_append_loops, extrusion_entities_append_paths, ExtrusionEntities, ExtrusionEntity,
};
use crate::extrusion_entity_collection::ExtrusionEntityCollection;
use crate::extrusion_role::ExtrusionRole;
use crate::fill::fill_base::{new_from_type, Fill, FillParams};
use crate::flow::Flow;
use crate::layer::{zs_from_layers, AreaGroup, SupportAreaType, SupportInnerType, SupportLayer};
use crate::libslic3r::scaling_factor;
use crate::libslic3r::{
    scale_, scaled, scaled_epsilon, scaled_resolution, unscale_, CoordF, CoordT, EPSILON, PI,
};
use crate::multipoint::MultiPoint;
use crate::point::{Point, Points};
use crate::polygon::{get_extents as polygon_extents, Polygon, Polygons};
use crate::polyline::Polylines;
use crate::print_config::{
    InfillPattern, PrintConfig, PrintObjectConfig, SupportMaterialInterfacePattern, SupportMaterialPattern,
    SupportMaterialStyle, SupportType,
};
use crate::print_region::nozzle_diameter_at;
use crate::shortest_path::{chain_and_reorder_extrusion_entities, chain_points};
use crate::slicing::SlicingParameters;
use slic3r_clipper::JoinType;

use super::minimum_spanning_tree::MinimumSpanningTree;
use super::tree_support_common::SUPPORT_TREE_CIRCLE_RESOLUTION;

/// `scaled<coord_t>(v)` for one component of an `f32` vector
/// (`Point.hpp:542-551`): Eigen converts `SCALING_FACTOR` to the matrix's scalar
/// type, so the division happens in **`f32`**, and the `.cast<coord_t>()`
/// truncates. Doing it in `f64` would round differently in the last bits.
#[inline]
fn scaled_f32(v: f32) -> CoordT {
    (v / scaling_factor() as f32) as CoordT
}
use super::support_common::{fill_expolygons_with_sheath_generate_paths, tree_supports_generate_paths};
use super::support_material::SupportObjectView;
use super::support_parameters::{support_material_interface_flow, SupportParameters};
use super::tree_support_common::round_up_divide;

// ---------------------------------------------------------------------------
// File-local scalar helpers
// ---------------------------------------------------------------------------

/// `SUPPORT_SURFACES_OFFSET_PARAMETERS`: `ClipperLib::jtSquare, 0.`.
const SUPPORT_SURFACES_JOIN_TYPE: JoinType = JoinType::Square;
/// The miter limit that goes with [`SUPPORT_SURFACES_JOIN_TYPE`]. Ignored for a
/// square join; kept so the call sites read like upstream's macro.
const SUPPORT_SURFACES_MITER_LIMIT: f64 = 0.;

/// `TAU`.
const TAU: f64 = 2.0 * PI;

/// `g_config_tree_support_collision_resolution`, in mm.
const RADIUS_SAMPLE_RESOLUTION: f64 = 0.2;

/// `TreeSupport::MAX_BRANCH_RADIUS`.
const MAX_BRANCH_RADIUS: f64 = 10.0;
/// `TreeSupport::MIN_BRANCH_RADIUS`.
const MIN_BRANCH_RADIUS: f64 = 0.4;
/// `TreeSupport::MAX_BRANCH_RADIUS_FIRST_LAYER`.
const MAX_BRANCH_RADIUS_FIRST_LAYER: f64 = 12.0;
/// `TreeSupport::MIN_BRANCH_RADIUS_FIRST_LAYER`.
const MIN_BRANCH_RADIUS_FIRST_LAYER: f64 = 2.0;

/// `g_config_support_sharp_tails`.
const G_CONFIG_SUPPORT_SHARP_TAILS: bool = true;

/// `SQ(x)`.
#[inline]
fn sq(x: f64) -> f64 {
    x * x
}

/// `dot_with_unscale(a, b)`: the dot product evaluated in millimetres.
#[inline]
fn dot_with_unscale(a: Point, b: Point) -> f64 {
    unscale_(a.x as f64) * unscale_(b.x as f64) + unscale_(a.y as f64) * unscale_(b.y as f64)
}

/// `vsize2_with_unscale(pt)`: the squared length in mm².
#[inline]
fn vsize2_with_unscale(pt: Point) -> f64 {
    dot_with_unscale(pt, pt)
}

/// `turn90_ccw(pt)`.
#[inline]
fn turn90_ccw(pt: Point) -> Point {
    Point::new(-pt.y, pt.x)
}

/// `normal(pt, scale)`: rescale `pt` so that its *scaled* length becomes
/// `scale`.
///
/// Upstream quirk, preserved: `length` is `scale_(sqrt(vsize2_with_unscale(pt)))`,
/// i.e. the length is computed in millimetres and then scaled back up, so the
/// intermediate rounding differs from `pt.norm()`. The early-out compares that
/// length against `SCALED_EPSILON` (100 scaled units) and returns `pt`
/// *unchanged* — not a zero vector. Pinned by
/// [`tests::normal_returns_short_vectors_unchanged`].
#[inline]
fn normal(pt: Point, scale: f64) -> Point {
    let length = scale_(vsize2_with_unscale(pt).sqrt());
    if length < scaled_epsilon() {
        return pt;
    }
    pt * (scale / length)
}

/// `bounding_box_middle(bbox)`: `(max + min) / 2`, with integer division.
#[inline]
fn bounding_box_middle(bbox: &BoundingBox) -> Point {
    (bbox.max + bbox.min) / 2
}

/// `is_inside_ex(polygon, pt)`.
#[inline]
fn is_inside_ex(polygon: &ExPolygon, pt: Point) -> bool {
    if !expolygon::get_extents(polygon).contains(pt) {
        return false;
    }
    // `ExPolygon::contains(pt)` upstream defaults `border_result` to `true`.
    polygon.contains(pt, true)
}

/// `is_inside_ex(polygons, pt)`.
#[inline]
fn is_inside_expolys(polygons: &[ExPolygon], pt: Point) -> bool {
    polygons.iter().any(|p| is_inside_ex(p, pt))
}

/// `offset_ex(src, delta, SUPPORT_SURFACES_OFFSET_PARAMETERS)`.
#[inline]
fn support_offset_ex(src: &[ExPolygon], delta: f32) -> ExPolygons {
    offset_ex_jt(
        src,
        delta,
        SUPPORT_SURFACES_JOIN_TYPE,
        SUPPORT_SURFACES_MITER_LIMIT,
    )
}

/// `offset(src, delta, SUPPORT_SURFACES_OFFSET_PARAMETERS)`.
#[inline]
fn support_offset_expolys(src: &[ExPolygon], delta: f32) -> Polygons {
    offset_jt(
        src,
        delta,
        SUPPORT_SURFACES_JOIN_TYPE,
        SUPPORT_SURFACES_MITER_LIMIT,
    )
}

// ---------------------------------------------------------------------------
// move_inside_expoly / move_inside_expolys / move_out_expolys
// ---------------------------------------------------------------------------

/// `move_inside_expolys(polygons, from, distance, max_move_distance)`: walk
/// every contour, keep the single globally closest projection and move `from`
/// onto it, inward when `distance > 0` and outward when `distance < 0`.
/// `distance == 0` snaps `from` onto the nearest contour point.
///
/// Upstream quirks, preserved:
///
/// * only `contour` is walked — the holes are ignored;
/// * each polygon is treated as closed by seeding `p0`/`p1` from its last two
///   points, so the closing edge is visited first;
/// * `projected_p_beyond_prev_segment` is *not* reset between polygons — it
///   carries over from the previous contour's last edge;
/// * `bestPoly` and `valid_pts` are computed and never read: the block that
///   would have combined the two best directions is commented out upstream;
/// * the `is_already_on_correct_side_of_boundary` branch only writes `from`
///   when `bestDist2 < distance * distance`, yet still returns `true`, so a
///   point that is already deep inside is reported as "moved" without moving.
///   All that is left of the removed guard is BBS's `// BBS. Remove this
///   condition.` comment.
fn move_inside_expolys(
    polygons: &[ExPolygon],
    from: &mut Point,
    distance: f64,
    max_move_distance: f64,
) -> bool {
    let mut ret = *from;
    let mut best_dist2 = f64::MAX;
    // Whether `from` is already on the right side of the boundary.
    let mut is_already_on_correct_side_of_boundary = false;
    for poly in polygons {
        if poly.contour.points.len() < 2 {
            continue;
        }
        let pts = &poly.contour.points;
        let mut p0 = pts[pts.len() - 2];
        let mut p1 = *pts.last().expect("non-empty");
        // Because we compare with `vsize2_with_unscale` here (no division by
        // zero), we also compare by `vsize2_with_unscale` inside the loop to
        // avoid integer rounding edge cases.
        let mut projected_p_beyond_prev_segment =
            dot_with_unscale(p1 - p0, *from - p0) >= vsize2_with_unscale(p1 - p0);
        for &p2 in pts {
            // X = A + (B-A) * ((B-A) · (P-A)) / |B-A|²: P projected on AB.
            let a = p1;
            let b = p2;
            let p = *from;
            let ab = b - a;
            let ap = p - a;
            let ab_length2 = vsize2_with_unscale(ab);
            if ab_length2 <= 0. {
                // A == B: the input polygon had two adjacent points on top of
                // each other. Skip only one of the points.
                p1 = p2;
                continue;
            }
            let dot_prod = dot_with_unscale(ab, ap);
            if dot_prod <= 0. {
                // x is projected to before ab.
                if projected_p_beyond_prev_segment {
                    // The case which looks like `> .`
                    projected_p_beyond_prev_segment = false;
                    let x = p1;
                    let dist2 = vsize2_with_unscale(x - p);
                    if dist2 < best_dist2 {
                        best_dist2 = dist2;
                        if distance == 0. {
                            ret = x;
                        } else {
                            // Inward direction irrespective of the sign of
                            // `distance`; the 10.0 retains precision for the
                            // eventual normalization.
                            let inward_dir = turn90_ccw(normal(ab, 10.0) + normal(p1 - p0, 10.0));
                            ret = x + normal(inward_dir, scale_(distance));
                            is_already_on_correct_side_of_boundary =
                                dot_with_unscale(inward_dir, p - x) * distance >= 0.;
                        }
                    }
                } else {
                    projected_p_beyond_prev_segment = false;
                    p0 = p1;
                    p1 = p2;
                    continue;
                }
            } else if dot_prod >= ab_length2 {
                // x is projected to beyond ab.
                projected_p_beyond_prev_segment = true;
                p0 = p1;
                p1 = p2;
                continue;
            } else {
                // x is projected properly onto the segment (not onto a vertex);
                // the case which looks like `| .`
                projected_p_beyond_prev_segment = false;
                let x = a + ab * (dot_prod / ab_length2);
                let dist2 = vsize2_with_unscale(p - x);
                if dist2 < best_dist2 {
                    best_dist2 = dist2;
                    if distance == 0. {
                        ret = x;
                    } else {
                        // Inward or outward depending on the sign of `distance`.
                        let inward_dir = turn90_ccw(normal(ab, scale_(distance)));
                        ret = x + inward_dir;
                        is_already_on_correct_side_of_boundary = dot_with_unscale(inward_dir, p - x) >= 0.;
                    }
                }
            }
            p0 = p1;
            p1 = p2;
        }
    }

    if is_already_on_correct_side_of_boundary {
        if best_dist2 < distance * distance {
            *from = ret;
        }
        true
    } else if best_dist2 < max_move_distance * max_move_distance {
        *from = ret;
        true
    } else {
        false
    }
}

/// `move_out_expolys(polygons, from, distance, max_move_distance)`: push `from`
/// out of `polygons` by at least `distance`, moving at most
/// `max_move_distance`. Uses `projection_onto`, which is more accurate but more
/// expensive than [`move_inside_expolys`]'s edge walk.
fn move_out_expolys(polygons: &[ExPolygon], from: &mut Point, distance: f64, max_move_distance: f64) -> bool {
    let polys_dilated = union_ex(&offset_ex(polygons, scale_(distance) as f32));
    let mut pt = projection_onto(&polys_dilated, *from);
    let outward_dir = pt - *from;
    let pt_max = *from + normal(outward_dir, scale_(max_move_distance));
    let dist2 = vsize2_with_unscale(outward_dir);
    if dist2 > sq(max_move_distance) {
        pt = pt_max;
    }
    if !is_inside_expolys(&polys_dilated, *from) {
        // Case 5: already outside and far enough, no need to move.
        true
    } else if !is_inside_expolys(polygons, *from) {
        // Case 4: already outside but not far enough.
        *from = pt;
        true
    } else if !is_inside_expolys(polygons, pt_max) {
        *from = pt_max;
        true
    } else {
        false
    }
}

/// `avoid_object_remove_extra_small_parts(expoly, avoid_region)`: subtract
/// `avoid_region` and keep only the largest remaining island.
///
/// Upstream quirk, preserved: the area is accumulated into a `float` and the
/// comparison is a strict `>`, so the *first* island of the maximum area wins
/// and islands whose `float`-rounded area is zero are all rejected.
fn avoid_object_remove_extra_small_parts(expoly: &ExPolygon, avoid_region: &[ExPolygon]) -> ExPolygons {
    let mut expolys_out = ExPolygons::new();
    if expoly.empty() {
        return expolys_out;
    }
    let mut expolys_avoid =
        diff_clipped_ex_ex(std::slice::from_ref(expoly), avoid_region, ApplySafetyOffset::No);
    let mut idx_max_area: Option<usize> = None;
    let mut max_area = 0f32;
    for (i, e) in expolys_avoid.iter().enumerate() {
        let a = e.area() as f32;
        if a > max_area {
            max_area = a;
            idx_max_area = Some(i);
        }
    }
    if let Some(i) = idx_max_area {
        expolys_out.push(std::mem::take(&mut expolys_avoid[i]));
    }
    expolys_out
}

// ---------------------------------------------------------------------------
// EdgeCache
// ---------------------------------------------------------------------------

/// `libnest2d::placers::EdgeCache<ExPolygon>`, reduced to the members
/// `generate_contact_points` uses: [`EdgeCache::circumference`],
/// [`EdgeCache::hole_circumference`], [`EdgeCache::hole_count`],
/// [`EdgeCache::coords`] and [`EdgeCache::hole_coords`].
///
/// It parameterises a contour by arc length so that a point can be sampled at a
/// relative distance in `[0, 1]`.
///
/// Upstream quirks, preserved:
///
/// * the ring is walked as an **open** polyline — `libnest2d`'s Slic3r adapter
///   hands out `points.cbegin() .. points.cend()` and the cache stops when
///   `next == end`, so the closing edge from the last point back to the first
///   is *not* part of the parameterisation. A sample at `distance = 1` is
///   therefore the last point, not the first. Pinned by
///   [`tests::edge_cache_leaves_the_closing_edge_out`];
/// * the point on the chosen edge is reconstructed from the edge's angle
///   (`first + round(ed * (cos a, sin a))`), not by linear interpolation, so it
///   can drift from the exact segment by a rounding unit;
/// * `angleToXaxis()` adds `2 π` to a negative `atan2`, which cannot change
///   `cos` / `sin`; that normalisation is therefore not reproduced.
///
/// The `corners()` / `accuracy()` half of the class is only used by the nesting
/// placer and is not ported.
#[derive(Debug, Clone, Default)]
pub struct EdgeCache {
    contour: ContourCache,
    holes: Vec<ContourCache>,
}

#[derive(Debug, Clone, Default)]
struct ContourCache {
    /// `emap`: the edges, in contour order.
    emap: Vec<(Point, Point)>,
    /// The cumulative length up to and including each edge.
    distances: Vec<f64>,
    full_distance: f64,
}

impl ContourCache {
    fn build(points: &[Point]) -> Self {
        let mut out = ContourCache::default();
        for w in points.windows(2) {
            out.emap.push((w[0], w[1]));
            out.full_distance += (w[1] - w[0]).cast::<f64>().norm();
            out.distances.push(out.full_distance);
        }
        out
    }

    /// `EdgeCache::coords(cache, distance)`.
    fn coords(&self, distance: f64) -> Point {
        debug_assert!((0. ..=1.0).contains(&distance));
        if self.distances.is_empty() || self.emap.is_empty() {
            return Point::new(0, 0);
        }
        // `distance` is from 0.0 to 1.0; scale it up to the full length of the
        // circumference.
        let d = distance * self.full_distance;
        // `std::lower_bound`: the first entry that is not less than `d`. When
        // `d` is the full length that is the last edge; upstream would index
        // one past the end there, which is only reachable with `distance` > 1.
        let idx = self
            .distances
            .partition_point(|&x| x < d)
            .min(self.emap.len() - 1);
        let edge = self.emap[idx];
        // The remaining distance on the target edge.
        let ed = d - if idx > 0 { self.distances[idx - 1] } else { 0. };
        let dx = (edge.1.x - edge.0.x) as f64;
        let dy = (edge.1.y - edge.0.y) as f64;
        let angle = dy.atan2(dx);
        Point::new(
            edge.0.x + (ed * angle.cos()).round() as CoordT,
            edge.0.y + (ed * angle.sin()).round() as CoordT,
        )
    }
}

impl EdgeCache {
    /// `EdgeCache(const RawShape& sh)`.
    pub fn new(expoly: &ExPolygon) -> Self {
        EdgeCache {
            contour: ContourCache::build(&expoly.contour.points),
            holes: expoly
                .holes
                .iter()
                .map(|h| ContourCache::build(&h.points))
                .collect(),
        }
    }

    /// `EdgeCache::holeCount()`.
    pub fn hole_count(&self) -> usize {
        self.holes.len()
    }

    /// `EdgeCache::circumference()`.
    pub fn circumference(&self) -> f64 {
        self.contour.full_distance
    }

    /// `EdgeCache::circumference(hidx)`.
    pub fn hole_circumference(&self, hidx: usize) -> f64 {
        self.holes[hidx].full_distance
    }

    /// `EdgeCache::coords(distance)`.
    pub fn coords(&self, distance: f64) -> Point {
        self.contour.coords(distance)
    }

    /// `EdgeCache::coords(hidx, distance)`.
    pub fn hole_coords(&self, hidx: usize, distance: f64) -> Point {
        self.holes[hidx].coords(distance)
    }
}

// ---------------------------------------------------------------------------
// LayerHeightData / SupportNode
// ---------------------------------------------------------------------------

/// `Slic3r::LayerHeightData`.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct LayerHeightData {
    pub print_z: CoordF,
    pub height: CoordF,
    pub obj_layer_nr: usize,
}

impl LayerHeightData {
    pub fn new(print_z: CoordF, height: CoordF, obj_layer_nr: usize) -> Self {
        Self {
            print_z,
            height,
            obj_layer_nr,
        }
    }
    /// `LayerHeightData::bottom_z()`.
    #[inline]
    pub fn bottom_z(&self) -> CoordF {
        self.print_z - self.height
    }
}

/// `Slic3r::TreeNodeType`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TreeNodeType {
    /// `eCircle`.
    #[default]
    Circle,
    /// `eSquare`: declared upstream but never assigned.
    Square,
    /// `ePolygon`.
    Polygon,
}

/// An index into [`SupportNodeStorage`]; upstream's `SupportNode*`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct SupportNodeId(pub usize);

/// `Slic3r::SupportNode`: the metadata of a node in the tree.
#[derive(Debug, Clone)]
pub struct SupportNode {
    /// The number of layers to the top of this branch. A negative value means a
    /// virtual node between the support and the overhang, which is not extruded.
    pub distance_to_top: i32,
    /// Distance to the bottom contact, in mm.
    pub dist_mm_to_top: CoordF,
    /// The position of this node on the layer.
    pub position: Point,
    /// Movement towards the neighbour centre or the outline.
    pub movement: Point,
    pub radius: CoordF,
    pub max_move_dist: CoordF,
    pub node_type: TreeNodeType,
    pub is_corner: bool,
    pub is_processed: bool,
    pub need_extra_wall: bool,
    pub is_sharp_tail: bool,
    pub valid: bool,
    /// When `node_type == Polygon`, the original overhang area.
    pub overhang: ExPolygon,
    /// The direction of the skin lines above the tip of the branch. Determines
    /// in which direction the branch's width is reduced.
    pub skin_direction: Point,
    /// The number of support roof layers below this one.
    pub support_roof_layers_below: i32,
    pub obj_layer_nr: i32,
    /// Whether to try to go towards the build plate. A node inside the collision
    /// areas has no choice but to go towards the model.
    pub to_buildplate: bool,
    /// The originating node for this one, one layer higher.
    pub parent: Option<SupportNodeId>,
    pub parents: Vec<SupportNodeId>,
    pub child: Option<SupportNodeId>,
    /// All neighbours (on the same layer) that were merged into this node.
    pub merged_neighbours: VecDeque<SupportNodeId>,
    pub print_z: CoordF,
    pub height: CoordF,
}

impl Default for SupportNode {
    /// `SupportNode()`.
    fn default() -> Self {
        SupportNode {
            distance_to_top: 0,
            dist_mm_to_top: 0.,
            position: Point::new(0, 0),
            movement: Point::new(0, 0),
            radius: 0.,
            max_move_dist: 0.,
            node_type: TreeNodeType::Circle,
            is_corner: false,
            is_processed: false,
            need_extra_wall: false,
            is_sharp_tail: false,
            valid: true,
            overhang: ExPolygon::new(),
            skin_direction: Point::new(0, 0),
            support_roof_layers_below: 0,
            obj_layer_nr: 0,
            to_buildplate: true,
            parent: None,
            parents: Vec::new(),
            child: None,
            merged_neighbours: VecDeque::new(),
            print_z: 0.,
            height: 0.,
        }
    }
}

/// The arena that owns every [`SupportNode`], mirroring upstream's
/// `TreeSupportData::contact_nodes` (`vector<unique_ptr<SupportNode>>`).
///
/// See the module doc for the ownership model. Allocation only appends, so a
/// [`SupportNodeId`] handed out here stays valid for the whole generation run.
#[derive(Debug, Clone, Default)]
pub struct SupportNodeStorage {
    nodes: Vec<SupportNode>,
    /// `SupportNode::diameter_angle_scale_factor`, a `static double` upstream
    /// that the node constructor reads. It is written once per run by
    /// `drop_nodes`; keeping it on the arena removes the global.
    pub diameter_angle_scale_factor: f64,
}

impl std::ops::Index<SupportNodeId> for SupportNodeStorage {
    type Output = SupportNode;
    #[inline]
    fn index(&self, id: SupportNodeId) -> &SupportNode {
        &self.nodes[id.0]
    }
}

impl std::ops::IndexMut<SupportNodeId> for SupportNodeStorage {
    #[inline]
    fn index_mut(&mut self, id: SupportNodeId) -> &mut SupportNode {
        &mut self.nodes[id.0]
    }
}

impl SupportNodeStorage {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn len(&self) -> usize {
        self.nodes.len()
    }

    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }

    /// `TreeSupportData::create_node(...)` plus the `SupportNode(...)`
    /// constructor it wraps: allocate the node, wire it to its parent, and set
    /// `movement`.
    #[allow(clippy::too_many_arguments)]
    pub fn create_node(
        &mut self,
        position: Point,
        distance_to_top: i32,
        obj_layer_nr: i32,
        support_roof_layers_below: i32,
        to_buildplate: bool,
        parent: Option<SupportNodeId>,
        print_z: CoordF,
        height: CoordF,
        dist_mm_to_top: CoordF,
        radius: CoordF,
    ) -> SupportNodeId {
        let id = SupportNodeId(self.nodes.len());
        let mut node = SupportNode {
            distance_to_top,
            dist_mm_to_top,
            position,
            radius,
            support_roof_layers_below,
            obj_layer_nr,
            to_buildplate,
            parent,
            print_z,
            height,
            ..Default::default()
        };
        if let Some(pid) = parent {
            let p = &self.nodes[pid.0];
            node.parents.push(pid);
            node.node_type = p.node_type;
            node.overhang = p.overhang.clone();
            if node.dist_mm_to_top == 0. {
                node.dist_mm_to_top = p.dist_mm_to_top + p.height;
            }
            if node.radius == 0. && p.radius > 0. {
                node.radius =
                    p.radius + (node.dist_mm_to_top - p.dist_mm_to_top) * self.diameter_angle_scale_factor;
            }
            node.is_sharp_tail = p.is_sharp_tail;
            node.skin_direction = p.skin_direction;
            let merged: Vec<SupportNodeId> = p.merged_neighbours.iter().copied().collect();
            // `create_node` sets `movement` after construction.
            node.movement = position - p.position;
            self.nodes[pid.0].child = Some(id);
            for n in merged {
                self.nodes[n.0].child = Some(id);
                node.parents.push(n);
            }
        }
        self.nodes.push(node);
        id
    }
}

/// The insertion-ordered replacement for upstream's
/// `std::unordered_map<Point, SupportNode*, PointHash>` in `drop_nodes`.
///
/// `drop_nodes` both iterates the map (upstream in hash order, into a
/// `std::vector` that a `parallel_for_each` then walks) and looks nodes up by
/// position. Insertion order makes the walk deterministic; `insert` keeps the
/// first position and overwrites the value, which is what `map[key] = value`
/// does for a key that is already present.
#[derive(Debug, Clone, Default)]
pub struct PointNodeMap {
    order: Vec<(Point, SupportNodeId)>,
    index_of: HashMap<Point, usize>,
}

impl PointNodeMap {
    fn insert(&mut self, pt: Point, id: SupportNodeId) {
        match self.index_of.get(&pt) {
            Some(&i) => self.order[i].1 = id,
            None => {
                self.index_of.insert(pt, self.order.len());
                self.order.push((pt, id));
            }
        }
    }

    fn get(&self, pt: Point) -> Option<SupportNodeId> {
        self.index_of.get(&pt).map(|&i| self.order[i].1)
    }

    fn points(&self) -> Vec<Point> {
        self.order.iter().map(|(p, _)| *p).collect()
    }

    fn entries(&self) -> &[(Point, SupportNodeId)] {
        &self.order
    }

    fn is_empty(&self) -> bool {
        self.order.is_empty()
    }
}

// ---------------------------------------------------------------------------
// TreeSupportData
// ---------------------------------------------------------------------------

/// The key of the collision / avoidance caches: upstream's `RadiusLayerPair`.
///
/// Upstream hashes `std::hash<coord_t>()(elem.radius)` — the `coordf_t` radius
/// is *truncated to an integer* for the hash — and compares the two `coordf_t`
/// exactly. Rust needs `Eq`, so the radius is keyed on its bit pattern here,
/// which is the same equivalence: every radius reaching the cache has been
/// through [`TreeSupportData::ceil_radius`], so equal radii are bit-identical
/// and no negative zero can occur. `recursions` is part of upstream's struct but
/// of neither its hash nor its equality, so it is not a key here either.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct RadiusLayerKey {
    radius_bits: u64,
    layer_nr: usize,
}

impl RadiusLayerKey {
    #[inline]
    fn new(radius: f64, layer_nr: usize) -> Self {
        Self {
            radius_bits: radius.to_bits(),
            layer_nr,
        }
    }
}

/// `Slic3r::TreeSupportData`: the lazily-filled tree guidance volumes.
///
/// # Deviation: recursion
///
/// `calculate_avoidance` recurses one layer at a time and guards the C++ stack
/// with a `max_recursion_depth = 100` trick (force the layer 100 below to be
/// computed first, ignoring the result). [`TreeSupportData::get_avoidance`]
/// instead walks *up* from the deepest already-cached layer for that radius,
/// which computes exactly the same sequence of offsets and unions with no
/// recursion at all, so the guard has nothing left to guard and is not ported.
#[derive(Debug, Clone, Default)]
pub struct TreeSupportData {
    pub is_slim: bool,
    /// `m_xy_distance`: the required clearance between the model and the
    /// branches.
    pub xy_distance: CoordF,
    /// `branch_scale_factor`: `tan(tree_support_branch_angle)`.
    pub branch_scale_factor: f64,
    /// `m_radius_sample_resolution`: radii are rounded up to a multiple of this.
    pub radius_sample_resolution: CoordF,
    /// `m_layer_outlines`: the simplified `lslices` of every object layer.
    pub layer_outlines: Vec<ExPolygons>,
    /// `m_layer_outlines_below`: the union of the contours of all layers below.
    pub layer_outlines_below: Vec<ExPolygons>,
    /// `m_max_move_distances`.
    pub max_move_distances: Vec<f64>,
    pub layer_heights: Vec<LayerHeightData>,
    collision_cache: HashMap<RadiusLayerKey, ExPolygons>,
    avoidance_cache: HashMap<RadiusLayerKey, ExPolygons>,
}

impl TreeSupportData {
    /// `TreeSupportData(const PrintObject&, xy_distance, radius_sample_resolution)`.
    pub fn new(
        object_config: &PrintObjectConfig,
        layers: &[crate::layer::Layer],
        xy_distance: CoordF,
        radius_sample_resolution: CoordF,
    ) -> Self {
        let branch_scale_factor = (object_config.tree_support_branch_angle() * PI / 180.).tan();
        let mut out = TreeSupportData {
            is_slim: false,
            xy_distance,
            branch_scale_factor,
            radius_sample_resolution,
            layer_outlines: Vec::with_capacity(layers.len()),
            layer_outlines_below: Vec::with_capacity(layers.len()),
            max_move_distances: vec![0.; layers.len()],
            layer_heights: Vec::new(),
            collision_cache: HashMap::new(),
            avoidance_cache: HashMap::new(),
        };
        for (layer_nr, layer) in layers.iter().enumerate() {
            out.max_move_distances[layer_nr] = layer.height * branch_scale_factor;
            let mut outline = ExPolygons::new();
            for poly in &layer.lslices {
                poly.simplify_into(scale_(radius_sample_resolution), &mut outline);
            }
            if layer_nr == 0 {
                out.layer_outlines_below.push(outline.clone());
            } else {
                let below = union_ex_two(
                    out.layer_outlines_below
                        .last()
                        .expect("layer_nr > 0 implies a previous entry"),
                    &outline,
                );
                out.layer_outlines_below.push(below);
            }
            out.layer_outlines.push(outline);
        }
        out
    }

    /// `TreeSupportData::ceil_radius(radius)`: round up to a multiple of
    /// `m_radius_sample_resolution`.
    pub fn ceil_radius(&self, radius: CoordF) -> CoordF {
        let factor = (radius / self.radius_sample_resolution) as usize;
        let remains = radius - self.radius_sample_resolution * factor as f64;
        if remains > EPSILON {
            radius + self.radius_sample_resolution - remains
        } else {
            radius
        }
    }

    /// `TreeSupportData::calculate_collision(key)`, without the cache insert.
    fn calculate_collision(&self, radius: CoordF, layer_nr: usize) -> ExPolygons {
        debug_assert!(layer_nr < self.layer_outlines.len());
        let collision_areas = offset_ex(
            &self.layer_outlines[layer_nr],
            scale_(radius + self.xy_distance) as f32,
        );
        expolygons_simplify(&collision_areas, scale_(self.radius_sample_resolution))
    }

    /// `TreeSupportData::get_collision(radius, layer_nr)`.
    pub fn get_collision(&mut self, radius: CoordF, layer_nr: usize) -> &ExPolygons {
        let radius = self.ceil_radius(radius);
        let key = RadiusLayerKey::new(radius, layer_nr);
        if !self.collision_cache.contains_key(&key) {
            let v = self.calculate_collision(radius, layer_nr);
            self.collision_cache.insert(key, v);
        }
        &self.collision_cache[&key]
    }

    /// Seed the collision cache with an already computed entry. Used by
    /// [`TreeSupport::drop_nodes`]'s parallel pre-computation.
    fn put_collision(&mut self, radius: CoordF, layer_nr: usize, v: ExPolygons) {
        self.collision_cache
            .entry(RadiusLayerKey::new(radius, layer_nr))
            .or_insert(v);
    }

    /// `TreeSupportData::get_avoidance(radius, layer_nr)`.
    ///
    /// See the type's doc for why this is a loop rather than upstream's
    /// recursion.
    pub fn get_avoidance(&mut self, radius: CoordF, layer_nr: usize) -> &ExPolygons {
        let radius = self.ceil_radius(radius);
        if self
            .avoidance_cache
            .contains_key(&RadiusLayerKey::new(radius, layer_nr))
        {
            return &self.avoidance_cache[&RadiusLayerKey::new(radius, layer_nr)];
        }
        // Find the deepest layer that is already cached for this radius.
        let mut first_missing = 0usize;
        for l in (0..=layer_nr).rev() {
            if self.avoidance_cache.contains_key(&RadiusLayerKey::new(radius, l)) {
                first_missing = l + 1;
                break;
            }
        }
        for l in first_missing..=layer_nr {
            let mut avoidance_areas = if l > 0 {
                let below = &self.avoidance_cache[&RadiusLayerKey::new(radius, l - 1)];
                offset_ex(below, scale_(-self.max_move_distances[l - 1]) as f32)
            } else {
                ExPolygons::new()
            };
            let collision = self.get_collision(radius, l).clone();
            avoidance_areas.extend(collision);
            let avoidance_areas = union_ex(&avoidance_areas);
            self.avoidance_cache
                .insert(RadiusLayerKey::new(radius, l), avoidance_areas);
        }
        &self.avoidance_cache[&RadiusLayerKey::new(radius, layer_nr)]
    }

    /// `TreeSupportData::get_contours_with_holes(layer_nr)`.
    pub fn get_contours_with_holes(&self, layer_nr: usize) -> Polygons {
        let mut contours = Polygons::new();
        for expoly in &self.layer_outlines[layer_nr] {
            for i in 0..expoly.num_contours() {
                contours.push(expoly.contour_or_hole(i).clone());
            }
        }
        contours
    }
}

// ---------------------------------------------------------------------------
// PrintObject::remove_bridges_from_contacts (the BBS overload)
// ---------------------------------------------------------------------------

/// The pieces of a `LayerRegion` that [`remove_bridges_from_contacts_bbs`]
/// reads.
struct BbsBridgeRegion<'a> {
    /// `layerm->perimeters.as_polylines()`.
    perimeter_polylines: Polylines,
    /// `layerm->bridging_flow(frPerimeter, object_config.thick_bridges)`.
    perimeter_bridge_flow: Flow,
    /// `layerm->fill_surfaces.surfaces`.
    fill_surfaces: &'a [crate::surface::Surface],
    /// `layerm->unsupported_bridge_edges`.
    unsupported_bridge_edges: &'a Polylines,
}

/// `PrintObject::remove_bridges_from_contacts(lower_layer, current_layer, extrusion_width, overhang_regions, max_bridge_length, break_bridge)`.
///
/// A different function from
/// [`super::support_common::remove_bridges_from_contacts`], which ports
/// `SupportMaterialInternal::remove_bridges_from_contacts`: this one takes a
/// `max_bridge_length` and drops bridges *longer* than it instead of anchoring
/// them, and it grows the lower slices by half the passed extrusion width
/// rather than by half the wall nozzle diameter.
///
/// It lives in `PrintObject.cpp` upstream. `TreeSupport::detect_overhangs` is
/// its only caller here; if a second one appears (upstream also reaches it from
/// `PrintObject::detect_overhangs_for_lift`), move it to `print_object/`.
///
/// `break_bridge` is `false` at the tree-support call site, which makes both
/// `break_bridge` arms — the equally-spaced re-splitting of a long perimeter
/// bridge, and the grid of holes cut into a large `stBottomBridge` surface —
/// dead there. They are ported anyway so the function is complete.
fn remove_bridges_from_contacts_bbs(
    lower_layer_lslices: &ExPolygons,
    lower_layer_lslices_bboxes: &[BoundingBox],
    regions: &[BbsBridgeRegion<'_>],
    extrusion_width: f32,
    overhang_regions: &mut ExPolygons,
    max_bridge_length: f32,
    break_bridge: bool,
) {
    // Extrusion width accounts for the roundings of the extrudates. It is the
    // maximum width of the extrudate.
    let fw = extrusion_width;
    let lower_layer_polygons = to_polygons_expolygons(lower_layer_lslices);
    let mut all_bridges = Polygons::new();
    for region in regions {
        let mut bridges = Polygons::new();
        // Surface supporting this layer, expanded by 0.5 * nozzle_diameter, as
        // we consider this kind of overhang to be sufficiently supported.
        //
        // Upstream FIXME, preserved: to mimic the decision in the perimeter
        // generator we should use half the external perimeter width.
        let lower_grown_slices = offset_jt(
            &lower_layer_polygons,
            0.5 * fw,
            SUPPORT_SURFACES_JOIN_TYPE,
            SUPPORT_SURFACES_MITER_LIMIT,
        );
        let overhang_perimeters =
            crate::clipper_utils::diff_pl(&region.perimeter_polylines, &lower_grown_slices);
        // Only consider straight overhangs whose endpoints are inside the
        // layer's slices. Since these are bridges we cannot assume the width is
        // larger than the spacing, so take the largest value and apply a safety
        // offset so that no gaps are left in between.
        let w = region
            .perimeter_bridge_flow
            .scaled_width()
            .max(region.perimeter_bridge_flow.scaled_spacing()) as f32;
        for mut polyline in overhang_perimeters {
            if !polyline.is_straight() {
                continue;
            }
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
                            .is_some_and(|b| b.contains(pts[j]))
                        && lower_layer_lslices[i].contains(pts[j], true)
                    {
                        supported[j] = true;
                    }
                }
                i += 1;
            }
            if !(supported[0] && supported[1]) {
                continue;
            }
            let mut lines = Polylines::new();
            if polyline.length() > max_bridge_length as f64 + 10. {
                if break_bridge {
                    // Equally divide the polyline.
                    let len = polyline.length() / (polyline.length() / max_bridge_length as f64).ceil();
                    lines = polyline.equally_spaced_lines(len);
                    for line in lines.iter_mut() {
                        if line.is_valid() {
                            line.clip_start(fw as f64);
                        }
                        if line.is_valid() {
                            line.clip_end(fw as f64);
                        }
                    }
                }
            } else {
                lines.push(polyline);
            }
            // Offset the polylines into thick lines.
            for line in &lines {
                let thick = crate::clipper_utils::offset_polyline(
                    line,
                    0.5 * w + 10.,
                    crate::clipper_utils::DEFAULT_LINE_JOIN_TYPE,
                    crate::clipper_utils::DEFAULT_LINE_MITER_LIMIT,
                    crate::clipper_utils::DEFAULT_END_TYPE,
                );
                bridges.extend(thick);
            }
        }
        bridges = union_(&bridges);

        // Remove the entire bridges and only support the unsupported edges.
        //
        // Upstream FIXME, preserved: the bridged regions are already collected
        // as `layerm->bridged`; that could be used instead.
        for surface in region.fill_surfaces {
            if surface.surface_type != crate::surface::SurfaceType::BottomBridge
                || surface.bridge_angle == -1.
            {
                continue;
            }
            let bbox = expolygon::get_extents(&surface.expolygon);
            let bbox_size = bbox.size();
            if (bbox_size.x as f32) < max_bridge_length && (bbox_size.y as f32) < max_bridge_length {
                bridges.extend(expolygon::to_polygons(&surface.expolygon));
            } else if break_bridge {
                let mut holes = Polygons::new();
                let x0 = bbox.min.x;
                let x1 = bbox.max.x;
                let y0 = bbox.min.y;
                let y1 = bbox.max.y;
                // Grid line width.
                let grid_lw = (w / 2.) as CoordT;
                let dir_x = surface.bridge_angle.cos();
                let dir_y = surface.bridge_angle.sin();
                if dir_x.abs() > dir_y.abs() {
                    // Cut the bridge along the x axis if the bridge direction is
                    // aligned to x more than to y. Note: `bridge_angle` may be
                    // pi, so it cannot be compared against 0 and pi/2.
                    let step = (bbox_size.x as f64 / (bbox_size.x as f32 / max_bridge_length).ceil() as f64)
                        as CoordT;
                    let mut x = x0 + step;
                    while step > 0 && x < x1 {
                        holes.push(Polygon::from_points(vec![
                            Point::new(x - grid_lw, y0),
                            Point::new(x + grid_lw, y0),
                            Point::new(x + grid_lw, y1),
                            Point::new(x - grid_lw, y1),
                        ]));
                        x += step;
                    }
                } else {
                    let step = (bbox_size.y as f64 / (bbox_size.y as f32 / max_bridge_length).ceil() as f64)
                        as CoordT;
                    let mut y = y0 + step;
                    while step > 0 && y < y1 {
                        holes.push(Polygon::from_points(vec![
                            Point::new(x0, y - grid_lw),
                            Point::new(x0, y + grid_lw),
                            Point::new(x1, y + grid_lw),
                            Point::new(x1, y - grid_lw),
                        ]));
                        y += step;
                    }
                }
                let expoly = diff_ex(
                    std::slice::from_ref(&surface.expolygon),
                    &holes,
                    ApplySafetyOffset::No,
                );
                bridges.extend(to_polygons_expolygons(&expoly));
            }
        }
        // Remove the unsupported ends of the bridges from the bridged areas.
        //
        // Upstream FIXME, preserved: add supports at regular intervals to
        // support long bridges.
        if !region.unsupported_bridge_edges.is_empty() {
            let unsupported = crate::clipper_utils::offset_polylines(
                region.unsupported_bridge_edges,
                scale_(crate::print::SUPPORT_MATERIAL_MARGIN) as f32,
                SUPPORT_SURFACES_JOIN_TYPE,
                SUPPORT_SURFACES_MITER_LIMIT,
                crate::clipper_utils::DEFAULT_END_TYPE,
            );
            bridges = diff(&bridges, &unsupported, ApplySafetyOffset::No);
        }
        all_bridges.extend(bridges);
    }
    *overhang_regions = diff_ex(overhang_regions, &all_bridges, ApplySafetyOffset::Yes);
}

// ---------------------------------------------------------------------------
// OverhangCluster
// ---------------------------------------------------------------------------

/// `struct OverhangCluster`, local to `TreeSupport::detect_overhangs`.
///
/// `std::map<int, const ExPolygon*> layer_overhangs` becomes a map from the
/// object layer index to the index of the overhang inside that layer's entry of
/// `overhangs_all_layers`.
///
/// Upstream quirk, preserved: the constructor calls `push_back` while `offset`
/// is still its default `0`, so the *seed* overhang joins `merged_poly`
/// undilated while every later one is dilated by the extrusion width.
#[derive(Debug, Clone, Default)]
struct OverhangCluster {
    layer_overhangs: BTreeMap<usize, usize>,
    merged_poly: ExPolygons,
    merged_bbox: BoundingBox,
    min_layer: i64,
    max_layer: i64,
    offset: CoordF,
    is_cantilever: bool,
    is_sharp_tail: bool,
    is_small_overhang: bool,
}

impl OverhangCluster {
    /// `OverhangCluster(const ExPolygon*, int layer_nr)`.
    fn new(expoly: &ExPolygon, layer_nr: usize, overhang_idx: usize) -> Self {
        let mut out = OverhangCluster {
            min_layer: 10_000_000,
            max_layer: 0,
            ..Default::default()
        };
        out.push_back(expoly, layer_nr, overhang_idx);
        out
    }

    /// `OverhangCluster::push_back(const ExPolygon*, int layer_nr)`.
    fn push_back(&mut self, expoly: &ExPolygon, layer_nr: usize, overhang_idx: usize) {
        // `std::map::emplace` does not overwrite an existing key.
        self.layer_overhangs.entry(layer_nr).or_insert(overhang_idx);
        let dilate1 = offset_ex(std::slice::from_ref(expoly), self.offset as f32);
        if !dilate1.is_empty() {
            self.merged_poly = union_ex_two(&self.merged_poly, &dilate1);
        }
        self.min_layer = self.min_layer.min(layer_nr as i64);
        self.max_layer = self.max_layer.max(layer_nr as i64);
        self.merged_bbox.merge_bbox(&get_extents_expolygons(&dilate1));
    }

    /// `OverhangCluster::push_back_if_intersects(const ExPolygon&, int layer_nr, coordf_t offset)`:
    /// the combination of `intersects` and `push_back` that saves one
    /// `offset_ex`.
    fn push_back_if_intersects(
        &mut self,
        region: &ExPolygon,
        layer_nr: usize,
        overhang_idx: usize,
        offset_v: CoordF,
        overhangs_all_layers: &[ExPolygons],
    ) -> bool {
        let mut is_intersect = false;
        let mut dilate1 = ExPolygons::new();
        let mut bbox = BoundingBox::new();
        // Upstream writes this as `do { ... } while (0)` with `break`s.
        'do_while: {
            if layer_nr < 1 {
                break 'do_while;
            }
            let Some(&prev_idx) = self.layer_overhangs.get(&(layer_nr - 1)) else {
                break 'do_while;
            };
            let overhang = &overhangs_all_layers[layer_nr - 1][prev_idx];
            self.offset = offset_v;
            dilate1 = offset_ex(std::slice::from_ref(region), offset_v as f32);
            if dilate1.is_empty() {
                break 'do_while;
            }
            bbox = get_extents_expolygons(&dilate1);
            if !self.merged_bbox.overlap(&bbox) {
                break 'do_while;
            }
            is_intersect = overlaps(std::slice::from_ref(overhang), &dilate1);
        }
        if is_intersect {
            self.layer_overhangs.entry(layer_nr).or_insert(overhang_idx);
            self.merged_poly = union_ex_two(&self.merged_poly, &dilate1);
            self.min_layer = self.min_layer.min(layer_nr as i64);
            self.max_layer = self.max_layer.max(layer_nr as i64);
            self.merged_bbox.merge_bbox(&bbox);
        }
        is_intersect
    }
}

/// `TreeSupport::OverhangType`: how an entry of `Layer::loverhangs` was found.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum OverhangType {
    /// `Detected`: an ordinary geometric overhang.
    #[default]
    Detected,
    /// `Enforced`: produced by a support enforcer.
    Enforced,
    /// `SharpTail`: a thin floating feature.
    SharpTail,
}

// ---------------------------------------------------------------------------
// TreeSupport
// ---------------------------------------------------------------------------

/// `Slic3r::TreeSupport`: the BBS non-organic tree support generator.
///
/// Upstream keeps a `PrintObject*` and writes the support layers straight into
/// it. Here the object arrives as a
/// [`SupportObjectView`](super::support_material::SupportObjectView) argument on
/// every method that needs it, and the support layers are owned by the
/// generator until [`TreeSupport::into_output`] hands them over.
pub struct TreeSupport<'a> {
    print_config: &'a PrintConfig,
    object_config: &'a PrintObjectConfig,
    slicing_params: SlicingParameters,
    /// `m_support_params`. `base_fill_pattern` may have been rewritten to
    /// `ipLightning` by the constructor, so this is the generator's own copy.
    support_params: SupportParameters,
    /// `TreeSupport::support_type`. Public because [`is_support_necessary`]
    /// overwrites it with `stTreeAuto` before running the detection.
    pub support_type: SupportType,
    /// `m_machine_border`, already in the object's coordinate frame.
    machine_border: ExPolygon,

    /// The support layers upstream appends to `PrintObject::m_support_layers`.
    pub support_layers: Vec<SupportLayer>,
    /// `TreeSupport::contact_nodes`.
    pub contact_nodes: Vec<Vec<SupportNodeId>>,
    /// The arena backing every id in `contact_nodes`.
    pub nodes: SupportNodeStorage,
    /// `m_ts_data`.
    pub ts_data: TreeSupportData,

    /// `avg_node_per_layer`.
    pub avg_node_per_layer: i32,
    /// `nodes_angle`.
    pub nodes_angle: f32,
    pub has_sharp_tails: bool,
    pub has_cantilever: bool,
    pub max_cantilever_dist: f64,
    /// `overhang_types`, indexed by `[object layer][index in loverhangs]`.
    pub overhang_types: Vec<Vec<OverhangType>>,

    /// `m_raft_layers`.
    raft_layers: usize,
    /// `m_highest_overhang_layer`.
    highest_overhang_layer: usize,
    base_radius: CoordF,
    diameter_angle_scale_factor: f64,
    top_z_distance: f32,
    is_strong: bool,
    is_slim: bool,
    with_infill: bool,
}

impl<'a> TreeSupport<'a> {
    /// `TreeSupport::TreeSupport(PrintObject&, const SlicingParameters&)`.
    ///
    /// `machine_border` is upstream's `m_machine_border`, already translated
    /// into the object's coordinate frame; see [`machine_border`].
    pub fn new(
        object: &SupportObjectView<'a>,
        support_params: &SupportParameters,
        machine_border: ExPolygon,
    ) -> Self {
        let object_config = object.object_config;
        let slicing_params = *object.slicing_params;
        let mut support_params = support_params.clone();
        let raft_layers = slicing_params.base_raft_layers + slicing_params.interface_raft_layers;
        let support_type = object_config.support_type();

        let mut support_pattern = object_config.support_base_pattern();
        if support_params.support_style == SupportMaterialStyle::TreeHybrid
            && support_pattern == SupportMaterialPattern::Default
        {
            support_pattern = SupportMaterialPattern::Rectilinear;
        }
        if support_pattern == SupportMaterialPattern::Lightning {
            support_params.base_fill_pattern = InfillPattern::Lightning;
        }
        let diameter_angle_scale_factor =
            (object_config.tree_support_branch_diameter_angle() * PI / 180.).clamp(0., 0.5 * PI - EPSILON);
        let is_slim = support_type.is_tree_slim(support_params.support_style);
        let is_strong =
            support_type.is_tree() && support_params.support_style == SupportMaterialStyle::TreeStrong;
        let base_radius = MIN_BRANCH_RADIUS.max(object_config.tree_support_branch_diameter() / 2.);
        // By default a tree support needs no infill, unless it is a tree hybrid
        // which contains normal nodes.
        let with_infill = support_pattern != SupportMaterialPattern::None
            && support_pattern != SupportMaterialPattern::Default;
        let mut top_z_distance = object_config.support_top_z_distance() as f32;
        if top_z_distance > EPSILON as f32 {
            top_z_distance = top_z_distance.max(slicing_params.min_layer_height as f32);
        }

        TreeSupport {
            print_config: object.print_config,
            object_config,
            slicing_params,
            support_params,
            support_type,
            machine_border,
            support_layers: Vec::new(),
            contact_nodes: Vec::new(),
            nodes: SupportNodeStorage::new(),
            ts_data: TreeSupportData::default(),
            avg_node_per_layer: 0,
            nodes_angle: 0.,
            has_sharp_tails: false,
            has_cantilever: false,
            max_cantilever_dist: 0.,
            overhang_types: Vec::new(),
            raft_layers,
            highest_overhang_layer: 0,
            base_radius,
            diameter_angle_scale_factor,
            top_z_distance,
            is_strong,
            is_slim,
            with_infill,
        }
    }

    /// `m_object->alloc_tree_support_preview_cache()`: build [`TreeSupportData`]
    /// from the object's `support_object_xy_distance` and the global collision
    /// resolution.
    pub(super) fn alloc_tree_support_data(&mut self, object: &SupportObjectView<'_>) {
        self.ts_data = TreeSupportData::new(
            self.object_config,
            object.layers,
            self.object_config.support_object_xy_distance(),
            RADIUS_SAMPLE_RESOLUTION,
        );
    }

    // -----------------------------------------------------------------------
    // detect_overhangs
    // -----------------------------------------------------------------------

    /// `TreeSupport::detect_overhangs(bool check_support_necessity)`.
    ///
    /// Fills `Layer::{lslices_extrudable, loverhangs, sharp_tails,
    /// sharp_tails_height, cantilevers}` and [`TreeSupport::overhang_types`],
    /// and records `has_sharp_tails` / `has_cantilever` / `max_cantilever_dist`.
    /// With `check_support_necessity` it stops right after the parallel
    /// detection pass, which is all [`is_support_necessary`] needs.
    ///
    /// # Deviations
    ///
    /// * Upstream's bail-out `if (duration > 30 || overhangs.size() > 100)`
    ///   writes two shared `bool`s from inside a `tbb::parallel_for`. The timer
    ///   half is dropped — it makes the output depend on how fast the machine
    ///   is — and the `> 100` half is kept twice: as the per-layer `continue`
    ///   (deterministic and local to the layer that triggered it) and,
    ///   aggregated over every layer, as the gate on the two post-loop phases
    ///   (the sharp-tail height extension and the small-overhang removal).
    ///   Upstream only applies the flags to whichever layers the thread pool
    ///   happened to schedule after the flip, which is not reproducible.
    /// * Upstream clears and refills `m_vertical_enforcer_points` here
    ///   (`TreeSupport.cpp:972-973`) from the same ENFORCER projection that
    ///   produces `enforcers`. Both arrive pre-computed on the
    ///   [`SupportObjectView`] instead — `enforcers_layers` and
    ///   `vertical_enforcer_points` — because the view carries no
    ///   `ModelObject` to project from. The consumers run after this function
    ///   in both tree paths, so the ordering is unchanged.
    pub fn detect_overhangs(&mut self, object: &mut SupportObjectView<'_>, check_support_necessity: bool) {
        let tree_support_enable =
            self.object_config.enable_support() && self.object_config.support_type().is_tree();
        if !tree_support_enable && !check_support_necessity {
            // Tree support is disabled.
            return;
        }

        // Clear and create the tree support layers.
        self.support_layers.clear();
        self.ts_data = TreeSupportData::default();

        let config = self.object_config;
        let stype = self.support_type;
        let nozzle_diameter = nozzle_diameter_at(self.print_config, 0);
        let extrusion_width = config.line_width().get_abs_value(nozzle_diameter);
        let extrusion_width_scaled = scale_(extrusion_width);
        let max_bridge_length = scale_(config.max_bridge_length()) as f32;
        let support_critical_regions_only = config.support_critical_regions_only();
        let mut config_remove_small_overhangs = config.support_remove_small_overhang();
        let mut config_detect_sharp_tails = G_CONFIG_SUPPORT_SHARP_TAILS;
        let enforce_support_layers = config.enforce_support_layers();
        let length_thresh_well_supported = scale_(6.);
        const SHARP_TAIL_MAX_SUPPORT_HEIGHT: f32 = 16.;
        // `+1` makes the threshold inclusive.
        let mut thresh_angle = if config.support_threshold_angle() as f64 > EPSILON {
            config.support_threshold_angle() as f64 + 1.
        } else {
            30.
        };
        // Should be smaller than 90.
        thresh_angle = thresh_angle.min(89.);
        let threshold_rad = thresh_angle * PI / 180.;
        // Upstream FIXME, preserved: this is a fudge constant!
        let support_tree_tip_diameter = 0.8;
        let enforcer_overhang_offset = scale_(support_tree_tip_diameter) as f32;

        if !stype.is_tree() {
            return;
        }

        self.max_cantilever_dist = 0.;
        self.highest_overhang_layer = 0;

        // Calculate the extrudable expolygons of each layer.
        object.layers.par_iter_mut().for_each(|layer| {
            // Filter out areas whose diameter is smaller than the extrusion
            // width, but do not lose any details.
            let opened = offset2_ex(
                &layer.lslices,
                -extrusion_width_scaled as f32 / 2.,
                extrusion_width_scaled as f32,
                crate::clipper_utils::DEFAULT_JOIN_TYPE,
                crate::clipper_utils::DEFAULT_MITER_LIMIT,
            );
            layer.lslices_extrudable = intersection_ex(&layer.lslices, &opened, ApplySafetyOffset::No);
            layer.loverhangs.clear();
        });

        // `lslices_extrudable` and `height` are read for both the current and
        // the lower layer while the current layer is being written; snapshot
        // them so the parallel walk below can hold a `&mut Layer` at the same
        // time.
        let extrudable: Vec<ExPolygons> = object
            .layers
            .iter()
            .map(|l| l.lslices_extrudable.clone())
            .collect();
        let layer_heights: Vec<CoordF> = object.layers.iter().map(|l| l.height).collect();

        /// What one layer of the parallel detection pass produces on top of the
        /// per-layer mutations it performs.
        struct LayerDetection {
            overhangs: ExPolygons,
            has_sharp_tails: bool,
            has_cantilever: bool,
            max_cantilever_dist: f64,
            /// `overhangs_all_layers[layer_nr].size() > 100`.
            heavy: bool,
        }

        let detections: Vec<LayerDetection> = object
            .layers
            .par_iter_mut()
            .enumerate()
            .map(|(layer_nr, layer)| {
                let mut out = LayerDetection {
                    overhangs: ExPolygons::new(),
                    has_sharp_tails: false,
                    has_cantilever: false,
                    max_cantilever_dist: 0.,
                    heavy: false,
                };
                if !stype.is_auto() && layer_nr as i32 > enforce_support_layers {
                    return out;
                }

                if layer_nr == 0 {
                    for slice in &extrudable[0] {
                        let bbox_size = expolygon::get_extents(slice).size();
                        if !((bbox_size.x as f64) > length_thresh_well_supported
                            && (bbox_size.y as f64) > length_thresh_well_supported)
                            && G_CONFIG_SUPPORT_SHARP_TAILS
                        {
                            layer.sharp_tails.push(slice.clone());
                            layer.sharp_tails_height.push(layer.height as f32);
                        }
                    }
                    return out;
                }

                let lower_layer_offset = if (layer_nr as i32) < enforce_support_layers {
                    -0.15 * extrusion_width
                } else {
                    layer_heights[layer_nr - 1] / threshold_rad.tan()
                };
                let support_offset_scaled = scale_(lower_layer_offset) as f32;
                let curr_polys = &extrudable[layer_nr];
                let lower_polys = &extrudable[layer_nr - 1];

                // Normal overhang.
                let mut lower_layer_offseted = support_offset_ex(lower_polys, support_offset_scaled);
                out.overhangs = diff_ex(curr_polys, &lower_layer_offseted, ApplySafetyOffset::No);

                if out.overhangs.len() > 100 {
                    // Upstream additionally bails out on a 30 s wall clock; see
                    // the deviation note. Skip the cantilever and sharp-tail
                    // detection for this layer.
                    out.heavy = true;
                    return out;
                }

                if stype.is_auto() && config_detect_sharp_tails {
                    // BBS: detect sharp tails.
                    for expoly in curr_polys {
                        let mut is_sharp_tail = false;
                        // 1. Nothing below: this is a sharp tail region if it is
                        //    floating and non-ignorable.
                        if !overlaps(
                            &offset_ex(std::slice::from_ref(expoly), 0.1 * extrusion_width_scaled as f32),
                            lower_polys,
                        ) {
                            is_sharp_tail = !offset_ex(
                                std::slice::from_ref(expoly),
                                -0.1 * extrusion_width_scaled as f32,
                            )
                            .is_empty();
                        }
                        if is_sharp_tail {
                            layer.sharp_tails.push(expoly.clone());
                            layer.sharp_tails_height.push(0.);
                            out.has_sharp_tails = true;
                        }
                    }
                }

                // Check cantilever. `lower_layer_offset` may be very small, so
                // take the max and then add 0.1.
                lower_layer_offseted = support_offset_ex(
                    &lower_layer_offseted,
                    scale_((extrusion_width - lower_layer_offset).max(0.) + 0.1) as f32,
                );
                for poly in &out.overhangs {
                    let cluster_boundary_ex = intersection_ex(
                        std::slice::from_ref(poly),
                        &lower_layer_offseted,
                        ApplySafetyOffset::No,
                    );
                    let cluster_boundary = to_polygons_expolygons(&cluster_boundary_ex);
                    if cluster_boundary.is_empty() {
                        continue;
                    }
                    let mut dist_max = 0.;
                    for pt in &poly.contour.points {
                        let mut dist_pt = f64::MAX;
                        for ply in &cluster_boundary {
                            dist_pt = dist_pt.min(ply.distance_to(*pt));
                        }
                        dist_max = f64::max(dist_max, dist_pt);
                    }
                    if dist_max > scale_(3.) {
                        // A cantilever if the farthest point is more than 3 mm
                        // away from the base.
                        out.max_cantilever_dist = out.max_cantilever_dist.max(dist_max);
                        layer.cantilevers.push(poly.clone());
                        out.has_cantilever = true;
                    }
                }
                out
            })
            .collect();

        let mut overhangs_all_layers: Vec<ExPolygons> = Vec::with_capacity(detections.len());
        let mut any_heavy = false;
        for d in detections {
            self.has_sharp_tails |= d.has_sharp_tails;
            self.has_cantilever |= d.has_cantilever;
            self.max_cantilever_dist = self.max_cantilever_dist.max(d.max_cantilever_dist);
            any_heavy |= d.heavy;
            overhangs_all_layers.push(d.overhangs);
        }
        if any_heavy {
            config_detect_sharp_tails = false;
            config_remove_small_overhangs = false;
        }

        if check_support_necessity {
            return;
        }

        // Check if the sharp tails should be extended higher.
        if stype.is_auto() && config_detect_sharp_tails {
            for layer_nr in 0..object.layers.len() {
                if layer_nr == 0 {
                    continue;
                }
                let (lower_part, upper_part) = object.layers.split_at_mut(layer_nr);
                let lower_layer = &lower_part[layer_nr - 1];
                let layer = &mut upper_part[0];
                // BBS: detect sharp tail.
                let lower_layer_sharptails = &lower_layer.sharp_tails;
                let lower_layer_sharptails_height = &lower_layer.sharp_tails_height;
                let mut new_sharp_tails: Vec<(ExPolygon, f32)> = Vec::new();
                for expoly in &extrudable[layer_nr] {
                    let mut accum_height = layer.height as f32;
                    // Upstream's `bool is_sharp_tail = false; do { ... } while (0);`
                    // with `break`s; every exit assigns, so the initial `false`
                    // is dead and the block is expressed as a labelled block.
                    let is_sharp_tail = 'sharp_tail: {
                        // 2. Something below: check whether this is above a
                        //    sharp tail region.
                        //
                        // 2.1 If there is no sharp tail below, this is a common
                        //     region.
                        let supported_by_lower = intersection_ex(
                            std::slice::from_ref(expoly),
                            lower_layer_sharptails,
                            ApplySafetyOffset::No,
                        );
                        if supported_by_lower.is_empty() {
                            break 'sharp_tail false;
                        }
                        // 2.2 If there is a sharp tail below, check whether it
                        //     supports this region well enough. Upstream's `#if 0`
                        //     area test is not ported: it is disabled there
                        //     because judging by area is unreliable (a cube
                        //     rotated by 45 degrees fails it).
                        let bbox = get_extents_expolygons(&supported_by_lower);
                        if (bbox.size().x as f64) > length_thresh_well_supported
                            && (bbox.size().y as f64) > length_thresh_well_supported
                        {
                            break 'sharp_tail false;
                        }
                        // 2.3 Check whether the sharp tail exceeds the max height.
                        for (i, st) in lower_layer_sharptails.iter().enumerate() {
                            if st.overlaps(expoly) {
                                accum_height += lower_layer_sharptails_height[i];
                                break;
                            }
                        }
                        if accum_height > SHARP_TAIL_MAX_SUPPORT_HEIGHT {
                            break 'sharp_tail false;
                        }
                        // 2.4 If the area grows faster than the threshold it is
                        //     connected to another part, or it has a sharp slope
                        //     and will be auto-supported.
                        let new_overhang_expolys = diff_ex(
                            std::slice::from_ref(expoly),
                            lower_layer_sharptails,
                            ApplySafetyOffset::No,
                        );
                        let d = get_extents_expolygons(&new_overhang_expolys).size()
                            - get_extents_expolygons(lower_layer_sharptails).size();
                        if (d.x > scaled(5.) && d.y > scaled(5.))
                            || !offset_ex(&new_overhang_expolys, -5.0 * extrusion_width_scaled as f32)
                                .is_empty()
                        {
                            break 'sharp_tail false;
                        }
                        // 2.5 Mark the expolygon as a sharp tail.
                        true
                    };
                    if is_sharp_tail {
                        new_sharp_tails.push((expoly.clone(), accum_height));
                    }
                }
                for (expoly, h) in new_sharp_tails {
                    layer.sharp_tails.push(expoly);
                    layer.sharp_tails_height.push(h);
                }
            }
        }

        // Group the overhang clusters.
        let mut overhang_clusters: Vec<OverhangCluster> = Vec::new();
        for layer_nr in 0..object.layers.len() {
            for overhang_idx in 0..overhangs_all_layers[layer_nr].len() {
                let overhang = overhangs_all_layers[layer_nr][overhang_idx].clone();
                // `find_and_insert_cluster`.
                let mut found: Option<usize> = None;
                for (i, cluster) in overhang_clusters.iter_mut().enumerate() {
                    if cluster.push_back_if_intersects(
                        &overhang,
                        layer_nr,
                        overhang_idx,
                        extrusion_width_scaled,
                        &overhangs_all_layers,
                    ) {
                        found = Some(i);
                        break;
                    }
                }
                let cluster_idx = match found {
                    Some(i) => i,
                    None => {
                        overhang_clusters.push(OverhangCluster::new(&overhang, layer_nr, overhang_idx));
                        overhang_clusters.len() - 1
                    }
                };
                if overlaps(
                    std::slice::from_ref(&overhang),
                    &object.layers[layer_nr].cantilevers,
                ) {
                    overhang_clusters[cluster_idx].is_cantilever = true;
                }
            }
        }

        // `slice_support_enforcers()` / `slice_support_blockers()` arrive
        // through the view with `project_and_append_custom_facets` already
        // appended, which is `TreeSupport.cpp:970-974` minus the
        // `m_vertical_enforcer_points` refill — see the deviation note above.
        let enforcers = object.enforcers_layers.clone();
        let blockers = object.blockers_layers.clone();

        if stype.is_auto() && config_remove_small_overhangs {
            // Remove small overhangs.
            for cluster in overhang_clusters.iter_mut() {
                // 3. Check whether the small overhang is a sharp tail.
                cluster.is_sharp_tail = false;
                for layer_id in cluster.min_layer..=cluster.max_layer {
                    let layer = &object.layers[layer_id as usize];
                    if overlaps(&layer.sharp_tails, &cluster.merged_poly) {
                        cluster.is_sharp_tail = true;
                        break;
                    }
                }
                if !cluster.is_sharp_tail && !cluster.is_cantilever {
                    // 2. Check whether the overhang cluster is smaller than
                    //    3.0 * fw_scaled.
                    let erode1 = offset_ex(&cluster.merged_poly, -extrusion_width_scaled as f32);
                    let bbox_sz = get_extents_expolygons(&erode1).size();
                    if (bbox_sz.x as f64) < 2. * extrusion_width_scaled
                        || (bbox_sz.y as f64) < 2. * extrusion_width_scaled
                    {
                        cluster.is_small_overhang = true;
                    }
                }
            }
        }

        self.overhang_types = vec![Vec::new(); object.layers.len()];
        for cluster in &overhang_clusters {
            if cluster.is_small_overhang {
                continue;
            }
            // Collect the overhangs that are not small overhangs.
            for (&layer_nr, &overhang_idx) in &cluster.layer_overhangs {
                let p = overhangs_all_layers[layer_nr][overhang_idx].clone();
                object.layers[layer_nr].loverhangs.push(p);
            }
        }

        for layer_nr in 0..object.layers.len() {
            // Add support for every 1 mm of height for sharp tails.
            let mut sharp_tail_overhangs = ExPolygons::new();
            if layer_nr == 0 {
                sharp_tail_overhangs = object.layers[0].sharp_tails.clone();
            } else {
                let lower_layer_expanded = offset_ex(&extrudable[layer_nr - 1], scaled_resolution() as f32);
                let layer = &object.layers[layer_nr];
                for i in 0..layer.sharp_tails_height.len() {
                    let areas = crate::clipper_utils::diff_clipped_ex(
                        std::slice::from_ref(&layer.sharp_tails[i]),
                        &to_polygons_expolygons(&lower_layer_expanded),
                        ApplySafetyOffset::No,
                    );
                    let accum_height = layer.sharp_tails_height[i];
                    // Upstream quirk, preserved: the gate is
                    // `int(accum_height * 10) % 5 == 0`, i.e. the accumulated
                    // height must land on a multiple of 0.5 mm after truncating
                    // to one decimal, which is how "every 1 mm" is spelled.
                    if !areas.is_empty() && (accum_height * 10.) as i32 % 5 == 0 {
                        expolygons_append_owned(&mut sharp_tail_overhangs, areas);
                        self.has_sharp_tails = true;
                    }
                }
            }

            if layer_nr < blockers.len() {
                // Arthur: `union_` is a must, because after mirroring the
                // blocker polygons are in left-hand coordinates, i.e. clockwise,
                // which are not valid polygons and would be removed by
                // `offset_ex`. `union_` makes these polygons right.
                let blocker = offset_ex(
                    &union_(&blockers[layer_nr]),
                    scale_(RADIUS_SAMPLE_RESOLUTION) as f32,
                );
                let layer = &mut object.layers[layer_nr];
                layer.loverhangs = diff_ex(&layer.loverhangs, &blocker, ApplySafetyOffset::No);
                layer.cantilevers = diff_ex(&layer.cantilevers, &blocker, ApplySafetyOffset::No);
                sharp_tail_overhangs = diff_ex(&sharp_tail_overhangs, &blocker, ApplySafetyOffset::No);
            }

            if support_critical_regions_only && stype.is_auto() {
                // Remove the ordinary overhangs, keeping only the cantilevers
                // and the sharp tails (added below).
                let layer = &mut object.layers[layer_nr];
                layer.loverhangs.clear();
                let cantilevers = layer.cantilevers.clone();
                layer.loverhangs.extend(cantilevers);
            }

            if max_bridge_length > 0. && !object.layers[layer_nr].loverhangs.is_empty() && layer_nr > 0 {
                // Do not break the bridge, as the interface would be poor; see
                // OrcaSlicer issue #4318.
                let break_bridge = false;
                self.remove_bridges_from_contacts_on_layer(
                    object,
                    layer_nr,
                    extrusion_width_scaled as f32,
                    max_bridge_length,
                    break_bridge,
                );
            }

            let n_detected = object.layers[layer_nr].loverhangs.len();
            // Enforcers now follow the same logic as normal support; see
            // BambuStudio STUDIO-3692.
            if layer_nr < enforcers.len() && layer_nr > 0 {
                let enforced_overhangs = intersection_ex(
                    &diff_ex(
                        &extrudable[layer_nr],
                        &extrudable[layer_nr - 1],
                        ApplySafetyOffset::No,
                    ),
                    &enforcers[layer_nr],
                    ApplySafetyOffset::No,
                );
                if !enforced_overhangs.is_empty() {
                    // Upstream FIXME, preserved: this is a hack to make
                    // enforcers work on steep overhangs; see STUDIO-7538.
                    let enforced_overhangs = diff_ex(
                        &offset_ex(&enforced_overhangs, enforcer_overhang_offset),
                        &extrudable[layer_nr - 1],
                        ApplySafetyOffset::No,
                    );
                    expolygons_append_owned(&mut object.layers[layer_nr].loverhangs, enforced_overhangs);
                }
            }
            let n_enforced = object.layers[layer_nr].loverhangs.len();

            // Add the sharp tail overhangs.
            expolygons_append_owned(&mut object.layers[layer_nr].loverhangs, sharp_tail_overhangs);

            // Fill in `overhang_types`.
            let types = &mut self.overhang_types[layer_nr];
            types.clear();
            for i in 0..object.layers[layer_nr].loverhangs.len() {
                types.push(if i < n_detected {
                    OverhangType::Detected
                } else if i < n_enforced {
                    OverhangType::Enforced
                } else {
                    OverhangType::SharpTail
                });
            }

            if !object.layers[layer_nr].loverhangs.is_empty() {
                self.highest_overhang_layer = self.highest_overhang_layer.max(layer_nr);
            }
            if !object.layers[layer_nr].cantilevers.is_empty() {
                self.has_cantilever = true;
            }
        }
    }

    /// The `remove_bridges_from_contacts` call inside `detect_overhangs`,
    /// gathering the per-region inputs the free function needs.
    fn remove_bridges_from_contacts_on_layer(
        &self,
        object: &mut SupportObjectView<'_>,
        layer_nr: usize,
        extrusion_width_scaled: f32,
        max_bridge_length: f32,
        break_bridge: bool,
    ) {
        let thick_bridges = self.object_config.thick_bridges();
        let print_config = self.print_config;
        let object_config = self.object_config;
        let (lower_part, upper_part) = object.layers.split_at_mut(layer_nr);
        let lower_layer = &lower_part[layer_nr - 1];
        let layer = &mut upper_part[0];
        let ctx = layer.context(print_config, object_config);
        let mut regions: Vec<BbsBridgeRegion<'_>> = Vec::new();
        for layerm in layer.regions() {
            let Some(region) = object.regions.get(layerm.print_object_region_id()) else {
                continue;
            };
            let Ok(flow) =
                layerm.bridging_flow(region, &ctx, crate::flow::FlowRole::Perimeter, thick_bridges)
            else {
                continue;
            };
            let mut perimeter_polylines = Polylines::new();
            layerm.perimeters.collect_polylines(&mut perimeter_polylines);
            regions.push(BbsBridgeRegion {
                perimeter_polylines,
                perimeter_bridge_flow: flow,
                fill_surfaces: &layerm.fill_surfaces.surfaces,
                unsupported_bridge_edges: &layerm.unsupported_bridge_edges,
            });
        }
        // `loverhangs` is borrowed mutably while `regions` still borrows the
        // layer's regions immutably, so work on a copy and write it back.
        let mut overhangs = layer.loverhangs.clone();
        remove_bridges_from_contacts_bbs(
            &lower_layer.lslices,
            &lower_layer.lslices_bboxes,
            &regions,
            extrusion_width_scaled,
            &mut overhangs,
            max_bridge_length,
            break_bridge,
        );
        drop(regions);
        layer.loverhangs = overhangs;
    }

    // -----------------------------------------------------------------------
    // create_tree_support_layers
    // -----------------------------------------------------------------------

    /// `TreeSupport::create_tree_support_layers()`: the raft layers, plus the
    /// layers between the raft contacts and the bottom of the object. When
    /// support is disabled only the raft layers are created.
    pub fn create_tree_support_layers(&mut self) {
        let mut layer_id = 0usize;
        if self.raft_layers > 0 {
            let sp = &self.slicing_params;
            let mut raft_print_z = 0f64;
            let mut raft_slice_z;
            {
                // Do not add the raft contact layer; the 1st layer should use
                // `first_print_layer_height`.
                let height = sp.first_print_layer_height;
                raft_print_z += height;
                raft_slice_z = raft_print_z - height / 2.;
                self.support_layers
                    .push(SupportLayer::new(layer_id, 0, height, raft_print_z, raft_slice_z));
                layer_id += 1;
            }
            // Insert the base layers.
            for _ in 1..sp.base_raft_layers {
                let height = sp.base_raft_layer_height;
                raft_print_z += height;
                raft_slice_z = raft_print_z - height / 2.;
                self.support_layers
                    .push(SupportLayer::new(layer_id, 0, height, raft_print_z, raft_slice_z));
                layer_id += 1;
            }
            // Insert the interface layers.
            for _ in 0..sp.interface_raft_layers {
                let height = sp.interface_raft_layer_height;
                raft_print_z += height;
                raft_slice_z = raft_print_z - height / 2.;
                self.support_layers
                    .push(SupportLayer::new(layer_id, 0, height, raft_print_z, raft_slice_z));
                layer_id += 1;
            }
            // Layers between the raft contacts and the bottom of the object.
            let dist_to_go = sp.object_print_z_min - raft_print_z;
            let nsteps = (dist_to_go / sp.max_suport_layer_height).ceil() as i32;
            let height = dist_to_go / nsteps as f64;
            for _ in 0..nsteps {
                raft_print_z += height;
                raft_slice_z = raft_print_z - height / 2.;
                self.support_layers
                    .push(SupportLayer::new(layer_id, 0, height, raft_print_z, raft_slice_z));
                layer_id += 1;
            }
            self.raft_layers = layer_id;
        }
        for l in self.support_layers.iter_mut() {
            l.support_type = SupportInnerType::Tree;
        }
    }
}

// ---------------------------------------------------------------------------
// Branch radii
// ---------------------------------------------------------------------------

/// The three values `TreeSupport::calc_radius` reads off the generator, pulled
/// out so that the radius can be computed while `TreeSupport::nodes` is
/// mutably borrowed.
#[derive(Debug, Clone, Copy)]
struct RadiusCalc {
    base_radius: CoordF,
    diameter_angle_scale_factor: f64,
    /// `m_object_config->support_interface_top_layers.value > 0`.
    has_top_interface: bool,
    is_slim: bool,
}

impl RadiusCalc {
    /// `TreeSupport::calc_branch_radius(base_radius, mm_to_top, diameter_angle_scale_factor, use_min_distance)`.
    ///
    /// `use_min_distance` is defaulted to `true` upstream and never read.
    fn calc_branch_radius_mm(&self, base_radius: CoordF, mm_to_top: CoordF) -> CoordF {
        // This is a 45 degree tip.
        let tip_height = base_radius;
        let mut radius = if mm_to_top > tip_height {
            base_radius + (mm_to_top - tip_height) * self.diameter_angle_scale_factor
        } else {
            mm_to_top
        };
        radius = radius.clamp(MIN_BRANCH_RADIUS, MAX_BRANCH_RADIUS);
        // If there are interface layers the radius should be larger.
        if self.has_top_interface {
            radius = radius.max(base_radius);
        }
        radius
    }

    /// `TreeSupport::calc_branch_radius(base_radius, layers_to_top, tip_layers, diameter_angle_scale_factor)`.
    ///
    /// Dead upstream: nothing calls the layer-counting overload since the
    /// generator moved to millimetre distances (`tip_layers` is computed in
    /// `drop_nodes` and never used either). Ported for completeness.
    #[allow(dead_code)]
    fn calc_branch_radius_layers(
        &self,
        base_radius: CoordF,
        layers_to_top: usize,
        tip_layers: usize,
    ) -> CoordF {
        let radius = if !self.is_slim {
            if layers_to_top + 1 > tip_layers {
                base_radius + base_radius * (layers_to_top + 1) as f64 * self.diameter_angle_scale_factor
            } else {
                base_radius * (layers_to_top + 1) as f64 / tip_layers as f64
            }
        } else if layers_to_top + 1 > tip_layers * 2 {
            base_radius + base_radius * (layers_to_top + 1) as f64 * self.diameter_angle_scale_factor
        } else {
            base_radius * (layers_to_top + 1) as f64 / (tip_layers * 2) as f64
        };
        radius.clamp(MIN_BRANCH_RADIUS, MAX_BRANCH_RADIUS)
    }

    /// `TreeSupport::calc_radius(mm_to_top)`.
    #[inline]
    fn calc_radius(&self, mm_to_top: CoordF) -> CoordF {
        self.calc_branch_radius_mm(self.base_radius, mm_to_top)
    }
}

/// `TreeSupport::get_radius(node)`: `SupportNode::radius` is `mutable` upstream
/// and filled in on first use.
fn get_radius(nodes: &mut SupportNodeStorage, id: SupportNodeId, rc: &RadiusCalc) -> CoordF {
    if nodes[id].radius == 0. {
        let d = nodes[id].dist_mm_to_top;
        nodes[id].radius = rc.calc_radius(d);
    }
    nodes[id].radius
}

/// The `get_max_move_dist` lambda of `TreeSupport::drop_nodes`.
///
/// Upstream quirk, preserved: the lambda captures `config` and `wall_count` and
/// uses neither, and `max_move_dist` is cached on the (`mutable`) node, so the
/// very first call for a node decides its move budget for good.
fn get_max_move_dist(
    nodes: &mut SupportNodeStorage,
    id: SupportNodeId,
    rc: &RadiusCalc,
    tan_angle: f64,
    support_extrusion_width: CoordF,
    power: i32,
) -> CoordF {
    if nodes[id].max_move_dist == 0. {
        nodes[id].radius = get_radius(nodes, id, rc);
        let h = nodes[id].height;
        nodes[id].max_move_dist = (tan_angle * h).min(support_extrusion_width);
    }
    let move_dist = nodes[id].max_move_dist;
    if power == 2 {
        sq(move_dist)
    } else {
        move_dist
    }
}

/// A total order on `f64` so that upstream's `std::map<coordf_t, ...>` and
/// `std::set<coordf_t>` can become `BTreeMap` / `BTreeSet`. Every value that
/// reaches these maps is a finite, non-negative Z or radius, so `total_cmp`
/// orders them exactly like `operator<` does.
#[derive(Debug, Clone, Copy, PartialEq)]
struct OrdF64(f64);

impl Eq for OrdF64 {}
impl PartialOrd for OrdF64 {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}
impl Ord for OrdF64 {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.0.total_cmp(&other.0)
    }
}

impl TreeSupport<'_> {
    fn radius_calc(&self) -> RadiusCalc {
        RadiusCalc {
            base_radius: self.base_radius,
            diameter_angle_scale_factor: self.diameter_angle_scale_factor,
            has_top_interface: self.object_config.support_interface_top_layers() > 0,
            is_slim: self.is_slim,
        }
    }

    /// `TreeSupport::get_avoidance(radius, obj_layer_nr)`. The `USE_SUPPORT_3D`
    /// arm is not ported (the switch is `0` upstream).
    fn get_avoidance(&mut self, radius: CoordF, obj_layer_nr: usize) -> ExPolygons {
        self.ts_data.get_avoidance(radius, obj_layer_nr).clone()
    }

    /// `TreeSupport::get_collision(radius, layer_nr)`.
    fn get_collision(&mut self, radius: CoordF, layer_nr: usize) -> ExPolygons {
        self.ts_data.get_collision(radius, layer_nr).clone()
    }

    // -----------------------------------------------------------------------
    // generate_contact_points
    // -----------------------------------------------------------------------

    /// `TreeSupport::generate_contact_points()`: seed one virtual node per
    /// sampled overhang point.
    ///
    /// # Deviations
    ///
    /// * Upstream runs the per-layer sampling in a `tbb::parallel_for` and
    ///   allocates the nodes from inside it under `TreeSupportData`'s spin
    ///   mutex, so the ids and the order inside `contact_nodes[layer]` depend on
    ///   the thread schedule. Here the sampling — which is pure geometry — runs
    ///   in parallel and the nodes are then allocated sequentially in layer
    ///   order, which is deterministic and equals upstream's single-worker
    ///   result.
    /// * `relevant_forbidden` is computed and never used upstream; it is not
    ///   ported.
    /// * Upstream's `insert_point` returns the node it allocated so that the
    ///   vertical-enforcer loop can write `skin_direction` on it; the sampling
    ///   pass here has no nodes yet, so the direction rides along on the
    ///   `PendingContact` and is applied when the node is created.
    pub fn generate_contact_points(
        &mut self,
        object: &SupportObjectView<'_>,
        object_bounding_box: &BoundingBox,
    ) {
        let config = self.object_config;
        let point_spread = scale_(config.tree_support_branch_distance());
        let max_bridge_length = scale_(config.max_bridge_length());
        let radius_scaled = scale_(self.base_radius) as CoordT;
        let roof_enabled = config.support_interface_top_layers() > 0;
        let force_tip_to_roof = roof_enabled && self.support_params.soluble_interface;
        // `SQ(scaled<double>(1.))`: 1 mm², the minimum roof area.
        let minimum_roof_area = sq(scale_(1.));

        // First generate grid points to cover the entire area of the print.
        let bounding_box = *object_bounding_box;
        let bounding_box_size = bounding_box.max - bounding_box.min;
        let rotate_angle = 22.0 / 180.0 * PI;
        let center = bounding_box_middle(&bounding_box);
        let sin_angle = rotate_angle.sin();
        let cos_angle = rotate_angle.cos();
        let rotated_dims = Point::new(
            (bounding_box_size.x as f64 * cos_angle + bounding_box_size.y as f64 * sin_angle) as CoordT,
            (bounding_box_size.x as f64 * sin_angle + bounding_box_size.y as f64 * cos_angle) as CoordT,
        ) / 2;

        let mut grid_points: Points = Points::new();
        let sample_step = point_spread.max(max_bridge_length / 2.);
        // Upstream's loop variables are `coord_t` and `x += sample_step` is an
        // integer assignment from a double sum, so each step truncates.
        // A non-positive step would never terminate; upstream cannot reach it
        // because `tree_support_branch_distance` has a positive minimum.
        if sample_step >= 1. {
            let mut x = -rotated_dims.x;
            while x < rotated_dims.x {
                let mut y = -rotated_dims.y;
                while y < rotated_dims.y {
                    let mut pt = Point::new(x, y);
                    pt.rotate_cs(cos_angle, sin_angle);
                    pt += center;
                    if bounding_box.contains(pt) {
                        grid_points.push(pt);
                    }
                    y = (y as f64 + sample_step) as CoordT;
                }
                x = (x as f64 + sample_step) as CoordT;
            }
        }

        let layer_height = config.layer_height();
        let z_distance_top = self.top_z_distance as f64;
        // Support must always be 1 layer below the overhang.
        let z_distance_top_layers =
            round_up_divide(scale_(z_distance_top) as CoordT, scale_(layer_height) as CoordT) as i64 + 1;
        let gap_layers = if z_distance_top == 0. { 0 } else { 1 };

        let mut support_roof_layers = config.support_interface_top_layers();
        if support_roof_layers > 0 {
            // BBS: add a normal support layer below the interface (if we have
            // an interface).
            support_roof_layers += 1;
        }

        // Fix a bug when generating support for very thin objects.
        if (object.layers.len() as i64) <= z_distance_top_layers + 1 {
            return;
        }

        self.contact_nodes.clear();
        self.contact_nodes.resize(object.layers.len(), Vec::new());

        // Add vertical enforcer points (`TreeSupport.cpp:3208-3221`). A painted
        // vertical facet projects into neither slab set, so this table is the
        // only way it reaches the generator. `pt.x` / `pt.y` are already scaled
        // (see `SupportObjectView::vertical_enforcer_points`), so `to_2d(pt)
        // .cast<coord_t>()` is a plain truncating cast, while the normal goes
        // through `scaled<coord_t>(Vec2f)` — one float division by
        // `SCALING_FACTOR`, then a truncating cast.
        let zs = zs_from_layers(object.layers);
        let mut vertical_enforcer_points_by_layers: Vec<Vec<(Point, Point)>> =
            vec![Vec::new(); object.layer_count()];
        for &(pt, normal) in &object.vertical_enforcer_points {
            // `std::lower_bound(zs.begin(), zs.end(), pt.z())`.
            let layer_nr = zs.partition_point(|&z| z < pt.z);
            // `layer_nr > 0` is dead here, upstream too: the sampling loop below
            // runs `1..layers.len()` and never reads bucket 0, so a point that
            // lands there is dropped either way. Kept because it is upstream's
            // condition, and because the same guard *is* load-bearing in
            // [`detect_overhangs_for_organic`], which indexes `out` directly.
            // A mutation that removes it is therefore inert; the one in
            // `detect_overhangs_for_organic` is caught by
            // `support::tests::a_vertical_enforcer_point_outside_the_layer_stack_adds_no_organic_circle`.
            if layer_nr != zs.len() && layer_nr > 0 && layer_nr < self.contact_nodes.len() {
                vertical_enforcer_points_by_layers[layer_nr].push((
                    Point::new(pt.x as CoordT, pt.y as CoordT),
                    Point::new(scaled_f32(normal.x), scaled_f32(normal.y)),
                ));
            }
        }

        /// One accepted sample of `insert_point`.
        struct PendingContact {
            pt: Point,
            overhang: ExPolygon,
            radius: CoordF,
            add_interface: bool,
            is_sharp_tail: bool,
            is_corner: bool,
            /// The `ePolygon` node of the hybrid style, which upstream also
            /// pushes into `curr_nodes` a second time.
            polygon_node: bool,
            /// `node->skin_direction = pt_and_normal.second` for a
            /// vertical-enforcer contact (`TreeSupport.cpp:3340-3341`); `None`
            /// for every other sample, which leaves `create_node`'s `(0, 0)`.
            skin_direction: Option<Point>,
        }

        let support_style = self.support_params.support_style;
        let thresh_big_overhang = self.support_params.thresh_big_overhang;
        let outlines_below = &self.ts_data.layer_outlines_below;
        let overhang_types = &self.overhang_types;
        let base_radius = self.base_radius;

        let per_layer: Vec<Vec<PendingContact>> = (1..object.layers.len())
            .into_par_iter()
            .map(|layer_nr| {
                let layer = &object.layers[layer_nr];
                let mut out: Vec<PendingContact> = Vec::new();
                let mut already_inserted: std::collections::HashSet<Point> = std::collections::HashSet::new();

                // `insert_point`: the hash grid dedupe, without the allocation.
                let mut insert_point = |out: &mut Vec<PendingContact>,
                                        pt: Point,
                                        overhang: &ExPolygon,
                                        radius: CoordF,
                                        force_add: bool,
                                        add_interface: bool,
                                        is_sharp_tail: bool,
                                        polygon_node: bool|
                 -> bool {
                    let hash_pos = pt / (radius_scaled + 1);
                    if force_add || !already_inserted.contains(&hash_pos) {
                        already_inserted.insert(hash_pos);
                        out.push(PendingContact {
                            pt,
                            overhang: overhang.clone(),
                            radius,
                            add_interface,
                            is_sharp_tail,
                            is_corner: false,
                            polygon_node,
                            skin_direction: None,
                        });
                        true
                    } else {
                        false
                    }
                };

                for (overhang_idx, overhang_part) in layer.loverhangs.iter().enumerate() {
                    let overhang_type = overhang_types
                        .get(layer_nr)
                        .and_then(|v| v.get(overhang_idx).copied())
                        .unwrap_or_default();
                    let is_sharp_tail = overhang_type == OverhangType::SharpTail;
                    let mut overhangs_regular: ExPolygons;
                    if support_style == SupportMaterialStyle::TreeHybrid
                        && overhang_part.area() > thresh_big_overhang
                        && !is_sharp_tail
                    {
                        overhangs_regular = offset_ex(
                            &intersection_ex(
                                std::slice::from_ref(overhang_part),
                                &outlines_below[layer_nr - 1],
                                ApplySafetyOffset::No,
                            ),
                            radius_scaled as f32,
                        );
                        let overhangs_normal = diff_ex(
                            std::slice::from_ref(overhang_part),
                            &overhangs_regular,
                            ApplySafetyOffset::No,
                        );
                        if expolygon::area_expolygons(&overhangs_normal) > thresh_big_overhang {
                            // If the outside area is still big we need normal
                            // nodes.
                            for overhang in &overhangs_normal {
                                let overhang_bounds = expolygon::get_extents(overhang);
                                let radius = unscale_(overhang_bounds.radius());
                                let candidate = overhang_bounds.center();
                                insert_point(
                                    &mut out,
                                    candidate,
                                    overhang,
                                    radius,
                                    true,
                                    true,
                                    is_sharp_tail,
                                    true,
                                );
                            }
                        } else {
                            // Otherwise all nodes should be circle nodes.
                            overhangs_regular = vec![overhang_part.clone()];
                        }
                    } else {
                        overhangs_regular = vec![overhang_part.clone()];
                    }

                    for overhang in &overhangs_regular {
                        let add_interface = (force_tip_to_roof
                            || expolygon::area(overhang) > minimum_roof_area)
                            && !is_sharp_tail;
                        let overhang_bounds = expolygon::get_extents(overhang);
                        let radius = unscale_(overhang_bounds.radius()).clamp(MIN_BRANCH_RADIUS, base_radius);
                        // Add supports at corners for both auto and manual
                        // overhangs; see OrcaSlicer issue #2008.
                        let points = &overhang.contour.points;
                        let n_size = points.len();
                        for i in 0..n_size {
                            let pt = points[i];
                            let v1 = (pt - points[(i + n_size - 1) % n_size]).to_vec2d().normalized();
                            let v2 = (pt - points[(i + 1) % n_size]).to_vec2d().normalized();
                            if v1.dot(v2) > -0.7 {
                                // Angle smaller than 135 degrees.
                                let added = insert_point(
                                    &mut out,
                                    pt,
                                    overhang,
                                    radius,
                                    false,
                                    add_interface,
                                    is_sharp_tail,
                                    false,
                                );
                                if added {
                                    out.last_mut().expect("just pushed").is_corner = true;
                                }
                            }
                        }

                        // Add supports along the contours.
                        let edge_cache = EdgeCache::new(overhang);
                        for i in 0..edge_cache.hole_count() + 1 {
                            let circ = if i == 0 {
                                edge_cache.circumference()
                            } else {
                                edge_cache.hole_circumference(i - 1)
                            };
                            if circ <= 0. {
                                continue;
                            }
                            let step = point_spread / circ;
                            let mut distance = 0f64;
                            while distance < 1. {
                                let pt = if i == 0 {
                                    edge_cache.coords(distance)
                                } else {
                                    edge_cache.hole_coords(i - 1, distance)
                                };
                                insert_point(
                                    &mut out,
                                    pt,
                                    overhang,
                                    radius,
                                    false,
                                    add_interface,
                                    is_sharp_tail,
                                    false,
                                );
                                distance += step;
                                if step <= 0. {
                                    break;
                                }
                            }
                        }

                        // Do not add inner supports for sharp tails.
                        if is_sharp_tail {
                            continue;
                        }

                        // Add inner supports. Upstream calls
                        // `overhang_bounds.inflated(-radius_scaled)` here and
                        // throws the result away — `inflated` is const — so the
                        // bounds used below are the un-shrunk ones. Preserved.
                        let overhang_inner = offset_ex(std::slice::from_ref(overhang), -radius_scaled as f32);
                        for &candidate in &grid_points {
                            if overhang_bounds.contains(candidate) {
                                // BBS: `move_inside_expoly` must not be used if
                                // the candidate is already inside, as it moves
                                // the point onto the boundary and the inside is
                                // then not well supported.
                                if is_inside_expolys(&overhang_inner, candidate) {
                                    insert_point(
                                        &mut out,
                                        candidate,
                                        overhang,
                                        radius,
                                        false,
                                        add_interface,
                                        is_sharp_tail,
                                        false,
                                    );
                                }
                            }
                        }
                    }
                }

                // `TreeSupport.cpp:3336-3342`. Upstream calls
                // `insert_point(pt, ExPolygon(), false)`: the third parameter is
                // `double radius`, so the `false` is a radius of **0**, and
                // `force_add` / `add_interface` take their defaults `false` /
                // `true`. It also sets the captured `is_sharp_tail = true`
                // before each one — "fake it as sharp tail point so the contact
                // distance will be 0" — which is why these nodes get
                // `is_sharp_tail` even though no sharp tail was detected.
                for &(ve_pt, ve_normal) in &vertical_enforcer_points_by_layers[layer_nr] {
                    let added =
                        insert_point(&mut out, ve_pt, &ExPolygon::new(), 0., false, true, true, false);
                    if added {
                        out.last_mut().expect("just pushed").skin_direction = Some(ve_normal);
                    }
                }
                out
            })
            .collect();

        // Allocate the nodes in layer order.
        let mut nonempty_layers = 0usize;
        let mut all_nodes: Vec<Point> = Vec::new();
        let mut all_nodes_z: Vec<f64> = Vec::new();
        for (idx, pending) in per_layer.into_iter().enumerate() {
            let layer_nr = idx + 1;
            let bottom_z = object.layers[layer_nr].bottom_z();
            let curr_layer = layer_nr - 1;
            for p in pending {
                let roof_layers = if p.add_interface { support_roof_layers } else { 0 };
                // A new node acting as the invisible gap between the support
                // and the object: `distance_to_top = -gap_layers` marks it
                // virtual, `print_z` is the object layer's bottom_z so that it
                // touches the bottom, `height` is exactly the gap distance and
                // `dist_mm_to_top = 0` because it touches the bottom.
                let id = self.nodes.create_node(
                    p.pt,
                    -gap_layers,
                    curr_layer as i32,
                    roof_layers + 1,
                    true,
                    None,
                    bottom_z,
                    z_distance_top,
                    0.,
                    p.radius,
                );
                self.nodes[id].overhang = p.overhang;
                self.nodes[id].is_sharp_tail = p.is_sharp_tail;
                self.nodes[id].is_corner = p.is_corner;
                if let Some(d) = p.skin_direction {
                    self.nodes[id].skin_direction = d;
                }
                if p.polygon_node {
                    self.nodes[id].node_type = TreeNodeType::Polygon;
                }
                self.contact_nodes[curr_layer].push(id);
                if p.polygon_node {
                    // Upstream quirk, preserved: the `ePolygon` node is pushed
                    // into `curr_nodes` a second time, once by `insert_point`
                    // and once by the caller, so it appears twice in the layer.
                    self.contact_nodes[curr_layer].push(id);
                }
                all_nodes.push(p.pt);
                all_nodes_z.push(bottom_z);
            }
            if !self.contact_nodes[curr_layer].is_empty() {
                nonempty_layers += 1;
            }
        }

        let n_nodes = all_nodes.len();
        self.avg_node_per_layer = 0;
        self.nodes_angle = 0.;
        if n_nodes > 0 {
            self.avg_node_per_layer = (n_nodes / nonempty_layers.max(1)) as i32;
            // Get the orientation of the nodes by line fitting:
            // y = kx + b with k = tan(nodes_angle)
            //   = (n*sum(xy) - sum(x)*sum(y)) / (n*sum(x^2) - sum(x)^2)
            let mut mx = 0f32;
            let mut my = 0f32;
            let mut mxy = 0f32;
            let mut mx2 = 0f32;
            for pt in &all_nodes {
                let x = unscale_(pt.x as f64) as f32;
                let y = unscale_(pt.y as f64) as f32;
                mx += x;
                my += y;
                mxy += x * y;
                mx2 += x * x;
            }
            let n = n_nodes as f32;
            self.nodes_angle = (n * mxy - mx * my).atan2(n * mx2 - mx * mx);
        }
    }
}

impl TreeSupport<'_> {
    /// `PrintObject::add_tree_support_layer(id, height, print_z, slice_z)`.
    fn add_tree_support_layer(
        &mut self,
        id: usize,
        height: CoordF,
        print_z: CoordF,
        slice_z: CoordF,
    ) -> usize {
        let mut l = SupportLayer::new(id, 0, height, print_z, slice_z);
        l.support_type = SupportInnerType::Tree;
        self.support_layers.push(l);
        self.support_layers.len() - 1
    }

    // -----------------------------------------------------------------------
    // plan_layer_heights
    // -----------------------------------------------------------------------

    /// `TreeSupport::plan_layer_heights()`: BBS "MusangKing" — pre-plan the
    /// support layer heights, create the support layers for them, and
    /// re-distribute the contact nodes onto the new ladder.
    ///
    /// Upstream quirk, preserved: `add_tree_support_layer` is called as
    /// `add_tree_support_layer(nr, print_z, height, print_z)` — the `height` and
    /// `print_z` arguments are swapped with respect to the declaration
    /// `(id, height, print_z, slice_z)`. It is harmless because `draw_circles`
    /// assigns both fields again from `layer_heights` for every layer it
    /// visits, and it visits exactly the layers this function created. Pinned
    /// by `support::tests::plan_layer_heights_passes_print_z_as_height`, which
    /// asserts that no surviving support layer kept a `print_z` as its height.
    pub fn plan_layer_heights(&mut self, object: &SupportObjectView<'_>) -> Vec<LayerHeightData> {
        let mut layer_heights: Vec<LayerHeightData> = Vec::new();
        // `std::map<coordf_t, coordf_t> z_heights`: print_z -> height.
        let mut z_heights: BTreeMap<OrdF64, CoordF> = BTreeMap::new();
        if !self.support_params.independent_layer_height {
            layer_heights.resize(object.layers.len(), LayerHeightData::default());
            for (layer_nr, l) in object.layers.iter().enumerate() {
                z_heights.insert(OrdF64(l.print_z), l.height);
                layer_heights[layer_nr] = LayerHeightData::new(l.print_z, l.height, layer_nr);
            }
        } else {
            let max_layer_height = self.slicing_params.max_suport_layer_height;
            let min_layer_height = self.slicing_params.min_layer_height;
            // `std::map<coordf_t, coordf_t> bounds`: print_z -> height.
            let mut bounds: BTreeMap<OrdF64, CoordF> = BTreeMap::new();
            // Keep the first layer still.
            bounds.insert(OrdF64(object.layers[0].print_z), object.layers[0].height);
            let obj_layer_zs: Vec<f32> = object.layers.iter().map(|l| l.print_z as f32).collect();
            z_heights.insert(OrdF64(object.layers[0].print_z), object.layers[0].height);
            // Collect the top contact layers.
            for layer_nr in 1..self.contact_nodes.len() {
                if let Some(&first) = self.contact_nodes[layer_nr].first() {
                    let print_z = self.nodes[first].print_z;
                    let height = self.nodes[first].height;
                    // The insertion fails if the key is already there, so there
                    // is no need to check.
                    bounds.entry(OrdF64(print_z)).or_insert(height);
                    // The bottom_z of the layer.
                    bounds.entry(OrdF64(print_z - height)).or_insert(0.);
                }
            }

            let keys: Vec<(OrdF64, CoordF)> = bounds.iter().map(|(k, v)| (*k, *v)).collect();
            let mut i1 = 0usize;
            for i2 in 1..keys.len() {
                let z2 = keys[i2].0 .0;
                let z1 = keys[i1].0 .0;
                let dist = z2 - z1;
                if dist < min_layer_height - EPSILON {
                    continue;
                }
                // Insert the intermediate layers.
                let n_layers_extra = (dist / max_layer_height).ceil() as usize;
                if n_layers_extra == 0 {
                    i1 = i2;
                    continue;
                }
                let step = dist / n_layers_extra as f64;
                let mut print_z = z1 + step;
                for _ in 0..n_layers_extra {
                    z_heights.insert(OrdF64(print_z), step);
                    print_z += step;
                }
                i1 = i2;
            }

            // Map `z_heights` to `layer_heights`.
            let mut obj_layer_nr = 0usize;
            layer_heights.resize(z_heights.len(), LayerHeightData::default());
            for (i, (print_z, height)) in z_heights.iter().enumerate() {
                let print_z = print_z.0;
                let height = *height;
                while obj_layer_nr < obj_layer_zs.len()
                    && (obj_layer_zs[obj_layer_nr] as f64) < print_z - height / 2.
                {
                    obj_layer_nr += 1;
                }
                layer_heights[i] = LayerHeightData::new(print_z, height, obj_layer_nr);
            }
        }

        // Add the support layers according to `layer_heights`.
        let mut support_layer_nr = self.raft_layers;
        for lh in layer_heights.clone() {
            // The swapped `height` / `print_z` arguments are upstream's; see the
            // doc comment.
            let idx = self.add_tree_support_layer(support_layer_nr, lh.print_z, lh.height, lh.print_z);
            if self.support_layers[idx].layer.id() > self.raft_layers && idx > 0 {
                self.support_layers[idx - 1].layer.upper_layer = Some(idx);
                self.support_layers[idx].layer.lower_layer = Some(idx - 1);
            }
            support_layer_nr += 1;
        }

        // Re-distribute the contact nodes onto the support layers.
        let mut contact_nodes2: Vec<Vec<SupportNodeId>> = vec![Vec::new(); support_layer_nr];
        for layer_nr in 0..self.contact_nodes.len() {
            if self.contact_nodes[layer_nr].is_empty() {
                continue;
            }
            let node1_print_z = self.nodes[self.contact_nodes[layer_nr][0]].print_z;
            // `std::min_element` with a strict `<` comparator: the first
            // minimum wins.
            let mut layer_nr2 = 0usize;
            let mut best = f64::MAX;
            for (i, lh) in layer_heights.iter().enumerate() {
                let d = (lh.print_z - node1_print_z).abs();
                if d < best {
                    best = d;
                    layer_nr2 = i;
                }
            }
            if layer_nr2 < contact_nodes2.len() {
                let moved = std::mem::take(&mut self.contact_nodes[layer_nr]);
                contact_nodes2[layer_nr2].extend(moved);
            }
        }
        self.contact_nodes = contact_nodes2;

        // Adjust the contact nodes' `distance_to_top` and
        // `support_roof_layers_below` to the new ladder. With a very large top Z
        // distance one gap layer is not enough, so it is split into several.
        for layer_nr in 0..self.contact_nodes.len() {
            if self.contact_nodes[layer_nr].is_empty() || layer_nr >= layer_heights.len() {
                continue;
            }
            let node1 = self.contact_nodes[layer_nr][0];
            let new_height = layer_heights[layer_nr].height;
            let node1_height = self.nodes[node1].height;
            if (node1_height - new_height).abs() < EPSILON {
                continue;
            }
            if (self.top_z_distance as f64) < EPSILON && node1_height < EPSILON {
                // `top_z_distance == 0`: this is a soluble interface.
                continue;
            }
            let mut accum_height = 0f64;
            let mut num_layers = 0i32;
            for i in (0..=layer_nr).rev() {
                if layer_heights[i].height > EPSILON {
                    accum_height += layer_heights[i].height;
                    num_layers += 1;
                    if accum_height > node1_height - EPSILON {
                        break;
                    }
                }
            }
            for i in 0..self.contact_nodes[layer_nr].len() {
                let id = self.contact_nodes[layer_nr][i];
                self.nodes[id].height = new_height;
                self.nodes[id].distance_to_top = -num_layers;
                self.nodes[id].support_roof_layers_below += num_layers - 1;
            }
        }

        layer_heights
    }

    // -----------------------------------------------------------------------
    // drop_nodes
    // -----------------------------------------------------------------------

    /// `TreeSupport::drop_nodes()`: propagate every node one layer down, merging
    /// close neighbours and steering the branches away from the model.
    ///
    /// # Deviations
    ///
    /// * The two per-group passes run sequentially, in node insertion order,
    ///   instead of under `tbb::parallel_for_each` with a global mutex; see the
    ///   module doc.
    /// * The avoidance pre-computation keeps upstream's shape — every radius
    ///   that any node can reach on any layer — but computes the *collisions* in
    ///   parallel and then the avoidances sequentially, because an avoidance at
    ///   layer `n` is defined in terms of the one at `n - 1` and parallelising
    ///   it only duplicates work.
    /// * `nodes_this_part[neighbour]` is `std::unordered_map::operator[]`
    ///   upstream, which inserts a null `SupportNode*` for a neighbour that is
    ///   not in the group and then dereferences it. Every neighbour comes from
    ///   the group's own MST, so it is always present; a lookup miss is skipped
    ///   here rather than being undefined.
    pub fn drop_nodes(&mut self, layer_heights: &[LayerHeightData]) {
        let config = self.object_config;
        let support_extrusion_width = self.support_params.support_extrusion_width;
        let layer_height = config.layer_height();
        let angle = config.tree_support_branch_angle() * PI / 180.;
        let wall_count = 1.max(config.tree_support_wall_count());
        // When the nodes are thick they can move further; this is the max angle.
        let tan_angle = angle.tan();
        let max_move_distance = if angle < PI / 2. {
            (tan_angle * layer_height) * wall_count as f64
        } else {
            f64::MAX
        };
        let max_move_distance2 = max_move_distance * max_move_distance;
        let support_on_buildplate_only = config.support_on_build_plate_only();
        self.nodes.diameter_angle_scale_factor = self.diameter_angle_scale_factor;
        // Do not move contact points under 5 mm.
        let do_not_move_under_mm: f64 = if self.is_slim { 0. } else { 5. };
        let rc = self.radius_calc();
        let is_strong = self.is_strong;

        if layer_heights.is_empty() {
            return;
        }

        // Take the three big pieces of state out of `self` so that the node
        // arena, the contact node lists and the volume caches can be borrowed
        // independently of each other.
        let mut ts_data = std::mem::take(&mut self.ts_data);
        let mut nodes = std::mem::take(&mut self.nodes);
        let mut contact_nodes = std::mem::take(&mut self.contact_nodes);
        let radius_sample_resolution = ts_data.radius_sample_resolution;

        // Pre-calculate the avoidance of all possible radii. This computes more
        // (radius, layer) pairs than are strictly needed, but it is worth it
        // because the expensive half runs in parallel.
        {
            let n = contact_nodes.len();
            let mut all_layer_radius: Vec<Vec<OrdF64>> = vec![Vec::new(); n];
            let mut all_layer_node_dist: Vec<std::collections::BTreeSet<OrdF64>> =
                vec![std::collections::BTreeSet::new(); n];
            for layer_nr in (1..n).rev() {
                for &id in &contact_nodes[layer_nr] {
                    all_layer_node_dist[layer_nr].insert(OrdF64(nodes[id].dist_mm_to_top));
                }
                let layer_nr_next = layer_nr - 1;
                if layer_nr_next > 0 && layer_nr < layer_heights.len() {
                    let dists: Vec<OrdF64> = all_layer_node_dist[layer_nr].iter().copied().collect();
                    let h = layer_heights[layer_nr].height;
                    for d in dists {
                        all_layer_node_dist[layer_nr_next].insert(OrdF64(d.0 + h));
                    }
                }
                let mut radii: std::collections::BTreeSet<OrdF64> = std::collections::BTreeSet::new();
                for d in &all_layer_node_dist[layer_nr] {
                    radii.insert(OrdF64(rc.calc_radius(d.0)));
                }
                all_layer_radius[layer_nr] = radii.into_iter().collect();
            }
            // Collisions are independent of each other, so compute them in
            // parallel and seed the cache with the results.
            let jobs: Vec<(CoordF, usize)> = (0..n.saturating_sub(1))
                .filter(|&l| l < layer_heights.len())
                .flat_map(|l| {
                    let obj_layer_nr = layer_heights[l].obj_layer_nr;
                    all_layer_radius[l]
                        .iter()
                        .flat_map(move |r| [(0., obj_layer_nr), (r.0, obj_layer_nr)])
                        .collect::<Vec<_>>()
                })
                .collect();
            let ts_ref = &ts_data;
            let computed: Vec<(CoordF, usize, ExPolygons)> = jobs
                .par_iter()
                .map(|&(r, l)| {
                    let r = ts_ref.ceil_radius(r);
                    (r, l, ts_ref.calculate_collision(r, l))
                })
                .collect();
            for (r, l, v) in computed {
                ts_data.put_collision(r, l, v);
            }
            // Avoidances are chained through the layers below, so they are
            // filled in sequentially.
            for l in 0..n.saturating_sub(1) {
                if l >= layer_heights.len() {
                    continue;
                }
                let obj_layer_nr = layer_heights[l].obj_layer_nr;
                for r in all_layer_radius[l].clone() {
                    ts_data.get_avoidance(r.0, obj_layer_nr);
                }
            }
        }

        // Skip layer 0, since we cannot drop down the vertices there.
        for layer_nr in (1..contact_nodes.len()).rev() {
            if contact_nodes[layer_nr].is_empty() || layer_nr >= layer_heights.len() {
                continue;
            }
            let layer_nr_next = layer_nr - 1;
            let print_z_next = layer_heights[layer_nr_next].print_z;
            let height_next = layer_heights[layer_nr_next].height;
            let obj_layer_nr = layer_heights[layer_nr].obj_layer_nr;
            let obj_layer_nr_next = layer_heights[layer_nr_next].obj_layer_nr;

            // All nodes that are leaves on this layer and would result in
            // unsupported ("mid-air") branches.
            let mut unsupported_branch_leaves: VecDeque<SupportNodeId> = VecDeque::new();

            let layer_contours = ts_data.get_contours_with_holes(obj_layer_nr);
            let mut mst_line_cache: HashMap<(Point, Point), bool> = HashMap::new();

            // Per-layer snapshots of the volumes every node needs, so the cache
            // is not re-borrowed inside the node loops.
            let parts = ts_data.layer_outlines_below[obj_layer_nr].clone();
            let collision_zero_here = ts_data.get_collision(0., obj_layer_nr).clone();
            let collision_zero_next = ts_data.get_collision(0., obj_layer_nr_next).clone();
            let outlines_next = ts_data.layer_outlines[obj_layer_nr_next].clone();

            // All nodes that are not inside a part get grouped together in the
            // 0th part.
            let mut nodes_per_part: Vec<PointNodeMap> = vec![PointNodeMap::default(); 1 + parts.len()];
            for &p_node in &contact_nodes[layer_nr] {
                let node_position = nodes[p_node].position;
                let to_buildplate = nodes[p_node].to_buildplate;
                if support_on_buildplate_only && !to_buildplate {
                    // Cannot rest on the model and unable to reach the build
                    // plate, so the node must be dropped, leaving parts
                    // unsupported.
                    unsupported_branch_leaves.push_front(p_node);
                    continue;
                }
                if to_buildplate || parts.is_empty() {
                    // It is outside, so make it go towards the build plate.
                    nodes_per_part[0].insert(node_position, p_node);
                    continue;
                }
                // Find which part this node is located in and group the nodes in
                // the same part together. Since nodes have a radius and the
                // avoidance areas are offset by that radius, the set of parts
                // may differ per node; a node is considered to be inside the
                // closest part.
                let mut closest_part_distance2 = f64::MAX;
                let mut closest_part = 0usize;
                for (part_index, part) in parts.iter().enumerate() {
                    if is_inside_ex(part, node_position) {
                        // Inside: the distance is 0 and this part is the best.
                        closest_part = part_index;
                        break;
                    }
                    let Some(&closest_point) = part.contour.closest_point(node_position) else {
                        continue;
                    };
                    let distance2 = vsize2_with_unscale(node_position - closest_point);
                    if distance2 < closest_part_distance2 {
                        closest_part_distance2 = distance2;
                        closest_part = part_index;
                    }
                }
                // Index + 1 because the 0th index is the outside part.
                nodes_per_part[closest_part + 1].insert(node_position, p_node);
            }

            // Create an MST for every part.
            let spanning_trees: Vec<MinimumSpanningTree> = nodes_per_part
                .iter()
                .map(|g| MinimumSpanningTree::new(&g.points()))
                .collect();

            for group_index in 0..nodes_per_part.len() {
                let mst = &spanning_trees[group_index];
                let nodes_vec: Vec<(Point, SupportNodeId)> = nodes_per_part[group_index].entries().to_vec();

                // ---------------------------------------------------------
                // First pass: merge all nodes that are close together.
                // ---------------------------------------------------------
                for &(_, p_node) in &nodes_vec {
                    if !nodes[p_node].valid {
                        // Delete this node (do not create a new node for it on
                        // the next layer).
                        continue;
                    }
                    let node_position = nodes[p_node].position;
                    let neighbours: Vec<Point> = mst.adjacent_nodes(node_position).to_vec();
                    if nodes[p_node].node_type == TreeNodeType::Polygon {
                        // Remove all circle neighbours that are completely
                        // inside the polygon and merge them into this node.
                        for &neighbour in &neighbours {
                            let Some(neighbour_node) = nodes_per_part[group_index].get(neighbour) else {
                                continue;
                            };
                            if !nodes[neighbour_node].valid {
                                continue;
                            }
                            if nodes[neighbour_node].node_type == TreeNodeType::Polygon {
                                continue;
                            }
                            let neighbour_radius = scale_(nodes[neighbour_node].radius) as CoordT;
                            let pt_north = neighbour + Point::new(0, neighbour_radius);
                            let pt_south = neighbour - Point::new(0, neighbour_radius);
                            let pt_west = neighbour - Point::new(neighbour_radius, 0);
                            let pt_east = neighbour + Point::new(neighbour_radius, 0);
                            let inside = {
                                let overhang = &nodes[p_node].overhang;
                                is_inside_ex(overhang, neighbour)
                                    && is_inside_ex(overhang, pt_north)
                                    && is_inside_ex(overhang, pt_south)
                                    && is_inside_ex(overhang, pt_west)
                                    && is_inside_ex(overhang, pt_east)
                            };
                            if inside {
                                let n_dtt = nodes[neighbour_node].distance_to_top;
                                let n_srl = nodes[neighbour_node].support_roof_layers_below;
                                let n_dmt = nodes[neighbour_node].dist_mm_to_top;
                                let n_merged: Vec<SupportNodeId> =
                                    nodes[neighbour_node].merged_neighbours.iter().copied().collect();
                                let node = &mut nodes[p_node];
                                node.distance_to_top = node.distance_to_top.max(n_dtt);
                                node.support_roof_layers_below = node.support_roof_layers_below.max(n_srl);
                                node.dist_mm_to_top = node.dist_mm_to_top.max(n_dmt);
                                node.merged_neighbours.push_front(neighbour_node);
                                node.merged_neighbours.extend(n_merged);
                                nodes[neighbour_node].valid = false;
                            }
                        }
                        continue;
                    }

                    let two_close = neighbours.len() == 1
                        && vsize2_with_unscale(neighbours[0] - node_position)
                            < get_max_move_dist(
                                &mut nodes,
                                p_node,
                                &rc,
                                tan_angle,
                                support_extrusion_width,
                                2,
                            )
                        && mst.adjacent_nodes(neighbours[0]).len() == 1
                        && nodes_per_part[group_index]
                            .get(neighbours[0])
                            .is_some_and(|n| nodes[n].node_type != TreeNodeType::Polygon);
                    if two_close {
                        // We have just two nodes left, they are very close and
                        // the only neighbour is not an `ePolygon` node: insert a
                        // completely new node and let both original nodes fade.
                        //
                        // Average position of the two nodes.
                        let mut next_position = (node_position + neighbours[0]) / 2;
                        let next_radius = rc.calc_radius(nodes[p_node].dist_mm_to_top + height_next);
                        if group_index == 0 {
                            // Avoid collisions. 100 micron extra for rounding
                            // errors.
                            let max_move_between_samples =
                                max_move_distance + radius_sample_resolution + EPSILON;
                            let avoid_layer = ts_data.get_avoidance(next_radius, obj_layer_nr_next);
                            move_out_expolys(
                                avoid_layer,
                                &mut next_position,
                                radius_sample_resolution + EPSILON,
                                max_move_between_samples,
                            );
                        }
                        let neighbour = nodes_per_part[group_index]
                            .get(neighbours[0])
                            .expect("checked above");
                        let node_parent =
                            if nodes[p_node].parent.is_some() && nodes[neighbour].parent.is_some() {
                                if nodes[p_node].dist_mm_to_top >= nodes[neighbour].dist_mm_to_top {
                                    p_node
                                } else {
                                    neighbour
                                }
                            } else if nodes[p_node].parent.is_some() {
                                p_node
                            } else {
                                neighbour
                            };
                        // Make sure the next pass does not drop down either of
                        // these, since that has already happened.
                        let other = if node_parent == p_node { neighbour } else { p_node };
                        nodes[node_parent].merged_neighbours.push_front(other);
                        let to_buildplate = !is_inside_expolys(&collision_zero_next, next_position);
                        let dtt = nodes[node_parent].distance_to_top;
                        let srl = nodes[node_parent].support_roof_layers_below;
                        let next_node = nodes.create_node(
                            next_position,
                            dtt + 1,
                            obj_layer_nr_next as i32,
                            srl - 1,
                            to_buildplate,
                            Some(node_parent),
                            print_z_next,
                            height_next,
                            0.,
                            0.,
                        );
                        get_max_move_dist(&mut nodes, next_node, &rc, tan_angle, support_extrusion_width, 1);
                        contact_nodes[layer_nr_next].push(next_node);
                        nodes[neighbour].valid = false;
                        nodes[p_node].valid = false;
                    } else if neighbours.len() > 1 {
                        // Do not merge leaf nodes, we would then incur movement
                        // greater than the maximum move distance. Remove all
                        // neighbours that are too close and merge them into this
                        // node.
                        for &neighbour in &neighbours {
                            let limit = get_max_move_dist(
                                &mut nodes,
                                p_node,
                                &rc,
                                tan_angle,
                                support_extrusion_width,
                                2,
                            );
                            if vsize2_with_unscale(neighbour - node_position) >= limit {
                                continue;
                            }
                            let Some(neighbour_node) = nodes_per_part[group_index].get(neighbour) else {
                                continue;
                            };
                            if nodes[neighbour_node].node_type == TreeNodeType::Polygon {
                                continue;
                            }
                            // Only allow a bigger node to merge smaller nodes;
                            // see STUDIO-6326.
                            if nodes[p_node].dist_mm_to_top < nodes[neighbour_node].dist_mm_to_top {
                                continue;
                            }
                            if nodes[p_node].valid {
                                let n_merged: Vec<SupportNodeId> =
                                    nodes[neighbour_node].merged_neighbours.iter().copied().collect();
                                let node = &mut nodes[p_node];
                                node.merged_neighbours.push_front(neighbour_node);
                                node.merged_neighbours.extend(n_merged);
                                nodes[neighbour_node].valid = false;
                            }
                        }
                    }
                }

                // ---------------------------------------------------------
                // Second pass: move all middle nodes.
                // ---------------------------------------------------------
                for &(_, p_node) in &nodes_vec {
                    if !nodes[p_node].valid {
                        continue;
                    }
                    let node_position = nodes[p_node].position;
                    if nodes[p_node].node_type == TreeNodeType::Polygon {
                        // A polygon node does not merge or move. Keep only the
                        // part that will not be removed by the next layer.
                        let overhangs_next = diff_clipped_ex_ex(
                            std::slice::from_ref(&nodes[p_node].overhang),
                            &collision_zero_next,
                            ApplySafetyOffset::No,
                        );
                        for overhang in overhangs_next {
                            let next_pt = overhang.contour.centroid();
                            let dtt = nodes[p_node].distance_to_top;
                            let srl = nodes[p_node].support_roof_layers_below;
                            let next_node = nodes.create_node(
                                next_pt,
                                dtt + 1,
                                obj_layer_nr_next as i32,
                                srl - 1,
                                true,
                                Some(p_node),
                                print_z_next,
                                height_next,
                                0.,
                                0.,
                            );
                            nodes[next_node].max_move_dist = 0.;
                            nodes[next_node].overhang = overhang;
                            contact_nodes[layer_nr_next].push(next_node);
                        }
                        continue;
                    }

                    // If the branch falls completely inside a collision area
                    // (the entire branch would be removed by the X/Y offset),
                    // delete it.
                    if group_index > 0 && is_inside_expolys(&collision_zero_here, node_position) {
                        let branch_radius_node = get_radius(&mut nodes, p_node, &rc);
                        let to_outside = projection_onto(&collision_zero_here, node_position);
                        let dist2_to_outside = vsize2_with_unscale(node_position - to_outside);
                        if dist2_to_outside >= branch_radius_node * branch_radius_node {
                            // Too far inside.
                            if support_on_buildplate_only {
                                unsupported_branch_leaves.push_front(p_node);
                            } else {
                                nodes[p_node].valid = false;
                            }
                            continue;
                        }
                        // If the link between parent and current is cut by the
                        // contours, mark current as a bottom contact node.
                        if let Some(parent) = nodes[p_node].parent {
                            let parent_pos = nodes[parent].position;
                            if !crate::clipper_utils::intersection_ln_line(
                                crate::line::Line::new(node_position, parent_pos),
                                &layer_contours,
                            )
                            .is_empty()
                            {
                                nodes[p_node].valid = false;
                                continue;
                            }
                        }
                    }

                    let mut next_layer_vertex = node_position;
                    let mut move_to_neighbor_center = Point::new(0, 0);
                    let neighbours: Vec<Point> = mst.adjacent_nodes(node_position).to_vec();
                    // 1. Do not merge neighbours under 5 mm.
                    // 2. Only merge a node with a single neighbour when the
                    //    distance is in [max_move_distance, 10 mm / layer_height].
                    let dist2_to_first_neighbor = if neighbours.is_empty() {
                        0.
                    } else {
                        vsize2_with_unscale(neighbours[0] - node_position)
                    };
                    let max_move_dist2 =
                        get_max_move_dist(&mut nodes, p_node, &rc, tan_angle, support_extrusion_width, 2);
                    let node_print_z = nodes[p_node].print_z;
                    if node_print_z > do_not_move_under_mm
                        && (neighbours.len() > 1
                            || (neighbours.len() == 1 && dist2_to_first_neighbor >= max_move_dist2))
                    {
                        // Only nodes that are not about to collapse. Move
                        // towards the average position of all neighbours.
                        let mut sum_direction = Point::new(0, 0);
                        for &neighbour in &neighbours {
                            // Do not move to a neighbour that is to be deleted.
                            let Some(neighbour_node) = nodes_per_part[group_index].get(neighbour) else {
                                continue;
                            };
                            if !nodes[neighbour_node].valid {
                                continue;
                            }
                            let direction = neighbour - node_position;
                            // Do not move to a neighbour that is too far away:
                            // even at full speed the branches could not converge
                            // before reaching the bed.
                            let dist2_to_neighbor = vsize2_with_unscale(direction);
                            let branch_bottom_radius =
                                rc.calc_radius(nodes[p_node].dist_mm_to_top + nodes[p_node].print_z);
                            let neighbour_bottom_radius = rc.calc_radius(
                                nodes[neighbour_node].dist_mm_to_top + nodes[neighbour_node].print_z,
                            );
                            let max_converge_distance = tan_angle * (node_print_z - do_not_move_under_mm)
                                + branch_bottom_radius.max(neighbour_bottom_radius);
                            if dist2_to_neighbor > max_converge_distance * max_converge_distance {
                                continue;
                            }
                            if is_line_cut_by_contour(
                                &mut mst_line_cache,
                                &layer_contours,
                                node_position,
                                neighbour,
                            ) {
                                continue;
                            }
                            if !is_strong {
                                sum_direction += direction * (1. / dist2_to_neighbor);
                            } else {
                                sum_direction += direction;
                            }
                        }

                        if !is_strong {
                            move_to_neighbor_center = sum_direction;
                        } else {
                            let m2 = get_max_move_dist(
                                &mut nodes,
                                p_node,
                                &rc,
                                tan_angle,
                                support_extrusion_width,
                                2,
                            );
                            if vsize2_with_unscale(sum_direction) <= m2 {
                                move_to_neighbor_center = sum_direction;
                            } else {
                                let m1 = get_max_move_dist(
                                    &mut nodes,
                                    p_node,
                                    &rc,
                                    tan_angle,
                                    support_extrusion_width,
                                    1,
                                );
                                move_to_neighbor_center = normal(sum_direction, scale_(m1));
                            }
                        }
                    }

                    let next_radius = rc.calc_radius(nodes[p_node].dist_mm_to_top + height_next);
                    let (mut direction_to_outer, mut dist2_to_outer, to_outside_pt, inside_avoid) = {
                        let avoidance_next = ts_data.get_avoidance(next_radius, obj_layer_nr_next);
                        let to_outside = projection_onto(avoidance_next, node_position);
                        let d = to_outside - node_position;
                        (
                            d,
                            vsize2_with_unscale(d),
                            to_outside,
                            is_inside_expolys(avoidance_next, node_position),
                        )
                    };
                    // Do not move if
                    // 1) the line from the node to `to_outside` is cut by a
                    //    contour (the support could intersect the object), or
                    // 2) it is impossible to move to the build plate.
                    if is_line_cut_by_contour(
                        &mut mst_line_cache,
                        &layer_contours,
                        node_position,
                        to_outside_pt,
                    ) || dist2_to_outer > max_move_distance2 * sq(obj_layer_nr as f64)
                        || !inside_avoid
                    {
                        // Try to move to the outside of the lower layer instead.
                        let mut candidate_vertex = node_position;
                        // 100 micron extra for rounding errors.
                        let max_move_between_samples = max_move_distance + radius_sample_resolution + EPSILON;
                        // Use `get_collision` instead of `get_avoidance` here;
                        // see STUDIO-4252.
                        let is_outside = {
                            let collision_next = ts_data.get_collision(next_radius, obj_layer_nr_next);
                            move_out_expolys(
                                collision_next,
                                &mut candidate_vertex,
                                max_move_between_samples,
                                max_move_between_samples,
                            )
                        };
                        if is_outside {
                            direction_to_outer = candidate_vertex - node_position;
                            dist2_to_outer = vsize2_with_unscale(direction_to_outer);
                        } else {
                            direction_to_outer = Point::new(0, 0);
                            dist2_to_outer = 0.;
                        }
                    }

                    // Move to the averaged direction of the neighbour centre and
                    // the contour edge if they point roughly the same way.
                    //
                    // Upstream quirk, preserved: `movement` is default
                    // constructed to `(0, 0)` and the `is_strong` branch reads it
                    // *before* assigning it, so `movement.dot(...) >= 0.2` is
                    // always false and that condition degenerates to
                    // `move_to_neighbor_center == Point(0, 0)`. Both assignments
                    // are then overwritten unconditionally by the block below,
                    // which makes the whole computation dead; it is kept so the
                    // control flow matches. Pinned by
                    // [`tests::the_movement_preamble_of_drop_nodes_is_dead`].
                    let movement_preamble_zero = Point::new(0, 0);
                    let _upstream_movement_preamble: Point = if !is_strong {
                        move_to_neighbor_center * 2
                            + if dist2_to_outer > EPSILON {
                                direction_to_outer * (1. / dist2_to_outer)
                            } else {
                                Point::new(0, 0)
                            }
                    } else if (movement_preamble_zero.dot(move_to_neighbor_center) as f64) >= 0.2
                        || move_to_neighbor_center == Point::new(0, 0)
                    {
                        direction_to_outer + move_to_neighbor_center
                    } else {
                        // Otherwise move to the neighbour centre first.
                        move_to_neighbor_center
                    };

                    let movement;
                    let m = get_max_move_dist(&mut nodes, p_node, &rc, tan_angle, support_extrusion_width, 1);
                    if nodes[p_node].is_sharp_tail && nodes[p_node].dist_mm_to_top < 3. {
                        movement = normal(nodes[p_node].skin_direction, scale_(m));
                    } else if dist2_to_outer > 0. {
                        movement = normal(direction_to_outer, scale_(m));
                    } else {
                        movement = normal(move_to_neighbor_center, scale_(m));
                    }

                    next_layer_vertex += movement;

                    // Upstream's `if (group_index == 0 && 0)` collision-avoiding
                    // block is disabled and is not ported.
                    let to_buildplate = !is_inside_expolys(&outlines_next, next_layer_vertex);
                    let dtt = nodes[p_node].distance_to_top;
                    let srl = nodes[p_node].support_roof_layers_below;
                    let next_node = nodes.create_node(
                        next_layer_vertex,
                        dtt + 1,
                        obj_layer_nr_next as i32,
                        srl - 1,
                        to_buildplate,
                        Some(p_node),
                        print_z_next,
                        height_next,
                        0.,
                        0.,
                    );
                    // Do not increase the radius if the next node will collide
                    // partially with the object; see STUDIO-7883.
                    let to_outside = projection_onto(&collision_zero_next, nodes[next_node].position);
                    let dir = to_outside - node_position;
                    let dist_to_outer = unscale_(dir.cast::<f64>().norm());
                    let node_radius = nodes[p_node].radius;
                    let next_radius_now = nodes[next_node].radius;
                    nodes[next_node].radius = node_radius.max(next_radius_now.min(dist_to_outer));
                    get_max_move_dist(&mut nodes, next_node, &rc, tan_angle, support_extrusion_width, 1);
                    contact_nodes[layer_nr_next].push(next_node);
                }
            }

            // Prune all branches that could not find support on either the model
            // or the build plate (resulting in "mid-air" branches).
            while let Some(&start) = unsupported_branch_leaves.back() {
                let mut i_node = Some(start);
                while let Some(id) = i_node {
                    // Update the parent-child chain.
                    let parent = nodes[id].parent;
                    let child = nodes[id].child;
                    let parents = nodes[id].parents.clone();
                    if let Some(p) = parent {
                        nodes[p].child = child;
                        for &pp in &parents {
                            if nodes[pp].child == Some(id) {
                                nodes[pp].child = child;
                            }
                        }
                    }
                    if let Some(c) = child {
                        nodes[c].parent = parent;
                        if let Some(pos) = nodes[c].parents.iter().position(|&x| x == id) {
                            nodes[c].parents.remove(pos);
                        }
                        let mut ps = parents.clone();
                        nodes[c].parents.append(&mut ps);
                    }
                    // Mark to be deleted later.
                    nodes[id].is_processed = true;
                    let merged: Vec<SupportNodeId> = nodes[id].merged_neighbours.iter().copied().collect();
                    for n in merged {
                        if !nodes[n].is_processed {
                            unsupported_branch_leaves.push_front(n);
                        }
                    }
                    i_node = parent;
                }
                unsupported_branch_leaves.pop_back();
            }
            for layer_contact_nodes in contact_nodes.iter_mut() {
                if !layer_contact_nodes.is_empty() {
                    layer_contact_nodes.retain(|&id| !nodes[id].is_processed);
                }
            }
        }

        self.ts_data = ts_data;
        self.nodes = nodes;
        self.contact_nodes = contact_nodes;
    }

    // -----------------------------------------------------------------------
    // smooth_nodes
    // -----------------------------------------------------------------------

    /// `TreeSupport::smooth_nodes()`: run a 100-iteration moving average over
    /// every branch's positions and radii, and record the resulting movement
    /// vector on each node.
    pub fn smooth_nodes(&mut self) {
        for layer_nr in 0..self.contact_nodes.len() {
            for i in 0..self.contact_nodes[layer_nr].len() {
                let id = self.contact_nodes[layer_nr][i];
                self.nodes[id].is_processed = false;
            }
        }

        let max_move = scale_(self.object_config.support_line_width().value / 2.);
        // If the branch is very tall, the tip also needs an extra wall.
        let thresh_tall_branch = 100f64;
        let thresh_dist_to_top = 30f64;

        for layer_nr in 0..self.contact_nodes.len() {
            for i in 0..self.contact_nodes[layer_nr].len() {
                let node = self.contact_nodes[layer_nr][i];
                if self.nodes[node].is_processed {
                    continue;
                }
                let mut pts: Points = Points::new();
                let mut radii: Vec<f64> = Vec::new();
                let mut branch: Vec<SupportNodeId> = Vec::new();
                let mut total_height = 0f64;
                // Add a fixed head if it is not a polygon node; see STUDIO-4403.
                // A polygon node cannot be added because the move distance may be
                // huge, making the nodes in between jump and dangle.
                if let Some(child) = self.nodes[node].child {
                    if self.nodes[child].node_type != TreeNodeType::Polygon {
                        pts.push(self.nodes[child].position);
                        radii.push(self.nodes[child].radius);
                        branch.push(child);
                        total_height += self.nodes[child].height;
                    }
                }
                let mut p_node = Some(node);
                while let Some(id) = p_node {
                    pts.push(self.nodes[id].position);
                    radii.push(self.nodes[id].radius);
                    branch.push(id);
                    total_height += self.nodes[id].height;
                    p_node = self.nodes[id].parent;
                    if let Some(next) = p_node {
                        if self.nodes[next].is_processed {
                            break;
                        }
                    }
                }
                if pts.len() < 3 {
                    continue;
                }

                let mut pts1 = pts.clone();
                let mut radii1 = radii.clone();
                // Upstream note: this assumes a constant layer height gap. If it
                // is not constant the height jump would have to be considered.
                const ITERATIONS: usize = 100;
                for k in 0..ITERATIONS {
                    for i in 1..pts.len() - 1 {
                        let pt = (pts[i - 1] + pts[i] + pts[i + 1]) / 3;
                        pts1[i] = pt;
                        radii1[i] = (radii[i - 1] + radii[i] + radii[i + 1]) / 3.;
                        if k == ITERATIONS - 1 {
                            let movement = (pts[i + 1] - pts[i - 1]) / 2;
                            let id = branch[i];
                            self.nodes[id].position = pt;
                            self.nodes[id].radius = radii1[i];
                            self.nodes[id].movement = movement;
                            self.nodes[id].is_processed = true;
                            if self.nodes[id].parents.len() > 1
                                || (movement.x as f64) > max_move
                                || (movement.y as f64) > max_move
                                || (total_height > thresh_tall_branch
                                    && self.nodes[id].dist_mm_to_top < thresh_dist_to_top)
                            {
                                self.nodes[id].need_extra_wall = true;
                            }
                        }
                    }
                    if k < ITERATIONS - 1 {
                        std::mem::swap(&mut pts, &mut pts1);
                        std::mem::swap(&mut radii, &mut radii1);
                    } else {
                        // Interpolate `need_extra_wall` at the end.
                        for i in 1..branch.len() - 1 {
                            if self.nodes[branch[i - 1]].need_extra_wall
                                && self.nodes[branch[i + 1]].need_extra_wall
                            {
                                self.nodes[branch[i]].need_extra_wall = true;
                            }
                        }
                    }
                }
            }
        }
    }
}

/// The `is_line_cut_by_contour` lambda of `TreeSupport::drop_nodes`.
///
/// Upstream quirk, preserved: the cache stores the answer under both `(a, b)`
/// and `(b, a)` while the line actually clipped is `(b, a)`, and a cache hit
/// whose value is `false` falls through to `return false` without recomputing.
fn is_line_cut_by_contour(
    cache: &mut HashMap<(Point, Point), bool>,
    layer_contours: &Polygons,
    a: Point,
    b: Point,
) -> bool {
    if let Some(&hit) = cache.get(&(a, b)) {
        return hit;
    }
    let ln = crate::line::Line::new(b, a);
    let pls_intersect = crate::clipper_utils::intersection_ln_line(ln, layer_contours);
    let cut = !pls_intersect.is_empty();
    cache.insert((a, b), cut);
    cache.insert((b, a), cut);
    cut
}

impl TreeSupport<'_> {
    // -----------------------------------------------------------------------
    // draw_circles
    // -----------------------------------------------------------------------

    /// `TreeSupport::draw_circles()`: turn every node into a support area —
    /// a circle (or an ellipse along the movement direction, or a square for
    /// very dense layers) for a normal node, the overhang itself for an
    /// `ePolygon` or a virtual node — and split the result into base, roof,
    /// roof-1st-layer, roof-gap and floor areas.
    ///
    /// # Deviations
    ///
    /// * `brim_skirt_layers` upstream maxes over `print->objects()`; only this
    ///   object is reachable through
    ///   [`SupportObjectView`](super::support_material::SupportObjectView), so
    ///   the max runs over it alone. For a single-object plate — the only shape
    ///   the rest of this port drives — the two agree.
    /// * `has_circle_node` is computed and never read upstream; it is not
    ///   ported.
    /// * `interface_id` is `node.obj_layer_nr % top_interface_layers`, which
    ///   divides by zero when `support_interface_top_layers` is 0 and
    ///   `plan_layer_heights` has pushed `support_roof_layers_below` above 1.
    ///   That is undefined behaviour upstream; here the id is 0 in that case.
    /// * The lightning-infill branch is not ported; see the module doc.
    pub fn draw_circles(&mut self, object: &SupportObjectView<'_>) {
        let config = self.object_config;
        let has_brim = object.has_brim;
        let bottom_gap_layers =
            (self.slicing_params.gap_object_support / self.slicing_params.layer_height).round() as i64;
        let branch_radius = config.tree_support_branch_diameter() / 2.;
        let branch_radius_scaled = scale_(branch_radius);
        let on_buildplate_only = config.support_on_build_plate_only();

        // Use square support if there are too many nodes per layer, because
        // circle support takes much longer to compute. Circle support prints
        // faster though, so circles are preferred when there are fewer nodes.
        let square_support = self.avg_node_per_layer > 200;
        // The number of vertices in each circle.
        let circle_resolution: usize = if square_support { 4 } else { 100 };
        let mut branch_circle = Polygon::default();
        for i in 0..circle_resolution {
            let angle = if square_support {
                i as f64 / circle_resolution as f64 * TAU + PI / 4.0 + self.nodes_angle as f64
            } else {
                i as f64 / circle_resolution as f64 * TAU
            };
            branch_circle.points.push(Point::new(
                (angle.cos() * branch_radius_scaled) as CoordT,
                (angle.sin() * branch_radius_scaled) as CoordT,
            ));
        }

        // Performance optimisation: only generate `lslices` for the brim and
        // the skirt.
        let mut brim_skirt_layers = if has_brim { 1usize } else { 0 };
        {
            let has_infinite_skirt = self.print_config.draft_shield()
                == crate::print_config::DraftShield::Enabled
                && self.print_config.skirt_loops() > 0;
            let skirt_layers = if has_infinite_skirt {
                object.layers.len()
            } else {
                (self.print_config.skirt_height().max(0) as usize).min(object.layers.len())
            };
            brim_skirt_layers = brim_skirt_layers.max(skirt_layers);
        }

        let top_interface_layers = config.support_interface_top_layers().max(0) as usize;
        let bottom_interface_layers = if config.support_interface_bottom_layers() < 0 {
            top_interface_layers
        } else {
            config.support_interface_bottom_layers() as usize
        };
        let nozzle_diameter = nozzle_diameter_at(self.print_config, 0);
        let line_width = config.support_line_width().get_abs_value(nozzle_diameter);
        let line_width_scaled = scale_(line_width) as f32;
        let tree_brim_width = config.tree_support_brim_width();
        let support_object_first_layer_gap = config.support_object_first_layer_gap();
        let tree_support_auto_brim = config.tree_support_auto_brim();
        let raft_layers = self.raft_layers;
        let top_z_distance = self.top_z_distance as f64;
        let xy_distance = self.ts_data.xy_distance;

        if self.support_layers.len() <= raft_layers {
            return;
        }

        let layer_heights = self.ts_data.layer_heights.clone();
        let object_layer_heights: Vec<CoordF> = object.layers.iter().map(|l| l.height).collect();
        let nodes = &self.nodes;
        let contact_nodes = &self.contact_nodes;
        let layer_outlines = &self.ts_data.layer_outlines;
        let machine_border = std::slice::from_ref(&self.machine_border);
        let support_layers = &mut self.support_layers;

        support_layers[raft_layers..]
            .par_iter_mut()
            .enumerate()
            .for_each(|(layer_nr, ts_layer)| {
                if layer_nr >= layer_heights.len() {
                    return;
                }
                let curr_layer_nodes: &[SupportNodeId] =
                    contact_nodes.get(layer_nr).map(|v| v.as_slice()).unwrap_or(&[]);
                // Skip if the current layer has no points. This fixes a
                // potential crash in `get_collision` (BBL001-355).
                if curr_layer_nodes.is_empty() {
                    ts_layer.layer.print_z = 0.0;
                    ts_layer.layer.height = 0.0;
                    return;
                }
                ts_layer.layer.print_z = layer_heights[layer_nr].print_z;
                ts_layer.layer.height = layer_heights[layer_nr].height;
                let obj_layer_nr = layer_heights[layer_nr].obj_layer_nr;
                if ts_layer.layer.height < EPSILON {
                    return;
                }

                let mut max_layers_above_base = 0f64;
                let mut max_layers_above_roof = 0f64;
                let mut max_layers_above_roof1 = 0f64;
                let mut interface_id = 0i32;
                let mut need_extra_wall = false;
                // The two lazily-built variants of the `get_collision` lambda.
                let mut collision_sharp_tails: ExPolygons = ExPolygons::new();
                let mut collision_base: ExPolygons = ExPolygons::new();
                let mut collision_sharp_tails_done = false;
                let mut collision_base_done = false;
                let mut build_collision = |sharp_tail: bool| -> ExPolygons {
                    let done = if sharp_tail {
                        collision_sharp_tails_done
                    } else {
                        collision_base_done
                    };
                    if !done {
                        let delta = if sharp_tail {
                            scale_(top_z_distance)
                        } else {
                            scale_(if obj_layer_nr == 0 {
                                support_object_first_layer_gap
                            } else {
                                xy_distance
                            })
                        };
                        let mut collision = offset_ex(&layer_outlines[obj_layer_nr], delta as f32);
                        // The top layers may be too close to the interface with
                        // adaptive layer heights and a very small overhang angle.
                        if top_z_distance > EPSILON {
                            let mut accum_height = 0f64;
                            let mut layer_id = obj_layer_nr + 1;
                            while layer_id < layer_outlines.len() {
                                accum_height += object_layer_heights[layer_id];
                                if accum_height == 0. || accum_height > top_z_distance {
                                    break;
                                }
                                collision = union_ex_two(
                                    &collision,
                                    &offset_ex(&layer_outlines[layer_id], scale_(top_z_distance) as f32),
                                );
                                layer_id += 1;
                            }
                        }
                        if sharp_tail {
                            collision_sharp_tails = collision;
                            collision_sharp_tails_done = true;
                        } else {
                            collision_base = collision;
                            collision_base_done = true;
                        }
                    }
                    if sharp_tail {
                        collision_sharp_tails.clone()
                    } else {
                        collision_base.clone()
                    }
                };

                let mut base_areas = ExPolygons::new();
                let mut roof_areas = ExPolygons::new();
                let mut roof_1st_layer = ExPolygons::new();
                let mut roof_gap_areas = ExPolygons::new();
                // The polygon node areas which will be printed as normal support.
                let mut area_poly = ExPolygons::new();

                for &p_node in curr_layer_nodes {
                    let node = &nodes[p_node];
                    let mut area: ExPolygons;
                    // Generate directly from the overhang polygon if either
                    // 1) the node is a normal part of a hybrid support, or
                    // 2) the node is virtual.
                    if node.node_type == TreeNodeType::Polygon
                        || (node.distance_to_top < 0 && !node.is_sharp_tail)
                    {
                        if node.overhang.contour.points.len() > 100 || node.overhang.holes.len() > 1 {
                            area = vec![node.overhang.clone()];
                        } else {
                            area =
                                offset_ex(std::slice::from_ref(&node.overhang), scale_(xy_distance) as f32);
                        }
                        let collision = build_collision(node.is_sharp_tail && node.distance_to_top <= 0);
                        area = diff_clipped_ex_ex(&area, &collision, ApplySafetyOffset::No);
                        if node.node_type == TreeNodeType::Polygon {
                            area_poly.extend(area.iter().cloned());
                        }
                    } else {
                        let mut circle = branch_circle.clone();
                        let scale = node.radius / branch_radius;
                        let move_x = node.movement.x as f64 / (scale * branch_radius_scaled);
                        let move_y = node.movement.y as f64 / (scale * branch_radius_scaled);
                        if !square_support && move_x.abs() > 0.001 && move_y.abs() > 0.001 {
                            // Draw an ellipse along the movement direction.
                            let vsize_inv = 0.5 / (0.01 + (move_x * move_x + move_y * move_y).sqrt());
                            let matrix = [
                                scale * (1. + move_x * move_x * vsize_inv),
                                scale * (move_x * move_y * vsize_inv),
                                scale * (move_x * move_y * vsize_inv),
                                scale * (1. + move_y * move_y * vsize_inv),
                            ];
                            for (i, vertex) in branch_circle.points.iter().enumerate() {
                                let v = Point::new(
                                    (matrix[0] * vertex.x as f64 + matrix[1] * vertex.y as f64) as CoordT,
                                    (matrix[2] * vertex.x as f64 + matrix[3] * vertex.y as f64) as CoordT,
                                );
                                circle.points[i] = node.position + v;
                            }
                        } else {
                            for i in 0..circle.points.len() {
                                circle.points[i] = circle.points[i] * scale + node.position;
                            }
                        }
                        if obj_layer_nr == 0 && raft_layers == 0 {
                            let brim_width = if !tree_support_auto_brim {
                                tree_brim_width
                            } else {
                                (node.radius + node.dist_mm_to_top / (scale * branch_radius_scaled) * 0.5)
                                    .clamp(MIN_BRANCH_RADIUS_FIRST_LAYER, MAX_BRANCH_RADIUS_FIRST_LAYER)
                                    - node.radius
                            };
                            let tmp = offset(std::slice::from_ref(&circle), scale_(brim_width) as f32);
                            if let Some(first) = tmp.into_iter().next() {
                                circle = first;
                            }
                        }
                        let collision = build_collision(node.is_sharp_tail && node.distance_to_top <= 0);
                        area = avoid_object_remove_extra_small_parts(
                            &ExPolygon::from_contour(circle),
                            &collision,
                        );
                        if node.need_extra_wall {
                            need_extra_wall = true;
                        }

                        // Merge the overhang to get a smoother interface surface.
                        // Do not merge when `on_buildplate_only` is set, because
                        // some nodes underneath may have been deleted.
                        if top_interface_layers > 0
                            && node.support_roof_layers_below > 0
                            && !on_buildplate_only
                            && !node.is_sharp_tail
                        {
                            let overhang_expanded = if node.overhang.contour.points.len() > 100
                                || node.overhang.holes.len() > 1
                            {
                                vec![node.overhang.clone()]
                            } else {
                                offset_ex(std::slice::from_ref(&node.overhang), scale_(xy_distance) as f32)
                            };
                            area.extend(overhang_expanded);
                        }
                    }

                    if obj_layer_nr > 0 && node.distance_to_top < 0 {
                        roof_gap_areas.extend(area);
                    } else if obj_layer_nr > 0 && node.support_roof_layers_below == 1 && !node.is_sharp_tail {
                        roof_1st_layer.extend(area);
                        max_layers_above_roof1 = max_layers_above_roof1.max(node.dist_mm_to_top);
                    } else if obj_layer_nr > 0 && node.support_roof_layers_below > 0 && !node.is_sharp_tail {
                        roof_areas.extend(area);
                        max_layers_above_roof = max_layers_above_roof.max(node.dist_mm_to_top);
                        interface_id = if top_interface_layers > 0 {
                            node.obj_layer_nr % top_interface_layers as i32
                        } else {
                            0
                        };
                    } else {
                        base_areas.extend(area);
                        max_layers_above_base = max_layers_above_base.max(node.dist_mm_to_top);
                    }
                }

                // Join the roof segments.
                let collision_base_now = build_collision(false);
                roof_areas = diff_clipped_ex_ex(
                    &offset2_ex(
                        &roof_areas,
                        line_width_scaled,
                        -line_width_scaled,
                        crate::clipper_utils::DEFAULT_JOIN_TYPE,
                        crate::clipper_utils::DEFAULT_MITER_LIMIT,
                    ),
                    &collision_base_now,
                    ApplySafetyOffset::No,
                );
                roof_areas = intersection_ex(&roof_areas, machine_border, ApplySafetyOffset::No);
                roof_1st_layer = diff_clipped_ex_ex(
                    &offset2_ex(
                        &roof_1st_layer,
                        line_width_scaled,
                        -line_width_scaled,
                        crate::clipper_utils::DEFAULT_JOIN_TYPE,
                        crate::clipper_utils::DEFAULT_MITER_LIMIT,
                    ),
                    &collision_base_now,
                    ApplySafetyOffset::No,
                );
                // `roof_1st_layer` and `roof_areas` may intersect, so subtract
                // `roof_areas` from `roof_1st_layer`.
                {
                    let bbox = get_extents_expolygons(&roof_1st_layer);
                    let clipped = crate::clipper_utils::clip_clipper_polygons_with_subject_bbox_expolygons(
                        &roof_areas,
                        &bbox,
                        false,
                    );
                    roof_1st_layer = diff_ex(&roof_1st_layer, &clipped, ApplySafetyOffset::No);
                }
                roof_1st_layer = intersection_ex(&roof_1st_layer, machine_border, ApplySafetyOffset::No);

                let mut roofs = ExPolygons::new();
                roofs.extend(roof_1st_layer.iter().cloned());
                roofs.extend(roof_areas.iter().cloned());
                roofs.extend(roof_gap_areas.iter().cloned());
                {
                    let bbox = get_extents_expolygons(&base_areas);
                    let clipped = crate::clipper_utils::clip_clipper_polygons_with_subject_bbox_expolygons(
                        &roofs, &bbox, false,
                    );
                    base_areas = diff_ex(&base_areas, &clipped, ApplySafetyOffset::No);
                }
                base_areas = intersection_ex(&base_areas, machine_border, ApplySafetyOffset::No);

                if square_support {
                    // Simplify the support contours.
                    let mut base_areas_simplified = ExPolygons::new();
                    for area in &base_areas {
                        area.simplify_into(scale_(line_width / 2.), &mut base_areas_simplified);
                    }
                    base_areas = base_areas_simplified;
                }

                // Subtract the support floors. These can only be computed here
                // instead of together with `roof_areas`, or the floor would come
                // out much wider than necessary.
                let mut floor_areas = ExPolygons::new();
                if bottom_interface_layers as i64 + bottom_gap_layers > 0 {
                    if layer_nr as i64 >= bottom_interface_layers as i64 + bottom_gap_layers {
                        // Find the lowest interface layer.
                        //
                        // Upstream TODO, preserved: the gap may not be exact when
                        // "independent support layer height" is enabled.
                        let layer_nr_next = layer_nr - bottom_interface_layers;
                        let obj_layer_nr_next = layer_heights[layer_nr_next].obj_layer_nr;
                        let mut i = 0i64;
                        while i <= bottom_gap_layers && i <= obj_layer_nr_next as i64 {
                            let below_layer = &object.layers[obj_layer_nr_next - i as usize];
                            let bottom_interface =
                                intersection_ex(&base_areas, &below_layer.lslices, ApplySafetyOffset::No);
                            floor_areas.extend(bottom_interface);
                            i += 1;
                        }
                    }
                    if !floor_areas.is_empty() {
                        base_areas =
                            diff_ex(&base_areas, &offset_ex(&floor_areas, 10.), ApplySafetyOffset::No);
                    }
                }
                if bottom_gap_layers > 0 && layer_heights[layer_nr].obj_layer_nr as i64 > bottom_gap_layers {
                    let below_layer =
                        &object.layers[layer_heights[layer_nr].obj_layer_nr - bottom_gap_layers as usize];
                    let bottom_gap_area =
                        intersection_ex(&floor_areas, &below_layer.lslices, ApplySafetyOffset::No);
                    if !bottom_gap_area.is_empty() {
                        floor_areas = diff_ex(&floor_areas, &bottom_gap_area, ApplySafetyOffset::No);
                    }
                }

                ts_layer.base_areas = base_areas;
                ts_layer.roof_areas = roof_areas;
                ts_layer.roof_1st_layer = roof_1st_layer;
                ts_layer.floor_areas = floor_areas;
                ts_layer.roof_gap_areas = roof_gap_areas;

                let mut area_groups: Vec<AreaGroup> = Vec::new();
                for idx in 0..ts_layer.base_areas.len() {
                    let mut g = AreaGroup::new(SupportAreaType::Base, idx, max_layers_above_base);
                    g.need_infill = overlaps(std::slice::from_ref(&ts_layer.base_areas[idx]), &area_poly);
                    g.need_extra_wall = need_extra_wall && !g.need_infill;
                    area_groups.push(g);
                }
                for idx in 0..ts_layer.roof_areas.len() {
                    let mut g = AreaGroup::new(SupportAreaType::Roof, idx, max_layers_above_roof);
                    g.interface_id = interface_id;
                    area_groups.push(g);
                }
                for idx in 0..ts_layer.floor_areas.len() {
                    area_groups.push(AreaGroup::new(SupportAreaType::Floor, idx, 10000.));
                }
                for idx in 0..ts_layer.roof_1st_layer.len() {
                    area_groups.push(AreaGroup::new(
                        SupportAreaType::Roof1stLayer,
                        idx,
                        max_layers_above_roof1,
                    ));
                }

                let mut lslices = ExPolygons::new();
                for area_group in &area_groups {
                    let expoly = match area_group.area_type {
                        SupportAreaType::Base => &mut ts_layer.base_areas[area_group.area_idx],
                        SupportAreaType::Roof => &mut ts_layer.roof_areas[area_group.area_idx],
                        SupportAreaType::Floor => &mut ts_layer.floor_areas[area_group.area_idx],
                        SupportAreaType::Roof1stLayer => &mut ts_layer.roof_1st_layer[area_group.area_idx],
                    };
                    expoly.holes.retain(|hole| {
                        let bbox_size = polygon_extents(hole).size();
                        !(bbox_size.x < scaled(2.) && bbox_size.y < scaled(2.))
                    });
                    if layer_nr < brim_skirt_layers {
                        lslices.push(expoly.clone());
                    }
                }
                ts_layer.area_groups = area_groups;

                ts_layer.layer.lslices = union_ex(&lslices);
                // The bounding boxes must be updated, they are used by the
                // avoid-crossing-perimeters logic.
                ts_layer.layer.lslices_bboxes.clear();
                ts_layer
                    .layer
                    .lslices_bboxes
                    .reserve(ts_layer.layer.lslices.len());
                for expoly in &ts_layer.layer.lslices {
                    ts_layer.layer.lslices_bboxes.push(expolygon::get_extents(expoly));
                }
                ts_layer.layer.backup_untyped_slices();
            });

        if self.support_params.base_fill_pattern == InfillPattern::Lightning {
            // Not ported: this builds a `FillLightning::Generator` through
            // `generateTreesforSupport`, which `crate::fill::lightning` leaves
            // unported. See the module doc.
        } else if !self.with_infill {
            self.move_holes_to_contour();
        }

        // Drop the layers that ended up empty and re-link the survivors.
        self.support_layers.retain(|l| l.layer.height >= EPSILON);
        let n = self.support_layers.len();
        for i in 0..n {
            self.support_layers[i].layer.upper_layer = if i + 1 < n { Some(i + 1) } else { None };
            self.support_layers[i].layer.lower_layer = if i > 0 { Some(i - 1) } else { None };
        }
    }

    /// The `else if (!with_infill)` tail of `draw_circles()`: propagate the
    /// holes of a base area down to the layer below, so that they line up and
    /// can be printed as walls.
    ///
    /// Upstream quirk, preserved: the inner loop's guard is
    /// `if (area_group.type != SupportLayer::BaseType) continue;` — it tests the
    /// *outer* group again instead of `area_group_lower`, so the "lower base
    /// area" a hole is pushed into may in fact be a roof, floor or
    /// roof-1st-layer area. There is no way to observe that from outside
    /// without a fixture whose holes land exactly on a roof island, so it is
    /// documented rather than pinned; what matters is that the port does not
    /// silently "fix" it.
    fn move_holes_to_contour(&mut self) {
        let nozzle_diameter = nozzle_diameter_at(self.print_config, 0);
        let line_width = self
            .object_config
            .support_line_width()
            .get_abs_value(nozzle_diameter);
        let line_width_scaled = scale_(line_width);
        let raft_layers = self.raft_layers;

        // `holePropagationInfos`, keyed by
        // `(support layer index, area type, area index, hole index)`.
        // `SupportAreaType` is not `Hash` (it lives in `crate::layer`, outside
        // this module), so the area kind is keyed by its discriminant index.
        type HoleKey = (usize, u8, usize, usize);
        let mut hole_propagation: HashMap<HoleKey, (i32, Point, Point)> = HashMap::new();

        // `intersects_contour(poly, expoly, ...)`: does `poly`'s contour come
        // within `dist_thresh` of `expoly`?
        fn intersects_contour(poly: &Polygon, expoly: &ExPolygon) -> (bool, Point, Point, Point) {
            let dist_thresh = 0.01f64;
            let mut pt_on_poly = Point::new(0, 0);
            let mut pt_on_expoly = Point::new(0, 0);
            let mut pt_far_on_poly = Point::new(0, 0);
            let clip = ExPolygon::from_contour(poly.clone());
            let pl_out = intersection_pl(&expolygon::to_polylines(expoly), std::slice::from_ref(&clip));
            if pl_out.is_empty() {
                return (false, pt_on_poly, pt_on_expoly, pt_far_on_poly);
            }
            let mut min_dist = f32::MAX;
            let mut max_dist = 0f32;
            for &from in &poly.points {
                for i in 0..expoly.num_contours() {
                    let Some(&candidate) = expoly.contour_or_hole(i).closest_point(from) else {
                        continue;
                    };
                    let dist2 = vsize2_with_unscale(candidate - from) as f32;
                    if dist2 < min_dist {
                        min_dist = dist2;
                        pt_on_poly = from;
                        pt_on_expoly = candidate;
                    }
                    if dist2 > max_dist {
                        max_dist = dist2;
                        pt_far_on_poly = from;
                    }
                    if (dist2 as f64) < dist_thresh {
                        return (true, pt_on_poly, pt_on_expoly, pt_far_on_poly);
                    }
                }
            }
            (false, pt_on_poly, pt_on_expoly, pt_far_on_poly)
        }

        for layer_nr in (1..self.contact_nodes.len()).rev() {
            let idx = layer_nr + raft_layers;
            if idx >= self.support_layers.len() {
                continue;
            }
            if self.contact_nodes[layer_nr].is_empty() {
                continue;
            }
            if self.support_layers[idx].layer.height < EPSILON {
                continue;
            }
            if self.support_layers[idx].area_groups.is_empty() {
                continue;
            }
            // Find the closest lower layer that still has areas.
            let mut layer_nr_lower = layer_nr as i64 - 1;
            while layer_nr_lower >= 0 {
                let li = layer_nr_lower as usize + raft_layers;
                if li < self.support_layers.len() && !self.support_layers[li].area_groups.is_empty() {
                    break;
                }
                layer_nr_lower -= 1;
            }
            if layer_nr_lower < 0 {
                continue;
            }
            let lower_idx = layer_nr_lower as usize + raft_layers;
            if lower_idx >= idx {
                continue;
            }

            // `get_collision(0, layer_heights[layer_nr].obj_layer_nr)`, hoisted
            // out of the hole loop; it is cached upstream.
            let collision = {
                let obj_layer_nr = self
                    .ts_data
                    .layer_heights
                    .get(layer_nr)
                    .map(|l| l.obj_layer_nr)
                    .unwrap_or(0);
                self.ts_data.get_collision(0., obj_layer_nr).clone()
            };

            let (lower_part, upper_part) = self.support_layers.split_at_mut(idx);
            let lower_layer = &mut lower_part[lower_idx];
            let ts_layer = &mut upper_part[0];

            let groups = ts_layer.area_groups.clone();
            let lower_groups = lower_layer.area_groups.clone();
            for area_group in &groups {
                if area_group.area_type != SupportAreaType::Base {
                    continue;
                }
                let holes = ts_layer.base_areas[area_group.area_idx].holes.clone();
                for (hole_idx, hole) in holes.iter().enumerate() {
                    for area_group_lower in &lower_groups {
                        // Upstream tests the *outer* group here; see the doc
                        // comment.
                        if area_group.area_type != SupportAreaType::Base {
                            continue;
                        }
                        let (base_area_lower, lower_key_type) = match area_group_lower.area_type {
                            SupportAreaType::Base => {
                                (&mut lower_layer.base_areas[area_group_lower.area_idx], 0u8)
                            }
                            SupportAreaType::Roof => {
                                (&mut lower_layer.roof_areas[area_group_lower.area_idx], 1u8)
                            }
                            SupportAreaType::Floor => {
                                (&mut lower_layer.floor_areas[area_group_lower.area_idx], 2u8)
                            }
                            SupportAreaType::Roof1stLayer => {
                                (&mut lower_layer.roof_1st_layer[area_group_lower.area_idx], 3u8)
                            }
                        };
                        let (intersects, pt_on_poly, pt_on_expoly, pt_far_on_poly) =
                            intersects_contour(hole, base_area_lower);
                        let contains_first = hole
                            .points
                            .first()
                            .map(|&p| base_area_lower.contour.contains(p))
                            .unwrap_or(false);
                        if contains_first && !intersects {
                            // If a hole does not intersect the lower layer's
                            // contours, add a hole to the lower layer and move
                            // it slightly towards the contour.
                            let mut hole_lower = hole.clone();
                            let direction = normal(pt_on_expoly - pt_on_poly, line_width_scaled / 2.);
                            hole_lower.translate(direction);
                            // Note: to *expand* a hole we need a negative offset.
                            let hole_expanded = offset_jt(
                                std::slice::from_ref(&hole_lower),
                                -(line_width_scaled / 4.) as f32,
                                JoinType::Square,
                                SUPPORT_SURFACES_MITER_LIMIT,
                            );
                            if let Some(h) = hole_expanded.into_iter().next() {
                                base_area_lower.holes.push(h);
                                hole_propagation.insert(
                                    (
                                        lower_idx,
                                        lower_key_type,
                                        area_group_lower.area_idx,
                                        base_area_lower.holes.len() - 1,
                                    ),
                                    (25, direction, pt_far_on_poly),
                                );
                            }
                            break;
                        }
                        let key = (idx, 0u8, area_group.area_idx, hole_idx);
                        if let Some(&(depth, direction, far_point)) = hole_propagation.get(&key) {
                            if depth > 0 && base_area_lower.contour.contains(far_point) {
                                let mut hole_lower = hole.clone();
                                hole_lower.translate(direction);
                                // Note: to *shrink* a hole we need a positive
                                // offset.
                                let hole_expanded = offset_jt(
                                    std::slice::from_ref(&hole_lower),
                                    (line_width_scaled / 2.) as f32,
                                    JoinType::Square,
                                    SUPPORT_SURFACES_MITER_LIMIT,
                                );
                                let far_point = far_point + direction * 2;
                                if let Some(h) = hole_expanded.into_iter().next() {
                                    base_area_lower.holes.push(h);
                                    hole_propagation.insert(
                                        (
                                            lower_idx,
                                            lower_key_type,
                                            area_group_lower.area_idx,
                                            base_area_lower.holes.len() - 1,
                                        ),
                                        (depth - 1, direction, far_point),
                                    );
                                }
                                break;
                            }
                        }
                    }

                    // If a roof-1st-layer interface is inside a hole, the
                    // interface needs to be expanded.
                    for roof1_idx in 0..ts_layer.roof_1st_layer.len() {
                        let is_inside_hole = ts_layer.roof_1st_layer[roof1_idx]
                            .contour
                            .points
                            .iter()
                            .all(|&pt| hole.contains(pt));
                        if !is_inside_hole {
                            continue;
                        }
                        let mut hole_reoriented = hole.clone();
                        if ts_layer.roof_1st_layer[roof1_idx].contour.is_counter_clockwise() {
                            hole_reoriented.make_counter_clockwise();
                        } else {
                            hole_reoriented.make_clockwise();
                        }
                        let tmp = union_ex_two(
                            std::slice::from_ref(&ts_layer.roof_1st_layer[roof1_idx].contour),
                            std::slice::from_ref(&hole_reoriented),
                        );
                        if let Some(first) = tmp.into_iter().next() {
                            ts_layer.roof_1st_layer[roof1_idx].contour = first.contour;
                        }
                        // Make sure that 1) roof1 and the object and 2) roof1
                        // and the roof do not intersect. The area cannot be
                        // replaced wholesale because its address was recorded,
                        // so upstream replaces its members one by one.
                        let mut tmp1 = diff_ex(
                            std::slice::from_ref(&ts_layer.roof_1st_layer[roof1_idx]),
                            &collision,
                            ApplySafetyOffset::No,
                        );
                        tmp1 = diff_ex(&tmp1, &ts_layer.roof_areas, ApplySafetyOffset::No);
                        if let Some(first) = tmp1.into_iter().next() {
                            ts_layer.roof_1st_layer[roof1_idx].contour = first.contour;
                            ts_layer.roof_1st_layer[roof1_idx].holes = first.holes;
                        }
                        break;
                    }
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Toolpath helpers, local to TreeSupport.cpp
// ---------------------------------------------------------------------------

/// `fill_expolygon_generate_paths(dst, expolygon, filler, fill_params, role, flow)`,
/// the file-local copy in `TreeSupport.cpp`: it differs from
/// [`super::support_common`]'s by returning the bounding box of the emitted
/// polylines, which `make_perimeter_and_infill` needs.
fn fill_expolygon_generate_paths<'a>(
    dst: &mut ExtrusionEntities,
    expolygon: ExPolygon,
    filler: &mut dyn Fill<'a>,
    fill_params: &FillParams<'a>,
    role: ExtrusionRole,
    flow: &Flow,
) -> BoundingBox {
    let surface = crate::surface::Surface::with_expolygon(crate::surface::SurfaceType::Internal, expolygon);
    // Upstream catches `InfillFailedException` and emits nothing; the Rust
    // fillers do not throw, a failure surfaces as an empty polyline set.
    let polylines = filler.fill_surface(&surface, fill_params);
    let mut fill_bbox = BoundingBox::new();
    if !polylines.is_empty() {
        fill_bbox = polylines[0].bounding_box();
        for polyline in &polylines {
            fill_bbox.merge_bbox(&polyline.bounding_box());
        }
    }
    extrusion_entities_append_paths(
        dst,
        polylines,
        role,
        flow.mm3_per_mm().unwrap_or(0.),
        flow.width(),
        flow.height(),
        true,
    );
    fill_bbox
}

/// `fill_expolygons_generate_paths(dst, expolygons, filler, fill_params, role, flow)`,
/// the file-local copy.
fn fill_expolygons_generate_paths<'a>(
    dst: &mut ExtrusionEntities,
    expolygons: ExPolygons,
    filler: &mut dyn Fill<'a>,
    fill_params: &FillParams<'a>,
    role: ExtrusionRole,
    flow: &Flow,
) -> Vec<BoundingBox> {
    expolygons
        .into_iter()
        .map(|expoly| fill_expolygon_generate_paths(dst, expoly, filler, fill_params, role, flow))
        .collect()
}

/// `_make_loops(loops_entities, support_area, role, wall_count, flow)`: emit
/// `wall_count` concentric loops per island.
///
/// Upstream keeps a `std::list<ExPolygon>` plus a `map<ExPolygon*, int>` of
/// depths, pops the front and inserts the children *at the front*, which makes
/// it a LIFO stack; the same order is reproduced here with a `VecDeque` and
/// `push_front`.
fn make_loops(
    loops_entities: &mut ExtrusionEntities,
    support_area: ExPolygons,
    role: ExtrusionRole,
    wall_count: usize,
    flow: &Flow,
) {
    let mut loops = Polygons::new();
    let mut expoly_list: VecDeque<(ExPolygon, usize)> =
        support_area.into_iter().map(|e| (e, 0usize)).collect();
    if expoly_list.is_empty() {
        return;
    }
    while let Some((front, depth)) = expoly_list.pop_front() {
        loops.extend(expolygon::to_polygons(&front));
        if depth + 1 < wall_count {
            // Shrink and then dilate to prevent overlapping and overflow.
            let spacing = flow.scaled_spacing() as f32;
            let expolys_new = offset2_ex(
                std::slice::from_ref(&front),
                -1.4 * spacing,
                0.4 * spacing,
                crate::clipper_utils::DEFAULT_JOIN_TYPE,
                crate::clipper_utils::DEFAULT_MITER_LIMIT,
            );
            for expoly in expolys_new {
                expoly_list.push_front((expoly, depth + 1));
            }
        }
    }
    extrusion_entities_append_loops(
        loops_entities,
        loops,
        role,
        flow.mm3_per_mm().unwrap_or(0.),
        flow.width(),
        flow.height(),
    );
}

/// The `static_cast<ExtrusionEntityCollection *>(entity)->empty()` of
/// `make_perimeter_and_infill`, read as "does this entity carry any geometry".
fn entity_is_empty(e: &ExtrusionEntity) -> bool {
    match e {
        ExtrusionEntity::Path(p) => p.is_empty(),
        ExtrusionEntity::MultiPath(p) => p.paths.is_empty(),
        ExtrusionEntity::Loop(l) => l.paths.is_empty(),
        ExtrusionEntity::Collection(c) => c.is_empty(),
    }
}

/// `make_perimeter_and_inner_brim(dst, support_area, wall_count, flow, role)`.
fn make_perimeter_and_inner_brim(
    dst: &mut ExtrusionEntities,
    support_area: &ExPolygon,
    wall_count: usize,
    flow: &Flow,
    role: ExtrusionRole,
) {
    let support_area_new = offset_ex_jt(
        std::slice::from_ref(support_area),
        -0.5 * flow.scaled_spacing() as f32,
        JoinType::Square,
        SUPPORT_SURFACES_MITER_LIMIT,
    );
    make_loops(dst, support_area_new, role, wall_count, flow);
}

/// `make_perimeter_and_infill(dst, support_area, wall_count, flow, role, filler_support, support_density, infill_first)`.
///
/// Upstream quirk, preserved as the only *defined* reading: the "drop the empty
/// entities" sweep casts every entity to `ExtrusionEntityCollection*` and calls
/// `empty()` on it, but `fill_expolygons_generate_paths` appended
/// `ExtrusionPath`s. Reading each entity's own emptiness is what the cast was
/// meant to express.
#[allow(clippy::too_many_arguments)]
fn make_perimeter_and_infill<'a>(
    dst: &mut ExtrusionEntities,
    support_area: &ExPolygon,
    wall_count: usize,
    flow: &Flow,
    role: ExtrusionRole,
    filler_support: &mut dyn Fill<'a>,
    support_density: f32,
    infill_first: bool,
) {
    let spacing = flow.scaled_spacing() as f32;
    let mut support_area_new = offset_ex_jt(
        std::slice::from_ref(support_area),
        -0.5 * spacing,
        JoinType::Square,
        SUPPORT_SURFACES_MITER_LIMIT,
    );

    // Draw the infill.
    let fill_params = FillParams {
        density: support_density,
        dont_adjust: true,
        ..Default::default()
    };
    let to_infill = offset_ex_jt(
        std::slice::from_ref(support_area),
        -(wall_count as f32) * spacing,
        JoinType::Square,
        SUPPORT_SURFACES_MITER_LIMIT,
    );
    let fill_boxes = fill_expolygons_generate_paths(dst, to_infill, filler_support, &fill_params, role, flow);

    // A `wall_count` of zero is allowed, which means "only draw infill".
    if wall_count == 0 {
        let angle = filler_support.base().angle as f64;
        for mut fill_bbox in fill_boxes {
            // Extend the bounding box on the x axis.
            if angle.cos() >= angle.sin() {
                fill_bbox.min.x -= scaled(10.);
                fill_bbox.max.x += scaled(10.);
            } else {
                fill_bbox.min.y -= scaled(10.);
                fill_bbox.max.y += scaled(10.);
            }
            let clip = offset_ex(
                std::slice::from_ref(&ExPolygon::from_contour(fill_bbox.polygon())),
                0.5 * flow.scaled_width() as f32,
            );
            support_area_new = diff_ex(&support_area_new, &clip, ApplySafetyOffset::No);
        }
        // Filter out small areas.
        support_area_new
            .retain(|e| !offset_ex(std::slice::from_ref(e), -(flow.scaled_width() as f32)).is_empty());
    }

    {
        // Draw the loops.
        let mut loops_entities = ExtrusionEntities::new();
        make_loops(&mut loops_entities, support_area_new, role, wall_count, flow);
        if infill_first {
            dst.append(&mut loops_entities);
        } else {
            // Loops first.
            loops_entities.append(dst);
            *dst = loops_entities;
        }
    }
    dst.retain(|entity| !entity_is_empty(entity));
    if infill_first {
        // Sort the regions to reduce travel.
        let ordering_points: Points = dst.iter().map(|e| e.first_point()).collect();
        let order = chain_points(&ordering_points, None);
        let mut new_dst = ExtrusionEntities::with_capacity(ordering_points.len());
        let taken = std::mem::take(dst);
        let mut slots: Vec<Option<ExtrusionEntity>> = taken.into_iter().map(Some).collect();
        for i in order {
            if let Some(e) = slots[i].take() {
                new_dst.push(e);
            }
        }
        *dst = new_dst;
    }
}

impl TreeSupport<'_> {
    /// `Print::brim_flow()`, rebuilt from the pieces
    /// [`SupportObjectView`](super::support_material::SupportObjectView)
    /// exposes.
    fn brim_flow(&self, object: &SupportObjectView<'_>) -> Option<Flow> {
        let region = object.regions.first()?;
        let mut width = self.print_config.initial_layer_line_width();
        if width.value <= 0. {
            width = region.config().inner_wall_line_width();
        }
        if width.value <= 0. {
            width = self.object_config.line_width();
        }
        Flow::new_from_config_width(
            crate::flow::FlowRole::Perimeter,
            width,
            nozzle_diameter_at(
                self.print_config,
                (region.config().wall_filament() as i64 - 1) as usize,
            ) as f32,
            self.print_config.initial_layer_print_height() as f32,
        )
        .ok()
    }

    // -----------------------------------------------------------------------
    // generate_toolpaths
    // -----------------------------------------------------------------------

    /// `TreeSupport::generate_toolpaths()`: turn the areas `draw_circles`
    /// produced into extrusions — the raft, then per layer the roof, the
    /// roof-1st-layer, the floor and the base.
    ///
    /// # Deviations
    ///
    /// * Upstream shares one `filler_interface` / `filler_Roof1stLayer` across
    ///   the `tbb::parallel_for` and mutates their `spacing`, `angle` and
    ///   `layer_id` from every worker. A fresh filler is built per layer here;
    ///   every field the shared ones carry is (re)assigned before use on every
    ///   layer, so the result is the same and no longer depends on the thread
    ///   schedule.
    /// * The lightning-infill block is not ported; see the module doc. The
    ///   branch walls that surround it are, so a `support_base_pattern =
    ///   lightning` support comes out as walls with no infill rather than as
    ///   nothing.
    pub fn generate_toolpaths(&mut self, object: &SupportObjectView<'_>) {
        let object_config = self.object_config;
        let mut support_extrusion_width = self.support_params.support_extrusion_width;
        let nozzle_diameter = nozzle_diameter_at(
            self.print_config,
            (object_config.support_filament() as i64 - 1) as usize,
        );
        let wall_count = object_config.tree_support_wall_count().max(0) as usize;

        // Check if set to zero, use the default if so.
        if support_extrusion_width <= 0.0 {
            support_extrusion_width =
                Flow::auto_extrusion_width(crate::flow::FlowRole::SupportMaterial, nozzle_diameter as f32)
                    as f64;
        }

        // coconut: use the same intensity settings as `SupportMaterial.cpp`.
        let Ok(m_support_material_interface_flow) = support_material_interface_flow(
            self.print_config,
            object_config,
            self.slicing_params.layer_height as f32,
        ) else {
            return;
        };
        let interface_spacing =
            object_config.support_interface_spacing() + m_support_material_interface_flow.spacing() as f64;
        let bottom_interface_spacing = object_config.support_bottom_interface_spacing()
            + m_support_material_interface_flow.spacing() as f64;
        let interface_density =
            1f64.min(m_support_material_interface_flow.spacing() as f64 / interface_spacing);
        let bottom_interface_density =
            1f64.min(m_support_material_interface_flow.spacing() as f64 / bottom_interface_spacing);

        if self.support_layers.is_empty() {
            return;
        }

        // Calculate the fill areas for the raft layers.
        let mut raft_areas = ExPolygons::new();
        if !object.layers.is_empty() {
            for expoly in &object.layers[0].lslices {
                raft_areas.push(expoly.clone());
            }
        }
        let raft_layers = self.raft_layers;
        if self.support_layers.len() > raft_layers {
            let ts_layer = &self.support_layers[raft_layers];
            raft_areas.extend(ts_layer.floor_areas.iter().cloned());
            raft_areas.extend(ts_layer.roof_areas.iter().cloned());
            raft_areas.extend(ts_layer.base_areas.iter().cloned());
        }
        raft_areas = offset_ex(
            &raft_areas,
            scale_(object_config.raft_first_layer_expansion()) as f32,
        );

        let mut layer_nr = 0usize;
        while layer_nr < self.slicing_params.base_raft_layers && layer_nr < self.support_layers.len() {
            let height = self.support_layers[layer_nr].layer.height;
            let expand_offset = if layer_nr == 0 {
                object_config.raft_first_layer_expansion()
            } else {
                0.
            };
            let mut raft_areas1 = offset_ex(&raft_areas, scale_(expand_offset) as f32);
            let Ok(support_flow) = Flow::new(
                support_extrusion_width as f32,
                height as f32,
                nozzle_diameter as f32,
            ) else {
                layer_nr += 1;
                continue;
            };
            let Some(mut filler_raft) = new_from_type(InfillPattern::Rectilinear) else {
                layer_nr += 1;
                continue;
            };
            filler_raft.base_mut().angle = if layer_nr == 0 { (PI / 2.) as f32 } else { 0. };
            filler_raft.base_mut().spacing = support_flow.spacing() as f64;

            let raft_density = 1f64.min(
                support_flow.spacing() as f64
                    / (object_config.support_base_pattern_spacing() + support_flow.spacing() as f64),
            );
            let fill_params = FillParams {
                density: if layer_nr == 0 {
                    (object_config.raft_first_layer_density() * 0.01) as f32
                } else {
                    raft_density as f32
                },
                dont_adjust: true,
                ..Default::default()
            };

            let mut entities = ExtrusionEntities::new();
            // Wall of the first raft layer.
            if layer_nr == 0 {
                extrusion_entities_append_loops(
                    &mut entities,
                    to_polygons_expolygons(&raft_areas1),
                    ExtrusionRole::SupportMaterial,
                    support_flow.mm3_per_mm().unwrap_or(0.),
                    support_flow.width(),
                    support_flow.height(),
                );
                raft_areas1 = offset_ex(&raft_areas1, -support_flow.scaled_spacing() as f32 / 2.);
            }
            fill_expolygons_generate_paths(
                &mut entities,
                raft_areas1,
                filler_raft.as_mut(),
                &fill_params,
                ExtrusionRole::SupportMaterial,
                &support_flow,
            );
            self.support_layers[layer_nr]
                .support_fills
                .entities
                .append(&mut entities);
            layer_nr += 1;
        }

        // Subtract the non-raft support bases, otherwise support base would sit
        // on top of the raft interfaces, which is not stable.
        let mut first_non_raft_base = ExPolygons::new();
        if let Some(first_non_raft_layer) = self.support_layers.get(raft_layers) {
            for area_group in &first_non_raft_layer.area_groups {
                if area_group.area_type == SupportAreaType::Base {
                    first_non_raft_base.push(first_non_raft_layer.base_areas[area_group.area_idx].clone());
                }
            }
        }
        first_non_raft_base = offset_ex(&first_non_raft_base, support_extrusion_width as f32);
        let raft_base_areas = intersection_ex(&raft_areas, &first_non_raft_base, ApplySafetyOffset::No);
        let raft_interface_areas = diff_ex(&raft_areas, &raft_base_areas, ApplySafetyOffset::No);

        // Raft interfaces.
        while layer_nr < self.slicing_params.base_raft_layers + self.slicing_params.interface_raft_layers
            && layer_nr < self.support_layers.len()
        {
            let height = self.support_layers[layer_nr].layer.height;
            let Ok(support_flow) = Flow::new(
                support_extrusion_width as f32,
                height as f32,
                nozzle_diameter as f32,
            ) else {
                layer_nr += 1;
                continue;
            };
            let Some(mut filler_interface) = new_from_type(InfillPattern::Rectilinear) else {
                layer_nr += 1;
                continue;
            };
            // The interface should be perpendicular to the base.
            filler_interface.base_mut().angle = (PI / 2.) as f32;
            filler_interface.base_mut().spacing = support_flow.spacing() as f64;

            let mut entities = ExtrusionEntities::new();
            let mut fill_params = FillParams {
                density: interface_density as f32,
                dont_adjust: true,
                ..Default::default()
            };
            fill_expolygons_generate_paths(
                &mut entities,
                raft_interface_areas.clone(),
                filler_interface.as_mut(),
                &fill_params,
                ExtrusionRole::SupportMaterialInterface,
                &support_flow,
            );
            fill_params.density = (object_config.raft_first_layer_density() * 0.01) as f32;
            fill_expolygons_generate_paths(
                &mut entities,
                raft_base_areas.clone(),
                filler_interface.as_mut(),
                &fill_params,
                ExtrusionRole::SupportMaterial,
                &support_flow,
            );
            self.support_layers[layer_nr]
                .support_fills
                .entities
                .append(&mut entities);
            layer_nr += 1;
        }

        // Layers between the raft and the object.
        while layer_nr < raft_layers && layer_nr < self.support_layers.len() {
            let height = self.support_layers[layer_nr].layer.height;
            let Ok(support_flow) = Flow::new(
                support_extrusion_width as f32,
                height as f32,
                nozzle_diameter as f32,
            ) else {
                layer_nr += 1;
                continue;
            };
            let Some(mut filler_raft) = new_from_type(InfillPattern::Rectilinear) else {
                layer_nr += 1;
                continue;
            };
            filler_raft.base_mut().angle = (PI / 2.) as f32;
            filler_raft.base_mut().spacing = support_flow.spacing() as f64;
            let mut entities = ExtrusionEntities::new();
            for poly in &first_non_raft_base {
                make_perimeter_and_infill(
                    &mut entities,
                    poly,
                    1usize.min(wall_count),
                    &support_flow,
                    ExtrusionRole::SupportMaterial,
                    filler_raft.as_mut(),
                    interface_density as f32,
                    false,
                );
            }
            self.support_layers[layer_nr]
                .support_fills
                .entities
                .append(&mut entities);
            layer_nr += 1;
        }

        if self.support_layers.len() <= raft_layers {
            return;
        }

        let bbox_object = BoundingBox::from_min_max(
            Point::new(-scaled(1.), -scaled(1.)),
            Point::new(scaled(1.), scaled(1.)),
        );
        let contact_fill_pattern = self.support_params.contact_fill_pattern;
        let base_fill_pattern = self.support_params.base_fill_pattern;
        let interface_angle = (object_config.support_angle() + 90.) * PI / 180.;
        let base_angle = object_config.support_angle() * PI / 180.;
        let support_interface_pattern = object_config.support_interface_pattern();
        let with_infill = self.with_infill;
        let support_base_pattern = object_config.support_base_pattern();
        let support_params = self.support_params.clone();
        let brim_flow = self.brim_flow(object);
        let print_config = self.print_config;
        let slicing_layer_height = self.slicing_params.layer_height;
        let raft_first_layer_density = object_config.raft_first_layer_density();
        let support_base_pattern_spacing = object_config.support_base_pattern_spacing();

        // Generate the tree support toolpaths.
        self.support_layers[raft_layers..]
            .par_iter_mut()
            .enumerate()
            .for_each(|(offset_idx, ts_layer)| {
                let layer_id = offset_idx + raft_layers;
                let height = ts_layer.layer.height;
                let Ok(support_flow) = Flow::new(
                    support_extrusion_width as f32,
                    height as f32,
                    nozzle_diameter as f32,
                ) else {
                    return;
                };
                // Update the flow using the real support layer height.
                let Ok(interface_flow) =
                    support_material_interface_flow(print_config, object_config, height as f32)
                else {
                    return;
                };
                let _ = slicing_layer_height;
                let support_spacing = support_base_pattern_spacing + support_flow.spacing() as f64;
                let support_density = 1f64.min(support_flow.spacing() as f64 / support_spacing);
                ts_layer.support_fills.no_sort = false;

                let mut filler_interface = new_from_type(contact_fill_pattern);
                let mut filler_roof_1st_layer = new_from_type(InfillPattern::Rectilinear);
                if let Some(f) = filler_interface.as_mut() {
                    f.base_mut().set_bounding_box(&bbox_object);
                    f.base_mut().angle = interface_angle as f32;
                }
                if let Some(f) = filler_roof_1st_layer.as_mut() {
                    f.base_mut().set_bounding_box(&bbox_object);
                    f.base_mut().angle = interface_angle as f32;
                }

                let area_groups = ts_layer.area_groups.clone();
                let mut entities = ExtrusionEntities::new();
                for area_group in &area_groups {
                    let poly = match area_group.area_type {
                        SupportAreaType::Base => ts_layer.base_areas[area_group.area_idx].clone(),
                        SupportAreaType::Roof => ts_layer.roof_areas[area_group.area_idx].clone(),
                        SupportAreaType::Floor => ts_layer.floor_areas[area_group.area_idx].clone(),
                        SupportAreaType::Roof1stLayer => ts_layer.roof_1st_layer[area_group.area_idx].clone(),
                    };
                    let mut polys = ExPolygons::new();
                    let mut fill_params = FillParams::default();
                    if area_group.area_type != SupportAreaType::Base {
                        // Interface.
                        if layer_id == 0 {
                            let flow = if raft_layers == 0 {
                                brim_flow.unwrap_or(support_flow)
                            } else {
                                support_flow
                            };
                            make_perimeter_and_inner_brim(
                                &mut entities,
                                &poly,
                                wall_count,
                                &flow,
                                if area_group.area_type == SupportAreaType::Roof {
                                    ExtrusionRole::SupportMaterialInterface
                                } else {
                                    ExtrusionRole::SupportMaterial
                                },
                            );
                            polys = offset_ex(std::slice::from_ref(&poly), -flow.scaled_spacing() as f32);
                        } else if area_group.area_type == SupportAreaType::Roof1stLayer {
                            polys = offset_ex(
                                std::slice::from_ref(&poly),
                                0.5 * support_flow.scaled_width() as f32,
                            );
                        } else {
                            polys.push(poly.clone());
                        }
                        fill_params.density = interface_density as f32;
                        fill_params.dont_adjust = true;
                    }

                    match area_group.area_type {
                        SupportAreaType::Roof1stLayer => {
                            fill_params.density = interface_density as f32;
                            let Some(f) = filler_roof_1st_layer.as_mut() else {
                                continue;
                            };
                            // Note: spacing means the separation between two
                            // lines as if they were tightly extruded.
                            f.base_mut().spacing = interface_flow.spacing() as f64;
                            // Generate a perimeter first to support the
                            // interface better.
                            let mut temp = ExtrusionEntityCollection::default();
                            make_perimeter_and_infill(
                                &mut temp.entities,
                                &poly,
                                1,
                                &interface_flow,
                                ExtrusionRole::SupportMaterial,
                                f.as_mut(),
                                interface_density as f32,
                                false,
                            );
                            // Make sure the loops come first.
                            temp.no_sort = true;
                            if !temp.entities.is_empty() {
                                entities.push(ExtrusionEntity::Collection(temp));
                            }
                        }
                        SupportAreaType::Floor => {
                            fill_params.density = bottom_interface_density as f32;
                            let Some(f) = filler_interface.as_mut() else {
                                continue;
                            };
                            f.base_mut().spacing = interface_flow.spacing() as f64;
                            fill_expolygons_generate_paths(
                                &mut entities,
                                polys,
                                f.as_mut(),
                                &fill_params,
                                ExtrusionRole::SupportMaterialInterface,
                                &interface_flow,
                            );
                        }
                        SupportAreaType::Roof => {
                            fill_params.density = interface_density as f32;
                            let Some(f) = filler_interface.as_mut() else {
                                continue;
                            };
                            f.base_mut().spacing = interface_flow.spacing() as f64;
                            if support_interface_pattern == SupportMaterialInterfacePattern::Grid {
                                f.base_mut().angle = base_angle as f32;
                                fill_params.dont_sort = true;
                            }
                            if support_interface_pattern
                                == SupportMaterialInterfacePattern::RectilinearInterlaced
                            {
                                f.base_mut().layer_id = area_group.interface_id.max(0) as usize;
                            }
                            fill_expolygons_generate_paths(
                                &mut entities,
                                polys,
                                f.as_mut(),
                                &fill_params,
                                ExtrusionRole::SupportMaterialInterface,
                                &interface_flow,
                            );
                        }
                        SupportAreaType::Base => {
                            let flow = if layer_id == 0 && raft_layers == 0 {
                                brim_flow.unwrap_or(support_flow)
                            } else {
                                support_flow
                            };
                            let mut need_infill = with_infill;
                            if support_base_pattern == SupportMaterialPattern::Default {
                                need_infill &= area_group.need_infill;
                            }
                            let pattern = if layer_id == 0 {
                                InfillPattern::Concentric
                            } else {
                                base_fill_pattern
                            };
                            let Some(mut filler_support) = new_from_type(pattern) else {
                                continue;
                            };
                            filler_support.base_mut().set_bounding_box(&bbox_object);
                            // A constant spacing to align the support infill
                            // lines.
                            filler_support.base_mut().spacing = support_spacing * support_density;
                            filler_support.base_mut().angle = base_angle as f32;

                            let loops = expolygon::to_polygons(&poly);
                            if layer_id == 0 {
                                let density = (raft_first_layer_density * 0.01) as f32;
                                fill_expolygons_with_sheath_generate_paths(
                                    &mut entities,
                                    &loops,
                                    filler_support.as_mut(),
                                    density,
                                    ExtrusionRole::SupportMaterial,
                                    &flow,
                                    &support_params,
                                    true,
                                    false,
                                );
                            } else if need_infill && base_fill_pattern != InfillPattern::Lightning {
                                // Allow infill-only mode if the support is thick
                                // enough (so `min_wall_count` is 0), otherwise at
                                // least one wall must be drawn. Extra walls are
                                // not needed when there is infill; they would
                                // overlap it.
                                let min_wall_count = if offset(
                                    std::slice::from_ref(&poly),
                                    -scale_(support_spacing * 1.5) as f32,
                                )
                                .is_empty()
                                {
                                    1usize
                                } else {
                                    0usize
                                };
                                make_perimeter_and_infill(
                                    &mut entities,
                                    &poly,
                                    min_wall_count.max(wall_count),
                                    &flow,
                                    ExtrusionRole::SupportMaterial,
                                    filler_support.as_mut(),
                                    support_density as f32,
                                    true,
                                );
                            } else {
                                let mut sp = support_params.clone();
                                if area_group.need_extra_wall && object_config.tree_support_wall_count() == 0
                                {
                                    sp.tree_branch_diameter_double_wall_area_scaled = 0.1;
                                }
                                tree_supports_generate_paths(&mut entities, &loops, &flow, &sp);
                            }
                        }
                    }
                }
                ts_layer.support_fills.entities.append(&mut entities);

                // Sort the extrusions to reduce travel, and make sure the walls
                // go before the infills.
                if !ts_layer.support_fills.no_sort {
                    chain_and_reorder_extrusion_entities(&mut ts_layer.support_fills.entities, None);
                }
            });
    }

    // -----------------------------------------------------------------------
    // generate
    // -----------------------------------------------------------------------

    /// `TreeSupport::generate()`, minus the `smsTreeOrganic` early return: the
    /// caller dispatches organic to [`super::tree_support_3d`] before
    /// constructing this generator.
    pub fn generate(&mut self, object: &mut SupportObjectView<'_>, object_bounding_box: &BoundingBox) {
        if !self.object_config.support_type().is_tree() {
            return;
        }

        // Generate the overhang areas.
        self.detect_overhangs(object, false);

        self.create_tree_support_layers();
        self.alloc_tree_support_data(object);
        self.ts_data.is_slim = self.is_slim;

        self.generate_contact_points(object, object_bounding_box);

        let layer_heights = self.plan_layer_heights(object);
        self.ts_data.layer_heights = layer_heights.clone();

        // Drop the nodes to the lower layers.
        self.drop_nodes(&layer_heights);
        self.smooth_nodes();

        // Generate the support areas.
        self.draw_circles(object);

        self.generate_toolpaths(object);
    }
}

// ---------------------------------------------------------------------------
// Entry points
// ---------------------------------------------------------------------------

/// What [`generate_tree_support`] produces; the same shape as
/// [`super::tree_support_3d::TreeSupportOutput`].
pub struct TreeSupportOutput {
    /// The `SupportLayer`s to install into `PrintObject::support_layers`.
    pub support_layers: Vec<SupportLayer>,
    /// The node arena, kept for inspection and tests.
    pub nodes: SupportNodeStorage,
    /// The final per-layer node graph, kept for inspection and tests.
    pub contact_nodes: Vec<Vec<SupportNodeId>>,
    /// The collision / avoidance caches and the planned layer ladder.
    pub ts_data: TreeSupportData,
}

/// `m_machine_border`: the printable area, translated into the object's
/// coordinate frame.
///
/// Upstream builds it as
///
/// ```text
/// m_machine_border.contour = get_bed_shape_with_excluded_area(print_config);
/// m_machine_border.translate(scaled(plate_origin.xy()) - instances().front().shift);
/// ```
///
/// `bed_exclude_area` and the plate origin are multi-plate GUI state that this
/// port does not carry, so only the printable area and the instance shift are
/// applied. The instance shift is what maps bed coordinates onto the centred
/// object coordinates the layers live in, so it must not be omitted.
pub fn machine_border(print_config: &PrintConfig, instance_shift: Point) -> ExPolygon {
    let mut border = ExPolygon::from_contour(Polygon::new_scale(print_config.printable_area()));
    border.translate(Point::new(0, 0) - instance_shift);
    border
}

/// Everything [`generate_tree_support`] needs that
/// [`SupportObjectView`](super::support_material::SupportObjectView) does not
/// carry.
pub struct TreeSupportEnvironment {
    /// [`machine_border`].
    pub machine_border: ExPolygon,
    /// `PrintObject::bounding_box()`.
    pub object_bounding_box: BoundingBox,
}

/// The BBS non-organic tree support generator: the entry point
/// `Print::object_generate_support_material` must call for an object whose
/// `support_type` is a tree style and whose `support_style` resolves to
/// `TreeSlim`, `TreeStrong` or `TreeHybrid`.
///
/// `TreeOrganic` is handled by
/// [`super::tree_support_3d::generate_tree_support_3d`]; upstream's
/// `TreeSupport::generate()` dispatches between the two, and the caller does it
/// here because the organic path needs no [`TreeSupportEnvironment`].
pub fn generate_tree_support(
    object: &mut SupportObjectView<'_>,
    support_params: &SupportParameters,
    env: &TreeSupportEnvironment,
) -> TreeSupportOutput {
    let mut ts = TreeSupport::new(object, support_params, env.machine_border.clone());
    ts.generate(object, &env.object_bounding_box);
    TreeSupportOutput {
        support_layers: std::mem::take(&mut ts.support_layers),
        nodes: std::mem::take(&mut ts.nodes),
        contact_nodes: std::mem::take(&mut ts.contact_nodes),
        ts_data: std::mem::take(&mut ts.ts_data),
    }
}

/// `Slic3r::SupportNecessaryType`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SupportNecessaryType {
    /// `NoNeedSupp`.
    NoNeedSupport,
    /// `SharpTail`.
    SharpTail,
    /// `Cantilever`.
    Cantilever,
    /// `LargeOverhang`: declared upstream, never returned by
    /// `is_support_necessary`.
    LargeOverhang,
}

/// `PrintObject::is_support_necessary()`: run the BBS detection with the support
/// type forced to `stTreeAuto` so that every feature detector is active, and
/// report why support would be needed.
///
/// Upstream clears the object's support layers afterwards; the layers this
/// creates are local to the temporary generator here, so there is nothing to
/// clear.
pub fn is_support_necessary(
    object: &mut SupportObjectView<'_>,
    support_params: &SupportParameters,
    env: &TreeSupportEnvironment,
) -> SupportNecessaryType {
    let cantilever_dist_thresh = scale_(6.);
    let mut ts = TreeSupport::new(object, support_params, env.machine_border.clone());
    // The support type must be set to `tree(auto)` to fully utilise the power
    // of the feature detection.
    ts.support_type = SupportType::TreeAuto;
    ts.detect_overhangs(object, true);
    if ts.has_sharp_tails {
        SupportNecessaryType::SharpTail
    } else if ts.has_cantilever && ts.max_cantilever_dist > cantilever_dist_thresh {
        SupportNecessaryType::Cantilever
    } else {
        SupportNecessaryType::NoNeedSupport
    }
}

/// The BBS "smart overhang detection" that `generate_support_areas` uses in its
/// live `#if 1` branch, packaged for [`super::tree_support_3d`].
///
/// Runs [`TreeSupport::detect_overhangs`] and returns one `Polygons` per
/// **object** layer — the caller shifts them into the raft-indexed layout the
/// 3D generator expects. Sharp-tail overhangs are dilated by 0.2 mm, exactly as
/// upstream does when it copies `Layer::loverhangs` into `overhangs`.
///
/// The vertical-enforcer circles upstream appends after that copy
/// (`TreeSupport3D.cpp:3405-3419`) are produced too, from
/// [`SupportObjectView::vertical_enforcer_points`]. Upstream's radius / segment
/// count is an upstream quirk preserved here: `make_circle(scale_(0.5),
/// SUPPORT_TREE_CIRCLE_RESOLUTION)` passes the *resolution* constant `25` as
/// `make_circle`'s `error` parameter (`Polygon.cpp:740`), which is in scaled
/// units, so the circle gets `ceil(2*pi / (2*acos(1 - 25/500000)))` = **315**
/// segments rather than 25.
///
/// The machine border is irrelevant to overhang detection, so a temporary
/// generator with an empty one is enough.
pub fn detect_overhangs_for_organic(
    object: &mut SupportObjectView<'_>,
    support_params: &SupportParameters,
) -> Vec<Polygons> {
    let mut ts = TreeSupport::new(object, support_params, ExPolygon::new());
    ts.detect_overhangs(object, false);
    let mut out: Vec<Polygons> = Vec::with_capacity(object.layers.len());
    for (layer_nr, layer) in object.layers.iter().enumerate() {
        let mut acc = Polygons::new();
        for (i, expoly) in layer.loverhangs.iter().enumerate() {
            let mut polys = expolygon::to_polygons(expoly);
            let is_sharp_tail = ts
                .overhang_types
                .get(layer_nr)
                .and_then(|v| v.get(i).copied())
                .is_some_and(|t| t == OverhangType::SharpTail);
            if is_sharp_tail {
                polys = offset(&polys, scale_(0.2) as f32);
            }
            acc.extend(polys);
        }
        out.push(acc);
    }

    // Add vertical enforcer points (`TreeSupport3D.cpp:3405-3419`). Upstream
    // writes into `overhangs[layer_nr + num_raft_layers]`; this function is
    // indexed by object layer, so the raft shift belongs to the caller and the
    // index is `layer_nr`.
    let zs = zs_from_layers(object.layers);
    let base_circle = crate::polygon::make_circle(scale_(0.5), SUPPORT_TREE_CIRCLE_RESOLUTION as f64);
    for &(pt, _normal) in &object.vertical_enforcer_points {
        // `std::lower_bound(zs.begin(), zs.end(), pt.z())`. The normal is read
        // and unused here, exactly as upstream ("normal seems useless").
        let layer_nr = zs.partition_point(|&z| z < pt.z);
        if layer_nr != zs.len() && layer_nr > 0 && layer_nr < object.layer_count() {
            let mut circle = base_circle.clone();
            circle.translate(Point::new(pt.x as CoordT, pt.y as CoordT));
            out[layer_nr].push(circle);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::libslic3r::scaled;

    /// `normal(pt, scale)` computes the length in *millimetres* and scales it
    /// back up, and returns `pt` untouched — not a zero vector — when that
    /// length is below `SCALED_EPSILON` (100 scaled units).
    #[test]
    fn normal_returns_short_vectors_unchanged() {
        // The re-scaled length of (50 000, 0) is 50 000, well above the
        // threshold, so it is rescaled to the requested length.
        assert_eq!(normal(Point::new(50_000, 0), 1000.0), Point::new(1000, 0));
        // A vector whose re-scaled length is below 100 comes back unchanged
        // rather than zeroed.
        let tiny = Point::new(50, 0);
        assert_eq!(normal(tiny, 1000.0), tiny);
        // Just above the threshold the vector is rescaled again. Exactly *at*
        // 100 the re-scaled length lands a few ULP below it (`scale_(sqrt(..))`
        // is not exact), so the boundary itself is deliberately not asserted.
        assert_eq!(normal(Point::new(200, 0), 1000.0), Point::new(1000, 0));
    }

    /// `libnest2d::EdgeCache` walks the ring as an *open* polyline, so the
    /// closing edge from the last point back to the first is not part of the
    /// arc-length parameterisation: `coords(1.0)` is the last vertex, not the
    /// first, and the circumference of a square is three sides, not four.
    #[test]
    fn edge_cache_leaves_the_closing_edge_out() {
        let square = Polygon::from_points(vec![
            Point::new(0, 0),
            Point::new(scaled(10.), 0),
            Point::new(scaled(10.), scaled(10.)),
            Point::new(0, scaled(10.)),
        ]);
        let cache = EdgeCache::new(&ExPolygon::from_contour(square));
        assert!((cache.circumference() - scaled(30.) as f64).abs() < 1.0);
        assert_eq!(cache.coords(0.0), Point::new(0, 0));
        assert_eq!(cache.coords(1.0), Point::new(0, scaled(10.)));
        assert_eq!(cache.hole_count(), 0);
    }

    /// The `movement` preamble of `drop_nodes` reads `movement` before it is
    /// ever written, so the `is_strong` test `movement.dot(x) >= 0.2` is
    /// `0 >= 0.2`, i.e. always false. The branch therefore degenerates to
    /// "is the neighbour direction zero", and every value it produces is
    /// overwritten three lines later.
    #[test]
    fn the_movement_preamble_of_drop_nodes_is_dead() {
        let zero = Point::new(0, 0);
        for v in [
            Point::new(1, 0),
            Point::new(-1000, 7),
            Point::new(0, scaled(100.)),
            zero,
        ] {
            assert!(
                (zero.dot(v) as f64) < 0.2,
                "the default-constructed movement must never satisfy the dot test"
            );
        }
    }

    /// `TreeSupportData::ceil_radius` rounds *up* to a multiple of the sample
    /// resolution, and leaves an exact multiple alone — the `remains > EPSILON`
    /// guard, not `remains > 0`.
    #[test]
    fn ceil_radius_rounds_up_to_the_sample_resolution() {
        let ts = TreeSupportData {
            radius_sample_resolution: 0.2,
            ..Default::default()
        };
        assert_eq!(ts.ceil_radius(0.0), 0.0);
        assert!((ts.ceil_radius(0.2) - 0.2).abs() < 1e-12);
        assert!((ts.ceil_radius(0.25) - 0.4).abs() < 1e-12);
        // `remains` is 1e-7 here, below EPSILON, so nothing is added.
        assert!((ts.ceil_radius(0.4000001) - 0.4000001).abs() < 1e-12);
    }

    /// The `SupportNode(...)` constructor inherits the type, the overhang, the
    /// sharp-tail flag and the skin direction from its parent, derives
    /// `dist_mm_to_top` and `radius` when they are left at zero, and re-parents
    /// every one of the parent's merged neighbours onto the new node.
    #[test]
    fn a_child_node_inherits_from_its_parent() {
        let mut arena = SupportNodeStorage::new();
        arena.diameter_angle_scale_factor = 0.5;
        let a = arena.create_node(Point::new(0, 0), 0, 3, 2, true, None, 1.0, 0.2, 1.0, 2.0);
        arena[a].node_type = TreeNodeType::Polygon;
        arena[a].is_sharp_tail = true;
        arena[a].skin_direction = Point::new(7, 9);
        let merged = arena.create_node(Point::new(5, 5), 0, 3, 0, true, None, 1.0, 0.2, 0., 0.);
        arena[a].merged_neighbours.push_back(merged);

        let b = arena.create_node(
            Point::new(scaled(1.), 0),
            1,
            2,
            1,
            true,
            Some(a),
            0.8,
            0.2,
            0.,
            0.,
        );
        assert_eq!(arena[b].node_type, TreeNodeType::Polygon);
        assert!(arena[b].is_sharp_tail);
        assert_eq!(arena[b].skin_direction, Point::new(7, 9));
        // `dist_mm_to_top` = parent.dist_mm_to_top + parent.height.
        assert!((arena[b].dist_mm_to_top - 1.2).abs() < 1e-12);
        // `radius` = parent.radius + delta * diameter_angle_scale_factor.
        assert!((arena[b].radius - (2.0 + 0.2 * 0.5)).abs() < 1e-12);
        // The parent and every merged neighbour now point at the child.
        assert_eq!(arena[a].child, Some(b));
        assert_eq!(arena[merged].child, Some(b));
        assert_eq!(arena[b].parents, vec![a, merged]);
        // `create_node` records the movement from the parent.
        assert_eq!(arena[b].movement, Point::new(scaled(1.), 0));
    }

    /// `avoid_object_remove_extra_small_parts` keeps only the largest island of
    /// the difference, and the `float` accumulator plus the strict `>` mean the
    /// *first* island of the maximum area wins.
    #[test]
    fn avoid_object_keeps_only_the_largest_island() {
        // A 20 mm bar split into a 12 mm and a 4 mm piece by a central cut.
        let bar = ExPolygon::from_contour(Polygon::from_points(vec![
            Point::new(0, 0),
            Point::new(scaled(20.), 0),
            Point::new(scaled(20.), scaled(2.)),
            Point::new(0, scaled(2.)),
        ]));
        let cut = ExPolygon::from_contour(Polygon::from_points(vec![
            Point::new(scaled(12.), -scaled(1.)),
            Point::new(scaled(16.), -scaled(1.)),
            Point::new(scaled(16.), scaled(3.)),
            Point::new(scaled(12.), scaled(3.)),
        ]));
        let out = avoid_object_remove_extra_small_parts(&bar, std::slice::from_ref(&cut));
        assert_eq!(out.len(), 1, "only the largest island survives");
        let bbox = expolygon::get_extents(&out[0]);
        assert!(
            (bbox.size().x - scaled(12.)).abs() < scaled(0.01),
            "the 12 mm piece must be the survivor, got {} mm",
            unscale_(bbox.size().x as f64)
        );
        // An empty input produces nothing rather than panicking.
        assert!(avoid_object_remove_extra_small_parts(&ExPolygon::new(), &[]).is_empty());
    }

    /// `move_inside_expolys` reports a point that is already deep inside as
    /// "moved" (it returns `true`) while leaving it exactly where it was: the
    /// `is_already_on_correct_side_of_boundary` branch only writes `from` when
    /// `bestDist2 < distance * distance`.
    #[test]
    fn move_inside_expolys_reports_a_deep_inside_point_as_moved() {
        let square = vec![ExPolygon::from_contour(Polygon::from_points(vec![
            Point::new(0, 0),
            Point::new(scaled(20.), 0),
            Point::new(scaled(20.), scaled(20.)),
            Point::new(0, scaled(20.)),
        ]))];
        // The centre is 10 mm from every edge; asking to move it 1 mm inside
        // leaves it alone but still returns true.
        let mut centre = Point::new(scaled(10.), scaled(10.));
        let moved = move_inside_expolys(&square, &mut centre, 1.0, 1.0);
        assert!(moved, "a deep-inside point is reported as moved");
        assert_eq!(centre, Point::new(scaled(10.), scaled(10.)));
    }
}
