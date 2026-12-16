//! Port of libslic3r/Support/TreeModelVolumes.{hpp,cpp} (OrcaSlicer v2.3.2):
//! the collision / avoidance / placeable-area caches the tree generators query.
//!
//! Upstream header:
//!
//! > Tree supports by Thomas Rahm, loosely based on Tree Supports by CuraEngine.
//! > Original CuraEngine copyright: Copyright (c) 2021 Ultimaker B.V.
//! > CuraEngine is released under the terms of the AGPLv3 or higher.
//!
//! # Ownership and concurrency
//!
//! Upstream's caches are guarded by a `std::mutex` and filled from inside
//! `tbb::parallel_for` bodies that also *read* the same caches through the
//! `const` getters, which lazily fill them via `const_cast`. That aliasing is
//! not expressible in safe Rust, so the getters here take `&mut self` and the
//! computation loops are sequential. Every loop that upstream parallelizes is
//! marked; none of them changes its result with the iteration order, because
//! each writes a distinct `(radius, layer)` slot.
//!
//! # Not ported
//!
//! * `SLIC3R_TREESUPPORTS_PROGRESS` progress reporting.
//! * The `#if 0` multi-mesh grouping in the constructor (upstream compiles the
//!   single-`PrintObject` branch) and the `#if 0` SVG cache dumps.
//! * `RadiusLayerPolygonCache::sorted()` — debugging only.

use std::collections::BTreeMap;

use slic3r_clipper::JoinType;

use crate::clipper_utils::{
    diff, expand_jt, intersection, offset_jt, polygons_simplify, shrink_jt, union_, ApplySafetyOffset,
};
use crate::libslic3r::{scale_, scaled, CoordT, EPSILON};
use crate::polygon::{polygons_append, Polygon, Polygons};

use super::tree_support_common::{LayerIndex, TreeSupportSettings, POLYGONS_STRICTLY_SIMPLE};

/// `SUPPORT_TREE_EXPONENTIAL_FACTOR`.
pub const SUPPORT_TREE_EXPONENTIAL_FACTOR: f64 = 1.5;

/// `SUPPORT_TREE_EXPONENTIAL_THRESHOLD`.
#[inline]
pub fn support_tree_exponential_threshold() -> CoordT {
    scaled(1. * SUPPORT_TREE_EXPONENTIAL_FACTOR)
}

/// `SUPPORT_TREE_COLLISION_RESOLUTION`.
#[inline]
pub fn support_tree_collision_resolution() -> CoordT {
    scaled(0.5)
}

/// `SUPPORT_TREE_AVOID_SUPPORT_BLOCKER`.
pub const SUPPORT_TREE_AVOID_SUPPORT_BLOCKER: bool = true;

/// `enum class AvoidanceType`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[repr(i8)]
pub enum AvoidanceType {
    Slow = 0,
    FastSafe = 1,
    Fast = 2,
}

impl AvoidanceType {
    /// `AvoidanceType::Count`.
    pub const COUNT: usize = 3;

    fn from_index(i: usize) -> Self {
        match i % Self::COUNT {
            0 => AvoidanceType::Slow,
            1 => AvoidanceType::FastSafe,
            _ => AvoidanceType::Fast,
        }
    }
}

/// `calculateMachineBorderCollision(machine_border)`.
///
/// Upstream FIXME, preserved: the machine border is currently ignored — the live
/// branch of the `#if 1` returns an empty polygon set, so tree support legs may
/// collide with the print bed boundary. The disabled branch offsets the border
/// by 1 m, which easily overflows a 32-bit coordinate.
pub fn calculate_machine_border_collision(_machine_border: Polygon) -> Polygons {
    Polygons::new()
}

/// `round_up_divide(dividend, divisor)`.
#[inline]
fn round_up_divide(dividend: CoordT, divisor: CoordT) -> CoordT {
    debug_assert!(divisor > 0);
    (dividend + divisor - 1) / divisor
}

/// The key of the caches: `using RadiusLayerPair = std::pair<coord_t, LayerIndex>`.
pub type RadiusLayerPair = (CoordT, LayerIndex);

// ---------------------------------------------------------------------------
// LayerPolygonCache
// ---------------------------------------------------------------------------

/// `class TreeModelVolumes::LayerPolygonCache`: polygons for a range of layers.
#[derive(Debug, Default, Clone)]
pub struct LayerPolygonCache {
    polygons: Vec<Polygons>,
    idx_begin: LayerIndex,
    idx_end: LayerIndex,
}

impl LayerPolygonCache {
    pub fn allocate(&mut self, idx_begin: LayerIndex, idx_end: LayerIndex) {
        self.idx_begin = idx_begin;
        self.idx_end = idx_end;
        let n = (idx_end - idx_begin).max(0) as usize;
        self.polygons = vec![Polygons::new(); n];
    }
    #[inline]
    pub fn begin(&self) -> LayerIndex {
        self.idx_begin
    }
    #[inline]
    pub fn end(&self) -> LayerIndex {
        self.idx_end
    }
    #[inline]
    pub fn len(&self) -> usize {
        self.polygons.len()
    }
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.polygons.is_empty()
    }
    #[inline]
    pub fn has(&self, idx: LayerIndex) -> bool {
        idx >= self.idx_begin && idx < self.idx_end
    }
    #[inline]
    pub fn get(&self, idx: LayerIndex) -> &Polygons {
        debug_assert!(self.has(idx));
        &self.polygons[(idx - self.idx_begin) as usize]
    }
    #[inline]
    pub fn get_mut(&mut self, idx: LayerIndex) -> &mut Polygons {
        debug_assert!(self.has(idx));
        &mut self.polygons[(idx - self.idx_begin) as usize]
    }
}

// ---------------------------------------------------------------------------
// RadiusLayerPolygonCache
// ---------------------------------------------------------------------------

/// `class TreeModelVolumes::RadiusLayerPolygonCache`: a vector of layers, each a
/// map from radius to polygons.
///
/// Upstream uses `std::map<coord_t, Polygons>` per layer and relies on the
/// reference stability of the map's values; a `BTreeMap` gives the same ordering
/// (needed by `get_lower_bound_area`) without that requirement, because the
/// getters here return clones or borrow through `&self`.
#[derive(Debug, Default)]
pub struct RadiusLayerPolygonCache {
    data: Vec<BTreeMap<CoordT, Polygons>>,
}

impl RadiusLayerPolygonCache {
    fn allocate_layers(&mut self, num_layers: usize) {
        if num_layers > self.data.len() {
            self.data.resize_with(num_layers, BTreeMap::new);
        }
    }

    fn get_allocate_layer_data(&mut self, layer_idx: LayerIndex) -> &mut BTreeMap<CoordT, Polygons> {
        self.allocate_layers((layer_idx + 1).max(0) as usize);
        &mut self.data[layer_idx as usize]
    }

    /// `insert(std::vector<std::pair<RadiusLayerPair, Polygons>>&&)`.
    pub fn insert_pairs(&mut self, entries: Vec<(RadiusLayerPair, Polygons)>) {
        for ((radius, layer), polys) in entries {
            self.get_allocate_layer_data(layer).entry(radius).or_insert(polys);
        }
    }

    /// `insert(std::vector<Polygons>&&, coord_t first_layer_idx, coord_t radius)`.
    pub fn insert_layers(&mut self, entries: Vec<Polygons>, first_layer_idx: LayerIndex, radius: CoordT) {
        self.allocate_layers((first_layer_idx as usize).saturating_add(entries.len()));
        for (i, d) in (first_layer_idx..).zip(entries) {
            self.data[i as usize].entry(radius).or_insert(d);
        }
    }

    /// `insert(LayerPolygonCache&&, coord_t radius)`.
    pub fn insert_layer_cache(&mut self, cache: LayerPolygonCache, radius: CoordT) {
        let begin = cache.begin();
        self.allocate_layers((begin as usize).saturating_add(cache.len()));
        for (i, d) in (begin..).zip(cache.polygons) {
            self.data[i as usize].entry(radius).or_insert(d);
        }
    }

    /// `getArea(key)`.
    pub fn get_area(&self, key: RadiusLayerPair) -> Option<&Polygons> {
        if key.1 < 0 || key.1 as usize >= self.data.len() {
            return None;
        }
        self.data[key.1 as usize].get(&key.0)
    }

    /// `get_lower_bound_area(key)`: the collision area at a given layer for the
    /// largest cached radius that is `<=` the key radius.
    pub fn get_lower_bound_area(&self, key: RadiusLayerPair) -> Option<(CoordT, &Polygons)> {
        if key.1 < 0 || key.1 as usize >= self.data.len() {
            return None;
        }
        let layer = &self.data[key.1 as usize];
        if layer.is_empty() {
            return None;
        }
        // `layer.lower_bound(key.first)` then step back if it did not hit exactly.
        if let Some(exact) = layer.get(&key.0) {
            return Some((key.0, exact));
        }
        layer.range(..key.0).next_back().map(|(r, p)| (*r, p))
    }

    /// `getMaxCalculatedLayer(radius)`.
    ///
    /// Upstream quirk, preserved: the loop stops at index 0 and then maps 0 to
    /// `-1`, because the placeable-on-model areas do not exist on layer 0 (there
    /// can be no model below it), so layer 1 may be available while layer 0 is not.
    pub fn get_max_calculated_layer(&self, radius: CoordT) -> LayerIndex {
        let mut layer_idx = self.data.len() as LayerIndex - 1;
        while layer_idx > 0 {
            if self.data[layer_idx as usize].contains_key(&radius) {
                break;
            }
            layer_idx -= 1;
        }
        if layer_idx <= 0 {
            -1
        } else {
            layer_idx
        }
    }

    pub fn clear(&mut self) {
        self.data.clear();
    }

    /// `clear_all_but_radius0()`: keep only the first (smallest radius) entry of
    /// every layer.
    pub fn clear_all_but_radius0(&mut self) {
        for layer in self.data.iter_mut() {
            let keep = layer.keys().next().copied();
            if let Some(k) = keep {
                layer.retain(|r, _| *r == k);
            }
        }
    }
}

// ---------------------------------------------------------------------------
// TreeModelVolumes
// ---------------------------------------------------------------------------

/// `class TreeModelVolumes`.
#[derive(Default)]
pub struct TreeModelVolumes {
    /// The maximum distance the centre point of a tree branch may move in
    /// consecutive layers if it has to avoid the model.
    m_max_move: CoordT,
    /// The same, if it does not have to avoid the model.
    m_max_move_slow: CoordT,
    /// The smallest maximum resolution for `simplify`.
    m_min_resolution: CoordT,

    m_precalculated: bool,
    /// The index of the outline corresponding to the mesh being processed.
    m_current_outline_idx: usize,
    /// The minimum required clearance between the model and the tree branches.
    m_current_min_xy_dist: CoordT,
    /// The difference between the minimum required clearance and the regular one.
    m_current_min_xy_dist_delta: CoordT,
    /// Does at least one mesh allow support to rest on the model?
    m_support_rests_on_model: bool,
    /// Increase the radius in the resulting drawn branches even if the avoidance
    /// does not allow it; it is cut later to still fit.
    m_increase_until_radius: CoordT,

    /// Polygons representing the limits of the printable area of the machine.
    m_machine_border: Polygons,
    /// Layer outlines and the corresponding settings, grouped by meshes with
    /// identical settings.
    m_layer_outlines: Vec<(
        super::tree_support_common::TreeSupportMeshGroupSettings,
        Vec<Polygons>,
    )>,
    /// Areas that should be avoided, such as support blockers or previously
    /// generated trees.
    m_anti_overhang: Vec<Polygons>,
    /// Radii that `ceil_radius` can ignore as they will never be requested, sorted.
    m_ignorable_radii: Vec<CoordT>,
    /// The smallest radius a branch can have (the radius of a `SupportElement`
    /// with DTT = 0).
    m_radius_0: CoordT,
    /// Z heights of the raft layers.
    m_raft_layers: Vec<f64>,

    m_collision_cache: RadiusLayerPolygonCache,
    m_collision_cache_holefree: RadiusLayerPolygonCache,
    m_avoidance_cache: RadiusLayerPolygonCache,
    m_avoidance_cache_slow: RadiusLayerPolygonCache,
    m_avoidance_cache_to_model: RadiusLayerPolygonCache,
    m_avoidance_cache_to_model_slow: RadiusLayerPolygonCache,
    m_placeable_areas_cache: RadiusLayerPolygonCache,
    m_avoidance_cache_holefree: RadiusLayerPolygonCache,
    m_avoidance_cache_holefree_to_model: RadiusLayerPolygonCache,
    m_wall_restrictions_cache: RadiusLayerPolygonCache,
    /// A different cache for `min_xy_dist`: the maximal safe distance by which an
    /// influence area can be increased (a guaranteed overlap of two walls in
    /// consecutive layers) is much smaller with `min_xy_dist`.
    m_wall_restrictions_cache_min: RadiusLayerPolygonCache,

    /// `Polygon m_bed_area`.
    pub bed_area: Polygon,
}

/// The pieces of a `PrintObject` that [`TreeModelVolumes::new`] reads.
pub struct TreeModelVolumesInput<'a> {
    /// `print_object.slice_support_blockers()`.
    pub anti_overhang: Vec<Polygons>,
    /// `to_polygons(print_object.get_layer(i)->lslices)` for every object layer.
    pub layer_outlines: Vec<Polygons>,
    /// `build_volume.polygon()`.
    pub bed_polygon: Polygon,
    /// The tree support settings derived from the object.
    pub config: &'a TreeSupportSettings,
}

impl TreeModelVolumes {
    /// `TreeModelVolumes(print_object, build_volume, max_move, max_move_slow, current_mesh_idx, additional_excluded_areas)`.
    pub fn new(input: TreeModelVolumesInput<'_>, max_move: CoordT, max_move_slow: CoordT) -> Self {
        let config = input.config;
        let mesh_settings = config.settings.clone();
        let mut out = Self {
            // `-2` to avoid rounding errors.
            m_max_move: (max_move - 2).max(0),
            m_max_move_slow: (max_move_slow - 2).max(0),
            m_machine_border: calculate_machine_border_collision(input.bed_polygon.clone()),
            bed_area: input.bed_polygon,
            m_anti_overhang: input.anti_overhang,
            m_current_min_xy_dist: config.xy_min_distance,
            m_current_min_xy_dist_delta: config.xy_distance - config.xy_min_distance,
            m_increase_until_radius: config.increase_radius_until_radius,
            m_radius_0: config.get_radius(0, 0.),
            m_raft_layers: config.raft_layers.clone(),
            m_current_outline_idx: 0,
            ..Default::default()
        };
        debug_assert!(out.m_current_min_xy_dist_delta >= 0);

        let num_raft_layers = out.m_raft_layers.len();
        let num_layers = input.layer_outlines.len() + num_raft_layers;
        let mut outlines: Vec<Polygons> = vec![Polygons::new(); num_layers];
        // Upstream runs this simplification under `tbb::parallel_for`.
        for (i, src) in input.layer_outlines.into_iter().enumerate() {
            outlines[num_raft_layers + i] =
                polygons_simplify(&src, mesh_settings.resolution as f64, POLYGONS_STRICTLY_SIMPLE);
        }
        out.m_layer_outlines.push((mesh_settings, outlines));

        out.m_support_rests_on_model = false;
        out.m_min_resolution = CoordT::MAX;
        for (settings, _) in &out.m_layer_outlines {
            out.m_support_rests_on_model |= !settings.support_material_buildplate_only;
            out.m_min_resolution = out.m_min_resolution.min(settings.resolution);
        }
        out
    }

    /// `TreeModelVolumes::clear()`.
    pub fn clear(&mut self) {
        self.clear_all_but_object_collision();
        self.m_collision_cache.clear();
        self.m_placeable_areas_cache.clear();
    }

    /// `TreeModelVolumes::clear_all_but_object_collision()`.
    ///
    /// Upstream leaves `m_collision_cache.clear_all_but_radius0()` commented out.
    pub fn clear_all_but_object_collision(&mut self) {
        self.m_collision_cache_holefree.clear();
        self.m_avoidance_cache.clear();
        self.m_avoidance_cache_slow.clear();
        self.m_avoidance_cache_to_model.clear();
        self.m_avoidance_cache_to_model_slow.clear();
        self.m_placeable_areas_cache.clear_all_but_radius0();
        self.m_avoidance_cache_holefree.clear();
        self.m_avoidance_cache_holefree_to_model.clear();
        self.m_wall_restrictions_cache.clear();
        self.m_wall_restrictions_cache_min.clear();
    }

    fn avoidance_cache(&self, ty: AvoidanceType, to_model: bool) -> &RadiusLayerPolygonCache {
        match (to_model, ty) {
            (true, AvoidanceType::Fast) => &self.m_avoidance_cache_to_model,
            (true, AvoidanceType::Slow) => &self.m_avoidance_cache_to_model_slow,
            (true, AvoidanceType::FastSafe) => &self.m_avoidance_cache_holefree_to_model,
            (false, AvoidanceType::Fast) => &self.m_avoidance_cache,
            (false, AvoidanceType::Slow) => &self.m_avoidance_cache_slow,
            (false, AvoidanceType::FastSafe) => &self.m_avoidance_cache_holefree,
        }
    }

    fn avoidance_cache_mut(&mut self, ty: AvoidanceType, to_model: bool) -> &mut RadiusLayerPolygonCache {
        match (to_model, ty) {
            (true, AvoidanceType::Fast) => &mut self.m_avoidance_cache_to_model,
            (true, AvoidanceType::Slow) => &mut self.m_avoidance_cache_to_model_slow,
            (true, AvoidanceType::FastSafe) => &mut self.m_avoidance_cache_holefree_to_model,
            (false, AvoidanceType::Fast) => &mut self.m_avoidance_cache,
            (false, AvoidanceType::Slow) => &mut self.m_avoidance_cache_slow,
            (false, AvoidanceType::FastSafe) => &mut self.m_avoidance_cache_holefree,
        }
    }

    /// `TreeModelVolumes::ceilRadius(radius, min_xy_dist)`.
    ///
    /// Rounds `radius` up to either a multiple of the radius sample resolution or
    /// an exponentially increasing value, and adds the difference between the
    /// minimum xy distance and the regular one.
    pub fn ceil_radius_xy(&self, radius: CoordT, min_xy_dist: bool) -> CoordT {
        debug_assert!(radius >= 0);
        if min_xy_dist {
            self.ceil_radius(radius)
        } else if radius > 0 {
            self.ceil_radius(radius + self.m_current_min_xy_dist_delta)
        } else {
            // Special case: a radius 0 request may be there to ensure the correct
            // xy distance, so it is beneficial if the collision is as close to the
            // configured values as possible.
            self.m_current_min_xy_dist_delta
        }
    }

    /// `TreeModelVolumes::getRadiusNextCeil(radius, min_xy_dist)`: the maximum
    /// radius that still rounds up to the same value.
    pub fn get_radius_next_ceil(&self, radius: CoordT, min_xy_dist: bool) -> CoordT {
        debug_assert!(radius > 0);
        if min_xy_dist {
            self.ceil_radius(radius)
        } else {
            self.ceil_radius(radius + self.m_current_min_xy_dist_delta) - self.m_current_min_xy_dist_delta
        }
    }

    /// `TreeModelVolumes::ceilRadius(radius)`.
    pub fn ceil_radius(&self, radius: CoordT) -> CoordT {
        if radius == 0 {
            return 0;
        }
        let mut out = self.m_radius_0;
        if radius > self.m_radius_0 {
            // Generate `SUPPORT_TREE_PRE_EXPONENTIAL_STEPS` radii before starting
            // to increase them exponentially.
            let initial_radius_delta = support_tree_exponential_threshold() - self.m_radius_0;
            let ignore = |r: CoordT| self.m_ignorable_radii.binary_search(&r).is_ok();
            if initial_radius_delta > support_tree_collision_resolution() {
                let num_steps = round_up_divide(initial_radius_delta, support_tree_exponential_threshold());
                let stepsize = initial_radius_delta / num_steps;
                out += stepsize;
                for _ in 0..num_steps {
                    if out >= radius && !ignore(out) {
                        return out;
                    }
                    out += stepsize;
                }
            } else {
                out += support_tree_collision_resolution();
            }
            while out < radius || ignore(out) {
                debug_assert!(
                    (out as f64 * SUPPORT_TREE_EXPONENTIAL_FACTOR)
                        > (out + support_tree_collision_resolution()) as f64
                );
                out = (out as f64 * SUPPORT_TREE_EXPONENTIAL_FACTOR) as CoordT;
            }
        }
        out
    }

    // -----------------------------------------------------------------------
    // Getters
    // -----------------------------------------------------------------------

    /// `TreeModelVolumes::getCollision(orig_radius, layer_idx, min_xy_dist)`.
    ///
    /// The areas that must be avoided by the tree's branches to prevent a
    /// collision with the model on this layer.
    pub fn get_collision(
        &mut self,
        orig_radius: CoordT,
        layer_idx: LayerIndex,
        min_xy_dist: bool,
    ) -> &Polygons {
        let radius = self.ceil_radius_xy(orig_radius, min_xy_dist);
        if self.m_collision_cache.get_area((radius, layer_idx)).is_none() {
            // Upstream logs "Had to calculate collision ..., but precalculate was
            // called. Performance may suffer!" here.
            self.calculate_collision_one(radius, layer_idx);
        }
        self.m_collision_cache
            .get_area((radius, layer_idx))
            .expect("just calculated")
    }

    /// `TreeModelVolumes::get_collision_lower_bound_area(layer_id, max_radius)`.
    pub fn get_collision_lower_bound_area(
        &self,
        layer_id: LayerIndex,
        max_radius: CoordT,
    ) -> Option<(CoordT, &Polygons)> {
        self.m_collision_cache
            .get_lower_bound_area((max_radius, layer_id))
    }

    /// `TreeModelVolumes::getCollisionHolefree(radius, layer_idx)`.
    ///
    /// Private upstream: only called by the avoidance calculations, so the radius
    /// is already snapped to the grid.
    pub fn get_collision_holefree(&mut self, radius: CoordT, layer_idx: LayerIndex) -> &Polygons {
        debug_assert_eq!(radius, self.ceil_radius(radius));
        debug_assert!(radius < self.m_increase_until_radius + self.m_current_min_xy_dist_delta);
        if self
            .m_collision_cache_holefree
            .get_area((radius, layer_idx))
            .is_none()
        {
            self.calculate_collision_holefree(&[(radius, layer_idx)]);
        }
        self.m_collision_cache_holefree
            .get_area((radius, layer_idx))
            .expect("just calculated")
    }

    /// `TreeModelVolumes::getAvoidance(orig_radius, layer_idx, type, to_model, min_xy_dist)`.
    pub fn get_avoidance(
        &mut self,
        orig_radius: CoordT,
        layer_idx: LayerIndex,
        mut ty: AvoidanceType,
        to_model: bool,
        min_xy_dist: bool,
    ) -> Polygons {
        if layer_idx == 0 {
            // What do I have to avoid on the layer directly above the build plate
            // to reach the build plate?
            return self.get_collision(orig_radius, layer_idx, min_xy_dist).clone();
        }
        let radius = self.ceil_radius_xy(orig_radius, min_xy_dist);
        if ty == AvoidanceType::FastSafe
            && radius >= self.m_increase_until_radius + self.m_current_min_xy_dist_delta
        {
            // No holes any more, by definition, at this request.
            ty = AvoidanceType::Fast;
        }
        if let Some(p) = self.avoidance_cache(ty, to_model).get_area((radius, layer_idx)) {
            return p.clone();
        }
        self.calculate_avoidance(&[(radius, layer_idx)], !to_model, to_model);
        self.avoidance_cache(ty, to_model)
            .get_area((radius, layer_idx))
            .cloned()
            .unwrap_or_default()
    }

    /// `TreeModelVolumes::getPlaceableAreas(orig_radius, layer_idx)`.
    pub fn get_placeable_areas(&mut self, orig_radius: CoordT, layer_idx: LayerIndex) -> Polygons {
        let radius = self.ceil_radius(orig_radius);
        if let Some(p) = self.m_placeable_areas_cache.get_area((radius, layer_idx)) {
            return p.clone();
        }
        if orig_radius == 0 {
            // The placeable areas for radius 0 are calculated in the general
            // collision code.
            return self.get_collision(0, layer_idx, true).clone();
        }
        self.calculate_placeables_one(radius, layer_idx);
        self.m_placeable_areas_cache
            .get_area((radius, layer_idx))
            .cloned()
            .unwrap_or_default()
    }

    /// `TreeModelVolumes::getWallRestriction(orig_radius, layer_idx, min_xy_dist)`.
    pub fn get_wall_restriction(
        &mut self,
        orig_radius: CoordT,
        layer_idx: LayerIndex,
        min_xy_dist: bool,
    ) -> Polygons {
        debug_assert!(layer_idx > 0);
        if layer_idx == 0 {
            // Should never be requested (there is no going below layer 0); a
            // semi-sane catch, the alternative being an empty polygon set.
            return self.get_collision(orig_radius, layer_idx, min_xy_dist).clone();
        }
        let min_xy_dist = min_xy_dist && self.m_current_min_xy_dist_delta > 0;
        let radius = self.ceil_radius(orig_radius);
        let cached = if min_xy_dist {
            self.m_wall_restrictions_cache_min.get_area((radius, layer_idx))
        } else {
            self.m_wall_restrictions_cache.get_area((radius, layer_idx))
        };
        if let Some(p) = cached {
            return p.clone();
        }
        self.calculate_wall_restrictions(&[(radius, layer_idx)]);
        let cached = if min_xy_dist {
            self.m_wall_restrictions_cache_min.get_area((radius, layer_idx))
        } else {
            self.m_wall_restrictions_cache.get_area((radius, layer_idx))
        };
        cached.cloned().unwrap_or_default()
    }

    // -----------------------------------------------------------------------
    // precalculate
    // -----------------------------------------------------------------------

    /// `TreeModelVolumes::precalculate(print_object, max_layer, throw_on_cancel)`.
    ///
    /// Precalculates the avoidances and collisions up to `max_layer`. Knowledge
    /// about the branch angle is used to only calculate what may actually be
    /// needed. Not calling it makes the class calculate lazily, which is a lot
    /// slower.
    pub fn precalculate(&mut self, config: &TreeSupportSettings, max_layer: LayerIndex) {
        self.m_precalculated = true;

        {
            // Calculate which radius each layer in the tip may have.
            let mut possible_tip_radiis: Vec<CoordT> = Vec::new();
            for distance_to_top in 0..=config.tip_layers {
                possible_tip_radiis.push(self.ceil_radius(config.get_radius(distance_to_top, 0.)));
                possible_tip_radiis.push(
                    self.ceil_radius(
                        config.get_radius(distance_to_top, 0.) + self.m_current_min_xy_dist_delta,
                    ),
                );
            }
            possible_tip_radiis.sort_unstable();
            possible_tip_radiis.dedup();
            // It may theoretically happen in the tip that the radius changes so
            // much between two layers that a ceil step is skipped. Such a radius
            // will not reasonably happen in the tree and will most likely not be
            // requested, so there is no need to calculate it: skip these.
            let mut radius_eval = self.m_radius_0;
            while radius_eval <= config.branch_radius {
                if possible_tip_radiis.binary_search(&radius_eval).is_err() {
                    self.m_ignorable_radii.push(radius_eval);
                }
                radius_eval = self.ceil_radius(radius_eval + 1);
            }
            self.m_ignorable_radii.sort_unstable();
            self.m_ignorable_radii.dedup();
        }

        // It may seem that the required avoidance could have a smaller radius when
        // going to model (no initial layer diameter for to-model branches), but as
        // the to-model avoidance is required for every branch going to the build
        // plate to check for possible merges with to-model branches, that
        // assumption is in fact wrong.
        //
        // While it is possible to compute up to which layer the avoidance should be
        // calculated, this simulation is easier to understand and does not need to
        // be adjusted if the radius calculation changes.
        let mut radius_until_layer: BTreeMap<CoordT, LayerIndex> = BTreeMap::new();
        for distance_to_top in 0..=max_layer {
            let current_layer = max_layer - distance_to_top;
            let update = |r: CoordT, map: &mut BTreeMap<CoordT, LayerIndex>| {
                map.entry(r).or_insert(current_layer);
            };
            // Regular radius.
            update(
                self.ceil_radius(
                    config.get_radius(distance_to_top as usize, 0.) + self.m_current_min_xy_dist_delta,
                ),
                &mut radius_until_layer,
            );
            // The maximum radius that the radius with `min_xy_dist` can achieve.
            update(
                self.ceil_radius(config.get_radius(distance_to_top as usize, 0.)),
                &mut radius_until_layer,
            );
            update(
                self.ceil_radius(
                    config.recommended_min_radius(current_layer) + self.m_current_min_xy_dist_delta,
                ),
                &mut radius_until_layer,
            );
        }

        let relevant_avoidance_radiis: Vec<RadiusLayerPair> =
            radius_until_layer.iter().map(|(r, l)| (*r, *l)).collect();

        // Append the additional radii needed for the collision. To calculate the
        // holefree collision for every radius, the collision of radius
        // `m_increase_until_radius` is required.
        radius_until_layer.insert(
            self.ceil_radius(self.m_increase_until_radius + self.m_current_min_xy_dist_delta),
            max_layer,
        );
        // The collision for radius 0 has to be calculated everywhere, as it is used
        // to ensure a valid xy distance in `drawAreas`.
        radius_until_layer.insert(0, max_layer);
        if self.m_current_min_xy_dist_delta != 0 {
            radius_until_layer.insert(self.m_current_min_xy_dist_delta, max_layer);
        }

        let relevant_collision_radiis: Vec<RadiusLayerPair> =
            radius_until_layer.iter().map(|(r, l)| (*r, *l)).collect();

        self.calculate_collision(&relevant_collision_radiis);

        // Calculate a separate collision with all the holes removed. These are
        // relevant for the avoidances that try to avoid holes (called "safe").
        let relevant_hole_collision_radiis: Vec<RadiusLayerPair> = relevant_avoidance_radiis
            .iter()
            .copied()
            .filter(|key| key.0 < self.m_increase_until_radius + self.m_current_min_xy_dist_delta)
            .collect();
        self.calculate_collision_holefree(&relevant_hole_collision_radiis);

        // Let the placeables be calculated from `calculateAvoidance()` for better
        // parallelization.
        if self.m_support_rests_on_model {
            self.calculate_placeables(&relevant_avoidance_radiis);
        }

        // Upstream runs these two in a `tbb::task_group`.
        self.calculate_avoidance(&relevant_avoidance_radiis, true, self.m_support_rests_on_model);
        self.calculate_wall_restrictions(&relevant_avoidance_radiis);
    }

    // -----------------------------------------------------------------------
    // calculateCollision
    // -----------------------------------------------------------------------

    /// `TreeModelVolumes::calculateCollision(keys, throw_on_cancel)`.
    pub fn calculate_collision(&mut self, keys: &[RadiusLayerPair]) {
        for key in keys {
            self.calculate_collision_one(key.0, key.1);
        }
    }

    /// `TreeModelVolumes::calculateCollision(radius, max_layer_idx, throw_on_cancel)`.
    ///
    /// Calculates the collisions and the placeable areas for `radius` and for the
    /// layers 0..=`max_layer_idx`.
    pub fn calculate_collision_one(&mut self, radius: CoordT, max_layer_idx: LayerIndex) {
        // Process the outlines from the fewest layers to the most, so that the
        // final union runs over the longest vector.
        // `std::sort` on the outline count only (TreeModelVolumes.cpp:423).
        // Layers with the same number of outlines tie, which with one object is
        // most of them, and the order is the order the polygons are unioned
        // below, which Clipper's output follows. `msvc_sort_by` leaves the ties
        // where the Windows build of OrcaSlicer 2.3.2 leaves them.
        let mut layer_outline_indices: Vec<usize> = (0..self.m_layer_outlines.len()).collect();
        {
            let outlines = &self.m_layer_outlines;
            crate::algorithm::msvc_sort::msvc_sort_by(&mut layer_outline_indices, |i, j| {
                outlines[*i].1.len() < outlines[*j].1.len()
            });
        }

        // The layer range for which the collisions are calculated.
        let mut data = LayerPolygonCache::default();
        data.allocate(
            self.m_collision_cache.get_max_calculated_layer(radius) + 1,
            max_layer_idx + 1,
        );

        let calculate_placable = self.m_support_rests_on_model && radius == 0;
        let mut data_placeable = LayerPolygonCache::default();
        if calculate_placable {
            data_placeable.allocate(data.begin(), data.end());
        }

        let num_outlines = layer_outline_indices.len();
        for outline_idx in layer_outline_indices {
            if self.m_layer_outlines[outline_idx].1.is_empty() {
                continue;
            }
            let settings = self.m_layer_outlines[outline_idx].0.clone();
            let outlines = self.m_layer_outlines[outline_idx].1.clone();
            let layer_height = settings.layer_height;
            let z_distance_bottom_layers =
                (settings.support_bottom_distance as f64 / layer_height as f64).round() as i32;
            let z_distance_top_layers =
                (settings.support_top_distance as f64 / layer_height as f64).round() as i32;
            // Upstream comment, preserved: using the mesh's own `support_xy_distance`
            // for meshes other than the current one makes their collision larger by
            // `m_current_min_xy_dist_delta`, because that delta is added at request
            // time. Avoiding this would require storing a collision per outline and
            // is judged infeasible (it would halve the performance).
            //
            // Upstream FIXME, preserved: `support_xy_distance` is not corrected for
            // the "soluble" flag, see the `TreeSupportSettings` constructor.
            let xy_distance = if outline_idx == self.m_current_outline_idx {
                self.m_current_min_xy_dist
            } else {
                settings.support_xy_distance
            };

            // 1) Calculate the offsets of the collision areas. Upstream: parallel.
            let mut collision_areas_offsetted = LayerPolygonCache::default();
            collision_areas_offsetted.allocate(
                (data.begin() - z_distance_bottom_layers).max(0),
                (data.end() + z_distance_top_layers).min(outlines.len() as LayerIndex),
            );
            let offset_value = radius + xy_distance;
            for layer_idx in collision_areas_offsetted.begin()..collision_areas_offsetted.end() {
                let mut collision_areas = self.m_machine_border.clone();
                polygons_append(&mut collision_areas, &outlines[layer_idx as usize]);
                // `jtRound` is not needed here, as the overshoot cannot cause errors
                // in the algorithm: no assumptions are made about the model.
                *collision_areas_offsetted.get_mut(layer_idx) = if offset_value == 0 {
                    union_(&collision_areas)
                } else {
                    expand_jt(&collision_areas, offset_value as f32, JoinType::Miter, 1.2)
                };
            }

            // 2) Sum over the top / bottom ranges. Upstream: parallel.
            //
            // Upstream quirk, preserved: `processing_last_mesh` compares the
            // *outline index* with the *number of outlines*, so it is false for
            // every index except one past the end — i.e. with a single outline
            // group (the only case the live code path produces) it is always
            // false, and `dst` accumulates rather than being simplified.
            let processing_last_mesh = outline_idx == num_outlines;
            for layer_idx in data.begin()..data.end() {
                let mut collisions = Polygons::new();
                for i in -z_distance_bottom_layers..=0 {
                    let j = layer_idx + i;
                    if collision_areas_offsetted.has(j) {
                        polygons_append(&mut collisions, collision_areas_offsetted.get(j));
                    }
                }
                for i in 1..=z_distance_top_layers {
                    let j = layer_idx + i;
                    if j < outlines.len() as LayerIndex {
                        let mut collision_areas_original = self.m_machine_border.clone();
                        polygons_append(&mut collision_areas_original, &outlines[j as usize]);
                        // See the long upstream comment: accumulating only the
                        // collision above (including the xy distance) would let the
                        // xy distance of the layer below overwrite a thin overhang,
                        // while accumulating the model above without the xy distance
                        // would let support get closer to the model diagonally.
                        //
                        // The calculation is technically off by one layer, as the
                        // actual distance to the plastic one layer down is 0 rather
                        // than a layer height.
                        //
                        // The conditional -0.5 ensures that plastic can never touch
                        // on the diagonal downward when `z_distance_top_layers == 1`.
                        let required_range_x = xy_distance as f64
                            - ((i as f64 - if z_distance_top_layers == 1 { 0.5 } else { 0. })
                                * xy_distance as f64
                                / z_distance_top_layers as f64);
                        // `offset`, not `expand`: upstream writes
                        // `offset(union_ex(...), radius + required_range_x, jtMiter, 1.2)`
                        // (`TreeModelVolumes.cpp:518`) and carries no `delta > 0`
                        // assertion. The delta really is 0 when both the radius and
                        // `support_object_xy_distance` are 0, which `398c72dd6` made a
                        // supported configuration.
                        let grown = offset_jt(
                            &collision_areas_original,
                            (radius as f64 + required_range_x) as f32,
                            JoinType::Miter,
                            1.2,
                        );
                        polygons_append(&mut collisions, &grown);
                    }
                }
                collisions = if processing_last_mesh && (layer_idx as usize) < self.m_anti_overhang.len() {
                    let mut joined = collisions;
                    // `offset`, as upstream (`TreeModelVolumes.cpp:521`); the
                    // radius is 0 for the radius-0 tasks.
                    let anti = offset_jt(
                        &self.m_anti_overhang[layer_idx as usize],
                        radius as f32,
                        JoinType::Miter,
                        1.2,
                    );
                    joined.extend(anti);
                    union_(&joined)
                } else {
                    union_(&collisions)
                };
                let dst = data.get_mut(layer_idx);
                if processing_last_mesh {
                    if !dst.is_empty() {
                        let mut joined = collisions;
                        joined.extend(dst.iter().cloned());
                        collisions = union_(&joined);
                    }
                    *dst = polygons_simplify(
                        &collisions,
                        self.m_min_resolution as f64,
                        POLYGONS_STRICTLY_SIMPLE,
                    );
                } else {
                    polygons_append(dst, &collisions);
                }
            }

            // 3) Optionally calculate the placeables. Upstream: parallel.
            if calculate_placable {
                let start = (z_distance_bottom_layers + 1).max(data.begin());
                for layer_idx in start..data.end() {
                    let layer_idx_below = layer_idx - z_distance_bottom_layers - 1;
                    debug_assert!(layer_idx_below >= 0);
                    if !collision_areas_offsetted.has(layer_idx) || layer_idx_below as usize >= outlines.len()
                    {
                        continue;
                    }
                    let current = collision_areas_offsetted.get(layer_idx).clone();
                    let below = &outlines[layer_idx_below as usize];
                    // Inflate the surface to sit on by the separation distance, to
                    // increase the chance of a support being placed on a sloped
                    // surface.
                    let clip = if (layer_idx_below as usize) < self.m_anti_overhang.len() {
                        let mut joined = current;
                        joined.extend(self.m_anti_overhang[layer_idx_below as usize].iter().cloned());
                        union_(&joined)
                    } else {
                        current
                    };
                    let mut placable = diff(
                        // `offset`, as upstream (`TreeModelVolumes.cpp:548`), which
                        // carries no `delta > 0` assertion: `xy_distance` is 0 when
                        // `support_object_xy_distance` is.
                        &offset_jt(
                            below,
                            xy_distance as f32,
                            crate::clipper_utils::DEFAULT_JOIN_TYPE,
                            crate::clipper_utils::DEFAULT_MITER_LIMIT,
                        ),
                        &clip,
                        ApplySafetyOffset::No,
                    );
                    let dst = data_placeable.get_mut(layer_idx);
                    if processing_last_mesh {
                        if !dst.is_empty() {
                            let mut joined = placable;
                            joined.extend(dst.iter().cloned());
                            placable = union_(&joined);
                        }
                        *dst = polygons_simplify(
                            &placable,
                            self.m_min_resolution as f64,
                            POLYGONS_STRICTLY_SIMPLE,
                        );
                    } else {
                        polygons_append(dst, &placable);
                    }
                }
            }
        }

        self.m_collision_cache.insert_layer_cache(data, radius);
        if calculate_placable {
            self.m_placeable_areas_cache
                .insert_layer_cache(data_placeable, radius);
        }
    }

    /// `TreeModelVolumes::calculateCollisionHolefree(keys, throw_on_cancel)`.
    pub fn calculate_collision_holefree(&mut self, keys: &[RadiusLayerPair]) {
        let max_layer = keys.iter().map(|k| k.1).max().unwrap_or(0);
        let mut data: Vec<(RadiusLayerPair, Polygons)> = Vec::new();
        for layer_idx in 0..=max_layer {
            for key in keys {
                if layer_idx <= key.1 {
                    // Logically increase the collision by `m_increase_until_radius`.
                    let radius = key.0;
                    debug_assert_eq!(radius, self.ceil_radius(radius));
                    debug_assert!(radius < self.m_increase_until_radius + self.m_current_min_xy_dist_delta);
                    let increase_radius_ceil =
                        self.ceil_radius_xy(self.m_increase_until_radius, false) - radius;
                    debug_assert!(increase_radius_ceil > 0);
                    let min_resolution = self.m_min_resolution;
                    let increase_until = self.m_increase_until_radius;
                    let base = self.get_collision(increase_until, layer_idx, false).clone();
                    // This union is important, otherwise holes (as lines that grow
                    // into holes in a later step) can get unioned onto the area.
                    let delta = 5 - increase_radius_ceil;
                    let shrunk = if delta >= 0 {
                        expand_jt(&base, delta as f32, JoinType::Round, min_resolution as f64)
                    } else {
                        shrink_jt(&base, (-delta) as f32, JoinType::Round, min_resolution as f64)
                    };
                    data.push((
                        (radius, layer_idx),
                        polygons_simplify(&shrunk, min_resolution as f64, POLYGONS_STRICTLY_SIMPLE),
                    ));
                }
            }
        }
        self.m_collision_cache_holefree.insert_pairs(data);
    }

    // -----------------------------------------------------------------------
    // calculateAvoidance
    // -----------------------------------------------------------------------

    /// `TreeModelVolumes::calculateAvoidance(keys, to_build_plate, to_model, throw_on_cancel)`.
    pub fn calculate_avoidance(&mut self, keys: &[RadiusLayerPair], to_build_plate: bool, to_model: bool) {
        // For every (radius, layer) pair there are 3 avoidances to calculate.
        struct AvoidanceTask {
            ty: AvoidanceType,
            radius: CoordT,
            max_required_layer: LayerIndex,
            to_model: bool,
            start_layer: LayerIndex,
        }
        let mut avoidance_tasks: Vec<AvoidanceTask> = Vec::new();
        // Upstream quirk, preserved: the loop index arithmetic hardcodes 6 and 3
        // rather than deriving them from `AvoidanceType::Count`, so `keys[i / 6]`
        // and `(i / 3) & 1` only line up because `Count == 3`.
        for iter_idx in 0..(2 * keys.len() * AvoidanceType::COUNT) {
            let ty = AvoidanceType::from_index(iter_idx % AvoidanceType::COUNT);
            let key = keys[iter_idx / 6];
            let task_to_model = ((iter_idx / 3) & 1) != 0;
            // Ensure `start_layer` is at least 1: if no avoidance was calculated
            // yet, `getMaxCalculatedLayer()` returns -1.
            let start_layer = (1 + self
                .avoidance_cache(ty, task_to_model)
                .get_max_calculated_layer(key.0))
            .max(1);
            if start_layer > key.1 {
                // Calculation requested for a value that is already calculated.
                continue;
            }
            let holefree = ty == AvoidanceType::FastSafe;
            if (if task_to_model { to_model } else { to_build_plate })
                && (!holefree || key.0 < self.m_increase_until_radius + self.m_current_min_xy_dist_delta)
            {
                avoidance_tasks.push(AvoidanceTask {
                    ty,
                    radius: key.0,
                    max_required_layer: key.1,
                    to_model: task_to_model,
                    start_layer,
                });
            }
        }

        // Upstream runs the tasks under `tbb::parallel_for`; the bottom-up
        // propagation inside each task is inherently serial and each task writes
        // its own cache slots.
        for task in avoidance_tasks {
            let slow = task.ty == AvoidanceType::Slow;
            let holefree = task.ty == AvoidanceType::FastSafe;
            debug_assert!(
                !holefree || task.radius < self.m_increase_until_radius + self.m_current_min_xy_dist_delta
            );
            if task.to_model {
                // Ensure the placeable areas are calculated.
                let _ = self.get_placeable_areas(task.radius, task.max_required_layer);
            }
            let collision_holefree = (slow || holefree)
                && task.radius < self.m_increase_until_radius + self.m_current_min_xy_dist_delta;
            let max_move = if slow {
                self.m_max_move_slow
            } else {
                self.m_max_move
            } as f32;
            // Limit the offset step so that unioning the shrunk latest avoidance
            // with the current layer collisions does not create gaps letting a tree
            // support branch tunnel through an object wall.
            let mut move_step = 1.9 * task.radius.max(self.m_current_min_xy_dist) as f32;
            // v2.3.2 `398c72dd6`, "fix crash when xy_dist = 0 for organic tree"
            // (`TreeModelVolumes.cpp:668`). `move_step` is in scaled units, so
            // `< EPSILON` is reached only when both the task radius and
            // `m_current_min_xy_dist` are zero; `move_step as CoordT` is then 0
            // and `round_up_divide` divides by zero. Upstream `return`s from the
            // `parallel_for` body, which has a grain size of 1, so it abandons
            // this one task and leaves its cache slots unfilled; `continue` is
            // the same thing here.
            if (move_step as f64) < EPSILON {
                continue;
            }
            let mut move_steps = round_up_divide(max_move as CoordT, move_step as CoordT).max(1) as i32;
            let mut last_move_step = max_move - (move_steps - 1) as f32 * move_step;
            if last_move_step < scale_(0.05) as f32 && move_steps > 1 {
                // Avoid taking a very short last step; stretch the other steps.
                move_steps -= 1;
                move_step = max_move / move_steps as f32;
                last_move_step = move_step;
            }
            // `min_dist` as the delta was already added; the avoidance for layer 0
            // returns the collision.
            let mut latest_avoidance =
                self.get_avoidance(task.radius, task.start_layer - 1, task.ty, task.to_model, true);
            let mut data: Vec<(RadiusLayerPair, Polygons)> = Vec::new();
            for layer_idx in task.start_layer..=task.max_required_layer {
                // Merge the current layer collisions with the shrunk last avoidance.
                let current_layer_collisions = if collision_holefree {
                    self.get_collision_holefree(task.radius, layer_idx).clone()
                } else {
                    self.get_collision(task.radius, layer_idx, true).clone()
                };
                // For mildly steep branch angles only one step is taken.
                for istep in 0..move_steps {
                    let delta = if istep + 1 == move_steps {
                        last_move_step
                    } else {
                        move_step
                    };
                    let shrunk = shrink_jt(
                        &latest_avoidance,
                        delta,
                        JoinType::Round,
                        self.m_min_resolution as f64,
                    );
                    let mut joined = current_layer_collisions.clone();
                    joined.extend(shrunk);
                    latest_avoidance = union_(&joined);
                }
                if task.to_model {
                    let placeable = self.get_placeable_areas(task.radius, layer_idx);
                    latest_avoidance = diff(&latest_avoidance, &placeable, ApplySafetyOffset::No);
                }
                latest_avoidance = polygons_simplify(
                    &latest_avoidance,
                    self.m_min_resolution as f64,
                    POLYGONS_STRICTLY_SIMPLE,
                );
                data.push(((task.radius, layer_idx), latest_avoidance.clone()));
            }
            self.avoidance_cache_mut(task.ty, task.to_model)
                .insert_pairs(data);
        }
    }

    // -----------------------------------------------------------------------
    // calculatePlaceables
    // -----------------------------------------------------------------------

    /// `TreeModelVolumes::calculatePlaceables(keys, throw_on_cancel)`.
    pub fn calculate_placeables(&mut self, keys: &[RadiusLayerPair]) {
        for key in keys {
            self.calculate_placeables_one(key.0, key.1);
        }
    }

    /// `TreeModelVolumes::calculatePlaceables(radius, max_required_layer, throw_on_cancel)`.
    pub fn calculate_placeables_one(&mut self, radius: CoordT, max_required_layer: LayerIndex) {
        let start_layer = 1 + self.m_placeable_areas_cache.get_max_calculated_layer(radius);
        if start_layer > max_required_layer {
            // Requested calculation for a value that is already calculated.
            return;
        }
        let n = (max_required_layer + 1 - start_layer).max(0) as usize;
        let mut data: Vec<Polygons> = vec![Polygons::new(); n];

        if start_layer == 0 {
            let collision = self.get_collision(radius, 0, true).clone();
            data[0] = diff(&self.m_machine_border, &collision, ApplySafetyOffset::No);
        }

        // Upstream: parallel.
        for layer_idx in start_layer.max(1)..=max_required_layer {
            let base = self.get_placeable_areas(0, layer_idx);
            // A placeable area is calculated as (collision of the layer below) -
            // (collision of the current layer) and the collision is offset by
            // `xy_distance`, so a small line can be considered a flat area to place
            // something onto even though it is mostly xy distance that cannot
            // support it. Making the area smaller by `xy_distance` fixes this.
            let delta = radius + self.m_current_min_xy_dist + self.m_current_min_xy_dist_delta;
            data[(layer_idx - start_layer) as usize] = shrink_jt(&base, delta as f32, JoinType::Miter, 1.2);
        }
        self.m_placeable_areas_cache
            .insert_layers(data, start_layer, radius);
    }

    // -----------------------------------------------------------------------
    // calculateWallRestrictions
    // -----------------------------------------------------------------------

    /// `TreeModelVolumes::calculateWallRestrictions(keys, throw_on_cancel)`.
    ///
    /// The areas that cannot be passed when expanding an area downwards — an
    /// abstract representation of a printed wall. They are at least
    /// `xy_min_dist` wide; it is always assumed that every wall is printed on top
    /// of another. See the long ASCII diagrams upstream for the failure modes
    /// this prevents (an influence area lagging through a wall between layers).
    pub fn calculate_wall_restrictions(&mut self, keys: &[RadiusLayerPair]) {
        for key in keys {
            let radius = key.0;
            let max_required_layer = key.1;
            let min_layer_bottom = self
                .m_wall_restrictions_cache
                .get_max_calculated_layer(radius)
                .max(1);
            let buffer_size = (max_required_layer + 1 - min_layer_bottom).max(0) as usize;
            let mut data: Vec<Polygons> = vec![Polygons::new(); buffer_size];
            let mut data_min: Vec<Polygons> = if self.m_current_min_xy_dist_delta > 0 {
                vec![Polygons::new(); buffer_size]
            } else {
                Vec::new()
            };
            for layer_idx in min_layer_bottom..=max_required_layer {
                // The radius for the upper collision has to be 0, as otherwise one
                // may not enter areas that may be forbidden on `layer_idx` but not
                // on the one below. `radius` already contains
                // `m_current_min_xy_dist_delta` if required.
                let upper = self.get_collision(0, layer_idx, false).clone();
                let lower = self.get_collision(radius, layer_idx - 1, true).clone();
                data[(layer_idx - min_layer_bottom) as usize] = polygons_simplify(
                    &intersection(&upper, &lower, ApplySafetyOffset::No),
                    self.m_min_resolution as f64,
                    POLYGONS_STRICTLY_SIMPLE,
                );
                if !data_min.is_empty() {
                    let upper_min = self.get_collision(0, layer_idx, true).clone();
                    let lower_min = self.get_collision(radius, layer_idx - 1, true).clone();
                    data_min[(layer_idx - min_layer_bottom) as usize] = polygons_simplify(
                        &intersection(&upper_min, &lower_min, ApplySafetyOffset::No),
                        self.m_min_resolution as f64,
                        POLYGONS_STRICTLY_SIMPLE,
                    );
                }
            }
            self.m_wall_restrictions_cache
                .insert_layers(data, min_layer_bottom, radius);
            if !data_min.is_empty() {
                self.m_wall_restrictions_cache_min
                    .insert_layers(data_min, min_layer_bottom, radius);
            }
        }
    }
}

/// `offset(polygons, delta, jtMiter, 1.2)` with the sign handling both ways.
#[allow(dead_code)]
fn offset_miter(src: &[Polygon], delta: f32) -> Polygons {
    offset_jt(src, delta, JoinType::Miter, 1.2)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::point::Point;

    fn square(x: f64, y: f64, s: f64) -> Polygon {
        Polygon::from_points(vec![
            Point::new_scale(x, y),
            Point::new_scale(x + s, y),
            Point::new_scale(x + s, y + s),
            Point::new_scale(x, y + s),
        ])
    }

    #[test]
    fn layer_polygon_cache_addresses_by_absolute_layer_index() {
        let mut c = LayerPolygonCache::default();
        c.allocate(5, 9);
        assert_eq!(c.len(), 4);
        assert!(!c.has(4));
        assert!(c.has(5));
        assert!(c.has(8));
        assert!(!c.has(9));
        c.get_mut(7).push(square(0., 0., 1.));
        assert_eq!(c.get(7).len(), 1);
        assert_eq!(c.get(5).len(), 0);
    }

    #[test]
    fn radius_layer_cache_lower_bound_walks_down_to_the_next_smaller_radius() {
        let mut c = RadiusLayerPolygonCache::default();
        c.insert_pairs(vec![
            ((100, 3), vec![square(0., 0., 1.)]),
            ((500, 3), vec![square(0., 0., 2.)]),
        ]);
        assert_eq!(c.get_lower_bound_area((100, 3)).map(|(r, _)| r), Some(100));
        assert_eq!(c.get_lower_bound_area((300, 3)).map(|(r, _)| r), Some(100));
        assert_eq!(c.get_lower_bound_area((900, 3)).map(|(r, _)| r), Some(500));
        assert!(c.get_lower_bound_area((50, 3)).is_none());
        assert!(c.get_lower_bound_area((100, 4)).is_none());
    }

    /// Upstream quirk: `getMaxCalculatedLayer` maps a hit on layer 0 to `-1`,
    /// because the placeable-on-model areas do not exist on layer 0.
    #[test]
    fn get_max_calculated_layer_reports_minus_one_for_layer_zero_only() {
        let mut c = RadiusLayerPolygonCache::default();
        c.insert_pairs(vec![((100, 0), vec![square(0., 0., 1.)])]);
        assert_eq!(c.get_max_calculated_layer(100), -1);
        c.insert_pairs(vec![((100, 4), vec![square(0., 0., 1.)])]);
        assert_eq!(c.get_max_calculated_layer(100), 4);
        assert_eq!(c.get_max_calculated_layer(999), -1);
    }

    #[test]
    fn clear_all_but_radius0_keeps_the_smallest_radius_per_layer() {
        let mut c = RadiusLayerPolygonCache::default();
        c.insert_pairs(vec![
            ((100, 2), vec![square(0., 0., 1.)]),
            ((500, 2), vec![square(0., 0., 2.)]),
            ((900, 2), vec![square(0., 0., 3.)]),
        ]);
        c.clear_all_but_radius0();
        assert!(c.get_area((100, 2)).is_some());
        assert!(c.get_area((500, 2)).is_none());
        assert!(c.get_area((900, 2)).is_none());
    }

    #[test]
    fn round_up_divide_rounds_up() {
        assert_eq!(round_up_divide(1, 4), 1);
        assert_eq!(round_up_divide(4, 4), 1);
        assert_eq!(round_up_divide(5, 4), 2);
    }
}
