//! Port of libslic3r/Layer.{hpp,cpp} (OrcaSlicer v2.3.2): [`Layer`],
//! [`SupportLayer`] and the free `get_extents` / `zs_from_layers` helpers.
//!
//! # Ownership model (read this before building `PrintObject` on top)
//!
//! Upstream `Layer` is a node in a doubly-linked list owned by
//! `PrintObject::m_layers` (a `std::vector<Layer*>`), with raw back-pointers in
//! three directions:
//!
//! | upstream | here |
//! |---|---|
//! | `Layer *upper_layer`, `Layer *lower_layer` | [`Layer::upper_layer`] / [`Layer::lower_layer`], `Option<usize>` indices into the owning `PrintObject`'s layer vector |
//! | `PrintObject *m_object` | **not stored.** The `PrintObject` owns the layer, so it always has itself; methods that need it take the pieces they use ([`crate::layer_region::LayerContext`]) or a `&PrintObject` argument |
//! | `LayerRegionPtrs m_regions` (owned, `new`/`delete`) | [`Layer::regions`], a `Vec<LayerRegion>` owned by value |
//! | `const PrintRegion *LayerRegion::m_region` | [`crate::layer_region::LayerRegion::region_id`], an index into the `Print`'s `Vec<PrintRegion>` |
//!
//! Consequences for the `PrintObject` wave:
//!
//! * `PrintObject` should hold `layers: Vec<Layer>` and `support_layers:
//!   Vec<SupportLayer>` **by value**. `Layer::id()` is the index into that vector
//!   offset by the raft layers, exactly as upstream.
//! * Linking is a `PrintObject` job: after populating `layers`, walk it once and
//!   set `lower_layer` / `upper_layer` (see [`link_layers`], provided here so the
//!   next wave does not have to re-derive it).
//! * Anything that upstream writes as `layer->object()->print()->config()` becomes
//!   an explicit argument. The two configs a layer needs are bundled in
//!   [`crate::layer_region::LayerContext`], which [`Layer::context`] builds.
//! * Anything that needs *two* layers at once (`make_perimeters` reading
//!   `lower_layer->lslices`) cannot borrow `PrintObject` twice; the caller
//!   resolves the neighbours first and hands them over in a
//!   [`LayerNeighbours`].
//!
//! `LayerSlice` / `LayerIsland` are **not** part of this revision of
//! `Layer.hpp` — they were introduced in PrustaSlicer 2.6 and OrcaSlicer at commit
//! v2.3.2 still carries the flat `lslices` / `lslices_bboxes` pair, which is
//! what is ported here.
//!
//! # Not ported
//!
//! * `generate_sparse_infill_polylines_for_anchoring` — a trimmed copy of
//!   `make_fills` that keeps polylines instead of extrusions; see the module doc
//!   of [`crate::fill::fill`].
//! * `export_region_*_to_svg*` — debug SVG output.
//! * `Layer::get_extruder_id` — a one-line forward to `PrintObject::print()`.
//! * `SupportLayer`'s tree-support scratch members (`roof_areas`, `floor_areas`,
//!   `roof_gap_areas`, `roof_1st_layer`, `AreaGroup`, `area_groups`) are kept as
//!   plain fields; the tree support generator that fills them is out of scope.

use std::collections::BTreeMap;

use crate::bounding_box::BoundingBox;
use crate::clipper_utils::{
    intersection_ex, offset, offset_ex, union_ex, union_safety_offset_ex, ApplySafetyOffset,
    CLIPPER_SAFETY_OFFSET,
};
use crate::expolygon::ExPolygons;
use crate::extrusion_entity_collection::ExtrusionEntityCollection;
use crate::layer_region::{LayerContext, LayerRegion};
use crate::libslic3r::{CoordF, SlicingError, EPSILON};
use crate::line::CurledLines;
use crate::perimeter_generator::{self, CompatibleRegion, MakePerimetersInput, PerimeterGeneratorOutput};
use crate::point::{Point, Points};
use crate::polygon::{polygons_append, Polygons};
use crate::print_config::{PrintConfig, PrintObjectConfig, PrintRegionConfig};
use crate::print_region::PrintRegion;
use crate::shortest_path::chain_points;
use crate::surface::{to_expolygons as surfaces_to_expolygons, to_polygons_surfaces, SurfaceType, Surfaces};
use crate::surface_collection::SurfaceCollection;

/// The pieces of the neighbouring layers that `Layer::make_perimeters` reaches
/// through `Layer::lower_layer` / `Layer::upper_layer` upstream.
///
/// The port keeps `upper_layer` / `lower_layer` as indices into the owning
/// `PrintObject`'s layer vector, so the layer being perimetered cannot borrow
/// them itself; the caller resolves them first (see
/// `PrintObject::make_perimeters`).
#[derive(Debug, Clone, Copy, Default)]
pub struct LayerNeighbours<'a> {
    /// `lower_layer->lslices`: the cumulative sum of polygons over all regions.
    pub lower_lslices: Option<&'a ExPolygons>,
    /// `upper_layer->lslices`.
    pub upper_lslices: Option<&'a ExPolygons>,
    /// `upper_layer->m_regions[i]->slices`, indexed by `print_object_region_id`
    /// exactly as upstream indexes `m_regions`.
    pub upper_region_slices: Option<&'a [SurfaceCollection]>,
}

/// `Slic3r::Layer`.
#[derive(Debug, Clone, Default)]
pub struct Layer {
    /// Sequential index of this layer in `PrintObject::m_layers`, offset by the
    /// number of raft layers (`Layer::m_id`).
    id: usize,

    /// `Layer *upper_layer`: the index of the layer above, if any.
    pub upper_layer: Option<usize>,
    /// `Layer *lower_layer`: the index of the layer below, if any.
    pub lower_layer: Option<usize>,

    pub slicing_errors: bool,
    /// Z used for slicing, in unscaled coordinates.
    pub slice_z: CoordF,
    /// Z used for printing, in unscaled coordinates.
    pub print_z: CoordF,
    /// Layer height in unscaled coordinates.
    pub height: CoordF,

    /// Extrusions estimated to be seriously malformed, found during the
    /// "Estimating curled extrusions" step. These lines should be avoided during
    /// fast travels.
    pub curled_lines: CurledLines,

    /// BBS scratch space filled by the sharp-tail detection.
    pub sharp_tails: ExPolygons,
    pub cantilevers: ExPolygons,
    pub sharp_tails_height: Vec<f32>,

    /// Collection of expolygons generated by slicing the possibly multiple meshes
    /// of the source geometry (with possibly differing extruder ID and slicing
    /// parameters) and merged.
    ///
    /// For the first layer, if the elephant foot compensation is applied, this
    /// `lslice` is *uncompensated*, therefore it includes the elephant foot effect
    /// and corresponds to the shape of the printed first layer. These lslices, aka
    /// islands, are chained by the shortest traverse distance, and that traversal
    /// order is applied by the G-code generator to the extrusions fitting into
    /// them. They are also used to detect overhangs and overlaps between
    /// successive layers, which is why it matters that the first lslice is not
    /// compensated by the elephant foot compensation algorithm.
    pub lslices: ExPolygons,
    /// BBS: the extrudable part of `lslices`, used by the tree support.
    pub lslices_extrudable: ExPolygons,
    pub lslices_bboxes: Vec<BoundingBox>,

    /// BBS overhang detection results.
    pub loverhangs: ExPolygons,
    pub loverhangs_bbox: BoundingBox,

    /// Upstream's owned `LayerRegionPtrs m_regions`.
    regions: Vec<LayerRegion>,
}

impl Layer {
    /// `Layer(size_t id, PrintObject *object, coordf_t height, coordf_t print_z, coordf_t slice_z)`.
    pub fn new(id: usize, height: CoordF, print_z: CoordF, slice_z: CoordF) -> Self {
        Self {
            id,
            upper_layer: None,
            lower_layer: None,
            slicing_errors: false,
            slice_z,
            print_z,
            height,
            ..Default::default()
        }
    }

    /// `Layer::id()`.
    #[inline]
    pub fn id(&self) -> usize {
        self.id
    }

    /// `Layer::set_id(size_t)`.
    #[inline]
    pub fn set_id(&mut self, id: usize) {
        self.id = id;
    }

    /// `Layer::bottom_z()`.
    #[inline]
    pub fn bottom_z(&self) -> CoordF {
        self.print_z - self.height
    }

    /// `Layer::region_count()`.
    #[inline]
    pub fn region_count(&self) -> usize {
        self.regions.len()
    }

    /// `Layer::get_region(int idx)`.
    #[inline]
    pub fn get_region(&self, idx: usize) -> &LayerRegion {
        &self.regions[idx]
    }

    /// `Layer::get_region(int idx)` (non-const).
    #[inline]
    pub fn get_region_mut(&mut self, idx: usize) -> &mut LayerRegion {
        &mut self.regions[idx]
    }

    /// `Layer::regions()`.
    #[inline]
    pub fn regions(&self) -> &[LayerRegion] {
        &self.regions
    }

    #[inline]
    pub fn regions_mut(&mut self) -> &mut [LayerRegion] {
        &mut self.regions
    }

    /// `Layer::add_region(const PrintRegion *print_region)`: appends a new
    /// `LayerRegion` bound to `print_region` and returns its index.
    ///
    /// Upstream returns the raw pointer to the freshly allocated region; here the
    /// caller gets the index and reaches it with [`Layer::get_region_mut`], since
    /// handing out a `&mut LayerRegion` would freeze the whole `Layer`.
    pub fn add_region(&mut self, print_region_id: usize) -> usize {
        self.regions.push(LayerRegion::new(print_region_id));
        self.regions.len() - 1
    }

    /// [`Self::add_region`] with the region's per-object index as well; see
    /// [`LayerRegion::print_object_region_id`].
    pub fn add_region_with_ids(&mut self, print_region_id: usize, print_object_region_id: usize) -> usize {
        self.regions
            .push(LayerRegion::with_ids(print_region_id, print_object_region_id));
        self.regions.len() - 1
    }

    /// The [`LayerContext`] this layer's regions need. See the module doc.
    pub fn context<'a>(
        &self,
        print_config: &'a PrintConfig,
        object_config: &'a PrintObjectConfig,
    ) -> LayerContext<'a> {
        LayerContext {
            layer_id: self.id,
            height: self.height,
            print_z: self.print_z,
            print_config,
            object_config,
        }
    }

    /// `Layer::empty()`: whether any slices are assigned to this layer.
    pub fn empty(&self) -> bool {
        !self.regions.iter().any(|lr| !lr.slices.empty())
    }

    /// `Layer::has_extrusions()`.
    pub fn has_extrusions(&self) -> bool {
        self.regions.iter().any(|lr| lr.has_extrusions())
    }

    // -----------------------------------------------------------------------
    // Slice containers
    // -----------------------------------------------------------------------

    /// `Layer::make_slices()`: merge all the regions' slices into islands and
    /// chain them by the shortest traverse distance into [`Layer::lslices`].
    pub fn make_slices(&mut self) {
        let slices: ExPolygons = if self.regions.len() == 1 {
            // Optimization: with a single region, take its slices directly.
            surfaces_to_expolygons(&self.regions[0].slices.surfaces)
        } else {
            let mut slices_p: Polygons = Polygons::new();
            for layerm in &self.regions {
                polygons_append(&mut slices_p, &to_polygons_surfaces(&layerm.slices.surfaces));
            }
            union_safety_offset_ex(slices_p.as_slice())
        };

        self.lslices.clear();
        self.lslices.reserve(slices.len());

        // Prepare the ordering points.
        let mut ordering_points: Points = Points::with_capacity(slices.len());
        for ex in &slices {
            ordering_points.push(ex.contour.points[0]);
        }

        // Sort the slices.
        let order = chain_points(&ordering_points, None);

        // Populate the slices vector.
        let mut slices: Vec<Option<_>> = slices.into_iter().map(Some).collect();
        for i in order {
            if let Some(ex) = slices[i].take() {
                self.lslices.push(ex);
            }
        }
        // Upstream's `order` is always a permutation; anything it missed would be
        // silently dropped there, so append it rather than lose geometry.
        for slot in slices.iter_mut() {
            if let Some(ex) = slot.take() {
                self.lslices.push(ex);
            }
        }
    }

    /// `Layer::backup_untyped_slices()`.
    ///
    /// Upstream quirk, preserved: `layer_needs_raw_backup()` is hard-coded to
    /// `true` in this revision (BBS commented the real predicate out so that the
    /// raw slices are always available to the support generator), so the
    /// single-region shortcut is dead code. See [`layer_needs_raw_backup`].
    pub fn backup_untyped_slices(&mut self) {
        if layer_needs_raw_backup(self) {
            for layerm in &mut self.regions {
                layerm.raw_slices = surfaces_to_expolygons(&layerm.slices.surfaces);
            }
        } else {
            debug_assert_eq!(self.regions.len(), 1);
            self.regions[0].raw_slices.clear();
        }
    }

    /// `Layer::restore_untyped_slices()`.
    pub fn restore_untyped_slices(&mut self) {
        if layer_needs_raw_backup(self) {
            for layerm in &mut self.regions {
                let raw = layerm.raw_slices.clone();
                layerm.slices.set_expolygons_owned(raw, SurfaceType::Internal);
            }
        } else {
            debug_assert_eq!(self.regions.len(), 1);
            let lslices = self.lslices.clone();
            self.regions[0]
                .slices
                .set_expolygons_owned(lslices, SurfaceType::Internal);
        }
    }

    /// `Layer::restore_untyped_slices_no_extra_perimeters()`.
    ///
    /// Improves the robustness of `detect_surfaces_type()` when reslicing (working
    /// with typed slices), see upstream GH issue #7442.
    ///
    /// Upstream quirk, preserved: the `extra_perimeters` guard this function is
    /// named after is commented out in this revision ("BBS: remove
    /// extra_perimeters. Always false"), so it is byte-for-byte the same as
    /// [`Layer::restore_untyped_slices`].
    pub fn restore_untyped_slices_no_extra_perimeters(&mut self) {
        self.restore_untyped_slices();
    }

    /// `Layer::merged(float offset_scaled)`: the regions' slices merged into
    /// islands, used by the elephant foot compensation to trim the individual
    /// surfaces with the shrunk merged slices.
    ///
    /// Our users learned to bend Slic3r into producing empty volumes acting as
    /// subtracters, so a region is only added when it is non-empty in the sense of
    /// having shells, sparse infill or walls.
    pub fn merged(&self, mut offset_scaled: f32, region_configs: &[&PrintRegionConfig]) -> ExPolygons {
        debug_assert!(offset_scaled >= 0.0);
        // If no offset is set, apply an EPSILON offset before the union and revert
        // it afterwards.
        let mut offset_scaled2 = 0.0f32;
        if offset_scaled == 0.0 {
            offset_scaled = EPSILON as f32;
            offset_scaled2 = -(EPSILON as f32);
        }
        let mut polygons: Polygons = Polygons::new();
        for (i, layerm) in self.regions.iter().enumerate() {
            let Some(config) = region_configs.get(i) else {
                continue;
            };
            if config.bottom_shell_layers() > 0
                || config.top_shell_layers() > 0
                || config.sparse_infill_density() > 0.0
                || config.wall_loops() > 0
            {
                polygons.extend(offset(layerm.slices.surfaces.as_slice(), offset_scaled));
            }
        }
        let mut out = union_ex(polygons.as_slice());
        if offset_scaled2 != 0.0 {
            out = offset_ex(out.as_slice(), offset_scaled2);
        }
        out
    }

    /// `Layer::any_internal_region_slice_contains<T>(const T &item)`.
    pub fn any_internal_region_slice_contains_point(&self, pt: Point) -> bool {
        self.regions
            .iter()
            .any(|lr| lr.slices.any_internal_contains_point(pt))
    }

    /// `Layer::any_internal_region_slice_contains<Line>`.
    pub fn any_internal_region_slice_contains_line(&self, line: &crate::line::Line) -> bool {
        self.regions
            .iter()
            .any(|lr| lr.slices.any_internal_contains_line(line))
    }

    /// `Layer::any_internal_region_slice_contains<Polyline>`.
    pub fn any_internal_region_slice_contains_polyline(&self, pl: &crate::polyline::Polyline) -> bool {
        self.regions
            .iter()
            .any(|lr| lr.slices.any_internal_contains_polyline(pl))
    }

    /// `Layer::any_bottom_region_slice_contains<Point>`.
    pub fn any_bottom_region_slice_contains_point(&self, pt: Point) -> bool {
        self.regions
            .iter()
            .any(|lr| lr.slices.any_bottom_contains_point(pt))
    }

    /// `Layer::any_bottom_region_slice_contains<Line>`.
    pub fn any_bottom_region_slice_contains_line(&self, line: &crate::line::Line) -> bool {
        self.regions
            .iter()
            .any(|lr| lr.slices.any_bottom_contains_line(line))
    }

    /// `Layer::any_bottom_region_slice_contains<Polyline>`.
    pub fn any_bottom_region_slice_contains_polyline(&self, pl: &crate::polyline::Polyline) -> bool {
        self.regions
            .iter()
            .any(|lr| lr.slices.any_bottom_contains_polyline(pl))
    }

    // -----------------------------------------------------------------------
    // Generator entry points
    // -----------------------------------------------------------------------

    /// `Layer::make_perimeters()`.
    ///
    /// Perimeters are created cumulatively for all layer regions sharing the
    /// parameters that influence perimeters. The perimeter paths and the thin
    /// fills are assigned to the *first* compatible layer region, and the
    /// resulting fill surface is split back among the originating regions.
    ///
    /// `regions[i]` is the [`PrintRegion`] of `self.regions[i]`; `neighbours`
    /// carries the pieces of the layers above and below that upstream reaches
    /// through `Layer::lower_layer` / `Layer::upper_layer` (see
    /// [`LayerNeighbours`]). Returns the compatible groups it found, in the order
    /// they were generated.
    ///
    /// Upstream quirks, preserved and pinned by
    /// `make_perimeters_does_not_clear_the_group_leaders_fills`:
    ///
    /// * only the *followers* of a compatible group have `fills` cleared here —
    ///   the leader's `fills` survives until `Layer::make_fills` clears it;
    /// * in the single-region path `fill_no_overlap_expolygons` is *not* cleared
    ///   before the generator appends to it, so a second run accumulates. The
    ///   `posPerimeters` step is only re-entered after an invalidation that also
    ///   drops the layers, so upstream never observes it.
    #[allow(clippy::needless_range_loop)]
    pub fn make_perimeters(
        &mut self,
        regions: &[&PrintRegion],
        print_config: &PrintConfig,
        object_config: &PrintObjectConfig,
        neighbours: &LayerNeighbours<'_>,
    ) -> Result<Vec<Vec<usize>>, SlicingError> {
        // Keep track of the regions whose perimeters have already been generated.
        let n = self.regions.len();
        let mut done = vec![false; n];
        let mut groups: Vec<Vec<usize>> = Vec::new();

        for region_id in 0..n {
            if self.regions[region_id].slices.empty() {
                self.regions[region_id].perimeters.clear();
                self.regions[region_id].fills.clear();
                self.regions[region_id].thin_fills.clear();
                continue;
            }
            if done[region_id] {
                continue;
            }
            done[region_id] = true;
            let Some(this_region) = regions.get(region_id) else {
                continue;
            };

            // Find the compatible regions.
            let mut layerms = vec![region_id];
            for other_id in (region_id + 1)..n {
                if self.regions[other_id].slices.empty() {
                    continue;
                }
                let Some(other_region) = regions.get(other_id) else {
                    continue;
                };
                if is_perimeter_compatible(this_region.config(), other_region.config()) {
                    self.regions[other_id].perimeters.clear();
                    self.regions[other_id].fills.clear();
                    self.regions[other_id].thin_fills.clear();
                    layerms.push(other_id);
                    done[other_id] = true;
                }
            }

            if layerms.len() == 1 {
                // Optimization: a single region generates directly into itself.
                self.regions[region_id].fill_surfaces.clear();
                let out = self.run_perimeter_generator(
                    region_id,
                    &layerms,
                    None,
                    regions,
                    print_config,
                    object_config,
                    neighbours,
                )?;
                let layerm = &mut self.regions[region_id];
                layerm.perimeters = out.loops;
                layerm.thin_fills = out.gap_fill;
                layerm.fill_surfaces.append(out.fill_surfaces);
                layerm.fill_no_overlap_expolygons.extend(out.fill_no_overlap);
                layerm.fill_expolygons = surfaces_to_expolygons(&layerm.fill_surfaces.surfaces);
            } else {
                // Group the slices (surfaces) by their number of extra
                // perimeters, then merge each group. `std::map` iterates its keys
                // in ascending order, so the merged groups are appended in
                // ascending `extra_perimeters` order.
                let mut new_slices = SurfaceCollection::new();
                let mut layerm_config = layerms[0];
                {
                    let mut by_extra: BTreeMap<u16, Surfaces> = BTreeMap::new();
                    for &i in &layerms {
                        for surface in self.regions[i].slices.iter() {
                            by_extra
                                .entry(surface.extra_perimeters)
                                .or_default()
                                .push(surface.clone());
                        }
                        // Use the region with the highest infill rate: the
                        // generator decides on the gap fill based on the infill
                        // existence.
                        if regions[i].config().sparse_infill_density()
                            > regions[layerm_config].config().sparse_infill_density()
                        {
                            layerm_config = i;
                        }
                    }
                    for (_, surfaces) in by_extra {
                        let templ = surfaces[0].clone();
                        new_slices.append_expolygons_owned_templ(
                            offset_ex(surfaces.as_slice(), CLIPPER_SAFETY_OFFSET),
                            &templ,
                        );
                    }
                }

                let out = self.run_perimeter_generator(
                    layerm_config,
                    &layerms,
                    Some(&new_slices),
                    regions,
                    print_config,
                    object_config,
                    neighbours,
                )?;
                {
                    let layerm = &mut self.regions[layerm_config];
                    layerm.perimeters = out.loops;
                    layerm.thin_fills = out.gap_fill;
                }

                // Assign the fill surfaces back to each layer region.
                if !out.fill_surfaces.surfaces.is_empty() {
                    let templ = out.fill_surfaces.surfaces[0].clone();
                    for &i in &layerms {
                        let expp = intersection_ex(
                            out.fill_surfaces.surfaces.as_slice(),
                            self.regions[i].slices.surfaces.as_slice(),
                            ApplySafetyOffset::No,
                        );
                        let no_overlap = intersection_ex(
                            self.regions[i].slices.surfaces.as_slice(),
                            out.fill_no_overlap.as_slice(),
                            ApplySafetyOffset::No,
                        );
                        let layerm = &mut self.regions[i];
                        layerm.fill_expolygons = expp.clone();
                        layerm.fill_surfaces.set_expolygons_owned_templ(expp, &templ);
                        layerm.fill_no_overlap_expolygons = no_overlap;
                    }
                }
            }
            groups.push(layerms);
        }
        Ok(groups)
    }

    /// The body of `LayerRegion::make_perimeters(...)` for one compatible group:
    /// resolve the flows and the neighbouring slices and run
    /// [`crate::perimeter_generator::make_perimeters`].
    ///
    /// `dest` is upstream's `layerm_config`, the region the generator's
    /// `perimeters` / `thin_fills` belong to and whose config drives the run.
    /// `slices` is `None` for the single-region optimization (the destination's
    /// own `slices` are used) and `Some(new_slices)` for a merged group.
    #[allow(clippy::too_many_arguments)]
    fn run_perimeter_generator(
        &self,
        dest: usize,
        layerms: &[usize],
        slices: Option<&SurfaceCollection>,
        regions: &[&PrintRegion],
        print_config: &PrintConfig,
        object_config: &PrintObjectConfig,
        neighbours: &LayerNeighbours<'_>,
    ) -> Result<PerimeterGeneratorOutput, SlicingError> {
        use crate::flow::FlowRole;

        let layerm = &self.regions[dest];
        let region = regions[dest];
        let ctx = self.context(print_config, object_config);
        let spiral_mode = LayerRegion::spiral_mode_at_layer(region, &ctx);

        let flow = |role: FlowRole| -> Result<crate::flow::Flow, SlicingError> {
            layerm
                .flow(region, &ctx, role)
                .map_err(|e| SlicingError::slicing(e.to_string()))
        };
        let perimeter_flow = flow(FlowRole::Perimeter)?;
        let ext_perimeter_flow = flow(FlowRole::ExternalPerimeter)?;
        let solid_infill_flow = flow(FlowRole::SolidInfill)?;
        let overhang_flow = layerm
            .bridging_flow(region, &ctx, FlowRole::Perimeter, object_config.thick_bridges())
            .map_err(|e| SlicingError::slicing(e.to_string()))?;

        // `upper_slices_same_region` is the upper layer's region with the *same*
        // `print_object_region_id`, which upstream indexes `m_regions` with
        // directly.
        let upper_slices_same_region = neighbours.upper_region_slices.and_then(|ups| {
            let idx = region.print_object_region_id();
            if idx < 0 {
                None
            } else {
                ups.get(idx as usize)
            }
        });

        let compatible_regions = layerms
            .iter()
            .map(|&i| CompatibleRegion {
                config: regions[i].config(),
                slices: self.regions[i].slices.surfaces.as_slice(),
            })
            .collect();

        Ok(perimeter_generator::make_perimeters(MakePerimetersInput {
            slices: slices.unwrap_or(&layerm.slices),
            compatible_regions,
            upper_slices: neighbours.upper_lslices,
            upper_slices_same_region,
            lower_slices: neighbours.lower_lslices,
            layer_id: self.id,
            layer_height: self.height,
            slice_z: self.slice_z,
            perimeter_flow,
            ext_perimeter_flow,
            overhang_flow,
            solid_infill_flow,
            config: region.config(),
            object_config,
            print_config,
            spiral_mode,
        }))
    }

    /// `Layer::make_fills(FillAdaptive::Octree*, FillAdaptive::Octree*, FillLightning::Generator*)`.
    ///
    /// The body is [`crate::fill::fill::make_fill`]; upstream's three raw
    /// pointer arguments arrive bundled as
    /// [`crate::fill::fill::ObjectFillData`], which
    /// `PrintObject::prepare_adaptive_infill_data()` and
    /// `PrintObject::prepare_lightning_infill_data()` fill in.
    pub fn make_fills(
        &mut self,
        regions: &[PrintRegion],
        bbox: &BoundingBox,
        print_config: &PrintConfig,
        object_config: &PrintObjectConfig,
        object_fill_data: crate::fill::fill::ObjectFillData<'_>,
        object_trafo: crate::point::Transform3d,
    ) {
        for layerm in &mut self.regions {
            layerm.fills.clear();
        }
        let ctx = crate::fill::fill::FillContext {
            layer_id: self.id,
            print_z: self.print_z,
            height: self.height,
            print_config,
            object_config,
            object_fill_data,
            object_trafo,
        };
        let per_region = crate::fill::fill::make_fill(&self.regions, regions, bbox, &ctx);
        for (layerm, entities) in self.regions.iter_mut().zip(per_region) {
            layerm.fills.entities.extend(entities);
            // Unpack the thin fills: the G-code generator asserts every entry of
            // `LayerRegion::fills` is an `ExtrusionEntityCollection`.
            let thin_fills = std::mem::take(&mut layerm.thin_fills);
            crate::fill::fill::append_thin_fills(&thin_fills, &mut layerm.fills.entities);
            layerm.thin_fills = thin_fills;
        }
    }

    /// `Layer::make_ironing()`. The body is [`crate::fill::fill::make_ironing`].
    pub fn make_ironing(
        &mut self,
        regions: &[PrintRegion],
        bbox: &BoundingBox,
        print_config: &PrintConfig,
        object_config: &PrintObjectConfig,
        object_fill_data: crate::fill::fill::ObjectFillData<'_>,
    ) {
        let ctx = crate::fill::fill::FillContext {
            layer_id: self.id,
            print_z: self.print_z,
            height: self.height,
            print_config,
            object_config,
            // Only `rotation_template` is read, for `solid_infill_rotate_template`.
            object_fill_data,
            // `make_ironing` computes its own angle from `ironing_direction` and
            // never consults `align_infill_direction_to_model`, so the trafo is
            // unread here; the identity is the honest value, not a stand-in.
            object_trafo: crate::point::Transform3d::identity(),
        };
        let per_region = crate::fill::fill::make_ironing(
            &self.regions,
            regions,
            &self.lslices,
            bbox,
            self.upper_layer.is_some(),
            &ctx,
        );
        for (layerm, entities) in self.regions.iter_mut().zip(per_region) {
            layerm.fills.entities.extend(entities);
        }
    }

    /// `Layer::simplify_wall_extrusion_path()`.
    pub fn simplify_wall_extrusion_path(&mut self, print_config: &PrintConfig) {
        for layerm in &mut self.regions {
            layerm.simplify_wall_extrusion_entity(print_config);
        }
    }

    /// `Layer::simplify_infill_extrusion_path()`.
    pub fn simplify_infill_extrusion_path(&mut self, print_config: &PrintConfig) {
        for layerm in &mut self.regions {
            layerm.simplify_infill_extrusion_entity(print_config);
        }
    }

    /// `Layer::idx_higher_or_equal(begin, end, idx, fn_higher_equal)`.
    ///
    /// Finds the first item with a Z value at or above an internal threshold. With
    /// `idx == None` a binary search is used (the first of a batch of layers per
    /// thread-pool invocation); otherwise the search walks linearly upwards from
    /// `idx`, which is cheaper for the rest of the batch. Returns `len` when no
    /// such item exists.
    ///
    /// Upstream quirk, preserved: the binary search narrows to `idx_low + 1 <
    /// idx_high` and then *re-tests* both bounds, so a `fn_higher_equal` that is
    /// not monotone can return either bound.
    pub fn idx_higher_or_equal<T, F>(items: &[T], idx: Option<usize>, fn_higher_equal: F) -> usize
    where
        F: Fn(&T) -> bool,
    {
        let size = items.len();
        match idx {
            _ if size == 0 => 0,
            None => {
                // First of a batch: binary search.
                let mut idx_low = 0usize;
                let mut idx_high = size - 1;
                while idx_low + 1 < idx_high {
                    let idx_mid = (idx_low + idx_high) / 2;
                    if fn_higher_equal(&items[idx_mid]) {
                        idx_high = idx_mid;
                    } else {
                        idx_low = idx_mid;
                    }
                }
                if fn_higher_equal(&items[idx_low]) {
                    idx_low
                } else if fn_higher_equal(&items[idx_high]) {
                    idx_high
                } else {
                    size
                }
            }
            Some(mut idx) => {
                // Search incrementally, cheaper than a binary search.
                while idx < size && !fn_higher_equal(&items[idx]) {
                    idx += 1;
                }
                idx
            }
        }
    }
}

/// `layer_needs_raw_backup(const Layer*)`.
///
/// Upstream quirk, preserved: BBS commented out the real predicate
/// (`! (layer->regions().size() == 1 && (layer->id() > 0 || elefant_foot_compensation == 0))`)
/// and hard-coded `return true;` so that the raw slices are always available to
/// the support generator. The `else` branches of `backup_untyped_slices` /
/// `restore_untyped_slices` are therefore dead code; they are ported anyway so
/// that flipping this constant restores the upstream behaviour exactly.
#[inline]
pub fn layer_needs_raw_backup(_layer: &Layer) -> bool {
    true
}

/// `Layer::is_perimeter_compatible(const PrintRegion &a, const PrintRegion &b)`:
/// whether two regions can be printed in one continuous perimeter.
///
/// The comparison list is reproduced key for key, in upstream's order. Two of the
/// members are compared through `opt_serialize()` upstream because they are
/// `ConfigOptionFloatOrPercent`s whose `==` would compare the percent flag too;
/// that is reproduced here.
pub fn is_perimeter_compatible(config: &PrintRegionConfig, other: &PrintRegionConfig) -> bool {
    use crate::print_config::ConfigBase;
    config.wall_filament() == other.wall_filament()
        && config.wall_loops() == other.wall_loops()
        && config.wall_sequence() == other.wall_sequence()
        && config.is_infill_first() == other.is_infill_first()
        && config.inner_wall_speed() == other.inner_wall_speed()
        && config.outer_wall_speed() == other.outer_wall_speed()
        && config.small_perimeter_speed() == other.small_perimeter_speed()
        && config.gap_infill_speed() == other.gap_infill_speed()
        && config.filter_out_gap_fill() == other.filter_out_gap_fill()
        && config.detect_overhang_wall() == other.detect_overhang_wall()
        && config.overhang_reverse() == other.overhang_reverse()
        && config.overhang_reverse_threshold() == other.overhang_reverse_threshold()
        && config.wall_direction() == other.wall_direction()
        && config.opt_serialize("inner_wall_line_width").ok()
            == other.opt_serialize("inner_wall_line_width").ok()
        && config.opt_serialize("outer_wall_line_width").ok()
            == other.opt_serialize("outer_wall_line_width").ok()
        && config.detect_thin_wall() == other.detect_thin_wall()
        && config.infill_wall_overlap() == other.infill_wall_overlap()
        && config.top_bottom_infill_wall_overlap() == other.top_bottom_infill_wall_overlap()
        && config.seam_slope_type() == other.seam_slope_type()
        && config.seam_slope_conditional() == other.seam_slope_conditional()
        && config.scarf_angle_threshold() == other.scarf_angle_threshold()
        && config.scarf_overhang_threshold() == other.scarf_overhang_threshold()
        && config.scarf_joint_speed() == other.scarf_joint_speed()
        && config.scarf_joint_flow_ratio() == other.scarf_joint_flow_ratio()
        && config.seam_slope_start_height() == other.seam_slope_start_height()
        && config.seam_slope_entire_loop() == other.seam_slope_entire_loop()
        && config.seam_slope_min_length() == other.seam_slope_min_length()
        && config.seam_slope_steps() == other.seam_slope_steps()
        && config.seam_slope_inner_walls() == other.seam_slope_inner_walls()
}

/// Link a freshly built layer vector: set every layer's `lower_layer` /
/// `upper_layer` to its neighbours' indices.
///
/// Upstream does this inline in `PrintObject::slice()` / `new_layers()` by
/// assigning the raw pointers. Provided here so that the `PrintObject` wave has
/// one obvious place to call.
pub fn link_layers(layers: &mut [Layer]) {
    let n = layers.len();
    for (i, layer) in layers.iter_mut().enumerate() {
        layer.lower_layer = if i == 0 { None } else { Some(i - 1) };
        layer.upper_layer = if i + 1 == n { None } else { Some(i + 1) };
    }
}

/// `SupportInnerType`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SupportInnerType {
    #[default]
    Normal,
    Tree,
}

/// `SupportLayer::AreaType`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(i32)]
pub enum SupportAreaType {
    Base = 0,
    Roof = 1,
    Floor = 2,
    Roof1stLayer = 3,
}

/// `SupportLayer::AreaGroup`.
///
/// Upstream stores `ExPolygon *area` pointing into one of the sibling area
/// vectors; here it is an index pair (`area_type` says which vector, `area_idx`
/// which element), because a raw interior pointer is not expressible in safe Rust.
#[derive(Debug, Clone, Copy)]
pub struct AreaGroup {
    pub area_type: SupportAreaType,
    pub area_idx: usize,
    pub interface_id: i32,
    /// Distance to the top, in mm.
    pub dist_to_top: CoordF,
    pub need_infill: bool,
    pub need_extra_wall: bool,
}

impl AreaGroup {
    /// `AreaGroup(ExPolygon *a, int t, coordf_t d)`.
    pub fn new(area_type: SupportAreaType, area_idx: usize, dist_to_top: CoordF) -> Self {
        Self {
            area_type,
            area_idx,
            interface_id: 0,
            dist_to_top,
            need_infill: false,
            need_extra_wall: false,
        }
    }
}

/// `Slic3r::SupportLayer : public Layer`.
///
/// C++ inheritance becomes composition: [`SupportLayer::layer`] is the base.
/// `has_extrusions()` is virtual upstream and *overridden* here to look at
/// `support_fills` only, which is what [`SupportLayer::has_extrusions`] does.
#[derive(Debug, Clone, Default)]
pub struct SupportLayer {
    /// The `Layer` base sub-object.
    pub layer: Layer,

    /// Polygons covered by the supports: base, interface and contact areas. Used
    /// to suppress retraction when moving for a support extrusion over them.
    pub support_islands: ExPolygons,
    /// Extrusion paths for the support base, interface and contacts.
    pub support_fills: ExtrusionEntityCollection,
    pub support_type: SupportInnerType,

    /// For tree supports.
    pub base_areas: ExPolygons,
    pub roof_areas: ExPolygons,
    /// The layer just below the roof. With PolySupport this layer should be
    /// printed with regular material.
    pub roof_1st_layer: ExPolygons,
    pub floor_areas: ExPolygons,
    /// The areas in the gap between the support roof and the overhang.
    pub roof_gap_areas: ExPolygons,
    pub area_groups: Vec<AreaGroup>,

    /// Zero-based index of an interface layer, used to alternate the direction of
    /// interface / contact layers (`m_interface_id`).
    interface_id: usize,
}

impl SupportLayer {
    /// `SupportLayer(size_t id, size_t interface_id, PrintObject*, coordf_t height, coordf_t print_z, coordf_t slice_z)`.
    pub fn new(id: usize, interface_id: usize, height: CoordF, print_z: CoordF, slice_z: CoordF) -> Self {
        Self {
            layer: Layer::new(id, height, print_z, slice_z),
            interface_id,
            support_type: SupportInnerType::Normal,
            ..Default::default()
        }
    }

    /// `SupportLayer::interface_id()`.
    #[inline]
    pub fn interface_id(&self) -> usize {
        self.interface_id
    }

    /// `SupportLayer::has_extrusions()` (overrides `Layer::has_extrusions`).
    #[inline]
    pub fn has_extrusions(&self) -> bool {
        !self.support_fills.is_empty()
    }

    /// `SupportLayer::simplify_support_extrusion_path()`.
    ///
    /// `Layer::simplify_support_entity_collection` (Layer.cpp:305-367), over
    /// `support_fills`, through [`crate::layer_region::simplify_entity_collection`]
    /// with the support tolerance `SCALED_SUPPORT_RESOLUTION`.
    pub fn simplify_support_extrusion_path(&mut self, print_config: &PrintConfig) {
        crate::layer_region::simplify_entity_collection(&mut self.support_fills, print_config, true);
    }
}

/// `zs_from_layers(const LayerContainer &layers)`.
pub fn zs_from_layers(layers: &[Layer]) -> Vec<f32> {
    layers.iter().map(|l| l.slice_z as f32).collect()
}

/// `BoundingBox get_extents(const LayerRegionPtrs &layer_regions)` applied to a
/// whole layer.
pub fn get_extents(layer: &Layer) -> BoundingBox {
    crate::layer_region::get_extents_regions(layer.regions())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::ConfigOption;
    use crate::expolygon::ExPolygon;
    use crate::libslic3r::unscale;
    use crate::polygon::Polygon;

    fn sp(x: f64, y: f64) -> Point {
        Point::new_scale(x, y)
    }

    fn square(cx: f64, cy: f64, s: f64) -> ExPolygon {
        let h = s / 2.0;
        ExPolygon::from_contour(Polygon::from_points(vec![
            sp(cx - h, cy - h),
            sp(cx + h, cy - h),
            sp(cx + h, cy + h),
            sp(cx - h, cy + h),
        ]))
    }

    #[test]
    fn a_fresh_layer_is_empty_and_unlinked() {
        let l = Layer::new(3, 0.2, 0.8, 0.7);
        assert_eq!(l.id(), 3);
        assert!(l.empty());
        assert!(!l.has_extrusions());
        assert!(l.upper_layer.is_none() && l.lower_layer.is_none());
        assert!((l.bottom_z() - 0.6).abs() < 1e-12);
    }

    #[test]
    fn add_region_appends_and_returns_its_index() {
        let mut l = Layer::new(0, 0.2, 0.2, 0.1);
        assert_eq!(l.add_region(0), 0);
        assert_eq!(l.add_region(5), 1);
        assert_eq!(l.region_count(), 2);
        assert_eq!(l.get_region(1).region_id(), 5);
    }

    #[test]
    fn make_slices_of_a_single_region_takes_its_surfaces() {
        let mut l = Layer::new(0, 0.2, 0.2, 0.1);
        let r = l.add_region(0);
        l.get_region_mut(r).slices.append_expolygons(
            &[square(0.0, 0.0, 10.0), square(30.0, 0.0, 10.0)],
            SurfaceType::Internal,
        );
        l.make_slices();
        assert_eq!(l.lslices.len(), 2);
        let total: f64 = l.lslices.iter().map(|e| e.area()).sum::<f64>() * unscale(1) * unscale(1);
        assert!((total - 200.0).abs() < 1e-6, "{total}");
    }

    #[test]
    fn make_slices_unions_multiple_regions_and_chains_them() {
        let mut l = Layer::new(0, 0.2, 0.2, 0.1);
        let a = l.add_region(0);
        l.get_region_mut(a)
            .slices
            .append_expolygons(&[square(0.0, 0.0, 10.0)], SurfaceType::Internal);
        let b = l.add_region(1);
        l.get_region_mut(b)
            .slices
            .append_expolygons(&[square(8.0, 0.0, 10.0)], SurfaceType::Internal);
        l.make_slices();
        // The two overlapping squares merge into one island.
        assert_eq!(l.lslices.len(), 1);
    }

    #[test]
    fn make_slices_orders_islands_by_shortest_traverse() {
        let mut l = Layer::new(0, 0.2, 0.2, 0.1);
        let r = l.add_region(0);
        // Islands deliberately out of spatial order.
        l.get_region_mut(r).slices.append_expolygons(
            &[
                square(60.0, 0.0, 4.0),
                square(0.0, 0.0, 4.0),
                square(30.0, 0.0, 4.0),
            ],
            SurfaceType::Internal,
        );
        l.make_slices();
        assert_eq!(l.lslices.len(), 3);
        // Consecutive islands are neighbours: the chained travel is monotone in x.
        let xs: Vec<f64> = l
            .lslices
            .iter()
            .map(|e| unscale(crate::polygon::get_extents(&e.contour).center().x))
            .collect();
        let sorted_up = xs.windows(2).all(|w| w[0] <= w[1]);
        let sorted_down = xs.windows(2).all(|w| w[0] >= w[1]);
        assert!(sorted_up || sorted_down, "islands not chained: {xs:?}");
    }

    #[test]
    fn backup_and_restore_untyped_slices_round_trip() {
        let mut l = Layer::new(0, 0.2, 0.2, 0.1);
        let r = l.add_region(0);
        l.get_region_mut(r)
            .slices
            .append_expolygons(&[square(0.0, 0.0, 10.0)], SurfaceType::Top);

        l.backup_untyped_slices();
        assert_eq!(l.get_region(r).raw_slices.len(), 1);

        // Retype the slices, then restore: everything comes back as internal with
        // the original geometry.
        l.get_region_mut(r).slices.set_type(SurfaceType::Bottom);
        l.restore_untyped_slices();
        assert!(l
            .get_region(r)
            .slices
            .iter()
            .all(|s| s.surface_type == SurfaceType::Internal));
        let area = l.get_region(r).slices.area() * unscale(1) * unscale(1);
        assert!((area - 100.0).abs() < 1e-6);
    }

    #[test]
    fn layer_needs_raw_backup_is_hardcoded_true() {
        // Upstream quirk: BBS commented the predicate out. A single-region layer
        // still gets a raw backup.
        let mut l = Layer::new(0, 0.2, 0.2, 0.1);
        let r = l.add_region(0);
        l.get_region_mut(r)
            .slices
            .append_expolygons(&[square(0.0, 0.0, 10.0)], SurfaceType::Internal);
        assert!(layer_needs_raw_backup(&l));
        l.backup_untyped_slices();
        assert!(!l.get_region(r).raw_slices.is_empty());
    }

    #[test]
    fn merged_unions_the_regions_that_print_something() {
        let cfg = PrintRegionConfig::defaults();
        let mut l = Layer::new(0, 0.2, 0.2, 0.1);
        let a = l.add_region(0);
        l.get_region_mut(a)
            .slices
            .append_expolygons(&[square(0.0, 0.0, 10.0)], SurfaceType::Internal);
        let b = l.add_region(1);
        l.get_region_mut(b)
            .slices
            .append_expolygons(&[square(8.0, 0.0, 10.0)], SurfaceType::Internal);
        let merged = l.merged(0.0, &[&cfg, &cfg]);
        assert_eq!(merged.len(), 1);

        // A region with no shells, no infill and no walls is skipped.
        let mut empty_cfg = PrintRegionConfig::defaults();
        empty_cfg.set_option("bottom_shell_layers", ConfigOption::Int(0));
        empty_cfg.set_option("top_shell_layers", ConfigOption::Int(0));
        empty_cfg.set_option("sparse_infill_density", ConfigOption::Percent(0.0));
        empty_cfg.set_option("wall_loops", ConfigOption::Int(0));
        let merged = l.merged(0.0, &[&cfg, &empty_cfg]);
        let area = merged.iter().map(|e| e.area()).sum::<f64>() * unscale(1) * unscale(1);
        assert!((area - 100.0).abs() < 0.01, "area {area}");
    }

    #[test]
    fn any_internal_region_slice_contains_dispatches_over_regions() {
        let mut l = Layer::new(0, 0.2, 0.2, 0.1);
        let a = l.add_region(0);
        l.get_region_mut(a)
            .slices
            .append_expolygons(&[square(0.0, 0.0, 10.0)], SurfaceType::Top);
        let b = l.add_region(1);
        l.get_region_mut(b)
            .slices
            .append_expolygons(&[square(30.0, 0.0, 10.0)], SurfaceType::Internal);

        // Only the second region's surface is internal.
        assert!(!l.any_internal_region_slice_contains_point(sp(0.0, 0.0)));
        assert!(l.any_internal_region_slice_contains_point(sp(30.0, 0.0)));
        // Top surfaces are not "bottom" either.
        assert!(!l.any_bottom_region_slice_contains_point(sp(0.0, 0.0)));
    }

    #[test]
    fn is_perimeter_compatible_compares_the_listed_keys() {
        let a = PrintRegionConfig::defaults();
        let b = PrintRegionConfig::defaults();
        assert!(is_perimeter_compatible(&a, &b));

        let mut c = PrintRegionConfig::defaults();
        c.set_option("wall_loops", ConfigOption::Int(9));
        assert!(!is_perimeter_compatible(&a, &c));

        // A key that is not on the list does not break compatibility.
        let mut d = PrintRegionConfig::defaults();
        d.set_option("bottom_shell_layers", ConfigOption::Int(9));
        assert!(is_perimeter_compatible(&a, &d));
    }

    #[test]
    fn make_perimeters_groups_compatible_regions() {
        let r0 = PrintRegion::default();
        let r1 = PrintRegion::default();
        let mut cfg = PrintRegionConfig::defaults();
        cfg.set_option("wall_loops", ConfigOption::Int(9));
        let r2 = PrintRegion::new(cfg);

        let mut l = Layer::new(0, 0.2, 0.2, 0.1);
        for i in 0..3 {
            let r = l.add_region(i);
            l.get_region_mut(r)
                .slices
                .append_expolygons(&[square(i as f64 * 20.0, 0.0, 10.0)], SurfaceType::Internal);
        }
        let pc = PrintConfig::defaults();
        let oc = PrintObjectConfig::defaults();
        let groups = l
            .make_perimeters(&[&r0, &r1, &r2], &pc, &oc, &LayerNeighbours::default())
            .expect("perimeters");
        // 0 and 1 share a config, 2 differs.
        assert_eq!(groups, vec![vec![0, 1], vec![2]]);
        // The generator now really runs: every group's leader has loops, and the
        // fill surfaces it left behind are what the infill passes read.
        assert!(!l.get_region(0).perimeters.entities.is_empty());
        assert!(!l.get_region(2).perimeters.entities.is_empty());
        assert!(!l.get_region(0).fill_expolygons.is_empty());
    }

    /// The perimeter generator is what produces `fill_expolygons`, and
    /// `LayerRegion::slices_to_fill_surfaces_clipped` trims `slices` by them. The
    /// pipeline used to assert this stayed empty; it must not any more.
    #[test]
    fn make_perimeters_fills_the_fill_surfaces_of_a_single_region() {
        let r0 = PrintRegion::default();
        let mut l = Layer::new(0, 0.2, 0.2, 0.1);
        let r = l.add_region(0);
        l.get_region_mut(r)
            .slices
            .append_expolygons(&[square(0.0, 0.0, 20.0)], SurfaceType::Internal);
        let pc = PrintConfig::defaults();
        let oc = PrintObjectConfig::defaults();
        let groups = l
            .make_perimeters(&[&r0], &pc, &oc, &LayerNeighbours::default())
            .expect("perimeters");
        assert_eq!(groups, vec![vec![0]]);
        assert!(!l.get_region(r).perimeters.entities.is_empty());
        assert!(!l.get_region(r).fill_surfaces.empty());
        assert!(!l.get_region(r).fill_expolygons.is_empty());
    }

    /// Upstream quirk: `Layer::make_perimeters` clears `fills` only for the
    /// *followers* of a compatible group. The group leader keeps whatever it had
    /// until `Layer::make_fills` clears it.
    #[test]
    fn make_perimeters_does_not_clear_the_group_leaders_fills() {
        let r0 = PrintRegion::default();
        let r1 = PrintRegion::default();
        let mut l = Layer::new(0, 0.2, 0.2, 0.1);
        for i in 0..2 {
            let r = l.add_region(i);
            let lr = l.get_region_mut(r);
            lr.slices
                .append_expolygons(&[square(i as f64 * 30.0, 0.0, 20.0)], SurfaceType::Internal);
            lr.fills
                .append_entity(crate::extrusion_entity::ExtrusionEntity::Collection(
                    ExtrusionEntityCollection::new(),
                ));
        }
        let pc = PrintConfig::defaults();
        let oc = PrintObjectConfig::defaults();
        l.make_perimeters(&[&r0, &r1], &pc, &oc, &LayerNeighbours::default())
            .expect("perimeters");
        assert_eq!(l.get_region(0).fills.entities.len(), 1, "leader keeps its fills");
        assert!(l.get_region(1).fills.entities.is_empty(), "follower is cleared");
    }

    #[test]
    fn make_perimeters_clears_empty_regions() {
        let r0 = PrintRegion::default();
        let mut l = Layer::new(0, 0.2, 0.2, 0.1);
        let r = l.add_region(0);
        l.get_region_mut(r)
            .perimeters
            .append_entity(crate::extrusion_entity::ExtrusionEntity::Collection(
                ExtrusionEntityCollection::new(),
            ));
        // No slices -> the region is cleared and produces no group.
        let pc = PrintConfig::defaults();
        let oc = PrintObjectConfig::defaults();
        let groups = l
            .make_perimeters(&[&r0], &pc, &oc, &LayerNeighbours::default())
            .expect("perimeters");
        assert!(groups.is_empty());
        assert!(l.get_region(r).perimeters.entities.is_empty());
    }

    #[test]
    fn link_layers_wires_the_neighbours() {
        let mut layers: Vec<Layer> = (0..4)
            .map(|i| Layer::new(i, 0.2, 0.2 * (i as f64 + 1.0), 0.2 * (i as f64) + 0.1))
            .collect();
        link_layers(&mut layers);
        assert_eq!(layers[0].lower_layer, None);
        assert_eq!(layers[0].upper_layer, Some(1));
        assert_eq!(layers[2].lower_layer, Some(1));
        assert_eq!(layers[3].upper_layer, None);
    }

    #[test]
    fn idx_higher_or_equal_binary_and_linear_agree() {
        let zs: Vec<f64> = (0..20).map(|i| i as f64 * 0.2).collect();
        for threshold in [-1.0, 0.0, 0.5, 1.9, 3.79, 100.0] {
            let pred = |z: &f64| *z >= threshold;
            let binary = Layer::idx_higher_or_equal(&zs, None, pred);
            let linear = Layer::idx_higher_or_equal(&zs, Some(0), pred);
            assert_eq!(binary, linear, "threshold {threshold}");
        }
        // Nothing at or above the threshold -> len.
        assert_eq!(
            Layer::idx_higher_or_equal(&zs, Some(0), |z: &f64| *z >= 100.0),
            zs.len()
        );
        // An empty container is always index 0.
        let empty: Vec<f64> = Vec::new();
        assert_eq!(Layer::idx_higher_or_equal(&empty, None, |_| true), 0);
    }

    #[test]
    fn zs_from_layers_reads_slice_z() {
        let layers: Vec<Layer> = (0..3)
            .map(|i| Layer::new(i, 0.2, 0.2 * (i as f64 + 1.0), 0.2 * (i as f64) + 0.1))
            .collect();
        let zs = zs_from_layers(&layers);
        assert_eq!(zs.len(), 3);
        assert!((zs[1] - 0.3).abs() < 1e-6);
    }

    #[test]
    fn support_layer_has_extrusions_looks_at_support_fills_only() {
        let mut sl = SupportLayer::new(2, 1, 0.2, 0.6, 0.5);
        assert_eq!(sl.layer.id(), 2);
        assert_eq!(sl.interface_id(), 1);
        assert!(!sl.has_extrusions());
        sl.support_fills
            .append_entity(crate::extrusion_entity::ExtrusionEntity::Collection(
                ExtrusionEntityCollection::new(),
            ));
        assert!(sl.has_extrusions());
        // The base layer still reports no extrusions of its own.
        assert!(!sl.layer.has_extrusions());
    }

    #[test]
    fn get_extents_of_a_layer_spans_all_regions() {
        let mut l = Layer::new(0, 0.2, 0.2, 0.1);
        let a = l.add_region(0);
        l.get_region_mut(a)
            .slices
            .append_expolygons(&[square(0.0, 0.0, 10.0)], SurfaceType::Internal);
        let b = l.add_region(1);
        l.get_region_mut(b)
            .slices
            .append_expolygons(&[square(30.0, 0.0, 10.0)], SurfaceType::Internal);
        let bbox = get_extents(&l);
        assert_eq!(bbox.min, sp(-5.0, -5.0));
        assert_eq!(bbox.max, sp(35.0, 5.0));
    }
}
