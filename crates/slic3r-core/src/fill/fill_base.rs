//! Port of libslic3r/Fill/FillBase.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! # Class -> trait
//!
//! Upstream `Slic3r::Fill` is an abstract base class that carries both data
//! (`layer_id`, `z`, `spacing`, `angle`, ...) and virtuals. Rust has no
//! inheritance, so the data half becomes [`FillBase`] (held by value inside every
//! concrete generator) and the virtual half becomes the [`Fill`] trait, whose
//! `base()` / `base_mut()` accessors take the place of `this->spacing` and
//! friends. [`Fill::fill_surface`], [`Fill::fill_surface_extrusion`] and
//! [`Fill::infill_direction`] are provided as default methods with exactly the
//! upstream bodies, so a generator only has to implement `fill_surface_single`.
//!
//! `Fill *clone()` exists upstream only so that `Fill.cpp` can duplicate a filler
//! per thread; here the generators are cheap to construct from
//! [`new_from_type`], so it is not ported.
//!
//! # Lifetimes
//!
//! `Fill::print_config`, `Fill::print_object_config` and `FillParams::config` are
//! raw borrowed pointers upstream. They stay borrows here, which pushes a
//! lifetime parameter onto [`FillBase`], [`FillParams`] and [`Fill`]. A
//! `Box<dyn Fill<'a> + 'a>` is what [`new_from_type`] hands back.
//!
//! # Not ported
//!
//! * `export_infill_to_svg`, `export_partial_infill_to_svg` — debug SVG dumps.
//! * `Fill::new_from_type(const std::string&)` — use
//!   `InfillPattern::from_config_str` plus [`new_from_type`].

use std::f64::consts::PI;

use crate::bounding_box::{BoundingBox, BoundingBoxf};
use crate::clipper_utils::{
    diff_ex, intersection_ex, offset2_ex, offset_ex, opening_ex, union_ex, ApplySafetyOffset,
    CLIPPER_SAFETY_OFFSET, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT,
};
use crate::edge_grid;
use crate::expolygon::ExPolygon;
use crate::extrusion_entity::{extrusion_entities_append_paths, ExtrusionEntities, ExtrusionEntity};
use crate::extrusion_entity_collection::ExtrusionEntityCollection;
use crate::extrusion_role::{is_bridge, ExtrusionRole};
use crate::flow::Flow;
use crate::geometry::circle::ray_circle_intersections_r2_lv2_c;
use crate::geometry::liang_barsky_line_clipping_interval;
use crate::libslic3r::{scale_, scaled_epsilon, CoordF, CoordT, INSET_OVERLAP_TOLERANCE};
use crate::line::line_alg;
use crate::multipoint::MultiPoint;
use crate::point::{lerp_point, perp, Point, Points, Vec2d};
use crate::polygon::Polygon;
use crate::polyline::{Polyline, Polylines};
use crate::print_config::{GapFillTarget, InfillPattern, PrintConfig, PrintObjectConfig, PrintRegionConfig};
use crate::shortest_path::{chain_points, chain_polylines};
use crate::surface::{Surface, SurfaceType};

use super::fill_3d_honeycomb::Fill3DHoneycomb;
use super::fill_concentric::FillConcentric;
use super::fill_concentric_internal::FillConcentricInternal;
use super::fill_cross_hatch::FillCrossHatch;
use super::fill_gyroid::FillGyroid;
use super::fill_honeycomb::FillHoneycomb;
use super::fill_line::FillLine;
use super::fill_plane_path::{FillArchimedeanChords, FillHilbertCurve, FillOctagramSpiral};
use super::fill_rectilinear::{
    FillAlignedRectilinear, FillCrossZag, FillCubic, FillGrid, FillLateralHoneycomb, FillLateralLattice,
    FillLockedZag, FillMonotonic, FillMonotonicLines, FillQuarterCubic, FillRectilinear, FillStars,
    FillSupportBase, FillTriangles, FillZigZag,
};
use super::fill_tpms_d::FillTpmsD;
use super::fill_tpms_fk::FillTpmsFK;

/// `SCALED_EPSILON`.
#[inline]
pub(crate) fn scaled_eps() -> f64 {
    scaled_epsilon()
}

/// `Slic3r::InfillFailedException`. Infill shall never fail, so upstream
/// classifies it as a `RuntimeError`, catches it in `fill_surface_extrusion` and
/// silently drops the surface.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InfillFailedException;

/// `Fill::infill_anchor`: BBS, 400% of `sparse_infill_line_width`.
pub const INFILL_ANCHOR: f32 = 400.0;
/// `Fill::infill_anchor_max`: BBS, 20 mm.
pub const INFILL_ANCHOR_MAX: f32 = 20.0;

// ---------------------------------------------------------------------------
// FillParams
// ---------------------------------------------------------------------------

/// `Slic3r::FillParams`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FillParams<'a> {
    /// Fill density, fraction in `<0, 1>`.
    pub density: f32,
    pub multiline: i32,
    /// Length of an infill anchor along the perimeter. 1000 mm is roughly the
    /// maximum length line that fits into a 32 bit `coord_t`.
    pub anchor_length: f32,
    pub anchor_length_max: f32,
    /// G-code resolution.
    pub resolution: f64,
    /// Don't adjust spacing to fill the space evenly.
    pub dont_adjust: bool,
    /// Monotonic infill - strictly left to right for better surface quality of
    /// top infills.
    pub monotonic: bool,
    /// For Honeycomb: we were requested to complete each loop; in this case we
    /// don't try to make more continuous paths.
    pub complete: bool,
    /// For Concentric infill, to switch between Classic and Arachne.
    pub use_arachne: bool,
    /// Layer height for Concentric infill with Arachne.
    pub layer_height: CoordF,
    /// For lateral lattice.
    pub lateral_lattice_angle_1: CoordF,
    pub lateral_lattice_angle_2: CoordF,
    pub pattern: InfillPattern,
    /// For lateral honeycomb.
    pub infill_overhang_angle: f32,
    pub flow: Flow,
    pub extrusion_role: ExtrusionRole,
    pub using_internal_flow: bool,
    /// BBS: only used for the new top surface pattern.
    pub no_extrusion_overlap: f32,
    pub config: Option<&'a PrintRegionConfig>,
    /// Do not sort the lines, just simply connect them.
    pub dont_sort: bool,
    pub can_reverse: bool,
    /// Move infill to get the cross zag pattern.
    pub horiz_move: f32,
    pub symmetric_infill_y_axis: bool,
    pub symmetric_y_axis: CoordT,
    pub locked_zag: bool,
    pub infill_lock_depth: f32,
    pub skin_infill_depth: f32,
}

impl Default for FillParams<'_> {
    fn default() -> Self {
        FillParams {
            density: 0.0,
            multiline: 1,
            anchor_length: 1000.0,
            anchor_length_max: 1000.0,
            resolution: 0.0125,
            dont_adjust: true,
            monotonic: false,
            complete: false,
            use_arachne: false,
            layer_height: 0.0,
            lateral_lattice_angle_1: 0.0,
            lateral_lattice_angle_2: 0.0,
            pattern: InfillPattern::Rectilinear,
            infill_overhang_angle: 60.0,
            flow: Flow::default(),
            extrusion_role: ExtrusionRole::None,
            using_internal_flow: false,
            no_extrusion_overlap: 0.0,
            config: None,
            dont_sort: false,
            can_reverse: true,
            horiz_move: 0.0,
            symmetric_infill_y_axis: false,
            symmetric_y_axis: 0,
            locked_zag: false,
            infill_lock_depth: 0.0,
            skin_infill_depth: 0.0,
        }
    }
}

impl FillParams<'_> {
    #[inline]
    pub fn full_infill(&self) -> bool {
        self.density > 0.9999
    }
    /// Don't connect the fill lines around the inner perimeter.
    #[inline]
    pub fn dont_connect(&self) -> bool {
        self.anchor_length_max < 0.05
    }
}

/// `Slic3r::LockRegionParam`. The maps are keyed by `float` / `Flow` upstream,
/// which are not `Ord` here, so they are association lists that `group_fills`
/// keeps in the maps' key order: ascending density, and ascending
/// `Flow::mm3_per_mm()` (`Flow::operator<`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct LockRegionParam {
    pub skin_density_params: Vec<(f32, crate::expolygon::ExPolygons)>,
    pub skeleton_density_params: Vec<(f32, crate::expolygon::ExPolygons)>,
    pub skin_flow_params: Vec<(Flow, crate::expolygon::ExPolygons)>,
    pub skeleton_flow_params: Vec<(Flow, crate::expolygon::ExPolygons)>,
}

// ---------------------------------------------------------------------------
// FillBase: the data members of Slic3r::Fill
// ---------------------------------------------------------------------------

/// The data half of `Slic3r::Fill`.
#[derive(Debug, Clone, PartialEq)]
pub struct FillBase<'a> {
    /// Index of the layer. `usize::MAX` is upstream's `size_t(-1)`.
    pub layer_id: usize,
    /// Z coordinate of the top print surface, in unscaled coordinates.
    pub z: CoordF,
    /// In unscaled coordinates.
    pub spacing: CoordF,
    /// Infill / perimeter overlap, in unscaled coordinates.
    pub overlap: CoordF,
    /// In radians, ccw, 0 = East. `f32::MAX` means "undefined".
    pub angle: f32,
    /// Orca: `is_using_template_angle`.
    pub is_using_template_angle: bool,
    /// In scaled coordinates. Maximum length of a perimeter segment connecting
    /// two infill lines. Zero means unlimited.
    pub link_max_length: CoordT,
    /// In scaled coordinates. Used by the concentric infill pattern to clip the
    /// loops to create extrusion paths.
    pub loop_clipping: CoordT,
    /// In scaled coordinates. Bounding box of the 2D projection of the object.
    pub bounding_box: BoundingBox,
    /// `PrintConfig` and `PrintObjectConfig` are used by infills that use Arachne
    /// (Concentric and FillEnsuring), and by the gap fill.
    pub print_config: Option<&'a PrintConfig>,
    pub print_object_config: Option<&'a PrintObjectConfig>,
    /// BBS: all no-overlap expolygons in the same layer.
    pub no_overlap_expolygons: crate::expolygon::ExPolygons,
}

impl Default for FillBase<'_> {
    /// The protected `Fill::Fill()` constructor.
    fn default() -> Self {
        FillBase {
            layer_id: usize::MAX,
            z: 0.0,
            spacing: 0.0,
            overlap: 0.0,
            // Initial angle is undefined.
            angle: f32::MAX,
            is_using_template_angle: false,
            link_max_length: 0,
            loop_clipping: 0,
            // The initial bounding box is empty, therefore undefined.
            bounding_box: BoundingBox::from_min_max(Point::new(0, 0), Point::new(-1, -1)),
            print_config: None,
            print_object_config: None,
            no_overlap_expolygons: Vec::new(),
        }
    }
}

impl<'a> FillBase<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    /// `Fill::set_bounding_box`.
    #[inline]
    pub fn set_bounding_box(&mut self, bbox: &BoundingBox) {
        self.bounding_box = *bbox;
    }

    /// The extended bounding box of the whole object that covers any rotation of
    /// every layer (`Fill::extended_object_bounding_box`).
    pub fn extended_object_bounding_box(&self) -> BoundingBox {
        let mut out = self.bounding_box;
        out.merge(Point::new(out.min.y, out.min.x));
        out.merge(Point::new(out.max.y, out.max.x));
        // The bounding box is scaled by sqrt(2.) so that it covers any possible
        // rotation.
        out.scaled(std::f64::consts::SQRT_2)
    }
}

/// `empty(const BoundingBox&)`: upstream's emptiness test for a bounding box
/// initialised to `(0, 0) - (-1, -1)`.
#[inline]
pub fn bbox_empty(bbox: &BoundingBox) -> bool {
    bbox.min.x > bbox.max.x || bbox.min.y > bbox.max.y
}

// ---------------------------------------------------------------------------
// The Fill trait
// ---------------------------------------------------------------------------

/// The virtual half of `Slic3r::Fill`.
pub trait Fill<'a> {
    fn base(&self) -> &FillBase<'a>;
    fn base_mut(&mut self) -> &mut FillBase<'a>;

    /// Use bridge flow for the fill?
    fn use_bridge_flow(&self) -> bool {
        false
    }

    /// Do not sort the fill lines to optimize the print head path?
    fn no_sort(&self) -> bool {
        false
    }

    /// `Fill::is_self_crossing()`.
    fn is_self_crossing(&self) -> bool;

    /// Return true if infill has a consistent pattern between layers.
    fn has_consistent_pattern(&self) -> bool {
        false
    }

    /// `Fill::set_lock_region_param()`. Only `FillLockedZag` overrides it.
    fn set_lock_region_param(&mut self, _lock_param: &LockRegionParam) {}

    /// `Fill::_layer_angle(size_t idx)`.
    fn layer_angle(&self, idx: usize) -> f32 {
        if self.base().is_using_template_angle {
            0.0
        } else if idx & 1 != 0 {
            (PI / 2.0) as f32
        } else {
            0.0
        }
    }

    /// `Fill::_infill_direction(const Surface*)`: orientation of the infill and
    /// the reference point of the infill pattern. For a normal print the
    /// reference point is the center of the bounding box of the STL.
    fn infill_direction(&self, surface: &Surface) -> (f32, Point) {
        let base = self.base();
        // set infill angle
        let mut out_angle = base.angle;
        if out_angle == f32::MAX {
            // FIXME Vojtech: Add a warning?
            out_angle = 0.0;
        }

        // The bounding box is only undefined in unit tests.
        let out_shift = if bbox_empty(&base.bounding_box) {
            crate::polygon::get_extents(&surface.expolygon.contour).center()
        } else {
            base.bounding_box.center()
        };

        if surface.bridge_angle >= 0.0 {
            // use bridge angle
            out_angle = surface.bridge_angle as f32;
        } else if base.layer_id != usize::MAX {
            // alternate fill direction
            // Orca: if template angle is not empty, don't apply layer angle.
            if !base.is_using_template_angle {
                out_angle += self.layer_angle(base.layer_id / surface.thickness_layers.max(1) as usize);
            }
        }

        out_angle += (PI / 2.0) as f32;
        (out_angle, out_shift)
    }

    /// `Fill::_fill_surface_single(params, thickness_layers, direction, expolygon, polylines_out)`.
    ///
    /// The expolygon may be modified by the method to avoid a copy, hence it is
    /// taken by value.
    fn fill_surface_single(
        &mut self,
        _params: &FillParams<'a>,
        _thickness_layers: u16,
        _direction: (f32, Point),
        _expolygon: ExPolygon,
        _polylines_out: &mut Polylines,
    ) {
    }

    /// The `ThickPolylines` overload of `_fill_surface_single`, used by the
    /// Arachne-based concentric infills.
    fn fill_surface_single_thick(
        &mut self,
        _params: &FillParams<'a>,
        _thickness_layers: u16,
        _direction: (f32, Point),
        _expolygon: ExPolygon,
        _thick_polylines_out: &mut crate::polyline::ThickPolylines,
    ) {
    }

    /// `Fill::fill_surface(const Surface*, const FillParams&)`.
    /// `Fill::adapt_fill_octree`, which `Layer::make_fills` assigns on every
    /// filler and only `FillAdaptive::Filler` ever reads. A member upstream,
    /// an ignored setter here.
    fn set_adaptive_octree(&mut self, _octree: Option<&'a crate::fill::fill_adaptive::Octree>) {}

    /// `dynamic_cast<FillLightning::Filler*>(f.get())->generator = ...`, which
    /// `Layer::make_fills` performs only for `ipLightning`. A no-op on every
    /// other filler, exactly as the failed cast would be.
    fn set_lightning_generator(
        &mut self,
        _generator: Option<&'a crate::fill::lightning::generator::Generator>,
    ) {
    }

    fn fill_surface(&mut self, surface: &Surface, params: &FillParams<'a>) -> Polylines {
        // Perform offset.
        let delta = scale_(self.base().overlap - 0.5 * self.base().spacing) as f32;
        let expp = offset_ex(&surface.expolygon, delta);
        // Create the infills for each of the regions.
        let mut polylines_out = Polylines::new();
        let thickness_layers = surface.thickness_layers;
        let direction = self.infill_direction(surface);
        for expoly in expp {
            self.fill_surface_single(params, thickness_layers, direction, expoly, &mut polylines_out);
        }
        polylines_out
    }

    /// `Fill::fill_surface_arachne(const Surface*, const FillParams&)`.
    fn fill_surface_arachne(
        &mut self,
        surface: &Surface,
        params: &FillParams<'a>,
    ) -> crate::polyline::ThickPolylines {
        let delta = scale_(self.base().overlap - 0.5 * self.base().spacing) as f32;
        let expp = offset_ex(&surface.expolygon, delta);
        let mut thick_polylines_out = crate::polyline::ThickPolylines::new();
        let thickness_layers = surface.thickness_layers;
        let direction = self.infill_direction(surface);
        for expoly in expp {
            self.fill_surface_single_thick(
                params,
                thickness_layers,
                direction,
                expoly,
                &mut thick_polylines_out,
            );
        }
        thick_polylines_out
    }

    /// `Fill::_create_gap_fill(const Surface*, const FillParams&, ExtrusionEntityCollection*)`
    /// (`Fill/FillBase.cpp:194`).
    ///
    /// The area this fill's own extrusions do not cover, medial-axised into
    /// variable-width `GapFill` extrusions. Called once per filled surface, from
    /// [`Fill::fill_surface_extrusion`], so it runs on every infill collection of
    /// every slice.
    fn create_gap_fill(
        &self,
        surface: &Surface,
        params: &FillParams<'a>,
        out: &mut ExtrusionEntityCollection,
    ) {
        // Orca: just to be safe, check against a null pointer for the print
        // object config and if NULL return.
        let Some(object_config) = self.base().print_object_config else {
            return;
        };
        // Orca: enable gap fill as per the user preference. Return early if gap
        // fill is to not be applied.
        let target = object_config.gap_fill_target();
        if target == GapFillTarget::Nowhere
            || (surface.surface_type == SurfaceType::InternalSolid && target != GapFillTarget::Everywhere)
        {
            return;
        }

        let new_flow = params.flow;
        let no_overlap = &self.base().no_overlap_expolygons;
        let mut covered = crate::polygon::Polygons::new();
        out.polygons_covered_by_spacing(&mut covered, 10.);
        let unextruded_areas = diff_ex(no_overlap, &union_ex(&covered), ApplySafetyOffset::No);
        let mut gapfill_areas = union_ex(&unextruded_areas);
        if !no_overlap.is_empty() {
            gapfill_areas = intersection_ex(&gapfill_areas, no_overlap, ApplySafetyOffset::No);
        }

        if gapfill_areas.is_empty() || params.density < 1. {
            return;
        }
        let min = 0.2 * new_flow.scaled_spacing() as f64 * (1. - INSET_OVERLAP_TOLERANCE);
        let max = 2. * new_flow.scaled_spacing() as f64;
        let mut gaps_ex = diff_ex(
            &opening_ex(
                &gapfill_areas,
                (min / 2.) as f32,
                DEFAULT_JOIN_TYPE,
                DEFAULT_MITER_LIMIT,
            ),
            &offset2_ex(
                &gapfill_areas,
                -(max / 2.) as f32,
                (max / 2.) as f32 + CLIPPER_SAFETY_OFFSET,
                DEFAULT_JOIN_TYPE,
                DEFAULT_MITER_LIMIT,
            ),
            ApplySafetyOffset::No,
        );
        // BBS: sort the gap_ex to avoid mess travel.
        let ordering_points: Points = gaps_ex.iter().map(|ex| *ex.contour.first_point()).collect();
        let order2 = chain_points(&ordering_points, None);
        let mut gaps_ex_sorted: Vec<ExPolygon> = Vec::with_capacity(gaps_ex.len());
        for i in order2 {
            gaps_ex_sorted.push(std::mem::take(&mut gaps_ex[i]));
        }

        let mut polylines = crate::polyline::ThickPolylines::new();
        for ex in gaps_ex_sorted.iter_mut() {
            // BBS: use DP simplify to avoid duplicated points and accelerate the
            // medial-axis calculation as well.
            ex.douglas_peucker(crate::libslic3r::scaled_resolution() * 0.1);
            ex.medial_axis_thick_append(min, max, &mut polylines);
        }

        // Upstream's guard, quirk and all: the length filter and the emission
        // both sit inside it, so a *bridge* surface gets no gap fill at all
        // rather than an unfiltered one.
        if !polylines.is_empty() && !is_bridge(params.extrusion_role) {
            let cutoff = scale_(params.config.map_or(0., |c| c.filter_out_gap_fill()));
            polylines.retain(|p| p.length() >= cutoff);
            let mut gap_fill = ExtrusionEntities::new();
            crate::fill::variable_width::variable_width(
                &polylines,
                ExtrusionRole::GapFill,
                &params.flow,
                &mut gap_fill,
            );
            out.entities.append(&mut gap_fill);
        }
    }

    /// `Fill::fill_surface_extrusion(const Surface*, const FillParams&, ExtrusionEntitiesPtr&)`.
    ///
    /// BBS: this method is used to fill the `ExtrusionEntityCollection`. It calls
    /// `fill_surface` by default.
    fn fill_surface_extrusion(
        &mut self,
        surface: &Surface,
        params: &FillParams<'a>,
        out: &mut ExtrusionEntities,
    ) {
        let mut polylines = Polylines::new();
        let mut thick_polylines = crate::polyline::ThickPolylines::new();
        if params.use_arachne {
            thick_polylines = self.fill_surface_arachne(surface, params);
        } else {
            polylines = self.fill_surface(surface, params);
        }

        if !polylines.is_empty() || !thick_polylines.is_empty() {
            // Calculate the actual flow from the spacing (which might have been
            // adjusted by the infill pattern generator).
            let mut flow_mm3_per_mm = params.flow.mm3_per_mm().unwrap_or(0.0);
            let mut flow_width = params.flow.width();
            if params.using_internal_flow {
                // If we used the internal flow we're not doing a solid infill, so
                // we can safely ignore the slight variation that might have been
                // applied to f->spacing.
            } else if let Ok(new_flow) = params.flow.with_spacing(self.base().spacing as f32) {
                flow_mm3_per_mm = new_flow.mm3_per_mm().unwrap_or(0.0);
                flow_width = new_flow.width();
            }
            // Save into layer.
            let mut eec = ExtrusionEntityCollection::new();
            // Only concentric fills are not sorted.
            eec.no_sort = self.no_sort();
            // ORCA: special flag for the flow rate calibration.
            let is_flow_calib = params.extrusion_role == ExtrusionRole::TopSolidInfill
                && self
                    .base()
                    .print_object_config
                    .map(|c| c.calib_flowrate_topinfill_special_order())
                    .unwrap_or(false);
            if is_flow_calib {
                eec.no_sort = true;
            }
            let idx = eec.entities.len();
            if params.use_arachne {
                let new_flow = params
                    .flow
                    .with_spacing(self.base().spacing as f32)
                    .unwrap_or(params.flow);
                crate::fill::variable_width::variable_width(
                    &thick_polylines,
                    params.extrusion_role,
                    &new_flow,
                    &mut eec.entities,
                );
                thick_polylines.clear();
            } else {
                extrusion_entities_append_paths(
                    &mut eec.entities,
                    polylines,
                    params.extrusion_role,
                    flow_mm3_per_mm,
                    flow_width,
                    params.flow.height(),
                    true,
                );
            }
            if !params.can_reverse || is_flow_calib {
                for e in eec.entities[idx..].iter_mut() {
                    e.set_reverse();
                }
            }

            // Orca: run gap fill
            self.create_gap_fill(surface, params, &mut eec);

            out.push(ExtrusionEntity::Collection(eec));
        }
    }
}

// ---------------------------------------------------------------------------
// Factory
// ---------------------------------------------------------------------------

/// `Fill::new_from_type(const InfillPattern)`.
///
/// Returns `None` for `ipCount` and for patterns whose generator is not ported
/// yet; upstream throws `Slic3r::InvalidArgument` from the `default:` branch.
pub fn new_from_type<'a>(pattern: InfillPattern) -> Option<Box<dyn Fill<'a> + 'a>> {
    use InfillPattern as P;
    let f: Box<dyn Fill<'a> + 'a> = match pattern {
        P::Concentric => Box::new(FillConcentric::default()),
        P::Honeycomb => Box::new(FillHoneycomb::default()),
        P::LateralHoneycomb => Box::new(FillLateralHoneycomb::default()),
        P::Honeycomb3D => Box::new(Fill3DHoneycomb::default()),
        P::Gyroid => Box::new(FillGyroid::default()),
        P::TpmsD => Box::new(FillTpmsD::default()),
        P::TpmsFk => Box::new(FillTpmsFK::default()),
        P::Rectilinear => Box::new(FillRectilinear::default()),
        P::AlignedRectilinear => Box::new(FillAlignedRectilinear::default()),
        P::CrossHatch => Box::new(FillCrossHatch::default()),
        P::Monotonic => Box::new(FillMonotonic::default()),
        P::Line => Box::new(FillLine::default()),
        P::Grid => Box::new(FillGrid::default()),
        P::LateralLattice => Box::new(FillLateralLattice::default()),
        P::Triangles => Box::new(FillTriangles::default()),
        P::Stars => Box::new(FillStars::default()),
        P::Cubic => Box::new(FillCubic::default()),
        P::QuarterCubic => Box::new(FillQuarterCubic::default()),
        P::ArchimedeanChords => Box::new(FillArchimedeanChords::default()),
        P::HilbertCurve => Box::new(FillHilbertCurve::default()),
        P::OctagramSpiral => Box::new(FillOctagramSpiral::default()),
        P::AdaptiveCubic | P::SupportCubic => Box::new(super::fill_adaptive::Filler::default()),
        P::SupportBase => Box::new(FillSupportBase::default()),
        P::Lightning => Box::new(super::fill_lightning::Filler::default()),
        // BBS: for internal solid infill only.
        P::ConcentricInternal => Box::new(FillConcentricInternal::default()),
        // BBS: for bottom and top surface only.
        // Orca: replaced the BBS implementation with the Prusa one.
        P::MonotonicLine => Box::new(FillMonotonicLines::default()),
        P::ZigZag => Box::new(FillZigZag::default()),
        P::CrossZag => Box::new(FillCrossZag::default()),
        P::LockedZag => Box::new(FillLockedZag::default()),
        P::Count => return None,
    };
    Some(f)
}

/// `Fill::use_bridge_flow(const InfillPattern)`.
///
/// Upstream caches this in a lazily-filled static vector, built by instantiating
/// every filler once. Here the answer is a pure function of the pattern, so the
/// cache is unnecessary; the values are the ones the upstream loop would produce.
pub fn use_bridge_flow(pattern: InfillPattern) -> bool {
    new_from_type(pattern)
        .map(|f| f.use_bridge_flow())
        .unwrap_or(false)
}

/// `Fill::_adjust_solid_spacing(width, distance)`.
///
/// Calculate a new spacing to fill `width` with a possibly integer number of
/// lines, the first and last line being centered at the interval ends. This
/// function possibly increases the spacing, never decreases, and for a narrow
/// width the increase in spacing may become severe, therefore the adjustment is
/// limited to a 20% increase.
pub fn adjust_solid_spacing(width: CoordT, distance: CoordT) -> CoordT {
    debug_assert!(width >= 0);
    debug_assert!(distance > 0);
    // floor(width / distance)
    let number_of_intervals = ((width as f64 - crate::libslic3r::EPSILON) / distance as f64) as CoordT;
    let mut distance_new = if number_of_intervals == 0 {
        distance
    } else {
        ((width as f64 - crate::libslic3r::EPSILON) / number_of_intervals as f64) as CoordT
    };
    let factor = distance_new as CoordF / distance as CoordF;
    debug_assert!(factor > 1.0 - 1e-5);
    // How much could the extrusion width be increased? By 20%.
    const FACTOR_MAX: CoordF = 1.2;
    if factor > FACTOR_MAX {
        distance_new = (distance as CoordF * FACTOR_MAX + 0.5).floor() as CoordT;
    }
    distance_new
}

// ---------------------------------------------------------------------------
// connect_infill: the ChainedInfill machinery
// ---------------------------------------------------------------------------

/// `boundary_idx_unconnected`.
pub(crate) const BOUNDARY_IDX_UNCONNECTED: usize = usize::MAX;

/// A null `ContourIntersectionPoint*`. Upstream chains these points with raw
/// pointers into a single `std::vector`; here they are indices into that vector.
const NULL_CP: usize = usize::MAX;

/// A single T joint of an infill line to a closed contour or one of its holes
/// (`Slic3r::ContourIntersectionPoint`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct ContourIntersectionPoint {
    /// Contour and point on a contour where an infill line is connected to.
    pub contour_idx: usize,
    pub point_idx: usize,
    /// Euclidean parameter of `point_idx` along its contour.
    pub param: f64,
    /// Other intersection points along the same contour. If there is only a
    /// single T-joint on a contour with an intersection line, then
    /// `prev_on_contour` and `next_on_contour` remain null.
    pub prev_on_contour: usize,
    pub next_on_contour: usize,
    /// Length of the contour not yet allocated to some extrusion path going back
    /// (clockwise), or masked out by some overlapping infill line.
    pub contour_not_taken_length_prev: f64,
    /// The same, going forward (counter-clockwise).
    pub contour_not_taken_length_next: f64,
    /// End point is consumed if an infill line connected to this T-joint was
    /// already connected left or right along the contour, or if the infill line
    /// was processed but it was not possible to connect it.
    pub consumed: bool,
    /// Whether the contour was trimmed by an overlapping infill line, or whether
    /// part of this contour was connected to some infill line.
    pub prev_trimmed: bool,
    pub next_trimmed: bool,
}

impl ContourIntersectionPoint {
    fn new(contour_idx: usize, point_idx: usize) -> Self {
        ContourIntersectionPoint {
            contour_idx,
            point_idx,
            param: 0.0,
            prev_on_contour: NULL_CP,
            next_on_contour: NULL_CP,
            contour_not_taken_length_prev: f64::MAX,
            contour_not_taken_length_next: f64::MAX,
            consumed: false,
            prev_trimmed: false,
            next_trimmed: false,
        }
    }

    fn consume_prev(&mut self) {
        self.contour_not_taken_length_prev = 0.0;
        self.prev_trimmed = true;
        self.consumed = true;
    }
    fn consume_next(&mut self) {
        self.contour_not_taken_length_next = 0.0;
        self.next_trimmed = true;
        self.consumed = true;
    }
    fn trim_prev(&mut self, new_len: f64) {
        if new_len < self.contour_not_taken_length_prev {
            self.contour_not_taken_length_prev = new_len;
            self.prev_trimmed = true;
        }
    }
    fn trim_next(&mut self, new_len: f64) {
        if new_len < self.contour_not_taken_length_next {
            self.contour_not_taken_length_next = new_len;
            self.next_trimmed = true;
        }
    }
    fn could_take_prev(&self) -> bool {
        !self.consumed && self.contour_not_taken_length_prev > scaled_eps()
    }
    fn could_take_next(&self) -> bool {
        !self.consumed && self.contour_not_taken_length_next > scaled_eps()
    }
}

/// `ContourIntersectionPoint::could_connect_prev()`.
fn could_connect_prev(cps: &[ContourIntersectionPoint], i: usize) -> bool {
    let cp = &cps[i];
    !cp.consumed
        && cp.prev_on_contour != i
        && cp.prev_on_contour != NULL_CP
        && !cps[cp.prev_on_contour].consumed
        && !cp.prev_trimmed
        && !cps[cp.prev_on_contour].next_trimmed
}

/// `ContourIntersectionPoint::could_connect_next()`.
fn could_connect_next(cps: &[ContourIntersectionPoint], i: usize) -> bool {
    let cp = &cps[i];
    !cp.consumed
        && cp.next_on_contour != i
        && cp.next_on_contour != NULL_CP
        && !cps[cp.next_on_contour].consumed
        && !cp.next_trimmed
        && !cps[cp.next_on_contour].prev_trimmed
}

/// Distance from `param1` to `param2` when going counter-clockwise.
#[inline]
fn closed_contour_distance_ccw(param1: f64, param2: f64, contour_length: f64) -> f64 {
    let mut d = param2 - param1;
    if d < 0.0 {
        d += contour_length;
    }
    d
}

/// Distance from `param1` to `param2` when going clockwise.
#[inline]
fn closed_contour_distance_cw(param1: f64, param2: f64, contour_length: f64) -> f64 {
    closed_contour_distance_ccw(param2, param1, contour_length)
}

/// Length along the contour from `cp1` to `cp2` going counter-clockwise.
#[inline]
fn path_length_along_contour_ccw(
    cp1: &ContourIntersectionPoint,
    cp2: &ContourIntersectionPoint,
    contour_length: f64,
) -> f64 {
    closed_contour_distance_ccw(cp1.param, cp2.param, contour_length)
}

/// Add contour points from the interval `(idx_start, idx_end>` to the polyline.
fn take_cw_full(pl: &mut Polyline, contour: &Points, idx_start: usize, idx_end: usize) {
    debug_assert!(!pl.points.is_empty() && *pl.points.last().unwrap() == contour[idx_start]);
    let mut i = if idx_start == 0 {
        contour.len() - 1
    } else {
        idx_start - 1
    };
    while i != idx_end {
        pl.points.push(contour[i]);
        if i == 0 {
            i = contour.len();
        }
        i -= 1;
    }
    pl.points.push(contour[i]);
}

/// Add contour points from the interval `(idx_start, idx_end>` to the polyline,
/// limited by the Euclidean length taken.
fn take_cw_limited(
    pl: &mut Polyline,
    contour: &Points,
    params: &[f64],
    idx_start: usize,
    idx_end: usize,
    length_to_take: f64,
) -> f64 {
    debug_assert!(contour.len() + 1 == params.len());
    let length = *params.last().unwrap();
    let p0 = params[idx_start];
    let mut i = if idx_start == 0 {
        contour.len() - 1
    } else {
        idx_start - 1
    };
    let mut iprev = idx_start;
    let mut lprev = 0.0f64;
    loop {
        let l = closed_contour_distance_cw(p0, params[i], length);
        if l >= length_to_take {
            // Trim the last segment.
            let t = (length_to_take - lprev) / (l - lprev);
            pl.points.push(lerp_point(contour[iprev], contour[i], t));
            return length_to_take;
        }
        pl.points.push(contour[i]);
        if i == idx_end {
            return l;
        }
        iprev = i;
        lprev = l;
        if i == 0 {
            i = contour.len();
        }
        i -= 1;
    }
}

/// Add contour points from the interval `(idx_start, idx_end>` to the polyline.
fn take_ccw_full(pl: &mut Polyline, contour: &Points, idx_start: usize, idx_end: usize) {
    debug_assert!(!pl.points.is_empty() && *pl.points.last().unwrap() == contour[idx_start]);
    let mut i = idx_start + 1;
    if i == contour.len() {
        i = 0;
    }
    while i != idx_end {
        pl.points.push(contour[i]);
        i += 1;
        if i == contour.len() {
            i = 0;
        }
    }
    pl.points.push(contour[i]);
}

/// Counter-clockwise twin of [`take_cw_limited`].
fn take_ccw_limited(
    pl: &mut Polyline,
    contour: &Points,
    params: &[f64],
    idx_start: usize,
    idx_end: usize,
    length_to_take: f64,
) -> f64 {
    debug_assert!(contour.len() + 1 == params.len());
    let length = *params.last().unwrap();
    let p0 = params[idx_start];
    let mut i = idx_start + 1;
    if i == contour.len() {
        i = 0;
    }
    let mut iprev = idx_start;
    let mut lprev = 0.0f64;
    loop {
        let l = closed_contour_distance_ccw(p0, params[i], length);
        if l >= length_to_take {
            let t = (length_to_take - lprev) / (l - lprev);
            pl.points.push(lerp_point(contour[iprev], contour[i], t));
            return length_to_take;
        }
        pl.points.push(contour[i]);
        if i == idx_end {
            return l;
        }
        iprev = i;
        lprev = l;
        i += 1;
        if i == contour.len() {
            i = 0;
        }
    }
}

/// Connect the end of `pl1` to the start of `pl2` using the perimeter contour.
fn take_polyline(
    pl1: &mut Polyline,
    pl2: &Polyline,
    contour: &Points,
    idx_start: usize,
    idx_end: usize,
    clockwise: bool,
) {
    debug_assert!(idx_start != idx_end);
    debug_assert!(pl1.points.len() >= 2);
    debug_assert!(pl2.points.len() >= 2);
    {
        let mut new_points = idx_end as isize - idx_start as isize - 1;
        if new_points < 0 {
            new_points += contour.len() as isize;
        }
        pl1.points.reserve(new_points as usize + pl2.points.len());
    }
    if clockwise {
        take_cw_full(pl1, contour, idx_start, idx_end);
    } else {
        take_ccw_full(pl1, contour, idx_start, idx_end);
    }
    pl1.points.extend_from_slice(&pl2.points[1..]);
}

/// The `ContourIntersectionPoint` overload of `take()`: also marks the contour
/// segments in between `cp_start` and `cp_end` as consumed.
fn take_cp(
    pl1: &mut Polyline,
    pl2: &Polyline,
    contour: &Points,
    cps: &mut [ContourIntersectionPoint],
    cp_start: usize,
    cp_end: usize,
    clockwise: bool,
) {
    debug_assert!(cp_start != cp_end);
    take_polyline(
        pl1,
        pl2,
        contour,
        cps[cp_start].point_idx,
        cps[cp_end].point_idx,
        clockwise,
    );

    let (cp_start, cp_end) = if clockwise {
        (cp_end, cp_start)
    } else {
        (cp_start, cp_end)
    };
    if cps[cp_start].next_on_contour != cp_end {
        let mut cp = cps[cp_start].next_on_contour;
        while cps[cp].next_on_contour != cp_end {
            cps[cp].consume_prev();
            cps[cp].consume_next();
            cp = cps[cp].next_on_contour;
        }
    }
    cps[cp_start].consume_next();
    cps[cp_end].consume_prev();
}

#[allow(clippy::too_many_arguments)]
fn take_limited(
    pl1: &mut Polyline,
    contour: &Points,
    params: &[f64],
    cps: &mut [ContourIntersectionPoint],
    cp_start: usize,
    cp_end: usize,
    clockwise: bool,
    take_max_length: f64,
    line_half_width: f64,
) {
    debug_assert!(contour.len() + 1 == params.len());

    let could = if clockwise {
        cps[cp_start].could_take_prev()
    } else {
        cps[cp_start].could_take_next()
    };
    if !could {
        return;
    }

    let start_pt = contour[cps[cp_start].point_idx];
    debug_assert!(pl1.points.first() == Some(&start_pt) || pl1.points.last() == Some(&start_pt));
    let add_at_start = pl1.points.first() == Some(&start_pt);
    let mut pl_tmp: Points = Points::new();
    if add_at_start {
        pl_tmp = std::mem::take(&mut pl1.points);
    }

    let length = *params.last().unwrap();
    let mut length_to_go = take_max_length;
    cps[cp_start].consumed = true;
    if cp_start == cp_end {
        length_to_go = f64::max(0.0, f64::min(length_to_go, length - line_half_width));
        length_to_go = f64::min(
            length_to_go,
            if clockwise {
                cps[cp_start].contour_not_taken_length_prev
            } else {
                cps[cp_start].contour_not_taken_length_next
            },
        );
        cps[cp_start].consume_prev();
        cps[cp_start].consume_next();
        if length_to_go > scaled_eps() {
            let idx = cps[cp_start].point_idx;
            if clockwise {
                take_cw_limited(pl1, contour, params, idx, idx, length_to_go);
            } else {
                take_ccw_limited(pl1, contour, params, idx, idx, length_to_go);
            }
        }
    } else if clockwise {
        // Going clockwise from cp_start to cp_end.
        let mut cp = cp_start;
        while cp != cp_end {
            let prev = cps[cp].prev_on_contour;
            // Length of the segment from cp to cp->prev_on_contour.
            let l = closed_contour_distance_cw(cps[cp].param, cps[prev].param, length);
            length_to_go = f64::min(length_to_go, cps[cp].contour_not_taken_length_prev);
            // Don't overlap with an already extruded infill line.
            length_to_go = f64::max(0.0, f64::min(length_to_go, l - line_half_width));
            cps[cp].consume_prev();
            if l >= length_to_go {
                if length_to_go > scaled_eps() {
                    cps[prev].trim_next(l - length_to_go);
                    take_cw_limited(
                        pl1,
                        contour,
                        params,
                        cps[cp].point_idx,
                        cps[prev].point_idx,
                        length_to_go,
                    );
                }
                break;
            } else {
                cps[prev].trim_next(0.0);
                take_cw_full(pl1, contour, cps[cp].point_idx, cps[prev].point_idx);
                length_to_go -= l;
            }
            cp = prev;
        }
    } else {
        let mut cp = cp_start;
        while cp != cp_end {
            let next = cps[cp].next_on_contour;
            let l = closed_contour_distance_ccw(cps[cp].param, cps[next].param, length);
            length_to_go = f64::min(length_to_go, cps[cp].contour_not_taken_length_next);
            length_to_go = f64::max(0.0, f64::min(length_to_go, l - line_half_width));
            cps[cp].consume_next();
            if l >= length_to_go {
                if length_to_go > scaled_eps() {
                    cps[next].trim_prev(l - length_to_go);
                    take_ccw_limited(
                        pl1,
                        contour,
                        params,
                        cps[cp].point_idx,
                        cps[next].point_idx,
                        length_to_go,
                    );
                }
                break;
            } else {
                cps[next].trim_prev(0.0);
                take_ccw_full(pl1, contour, cps[cp].point_idx, cps[next].point_idx);
                length_to_go -= l;
            }
            cp = next;
        }
    }

    if add_at_start {
        pl1.reverse();
        pl1.points.extend(pl_tmp);
    }
}

/// `Slic3r::SegmentPoint`: index of the start of a segment plus the clipping
/// point at a distance from the end of a polyline.
#[derive(Debug, Clone, Copy, Default)]
struct SegmentPoint {
    idx_segment: usize,
    /// Parameter of the point in `<0, 1)` along `<idx_segment, idx_segment + 1)`.
    t: f64,
    point: Vec2d,
}

impl SegmentPoint {
    fn invalid() -> Self {
        SegmentPoint {
            idx_segment: usize::MAX,
            t: 0.0,
            point: Vec2d::new(0.0, 0.0),
        }
    }
    fn valid(&self) -> bool {
        self.idx_segment != usize::MAX
    }
}

fn clip_start_segment_and_point(polyline: &[Point], mut distance: f64) -> SegmentPoint {
    debug_assert!(polyline.len() >= 2);
    debug_assert!(distance > 0.0);
    let mut out = SegmentPoint::invalid();
    if polyline.len() >= 2 {
        let mut pt_prev = polyline[0].cast::<f64>();
        for i in 1..polyline.len() {
            let pt = polyline[i].cast::<f64>();
            let v = pt - pt_prev;
            let l = v.norm();
            if l > distance {
                out.idx_segment = i - 1;
                out.t = distance / l;
                out.point = pt_prev + v * out.t;
                break;
            }
            distance -= l;
            pt_prev = pt;
        }
    }
    out
}

fn clip_end_segment_and_point(polyline: &[Point], mut distance: f64) -> SegmentPoint {
    debug_assert!(polyline.len() >= 2);
    debug_assert!(distance > 0.0);
    let mut out = SegmentPoint::invalid();
    if polyline.len() >= 2 {
        let mut pt_next = polyline[polyline.len() - 1].cast::<f64>();
        for i in (0..polyline.len() - 1).rev() {
            let pt = polyline[i].cast::<f64>();
            let v = pt - pt_next;
            let l = v.norm();
            if l > distance {
                out.idx_segment = i;
                out.t = distance / l;
                out.point = pt_next + v * out.t;
                // Store the parameter referenced to the starting point of a segment.
                out.t = 1.0 - out.t;
                break;
            }
            distance -= l;
            pt_next = pt;
        }
    }
    out
}

/// Calculate the intersection of a line with a thick segment. Returns the
/// Euclidean parameters of the line / thick segment overlap.
pub(crate) fn line_rounded_thick_segment_collision(
    line_a: Vec2d,
    line_b: Vec2d,
    segment_a: Vec2d,
    segment_b: Vec2d,
    offset: f64,
    out_interval: &mut (f64, f64),
) -> bool {
    let line_v0 = line_b - line_a;
    let mut lv = line_v0.squared_norm();

    let segment_v = segment_b - segment_a;
    let segment_l = segment_v.norm();
    let offset2 = offset * offset;

    let intersects;
    let se = scaled_eps();
    if lv < se * se {
        // Very short line vector. Just test whether the center point is inside
        // the offset line.
        let lpt = (line_a + line_b) * 0.5;
        if segment_l > se {
            intersects = line_alg::distance_to_squared(segment_a, segment_b, lpt) < offset2;
        } else {
            intersects = ((segment_a + segment_b) * 0.5 - lpt).squared_norm() < offset2;
        }
        if intersects {
            out_interval.0 = 0.0;
            out_interval.1 = lv.sqrt();
        }
    } else {
        let mut tmin = f64::MAX;
        let mut tmax = -f64::MAX;

        let mut ray_circle_intersection_interval_extend =
            |segment_pt: Vec2d, offset2: f64, line_pt: Vec2d, line_vec: Vec2d| {
                let mut pts = (Vec2d::new(0.0, 0.0), Vec2d::new(0.0, 0.0));
                let p0 = line_pt - segment_pt;
                let lv2 = line_vec.squared_norm();
                if ray_circle_intersections_r2_lv2_c(
                    offset2,
                    line_vec.y,
                    -line_vec.x,
                    lv2,
                    -line_vec.y * p0.x + line_vec.x * p0.y,
                    &mut pts,
                ) > 0
                {
                    let mut t0 = (pts.0 - p0).dot(line_vec) / lv2;
                    let mut t1 = (pts.1 - p0).dot(line_vec) / lv2;
                    if t0 > t1 {
                        std::mem::swap(&mut t0, &mut t1);
                    }
                    t0 = t0.max(0.0);
                    t1 = t1.min(1.0);
                    if t0 <= t1 {
                        tmin = tmin.min(t0);
                        tmax = tmax.max(t1);
                    }
                }
            };

        // Intersections with the inflated segment.
        if segment_l > se {
            ray_circle_intersection_interval_extend(segment_a, offset2, line_a, line_v0);
            ray_circle_intersection_interval_extend(segment_b, offset2, line_a, line_v0);
            // Clip the line segment transformed into a coordinate space of the
            // segment, where the segment spans (0, 0) to (segment_l, 0).
            let dir_x = segment_v / segment_l;
            let dir_y = Vec2d::new(-dir_x.y, dir_x.x);
            let line_p0 = line_a - segment_a;
            let bbox = BoundingBoxf::from_min_max(Vec2d::new(0.0, -offset), Vec2d::new(segment_l, offset));
            if let Some(interval) = liang_barsky_line_clipping_interval(
                Vec2d::new(line_p0.dot(dir_x), line_p0.dot(dir_y)),
                Vec2d::new(line_v0.dot(dir_x), line_v0.dot(dir_y)),
                &bbox,
            ) {
                tmin = tmin.min(interval.0);
                tmax = tmax.max(interval.1);
            }
        } else {
            // Upstream quirk, preserved: this call passes `offset`, not
            // `offset2`, as the squared radius. The degenerate (zero-length)
            // segment branch therefore uses a different radius than the branch
            // above; keeping it means keeping upstream's collision results.
            ray_circle_intersection_interval_extend((segment_a + segment_b) * 0.5, offset, line_a, line_v0);
        }

        intersects = tmin <= tmax;
        if intersects {
            lv = lv.sqrt();
            out_interval.0 = tmin * lv;
            out_interval.1 = tmax * lv;
        }
    }

    intersects
}

/// Mark the segments of the split boundary as consumed if they are very close to
/// some of the infill lines
/// (`Slic3r::mark_boundary_segments_touching_infill`).
#[allow(clippy::too_many_arguments)]
fn mark_boundary_segments_touching_infill(
    boundary: &[Points],
    boundary_parameters: &[Vec<f64>],
    boundary_intersections: &[Vec<usize>],
    cps: &mut [ContourIntersectionPoint],
    boundary_bbox: &BoundingBox,
    infill: &Polylines,
    clip_distance: f64,
    distance_colliding: f64,
) {
    debug_assert!(boundary.len() == boundary_parameters.len());

    let mut grid = edge_grid::Grid::new();
    // Make sure that the grid is big enough for queries against the thick segment.
    grid.set_bbox(boundary_bbox.inflated(distance_colliding * 1.43));
    // Inflate the bounding box by a thick line width.
    grid.create_from_paths(
        boundary,
        (f64::max(clip_distance, distance_colliding) + scale_(10.0)) as CoordT,
        false,
    );

    let radius = distance_colliding;

    for polyline in infill.iter() {
        if polyline.points.len() < 2 {
            continue;
        }
        // Clip the infill polyline by the Euclidean distance along the polyline.
        let start_point = clip_start_segment_and_point(&polyline.points, clip_distance);
        let end_point = clip_end_segment_and_point(&polyline.points, clip_distance);
        if !(start_point.valid()
            && end_point.valid()
            && (start_point.idx_segment < end_point.idx_segment
                || (start_point.idx_segment == end_point.idx_segment && start_point.t < end_point.t)))
        {
            continue;
        }
        for point_idx in start_point.idx_segment..=end_point.idx_segment {
            let pt1 = if point_idx == start_point.idx_segment {
                start_point.point
            } else {
                polyline.points[point_idx].cast::<f64>()
            };
            let pt2 = if point_idx == end_point.idx_segment {
                end_point.point
            } else {
                polyline.points[point_idx + 1].cast::<f64>()
            };

            let mut infill_bbox = BoundingBoxf::new();
            infill_bbox.merge(pt1);
            infill_bbox.merge(pt2);
            infill_bbox.offset(radius + scaled_eps());

            let mut visit = |iy: CoordT, ix: CoordT| -> bool {
                for it in grid.cell_data_range(iy, ix) {
                    let intersections = &boundary_intersections[it.0];
                    if intersections.is_empty() {
                        // There is no infill line touching this contour.
                        continue;
                    }
                    let segment = grid.segment(*it);
                    let seg_pt1 = segment.0.cast::<f64>();
                    let seg_pt2 = segment.1.cast::<f64>();
                    let mut bbox_seg = BoundingBoxf::new();
                    bbox_seg.merge(seg_pt1);
                    bbox_seg.merge(seg_pt2);
                    let mut interval = (0.0f64, 0.0f64);
                    if infill_bbox.overlap(&bbox_seg)
                        && line_rounded_thick_segment_collision(
                            seg_pt1,
                            seg_pt2,
                            pt1,
                            pt2,
                            radius,
                            &mut interval,
                        )
                    {
                        // The boundary segment intersects with the infill segment
                        // thickened by radius.
                        let contour_parameters = &boundary_parameters[it.0];
                        let contour_length = *contour_parameters.last().unwrap();
                        let param_seg_pt1 = contour_parameters[it.1];
                        let param_seg_pt2 = contour_parameters[it.1 + 1];
                        let param_overlap1 = f64::min(param_seg_pt2, param_seg_pt1 + interval.0);
                        let param_overlap2 = f64::min(param_seg_pt2, param_seg_pt1 + interval.1);
                        // Find the span of ContourIntersectionPoints trimmed by
                        // the interval (param_overlap1, param_overlap2).
                        let (ip_low, ip_high) = if intersections.len() == 1 {
                            (intersections[0], intersections[0])
                        } else {
                            let it_low =
                                lower_bound_by_predicate(intersections, |&l| cps[l].param < param_overlap1);
                            let it_high =
                                lower_bound_by_predicate(intersections, |&l| cps[l].param < param_overlap2);
                            let mut ip_low = if it_low == intersections.len() {
                                intersections[0]
                            } else {
                                intersections[it_low]
                            };
                            let ip_high = if it_high == intersections.len() {
                                intersections[0]
                            } else {
                                intersections[it_high]
                            };
                            if cps[ip_low].param != param_overlap1 {
                                ip_low = cps[ip_low].prev_on_contour;
                            }
                            (ip_low, ip_high)
                        };
                        // Mark all ContourIntersectionPoints between ip_low and
                        // ip_high as consumed.
                        if cps[ip_low].next_on_contour != ip_high {
                            let mut ip = cps[ip_low].next_on_contour;
                            while ip != ip_high && ip != NULL_CP {
                                cps[ip].consume_prev();
                                cps[ip].consume_next();
                                ip = cps[ip].next_on_contour;
                            }
                        }
                        // Subtract the interval from the first and last segments.
                        let trim_l =
                            closed_contour_distance_ccw(cps[ip_low].param, param_overlap1, contour_length);
                        cps[ip_low].trim_next(trim_l);
                        let trim_l =
                            closed_contour_distance_ccw(param_overlap2, cps[ip_high].param, contour_length);
                        cps[ip_high].trim_prev(trim_l);
                    }
                }
                // Continue traversing the grid along the edge.
                true
            };

            // Simulate tracing of a thick line. This only works reliably if
            // distance_colliding <= grid cell size.
            let v = (pt2 - pt1).normalized() * distance_colliding;
            let vperp = perp(v);
            let a = pt1 - v - vperp;
            let b = pt2 + v - vperp;
            grid.visit_cells_intersecting_line(Point::from_vec2d(a), Point::from_vec2d(b), &mut visit);
            let a = pt1 - v + vperp;
            let b = pt2 + v + vperp;
            grid.visit_cells_intersecting_line(Point::from_vec2d(a), Point::from_vec2d(b), &mut visit);
        }
    }
}

/// `Slic3r::lower_bound_by_predicate`: index of the first element for which the
/// predicate is false.
fn lower_bound_by_predicate<T, F: FnMut(&T) -> bool>(slice: &[T], mut pred: F) -> usize {
    let mut lo = 0usize;
    let mut hi = slice.len();
    while lo < hi {
        let mid = lo + (hi - lo) / 2;
        if pred(&slice[mid]) {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    lo
}

/// `Slic3r::BoundaryInfillGraph`.
pub(crate) struct BoundaryInfillGraph {
    pub boundary: Vec<Points>,
    pub boundary_params: Vec<Vec<f64>>,
    pub map_infill_end_point_to_boundary: Vec<ContourIntersectionPoint>,
}

/// `BoundaryInfillGraph::Direction` (FillBase.cpp:1296).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum GraphDirection {
    Left,
    Right,
    Up,
    Down,
    Taken,
}

/// `BoundaryInfillGraph::dir(p1, p2)` (FillBase.cpp:1304).
fn graph_dir(p1: Point, p2: Point) -> GraphDirection {
    if p1.x == p2.x {
        if p1.y < p2.y {
            GraphDirection::Up
        } else {
            GraphDirection::Down
        }
    } else if p1.x < p2.x {
        GraphDirection::Right
    } else {
        GraphDirection::Left
    }
}

impl BoundaryInfillGraph {
    /// `BoundaryInfillGraph::point(cp)` (FillBase.cpp:1269).
    pub(crate) fn point(&self, cp: &ContourIntersectionPoint) -> Point {
        debug_assert!(cp.contour_idx != BOUNDARY_IDX_UNCONNECTED);
        debug_assert!(cp.point_idx != BOUNDARY_IDX_UNCONNECTED);
        self.boundary[cp.contour_idx][cp.point_idx]
    }

    /// `BoundaryInfillGraph::point(cp)` addressed by the end point index.
    pub(crate) fn point_at(&self, idx: usize) -> Point {
        self.point(&self.map_infill_end_point_to_boundary[idx])
    }

    /// `BoundaryInfillGraph::first(cp)` (FillBase.cpp:1324): end points come in
    /// pairs, the even one is the front of its infill line.
    pub(crate) fn first(idx: usize) -> bool {
        idx & 1 == 0
    }

    /// `BoundaryInfillGraph::other(cp)` (FillBase.cpp:1328): the opposite end of
    /// the same infill line.
    pub(crate) fn other(idx: usize) -> usize {
        idx ^ 1
    }

    /// `BoundaryInfillGraph::prev_vertical(cp)` (FillBase.cpp:1336).
    pub(crate) fn prev_vertical(&self, idx: usize) -> bool {
        let cp = &self.map_infill_end_point_to_boundary[idx];
        self.point(cp).x == self.point_at(cp.prev_on_contour).x
    }

    /// `BoundaryInfillGraph::next_vertical(cp)` (FillBase.cpp:1340).
    pub(crate) fn next_vertical(&self, idx: usize) -> bool {
        let cp = &self.map_infill_end_point_to_boundary[idx];
        self.point(cp).x == self.point_at(cp.next_on_contour).x
    }

    /// `BoundaryInfillGraph::dir_prev(cp)` (FillBase.cpp:1310).
    pub(crate) fn dir_prev(&self, idx: usize) -> GraphDirection {
        let cp = &self.map_infill_end_point_to_boundary[idx];
        if cp.could_take_prev() {
            graph_dir(self.point(cp), self.point_at(cp.prev_on_contour))
        } else {
            GraphDirection::Taken
        }
    }

    /// `BoundaryInfillGraph::dir_next(cp)` (FillBase.cpp:1317).
    pub(crate) fn dir_next(&self, idx: usize) -> GraphDirection {
        let cp = &self.map_infill_end_point_to_boundary[idx];
        if cp.could_take_next() {
            graph_dir(self.point(cp), self.point_at(cp.next_on_contour))
        } else {
            GraphDirection::Taken
        }
    }
}

/// `Slic3r::create_boundary_infill_graph`.
pub(crate) fn create_boundary_infill_graph(
    infill_ordered: &Polylines,
    boundary_src: &[&Polygon],
    bbox: &BoundingBox,
    spacing: f64,
) -> BoundaryInfillGraph {
    let mut out = BoundaryInfillGraph {
        boundary: vec![Points::new(); boundary_src.len()],
        boundary_params: vec![Vec::new(); boundary_src.len()],
        map_infill_end_point_to_boundary: vec![
            ContourIntersectionPoint::new(
                BOUNDARY_IDX_UNCONNECTED,
                BOUNDARY_IDX_UNCONNECTED
            );
            infill_ordered.len() * 2
        ],
    };

    // Project the infill_ordered end points onto boundary_src.
    let mut intersection_points: Vec<(edge_grid::ClosestPointResult, usize)> = Vec::new();
    {
        let mut grid = edge_grid::Grid::new();
        grid.set_bbox(bbox.inflated(scaled_eps()));
        grid.create_from_polygon_refs(boundary_src, scale_(10.0) as CoordT);
        intersection_points.reserve(infill_ordered.len() * 2);
        for (ipl, pl) in infill_ordered.iter().enumerate() {
            if pl.points.is_empty() {
                continue;
            }
            for (which, pt) in [pl.points[0], *pl.points.last().unwrap()].iter().enumerate() {
                let cp = grid.closest_point_signed_distance(*pt, scaled_eps() as CoordT);
                if cp.valid() {
                    intersection_points.push((cp, ipl * 2 + which));
                }
            }
        }
        // `std::sort` by (contour, segment, t) only (FillBase.cpp:1453). The
        // infill end point index that rides along in `.1` is not in the
        // comparator, so two infill ends that land on the same boundary segment
        // at the same `t` tie - which happens wherever two infill lines meet the
        // boundary at one point - and the loop below chains them onto the
        // contour in this order, so the tie reaches the G-code.
        crate::algorithm::msvc_sort::msvc_sort_by(&mut intersection_points, |cp1, cp2| {
            cp1.0.contour_idx < cp2.0.contour_idx
                || (cp1.0.contour_idx == cp2.0.contour_idx
                    && (cp1.0.start_point_idx < cp2.0.start_point_idx
                        || (cp1.0.start_point_idx == cp2.0.start_point_idx && cp1.0.t < cp2.0.t)))
        });
    }

    let mut it = 0usize;
    let it_end = intersection_points.len();
    let mut boundary_intersection_points: Vec<Vec<usize>> = vec![Vec::new(); out.boundary.len()];
    for idx_contour in 0..boundary_src.len() {
        let contour_src = boundary_src[idx_contour];
        let contour_dst = &mut out.boundary[idx_contour];
        let contour_intersection_points = &mut boundary_intersection_points[idx_contour];
        let mut pfirst = NULL_CP;
        let mut pprev = NULL_CP;
        {
            let mut n = 0usize;
            let mut itx = it;
            while itx != it_end && intersection_points[itx].0.contour_idx == idx_contour {
                n += 1;
                itx += 1;
            }
            contour_intersection_points.reserve(n);
        }
        for idx_point in 0..contour_src.points.len() {
            let ipt = contour_src.points[idx_point];
            if contour_dst.is_empty() || *contour_dst.last().unwrap() != ipt {
                contour_dst.push(ipt);
            }
            while it != it_end
                && intersection_points[it].0.contour_idx == idx_contour
                && intersection_points[it].0.start_point_idx == idx_point
            {
                let which = intersection_points[it].1;
                let infill_line = &infill_ordered[which / 2];
                let pt = if which & 1 != 0 {
                    *infill_line.points.last().unwrap()
                } else {
                    infill_line.points[0]
                };
                let mut idx_tjoint_pt = 0usize;
                if idx_point + 1 < contour_src.points.len() || pt != contour_dst[0] {
                    if pt != *contour_dst.last().unwrap() {
                        contour_dst.push(pt);
                    }
                    idx_tjoint_pt = contour_dst.len() - 1;
                }
                out.map_infill_end_point_to_boundary[which] =
                    ContourIntersectionPoint::new(idx_contour, idx_tjoint_pt);
                let pthis = which;
                if pprev != NULL_CP {
                    out.map_infill_end_point_to_boundary[pprev].next_on_contour = pthis;
                    out.map_infill_end_point_to_boundary[pthis].prev_on_contour = pprev;
                } else {
                    pfirst = pthis;
                }
                contour_intersection_points.push(pthis);
                pprev = pthis;
                it += 1;
            }
            // Upstream quirk, preserved: this ring closure sits inside the
            // per-point loop, so the ring is re-closed after every source point,
            // not once per contour. The result is the same, only redundant.
            if pfirst != NULL_CP {
                out.map_infill_end_point_to_boundary[pprev].next_on_contour = pfirst;
                out.map_infill_end_point_to_boundary[pfirst].prev_on_contour = pprev;
            }
        }
        // Parametrize the new boundary with the intersection points inserted.
        let contour_params = &mut out.boundary_params[idx_contour];
        contour_params.clear();
        contour_params.resize(contour_dst.len() + 1, 0.0);
        if contour_dst.len() >= 2 {
            for i in 1..contour_dst.len() {
                contour_params[i] = contour_params[i - 1]
                    + (contour_dst[i].cast::<f64>() - contour_dst[i - 1].cast::<f64>()).norm();
            }
            let n = contour_params.len();
            contour_params[n - 1] = contour_params[n - 2]
                + (contour_dst.last().unwrap().cast::<f64>() - contour_dst[0].cast::<f64>()).norm();
        }
        // Map parameters from contour_params to boundary_intersection_points.
        for &ip in contour_intersection_points.iter() {
            let idx = out.map_infill_end_point_to_boundary[ip].point_idx;
            out.map_infill_end_point_to_boundary[ip].param = contour_params[idx];
        }
        // and measure the distance to the previous and next intersection point.
        let contour_length = *contour_params.last().unwrap();
        for &ip in contour_intersection_points.iter() {
            let (prev, next, param) = {
                let cp = &out.map_infill_end_point_to_boundary[ip];
                (cp.prev_on_contour, cp.next_on_contour, cp.param)
            };
            if next == ip || next == NULL_CP {
                let cp = &mut out.map_infill_end_point_to_boundary[ip];
                cp.contour_not_taken_length_prev = contour_length;
                cp.contour_not_taken_length_next = contour_length;
            } else {
                let prev_param = out.map_infill_end_point_to_boundary[prev].param;
                let next_param = out.map_infill_end_point_to_boundary[next].param;
                let cp = &mut out.map_infill_end_point_to_boundary[ip];
                cp.contour_not_taken_length_prev =
                    closed_contour_distance_ccw(prev_param, param, contour_length);
                cp.contour_not_taken_length_next =
                    closed_contour_distance_ccw(param, next_param, contour_length);
            }
        }
    }

    // Mark the points and segments of the split boundary as consumed if they are
    // very close to some of the infill lines.
    {
        // @supermerill used 2. * scale_(spacing)
        let clip_distance = 1.7 * scale_(spacing);
        // Allow a bit of overlap. This value must be slightly higher than the
        // overlap of FillAdaptive, otherwise the anchors of the adaptive infill
        // will mask the other side of the perimeter line.
        let distance_colliding = 0.8 * scale_(spacing);
        mark_boundary_segments_touching_infill(
            &out.boundary,
            &out.boundary_params,
            &boundary_intersection_points,
            &mut out.map_infill_end_point_to_boundary,
            bbox,
            infill_ordered,
            clip_distance,
            distance_colliding,
        );
    }

    out
}

/// `Fill::connect_infill(Polylines&&, const std::vector<const Polygon*>&, const BoundingBox&, Polylines&, double, const FillParams&)`.
pub fn connect_infill_polygon_refs(
    mut infill_ordered: Polylines,
    boundary_src: &[&Polygon],
    bbox: &BoundingBox,
    polylines_out: &mut Polylines,
    spacing: f64,
    params: &FillParams<'_>,
) {
    debug_assert!(!infill_ordered.is_empty());
    debug_assert!(params.anchor_length >= 0.0);
    debug_assert!(params.anchor_length_max >= 0.01);
    debug_assert!(params.anchor_length_max >= params.anchor_length);
    let anchor_length = scale_(params.anchor_length as f64);
    let anchor_length_max = scale_(params.anchor_length_max as f64);

    let mut graph = create_boundary_infill_graph(&infill_ordered, boundary_src, bbox, spacing);

    let mut merged_with: Vec<usize> = (0..infill_ordered.len()).collect();

    fn get_and_update_merged_with(merged_with: &mut [usize], polyline_idx: usize) -> usize {
        let mut last = polyline_idx;
        loop {
            let lower = merged_with[last];
            debug_assert!(lower <= last);
            if lower == last {
                merged_with[polyline_idx] = last;
                return last;
            }
            last = lower;
        }
    }

    let line_half_width = 0.5 * scale_(spacing);

    struct Arc {
        intersection: usize,
        arc_length: f64,
    }
    let mut arches: Vec<Arc> = Vec::new();
    if !params.dont_sort {
        let cps = &graph.map_infill_end_point_to_boundary;
        arches.reserve(cps.len());
        for (i, cp) in cps.iter().enumerate() {
            if cp.contour_idx != BOUNDARY_IDX_UNCONNECTED
                && cp.next_on_contour != i
                && could_connect_next(cps, i)
            {
                arches.push(Arc {
                    intersection: i,
                    arc_length: path_length_along_contour_ccw(
                        cp,
                        &cps[cp.next_on_contour],
                        *graph.boundary_params[cp.contour_idx].last().unwrap(),
                    ),
                });
            }
        }
        // `std::sort(arches, [](l, r) { return l.arc_length < r.arc_length; })`.
        // Equal-length arches (a crosshatch diagonal from corner to corner has
        // two) are left in whatever order the standard library's unstable sort
        // leaves them, and that order decides which one is taken. MSVC's
        // introsort is reproduced so the ties fall as in the Windows build of
        // OrcaSlicer 2.3.2 (see `algorithm::msvc_sort`).
        crate::algorithm::msvc_sort::msvc_sort_by(&mut arches, |l, r| l.arc_length < r.arc_length);
    }

    // FIXME improve the Traveling Salesman problem with 2-opt and 3-opt local optimization.
    for arc in &arches {
        let cp1 = arc.intersection;
        let cp2 = graph.map_infill_end_point_to_boundary[cp1].next_on_contour;
        if graph.map_infill_end_point_to_boundary[cp1].consumed
            || graph.map_infill_end_point_to_boundary[cp2].consumed
        {
            continue;
        }
        let polyline_idx1 = get_and_update_merged_with(&mut merged_with, cp1 / 2);
        let polyline_idx2 = get_and_update_merged_with(&mut merged_with, cp2 / 2);
        let contour_idx = graph.map_infill_end_point_to_boundary[cp1].contour_idx;
        if polyline_idx1 == polyline_idx2 {
            continue;
        }
        let pt1 = graph.boundary[contour_idx][graph.map_infill_end_point_to_boundary[cp1].point_idx];
        let pt2 = graph.boundary[contour_idx][graph.map_infill_end_point_to_boundary[cp2].point_idx];
        if arc.arc_length < anchor_length_max {
            // Not closing a loop, connecting the lines.
            if infill_ordered[polyline_idx1].points.first() == Some(&pt1) {
                infill_ordered[polyline_idx1].reverse();
            }
            if infill_ordered[polyline_idx2].points.last() == Some(&pt2) {
                infill_ordered[polyline_idx2].reverse();
            }
            let pl2 = infill_ordered[polyline_idx2].clone();
            take_cp(
                &mut infill_ordered[polyline_idx1],
                &pl2,
                &graph.boundary[contour_idx],
                &mut graph.map_infill_end_point_to_boundary,
                cp1,
                cp2,
                false,
            );
            // Mark the second polygon as merged with the first one.
            if polyline_idx2 < polyline_idx1 {
                let moved = std::mem::take(&mut infill_ordered[polyline_idx1]);
                infill_ordered[polyline_idx2] = moved;
                merged_with[polyline_idx1] = merged_with[polyline_idx2];
            } else {
                infill_ordered[polyline_idx2].points.clear();
                merged_with[polyline_idx2] = merged_with[polyline_idx1];
            }
        } else if anchor_length > scaled_eps() {
            // Move along the perimeter, but don't take the whole arc.
            let (contour, contour_params) = (
                graph.boundary[contour_idx].clone(),
                graph.boundary_params[contour_idx].clone(),
            );
            take_limited(
                &mut infill_ordered[polyline_idx1],
                &contour,
                &contour_params,
                &mut graph.map_infill_end_point_to_boundary,
                cp1,
                cp2,
                false,
                anchor_length,
                line_half_width,
            );
            take_limited(
                &mut infill_ordered[polyline_idx2],
                &contour,
                &contour_params,
                &mut graph.map_infill_end_point_to_boundary,
                cp2,
                cp1,
                true,
                anchor_length,
                line_half_width,
            );
        }
    }

    // Connect the remaining open infill lines to the perimeter lines if possible.
    for idx_cp in 0..graph.map_infill_end_point_to_boundary.len() {
        let (consumed, contour_idx) = {
            let cp = &graph.map_infill_end_point_to_boundary[idx_cp];
            (cp.consumed, cp.contour_idx)
        };
        if consumed || contour_idx == BOUNDARY_IDX_UNCONNECTED {
            continue;
        }
        let contour = graph.boundary[contour_idx].clone();
        let contour_params = graph.boundary_params[contour_idx].clone();
        let contour_length = *contour_params.last().unwrap();

        let cps = &graph.map_infill_end_point_to_boundary;
        let lprev = if could_connect_prev(cps, idx_cp) {
            path_length_along_contour_ccw(&cps[cps[idx_cp].prev_on_contour], &cps[idx_cp], contour_length)
        } else {
            f64::MAX
        };
        let lnext = if could_connect_next(cps, idx_cp) {
            path_length_along_contour_ccw(&cps[idx_cp], &cps[cps[idx_cp].next_on_contour], contour_length)
        } else {
            f64::MAX
        };
        let mut polyline_idx = get_and_update_merged_with(&mut merged_with, idx_cp / 2);
        let mut connected = false;
        for &l in &[f64::min(lprev, lnext), f64::max(lprev, lnext)] {
            if l == f64::MAX || l > anchor_length_max {
                break;
            }
            let reversed = l == lprev;
            let cp2 = if reversed {
                graph.map_infill_end_point_to_boundary[idx_cp].prev_on_contour
            } else {
                graph.map_infill_end_point_to_boundary[idx_cp].next_on_contour
            };
            if cp2 == NULL_CP {
                continue;
            }
            let polyline_idx2 = get_and_update_merged_with(&mut merged_with, cp2 / 2);
            if polyline_idx == polyline_idx2 {
                // Try the other side.
                continue;
            }
            // Not closing a loop.
            let pt = contour[graph.map_infill_end_point_to_boundary[idx_cp].point_idx];
            if infill_ordered[polyline_idx].points.first() == Some(&pt) {
                infill_ordered[polyline_idx].reverse();
            }
            let pt2 = contour[graph.map_infill_end_point_to_boundary[cp2].point_idx];
            if infill_ordered[polyline_idx2].points.last() == Some(&pt2) {
                infill_ordered[polyline_idx2].reverse();
            }
            let pl2 = infill_ordered[polyline_idx2].clone();
            take_cp(
                &mut infill_ordered[polyline_idx],
                &pl2,
                &contour,
                &mut graph.map_infill_end_point_to_boundary,
                idx_cp,
                cp2,
                reversed,
            );
            if polyline_idx < polyline_idx2 {
                merged_with[polyline_idx2] = polyline_idx;
                infill_ordered[polyline_idx2].points.clear();
            } else {
                merged_with[polyline_idx] = polyline_idx2;
                let moved = std::mem::take(&mut infill_ordered[polyline_idx]);
                infill_ordered[polyline_idx2] = moved;
                polyline_idx = polyline_idx2;
            }
            connected = true;
            break;
        }
        if !connected && anchor_length > scaled_eps() {
            // Let's take the longer now, as this improves the chance of another
            // hook to be placed on the other side of this contour point.
            let (lp, ln, prev, next) = {
                let cp = &graph.map_infill_end_point_to_boundary[idx_cp];
                (
                    cp.contour_not_taken_length_prev,
                    cp.contour_not_taken_length_next,
                    cp.prev_on_contour,
                    cp.next_on_contour,
                )
            };
            let l = f64::max(lp, ln);
            if l > scaled_eps() {
                let (target, clockwise) = if lp > ln { (prev, true) } else { (next, false) };
                if target != NULL_CP {
                    take_limited(
                        &mut infill_ordered[polyline_idx],
                        &contour,
                        &contour_params,
                        &mut graph.map_infill_end_point_to_boundary,
                        idx_cp,
                        target,
                        clockwise,
                        anchor_length,
                        line_half_width,
                    );
                }
            }
        }
    }

    polylines_out
        .reserve(polylines_out.len() + infill_ordered.iter().filter(|pl| !pl.points.is_empty()).count());
    for pl in infill_ordered.drain(..) {
        if !pl.points.is_empty() {
            polylines_out.push(pl);
        }
    }
}

/// `Fill::connect_infill(Polylines&&, const ExPolygon&, Polylines&, double, const FillParams&)`.
pub fn connect_infill_expolygon(
    infill_ordered: Polylines,
    boundary_src: &ExPolygon,
    polylines_out: &mut Polylines,
    spacing: f64,
    params: &FillParams<'_>,
) {
    debug_assert!(!boundary_src.contour.points.is_empty());
    let mut polygons_src: Vec<&Polygon> = Vec::with_capacity(boundary_src.holes.len() + 1);
    polygons_src.push(&boundary_src.contour);
    for polygon in &boundary_src.holes {
        polygons_src.push(polygon);
    }
    let bbox = crate::polygon::get_extents(&boundary_src.contour);
    connect_infill_polygon_refs(
        infill_ordered,
        &polygons_src,
        &bbox,
        polylines_out,
        spacing,
        params,
    );
}

/// `Fill::connect_infill(Polylines&&, const Polygons&, const BoundingBox&, Polylines&, double, const FillParams&)`.
pub fn connect_infill_polygons(
    infill_ordered: Polylines,
    boundary_src: &[Polygon],
    bbox: &BoundingBox,
    polylines_out: &mut Polylines,
    spacing: f64,
    params: &FillParams<'_>,
) {
    let polygons_src: Vec<&Polygon> = boundary_src.iter().collect();
    connect_infill_polygon_refs(
        infill_ordered,
        &polygons_src,
        bbox,
        polylines_out,
        spacing,
        params,
    );
}

/// `Fill::chain_or_connect_infill(Polylines&&, const ExPolygon&, Polylines&, double, const FillParams&)`.
pub fn chain_or_connect_infill(
    infill_ordered: Polylines,
    boundary: &ExPolygon,
    polylines_out: &mut Polylines,
    spacing: f64,
    params: &FillParams<'_>,
) {
    if infill_ordered.is_empty() {
        return;
    }
    if params.dont_connect() {
        let infill_ordered = if infill_ordered.len() > 1 {
            chain_polylines(infill_ordered, None)
        } else {
            infill_ordered
        };
        polylines_out.extend(infill_ordered);
    } else {
        connect_infill_expolygon(infill_ordered, boundary, polylines_out, spacing, params);
    }
}

/// `Slic3r::next_idx_modulo(i, container)`.
#[inline]
fn next_idx_modulo(idx: usize, count: usize) -> usize {
    let i = idx + 1;
    if i == count {
        0
    } else {
        i
    }
}

/// `Slic3r::prev_idx_modulo(i, container)`.
#[inline]
fn prev_idx_modulo(idx: usize, count: usize) -> usize {
    if idx == 0 {
        count - 1
    } else {
        idx - 1
    }
}

/// `Slic3r::mark_boundary_segments_overlapping_infill` (FillBase.cpp:1350).
///
/// After [`mark_boundary_segments_touching_infill`] has marked the boundary
/// segments overlapping *trimmed* infill lines there may still be very short
/// boundary segments left unmarked which nevertheless overlap an untrimmed
/// infill line completely. Mark those.
fn mark_boundary_segments_overlapping_infill(
    graph: &mut BoundaryInfillGraph,
    infill: &Polylines,
    spacing: f64,
) {
    let BoundaryInfillGraph {
        boundary,
        boundary_params,
        map_infill_end_point_to_boundary: cps,
    } = graph;
    // Upstream reads `SCALED_EPSILON` here, not `EPSILON`.
    let radius = 0.5 * (spacing + scaled_eps());
    let radius2 = radius * radius;
    for idx in 0..cps.len() {
        let contour_idx = cps[idx].contour_idx;
        if contour_idx == BOUNDARY_IDX_UNCONNECTED
            || cps[idx].next_on_contour == NULL_CP
            || cps[idx].prev_on_contour == NULL_CP
        {
            continue;
        }
        let point_idx = cps[idx].point_idx;
        let contour = &boundary[contour_idx];
        let contour_params = &boundary_params[contour_idx];
        let contour_length = *contour_params.last().expect("contour parametrization");
        let infill_polyline = &infill[idx / 2];
        debug_assert!(infill_polyline.points.len() == 2);
        let infill_a = infill_polyline.points[0].cast::<f64>();
        let infill_b = infill_polyline.points[infill_polyline.points.len() - 1].cast::<f64>();

        if cps[idx].could_take_next() {
            let next_point_idx = cps[point_idx_of(cps, idx, true)].point_idx;
            let limit = cps[idx].contour_not_taken_length_next;
            let mut inside = true;
            let mut i = point_idx;
            while i != next_point_idx {
                let j = next_idx_modulo(i, contour.len());
                let seg_pt2 = contour[j].cast::<f64>();
                if line_alg::distance_to_squared(infill_a, infill_b, seg_pt2) < radius2 {
                    // The segment is completely inside.
                } else {
                    let mut interval = (0.0f64, 0.0f64);
                    line_rounded_thick_segment_collision(
                        contour[i].cast::<f64>(),
                        seg_pt2,
                        infill_a,
                        infill_b,
                        radius,
                        &mut interval,
                    );
                    let len_out = closed_contour_distance_ccw(
                        contour_params[point_idx],
                        contour_params[i],
                        contour_length,
                    ) + interval.1;
                    if len_out < limit {
                        // Leaving the infill line region before running out of
                        // `contour_not_taken_length_next`, so at least some of
                        // the contour is outside and will be extruded.
                        inside = false;
                        break;
                    }
                }
                if closed_contour_distance_ccw(contour_params[point_idx], contour_params[j], contour_length)
                    >= limit
                {
                    break;
                }
                i = j;
            }
            if inside {
                if !cps[idx].next_trimmed {
                    // The arc from cp to cp.next_on_contour was not trimmed yet,
                    // but it overlaps the infill line completely.
                    let next = cps[idx].next_on_contour;
                    cps[next].trim_prev(0.);
                }
                cps[idx].trim_next(0.);
            }
        } else {
            cps[idx].trim_next(0.);
        }

        if cps[idx].could_take_prev() {
            let prev_point_idx = cps[point_idx_of(cps, idx, false)].point_idx;
            let limit = cps[idx].contour_not_taken_length_prev;
            let mut inside = true;
            let mut i = point_idx;
            while i != prev_point_idx {
                let j = prev_idx_modulo(i, contour.len());
                let seg_pt2 = contour[j].cast::<f64>();
                if line_alg::distance_to_squared(infill_a, infill_b, seg_pt2) < radius2 {
                    // The segment is completely inside.
                } else {
                    let mut interval = (0.0f64, 0.0f64);
                    line_rounded_thick_segment_collision(
                        contour[i].cast::<f64>(),
                        seg_pt2,
                        infill_a,
                        infill_b,
                        radius,
                        &mut interval,
                    );
                    let len_out = closed_contour_distance_cw(
                        contour_params[point_idx],
                        contour_params[i],
                        contour_length,
                    ) + interval.1;
                    if len_out < limit {
                        inside = false;
                        break;
                    }
                }
                if closed_contour_distance_cw(contour_params[point_idx], contour_params[j], contour_length)
                    >= limit
                {
                    break;
                }
                i = j;
            }
            if inside {
                if !cps[idx].prev_trimmed {
                    let prev = cps[idx].prev_on_contour;
                    cps[prev].trim_next(0.);
                }
                cps[idx].trim_prev(0.);
            }
        } else {
            cps[idx].trim_prev(0.);
        }
    }
}

/// `cp.next_on_contour` / `cp.prev_on_contour` as an index, for the places that
/// need it while `cps` is borrowed.
#[inline]
fn point_idx_of(cps: &[ContourIntersectionPoint], idx: usize, next: bool) -> usize {
    if next {
        cps[idx].next_on_contour
    } else {
        cps[idx].prev_on_contour
    }
}

/// `Slic3r::base_support_extend_infill_lines` (FillBase.cpp:1826).
///
/// Extends the *end points* of the infill lines along the boundary where the
/// boundary runs close to the line's own direction; it never creates a line.
fn base_support_extend_infill_lines(
    infill: &mut Polylines,
    graph: &mut BoundaryInfillGraph,
    spacing: f64,
    params: &FillParams<'_>,
) {
    let line_spacing = scale_(spacing) / params.density as f64;
    // Maximum deviation perpendicular to the infill line to allow merging as a
    // continuation of the same infill line.
    let dist_max_x = (line_spacing * 0.33) as CoordT;
    // Minimum length of the arc away from the infill end point to allow merging
    // as a continuation of the same infill line.
    let dist_min_y = (line_spacing * 0.5) as CoordT;

    for idx in 0..graph.map_infill_end_point_to_boundary.len() {
        let cp = graph.map_infill_end_point_to_boundary[idx];
        // An infill end point that never attached to a boundary. Upstream
        // dereferences the null neighbour here; skip it instead.
        if cp.contour_idx == BOUNDARY_IDX_UNCONNECTED
            || cp.next_on_contour == NULL_CP
            || cp.prev_on_contour == NULL_CP
        {
            continue;
        }
        let contour_idx = cp.contour_idx;
        let pt = graph.boundary[contour_idx][cp.point_idx];
        let first = BoundaryInfillGraph::first(idx);
        let mut extend_next_idx: Option<usize> = None;
        let mut extend_prev_idx: Option<usize> = None;
        let mut dist_y_prev: CoordT = 0;
        let mut dist_y_next: CoordT = 0;
        let mut arc_len_prev = 0.0f64;
        let mut arc_len_next = 0.0f64;

        {
            let contour = &graph.boundary[contour_idx];
            let contour_param = &graph.boundary_params[contour_idx];
            let contour_length = *contour_param.last().expect("contour parametrization");

            if !graph.next_vertical(idx) {
                let stop = graph.map_infill_end_point_to_boundary[cp.next_on_contour].point_idx;
                let mut i = cp.point_idx;
                let mut j = next_idx_modulo(i, contour.len());
                while j != stop {
                    if (contour[j].x - pt.x).abs() > dist_max_x {
                        break;
                    }
                    i = j;
                    j = next_idx_modulo(j, contour.len());
                }
                if i != cp.point_idx {
                    let mut dist_y = contour[i].y - pt.y;
                    if first {
                        dist_y = -dist_y;
                    }
                    if dist_y > dist_min_y {
                        let len = closed_contour_distance_ccw(
                            contour_param[cp.point_idx],
                            contour_param[i],
                            contour_length,
                        );
                        if len < cp.contour_not_taken_length_next {
                            extend_next_idx = Some(i);
                            dist_y_next = dist_y;
                            arc_len_next = len;
                        }
                    }
                }
            }

            if !graph.prev_vertical(idx) {
                let stop = graph.map_infill_end_point_to_boundary[cp.prev_on_contour].point_idx;
                let mut i = cp.point_idx;
                let mut j = prev_idx_modulo(i, contour.len());
                while j != stop {
                    if (contour[j].x - pt.x).abs() > dist_max_x {
                        break;
                    }
                    i = j;
                    j = prev_idx_modulo(j, contour.len());
                }
                if i != cp.point_idx {
                    let mut dist_y = contour[i].y - pt.y;
                    if first {
                        dist_y = -dist_y;
                    }
                    if dist_y > dist_min_y {
                        let len = closed_contour_distance_ccw(
                            contour_param[i],
                            contour_param[cp.point_idx],
                            contour_length,
                        );
                        if len < cp.contour_not_taken_length_prev {
                            extend_prev_idx = Some(i);
                            dist_y_prev = dist_y;
                            arc_len_prev = len;
                        }
                    }
                }
            }
        }

        if extend_prev_idx.is_some() && extend_next_idx.is_some() {
            // Which side to move the point to? Upstream writes this as
            // `dist_y_prev < dist_y_next ? extend_prev_idx : extend_next_idx = -1`
            // (FillBase.cpp:1906), i.e. the *selected* index is the one cleared.
            if dist_y_prev < dist_y_next {
                extend_prev_idx = None;
            } else {
                extend_next_idx = None;
            }
        }

        let infill_line = &mut infill[idx / 2];
        let BoundaryInfillGraph {
            boundary,
            boundary_params,
            map_infill_end_point_to_boundary: cps,
        } = graph;
        let contour = &boundary[contour_idx];
        let contour_param = &boundary_params[contour_idx];
        let contour_length = *contour_param.last().expect("contour parametrization");

        if let Some(target) = extend_prev_idx {
            if first {
                infill_line.reverse();
            }
            take_cw_full(infill_line, contour, cps[idx].point_idx, target);
            if first {
                infill_line.reverse();
            }
            cps[idx].point_idx = target;
            if cps[idx].prev_trimmed {
                cps[idx].contour_not_taken_length_prev -= arc_len_prev;
            } else {
                let prev = cps[idx].prev_on_contour;
                let len = closed_contour_distance_ccw(
                    contour_param[cps[prev].point_idx],
                    contour_param[cps[idx].point_idx],
                    contour_length,
                );
                cps[idx].contour_not_taken_length_prev = len;
                cps[prev].contour_not_taken_length_next = len;
            }
            cps[idx].trim_next(0.);
            let next = cps[idx].next_on_contour;
            cps[next].prev_trimmed = true;
        } else if let Some(target) = extend_next_idx {
            if first {
                infill_line.reverse();
            }
            take_ccw_full(infill_line, contour, cps[idx].point_idx, target);
            if first {
                infill_line.reverse();
            }
            cps[idx].point_idx = target;
            cps[idx].trim_prev(0.);
            let prev = cps[idx].prev_on_contour;
            cps[prev].next_trimmed = true;
            if cps[idx].next_trimmed {
                cps[idx].contour_not_taken_length_next -= arc_len_next;
            } else {
                let next = cps[idx].next_on_contour;
                let len = closed_contour_distance_ccw(
                    contour_param[cps[idx].point_idx],
                    contour_param[cps[next].point_idx],
                    contour_length,
                );
                cps[idx].contour_not_taken_length_next = len;
                cps[next].contour_not_taken_length_prev = len;
            }
        }
        // `cp.param` is deliberately left stale here, exactly as upstream leaves
        // it: `base_support_extend_infill_lines` moves `point_idx` and rewrites
        // the not-taken lengths but never re-parametrizes the end point.
    }
}

/// Which side of the vertical band a point falls on, for [`emit_loops_in_band`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BandSide {
    Left,
    Right,
    Mid,
}

/// The `State` class local to `emit_loops_in_band` (FillBase.cpp:2016).
struct BandState<'a> {
    left: CoordT,
    right: CoordT,
    min_length: f64,
    polylines_out: &'a mut Polylines,
    polyline: Polyline,
    /// Index one past the last point of the part of `polyline` that may be
    /// emitted. Zero means "nothing emittable yet", and `finalize` then throws
    /// the whole polyline away — an upstream quirk, see [`BandState::finalize`].
    polyline_end: usize,
    side1: BandSide,
}

impl BandState<'_> {
    fn add_inner_point(&mut self, p: Point) {
        self.polyline.points.push(p);
    }

    fn add_outer_point(&mut self, p: Point) {
        if self.polyline_end > 0 {
            self.polyline.points.push(p);
        }
    }

    /// `leaving` is upstream's `InOutBand::Leaving`.
    fn add_interpolated_point(&mut self, p1: Point, p2: Point, side: BandSide, leaving: bool) {
        debug_assert!(side != BandSide::Mid);
        let x = if side == BandSide::Left {
            self.left
        } else {
            self.right
        };
        let y = p1.y + ((x - p1.x) as f64 * (p2.y - p1.y) as f64 / (p2.x - p1.x) as f64) as CoordT;
        if leaving {
            debug_assert!(self.polyline_end == 0);
            self.polyline_end = self.polyline.points.len();
            self.polyline.points.push(Point::new(x, y));
        } else if self.polyline_end > 0 {
            if (self.side1 == BandSide::Left) == (y - self.polyline.points[self.polyline_end].y < 0) {
                // Emit the vertical segment: drop the point where the source
                // contour was last split at `left` / `right`.
                self.polyline.points.remove(self.polyline_end);
            } else {
                // Don't emit the vertical segment, split the contour instead.
                self.finalize();
                self.polyline.points.push(Point::new(x, y));
            }
            self.polyline_end = 0;
        } else {
            self.polyline.points.push(Point::new(x, y));
        }
    }

    fn finalize(&mut self) {
        // Upstream truncates to `m_polyline_end`; with `m_polyline_end == 0`
        // that discards the whole polyline, which is how a run that never left
        // the band ends up emitting nothing. Ported as-is.
        self.polyline.points.truncate(self.polyline_end);
        if !self.polyline.points.is_empty() {
            let join = match self.polylines_out.last() {
                Some(last) => {
                    let d = last.points[last.points.len() - 1] - self.polyline.points[0];
                    // Upstream compares a *squared* distance against
                    // SCALED_EPSILON, not against its square. Ported as-is.
                    (d.x as f64 * d.x as f64 + d.y as f64 * d.y as f64) < scaled_eps()
                }
                None => false,
            };
            if join {
                let tail: Vec<Point> = self.polyline.points[1..].to_vec();
                self.polylines_out
                    .last_mut()
                    .expect("checked above")
                    .points
                    .extend(tail);
            } else if self.polyline.length() > self.min_length {
                self.polylines_out.push(std::mem::take(&mut self.polyline));
            }
            self.polyline.points.clear();
        }
    }
}

/// `Slic3r::emit_loops_in_band` (FillBase.cpp:1947).
///
/// Emits contour loops tracing `contour` from `tbegin` to `tend` inside the
/// vertical band `(left, right)`. The contour is expected to leave the band at
/// both ends of the span.
#[allow(clippy::too_many_arguments)]
fn emit_loops_in_band(
    left: CoordT,
    right: CoordT,
    contour: &Points,
    contour_params: &[f64],
    tbegin: f64,
    tend: f64,
    min_length: f64,
    polylines_out: &mut Polylines,
) {
    debug_assert!(left < right);
    debug_assert!(contour.len() + 1 == contour_params.len());
    if contour.len() < 3 {
        return;
    }

    // The first and last segment contain tbegin and tend respectively.
    let lower_bound = |t: f64| contour_params.partition_point(|&p| p < t);
    let mut ibegin = lower_bound(tbegin);
    let mut iend = lower_bound(tend);
    if ibegin >= contour_params.len() || iend >= contour_params.len() {
        return;
    }
    if contour_params[ibegin] != tbegin {
        if ibegin == 0 {
            return;
        }
        ibegin -= 1;
    }
    if ibegin == contour.len() {
        ibegin = 0;
    }
    if iend == contour.len() {
        iend = 0;
    }
    if ibegin == iend {
        return;
    }

    // Trim the start and end segments to get the start and end points.
    let pbegin = {
        let t1 = contour_params[ibegin];
        let t2 = contour_params[next_idx_modulo(ibegin, contour_params.len())];
        lerp_point(
            contour[ibegin],
            contour[next_idx_modulo(ibegin, contour.len())],
            ((tbegin - t1) / (t2 - t1)).clamp(0., 1.),
        )
    };
    let pend = {
        let t1 = contour_params[iend];
        let t2 = contour_params[prev_idx_modulo(iend, contour_params.len())];
        lerp_point(
            contour[iend],
            contour[prev_idx_modulo(iend, contour.len())],
            ((tend - t1) / (t2 - t1)).clamp(0., 1.),
        )
    };

    let side_of = |p: Point| {
        if p.x < left {
            BandSide::Left
        } else if p.x > right {
            BandSide::Right
        } else {
            BandSide::Mid
        }
    };

    let mut state = BandState {
        left,
        right,
        min_length,
        polylines_out,
        polyline: Polyline::default(),
        polyline_end: 0,
        side1: side_of(pbegin),
    };

    let mut p1 = pbegin;
    if state.side1 == BandSide::Mid {
        state.add_inner_point(p1);
    }

    let mut i = ibegin;
    while i != iend {
        let inext = next_idx_modulo(i, contour.len());
        let p2 = if inext == iend { pend } else { contour[inext] };
        let side2 = side_of(p2);
        if state.side1 == BandSide::Mid {
            if side2 == BandSide::Mid {
                // Inside the band.
                state.add_inner_point(p2);
            } else {
                // From inside the band to outside.
                state.add_interpolated_point(p1, p2, side2, true);
                state.add_outer_point(p2);
            }
        } else if side2 == BandSide::Mid {
            // From outside the band into it.
            let s1 = state.side1;
            state.add_interpolated_point(p1, p2, s1, false);
            state.add_inner_point(p2);
        } else if state.side1 != side2 {
            // Both points outside the band, on opposite sides.
            let s1 = state.side1;
            state.add_interpolated_point(p1, p2, s1, false);
            state.add_interpolated_point(p1, p2, side2, true);
        } else {
            // The whole segment is outside.
            state.add_outer_point(p2);
        }
        state.side1 = side2;
        p1 = p2;
        i = inext;
    }
    state.finalize();
}

/// `Slic3r::SupportArcCost` (FillBase.cpp:2166): how much a perimeter segment
/// connecting two infill lines is worth for the structural stability of the
/// support.
#[derive(Debug, Clone, Copy, Default)]
struct SupportArcCost {
    /// Connects one end of an infill line to the other end of the same line.
    self_loop: bool,
    /// Part of the arc touches some infill line.
    open: bool,
    /// Zero means "don't take"; higher is more likely to be taken.
    cost: f64,
}

/// `Slic3r::evaluate_support_arch_cost` (FillBase.cpp:2178).
fn evaluate_support_arch_cost(pl: &Polyline) -> f64 {
    let front = pl.points[0];
    let back = pl.points[pl.points.len() - 1];
    let (ymin, ymax) = if front.y > back.y {
        (back.y, front.y)
    } else {
        (front.y, back.y)
    };
    let a = front.cast::<f64>();
    let b = back.cast::<f64>();
    let mut dmax = 0.0f64;
    for pt in &pl.points {
        let d = line_alg::distance_to(a, b, pt.cast::<f64>());
        dmax = dmax.max(d).max(((pt.y - ymax) as f64).max((ymin - pt.y) as f64));
    }
    dmax
}

/// `Slic3r::evaluate_support_arches` (FillBase.cpp:2195): the prev / next arch
/// cost of every infill line end point, indexed `cp_idx * 2 (+ 1)`.
fn evaluate_support_arches(graph: &BoundaryInfillGraph) -> Vec<SupportArcCost> {
    let cps = &graph.map_infill_end_point_to_boundary;
    let mut arches = vec![SupportArcCost::default(); cps.len() * 2];
    let mut pl = Polyline::default();
    for (idx, cp) in cps.iter().enumerate() {
        let other_end = BoundaryInfillGraph::other(idx);
        let contour = &graph.boundary[cp.contour_idx];
        let params = &graph.boundary_params[cp.contour_idx];

        arches[idx * 2].self_loop = cp.prev_on_contour == other_end;
        arches[idx * 2].open = cp.prev_trimmed;
        arches[idx * 2 + 1].self_loop = cp.next_on_contour == other_end;
        arches[idx * 2 + 1].open = cp.next_trimmed;

        if cp.contour_not_taken_length_next > scaled_eps() {
            pl.points.clear();
            pl.points.push(graph.point(cp));
            let end = cps[cp.next_on_contour].point_idx;
            if cp.next_trimmed {
                take_ccw_limited(
                    &mut pl,
                    contour,
                    params,
                    cp.point_idx,
                    end,
                    cp.contour_not_taken_length_next,
                );
            } else {
                take_ccw_full(&mut pl, contour, cp.point_idx, end);
            }
            arches[idx * 2 + 1].cost = evaluate_support_arch_cost(&pl);
        }

        if cp.contour_not_taken_length_prev > scaled_eps() {
            pl.points.clear();
            pl.points.push(graph.point(cp));
            let end = cps[cp.prev_on_contour].point_idx;
            if cp.prev_trimmed {
                take_cw_limited(
                    &mut pl,
                    contour,
                    params,
                    cp.point_idx,
                    end,
                    cp.contour_not_taken_length_prev,
                );
            } else {
                take_cw_full(&mut pl, contour, cp.point_idx, end);
            }
            arches[idx * 2].cost = evaluate_support_arch_cost(&pl);
        }
    }
    arches
}

/// `get_and_update_merged_with`, the union-find local to
/// `Fill::connect_base_support` (FillBase.cpp:2325).
fn get_and_update_merged_with(merged_with: &mut [usize], cp_idx: usize) -> usize {
    let polyline_idx = cp_idx / 2;
    let mut last = polyline_idx;
    loop {
        let lower = merged_with[last];
        debug_assert!(lower <= last);
        if lower == last {
            merged_with[polyline_idx] = last;
            return last;
        }
        last = lower;
    }
}

/// Two distinct elements of a slice, both mutable.
fn two_mut<T>(v: &mut [T], i: usize, j: usize) -> (&mut T, &mut T) {
    debug_assert!(i != j);
    if i < j {
        let (a, b) = v.split_at_mut(j);
        (&mut a[i], &mut b[0])
    } else {
        let (a, b) = v.split_at_mut(i);
        (&mut b[0], &mut a[j])
    }
}

/// The `take_next` lambda of `Fill::connect_base_support` (FillBase.cpp:2361).
///
/// Connects the infill lines at `cp_idx` and `cp_idx.next_on_contour`. If the
/// whole arch cannot be taken then, with `take_first`, take the infill line at
/// `cp` plus an arc towards `next_on_contour`; otherwise take the line at
/// `next_on_contour` plus an arc back towards `cp`.
#[allow(clippy::too_many_arguments)]
fn cbs_take_next(
    graph: &mut BoundaryInfillGraph,
    infill_ordered: &mut Polylines,
    merged_with: &mut [usize],
    cp_idx: usize,
    take_first: bool,
    line_half_width: f64,
    trim_length: f64,
) {
    let cp1 = cp_idx;
    let cp2 = graph.map_infill_end_point_to_boundary[cp_idx].next_on_contour;
    if cp2 == NULL_CP {
        return;
    }
    let consumed = if take_first {
        graph.map_infill_end_point_to_boundary[cp1].consumed
    } else {
        graph.map_infill_end_point_to_boundary[cp2].consumed
    };
    if consumed {
        return;
    }
    let polyline_idx1 = get_and_update_merged_with(merged_with, cp1);
    let polyline_idx2 = get_and_update_merged_with(merged_with, cp2);

    let contour_idx = graph.map_infill_end_point_to_boundary[cp1].contour_idx;
    let contour_length = *graph.boundary_params[contour_idx]
        .last()
        .expect("contour parametrization");

    let mut trimmed = if take_first {
        graph.map_infill_end_point_to_boundary[cp1].next_trimmed
    } else {
        graph.map_infill_end_point_to_boundary[cp2].prev_trimmed
    };
    if !trimmed {
        // Trim the end if closing a loop or making a T joint.
        trimmed = cp1 == cp2
            || polyline_idx1 == polyline_idx2
            || if take_first {
                graph.map_infill_end_point_to_boundary[cp2].consumed
            } else {
                graph.map_infill_end_point_to_boundary[cp1].consumed
            };
        if !trimmed {
            // A self loop connecting the two end points of the same infill line.
            trimmed = cp2 == BoundaryInfillGraph::other(cp1);
        }
        if trimmed {
            let len = if cp1 == cp2 {
                contour_length
            } else {
                path_length_along_contour_ccw(
                    &graph.map_infill_end_point_to_boundary[cp1],
                    &graph.map_infill_end_point_to_boundary[cp2],
                    contour_length,
                )
            };
            let cps = &mut graph.map_infill_end_point_to_boundary;
            if take_first {
                cps[cp1].trim_next((len - trim_length - scaled_eps()).max(0.));
                cps[cp2].trim_prev(0.);
            } else {
                cps[cp1].trim_next(0.);
                cps[cp2].trim_prev((len - trim_length - scaled_eps()).max(0.));
            }
        }
    }

    let BoundaryInfillGraph {
        boundary,
        boundary_params,
        map_infill_end_point_to_boundary: cps,
    } = graph;
    let contour = &boundary[contour_idx];
    let contour_params = &boundary_params[contour_idx];

    if trimmed {
        if take_first {
            take_limited(
                &mut infill_ordered[polyline_idx1],
                contour,
                contour_params,
                cps,
                cp1,
                cp2,
                false,
                1e10,
                line_half_width,
            );
        } else {
            take_limited(
                &mut infill_ordered[polyline_idx2],
                contour,
                contour_params,
                cps,
                cp2,
                cp1,
                true,
                1e10,
                line_half_width,
            );
        }
    } else if !cps[cp1].consumed && !cps[cp2].consumed {
        debug_assert!(polyline_idx1 != polyline_idx2);
        let (pl1, pl2) = two_mut(infill_ordered, polyline_idx1, polyline_idx2);
        if pl1.points.first() == Some(&contour[cps[cp1].point_idx]) {
            pl1.reverse();
        }
        if pl2.points.last() == Some(&contour[cps[cp2].point_idx]) {
            pl2.reverse();
        }
        take_cp(pl1, pl2, contour, cps, cp1, cp2, false);
        if polyline_idx2 < polyline_idx1 {
            *pl2 = std::mem::take(pl1);
            merged_with[polyline_idx1] = merged_with[polyline_idx2];
        } else {
            pl2.points.clear();
            merged_with[polyline_idx2] = merged_with[polyline_idx1];
        }
    }
}

/// `Fill::connect_base_support` (FillBase.cpp:2239), the sparse support base
/// connector. Both `infill_ordered` and `polylines_out` are in the rotated
/// frame, so the infill lines are strictly vertical.
pub fn connect_base_support(
    mut infill_ordered: Polylines,
    boundary_src: &[&Polygon],
    bbox: &BoundingBox,
    polylines_out: &mut Polylines,
    spacing: f64,
    params: &FillParams<'_>,
) {
    if infill_ordered.is_empty() {
        return;
    }
    let mut graph = create_boundary_infill_graph(&infill_ordered, boundary_src, bbox, spacing);

    let line_half_width = 0.5 * scale_(spacing);
    let line_spacing = scale_(spacing) / params.density as f64;
    let min_arch_length = 1.3 * line_spacing;
    let trim_length = line_half_width * 0.3;

    // `mark_boundary_segments_touching_infill` (inside `create_boundary_infill_graph`)
    // leaves very short boundary segments unmarked; mark those now.
    mark_boundary_segments_overlapping_infill(&mut graph, &infill_ordered, scale_(spacing));

    // Loops with no infill end point at all are extruded as perimeters.
    for i in 0..graph.boundary.len() {
        let attached = graph
            .map_infill_end_point_to_boundary
            .iter()
            .filter(|cp| cp.contour_idx == i)
            .count();
        if attached == 0
            && *graph.boundary_params[i].last().expect("contour parametrization")
                > trim_length + 0.5 * line_spacing
        {
            let mut pl = Polyline::from_points(graph.boundary[i].clone());
            if pl.points.is_empty() {
                continue;
            }
            let first = pl.points[0];
            pl.points.push(first);
            pl.clip_end(trim_length);
            if pl.points.len() > 1 {
                polylines_out.push(pl);
            }
        }
    }

    // Before processing the boundary arches, emit those which were trimmed by
    // the infill lines at both sides but which still depart from the infill line
    // at least once after touching it.
    for idx in 0..graph.map_infill_end_point_to_boundary.len() {
        let cp = graph.map_infill_end_point_to_boundary[idx];
        if cp.next_on_contour == NULL_CP {
            continue;
        }
        let next = graph.map_infill_end_point_to_boundary[cp.next_on_contour];
        if !(cp.next_trimmed && next.prev_trimmed) {
            continue;
        }
        // The arch leaves one infill line and ends up at the same one or at the
        // neighbouring one, touching one of them at least once. Trace it and
        // emit the parts that are neither attached to the end points nor
        // overlapping those two infill lines.
        let first = BoundaryInfillGraph::first(idx);
        let x = graph.point(&cp).x;
        let (left, right) = if first {
            (
                (x as f64 + line_half_width) as CoordT,
                (x as f64 + line_spacing - line_half_width) as CoordT,
            )
        } else {
            (
                (x as f64 - (line_spacing - line_half_width)) as CoordT,
                (x as f64 - line_half_width) as CoordT,
            )
        };
        let contour_length = *graph.boundary_params[cp.contour_idx]
            .last()
            .expect("contour parametrization");
        let mut param_start = cp.param + cp.contour_not_taken_length_next;
        let mut param_end = next.param - next.contour_not_taken_length_prev;
        if param_start >= contour_length {
            param_start -= contour_length;
        }
        if param_end < 0. {
            param_end += contour_length;
        }
        if left < right && param_start >= 0. && param_end >= 0. {
            emit_loops_in_band(
                left,
                right,
                &graph.boundary[cp.contour_idx],
                &graph.boundary_params[cp.contour_idx],
                param_start,
                param_end,
                0.5 * line_spacing,
                polylines_out,
            );
        }
    }

    base_support_extend_infill_lines(&mut infill_ordered, &mut graph, spacing, params);

    let mut merged_with: Vec<usize> = (0..infill_ordered.len()).collect();

    let vertical = |dir: GraphDirection| dir == GraphDirection::Up || dir == GraphDirection::Down;
    // When both the left and the right arch connected to cp are vertical (they
    // end up at the same vertical infill line), which one to take?
    let take_vertical_prev = |cp: &ContourIntersectionPoint| {
        if cp.prev_trimmed == cp.next_trimmed {
            // Both are trimmed or both are not. Take the longer contour.
            cp.contour_not_taken_length_prev > cp.contour_not_taken_length_next
        } else {
            // One is trimmed, the other is not. Take the one that is not.
            !cp.prev_trimmed && cp.next_trimmed
        }
    };

    // Consume all vertical arches. If a vertical arch touches a neighbouring
    // vertical infill line, and is therefore trimmed, only consume the trimmed
    // part if it is longer than min_arch_length.
    for idx in 0..graph.map_infill_end_point_to_boundary.len() {
        let cp = graph.map_infill_end_point_to_boundary[idx];
        if cp.consumed || cp.next_on_contour == NULL_CP || cp.prev_on_contour == NULL_CP {
            continue;
        }
        let cp_other = BoundaryInfillGraph::other(idx);
        let dir_prev = graph.dir_prev(idx);
        let dir_next = graph.dir_next(idx);
        let can_take_prev = vertical(dir_prev)
            && !graph.map_infill_end_point_to_boundary[cp.prev_on_contour].consumed
            && cp.prev_on_contour != cp_other;
        let can_take_next = vertical(dir_next)
            && !graph.map_infill_end_point_to_boundary[cp.next_on_contour].consumed
            && cp.next_on_contour != cp_other;
        if can_take_prev && (!can_take_next || take_vertical_prev(&cp)) {
            if !cp.prev_trimmed || cp.contour_not_taken_length_prev > min_arch_length {
                cbs_take_next(
                    &mut graph,
                    &mut infill_ordered,
                    &mut merged_with,
                    cp.prev_on_contour,
                    false,
                    line_half_width,
                    trim_length,
                );
            }
        } else if can_take_next && (!cp.next_trimmed || cp.contour_not_taken_length_next > min_arch_length) {
            cbs_take_next(
                &mut graph,
                &mut infill_ordered,
                &mut merged_with,
                idx,
                true,
                line_half_width,
                trim_length,
            );
        }
    }

    let arches = evaluate_support_arches(&graph);
    let cost_low = line_spacing * 1.3;
    let cost_high = line_spacing * 2.;
    let cost_veryhigh = line_spacing * 3.;

    // Connect along the arches that are clearly worth taking.
    {
        let mut selected: Vec<usize> = Vec::with_capacity(graph.map_infill_end_point_to_boundary.len());
        for idx in 0..graph.map_infill_end_point_to_boundary.len() {
            if graph.map_infill_end_point_to_boundary[idx].consumed {
                continue;
            }
            let cost_prev = arches[idx * 2].cost;
            let cost_next = arches[idx * 2 + 1].cost;
            let (cost_min, cost_max) = if cost_prev > cost_next {
                (cost_next, cost_prev)
            } else {
                (cost_prev, cost_next)
            };
            if cost_max < cost_low || cost_min > cost_high {
                // Take neither; the zig-zag pass below will connect these.
                continue;
            }
            if (cost_max - cost_min) / cost_max < 0.25 {
                continue;
            }
            if cost_prev > cost_low {
                selected.push(idx * 2);
            }
            if cost_next > cost_low {
                selected.push(idx * 2 + 1);
            }
        }
        // Take the longest arch first (`std::sort` on `l->cost > r->cost`,
        // FillBase.cpp:2491). Two arches of equal cost tie, and the tie is not
        // harmless: the loop below skips an arch whose end point a previously
        // taken arch already consumed, so which of two equal-cost arches comes
        // first decides which one is taken. `msvc_sort_by` puts the ties where
        // the Windows build of OrcaSlicer 2.3.2 puts them.
        crate::algorithm::msvc_sort::msvc_sort_by(&mut selected, |&l, &r| arches[l].cost > arches[r].cost);
        for arc in selected {
            let idx = arc / 2;
            if !graph.map_infill_end_point_to_boundary[idx].consumed {
                if arc & 1 == 0 {
                    let prev = graph.map_infill_end_point_to_boundary[idx].prev_on_contour;
                    cbs_take_next(
                        &mut graph,
                        &mut infill_ordered,
                        &mut merged_with,
                        prev,
                        false,
                        line_half_width,
                        trim_length,
                    );
                } else {
                    cbs_take_next(
                        &mut graph,
                        &mut infill_ordered,
                        &mut merged_with,
                        idx,
                        true,
                        line_half_width,
                        trim_length,
                    );
                }
            }
        }
    }

    // Traverse the unconnected lines in a zig-zag fashion, left to right only.
    for idx in 0..graph.map_infill_end_point_to_boundary.len() {
        if graph.map_infill_end_point_to_boundary[idx].consumed {
            continue;
        }
        if BoundaryInfillGraph::first(idx) {
            let next = graph.map_infill_end_point_to_boundary[idx].next_on_contour;
            // Only connect if the two lines are not the same line already.
            if get_and_update_merged_with(&mut merged_with, idx)
                != get_and_update_merged_with(&mut merged_with, next)
            {
                cbs_take_next(
                    &mut graph,
                    &mut infill_ordered,
                    &mut merged_with,
                    idx,
                    true,
                    line_half_width,
                    trim_length,
                );
            }
        } else {
            let prev = graph.map_infill_end_point_to_boundary[idx].prev_on_contour;
            if get_and_update_merged_with(&mut merged_with, idx)
                != get_and_update_merged_with(&mut merged_with, prev)
            {
                cbs_take_next(
                    &mut graph,
                    &mut infill_ordered,
                    &mut merged_with,
                    prev,
                    false,
                    line_half_width,
                    trim_length,
                );
            }
        }
    }

    // Add the left caps.
    for idx in 0..graph.map_infill_end_point_to_boundary.len() {
        let other_end = BoundaryInfillGraph::other(idx);
        let cp = graph.map_infill_end_point_to_boundary[idx];
        let loop_next = cp.next_on_contour == other_end;
        let loop_prev = graph.map_infill_end_point_to_boundary[other_end].next_on_contour == idx;
        debug_assert!(arches[idx * 2].self_loop == loop_prev);
        debug_assert!(arches[idx * 2 + 1].self_loop == loop_next);
        if loop_prev && cp.could_take_prev() {
            cbs_take_next(
                &mut graph,
                &mut infill_ordered,
                &mut merged_with,
                cp.prev_on_contour,
                false,
                line_half_width,
                trim_length,
            );
        }
        if loop_next && graph.map_infill_end_point_to_boundary[idx].could_take_next() {
            cbs_take_next(
                &mut graph,
                &mut infill_ordered,
                &mut merged_with,
                idx,
                true,
                line_half_width,
                trim_length,
            );
        }
    }

    // Connect with T joints using long arches. Loops are only created if a very
    // long arc has to be added.
    {
        let mut candidates: Vec<usize> = Vec::new();
        for idx in 0..graph.map_infill_end_point_to_boundary.len() {
            let cp = &graph.map_infill_end_point_to_boundary[idx];
            if cp.could_take_prev() {
                candidates.push(idx * 2);
            }
            if cp.could_take_next() {
                candidates.push(idx * 2 + 1);
            }
        }
        // `std::sort` on `c1->cost > c2->cost` (FillBase.cpp:2631). As above, a
        // tie between two equal-cost candidates decides which of the two is
        // taken, because taking one can leave the other unable to connect.
        crate::algorithm::msvc_sort::msvc_sort_by(&mut candidates, |&l, &r| arches[l].cost > arches[r].cost);
        for candidate in candidates {
            let idx = candidate / 2;
            let cp = graph.map_infill_end_point_to_boundary[idx];
            if candidate & 1 == 0 {
                if cp.could_take_prev()
                    && (get_and_update_merged_with(&mut merged_with, idx)
                        != get_and_update_merged_with(&mut merged_with, cp.prev_on_contour)
                        || arches[candidate].cost > cost_high)
                {
                    cbs_take_next(
                        &mut graph,
                        &mut infill_ordered,
                        &mut merged_with,
                        cp.prev_on_contour,
                        false,
                        line_half_width,
                        trim_length,
                    );
                }
            } else if cp.could_take_next()
                && (get_and_update_merged_with(&mut merged_with, idx)
                    != get_and_update_merged_with(&mut merged_with, cp.next_on_contour)
                    || arches[candidate].cost > cost_high)
            {
                cbs_take_next(
                    &mut graph,
                    &mut infill_ordered,
                    &mut merged_with,
                    idx,
                    true,
                    line_half_width,
                    trim_length,
                );
            }
        }
    }

    // Add very long arches and reasonably long caps even where both end points
    // were already consumed.
    let cap_cost = 0.5 * line_spacing;
    for idx in 0..graph.map_infill_end_point_to_boundary.len() {
        let cost_prev = arches[idx * 2];
        let cost_next = arches[idx * 2 + 1];
        if graph.map_infill_end_point_to_boundary[idx].contour_not_taken_length_prev > scaled_eps()
            && (if cost_prev.self_loop {
                cost_prev.cost > cap_cost
            } else {
                cost_prev.cost > cost_veryhigh
            })
        {
            let cp = graph.map_infill_end_point_to_boundary[idx];
            let mut pl = Polyline::from_points(vec![graph.point(&cp)]);
            let cps = &mut graph.map_infill_end_point_to_boundary;
            if !cps[idx].prev_trimmed {
                let len = cps[idx].contour_not_taken_length_prev - line_half_width;
                cps[idx].trim_prev(len);
                let prev = cps[idx].prev_on_contour;
                cps[prev].trim_next(0.);
            }
            if cps[idx].contour_not_taken_length_prev > scaled_eps() {
                let end = cps[cps[idx].prev_on_contour].point_idx;
                let start = cps[idx].point_idx;
                let len = cps[idx].contour_not_taken_length_prev;
                take_cw_limited(
                    &mut pl,
                    &graph.boundary[cp.contour_idx],
                    &graph.boundary_params[cp.contour_idx],
                    start,
                    end,
                    len,
                );
                graph.map_infill_end_point_to_boundary[idx].trim_prev(0.);
                pl.clip_start(line_half_width);
                polylines_out.push(pl);
            }
        }
        if graph.map_infill_end_point_to_boundary[idx].contour_not_taken_length_next > scaled_eps()
            && (if cost_next.self_loop {
                cost_next.cost > cap_cost
            } else {
                cost_next.cost > cost_veryhigh
            })
        {
            let cp = graph.map_infill_end_point_to_boundary[idx];
            let mut pl = Polyline::from_points(vec![graph.point(&cp)]);
            let cps = &mut graph.map_infill_end_point_to_boundary;
            if !cps[idx].next_trimmed {
                let len = cps[idx].contour_not_taken_length_next - line_half_width;
                cps[idx].trim_next(len);
                let next = cps[idx].next_on_contour;
                cps[next].trim_prev(0.);
            }
            if cps[idx].contour_not_taken_length_next > scaled_eps() {
                let end = cps[cps[idx].next_on_contour].point_idx;
                let start = cps[idx].point_idx;
                let len = cps[idx].contour_not_taken_length_next;
                take_ccw_limited(
                    &mut pl,
                    &graph.boundary[cp.contour_idx],
                    &graph.boundary_params[cp.contour_idx],
                    start,
                    end,
                    len,
                );
                graph.map_infill_end_point_to_boundary[idx].trim_next(0.);
                pl.clip_start(line_half_width);
                polylines_out.push(pl);
            }
        }
    }

    polylines_out.reserve(infill_ordered.iter().filter(|pl| !pl.points.is_empty()).count());
    for pl in infill_ordered {
        if !pl.points.is_empty() {
            polylines_out.push(pl);
        }
    }
}

// ---------------------------------------------------------------------------
// multiline_fill
// ---------------------------------------------------------------------------

/// `Slic3r::multiline_fill(Polylines&, const FillParams&, float spacing)`.
pub fn multiline_fill(polylines: &mut Polylines, params: &FillParams<'_>, spacing: f32) {
    if params.multiline <= 1 {
        return;
    }
    let n_lines = params.multiline;
    let n_polylines = polylines.len();
    let mut all_polylines: Polylines = Vec::with_capacity(n_lines as usize * n_polylines);

    let center = (n_lines - 1) as f32 / 2.0;

    for line in 0..n_lines {
        let offset = scale_(((line as f32 - center) * spacing) as f64) as f32;

        for pl in polylines.iter() {
            let n = pl.points.len();
            if n < 2 {
                all_polylines.push(pl.clone());
                continue;
            }
            let mut new_points: Points = Points::with_capacity(n);
            for i in 0..n {
                let tangent = if i == 0 {
                    if pl.points[0] == pl.points[n - 1] {
                        (pl.points[1] - pl.points[n - 2]).cast::<f32>().normalized()
                    } else {
                        (pl.points[1] - pl.points[0]).cast::<f32>().normalized()
                    }
                } else if i == n - 1 {
                    if pl.points[0] == pl.points[n - 1] {
                        (pl.points[1] - pl.points[n - 2]).cast::<f32>().normalized()
                    } else {
                        (pl.points[n - 1] - pl.points[n - 2]).cast::<f32>().normalized()
                    }
                } else {
                    (pl.points[i + 1] - pl.points[i - 1]).cast::<f32>().normalized()
                };
                let normal = crate::point::Vec2f::new(-tangent.y, tangent.x);
                let d = normal * offset;
                let p = pl.points[i] + Point::new(d.x as CoordT, d.y as CoordT);
                new_points.push(p);
            }
            all_polylines.push(Polyline::from_points(new_points));
        }
    }
    *polylines = all_polylines;
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::libslic3r::scale_;

    #[test]
    fn adjust_solid_spacing_keeps_or_grows() {
        let width = scale_(10.0) as CoordT;
        let distance = scale_(0.45) as CoordT;
        let out = adjust_solid_spacing(width, distance);
        assert!(out >= distance);
        // 10 / 0.45 = 22.22 -> 22 intervals -> 0.4545 spacing.
        assert!((out as f64 - scale_(10.0 / 22.0)).abs() < 10.0);
    }

    #[test]
    fn adjust_solid_spacing_caps_at_20_percent() {
        // A width narrower than the distance would need an unbounded increase.
        let width = scale_(0.5) as CoordT;
        let distance = scale_(0.45) as CoordT;
        let out = adjust_solid_spacing(width, distance);
        assert!(out as f64 <= distance as f64 * 1.2 + 1.0);
    }

    #[test]
    fn closed_contour_distances_wrap() {
        assert_eq!(closed_contour_distance_ccw(1.0, 3.0, 10.0), 2.0);
        assert_eq!(closed_contour_distance_ccw(9.0, 1.0, 10.0), 2.0);
        assert_eq!(closed_contour_distance_cw(3.0, 1.0, 10.0), 2.0);
    }

    /// `Fill::extended_object_bounding_box()` mirrors the box across the
    /// x == y diagonal (so that it covers the box at any rotation) and then
    /// scales it by sqrt(2).
    ///
    /// Preserved quirk: `BoundingBoxBase::scale(factor)` is `min *= factor;
    /// max *= factor;` — it scales about the *origin*, not about the box's own
    /// centre. A box anchored at the origin therefore keeps `min == (0, 0)` and
    /// only grows at the top right, and a box in the negative quadrant grows
    /// away from the origin in both directions. Pinned here because "scaled by
    /// sqrt(2) so that it covers any possible rotation" reads like a centred
    /// scale and is not one.
    #[test]
    fn extended_object_bounding_box_covers_rotations() {
        let mut base = FillBase::new();
        base.bounding_box =
            BoundingBox::from_min_max(Point::new_scale(0.0, 0.0), Point::new_scale(20.0, 10.0));
        let ext = base.extended_object_bounding_box();
        // Mirroring makes it square: (0,0)-(20,20) in mm.
        // Scaling about the origin then leaves the min alone.
        assert_eq!(ext.min.x, base.bounding_box.min.x);
        assert_eq!(ext.min.y, base.bounding_box.min.y);
        let expect = (scale_(20.0) * std::f64::consts::SQRT_2) as CoordT;
        assert_eq!(ext.max.x, expect);
        assert_eq!(ext.max.y, expect);
        assert!(ext.max.y > base.bounding_box.max.y);

        // With the box away from the origin, both corners move outwards.
        let mut base = FillBase::new();
        base.bounding_box =
            BoundingBox::from_min_max(Point::new_scale(-20.0, -20.0), Point::new_scale(-10.0, -10.0));
        let ext = base.extended_object_bounding_box();
        assert!(ext.min.x < base.bounding_box.min.x);
        assert!(ext.max.y < base.bounding_box.max.y);
    }

    #[test]
    fn multiline_fill_triples_the_lines() {
        let mut pls = vec![Polyline::from_points(vec![
            Point::new_scale(0.0, 0.0),
            Point::new_scale(10.0, 0.0),
        ])];
        let params = FillParams {
            multiline: 3,
            ..Default::default()
        };
        multiline_fill(&mut pls, &params, 0.45);
        assert_eq!(pls.len(), 3);
        // The middle line is unshifted, the outer two are +-0.45 mm in y.
        assert_eq!(pls[1].points[0].y, 0);
        assert!(pls[0].points[0].y != 0);
        assert_eq!(pls[0].points[0].y, -pls[2].points[0].y);
    }

    #[test]
    fn multiline_fill_is_a_noop_for_one_line() {
        let mut pls = vec![Polyline::from_points(vec![
            Point::new_scale(0.0, 0.0),
            Point::new_scale(10.0, 0.0),
        ])];
        let params = FillParams::default();
        multiline_fill(&mut pls, &params, 0.45);
        assert_eq!(pls.len(), 1);
    }
}
