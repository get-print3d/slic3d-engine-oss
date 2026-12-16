//! Port of libslic3r/Fill/FillConcentric.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! Two generators live in one class upstream: the classic one, which offsets the
//! island inwards over and over and emits the loops, and the Arachne one, which
//! runs `Arachne::WallToolPaths` over the island and emits variable-width thick
//! polylines. `params.use_arachne` picks between them.

use crate::arachne::extrusion_line::to_thick_polyline;
use crate::arachne::wall_tool_paths::{WallToolPaths, WallToolPathsParams};
use crate::clipper_utils::{
    offset, offset2_ex, union_pt_chained_outside_in, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT,
};
use crate::expolygon::{self, ExPolygon};
use crate::libslic3r::{scale_, unscale, CoordT};
use crate::point::{Point, Points};
use crate::polygon::{self, Polygons};
use crate::polyline::{to_thick_polylines, Polylines, ThickPolyline, ThickPolylines};
use crate::shortest_path::chain_points;

use super::fill_base::{adjust_solid_spacing, Fill, FillBase, FillParams};

/// `Slic3r::FillConcentric`.
#[derive(Debug, Clone, Default)]
pub struct FillConcentric<'a> {
    pub base: FillBase<'a>,
}

impl<'a> FillConcentric<'a> {
    /// `FillConcentric::_fill_surface_single(..., Polylines&)`: the classic
    /// offset-inwards generator.
    fn fill_surface_single_classic(
        &mut self,
        params: &FillParams<'a>,
        expolygon: ExPolygon,
        polylines_out: &mut Polylines,
    ) {
        // no rotation is supported for this infill pattern
        let bounding_box = polygon::get_extents(&expolygon.contour);

        let min_spacing = scale_(self.base.spacing) as CoordT;
        let mut distance = (min_spacing as f64 / params.density as f64) as CoordT;

        if params.density > 0.9999 && !params.dont_adjust {
            distance = adjust_solid_spacing(bounding_box.size().x, distance);
            self.base.spacing = unscale(distance);
        }

        let mut loops: Polygons = expolygon::to_polygons(&expolygon);
        let mut last: Vec<ExPolygon> = vec![expolygon];
        while !last.is_empty() {
            last = offset2_ex(
                &last,
                -((distance + min_spacing / 2) as f32),
                (min_spacing / 2) as f32,
                DEFAULT_JOIN_TYPE,
                DEFAULT_MITER_LIMIT,
            );
            loops.extend(expolygon::to_polygons_expolygons(&last));
        }

        // Generate the paths from the outermost to the innermost, to avoid
        // adhesion problems with the first central tiny loops.
        let loops = union_pt_chained_outside_in(&loops);

        // split paths using a nearest neighbor search
        let i_path_first = polylines_out.len();
        let mut last_pos = Point::new(0, 0);
        for lp in &loops {
            let idx = last_pos.nearest_point_index(&lp.points).unwrap_or(0);
            polylines_out.push(lp.split_at_index(idx));
            last_pos = *polylines_out.last().unwrap().points.last().unwrap();
        }

        // Clip the paths to prevent the extruder from getting exactly on the
        // first point of the loop. Keep valid paths only.
        clip_and_compact_polylines(polylines_out, i_path_first, self.base.loop_clipping);
        // TODO (upstream): return ExtrusionLoop objects to get better chained
        // paths, otherwise the outermost loop starts at the closest point to
        // (0, 0). We want the loops to be split inside the G-code generator to
        // get optimum path planning.
    }
}

/// The shared tail of both concentric generators: `clip_end(loop_clipping)` on
/// everything appended since `first`, then compact away what stopped being
/// valid.
fn clip_and_compact_polylines(out: &mut Polylines, first: usize, loop_clipping: CoordT) {
    let mut j = first;
    for i in first..out.len() {
        let mut pl = std::mem::take(&mut out[i]);
        pl.clip_end(loop_clipping as f64);
        let valid = pl.points.len() >= 2;
        if valid {
            out[j] = pl;
            j += 1;
        }
    }
    out.truncate(j);
}

/// `ThickPolyline::clip_end(distance)`.
///
/// Preserved quirk: `ThickPolyline` inherits `clip_end` from `Polyline`
/// unchanged, so upstream clips the *points* and leaves the parallel `width`
/// vector at its old length — after a clip, `width.size()` is no longer
/// `2 * (points.size() - 1)`. `variable_width()` then reads only
/// `width[2*i]`/`width[2*i+1]` for the
/// surviving segments, so the stale tail is simply never looked at. Trimming
/// `width` here would be "more correct" and would change nothing; not trimming
/// it keeps the structure bit-identical to upstream's, which matters if anything
/// downstream ever inspects the vector.
pub(crate) fn thick_polyline_clip_end(pl: &mut ThickPolyline, mut distance: f64) {
    while distance > 0.0 {
        let last_point = pl.points.last().copied().unwrap_or_default().to_vec2d();
        pl.points.pop();
        if pl.points.is_empty() {
            return;
        }
        let v = pl.points.last().unwrap().to_vec2d() - last_point;
        let lsqr = v.squared_norm();
        if lsqr > distance * distance {
            // `.cast<coord_t>()` truncates.
            let p = last_point + v * (distance / lsqr.sqrt());
            pl.points.push(Point::new(p.x as CoordT, p.y as CoordT));
            break;
        }
        distance -= lsqr.sqrt();
    }
}

/// The `ThickPolylines` variant of the same tail.
pub(crate) fn clip_and_compact_thick(out: &mut ThickPolylines, first: usize, loop_clipping: CoordT) {
    let mut j = first;
    for i in first..out.len() {
        let mut pl = std::mem::take(&mut out[i]);
        thick_polyline_clip_end(&mut pl, loop_clipping as f64);
        // `Polyline::is_valid()`.
        let valid = pl.points.len() >= 2;
        if valid {
            out[j] = pl;
            j += 1;
        }
    }
    out.truncate(j);
}

impl<'a> Fill<'a> for FillConcentric<'a> {
    fn base(&self) -> &FillBase<'a> {
        &self.base
    }
    fn base_mut(&mut self) -> &mut FillBase<'a> {
        &mut self.base
    }
    fn is_self_crossing(&self) -> bool {
        false
    }
    /// Only concentric fills are not sorted.
    fn no_sort(&self) -> bool {
        true
    }

    fn fill_surface_single(
        &mut self,
        params: &FillParams<'a>,
        _thickness_layers: u16,
        _direction: (f32, Point),
        expolygon: ExPolygon,
        polylines_out: &mut Polylines,
    ) {
        self.fill_surface_single_classic(params, expolygon, polylines_out);
    }

    fn fill_surface_single_thick(
        &mut self,
        params: &FillParams<'a>,
        thickness_layers: u16,
        direction: (f32, Point),
        expolygon: ExPolygon,
        thick_polylines_out: &mut ThickPolylines,
    ) {
        debug_assert!(params.use_arachne);
        let min_spacing = scale_(self.base.spacing) as CoordT;

        // Upstream asserts `print_config != nullptr && print_object_config !=
        // nullptr` and would dereference a null pointer in a release build if
        // that ever failed. Here the two are `Option`s, so their absence selects
        // the classic branch below rather than a crash; `Fill.cpp` always sets
        // both, so the difference is unreachable from the driver.
        let configs = self.base.print_config.zip(self.base.print_object_config);
        if let (true, Some((print_config, _))) = (params.density > 0.9999 && !params.dont_adjust, configs) {
            // no rotation is supported for this infill pattern
            let bbox_size = polygon::get_extents(&expolygon.contour).size();
            let loops_count = std::cmp::max(bbox_size.x, bbox_size.y) / min_spacing + 1;
            let polygons = offset(&expolygon::to_polygons(&expolygon), min_spacing as f32 / 2.0);

            let min_nozzle_diameter = print_config
                .nozzle_diameter()
                .iter()
                .copied()
                .fold(f64::INFINITY, f64::min);
            let input_params = WallToolPathsParams {
                min_bead_width: (0.85 * min_nozzle_diameter) as f32,
                min_feature_size: (0.25 * min_nozzle_diameter) as f32,
                wall_transition_length: min_nozzle_diameter as f32,
                wall_transition_angle: 10.0,
                wall_transition_filter_deviation: (0.25 * min_nozzle_diameter) as f32,
                wall_distribution_count: 1,
                ..WallToolPathsParams::default()
            };

            let mut wall_tool_paths = WallToolPaths::new(
                polygons,
                min_spacing,
                min_spacing,
                loops_count.max(0) as usize,
                0,
                params.layer_height,
                input_params,
            );

            let all_extrusions: Vec<_> = match wall_tool_paths.get_tool_paths() {
                Ok(loops) => loops
                    .iter()
                    .filter(|l| !l.is_empty())
                    .flat_map(|l| l.iter())
                    .cloned()
                    .collect(),
                Err(_) => Vec::new(),
            };

            // Split paths using a nearest neighbor search.
            let first_poly_idx = thick_polylines_out.len();
            let mut last_pos = Point::new(0, 0);
            for extrusion in &all_extrusions {
                if extrusion.junctions.is_empty() {
                    continue;
                }
                let mut thick_polyline = to_thick_polyline(&extrusion.junctions);
                if extrusion.is_closed {
                    let idx = last_pos.nearest_point_index(&thick_polyline.points).unwrap_or(0);
                    thick_polyline.start_at_index(idx);
                }
                thick_polylines_out.push(thick_polyline);
                last_pos = *thick_polylines_out.last().unwrap().points.last().unwrap();
            }

            // Clip the paths to prevent the extruder from getting exactly on the
            // first point of the loop. Keep valid paths only.
            clip_and_compact_thick(thick_polylines_out, first_poly_idx, self.base.loop_clipping);

            reorder_thick_polylines_by_shortest_traverse(thick_polylines_out);
        } else {
            let mut polylines = Polylines::new();
            self.fill_surface_single(params, thickness_layers, direction, expolygon, &mut polylines);
            thick_polylines_out.extend(to_thick_polylines(polylines, min_spacing as f64));
        }
    }
}

/// `reorder_by_shortest_traverse(ThickPolylines&)`.
///
/// `shortest_path.rs` only exposes the `Polylines` and `Polygons` instantiations
/// of the upstream template; this is the same body for `ThickPolyline`, which
/// upstream gets for free from the template.
pub(crate) fn reorder_thick_polylines_by_shortest_traverse(out: &mut ThickPolylines) {
    if out.is_empty() {
        return;
    }
    let start_point: Points = out.iter().map(|c| c.points[0]).collect();
    let order = chain_points(&start_point, None);
    let mut tmp: Vec<Option<_>> = out.drain(..).map(Some).collect();
    for i in order {
        if let Some(pl) = tmp[i].take() {
            out.push(pl);
        }
    }
    for slot in tmp.iter_mut() {
        if let Some(pl) = slot.take() {
            out.push(pl);
        }
    }
}
