//! Port of libslic3r/Fill/FillConcentricInternal.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! BBS: concentric infill for internal *solid* infill only. Unlike
//! [`super::fill_concentric`] this one overrides `fill_surface_extrusion`
//! wholesale: it ignores the surface it is handed and fills every island in
//! `Fill::no_overlap_expolygons` instead, always through Arachne.

use crate::arachne::extrusion_line::to_thick_polyline;
use crate::arachne::wall_tool_paths::{WallToolPaths, WallToolPathsParams};
use crate::expolygon;
use crate::extrusion_entity::{ExtrusionEntities, ExtrusionEntity};
use crate::extrusion_entity_collection::ExtrusionEntityCollection;
use crate::point::Point;
use crate::polygon;
use crate::polyline::ThickPolylines;
use crate::surface::Surface;

use super::fill_base::{Fill, FillBase, FillParams};
use super::fill_concentric::{clip_and_compact_thick, reorder_thick_polylines_by_shortest_traverse};
use super::variable_width::variable_width;

/// `Slic3r::FillConcentricInternal`.
#[derive(Debug, Clone, Default)]
pub struct FillConcentricInternal<'a> {
    pub base: FillBase<'a>,
}

impl<'a> Fill<'a> for FillConcentricInternal<'a> {
    fn base(&self) -> &FillBase<'a> {
        &self.base
    }
    fn base_mut(&mut self) -> &mut FillBase<'a> {
        &mut self.base
    }
    fn is_self_crossing(&self) -> bool {
        false
    }
    fn no_sort(&self) -> bool {
        true
    }

    /// `FillConcentricInternal::fill_surface_extrusion`.
    ///
    /// Preserved quirk: `reorder_by_shortest_traverse(thick_polylines_out)` is
    /// called *inside* the per-island loop and over the whole accumulated
    /// vector, not over the island's own slice, so islands after the first are
    /// re-ordered together with everything emitted before them. That is the
    /// upstream traversal order and it is what the G-code shows.
    fn fill_surface_extrusion(
        &mut self,
        _surface: &Surface,
        params: &FillParams<'a>,
        out: &mut ExtrusionEntities,
    ) {
        debug_assert!(self.base.print_config.is_some() && self.base.print_object_config.is_some());
        let (Some(print_config), Some(_)) = (self.base.print_config, self.base.print_object_config) else {
            return;
        };

        let mut thick_polylines_out = ThickPolylines::new();

        for i in 0..self.base.no_overlap_expolygons.len() {
            let expolygon = self.base.no_overlap_expolygons[i].clone();

            // no rotation is supported for this infill pattern
            let bbox_size = polygon::get_extents(&expolygon.contour).size();
            let min_spacing = params.flow.scaled_spacing();
            if min_spacing <= 0 {
                continue;
            }

            let loops_count = std::cmp::max(bbox_size.x, bbox_size.y) / min_spacing + 1;
            let polygons = expolygon::to_polygons(&expolygon);

            let min_nozzle_diameter = print_config
                .nozzle_diameter()
                .iter()
                .copied()
                .fold(f64::INFINITY, f64::min);
            let input_params = WallToolPathsParams {
                min_bead_width: (0.85 * min_nozzle_diameter) as f32,
                min_feature_size: (0.25 * min_nozzle_diameter) as f32,
                // Note: a bare 0.4 here, not `0.4 * min_nozzle_diameter` as in
                // FillConcentric. Upstream's value, kept as written.
                wall_transition_length: 0.4,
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
            let last_pos = Point::new(0, 0);
            for extrusion in &all_extrusions {
                if extrusion.junctions.is_empty() {
                    continue;
                }
                let mut thick_polyline = to_thick_polyline(&extrusion.junctions);
                if extrusion.is_closed
                    && thick_polyline.points.first() == thick_polyline.points.last()
                    && thick_polyline.width.first() == thick_polyline.width.last()
                {
                    thick_polyline.points.pop();
                    debug_assert_eq!(thick_polyline.points.len() * 2, thick_polyline.width.len());
                    let nearest_idx = last_pos.nearest_point_index(&thick_polyline.points).unwrap_or(0);
                    thick_polyline.points.rotate_left(nearest_idx);
                    thick_polyline.width.rotate_left(2 * nearest_idx);
                    let front = thick_polyline.points[0];
                    thick_polyline.points.push(front);
                }
                thick_polylines_out.push(thick_polyline);
            }

            // Clip the paths to prevent the extruder from getting exactly on the
            // first point of the loop. Keep valid paths only.
            clip_and_compact_thick(&mut thick_polylines_out, first_poly_idx, self.base.loop_clipping);

            reorder_thick_polylines_by_shortest_traverse(&mut thick_polylines_out);
        }

        let mut coll_nosort = ExtrusionEntityCollection::new();
        // can be sorted inside the pass
        coll_nosort.no_sort = self.no_sort();

        if !thick_polylines_out.is_empty() {
            if let Ok(new_flow) = params.flow.with_spacing(self.base.spacing as f32) {
                let mut gap_fill = ExtrusionEntities::new();
                variable_width(
                    &thick_polylines_out,
                    params.extrusion_role,
                    &new_flow,
                    &mut gap_fill,
                );
                coll_nosort.entities.extend(gap_fill);
            }
        }

        if !coll_nosort.entities.is_empty() {
            out.push(ExtrusionEntity::Collection(coll_nosort));
        }
    }
}
