//! Port of libslic3r/Fill/FillLine.{hpp,cpp} (OrcaSlicer v2.3.2).

use crate::clipper_utils::{intersection_pl, offset, offset_ex};
use crate::expolygon::ExPolygon;
use crate::libslic3r::{scale_, scaled_epsilon, unscale, CoordF, CoordT};
use crate::line::Line;
use crate::multipoint::MultiPoint;
use crate::point::{align_point_to_grid_base, Point};
use crate::polygon;
use crate::polyline::{Polyline, Polylines};
use crate::shortest_path::chain_polylines;

use super::fill_base::{adjust_solid_spacing, Fill, FillBase, FillParams};

/// `Slic3r::FillLine`.
#[derive(Debug, Clone, Default)]
pub struct FillLine<'a> {
    pub base: FillBase<'a>,
    min_spacing: CoordT,
    line_spacing: CoordT,
    /// Distance threshold for allowing the horizontal infill lines to be
    /// connected into a continuous path.
    diagonal_distance: CoordT,
    /// Only for line infill.
    line_oscillation: CoordT,
}

impl FillLine<'_> {
    /// `FillLine::_line(i, x, y_min, y_max)`.
    fn line(&self, i: usize, x: CoordT, y_min: CoordT, y_max: CoordT) -> Line {
        let osc = if i & 1 != 0 { self.line_oscillation } else { 0 };
        Line::new(Point::new(x - osc, y_min), Point::new(x + osc, y_max))
    }

    /// `FillLine::_can_connect(dist_X, dist_Y)`.
    fn can_connect(&self, dist_x: CoordT, dist_y: CoordT) -> bool {
        let tolerance = (10.0 * scaled_epsilon()) as CoordT;
        dist_x >= (self.line_spacing - self.line_oscillation) - tolerance
            && dist_x <= (self.line_spacing + self.line_oscillation) + tolerance
            && dist_y <= self.diagonal_distance
    }
}

impl<'a> Fill<'a> for FillLine<'a> {
    fn base(&self) -> &FillBase<'a> {
        &self.base
    }
    fn base_mut(&mut self) -> &mut FillBase<'a> {
        &mut self.base
    }
    fn is_self_crossing(&self) -> bool {
        false
    }

    fn fill_surface_single(
        &mut self,
        params: &FillParams<'a>,
        _thickness_layers: u16,
        direction: (f32, Point),
        mut expolygon: ExPolygon,
        polylines_out: &mut Polylines,
    ) {
        // Rotate the polygons so that we can work with vertical lines here.
        expolygon.rotate(-direction.0 as f64);

        self.min_spacing = scale_(self.base.spacing) as CoordT;
        debug_assert!(params.density > 0.0001 && params.density <= 1.0);
        self.line_spacing = (self.min_spacing as CoordF / params.density as CoordF) as CoordT;
        self.diagonal_distance = self.line_spacing * 2;
        // only for Line infill
        self.line_oscillation = self.line_spacing - self.min_spacing;
        let mut bounding_box = polygon::get_extents(&expolygon.contour);

        // Define the flow spacing according to the requested density.
        if params.density > 0.9999 && !params.dont_adjust {
            self.line_spacing = adjust_solid_spacing(bounding_box.size().x, self.line_spacing);
            self.base.spacing = unscale(self.line_spacing);
        } else {
            // Extend the bounding box so that our pattern will be aligned with
            // other layers. Transform the reference point to the rotated
            // coordinate system.
            let mut base = direction.1;
            base.rotate(-direction.0 as f64);
            let aligned = align_point_to_grid_base(
                bounding_box.min,
                Point::new(self.line_spacing, self.line_spacing),
                base,
            );
            bounding_box.merge(aligned);
        }

        // Generate the basic pattern.
        let x_max = bounding_box.max.x + scaled_epsilon() as CoordT;
        let mut lines: Vec<Line> = Vec::new();
        let mut x = bounding_box.min.x;
        while x <= x_max {
            let l = self.line(lines.len(), x, bounding_box.min.y, bounding_box.max.y);
            lines.push(l);
            x += self.line_spacing;
        }

        // Clip the paths against a slightly larger expolygon so that the first
        // and last paths are kept even if the expolygon has vertical sides. The
        // minimum offset for preventing edge lines from being clipped is
        // SCALED_EPSILON; a larger offset is used to support expolygons with
        // slightly skewed sides.
        // FIXME (upstream, Vojtech): update the intersection function to work
        // directly with lines.
        let mut polylines_src = Polylines::with_capacity(lines.len());
        for l in &lines {
            polylines_src.push(Polyline::from_two_points(l.a, l.b));
        }
        let clip = offset(&crate::expolygon::to_polygons(&expolygon), scale_(0.02) as f32);
        let mut polylines = intersection_pl(&polylines_src, &clip);

        // FIXME (upstream, Vojtech): this is only performed for horizontal
        // lines, not for the vertical lines!
        const INFILL_OVERLAP_OVER_SPACING: f32 = 0.3;
        // How much to extend an infill path from the expolygon outside?
        let extra = (self.min_spacing as f32 * INFILL_OVERLAP_OVER_SPACING + 0.5).floor() as CoordT;
        for pl in polylines.iter_mut() {
            let n = pl.points.len();
            if n < 2 {
                continue;
            }
            let (first_idx, last_idx) = if pl.points[0].y > pl.points[n - 1].y {
                (n - 1, 0)
            } else {
                (0, n - 1)
            };
            pl.points[first_idx].y -= extra;
            pl.points[last_idx].y += extra;
        }

        let n_polylines_out_old = polylines_out.len();

        // connect lines
        if !polylines.is_empty() {
            // prevent calling leftmost_point() on empty collections

            // Offset the expolygon by max(min_spacing/2, extra).
            let mut expolygon_off = ExPolygon::default();
            {
                let expolygons_off = offset_ex(&expolygon, (self.min_spacing / 2) as f32);
                if !expolygons_off.is_empty() {
                    // When expanding a polygon, the number of islands can only
                    // shrink, therefore offset_ex generates exactly one expanded
                    // island for one input island.
                    debug_assert_eq!(expolygons_off.len(), 1);
                    expolygon_off = expolygons_off.into_iter().next().unwrap();
                }
            }
            let mut first = true;
            for polyline in chain_polylines(polylines, None) {
                if !first {
                    // Try to connect the lines.
                    let last_point = *polylines_out.last().unwrap().points.last().unwrap();
                    let first_point = polyline.points[0];
                    // Distance in X, Y.
                    let distance = last_point - first_point;
                    // TODO (upstream): we should also check that both points are
                    // on a fill boundary, to avoid connecting paths on the
                    // boundaries of internal regions.
                    if self.can_connect(distance.x.abs(), distance.y.abs())
                        && expolygon_off.contains_line(&Line::new(last_point, first_point))
                    {
                        // Append the polyline.
                        polylines_out
                            .last_mut()
                            .unwrap()
                            .points
                            .extend_from_slice(&polyline.points);
                        continue;
                    }
                }
                // The lines cannot be connected.
                polylines_out.push(polyline);
                first = false;
            }
        }

        // Paths must be rotated back. No need to translate, the absolute
        // position is irrelevant.
        for it in polylines_out[n_polylines_out_old..].iter_mut() {
            it.rotate(direction.0 as f64);
        }
    }
}
