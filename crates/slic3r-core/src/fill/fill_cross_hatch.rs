//! Port of libslic3r/Fill/FillCrossHatch.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! CrossHatch infill: enhances 3D printing speed and reduces noise. As its name
//! hints, it alternates line direction by 90 degrees every few layers to improve
//! adhesion, and introduces transform layers between direction shifts for better
//! line cohesion, which fixes the weakness of line infill. The transform
//! technique is inspired by David Eccles' improved 3D honeycomb, with a more
//! flexible implementation. By Bambu Lab.
//!
//! ```text
//!    o---o
//!   /     \
//!  /       \
//!           \       /
//!            \     /
//!             o---o
//!   p1   p2  p3   p4
//! ```

use crate::clipper_utils::intersection_pl;
use crate::expolygon::{self, ExPolygon};
use crate::libslic3r::{scale_, CoordF, CoordT, EPSILON};
use crate::multipoint::MultiPoint;
use crate::point::{align_point_to_grid, Point, Vec2d};
use crate::polygon;
use crate::polyline::{Polyline, Polylines};

use super::fill_base::{chain_or_connect_infill, multiline_fill, Fill, FillBase, FillParams};

/// `generate_one_cycle(progress, period)`.
fn generate_one_cycle(progress: f64, period: CoordF) -> Vec<Vec2d> {
    let offset = progress * (1.0 / 8.0) * period;
    vec![
        Vec2d::new(0.25 * period - offset, offset),
        Vec2d::new(0.25 * period + offset, offset),
        Vec2d::new(0.75 * period - offset, -offset),
        Vec2d::new(0.75 * period + offset, -offset),
    ]
}

/// `generate_transform_pattern(progress, direction, grid_size, width, height)`.
fn generate_transform_pattern(
    progress: f64,
    direction: i32,
    ingrid_size: CoordF,
    inwidth: CoordF,
    inheight: CoordF,
) -> Polylines {
    let mut width = inwidth;
    let mut height = inheight;
    // we deal with odd and even separately
    let grid_size = ingrid_size * 2.0;
    let mut out_polylines = Polylines::new();

    // generate template patterns
    let one_cycle_points = generate_one_cycle(progress, grid_size);
    let mut one_cycle = Polyline::new();
    one_cycle.points.reserve(one_cycle_points.len());
    for p in &one_cycle_points {
        // `Point(const Vec2d&)` rounds (Point.hpp:188).
        one_cycle
            .points
            .push(Point::new(p.x.round() as CoordT, p.y.round() as CoordT));
    }

    // swap if vertical
    if direction < 0 {
        width = height;
        height = inwidth;
    }

    // replicate polylines
    let mut odd_poly = Polyline::new();
    let num_of_cycle = (width / grid_size) as i64 + 2;
    odd_poly
        .points
        .reserve(num_of_cycle as usize * one_cycle.points.len());

    // replicate to the odd line
    for i in 0..num_of_cycle {
        let mut odd_points = one_cycle.clone();
        // `Point(double, double)` rounds (Point.hpp:186).
        odd_points.translate(Point::new((i as CoordF * grid_size).round() as CoordT, 0));
        odd_poly.points.extend_from_slice(&odd_points.points);
    }

    // fill the height
    let num_of_lines = (height / grid_size) as i64 + 2;
    let mut odd_polylines = Polylines::with_capacity(num_of_lines as usize);
    for i in 0..num_of_lines {
        let mut poly = odd_poly.clone();
        poly.translate(Point::new(0, (grid_size * i as CoordF).round() as CoordT));
        odd_polylines.push(poly);
    }
    // save to output
    out_polylines.extend(odd_polylines.iter().cloned());

    // replicate to even lines
    let mut even_polylines = Polylines::with_capacity(odd_polylines.len());
    for i in 0..odd_polylines.len() {
        let mut even = odd_poly.clone();
        even.translate(Point::new(
            (-0.5 * grid_size).round() as CoordT,
            ((i as CoordF + 0.5) * grid_size).round() as CoordT,
        ));
        even_polylines.push(even);
    }
    out_polylines.extend(even_polylines);

    // change to vertical if needed
    if direction < 0 {
        // swap xy
        for poly in out_polylines.iter_mut() {
            for p in poly.points.iter_mut() {
                std::mem::swap(&mut p.x, &mut p.y);
            }
        }
    }

    out_polylines
}

/// `generate_repeat_pattern(direction, grid_size, width, height)`.
fn generate_repeat_pattern(
    direction: i32,
    grid_size: CoordF,
    inwidth: CoordF,
    inheight: CoordF,
) -> Polylines {
    let mut width = inwidth;
    let mut height = inheight;

    // swap if vertical
    if direction < 0 {
        width = height;
        height = inwidth;
    }

    let num_of_lines = (height / grid_size) as i64 + 1;
    let mut out_polylines = Polylines::with_capacity(num_of_lines as usize);
    for i in 0..num_of_lines {
        let mut poly = Polyline::new();
        poly.points.reserve(2);
        poly.points
            .push(Point::new(0, (grid_size * i as CoordF).round() as CoordT));
        poly.points.push(Point::new(
            width.round() as CoordT,
            (grid_size * i as CoordF).round() as CoordT,
        ));
        out_polylines.push(poly);
    }

    // change to vertical if needed
    if direction < 0 {
        for poly in out_polylines.iter_mut() {
            for p in poly.points.iter_mut() {
                std::mem::swap(&mut p.x, &mut p.y);
            }
        }
    }

    out_polylines
}

/// Makes the real patterns that overlap the bounding box. `repeat_ratio` defines
/// the ratio between the height of the repeat pattern and the grid.
fn generate_infill_layers(
    mut z_height: CoordF,
    repeat_ratio: f64,
    grid_size: CoordF,
    width: CoordF,
    height: CoordF,
) -> Polylines {
    // upper
    let trans_layer_size = grid_size * 0.4;
    // lower
    let repeat_layer_size = grid_size * repeat_ratio;
    // Offset to improve the first few layers' strength and reduce the risk of
    // warping.
    z_height += repeat_layer_size / 2.0 + trans_layer_size;
    let period = trans_layer_size + repeat_layer_size;
    let remains = z_height - (z_height / period).floor() * period;
    // put repeat layer first
    let trans_z = remains - repeat_layer_size;

    // add epsilon
    let phase = (z_height % (period * 2.0) - (period - 1.0)) as i32;
    let direction = if phase <= 0 { -1 } else { 1 };

    if trans_z < 0.0 {
        // this is a repeat layer
        generate_repeat_pattern(direction, grid_size, width, height)
    } else {
        // this is a transform layer
        let progress = (trans_z % trans_layer_size) / trans_layer_size;
        // Split the progress into forward and backward, with an opposite
        // direction.
        if progress < 0.5 {
            // increase overlapping
            generate_transform_pattern((progress + 0.1) * 2.0, direction, grid_size, width, height)
        } else {
            generate_transform_pattern((1.1 - progress) * 2.0, -direction, grid_size, width, height)
        }
    }
}

/// `Slic3r::FillCrossHatch`.
#[derive(Debug, Clone, Default)]
pub struct FillCrossHatch<'a> {
    pub base: FillBase<'a>,
}

impl<'a> Fill<'a> for FillCrossHatch<'a> {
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
        _direction: (f32, Point),
        mut expolygon: ExPolygon,
        polylines_out: &mut Polylines,
    ) {
        let spacing = self.base.spacing;
        // rotate angle
        let infill_angle = self.base.angle;
        if (infill_angle as f64).abs() >= EPSILON {
            expolygon.rotate(-infill_angle as f64);
        }

        // get the rotated bounding box
        let mut bb = polygon::get_extents(&expolygon.contour);

        // linespace modifier
        // `double density_adjusted = params.density / params.multiline;`: float
        // divided by int is a float division, widened afterwards.
        let density_adjusted = (params.density / params.multiline as f32) as f64;
        let mut line_spacing = (scale_(spacing) / density_adjusted) as CoordT;

        // reduce density
        if params.density < 0.999 {
            line_spacing = (line_spacing as f64 * 1.08) as CoordT;
        }

        let aligned = align_point_to_grid(bb.min, Point::new(line_spacing * 4, line_spacing * 4));
        bb.merge(aligned);

        // Orca: optimize the cross-hatch infill pattern to improve strength when
        // a low infill density is used.
        let mut repeat_ratio = 1.0;
        if params.density < 0.3 {
            repeat_ratio = (1.0 - (-5.0 * params.density as f64).exp()).clamp(0.2, 1.0);
        }

        let size = bb.size();
        let mut polylines = generate_infill_layers(
            scale_(self.base.z),
            repeat_ratio,
            line_spacing as CoordF,
            size.x as CoordF,
            size.y as CoordF,
        );

        // shift the pattern to the actual space
        for pl in polylines.iter_mut() {
            pl.translate(bb.min);
        }

        // Apply multiline offset if needed.
        multiline_fill(&mut polylines, params, spacing as f32);

        let mut polylines = intersection_pl(&polylines, &expolygon::to_polygons(&expolygon));

        if !polylines.is_empty() {
            // Remove very small bits, but be careful not to remove infill lines
            // connecting thin walls! The infill perimeter lines should be
            // separated by around a single infill line width.
            let minlength = scale_(0.8 * spacing);
            polylines.retain(|pl| pl.length() >= minlength);
        }

        if !polylines.is_empty() {
            // only rotate what belongs to us
            let infill_start_idx = polylines_out.len();
            chain_or_connect_infill(polylines, &expolygon, polylines_out, spacing, params);
            // rotate back
            if (infill_angle as f64).abs() >= EPSILON {
                for it in polylines_out[infill_start_idx..].iter_mut() {
                    it.rotate(infill_angle as f64);
                }
            }
        }
    }
}

#[cfg(test)]
mod rounding_tests {
    use super::*;

    /// `Point(const Vec2d&)` and `Point(double, double)` round to nearest
    /// (Point.hpp:186-188); truncating instead moved every transition-layer
    /// vertex of `M1-P18` by one unit where the fraction is at least a half and left 23 (layer, feature) groups
    /// differing from OrcaSlicer 2.3.2 after the tie order was fixed.
    #[test]
    fn transform_pattern_vertices_round_to_nearest() {
        // progress 0.35, period 2 * 1001: offset = 0.35 / 8 * 2002 = 87.5875,
        // so the first vertex is (500.5 - 87.5875, 87.5875) =
        // (412.9125, 87.5875) -> (413, 88); truncation gives (412, 87).
        let pls = generate_transform_pattern(0.35, 1, 1001.0, 3000.0, 3000.0);
        let first = &pls[0].points;
        assert_eq!(first[0], Point::new(413, 88));
        // (1501.5 + 87.5875, -87.5875) -> (1589, -88); truncation (1589, -87).
        assert_eq!(first[3], Point::new(1589, -88));
        // Even rows are shifted by (-0.5 * 2002, 0.5 * 2002) = (-1001, 1001).
        let even = &pls[pls.len() / 2].points;
        assert_eq!(even[0], Point::new(413 - 1001, 88 + 1001));
    }
}
