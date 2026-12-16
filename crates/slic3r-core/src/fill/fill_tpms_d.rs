//! Port of libslic3r/Fill/FillTpmsD.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! The Schwarz D triply-periodic minimal surface, sliced at a fixed Z:
//!
//! ```text
//! sin(x)sin(y)sin(z) - cos(x)cos(y)cos(z) = 0
//! (sin(z) - cos(z))cos(x-y) - (sin(z) + cos(z))cos(x+y) = 0
//! ```
//!
//! which, in `u = x-y`, `v = x+y`, is `a*cos(u) - b*cos(v) = 0`, a curve that can
//! be solved for whichever of `u`/`v` has the larger coefficient.

use crate::clipper_utils::intersection_pl;
use crate::expolygon::ExPolygon;
use crate::libslic3r::{scale_, unscale_, CoordT, EPSILON};
use crate::multipoint::MultiPoint;
use crate::point::{align_point_to_grid, Point};
use crate::polygon;
use crate::polyline::{Polyline, Polylines};
use crate::shortest_path::chain_polylines;

use super::fill_base::{connect_infill_expolygon, multiline_fill, Fill, FillBase, FillParams};

/// Correction applied to the regular infill angle to maximise printing speed in
/// the default configuration (degrees). `FillTpmsD::CorrectionAngle`.
pub const CORRECTION_ANGLE: f32 = -45.0;
/// Density adjustment to have a good % of weight. `FillTpmsD::DensityAdjust`.
pub const DENSITY_ADJUST: f64 = 2.1;
/// Upper resolution tolerance (mm^-2). `FillTpmsD::PatternTolerance`.
pub const PATTERN_TOLERANCE: f64 = 0.1;

fn scaled_floor(x: f64, scale: f64) -> f64 {
    (x / scale).floor() * scale
}

/// `make_waves(gridZ, density_adjusted, line_spacing, width, height)`.
fn make_waves(grid_z: f64, density_adjusted: f64, line_spacing: f64, width: f64, height: f64) -> Polylines {
    use std::f64::consts::PI;
    let scale_factor = scale_(line_spacing) / density_adjusted;

    // Tolerance in scaled units. Clamp the maximum tolerance as there's no
    // processing-speed benefit beyond a certain point.
    let tolerance = (line_spacing / 2.0).min(PATTERN_TOLERANCE) / unscale_(scale_factor);

    let z = grid_z / scale_factor;
    let mut result = Polylines::new();

    let mut a = z.sin() - z.cos();
    let mut b = z.sin() + z.cos();
    let mut min_u = 0.0 - height;
    let mut max_u = width;
    let mut min_v = 0.0;
    let mut max_v = width + height;
    // If |b| > |a| then `u = acos(b/a * cos(v))` is a continuous line; otherwise
    // we swap u and v.
    let swap_uv = a.abs() > b.abs();
    if swap_uv {
        std::mem::swap(&mut a, &mut b);
        std::mem::swap(&mut min_u, &mut min_v);
        std::mem::swap(&mut max_u, &mut max_v);
    }

    let mut wave: Vec<(f64, f64)> = Vec::new();
    {
        // fill one wave
        let v = |u: f64| (a / b * u.cos()).acos();
        const INITIAL_SEGMENTS: i32 = 16;
        for c in 0..=INITIAL_SEGMENTS {
            let u = min_u + 2.0 * PI * c as f64 / INITIAL_SEGMENTS as f64;
            wave.push((u, v(u)));
        }
        {
            // refine
            let mut current = 0usize;
            while current + 1 < wave.len() {
                let u1 = wave[current].0;
                let u2 = wave[current + 1].0;
                let middle_u = (u1 + u2) / 2.0;
                let v1 = wave[current].1;
                let v2 = wave[current + 1].1;
                let middle_v = v(middle_u);
                if (middle_v - (v1 + v2) / 2.0).abs() > tolerance {
                    wave.insert(current + 1, (middle_u, middle_v));
                } else {
                    current += 1;
                }
            }
        }
        // We start from 1 because the 0-th one is already duplicated as the last
        // one in a period.
        let mut c = 1usize;
        while c < wave.len() && wave.last().unwrap().0 < max_u {
            wave.push((wave[c].0 + 2.0 * PI, wave[c].1));
            c += 1;
        }
    }

    let mut v_shift = scaled_floor(min_v, 2.0 * PI);
    while v_shift < max_v + 2.0 * PI {
        for forward_root in [false, true] {
            let mut pl = Polyline::new();
            for &(u, vv) in &wave {
                let v = (if forward_root { vv } else { -vv }) + v_shift;
                let x = (u + v) / 2.0;
                let y = (v - u) / 2.0 * if swap_uv { -1.0 } else { 1.0 };
                pl.points.push(Point::new(
                    (x * scale_factor) as CoordT,
                    (y * scale_factor) as CoordT,
                ));
            }
            result.push(pl);
        }
        v_shift += 2.0 * PI;
    }
    result
}

/// `Slic3r::FillTpmsD`.
#[derive(Debug, Clone, Default)]
pub struct FillTpmsD<'a> {
    pub base: FillBase<'a>,
}

impl<'a> Fill<'a> for FillTpmsD<'a> {
    fn base(&self) -> &FillBase<'a> {
        &self.base
    }
    fn base_mut(&mut self) -> &mut FillBase<'a> {
        &mut self.base
    }
    fn use_bridge_flow(&self) -> bool {
        false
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
        let infill_angle =
            self.base.angle + (CORRECTION_ANGLE as f64 * 2.0 * std::f64::consts::PI / 360.0) as f32;
        if (infill_angle as f64).abs() >= EPSILON {
            expolygon.rotate(-infill_angle as f64);
        }

        let mut bb = polygon::get_extents(&expolygon.contour);
        // Density adjusted to have a good % of weight.
        let density_adjusted = 0.0f64.max(params.density as f64 * DENSITY_ADJUST / params.multiline as f64);
        // Distance between the waves in scaled coordinates.
        let distance = (scale_(spacing) / density_adjusted) as CoordT;

        // align bounding box to a multiple of our grid module
        let module = (2.0 * std::f64::consts::PI * distance as f64) as CoordT;
        let aligned = align_point_to_grid(bb.min, Point::new(module, module));
        bb.merge(aligned);

        // generate pattern
        let size = bb.size();
        let mut polylines = make_waves(
            scale_(self.base.z),
            density_adjusted,
            spacing,
            (size.x as f64 / distance as f64).ceil() + 1.0,
            (size.y as f64 / distance as f64).ceil() + 1.0,
        );

        // shift the polyline to the grid origin
        for pl in polylines.iter_mut() {
            pl.translate(bb.min);
        }

        // Apply multiline offset if needed.
        multiline_fill(&mut polylines, params, spacing as f32);

        let mut polylines = intersection_pl(&polylines, &expolygon);

        if !polylines.is_empty() {
            // Remove very small bits, but be careful not to remove infill lines
            // connecting thin walls.
            let minlength = scale_(0.8 * spacing);
            polylines.retain(|pl| pl.length() >= minlength);
        }

        if !polylines.is_empty() {
            let polylines_out_first_idx = polylines_out.len();
            // Note: unlike the gyroid, TpmsD calls `connect_infill` directly
            // rather than `chain_or_connect_infill`, so it never chains without
            // connecting when `dont_connect()` is false.
            if params.dont_connect() {
                polylines_out.extend(chain_polylines(polylines, None));
            } else {
                connect_infill_expolygon(polylines, &expolygon, polylines_out, spacing, params);
            }

            // new paths must be rotated back
            if (infill_angle as f64).abs() >= EPSILON {
                for it in polylines_out[polylines_out_first_idx..].iter_mut() {
                    it.rotate(infill_angle as f64);
                }
            }
        }
    }
}
