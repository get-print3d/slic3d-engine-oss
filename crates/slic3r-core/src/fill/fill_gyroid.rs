//! Port of libslic3r/Fill/FillGyroid.{hpp,cpp} (OrcaSlicer v2.3.2).

use crate::clipper_utils::intersection_pl;
use crate::expolygon::ExPolygon;
use crate::libslic3r::{scale_, unscale_, CoordT, EPSILON};
use crate::multipoint::MultiPoint;
use crate::point::{align_point_to_grid, cross2, Point, Vec2d};
use crate::polygon;
use crate::polyline::{Polyline, Polylines};

use super::fill_base::{chain_or_connect_infill, multiline_fill, Fill, FillBase, FillParams};

/// Correction applied to the regular infill angle to maximise printing speed in
/// the default configuration (degrees). `FillGyroid::CorrectionAngle`.
pub const CORRECTION_ANGLE: f32 = -45.0;
/// Density adjustment to have a good % of weight. `FillGyroid::DensityAdjust`.
pub const DENSITY_ADJUST: f64 = 2.44;
/// Gyroid upper resolution tolerance (mm^-2). `FillGyroid::PatternTolerance`.
pub const PATTERN_TOLERANCE: f64 = 0.2;

/// The gyroid level-set solved for `y` at a given `x` and layer height.
/// Upstream's static `f()`.
#[inline]
fn f(x: f64, z_sin: f64, z_cos: f64, vertical: bool, flip: bool) -> f64 {
    use std::f64::consts::PI;
    if vertical {
        let phase_offset = (if z_cos < 0.0 { PI } else { 0.0 }) + PI;
        let a = (x + phase_offset).sin();
        let b = -z_cos;
        let res = z_sin * (x + phase_offset + if flip { PI } else { 0.0 }).cos();
        let r = (a * a + b * b).sqrt();
        (a / r).asin() + (res / r).asin() + PI
    } else {
        let phase_offset = if z_sin < 0.0 { PI } else { 0.0 };
        let a = (x + phase_offset).cos();
        let b = -z_sin;
        let res = z_cos * (x + phase_offset + if flip { 0.0 } else { PI }).sin();
        let r = (a * a + b * b).sqrt();
        (a / r).asin() + (res / r).asin() + 0.5 * PI
    }
}

/// Upstream's static `make_wave()`.
#[allow(clippy::too_many_arguments)]
fn make_wave(
    one_period: &[Vec2d],
    width: f64,
    height: f64,
    offset: f64,
    scale_factor: f64,
    z_cos: f64,
    z_sin: f64,
    vertical: bool,
    flip: bool,
) -> Polyline {
    let mut points: Vec<Vec2d> = one_period.to_vec();
    let period = points.last().map(|p| p.x).unwrap_or(0.0);
    if width != period {
        // do not extend if already truncated
        points.pop();
        let n = points.len();
        loop {
            let src = points[points.len() - n];
            points.push(Vec2d::new(src.x + period, src.y));
            if points.last().unwrap().x >= width - EPSILON {
                break;
            }
        }
        points.push(Vec2d::new(width, f(width, z_sin, z_cos, vertical, flip)));
    }

    // and construct the final polyline to return:
    let mut polyline = Polyline::new();
    polyline.points.reserve(points.len());
    for point in points.iter_mut() {
        point.y += offset;
        point.y = point.y.clamp(0.0, height);
        if vertical {
            std::mem::swap(&mut point.x, &mut point.y);
        }
        polyline.points.push(Point::new(
            (point.x * scale_factor) as CoordT,
            (point.y * scale_factor) as CoordT,
        ));
    }
    polyline
}

/// Upstream's static `make_one_period()`.
///
/// Preserved quirk: the refinement loop appends the newly sampled midpoints to
/// the *end* of the vector and only re-sorts afterwards, so the `size` snapshot
/// is what bounds the inner loop and the `lp`/`rp` pair always comes from the
/// previous, already-sorted generation. Sampling the vector in place instead
/// would change which midpoints are tested and therefore the point count.
fn make_one_period(
    width: f64,
    _scale_factor: f64,
    z_cos: f64,
    z_sin: f64,
    vertical: bool,
    flip: bool,
    tolerance: f64,
) -> Vec<Vec2d> {
    use std::f64::consts::{FRAC_PI_2, PI};
    let mut points: Vec<Vec2d> = Vec::new();
    // exact coordinates on main inflexion lobes
    let dx = FRAC_PI_2;
    let limit = (2.0 * PI).min(width);
    points.reserve((limit / tolerance / 3.0).ceil() as usize);

    let mut x = 0.0;
    while x < limit - EPSILON {
        points.push(Vec2d::new(x, f(x, z_sin, z_cos, vertical, flip)));
        x += dx;
    }
    points.push(Vec2d::new(limit, f(limit, z_sin, z_cos, vertical, flip)));

    // piecewise increase in resolution up to the requested tolerance
    loop {
        let size = points.len();
        for i in 1..size {
            let lp = points[i - 1]; // left point
            let rp = points[i]; // right point
            let x = lp.x + (rp.x - lp.x) / 2.0;
            let y = f(x, z_sin, z_cos, vertical, flip);
            let ip = Vec2d::new(x, y);
            if cross2(ip - lp, ip - rp).abs() > tolerance * tolerance {
                points.push(ip);
            }
        }
        if size == points.len() {
            break;
        }
        // insert new points in order
        points.sort_by(|lhs, rhs| lhs.x.partial_cmp(&rhs.x).unwrap());
    }

    points
}

/// Upstream's static `make_gyroid_waves()`.
fn make_gyroid_waves(
    grid_z: f64,
    density_adjusted: f64,
    line_spacing: f64,
    mut width: f64,
    mut height: f64,
) -> Polylines {
    use std::f64::consts::{FRAC_PI_2, PI};
    let scale_factor = scale_(line_spacing) / density_adjusted;

    // Tolerance in scaled units. Clamp the maximum tolerance as there's no
    // processing-speed benefit to do so beyond a certain point.
    let tolerance = (line_spacing / 2.0).min(PATTERN_TOLERANCE) / unscale_(scale_factor);

    let z = grid_z / scale_factor;
    let z_sin = z.sin();
    let z_cos = z.cos();

    let vertical = z_sin.abs() <= z_cos.abs();
    let mut lower_bound = 0.0;
    let mut upper_bound = height;
    let mut flip = true;
    if vertical {
        flip = false;
        lower_bound = -PI;
        upper_bound = width - FRAC_PI_2;
        std::mem::swap(&mut width, &mut height);
    }

    // Creates one period of the waves, so that it doesn't have to be
    // recalculated all the time.
    let one_period_odd = make_one_period(width, scale_factor, z_cos, z_sin, vertical, flip, tolerance);
    // even polylines are a bit shifted
    flip = !flip;
    let one_period_even = make_one_period(width, scale_factor, z_cos, z_sin, vertical, flip, tolerance);
    let mut result = Polylines::new();

    let mut y0 = lower_bound;
    while y0 < upper_bound + EPSILON {
        // creates odd polylines
        result.push(make_wave(
            &one_period_odd,
            width,
            height,
            y0,
            scale_factor,
            z_cos,
            z_sin,
            vertical,
            flip,
        ));
        // creates even polylines
        y0 += PI;
        if y0 < upper_bound + EPSILON {
            result.push(make_wave(
                &one_period_even,
                width,
                height,
                y0,
                scale_factor,
                z_cos,
                z_sin,
                vertical,
                flip,
            ));
        }
        y0 += PI;
    }

    result
}

/// `Slic3r::FillGyroid`.
#[derive(Debug, Clone, Default)]
pub struct FillGyroid<'a> {
    pub base: FillBase<'a>,
}

impl<'a> Fill<'a> for FillGyroid<'a> {
    fn base(&self) -> &FillBase<'a> {
        &self.base
    }
    fn base_mut(&mut self) -> &mut FillBase<'a> {
        &mut self.base
    }
    /// Upstream comment says "require bridge flow since most of this pattern
    /// hangs in air", but the body returns `false`. Kept as-is.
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
        // Distance between the gyroid waves in scaled coordinates.
        let distance = (scale_(spacing) / density_adjusted) as CoordT;

        // align bounding box to a multiple of our grid module
        let module = (2.0 * std::f64::consts::PI * distance as f64) as CoordT;
        let aligned = align_point_to_grid(bb.min, Point::new(module, module));
        bb.merge(aligned);

        // Expand the bounding box to avoid artifacts at the edges.
        let expand = 10.0 * scale_(spacing);
        bb.offset(expand);

        // generate pattern
        let size = bb.size();
        let mut polylines = make_gyroid_waves(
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
            // connecting thin walls! The infill perimeter lines should be
            // separated by around a single infill line width.
            let minlength = scale_(0.8 * spacing);
            polylines.retain(|pl| pl.length() >= minlength);
        }

        if !polylines.is_empty() {
            // connect lines
            let polylines_out_first_idx = polylines_out.len();
            chain_or_connect_infill(polylines, &expolygon, polylines_out, spacing, params);

            // new paths must be rotated back
            if (infill_angle as f64).abs() >= EPSILON {
                for it in polylines_out[polylines_out_first_idx..].iter_mut() {
                    it.rotate(infill_angle as f64);
                }
            }
        }
    }
}
