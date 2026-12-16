//! Port of libslic3r/Fill/Fill3DHoneycomb.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! Creates a contiguous sequence of points at a specified height that make up a
//! horizontal slice of the edges of a space-filling truncated octahedron
//! tessellation. The octahedra are oriented so that the square faces are in the
//! horizontal plane with edges parallel to the X and Y axes.
//!
//! Credits: David Eccles (gringer).

use crate::clipper_utils::intersection_pl;
use crate::expolygon::{self, ExPolygon};
use crate::libslic3r::{scale_, CoordF, CoordT, EPSILON};
use crate::multipoint::MultiPoint;
use crate::point::{align_point_to_grid, Point, Vec2d};
use crate::polygon;
use crate::polyline::{Polyline, Polylines};

use super::fill_base::{chain_or_connect_infill, multiline_fill, Fill, FillBase, FillParams};

/// `sgn(val)`.
#[inline]
fn sgn(val: CoordF) -> CoordF {
    ((0.0 < val) as i32 - (val < 0.0) as i32) as CoordF
}

/// Triangular wave function: period `grid_size * 2`, amplitude `grid_size / 2`,
/// `tri_wave(0) == 0`.
///
/// Preserved quirk: upstream narrows the intermediate to `float` (`float t =
/// (pos / (gridSize * 2.)) + 0.25;`) and takes the fractional part in single
/// precision before widening back to `coordf_t`. That rounding is visible in the
/// emitted points, so the `f32` round-trip is reproduced exactly rather than
/// "cleaned up" to `f64`.
fn tri_wave(pos: CoordF, grid_size: CoordF) -> CoordF {
    // convert relative to grid size
    let t = ((pos / (grid_size * 2.0)) + 0.25) as f32;
    // extract fractional part
    let t = (t - (t as i32) as f32) as CoordF;
    (1.0 - (t * 8.0 - 4.0).abs()) * (grid_size / 4.0) + (grid_size / 4.0)
}

/// Truncated octagonal waveform, with period and offset as per the triangular
/// wave function. The Z position adjusts the maximum offset (between
/// `-(grid_size/4)` and `grid_size/4`), with a period of `grid_size * 2` and
/// `troct_wave(z_pos = 0) == 0`.
fn troct_wave(pos: CoordF, grid_size: CoordF, z_pos: CoordF) -> CoordF {
    let z_cycle = tri_wave(z_pos, grid_size);
    let perp_offset = z_cycle / 2.0;
    let y = tri_wave(pos, grid_size);
    if y.abs() > perp_offset.abs() {
        sgn(y) * perp_offset
    } else {
        y * sgn(perp_offset)
    }
}

/// Identify the important points of curve change within a truncated octahedron
/// wave (as waveform fraction `t`):
///
/// ```text
///    o---o
///   /     \
/// o/       \
///           \       /
///            \     /
///             o---o
/// ```
fn get_critical_points(z_pos: CoordF, grid_size: CoordF) -> Vec<CoordF> {
    let mut res = vec![0.0];
    let perp_offset = (tri_wave(z_pos, grid_size) / 2.0).abs();
    let normalised_offset = perp_offset / grid_size;
    // note: 0 == straight line
    if normalised_offset > 0.0 {
        res.push(grid_size * (0.0 + normalised_offset));
        res.push(grid_size * (1.0 - normalised_offset));
        res.push(grid_size * (1.0 + normalised_offset));
        res.push(grid_size * (2.0 - normalised_offset));
    }
    res
}

/// Points in the same direction as the basic printing line (Y for columns, X for
/// rows). A negative offset only causes a change in the perpendicular direction.
fn colinear_points(
    grid_size: CoordF,
    crit_points: &[CoordF],
    base_location: CoordF,
    grid_length: CoordF,
) -> Vec<CoordF> {
    let mut points = vec![base_location];
    let mut c_loc = base_location;
    while c_loc < grid_length {
        for &cp in crit_points {
            points.push(base_location + c_loc + cp);
        }
        c_loc += grid_size * 2.0;
    }
    points.push(grid_length);
    points
}

/// Points for the dimension perpendicular to the basic printing line (X for
/// columns, Y for rows).
fn perpend_points(
    z_pos: CoordF,
    grid_size: CoordF,
    crit_points: &[CoordF],
    base_location: CoordF,
    grid_length: CoordF,
    offset_base: CoordF,
    perp_dir: CoordF,
) -> Vec<CoordF> {
    let mut points = vec![offset_base];
    let mut c_loc = base_location;
    while c_loc < grid_length {
        for &cp in crit_points {
            let offset = troct_wave(cp, grid_size, z_pos);
            points.push(offset_base + (offset * perp_dir));
        }
        c_loc += grid_size * 2.0;
    }
    points.push(offset_base);
    points
}

fn zip(x: &[CoordF], y: &[CoordF]) -> Vec<Vec2d> {
    debug_assert_eq!(x.len(), y.len());
    x.iter().zip(y.iter()).map(|(&a, &b)| Vec2d::new(a, b)).collect()
}

/// A set of curves describing a horizontal slice of a truncated regular
/// octahedron.
fn make_actual_grid(z_pos: CoordF, grid_size: CoordF, bounds_x: CoordF, bounds_y: CoordF) -> Vec<Vec<Vec2d>> {
    let mut points: Vec<Vec<Vec2d>> = Vec::new();
    let crit_points = get_critical_points(z_pos, grid_size);
    // Upstream uses `fmod`, which keeps the sign of the dividend. `z_pos +
    // grid_size/2` is >= 0 at every call site (`z_pos` is a scaled layer
    // height), so `rem_euclid` and `fmod` agree; `rem_euclid` is used because it
    // cannot produce a negative `z_cycle` if that ever changes.
    let z_cycle = (z_pos + grid_size / 2.0).rem_euclid(grid_size * 2.0) / (grid_size * 2.0);
    let print_vert = z_cycle < 0.5;
    if print_vert {
        let mut perp_dir = -1.0f64;
        let mut x = 0.0;
        while x <= bounds_x {
            let mut new_points = zip(
                &perpend_points(z_pos, grid_size, &crit_points, 0.0, bounds_y, x, perp_dir),
                &colinear_points(grid_size, &crit_points, 0.0, bounds_y),
            );
            if perp_dir == 1.0 {
                new_points.reverse();
            }
            points.push(new_points);
            x += grid_size;
            perp_dir *= -1.0;
        }
    } else {
        let mut perp_dir = 1.0f64;
        let mut y = grid_size;
        while y <= bounds_y {
            let mut new_points = zip(
                &colinear_points(grid_size, &crit_points, 0.0, bounds_x),
                &perpend_points(z_pos, grid_size, &crit_points, 0.0, bounds_x, y, perp_dir),
            );
            if perp_dir == -1.0 {
                new_points.reverse();
            }
            points.push(new_points);
            y += grid_size;
            perp_dir *= -1.0;
        }
    }
    points
}

/// `makeGrid`. `fill_evenly` is accepted and ignored upstream too.
fn make_grid(
    z: CoordF,
    grid_size: CoordF,
    bound_width: CoordF,
    bound_height: CoordF,
    _fill_evenly: bool,
) -> Polylines {
    let polylines = make_actual_grid(z, grid_size, bound_width, bound_height);
    let mut result = Polylines::with_capacity(polylines.len());
    for pts in &polylines {
        let mut polyline = Polyline::new();
        for p in pts {
            polyline.points.push(Point::new(p.x as CoordT, p.y as CoordT));
        }
        result.push(polyline);
    }
    result
}

/// `Slic3r::Fill3DHoneycomb`.
#[derive(Debug, Clone, Default)]
pub struct Fill3DHoneycomb<'a> {
    pub base: FillBase<'a>,
}

impl<'a> Fill<'a> for Fill3DHoneycomb<'a> {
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
        thickness_layers: u16,
        _direction: (f32, Point),
        mut expolygon: ExPolygon,
        polylines_out: &mut Polylines,
    ) {
        let spacing = self.base.spacing;
        // No rotation is supported for this infill pattern; the infill angle is
        // applied by rotating the island instead.
        let infill_angle = self.base.angle;
        if (infill_angle as f64).abs() >= EPSILON {
            expolygon.rotate(-infill_angle as f64);
        }
        let mut bb = polygon::get_extents(&expolygon.contour);

        // With equally-scaled X/Y/Z the pattern would create a
        // vertically-stretched truncated octahedron, so Z is pre-adjusted by
        // scaling by sqrt(2).
        let mut z_scale = 2.0f64.sqrt();

        // Adjustment to account for the additional distance of octagram curves.
        // = 4 * integrate(func=4*x(sqrt(2) - 1) + 1, from=0, to=0.25)
        // = (sqrt(2) + 1) / 2
        let mut grid_size =
            scale_(spacing) * ((z_scale + 1.0) / 2.0) * params.multiline as f64 / params.density as f64;

        // This density calculation is incorrect for many values > 25%, possibly
        // due to quantisation error, so the value above is only a first guess;
        // the Z scale is then adjusted to make the layer patterns consistent /
        // symmetric. The resulting infill is not an ideal truncated octahedron,
        // but it looks better than the equivalent quantised version.
        let layer_height = scale_(thickness_layers as f64);
        // Ceiling to an integer value of layers per Z (with a little nudge in
        // case it's close to perfect).
        let mut layers_per_module = ((grid_size * 2.0) / (z_scale * layer_height) + 0.05).floor();
        if params.density > 0.42 {
            // exact layer pattern for >42% density
            layers_per_module = 2.0;
            // Re-adjust the grid size for a partial octahedral path (scale of
            // 1.1 guessed based on modeling).
            grid_size = scale_(spacing) * 1.1 * params.multiline as f64 / params.density as f64;
            // re-adjust zScale to make layering consistent
            z_scale = (grid_size * 2.0) / (layers_per_module * layer_height);
        } else {
            if layers_per_module < 2.0 {
                layers_per_module = 2.0;
            }
            // re-adjust zScale to make layering consistent
            z_scale = (grid_size * 2.0) / (layers_per_module * layer_height);
            // re-adjust the grid size to account for the new zScale
            grid_size =
                scale_(spacing) * ((z_scale + 1.0) / 2.0) * params.multiline as f64 / params.density as f64;
            // re-calculate layersPerModule and zScale
            layers_per_module = ((grid_size * 2.0) / (z_scale * layer_height) + 0.05).floor();
            if layers_per_module < 2.0 {
                layers_per_module = 2.0;
            }
            z_scale = (grid_size * 2.0) / (layers_per_module * layer_height);
        }

        // Align the bounding box to a multiple of our honeycomb grid module (a
        // module is 2*grid_size, since one grid_size half-module is growing
        // while the other grid_size half-module is shrinking).
        let module = (grid_size * 4.0) as CoordT;
        let aligned = align_point_to_grid(bb.min, Point::new(module, module));
        bb.merge(aligned);

        // generate pattern
        let size = bb.size();
        let mut polylines = make_grid(
            scale_(self.base.z) * z_scale,
            grid_size,
            size.x as CoordF,
            size.y as CoordF,
            !params.dont_adjust,
        );

        // move pattern in place
        for pl in polylines.iter_mut() {
            pl.translate(bb.min);
            // simplify to 5x line width
            pl.simplify(5.0 * spacing);
        }

        // Apply multiline offset if needed.
        multiline_fill(&mut polylines, params, spacing as f32);

        // clip pattern to boundaries, chain the clipped polylines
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
            // connect lines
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
