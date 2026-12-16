//! Port of libslic3r/Fill/FillTpmsFK.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! The Fischer–Koch S surface
//!
//! ```text
//! cos(2x)sin(y)cos(z) + cos(2y)sin(z)cos(x) + cos(2z)sin(x)cos(y) = 0
//! ```
//!
//! has no closed-form solution for either coordinate, so unlike
//! [`super::fill_gyroid`] and [`super::fill_tpms_d`] upstream does not trace the
//! level set analytically: it rasterises the scalar field at 0.004 mm and runs
//! marching squares over it ([`super::marching_squares`]), then converts each
//! `marchsq::Ring` back into a `Polyline` and simplifies it.
//!
//! `ScalarField` and `get_polylines` live in `FillTpmsFK.cpp` upstream too, in
//! its own `namespace marchsq` block; they are here for the same reason.
//!
//! # Deliberately preserved upstream quirks
//!
//! * [`ScalarField::get_scalar`] evaluates the whole equation in `float`
//!   (`cosf`/`sinf`), including the `freq * x` products, even though the
//!   coordinates arrive as `coordf_t`. Pinned by
//!   `the_scalar_field_is_evaluated_in_single_precision`.
//! * `_fill_surface_single` uses `connect_infill`, **not**
//!   `chain_or_connect_infill`: upstream's comment says chaining is unsuitable
//!   for this pattern because of its internal islands, and costs a lot of time.
//! * The `use_bridge_flow()` override returns `false` although its own comment
//!   says "require bridge flow since most of this pattern hangs in air".

use crate::bounding_box::BoundingBox;
use crate::clipper_utils::intersection_pl;
use crate::expolygon::{to_polygons as expolygon_to_polygons, ExPolygon};
use crate::libslic3r::{scale_, scaled_sparse_infill_resolution, unscale, CoordF, CoordT, EPSILON, PI};
use crate::multipoint::MultiPoint;
use crate::point::{Point, Vec2d};
use crate::polyline::{Polyline, Polylines};

use super::fill_base::{connect_infill_expolygon, multiline_fill, Fill, FillBase, FillParams};
use super::marching_squares::{self, Coord, Raster};

/// Correction applied to the regular infill angle to maximise printing speed in
/// the default configuration (degrees). `FillTpmsFK::CorrectionAngle`.
pub const CORRECTION_ANGLE: f32 = -45.0;

/// `marchsq::ScalarField` from `FillTpmsFK.cpp`.
#[derive(Debug, Clone, Copy)]
pub struct ScalarField {
    /// `rsize`: raster pixel size in `coord_t` (roughly the point accuracy).
    rsize: CoordT,
    /// `gsize`: grid cell size in raster coordinates (roughly the segment length).
    gsize: i64,
    /// Field size in `coord_t`.
    size: Point,
    /// Field offset in `coord_t`.
    offs: Point,
    /// Z offset.
    z: CoordF,
    /// Field frequency in cycles per mm.
    freq: f32,
    /// Iso value threshold to use.
    pub isoval: f32,
}

// The `to_*` conversions are named after upstream's `ScalarField` members, which
// are `const` member functions; keeping the names is worth more than obeying
// `wrong_self_convention`.
#[allow(clippy::wrong_self_convention)]
impl ScalarField {
    /// `static constexpr float gsizef = 0.40;` — grid cell size in mm.
    const GSIZEF: f32 = 0.40;
    /// `static constexpr float rsizef = 0.004;` — raster pixel size in mm.
    const RSIZEF: f32 = 0.004;

    /// `ScalarField(bb, z, period)`.
    pub fn new(bb: &BoundingBox, z: CoordF, period: f32) -> Self {
        Self {
            rsize: crate::libslic3r::scaled(f64::from(Self::RSIZEF)),
            gsize: f64::from(Self::GSIZEF / Self::RSIZEF).round() as i64,
            size: bb.size(),
            offs: bb.min,
            z,
            freq: (2.0 * PI) as f32 / period,
            isoval: 0.0,
        }
    }

    /// `get_scalar(x, y, z)`: the scalar field value at an unscaled point.
    ///
    /// **Upstream quirk, preserved.** Every intermediate is `float`
    /// (`cosf`/`sinf` and the `freq * x` products), even though `x`, `y` and `z`
    /// arrive as `coordf_t`.
    #[inline]
    pub fn get_scalar(&self, x: CoordF, y: CoordF, z: CoordF) -> f32 {
        let fx = self.freq * x as f32;
        let fy = self.freq * y as f32;
        let fz = self.freq * z as f32;

        // Fischer-Koch S equation:
        // cos(2x)sin(y)cos(z) + cos(2y)sin(z)cos(x) + cos(2z)sin(x)cos(y) = 0
        (2.0 * fx).cos() * fy.sin() * fz.cos()
            + (2.0 * fy).cos() * fz.sin() * fx.cos()
            + (2.0 * fz).cos() * fx.sin() * fy.cos()
    }

    /// `to_coord(x)`.
    #[inline]
    fn to_coord(&self, x: i64) -> CoordT {
        x * self.rsize
    }
    /// `to_coordr(x)`.
    #[inline]
    fn to_coordr(&self, x: CoordT) -> i64 {
        x / self.rsize
    }
    /// `to_Point(p)`.
    #[inline]
    fn to_point(&self, p: Coord) -> Point {
        Point::new(self.to_coord(p.c) + self.offs.x, self.to_coord(p.r) + self.offs.y)
    }
    /// `to_Pointf(p)` for a scaled point.
    #[inline]
    fn to_pointf(&self, p: Point) -> Vec2d {
        Vec2d::new(unscale(p.x), unscale(p.y))
    }

    /// `gsize`, the marching-squares window this field wants.
    #[inline]
    pub fn window(&self) -> Coord {
        Coord::new(self.gsize, self.gsize)
    }
}

/// `template<> struct _RasterTraits<ScalarField>`.
impl Raster for ScalarField {
    type Value = f32;
    #[inline]
    fn get(&self, row: i64, col: i64) -> f32 {
        let pf = self.to_pointf(self.to_point(Coord::new(row, col)));
        self.get_scalar(pf.x, pf.y, self.z)
    }
    #[inline]
    fn rows(&self) -> usize {
        self.to_coordr(self.size.y).max(0) as usize
    }
    #[inline]
    fn cols(&self) -> usize {
        self.to_coordr(self.size.x).max(0) as usize
    }
}

/// `marchsq::get_polylines(sf, tolerance)`.
///
/// The tolerance simplifies the polylines to remove redundant points; a negative
/// value turns simplification off entirely.
pub fn get_polylines(sf: &ScalarField, tolerance: f64) -> Polylines {
    let rings = marching_squares::execute(sf, sf.isoval, sf.window());

    let mut polys = Polylines::with_capacity(rings.len());
    for ring in &rings {
        if ring.is_empty() {
            continue;
        }
        let mut poly = Polyline::new();
        poly.points.reserve(ring.len() + 1);
        for &crd in ring {
            poly.points.push(sf.to_point(crd));
        }
        // Marching squares' rings are polygons, so repeat the first point at the
        // end to make it a polyline.
        let first = poly.points[0];
        poly.points.push(first);
        // Simplify within the specified tolerance to reduce the point count.
        if tolerance >= 0.0 {
            poly.simplify(tolerance);
        }
        polys.push(poly);
    }
    polys
}

/// `Slic3r::FillTpmsFK`.
#[derive(Debug, Clone, Default)]
pub struct FillTpmsFK<'a> {
    pub base: FillBase<'a>,
}

impl<'a> Fill<'a> for FillTpmsFK<'a> {
    fn base(&self) -> &FillBase<'a> {
        &self.base
    }
    fn base_mut(&mut self) -> &mut FillBase<'a> {
        &mut self.base
    }
    /// Upstream quirk: the comment above this override reads "require bridge flow
    /// since most of this pattern hangs in air", but the body returns `false`.
    fn use_bridge_flow(&self) -> bool {
        false
    }
    fn is_self_crossing(&self) -> bool {
        false
    }

    /// `FillTpmsFK::_fill_surface_single`.
    fn fill_surface_single(
        &mut self,
        params: &FillParams<'a>,
        _thickness_layers: u16,
        _direction: (f32, Point),
        mut expolygon: ExPolygon,
        polylines_out: &mut Polylines,
    ) {
        let infill_angle = self.base.angle + (CORRECTION_ANGLE as f64 * 2.0 * PI / 360.) as f32;
        if f64::from(infill_angle).abs() >= EPSILON {
            expolygon.rotate(f64::from(-infill_angle));
        }

        let density_factor = params.density.min(0.9);
        // Density (field period) adjusted to have a good percentage of weight.
        let vari_t = 4.18f32 * self.base.spacing as f32 * params.multiline as f32 / density_factor;

        let mut bbox = crate::polygon::get_extents(&expolygon.contour);
        // Enlarge the bounding box by the multi-line width to avoid artifacts at
        // the edges.
        bbox.offset(scale_((f64::from(params.multiline) + 1.) * self.base.spacing));
        let sf = ScalarField::new(&bbox, self.base.z, vari_t);
        // Get simplified lines using the coarse infill tolerance.
        let mut polylines = get_polylines(&sf, scaled_sparse_infill_resolution());

        // Apply the multiline offset if needed.
        multiline_fill(&mut polylines, params, self.base.spacing as f32);

        // Prune the lines within the expolygon.
        polylines = intersection_pl(&polylines, &expolygon_to_polygons(&expolygon));

        if !polylines.is_empty() {
            // Remove very small bits, but be careful not to remove infill lines
            // connecting thin walls: the infill perimeter lines should be
            // separated by around a single infill line width.
            let minlength = scale_(0.8 * self.base.spacing);
            polylines.retain(|pl| MultiPoint::length(pl) >= minlength);
        }

        if !polylines.is_empty() {
            // Connect the lines. Upstream deliberately uses `connect_infill` here
            // rather than `chain_or_connect_infill`: chaining is not suitable for
            // this pattern because of its internal islands, and it costs a lot of
            // time.
            let polylines_out_first_idx = polylines_out.len();
            connect_infill_expolygon(polylines, &expolygon, polylines_out, self.base.spacing, params);

            // The new paths must be rotated back.
            if f64::from(infill_angle).abs() >= EPSILON {
                for pl in polylines_out.iter_mut().skip(polylines_out_first_idx) {
                    pl.rotate(f64::from(infill_angle));
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::polygon::Polygon;

    fn square_expolygon(size: f64) -> ExPolygon {
        let h = scale_(size / 2.0) as CoordT;
        ExPolygon::from_contour(Polygon::from_points(vec![
            Point::new(-h, -h),
            Point::new(h, -h),
            Point::new(h, h),
            Point::new(-h, h),
        ]))
    }

    /// Upstream quirk: the field equation is evaluated entirely in single
    /// precision. Computing it in `f64` gives a measurably different value.
    #[test]
    fn the_scalar_field_is_evaluated_in_single_precision() {
        let bb = crate::polygon::get_extents(&square_expolygon(20.0).contour);
        let sf = ScalarField::new(&bb, 1.234, 3.7);
        let (x, y, z) = (1.7f64, -2.3f64, 1.234f64);
        let got = sf.get_scalar(x, y, z);

        let freq = f64::from(sf.freq);
        let (fx, fy, fz) = (freq * x, freq * y, freq * z);
        let in_f64 = (2.0 * fx).cos() * fy.sin() * fz.cos()
            + (2.0 * fy).cos() * fz.sin() * fx.cos()
            + (2.0 * fz).cos() * fx.sin() * fy.cos();
        // The two agree to within single precision but are not bit-identical, so
        // rewriting the body in `f64` would move the contour.
        assert!((f64::from(got) - in_f64).abs() < 1e-5);
        assert_ne!(f64::from(got), in_f64);
    }

    /// The raster dimensions follow the bounding box divided by the pixel size,
    /// and the marching-squares window is the grid cell size in pixels.
    #[test]
    fn the_raster_covers_the_bounding_box_at_the_pixel_size() {
        let bb = crate::polygon::get_extents(&square_expolygon(20.0).contour);
        let sf = ScalarField::new(&bb, 0.0, 10.0);
        // 20 mm at 0.004 mm per pixel.
        assert_eq!(sf.rows(), 5000);
        assert_eq!(sf.cols(), 5000);
        // 0.40 / 0.004 = 100 pixels.
        assert_eq!(sf.window(), Coord::new(100, 100));
    }

    /// The end-to-end contract: the pattern fills a square with in-bounds paths.
    #[test]
    fn the_pattern_fills_a_square_with_in_bounds_paths() {
        let island = square_expolygon(20.0);
        let mut filler = FillTpmsFK::default();
        filler.base.spacing = 0.45;
        filler.base.z = 1.0;
        filler.base.layer_id = 3;
        filler.base.angle = 0.0;
        filler.base.bounding_box = crate::expolygon::get_extents(&island);
        let params = FillParams {
            density: 0.3,
            dont_adjust: true,
            multiline: 1,
            ..FillParams::default()
        };

        let mut out = Polylines::new();
        filler.fill_surface_single(&params, 1, (0.0, Point::new(0, 0)), island.clone(), &mut out);
        assert!(!out.is_empty(), "FillTpmsFK produced nothing on a square");

        // In bounds: the pattern may run a little outside because the connectors
        // follow the perimeter, so allow one line width, exactly as
        // `every_ported_pattern_fills_a_square_and_an_annulus` does.
        let grown = crate::clipper_utils::offset(&island, scale_(0.45) as f32);
        assert!(
            crate::clipper_utils::diff_pl(&out, &grown).is_empty(),
            "FillTpmsFK left the square"
        );

        let total: f64 = out.iter().map(MultiPoint::length).sum();
        assert!(
            unscale(total as CoordT) > 50.0,
            "only {} mm of Fischer-Koch infill on a 20 mm square",
            unscale(total as CoordT)
        );
    }
}
