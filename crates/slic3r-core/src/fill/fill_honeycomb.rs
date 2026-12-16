//! Port of libslic3r/Fill/FillHoneycomb.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! `FillLateralHoneycomb` is declared in `FillHoneycomb.hpp`'s neighbourhood but
//! derives from `FillAlignedRectilinear`, so it lives in
//! [`super::fill_rectilinear`], not here.

use std::collections::BTreeMap;

use crate::clipper_utils::intersection_pl;
use crate::expolygon::ExPolygon;
use crate::libslic3r::{scale_, CoordT};
use crate::multipoint::MultiPoint;
use crate::point::{align_point_to_grid, Point};
use crate::polygon;
use crate::polyline::{Polyline, Polylines};

use super::fill_base::{chain_or_connect_infill, multiline_fill, Fill, FillBase, FillParams};

/// `FillHoneycomb::CacheID`. Upstream keys a `std::map` by `(float density,
/// coordf_t spacing)` with a plain `operator<`. Floats are not `Ord` in Rust, so
/// the key is stored as the raw bit patterns of the two values; the map is a
/// cache, so only key *identity* matters, and bit equality is exactly upstream's
/// `density == other.density && spacing == other.spacing` for every value that
/// can reach here (neither is ever a NaN — `density` comes from a config
/// percentage and `spacing` from a `Flow`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct CacheId {
    density_bits: u32,
    spacing_bits: u64,
}

impl CacheId {
    fn new(density: f32, spacing: f64) -> Self {
        CacheId {
            density_bits: density.to_bits(),
            spacing_bits: spacing.to_bits(),
        }
    }
}

/// `FillHoneycomb::CacheData`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct CacheData {
    distance: CoordT,
    hex_side: CoordT,
    hex_width: CoordT,
    pattern_height: CoordT,
    y_short: CoordT,
    x_offset: CoordT,
    y_offset: CoordT,
    hex_center: Point,
}

/// `Slic3r::FillHoneycomb`.
#[derive(Debug, Clone, Default)]
pub struct FillHoneycomb<'a> {
    pub base: FillBase<'a>,
    cache: BTreeMap<CacheId, CacheData>,
}

impl<'a> Fill<'a> for FillHoneycomb<'a> {
    fn base(&self) -> &FillBase<'a> {
        &self.base
    }
    fn base_mut(&mut self) -> &mut FillBase<'a> {
        &mut self.base
    }
    fn is_self_crossing(&self) -> bool {
        false
    }

    /// `FillHoneycomb::_layer_angle`: three-way alternation instead of the
    /// base class's two-way one.
    fn layer_angle(&self, idx: usize) -> f32 {
        (std::f64::consts::PI / 3.0) as f32 * (idx % 3) as f32
    }

    fn fill_surface_single(
        &mut self,
        params: &FillParams<'a>,
        _thickness_layers: u16,
        direction: (f32, Point),
        expolygon: ExPolygon,
        polylines_out: &mut Polylines,
    ) {
        let spacing = self.base.spacing;

        // cache hexagons math
        let cache_id = CacheId::new(params.density, spacing);
        let m = *self.cache.entry(cache_id).or_insert_with(|| {
            let mut m = CacheData::default();
            let min_spacing = scale_(spacing) as CoordT * params.multiline as CoordT;
            m.distance = (min_spacing as f64 / params.density as f64) as CoordT;
            m.hex_side = (m.distance as f64 / (3.0f64.sqrt() / 2.0)) as CoordT;
            // $m->{hex_width} == $m->{hex_side} * sqrt(3);
            m.hex_width = m.distance * 2;
            let hex_height = m.hex_side * 2;
            m.pattern_height = hex_height + m.hex_side;
            m.y_short = (m.distance as f64 * 3.0f64.sqrt() / 3.0) as CoordT;
            m.x_offset = min_spacing / 2;
            m.y_offset = (m.x_offset as f64 * 3.0f64.sqrt() / 3.0) as CoordT;
            m.hex_center = Point::new(m.hex_width / 2, m.hex_side);
            m
        });

        let mut all_polylines = Polylines::new();
        {
            // Adjust the actual bounding box to the nearest multiple of our hex
            // pattern and align it so that it matches across layers.
            let mut bounding_box = polygon::get_extents(&expolygon.contour);
            {
                // rotate bounding box according to infill direction
                let mut bb_polygon = bounding_box.polygon();
                bb_polygon.rotate_about(direction.0 as f64, m.hex_center);
                bounding_box = polygon::get_extents(&bb_polygon);

                // Extend the bounding box so that our pattern will be aligned
                // with other layers. The infill is not aligned to the object
                // bounding box, but to a world coordinate system. Supposedly
                // good enough.
                let aligned =
                    align_point_to_grid(bounding_box.min, Point::new(m.hex_width, m.pattern_height));
                bounding_box.merge(aligned);
            }

            let mut x = bounding_box.min.x;
            while x <= bounding_box.max.x {
                let mut p = Polyline::new();
                let mut ax = [x + m.x_offset, x + m.distance - m.x_offset];
                for _ in 0..2 {
                    // turn first half upside down
                    p.points.reverse();
                    let step = m.y_short + m.hex_side + m.y_short + m.hex_side;
                    let mut y = bounding_box.min.y;
                    while y <= bounding_box.max.y {
                        p.points.push(Point::new(ax[1], y + m.y_offset));
                        p.points.push(Point::new(ax[0], y + m.y_short - m.y_offset));
                        p.points
                            .push(Point::new(ax[0], y + m.y_short + m.hex_side + m.y_offset));
                        p.points.push(Point::new(
                            ax[1],
                            y + m.y_short + m.hex_side + m.y_short - m.y_offset,
                        ));
                        p.points.push(Point::new(
                            ax[1],
                            y + m.y_short + m.hex_side + m.y_short + m.hex_side + m.y_offset,
                        ));
                        y += step;
                    }
                    ax[0] += m.distance;
                    ax[1] += m.distance;
                    // draw symmetrical pattern
                    ax.swap(0, 1);
                    x += m.distance;
                }
                p.rotate_about(-(direction.0 as f64), m.hex_center);
                // simplify to 5x line width
                p.simplify(5.0 * spacing);
                all_polylines.push(p);
            }
        }

        // Apply multiline offset if needed.
        multiline_fill(&mut all_polylines, params, (1.1 * spacing) as f32);

        let all_polylines = intersection_pl(&all_polylines, &expolygon);
        chain_or_connect_infill(all_polylines, &expolygon, polylines_out, spacing, params);
    }
}
