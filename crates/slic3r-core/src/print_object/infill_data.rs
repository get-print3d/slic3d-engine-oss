//! `PrintObject::prepare_adaptive_infill_data()` and
//! `PrintObject::prepare_lightning_infill_data()` from libslic3r/PrintObject.cpp
//! (OrcaSlicer v2.3.2): the two whole-object structures the adaptive-cubic
//! and lightning fillers need.
//!
//! Both are built inside `PrintObject::bridge_over_infill()` upstream — the
//! adaptive octrees from the bridge candidates it has just found, the lightning
//! generator from a temporarily *widened* copy of the fill surfaces — and both
//! are then read by `PrintObject::infill()` when it calls `Layer::make_fills`.
//! See [`super::shells::PrintObject::bridge_over_infill`] for the call sites.
//!
//! # Deviation: the tessellator
//!
//! `prepare_adaptive_infill_data` triangulates the internal-bridge surfaces with
//! `triangulate_expolygon_3d` from `libslic3r/Tesselate.cpp`, which is a thin
//! wrapper over the third-party `glu-libtess` tessellator. That library is not
//! part of this port, so [`triangulate_expolygon_3d`] here is a **replacement**
//! rather than a transcription; the equivalence argument is on that function.

use rayon::prelude::*;

use crate::expolygon::ExPolygon;
use crate::fill::fill_adaptive::{
    adaptive_fill_line_spacing, build_octree, transform_to_octree, Octree, RegionFillInput,
};
use crate::fill::lightning::generator::{Generator, GeneratorParams};
use crate::libslic3r::{unscale, CoordT, SlicingError};
use crate::point::{Transform3d, Vec3d};
use crate::print_config::InfillPattern;
use crate::surface::SurfaceType;
use crate::triangle_mesh::its_transform;

use super::{ObjectStepContext, PrintObject};

// ---------------------------------------------------------------------------
// triangulate_expolygon_3d
// ---------------------------------------------------------------------------

/// `triangulate_expolygon_3d(poly, z, flip)` from libslic3r/Tesselate.cpp.
///
/// Upstream feeds the contour and every hole to the GLU tessellator
/// (`gluTessBeginPolygon` / `gluTessVertex` / `gluTessEndPolygon`) and collects
/// the triangle soup its `GLU_TESS_VERTEX_DATA` callback emits. `glu-libtess` is
/// a third-party C library that this port does not carry, so this is a
/// **replacement**: a trapezoidal (scanline) decomposition that tiles exactly
/// the same region with axis-aligned slabs, two triangles per trapezoid.
///
/// # Why the substitution cannot change the result
///
/// The only caller is [`PrintObject::prepare_adaptive_infill_data`], which
/// hands every triangle to `FillAdaptive::Octree::insert_triangle`. That marks
/// the octree cubes the triangle *overlaps*, using
/// `triangle_AABB_intersects`, whose separating-axis tests are all strict
/// (`t_min.x >= aabb.max.x` rejects, so a cube that merely touches is not
/// marked). The marked set is therefore the set of cubes whose interior meets
/// the **union** of the emitted triangles — and both tilings have the same
/// union, the expolygon. Zero-area triangles, which a degenerate trapezoid can
/// produce, are rejected by the same strict tests. Pinned by
/// [`tests::the_trapezoid_tiling_covers_the_expolygon_exactly`].
///
/// # The tiling
///
/// The slab boundaries are the distinct Y coordinates of every vertex, so no
/// vertex ever falls strictly inside a slab and every edge that reaches a slab
/// spans it completely. Within one slab the crossing edges are sorted by X and
/// paired even-odd, which is the scanline rule and is exact for an `ExPolygon`
/// (a non-self-intersecting contour with non-touching holes inside it — what
/// Clipper produces).
///
/// Coordinates come out **unscaled**, in millimetres, with `z` as the third
/// component, exactly as upstream's `unscale<double>(pt[0])` does. `flip`
/// reverses the winding of every triangle (upstream's `m_flipped`).
pub fn triangulate_expolygon_3d(poly: &ExPolygon, z: f64, flip: bool) -> Vec<Vec3d> {
    let mut out: Vec<Vec3d> = Vec::new();
    if poly.contour.points.len() < 3 {
        return out;
    }

    // Every edge of every ring, as a closed loop.
    let mut edges: Vec<(crate::point::Point, crate::point::Point)> = Vec::new();
    let mut ys: Vec<CoordT> = Vec::new();
    for i in 0..poly.num_contours() {
        let pts = &poly.contour_or_hole(i).points;
        if pts.len() < 3 {
            continue;
        }
        for (j, &p) in pts.iter().enumerate() {
            let q = pts[(j + 1) % pts.len()];
            edges.push((p, q));
            ys.push(p.y);
        }
    }
    if edges.is_empty() {
        return out;
    }
    ys.sort_unstable();
    ys.dedup();

    let push_tri = |a: (f64, f64), b: (f64, f64), c: (f64, f64), out: &mut Vec<Vec3d>| {
        let (a, b, c) = if flip { (c, b, a) } else { (a, b, c) };
        out.push(Vec3d::new(a.0, a.1, z));
        out.push(Vec3d::new(b.0, b.1, z));
        out.push(Vec3d::new(c.0, c.1, z));
    };

    // `(x at the slab midpoint * 2, x at y0, x at y1)`, one per crossing edge.
    let mut crossings: Vec<(f64, f64, f64)> = Vec::new();
    for w in ys.windows(2) {
        let (y0, y1) = (w[0], w[1]);
        if y1 <= y0 {
            continue;
        }
        crossings.clear();
        for &(a, b) in &edges {
            let (lo, hi) = if a.y < b.y { (a.y, b.y) } else { (b.y, a.y) };
            // Only edges that span the whole slab; a horizontal edge can never
            // span a slab of positive height.
            if lo > y0 || hi < y1 {
                continue;
            }
            let dy = (b.y - a.y) as f64;
            debug_assert!(dy != 0.);
            let ax = a.x as f64;
            let dx = (b.x - a.x) as f64;
            let x0 = ax + dx * ((y0 - a.y) as f64) / dy;
            let x1 = ax + dx * ((y1 - a.y) as f64) / dy;
            crossings.push((x0 + x1, x0, x1));
        }
        crossings.sort_by(|p, q| p.0.total_cmp(&q.0));
        let (fy0, fy1) = (unscale(y0), unscale(y1));
        let mut k = 0;
        while k + 1 < crossings.len() {
            let l = crossings[k];
            let r = crossings[k + 1];
            k += 2;
            // The four corners of the trapezoid, counter-clockwise.
            let p00 = (unscale(l.1 as CoordT), fy0);
            let p01 = (unscale(r.1 as CoordT), fy0);
            let p11 = (unscale(r.2 as CoordT), fy1);
            let p10 = (unscale(l.2 as CoordT), fy1);
            push_tri(p00, p01, p11, &mut out);
            push_tri(p00, p11, p10, &mut out);
        }
    }
    out
}

// ---------------------------------------------------------------------------
// The lightning generator slot
// ---------------------------------------------------------------------------

/// `PrintObject::m_lightning_generator`.
///
/// A newtype only so that [`PrintObject`] can keep deriving `Debug`:
/// `FillLightning::Generator` owns a whole node forest and does not implement
/// it, and `crate::fill` is not this module's to change.
#[derive(Default)]
pub struct LightningGeneratorSlot(pub Option<Generator>);

impl std::fmt::Debug for LightningGeneratorSlot {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self.0 {
            Some(_) => "LightningGeneratorSlot(<generator>)",
            None => "LightningGeneratorSlot(None)",
        })
    }
}

impl LightningGeneratorSlot {
    #[inline]
    pub fn as_ref(&self) -> Option<&Generator> {
        self.0.as_ref()
    }
}

// ---------------------------------------------------------------------------
// PrintObject::prepare_adaptive_infill_data / prepare_lightning_infill_data
// ---------------------------------------------------------------------------

impl PrintObject {
    /// `PrintObject::prepare_adaptive_infill_data(surfaces_w_bottom_z)`.
    ///
    /// `surfaces_w_bottom_z` are the `(const Surface *, float)` pairs
    /// `bridge_over_infill` collects — the original `stInternalSolid` surface of
    /// every bridge candidate and the `bottom_z` of the layer it sits on. The
    /// pointer becomes the expolygon itself, because nothing downstream needs
    /// the surface's identity.
    ///
    /// Returns `(adaptive octree, support octree)`; either is `None` when its
    /// line spacing came out zero, i.e. when no printing region asks for that
    /// pattern.
    ///
    /// Upstream note, preserved: `overhangs` is sized
    /// `max(surfaces_w_bottom_z.size(), 1)` so that the octrees are still built
    /// when there is no bridging surface at all.
    pub fn prepare_adaptive_infill_data(
        &self,
        ctx: &ObjectStepContext<'_>,
        surfaces_w_bottom_z: &[(ExPolygon, f32)],
    ) -> (Option<Octree>, Option<Octree>) {
        let nozzle_diameters = ctx.print_config.nozzle_diameter();
        let max_nozzle_diameter = nozzle_diameters.iter().copied().fold(f64::MIN, f64::max);
        let region_inputs: Vec<RegionFillInput> = (0..ctx.num_printing_regions())
            .map(|region_id| {
                let config = ctx.printing_region(region_id).config();
                RegionFillInput {
                    sparse_infill_density: config.sparse_infill_density(),
                    is_adaptive_cubic: config.sparse_infill_pattern() == InfillPattern::AdaptiveCubic,
                    is_support_cubic: config.sparse_infill_pattern() == InfillPattern::SupportCubic,
                    sparse_infill_line_width: config
                        .sparse_infill_line_width()
                        .get_abs_value(max_nozzle_diameter),
                    // Upstream indexes `layer->regions()[region_id]` by
                    // *position in the layer*, not by `region_id()`; the sweep
                    // is reproduced positionally.
                    has_any_fill_surfaces: self.layers.iter().any(|l| {
                        l.regions()
                            .get(region_id)
                            .is_some_and(|lr| !lr.fill_surfaces.surfaces.is_empty())
                    }),
                }
            })
            .collect();

        let (adaptive_line_spacing, support_line_spacing) =
            adaptive_fill_line_spacing(&region_inputs, max_nozzle_diameter);
        if (adaptive_line_spacing == 0. && support_line_spacing == 0.) || self.layers.is_empty() {
            return (None, None);
        }

        let mut mesh = ctx.model_object.raw_indexed_triangle_set();
        // Rotate the mesh and build the octree on it with axis-aligned
        // (standard base) cubes.
        let to_octree = transform_to_octree();
        its_transform(
            &mut mesh,
            &(Transform3d::from_linear(to_octree) * self.trafo_centered()),
            true,
        );

        // Triangulate the internal bridging surfaces, then rotate them into the
        // octree's frame as well.
        let overhangs: Vec<Vec3d> = surfaces_w_bottom_z
            .par_iter()
            .map(|(expoly, bottom_z)| {
                let mut tri = triangulate_expolygon_3d(expoly, *bottom_z as f64, false);
                for p in tri.iter_mut() {
                    *p = to_octree * *p;
                }
                tri
            })
            .reduce(Vec::new, |mut a, mut b| {
                a.append(&mut b);
                a
            });

        (
            (adaptive_line_spacing > 0.).then(|| {
                build_octree(
                    &mesh.vertices,
                    &mesh.indices,
                    &overhangs,
                    adaptive_line_spacing,
                    false,
                )
            }),
            (support_line_spacing > 0.).then(|| {
                build_octree(
                    &mesh.vertices,
                    &mesh.indices,
                    &overhangs,
                    support_line_spacing,
                    true,
                )
            }),
        )
    }

    /// `PrintObject::prepare_lightning_infill_data()`.
    ///
    /// Builds the lightning forest from the `stInternal` + `stInternalVoid` fill
    /// surfaces of every layer, bottom layer first, and only when some printing
    /// region actually asks for `ipLightning` with a non-zero density.
    ///
    /// `FillLightning::build_generator` upstream is a one-line factory around
    /// the `Generator(const PrintObject&, throw_on_cancel)` constructor; this
    /// port splits that constructor into
    /// [`GeneratorParams::from_config`] and [`Generator::new`], so the split is
    /// reassembled here.
    pub fn prepare_lightning_infill_data(
        &self,
        ctx: &ObjectStepContext<'_>,
    ) -> Result<LightningGeneratorSlot, SlicingError> {
        let mut has_lightning_infill = false;
        for region_id in 0..ctx.num_printing_regions() {
            let config = ctx.printing_region(region_id).config();
            if config.sparse_infill_density() > 0.
                && config.sparse_infill_pattern() == InfillPattern::Lightning
            {
                has_lightning_infill = true;
                break;
            }
        }
        if !has_lightning_infill {
            return Ok(LightningGeneratorSlot(None));
        }
        // `Generator::Generator(const PrintObject &print_object, ...)` reads the
        // *first* printing region's config for the infill parameters.
        let Some(region) = ctx.shared_regions.all_regions.first() else {
            return Ok(LightningGeneratorSlot(None));
        };
        let region_config = region.config();
        let max_nozzle_diameter = ctx
            .print_config
            .nozzle_diameter()
            .iter()
            .copied()
            .fold(f64::MIN, f64::max);
        let params = GeneratorParams::from_config(
            max_nozzle_diameter,
            region_config
                .sparse_infill_line_width()
                .get_abs_value(max_nozzle_diameter),
            self.config.line_width().get_abs_value(max_nozzle_diameter),
            region_config.sparse_infill_density(),
            self.config.layer_height(),
        );
        let infill_surfaces_per_layer: Vec<crate::polygon::Polygons> = self
            .layers
            .iter()
            .map(|layer| {
                let mut out = crate::polygon::Polygons::new();
                for lr in layer.regions() {
                    for s in &lr.fill_surfaces.surfaces {
                        if matches!(s.surface_type, SurfaceType::Internal | SurfaceType::InternalVoid) {
                            out.extend(crate::expolygon::to_polygons(&s.expolygon));
                        }
                    }
                }
                out
            })
            .collect();
        let throw = || ctx.throw_if_canceled();
        let generator = Generator::new(params, infill_surfaces_per_layer, &throw)?;
        Ok(LightningGeneratorSlot(Some(generator)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bounding_box::BoundingBox;
    use crate::libslic3r::scaled;
    use crate::point::Point;
    use crate::polygon::Polygon;

    fn square(cx: f64, cy: f64, half: f64) -> Polygon {
        Polygon::from_points(vec![
            Point::new(scaled(cx - half), scaled(cy - half)),
            Point::new(scaled(cx + half), scaled(cy - half)),
            Point::new(scaled(cx + half), scaled(cy + half)),
            Point::new(scaled(cx - half), scaled(cy + half)),
        ])
    }

    /// The area of a triangle soup, in mm^2.
    fn soup_area(tri: &[Vec3d]) -> f64 {
        let mut a = 0.;
        for t in tri.chunks(3) {
            if t.len() < 3 {
                break;
            }
            a += 0.5 * ((t[1].x - t[0].x) * (t[2].y - t[0].y) - (t[2].x - t[0].x) * (t[1].y - t[0].y)).abs();
        }
        a
    }

    /// The replacement tessellation tiles exactly the input region: same area,
    /// every vertex inside the expolygon, and the right Z. That is the whole
    /// property `build_octree` depends on.
    #[test]
    fn the_trapezoid_tiling_covers_the_expolygon_exactly() {
        // A 20 mm square with a 6 mm square hole, which is what a bridge
        // candidate looks like.
        let mut expoly = ExPolygon::from_contour(square(0., 0., 10.));
        let mut hole = square(0., 0., 3.);
        hole.make_clockwise();
        expoly.holes.push(hole);

        let tri = triangulate_expolygon_3d(&expoly, 1.25, false);
        assert!(!tri.is_empty());
        assert_eq!(tri.len() % 3, 0);
        // 20*20 - 6*6 = 364 mm^2.
        let area = soup_area(&tri);
        assert!(
            (area - 364.0).abs() < 1e-6,
            "the tiling covers {area} mm^2, expected 364"
        );
        for p in &tri {
            assert!((p.z - 1.25).abs() < 1e-12, "wrong z: {}", p.z);
            let pt = Point::new(scaled(p.x), scaled(p.y));
            assert!(
                expoly.contains(pt, true),
                "the tiling left the expolygon at ({}, {})",
                p.x,
                p.y
            );
        }
    }

    /// A concave (L-shaped) contour is tiled just as exactly — the scanline
    /// pairing handles the reflex corner without an ear-clipping step.
    #[test]
    fn the_trapezoid_tiling_handles_a_concave_contour() {
        let l = Polygon::from_points(vec![
            Point::new(0, 0),
            Point::new(scaled(10.), 0),
            Point::new(scaled(10.), scaled(4.)),
            Point::new(scaled(4.), scaled(4.)),
            Point::new(scaled(4.), scaled(10.)),
            Point::new(0, scaled(10.)),
        ]);
        let expoly = ExPolygon::from_contour(l);
        let tri = triangulate_expolygon_3d(&expoly, 0., false);
        // 10*4 + 4*6 = 64 mm^2.
        assert!((soup_area(&tri) - 64.0).abs() < 1e-6);
        let bbox = crate::expolygon::get_extents(&expoly);
        for p in &tri {
            let pt = Point::new(scaled(p.x), scaled(p.y));
            assert!(bbox.contains(pt));
        }
    }

    /// `flip` reverses the winding of every triangle and nothing else.
    #[test]
    fn flip_reverses_every_triangle() {
        let expoly = ExPolygon::from_contour(square(0., 0., 5.));
        let up = triangulate_expolygon_3d(&expoly, 0., false);
        let down = triangulate_expolygon_3d(&expoly, 0., true);
        assert_eq!(up.len(), down.len());
        for i in (0..up.len()).step_by(3) {
            assert_eq!(up[i], down[i + 2]);
            assert_eq!(up[i + 1], down[i + 1]);
            assert_eq!(up[i + 2], down[i]);
        }
    }

    /// A degenerate input produces nothing rather than a panic: upstream's GLU
    /// tessellator emits no primitive for a contour of fewer than three points.
    #[test]
    fn a_degenerate_contour_produces_no_triangles() {
        assert!(triangulate_expolygon_3d(&ExPolygon::new(), 0., false).is_empty());
        let two = ExPolygon::from_contour(Polygon::from_points(vec![
            Point::new(0, 0),
            Point::new(scaled(1.), 0),
        ]));
        assert!(triangulate_expolygon_3d(&two, 0., false).is_empty());
        // A zero-area (collinear) triangle tiles to nothing measurable.
        let flat = ExPolygon::from_contour(Polygon::from_points(vec![
            Point::new(0, 0),
            Point::new(scaled(1.), 0),
            Point::new(scaled(2.), 0),
        ]));
        assert!(soup_area(&triangulate_expolygon_3d(&flat, 0., false)) < 1e-12);
    }

    /// The slot keeps `PrintObject: Debug` working without leaking the whole
    /// forest into the output.
    #[test]
    fn the_lightning_slot_is_debug_but_terse() {
        let slot = LightningGeneratorSlot::default();
        assert_eq!(format!("{slot:?}"), "LightningGeneratorSlot(None)");
        let _: BoundingBox = BoundingBox::new();
    }
}
