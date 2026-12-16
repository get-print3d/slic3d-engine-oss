//! Port of libslic3r/Fill/Lightning/DistanceField.{hpp,cpp} (OrcaSlicer
//! v2.3.2).
//!
//! The 2D field of locations that still need to be supported by a lightning
//! branch. It is seeded by sampling the layer's overhang on a regular grid, and
//! [`DistanceField::update`] erases the samples a newly grown branch now
//! supports.
//!
//! # Parallelism
//!
//! Upstream computes the per-sample distance to the source expolygon boundary
//! under `tbb::parallel_for` into a pre-sized vector. That is a `rayon`
//! `par_iter` here, writing into the same pre-sized slice, so the result is
//! order independent.

use rayon::prelude::*;

use crate::bounding_box::BoundingBox;
use crate::clipper_utils::{offset2_ex, union_ex, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT};
use crate::expolygon::ExPolygon;
use crate::libslic3r::CoordT;
use crate::line::line_alg;
use crate::point::Point;
use crate::polygon::{get_extents_polygons, Polygons};

use super::super::fill_rectilinear::sample_grid_pattern;

/// `constexpr coord_t radius_per_cell_size = 6;` — the cell size should be small
/// compared to the radius, but not so small as to be inefficient.
const RADIUS_PER_CELL_SIZE: CoordT = 6;

/// `PointHash::operator()`.
#[inline]
fn point_hash(pt: Point) -> u64 {
    // `size_t((89 * 31 + int64_t(pt.x())) * 31 + pt.y())`, evaluated with the
    // same wrapping arithmetic a 64-bit `size_t` gives.
    ((89i64.wrapping_mul(31).wrapping_add(pt.x)).wrapping_mul(31)).wrapping_add(pt.y) as u64
}

/// `DistanceField::UnsupportedCell`: a small discrete area of infill that needs
/// to be supported.
#[derive(Debug, Clone, Copy, Default)]
struct UnsupportedCell {
    /// The position of the center of this cell.
    loc: Point,
    /// How far this cell is removed from the `current_outline` polygon, the edge
    /// of the infill area.
    dist_to_boundary: CoordT,
}

/// `DistanceField::UnsupportedPointsGrid`.
#[derive(Debug, Clone, Default)]
struct UnsupportedPointsGrid {
    size: usize,
    grid_range: BoundingBox,
    grid_size: Point,
    data: Vec<usize>,
    data_erased: Vec<bool>,
}

impl UnsupportedPointsGrid {
    fn initialize(&mut self, unsupported_points: &[UnsupportedCell], cell_size: CoordT, bbox_min: Point) {
        if unsupported_points.is_empty() {
            return;
        }
        let map = |p: Point| to_grid_point(p, cell_size, bbox_min);

        let mut unsupported_points_bbox = BoundingBox::default();
        for cell in unsupported_points {
            unsupported_points_bbox.merge(cell.loc);
        }

        self.size = unsupported_points.len();
        self.grid_range =
            BoundingBox::from_min_max(map(unsupported_points_bbox.min), map(unsupported_points_bbox.max));
        self.grid_size = self.grid_range.size() + Point::new(1, 1);

        let n = (self.grid_size.y * self.grid_size.x) as usize;
        self.data = vec![usize::MAX; n];
        self.data_erased = vec![true; n];

        for (cell_idx, cell) in unsupported_points.iter().enumerate() {
            let flat_idx = self.map_to_flat_array(map(cell.loc));
            debug_assert_eq!(self.data[flat_idx], usize::MAX);
            self.data[flat_idx] = cell_idx;
            self.data_erased[flat_idx] = false;
        }
    }

    #[inline]
    fn size(&self) -> usize {
        self.size
    }

    fn find_cell_idx(&self, grid_addr: Point) -> usize {
        if !self.grid_range.contains(grid_addr) {
            return usize::MAX;
        }
        let flat_idx = self.map_to_flat_array(grid_addr);
        if !self.data_erased[flat_idx] {
            debug_assert_ne!(self.data[flat_idx], usize::MAX);
            self.data[flat_idx]
        } else {
            usize::MAX
        }
    }

    fn mark_erased(&mut self, grid_addr: Point) {
        debug_assert!(self.grid_range.contains(grid_addr));
        if !self.grid_range.contains(grid_addr) {
            return;
        }
        let flat_idx = self.map_to_flat_array(grid_addr);
        debug_assert!(!self.data_erased[flat_idx] && self.data[flat_idx] != usize::MAX);
        debug_assert_ne!(self.size, 0);
        self.data_erased[flat_idx] = true;
        self.size -= 1;
    }

    #[inline]
    fn map_to_flat_array(&self, loc: Point) -> usize {
        let offset_loc = loc - self.grid_range.min;
        debug_assert!(offset_loc.x >= 0 && offset_loc.y >= 0);
        (self.grid_size.x * offset_loc.y + offset_loc.x) as usize
    }
}

/// `DistanceField::to_grid_point(point)`.
#[inline]
fn to_grid_point(point: Point, cell_size: CoordT, bbox_min: Point) -> Point {
    // `(point - m_unsupported_points_bbox.min) / m_cell_size`: Eigen's integer
    // division truncates towards zero, component-wise.
    let d = point - bbox_min;
    Point::new(d.x / cell_size, d.y / cell_size)
}

/// `DistanceField::from_grid_point(point)`.
#[inline]
fn from_grid_point(point: Point, cell_size: CoordT, bbox_min: Point) -> Point {
    Point::new(point.x * cell_size + bbox_min.x, point.y * cell_size + bbox_min.y)
}

/// `Slic3r::FillLightning::DistanceField`.
#[derive(Debug, Clone)]
pub struct DistanceField {
    /// Spacing between grid points to consider supporting.
    cell_size: CoordT,
    /// The radius of the area of the layer above supported by a point on a
    /// branch of a tree.
    supporting_radius: CoordT,
    supporting_radius2: i64,
    unsupported_points: Vec<UnsupportedCell>,
    unsupported_points_erased: Vec<bool>,
    /// Bounding box of all points in `unsupported_points`, used for mapping
    /// signed integers to positive ones.
    unsupported_points_bbox: BoundingBox,
    unsupported_points_grid: UnsupportedPointsGrid,
}

impl DistanceField {
    /// `DistanceField(radius, current_outline, current_outlines_bbox, current_overhang)`.
    ///
    /// `current_outline` is unused upstream too (only the bounding box is), so it
    /// is not taken here.
    pub fn new(radius: CoordT, current_outlines_bbox: &BoundingBox, current_overhang: &Polygons) -> Self {
        let cell_size = radius / RADIUS_PER_CELL_SIZE;
        let mut field = DistanceField {
            cell_size,
            supporting_radius: radius,
            supporting_radius2: radius * radius,
            unsupported_points: Vec::new(),
            unsupported_points_erased: Vec::new(),
            unsupported_points_bbox: *current_outlines_bbox,
            unsupported_points_grid: UnsupportedPointsGrid::default(),
        };

        // Sample the source polygons with a regular grid sampling pattern.
        let overhang_bbox = get_extents_polygons(current_overhang);
        // Remove the dangling lines which make `sample_grid_pattern` crash (they
        // fail its OUTER_LOW assertions).
        let expolys: Vec<ExPolygon> = if cell_size > 0 {
            offset2_ex(
                &union_ex(current_overhang),
                -(cell_size as f32) / 2.0,
                (cell_size as f32) / 2.0,
                DEFAULT_JOIN_TYPE,
                DEFAULT_MITER_LIMIT,
            )
        } else {
            Vec::new()
        };
        for expoly in &expolys {
            let sampled_points = sample_grid_pattern(expoly, cell_size, &overhang_bbox);
            let prev_size = field.unsupported_points.len();
            field
                .unsupported_points
                .resize(prev_size + sampled_points.len(), UnsupportedCell::default());
            field.unsupported_points[prev_size..]
                .par_iter_mut()
                .zip(sampled_points.par_iter())
                .for_each(|(out, &sp)| {
                    // Find the squared distance to the source expolygon boundary.
                    let mut d2 = f64::MAX;
                    for icontour in 0..=expoly.holes.len() {
                        let contour = if icontour == 0 {
                            &expoly.contour
                        } else {
                            &expoly.holes[icontour - 1]
                        };
                        if contour.points.len() > 2 {
                            let mut prev = *contour.points.last().expect("size > 2");
                            for &p2 in &contour.points {
                                d2 = d2.min(line_alg::distance_to_squared(prev, p2, sp));
                                prev = p2;
                            }
                        }
                    }
                    *out = UnsupportedCell {
                        loc: sp,
                        dist_to_boundary: d2.sqrt() as CoordT,
                    };
                });
        }

        // `std::stable_sort` with the two-tier comparator below.
        stable_sort_by_upstream_predicate(&mut field.unsupported_points, |a, b| {
            unsupported_cell_less(a, b, radius)
        });

        field.unsupported_points_erased = vec![false; field.unsupported_points.len()];
        field.unsupported_points_grid.initialize(
            &field.unsupported_points,
            field.cell_size,
            field.unsupported_points_bbox.min,
        );

        // Because the distance between two points is at least one axis equal to
        // `cell_size`, every cell in the grid contains exactly one point.
        debug_assert_eq!(
            field.unsupported_points.len(),
            field.unsupported_points_grid.size()
        );
        field
    }

    /// `DistanceField::tryGetNextPoint(out_unsupported_location, out_unsupported_cell_idx, start_idx)`.
    pub fn try_get_next_point(&self, start_idx: usize) -> Option<(Point, usize)> {
        for point_idx in start_idx..self.unsupported_points.len() {
            if !self.unsupported_points_erased[point_idx] {
                return Some((self.unsupported_points[point_idx].loc, point_idx));
            }
        }
        None
    }

    /// `DistanceField::update(to_node, added_leaf)`.
    pub fn update(&mut self, to_node: Point, added_leaf: Point) {
        if self.cell_size <= 0 {
            return;
        }
        let v = (added_leaf - to_node).to_vec2d();
        let l2 = v.squared_norm();
        if l2 == 0. {
            // Upstream divides by `sqrt(l2)` unconditionally; a zero-length
            // branch would give a NaN extent and no cell would be erased.
            return;
        }
        let extent = crate::point::Vec2d::new(-v.y, v.x) * (self.supporting_radius as f64 / l2.sqrt());

        let grid = {
            let diagonal = Point::new(self.supporting_radius, self.supporting_radius);
            let iextent = Point::new(extent.x as CoordT, extent.y as CoordT);
            let mut grid = BoundingBox::from_min_max(added_leaf - diagonal, added_leaf + diagonal);
            grid.merge(to_node - iextent);
            grid.merge(to_node + iextent);
            grid.merge(added_leaf - iextent);
            grid.merge(added_leaf + iextent);

            // Clip the grid by `unsupported_points_bbox`, mainly to ensure that
            // `grid.min` is non-negative.
            grid.min.x = grid.min.x.max(self.unsupported_points_bbox.min.x);
            grid.min.y = grid.min.y.max(self.unsupported_points_bbox.min.y);
            grid.max.x = grid.max.x.min(self.unsupported_points_bbox.max.x);
            grid.max.y = grid.max.y.min(self.unsupported_points_bbox.max.y);

            grid.min = to_grid_point(grid.min, self.cell_size, self.unsupported_points_bbox.min);
            grid.max = to_grid_point(grid.max, self.cell_size, self.unsupported_points_bbox.min);
            grid
        };

        let mut grid_addr_y = grid.min.y;
        while grid_addr_y <= grid.max.y {
            let mut grid_addr_x = grid.min.x;
            while grid_addr_x <= grid.max.x {
                let grid_addr = Point::new(grid_addr_x, grid_addr_y);
                let grid_loc = from_grid_point(grid_addr, self.cell_size, self.unsupported_points_bbox.min);
                grid_addr_x += 1;

                // Test inside a circle at the new leaf.
                let dl = grid_loc - added_leaf;
                if dl.x * dl.x + dl.y * dl.y > self.supporting_radius2 {
                    // Not inside a circle at the end of the new leaf. Test inside
                    // a rotated rectangle.
                    let vx = (grid_loc - to_node).to_vec2d();
                    let d = v.dot(vx);
                    if d >= 0. && d <= l2 {
                        let d = extent.dot(vx);
                        if !(-1. ..=1.).contains(&d) {
                            // Not inside a rotated rectangle.
                            continue;
                        }
                    }
                }
                // Inside a circle at the end of the new leaf, or inside a rotated
                // rectangle: remove the unsupported leaves at this grid location.
                let cell_idx = self.unsupported_points_grid.find_cell_idx(grid_addr);
                if cell_idx != usize::MAX {
                    let d = self.unsupported_points[cell_idx].loc - added_leaf;
                    if d.x * d.x + d.y * d.y <= self.supporting_radius2 {
                        self.unsupported_points_erased[cell_idx] = true;
                        self.unsupported_points_grid.mark_erased(grid_addr);
                    }
                }
            }
            grid_addr_y += 1;
        }
    }
}

/// The comparator `DistanceField`'s constructor hands to `std::stable_sort`:
/// order by the distance to the boundary when the two samples differ by more
/// than `radius`, otherwise by a hash of the location, so that samples within one
/// radius band are visited in a spatially jittered but reproducible order.
///
/// **Upstream quirk, preserved.** This predicate is *not* a strict weak
/// ordering: with `a` and `b` in the same band, `b` and `c` in the same band but
/// `a` and `c` more than `radius` apart, the three cannot be ordered
/// consistently. `std::stable_sort` on such a comparator is formally undefined
/// behaviour, and its result is whatever the standard library's merge schedule
/// happens to produce, so it is not the same across libstdc++, libc++ and MSVC
/// either. Pinned by `the_sample_comparator_is_not_a_strict_weak_ordering`.
#[inline]
fn unsupported_cell_less(a: &UnsupportedCell, b: &UnsupportedCell, radius: CoordT) -> bool {
    const PRIME_FOR_HASH: u64 = 191;
    if (b.dist_to_boundary - a.dist_to_boundary).abs() > radius {
        a.dist_to_boundary < b.dist_to_boundary
    } else {
        (point_hash(a.loc) % PRIME_FOR_HASH) < (point_hash(b.loc) % PRIME_FOR_HASH)
    }
}

/// A bottom-up stable merge sort driven by a raw `less(a, b)` predicate.
///
/// `slice::sort_by` may not be used for [`unsupported_cell_less`]: Rust's driftsort
/// detects a comparator that is not a total order and panics with "user-provided
/// comparison function does not correctly implement a total order". A merge sort
/// never compares outside a well-defined schedule, so it terminates on any
/// predicate and is stable, which is what `std::stable_sort` promises for a
/// well-behaved one. It is `O(n log n)`, unlike the insertion sort used for the
/// much shorter `polygon_sections` in `print_object::shells`.
fn stable_sort_by_upstream_predicate<T: Copy>(v: &mut [T], less: impl Fn(&T, &T) -> bool) {
    let n = v.len();
    if n < 2 {
        return;
    }
    let mut buf: Vec<T> = v.to_vec();
    let mut width = 1usize;
    while width < n {
        let mut i = 0usize;
        while i < n {
            let mid = (i + width).min(n);
            let end = (i + 2 * width).min(n);
            // Stable merge of v[i..mid] and v[mid..end] into buf[i..end]:
            // the right element is taken only when it is strictly less.
            let (mut l, mut r, mut k) = (i, mid, i);
            while l < mid && r < end {
                if less(&v[r], &v[l]) {
                    buf[k] = v[r];
                    r += 1;
                } else {
                    buf[k] = v[l];
                    l += 1;
                }
                k += 1;
            }
            while l < mid {
                buf[k] = v[l];
                l += 1;
                k += 1;
            }
            while r < end {
                buf[k] = v[r];
                r += 1;
                k += 1;
            }
            i = end;
        }
        v.copy_from_slice(&buf);
        width *= 2;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cell(dist: CoordT, x: CoordT, y: CoordT) -> UnsupportedCell {
        UnsupportedCell {
            loc: Point::new(x, y),
            dist_to_boundary: dist,
        }
    }

    /// Upstream quirk, preserved: the sample comparator is intransitive, so
    /// `std::stable_sort` on it is formally undefined behaviour. `a` and `b` are
    /// in the same radius band and so are `b` and `c`, but `a` and `c` are not,
    /// and the three orderings contradict each other.
    #[test]
    fn the_sample_comparator_is_not_a_strict_weak_ordering() {
        let radius: CoordT = 100;
        // Hash order: pick locations whose `point_hash % 191` decreases as the
        // distance grows, so the band comparison and the distance comparison
        // disagree.
        let a = cell(0, 0, 0);
        let b = cell(80, 0, 0);
        let c = cell(160, 0, 0);
        // a and b are within one radius, so they compare by hash — and their
        // hashes are equal, so neither is less than the other: "equivalent".
        assert!(!unsupported_cell_less(&a, &b, radius));
        assert!(!unsupported_cell_less(&b, &a, radius));
        // b and c are likewise "equivalent".
        assert!(!unsupported_cell_less(&b, &c, radius));
        assert!(!unsupported_cell_less(&c, &b, radius));
        // A strict weak ordering would then force a and c to be equivalent too.
        // They are not: they are 160 apart, more than the radius.
        assert!(unsupported_cell_less(&a, &c, radius));
    }

    /// The merge sort that replaces `slice::sort_by` is stable and terminates on
    /// that predicate, and it agrees with a correct sort when the predicate is a
    /// real ordering.
    #[test]
    fn the_stable_merge_sort_matches_a_correct_sort_on_a_well_behaved_predicate() {
        let mut rng: u64 = 0x1234_5678_9abc_def0;
        let mut next = move || {
            rng = rng
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (rng >> 33) as i64
        };
        for n in [0usize, 1, 2, 3, 7, 8, 15, 16, 33, 257] {
            let src: Vec<UnsupportedCell> = (0..n).map(|i| cell(next() % 1000, i as CoordT, 0)).collect();
            let mut got = src.clone();
            stable_sort_by_upstream_predicate(&mut got, |a, b| a.dist_to_boundary < b.dist_to_boundary);
            let mut want = src.clone();
            want.sort_by_key(|c| c.dist_to_boundary);
            assert_eq!(
                got.iter()
                    .map(|c| (c.dist_to_boundary, c.loc.x))
                    .collect::<Vec<_>>(),
                want.iter()
                    .map(|c| (c.dist_to_boundary, c.loc.x))
                    .collect::<Vec<_>>(),
                "n = {n}"
            );
        }
    }

    /// `PointHash::operator()` reproduced exactly.
    #[test]
    fn point_hash_matches_upstream() {
        // (89 * 31 + x) * 31 + y
        assert_eq!(point_hash(Point::new(0, 0)), (89i64 * 31 * 31) as u64);
        assert_eq!(point_hash(Point::new(1, 2)), ((89i64 * 31 + 1) * 31 + 2) as u64);
        // Negative coordinates wrap into the unsigned result, as `size_t` does.
        assert_eq!(point_hash(Point::new(-1, -2)), ((89i64 * 31 - 1) * 31 - 2) as u64);
    }
}
