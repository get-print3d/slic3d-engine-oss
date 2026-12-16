//! Port of libslic3r/Arachne/utils/PolylineStitcher.{hpp,cpp}
//! (OrcaSlicer v2.3.2).
//!
//! Upstream is a class template `PolylineStitcher<Paths, Path, Junction>` with
//! explicit specialisations of `canReverse`, `canConnect` and `isOdd` for
//! `<VariableWidthLines, ExtrusionLine, ExtrusionJunction>` and for
//! `<Polygons, Polygon, Point>`. Here those three specialisations become methods
//! on the [`StitchPath`] trait, implemented for `ExtrusionLine` and `Polygon`.

use crate::libslic3r::{scaled, CoordT};
use crate::point::Point;
use crate::polygon::Polygon;

use super::extrusion_line::ExtrusionLine;
use super::sparse_grid::SparseGrid;

/// The operations `PolylineStitcher` needs from a path, including the three
/// upstream template specialisation points.
pub trait StitchPath: Clone {
    fn stitch_len(&self) -> usize;
    fn stitch_point(&self, idx: usize) -> Point;
    fn stitch_reverse(&mut self);
    /// `Path::polylineLength()`.
    fn stitch_polyline_length(&self) -> i64;
    /// `PolylineStitcher::isOdd(line)`.
    fn stitch_is_odd(&self) -> bool;
    /// `PolylineStitcher::canReverse(ppi)`, evaluated on the path the index
    /// points into.
    fn stitch_can_reverse(&self) -> bool;
    /// `PolylineStitcher::canConnect(a, b)`.
    fn stitch_can_connect(&self, other: &Self) -> bool;
    /// `chain.insert(chain.end(), other.begin() + start, other.end())`.
    fn stitch_append_forward(&mut self, other: &Self, start: usize);
    /// `chain.insert(chain.end(), other.rbegin() + skip, other.rend())`.
    fn stitch_append_backward(&mut self, other: &Self, start: usize);
}

impl StitchPath for ExtrusionLine {
    fn stitch_len(&self) -> usize {
        self.junctions.len()
    }
    fn stitch_point(&self, idx: usize) -> Point {
        self.junctions[idx].p
    }
    fn stitch_reverse(&mut self) {
        self.junctions.reverse();
    }
    fn stitch_polyline_length(&self) -> i64 {
        self.polyline_length()
    }
    fn stitch_is_odd(&self) -> bool {
        self.is_odd
    }
    fn stitch_can_reverse(&self) -> bool {
        self.is_odd
    }
    fn stitch_can_connect(&self, other: &Self) -> bool {
        self.is_odd == other.is_odd
    }
    fn stitch_append_forward(&mut self, other: &Self, start: usize) {
        self.junctions.extend_from_slice(&other.junctions[start..]);
    }
    fn stitch_append_backward(&mut self, other: &Self, start: usize) {
        for idx in (0..=start).rev() {
            self.junctions.push(other.junctions[idx]);
        }
    }
}

impl StitchPath for Polygon {
    fn stitch_len(&self) -> usize {
        self.points.len()
    }
    fn stitch_point(&self, idx: usize) -> Point {
        self.points[idx]
    }
    fn stitch_reverse(&mut self) {
        self.points.reverse();
    }
    fn stitch_polyline_length(&self) -> i64 {
        let mut len = 0i64;
        for w in self.points.windows(2) {
            len += (w[1] - w[0]).norm() as i64;
        }
        len
    }
    fn stitch_is_odd(&self) -> bool {
        false
    }
    fn stitch_can_reverse(&self) -> bool {
        true
    }
    fn stitch_can_connect(&self, _other: &Self) -> bool {
        true
    }
    fn stitch_append_forward(&mut self, other: &Self, start: usize) {
        self.points.extend_from_slice(&other.points[start..]);
    }
    fn stitch_append_backward(&mut self, other: &Self, start: usize) {
        for idx in (0..=start).rev() {
            self.points.push(other.points[idx]);
        }
    }
}

/// The index of one endpoint of one input line, i.e. upstream's
/// `PathsPointIndex<Paths>` restricted to the two endpoints it stores.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct EndPointIndex {
    poly_idx: usize,
    point_idx: usize,
}

/// `PolylineStitcher::stitch(lines, result_lines, result_polygons,
/// max_stitch_distance, snap_distance)`.
///
/// Stitches `lines` into longer polylines (appended to `result_lines`) and, when
/// a chain closes on itself, into polygons (appended to `result_polygons`).
/// Chains shorter than `3 * max_stitch_distance` are never closed into polygons,
/// to keep small segments from accidentally becoming a polygon.
pub fn stitch<P: StitchPath>(
    lines: &[P],
    result_lines: &mut Vec<P>,
    result_polygons: &mut Vec<P>,
    max_stitch_distance: CoordT,
    snap_distance: CoordT,
) {
    if lines.is_empty() {
        return;
    }

    let mut grid: SparseGrid<EndPointIndex> = SparseGrid::new(max_stitch_distance);
    for (line_idx, line) in lines.iter().enumerate() {
        let n = line.stitch_len();
        grid.insert(
            line.stitch_point(0),
            EndPointIndex {
                poly_idx: line_idx,
                point_idx: 0,
            },
        );
        grid.insert(
            line.stitch_point(n - 1),
            EndPointIndex {
                poly_idx: line_idx,
                point_idx: n - 1,
            },
        );
    }

    let mut processed = vec![false; lines.len()];

    for line_idx in 0..lines.len() {
        if processed[line_idx] {
            continue;
        }
        processed[line_idx] = true;
        let line = &lines[line_idx];
        let mut should_close = line.stitch_is_odd();

        let mut chain = line.clone();
        let mut closest_is_closing_polygon = false;
        // NOTE: the implementation only works for this order; the chain is only
        // re-reversed when it is closed.
        for go_in_reverse_direction in [false, true] {
            if go_in_reverse_direction {
                // Try extending the chain in the other direction.
                chain.stitch_reverse();
            }
            let mut chain_length = chain.stitch_polyline_length();

            loop {
                let from = chain.stitch_point(chain.stitch_len() - 1);
                let chain_front = chain.stitch_point(0);
                let chain_size = chain.stitch_len();

                let mut closest: Option<EndPointIndex> = None;
                let mut closest_distance = CoordT::MAX;
                grid.process_nearby(from, max_stitch_distance, |nearby| {
                    let nearby_p = lines[nearby.poly_idx].stitch_point(nearby.point_idx);
                    let mut is_closing_segment = false;
                    let mut dist = (nearby_p - from).norm() as CoordT;
                    if dist > max_stitch_distance {
                        return true; // keep looking
                    }
                    if squared_norm(nearby_p - chain_front) < snap_distance * snap_distance {
                        if chain_length + dist < 3 * max_stitch_distance || chain_size <= 2 {
                            // Prevent closing a small polygon, it might still be
                            // able to continue into a larger polyline; and never
                            // make a 2-vertex polygon.
                            return true; // look for a better next line
                        }
                        is_closing_segment = true;
                        if !should_close {
                            // Prefer continuing the polyline over closing a
                            // polygon; avoids closed zigzags being printed
                            // separately. Keep looking in case the closing
                            // segment is also the closest.
                            dist += scaled(0.01);
                        } else {
                            // Prefer closing the polygon if it is 100% even
                            // lines. Used to create closed contours.
                            dist -= scaled(0.01);
                        }
                    } else if processed[nearby.poly_idx] {
                        // Already moved to output.
                        return true; // keep looking for a connection
                    }
                    let mut nearby_would_be_reversed = nearby.point_idx != 0;
                    // Flip when searching in the reverse direction.
                    nearby_would_be_reversed = nearby_would_be_reversed != go_in_reverse_direction;
                    if !lines[nearby.poly_idx].stitch_can_reverse() && nearby_would_be_reversed {
                        // Connecting the segment would reverse the polygon
                        // direction.
                        return true;
                    }
                    if !chain.stitch_can_connect(&lines[nearby.poly_idx]) {
                        return true;
                    }
                    if dist < closest_distance {
                        closest_distance = dist;
                        closest = Some(*nearby);
                        closest_is_closing_polygon = is_closing_segment;
                    }
                    if dist < snap_distance {
                        // Good enough next line; stop looking for alternatives.
                        return false;
                    }
                    true
                });

                let closest = match closest {
                    // We couldn't find any next line, or we closed the polygon.
                    None => break,
                    Some(_) if closest_is_closing_polygon => break,
                    Some(c) => c,
                };

                let closest_p = lines[closest.poly_idx].stitch_point(closest.point_idx);
                let segment_dist = (from - closest_p).norm() as CoordT;
                debug_assert!(segment_dist <= max_stitch_distance + scaled(0.01));
                let old_size = chain.stitch_len();
                let other = &lines[closest.poly_idx];
                if closest.point_idx == 0 {
                    let start_pos = usize::from(segment_dist < snap_distance);
                    chain.stitch_append_forward(other, start_pos);
                } else {
                    let n = other.stitch_len();
                    let start_pos = if segment_dist < snap_distance {
                        n - 2
                    } else {
                        n - 1
                    };
                    chain.stitch_append_backward(other, start_pos);
                }
                for i in old_size..chain.stitch_len() {
                    chain_length += (chain.stitch_point(i) - chain.stitch_point(i - 1)).norm() as i64;
                }
                // If we connect an even to an odd line, we should no longer try
                // to close it.
                should_close &= !lines[closest.poly_idx].stitch_is_odd();
                debug_assert!(!processed[closest.poly_idx]);
                processed[closest.poly_idx] = true;
            }

            if closest_is_closing_polygon {
                if go_in_reverse_direction {
                    // Re-reverse the chain to retain the original direction.
                    // NOTE: upstream is not sure this can ever be reached, since
                    // a polygon that can be closed should already close in the
                    // forward direction.
                    chain.stitch_reverse();
                }
                break; // don't consider the reverse direction
            }
        }
        if closest_is_closing_polygon {
            result_polygons.push(chain);
        } else {
            if !lines[line_idx].stitch_can_reverse() {
                // closest_is_closing_polygon is false, so we went through the
                // second iteration of the for loop where go_in_reverse_direction
                // is true; the polyline isn't allowed to be reversed, so
                // re-reverse it.
                chain.stitch_reverse();
            }
            result_lines.push(chain);
        }
    }
}

/// The default `max_stitch_distance` / `snap_distance` of
/// `PolylineStitcher::stitch`.
pub fn stitch_default<P: StitchPath>(lines: &[P], result_lines: &mut Vec<P>, result_polygons: &mut Vec<P>) {
    stitch(lines, result_lines, result_polygons, scaled(0.1), scaled(0.01));
}

#[inline]
fn squared_norm(p: Point) -> i64 {
    p.x * p.x + p.y * p.y
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::arachne::extrusion_junction::ExtrusionJunction;
    use crate::libslic3r::scaled;

    fn line(pts: &[(f64, f64)], is_odd: bool) -> ExtrusionLine {
        let mut l = ExtrusionLine::new(0, is_odd);
        l.junctions = pts
            .iter()
            .map(|(x, y)| ExtrusionJunction::new(Point::new_scale(*x, *y), scaled(0.45), 0))
            .collect();
        l
    }

    #[test]
    fn four_even_segments_close_into_a_polygon() {
        let lines = vec![
            line(&[(0., 0.), (10., 0.)], false),
            line(&[(10., 0.), (10., 10.)], false),
            line(&[(10., 10.), (0., 10.)], false),
            line(&[(0., 10.), (0., 0.)], false),
        ];
        let mut polylines = Vec::new();
        let mut polygons = Vec::new();
        stitch(&lines, &mut polylines, &mut polygons, scaled(0.45), scaled(0.01));
        assert_eq!(polygons.len(), 1);
        assert!(polylines.is_empty());
        assert_eq!(polygons[0].junctions.len(), 5);
    }

    #[test]
    fn an_open_chain_stays_a_polyline() {
        let lines = vec![
            line(&[(0., 0.), (10., 0.)], false),
            line(&[(10., 0.), (10., 10.)], false),
        ];
        let mut polylines = Vec::new();
        let mut polygons = Vec::new();
        stitch(&lines, &mut polylines, &mut polygons, scaled(0.45), scaled(0.01));
        assert!(polygons.is_empty());
        assert_eq!(polylines.len(), 1);
        assert_eq!(polylines[0].junctions.len(), 3);
    }

    #[test]
    fn odd_and_even_lines_are_never_connected() {
        let lines = vec![
            line(&[(0., 0.), (10., 0.)], false),
            line(&[(10., 0.), (10., 10.)], true),
        ];
        let mut polylines = Vec::new();
        let mut polygons = Vec::new();
        stitch(&lines, &mut polylines, &mut polygons, scaled(0.45), scaled(0.01));
        assert!(polygons.is_empty());
        assert_eq!(polylines.len(), 2);
    }
}
