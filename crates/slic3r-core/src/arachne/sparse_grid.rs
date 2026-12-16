//! Port of libslic3r/Arachne/utils/SquareGrid.{hpp,cpp}, SparseGrid.hpp,
//! SparsePointGrid.hpp and SparseLineGrid.hpp (OrcaSlicer v2.3.2).
//!
//! Upstream parametrises the grids on a `Locator` functor that extracts the
//! point (or the segment) from the stored element. Here the caller passes the
//! location explicitly to `insert` / `insert_line`, which is the same thing
//! without the extra type parameter.
//!
//! Behavioural difference to note: upstream stores the buckets in a
//! `std::unordered_multimap<GridPoint, Elem>`, whose equal_range order is
//! unspecified; this port keeps a `Vec` per cell, so elements inside one cell
//! are visited in insertion order. `processNearby` in both cases visits cells in
//! ascending (y, x) order, so the only difference is the tie-break between two
//! candidates at exactly the same distance inside one cell.

use std::collections::HashMap;

use crate::libslic3r::CoordT;
use crate::point::Point;

/// `SquareGrid::GridPoint`.
pub type GridPoint = (CoordT, CoordT);

/// `SquareGrid`: coordinate arithmetic on a conceptually infinite square grid.
#[derive(Clone, Copy, Debug)]
pub struct SquareGrid {
    cell_size: CoordT,
}

impl SquareGrid {
    pub fn new(cell_size: CoordT) -> Self {
        debug_assert!(cell_size > 0);
        SquareGrid { cell_size }
    }

    #[inline]
    pub fn cell_size(&self) -> CoordT {
        self.cell_size
    }

    /// `SquareGrid::toGridCoord`.
    ///
    /// Upstream quirk kept: this truncates rather than floors, which makes the
    /// cells with grid coordinate 0 twice as large as the rest. Upstream notes
    /// that this is harmless for correctness and only changes the running time
    /// slightly.
    #[inline]
    pub fn to_grid_coord(&self, coord: i64) -> CoordT {
        coord / self.cell_size
    }

    /// `SquareGrid::toGridPoint`.
    #[inline]
    pub fn to_grid_point(&self, point: Point) -> GridPoint {
        (self.to_grid_coord(point.x), self.to_grid_coord(point.y))
    }

    /// `SquareGrid::toLowerCoord`.
    #[inline]
    pub fn to_lower_coord(&self, grid_coord: CoordT) -> CoordT {
        grid_coord * self.cell_size
    }

    /// `SquareGrid::nonzeroSign`: the sign of `z`, with 0 counting as positive.
    #[inline]
    fn nonzero_sign(z: CoordT) -> CoordT {
        CoordT::from(z >= 0) - CoordT::from(z < 0)
    }

    /// `SquareGrid::processLineCells(line, process_cell_func)`.
    ///
    /// Walks a "fat" line: for each row of Y it marks the inclusive range of X
    /// cells crossed, so more cells are visited than a strict one-cell-wide
    /// path. Returns false as soon as `process_cell_func` returns false.
    pub fn process_line_cells<F>(&self, line: (Point, Point), mut process_cell_func: F) -> bool
    where
        F: FnMut(GridPoint) -> bool,
    {
        let (mut start, mut end) = line;
        if end.x < start.x {
            // Make sure X increases between start and end.
            std::mem::swap(&mut start, &mut end);
        }

        let start_cell = self.to_grid_point(start);
        let end_cell = self.to_grid_point(end);
        let y_diff = end.y - start.y;
        let y_dir = Self::nonzero_sign(y_diff);

        let mut x_cell_start = start_cell.0;
        let mut cell_y = start_cell.1;
        while cell_y * y_dir <= end_cell.1 * y_dir {
            // Nearest y coordinate of the cells in the next row.
            let nearest_next_y = self.to_lower_coord(
                cell_y
                    + if Self::nonzero_sign(cell_y) == y_dir || cell_y == 0 {
                        y_dir
                    } else {
                        0
                    },
            );
            let x_cell_end = if y_diff == 0 {
                end_cell.0
            } else {
                let area = (end.x - start.x) * (nearest_next_y - start.y);
                // The x coordinate corresponding to nearest_next_y.
                let corresponding_x = start.x + area / y_diff;
                let mut x_cell_end = self.to_grid_coord(
                    corresponding_x + CoordT::from(corresponding_x < 0 && (area % y_diff) != 0),
                );
                if x_cell_end < start_cell.0 {
                    // Process at least one cell.
                    x_cell_end = x_cell_start;
                }
                x_cell_end
            };

            let mut cell_x = x_cell_start;
            while cell_x <= x_cell_end {
                let grid_loc = (cell_x, cell_y);
                if !process_cell_func(grid_loc) {
                    return false;
                }
                if grid_loc == end_cell {
                    return true;
                }
                cell_x += 1;
            }
            // Upstream TODO kept: this causes at least a one cell overlap per
            // row, which includes extra cells when crossing exactly on the
            // corners.
            x_cell_start = x_cell_end;
            cell_y += y_dir;
        }
        debug_assert!(false, "We should have returned already before here!");
        false
    }

    /// `SquareGrid::processNearby(query_pt, radius, process_func)`.
    pub fn process_nearby<F>(&self, query_pt: Point, radius: CoordT, mut process_func: F) -> bool
    where
        F: FnMut(GridPoint) -> bool,
    {
        let min_loc = Point::new(query_pt.x - radius, query_pt.y - radius);
        let max_loc = Point::new(query_pt.x + radius, query_pt.y + radius);

        let min_grid = self.to_grid_point(min_loc);
        let max_grid = self.to_grid_point(max_loc);

        let mut grid_y = min_grid.1;
        while grid_y <= max_grid.1 {
            let mut grid_x = min_grid.0;
            while grid_x <= max_grid.0 {
                if !process_func((grid_x, grid_y)) {
                    return false;
                }
                grid_x += 1;
            }
            grid_y += 1;
        }
        true
    }
}

/// `SparseGrid<ElemT>`: a square grid with a bucket of elements per cell.
#[derive(Clone, Debug)]
pub struct SparseGrid<T> {
    grid: SquareGrid,
    cells: HashMap<GridPoint, Vec<T>>,
}

impl<T: Clone> SparseGrid<T> {
    pub fn new(cell_size: CoordT) -> Self {
        SparseGrid {
            grid: SquareGrid::new(cell_size),
            cells: HashMap::new(),
        }
    }

    #[inline]
    pub fn square_grid(&self) -> &SquareGrid {
        &self.grid
    }

    /// `SparsePointGrid::insert(elem)` with the location supplied by the caller.
    pub fn insert(&mut self, loc: Point, elem: T) {
        let grid_loc = self.grid.to_grid_point(loc);
        self.cells.entry(grid_loc).or_default().push(elem);
    }

    /// `SparseLineGrid::insert(elem)`: insert into every cell the segment
    /// crosses.
    pub fn insert_line(&mut self, a: Point, b: Point, elem: T) {
        let mut locs: Vec<GridPoint> = Vec::new();
        self.grid.process_line_cells((a, b), |grid_loc| {
            locs.push(grid_loc);
            true
        });
        for loc in locs {
            self.cells.entry(loc).or_default().push(elem.clone());
        }
    }

    /// `SparseGrid::processNearby(query_pt, radius, process_func)`.
    pub fn process_nearby<F>(&self, query_pt: Point, radius: CoordT, mut process_func: F) -> bool
    where
        F: FnMut(&T) -> bool,
    {
        self.grid.process_nearby(query_pt, radius, |grid_pt| {
            if let Some(bucket) = self.cells.get(&grid_pt) {
                for elem in bucket {
                    if !process_func(elem) {
                        return false;
                    }
                }
            }
            true
        })
    }

    /// `SparseGrid::getNearby(query_pt, radius)`.
    pub fn get_nearby(&self, query_pt: Point, radius: CoordT) -> Vec<T> {
        let mut ret = Vec::new();
        self.process_nearby(query_pt, radius, |elem| {
            ret.push(elem.clone());
            true
        });
        ret
    }

    /// Iterate over every stored element together with its cell, mirroring
    /// upstream's `for (const std::pair<GridPoint, Elem> &pair : grid)`.
    pub fn iter(&self) -> impl Iterator<Item = (GridPoint, &T)> {
        self.cells
            .iter()
            .flat_map(|(k, v)| v.iter().map(move |e| (*k, e)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::libslic3r::scaled;

    #[test]
    fn grid_coord_truncates_towards_zero() {
        let g = SquareGrid::new(100);
        assert_eq!(g.to_grid_coord(250), 2);
        // Upstream quirk: -250 / 100 == -2 in C++ (and Rust), not -3, which is
        // what makes cell 0 twice as wide.
        assert_eq!(g.to_grid_coord(-250), -2);
        assert_eq!(g.to_grid_coord(-50), 0);
        assert_eq!(g.to_grid_coord(50), 0);
    }

    #[test]
    fn nearby_lookup_finds_points_within_radius() {
        let mut grid: SparseGrid<usize> = SparseGrid::new(scaled(1.0));
        grid.insert(Point::new_scale(0., 0.), 0);
        grid.insert(Point::new_scale(0.5, 0.5), 1);
        grid.insert(Point::new_scale(10., 10.), 2);
        let near = grid.get_nearby(Point::new_scale(0., 0.), scaled(1.0));
        assert!(near.contains(&0));
        assert!(near.contains(&1));
        assert!(!near.contains(&2));
    }

    #[test]
    fn line_insertion_covers_every_crossed_cell() {
        let mut grid: SparseGrid<usize> = SparseGrid::new(scaled(1.0));
        grid.insert_line(Point::new_scale(0., 0.), Point::new_scale(5., 5.), 7);
        // Every cell along the diagonal must find the segment.
        for i in 0..5 {
            let q = Point::new_scale(i as f64 + 0.5, i as f64 + 0.5);
            assert!(grid.get_nearby(q, 1).contains(&7), "missing at {i}");
        }
    }

    #[test]
    fn horizontal_and_vertical_lines_terminate() {
        let mut grid: SparseGrid<u8> = SparseGrid::new(scaled(1.0));
        grid.insert_line(Point::new_scale(0., 0.), Point::new_scale(5., 0.), 1);
        grid.insert_line(Point::new_scale(0., 0.), Point::new_scale(0., 5.), 2);
        grid.insert_line(Point::new_scale(5., 5.), Point::new_scale(0., 0.), 3);
        assert!(grid.get_nearby(Point::new_scale(2.5, 0.), 1).contains(&1));
        assert!(grid.get_nearby(Point::new_scale(0., 2.5), 1).contains(&2));
        assert!(grid.get_nearby(Point::new_scale(2.5, 2.5), 1).contains(&3));
    }
}
