//! Port of libslic3r/MarchingSquares.hpp (OrcaSlicer v2.3.2).
//!
//! Marching squares: 2D contour rings for a 2D scalar field. See
//! <https://en.wikipedia.org/wiki/Marching_squares>.
//!
//! # Where this lives
//!
//! Upstream `MarchingSquares.hpp` is a crate-root header, so by
//! `AGENTS.md` rule 1 it would map to `slic3r-core/src/marching_squares.rs`. It
//! is placed under `fill/` instead because [`super::fill_tpms_fk`] is its only
//! caller anywhere in libslic3r (the SLA rasteriser that used to use it is not
//! in scope), and because that keeps the `lib.rs` module list untouched. Moving
//! it up is a rename with no code change if a second caller ever appears.
//!
//! # The algorithm, in upstream's own words
//!
//! Square cells (tiles) carry corner tags set when the corner's value is above
//! the isovalue. The corners are labelled counter-clockwise and packed into a
//! four bit little-endian row-column bitmap `<cbda>`:
//!
//! ```text
//!            ^ u (up)         ----> column "c" direction
//!            |
//!         a ----- d
//!         |       |           |
//!    l <--|       |--> r      | increasing row "r" direction
//! (left)  |       |  (right)  \/
//!         b ----- c
//!             |
//!             \/ d (down)
//! ```
//!
//! `m_tags` packs the top-left "a" corner of each cell one bit per cell,
//! 32 per `u32`; `m_dirs` packs each cell's `<urdl>` exit directions four bits
//! per cell, 8 per `u32`. The grid has a one-cell cleared border around the
//! raster so that no line leaves it and every line closes into a ring. Rings are
//! traced by following the exit directions and clearing them as they are used;
//! the diagonal-ambiguity cases pick their exit from the direction the line
//! entered by, which is why the ring scan restarts from the *same* cell the
//! previous ring started at.
//!
//! # Parallelism
//!
//! Upstream's `_Loop<ExecutionTBB>` parallelises the three `for_each_idx` loops
//! (`m_tags`, `m_dirs`, `interpolate_rings`). Each writes one output slot per
//! index and reads only immutable state, so they become `rayon`
//! `par_iter_mut()` here and stay order independent.
//!
//! # The upstream test
//!
//! `tests/libslic3r/test_marchingsquares.cpp` exists but is unportable here: its
//! own header note says it "tests SLA/RasterToPolygons.hpp, SLA/AGGRaster.hpp,
//! and ClipperUtils.hpp at least as much as MarchingSquares.hpp", and every one
//! of its fixtures is built from `sla::RasterGrayscaleAA`, which is out of scope
//! (see the SLA row of docs/LEDGER.md). The tests below cover the same shapes -
//! a filled rectangle, two islands, an annulus, uniform and empty rasters -
//! against a synthetic raster instead.
//!
//! # Not ported
//!
//! `Grid::streamtags` / `Grid::streamdirs` (debug dumps), the `operator<<`
//! overloads, the `execute()` wrapper that passes a null policy (its only
//! difference is the loop policy), and the full `CellIt` random-access iterator —
//! its only use is `std::lower_bound` over one cell edge, which
//! [`Grid::lower_bound_on_edge`] does directly.

use rayon::prelude::*;

/// `struct Coord`: a square or point in grid or raster coordinates.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Coord {
    pub r: i64,
    pub c: i64,
}

impl Coord {
    #[inline]
    pub fn new(r: i64, c: i64) -> Self {
        Self { r, c }
    }
    /// `Coord::seq(res)`.
    #[inline]
    pub fn seq(&self, res: Coord) -> usize {
        (self.r * res.c + self.c) as usize
    }
}

impl std::ops::Add for Coord {
    type Output = Coord;
    #[inline]
    fn add(self, b: Coord) -> Coord {
        Coord {
            r: self.r + b.r,
            c: self.c + b.c,
        }
    }
}

/// `using Ring = std::vector<Coord>`: a closed ring of cell coordinates.
pub type Ring = Vec<Coord>;

/// `_RasterTraits<T>`: the raster the grid samples.
pub trait Raster {
    /// `ValueType`.
    type Value: PartialOrd + Copy;
    /// `get(raster, row, col)`.
    fn get(&self, row: i64, col: i64) -> Self::Value;
    /// `rows(raster)`.
    fn rows(&self) -> usize;
    /// `cols(raster)`.
    fn cols(&self) -> usize;
}

/// `enum class Dir : uint8_t`: which side(s) a yet-to-be-marched line will cross
/// to leave the cell.
pub mod dir {
    pub const NONE: u8 = 0b0000;
    /// Exit through the a-b edge.
    pub const LEFT: u8 = 0b0001;
    /// Exit through the b-c edge.
    pub const DOWN: u8 = 0b0010;
    /// Exit through the c-d edge.
    pub const RIGHT: u8 = 0b0100;
    pub const LEFTRIGHT: u8 = LEFT | RIGHT;
    /// Exit through the d-a edge.
    pub const UP: u8 = 0b1000;
    pub const UPDOWN: u8 = UP | DOWN;
    pub const ALL: u8 = 0b1111;
}

/// `NEXT_CCW`: maps a `<cbda>` corner-tag bitmap to the direction(s) a line will
/// exit the cell by, so that the rings circle the set tags counter-clockwise.
///
/// Upstream builds it in an immediately-invoked constexpr lambda; the same
/// expression is a `const fn` here.
const fn next_ccw() -> [u32; 16] {
    let mut map = [0u32; 16];
    let mut cbda = 0usize;
    while cbda < 16 {
        let v = cbda as u32;
        let dcba = (v & 0b0001) | ((v >> 1) & 0b0110) | ((v << 2) & 0b1000);
        let adcb = (dcba >> 1) | ((dcba << 3) & 0b1000);
        map[cbda] = !dcba & adcb;
        cbda += 1;
    }
    map
}

const NEXT_CCW: [u32; 16] = next_ccw();

/// `step(crd, d, n)`.
#[inline]
fn step(crd: &mut Coord, d: u8, n: i64) {
    match d {
        dir::LEFT => crd.c -= n,
        dir::DOWN => crd.r += n,
        dir::RIGHT => crd.c += n,
        dir::UP => crd.r -= n,
        _ => {}
    }
}

/// `template<class Rst> class Grid`.
pub struct Grid<'a, R: Raster> {
    rst: &'a R,
    window: Coord,
    rastsize: Coord,
    gridsize: Coord,
    /// The number of cells in the grid.
    gridlen: usize,
    /// Bit-packed square tags for each corner.
    tags: Vec<u32>,
    /// Bit-packed next directions for each cell.
    dirs: Vec<u32>,
}

impl<'a, R: Raster + Sync> Grid<'a, R> {
    /// `Grid(rst, window)`.
    pub fn new(rst: &'a R, window: Coord) -> Self {
        let rastsize = Coord::new(rst.rows() as i64, rst.cols() as i64);
        let gridsize = Coord::new(2 + rastsize.r / window.r, 2 + rastsize.c / window.c);
        let gridlen = (gridsize.r * gridsize.c) as usize;
        Self {
            rst,
            window,
            rastsize,
            gridsize,
            gridlen,
            // 1 bit per tag means 32 per u32.
            tags: vec![0; gridlen / 32 + 1],
            // 4 bits per cell means 32/4 = 8 per u32.
            dirs: vec![0; gridlen / 8 + 1],
        }
    }

    /// Convert a grid coordinate point into raster coordinates. The `-1` offsets
    /// account for the grid border around the raster area.
    #[inline]
    fn rastercoord(&self, crd: Coord) -> Coord {
        Coord::new((crd.r - 1) * self.window.r, (crd.c - 1) * self.window.c)
    }

    #[inline]
    fn tl(&self, crd: Coord) -> Coord {
        self.rastercoord(crd)
    }
    #[inline]
    fn bl(&self, crd: Coord) -> Coord {
        self.tl(crd) + Coord::new(self.window.r, 0)
    }
    #[inline]
    fn br(&self, crd: Coord) -> Coord {
        self.tl(crd) + Coord::new(self.window.r, self.window.c)
    }
    #[inline]
    fn tr(&self, crd: Coord) -> Coord {
        self.tl(crd) + Coord::new(0, self.window.c)
    }

    /// Test whether a raster coordinate point is within the raster area.
    #[inline]
    fn is_within(&self, crd: Coord) -> bool {
        crd.r >= 0 && crd.r < self.rastsize.r && crd.c >= 0 && crd.c < self.rastsize.c
    }

    /// `get_tags_block32(bidx, v)`.
    fn get_tags_block32(&self, bidx: usize, v: R::Value) -> u32 {
        // Position of the block in grid coordinates.
        let mut gcrd = self.coord(bidx * 32);
        // Position in raster coordinates.
        let mut rcrd = self.rastercoord(gcrd);
        let mut tags = 0u32;
        // Set a bit for each corner whose isovalue is greater than `v`.
        let mut b: u32 = 1;
        loop {
            if self.is_within(rcrd) && self.rst.get(rcrd.r, rcrd.c) > v {
                tags |= b;
            }
            gcrd.c += 1;
            rcrd.c += self.window.c;
            // If we hit the end of the row, start on the next row.
            if gcrd.c >= self.gridsize.c {
                gcrd = Coord::new(gcrd.r + 1, 0);
                rcrd = self.rastercoord(gcrd);
            }
            let (next, overflow) = b.overflowing_shl(1);
            if overflow || next == 0 {
                break;
            }
            b = next;
        }
        tags
    }

    /// `get_dirs_block8(bidx)`.
    fn get_dirs_block8(&self, bidx: usize) -> u32 {
        let gidx = bidx * 8;
        let mut dirs = 0u32;

        // Get the next 9 top-row tags at this grid index into the bottom 16 bits,
        // and the 9 bottom-row tags into the top 16 bits.
        let mut tags9 = self.get_tags9(gidx) | (self.get_tags9(gidx + self.gridsize.c as usize) << 16);
        // Skip generating dirs if the tags are all 1s or all 0s.
        if tags9 != 0 && tags9 != 0x01ff_01ff {
            let mut s = 0;
            while s < 32 {
                let tags = (tags9 & 0b11) | ((tags9 >> 14) & 0b1100);
                dirs |= NEXT_CCW[tags as usize] << s;
                tags9 >>= 1;
                s += 4;
            }
        }
        dirs
    }

    /// `get_tags9(gidx)`: the next 9 corner tags on a row.
    fn get_tags9(&self, gidx: usize) -> u32 {
        let mut tags = 0u32;
        // The tags block index and offset.
        let i = gidx / 32;
        let o = gidx % 32;

        if gidx < self.gridlen {
            tags = (self.tags[i] >> o) & 0x1ff;
            // Some of the tags are in the next tags block.
            if o > (32 - 9) && (i + 1) < self.tags.len() {
                tags |= (self.tags[i + 1] << (32 - o)) & 0x1ff;
            }
        }
        tags
    }

    /// `clr_dirs(gidx, d)`.
    fn clr_dirs(&mut self, gidx: usize, d: u8) {
        debug_assert!(gidx < self.gridlen);
        let i = gidx / 8;
        let o = gidx % 8;
        self.dirs[i] &= !((u32::from(d)) << (o * 4));
    }

    /// `get_dirs(gidx)`.
    fn get_dirs(&self, gidx: usize) -> u8 {
        debug_assert!(gidx < self.gridlen);
        let i = gidx / 8;
        let o = gidx % 8;
        ((self.dirs[i] >> (o * 4)) & 0b1111) as u8
    }

    /// `coord(i)`: a cell coordinate from a sequential grid index.
    #[inline]
    fn coord(&self, i: usize) -> Coord {
        Coord::new(i as i64 / self.gridsize.c, i as i64 % self.gridsize.c)
    }

    /// `stepidx(idx, d)`.
    #[inline]
    fn stepidx(&self, idx: usize, d: u8) -> usize {
        debug_assert!(idx < self.gridlen);
        match d {
            dir::LEFT => idx.wrapping_sub(1),
            dir::DOWN => idx.wrapping_add(self.gridsize.c as usize),
            dir::RIGHT => idx.wrapping_add(1),
            dir::UP => idx.wrapping_sub(self.gridsize.c as usize),
            _ => idx,
        }
    }

    /// `search_start_cell(gidx)`.
    fn search_start_cell(&self, gidx: usize) -> usize {
        // The dirs block index and offset.
        let mut i = gidx / 8;
        let mut o = gidx % 8;

        // Skip cells without any unvisited edges.
        while i < self.dirs.len() {
            if self.dirs[i] == 0 {
                // The whole block is clear, advance to the next one.
                i += 1;
                o = 0;
            } else {
                // The block is not clear: find the next non-zero tags in it. All
                // dirs before `gidx` are cleared, so any set bits must be at block
                // offsets >= o.
                let mut m: u32 = 0b1111u32 << (o * 4);
                while (self.dirs[i] & m) == 0 {
                    o += 1;
                    m <<= 4;
                }
                break;
            }
        }
        i * 8 + o
    }

    /// `next_dir(idx, prev)`.
    fn next_dir(&self, idx: usize, prev: u8) -> u8 {
        let next = self.get_dirs(idx);
        // Treat the ambiguous cases as two separate regions in one square. If
        // there are two possible next directions, pick based on the previous one;
        // when starting a new line (`prev == ALL`) pick the one that leads
        // "forwards" (right or down) in the search.
        match next {
            dir::LEFTRIGHT => {
                // We must be coming from up, down, or starting a new line.
                debug_assert!(prev == dir::UP || prev == dir::DOWN || prev == dir::ALL);
                if prev == dir::UP {
                    dir::LEFT
                } else {
                    dir::RIGHT
                }
            }
            dir::UPDOWN => {
                // We must be coming from left, right, or starting a new line.
                debug_assert!(prev == dir::LEFT || prev == dir::RIGHT || prev == dir::ALL);
                if prev == dir::RIGHT {
                    dir::UP
                } else {
                    dir::DOWN
                }
            }
            _ => {
                debug_assert!(
                    next == dir::NONE
                        || next == dir::LEFT
                        || next == dir::DOWN
                        || next == dir::RIGHT
                        || next == dir::UP
                );
                next
            }
        }
    }

    /// `_edge(ringvertex)` followed by `edge(ringvertex)`: the two end points of
    /// the cell edge a ring vertex sits on, in raster coordinates, plus the
    /// direction of interpolation along it.
    ///
    /// The `to` point is one step past `from` in that direction, and both are
    /// clamped to the raster exactly as upstream clamps them (`from` to
    /// `rastsize - 1`, `to` to `rastsize`).
    fn edge(&self, ringvertex: Coord) -> (Coord, Coord, u8) {
        let cell = self.coord(ringvertex.r as usize);
        let d = ringvertex.c as u8;
        let (mut from, mut to, idir) = match d {
            dir::LEFT => (self.tl(cell), self.bl(cell), dir::DOWN),
            dir::DOWN => (self.bl(cell), self.br(cell), dir::RIGHT),
            dir::RIGHT => (self.br(cell), self.tr(cell), dir::UP),
            dir::UP => (self.tr(cell), self.tl(cell), dir::LEFT),
            _ => {
                debug_assert!(false, "a ring vertex always carries a single direction");
                (Coord::default(), Coord::default(), dir::NONE)
            }
        };
        // `e.to.dir = e.from.dir; ++e.to;`
        step(&mut to, idir, 1);
        from.r = from.r.clamp(0, self.rastsize.r - 1);
        from.c = from.c.clamp(0, self.rastsize.c - 1);
        to.r = to.r.clamp(0, self.rastsize.r);
        to.c = to.c.clamp(0, self.rastsize.c);
        (from, to, idir)
    }

    /// `std::lower_bound(e.from, e.to, isoval)` over one cell edge: the first
    /// raster coordinate along the edge whose value is not less than `isoval`.
    ///
    /// `CellIt::operator-` measures the distance in the iterator's own direction,
    /// so a clamp that shortens the edge simply shortens the search range; a
    /// clamp that inverts it yields an empty range and `from` is returned, which
    /// is what `std::lower_bound` does on an empty range too.
    fn lower_bound_on_edge(&self, from: Coord, to: Coord, idir: u8, isoval: R::Value) -> Coord {
        // `to - from`, per `CellIt::operator-`.
        let n = match idir {
            dir::LEFT => from.c - to.c,
            dir::DOWN => to.r - from.r,
            dir::RIGHT => to.c - from.c,
            dir::UP => from.r - to.r,
            _ => 0,
        };
        if n <= 0 {
            return from;
        }
        let value_at = |i: i64| -> R::Value {
            let mut c = from;
            step(&mut c, idir, i);
            self.rst.get(c.r, c.c)
        };
        // Textbook lower_bound over [0, n).
        let mut lo = 0i64;
        let mut count = n;
        while count > 0 {
            let half = count / 2;
            let mid = lo + half;
            if value_at(mid) < isoval {
                lo = mid + 1;
                count -= half + 1;
            } else {
                count = half;
            }
        }
        let mut out = from;
        step(&mut out, idir, lo);
        out
    }

    /// `interpolate_edge(ecrd, isoval)`.
    fn interpolate_edge(&self, ecrd: &mut Coord, isoval: R::Value) {
        debug_assert!(ecrd.r >= 0 && (ecrd.r as usize) < self.gridlen);
        let (from, to, idir) = self.edge(*ecrd);
        *ecrd = self.lower_bound_on_edge(from, to, idir, isoval);
        // Shift the bottom and right side points "out" by one to account for the
        // raster pixel width. `idir` is the direction of interpolation along the
        // cell edge, not the next move direction.
        if idir == dir::UP {
            ecrd.r += 1;
        } else if idir == dir::LEFT {
            ecrd.c += 1;
        }
    }

    /// `Grid::tag_grid(policy, isoval)`.
    pub fn tag_grid(&mut self, isoval: R::Value)
    where
        R::Value: Send + Sync,
    {
        // Get all the tags.
        let tags: Vec<u32> = (0..self.tags.len())
            .into_par_iter()
            .map(|bidx| self.get_tags_block32(bidx, isoval))
            .collect();
        self.tags = tags;
        // Get all the dirs.
        let dirs: Vec<u32> = (0..self.dirs.len())
            .into_par_iter()
            .map(|bidx| self.get_dirs_block8(bidx))
            .collect();
        self.dirs = dirs;
    }

    /// `Grid::scan_rings()`.
    ///
    /// Each ring vertex stores the sequential cell index in `r` and the next
    /// direction in `c`; [`Grid::interpolate_rings`] turns those into raster
    /// coordinates.
    pub fn scan_rings(&mut self) -> Vec<Ring> {
        let mut rings: Vec<Ring> = Vec::new();
        let mut startidx = 0usize;
        loop {
            startidx = self.search_start_cell(startidx);
            if startidx >= self.gridlen {
                break;
            }
            let mut ring: Ring = Vec::new();

            let mut idx = startidx;
            let mut next = self.next_dir(idx, dir::ALL);
            loop {
                // We should never touch a cell with no remaining directions until
                // we get back to the start cell.
                if next == dir::NONE {
                    // Upstream asserts this cannot happen; bail out rather than
                    // spin forever if a raster ever makes it happen.
                    debug_assert!(false, "a marching-squares ring ran into a cleared cell");
                    break;
                }
                ring.push(Coord::new(idx as i64, i64::from(next)));
                self.clr_dirs(idx, next);
                idx = self.stepidx(idx, next);
                if idx >= self.gridlen {
                    debug_assert!(false, "a marching-squares ring left the grid");
                    break;
                }
                next = self.next_dir(idx, next);
                if idx == startidx {
                    break;
                }
            }
            if ring.len() > 1 {
                rings.push(ring);
            }
        }
        rings
    }

    /// `Grid::interpolate_rings(policy, rings, isov)`.
    pub fn interpolate_rings(&self, rings: &mut [Ring], isov: R::Value)
    where
        R::Value: Send + Sync,
    {
        rings.par_iter_mut().for_each(|ring| {
            for e in ring.iter_mut() {
                self.interpolate_edge(e, isov);
            }
        });
    }
}

/// `execute_with_policy(policy, raster, isoval, windowsize)`.
pub fn execute<R: Raster + Sync>(raster: &R, isoval: R::Value, mut windowsize: Coord) -> Vec<Ring>
where
    R::Value: Send + Sync,
{
    if raster.rows() == 0 || raster.cols() == 0 {
        return Vec::new();
    }

    let ratio = raster.cols() / raster.rows();

    if windowsize.r == 0 {
        windowsize.r = 2;
    }
    if windowsize.c == 0 {
        windowsize.c = std::cmp::max(2, windowsize.r * ratio as i64);
    }

    let mut grid = Grid::new(raster, windowsize);
    grid.tag_grid(isoval);
    let mut rings = grid.scan_rings();
    grid.interpolate_rings(&mut rings, isoval);
    rings
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A raster that is 1.0 inside an axis-aligned rectangle and 0.0 outside it.
    struct RectRaster {
        rows: usize,
        cols: usize,
        r0: i64,
        r1: i64,
        c0: i64,
        c1: i64,
    }

    impl Raster for RectRaster {
        type Value = f32;
        fn get(&self, row: i64, col: i64) -> f32 {
            if row >= self.r0 && row < self.r1 && col >= self.c0 && col < self.c1 {
                1.0
            } else {
                0.0
            }
        }
        fn rows(&self) -> usize {
            self.rows
        }
        fn cols(&self) -> usize {
            self.cols
        }
    }

    /// `NEXT_CCW` reproduces upstream's constexpr table.
    #[test]
    fn next_ccw_matches_the_upstream_table() {
        // Recomputed here the long way round, from the tag layout rather than the
        // bit shuffle: for each `<cbda>` bitmap, an edge from a clear corner to a
        // set corner, walking a -> b -> c -> d, is an exit.
        for cbda in 0u32..16 {
            // `<cbda>` little-endian: bit0 = a, bit1 = d, bit2 = b, bit3 = c.
            let a = cbda & 1;
            let d = (cbda >> 1) & 1;
            let b = (cbda >> 2) & 1;
            let c = (cbda >> 3) & 1;
            let mut expected = 0u32;
            // a -> b is the left edge, b -> c the down edge, c -> d the right
            // edge, d -> a the up edge.
            if a == 0 && b == 1 {
                expected |= u32::from(dir::LEFT);
            }
            if b == 0 && c == 1 {
                expected |= u32::from(dir::DOWN);
            }
            if c == 0 && d == 1 {
                expected |= u32::from(dir::RIGHT);
            }
            if d == 0 && a == 1 {
                expected |= u32::from(dir::UP);
            }
            assert_eq!(
                NEXT_CCW[cbda as usize], expected,
                "cbda = {cbda:04b}: got {:04b}, want {expected:04b}",
                NEXT_CCW[cbda as usize]
            );
        }
        // All clear and all set produce no exits.
        assert_eq!(NEXT_CCW[0], 0);
        assert_eq!(NEXT_CCW[15], 0);
    }

    /// A single filled rectangle produces exactly one ring, and it encloses the
    /// rectangle.
    #[test]
    fn a_filled_rectangle_produces_one_enclosing_ring() {
        let raster = RectRaster {
            rows: 64,
            cols: 64,
            r0: 16,
            r1: 48,
            c0: 16,
            c1: 48,
        };
        let rings = execute(&raster, 0.5f32, Coord::new(2, 2));
        assert_eq!(rings.len(), 1, "got {} rings", rings.len());
        let ring = &rings[0];
        assert!(ring.len() >= 4, "the ring has only {} vertices", ring.len());

        let rmin = ring.iter().map(|p| p.r).min().expect("non-empty");
        let rmax = ring.iter().map(|p| p.r).max().expect("non-empty");
        let cmin = ring.iter().map(|p| p.c).min().expect("non-empty");
        let cmax = ring.iter().map(|p| p.c).max().expect("non-empty");
        // The contour hugs the rectangle to within one window.
        assert!((rmin - 16).abs() <= 2, "rmin = {rmin}");
        assert!((rmax - 48).abs() <= 2, "rmax = {rmax}");
        assert!((cmin - 16).abs() <= 2, "cmin = {cmin}");
        assert!((cmax - 48).abs() <= 2, "cmax = {cmax}");
    }

    /// Two disjoint rectangles produce two rings.
    #[test]
    fn two_islands_produce_two_rings() {
        struct TwoRects;
        impl Raster for TwoRects {
            type Value = f32;
            fn get(&self, row: i64, col: i64) -> f32 {
                let in_a = (8..24).contains(&row) && (8..24).contains(&col);
                let in_b = (40..56).contains(&row) && (40..56).contains(&col);
                if in_a || in_b {
                    1.0
                } else {
                    0.0
                }
            }
            fn rows(&self) -> usize {
                64
            }
            fn cols(&self) -> usize {
                64
            }
        }
        let rings = execute(&TwoRects, 0.5f32, Coord::new(2, 2));
        assert_eq!(rings.len(), 2, "got {} rings", rings.len());
    }

    /// A rectangle with a hole produces two rings: the island and the lake.
    #[test]
    fn a_ring_shape_produces_an_outer_and_an_inner_contour() {
        struct Annulus;
        impl Raster for Annulus {
            type Value = f32;
            fn get(&self, row: i64, col: i64) -> f32 {
                let outer = (8..56).contains(&row) && (8..56).contains(&col);
                let inner = (24..40).contains(&row) && (24..40).contains(&col);
                if outer && !inner {
                    1.0
                } else {
                    0.0
                }
            }
            fn rows(&self) -> usize {
                64
            }
            fn cols(&self) -> usize {
                64
            }
        }
        let rings = execute(&Annulus, 0.5f32, Coord::new(2, 2));
        assert_eq!(rings.len(), 2, "got {} rings", rings.len());
    }

    /// An entirely empty raster has no contour at all. An entirely *full* one has
    /// exactly one: the grid keeps a cleared one-cell border around the raster,
    /// so the contour runs along the raster's own edge.
    #[test]
    fn a_uniform_raster_produces_no_rings() {
        struct Uniform(f32);
        impl Raster for Uniform {
            type Value = f32;
            fn get(&self, _row: i64, _col: i64) -> f32 {
                self.0
            }
            fn rows(&self) -> usize {
                32
            }
            fn cols(&self) -> usize {
                32
            }
        }
        assert!(execute(&Uniform(0.0), 0.5f32, Coord::new(2, 2)).is_empty());
        assert_eq!(execute(&Uniform(1.0), 0.5f32, Coord::new(2, 2)).len(), 1);
    }

    /// A zero-sized raster returns nothing rather than dividing by zero.
    #[test]
    fn an_empty_raster_returns_no_rings() {
        struct Empty;
        impl Raster for Empty {
            type Value = f32;
            fn get(&self, _row: i64, _col: i64) -> f32 {
                0.0
            }
            fn rows(&self) -> usize {
                0
            }
            fn cols(&self) -> usize {
                0
            }
        }
        assert!(execute(&Empty, 0.5f32, Coord::new(2, 2)).is_empty());
    }

    /// `Coord::seq` and the grid's `coord` round-trip.
    #[test]
    fn coord_and_seq_round_trip() {
        let res = Coord::new(7, 5);
        for r in 0..7 {
            for c in 0..5 {
                let crd = Coord::new(r, c);
                let i = crd.seq(res);
                assert_eq!(i, (r * 5 + c) as usize);
            }
        }
    }
}
