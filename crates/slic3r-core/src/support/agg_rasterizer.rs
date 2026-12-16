//! Port of the slice of Anti-Grain Geometry 2.4 that
//! `libslic3r/Support/SupportMaterial.cpp`'s `rasterize_polygons` drives
//! (OrcaSlicer v2.3.2, `deps_src/agg/`):
//!
//! * `agg_rasterizer_cells_aa.h` — `rasterizer_cells_aa<cell_aa>` (`line`,
//!   `render_hline`, `set_curr_cell`, `add_curr_cell`, `sort_cells`);
//! * `agg_rasterizer_scanline_aa.h` — `rasterizer_scanline_aa<>` with its
//!   default linear gamma and `fill_non_zero` (`move_to_d`, `line_to_d`,
//!   `close_polygon`, `add_path`, `rewind_scanlines`, `calculate_alpha`,
//!   `sweep_scanline`);
//! * `agg_rasterizer_sl_clip.h` — `rasterizer_sl_clip_int` / `ras_conv_int`
//!   with clipping never enabled (the rasterizer is default-constructed);
//! * `agg_scanline_p.h`, `agg_renderer_scanline.h`, `agg_renderer_base.h`,
//!   `agg_pixfmt_gray.h`, `agg_color_gray.h` — `scanline_p8`,
//!   `render_scanlines` with `renderer_scanline_aa_solid`, the renderer's clip
//!   to the buffer, and `pixfmt_gray8`'s `blender_gray` blend of a solid
//!   `gray8(255)`;
//! * `agg_basics.h` — `iround` (neither `AGG_FISTP` nor `AGG_QIFIST` is
//!   defined) and the `poly_subpixel_*` constants.
//!
//! Anti-Grain Geometry 2.4, Copyright (C) 2002-2005 Maxim Shemanarev
//! (<http://www.antigrain.com>). "Permission to copy, use, modify, sell and
//! distribute this software is granted provided this copyright notice appears
//! in all copies. This software is provided "as is" without express or implied
//! warranty, and with no claim as to its suitability for any purpose."
//!
//! `scanline_p8` only packs the per-pixel alpha values `sweep_scanline` emits
//! into runs and `renderer_scanline_aa_solid` unpacks them again, so those two
//! are folded into [`render_polygons_gray8`]: every pixel a sweep reaches is
//! blended exactly once with the alpha AGG computed for it. Cells within a
//! scanline are sorted by `x` with a stable sort where AGG uses its own
//! unstable `qsort_cells`; cells sharing an `x` are only ever summed, so the
//! order among them cannot change a pixel.

/// `poly_subpixel_shift` (`agg_basics.h`).
const POLY_SUBPIXEL_SHIFT: i32 = 8;
/// `poly_subpixel_scale`.
const POLY_SUBPIXEL_SCALE: i32 = 1 << POLY_SUBPIXEL_SHIFT;
/// `poly_subpixel_mask`.
const POLY_SUBPIXEL_MASK: i32 = POLY_SUBPIXEL_SCALE - 1;

/// `rasterizer_scanline_aa::aa_shift`.
const AA_SHIFT: i32 = 8;
/// `aa_mask`.
const AA_MASK: i32 = (1 << AA_SHIFT) - 1;

/// `rasterizer_cells_aa::cell_block_shift` / `cell_block_limit`: AGG stores
/// cells in blocks of 4096 and silently stops adding cells after 1024 blocks.
const CELL_BLOCK_SIZE: usize = 1 << 12;
const CELL_BLOCK_LIMIT: usize = 1024;

/// `agg::iround` without `AGG_FISTP` / `AGG_QIFIST`.
#[inline]
fn iround(v: f64) -> i32 {
    (if v < 0.0 { v - 0.5 } else { v + 0.5 }) as i32
}

/// `ras_conv_int::upscale`.
#[inline]
fn upscale(v: f64) -> i32 {
    iround(v * POLY_SUBPIXEL_SCALE as f64)
}

/// `struct cell_aa`.
#[derive(Debug, Clone, Copy)]
struct CellAa {
    x: i32,
    y: i32,
    cover: i32,
    area: i32,
}

impl CellAa {
    /// `cell_aa::initial()`.
    const INITIAL: CellAa = CellAa {
        x: i32::MAX,
        y: i32::MAX,
        cover: 0,
        area: 0,
    };

    /// `cell_aa::not_equal` (the unsigned subtraction is non-zero exactly when
    /// the coordinates differ).
    #[inline]
    fn not_equal(&self, ex: i32, ey: i32) -> bool {
        ex != self.x || ey != self.y
    }
}

/// `rasterizer_cells_aa<cell_aa>`.
struct RasterizerCellsAa {
    cells: Vec<CellAa>,
    curr_cell: CellAa,
    min_x: i32,
    min_y: i32,
    max_x: i32,
    max_y: i32,
    sorted: bool,
    /// Indices into `cells`, grouped by scanline and sorted by `x` within one.
    sorted_cells: Vec<u32>,
    /// `(start, num)` into `sorted_cells`, indexed by `y - min_y`.
    sorted_y: Vec<(u32, u32)>,
}

impl RasterizerCellsAa {
    fn new() -> Self {
        RasterizerCellsAa {
            cells: Vec::new(),
            curr_cell: CellAa::INITIAL,
            min_x: i32::MAX,
            min_y: i32::MAX,
            max_x: i32::MIN,
            max_y: i32::MIN,
            sorted: false,
            sorted_cells: Vec::new(),
            sorted_y: Vec::new(),
        }
    }

    fn reset(&mut self) {
        self.cells.clear();
        self.curr_cell = CellAa::INITIAL;
        self.sorted = false;
        self.min_x = i32::MAX;
        self.min_y = i32::MAX;
        self.max_x = i32::MIN;
        self.max_y = i32::MIN;
    }

    /// `add_curr_cell`.
    #[inline]
    fn add_curr_cell(&mut self) {
        if (self.curr_cell.area | self.curr_cell.cover) != 0 {
            if self.cells.len() & (CELL_BLOCK_SIZE - 1) == 0
                && self.cells.len() / CELL_BLOCK_SIZE >= CELL_BLOCK_LIMIT
            {
                return;
            }
            self.cells.push(self.curr_cell);
        }
    }

    /// `set_curr_cell`.
    #[inline]
    fn set_curr_cell(&mut self, x: i32, y: i32) {
        if self.curr_cell.not_equal(x, y) {
            self.add_curr_cell();
            self.curr_cell.x = x;
            self.curr_cell.y = y;
            self.curr_cell.cover = 0;
            self.curr_cell.area = 0;
        }
    }

    /// `render_hline`.
    fn render_hline(&mut self, ey: i32, x1: i32, y1: i32, x2: i32, y2: i32) {
        let mut ex1 = x1 >> POLY_SUBPIXEL_SHIFT;
        let ex2 = x2 >> POLY_SUBPIXEL_SHIFT;
        let fx1 = x1 & POLY_SUBPIXEL_MASK;
        let fx2 = x2 & POLY_SUBPIXEL_MASK;
        let mut y1 = y1;

        // Trivial case. Happens often.
        if y1 == y2 {
            self.set_curr_cell(ex2, ey);
            return;
        }

        // Everything is located in a single cell. That is easy!
        if ex1 == ex2 {
            let delta = y2 - y1;
            self.curr_cell.cover = self.curr_cell.cover.wrapping_add(delta);
            self.curr_cell.area = self.curr_cell.area.wrapping_add((fx1 + fx2) * delta);
            return;
        }

        // Ok, we'll have to render a run of adjacent cells on the same hline...
        let mut p: i32 = (POLY_SUBPIXEL_SCALE - fx1) * (y2 - y1);
        let mut first = POLY_SUBPIXEL_SCALE;
        let mut incr = 1;
        let mut dx: i64 = x2 as i64 - x1 as i64;
        if dx < 0 {
            p = fx1 * (y2 - y1);
            first = 0;
            incr = -1;
            dx = -dx;
        }

        let mut delta = (p as i64 / dx) as i32;
        let mut modulo = (p as i64 % dx) as i32;
        if modulo < 0 {
            delta -= 1;
            modulo += dx as i32;
        }

        self.curr_cell.cover = self.curr_cell.cover.wrapping_add(delta);
        self.curr_cell.area = self.curr_cell.area.wrapping_add((fx1 + first) * delta);

        ex1 += incr;
        self.set_curr_cell(ex1, ey);
        y1 += delta;

        if ex1 != ex2 {
            p = POLY_SUBPIXEL_SCALE * (y2 - y1 + delta);
            let mut lift = (p as i64 / dx) as i32;
            let mut rem = (p as i64 % dx) as i32;
            if rem < 0 {
                lift -= 1;
                rem += dx as i32;
            }
            modulo -= dx as i32;

            while ex1 != ex2 {
                delta = lift;
                modulo += rem;
                if modulo >= 0 {
                    modulo -= dx as i32;
                    delta += 1;
                }
                self.curr_cell.cover = self.curr_cell.cover.wrapping_add(delta);
                self.curr_cell.area = self.curr_cell.area.wrapping_add(POLY_SUBPIXEL_SCALE * delta);
                y1 += delta;
                ex1 += incr;
                self.set_curr_cell(ex1, ey);
            }
        }
        delta = y2 - y1;
        self.curr_cell.cover = self.curr_cell.cover.wrapping_add(delta);
        self.curr_cell.area = self
            .curr_cell
            .area
            .wrapping_add((fx2 + POLY_SUBPIXEL_SCALE - first) * delta);
    }

    /// `rasterizer_cells_aa::line`.
    fn line(&mut self, x1: i32, y1: i32, x2: i32, y2: i32) {
        const DX_LIMIT: i64 = 16384 << POLY_SUBPIXEL_SHIFT;
        let dx: i64 = x2 as i64 - x1 as i64;
        if dx >= DX_LIMIT || dx <= -DX_LIMIT {
            let cx = ((x1 as i64 + x2 as i64) >> 1) as i32;
            let cy = ((y1 as i64 + y2 as i64) >> 1) as i32;
            self.line(x1, y1, cx, cy);
            self.line(cx, cy, x2, y2);
            // Upstream quirk, preserved: this vendored copy has no `return`
            // here, so a line this long is rendered a third time in one piece
            // below. Unreachable on a support grid (16 384 pixels).
        }

        let mut dy: i64 = y2 as i64 - y1 as i64;
        let ex1 = x1 >> POLY_SUBPIXEL_SHIFT;
        let ex2 = x2 >> POLY_SUBPIXEL_SHIFT;
        let mut ey1 = y1 >> POLY_SUBPIXEL_SHIFT;
        let ey2 = y2 >> POLY_SUBPIXEL_SHIFT;
        let fy1 = y1 & POLY_SUBPIXEL_MASK;
        let fy2 = y2 & POLY_SUBPIXEL_MASK;

        if ex1 < self.min_x {
            self.min_x = ex1;
        }
        if ex1 > self.max_x {
            self.max_x = ex1;
        }
        if ey1 < self.min_y {
            self.min_y = ey1;
        }
        if ey1 > self.max_y {
            self.max_y = ey1;
        }
        if ex2 < self.min_x {
            self.min_x = ex2;
        }
        if ex2 > self.max_x {
            self.max_x = ex2;
        }
        if ey2 < self.min_y {
            self.min_y = ey2;
        }
        if ey2 > self.max_y {
            self.max_y = ey2;
        }

        self.set_curr_cell(ex1, ey1);

        // Everything is on a single hline.
        if ey1 == ey2 {
            self.render_hline(ey1, x1, fy1, x2, fy2);
            return;
        }

        // Vertical line - we have to calculate start and end cells, and then
        // the common values of the area and coverage for all cells of the line.
        // We know exactly there's only one cell, so we don't have to call
        // render_hline().
        let mut incr = 1;
        if dx == 0 {
            let ex = x1 >> POLY_SUBPIXEL_SHIFT;
            let two_fx = (x1 - (ex << POLY_SUBPIXEL_SHIFT)) << 1;
            let mut first = POLY_SUBPIXEL_SCALE;
            if dy < 0 {
                first = 0;
                incr = -1;
            }

            let mut delta = first - fy1;
            self.curr_cell.cover = self.curr_cell.cover.wrapping_add(delta);
            self.curr_cell.area = self.curr_cell.area.wrapping_add(two_fx * delta);

            ey1 += incr;
            self.set_curr_cell(ex, ey1);

            delta = first + first - POLY_SUBPIXEL_SCALE;
            let area = two_fx * delta;
            while ey1 != ey2 {
                self.curr_cell.cover = delta;
                self.curr_cell.area = area;
                ey1 += incr;
                self.set_curr_cell(ex, ey1);
            }
            delta = fy2 - POLY_SUBPIXEL_SCALE + first;
            self.curr_cell.cover = self.curr_cell.cover.wrapping_add(delta);
            self.curr_cell.area = self.curr_cell.area.wrapping_add(two_fx * delta);
            return;
        }

        // Ok, we have to render several hlines.
        let mut p: i64 = (POLY_SUBPIXEL_SCALE - fy1) as i64 * dx;
        let mut first = POLY_SUBPIXEL_SCALE;

        if dy < 0 {
            p = fy1 as i64 * dx;
            first = 0;
            incr = -1;
            dy = -dy;
        }

        let mut delta = (p / dy) as i32;
        let mut modulo = (p % dy) as i32;

        if modulo < 0 {
            delta -= 1;
            modulo += dy as i32;
        }

        let mut x_from = x1 + delta;
        self.render_hline(ey1, x1, fy1, x_from, first);

        ey1 += incr;
        self.set_curr_cell(x_from >> POLY_SUBPIXEL_SHIFT, ey1);

        if ey1 != ey2 {
            p = POLY_SUBPIXEL_SCALE as i64 * dx;
            let mut lift = (p / dy) as i32;
            let mut rem = (p % dy) as i32;

            if rem < 0 {
                lift -= 1;
                rem += dy as i32;
            }
            modulo -= dy as i32;

            while ey1 != ey2 {
                delta = lift;
                modulo += rem;
                if modulo >= 0 {
                    modulo -= dy as i32;
                    delta += 1;
                }

                let x_to = x_from + delta;
                self.render_hline(ey1, x_from, POLY_SUBPIXEL_SCALE - first, x_to, first);
                x_from = x_to;

                ey1 += incr;
                self.set_curr_cell(x_from >> POLY_SUBPIXEL_SHIFT, ey1);
            }
        }
        self.render_hline(ey1, x_from, POLY_SUBPIXEL_SCALE - first, x2, fy2);
    }

    /// `sort_cells`.
    fn sort_cells(&mut self) {
        if self.sorted {
            return; // Perform sort only the first time.
        }

        self.add_curr_cell();
        self.curr_cell.x = i32::MAX;
        self.curr_cell.y = i32::MAX;
        self.curr_cell.cover = 0;
        self.curr_cell.area = 0;

        // Upstream quirk, preserved: with no cells `m_sorted` stays false.
        if self.cells.is_empty() {
            return;
        }

        let ny = (self.max_y - self.min_y + 1) as usize;
        self.sorted_y.clear();
        self.sorted_y.resize(ny, (0, 0));
        // Create the Y-histogram (count the numbers of cells for each Y).
        for c in &self.cells {
            self.sorted_y[(c.y - self.min_y) as usize].0 += 1;
        }
        // Convert the Y-histogram into the array of starting indexes.
        let mut start = 0u32;
        for sy in self.sorted_y.iter_mut() {
            let v = sy.0;
            sy.0 = start;
            start += v;
        }
        // Fill the cell pointer array sorted by Y.
        self.sorted_cells.clear();
        self.sorted_cells.resize(self.cells.len(), 0);
        for (i, c) in self.cells.iter().enumerate() {
            let sy = &mut self.sorted_y[(c.y - self.min_y) as usize];
            self.sorted_cells[(sy.0 + sy.1) as usize] = i as u32;
            sy.1 += 1;
        }
        // Finally arrange the X-arrays.
        let cells = &self.cells;
        for &(s, n) in &self.sorted_y {
            if n != 0 {
                self.sorted_cells[s as usize..(s + n) as usize].sort_by_key(|&i| cells[i as usize].x);
            }
        }
        self.sorted = true;
    }
}

/// `rasterizer_scanline_aa<rasterizer_sl_clip_int>`, default constructed.
struct RasterizerScanlineAa {
    outline: RasterizerCellsAa,
    /// `rasterizer_sl_clip::m_x1 / m_y1`.
    clip_x1: i32,
    clip_y1: i32,
    start_x: i32,
    start_y: i32,
    /// `status_initial`, `status_move_to`, `status_line_to`, `status_closed`.
    status: u8,
    scan_y: i32,
}

const STATUS_INITIAL: u8 = 0;
const STATUS_MOVE_TO: u8 = 1;
const STATUS_LINE_TO: u8 = 2;
const STATUS_CLOSED: u8 = 3;

impl RasterizerScanlineAa {
    fn new() -> Self {
        RasterizerScanlineAa {
            outline: RasterizerCellsAa::new(),
            clip_x1: 0,
            clip_y1: 0,
            start_x: 0,
            start_y: 0,
            status: STATUS_INITIAL,
            scan_y: 0,
        }
    }

    fn reset(&mut self) {
        self.outline.reset();
        self.status = STATUS_INITIAL;
    }

    /// `rasterizer_sl_clip::line_to` with `m_clipping == false`.
    fn clipper_line_to(&mut self, x2: i32, y2: i32) {
        self.outline.line(self.clip_x1, self.clip_y1, x2, y2);
        self.clip_x1 = x2;
        self.clip_y1 = y2;
    }

    fn close_polygon(&mut self) {
        if self.status == STATUS_LINE_TO {
            self.clipper_line_to(self.start_x, self.start_y);
            self.status = STATUS_CLOSED;
        }
    }

    fn move_to_d(&mut self, x: f64, y: f64) {
        if self.outline.sorted {
            self.reset();
        }
        // m_auto_close
        self.close_polygon();
        self.start_x = upscale(x);
        self.start_y = upscale(y);
        self.clip_x1 = self.start_x;
        self.clip_y1 = self.start_y;
        self.status = STATUS_MOVE_TO;
    }

    fn line_to_d(&mut self, x: f64, y: f64) {
        self.clipper_line_to(upscale(x), upscale(y));
        self.status = STATUS_LINE_TO;
    }

    /// `add_path` over an `agg::path_storage` holding one `move_to` followed
    /// by `line_to`s.
    fn add_path(&mut self, path: &[(f64, f64)]) {
        if self.outline.sorted {
            self.reset();
        }
        for (i, &(x, y)) in path.iter().enumerate() {
            if i == 0 {
                self.move_to_d(x, y);
            } else {
                self.line_to_d(x, y);
            }
        }
    }

    fn rewind_scanlines(&mut self) -> bool {
        self.close_polygon();
        self.outline.sort_cells();
        if self.outline.cells.is_empty() {
            return false;
        }
        self.scan_y = self.outline.min_y;
        true
    }

    /// `calculate_alpha` with `fill_non_zero` and the identity gamma table.
    #[inline]
    fn calculate_alpha(area: i32) -> i32 {
        let mut cover = area >> (POLY_SUBPIXEL_SHIFT * 2 + 1 - AA_SHIFT);
        if cover < 0 {
            cover = -cover;
        }
        if cover > AA_MASK {
            cover = AA_MASK;
        }
        cover
    }

    /// `sweep_scanline`, reporting each emitted `(x, len, alpha)` run to `out`
    /// in place of a `scanline_p8`. Returns the scanline's `y`, or `None` when
    /// the sweep is exhausted.
    fn sweep_scanline(&mut self, spans: &mut Vec<(i32, i32, i32)>) -> Option<i32> {
        loop {
            if self.scan_y > self.outline.max_y {
                return None;
            }
            spans.clear();
            let (start, num) = self.outline.sorted_y[(self.scan_y - self.outline.min_y) as usize];
            let cells = &self.outline.sorted_cells[start as usize..(start + num) as usize];
            let mut idx = 0usize;
            let mut num_cells = num as usize;
            let mut cover: i32 = 0;

            while num_cells != 0 {
                let mut cur_cell = self.outline.cells[cells[idx] as usize];
                let mut x = cur_cell.x;
                let mut area = cur_cell.area;

                cover = cover.wrapping_add(cur_cell.cover);

                // Accumulate all cells with the same X.
                loop {
                    num_cells -= 1;
                    if num_cells == 0 {
                        break;
                    }
                    idx += 1;
                    cur_cell = self.outline.cells[cells[idx] as usize];
                    if cur_cell.x != x {
                        break;
                    }
                    area = area.wrapping_add(cur_cell.area);
                    cover = cover.wrapping_add(cur_cell.cover);
                }

                if area != 0 {
                    let alpha =
                        Self::calculate_alpha((cover << (POLY_SUBPIXEL_SHIFT + 1)).wrapping_sub(area));
                    if alpha != 0 {
                        spans.push((x, 1, alpha));
                    }
                    x += 1;
                }

                if num_cells != 0 && cur_cell.x > x {
                    let alpha = Self::calculate_alpha(cover << (POLY_SUBPIXEL_SHIFT + 1));
                    if alpha != 0 {
                        spans.push((x, cur_cell.x - x, alpha));
                    }
                }
            }

            if !spans.is_empty() {
                break;
            }
            self.scan_y += 1;
        }
        let y = self.scan_y;
        self.scan_y += 1;
        Some(y)
    }
}

/// `color_type::multiply` for `gray8`.
#[inline]
fn gray8_multiply(a: u8, b: u8) -> u8 {
    let t: u32 = a as u32 * b as u32 + 128;
    (((t >> 8) + t) >> 8) as u8
}

/// `gray8::lerp`.
#[inline]
fn gray8_lerp(p: u8, q: u8, a: u8) -> u8 {
    let t: i32 = (q as i32 - p as i32) * a as i32 + 128 - (p > q) as i32;
    (p as i32 + (((t >> 8) + t) >> 8)) as u8
}

/// `pixfmt_gray8::blend_solid_hspan` / `blend_hline` for one pixel of a solid
/// opaque `gray8(v)`.
#[inline]
fn blend_pixel(p: &mut u8, v: u8, cover: u8) {
    if cover == 255 {
        *p = v;
    } else {
        // blender_gray::blend_pix(p, cv, alpha = 255, cover)
        *p = gray8_lerp(*p, v, gray8_multiply(255, cover));
    }
}

/// `rasterize_polygons`' AGG pipeline: every polygon is added to one
/// `rasterizer_scanline_aa` as a path `move_to(front) line_to(...)
/// line_to(front)`, with coordinates already in pixel units, then swept into
/// a zero-cleared `grid_w x grid_h` `pixfmt_gray8` buffer (row `y` starts at
/// `y * grid_w`) painted with `gray8(255)`.
pub(crate) fn render_polygons_gray8(grid_w: i32, grid_h: i32, paths: &[Vec<(f64, f64)>]) -> Vec<u8> {
    let mut data = vec![0u8; (grid_w.max(0) as usize) * (grid_h.max(0) as usize)];
    let mut rasterizer = RasterizerScanlineAa::new();
    rasterizer.reset();
    for path in paths {
        rasterizer.add_path(path);
    }
    if rasterizer.rewind_scanlines() {
        let mut spans = Vec::new();
        let (xmin, ymin, xmax, ymax) = (0, 0, grid_w - 1, grid_h - 1);
        while let Some(y) = rasterizer.sweep_scanline(&mut spans) {
            // renderer_base clips to the rendering buffer.
            if y > ymax || y < ymin {
                continue;
            }
            for &(x, len, alpha) in &spans {
                let mut x1 = x;
                let mut x2 = x + len - 1;
                if x1 > xmax || x2 < xmin {
                    continue;
                }
                if x1 < xmin {
                    x1 = xmin;
                }
                if x2 > xmax {
                    x2 = xmax;
                }
                let row = (y * grid_w) as usize;
                for xi in x1..=x2 {
                    blend_pixel(&mut data[row + xi as usize], 255, alpha as u8);
                }
            }
        }
    }
    data
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(data: &[u8], w: i32, x: i32, y: i32) -> u8 {
        data[(y * w + x) as usize]
    }

    /// A square covering whole pixels paints them fully, and leaves the rest
    /// untouched.
    #[test]
    fn a_pixel_aligned_square_fills_exactly_its_pixels() {
        let data = render_polygons_gray8(6, 6, &[vec![(1., 1.), (4., 1.), (4., 4.), (1., 4.), (1., 1.)]]);
        for y in 0..6 {
            for x in 0..6 {
                let inside = (1..4).contains(&x) && (1..4).contains(&y);
                assert_eq!(
                    at(&data, 6, x, y),
                    if inside { 255 } else { 0 },
                    "pixel ({x}, {y})"
                );
            }
        }
    }

    /// Anti-aliasing: a half-covered pixel column gets a partial gray, and a
    /// sliver covering less than one 1/512th of a pixel's area (the
    /// `area >> 9` in `calculate_alpha`) stays black.
    #[test]
    fn partial_coverage_blends_and_slivers_vanish() {
        let data = render_polygons_gray8(4, 4, &[vec![(0.5, 0.), (3., 0.), (3., 3.), (0.5, 3.), (0.5, 0.)]]);
        let half = at(&data, 4, 0, 1);
        assert!(half > 100 && half < 155, "half coverage is mid gray, got {half}");
        assert_eq!(at(&data, 4, 1, 1), 255);
        // 1/256 of a pixel wide: area per scanline = 2 * 1 * 256 = 512 >> 9 = 1.
        let thin = render_polygons_gray8(
            4,
            4,
            &[vec![
                (1., 0.),
                (1. + 1. / 256., 0.),
                (1. + 1. / 256., 3.),
                (1., 3.),
                (1., 0.),
            ]],
        );
        assert!(at(&thin, 4, 1, 1) > 0, "a 1/256 sliver still rounds to alpha 1");
    }

    /// `iround` rounds half away from zero, as `agg_basics.h` does without
    /// `AGG_FISTP`.
    #[test]
    fn iround_rounds_half_away_from_zero() {
        assert_eq!(iround(0.5), 1);
        assert_eq!(iround(-0.5), -1);
        assert_eq!(iround(1.49), 1);
        assert_eq!(upscale(0.5), 128);
    }
}
