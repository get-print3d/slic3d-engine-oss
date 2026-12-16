//! Port of libslic3r/VariableWidth.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! # Why this lives under `fill/`
//!
//! `VariableWidth.cpp` maps to a crate-root `variable_width` module under
//! AGENTS.md rule 1, and that file has not been claimed yet. Rule 9 says not to
//! create modules another agent owns, but to add what is needed inside one's own
//! scope and flag it — which is what this is. Every consumer inside `fill/`
//! ([`super::fill_concentric`], [`super::fill_concentric_internal`],
//! `Fill::fill_surface_extrusion`'s Arachne branch and the gap fill) needs
//! `variable_width()` to turn Arachne's [`crate::polyline::ThickPolyline`]s into
//! extrusions; without it the concentric infills silently produce nothing.
//!
//! **When `libslic3r/VariableWidth.cpp` gets its own crate-root module, delete
//! this file and re-point the four `use super::variable_width::` imports at it.**
//! The bodies below are a faithful port and should move unchanged.
//!
//! # Not ported
//!
//! * `thick_polyline_to_multi_path()` — reached only from `PerimeterGenerator`'s
//!   thin walls, not from any fill. Left to the crate-root module.

use crate::extrusion_entity::{
    ExtrusionEntities, ExtrusionEntity, ExtrusionLoop, ExtrusionPath, ExtrusionPaths,
};
use crate::extrusion_role::{ExtrusionLoopRole, ExtrusionRole};
use crate::flow::Flow;
use crate::libslic3r::{scale_, scaled_epsilon, unscale_, CoordF};
use crate::line::ThickLine;
use crate::point::Point;
use crate::polyline::ThickPolyline;

/// The extrusion model of a square extrusion ended with semicircles: converting
/// a spacing `w` to a width adds `height * (1 - pi/4)`.
#[inline]
fn width_from_spacing(w: CoordF, flow: &Flow) -> f32 {
    unscale_(w) as f32 + flow.height() * (1.0 - 0.25 * std::f64::consts::PI) as f32
}

/// `thick_polyline_to_extrusion_paths_2` (BBS): filters the width to avoid
/// over-fragmented segments.
///
/// Preserved quirks:
/// * the `--i; continue;` re-visit after splitting a too-steep line, which makes
///   the loop re-examine the first of the newly inserted sub-lines;
/// * `max_width`/`min_width` are only reset at a break point, so a run's flow is
///   the length-weighted mean of the *whole* run, not of each line;
/// * the trailing run weights by `a_width` alone, while the interior runs weight
///   by `0.5*(a_width + b_width)`. That asymmetry is upstream's.
fn thick_polyline_to_extrusion_paths_2(
    thick_polyline: &ThickPolyline,
    role: ExtrusionRole,
    flow: &Flow,
    tolerance: f32,
) -> ExtrusionPaths {
    let mut paths = ExtrusionPaths::new();
    let mut lines: Vec<ThickLine> = thick_polyline.thicklines();

    let mut start_index = 0usize;
    let mut max_width = 0.0f64;
    let mut min_width = 0.0f64;

    let mut i: i64 = 0;
    while i < lines.len() as i64 {
        let line = lines[i as usize];

        if i == 0 {
            max_width = line.a_width;
            min_width = line.a_width;
        }

        let line_len = line.line().length();
        if line_len < scaled_epsilon() {
            i += 1;
            continue;
        }

        let mut thickness_delta = (max_width - line.b_width)
            .abs()
            .max((min_width - line.b_width).abs());
        // BBS: has a large difference in width
        if thickness_delta > tolerance as f64 {
            // BBS: 1. generate a path from start_index to i (not included)
            if start_index != i as usize {
                let mut path = ExtrusionPath::with_role(role);
                let mut length = lines[start_index].line().length();
                let mut sum = lines[start_index].line().length()
                    * 0.5
                    * (lines[start_index].a_width + lines[start_index].b_width);
                path.polyline.points.push(lines[start_index].a);
                for idx in start_index + 1..i as usize {
                    length += lines[idx].line().length();
                    sum += lines[idx].line().length() * 0.5 * (lines[idx].a_width + lines[idx].b_width);
                    path.polyline.points.push(lines[idx].a);
                }
                path.polyline.points.push(lines[i as usize].a);
                if length > scaled_epsilon() {
                    let w = sum / length;
                    if let Ok(new_flow) = flow.with_width(width_from_spacing(w, flow)) {
                        path.mm3_per_mm = new_flow.mm3_per_mm().unwrap_or(0.0);
                        path.width = new_flow.width();
                        path.height = new_flow.height();
                        paths.push(path);
                    }
                }
            }

            start_index = i as usize;
            max_width = line.a_width;
            min_width = line.a_width;

            // BBS: 2. handle the i-th segment
            thickness_delta = (line.a_width - line.b_width).abs();
            if thickness_delta > tolerance as f64 {
                let segments = (thickness_delta / tolerance as f64).ceil() as usize;
                let seg_len = line_len / segments as f64;
                let mut pp: Vec<Point> = Vec::new();
                let mut width: Vec<CoordF> = Vec::new();
                {
                    pp.push(line.a);
                    width.push(line.a_width);
                    let dir = (line.b - line.a).to_vec2d().normalized();
                    for j in 1..segments {
                        let d = dir * (j as f64 * seg_len);
                        pp.push(Point::new(
                            (line.a.x as f64 + d.x) as crate::libslic3r::CoordT,
                            (line.a.y as f64 + d.y) as crate::libslic3r::CoordT,
                        ));
                        let w =
                            line.a_width + (j as f64 * seg_len) * (line.b_width - line.a_width) / line_len;
                        width.push(w);
                        width.push(w);
                    }
                    pp.push(line.b);
                    width.push(line.b_width);
                    debug_assert_eq!(pp.len(), segments + 1);
                    debug_assert_eq!(width.len(), segments * 2);
                }
                // delete this line and insert the new ones
                lines.remove(i as usize);
                for j in 0..segments {
                    let new_line = ThickLine::new(pp[j], pp[j + 1], width[2 * j], width[2 * j + 1]);
                    lines.insert(i as usize + j, new_line);
                }
                // Upstream's `--i; continue;` inside a `for (...; ++i)` leaves
                // `i` unchanged, so the loop re-examines the first of the newly
                // inserted sub-lines. `continue` here skips this loop's own
                // increment and does exactly that.
                continue;
            }
        } else {
            // BBS: just update the max and min width and continue
            max_width = max_width.max(line.a_width.max(line.b_width));
            min_width = min_width.min(line.a_width.min(line.b_width));
        }
        i += 1;
    }

    // BBS: handle the remaining segment
    let final_size = lines.len();
    if start_index < final_size {
        let mut path = ExtrusionPath::with_role(role);
        let mut length = lines[start_index].line().length();
        let mut sum = lines[start_index].line().length() * lines[start_index].a_width;
        path.polyline.points.push(lines[start_index].a);
        for idx in start_index + 1..final_size {
            length += lines[idx].line().length();
            sum += lines[idx].line().length() * lines[idx].a_width;
            path.polyline.points.push(lines[idx].a);
        }
        path.polyline.points.push(lines[final_size - 1].b);
        if length > scaled_epsilon() {
            let w = sum / length;
            if let Ok(new_flow) = flow.with_width(width_from_spacing(w, flow)) {
                path.mm3_per_mm = new_flow.mm3_per_mm().unwrap_or(0.0);
                path.width = new_flow.width();
                path.height = new_flow.height();
                paths.push(path);
            }
        }
    }

    paths
}

/// `variable_width(const ThickPolylines&, ExtrusionRole, const Flow&,
/// std::vector<ExtrusionEntity*>&)`.
pub fn variable_width(
    polylines: &[ThickPolyline],
    role: ExtrusionRole,
    flow: &Flow,
    out: &mut ExtrusionEntities,
) {
    // This value determines the granularity of the adaptive width, as G-code
    // does not allow variable extrusion within a single move; it shall only
    // affect the number of segments, and any pruning shall be performed before
    // this tolerance is applied.
    let tolerance = scale_(0.05) as f32;
    for p in polylines {
        let paths = thick_polyline_to_extrusion_paths_2(p, role, flow, tolerance);
        if paths.is_empty() {
            continue;
        }
        let first = paths.first().unwrap().polyline.points.first().copied();
        let last = paths.last().unwrap().polyline.points.last().copied();
        if first.is_some() && first == last {
            out.push(ExtrusionEntity::Loop(ExtrusionLoop::from_paths(
                paths,
                ExtrusionLoopRole::Default,
            )));
        } else {
            for path in paths {
                out.push(ExtrusionEntity::Path(path));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::polyline::ThickPolyline;

    /// A 48-point ring of radius 14.4 mm with a constant 0.38 mm width, the
    /// shape `M4-P1`'s gap fill takes.
    fn ring(closed: bool) -> ThickPolyline {
        let mut t = ThickPolyline::new();
        let n = 48;
        for i in 0..n {
            let a = std::f64::consts::TAU * i as f64 / n as f64;
            t.points.push(Point::new_scale(14.4 * a.cos(), 14.4 * a.sin()));
        }
        // Closed: repeat the first point. Open: stop one segment short.
        if closed {
            t.points.push(t.points[0]);
        }
        // One width per segment end: 2 per line, as the medial axis emits them.
        t.width = vec![scale_(0.38); 2 * (t.points.len() - 1)];
        t.endpoints = (false, false);
        t
    }

    /// `variable_width` (VariableWidth.cpp:216-233) makes an `ExtrusionLoop` of a
    /// thick polyline that ends where it starts, and loose `ExtrusionPath`s of
    /// one that does not. `M4-P1`'s gap fill is the first kind upstream too: its
    /// oracle file starts it at the foot of the nozzle on the ring (0.39 mm
    /// radially from the wall end, `ExtrusionLoop::split_at(last_pos)`,
    /// GCode.cpp:5284) and ends it one `seam_gap` (0.04 mm) short, which is
    /// `clip_end`, not an open medial-axis path.
    #[test]
    fn a_closed_gap_fill_ring_becomes_a_loop_and_an_open_one_does_not() {
        let flow = Flow::new(0.38, 0.2, 0.4).unwrap();
        let mut out = ExtrusionEntities::new();
        variable_width(&[ring(true)], ExtrusionRole::GapFill, &flow, &mut out);
        assert_eq!(out.len(), 1);
        assert!(
            matches!(out[0], ExtrusionEntity::Loop(_)),
            "closed ring must be a loop"
        );

        let mut out = ExtrusionEntities::new();
        variable_width(&[ring(false)], ExtrusionRole::GapFill, &flow, &mut out);
        assert!(!out.is_empty());
        assert!(
            out.iter().all(|e| matches!(e, ExtrusionEntity::Path(_))),
            "an open ring must stay paths"
        );
    }
}
