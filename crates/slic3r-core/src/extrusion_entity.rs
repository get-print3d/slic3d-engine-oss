//! Port of libslic3r/ExtrusionEntity.{hpp,cpp} (OrcaSlicer v2.3.2):
//! `ExtrusionPath`, `ExtrusionMultiPath`, `ExtrusionLoop` and the `ExtrusionEntity`
//! interface they share.
//!
//! `ExtrusionRole` and `ExtrusionLoopRole` are ported in [`crate::extrusion_role`]
//! (the G-code processor needs them without the geometry) and re-exported here.
//!
//! Upstream `ExtrusionEntity` is an abstract base with owning raw pointers;
//! here it is the [`ExtrusionEntity`] enum with one variant per concrete class,
//! and the virtual methods are inherent methods that dispatch over it. The two
//! upstream leaf classes that only override a flag or add fields are folded in:
//!
//! * `ExtrusionPathOriented` == an [`ExtrusionPath`] with `can_reverse == false`
//!   (upstream's only override), constructed by [`ExtrusionPath::new_oriented`];
//! * `ExtrusionPathSloped` keeps its own struct, [`ExtrusionPathSloped`].
//!
//! `ExtrusionLoopSloped` — the scarf-joint seam — is [`ExtrusionLoopSloped`],
//! with the base class as a field. It is not a variant of [`ExtrusionEntity`]:
//! upstream never stores one in an `ExtrusionEntityCollection`, it is built
//! inside `GCode::extrude_loop` and consumed there.

use crate::clipper_utils::{
    offset_polyline, DEFAULT_END_TYPE, DEFAULT_LINE_JOIN_TYPE, DEFAULT_LINE_MITER_LIMIT,
};
use crate::flow::Flow;
use crate::libslic3r::{scale_, scaled, unscale, unscale_};
use crate::multipoint::MultiPoint;
use crate::point::{angle, Point, Points};
use crate::polygon::{polygons_append, Polygon, Polygons};
use crate::polyline::{foot_pt, Polyline, Polylines};

pub use crate::extrusion_role::{
    is_bridge, is_external_perimeter, is_infill, is_internal_perimeter, is_perimeter, is_solid_infill,
    is_top_surface, role_to_string, string_to_role, ExtrusionLoopRole, ExtrusionRole,
};

/// `slope_inner_outer_wall_gap` — the fraction of the rising ramp that
/// [`ExtrusionLoopSloped::clip_front`] removes from an *inner* wall's scarf, so
/// that the inner and outer walls' joints do not stack on top of each other.
/// This is its only use, upstream and here.
pub const SLOPE_INNER_OUTER_WALL_GAP: f64 = 0.4;

// ---------------------------------------------------------------------------
// ExtrusionPath
// ---------------------------------------------------------------------------

/// `Slic3r::ExtrusionPath`.
#[derive(Debug, Clone, PartialEq)]
pub struct ExtrusionPath {
    pub polyline: Polyline,
    /// Volumetric velocity: mm^3 of plastic per mm of linear head motion.
    pub mm3_per_mm: f64,
    /// Width of the extrusion, used for visualization purposes.
    pub width: f32,
    /// Height of the extrusion, used for visualization purposes.
    pub height: f32,
    /// Orca: used for the inner/outer/inner mode of the classic perimeter generator.
    pub inset_idx: i32,
    can_reverse: bool,
    role: ExtrusionRole,
    /// BBS
    no_extrusion: bool,
}

impl Default for ExtrusionPath {
    /// `ExtrusionPath()`.
    fn default() -> Self {
        Self {
            polyline: Polyline::new(),
            mm3_per_mm: -1.,
            width: -1.,
            height: -1.,
            inset_idx: -1,
            can_reverse: true,
            role: ExtrusionRole::None,
            no_extrusion: false,
        }
    }
}

impl ExtrusionPath {
    /// `ExtrusionPath(role)`.
    pub fn with_role(role: ExtrusionRole) -> Self {
        Self {
            role,
            ..Default::default()
        }
    }

    /// `ExtrusionPath(role, mm3_per_mm, width, height, no_extrusion = false)`.
    pub fn new(role: ExtrusionRole, mm3_per_mm: f64, width: f32, height: f32) -> Self {
        Self {
            mm3_per_mm,
            width,
            height,
            role,
            ..Default::default()
        }
    }

    /// `ExtrusionPath(role, mm3_per_mm, width, height, no_extrusion)`.
    pub fn new_no_extrusion(
        role: ExtrusionRole,
        mm3_per_mm: f64,
        width: f32,
        height: f32,
        no_extrusion: bool,
    ) -> Self {
        Self {
            no_extrusion,
            ..Self::new(role, mm3_per_mm, width, height)
        }
    }

    /// `ExtrusionPathOriented(role, mm3_per_mm, width, height)`: a path whose only
    /// difference upstream is that `can_reverse()` always returns false.
    pub fn new_oriented(role: ExtrusionRole, mm3_per_mm: f64, width: f32, height: f32) -> Self {
        Self {
            can_reverse: false,
            ..Self::new(role, mm3_per_mm, width, height)
        }
    }

    /// `ExtrusionPath(polyline, rhs)`: the attributes of `rhs` with a new polyline.
    pub fn with_polyline(polyline: Polyline, rhs: &ExtrusionPath) -> Self {
        Self {
            polyline,
            ..rhs.clone()
        }
    }

    #[inline]
    pub fn role(&self) -> ExtrusionRole {
        self.role
    }
    #[inline]
    pub fn set_extrusion_role(&mut self, role: ExtrusionRole) {
        self.role = role;
    }
    #[inline]
    pub fn can_reverse(&self) -> bool {
        self.can_reverse
    }
    /// `ExtrusionPath::set_reverse()`: disables reversing (there is no way back).
    #[inline]
    pub fn set_reverse(&mut self) {
        self.can_reverse = false;
    }
    /// BBS: `is_force_no_extrusion()`.
    #[inline]
    pub fn is_force_no_extrusion(&self) -> bool {
        self.no_extrusion
    }
    #[inline]
    pub fn set_force_no_extrusion(&mut self, no_extrusion: bool) {
        self.no_extrusion = no_extrusion;
    }

    #[inline]
    pub fn reverse(&mut self) {
        self.polyline.reverse();
    }
    #[inline]
    pub fn first_point(&self) -> Point {
        self.polyline.points[0]
    }
    #[inline]
    pub fn last_point(&self) -> Point {
        *self.polyline.points.last().expect("non-empty path")
    }
    #[inline]
    pub fn size(&self) -> usize {
        self.polyline.points.len()
    }
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.polyline.points.is_empty()
    }
    /// `ExtrusionPath::is_closed()`.
    pub fn is_closed(&self) -> bool {
        !self.is_empty() && self.polyline.points[0] == *self.polyline.points.last().unwrap()
    }

    pub fn clip_end(&mut self, distance: f64) {
        self.polyline.clip_end(distance);
    }

    pub fn simplify(&mut self, tolerance: f64) {
        self.polyline.simplify(tolerance);
    }

    pub fn length(&self) -> f64 {
        self.polyline.length()
    }

    /// `ExtrusionPath::polygons_covered_by_width()`: the area covered by the
    /// extruded path, offset by half the extrusion width (plus `scaled_epsilon`,
    /// so a union of the results has no gaps).
    pub fn polygons_covered_by_width(&self, out: &mut Polygons, scaled_epsilon: f32) {
        polygons_append(
            out,
            &offset_polyline(
                &self.polyline,
                scale_(f64::from(self.width) / 2.) as f32 + scaled_epsilon,
                DEFAULT_LINE_JOIN_TYPE,
                DEFAULT_LINE_MITER_LIMIT,
                DEFAULT_END_TYPE,
            ),
        );
    }

    /// `ExtrusionPath::polygons_covered_by_spacing()`: the same, offset by half the
    /// extrusion *spacing*, which is what a 100% rectilinear infill really fills.
    pub fn polygons_covered_by_spacing(&self, out: &mut Polygons, scaled_epsilon: f32) {
        // Instantiate a Flow to get the line spacing. The nozzle diameter is not
        // known here and does not matter, so it is set to zero, exactly as upstream.
        let bridge = is_bridge(self.role());
        // Upstream asserts `!bridge || width == height`, but the assert is disabled
        // ("SoftFever: TODO Mac trigger assertion errors").
        let flow = if bridge {
            Flow::bridging_flow(self.width, 0.)
        } else {
            match Flow::new(self.width, self.height, 0.) {
                Ok(f) => f,
                // Upstream throws FlowErrorNegativeSpacing out of this getter; a
                // degenerate extrusion covers nothing, so nothing is appended.
                Err(_) => return,
            }
        };
        polygons_append(
            out,
            &offset_polyline(
                &self.polyline,
                0.5 * flow.scaled_spacing() as f32 + scaled_epsilon,
                DEFAULT_LINE_JOIN_TYPE,
                DEFAULT_LINE_MITER_LIMIT,
                DEFAULT_END_TYPE,
            ),
        );
    }

    /// Minimum volumetric velocity of this entity, used by the constant nozzle
    /// pressure algorithm.
    #[inline]
    pub fn min_mm3_per_mm(&self) -> f64 {
        self.mm3_per_mm
    }

    pub fn as_polyline(&self) -> Polyline {
        self.polyline.clone()
    }

    pub fn collect_polylines(&self, dst: &mut Polylines) {
        if !self.polyline.points.is_empty() {
            dst.push(self.polyline.clone());
        }
    }

    pub fn collect_points(&self, dst: &mut Points) {
        dst.extend_from_slice(&self.polyline.points);
    }

    pub fn total_volume(&self) -> f64 {
        self.mm3_per_mm * unscale_(self.length())
    }
}

/// `ExtrusionPathSloped::Slope`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Slope {
    pub z_ratio: f64,
    pub e_ratio: f64,
}

impl Default for Slope {
    fn default() -> Self {
        Self {
            z_ratio: 1.,
            e_ratio: 1.,
        }
    }
}

/// `Slic3r::ExtrusionPathSloped`: an extrusion path whose Z and E rates ramp from
/// `slope_begin` to `slope_end` (the scarf joint seam).
#[derive(Debug, Clone, PartialEq)]
pub struct ExtrusionPathSloped {
    pub path: ExtrusionPath,
    pub slope_begin: Slope,
    pub slope_end: Slope,
}

impl ExtrusionPathSloped {
    pub fn new(path: ExtrusionPath, begin: Slope, end: Slope) -> Self {
        Self {
            path,
            slope_begin: begin,
            slope_end: end,
        }
    }

    /// `ExtrusionPathSloped::interpolate(ratio)`.
    pub fn interpolate(&self, ratio: f64) -> Slope {
        Slope {
            z_ratio: lerp(self.slope_begin.z_ratio, self.slope_end.z_ratio, ratio),
            e_ratio: lerp(self.slope_begin.e_ratio, self.slope_end.e_ratio, ratio),
        }
    }

    /// `ExtrusionPathSloped::is_flat()`.
    pub fn is_flat(&self) -> bool {
        crate::libslic3r::is_approx_f64(
            self.slope_begin.z_ratio,
            self.slope_end.z_ratio,
            crate::libslic3r::EPSILON,
        )
    }
}

/// `Slic3r::lerp(a, b, t)`.
#[inline]
pub fn lerp(a: f64, b: f64, t: f64) -> f64 {
    (1. - t) * a + t * b
}

/// `ExtrusionPaths`.
pub type ExtrusionPaths = Vec<ExtrusionPath>;

// ---------------------------------------------------------------------------
// ExtrusionMultiPath
// ---------------------------------------------------------------------------

/// `Slic3r::ExtrusionMultiPath`: a single continuous extrusion path, possibly with
/// a varying extrusion thickness, height, or bridging / non-bridging segments.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ExtrusionMultiPath {
    pub paths: ExtrusionPaths,
    can_reverse: bool,
}

impl ExtrusionMultiPath {
    pub fn new() -> Self {
        Self {
            paths: Vec::new(),
            can_reverse: true,
        }
    }

    /// `ExtrusionMultiPath(const ExtrusionPaths&)`.
    pub fn from_paths(paths: ExtrusionPaths) -> Self {
        Self {
            paths,
            can_reverse: true,
        }
    }

    /// `ExtrusionMultiPath(const ExtrusionPath&)`: inherits the path's reversibility.
    pub fn from_path(path: ExtrusionPath) -> Self {
        let can_reverse = path.can_reverse();
        Self {
            paths: vec![path],
            can_reverse,
        }
    }

    #[inline]
    pub fn is_loop(&self) -> bool {
        false
    }
    #[inline]
    pub fn can_reverse(&self) -> bool {
        self.can_reverse
    }
    #[inline]
    pub fn set_reverse(&mut self) {
        self.can_reverse = false;
    }

    /// `ExtrusionMultiPath::reverse()`: reverse every path, then the path order.
    pub fn reverse(&mut self) {
        for path in &mut self.paths {
            path.reverse();
        }
        self.paths.reverse();
    }

    pub fn first_point(&self) -> Point {
        self.paths[0].polyline.points[0]
    }
    pub fn last_point(&self) -> Point {
        *self.paths.last().unwrap().polyline.points.last().unwrap()
    }
    #[inline]
    pub fn size(&self) -> usize {
        self.paths.len()
    }
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.paths.is_empty()
    }

    pub fn length(&self) -> f64 {
        self.paths.iter().map(|p| p.polyline.length()).sum()
    }

    /// `ExtrusionMultiPath::role()`: the role of the first path.
    pub fn role(&self) -> ExtrusionRole {
        self.paths.first().map_or(ExtrusionRole::None, |p| p.role())
    }

    pub fn polygons_covered_by_width(&self, out: &mut Polygons, scaled_epsilon: f32) {
        for path in &self.paths {
            path.polygons_covered_by_width(out, scaled_epsilon);
        }
    }

    pub fn polygons_covered_by_spacing(&self, out: &mut Polygons, scaled_epsilon: f32) {
        for path in &self.paths {
            path.polygons_covered_by_spacing(out, scaled_epsilon);
        }
    }

    /// `ExtrusionMultiPath::min_mm3_per_mm()`. An empty multipath reports
    /// `numeric_limits<double>::max()`, as upstream.
    pub fn min_mm3_per_mm(&self) -> f64 {
        self.paths.iter().fold(f64::MAX, |acc, p| acc.min(p.mm3_per_mm))
    }

    /// `ExtrusionMultiPath::as_polyline()`: concatenate the paths, dropping the
    /// duplicated joint points.
    pub fn as_polyline(&self) -> Polyline {
        let mut out = Polyline::new();
        if !self.paths.is_empty() {
            let mut len = 0usize;
            for (i, p) in self.paths.iter().enumerate() {
                debug_assert!(!p.polyline.points.is_empty());
                debug_assert!(
                    i == 0 || *self.paths[i - 1].polyline.points.last().unwrap() == p.polyline.points[0]
                );
                len += p.polyline.points.len();
            }
            // The connecting points between the segments are equal.
            len -= self.paths.len() - 1;
            debug_assert!(len > 0);
            out.points.reserve(len);
            out.points.push(self.paths[0].polyline.points[0]);
            for p in &self.paths {
                out.points.extend_from_slice(&p.polyline.points[1..]);
            }
        }
        out
    }

    pub fn collect_polylines(&self, dst: &mut Polylines) {
        let pl = self.as_polyline();
        if !pl.points.is_empty() {
            dst.push(pl);
        }
    }

    pub fn collect_points(&self, dst: &mut Points) {
        let n: usize = self.paths.iter().map(|p| p.polyline.points.len()).sum();
        dst.reserve(n);
        for p in &self.paths {
            dst.extend_from_slice(&p.polyline.points);
        }
    }

    pub fn total_volume(&self) -> f64 {
        self.paths.iter().map(|p| p.total_volume()).sum()
    }
}

// ---------------------------------------------------------------------------
// ExtrusionLoop
// ---------------------------------------------------------------------------

/// `ExtrusionLoop::ClosestPathPoint`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClosestPathPoint {
    pub path_idx: usize,
    pub segment_idx: usize,
    pub foot_pt: Point,
}

/// `Slic3r::ExtrusionLoop`: a single continuous extrusion loop.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ExtrusionLoop {
    pub paths: ExtrusionPaths,
    loop_role: ExtrusionLoopRole,
}

impl ExtrusionLoop {
    /// `ExtrusionLoop(role = elrDefault)`.
    pub fn new(role: ExtrusionLoopRole) -> Self {
        Self {
            paths: Vec::new(),
            loop_role: role,
        }
    }

    /// `ExtrusionLoop(const ExtrusionPaths&, role)`.
    pub fn from_paths(paths: ExtrusionPaths, role: ExtrusionLoopRole) -> Self {
        Self {
            paths,
            loop_role: role,
        }
    }

    /// `ExtrusionLoop(const ExtrusionPath&, role)`.
    pub fn from_path(path: ExtrusionPath, role: ExtrusionLoopRole) -> Self {
        Self {
            paths: vec![path],
            loop_role: role,
        }
    }

    #[inline]
    pub fn is_loop(&self) -> bool {
        true
    }
    /// `ExtrusionLoop::can_reverse()` is always false: reversing a loop would
    /// change its winding order.
    #[inline]
    pub fn can_reverse(&self) -> bool {
        false
    }
    #[inline]
    pub fn loop_role(&self) -> ExtrusionLoopRole {
        self.loop_role
    }
    #[inline]
    pub fn set_loop_role(&mut self, role: ExtrusionLoopRole) {
        self.loop_role = role;
    }
    /// `ExtrusionLoop::role()`: the role of the first path.
    pub fn role(&self) -> ExtrusionRole {
        self.paths.first().map_or(ExtrusionRole::None, |p| p.role())
    }

    pub fn is_clockwise(&self) -> bool {
        self.polygon().is_clockwise()
    }
    pub fn is_counter_clockwise(&self) -> bool {
        self.polygon().is_counter_clockwise()
    }

    /// `ExtrusionLoop::make_clockwise()`: returns whether the loop was reversed.
    pub fn make_clockwise(&mut self) -> bool {
        let was_ccw = self.polygon().is_counter_clockwise();
        if was_ccw {
            self.reverse();
        }
        was_ccw
    }

    /// `ExtrusionLoop::make_counter_clockwise()`.
    pub fn make_counter_clockwise(&mut self) -> bool {
        let was_cw = self.polygon().is_clockwise();
        if was_cw {
            self.reverse();
        }
        was_cw
    }

    /// `ExtrusionLoop::reverse()`.
    pub fn reverse(&mut self) {
        for path in &mut self.paths {
            path.reverse();
        }
        self.paths.reverse();
    }

    pub fn first_point(&self) -> Point {
        self.paths[0].polyline.points[0]
    }
    /// `ExtrusionLoop::last_point()` is the first point: the loop is closed.
    pub fn last_point(&self) -> Point {
        debug_assert!(self.first_point() == *self.paths.last().unwrap().polyline.points.last().unwrap());
        self.first_point()
    }

    /// `ExtrusionLoop::polygon()`: each polyline contributes all points but its
    /// last, which coincides with the first point of the next polyline.
    pub fn polygon(&self) -> Polygon {
        let mut polygon = Polygon::new();
        for path in &self.paths {
            let pts = &path.polyline.points;
            polygon.points.extend_from_slice(&pts[..pts.len() - 1]);
        }
        polygon
    }

    pub fn length(&self) -> f64 {
        self.paths.iter().map(|p| p.polyline.length()).sum()
    }

    /// `ExtrusionLoop::split_at_vertex()`: rotate the loop so that it starts at
    /// `point`, if `point` is one of its vertices.
    pub fn split_at_vertex(&mut self, point: Point, scaled_epsilon: f64) -> bool {
        for i in 0..self.paths.len() {
            let Some(idx) = self.paths[i].polyline.find_point_eps(point, scaled_epsilon) else {
                continue;
            };
            if self.paths.len() == 1 {
                // Just change the order of the points.
                if let Some((p1, p2)) = self.paths[0].polyline.split_at_index(idx) {
                    if p1.is_valid() && p2.is_valid() {
                        let mut p2 = p2;
                        p2.append_polyline(&p1);
                        self.paths[0].polyline = p2;
                    }
                }
            } else {
                // The new path list starts with the second half of the current path.
                let mut new_paths: ExtrusionPaths = Vec::with_capacity(self.paths.len() + 1);
                let split = self.paths[i].polyline.split_at_index(idx);
                let (p1, p2) = match split {
                    Some((a, b)) => (a, b),
                    None => (Polyline::new(), Polyline::new()),
                };
                {
                    let mut p = self.paths[i].clone();
                    p.polyline = p2;
                    if p.polyline.is_valid() {
                        new_paths.push(p);
                    }
                }
                // Then everything until the end of the current path list.
                new_paths.extend_from_slice(&self.paths[i + 1..]);
                // Then everything from the beginning up to the previous one.
                new_paths.extend_from_slice(&self.paths[..i]);
                // Finally the first half of the current path.
                {
                    let mut p = self.paths[i].clone();
                    p.polyline = p1;
                    if p.polyline.is_valid() {
                        new_paths.push(p);
                    }
                }
                self.paths = new_paths;
            }
            return true;
        }
        false
    }

    /// `ExtrusionLoop::get_closest_path_and_point()`: the closest path and the
    /// closest point on it, preferring non-overhang paths if asked for.
    pub fn get_closest_path_and_point(&self, point: Point, prefer_non_overhang: bool) -> ClosestPathPoint {
        let mut out = ClosestPathPoint {
            path_idx: 0,
            segment_idx: 0,
            foot_pt: Point::new(0, 0),
        };
        let mut min2 = f64::MAX;
        let mut best_non_overhang = out;
        let mut min2_non_overhang = f64::MAX;
        for (i, path) in self.paths.iter().enumerate() {
            let Some((segment_idx, fp)) = foot_pt(&path.polyline.points, point) else {
                continue;
            };
            let d = fp - point;
            let d2 = (d.x as f64) * (d.x as f64) + (d.y as f64) * (d.y as f64);
            if d2 < min2 {
                out.foot_pt = fp;
                out.path_idx = i;
                out.segment_idx = segment_idx;
                min2 = d2;
            }
            if prefer_non_overhang && !is_bridge(path.role()) && d2 < min2_non_overhang {
                best_non_overhang.foot_pt = fp;
                best_non_overhang.path_idx = i;
                best_non_overhang.segment_idx = segment_idx;
                min2_non_overhang = d2;
            }
        }
        if prefer_non_overhang && min2_non_overhang != f64::MAX {
            // Only apply the non-overhang point if there is one.
            out = best_non_overhang;
        }
        out
    }

    /// `ExtrusionLoop::split_at()`: split a loop, possibly made of several
    /// segments, some of which may be bridging.
    pub fn split_at(&mut self, point: Point, prefer_non_overhang: bool, scaled_epsilon: f64) {
        if self.paths.is_empty() {
            return;
        }
        let ClosestPathPoint {
            path_idx,
            segment_idx,
            foot_pt: mut p,
        } = self.get_closest_path_and_point(point, prefer_non_overhang);

        // Snap p to the start or the end of segment_idx if closer than scaled_epsilon.
        {
            let pts = &self.paths[path_idx].polyline.points;
            let p1 = pts[segment_idx];
            let p2 = pts[segment_idx + 1];
            let d2 = |a: Point| {
                let d = point - a;
                (d.x as f64) * (d.x as f64) + (d.y as f64) * (d.y as f64)
            };
            let d2_1 = d2(p1);
            let d2_2 = d2(p2);
            let thr2 = scaled_epsilon * scaled_epsilon;
            if d2_1 < d2_2 {
                if d2_1 < thr2 {
                    p = p1;
                }
            } else if d2_2 < thr2 {
                p = p2;
            }
        }

        // Now split path_idx in two parts.
        let (mut p1, mut p2) = {
            let path = &self.paths[path_idx];
            let mut p1 = ExtrusionPath::new(path.role(), path.mm3_per_mm, path.width, path.height);
            let mut p2 = ExtrusionPath::new(path.role(), path.mm3_per_mm, path.width, path.height);
            if let Some((_, a, b)) = path.polyline.split_at(p) {
                p1.polyline = a;
                p2.polyline = b;
            }
            (p1, p2)
        };

        if self.paths.len() == 1 {
            if !p1.polyline.is_valid() {
                self.paths[0].polyline = std::mem::take(&mut p2.polyline);
            } else if !p2.polyline.is_valid() {
                self.paths[0].polyline = std::mem::take(&mut p1.polyline);
            } else {
                p2.polyline.append_polyline(&p1.polyline);
                self.paths[0].polyline = std::mem::take(&mut p2.polyline);
            }
        } else {
            // Install the two paths.
            self.paths.remove(path_idx);
            if p2.polyline.is_valid() {
                self.paths.insert(path_idx, p2);
            }
            if p1.polyline.is_valid() {
                self.paths.insert(path_idx, p1);
            }
        }

        // Split at the new vertex.
        self.split_at_vertex(p, scaled(0.001) as f64);
    }

    /// `ExtrusionLoop::clip_end()`: the loop's paths with `distance` clipped off
    /// the end. The loop itself is not modified.
    pub fn clip_end(&self, mut distance: f64) -> ExtrusionPaths {
        let mut paths = self.paths.clone();
        while distance > 0. && !paths.is_empty() {
            let len = paths.last().unwrap().length();
            if len <= distance {
                paths.pop();
                distance -= len;
            } else {
                paths.last_mut().unwrap().polyline.clip_end(distance);
                break;
            }
        }
        paths
    }

    /// `ExtrusionLoop::has_overhang_point()`: whether `point` is extruded by a
    /// bridging flow. Used to avoid seams on overhangs (now superseded by the
    /// `EdgeGrid`).
    pub fn has_overhang_point(&self, point: Point) -> bool {
        for path in &self.paths {
            if let Some(pos) = path.polyline.find_point(point) {
                // The point belongs to this path; it counts as an overhang only if
                // it is not an endpoint.
                return is_bridge(path.role()) && pos > 0 && pos != path.polyline.points.len() - 1;
            }
        }
        false
    }

    pub fn polygons_covered_by_width(&self, out: &mut Polygons, scaled_epsilon: f32) {
        for path in &self.paths {
            path.polygons_covered_by_width(out, scaled_epsilon);
        }
    }

    pub fn polygons_covered_by_spacing(&self, out: &mut Polygons, scaled_epsilon: f32) {
        for path in &self.paths {
            path.polygons_covered_by_spacing(out, scaled_epsilon);
        }
    }

    /// `ExtrusionLoop::min_mm3_per_mm()`.
    pub fn min_mm3_per_mm(&self) -> f64 {
        self.paths.iter().fold(f64::MAX, |acc, p| acc.min(p.mm3_per_mm))
    }

    pub fn as_polyline(&self) -> Polyline {
        self.polygon().split_at_first_point()
    }

    pub fn collect_polylines(&self, dst: &mut Polylines) {
        let pl = self.as_polyline();
        if !pl.points.is_empty() {
            dst.push(pl);
        }
    }

    pub fn collect_points(&self, dst: &mut Points) {
        let n: usize = self.paths.iter().map(|p| p.polyline.points.len()).sum();
        dst.reserve(n);
        for p in &self.paths {
            dst.extend_from_slice(&p.polyline.points);
        }
    }

    pub fn total_volume(&self) -> f64 {
        self.paths.iter().map(|p| p.total_volume()).sum()
    }

    /// Orca: `ExtrusionLoop::is_smooth()`. `angle_threshold` is in radians (the
    /// default, 0.174, is ten degrees) and `min_arm_length` is in millimetres.
    pub fn is_smooth(&self, angle_threshold: f64, min_arm_length: f64) -> bool {
        let polygon = self.polygon();
        let points = &polygon.points;
        if points.len() < 2 {
            return true;
        }
        let mut lengths: Vec<f64> = Vec::with_capacity(points.len());
        for i in 0..points.len() - 1 {
            let d = unscale_point(points[i]) - unscale_point(points[i + 1]);
            lengths.push(d.norm());
        }
        let d = unscale_point(points[0]) - unscale_point(points[points.len() - 1]);
        lengths.push(d.norm().max(0.1));

        let n = points.len();
        let mut idx_prev = 0usize;
        let mut idx_curr = 0usize;
        let mut idx_next = 0usize;
        let mut distance_to_prev = 0.0f64;
        let mut distance_to_next = 0.0f64;

        // Push idx_prev far enough back as an initialization.
        while distance_to_prev < min_arm_length {
            idx_prev = prev_idx_modulo(idx_prev, n);
            distance_to_prev += lengths[idx_prev];
        }

        for _ in 0..n {
            // Pull idx_prev to the current index as much as the min arm length allows.
            while distance_to_prev - lengths[idx_prev] > min_arm_length {
                distance_to_prev -= lengths[idx_prev];
                idx_prev = next_idx_modulo(idx_prev, n);
            }
            // Push idx_next forward as far as needed.
            while distance_to_next < min_arm_length {
                distance_to_next += lengths[idx_next];
                idx_next = next_idx_modulo(idx_next, n);
            }
            let p0 = points[idx_prev];
            let p1 = points[idx_curr];
            let p2 = points[idx_next];
            let a = angle((p0 - p1).as_vec2crd(), (p2 - p1).as_vec2crd());
            if if a > 0. {
                a < angle_threshold
            } else {
                a > -angle_threshold
            } {
                return false;
            }
            let curr_distance = lengths[idx_curr];
            idx_curr += 1;
            distance_to_prev += curr_distance;
            distance_to_next -= curr_distance;
        }
        true
    }

    /// The `NDEBUG`-only `ExtrusionLoop::validate()`.
    pub fn validate(&self) -> bool {
        if self.paths.is_empty() {
            return true;
        }
        if self.first_point() != *self.paths.last().unwrap().polyline.points.last().unwrap() {
            return false;
        }
        self.paths
            .windows(2)
            .all(|w| *w[0].polyline.points.last().unwrap() == w[1].polyline.points[0])
    }
}

// ---------------------------------------------------------------------------
// ExtrusionLoopSloped
// ---------------------------------------------------------------------------

/// One entry of [`ExtrusionLoopSloped::get_all_paths`].
///
/// Upstream `get_all_paths()` returns `std::vector<const ExtrusionPath *>` over a
/// mix of `ExtrusionPathSloped` (the `starts` / `ends` vectors) and plain
/// `ExtrusionPath` (the flat `paths`), and `GCode::_extrude` recovers the
/// distinction with `dynamic_cast<const ExtrusionPathSloped *>`. There is no
/// downcast here, so the sum type is made explicit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum LoopPathRef<'a> {
    Flat(&'a ExtrusionPath),
    Sloped(&'a ExtrusionPathSloped),
}

impl<'a> LoopPathRef<'a> {
    /// The path itself, whatever its kind — upstream's `const ExtrusionPath *`.
    #[inline]
    pub fn path(&self) -> &'a ExtrusionPath {
        match self {
            LoopPathRef::Flat(p) => p,
            LoopPathRef::Sloped(p) => &p.path,
        }
    }

    /// The result of upstream's `dynamic_cast<const ExtrusionPathSloped *>`.
    #[inline]
    pub fn sloped(&self) -> Option<&'a ExtrusionPathSloped> {
        match self {
            LoopPathRef::Flat(_) => None,
            LoopPathRef::Sloped(p) => Some(p),
        }
    }
}

/// `Slic3r::ExtrusionLoopSloped`: an [`ExtrusionLoop`] whose seam is a scarf
/// joint — the loop ramps up in Z over its first `slope_min_length` millimetres
/// (`starts`) and the same ramp is laid again at the end of the loop with a
/// falling extrusion rate (`ends`), so the two overlap into a tapered joint
/// instead of a blob.
///
/// Upstream derives from `ExtrusionLoop`; here the base is a field. `base.paths`
/// holds the *flat* remainder of the loop, exactly as upstream's inherited
/// `paths` does.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ExtrusionLoopSloped {
    /// The `ExtrusionLoop` upstream inherits from. Its `paths` are the flat part.
    pub base: ExtrusionLoop,
    pub starts: Vec<ExtrusionPathSloped>,
    pub ends: Vec<ExtrusionPathSloped>,
}

impl ExtrusionLoopSloped {
    /// `ExtrusionLoopSloped(original_paths, seam_gap, slope_min_length,
    /// slope_max_segment_length, start_slope_ratio, role)`.
    ///
    /// `seam_gap` and `slope_max_segment_length` are **scaled**;
    /// `slope_min_length` is in millimetres. That is upstream's mix: `GCode.cpp`
    /// passes `scale_(m_config.seam_gap...)` and
    /// `scale_(slope_min_length / slope_steps)` but leaves `slope_min_length`
    /// unscaled, and the loop below compares it against `unscale_(path.length())`.
    pub fn new(
        original_paths: &ExtrusionPaths,
        seam_gap: f64,
        slope_min_length: f64,
        slope_max_segment_length: f64,
        start_slope_ratio: f64,
        role: ExtrusionLoopRole,
    ) -> Self {
        let mut out = Self {
            base: ExtrusionLoop::new(role),
            starts: Vec::new(),
            ends: Vec::new(),
        };

        let mut remaining_length = slope_min_length;
        let mut start_ratio = start_slope_ratio;
        let mut idx = 0usize;
        while idx < original_paths.len() && remaining_length > 0. {
            let path = &original_paths[idx];
            let path_len = unscale_(path.length());
            if path_len > remaining_length {
                // Split the current path into its slope and non-slope part.
                let (slope_path, flat_path) = match path.polyline.split_at_length(scale_(remaining_length)) {
                    Some(halves) => halves,
                    // `Polyline::split_at_length` upstream is a void function
                    // that leaves both outputs empty when the length is out of
                    // range; `path_len > remaining_length` makes that
                    // unreachable, but a degenerate polyline must not panic.
                    None => (Polyline::new(), path.polyline.clone()),
                };
                out.add_slope(
                    path,
                    &slope_path,
                    start_ratio,
                    1.,
                    seam_gap,
                    slope_max_segment_length,
                );
                start_ratio = 1.;
                out.base.paths.push(ExtrusionPath::with_polyline(flat_path, path));
                remaining_length = 0.;
            } else {
                remaining_length -= path_len;
                let end_ratio = lerp(1.0, start_slope_ratio, remaining_length / slope_min_length);
                let poly = path.polyline.clone();
                out.add_slope(
                    path,
                    &poly,
                    start_ratio,
                    end_ratio,
                    seam_gap,
                    slope_max_segment_length,
                );
                start_ratio = end_ratio;
            }
            idx += 1;
        }
        // Upstream asserts `remaining_length <= 0` and `start_ratio == 1.`
        // exactly. Both hold only up to rounding: the caller computes
        // `slope_min_length` as a running sum of the same `unscale_(length())`
        // terms this loop subtracts, so the residue is the accumulated ulp of
        // that sum. The slack keeps a debug build from tripping on the last bit
        // without weakening what the assert is actually checking.
        debug_assert!(remaining_length <= crate::libslic3r::EPSILON);
        debug_assert!((start_ratio - 1.).abs() <= crate::libslic3r::EPSILON);

        // Put the remaining flat paths.
        out.base.paths.extend_from_slice(&original_paths[idx..]);
        out
    }

    /// The `add_slop` lambda of the constructor.
    ///
    /// Note the ordering quirk: `starts` receives the *untrimmed* discretised
    /// polyline, and only then is `detailed_poly` shortened by `seam_gap` for
    /// `ends`. The rising ramp therefore runs the full slope length while the
    /// falling one stops a seam gap short.
    fn add_slope(
        &mut self,
        path: &ExtrusionPath,
        poly: &Polyline,
        ratio_begin: f64,
        ratio_end: f64,
        seam_gap: f64,
        slope_max_segment_length: f64,
    ) {
        if poly.points.is_empty() {
            return;
        }
        let mut ratio_end = ratio_end;

        // Ensure `slope_max_segment_length`: recursively halve every line of
        // `poly` until no piece is longer than the limit.
        let mut detailed_poly = Polyline::new();
        detailed_poly.append_point(*poly.first_point());
        for l in poly.lines() {
            split_line_to_max_length(&l, slope_max_segment_length, &mut detailed_poly);
        }

        self.starts.push(ExtrusionPathSloped::new(
            ExtrusionPath::with_polyline(detailed_poly.clone(), path),
            Slope {
                z_ratio: ratio_begin,
                e_ratio: ratio_begin,
            },
            Slope {
                z_ratio: ratio_end,
                e_ratio: ratio_end,
            },
        ));

        if crate::libslic3r::is_approx_f64(ratio_end, 1., crate::libslic3r::EPSILON) && seam_gap > 0. {
            // Remove the segments that have no extrusion.
            let seg_length = detailed_poly.length();
            if seg_length > seam_gap {
                // Split the segment and remove the last `seam_gap` bit.
                if let Some((head, _tail)) = detailed_poly.split_at_length(seg_length - seam_gap) {
                    detailed_poly = head;
                }
                ratio_end = lerp(ratio_begin, ratio_end, (seg_length - seam_gap) / seg_length);
                debug_assert!(1. - ratio_end > -crate::libslic3r::EPSILON);
            } else {
                // Remove the entire segment.
                detailed_poly.clear();
            }
        }
        if !detailed_poly.points.is_empty() {
            self.ends.push(ExtrusionPathSloped::new(
                ExtrusionPath::with_polyline(detailed_poly, path),
                Slope {
                    z_ratio: 1.,
                    e_ratio: 1. - ratio_begin,
                },
                Slope {
                    z_ratio: 1.,
                    e_ratio: 1. - ratio_end,
                },
            ));
        }
    }

    /// `ExtrusionLoopSloped::role()` — inherited from `ExtrusionLoop`, so it is
    /// the role of the first **flat** path, and `None` when the whole loop is
    /// sloped. [`Self::clip_front`] branches on it.
    #[inline]
    pub fn role(&self) -> ExtrusionRole {
        self.base.role()
    }

    /// `ExtrusionLoopSloped::get_all_paths()`: starts, then the flat middle,
    /// then ends. This is also the emission order.
    pub fn get_all_paths(&self) -> Vec<LoopPathRef<'_>> {
        let mut r = Vec::with_capacity(self.starts.len() + self.base.paths.len() + self.ends.len());
        r.extend(self.starts.iter().map(LoopPathRef::Sloped));
        r.extend(self.base.paths.iter().map(LoopPathRef::Flat));
        r.extend(self.ends.iter().map(LoopPathRef::Sloped));
        r
    }

    /// `ExtrusionLoopSloped::clip_slope(distance, inter_perimeter)`.
    ///
    /// `inter_perimeter` is accepted and ignored upstream; it is left off this
    /// signature rather than carried as a dead parameter.
    pub fn clip_slope(&mut self, distance: f64) {
        self.clip_end(distance);
        self.clip_front(distance * 2.);
    }

    /// `ExtrusionLoopSloped::clip_end(distance)`: shorten the falling ramp.
    pub fn clip_end(&mut self, distance: f64) {
        let mut clip_dist = distance;
        while clip_dist > 0. && !self.ends.is_empty() {
            let len = self.ends.last().unwrap().path.length();
            if len <= clip_dist {
                self.ends.pop();
                clip_dist -= len;
            } else {
                self.ends.last_mut().unwrap().path.polyline.clip_end(clip_dist);
                break;
            }
        }
    }

    /// `ExtrusionLoopSloped::clip_front(distance)`: shorten the rising ramp.
    ///
    /// Two upstream quirks are preserved verbatim, both pinned by
    /// `tests::clip_front_*`:
    ///
    /// * For an inner wall (`erPerimeter`) the caller's `distance` is discarded
    ///   entirely and replaced by `scale_(slope_path_length()) *
    ///   slope_inner_outer_wall_gap` — the only use of
    ///   [`SLOPE_INNER_OUTER_WALL_GAP`].
    /// * The `while` condition tests the **argument** `distance`, not the
    ///   running budget `clip_dist`. The budget is what decrements, so once it
    ///   is spent the loop still runs one more time, falls into the `else`
    ///   branch, clips by a non-positive distance (a no-op) and breaks. The
    ///   observable result matches testing `clip_dist`, but the loop is
    ///   transcribed as written.
    pub fn clip_front(&mut self, distance: f64) {
        let mut clip_dist = distance;
        if self.role() == ExtrusionRole::Perimeter {
            clip_dist = scale_(self.slope_path_length()) * SLOPE_INNER_OUTER_WALL_GAP;
        }

        while distance > 0. && !self.starts.is_empty() {
            let len = self.starts[0].path.length();
            if len <= clip_dist {
                self.starts.remove(0);
                clip_dist -= len;
            } else {
                let polyline = &mut self.starts[0].path.polyline;
                polyline.reverse();
                polyline.clip_end(clip_dist);
                polyline.reverse();
                break;
            }
        }
    }

    /// `ExtrusionLoopSloped::slope_path_length()`: the rising ramp's length in
    /// millimetres.
    pub fn slope_path_length(&self) -> f64 {
        self.starts.iter().map(|s| unscale_(s.path.length())).sum()
    }
}

/// The `handle_line` recursion of `ExtrusionLoopSloped`'s `add_slop`: append
/// `line.b` when the line is short enough, otherwise halve it and recurse into
/// both halves in order.
///
/// The degenerate guard is ours: upstream recurses unconditionally, so a
/// `max_length` below one scaled unit would split forever on a segment whose
/// midpoint truncates onto an endpoint. Stopping there appends `b` — the same
/// output the recursion would produce if it could terminate — instead of
/// overflowing the stack. `max_length` is `scale_(slope_min_length /
/// seam_slope_steps)`, so this is only reachable with a pathological profile.
fn split_line_to_max_length(line: &crate::line::Line, max_length: f64, dst: &mut Polyline) {
    if line.length() <= max_length {
        dst.append_point(line.b);
        return;
    }
    let mid = line.midpoint();
    if mid == line.a || mid == line.b {
        dst.append_point(line.b);
        return;
    }
    split_line_to_max_length(&crate::line::Line::new(line.a, mid), max_length, dst);
    split_line_to_max_length(&crate::line::Line::new(mid, line.b), max_length, dst);
}

/// `unscale(Point)`: scaled point to millimetres.
#[inline]
fn unscale_point(p: Point) -> crate::point::Vec2d {
    crate::point::unscale_vec2(p.as_vec2crd())
}

/// `Slic3r::prev_idx_modulo()`.
#[inline]
fn prev_idx_modulo(idx: usize, count: usize) -> usize {
    if idx == 0 {
        count - 1
    } else {
        idx - 1
    }
}

/// `Slic3r::next_idx_modulo()`.
#[inline]
fn next_idx_modulo(idx: usize, count: usize) -> usize {
    let idx = idx + 1;
    if idx == count {
        0
    } else {
        idx
    }
}

// ---------------------------------------------------------------------------
// ExtrusionEntity
// ---------------------------------------------------------------------------

/// `Slic3r::ExtrusionEntity`: the closed set of extrusion entity classes.
///
/// Upstream this is an abstract base class with virtual methods; the set of
/// concrete subclasses is closed, so it is an enum here and the virtual methods
/// become inherent methods dispatching over it.
#[derive(Debug, Clone, PartialEq)]
pub enum ExtrusionEntity {
    Path(ExtrusionPath),
    MultiPath(ExtrusionMultiPath),
    Loop(ExtrusionLoop),
    Collection(crate::extrusion_entity_collection::ExtrusionEntityCollection),
}

/// `ExtrusionEntitiesPtr`. Ownership is by value here, not by raw pointer.
pub type ExtrusionEntities = Vec<ExtrusionEntity>;

macro_rules! dispatch {
    ($self:expr, $me:ident => $body:expr) => {
        match $self {
            ExtrusionEntity::Path($me) => $body,
            ExtrusionEntity::MultiPath($me) => $body,
            ExtrusionEntity::Loop($me) => $body,
            ExtrusionEntity::Collection($me) => $body,
        }
    };
}

impl ExtrusionEntity {
    pub fn role(&self) -> ExtrusionRole {
        dispatch!(self, e => e.role())
    }

    pub fn is_collection(&self) -> bool {
        matches!(self, ExtrusionEntity::Collection(_))
    }

    pub fn is_loop(&self) -> bool {
        matches!(self, ExtrusionEntity::Loop(_))
    }

    pub fn can_reverse(&self) -> bool {
        match self {
            ExtrusionEntity::Path(p) => p.can_reverse(),
            ExtrusionEntity::MultiPath(p) => p.can_reverse(),
            ExtrusionEntity::Loop(l) => l.can_reverse(),
            ExtrusionEntity::Collection(c) => c.can_reverse(),
        }
    }

    /// `ExtrusionEntity::can_sort()`: only `ExtrusionEntityCollection` overrides it.
    pub fn can_sort(&self) -> bool {
        match self {
            ExtrusionEntity::Collection(c) => c.can_sort(),
            _ => true,
        }
    }

    pub fn set_reverse(&mut self) {
        match self {
            ExtrusionEntity::Path(p) => p.set_reverse(),
            ExtrusionEntity::MultiPath(p) => p.set_reverse(),
            // `ExtrusionLoop` does not override `set_reverse()`.
            ExtrusionEntity::Loop(_) => {}
            ExtrusionEntity::Collection(c) => c.set_reverse(),
        }
    }

    pub fn reverse(&mut self) {
        dispatch!(self, e => e.reverse())
    }

    pub fn first_point(&self) -> Point {
        dispatch!(self, e => e.first_point())
    }

    pub fn last_point(&self) -> Point {
        dispatch!(self, e => e.last_point())
    }

    pub fn polygons_covered_by_width_into(&self, out: &mut Polygons, scaled_epsilon: f32) {
        dispatch!(self, e => e.polygons_covered_by_width(out, scaled_epsilon))
    }

    pub fn polygons_covered_by_spacing_into(&self, out: &mut Polygons, scaled_epsilon: f32) {
        dispatch!(self, e => e.polygons_covered_by_spacing(out, scaled_epsilon))
    }

    pub fn polygons_covered_by_width(&self, scaled_epsilon: f32) -> Polygons {
        let mut out = Polygons::new();
        self.polygons_covered_by_width_into(&mut out, scaled_epsilon);
        out
    }

    pub fn polygons_covered_by_spacing(&self, scaled_epsilon: f32) -> Polygons {
        let mut out = Polygons::new();
        self.polygons_covered_by_spacing_into(&mut out, scaled_epsilon);
        out
    }

    pub fn min_mm3_per_mm(&self) -> f64 {
        dispatch!(self, e => e.min_mm3_per_mm())
    }

    /// `ExtrusionEntity::as_polyline()`. Upstream throws on a collection.
    pub fn as_polyline(&self) -> Option<Polyline> {
        match self {
            ExtrusionEntity::Path(p) => Some(p.as_polyline()),
            ExtrusionEntity::MultiPath(p) => Some(p.as_polyline()),
            ExtrusionEntity::Loop(l) => Some(l.as_polyline()),
            // "Calling as_polyline() on a ExtrusionEntityCollection"
            ExtrusionEntity::Collection(_) => None,
        }
    }

    pub fn collect_polylines(&self, dst: &mut Polylines) {
        dispatch!(self, e => e.collect_polylines(dst))
    }

    pub fn as_polylines(&self) -> Polylines {
        let mut dst = Polylines::new();
        self.collect_polylines(&mut dst);
        dst
    }

    pub fn collect_points(&self, dst: &mut Points) {
        dispatch!(self, e => e.collect_points(dst))
    }

    /// `ExtrusionEntity::length()`. Upstream throws on a collection.
    pub fn length(&self) -> Option<f64> {
        match self {
            ExtrusionEntity::Path(p) => Some(p.length()),
            ExtrusionEntity::MultiPath(p) => Some(p.length()),
            ExtrusionEntity::Loop(l) => Some(l.length()),
            // "Calling length() on a ExtrusionEntityCollection"
            ExtrusionEntity::Collection(_) => None,
        }
    }

    pub fn total_volume(&self) -> f64 {
        dispatch!(self, e => e.total_volume())
    }
}

impl From<ExtrusionPath> for ExtrusionEntity {
    fn from(p: ExtrusionPath) -> Self {
        ExtrusionEntity::Path(p)
    }
}
impl From<ExtrusionMultiPath> for ExtrusionEntity {
    fn from(p: ExtrusionMultiPath) -> Self {
        ExtrusionEntity::MultiPath(p)
    }
}
impl From<ExtrusionLoop> for ExtrusionEntity {
    fn from(l: ExtrusionLoop) -> Self {
        ExtrusionEntity::Loop(l)
    }
}

// ---------------------------------------------------------------------------
// Free append helpers (ExtrusionEntity.hpp)
// ---------------------------------------------------------------------------

/// `extrusion_paths_append(dst, polylines, role, mm3_per_mm, width, height)`.
/// Invalid polylines (fewer than two points) are skipped.
pub fn extrusion_paths_append(
    dst: &mut ExtrusionPaths,
    polylines: Vec<Polyline>,
    role: ExtrusionRole,
    mm3_per_mm: f64,
    width: f32,
    height: f32,
) {
    dst.reserve(polylines.len());
    for polyline in polylines {
        if polyline.is_valid() {
            let mut p = ExtrusionPath::new(role, mm3_per_mm, width, height);
            p.polyline = polyline;
            dst.push(p);
        }
    }
}

/// `extrusion_entities_append_paths(dst, polylines, role, mm3_per_mm, width, height, can_reverse)`.
pub fn extrusion_entities_append_paths(
    dst: &mut ExtrusionEntities,
    polylines: Vec<Polyline>,
    role: ExtrusionRole,
    mm3_per_mm: f64,
    width: f32,
    height: f32,
    can_reverse: bool,
) {
    dst.reserve(polylines.len());
    for polyline in polylines {
        if polyline.is_valid() {
            let mut p = if can_reverse {
                ExtrusionPath::new(role, mm3_per_mm, width, height)
            } else {
                ExtrusionPath::new_oriented(role, mm3_per_mm, width, height)
            };
            p.polyline = polyline;
            dst.push(ExtrusionEntity::Path(p));
        }
    }
}

/// BBS: `extrusion_entities_append_paths_with_wipe()` - a special extrusion path
/// with start and end wiping for half the spacing.
pub fn extrusion_entities_append_paths_with_wipe(
    dst: &mut ExtrusionEntities,
    polylines: Vec<Polyline>,
    role: ExtrusionRole,
    mm3_per_mm: f64,
    width: f32,
    height: f32,
) {
    dst.reserve(polylines.len());
    let mut last_end_point = Point::new(0, 0);
    let mut last_end_point_valid = false;
    let mut multi_path = ExtrusionMultiPath::new();
    for polyline in polylines {
        if !polyline.is_valid() {
            continue;
        }
        if last_end_point_valid {
            let temp = polyline.points[0] - last_end_point;
            let norm = ((temp.x as f64) * (temp.x as f64) + (temp.y as f64) * (temp.y as f64)).sqrt();
            if norm <= 3. * scaled(f64::from(width)) as f64 {
                let mut p = ExtrusionPath::new_no_extrusion(role, mm3_per_mm, width, height, true);
                p.polyline = Polyline::from_two_points(last_end_point, polyline.points[0]);
                multi_path.paths.push(p);
            } else {
                dst.push(ExtrusionEntity::MultiPath(std::mem::take(&mut multi_path)));
                multi_path = ExtrusionMultiPath::new();
            }
        }
        let mut p = ExtrusionPath::new(role, mm3_per_mm, width, height);
        p.polyline = polyline;
        multi_path.paths.push(p);
        last_end_point_valid = true;
        last_end_point = *multi_path.paths.last().unwrap().polyline.points.last().unwrap();
    }
    if !multi_path.is_empty() {
        dst.push(ExtrusionEntity::MultiPath(multi_path));
    }
    dst.shrink_to_fit();
}

/// `extrusion_entities_append_loops(dst, loops, role, mm3_per_mm, width, height)`.
pub fn extrusion_entities_append_loops(
    dst: &mut ExtrusionEntities,
    loops: Vec<Polygon>,
    role: ExtrusionRole,
    mm3_per_mm: f64,
    width: f32,
    height: f32,
) {
    dst.reserve(loops.len());
    for poly in loops {
        if poly.is_valid() {
            let mut path = ExtrusionPath::new(role, mm3_per_mm, width, height);
            path.polyline.points = poly.points;
            let first = path.polyline.points[0];
            path.polyline.points.push(first);
            dst.push(ExtrusionEntity::Loop(ExtrusionLoop::from_path(
                path,
                ExtrusionLoopRole::Default,
            )));
        }
    }
}

/// `extrusion_entities_append_loops_and_paths()`: closed polylines become loops,
/// open ones become paths.
pub fn extrusion_entities_append_loops_and_paths(
    dst: &mut ExtrusionEntities,
    polylines: Vec<Polyline>,
    role: ExtrusionRole,
    mm3_per_mm: f64,
    width: f32,
    height: f32,
) {
    dst.reserve(polylines.len());
    for polyline in polylines {
        if !polyline.is_valid() {
            continue;
        }
        if polyline.is_closed() {
            let mut path = ExtrusionPath::new(role, mm3_per_mm, width, height);
            path.polyline = polyline;
            dst.push(ExtrusionEntity::Loop(ExtrusionLoop::from_path(
                path,
                ExtrusionLoopRole::Default,
            )));
        } else {
            let mut path = ExtrusionPath::new(role, mm3_per_mm, width, height);
            path.polyline = polyline;
            dst.push(ExtrusionEntity::Path(path));
        }
    }
}

/// `unscale<double>(length())`, spelled out for the `total_volume()` helpers.
#[allow(dead_code)]
fn unscale_length(len: crate::libslic3r::CoordT) -> f64 {
    unscale(len)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::libslic3r::scaled;

    fn pt(x: f64, y: f64) -> Point {
        Point::new(scaled(x), scaled(y))
    }

    fn square_loop() -> ExtrusionLoop {
        // A closed unit square, counter clockwise, as a single path.
        let mut path = ExtrusionPath::new(ExtrusionRole::Perimeter, 0.05, 0.45, 0.2);
        path.polyline = Polyline::from_points(vec![
            pt(0., 0.),
            pt(10., 0.),
            pt(10., 10.),
            pt(0., 10.),
            pt(0., 0.),
        ]);
        ExtrusionLoop::from_path(path, ExtrusionLoopRole::Default)
    }

    #[test]
    fn path_length_and_volume() {
        let mut p = ExtrusionPath::new(ExtrusionRole::Perimeter, 0.05, 0.45, 0.2);
        p.polyline = Polyline::from_points(vec![pt(0., 0.), pt(10., 0.), pt(10., 10.)]);
        assert!((unscale_(p.length()) - 20.).abs() < 1e-6);
        assert!((p.total_volume() - 0.05 * 20.).abs() < 1e-6);
        assert_eq!(p.min_mm3_per_mm(), 0.05);
        assert!(!p.is_closed());
        assert!(p.can_reverse());
    }

    #[test]
    fn oriented_paths_cannot_be_reversed() {
        let p = ExtrusionPath::new_oriented(ExtrusionRole::Perimeter, 0.05, 0.45, 0.2);
        assert!(!p.can_reverse());
        let mut q = ExtrusionPath::new(ExtrusionRole::Perimeter, 0.05, 0.45, 0.2);
        assert!(q.can_reverse());
        q.set_reverse();
        assert!(!q.can_reverse());
    }

    #[test]
    fn path_reverse_reverses_the_polyline() {
        let mut p = ExtrusionPath::new(ExtrusionRole::Perimeter, 0.05, 0.45, 0.2);
        p.polyline = Polyline::from_points(vec![pt(0., 0.), pt(10., 0.), pt(10., 10.)]);
        let first = p.first_point();
        let last = p.last_point();
        p.reverse();
        assert_eq!(p.first_point(), last);
        assert_eq!(p.last_point(), first);
    }

    #[test]
    fn multipath_concatenates_and_drops_the_joints() {
        let mut a = ExtrusionPath::new(ExtrusionRole::Perimeter, 0.05, 0.45, 0.2);
        a.polyline = Polyline::from_points(vec![pt(0., 0.), pt(10., 0.)]);
        let mut b = ExtrusionPath::new(ExtrusionRole::Perimeter, 0.03, 0.45, 0.2);
        b.polyline = Polyline::from_points(vec![pt(10., 0.), pt(10., 10.)]);
        let mp = ExtrusionMultiPath::from_paths(vec![a, b]);
        assert_eq!(mp.as_polyline().points.len(), 3);
        assert!((unscale_(mp.length()) - 20.).abs() < 1e-6);
        // min_mm3_per_mm is the minimum over the paths.
        assert_eq!(mp.min_mm3_per_mm(), 0.03);
        assert_eq!(mp.role(), ExtrusionRole::Perimeter);
    }

    #[test]
    fn multipath_reverse_reverses_paths_and_their_order() {
        let mut a = ExtrusionPath::new(ExtrusionRole::Perimeter, 0.05, 0.45, 0.2);
        a.polyline = Polyline::from_points(vec![pt(0., 0.), pt(10., 0.)]);
        let mut b = ExtrusionPath::new(ExtrusionRole::Perimeter, 0.05, 0.45, 0.2);
        b.polyline = Polyline::from_points(vec![pt(10., 0.), pt(10., 10.)]);
        let mut mp = ExtrusionMultiPath::from_paths(vec![a, b]);
        let first = mp.first_point();
        let last = mp.last_point();
        mp.reverse();
        assert_eq!(mp.first_point(), last);
        assert_eq!(mp.last_point(), first);
    }

    #[test]
    fn loop_polygon_drops_the_closing_point() {
        let l = square_loop();
        assert_eq!(l.polygon().points.len(), 4);
        assert_eq!(l.first_point(), l.last_point());
        assert!(l.validate());
        assert!(!l.can_reverse());
        assert!((unscale_(l.length()) - 40.).abs() < 1e-6);
    }

    #[test]
    fn loop_winding_helpers() {
        let mut l = square_loop();
        assert!(l.is_counter_clockwise());
        assert!(l.make_clockwise());
        assert!(l.is_clockwise());
        // Already clockwise: no reversal, so the call reports false.
        assert!(!l.make_clockwise());
        assert!(l.make_counter_clockwise());
    }

    #[test]
    fn loop_split_at_vertex_rotates_the_loop() {
        let mut l = square_loop();
        assert!(l.split_at_vertex(pt(10., 10.), scaled(0.001) as f64));
        assert_eq!(l.first_point(), pt(10., 10.));
        assert_eq!(l.last_point(), pt(10., 10.));
        assert!(l.validate());
        // A point that is not on the loop leaves it alone.
        assert!(!l.split_at_vertex(pt(3., 7.), scaled(0.001) as f64));
    }

    /// `ExtrusionLoop::split_at` must leave a *loop*: the rotated result has to
    /// start and end at the split point and keep the loop's total length, no
    /// matter where the seam falls.
    ///
    /// This is the invariant `docs/ACCURACY.md` finding 1 is about — 400 of 400
    /// perimeter runs on M4-P1 end away from where they started.
    #[test]
    fn loop_split_at_preserves_length_and_closure() {
        let eps = scaled(0.001) as f64;
        for (name, seam) in [
            ("vertex", pt(10., 10.)),
            ("mid segment", pt(5., 10.)),
            ("first point", pt(0., 0.)),
            ("last point", pt(0., 10.)),
            ("off the loop", pt(11., 5.)),
        ] {
            let before = square_loop();
            let len_before = before.length();
            let mut l = before.clone();
            l.split_at(seam, false, eps);
            assert!(l.validate(), "{name}: the split produced an invalid loop");
            assert_eq!(
                l.first_point(),
                l.last_point(),
                "{name}: the loop no longer closes ({:?} .. {:?})",
                l.first_point(),
                l.last_point()
            );
            let d = (l.length() - len_before).abs();
            assert!(
                d < scaled(0.001) as f64,
                "{name}: length changed by {} scaled units",
                d
            );
        }
    }

    /// The seam actually lands where it was asked to: a mid-segment split point
    /// becomes the loop's start, and it is a real vertex of the rotated polyline.
    #[test]
    fn loop_split_at_starts_the_loop_at_the_seam() {
        let eps = scaled(0.001) as f64;
        let mut l = square_loop();
        let seam = pt(5., 10.);
        l.split_at(seam, false, eps);
        assert_eq!(l.first_point(), seam);
        assert_eq!(l.last_point(), seam);
    }

    #[test]
    fn entity_dispatch() {
        let e = ExtrusionEntity::Loop(square_loop());
        assert!(e.is_loop());
        assert!(!e.is_collection());
        assert!(!e.can_reverse());
        assert_eq!(e.role(), ExtrusionRole::Perimeter);
        assert_eq!(e.min_mm3_per_mm(), 0.05);
        // A loop's polyline is its polygon split at the first point.
        assert_eq!(e.as_polyline().unwrap().points.len(), 5);
        let mut pts = Points::new();
        e.collect_points(&mut pts);
        assert_eq!(pts.len(), 5);
    }

    #[test]
    fn polygons_covered_by_width_is_wider_than_by_spacing() {
        use crate::polygon::Polygon;
        let mut p = ExtrusionPath::new(ExtrusionRole::SolidInfill, 0.05, 0.45, 0.2);
        p.polyline = Polyline::from_points(vec![pt(0., 0.), pt(10., 0.)]);
        let area = |polys: &[Polygon]| -> f64 { polys.iter().map(|q| q.area().abs()).sum() };
        let mut w = Polygons::new();
        p.polygons_covered_by_width(&mut w, 0.);
        let mut s = Polygons::new();
        p.polygons_covered_by_spacing(&mut s, 0.);
        assert!(!w.is_empty() && !s.is_empty());
        // spacing = width - height * (1 - pi/4) < width.
        assert!(area(&s) < area(&w));
    }

    #[test]
    fn append_helpers_skip_invalid_polylines() {
        let mut dst = ExtrusionEntities::new();
        extrusion_entities_append_paths(
            &mut dst,
            vec![
                Polyline::from_points(vec![pt(0., 0.), pt(1., 0.)]),
                // A single point is not a valid polyline.
                Polyline::from_points(vec![pt(5., 5.)]),
            ],
            ExtrusionRole::InternalInfill,
            0.05,
            0.45,
            0.2,
            true,
        );
        assert_eq!(dst.len(), 1);

        let mut dst = ExtrusionEntities::new();
        extrusion_entities_append_loops_and_paths(
            &mut dst,
            vec![
                Polyline::from_points(vec![pt(0., 0.), pt(1., 0.), pt(1., 1.), pt(0., 0.)]),
                Polyline::from_points(vec![pt(0., 0.), pt(1., 0.)]),
            ],
            ExtrusionRole::InternalInfill,
            0.05,
            0.45,
            0.2,
        );
        assert!(dst[0].is_loop());
        assert!(!dst[1].is_loop());
    }

    // -----------------------------------------------------------------------
    // ExtrusionLoopSloped (the scarf joint seam)
    // -----------------------------------------------------------------------

    /// The `paths` a `GCode::extrude_loop` scarf branch would hand the
    /// constructor: one closed 40 mm square, as a single path.
    fn scarf_input(role: ExtrusionRole) -> ExtrusionPaths {
        let mut path = ExtrusionPath::new(role, 0.05, 0.45, 0.2);
        path.polyline = Polyline::from_points(vec![
            pt(0., 0.),
            pt(10., 0.),
            pt(10., 10.),
            pt(0., 10.),
            pt(0., 0.),
        ]);
        vec![path]
    }

    /// `GCode::extrude_loop`'s own arithmetic, so the tests below drive the
    /// constructor exactly the way the emitter does.
    fn build_scarf(
        paths: &ExtrusionPaths,
        seam_gap_mm: f64,
        min_length_mm: f64,
        steps: i32,
        start_slope_ratio: f64,
        role: ExtrusionLoopRole,
    ) -> ExtrusionLoopSloped {
        let loop_length: f64 = paths.iter().map(|p| unscale_(p.length())).sum();
        let slope_min_length = min_length_mm.min(loop_length);
        ExtrusionLoopSloped::new(
            paths,
            scale_(seam_gap_mm),
            slope_min_length,
            scale_(slope_min_length / f64::from(steps)),
            start_slope_ratio,
            role,
        )
    }

    #[test]
    fn the_scarf_ramp_rises_monotonically_over_the_configured_length() {
        let paths = scarf_input(ExtrusionRole::ExternalPerimeter);
        let scarf = build_scarf(&paths, 0., 20., 10, 0., ExtrusionLoopRole::Default);

        // The rising ramp runs for exactly `seam_slope_min_length` millimetres,
        // and the flat remainder is the rest of the 40 mm loop.
        let ramp_len: f64 = scarf.starts.iter().map(|s| unscale_(s.path.length())).sum();
        assert!(
            (ramp_len - 20.).abs() < 1e-6,
            "the rising ramp is {ramp_len} mm, not the configured 20 mm"
        );
        assert!((scarf.slope_path_length() - ramp_len).abs() < 1e-9);
        let flat_len: f64 = scarf.base.paths.iter().map(|p| unscale_(p.length())).sum();
        assert!(
            (ramp_len + flat_len - 40.).abs() < 1e-3,
            "ramp {ramp_len} + flat {flat_len} does not add up to the 40 mm loop"
        );

        // Z rises from the start ratio to 1 and never falls back.
        let mut z = f64::MIN;
        for s in &scarf.starts {
            assert!(s.slope_begin.z_ratio >= z, "the ramp's Z ratio fell back");
            assert!(
                s.slope_end.z_ratio >= s.slope_begin.z_ratio,
                "a ramp segment ends lower than it begins"
            );
            z = s.slope_end.z_ratio;
        }
        assert!(scarf.starts[0].slope_begin.z_ratio.abs() < 1e-12);
        assert!((z - 1.).abs() < 1e-9, "the ramp does not reach full height");

        // The falling ramp holds full Z and drops the extrusion rate instead.
        for e in &scarf.ends {
            assert_eq!(e.slope_begin.z_ratio, 1.);
            assert_eq!(e.slope_end.z_ratio, 1.);
            assert!(e.slope_end.e_ratio <= e.slope_begin.e_ratio);
        }
        // The two halves are complementary: what the rise leaves out, the fall
        // puts back.
        assert!((scarf.starts[0].slope_begin.e_ratio + scarf.ends[0].slope_begin.e_ratio - 1.).abs() < 1e-12);
    }

    /// `seam_slope_steps` is a budget on segment *length*: the ramp is split so
    /// that no piece is longer than `slope_min_length / steps`.
    #[test]
    fn seam_slope_steps_bounds_the_ramp_segment_length() {
        let paths = scarf_input(ExtrusionRole::ExternalPerimeter);
        for steps in [2, 5, 10, 40] {
            let scarf = build_scarf(&paths, 0., 20., steps, 0., ExtrusionLoopRole::Default);
            let max_segment = 20. / f64::from(steps);
            let mut count = 0;
            for s in &scarf.starts {
                for l in s.path.polyline.lines() {
                    count += 1;
                    let len = unscale_(l.length());
                    assert!(
                        len <= max_segment + 1e-6,
                        "steps={steps}: a ramp segment is {len} mm, over the {max_segment} mm budget"
                    );
                }
            }
            // Halving is recursive, so there are never fewer pieces than the
            // budget demands.
            assert!(
                count >= steps as usize,
                "steps={steps}: only {count} ramp segments"
            );
        }
    }

    /// `seam_slope_entire_loop` ramps the whole loop rather than the first
    /// `seam_slope_min_length` millimetres of it.
    #[test]
    fn the_entire_loop_can_be_the_ramp() {
        let paths = scarf_input(ExtrusionRole::ExternalPerimeter);
        let scarf = build_scarf(&paths, 0., 40., 10, 0., ExtrusionLoopRole::Default);
        assert!(scarf.base.paths.is_empty(), "nothing should be left flat");
        let ramp_len: f64 = scarf.starts.iter().map(|s| unscale_(s.path.length())).sum();
        assert!((ramp_len - 40.).abs() < 1e-3);
    }

    /// The upstream ordering quirk: `starts` is pushed before `detailed_poly` is
    /// trimmed, so the seam gap shortens the falling ramp only.
    #[test]
    fn the_seam_gap_shortens_the_falling_ramp_but_not_the_rising_one() {
        let paths = scarf_input(ExtrusionRole::ExternalPerimeter);
        let gap = 2.0;
        let scarf = build_scarf(&paths, gap, 20., 10, 0., ExtrusionLoopRole::Default);

        let rise: f64 = scarf.starts.iter().map(|s| unscale_(s.path.length())).sum();
        let fall: f64 = scarf.ends.iter().map(|s| unscale_(s.path.length())).sum();
        assert!((rise - 20.).abs() < 1e-6, "the rising ramp was trimmed too");
        assert!(
            (fall - (20. - gap)).abs() < 1e-3,
            "the falling ramp is {fall} mm, expected {} mm",
            20. - gap
        );
    }

    /// `get_all_paths` is the emission order: rise, flat middle, fall.
    #[test]
    fn get_all_paths_orders_the_rise_the_middle_and_the_fall() {
        let paths = scarf_input(ExtrusionRole::ExternalPerimeter);
        let scarf = build_scarf(&paths, 0., 20., 10, 0., ExtrusionLoopRole::Default);
        let all = scarf.get_all_paths();
        assert_eq!(
            all.len(),
            scarf.starts.len() + scarf.base.paths.len() + scarf.ends.len()
        );

        let sloped: Vec<bool> = all.iter().map(|p| p.sloped().is_some()).collect();
        let flat_start = scarf.starts.len();
        let flat_end = flat_start + scarf.base.paths.len();
        assert!(sloped[..flat_start].iter().all(|&s| s));
        assert!(sloped[flat_start..flat_end].iter().all(|&s| !s));
        assert!(sloped[flat_end..].iter().all(|&s| s));

        // The rise starts where the loop starts, and so does the fall: the two
        // are laid on top of each other, which is what makes the joint.
        assert_eq!(all[0].path().first_point(), paths[0].polyline.points[0]);
        assert_eq!(scarf.ends[0].path.polyline.points[0], paths[0].polyline.points[0]);
    }

    /// `clip_end` eats the falling ramp from its far end, path by path.
    #[test]
    fn clip_end_shortens_the_falling_ramp_from_the_end() {
        let paths = scarf_input(ExtrusionRole::ExternalPerimeter);
        let mut scarf = build_scarf(&paths, 0., 20., 10, 0., ExtrusionLoopRole::Default);
        let before: f64 = scarf.ends.iter().map(|s| unscale_(s.path.length())).sum();
        scarf.clip_end(scale_(3.0));
        let after: f64 = scarf.ends.iter().map(|s| unscale_(s.path.length())).sum();
        assert!(
            (before - after - 3.0).abs() < 1e-3,
            "clip_end removed {} mm, not 3 mm",
            before - after
        );
    }

    /// The preserved `clip_front` quirk. For an **outer** wall the argument is
    /// the budget; for an **inner** wall it is thrown away and replaced by
    /// `slope_path_length() * SLOPE_INNER_OUTER_WALL_GAP`, which is what offsets
    /// the two walls' joints from each other.
    #[test]
    fn clip_front_ignores_its_argument_on_an_inner_wall() {
        // Outer wall: the argument is honoured.
        let outer = scarf_input(ExtrusionRole::ExternalPerimeter);
        let mut scarf = build_scarf(&outer, 0., 20., 10, 0., ExtrusionLoopRole::Default);
        let before = scarf.slope_path_length();
        scarf.clip_front(scale_(3.0));
        assert!(
            (before - scarf.slope_path_length() - 3.0).abs() < 1e-3,
            "an outer wall's front clip did not use its argument"
        );

        // Inner wall: the same argument, a completely different amount removed.
        let inner = scarf_input(ExtrusionRole::Perimeter);
        let mut scarf = build_scarf(&inner, 0., 20., 10, 0., ExtrusionLoopRole::Default);
        // `role()` is the flat remainder's role, which is what upstream tests.
        assert_eq!(scarf.role(), ExtrusionRole::Perimeter);
        let before = scarf.slope_path_length();
        scarf.clip_front(scale_(3.0));
        let removed = before - scarf.slope_path_length();
        assert!(
            (removed - before * SLOPE_INNER_OUTER_WALL_GAP).abs() < 1e-3,
            "an inner wall's front clip removed {removed} mm, expected {} mm",
            before * SLOPE_INNER_OUTER_WALL_GAP
        );
    }

    /// `clip_front(0)` must do nothing at all: the loop is never entered, which
    /// is the one case where testing `distance` instead of `clip_dist` shows.
    #[test]
    fn clip_front_with_a_zero_distance_is_a_no_op() {
        let inner = scarf_input(ExtrusionRole::Perimeter);
        let mut scarf = build_scarf(&inner, 0., 20., 10, 0., ExtrusionLoopRole::Default);
        let before = scarf.starts.clone();
        scarf.clip_front(0.);
        assert_eq!(scarf.starts, before);
    }

    /// A non-zero `seam_slope_start_height` lifts the foot of the ramp, and the
    /// falling ramp's rate starts correspondingly lower.
    #[test]
    fn a_non_zero_start_height_lifts_the_foot_of_the_ramp() {
        let paths = scarf_input(ExtrusionRole::ExternalPerimeter);
        let scarf = build_scarf(&paths, 0., 20., 10, 0.5, ExtrusionLoopRole::Default);
        assert!((scarf.starts[0].slope_begin.z_ratio - 0.5).abs() < 1e-12);
        assert!((scarf.ends[0].slope_begin.e_ratio - 0.5).abs() < 1e-12);
    }
}
