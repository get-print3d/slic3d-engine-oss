//! Port of `class WipeTowerIntegration` and the static helpers it uses, from
//! libslic3r/GCode.{hpp,cpp} (OrcaSlicer v2.3.2), GCode.cpp:89-91, 401-411,
//! 489-492, 578-1391.
//!
//! The wipe tower generators (`gcode::wipe_tower`, `gcode::wipe_tower2`) write
//! every tool change in tower-local coordinates with three placeholders,
//! `[filament_end_gcode]`, `[change_filament_gcode]` and `[filament_start_gcode]`
//! (`[deretraction_from_wipe_tower_generator]` for the Prusa-style tower). This
//! half moves the result onto the plate (`post_process_wipe_tower_moves`),
//! renders the machine's `change_filament_gcode` with the per-change variables
//! (flush lengths, temperatures, travel points) and splices the three strings in.
//! The contract it implements is written down in `gcode/wipe_tower.rs`'s module
//! doc.
//!
//! It is a child module of `gcode::export` because upstream's class is a
//! `friend` of `GCode` and reaches into its private state (`m_writer`,
//! `m_wipe`, `m_toolchange_count`, `m_avoid_crossing_perimeters`).
//!
//! Not ported: the nozzle-change branch of `append_tcr` on a multi-nozzle
//! printer (`NozzleChangeResult` is never filled by the ported generator), and
//! `used_filament_length()` (unused upstream).

use crate::bounding_box::{BoundingBox, BoundingBoxf};
use crate::config::ConfigOption;
use crate::extrusion_role::ExtrusionRole;
use crate::gcode::gcode_writer::LiftType;
use crate::gcode::wipe_tower::{ToolChangeResult, WipeTower};
use crate::libslic3r::{scale_, unscale, CoordT, SlicingError, EPSILON};
use crate::point::{cross2, Point, Points, Vec2d, Vec2f, Vec3d};
use crate::polyline::Polyline;
use crate::print::Print;
use crate::print_config::{DynamicConfig, FullPrintConfig, PrintConfig, TimelapseType, WipeTowerType};

use super::{get_at_b, get_at_f64, get_at_i32, get_at_str, outer_wall_volumetric_speed, GCodeGenerator};

/// `g_purge_volume_one_time` (GCode.cpp:90).
const G_PURGE_VOLUME_ONE_TIME: f32 = 135.0;
/// `g_max_flush_count` (GCode.cpp:91).
const G_MAX_FLUSH_COUNT: i32 = 4;

/// `Eigen::Rotation2Df(alpha) * pt`.
fn rotate(pt: Vec2f, alpha: f32) -> Vec2f {
    let (s, c) = (alpha.sin(), alpha.cos());
    Vec2f::new(c * pt.x - s * pt.y, s * pt.x + c * pt.y)
}

/// `get_wipe_avoid_pos_x(wt_min, wt_max, offset)` (GCode.cpp:401-411).
fn get_wipe_avoid_pos_x(wt_min: Vec2f, wt_max: Vec2f, offset: f32) -> f32 {
    let left = 100.0f32;
    let right = 250.0f32;
    let default_value = 110.0f32;
    let a = wt_max.x + offset;
    let b = wt_min.x - offset;
    if a > left && a < right {
        return a;
    }
    if b > left && b < right {
        return b;
    }
    default_value
}

/// `wipe_tower_point_to_object_point(gcodegen, wipe_tower_pt)` (GCode.cpp:489-492):
/// `Point(scale_(x - origin.x), scale_(y - origin.y))`, and `Point(double, double)`
/// rounds.
fn wipe_tower_point_to_object_point(gcodegen: &GCodeGenerator, wipe_tower_pt: Vec2f) -> Point {
    Point::from_f64(
        scale_(wipe_tower_pt.x as f64 - gcodegen.origin.x),
        scale_(wipe_tower_pt.y as f64 - gcodegen.origin.y),
    )
}

/// `check_add_eol(str)`.
fn check_add_eol(s: &mut String) {
    if !s.is_empty() && !s.ends_with('\n') {
        s.push('\n');
    }
}

/// `get_extruder_index(config, filament_id)` (PrintConfig.cpp:84-90): the
/// 0-based extruder `filament_map` puts a filament on.
pub(super) fn get_extruder_index(config: &PrintConfig, filament_id: u32) -> usize {
    let map = config.filament_map();
    if (filament_id as usize) < map.len() {
        return (get_at_i32(map, filament_id as usize) - 1).max(0) as usize;
    }
    0
}

/// `custom_gcode_changes_tool(custom_gcode, tch_prefix, next_extruder)`
/// (GCode.cpp:228-252): does the user's G-code already contain a tool change to
/// `next_extruder` at the start of a line?
pub(super) fn custom_gcode_changes_tool(custom_gcode: &str, tch_prefix: &str, next_extruder: u32) -> bool {
    let bytes = custom_gcode.as_bytes();
    let mut ok = false;
    let mut from_pos = 0usize;
    while let Some(rel) = custom_gcode.get(from_pos..).and_then(|s| s.find(tch_prefix)) {
        let pos = from_pos + rel;
        if pos + 1 == custom_gcode.len() {
            break;
        }
        from_pos = pos + 1;
        // Only whitespace is allowed before the command.
        let mut only_space = true;
        let mut p = pos;
        while p > 0 {
            p -= 1;
            if bytes[p] == b'\n' {
                break;
            }
            if !(bytes[p] as char).is_whitespace() {
                only_space = false;
                break;
            }
        }
        if !only_space {
            continue;
        }
        // "we should also check that the extruder changes to what was expected":
        // `std::istringstream ss(custom_gcode.substr(from_pos)); ss >> num;`.
        // The stream starts one character past the prefix's *first* character.
        let rest = &custom_gcode[from_pos..];
        let trimmed = rest.trim_start();
        let digits: String = trimmed.chars().take_while(|c| c.is_ascii_digit()).collect();
        if let Ok(num) = digits.parse::<u32>() {
            ok = num == next_extruder;
        }
    }
    ok
}

/// The `fast_float::from_chars(c, c + sizeof(z_sub.c_str()), v)` idiom of
/// `GCodeProcessor::get_last_z_from_gcode`: at most eight characters are read
/// (the size of a pointer, not of the string), and the value only counts when
/// the parse stops at an end of word.
fn parse_axis_value(line: &str, axis: &str) -> Option<f64> {
    let pos = line.find(axis)?;
    if pos + 2 >= line.len() {
        return None;
    }
    let sub = &line[pos + 2..];
    let window: &str = &sub[..sub.len().min(8)];
    let mut end = 0usize;
    let b = window.as_bytes();
    if end < b.len() && (b[end] == b'-' || b[end] == b'+') {
        end += 1;
    }
    let digits_start = end;
    while end < b.len() && (b[end].is_ascii_digit() || b[end] == b'.') {
        end += 1;
    }
    if end == digits_start {
        return None;
    }
    let v: f64 = window[..end].parse().ok()?;
    let next = sub.as_bytes().get(end).copied().unwrap_or(0);
    // `pend` points into the eight-character window; past it is the zero the
    // buffer is not guaranteed to hold, so only a real end of word counts.
    let next = if end >= window.len() && sub.len() > window.len() {
        b'x'
    } else {
        next
    };
    matches!(next, b' ' | b'\t' | b'\r' | b'\n' | 0 | b';').then_some(v)
}

/// The line normalisation both `get_last_*_from_gcode` apply: strip leading
/// spaces, then trailing `;`s, then trailing spaces.
fn normalized_lines(gcode: &str) -> impl Iterator<Item = &str> {
    // Only lines terminated by '\n' are parsed upstream.
    let complete = match gcode.rfind('\n') {
        Some(i) => &gcode[..i],
        None => "",
    };
    complete.split('\n').filter(|l| !l.is_empty()).map(|l| {
        let l = l.trim_start_matches(' ');
        let l = l.trim_end_matches(';');
        l.trim_end_matches(' ')
    })
}

/// `GCodeProcessor::get_last_z_from_gcode(gcode_str, z)`.
pub(super) fn get_last_z_from_gcode(gcode: &str) -> Option<f64> {
    let mut z = None;
    for line in normalized_lines(gcode) {
        if line.len() > 4
            && (line.starts_with("G0 ")
                || line.starts_with("G1 ")
                || line.starts_with("G2 ")
                || line.starts_with("G3 "))
        {
            if let Some(v) = parse_axis_value(line, " Z") {
                z = Some(v);
            }
        }
    }
    z
}

/// `GCodeProcessor::get_last_position_from_gcode(gcode_str, pos)`: the last X,
/// Y and Z each set by a `G0`..`G3`, in `float`.
pub(super) fn get_last_position_from_gcode(gcode: &str, pos: &mut [f32; 3]) -> bool {
    let mut changed = false;
    for line in normalized_lines(gcode) {
        if line.len() > 5
            && (line.starts_with("G0 ")
                || line.starts_with("G1 ")
                || line.starts_with("G2 ")
                || line.starts_with("G3 "))
        {
            for (i, axis) in [" X", " Y", " Z"].into_iter().enumerate() {
                if let Some(v) = parse_axis_value(line, axis) {
                    pos[i] = v as f32;
                    changed = true;
                }
            }
        }
    }
    changed
}

/// `GCodeProcessor::get_gcode_last_filament(gcode_str)`: the last `T<n>` line.
pub(super) fn get_gcode_last_filament(gcode: &str) -> i32 {
    let mut out = -1;
    let complete = match gcode.rfind('\n') {
        Some(i) => &gcode[..i],
        None => return -1,
    };
    for line in complete.split('\n') {
        let l = line.trim_matches(' ');
        if let Some(rest) = l.strip_prefix('T') {
            if let Ok(n) = rest.parse::<i32>() {
                if (0..255).contains(&n) {
                    out = n;
                }
            }
        }
    }
    out
}

/// `get_path_of_change_filament(print)` (GCode.cpp:97-205): the three travel
/// points a BBL printer's `change_filament_gcode` hands to `M620.1` on its
/// second tool change, routing the toolhead around the objects to the cutter.
pub(super) fn get_path_of_change_filament(print: &Print) -> Vec<Vec2d> {
    // "give safe value in case there is no start_end_points in config"
    let out_points = vec![Vec2d::new(54., 0.), Vec2d::new(54., 0.), Vec2d::new(54., 245.)];

    let points = print.config().start_end_points();
    if points.len() != 2 {
        return out_points;
    }
    let start_point = points[0];
    let end_point = points[1];

    // "the cutter area size(18, 28)"
    let excluse_area = print.config().bed_exclude_area();
    if excluse_area.len() != 4 {
        return out_points;
    }
    let cutter_area_x = excluse_area[2].x + 2.;
    let cutter_area_y = excluse_area[2].y + 2.;

    let start_x_position = start_point.x;
    let end_x_position = end_point.x;
    let end_y_position = end_point.y;

    let mut can_travel_form_left = true;

    // "step 1: get the x-range intervals of all objects"
    let mut object_intervals: Vec<(f64, f64)> = Vec::new();
    for object in print.objects() {
        let Some(model_object) = print.model_object_of(object) else {
            continue;
        };
        let bounding_box = model_object.bounding_box_exact();
        if bounding_box.min.x < start_x_position && bounding_box.min.y < cutter_area_y {
            can_travel_form_left = false;
        }
        let object_scope = (bounding_box.min.x - 2., bounding_box.max.x + 2.);
        if object_intervals.is_empty() {
            object_intervals.push(object_scope);
        } else {
            let mut new_object_intervals = Vec::new();
            let mut intervals_intersect = false;
            let mut new_merged_scope = (0., 0.);
            for &object_interval in &object_intervals {
                if object_interval.1 >= object_scope.0 && object_interval.0 <= object_scope.1 {
                    if intervals_intersect {
                        new_merged_scope = (
                            object_interval.0.min(new_merged_scope.0),
                            object_interval.1.max(new_merged_scope.1),
                        );
                    } else {
                        // "it is the first intersection"
                        new_merged_scope = (
                            object_interval.0.min(object_scope.0),
                            object_interval.1.max(object_scope.1),
                        );
                    }
                    intervals_intersect = true;
                } else {
                    new_object_intervals.push(object_interval);
                }
            }
            if intervals_intersect {
                new_object_intervals.push(new_merged_scope);
                object_intervals = new_object_intervals;
            } else {
                object_intervals.push(object_scope);
            }
        }
    }

    // "step 2: get the available x-range"
    object_intervals.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    let mut available_intervals: Vec<(f64, f64)> = Vec::new();
    let mut start_position = 0.;
    for interval in &object_intervals {
        if interval.0 > start_position {
            available_intervals.push((start_position, interval.0));
        }
        start_position = interval.1;
    }
    available_intervals.push((start_position, 255.));

    // "step 3: get the nearest path"
    let mut new_path = 255.;
    for available_interval in &available_intervals {
        if available_interval.0 > end_x_position {
            let distance = available_interval.0 - end_x_position;
            new_path = if (end_x_position - new_path).abs() < distance {
                new_path
            } else {
                available_interval.0
            };
            break;
        } else if available_interval.1 >= end_x_position {
            new_path = end_x_position;
            break;
        } else if !can_travel_form_left && available_interval.1 < start_x_position {
            continue;
        } else {
            new_path = available_interval.1;
        }
    }

    // "step 4: generate path points  (new_path == start_x_position means
    // not need to change path)"
    let _ = cutter_area_x;
    if new_path < start_x_position {
        vec![
            Vec2d::new(start_x_position, cutter_area_y),
            Vec2d::new(new_path, cutter_area_y),
            Vec2d::new(new_path, end_y_position),
        ]
    } else {
        vec![
            Vec2d::new(new_path, 0.),
            Vec2d::new(new_path, 0.),
            Vec2d::new(new_path, end_y_position),
        ]
    }
}

/// `class WipeTowerIntegration` (GCode.hpp:75-163).
#[derive(Debug, Clone)]
pub(crate) struct WipeTowerIntegration {
    wipe_tower_pos: Vec2f,
    wipe_tower_rotation: f32,
    extruder_offsets: Vec<Vec2d>,
    priming: Vec<ToolChangeResult>,
    tool_changes: Vec<Vec<ToolChangeResult>>,
    final_purge: ToolChangeResult,
    layer_idx: i32,
    tool_change_idx: usize,
    last_wipe_tower_print_z: f64,
    plate_origin: Vec3d,
    single_extruder_multi_material: bool,
    enable_timelapse_print: bool,
    enable_wrapping_detection: bool,
    is_first_print: bool,
    wipe_tower_depth: f32,
    wipe_tower_bbx: BoundingBoxf,
    rib_offset: Vec2f,
}

impl WipeTowerIntegration {
    /// `WipeTowerIntegration(print_config, plate_idx, plate_origin, priming,
    /// tool_changes, final_purge, slice_used_filaments)`.
    pub(crate) fn new(print: &Print, slice_used_filaments: &[u32]) -> Self {
        let config = print.config();
        let data = print.wipe_tower_data();
        let plate_idx = print.get_plate_index();
        // "initialize with the extruder offset of master extruder id"
        let offsets = config.extruder_offset();
        let offset_at = |i: i32| -> Vec2d {
            let i = i.max(0) as usize;
            offsets
                .get(i)
                .or(offsets.first())
                .copied()
                .unwrap_or(Vec2d::new(0., 0.))
        };
        let filament_map = config.filament_map();
        let mut extruder_offsets = vec![offset_at(config.master_extruder_id() - 1); filament_map.len()];
        for (idx, &m) in filament_map.iter().enumerate() {
            extruder_offsets[idx] = offset_at(m - 1);
        }
        Self {
            wipe_tower_pos: Vec2f::new(
                get_at_f64(config.wipe_tower_x(), plate_idx) as f32,
                get_at_f64(config.wipe_tower_y(), plate_idx) as f32,
            ),
            wipe_tower_rotation: config.wipe_tower_rotation_angle() as f32,
            extruder_offsets,
            priming: data.priming.clone(),
            tool_changes: data.tool_changes.clone(),
            final_purge: data.final_purge.clone().unwrap_or_default(),
            layer_idx: -1,
            tool_change_idx: 0,
            last_wipe_tower_print_z: 0.,
            plate_origin: print.get_plate_origin(),
            single_extruder_multi_material: config.single_extruder_multi_material(),
            enable_timelapse_print: config.timelapse_type() == TimelapseType::Smooth,
            enable_wrapping_detection: config.enable_wrapping_detection()
                && config.wrapping_exclude_area().len() > 2
                && slice_used_filaments.len() <= 1,
            is_first_print: true,
            wipe_tower_depth: 0.,
            wipe_tower_bbx: BoundingBoxf::default(),
            rib_offset: Vec2f::new(0., 0.),
        }
    }

    /// `next_layer()`.
    pub(crate) fn next_layer(&mut self) {
        self.layer_idx += 1;
        self.tool_change_idx = 0;
    }

    pub(crate) fn is_first_print(&self) -> bool {
        self.is_first_print
    }

    pub(crate) fn set_is_first_print(&mut self, is: bool) {
        self.is_first_print = is;
    }

    pub(crate) fn enable_timelapse_print(&self) -> bool {
        self.enable_timelapse_print
    }

    pub(crate) fn set_wipe_tower_depth(&mut self, depth: f32) {
        self.wipe_tower_depth = depth;
    }

    pub(crate) fn set_wipe_tower_bbx(&mut self, bbx: BoundingBoxf) {
        self.wipe_tower_bbx = bbx;
    }

    pub(crate) fn set_rib_offset(&mut self, rib_offset: Vec2f) {
        self.rib_offset = rib_offset;
    }

    /// `transform_wt_pt` of `append_tcr`: rotated, then moved to the tower's
    /// position plus the rib offset.
    fn transform_wt_pt(&self, pt: Vec2f) -> Vec2f {
        let alpha = self.wipe_tower_rotation / 180.0 * std::f32::consts::PI;
        rotate(pt, alpha) + self.wipe_tower_pos + self.rib_offset
    }

    /// `generate_path_to_wipe_tower(start_pos, end_pos, avoid_polygon,
    /// printer_bbx)` (GCode.cpp:581-697): a travel around the tower's box (grown
    /// by 2 mm) from where `change_filament_gcode` left the toolhead to the
    /// tower's start point, so the nozzle does not cross the tower.
    fn generate_path_to_wipe_tower(
        &self,
        start_pos: Point,
        end_pos: Point,
        avoid_polygon: &BoundingBox,
        printer_bbx: &BoundingBox,
    ) -> Polyline {
        let mut res = Polyline::new();
        // "offset distance": `scaled(2.f)` truncates the float division.
        let alpha: CoordT = (2.0f32 / crate::libslic3r::scaling_factor() as f32) as CoordT;
        let mut avoid_polygon_inner = *avoid_polygon;
        avoid_polygon_inner.offset(alpha as f64);
        let width = avoid_polygon_inner.max.x - avoid_polygon_inner.min.x;
        let bed_polygon = printer_bbx.polygon();
        // "the first print direction of end_pos."
        let mut v = Vec2d::new(1., 0.);
        if (end_pos.x - avoid_polygon_inner.min.x).abs() < width / 2 {
            v = Vec2d::new(-1., 0.);
        }
        // "Judge whether the avoid_polygon_inner is outside the printer_bbx."
        let avoid_points: Points = avoid_polygon_inner.polygon().points;
        let bed_path: Vec<slic3r_clipper::IntPoint2> = bed_polygon
            .points
            .iter()
            .map(|p| slic3r_clipper::IntPoint2::new(p.x, p.y))
            .collect();
        let is_bbx_in_bed = avoid_points.iter().all(|p| {
            slic3r_clipper::point_in_polygon(&slic3r_clipper::IntPoint2::new(p.x, p.y), &bed_path) == 1
        });
        if !is_bbx_in_bed {
            res.points.push(end_pos);
            return res;
        }
        let unscaled = |p: Point| Vec2d::new(unscale(p.x), unscale(p.y));
        // "Ray-Line Segment Intersection"
        let ray_intersection_line = |a: Vec2d, v1: Vec2d, b: Vec2d, c: Vec2d| -> Option<Point> {
            let v2 = c - b;
            let denom = cross2(v1, v2);
            if denom.abs() < EPSILON {
                return None;
            }
            let v12 = a - b;
            let nume_a = cross2(v2, v12);
            let nume_b = cross2(v1, v12);
            let t1 = nume_a / denom;
            let t2 = nume_b / denom;
            if t1 >= 0. && (0. ..=1.).contains(&t2) {
                let r = a + v1 * t1;
                // `scaled(Vec2d)` truncates.
                return Some(Point::new(scale_(r.x) as CoordT, scale_(r.y) as CoordT));
            }
            None
        };
        #[derive(Clone, Copy)]
        struct InterInfo {
            inter_idx0: i32,
            inter_p: Point,
        }
        let calc_path_len = |points: &Points, beg_info: InterInfo, end_info: InterInfo, is_add: bool| {
            let n = points.len();
            let beg = if is_add {
                (beg_info.inter_idx0 as usize + 1) % n
            } else {
                beg_info.inter_idx0 as usize
            };
            let end = if is_add {
                end_info.inter_idx0 as usize
            } else {
                (end_info.inter_idx0 as usize + 1) % n
            };
            let mut i = beg;
            let mut len = 0.0f64;
            let mut path: Vec<Point> = vec![beg_info.inter_p];
            len += (unscaled(beg_info.inter_p) - unscaled(points[beg])).squared_norm();
            while i != end {
                let ni = if is_add { (i + 1) % n } else { (i + n - 1) % n };
                let a = unscaled(points[i]);
                let b = unscaled(points[ni]);
                len += (a - b).squared_norm();
                path.push(points[i]);
                i = ni;
            }
            path.push(points[end]);
            path.push(end_info.inter_p);
            len += (unscaled(end_info.inter_p) - unscaled(points[end])).squared_norm();
            (path, len)
        };
        // "calculate the intersection point of end_pos along vector v with the
        // avoid_polygon."
        let mut inter_info = InterInfo {
            inter_idx0: -1,
            inter_p: Point::new(0, 0),
        };
        for i in 0..avoid_points.len() {
            let a = avoid_points[i];
            let b = avoid_points[(i + 1) % avoid_points.len()];
            if let Some(p) = ray_intersection_line(unscaled(end_pos), v, unscaled(a), unscaled(b)) {
                inter_info = InterInfo {
                    inter_idx0: i as i32,
                    inter_p: p,
                };
                break;
            }
        }
        if inter_info.inter_idx0 == -1 {
            res.points.push(end_pos);
            return res;
        }
        // "calculate the other intersection of start_to_p with the avoid_polygon."
        let mut inter_info2 = InterInfo {
            inter_idx0: -1,
            inter_p: Point::new(0, 0),
        };
        let start_to_p = (unscaled(start_pos), unscaled(inter_info.inter_p));
        for i in 0..avoid_points.len() {
            if i as i32 == inter_info.inter_idx0 {
                continue;
            }
            let a = unscaled(avoid_points[i]);
            let b = unscaled(avoid_points[(i + 1) % avoid_points.len()]);
            if let Some(inter) = crate::line::line_alg::intersection(start_to_p.0, start_to_p.1, a, b) {
                inter_info2 = InterInfo {
                    inter_idx0: i as i32,
                    inter_p: Point::new(scale_(inter.x) as CoordT, scale_(inter.y) as CoordT),
                };
                break;
            }
        }
        // "if p_ does not exist, go directly to p. else p travels along the
        // shorter path on the wipe_tower_offset_polygon to p_"
        if inter_info2.inter_idx0 == -1 {
            res.points.push(inter_info.inter_p);
        } else {
            let (path1, len1) = calc_path_len(&avoid_points, inter_info2, inter_info, true);
            let (path2, len2) = calc_path_len(&avoid_points, inter_info2, inter_info, false);
            let path = if len1 < len2 { path1 } else { path2 };
            res.points.extend(path);
        }
        res.points.push(end_pos);
        res
    }

    /// `post_process_wipe_tower_moves(tcr, translation, angle)`
    /// (GCode.cpp:1184-1266).
    fn post_process_wipe_tower_moves(
        &self,
        tcr: &ToolChangeResult,
        translation: Vec2f,
        angle: f32,
    ) -> String {
        let offset_of = |tool: i32| -> Vec2f {
            let o = self
                .extruder_offsets
                .get(tool.max(0) as usize)
                .copied()
                .unwrap_or(Vec2d::new(0., 0.));
            Vec2f::new(o.x as f32, o.y as f32)
        };
        let mut extruder_offset = if self.single_extruder_multi_material {
            offset_of(0)
        } else {
            offset_of(tcr.initial_tool)
        };

        let mut gcode_out = String::new();
        let mut pos = tcr.start_pos;
        let trans_pos = |p: Vec2f| rotate(p, angle) + translation;
        let mut transformed_pos = trans_pos(pos);
        let mut old_pos = Vec2f::new(-1000.1, -1000.1);

        // `while (gcode_str) { std::getline(gcode_str, line); ... }` reads one
        // more, empty, line after a trailing newline, and writes it back out.
        for raw in tcr.gcode.split('\n') {
            let mut line = raw.to_string();
            // "All G1 commands should be translated and rotated. X and Y coords
            // are only pushed to the output when they differ from last time. WT
            // generator can override this by appending the never_skip_tag"
            if line.starts_with("G1 ") || line.starts_with("G2 ") || line.starts_with("G3 ") {
                let cur_gcode_start = line[..3].to_string();
                let mut never_skip = false;
                if let Some(it) = line.find(WipeTower::never_skip_tag()) {
                    // "remove the tag and remember we saw it":
                    // `line.erase(it, it + tag.size())` erases to the end.
                    never_skip = true;
                    line.truncate(it);
                }
                let mut line_out = String::new();
                let chars: Vec<char> = line.chars().collect();
                let mut i = 0;
                while i < chars.len() {
                    let ch = chars[i];
                    if ch == 'X' || ch == 'Y' {
                        // `line_str >> pos.x()` with `noskipws`: a float read.
                        let mut j = i + 1;
                        while j < chars.len()
                            && (chars[j].is_ascii_digit() || matches!(chars[j], '.' | '-' | '+' | 'e' | 'E'))
                        {
                            j += 1;
                        }
                        let v: f32 = chars[i + 1..j].iter().collect::<String>().parse().unwrap_or(0.0);
                        if ch == 'X' {
                            pos.x = v;
                        } else {
                            pos.y = v;
                        }
                        i = j;
                    } else {
                        line_out.push(ch);
                        i += 1;
                    }
                }
                transformed_pos = trans_pos(pos);
                if transformed_pos != old_pos || never_skip {
                    let mut head = cur_gcode_start.clone();
                    if transformed_pos.x != old_pos.x || never_skip {
                        head += &format!(" X{:.3}", (transformed_pos.x - extruder_offset.x) as f64);
                    }
                    if transformed_pos.y != old_pos.y || never_skip {
                        head += &format!(" Y{:.3}", (transformed_pos.y - extruder_offset.y) as f64);
                    }
                    head.push(' ');
                    // `line.replace(line.find(cur_gcode_start), 3, oss.str())`.
                    line = if let Some(p) = line_out.find(&cur_gcode_start) {
                        format!("{}{}{}", &line_out[..p], head, &line_out[p + 3..])
                    } else {
                        line_out
                    };
                    old_pos = transformed_pos;
                }
            }

            gcode_out.push_str(&line);
            gcode_out.push('\n');

            // "If this was a toolchange command, we should change current
            // extruder offset"
            if line == "[change_filament_gcode]" {
                if !self.single_extruder_multi_material {
                    extruder_offset = offset_of(tcr.new_tool);
                    // "If the extruder offset changed, add an extra move so
                    // everything is continuous"
                    if extruder_offset != offset_of(tcr.initial_tool) {
                        gcode_out += &format!(
                            "G1 X{:.3} Y{:.3}\n",
                            (transformed_pos.x - extruder_offset.x) as f64,
                            (transformed_pos.y - extruder_offset.y) as f64
                        );
                    }
                }
                old_pos = Vec2f::new(-1000.1, -1000.1);
                pos = tcr.tool_change_start_pos;
                transformed_pos = pos;
            }
        }
        // `std::getline` yields no final empty line for a stream that ends
        // without one, but does for one that ends in '\n'; `split` matches the
        // latter and over-counts the former by nothing, since `gcode` always
        // ends in a newline here except when empty.
        if tcr.gcode.is_empty() {
            gcode_out.clear();
        }
        gcode_out
    }

    /// `append_tcr(gcodegen, tcr, new_filament_id, z)` (GCode.cpp:699-1051): the
    /// Bambu Lab tool change.
    fn append_tcr(
        &self,
        gcodegen: &mut GCodeGenerator,
        print: &Print,
        tcr: &ToolChangeResult,
        new_filament_id: i32,
        z_in: f64,
    ) -> Result<String, SlicingError> {
        if new_filament_id != -1 && new_filament_id != tcr.new_tool {
            return Err(SlicingError::InvalidArgument(
                "Error: WipeTowerIntegration::append_tcr was asked to do a toolchange it didn't expect."
                    .into(),
            ));
        }
        let new_filament = new_filament_id.max(0) as u32;
        let _new_extruder_id = get_extruder_index(print.config(), new_filament);
        let is_nozzle_change =
            !tcr.nozzle_change_result.gcode.is_empty() && gcodegen.config.nozzle_diameter().len() > 1;

        let mut gcode = String::new();

        let alpha = self.wipe_tower_rotation / 180.0 * std::f32::consts::PI;
        let mut start_pos = tcr.start_pos;
        let mut end_pos = tcr.end_pos;
        let mut tool_change_start_pos = start_pos;
        if tcr.is_tool_change {
            tool_change_start_pos = tcr.tool_change_start_pos;
        }
        if !tcr.priming {
            start_pos = self.transform_wt_pt(start_pos);
            end_pos = self.transform_wt_pt(end_pos);
            tool_change_start_pos = self.transform_wt_pt(tool_change_start_pos);
        }

        let wipe_tower_offset = (if tcr.priming {
            Vec2f::new(0., 0.)
        } else {
            self.wipe_tower_pos
        }) + self.rib_offset;
        let wipe_tower_rotation = if tcr.priming { 0.0 } else { alpha };

        let tcr_rotated_gcode =
            self.post_process_wipe_tower_moves(tcr, wipe_tower_offset, wipe_tower_rotation);

        // "BBS: add partplate logic"
        let plate_origin_2d = Vec2f::new(self.plate_origin.x as f32, self.plate_origin.y as f32);

        // "BBS: toolchange gcode will move to start_pos, so only perform movement
        // when printing sparse partition to support upper layer."
        if !tcr.priming && tcr.is_finish_first {
            // "Move over the wipe tower."
            gcode += &gcodegen.retract(false, false, LiftType::NormalLift, false, ExtrusionRole::None);
            gcodegen.avoid_crossing_perimeters.use_external_mp_once();
            let p = wipe_tower_point_to_object_point(gcodegen, start_pos + plate_origin_2d);
            gcode += &gcodegen.travel_to(p, ExtrusionRole::Mixed, "Travel to a Wipe Tower", None);
            gcode += &gcodegen.unretract();
        }

        // "BBS: if needed, write the gcode_label_objects_end then priming tower,
        // if the retract, didn't did it."
        gcodegen.writer.add_object_end_labels(&mut gcode);

        let current_z = gcodegen.writer.get_position().z;
        // "in case no specific z was provided, print at current_z pos"
        let z = if z_in == -1. { current_z } else { z_in };
        if !is_approx(z, current_z) {
            gcode += &gcodegen.writer.retract(false, 0.);
            gcode += &gcodegen
                .writer
                .travel_to_z(z, "Travel down to the last wipe tower layer.", false);
            gcode += &gcodegen.writer.unretract();
        }

        // "Process the end filament gcode."
        let mut end_filament_gcode_str = String::new();
        if let Some(old_filament_id) = gcodegen.writer.filament().map(|f| f.id()) {
            // "Process the custom filament_end_gcode in case of
            // single_extruder_multi_material."
            let filament_end_gcode =
                get_at_str(gcodegen.config.filament_end_gcode(), old_filament_id as usize);
            if !filament_end_gcode.is_empty() {
                let mut config = DynamicConfig::new();
                config.set_key_value("layer_num", ConfigOption::Int(gcodegen.layer_index));
                end_filament_gcode_str = gcodegen.placeholder_parser_process_over(
                    "filament_end_gcode",
                    &filament_end_gcode,
                    old_filament_id,
                    Some(&config),
                );
                check_add_eol(&mut end_filament_gcode_str);
            }
        }

        // "BBS: increase toolchange count"
        gcodegen.toolchange_count += 1;

        let current_filament = gcodegen.writer.filament().map(|f| f.id() as usize).unwrap_or(0);
        let z_hope_type = get_at_i32(gcodegen.config.z_hop_types(), current_filament);
        // `ZHopType`: 0 auto, 1 normal, 2 slope, 3 spiral.
        let auto_lift_type = if matches!(z_hope_type, 0 | 2 | 3) {
            LiftType::SpiralLift
        } else {
            LiftType::NormalLift
        };

        // "BBS: should be placed before toolchange parsing"
        let mut toolchange_retract_str = gcodegen.retract(
            tcr.is_tool_change && !is_nozzle_change,
            false,
            auto_lift_type,
            true,
            ExtrusionRole::None,
        );
        check_add_eol(&mut toolchange_retract_str);

        // "Process the custom change_filament_gcode. If it is empty, provide a
        // simple Tn command to change the filament. Otherwise, leave control to
        // the user completely."
        let change_filament_gcode = gcodegen.config.change_filament_gcode().to_string();
        let is_used_travel_avoid_perimeter = gcodegen.config.prime_tower_skip_points();

        // "add nozzle change gcode into change filament gcode"
        if is_nozzle_change {
            let ncr = &tcr.nozzle_change_result;
            // "move to start_pos before nozzle change"
            let p = wipe_tower_point_to_object_point(
                gcodegen,
                self.transform_wt_pt(ncr.start_pos) + plate_origin_2d,
            );
            let mut nozzle_change_gcode_trans =
                gcodegen.travel_to(p, ExtrusionRole::Mixed, "Move to nozzle change start pos", None);
            check_add_eol(&mut nozzle_change_gcode_trans);
            nozzle_change_gcode_trans += &gcodegen.unretract();
            nozzle_change_gcode_trans +=
                &transform_gcode(&ncr.gcode, ncr.start_pos, wipe_tower_offset, wipe_tower_rotation);
            let p = wipe_tower_point_to_object_point(
                gcodegen,
                self.transform_wt_pt(ncr.end_pos) + plate_origin_2d,
            );
            gcodegen.set_last_pos(p);
            gcodegen.wipe.reset_path();
            for wipe_pt in &ncr.wipe_path {
                let p = wipe_tower_point_to_object_point(
                    gcodegen,
                    self.transform_wt_pt(*wipe_pt) + plate_origin_2d,
                );
                gcodegen.wipe.path.points.push(p);
            }
            nozzle_change_gcode_trans += &gcodegen.retract(
                tcr.is_tool_change,
                false,
                auto_lift_type,
                true,
                ExtrusionRole::None,
            );
            end_filament_gcode_str = nozzle_change_gcode_trans + &end_filament_gcode_str;
        }

        end_filament_gcode_str = toolchange_retract_str + &end_filament_gcode_str;

        let mut toolchange_gcode_str = String::new();
        if !change_filament_gcode.is_empty() {
            let mut config = DynamicConfig::new();
            let old_filament_id: i32 = gcodegen.writer.filament().map(|f| f.id() as i32).unwrap_or(-1);

            config.set_key_value("previous_extruder", ConfigOption::Int(old_filament_id));
            config.set_key_value("next_extruder", ConfigOption::Int(new_filament_id));
            config.set_key_value("layer_num", ConfigOption::Int(gcodegen.layer_index));
            config.set_key_value("layer_z", ConfigOption::Float(tcr.print_z as f64));
            config.set_key_value("toolchange_z", ConfigOption::Float(z));
            {
                let full_config = &gcodegen.config;
                let nf = new_filament as usize;
                let of = old_filament_id.max(0) as usize;

                // "set volumetric speed of outer wall, ignore per object, just use
                // default setting"
                let outer_wall_volumetric_speed = outer_wall_volumetric_speed(full_config, print, nf) as f32;
                config.set_key_value(
                    "outer_wall_volumetric_speed",
                    ConfigOption::Float(outer_wall_volumetric_speed as f64),
                );

                let old_retract_length = if old_filament_id != -1 {
                    get_at_f64(full_config.retraction_length(), of) as f32
                } else {
                    0.
                };
                let new_retract_length = get_at_f64(full_config.retraction_length(), nf) as f32;
                let old_retract_length_toolchange = if old_filament_id != -1 {
                    get_at_f64(full_config.retract_length_toolchange(), of) as f32
                } else {
                    0.
                };
                let new_retract_length_toolchange =
                    get_at_f64(full_config.retract_length_toolchange(), nf) as f32;
                let on_first_layer = gcodegen.on_first_layer();
                let old_filament_temp = if old_filament_id != -1 {
                    if on_first_layer {
                        get_at_i32(full_config.nozzle_temperature_initial_layer(), of)
                    } else {
                        get_at_i32(full_config.nozzle_temperature(), of)
                    }
                } else {
                    210
                };
                let new_filament_temp = if on_first_layer {
                    get_at_i32(full_config.nozzle_temperature_initial_layer(), nf)
                } else {
                    get_at_i32(full_config.nozzle_temperature(), nf)
                };
                let nozzle_pos = gcodegen.writer.get_position();

                let purge_volume = if (tcr.purge_volume as f64) < EPSILON {
                    0.0
                } else {
                    tcr.purge_volume.max(crate::print::wipe_tower::G_MIN_PURGE_VOLUME)
                };
                let filament_area = ((std::f32::consts::PI / 4.0) as f64
                    * get_at_f64(full_config.filament_diameter(), nf).powi(2))
                    as f32;
                let purge_length = purge_volume / filament_area;

                let mut old_filament_e_feedrate: i32 = if old_filament_id != -1 {
                    (60.0 * get_at_f64(full_config.filament_max_volumetric_speed(), of)
                        / filament_area as f64) as i32
                } else {
                    200
                };
                if old_filament_e_feedrate == 0 {
                    old_filament_e_feedrate = 100;
                }
                let mut new_filament_e_feedrate = (60.0
                    * get_at_f64(full_config.filament_max_volumetric_speed(), nf)
                    / filament_area as f64) as i32;
                if new_filament_e_feedrate == 0 {
                    new_filament_e_feedrate = 100;
                }
                let wipe_avoid_pos_x = {
                    let box_min = self.transform_wt_pt(Vec2f::new(
                        self.wipe_tower_bbx.min.x as f32,
                        self.wipe_tower_bbx.min.y as f32,
                    ));
                    let box_max = self.transform_wt_pt(Vec2f::new(
                        self.wipe_tower_bbx.max.x as f32,
                        self.wipe_tower_bbx.max.y as f32,
                    ));
                    get_wipe_avoid_pos_x(box_min, box_max, 3.0)
                };

                config.set_key_value("max_layer_z", ConfigOption::Float(gcodegen.max_layer_z as f64));
                config.set_key_value(
                    "relative_e_axis",
                    ConfigOption::Bool(full_config.use_relative_e_distances()),
                );
                config.set_key_value(
                    "toolchange_count",
                    ConfigOption::Int(gcodegen.toolchange_count as i32),
                );
                // "BBS: fan speed is useless placeholer now, but we don't remove
                // it to avoid slicing error in old change_filament_gcode in old 3MF"
                config.set_key_value("fan_speed", ConfigOption::Int(0));
                config.set_key_value(
                    "old_retract_length",
                    ConfigOption::Float(old_retract_length as f64),
                );
                config.set_key_value(
                    "new_retract_length",
                    ConfigOption::Float(new_retract_length as f64),
                );
                config.set_key_value(
                    "old_retract_length_toolchange",
                    ConfigOption::Float(old_retract_length_toolchange as f64),
                );
                config.set_key_value(
                    "new_retract_length_toolchange",
                    ConfigOption::Float(new_retract_length_toolchange as f64),
                );
                config.set_key_value("old_filament_temp", ConfigOption::Int(old_filament_temp));
                config.set_key_value("new_filament_temp", ConfigOption::Int(new_filament_temp));
                config.set_key_value(
                    "x_after_toolchange",
                    ConfigOption::Float(tool_change_start_pos.x as f64),
                );
                config.set_key_value(
                    "y_after_toolchange",
                    ConfigOption::Float(tool_change_start_pos.y as f64),
                );
                config.set_key_value("z_after_toolchange", ConfigOption::Float(nozzle_pos.z));
                config.set_key_value(
                    "first_flush_volume",
                    ConfigOption::Float((purge_length / 2.0) as f64),
                );
                config.set_key_value(
                    "second_flush_volume",
                    ConfigOption::Float((purge_length / 2.0) as f64),
                );
                config.set_key_value(
                    "old_filament_e_feedrate",
                    ConfigOption::Int(old_filament_e_feedrate),
                );
                config.set_key_value(
                    "new_filament_e_feedrate",
                    ConfigOption::Int(new_filament_e_feedrate),
                );
                let tp = gcodegen.travel_points;
                config.set_key_value("travel_point_1_x", ConfigOption::Float(tp[0].x as f32 as f64));
                config.set_key_value("travel_point_1_y", ConfigOption::Float(tp[0].y as f32 as f64));
                config.set_key_value("travel_point_2_x", ConfigOption::Float(tp[1].x as f32 as f64));
                config.set_key_value("travel_point_2_y", ConfigOption::Float(tp[1].y as f32 as f64));
                config.set_key_value("travel_point_3_x", ConfigOption::Float(tp[2].x as f32 as f64));
                config.set_key_value("travel_point_3_y", ConfigOption::Float(tp[2].y as f32 as f64));

                let (flush_v_speed, flush_temps) = flush_speeds_and_temperatures(&gcodegen.config);
                config.set_key_value("flush_volumetric_speeds", ConfigOption::floats(flush_v_speed));
                config.set_key_value("flush_temperatures", ConfigOption::ints(flush_temps));
                config.set_key_value("flush_length", ConfigOption::Float(purge_length as f64));
                config.set_key_value(
                    "wipe_avoid_perimeter",
                    ConfigOption::Bool(is_used_travel_avoid_perimeter),
                );
                config.set_key_value("wipe_avoid_pos_x", ConfigOption::Float(wipe_avoid_pos_x as f64));

                set_flush_lengths(&mut config, purge_volume, purge_length);
            }
            toolchange_gcode_str = gcodegen.placeholder_parser_process_over(
                "change_filament_gcode",
                &change_filament_gcode,
                new_filament,
                Some(&config),
            );
            check_add_eol(&mut toolchange_gcode_str);

            // BBS
            {
                // "BBS: current position and fan_speed is unclear after
                // interting change_filament_gcode"
                check_add_eol(&mut toolchange_gcode_str);
                toolchange_gcode_str += ";_FORCE_RESUME_FAN_SPEED\n";
                gcodegen.writer.set_current_position_clear(false);
                // "BBS: check whether custom gcode changes the z position.
                // Update if changed"
                if let Some(temp_z_after_tool_change) = get_last_z_from_gcode(&toolchange_gcode_str) {
                    let mut pos = gcodegen.writer.get_position();
                    pos.z = temp_z_after_tool_change;
                    gcodegen.writer.set_position(pos);
                }
            }

            // "move to start_pos for wiping after toolchange"
            if !is_used_travel_avoid_perimeter {
                let p = wipe_tower_point_to_object_point(gcodegen, tool_change_start_pos + plate_origin_2d);
                let mut start_pos_str =
                    gcodegen.travel_to(p, ExtrusionRole::Mixed, "Move to start pos", None);
                check_add_eol(&mut start_pos_str);
                toolchange_gcode_str += &start_pos_str;
            } else {
                // "BBS:change travel_path"
                let mut gcode_last_pos = [0.0f32; 3];
                get_last_position_from_gcode(&toolchange_gcode_str, &mut gcode_last_pos);
                let gcode_last_pos2d = Vec2f::new(gcode_last_pos[0], gcode_last_pos[1]);
                let gcode_last_pos2d_object = gcodegen.gcode_to_point(Vec2d::new(
                    gcode_last_pos2d.x as f64 + plate_origin_2d.x as f64,
                    gcode_last_pos2d.y as f64 + plate_origin_2d.y as f64,
                ));
                let start_wipe_pos =
                    wipe_tower_point_to_object_point(gcodegen, tool_change_start_pos + plate_origin_2d);
                let printer_bbx = {
                    let bed_points: Points = gcodegen
                        .config
                        .printable_area()
                        .iter()
                        .map(|p| {
                            wipe_tower_point_to_object_point(
                                gcodegen,
                                Vec2f::new(p.x as f32, p.y as f32) + plate_origin_2d,
                            )
                        })
                        .collect();
                    BoundingBox::from_points(&bed_points)
                };
                let avoid_bbx = {
                    // `scaled(m_wipe_tower_bbx)`: truncating.
                    let bbx = BoundingBox::from_points(&[
                        Point::new(
                            scale_(self.wipe_tower_bbx.min.x) as CoordT,
                            scale_(self.wipe_tower_bbx.min.y) as CoordT,
                        ),
                        Point::new(
                            scale_(self.wipe_tower_bbx.max.x) as CoordT,
                            scale_(self.wipe_tower_bbx.max.y) as CoordT,
                        ),
                    ]);
                    let mut avoid_points = bbx.polygon();
                    for p in &mut avoid_points.points {
                        let pp = self.transform_wt_pt(Vec2f::new(unscale(p.x) as f32, unscale(p.y) as f32));
                        *p = wipe_tower_point_to_object_point(gcodegen, pp + plate_origin_2d);
                    }
                    BoundingBox::from_points(&avoid_points.points)
                };
                let travel_polyline = self.generate_path_to_wipe_tower(
                    gcode_last_pos2d_object,
                    start_wipe_pos,
                    &avoid_bbx,
                    &printer_bbx,
                );
                let mut travel_to_wipe_tower_gcode = String::new();
                for p in &travel_polyline.points {
                    travel_to_wipe_tower_gcode +=
                        &gcodegen.travel_to(*p, ExtrusionRole::Mixed, "Move to start pos", None);
                    check_add_eol(&mut travel_to_wipe_tower_gcode);
                }
                toolchange_gcode_str += &travel_to_wipe_tower_gcode;
                gcodegen.set_last_pos(start_wipe_pos);
            }
        }

        let mut toolchange_command = String::new();
        if tcr.priming || (new_filament_id >= 0 && gcodegen.writer.need_toolchange(new_filament)) {
            toolchange_command = gcodegen.writer.toolchange(new_filament);
        }
        if !custom_gcode_changes_tool(
            &toolchange_gcode_str,
            &gcodegen.writer.toolchange_prefix(),
            new_filament,
        ) {
            toolchange_gcode_str += &toolchange_command;
        }
        // else: "We have informed the m_writer about the current extruder_id, we
        // can ignore the generated G-code."

        // "do unretract after setting current extruder_id"
        let mut toolchange_unretract_str = gcodegen.unretract();
        check_add_eol(&mut toolchange_unretract_str);

        gcodegen.set_current_filament_placeholders(new_filament);

        // "Process the start filament gcode."
        let mut start_filament_gcode_str = String::new();
        let filament_start_gcode = get_at_str(gcodegen.config.filament_start_gcode(), new_filament as usize);
        if !filament_start_gcode.is_empty() {
            // "Process the filament_start_gcode for the active filament only."
            let mut config = DynamicConfig::new();
            config.set_key_value("filament_extruder_id", ConfigOption::Int(new_filament_id));
            start_filament_gcode_str = gcodegen.placeholder_parser_process_over(
                "filament_start_gcode",
                &filament_start_gcode,
                new_filament,
                Some(&config),
            );
            check_add_eol(&mut start_filament_gcode_str);
        }

        start_filament_gcode_str += &toolchange_unretract_str;

        // "Insert the end filament, toolchange, and start filament gcode into the
        // generated gcode."
        let mut config = DynamicConfig::new();
        config.set_key_value("filament_end_gcode", ConfigOption::String(end_filament_gcode_str));
        config.set_key_value(
            "change_filament_gcode",
            ConfigOption::String(toolchange_gcode_str.clone()),
        );
        config.set_key_value(
            "filament_start_gcode",
            ConfigOption::String(start_filament_gcode_str),
        );
        let tcr_escaped_gcode = gcodegen.placeholder_parser_process_over(
            "tcr_rotated_gcode",
            &tcr_rotated_gcode,
            new_filament,
            Some(&config),
        );
        let tcr_gcode = crate::config::unescape_string_cstyle(&tcr_escaped_gcode).unwrap_or_default();
        gcode += &tcr_gcode;

        // "SoftFever: set new PA for new filament"
        if get_at_b(gcodegen.config.enable_pressure_advance(), new_filament as usize) {
            gcode += &gcodegen.writer.set_pressure_advance(get_at_f64(
                gcodegen.config.pressure_advance(),
                new_filament as usize,
            ));
        }

        // "A phony move to the end position at the wipe tower."
        let _ = gcodegen.writer.travel_to_xy(
            Vec2d::new(
                (end_pos.x + plate_origin_2d.x) as f64,
                (end_pos.y + plate_origin_2d.y) as f64,
            ),
            "",
        );
        let p = wipe_tower_point_to_object_point(gcodegen, end_pos + plate_origin_2d);
        gcodegen.set_last_pos(p);
        if !is_approx(z, current_z) {
            gcode += &gcodegen.writer.retract(false, 0.);
            gcode +=
                &gcodegen
                    .writer
                    .travel_to_z(current_z, "Travel back up to the topmost object layer.", false);
            gcode += &gcodegen.writer.unretract();
        } else {
            // "Prepare a future wipe."
            gcodegen.wipe.reset_path();
            for wipe_pt in &tcr.wipe_path {
                let p = wipe_tower_point_to_object_point(gcodegen, self.transform_wt_pt(*wipe_pt));
                gcodegen.wipe.path.points.push(p);
            }
            gcode += &gcodegen.retract(false, false, auto_lift_type, true, ExtrusionRole::None);
        }

        // "Let the planner know we are traveling between objects."
        gcodegen.avoid_crossing_perimeters.use_external_mp_once();
        Ok(gcode)
    }

    /// `append_tcr2(gcodegen, tcr, new_extruder_id, z)` (GCode.cpp:1053-1182):
    /// the Prusa-style tool change, which goes through `GCode::set_extruder`.
    fn append_tcr2(
        &self,
        gcodegen: &mut GCodeGenerator,
        print: &Print,
        tcr: &ToolChangeResult,
        new_extruder_id: i32,
        z_in: f64,
    ) -> Result<String, SlicingError> {
        if new_extruder_id != -1 && new_extruder_id != tcr.new_tool {
            return Err(SlicingError::InvalidArgument(
                "Error: WipeTowerIntegration::append_tcr was asked to do a toolchange it didn't expect."
                    .into(),
            ));
        }
        let mut gcode = String::new();

        let alpha = self.wipe_tower_rotation / 180.0 * std::f32::consts::PI;
        let transform_wt_pt = |pt: Vec2f| rotate(pt, alpha) + self.wipe_tower_pos;

        let mut start_pos = tcr.start_pos;
        let mut end_pos = tcr.end_pos;
        if !tcr.priming {
            start_pos = transform_wt_pt(start_pos);
            end_pos = transform_wt_pt(end_pos);
        }

        let wipe_tower_offset = if tcr.priming {
            Vec2f::new(0., 0.)
        } else {
            self.wipe_tower_pos
        };
        let wipe_tower_rotation = if tcr.priming { 0.0 } else { alpha };
        let plate_origin_2d = Vec2f::new(self.plate_origin.x as f32, self.plate_origin.y as f32);

        let tcr_rotated_gcode =
            self.post_process_wipe_tower_moves(tcr, wipe_tower_offset, wipe_tower_rotation);

        // "Make sure there is no z-hop (in most cases, there isn't)."
        gcode += &gcodegen.writer.unlift();

        let current_z = gcodegen.writer.get_position().z;
        // "in case no specific z was provided, print at current_z pos"
        let z = if z_in == -1. { current_z } else { z_in };

        let new_extruder = new_extruder_id.max(0) as u32;
        let needs_toolchange = gcodegen.writer.need_toolchange(new_extruder);
        let will_go_down = !is_approx(z, current_z);
        let is_ramming = gcodegen.config.single_extruder_multi_material()
            || (!gcodegen.config.single_extruder_multi_material()
                && get_at_b(
                    gcodegen.config.filament_multitool_ramming(),
                    tcr.initial_tool.max(0) as usize,
                ));
        let should_travel_to_tower = !tcr.priming
            && (tcr.force_travel // "wipe tower says so"
                || !needs_toolchange // "this is just finishing the tower with no toolchange"
                || will_go_down // "Make sure to move to prime tower before moving down"
                || is_ramming);

        if should_travel_to_tower || gcodegen.need_change_layer_lift_z {
            gcode += &gcodegen.retract(false, false, LiftType::NormalLift, false, ExtrusionRole::None);
            gcodegen.avoid_crossing_perimeters.use_external_mp_once();
            let p = wipe_tower_point_to_object_point(gcodegen, start_pos + plate_origin_2d);
            gcode += &gcodegen.travel_to(p, ExtrusionRole::Mixed, "Travel to a Wipe Tower", None);
            gcode += &gcodegen.unretract();
        }
        // else: "When this is multiextruder printer without any ramming, we can
        // just change the tool without travelling to the tower."

        if will_go_down {
            gcode += &gcodegen.writer.retract(false, 0.);
            gcode += &gcodegen
                .writer
                .travel_to_z(z, "Travel down to the last wipe tower layer.", false);
            gcode += &gcodegen.writer.unretract();
        }

        let mut toolchange_gcode_str = String::new();
        let mut deretraction_str = String::new();
        if tcr.priming || (new_extruder_id >= 0 && needs_toolchange) {
            if is_ramming {
                // "We don't want wiping on the ramming lines."
                gcodegen.wipe.reset_path();
            }
            // "TODO: toolchange_z vs print_z"
            toolchange_gcode_str =
                gcodegen.set_extruder_in(Some(print), new_extruder, tcr.print_z as f64, false);
            if gcodegen.config.enable_prime_tower() {
                deretraction_str += &gcodegen.writer.travel_to_z(z, "Force restore layer Z", true);
                let mut position = gcodegen.writer.get_position();
                position.z = z;
                gcodegen.writer.set_position(position);
                deretraction_str += &gcodegen.unretract();
            }
        }

        // "Insert the toolchange and deretraction gcode into the generated gcode."
        let mut config = DynamicConfig::new();
        config.set_key_value(
            "change_filament_gcode",
            ConfigOption::String(toolchange_gcode_str),
        );
        config.set_key_value(
            "deretraction_from_wipe_tower_generator",
            ConfigOption::String(deretraction_str),
        );
        config.set_key_value("layer_num", ConfigOption::Int(gcodegen.layer_index));
        config.set_key_value("layer_z", ConfigOption::Float(tcr.print_z as f64));
        config.set_key_value("toolchange_z", ConfigOption::Float(z));
        let tcr_escaped_gcode = gcodegen.placeholder_parser_process_over(
            "tcr_rotated_gcode",
            &tcr_rotated_gcode,
            new_extruder,
            Some(&config),
        );
        let tcr_gcode = crate::config::unescape_string_cstyle(&tcr_escaped_gcode).unwrap_or_default();
        gcode += &tcr_gcode;

        // "SoftFever: set new PA for new filament"
        if new_extruder_id != -1 && get_at_b(gcodegen.config.enable_pressure_advance(), new_extruder as usize)
        {
            gcode += &gcodegen.writer.set_pressure_advance(get_at_f64(
                gcodegen.config.pressure_advance(),
                new_extruder as usize,
            ));
        }

        // "A phony move to the end position at the wipe tower."
        let _ = gcodegen.writer.travel_to_xy(
            Vec2d::new(
                (end_pos.x + plate_origin_2d.x) as f64,
                (end_pos.y + plate_origin_2d.y) as f64,
            ),
            "",
        );
        let p = wipe_tower_point_to_object_point(gcodegen, end_pos + plate_origin_2d);
        gcodegen.set_last_pos(p);
        if !is_approx(z, current_z) {
            gcode += &gcodegen.writer.retract(false, 0.);
            gcode +=
                &gcodegen
                    .writer
                    .travel_to_z(current_z, "Travel back up to the topmost object layer.", false);
            gcode += &gcodegen.writer.unretract();
        } else {
            // "Prepare a future wipe."
            gcodegen.wipe.reset_path();
            for wipe_pt in &tcr.wipe_path {
                let p =
                    wipe_tower_point_to_object_point(gcodegen, transform_wt_pt(*wipe_pt) + plate_origin_2d);
                gcodegen.wipe.path.points.push(p);
            }
        }

        // "Let the planner know we are traveling between objects."
        gcodegen.avoid_crossing_perimeters.use_external_mp_once();
        Ok(gcode)
    }

    /// `prime(gcodegen)` (GCode.cpp:1268-1278).
    pub(crate) fn prime(&self, gcodegen: &mut GCodeGenerator, print: &Print) -> Result<String, SlicingError> {
        let mut gcode = String::new();
        if gcodegen.wipe_tower_type == WipeTowerType::Type2 {
            for tcr in &self.priming {
                if !tcr.extrusions.is_empty() {
                    gcode += &self.append_tcr2(gcodegen, print, tcr, tcr.new_tool, -1.)?;
                }
            }
        }
        Ok(gcode)
    }

    /// `tool_change(gcodegen, extruder_id, finish_layer)` (GCode.cpp:1280-1343).
    pub(crate) fn tool_change(
        &mut self,
        gcodegen: &mut GCodeGenerator,
        print: &Print,
        extruder_id: i32,
        finish_layer: bool,
    ) -> Result<String, SlicingError> {
        let mut gcode = String::new();
        debug_assert!(self.layer_idx >= 0);
        if self.layer_idx >= self.tool_changes.len() as i32 {
            return Ok(gcode);
        }
        let layer = self.layer_idx as usize;
        let failed = || {
            SlicingError::Runtime("Wipe tower generation failed, possibly due to empty first layer.".into())
        };
        if gcodegen.wipe_tower_type == WipeTowerType::Type2 {
            if gcodegen.writer.need_toolchange(extruder_id.max(0) as u32) || finish_layer {
                if self.tool_change_idx >= self.tool_changes[layer].len() {
                    return Err(failed());
                }
                // "Calculate where the wipe tower layer will be printed. -1 means
                // that print z will not change, resulting in a wipe tower with
                // sparse layers."
                let mut wipe_tower_z = -1.;
                let mut ignore_sparse = false;
                if gcodegen.config.wipe_tower_no_sparse_layers() {
                    wipe_tower_z = self.last_wipe_tower_print_z;
                    let front = &self.tool_changes[layer][0];
                    ignore_sparse = self.tool_changes[layer].len() == 1
                        && front.initial_tool == front.new_tool
                        && self.layer_idx != 0;
                    if self.tool_change_idx == 0 && !ignore_sparse {
                        wipe_tower_z = self.last_wipe_tower_print_z + front.layer_height as f64;
                    }
                }
                if !ignore_sparse {
                    let tcr = self.tool_changes[layer][self.tool_change_idx].clone();
                    self.tool_change_idx += 1;
                    gcode += &self.append_tcr2(gcodegen, print, &tcr, extruder_id, wipe_tower_z)?;
                    self.last_wipe_tower_print_z = wipe_tower_z;
                }
            }
        } else {
            // "Calculate where the wipe tower layer will be printed. -1 means that
            // print z will not change, resulting in a wipe tower with sparse
            // layers."
            let mut wipe_tower_z = -1.;
            let mut ignore_sparse = false;
            if gcodegen.config.wipe_tower_no_sparse_layers() {
                wipe_tower_z = self.last_wipe_tower_print_z;
                let front = &self.tool_changes[layer][0];
                ignore_sparse = self.tool_changes[layer].len() == 1 && front.initial_tool == front.new_tool;
                if self.tool_change_idx == 0 && !ignore_sparse {
                    wipe_tower_z = self.last_wipe_tower_print_z + front.layer_height as f64;
                }
            }

            if (self.enable_timelapse_print || self.enable_wrapping_detection) && self.is_first_print {
                let tcr = self.tool_changes[layer][0].clone();
                gcode += &self.append_tcr(gcodegen, print, &tcr, tcr.new_tool, wipe_tower_z)?;
                self.tool_change_idx += 1;
                self.is_first_print = false;
            }

            if gcodegen.writer.need_toolchange(extruder_id.max(0) as u32) || finish_layer {
                if self.tool_change_idx >= self.tool_changes[layer].len() {
                    return Err(failed());
                }
                if !ignore_sparse {
                    let tcr = self.tool_changes[layer][self.tool_change_idx].clone();
                    self.tool_change_idx += 1;
                    gcode += &self.append_tcr(gcodegen, print, &tcr, extruder_id, wipe_tower_z)?;
                    self.last_wipe_tower_print_z = wipe_tower_z;
                }
            }
        }
        Ok(gcode)
    }

    /// `is_empty_wipe_tower_gcode(gcodegen, extruder_id, finish_layer)`
    /// (GCode.cpp:1345-1370).
    pub(crate) fn is_empty_wipe_tower_gcode(
        &self,
        gcodegen: &GCodeGenerator,
        extruder_id: i32,
        finish_layer: bool,
    ) -> Result<bool, SlicingError> {
        debug_assert!(self.layer_idx >= 0);
        if self.layer_idx >= self.tool_changes.len() as i32 {
            return Ok(true);
        }
        let layer = self.layer_idx as usize;
        let mut ignore_sparse = false;
        if gcodegen.config.wipe_tower_no_sparse_layers() {
            let front = &self.tool_changes[layer][0];
            ignore_sparse = self.tool_changes[layer].len() == 1 && front.initial_tool == front.new_tool;
        }
        if (self.enable_timelapse_print || self.enable_wrapping_detection) && self.is_first_print {
            return Ok(false);
        }
        if gcodegen.writer.need_toolchange(extruder_id.max(0) as u32) || finish_layer {
            if self.tool_change_idx >= self.tool_changes[layer].len() {
                return Err(SlicingError::Runtime(
                    "Wipe tower generation failed, possibly due to empty first layer.".into(),
                ));
            }
            if !ignore_sparse {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// `finalize(gcodegen)` (GCode.cpp:1373-1384): "Print is finished. Now it
    /// remains to unload the filament safely with ramming over the wipe tower."
    pub(crate) fn finalize(
        &self,
        gcodegen: &mut GCodeGenerator,
        print: &Print,
    ) -> Result<String, SlicingError> {
        let mut gcode = String::new();
        if gcodegen.wipe_tower_type == WipeTowerType::Type2 {
            if (gcodegen.writer.get_position().z - self.final_purge.print_z as f64).abs() > EPSILON {
                gcode += &gcodegen.change_layer(self.final_purge.print_z as f64);
            }
            gcode += &self.append_tcr2(gcodegen, print, &self.final_purge, -1, -1.)?;
        }
        Ok(gcode)
    }
}

/// `transform_gcode(gcode, pos, translation, angle)` (GCode.cpp:351-398): the
/// nozzle-change block's `G1` X/Y rotated and moved onto the plate, a repeated
/// position dropped unless the never-skip tag says otherwise. Unlike
/// `post_process_wipe_tower_moves` it applies no extruder offset and touches
/// `G1` only.
fn transform_gcode(gcode: &str, mut pos: Vec2f, translation: Vec2f, angle: f32) -> String {
    let extruder_offset = Vec2f::new(0., 0.);
    let mut gcode_out = String::new();
    let mut old_pos = Vec2f::new(-1000.1, -1000.1);
    for raw in gcode.split('\n') {
        let mut line = raw.to_string();
        if line.starts_with("G1 ") {
            let mut never_skip = false;
            if let Some(it) = line.find(WipeTower::never_skip_tag()) {
                // "remove the tag and remember we saw it":
                // `line.erase(it, it + tag.size())` erases to the end.
                never_skip = true;
                line.truncate(it);
            }
            let mut line_out = String::new();
            let chars: Vec<char> = line.chars().collect();
            let mut i = 0;
            while i < chars.len() {
                let ch = chars[i];
                if ch == 'X' || ch == 'Y' {
                    let mut j = i + 1;
                    while j < chars.len()
                        && (chars[j].is_ascii_digit() || matches!(chars[j], '.' | '-' | '+' | 'e' | 'E'))
                    {
                        j += 1;
                    }
                    let v: f32 = chars[i + 1..j].iter().collect::<String>().parse().unwrap_or(0.0);
                    if ch == 'X' {
                        pos.x = v;
                    } else {
                        pos.y = v;
                    }
                    i = j;
                } else {
                    line_out.push(ch);
                    i += 1;
                }
            }
            let transformed_pos = rotate(pos, angle) + translation;
            if transformed_pos != old_pos || never_skip {
                let mut head = String::from("G1 ");
                if transformed_pos.x != old_pos.x || never_skip {
                    head += &format!(" X{:.3}", (transformed_pos.x - extruder_offset.x) as f64);
                }
                if transformed_pos.y != old_pos.y || never_skip {
                    head += &format!(" Y{:.3}", (transformed_pos.y - extruder_offset.y) as f64);
                }
                head.push(' ');
                line = match line_out.find("G1 ") {
                    Some(p) => format!("{}{}{}", &line_out[..p], head, &line_out[p + 3..]),
                    None => line_out,
                };
                old_pos = transformed_pos;
            }
        }
        gcode_out.push_str(&line);
        gcode_out.push('\n');
    }
    if gcode.is_empty() {
        gcode_out.clear();
    }
    gcode_out
}

/// `is_approx(value, test_value, precision = EPSILON)` (libslic3r.h:307).
fn is_approx(a: f64, b: f64) -> bool {
    (a - b).abs() < EPSILON
}

/// The `flush_volumetric_speeds` / `flush_temperatures` pair `_do_export`,
/// `set_extruder` and `append_tcr` all compute: a zero falls back to the
/// filament's max volumetric speed and its highest nozzle temperature.
pub(super) fn flush_speeds_and_temperatures(config: &FullPrintConfig) -> (Vec<f64>, Vec<i32>) {
    let mut flush_v_speed = config.filament_flush_volumetric_speed().to_vec();
    let mut flush_temps = config.filament_flush_temp().to_vec();
    for (idx, v) in flush_v_speed.iter_mut().enumerate() {
        if *v == 0. {
            *v = get_at_f64(config.filament_max_volumetric_speed(), idx);
        }
    }
    for (idx, v) in flush_temps.iter_mut().enumerate() {
        if *v == 0 {
            *v = get_at_i32(config.nozzle_temperature_range_high(), idx);
        }
    }
    (flush_v_speed, flush_temps)
}

/// The `flush_length_1..4` block of `append_tcr` and `set_extruder`: the purge
/// split into at most `g_max_flush_count` equal parts of about
/// `g_purge_volume_one_time` mm³ each, and zero for the rest.
pub(super) fn set_flush_lengths(config: &mut DynamicConfig, purge_volume: f32, purge_length: f32) {
    let flush_count = G_MAX_FLUSH_COUNT.min((purge_volume / G_PURGE_VOLUME_ONE_TIME).round() as i32);
    // `purge_length / flush_count` in float: 0/0 is NaN and x/0 is inf, as upstream.
    let flush_unit = purge_length / flush_count as f32;
    let mut flush_idx = 0;
    while flush_idx < flush_count {
        config.set_key_value(
            &format!("flush_length_{}", flush_idx + 1),
            ConfigOption::Float(flush_unit as f64),
        );
        flush_idx += 1;
    }
    while flush_idx < G_MAX_FLUSH_COUNT {
        config.set_key_value(
            &format!("flush_length_{}", flush_idx + 1),
            ConfigOption::Float(0.0),
        );
        flush_idx += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::print_config::ConfigBase;

    #[test]
    fn the_last_z_of_a_template_is_read_back() {
        assert_eq!(get_last_z_from_gcode("G1 X1 Y2\nG1 Z3.2 F600\nM400\n"), Some(3.2));
        assert_eq!(get_last_z_from_gcode("G1 X1\n"), None);
        // An unterminated last line is not parsed.
        assert_eq!(get_last_z_from_gcode("G1 Z3.2"), None);
        // `{max_layer_z + 3.0}` renders with trailing `;` comments stripped.
        assert_eq!(get_last_z_from_gcode("  G1 Z0.6 F1200;\n"), Some(0.6));
    }

    #[test]
    fn the_last_position_of_a_template_is_read_back() {
        let mut pos = [0.0f32; 3];
        assert!(get_last_position_from_gcode(
            "G1 X70 F21000\nG1 Y245\nG1 X165 F15000; wipe\nG1 Y256\n",
            &mut pos
        ));
        assert_eq!(pos, [165.0, 256.0, 0.0]);
    }

    #[test]
    fn a_custom_tool_change_is_recognised_only_at_a_line_start() {
        assert!(custom_gcode_changes_tool("M620 S1A\nT1\nM621 S1A\n", "T", 1));
        assert!(!custom_gcode_changes_tool("M620 S1A\nT0\n", "T", 1));
        assert!(!custom_gcode_changes_tool("G1 T1\n", "T", 1));
        assert!(custom_gcode_changes_tool("  T2\n", "T", 2));
    }

    #[test]
    fn the_flush_is_split_into_at_most_four_parts() {
        let mut c = DynamicConfig::new();
        set_flush_lengths(&mut c, 400.0, 160.0);
        let get = |c: &DynamicConfig, k: &str| match c.option(k) {
            Some(ConfigOption::Float(v)) => *v,
            _ => panic!("{k}"),
        };
        // round(400 / 135) = 3.
        assert!((get(&c, "flush_length_1") - 160.0 / 3.0).abs() < 1e-4);
        assert!((get(&c, "flush_length_3") - 160.0 / 3.0).abs() < 1e-4);
        assert_eq!(get(&c, "flush_length_4"), 0.0);
    }

    #[test]
    fn a_nozzle_change_block_is_moved_onto_the_plate() {
        let out = transform_gcode(
            "G1 X1 Y2 F600\nG1 X1 Y2 E1\nM400\n",
            Vec2f::new(0., 0.),
            Vec2f::new(10., 20.),
            0.,
        );
        let lines: Vec<&str> = out.lines().collect();
        // The spaces around the removed words stay, as upstream's stream copy
        // keeps them.
        assert_eq!(lines[0], "G1  X11.000 Y22.000   F600");
        // A repeated position leaves the line exactly as the tower wrote it.
        assert_eq!(lines[1], "G1 X1 Y2 E1");
        assert_eq!(lines[2], "M400");
    }

    #[test]
    fn the_wipe_avoid_position_prefers_the_right_edge() {
        assert_eq!(
            get_wipe_avoid_pos_x(Vec2f::new(165., 0.), Vec2f::new(200., 0.), 3.),
            203.
        );
        assert_eq!(
            get_wipe_avoid_pos_x(Vec2f::new(260., 0.), Vec2f::new(300., 0.), 3.),
            110.
        );
    }
}
