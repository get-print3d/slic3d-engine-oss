//! Port of libslic3r/ArcFitter.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! Splits a scaled point list into runs that can be emitted as `G2`/`G3` arcs
//! and runs that stay linear, and Douglas-Peucker-simplifies both kinds.
//!
//! **Where this runs.** As upstream: `PrintObject::simplify_extrusion_path()`
//! calls `LayerRegion::simplify_{path,multi_path,loop}` and
//! `Layer::simplify_support_{path,multi_path,loop}`
//! ([`crate::layer_region::simplify_entity_collection`]), which call
//! `Polyline::simplify_by_fitting_arc` and store the result on
//! `Polyline::fitting_result`. `GCode::extrude_loop` then rotates each loop to
//! its seam and clips the seam gap, and `Polyline`'s bookkeeping carries the
//! arcs through both, cutting the one at the seam; `GCode::_extrude` only reads
//! the table back. Skirt and brim are never simplified, so they keep an empty
//! table and come out as `G1`s.
//!
//! An earlier revision fitted at emission instead, after the seam rotation, so
//! an arc could run through the seam and a wall came out as fewer, longer arcs:
//! `M7-P1`'s outer wall was 447 arcs against the oracle's 741. Pinned by
//! `tests::extrude_emits_arcs_only_from_a_stored_fitting_result` and, for the
//! seam split, `layer_region::tests::simplify_pass`.

pub mod circle;

use circle::{default_scaled_max_radius, ArcDirection, ArcSegment, DEFAULT_ARC_LENGTH_PERCENT_TOLERANCE};

use crate::libslic3r::scaled_epsilon;
use crate::multipoint::{douglas_peucker, length as points_length};
use crate::point::Points;

/// `Slic3r::EMovePathType`: linear move (`G0`/`G1`) or arc move (`G2`/`G3`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum EMovePathType {
    #[default]
    NoopMove,
    LinearMove,
    ArcMoveCw,
    ArcMoveCcw,
}

/// `Slic3r::PathFittingData`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PathFittingData {
    pub start_point_index: usize,
    pub end_point_index: usize,
    pub path_type: EMovePathType,
    /// Only valid when `path_type` is an arc move.
    pub arc_data: ArcSegment,
}

impl PathFittingData {
    /// `PathFittingData::is_linear_move()`.
    #[inline]
    pub fn is_linear_move(&self) -> bool {
        self.path_type == EMovePathType::LinearMove
    }

    /// `PathFittingData::is_arc_move()`.
    #[inline]
    pub fn is_arc_move(&self) -> bool {
        matches!(
            self.path_type,
            EMovePathType::ArcMoveCcw | EMovePathType::ArcMoveCw
        )
    }

    /// `PathFittingData::reverse_arc_path()`.
    pub fn reverse_arc_path(&mut self) -> bool {
        if !self.is_arc_move() || !self.arc_data.reverse() {
            return false;
        }
        self.path_type = if self.arc_data.direction == ArcDirection::Ccw {
            EMovePathType::ArcMoveCcw
        } else {
            EMovePathType::ArcMoveCw
        };
        true
    }
}

#[inline]
fn arc_move_type(dir: ArcDirection) -> EMovePathType {
    if dir == ArcDirection::Ccw {
        EMovePathType::ArcMoveCcw
    } else {
        EMovePathType::ArcMoveCw
    }
}

/// `ArcFitter::do_arc_fitting(points, result, tolerance)`: check the point list
/// and report which parts fit as arcs and which stay lines.
pub fn do_arc_fitting(points: &Points, tolerance: f64) -> Vec<PathFittingData> {
    let mut result: Vec<PathFittingData> = Vec::with_capacity(points.len() / 2);
    if points.len() < 3 {
        result.push(PathFittingData {
            start_point_index: 0,
            // Upstream writes `points.size() - 1` unguarded; this port is only
            // ever called with at least two points (`GCode::_extrude` returns
            // early below that), and saturating keeps a stray empty list from
            // panicking instead of wrapping.
            end_point_index: points.len().saturating_sub(1),
            path_type: EMovePathType::LinearMove,
            arc_data: ArcSegment::default(),
        });
        return result;
    }

    let mut front_index = 0usize;
    let mut back_index = 0usize;
    let mut last_arc = ArcSegment::default();
    let mut current_segment: Points = Vec::with_capacity(points.len());

    for i in 0..points.len() {
        // Not enough points on the stack yet: build the stack first.
        back_index = i;
        current_segment.push(points[i]);
        if back_index - front_index < 2 {
            continue;
        }

        let fit = ArcSegment::try_create_arc(
            &current_segment,
            points_length(&current_segment),
            default_scaled_max_radius(),
            tolerance,
            DEFAULT_ARC_LENGTH_PERCENT_TOLERANCE,
        );

        if let Some(target_arc) = fit {
            // Can be fit as an arc: save the arc data temporarily.
            last_arc = target_arc;
            if back_index == points.len() - 1 {
                result.push(PathFittingData {
                    start_point_index: front_index,
                    end_point_index: back_index,
                    path_type: arc_move_type(last_arc.direction),
                    arc_data: last_arc,
                });
                front_index = back_index;
            }
        } else {
            if back_index - front_index > 2 {
                // Although the current point stack cannot be fit as an arc, the
                // previous one must have been fit if the top of the stack is
                // removed, so save the last arc.
                result.push(PathFittingData {
                    start_point_index: front_index,
                    end_point_index: back_index - 1,
                    path_type: arc_move_type(last_arc.direction),
                    arc_data: last_arc,
                });
            } else {
                // Save the first segment as a line move when a 3-point line
                // cannot be fit as an arc move.
                let extend = result
                    .last()
                    .is_some_and(|d| d.path_type == EMovePathType::LinearMove);
                if extend {
                    result.last_mut().expect("checked").end_point_index = front_index + 1;
                } else {
                    result.push(PathFittingData {
                        start_point_index: front_index,
                        end_point_index: front_index + 1,
                        path_type: EMovePathType::LinearMove,
                        arc_data: ArcSegment::default(),
                    });
                }
            }
            front_index = back_index - 1;
            current_segment.clear();
            current_segment.push(points[front_index]);
            current_segment.push(points[front_index + 1]);
        }
    }

    // Handle the remaining data.
    if front_index != back_index {
        let extend = result
            .last()
            .is_some_and(|d| d.path_type == EMovePathType::LinearMove);
        if extend {
            result.last_mut().expect("checked").end_point_index = back_index;
        } else {
            result.push(PathFittingData {
                start_point_index: front_index,
                end_point_index: back_index,
                path_type: EMovePathType::LinearMove,
                arc_data: ArcSegment::default(),
            });
        }
    }
    result.shrink_to_fit();
    result
}

/// `ArcFitter::do_arc_fitting_and_simplify(points, result, tolerance)`: fit, then
/// Douglas-Peucker-simplify the straight parts, rewriting `points` in place and
/// reindexing the fitting data to match.
pub fn do_arc_fitting_and_simplify(points: &mut Points, tolerance: f64) -> Vec<PathFittingData> {
    // 1: do the arc fit first.
    let mut result = if tolerance.abs() > scaled_epsilon() {
        do_arc_fitting(points, tolerance)
    } else {
        vec![PathFittingData {
            start_point_index: 0,
            end_point_index: points.len().saturating_sub(1),
            path_type: EMovePathType::LinearMove,
            arc_data: ArcSegment::default(),
        }]
    };

    // 2: for the straight parts that could not be fit as arcs, use DP simplify.
    // For the arc parts, only the start and end point are needed.
    if result.len() == 1 && result[0].path_type == EMovePathType::LinearMove {
        // All straight segments: use DP simplify directly.
        *points = douglas_peucker(points, tolerance);
        result[0].end_point_index = points.len().saturating_sub(1);
        return result;
    }

    // Both arc and straight parts: split the straight part out and DP-simplify
    // it. It is obvious that DP is needed to reduce points on the straight
    // part. For the arc part, theoretically only the start and end points need
    // to be kept, but when considering the wipe operation the original point
    // data must be kept and must not be reduced too much.
    let mut simplified_points: Points = Vec::with_capacity(points.len());
    simplified_points.push(points[0]);
    let mut reduce_count = vec![0usize; result.len()];
    for (i, data) in result.iter().enumerate() {
        let start_index = data.start_point_index;
        let end_index = data.end_point_index;
        let part = douglas_peucker(&points[start_index..=end_index], tolerance);
        reduce_count[i] = end_index - start_index + 1 - part.len();
        for p in part.iter().skip(1) {
            simplified_points.push(*p);
        }
    }
    *points = simplified_points;

    // Modify the indices in the result, because the point index must change to
    // match the simplified points.
    for j in 1..reduce_count.len() {
        reduce_count[j] += reduce_count[j - 1];
    }
    for j in 0..result.len() {
        result[j].end_point_index -= reduce_count[j];
        if j != result.len() - 1 {
            result[j + 1].start_point_index = result[j].end_point_index;
        }
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::libslic3r::{scale_, PI};
    use crate::point::Point;

    fn sampled_circle(radius_mm: f64, count: usize, sweep_deg: f64) -> Points {
        (0..count)
            .map(|i| {
                let a = sweep_deg * PI / 180. * (i as f64) / ((count - 1) as f64);
                Point::new_scale(radius_mm * a.cos(), radius_mm * a.sin())
            })
            .collect()
    }

    /// A closed loop (`first == last`) can never be one arc: once the stack
    /// reaches the closing point, `Circle::try_create_circle` sees a zero-area
    /// triangle (Circle.cpp:27) and the fit breaks. This is why upstream,
    /// which fits a loop *before* `GCode::extrude_loop` rotates it to the seam
    /// (`ExtrusionLoop::split_at` then carries the arcs through
    /// `Polyline::split_fitting_result_{before,after}_index`), never emits a
    /// whole wall loop as a single `G2`/`G3`.
    #[test]
    fn a_closed_loop_is_never_a_single_arc() {
        let mut pts = sampled_circle(10., 72, 355.);
        pts.push(pts[0]);
        let n = pts.len();
        let result = do_arc_fitting(&pts, scale_(0.0125));
        assert!(result.iter().any(|d| d.is_arc_move()), "{result:?}");
        assert!(
            !result
                .iter()
                .any(|d| d.is_arc_move() && d.start_point_index == 0 && d.end_point_index == n - 1),
            "{result:?}"
        );
        assert_eq!(result.last().expect("non-empty").end_point_index, n - 1);
    }

    /// `GCode::_extrude` emits `G2`/`G3` only from the fitting result stored on
    /// the polyline by the simplify step (GCode.cpp:6427), never by fitting at
    /// emission. Skirt and brim, which that step never visits, therefore come
    /// out point for point; the same points after `simplify_by_fitting_arc`
    /// come out as arcs, or the test proves nothing.
    #[test]
    fn extrude_emits_arcs_only_from_a_stored_fitting_result() {
        use crate::config::ConfigOption;
        use crate::extrusion_entity::ExtrusionPath;
        use crate::extrusion_role::ExtrusionRole;
        use crate::gcode::export::GCodeGenerator;
        use crate::polyline::Polyline;
        use crate::print_config::PrintConfig;

        let emit = |role: ExtrusionRole, fitted: bool| -> String {
            let mut pc = PrintConfig::defaults();
            for (k, v) in [
                (
                    "gcode_flavor",
                    ConfigOption::enum_value(crate::print_config::GCodeFlavor::MarlinLegacy),
                ),
                ("enable_arc_fitting", ConfigOption::Bool(true)),
                ("spiral_mode", ConfigOption::Bool(false)),
                ("z_hop", ConfigOption::floats(vec![0.])),
                ("retraction_length", ConfigOption::floats(vec![0.])),
                ("filament_diameter", ConfigOption::floats(vec![1.75])),
                ("filament_max_volumetric_speed", ConfigOption::floats(vec![0.])),
            ] {
                assert!(pc.set_option(k, v), "`{k}` is not a PrintConfig key");
            }
            let mut g = GCodeGenerator::new();
            g.apply_print_config(&pc);
            g.set_extruders(&[0]);
            g.writer.init_extruder(0);
            g.writer.set_is_first_layer(false);
            let pts = sampled_circle(10., 40, 90.);
            g.set_last_pos(pts[0]);
            let mut path = ExtrusionPath::new(role, 0.05, 0.4, 0.2);
            path.polyline = Polyline::from_points(pts);
            if fitted {
                path.polyline.simplify_by_fitting_arc(scale_(0.012));
            }
            g._extrude(&path, "", -1.)
        };
        let arcs = |gcode: &str| {
            gcode
                .lines()
                .filter(|l| l.starts_with("G2 ") || l.starts_with("G3 "))
                .count()
        };
        let lines = |gcode: &str| gcode.lines().filter(|l| l.starts_with("G1 X")).count();

        let wall = emit(ExtrusionRole::ExternalPerimeter, true);
        assert!(
            arcs(&wall) > 0,
            "control: a fitted outer wall must emit arcs\n{wall}"
        );
        for role in [
            ExtrusionRole::ExternalPerimeter,
            ExtrusionRole::Skirt,
            ExtrusionRole::Brim,
        ] {
            let gcode = emit(role, false);
            assert_eq!(arcs(&gcode), 0, "{role:?} was arc fitted at emission\n{gcode}");
            assert_eq!(lines(&gcode), 39, "{role:?} must keep all 39 segments\n{gcode}");
        }
    }

    #[test]
    fn a_straight_line_stays_one_linear_move() {
        let pts: Points = (0..20).map(|i| Point::new_scale(i as f64, 0.)).collect();
        let result = do_arc_fitting(&pts, scale_(0.0125));
        assert_eq!(result.len(), 1);
        assert_eq!(result[0].path_type, EMovePathType::LinearMove);
        assert_eq!(result[0].start_point_index, 0);
        assert_eq!(result[0].end_point_index, 19);
    }

    #[test]
    fn a_sampled_arc_becomes_one_arc_move() {
        let pts = sampled_circle(10., 40, 90.);
        let result = do_arc_fitting(&pts, scale_(0.0125));
        assert!(
            result.iter().any(|d| d.is_arc_move()),
            "a 90-degree arc of radius 10 sampled 40 times must fit: {result:?}"
        );
        let arc = result.iter().find(|d| d.is_arc_move()).expect("checked");
        assert!(
            (arc.arc_data.radius() - scale_(10.)).abs() < scale_(0.05),
            "radius {}",
            arc.arc_data.radius()
        );
        assert_eq!(arc.arc_data.direction, ArcDirection::Ccw);
    }

    #[test]
    fn simplify_reindexes_the_fitting_data_onto_the_reduced_points() {
        let mut pts = sampled_circle(10., 40, 90.);
        // Append a long straight tail, which DP will collapse.
        for i in 1..20 {
            pts.push(Point::new_scale(-(i as f64) * 0.5, 10.));
        }
        let n_before = pts.len();
        let result = do_arc_fitting_and_simplify(&mut pts, scale_(0.0125));
        assert!(pts.len() < n_before, "DP must reduce the straight tail");
        // Every index must be inside the rewritten point list, and consecutive
        // runs must share their boundary point.
        for (i, d) in result.iter().enumerate() {
            assert!(d.end_point_index < pts.len(), "{d:?} vs {}", pts.len());
            assert!(d.start_point_index <= d.end_point_index, "{d:?}");
            if i > 0 {
                assert_eq!(d.start_point_index, result[i - 1].end_point_index);
            }
        }
        assert_eq!(result[0].start_point_index, 0);
        assert_eq!(result.last().expect("non-empty").end_point_index, pts.len() - 1);
    }

    #[test]
    fn a_zero_tolerance_skips_fitting_entirely() {
        let mut pts = sampled_circle(10., 40, 90.);
        let n = pts.len();
        let result = do_arc_fitting_and_simplify(&mut pts, 0.);
        assert_eq!(result.len(), 1);
        assert_eq!(result[0].path_type, EMovePathType::LinearMove);
        // DP with a zero tolerance keeps every point.
        assert_eq!(pts.len(), n);
    }
}
