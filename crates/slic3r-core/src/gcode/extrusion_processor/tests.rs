//! Tests for the variable-speed overhang pass.
//!
//! There is no Catch2 suite for `ExtrusionProcessor.hpp` upstream, so these are
//! behavioural: they build a path that hangs half-way off a square island in the
//! layer below and assert the speed the ladder gives it, then assert what moving
//! one option does to that speed.

use super::*;
use crate::expolygon::ExPolygon;
use crate::extrusion_entity::ExtrusionPath;
use crate::extrusion_role::ExtrusionRole;
use crate::polyline::Polyline;

/// A 20 mm square island, as the previous layer's `lslices`.
fn square_island() -> Vec<ExPolygon> {
    let mut p = Polygon::new();
    for (x, y) in [(0., 0.), (20., 0.), (20., 20.), (0., 20.)] {
        p.points.push(Point::new_scale(x, y));
    }
    vec![ExPolygon::from_contour(p)]
}

fn prev_layer() -> LinesDistancer<Linef> {
    LinesDistancer::new(to_unscaled_linesf(&square_island()))
}

/// A straight 10 mm path at `y`, running from x = 5 to x = 15. At `y = 10` it is
/// fully supported; at `y = 25` it is 5 mm clear of the island below.
fn path_at(y: f64, width: f32) -> ExtrusionPath {
    let mut path = ExtrusionPath::new(ExtrusionRole::ExternalPerimeter, 0.05, width, 0.2);
    path.polyline = Polyline {
        fitting_result: Vec::new(),
        points: vec![Point::new_scale(5., y), Point::new_scale(15., y)],
    };
    path
}

fn estimator() -> ExtrusionQualityEstimator {
    let mut e = ExtrusionQualityEstimator::new();
    // Two layers: the first fills `next`, the second shifts it into `prev`.
    e.prepare_for_new_layer(0, Some(&square_island()), &[]);
    e.prepare_for_new_layer(0, Some(&square_island()), &[]);
    e.set_current_object(0);
    e
}

// -- estimate_points_properties -------------------------------------------

#[test]
fn a_supported_point_is_a_boundary_offset_inside_the_layer_below() {
    let pts = estimate_points_properties(&path_at(10., 0.42).polyline.points, &prev_layer(), 0.42, -1., -1.);
    // Signed distance is negative inside; the path's first point (5, 10) is 5 mm
    // from the island's left edge, and `boundary_offset` adds back half a width.
    assert!(pts.len() >= 2);
    assert!(
        (pts[0].distance - (-5.0 + 0.21)).abs() < 1e-3,
        "{:?}",
        pts[0].distance
    );
}

#[test]
fn an_unsupported_point_hangs_clear_of_the_layer_below() {
    let pts = estimate_points_properties(&path_at(25., 0.42).polyline.points, &prev_layer(), 0.42, -1., -1.);
    // 5 mm outside the island's top edge, plus half a width.
    assert!(
        (pts[0].distance - (5.0 + 0.21)).abs() < 1e-3,
        "{:?}",
        pts[0].distance
    );
}

#[test]
fn crossing_the_boundary_inserts_the_crossing_point() {
    // A path that starts well inside the island and ends well outside it.
    let mut path = ExtrusionPath::new(ExtrusionRole::ExternalPerimeter, 0.05, 0.42, 0.2);
    path.polyline = Polyline {
        fitting_result: Vec::new(),
        points: vec![Point::new_scale(10., 10.), Point::new_scale(10., 30.)],
    };
    let pts = estimate_points_properties(&path.polyline.points, &prev_layer(), 0.42, -1., -1.);
    assert!(
        pts.len() > 2,
        "the boundary crossing and the segmentation split should both add points: {}",
        pts.len()
    );
    // One of the inserted points sits on the island's own edge, y = 20.
    assert!(
        pts.iter().any(|p| (p.position.y - 20.0).abs() < 1e-6),
        "{:?}",
        pts.iter().map(|p| p.position.y).collect::<Vec<_>>()
    );
}

// -- the speed ladder ------------------------------------------------------

/// Percentages for the P1S-style ladder the accuracy fixtures use:
/// `overhang_1_4_speed = 0` (which the `< 0.5` gate turns into "no slowdown"),
/// then 50 / 30 / 10 mm/s, against a 200 mm/s wall.
fn fixture_percents(slowdown_for_curled: bool) -> [f64; 6] {
    dynamic_overhang_speed_percents([0., 50., 30., 10.], 50., 200., slowdown_for_curled)
}

#[test]
fn a_zeroed_quarter_speed_means_no_slowdown_not_a_stop() {
    let p = fixture_percents(true);
    assert_eq!(p[0], 100.);
    // `overhang_1_4_speed = 0` -> 100% of the wall speed, not 0%.
    assert_eq!(p[1], 100.);
    assert!((p[2] - 25.0).abs() < 1e-9, "{}", p[2]); // 50 / 200
    assert!((p[3] - 15.0).abs() < 1e-9, "{}", p[3]); // 30 / 200
    assert!((p[4] - 5.0).abs() < 1e-9, "{}", p[4]); //  10 / 200
}

#[test]
fn curled_slowdown_swaps_the_last_speed_section() {
    // The quirk documented on `dynamic_overhang_speed_percents`: the final
    // section is `overhang_4_4_speed` when curled slowdown is on and
    // `bridge_speed` when it is off, and only the former is zero-gated.
    assert_eq!(fixture_percents(true)[5], fixture_percents(true)[4]);
    assert!((fixture_percents(false)[5] - 25.0).abs() < 1e-9); // bridge 50 / 200
}

#[test]
fn a_fully_supported_path_keeps_its_speed() {
    let e = estimator();
    let path = path_at(10., 0.42);
    let pts = e.estimate_extrusion_quality(&path, &fixture_percents(true), 200., 200., true);
    assert!(!pts.is_empty());
    for p in &pts {
        assert_eq!(p.speed, 200.0, "supported point slowed to {}", p.speed);
    }
}

/// The proof for `overhang_4_4_speed`: a fully unsupported extrusion takes the
/// last section's speed, and halving the option halves the speed it gets.
#[test]
fn halving_overhang_4_4_speed_halves_an_unsupported_extrusions_feedrate() {
    let e = estimator();
    let path = path_at(25., 0.42);

    let fast = e.estimate_extrusion_quality(
        &path,
        &dynamic_overhang_speed_percents([0., 50., 30., 10.], 50., 200., true),
        200.,
        200.,
        true,
    );
    let slow = e.estimate_extrusion_quality(
        &path,
        &dynamic_overhang_speed_percents([0., 50., 30., 5.], 50., 200., true),
        200.,
        200.,
        true,
    );
    assert_eq!(fast[0].speed, 10.0, "{:?}", fast);
    assert_eq!(slow[0].speed, 5.0, "{:?}", slow);
}

/// The proof for `overhang_2_4_speed` / `overhang_3_4_speed`: a *partially*
/// supported extrusion lands between two sections and interpolates, so lowering
/// the bracketing option lowers the interpolated speed.
#[test]
fn a_partly_supported_extrusion_interpolates_between_the_quarter_speeds() {
    let e = estimator();
    // Half a width clear of the edge: distance = 0.21 + 0.21 = 0.42 == width,
    // which is the last section's own distance, so clamp to it. Back off to a
    // point that lands between the 50% and 75% overlap sections instead.
    let path = path_at(20.0 + 0.115, 0.42);
    let base = e.estimate_extrusion_quality(&path, &fixture_percents(true), 200., 200., true);
    let lowered = e.estimate_extrusion_quality(
        &path,
        &dynamic_overhang_speed_percents([0., 50., 10., 10.], 50., 200., true),
        200.,
        200.,
        true,
    );
    assert!(
        base[0].speed > lowered[0].speed,
        "lowering overhang_3_4_speed should slow the partly supported point: {} vs {}",
        base[0].speed,
        lowered[0].speed
    );
    assert!(
        base[0].speed < 200.0,
        "the point is an overhang: {}",
        base[0].speed
    );
}

#[test]
fn the_overhang_speed_never_exceeds_the_paths_own_speed() {
    let e = estimator();
    let path = path_at(25., 0.42);
    // A volumetric cap has pulled the wall down to 8 mm/s, below every section.
    let pts = e.estimate_extrusion_quality(&path, &fixture_percents(true), 200., 8., true);
    for p in &pts {
        assert!(p.speed <= 8.0, "overhang ran faster than the wall: {}", p.speed);
    }
}

#[test]
fn overlap_falls_as_the_extrusion_leaves_the_layer_below() {
    let e = estimator();
    let supported =
        e.estimate_extrusion_quality(&path_at(10., 0.42), &fixture_percents(true), 200., 200., true);
    let hanging =
        e.estimate_extrusion_quality(&path_at(25., 0.42), &fixture_percents(true), 200., 200., true);
    assert!(supported[0].overlap > 1.0);
    assert!(hanging[0].overlap < 0.0, "{}", hanging[0].overlap);
}

/// The proof for `slowdown_for_curled_perimeters`: with a curled extrusion sitting
/// underneath, the same fully *supported* path is slowed down; with the flag off
/// it is not.
#[test]
fn curled_lines_below_slow_a_supported_extrusion_down() {
    let curled: Vec<CurledLine> = vec![CurledLine::new(
        Point::new_scale(5., 10.),
        Point::new_scale(15., 10.),
        1.0,
    )];
    let mut e = ExtrusionQualityEstimator::new();
    e.prepare_for_new_layer(0, Some(&square_island()), &curled);
    e.prepare_for_new_layer(0, Some(&square_island()), &curled);
    e.set_current_object(0);

    let path = path_at(10., 0.42);
    let with = e.estimate_extrusion_quality(&path, &fixture_percents(true), 200., 200., true);
    let without = e.estimate_extrusion_quality(&path, &fixture_percents(true), 200., 200., false);

    assert_eq!(
        without[0].speed, 200.0,
        "curled slowdown off should not slow anything"
    );
    assert!(
        with[0].speed < 200.0,
        "curled slowdown on should slow the path over the curled line: {}",
        with[0].speed
    );
}

#[test]
fn an_object_with_no_previous_layer_reports_none() {
    let mut e = ExtrusionQualityEstimator::new();
    e.set_current_object(0);
    assert!(!e.has_previous_layer());
    e.prepare_for_new_layer(0, Some(&square_island()), &[]);
    assert!(
        !e.has_previous_layer(),
        "one layer in, there is still nothing below"
    );
    e.prepare_for_new_layer(0, Some(&square_island()), &[]);
    assert!(e.has_previous_layer());
}
