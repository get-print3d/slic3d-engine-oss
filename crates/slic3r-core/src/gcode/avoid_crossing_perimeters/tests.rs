//! Tests for [`super`], the port of
//! libslic3r/GCode/AvoidCrossingPerimeters.{hpp,cpp}.
//!
//! `third_party/OrcaSlicer/tests/fff_print` and `tests/libslic3r` carry no
//! AvoidCrossingPerimeters test at this pin, so there is nothing to port. These
//! are golden tests against the accuracy-validation fixtures.
//!
//! A note on "two islands": a travel whose two end points sit inside *different*
//! islands has to leave one island and enter the other, so it necessarily crosses
//! a perimeter however it is routed - that is geometry, not a routing failure.
//! The assertion that a detour crosses nothing is therefore made on
//! `M7_offset_ring`, where a travel across the ring's hole *can* be routed around
//! the annulus; the two-island plate (`M11_twin_pillar_cap`, two separated
//! pillars) is where the `max_travel_detour_distance` rejection is tested.

use crate::config::{ConfigOption, FloatOrPercent};
use crate::expolygon::ExPolygon;
use crate::gcode::seam_placer::tests::sliced;
use crate::geometry::segments_intersect;
use crate::libslic3r::unscale;
use crate::multipoint::MultiPoint;
use crate::point::{Point, Vec2d};
use crate::polyline::Polyline;
use crate::print::Print;

use super::{AvoidCrossingPerimeters, TravelContext};

/// A context with the detour policy under test and nothing else in the way.
fn ctx(max_detour: FloatOrPercent) -> TravelContext {
    TravelContext {
        is_support_layer: false,
        origin: Vec2d::zero(),
        last_pos: Point::new(0, 0),
        z_lift_enabled: false,
        max_travel_detour_distance: max_detour,
    }
}

/// How many segments of `travel` cross a contour of `lslices`.
fn crossings(travel: &Polyline, lslices: &[ExPolygon]) -> usize {
    let mut count = 0usize;
    for w in travel.points.windows(2) {
        for ex in lslices {
            for poly in std::iter::once(&ex.contour).chain(ex.holes.iter()) {
                let n = poly.points.len();
                for i in 0..n {
                    if segments_intersect(poly.points[i], poly.points[(i + 1) % n], w[0], w[1]) {
                        count += 1;
                    }
                }
            }
        }
    }
    count
}

/// Two points inside the annulus of a ring, diametrically opposite each other, so
/// that the straight line between them runs through the hole.
fn across_the_hole(ex: &ExPolygon) -> (Point, Point) {
    let hole = &ex.holes[0];
    let hole_bbox = crate::polygon::get_extents(hole);
    let contour_bbox = crate::polygon::get_extents(&ex.contour);
    let center = Point::new(
        (hole_bbox.min.x + hole_bbox.max.x) / 2,
        (hole_bbox.min.y + hole_bbox.max.y) / 2,
    );
    let hole_r = (hole_bbox.max.y - hole_bbox.min.y) / 2;
    let outer_r = (contour_bbox.max.y - contour_bbox.min.y) / 2;
    let mid_r = (hole_r + outer_r) / 2;
    (
        Point::new(center.x, center.y - mid_r),
        Point::new(center.x, center.y + mid_r),
    )
}

fn ring_print() -> Print {
    sliced(
        "M7_offset_ring.stl",
        &[("reduce_crossing_wall", ConfigOption::Bool(true))],
    )
}

fn routed(
    print: &Print,
    layer_idx: usize,
    start: Point,
    end: Point,
    max_detour: FloatOrPercent,
) -> (Polyline, bool) {
    let mut acp = AvoidCrossingPerimeters::new();
    acp.init_layer(print, 0, layer_idx);
    // `new()` starts with `disabled_once` set, the way upstream exempts the very
    // first travel of a print; the export driver clears it on the first call.
    acp.reset_once_modifiers();
    let mut c = ctx(max_detour);
    c.last_pos = start;
    acp.travel_to(&c, end)
}

/// The headline assertion: a travel that would run straight through a hole is
/// routed around the annulus instead, and the routed path crosses no wall.
#[test]
fn a_travel_across_a_hole_is_routed_around_it() {
    let print = ring_print();
    let layer_idx = print.objects()[0].layers().len() / 2;
    let lslices = print.objects()[0].layers()[layer_idx].lslices.clone();
    assert_eq!(lslices.len(), 1, "the ring should slice into one island");
    assert_eq!(lslices[0].holes.len(), 1, "the ring should have one hole");

    let (start, end) = across_the_hole(&lslices[0]);
    assert!(
        lslices[0].contains(start, false),
        "the start is not inside the ring"
    );
    assert!(lslices[0].contains(end, false), "the end is not inside the ring");

    // The direct travel does cross the wall, so there is something to avoid.
    let direct = Polyline::from_two_points(start, end);
    assert!(
        crossings(&direct, &lslices) > 0,
        "the direct travel does not cross a wall, so there is nothing to avoid"
    );

    // No detour limit, so the routing is never thrown away.
    let (travel, _could_be_wipe_disabled) =
        routed(&print, layer_idx, start, end, FloatOrPercent::new(0.0, false));

    assert_eq!(travel.points[0], start, "the detour must start where asked");
    assert_eq!(
        travel.points[travel.points.len() - 1],
        end,
        "the detour must end where asked"
    );
    assert!(
        travel.points.len() > 2,
        "no detour was planned: {} points",
        travel.points.len()
    );
    assert_eq!(
        crossings(&travel, &lslices),
        0,
        "the routed travel still crosses a wall"
    );
}

/// The same travel with `max_travel_detour_distance` set below the length of the
/// detour: the detour must be thrown away and the direct travel returned.
#[test]
fn the_detour_is_rejected_when_it_exceeds_max_detour() {
    let print = ring_print();
    let layer_idx = print.objects()[0].layers().len() / 2;
    let lslices = print.objects()[0].layers()[layer_idx].lslices.clone();
    let (start, end) = across_the_hole(&lslices[0]);

    // First measure the detour with no limit.
    let (routed_pl, _) = routed(&print, layer_idx, start, end, FloatOrPercent::new(0.0, false));
    let direct_length = (end - start).to_vec2d().norm();
    let detour = routed_pl.length() - direct_length;
    assert!(detour > 0.0, "there is no detour to reject");

    // Then allow only a tenth of it.
    let limit_mm = unscale(detour as i64) / 10.0;
    let (travel, could_be_wipe_disabled) = routed(
        &print,
        layer_idx,
        start,
        end,
        FloatOrPercent::new(limit_mm, false),
    );

    assert_eq!(
        travel.points,
        vec![start, end],
        "the over-long detour was not rejected"
    );
    assert!(
        !could_be_wipe_disabled,
        "`max_detour_length_exceeded` must force the wipe back on"
    );
}

/// A plate with two islands: `travel_to` must still plan through the internal
/// boundary (the travel is not contained in one island, so the detour machinery
/// runs), and the `max_travel_detour_distance` rejection must apply there too.
#[test]
fn a_two_island_plate_still_honours_max_detour() {
    let print = sliced(
        "M11_twin_pillar_cap.stl",
        &[("reduce_crossing_wall", ConfigOption::Bool(true))],
    );
    // A layer low enough that the two pillars have not merged into the cap.
    let layer_idx = 20;
    let lslices = print.objects()[0].layers()[layer_idx].lslices.clone();
    assert_eq!(lslices.len(), 2, "the twin pillars should be two islands");

    let center = |ex: &ExPolygon| {
        let b = crate::polygon::get_extents(&ex.contour);
        Point::new((b.min.x + b.max.x) / 2, (b.min.y + b.max.y) / 2)
    };
    let start = center(&lslices[0]);
    let end = center(&lslices[1]);
    let direct_length = (end - start).to_vec2d().norm();

    let (unlimited, _) = routed(&print, layer_idx, start, end, FloatOrPercent::new(0.0, false));
    assert_eq!(unlimited.points[0], start);
    assert_eq!(unlimited.points[unlimited.points.len() - 1], end);

    // A 0.001 mm detour budget rejects anything but the straight line.
    let (limited, _) = routed(&print, layer_idx, start, end, FloatOrPercent::new(0.001, false));
    assert!(
        limited.length() <= direct_length + crate::libslic3r::scaled_epsilon(),
        "a detour longer than the budget survived: {} vs {direct_length}",
        limited.length()
    );
}
