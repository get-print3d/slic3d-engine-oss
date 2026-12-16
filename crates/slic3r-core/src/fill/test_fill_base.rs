//! Tests for the default methods of the [`Fill`] trait — the `Slic3r::Fill`
//! base-class virtuals of `libslic3r/Fill/FillBase.{hpp,cpp}`.
//!
//! These are separate from [`super::tests`], which ports
//! `tests/fff_print/test_fill.cpp`. Nothing upstream tests the base class
//! directly; what follows is checked against the C++ *declarations* in
//! `third_party/OrcaSlicer/src/libslic3r/Fill/*.hpp`, which is an independent
//! source of truth from the Rust the port produced.
//!
//! The flag tables below are transcribed from those headers, one row per
//! `InfillPattern` arm of `Fill::new_from_type` (`FillBase.cpp:39`). They exist
//! because the flags are `virtual` predicates with no arguments: a filler that
//! answers one of them wrongly still slices, still produces plausible G-code,
//! and only shows up as a print-quality regression (unsorted concentric loops,
//! infill that shifts between layers when it should not).

use crate::expolygon::ExPolygon;
use crate::extrusion_entity::{ExtrusionEntities, ExtrusionEntity};
use crate::extrusion_entity_collection::ExtrusionEntityCollection;
use crate::extrusion_role::ExtrusionRole;
use crate::flow::Flow;
use crate::libslic3r::scale_;
use crate::multipoint::MultiPoint;
use crate::point::Point;
use crate::polygon::Polygon;
use crate::print_config::{GapFillTarget, InfillPattern};
use crate::surface::{Surface, SurfaceType};

use super::fill_base::{bbox_empty, new_from_type, use_bridge_flow, Fill, FillBase, FillParams};
use super::test_util::{square_mm, surface_of};

const FRAC_PI_2: f32 = std::f32::consts::FRAC_PI_2;

/// Every `InfillPattern` `Fill::new_from_type` can build, i.e. all of them bar
/// the `ipCount` sentinel. Written out rather than derived so that a new
/// upstream pattern has to be added here deliberately.
const ALL_PATTERNS: &[InfillPattern] = {
    use InfillPattern as P;
    &[
        P::Monotonic,
        P::MonotonicLine,
        P::Rectilinear,
        P::AlignedRectilinear,
        P::ZigZag,
        P::CrossZag,
        P::LockedZag,
        P::Line,
        P::Grid,
        P::Triangles,
        P::Stars,
        P::Cubic,
        P::AdaptiveCubic,
        P::QuarterCubic,
        P::SupportCubic,
        P::Lightning,
        P::Honeycomb,
        P::Honeycomb3D,
        P::LateralHoneycomb,
        P::LateralLattice,
        P::CrossHatch,
        P::TpmsD,
        P::TpmsFk,
        P::Gyroid,
        P::Concentric,
        P::HilbertCurve,
        P::ArchimedeanChords,
        P::OctagramSpiral,
        P::SupportBase,
        P::ConcentricInternal,
    ]
};

#[test]
fn all_patterns_covers_every_arm_of_new_from_type() {
    // Guards the table above: if upstream gains a pattern and `new_from_type`
    // gains an arm, the tests in this file must see it.
    assert_eq!(ALL_PATTERNS.len(), InfillPattern::Count as usize);
    for p in ALL_PATTERNS {
        assert!(new_from_type(*p).is_some(), "{p:?} has no filler");
    }
    assert!(new_from_type(InfillPattern::Count).is_none());
}

// ---------------------------------------------------------------------------
// The flag virtuals
// ---------------------------------------------------------------------------

/// `bool no_sort() const override { return true; }` — the complete set, from
/// `FillConcentric.hpp:29`, `FillConcentricInternal.hpp:17` and
/// `FillRectilinear.hpp:54` (`FillMonotonic`), `:63` (`FillMonotonicLine`,
/// which `new_from_type` maps to Orca's `FillMonotonicLines`) and `:185`
/// (`FillMonotonicLines`).
///
/// Note `FillAdaptive.hpp:73` and `FillLightning.hpp:36` *explicitly* override
/// it back to `false`; they are deliberately absent here.
const NO_SORT: &[InfillPattern] = {
    use InfillPattern as P;
    &[
        P::Concentric,
        P::ConcentricInternal,
        P::Monotonic,
        P::MonotonicLine,
    ]
};

/// `bool has_consistent_pattern() const override { return true; }` —
/// `FillRectilinear.hpp:197`, `:206`, `:218`. These three are the patterns that
/// index their sweep off `extended_object_bounding_box()` rather than off the
/// layer's own bounding box, so that the pattern does not drift between layers.
const CONSISTENT_PATTERN: &[InfillPattern] = {
    use InfillPattern as P;
    &[P::ZigZag, P::CrossZag, P::LockedZag]
};

/// `bool is_self_crossing() override { return true; }` — `FillAdaptive.hpp:74`
/// and `FillRectilinear.hpp:72` / `:97` / `:110` / `:123`.
///
/// `FillQuarterCubic` is the trap: it sits between `FillCubic` and
/// `FillArchimedeanChords` in the header, is built from the same multi-sweep
/// machinery as `FillCubic` and `FillTriangles`, and yet upstream does *not*
/// give it the override. Same for `FillLateralLattice` and `FillSupportBase`.
const SELF_CROSSING: &[InfillPattern] = {
    use InfillPattern as P;
    &[
        P::AdaptiveCubic,
        P::SupportCubic,
        P::Grid,
        P::Triangles,
        P::Stars,
        P::Cubic,
    ]
};

#[test]
fn no_sort_matches_the_upstream_headers() {
    for p in ALL_PATTERNS {
        let f = new_from_type(*p).unwrap();
        assert_eq!(
            f.no_sort(),
            NO_SORT.contains(p),
            "no_sort() for {p:?} disagrees with FillConcentric.hpp / FillRectilinear.hpp"
        );
    }
}

#[test]
fn has_consistent_pattern_matches_the_upstream_headers() {
    for p in ALL_PATTERNS {
        let f = new_from_type(*p).unwrap();
        assert_eq!(
            f.has_consistent_pattern(),
            CONSISTENT_PATTERN.contains(p),
            "has_consistent_pattern() for {p:?} disagrees with FillRectilinear.hpp"
        );
    }
}

#[test]
fn is_self_crossing_matches_the_upstream_headers() {
    for p in ALL_PATTERNS {
        let f = new_from_type(*p).unwrap();
        assert_eq!(
            f.is_self_crossing(),
            SELF_CROSSING.contains(p),
            "is_self_crossing() for {p:?} disagrees with FillRectilinear.hpp / FillAdaptive.hpp"
        );
    }
}

#[test]
fn use_bridge_flow_is_false_for_every_pattern() {
    // An upstream quirk worth pinning. `Fill::use_bridge_flow()` is virtual and
    // four fillers bother to override it — Fill3DHoneycomb.hpp:20,
    // FillGyroid.hpp:17, FillTpmsD.hpp:21, FillTpmsFK.hpp:21 — and every one of
    // them overrides it to `false`, which is what the base class already
    // returns. (In PrusaSlicer the 3D-honeycomb and gyroid overrides return
    // `true`; Orca flipped them and kept the now-redundant overrides.) So the
    // whole `Fill::use_bridge_flow(InfillPattern)` cache is uniformly false,
    // and `Fill.cpp:919`'s `params.bridge = is_bridge || use_bridge_flow(...)`
    // is in practice just `is_bridge`.
    //
    // A reader who sees those four overrides and "restores" the Prusa values
    // would silently switch whole-object infill onto bridge flow. This is the
    // test that stops it.
    for p in ALL_PATTERNS {
        let f = new_from_type(*p).unwrap();
        assert!(!f.use_bridge_flow(), "use_bridge_flow() is true for {p:?}");
        assert!(!use_bridge_flow(*p), "use_bridge_flow({p:?}) is true");
    }
    // The sentinel has no filler; the free function must not panic on it.
    assert!(!use_bridge_flow(InfillPattern::Count));
}

// ---------------------------------------------------------------------------
// `_layer_angle`
// ---------------------------------------------------------------------------

/// Patterns whose `_layer_angle(idx)` is overridden to a constant `0.f`:
/// `FillPlanePath.hpp:50` and `FillRectilinear.hpp:45` / `:76` / `:88` / `:101`
/// / `:114` / `:127` / `:140` / `:161`.
const FLAT_LAYER_ANGLE: &[InfillPattern] = {
    use InfillPattern as P;
    &[
        P::AlignedRectilinear,
        P::Grid,
        P::LateralLattice,
        P::Triangles,
        P::Stars,
        P::Cubic,
        P::QuarterCubic,
        P::LateralHoneycomb,
        P::SupportBase,
        P::HilbertCurve,
        P::ArchimedeanChords,
        P::OctagramSpiral,
    ]
};

#[test]
fn layer_angle_alternates_by_default_and_is_flat_where_overridden() {
    for p in ALL_PATTERNS {
        let f = new_from_type(*p).unwrap();
        for idx in 0..6usize {
            let got = f.layer_angle(idx);
            let want = if FLAT_LAYER_ANGLE.contains(p) {
                0.0
            } else if *p == InfillPattern::Honeycomb {
                // FillHoneycomb.hpp:53 — the only non-constant override.
                (std::f64::consts::PI / 3.0) as f32 * (idx % 3) as f32
            } else if idx & 1 != 0 {
                FRAC_PI_2
            } else {
                0.0
            };
            assert!(
                (got - want).abs() < 1e-6,
                "layer_angle({idx}) for {p:?}: got {got}, want {want}"
            );
        }
    }
}

#[test]
fn is_using_template_angle_flattens_the_default_layer_angle() {
    // `FillBase.hpp:206`: `is_using_template_angle ? 0.f : (idx & 1) ? pi/2 : 0`.
    // The flag only reaches the *base* implementation, so an override that
    // returns a constant is unaffected — which is why the assertion below is
    // split rather than "everything becomes zero".
    for p in ALL_PATTERNS {
        let mut f = new_from_type(*p).unwrap();
        f.base_mut().is_using_template_angle = true;
        let overridden = FLAT_LAYER_ANGLE.contains(p) || *p == InfillPattern::Honeycomb;
        for idx in 0..4usize {
            let got = f.layer_angle(idx);
            if !overridden {
                assert_eq!(got, 0.0, "template angle not honoured by {p:?} at {idx}");
            }
        }
        if !overridden {
            // And it really is the flag doing it, not a constant-zero override.
            f.base_mut().is_using_template_angle = false;
            assert!((f.layer_angle(1) - FRAC_PI_2).abs() < 1e-6, "{p:?}");
        }
    }
}

// ---------------------------------------------------------------------------
// `_infill_direction`
// ---------------------------------------------------------------------------

/// A rectilinear filler is enough: `_infill_direction` is not overridden by any
/// upstream filler, so any concrete type exercises the same code.
fn directed(
    angle: f32,
    layer_id: usize,
    template_angle: bool,
    bbox: Option<(f64, f64, f64, f64)>,
    surface: &Surface,
) -> (f32, Point) {
    let mut f = new_from_type(InfillPattern::Rectilinear).unwrap();
    f.base_mut().angle = angle;
    f.base_mut().layer_id = layer_id;
    f.base_mut().is_using_template_angle = template_angle;
    if let Some((x0, y0, x1, y1)) = bbox {
        f.base_mut().bounding_box = crate::bounding_box::BoundingBox::from_min_max(
            Point::new_scale(x0, y0),
            Point::new_scale(x1, y1),
        );
    }
    f.infill_direction(surface)
}

fn internal_surface() -> Surface {
    surface_of(ExPolygon {
        contour: square_mm(40.0),
        holes: vec![],
    })
}

#[test]
fn infill_direction_adds_a_quarter_turn_to_the_configured_angle() {
    // `FillBase.cpp` closes with `out_angle += float(M_PI/2.)` unconditionally.
    // Dropping that is the single most likely edit here, and it rotates every
    // infill in the print by 90 degrees without failing anything else.
    let s = internal_surface();
    let (a, _) = directed(0.0, usize::MAX, false, None, &s);
    assert!((a - FRAC_PI_2).abs() < 1e-6, "got {a}");

    let (a, _) = directed(0.25, usize::MAX, false, None, &s);
    assert!((a - (0.25 + FRAC_PI_2)).abs() < 1e-6, "got {a}");
}

#[test]
fn infill_direction_treats_the_undefined_angle_sentinel_as_zero() {
    // `angle` is initialised to `f32::MAX` ("undefined") by `Fill::Fill()`, and
    // `_infill_direction` rewrites it to 0 before using it. Without that
    // rewrite the result is `f32::MAX + pi/2`, which is still `f32::MAX` — a
    // finite float, so nothing downstream traps; the infill simply comes out at
    // a garbage angle.
    let s = internal_surface();
    let (a, _) = directed(f32::MAX, usize::MAX, false, None, &s);
    assert!((a - FRAC_PI_2).abs() < 1e-6, "sentinel leaked through: {a}");

    // And the sentinel really is what `FillBase::default()` starts from.
    assert_eq!(FillBase::new().angle, f32::MAX);
}

#[test]
fn infill_direction_divides_the_layer_index_by_thickness_layers() {
    // `FillBase.cpp:311`: `_layer_angle(this->layer_id / surface->thickness_layers)`.
    // Drop the division and every layer of a multi-layer surface (support
    // interfaces, `thickness_layers > 1`) alternates when it should not.
    let mut s = internal_surface();
    s.thickness_layers = 2;

    // layer 2 / 2 = 1 -> odd -> +pi/2.
    let (a, _) = directed(0.0, 2, false, None, &s);
    assert!((a - (FRAC_PI_2 + FRAC_PI_2)).abs() < 1e-6, "got {a}");

    // layer 3 / 2 = 1 -> still odd. Without the division, 3 is odd too, so this
    // pairs with the case below to pin the division rather than the parity.
    let (a, _) = directed(0.0, 3, false, None, &s);
    assert!((a - (FRAC_PI_2 + FRAC_PI_2)).abs() < 1e-6, "got {a}");

    // layer 2 / 1 = 2 -> even -> no extra turn. Same layer index, single-layer
    // surface: the only thing that changed is the divisor.
    s.thickness_layers = 1;
    let (a, _) = directed(0.0, 2, false, None, &s);
    assert!((a - FRAC_PI_2).abs() < 1e-6, "got {a}");
}

#[test]
fn infill_direction_lets_the_bridge_angle_win_outright() {
    // Upstream is an `if / else if`: a surface with `bridge_angle >= 0` takes
    // the configured angle *and* the per-layer alternation out of play. Turning
    // it into two independent `if`s — the obvious "simplification" — leaves the
    // alternation stacked on top of the bridge direction, and bridges over
    // every odd layer come out across the span instead of along it.
    let mut s = internal_surface();
    s.bridge_angle = 0.7;

    // Configured angle 0.25 and an odd layer id, both of which must be ignored.
    let (a, _) = directed(0.25, 1, false, None, &s);
    assert!((a - (0.7 + FRAC_PI_2)).abs() < 1e-6, "got {a}");

    // A zero bridge angle is still a bridge angle: the test is `>= 0`, not `> 0`.
    s.bridge_angle = 0.0;
    let (a, _) = directed(0.25, 1, false, None, &s);
    assert!((a - FRAC_PI_2).abs() < 1e-6, "got {a}");

    // -1 is "no bridge", and then the configured angle and the layer parity do
    // apply. This is the control for the two assertions above.
    s.bridge_angle = -1.0;
    let (a, _) = directed(0.25, 1, false, None, &s);
    assert!((a - (0.25 + FRAC_PI_2 + FRAC_PI_2)).abs() < 1e-6, "got {a}");
}

#[test]
fn infill_direction_shifts_to_the_object_bbox_when_there_is_one() {
    // The reference point is the object's bounding-box centre, and falls back
    // to the *surface's* extents only when the bounding box is undefined ("only
    // in unit tests", says the comment upstream). Swapping the two branches
    // makes every pattern that keys off the shift — gyroid, honeycomb, the
    // plane paths — drift relative to the object between layers, which no
    // single-layer test would notice.
    //
    // The surface here is a 40 mm square at the origin (centre 20, 20); the
    // object box is deliberately elsewhere (centre 60, 10).
    let s = internal_surface();

    let (_, shift) = directed(0.0, usize::MAX, false, None, &s);
    assert_eq!(shift, Point::new_scale(20.0, 20.0));

    let (_, shift) = directed(0.0, usize::MAX, false, Some((10.0, 0.0, 110.0, 20.0)), &s);
    assert_eq!(shift, Point::new_scale(60.0, 10.0));
}

#[test]
fn bbox_empty_recognises_the_default_bounding_box() {
    // `Fill::Fill()` starts the box at (0,0)-(-1,-1), which is "empty" only
    // under upstream's `min > max` test. A `BoundingBox::is_empty()` written as
    // `min >= max` or as a zero-area test would answer differently, and the
    // shift above would silently become (0, 0).
    let f = FillBase::new();
    assert!(bbox_empty(&f.bounding_box));

    let mut f = FillBase::new();
    f.set_bounding_box(&crate::bounding_box::BoundingBox::from_min_max(
        Point::new_scale(1.0, 1.0),
        Point::new_scale(1.0, 1.0),
    ));
    assert!(
        !bbox_empty(&f.bounding_box),
        "a degenerate point box is not empty"
    );
}

// ---------------------------------------------------------------------------
// `fill_surface_extrusion`
// ---------------------------------------------------------------------------

/// A flow whose spacing is *not* the spacing the filler was given, so that
/// `Flow::with_spacing(self.spacing)` produces a visibly different extrusion.
fn test_flow() -> Flow {
    Flow::new(0.45, 0.2, 0.4).unwrap()
}

/// `Layer::make_fills` hands every filler the print and print-object configs.
/// `FillConcentricInternal` asserts on them and the flow-rate-calibration
/// branch of `fill_surface_extrusion` reads the object config, so the tests
/// need long-lived ones.
fn print_config() -> &'static crate::print_config::PrintConfig {
    static C: std::sync::OnceLock<crate::print_config::PrintConfig> = std::sync::OnceLock::new();
    C.get_or_init(crate::print_config::PrintConfig::defaults)
}

fn print_object_config() -> &'static crate::print_config::PrintObjectConfig {
    static C: std::sync::OnceLock<crate::print_config::PrintObjectConfig> = std::sync::OnceLock::new();
    C.get_or_init(crate::print_config::PrintObjectConfig::defaults)
}

/// Builds a filler for `pattern` over a 40 mm square at `density`, runs
/// `fill_surface_extrusion` and returns what it pushed.
fn extrude(
    pattern: InfillPattern,
    density: f32,
    mutate: impl FnOnce(&mut FillParams<'static>),
) -> (ExtrusionEntities, bool) {
    let flow = test_flow();
    let mut f = new_from_type(pattern).unwrap();
    f.base_mut().spacing = f64::from(flow.spacing());
    f.base_mut().angle = 0.0;
    f.base_mut().layer_id = 0;
    f.base_mut().z = 0.2;
    f.base_mut().print_config = Some(print_config());
    f.base_mut().print_object_config = Some(print_object_config());
    // BBS: `Layer::make_fills` fills this in for every filler; only
    // `FillConcentricInternal` reads it, and it is the sole source of geometry
    // for that filler's own `fill_surface_extrusion` override.
    f.base_mut().no_overlap_expolygons = vec![ExPolygon {
        contour: square_mm(side_mm()),
        holes: vec![],
    }];
    // `Layer::make_fills` always calls `set_bounding_box`. The three
    // `has_consistent_pattern()` fillers index their sweep off
    // `extended_object_bounding_box()` and produce nothing without it.
    f.base_mut()
        .set_bounding_box(&crate::bounding_box::BoundingBox::from_min_max(
            Point::new_scale(0.0, 0.0),
            Point::new_scale(side_mm(), side_mm()),
        ));
    let no_sort = f.no_sort();

    let mut params = FillParams {
        density,
        flow,
        extrusion_role: ExtrusionRole::SolidInfill,
        dont_adjust: false,
        // `FillParams`'s own defaults for these two are 0 (Fill.cpp:265) and
        // `Fill.cpp:849` overwrites them from the region config before any
        // filler sees them. Left at 0 — with `z` also 0 — `FillLateralLattice`
        // runs its two sweeps at the *same* angle and the *same* shift, the
        // coincident lines give `take_polyline` two intersections at one
        // contour vertex, and it trips `assert(idx_start != idx_end)`
        // (FillBase.cpp:532, ported at fill_base.rs:898). The values below are
        // `init_fff_params()`'s: PrintConfig.cpp:2798 and :2808.
        lateral_lattice_angle_1: -45.0,
        lateral_lattice_angle_2: 45.0,
        layer_height: 0.2,
        ..FillParams::default()
    };
    mutate(&mut params);

    let surface = surface_of(ExPolygon {
        contour: square_mm(40.0),
        holes: vec![],
    });
    let mut out = ExtrusionEntities::new();
    f.fill_surface_extrusion(&surface, &params, &mut out);
    (out, no_sort)
}

fn only_collection(out: &ExtrusionEntities) -> &ExtrusionEntityCollection {
    assert_eq!(out.len(), 1, "expected exactly one collection");
    match &out[0] {
        ExtrusionEntity::Collection(c) => c,
        other => panic!("expected a collection, got {other:?}"),
    }
}

/// Total extruded length, in scaled units. `ExtrusionEntityCollection::length()`
/// is `None` by design — upstream throws from it — so the sum is taken here.
fn extruded_length(eec: &ExtrusionEntityCollection) -> f64 {
    eec.entities
        .iter()
        .map(|e| e.length().expect("a leaf entity has a length"))
        .sum()
}

#[test]
fn fill_surface_extrusion_wraps_the_paths_in_one_collection() {
    let (out, _) = extrude(InfillPattern::Rectilinear, 0.4, |_| {});
    let eec = only_collection(&out);
    assert!(!eec.entities.is_empty());
    for e in &eec.entities {
        assert!(
            matches!(e, ExtrusionEntity::Path(_)),
            "the non-arachne branch emits plain paths"
        );
        assert_eq!(e.role(), ExtrusionRole::SolidInfill);
    }
}

#[test]
fn fill_surface_extrusion_emits_nothing_when_the_fill_is_empty() {
    // Upstream guards the whole body with `if (!polylines.empty() || ...)`.
    // Dropping the guard pushes an empty collection onto the layer for every
    // surface too small to fill, and an empty `ExtrusionEntityCollection` is
    // not harmless downstream: it is a sortable, travel-generating entity.
    let flow = test_flow();
    let mut f = new_from_type(InfillPattern::Rectilinear).unwrap();
    f.base_mut().spacing = f64::from(flow.spacing());
    f.base_mut().angle = 0.0;
    let params = FillParams {
        density: 0.4,
        flow,
        extrusion_role: ExtrusionRole::SolidInfill,
        ..FillParams::default()
    };
    // A 0.05 mm square: `fill_surface` shrinks it by `0.5 * spacing` first, so
    // nothing survives the offset.
    let surface = surface_of(ExPolygon {
        contour: square_mm(0.05),
        holes: vec![],
    });
    let mut out = ExtrusionEntities::new();
    f.fill_surface_extrusion(&surface, &params, &mut out);
    assert!(out.is_empty(), "{out:?}");
}

#[test]
fn fill_surface_extrusion_propagates_no_sort_from_the_filler() {
    // `eec->no_sort = this->no_sort()`. Hardcoding `false` here is invisible in
    // any single-pattern test and destroys concentric infill, whose loops must
    // be printed inside-out in the order the generator emitted them.
    for p in [
        InfillPattern::Rectilinear,
        InfillPattern::Monotonic,
        InfillPattern::MonotonicLine,
    ] {
        let (out, no_sort) = extrude(p, 1.0, |_| {});
        let eec = only_collection(&out);
        assert_eq!(eec.no_sort, no_sort, "{p:?}");
        assert_eq!(eec.can_sort(), !no_sort, "{p:?}");
    }
    // ...and the two differ, so the assertion above is not vacuous.
    assert!(!new_from_type(InfillPattern::Rectilinear).unwrap().no_sort());
    assert!(new_from_type(InfillPattern::Monotonic).unwrap().no_sort());
}

#[test]
fn fill_surface_extrusion_respaces_the_flow_unless_the_flow_is_internal() {
    // Two things are pinned here, and neither is visible in a test that leaves
    // `spacing` equal to `flow.spacing()`, because then both branches agree.
    //
    // 1. The `using_internal_flow` branch is a bare comment upstream — the whole
    //    behaviour is in *not* recomputing the flow. Inverting the condition is
    //    a one-character bug that changes every sparse-infill extrusion in the
    //    print.
    // 2. The spacing fed to `Flow::with_spacing` is the one the *generator left
    //    behind*, not the one the caller set: upstream's comment is "calculate
    //    actual flow from spacing (which might have been adjusted by the infill
    //    pattern generator)". Reading `this->spacing` before `fill_surface`
    //    instead of after it is a plausible reordering, and the assertion below
    //    that the spacing actually moved is what makes this half non-vacuous.
    let flow = test_flow();
    let spacing_asked = 0.60_f32;
    assert!(
        (flow.spacing() - spacing_asked).abs() > 0.05,
        "the two flows must differ for this test to mean anything"
    );
    let original_mm3 = flow.mm3_per_mm().unwrap();

    for internal in [false, true] {
        let mut f = new_from_type(InfillPattern::Rectilinear).unwrap();
        f.base_mut().spacing = f64::from(spacing_asked);
        f.base_mut().angle = 0.0;
        let params = FillParams {
            density: 1.0,
            flow,
            extrusion_role: ExtrusionRole::SolidInfill,
            using_internal_flow: internal,
            // Let `_adjust_solid_spacing` move the spacing, so that the value
            // before the fill and the value after it are different numbers.
            dont_adjust: false,
            ..FillParams::default()
        };
        let surface = surface_of(ExPolygon {
            contour: square_mm(40.0),
            holes: vec![],
        });
        let mut out = ExtrusionEntities::new();
        f.fill_surface_extrusion(&surface, &params, &mut out);

        let spacing_after = f.base().spacing as f32;
        assert!(
            (spacing_after - spacing_asked).abs() > 1e-4,
            "the generator was expected to adjust the spacing; it stayed at {spacing_after}"
        );
        let respaced = flow.with_spacing(spacing_after).unwrap();
        let respaced_mm3 = respaced.mm3_per_mm().unwrap();
        assert!((original_mm3 - respaced_mm3).abs() > 1e-6);
        let (want_mm3, want_width) = if internal {
            (original_mm3, flow.width())
        } else {
            (respaced_mm3, respaced.width())
        };

        let eec = only_collection(&out);
        assert!(!eec.entities.is_empty());
        for e in &eec.entities {
            let ExtrusionEntity::Path(p) = e else {
                unreachable!()
            };
            assert!(
                (p.mm3_per_mm - want_mm3).abs() < 1e-9,
                "using_internal_flow = {internal}: mm3_per_mm {} != {want_mm3}",
                p.mm3_per_mm
            );
            assert!(
                (p.width - want_width).abs() < 1e-6,
                "using_internal_flow = {internal}: width {} != {want_width}",
                p.width
            );
            // The height always comes from the *original* flow, in both
            // branches: `params.flow.height()`.
            assert!((p.height - flow.height()).abs() < 1e-6);
        }
    }
}
#[test]
fn fill_surface_extrusion_marks_the_paths_unreversible_when_asked() {
    // `if (!params.can_reverse || is_flow_calib) ... set_reverse()`. The paths
    // are *appended* reversible and then demoted, so a missing demotion leaves
    // them reversible and the path planner is free to flip them — which is
    // exactly what monotonic top surfaces must not allow.
    let (out, _) = extrude(InfillPattern::Rectilinear, 1.0, |p| p.can_reverse = true);
    let eec = only_collection(&out);
    assert!(eec.entities.iter().all(|e| e.can_reverse()));

    let (out, _) = extrude(InfillPattern::Rectilinear, 1.0, |p| p.can_reverse = false);
    let eec = only_collection(&out);
    assert!(!eec.entities.is_empty());
    assert!(eec.entities.iter().all(|e| !e.can_reverse()));
}

#[test]
fn fill_surface_extrusion_keeps_the_geometry_fill_surface_produced() {
    // The extrusion wrapper must not lose, split or reorder paths. Comparing
    // against a second, independent run of `fill_surface` gives the test a
    // source of truth that does not come from `fill_surface_extrusion` itself.
    let flow = test_flow();
    let surface = surface_of(ExPolygon {
        contour: square_mm(40.0),
        holes: vec![],
    });
    let params = FillParams {
        density: 0.4,
        flow,
        extrusion_role: ExtrusionRole::SolidInfill,
        dont_adjust: false,
        ..FillParams::default()
    };

    let mut a = new_from_type(InfillPattern::Rectilinear).unwrap();
    a.base_mut().spacing = f64::from(flow.spacing());
    a.base_mut().angle = 0.0;
    let polylines = a.fill_surface(&surface, &params);
    assert!(!polylines.is_empty());

    let mut b = new_from_type(InfillPattern::Rectilinear).unwrap();
    b.base_mut().spacing = f64::from(flow.spacing());
    b.base_mut().angle = 0.0;
    let mut out = ExtrusionEntities::new();
    b.fill_surface_extrusion(&surface, &params, &mut out);
    let eec = only_collection(&out);

    let valid: Vec<_> = polylines.iter().filter(|pl| pl.is_valid()).collect();
    assert_eq!(eec.entities.len(), valid.len());
    for (e, pl) in eec.entities.iter().zip(&valid) {
        let ExtrusionEntity::Path(p) = e else {
            unreachable!()
        };
        assert_eq!(&p.polyline, *pl);
    }
}

#[test]
fn fill_surface_extrusion_lays_down_the_length_the_density_asks_for() {
    // An independent check on the whole chain: for a rectilinear fill of a
    // convex region, total extruded length ~ area * density / spacing. That is
    // geometry, not a restatement of the code — it catches a spacing that is
    // half or double what it should be, a density that is read as a percentage
    // rather than a fraction, and a fill that quietly covers only part of the
    // surface.
    let flow = test_flow();
    let side = 40.0_f64;
    let spacing = f64::from(flow.spacing());

    for density in [0.2_f32, 0.4, 1.0] {
        let (out, _) = extrude(InfillPattern::Rectilinear, density, |_| {});
        let eec = only_collection(&out);
        let got = extruded_length(eec);

        // `fill_surface` first shrinks the region by half a spacing all round.
        let inner = side - spacing;
        let want = scale_(inner * inner * f64::from(density) / spacing);
        let ratio = got / want;
        assert!(
            (0.9..1.12).contains(&ratio),
            "density {density}: extruded {got:.0}, expected ~{want:.0} (ratio {ratio:.3})"
        );
    }
}

#[test]
fn fill_surface_extrusion_uses_the_arachne_branch_for_concentric() {
    // `params.use_arachne` switches `fill_surface_extrusion` onto
    // `fill_surface_arachne` / `fill_surface_single_thick`. Concentric is the
    // only ported filler that implements the thick overload, so this is the one
    // pattern where the branch is observable: with the flag off it goes through
    // `fill_surface`, with it on through the `ThickPolylines` path. Both must
    // produce infill.
    let flow = test_flow();
    let surface = surface_of(ExPolygon {
        contour: square_mm(40.0),
        holes: vec![],
    });
    for use_arachne in [false, true] {
        let mut f = new_from_type(InfillPattern::Concentric).unwrap();
        f.base_mut().spacing = f64::from(flow.spacing());
        f.base_mut().angle = 0.0;
        let params = FillParams {
            density: 1.0,
            flow,
            extrusion_role: ExtrusionRole::SolidInfill,
            use_arachne,
            layer_height: 0.2,
            dont_adjust: false,
            ..FillParams::default()
        };
        let mut out = ExtrusionEntities::new();
        f.fill_surface_extrusion(&surface, &params, &mut out);
        let eec = only_collection(&out);
        assert!(!eec.entities.is_empty(), "use_arachne = {use_arachne}");
        assert!(eec.no_sort, "concentric is never sorted");
        // Every point must still lie inside the 40 mm square.
        for e in &eec.entities {
            let ExtrusionEntity::Path(p) = e else { continue };
            for pt in &p.polyline.points {
                assert!(
                    pt.x >= -100 && pt.x <= scale_(side_mm()) as i64 + 100,
                    "use_arachne = {use_arachne}: {pt:?} escaped the square"
                );
                assert!(pt.y >= -100 && pt.y <= scale_(side_mm()) as i64 + 100);
            }
        }
    }
}

fn side_mm() -> f64 {
    40.0
}

/// An object config with `gap_fill_target` set to `value`, leaked so it can be
/// handed to `Fill::print_object_config`, which borrows for `'a`.
fn object_config_with_gap_fill(value: GapFillTarget) -> &'static crate::print_config::PrintObjectConfig {
    let mut c = crate::print_config::PrintObjectConfig::defaults();
    assert!(
        c.set_option("gap_fill_target", crate::config::ConfigOption::enum_value(value)),
        "gap_fill_target = {value:?}"
    );
    Box::leak(Box::new(c))
}

/// A wedge that tapers to well under one extrusion width: precisely the geometry
/// gap fill exists for. The rectilinear filler covers the fat end and leaves the
/// thin end bare, and the bare part is what `create_gap_fill` medial-axises.
fn gap_fill_wedge() -> ExPolygon {
    ExPolygon {
        contour: Polygon::from_points(vec![
            Point::new_scale(0.0, 0.0),
            Point::new_scale(40.0, 0.0),
            Point::new_scale(40.0, 0.05),
            Point::new_scale(0.0, 8.0),
        ]),
        holes: vec![],
    }
}

/// Run `create_gap_fill` over the wedge and report the `GapFill` path length it
/// produced, in scaled units.
fn gap_fill_mm(
    surface_type: SurfaceType,
    target: GapFillTarget,
    role: ExtrusionRole,
    with_object_config: bool,
) -> f64 {
    let flow = test_flow();
    let mut surface = surface_of(gap_fill_wedge());
    surface.surface_type = surface_type;
    let params = FillParams {
        density: 1.0,
        flow,
        extrusion_role: role,
        dont_adjust: false,
        ..FillParams::default()
    };
    let mut f = new_from_type(InfillPattern::Rectilinear).unwrap();
    f.base_mut().spacing = f64::from(flow.spacing());
    f.base_mut().angle = 0.0;
    if with_object_config {
        f.base_mut().print_object_config = Some(object_config_with_gap_fill(target));
    }
    // `Layer::make_fills` sets this; `create_gap_fill` diffs the extrusions it
    // was given *out* of it, so an empty one can only ever produce nothing.
    f.base_mut().no_overlap_expolygons = vec![gap_fill_wedge()];

    let mut out = ExtrusionEntityCollection::new();
    // Lay the fill first: `fill_surface_extrusion` calls `create_gap_fill` last,
    // over the area its own extrusions did not cover.
    let mut entities = ExtrusionEntities::new();
    f.fill_surface_extrusion(&surface, &params, &mut entities);
    if let Some(ExtrusionEntity::Collection(eec)) = entities.first() {
        out = eec.clone();
    }
    out.entities
        .iter()
        .filter_map(|e| match e {
            ExtrusionEntity::Path(p) if p.role() == ExtrusionRole::GapFill => Some(p.polyline.length()),
            _ => None,
        })
        .map(crate::libslic3r::unscale_)
        .sum::<f64>()
}

/// `Fill::_create_gap_fill` (`Fill/FillBase.cpp:194`), the whole gate.
///
/// This replaces a test that pinned the function as an unported no-op. That pin
/// would still be green today: with `print_object_config` unset -- the value a
/// default `FillBase` carries -- upstream's own first line returns early, so the
/// no-op assertion never depended on the body being missing.
#[test]
fn create_gap_fill_fills_the_leftover_wedge_only_where_the_target_allows() {
    let everywhere = gap_fill_mm(
        SurfaceType::Top,
        GapFillTarget::Everywhere,
        ExtrusionRole::SolidInfill,
        true,
    );
    assert!(
        everywhere > 0.0,
        "gap_fill_target = everywhere produced no gap fill on a tapering wedge"
    );

    // The three gates upstream applies, each with the same geometry.
    assert_eq!(
        gap_fill_mm(
            SurfaceType::Top,
            GapFillTarget::Nowhere,
            ExtrusionRole::SolidInfill,
            true
        ),
        0.0,
        "gap_fill_target = nowhere must produce nothing; it is the shipped default"
    );
    assert_eq!(
        gap_fill_mm(
            SurfaceType::InternalSolid,
            GapFillTarget::TopBottom,
            ExtrusionRole::SolidInfill,
            true
        ),
        0.0,
        "an internal solid surface is gap-filled only under `everywhere`"
    );
    assert!(
        gap_fill_mm(
            SurfaceType::InternalSolid,
            GapFillTarget::Everywhere,
            ExtrusionRole::SolidInfill,
            true
        ) > 0.0,
        "an internal solid surface IS gap-filled under `everywhere`"
    );
    assert_eq!(
        gap_fill_mm(
            SurfaceType::Top,
            GapFillTarget::Everywhere,
            ExtrusionRole::BridgeInfill,
            true
        ),
        0.0,
        "upstream's `!is_bridge(role)` guard wraps the emission, not just the filter"
    );
    assert_eq!(
        gap_fill_mm(
            SurfaceType::Top,
            GapFillTarget::Everywhere,
            ExtrusionRole::SolidInfill,
            false
        ),
        0.0,
        "upstream returns early when the object config pointer is null"
    );
}

#[test]
fn the_octree_and_lightning_setters_are_inert_on_other_fillers() {
    // `Layer::make_fills` calls `set_adaptive_octree` on *every* filler and
    // `set_lightning_generator` only after a `dynamic_cast`; here both are
    // trait methods with empty default bodies, standing in for the failed cast.
    // The property that matters is that they change nothing: a default body
    // that touched `base_mut()` would corrupt the filler for every pattern that
    // does not want an octree.
    for p in ALL_PATTERNS {
        let mut f = new_from_type(*p).unwrap();
        f.base_mut().spacing = 0.45;
        f.base_mut().angle = 0.125;
        f.base_mut().layer_id = 3;
        let before = f.base().clone();
        f.set_adaptive_octree(None);
        f.set_lightning_generator(None);
        assert_eq!(f.base(), &before, "a setter mutated {p:?}");
    }
}

#[test]
fn set_lock_region_param_is_ignored_by_every_filler_but_locked_zag() {
    // `FillRectilinear.hpp:212` gives `FillLockedZag` the only override; every
    // other filler inherits the empty body. `Layer::make_fills` calls it
    // unconditionally, so an override leaking onto a sibling type would be a
    // silent cross-pattern coupling.
    use super::fill_base::LockRegionParam;
    let param = LockRegionParam {
        skin_density_params: vec![(0.25, vec![])],
        ..LockRegionParam::default()
    };
    for p in ALL_PATTERNS {
        let mut f = new_from_type(*p).unwrap();
        f.base_mut().spacing = 0.45;
        let before = f.base().clone();
        f.set_lock_region_param(&param);
        assert_eq!(f.base(), &before, "{p:?} moved its FillBase");
    }
}

#[test]
fn every_filler_starts_from_the_protected_base_constructor() {
    // `Fill::Fill()` is the only constructor upstream; each subclass's default
    // ctor runs it. A `Default` impl in the port that filled in its own numbers
    // — a non-MAX angle, a zero layer_id instead of size_t(-1) — would change
    // the infill direction of every first layer.
    let want = FillBase::new();
    for p in ALL_PATTERNS {
        let f = new_from_type(*p).unwrap();
        assert_eq!(f.base(), &want, "{p:?} does not start from Fill::Fill()");
    }
    assert_eq!(want.layer_id, usize::MAX);
    assert_eq!(want.spacing, 0.0);
    assert_eq!(want.overlap, 0.0);
    assert_eq!(want.loop_clipping, 0);
    assert_eq!(want.link_max_length, 0);
    assert!(!want.is_using_template_angle);
}

// ---------------------------------------------------------------------------
// A surface-level sanity sweep over every pattern
// ---------------------------------------------------------------------------

#[test]
fn every_pattern_fills_a_plain_square_inside_the_square() {
    // The patterns that need an octree (adaptive / support cubic) or a
    // generator (lightning) legitimately produce nothing without one; the rest
    // must produce infill, and none of them may wander outside the region.
    let flow = test_flow();
    let side = 40.0;
    let max = scale_(side) as i64;
    // `fill_surface` insets by half a spacing, so the result should sit well
    // inside; allow one extrusion width of slack for the connectors.
    let slack = scale_(f64::from(flow.width())) as i64;

    // `LockedZag` too: `FillLockedZag::fill_surface_extrusion` fills only the
    // regions its `LockRegionParam` (collected by `group_fills`) lists, and an
    // empty one yields nothing upstream (FillRectilinear.cpp:3523, 3546).
    let needs_external_state = [
        InfillPattern::AdaptiveCubic,
        InfillPattern::SupportCubic,
        InfillPattern::Lightning,
        InfillPattern::LockedZag,
    ];

    for p in ALL_PATTERNS {
        let (out, _) = extrude(*p, 0.4, |prm| prm.pattern = *p);
        if needs_external_state.contains(p) {
            continue;
        }
        assert_eq!(out.len(), 1, "{p:?} produced no infill at all");
        let eec = only_collection(&out);
        assert!(!eec.entities.is_empty(), "{p:?} produced an empty collection");
        assert!(
            extruded_length(eec) > scale_(side),
            "{p:?} barely filled anything"
        );
        for e in &eec.entities {
            let ExtrusionEntity::Path(path) = e else { continue };
            assert!(path.polyline.points.len() >= 2, "{p:?} emitted a degenerate path");
            for pt in &path.polyline.points {
                assert!(
                    pt.x >= -slack && pt.x <= max + slack && pt.y >= -slack && pt.y <= max + slack,
                    "{p:?}: {pt:?} is outside the {side} mm square"
                );
            }
        }
    }
}

#[test]
fn no_pattern_emits_a_zero_length_segment() {
    // Repeated points survive every clipper round trip and turn into zero-length
    // G1 moves, which some firmware treats as a retract. Upstream drops them in
    // `Polyline::is_valid` / the simplification pass; this is the check that the
    // port's connector logic does not reintroduce them.
    for p in ALL_PATTERNS {
        let (out, _) = extrude(*p, 0.4, |prm| prm.pattern = *p);
        let Some(ExtrusionEntity::Collection(eec)) = out.first() else {
            continue;
        };
        for e in &eec.entities {
            let ExtrusionEntity::Path(path) = e else { continue };
            for w in path.polyline.points.windows(2) {
                assert_ne!(w[0], w[1], "{p:?} emitted a zero-length segment at {:?}", w[0]);
            }
        }
    }
}

#[test]
fn a_surface_type_does_not_change_the_direction() {
    // `_infill_direction` reads `bridge_angle` and `thickness_layers`, never
    // `surface_type`. Reading the type here — an easy "improvement", since top
    // and bottom solid infill *are* angled differently in the finished G-code —
    // would put the decision in the wrong layer of the design; the angle for
    // those comes from `SurfaceFillParams`, upstream in `Fill.cpp`.
    let mut base = internal_surface();
    base.bridge_angle = -1.0;
    let reference = directed(0.3, 2, false, None, &base);
    for ty in [
        SurfaceType::Top,
        SurfaceType::Bottom,
        SurfaceType::BottomBridge,
        SurfaceType::InternalSolid,
        SurfaceType::InternalBridge,
    ] {
        let mut s = base.clone();
        s.surface_type = ty;
        assert_eq!(directed(0.3, 2, false, None, &s), reference, "{ty:?}");
    }
}

// ---------------------------------------------------------------------------
// `Fill::fill_surface` / `fill_surface_arachne`, measured directly
// ---------------------------------------------------------------------------

/// A filler that records what the base class hands to `_fill_surface_single`.
///
/// Fifteen of the thirty patterns are `FillRectilinear` descendants and
/// override `fill_surface` outright, so driving one of them measures *their*
/// clipping, not the base class's. Everything else — gyroid, honeycomb, the
/// plane paths, concentric, lightning, adaptive — inherits the body in
/// `FillBase.cpp:118`, and this type is the way to see its arguments exactly
/// rather than inferring them from a pattern's output.
#[derive(Default)]
struct Recorder<'a> {
    base: FillBase<'a>,
    seen: Vec<ExPolygon>,
    seen_thick: Vec<ExPolygon>,
    directions: Vec<(f32, Point)>,
}

impl<'a> Fill<'a> for Recorder<'a> {
    fn base(&self) -> &FillBase<'a> {
        &self.base
    }
    fn base_mut(&mut self) -> &mut FillBase<'a> {
        &mut self.base
    }
    fn is_self_crossing(&self) -> bool {
        false
    }
    fn fill_surface_single(
        &mut self,
        _params: &FillParams<'a>,
        _thickness_layers: u16,
        direction: (f32, Point),
        expolygon: ExPolygon,
        polylines_out: &mut crate::polyline::Polylines,
    ) {
        self.directions.push(direction);
        self.seen.push(expolygon);
        polylines_out.push(crate::polyline::Polyline::from_points(vec![
            Point::new_scale(1.0, 1.0),
            Point::new_scale(2.0, 1.0),
        ]));
    }
    fn fill_surface_single_thick(
        &mut self,
        _params: &FillParams<'a>,
        _thickness_layers: u16,
        direction: (f32, Point),
        expolygon: ExPolygon,
        _out: &mut crate::polyline::ThickPolylines,
    ) {
        self.directions.push(direction);
        self.seen_thick.push(expolygon);
    }
}

/// The corners of `p`'s extents, in millimetres.
fn extents_mm(p: &Polygon) -> (f64, f64, f64, f64) {
    use crate::libslic3r::unscale;
    let b = crate::polygon::get_extents(p);
    (
        unscale(b.min.x),
        unscale(b.min.y),
        unscale(b.max.x),
        unscale(b.max.y),
    )
}

fn assert_extents(p: &Polygon, want: (f64, f64, f64, f64), what: &str) {
    let got = extents_mm(p);
    let close = |a: f64, b: f64| (a - b).abs() < 1e-3;
    assert!(
        close(got.0, want.0) && close(got.1, want.1) && close(got.2, want.2) && close(got.3, want.3),
        "{what}: got {got:?}, want {want:?}"
    );
}

#[test]
fn fill_surface_insets_the_region_by_overlap_minus_half_a_spacing() {
    // `FillBase.cpp:120`:
    //   `float delta = scale_(this->overlap - 0.5 * this->spacing);`
    //   `ExPolygons expp = offset_ex(surface->expolygon, delta);`
    //
    // At the default zero overlap `delta` is *negative*: the fill region is the
    // surface pulled in by half an extrusion spacing, so the outermost infill
    // line sits half a spacing inside the boundary and its extrusion just
    // reaches it. The two cases below pin the sign and the `overlap` term
    // separately — the first fails if the subtraction becomes an addition, the
    // second if `overlap` is dropped — and the numbers are arithmetic on an
    // axis-aligned square, not a re-statement of the code.
    //
    // A hole is included because an inward offset of an `ExPolygon` moves the
    // contour in and the hole *out*: both boundaries retreat from the fill.
    use super::test_util::annulus_mm;
    let spacing = 0.4;

    // overlap 0, spacing 0.4 -> delta = -0.2 mm.
    let mut f = Recorder::default();
    f.base.spacing = spacing;
    f.base.overlap = 0.0;
    f.base.angle = 0.0;
    let surface = surface_of(annulus_mm(40.0, 20.0));
    let out = f.fill_surface(&surface, &FillParams::default());
    assert_eq!(f.seen.len(), 1, "one island in, one island out");
    assert_eq!(out.len(), 1, "the polylines the pattern emitted are returned");
    assert_extents(&f.seen[0].contour, (0.2, 0.2, 39.8, 39.8), "contour, overlap 0");
    assert_eq!(f.seen[0].holes.len(), 1);
    assert_extents(&f.seen[0].holes[0], (9.8, 9.8, 30.2, 30.2), "hole, overlap 0");

    // overlap 0.3, spacing 0.4 -> delta = +0.1 mm, i.e. the fill is allowed to
    // run *past* the boundary and overlap the perimeter.
    let mut f = Recorder::default();
    f.base.spacing = spacing;
    f.base.overlap = 0.3;
    f.base.angle = 0.0;
    f.fill_surface(&surface, &FillParams::default());
    assert_eq!(f.seen.len(), 1);
    assert_extents(
        &f.seen[0].contour,
        (-0.1, -0.1, 40.1, 40.1),
        "contour, overlap 0.3",
    );
    assert_extents(&f.seen[0].holes[0], (10.1, 10.1, 29.9, 29.9), "hole, overlap 0.3");

    // An overlap of exactly half the spacing is the identity.
    let mut f = Recorder::default();
    f.base.spacing = spacing;
    f.base.overlap = 0.5 * spacing;
    f.base.angle = 0.0;
    f.fill_surface(&surface, &FillParams::default());
    assert_extents(
        &f.seen[0].contour,
        (0.0, 0.0, 40.0, 40.0),
        "contour, overlap = spacing/2",
    );
}

#[test]
fn fill_surface_hands_the_same_direction_to_every_island() {
    // `direction` is computed once, outside the island loop, and passed
    // unchanged. Recomputing it per island would be harmless today and wrong
    // the moment `_infill_direction` starts reading the island's own extents —
    // which it does, through `get_extents(surface.contour)`, whenever the
    // object bounding box is unset.
    let mut f = Recorder::default();
    f.base.spacing = 0.4;
    f.base.angle = 0.25;
    f.base.layer_id = 1;
    let surface = internal_surface();
    let want = f.infill_direction(&surface);
    f.fill_surface(&surface, &FillParams::default());
    assert_eq!(f.directions, vec![want]);
}

#[test]
fn fill_surface_arachne_applies_the_same_offset_as_fill_surface() {
    // The `ThickPolylines` overload is a copy of `fill_surface` with a
    // different sink; the two must agree on the region and the direction, or
    // concentric infill under Arachne is inset differently from every other
    // pattern.
    use super::test_util::annulus_mm;
    let surface = surface_of(annulus_mm(40.0, 20.0));

    let mut a = Recorder::default();
    a.base.spacing = 0.4;
    a.base.angle = 0.25;
    a.fill_surface(&surface, &FillParams::default());

    let mut b = Recorder::default();
    b.base.spacing = 0.4;
    b.base.angle = 0.25;
    b.fill_surface_arachne(&surface, &FillParams::default());

    assert_eq!(b.seen_thick.len(), 1);
    assert_eq!(a.seen, b.seen_thick);
    assert_eq!(a.directions, b.directions);
}

#[test]
fn fill_surface_visits_every_island_the_offset_produces() {
    // The offset can split one surface into several: a dumbbell whose waist is
    // narrower than the spacing separates into two islands, and each must be
    // filled. Upstream loops `for (ExPolygon &expoly : expp)`; taking only the
    // first — the sort of thing that happens when a loop is rewritten as a
    // `.first()` — silently drops infill from half of every pinched region.
    let bar = ExPolygon {
        contour: Polygon::from_points(vec![
            Point::new_scale(0.0, 0.0),
            Point::new_scale(10.0, 0.0),
            Point::new_scale(10.0, 4.5),
            Point::new_scale(20.0, 4.5),
            Point::new_scale(20.0, 0.0),
            Point::new_scale(30.0, 0.0),
            Point::new_scale(30.0, 10.0),
            Point::new_scale(20.0, 10.0),
            Point::new_scale(20.0, 5.5),
            Point::new_scale(10.0, 5.5),
            Point::new_scale(10.0, 10.0),
            Point::new_scale(0.0, 10.0),
        ]),
        holes: vec![],
    };
    let surface = surface_of(bar);

    // A 1 mm waist and a 0.4 mm spacing: the 0.2 mm inset leaves it joined.
    let mut joined = Recorder::default();
    joined.base.spacing = 0.4;
    joined.fill_surface(&surface, &FillParams::default());
    assert_eq!(
        joined.seen.len(),
        1,
        "the waist should still connect the two ends"
    );

    // A 2.4 mm spacing insets by 1.2 mm and pinches the 1 mm waist off.
    let mut split = Recorder::default();
    split.base.spacing = 2.4;
    split.fill_surface(&surface, &FillParams::default());
    assert_eq!(split.seen.len(), 2, "the waist should have been pinched off");
}

#[test]
fn a_plane_path_aligns_to_the_object_only_below_full_density() {
    // `FillPlanePath::_fill_surface_single` branches on
    // `align = params.density < 0.995`:
    //
    // * sparse infill generates the curve over the *object's* bounding box, so
    //   that the pattern lines up from layer to layer, and clips the result to
    //   the island (`InfillPolylineOutput::new_clipper`);
    // * solid infill generates it over the island's own snug box, where no
    //   clipping is needed (`InfillPolylineOutput::new`).
    //
    // Only the clipping half ran under test: every sweep here and in
    // `tests.rs` fills below 99.5%. The property that separates the two is the
    // reason the branch exists — a sparse plane path must move when the object
    // box moves and a solid one must not — and it is checked on the same
    // island, with only the object box changed, so nothing else can explain a
    // difference.
    // The two object boxes differ by an awkward 0.137 mm in both axes: the
    // pattern lattice starts at the box origin, so an offset that is a whole
    // multiple of the line distance would leave the curve exactly where it was.
    // (The first attempt at this test moved the box 100 mm in -x only. The
    // filler rotates the box by -pi/2 first, which turns a -x extension into a
    // +y one and leaves `min` — and therefore the pattern — untouched.)
    let fill_at = |pattern: InfillPattern, density: f32, object_x0: f64| -> Vec<Point> {
        let flow = test_flow();
        let mut f = new_from_type(pattern).unwrap();
        f.base_mut().spacing = f64::from(flow.spacing());
        f.base_mut().angle = 0.0;
        f.base_mut().layer_id = 0;
        f.base_mut()
            .set_bounding_box(&crate::bounding_box::BoundingBox::from_min_max(
                Point::new_scale(object_x0, object_x0),
                Point::new_scale(side_mm(), side_mm()),
            ));
        let params = FillParams {
            density,
            flow,
            extrusion_role: ExtrusionRole::SolidInfill,
            dont_adjust: false,
            ..FillParams::default()
        };
        let surface = surface_of(ExPolygon {
            contour: square_mm(side_mm()),
            holes: vec![],
        });
        f.fill_surface(&surface, &params)
            .into_iter()
            .flat_map(|pl| pl.points)
            .collect()
    };

    for pattern in [
        InfillPattern::HilbertCurve,
        InfillPattern::ArchimedeanChords,
        InfillPattern::OctagramSpiral,
    ] {
        // Solid: the object box is not consulted, so moving it changes nothing.
        let solid_a = fill_at(pattern, 1.0, 0.0);
        let solid_b = fill_at(pattern, 1.0, -0.137);
        assert!(!solid_a.is_empty(), "{pattern:?} produced no solid infill");
        assert_eq!(
            solid_a, solid_b,
            "{pattern:?}: solid infill must not depend on the object bounding box"
        );

        // Sparse: the curve is laid out over the object box, so moving the box
        // moves the pattern under the island.
        let sparse_a = fill_at(pattern, 0.9, 0.0);
        let sparse_b = fill_at(pattern, 0.9, -0.137);
        assert!(!sparse_a.is_empty(), "{pattern:?} produced no sparse infill");
        assert_ne!(
            sparse_a, sparse_b,
            "{pattern:?}: sparse infill must follow the object bounding box"
        );

        // And the threshold really is 0.995, not "density == 1": 0.996 is solid.
        assert_eq!(
            fill_at(pattern, 0.996, 0.0),
            fill_at(pattern, 0.996, -0.137),
            "{pattern:?}: 0.996 is above the 0.995 alignment threshold"
        );
        assert_ne!(
            fill_at(pattern, 0.994, 0.0),
            fill_at(pattern, 0.994, -0.137),
            "{pattern:?}: 0.994 is below the 0.995 alignment threshold"
        );
    }
}
