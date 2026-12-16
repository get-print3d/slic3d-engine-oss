//! Tests for [`super`], the lightning infill generator.
//!
//! Nothing in `third_party/OrcaSlicer/tests` covers `Fill/Lightning/*` — the
//! `fff_print` suite has no lightning case and `libslic3r` has none either — so
//! these are written against the algorithm's own contract: a hand-built
//! generator must produce trees that stay inside the infill area and lines that
//! are non-empty and in bounds.

use super::generator::{Generator, GeneratorParams};
use super::layer::Layer;
use super::tree_node::{inside, locator_cell_size, Forest};
use crate::libslic3r::{scale_, unscale, CoordT, SlicingError};
use crate::point::Point;
use crate::polygon::{get_extents_polygons, Polygon, Polygons};

fn never_cancel() -> Result<(), SlicingError> {
    Ok(())
}

/// A `size` mm square, centred on the origin, as a one-polygon `Polygons`.
fn square(size: f64) -> Polygons {
    let h = scale_(size / 2.0) as CoordT;
    vec![Polygon::from_points(vec![
        Point::new(-h, -h),
        Point::new(h, -h),
        Point::new(h, h),
        Point::new(-h, h),
    ])]
}

/// The Ender-3-ish parameters: 0.4 mm nozzle, 0.45 mm infill line, 15 % density,
/// 0.2 mm layers.
fn params() -> GeneratorParams {
    GeneratorParams::from_config(0.4, 0.45, 0.42, 15.0, 0.2)
}

#[test]
fn generator_params_follow_the_config_chain() {
    let p = params();
    // `scaled<float>(0.45)`.
    assert!((p.infill_extrusion_width - scale_(0.45) as f32).abs() < 1.0);
    // `coord_t(width) * 100 / density`.
    let expected = ((scale_(0.45) as CoordT * 100) as f64 / 15.0) as CoordT;
    assert_eq!(p.supporting_radius, expected);
    // The three angles are all 45 degrees, so all three distances are the scaled
    // layer height.
    let layer_thickness = scale_(0.2);
    for d in [
        p.wall_supporting_radius,
        p.prune_length,
        p.straightening_max_distance,
    ] {
        assert!(
            (d as f64 - layer_thickness).abs() < 2.0,
            "{d} is not the scaled layer height {layer_thickness}"
        );
    }
    assert!(p.supporting_radius > 0);
}

/// When the infill line width resolves to zero, the generator falls back on the
/// object's line width, and then on the nozzle-derived default.
#[test]
fn a_zero_infill_line_width_falls_back_on_the_line_width() {
    let from_line_width = GeneratorParams::from_config(0.4, 0.0, 0.42, 15.0, 0.2);
    assert!((from_line_width.infill_extrusion_width - scale_(0.42) as f32).abs() < 1.0);

    let from_nozzle = GeneratorParams::from_config(0.4, 0.0, 0.0, 15.0, 0.2);
    assert!(from_nozzle.infill_extrusion_width > 0.0);
    // `Flow::auto_extrusion_width(frInfill, 0.4)`.
    let expected = scale_(f64::from(crate::flow::Flow::auto_extrusion_width(
        crate::flow::FlowRole::Infill,
        0.4,
    ))) as f32;
    assert!((from_nozzle.infill_extrusion_width - expected).abs() < 1.0);
}

/// A stack of identical square layers with an overhang on the top one: the
/// generator must grow at least one tree, every node must sit inside the infill
/// area, and the layer's lines must be non-empty and in bounds.
#[test]
fn a_hand_built_generator_grows_trees_inside_the_infill_area() {
    let outlines = square(20.0);
    let layers: Vec<Polygons> = (0..10).map(|_| outlines.clone()).collect();
    let generator = Generator::new(params(), layers, &never_cancel).expect("the generator does not cancel");
    assert_eq!(generator.layer_count(), 10);

    // The top layer has nothing above it, so its whole infill area is overhang
    // and it must grow trees.
    let (top, forest) = generator
        .trees_for_layer(9)
        .expect("the top layer has a tree layer");
    assert!(!top.tree_roots.is_empty(), "the top layer grew no trees at all");

    let bbox = get_extents_polygons(&outlines);
    let mut nodes = Vec::new();
    for &root in &top.tree_roots {
        nodes.clear();
        forest.visit_nodes(root, &mut nodes);
        for &n in &nodes {
            let p = forest.location(n);
            assert!(
                bbox.contains(p),
                "node at ({}, {}) mm is outside the infill area",
                unscale(p.x),
                unscale(p.y)
            );
        }
    }

    // The lines the filler would emit.
    let overlap = scale_(0.5 * 0.45) as CoordT;
    let lines = top.convert_to_lines(forest, &outlines, overlap);
    assert!(!lines.is_empty(), "the top layer converted to no lines");
    for pl in &lines {
        assert!(pl.points.len() >= 2, "a degenerate polyline was emitted");
        for &p in &pl.points {
            assert!(
                bbox.contains(p),
                "polyline point ({}, {}) mm is outside the infill area",
                unscale(p.x),
                unscale(p.y)
            );
        }
    }
}

/// `generateInitialInternalOverhangs` subtracts the layer above: with identical
/// layers only the top one has an overhang left over.
#[test]
fn only_the_top_layer_of_a_prism_has_an_internal_overhang() {
    let outlines = square(20.0);
    let layers: Vec<Polygons> = (0..6).map(|_| outlines.clone()).collect();
    let generator = Generator::new(params(), layers, &never_cancel).expect("the generator does not cancel");
    let overhangs = generator.overhangs();
    assert_eq!(overhangs.len(), 6);
    assert!(
        !overhangs[5].is_empty(),
        "the top layer of a prism must be an internal overhang"
    );
    for (i, o) in overhangs.iter().enumerate().take(5) {
        assert!(
            o.is_empty(),
            "layer {i} of a prism has an internal overhang: {} polygons",
            o.len()
        );
    }
}

/// A widening stack: every layer that grows over the one below it leaves an
/// overhang ring, so every layer but the bottom grows trees.
#[test]
fn a_widening_stack_grows_trees_on_every_layer_that_widened() {
    let layers: Vec<Polygons> = (0..6).map(|i| square(10.0 + 4.0 * i as f64)).collect();
    let generator = Generator::new(params(), layers, &never_cancel).expect("the generator does not cancel");
    let mut layers_with_trees = 0;
    for lidx in 0..generator.layer_count() {
        let (layer, _) = generator.trees_for_layer(lidx).expect("a tree layer");
        if !layer.tree_roots.is_empty() {
            layers_with_trees += 1;
        }
    }
    assert!(
        layers_with_trees >= 5,
        "only {layers_with_trees} of 6 layers grew trees on a widening stack"
    );
}

/// An empty object must not panic and must produce nothing.
#[test]
fn an_empty_object_produces_no_layers() {
    let generator =
        Generator::new(params(), Vec::new(), &never_cancel).expect("the generator does not cancel");
    assert_eq!(generator.layer_count(), 0);
    assert!(generator.trees_for_layer(0).is_none());
}

/// The arena stand-in for `NodeSPtr`: `reroot` inverts the parent-child chain
/// all the way up, exactly as upstream's `Node::reroot` does.
#[test]
fn reroot_inverts_the_parent_chain() {
    let mut forest = Forest::new();
    let a = forest.create(Point::new(0, 0), None);
    let b = forest.add_child_at(a, Point::new(1000, 0));
    let c = forest.add_child_at(b, Point::new(2000, 0));
    assert!(forest.node(a).is_root);
    assert_eq!(forest.node(c).parent, Some(b));

    forest.reroot(c, None);
    assert!(forest.node(c).is_root);
    assert!(!forest.node(a).is_root);
    assert_eq!(forest.node(b).parent, Some(c));
    assert_eq!(forest.node(a).parent, Some(b));
    assert!(forest.node(c).children.contains(&b));
    assert!(forest.node(b).children.contains(&a));
    assert!(forest.node(a).children.is_empty());
}

/// `Node::prune` walks in from the leaves and stops once it has removed
/// `pruning_distance` of branch.
#[test]
fn prune_shortens_the_tree_from_the_leaves() {
    let mut forest = Forest::new();
    let a = forest.create(Point::new(0, 0), None);
    let b = forest.add_child_at(a, Point::new(1000, 0));
    let _c = forest.add_child_at(b, Point::new(2000, 0));

    // Prune 500 units: the leaf moves back, nothing is dropped.
    let pruned = forest.prune(a, 500);
    assert_eq!(pruned, 500);
    assert_eq!(forest.node(b).children.len(), 1);
    assert_eq!(forest.location(forest.node(b).children[0]).x, 1500);

    // Prune far more than the tree is long: everything below the root goes.
    let mut forest2 = Forest::new();
    let a = forest2.create(Point::new(0, 0), None);
    let b = forest2.add_child_at(a, Point::new(1000, 0));
    forest2.add_child_at(b, Point::new(2000, 0));
    forest2.prune(a, 10_000);
    assert!(forest2.node(a).children.is_empty());
}

/// `bool inside(const Polygons&, const Point&)`: the ClipperLib winding test,
/// with a point exactly on the contour counting as inside.
#[test]
fn inside_counts_a_point_on_the_contour() {
    let sq = square(10.0);
    let h = scale_(5.0) as CoordT;
    assert!(inside(&sq, Point::new(0, 0)));
    assert!(!inside(&sq, Point::new(2 * h, 0)));
    assert!(inside(&sq, Point::new(h, 0)));
}

/// `locator_cell_size()` is 4 mm, scaled.
#[test]
fn the_locator_cell_size_is_four_millimetres() {
    assert_eq!(locator_cell_size(), crate::libslic3r::scaled(4.0));
}

/// An empty `Layer` converts to no lines at all rather than panicking.
#[test]
fn an_empty_layer_converts_to_no_lines() {
    let forest = Forest::new();
    let layer = Layer::default();
    assert!(layer.convert_to_lines(&forest, &square(10.0), 100).is_empty());
}
