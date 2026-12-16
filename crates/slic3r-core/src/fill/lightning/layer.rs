//! Port of libslic3r/Fill/Lightning/Layer.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! One layer's worth of the lightning forest: growing new trees against the
//! layer's [`super::distance_field::DistanceField`], reconnecting the trees that
//! were propagated down from the layer above, and turning the result into
//! polylines.
//!
//! # Parallelism
//!
//! `getBestGroundingLocation` runs its grid search under
//! `tbb::parallel_for(blocked_range2d)` upstream, with a mutex and an explicit
//! `current_dist_grid_addr` tie-break whose stated purpose is "to always get the
//! same result in a parallel version as in a non-parallel version". The serial
//! row-major walk here *is* that non-parallel version, so it produces the same
//! answer with none of the machinery.
//!
//! # Deviation
//!
//! `SparseNodeGrid` is an `unordered_multimap`. libstdc++ inserts a new
//! equivalent key immediately after the *first* equivalent element, so
//! `equal_range` yields the first-inserted node, then the remaining ones newest
//! first. A `Vec` per cell is used here, i.e. plain insertion order. The two
//! differ only when two nodes in the same grid cell have exactly equal weighted
//! distances, because the search keeps a candidate only on a strict improvement.

use std::collections::HashMap;

use crate::bounding_box::BoundingBox;
use crate::clipper_utils::intersection_pl;
use crate::edge_grid::Grid;
use crate::libslic3r::CoordT;
use crate::line::line_alg;
use crate::point::Point;
use crate::polygon::Polygons;
use crate::polyline::Polylines;

use super::distance_field::DistanceField;
use super::tree_node::{
    line_segment_polygons_intersection, locator_cell_size, polygon_collides_with_line_segment, Forest,
};

/// `Slic3r::FillLightning::SparseNodeGrid`.
pub type SparseNodeGrid = HashMap<(CoordT, CoordT), Vec<usize>>;

/// `struct GroundingLocation`.
#[derive(Debug, Clone, Copy)]
pub struct GroundingLocation {
    /// Set if the grounding location is on a tree.
    pub tree_node: Option<usize>,
    /// Set if the grounding location is on the boundary.
    pub boundary_location: Option<Point>,
}

impl GroundingLocation {
    /// `GroundingLocation::p()`.
    pub fn p(&self, forest: &Forest) -> Point {
        debug_assert!(self.tree_node.is_some() || self.boundary_location.is_some());
        match self.tree_node {
            Some(n) => forest.location(n),
            None => self.boundary_location.expect("a grounding location is set"),
        }
    }
}

/// `inline static Point to_grid_point(const Point &point, const BoundingBox &bbox)`.
#[inline]
fn to_grid_point(point: Point, bbox: &BoundingBox) -> Point {
    let cell = locator_cell_size();
    let d = point - bbox.min;
    Point::new(d.x / cell, d.y / cell)
}

/// `Slic3r::FillLightning::Layer`.
#[derive(Debug, Clone, Default)]
pub struct Layer {
    /// `tree_roots`, as indices into the shared [`Forest`].
    pub tree_roots: Vec<usize>,
}

impl Layer {
    /// `Layer::getWeightedDistance(boundary_loc, unsupported_location)`.
    #[inline]
    fn get_weighted_distance(boundary_loc: Point, unsupported_location: Point) -> CoordT {
        (boundary_loc - unsupported_location).to_vec2d().norm() as CoordT
    }

    /// `Layer::fillLocator(tree_node_locator, current_outlines_bbox)`.
    pub fn fill_locator(&self, forest: &Forest, current_outlines_bbox: &BoundingBox) -> SparseNodeGrid {
        let mut locator: SparseNodeGrid = SparseNodeGrid::new();
        let mut nodes = Vec::new();
        for &tree in &self.tree_roots {
            nodes.clear();
            forest.visit_nodes(tree, &mut nodes);
            for &node in &nodes {
                let g = to_grid_point(forest.location(node), current_outlines_bbox);
                locator.entry((g.x, g.y)).or_default().push(node);
            }
        }
        locator
    }

    /// `Layer::generateNewTrees(...)`.
    #[allow(clippy::too_many_arguments)]
    pub fn generate_new_trees(
        &mut self,
        forest: &mut Forest,
        current_overhang: &Polygons,
        current_outlines: &Polygons,
        current_outlines_bbox: &BoundingBox,
        outlines_locator: &Grid<'_>,
        supporting_radius: CoordT,
        wall_supporting_radius: CoordT,
    ) {
        let mut distance_field =
            DistanceField::new(supporting_radius, current_outlines_bbox, current_overhang);

        let mut tree_node_locator = self.fill_locator(forest, current_outlines_bbox);

        // Until no more points need to be added to support all: determine the
        // next point from the tree / outline areas via the distance field.
        let mut unsupported_cell_idx = 0usize;
        while let Some((unsupported_location, cell_idx)) =
            distance_field.try_get_next_point(unsupported_cell_idx)
        {
            unsupported_cell_idx = cell_idx;
            let grounding_loc = self.get_best_grounding_location(
                forest,
                unsupported_location,
                current_outlines,
                current_outlines_bbox,
                outlines_locator,
                supporting_radius,
                wall_supporting_radius,
                &tree_node_locator,
                None,
            );

            let (new_child, new_parent) = self.attach(forest, unsupported_location, &grounding_loc);
            let g = to_grid_point(forest.location(new_child), current_outlines_bbox);
            tree_node_locator.entry((g.x, g.y)).or_default().push(new_child);
            if let Some(new_parent) = new_parent {
                let g = to_grid_point(forest.location(new_parent), current_outlines_bbox);
                tree_node_locator.entry((g.x, g.y)).or_default().push(new_parent);
            }
            // Update the distance field.
            distance_field.update(grounding_loc.p(forest), unsupported_location);
        }
    }

    /// `Layer::getBestGroundingLocation(...)`: determine and connect to a
    /// connection point in a tree or on the outline.
    #[allow(clippy::too_many_arguments)]
    pub fn get_best_grounding_location(
        &self,
        forest: &Forest,
        unsupported_location: Point,
        current_outlines: &Polygons,
        current_outlines_bbox: &BoundingBox,
        outline_locator: &Grid<'_>,
        supporting_radius: CoordT,
        wall_supporting_radius: CoordT,
        tree_node_locator: &SparseNodeGrid,
        exclude_tree: Option<usize>,
    ) -> GroundingLocation {
        // Closest point on `current_outlines` to `unsupported_location`.
        let mut node_location = Point::new(0, 0);
        {
            let mut d2 = f64::MAX;
            for contour in current_outlines {
                if contour.points.len() > 2 {
                    let mut prev = *contour.points.last().expect("size > 2");
                    for &p2 in &contour.points {
                        let (d, closest_point) =
                            line_alg::distance_to_squared_with_nearest(prev, p2, unsupported_location);
                        if d < d2 {
                            d2 = d;
                            node_location = closest_point;
                        }
                        prev = p2;
                    }
                }
            }
        }

        let within_dist = (node_location - unsupported_location).to_vec2d().norm() as CoordT;

        let mut sub_tree: Option<usize> = None;
        let mut current_dist = Self::get_weighted_distance(node_location, unsupported_location);
        if current_dist >= wall_supporting_radius {
            // Only reconnect tree roots to other trees if they are not already
            // close to the outlines.
            let search_radius = current_dist.min(within_dist);
            let cell = locator_cell_size();
            let mut region = BoundingBox::from_min_max(
                unsupported_location - Point::new(search_radius, search_radius),
                unsupported_location + Point::new(search_radius + cell, search_radius + cell),
            );
            region.min = to_grid_point(region.min, current_outlines_bbox);
            region.max = to_grid_point(region.max, current_outlines_bbox);

            // Upstream's `blocked_range2d(region.min.y(), region.max.y(),
            // region.min.x(), region.max.x())` is half-open on both axes.
            let mut grid_addr_y = region.min.y;
            while grid_addr_y < region.max.y {
                let mut grid_addr_x = region.min.x;
                while grid_addr_x < region.max.x {
                    if let Some(candidates) = tree_node_locator.get(&(grid_addr_x, grid_addr_y)) {
                        for &candidate_sub_tree in candidates {
                            if Some(candidate_sub_tree) == exclude_tree {
                                continue;
                            }
                            if let Some(excluded) = exclude_tree {
                                if forest.has_offspring(excluded, candidate_sub_tree) {
                                    continue;
                                }
                            }
                            if polygon_collides_with_line_segment(
                                unsupported_location,
                                forest.location(candidate_sub_tree),
                                outline_locator,
                            ) {
                                continue;
                            }
                            let candidate_dist = forest.get_weighted_distance(
                                candidate_sub_tree,
                                unsupported_location,
                                supporting_radius,
                            );
                            if candidate_dist < current_dist {
                                current_dist = candidate_dist;
                                sub_tree = Some(candidate_sub_tree);
                            }
                        }
                    }
                    grid_addr_x += 1;
                }
                grid_addr_y += 1;
            }
        }

        match sub_tree {
            None => GroundingLocation {
                tree_node: None,
                boundary_location: Some(node_location),
            },
            Some(t) => GroundingLocation {
                tree_node: Some(t),
                boundary_location: None,
            },
        }
    }

    /// `Layer::attach(unsupported_location, grounding_loc, new_child, new_root)`.
    ///
    /// Returns `(new_child, new_root)`; `new_root` is `Some` exactly when
    /// upstream returns `true`.
    pub fn attach(
        &mut self,
        forest: &mut Forest,
        unsupported_location: Point,
        grounding_loc: &GroundingLocation,
    ) -> (usize, Option<usize>) {
        if grounding_loc.boundary_location.is_some() {
            let p = grounding_loc.p(forest);
            let new_root = forest.create(p, Some(p));
            let new_child = forest.add_child_at(new_root, unsupported_location);
            self.tree_roots.push(new_root);
            (new_child, Some(new_root))
        } else {
            let node = grounding_loc.tree_node.expect("a tree grounding location");
            let new_child = forest.add_child_at(node, unsupported_location);
            (new_child, None)
        }
    }

    /// `Layer::reconnectRoots(...)`.
    #[allow(clippy::too_many_arguments)]
    pub fn reconnect_roots(
        &mut self,
        forest: &mut Forest,
        to_be_reconnected_tree_roots: &[usize],
        current_outlines: &Polygons,
        current_outlines_bbox: &BoundingBox,
        outline_locator: &Grid<'_>,
        supporting_radius: CoordT,
        wall_supporting_radius: CoordT,
    ) {
        const TREE_CONNECTING_IGNORE_OFFSET: CoordT = 100;

        let mut tree_node_locator = self.fill_locator(forest, current_outlines_bbox);

        let within_max_dist = outline_locator.resolution() * 2;
        for &root_ptr in to_be_reconnected_tree_roots {
            // Upstream dereferences the result of `std::find` unconditionally;
            // every root it looks for is still in `tree_roots`, but be explicit.
            let Some(old_root_it) = self.tree_roots.iter().position(|&r| r == root_ptr) else {
                continue;
            };

            if let Some(ground_loc) = forest.node(root_ptr).last_grounding_location {
                if ground_loc != forest.location(root_ptr) {
                    // Find an intersection of the line segment from the root's
                    // location to `ground_loc`, at `within_max_dist` from it.
                    if let Some(new_root_pt) = line_segment_polygons_intersection(
                        forest.location(root_ptr),
                        ground_loc,
                        outline_locator,
                        within_max_dist,
                    ) {
                        let new_root = forest.create(new_root_pt, Some(new_root_pt));
                        forest.add_child(root_ptr, new_root);
                        forest.reroot(new_root, None);

                        let g = to_grid_point(forest.location(new_root), current_outlines_bbox);
                        tree_node_locator.entry((g.x, g.y)).or_default().push(new_root);

                        // Replace the old root with the new root.
                        self.tree_roots[old_root_it] = new_root;
                        continue;
                    }
                }
            }

            // Ideally, the boundary size in which the valence rule is ignored
            // would be configurable.
            let tree_connecting_ignore_width = wall_supporting_radius - TREE_CONNECTING_IGNORE_OFFSET;
            let ground = self.get_best_grounding_location(
                forest,
                forest.location(root_ptr),
                current_outlines,
                current_outlines_bbox,
                outline_locator,
                supporting_radius,
                tree_connecting_ignore_width,
                &tree_node_locator,
                Some(root_ptr),
            );
            if let Some(boundary_location) = ground.boundary_location {
                if boundary_location == forest.location(root_ptr) {
                    // Already on the boundary.
                    continue;
                }
                let p = ground.p(forest);
                let new_root = forest.create(p, Some(p));
                let attach_ptr = forest.closest_node(root_ptr, forest.location(new_root));
                forest.reroot(attach_ptr, None);

                forest.add_child(new_root, attach_ptr);
                let g = to_grid_point(forest.location(new_root), current_outlines_bbox);
                tree_node_locator.entry((g.x, g.y)).or_default().push(new_root);

                // Replace the old root with the new root.
                self.tree_roots[old_root_it] = new_root;
            } else {
                let ground_node = ground.tree_node.expect("a tree grounding location");
                debug_assert_ne!(ground_node, root_ptr);
                debug_assert!(!forest.has_offspring(root_ptr, ground_node));
                debug_assert!(!forest.has_offspring(ground_node, root_ptr));

                let attach_ptr = forest.closest_node(root_ptr, forest.location(ground_node));
                forest.reroot(attach_ptr, None);
                forest.add_child(ground_node, attach_ptr);

                // Remove the old root.
                self.tree_roots.swap_remove(old_root_it);
            }
        }
    }

    /// `Layer::convertToLines(limit_to_outline, line_overlap)`.
    pub fn convert_to_lines(
        &self,
        forest: &Forest,
        limit_to_outline: &Polygons,
        line_overlap: CoordT,
    ) -> Polylines {
        if self.tree_roots.is_empty() {
            return Polylines::new();
        }
        let mut result_lines = Polylines::new();
        for &tree in &self.tree_roots {
            forest.convert_to_polylines(tree, &mut result_lines, line_overlap);
        }
        intersection_pl(&result_lines, limit_to_outline)
    }
}
