//! `GCode/RetractWhenCrossingPerimeters.{hpp,cpp}`.
//!
//! One question, asked once per travel move: is this travel completely inside a
//! single *internal* island of the current layer? If it is, and the user asked
//! for `reduce_infill_retraction`, the travel can skip its retraction, because
//! whatever oozes is buried under solid layers and never seen.

use crate::bounding_box::BoundingBox;
use crate::clipper_utils::diff_pl;
use crate::expolygon::{get_extents as expoly_extents, ExPolygons};
use crate::polyline::{get_extents as polyline_extents, Polyline};
use crate::print::Print;

/// `class RetractWhenCrossingPerimeters`.
///
/// Upstream caches by layer pointer and rebuilds the cache the first time it is
/// asked about a different layer. Here the owner (`GCodeGenerator`) calls
/// [`init_layer`](Self::init_layer) when it sets `m_layer`, which is the same
/// thing said in the other direction: the cache is keyed by the layer it was
/// built from either way, and the layer is known before the first travel of it
/// is emitted.
#[derive(Clone, Debug, Default)]
pub struct RetractWhenCrossingPerimeters {
    /// `m_internal_islands`, owned rather than pointed at.
    internal_islands: ExPolygons,
    /// The bounding box of each entry above, in the same order.
    ///
    /// Upstream builds an AABB tree over these (`m_aabbtree_internal_islands`)
    /// and traverses it. The tree is an acceleration structure over a predicate
    /// that is a plain disjunction -- "is the travel inside *any* island" -- so
    /// a linear scan behind the same bounding-box test answers identically, and
    /// the island count on one layer of one region is small. If a model ever
    /// makes this hot, the tree is the port to write, not a different test.
    bboxes: Vec<BoundingBox>,
}

impl RetractWhenCrossingPerimeters {
    /// The cache-refresh half of `travel_inside_internal_regions`, split out so
    /// the query itself can borrow `&self`.
    pub fn init_layer(&mut self, print: &Print, object_idx: usize, layer_idx: usize) {
        self.internal_islands.clear();
        self.bboxes.clear();
        let layer = &print.objects()[object_idx].layers()[layer_idx];
        for layer_region in layer.regions() {
            for surface in &layer_region.get_slices().surfaces {
                if surface.is_internal() {
                    self.internal_islands.push(surface.expolygon.clone());
                }
            }
        }
        self.bboxes.reserve(self.internal_islands.len());
        for island in &self.internal_islands {
            self.bboxes.push(expoly_extents(island));
        }
    }

    /// Forget the cache. `m_layer = nullptr`: a layer with no object part has
    /// no internal islands, and must not answer with the previous layer's.
    pub fn clear(&mut self) {
        self.internal_islands.clear();
        self.bboxes.clear();
    }

    /// `RetractWhenCrossingPerimeters::travel_inside_internal_regions(layer, travel)`,
    /// minus the cache refresh.
    ///
    /// Upstream clips each candidate island to the travel's bounding box before
    /// the difference (`clip_clipper_polygons_with_subject_bbox`). That is a
    /// clipping-cost optimisation and cannot change the answer: the travel lies
    /// inside the box it is the extent of, so the part of the island outside
    /// that box cannot subtract anything from it.
    pub fn travel_inside_internal_regions(&self, travel: &Polyline) -> bool {
        let bbox_travel = polyline_extents(travel);
        self.internal_islands
            .iter()
            .zip(&self.bboxes)
            .any(|(island, bbox)| bbox_travel.overlap(bbox) && diff_pl(travel, island).is_empty())
    }

    /// Exposed for the tests: how many internal islands the cache holds.
    pub fn island_count(&self) -> usize {
        self.internal_islands.len()
    }

    /// Exposed for the tests: seed the cache directly, with no `Print`.
    pub fn set_islands_for_test(&mut self, islands: ExPolygons) {
        self.internal_islands = islands;
        self.bboxes = self
            .internal_islands
            .iter()
            .map(expoly_extents)
            .collect::<Vec<_>>();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::expolygon::ExPolygon;
    use crate::point::Point;
    use crate::polygon::Polygon;

    fn points(of: &[(f64, f64)]) -> Vec<Point> {
        of.iter().map(|&(x, y)| Point::new_scale(x, y)).collect()
    }

    fn square(cx: f64, cy: f64, side: f64) -> ExPolygon {
        let h = side / 2.;
        let mut contour = Polygon::new();
        contour.points = points(&[
            (cx - h, cy - h),
            (cx + h, cy - h),
            (cx + h, cy + h),
            (cx - h, cy + h),
        ]);
        ExPolygon {
            contour,
            holes: Vec::new(),
        }
    }

    fn travel(of: &[(f64, f64)]) -> Polyline {
        Polyline::from_points(points(of))
    }

    /// The whole travel inside one island: the answer upstream skips a
    /// retraction for.
    #[test]
    fn a_travel_wholly_inside_one_island_is_inside() {
        let mut r = RetractWhenCrossingPerimeters::default();
        r.set_islands_for_test(vec![square(0., 0., 20.)]);
        assert!(r.travel_inside_internal_regions(&travel(&[(-5., -5.), (5., 5.)])));
    }

    /// One end outside. This is the falsifying case for the test above: if the
    /// predicate answered "inside" here, every travel would skip its retraction
    /// and the option would look implemented while doing something else.
    #[test]
    fn a_travel_that_leaves_the_island_is_not_inside() {
        let mut r = RetractWhenCrossingPerimeters::default();
        r.set_islands_for_test(vec![square(0., 0., 20.)]);
        assert!(!r.travel_inside_internal_regions(&travel(&[(-5., -5.), (30., 5.)])));
    }

    /// Two islands that the travel crosses between. Upstream asks whether the
    /// travel is inside *one* island, not inside their union, and the gap
    /// between them is where a retraction is wanted most.
    #[test]
    fn a_travel_that_spans_two_islands_is_not_inside_either() {
        let mut r = RetractWhenCrossingPerimeters::default();
        r.set_islands_for_test(vec![square(-15., 0., 10.), square(15., 0., 10.)]);
        assert_eq!(r.island_count(), 2);
        assert!(r.travel_inside_internal_regions(&travel(&[(-17., 0.), (-13., 0.)])));
        assert!(!r.travel_inside_internal_regions(&travel(&[(-15., 0.), (15., 0.)])));
    }

    /// A travel through a hole in the island. The island is the *slice* surface,
    /// holes and all, so a travel crossing one is not inside it.
    #[test]
    fn a_travel_across_a_hole_is_not_inside() {
        let mut island = square(0., 0., 40.);
        let mut hole = square(0., 0., 10.).contour;
        hole.points.reverse();
        island.holes.push(hole);
        let mut r = RetractWhenCrossingPerimeters::default();
        r.set_islands_for_test(vec![island]);
        assert!(r.travel_inside_internal_regions(&travel(&[(-18., 12.), (18., 12.)])));
        assert!(!r.travel_inside_internal_regions(&travel(&[(-18., 0.), (18., 0.)])));
    }

    /// An empty cache -- a layer with no object part, or one whose regions hold
    /// no internal surface -- answers no, and answers it without looking.
    #[test]
    fn an_empty_cache_is_never_inside() {
        let r = RetractWhenCrossingPerimeters::default();
        assert!(!r.travel_inside_internal_regions(&travel(&[(0., 0.), (1., 1.)])));
    }
}
