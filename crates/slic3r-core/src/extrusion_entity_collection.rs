//! Port of libslic3r/ExtrusionEntityCollection.{hpp,cpp} (OrcaSlicer v2.3.2):
//! a container of [`ExtrusionEntity`]s that is itself an extrusion entity.
//!
//! Upstream owns raw pointers and clones them explicitly; here the entities are
//! owned by value, so `clone()` / `clone_move()` / `~ExtrusionEntityCollection()`
//! and the deep-copy assignment operator all fall out of `Clone` and `Drop` and
//! are not ported as separate methods.

use crate::extrusion_entity::{
    is_infill, is_perimeter, is_solid_infill, ExtrusionEntities, ExtrusionEntity, ExtrusionPath,
    ExtrusionPaths, ExtrusionRole,
};
use crate::point::{Point, Points};
use crate::polygon::Polygons;
use crate::polyline::Polylines;

/// `filter_by_extrusion_role_in_place()`: remove the items that do not match
/// `role`. A `Mixed` role keeps everything.
pub fn filter_by_extrusion_role_in_place(extrusion_entities: &mut ExtrusionEntities, role: ExtrusionRole) {
    if role != ExtrusionRole::Mixed {
        extrusion_entities.retain(|ee| ee.role() == role);
    }
}

/// `filter_by_extrusion_role()`.
pub fn filter_by_extrusion_role(
    extrusion_entities: &ExtrusionEntities,
    role: ExtrusionRole,
) -> ExtrusionEntities {
    let mut out = extrusion_entities.clone();
    filter_by_extrusion_role_in_place(&mut out, role);
    out
}

/// `Slic3r::ExtrusionEntityCollection`.
#[derive(Debug, Clone, PartialEq)]
pub struct ExtrusionEntityCollection {
    /// The entities this collection owns.
    pub entities: ExtrusionEntities,
    /// When set, the collection's order is significant and must not be re-sorted.
    pub no_sort: bool,
    is_reverse: bool,
}

impl Default for ExtrusionEntityCollection {
    fn default() -> Self {
        Self {
            entities: Vec::new(),
            no_sort: false,
            is_reverse: true,
        }
    }
}

impl ExtrusionEntityCollection {
    pub fn new() -> Self {
        Self::default()
    }

    /// `explicit ExtrusionEntityCollection(const ExtrusionPaths&)`.
    pub fn from_paths(paths: &ExtrusionPaths) -> Self {
        let mut out = Self::new();
        out.append_paths(paths);
        out
    }

    /// `explicit operator ExtrusionPaths()`: the paths held directly by this
    /// collection (a `dynamic_cast` upstream, so nested collections are skipped).
    pub fn to_paths(&self) -> ExtrusionPaths {
        self.entities
            .iter()
            .filter_map(|e| match e {
                ExtrusionEntity::Path(p) => Some(p.clone()),
                _ => None,
            })
            .collect()
    }

    #[inline]
    pub fn is_collection(&self) -> bool {
        true
    }

    /// `ExtrusionEntityCollection::role()`: `None` when empty, the common role when
    /// all entities agree, `Mixed` otherwise.
    pub fn role(&self) -> ExtrusionRole {
        let mut out = ExtrusionRole::None;
        for ee in &self.entities {
            let er = ee.role();
            out = if out == ExtrusionRole::None || out == er {
                er
            } else {
                ExtrusionRole::Mixed
            };
        }
        out
    }

    pub fn has_perimeters(&self) -> bool {
        self.entities.iter().any(|ee| is_perimeter(ee.role()))
    }
    pub fn has_infill(&self) -> bool {
        self.entities.iter().any(|ee| is_infill(ee.role()))
    }
    pub fn has_solid_infill(&self) -> bool {
        self.entities.iter().any(|ee| is_solid_infill(ee.role()))
    }

    #[inline]
    pub fn can_sort(&self) -> bool {
        !self.no_sort
    }

    /// `ExtrusionEntityCollection::can_reverse()`.
    #[inline]
    pub fn can_reverse(&self) -> bool {
        if self.no_sort {
            false
        } else {
            self.is_reverse
        }
    }

    #[inline]
    pub fn set_reverse(&mut self) {
        self.is_reverse = false;
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.entities.is_empty()
    }

    /// `ExtrusionEntityCollection::clear()`.
    pub fn clear(&mut self) {
        self.entities.clear();
    }

    /// `ExtrusionEntityCollection::swap()`: swaps the entities and `no_sort` only,
    /// exactly as upstream (`is_reverse` is deliberately not swapped there).
    pub fn swap(&mut self, other: &mut ExtrusionEntityCollection) {
        std::mem::swap(&mut self.entities, &mut other.entities);
        std::mem::swap(&mut self.no_sort, &mut other.no_sort);
    }

    /// `append(const ExtrusionEntity&)`.
    pub fn append_entity(&mut self, entity: ExtrusionEntity) {
        self.entities.push(entity);
    }

    /// `append(const ExtrusionEntitiesPtr&)`.
    pub fn append_entities(&mut self, entities: &ExtrusionEntities) {
        self.entities.reserve(entities.len());
        self.entities.extend_from_slice(entities);
    }

    /// `append(ExtrusionEntitiesPtr&&)`.
    pub fn append_entities_move(&mut self, mut src: ExtrusionEntities) {
        if self.entities.is_empty() {
            self.entities = src;
        } else {
            self.entities.append(&mut src);
        }
    }

    /// `append(const ExtrusionPaths&)`.
    pub fn append_paths(&mut self, paths: &ExtrusionPaths) {
        self.entities.reserve(paths.len());
        for path in paths {
            self.entities.push(ExtrusionEntity::Path(path.clone()));
        }
    }

    /// `append(ExtrusionPaths&&)`.
    pub fn append_paths_move(&mut self, paths: ExtrusionPaths) {
        self.entities.reserve(paths.len());
        for path in paths {
            self.entities.push(ExtrusionEntity::Path(path));
        }
    }

    /// `replace(i, entity)`.
    pub fn replace(&mut self, i: usize, entity: ExtrusionEntity) {
        self.entities[i] = entity;
    }

    /// `remove(i)`.
    pub fn remove(&mut self, i: usize) {
        self.entities.remove(i);
    }

    /// `ExtrusionEntityCollection::reverse()`: reverse each entity that is not a
    /// loop (reversing a loop would change nothing in element ordering but would
    /// break the winding order a caller may rely on), then the entity order.
    pub fn reverse(&mut self) {
        for ptr in &mut self.entities {
            if !ptr.is_loop() {
                ptr.reverse();
            }
        }
        self.entities.reverse();
    }

    pub fn first_point(&self) -> Point {
        self.entities[0].first_point()
    }
    pub fn last_point(&self) -> Point {
        self.entities.last().unwrap().last_point()
    }

    pub fn polygons_covered_by_width(&self, out: &mut Polygons, scaled_epsilon: f32) {
        for entity in &self.entities {
            entity.polygons_covered_by_width_into(out, scaled_epsilon);
        }
    }

    pub fn polygons_covered_by_spacing(&self, out: &mut Polygons, scaled_epsilon: f32) {
        for entity in &self.entities {
            entity.polygons_covered_by_spacing_into(out, scaled_epsilon);
        }
    }

    /// `items_count()`: recursively count the paths and loops in this collection.
    pub fn items_count(&self) -> usize {
        let mut count = 0;
        for entity in &self.entities {
            match entity {
                ExtrusionEntity::Collection(c) => count += c.items_count(),
                _ => count += 1,
            }
        }
        count
    }

    #[inline]
    pub fn size(&self) -> usize {
        self.entities.len()
    }

    /// `ExtrusionEntityCollection::flatten(preserve_ordering)`: a copy of this
    /// collection in which no entity is itself a collection.
    ///
    /// A nested collection with `no_sort` is kept intact when `preserve_ordering`
    /// is set - flattening it would lose the ordering constraint.
    pub fn flatten(&self, preserve_ordering: bool) -> ExtrusionEntityCollection {
        fn recursive_do(
            collection: &ExtrusionEntityCollection,
            preserve_ordering: bool,
            out: &mut ExtrusionEntityCollection,
        ) {
            if collection.no_sort && preserve_ordering {
                // Don't flatten whatever happens below this level.
                out.append_entity(ExtrusionEntity::Collection(collection.clone()));
            } else {
                for entity in &collection.entities {
                    match entity {
                        ExtrusionEntity::Collection(c) => recursive_do(c, preserve_ordering, out),
                        other => out.append_entity(other.clone()),
                    }
                }
            }
        }
        let mut out = ExtrusionEntityCollection::new();
        recursive_do(self, preserve_ordering, &mut out);
        out
    }

    /// `ExtrusionEntityCollection::min_mm3_per_mm()`. An empty collection reports
    /// `numeric_limits<double>::max()`, as upstream.
    pub fn min_mm3_per_mm(&self) -> f64 {
        self.entities
            .iter()
            .fold(f64::MAX, |acc, e| acc.min(e.min_mm3_per_mm()))
    }

    pub fn total_volume(&self) -> f64 {
        self.entities.iter().map(|e| e.total_volume()).sum()
    }

    pub fn collect_polylines(&self, dst: &mut Polylines) {
        for entity in &self.entities {
            entity.collect_polylines(dst);
        }
    }

    pub fn collect_points(&self, dst: &mut Points) {
        for entity in &self.entities {
            entity.collect_points(dst);
        }
    }

    /// `ExtrusionEntityCollection::chained_path_from(entities, start_near, role)`:
    /// a filtered copy of `extrusion_entities`, reordered into a chain starting
    /// near `start_near`.
    ///
    /// The reordering itself lives in `ShortestPath.cpp`
    /// (`chain_and_reorder_extrusion_entities`), ported in `crate::shortest_path`.
    pub fn chained_path_from_entities(
        extrusion_entities: &ExtrusionEntities,
        start_near: Point,
        role: ExtrusionRole,
    ) -> ExtrusionEntityCollection {
        let mut out = ExtrusionEntityCollection::new();
        out.entities = filter_by_extrusion_role(extrusion_entities, role);
        crate::shortest_path::chain_and_reorder_extrusion_entities(&mut out.entities, Some(start_near));
        out
    }

    /// `ExtrusionEntityCollection::chained_path_from(start_near, role)`: a
    /// `no_sort` collection is returned unchanged.
    pub fn chained_path_from(&self, start_near: Point, role: ExtrusionRole) -> ExtrusionEntityCollection {
        if self.no_sort {
            self.clone()
        } else {
            Self::chained_path_from_entities(&self.entities, start_near, role)
        }
    }

    /// `ExtrusionEntityCollection::as_polyline()` throws upstream
    /// ("Calling as_polyline() on a ExtrusionEntityCollection").
    pub fn as_polyline(&self) -> Option<crate::polyline::Polyline> {
        None
    }

    /// `ExtrusionEntityCollection::length()` throws upstream
    /// ("Calling length() on a ExtrusionEntityCollection").
    pub fn length(&self) -> Option<f64> {
        None
    }
}

impl From<ExtrusionEntityCollection> for ExtrusionEntity {
    fn from(c: ExtrusionEntityCollection) -> Self {
        ExtrusionEntity::Collection(c)
    }
}

impl From<&ExtrusionPaths> for ExtrusionEntityCollection {
    fn from(paths: &ExtrusionPaths) -> Self {
        ExtrusionEntityCollection::from_paths(paths)
    }
}

impl From<&ExtrusionEntityCollection> for ExtrusionPaths {
    fn from(c: &ExtrusionEntityCollection) -> Self {
        c.to_paths()
    }
}

/// Convenience: build a path-only collection out of one path.
impl From<ExtrusionPath> for ExtrusionEntityCollection {
    fn from(path: ExtrusionPath) -> Self {
        let mut out = ExtrusionEntityCollection::new();
        out.append_entity(ExtrusionEntity::Path(path));
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::extrusion_entity::{ExtrusionLoop, ExtrusionLoopRole};
    use crate::libslic3r::scaled;
    use crate::polyline::Polyline;

    fn pt(x: f64, y: f64) -> Point {
        Point::new(scaled(x), scaled(y))
    }

    fn path(role: ExtrusionRole, mm3: f64, pts: Vec<Point>) -> ExtrusionPath {
        let mut p = ExtrusionPath::new(role, mm3, 0.45, 0.2);
        p.polyline = Polyline::from_points(pts);
        p
    }

    fn sample() -> ExtrusionEntityCollection {
        let mut c = ExtrusionEntityCollection::new();
        c.append_entity(ExtrusionEntity::Path(path(
            ExtrusionRole::Perimeter,
            0.05,
            vec![pt(0., 0.), pt(10., 0.)],
        )));
        c.append_entity(ExtrusionEntity::Path(path(
            ExtrusionRole::InternalInfill,
            0.03,
            vec![pt(10., 0.), pt(10., 10.)],
        )));
        c
    }

    #[test]
    fn role_is_mixed_when_the_entities_disagree() {
        assert_eq!(ExtrusionEntityCollection::new().role(), ExtrusionRole::None);
        assert_eq!(sample().role(), ExtrusionRole::Mixed);

        let mut c = ExtrusionEntityCollection::new();
        c.append_entity(ExtrusionEntity::Path(path(
            ExtrusionRole::Perimeter,
            0.05,
            vec![pt(0., 0.), pt(1., 0.)],
        )));
        assert_eq!(c.role(), ExtrusionRole::Perimeter);
        assert!(c.has_perimeters());
        assert!(!c.has_infill());
    }

    #[test]
    fn min_mm3_per_mm_is_the_minimum_over_the_entities() {
        assert_eq!(sample().min_mm3_per_mm(), 0.03);
        // An empty collection reports the C++ `numeric_limits<double>::max()`.
        assert_eq!(ExtrusionEntityCollection::new().min_mm3_per_mm(), f64::MAX);
    }

    #[test]
    fn reverse_reverses_the_order_but_not_loops() {
        let mut c = sample();
        let l = ExtrusionLoop::from_path(
            path(
                ExtrusionRole::Perimeter,
                0.05,
                vec![pt(0., 0.), pt(1., 0.), pt(1., 1.), pt(0., 0.)],
            ),
            ExtrusionLoopRole::Default,
        );
        let loop_first = l.first_point();
        c.append_entity(ExtrusionEntity::Loop(l));
        c.reverse();
        // The loop stays first in the reversed order and keeps its orientation.
        assert!(c.entities[0].is_loop());
        assert_eq!(c.entities[0].first_point(), loop_first);
        // The paths were reversed individually.
        assert_eq!(c.entities[1].first_point(), pt(10., 10.));
    }

    #[test]
    fn items_count_recurses_but_size_does_not() {
        let mut outer = ExtrusionEntityCollection::new();
        outer.append_entity(ExtrusionEntity::Collection(sample()));
        outer.append_entity(ExtrusionEntity::Path(path(
            ExtrusionRole::Skirt,
            0.05,
            vec![pt(0., 0.), pt(1., 0.)],
        )));
        assert_eq!(outer.size(), 2);
        assert_eq!(outer.items_count(), 3);
    }

    #[test]
    fn flatten_removes_nesting() {
        let mut outer = ExtrusionEntityCollection::new();
        outer.append_entity(ExtrusionEntity::Collection(sample()));
        outer.append_entity(ExtrusionEntity::Path(path(
            ExtrusionRole::Skirt,
            0.05,
            vec![pt(0., 0.), pt(1., 0.)],
        )));
        let flat = outer.flatten(false);
        assert_eq!(flat.size(), 3);
        assert!(flat.entities.iter().all(|e| !e.is_collection()));
    }

    #[test]
    fn flatten_preserves_a_no_sort_subtree() {
        let mut inner = sample();
        inner.no_sort = true;
        let mut outer = ExtrusionEntityCollection::new();
        outer.append_entity(ExtrusionEntity::Collection(inner));
        // Without preserve_ordering the nested collection is flattened away.
        assert_eq!(outer.flatten(false).size(), 2);
        // With it, the whole subtree is kept as one entity.
        let kept = outer.flatten(true);
        assert_eq!(kept.size(), 1);
        assert!(kept.entities[0].is_collection());
    }

    #[test]
    fn no_sort_disables_sorting_and_reversing() {
        let mut c = sample();
        assert!(c.can_sort());
        assert!(c.can_reverse());
        c.no_sort = true;
        assert!(!c.can_sort());
        assert!(!c.can_reverse());
        // set_reverse() disables reversing on its own.
        let mut d = sample();
        d.set_reverse();
        assert!(!d.can_reverse());
    }

    #[test]
    fn filter_by_role() {
        let c = sample();
        let only_perimeters = filter_by_extrusion_role(&c.entities, ExtrusionRole::Perimeter);
        assert_eq!(only_perimeters.len(), 1);
        // A Mixed role keeps everything.
        assert_eq!(
            filter_by_extrusion_role(&c.entities, ExtrusionRole::Mixed).len(),
            2
        );
    }

    #[test]
    fn chained_path_from_filters_by_role() {
        let c = sample();
        let chained = c.chained_path_from(pt(0., 0.), ExtrusionRole::InternalInfill);
        assert_eq!(chained.size(), 1);
        assert_eq!(chained.role(), ExtrusionRole::InternalInfill);
        // A no_sort collection is returned unchanged.
        let mut d = sample();
        d.no_sort = true;
        assert_eq!(d.chained_path_from(pt(0., 0.), ExtrusionRole::Mixed), d);
    }

    #[test]
    fn as_polyline_and_length_are_unavailable_on_a_collection() {
        let c = sample();
        assert!(c.as_polyline().is_none());
        assert!(c.length().is_none());
        assert!(ExtrusionEntity::Collection(c).length().is_none());
    }

    #[test]
    fn to_paths_keeps_only_the_direct_paths() {
        let mut outer = ExtrusionEntityCollection::new();
        outer.append_entity(ExtrusionEntity::Collection(sample()));
        outer.append_entity(ExtrusionEntity::Path(path(
            ExtrusionRole::Skirt,
            0.05,
            vec![pt(0., 0.), pt(1., 0.)],
        )));
        assert_eq!(outer.to_paths().len(), 1);
    }
}
