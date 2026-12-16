//! Port of libslic3r/SurfaceCollection.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! Not ported: `SurfaceCollection::export_to_svg` (SVG debug output only).

use crate::expolygon::{ExPolygon, ExPolygons};
use crate::polygon::Polygons;
use crate::surface::{self, surfaces_could_merge, Surface, SurfaceType, Surfaces, SurfacesPtr};

/// `Slic3r::SurfaceCollection`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SurfaceCollection {
    pub surfaces: Surfaces,
}

impl SurfaceCollection {
    #[inline]
    pub fn new() -> Self {
        Self::default()
    }

    /// `SurfaceCollection(const Surfaces&)`.
    #[inline]
    pub fn from_surfaces(surfaces: Surfaces) -> Self {
        SurfaceCollection { surfaces }
    }

    /// `SurfaceCollection::simplify(tolerance)`: replace each surface by the
    /// (possibly several) surfaces of its simplified expolygon, keeping all of the
    /// source surface's attributes.
    pub fn simplify(&mut self, tolerance: f64) {
        let mut ss = Surfaces::new();
        for it_s in &self.surfaces {
            let mut expp = ExPolygons::new();
            it_s.expolygon.simplify_into(tolerance, &mut expp);
            for it_e in expp {
                let mut s = it_s.clone();
                s.expolygon = it_e;
                ss.push(s);
            }
        }
        self.surfaces = ss;
    }

    /// `SurfaceCollection::group(std::vector<SurfacesPtr>*)`: group surfaces by
    /// common properties (see `surfaces_could_merge`). The traversal order and
    /// hence the group order matches upstream.
    pub fn group(&self) -> Vec<SurfacesPtr<'_>> {
        let mut retval: Vec<SurfacesPtr<'_>> = Vec::new();
        for it in &self.surfaces {
            // Find a group with the same properties.
            let mut group_idx: Option<usize> = None;
            for (gi, git) in retval.iter().enumerate() {
                if !git.is_empty() && surfaces_could_merge(git[0], it) {
                    group_idx = Some(gi);
                    break;
                }
            }
            // If no group with these properties exists, add one.
            let gi = match group_idx {
                Some(gi) => gi,
                None => {
                    retval.push(Vec::new());
                    retval.len() - 1
                }
            };
            // Append surface to group.
            retval[gi].push(it);
        }
        retval
    }

    /// `template <class T> bool any_internal_contains(const T &item)`.
    pub fn any_internal_contains_point(&self, pt: crate::point::Point) -> bool {
        self.surfaces
            .iter()
            .any(|s| s.is_internal() && s.expolygon.contains(pt, true))
    }

    /// `any_internal_contains` for a `Line`.
    pub fn any_internal_contains_line(&self, line: &crate::line::Line) -> bool {
        self.surfaces
            .iter()
            .any(|s| s.is_internal() && s.expolygon.contains_line(line))
    }

    /// `any_internal_contains` for a `Polyline`.
    pub fn any_internal_contains_polyline(&self, pl: &crate::polyline::Polyline) -> bool {
        self.surfaces
            .iter()
            .any(|s| s.is_internal() && s.expolygon.contains_polyline(pl))
    }

    /// `template <class T> bool any_bottom_contains(const T &item)`.
    pub fn any_bottom_contains_point(&self, pt: crate::point::Point) -> bool {
        self.surfaces
            .iter()
            .any(|s| s.is_bottom() && s.expolygon.contains(pt, true))
    }

    /// `any_bottom_contains` for a `Line`.
    pub fn any_bottom_contains_line(&self, line: &crate::line::Line) -> bool {
        self.surfaces
            .iter()
            .any(|s| s.is_bottom() && s.expolygon.contains_line(line))
    }

    /// `any_bottom_contains` for a `Polyline`.
    pub fn any_bottom_contains_polyline(&self, pl: &crate::polyline::Polyline) -> bool {
        self.surfaces
            .iter()
            .any(|s| s.is_bottom() && s.expolygon.contains_polyline(pl))
    }

    /// `SurfaceCollection::filter_by_type(SurfaceType)`.
    pub fn filter_by_type(&self, surface_type: SurfaceType) -> SurfacesPtr<'_> {
        self.surfaces
            .iter()
            .filter(|s| s.surface_type == surface_type)
            .collect()
    }

    /// `SurfaceCollection::filter_by_types(std::initializer_list<SurfaceType>)`.
    pub fn filter_by_types(&self, types: &[SurfaceType]) -> SurfacesPtr<'_> {
        self.surfaces
            .iter()
            .filter(|s| types.contains(&s.surface_type))
            .collect()
    }

    /// `SurfaceCollection::filter_by_type(SurfaceType, Polygons*)`.
    pub fn filter_by_type_into(&self, surface_type: SurfaceType, polygons: &mut Polygons) {
        for s in &self.surfaces {
            if s.surface_type == surface_type {
                polygons.extend(crate::expolygon::to_polygons(&s.expolygon));
            }
        }
    }

    /// `SurfaceCollection::keep_type(SurfaceType)`: a stable partition that keeps
    /// only the surfaces of the given type, preserving their relative order.
    pub fn keep_type(&mut self, surface_type: SurfaceType) {
        let mut j = 0usize;
        for i in 0..self.surfaces.len() {
            if self.surfaces[i].surface_type == surface_type {
                if j < i {
                    self.surfaces.swap(i, j);
                }
                j += 1;
            }
        }
        self.surfaces.truncate(j);
    }

    /// `SurfaceCollection::keep_types(std::initializer_list<SurfaceType>)`.
    pub fn keep_types(&mut self, types: &[SurfaceType]) {
        let mut j = 0usize;
        for i in 0..self.surfaces.len() {
            if types.contains(&self.surfaces[i].surface_type) {
                if j < i {
                    self.surfaces.swap(i, j);
                }
                j += 1;
            }
        }
        self.surfaces.truncate(j);
    }

    /// `SurfaceCollection::remove_type(SurfaceType)`.
    pub fn remove_type(&mut self, surface_type: SurfaceType) {
        let mut j = 0usize;
        for i in 0..self.surfaces.len() {
            if self.surfaces[i].surface_type != surface_type {
                if j < i {
                    self.surfaces.swap(i, j);
                }
                j += 1;
            }
        }
        self.surfaces.truncate(j);
    }

    /// `SurfaceCollection::remove_type(SurfaceType, ExPolygons*)`: removes the
    /// surfaces of that type, moving their expolygons into `polygons`.
    pub fn remove_type_into(&mut self, surface_type: SurfaceType, polygons: &mut ExPolygons) {
        let mut j = 0usize;
        for i in 0..self.surfaces.len() {
            if self.surfaces[i].surface_type == surface_type {
                polygons.push(std::mem::take(&mut self.surfaces[i].expolygon));
            } else {
                if j < i {
                    self.surfaces.swap(i, j);
                }
                j += 1;
            }
        }
        self.surfaces.truncate(j);
    }

    /// `SurfaceCollection::remove_types(std::initializer_list<SurfaceType>)`.
    pub fn remove_types(&mut self, types: &[SurfaceType]) {
        let mut j = 0usize;
        for i in 0..self.surfaces.len() {
            if !types.contains(&self.surfaces[i].surface_type) {
                if j < i {
                    self.surfaces.swap(i, j);
                }
                j += 1;
            }
        }
        self.surfaces.truncate(j);
    }

    /// `SurfaceCollection::set_type(SurfaceType)`.
    pub fn set_type(&mut self, surface_type: SurfaceType) {
        for surface in &mut self.surfaces {
            surface.surface_type = surface_type;
        }
    }

    /// `SurfaceCollection::change_to_new_type(SurfaceType, SurfaceType)` (BBS).
    pub fn change_to_new_type(&mut self, old_type: SurfaceType, new_type: SurfaceType) {
        for surface in &mut self.surfaces {
            if surface.surface_type == old_type {
                surface.surface_type = new_type;
            }
        }
    }

    #[inline]
    pub fn clear(&mut self) {
        self.surfaces.clear();
    }
    #[inline]
    pub fn empty(&self) -> bool {
        self.surfaces.is_empty()
    }
    #[inline]
    pub fn size(&self) -> usize {
        self.surfaces.len()
    }

    /// `SurfaceCollection::has(SurfaceType)`.
    pub fn has(&self, surface_type: SurfaceType) -> bool {
        self.surfaces.iter().any(|s| s.surface_type == surface_type)
    }

    #[inline]
    pub fn iter(&self) -> std::slice::Iter<'_, Surface> {
        self.surfaces.iter()
    }
    #[inline]
    pub fn iter_mut(&mut self) -> std::slice::IterMut<'_, Surface> {
        self.surfaces.iter_mut()
    }

    /// `set(const SurfaceCollection&)` / `set(SurfaceCollection&&)`.
    #[inline]
    pub fn set(&mut self, coll: SurfaceCollection) {
        self.surfaces = coll.surfaces;
    }

    /// `set(const ExPolygons&, SurfaceType)`.
    pub fn set_expolygons(&mut self, src: &[ExPolygon], surface_type: SurfaceType) {
        self.clear();
        self.append_expolygons(src, surface_type);
    }

    /// `set(const ExPolygons&, const Surface&)`.
    pub fn set_expolygons_templ(&mut self, src: &[ExPolygon], surface_templ: &Surface) {
        self.clear();
        self.append_expolygons_templ(src, surface_templ);
    }

    /// `set(const Surfaces&)`.
    pub fn set_surfaces(&mut self, src: &[Surface]) {
        self.clear();
        self.append_surfaces(src);
    }

    /// `set(ExPolygons&&, SurfaceType)`.
    pub fn set_expolygons_owned(&mut self, src: ExPolygons, surface_type: SurfaceType) {
        self.clear();
        self.append_expolygons_owned(src, surface_type);
    }

    /// `set(ExPolygons&&, const Surface&)`.
    pub fn set_expolygons_owned_templ(&mut self, src: ExPolygons, surface_templ: &Surface) {
        self.clear();
        self.append_expolygons_owned_templ(src, surface_templ);
    }

    /// `set(Surfaces&&)`.
    pub fn set_surfaces_owned(&mut self, src: Surfaces) {
        self.clear();
        self.append_surfaces_owned(src);
    }

    /// `append(const SurfaceCollection&)` / `append(SurfaceCollection&&)`.
    pub fn append(&mut self, coll: SurfaceCollection) {
        self.append_surfaces_owned(coll.surfaces);
    }

    /// `append(const ExPolygons&, SurfaceType)`.
    pub fn append_expolygons(&mut self, src: &[ExPolygon], surface_type: SurfaceType) {
        surface::surfaces_append(&mut self.surfaces, src, surface_type);
    }

    /// `append(const ExPolygons&, const Surface&)`.
    pub fn append_expolygons_templ(&mut self, src: &[ExPolygon], surface_templ: &Surface) {
        surface::surfaces_append_templ(&mut self.surfaces, src, surface_templ);
    }

    /// `append(const Surfaces&)`.
    pub fn append_surfaces(&mut self, src: &[Surface]) {
        surface::surfaces_append_surfaces(&mut self.surfaces, src);
    }

    /// `append(ExPolygons&&, SurfaceType)`.
    pub fn append_expolygons_owned(&mut self, src: ExPolygons, surface_type: SurfaceType) {
        surface::surfaces_append_owned(&mut self.surfaces, src, surface_type);
    }

    /// `append(ExPolygons&&, const Surface&)`.
    pub fn append_expolygons_owned_templ(&mut self, src: ExPolygons, surface_templ: &Surface) {
        surface::surfaces_append_owned_templ(&mut self.surfaces, src, surface_templ);
    }

    /// `append(Surfaces&&)`.
    pub fn append_surfaces_owned(&mut self, src: Surfaces) {
        surface::surfaces_append_surfaces_owned(&mut self.surfaces, src);
    }

    /// `to_polygons(const Surfaces&)` over the whole collection.
    pub fn to_polygons(&self) -> Polygons {
        surface::to_polygons_surfaces(&self.surfaces)
    }

    /// `to_expolygons(const Surfaces&)` over the whole collection.
    pub fn to_expolygons(&self) -> ExPolygons {
        surface::to_expolygons(&self.surfaces)
    }

    /// The total area of the collection.
    pub fn area(&self) -> f64 {
        self.surfaces.iter().map(|s| s.area()).sum()
    }
}

impl From<Surfaces> for SurfaceCollection {
    #[inline]
    fn from(surfaces: Surfaces) -> Self {
        SurfaceCollection { surfaces }
    }
}

impl<'a> IntoIterator for &'a SurfaceCollection {
    type Item = &'a Surface;
    type IntoIter = std::slice::Iter<'a, Surface>;
    #[inline]
    fn into_iter(self) -> Self::IntoIter {
        self.surfaces.iter()
    }
}

impl<'a> IntoIterator for &'a mut SurfaceCollection {
    type Item = &'a mut Surface;
    type IntoIter = std::slice::IterMut<'a, Surface>;
    #[inline]
    fn into_iter(self) -> Self::IntoIter {
        self.surfaces.iter_mut()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::point::Point;
    use crate::polygon::Polygon;

    fn square_at(x: f64, y: f64, size_mm: f64) -> Polygon {
        let mut p = Polygon::from_points(vec![
            Point::new_scale(0.0, 0.0),
            Point::new_scale(size_mm, 0.0),
            Point::new_scale(size_mm, size_mm),
            Point::new_scale(0.0, size_mm),
        ]);
        use crate::multipoint::MultiPoint;
        p.translate(Point::new_scale(x, y));
        p
    }

    fn surf(t: SurfaceType, x: f64) -> Surface {
        Surface::with_expolygon(t, ExPolygon::from_contour(square_at(x, 0.0, 5.0)))
    }

    fn collection() -> SurfaceCollection {
        SurfaceCollection::from_surfaces(vec![
            surf(SurfaceType::Top, 0.0),
            surf(SurfaceType::Internal, 10.0),
            surf(SurfaceType::Top, 20.0),
            surf(SurfaceType::InternalSolid, 30.0),
        ])
    }

    #[test]
    fn filter_by_type_and_types() {
        let c = collection();
        assert_eq!(c.filter_by_type(SurfaceType::Top).len(), 2);
        assert_eq!(c.filter_by_type(SurfaceType::Bottom).len(), 0);
        assert_eq!(
            c.filter_by_types(&[SurfaceType::Top, SurfaceType::InternalSolid])
                .len(),
            3
        );
        assert!(c.has(SurfaceType::InternalSolid));
        assert!(!c.has(SurfaceType::BottomBridge));
    }

    #[test]
    fn keep_and_remove_type_preserve_order() {
        let mut c = collection();
        c.keep_type(SurfaceType::Top);
        assert_eq!(c.size(), 2);
        assert!(c.surfaces.iter().all(|s| s.surface_type == SurfaceType::Top));
        // The relative order of the kept surfaces is preserved.
        assert_eq!(
            c.surfaces[0].expolygon.contour.points[0],
            Point::new_scale(0.0, 0.0)
        );
        assert_eq!(
            c.surfaces[1].expolygon.contour.points[0],
            Point::new_scale(20.0, 0.0)
        );

        let mut c = collection();
        c.remove_type(SurfaceType::Top);
        assert_eq!(c.size(), 2);
        assert!(c.surfaces.iter().all(|s| s.surface_type != SurfaceType::Top));

        let mut c = collection();
        c.keep_types(&[SurfaceType::Internal, SurfaceType::InternalSolid]);
        assert_eq!(c.size(), 2);

        let mut c = collection();
        c.remove_types(&[SurfaceType::Internal, SurfaceType::InternalSolid]);
        assert_eq!(c.size(), 2);
    }

    #[test]
    fn remove_type_into_moves_expolygons() {
        let mut c = collection();
        let mut out = ExPolygons::new();
        c.remove_type_into(SurfaceType::Top, &mut out);
        assert_eq!(out.len(), 2);
        assert_eq!(c.size(), 2);
    }

    #[test]
    fn filter_by_type_into_collects_polygons() {
        let c = collection();
        let mut polys = Polygons::new();
        c.filter_by_type_into(SurfaceType::Top, &mut polys);
        assert_eq!(polys.len(), 2);
    }

    #[test]
    fn group_merges_compatible_surfaces() {
        let c = collection();
        let groups = c.group();
        // Top, Internal, InternalSolid: three groups; the two Tops share one.
        assert_eq!(groups.len(), 3);
        assert_eq!(groups[0].len(), 2);
        assert_eq!(groups[1].len(), 1);
        assert_eq!(groups[2].len(), 1);
    }

    #[test]
    fn set_type_and_change_to_new_type() {
        let mut c = collection();
        c.change_to_new_type(SurfaceType::Top, SurfaceType::Bottom);
        assert_eq!(c.filter_by_type(SurfaceType::Bottom).len(), 2);
        c.set_type(SurfaceType::InternalVoid);
        assert!(c
            .surfaces
            .iter()
            .all(|s| s.surface_type == SurfaceType::InternalVoid));
    }

    #[test]
    fn any_internal_and_bottom_contains_point() {
        let c = collection();
        // (11, 1) is inside the Internal surface at x = 10.
        assert!(c.any_internal_contains_point(Point::new_scale(11.0, 1.0)));
        // (1, 1) is inside a Top surface, which is external.
        assert!(!c.any_internal_contains_point(Point::new_scale(1.0, 1.0)));
        assert!(!c.any_bottom_contains_point(Point::new_scale(1.0, 1.0)));
    }

    #[test]
    fn to_polygons_and_area() {
        let c = collection();
        assert_eq!(c.to_polygons().len(), 4);
        assert_eq!(c.to_expolygons().len(), 4);
        let s = crate::libslic3r::scaled(1.0) as f64;
        assert!((c.area() - 4.0 * 25.0 * s * s).abs() < 1.0);
    }
}
