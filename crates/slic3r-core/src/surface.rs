//! Port of libslic3r/Surface.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! Not ported: `surface_type_to_color_name`, `export_surface_type_legend_to_svg`,
//! `export_surface_type_legend_to_svg_box_size` and `export_to_svg` are SVG
//! debug output only.

use crate::bounding_box::BoundingBox;
use crate::expolygon::{self, ExPolygon, ExPolygons};
use crate::polygon::Polygons;

/// `Slic3r::SurfaceType`. The discriminants are the upstream enumerator order and
/// are load bearing: `stCount` is used to size arrays indexed by surface type.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(u8)]
pub enum SurfaceType {
    /// Top horizontal surface, visible from the top.
    Top = 0,
    /// Bottom horizontal surface, visible from the bottom, printed with a normal
    /// extrusion flow.
    Bottom,
    /// Bottom horizontal surface, visible from the bottom, unsupported, printed
    /// with a bridging extrusion flow.
    BottomBridge,
    /// Second bridge surface above a bottom bridge.
    InternalAfterExternalBridge,
    /// Normal sparse infill.
    Internal,
    /// Full infill, supporting the top surfaces and/or defining the vertical wall
    /// thickness.
    InternalSolid,
    /// 1st layer of dense infill over sparse infill, printed with a bridging
    /// extrusion flow.
    InternalBridge,
    /// 2nd layer of dense infill over sparse infill, printed with a bridging
    /// extrusion flow.
    SecondInternalBridge,
    /// `stInternal` turns into void surfaces if the sparse infill is used for
    /// supports only, or if sparse infill layers get combined into a single layer.
    InternalVoid,
    /// Inner/outer perimeters.
    Perimeter,
}

/// `stCount`: the number of `SurfaceType` enumerators.
pub const SURFACE_TYPE_COUNT: usize = 10;

impl SurfaceType {
    /// The upstream integer value of the enumerator.
    #[inline]
    pub fn as_usize(self) -> usize {
        self as usize
    }
}

/// `Slic3r::Surface`.
#[derive(Clone, Debug, PartialEq)]
pub struct Surface {
    pub surface_type: SurfaceType,
    pub expolygon: ExPolygon,
    /// In mm.
    pub thickness: f64,
    /// In layers.
    pub thickness_layers: u16,
    /// In radians, ccw, 0 = East, only 0+ (negative means undefined).
    pub bridge_angle: f64,
    pub extra_perimeters: u16,
}

impl Default for Surface {
    /// `Surface(SurfaceType _surface_type = stInternal)`.
    fn default() -> Self {
        Surface::new(SurfaceType::Internal)
    }
}

impl Surface {
    /// `Surface(SurfaceType _surface_type = stInternal)`.
    pub fn new(surface_type: SurfaceType) -> Self {
        Surface {
            surface_type,
            expolygon: ExPolygon::new(),
            thickness: -1.0,
            thickness_layers: 1,
            bridge_angle: -1.0,
            extra_perimeters: 0,
        }
    }

    /// `Surface(SurfaceType _surface_type, const ExPolygon &_expolygon)`.
    pub fn with_expolygon(surface_type: SurfaceType, expolygon: ExPolygon) -> Self {
        Surface {
            surface_type,
            expolygon,
            thickness: -1.0,
            thickness_layers: 1,
            bridge_angle: -1.0,
            extra_perimeters: 0,
        }
    }

    /// `Surface(const Surface &other, const ExPolygon &_expolygon)`: copy every
    /// attribute of the template surface but replace its geometry.
    pub fn from_template(other: &Surface, expolygon: ExPolygon) -> Self {
        Surface {
            surface_type: other.surface_type,
            expolygon,
            thickness: other.thickness,
            thickness_layers: other.thickness_layers,
            bridge_angle: other.bridge_angle,
            extra_perimeters: other.extra_perimeters,
        }
    }

    #[inline]
    pub fn area(&self) -> f64 {
        self.expolygon.area()
    }
    #[inline]
    pub fn empty(&self) -> bool {
        self.expolygon.empty()
    }
    #[inline]
    pub fn clear(&mut self) {
        self.expolygon.clear();
    }

    // The following methods do not test for `Perimeter`.

    #[inline]
    pub fn is_top(&self) -> bool {
        self.surface_type == SurfaceType::Top
    }
    #[inline]
    pub fn is_bottom(&self) -> bool {
        self.surface_type == SurfaceType::Bottom || self.surface_type == SurfaceType::BottomBridge
    }
    #[inline]
    pub fn is_bridge(&self) -> bool {
        self.surface_type == SurfaceType::BottomBridge || self.surface_type == SurfaceType::InternalBridge
    }
    #[inline]
    pub fn is_internal_bridge(&self) -> bool {
        self.surface_type == SurfaceType::InternalBridge
    }
    #[inline]
    pub fn is_external(&self) -> bool {
        self.is_top() || self.is_bottom()
    }
    #[inline]
    pub fn is_internal(&self) -> bool {
        !self.is_external()
    }
    #[inline]
    pub fn is_solid(&self) -> bool {
        self.is_external()
            || self.surface_type == SurfaceType::InternalSolid
            || self.surface_type == SurfaceType::InternalBridge
    }
    #[inline]
    pub fn is_solid_infill(&self) -> bool {
        self.surface_type == SurfaceType::InternalSolid
    }
}

/// `Slic3r::Surfaces`.
pub type Surfaces = Vec<Surface>;
/// `Slic3r::SurfacesPtr` (`std::vector<const Surface*>`), as borrows.
pub type SurfacesPtr<'a> = Vec<&'a Surface>;

/// `to_polygons(const Surface&)`.
pub fn to_polygons(surface: &Surface) -> Polygons {
    expolygon::to_polygons(&surface.expolygon)
}

/// `to_polygons(Surface &&)`.
pub fn into_polygons(surface: Surface) -> Polygons {
    expolygon::into_polygons(surface.expolygon)
}

/// `to_polygons(const Surfaces&)`.
pub fn to_polygons_surfaces(src: &[Surface]) -> Polygons {
    let mut polygons = Polygons::with_capacity(number_polygons(src));
    for s in src {
        polygons.push(s.expolygon.contour.clone());
        polygons.extend_from_slice(&s.expolygon.holes);
    }
    polygons
}

/// `to_polygons(const SurfacesPtr&)`.
pub fn to_polygons_surfaces_ptr(src: &[&Surface]) -> Polygons {
    let mut polygons = Polygons::with_capacity(number_polygons_ptr(src));
    for s in src {
        polygons.push(s.expolygon.contour.clone());
        polygons.extend_from_slice(&s.expolygon.holes);
    }
    polygons
}

/// `to_expolygons(const Surfaces&)`.
pub fn to_expolygons(src: &[Surface]) -> ExPolygons {
    src.iter().map(|s| s.expolygon.clone()).collect()
}

/// `to_expolygons(Surfaces &&)`.
pub fn into_expolygons(src: Surfaces) -> ExPolygons {
    src.into_iter().map(|s| s.expolygon).collect()
}

/// `to_expolygons(const SurfacesPtr&)`.
pub fn to_expolygons_surfaces_ptr(src: &[&Surface]) -> ExPolygons {
    src.iter().map(|s| s.expolygon.clone()).collect()
}

/// `number_polygons(const Surfaces&)`.
pub fn number_polygons(surfaces: &[Surface]) -> usize {
    surfaces.iter().map(|s| s.expolygon.holes.len() + 1).sum()
}

/// `number_polygons(const SurfacesPtr&)`.
pub fn number_polygons_ptr(surfaces: &[&Surface]) -> usize {
    surfaces.iter().map(|s| s.expolygon.holes.len() + 1).sum()
}

/// `polygons_append(Polygons&, const Surfaces&)`.
pub fn polygons_append_surfaces(dst: &mut Polygons, src: &[Surface]) {
    dst.reserve(number_polygons(src));
    for s in src {
        dst.push(s.expolygon.contour.clone());
        dst.extend_from_slice(&s.expolygon.holes);
    }
}

/// `polygons_append(Polygons&, Surfaces&&)`.
pub fn polygons_append_surfaces_owned(dst: &mut Polygons, src: Surfaces) {
    dst.reserve(number_polygons(&src));
    for s in src {
        dst.push(s.expolygon.contour);
        dst.extend(s.expolygon.holes);
    }
}

/// `polygons_append(Polygons&, const SurfacesPtr&)`.
pub fn polygons_append_surfaces_ptr(dst: &mut Polygons, src: &[&Surface]) {
    dst.reserve(number_polygons_ptr(src));
    for s in src {
        dst.push(s.expolygon.contour.clone());
        dst.extend_from_slice(&s.expolygon.holes);
    }
}

/// `surfaces_append(Surfaces&, const ExPolygons&, SurfaceType)`.
pub fn surfaces_append(dst: &mut Surfaces, src: &[ExPolygon], surface_type: SurfaceType) {
    dst.reserve(src.len());
    for expoly in src {
        dst.push(Surface::with_expolygon(surface_type, expoly.clone()));
    }
}

/// `surfaces_append(Surfaces&, const ExPolygons&, const Surface&)`.
pub fn surfaces_append_templ(dst: &mut Surfaces, src: &[ExPolygon], surface_templ: &Surface) {
    dst.reserve(expolygon::number_polygons(src));
    for expoly in src {
        dst.push(Surface::from_template(surface_templ, expoly.clone()));
    }
}

/// `surfaces_append(Surfaces&, const Surfaces&)`.
pub fn surfaces_append_surfaces(dst: &mut Surfaces, src: &[Surface]) {
    dst.extend_from_slice(src);
}

/// `surfaces_append(Surfaces&, ExPolygons&&, SurfaceType)`.
pub fn surfaces_append_owned(dst: &mut Surfaces, src: ExPolygons, surface_type: SurfaceType) {
    dst.reserve(src.len());
    for expoly in src {
        dst.push(Surface::with_expolygon(surface_type, expoly));
    }
}

/// `surfaces_append(Surfaces&, ExPolygons&&, const Surface&)`.
pub fn surfaces_append_owned_templ(dst: &mut Surfaces, src: ExPolygons, surface_templ: &Surface) {
    dst.reserve(expolygon::number_polygons(&src));
    for expoly in src {
        dst.push(Surface::from_template(surface_templ, expoly));
    }
}

/// `surfaces_append(Surfaces&, Surfaces&&)`.
pub fn surfaces_append_surfaces_owned(dst: &mut Surfaces, src: Surfaces) {
    if dst.is_empty() {
        *dst = src;
    } else {
        dst.extend(src);
    }
}

/// `get_extents(const Surface&)`.
pub fn get_extents(surface: &Surface) -> BoundingBox {
    crate::polygon::get_extents(&surface.expolygon.contour)
}

/// `get_extents(const Surfaces&)`.
pub fn get_extents_surfaces(surfaces: &[Surface]) -> BoundingBox {
    let mut bbox = BoundingBox::new();
    if !surfaces.is_empty() {
        bbox = get_extents(&surfaces[0]);
        for s in &surfaces[1..] {
            bbox.merge_bbox(&get_extents(s));
        }
    }
    bbox
}

/// `get_extents(const SurfacesPtr&)`.
pub fn get_extents_surfaces_ptr(surfaces: &[&Surface]) -> BoundingBox {
    let mut bbox = BoundingBox::new();
    if !surfaces.is_empty() {
        bbox = get_extents(surfaces[0]);
        for s in &surfaces[1..] {
            bbox.merge_bbox(&get_extents(s));
        }
    }
    bbox
}

/// `surfaces_could_merge(const Surface&, const Surface&)`.
///
/// `bridge_angle` is compared with `==` on `double`, as upstream does.
pub fn surfaces_could_merge(s1: &Surface, s2: &Surface) -> bool {
    s1.surface_type == s2.surface_type
        && s1.thickness == s2.thickness
        && s1.thickness_layers == s2.thickness_layers
        && s1.bridge_angle == s2.bridge_angle
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn surface_type_discriminants_match_upstream() {
        assert_eq!(SurfaceType::Top as usize, 0);
        assert_eq!(SurfaceType::Bottom as usize, 1);
        assert_eq!(SurfaceType::BottomBridge as usize, 2);
        assert_eq!(SurfaceType::InternalAfterExternalBridge as usize, 3);
        assert_eq!(SurfaceType::Internal as usize, 4);
        assert_eq!(SurfaceType::InternalSolid as usize, 5);
        assert_eq!(SurfaceType::InternalBridge as usize, 6);
        assert_eq!(SurfaceType::SecondInternalBridge as usize, 7);
        assert_eq!(SurfaceType::InternalVoid as usize, 8);
        assert_eq!(SurfaceType::Perimeter as usize, 9);
        assert_eq!(SURFACE_TYPE_COUNT, 10);
    }

    #[test]
    fn surface_classification() {
        let top = Surface::new(SurfaceType::Top);
        assert!(top.is_top() && top.is_external() && top.is_solid() && !top.is_internal());
        let bb = Surface::new(SurfaceType::BottomBridge);
        assert!(bb.is_bottom() && bb.is_bridge() && bb.is_external());
        let ib = Surface::new(SurfaceType::InternalBridge);
        assert!(ib.is_bridge() && ib.is_internal_bridge() && ib.is_internal() && ib.is_solid());
        let internal = Surface::new(SurfaceType::Internal);
        assert!(internal.is_internal() && !internal.is_solid());
        let solid = Surface::new(SurfaceType::InternalSolid);
        assert!(solid.is_solid() && solid.is_solid_infill());
        // A perimeter is neither top nor bottom, so it reads as internal.
        let per = Surface::new(SurfaceType::Perimeter);
        assert!(per.is_internal() && !per.is_solid());
    }

    #[test]
    fn default_surface_is_internal_with_upstream_defaults() {
        let s = Surface::default();
        assert_eq!(s.surface_type, SurfaceType::Internal);
        assert_eq!(s.thickness, -1.0);
        assert_eq!(s.thickness_layers, 1);
        assert_eq!(s.bridge_angle, -1.0);
        assert_eq!(s.extra_perimeters, 0);
    }

    #[test]
    fn surfaces_could_merge_compares_attributes() {
        let a = Surface::new(SurfaceType::Internal);
        let mut b = Surface::new(SurfaceType::Internal);
        assert!(surfaces_could_merge(&a, &b));
        b.bridge_angle = 0.5;
        assert!(!surfaces_could_merge(&a, &b));
        b.bridge_angle = -1.0;
        b.surface_type = SurfaceType::Top;
        assert!(!surfaces_could_merge(&a, &b));
    }
}
