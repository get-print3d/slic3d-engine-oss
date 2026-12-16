//! Port of libslic3r/GCode/PrintExtents.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! "Calculate extents of the extrusions assigned to Print / PrintObject. The
//! extents are used for assessing collisions of the print with the priming
//! towers, to decide whether to pause the print after the priming towers are
//! extruded to let the operator remove them from the print bed."
//!
//! The one caller is `_do_export`'s single-extruder-multi-material priming
//! branch (GCode.cpp:3021-3033).

use crate::bounding_box::{BoundingBox, BoundingBoxf};
use crate::extrusion_entity::{ExtrusionEntity, ExtrusionPath};
use crate::extrusion_entity_collection::ExtrusionEntityCollection;
use crate::libslic3r::{scale_, unscale, CoordT};
use crate::point::Vec2d;
use crate::polyline::Polyline;
use crate::print::Print;
use crate::print_object::PrintObject;

/// `extrusion_polyline_extents(polyline, radius)`: the polyline's bounding box
/// grown by `radius` on every side.
fn extrusion_polyline_extents(polyline: &Polyline, radius: CoordT) -> BoundingBox {
    let mut bbox = BoundingBox::new();
    if let Some(front) = polyline.points.first() {
        bbox.merge(*front);
    }
    for pt in &polyline.points {
        bbox.min.x = bbox.min.x.min(pt.x - radius);
        bbox.min.y = bbox.min.y.min(pt.y - radius);
        bbox.max.x = bbox.max.x.max(pt.x + radius);
        bbox.max.y = bbox.max.y.max(pt.y + radius);
    }
    bbox
}

/// `empty(const BoundingBox&)`.
fn empty(bbox: &BoundingBox) -> bool {
    bbox.min.x >= bbox.max.x || bbox.min.y >= bbox.max.y
}

/// `BoundingBoxf(unscale(bbox.min), unscale(bbox.max))`, defined unless empty.
fn unscaled_bbox(bbox: &BoundingBox) -> BoundingBoxf {
    let mut bboxf = BoundingBoxf::default();
    if !empty(bbox) {
        bboxf.min = Vec2d::new(unscale(bbox.min.x), unscale(bbox.min.y));
        bboxf.max = Vec2d::new(unscale(bbox.max.x), unscale(bbox.max.y));
        bboxf.defined = true;
    }
    bboxf
}

/// `coord_t(scale_(0.5 * extrusion_path.width))`.
fn path_radius(path: &ExtrusionPath) -> CoordT {
    scale_(0.5 * f64::from(path.width)) as CoordT
}

fn paths_extents(paths: &[ExtrusionPath]) -> BoundingBoxf {
    let mut bbox = BoundingBox::new();
    for path in paths {
        bbox.merge_bbox(&extrusion_polyline_extents(&path.polyline, path_radius(path)));
    }
    unscaled_bbox(&bbox)
}

/// `extrusionentity_extents(const ExtrusionEntity*)`.
fn extrusionentity_extents(entity: &ExtrusionEntity) -> BoundingBoxf {
    match entity {
        ExtrusionEntity::Path(path) => {
            unscaled_bbox(&extrusion_polyline_extents(&path.polyline, path_radius(path)))
        }
        ExtrusionEntity::Loop(l) => paths_extents(&l.paths),
        ExtrusionEntity::MultiPath(m) => paths_extents(&m.paths),
        ExtrusionEntity::Collection(c) => collection_extents(c),
    }
}

/// `extrusionentity_extents(const ExtrusionEntityCollection&)`.
fn collection_extents(collection: &ExtrusionEntityCollection) -> BoundingBoxf {
    let mut bbox = BoundingBoxf::default();
    for entity in &collection.entities {
        bbox.merge_bbox(&extrusionentity_extents(entity));
    }
    bbox
}

/// `get_print_extrusions_extents(print)`: "usage of m_brim are deleted, the bbx
/// of skirt is always larger than that of brim".
pub fn get_print_extrusions_extents(print: &Print) -> BoundingBoxf {
    collection_extents(print.skirt())
}

/// `get_print_object_extrusions_extents(print_object, max_print_z)`: the
/// object's perimeters and fills up to `max_print_z`, over every instance.
///
/// Quirk preserved: upstream also merges `support_fills` when the layer is a
/// `SupportLayer`, but it walks `print_object.layers()`, whose entries never
/// are, so support never counts.
pub fn get_print_object_extrusions_extents(print_object: &PrintObject, max_print_z: f64) -> BoundingBoxf {
    let mut bbox = BoundingBoxf::default();
    for layer in print_object.layers() {
        if layer.print_z > max_print_z {
            break;
        }
        let mut bbox_this = BoundingBoxf::default();
        for layerm in layer.regions() {
            bbox_this.merge_bbox(&collection_extents(&layerm.perimeters));
            for ee in &layerm.fills.entities {
                // "fill represents infill extrusions of a single island."
                bbox_this.merge_bbox(&extrusionentity_extents(ee));
            }
        }
        for instance in print_object.instances() {
            let mut bbox_translated = bbox_this;
            bbox_translated.translate(Vec2d::new(unscale(instance.shift.x), unscale(instance.shift.y)));
            bbox.merge_bbox(&bbox_translated);
        }
    }
    bbox
}

/// `get_wipe_tower_extrusions_extents(print, max_print_z)`: "a bounding box of a
/// projection of the wipe tower for the layers <= max_print_z. The projection
/// does not contain the priming regions."
pub fn get_wipe_tower_extrusions_extents(print: &Print, max_print_z: f64) -> BoundingBoxf {
    let config = print.config();
    let plate_idx = print.get_plate_index();
    let plate_origin = print.get_plate_origin();
    let at = |v: &[f64]| v.get(plate_idx).or(v.first()).copied().unwrap_or(0.);
    let wipe_tower_x = at(config.wipe_tower_x()) + plate_origin.x;
    let wipe_tower_y = at(config.wipe_tower_y()) + plate_origin.y;
    let angle = crate::geometry::deg2rad(config.wipe_tower_rotation_angle());
    let (s, c) = (angle.sin(), angle.cos());
    // `Translation2d(x, y) * Rotation2Dd(angle)`
    let trafo = |p: Vec2d| Vec2d::new(c * p.x - s * p.y + wipe_tower_x, s * p.x + c * p.y + wipe_tower_y);

    let mut bbox = BoundingBoxf::default();
    for tool_changes in &print.wipe_tower_data().tool_changes {
        if tool_changes
            .first()
            .is_some_and(|t| f64::from(t.print_z) > max_print_z)
        {
            break;
        }
        for tcr in tool_changes {
            for i in 1..tcr.extrusions.len() {
                let e = &tcr.extrusions[i];
                if e.width > 0. {
                    let half = 0.5 * f64::from(e.width);
                    let prev = tcr.extrusions[i - 1].pos;
                    let p1 = trafo(Vec2d::new(f64::from(prev.x), f64::from(prev.y)));
                    let p2 = trafo(Vec2d::new(f64::from(e.pos.x), f64::from(e.pos.y)));
                    bbox.merge(Vec2d::new(p1.x.min(p2.x) - half, p1.y.min(p2.y) - half));
                    bbox.merge(Vec2d::new(p1.x.max(p2.x) + half, p1.y.max(p2.y) + half));
                }
            }
        }
    }
    bbox
}

/// `get_wipe_tower_priming_extrusions_extents(print)`.
pub fn get_wipe_tower_priming_extrusions_extents(print: &Print) -> BoundingBoxf {
    let mut bbox = BoundingBoxf::default();
    for tcr in &print.wipe_tower_data().priming {
        for i in 1..tcr.extrusions.len() {
            let e = &tcr.extrusions[i];
            if e.width > 0. {
                let prev = tcr.extrusions[i - 1].pos;
                let p1 = Vec2d::new(f64::from(prev.x), f64::from(prev.y));
                let p2 = Vec2d::new(f64::from(e.pos.x), f64::from(e.pos.y));
                bbox.merge(p1);
                let radius = 0.5 * f64::from(e.width);
                bbox.min.x = bbox.min.x.min(p1.x.min(p2.x) - radius);
                bbox.min.y = bbox.min.y.min(p1.y.min(p2.y) - radius);
                bbox.max.x = bbox.max.x.max(p1.x.max(p2.x) + radius);
                bbox.max.y = bbox.max.y.max(p1.y.max(p2.y) + radius);
            }
        }
    }
    bbox
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::point::Point;

    #[test]
    fn a_path_is_grown_by_half_its_width() {
        let mut path = ExtrusionPath::new(crate::extrusion_role::ExtrusionRole::Perimeter, 0.1, 0.4, 0.2);
        path.polyline = Polyline {
            points: vec![Point::new_scale(0., 0.), Point::new_scale(10., 0.)],
            fitting_result: Vec::new(),
        };
        let bb = extrusionentity_extents(&ExtrusionEntity::Path(path));
        assert!(bb.defined);
        assert!(
            (bb.min.x + 0.2).abs() < 1e-9 && (bb.max.x - 10.2).abs() < 1e-9,
            "{bb:?}"
        );
        assert!(
            (bb.min.y + 0.2).abs() < 1e-9 && (bb.max.y - 0.2).abs() < 1e-9,
            "{bb:?}"
        );
    }
}
