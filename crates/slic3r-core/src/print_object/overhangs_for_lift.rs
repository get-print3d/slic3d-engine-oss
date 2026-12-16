//! Port of the BBS "overhangs for lift" half of libslic3r/PrintObject.cpp
//! (`PrintObject::clear_overhangs_for_lift`, `detect_overhangs_for_lift`,
//! `get_certain_layers`), of `Print::layers_sorted_for_object` (Print.cpp) and of
//! the `is_through_overhang` lambda in `GCode::needs_retraction` (GCode.cpp)
//! (OrcaSlicer v2.3.2).
//!
//! `posDetectOverhangsForLift` fills `Layer::loverhangs` / `loverhangs_bbox`
//! with the parts of each layer that hang out over the layer below by more than
//! 30% of a line width. Its one consumer is `GCode::needs_retraction`: under
//! `z_hop_types = Auto Lift`, a travel whose first stretch crosses an overhang
//! of any object within 0.4 mm below the current print Z gets a `SpiralLift`,
//! every other one a `LazyLift`.
//!
//! The step marker (`set_started` / `set_done`) and the call from
//! `Print::process` live in `print/process.rs`; `layers_sorted_for_object` and
//! `is_through_overhang` are hosted here as free functions over the objects so
//! the exporter can call them with the `Print`'s object list.
//!
//! Not ported: the `m_shared_object` guard of `clear_overhangs_for_lift` (shared
//! objects are a GUI/multi-plate feature this port does not have: every object
//! owns its layers).

use rayon::prelude::*;

use crate::bounding_box::BoundingBox;
use crate::clipper_utils::{
    diff_ex, intersection_pl, offset2_ex, offset_ex, ApplySafetyOffset, DEFAULT_JOIN_TYPE,
    DEFAULT_MITER_LIMIT,
};
use crate::expolygon::{get_extents, get_extents_expolygons, ExPolygon, ExPolygons};
use crate::libslic3r::{scale_, EPSILON};
use crate::point::Point;
use crate::polygon::Polygons;
use crate::polyline::Polyline;
use crate::print_config::PrintConfig;

use super::PrintObject;

/// `static const float g_min_overhang_percent_for_lift = 0.3f;`
pub const G_MIN_OVERHANG_PERCENT_FOR_LIFT: f32 = 0.3;

impl PrintObject {
    /// `PrintObject::clear_overhangs_for_lift()`.
    ///
    /// Upstream quirk, preserved: only `loverhangs` is cleared, not
    /// `loverhangs_bbox`. `detect_overhangs_for_lift` rewrites both for every
    /// layer above the first object layer, so the stale box can only survive on
    /// the raft layers and the first object layer, which it never visits.
    pub fn clear_overhangs_for_lift(&mut self) {
        for l in &mut self.layers {
            l.loverhangs.clear();
        }
    }

    /// The body of `PrintObject::detect_overhangs_for_lift()` (PrintObject.cpp:723-753),
    /// without the `posDetectOverhangsForLift` milestone, which the caller holds.
    ///
    /// For every layer from `raft_layers + 1` up:
    /// `loverhangs = offset2_ex(diff_ex(lslices, offset_ex(lower.lslices, min_overlap)),
    /// -0.1 * line_width, +0.1 * line_width)` with `min_overlap = 0.3 * line_width`,
    /// `line_width` being the object's `line_width` resolved against the *first*
    /// extruder's nozzle diameter, as upstream does.
    pub fn detect_overhangs_for_lift(&mut self, print_config: &PrintConfig) {
        let nozzle_diameter = print_config.nozzle_diameter().first().copied().unwrap_or(0.4);
        let line_width = self.config().line_width().get_abs_value(nozzle_diameter);

        // `const float min_overlap = line_width * g_min_overhang_percent_for_lift;`
        // (double * float, narrowed to float).
        let min_overlap = (line_width * f64::from(G_MIN_OVERHANG_PERCENT_FOR_LIFT)) as f32;
        let num_layers = self.layers.len();
        let num_raft_layers = self.slicing_params.raft_layers();

        self.clear_overhangs_for_lift();

        if num_layers <= num_raft_layers + 1 {
            return;
        }
        let layers = &self.layers;
        let computed: Vec<(usize, ExPolygons, BoundingBox)> = (num_raft_layers + 1..num_layers)
            .into_par_iter()
            .map(|layer_id| {
                let layer = &layers[layer_id];
                // `Layer &lower_layer = *layer.lower_layer;`
                let lower_idx = layer.lower_layer.unwrap_or(layer_id - 1);
                let lower_layer = &layers[lower_idx];
                let overhangs = diff_ex(
                    &layer.lslices[..],
                    &offset_ex(&lower_layer.lslices[..], scale_(f64::from(min_overlap)) as f32)[..],
                    ApplySafetyOffset::No,
                );
                // `-0.1f * scale_(line_width)`: float * double, narrowed to float.
                let loverhangs = offset2_ex(
                    &overhangs[..],
                    (-f64::from(0.1f32) * scale_(line_width)) as f32,
                    (f64::from(0.1f32) * scale_(line_width)) as f32,
                    DEFAULT_JOIN_TYPE,
                    DEFAULT_MITER_LIMIT,
                );
                let bbox = get_extents_expolygons(&loverhangs);
                (layer_id, loverhangs, bbox)
            })
            .collect();
        for (layer_id, loverhangs, bbox) in computed {
            self.layers[layer_id].loverhangs = loverhangs;
            self.layers[layer_id].loverhangs_bbox = bbox;
        }
    }

    /// `PrintObject::get_certain_layers(start, end, out, boundingbox_objects)`:
    /// the indices of the layers with `start <= print_z <= end + EPSILON`, and the
    /// merged `loverhangs_bbox` of those layers.
    pub fn get_certain_layers(&self, start: f32, end: f32) -> (Vec<usize>, BoundingBox) {
        let mut temp = BoundingBox::new();
        let mut out_temp = Vec::new();
        for (i, layer) in self.layers.iter().enumerate() {
            // Upstream compares the `coordf_t` print_z against the `float`s.
            if layer.print_z < f64::from(start) {
                continue;
            }
            if layer.print_z > f64::from(end) + EPSILON {
                break;
            }
            temp.merge_bbox(&layer.loverhangs_bbox);
            out_temp.push(i);
        }
        (out_temp, temp)
    }
}

/// What `Print::layers_sorted_for_object(start, end, ...)` returns through its
/// out-parameters.
#[derive(Debug, Clone, Default)]
pub struct LayersSortedForObject {
    /// The return value: object indices sorted by descending overhang bbox area.
    pub idx_of_object_sorted: Vec<usize>,
    /// `layers_of_objects[object]`: layer indices into that object's layers.
    pub layers_of_objects: Vec<Vec<usize>>,
    /// `boundingBox_for_objects[object]`.
    pub bounding_box_for_objects: Vec<BoundingBox>,
    /// `objects_instances_shift[object]`.
    pub objects_instances_shift: Vec<Vec<Point>>,
}

/// `Print::layers_sorted_for_object(start, end, layers_of_objects,
/// boundingBox_for_objects, objects_instances_shift)` (Print.cpp:572-589).
///
/// Upstream sorts with `std::sort`, which is not stable; the only consumer,
/// `is_through_overhang`, returns whether *any* overhang is crossed, so the
/// order of equal-area objects cannot change a result.
pub fn layers_sorted_for_object(objects: &[PrintObject], start: f32, end: f32) -> LayersSortedForObject {
    let mut out = LayersSortedForObject::default();
    for (idx, object) in objects.iter().enumerate() {
        out.idx_of_object_sorted.push(idx);
        let (layers, bbox) = object.get_certain_layers(start, end);
        out.layers_of_objects.push(layers);
        out.bounding_box_for_objects.push(bbox);
    }
    let areas: Vec<f64> = out.bounding_box_for_objects.iter().map(|b| b.area()).collect();
    out.idx_of_object_sorted.sort_by(|&l, &r| {
        areas[r]
            .partial_cmp(&areas[l])
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    out.objects_instances_shift = objects
        .iter()
        .map(|o| o.get_instances_shift_without_plate_offset())
        .collect();
    out
}

/// The data `GCode::needs_retraction`'s `is_through_overhang` lambda reads, taken
/// once per layer: `Print::layers_sorted_for_object(z - 0.4, z)` with the
/// overhangs of the selected layers copied out, so the exporter can query it
/// without holding the `Print`.
#[derive(Debug, Clone, Default)]
pub struct OverhangsForLift {
    /// `idx_of_object_sorted`.
    idx_of_object_sorted: Vec<usize>,
    /// `boundingBox_for_objects[object]`.
    bounding_box_for_objects: Vec<BoundingBox>,
    /// `objects_instances_shift[object]`.
    objects_instances_shift: Vec<Vec<Point>>,
    /// `layers_of_objects[object]`, each layer as `(loverhangs, loverhangs_bbox)`,
    /// already in the descending-bbox-area order upstream sorts them into on
    /// first use.
    layers_of_objects: Vec<Vec<(ExPolygons, BoundingBox)>>,
}

impl OverhangsForLift {
    /// The `z_range` and `layers_sorted_for_object` half of the lambda:
    /// `protect_z = 0.4`, `z_range = [max(0, print_z - 0.4), print_z]`, with
    /// `print_z = m_layer ? m_layer->print_z : 0`, all in `float`.
    pub fn new(objects: &[PrintObject], print_z: Option<f64>) -> Self {
        // do not scale for z
        let protect_z: f32 = 0.4;
        let z_second: f32 = print_z.map(|z| z as f32).unwrap_or(0.);
        let z_first: f32 = (z_second - protect_z).max(0.);
        let sorted = layers_sorted_for_object(objects, z_first, z_second);
        let layers_of_objects = sorted
            .layers_of_objects
            .iter()
            .enumerate()
            .map(|(idx, layer_ids)| {
                let layers = objects[idx].layers();
                let mut ids = layer_ids.clone();
                // Upstream sorts lazily, only for an object whose bbox the travel
                // reaches; the order cannot change the boolean it computes.
                ids.sort_by(|&l, &r| {
                    layers[r]
                        .loverhangs_bbox
                        .area()
                        .partial_cmp(&layers[l].loverhangs_bbox.area())
                        .unwrap_or(std::cmp::Ordering::Equal)
                });
                ids.iter()
                    .map(|&li| (layers[li].loverhangs.clone(), layers[li].loverhangs_bbox))
                    .collect()
            })
            .collect();
        Self {
            idx_of_object_sorted: sorted.idx_of_object_sorted,
            bounding_box_for_objects: sorted.bounding_box_for_objects,
            objects_instances_shift: sorted.objects_instances_shift,
            layers_of_objects,
        }
    }

    /// The `is_through_overhang(travel)` lambda of `GCode::needs_retraction`
    /// (GCode.cpp:6893-6948): whether `travel`, in plate coordinates, crosses an
    /// overhang of any object.
    ///
    /// Upstream quirk, preserved: `travel_bbox.inflated(1)` returns a copy that
    /// is discarded, so the travel box is not inflated.
    pub fn is_through_overhang(&self, travel: &Polyline) -> bool {
        let travel_bbox = BoundingBox::from_points(&travel.points);
        for &idx in &self.idx_of_object_sorted {
            for instance_shift in &self.objects_instances_shift[idx] {
                let mut instance_bbox = self.bounding_box_for_objects[idx];
                // Don't need to check when the bounding box of the overhang area
                // is empty (undefined).
                if !instance_bbox.defined {
                    continue;
                }
                instance_bbox.offset(scale_(EPSILON));
                instance_bbox.translate(*instance_shift);
                if !instance_bbox.overlap(&travel_bbox) {
                    continue;
                }
                let temp: Polygons = vec![instance_bbox.polygon()];
                if intersection_pl(travel, &temp[..]).is_empty() {
                    continue;
                }
                for (loverhangs, _) in &self.layers_of_objects[idx] {
                    for overhang in loverhangs {
                        let mut overhang: ExPolygon = overhang.clone();
                        overhang.translate(*instance_shift);
                        let bbox1 = get_extents(&overhang);
                        if !bbox1.overlap(&travel_bbox) {
                            continue;
                        }
                        if intersection_pl(travel, &overhang).is_empty() {
                            continue;
                        }
                        return true;
                    }
                }
            }
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::expolygon::ExPolygon;
    use crate::point::Point;
    use crate::polygon::Polygon;

    fn square(cx: f64, cy: f64, side: f64) -> ExPolygon {
        let h = side / 2.;
        ExPolygon::from_contour(Polygon::from_points(vec![
            Point::new_scale(cx - h, cy - h),
            Point::new_scale(cx + h, cy - h),
            Point::new_scale(cx + h, cy + h),
            Point::new_scale(cx - h, cy + h),
        ]))
    }

    /// Slice an accuracy fixture with the P1 trio (0.42 mm `line_width`) and run
    /// the step on every object.
    fn sliced_p1(model_file: &str) -> crate::print::Print {
        use crate::model::{LoadStrategy, Model};
        use crate::print::Print;
        let root =
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures/accuracy_validation");
        let config = crate::pipeline::build_config(
            &root.join("profiles/machine/Bambu_Lab_P1S_0.4_nozzle.json"),
            &root.join("profiles/process/0.20mm_Standard_BBL_X1C.json"),
            &root.join("profiles/filament/Generic_PLA.json"),
        )
        .expect("the P1 profile trio loads");
        let mut model = Model::read_from_file(
            root.join(model_file),
            None,
            None,
            LoadStrategy::add_default_instances(),
        )
        .expect("the fixture STL loads");
        for obj in &mut model.objects {
            if obj.instances.is_empty() {
                obj.add_instance();
            }
            obj.ensure_on_bed(false);
        }
        let mut print = Print::new();
        print.apply(&model, config);
        let err = print.validate(None);
        assert!(err.is_empty(), "{}", err.string);
        print.process().expect("the fixture slices");
        let pc = print.config().clone();
        for object in print.objects_mut() {
            object.detect_overhangs_for_lift(&pc);
        }
        print
    }

    /// The pure step on hand-built layers: a 20 mm square over a 10 mm square
    /// overhangs by a 5 mm frame less the 30% line-width grace, and the
    /// `offset2` opening removes nothing that wide.
    #[test]
    fn a_wider_layer_overhangs_by_its_frame_minus_the_grace() {
        let lw = 0.42_f64;
        let min_overlap = (lw * f64::from(G_MIN_OVERHANG_PERCENT_FOR_LIFT)) as f32;
        let lower = [square(0., 0., 10.)];
        let upper = [square(0., 0., 20.)];
        let overhangs = diff_ex(
            &upper[..],
            &offset_ex(&lower[..], scale_(f64::from(min_overlap)) as f32)[..],
            ApplySafetyOffset::No,
        );
        let opened = offset2_ex(
            &overhangs[..],
            (-f64::from(0.1f32) * scale_(lw)) as f32,
            (f64::from(0.1f32) * scale_(lw)) as f32,
            DEFAULT_JOIN_TYPE,
            DEFAULT_MITER_LIMIT,
        );
        let area: f64 =
            opened.iter().map(|e| e.area()).sum::<f64>() * crate::libslic3r::scaling_factor().powi(2);
        // 400 - (10 + 2 * 0.126)^2 = 294.896 mm2: the miter offset keeps the corners.
        assert!((area - 294.8965).abs() < 0.001, "overhang area {area}");
    }

    /// `M2` (overhang shelves) overhangs on exactly the two layers that start
    /// a shelf, the same two layers OrcaSlicer 2.3.2's `M2_P1` G-code shows
    /// travel `SpiralLift`s on under `z_hop_types = Auto Lift` (and `M1`, a cube,
    /// on none).
    #[test]
    fn m2_overhangs_only_where_a_shelf_starts() {
        let print = sliced_p1("M2_overhang_shelves.stl");
        let layers = print.objects()[0].layers();
        let with: Vec<usize> = layers
            .iter()
            .enumerate()
            .filter(|(_, l)| !l.loverhangs.is_empty())
            .map(|(i, _)| i)
            .collect();
        assert_eq!(with, vec![100, 150], "layers with overhangs");
        for &i in &with {
            let l = &layers[i];
            assert_eq!(l.loverhangs_bbox, get_extents_expolygons(&l.loverhangs));
        }

        let cube = sliced_p1("M1_calibration_cube_20mm.stl");
        assert!(cube.objects()[0].layers().iter().all(|l| l.loverhangs.is_empty()));
    }

    /// `is_through_overhang` over a synthetic object: a travel crossing the
    /// overhang counts, one that only crosses the overhang's bounding box does
    /// not, and the 0.4 mm window excludes an overhang two layers further down.
    #[test]
    fn is_through_overhang_needs_the_travel_to_cross_the_overhang() {
        let mut print = sliced_p1("M2_overhang_shelves.stl");
        let objects = print.objects_mut();
        let shift = objects[0].get_instances_shift_without_plate_offset()[0];
        let layer = &objects[0].layers()[100];
        let z = layer.print_z;
        let ov = layer.loverhangs[0].clone();
        let bb = get_extents(&ov);
        let c = bb.center() + shift;
        let far = Point::new(bb.max.x + shift.x + crate::libslic3r::scale_(50.) as i64, c.y);

        let index = OverhangsForLift::new(objects, Some(z));
        assert!(index.is_through_overhang(&Polyline::from_two_points(c, far)));
        // A travel entirely outside the object's overhang box.
        let out1 = Point::new(
            bb.max.x + shift.x + crate::libslic3r::scale_(5.) as i64,
            bb.max.y + shift.y + crate::libslic3r::scale_(5.) as i64,
        );
        let out2 = Point::new(out1.x + crate::libslic3r::scale_(20.) as i64, out1.y);
        assert!(!index.is_through_overhang(&Polyline::from_two_points(out1, out2)));
        // Three layers up (0.6 mm) the shelf's first layer is outside the window.
        let above = OverhangsForLift::new(objects, Some(z + 0.6));
        assert!(!above.is_through_overhang(&Polyline::from_two_points(c, far)));
        // One layer up (0.2 mm) it is still inside.
        let next = OverhangsForLift::new(objects, Some(z + 0.2));
        assert!(next.is_through_overhang(&Polyline::from_two_points(c, far)));
    }
}
