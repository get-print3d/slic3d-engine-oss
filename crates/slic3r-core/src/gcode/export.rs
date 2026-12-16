//! Port of libslic3r/GCode.{hpp,cpp} (OrcaSlicer 05533a7fd3): the G-code export
//! driver that turns a processed [`Print`] into a G-code file.
//!
//! # Scope of this pass
//!
//! `GCode.cpp` is 7.5k lines, most of which are BBS/Orca feature layers stacked
//! on top of a fairly small core. This pass ports that core - the part that
//! actually emits motion - faithfully, and marks every feature layer it does
//! not yet cover with a `TODO(wave-4)` at the exact site where upstream would
//! branch into it, so the next pass knows where each one hooks in.
//!
//! Ported and emitting real G-code:
//!
//! * [`GCodeGenerator::do_export`] / [`GCodeGenerator::export_to_string`] and
//!   `_do_export`: the file header, `preamble()`, the custom start G-code run
//!   through the [`crate::placeholder_parser`], the per-object / per-layer loop,
//!   the custom end G-code, `postamble()`, the `; filament used` /
//!   `; estimated printing time` footer and the
//!   `; CONFIG_BLOCK_START` / `; CONFIG_BLOCK_END` dump that
//!   [`crate::gcode::gcode_processor`] reads back.
//! * `process_layer`, `change_layer`, `extrude_perimeters` / `extrude_infill` /
//!   `extrude_support`, `extrude_entity` / `extrude_loop` /
//!   `extrude_multi_path` / `extrude_path` / `_extrude`.
//! * `travel_to`, `needs_retraction`, `retract`, `unretract`, `set_extruder`,
//!   `point_to_gcode`, `set_origin`, `collect_layers_to_print`,
//!   `append_full_config`.
//!
//! Deliberately not ported in this pass (each flagged in-file):
//!
//! * Nothing of the wipe tower any more: `WipeTowerIntegration` is
//!   [`wipe_tower_integration`], driven from `_do_export` and
//!   `process_layer` for a multi-filament print, and `set_extruder` has its
//!   multi-extruder branch. The per-object brim order, `lslices` islands and
//!   the tower-relative instance chaining are still not ported (see
//!   `process_layer`).
//! * `Thumbnails` (`ThumbnailData`, the PNG/JPG/QOI encoders) and
//!   `ConflictChecker`: both are out of the motion path.
//! * The adaptive pressure advance emitter (`AdaptivePAProcessor`), the small
//!   area infill flow compensator (`SmallAreaInfillFlowCompensator`), the
//!   overhang/internal-bridge fan markers, timelapse (`TimelapsePosPicker`) and
//!   object labelling. Sloped (scarf-joint) extrusion and arc fitting are live.
//! * `OozePrevention`, `RetractWhenCrossingPerimeters`.
//! * The parallel `process_layers` pipeline: layers are generated sequentially
//!   here. Upstream's pipeline is an optimisation whose output order is defined
//!   to be identical to the sequential one.

use std::fmt::Write as _;

use crate::config::ConfigOption;
use crate::extrusion_entity::{
    lerp, ExtrusionEntity, ExtrusionLoop, ExtrusionLoopSloped, ExtrusionMultiPath, ExtrusionPath, LoopPathRef,
};
use crate::extrusion_entity_collection::ExtrusionEntityCollection;
use crate::extrusion_role::{
    is_bridge, is_external_perimeter, is_internal_perimeter, is_perimeter, is_top_surface, role_to_string,
    ExtrusionLoopRole, ExtrusionRole,
};
use crate::gcode::arc_fitter;
use crate::gcode::custom_gcode::{Item as CustomGCodeItem, Type as CustomGCodeType};
use crate::gcode::gcode_processor::{ETags, RESERVED_TAGS, RESERVED_TAGS_COMPATIBLE};
use crate::gcode::gcode_writer::{quantize_xyzf, GCodeWriter, LiftType};
use crate::libslic3r::{scale_, scaled, scaled_epsilon, unscale, unscale_, CoordT, SlicingError, EPSILON};
use crate::multipoint::MultiPoint;
use crate::placeholder_parser::PlaceholderParser;
use crate::point::{Point, Vec2d};
use crate::polyline::Polyline;
use crate::print::Print;
use crate::print_config::{
    ConfigBase, DynamicConfig, FullPrintConfig, GCodeFlavor, PowerLossRecoveryMode, PrintConfig,
    SeamScarfType, WipeTowerType,
};

/// `LayerResult`.
#[derive(Debug, Clone, Default)]
pub struct LayerResult {
    pub gcode: String,
    pub layer_id: usize,
    /// Is spiral vase post processing enabled for this layer?
    pub spiral_vase_enable: bool,
    /// Should the cooling buffer content be flushed at the end of this layer?
    pub cooling_buffer_flush: bool,
    /// Marks an artificial `LayerResult` inserted so that the pressure
    /// equalizer can buffer one layer back.
    pub nop_layer_result: bool,
}

impl LayerResult {
    /// `LayerResult::make_nop_layer_result()`.
    pub fn make_nop_layer_result() -> Self {
        Self {
            gcode: String::new(),
            layer_id: usize::MAX,
            spiral_vase_enable: false,
            cooling_buffer_flush: false,
            nop_layer_result: true,
        }
    }
}

/// The three `SupportLayer` members `GCode::needs_retraction` reads, snapshotted
/// for the layer being emitted. Upstream reaches them through `m_layer` and a
/// `dynamic_cast`; this port has no layer back pointer, so the driver fills this
/// in when it sets the layer and clears it when it leaves.
#[derive(Clone, Debug)]
struct SupportIslands {
    /// `SupportLayer::support_islands`.
    support_islands: crate::expolygon::ExPolygons,
    /// `SupportLayer::base_areas`, read only for a tree support.
    base_areas: crate::expolygon::ExPolygons,
    /// `support_layer->support_type == stInnerTree`.
    is_inner_tree: bool,
}

/// `GCode::LayerToPrint`: the object and support extrusions of one `PrintObject`
/// at one `print_z`. Indices instead of pointers, since layers are owned by
/// their `PrintObject`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LayerToPrint {
    pub object_idx: usize,
    /// Index into `PrintObject::layers()`.
    pub object_layer: Option<usize>,
    /// Index into `PrintObject::support_layers()`.
    pub support_layer: Option<usize>,
}

impl LayerToPrint {
    /// `LayerToPrint::print_z()`: the mean of whichever of the two layers exist.
    pub fn print_z(&self, print: &Print) -> f64 {
        let obj = &print.objects()[self.object_idx];
        let mut sum = 0.;
        let mut count = 0;
        if let Some(i) = self.object_layer {
            sum += obj.layers()[i].print_z;
            count += 1;
        }
        if let Some(i) = self.support_layer {
            sum += obj.support_layers()[i].layer.print_z;
            count += 1;
        }
        if count == 0 {
            0.
        } else {
            sum / f64::from(count)
        }
    }
}

/// `GCode::collect_layers_to_print(const PrintObject&)`.
///
/// Upstream additionally detects and warns about a support layer that is not
/// printable because it is too close to the object layer below
/// (`gap_over_supports` / `EPSILON` juggling); that diagnostic is not ported,
/// the layer pairing itself is.
pub fn collect_layers_to_print_object(print: &Print, object_idx: usize) -> Vec<LayerToPrint> {
    let object = &print.objects()[object_idx];
    let mut out: Vec<LayerToPrint> =
        Vec::with_capacity(object.layers().len() + object.support_layers().len());
    let mut i = 0usize;
    let mut j = 0usize;
    let layers = object.layers();
    let support_layers = object.support_layers();
    while i < layers.len() || j < support_layers.len() {
        let object_z = (i < layers.len()).then(|| layers[i].print_z);
        let support_z = (j < support_layers.len()).then(|| support_layers[j].layer.print_z);
        let (obj, sup) = match (object_z, support_z) {
            (Some(oz), Some(sz)) => {
                if (oz - sz).abs() < EPSILON {
                    let r = (Some(i), Some(j));
                    i += 1;
                    j += 1;
                    r
                } else if oz < sz {
                    let r = (Some(i), None);
                    i += 1;
                    r
                } else {
                    let r = (None, Some(j));
                    j += 1;
                    r
                }
            }
            (Some(_), None) => {
                let r = (Some(i), None);
                i += 1;
                r
            }
            (None, Some(_)) => {
                let r = (None, Some(j));
                j += 1;
                r
            }
            (None, None) => unreachable!(),
        };
        out.push(LayerToPrint {
            object_idx,
            object_layer: obj,
            support_layer: sup,
        });
    }
    out
}

/// `GCode::collect_layers_to_print(const Print&)`: every object's layers merged
/// and grouped by `print_z`, with `EPSILON` slack, in increasing Z order.
pub fn collect_layers_to_print(print: &Print) -> Vec<(f64, Vec<LayerToPrint>)> {
    let mut all: Vec<(f64, LayerToPrint)> = Vec::new();
    for object_idx in 0..print.objects().len() {
        for l in collect_layers_to_print_object(print, object_idx) {
            all.push((l.print_z(print), l));
        }
    }
    all.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));

    let mut out: Vec<(f64, Vec<LayerToPrint>)> = Vec::new();
    for (z, l) in all {
        match out.last_mut() {
            Some((last_z, group)) if (z - *last_z).abs() < EPSILON => group.push(l),
            _ => out.push((z, vec![l])),
        }
    }
    out
}

// ---------------------------------------------------------------------------
// GCodeGenerator
// ---------------------------------------------------------------------------

/// `class GCode`, renamed to avoid colliding with the module name.
pub struct GCodeGenerator {
    /// `GCode::m_writer`.
    pub writer: GCodeWriter,
    /// `GCode::m_config`.
    pub config: FullPrintConfig,
    /// `GCode::m_placeholder_parser_integration.parser`.
    pub placeholder_parser: PlaceholderParser,
    /// `GCode::m_placeholder_parser_integration.failed_templates`.
    placeholder_parser_failures: Vec<(String, String)>,

    /// `GCode::m_origin`: the current instance's shift, in unscaled coordinates.
    origin: Vec2d,
    /// `GCode::m_last_pos` / `m_last_pos_defined`.
    last_pos: Point,
    last_pos_defined: bool,

    /// `GCode::m_layer_count`.
    layer_count: u32,
    /// `GCode::m_layer_index`. `-1` before the first layer.
    layer_index: i32,
    /// `GCode::m_layer->id()`, i.e. `GCode::layer_id()`, and at the same time
    /// upstream's `m_layer != nullptr` test. `None` outside a layer.
    ///
    /// This is *not* [`Self::layer_index`]: `layer_index` counts the print's
    /// layer groups, while `Layer::id()` is the object's own layer index and
    /// includes the raft. The scarf seam is gated on `layer_id() > 0` — never a
    /// scarf on the bottom layer — and `wipe_on_loops` on `m_layer != NULL`.
    layer_id: Option<i32>,
    /// `GCode::m_nominal_z`.
    nominal_z: f64,
    /// `GCode::m_last_layer_z`.
    last_layer_z: f32,
    /// `GCode::m_max_layer_z`: the highest `print_z` reached so far, which the
    /// custom G-code templates read as `max_layer_z`.
    max_layer_z: f32,
    /// `GCode::m_last_height`.
    last_layer_height: f32,
    /// `GCode::m_need_change_layer_lift_z`.
    ///
    /// [`Self::change_layer`] writes the new Z straight into the writer's
    /// tracked position, exactly as upstream does, so that
    /// `GCodeWriter::will_move_z` reports "no move needed" and the Z change is
    /// *folded into the first travel of the layer* rather than emitted as a
    /// standalone `G1 Z`. This flag is what makes that travel happen: it forces
    /// `travel_to_xyz`'s `force_z`, and it makes [`Self::_extrude`] travel even
    /// when the nozzle already stands on the path's first point.
    need_change_layer_lift_z: bool,

    /// `GCode::m_enable_loop_clipping`.
    pub enable_loop_clipping: bool,
    /// `GCode::m_enable_cooling_markers`.
    pub enable_cooling_markers: bool,
    /// `GCode::m_enable_extrusion_role_markers`.
    pub enable_extrusion_role_markers: bool,
    /// `GCode::m_last_extrusion_role`.
    last_extrusion_role: ExtrusionRole,
    /// `GCode::m_last_notgapfill_extrusion_role`: the role of the last path
    /// emitted that was not a gap fill. `retract_lift_enforce` reads it.
    last_notgapfill_extrusion_role: ExtrusionRole,
    /// `GCode::m_last_processor_extrusion_role`.
    last_processor_extrusion_role: ExtrusionRole,
    /// `GCode::m_last_width` / `m_last_height`.
    last_width: f32,
    last_height: f32,
    /// `GCode::m_brim_done`.
    brim_done: bool,
    /// `GCode::m_objsWithBrim` / `m_objSupportsWithBrim`: the objects whose
    /// (support) brim is still to be laid, by `PrintObject::id()`.
    objs_with_brim: std::collections::BTreeSet<crate::model::ObjectId>,
    obj_supports_with_brim: std::collections::BTreeSet<crate::model::ObjectId>,
    /// `GCode::m_last_obj_copy`: the object and instance shift last printed.
    last_obj_copy: Option<(usize, Point)>,
    /// `tool_ordering.get_most_used_extruder()`, the `most_used_extruder`
    /// argument `process_layers` hands every `process_layer`.
    most_used_extruder: usize,
    /// `GCode::m_skirt_done`: the `print_z` of every layer the skirt has been
    /// laid at, in order.
    skirt_done: Vec<f64>,
    /// `GCode::m_small_area_infill_flow_compensator`: built by the export when
    /// `small_area_infill_flow_compensation_model` is not empty.
    small_area_infill_flow_compensator:
        Option<crate::gcode::small_area_infill_flow_compensator::SmallAreaInfillFlowCompensator>,
    /// `GCode::m_extrusion_quality_estimator`: the variable-speed overhang pass.
    extrusion_quality_estimator: crate::gcode::extrusion_processor::ExtrusionQualityEstimator,
    /// `GCode::m_is_role_based_fan_on`, indexed by [`ExtrusionRole`]. The fan
    /// markers are edge-triggered: a `;_*_FAN_START` is emitted only when the
    /// role's flag is false, and the matching `;_*_FAN_END` only when it is
    /// true, so a run of overhang points produces one pair, not one per point.
    is_role_based_fan_on: [bool; crate::extrusion_role::EXTRUSION_ROLE_COUNT],
    /// `GCode::m_second_layer_things_done`.
    second_layer_things_done: bool,
    /// `GCodeWriter::is_bbl_printers()`, cached for the reserved-tag table.
    is_bbl_printer: bool,
    /// `GCode::wipe_tower_type()` (GCode.cpp:1986-1991), cached from the print.
    /// Upstream answers `Type2` when it has no print to ask, which is this
    /// field's initial value.
    wipe_tower_type: WipeTowerType,
    /// `GCode::m_wipe.path`, kept here because [`crate::gcode::wipe`] holds no
    /// back pointer into the generator.
    pub wipe: crate::gcode::wipe::Wipe,
    /// `GCode::m_seam_placer`.
    pub seam_placer: crate::gcode::seam_placer::SeamPlacer,
    /// `SeamPlacer::place_seam`'s `const Layer *layer` argument, resolved once
    /// per layer in [`GCodeGenerator::process_layer`]. `None` outside a layer, or
    /// on a support layer, where upstream asserts `place_seam` is never called.
    seam_layer_ctx: Option<crate::gcode::seam_placer::SeamLayerContext>,
    /// `GCode::m_avoid_crossing_perimeters`.
    pub avoid_crossing_perimeters: crate::gcode::avoid_crossing_perimeters::AvoidCrossingPerimeters,
    /// Whether [`crate::gcode::avoid_crossing_perimeters::AvoidCrossingPerimeters::init_layer`]
    /// has run for the layer being emitted.
    avoid_crossing_layer_ready: bool,
    /// `GCode::m_retract_when_crossing_perimeters`.
    retract_when_crossing_perimeters:
        crate::gcode::retract_when_crossing_perimeters::RetractWhenCrossingPerimeters,
    /// Stands in for upstream's `dynamic_cast<const SupportLayer*>(m_layer)` in
    /// `needs_retraction`. `m_layer` is the object layer where there is one and
    /// the support layer only otherwise, so the cast succeeds on a support-only
    /// layer and *fails* on a layer that carries both -- which is why this is
    /// `None` whenever `LayerToPrint::object_layer` is set, rather than whenever
    /// there is no support.
    support_layer_islands: Option<SupportIslands>,

    /// The `Print::layers_sorted_for_object(print_z - 0.4, print_z)` snapshot
    /// `needs_retraction`'s `is_through_overhang` reads, refreshed by
    /// [`Self::process_layer`] (upstream reads `m_curr_print` and
    /// `m_layer->print_z` live).
    overhangs_for_lift: crate::print_object::overhangs_for_lift::OverhangsForLift,

    /// `GCode::m_spiral_vase`. Constructed by [`Self::export_to_string`] when
    /// `spiral_mode` is set, exactly as `_do_export` does; `None` is upstream's
    /// null `unique_ptr`, which is what switches the filter off.
    spiral_vase: Option<crate::gcode::spiral_vase::SpiralVase>,
    /// `GCode::m_pressure_equalizer`. Constructed by [`Self::export_to_string`]
    /// when `max_volumetric_extrusion_rate_slope > 0`, at the same point
    /// upstream constructs it in `_do_export`.
    pressure_equalizer: Option<crate::gcode::pressure_equalizer::PressureEqualizer>,
    /// `GCode::m_cooling_buffer`. Constructed unconditionally by
    /// [`Self::export_to_string`], as upstream's `_do_export` does: it is the
    /// stage that consumes the `;_EXTRUDE_SET_SPEED` / `;_EXTRUDE_END` cooling
    /// markers again, so it must run whenever they are emitted.
    cooling_buffer: Option<crate::gcode::cooling_buffer::CoolingBuffer>,
    /// `GCode::m_fan_mover`. Constructed lazily on the first layer that reaches
    /// the fan-mover filter, as upstream's pipeline lambda does.
    fan_mover: Option<crate::gcode::fan_mover::FanMover>,
    /// **No upstream counterpart.** Whether [`Self::do_export`] may run the
    /// user's `post_process` scripts, which spawn processes. Off by default: a
    /// slicing library must not execute arbitrary programs as a side effect of
    /// being called. See [`crate::gcode::post_processor`].
    pub allow_post_process_scripts: bool,
    /// `GCode::m_toolchange_count`.
    toolchange_count: u32,
    /// `GCode::m_start_gcode_filament`: the filament the machine start G-code
    /// leaves loaded (its last `T<n>`), or -1; `set_extruder` flushes from it.
    start_gcode_filament: i32,
    /// `GCode::m_wipe_tower`.
    wipe_tower: Option<wipe_tower_integration::WipeTowerIntegration>,
    /// The file statics `travel_point_1..3` (GCode.cpp:94-96), filled by
    /// `get_path_of_change_filament` on a multi-extruder export.
    travel_points: [Vec2d; 3],
}

impl Default for GCodeGenerator {
    fn default() -> Self {
        Self::new()
    }
}

impl GCodeGenerator {
    /// `GCode::GCode()`.
    pub fn new() -> Self {
        Self {
            writer: GCodeWriter::new(),
            config: FullPrintConfig::defaults(),
            placeholder_parser: PlaceholderParser::new(None),
            placeholder_parser_failures: Vec::new(),
            origin: Vec2d::zero(),
            last_pos: Point::new(0, 0),
            last_pos_defined: false,
            layer_count: 0,
            layer_index: -1,
            layer_id: None,
            nominal_z: 0.,
            last_layer_z: 0.0,
            max_layer_z: 0.0,
            last_layer_height: 0.0,
            need_change_layer_lift_z: false,
            enable_loop_clipping: true,
            enable_cooling_markers: false,
            enable_extrusion_role_markers: false,
            last_extrusion_role: ExtrusionRole::None,
            last_notgapfill_extrusion_role: ExtrusionRole::None,
            last_processor_extrusion_role: ExtrusionRole::None,
            last_width: 0.0,
            last_height: 0.0,
            brim_done: false,
            objs_with_brim: std::collections::BTreeSet::new(),
            obj_supports_with_brim: std::collections::BTreeSet::new(),
            last_obj_copy: None,
            most_used_extruder: 0,
            skirt_done: Vec::new(),
            small_area_infill_flow_compensator: None,
            extrusion_quality_estimator: crate::gcode::extrusion_processor::ExtrusionQualityEstimator::new(),
            is_role_based_fan_on: [false; crate::extrusion_role::EXTRUSION_ROLE_COUNT],
            second_layer_things_done: false,
            is_bbl_printer: false,
            wipe_tower_type: WipeTowerType::Type2,
            wipe: crate::gcode::wipe::Wipe::default(),
            seam_placer: crate::gcode::seam_placer::SeamPlacer::new(),
            seam_layer_ctx: None,
            avoid_crossing_perimeters: crate::gcode::avoid_crossing_perimeters::AvoidCrossingPerimeters::new(
            ),
            avoid_crossing_layer_ready: false,
            retract_when_crossing_perimeters: Default::default(),
            support_layer_islands: None,
            overhangs_for_lift: Default::default(),
            spiral_vase: None,
            pressure_equalizer: None,
            cooling_buffer: None,
            fan_mover: None,
            allow_post_process_scripts: false,
            toolchange_count: 0,
            start_gcode_filament: -1,
            wipe_tower: None,
            travel_points: [Vec2d::zero(); 3],
        }
    }

    /// The post-processing filter chain of upstream's `process_layers`
    /// pipeline, applied to one `LayerResult`:
    ///
    /// `generator -> [spiral_vase] -> [pressure_equalizer] -> cooling -> fan_mover -> output`
    ///
    /// The spiral vase filter is conditional upstream (`if (m_spiral_vase)`,
    /// i.e. only in spiral mode) and takes the per-layer `spiral_vase_enable`
    /// flag [`Self::process_layer`] computes.
    ///
    /// The cooling buffer is *not* optional: it is the stage that consumes the
    /// `;_EXTRUDE_SET_SPEED` / `;_EXTRUDE_END` markers
    /// [`Self::enable_cooling_markers`] emits, so leaving it out would leak them
    /// into the G-code.
    fn post_process_layer(&mut self, layer: LayerResult) -> String {
        // -- spiral vase ---------------------------------------------------
        let layer = match self.spiral_vase.as_mut() {
            Some(sv) if !layer.nop_layer_result => {
                sv.enable(layer.spiral_vase_enable);
                // `bool last_layer = in.layer_id == layers_to_print.size() - 1;`
                let last_layer = layer.layer_id + 1 == self.layer_count as usize;
                LayerResult {
                    gcode: sv.process_layer(&layer.gcode, last_layer),
                    ..layer
                }
            }
            _ => layer,
        };

        // -- pressure equalizer -------------------------------------------
        // Buffers one layer: what comes back is the *previous* layer, and the
        // first call returns a NOP.
        let layer = match self.pressure_equalizer.as_mut() {
            Some(pe) => pe.process_layer(layer),
            None => layer,
        };
        if layer.nop_layer_result {
            // Upstream's cooling filter forwards `in.gcode` unchanged for a NOP
            // layer result, and a NOP result carries no G-code.
            return String::new();
        }

        // -- cooling buffer ------------------------------------------------
        let gcode = match self.cooling_buffer.as_mut() {
            Some(cb) => cb.process_layer(&layer.gcode, layer.layer_id, layer.cooling_buffer_flush),
            None => layer.gcode,
        };

        // -- fan mover -----------------------------------------------------
        self.fan_move_gcode(&gcode)
    }

    /// The `fan_mover` filter of upstream's pipeline.
    fn fan_move_gcode(&mut self, gcode: &str) -> String {
        if self.config.fan_speedup_time() != 0. || self.config.fan_kickstart() > 0. {
            if self.fan_mover.is_none() {
                self.fan_mover = Some(crate::gcode::fan_mover::FanMover::new(
                    &self.writer,
                    self.config.fan_speedup_time().abs() as f32,
                    self.config.fan_speedup_time() > 0.,
                    self.config.use_relative_e_distances(),
                    self.config.fan_speedup_overhangs(),
                    self.config.fan_kickstart() as f32,
                ));
            }
            // Flush: this is a whole layer.
            return self
                .fan_mover
                .as_mut()
                .expect("just constructed")
                .process_gcode(gcode, true);
        }
        gcode.to_string()
    }

    /// `GCodeProcessor::reserved_tag(tag)`.
    fn reserved_tag(&self, tag: ETags) -> &'static str {
        if self.is_bbl_printer {
            RESERVED_TAGS[tag as usize]
        } else {
            RESERVED_TAGS_COMPATIBLE[tag as usize]
        }
    }

    /// `GCode::origin()`.
    pub fn origin(&self) -> Vec2d {
        self.origin
    }

    /// `GCode::set_origin(pointf)`: when the origin moves right, `last_pos`
    /// moves left, and the stored wipe path moves with it.
    pub fn set_origin(&mut self, pointf: Vec2d) {
        let translate = Point::new(scaled(self.origin.x - pointf.x), scaled(self.origin.y - pointf.y));
        self.last_pos += translate;
        self.wipe.path.translate(translate);
        self.origin = pointf;
    }

    /// `GCode::last_pos()`.
    pub fn last_pos(&self) -> Point {
        self.last_pos
    }

    /// `GCode::set_last_pos(pos)`.
    pub fn set_last_pos(&mut self, pos: Point) {
        self.last_pos = pos;
        self.last_pos_defined = true;
    }

    /// `GCode::last_pos_defined()`.
    pub fn last_pos_defined(&self) -> bool {
        self.last_pos_defined
    }

    /// `GCode::layer_count()`.
    pub fn layer_count(&self) -> u32 {
        self.layer_count
    }

    /// `GCode::set_layer_count(value)`.
    pub fn set_layer_count(&mut self, value: u32) {
        self.layer_count = value;
    }

    /// `GCode::on_first_layer()`: `m_layer != nullptr && m_layer->id() == 0`.
    ///
    /// `layer_index` is `-1` until `change_layer` runs, which is this port's
    /// stand-in for upstream's null `m_layer` -- so the test is `== 0`, not
    /// `<= 0`. The distinction only shows outside a layer (unit tests calling
    /// `_extrude` directly), but it decides whether `initial_layer_speed` and
    /// `initial_layer_acceleration` override the role values there.
    pub fn on_first_layer(&self) -> bool {
        self.layer_index == 0
    }

    /// `EXTRUDER_CONFIG(extruder_offset)`: the active extruder's offset.
    ///
    /// Upstream dereferences `m_writer.filament()` unguarded; before an extruder
    /// is set this port reads extruder 0. `ConfigOptionPoints::get_at` falls back
    /// to the first value past the end.
    fn extruder_offset(&self) -> Vec2d {
        let offsets = self.config.extruder_offset();
        let eid = self
            .writer
            .filament()
            .map(|f| f.extruder_id() as usize)
            .unwrap_or(0);
        match offsets.get(eid).or_else(|| offsets.first()) {
            Some(o) => *o,
            None => Vec2d::new(0., 0.),
        }
    }

    /// `GCode::point_to_gcode(point)`: `unscale(point) + m_origin -
    /// extruder_offset` (GCode.cpp:7419-7423).
    ///
    /// The offset is not zero on a single-extruder machine: every BBL printer
    /// profile in the fixtures carries `extruder_offset = 0x2`, which is why
    /// OrcaSlicer's P1S G-code sits 2 mm lower in Y than the plate position it
    /// arranged the object at. Pinned by
    /// `tests::point_to_gcode_subtracts_the_extruder_offset`.
    pub fn point_to_gcode(&self, point: Point) -> Vec2d {
        let eo = self.extruder_offset();
        Vec2d::new(
            unscale(point.x) + self.origin.x - eo.x,
            unscale(point.y) + self.origin.y - eo.y,
        )
    }

    /// `GCode::point_to_gcode_quantized(point)`.
    pub fn point_to_gcode_quantized(&self, point: Point) -> Vec2d {
        let p = self.point_to_gcode(point);
        Vec2d::new(quantize_xyzf(p.x), quantize_xyzf(p.y))
    }

    /// `GCode::gcode_to_point(point)`.
    pub fn gcode_to_point(&self, point: Vec2d) -> Point {
        let mut pt = Vec2d::new(point.x - self.origin.x, point.y - self.origin.y);
        // "This function may be called at the very start from toolchange G-code
        // when the extruder is not assigned yet." (GCode.cpp:7429)
        if self.writer.filament().is_some() {
            let eo = self.extruder_offset();
            pt = Vec2d::new(pt.x + eo.x, pt.y + eo.y);
        }
        Point::new_scale(pt.x, pt.y)
    }

    /// `GCode::apply_print_config(print_config)`.
    pub fn apply_print_config(&mut self, print_config: &PrintConfig) {
        self.writer.apply_print_config(print_config);
        let _ = self.config.apply(&**print_config, true);
        self.is_bbl_printer = self.writer.is_bbl_printers();
    }

    /// `GCodeWriter::set_is_bbl_machine(bval)` plus the generator's own copy of
    /// the flag, which selects between the two reserved-tag tables. Both halves
    /// of the port key off it, so it has to be set before any tag is emitted.
    pub fn set_is_bbl_printer(&mut self, v: bool) {
        self.writer.set_is_bbl_machine(v);
        self.is_bbl_printer = v;
    }

    /// The comment body (without the leading `;`) that marks a layer change in
    /// the emitted G-code.
    pub fn layer_change_tag(&self) -> &'static str {
        self.reserved_tag(ETags::LayerChange)
    }

    /// `GCode::m_toolchange_count`: tool changes emitted so far.
    pub fn toolchange_count(&self) -> u32 {
        self.toolchange_count
    }

    /// The five `placeholder_parser().set(...)` calls that follow every tool
    /// change (GCode.cpp:994-998, 7318-7322).
    fn set_current_filament_placeholders(&mut self, new_filament_id: u32) {
        let id = new_filament_id as usize;
        let pp = &mut self.placeholder_parser;
        pp.set_int("current_extruder", new_filament_id as i32);
        pp.set_float(
            "retraction_distance_when_cut",
            get_at_f64(self.config.retraction_distances_when_cut(), id),
        );
        pp.set_bool(
            "long_retraction_when_cut",
            get_at_b(self.config.long_retractions_when_cut(), id),
        );
        pp.set_float(
            "retraction_distance_when_ec",
            get_at_f64(self.config.retraction_distances_when_ec(), id),
        );
        pp.set_bool(
            "long_retraction_when_ec",
            get_at_b(self.config.long_retractions_when_ec(), id),
        );
    }

    /// `GCode::get_extruder_id(filament_id)`.
    fn get_extruder_id(&self, filament_id: u32) -> usize {
        let map = self.config.filament_map();
        if (filament_id as usize) < map.len() {
            return (get_at_i32(map, filament_id as usize) - 1).max(0) as usize;
        }
        0
    }

    /// `GCode::set_extruders(extruder_ids)`.
    pub fn set_extruders(&mut self, extruder_ids: &[u32]) {
        self.writer.set_extruders(extruder_ids.to_vec());
        // enable wipe path generation if any extruder has wipe enabled
        self.wipe.enable = false;
        let wipe = self.config.wipe();
        for &id in extruder_ids {
            if !wipe.is_empty() && wipe[(id as usize).min(wipe.len() - 1)] != 0 {
                self.wipe.enable = true;
                break;
            }
        }
    }

    /// `GCode::placeholder_parser_process(name, templ, current_filament_id, config_override)`.
    ///
    /// Errors are collected instead of aborting the export, exactly as upstream
    /// does; [`Self::check_placeholder_parser_failed`] reports them afterwards.
    pub fn placeholder_parser_process(
        &mut self,
        name: &str,
        templ: &str,
        current_filament_id: u32,
    ) -> String {
        self.placeholder_parser_process_over(name, templ, current_filament_id, None)
    }

    /// `GCode::placeholder_parser_process(name, templ, current_filament_id,
    /// config_override)`: the full overload, with the per-call `DynamicConfig`
    /// upstream builds for the per-layer variables (`layer_num`, `layer_z`,
    /// `max_layer_z`, ...).
    pub fn placeholder_parser_process_over(
        &mut self,
        name: &str,
        templ: &str,
        current_filament_id: u32,
        config_override: Option<&DynamicConfig>,
    ) -> String {
        match self
            .placeholder_parser
            .process(templ, current_filament_id, config_override, None, None)
        {
            Ok(s) => s,
            Err(e) => {
                self.placeholder_parser_failures
                    .push((name.to_string(), e.message.clone()));
                // Insert the error message into the G-code, as upstream does.
                format!("; Failed processing the custom G-code template {name}\n")
            }
        }
    }

    /// `GCode::_print_first_layer_bed_temperature(file, print, gcode,
    /// first_printing_extruder_id, wait)` (GCode.cpp:3887-3913).
    ///
    /// Returns the `M140`/`M190` to write, which is empty when `gcode` -- the
    /// *rendered* `machine_start_gcode` -- already sets the bed itself. The
    /// writer's cached bed temperature is updated regardless, so a later
    /// `set_bed_temperature` with the same value is correctly suppressed.
    ///
    /// `get_highest_bed_temperature(true, print)` walks
    /// `print.get_slice_used_filaments(true)`, which this port does not carry;
    /// the writer's extruder list is the stand-in
    /// [`Self::set_placeholder_parser_variables`] already uses for the same
    /// figure. The `#if 0` block that would have adopted the temperature parsed
    /// out of the custom G-code is disabled upstream and not reproduced.
    fn print_first_layer_bed_temperature(
        &mut self,
        print: &Print,
        gcode: &str,
        first_printing_extruder_id: u32,
        wait: bool,
    ) -> String {
        let bed_key = self.config.curr_bed_type().bed_temp_1st_layer_key();
        let bed_temps = match self.config.option(bed_key) {
            Some(ConfigOption::Ints { values, .. }) => values.clone(),
            _ => Vec::new(),
        };
        let bed_temp = match self.config.bed_temperature_formula() {
            crate::print_config::BedTempFormula::HighestTemp => self
                .writer
                .extruders()
                .iter()
                .fold(0, |acc, e| acc.max(get_at_i32(&bed_temps, e.id() as usize))),
            _ => get_at_i32(&bed_temps, first_printing_extruder_id as usize),
        };
        let _ = print;

        let (temp_set_by_gcode, _temp_by_gcode) = custom_gcode_sets_temperature(gcode, 140, 190, false);
        // "Always call m_writer.set_bed_temperature() so it will set the
        // internal 'current' state of the bed temp as if the custom start G-code
        // emited these."
        let set_temp_gcode = self.writer.set_bed_temperature(bed_temp, wait);
        if temp_set_by_gcode {
            String::new()
        } else {
            set_temp_gcode
        }
    }

    /// `GCode::_print_first_layer_extruder_temperatures(file, print, gcode,
    /// first_printing_extruder_id, wait)` (GCode.cpp:3920-3952).
    ///
    /// "Write 1st layer extruder temperatures into the G-code. Only do that if
    /// the start G-code does not already contain any M-code controlling an
    /// extruder temperature."
    ///
    /// The first arm throws its G-code away -- upstream keeps the call only to
    /// prime `GCodeWriter`'s cached temperature, and this port's
    /// [`crate::gcode::gcode_writer::GCodeWriter::set_temperature`] takes
    /// `&self` and has no cache, so it is inert here and kept for the shape. The
    /// `else` arm is the one that matters: it emits the first layer's
    /// `M104`/`M109` for a profile whose `machine_start_gcode` sets no nozzle
    /// temperature itself, which until now this port never did at all.
    ///
    /// `m_ooze_prevention.enable` is `ooze_prevention && !single_extruder_multi_material`
    /// (GCode.cpp:2242); this arm already is the non-SEMM one, so the guard
    /// reduces to `ooze_prevention`.
    fn print_first_layer_extruder_temperatures(
        &mut self,
        print: &Print,
        gcode: &str,
        first_printing_extruder_id: u32,
        wait: bool,
    ) -> String {
        let include_g10 = self.config.gcode_flavor() == GCodeFlavor::RepRapFirmware;
        let (set_by_gcode, temp_by_gcode) = custom_gcode_sets_temperature(gcode, 104, 109, include_g10);
        let initial_temps = print.config().nozzle_temperature_initial_layer();
        let mut out = String::new();

        if set_by_gcode {
            // "Set the extruder temperature at m_writer, but throw away the
            // generated G-code as it will be written with the custom G-code."
            let mut temp = get_at_i32(initial_temps, first_printing_extruder_id as usize);
            if (0..1000).contains(&temp_by_gcode) {
                temp = temp_by_gcode;
            }
            let _ = self
                .writer
                .set_temperature(temp.max(0) as u32, wait, first_printing_extruder_id as i32);
        } else if print.config().single_extruder_multi_material() {
            // "Set temperature of the first printing extruder only."
            let temp = get_at_i32(initial_temps, first_printing_extruder_id as usize);
            if temp > 0 {
                out.push_str(&self.writer.set_temperature(
                    temp as u32,
                    wait,
                    first_printing_extruder_id as i32,
                ));
            }
        } else {
            // "Set temperatures of all the printing extruders."
            for tool_id in print.extruders(false) {
                let mut temp = get_at_i32(initial_temps, tool_id as usize);
                if print.config().ooze_prevention() && tool_id != first_printing_extruder_id {
                    let idle = get_at_i32(print.config().idle_temperature(), tool_id as usize);
                    if idle == 0 {
                        temp += print.config().standby_temperature_delta();
                    } else {
                        temp = idle;
                    }
                }
                if temp > 0 {
                    out.push_str(&self.writer.set_temperature(temp as u32, wait, tool_id as i32));
                }
            }
        }
        out
    }

    /// `GCode::check_placeholder_parser_failed()`.
    pub fn check_placeholder_parser_failed(&self) -> Result<(), SlicingError> {
        if self.placeholder_parser_failures.is_empty() {
            return Ok(());
        }
        let mut msg = String::from("Failed to process the custom G-code template ");
        for (i, (name, err)) in self.placeholder_parser_failures.iter().enumerate() {
            if i > 0 {
                msg.push_str(",\nand ");
            }
            let _ = write!(msg, "{name}\n{err}");
        }
        Err(SlicingError::Runtime(msg))
    }

    /// `GCode::preamble()`.
    pub fn preamble(&mut self) -> String {
        let gcode = self.writer.preamble();
        //  Perform a *silent* move to z_offset: we need this to initialise the Z
        //  position of the writer so that any initial lift taking place before
        //  the first layer change raises the extruder from the correct initial Z
        //  instead of 0.
        let z_offset = self.config.z_offset();
        self.writer.travel_to_z(z_offset, "", false);
        gcode
    }

    /// `GCode::change_layer(print_z)`.
    ///
    /// **Preserved quirk.** The tail of this function writes the new Z into the
    /// writer's tracked position *without emitting any motion*
    /// (`m_writer.get_position().z() = z`). That is deliberate upstream: it
    /// makes `GCodeWriter::will_move_z` answer "already there", so the layer's
    /// Z change is folded into the first travel move of the layer
    /// (`G1 X.. Y.. Z.. F..`) instead of costing a separate `G1 Z`. The travel
    /// only happens because [`Self::need_change_layer_lift_z`] is raised here
    /// and forces `travel_to_xyz`'s `force_z`; drop that flag and the export
    /// silently emits no Z motion at all. Pinned by
    /// `tests::z_ladder_rises_once_per_layer`.
    pub fn change_layer(&mut self, print_z: f64) -> String {
        let mut gcode = String::new();
        if self.layer_count > 0 {
            // Increment a progress bar indicator.
            self.layer_index += 1;
            gcode.push_str(&self.writer.update_progress(
                self.layer_index.max(0) as u32,
                self.layer_count,
                false,
            ));
        }
        let z = print_z + self.config.z_offset();
        if self.retract_when_changing_layer() && self.writer.will_move_z(z) {
            // BBS: force a SpiralLift when changing layer if the lift type is auto.
            let lift_type = self.layer_change_lift_type();
            gcode.push_str(&self.retract(false, false, lift_type, false, ExtrusionRole::None));
        }
        self.writer.add_object_change_labels(&mut gcode);
        // "BBS: force to normal lift immediately in spiral vase mode". This is
        // also the Z move [`crate::gcode::spiral_vase`] reads the layer's base
        // Z off: without it the filter takes the retraction's *hopped* Z for
        // the layer's own and every ramp sits one z-hop too high.
        if self.spiral_vase.is_some() {
            let comment = format!("move to next layer ({})", self.layer_index);
            gcode.push_str(&self.writer.travel_to_z(z, &comment, false));
        }
        self.need_change_layer_lift_z = true;
        self.nominal_z = z;
        let mut pos = self.writer.get_position();
        pos.z = z;
        self.writer.set_position(pos);
        // Upstream deliberately does *not* reset the wipe path here (BBS: "don't
        // forget the wiping path, to reduce stringing").
        gcode
    }

    /// `FILAMENT_CONFIG(retract_when_changing_layer)` for the current filament.
    fn retract_when_changing_layer(&self) -> bool {
        let v = self.config.retract_when_changing_layer();
        let id = self.writer.filament().map(|f| f.id() as usize).unwrap_or(0);
        !v.is_empty() && v[id.min(v.len() - 1)] != 0
    }

    /// `ZHopType(FILAMENT_CONFIG(z_hop_types))` for the current filament, as the
    /// raw enum value: `0 = zhtAuto`, `1 = zhtNormal`, `2 = zhtSlope`,
    /// `3 = zhtSpiral`.
    fn z_hop_type(&self) -> i32 {
        let v = self.config.z_hop_types();
        let id = self.writer.filament().map(|f| f.id() as usize).unwrap_or(0);
        if v.is_empty() {
            0
        } else {
            v[id.min(v.len() - 1)]
        }
    }

    /// `GCode::to_lift_type(ZHopType)`.
    fn to_lift_type(&self) -> LiftType {
        match self.z_hop_type() {
            1 => LiftType::NormalLift,
            2 => LiftType::LazyLift,
            3 => LiftType::SpiralLift,
            // "if no corresponding lift type, use normal lift" -- `zhtAuto`
            // included; every caller special-cases it before getting here.
            _ => LiftType::NormalLift,
        }
    }

    /// The lift type `change_layer` asks for: "BBS: force to use SpiralLift when
    /// change layer if lift type is auto" (GCode.cpp:5211).
    fn layer_change_lift_type(&self) -> LiftType {
        if self.z_hop_type() == 0 {
            LiftType::SpiralLift
        } else {
            self.to_lift_type()
        }
    }

    /// The lift type `needs_retraction` picks for a travel (GCode.cpp:6950-6969
    /// and 7000-7005): under `zhtAuto`,
    /// `is_through_overhang(clipped_travel) ? SpiralLift : LazyLift`.
    ///
    /// `clipped_travel` is the travel's first segment, cut to the horizontal run
    /// a `z_hop` climb at `travel_slope` needs (`max_z_hop / tan(travel_slope)`),
    /// translated into plate coordinates by `m_origin - xy_offset`. The overhangs
    /// are those `PrintObject::detect_overhangs_for_lift` found in the 0.4 mm
    /// below this layer, of any object.
    fn retraction_lift_type(&self, travel: &Polyline) -> LiftType {
        if self.z_hop_type() == 0 {
            // `float max_z_hop = 0.f; for (...) max_z_hop = std::max(max_z_hop, (float)z_hop.get_at(i));`
            let max_z_hop = self.config.z_hop().iter().fold(0f32, |acc, &z| acc.max(z as f32));
            let travel_slope = self.writer.filament().map(|f| f.travel_slope()).unwrap_or(0.);
            // `float travel_len_thresh = scale_(max_z_hop / tan(travel_slope));`
            let travel_len_thresh = scale_(f64::from(max_z_hop) / travel_slope.tan()) as f32;
            // `clipped_travel.append(Polyline(travel.points[0], travel.points[1]));`
            let mut clipped_travel = Polyline::from_two_points(travel.points[0], travel.points[1]);
            let len = clipped_travel.length();
            if len > f64::from(travel_len_thresh) {
                let front = clipped_travel.points[0];
                let back = clipped_travel.points[1];
                let r = f64::from(travel_len_thresh) / len;
                // `Point operator*(const Point&, double)` truncates.
                let d = back - front;
                clipped_travel.points[1] = front
                    + Point::new(
                        (d.x as f64 * r) as crate::libslic3r::CoordT,
                        (d.y as f64 * r) as crate::libslic3r::CoordT,
                    );
            }
            // "BBS: translate to current plate coordinate system"
            let xy_offset = self.writer.get_xy_offset();
            let shift = Point::new_scale(self.origin.x - xy_offset.x, self.origin.y - xy_offset.y);
            for p in &mut clipped_travel.points {
                *p += shift;
            }
            if self.overhangs_for_lift.is_through_overhang(&clipped_travel) {
                LiftType::SpiralLift
            } else {
                LiftType::LazyLift
            }
        } else {
            self.to_lift_type()
        }
    }

    // -- extrusion ---------------------------------------------------------

    /// `GCode::extrude_entity(entity, description, speed)`, with upstream's
    /// defaulted `region_perimeters = {}`.
    pub fn extrude_entity(
        &mut self,
        entity: &ExtrusionEntity,
        description: &str,
        speed: f64,
    ) -> Result<String, SlicingError> {
        self.extrude_entity_in_region(entity, description, speed, &[])
    }

    /// `GCode::extrude_entity(entity, description, speed, region_perimeters)`.
    /// `region_perimeters` reaches only [`Self::extrude_loop_ex`], where
    /// `wipe_before_external_loop` searches it.
    pub fn extrude_entity_in_region(
        &mut self,
        entity: &ExtrusionEntity,
        description: &str,
        speed: f64,
        region_perimeters: &[ExtrusionEntity],
    ) -> Result<String, SlicingError> {
        match entity {
            ExtrusionEntity::Path(p) => Ok(self.extrude_path(p, description, speed)),
            ExtrusionEntity::MultiPath(m) => Ok(self.extrude_multi_path(m, description, speed)),
            ExtrusionEntity::Loop(l) => {
                Ok(self.extrude_loop_ex(l, description, speed, region_perimeters, None))
            }
            ExtrusionEntity::Collection(_) => Err(SlicingError::InvalidArgument(
                "Invalid argument supplied to extrude()".to_string(),
            )),
        }
    }

    /// `GCode::extrude_path(path, description, speed)`.
    pub fn extrude_path(&mut self, path: &ExtrusionPath, description: &str, speed: f64) -> String {
        let gcode = self._extrude(path, description, speed);
        if self.wipe.enable {
            // The wipe path is the extrusion reversed, so that the nozzle walks
            // back over what it has just laid down.
            self.wipe.path = path.polyline.clone();
            self.wipe.path.reverse();
        }
        gcode
    }

    /// `GCode::extrude_multi_path(multipath, description, speed)`.
    ///
    /// Not ported: the `m_multi_flow_segment_path_*` adaptive-PA averaging that
    /// upstream computes over the whole multipath before emitting it.
    pub fn extrude_multi_path(
        &mut self,
        multipath: &ExtrusionMultiPath,
        description: &str,
        speed: f64,
    ) -> String {
        let mut gcode = String::new();
        for path in &multipath.paths {
            gcode.push_str(&self._extrude(path, description, speed));
        }
        if self.wipe.enable {
            if let Some(last) = multipath.paths.last() {
                self.wipe.path = last.polyline.clone();
                self.wipe.path.reverse();
            }
        }
        gcode
    }

    /// `GCode::extrude_loop(loop, description, speed, region_perimeters, start_point)`.
    ///
    /// Ported: seam placement through [`crate::gcode::seam_placer`], the seam
    /// split, the clipping of the loop end by `m_enable_loop_clipping`, the
    /// scarf-joint seam (`seam_slope_type` and the rest of the `seam_slope_*` /
    /// `scarf_*` family), the wipe path taken from the loop start and the
    /// `wipe_on_loops` move inwards, the small-perimeter speed
    /// (`small_perimeter_threshold` / `small_perimeter_speed`) and the "move
    /// inwards before retraction/seam" of `wipe_before_external_loop`.
    ///
    /// This is upstream's call with `region_perimeters = {}` and no
    /// `start_point`; see [`Self::extrude_loop_ex`].
    pub fn extrude_loop(&mut self, loop_: &ExtrusionLoop, description: &str, speed: f64) -> String {
        self.extrude_loop_ex(loop_, description, speed, &[], None)
    }

    /// `GCode::extrude_loop(loop, description, speed, region_perimeters, start_point)`
    /// with every parameter.
    ///
    /// `start_point` replaces the nozzle position as the point the loop is
    /// split nearest to; `generate_skirt` passes it for the first skirt loop of
    /// the first layer (`skirt_start_angle`).
    pub fn extrude_loop_ex(
        &mut self,
        loop_: &ExtrusionLoop,
        description: &str,
        speed: f64,
        region_perimeters: &[ExtrusionEntity],
        start_point: Option<Point>,
    ) -> String {
        let mut loop_ = loop_.clone();
        let is_hole =
            (loop_.loop_role() as i32 & ExtrusionLoopRole::Hole as i32) == ExtrusionLoopRole::Hole as i32;
        // "find the point of the loop that is closest to the current extruder
        // position, or, if `start_point` is specified, start the loop at the
        // point closest to it":
        // `Point last_pos = start_point ? *start_point : this->last_pos();`
        let last_pos = start_point.unwrap_or(self.last_pos);
        // `if (!m_config.spiral_mode && description == "perimeter") m_seam_placer.place_seam(...)`.
        // `spiral_mode` is not wired into this generator yet, so only the
        // description gate applies; everything else -- skirt, brim -- takes
        // upstream's `else loop.split_at(last_pos, false)`.
        // `float seam_overhang = std::numeric_limits<float>::lowest();`
        let mut seam_overhang = f32::MIN;
        let placed = if description == "perimeter" {
            match self.seam_layer_ctx {
                Some(ctx) => {
                    // Upstream returns the seam's overhang through a `float &`
                    // out-parameter; the `scarf_overhang_threshold` gate below
                    // is its only reader.
                    seam_overhang = self.seam_placer.place_seam(&ctx, &mut loop_, last_pos);
                    true
                }
                None => false,
            }
        } else {
            loop_.split_at(last_pos, false, crate::libslic3r::scaled_epsilon());
            true
        };
        if !placed {
            // A "perimeter" with no seam-placer context -- only hand-built
            // generators in tests -- keeps the loop's own first point.
            let seam = loop_.first_point();
            loop_.split_at(seam, false, crate::libslic3r::scaled_epsilon());
        }

        // Clip the path to avoid the extruder to get exactly on the first point
        // of the loop; if polyline was shorter than the clipping distance we
        // just exit.
        //
        // `seam_gap` is a `FloatOrPercent` whose default is `10%`, taken
        // *relative to the nozzle diameter* — `EXTRUDER_CONFIG(nozzle_diameter)`
        // upstream. Reading `.value` raw turned that 10% into 10 mm and clipped
        // 10 mm off the end of every loop, which is what left every perimeter
        // open at the seam. Pinned by `tests::end_to_end::every_perimeter_loop_closes`.
        let nozzle_diameter = self.nozzle_diameter();
        // Whether this loop's seam becomes a scarf joint. The whole
        // `seam_slope_*` / `scarf_*` family is decided here, in upstream's order:
        //
        // 1. `seam_slope_type`: `External` scarfs contours only, `All` scarfs
        //    holes too, `None` disables the feature.
        // 2. never in spiral-vase mode, and never on the bottom layer
        //    (`layer_id() > 0`).
        // 3. outer walls always; inner walls only with `seam_slope_inner_walls`.
        // 4. `seam_slope_conditional` then narrows it to loops that are locally
        //    smooth to within `scarf_angle_threshold` degrees, measuring over an
        //    arm of one nozzle diameter — a scarf across a sharp corner would be
        //    visible.
        // 5. still under `seam_slope_conditional`, `scarf_overhang_threshold`
        //    (a percentage of the wall's line width) drops the scarf where the
        //    seam placer put the seam over an overhang.
        //
        // Gate 5 is wired but has no discriminating test, and that is a property
        // of the seam placer rather than of this code: `place_seam` returns the
        // candidate's `unsupported_dist`, and the placer's own comparators
        // actively avoid overhanging candidates. Measured over every external
        // loop of M2 (overhang shelves), M11 and M12 (twin pillar caps), under
        // both Aligned and Random placement: 618 loops, not one with a positive
        // seam overhang. So the comparison below is always true for any positive
        // threshold on the fixture models, and only a seam forced out past the
        // layer below would exercise it.
        let seam_scarf_type = self.config.seam_slope_type();
        let mut enable_seam_slope = ((seam_scarf_type == SeamScarfType::External && !is_hole)
            || seam_scarf_type == SeamScarfType::All)
            && !self.config.spiral_mode()
            && (loop_.role() == ExtrusionRole::ExternalPerimeter
                || (loop_.role() == ExtrusionRole::Perimeter && self.config.seam_slope_inner_walls()))
            && self.layer_id.unwrap_or(-1) > 0;
        if enable_seam_slope && self.config.seam_slope_conditional() {
            enable_seam_slope = loop_.is_smooth(
                f64::from(self.config.scarf_angle_threshold()) * std::f64::consts::PI / 180.,
                nozzle_diameter,
            );
        }
        if enable_seam_slope
            && self.config.seam_slope_conditional()
            && self.config.scarf_overhang_threshold() > 0.
        {
            let line_width = if loop_.role() == ExtrusionRole::ExternalPerimeter {
                self.config.outer_wall_line_width().get_abs_value(nozzle_diameter)
            } else {
                self.config.inner_wall_line_width().get_abs_value(nozzle_diameter)
            };
            enable_seam_slope =
                f64::from(seam_overhang) < self.config.scarf_overhang_threshold() * 0.01 * line_width;
        }

        // `const double seam_gap = scale_(...)`. The scaled-integer copy is what
        // `clip_end` below wants; `ExtrusionLoopSloped` wants the `double`.
        let seam_gap_f = scale_(self.config.seam_gap().get_abs_value(nozzle_diameter));
        let seam_gap = scaled(self.config.seam_gap().get_abs_value(nozzle_diameter));
        // With a scarf the loop is *not* clipped here: the seam gap is applied
        // inside `ExtrusionLoopSloped`, to the falling ramp only.
        let clip_length = if self.enable_loop_clipping && !enable_seam_slope {
            seam_gap
        } else {
            0
        };
        let mut paths = loop_.paths.clone();
        if clip_length > 0 {
            clip_end(&mut paths, clip_length);
            if paths.is_empty() {
                return String::new();
            }
        }
        if paths.is_empty() {
            return String::new();
        }

        // "SoftFever: check loop length for small perimeter" (GCode.cpp:5313-5320).
        // `SMALL_PERIMETER_LENGTH(r)` is the scaled circumference of a circle of
        // radius `r` mm, so `small_perimeter_threshold` is a *radius*, and its
        // default of 0 makes the test `length <= 0`, which no loop passes. An
        // explicit caller speed (skirt, brim) is never overridden.
        // `small_perimeter_speed == 0` compares the value alone: a `0%` is also
        // "unset" and falls back to half the outer wall speed.
        let mut small_peri_speed = -1.;
        if speed == -1.
            && loop_.length()
                <= (self.config.small_perimeter_threshold() / crate::libslic3r::scaling_factor())
                    * 2.
                    * std::f64::consts::PI
        {
            let small_perimeter_speed = self.config.small_perimeter_speed();
            let outer_wall_speed = self.config.outer_wall_speed();
            small_peri_speed = if small_perimeter_speed.value == 0. {
                outer_wall_speed * 0.5
            } else {
                small_perimeter_speed.get_abs_value(outer_wall_speed)
            };
        }

        let mut gcode = String::new();
        gcode.push_str(&self.wipe_before_external_loop_move(
            &paths,
            &loop_,
            is_hole,
            region_perimeters,
            speed,
        ));

        // "don't apply small perimeter setting for overhangs/bridges/non-perimeters"
        let speed_for_path = |path: &ExtrusionPath| {
            if is_perimeter(path.role()) && !is_bridge(path.role()) && small_peri_speed > 0. {
                small_peri_speed
            } else {
                speed
            }
        };

        if !enable_seam_slope {
            for path in &paths {
                gcode.push_str(&self._extrude(path, description, speed_for_path(path)));
            }
        } else {
            // Create the seam slope.
            //
            // `seam_slope_start_height` is either a percentage of the layer
            // height or an absolute height in millimetres, and becomes the Z
            // ratio the ramp starts from. A ratio of 1 would be a flat "ramp",
            // so upstream clamps to 0.99.
            let start_height = self.config.seam_slope_start_height();
            let mut start_slope_ratio = if start_height.percent {
                start_height.value / 100.
            } else {
                // Get the ratio against the current layer height.
                let h = f64::from(paths[0].height);
                start_height.value / h
            };
            if start_slope_ratio >= 1. {
                start_slope_ratio = 0.99;
            }

            let loop_length: f64 = paths.iter().map(|p| unscale_(p.length())).sum();

            let slope_entire_loop = self.config.seam_slope_entire_loop();
            let slope_min_length = if slope_entire_loop {
                loop_length
            } else {
                self.config.seam_slope_min_length().min(loop_length)
            };
            let slope_steps = self.config.seam_slope_steps();
            let slope_max_segment_length = scale_(slope_min_length / f64::from(slope_steps));

            // Calculate the sloped loop.
            let mut new_loop = ExtrusionLoopSloped::new(
                &paths,
                seam_gap_f,
                slope_min_length,
                slope_max_segment_length,
                start_slope_ratio,
                loop_.loop_role(),
            );
            new_loop.clip_slope(seam_gap_f);

            // Then extrude it.
            for p in new_loop.get_all_paths() {
                let path_speed = speed_for_path(p.path());
                gcode.push_str(&self.extrude_sloped(p, description, path_speed));
            }

            // Fix path for wipe. The start slope part is ignored as it overlaps
            // with the end part.
            if !new_loop.ends.is_empty() {
                paths.clear();
                paths.reserve(new_loop.base.paths.len() + new_loop.ends.len());
                paths.extend(new_loop.base.paths.iter().cloned());
                paths.extend(new_loop.ends.iter().map(|e| e.path.clone()));
            }
        }

        if self.wipe.enable {
            // Wipe along the beginning of the loop.
            //
            // Upstream drops a path's first point only when it repeats the
            // previous path's last point. This port used to drop it from every
            // path but the first, unconditionally. The two agree on a loop whose
            // paths really are end-to-end, which is nearly all of them, and this
            // is written the upstream way for the two cases where they do not:
            // the scarf branch above appends the falling ramp, which restarts at
            // the loop's own beginning rather than continuing the flat part, and
            // a `split_at` that lands between two paths can leave a one-unit
            // gap. Measured cost of the change on the 56-case set: M7-P9's
            // filament moves by 0.006%, no other case moves at all.
            //
            // Not ported: upstream also guards the whole block on
            // `FILAMENT_CONFIG(wipe)`, which this port does not read here.
            self.wipe.path = Polyline::new();
            for p in &paths {
                if !self.wipe.path.points.is_empty()
                    && !p.polyline.points.is_empty()
                    && *self.wipe.path.last_point() == p.polyline.points[0]
                {
                    self.wipe.path.points.extend_from_slice(&p.polyline.points[1..]);
                } else {
                    self.wipe.path.points.extend_from_slice(&p.polyline.points);
                }
            }
        }

        // Make a little move inwards before leaving the loop, so that the travel
        // that follows starts from inside the wall rather than on the seam.
        gcode.push_str(&self.wipe_on_loops_move(&paths, &loop_, is_hole));

        gcode
    }

    /// The `wipe_before_external_loop` block of `GCode::extrude_loop`
    /// (GCode.cpp:5325-5395), "Port of 'wipe inside before extruding an external
    /// perimeter' feature from super slicer".
    ///
    /// Before an outer wall starts, the nozzle de-retracts one step *inside*
    /// the part and then moves onto the seam with the extrusion switched off, so
    /// the ooze of the de-retraction lands on the inner wall instead of on the
    /// visible seam. The step is the nozzle radius (or half the line width, if
    /// less) along the loop's last segment, doubled, rotated a third of the
    /// seam's corner angle away from the wall.
    ///
    /// It only fires where it is safe: the point must lie within one nozzle
    /// diameter of at least two of the region's perimeters, "1 - the currently
    /// printed external perimeter and 2 - the neighbouring internal perimeter".
    /// A single-wall region never qualifies ("we will extrude in mid air").
    ///
    /// `region_perimeters` is upstream's `ObjectByExtruder::Island::Region::perimeters`:
    /// the entities of the island collections that share this loop's slice
    /// island. [`Self::extrude_perimeters`] passes the entities of the island
    /// collection being walked, which is the same list whenever one slice island
    /// holds one perimeter collection. A collection in the list cannot be turned
    /// into a polyline (upstream throws) and is skipped.
    fn wipe_before_external_loop_move(
        &mut self,
        paths: &[ExtrusionPath],
        loop_: &ExtrusionLoop,
        is_hole: bool,
        region_perimeters: &[ExtrusionEntity],
        speed: f64,
    ) -> String {
        let (Some(front), Some(back)) = (paths.first(), paths.last()) else {
            return String::new();
        };
        if !(self.config.wipe_before_external_loop()
            && front.size() > 1
            && back.size() > 1
            && front.role() == ExtrusionRole::ExternalPerimeter
            && region_perimeters.len() > 1)
        {
            return String::new();
        }
        let is_full_loop_ccw = loop_.polygon().is_counter_clockwise();
        let nozzle_diam = self.nozzle_diameter();

        // "note: previous & next are inverted to extrude "in the opposite
        // direction", and we are "rewinding""
        let previous_point = front.polyline.points[1];
        let current_point = front.polyline.points[0];
        let mut next_point = *back.polyline.points.last().unwrap();
        // "can happen if seam_gap is null"
        if next_point == current_point {
            next_point = back.polyline.points[back.polyline.points.len() - 2];
        }

        let mut a = next_point; // second point
        let mut b = previous_point; // second to last point
        let turn = if is_hole {
            !is_full_loop_ccw
        } else {
            is_full_loop_ccw
        };
        if turn {
            std::mem::swap(&mut a, &mut b);
        }
        let mut angle = current_point.ccw_angle(a, b) / 3.;
        // "turn outwards if contour, turn inwards if hole"
        if turn {
            angle *= -1.;
        }

        let current_pos = current_point.to_vec2d();
        let next_pos = next_point.to_vec2d();
        let vec_dist = next_pos - current_pos;
        let vec_norm = vec_dist.norm();
        // "Offset distance is the minimum between half the nozzle diameter or
        // half the line width for the upcoming perimeter".
        // `scaled()` defaults to `coord_t` and truncates; for the `float` width
        // the division itself is done in `float`.
        let scaled_width = (front.width / crate::libslic3r::scaling_factor() as f32) as CoordT;
        let dist = (scaled(nozzle_diam) as f64 * 0.5).min(scaled_width as f64 * 0.5);
        // Upstream computes and rotates `pt` twice over, identically; once is the
        // same point. `.cast<coord_t>()` truncates toward zero.
        let d = current_pos + vec_dist * (2. * dist / vec_norm);
        let mut pt = Point::new(d.x as CoordT, d.y as CoordT);
        pt.rotate_about(angle, current_point);

        // "Search region perimeters for lines that are touching the
        // de-retraction point."
        let mut discovered_touching_lines = 0;
        for ee in region_perimeters {
            let Some(potential_touching_line) = ee.as_polyline() else {
                continue;
            };
            let distancer = crate::aabb_tree_lines::LinesDistancer::new(potential_touching_line.lines());
            let touching_line = distancer.all_lines_in_radius(pt, scale_(nozzle_diam));
            if !touching_line.is_empty() {
                discovered_touching_lines += 1;
                if discovered_touching_lines > 1 {
                    break; // found 2 touching lines
                }
            }
        }
        if discovered_touching_lines <= 1 {
            return String::new();
        }
        // "use extrude instead of travel_to_xy to trigger the unretract"
        let mut fake_path_wipe = front.clone();
        fake_path_wipe.polyline = Polyline {
            points: vec![pt, current_point],
            fitting_result: Vec::new(),
        };
        fake_path_wipe.set_force_no_extrusion(true);
        fake_path_wipe.mm3_per_mm = 0.;
        self.extrude_path(&fake_path_wipe, "move inwards before retraction/seam", speed)
    }

    /// The `m_config.wipe_on_loops` tail of `GCode::extrude_loop`.
    ///
    /// Emitted as an *extrusion* with `dE = 0` and `force_no_extrusion`, not a
    /// travel, so that it inherits the loop's feedrate and does not trigger a
    /// retraction.
    fn wipe_on_loops_move(
        &mut self,
        paths: &[ExtrusionPath],
        loop_: &ExtrusionLoop,
        is_hole: bool,
    ) -> String {
        let (Some(front), Some(back)) = (paths.first(), paths.last()) else {
            return String::new();
        };
        if !(self.config.wipe_on_loops()
            && back.role() == ExtrusionRole::ExternalPerimeter
            && self.layer_id.is_some()
            && self.config.wall_loops() > 1
            && front.size() >= 2
            && back.polyline.points.len() >= 3)
        {
            return String::new();
        }

        // Detect the angle between the last and the first segment. The side
        // depends on the original winding order of the polygon: inwards for
        // contours, outwards for holes.
        let mut a = front.polyline.points[1]; // second point
        let n = back.polyline.points.len();
        let mut b = back.polyline.points[n - 3]; // second to last point
        let ccw = loop_.is_counter_clockwise();
        if is_hole == ccw {
            std::mem::swap(&mut a, &mut b);
        }

        let mut angle = front.first_point().ccw_angle(a, b) / 3.;
        // Turn inwards if contour, outwards if hole.
        if is_hole == ccw {
            angle *= -1.;
        }

        // Create the destination point along the first segment and rotate it.
        // We make sure we do not exceed the segment length, because we do not
        // know the rotation of the second segment and might otherwise cross the
        // object boundary.
        let p1 = front.polyline.points[0].to_vec2d();
        let p2 = front.polyline.points[1].to_vec2d();
        let v = p2 - p1;
        let nd = scale_(self.nozzle_diameter());
        let l2 = v.squared_norm();
        // "BBS. shorten the travel distant before the wipe path."
        let threshold = 0.2;
        let mut pt = if nd * nd < l2 {
            let d = v * (threshold * (nd / l2.sqrt()));
            Point::new((p1.x + d.x) as CoordT, (p1.y + d.y) as CoordT)
        } else {
            let d = v * threshold;
            Point::new((p1.x + d.x) as CoordT, (p1.y + d.y) as CoordT)
        };
        pt.rotate_about(angle, front.polyline.points[0]);
        let dst = self.point_to_gcode(pt);
        self.writer
            .extrude_to_xy(dst, 0., "move inwards before travel", true)
    }

    /// The nozzle diameter of the active extruder — `EXTRUDER_CONFIG(nozzle_diameter)`.
    fn nozzle_diameter(&self) -> f64 {
        let eid = self
            .writer
            .filament()
            .map(|f| f.extruder_id() as usize)
            .unwrap_or(0);
        get_at_f64(self.config.nozzle_diameter(), eid)
    }

    /// `GCode::_extrude(path, description, speed)`: the core emitter.
    ///
    /// Ported: the `;TYPE:` / `;WIDTH:` / `;HEIGHT:` processor tags, the
    /// role-change bookkeeping, the feedrate selection from the role, the
    /// travel to the path start and the per-segment `G1 X.. Y.. E..` emission
    /// with `dE = e_per_mm * segment_length`.
    ///
    /// Not ported (upstream branches, each a no-op here): adaptive pressure
    /// advance tags, the small-area infill flow compensator, overhang and
    /// internal-bridge fan markers, and the per-segment variable-speed path
    /// (`ExtrusionProcessor`'s `new_points`) — which upstream also has to teach
    /// about a scarf ramp, at `GCode.cpp:6634`; when that branch lands it needs
    /// the same `interpolate` / `get_sloped_z` treatment the linear branch has
    /// here.
    pub fn _extrude(&mut self, path: &ExtrusionPath, description: &str, speed: f64) -> String {
        self.extrude_sloped(LoopPathRef::Flat(path), description, speed)
    }

    /// `GCode::_extrude(path, description, speed)` where `path` may be an
    /// `ExtrusionPathSloped`.
    ///
    /// Upstream is one function that starts with
    /// `dynamic_cast<const ExtrusionPathSloped *>(&path)`; there is no downcast
    /// here, so the caller says which it has through [`LoopPathRef`] and
    /// [`Self::_extrude`] is the `Flat` entry point.
    pub fn extrude_sloped(&mut self, path_ref: LoopPathRef<'_>, description: &str, speed: f64) -> String {
        let path = path_ref.path();
        let sloped = path_ref.sloped();
        let mut gcode = String::new();
        if path.polyline.points.len() < 2 {
            return gcode;
        }

        // `get_sloped_z(z_ratio)`: the ramp interpolates between one layer
        // height below the nominal Z and the nominal Z itself, so a ratio of 0
        // prints at the *previous* layer's top and a ratio of 1 at this layer's.
        let nominal_z = self.nominal_z;
        let get_sloped_z = |z_ratio: f64| {
            let height = f64::from(path.height);
            lerp(nominal_z - height, nominal_z, z_ratio)
        };

        let slope_need_z_travel = match sloped {
            Some(s) if !s.is_flat() => self.writer.will_move_z(get_sloped_z(s.slope_begin.z_ratio)),
            _ => false,
        };

        // Move to the first point of the extrusion path.
        //
        // The path is 2D; in the slope-lift case the Z lift is done inside
        // `travel_to`.
        //
        // `m_need_change_layer_lift_z` is part of the condition upstream: after
        // a layer change the nozzle may already stand on the path's first point
        // by chance, and without this term the layer's Z move would never be
        // emitted.
        if !self.last_pos_defined
            || self.last_pos != *path.polyline.first_point()
            || self.need_change_layer_lift_z
            || slope_need_z_travel
        {
            let last_pos_undefined = !self.last_pos_defined;
            let comment = format!("move to first {description} point");
            let first = *path.polyline.first_point();
            let travel_z = sloped.map(|s| get_sloped_z(s.slope_begin.z_ratio));
            let role = path.role();
            gcode.push_str(&self.travel_to(first, role, &comment, travel_z));
            self.need_change_layer_lift_z = false;
            // Orca: ensure Z matches the planned layer height.
            if last_pos_undefined && !slope_need_z_travel {
                let z = self.nominal_z;
                gcode.push_str(
                    &self
                        .writer
                        .travel_to_z(z, "ensure Z matches planned layer height", true),
                );
            }
        }

        // compensate retraction
        gcode.push_str(&self.unretract());

        // adjust acceleration and jerk
        let acceleration = self.acceleration_for(path.role());
        if self.writer.gcode_flavor() == GCodeFlavor::Klipper {
            if let Ok(s) = self
                .writer
                .set_accel_and_jerk(acceleration, self.jerk_for(path.role()))
            {
                gcode.push_str(&s);
            }
        } else {
            gcode.push_str(&self.writer.set_print_acceleration(acceleration));
            gcode.push_str(&self.writer.set_jerk_xy(self.jerk_for(path.role())));
        }

        // calculate effective extrusion length per distance unit: the whole
        // `_mm3_per_mm` flow chain -- print, role, scarf, `set_other_flow_ratios`
        // and first-layer ratios -- reaches the E axis.
        let e_per_mm = self.e_per_mm(path, sloped.is_some());

        // set speed. Upstream's `if (speed == -1)` guards *only* the per-role
        // lookup table; the volumetric fallback, the first-layer override, the
        // `slow_down_layers` ramp, the `skirt_speed` override and the
        // volumetric cap that follow it all run on a caller-supplied speed too
        // (GCode.cpp:5981-6064). Short-circuiting the whole block on
        // `speed > 0.` would let an explicit speed -- the one the skirt and brim
        // are extruded with -- skip every one of them.
        let f = self.speed_for_given(path, sloped.is_some(), speed);

        // extrude arc or line
        if self.enable_extrusion_role_markers && path.role() != self.last_extrusion_role {
            self.last_extrusion_role = path.role();
            let _ = writeln!(gcode, ";_EXTRUSION_ROLE:{}", path.role() as u32);
        }

        // Emit the processor tags. `;TYPE:` must change only when the role
        // changes, `;WIDTH:` / `;HEIGHT:` only when the value changes; the
        // G-code processor keys its per-role statistics off exactly this.
        if path.role() != self.last_processor_extrusion_role {
            self.last_processor_extrusion_role = path.role();
            let _ = writeln!(
                gcode,
                ";{}{}",
                self.reserved_tag(ETags::Role),
                role_to_string(path.role())
            );
        }
        if (path.height - self.last_height).abs() > f32::EPSILON {
            self.last_height = path.height;
            let _ = writeln!(
                gcode,
                ";{}{}",
                self.reserved_tag(ETags::Height),
                FloatG(f64::from(path.height))
            );
        }
        if (path.width - self.last_width).abs() > f32::EPSILON {
            self.last_width = path.width;
            let _ = writeln!(
                gcode,
                ";{}{}",
                self.reserved_tag(ETags::Width),
                FloatG(f64::from(path.width))
            );
        }

        // `std::string comment; if (m_enable_cooling_markers) { comment =
        // ";_EXTRUDE_SET_SPEED"; if (is_external_perimeter(path.role()))
        // comment += ";_EXTERNAL_PERIMETER"; }` (GCode.cpp:6321-6326).
        //
        // The second half is what makes `dont_slow_down_outer_wall` mean
        // anything: the cooling buffer recognises an outer wall only by finding
        // this marker on the line, and that option is gated on
        // `TYPE_EXTERNAL_PERIMETER` (`CoolingBuffer::parse_layer_gcode`). Drop
        // the marker and the option is inert -- the buffer slows outer walls
        // down along with everything else.
        //
        // Note that the `slowdown_external_perimeters` *parameter* threaded
        // through `PerExtruderAdjustments` is a different thing, and it is
        // `true` at every call site upstream too, so it never suppresses
        // anything; `dont_slow_down_outer_wall` is the whole of the option
        // surface here. `CoolingBuffer` strips both markers again before the
        // G-code is written, so neither reaches the file.
        let cooling_marker = if self.enable_cooling_markers {
            if crate::extrusion_role::is_external_perimeter(path.role()) {
                ";_EXTRUDE_SET_SPEED;_EXTERNAL_PERIMETER"
            } else {
                ";_EXTRUDE_SET_SPEED"
            }
        } else {
            ""
        };

        let description = if self.writer.full_gcode_comment {
            description
        } else {
            ""
        };

        // `variable_speed`: the path crosses an overhang and the ladder gave at
        // least one of its points a feedrate more than 1 mm/s away from `f`.
        // The two arms emit the same geometry; only the fixed-speed one can arc
        // fit, because a `G2`/`G3` cannot change feedrate mid-arc.
        if let Some(new_points) = self.overhang_variable_speed(path, sloped.is_some(), f) {
            let out = self.extrude_variable_speed(
                path,
                sloped,
                &new_points,
                f,
                e_per_mm,
                description,
                cooling_marker,
                get_sloped_z,
            );
            gcode.push_str(&out);
            if self.enable_cooling_markers {
                gcode.push_str(";_EXTRUDE_END\n");
            }
            if path.role() != ExtrusionRole::GapFill {
                self.last_notgapfill_extrusion_role = path.role();
            }
            self.set_last_pos(*path.polyline.last_point());
            return gcode;
        }

        gcode.push_str(&self.writer.set_speed(f * 60.0, "", cooling_marker));
        self.fixed_speed_fan_markers(&mut gcode, path.role());

        let points = &path.polyline.points;
        // "BBS: use G1 if not enable arc fitting or has no arc fitting result or
        // in spiral_mode mode or we are doing sloped extrusion. Attention: G2 and
        // G3 is not supported in spiral_mode mode." (GCode.cpp:6425-6427). A
        // scarf ramp changes Z on every segment, which a `G2`/`G3` arc cannot
        // express, so it forces the linear branch.
        //
        // The fitting result is the one `PrintObject::simplify_extrusion_path`
        // stored on the polyline (`LayerRegion::simplify_*`,
        // `Layer::simplify_support_*`), carried through the seam split and the
        // seam-gap clip by `Polyline`'s bookkeeping. Skirt, brim and anything
        // built at export time never went through that step and arrive with an
        // empty table, so they are extruded point for point, as upstream.
        //
        // Upstream indexes the table unchecked. A table that does not end on the
        // last point would be a bookkeeping bug in this port; it falls back to
        // the linear branch rather than index out of bounds.
        let fitting = &path.polyline.fitting_result;
        let fitting_consistent = fitting
            .last()
            .is_some_and(|d| d.end_point_index + 1 == points.len());
        debug_assert!(
            fitting.is_empty() || fitting_consistent,
            "fitting_result does not match its polyline ({} points, {:?})",
            points.len(),
            fitting.last()
        );
        let fitting_result = if sloped.is_some()
            || !self.config.enable_arc_fitting()
            || self.config.spiral_mode()
            || fitting.is_empty()
            || !fitting_consistent
        {
            None
        } else {
            Some(fitting)
        };

        // `total_length` is the whole path in millimetres; the ramp ratios are
        // interpolated against the distance travelled so far, so a scarf follows
        // the *arc length* of the path, not its point indices.
        let total_length = if sloped.is_some() {
            path.polyline.length() * crate::libslic3r::scaling_factor()
        } else {
            0.
        };
        let mut path_length = 0.;

        match fitting_result {
            None => {
                for w in points.windows(2) {
                    let (a, b) = (w[0], w[1]);
                    let line_length = ((b - a).cast::<f64>()).norm() * crate::libslic3r::scaling_factor();
                    if line_length < EPSILON {
                        continue;
                    }
                    path_length += line_length;
                    // GCode.cpp:6436-6444.
                    let (de, temp_description) = self.small_area_flow_compensation(
                        path,
                        line_length,
                        e_per_mm * line_length,
                        description,
                    );
                    let dst = self.point_to_gcode(b);
                    match sloped {
                        None => {
                            gcode.push_str(&self.writer.extrude_to_xy(
                                dst,
                                de,
                                &temp_description,
                                path.is_force_no_extrusion(),
                            ));
                        }
                        Some(s) => {
                            // Sloped extrusion.
                            let slope = s.interpolate(path_length / total_length);
                            let dest3d = crate::point::Vec3d::new(dst.x, dst.y, get_sloped_z(slope.z_ratio));
                            gcode.push_str(&self.writer.extrude_to_xyz(
                                dest3d,
                                de * slope.e_ratio,
                                &temp_description,
                                path.is_force_no_extrusion(),
                            ));
                        }
                    }
                }
            }
            Some(fitting_result) => {
                // "BBS: start to generate gcode from arc fitting data which
                // includes line and arc."
                for data in fitting_result {
                    match data.path_type {
                        arc_fitter::EMovePathType::LinearMove => {
                            for point_index in data.start_point_index + 1..data.end_point_index + 1 {
                                let a = points[point_index - 1];
                                let b = points[point_index];
                                let line_length =
                                    ((b - a).cast::<f64>()).norm() * crate::libslic3r::scaling_factor();
                                if line_length < EPSILON {
                                    continue;
                                }
                                // GCode.cpp:6477-6485.
                                let (de, temp_description) = self.small_area_flow_compensation(
                                    path,
                                    line_length,
                                    e_per_mm * line_length,
                                    description,
                                );
                                let dst = self.point_to_gcode(b);
                                gcode.push_str(&self.writer.extrude_to_xy(
                                    dst,
                                    de,
                                    &temp_description,
                                    path.is_force_no_extrusion(),
                                ));
                            }
                        }
                        arc_fitter::EMovePathType::ArcMoveCw | arc_fitter::EMovePathType::ArcMoveCcw => {
                            let arc = &data.arc_data;
                            let arc_length = arc.length * crate::libslic3r::scaling_factor();
                            if arc_length < EPSILON {
                                continue;
                            }
                            let center_offset =
                                self.point_to_gcode(arc.center()) - self.point_to_gcode(arc.start_point);
                            // GCode.cpp:6500-6508.
                            let (de, temp_description) = self.small_area_flow_compensation(
                                path,
                                arc_length,
                                e_per_mm * arc_length,
                                description,
                            );
                            let dst = self.point_to_gcode(arc.end_point);
                            gcode.push_str(&self.writer.extrude_arc_to_xy(
                                dst,
                                center_offset,
                                de,
                                arc.direction == arc_fitter::circle::ArcDirection::Ccw,
                                &temp_description,
                                path.is_force_no_extrusion(),
                            ));
                        }
                        arc_fitter::EMovePathType::NoopMove => {
                            // "BBS: should never happen that a empty path_type
                            // has been stored" -- upstream `assert(0)`.
                            debug_assert!(false, "empty path type in the arc fitting result");
                        }
                    }
                }
            }
        }

        if self.enable_cooling_markers {
            gcode.push_str(";_EXTRUDE_END\n");
        }

        if path.role() != ExtrusionRole::GapFill {
            self.last_notgapfill_extrusion_role = path.role();
        }

        self.set_last_pos(*path.polyline.last_point());
        gcode
    }

    /// `GCode::extrude_perimeters(print, by_region, is_first_layer, is_infill_first)`,
    /// reduced to one region's perimeter collection.
    pub fn extrude_perimeters(
        &mut self,
        perimeters: &ExtrusionEntityCollection,
    ) -> Result<String, SlicingError> {
        let mut gcode = String::new();
        for ee in &perimeters.entities {
            // Upstream flattens the per-island collections into a single
            // `region.perimeters` list back in `process_layer`, so its
            // `extrude_entity` never sees a collection here. This port passes
            // `LayerRegion::perimeters` in unflattened, so the collections are
            // recursed into at this point instead -- the same shape
            // `extrude_support` below already uses. Without this, exporting any
            // real sliced print fails with "Invalid argument supplied to
            // extrude()", because the perimeter generator always produces one
            // collection per island.
            match ee {
                ExtrusionEntity::Collection(c) => gcode.push_str(&self.extrude_perimeters(c)?),
                // `extrude_entity(*ee, "perimeter", -1., region.perimeters)`: the
                // entities beside this one are what `wipe_before_external_loop`
                // searches for a neighbouring wall.
                other => gcode.push_str(&self.extrude_entity_in_region(
                    other,
                    "perimeter",
                    -1.,
                    &perimeters.entities,
                )?),
            }
        }
        Ok(gcode)
    }

    /// `GCode::extrude_infill(print, by_region, ironing)`, reduced to one
    /// region's fill collection. Ironing extrusions are selected by `ironing`,
    /// exactly as upstream's `(ee->role() == erIroning) == ironing` filter.
    pub fn extrude_infill(
        &mut self,
        fills: &ExtrusionEntityCollection,
        ironing: bool,
    ) -> Result<String, SlicingError> {
        let name = if ironing { "ironing" } else { "infill" };
        let mut gcode = String::new();
        for ee in &fills.entities {
            if (ee.role() == ExtrusionRole::Ironing) != ironing {
                continue;
            }
            match ee {
                ExtrusionEntity::Collection(c) => {
                    for inner in &c.entities {
                        gcode.push_str(&self.extrude_entity(inner, name, -1.)?);
                    }
                }
                other => gcode.push_str(&self.extrude_entity(other, name, -1.)?),
            }
        }
        Ok(gcode)
    }

    /// `GCode::extrude_support(support_fills, support_extrusion_role)`
    /// (GCode.cpp:5667-5721): the top-level entities of `support_extrusion_role`
    /// (with `Mixed`, everything but ironing), chained from the nozzle's position
    /// (`chain_and_reorder_extrusion_entities(extrusions, &m_last_pos)`), each
    /// collection recursing with the same role.
    pub fn extrude_support(
        &mut self,
        support_fills: &ExtrusionEntityCollection,
        support_extrusion_role: ExtrusionRole,
    ) -> Result<String, SlicingError> {
        let mut gcode = String::new();
        if support_fills.entities.is_empty() {
            return Ok(gcode);
        }
        let mut extrusions: crate::extrusion_entity::ExtrusionEntities = support_fills
            .entities
            .iter()
            .filter(|ee| {
                let role = ee.role();
                role == support_extrusion_role
                    || (support_extrusion_role == ExtrusionRole::Mixed && role != ExtrusionRole::Ironing)
            })
            .cloned()
            .collect();
        if extrusions.is_empty() {
            return Ok(gcode);
        }
        crate::shortest_path::chain_and_reorder_extrusion_entities(&mut extrusions, Some(self.last_pos));
        for ee in &extrusions {
            let label = match ee.role() {
                ExtrusionRole::SupportMaterial => "support material",
                ExtrusionRole::SupportMaterialInterface => "support material interface",
                ExtrusionRole::Ironing => "support ironing",
                _ => "support transition",
            };
            // BBS: `const double speed = -1.0;`
            match ee {
                ExtrusionEntity::Collection(c) => {
                    gcode.push_str(&self.extrude_support(c, support_extrusion_role)?)
                }
                other => gcode.push_str(&self.extrude_entity(other, label, -1.)?),
            }
        }
        Ok(gcode)
    }

    // -- speeds ------------------------------------------------------------

    /// `GCode::_extrude`'s `_mm3_per_mm` (GCode.cpp:5934-5973): the geometric
    /// cross-section times every flow ratio that applies to this path.
    ///
    /// The chain, in upstream's order of multiplication:
    ///
    /// 1. `print_flow_ratio`, then `filament_flow_ratio` -- read with
    ///    `get_at(0)` upstream whatever the active filament is. It cancels out of
    ///    `e_per_mm` (see [`Self::e_per_mm`]) but not out of the volumetric
    ///    speed cap, so the index is kept verbatim.
    /// 2. One `else if` arm: `top_solid_infill_flow_ratio`,
    ///    `bottom_solid_infill_flow_ratio`, `internal_bridge_flow`, or -- only
    ///    for a scarf ramp of any *other* role -- `scarf_joint_flow_ratio`.
    /// 3. Under `set_other_flow_ratios` only: one per-role ratio
    ///    (`outer_wall_`, `inner_wall_`, `overhang_`, `sparse_infill_`,
    ///    `internal_solid_infill_`, `gap_fill_`, `support_`,
    ///    `support_interface_flow_ratio`; `erSupportTransition` has none), then
    ///    `first_layer_flow_ratio` on the first layer for every role but the
    ///    brim and the skirt. The two compose: an outer wall on layer 0 gets
    ///    both.
    ///
    /// The ratios of step 3 compose multiplicatively with those of step 2, and
    /// with a scarf ramp's `scarf_joint_flow_ratio`: a sloped outer wall gets
    /// both that and `outer_wall_flow_ratio`.
    fn mm3_per_mm_effective(&self, path: &ExtrusionPath, sloped: bool) -> f64 {
        use ExtrusionRole::*;
        let filament_flow_ratio = get_at_f64(self.config.filament_flow_ratio(), 0);
        let mut v = path.mm3_per_mm * self.config.print_flow_ratio();
        v *= filament_flow_ratio;
        let role = path.role();
        match role {
            TopSolidInfill => v *= self.config.top_solid_infill_flow_ratio(),
            BottomSurface => v *= self.config.bottom_solid_infill_flow_ratio(),
            InternalBridgeInfill => v *= self.config.internal_bridge_flow(),
            _ if sloped => v *= self.config.scarf_joint_flow_ratio(),
            _ => {}
        }
        if self.config.set_other_flow_ratios() {
            match role {
                ExternalPerimeter => v *= self.config.outer_wall_flow_ratio(),
                Perimeter => v *= self.config.inner_wall_flow_ratio(),
                OverhangPerimeter => v *= self.config.overhang_flow_ratio(),
                InternalInfill => v *= self.config.sparse_infill_flow_ratio(),
                SolidInfill => v *= self.config.internal_solid_infill_flow_ratio(),
                GapFill => v *= self.config.gap_fill_flow_ratio(),
                // "Should this condition also cover erSupportTransition?" --
                // upstream leaves it uncovered, and so does this.
                SupportMaterial => v *= self.config.support_flow_ratio(),
                SupportMaterialInterface => v *= self.config.support_interface_flow_ratio(),
                _ => {}
            }
            // "Additionally, adjust the value if we are on the first layer
            // (except for brims and skirts)".
            if self.on_first_layer() && role != Brim && role != Skirt {
                v *= self.config.first_layer_flow_ratio();
            }
        }
        v
    }

    /// `GCode::_extrude`'s `e_per_mm` (GCode.cpp:5975-5978):
    /// `filament()->e_per_mm3() * _mm3_per_mm`, then `/= filament_flow_ratio`.
    ///
    /// `e_per_mm3()` is the active filament's `filament_flow_ratio` over its
    /// cross-section, so the division takes back out the copy of the ratio
    /// that [`Self::mm3_per_mm_effective`] multiplied in, and every other
    /// ratio of the chain -- `print_flow_ratio`, the role ratios, the scarf
    /// ratio -- reaches the E axis. This port used to take `e_per_mm` from the
    /// bare `mm3_per_mm`, which dropped `print_flow_ratio`,
    /// `top_solid_infill_flow_ratio`, `bottom_solid_infill_flow_ratio` and
    /// `internal_bridge_flow` from the extrusion while still applying them to
    /// the speed cap. The operations are kept in upstream's order.
    fn e_per_mm(&self, path: &ExtrusionPath, sloped: bool) -> f64 {
        let Some(filament) = self.writer.filament() else {
            return 0.;
        };
        let filament_flow_ratio = get_at_f64(self.config.filament_flow_ratio(), 0);
        let mut e_per_mm = filament.e_per_mm3() * self.mm3_per_mm_effective(path, sloped);
        e_per_mm /= filament_flow_ratio;
        e_per_mm
    }

    /// The role-dependent feedrate of `_extrude`, in mm/s: the `if (speed == -1)`
    /// block of `GCode::_extrude` plus the caps that follow it.
    ///
    /// Ported: the per-role `get_abs_value` lookups, the `speed == 0` fallback
    /// to the filament's volumetric limit, the first-layer override, the
    /// `slow_down_layers` ramp, the `skirt_speed` override and the
    /// `filament_max_volumetric_speed` cap, `filament_adaptive_volumetric_speed`
    /// (which feeds only the `speed == 0` fallback) and the resonance-avoidance
    /// clamp on outer walls.
    ///
    /// The variable-speed overhang path is not a speed *here*: it re-derives a
    /// per-point speed in [`Self::overhang_variable_speed`] from the value this
    /// returns.
    fn speed_for(&self, path: &ExtrusionPath) -> f64 {
        self.speed_for_sloped(path, false)
    }

    /// [`Self::speed_for`] with the two scarf-joint minima.
    ///
    /// `scarf_joint_speed` is a `FloatOrPercent` taken relative to the wall
    /// speed it caps — the inner wall's for an inner wall, the outer wall's for
    /// an outer wall — and it can only ever *slow the ramp down*, never speed it
    /// up. The other roles have no scarf arm upstream, so a sloped path with an
    /// infill or support role takes its plain role speed.
    fn speed_for_sloped(&self, path: &ExtrusionPath, sloped: bool) -> f64 {
        self.speed_for_given(path, sloped, -1.)
    }

    /// [`Self::speed_for_sloped`] with the caller's `speed` argument, which is
    /// `-1` for "look the role up" and a real feedrate otherwise.
    ///
    /// The distinction matters because upstream's `if (speed == -1)` covers only
    /// the role table: an explicit speed still goes through the volumetric
    /// fallback, the first-layer override, the `slow_down_layers` ramp, the
    /// `skirt_speed` override and the volumetric cap below.
    fn speed_for_given(&self, path: &ExtrusionPath, sloped: bool, speed: f64) -> f64 {
        use ExtrusionRole::*;
        let role = path.role();
        let abs = |k: &str| self.config.get_abs_value(k).unwrap_or(0.);
        let scarf_min = |base: f64| {
            if sloped {
                base.min(self.config.scarf_joint_speed().get_abs_value(base))
            } else {
                base
            }
        };
        let mut speed = if speed != -1. {
            speed
        } else {
            match role {
                Perimeter => scarf_min(abs("inner_wall_speed")),
                ExternalPerimeter => scarf_min(abs("outer_wall_speed")),
                InternalBridgeInfill => abs("internal_bridge_speed"),
                OverhangPerimeter | SupportTransition | BridgeInfill => abs("bridge_speed"),
                InternalInfill => abs("sparse_infill_speed"),
                SolidInfill => abs("internal_solid_infill_speed"),
                TopSolidInfill => abs("top_surface_speed"),
                Ironing => abs("ironing_speed"),
                BottomSurface => abs("initial_layer_infill_speed"),
                GapFill => abs("gap_infill_speed"),
                SupportMaterial => self.config.support_speed(),
                SupportMaterialInterface => abs("support_interface_speed"),
                // Upstream throws `InvalidArgument("Invalid speed")` here.
                // `process_layer` now extrudes the skirt and the brim with
                // `support_speed`, exactly as upstream does, so those two roles
                // no longer arrive with `-1`; anything that still does takes the
                // inner-wall speed rather than aborting the export.
                _ => abs("inner_wall_speed"),
            }
        };

        let mm3_per_mm = self.mm3_per_mm_effective(path, sloped);
        let filament_id = self.writer.filament().map(|f| f.id() as usize).unwrap_or(0);
        let max_volumetric = get_at_f64(self.config.filament_max_volumetric_speed(), filament_id);

        // "BBS: if not set the speed, then use the filament_max_volumetric_speed
        // directly".
        //
        // `filament_adaptive_volumetric_speed` lowers the limit to the fitted
        // `volumetric_speed_coefficients` surface at this path's height and width
        // (GCode.cpp:6019-6027) -- but only for *this* fallback. The cap further
        // down reads `filament_max_volumetric_speed` again, unadapted, so a path
        // with a configured role speed never sees the fitted value.
        let mut fallback_volumetric = max_volumetric;
        if get_at_b(self.config.filament_adaptive_volumetric_speed(), filament_id) {
            let fitted_value = calc_max_volumetric_speed(
                f64::from(path.height),
                f64::from(path.width),
                &get_at_str(self.config.volumetric_speed_coefficients(), filament_id),
            );
            fallback_volumetric = fallback_volumetric.min(fitted_value);
        }
        if speed == 0. && mm3_per_mm > 0. {
            speed = fallback_volumetric / mm3_per_mm;
        }
        if self.on_first_layer() {
            // BBS: the initial layer's solid infill may run faster, as long as
            // the wall lines have already been laid down.
            if role != BottomSurface {
                speed = abs("initial_layer_speed");
            }
        } else if self.config.slow_down_layers() > 1 {
            let layer = self.layer_index.max(0);
            if layer > 0 && layer < self.config.slow_down_layers() {
                let first_layer_speed = if matches!(role, Perimeter | ExternalPerimeter | OverhangPerimeter) {
                    abs("initial_layer_speed")
                } else {
                    abs("initial_layer_infill_speed")
                };
                if first_layer_speed < speed {
                    let t = f64::from(layer) / f64::from(self.config.slow_down_layers());
                    // `Slic3r::lerp(a, b, t) == (1 - t) * a + t * b`.
                    speed = speed.min((1. - t) * first_layer_speed + t * speed);
                }
            }
        }
        // "Override skirt speed if set".
        //
        // Upstream puts this *after* the first-layer override and *before* the
        // volumetric cap, and that order is the whole behaviour of the option:
        // the skirt is a first-layer-only extrusion in this port, so the
        // `on_first_layer()` branch above has already forced
        // `initial_layer_speed` onto it, and `skirt_speed` is the only thing
        // that can take it back off again. Move this block one step earlier and
        // the option becomes dead. Pinned by
        // `tests::skirt_speed_overrides_the_initial_layer_speed`.
        if role == Skirt {
            let skirt_speed = abs("skirt_speed");
            if skirt_speed > 0. {
                speed = skirt_speed;
            }
        }

        // Cap the speed with the filament's volumetric limit even when the user
        // is not using autospeed.
        if max_volumetric > 0. && mm3_per_mm > 0. {
            speed = speed.min(max_volumetric / mm3_per_mm);
        }

        // "ORCA: resonance-avoidance on short external perimeters"
        // (GCode.cpp:6071-6097).
        //
        // Upstream keeps the flag in a member, `m_resonance_avoidance`, but
        // clears it and sets it back to `true` within this one block, so no state
        // survives between paths and a local is the same thing. `ref_speed` is
        // stashed *after* the volumetric cap above, and the cap is then applied
        // a second time -- a no-op, kept for fidelity. A wall whose speed is
        // above the band is left alone; one inside it or below it is pulled down
        // to `min_resonance_avoidance_speed`, and one already slower stays
        // slower.
        if role == ExternalPerimeter && self.config.resonance_avoidance() {
            let ref_speed = speed;
            let mut resonance_avoidance = true;
            if ref_speed > self.config.max_resonance_avoidance_speed() {
                resonance_avoidance = false;
            }
            if max_volumetric > 0. && mm3_per_mm > 0. {
                speed = speed.min(max_volumetric / mm3_per_mm);
            }
            if resonance_avoidance && speed <= self.config.max_resonance_avoidance_speed() {
                speed = speed.min(self.config.min_resonance_avoidance_speed());
            }
        }

        // Fall back to a sane non-zero feedrate: a zero here would make
        // `set_speed`'s `assert(F > 0)` fire and emit `G1 F0`.
        if speed > 0. {
            speed
        } else {
            self.config.inner_wall_speed().max(1.)
        }
    }

    /// `GCode::_extrude`'s `if (m_config.enable_overhang_speed && ...)` block:
    /// the per-point feedrates of a path that crosses an overhang.
    ///
    /// `None` is upstream's `variable_speed == false` -- either the block did
    /// not run, or it ran and every point came back within 1 mm/s of the path's
    /// own speed ("ignore small speed variations"). The caller then emits the
    /// path the ordinary way, arc fitting included.
    ///
    /// `speed` is the already-capped feedrate [`Self::speed_for_sloped`]
    /// returned, i.e. upstream's `original_speed`. `ref_speed` is rebuilt from
    /// the wall speeds instead, because the ladder's percentages are taken
    /// against the *wall*, not against this path: a bridge running at
    /// `bridge_speed` still measures its overhang sections as fractions of the
    /// wall it belongs to.
    fn overhang_variable_speed(
        &self,
        path: &ExtrusionPath,
        sloped: bool,
        speed: f64,
    ) -> Option<Vec<crate::gcode::extrusion_processor::ProcessedPoint>> {
        use crate::gcode::extrusion_processor::dynamic_overhang_speed_percents;

        if !self.config.enable_overhang_speed()
            || self.on_first_layer()
            || !(is_bridge(path.role()) || is_perimeter(path.role()))
        {
            return None;
        }

        let abs = |k: &str| self.config.get_abs_value(k).unwrap_or(0.);
        let over = |k: &str, r: f64| self.config.get_abs_value_over(k, r).unwrap_or(0.);
        let mm3_per_mm = self.mm3_per_mm_effective(path, sloped);
        let filament_id = self.writer.filament().map(|f| f.id() as usize).unwrap_or(0);
        let max_volumetric = get_at_f64(self.config.filament_max_volumetric_speed(), filament_id);

        let mut ref_speed = if is_external_perimeter(path.role()) {
            abs("outer_wall_speed")
        } else {
            abs("inner_wall_speed")
        };
        if ref_speed == 0. && mm3_per_mm > 0. {
            ref_speed = max_volumetric / mm3_per_mm;
        }
        if max_volumetric > 0. && mm3_per_mm > 0. {
            ref_speed = ref_speed.min(max_volumetric / mm3_per_mm);
        }
        if sloped {
            ref_speed = ref_speed.min(self.config.scarf_joint_speed().get_abs_value(ref_speed));
        }
        // Every percentage in the ladder is `x * 100 / ref_speed`; upstream
        // divides by zero here and lets the resulting infinities propagate. A
        // zero wall speed with no volumetric limit to fall back on is a config
        // this port declines to act on rather than reproduce.
        if ref_speed <= 0. {
            return None;
        }

        let slowdown_for_curled = self.config.slowdown_for_curled_perimeters();
        let percents = dynamic_overhang_speed_percents(
            [
                over("overhang_1_4_speed", ref_speed),
                over("overhang_2_4_speed", ref_speed),
                over("overhang_3_4_speed", ref_speed),
                over("overhang_4_4_speed", ref_speed),
            ],
            abs("bridge_speed"),
            ref_speed,
            slowdown_for_curled,
        );

        let new_points = self.extrusion_quality_estimator.estimate_extrusion_quality(
            path,
            &percents,
            ref_speed as f32,
            speed as f32,
            slowdown_for_curled,
        );
        // "Ignore small speed variations (under 1mm/sec)".
        new_points
            .iter()
            .any(|p| (f64::from(p.speed) - speed).abs() > 1.)
            .then_some(new_points)
    }

    /// `check_overhang_fan(overlap, role)`, the lambda `GCode::_extrude` builds
    /// out of `overhang_fan_threshold`.
    ///
    /// The threshold is an enum, not a percentage of anything: its five named
    /// levels map onto overlap cut-offs 0.9 / 0.75 / 0.5 / 0.25 / 0.05, and
    /// `Overhang_threshold_none` (index 0) means "no overlap test at all -- run
    /// the fan over every external perimeter". A bridge or an overhang
    /// perimeter returns true whatever the threshold says.
    fn check_overhang_fan(&self, overlap: f32, role: ExtrusionRole) -> bool {
        if role == ExtrusionRole::BridgeInfill || role == ExtrusionRole::OverhangPerimeter {
            return true;
        }
        let filament_id = self.writer.filament().map(|f| f.id() as usize).unwrap_or(0);
        match get_at_i32(self.config.overhang_fan_threshold(), filament_id) {
            OVERHANG_THRESHOLD_NONE => is_external_perimeter(role),
            OVERHANG_THRESHOLD_1_4 => overlap <= 0.9,
            OVERHANG_THRESHOLD_2_4 => overlap <= 0.75,
            OVERHANG_THRESHOLD_3_4 => overlap <= 0.5,
            OVERHANG_THRESHOLD_4_4 => overlap <= 0.25,
            OVERHANG_THRESHOLD_BRIDGE => overlap <= 0.05,
            _ => false,
        }
    }

    /// `append_role_based_fan_marker(role, marker_prefix, fan_on)`.
    ///
    /// Edge-triggered: a `;_*_FAN_START` is emitted only when the role's flag
    /// was false and the matching `;_*_FAN_END` only when it was true, so a run
    /// of overhang points produces one pair, not one pair per point.
    fn append_role_based_fan_marker(
        &mut self,
        gcode: &mut String,
        role: ExtrusionRole,
        marker_prefix: &str,
        fan_on: bool,
    ) {
        debug_assert!(self.enable_cooling_markers);
        let slot = &mut self.is_role_based_fan_on[role as usize];
        if fan_on != *slot {
            *slot = fan_on;
            gcode.push(';');
            gcode.push_str(marker_prefix);
            gcode.push_str(if fan_on { "_FAN_START\n" } else { "_FAN_END\n" });
        }
    }

    /// `apply_role_based_fan_speed()`: the two role markers that do not depend
    /// on the overhang geometry. `support_material_interface_fan_speed` and
    /// `ironing_fan_speed` are both "-1 disables", so the marker only goes out
    /// for a non-negative value.
    fn apply_role_based_fan_speed(&mut self, gcode: &mut String, role: ExtrusionRole) {
        let filament_id = self.writer.filament().map(|f| f.id() as usize).unwrap_or(0);
        let supp = get_at_i32(self.config.support_material_interface_fan_speed(), filament_id);
        let ironing = get_at_i32(self.config.ironing_fan_speed(), filament_id);
        self.append_role_based_fan_marker(
            gcode,
            ExtrusionRole::SupportMaterialInterface,
            "_SUPP_INTERFACE",
            supp >= 0 && role == ExtrusionRole::SupportMaterialInterface,
        );
        self.append_role_based_fan_marker(
            gcode,
            ExtrusionRole::Ironing,
            "_IRONING",
            ironing >= 0 && role == ExtrusionRole::Ironing,
        );
    }

    /// The fan markers of the fixed-speed arm of `GCode::_extrude`, emitted
    /// immediately after its `G1 F`.
    fn fixed_speed_fan_markers(&mut self, gcode: &mut String, role: ExtrusionRole) {
        if !self.enable_cooling_markers {
            return;
        }
        let filament_id = self.writer.filament().map(|f| f.id() as usize).unwrap_or(0);
        if get_at_b(self.config.enable_overhang_bridge_fan(), filament_id) {
            let threshold = get_at_i32(self.config.overhang_fan_threshold(), filament_id);
            // BBS: `Overhang_threshold_none` means "force cooling for every
            // external perimeter".
            let on = (threshold == OVERHANG_THRESHOLD_NONE && is_external_perimeter(role))
                || role == ExtrusionRole::BridgeInfill
                || role == ExtrusionRole::OverhangPerimeter;
            self.append_role_based_fan_marker(gcode, ExtrusionRole::OverhangPerimeter, "_OVERHANG", on);
            self.append_role_based_fan_marker(
                gcode,
                ExtrusionRole::InternalBridgeInfill,
                "_INTERNAL_BRIDGE",
                role == ExtrusionRole::InternalBridgeInfill,
            );
        }
        self.apply_role_based_fan_speed(gcode, role);
    }

    /// The `else` arm of `GCode::_extrude`'s `if (!variable_speed)`: one `G1 F`
    /// per speed step, with the overhang fan markers re-evaluated at every
    /// point.
    ///
    /// Not ported from this arm: the adaptive-pressure-advance `PA_Change` tags
    /// (`adaptive_pressure_advance` is inert in this port) and the small-area
    /// infill flow compensator. Arc fitting is deliberately absent -- upstream
    /// skips it here too, because the speed changes mid-arc.
    #[allow(clippy::too_many_arguments)]
    fn extrude_variable_speed(
        &mut self,
        path: &ExtrusionPath,
        sloped: Option<&crate::extrusion_entity::ExtrusionPathSloped>,
        new_points: &[crate::gcode::extrusion_processor::ProcessedPoint],
        f: f64,
        e_per_mm: f64,
        description: &str,
        cooling_marker: &str,
        get_sloped_z: impl Fn(f64) -> f64,
    ) -> String {
        let mut gcode = String::new();
        let mut last_set_speed = f64::from(new_points[0].speed) * 60.0;

        // The scarf ramp follows the *resampled* polyline, not the original, so
        // its total length has to be measured over `new_points`.
        let total_length = if sloped.is_some() {
            crate::polyline::Polyline {
                points: new_points.iter().map(|p| p.p).collect(),
                fitting_result: Vec::new(),
            }
            .length()
                * crate::libslic3r::scaling_factor()
        } else {
            0.
        };

        gcode.push_str(&self.writer.set_speed(last_set_speed, "", cooling_marker));
        let mut prev = self.point_to_gcode_quantized(new_points[0].p);
        let filament_id = self.writer.filament().map(|f| f.id() as usize).unwrap_or(0);
        let enable_overhang_bridge_fan = get_at_b(self.config.enable_overhang_bridge_fan(), filament_id);
        let mut pre_fan_enabled = false;
        if self.enable_cooling_markers && enable_overhang_bridge_fan {
            pre_fan_enabled = self.check_overhang_fan(new_points[0].overlap, path.role());
        }
        // ORCA: separate internal-bridge fan speed control.
        if path.role() == ExtrusionRole::InternalBridgeInfill {
            pre_fan_enabled = true;
        }

        let mut path_length = 0.;
        for i in 1..new_points.len() {
            let processed_point = new_points[i];
            let pre_processed_point = new_points[i - 1];
            let p = self.point_to_gcode_quantized(processed_point.p);
            if self.enable_cooling_markers {
                if enable_overhang_bridge_fan {
                    let cur_fan_enabled = self.check_overhang_fan(processed_point.overlap, path.role());
                    self.append_role_based_fan_marker(
                        &mut gcode,
                        ExtrusionRole::OverhangPerimeter,
                        "_OVERHANG",
                        pre_fan_enabled && cur_fan_enabled,
                    );
                    pre_fan_enabled = cur_fan_enabled;
                    self.append_role_based_fan_marker(
                        &mut gcode,
                        ExtrusionRole::InternalBridgeInfill,
                        "_INTERNAL_BRIDGE",
                        path.role() == ExtrusionRole::InternalBridgeInfill,
                    );
                }
                self.apply_role_based_fan_speed(&mut gcode, path.role());
            }

            let line_length = (p - prev).norm();
            if line_length < EPSILON {
                continue;
            }
            path_length += line_length;
            let new_speed = f64::from(pre_processed_point.speed) * 60.0;

            // "Ignore small speed variations - emit a speed change only when the
            // delta between current and new is over 60 mm/min (1 mm/s); reset to
            // F when the delta to F is under that." The two arms are an
            // `else if`, and the order matters: a step that is both far from
            // `last_set_speed` and close to `F` takes the first and sets its own
            // speed, not `F`.
            if (last_set_speed - new_speed).abs() > 60. {
                gcode.push_str(&self.writer.set_speed(new_speed, "", cooling_marker));
                last_set_speed = new_speed;
            } else if (f * 60.0 - new_speed).abs() <= 60. {
                gcode.push_str(&self.writer.set_speed(f * 60.0, "", cooling_marker));
                last_set_speed = f * 60.0;
            }

            let (de, temp_description) =
                self.small_area_flow_compensation(path, line_length, e_per_mm * line_length, description);
            match sloped {
                None => {
                    gcode.push_str(&self.writer.extrude_to_xy(
                        p,
                        de,
                        &temp_description,
                        path.is_force_no_extrusion(),
                    ));
                }
                Some(s) => {
                    let slope = s.interpolate(path_length / total_length);
                    let dest3d = crate::point::Vec3d::new(p.x, p.y, get_sloped_z(slope.z_ratio));
                    gcode.push_str(&self.writer.extrude_to_xyz(
                        dest3d,
                        de * slope.e_ratio,
                        &temp_description,
                        path.is_force_no_extrusion(),
                    ));
                }
            }
            prev = p;
        }
        gcode
    }

    /// `GCode::_needSAFC(path)` (GCode.cpp:5791-5808): the compensator exists,
    /// `small_area_infill_flow_compensation` is on, and the path is of a kind
    /// whose pattern is a straight-line one -- rectilinear, aligned
    /// rectilinear, monotonic or monotonic line.
    ///
    /// Upstream's condition is `on_first_layer() && bottom_surface_pattern == p
    /// || role == erSolidInfill && internal_solid_infill_pattern == p || role ==
    /// erTopSolidInfill && top_surface_pattern == p`, and `&&` binds tighter
    /// than `||`: on the first layer a line-pattern bottom surface admits
    /// *every* role. [`SmallAreaInfillFlowCompensator::modify_flow`] still only
    /// changes solid, top and bottom infill.
    ///
    /// [`SmallAreaInfillFlowCompensator::modify_flow`]: crate::gcode::small_area_infill_flow_compensator::SmallAreaInfillFlowCompensator::modify_flow
    fn need_safc(&self, path: &ExtrusionPath) -> bool {
        use crate::print_config::InfillPattern;
        if self.small_area_infill_flow_compensator.is_none()
            || !self.config.small_area_infill_flow_compensation()
        {
            return false;
        }
        let supported = |p: InfillPattern| {
            matches!(
                p,
                InfillPattern::Rectilinear
                    | InfillPattern::AlignedRectilinear
                    | InfillPattern::Monotonic
                    | InfillPattern::MonotonicLine
            )
        };
        (self.on_first_layer() && supported(self.config.bottom_surface_pattern()))
            || (path.role() == ExtrusionRole::SolidInfill
                && supported(self.config.internal_solid_infill_pattern()))
            || (path.role() == ExtrusionRole::TopSolidInfill && supported(self.config.top_surface_pattern()))
    }

    /// The `if (_needSAFC(path))` step every extruding move of `_extrude` takes
    /// (GCode.cpp:6436-6444, 6477-6485, 6500-6508, 6625-6633): `dE` through
    /// the compensator, and -- with `gcode_comments` on and the value changed
    /// -- the old value appended to the move's comment.
    ///
    /// `description` is the comment the caller would have emitted, so it is
    /// already empty when full comments are off.
    fn small_area_flow_compensation<'a>(
        &self,
        path: &ExtrusionPath,
        line_length: f64,
        de: f64,
        description: &'a str,
    ) -> (f64, std::borrow::Cow<'a, str>) {
        if !self.need_safc(path) {
            return (de, std::borrow::Cow::Borrowed(description));
        }
        let old_e = de;
        let de = self
            .small_area_infill_flow_compensator
            .as_ref()
            .expect("need_safc checked it")
            .modify_flow(line_length, de, path.role());
        if self.config.gcode_comments() && self.writer.full_gcode_comment && old_e > 0. && old_e != de {
            let mut d = description.to_owned();
            let _ = write!(d, " | Old Flow Value: {old_e:.5} Length: {line_length:.5}");
            return (de, std::borrow::Cow::Owned(d));
        }
        (de, std::borrow::Cow::Borrowed(description))
    }

    /// `default_acceleration` / role acceleration, rounded like upstream's
    /// `(unsigned int) floor(value + 0.5)`.
    fn acceleration_for(&self, role: ExtrusionRole) -> u32 {
        let default_acceleration = self.config.default_acceleration();
        if default_acceleration <= 0. {
            return 0;
        }
        // The `else if` ladder of `GCode::_extrude`, in upstream's order: the
        // first branch whose option is non-zero *and* whose role predicate
        // matches wins. `first_layer_acceleration_over_raft` is `#if 0` upstream.
        let abs = |k: &str| self.config.get_abs_value(k).unwrap_or(0.);
        let bridge_acceleration = abs("bridge_acceleration");
        let sparse_infill_acceleration = abs("sparse_infill_acceleration");
        let internal_solid_infill_acceleration = abs("internal_solid_infill_acceleration");
        let v = if self.on_first_layer() && self.config.initial_layer_acceleration() > 0. {
            self.config.initial_layer_acceleration()
        } else if bridge_acceleration > 0. && is_bridge(role) {
            bridge_acceleration
        } else if sparse_infill_acceleration > 0. && role == ExtrusionRole::InternalInfill {
            sparse_infill_acceleration
        } else if internal_solid_infill_acceleration > 0. && role == ExtrusionRole::SolidInfill {
            internal_solid_infill_acceleration
        } else if self.config.outer_wall_acceleration() > 0. && is_external_perimeter(role) {
            self.config.outer_wall_acceleration()
        } else if self.config.inner_wall_acceleration() > 0. && is_internal_perimeter(role) {
            self.config.inner_wall_acceleration()
        } else if self.config.top_surface_acceleration() > 0. && is_top_surface(role) {
            self.config.top_surface_acceleration()
        } else {
            default_acceleration
        };
        (v + 0.5).floor() as u32
    }

    /// `GCode::_extrude`'s "adjust X Y jerk" ladder (GCode.cpp:5908-5923).
    ///
    /// `default_jerk` is the master gate: at 0 the ladder does not run, `jerk`
    /// stays at its initial 0 and `set_jerk_xy` emits nothing, so every
    /// per-role jerk is inert. Otherwise the first branch whose option is
    /// non-zero *and* whose role predicate matches wins, in upstream's order:
    /// `initial_layer_jerk` on layer 0 beats every role, and `top_surface_jerk`
    /// is tested before `infill_jerk`, so a top surface (which `is_infill` also
    /// matches) takes its own value when both are set.
    ///
    /// The value reaches the time estimate through the emitted `M205 X.. Y..`
    /// or `SET_VELOCITY_LIMIT SQUARE_CORNER_VELOCITY=`, which the G-code
    /// processor reads back like any other jerk command.
    fn jerk_for(&self, role: ExtrusionRole) -> f64 {
        let default_jerk = self.config.default_jerk();
        if default_jerk <= 0. {
            return 0.;
        }
        if self.on_first_layer() && self.config.initial_layer_jerk() > 0. {
            self.config.initial_layer_jerk()
        } else if self.config.outer_wall_jerk() > 0. && is_external_perimeter(role) {
            self.config.outer_wall_jerk()
        } else if self.config.inner_wall_jerk() > 0. && is_internal_perimeter(role) {
            self.config.inner_wall_jerk()
        } else if self.config.top_surface_jerk() > 0. && is_top_surface(role) {
            self.config.top_surface_jerk()
        } else if self.config.infill_jerk() > 0. && crate::extrusion_role::is_infill(role) {
            self.config.infill_jerk()
        } else {
            default_jerk
        }
    }

    // -- travel / retraction -----------------------------------------------

    /// `GCode::travel_to(point, role, comment, z)`.
    ///
    /// Ported: the `reduce_crossing_wall` detour through
    /// [`crate::gcode::avoid_crossing_perimeters`] and the re-test of
    /// `needs_retraction` on the detour. Not ported: the second avoid-crossing
    /// call upstream makes when a wipe has moved the nozzle during the retraction
    /// (this port's `retract` does not wipe yet, so `last_pos` cannot change
    /// there).
    ///
    /// `z` is upstream's defaulted `double z = DBL_MAX`: `None` means "use
    /// `m_nominal_z`", `Some` is a scarf ramp's start height.
    pub fn travel_to(&mut self, point: Point, role: ExtrusionRole, comment: &str, z: Option<f64>) -> String {
        //  The travel move is a line between the current position and the target
        //  point, expressed in print coordinates, so it needs translating by
        //  `origin` to become G-code coordinates.
        let mut travel = Polyline {
            points: vec![self.last_pos, point],
            fitting_result: Vec::new(),
        };
        let (mut needs_retraction, lift_type) = self.needs_retraction(&travel, role);

        let mut gcode = String::new();
        // Orca: we don't need to optimise for Klipper, as it is only set once.
        let (acceleration_to_set, jerk_to_set) = if self.on_first_layer() {
            (
                if self.config.default_acceleration() > 0. && self.config.initial_layer_acceleration() > 0. {
                    (self.config.initial_layer_acceleration() + 0.5).floor() as u32
                } else {
                    0
                },
                if self.config.default_jerk() > 0. && self.config.initial_layer_jerk() > 0. {
                    self.config.initial_layer_jerk()
                } else {
                    0.
                },
            )
        } else {
            // A short hop onto an external perimeter takes the *outer wall's*
            // acceleration and jerk, not the travel ones (GCode.cpp:7042-7058).
            // On a flavour without separate travel acceleration this is what
            // makes the pair a single `M204`: `set_travel_acceleration` and
            // `set_print_acceleration` share `m_last_acceleration` there, so
            // setting the wall's figure here leaves `_extrude`'s own call with
            // nothing to say. Miss the branch and the file carries both an
            // `M204 S<travel>` and an `M204 S<outer wall>` per wall transition
            // -- measured as 98 extra `M204 S10000` lines on the P1S cube with
            // `default_acceleration = 6000`.
            let short_hop_to_outer_wall = {
                let id = self.writer.filament().map(|f| f.id() as usize).unwrap_or(0);
                let min = self.config.retraction_minimum_travel();
                let min = if min.is_empty() {
                    0.
                } else {
                    min[id.min(min.len() - 1)]
                };
                role == ExtrusionRole::ExternalPerimeter && travel.length() < scaled(min) as f64
            };
            (
                if self.config.default_acceleration() > 0. {
                    if short_hop_to_outer_wall {
                        if self.config.outer_wall_acceleration() > 0. {
                            (self.config.outer_wall_acceleration() + 0.5).floor() as u32
                        } else {
                            0
                        }
                    } else if self.config.travel_acceleration() > 0. {
                        (self.config.travel_acceleration() + 0.5).floor() as u32
                    } else {
                        0
                    }
                } else {
                    0
                },
                if self.config.default_jerk() > 0. {
                    if short_hop_to_outer_wall {
                        if self.config.outer_wall_jerk() > 0. {
                            self.config.outer_wall_jerk()
                        } else {
                            0.
                        }
                    } else if self.config.travel_jerk() > 0. {
                        self.config.travel_jerk()
                    } else {
                        0.
                    }
                } else {
                    0.
                },
            )
        };
        if self.writer.gcode_flavor() == GCodeFlavor::Klipper {
            if let Ok(s) = self.writer.set_accel_and_jerk(acceleration_to_set, jerk_to_set) {
                gcode.push_str(&s);
            }
        } else {
            gcode.push_str(&self.writer.set_travel_acceleration(acceleration_to_set));
            gcode.push_str(&self.writer.set_jerk_xy(jerk_to_set));
        }

        // If a retraction would be needed, try to use `reduce_crossing_wall` to
        // plan a multi-hop travel path inside the configuration space.
        //
        // Upstream also guards on `m_writer.is_current_position_clear()`, the BBS
        // "don't detour while the current position is unclear" flag, which this
        // writer does not track.
        if self.config.reduce_crossing_wall()
            && !self.avoid_crossing_perimeters.disabled_once()
            && self.avoid_crossing_layer_ready
        {
            let ctx = crate::gcode::avoid_crossing_perimeters::TravelContext {
                is_support_layer: false,
                origin: self.origin,
                last_pos: self.last_pos,
                z_lift_enabled: {
                    let id = self.writer.filament().map(|f| f.id() as usize).unwrap_or(0);
                    let z_hop = self.config.z_hop();
                    !z_hop.is_empty() && z_hop[id.min(z_hop.len() - 1)] > 0.
                },
                max_travel_detour_distance: self.config.max_travel_detour_distance(),
            };
            let (detour, _could_be_wipe_disabled) = self.avoid_crossing_perimeters.travel_to(&ctx, point);
            travel = detour;
            // Check again whether the new travel path still needs a retraction.
            let (nr, _) = self.needs_retraction(&travel, role);
            needs_retraction = nr;
        }

        // Re-allow `reduce_crossing_wall` for the next travel moves.
        self.avoid_crossing_perimeters.reset_once_modifiers();

        if needs_retraction {
            gcode.push_str(&self.retract(false, false, lift_type, false, role));
        }

        // Use G1 because we rely on paths being straight (G0 may make a
        // non-straight move).
        //
        // Orca uses `travel_to_xyz`, not `travel_to_xy`, so the travel also
        // carries the layer's Z: `change_layer` has already written the new Z
        // into the writer's position, so only the `force_z` flag
        // (`m_need_change_layer_lift_z`) makes the Z actually appear on the
        // wire. Emitting XY only here is what suppressed every Z move.
        let points = travel.points.clone();
        if points.len() >= 2 {
            if points.len() == 2 {
                // No extra movements emitted by avoid_crossing_perimeters:
                // simply move to the end point, with the Z change.
                let dest2d = self.point_to_gcode(*points.last().unwrap());
                let dest3d = crate::point::Vec3d::new(dest2d.x, dest2d.y, z.unwrap_or(self.nominal_z));
                let force_z = self.need_change_layer_lift_z;
                gcode.push_str(&self.writer.travel_to_xyz(dest3d, comment, force_z));
                self.need_change_layer_lift_z = false;
            } else {
                // Extra movements emitted by avoid_crossing_perimeters: lift Z
                // to the layer height on the first hop, stay flat in between,
                // and apply the scarf ramp's Z on the very last point.
                let last = points.len() - 1;
                for (i, &p) in points.iter().enumerate().skip(1) {
                    let dst = self.point_to_gcode(p);
                    if i == 1 {
                        let dest3d = crate::point::Vec3d::new(dst.x, dst.y, self.nominal_z);
                        let force_z = self.need_change_layer_lift_z;
                        gcode.push_str(&self.writer.travel_to_xyz(dest3d, comment, force_z));
                        self.need_change_layer_lift_z = false;
                    } else if let (Some(z), true) = (z, i == last) {
                        // Apply the z ratio for the very last point.
                        let dest3d = crate::point::Vec3d::new(dst.x, dst.y, z);
                        gcode.push_str(&self.writer.travel_to_xyz(dest3d, comment, false));
                    } else {
                        // For all points in between, no z change.
                        gcode.push_str(&self.writer.travel_to_xy(dst, comment));
                    }
                }
            }
            self.set_last_pos(*points.last().unwrap());
        }
        gcode
    }

    /// Seed the support-layer snapshot the way `process_layer` does, for tests
    /// that drive [`Self::needs_retraction`]'s support arm without a `Print`.
    /// `is_object_layer` stands in for upstream's failed `dynamic_cast`: a layer
    /// carrying an object part is not a `SupportLayer`, so the arm is skipped.
    #[cfg(test)]
    pub(crate) fn set_support_layer_for_test(
        &mut self,
        support_islands: crate::expolygon::ExPolygons,
        base_areas: crate::expolygon::ExPolygons,
        is_inner_tree: bool,
        is_object_layer: bool,
    ) {
        self.support_layer_islands = if is_object_layer {
            None
        } else {
            Some(SupportIslands {
                support_islands,
                base_areas,
                is_inner_tree,
            })
        };
    }

    /// `GCode::needs_retraction(travel, role, lift_type)`.
    ///
    /// Ported: the `retraction_minimum_travel` threshold, the forced retraction
    /// on leaving an external or overhang perimeter, the two support-island
    /// skips, `reduce_infill_retraction`, and the lift type selection.
    ///
    /// The branch *order* is load-bearing and is upstream's. The forced
    /// retraction comes first, so it wins over `reduce_infill_retraction`: a
    /// travel that leaves an external perimeter retracts even when it stays
    /// inside an internal island the whole way.
    pub fn needs_retraction(&self, travel: &Polyline, role: ExtrusionRole) -> (bool, LiftType) {
        let id = self.writer.filament().map(|f| f.id() as usize).unwrap_or(0);
        let min = self.config.retraction_minimum_travel();
        let min = if min.is_empty() {
            0.
        } else {
            min[id.min(min.len() - 1)]
        };
        if travel.length() < scaled(min) as f64 {
            // skip retraction if the move is shorter than the configured threshold
            return (false, LiftType::NormalLift);
        }

        // BBS: force to retract when leaving from external perimeter for a long
        // travel. `is_perimeter(role) && role != erPerimeter` is "external or
        // overhang perimeter", spelled the way upstream spells it.
        let last = self.last_processor_extrusion_role;
        if is_perimeter(last) && last != ExtrusionRole::Perimeter {
            return (true, self.retraction_lift_type(travel));
        }

        if role == ExtrusionRole::SupportMaterial || role == ExtrusionRole::SupportTransition {
            if let Some(support) = &self.support_layer_islands {
                // FIXME support_layer->support_islands.contains should use some
                // search structure!
                for support_island in &support.support_islands {
                    // Skip retraction if this is a travel move inside a support
                    // material island. FIXME: not retracting over a long path may
                    // cause oozing, which in turn may result in missing material
                    // at the end of the extrusion path!
                    if support_island.contains_polyline(travel) {
                        return (false, LiftType::NormalLift);
                    }
                }
                // Reduce the retractions in lightning infills for tree support.
                if support.is_inner_tree {
                    for area in &support.base_areas {
                        if area.contains_polyline(travel) {
                            return (false, LiftType::NormalLift);
                        }
                    }
                }
            }
        }

        // BBS: need retract when long moving to print perimeter to avoid
        // dropping of material.
        if !is_perimeter(role)
            && self.config.reduce_infill_retraction()
            // `m_layer != nullptr`.
            && self.layer_id.is_some()
            && self.config.sparse_infill_density() > 0.
            && self
                .retract_when_crossing_perimeters
                .travel_inside_internal_regions(travel)
        {
            // Skip retraction if travel is contained in an internal slice *and*
            // internal infill is enabled (so that stringing is entirely not
            // visible).
            return (false, LiftType::NormalLift);
        }

        (true, self.retraction_lift_type(travel))
    }

    /// `GCode::retract(toolchange, is_last_retraction, lift_type, apply_instantly, role)`.
    ///
    /// `apply_instantly` is new in v2.3.2 (`21399999f`) and chooses between
    /// [`GCodeWriter::eager_lift`] -- the lift is written here and now -- and the
    /// old `lazy_lift`, which only records the request for the next travel to
    /// carry out. Every caller that retracts in order to *inject* G-code (a
    /// timelapse stop, a wrapping-detection stop, a filament change, a wipe-tower
    /// tool change) passes `true`, because the injected block has to run with the
    /// nozzle already clear of the part. The callers that retract as part of
    /// ordinary motion -- the layer change, `travel_to`, the end of the file --
    /// still pass `false`.
    ///
    /// This is visible in the file: see [`GCodeWriter::eager_lift`] for why the
    /// eager spiral's `I`/`J` is constant where the lazy one's is not.
    pub fn retract(
        &mut self,
        toolchange: bool,
        is_last_retraction: bool,
        lift_type: LiftType,
        apply_instantly: bool,
        _role: ExtrusionRole,
    ) -> String {
        let mut gcode = String::new();
        if self.writer.filament().is_none() {
            return gcode;
        }

        // Wipe, if it is enabled for this filament, we have a stored wipe path
        // and the wipe distance is non-zero.
        let fid = self.writer.filament().map(|f| f.id() as usize).unwrap_or(0);
        let wipe = self.config.wipe();
        let wipe_enabled = !wipe.is_empty() && wipe[fid.min(wipe.len() - 1)] != 0;
        let wipe_distance = get_at_f64(self.config.wipe_distance(), fid);
        if wipe_enabled && self.wipe.has_path() && scale_(wipe_distance) > scaled_epsilon() {
            let values = {
                let f = self.writer.filament().expect("checked above");
                let retraction_length = if toolchange {
                    f.retract_length_toolchange()
                } else {
                    f.retraction_length()
                };
                let retract_before_wipe = f.retract_before_wipe();
                let retraction_speed = get_at_f64(self.config.retraction_speed(), fid);
                self.wipe.calculate_wipe_retraction_lengths(
                    self.last_pos,
                    retraction_length,
                    retract_before_wipe,
                    scale_(wipe_distance),
                    retraction_speed,
                    self.wipe_speed(),
                )
            };
            gcode.push_str(&if toolchange {
                self.writer
                    .retract_for_toolchange(true, values.retract_length_before_wipe)
            } else {
                self.writer.retract(true, values.retract_length_before_wipe)
            });
            gcode.push_str(&self.wipe_move(
                values.retract_length_during_wipe,
                wipe_distance,
                is_last_retraction,
            ));
        }

        //  The writer decides whether an actual retraction is needed (the
        //  extruder might already be retracted fully or partially).
        gcode.push_str(&if toolchange {
            self.writer.retract_for_toolchange(false, 0.)
        } else {
            self.writer.retract(false, 0.)
        });
        gcode.push_str(&self.writer.reset_e(false));

        let needs_lift = toolchange
            || self
                .writer
                .filament()
                .map(|f| f.retraction_length() > 0.)
                .unwrap_or(false)
            || self.config.use_firmware_retraction();
        // Orca: check whether we should and can lift (roughly from SuperSlicer).
        // `RetractLiftEnforceType`: 0 all surfaces, 1 top only, 2 bottom only,
        // 3 top and bottom.
        let retract_lift_type = get_at_i32(self.config.retract_lift_enforce(), fid);
        let last_fill_extrusion_role_top_infill = matches!(
            self.last_notgapfill_extrusion_role,
            ExtrusionRole::TopSolidInfill | ExtrusionRole::Ironing
        );
        let can_lift = match retract_lift_type {
            // rletAllSurfaces.
            0 => true,
            // rletBottomOnly / rletTopAndBottom, on the bottom layer.
            2 | 3 if self.layer_index == 0 => true,
            // rletTopOnly / rletTopAndBottom, anywhere else.
            1 | 3 => last_fill_extrusion_role_top_infill,
            _ => false,
        };
        if needs_lift && can_lift {
            if apply_instantly {
                gcode.push_str(&self.writer.eager_lift(lift_type));
            } else {
                gcode.push_str(&self.writer.lift(lift_type, self.spiral_vase.is_some()));
            }
        }
        gcode
    }

    /// `Wipe::wipe(gcodegen, length, toolchange, is_last)`, less the parts that
    /// only read `gcodegen`: the wipe path is walked here because it needs the
    /// writer, `last_pos` and `point_to_gcode`, exactly as upstream's method
    /// reaches back into the generator for them.
    fn wipe_move(&mut self, length: f64, wipe_distance: f64, is_last: bool) -> String {
        let mut gcode = String::new();
        // SoftFever: a length of 0 is allowed (100% retract before wipe); a
        // negative one means "no wipe at all".
        if length < 0. {
            return gcode;
        }
        let wipe_speed = self.wipe_speed();

        // Take the stored wipe path and replace its first point with the
        // current actual position; they can differ, e.g. after loop clipping.
        let mut wipe_path = self.wipe.wipe_path_from(self.last_pos);
        let mut wipe_dist = scale_(wipe_distance);
        wipe_path.clip_end(wipe_path.length() - wipe_dist);

        if !wipe_path.points.is_empty() {
            // BBS: handle the short path case, and avoid dividing by zero.
            if wipe_path.length() < wipe_dist {
                wipe_dist = wipe_path.length();
                if wipe_dist < EPSILON {
                    wipe_dist = EPSILON;
                }
            }
            let _ = writeln!(gcode, ";{}", self.reserved_tag(ETags::WipeStart));
            // BBS: the cooling markers are not needed on the last wipe, because
            // no further cooling layer will clean the `_WIPE` up.
            let cooling_mark = if self.enable_cooling_markers && !is_last {
                ";_WIPE"
            } else {
                ""
            };
            gcode.push_str(&self.writer.set_speed(wipe_speed * 60., "", cooling_mark));
            for line in wipe_path.lines() {
                let segment_length = line.length();
                let de = length * (segment_length / wipe_dist);
                let dst = self.point_to_gcode(line.b);
                gcode.push_str(&self.writer.extrude_to_xy(dst, -de, "wipe and retract", false));
            }
            let _ = writeln!(gcode, ";{}", self.reserved_tag(ETags::WipeEnd));
            let last = *wipe_path.points.last().expect("non-empty");
            self.set_last_pos(last);
        }

        // Prevent wiping again on the same path.
        self.wipe.reset_path();
        gcode
    }

    /// The wipe speed both `Wipe::wipe` and `Wipe::calculateWipeRetractionLengths`
    /// compute: `config.get_abs_value("wipe_speed")` (a percentage of
    /// `travel_speed`), overridden by the *current* feedrate when
    /// `role_based_wipe_speed` is set, and never below 10 mm/s.
    fn wipe_speed(&self) -> f64 {
        let mut speed = if self.config.role_based_wipe_speed() {
            self.writer.get_current_speed() / 60.0
        } else {
            self.config.wipe_speed().get_abs_value(self.config.travel_speed())
        };
        if speed < 10. {
            speed = 10.;
        }
        speed
    }

    /// `GCode::unretract()`.
    pub fn unretract(&mut self) -> String {
        let a = self.writer.unlift();
        let b = self.writer.unretract();
        a + &b
    }

    /// `GCode::set_extruder(new_filament_id, print_z, by_object)`.
    ///
    /// Without a `Print` in hand, so `outer_wall_volumetric_speed` reads 0 in
    /// `change_filament_gcode`; the export itself calls [`Self::set_extruder_in`].
    /// Not ported: the ooze prevention temperature dance.
    ///
    /// **The single-extruder branch is unreachable on this port's own driver,
    /// and it is unreachable upstream too** — that is not a gap, it is the
    /// structure. `_do_export` calls `m_writer.init_extruder(...)` right after
    /// the machine start G-code (GCode.cpp:2805), which makes `need_toolchange`
    /// answer "no" for filament 0 forever after, so the
    /// `file.write(this->set_extruder(initial_extruder_id, 0.))` that follows at
    /// GCode.cpp:2873 returns the empty string on every single-filament print.
    /// A single-filament print therefore gets its `filament_start_gcode` from
    /// the 2805 block in [`Self::export_to_string`], never from here, and it
    /// gets no `set_pressure_advance` at all. The branch is kept faithful
    /// anyway, because it does fire when `init_extruder` could not install a
    /// filament and for the multi-filament orderings this driver will grow.
    pub fn set_extruder(&mut self, new_filament_id: u32, print_z: f64) -> String {
        self.set_extruder_in(None, new_filament_id, print_z, false)
    }

    /// `GCode::set_extruder(new_filament_id, print_z, by_object)` with upstream's
    /// `m_print` passed in (GCode.cpp:7064-7352).
    pub fn set_extruder_in(
        &mut self,
        print: Option<&Print>,
        new_filament_id: u32,
        print_z: f64,
        by_object: bool,
    ) -> String {
        let new_extruder_id = self.get_extruder_id(new_filament_id);
        if !self.writer.need_toolchange(new_filament_id) {
            return String::new();
        }
        if !self.writer.multiple_extruders {
            let mut gcode = String::new();
            // "if we are running a single-extruder setup, just set the extruder
            // and return nothing". The order is filament start G-code, then the
            // pressure advance, then the `T` command -- `toolchange` is what
            // installs the new filament on the writer, so no `init_extruder`
            // here.
            let id = new_filament_id as usize;
            self.placeholder_parser
                .set_int("current_extruder", new_filament_id as i32);
            self.placeholder_parser.set_float(
                "retraction_distance_when_ec",
                get_at_f64(self.config.retraction_distances_when_ec(), id),
            );
            self.placeholder_parser.set_bool(
                "long_retraction_when_ec",
                get_at_b(self.config.long_retractions_when_ec(), id),
            );
            let start = get_at_str(self.config.filament_start_gcode(), id);
            if !start.is_empty() {
                let mut cfg = DynamicConfig::new();
                cfg.set_key_value("layer_num", ConfigOption::Int(self.layer_index));
                cfg.set_key_value(
                    "layer_z",
                    ConfigOption::Float(self.writer.get_position().z - self.config.z_offset()),
                );
                cfg.set_key_value("max_layer_z", ConfigOption::Float(self.max_layer_z as f64));
                cfg.set_key_value("filament_extruder_id", ConfigOption::Int(new_filament_id as i32));
                cfg.set_key_value(
                    "retraction_distance_when_cut",
                    ConfigOption::Float(get_at_f64(self.config.retraction_distances_when_cut(), id)),
                );
                cfg.set_key_value(
                    "long_retraction_when_cut",
                    ConfigOption::Bool(get_at_b(self.config.long_retractions_when_cut(), id)),
                );
                let s = self.placeholder_parser_process_over(
                    "filament_start_gcode",
                    &start,
                    new_filament_id,
                    Some(&cfg),
                );
                gcode.push_str(&s);
                ensure_newline(&mut gcode);
            }
            gcode.push_str(&self.pressure_advance_gcode(new_filament_id));
            gcode.push_str(&self.writer.toolchange(new_filament_id));
            return gcode;
        }
        // "BBS. Should be placed before retract."
        self.toolchange_count += 1;

        // "prepend retraction on the current extruder"
        let mut gcode = self.retract(true, false, LiftType::NormalLift, false, ExtrusionRole::None);

        // "Always reset the extrusion path, even if the tool change retract is set
        // to zero."
        self.wipe.reset_path();

        // "BBS: insert skip object label before change filament while by object"
        if by_object {
            self.writer.add_object_change_labels(&mut gcode);
        }

        if let Some(old_filament_id) = self.writer.filament().map(|f| f.id()) {
            // "Process the custom filament_end_gcode. set_extruder() is only called
            // if there is no wipe tower so it should not be injected twice."
            let filament_end_gcode = get_at_str(self.config.filament_end_gcode(), old_filament_id as usize);
            if !filament_end_gcode.is_empty() {
                let mut cfg = DynamicConfig::new();
                cfg.set_key_value("layer_num", ConfigOption::Int(self.layer_index));
                cfg.set_key_value(
                    "layer_z",
                    ConfigOption::Float(self.writer.get_position().z - self.config.z_offset()),
                );
                cfg.set_key_value("max_layer_z", ConfigOption::Float(self.max_layer_z as f64));
                cfg.set_key_value(
                    "filament_extruder_id",
                    ConfigOption::Int(self.get_extruder_id(old_filament_id) as i32),
                );
                gcode.push_str(&self.placeholder_parser_process_over(
                    "filament_end_gcode",
                    &filament_end_gcode,
                    old_filament_id,
                    Some(&cfg),
                ));
                ensure_newline(&mut gcode);
            }
        }

        // Not ported: `m_ooze_prevention.pre_toolchange`.

        // BBS
        let nf = new_filament_id as usize;
        let new_retract_length = get_at_f64(self.config.retraction_length(), nf) as f32;
        let new_retract_length_toolchange = get_at_f64(self.config.retract_length_toolchange(), nf) as f32;
        let mut new_filament_temp = if self.on_first_layer() {
            get_at_i32(self.config.nozzle_temperature_initial_layer(), nf)
        } else {
            get_at_i32(self.config.nozzle_temperature(), nf)
        };
        // "BBS: if print_z == 0 use first layer temperature"
        if print_z.abs() < EPSILON {
            new_filament_temp = get_at_i32(self.config.nozzle_temperature_initial_layer(), nf);
        }

        let nozzle_pos = self.writer.get_position();
        let filament_area = ((std::f32::consts::PI / 4.0) as f64
            * get_at_f64(self.config.filament_diameter(), nf).powi(2)) as f32;
        // "BBS: add handling for filament change in start gcode"
        let mut old_filament_id: i32 = -1;
        let (
            old_retract_length,
            old_retract_length_toolchange,
            wipe_volume,
            old_filament_temp,
            old_filament_e_feedrate,
        );
        if self.writer.filament().is_some() || self.start_gcode_filament != -1 {
            let flush_matrix: Vec<f32> = crate::gcode::tool_ordering::get_flush_volumes_matrix(
                self.config.flush_volumes_matrix(),
                new_extruder_id,
                self.config.nozzle_diameter().len(),
            )
            .iter()
            .map(|v| *v as f32)
            .collect();
            // "if is multi_extruder only use the fist extruder matrix"
            let number_of_extruders = self.config.filament_colour().len();

            old_filament_id = self
                .writer
                .filament()
                .map(|f| f.id() as i32)
                .unwrap_or(self.start_gcode_filament);
            let old_extruder_id = match self.writer.filament() {
                Some(f) => f.extruder_id() as usize,
                None => self.get_extruder_id(self.start_gcode_filament.max(0) as u32),
            };
            let of = old_filament_id.max(0) as usize;

            old_retract_length = get_at_f64(self.config.retraction_length(), of) as f32;
            old_retract_length_toolchange = get_at_f64(self.config.retract_length_toolchange(), of) as f32;
            old_filament_temp = if self.on_first_layer() {
                get_at_i32(self.config.nozzle_temperature_initial_layer(), of)
            } else {
                get_at_i32(self.config.nozzle_temperature(), of)
            };

            // "During the filament change, the extruder will extrude an extra
            // length of grab_length for the corresponding detection, so the purge
            // can reduce this length."
            let grab_purge_volume = get_at_f64(self.config.grab_length(), new_extruder_id) as f32 * 2.4;
            let flush_multiplier = get_at_f64(self.config.flush_multiplier(), new_extruder_id) as f32;
            let flush_at = |i: usize| flush_matrix.get(i).copied().unwrap_or(0.);
            let mut volume = if old_extruder_id != new_extruder_id {
                // "calc flush volume between the same extruder id"
                match self.writer.filament_at(new_extruder_id).map(|f| f.id() as usize) {
                    None => 0.,
                    Some(old_in_new) => flush_at(old_in_new * number_of_extruders + nf) * flush_multiplier,
                }
            } else {
                flush_at(of * number_of_extruders + nf) * flush_multiplier
            };
            volume = (volume - grab_purge_volume).max(0.);
            wipe_volume = volume;

            let mut e_feedrate = (60.0 * get_at_f64(self.config.filament_max_volumetric_speed(), of)
                / filament_area as f64) as i32;
            if e_feedrate == 0 {
                e_feedrate = 100;
            }
            old_filament_e_feedrate = e_feedrate;
            // "BBS: must clean m_start_gcode_filament"
            self.start_gcode_filament = -1;
        } else {
            old_retract_length = 0.;
            old_retract_length_toolchange = 0.;
            old_filament_temp = 0;
            wipe_volume = 0.;
            old_filament_e_feedrate = 200;
        }
        let wipe_length = wipe_volume / filament_area;
        let mut new_filament_e_feedrate = (60.0 * get_at_f64(self.config.filament_max_volumetric_speed(), nf)
            / filament_area as f64) as i32;
        if new_filament_e_feedrate == 0 {
            new_filament_e_feedrate = 100;
        }

        // "set volumetric speed of outer wall, ignore per object, just use default
        // setting"
        let outer_wall_volumetric_speed = print
            .map(|p| outer_wall_volumetric_speed(&self.config, p, nf))
            .unwrap_or(0.) as f32;
        let wipe_avoid_pos_x = 110.0f32;
        let mut dyn_config = DynamicConfig::new();
        dyn_config.set_key_value(
            "outer_wall_volumetric_speed",
            ConfigOption::Float(outer_wall_volumetric_speed as f64),
        );
        dyn_config.set_key_value("previous_extruder", ConfigOption::Int(old_filament_id));
        dyn_config.set_key_value("next_extruder", ConfigOption::Int(new_filament_id as i32));
        dyn_config.set_key_value("layer_num", ConfigOption::Int(self.layer_index));
        dyn_config.set_key_value("layer_z", ConfigOption::Float(print_z));
        dyn_config.set_key_value("max_layer_z", ConfigOption::Float(self.max_layer_z as f64));
        dyn_config.set_key_value(
            "relative_e_axis",
            ConfigOption::Bool(self.config.use_relative_e_distances()),
        );
        dyn_config.set_key_value(
            "toolchange_count",
            ConfigOption::Int(self.toolchange_count as i32),
        );
        // "BBS: fan speed is useless placeholer now, but we don't remove it to
        // avoid slicing error in old change_filament_gcode in old 3MF"
        dyn_config.set_key_value("fan_speed", ConfigOption::Int(0));
        dyn_config.set_key_value(
            "old_retract_length",
            ConfigOption::Float(old_retract_length as f64),
        );
        dyn_config.set_key_value(
            "new_retract_length",
            ConfigOption::Float(new_retract_length as f64),
        );
        dyn_config.set_key_value(
            "old_retract_length_toolchange",
            ConfigOption::Float(old_retract_length_toolchange as f64),
        );
        dyn_config.set_key_value(
            "new_retract_length_toolchange",
            ConfigOption::Float(new_retract_length_toolchange as f64),
        );
        dyn_config.set_key_value("old_filament_temp", ConfigOption::Int(old_filament_temp));
        dyn_config.set_key_value("new_filament_temp", ConfigOption::Int(new_filament_temp));
        dyn_config.set_key_value("x_after_toolchange", ConfigOption::Float(nozzle_pos.x));
        dyn_config.set_key_value("y_after_toolchange", ConfigOption::Float(nozzle_pos.y));
        dyn_config.set_key_value("z_after_toolchange", ConfigOption::Float(nozzle_pos.z));
        dyn_config.set_key_value(
            "first_flush_volume",
            ConfigOption::Float((wipe_length / 2.0) as f64),
        );
        dyn_config.set_key_value(
            "second_flush_volume",
            ConfigOption::Float((wipe_length / 2.0) as f64),
        );
        dyn_config.set_key_value(
            "old_filament_e_feedrate",
            ConfigOption::Int(old_filament_e_feedrate),
        );
        dyn_config.set_key_value(
            "new_filament_e_feedrate",
            ConfigOption::Int(new_filament_e_feedrate),
        );
        let tp = self.travel_points;
        dyn_config.set_key_value("travel_point_1_x", ConfigOption::Float(tp[0].x as f32 as f64));
        dyn_config.set_key_value("travel_point_1_y", ConfigOption::Float(tp[0].y as f32 as f64));
        dyn_config.set_key_value("travel_point_2_x", ConfigOption::Float(tp[1].x as f32 as f64));
        dyn_config.set_key_value("travel_point_2_y", ConfigOption::Float(tp[1].y as f32 as f64));
        dyn_config.set_key_value("travel_point_3_x", ConfigOption::Float(tp[2].x as f32 as f64));
        dyn_config.set_key_value("travel_point_3_y", ConfigOption::Float(tp[2].y as f32 as f64));
        dyn_config.set_key_value("wipe_avoid_perimeter", ConfigOption::Bool(false));
        dyn_config.set_key_value("wipe_avoid_pos_x", ConfigOption::Float(wipe_avoid_pos_x as f64));

        let (flush_v_speed, flush_temps) =
            wipe_tower_integration::flush_speeds_and_temperatures(&self.config);
        dyn_config.set_key_value("flush_volumetric_speeds", ConfigOption::floats(flush_v_speed));
        dyn_config.set_key_value("flush_temperatures", ConfigOption::ints(flush_temps));
        dyn_config.set_key_value("flush_length", ConfigOption::Float(wipe_length as f64));
        wipe_tower_integration::set_flush_lengths(&mut dyn_config, wipe_volume, wipe_length);

        // "Process the custom change_filament_gcode."
        // "Move the lift gcode here which is in the change_filament_gcode originally"
        let change_filament_gcode =
            self.retract(false, false, LiftType::SpiralLift, true, ExtrusionRole::None)
                + self.config.change_filament_gcode();

        let mut toolchange_gcode_parsed = String::new();
        // "Orca: Ignore change_filament_gcode if is the first call for a tool
        // change and manual_filament_change is enabled"
        if !change_filament_gcode.is_empty()
            && !(self.config.manual_filament_change() && self.toolchange_count == 1)
        {
            dyn_config.set_key_value("toolchange_z", ConfigOption::Float(print_z));
            toolchange_gcode_parsed = self.placeholder_parser_process_over(
                "change_filament_gcode",
                &change_filament_gcode,
                new_filament_id,
                Some(&dyn_config),
            );
            ensure_newline(&mut toolchange_gcode_parsed);
            gcode.push_str(&toolchange_gcode_parsed);

            // BBS
            // "gcode writer doesn't know where the extruder is and whether fan
            // speed is changed after inserting tool change gcode. Set this flag so
            // that normal lift will be used the first time after tool change."
            gcode.push_str(";_FORCE_RESUME_FAN_SPEED\n");
            self.writer.set_current_position_clear(false);
            // "BBS: check whether custom gcode changes the z position. Update if
            // changed"
            if let Some(z) = wipe_tower_integration::get_last_z_from_gcode(&toolchange_gcode_parsed) {
                let mut pos = self.writer.get_position();
                pos.z = z;
                self.writer.set_position(pos);
            }
        }

        // "BBS. Reset old extruder E-value. Keep retract length because Custom
        // GCode will guarantee retract length be the same as toolchange"
        if self.config.single_extruder_multi_material() {
            self.writer.reset_e(false);
        }

        // "BBS: don't add T[next extruder] if there is no T cmd on filament change.
        // We inform the writer about what is happening, but we may not use the
        // resulting gcode."
        let toolchange_command = self.writer.toolchange(new_filament_id);
        if !wipe_tower_integration::custom_gcode_changes_tool(
            &toolchange_gcode_parsed,
            &self.writer.toolchange_prefix(),
            new_filament_id,
        ) {
            gcode.push_str(&toolchange_command);
        }
        // else: "user provided his own toolchange gcode, no need to do anything"

        // "Set the temperature if the wipe tower didn't (not needed for
        // non-single extruder MM)"
        if self.config.single_extruder_multi_material() && !self.config.enable_prime_tower() {
            let temp = if self.layer_index <= 0 {
                get_at_i32(self.config.nozzle_temperature_initial_layer(), nf)
            } else {
                get_at_i32(self.config.nozzle_temperature(), nf)
            };
            gcode.push_str(&self.writer.set_temperature(temp.max(0) as u32, false, -1));
        }

        self.set_current_filament_placeholders(new_filament_id);

        // "Append the filament start G-code."
        let filament_start_gcode = get_at_str(self.config.filament_start_gcode(), nf);
        if !filament_start_gcode.is_empty() {
            // "Process the filament_start_gcode for the new filament."
            let mut cfg = DynamicConfig::new();
            cfg.set_key_value("layer_num", ConfigOption::Int(self.layer_index));
            cfg.set_key_value(
                "layer_z",
                ConfigOption::Float(self.writer.get_position().z - self.config.z_offset()),
            );
            cfg.set_key_value("max_layer_z", ConfigOption::Float(self.max_layer_z as f64));
            cfg.set_key_value("filament_extruder_id", ConfigOption::Int(new_filament_id as i32));
            gcode.push_str(&self.placeholder_parser_process_over(
                "filament_start_gcode",
                &filament_start_gcode,
                new_filament_id,
                Some(&cfg),
            ));
            ensure_newline(&mut gcode);
        }
        // Not ported: `m_ooze_prevention.post_toolchange`.

        gcode.push_str(&self.pressure_advance_gcode(new_filament_id));
        // "Orca: tool changer or IDEX's firmware may change Z position, so we set
        // it to unknown/undefined"
        self.last_pos_defined = false;

        gcode
    }

    /// The wipe-tower half of `process_layer`'s per-extruder tool change
    /// (GCode.cpp:4733-4758): unless the tower has nothing for this extruder,
    /// the traditional-timelapse stop, then `WipeTowerIntegration::tool_change`.
    fn wipe_tower_layer_tool_change(
        &mut self,
        wt: &mut wipe_tower_integration::WipeTowerIntegration,
        print: &Print,
        extruder_id: u32,
        is_last_extruder: bool,
        timelapse: &mut TimelapseStop,
        gcode: &mut String,
    ) -> Result<String, SlicingError> {
        if wt.is_empty_wipe_tower_gcode(self, extruder_id as i32, is_last_extruder)? {
            return Ok(String::new());
        }
        if timelapse.need_insert_for_traditional && !timelapse.has_inserted {
            let mut should_insert = true;
            if self.config.nozzle_diameter().len() == 2 {
                // A two-nozzle printer stops only while its most used nozzle is
                // loaded.
                match self.writer.filament().map(|f| f.id()) {
                    Some(id) if self.get_extruder_id(id) == self.most_used_extruder => {}
                    _ => should_insert = false,
                }
            }
            if should_insert {
                gcode.push_str(&self.retract(
                    false,
                    false,
                    timelapse.auto_lift_type,
                    true,
                    ExtrusionRole::None,
                ));
                self.writer.add_object_change_labels(gcode);
                gcode.push_str(&self.insert_timelapse_gcode(print, timelapse.print_z));
                timelapse.has_inserted = true;
            }
        }
        if print.config().enable_wrapping_detection() && !timelapse.has_inserted_wrapping_detection {
            gcode.push_str(&self.retract(false, false, timelapse.auto_lift_type, true, ExtrusionRole::None));
            gcode.push_str(&self.insert_wrapping_detection_gcode(print, timelapse.print_z));
            timelapse.has_inserted_wrapping_detection = true;
        }
        wt.tool_change(self, print, extruder_id as i32, is_last_extruder)
    }

    /// The `if (m_config.enable_pressure_advance.get_at(id))` guard both arms of
    /// `GCode::set_extruder` end with.
    ///
    /// `enable_pressure_advance` is per filament, not per printer, and it gates
    /// the option completely: with it off the `pressure_advance` value is never
    /// emitted however it is set. Not ported: `m_pa_processor->resetPreviousPA`,
    /// which belongs to the adaptive-PA post-processor this port does not run.
    fn pressure_advance_gcode(&self, filament_id: u32) -> String {
        let i = filament_id as usize;
        if !get_at_b(self.config.enable_pressure_advance(), i) {
            return String::new();
        }
        self.writer
            .set_pressure_advance(get_at_f64(self.config.pressure_advance(), i))
    }

    // -- the export driver -------------------------------------------------

    /// `GCode::do_export(print, path, result, thumbnail_cb)`, writing the G-code
    /// to `path` and returning the statistics the
    /// [`crate::gcode::gcode_processor`] computed from it.
    pub fn do_export(
        &mut self,
        print: &Print,
        path: &std::path::Path,
    ) -> Result<crate::gcode::gcode_processor::result::GCodeProcessorResult, SlicingError> {
        let mut gcode = self.export_to_string(print)?;

        let mut processor = crate::gcode::gcode_processor::GCodeProcessor::new();
        init_gcode_processor(&gcode, &mut processor);
        // `GCodeProcessor::s_IsBBLPrinter = print->is_BBL_printer();` (GCode.cpp:1814).
        // Upstream takes this from the `Print`, not from the G-code it just
        // wrote, and so does this. The CONFIG_BLOCK now carries `printer_model`
        // as well (see [`append_full_config`]), which is what lets the processor
        // reach the same answer when it is handed a file instead of a `Print`.
        processor.is_bbl_printer = print.is_bbl_printer();
        processor.process_buffer(&gcode);
        processor.finalize();

        // `m_processor.finalize(true)` (GCode.cpp:2136), whose `post_process`
        // argument runs `run_post_process()` over the file just written. It has
        // to run here, before the write and before the post-write script chain:
        // the print time, the filament totals and the M73 progress it writes are
        // final only once the whole file has been replayed.
        processor.run_post_process(&mut gcode);

        std::fs::write(path, gcode.as_bytes()).map_err(|e| SlicingError::Io(e.to_string()))?;

        // The post-write chain, which upstream runs *after* the processor's own
        // pass. See [`post_process_gcode_file`] for where this sits upstream and
        // why it is a free function rather than inline here.
        post_process_gcode_file(
            path,
            &path.to_string_lossy(),
            print.full_print_config(),
            self.allow_post_process_scripts,
        )?;

        let mut result = processor.result().clone();
        result.filename = path.to_string_lossy().into_owned();
        Ok(result)
    }

    /// The `this->placeholder_parser().set(...)` block of `GCode::_do_export`:
    /// every variable the custom start / end / layer-change G-code templates can
    /// reference that is *not* simply a config key.
    ///
    /// `apply_config` above has already put every config option into the
    /// parser's context, so only the computed variables are set here, in
    /// upstream's order.
    ///
    /// This generator drives the single-extruder, single-plate path, so
    /// `initial_extruder_id` and `initial_non_support_extruder_id` are both 0
    /// and there is no wipe tower and no tool change. Six variables cannot be
    /// computed from what is ported and are flagged at their site below:
    /// `first_layer_print_convex_hull` (available), `in_head_wrap_detect_zone`
    /// and `first_layer_center_no_wipe_tower` (approximated from the first-layer
    /// convex hull), and `model_name` / `plate_number` / `plate_name` (plate
    /// metadata that [`Print`] does not carry).
    fn set_placeholder_parser_variables(&mut self, print: &Print, tools: &ExportTools) {
        use crate::point::Vec3d;

        let initial_extruder_id = tools.initial_extruder_id as i32;
        let initial_non_support_extruder_id = tools.initial_non_support_extruder_id as i32;
        let first_filaments = tools.first_filaments.clone();
        let first_non_support_filaments = tools.first_non_support_filaments.clone();

        let pp = &mut self.placeholder_parser;
        let cfg = &self.config;

        // Reads a vector option's element, clamped like `ConfigOption::get_at`.
        fn at_f64(v: &[f64], i: usize) -> f64 {
            if v.is_empty() {
                0.
            } else {
                v[i.min(v.len() - 1)]
            }
        }
        fn at_i32(v: &[i32], i: usize) -> i32 {
            if v.is_empty() {
                0
            } else {
                v[i.min(v.len() - 1)]
            }
        }
        fn at_bool(v: &[u8], i: usize) -> bool {
            !v.is_empty() && v[i.min(v.len() - 1)] != 0
        }

        // -- tools ----------------------------------------------------------
        // Not ported: `match_physical_extruder_for_each_filament`, which
        // permutes this list through `physical_extruder_map`. With one filament
        // the permutation is the identity.
        pp.set("first_tools", ConfigOption::ints(first_filaments.clone()));
        pp.set("first_filaments", ConfigOption::ints(first_filaments.clone()));
        pp.set_int("initial_tool", initial_extruder_id);
        pp.set_int("initial_extruder", initial_extruder_id);
        pp.set(
            "first_non_support_tools",
            ConfigOption::ints(first_non_support_filaments.clone()),
        );
        pp.set(
            "first_non_support_filaments",
            ConfigOption::ints(first_non_support_filaments),
        );
        pp.set_int("initial_no_support_tool", initial_non_support_extruder_id);
        pp.set_int("initial_no_support_extruder", initial_non_support_extruder_id);
        pp.set_int("current_extruder", initial_extruder_id);

        // Orca: the scalar aliases, for compatibility with older templates.
        let ie = initial_extruder_id as usize;
        pp.set_float(
            "retraction_distance_when_cut",
            at_f64(cfg.retraction_distances_when_cut(), ie),
        );
        pp.set_bool(
            "long_retraction_when_cut",
            at_bool(cfg.long_retractions_when_cut(), ie),
        );
        pp.set_float(
            "retraction_distance_when_ec",
            at_f64(cfg.retraction_distances_when_ec(), ie),
        );
        pp.set_bool(
            "long_retraction_when_ec",
            at_bool(cfg.long_retractions_when_ec(), ie),
        );
        pp.set(
            "temperature",
            ConfigOption::ints(cfg.nozzle_temperature().to_vec()),
        );

        pp.set(
            "retraction_distances_when_cut",
            ConfigOption::floats(cfg.retraction_distances_when_cut().to_vec()),
        );
        pp.set(
            "long_retractions_when_cut",
            ConfigOption::bools(cfg.long_retractions_when_cut().to_vec()),
        );
        pp.set(
            "retraction_distances_when_ec",
            ConfigOption::floats_nullable(cfg.retraction_distances_when_ec().to_vec()),
        );
        pp.set(
            "long_retractions_when_ec",
            ConfigOption::bools_nullable(cfg.long_retractions_when_ec().to_vec()),
        );

        // -- flush ----------------------------------------------------------
        let mut flush_v_speed = cfg.filament_flush_volumetric_speed().to_vec();
        let mut flush_temps = cfg.filament_flush_temp().to_vec();
        for (idx, v) in flush_v_speed.iter_mut().enumerate() {
            if *v == 0. {
                *v = at_f64(cfg.filament_max_volumetric_speed(), idx);
            }
        }
        for (idx, v) in flush_temps.iter_mut().enumerate() {
            if *v == 0 {
                *v = at_i32(cfg.nozzle_temperature_range_high(), idx);
            }
        }
        pp.set("flush_volumetric_speeds", ConfigOption::floats(flush_v_speed));
        pp.set("flush_temperatures", ConfigOption::ints(flush_temps));

        // -- print-wide counters --------------------------------------------
        pp.set_int("total_layer_count", self.layer_count as i32);
        pp.set_int("current_object_idx", 0);
        // "For the start / end G-code to do the priming and final filament pull
        // in case there is no wipe tower provided."
        pp.set_bool("has_wipe_tower", tools.has_wipe_tower);
        pp.set_bool(
            "has_single_extruder_multi_material_priming",
            print.wipe_tower_type() == WipeTowerType::Type2
                && tools.has_wipe_tower
                && print.config().single_extruder_multi_material_priming(),
        );
        // "Check for negative toolchanges (single extruder mode) and set to 0
        // (no tool change)."
        pp.set_int(
            "total_toolchanges",
            print.wipe_tower_data().number_of_toolchanges.max(0),
        );
        pp.set_int("num_extruders", cfg.nozzle_diameter().len() as i32);
        pp.set(
            "retract_length",
            ConfigOption::floats(cfg.retraction_length().to_vec()),
        );

        // `MAXIMUM_EXTRUDER_NUMBER` is 16 upstream.
        let n_used = 16usize.max(cfg.filament_diameter().len());
        let mut is_extruder_used = vec![0u8; n_used];
        for &extruder in &tools.all_extruders {
            is_extruder_used[(extruder as usize).min(n_used - 1)] = 1;
        }
        pp.set("is_extruder_used", ConfigOption::bools(is_extruder_used));

        // -- bed and first-layer geometry ------------------------------------
        let bed = cfg.printable_area();
        let bbox_bed = crate::bounding_box::BoundingBoxf::from_points(bed);
        pp.set(
            "print_bed_min",
            ConfigOption::floats(vec![bbox_bed.min.x, bbox_bed.min.y]),
        );
        pp.set(
            "print_bed_max",
            ConfigOption::floats(vec![bbox_bed.max.x, bbox_bed.max.y]),
        );
        pp.set(
            "print_bed_size",
            ConfigOption::floats(vec![
                bbox_bed.max.x - bbox_bed.min.x,
                bbox_bed.max.y - bbox_bed.min.y,
            ]),
        );

        // The convex hull of the first layer's extrusions, in plate
        // coordinates. `Print::translate_to_print_space(Point)` is inlined here
        // (`unscaled(p) - plate origin`); the print module does not port it.
        let origin = print.get_plate_origin();
        let hull: Vec<Vec2d> = print
            .first_layer_convex_hull()
            .points
            .iter()
            .map(|p| Vec2d::new(unscale(p.x) - origin.x, unscale(p.y) - origin.y))
            .collect();
        let bbox = crate::bounding_box::BoundingBoxf::from_points(&hull);
        pp.set(
            "first_layer_print_convex_hull",
            ConfigOption::points(hull.clone()),
        );
        pp.set(
            "first_layer_print_min",
            ConfigOption::floats(vec![bbox.min.x, bbox.min.y]),
        );
        pp.set(
            "first_layer_print_max",
            ConfigOption::floats(vec![bbox.max.x, bbox.max.y]),
        );
        pp.set(
            "first_layer_print_size",
            ConfigOption::floats(vec![bbox.max.x - bbox.min.x, bbox.max.y - bbox.min.y]),
        );

        // Deviation, documented: upstream unions the first-layer convex hull
        // with every *instance bounding box* before testing the overlap.
        // `PrintInstance` does not carry a bounding box in this port, so only
        // the convex hull is tested. The hull is a subset of that union, so this
        // can only answer `false` where upstream answers `true` — for a part
        // whose upper geometry overhangs its own first layer into the zone.
        {
            let zone: Vec<Point> = cfg
                .head_wrap_detect_zone()
                .iter()
                .map(|p| Point::new_scale(p.x + origin.x, p.y + origin.y))
                .collect();
            let inside = if zone.len() < 3 {
                false
            } else {
                let projection =
                    crate::clipper_utils::union_(std::slice::from_ref(print.first_layer_convex_hull()));
                !crate::clipper_utils::intersection_pl(
                    &projection,
                    &vec![crate::polygon::Polygon { points: zone }],
                )
                .is_empty()
            };
            pp.set_bool("in_head_wrap_detect_zone", inside);
        }

        // `max_print_z`: the highest `print_z` of any object layer, rounded up.
        {
            let mut max_print_z = 0.0f64;
            for object in print.objects() {
                for layer in object.layers() {
                    max_print_z = max_print_z.max(layer.print_z);
                }
            }
            pp.set_int("max_print_z", max_print_z.ceil() as i32);
        }

        // -- adaptive bed mesh ------------------------------------------------
        {
            let mesh_min = cfg.bed_mesh_min();
            let mesh_max = cfg.bed_mesh_max();
            let margin = cfg.adaptive_bed_mesh_margin();
            let lo = Vec2d::new(
                mesh_min.x.max(bbox.min.x - margin),
                mesh_min.y.max(bbox.min.y - margin),
            );
            let hi = Vec2d::new(
                mesh_max.x.min(bbox.max.x + margin),
                mesh_max.y.min(bbox.max.y + margin),
            );
            pp.set("adaptive_bed_mesh_min", ConfigOption::floats(vec![lo.x, lo.y]));
            pp.set("adaptive_bed_mesh_max", ConfigOption::floats(vec![hi.x, hi.y]));

            let probe_dist = cfg.bed_mesh_probe_distance();
            let probe_dist_x = probe_dist.x.max(1.);
            let probe_dist_y = probe_dist.y.max(1.);
            let mut probe_count_x = 3.max(((hi.x - lo.x) / probe_dist_x).ceil() as i32);
            let mut probe_count_y = 3.max(((hi.y - lo.y) / probe_dist_y).ceil() as i32);
            let bed_mesh_algo = if probe_count_x * probe_count_y <= 6 {
                // Lagrange needs up to a total of 6 mesh points.
                "lagrange"
            } else {
                if cfg.gcode_flavor() == GCodeFlavor::Klipper {
                    // Bicubic needs 4 probe points per axis.
                    probe_count_x = probe_count_x.max(4);
                    probe_count_y = probe_count_y.max(4);
                }
                "bicubic"
            };
            pp.set(
                "bed_mesh_probe_count",
                ConfigOption::ints(vec![probe_count_x, probe_count_y]),
            );
            pp.set_string("bed_mesh_algo", bed_mesh_algo);
        }

        // Deviation, documented: upstream merges every object's
        // `get_first_layer_bbox`, which is not ported. The first-layer convex
        // hull's own centre is used instead; the two differ only when the skirt
        // or brim is not centred on the objects.
        pp.set(
            "first_layer_center_no_wipe_tower",
            ConfigOption::floats(vec![
                0.5 * (bbox.min.x + bbox.max.x),
                0.5 * (bbox.min.y + bbox.max.y),
            ]),
        );

        // -- temperatures -----------------------------------------------------
        let extruder_ids: Vec<usize> = self.writer.extruders().iter().map(|e| e.id() as usize).collect();
        let mut max_chamber_temp = 0;
        for &id in &extruder_ids {
            max_chamber_temp = max_chamber_temp.max(at_i32(cfg.chamber_temperature(), id));
        }
        let curr_bed_type = cfg.curr_bed_type();
        let mut min_temperature_vitrification = i32::MAX;
        for &id in &extruder_ids {
            min_temperature_vitrification =
                min_temperature_vitrification.min(at_i32(cfg.temperature_vitrification(), id));
        }

        let first_bed_temp = opt_ints(cfg, curr_bed_type.bed_temp_1st_layer_key());
        let bed_temp = opt_ints(cfg, curr_bed_type.bed_temp_key());
        // `get_bed_temperature(id, true, bed_type)` / `get_highest_bed_temperature`,
        // over the used filaments — filament 0 only on this path.
        let target_bed_temp = match cfg.bed_temperature_formula() {
            crate::print_config::BedTempFormula::HighestTemp => extruder_ids
                .iter()
                .fold(0, |acc, &id| acc.max(at_i32(&first_bed_temp, id))),
            _ => at_i32(&first_bed_temp, ie),
        };

        pp.set_bool("bbl_bed_temperature_gcode", false);
        pp.set(
            "bed_temperature_initial_layer",
            ConfigOption::ints(first_bed_temp.clone()),
        );
        pp.set("bed_temperature", ConfigOption::ints(bed_temp));
        pp.set_int("bed_temperature_initial_layer_single", target_bed_temp);
        pp.set_string("bed_temperature_initial_layer_vector", "");
        pp.set(
            "chamber_temperature",
            ConfigOption::ints(cfg.chamber_temperature().to_vec()),
        );
        pp.set_int("overall_chamber_temperature", max_chamber_temp);
        // `!print.need_check_multi_filaments_compatibility()`: a single-filament
        // print never needs the check.
        pp.set_bool("enable_high_low_temp_mix", true);
        pp.set_int("min_vitrification_temperature", min_temperature_vitrification);

        // SoftFever aliases.
        pp.set("first_layer_bed_temperature", ConfigOption::ints(first_bed_temp));
        pp.set(
            "first_layer_temperature",
            ConfigOption::ints(cfg.nozzle_temperature_initial_layer().to_vec()),
        );
        pp.set_int("max_print_height", cfg.printable_height() as i32);
        pp.set_float("z_offset", cfg.z_offset());
        // Plate metadata: `Print::get_model_name` / `get_plate_number_formatted`
        // / `get_plate_name` are GUI-side and not ported. The templates only
        // ever print them, so an empty string is the benign reading.
        pp.set_string("model_name", "");
        pp.set_string("plate_number", "");
        pp.set_string("plate_name", "");
        pp.set_float("first_layer_height", cfg.initial_layer_print_height());

        let vendors = cfg.filament_vendor();
        pp.set_bool(
            "is_all_bbl_filament",
            vendors.get(ie).map(|v| v == "Bambu Lab").unwrap_or(false),
        );

        let exhaust: Vec<i32> = cfg
            .during_print_exhaust_fan_speed()
            .iter()
            .map(|v| (f64::from(*v) / 100.0 * 255.) as i32)
            .collect();
        pp.set("during_print_exhaust_fan_speed_num", ConfigOption::ints(exhaust));

        pp.set_float(
            "outer_wall_volumetric_speed",
            outer_wall_volumetric_speed(cfg, print, initial_non_support_extruder_id as usize),
        );

        let types = cfg.filament_type();
        pp.set_bool(
            "has_tpu_in_first_layer",
            types.get(ie).map(|t| t == "TPU").unwrap_or(false),
        );

        // Not ported: the `Calib_PA_Line` override of `scan_first_layer`, which
        // only fires in the calibration modes.
        let _ = Vec3d::zero;
    }

    /// `GCode::_do_export(print, file, thumbnail_cb)`, rendering into a string
    /// rather than a `GCodeOutputStream`.
    pub fn export_to_string(&mut self, print: &Print) -> Result<String, SlicingError> {
        let mut out = String::new();

        // `m_enable_cooling_markers = true;` — upstream sets it
        // unconditionally here, immediately before `apply_print_config`. The
        // markers are what give `PressureEqualizer::GCodeLine::adjustable_flow`
        // its value, and `CoolingBuffer` (wired below) removes them again, so
        // they never reach the output.
        self.enable_cooling_markers = true;
        self.apply_print_config(print.config());
        // `GCodeWriter::full_gcode_comment = print->config().gcode_comments;`
        // (GCode.cpp:1805). Set after `apply_print_config`, which may rebuild the
        // writer and with it this flag's `true` default.
        self.writer.full_gcode_comment = print.config().gcode_comments();
        // `is_BBL_Printer()` reads `m_curr_print->is_BBL_printer()` upstream. It
        // picks the reserved-tag table (`; CHANGE_LAYER` against `;LAYER_CHANGE`)
        // that `gcode_processor` has to read back, so the two halves have to
        // agree on it.
        self.set_is_bbl_printer(print.is_bbl_printer());
        self.wipe_tower_type = print.wipe_tower_type();
        // `tool_ordering = print.tool_ordering(); tool_ordering.assign_custom_gcodes(print);`
        // then `initial_extruder_id = tool_ordering.first_extruder();` and
        // `this->set_extruders(tool_ordering.all_extruders());`.
        //
        // Upstream builds the ordering once in `Print::_make_wipe_tower`
        // (`ToolOrdering(*this, -1, false)` + `sort_and_build_data(*this, -1,
        // false)` on the by-layer, no-tower path) and caches it on the `Print`.
        // This port's `Print` has no such cache, so the same construction runs
        // here from the same inputs.
        //
        // The wipe-tower branch of the initial-filament choice
        // (`all_extruders().back()` when a tower is present and priming is off)
        // is not reachable: the tower is not ported.
        let mut tool_ordering = if print.tool_ordering().is_empty() {
            // A `Print` whose `psWipeTower` step has not run (unit tests build
            // one by hand): the same construction the step would have cached.
            let mut to = crate::gcode::tool_ordering::ToolOrdering::from_print(print, None, false, None);
            to.sort_and_build_data(print, None, false);
            to
        } else {
            print.tool_ordering().clone()
        };
        // `tool_ordering.assign_custom_gcodes(print)`, fed from
        // `print.model().get_curr_plate_custom_gcodes()` (Model.hpp:1551), the
        // per-layer custom G-code of the plate being sliced.
        //
        // This argument was `Info::default()` for several waves, and the chain
        // that fills it needed four separate pieces, so it is worth recording
        // which one supplies what. The reader is **not** the one in the module
        // this port's 3MF importer otherwise follows: `3mf.cpp`'s
        // `_extract_custom_gcode_per_print_z_from_archive` (3mf.cpp:1371-1428),
        // over `Metadata/Prusa_Slicer_custom_gcode_per_print_z.xml`, is
        // commented out in its entirety upstream. The live one is
        // `bbs_3mf.cpp`'s namesake (bbs_3mf.cpp:3127-3185) over
        // `Metadata/custom_gcode_per_layer.xml`, writing
        // `Model::plates_custom_gcodes[plate_id - 1]`; it is ported as
        // `format::bbs_3mf::extract_custom_gcode_per_print_z_from_archive`.
        // `model.rs` carries `plates_custom_gcodes`, `curr_plate_index` and
        // `get_curr_plate_custom_gcodes`, and `PrintApply.cpp:1287-1302`
        // (`print/apply.rs`) carries the plate's list onto the `Print` on a
        // re-apply -- a freshly loaded model arrives through `apply`'s
        // `self.model = model.clone()` instead.
        //
        // **The chain still stops one link short, inside this file.**
        // `assign_custom_gcodes` tags each `LayerTools` with an index into
        // `info.gcodes`, and `ProcessLayer::emit_custom_gcode_per_print_z`
        // (GCode.cpp:4036-4120, about 85 lines, called from GCode.cpp:4612) is
        // what turns that index into output: `M400 U1` for a pause, `M600` for
        // a colour change, the event's own text for `Custom`, and the `M73 C*`
        // progress lines around them. It is not ported, so the index is
        // assigned and then dropped. Pinned both ways by
        // `print::apply::custom_gcode_tests`: the tagging is asserted, and the
        // emission is an `#[ignore]`d test naming the oracle to check against.
        tool_ordering.assign_custom_gcodes(print, &print.model().get_curr_plate_custom_gcodes());
        if tool_ordering.all_extruders().is_empty() {
            return Err(SlicingError::slicing(
                "The print is empty. The model is not printable with current print settings.",
            ));
        }
        let is_bbl_printers = print.is_bbl_printer();
        // `d58d9be07`: which tower generator this print uses, which is what the
        // priming branches below key on. It is not the same question as "is this
        // a Bambu Lab machine" any more, though it answers the same for every
        // profile that leaves `wipe_tower_type` at its `type2` default.
        let wipe_tower_type = print.wipe_tower_type();
        let has_wipe_tower = print.has_wipe_tower() && tool_ordering.has_wipe_tower();
        // "Orca: support all extruder priming"
        let initial_extruder_id = if wipe_tower_type == WipeTowerType::Type2
            && has_wipe_tower
            && !print.config().single_extruder_multi_material_priming()
        {
            // "The priming towers will be skipped."
            *tool_ordering.all_extruders().last().expect("checked non-empty")
        } else {
            // "Don't skip the priming towers."
            tool_ordering.first_extruder().unwrap_or(0)
        };
        // "BBS: try to find the non-support filament extruder if is multi color
        // and initial_extruder is support filament"
        let nozzles = print.config().nozzle_diameter().len();
        let mut first_filaments = vec![-1i32; nozzles];
        let mut first_non_support_filaments = vec![-1i32; nozzles];
        let mut first_non_support = None;
        tool_ordering.cal_non_support_filaments(
            print.config(),
            &mut first_non_support,
            &mut first_non_support_filaments,
            &mut first_filaments,
        );
        // "could not find non support filmanet, use fisrt print filament"
        let initial_non_support_extruder_id = first_non_support.unwrap_or(initial_extruder_id);
        let all_extruders = tool_ordering.all_extruders().to_vec();
        self.set_extruders(&all_extruders);
        let export_tools = ExportTools {
            initial_extruder_id,
            initial_non_support_extruder_id,
            first_filaments,
            first_non_support_filaments,
            has_wipe_tower,
            all_extruders: all_extruders.clone(),
        };
        // `m_writer.init_extruder(...)` does **not** belong here. Upstream calls
        // it exactly once, immediately after the custom `machine_start_gcode` has
        // been written (GCode.cpp:2805), and the position is load-bearing: it is
        // what makes `need_toolchange` answer "no" for the rest of the export,
        // and the filament start G-code block that follows it there keys off the
        // filament it installs. Calling it here instead silently swallowed that
        // whole block; see the `init_extruder` call further down.
        self.placeholder_parser.apply_config(print.full_print_config());

        // `m_cooling_buffer = make_unique<CoolingBuffer>(*this);`
        // `m_cooling_buffer->set_current_extruder(initial_extruder_id);`
        let mut cooling_buffer =
            crate::gcode::cooling_buffer::CoolingBuffer::new(print.config().clone(), &self.writer);
        cooling_buffer.set_current_extruder(initial_extruder_id);
        self.cooling_buffer = Some(cooling_buffer);

        // `if (print.config().spiral_mode.value) m_spiral_vase =
        // make_unique<SpiralVase>(print.config());`, followed by the
        // `set_max_xy_smoothing` the pipeline setup does just before it builds
        // the filter chain:
        // `m_config.get_abs_value("spiral_mode_max_xy_smoothing", nozzle_diameter)`.
        if print.config().spiral_mode() {
            // `SpiralVase::SpiralVase(config)` ends in `m_reader.apply_config(config)`.
            // The reader is what tells the filter which `G1`s extrude, so a
            // default config here would leave it in *absolute* E mode against
            // relative-E output and it would drop every move whose `E` did not
            // happen to exceed the previous line's.
            let cfg = print.config();
            let reader_config = crate::gcode::gcode_reader::GCodeReaderConfig {
                use_relative_e_distances: cfg.use_relative_e_distances(),
                retraction_length: cfg.retraction_length().to_vec(),
                retraction_speed: cfg.retraction_speed().to_vec(),
                deretraction_speed: cfg.deretraction_speed().to_vec(),
                retract_restart_extra: cfg.retract_restart_extra().to_vec(),
                filament_colour: cfg.filament_colour().to_vec(),
                filament_is_support: cfg.filament_is_support().iter().map(|v| *v != 0).collect(),
                filament_type: cfg.filament_type().to_vec(),
                filament_map: cfg.filament_map().to_vec(),
            };
            let mut sv = crate::gcode::spiral_vase::SpiralVase::new(print.config().clone(), reader_config);
            let nozzle_diameter = print.config().nozzle_diameter().first().copied().unwrap_or(0.4);
            let max_xy_smoothing = print
                .config()
                .spiral_mode_max_xy_smoothing()
                .get_abs_value(nozzle_diameter);
            sv.set_max_xy_smoothing(max_xy_smoothing as f32);
            self.spiral_vase = Some(sv);
        }

        let layers_to_print = collect_layers_to_print(print);
        self.layer_count = layers_to_print.len() as u32;

        // `m_seam_placer.init(print, throw_if_canceled_func)`.
        self.seam_placer.init(print);

        // -- file_start_gcode -----------------------------------------------
        //
        // "Process file_start_gcode - written at the very top of the file,
        // before any header" (GCode.cpp:2482-2493). New with the v2.3.2 pin
        // (`2f2f0df6a`): metadata some firmware reads from the first lines of
        // the file, which is why it goes out ahead of `; generated by`.
        //
        // The two variables it binds are *not* numbers. Upstream renders the
        // template with the G-code processor's `@PRINT_TIME_SEC@` and
        // `@USED_FILAMENT_LENGTH@` tags as their values and lets
        // `run_post_process` substitute the real figures afterwards
        // (GCodeProcessor.cpp:1109-1142) -- it has to, because neither the print
        // time nor the filament total is known until the whole file has been
        // written and replayed. This port's substitution is
        // [`GCodeProcessor::substitute_inline_placeholders`], which
        // [`Self::do_export`] runs over the finished buffer; a caller that takes
        // [`Self::export_to_string`] and writes the string itself has to run it
        // too, or the tags reach the file verbatim.
        //
        // `print.placeholder_parser()` upstream, not the generator's own: the
        // variables `set_placeholder_parser_variables` adds are not available
        // here yet, on either side. `current_extruder_id` is the literal 0
        // upstream passes, not the initial filament.
        {
            let top_gcode_template = print.config().file_start_gcode().to_string();
            if !top_gcode_template.is_empty() {
                let print_time_tag = self.reserved_tag(ETags::PrintTimeSecPlaceholder).to_string();
                let used_filament_tag = self
                    .reserved_tag(ETags::UsedFilamentLengthPlaceholder)
                    .to_string();
                let mut top_config = DynamicConfig::new();
                top_config.set_key_value("print_time_sec", ConfigOption::String(print_time_tag));
                top_config.set_key_value("used_filament_length", ConfigOption::String(used_filament_tag));
                let top_gcode = self.placeholder_parser_process_over(
                    "file_start_gcode",
                    &top_gcode_template,
                    0,
                    Some(&top_config),
                );
                // `file.writeln(top_gcode)`: writes nothing for an empty
                // render, and adds the newline only if the text lacks one.
                if !top_gcode.is_empty() {
                    out.push_str(&top_gcode);
                    ensure_newline(&mut out);
                }
            }
        }

        // -- header ---------------------------------------------------------
        //
        // Both placeholder lines are written as `;<tag>` with **no** space and
        // nothing after the tag, because that is the only shape
        // `GCodeProcessor::run_post_process`'s `process_placeholders` can
        // consume: it strips the trailing newline, drops exactly one leading
        // character and compares the remainder to the tag for equality
        // (GCodeProcessor.cpp:1012-1017). A `; <tag>` line, or a tag with the
        // layer count appended, matches nothing and ships verbatim -- which is
        // what this port used to emit on every case.
        //
        // The estimated-printing-time placeholder is BBL-only in the header
        // (GCode.cpp:2506); every other printer gets it in the footer instead.
        // The total-layer-number line is written for every printer
        // (GCode.cpp:2508) and the processor fills in its own `m_layer_id`.
        out.push_str("; generated by OrcaSlicer\n\n");
        if print.is_bbl_printer() {
            let _ = writeln!(
                out,
                ";{}",
                self.reserved_tag(ETags::EstimatedPrintingTimePlaceholder)
            );
        }
        let _ = writeln!(out, ";{}", self.reserved_tag(ETags::TotalLayerNumberPlaceholder));

        // "adds tags for time estimators" (GCode.cpp:2629), at upstream's own
        // position: after `; EXECUTABLE_BLOCK_START` and before the placeholder
        // parser integration and the machine envelope. `process_placeholders`
        // replaces it with the opening `M73 P0 R<total>` pair and, on a file
        // with printer stops, the first `M73 C<minutes>`.
        let _ = writeln!(out, ";{}", self.reserved_tag(ETags::FirstLineM73Placeholder));

        // -- placeholder parser context -------------------------------------
        // `m_placeholder_parser_integration.init(m_writer)` and the ~230 lines
        // of `this->placeholder_parser().set(...)` that follow it in
        // `_do_export`. Without them no real vendor `machine_start_gcode`
        // renders and the export aborts.
        self.set_placeholder_parser_variables(print, &export_tools);

        // -- machine envelope -----------------------------------------------
        // `this->print_machine_envelope(file, print)` (GCode.cpp:2745), which
        // upstream writes before the start G-code and before its own
        // `preamble()` (3116, which this port emits early instead).
        out.push_str(&self.print_machine_envelope(print));

        // -- start G-code ---------------------------------------------------
        out.push_str(&self.preamble());
        // "adds tag for processor": the `erCustom` role tag upstream writes
        // immediately before the start G-code (GCode.cpp:2789).
        //
        // `GCodeProcessor::process_tags` turns this into
        // `processing_start_custom_gcode = (role == Custom && g1_line_id == 0)`,
        // which is the only thing that marks the printer's warm-up and prime
        // line as the *prepare stage*. Without it `prepare_time` stays 0 and the
        // reported print time carries the whole start sequence -- ~377 s on the
        // BBL fixtures -- which the oracle's `model printing time` excludes.
        // The tag must precede the first `G1`, so it goes after the preamble
        // (`G90`/`G21`/`M83`) and before anything the templates emit.
        // Upstream renders `machine_start_gcode` (GCode.cpp:3039) *before* the
        // role tag, because the two temperature helpers it feeds write ahead of
        // the tag as well; the rendered text itself still goes out after it.
        let start_gcode = self.config.machine_start_gcode().to_string();
        let rendered_start_gcode = if start_gcode.is_empty() {
            String::new()
        } else {
            self.placeholder_parser_process("machine_start_gcode", &start_gcode, initial_extruder_id)
        };

        // `_print_first_layer_bed_temperature(file, print, machine_start_gcode,
        // initial_extruder_id, true)` (GCode.cpp:3040-3042), skipped for Klipper.
        //
        // The emitted line is conditional, but **the writer is primed either
        // way**: upstream's own comment is "Always call
        // m_writer.set_bed_temperature() so it will set the internal 'current'
        // state of the bed temp as if the custom start G-code emited these". Get
        // that wrong and the first-to-second-layer bed reset in `process_layer`
        // believes the bed is still at 0 and writes a redundant `M140` the
        // oracle does not have -- which is how this was found.
        //
        // "Set extruder(s) temperature before and after start G-code"
        // (GCode.cpp:3044) is the second half of the same guard:
        // `_print_first_layer_extruder_temperatures(..., wait = false)`. Every
        // fixture profile's `machine_start_gcode` sets a nozzle temperature of
        // its own, so this writes nothing for them; a third-party profile that
        // does not had no first-layer nozzle temperature at all before it.
        if self.config.gcode_flavor() != GCodeFlavor::Klipper {
            let s = self.print_first_layer_bed_temperature(
                print,
                &rendered_start_gcode,
                initial_extruder_id,
                true,
            );
            out.push_str(&s);
            let s = self.print_first_layer_extruder_temperatures(
                print,
                &rendered_start_gcode,
                initial_extruder_id,
                false,
            );
            out.push_str(&s);
        }

        self.last_processor_extrusion_role = ExtrusionRole::Custom;
        let _ = writeln!(
            out,
            ";{}{}",
            self.reserved_tag(ETags::Role),
            role_to_string(ExtrusionRole::Custom)
        );

        if !rendered_start_gcode.is_empty() {
            self.start_gcode_filament =
                wipe_tower_integration::get_gcode_last_filament(&rendered_start_gcode);
            out.push_str(&rendered_start_gcode);
            ensure_newline(&mut out);
        }

        // -- filament start G-code ------------------------------------------
        // `m_writer.init_extruder(initial_non_support_extruder_id);` followed by
        // the "add the missing filament start gcode in machine start gcode"
        // block (GCode.cpp:2805-2815). This is the *only* place a single-filament
        // print ever emits `filament_start_gcode`: `GCode::set_extruder`'s
        // single-extruder branch cannot reach it, because `init_extruder` here
        // has already made `need_toolchange` false, and `set_extruder` returns
        // early on that. The oracle files show the same ordering -- the filament
        // template, then `;VT0`.
        //
        // `initial_non_support_extruder_id` is `ToolOrdering::cal_non_support_filaments`'
        // pick, falling back to `initial_extruder_id` when every filament is a
        // support filament or the ordering could not name one. This port drives a
        // single filament, so the two are always the same value and the fallback
        // (GCode.cpp:2519-2520) is what applies.
        // OrcaSlicer 2.3.2, which the oracles come from, runs this block for Bambu
        // Lab printers only (upstream 664a34f12 and c2c796ef2, "Fix initial
        // filament loading for non-bbl printers"), and adds the initial filament's
        // pressure advance. Everywhere else the initial filament is loaded by the
        // `set_extruder` call below, which is also what puts a `T<n>` in front of
        // the first layer of a multi-filament print; without it the G-code
        // processor has no extruder until the first tool change and bills the
        // first layer of filament 1 to filament 2.
        if is_bbl_printers {
            self.writer.init_extruder(initial_non_support_extruder_id);
            {
                let mut cfg = DynamicConfig::new();
                cfg.set_key_value(
                    "filament_extruder_id",
                    ConfigOption::Int(initial_non_support_extruder_id as i32),
                );
                cfg.set_key_value("layer_num", ConfigOption::Int(self.layer_index));
                let templ = get_at_str(
                    self.config.filament_start_gcode(),
                    initial_non_support_extruder_id as usize,
                );
                let s = self.placeholder_parser_process_over(
                    "filament_start_gcode",
                    &templ,
                    initial_non_support_extruder_id,
                    Some(&cfg),
                );
                // `file.writeln(s)` writes nothing at all for an empty string, and
                // appends the newline only when the template did not end in one.
                if !s.is_empty() {
                    out.push_str(&s);
                    ensure_newline(&mut out);
                }
                // "mark the first filament used in print": `write_format(";VT%d\n", initial_extruder_id)`.
                // Unconditional, and it uses `initial_extruder_id`, not the
                // non-support one.
                let _ = writeln!(out, ";VT{initial_extruder_id}");
            }
            // "Orca: add missing PA settings for initial filament"
            out.push_str(&self.pressure_advance_gcode(initial_non_support_extruder_id));
        }

        // The second call, after the custom start G-code, with `wait = true`
        // (GCode.cpp:3098-3100). BBL printers only.
        if is_bbl_printers {
            let s = self.print_first_layer_extruder_temperatures(
                print,
                &rendered_start_gcode,
                initial_extruder_id,
                true,
            );
            out.push_str(&s);
        }

        // "Set initial extruder only after custom start G-code"
        // (GCode.cpp:2873). Upstream guards this with
        // `is_bbl_printers || !(has_wipe_tower && single_extruder_multi_material_priming)`;
        // there is no wipe tower in this port, so the guard is always true.
        // On the single-filament path `init_extruder` above has already claimed
        // the filament, so this is the empty string -- see [`Self::set_extruder`].
        // "BBS: get path for change filament"
        if self.writer.multiple_extruders {
            let points = wipe_tower_integration::get_path_of_change_filament(print);
            if points.len() == 3 {
                self.travel_points = [points[0], points[1], points[2]];
            }
        }
        if wipe_tower_type != WipeTowerType::Type2
            || !(has_wipe_tower && print.config().single_extruder_multi_material_priming())
        {
            let s = self.set_extruder_in(Some(print), initial_extruder_id, 0., false);
            out.push_str(&s);
        }
        // "BBS: set that indicates objs with brim"
        self.objs_with_brim = print
            .brim_map()
            .iter()
            .filter(|(_, b)| !b.entities.is_empty())
            .map(|(id, _)| *id)
            .collect();
        self.obj_supports_with_brim = print
            .support_brim_map
            .iter()
            .filter(|(_, b)| !b.entities.is_empty())
            .map(|(id, _)| *id)
            .collect();
        if self.objs_with_brim.is_empty() && self.obj_supports_with_brim.is_empty() {
            self.brim_done = true;
        }

        // `if (!print.config().small_area_infill_flow_compensation_model.empty())
        //     m_small_area_infill_flow_compensator = make_unique<...>(print.config());`
        // (GCode.cpp:2284). A model that fails to parse leaves the compensator
        // in place with no curve, exactly as upstream's constructor swallows its
        // own exception.
        let model = print.config().small_area_infill_flow_compensation_model();
        self.small_area_infill_flow_compensator = (!model.is_empty()).then(|| {
            crate::gcode::small_area_infill_flow_compensator::SmallAreaInfillFlowCompensator::new(model)
        });

        // -- post-processing stages -----------------------------------------
        // `if (print.config().max_volumetric_extrusion_rate_slope.value > 0)`:
        // the pressure equalizer needs the `;_EXTRUSION_ROLE:` markers, which
        // is why it turns them on.
        if print.config().max_volumetric_extrusion_rate_slope() > 0. {
            self.pressure_equalizer = Some(crate::gcode::pressure_equalizer::PressureEqualizer::new(
                print.config(),
            ));
            self.enable_extrusion_role_markers = true;
        } else {
            self.enable_extrusion_role_markers = false;
        }

        // -- wipe tower -------------------------------------------------------
        // "Prusa Multi-Material wipe tower." (GCode.cpp:3011-3060)
        if has_wipe_tower && !layers_to_print.is_empty() {
            let data = print.wipe_tower_data();
            let mut wt = wipe_tower_integration::WipeTowerIntegration::new(print, &print.extruders(false));
            wt.set_wipe_tower_depth(data.depth);
            wt.set_wipe_tower_bbx(data.bbx);
            wt.set_rib_offset(data.rib_offset);
            // BBS
            let z = print.config().initial_layer_print_height() + self.config.z_offset();
            out.push_str(
                &self
                    .writer
                    .travel_to_z(z, "Move to the first layer height", false),
            );

            if wipe_tower_type == WipeTowerType::Type2
                && print.config().single_extruder_multi_material_priming()
            {
                out.push_str(&wt.prime(self, print)?);
                // "Verify, whether the print overlaps the priming extrusions."
                use crate::gcode::print_extents::*;
                let mut bbox_print = get_print_extrusions_extents(print);
                let twolayers_printz = if layers_to_print.len() == 1 {
                    layers_to_print[0].0
                } else {
                    layers_to_print[1].0
                } + EPSILON;
                for object in print.objects() {
                    bbox_print.merge_bbox(&get_print_object_extrusions_extents(object, twolayers_printz));
                }
                bbox_print.merge_bbox(&get_wipe_tower_extrusions_extents(print, twolayers_printz));
                let mut bbox_prime = get_wipe_tower_priming_extrusions_extents(print);
                bbox_prime.offset(0.5);
                let overlap = bbox_prime.overlap(&bbox_print);
                if matches!(
                    print.config().gcode_flavor(),
                    GCodeFlavor::MarlinLegacy | GCodeFlavor::MarlinFirmware
                ) {
                    out.push_str(&self.retract(
                        false,
                        false,
                        LiftType::NormalLift,
                        false,
                        ExtrusionRole::None,
                    ));
                    out.push_str("M300 S800 P500\n"); // "Beep for 500ms, tone 800Hz."
                    if overlap {
                        // "Wait for the user to remove the priming extrusions."
                        out.push_str("M1 Remove priming towers and click button.\n");
                    } else {
                        // "Just wait for a bit to let the user check, that the
                        // priming succeeded."
                        out.push_str("M1 S10\n");
                    }
                }
                // "This is not Marlin, M1 command is probably not supported." Not
                // ported: the CRITICAL "Your print is very close to the priming
                // regions" warning upstream raises on an overlap there; `Print`
                // has no warning list to carry it.
            }
            self.wipe_tower = Some(wt);
        }

        // `tool_ordering.cal_most_used_extruder(print.config());`
        tool_ordering.cal_most_used_extruder(print.config());
        self.most_used_extruder = tool_ordering.get_most_used_extruder();

        // -- layers ---------------------------------------------------------
        for (idx, (print_z, layers)) in layers_to_print.iter().enumerate() {
            let last_layer = idx + 1 == layers_to_print.len();
            let layer_tools_idx = tool_ordering.tools_for_layer_idx(*print_z);
            let layer_tools = &mut tool_ordering.layer_tools_mut()[layer_tools_idx];
            if layer_tools.has_wipe_tower {
                if let Some(wt) = self.wipe_tower.as_mut() {
                    wt.next_layer();
                }
            }
            let r = self.process_layer(print, layers, *print_z, last_layer, layer_tools)?;
            let s = self.post_process_layer(r);
            out.push_str(&s);
        }
        // Upstream runs the generator for `layers_to_print.size() + 1` steps
        // when the pressure equalizer is active, the extra one being
        // `LayerResult::make_nop_layer_result()`, which flushes the buffered
        // final layer.
        if self.pressure_equalizer.is_some() {
            let s = self.post_process_layer(LayerResult::make_nop_layer_result());
            out.push_str(&s);
        }

        // Orca: disable power loss recovery (GCode.cpp:3348-3351, `7c91459c3`).
        // Only a print that actually *enabled* it needs the counter-command, and
        // only once the second layer has been reached, which is where the enable
        // was written.
        if self.second_layer_things_done
            && print.config().enable_power_loss_recovery() == PowerLossRecoveryMode::Enable
        {
            out.push_str(
                &self
                    .writer
                    .enable_power_loss_recovery(PowerLossRecoveryMode::Disable),
            );
        }

        if let Some(wt) = self.wipe_tower.take() {
            // "Purge the extruder, pull out the active filament."
            let result = wt.finalize(self, print);
            self.wipe_tower = Some(wt);
            out.push_str(&result?);
        }

        // -- end G-code -----------------------------------------------------
        // "adds tag for processor" again (GCode.cpp:3111): the end sequence is
        // `erCustom` too. It is not a prepare stage -- `g1_line_id` is long past
        // zero by now -- but the role tag is what keeps the estimator from
        // billing the end G-code to the last extrusion role.
        self.last_processor_extrusion_role = ExtrusionRole::Custom;
        let _ = writeln!(
            out,
            ";{}{}",
            self.reserved_tag(ETags::Role),
            role_to_string(ExtrusionRole::Custom)
        );
        let end_gcode = self.config.machine_end_gcode().to_string();
        if !end_gcode.is_empty() {
            let filament_id = self.writer.filament().map(|f| f.id()).unwrap_or(0);
            // Upstream builds the same `layer_num` / `layer_z` / `max_layer_z`
            // override here that the per-layer templates get; `layer_z` is the
            // writer's *current* Z, less the Z offset.
            let mut cfg = DynamicConfig::new();
            cfg.set_key_value("layer_num", ConfigOption::Int(self.layer_index));
            cfg.set_key_value(
                "layer_z",
                ConfigOption::Float(self.writer.get_position().z - self.config.z_offset()),
            );
            cfg.set_key_value("max_layer_z", ConfigOption::Float(self.max_layer_z as f64));
            let s = self.placeholder_parser_process_over(
                "machine_end_gcode",
                &end_gcode,
                filament_id,
                Some(&cfg),
            );
            out.push_str(&s);
            ensure_newline(&mut out);
        }
        out.push_str(&self.writer.retract(false, 0.));
        out.push_str(&self.writer.set_fan(0));
        out.push_str(&self.writer.postamble());

        // "adds tags for time estimators" (GCode.cpp:3418), the closing half of
        // the pair: `process_placeholders` turns it into `M73 P100 R0`.
        let _ = writeln!(out, ";{}", self.reserved_tag(ETags::LastLineM73Placeholder));

        // -- footer ---------------------------------------------------------
        // `DoExport::update_print_stats_and_format_filament_stats`
        // (GCode.cpp:2246-2304) followed by the `if (!is_bbl_printers)` block at
        // GCode.cpp:3431-3445. Every one of these lines is re-written by
        // `GCodeProcessor::run_post_process`'s `process_used_filament` with the
        // replay's own totals, so the figures here are what a reader sees only
        // when that pass does not run; the *shape* is what has to match, down to
        // the `; <mask> = ` prefix it keys on.
        let mut used_mm = 0.0f64;
        let mut used_cm3 = 0.0f64;
        let mut used_g = 0.0f64;
        let mut used_cost = 0.0f64;
        let mut any_weight = false;
        let mut any_cost = false;
        for e in self.writer.extruders() {
            let extruded_volume = e.extruded_volume();
            let filament_weight = extruded_volume * e.filament_density() * 0.001;
            used_mm += e.used_filament();
            used_cm3 += extruded_volume * 0.001;
            // Upstream appends to the `[g]` and cost lines only for an extruder
            // that actually weighs / costs something, and omits the whole line
            // when no extruder did.
            if filament_weight > 0. {
                any_weight = true;
                used_g += filament_weight;
                let filament_cost = filament_weight * e.filament_cost() * 0.001;
                if filament_cost > 0. {
                    any_cost = true;
                    used_cost += filament_cost;
                }
            }
        }
        let _ = writeln!(out, "; filament used [mm] = {used_mm:.2}");
        let _ = writeln!(out, "; filament used [cm3] = {used_cm3:.2}");
        if any_weight {
            let _ = writeln!(out, "; filament used [g] = {used_g:.2}");
        }
        if any_cost {
            let _ = writeln!(out, "; filament cost = {used_cost:.2}");
        }
        // The totals, the layer count and the estimated-time placeholder are
        // written by every printer *except* BBL, which carries its time in the
        // header placeholder instead (GCode.cpp:3431).
        if !print.is_bbl_printer() {
            let _ = writeln!(out, "; total filament used [g] = {used_g:.2}");
            let _ = writeln!(out, "; total filament cost = {used_cost:.2}");
            // not emitted: `; total filament change`, which upstream writes only
            // when `print_statistics.total_toolchanges > 0` -- that counter comes
            // from the wipe tower, which this single-plate path does not build.
            let _ = writeln!(out, "; total layers count = {}", self.layer_count);
            let _ = writeln!(
                out,
                ";{}",
                self.reserved_tag(ETags::EstimatedPrintingTimePlaceholder)
            );
        }

        // -- config block ---------------------------------------------------
        out.push_str("\n; CONFIG_BLOCK_START\n");
        append_full_config(print, &mut out);
        out.push_str(&self.config_block_trailer(print));
        out.push_str("; CONFIG_BLOCK_END\n");

        self.check_placeholder_parser_failed()?;
        Ok(out)
    }

    /// The "SoftFever: write compatiple info" lines `_do_export` appends inside
    /// the `CONFIG_BLOCK`, after `append_full_config` and before
    /// `; CONFIG_BLOCK_END`.
    ///
    /// They are not config options, so `append_full_config` cannot produce
    /// them; upstream writes them at whichever of the two block sites runs.
    /// Bambu Lab printers write the block at the top of the file and get two
    /// lines, `first_layer_bed_temperature` and `first_layer_temperature`
    /// (GCode.cpp:2371-2376). Every other printer writes the block in the
    /// footer and gets those two plus `bed_shape` and `first_layer_height`,
    /// interleaved in this order (GCode.cpp:3182-3187). This port writes the
    /// block in the footer either way (see [`Self::export_to_string`]), so the
    /// printer kind only selects which lines appear, not where.
    ///
    /// `%d` truncates toward zero and `%.3f` rounds half away from zero, which
    /// is what Rust's `{}` on an `i32` and `{:.3}` on an `f64` do.
    fn config_block_trailer(&self, print: &Print) -> String {
        let mut out = String::new();
        let is_bbl_printers = print.is_bbl_printer();
        // `get_bed_temperature(0, true, print.config().curr_bed_type)`: the
        // first-layer bed-temperature key of the current bed type, read at
        // filament 0 -- not at the initial filament (GCode.cpp:3596-3601).
        let first_layer_bed_temperature = get_at_i32(
            &opt_ints(&self.config, self.config.curr_bed_type().bed_temp_1st_layer_key()),
            0,
        );
        let _ = writeln!(
            out,
            "; first_layer_bed_temperature = {first_layer_bed_temperature}"
        );
        if !is_bbl_printers {
            // `print.full_print_config().opt_serialize("printable_area")`, under
            // the PrusaSlicer-era key name the G-code viewers read.
            let bed_shape = print
                .full_print_config()
                .opt_serialize("printable_area")
                .unwrap_or_default();
            let _ = writeln!(out, "; bed_shape = {bed_shape}");
        }
        let _ = writeln!(
            out,
            "; first_layer_temperature = {}",
            get_at_i32(self.config.nozzle_temperature_initial_layer(), 0)
        );
        if !is_bbl_printers {
            let _ = writeln!(
                out,
                "; first_layer_height = {:.3}",
                self.config.initial_layer_print_height()
            );
        }
        out
    }

    /// The two `Skirt::make_skirt_loops_per_extruder_*` builders
    /// (GCode.cpp:3860-3913), reduced to the one extruder this port prints
    /// with: the `[begin, end)` range of `print.skirt()` loops to lay at
    /// `print_z`, recording `print_z` in `m_skirt_done` when there is one.
    ///
    /// The first layer lays the skirt once (`skirt_done` empty); every later
    /// layer lays it while fewer than `skirt_height` layers have one, or for
    /// ever under a draft shield, and only on a layer `ToolOrdering` marked
    /// `has_skirt` that lies above the last one laid.
    fn skirt_loops_for_layer(
        &mut self,
        print: &Print,
        first_layer: bool,
        print_z: f64,
        layer_has_skirt: bool,
    ) -> Option<(usize, usize)> {
        let n_loops = print.skirt().entities.len();
        if first_layer {
            // "For sequential print, the following test may fail when extruding
            // the 2nd and other objects."
            if self.skirt_done.is_empty() && print.has_skirt() && n_loops > 0 && layer_has_skirt {
                self.skirt_done.push(print_z);
                return Some((0, n_loops));
            }
            return None;
        }
        // `(size_t)skirt_height`: a negative height wraps, as upstream's does.
        if print.has_skirt()
            && n_loops > 0
            && layer_has_skirt
            && (self.skirt_done.len() < print.config().skirt_height() as usize || print.has_infinite_skirt())
        {
            let valid = self.skirt_done.last().is_some_and(|&z| z < print_z - EPSILON);
            debug_assert!(valid);
            if valid {
                self.skirt_done.push(print_z);
                return Some((0, n_loops));
            }
        }
        None
    }

    /// `GCode::generate_skirt(print, skirt, offset, skirt_start_angle, layer_tools, layer, extruder_id)`
    /// (GCode.cpp:3979-4043) for the combined skirt, whose offset is `(0, 0)`.
    ///
    /// Every loop is re-flowed to the height of *this* skirt layer -- the gap
    /// down to the previous layer that had one -- so a skirt skipping support
    /// layers still extrudes the right amount. On the first layer the first
    /// loop starts at the point `skirt_start_angle` names (see
    /// [`skirt_find_start_point`]); every other loop starts nearest the nozzle.
    /// Above the first layer `single_loop_draft_shield` lays only the outermost
    /// loop, `loops.second - 1`.
    fn generate_skirt(
        &mut self,
        print: &Print,
        first_layer: bool,
        print_z: f64,
        layer_has_skirt: bool,
    ) -> Result<String, SlicingError> {
        let mut gcode = String::new();
        let Some((first, second)) = self.skirt_loops_for_layer(print, first_layer, print_z, layer_has_skirt)
        else {
            return Ok(gcode);
        };
        self.set_origin(Vec2d::zero());
        self.avoid_crossing_perimeters.set_use_external_mp(true);

        let n = self.skirt_done.len();
        let height = self.skirt_done[n - 1] - if n == 1 { 0. } else { self.skirt_done[n - 2] };
        let flow_error = |e| SlicingError::slicing(format!("skirt flow: {e:?}"));
        let layer_skirt_flow = print
            .skirt_flow()
            .ok_or_else(|| SlicingError::slicing("skirt flow: the print has no objects"))?
            .map_err(flow_error)?
            .with_height(height as f32)
            .map_err(flow_error)?;
        let mm3_per_mm = layer_skirt_flow.mm3_per_mm().map_err(flow_error)?;

        // "Decide where to start looping: if it's the first layer or if we do
        // NOT want a single-wall skirt/draft shield, start from loops.first (all
        // loops); otherwise start from loops.second - 1 (just one loop)."
        let single_loop_draft_shield = print.config().single_loop_draft_shield();
        let start_idx = if first_layer || !single_loop_draft_shield {
            first
        } else {
            second - 1
        };
        let support_speed = self.config.support_speed();
        let skirt_start_angle = self.config.skirt_start_angle();
        for i in start_idx..second {
            // `*dynamic_cast<const ExtrusionLoop*>(skirt.entities[i])`: the skirt
            // is built of loops only.
            let ExtrusionEntity::Loop(skirt_loop) = &print.skirt().entities[i] else {
                return Err(SlicingError::InvalidArgument(
                    "a skirt entity is not a loop".to_string(),
                ));
            };
            // "Adjust flow according to this layer's layer height."
            let mut skirt_loop = skirt_loop.clone();
            for path in &mut skirt_loop.paths {
                path.height = layer_skirt_flow.height();
                path.mm3_per_mm = mm3_per_mm;
            }
            // "FIXME using the support_speed of the 1st object printed."
            if first_layer && i == first {
                // "set skirt start point location"
                let desired_start_point = skirt_find_start_point(&skirt_loop, skirt_start_angle as f32);
                gcode.push_str(&self.extrude_loop_ex(
                    &skirt_loop,
                    "skirt",
                    support_speed,
                    &[],
                    Some(desired_start_point),
                ));
            } else {
                gcode.push_str(&self.extrude_loop(&skirt_loop, "skirt", support_speed));
            }
            // "If we only want a single wall on non-first layers, break now"
            if !first_layer && single_loop_draft_shield {
                break;
            }
        }
        self.avoid_crossing_perimeters.set_use_external_mp(false);
        // "Allow a straight travel move to the first object point if this is the
        // first layer (but don't in next layers)."
        if first_layer && first == 0 {
            self.avoid_crossing_perimeters.disable_once();
        }
        Ok(gcode)
    }

    /// `GCode::print_machine_envelope(file, print)` (GCode.cpp:3808-3861).
    ///
    /// "Print the machine envelope G-code for the Marlin firmware based on the
    /// `machine_max_xxx` parameters." Marlin (both flavours) and RepRapFirmware
    /// only, and only when `emit_machine_limits_to_gcode` is on, which is why the
    /// 51 BBL cases of the corpus never see it and the five Creality `*-P4` ones
    /// all do.
    ///
    /// The indexing is v2.3.2's (`c085eb845`): every one of these reads
    /// `.values.front()`, the Normal-mode entry. Before that commit the X/Y/Z/E
    /// limits of `M201` and `M203` were read at `get_extruder_id(extruder_id) * 2`,
    /// which indexes past the end of a two-entry `[Normal, Stealth]` vector on any
    /// multi-extruder printer and wrote limits the estimator then believed. The
    /// `extruder_id` parameter went with it, so this takes none.
    ///
    /// `int(x + 0.5)` is C's truncating cast, not a round-half-even, so a negative
    /// limit would round the other way; `f64::trunc` keeps that.
    fn print_machine_envelope(&mut self, print: &Print) -> String {
        /// `ConfigOptionVector::values.front()`, which upstream reaches for
        /// unconditionally here; an empty vector would be UB there.
        fn front(values: &[f64]) -> f64 {
            values.first().copied().unwrap_or(0.)
        }
        let mut out = String::new();
        let flavor = print.config().gcode_flavor();
        if !matches!(
            flavor,
            GCodeFlavor::MarlinLegacy | GCodeFlavor::MarlinFirmware | GCodeFlavor::RepRapFirmware
        ) || !print.config().emit_machine_limits_to_gcode()
        {
            return out;
        }
        // RRF M203 and M566 are in mm/min.
        let factor = if flavor == GCodeFlavor::RepRapFirmware {
            60.
        } else {
            1.
        };
        let cfg = print.config();
        let i = |v: f64| (v + 0.5).trunc() as i64;
        let _ = writeln!(
            out,
            "M201 X{} Y{} Z{} E{}",
            i(front(cfg.machine_max_acceleration_x())),
            i(front(cfg.machine_max_acceleration_y())),
            i(front(cfg.machine_max_acceleration_z())),
            i(front(cfg.machine_max_acceleration_e())),
        );
        let _ = writeln!(
            out,
            "M203 X{} Y{} Z{} E{}",
            i(front(cfg.machine_max_speed_x()) * factor),
            i(front(cfg.machine_max_speed_y()) * factor),
            i(front(cfg.machine_max_speed_z()) * factor),
            i(front(cfg.machine_max_speed_e()) * factor),
        );

        // "Now M204 - acceleration. This one is quite hairy thanks to how Marlin
        // guys care about [it]. Legacy Marlin should export travel acceleration
        // the same as printing acceleration. MarlinFirmware has the two
        // separated."
        let travel_acc = if flavor == GCodeFlavor::MarlinLegacy {
            i(front(cfg.machine_max_acceleration_extruding()))
        } else {
            i(front(cfg.machine_max_acceleration_travel()))
        };
        let extruding = i(front(cfg.machine_max_acceleration_extruding()));
        let retracting = i(front(cfg.machine_max_acceleration_retracting()));
        match flavor {
            GCodeFlavor::RepRapFirmware => {
                let _ = writeln!(
                    out,
                    "M204 P{extruding} T{travel_acc} ; sets acceleration (P, T), mm/sec^2"
                );
            }
            GCodeFlavor::MarlinFirmware => {
                // "New Marlin uses M204 P[print] R[retract] T[travel]"
                let _ = writeln!(
                    out,
                    "M204 P{extruding} R{retracting} T{} ; sets acceleration (P, T) and retract acceleration (R), mm/sec^2",
                    i(front(cfg.machine_max_acceleration_travel())),
                );
            }
            _ => {
                let _ = writeln!(out, "M204 P{extruding} R{retracting} T{travel_acc}");
            }
        }

        let jerk_cmd = if flavor == GCodeFlavor::RepRapFirmware {
            "M566"
        } else {
            "M205"
        };
        let jerk_unit = if flavor == GCodeFlavor::RepRapFirmware {
            "mm/min"
        } else {
            "mm/sec"
        };
        let _ = writeln!(
            out,
            "{jerk_cmd} X{:.2} Y{:.2} Z{:.2} E{:.2} ; sets the jerk limits, {jerk_unit}",
            front(cfg.machine_max_jerk_x()) * factor,
            front(cfg.machine_max_jerk_y()) * factor,
            front(cfg.machine_max_jerk_z()) * factor,
            front(cfg.machine_max_jerk_e()) * factor,
        );

        // "New Marlin uses M205 J[mm] for junction deviation (only apply if it
        // is > 0)" - `set_junction_deviation` makes that test itself, and is a
        // no-op on every flavour but `MarlinFirmware`.
        out.push_str(
            &self
                .writer
                .set_junction_deviation(front(cfg.machine_max_junction_deviation())),
        );
        out
    }

    /// `ProcessLayer::emit_custom_gcode_per_print_z(gcodegen, custom_gcode,
    /// current_extruder_id, first_extruder_id, config)` (GCode.cpp:4036-4120).
    ///
    /// Turns the `custom_gcode` index `ToolOrdering::assign_custom_gcodes` tagged
    /// this layer's [`LayerTools`] with into the G-code the event asks for.
    ///
    /// **Most of upstream's 85 lines are inside `#if 0`**, so the live function
    /// is short, and the dead half is the interesting half: BBS disabled the
    /// colour-change emission entirely ("BBS: inserting color gcode is
    /// removed"), together with the `Color_Change` processor tag, the
    /// `color_change_gcode` template, the `machine_pause_gcode` detour for a
    /// colour change on another extruder, and the `M117 Change filament for
    /// Extruder N` message. With it gone, `ColorChange`, `ToolChange` and
    /// `Template` all fall through the `PausePrint` test into the same `else`:
    /// a `Custom_Code` tag followed by the event's `extra`, which for a colour
    /// change is empty. That is upstream's behaviour at this pin, quirk and all,
    /// so it is reproduced rather than "fixed".
    ///
    /// Two upstream asserts are kept as `debug_assert!`: extruder switches are
    /// filtered out by `LayerTools` and must never arrive here, and a tool
    /// change can only arrive on a single-filament printer, where it is applied
    /// as a colour change.
    ///
    /// The `M73 C*` progress lines the ground truth shows around these events are
    /// not written here: `gcode/gcode_processor` emits them from the
    /// `Pause_Print` / `Custom_Code` tags, which is why the tags go out even
    /// when the template behind them is empty.
    fn emit_custom_gcode_per_print_z(
        &mut self,
        print: &Print,
        custom_gcode: Option<&CustomGCodeItem>,
    ) -> String {
        let mut gcode = String::new();
        // BBS
        let single_filament_print = print.config().filament_diameter().len() == 1;

        let Some(custom_gcode) = custom_gcode else {
            return gcode;
        };
        // "Extruder switches are processed by LayerTools, they should be
        // filtered out."
        debug_assert!(custom_gcode.type_ != CustomGCodeType::ToolChange);

        let gcode_type = custom_gcode.type_;
        let tool_change = gcode_type == CustomGCodeType::ToolChange;
        // "Tool Change is applied as Color Change for a single extruder printer
        // only."
        debug_assert!(!tool_change || single_filament_print);

        let current_extruder_id = self.writer.filament().map(|f| f.id()).unwrap_or(0);

        if gcode_type == CustomGCodeType::PausePrint {
            // Pause print. "add tag for processor"
            let _ = writeln!(gcode, ";{}", self.reserved_tag(ETags::PausePrint));
            // Upstream's `M117 <pause_print_msg>` is commented out in place
            // ("FIXME_in_fw show message during print pause"), so the event's
            // `extra` -- the message the GUI collected -- is read and dropped.
            let templ = self.config.machine_pause_gcode().to_string();
            gcode.push_str(&self.placeholder_parser_process(
                "machine_pause_gcode",
                &templ,
                current_extruder_id,
            ));
            gcode.push('\n');
        } else {
            // "add tag for processor"
            let _ = writeln!(gcode, ";{}", self.reserved_tag(ETags::CustomCode));
            if gcode_type == CustomGCodeType::Template {
                // Template Custom Gcode
                let templ = self.config.template_custom_gcode().to_string();
                gcode.push_str(&self.placeholder_parser_process(
                    "template_custom_gcode",
                    &templ,
                    current_extruder_id,
                ));
            } else {
                // custom Gcode
                gcode.push_str(&custom_gcode.extra);
            }
        }
        // Upstream's unconditional trailing newline, which lands *after* the
        // one the pause branch already added: a pause event is followed by a
        // blank line and a custom one is not.
        gcode.push('\n');
        gcode
    }

    /// `process_layer`'s `insert_timelapse_gcode` lambda (GCode.cpp:4632-4689).
    ///
    /// Renders `time_lapse_gcode` with the eight variables upstream binds and
    /// returns it; the retractions placed around each call site are ported
    /// separately, which is what `printer_structure` changes in a file with no
    /// timelapse template.
    ///
    /// Its side effect is upstream's: the writer forgets its position whenever
    /// the rendered template came out non-empty (GCode.cpp:4926-4927), and the
    /// render is non-empty exactly when `time_lapse_gcode` is - everything
    /// `TimelapsePosPicker` contributes is placeholder *values*, never whether
    /// there is any text, which is why that side effect was reproducible before
    /// the text was. A writer whose position is unknown splits its next
    /// `travel_to_xyz` into an XY move and then a Z move, which is what the
    /// ground truth does at the top of every layer (`G1 X123.659 Y115.52` then
    /// `G1 Z.4` on `M10-P13`) where a single combined `G1 X.. Y.. Z..` had been
    /// swallowing the Z hop's descent.
    ///
    /// Still missing with it: the `M624`/`M625` label-id wrapper, which needs
    /// the per-object label ids and `_encode_label_ids_to_base64` (not ported
    /// anywhere -- see the per-object label block in `process_layer`), and
    /// `TimelapsePosPicker`.
    ///
    /// # `TimelapsePosPicker`: reachable, but not what the corpus loses
    ///
    /// `docs/LEDGER.md` filed it under "GUI / non-FDM / not needed headless".
    /// That is wrong on the evidence: it lives in `libslic3r/GCode/`, is a
    /// `GCode` member (GCode.hpp:536), is initialised from `_do_export`
    /// (GCode.cpp:2398) and is called from `process_layer` (GCode.cpp:4910).
    /// Nothing about it is GUI-bound -- it is Clipper geometry over
    /// `Layer::lslices` and `PrintInstance` bounding boxes, about 612 lines, all
    /// of whose dependencies this port already has.
    ///
    /// It is skipped here anyway, for a reason that holds regardless: the only
    /// thing it contributes is the *value* of `timelapse_pos_x`,
    /// `timelapse_pos_y` and `has_timelapse_safe_pos`, and exactly two of
    /// v2.3.2's machine profiles reference any of the three -- `Bambu Lab H2D
    /// 0.4 nozzle` and `Bambu Lab H2D Pro 0.4 nozzle`, both dual-nozzle. Every
    /// other `time_lapse_gcode` in the tree, the Bambu Lab P1S one in
    /// `tests/fixtures` included, reads only `timelapse_type` and `layer_z`.
    /// The 56-case corpus is 51 P1S and 5 Ender-3 S1, so the picker costs it
    /// nothing. What the corpus was losing was this function's *template*, which
    /// is now rendered.
    ///
    /// The three variables are therefore bound to `DefaultTimelapsePos`
    /// (`(0, 0)`, TimelapsePosPicker.hpp:12) and `has_timelapse_safe_pos =
    /// false`, which is also what upstream's own `pick_pos_for_all_layer`
    /// returns for a by-object print or below the extruder height gap. A profile
    /// that reads them -- an H2D -- would park at the origin instead of at a
    /// picked safe spot, so this is the one case where the port must not be
    /// trusted. Porting the picker is the fix; it is not blocked on anything.
    fn insert_timelapse_gcode(&mut self, print: &Print, print_z: f64) -> String {
        // `PosPickCtx` / `m_timelapse_pos_picker.pick_pos(ctx)`, stubbed: see
        // the note above for why the picked position is the default one.
        let timelapse_pos = (0i32, 0i32);
        let has_timelapse_safe_pos = false;

        let mut timelapse_gcode = String::new();
        let templ = print.config().time_lapse_gcode().to_string();
        if !templ.is_empty() {
            let map = self.config.physical_extruder_map().to_vec();
            let curr_extruder = self
                .writer
                .filament()
                .map(|f| f.extruder_id() as usize)
                .unwrap_or(0);
            let filament_id = self.writer.filament().map(|f| f.id()).unwrap_or(0);
            let mut cfg = DynamicConfig::new();
            cfg.set_key_value("layer_num", ConfigOption::Int(self.layer_index));
            cfg.set_key_value("layer_z", ConfigOption::Float(print_z));
            cfg.set_key_value("max_layer_z", ConfigOption::Float(self.max_layer_z as f64));
            cfg.set_key_value(
                "most_used_physical_extruder_id",
                ConfigOption::Int(get_at_i32(&map, self.most_used_extruder)),
            );
            cfg.set_key_value(
                "curr_physical_extruder_id",
                ConfigOption::Int(get_at_i32(&map, curr_extruder)),
            );
            cfg.set_key_value("timelapse_pos_x", ConfigOption::Int(timelapse_pos.0));
            cfg.set_key_value("timelapse_pos_y", ConfigOption::Int(timelapse_pos.1));
            cfg.set_key_value(
                "has_timelapse_safe_pos",
                ConfigOption::Bool(has_timelapse_safe_pos),
            );
            // Upstream's template name is `"timelapse_gcode"` even though the
            // option is `time_lapse_gcode`; it only shows up in the error text.
            timelapse_gcode =
                self.placeholder_parser_process_over("timelapse_gcode", &templ, filament_id, Some(&cfg))
                    + "\n";
        }

        // "if (!timelapse_gcode.empty())" -- guarded upstream, so a machine with
        // no template keeps its known position and its combined
        // `G1 X.. Y.. Z..` layer-start move.
        if !timelapse_gcode.is_empty() {
            self.writer.set_current_position_clear(false);
            if let Some(z) = wipe_tower_integration::get_last_z_from_gcode(&timelapse_gcode) {
                let mut pos = self.writer.get_position();
                pos.z = z;
                self.writer.set_position(pos);
            }
        }

        timelapse_gcode
    }

    /// `process_layer`'s `insert_wrapping_detection_gcode` lambda
    /// (GCode.cpp:4701-4721): the machine's `wrapping_detection_gcode`, with
    /// `layer_num`, `layer_z`, `max_layer_z` and the most used and current
    /// physical extruders; then the writer forgets its position, and takes the
    /// template's last Z if it moved one.
    fn insert_wrapping_detection_gcode(&mut self, print: &Print, print_z: f64) -> String {
        let mut wrapping_gcode = String::new();
        let templ = print.config().wrapping_detection_gcode().to_string();
        if print.config().enable_wrapping_detection() && !templ.is_empty() {
            let map = self.config.physical_extruder_map().to_vec();
            let curr_extruder = self
                .writer
                .filament()
                .map(|f| f.extruder_id() as usize)
                .unwrap_or(0);
            let filament_id = self.writer.filament().map(|f| f.id()).unwrap_or(0);
            let mut cfg = DynamicConfig::new();
            cfg.set_key_value("layer_num", ConfigOption::Int(self.layer_index));
            cfg.set_key_value("layer_z", ConfigOption::Float(print_z));
            cfg.set_key_value("max_layer_z", ConfigOption::Float(self.max_layer_z as f64));
            cfg.set_key_value(
                "most_used_physical_extruder_id",
                ConfigOption::Int(get_at_i32(&map, self.most_used_extruder)),
            );
            cfg.set_key_value(
                "curr_physical_extruder_id",
                ConfigOption::Int(get_at_i32(&map, curr_extruder)),
            );
            wrapping_gcode = self.placeholder_parser_process_over(
                "wrapping_detection_gcode",
                &templ,
                filament_id,
                Some(&cfg),
            ) + "\n";
        }
        self.writer.set_current_position_clear(false);
        if let Some(z) = wipe_tower_integration::get_last_z_from_gcode(&wrapping_gcode) {
            let mut pos = self.writer.get_position();
            pos.z = z;
            self.writer.set_position(pos);
        }
        wrapping_gcode
    }

    /// `GCode::process_layer(...)` for the non-sequential print: the layer change
    /// custom G-code, then per extruder of `layer_tools` the skirt, the tool
    /// change (through the wipe tower when there is one), the brim on the
    /// first layer, and each object instance's perimeters, infill and support
    /// that this extruder prints, wiping extrusions first.
    pub fn process_layer(
        &mut self,
        print: &Print,
        layers: &[LayerToPrint],
        print_z: f64,
        last_layer: bool,
        layer_tools: &mut crate::gcode::tool_ordering::LayerTools,
    ) -> Result<LayerResult, SlicingError> {
        let mut gcode = String::new();

        // Upstream computes `first_layer` from `layer.id() == 0 &&
        // abs(layer.bottom_z()) < EPSILON`. `layer_index` is still the *previous*
        // layer's index here (`change_layer` increments it below), so `< 0`
        // identifies the same layer for the non-sequential single-plate path
        // this generator covers.
        let first_layer = self.layer_index < 0;
        self.writer.set_is_first_layer(first_layer);
        // `is_through_overhang` reads `m_layer->print_z` and every object of
        // `m_curr_print`; take the snapshot once for this layer.
        self.overhangs_for_lift =
            crate::print_object::overhangs_for_lift::OverhangsForLift::new(print.objects(), Some(print_z));

        // `m_config.apply(layer.object()->config(), true)`: "initialize config
        // with the 1st object to be printed at this layer". Upstream's `layer`
        // is the first `LayerToPrint` with an object layer, or the first one
        // with a support layer when the set is support-only.
        //
        // Without this every `PrintObjectConfig` option keeps its built-in
        // default instead of the profile's value -- `default_acceleration`
        // (500 vs 10000), `travel_acceleration`, `initial_layer_acceleration`
        // and every per-role acceleration -- which put a 20x too small `M204 S`
        // in front of most extrusions.
        if let Some(ltp) = layers
            .iter()
            .find(|l| l.object_layer.is_some())
            .or_else(|| layers.iter().find(|l| l.support_layer.is_some()))
        {
            let object_config = print.objects()[ltp.object_idx].config().clone();
            let _ = self.config.apply(&*object_config, true);
        }

        // The `for (const auto &layer_to_print : layers)` loop that primes the
        // variable-speed overhang pass, immediately before upstream groups the
        // extrusions by extruder. It shifts each object's cached outline down a
        // layer, so that by the time `_extrude` runs, `prev_layer_boundaries`
        // holds the layer *below* the one being emitted.
        //
        // The `enable_overhang_speed` gate is upstream's and it is per region,
        // not per print: a layer where no region with extrusions asks for
        // overhang speeds is skipped entirely, which also means the *next*
        // layer's "previous layer" is the last one that did ask. Preserved.
        for ltp in layers {
            let Some(li) = ltp.object_layer else { continue };
            let object = &print.objects()[ltp.object_idx];
            let layer = &object.layers()[li];
            let enable_overhang_speed = layer.regions().iter().any(|r| {
                r.has_extrusions()
                    && print
                        .get_print_region(r.region_id())
                        .config()
                        .enable_overhang_speed()
            });
            if enable_overhang_speed {
                self.extrusion_quality_estimator.prepare_for_new_layer(
                    ltp.object_idx,
                    Some(&layer.lslices),
                    &layer.curled_lines,
                );
            }
        }

        // "Check whether it is possible to apply the spiral vase logic for this
        // layer. Just a reminder: spiral vase mode is allowed for a single
        // object, single material print only."
        self.enable_loop_clipping = true;
        let mut spiral_vase_enable = false;
        if self.spiral_vase.is_some() && layers.len() == 1 && layers[0].support_layer.is_none() {
            if let Some(li) = layers[0].object_layer {
                let object = &print.objects()[layers[0].object_idx];
                let layer = &object.layers()[li];
                let layer_id = layer.id();
                let mut enable = (layer_id > 0 || !print.has_brim())
                    && (layer_id >= print.config().skirt_height().max(0) as usize
                        && !print.has_infinite_skirt());
                if enable {
                    for region in layer.regions() {
                        let bottom_shell_layers = print
                            .get_print_region(region.region_id())
                            .config()
                            .bottom_shell_layers();
                        if bottom_shell_layers.max(0) as usize > layer_id
                            || region.perimeters.items_count() > 1
                            || region.fills.items_count() > 0
                        {
                            enable = false;
                            break;
                        }
                    }
                }
                spiral_vase_enable = enable;
                // If spiral vase is going to be applied to this layer, disable
                // loop clipping.
                self.enable_loop_clipping = !enable;
            }
        }

        // -- processor tags ---------------------------------------------------
        let _ = writeln!(gcode, ";{}", self.reserved_tag(ETags::LayerChange));
        if self.is_bbl_printer {
            let _ = writeln!(gcode, "; Z_HEIGHT: {}", FloatG(print_z));
        } else {
            let _ = writeln!(gcode, ";Z:{}", FloatG(print_z));
        }
        let height = if first_layer {
            print_z as f32
        } else {
            print_z as f32 - self.last_layer_z
        };
        let _ = writeln!(
            gcode,
            ";{}{}",
            self.reserved_tag(ETags::Height),
            FloatG(height as f64)
        );
        // Update the caches the custom G-code templates read as `max_layer_z`.
        self.last_layer_z = print_z as f32;
        self.max_layer_z = self.max_layer_z.max(self.last_layer_z);
        self.last_layer_height = height;

        // `before_layer_change_gcode`, then the layer change, then
        // `layer_change_gcode`.
        //
        // Upstream passes `layer_num` / `layer_z` / `max_layer_z` as a
        // per-call `DynamicConfig` override rather than mutating the parser's
        // own config; [`Self::placeholder_parser_process`] takes the same
        // override so the variables do not leak into later templates.
        let before = self.config.before_layer_change_gcode().to_string();
        if !before.is_empty() {
            let mut cfg = DynamicConfig::new();
            cfg.set_key_value("layer_num", ConfigOption::Int(self.layer_index + 1));
            cfg.set_key_value("layer_z", ConfigOption::Float(print_z));
            cfg.set_key_value("max_layer_z", ConfigOption::Float(self.max_layer_z as f64));
            let s = self.placeholder_parser_process_over("before_layer_change_gcode", &before, 0, Some(&cfg));
            gcode.push_str(&s);
            ensure_newline(&mut gcode);
        }

        gcode.push_str(&self.change_layer(print_z));

        // The non-BBL timelapse site (GCode.cpp:4450-4458). A Bambu Lab printer
        // gets its stop from `insert_timelapse_gcode` at a position
        // `printer_structure` chooses; everybody else gets the template here,
        // right after the layer change, with only the three layer variables
        // bound -- no `TimelapsePosPicker`, no physical extruder ids.
        if !self.config.time_lapse_gcode().is_empty() && !self.is_bbl_printer {
            let filament_id = self.writer.filament().map(|f| f.id()).unwrap_or(0);
            let mut cfg = DynamicConfig::new();
            cfg.set_key_value("layer_num", ConfigOption::Int(self.layer_index));
            cfg.set_key_value("layer_z", ConfigOption::Float(print_z));
            cfg.set_key_value("max_layer_z", ConfigOption::Float(self.max_layer_z as f64));
            let templ = print.config().time_lapse_gcode().to_string();
            let s = self.placeholder_parser_process_over("timelapse_gcode", &templ, filament_id, Some(&cfg));
            gcode.push_str(&s);
            // `+ "\n"` unconditionally upstream, not `writeln`.
            gcode.push('\n');
        }

        let layer_change = self.config.layer_change_gcode().to_string();
        if !layer_change.is_empty() {
            let map = self.config.physical_extruder_map().to_vec();
            let mut cfg = DynamicConfig::new();
            cfg.set_key_value(
                "most_used_physical_extruder_id",
                ConfigOption::Int(get_at_i32(&map, self.most_used_extruder)),
            );
            cfg.set_key_value("layer_num", ConfigOption::Int(self.layer_index));
            cfg.set_key_value("layer_z", ConfigOption::Float(print_z));
            // **Preserved quirk.** `max_layer_z` is deliberately *not* offered
            // here. Upstream writes it into the same `DynamicConfig` on the line
            // *after* `placeholder_parser_process` returns (GCode.cpp:4469), so
            // the value lands in a local that is then discarded; and there is no
            // global `max_layer_z` in the parser's context either. A
            // `layer_change_gcode` that references it therefore fails to render
            // upstream, and must here too. No v2.3.2 profile does.
            let s = self.placeholder_parser_process_over("layer_change_gcode", &layer_change, 0, Some(&cfg));
            gcode.push_str(&s);
            ensure_newline(&mut gcode);
        }

        // "BBS: set layer time fan speed after layer change gcode"
        // (GCode.cpp:4472). Unconditional, and nothing in libslic3r reads it
        // back -- it is a marker for the printer's own firmware -- so it is pure
        // text parity: 60 of these per BBL file in the ground truth against 0
        // before this line existed.
        gcode.push_str(";_SET_FAN_SPEED_CHANGING_LAYER\n");

        // -- the transition from the first layer to the second ----------------
        //
        // GCode.cpp:4562-4608's `!first_layer && !m_second_layer_things_done`
        // block, in upstream's order. It is invisible on the 56-case corpus
        // because no fixture profile changes a temperature, an acceleration or a
        // jerk between layers 1 and 2 and none sets `scan_first_layer` - which
        // is why only its first line (`enable_power_loss_recovery`, new in
        // v2.3.2 with `7c91459c3`) used to be here. On a real printer the
        // omission ran the entire job at the first layer's nozzle and bed
        // temperature.
        //
        // `second_layer_things_done` is still set at the end of `process_layer`
        // rather than here; the condition is the same (`layer_index >= 1`), so
        // this fires exactly once, on the second layer.
        if !first_layer && !self.second_layer_things_done {
            // Orca: set power loss recovery
            let plr_mode = print.config().enable_power_loss_recovery();
            gcode.push_str(&self.writer.enable_power_loss_recovery(plr_mode));

            // "BBS: open first layer inspection at second layer" -- and
            // "retract first to avoid droping when scan model", which is
            // `this->retract()` with every default argument, so a normal lift.
            if print.is_bbl_printer() && print.config().scan_first_layer() {
                let r = self.retract(false, false, LiftType::NormalLift, false, ExtrusionRole::None);
                gcode.push_str(&r);
                gcode.push_str("M976 S1 P1 ; scan model before printing 2nd layer\n");
                gcode.push_str("M400 P100\n");
                let u = self.unretract();
                gcode.push_str(&u);
            }

            // "Reset acceleration at sencond layer" [sic]. Both resets are
            // gated on the *initial-layer* override having been non-zero as
            // well: with `initial_layer_acceleration = 0` the first layer never
            // left `default_acceleration`, so there is nothing to undo.
            // `floor(x + 0.5)` is upstream's rounding, not a cast.
            if self.config.default_acceleration() > 0. && self.config.initial_layer_acceleration() > 0. {
                let a = (self.config.default_acceleration() + 0.5).floor() as u32;
                gcode.push_str(&self.writer.set_print_acceleration(a));
            }
            if self.config.default_jerk() > 0. && self.config.initial_layer_jerk() > 0. {
                let j = self.config.default_jerk();
                gcode.push_str(&self.writer.set_jerk_xy(j));
            }

            // "Transition from 1st to 2nd layer. Adjust nozzle temperatures as
            // prescribed by the nozzle dependent nozzle_temperature_initial_layer
            // vs. temperature settings."
            //
            // `m_ooze_prevention.enable` is not ported as a struct, but its
            // value is `ooze_prevention && !single_extruder_multi_material`
            // (GCode.cpp:2242), so the whole guard reduces to
            // `single_extruder_multi_material || ooze_prevention`.
            let semm = print.config().single_extruder_multi_material();
            let only_current = semm || print.config().ooze_prevention();
            let current_filament = self.writer.filament().map(|f| f.id());
            let ids: Vec<u32> = self.writer.extruders().iter().map(|e| e.id()).collect();
            for id in ids {
                // "In single extruder multi material mode, set the temperature
                // for the current extruder only." Upstream compares the
                // extruder's id against `m_writer.filament()->id()`.
                if only_current && Some(id) != current_filament {
                    continue;
                }
                let temperature = get_at_i32(print.config().nozzle_temperature(), id as usize);
                let initial = get_at_i32(print.config().nozzle_temperature_initial_layer(), id as usize);
                if temperature > 0 && temperature != initial {
                    gcode.push_str(&self.writer.set_temperature(temperature as u32, false, id as i32));
                }
            }

            // BBS: the bed temperature for the rest of the print.
            //
            // `get_highest_bed_temperature(false, print)` walks
            // `print.get_slice_used_filaments(false)`, which this port does not
            // carry; the writer's extruder list is the same stand-in
            // `set_placeholder_parser_variables` already uses for the
            // first-layer figure. `get_bed_temperature(first_extruder_id,
            // false, curr_bed_type)` is the other arm, over the non-first-layer
            // bed-temperature key of the current plate type.
            let bed_key = self.config.curr_bed_type().bed_temp_key();
            let bed_temps = match self.config.option(bed_key) {
                Some(ConfigOption::Ints { values, .. }) => values.clone(),
                _ => Vec::new(),
            };
            let first_extruder_id = layer_tools.extruders.first().copied().unwrap_or(0);
            let bed_temp = match self.config.bed_temperature_formula() {
                crate::print_config::BedTempFormula::HighestTemp => self
                    .writer
                    .extruders()
                    .iter()
                    .fold(0, |acc, e| acc.max(get_at_i32(&bed_temps, e.id() as usize))),
                _ => get_at_i32(&bed_temps, first_extruder_id as usize),
            };
            gcode.push_str(&self.writer.set_bed_temperature(bed_temp, false));
            // "Mark the temperature transition from 1st to 2nd layer to be
            // finished" -- see the note above on where this port sets it.
        }

        // `if (single_object_instance_idx == size_t(-1))`: the non-sequential
        // print, which is the only one this generator produces.
        // (GCode.cpp:4610-4613.)
        {
            let item = layer_tools.custom_gcode.and_then(|i| {
                print
                    .model()
                    .get_curr_plate_custom_gcodes()
                    .gcodes
                    .into_iter()
                    .nth(i)
            });
            gcode.push_str(&self.emit_custom_gcode_per_print_z(print, item.as_ref()));
        }

        // -- where the timelapse stop goes: `printer_structure` ---------------
        //
        // GCode.cpp:4156-4174 and 4691-4696. A "traditional" timelapse -- the
        // toolhead parks mid-layer -- is used on an i3 printer outside spiral
        // vase mode, and on a multi-extruder one; the stop then goes between the
        // walls and the infill, or at the end of the layer. Every other printer
        // stops right here, at the start of the layer, behind a retraction.
        let mut timelapse = {
            let is_i3_printer = self.config.printer_structure() == crate::print_config::PrinterStructure::I3;
            let is_multi_extruder = self.config.nozzle_diameter().len() > 1;
            // `ZHopType`: 0 auto, 1 normal, 2 slope, 3 spiral.
            let auto_lift_type = if matches!(self.z_hop_type(), 0 | 2 | 3) {
                LiftType::SpiralLift
            } else {
                LiftType::NormalLift
            };
            TimelapseStop {
                is_i3_printer,
                // `if ((!m_wipe_tower || !m_wipe_tower->enable_timelapse_print()) &&
                //      (is_BBL_Printer() || !m_config.time_lapse_gcode.value.empty()))`.
                //
                // The second conjunct is v2.3.2's (GCode.cpp:4433): a printer
                // that is neither a Bambu Lab machine nor carrying a timelapse
                // template has nothing to stop *for*, so it does not stop. At
                // the old pin it stopped anyway, and the retraction that stop
                // carries is pure cost: on the five Creality `*-P4` cases it is
                // one extra mid-layer retract-wipe-lift per layer, between the
                // walls and the infill, on travels far below
                // `retraction_minimum_travel`.
                need_insert_for_traditional: self
                    .wipe_tower
                    .as_ref()
                    .is_none_or(|w| !w.enable_timelapse_print())
                    && (self.is_bbl_printer || !self.config.time_lapse_gcode().is_empty())
                    && ((is_i3_printer && self.spiral_vase.is_none()) || is_multi_extruder),
                has_inserted: false,
                has_inserted_wrapping_detection: false,
                print_z,
                auto_lift_type,
            }
        };
        // "Equivalent to the timelapse gcode placed in layer_change_gcode".
        // `&& is_BBL_Printer()` is v2.3.2's (GCode.cpp:4961): the layer-start
        // stop, like the traditional one above, is a Bambu Lab feature, and the
        // retraction it carries is otherwise a per-layer cost on every other
        // machine.
        if !timelapse.need_insert_for_traditional && self.is_bbl_printer {
            if self.retract_when_changing_layer() {
                gcode.push_str(&self.retract(
                    false,
                    false,
                    timelapse.auto_lift_type,
                    true,
                    ExtrusionRole::None,
                ));
            }
            gcode.push_str(&self.insert_timelapse_gcode(print, timelapse.print_z));
        }

        if let Some(wt) = self.wipe_tower.as_mut() {
            wt.set_is_first_print(true);
        }

        // -- group the extrusions by extruder, object, island and region -------
        //
        // GCode.cpp:4386-4595. "We now define a strategy for building perimeters
        // and fills. The separation between regions doesn't matter in terms of
        // printing order, as we follow another logic instead:
        // - we group all extrusions by extruder so that we minimize toolchanges
        // - we start from the last used extruder
        // - for each extruder, we group extrusions by island
        // - for each island, we extrude perimeters first, unless user set the
        //   infill_first option
        // (Still, we have to keep track of regions because we need to apply
        // their config)"
        let has_wipe_tower = layer_tools.has_wipe_tower && self.wipe_tower.is_some();
        let is_anything_overridden = layer_tools.wiping_extrusions().is_anything_overridden();
        let layer_extruders = layer_tools.extruders.clone();
        let first_extruder_id = layer_extruders.first().copied().unwrap_or(0);
        let num_print_regions = print.num_print_regions();
        let mut by_extruder: std::collections::BTreeMap<u32, Vec<ObjectByExtruder>> =
            std::collections::BTreeMap::new();
        for (layer_to_print_idx, ltp) in layers.iter().enumerate() {
            let object = &print.objects()[ltp.object_idx];
            if let Some(si) = ltp.support_layer {
                let support_fills = &object.support_layers()[si].support_fills;
                if !support_fills.entities.is_empty() {
                    let (support_extruder, interface_extruder, has_support, has_interface) =
                        support_extruders(
                            print,
                            ltp.object_idx,
                            support_fills,
                            layer_tools,
                            first_extruder_id,
                        );
                    // "Both the support and the support interface are printed with
                    // the same extruder, therefore the interface may be
                    // interleaved with the support base."
                    let single_extruder = !has_support || support_extruder == interface_extruder;
                    // "Assign an extruder to the base."
                    let obj = object_by_extruder(
                        &mut by_extruder,
                        if has_support {
                            support_extruder
                        } else {
                            interface_extruder
                        },
                        layer_to_print_idx,
                        layers.len(),
                    );
                    obj.support = Some(si);
                    obj.support_extrusion_role = if single_extruder {
                        ExtrusionRole::Mixed
                    } else {
                        ExtrusionRole::SupportMaterial
                    };
                    if !single_extruder && has_interface {
                        let obj_interface = object_by_extruder(
                            &mut by_extruder,
                            interface_extruder,
                            layer_to_print_idx,
                            layers.len(),
                        );
                        obj_interface.support = Some(si);
                        obj_interface.support_extrusion_role = ExtrusionRole::SupportMaterialInterface;
                    }
                }
            }

            let Some(li) = ltp.object_layer else { continue };
            let layer = &object.layers()[li];
            let n_slices = layer.lslices.len();
            let layer_surface_bboxes = &layer.lslices_bboxes;
            // "Traverse the slices in an increasing order of bounding box size, so
            // that the islands inside another islands are tested first, so we
            // can just test a point inside ExPolygon::contour and we may skip
            // testing the holes." `std::sort`, not stable: MSVC's tie order.
            let mut slices_test_order: Vec<usize> = (0..n_slices).collect();
            let bbox_area = |i: usize| -> f64 {
                let bb = &layer_surface_bboxes[i];
                (bb.max.x - bb.min.x) as f64 * (bb.max.y - bb.min.y) as f64
            };
            crate::algorithm::msvc_sort::msvc_sort_by(&mut slices_test_order, |&i, &j| {
                bbox_area(i) < bbox_area(j)
            });
            let point_inside_surface = |i: usize, point: Point| -> bool {
                let bbox = &layer_surface_bboxes[i];
                point.x >= bbox.min.x
                    && point.x < bbox.max.x
                    && point.y >= bbox.min.y
                    && point.y < bbox.max.y
                    && layer.lslices[i].contour.contains(point)
            };
            let num_copies = object.instances().len();

            for (region_idx, layerm) in layer.regions().iter().enumerate() {
                // "Translate to a Print specific PrintRegion."
                let print_region_id = layerm.region_id();
                let region = print.get_print_region(print_region_id);
                // "The process is almost the same for perimeters and infills - we
                // will do it in a cycle that repeats twice"
                for entity_type in [RegionEntityType::Infill, RegionEntityType::Perimeters] {
                    let (list, entities) = match entity_type {
                        RegionEntityType::Infill => {
                            (crate::gcode::tool_ordering::EntityList::Fills, &layerm.fills)
                        }
                        RegionEntityType::Perimeters => (
                            crate::gcode::tool_ordering::EntityList::Perimeters,
                            &layerm.perimeters,
                        ),
                    };
                    for (entity_idx, ee) in entities.entities.iter().enumerate() {
                        // "extrusions represents infill or perimeter extrusions of a
                        // single island."
                        let single;
                        let extrusions: &ExtrusionEntityCollection = match ee {
                            ExtrusionEntity::Collection(c) => c,
                            other => {
                                let mut c = ExtrusionEntityCollection::default();
                                c.entities.push(other.clone());
                                single = c;
                                &single
                            }
                        };
                        // "This shouldn't happen but first_point() would fail."
                        if extrusions.entities.is_empty() {
                            continue;
                        }
                        // "This extrusion is part of certain Region, which tells us
                        // which extruder should be used for it:"
                        let mut correct_extruder_id = layer_tools.extruder(extrusions, region);
                        if !layer_tools.has_extruder(correct_extruder_id) {
                            // "this entity is not overridden, but its extruder is not in
                            // layer_tools - we'll print it by last extruder on this layer
                            // (could happen e.g. when a wiping object is taller than
                            // others - dontcare extruders are eradicated from
                            // layer_tools)"
                            correct_extruder_id = layer_tools
                                .extruders
                                .last()
                                .copied()
                                .unwrap_or(correct_extruder_id);
                        }
                        let mut entity_overrides: Option<Vec<i32>> = None;
                        let mut printing_extruders: Vec<u32> = Vec::new();
                        if is_anything_overridden {
                            entity_overrides = layer_tools
                                .wiping_extrusions
                                .get_extruder_overrides(
                                    &crate::gcode::tool_ordering::EntityKey {
                                        object_idx: ltp.object_idx,
                                        layer_idx: li,
                                        layer_region_idx: region_idx,
                                        list,
                                        entity_idx,
                                    },
                                    correct_extruder_id as i32,
                                    num_copies,
                                )
                                .cloned();
                            match &entity_overrides {
                                None => printing_extruders.push(correct_extruder_id),
                                Some(per_copy) => {
                                    for &extruder in per_copy {
                                        printing_extruders.push(if extruder >= 0 {
                                            // "at least one copy is overridden to use
                                            // this extruder"
                                            extruder as u32
                                        } else {
                                            // "at least one copy would normally be
                                            // printed with this extruder"
                                            (-extruder - 1) as u32
                                        });
                                    }
                                    printing_extruders.sort_unstable();
                                    printing_extruders.dedup();
                                }
                            }
                        } else {
                            printing_extruders.push(correct_extruder_id);
                        }

                        // "Now we must add this extrusion into the by_extruder map,
                        // once for each extruder that will print it:"
                        let first_point = extrusions.first_point();
                        for &extruder in &printing_extruders {
                            let obj = object_by_extruder(
                                &mut by_extruder,
                                extruder,
                                layer_to_print_idx,
                                layers.len(),
                            );
                            if obj.islands.is_empty() {
                                obj.islands.resize_with(n_slices + 1, Island::default);
                            }
                            #[allow(clippy::needless_range_loop)]
                            for i in 0..=n_slices {
                                let last = i == n_slices;
                                let island_idx = if last { n_slices } else { slices_test_order[i] };
                                // "extrusions->first_point does not fit inside any slice"
                                // or "fits inside ith slice"
                                if last || point_inside_surface(island_idx, first_point) {
                                    let island = &mut obj.islands[island_idx];
                                    if island.by_region.is_empty() {
                                        island
                                            .by_region
                                            .resize_with(num_print_regions, IslandRegion::default);
                                    }
                                    island.by_region[print_region_id].append(
                                        entity_type,
                                        extrusions,
                                        entity_overrides.as_ref(),
                                    );
                                    break;
                                }
                            }
                        }
                    }
                }
            }
        }

        // -- the order objects print in, per extruder -------------------------
        //
        // GCode.cpp:4599-4622. With a prime tower the instances are chained
        // outward from it, and reversed so the nearest prints last, next to the
        // tower.
        let mut filament_to_print_instances: std::collections::BTreeMap<u32, Vec<InstanceToPrint>> =
            std::collections::BTreeMap::new();
        for &filament_id in &layer_extruders {
            let Some(objects_by_extruder) = by_extruder.get(&filament_id) else {
                continue;
            };
            let config = print.config();
            let has_prime_tower = config.enable_prime_tower()
                && print.extruders(false).len() > 1
                && ((config.print_sequence() == crate::print_config::PrintSequence::ByLayer
                    && config.print_order() == crate::print_config::PrintOrder::Default)
                    || (config.print_sequence() == crate::print_config::PrintSequence::ByObject
                        && print.objects().len() == 1));
            let instances = if has_prime_tower {
                let plate_idx = print.get_plate_index();
                // `Point wt_pos(wipe_tower_x.get_at(plate_idx), wipe_tower_y.get_at(plate_idx))`:
                // the tower's position in *millimetres*, stored in a scaled
                // `Point` (`Point(double, double)` rounds). Preserved.
                let wt_pos = Point::from_f64(
                    get_at_f64(config.wipe_tower_x(), plate_idx),
                    get_at_f64(config.wipe_tower_y(), plate_idx),
                );
                // Quirk preserved: `objects_by_extruder` is indexed by the
                // `LayerToPrint`, and upstream reads that index as an object index
                // (`print.get_object(obj_idx)`).
                let mut print_objects: Vec<usize> = Vec::new();
                for (obj_idx, object_by_extruder) in objects_by_extruder.iter().enumerate() {
                    if object_by_extruder.islands.is_empty() && object_by_extruder.support.is_none() {
                        continue;
                    }
                    print_objects.push(obj_idx.min(print.objects().len().saturating_sub(1)));
                }
                let mut new_ordering = chain_print_object_instances(print, &print_objects, Some(wt_pos));
                new_ordering.reverse();
                sort_print_object_instances(objects_by_extruder, layers, &new_ordering)
            } else {
                let ordering = self.print_object_instances_ordering(print);
                sort_print_object_instances(objects_by_extruder, layers, &ordering)
            };
            filament_to_print_instances.insert(filament_id, instances);
        }

        // -- per extruder: skirt, tool change, then the objects -----------------
        //
        // "Extrude the skirt, brim, support, perimeters, infill ordered by the
        // extruders." (GCode.cpp:4727-5040).
        //
        // Not ported: the object labels (`gcode_label_objects`'s `; printing
        // object` comments, whose id is a pointer upstream, and the exclude-object
        // `M624`/`EXCLUDE_OBJECT_START`/`M486` blocks) and the per-object skirt.
        for (extruder_idx, &extruder_id) in layer_extruders.iter().enumerate() {
            let is_last_extruder = extruder_id == *layer_extruders.last().expect("iterating it");

            // -- skirt, on every layer the ladder reaches ------------------
            //
            // `if (print.config().skirt_type == stCombined && !print.skirt().empty())
            //      gcode += generate_skirt(...)` (GCode.cpp:4728), called for
            // every extruder upstream; only the layer's first extruder gets
            // loops (`skirt_loops_per_extruder_all_printing`), and the later
            // calls find `m_skirt_done` already holding this `print_z`. The
            // per-object skirt (`stPerObject`) is not built by this port's
            // `Print`.
            if extruder_idx == 0
                && print.config().skirt_type() == crate::print_config::SkirtType::Combined
                && !print.skirt().entities.is_empty()
            {
                if first_layer {
                    self.last_processor_extrusion_role = ExtrusionRole::None;
                }
                gcode.push_str(&self.generate_skirt(
                    print,
                    first_layer,
                    layer_tools.print_z,
                    layer_tools.has_skirt,
                )?);
            }

            // -- tool change ------------------------------------------------
            let gcode_toolchange = if has_wipe_tower {
                let mut wt = self.wipe_tower.take().expect("has_wipe_tower checked it");
                let result = self.wipe_tower_layer_tool_change(
                    &mut wt,
                    print,
                    extruder_id,
                    is_last_extruder,
                    &mut timelapse,
                    &mut gcode,
                );
                self.wipe_tower = Some(wt);
                result?
            } else {
                if self.writer.need_toolchange(extruder_id)
                    && self.config.nozzle_diameter().len() == 2
                    && self
                        .writer
                        .filament()
                        .is_some_and(|f| self.get_extruder_id(f.id()) == self.most_used_extruder)
                {
                    gcode.push_str(&self.retract(
                        false,
                        false,
                        timelapse.auto_lift_type,
                        true,
                        ExtrusionRole::None,
                    ));
                    self.writer.add_object_change_labels(&mut gcode);
                    gcode.push_str(&self.insert_timelapse_gcode(print, timelapse.print_z));
                    timelapse.has_inserted = true;
                }
                if print.config().enable_wrapping_detection() && !timelapse.has_inserted_wrapping_detection {
                    gcode.push_str(&self.retract(
                        false,
                        false,
                        timelapse.auto_lift_type,
                        true,
                        ExtrusionRole::None,
                    ));
                    gcode.push_str(&self.insert_wrapping_detection_gcode(print, print_z));
                    timelapse.has_inserted_wrapping_detection = true;
                }
                self.set_extruder_in(Some(print), extruder_id, print_z, false)
            };
            if !gcode_toolchange.is_empty() {
                // "Disable vase mode for layers that has toolchange"
                spiral_vase_enable = false;
            }
            gcode.push_str(&gcode_toolchange);

            // "let analyzer tag generator aware of a role type change"
            if layer_tools.has_wipe_tower && self.wipe_tower.is_some() {
                self.last_processor_extrusion_role = ExtrusionRole::WipeTower;
            }

            let instances_to_print = filament_to_print_instances
                .remove(&extruder_id)
                .unwrap_or_default();
            let objects_by_extruder = by_extruder.get(&extruder_id);

            // "We are almost ready to print. However, we must go through all the
            // objects twice to print the the overridden extrusions first
            // (infill/perimeter wiping feature)"
            for print_wipe_extrusions in (0..=i32::from(is_anything_overridden)).rev() {
                if is_anything_overridden && print_wipe_extrusions == 0 {
                    gcode.push_str("; PURGING FINISHED\n");
                }
                let wiping_pass = print_wipe_extrusions != 0;

                for instance_to_print in &instances_to_print {
                    let Some(object_by_extruder) =
                        objects_by_extruder.map(|v| &v[instance_to_print.layer_id])
                    else {
                        continue;
                    };
                    let ltp = &layers[instance_to_print.layer_id];
                    let object_idx = ltp.object_idx;
                    let object = &print.objects()[object_idx];
                    let object_config = object.config().clone();
                    let _ = self.config.apply(&*object_config, true);

                    // `m_layer = layer_to_print.layer()`, plus the per-layer
                    // contexts that stand in for the back pointers upstream walks
                    // from it: the object layer where there is one, the support
                    // layer otherwise.
                    self.set_layer_to_print(print, ltp);

                    // "Orca(#7946): set current obj regardless of the
                    // `enable_overhang_speed` value"
                    self.extrusion_quality_estimator.set_current_object(object_idx);

                    // "When starting a new object, use the external motion planner
                    // for the first travel move."
                    let offset = object.instances()[instance_to_print.instance_id].shift;
                    self.external_mp_on_new_copy(object_idx, offset);
                    self.set_origin(Vec2d::new(unscale(offset.x), unscale(offset.y)));

                    if let Some(si) = object_by_extruder.support {
                        let sl = &object.support_layers()[si];
                        // `m_layer = layers[instance_to_print.layer_id].support_layer`
                        let saved = (self.support_layer_islands.take(), self.layer_id);
                        self.support_layer_islands = Some(SupportIslands {
                            support_islands: sl.support_islands.clone(),
                            base_areas: sl.base_areas.clone(),
                            is_inner_tree: sl.support_type == crate::layer::SupportInnerType::Tree,
                        });
                        self.layer_id = Some(sl.layer.id() as i32);

                        // "BBS: print supports' brims first"
                        if !wiping_pass && self.obj_supports_with_brim.remove(&object.id()) {
                            if let Some(brim) = print.support_brim_map.get(&object.id()) {
                                self.set_origin(Vec2d::zero());
                                self.avoid_crossing_perimeters.set_use_external_mp(true);
                                let support_speed = self.config.support_speed();
                                for ee in &brim.entities {
                                    gcode.push_str(&self.extrude_entity(ee, "brim", support_speed)?);
                                }
                                self.avoid_crossing_perimeters.set_use_external_mp(false);
                                // "Allow a straight travel move to the first object point."
                                self.avoid_crossing_perimeters.disable_once();
                            }
                        }
                        self.external_mp_on_new_copy(object_idx, offset);
                        self.set_origin(Vec2d::new(unscale(offset.x), unscale(offset.y)));

                        // BBS
                        let wiping_extrusions = layer_tools.wiping_extrusions();
                        let role = object_by_extruder.support_extrusion_role;
                        let is_overridden = if role == ExtrusionRole::SupportMaterialInterface {
                            wiping_extrusions.is_support_interface_overridden(object_idx)
                        } else {
                            wiping_extrusions.is_support_overridden(object_idx)
                        };
                        if is_overridden == wiping_pass {
                            // "support_extrusion_role is erSupportMaterial,
                            // erSupportTransition, erSupportMaterialInterface or erMixed
                            // for all extrusion paths."
                            gcode.push_str(&self.extrude_support(&sl.support_fills, role)?);
                            // "Make sure ironing is the last"
                            if role == ExtrusionRole::Mixed || role == ExtrusionRole::SupportMaterialInterface
                            {
                                gcode.push_str(
                                    &self.extrude_support(&sl.support_fills, ExtrusionRole::Ironing)?,
                                );
                            }
                        }

                        // `m_layer = layer_to_print.layer()`
                        self.support_layer_islands = saved.0;
                        self.layer_id = saved.1;
                    }

                    // "FIXME order islands? Sequential tool path ordering of multiple
                    // parts within the same object, aka. perimeter tracking (#5511)"
                    for island in &object_by_extruder.islands {
                        let by_region_per_copy;
                        let by_region_specific: &[IslandRegion] = if is_anything_overridden {
                            by_region_per_copy = island.by_region_per_copy(
                                instance_to_print.instance_id,
                                extruder_id,
                                wiping_pass,
                            );
                            &by_region_per_copy
                        } else {
                            &island.by_region
                        };
                        // "BBS: add brim by obj by extruder"
                        if first_layer && !wiping_pass && self.objs_with_brim.remove(&object.id()) {
                            if let Some(brim) = print.brim_map().get(&object.id()) {
                                self.set_origin(Vec2d::zero());
                                self.avoid_crossing_perimeters.set_use_external_mp(true);
                                // `m_config.support_speed.value`: upstream passes it at
                                // GCode.cpp:4946. It is not a no-op even though
                                // `on_first_layer()` overrides it with
                                // `initial_layer_speed` -- `speed_for_given` runs the
                                // whole post-table ladder on an explicit speed.
                                let support_speed = self.config.support_speed();
                                for ee in &brim.entities {
                                    gcode.push_str(&self.extrude_entity(ee, "brim", support_speed)?);
                                }
                                self.avoid_crossing_perimeters.set_use_external_mp(false);
                                // "Allow a straight travel move to the first object point."
                                self.avoid_crossing_perimeters.disable_once();
                            }
                        }
                        // "When starting a new object, use the external motion planner
                        // for the first travel move."
                        self.external_mp_on_new_copy(object_idx, offset);
                        self.set_origin(Vec2d::new(unscale(offset.x), unscale(offset.y)));

                        // "Print perimeters of regions that has is_infill_first == false"
                        gcode.push_str(&self.extrude_perimeters_by_region(
                            print,
                            by_region_specific,
                            first_layer,
                            false,
                        )?);
                        if !has_wipe_tower
                            && timelapse.need_insert_for_traditional
                            && timelapse.is_i3_printer
                            && !timelapse.has_inserted
                            && by_region_specific.iter().any(|r| !r.infills.is_empty())
                        {
                            gcode.push_str(&self.retract(
                                false,
                                false,
                                timelapse.auto_lift_type,
                                true,
                                ExtrusionRole::None,
                            ));
                            gcode.push_str(&self.insert_timelapse_gcode(print, timelapse.print_z));
                            timelapse.has_inserted = true;
                        }
                        // "Then print infill"
                        gcode.push_str(&self.extrude_infill_by_region(print, by_region_specific, false)?);
                        // "Then print perimeters of regions that has is_infill_first == true"
                        gcode.push_str(&self.extrude_perimeters_by_region(
                            print,
                            by_region_specific,
                            first_layer,
                            true,
                        )?);
                        // "ironing"
                        gcode.push_str(&self.extrude_infill_by_region(print, by_region_specific, true)?);
                    }
                }
            }
        }

        // The end-of-layer timelapse stop for a traditional-timelapse printer
        // that found no infill to stop in front of (GCode.cpp:5047-5066). The
        // `m_support_traditional_timelapse` bookkeeping around it only feeds the
        // processor result's GUI warning and is not ported.
        if timelapse.need_insert_for_traditional && !timelapse.has_inserted {
            if self.retract_when_changing_layer() {
                gcode.push_str(&self.retract(
                    false,
                    false,
                    timelapse.auto_lift_type,
                    true,
                    ExtrusionRole::None,
                ));
            }
            self.writer.add_object_change_labels(&mut gcode);
            gcode.push_str(&self.insert_timelapse_gcode(print, timelapse.print_z));
        }

        self.seam_layer_ctx = None;
        self.layer_id = None;
        self.avoid_crossing_layer_ready = false;
        self.retract_when_crossing_perimeters.clear();
        self.support_layer_islands = None;

        if !self.second_layer_things_done && self.layer_index >= 1 {
            self.second_layer_things_done = true;
        }

        // `result.cooling_buffer_flush = object_layer || raft_layer || last_layer;`
        // Upstream picks the first object layer and the first *raft* support
        // layer out of the `LayerToPrint` list; only their presence is read.
        let object_layer = layers.iter().any(|l| l.object_layer.is_some());
        let raft_layer = layers.iter().any(|l| {
            l.support_layer.is_some_and(|si| {
                let object = &print.objects()[l.object_idx];
                object.support_layers()[si].layer.id() < object.slicing_parameters().raft_layers()
            })
        });

        Ok(LayerResult {
            gcode,
            layer_id: self.layer_index.max(0) as usize,
            spiral_vase_enable,
            cooling_buffer_flush: object_layer || raft_layer || last_layer,
            nop_layer_result: false,
        })
    }
}

/// What `_do_export` works out about the filaments before it writes anything,
/// handed to [`GCodeGenerator::set_placeholder_parser_variables`].
struct ExportTools {
    initial_extruder_id: u32,
    initial_non_support_extruder_id: u32,
    /// Per nozzle, the first filament printed (`first_filaments`).
    first_filaments: Vec<i32>,
    /// Per nozzle, the first non-support filament printed.
    first_non_support_filaments: Vec<i32>,
    has_wipe_tower: bool,
    all_extruders: Vec<u32>,
}

/// `ObjectByExtruder::Island::Region::Type`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RegionEntityType {
    Perimeters,
    Infill,
}

/// `GCode::ObjectByExtruder::Island::Region`: one print region's perimeters and
/// infills within an island, with the per-copy extruder overrides of each
/// entity (`None` is upstream's null pointer, "not overridden").
#[derive(Debug, Clone, Default)]
struct IslandRegion {
    perimeters: Vec<ExtrusionEntity>,
    infills: Vec<ExtrusionEntity>,
    perimeters_overrides: Vec<Option<Vec<i32>>>,
    infills_overrides: Vec<Option<Vec<i32>>>,
}

impl IslandRegion {
    /// `Region::append(type, eec, copies_extruder)` (GCode.cpp:7505-7541): a
    /// sortable collection contributes its entities, an unsortable one itself.
    fn append(
        &mut self,
        entity_type: RegionEntityType,
        eec: &ExtrusionEntityCollection,
        copies_extruder: Option<&Vec<i32>>,
    ) {
        let (perimeters_or_infills, overrides) = match entity_type {
            RegionEntityType::Perimeters => (&mut self.perimeters, &mut self.perimeters_overrides),
            RegionEntityType::Infill => (&mut self.infills, &mut self.infills_overrides),
        };
        let old_size = perimeters_or_infills.len();
        if eec.can_sort() {
            perimeters_or_infills.extend(eec.entities.iter().cloned());
        } else {
            perimeters_or_infills.push(ExtrusionEntity::Collection(eec.clone()));
        }
        let new_size = perimeters_or_infills.len();
        if let Some(copies) = copies_extruder {
            // "Don't reallocate overrides if not needed. Missing overrides are
            // implicitely considered non-overridden."
            overrides.resize(old_size, None);
            overrides.resize(new_size, Some(copies.clone()));
        }
    }
}

/// `GCode::ObjectByExtruder::Island`.
#[derive(Debug, Clone, Default)]
struct Island {
    /// Indexed by print-wide region id; empty until something is added.
    by_region: Vec<IslandRegion>,
}

impl Island {
    /// `Island::by_region_per_copy(cache, copy, extruder, wiping_entities)`
    /// (GCode.cpp:7446-7501).
    fn by_region_per_copy(&self, copy: usize, extruder: u32, wiping_entities: bool) -> Vec<IslandRegion> {
        let has_overrides = self
            .by_region
            .iter()
            .any(|reg| !reg.infills_overrides.is_empty() || !reg.perimeters_overrides.is_empty());
        if !has_overrides {
            // "Simple case. No need to copy the regions."
            return if wiping_entities {
                Vec::new()
            } else {
                self.by_region.clone()
            };
        }
        // "Complex case. Some of the extrusions of some object instances are to
        // be printed first - those are the wiping extrusions. Some of the
        // extrusions of some object instances are printed later - those are the
        // clean print extrusions."
        let mut out = Vec::with_capacity(self.by_region.len());
        for reg in &self.by_region {
            let mut target = IslandRegion::default();
            for iter in 0..2 {
                let (entities, overrides) = if iter == 1 {
                    (&reg.infills, &reg.infills_overrides)
                } else {
                    (&reg.perimeters, &reg.perimeters_overrides)
                };
                let target_eec = if iter == 1 {
                    &mut target.infills
                } else {
                    &mut target.perimeters
                };
                if wiping_entities {
                    // "Apply overrides for this region."
                    for (i, this_override) in overrides.iter().enumerate() {
                        if this_override.as_ref().and_then(|o| o.get(copy)).copied() == Some(extruder as i32)
                        {
                            target_eec.push(entities[i].clone());
                        }
                    }
                } else {
                    // "Apply normal extrusions (non-overrides) for this region."
                    let mut i = 0;
                    while i < overrides.len() {
                        match &overrides[i] {
                            None => target_eec.push(entities[i].clone()),
                            Some(o) if o.get(copy).copied() == Some(-(extruder as i32) - 1) => {
                                target_eec.push(entities[i].clone())
                            }
                            _ => {}
                        }
                        i += 1;
                    }
                    while i < entities.len() {
                        target_eec.push(entities[i].clone());
                        i += 1;
                    }
                }
            }
            out.push(target);
        }
        out
    }
}

/// `GCode::ObjectByExtruder`: what one extruder prints of one `LayerToPrint`.
#[derive(Debug, Clone)]
struct ObjectByExtruder {
    /// The support layer's index when this extruder prints (part of) its support.
    support: Option<usize>,
    support_extrusion_role: ExtrusionRole,
    /// Indexed by `lslices` island, plus one for extrusions outside every island.
    islands: Vec<Island>,
}

impl Default for ObjectByExtruder {
    fn default() -> Self {
        Self {
            support: None,
            support_extrusion_role: ExtrusionRole::None,
            islands: Vec::new(),
        }
    }
}

/// `object_by_extruder(by_extruder, extruder_id, object_idx, num_objects)`
/// (GCode.cpp:3685-3695): the vector is sized to every `LayerToPrint` the
/// first time an extruder is seen.
fn object_by_extruder(
    by_extruder: &mut std::collections::BTreeMap<u32, Vec<ObjectByExtruder>>,
    extruder_id: u32,
    object_idx: usize,
    num_objects: usize,
) -> &mut ObjectByExtruder {
    let objects_by_extruder = by_extruder.entry(extruder_id).or_default();
    if objects_by_extruder.is_empty() {
        objects_by_extruder.resize_with(num_objects, ObjectByExtruder::default);
    }
    &mut objects_by_extruder[object_idx]
}

/// `GCode::InstanceToPrint`, by index.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct InstanceToPrint {
    /// Index into the layer's `LayerToPrint`s (and its `ObjectByExtruder`s).
    layer_id: usize,
    instance_id: usize,
}

/// `chain_print_object_instances(print_objects, start_near)`
/// (ShortestPath.cpp:1983-2005): a nearest-neighbour order of the instances by
/// their shift, as `(object index, instance index)`.
fn chain_print_object_instances(
    print: &Print,
    print_objects: &[usize],
    start_near: Option<Point>,
) -> Vec<(usize, usize)> {
    let mut object_reference_points = Vec::new();
    let mut instances = Vec::new();
    for &i in print_objects {
        let object = &print.objects()[i];
        for (j, instance) in object.instances().iter().enumerate() {
            // "Sliced PrintObjects are centered, object.instances()[j].shift is the
            // center of the PrintObject in G-code coordinates."
            object_reference_points.push(instance.shift);
            instances.push((i, j));
        }
    }
    crate::shortest_path::chain_instance_reference_points(&object_reference_points, start_near)
        .into_iter()
        .map(|idx| instances[idx])
        .collect()
}

/// `GCode::sort_print_object_instances(objects_by_extruder, layers, ordering, -1)`
/// (GCode.cpp:3710-3760), for a non-sequential print: every instance in
/// `ordering` whose object has a `LayerToPrint` here.
fn sort_print_object_instances(
    objects_by_extruder: &[ObjectByExtruder],
    layers: &[LayerToPrint],
    ordering: &[(usize, usize)],
) -> Vec<InstanceToPrint> {
    let mut out = Vec::new();
    if objects_by_extruder.is_empty() {
        return out;
    }
    for &(object_idx, instance_id) in ordering {
        // `std::lower_bound` over the objects sorted by pointer finds the first
        // `LayerToPrint` of this object; there is one per object per `print_z`.
        if let Some(layer_id) = layers.iter().position(|l| l.object_idx == object_idx) {
            if layer_id < objects_by_extruder.len() {
                out.push(InstanceToPrint {
                    layer_id,
                    instance_id,
                });
            }
        }
    }
    out
}

/// The extruders a support layer's base and interface print with:
/// `process_layer`'s support half of the `by_extruder` grouping
/// (GCode.cpp:4386-4472). Returns `(support_extruder, interface_extruder,
/// has_support, has_interface)`.
fn support_extruders(
    print: &Print,
    object_idx: usize,
    support_fills: &ExtrusionEntityCollection,
    layer_tools: &crate::gcode::tool_ordering::LayerTools,
    first_extruder_id: u32,
) -> (u32, u32, bool, bool) {
    let object_config = print.objects()[object_idx].config();
    let role = support_fills.role();
    let has_support = matches!(
        role,
        ExtrusionRole::Mixed | ExtrusionRole::SupportMaterial | ExtrusionRole::SupportTransition
    );
    let has_interface = matches!(
        role,
        ExtrusionRole::Mixed | ExtrusionRole::SupportMaterialInterface
    );
    // "Extruder ID of the support base. -1 if "don't care"." (unsigned upstream)
    let mut support_extruder = (object_config.support_filament() - 1) as u32;
    let mut support_dontcare = object_config.support_filament() == 0;
    let mut interface_extruder = (object_config.support_interface_filament() - 1) as u32;
    let mut interface_dontcare = object_config.support_interface_filament() == 0;

    // "BBS: apply wiping overridden extruders"
    let wiping_extrusions = layer_tools.wiping_extrusions();
    if support_dontcare {
        let extruder_override = wiping_extrusions.get_support_extruder_overrides(object_idx);
        if extruder_override >= 0 {
            support_extruder = extruder_override as u32;
            support_dontcare = false;
        }
    }
    if interface_dontcare {
        let extruder_override = wiping_extrusions.get_support_interface_extruder_overrides(object_idx);
        if extruder_override >= 0 {
            interface_extruder = extruder_override as u32;
            interface_dontcare = false;
        }
    }

    let config = print.config();
    let soluble = |e: u32| get_at_b(config.filament_soluble(), e as usize);
    let is_support = |e: u32| get_at_b(config.filament_is_support(), e as usize);
    if support_dontcare && !interface_dontcare {
        // "BBS: try to print support base with a filament other than interface
        // filament"
        let mut dontcare_extruder = first_extruder_id;
        for &e in &layer_tools.extruders {
            if soluble(e) || e == interface_extruder {
                continue;
            }
            dontcare_extruder = e;
            break;
        }
        support_extruder = dontcare_extruder;
    } else if support_dontcare || interface_dontcare {
        // "Some support will be printed with "don't care" material, preferably
        // non-soluble."
        let mut dontcare_extruder = first_extruder_id;
        if soluble(dontcare_extruder) {
            if let Some(&e) = layer_tools.extruders.iter().find(|&&e| !soluble(e)) {
                dontcare_extruder = e;
            }
        }
        if is_support(dontcare_extruder) {
            if let Some(&e) = layer_tools.extruders.iter().find(|&&e| !is_support(e)) {
                dontcare_extruder = e;
            }
        }
        if support_dontcare {
            support_extruder = dontcare_extruder;
        }
        if interface_dontcare {
            interface_extruder = dontcare_extruder;
        }
    }
    (support_extruder, interface_extruder, has_support, has_interface)
}

impl GCodeGenerator {
    /// `print_object_instances_ordering` of `_do_export` (GCode.cpp:2506-2510):
    /// "By default, order object instances using a nearest neighbor search.
    /// Otherwise same order as the object list".
    ///
    /// Deviation: `sort_object_instances_by_model_order` sorts by
    /// `ModelInstance::arrange_order`, which this port's model does not carry;
    /// the object list order stands in for it.
    fn print_object_instances_ordering(&self, print: &Print) -> Vec<(usize, usize)> {
        if print.config().print_order() == crate::print_config::PrintOrder::Default {
            let all: Vec<usize> = (0..print.objects().len()).collect();
            chain_print_object_instances(print, &all, None)
        } else {
            let mut out = Vec::new();
            for (i, object) in print.objects().iter().enumerate() {
                for j in 0..object.instances().len() {
                    out.push((i, j));
                }
            }
            out
        }
    }

    /// "When starting a new object, use the external motion planner for the
    /// first travel move." (`m_last_obj_copy`)
    fn external_mp_on_new_copy(&mut self, object_idx: usize, offset: Point) {
        let this_object_copy = (object_idx, offset);
        if self.last_obj_copy != Some(this_object_copy) {
            self.avoid_crossing_perimeters.use_external_mp_once();
        }
        self.last_obj_copy = Some(this_object_copy);
    }

    /// `m_layer = layer_to_print.layer()` and what this port hangs off it: the
    /// layer id, the seam context, the retraction-crossing islands, the
    /// support-island snapshot and the avoid-crossing layer
    /// (`if (m_config.reduce_crossing_wall) m_avoid_crossing_perimeters.init_layer(*m_layer)`).
    fn set_layer_to_print(&mut self, print: &Print, ltp: &LayerToPrint) {
        let object = &print.objects()[ltp.object_idx];
        self.seam_layer_ctx = ltp
            .object_layer
            .map(|li| self.seam_placer.layer_context(print, ltp.object_idx, li));
        self.layer_id = ltp
            .object_layer
            .map(|li| object.layers()[li].id() as i32)
            .or_else(|| {
                ltp.support_layer
                    .map(|si| object.support_layers()[si].layer.id() as i32)
            });
        // `m_retract_when_crossing_perimeters` caches the layer's internal
        // islands. Upstream refreshes it inside the first query of a new layer;
        // the query's own guard is `reduce_infill_retraction &&
        // sparse_infill_density > 0`, so building it here under that guard does
        // the same work at the same rate and never on a layer that will not ask.
        self.retract_when_crossing_perimeters.clear();
        if self.config.reduce_infill_retraction() && self.config.sparse_infill_density() > 0. {
            if let Some(li) = ltp.object_layer {
                self.retract_when_crossing_perimeters
                    .init_layer(print, ltp.object_idx, li);
            }
        }
        self.support_layer_islands = match (ltp.object_layer, ltp.support_layer) {
            (None, Some(si)) => {
                let sl = &object.support_layers()[si];
                Some(SupportIslands {
                    support_islands: sl.support_islands.clone(),
                    base_areas: sl.base_areas.clone(),
                    is_inner_tree: sl.support_type == crate::layer::SupportInnerType::Tree,
                })
            }
            _ => None,
        };
        self.avoid_crossing_layer_ready = false;
        if self.config.reduce_crossing_wall() {
            if let Some(li) = ltp.object_layer {
                self.avoid_crossing_perimeters
                    .init_layer(print, ltp.object_idx, li);
                self.avoid_crossing_layer_ready = true;
            }
        }
    }

    /// `GCode::extrude_perimeters(print, by_region, is_first_layer, is_infill_first)`
    /// (GCode.cpp:5620-5636).
    fn extrude_perimeters_by_region(
        &mut self,
        print: &Print,
        by_region: &[IslandRegion],
        is_first_layer: bool,
        is_infill_first: bool,
    ) -> Result<String, SlicingError> {
        let mut gcode = String::new();
        for (region_id, region) in by_region.iter().enumerate() {
            if region.perimeters.is_empty() {
                continue;
            }
            let region_config = print.get_print_region(region_id).config().clone();
            let _ = self.config.apply(&*region_config, true);
            // "BBS: for first layer, we always print wall firstly to get better bed
            // adhesive force. This behaviour is same with cura"
            let should_print = if is_first_layer {
                !is_infill_first
            } else {
                self.config.is_infill_first() == is_infill_first
            };
            if !should_print {
                continue;
            }
            for ee in &region.perimeters {
                match ee {
                    // An unsortable island collection is appended whole; walk it.
                    ExtrusionEntity::Collection(c) => gcode.push_str(&self.extrude_perimeters(c)?),
                    other => gcode.push_str(&self.extrude_entity_in_region(
                        other,
                        "perimeter",
                        -1.,
                        &region.perimeters,
                    )?),
                }
            }
        }
        Ok(gcode)
    }

    /// `GCode::extrude_infill(print, by_region, ironing)` (GCode.cpp:5638-5665):
    /// "Chain the paths hierarchically by a greedy algorithm to minimize a travel
    /// distance."
    fn extrude_infill_by_region(
        &mut self,
        print: &Print,
        by_region: &[IslandRegion],
        ironing: bool,
    ) -> Result<String, SlicingError> {
        let mut gcode = String::new();
        let extrusion_name = if ironing { "ironing" } else { "infill" };
        for (region_id, region) in by_region.iter().enumerate() {
            if region.infills.is_empty() {
                continue;
            }
            let mut extrusions: crate::extrusion_entity::ExtrusionEntities = region
                .infills
                .iter()
                .filter(|ee| (ee.role() == ExtrusionRole::Ironing) == ironing)
                .cloned()
                .collect();
            if extrusions.is_empty() {
                continue;
            }
            let region_config = print.get_print_region(region_id).config().clone();
            let _ = self.config.apply(&*region_config, true);
            crate::shortest_path::chain_and_reorder_extrusion_entities(&mut extrusions, Some(self.last_pos));
            for fill in &extrusions {
                match fill {
                    ExtrusionEntity::Collection(eec) => {
                        for ee in &eec
                            .chained_path_from(self.last_pos, ExtrusionRole::Mixed)
                            .entities
                        {
                            match ee {
                                ExtrusionEntity::Collection(inner) => {
                                    for e in &inner.entities {
                                        gcode.push_str(&self.extrude_entity(e, extrusion_name, -1.)?);
                                    }
                                }
                                other => gcode.push_str(&self.extrude_entity(other, extrusion_name, -1.)?),
                            }
                        }
                    }
                    other => gcode.push_str(&self.extrude_entity(other, extrusion_name, -1.)?),
                }
            }
        }
        Ok(gcode)
    }
}

/// `DoExport::init_gcode_processor(config, processor, silent_time_estimator_enabled)`
/// (GCode.cpp:1975-1983), the call `GCode::_do_export` makes before it hands the
/// processor a single line.
///
/// Without it the estimator plans every block against `GCodeProcessorConfig`'s
/// built-in defaults instead of the printer's `machine_max_*` envelope, so the
/// time it reports is not the printer's. Measured on the M1-P1 ground truth --
/// the file whose *own* header says 15m26s -- the processor returns 804.6 s
/// unconfigured and 917.9 s configured.
///
/// Upstream passes `print.config()` straight in. This port has no
/// `From<&PrintConfig> for GCodeProcessorConfig` yet (see that module's header),
/// so the same values are read back out of the `; CONFIG_BLOCK` that
/// [`append_full_config`] has just written from that very config.
///
/// Not ported: `enable_stealth_time_estimator`, which needs `silent_mode`.
pub fn init_gcode_processor(gcode: &str, processor: &mut crate::gcode::gcode_processor::GCodeProcessor) {
    use crate::gcode::gcode_processor::config::GCodeProcessorConfig;
    processor.apply_config(&GCodeProcessorConfig::from_gcode_footer(gcode));
}

/// The post-write chain: `run_post_process_scripts` followed by
/// `gcode_add_line_number`, applied in place to a G-code file that has just
/// been written.
///
/// # Where this sits upstream, and why it is a free function
///
/// It is **not** part of `GCode::do_export`. `do_export` writes the file and
/// stops; the chain lives one layer up, in the application, and upstream has
/// three separate call sites for it, all in
/// `slic3r/GUI/BackgroundSlicingProcess.cpp`:
///
/// * `:246` -- `run_post_process_scripts(m_temp_output_path, false, "File", …)`
///   in place, right after `export_gcode`, for BBL printers.
/// * `:804` -- `finalize_gcode()` runs it with `make_copy` for everyone else,
///   because the G-code viewer has the unprocessed file memory mapped.
/// * `:905` -- `export_gcode()` finishes with `gcode_add_line_number(export_path,
///   …)`, so the line numbering is always the *last* thing applied.
///
/// OrcaSlicer's own CLI runs neither: its call is commented out at
/// `OrcaSlicer.cpp:6093`. This port has no application layer, so the chain is
/// collected here, next to the exporter, as the one thing every path that
/// writes a G-code *file* is expected to call. Keeping it a free function
/// rather than a method is what lets [`GCodeGenerator::do_export`] and
/// `pipeline::slice_to_gcode` -- which writes its own file, because it needs to
/// retry the export with the custom templates blanked -- share a single
/// implementation instead of each growing their own.
///
/// The BBL variant (`make_copy = false`, host `"File"`) is the one modelled: a
/// library that has just written the final file has no memory-mapped original
/// to protect, and the copy upstream makes exists only for the G-code viewer.
///
/// # Divergence: the script spawn is opt-in
///
/// `allow_scripts` gates the *spawn* only. With it clear -- the default
/// everywhere in this port -- `run_post_process_scripts` still validates the
/// config and reports the scripts it would have run, and nothing is executed.
/// `gcode_add_line_number` is a pure text rewrite with no such hazard and is
/// therefore never gated; it runs whenever `gcode_add_line_number` is set.
/// See [`crate::gcode::post_processor`].
pub fn post_process_gcode_file<C: crate::print_config::dynamic::ConfigBase + ?Sized>(
    path: &std::path::Path,
    output_name: &str,
    config: &C,
    allow_scripts: bool,
) -> Result<crate::gcode::post_processor::PostProcessOutcome, SlicingError> {
    use crate::gcode::post_processor::{gcode_add_line_number, run_post_process_scripts, PostProcessOptions};

    let mut options = PostProcessOptions::for_file();
    options.allow_execution = allow_scripts;
    let outcome = run_post_process_scripts(path, output_name, config, &options)?;
    // Upstream numbers the *export* path, after every script has had its turn.
    gcode_add_line_number(&outcome.src_path, config)?;
    Ok(outcome)
}

/// `GCode::append_full_config(print, str)`: the `; key = value` dump inside the
/// `CONFIG_BLOCK`, which [`crate::gcode::gcode_processor`] parses back.
///
/// GCode.cpp:5107-5160, from the arc agent's footer-parity patch: OrcaSlicer's
/// banned keys (the compatibility lists and the print host credentials; the
/// PrusaSlicer list this used to carry dropped `printer_model`, which is what
/// kept the footer from telling the G-code processor it read a Bambu Lab file),
/// options whose every value is nil skipped, `extruder_colour` written with the
/// `filament_colour` value, and `wipe_tower_x` / `wipe_tower_y` written twice:
/// first the current plate's value with three decimals, then the whole vector.
pub fn append_full_config(print: &Print, out: &mut String) {
    // "Sorted list of config keys, which shall not be stored into the G-code."
    const BANNED_KEYS: [&str; 9] = [
        "compatible_printers",
        "compatible_prints",
        "print_host",
        "print_host_webui",
        "printhost_apikey",
        "printhost_cafile",
        "printhost_user",
        "printhost_password",
        "printhost_port",
    ];
    let mut cfg = print.full_print_config().clone();
    // "correct the flush_volumes_matrix with flush_multiplier values"
    // (GCode.cpp:5110-5131): the file carries the matrix the tower actually
    // purged, each nozzle's block times its multiplier. Not ported: the
    // "Flush volumes matrix do not match to the correct size!" error upstream
    // throws for a matrix of the wrong size on a multi-filament print; this
    // function cannot fail, and leaves such a matrix as it is.
    {
        let multipliers = match cfg.option("flush_multiplier") {
            Some(ConfigOption::Floats { values, .. }) => values.clone(),
            _ => Vec::new(),
        };
        let filament_count = match cfg.option("filament_colour") {
            Some(ConfigOption::Strings(v)) => v.len(),
            _ => 0,
        };
        if let Some(ConfigOption::Floats { values: matrix, .. }) =
            cfg.option_mut("flush_volumes_matrix", false)
        {
            let heads = multipliers.len();
            if heads > 0 && filament_count * filament_count * heads == matrix.len() {
                let per_head = matrix.len() / heads;
                for (idx, &m) in multipliers.iter().enumerate() {
                    for v in &mut matrix[idx * per_head..(idx + 1) * per_head] {
                        *v *= m;
                    }
                }
            }
        }
    }
    let plate_index = print.get_plate_index();
    let mut keys = cfg.keys();
    keys.sort();
    for key in keys {
        if BANNED_KEYS.contains(&key.as_str()) {
            continue;
        }
        let Some(opt) = cfg.option(&key) else { continue };
        // `!cfg.option(key)->is_nil()`: only a nullable option can be nil upstream.
        if opt.nullable() && opt.is_nil() {
            continue;
        }
        if key == "wipe_tower_x" || key == "wipe_tower_y" {
            if let ConfigOption::Floats { values, .. } = opt {
                // `std::fixed << std::setprecision(3) << get_at(plate_index)`
                if let Some(v) = values.get(plate_index).or(values.first()) {
                    let _ = writeln!(out, "; {key} = {v:.3}");
                }
            }
        }
        let value = if key == "extruder_colour" {
            cfg.opt_serialize("filament_colour")
        } else {
            cfg.opt_serialize(&key)
        };
        if let Ok(v) = value {
            let _ = writeln!(out, "; {key} = {v}");
        }
    }
}

/// `custom_gcode_sets_temperature(gcode, mcode_set_temp_dont_wait,
/// mcode_set_temp_and_wait, include_g10, temp_out)` (GCode.cpp:515-575).
///
/// Walks a custom G-code template line by line looking for an M-code that
/// controls a temperature, and returns `(found, temperature)` -- the `temp_out`
/// out-parameter, `-1` when no `S` word was parsed. Used to decide whether the
/// exporter has to write the first layer's bed (`140`/`190`) or nozzle
/// (`104`/`109`) temperature itself, and whether the chamber block
/// (`141`/`191`) is needed.
///
/// **Preserved quirk.** Upstream's guard is
/// `endptr != nullptr && endptr != ptr && is_gcode ? mgcode == 10 : (mgcode ==
/// dont_wait || mgcode == and_wait)`, and `&&` binds tighter than `?:`, so the
/// two `endptr` checks apply to the `G10` arm *only*: an `M` line is matched on
/// its parsed code alone. That is reproduced here. It is benign -- a bare `M`
/// with no digits parses as 0, which matches no M-code of interest -- but it is
/// not what the code reads like.
///
/// `include_g10` is the RepRapFirmware dialect, where `G10 S<temp>` sets a tool
/// temperature. A `G10` only counts once an `S` value has actually been parsed
/// ("Only do this after successfully parsing temperature since G10 can be used
/// for other reasons"), where an `M` counts as soon as its code matches.
fn custom_gcode_sets_temperature(
    gcode: &str,
    mcode_set_temp_dont_wait: i32,
    mcode_set_temp_and_wait: i32,
    include_g10: bool,
) -> (bool, i32) {
    let mut temp_out = -1i32;
    if gcode.is_empty() {
        return (false, temp_out);
    }

    let b = gcode.as_bytes();
    let mut p = 0usize;
    let mut temp_set_by_gcode = false;
    let at = |i: usize| -> u8 {
        if i < b.len() {
            b[i]
        } else {
            0
        }
    };
    // `strtol(ptr, &endptr, 10)`: an optional sign and then decimal digits,
    // with `endptr == ptr` when nothing was consumed.
    let strtol = |mut i: usize| -> (i64, usize) {
        let start = i;
        while at(i) == b' ' || at(i) == b'\t' {
            i += 1;
        }
        let neg = match at(i) {
            b'-' => {
                i += 1;
                true
            }
            b'+' => {
                i += 1;
                false
            }
            _ => false,
        };
        let digits = i;
        let mut v: i64 = 0;
        while at(i).is_ascii_digit() {
            v = v.saturating_mul(10).saturating_add(i64::from(at(i) - b'0'));
            i += 1;
        }
        if i == digits {
            return (0, start);
        }
        (if neg { -v } else { v }, i)
    };

    while at(p) != 0 {
        // "Skip whitespaces."
        while at(p) == b' ' || at(p) == b'\t' {
            p += 1;
        }
        if at(p) == b'M' || (at(p) == b'G' && include_g10) {
            let is_gcode = at(p) == b'G';
            p += 1;
            let (mgcode, endptr) = strtol(p);
            let matched = if endptr != p && is_gcode {
                mgcode == 10
            } else {
                mgcode as i32 == mcode_set_temp_dont_wait || mgcode as i32 == mcode_set_temp_and_wait
            };
            if matched {
                p = endptr;
                if !is_gcode {
                    // "Let the caller know that the custom M-code sets the
                    // temperature."
                    temp_set_by_gcode = true;
                }
                // "While not at the end of the line:"
                while !matches!(at(p), b';' | b'\r' | b'\n' | 0) {
                    while at(p) == b' ' || at(p) == b'\t' {
                        p += 1;
                    }
                    if at(p) == b'S' {
                        p += 1;
                        while at(p) == b' ' || at(p) == b'\t' {
                            p += 1;
                        }
                        let (parsed, endptr) = strtol(p);
                        if endptr > p {
                            p = endptr;
                            temp_out = parsed as i32;
                            temp_set_by_gcode = true;
                        }
                    } else {
                        // "Skip this word."
                        while !matches!(at(p), b' ' | b'\t' | b';' | b'\r' | b'\n' | 0) {
                            p += 1;
                        }
                    }
                }
            }
        }
        // "Skip the rest of the line." then "Skip the end of line indicators."
        while at(p) != 0 && at(p) != b'\r' && at(p) != b'\n' {
            p += 1;
        }
        while at(p) == b'\r' || at(p) == b'\n' {
            p += 1;
        }
    }
    (temp_set_by_gcode, temp_out)
}

/// `ExtrusionPaths` clipping used by `extrude_loop`: shorten the tail of the
/// path list by `distance` scaled units, dropping paths that vanish.
fn clip_end(paths: &mut Vec<ExtrusionPath>, distance: i64) {
    let mut remaining = distance as f64;
    while let Some(last) = paths.last_mut() {
        let len = last.polyline.length();
        if len <= remaining {
            remaining -= len;
            paths.pop();
            if remaining <= 0. {
                break;
            }
        } else {
            last.polyline.clip_end(remaining);
            break;
        }
    }
    paths.retain(|p| p.polyline.points.len() >= 2);
}

/// `ConfigOptionStrings::get_at(i)`.
/// The per-layer state of `process_layer`'s timelapse stop.
struct TimelapseStop {
    /// `printer_structure == psI3`.
    is_i3_printer: bool,
    /// `need_insert_timelapse_gcode_for_traditional`.
    need_insert_for_traditional: bool,
    /// `has_insert_timelapse_gcode`.
    has_inserted: bool,
    /// `auto_lift_type`: `SpiralLift` for the auto, spiral and slope z-hop
    /// types, `NormalLift` otherwise.
    auto_lift_type: LiftType,
    /// `has_insert_wrapping_detection_gcode`.
    has_inserted_wrapping_detection: bool,
    /// The layer's `print_z`, which the wrapping detection template reads.
    print_z: f64,
}

/// `Skirt::find_start_point(loop, start_angle)` (GCode.cpp:3925-3949): the point
/// on the circle around the loop's bounding box, through its corners, at
/// `start_angle` degrees.
///
/// Upstream quirks kept: the bounding box is scanned with `else if`, so a point
/// that sets the minimum x is never tested against the maximum, which only
/// matters for the first point; the angle arrives as a `float`; the centre
/// and the result go through `Point(double, double)`, which rounds.
fn skirt_find_start_point(skirt_loop: &ExtrusionLoop, start_angle: f32) -> Point {
    let mut min_x = CoordT::MAX;
    let mut max_x = CoordT::MIN;
    let mut min_y = min_x;
    let mut max_y = max_x;

    let mut pts = Vec::new();
    skirt_loop.collect_points(&mut pts);
    for pt in pts {
        if pt.x < min_x {
            min_x = pt.x;
        } else if pt.x > max_x {
            max_x = pt.x;
        }
        if pt.y < min_y {
            min_y = pt.y;
        } else if pt.y > max_y {
            max_y = pt.y;
        }
    }

    // `Point center((min_x + max_x)/2., (min_y + max_y)/2.)`
    let center = Point::new(
        ((min_x + max_x) as f64 / 2.).round() as CoordT,
        ((min_y + max_y) as f64 / 2.).round() as CoordT,
    );
    let r = center.distance_to(Point::new(min_x, min_y));
    let deg = f64::from(start_angle) * std::f64::consts::PI / 180.;
    let shift_x = r * deg.cos();
    let shift_y = r * deg.sin();
    Point::new(
        (center.x as f64 + shift_x).round() as CoordT,
        (center.y as f64 + shift_y).round() as CoordT,
    )
}

fn get_at_str(values: &[String], i: usize) -> String {
    if values.is_empty() {
        String::new()
    } else {
        values[i.min(values.len() - 1)].clone()
    }
}

/// `GCode::calc_max_volumetric_speed(layer_height, line_width, co_str)`
/// (GCode.cpp:5810-5833): the quadratic surface
/// `c0*h^2 + c1*w^2 + c2*h*w + c3*h + c4*w + c5` that
/// `volumetric_speed_coefficients` describes, evaluated at one path.
///
/// The string is split on single spaces and every token goes through
/// `std::stod`; a token that does not convert is reported and dropped, so
/// `"1  2"` has two coefficients, not three. Anything but exactly six, or six
/// zeros -- the shipped default is `""` -- means "no fitted limit",
/// `DBL_MAX`.
fn calc_max_volumetric_speed(layer_height: f64, line_width: f64, co_str: &str) -> f64 {
    use crate::gcode::small_area_infill_flow_compensator::stod;
    // `std::getline(ss, token, ' ')` and `split` differ only in the empty
    // tokens they produce, and `stod` drops every empty token anyway.
    let cs: Vec<f64> = co_str.split(' ').filter_map(stod).collect();
    if cs.len() != 6 || cs.iter().all(|&v| v == 0.) {
        return f64::MAX;
    }
    let x = layer_height;
    let y = line_width;
    cs[0] * x * x + cs[1] * y * y + cs[2] * x * y + cs[3] * x + cs[4] * y + cs[5]
}

/// `get_outer_wall_volumetric_speed(config, print, filament_id, extruder_id)`,
/// the anonymous-namespace helper in `GCode.cpp`. Single-extruder here, so the
/// filament and extruder ids coincide.
fn outer_wall_volumetric_speed(cfg: &FullPrintConfig, print: &Print, filament_id: usize) -> f64 {
    let filament_max_volumetric_speed = get_at_f64(cfg.filament_max_volumetric_speed(), filament_id);
    let filament_diameter = get_at_f64(cfg.filament_diameter(), filament_id);
    let mut outer_wall_line_width = print
        .default_region_config()
        .get_abs_value_over("outer_wall_line_width", filament_diameter)
        .unwrap_or(0.);
    if outer_wall_line_width == 0.0 {
        let default_line_width = print
            .default_object_config()
            .get_abs_value_over("line_width", filament_diameter)
            .unwrap_or(0.);
        outer_wall_line_width = if default_line_width == 0.0 {
            filament_diameter
        } else {
            default_line_width
        };
    }
    let nozzle_diameter = get_at_f64(cfg.nozzle_diameter(), filament_id);
    let Ok(flow) = crate::flow::Flow::new(
        outer_wall_line_width as f32,
        cfg.layer_height() as f32,
        nozzle_diameter as f32,
    ) else {
        return 0.;
    };
    let Ok(mm3_per_mm) = flow.mm3_per_mm() else {
        return 0.;
    };
    let outer_wall_speed = print.default_region_config().outer_wall_speed();
    let v = outer_wall_speed * mm3_per_mm;
    if v > filament_max_volumetric_speed {
        filament_max_volumetric_speed
    } else {
        v
    }
}

/// A `ConfigOptionInts` read by a key that is only known at run time (the bed
/// temperature keys, which depend on `curr_bed_type`).
fn opt_ints(cfg: &FullPrintConfig, key: &str) -> Vec<i32> {
    match cfg.option(key) {
        Some(ConfigOption::Ints { values, .. }) => values.clone(),
        Some(ConfigOption::Int(v)) => vec![*v],
        _ => Vec::new(),
    }
}

/// `OverhangFanThreshold` (PrintConfig.hpp): the enum `overhang_fan_threshold`
/// stores. The labels the UI shows -- "0%", "10%", "25%", "50%", "75%", "95%"
/// -- are *overhang* percentages and are not the overlap cut-offs the G-code
/// generator compares against; see [`GCodeGenerator::check_overhang_fan`].
const OVERHANG_THRESHOLD_NONE: i32 = 0;
const OVERHANG_THRESHOLD_1_4: i32 = 1;
const OVERHANG_THRESHOLD_2_4: i32 = 2;
const OVERHANG_THRESHOLD_3_4: i32 = 3;
const OVERHANG_THRESHOLD_4_4: i32 = 4;
const OVERHANG_THRESHOLD_BRIDGE: i32 = 5;

/// `ConfigOptionBools::get_at(i)`: clamped indexing.
fn get_at_b(values: &[u8], i: usize) -> bool {
    !values.is_empty() && values[i.min(values.len() - 1)] != 0
}

/// `ConfigOptionInts::get_at(i)` / `ConfigOptionEnumsGeneric::get_at(i)`:
/// clamped indexing.
fn get_at_i32(values: &[i32], i: usize) -> i32 {
    if values.is_empty() {
        0
    } else {
        values[i.min(values.len() - 1)]
    }
}

/// `ConfigOptionFloats::get_at(i)`: clamped indexing.
fn get_at_f64(values: &[f64], i: usize) -> f64 {
    if values.is_empty() {
        0.
    } else {
        values[i.min(values.len() - 1)]
    }
}

/// `GCodeOutputStream::writeln`: add a newline if the string has none.
fn ensure_newline(s: &mut String) {
    if !s.is_empty() && !s.ends_with('\n') {
        s.push('\n');
    }
}

/// A `%g`-formatted double, for the `;HEIGHT:` / `;WIDTH:` tags, which upstream
/// writes with `sprintf("%s%g", tag, value)`.
struct FloatG(f64);

impl std::fmt::Display for FloatG {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&crate::gcode::gcode_writer::ostream_double(self.0))
    }
}

mod wipe_tower_integration;

#[cfg(test)]
mod tests;
