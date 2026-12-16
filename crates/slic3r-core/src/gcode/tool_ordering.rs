//! Port of libslic3r/GCode/ToolOrdering.{hpp,cpp} (OrcaSlicer v2.3.2):
//! which filaments each layer needs, and in what order to visit them.
//!
//! A [`ToolOrdering`] is built from a [`Print`] (all objects printed at once)
//! or a single [`PrintObject`] (sequential printing). It merges every object's
//! and support layer's `print_z` into a single ordered list of [`LayerTools`],
//! records which filaments each of those layers needs, then reorders those
//! filaments to minimise the total purge volume using the solvers in
//! [`super::tool_order_utils`].
//!
//! For a single-filament print all of that collapses: one `LayerTools` per
//! layer, each holding exactly `[0]`, and no tool changes -- pinned by
//! [`tests::a_single_extruder_print_has_the_trivial_ordering`].
//!
//! [`WipingExtrusions`] (same upstream file) decides which infill, perimeter and
//! support extrusions are reassigned to the incoming filament so they absorb
//! part of a tool change's purge (`flush_into_infill` / `flush_into_objects` /
//! `flush_into_support`). `Print::_make_wipe_tower` drives it through
//! [`LayerTools::mark_wiping_extrusions`]; the exporter reads the result back
//! through [`WipingExtrusions::get_extruder_overrides`] keyed by an
//! [`EntityKey`], which replaces upstream's `(const ExtrusionEntity*, const
//! PrintObject*)` pointer pair.
//!
//! # Not ported
//!
//! * `get_recommended_filament_maps` and the dual-nozzle filament *grouping*
//!   (see [`super::tool_order_utils`]'s module doc for why). `filament_maps`
//!   is taken from the config, one based, as upstream does in the
//!   `map_mode >= fmmManual` branch. For a single-nozzle printer the automatic
//!   grouping maps every filament to nozzle 0, which is the same thing.
//! * `check_filament_printable_after_group` (BBL, reached from
//!   `reorder_extruders_for_minimum_flush_volume`): it throws when a grouping
//!   puts a filament on a nozzle its `filament_printable` bitmask forbids,
//!   which the grouping above cannot produce on one nozzle.
//! * `FilamentChangeStats` / `get_filament_change_stats` /
//!   `calc_filament_change_info_by_toolorder` / `cal_most_used_extruder` /
//!   `cal_non_support_filaments` / `has_non_support_filament`: statistics
//!   consumed only by the GUI.
//! * `collect_extruders`' write to `PrintObject::object_first_layer_wall_extruders`
//!   (read by the brim generator): `PrintObject` is not owned by this module;
//!   the value is exposed as [`ToolOrdering::first_layer_wall_extruders`] for
//!   the brim to pick up.
//!
//! # Quirk preserved
//!
//! `LayerTools::operator==` compares `print_z` only, so upstream's
//! `lt == m_layer_tools[0]` test in `handle_dontcare_extruder` is "the first
//! layer"; it is written as an index test here.

use std::collections::{BTreeMap, HashMap};

use crate::clipper_utils::offset_ex;
use crate::extrusion_entity::ExtrusionEntity;
use crate::extrusion_role::{is_solid_infill, ExtrusionRole};
use crate::gcode::custom_gcode;
use crate::gcode::tool_order_utils::{reorder_filaments_for_minimum_flush_volume, FlushMatrix};
use crate::libslic3r::{scale_, EPSILON};
use crate::print::Print;
use crate::print_config::{PrintConfig, PrintSequence, TimelapseType};
use crate::print_object::PrintObject;
use crate::print_region::PrintRegion;

/// `LayerTools`: everything the G-code generator needs to know about one
/// `print_z` across all objects.
#[derive(Debug, Clone, Default)]
pub struct LayerTools {
    pub print_z: f64,
    pub has_object: bool,
    pub has_support: bool,
    /// Zero based filament IDs, ordered to minimise tool switches.
    pub extruders: Vec<u32>,
    /// If per-layer extruder switches are inserted by the G-code preview
    /// slider, the new (1 based) extruder the whole object layer prints with.
    /// Zero when not overridden.
    pub extruder_override: u32,
    /// Should a skirt be printed at this layer?
    pub has_skirt: bool,
    /// Will anything be extruded on this layer for the wipe tower?
    pub has_wipe_tower: bool,
    /// Number of wipe tower partitions needed to support the required tool
    /// switches and the partitions above this one.
    pub wipe_tower_partitions: usize,
    pub wipe_tower_layer_height: f64,
    /// Index into the print's custom G-code list, for the custom G-code (colour
    /// change, extruder switch, pause) to run before this layer starts.
    /// Upstream stores a `const CustomGCode::Item *`.
    pub custom_gcode: Option<usize>,
    /// `LayerTools::m_wiping_extrusions`: which extrusions of this layer absorb
    /// purge. Upstream links it back to its `LayerTools` with a pointer; here
    /// the owning `LayerTools` is passed into every call that needs it.
    pub wiping_extrusions: WipingExtrusions,
}

impl LayerTools {
    /// `LayerTools::LayerTools(z)`.
    pub fn new(print_z: f64) -> Self {
        Self {
            print_z,
            ..Default::default()
        }
    }

    /// `LayerTools::wiping_extrusions()` (const).
    pub fn wiping_extrusions(&self) -> &WipingExtrusions {
        &self.wiping_extrusions
    }

    /// `wiping_extrusions().mark_wiping_extrusions(print, old, new, volume)`.
    pub fn mark_wiping_extrusions(
        &mut self,
        print: &Print,
        old_extruder: u32,
        new_extruder: u32,
        volume_to_wipe: f32,
    ) -> f32 {
        let mut we = std::mem::take(&mut self.wiping_extrusions);
        let out = we.mark_wiping_extrusions(print, self, old_extruder, new_extruder, volume_to_wipe);
        self.wiping_extrusions = we;
        out
    }

    /// `wiping_extrusions().ensure_perimeters_infills_order(print)`.
    pub fn ensure_perimeters_infills_order(&mut self, print: &Print) {
        let mut we = std::mem::take(&mut self.wiping_extrusions);
        we.ensure_perimeters_infills_order(print, self);
        self.wiping_extrusions = we;
    }

    /// `wiping_extrusions().is_overriddable_and_mark(eec, print_config, object, region)`.
    fn is_overriddable_and_mark(
        &mut self,
        eec: &ExtrusionEntity,
        print_config: &PrintConfig,
        object: &PrintObject,
        region: &PrintRegion,
    ) -> bool {
        let out = self
            .wiping_extrusions
            .is_overriddable(self, eec, print_config, object, region);
        self.wiping_extrusions.something_overridable |= out;
        out
    }

    /// `LayerTools::is_extruder_order(a, b)`: does `a` come before `b`?
    /// (`b` does not have to be present.)
    pub fn is_extruder_order(&self, a: u32, b: u32) -> bool {
        if a == b {
            return false;
        }
        for &extruder in &self.extruders {
            if extruder == a {
                return true;
            }
            if extruder == b {
                return false;
            }
        }
        false
    }

    /// `LayerTools::has_extruder(extruder)`.
    pub fn has_extruder(&self, extruder: u32) -> bool {
        self.extruders.contains(&extruder)
    }

    /// `LayerTools::wall_filament(region)`: zero based, or the override.
    pub fn wall_filament(&self, region: &crate::print_region::PrintRegion) -> u32 {
        debug_assert!(region.config().wall_filament() > 0);
        let v = if self.extruder_override == 0 {
            region.config().wall_filament() as u32
        } else {
            self.extruder_override
        };
        v - 1
    }

    /// `LayerTools::sparse_infill_filament(region)`.
    pub fn sparse_infill_filament(&self, region: &crate::print_region::PrintRegion) -> u32 {
        debug_assert!(region.config().sparse_infill_filament() > 0);
        let v = if self.extruder_override == 0 {
            region.config().sparse_infill_filament() as u32
        } else {
            self.extruder_override
        };
        v - 1
    }

    /// `LayerTools::solid_infill_filament(region)`.
    pub fn solid_infill_filament(&self, region: &crate::print_region::PrintRegion) -> u32 {
        debug_assert!(region.config().solid_infill_filament() > 0);
        let v = if self.extruder_override == 0 {
            region.config().solid_infill_filament() as u32
        } else {
            self.extruder_override
        };
        v - 1
    }

    /// `LayerTools::extruder(extrusions, region)`: the zero based filament this
    /// extrusion collection should be printed with.
    ///
    /// Quirk preserved: the local starts at the 1-based value `1`, and the
    /// return guards against a zero (`(extruder == 0) ? 0 : extruder - 1`), so
    /// an `extruder_override` of 0 that slipped past the branch above would
    /// return 0 rather than underflowing.
    pub fn extruder(
        &self,
        extrusions: &crate::extrusion_entity_collection::ExtrusionEntityCollection,
        region: &crate::print_region::PrintRegion,
    ) -> u32 {
        // Upstream initialises to the 1-based value 1; every branch below
        // overwrites it, so the initialiser is only documentation.
        let extruder: i32;
        if self.extruder_override == 0 {
            if extrusions.has_infill() {
                extruder = if extrusions.has_solid_infill() {
                    region.config().solid_infill_filament()
                } else {
                    region.config().sparse_infill_filament()
                };
            } else {
                extruder = region.config().wall_filament();
            }
        } else {
            extruder = self.extruder_override as i32;
        }
        if extruder == 0 {
            0
        } else {
            (extruder - 1) as u32
        }
    }
}

/// `calc_max_layer_height(config, max_object_layer_height)`.
fn calc_max_layer_height(config: &PrintConfig, max_object_layer_height: f64) -> f64 {
    let mut max_layer_height = f64::MAX;
    let nozzle = config.nozzle_diameter();
    let mlh_opt = config.max_layer_height();
    for (i, &nozzle_diameter) in nozzle.iter().enumerate() {
        let mut mlh = mlh_opt.get(i).copied().unwrap_or(0.);
        if mlh == 0. {
            mlh = 0.75 * nozzle_diameter;
        }
        max_layer_height = max_layer_height.min(mlh);
    }
    // The Prusa3D Fast (0.35 mm layer height) print profile sets a higher layer
    // height than the nozzle normally allows. It works by increasing extrusion
    // width; see GH #3919.
    max_layer_height.max(max_object_layer_height)
}

/// `get_flush_volumes_matrix(fv_matrix, extruder_id, nozzle_nums)`: the slice
/// of the flattened matrix belonging to one nozzle.
///
/// Quirk preserved: upstream's guard is `extruder_id != -1 && nozzle_nums != 1`
/// on `size_t`s, and the slice bounds add `EPSILON` before truncating to
/// `size_t` -- a no-op for the exact integer division but transcribed anyway.
pub fn get_flush_volumes_matrix(fv_matrix: &[f64], extruder_id: usize, nozzle_nums: usize) -> Vec<f64> {
    if nozzle_nums != 1 && nozzle_nums != 0 {
        let per = fv_matrix.len() / nozzle_nums;
        let from = ((per * extruder_id) as f64 + EPSILON) as usize;
        let to = ((per * (extruder_id + 1)) as f64 + EPSILON) as usize;
        if from <= to && to <= fv_matrix.len() {
            return fv_matrix[from..to].to_vec();
        }
    }
    fv_matrix.to_vec()
}

/// `LayerPrintSequence`: `((first_layer, last_layer), filament_sequence)`,
/// all 1 based.
pub type LayerPrintSequence = ((i32, i32), Vec<i32>);

/// `get_other_layers_print_sequence(sequence_nums, sequence)`
/// (libslic3r/ParameterUtils.cpp).
pub fn get_other_layers_print_sequence(sequence_nums: i32, sequence: &[i32]) -> Vec<LayerPrintSequence> {
    let mut res = Vec::new();
    if sequence_nums == 0 || sequence.is_empty() {
        return res;
    }
    debug_assert_eq!(sequence.len() % sequence_nums as usize, 0);
    let item_nums = sequence.len() / sequence_nums as usize;
    if item_nums <= 2 {
        return res;
    }
    for i in 0..sequence_nums as usize {
        let item = &sequence[i * item_nums..(i + 1) * item_nums];
        res.push(((item[0], item[1]), item[2..].to_vec()));
    }
    res
}

/// `apply_first_layer_order(config, tool_order)`: stable-sort the first layer's
/// filaments into the user's `first_layer_print_sequence`, when one is set and
/// is at least as long as the tool order.
///
/// Quirk preserved: the comparator returns `false` whenever *either* value is
/// missing from the sequence, which is not a strict weak ordering. `std::sort`
/// on such a comparator is UB in C++; `sort_by` here would panic on an
/// inconsistent comparator, so the ordering is expressed as a stable sort by
/// "position in the sequence, or `usize::MAX` when absent" -- which agrees with
/// the comparator wherever the comparator is well defined, and is deterministic
/// where it is not.
pub fn apply_first_layer_order(first_layer_print_sequence: &[i32], tool_order: &mut [u32]) {
    if first_layer_print_sequence.is_empty() || first_layer_print_sequence.len() < tool_order.len() {
        return;
    }
    let rank = |v: u32| -> usize {
        first_layer_print_sequence
            .iter()
            .position(|&s| s == v as i32)
            .unwrap_or(usize::MAX)
    };
    tool_order.sort_by_key(|&v| rank(v));
}

/// `class ToolOrdering`.
#[derive(Debug, Clone, Default)]
pub struct ToolOrdering {
    layer_tools: Vec<LayerTools>,
    /// First printing extruder, including the multi-material priming sequence.
    /// `None` is upstream's `(unsigned int)-1`.
    first_printing_extruder: Option<u32>,
    last_printing_extruder: Option<u32>,
    /// All extruders that extrude some material over `layer_tools`.
    all_printing_extruders: Vec<u32>,
    /// `ToolOrdering::most_used_extruder`, set by [`Self::cal_most_used_extruder`].
    most_used_extruder: usize,
    sorted: bool,
    /// `m_is_BBL_printer`. Two of its three upstream uses are still the vendor
    /// question; the third became [`Self::wipe_tower_type`] in `d58d9be07`.
    is_bbl_printer: bool,
    /// `m_print->wipe_tower_type()`, read once per `ToolOrdering` because
    /// `reorder_extruders_for_minimum_flush_volume` holds no print pointer at the
    /// point it needs it.
    ///
    /// `None` stands for upstream's member initialiser, `Type1`: a `ToolOrdering`
    /// that was never given a print. (`WipeTowerType` has no `Default` and lives
    /// in `print_config`, which this module does not own.)
    wipe_tower_type: Option<crate::print_config::WipeTowerType>,
    /// `m_print_config_ptr != nullptr`: set by the all-objects constructor only,
    /// and what makes extrusions overridable for wiping.
    has_print_config: bool,
    /// `PrintObject::object_first_layer_wall_extruders` per object index, as
    /// `collect_extruders` records them (1 based, sorted, unique).
    first_layer_wall_extruders: Vec<Vec<i32>>,
}

impl ToolOrdering {
    /// `ToolOrdering::ToolOrdering(print, first_extruder, prime_multi_material)`:
    /// the "all objects printed at once" case.
    ///
    /// `custom_gcodes` is upstream's `print.model().get_curr_plate_custom_gcodes()`,
    /// which [`crate::model::Model`] now carries. It is still a parameter rather
    /// than a read off `print` because `Print::_make_wipe_tower` builds its own
    /// `ToolOrdering` without one (upstream passes no custom G-code there
    /// either); `None` is an empty list.
    pub fn from_print(
        print: &Print,
        first_extruder: Option<u32>,
        prime_multi_material: bool,
        custom_gcodes: Option<&custom_gcode::Info>,
    ) -> Self {
        let mut out = Self {
            is_bbl_printer: print.is_bbl_printer(),
            wipe_tower_type: Some(print.wipe_tower_type()),
            has_print_config: true,
            ..Self::default()
        };

        // Initialize the print layers for all objects and all layers.
        let mut max_layer_height = 0.0f64;
        {
            let mut zs: Vec<f64> = Vec::new();
            for object in print.objects() {
                zs.reserve(object.layers().len() + object.support_layers().len());
                for layer in object.layers() {
                    zs.push(layer.print_z);
                }
                for layer in object.support_layers() {
                    zs.push(layer.layer.print_z);
                }
                max_layer_height = max_layer_height.max(object.config().layer_height());
            }
            out.initialize_layers(&mut zs);
        }
        max_layer_height = calc_max_layer_height(print.config(), max_layer_height);

        // Use the extruder switches from the model's custom G-code to override
        // the extruder printing the object -- but only when every object is
        // configured to print with a single extruder.
        let mut per_layer_extruder_switches: Vec<(f64, u32)> = Vec::new();
        let num_filaments = print.config().filament_diameter().len();
        if let Some(info) = custom_gcodes {
            if num_filaments > 1
                && print.object_extruders().len() == 1
                && info.mode == custom_gcode::Mode::MultiAsSingle
            {
                per_layer_extruder_switches = custom_gcode::custom_tool_changes(info, num_filaments);
            }
        }

        // Collect the extruders required to print the layers.
        for (object_idx, _) in print.objects().iter().enumerate() {
            out.collect_extruders(print, object_idx, &per_layer_extruder_switches);
        }

        // Reorder the extruders to minimise tool switches.
        let first_layer_tool_order = if first_extruder.is_none() {
            generate_first_layer_tool_order(print)
        } else {
            Vec::new()
        };

        if !first_layer_tool_order.is_empty() {
            out.handle_dontcare_extruder_with_first_layer_order(&first_layer_tool_order);
        } else {
            out.handle_dontcare_extruder(
                first_extruder,
                Some(print.config()),
                print.config().first_layer_print_sequence(),
            );
        }

        out.collect_extruder_statistics(prime_multi_material);
        out.mark_skirt_layers(max_layer_height);
        out
    }

    /// `PrintObject::object_first_layer_wall_extruders` for `object_idx`, as
    /// `collect_extruders` computed it (1 based).
    pub fn first_layer_wall_extruders(&self, object_idx: usize) -> &[i32] {
        self.first_layer_wall_extruders
            .get(object_idx)
            .map(|v| v.as_slice())
            .unwrap_or(&[])
    }

    /// `ToolOrdering::ToolOrdering(object, first_extruder, prime_multi_material)`:
    /// the sequential ("by object") case.
    pub fn from_object(
        print: &Print,
        object_idx: usize,
        first_extruder: Option<u32>,
        prime_multi_material: bool,
    ) -> Self {
        let mut out = Self {
            is_bbl_printer: print.is_bbl_printer(),
            wipe_tower_type: Some(print.wipe_tower_type()),
            ..Self::default()
        };
        let object = &print.objects()[object_idx];
        if object.layers().is_empty() {
            return out;
        }

        {
            let mut zs: Vec<f64> = Vec::with_capacity(object.layers().len() + object.support_layers().len());
            for layer in object.layers() {
                zs.push(layer.print_z);
            }
            for layer in object.support_layers() {
                zs.push(layer.layer.print_z);
            }
            out.initialize_layers(&mut zs);
        }

        // `m_print_config_ptr` is null in this constructor, so nothing is
        // overridable.
        out.collect_extruders(print, object_idx, &[]);

        let first_layer_tool_order = if first_extruder.is_none() {
            generate_first_layer_tool_order_for_object(print, object_idx)
        } else {
            Vec::new()
        };
        if !first_layer_tool_order.is_empty() {
            out.handle_dontcare_extruder_with_first_layer_order(&first_layer_tool_order);
        } else {
            out.handle_dontcare_extruder(first_extruder, None, print.config().first_layer_print_sequence());
        }
        out.collect_extruder_statistics(prime_multi_material);

        let max_layer_height = calc_max_layer_height(print.config(), object.config().layer_height());
        out.mark_skirt_layers(max_layer_height);
        out
    }

    /// `ToolOrdering::sort_and_build_data(print, first_extruder, prime_multi_material)`.
    pub fn sort_and_build_data(
        &mut self,
        print: &Print,
        first_extruder: Option<u32>,
        prime_multi_material: bool,
    ) {
        // If the first extruder is -1 the first layer's tool order was already
        // decided, so it must not be reordered again.
        let reorder_first_layer = first_extruder.is_some();
        self.reorder_extruders_for_minimum_flush_volume(print.config(), reorder_first_layer);
        self.sorted = true;

        let mut max_layer_height = 0.0f64;
        let mut object_bottom_z = 0.0f64;
        for object in print.objects() {
            for layer in object.layers() {
                if layer.has_extrusions() {
                    object_bottom_z = layer.print_z - layer.height;
                    break;
                }
            }
            max_layer_height = max_layer_height.max(object.config().layer_height());
        }
        let max_layer_height = calc_max_layer_height(print.config(), max_layer_height);

        self.collect_extruder_statistics(prime_multi_material);
        self.fill_wipe_tower_partitions(print.config(), object_bottom_z, max_layer_height);
    }

    /// `ToolOrdering::initialize_layers(zs)`: sort, deduplicate and merge
    /// numerically very close Z values into one `LayerTools` each, at the
    /// average of the merged group.
    fn initialize_layers(&mut self, zs: &mut Vec<f64>) {
        zs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        zs.dedup();
        let mut i = 0usize;
        while i < zs.len() {
            let mut j = i + 1;
            let zmax = zs[i] + EPSILON;
            while j < zs.len() && zs[j] <= zmax {
                j += 1;
            }
            self.layer_tools.push(LayerTools::new(0.5 * (zs[i] + zs[j - 1])));
            i = j;
        }
    }

    /// `ToolOrdering::collect_extruders(object, per_layer_extruder_switches)`.
    ///
    /// On the all-objects path (`m_print_config_ptr` set) every perimeter and
    /// fill collection is offered to [`WipingExtrusions::is_overriddable`]; a
    /// region whose extrusions are all overridable adds no extruder of its own,
    /// because the wipe tower will reassign them.
    fn collect_extruders(
        &mut self,
        print: &Print,
        object_idx: usize,
        per_layer_extruder_switches: &[(f64, u32)],
    ) {
        let object = &print.objects()[object_idx];
        // Extruder overrides are ordered by print_z.
        let mut it_override = 0usize;
        let mut extruder_override: u32 = 0;

        // BBS: the first layer's wall extruders of the object, for the brim.
        let mut first_layer_extruders: Vec<i32> = Vec::new();

        for (layer_count, layer) in object.layers().iter().enumerate() {
            let lt_idx = self.tools_for_layer_idx(layer.print_z);
            // Override the extruder with the next one.
            while it_override < per_layer_extruder_switches.len()
                && per_layer_extruder_switches[it_override].0 < layer.print_z + EPSILON
            {
                extruder_override = per_layer_extruder_switches[it_override].1;
                it_override += 1;
            }
            // Stored so `is_overriddable_and_mark` uses it.
            self.layer_tools[lt_idx].extruder_override = extruder_override;

            for layerm in layer.regions() {
                let region = &print.print_regions()[layerm.region_id()];

                if !layerm.perimeters.entities.is_empty() {
                    let mut something_nonoverriddable = true;

                    if self.has_print_config {
                        something_nonoverriddable = false;
                        for eec in &layerm.perimeters.entities {
                            if !self.layer_tools[lt_idx].is_overriddable_and_mark(
                                eec,
                                print.config(),
                                object,
                                region,
                            ) {
                                something_nonoverriddable = true;
                            }
                        }
                    }

                    if something_nonoverriddable {
                        let v = if extruder_override == 0 {
                            region.config().wall_filament() as u32
                        } else {
                            extruder_override
                        };
                        self.layer_tools[lt_idx].extruders.push(v);
                        if layer_count == 0 {
                            first_layer_extruders.push(v as i32);
                        }
                    }

                    self.layer_tools[lt_idx].has_object = true;
                }

                let mut has_infill = false;
                let mut has_solid_infill = false;
                let mut something_nonoverriddable = false;
                for ee in &layerm.fills.entities {
                    // Each `fill` represents the infill extrusions of a single
                    // island.
                    let role = fill_first_role(ee);
                    if is_solid_infill(role) {
                        has_solid_infill = true;
                    } else if role != ExtrusionRole::None {
                        has_infill = true;
                    }

                    if self.has_print_config
                        && !self.layer_tools[lt_idx].is_overriddable_and_mark(
                            ee,
                            print.config(),
                            object,
                            region,
                        )
                    {
                        something_nonoverriddable = true;
                    }
                }

                if something_nonoverriddable || !self.has_print_config {
                    if extruder_override == 0 {
                        if has_solid_infill {
                            self.layer_tools[lt_idx]
                                .extruders
                                .push(region.config().solid_infill_filament() as u32);
                        }
                        if has_infill {
                            self.layer_tools[lt_idx]
                                .extruders
                                .push(region.config().sparse_infill_filament() as u32);
                        }
                    } else if has_solid_infill || has_infill {
                        self.layer_tools[lt_idx].extruders.push(extruder_override);
                    }
                }
                if has_solid_infill || has_infill {
                    self.layer_tools[lt_idx].has_object = true;
                }
            }
        }

        first_layer_extruders.sort_unstable();
        first_layer_extruders.dedup();
        if self.first_layer_wall_extruders.len() <= object_idx {
            self.first_layer_wall_extruders.resize(object_idx + 1, Vec::new());
        }
        self.first_layer_wall_extruders[object_idx] = first_layer_extruders;

        // Collect the support extruders.
        for support_layer in object.support_layers() {
            let lt_idx = self.tools_for_layer_idx(support_layer.layer.print_z);
            let role = support_layer.support_fills.role();
            let mut has_support = false;
            let mut has_interface = false;
            for ee in &support_layer.support_fills.entities {
                let er = ee.role();
                if er == ExtrusionRole::SupportMaterial || er == ExtrusionRole::SupportTransition {
                    has_support = true;
                }
                if er == ExtrusionRole::SupportMaterialInterface {
                    has_interface = true;
                }
                if has_support && has_interface {
                    break;
                }
            }
            let extruder_support = object.config().support_filament() as u32;
            let extruder_interface = object.config().support_interface_filament() as u32;
            if has_support {
                if extruder_support > 0
                    || !has_interface
                    || extruder_interface == 0
                    || self.layer_tools[lt_idx].has_object
                {
                    self.layer_tools[lt_idx].extruders.push(extruder_support);
                } else {
                    // A soluble interface under a "don't care" body: pick the
                    // cheapest non-soluble filament to flush into from the
                    // interface filament.
                    let all_extruders = print.extruders(false);
                    let config = print.config();
                    let get_next_extruder = |current_extruder: i64, extruders: &[u32]| -> i64 {
                        let flush_matrix: Vec<f32> = get_flush_volumes_matrix(
                            config.flush_volumes_matrix(),
                            0,
                            config.nozzle_diameter().len(),
                        )
                        .iter()
                        .map(|&v| v as f32)
                        .collect();
                        let number_of_extruders = ((flush_matrix.len() as f64).sqrt() + EPSILON) as usize;
                        // Extract the purging volumes for each extruder pair.
                        let mut wipe_volumes: Vec<Vec<f32>> = Vec::new();
                        for i in 0..number_of_extruders {
                            wipe_volumes.push(
                                flush_matrix[i * number_of_extruders..(i + 1) * number_of_extruders].to_vec(),
                            );
                        }
                        let mut next_extruder = current_extruder;
                        let mut min_flush = f32::MAX;
                        for &extruder_id in extruders {
                            if get_at_u8(config.filament_soluble(), extruder_id as usize) != 0
                                || extruder_id as i64 == current_extruder
                            {
                                continue;
                            }
                            let v = wipe_volumes[extruder_interface as usize - 1][extruder_id as usize];
                            if v < min_flush {
                                next_extruder = extruder_id as i64;
                                min_flush = v;
                            }
                        }
                        next_extruder
                    };
                    let interface_not_for_body = object.config().support_interface_not_for_body();
                    let current = if interface_not_for_body {
                        extruder_interface as i64 - 1
                    } else {
                        -1
                    };
                    let next = get_next_extruder(current, &all_extruders);
                    self.layer_tools[lt_idx].extruders.push((next + 1) as u32);
                }
            }
            if has_interface {
                self.layer_tools[lt_idx].extruders.push(extruder_interface);
            }
            if has_support || has_interface {
                self.layer_tools[lt_idx].has_support = true;
                let marked = WipingExtrusions::is_support_overriddable(role, object);
                self.layer_tools[lt_idx].wiping_extrusions.something_overridable |= marked;
            }
        }

        for layer in &mut self.layer_tools {
            // Sort and remove duplicates.
            layer.extruders.sort_unstable();
            layer.extruders.dedup();
            // Make sure there are some tools for each object layer (a tall
            // wiping object gives an empty extruders vector).
            if layer.extruders.is_empty() && layer.has_object {
                // 0 = "don't care"; `handle_dontcare_extruder` resolves it.
                layer.extruders.push(0);
            }
        }
    }

    /// `ToolOrdering::handle_dontcare_extruder(last_extruder_id)`: resolve the
    /// "don't care" filament 0, order each layer to start with the filament the
    /// previous layer ended on, and reindex to zero based.
    ///
    /// `print_config` is upstream's `m_print_config_ptr` (only the all-objects
    /// constructor sets it; it enables the soluble-first swap), and
    /// `first_layer_print_sequence` is read from `m_print_full_config`, which
    /// both constructors set.
    pub fn handle_dontcare_extruder(
        &mut self,
        first_extruder: Option<u32>,
        print_config: Option<&PrintConfig>,
        first_layer_print_sequence: &[i32],
    ) {
        if self.layer_tools.is_empty() {
            return;
        }
        let mut last_extruder_id: u32 = match first_extruder {
            None => {
                // The initial print extruder has not been decided yet: use the
                // first non-zero extruder used anywhere in the print.
                let mut found = 0u32;
                'outer: for lt in &self.layer_tools {
                    for &extruder_id in &lt.extruders {
                        if extruder_id > 0 {
                            found = extruder_id;
                            break 'outer;
                        }
                    }
                }
                if found == 0 {
                    // Nothing to extrude.
                    return;
                }
                found
            }
            // 1 based index.
            Some(e) => e + 1,
        };

        let enable_prime_tower = print_config.map(|c| c.enable_prime_tower()).unwrap_or(false);
        let filament_soluble: Vec<u8> = print_config
            .map(|c| c.filament_soluble().to_vec())
            .unwrap_or_default();

        for i in 0..self.layer_tools.len() {
            {
                let lt = &mut self.layer_tools[i];
                if lt.extruders.is_empty() {
                    continue;
                }
                if lt.extruders.len() == 1 && lt.extruders[0] == 0 {
                    lt.extruders[0] = last_extruder_id;
                } else {
                    if lt.extruders[0] == 0 {
                        // Pop the "don't care" extruder; that region merges with
                        // the next one.
                        lt.extruders.remove(0);
                    }
                    // Reorder to start with the last used extruder.
                    for k in 1..lt.extruders.len() {
                        if lt.extruders[k] == last_extruder_id {
                            // Move the last extruder to the front, shifting the
                            // rest up (upstream's `memmove`).
                            let v = lt.extruders.remove(k);
                            lt.extruders.insert(0, v);
                            break;
                        }
                    }

                    if i == 0 {
                        // On the first layer with a wipe tower, prefer a soluble
                        // extruder at the beginning so it is not wiped there.
                        if enable_prime_tower {
                            for k in 0..lt.extruders.len() {
                                let idx = lt.extruders[k] as usize - 1;
                                if filament_soluble.get(idx).copied().unwrap_or(0) != 0 {
                                    lt.extruders.swap(k, 0);
                                    break;
                                }
                            }
                        }
                        // Then apply the user's first-layer order, if any.
                        apply_first_layer_order(first_layer_print_sequence, &mut lt.extruders);
                    }
                }
                last_extruder_id = *lt.extruders.last().expect("non-empty");
            }
        }

        // Reindex the extruders so they are zero based, not 1 based.
        for lt in &mut self.layer_tools {
            for extruder_id in &mut lt.extruders {
                debug_assert!(*extruder_id > 0);
                *extruder_id -= 1;
            }
        }
    }

    /// `ToolOrdering::handle_dontcare_extruder(tool_order_layer0)`: the
    /// first-layer-order overload, used when the first extruder is not fixed.
    pub fn handle_dontcare_extruder_with_first_layer_order(&mut self, tool_order_layer0: &[u32]) {
        if self.layer_tools.is_empty() || tool_order_layer0.is_empty() {
            return;
        }
        {
            let lt = &mut self.layer_tools[0];
            let mut layer0_extruders = lt.extruders.clone();
            lt.extruders.clear();
            for &extruder_id in tool_order_layer0 {
                if let Some(i) = layer0_extruders.iter().position(|&e| e == extruder_id) {
                    lt.extruders.push(extruder_id);
                    layer0_extruders[i] = u32::MAX;
                }
            }
            for extruder_id in layer0_extruders {
                if extruder_id == 0 {
                    continue;
                }
                if extruder_id != u32::MAX {
                    lt.extruders.push(extruder_id);
                }
            }
            // All extruders are zero.
            if lt.extruders.is_empty() {
                lt.extruders.push(tool_order_layer0[0]);
            }
        }

        let mut last_extruder_id = *self.layer_tools[0].extruders.last().expect("non-empty");
        for i in 1..self.layer_tools.len() {
            let lt = &mut self.layer_tools[i];
            if lt.extruders.is_empty() {
                continue;
            }
            if lt.extruders.len() == 1 && lt.extruders[0] == 0 {
                lt.extruders[0] = last_extruder_id;
            } else {
                if lt.extruders[0] == 0 {
                    lt.extruders.remove(0);
                }
                for k in 1..lt.extruders.len() {
                    if lt.extruders[k] == last_extruder_id {
                        let v = lt.extruders.remove(k);
                        lt.extruders.insert(0, v);
                        break;
                    }
                }
            }
            last_extruder_id = *lt.extruders.last().expect("non-empty");
        }

        for lt in &mut self.layer_tools {
            for extruder_id in &mut lt.extruders {
                debug_assert!(*extruder_id > 0);
                *extruder_id -= 1;
            }
        }
    }

    /// `ToolOrdering::reorder_extruders_for_minimum_flush_volume(reorder_first_layer)`.
    ///
    /// The filament grouping (`filament_maps`) is read straight from the config
    /// and made zero based, which is upstream's `map_mode >= fmmManual` branch;
    /// see the module doc for why the automatic grouping is not ported.
    pub fn reorder_extruders_for_minimum_flush_volume(
        &mut self,
        print_config: &PrintConfig,
        reorder_first_layer: bool,
    ) {
        if self.layer_tools.is_empty() {
            return;
        }
        let number_of_extruders = (print_config.filament_colour().len() as f64 + EPSILON) as usize;
        if number_of_extruders == 0 {
            return;
        }
        let nozzle_nums = print_config.nozzle_diameter().len().max(1);

        let mut nozzle_flush_mtx: Vec<FlushMatrix> = Vec::new();
        for nozzle_id in 0..nozzle_nums {
            let flush_matrix =
                get_flush_volumes_matrix(print_config.flush_volumes_matrix(), nozzle_id, nozzle_nums);
            let mut wipe_volumes: FlushMatrix = Vec::new();
            if (print_config.purge_in_prime_tower() && print_config.single_extruder_multi_material())
                || self
                    .wipe_tower_type
                    .unwrap_or(crate::print_config::WipeTowerType::Type1)
                    == crate::print_config::WipeTowerType::Type1
            {
                for i in 0..number_of_extruders {
                    let from = i * number_of_extruders;
                    let to = (i + 1) * number_of_extruders;
                    let row: Vec<f32> = if to <= flush_matrix.len() {
                        flush_matrix[from..to].iter().map(|&v| v as f32).collect()
                    } else {
                        vec![0.0; number_of_extruders]
                    };
                    wipe_volumes.push(row);
                }
            } else {
                // Populate with `prime_volume`.
                let pv = print_config.prime_volume() as f32;
                for _ in 0..number_of_extruders {
                    wipe_volumes.push(vec![pv; number_of_extruders]);
                }
            }
            nozzle_flush_mtx.push(wipe_volumes);
        }

        let mut flush_multiplies: Vec<f64> = print_config.flush_multiplier().to_vec();
        flush_multiplies.resize(nozzle_nums, 1.);
        for nozzle_id in 0..nozzle_nums {
            for vec in nozzle_flush_mtx[nozzle_id].iter_mut() {
                for v in vec.iter_mut() {
                    *v *= flush_multiplies[nozzle_id] as f32;
                }
            }
        }

        let layer_filaments: Vec<Vec<u32>> = self.layer_tools.iter().map(|lt| lt.extruders.clone()).collect();

        // The config's `filament_map` is 1 based; make it zero based.
        let mut filament_maps: Vec<i32> = print_config.filament_map().to_vec();
        filament_maps.resize(number_of_extruders, 1);
        for v in filament_maps.iter_mut() {
            *v -= 1;
        }

        let filament_lists: Vec<u32> = (0..number_of_extruders as u32).collect();

        let other_layers_seqs = get_other_layers_print_sequence(
            print_config.other_layers_print_sequence_nums(),
            print_config.other_layers_print_sequence(),
        );
        let first_layer_filaments: Vec<u32> = self.layer_tools[0].extruders.clone();

        // `other_layers_seq`: layer and extruder indices are 1 based.
        let get_custom_seq = move |layer_idx: usize, out_seq: &mut Vec<i32>| -> bool {
            if !reorder_first_layer && layer_idx == 0 {
                *out_seq = first_layer_filaments.iter().map(|&i| i as i32 + 1).collect();
                return true;
            }
            for seq in other_layers_seqs.iter().rev() {
                let layer_1based = layer_idx as i32 + 1;
                if layer_1based >= seq.0 .0 && layer_1based <= seq.0 .1 {
                    *out_seq = seq.1.clone();
                    return true;
                }
            }
            false
        };

        let mut filament_sequences: Vec<Vec<u32>> = Vec::new();
        if self.is_bbl_printer || number_of_extruders == 1 {
            reorder_filaments_for_minimum_flush_volume(
                &filament_lists,
                &filament_maps,
                &layer_filaments,
                &nozzle_flush_mtx,
                Some(&get_custom_seq),
                Some(&mut filament_sequences),
            );
        } else {
            // Non-BBL multi-extruder printers keep the layer sequence: filament
            // grouping is not supported there and nothing flushes by order.
            filament_sequences = layer_filaments;
        }

        for (i, seq) in filament_sequences.into_iter().enumerate() {
            if i < self.layer_tools.len() {
                self.layer_tools[i].extruders = seq;
            }
        }
    }

    /// `ToolOrdering::fill_wipe_tower_partitions(config, object_bottom_z, max_layer_height)`.
    pub fn fill_wipe_tower_partitions(
        &mut self,
        config: &PrintConfig,
        object_bottom_z: f64,
        max_layer_height: f64,
    ) {
        if self.layer_tools.is_empty() {
            return;
        }

        // Count the minimum number of tool changes per layer.
        let mut last_extruder: Option<u32> = None;
        for lt in &mut self.layer_tools {
            lt.wipe_tower_partitions = lt.extruders.len();
            if !lt.extruders.is_empty() {
                if last_extruder.is_none() || last_extruder == Some(lt.extruders[0]) {
                    // The first extruder on this layer is the current one; no
                    // initial tool change is needed.
                    lt.wipe_tower_partitions -= 1;
                }
                last_extruder = Some(*lt.extruders.last().expect("non-empty"));
            }
        }

        // Propagate the partitions down, so the lower ones support the upper.
        for i in (0..self.layer_tools.len().saturating_sub(1)).rev() {
            self.layer_tools[i].wipe_tower_partitions = self.layer_tools[i + 1]
                .wipe_tower_partitions
                .max(self.layer_tools[i].wipe_tower_partitions);
        }

        let wrapping_layer_nums = config.wrapping_detection_layers();
        for i in 0..wrapping_layer_nums.max(0) as usize {
            if i >= self.layer_tools.len() {
                break;
            }
            self.layer_tools[i].has_wipe_tower = config.enable_wrapping_detection();
        }

        // FIXME (upstream's word): a hack to get the ball rolling.
        let timelapse_smooth = config.timelapse_type() == TimelapseType::Smooth;
        for lt in &mut self.layer_tools {
            lt.has_wipe_tower |= (lt.has_object && (timelapse_smooth || lt.wipe_tower_partitions > 0))
                || lt.print_z < object_bottom_z + EPSILON;
        }

        // Test for a raft: insert an additional wipe tower layer to fill in the
        // raft separation gap.
        let mut i = 0usize;
        while i + 1 < self.layer_tools.len() {
            let lt_print_z = self.layer_tools[i].print_z;
            let lt_next_print_z = self.layer_tools[i + 1].print_z;
            if lt_print_z < object_bottom_z + EPSILON && lt_next_print_z >= object_bottom_z + EPSILON {
                // lt is the last raft layer. Find the first object layer.
                let mut j = i + 1;
                while j < self.layer_tools.len() && !self.layer_tools[j].has_wipe_tower {
                    j += 1;
                }
                if j < self.layer_tools.len() {
                    let lt_object_print_z = self.layer_tools[j].print_z;
                    let gap = lt_object_print_z - lt_print_z;
                    debug_assert!(gap > 0.0);
                    if gap > max_layer_height + EPSILON {
                        // Insert one additional wipe tower layer between
                        // lt.print_z and lt_object.print_z.
                        // `LayerTools lt_new(0.5f * (lt.print_z + lt_object.print_z))`.
                        let lt_new_print_z = 0.5f32 as f64 * (lt_print_z + lt_object_print_z);
                        // Find the first layer above lt_new.
                        j = i + 1;
                        while j < self.layer_tools.len()
                            && self.layer_tools[j].print_z < lt_new_print_z - EPSILON
                        {
                            j += 1;
                        }
                        if (self.layer_tools[j].print_z - lt_new_print_z).abs() < EPSILON {
                            self.layer_tools[j].has_wipe_tower = true;
                        } else {
                            self.layer_tools.insert(j, LayerTools::new(lt_new_print_z));
                            debug_assert!(
                                !self.layer_tools[j - 1].extruders.is_empty()
                                    && !self.layer_tools[j + 1].extruders.is_empty()
                            );
                            let next_front = self.layer_tools[j + 1].extruders.first().copied();
                            let next_partitions = self.layer_tools[j + 1].wipe_tower_partitions;
                            let lt_extra = &mut self.layer_tools[j];
                            lt_extra.has_wipe_tower = true;
                            if let Some(f) = next_front {
                                lt_extra.extruders.push(f);
                            }
                            lt_extra.wipe_tower_partitions = next_partitions;
                        }
                    }
                }
                break;
            }
            i += 1;
        }

        // If the model contains empty layers there may be layers that were not
        // marked `has_wipe_tower` even though they should have been. A
        // non-object layer starting with a different extruder than the previous
        // one ended with (or containing more than one extruder) gets marked.
        for i in 0..self.layer_tools.len().saturating_sub(1) {
            if self.layer_tools[i].extruders.is_empty() || self.layer_tools[i + 1].extruders.is_empty() {
                break;
            }
            let last_of_prev = *self.layer_tools[i].extruders.last().expect("non-empty");
            let next_len = self.layer_tools[i + 1].extruders.len();
            let first_of_next = self.layer_tools[i + 1].extruders[0];
            if !self.layer_tools[i + 1].has_wipe_tower && (first_of_next != last_of_prev || next_len > 1) {
                self.layer_tools[i + 1].has_wipe_tower = true;
            }
            // The next wipe tower layer must be no further than max_layer_height.
            let mut j = i + 1;
            let mut last_wipe_tower_print_z = self.layer_tools[i + 1].print_z;
            loop {
                j += 1;
                if j >= self.layer_tools.len().saturating_sub(1) || self.layer_tools[j].has_wipe_tower {
                    break;
                }
                if self.layer_tools[j + 1].print_z - last_wipe_tower_print_z > max_layer_height + EPSILON {
                    if !config.enable_wrapping_detection() {
                        self.layer_tools[j].has_wipe_tower = true;
                    }
                    last_wipe_tower_print_z = self.layer_tools[j].print_z;
                }
            }
        }

        // Calculate the wipe_tower_layer_height values.
        let mut wipe_tower_print_z_last = 0.0f64;
        for lt in &mut self.layer_tools {
            if lt.has_wipe_tower {
                lt.wipe_tower_layer_height = lt.print_z - wipe_tower_print_z_last;
                wipe_tower_print_z_last = lt.print_z;
            }
        }
    }

    /// `ToolOrdering::collect_extruder_statistics(prime_multi_material)`.
    pub fn collect_extruder_statistics(&mut self, prime_multi_material: bool) {
        self.first_printing_extruder = self
            .layer_tools
            .iter()
            .find(|lt| !lt.extruders.is_empty())
            .map(|lt| lt.extruders[0]);

        self.last_printing_extruder = self
            .layer_tools
            .iter()
            .rev()
            .find(|lt| !lt.extruders.is_empty())
            .map(|lt| *lt.extruders.last().expect("non-empty"));

        self.all_printing_extruders.clear();
        // Upstream appends then sorts/deduplicates inside the loop; the result
        // is the sorted unique set either way.
        for lt in &self.layer_tools {
            self.all_printing_extruders.extend_from_slice(&lt.extruders);
            self.all_printing_extruders.sort_unstable();
            self.all_printing_extruders.dedup();
        }

        if prime_multi_material && !self.all_printing_extruders.is_empty() {
            // Reorder into the sequence they will be primed in; the last one is
            // the first printing extruder. Then the first primed extruder
            // becomes the new first printing extruder.
            let first = self.first_printing_extruder;
            self.all_printing_extruders.retain(|&eid| Some(eid) != first);
            if let Some(f) = first {
                self.all_printing_extruders.push(f);
            }
            self.first_printing_extruder = self.all_printing_extruders.first().copied();
        }
    }

    /// `ToolOrdering::mark_skirt_layers(config, max_layer_height)`.
    pub fn mark_skirt_layers(&mut self, max_layer_height: f64) {
        if self.layer_tools.is_empty() {
            return;
        }
        if self.layer_tools[0].extruders.is_empty() {
            // Empty first layer, no skirt will be printed.
            return;
        }

        let mut i = 0usize;
        loop {
            self.layer_tools[i].has_skirt = true;
            let mut j = i + 1;
            while j < self.layer_tools.len() && !self.layer_tools[j].has_object {
                j += 1;
            }
            // i and j are two successive layers printing an object.
            if j == self.layer_tools.len() {
                // Don't print skirt above the last object layer.
                break;
            }
            // Mark some intermediate printing layers as having skirt.
            let mut last_z = self.layer_tools[i].print_z;
            for k in i + 1..j {
                if self.layer_tools[k + 1].print_z - last_z > max_layer_height + EPSILON {
                    // Layer k is the last one not violating the maximum layer
                    // height. Don't extrude skirt on empty layers.
                    let mut k = k;
                    while self.layer_tools[k].extruders.is_empty() {
                        if k == 0 {
                            break;
                        }
                        k -= 1;
                    }
                    if self.layer_tools[k].has_skirt {
                        // The skirt cannot be generated because of empty
                        // layers: there would be a missing skirt layer.
                        break;
                    }
                    self.layer_tools[k].has_skirt = true;
                    last_z = self.layer_tools[k].print_z;
                }
            }
            i = j;
        }
    }

    /// `ToolOrdering::assign_custom_gcodes(print)`.
    ///
    /// Assigns an index into the print's custom G-code list to each
    /// `LayerTools`. Colour changes on a layer whose extruder does not print
    /// above that layer are ignored; when several events fall inside one
    /// layer's span, the last one wins.
    pub fn assign_custom_gcodes(&mut self, print: &Print, info: &custom_gcode::Info) {
        debug_assert_eq!(print.config().print_sequence(), PrintSequence::ByLayer);
        if info.gcodes.is_empty() {
            return;
        }
        let num_filaments = print.config().filament_diameter().len();
        let mode = if num_filaments == 1 {
            custom_gcode::Mode::SingleExtruder
        } else if print.object_extruders().len() == 1 {
            custom_gcode::Mode::MultiAsSingle
        } else {
            custom_gcode::Mode::MultiExtruder
        };
        let model_mode = info.mode;
        let mut extruder_printing_above = vec![false; num_filaments];
        // Tool and colour changes are ignored if the model's changes were
        // entered in multi-extruder mode and the print is not, or vice versa.
        let ignore_tool_and_color_changes =
            (mode == custom_gcode::Mode::MultiExtruder) != (model_mode == custom_gcode::Mode::MultiExtruder);
        // On a single extruder machine, tool changes trigger colour changes.
        let tool_changes_as_color_changes =
            mode == custom_gcode::Mode::SingleExtruder && model_mode == custom_gcode::Mode::MultiAsSingle;

        // From the last layer to the first: `custom_gcode_it` walks the gcode
        // list backwards.
        let mut print_z_above = f64::MIN;
        let mut it: i64 = info.gcodes.len() as i64 - 1;
        for lt_idx in (0..self.layer_tools.len()).rev() {
            let lt_print_z = self.layer_tools[lt_idx].print_z;
            for &i in &self.layer_tools[lt_idx].extruders {
                if (i as usize) < extruder_printing_above.len() {
                    extruder_printing_above[i as usize] = true;
                }
            }
            // Skip custom G-codes above this layer, and all extruder switches.
            while it >= 0
                && ((print_z_above > lt_print_z
                    && info.gcodes[it as usize].print_z > 0.5 * (lt_print_z + print_z_above))
                    || info.gcodes[it as usize].type_ == custom_gcode::Type::ToolChange)
            {
                it -= 1;
            }
            print_z_above = lt_print_z;
            if it < 0 {
                // All custom G-codes were processed.
                break;
            }
            let custom = &info.gcodes[it as usize];
            // print_z of the layer below the current layer.
            let print_z_below = if lt_idx > 0 {
                self.layer_tools[lt_idx - 1].print_z
            } else {
                0.
            };
            if custom.print_z > 0.5 * (print_z_below + lt_print_z) {
                let color_change = custom.type_ == custom_gcode::Type::ColorChange;
                let tool_change = custom.type_ == custom_gcode::Type::ToolChange;
                let pause_or_custom_gcode = !color_change && !tool_change;
                let apply_color_change = !ignore_tool_and_color_changes
                    && (if color_change {
                        mode == custom_gcode::Mode::SingleExtruder
                            || (custom.extruder <= num_filaments as i32
                                && custom.extruder >= 1
                                && extruder_printing_above[(custom.extruder - 1) as usize])
                    } else {
                        tool_change && tool_changes_as_color_changes
                    });
                if pause_or_custom_gcode || apply_color_change {
                    self.layer_tools[lt_idx].custom_gcode = Some(it as usize);
                }
                // Consume that custom G-code event.
                it -= 1;
            }
        }
    }

    /// `ToolOrdering::tools_for_layer(print_z)`: the `LayerTools` whose
    /// `print_z` is closest to `print_z`.
    pub fn tools_for_layer(&self, print_z: f64) -> &LayerTools {
        &self.layer_tools[self.tools_for_layer_idx(print_z)]
    }

    /// The index form of [`Self::tools_for_layer`], which is what the
    /// borrow checker needs inside `collect_extruders`.
    pub fn tools_for_layer_idx(&self, print_z: f64) -> usize {
        // `lower_bound(m_layer_tools, LayerTools(print_z - EPSILON))` on
        // `operator<` over print_z.
        let target = print_z - EPSILON;
        let mut i = self.layer_tools.partition_point(|lt| lt.print_z < target);
        debug_assert!(i < self.layer_tools.len());
        if i >= self.layer_tools.len() {
            return self.layer_tools.len() - 1;
        }
        let mut dist_min = (self.layer_tools[i].print_z - print_z).abs();
        let mut j = i + 1;
        while j < self.layer_tools.len() {
            let d = (self.layer_tools[j].print_z - print_z).abs();
            if d >= dist_min {
                break;
            }
            dist_min = d;
            i = j;
            j += 1;
        }
        // Upstream advances then steps back once; the loop above already keeps
        // `i` on the best candidate.
        debug_assert!(dist_min < EPSILON);
        i
    }

    /// `ToolOrdering::cal_non_support_filaments(config, first_non_support_filament,
    /// initial_non_support_filaments, initial_filaments)`
    /// (ToolOrdering.cpp:932-975): walking the layers in order, the first filament
    /// every nozzle prints (`initial_filaments`), and when any filament is not a
    /// support filament, the first non-support filament overall and per nozzle.
    ///
    /// Quirk preserved: `filament_map.values[filament]` is indexed unchecked
    /// upstream; here a filament past the map's end reads as nozzle 1.
    pub fn cal_non_support_filaments(
        &self,
        config: &PrintConfig,
        first_non_support_filament: &mut Option<u32>,
        initial_non_support_filaments: &mut [i32],
        initial_filaments: &mut [i32],
    ) -> bool {
        let mut find_count = 0usize;
        let mut find_first_filaments_count = 0usize;
        let has_non_support = self.has_non_support_filament(config);
        let filament_map = config.filament_map();
        let nozzle_of = |filament: u32| -> usize {
            (filament_map.get(filament as usize).copied().unwrap_or(1) - 1).max(0) as usize
        };
        for layer_tool in &self.layer_tools {
            for &filament in &layer_tool.extruders {
                // "check first filament"
                if !filament_map.is_empty() {
                    let n = nozzle_of(filament);
                    if n < initial_filaments.len() && initial_filaments[n] == -1 {
                        initial_filaments[n] = filament as i32;
                        find_first_filaments_count += 1;
                    }
                }

                if has_non_support {
                    // "check first non support filaments"
                    if config
                        .filament_is_support()
                        .get(filament as usize)
                        .or(config.filament_is_support().first())
                        .is_some_and(|v| *v != 0)
                    {
                        continue;
                    }
                    if first_non_support_filament.is_none() {
                        *first_non_support_filament = Some(filament);
                    }
                    // "params missing, add protection; filament map missing means
                    // single nozzle, no need to set initial_non_support_filaments"
                    if filament_map.is_empty() {
                        return true;
                    }
                    let n = nozzle_of(filament);
                    if n < initial_non_support_filaments.len() && initial_non_support_filaments[n] == -1 {
                        initial_non_support_filaments[n] = filament as i32;
                        find_count += 1;
                    }
                    if find_count == initial_non_support_filaments.len() {
                        return true;
                    }
                } else if find_first_filaments_count == initial_filaments.len() || filament_map.is_empty() {
                    return false;
                }
            }
        }
        false
    }

    /// `ToolOrdering::cal_most_used_extruder(config)` (ToolOrdering.cpp:903-929):
    /// the extruder (nozzle) that prints on the most layers; a later extruder
    /// wins a tie. `filament_map.values[filament]` is indexed unchecked upstream;
    /// past its end a filament reads as nozzle 1 here.
    pub fn cal_most_used_extruder(&mut self, config: &PrintConfig) {
        let mut extruder_count = vec![0i32; config.nozzle_diameter().len().max(1)];
        let filament_map = config.filament_map();
        for layer_tools in &self.layer_tools {
            // "count once only"
            let layer_extruder_count: std::collections::BTreeSet<usize> = layer_tools
                .extruders
                .iter()
                .map(|&f| (filament_map.get(f as usize).copied().unwrap_or(1) - 1).max(0) as usize)
                .collect();
            for extruder_id in layer_extruder_count {
                if extruder_id < extruder_count.len() {
                    extruder_count[extruder_id] += 1;
                }
            }
        }
        self.most_used_extruder = 0;
        for extruder_id in 1..extruder_count.len() {
            if extruder_count[extruder_id] >= extruder_count[self.most_used_extruder] {
                self.most_used_extruder = extruder_id;
            }
        }
    }

    /// `ToolOrdering::get_most_used_extruder()`.
    pub fn get_most_used_extruder(&self) -> usize {
        self.most_used_extruder
    }

    /// `ToolOrdering::has_non_support_filament(config)`.
    pub fn has_non_support_filament(&self, config: &PrintConfig) -> bool {
        let is_support = config.filament_is_support();
        self.all_printing_extruders.iter().any(|&f| {
            !is_support
                .get(f as usize)
                .or(is_support.first())
                .is_some_and(|v| *v != 0)
        })
    }

    /// `ToolOrdering::first_extruder()`.
    pub fn first_extruder(&self) -> Option<u32> {
        self.first_printing_extruder
    }
    /// `ToolOrdering::last_extruder()`.
    pub fn last_extruder(&self) -> Option<u32> {
        self.last_printing_extruder
    }
    /// `ToolOrdering::all_extruders()`.
    pub fn all_extruders(&self) -> &[u32] {
        &self.all_printing_extruders
    }
    /// `ToolOrdering::layer_tools()`.
    pub fn layer_tools(&self) -> &[LayerTools] {
        &self.layer_tools
    }
    pub fn layer_tools_mut(&mut self) -> &mut Vec<LayerTools> {
        &mut self.layer_tools
    }
    pub fn is_empty(&self) -> bool {
        self.layer_tools.is_empty()
    }
    /// `ToolOrdering::has_wipe_tower()`.
    pub fn has_wipe_tower(&self) -> bool {
        !self.layer_tools.is_empty()
            && self.first_printing_extruder.is_some()
            && self.layer_tools[0].has_wipe_tower
    }
    /// `ToolOrdering::clear()`.
    pub fn clear(&mut self) {
        self.layer_tools.clear();
    }

    /// The total number of tool changes the ordering implies, counting the
    /// hand-over between consecutive layers. Not an upstream function; it is
    /// what [`tests::a_single_extruder_print_has_the_trivial_ordering`] asserts
    /// is zero.
    pub fn tool_change_count(&self) -> usize {
        let mut count = 0usize;
        let mut prev: Option<u32> = None;
        for lt in &self.layer_tools {
            for &e in &lt.extruders {
                if let Some(p) = prev {
                    if p != e {
                        count += 1;
                    }
                }
                prev = Some(e);
            }
        }
        count
    }
}

/// `ExtrusionRole role = fill->entities.empty() ? erNone : fill->entities.front()->role();`
///
/// Upstream `dynamic_cast`s each entity to an `ExtrusionEntityCollection` and
/// takes its first child's role; an entity that is not a collection would be a
/// null dereference there. A non-collection entity's own role is used here.
fn fill_first_role(ee: &crate::extrusion_entity::ExtrusionEntity) -> ExtrusionRole {
    use crate::extrusion_entity::ExtrusionEntity;
    match ee {
        ExtrusionEntity::Collection(c) => {
            if c.entities.is_empty() {
                ExtrusionRole::None
            } else {
                c.entities[0].role()
            }
        }
        other => other.role(),
    }
}

/// `ConfigOptionBools::get_at(i)`.
fn get_at_u8(values: &[u8], i: usize) -> u8 {
    values.get(i).or_else(|| values.first()).copied().unwrap_or(0)
}

/// Shared body of the two `generate_first_layer_tool_order` overloads: rank
/// the first layer's wall filaments by their smallest island, largest first,
/// then apply `first_layer_print_sequence`.
fn first_layer_tool_order_from_areas(
    min_areas_per_extruder: &BTreeMap<i32, f64>,
    sequence: &[i32],
) -> Vec<u32> {
    let mut tool_order: Vec<u32> = Vec::new();
    for (&extruder, &area) in min_areas_per_extruder {
        let mut pos = tool_order.len();
        for (k, &t) in tool_order.iter().enumerate() {
            if min_areas_per_extruder[&(t as i32)] < area {
                pos = k;
                break;
            }
        }
        tool_order.insert(pos, extruder as u32);
    }
    apply_first_layer_order(sequence, &mut tool_order);
    tool_order
}

/// `ToolOrdering::generate_first_layer_tool_order(const Print&)`
/// (ToolOrdering.cpp:477-541): the 1-based wall filaments of the first layer
/// that has a non-trivial island, ordered by island size.
pub fn generate_first_layer_tool_order(print: &Print) -> Vec<u32> {
    let tool_order: Vec<u32> = Vec::new();
    let mut min_areas_per_extruder: BTreeMap<i32, f64> = BTreeMap::new();
    let config = print.config();

    for object in print.objects() {
        // Quirk preserved: the search uses the raw `initial_layer_line_width`
        // value (`ConfigOptionFloatOrPercent` converts to its number, percent or
        // not), the area pass below its absolute value.
        let search_offset = (-0.2 * scale_(config.initial_layer_line_width().value)) as f32;
        let mut target_layer = None;
        'search: for (li, layer) in object.layers().iter().enumerate() {
            for layerm in layer.regions() {
                for expoly in &layerm.raw_slices {
                    if !offset_ex(expoly, search_offset).is_empty() {
                        target_layer = Some(li);
                        break 'search;
                    }
                }
            }
        }

        let Some(target_layer) = target_layer else {
            return tool_order;
        };

        for layerm in object.layers()[target_layer].regions() {
            let region = &print.print_regions()[layerm.region_id()];
            let extruder_id = region.config().wall_filament();
            for expoly in &layerm.raw_slices {
                let nozzle_diameter = config.nozzle_diameter().first().copied().unwrap_or(0.0);
                let initial_layer_line_width =
                    config.initial_layer_line_width().get_abs_value(nozzle_diameter);

                if offset_ex(expoly, (-0.2 * scale_(initial_layer_line_width)) as f32).is_empty() {
                    continue;
                }

                let contour_area = expoly.contour.area();
                match min_areas_per_extruder.get_mut(&extruder_id) {
                    None => {
                        min_areas_per_extruder.insert(extruder_id, contour_area);
                    }
                    Some(v) => {
                        if contour_area < *v {
                            *v = contour_area;
                        }
                    }
                }
            }
        }
    }

    first_layer_tool_order_from_areas(&min_areas_per_extruder, config.first_layer_print_sequence())
}

/// `ToolOrdering::generate_first_layer_tool_order(const PrintObject&)`
/// (ToolOrdering.cpp:543-603).
pub fn generate_first_layer_tool_order_for_object(print: &Print, object_idx: usize) -> Vec<u32> {
    let tool_order: Vec<u32> = Vec::new();
    let mut min_areas_per_extruder: BTreeMap<i32, f64> = BTreeMap::new();
    let object = &print.objects()[object_idx];
    let search_offset = (-0.2 * scale_(object.config().line_width().value)) as f32;
    let mut target_layer = None;
    'search: for (li, layer) in object.layers().iter().enumerate() {
        for layerm in layer.regions() {
            for expoly in &layerm.raw_slices {
                if !offset_ex(expoly, search_offset).is_empty() {
                    target_layer = Some(li);
                    break 'search;
                }
            }
        }
    }

    let Some(target_layer) = target_layer else {
        return tool_order;
    };

    for layerm in object.layers()[target_layer].regions() {
        let region = &print.print_regions()[layerm.region_id()];
        let extruder_id = region.config().wall_filament();
        for expoly in &layerm.raw_slices {
            let nozzle_diameter = print.config().nozzle_diameter().first().copied().unwrap_or(0.0);
            let line_width = object.config().line_width().get_abs_value(nozzle_diameter);

            if offset_ex(expoly, (-0.2 * scale_(line_width)) as f32).is_empty() {
                continue;
            }

            let contour_area = expoly.contour.area();
            match min_areas_per_extruder.get_mut(&extruder_id) {
                None => {
                    min_areas_per_extruder.insert(extruder_id, contour_area);
                }
                Some(v) => {
                    if contour_area < *v {
                        *v = contour_area;
                    }
                }
            }
        }
    }

    first_layer_tool_order_from_areas(
        &min_areas_per_extruder,
        print.config().first_layer_print_sequence(),
    )
}

// ---------------------------------------------------------------------------
// WipingExtrusions (ToolOrdering.hpp:26-95, ToolOrdering.cpp:1469-1795)
// ---------------------------------------------------------------------------

/// Which entity list of a `LayerRegion` an [`EntityKey`] indexes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum EntityList {
    /// `LayerRegion::fills`.
    Fills,
    /// `LayerRegion::perimeters`.
    Perimeters,
}

/// Identity of one top-level extrusion collection of a layer region: replaces
/// upstream's `(const ExtrusionEntity*, const PrintObject*)` map key.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct EntityKey {
    pub object_idx: usize,
    pub layer_idx: usize,
    /// Index into `Layer::regions()`.
    pub layer_region_idx: usize,
    pub list: EntityList,
    /// Index into that list's `entities`.
    pub entity_idx: usize,
}

/// `class WipingExtrusions`.
#[derive(Debug, Clone, Default)]
pub struct WipingExtrusions {
    /// To keep track of who prints what: per copy, `-1` = as usual.
    entity_map: HashMap<EntityKey, Vec<i32>>,
    /// BBS: object index -> overriding extruder.
    support_map: BTreeMap<usize, i32>,
    support_intf_map: BTreeMap<usize, i32>,
    something_overridable: bool,
    something_overridden: bool,
}

impl WipingExtrusions {
    /// `is_anything_overridden()`.
    pub fn is_anything_overridden(&self) -> bool {
        self.something_overridden
    }

    /// `is_support_overridden(object)`.
    pub fn is_support_overridden(&self, object_idx: usize) -> bool {
        self.support_map.contains_key(&object_idx)
    }

    /// `is_support_interface_overridden(object)`.
    pub fn is_support_interface_overridden(&self, object_idx: usize) -> bool {
        self.support_intf_map.contains_key(&object_idx)
    }

    /// `set_extruder_override(entity, object, copy_id, extruder, num_of_copies)`.
    fn set_extruder_override(&mut self, key: EntityKey, copy_id: usize, extruder: i32, num_of_copies: usize) {
        self.something_overridden = true;
        let copies_vector = self.entity_map.entry(key).or_default();
        if copies_vector.len() < num_of_copies {
            copies_vector.resize(num_of_copies, -1);
        }
        // Upstream prints "ERROR: Entity extruder overriden multiple times!!!"
        // when this fires; it must never happen.
        debug_assert!(
            copies_vector[copy_id] == -1,
            "entity extruder overridden multiple times"
        );
        copies_vector[copy_id] = extruder;
    }

    /// `set_support_extruder_override(object, copy_id, extruder, num_of_copies)`.
    fn set_support_extruder_override(&mut self, object_idx: usize, extruder: i32) {
        self.something_overridden = true;
        self.support_map.entry(object_idx).or_insert(extruder);
    }

    /// `set_support_interface_extruder_override(object, copy_id, extruder, num_of_copies)`.
    fn set_support_interface_extruder_override(&mut self, object_idx: usize, extruder: i32) {
        self.something_overridden = true;
        self.support_intf_map.entry(object_idx).or_insert(extruder);
    }

    /// `first_nonsoluble_extruder_on_layer(print_config)`.
    fn first_nonsoluble_extruder_on_layer(lt: &LayerTools, print_config: &PrintConfig) -> i32 {
        for &e in &lt.extruders {
            if get_at_u8(print_config.filament_soluble(), e as usize) == 0
                && get_at_u8(print_config.filament_is_support(), e as usize) == 0
            {
                return e as i32;
            }
        }
        -1
    }

    /// `last_nonsoluble_extruder_on_layer(print_config)`.
    fn last_nonsoluble_extruder_on_layer(lt: &LayerTools, print_config: &PrintConfig) -> i32 {
        for &e in lt.extruders.iter().rev() {
            if get_at_u8(print_config.filament_soluble(), e as usize) == 0
                && get_at_u8(print_config.filament_is_support(), e as usize) == 0
            {
                return e as i32;
            }
        }
        -1
    }

    /// `is_overriddable(eec, print_config, object, region)`: could this
    /// collection be printed with the incoming filament?
    ///
    /// Upstream `dynamic_cast`s the entity to a collection; every top-level
    /// entity of `perimeters` / `fills` is one. A bare entity is reported as
    /// not overridable instead of dereferencing a null pointer.
    pub fn is_overriddable(
        &self,
        lt: &LayerTools,
        eec: &ExtrusionEntity,
        print_config: &PrintConfig,
        object: &PrintObject,
        region: &PrintRegion,
    ) -> bool {
        let ExtrusionEntity::Collection(coll) = eec else {
            return false;
        };
        if get_at_u8(
            print_config.filament_soluble(),
            lt.extruder(coll, region) as usize,
        ) != 0
        {
            return false;
        }

        if object.config().flush_into_objects() {
            return true;
        }

        if !object.config().flush_into_infill() || coll.role() != ExtrusionRole::InternalInfill {
            return false;
        }

        true
    }

    /// `is_support_overriddable(role, object)` (BBS).
    pub fn is_support_overriddable(role: ExtrusionRole, object: &PrintObject) -> bool {
        if !object.config().flush_into_support() {
            return false;
        }
        match role {
            ExtrusionRole::Mixed => {
                object.config().support_filament() == 0 || object.config().support_interface_filament() == 0
            }
            ExtrusionRole::SupportMaterial | ExtrusionRole::SupportTransition => {
                object.config().support_filament() == 0
            }
            ExtrusionRole::SupportMaterialInterface => object.config().support_interface_filament() == 0,
            _ => false,
        }
    }

    /// `is_entity_overridden(entity, object, copy_id)`.
    fn is_entity_overridden(&self, key: &EntityKey, copy_id: usize) -> bool {
        match self.entity_map.get(key) {
            None => false,
            Some(v) => v.get(copy_id).copied().unwrap_or(-1) != -1,
        }
    }

    /// `mark_wiping_extrusions(print, old_extruder, new_extruder, volume_to_wipe)`:
    /// go through all extrusions of the layer, mark those that can absorb the
    /// purge, and return the volume still to be wiped on the tower.
    pub fn mark_wiping_extrusions(
        &mut self,
        print: &Print,
        lt: &LayerTools,
        old_extruder: u32,
        new_extruder: u32,
        volume_to_wipe: f32,
    ) -> f32 {
        let mut volume_to_wipe = volume_to_wipe;
        // Ignore infill with a smaller volume than this.
        let min_infill_volume = 0.0f32;
        let config = print.config();

        if !self.something_overridable
            || volume_to_wipe as f64 <= 0.0
            || get_at_u8(config.filament_soluble(), old_extruder as usize) != 0
            || get_at_u8(config.filament_soluble(), new_extruder as usize) != 0
        {
            // A soluble filament cannot be wiped into random infill, nor the
            // filament after it.
            return 0.0f32.max(volume_to_wipe);
        }

        // BBS: a support filament cannot print support, infill, the tower, etc.
        if get_at_u8(config.filament_is_support(), old_extruder as usize) != 0
            || get_at_u8(config.filament_is_support(), new_extruder as usize) != 0
        {
            return 0.0f32.max(volume_to_wipe);
        }

        // Sort the objects so those dedicated to wiping come first (BBS: then by
        // id, for a fixed order).
        let mut object_list: Vec<usize> = (0..print.objects().len()).collect();
        object_list.sort_by(|&a, &b| {
            let oa = &print.objects()[a];
            let ob = &print.objects()[b];
            let fa = oa.config().flush_into_objects();
            let fb = ob.config().flush_into_objects();
            if fa != fb {
                // `return a->config().flush_into_objects` -- true sorts first.
                if fa {
                    std::cmp::Ordering::Less
                } else {
                    std::cmp::Ordering::Greater
                }
            } else {
                oa.id().cmp(&ob.id())
            }
        });

        // First the dedicated objects to mark perimeters or infills (depending
        // on infill_first), then the dedicated ones again for the other kind,
        // then all the others for infills.
        let mut perimeters_done = false;

        let mut i: i64 = 0;
        while i < object_list.len() as i64 + if perimeters_done { 0 } else { 1 } {
            if !perimeters_done
                && (i == object_list.len() as i64
                    || !print.objects()[object_list[i as usize]]
                        .config()
                        .flush_into_objects())
            {
                // Passed the last dedicated object: start again.
                perimeters_done = true;
                i = 0;
                continue;
            }

            let object_idx = object_list[i as usize];
            let object = &print.objects()[object_idx];

            // Find this layer.
            let Some(layer_idx) = object.get_layer_at_printz_eps(lt.print_z, EPSILON) else {
                i += 1;
                continue;
            };
            let this_layer = &object.layers()[layer_idx];

            let num_of_copies = object.instances().len();

            // Iterate through copies first, so neighbouring infills are marked
            // and travel is minimised.
            for copy in 0..num_of_copies {
                for (lr_idx, layerm) in this_layer.regions().iter().enumerate() {
                    let region = &print.print_regions()[layerm.region_id()];

                    let oc = object.config();
                    if !oc.flush_into_infill() && !oc.flush_into_objects() && !oc.flush_into_support() {
                        continue;
                    }
                    let wipe_into_infill_only = !oc.flush_into_objects() && oc.flush_into_infill();
                    let is_infill_first = region.config().is_infill_first();
                    if is_infill_first != perimeters_done || wipe_into_infill_only {
                        for (ei, ee) in layerm.fills.entities.iter().enumerate() {
                            if !self.is_overriddable(lt, ee, config, object, region) {
                                continue;
                            }

                            if wipe_into_infill_only
                                && !is_infill_first
                                // The original extruder must print on this layer before
                                // the one being overridden (so the perimeters are
                                // finished before the infill).
                                && !lt.is_extruder_order(lt.wall_filament(region), new_extruder)
                            {
                                continue;
                            }

                            let key = EntityKey {
                                object_idx,
                                layer_idx,
                                layer_region_idx: lr_idx,
                                list: EntityList::Fills,
                                entity_idx: ei,
                            };
                            if !self.is_entity_overridden(&key, copy)
                                && ee.total_volume() as f32 > min_infill_volume
                            {
                                // This infill wipes this extruder.
                                self.set_extruder_override(key, copy, new_extruder as i32, num_of_copies);
                                volume_to_wipe -= ee.total_volume() as f32;
                                if volume_to_wipe <= 0.0 {
                                    // More was purged than asked for.
                                    return 0.0;
                                }
                            }
                        }
                    }

                    // The same for perimeters.
                    if oc.flush_into_objects() && is_infill_first == perimeters_done {
                        for (ei, ee) in layerm.perimeters.entities.iter().enumerate() {
                            let key = EntityKey {
                                object_idx,
                                layer_idx,
                                layer_region_idx: lr_idx,
                                list: EntityList::Perimeters,
                                entity_idx: ei,
                            };
                            if self.is_overriddable(lt, ee, config, object, region)
                                && !self.is_entity_overridden(&key, copy)
                                && ee.total_volume() as f32 > min_infill_volume
                            {
                                self.set_extruder_override(key, copy, new_extruder as i32, num_of_copies);
                                volume_to_wipe -= ee.total_volume() as f32;
                                if volume_to_wipe <= 0.0 {
                                    return 0.0;
                                }
                            }
                        }
                    }
                }

                // BBS
                if object.config().flush_into_support() {
                    let object_config = object.config();
                    // `PrintObject::get_support_layer_at_printz(print_z, EPSILON)`
                    // (PrintObject.cpp:942-947).
                    let this_support_layer = {
                        let sl = object.support_layers();
                        let limit = lt.print_z - EPSILON;
                        let it = sl.partition_point(|l| l.layer.print_z < limit);
                        (it < sl.len() && sl[it].layer.print_z <= lt.print_z + EPSILON).then(|| &sl[it])
                    };

                    'support: {
                        let Some(this_support_layer) = this_support_layer else {
                            break 'support;
                        };

                        let support_overriddable = object_config.support_filament() == 0;
                        let support_intf_overriddable = object_config.support_interface_filament() == 0;
                        if !support_overriddable && !support_intf_overriddable {
                            break 'support;
                        }

                        let entities = &this_support_layer.support_fills.entities;
                        let intf = object_config.support_interface_filament();
                        if support_overriddable
                            && !self.is_support_overridden(object_idx)
                            && !(object_config.support_interface_not_for_body()
                                && !support_intf_overriddable
                                && (new_extruder as i32 == intf - 1 || old_extruder as i32 == intf - 1))
                        {
                            self.set_support_extruder_override(object_idx, new_extruder as i32);
                            for ee in entities {
                                if ee.role() == ExtrusionRole::SupportMaterial
                                    || ee.role() == ExtrusionRole::SupportTransition
                                {
                                    volume_to_wipe -= ee.total_volume() as f32;
                                }
                                if volume_to_wipe <= 0.0 {
                                    return 0.0;
                                }
                            }
                        }

                        if support_intf_overriddable && !self.is_support_interface_overridden(object_idx) {
                            self.set_support_interface_extruder_override(object_idx, new_extruder as i32);
                            for ee in entities {
                                if ee.role() == ExtrusionRole::SupportMaterialInterface {
                                    volume_to_wipe -= ee.total_volume() as f32;
                                }
                                if volume_to_wipe <= 0.0 {
                                    return 0.0;
                                }
                            }
                        }
                    }
                }
            }
            i += 1;
        }
        // Some purge remains to be done on the wipe tower.
        debug_assert!(volume_to_wipe > 0.0);
        volume_to_wipe
    }

    /// `ensure_perimeters_infills_order(print)`: after all tool changes of the
    /// layer were marked, force-override the overridable entities that were not,
    /// so the perimeter/infill order is not violated.
    pub fn ensure_perimeters_infills_order(&mut self, print: &Print, lt: &LayerTools) {
        if !self.something_overridable {
            return;
        }

        let config = print.config();
        // `unsigned int` upstream: -1 wraps and is stored back as -1.
        let first_nonsoluble_extruder = Self::first_nonsoluble_extruder_on_layer(lt, config);
        let last_nonsoluble_extruder = Self::last_nonsoluble_extruder_on_layer(lt, config);

        for (object_idx, object) in print.objects().iter().enumerate() {
            let Some(layer_idx) = object.get_layer_at_printz_eps(lt.print_z, EPSILON) else {
                continue;
            };
            let this_layer = &object.layers()[layer_idx];
            let num_of_copies = object.instances().len();

            for copy in 0..num_of_copies {
                for (lr_idx, layerm) in this_layer.regions().iter().enumerate() {
                    let region = &print.print_regions()[layerm.region_id()];
                    // BBS
                    if !object.config().flush_into_infill() && !object.config().flush_into_objects() {
                        continue;
                    }

                    let is_infill_first = region.config().is_infill_first();
                    for (ei, ee) in layerm.fills.entities.iter().enumerate() {
                        let key = EntityKey {
                            object_idx,
                            layer_idx,
                            layer_region_idx: lr_idx,
                            list: EntityList::Fills,
                            entity_idx: ei,
                        };
                        if !self.is_overriddable(lt, ee, config, object, region)
                            || self.is_entity_overridden(&key, copy)
                        {
                            continue;
                        }

                        // This infill could have been overridden but was not:
                        // force-override it with something suitable.
                        if is_infill_first
                            || lt.is_extruder_order(lt.wall_filament(region), last_nonsoluble_extruder as u32)
                            || !lt.has_extruder(lt.sparse_infill_filament(region))
                        {
                            let e = if is_infill_first {
                                first_nonsoluble_extruder
                            } else {
                                last_nonsoluble_extruder
                            };
                            self.set_extruder_override(key, copy, e, num_of_copies);
                        }
                        // Otherwise leave it to be printed normally: forcing an
                        // override would print it before its perimeter.
                    }

                    // The same for perimeters.
                    for (ei, ee) in layerm.perimeters.entities.iter().enumerate() {
                        let key = EntityKey {
                            object_idx,
                            layer_idx,
                            layer_region_idx: lr_idx,
                            list: EntityList::Perimeters,
                            entity_idx: ei,
                        };
                        if self.is_overriddable(lt, ee, config, object, region)
                            && !self.is_entity_overridden(&key, copy)
                        {
                            let e = if is_infill_first {
                                last_nonsoluble_extruder
                            } else {
                                first_nonsoluble_extruder
                            };
                            self.set_extruder_override(key, copy, e, num_of_copies);
                        }
                    }
                }
            }
        }
    }

    /// `get_extruder_overrides(entity, object, correct_extruder_id, num_of_copies)`:
    /// `None` when the entity is not overridden. Otherwise every copy's entry is
    /// either the overriding extruder (zero based) or `-correct_extruder_id - 1`
    /// for "as usual".
    pub fn get_extruder_overrides(
        &mut self,
        key: &EntityKey,
        correct_extruder_id: i32,
        num_of_copies: usize,
    ) -> Option<&Vec<i32>> {
        let overrides = self.entity_map.get_mut(key)?;
        if overrides.len() < num_of_copies {
            overrides.resize(num_of_copies, -1);
        }
        for v in overrides.iter_mut() {
            if *v == -1 {
                *v = -correct_extruder_id - 1;
            }
        }
        Some(overrides)
    }

    /// `get_support_extruder_overrides(object)`.
    pub fn get_support_extruder_overrides(&self, object_idx: usize) -> i32 {
        self.support_map.get(&object_idx).copied().unwrap_or(-1)
    }

    /// `get_support_interface_extruder_overrides(object)`.
    pub fn get_support_interface_extruder_overrides(&self, object_idx: usize) -> i32 {
        self.support_intf_map.get(&object_idx).copied().unwrap_or(-1)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A `ToolOrdering` built by hand from a list of per-layer filament sets,
    /// bypassing `Print`. `collect_extruders` needs a fully sliced `Print`,
    /// which the unit tests here do not have; every function *after* it takes
    /// only `m_layer_tools`, so they can be driven directly. The 1-based
    /// convention `handle_dontcare_extruder` expects is used.
    fn ordering_from(layers: &[(f64, Vec<u32>, bool)]) -> ToolOrdering {
        let mut out = ToolOrdering::default();
        for (z, extruders, has_object) in layers {
            let mut lt = LayerTools::new(*z);
            lt.extruders = extruders.clone();
            lt.has_object = *has_object;
            out.layer_tools.push(lt);
        }
        out
    }

    /// A single-extruder print: one `LayerTools` per layer, each holding
    /// exactly `[0]` after the reindex, and no tool changes anywhere.
    #[test]
    fn a_single_extruder_print_has_the_trivial_ordering() {
        // Every layer needs filament 1 (1 based), as `collect_extruders` would
        // have recorded it.
        let layers: Vec<(f64, Vec<u32>, bool)> = (1..=10).map(|i| (0.2 * i as f64, vec![1], true)).collect();
        let mut to = ordering_from(&layers);
        to.handle_dontcare_extruder(Some(0), None, &[]);
        to.collect_extruder_statistics(false);

        assert_eq!(to.layer_tools().len(), 10, "one LayerTools per layer");
        for lt in to.layer_tools() {
            assert_eq!(lt.extruders, vec![0], "the trivial zero based ordering");
        }
        assert_eq!(to.tool_change_count(), 0, "no tool changes");
        assert_eq!(to.first_extruder(), Some(0));
        assert_eq!(to.last_extruder(), Some(0));
        assert_eq!(to.all_extruders(), &[0]);
    }

    /// A "don't care" layer inherits the previous layer's filament rather than
    /// forcing a change.
    #[test]
    fn a_dontcare_layer_inherits_the_previous_filament() {
        let mut to = ordering_from(&[
            (0.2, vec![2], true),
            // 0 = "don't care".
            (0.4, vec![0], true),
            (0.6, vec![2], true),
        ]);
        to.handle_dontcare_extruder(Some(1), None, &[]);
        assert_eq!(to.layer_tools()[1].extruders, vec![1]);
        assert_eq!(to.tool_change_count(), 0, "no change is forced");
    }

    /// A synthetic two-extruder assignment: every layer needs both filaments,
    /// the ordering visits each exactly once per layer, and the first layer
    /// respects an explicit first extruder.
    #[test]
    fn a_two_extruder_assignment_visits_every_required_filament() {
        // 1 based, as collect_extruders leaves them.
        let layers: Vec<(f64, Vec<u32>, bool)> =
            (1..=6).map(|i| (0.2 * i as f64, vec![1, 2], true)).collect();
        let mut to = ordering_from(&layers);
        // Start on filament 1 (zero based), i.e. the second one.
        to.handle_dontcare_extruder(Some(1), None, &[]);
        to.collect_extruder_statistics(false);

        for (i, lt) in to.layer_tools().iter().enumerate() {
            let mut sorted = lt.extruders.clone();
            sorted.sort_unstable();
            assert_eq!(
                sorted,
                vec![0, 1],
                "layer {i} visits every required filament exactly once: {:?}",
                lt.extruders
            );
        }
        assert_eq!(
            to.layer_tools()[0].extruders[0],
            1,
            "the first layer starts with the configured first extruder"
        );
        // Each layer hands over to the next without an extra change: the
        // reorder puts the previous layer's last filament first.
        for pair in to.layer_tools().windows(2) {
            assert_eq!(
                *pair[0].extruders.last().unwrap(),
                pair[1].extruders[0],
                "no boundary tool change"
            );
        }
        assert_eq!(to.all_extruders(), &[0, 1]);
    }

    /// `first_layer_print_sequence` reorders the first layer, and only the
    /// first layer.
    #[test]
    fn the_first_layer_print_sequence_is_applied() {
        let mut order = vec![3u32, 1, 2];
        apply_first_layer_order(&[2, 3, 1], &mut order);
        assert_eq!(order, vec![2, 3, 1]);
        // A sequence shorter than the tool order is ignored.
        let mut order = vec![3u32, 1, 2];
        apply_first_layer_order(&[2, 3], &mut order);
        assert_eq!(order, vec![3, 1, 2]);
        // No sequence at all is a no-op.
        let mut order = vec![3u32, 1, 2];
        apply_first_layer_order(&[], &mut order);
        assert_eq!(order, vec![3, 1, 2]);
    }

    #[test]
    fn initialize_layers_merges_numerically_close_zs() {
        let mut to = ToolOrdering::default();
        let mut zs = vec![0.2, 0.2, 0.4, 0.4 + 1e-9, 0.6];
        to.initialize_layers(&mut zs);
        assert_eq!(to.layer_tools().len(), 3, "duplicates and near-duplicates merge");
        assert!((to.layer_tools()[0].print_z - 0.2).abs() < 1e-12);
        assert!((to.layer_tools()[2].print_z - 0.6).abs() < 1e-12);
    }

    #[test]
    fn tools_for_layer_finds_the_closest_z() {
        let to = ordering_from(&[(0.2, vec![0], true), (0.4, vec![0], true), (0.6, vec![0], true)]);
        assert!((to.tools_for_layer(0.4).print_z - 0.4).abs() < 1e-12);
        assert!((to.tools_for_layer(0.2).print_z - 0.2).abs() < 1e-12);
        assert!((to.tools_for_layer(0.6).print_z - 0.6).abs() < 1e-12);
    }

    #[test]
    fn is_extruder_order_reports_the_visiting_order() {
        let mut lt = LayerTools::new(0.2);
        lt.extruders = vec![2, 0, 1];
        assert!(lt.is_extruder_order(2, 1));
        assert!(!lt.is_extruder_order(1, 2));
        assert!(!lt.is_extruder_order(1, 1), "a == b is never an order");
        // `b` need not be present.
        assert!(lt.is_extruder_order(0, 7));
    }

    /// A single-extruder print needs no wipe tower partitions.
    #[test]
    fn a_single_extruder_print_needs_no_wipe_tower_partitions() {
        let layers: Vec<(f64, Vec<u32>, bool)> = (1..=5).map(|i| (0.2 * i as f64, vec![0], true)).collect();
        let mut to = ordering_from(&layers);
        let cfg = PrintConfig::defaults();
        to.fill_wipe_tower_partitions(&cfg, 0., 0.3);
        for lt in to.layer_tools() {
            assert_eq!(lt.wipe_tower_partitions, 0);
        }
    }

    /// Two filaments per layer means one tool change per layer, which is one
    /// wipe tower partition, propagated down.
    #[test]
    fn two_filaments_per_layer_need_one_partition() {
        let layers: Vec<(f64, Vec<u32>, bool)> = (1..=4)
            .map(|i| {
                let e = if i % 2 == 1 { vec![0, 1] } else { vec![1, 0] };
                (0.2 * i as f64, e, true)
            })
            .collect();
        let mut to = ordering_from(&layers);
        let cfg = PrintConfig::defaults();
        to.fill_wipe_tower_partitions(&cfg, 0., 0.3);
        for lt in to.layer_tools() {
            assert_eq!(
                lt.wipe_tower_partitions, 1,
                "one change per layer, no initial change needed"
            );
        }
    }

    #[test]
    fn mark_skirt_layers_marks_the_first_layer() {
        let layers: Vec<(f64, Vec<u32>, bool)> = (1..=5).map(|i| (0.2 * i as f64, vec![0], true)).collect();
        let mut to = ordering_from(&layers);
        to.mark_skirt_layers(0.3);
        assert!(to.layer_tools()[0].has_skirt);
    }

    #[test]
    fn get_flush_volumes_matrix_slices_per_nozzle() {
        let m: Vec<f64> = (0..8).map(f64::from).collect();
        assert_eq!(get_flush_volumes_matrix(&m, 0, 2), vec![0., 1., 2., 3.]);
        assert_eq!(get_flush_volumes_matrix(&m, 1, 2), vec![4., 5., 6., 7.]);
        // A single nozzle gets the whole matrix.
        assert_eq!(get_flush_volumes_matrix(&m, 0, 1), m);
    }

    #[test]
    fn get_other_layers_print_sequence_splits_the_flat_option() {
        // Two records of (first, last, filament, filament).
        let seq = vec![1, 5, 2, 1, 6, 9, 1, 2];
        let out = get_other_layers_print_sequence(2, &seq);
        assert_eq!(out.len(), 2);
        assert_eq!(out[0], ((1, 5), vec![2, 1]));
        assert_eq!(out[1], ((6, 9), vec![1, 2]));
        assert!(get_other_layers_print_sequence(0, &seq).is_empty());
    }
}
