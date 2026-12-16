//! The wipe-tower half of libslic3r/Print.{hpp,cpp} (OrcaSlicer v2.3.2):
//! `WipeTowerData`, `Print::has_wipe_tower`, `Print::_make_wipe_tower`,
//! `Print::has_tpu_filament`, `Print::get_filament_maps` and the tool-ordering
//! cache the `psWipeTower` step fills (`Print::m_tool_ordering`).
//!
//! `_make_wipe_tower` runs the [`ToolOrdering`] for the whole print, marks the
//! extrusions that absorb purge ([`LayerTools::mark_wiping_extrusions`]), plans
//! every tool change on the tower generator and generates the per-layer
//! [`ToolChangeResult`]s the exporter splices in. BBL printers use
//! [`crate::gcode::wipe_tower::WipeTower`], everything else
//! [`crate::gcode::wipe_tower2::WipeTower2`] (Print.cpp:3080).
//!
//! # Reachability
//!
//! `gcode::export::wipe_tower_integration` splices [`WipeTowerData`] into the
//! file (its contract is in [`crate::gcode::wipe_tower`]'s module doc), and the
//! pipeline sets [`Print::is_bbl_printer`] from `printer_model` as upstream's CLI
//! does (OrcaSlicer.cpp:5891-5904). Reachability rows `wipe_tower_bbl` and
//! `wipe_tower2_semm`; end-to-end oracle tests in `print::wipe_tower_tests`.
//!
//! # Not ported
//!
//! * `WipeTowerData::construct_mesh`'s triangle meshes (preview only). The 2D
//!   `bottom` footprint it also computes is kept as
//!   [`WipeTowerData::bottom`] because `Print.cpp:997` reads it.
//! * `FakeWipeTower` (the conflict checker's and the GUI's stand-in extrusions).
//! * `set_geometric_unprintable_filaments` / `detect_extruder_geometric_unprintables`
//!   run at the start of `psWipeTower`: they feed the dual-nozzle filament
//!   grouping only.

use std::collections::BTreeSet;

use crate::bounding_box::BoundingBoxf;
use crate::clipper_utils::offset;
use crate::gcode::tool_ordering::{get_flush_volumes_matrix, LayerTools, ToolOrdering};
use crate::gcode::wipe_tower::{ToolChangeResult, WipeTower};
use crate::gcode::wipe_tower2::WipeTower2;
use crate::geometry::deg2rad;
use crate::layer::SupportLayer;
use crate::libslic3r::{scale_, scaling_factor, CoordT, SlicingError, EPSILON, PI};
use crate::multipoint::MultiPoint;
use crate::point::{Point, Points, Vec2d, Vec2f};
use crate::polygon::Polygon;
use crate::print_config::{PrintConfig, PrintSequence, TimelapseType, WipeTowerWallType};

use super::Print;

/// `struct WipeTowerData` (Print.hpp:738-784): what `_make_wipe_tower` caches
/// for the G-code generator.
#[derive(Debug, Clone, Default)]
pub struct WipeTowerData {
    /// Tool changes that prime the extruders before the print (the Prusa-style
    /// generator only; empty for BBL printers, where upstream leaves the
    /// pointer null).
    pub priming: Vec<ToolChangeResult>,
    /// One inner vector per wipe tower layer.
    pub tool_changes: Vec<Vec<ToolChangeResult>>,
    /// Unloads the last filament over the tower (`tool_change(-1)`).
    pub final_purge: Option<ToolChangeResult>,
    /// mm of filament extruded on the tower, per filament.
    pub used_filament: Vec<f32>,
    /// `-1` until a tower was generated.
    pub number_of_toolchanges: i32,
    /// Depth of the wipe tower.
    pub depth: f32,
    /// `(print_z, depth)` per layer (Prusa-style generator only).
    pub z_and_depth_pairs: Vec<(f32, f32)>,
    pub brim_width: f32,
    /// Tower height (Prusa-style generator only).
    pub height: f32,
    /// Bounding box of the first layer, brim included (BBL generator only).
    pub bbx: BoundingBoxf,
    pub rib_offset: Vec2f,
    /// `wipe_tower_mesh_data->bottom`: the tower's footprint (tower-local,
    /// scaled). `None` until `construct_mesh` ran.
    pub bottom: Option<Polygon>,
}

impl WipeTowerData {
    /// `WipeTowerData::clear()`. Quirk preserved: `bbx`, `rib_offset`, `height`
    /// and `z_and_depth_pairs` survive a clear upstream.
    pub fn clear(&mut self) {
        self.priming.clear();
        self.tool_changes.clear();
        self.final_purge = None;
        self.used_filament.clear();
        self.number_of_toolchanges = -1;
        self.depth = 0.0;
        self.brim_width = 0.0;
        self.bottom = None;
    }

    pub fn new() -> Self {
        let mut out = Self::default();
        out.clear();
        out
    }

    /// `WipeTowerData::construct_mesh(...)`, the footprint part only.
    #[allow(clippy::too_many_arguments)]
    pub fn construct_mesh(
        &mut self,
        width: f32,
        depth: f32,
        height: f32,
        brim_width: f32,
        is_rib_wipe_tower: bool,
        rib_width: f32,
        rib_length: f32,
        fillet_wall: bool,
    ) {
        self.bottom = Some(Polygon::new());
        let eps = EPSILON as f32;
        if width < eps || depth < eps || height < eps {
            return;
        }
        let scaled_f = |v: Vec2f| -> Point {
            let sf = scaling_factor() as f32;
            Point::new((v.x / sf) as CoordT, (v.y / sf) as CoordT)
        };
        if !is_rib_wipe_tower {
            // Quirk preserved: the second and fourth corners are not offset by
            // the brim on both axes.
            self.bottom = Some(Polygon::from_points(vec![
                scaled_f(Vec2f::new(-brim_width, -brim_width)),
                scaled_f(Vec2f::new(width + brim_width, 0.0)),
                scaled_f(Vec2f::new(width + brim_width, depth + brim_width)),
                scaled_f(Vec2f::new(0.0, depth)),
            ]));
        } else {
            let mut bottom = WipeTower::rib_section(width, depth, rib_length, rib_width, fillet_wall);
            let brim_bottom = offset(&bottom, (brim_width / scaling_factor() as f32) as CoordT as f32);
            if let Some(first) = brim_bottom.into_iter().next() {
                bottom = first;
            }
            bottom.translate(scaled_f(Vec2f::new(self.rib_offset.x, self.rib_offset.y)));
            self.bottom = Some(bottom);
        }
    }

    /// The flush volume the exporter's `flush_length_*` placeholders purge per
    /// incoming filament, summed over every tool change (mm^3).
    ///
    /// Not an upstream function. On a BBL printer the purge happens inside
    /// `change_filament_gcode` (off the tower), driven by each result's
    /// `purge_volume`; this is the Print-side view of that quantity, for the
    /// quoting engine, until the exporter emits it.
    pub fn purge_volume_per_filament(&self, filaments: usize) -> Vec<f32> {
        let mut out = vec![0.0f32; filaments];
        for layer in &self.tool_changes {
            for tcr in layer {
                if tcr.is_tool_change && tcr.new_tool >= 0 && (tcr.new_tool as usize) < filaments {
                    out[tcr.new_tool as usize] += tcr.purge_volume;
                }
            }
        }
        out
    }

    /// mm of filament each filament flushes *off* the tower on a BBL printer,
    /// summed over every tool change into it: [`bbl_purge_length`] per result.
    /// Together with [`WipeTowerData::used_filament`] (what goes onto the
    /// tower) this is the multi-material filament a quote has to add.
    pub fn bbl_purge_length_per_filament(&self, config: &PrintConfig) -> Vec<f32> {
        let filaments = config.filament_colour().len();
        let mut out = vec![0.0f32; filaments];
        for layer in &self.tool_changes {
            for tcr in layer {
                if tcr.is_tool_change && tcr.new_tool >= 0 && (tcr.new_tool as usize) < filaments {
                    out[tcr.new_tool as usize] += bbl_purge_length(tcr, config);
                }
            }
        }
        out
    }
}

/// `g_min_purge_volume` (GCode.cpp:89): the smallest flush a BBL tool change
/// performs, mm^3.
pub const G_MIN_PURGE_VOLUME: f32 = 100.0;

/// The `flush_length` (mm of filament) `WipeTowerIntegration::append_tcr` hands
/// to `change_filament_gcode` for one BBL tool change (GCode.cpp:846-848):
/// `purge_volume`, raised to [`G_MIN_PURGE_VOLUME`] unless it is zero, over the
/// incoming filament's cross-section. The exporter splits it into
/// `flush_length_1..4`; the printer extrudes all of it into the purge chute.
///
/// The exporter's `append_tcr` computes the same length inline, as upstream
/// does; this is the standalone form the per-filament statistics use.
pub fn bbl_purge_length(tcr: &ToolChangeResult, config: &PrintConfig) -> f32 {
    let purge_volume = if (tcr.purge_volume as f64) < EPSILON {
        0.0
    } else {
        tcr.purge_volume.max(G_MIN_PURGE_VOLUME)
    };
    let new_filament_id = tcr.new_tool.max(0) as usize;
    // `float((M_PI / 4.f) * pow(filament_diameter.get_at(new_filament_id), 2))`.
    let filament_area = ((PI / 4.0) * get_at_f64(config.filament_diameter(), new_filament_id).powi(2)) as f32;
    purge_volume / filament_area
}

impl Print {
    /// `Print::wipe_tower_data()`.
    pub fn wipe_tower_data(&self) -> &WipeTowerData {
        &self.wipe_tower_data
    }

    /// `Print::tool_ordering()` (also `get_tool_ordering()`: upstream's
    /// `WipeTowerData::tool_ordering` is a reference to this same object).
    pub fn tool_ordering(&self) -> &ToolOrdering {
        &self.tool_ordering
    }

    /// `PrintBase::get_plate_index()` (PrintBase.hpp:517): which plate of the
    /// project is being sliced.
    ///
    /// The index is what `wipe_tower_x` / `wipe_tower_y` and the thumbnail and
    /// timelapse G-code are read at, and the per-plate config vectors the
    /// `; CONFIG_BLOCK` echoes are indexed with (`GCode.cpp:5433`). Upstream
    /// stores it signed and initialises it to 0; a negative value never reaches
    /// a slice (`PartPlate::set_index` only ever passes a plate's own 0-based
    /// index), so it is clamped here rather than wrapping to a huge `usize`.
    pub fn get_plate_index(&self) -> usize {
        self.plate_index.max(0) as usize
    }

    /// `PrintBase::set_plate_index()` (PrintBase.hpp:518).
    ///
    /// Upstream has two members for the same number and keeps them in step:
    /// `PartPlate::set_index` assigns the plate's index to both the plate and
    /// its `Print` (PartPlate.cpp:2186-2192), and selecting a plate — in the
    /// GUI (PartPlate.cpp:4634) or in the headless CLI's per-plate slice loop
    /// (OrcaSlicer.cpp:5597) — assigns the same index to
    /// `Model::curr_plate_index`, which is what `Print::extruders()` reads the
    /// plate's custom G-code at (Print.cpp:522). Both are set here so a caller
    /// cannot leave them disagreeing.
    pub fn set_plate_index(&mut self, index: i32) {
        self.plate_index = index;
        self.model.curr_plate_index = index;
    }

    /// `Print::enable_timelapse_print()`.
    pub fn enable_timelapse_print(&self) -> bool {
        self.config.timelapse_type() == TimelapseType::Smooth
    }

    /// `Print::has_wipe_tower()` (Print.cpp:2973-2985).
    pub fn has_wipe_tower(&self) -> bool {
        if self.config.enable_prime_tower() {
            if self.config.enable_wrapping_detection() && self.config.wrapping_exclude_area().len() > 2 {
                return true;
            }
            if self.enable_timelapse_print() {
                return true;
            }
            return !self.config.spiral_mode() && self.config.filament_diameter().len() > 1;
        }
        false
    }

    /// `Print::get_filament_maps()`: 1 based nozzle per filament.
    pub fn get_filament_maps(&self) -> Vec<i32> {
        self.config.filament_map().to_vec()
    }

    /// `Print::has_tpu_filament()`.
    pub fn has_tpu_filament(&self) -> bool {
        self.tool_ordering.all_extruders().iter().any(|&filament_id| {
            let types = self.config.filament_type();
            types
                .get(filament_id as usize)
                .or_else(|| types.first())
                .is_some_and(|t| t == "TPU")
        })
    }

    /// The `psWipeTower` step body of `Print::process` (Print.cpp:2212-2240),
    /// without the geometric-unprintable detection (see the module doc).
    pub(crate) fn process_wipe_tower_step(&mut self) -> Result<(), SlicingError> {
        self.wipe_tower_data.clear();
        self.tool_ordering.clear();
        if self.has_wipe_tower() {
            self.make_wipe_tower()?;
        } else if self.config.print_sequence() != PrintSequence::ByObject {
            // Initialize the tool ordering, so it can be used by the G-code
            // generator for planning tool changes and filament switches.
            let mut to = ToolOrdering::from_print(self, None, false, None);
            to.sort_and_build_data(self, None, false);
            self.tool_ordering = to;
            if self.tool_ordering.is_empty() || self.tool_ordering.last_extruder().is_none() {
                return Err(SlicingError::slicing(
                    "The print is empty. The model is not printable with current print settings.",
                ));
            }
        }
        Ok(())
    }

    /// `Print::_make_wipe_tower()` (Print.cpp:3074-3360).
    fn make_wipe_tower(&mut self) -> Result<(), SlicingError> {
        self.wipe_tower_data.clear();

        // BBS
        let number_of_extruders = self.config.filament_colour().len();

        // `d58d9be07`: the generator is chosen by `wipe_tower_type`, not by
        // the vendor. `Type1` is the BBL `WipeTower`, `Type2` the Prusa-style
        // `WipeTower2`, and a BBL machine is pinned to `Type1` whatever the
        // option says.
        let use_wipe_tower2 = self.wipe_tower_type() == crate::print_config::WipeTowerType::Type2;
        // Let the ToolOrdering know there will be initial priming extrusions.
        let mut to = ToolOrdering::from_print(self, None, use_wipe_tower2, None);
        to.sort_and_build_data(self, None, use_wipe_tower2);
        self.tool_ordering = to;

        if !self.tool_ordering.has_wipe_tower() {
            // Don't generate any wipe tower.
            return Ok(());
        }

        // Layers marked has_wipe_tower that print neither object nor support
        // (above the raft, below the object) become support layers of the
        // first object, so they get printed.
        self.insert_wipe_tower_only_support_layers();
        self.throw_if_canceled()?;

        if !use_wipe_tower2 {
            self.make_bbl_wipe_tower(number_of_extruders);
        } else {
            self.make_wipe_tower2(number_of_extruders);
        }
        Ok(())
    }

    /// The support-layer insertion block of `_make_wipe_tower` (Print.cpp:3089-3121).
    fn insert_wipe_tower_only_support_layers(&mut self) {
        let lts = self.tool_ordering.layer_tools();
        let idx_end = lts.len();
        let Some(idx_begin) = lts
            .iter()
            .position(|lt| lt.has_wipe_tower && !lt.has_object && !lt.has_support)
        else {
            return;
        };
        if self.objects.is_empty() {
            return;
        }
        let wipe_tower_new_layer_print_z_first = lts[idx_begin].print_z;
        let mut it_layer = {
            let sl = self.objects[0].support_layers();
            let mut i = 0;
            while i < sl.len() && sl[i].layer.print_z - EPSILON < wipe_tower_new_layer_print_z_first {
                i += 1;
            }
            i
        };
        for i in idx_begin..idx_end {
            let (print_z, height) = {
                let lts = self.tool_ordering.layer_tools();
                let lt = &lts[i];
                if !(lt.has_wipe_tower && !lt.has_object && !lt.has_support) {
                    break;
                }
                let height = lt.print_z - if i == 0 { 0.0 } else { lts[i - 1].print_z };
                (lt.print_z, height)
            };
            self.tool_ordering.layer_tools_mut()[i].has_support = true;
            // FIXME (upstream): the support layer id is -1, hoping it is unused.
            let layer = SupportLayer::new(usize::MAX, 0, height, print_z, print_z - 0.5 * height);
            self.objects[0].support_layers_mut().insert(it_layer, layer);
            it_layer += 1;
        }
    }

    /// The BBL branch of `_make_wipe_tower` (Print.cpp:3126-3257).
    fn make_bbl_wipe_tower(&mut self, number_of_extruders: usize) {
        let config = self.config.clone();
        let first_extruder = self.tool_ordering.first_extruder().unwrap_or(u32::MAX);
        let tower_height = if self.tool_ordering.is_empty() {
            0.0f32
        } else {
            self.tool_ordering.layer_tools().last().unwrap().print_z as f32
        };
        // In a BBL machine the tower only primes the extruder, so it uses one
        // global wipe volume.
        let mut wipe_tower = WipeTower::new(
            &config,
            self.get_plate_index(),
            self.origin,
            first_extruder as usize,
            tower_height,
            self.tool_ordering.all_extruders(),
        );
        wipe_tower.set_has_tpu_filament(self.has_tpu_filament());
        wipe_tower.set_filament_map(self.get_filament_maps());
        // The extruder & material properties.
        for i in 0..number_of_extruders {
            wipe_tower.set_extruder(i, &config);
        }

        let mut used_filament_ids: BTreeSet<i32> = BTreeSet::new();

        // Go through the wipe tower layers and determine the pairs of extruder
        // changes for each, so the tower can plan its layout.
        {
            let nozzle_nums = config.nozzle_diameter().len();
            let mut multi_extruder_flush: Vec<Vec<Vec<f32>>> = Vec::with_capacity(nozzle_nums);
            for nozzle_id in 0..nozzle_nums {
                let flush_matrix: Vec<f32> =
                    get_flush_volumes_matrix(config.flush_volumes_matrix(), nozzle_id, nozzle_nums)
                        .iter()
                        .map(|&v| v as f32)
                        .collect();
                let mut wipe_volumes: Vec<Vec<f32>> = Vec::with_capacity(number_of_extruders);
                for i in 0..number_of_extruders {
                    let from = i * number_of_extruders;
                    let to = (i + 1) * number_of_extruders;
                    wipe_volumes.push(if to <= flush_matrix.len() {
                        flush_matrix[from..to].to_vec()
                    } else {
                        vec![0.0; number_of_extruders]
                    });
                }
                multi_extruder_flush.push(wipe_volumes);
            }

            let filament_maps = self.get_filament_maps();
            let filament_map_at = |f: u32| -> i32 { filament_maps.get(f as usize).copied().unwrap_or(1) };

            let mut nozzle_cur_filament_ids: Vec<u32> = vec![u32::MAX; nozzle_nums.max(1)];
            let mut current_filament_id = first_extruder;
            let cur_nozzle_id = (filament_map_at(current_filament_id) - 1).max(0) as usize;
            if cur_nozzle_id < nozzle_cur_filament_ids.len() {
                nozzle_cur_filament_ids[cur_nozzle_id] = current_filament_id;
            }

            let mut layer_tools: Vec<LayerTools> = std::mem::take(self.tool_ordering.layer_tools_mut());
            let n_layers = layer_tools.len();
            for li in 0..n_layers {
                if !layer_tools[li].has_wipe_tower {
                    continue;
                }
                let print_z = layer_tools[li].print_z as f32;
                let wt_layer_height = layer_tools[li].wipe_tower_layer_height as f32;
                wipe_tower.plan_toolchange(
                    print_z,
                    wt_layer_height,
                    current_filament_id as usize,
                    current_filament_id as usize,
                    0.0,
                    0.0,
                );

                used_filament_ids.extend(layer_tools[li].extruders.iter().map(|&e| e as i32));

                let extruders = layer_tools[li].extruders.clone();
                for filament_id in extruders {
                    if filament_id == current_filament_id {
                        continue;
                    }

                    let nozzle_id = (filament_map_at(filament_id) - 1).max(0) as usize;
                    let pre_filament_id = nozzle_cur_filament_ids[nozzle_id];

                    let mut volume_to_purge = 0.0f32;
                    if pre_filament_id != u32::MAX && pre_filament_id != filament_id {
                        volume_to_purge =
                            multi_extruder_flush[nozzle_id][pre_filament_id as usize][filament_id as usize];
                        // `float *= double`.
                        volume_to_purge = (volume_to_purge as f64
                            * get_at_f64(config.flush_multiplier(), nozzle_id))
                            as f32;
                        volume_to_purge = layer_tools[li].mark_wiping_extrusions(
                            self,
                            current_filament_id,
                            filament_id,
                            volume_to_purge,
                        );
                    }

                    // During the filament change the extruder pushes an extra
                    // grab_length for detection, so the purge can shrink by it.
                    // `(diameter/2)^2*PI = 2.4`.
                    let grab_purge_volume = (get_at_f64(config.grab_length(), nozzle_id) * 2.4) as f32;
                    volume_to_purge = 0.0f32.max(volume_to_purge - grab_purge_volume);

                    wipe_tower.plan_toolchange(
                        print_z,
                        wt_layer_height,
                        current_filament_id as usize,
                        filament_id as usize,
                        config.prime_volume() as f32,
                        volume_to_purge,
                    );
                    current_filament_id = filament_id;
                    nozzle_cur_filament_ids[nozzle_id] = filament_id;
                }
                layer_tools[li].ensure_perimeters_infills_order(self);

                // With timelapse (or wrapping detection) every layer is sliced.
                if config.enable_wrapping_detection() || self.enable_timelapse_print() {
                    if layer_tools[li].wipe_tower_partitions == 0 {
                        wipe_tower.set_last_layer_extruder_fill(false);
                    }
                    continue;
                }

                if li + 1 == n_layers || layer_tools[li + 1].wipe_tower_partitions == 0 {
                    break;
                }
            }
            *self.tool_ordering.layer_tools_mut() = layer_tools;
        }

        wipe_tower.set_used_filament_ids(used_filament_ids.into_iter().collect());

        let categories: Vec<i32> = config.filament_adhesiveness_category().to_vec();
        wipe_tower.set_filament_categories(categories);

        // Generate the wipe tower layers.
        let mut tool_changes: Vec<Vec<ToolChangeResult>> =
            Vec::with_capacity(self.tool_ordering.layer_tools().len());
        wipe_tower.generate_new(&mut tool_changes);
        self.wipe_tower_data.tool_changes = tool_changes;
        self.wipe_tower_data.depth = wipe_tower.get_depth();
        self.wipe_tower_data.brim_width = wipe_tower.get_brim_width();
        self.wipe_tower_data.bbx = wipe_tower.get_bbx();
        self.wipe_tower_data.rib_offset = wipe_tower.get_rib_offset();

        // Unload the current filament over the purge tower.
        let layer_height = self.objects[0].config().layer_height();
        let back = self.tool_ordering.layer_tools().last().unwrap();
        if back.wipe_tower_partitions > 0 {
            // The wipe tower goes up to the last layer of the print.
            if wipe_tower.layer_finished() {
                // No space left on the top layer for the final purge: lift Z.
                wipe_tower.set_layer(
                    (back.print_z + layer_height) as f32,
                    layer_height as f32,
                    0,
                    false,
                    true,
                );
            }
        } else {
            // The tower does not reach the last print layer: purge there.
            wipe_tower.set_layer(back.print_z as f32, layer_height as f32, 0, false, true);
        }
        self.wipe_tower_data.final_purge = Some(wipe_tower.final_purge());

        self.wipe_tower_data.used_filament = wipe_tower.get_used_filament();
        self.wipe_tower_data.number_of_toolchanges = wipe_tower.get_number_of_toolchanges();
        let is_rib = config.wipe_tower_wall_type() == WipeTowerWallType::Rib;
        self.wipe_tower_data.construct_mesh(
            wipe_tower.width(),
            wipe_tower.get_depth(),
            wipe_tower.get_height(),
            wipe_tower.get_brim_width(),
            is_rib,
            wipe_tower.get_rib_width(),
            wipe_tower.get_rib_length(),
            config.wipe_tower_fillet_wall(),
        );
    }

    /// The Prusa-style branch of `_make_wipe_tower` (Print.cpp:3258-3359).
    fn make_wipe_tower2(&mut self, number_of_extruders: usize) {
        let config = self.config.clone();
        // The wiping matrix, as floats, split per extruder pair.
        let flush_matrix: Vec<f32> = config.flush_volumes_matrix().iter().map(|&v| v as f32).collect();
        let mut wipe_volumes: Vec<Vec<f32>> = Vec::with_capacity(number_of_extruders);
        for i in 0..number_of_extruders {
            let from = i * number_of_extruders;
            let to = (i + 1) * number_of_extruders;
            wipe_volumes.push(if to <= flush_matrix.len() {
                flush_matrix[from..to].to_vec()
            } else {
                vec![0.0; number_of_extruders]
            });
        }

        // Orca: every non-zero wipe volume becomes `prime_volume` unless the
        // purge goes into the prime tower of a single-extruder MM printer.
        if (!config.purge_in_prime_tower() || !config.single_extruder_multi_material())
            && self.wipe_tower_type() == crate::print_config::WipeTowerType::Type2
        {
            for row in wipe_volumes.iter_mut() {
                for v in row.iter_mut() {
                    if *v > 0.0 {
                        *v = config.prime_volume() as f32;
                    }
                }
            }
        }

        let first_extruder = self.tool_ordering.first_extruder().unwrap_or(0) as usize;
        let mut wipe_tower = WipeTower2::new(
            &config,
            &self.default_region_config,
            self.get_plate_index(),
            self.origin,
            wipe_volumes.clone(),
            first_extruder,
        );

        for i in 0..number_of_extruders {
            wipe_tower.set_extruder(i, &config);
        }

        let all_extruders: Vec<u32> = self.tool_ordering.all_extruders().to_vec();
        self.wipe_tower_data.priming =
            wipe_tower.prime(self.skirt_first_layer_height() as f32, &all_extruders, false);

        // Go through the wipe tower layers and determine the pairs of extruder
        // changes for each, so the tower can plan its layout.
        {
            let last_of_all = all_extruders.last().copied().unwrap_or(0);
            let mut current_extruder_id = last_of_all;
            let mut layer_tools: Vec<LayerTools> = std::mem::take(self.tool_ordering.layer_tools_mut());
            let n_layers = layer_tools.len();
            for li in 0..n_layers {
                if !layer_tools[li].has_wipe_tower {
                    continue;
                }
                let first_layer = li == 0;
                let print_z = layer_tools[li].print_z as f32;
                let wt_layer_height = layer_tools[li].wipe_tower_layer_height as f32;
                // `plan_toolchange(z, h, current, current, false)`: the `false`
                // lands on the `float wipe_volume` parameter.
                wipe_tower.plan_toolchange(
                    print_z,
                    wt_layer_height,
                    current_extruder_id as usize,
                    current_extruder_id as usize,
                    0.0,
                );
                let extruders = layer_tools[li].extruders.clone();
                for extruder_id in extruders {
                    if (first_layer && extruder_id == last_of_all) || extruder_id != current_extruder_id {
                        let mut volume_to_wipe = config.prime_volume() as f32;
                        if config.purge_in_prime_tower() && config.single_extruder_multi_material() {
                            // The total volume to wipe after this tool change.
                            volume_to_wipe = wipe_volumes[current_extruder_id as usize][extruder_id as usize];
                            volume_to_wipe =
                                (volume_to_wipe as f64 * get_at_f64(config.flush_multiplier(), 0)) as f32;
                            // Not all of it can go into infill.
                            let minimal = get_at_f64(
                                config.filament_minimal_purge_on_wipe_tower(),
                                extruder_id as usize,
                            ) as f32;
                            volume_to_wipe -= minimal;

                            // Try to assign some infills/objects for the wiping.
                            volume_to_wipe = layer_tools[li].mark_wiping_extrusions(
                                self,
                                current_extruder_id,
                                extruder_id,
                                volume_to_wipe,
                            );

                            // Add back the minimal amount to force on the tower.
                            volume_to_wipe += minimal;
                        }

                        // Request a tool change with at least this purge.
                        wipe_tower.plan_toolchange(
                            print_z,
                            wt_layer_height,
                            current_extruder_id as usize,
                            extruder_id as usize,
                            volume_to_wipe,
                        );
                        current_extruder_id = extruder_id;
                    }
                }
                layer_tools[li].ensure_perimeters_infills_order(self);
                if li + 1 == n_layers || layer_tools[li + 1].wipe_tower_partitions == 0 {
                    break;
                }
            }
            *self.tool_ordering.layer_tools_mut() = layer_tools;
        }

        // Generate the wipe tower layers.
        let mut tool_changes: Vec<Vec<ToolChangeResult>> =
            Vec::with_capacity(self.tool_ordering.layer_tools().len());
        wipe_tower.generate(&mut tool_changes);
        self.wipe_tower_data.tool_changes = tool_changes;
        self.wipe_tower_data.depth = wipe_tower.get_depth();
        self.wipe_tower_data.z_and_depth_pairs = wipe_tower.get_z_and_depth_pairs();
        self.wipe_tower_data.brim_width = wipe_tower.get_brim_width();
        self.wipe_tower_data.height = wipe_tower.get_wipe_tower_height();

        // Unload the current filament over the purge tower.
        let layer_height = self.objects[0].config().layer_height();
        let back = self.tool_ordering.layer_tools().last().unwrap();
        if back.wipe_tower_partitions > 0 {
            // The wipe tower goes up to the last layer of the print.
            if wipe_tower.layer_finished() {
                // No space left on the top layer for the final purge: lift Z.
                wipe_tower.set_layer(
                    (back.print_z + layer_height) as f32,
                    layer_height as f32,
                    0,
                    false,
                    true,
                );
            }
        } else {
            // The tower does not reach the last print layer: purge there.
            wipe_tower.set_layer(back.print_z as f32, layer_height as f32, 0, false, true);
        }
        self.wipe_tower_data.final_purge = Some(wipe_tower.tool_change(None));

        self.wipe_tower_data.used_filament = wipe_tower.get_used_filament();
        self.wipe_tower_data.number_of_toolchanges = wipe_tower.get_number_of_toolchanges();
        // `m_fake_wipe_tower.set_fake_extrusion_data(...)`: not ported (see the
        // module doc).
    }

    /// `Print::first_layer_wipe_tower_corners(check_wipe_tower_existance)`
    /// (Print.cpp:2672-2703): the tower's first-layer footprint plus its
    /// stabilisation cone, in scaled plate coordinates, for the skirt and the
    /// first-layer convex hull.
    pub fn first_layer_wipe_tower_corners(&self, check_wipe_tower_existance: bool) -> Points {
        let mut corners = Points::new();
        if check_wipe_tower_existance
            && (!self.has_wipe_tower() || self.wipe_tower_data.tool_changes.is_empty())
        {
            return corners;
        }
        let wtd = &self.wipe_tower_data;
        let width = wtd.bbx.max.x - wtd.bbx.min.x;
        let depth = wtd.bbx.max.y - wtd.bbx.min.y;
        let pt0 = Vec2d::new(
            wtd.bbx.min.x + wtd.rib_offset.x as f64,
            wtd.bbx.min.y + wtd.rib_offset.y as f64,
        );

        // First the corners.
        let mut pts: Vec<Vec2d> = vec![
            pt0,
            Vec2d::new(pt0.x + width, pt0.y),
            Vec2d::new(pt0.x + width, pt0.y + depth),
            Vec2d::new(pt0.x, pt0.y + depth),
        ];

        // Now the stabilization cone.
        let center = (pts[0] + pts[2]) / 2.0;
        let (cone_r, cone_x_scale) = WipeTower2::get_wipe_tower_cone_base(
            self.config.prime_tower_width(),
            wtd.height as f64,
            wtd.depth as f64,
            self.config.wipe_tower_cone_angle(),
        );
        let r = cone_r + wtd.brim_width as f64;
        let mut alpha = 0.0f64;
        while alpha < 2.0 * PI {
            pts.push(center + Vec2d::new(alpha.cos() / cone_x_scale, alpha.sin()) * r);
            alpha += PI / 20.0;
        }

        let angle = deg2rad(self.config.wipe_tower_rotation_angle());
        let (s, c) = (angle.sin(), angle.cos());
        let plate = self.get_plate_index();
        for pt in &pts {
            let rotated = Vec2d::new(c * pt.x - s * pt.y, s * pt.x + c * pt.y);
            // Orca: offset the wipe tower to the plate origin.
            let x = rotated.x + (get_at_f64(self.config.wipe_tower_x(), plate) + self.origin.x);
            let y = rotated.y + (get_at_f64(self.config.wipe_tower_y(), plate) + self.origin.y);
            corners.push(Point::from_f64(scale_(x), scale_(y)));
        }
        corners
    }
}

/// `ConfigOptionFloats::get_at(i)`.
fn get_at_f64(values: &[f64], i: usize) -> f64 {
    values.get(i).or_else(|| values.first()).copied().unwrap_or(0.0)
}
