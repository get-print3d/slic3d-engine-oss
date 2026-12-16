//! Port of libslic3r/Support/TreeSupportCommon.hpp (OrcaSlicer v2.3.2).
//!
//! Upstream header:
//!
//! > Tree supports by Thomas Rahm, loosely based on Tree Supports by CuraEngine.
//! > Original source of Thomas Rahm's tree supports:
//! > <https://github.com/ThomasRahm/CuraEngine>
//! > Original CuraEngine copyright: Copyright (c) 2021 Ultimaker B.V.
//! > CuraEngine is released under the terms of the AGPLv3 or higher.
//!
//! This module carries the settings bundles ([`TreeSupportMeshGroupSettings`],
//! [`TreeSupportSettings`]), the layer-Z helpers and the [`InterfacePlacer`] that
//! the tree generators share.
//!
//! # Not ported
//!
//! * `tree_supports_show_error` — a `printf` / `MessageBoxA` debugging aid.
//! * The `#if 0` blocks (`getActualZ` / `setActualZ`, the interface-preference
//!   string map, the perimeter-generator half of `operator==`).

use crate::libslic3r::{scale_, scaled, sqr, CoordF, CoordT, EPSILON};
use crate::polygon::Polygons;
use crate::print_config::{
    PrintConfig, PrintObjectConfig, SupportMaterialInterfacePattern, SupportMaterialPattern,
};
use crate::slicing::SlicingParameters;

use super::support_layer::{
    SupportGeneratorLayer, SupportGeneratorLayerId, SupportGeneratorLayerStorage, SupportGeneratorLayerType,
};
use super::support_parameters::SupportParameters;

/// `SUPPORT_TREE_CIRCLE_RESOLUTION`: the number of vertices in each circle.
pub const SUPPORT_TREE_CIRCLE_RESOLUTION: usize = 25;

/// `LayerIndex` (`int` upstream, so negative sentinels are meaningful).
pub type LayerIndex = i32;

/// `enum class InterfacePreference`: how an interface area and a support area
/// interact where they overlap.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InterfacePreference {
    InterfaceAreaOverwritesSupport,
    SupportAreaOverwritesInterface,
    InterfaceLinesOverwriteSupport,
    SupportLinesOverwriteInterface,
    Nothing,
}

/// `static constexpr const bool polygons_strictly_simple = false;`
pub const POLYGONS_STRICTLY_SIMPLE: bool = false;

/// `tiny_area_threshold()`.
#[inline]
pub fn tiny_area_threshold() -> f64 {
    sqr(scale_(0.001))
}

/// `enum class LineStatus`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LineStatus {
    Invalid,
    ToModel,
    ToModelGracious,
    ToModelGraciousSafe,
    ToBp,
    ToBpSafe,
}

// ---------------------------------------------------------------------------
// TreeSupportMeshGroupSettings
// ---------------------------------------------------------------------------

/// `struct TreeSupportMeshGroupSettings`.
///
/// The default values below are upstream's member initializers; the
/// [`TreeSupportMeshGroupSettings::from_config`] constructor overwrites the ones
/// that are derived from the print configuration.
#[derive(Debug, Clone, PartialEq)]
pub struct TreeSupportMeshGroupSettings {
    // Print parameters, not support specific.
    pub layer_height: CoordT,
    /// Maximum Deviation (`meshfix_maximum_deviation`).
    pub resolution: CoordT,
    /// Minimum Feature Size (aka minimum line width) — Arachne specific.
    pub min_feature_size: CoordT,

    // General support parameters.
    /// Support Overhang Angle: the minimum angle of overhangs for which support
    /// is added. 0 supports all overhangs, 90 provides no support.
    pub support_angle: f64,
    /// Width of a single support structure line.
    pub support_line_width: CoordT,
    /// Width of a single support roof line.
    pub support_roof_line_width: CoordT,
    /// Enable Support Floor (bottom interfaces).
    pub support_bottom_enable: bool,
    /// Support Floor Thickness.
    pub support_bottom_height: CoordT,
    pub support_material_buildplate_only: bool,
    /// Distance of the support structure from the print in X/Y.
    pub support_xy_distance: CoordT,
    pub support_xy_distance_1st_layer: CoordT,
    /// Distance of the support structure from the overhang in X/Y.
    pub support_xy_distance_overhang: CoordT,
    /// Distance from the top of the support to the print.
    pub support_top_distance: CoordT,
    /// Distance from the print to the bottom of the support.
    pub support_bottom_distance: CoordT,
    /// Upstream FIXME, preserved: likely not needed, an optimization for the
    /// clipping of the interface layers.
    pub support_interface_skip_height: CoordT,
    pub support_roof_enable: bool,
    pub support_roof_layers: CoordT,
    pub support_floor_enable: bool,
    pub support_floor_layers: CoordT,
    /// Minimum area size for the roofs of the support.
    pub minimum_roof_area: f64,
    pub support_roof_angles: Vec<f64>,
    pub support_roof_pattern: SupportMaterialInterfacePattern,
    pub support_pattern: SupportMaterialPattern,
    /// Distance between the printed support structure lines.
    pub support_line_spacing: CoordT,
    /// Amount of offset applied to the floors of the support.
    pub support_bottom_offset: CoordT,
    /// The number of walls with which to surround the support infill.
    pub support_wall_count: i32,
    /// Distance between the printed support roof lines.
    pub support_roof_line_distance: CoordT,
    /// Minimum area size for support polygons.
    pub minimum_support_area: CoordT,
    /// Minimum area size for the floors of the support.
    pub minimum_bottom_area: CoordT,
    /// Amount of offset applied to all the support polygons in each layer.
    pub support_offset: CoordT,

    // Parameters of the Cura tree supports implementation.
    /// Tree Support Maximum Branch Angle.
    pub support_tree_angle: f64,
    /// Tree Support Branch Diameter Angle.
    pub support_tree_branch_diameter_angle: f64,
    /// Tree Support Branch Distance.
    pub support_tree_branch_distance: CoordT,
    /// Tree Support Branch Diameter.
    pub support_tree_branch_diameter: CoordT,

    // Parameters new to Thomas Rahm's tree supports implementation.
    /// Tree Support Preferred Branch Angle.
    pub support_tree_angle_slow: f64,
    /// Tree Support Diameter Increase To Model.
    pub support_tree_max_diameter_increase_by_merges_when_support_to_model: CoordT,
    /// Tree Support Minimum Height To Model.
    pub support_tree_min_height_to_model: CoordT,
    /// Tree Support Initial Layer Diameter.
    pub support_tree_bp_diameter: CoordT,
    /// Tree Support Branch Density, in percent (5..35).
    pub support_tree_top_rate: f64,
    /// Tree Support Tip Diameter.
    pub support_tree_tip_diameter: CoordT,
}

impl Default for TreeSupportMeshGroupSettings {
    fn default() -> Self {
        Self {
            layer_height: scaled(0.15),
            resolution: scaled(0.025),
            min_feature_size: scaled(0.1),
            support_angle: 50. * std::f64::consts::PI / 180.,
            support_line_width: scaled(0.4),
            support_roof_line_width: scaled(0.4),
            support_bottom_enable: false,
            support_bottom_height: scaled(1.),
            support_material_buildplate_only: false,
            support_xy_distance: scaled(0.7),
            support_xy_distance_1st_layer: scaled(0.7),
            support_xy_distance_overhang: scaled(0.2),
            support_top_distance: scaled(0.1),
            support_bottom_distance: scaled(0.1),
            support_interface_skip_height: scaled(0.3),
            support_roof_enable: false,
            support_roof_layers: 2,
            support_floor_enable: false,
            support_floor_layers: 2,
            minimum_roof_area: scale_(scale_(1.)),
            support_roof_angles: Vec::new(),
            support_roof_pattern: SupportMaterialInterfacePattern::Auto,
            support_pattern: SupportMaterialPattern::Rectilinear,
            support_line_spacing: scaled(2.66 - 0.4),
            support_bottom_offset: 0,
            support_wall_count: 1,
            support_roof_line_distance: scaled(0.4),
            minimum_support_area: 0,
            minimum_bottom_area: scaled(1.0),
            support_offset: 0,
            support_tree_angle: 60. * std::f64::consts::PI / 180.,
            support_tree_branch_diameter_angle: 5. * std::f64::consts::PI / 180.,
            support_tree_branch_distance: scaled(1.),
            support_tree_branch_diameter: scaled(2.),
            support_tree_angle_slow: 50. * std::f64::consts::PI / 180.,
            support_tree_max_diameter_increase_by_merges_when_support_to_model: scaled(1.0),
            support_tree_min_height_to_model: scaled(1.0),
            support_tree_bp_diameter: scaled(7.5),
            support_tree_top_rate: 15.,
            support_tree_tip_diameter: scaled(0.4),
        }
    }
}

impl TreeSupportMeshGroupSettings {
    /// `TreeSupportMeshGroupSettings(const PrintObject&)`.
    ///
    /// `external_perimeter_width` is the maximum external perimeter width over
    /// all the printing regions at the default layer height; the caller computes
    /// it because there is no back-pointer to the `PrintObject` here.
    pub fn from_config(
        print_config: &PrintConfig,
        config: &PrintObjectConfig,
        slicing_params: &SlicingParameters,
        external_perimeter_width: CoordF,
    ) -> Self {
        let layer_height = scaled(config.layer_height());
        let support_line_width = super::support_parameters::support_material_flow(
            print_config,
            config,
            config.layer_height() as f32,
        )
        .map(|f| f.scaled_width() as CoordT)
        .unwrap_or(scaled(0.4));
        let support_roof_line_width = super::support_parameters::support_material_interface_flow(
            print_config,
            config,
            config.layer_height() as f32,
        )
        .map(|f| f.scaled_width() as CoordT)
        .unwrap_or(scaled(0.4));

        // Upstream FIXME, preserved: add `support_bottom_enable` /
        // `support_bottom_height` to `SlicingParameters` and reuse in both the
        // tree and the normal supports?
        let support_bottom_enable =
            config.support_interface_top_layers() > 0 && config.support_interface_bottom_layers() != 0;
        let support_bottom_height = if support_bottom_enable {
            (if config.support_interface_bottom_layers() > 0 {
                config.support_interface_bottom_layers()
            } else {
                config.support_interface_top_layers()
            }) as CoordT
                * layer_height
        } else {
            0
        };
        let support_xy_distance = scaled(config.support_object_xy_distance());

        Self {
            layer_height,
            resolution: scaled(print_config.resolution()),
            // Arachne feature.
            min_feature_size: scaled(config.min_feature_size()),
            // `+1` makes the threshold inclusive.
            support_angle: 0.5 * std::f64::consts::PI
                - ((config.support_threshold_angle() as f64 + 1.) * std::f64::consts::PI / 180.)
                    .clamp(0., 0.5 * std::f64::consts::PI),
            support_line_width,
            support_roof_line_width,
            support_bottom_enable,
            support_bottom_height,
            support_material_buildplate_only: config.support_on_build_plate_only(),
            support_xy_distance,
            support_xy_distance_1st_layer: scaled(config.support_object_first_layer_gap()),
            // Separation of the interfaces; it is likely smaller than
            // `support_xy_distance`.
            support_xy_distance_overhang: support_xy_distance.min(scaled(0.5 * external_perimeter_width)),
            support_top_distance: scaled(slicing_params.gap_support_object),
            support_bottom_distance: scaled(slicing_params.gap_object_support),
            support_roof_enable: config.support_interface_top_layers() > 0,
            support_roof_layers: config.support_interface_top_layers() as CoordT,
            support_floor_enable: config.support_interface_bottom_layers() > 0,
            support_floor_layers: config.support_interface_bottom_layers() as CoordT,
            support_roof_pattern: config.support_interface_pattern(),
            support_pattern: config.support_base_pattern(),
            support_line_spacing: scaled(config.support_base_pattern_spacing()),
            // At least 1 wall for the organic tree support.
            support_wall_count: config.tree_support_wall_count().max(1),
            support_roof_line_distance: scaled(config.support_interface_spacing()) + support_roof_line_width,
            support_tree_branch_distance: scaled(config.tree_support_branch_distance_organic()),
            support_tree_angle: (config.tree_support_branch_angle_organic() * std::f64::consts::PI / 180.)
                .clamp(0., 0.5 * std::f64::consts::PI - EPSILON),
            support_tree_branch_diameter: scaled(config.tree_support_branch_diameter_organic()),
            support_tree_branch_diameter_angle: (config.tree_support_branch_diameter_angle()
                * std::f64::consts::PI
                / 180.)
                .clamp(0., 0.5 * std::f64::consts::PI - EPSILON),
            support_tree_top_rate: config.tree_support_top_rate(),
            // Upstream leaves `support_tree_tip_diameter = support_line_width`
            // commented out in favour of the clamped config value.
            support_tree_tip_diameter: scaled(config.tree_support_tip_diameter())
                .clamp(0, scaled(config.tree_support_branch_diameter_organic())),
            support_tree_angle_slow: (config.tree_support_angle_slow() * std::f64::consts::PI / 180.).clamp(
                0.,
                (config.tree_support_branch_angle_organic() * std::f64::consts::PI / 180.)
                    .clamp(0., 0.5 * std::f64::consts::PI - EPSILON)
                    - EPSILON,
            ),
            ..Default::default()
        }
    }
}

/// `round_up_divide(dividend, divisor)`.
#[inline]
pub(crate) fn round_up_divide(dividend: CoordT, divisor: CoordT) -> usize {
    debug_assert!(divisor > 0);
    ((dividend + divisor - 1) / divisor).max(0) as usize
}

// ---------------------------------------------------------------------------
// TreeSupportSettings
// ---------------------------------------------------------------------------

/// `struct TreeSupportSettings`: the settings bundle the tree support code
/// carries around so that most functions do not need to know about meshes.
///
/// `TreeSupportSettings::soluble` is an `inline static bool` upstream, shared by
/// all instances; it is a plain field here (defaulting to `false`, as upstream)
/// because a mutable global would be neither thread safe nor testable.
#[derive(Debug, Clone, PartialEq)]
pub struct TreeSupportSettings {
    /// Upstream's `inline static bool soluble = false`.
    pub soluble: bool,
    /// Width of a single line of support.
    pub support_line_width: CoordT,
    /// Height of a single layer.
    pub layer_height: CoordT,
    /// Radius of a branch when it has left the tip.
    pub branch_radius: CoordT,
    /// Smallest allowed radius, required so that even at DTT 0 every circle is
    /// still printed.
    pub min_radius: CoordT,
    /// How far an influence area may move outward every layer, at most.
    pub maximum_move_distance: CoordT,
    /// How far every influence area moves outward every layer if possible.
    pub maximum_move_distance_slow: CoordT,
    /// Number of bottom layers; 0 if disabled.
    pub support_bottom_layers: usize,
    /// Number of effective-DTT increases required to reach the branch radius.
    pub tip_layers: usize,
    /// How much a branch radius increases with each layer.
    pub branch_radius_increase_per_layer: f64,
    /// How much a branch resting on the model may grow in radius by merging with
    /// branches that can reach the build plate.
    pub max_to_model_radius_increase: CoordT,
    /// If smaller (in layers) than this, all branches to model are deleted.
    pub min_dtt_to_model: usize,
    /// Increase the radius in the resulting drawn branches even if the avoidance
    /// does not allow it; it is cut later to still fit.
    pub increase_radius_until_radius: CoordT,
    /// The DTT at which `increase_radius_until_radius` is reached.
    pub increase_radius_until_layer: usize,
    /// True if the branches may connect to the model.
    pub support_rests_on_model: bool,
    /// How far the support should be from the model.
    pub xy_distance: CoordT,
    /// The minimum radius a tree trunk should expand to at the build plate.
    pub bp_radius: CoordT,
    /// The layer index at which an increase in radius may be required to reach
    /// `bp_radius`.
    pub layer_start_bp_radius: LayerIndex,
    /// How much the branch radius may increase per layer close to the print bed.
    pub bp_radius_increase_per_layer: f64,
    /// The minimum `xy_distance`. Only relevant when Z overrides XY.
    pub xy_min_distance: CoordT,
    /// Number of layers of distance required from the top of the support to the model.
    pub z_distance_top_layers: usize,
    /// Number of layers of distance required from the top of the model to the
    /// bottom of a support structure.
    pub z_distance_bottom_layers: usize,
    /// User specified angles for the support roof infill.
    pub support_roof_angles: Vec<f64>,
    pub roof_pattern: SupportMaterialInterfacePattern,
    pub support_pattern: SupportMaterialPattern,
    pub support_roof_line_width: CoordT,
    pub support_line_spacing: CoordT,
    pub support_bottom_offset: CoordT,
    pub support_wall_count: i32,
    /// Maximum allowed deviation when simplifying.
    pub resolution: CoordT,
    pub support_roof_line_distance: CoordT,
    pub interface_preference: InterfacePreference,
    /// The infill code wants a settings object; this one is correct for all the
    /// settings it uses.
    pub settings: TreeSupportMeshGroupSettings,
    pub min_feature_size: CoordT,
    /// Extra raft layers below the object (their print Z).
    pub raft_layers: Vec<CoordF>,
}

impl TreeSupportSettings {
    /// `TreeSupportSettings(mesh_group_settings, slicing_params)`.
    pub fn new(
        mesh_group_settings: &TreeSupportMeshGroupSettings,
        slicing_params: &SlicingParameters,
    ) -> Self {
        let support_line_width = mesh_group_settings.support_line_width;
        let layer_height = mesh_group_settings.layer_height;
        let branch_radius = mesh_group_settings.support_tree_branch_diameter / 2;
        // The actual radius is 50 microns larger, as the resulting branches are
        // increased by 50 microns to avoid rounding errors, effectively
        // increasing the xy distance.
        let min_radius = mesh_group_settings.support_tree_tip_diameter / 2;
        let maximum_move_distance = if mesh_group_settings.support_tree_angle < std::f64::consts::PI / 2. {
            (mesh_group_settings.support_tree_angle.tan() * layer_height as f64) as CoordT
        } else {
            CoordT::MAX
        };
        let maximum_move_distance_slow =
            if mesh_group_settings.support_tree_angle_slow < std::f64::consts::PI / 2. {
                (mesh_group_settings.support_tree_angle_slow.tan() * layer_height as f64) as CoordT
            } else {
                CoordT::MAX
            };
        let support_bottom_layers = if mesh_group_settings.support_bottom_enable {
            ((mesh_group_settings.support_bottom_height + layer_height / 2) / layer_height) as usize
        } else {
            0
        };
        // Ensure the lines always stack nicely even if the layer height is large.
        //
        // Upstream quirk, preserved: both operands of the `std::max` are integer
        // divisions of `coord_t`, so the result truncates twice.
        let tip_layers = (((branch_radius - min_radius) / (support_line_width / 3))
            .max(branch_radius / layer_height)) as usize;
        let branch_radius_increase_per_layer =
            mesh_group_settings.support_tree_branch_diameter_angle.tan() * layer_height as f64;
        let increase_radius_until_radius = mesh_group_settings.support_tree_branch_diameter / 2;
        let increase_radius_until_layer = if increase_radius_until_radius <= branch_radius {
            // Integer arithmetic upstream: `tip_layers * (increase_radius_until_radius / branch_radius)`.
            tip_layers * (increase_radius_until_radius / branch_radius).max(0) as usize
        } else {
            ((increase_radius_until_radius - branch_radius) as f64 / branch_radius_increase_per_layer)
                as usize
        };
        let mut xy_distance = mesh_group_settings.support_xy_distance;
        let mut xy_min_distance = mesh_group_settings
            .support_xy_distance
            .min(mesh_group_settings.support_xy_distance_overhang);
        let bp_radius = mesh_group_settings.support_tree_bp_diameter / 2;
        // Increase by half a line overlap, but not faster than a 40 degree angle
        // (0 degrees means zero increase in radius).
        let bp_radius_increase_per_layer =
            (0.7f64.tan() * layer_height as f64).min(0.5 * support_line_width as f64);

        let soluble = false;
        if soluble {
            // `safeOffsetInc` can only work in steps of `xy_min_distance` in the
            // worst case, so `xy_min_distance` has to be a bit larger than 0.
            xy_min_distance = xy_min_distance.max(scaled(0.1));
            xy_distance = xy_distance.max(xy_min_distance);
        }

        let layer_start_bp_radius =
            ((bp_radius - branch_radius) as f64 / bp_radius_increase_per_layer) as LayerIndex;

        // Upstream leaves the interface-preference string map and two other
        // choices commented out; this is the live assignment.
        let interface_preference = InterfacePreference::InterfaceAreaOverwritesSupport;

        let mut raft_layers: Vec<CoordF> = Vec::new();
        if slicing_params.raft_layers() > 0 {
            // Fill in `raft_layers` with the heights of the layers below the first
            // object layer.
            let mut z = slicing_params.first_print_layer_height;
            raft_layers.push(z);
            for _ in 1..slicing_params.base_raft_layers {
                z += slicing_params.base_raft_layer_height;
                raft_layers.push(z);
            }
            let mut i = 0usize;
            while i + 1 < slicing_params.interface_raft_layers {
                z += slicing_params.interface_raft_layer_height;
                raft_layers.push(z);
                i += 1;
            }
            if slicing_params.raft_layers() > 1 {
                z = slicing_params.raft_contact_top_z;
                raft_layers.push(z);
            }
            let dist_to_go = slicing_params.object_print_z_min - z;
            if dist_to_go > EPSILON {
                // Layers between the raft contacts and the bottom of the object.
                let nsteps = (dist_to_go / slicing_params.max_suport_layer_height).ceil() as i32;
                let step = dist_to_go / nsteps as f64;
                for _ in 0..nsteps {
                    z += step;
                    raft_layers.push(z);
                }
            }
        }

        Self {
            soluble,
            support_line_width,
            layer_height,
            branch_radius,
            min_radius,
            maximum_move_distance,
            maximum_move_distance_slow,
            support_bottom_layers,
            tip_layers,
            branch_radius_increase_per_layer,
            max_to_model_radius_increase: mesh_group_settings
                .support_tree_max_diameter_increase_by_merges_when_support_to_model
                / 2,
            min_dtt_to_model: round_up_divide(
                mesh_group_settings.support_tree_min_height_to_model,
                layer_height,
            ),
            increase_radius_until_radius,
            increase_radius_until_layer,
            support_rests_on_model: !mesh_group_settings.support_material_buildplate_only,
            xy_distance,
            bp_radius,
            layer_start_bp_radius,
            bp_radius_increase_per_layer,
            xy_min_distance,
            z_distance_top_layers: (mesh_group_settings.support_top_distance as f64 / layer_height as f64)
                .round() as usize,
            z_distance_bottom_layers: (mesh_group_settings.support_bottom_distance as f64
                / layer_height as f64)
                .round() as usize,
            support_roof_angles: mesh_group_settings.support_roof_angles.clone(),
            roof_pattern: mesh_group_settings.support_roof_pattern,
            support_pattern: mesh_group_settings.support_pattern,
            support_roof_line_width: mesh_group_settings.support_roof_line_width,
            support_line_spacing: mesh_group_settings.support_line_spacing,
            support_bottom_offset: mesh_group_settings.support_bottom_offset,
            support_wall_count: mesh_group_settings.support_wall_count,
            resolution: mesh_group_settings.resolution,
            support_roof_line_distance: mesh_group_settings.support_roof_line_distance,
            interface_preference,
            settings: mesh_group_settings.clone(),
            min_feature_size: mesh_group_settings.min_feature_size,
            raft_layers,
        }
    }

    /// `TreeSupportSettings::getRadius(distance_to_top, elephant_foot_increases)`.
    ///
    /// The radius an element with these attributes would have.
    #[inline]
    pub fn get_radius(&self, distance_to_top: usize, elephant_foot_increases: f64) -> CoordT {
        let base = if distance_to_top <= self.tip_layers {
            // Tip.
            self.min_radius
                + (self.branch_radius - self.min_radius) * distance_to_top as CoordT
                    / self.tip_layers as CoordT
        } else {
            // Base plus a gradual increase.
            self.branch_radius
                + ((distance_to_top - self.tip_layers) as f64 * self.branch_radius_increase_per_layer)
                    as CoordT
        };
        base + (elephant_foot_increases
            * (self.bp_radius_increase_per_layer - self.branch_radius_increase_per_layer).max(0.0))
            as CoordT
    }

    /// `TreeSupportSettings::recommendedMinRadius(layer_idx)`.
    #[inline]
    pub fn recommended_min_radius(&self, layer_idx: LayerIndex) -> CoordT {
        let num_layers_widened = (self.layer_start_bp_radius - layer_idx) as f64;
        if num_layers_widened > 0. {
            self.branch_radius + (num_layers_widened * self.bp_radius_increase_per_layer) as CoordT
        } else {
            0
        }
    }
}

// ---------------------------------------------------------------------------
// Layer Z helpers
// ---------------------------------------------------------------------------

/// `layer_z(slicing_params, config, layer_idx)`.
#[inline]
pub fn layer_z(slicing_params: &SlicingParameters, config: &TreeSupportSettings, layer_idx: usize) -> f64 {
    if layer_idx >= config.raft_layers.len() {
        slicing_params.object_print_z_min
            + slicing_params.first_object_layer_height
            + (layer_idx - config.raft_layers.len()) as f64 * slicing_params.layer_height
    } else {
        config.raft_layers[layer_idx]
    }
}

/// `layer_idx_ceil(slicing_params, config, z)`: the lowest collision layer.
#[inline]
pub fn layer_idx_ceil(
    slicing_params: &SlicingParameters,
    config: &TreeSupportSettings,
    z: f64,
) -> LayerIndex {
    config.raft_layers.len() as LayerIndex
        + (((z - slicing_params.object_print_z_min - slicing_params.first_object_layer_height)
            / slicing_params.layer_height)
            .ceil() as LayerIndex)
            .max(0)
}

/// `layer_idx_floor(slicing_params, config, z)`: the highest collision layer.
#[inline]
pub fn layer_idx_floor(
    slicing_params: &SlicingParameters,
    config: &TreeSupportSettings,
    z: f64,
) -> LayerIndex {
    config.raft_layers.len() as LayerIndex
        + (((z - slicing_params.object_print_z_min - slicing_params.first_object_layer_height)
            / slicing_params.layer_height)
            .floor() as LayerIndex)
            .max(0)
}

/// `layer_initialize(layer_new, slicing_params, config, layer_idx)`.
pub fn layer_initialize(
    layer_new: &mut SupportGeneratorLayer,
    slicing_params: &SlicingParameters,
    config: &TreeSupportSettings,
    layer_idx: usize,
) {
    layer_new.print_z = layer_z(slicing_params, config, layer_idx);
    layer_new.bottom_z = if layer_idx > 0 {
        layer_z(slicing_params, config, layer_idx - 1)
    } else {
        0.
    };
    layer_new.height = layer_new.print_z - layer_new.bottom_z;
}

/// `layer_allocate(layer_storage, layer_type, slicing_params, config, layer_idx)`
/// (and its `_unguarded` twin, which differs only in upstream's spin lock).
pub fn layer_allocate(
    layer_storage: &mut SupportGeneratorLayerStorage,
    layer_type: SupportGeneratorLayerType,
    slicing_params: &SlicingParameters,
    config: &TreeSupportSettings,
    layer_idx: usize,
) -> SupportGeneratorLayerId {
    let id = layer_storage.allocate(layer_type);
    layer_initialize(layer_storage.get_mut(id), slicing_params, config, layer_idx);
    id
}

// ---------------------------------------------------------------------------
// InterfacePlacer
// ---------------------------------------------------------------------------

/// `class InterfacePlacer`.
///
/// Collects the contact / interface / base interface layers produced by
/// `generate_initial_areas()`. Upstream guards the three output vectors with a
/// mutex because the generator runs them under `tbb::parallel_for`; here the
/// placer takes `&mut self`, so the caller either drives it sequentially or
/// merges per-thread placers afterwards.
pub struct InterfacePlacer<'a> {
    pub slicing_parameters: &'a SlicingParameters,
    pub support_parameters: &'a SupportParameters,
    pub config: &'a TreeSupportSettings,
    /// Outputs. `None` slots are upstream's `nullptr` entries.
    pub top_contacts: Vec<Option<SupportGeneratorLayerId>>,
    pub top_interfaces: Vec<Option<SupportGeneratorLayerId>>,
    pub top_base_interfaces: Vec<Option<SupportGeneratorLayerId>>,
}

impl<'a> InterfacePlacer<'a> {
    pub fn new(
        slicing_parameters: &'a SlicingParameters,
        support_parameters: &'a SupportParameters,
        config: &'a TreeSupportSettings,
        num_layers: usize,
    ) -> Self {
        Self {
            slicing_parameters,
            support_parameters,
            config,
            top_contacts: vec![None; num_layers],
            top_interfaces: vec![None; num_layers],
            top_base_interfaces: vec![None; num_layers],
        }
    }

    /// `InterfacePlacer::add_roofs(new_roofs, insert_layer_idx)`.
    pub fn add_roofs(
        &mut self,
        new_roofs: Vec<Polygons>,
        insert_layer_idx: usize,
        layer_storage: &mut SupportGeneratorLayerStorage,
    ) {
        for (idx, roof) in new_roofs.into_iter().enumerate() {
            if !roof.is_empty() {
                self.add_roof_unguarded(roof, insert_layer_idx - idx, idx, layer_storage);
            }
        }
    }

    /// `InterfacePlacer::add_roof(new_roof, insert_layer_idx, dtt_tip)`.
    pub fn add_roof(
        &mut self,
        new_roof: Polygons,
        insert_layer_idx: usize,
        dtt_tip: usize,
        layer_storage: &mut SupportGeneratorLayerStorage,
    ) {
        self.add_roof_unguarded(new_roof, insert_layer_idx, dtt_tip, layer_storage);
    }

    /// `InterfacePlacer::add_roof_build_plate(overhang_areas, dtt_roof)`, called
    /// by `sample_overhang_area()`.
    pub fn add_roof_build_plate(
        &mut self,
        overhang_areas: Polygons,
        dtt_roof: usize,
        layer_storage: &mut SupportGeneratorLayerStorage,
    ) {
        let dtt = dtt_roof.min(self.support_parameters.num_top_interface_layers);
        self.add_roof_unguarded(overhang_areas, 0, dtt, layer_storage);
    }

    /// `InterfacePlacer::add_roof_unguarded(new_roofs, insert_layer_idx, dtt_roof)`.
    pub fn add_roof_unguarded(
        &mut self,
        new_roofs: Polygons,
        insert_layer_idx: usize,
        dtt_roof: usize,
        layer_storage: &mut SupportGeneratorLayerStorage,
    ) {
        debug_assert!(self.support_parameters.has_top_contacts);
        debug_assert!(dtt_roof <= self.support_parameters.num_top_interface_layers);
        let layer_type = if dtt_roof == 0 {
            SupportGeneratorLayerType::TopContact
        } else {
            SupportGeneratorLayerType::TopInterface
        };
        let slicing_parameters = self.slicing_parameters;
        let config = self.config;
        let layers = if dtt_roof == 0 {
            &mut self.top_contacts
        } else if dtt_roof <= self.support_parameters.num_top_interface_layers_only() {
            &mut self.top_interfaces
        } else {
            &mut self.top_base_interfaces
        };
        if insert_layer_idx >= layers.len() {
            layers.resize(insert_layer_idx + 1, None);
        }
        let id = match layers[insert_layer_idx] {
            Some(id) => id,
            None => {
                let id = layer_allocate(
                    layer_storage,
                    layer_type,
                    slicing_parameters,
                    config,
                    insert_layer_idx,
                );
                layers[insert_layer_idx] = Some(id);
                id
            }
        };
        // Will be unioned in `finalize_interface_and_support_areas()`.
        layer_storage.get_mut(id).polygons.extend(new_roofs);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_up_divide_rounds_up() {
        assert_eq!(round_up_divide(0, 3), 0);
        assert_eq!(round_up_divide(1, 3), 1);
        assert_eq!(round_up_divide(3, 3), 1);
        assert_eq!(round_up_divide(4, 3), 2);
    }

    /// Upstream quirk: the branch radius is interpolated with *integer*
    /// arithmetic inside the tip, so it steps rather than ramps smoothly.
    #[test]
    fn get_radius_interpolates_over_the_tip_then_ramps() {
        let mgs = TreeSupportMeshGroupSettings::default();
        let sp = SlicingParameters::default();
        let cfg = TreeSupportSettings::new(&mgs, &sp);
        assert_eq!(cfg.get_radius(0, 0.), cfg.min_radius);
        assert_eq!(cfg.get_radius(cfg.tip_layers, 0.), cfg.branch_radius);
        assert!(cfg.get_radius(cfg.tip_layers + 10, 0.) > cfg.branch_radius);
    }

    #[test]
    fn recommended_min_radius_is_zero_above_the_bp_start_layer() {
        let mgs = TreeSupportMeshGroupSettings::default();
        let sp = SlicingParameters::default();
        let cfg = TreeSupportSettings::new(&mgs, &sp);
        assert_eq!(cfg.recommended_min_radius(cfg.layer_start_bp_radius), 0);
        assert!(cfg.recommended_min_radius(0) >= cfg.branch_radius);
    }

    #[test]
    fn layer_z_falls_back_to_the_object_layers_above_the_raft() {
        let mgs = TreeSupportMeshGroupSettings::default();
        let sp = SlicingParameters {
            layer_height: 0.2,
            first_object_layer_height: 0.2,
            object_print_z_min: 0.,
            ..Default::default()
        };
        let cfg = TreeSupportSettings::new(&mgs, &sp);
        assert!(cfg.raft_layers.is_empty());
        assert!((layer_z(&sp, &cfg, 0) - 0.2).abs() < 1e-9);
        assert!((layer_z(&sp, &cfg, 3) - 0.8).abs() < 1e-9);
    }
}
