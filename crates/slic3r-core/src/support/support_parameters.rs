//! Port of libslic3r/Support/SupportParameters.hpp (OrcaSlicer v2.3.2). The
//! support flow helpers it calls (`support_material_flow`,
//! `support_material_1st_layer_flow`, `support_material_interface_flow`,
//! `support_transition_flow`) are Flow.cpp's and live in [`crate::flow`].
//!
//! The upstream constructor takes a `const PrintObject&` and reaches through it
//! for `object.print()->config()`. There is no back-pointer here, so the pieces
//! it reads are bundled into [`SupportContext`].

use crate::config::FloatOrPercent;
use crate::flow::{Flow, FlowResult, FlowRole};
use crate::layer::Layer;
use crate::libslic3r::{scale_, sqr, CoordF};
use crate::print_config::{
    InfillPattern, PrintConfig, PrintObjectConfig, PrintRegionConfig, SupportMaterialInterfacePattern,
    SupportMaterialPattern, SupportMaterialStyle,
};
use crate::print_region::nozzle_diameter_at;
use crate::slicing::SlicingParameters;

/// `ConfigOptionBools::get_at(i)`: out of range falls back to element zero,
/// empty falls back to `false`.
fn bool_at(v: &[u8], idx: usize) -> bool {
    if v.is_empty() {
        false
    } else {
        v[idx.min(v.len() - 1)] != 0
    }
}

/// The read-only slice of a `PrintObject` (and its `Print`) that the support
/// generators consume.
///
/// Upstream reads all of this through `object.print()->config()`,
/// `object.config()`, `object.slicing_parameters()`, `object.layers()` and
/// `object.printing_region(i)`. Here it arrives explicitly; see the ownership
/// notes in [`crate::layer`].
#[derive(Clone, Copy)]
pub struct SupportContext<'a> {
    pub print_config: &'a PrintConfig,
    pub object_config: &'a PrintObjectConfig,
    pub slicing_params: &'a SlicingParameters,
    /// `object.layers()`.
    pub layers: &'a [Layer],
    /// The configs of `object.printing_region(0 .. num_printing_regions())`, in
    /// order. Only `bridge_flow` and the external perimeter flow are read.
    pub region_configs: &'a [&'a PrintRegionConfig],
    /// `object.object_extruders()`: 0-based extruder indices used by the object.
    /// Only consulted for the `can_merge_support_regions` "don't care" case.
    pub object_extruders: &'a [u32],
}

// `support_material_flow`, `support_transition_flow`,
// `support_material_1st_layer_flow` and `support_material_interface_flow` are
// Flow.cpp functions and live in `crate::flow`; re-exported for the support
// generators that import them from here.
pub use crate::flow::{
    support_material_1st_layer_flow, support_material_flow, support_material_interface_flow,
    support_transition_flow,
};

/// `Slic3r::SupportParameters`.
///
/// A bundle of derived parameters that every support generator reads.
#[derive(Debug, Clone)]
pub struct SupportParameters {
    /// Both top / bottom contacts and interfaces are soluble.
    pub soluble_interface: bool,
    /// Support contact & interface are soluble, but the support base is not.
    pub soluble_interface_non_soluble_base: bool,

    /// Is there at least a top contact layer extruded above the support base?
    pub has_top_contacts: bool,
    /// Is there at least a bottom contact layer extruded below the support base?
    pub has_bottom_contacts: bool,
    /// Number of top interface layers, not counting the contact layer.
    pub num_top_interface_layers: usize,
    /// Number of bottom interface layers, not counting the contact layer.
    pub num_bottom_interface_layers: usize,
    /// Number of top base interface layers. Zero unless
    /// `soluble_interface_non_soluble_base`.
    pub num_top_base_interface_layers: usize,
    /// Number of bottom base interface layers. Zero unless
    /// `soluble_interface_non_soluble_base`.
    pub num_bottom_base_interface_layers: usize,

    /// Flow at the 1st print layer.
    pub first_layer_flow: Flow,
    /// Flow at the support base (neither top nor bottom interface). Also the flow
    /// at the raft base, except for the raft interface and contact layers.
    pub support_material_flow: Flow,
    /// Flow at the top interface and contact layers.
    pub support_material_interface_flow: Flow,
    /// Flow at the bottom interfaces and contacts.
    pub support_material_bottom_interface_flow: Flow,
    /// Flow at the raft interface & contact layers.
    pub raft_interface_flow: Flow,
    pub support_extrusion_width: CoordF,
    /// Could the interface & base support regions be printed with the same
    /// extruder, i.e. may they be merged?
    pub can_merge_support_regions: bool,

    pub support_layer_height_min: CoordF,

    pub gap_xy: CoordF,
    pub gap_xy_first_layer: CoordF,

    pub base_angle: f32,
    pub interface_angle: f32,
    pub interface_spacing: CoordF,
    pub support_expansion: CoordF,
    /// Density of the top / bottom interface and contact layers.
    pub interface_density: CoordF,
    /// Density of the raft interface and contact layers.
    pub raft_interface_density: CoordF,
    pub support_spacing: CoordF,
    /// Density of the base support layers.
    pub support_density: CoordF,
    pub support_style: SupportMaterialStyle,

    /// Pattern of the sparse infill, including sparse raft layers.
    pub base_fill_pattern: InfillPattern,
    /// Pattern of the top / bottom interface and contact layers.
    pub interface_fill_pattern: InfillPattern,
    /// Pattern of the raft interface and contact layers.
    pub raft_interface_fill_pattern: InfillPattern,
    /// Pattern of the contact layers.
    pub contact_fill_pattern: InfillPattern,
    /// Shall the sparse (base) layers be printed with a single perimeter line
    /// (a sheath) for robustness?
    pub with_sheath: bool,
    /// Branches of organic supports with an area larger than this threshold are
    /// extruded with double lines.
    pub tree_branch_diameter_double_wall_area_scaled: f64,

    pub raft_angle_1st_layer: f32,
    pub raft_angle_base: f32,
    pub raft_angle_interface: f32,

    pub independent_layer_height: bool,
    /// `const double thresh_big_overhang = sqr(scale_(10))`.
    pub thresh_big_overhang: f64,

    pub ironing: bool,
    /// Flow at the interface ironing.
    pub ironing_flow: Flow,
    pub ironing_pattern: InfillPattern,
    pub ironing_spacing: f32,
}

impl SupportParameters {
    /// `SupportParameters::SupportParameters(const PrintObject&)`.
    pub fn new(ctx: &SupportContext<'_>) -> FlowResult<Self> {
        let print_config = ctx.print_config;
        let object_config = ctx.object_config;
        let slicing_params = ctx.slicing_params;

        let soluble_interface = slicing_params.soluble_interface;
        let soluble_interface_non_soluble_base =
            // Zero z-gap between the overhangs and the support interface.
            soluble_interface
            // Interface extruder soluble.
            && object_config.support_interface_filament() > 0
            && bool_at(
                print_config.filament_soluble(),
                (object_config.support_interface_filament() - 1) as usize,
            )
            // Base extruder: either "print with active extruder", or not soluble.
            && (object_config.support_filament() == 0
                || !bool_at(
                    print_config.filament_soluble(),
                    (object_config.support_filament() - 1) as usize,
                ));

        let num_top_interface_layers = object_config.support_interface_top_layers().max(0) as usize;
        let num_bottom_interface_layers = if object_config.support_interface_bottom_layers() < 0 {
            num_top_interface_layers
        } else {
            object_config.support_interface_bottom_layers() as usize
        };
        let has_top_contacts = num_top_interface_layers > 0;
        let has_bottom_contacts = num_bottom_interface_layers > 0;
        let (num_top_base_interface_layers, num_bottom_base_interface_layers) =
            if soluble_interface_non_soluble_base {
                // Try to support soluble dense interfaces with non-soluble dense interfaces.
                (
                    (num_top_interface_layers as i32 / 2).min(2) as usize,
                    (num_bottom_interface_layers as i32 / 2).min(2) as usize,
                )
            } else {
                // BBS: if the support interface and the support base do not use the
                // same filament, add a base layer to improve their adhesion.
                //
                // Note: support materials (such as Supp.W) cannot be used as a
                // support base, so the interface and the base still use different
                // filaments even when `support_filament == 0`.
                let different_support_interface_filament = object_config.support_interface_filament() != 0
                    && object_config.support_interface_filament() != object_config.support_filament();
                if different_support_interface_filament {
                    (1, 1)
                } else {
                    (0, 0)
                }
            };

        let first_layer_flow = support_material_1st_layer_flow(
            print_config,
            object_config,
            slicing_params.first_print_layer_height as f32,
        )?;
        let support_material_flow_ =
            support_material_flow(print_config, object_config, slicing_params.layer_height as f32)?;
        let mut support_material_interface_flow =
            support_material_interface_flow(print_config, object_config, slicing_params.layer_height as f32)?;
        let raft_interface_flow = support_material_interface_flow;

        let ironing = object_config.support_ironing();
        let ironing_flow = support_material_interface_flow
            .with_height(
                support_material_interface_flow.height() * 0.01 * object_config.support_ironing_flow() as f32,
            )
            .unwrap_or(support_material_interface_flow);
        let ironing_spacing = object_config.support_ironing_spacing() as f32;
        let ironing_pattern = object_config.support_ironing_pattern();

        // Calculate a minimum support layer height as a minimum over all
        // extruders, but not smaller than 10um.
        //
        // Upstream quirk, preserved: the seed is `scaled<coord_t>(0.01)`, i.e.
        // 0.01 *scaled* (10000 with the default scaling factor), assigned to a
        // `coordf_t` field that is otherwise in millimetres. That seed is
        // therefore effectively "+infinity" and the real minimum comes from the
        // `min_layer_height` values and the layer heights below.
        let mut support_layer_height_min = scale_(0.01) as CoordF;
        for lh in print_config.min_layer_height() {
            support_layer_height_min = support_layer_height_min.min(lh.max(0.01));
        }
        for layer in ctx.layers {
            support_layer_height_min = support_layer_height_min.min(layer.height.max(0.01));
        }

        if object_config.support_interface_top_layers() == 0 {
            // No interface layers allowed, print everything with the base support pattern.
            support_material_interface_flow = support_material_flow_;
        }

        // Evaluate the XY gap between the object outer perimeters and the support structures.
        let mut external_perimeter_width: CoordF = 0.;
        let mut bridge_flow_ratio: f64 = 0.;
        for region_config in ctx.region_configs {
            let flow = region_flow_external_perimeter(
                print_config,
                object_config,
                region_config,
                slicing_params.layer_height,
            )?;
            external_perimeter_width = external_perimeter_width.max(flow.width() as CoordF);
            bridge_flow_ratio += region_config.bridge_flow();
        }
        // `external_perimeter_width` is computed but never read upstream either.
        let _ = external_perimeter_width;
        let gap_xy = object_config.support_object_xy_distance();
        let gap_xy_first_layer = object_config.support_object_first_layer_gap();
        if !ctx.region_configs.is_empty() {
            bridge_flow_ratio /= ctx.region_configs.len() as f64;
        }

        let support_material_bottom_interface_flow =
            if slicing_params.soluble_interface || !object_config.thick_bridges() {
                support_material_interface_flow
                    .with_flow_ratio(bridge_flow_ratio)
                    .unwrap_or(support_material_interface_flow)
            } else {
                Flow::bridging_flow(
                    (bridge_flow_ratio * support_material_interface_flow.nozzle_diameter() as f64) as f32,
                    support_material_interface_flow.nozzle_diameter(),
                )
            };

        let mut can_merge_support_regions =
            object_config.support_filament() == object_config.support_interface_filament();
        if !can_merge_support_regions
            && (object_config.support_filament() == 0 || object_config.support_interface_filament() == 0)
        {
            // One of the support extruders is of "don't care" type.
            if ctx.object_extruders.len() == 1
                && ctx.object_extruders[0]
                    == object_config
                        .support_filament()
                        .max(object_config.support_interface_filament()) as u32
            {
                // The object is printed with the same extruder as the support.
                can_merge_support_regions = true;
            }
        }

        let base_angle = (object_config.support_angle() as f32).to_radians();
        let interface_angle = ((object_config.support_angle() + 90.) as f32).to_radians();
        // Orca: force a solid support interface when using support ironing.
        let interface_spacing_opt = if ironing {
            0.
        } else {
            object_config.support_interface_spacing()
        };
        let mut interface_spacing =
            interface_spacing_opt + support_material_interface_flow.spacing() as CoordF;
        let mut interface_density =
            (support_material_interface_flow.spacing() as CoordF / interface_spacing).min(1.);
        let raft_interface_spacing = interface_spacing_opt + raft_interface_flow.spacing() as CoordF;
        let raft_interface_density =
            (raft_interface_flow.spacing() as CoordF / raft_interface_spacing).min(1.);
        let support_spacing =
            object_config.support_base_pattern_spacing() + support_material_flow_.spacing() as CoordF;
        let support_density = (support_material_flow_.spacing() as CoordF / support_spacing).min(1.);
        if object_config.support_interface_top_layers() == 0 {
            // No interface layers allowed, print everything with the base support pattern.
            interface_spacing = support_spacing;
            interface_density = support_density;
        }

        let support_pattern = object_config.support_base_pattern();
        let with_sheath = object_config.tree_support_wall_count() > 0;
        let base_fill_pattern = if support_pattern == SupportMaterialPattern::Honeycomb {
            InfillPattern::Honeycomb
        } else if support_density > 0.95 || with_sheath {
            InfillPattern::Rectilinear
        } else {
            InfillPattern::SupportBase
        };
        let interface_fill_pattern = if interface_density > 0.95 {
            InfillPattern::Rectilinear
        } else {
            InfillPattern::SupportBase
        };
        let raft_interface_fill_pattern = if raft_interface_density > 0.95 {
            InfillPattern::Rectilinear
        } else {
            InfillPattern::SupportBase
        };
        let interface_pattern = object_config.support_interface_pattern();
        let contact_fill_pattern = if interface_pattern == SupportMaterialInterfacePattern::Grid {
            InfillPattern::Grid
        } else if interface_pattern == SupportMaterialInterfacePattern::RectilinearInterlaced {
            InfillPattern::Rectilinear
        } else if (interface_pattern == SupportMaterialInterfacePattern::Auto
            && slicing_params.soluble_interface)
            || interface_pattern == SupportMaterialInterfacePattern::Concentric
        {
            InfillPattern::Concentric
        } else if interface_density > 0.95 {
            InfillPattern::Rectilinear
        } else {
            InfillPattern::SupportBase
        };

        let mut raft_angle_1st_layer = 0.0f32;
        let mut raft_angle_base = 0.0f32;
        let mut raft_angle_interface = 0.0f32;
        if slicing_params.base_raft_layers > 1 {
            debug_assert!(slicing_params.raft_layers() >= 4);
            // All raft layer types (1st layer, base, interface & contact layers) are available.
            raft_angle_1st_layer = interface_angle;
            raft_angle_base = base_angle;
            raft_angle_interface = interface_angle;
            if slicing_params.interface_raft_layers % 2 == 0 {
                // Align the 1st raft interface layer so that the object's 1st layer
                // is hatched perpendicularly to the raft contact interface.
                raft_angle_interface += (0.5 * std::f64::consts::PI) as f32;
            }
        } else if slicing_params.base_raft_layers == 1 || slicing_params.interface_raft_layers > 1 {
            debug_assert!(slicing_params.raft_layers() == 2 || slicing_params.raft_layers() == 3);
            // 1st layer, interface & contact layers are available.
            raft_angle_1st_layer = base_angle;
            raft_angle_interface = interface_angle + (0.5 * std::f64::consts::PI) as f32;
        } else if slicing_params.interface_raft_layers == 1 {
            // Only the contact raft layer is non-empty; it is printed as the 1st layer.
            debug_assert_eq!(slicing_params.base_raft_layers, 0);
            debug_assert_eq!(slicing_params.raft_layers(), 1);
            raft_angle_1st_layer = (0.5 * std::f64::consts::PI) as f32;
            raft_angle_interface = raft_angle_1st_layer;
        } else {
            // No raft.
            debug_assert_eq!(slicing_params.base_raft_layers, 0);
            debug_assert_eq!(slicing_params.interface_raft_layers, 0);
        }

        let nozzle_diameter = nozzle_diameter_at(
            print_config,
            (object_config.support_interface_filament() - 1) as usize,
        );
        let extrusion_width = object_config.line_width().get_abs_value(nozzle_diameter);
        let mut support_extrusion_width = object_config.support_line_width().get_abs_value(nozzle_diameter);
        if support_extrusion_width <= 0. {
            support_extrusion_width = extrusion_width;
        }

        let independent_layer_height = print_config.independent_support_layer_height();

        // Force double walls everywhere if the wall count is larger than 1.
        let tree_branch_diameter_double_wall_area_scaled = if object_config.tree_support_wall_count() > 1 {
            0.1
        } else if object_config.tree_support_wall_count() == 0 {
            0.25 * sqr(scale_(5.0)) * std::f64::consts::PI
        } else {
            f64::MAX
        };

        let mut support_style = object_config.support_style();
        let support_type = object_config.support_type();
        if support_style != SupportMaterialStyle::Default {
            if (support_style == SupportMaterialStyle::Snug || support_style == SupportMaterialStyle::Grid)
                && support_type.is_tree()
            {
                support_style = SupportMaterialStyle::Default;
            }
            if matches!(
                support_style,
                SupportMaterialStyle::TreeSlim
                    | SupportMaterialStyle::TreeStrong
                    | SupportMaterialStyle::TreeHybrid
                    | SupportMaterialStyle::TreeOrganic
            ) && !support_type.is_tree()
            {
                support_style = SupportMaterialStyle::Default;
            }
        }
        if support_style == SupportMaterialStyle::Default {
            support_style = if support_type.is_tree() {
                // Orca: use organic as the default.
                SupportMaterialStyle::TreeOrganic
            } else {
                SupportMaterialStyle::Grid
            };
        }

        Ok(Self {
            soluble_interface,
            soluble_interface_non_soluble_base,
            has_top_contacts,
            has_bottom_contacts,
            num_top_interface_layers,
            num_bottom_interface_layers,
            num_top_base_interface_layers,
            num_bottom_base_interface_layers,
            first_layer_flow,
            support_material_flow: support_material_flow_,
            support_material_interface_flow,
            support_material_bottom_interface_flow,
            raft_interface_flow,
            support_extrusion_width,
            can_merge_support_regions,
            support_layer_height_min,
            gap_xy,
            gap_xy_first_layer,
            base_angle,
            interface_angle,
            interface_spacing,
            support_expansion: 0.,
            interface_density,
            raft_interface_density,
            support_spacing,
            support_density,
            support_style,
            base_fill_pattern,
            interface_fill_pattern,
            raft_interface_fill_pattern,
            contact_fill_pattern,
            with_sheath,
            tree_branch_diameter_double_wall_area_scaled,
            raft_angle_1st_layer,
            raft_angle_base,
            raft_angle_interface,
            independent_layer_height,
            thresh_big_overhang: sqr(scale_(10.)),
            ironing,
            ironing_flow,
            ironing_pattern,
            ironing_spacing,
        })
    }

    #[inline]
    pub fn has_contacts(&self) -> bool {
        self.has_top_contacts || self.has_bottom_contacts
    }

    #[inline]
    pub fn has_interfaces(&self) -> bool {
        self.num_top_interface_layers + self.num_bottom_interface_layers > 0
    }

    #[inline]
    pub fn has_base_interfaces(&self) -> bool {
        self.num_top_base_interface_layers + self.num_bottom_base_interface_layers > 0
    }

    #[inline]
    pub fn num_top_interface_layers_only(&self) -> usize {
        self.num_top_interface_layers - self.num_top_base_interface_layers
    }

    #[inline]
    pub fn num_bottom_interface_layers_only(&self) -> usize {
        self.num_bottom_interface_layers - self.num_bottom_base_interface_layers
    }

    /// `SupportParameters::raft_interface_angle(size_t interface_id)`.
    #[inline]
    pub fn raft_interface_angle(&self, interface_id: usize) -> f32 {
        self.raft_angle_interface
            + if interface_id & 1 != 0 {
                -(std::f64::consts::PI / 4.) as f32
            } else {
                (std::f64::consts::PI / 4.) as f32
            }
    }
}

/// `region.flow(object, frExternalPerimeter, layer_height)` for the
/// `external_perimeter_width` maximum in the constructor.
fn region_flow_external_perimeter(
    print_config: &PrintConfig,
    object_config: &PrintObjectConfig,
    region_config: &PrintRegionConfig,
    layer_height: f64,
) -> FlowResult<Flow> {
    let mut config_width: FloatOrPercent = region_config.outer_wall_line_width();
    if config_width.value == 0. {
        config_width = object_config.line_width();
    }
    let extruder = region_config.wall_filament().max(1) as usize;
    let nozzle = nozzle_diameter_at(print_config, extruder - 1) as f32;
    Flow::new_from_config_width(
        FlowRole::ExternalPerimeter,
        config_width,
        nozzle,
        layer_height as f32,
    )
}
