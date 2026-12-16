//! Port of libslic3r/Flow.{hpp,cpp} (OrcaSlicer v2.3.2): the extrusion flow
//! model - width, spacing and height of an extrusion and the cross section area
//! that follows from them.
//!
//! Two cross section models are used, exactly as upstream:
//!
//! * *rounded rectangle* (`bridge == false`): a rectangle `width x height` with
//!   semicircular caps of diameter `height` at both ends, so the area is
//!   `height * (width - height * (1 - pi/4))` and neighbouring extrusions can be
//!   packed `width - height * (1 - pi/4)` apart;
//! * *round thread* (`bridge == true`): a circle of diameter `width`, area
//!   `pi/4 * width^2`, spaced `width + BRIDGE_EXTRA_SPACING` apart.
//!
//! Upstream stores width / height / spacing as `float`; that is kept, because the
//! rounding of those `float`s is visible in the G-code.

use crate::config::{ConfigOption, FloatOrPercent};
use crate::libslic3r::{scale_, CoordT, EPSILON};
use crate::print_config::ConfigBase;

/// Extra spacing of bridge threads, in mm (`BRIDGE_EXTRA_SPACING`).
pub const BRIDGE_EXTRA_SPACING: f32 = 0.05;

/// `FlowRole`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum FlowRole {
    ExternalPerimeter,
    Perimeter,
    Infill,
    SolidInfill,
    TopSolidInfill,
    SupportMaterial,
    SupportMaterialInterface,
    /// BBS
    SupportTransition,
}

/// `Slic3r::FlowError` and its subclasses.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum FlowError {
    /// `FlowErrorNegativeSpacing`.
    #[error("Flow::spacing() produced negative spacing. Did you set some extrusion width too small?")]
    NegativeSpacing,
    /// `FlowErrorNegativeFlow`.
    #[error("Flow::mm3_per_mm() produced negative flow. Did you set some extrusion width too small?")]
    NegativeFlow,
    /// `FlowErrorMissingVariable`.
    #[error("{0}")]
    MissingVariable(String),
    /// `Slic3r::InvalidArgument` raised from `Flow`.
    #[error("{0}")]
    InvalidArgument(String),
}

pub type FlowResult<T> = Result<T, FlowError>;

/// `Slic3r::Flow`.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Flow {
    width: f32,
    height: f32,
    spacing: f32,
    nozzle_diameter: f32,
    bridge: bool,
}

impl Flow {
    /// `Flow(width, height, spacing, nozzle_diameter, bridge)` - the private
    /// upstream constructor, which takes the spacing as given.
    ///
    /// Upstream asserts `width >= height` here, but the assert is commented out
    /// because gap fill violates it; no assert is made here either.
    pub const fn new_raw(width: f32, height: f32, spacing: f32, nozzle_diameter: f32, bridge: bool) -> Self {
        Self {
            width,
            height,
            spacing,
            nozzle_diameter,
            bridge,
        }
    }

    /// `Flow(width, height, nozzle_diameter)`: a non-bridging flow whose spacing
    /// follows from the rounded-rectangle model.
    pub fn new(width: f32, height: f32, nozzle_diameter: f32) -> FlowResult<Self> {
        Ok(Self::new_raw(
            width,
            height,
            Self::rounded_rectangle_extrusion_spacing(width, height)?,
            nozzle_diameter,
            false,
        ))
    }

    /// Non-bridging flow: maximum width of an extrusion with semicircles at the
    /// ends. Bridging flow: bridge thread diameter.
    #[inline]
    pub fn width(&self) -> f32 {
        self.width
    }
    #[inline]
    pub fn scaled_width(&self) -> CoordT {
        scale_(f64::from(self.width)) as CoordT
    }
    /// Non-bridging flow: layer height. Bridging flow: bridge thread diameter.
    #[inline]
    pub fn height(&self) -> f32 {
        self.height
    }
    /// Spacing between the extrusion centerlines.
    #[inline]
    pub fn spacing(&self) -> f32 {
        self.spacing
    }
    #[inline]
    pub fn set_spacing(&mut self, spacing: f32) {
        self.spacing = spacing;
    }
    #[inline]
    pub fn scaled_spacing(&self) -> CoordT {
        scale_(f64::from(self.spacing)) as CoordT
    }
    #[inline]
    pub fn nozzle_diameter(&self) -> f32 {
        self.nozzle_diameter
    }
    #[inline]
    pub fn bridge(&self) -> bool {
        self.bridge
    }

    /// Elephant foot compensation spacing, used to detect narrow parts where the
    /// compensation cannot be applied. To be used on `ExternalPerimeter` only: it
    /// allows an overlap of 0.2x the external perimeter spacing.
    ///
    /// The upstream expression is
    /// `coord_t(0.5f * float(scaled_width + 0.6f * scaled_spacing))`, so the sum is
    /// evaluated in `float`, not in `coord_t`; that rounding is reproduced here.
    #[inline]
    pub fn scaled_elephant_foot_spacing(&self) -> CoordT {
        (0.5f32 * (self.scaled_width() as f32 + 0.6f32 * self.scaled_spacing() as f32)) as CoordT
    }

    /// `Flow::with_width()`. Only valid for a non-bridging flow.
    pub fn with_width(&self, width: f32) -> FlowResult<Self> {
        debug_assert!(!self.bridge);
        Ok(Self::new_raw(
            width,
            self.height,
            Self::rounded_rectangle_extrusion_spacing(width, self.height)?,
            self.nozzle_diameter,
            self.bridge,
        ))
    }

    /// `Flow::with_height()`. Only valid for a non-bridging flow.
    pub fn with_height(&self, height: f32) -> FlowResult<Self> {
        debug_assert!(!self.bridge);
        Ok(Self::new_raw(
            self.width,
            height,
            Self::rounded_rectangle_extrusion_spacing(self.width, height)?,
            self.nozzle_diameter,
            self.bridge,
        ))
    }

    /// `Flow::with_spacing()`: adjust the extrusion for a new line spacing,
    /// maintaining the old gap between extrusions.
    pub fn with_spacing(&self, new_spacing: f32) -> FlowResult<Self> {
        let mut out = *self;
        if self.bridge {
            // Diameter of the rounded extrusion.
            debug_assert!(self.width == self.height);
            let gap = self.spacing - self.width;
            let new_diameter = new_spacing - gap;
            out.width = new_diameter;
            out.height = new_diameter;
        } else {
            debug_assert!(self.width >= self.height);
            out.width += new_spacing - self.spacing;
            if out.width < out.height {
                return Err(FlowError::InvalidArgument(
                    "Invalid spacing supplied to Flow::with_spacing(), check your layer height and \
                     extrusion width"
                        .into(),
                ));
            }
        }
        out.spacing = new_spacing;
        Ok(out)
    }

    /// `Flow::with_cross_section()`: adjust the width / height of a rounded
    /// extrusion model to reach `area_new` while maintaining the extrusion spacing.
    pub fn with_cross_section(&self, area_new: f32) -> FlowResult<Self> {
        debug_assert!(!self.bridge);
        debug_assert!(self.width >= self.height);

        // Adjust for bridge_flow, maintain the extrusion spacing.
        let area = self.mm3_per_mm()? as f32;
        let eps = EPSILON as f32;
        if area_new > area + eps {
            // Increasing the flow rate.
            let new_full_spacing = area_new / self.height;
            if new_full_spacing > self.spacing {
                // Filling up the spacing without an air gap: grow the extrusion in height.
                let height = area_new / self.spacing;
                Ok(Self::new_raw(
                    Self::rounded_rectangle_extrusion_width_from_spacing(self.spacing, height),
                    height,
                    self.spacing,
                    self.nozzle_diameter,
                    false,
                ))
            } else {
                // Upstream quirk: unreachable in practice. For the rounded
                // rectangle model `mm3_per_mm() == height * spacing` exactly, so
                // `area_new / height > spacing` holds for every `area_new > area`
                // and the branch above always wins. The body is kept verbatim
                // anyway - note that it recomputes the width from the *old* area,
                // so it would be a no-op. Pinned by
                // `with_cross_section_growth_always_grows_the_height`.
                self.with_width(Self::rounded_rectangle_extrusion_width_from_spacing(
                    area / self.height,
                    self.height,
                ))
            }
        } else if area_new < area - eps {
            // Decreasing the flow rate.
            let width_new = self.width - (area - area_new) / self.height;
            debug_assert!(width_new > 0.);
            if width_new > self.height {
                // Shrink the extrusion width.
                self.with_width(width_new)
            } else {
                // Create a rounded extrusion.
                let dmr = (f64::from(area_new) / std::f64::consts::PI).sqrt() as f32;
                Ok(Self::new_raw(dmr, dmr, self.spacing, self.nozzle_diameter, false))
            }
        } else {
            Ok(*self)
        }
    }

    /// `Flow::with_flow_ratio()`.
    pub fn with_flow_ratio(&self, ratio: f64) -> FlowResult<Self> {
        self.with_cross_section((self.mm3_per_mm()? * ratio) as f32)
    }

    /// `Flow::bridging_flow(dmr, nozzle_diameter)`.
    pub fn bridging_flow(dmr: f32, nozzle_diameter: f32) -> Self {
        Self::new_raw(
            dmr,
            dmr,
            Self::bridge_extrusion_spacing(dmr),
            nozzle_diameter,
            true,
        )
    }

    /// `Flow::new_from_config_width()`: build a `Flow` from an extrusion width
    /// config setting and the surrounding context.
    pub fn new_from_config_width(
        role: FlowRole,
        width: FloatOrPercent,
        nozzle_diameter: f32,
        height: f32,
    ) -> FlowResult<Self> {
        if height <= 0. {
            return Err(FlowError::InvalidArgument(
                "Invalid flow height supplied to new_from_config_width()".into(),
            ));
        }
        let w = if !width.percent && width.value <= 0. {
            // If the user left the option at 0, calculate a sane default width.
            Self::auto_extrusion_width(role, nozzle_diameter)
        } else {
            // If the user set a manual value, use it.
            width.get_abs_value(f64::from(nozzle_diameter)) as f32
        };
        Ok(Self::new_raw(
            w,
            height,
            Self::rounded_rectangle_extrusion_spacing(w, height)?,
            nozzle_diameter,
            false,
        ))
    }

    /// `Flow::rounded_rectangle_extrusion_spacing()`.
    pub fn rounded_rectangle_extrusion_spacing(width: f32, height: f32) -> FlowResult<f32> {
        let out = width - height * (1. - 0.25 * std::f64::consts::PI) as f32;
        if out <= 0. {
            return Err(FlowError::NegativeSpacing);
        }
        Ok(out)
    }

    /// `Flow::rounded_rectangle_extrusion_width_from_spacing()`.
    pub fn rounded_rectangle_extrusion_width_from_spacing(spacing: f32, height: f32) -> f32 {
        (f64::from(spacing) + f64::from(height) * (1. - 0.25 * std::f64::consts::PI)) as f32
    }

    /// `Flow::bridge_extrusion_spacing()`.
    pub fn bridge_extrusion_spacing(dmr: f32) -> f32 {
        dmr + BRIDGE_EXTRA_SPACING
    }

    /// `Flow::auto_extrusion_width()`: a sane extrusion width default derived from
    /// the nozzle diameter. The values come from manual Prusa MK3 profiles.
    pub fn auto_extrusion_width(role: FlowRole, nozzle_diameter: f32) -> f32 {
        match role {
            FlowRole::SupportMaterial
            | FlowRole::SupportMaterialInterface
            | FlowRole::SupportTransition
            | FlowRole::TopSolidInfill => nozzle_diameter,
            // frExternalPerimeter, frPerimeter, frSolidInfill, frInfill and the
            // `default:` label all share this branch upstream.
            _ => 1.125 * nozzle_diameter,
        }
    }

    /// `Flow::mm3_per_mm()`: extrusion volume per head move unit.
    pub fn mm3_per_mm(&self) -> FlowResult<f64> {
        let res: f32 = if self.bridge {
            // Area of a circle with a diameter of `width`.
            (f64::from(self.width * self.width) * 0.25 * std::f64::consts::PI) as f32
        } else {
            // Rectangle with semicircles at the ends, ~ h (w - 0.215 h).
            (f64::from(self.height)
                * (f64::from(self.width) - f64::from(self.height) * (1. - 0.25 * std::f64::consts::PI)))
                as f32
        };
        if res <= 0. {
            return Err(FlowError::NegativeFlow);
        }
        Ok(f64::from(res))
    }
}

/// `Flow::operator<`: flows are ordered by cross section area.
impl PartialOrd for Flow {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        self.mm3_per_mm().ok()?.partial_cmp(&other.mm3_per_mm().ok()?)
    }
}

/// `opt_key_to_flow_role()`: used by [`extrusion_width`] to hint default extrusion
/// widths to the user and to give the placeholder parser reasonable values.
pub fn opt_key_to_flow_role(opt_key: &str) -> FlowResult<FlowRole> {
    Ok(match opt_key {
        // "inner_wall_line_width", or either of the defaults.
        "inner_wall_line_width" | "line_width" | "initial_layer_line_width" => FlowRole::Perimeter,
        "outer_wall_line_width" => FlowRole::ExternalPerimeter,
        "sparse_infill_line_width" => FlowRole::Infill,
        "internal_solid_infill_line_width" => FlowRole::SolidInfill,
        "top_surface_line_width" => FlowRole::TopSolidInfill,
        "support_line_width" => FlowRole::SupportMaterial,
        _ => {
            return Err(FlowError::InvalidArgument(
                "opt_key_to_flow_role: invalid argument".into(),
            ))
        }
    })
}

fn missing_variable(opt_key: &str, dependent_opt_key: &str) -> FlowError {
    FlowError::MissingVariable(format!(
        "Failed to calculate line width of {opt_key}. Cannot get value of \"{dependent_opt_key}\" "
    ))
}

/// `Flow::extrusion_width(opt_key, config, first_printing_extruder)`: the
/// extrusion width from a full config, taking the zero-means-default and the
/// percentage-of-nozzle-diameter rules into account.
///
/// The precise value depends on the layer index (first layer vs. the rest vs.
/// variable layer height) and on the active extruder, so the result is a hint.
pub fn extrusion_width(
    opt_key: &str,
    config: &dyn ConfigBase,
    first_printing_extruder: usize,
) -> FlowResult<f64> {
    let opt = match config.option(opt_key) {
        Some(ConfigOption::FloatOrPercent(v)) => *v,
        _ => return Err(missing_variable(opt_key, opt_key)),
    };
    extrusion_width_of(opt_key, opt, config, first_printing_extruder)
}

/// `Flow::extrusion_width(opt_key, opt, config, first_printing_extruder)`.
pub fn extrusion_width_of(
    opt_key: &str,
    opt: FloatOrPercent,
    config: &dyn ConfigBase,
    first_printing_extruder: usize,
) -> FlowResult<f64> {
    // The first-layer substitution of `initial_layer_line_width` by
    // `inner_wall_line_width` is `#if 0`-ed out upstream and is not ported.
    let mut opt = opt;
    if opt.value == 0. {
        // The role specific extrusion width was set to zero: fall back to the
        // role non-specific extrusion width.
        opt = match config.option("line_width") {
            Some(ConfigOption::FloatOrPercent(v)) => *v,
            _ => return Err(missing_variable(opt_key, "line_width")),
        };
    }
    let nozzle_diameter = match config.option("nozzle_diameter") {
        Some(o @ ConfigOption::Floats { .. }) => o
            .get_float_at(first_printing_extruder)
            .map_err(|_| missing_variable(opt_key, "nozzle_diameter"))?,
        _ => return Err(missing_variable(opt_key, "nozzle_diameter")),
    };
    // Upstream narrows the nozzle diameter to `float` before using it.
    let nozzle_diameter = f64::from(nozzle_diameter as f32);
    if opt.percent {
        return Ok(opt.get_abs_value(nozzle_diameter));
    }
    if opt.value == 0. {
        // If the user left the option at 0, calculate a sane default width.
        return Ok(f64::from(Flow::auto_extrusion_width(
            opt_key_to_flow_role(opt_key)?,
            nozzle_diameter as f32,
        )));
    }
    Ok(opt.value)
}

// ---------------------------------------------------------------------------
// The support flows (Flow.cpp:214-253)
// ---------------------------------------------------------------------------
//
// Upstream these take `const PrintObject*` and read `object->config()` and
// `object->print()->config()`; both arrive explicitly here.

use crate::print_config::{PrintConfig, PrintObjectConfig};

/// `Slic3r::support_material_flow(const PrintObject*, float layer_height)` (Flow.cpp:214).
pub fn support_material_flow(
    print_config: &PrintConfig,
    object_config: &PrintObjectConfig,
    layer_height: f32,
) -> FlowResult<Flow> {
    let width = if object_config.support_line_width().value > 0. {
        object_config.support_line_width()
    } else {
        object_config.line_width()
    };
    // Upstream quirk, preserved: `support_filament - 1` underflows to SIZE_MAX
    // when the filament is 0 ("don't care"), and `get_at` then returns element 0.
    let nozzle = crate::print_region::nozzle_diameter_at(
        print_config,
        (object_config.support_filament() as i64 - 1) as usize,
    ) as f32;
    let h = if layer_height > 0. {
        layer_height
    } else {
        object_config.layer_height() as f32
    };
    Flow::new_from_config_width(FlowRole::SupportMaterial, width, nozzle, h)
}

/// `Slic3r::support_transition_flow(const PrintObject*)` (Flow.cpp:225).
///
/// BBS: the support transition of a tree support uses a bridge flow.
pub fn support_transition_flow(print_config: &PrintConfig, object_config: &PrintObjectConfig) -> Flow {
    let dmr = crate::print_region::nozzle_diameter_at(
        print_config,
        (object_config.support_filament() as i64 - 1) as usize,
    ) as f32;
    Flow::bridging_flow(dmr, dmr)
}

/// `Slic3r::support_material_1st_layer_flow(const PrintObject*, float layer_height)` (Flow.cpp:232).
pub fn support_material_1st_layer_flow(
    print_config: &PrintConfig,
    object_config: &PrintObjectConfig,
    layer_height: f32,
) -> FlowResult<Flow> {
    let width = if print_config.initial_layer_line_width().value > 0. {
        print_config.initial_layer_line_width()
    } else {
        object_config.support_line_width()
    };
    let width = if width.value > 0. {
        width
    } else {
        object_config.line_width()
    };
    let nozzle = crate::print_region::nozzle_diameter_at(
        print_config,
        (object_config.support_filament() as i64 - 1) as usize,
    ) as f32;
    let h = if layer_height > 0. {
        layer_height
    } else {
        print_config.initial_layer_print_height() as f32
    };
    Flow::new_from_config_width(FlowRole::SupportMaterial, width, nozzle, h)
}

/// `Slic3r::support_material_interface_flow(const PrintObject*, float layer_height)` (Flow.cpp:244).
pub fn support_material_interface_flow(
    print_config: &PrintConfig,
    object_config: &PrintObjectConfig,
    layer_height: f32,
) -> FlowResult<Flow> {
    let width = if object_config.support_line_width().value > 0. {
        object_config.support_line_width()
    } else {
        object_config.line_width()
    };
    let nozzle = crate::print_region::nozzle_diameter_at(
        print_config,
        (object_config.support_interface_filament() as i64 - 1) as usize,
    ) as f32;
    let h = if layer_height > 0. {
        layer_height
    } else {
        object_config.layer_height() as f32
    };
    Flow::new_from_config_width(FlowRole::SupportMaterialInterface, width, nozzle, h)
}

#[cfg(test)]
mod tests {
    /// Flow.cpp:214-253. Widths fall back `support_line_width` -> `line_width`
    /// (and `initial_layer_line_width` first for the first layer), heights to
    /// `layer_height` / `initial_layer_print_height` when none is given, and the
    /// nozzle is `nozzle_diameter.get_at(filament - 1)`, whose out-of-range
    /// fallback is the *first* nozzle (Config.hpp:613), including for filament 0.
    #[test]
    fn support_flows_resolve_widths_heights_and_nozzles_as_upstream() {
        use crate::print_config::{PrintConfig, PrintObjectConfig};
        let mut pc = PrintConfig::defaults();
        assert!(pc.set_option("nozzle_diameter", ConfigOption::floats(vec![0.4, 0.6])));
        assert!(pc.set_option(
            "initial_layer_line_width",
            ConfigOption::FloatOrPercent(FloatOrPercent::new(0.0, false))
        ));
        assert!(pc.set_option("initial_layer_print_height", ConfigOption::Float(0.3)));
        let mut oc = PrintObjectConfig::defaults();
        assert!(oc.set_option("layer_height", ConfigOption::Float(0.2)));
        assert!(oc.set_option(
            "line_width",
            ConfigOption::FloatOrPercent(FloatOrPercent::new(0.45, false))
        ));
        assert!(oc.set_option(
            "support_line_width",
            ConfigOption::FloatOrPercent(FloatOrPercent::new(0.0, false))
        ));
        assert!(oc.set_option("support_filament", ConfigOption::Int(0)));
        assert!(oc.set_option("support_interface_filament", ConfigOption::Int(2)));

        // support_line_width 0 -> line_width; height from layer_height.
        let base = support_material_flow(&pc, &oc, 0.0).unwrap();
        assert_eq!((base.width(), base.height()), (0.45, 0.2));
        // Filament 0: get_at(SIZE_MAX) is the front nozzle, not the last.
        assert_eq!(base.nozzle_diameter(), 0.4);
        let interface = support_material_interface_flow(&pc, &oc, 0.25).unwrap();
        assert_eq!(
            (interface.width(), interface.height(), interface.nozzle_diameter()),
            (0.45, 0.25, 0.6)
        );
        let first = support_material_1st_layer_flow(&pc, &oc, 0.0).unwrap();
        assert_eq!((first.width(), first.height()), (0.45, 0.3));
        assert_eq!(support_transition_flow(&pc, &oc).width(), 0.4);

        assert!(oc.set_option(
            "support_line_width",
            ConfigOption::FloatOrPercent(FloatOrPercent::new(0.5, false))
        ));
        assert_eq!(support_material_flow(&pc, &oc, 0.0).unwrap().width(), 0.5);
        assert_eq!(
            support_material_1st_layer_flow(&pc, &oc, 0.0).unwrap().width(),
            0.5
        );
        assert!(pc.set_option(
            "initial_layer_line_width",
            ConfigOption::FloatOrPercent(FloatOrPercent::new(0.6, false))
        ));
        assert_eq!(
            support_material_1st_layer_flow(&pc, &oc, 0.0).unwrap().width(),
            0.6
        );
    }

    use super::*;

    const EPS: f32 = 1e-6;

    #[test]
    fn rounded_rectangle_spacing_round_trip() {
        // width -> spacing -> width is the identity for the rounded rectangle model.
        for (w, h) in [(0.45f32, 0.2f32), (0.6, 0.3), (1.0, 0.25)] {
            let s = Flow::rounded_rectangle_extrusion_spacing(w, h).unwrap();
            let w2 = Flow::rounded_rectangle_extrusion_width_from_spacing(s, h);
            assert!((w - w2).abs() < EPS, "{w} -> {s} -> {w2}");
        }
    }

    #[test]
    fn spacing_is_width_minus_the_cap_overlap() {
        // spacing = width - height * (1 - pi/4)
        let f = Flow::new(0.45, 0.2, 0.4).unwrap();
        let expected = 0.45 - 0.2 * (1. - 0.25 * std::f32::consts::PI);
        assert!((f.spacing() - expected).abs() < EPS);
        assert_eq!(f.width(), 0.45);
        assert_eq!(f.height(), 0.2);
        assert!(!f.bridge());
    }

    #[test]
    fn negative_spacing_is_an_error() {
        // A width thinner than the semicircular caps has no positive spacing.
        assert_eq!(
            Flow::rounded_rectangle_extrusion_spacing(0.02, 0.2).unwrap_err(),
            FlowError::NegativeSpacing
        );
    }

    #[test]
    fn mm3_per_mm_rounded_rectangle() {
        let f = Flow::new(0.45, 0.2, 0.4).unwrap();
        let expected = 0.2f64 * (0.45f64 - 0.2f64 * (1. - 0.25 * std::f64::consts::PI));
        assert!((f.mm3_per_mm().unwrap() - expected).abs() < 1e-6);
    }

    #[test]
    fn mm3_per_mm_bridge_is_a_circle() {
        let f = Flow::bridging_flow(0.4, 0.4);
        let expected = 0.4f64 * 0.4 * 0.25 * std::f64::consts::PI;
        assert!((f.mm3_per_mm().unwrap() - expected).abs() < 1e-6);
        // Bridge threads keep BRIDGE_EXTRA_SPACING between them.
        assert!((f.spacing() - (0.4 + BRIDGE_EXTRA_SPACING)).abs() < EPS);
        assert!(f.bridge());
        assert_eq!(f.width(), f.height());
    }

    #[test]
    fn with_spacing_keeps_the_gap() {
        let f = Flow::new(0.45, 0.2, 0.4).unwrap();
        let g = f.with_spacing(f.spacing() + 0.1).unwrap();
        assert!((g.width() - (f.width() + 0.1)).abs() < EPS);
        assert_eq!(g.height(), f.height());

        // A bridge keeps `spacing - width` constant instead.
        let b = Flow::bridging_flow(0.4, 0.4);
        let c = b.with_spacing(b.spacing() + 0.1).unwrap();
        assert!((c.width() - 0.5).abs() < EPS);
        assert_eq!(c.width(), c.height());
    }

    #[test]
    fn with_spacing_below_the_layer_height_is_rejected() {
        let f = Flow::new(0.45, 0.4, 0.4).unwrap();
        assert!(matches!(f.with_spacing(0.05), Err(FlowError::InvalidArgument(_))));
    }

    #[test]
    fn with_width_and_with_height_recompute_the_spacing() {
        let f = Flow::new(0.45, 0.2, 0.4).unwrap();
        let w = f.with_width(0.6).unwrap();
        assert_eq!(w.width(), 0.6);
        assert_eq!(
            w.spacing(),
            Flow::rounded_rectangle_extrusion_spacing(0.6, 0.2).unwrap()
        );
        let h = f.with_height(0.3).unwrap();
        assert_eq!(h.height(), 0.3);
        assert_eq!(
            h.spacing(),
            Flow::rounded_rectangle_extrusion_spacing(0.45, 0.3).unwrap()
        );
    }

    #[test]
    fn auto_extrusion_width_defaults() {
        assert_eq!(Flow::auto_extrusion_width(FlowRole::SupportMaterial, 0.4), 0.4);
        assert_eq!(Flow::auto_extrusion_width(FlowRole::TopSolidInfill, 0.4), 0.4);
        assert_eq!(Flow::auto_extrusion_width(FlowRole::Perimeter, 0.4), 1.125 * 0.4);
        assert_eq!(
            Flow::auto_extrusion_width(FlowRole::ExternalPerimeter, 0.6),
            1.125 * 0.6
        );
    }

    #[test]
    fn new_from_config_width_zero_means_auto() {
        let f = Flow::new_from_config_width(FlowRole::Perimeter, FloatOrPercent::new(0., false), 0.4, 0.2)
            .unwrap();
        assert_eq!(f.width(), 1.125 * 0.4);
        // A percentage is taken over the nozzle diameter.
        let p = Flow::new_from_config_width(FlowRole::Perimeter, FloatOrPercent::new(112.5, true), 0.4, 0.2)
            .unwrap();
        assert!((p.width() - 1.125 * 0.4).abs() < EPS);
        // An absolute value is taken as is.
        let a = Flow::new_from_config_width(FlowRole::Perimeter, FloatOrPercent::new(0.5, false), 0.4, 0.2)
            .unwrap();
        assert_eq!(a.width(), 0.5);
        // A zero height is rejected.
        assert!(
            Flow::new_from_config_width(FlowRole::Perimeter, FloatOrPercent::new(0.5, false), 0.4, 0.)
                .is_err()
        );
    }

    #[test]
    fn with_cross_section_shrinks_the_width() {
        let f = Flow::new(0.45, 0.2, 0.4).unwrap();
        // Halving the flow shrinks the width and keeps the height.
        let half = f.with_flow_ratio(0.5).unwrap();
        assert!(half.width() < f.width());
        assert_eq!(half.height(), f.height());
        assert!((half.mm3_per_mm().unwrap() - f.mm3_per_mm().unwrap() * 0.5).abs() < 1e-6);
        // The identity ratio is a no-op.
        assert_eq!(f.with_flow_ratio(1.0).unwrap(), f);
    }

    #[test]
    fn with_cross_section_growth_always_grows_the_height() {
        // For the rounded rectangle model the cross section is exactly
        // `height * spacing`, so any increase makes `area_new / height` exceed the
        // spacing and upstream's second growth branch is unreachable: growth always
        // keeps the spacing and raises the height.
        let f = Flow::new(0.45, 0.2, 0.4).unwrap();
        let area = f.mm3_per_mm().unwrap() as f32;
        assert!((f64::from(f.height() * f.spacing()) - f64::from(area)).abs() < 1e-7);
        let grown = f.with_cross_section(area * 1.5).unwrap();
        assert!((grown.spacing() - f.spacing()).abs() < EPS);
        assert!(grown.height() > f.height());
        assert!((grown.mm3_per_mm().unwrap() - f64::from(area) * 1.5).abs() < 1e-6);
    }

    #[test]
    fn flows_order_by_cross_section() {
        let thin = Flow::new(0.45, 0.2, 0.4).unwrap();
        let thick = Flow::new(0.65, 0.2, 0.4).unwrap();
        assert!(thin < thick);
    }

    #[test]
    fn extrusion_width_from_a_config() {
        use crate::print_config::{DynamicPrintConfig, FullPrintConfig};
        let cfg = FullPrintConfig::defaults();
        // `outer_wall_line_width` defaults to 0, so the fallback is `line_width`,
        // which itself defaults to 0 -> the role's automatic width.
        let nozzle = cfg.nozzle_diameter()[0] as f32;
        let w = extrusion_width("outer_wall_line_width", &cfg, 0).unwrap();
        assert_eq!(
            w,
            f64::from(Flow::auto_extrusion_width(FlowRole::Perimeter, nozzle))
        );

        // An explicit percentage resolves over the nozzle diameter.
        let mut dyn_cfg = DynamicPrintConfig::full_print_config();
        dyn_cfg.set_key_value(
            "outer_wall_line_width",
            ConfigOption::FloatOrPercent(FloatOrPercent::new(50., true)),
        );
        let w = extrusion_width("outer_wall_line_width", &dyn_cfg, 0).unwrap();
        assert!((w - f64::from(nozzle) * 0.5).abs() < 1e-9);
    }
}
