//! Port of libslic3r/Arachne/BeadingStrategy/ (OrcaSlicer v2.3.2).
//!
//! Upstream models the strategies as a class hierarchy with `std::unique_ptr`
//! parents (`LimitedBeadingStrategy(WideningBeadingStrategy(...))` and so on).
//! Here `BeadingStrategy` is a trait object (`BeadingStrategyPtr =
//! Box<dyn BeadingStrategy>`) and the meta-strategies own their parent the same
//! way, so `BeadingStrategyFactory::makeStrategy` composes identically.
//!
//! One structural note: upstream's meta-strategies copy-construct
//! `BeadingStrategy(*parent)` to inherit `optimal_width`,
//! `wall_split_middle_threshold`, `wall_add_middle_threshold`,
//! `default_transition_length` and `transitioning_angle` from their parent. Here
//! that is a [`BeadingStrategyBase`] field copied out of the parent, which has
//! the same effect: `WideningBeadingStrategy::compute` reads the *parent's*
//! `optimal_width`, not its own notion of one.

pub mod beading_strategy_factory;
pub mod distributed_beading_strategy;
pub mod limited_beading_strategy;
pub mod outer_wall_inset_beading_strategy;
pub mod redistribute_beading_strategy;
pub mod widening_beading_strategy;

use crate::libslic3r::{scaled, CoordT, PI};

pub use beading_strategy_factory::make_strategy;
pub use distributed_beading_strategy::DistributedBeadingStrategy;
pub use limited_beading_strategy::LimitedBeadingStrategy;
pub use outer_wall_inset_beading_strategy::OuterWallInsetBeadingStrategy;
pub use redistribute_beading_strategy::RedistributeBeadingStrategy;
pub use widening_beading_strategy::WideningBeadingStrategy;

/// `Slic3r::Arachne::pi_div(div)`.
#[inline]
pub fn pi_div(div: f64) -> f64 {
    PI / div
}

/// `BeadingStrategy::Beading`: how a given horizontal model thickness is
/// covered with beads.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Beading {
    pub total_thickness: CoordT,
    /// The line width of each bead, from the outer inset inward.
    pub bead_widths: Vec<CoordT>,
    /// The distance of each bead's toolpath from the outline.
    pub toolpath_locations: Vec<CoordT>,
    /// The distance not covered by any bead; gap area.
    pub left_over: CoordT,
}

/// The data every `BeadingStrategy` carries, i.e. the protected members of the
/// upstream base class.
#[derive(Clone, Debug)]
pub struct BeadingStrategyBase {
    pub name: String,
    /// Optimal bead width, the nominal width of the walls in ideal circumstances.
    pub optimal_width: CoordT,
    /// Threshold at which a middle wall is split into two, as a ratio of the
    /// optimal wall width.
    pub wall_split_middle_threshold: f64,
    /// Threshold at which a new middle wall is added between an even number of
    /// walls, as a ratio of the optimal wall width.
    pub wall_add_middle_threshold: f64,
    /// The length of the region over which to smoothly transfer between bead
    /// counts.
    pub default_transition_length: CoordT,
    /// The maximum angle between outline segments below which transitions are
    /// added. Equals 180 degrees minus the "limit bisector angle" of the paper.
    pub transitioning_angle: f64,
}

impl BeadingStrategyBase {
    /// `BeadingStrategy::BeadingStrategy(...)`.
    pub fn new(
        optimal_width: CoordT,
        wall_split_middle_threshold: f64,
        wall_add_middle_threshold: f64,
        default_transition_length: CoordT,
        transitioning_angle: f64,
    ) -> Self {
        BeadingStrategyBase {
            name: "Unknown".to_string(),
            optimal_width,
            wall_split_middle_threshold,
            wall_add_middle_threshold,
            default_transition_length,
            transitioning_angle,
        }
    }
}

/// `Slic3r::Arachne::BeadingStrategy`.
///
/// `compute` and `get_optimal_bead_count` are the pure virtuals; everything else
/// has the base-class implementation as a default method.
pub trait BeadingStrategy: Send + Sync {
    /// The strategy's own copy of the base-class members.
    fn base(&self) -> &BeadingStrategyBase;

    /// `BeadingStrategy::compute(thickness, bead_count)`.
    fn compute(&self, thickness: CoordT, bead_count: CoordT) -> Beading;

    /// `BeadingStrategy::getOptimalBeadCount(thickness)`.
    fn get_optimal_bead_count(&self, thickness: CoordT) -> CoordT;

    /// `BeadingStrategy::getOptimalThickness(bead_count)`.
    fn get_optimal_thickness(&self, bead_count: CoordT) -> CoordT {
        self.base().optimal_width * bead_count
    }

    /// `BeadingStrategy::getTransitionThickness(lower_bead_count)`.
    fn get_transition_thickness(&self, lower_bead_count: CoordT) -> CoordT {
        let lower_ideal_width = self.get_optimal_thickness(lower_bead_count);
        let higher_ideal_width = self.get_optimal_thickness(lower_bead_count + 1);
        let threshold = if lower_bead_count % 2 == 1 {
            self.base().wall_split_middle_threshold
        } else {
            self.base().wall_add_middle_threshold
        };
        lower_ideal_width + (threshold * (higher_ideal_width - lower_ideal_width) as f64) as CoordT
    }

    /// `BeadingStrategy::getTransitioningLength(lower_bead_count)`.
    fn get_transitioning_length(&self, lower_bead_count: CoordT) -> CoordT {
        if lower_bead_count == 0 {
            return scaled(0.01);
        }
        self.base().default_transition_length
    }

    /// `BeadingStrategy::getTransitionAnchorPos(lower_bead_count)`.
    fn get_transition_anchor_pos(&self, lower_bead_count: CoordT) -> f32 {
        let lower_optimum = self.get_optimal_thickness(lower_bead_count);
        let transition_point = self.get_transition_thickness(lower_bead_count);
        let upper_optimum = self.get_optimal_thickness(lower_bead_count + 1);
        1.0 - (transition_point - lower_optimum) as f32 / (upper_optimum - lower_optimum) as f32
    }

    /// `BeadingStrategy::getNonlinearThicknesses(lower_bead_count)`: thicknesses
    /// at which `compute` bends, ordered from lower to higher.
    fn get_nonlinear_thicknesses(&self, _lower_bead_count: CoordT) -> Vec<CoordT> {
        Vec::new()
    }

    /// `BeadingStrategy::toString()`.
    fn to_string(&self) -> String {
        self.base().name.clone()
    }

    /// `BeadingStrategy::getSplitMiddleThreshold()`.
    fn get_split_middle_threshold(&self) -> f64 {
        self.base().wall_split_middle_threshold
    }

    /// `BeadingStrategy::getTransitioningAngle()`.
    fn get_transitioning_angle(&self) -> f64 {
        self.base().transitioning_angle
    }
}

/// `Slic3r::Arachne::BeadingStrategyPtr`.
pub type BeadingStrategyPtr = Box<dyn BeadingStrategy>;
