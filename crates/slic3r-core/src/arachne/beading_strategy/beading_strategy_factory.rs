//! Port of libslic3r/Arachne/BeadingStrategy/BeadingStrategyFactory.{hpp,cpp}
//! (OrcaSlicer v2.3.2).

use crate::libslic3r::CoordT;

use super::{
    BeadingStrategyPtr, DistributedBeadingStrategy, LimitedBeadingStrategy, OuterWallInsetBeadingStrategy,
    RedistributeBeadingStrategy, WideningBeadingStrategy,
};

/// The arguments of `BeadingStrategyFactory::makeStrategy`, with upstream's
/// default values. C++ default arguments have no Rust equivalent, so callers
/// build this struct with `..Default::default()`.
#[derive(Clone, Copy, Debug)]
pub struct BeadingStrategyParams {
    pub preferred_bead_width_outer: CoordT,
    pub preferred_bead_width_inner: CoordT,
    pub preferred_transition_length: CoordT,
    pub transitioning_angle: f64,
    pub print_thin_walls: bool,
    pub min_bead_width: CoordT,
    pub min_feature_size: CoordT,
    pub wall_split_middle_threshold: f64,
    pub wall_add_middle_threshold: f64,
    pub max_bead_count: CoordT,
    pub outer_wall_offset: CoordT,
    pub inward_distributed_center_wall_count: i32,
    pub minimum_variable_line_width: f64,
}

impl Default for BeadingStrategyParams {
    fn default() -> Self {
        // Upstream's default arguments; `scaled<coord_t>(0.0005)` is 500 scaled
        // units, i.e. 0.0005 mm -- a nonsense width that only exists so that the
        // signature has a default, every real caller passes its own.
        BeadingStrategyParams {
            preferred_bead_width_outer: crate::libslic3r::scaled(0.0005),
            preferred_bead_width_inner: crate::libslic3r::scaled(0.0005),
            preferred_transition_length: crate::libslic3r::scaled(0.0004),
            transitioning_angle: std::f64::consts::PI / 4.0,
            print_thin_walls: false,
            min_bead_width: 0,
            min_feature_size: 0,
            wall_split_middle_threshold: 0.5,
            wall_add_middle_threshold: 0.5,
            max_bead_count: 0,
            outer_wall_offset: 0,
            inward_distributed_center_wall_count: 2,
            minimum_variable_line_width: 0.5,
        }
    }
}

/// `BeadingStrategyFactory::makeStrategy(...)`.
///
/// The composition order matters: `LimitedBeadingStrategy` goes on last, since
/// it adds a zero-width marker wall that the other strategies must not touch.
pub fn make_strategy(p: BeadingStrategyParams) -> BeadingStrategyPtr {
    // Special case for a single external perimeter: large differences in bead
    // width between the outer and the other perimeters upset the strategies.
    let optimal_width = if p.max_bead_count <= 2 {
        p.preferred_bead_width_outer
    } else {
        p.preferred_bead_width_inner
    };

    let mut ret: BeadingStrategyPtr = Box::new(DistributedBeadingStrategy::new(
        optimal_width,
        p.preferred_transition_length,
        p.transitioning_angle,
        p.wall_split_middle_threshold,
        p.wall_add_middle_threshold,
        p.inward_distributed_center_wall_count,
    ));

    ret = Box::new(RedistributeBeadingStrategy::new(
        p.preferred_bead_width_outer,
        p.minimum_variable_line_width,
        ret,
    ));

    if p.print_thin_walls {
        ret = Box::new(WideningBeadingStrategy::new(
            ret,
            p.min_feature_size,
            p.min_bead_width,
        ));
    }
    // Orca allows a negative outer_wall_offset here.
    if p.outer_wall_offset != 0 {
        ret = Box::new(OuterWallInsetBeadingStrategy::new(p.outer_wall_offset, ret));
    }

    Box::new(LimitedBeadingStrategy::new(p.max_bead_count, ret))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::libslic3r::scaled;

    fn two_wall_strategy() -> BeadingStrategyPtr {
        make_strategy(BeadingStrategyParams {
            preferred_bead_width_outer: scaled(0.45),
            preferred_bead_width_inner: scaled(0.45),
            preferred_transition_length: scaled(0.4),
            transitioning_angle: std::f64::consts::PI / 4.0,
            print_thin_walls: true,
            min_bead_width: scaled(0.34),
            min_feature_size: scaled(0.1),
            wall_split_middle_threshold: 0.5,
            wall_add_middle_threshold: 0.5,
            max_bead_count: 4,
            outer_wall_offset: 0,
            inward_distributed_center_wall_count: 2,
            minimum_variable_line_width: 0.5,
        })
    }

    #[test]
    fn strategy_stack_is_composed_in_upstream_order() {
        let s = two_wall_strategy();
        assert_eq!(
            s.to_string(),
            "LimitedBeadingStrategy+Widening+RedistributeBeadingStrategy+DistributedBeadingStrategy"
        );
    }

    #[test]
    fn limited_strategy_emits_a_zero_width_marker_bead_when_the_limit_bites() {
        let s = two_wall_strategy();
        // Much thicker than 4 * 0.45: the wall count is capped and the marker
        // bead appears.
        let thickness = scaled(20.0);
        let beading = s.compute(thickness, s.get_optimal_bead_count(thickness));
        assert!(beading.bead_widths.contains(&0));
        assert_eq!(beading.bead_widths.len(), beading.toolpath_locations.len());
        assert_eq!(beading.total_thickness, thickness);
    }

    #[test]
    fn thin_feature_gets_a_single_widened_bead() {
        let s = two_wall_strategy();
        // 0.2 mm is below the optimal width but above min_feature_size, so the
        // Widening strategy produces one bead of at least min_bead_width.
        let thickness = scaled(0.2);
        let count = s.get_optimal_bead_count(thickness);
        assert_eq!(count, 1);
        let beading = s.compute(thickness, count);
        assert_eq!(beading.bead_widths.len(), 1);
        assert_eq!(beading.bead_widths[0], scaled(0.34));
        assert_eq!(beading.toolpath_locations[0], thickness / 2);
    }

    #[test]
    fn features_below_min_feature_size_produce_no_beads() {
        let s = two_wall_strategy();
        assert_eq!(s.get_optimal_bead_count(scaled(0.05)), 0);
    }
}
