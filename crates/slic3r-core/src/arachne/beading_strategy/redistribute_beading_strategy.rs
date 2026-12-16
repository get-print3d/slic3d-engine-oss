//! Port of libslic3r/Arachne/BeadingStrategy/RedistributeBeadingStrategy.{hpp,cpp}
//! (OrcaSlicer v2.3.2).

use crate::libslic3r::CoordT;

use super::{Beading, BeadingStrategy, BeadingStrategyBase, BeadingStrategyPtr};

/// `Slic3r::Arachne::RedistributeBeadingStrategy`.
///
/// Meta-strategy that keeps the outer wall at a constant width by only applying
/// the parent strategy to the inner walls. This deviates from the original paper
/// but generally prints better: the outer wall does not react to changes in the
/// inner walls.
pub struct RedistributeBeadingStrategy {
    base: BeadingStrategyBase,
    parent: BeadingStrategyPtr,
    optimal_width_outer: CoordT,
    minimum_variable_line_ratio: f64,
}

impl RedistributeBeadingStrategy {
    pub fn new(
        optimal_width_outer: CoordT,
        minimum_variable_line_ratio: f64,
        parent: BeadingStrategyPtr,
    ) -> Self {
        let mut base = parent.base().clone();
        base.name = "RedistributeBeadingStrategy".to_string();
        RedistributeBeadingStrategy {
            base,
            parent,
            optimal_width_outer,
            minimum_variable_line_ratio,
        }
    }
}

impl BeadingStrategy for RedistributeBeadingStrategy {
    fn base(&self) -> &BeadingStrategyBase {
        &self.base
    }

    fn to_string(&self) -> String {
        format!("RedistributeBeadingStrategy+{}", self.parent.to_string())
    }

    fn get_optimal_thickness(&self, bead_count: CoordT) -> CoordT {
        let inner_bead_count = CoordT::max(0, bead_count - 2);
        let outer_bead_count = bead_count - inner_bead_count;
        self.parent.get_optimal_thickness(inner_bead_count) + self.optimal_width_outer * outer_bead_count
    }

    fn get_transition_thickness(&self, lower_bead_count: CoordT) -> CoordT {
        match lower_bead_count {
            0 => (self.minimum_variable_line_ratio * self.optimal_width_outer as f64) as CoordT,
            1 => {
                ((1.0 + self.parent.get_split_middle_threshold()) * self.optimal_width_outer as f64) as CoordT
            }
            _ => self.parent.get_transition_thickness(lower_bead_count - 2) + 2 * self.optimal_width_outer,
        }
    }

    fn get_optimal_bead_count(&self, thickness: CoordT) -> CoordT {
        if (thickness as f64) < self.minimum_variable_line_ratio * self.optimal_width_outer as f64 {
            return 0;
        }
        if thickness <= 2 * self.optimal_width_outer {
            return if (thickness as f64)
                > (1.0 + self.parent.get_split_middle_threshold()) * self.optimal_width_outer as f64
            {
                2
            } else {
                1
            };
        }
        self.parent
            .get_optimal_bead_count(thickness - 2 * self.optimal_width_outer)
            + 2
    }

    fn get_transitioning_length(&self, lower_bead_count: CoordT) -> CoordT {
        self.parent.get_transitioning_length(lower_bead_count)
    }

    fn get_transition_anchor_pos(&self, lower_bead_count: CoordT) -> f32 {
        self.parent.get_transition_anchor_pos(lower_bead_count)
    }

    fn compute(&self, thickness: CoordT, bead_count: CoordT) -> Beading {
        let mut ret = Beading::default();

        // Take care of all situations in which no lines are produced.
        if bead_count == 0
            || (thickness as f64) < self.minimum_variable_line_ratio * self.optimal_width_outer as f64
        {
            ret.left_over = thickness;
            ret.total_thickness = thickness;
            return ret;
        }

        // Compute the beadings of the inner walls, if any.
        let inner_bead_count = bead_count - 2;
        let inner_thickness = thickness - 2 * self.optimal_width_outer;
        if inner_bead_count > 0 && inner_thickness > 0 {
            ret = self.parent.compute(inner_thickness, inner_bead_count);
            for toolpath_location in ret.toolpath_locations.iter_mut() {
                *toolpath_location += self.optimal_width_outer;
            }
        }

        // Insert the outer wall(s) around the previously computed inner wall(s),
        // which may be empty.
        let actual_outer_thickness = if bead_count > 2 {
            CoordT::min(thickness / 2, self.optimal_width_outer)
        } else {
            thickness / bead_count
        };
        ret.bead_widths.insert(0, actual_outer_thickness);
        ret.toolpath_locations.insert(0, actual_outer_thickness / 2);
        if bead_count > 1 {
            ret.bead_widths.push(actual_outer_thickness);
            ret.toolpath_locations
                .push(thickness - actual_outer_thickness / 2);
        }

        // Ensure correct total and left over thickness.
        ret.total_thickness = thickness;
        ret.left_over = thickness - ret.bead_widths.iter().sum::<CoordT>();
        ret
    }
}
