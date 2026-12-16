//! Port of libslic3r/Arachne/BeadingStrategy/OuterWallInsetBeadingStrategy.{hpp,cpp}
//! (OrcaSlicer v2.3.2).

use crate::libslic3r::CoordT;

use super::{Beading, BeadingStrategy, BeadingStrategyBase, BeadingStrategyPtr};

/// `Slic3r::Arachne::OuterWallInsetBeadingStrategy`.
///
/// Meta-strategy that insets the outer wall towards the inside of the model.
/// Orca allows a negative `outer_wall_offset` as well, so the factory only skips
/// this strategy when the offset is exactly zero.
pub struct OuterWallInsetBeadingStrategy {
    base: BeadingStrategyBase,
    parent: BeadingStrategyPtr,
    outer_wall_offset: CoordT,
}

impl OuterWallInsetBeadingStrategy {
    pub fn new(outer_wall_offset: CoordT, parent: BeadingStrategyPtr) -> Self {
        let mut base = parent.base().clone();
        // Upstream spells the name "OuterWallOfset..." (sic).
        base.name = "OuterWallOfsetBeadingStrategy".to_string();
        OuterWallInsetBeadingStrategy {
            base,
            parent,
            outer_wall_offset,
        }
    }
}

impl BeadingStrategy for OuterWallInsetBeadingStrategy {
    fn base(&self) -> &BeadingStrategyBase {
        &self.base
    }

    fn to_string(&self) -> String {
        format!("OuterWallOfsetBeadingStrategy+{}", self.parent.to_string())
    }

    fn get_optimal_thickness(&self, bead_count: CoordT) -> CoordT {
        self.parent.get_optimal_thickness(bead_count)
    }

    fn get_transition_thickness(&self, lower_bead_count: CoordT) -> CoordT {
        self.parent.get_transition_thickness(lower_bead_count)
    }

    fn get_optimal_bead_count(&self, thickness: CoordT) -> CoordT {
        self.parent.get_optimal_bead_count(thickness)
    }

    fn get_transitioning_length(&self, lower_bead_count: CoordT) -> CoordT {
        self.parent.get_transitioning_length(lower_bead_count)
    }

    fn compute(&self, thickness: CoordT, bead_count: CoordT) -> Beading {
        let mut ret = self.parent.compute(thickness, bead_count);

        // Actual count as represented by extant walls; don't count any potential
        // zero-width 'signaling' walls.
        let bead_count = ret.bead_widths.iter().filter(|w| **w > 0).count();

        // No need to apply any inset if there is just a single wall.
        if bead_count < 2 {
            return ret;
        }

        // Move the outer wall inside, never beyond the middle line.
        ret.toolpath_locations[0] =
            CoordT::min(ret.toolpath_locations[0] + self.outer_wall_offset, thickness / 2);
        ret
    }
}
