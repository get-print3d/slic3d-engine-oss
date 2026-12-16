//! Port of libslic3r/Arachne/BeadingStrategy/LimitedBeadingStrategy.{hpp,cpp}
//! (OrcaSlicer v2.3.2).

use crate::libslic3r::{scaled, CoordT};

use super::{Beading, BeadingStrategy, BeadingStrategyBase, BeadingStrategyPtr};

/// `Slic3r::Arachne::LimitedBeadingStrategy`.
///
/// Meta-strategy limiting the wall thickness to `max_bead_count` beads. When the
/// limit bites it emits one extra bead of **zero** width, which marks the border
/// of the walled area; `WallToolPaths::separateOutInnerContour` later turns the
/// zero-width inset into the inner contour, so the marker must survive
/// untouched -- which is why the factory applies this strategy last.
pub struct LimitedBeadingStrategy {
    base: BeadingStrategyBase,
    max_bead_count: CoordT,
    parent: BeadingStrategyPtr,
}

impl LimitedBeadingStrategy {
    pub fn new(max_bead_count: CoordT, parent: BeadingStrategyPtr) -> Self {
        // Upstream logs "LimitedBeadingStrategy with odd bead count is odd
        // indeed!" for an odd max_bead_count; we have no logger here.
        let base = parent.base().clone();
        LimitedBeadingStrategy {
            base,
            max_bead_count,
            parent,
        }
    }
}

impl BeadingStrategy for LimitedBeadingStrategy {
    fn base(&self) -> &BeadingStrategyBase {
        &self.base
    }

    fn to_string(&self) -> String {
        format!("LimitedBeadingStrategy+{}", self.parent.to_string())
    }

    fn get_transitioning_length(&self, lower_bead_count: CoordT) -> CoordT {
        self.parent.get_transitioning_length(lower_bead_count)
    }

    fn get_transition_anchor_pos(&self, lower_bead_count: CoordT) -> f32 {
        self.parent.get_transition_anchor_pos(lower_bead_count)
    }

    fn compute(&self, thickness: CoordT, bead_count: CoordT) -> Beading {
        if bead_count <= self.max_bead_count {
            let mut ret = self.parent.compute(thickness, bead_count);
            let bead_count = ret.toolpath_locations.len() as CoordT;

            if bead_count % 2 == 0 && bead_count == self.max_bead_count {
                let half = (self.max_bead_count / 2) as usize;
                let innermost_toolpath_location = ret.toolpath_locations[half - 1];
                let innermost_toolpath_width = ret.bead_widths[half - 1];
                ret.toolpath_locations
                    .insert(half, innermost_toolpath_location + innermost_toolpath_width / 2);
                ret.bead_widths.insert(half, 0);
            }
            return ret;
        }
        debug_assert_eq!(bead_count, self.max_bead_count + 1);

        let optimal_thickness = self.parent.get_optimal_thickness(self.max_bead_count);
        let mut ret = self.parent.compute(optimal_thickness, self.max_bead_count);
        let bead_count = ret.toolpath_locations.len() as CoordT;
        ret.left_over += thickness - ret.total_thickness;
        ret.total_thickness = thickness;

        // Enforce symmetry.
        if bead_count % 2 == 1 {
            let mid = (bead_count / 2) as usize;
            ret.toolpath_locations[mid] = thickness / 2;
            ret.bead_widths[mid] = thickness - optimal_thickness;
        }
        for bead_idx in 0..(bead_count + 1) / 2 {
            let hi = (bead_count - 1 - bead_idx) as usize;
            ret.toolpath_locations[hi] = thickness - ret.toolpath_locations[bead_idx as usize];
        }

        // Create a "fake" inner wall with 0 width to mark the edge of the walled
        // area. Other structures use it to fill the area adjacent to the
        // variable-width walls.
        let half = (self.max_bead_count / 2) as usize;
        let mut innermost_toolpath_location = ret.toolpath_locations[half - 1];
        let mut innermost_toolpath_width = ret.bead_widths[half - 1];
        ret.toolpath_locations
            .insert(half, innermost_toolpath_location + innermost_toolpath_width / 2);
        ret.bead_widths.insert(half, 0);

        // Symmetry on both sides. Symmetry is guaranteed because this code is
        // reached only when bead_count > max_bead_count.
        let opposite_bead = (bead_count - (self.max_bead_count / 2 - 1)) as usize;
        innermost_toolpath_location = ret.toolpath_locations[opposite_bead];
        innermost_toolpath_width = ret.bead_widths[opposite_bead];
        ret.toolpath_locations.insert(
            opposite_bead,
            innermost_toolpath_location - innermost_toolpath_width / 2,
        );
        ret.bead_widths.insert(opposite_bead, 0);

        ret
    }

    fn get_optimal_thickness(&self, bead_count: CoordT) -> CoordT {
        if bead_count <= self.max_bead_count {
            return self.parent.get_optimal_thickness(bead_count);
        }
        debug_assert!(false, "getOptimalThickness beyond the bead count limit");
        scaled(1000.) // 1 meter (Cura was returning 10 meter)
    }

    fn get_transition_thickness(&self, lower_bead_count: CoordT) -> CoordT {
        if lower_bead_count < self.max_bead_count {
            return self.parent.get_transition_thickness(lower_bead_count);
        }
        if lower_bead_count == self.max_bead_count {
            return self.parent.get_optimal_thickness(lower_bead_count + 1) - scaled(0.01);
        }
        debug_assert!(false, "getTransitionThickness beyond the bead count limit");
        scaled(900.) // 0.9 meter
    }

    fn get_optimal_bead_count(&self, thickness: CoordT) -> CoordT {
        let parent_bead_count = self.parent.get_optimal_bead_count(thickness);
        if parent_bead_count <= self.max_bead_count {
            self.parent.get_optimal_bead_count(thickness)
        } else if parent_bead_count == self.max_bead_count + 1 {
            if thickness < self.parent.get_optimal_thickness(self.max_bead_count + 1) - scaled(0.01) {
                self.max_bead_count
            } else {
                self.max_bead_count + 1
            }
        } else {
            self.max_bead_count + 1
        }
    }
}
