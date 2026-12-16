//! Port of libslic3r/Arachne/BeadingStrategy/WideningBeadingStrategy.{hpp,cpp}
//! (OrcaSlicer v2.3.2).

use crate::libslic3r::CoordT;

use super::{Beading, BeadingStrategy, BeadingStrategyBase, BeadingStrategyPtr};

/// `Slic3r::Arachne::WideningBeadingStrategy`.
///
/// Meta-strategy that widens a feature thinner than a single line up to
/// `min_output_width`, so that tiny pieces still get printed. Features thinner
/// than `min_input_width` are dropped entirely.
pub struct WideningBeadingStrategy {
    base: BeadingStrategyBase,
    parent: BeadingStrategyPtr,
    min_input_width: CoordT,
    min_output_width: CoordT,
}

impl WideningBeadingStrategy {
    pub fn new(parent: BeadingStrategyPtr, min_input_width: CoordT, min_output_width: CoordT) -> Self {
        // Upstream leaves `name` at whatever the parent had; only toString() is
        // overridden.
        let base = parent.base().clone();
        WideningBeadingStrategy {
            base,
            parent,
            min_input_width,
            min_output_width,
        }
    }
}

impl BeadingStrategy for WideningBeadingStrategy {
    fn base(&self) -> &BeadingStrategyBase {
        &self.base
    }

    fn to_string(&self) -> String {
        format!("Widening+{}", self.parent.to_string())
    }

    fn compute(&self, thickness: CoordT, bead_count: CoordT) -> Beading {
        // Note that `optimal_width` here is the *parent's* optimal width, copied
        // in by the constructor, exactly as upstream's copy-construction does.
        if thickness < self.base.optimal_width {
            let mut ret = Beading {
                total_thickness: thickness,
                ..Default::default()
            };
            if thickness >= self.min_input_width {
                ret.bead_widths
                    .push(CoordT::max(thickness, self.min_output_width));
                ret.toolpath_locations.push(thickness / 2);
                ret.left_over = 0;
            } else {
                ret.left_over = thickness;
            }
            ret
        } else {
            self.parent.compute(thickness, bead_count)
        }
    }

    fn get_optimal_thickness(&self, bead_count: CoordT) -> CoordT {
        self.parent.get_optimal_thickness(bead_count)
    }

    fn get_transition_thickness(&self, lower_bead_count: CoordT) -> CoordT {
        if lower_bead_count == 0 {
            self.min_input_width
        } else {
            self.parent.get_transition_thickness(lower_bead_count)
        }
    }

    fn get_optimal_bead_count(&self, thickness: CoordT) -> CoordT {
        if thickness < self.min_input_width {
            return 0;
        }
        let ret = self.parent.get_optimal_bead_count(thickness);
        if thickness >= self.min_input_width && ret < 1 {
            return 1;
        }
        ret
    }

    fn get_transitioning_length(&self, lower_bead_count: CoordT) -> CoordT {
        self.parent.get_transitioning_length(lower_bead_count)
    }

    fn get_transition_anchor_pos(&self, lower_bead_count: CoordT) -> f32 {
        self.parent.get_transition_anchor_pos(lower_bead_count)
    }

    fn get_nonlinear_thicknesses(&self, lower_bead_count: CoordT) -> Vec<CoordT> {
        let mut ret = vec![self.min_output_width];
        ret.extend(self.parent.get_nonlinear_thicknesses(lower_bead_count));
        ret
    }
}
