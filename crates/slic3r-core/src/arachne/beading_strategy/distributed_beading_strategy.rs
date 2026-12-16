//! Port of libslic3r/Arachne/BeadingStrategy/DistributedBeadingStrategy.{hpp,cpp}
//! (OrcaSlicer v2.3.2).

use crate::libslic3r::CoordT;

use super::{Beading, BeadingStrategy, BeadingStrategyBase};

/// `Slic3r::Arachne::DistributedBeadingStrategy`.
///
/// Chooses the wall count that deviates least from the optimal line width and
/// then distributes the lines evenly over the available thickness.
pub struct DistributedBeadingStrategy {
    base: BeadingStrategyBase,
    /// `(1 / distribution_radius)^2`.
    one_over_distribution_radius_squared: f32,
}

impl DistributedBeadingStrategy {
    /// `distribution_radius` is the radius, in number of beads, over which to
    /// distribute the discrepancy between the feature size and the optimal
    /// thickness.
    pub fn new(
        optimal_width: CoordT,
        default_transition_length: CoordT,
        transitioning_angle: f64,
        wall_split_middle_threshold: f64,
        wall_add_middle_threshold: f64,
        distribution_radius: i32,
    ) -> Self {
        let one_over_distribution_radius_squared = if distribution_radius >= 2 {
            let r = (distribution_radius - 1) as f32;
            1.0f32 / r * (1.0f32 / r)
        } else {
            1.0f32
        };
        let mut base = BeadingStrategyBase::new(
            optimal_width,
            wall_split_middle_threshold,
            wall_add_middle_threshold,
            default_transition_length,
            transitioning_angle,
        );
        base.name = "DistributedBeadingStrategy".to_string();
        DistributedBeadingStrategy {
            base,
            one_over_distribution_radius_squared,
        }
    }
}

impl BeadingStrategy for DistributedBeadingStrategy {
    fn base(&self) -> &BeadingStrategyBase {
        &self.base
    }

    fn compute(&self, thickness: CoordT, bead_count: CoordT) -> Beading {
        let mut ret = Beading {
            total_thickness: thickness,
            ..Default::default()
        };

        if bead_count > 2 {
            let to_be_divided = thickness - bead_count * self.base.optimal_width;
            let middle = (bead_count - 1) as f32 / 2.0;

            let get_weight = |bead_idx: CoordT| -> f32 {
                let dev_from_middle = bead_idx as f32 - middle;
                f32::max(
                    0.0,
                    1.0 - self.one_over_distribution_radius_squared * dev_from_middle * dev_from_middle,
                )
            };

            let weights: Vec<f32> = (0..bead_count).map(get_weight).collect();
            let total_weight: f32 = weights.iter().fold(0.0f32, |acc, w| acc + w);

            let mut accumulated_width: CoordT = 0;
            for bead_idx in 0..bead_count {
                let weight_fraction = weights[bead_idx as usize] / total_weight;
                let splitup_left_over_weight = (to_be_divided as f32 * weight_fraction) as CoordT;
                let width = if bead_idx == bead_count - 1 {
                    thickness - accumulated_width
                } else {
                    self.base.optimal_width + splitup_left_over_weight
                };

                // toolpath_locations is computed by halving the width, so it can
                // be off by one because of rounding errors.
                if bead_idx == 0 {
                    ret.toolpath_locations.push(width / 2);
                } else {
                    let prev_loc = *ret.toolpath_locations.last().unwrap();
                    let prev_width = *ret.bead_widths.last().unwrap();
                    ret.toolpath_locations.push(prev_loc + (prev_width + width) / 2);
                }
                ret.bead_widths.push(width);
                accumulated_width += width;
            }
            ret.left_over = 0;
            debug_assert_eq!(accumulated_width + ret.left_over, thickness);
        } else if bead_count == 2 {
            let outer_width = thickness / 2;
            ret.bead_widths.push(outer_width);
            ret.bead_widths.push(outer_width);
            ret.toolpath_locations.push(outer_width / 2);
            ret.toolpath_locations.push(thickness - outer_width / 2);
            ret.left_over = 0;
        } else if bead_count == 1 {
            let outer_width = thickness;
            ret.bead_widths.push(outer_width);
            ret.toolpath_locations.push(outer_width / 2);
            ret.left_over = 0;
        } else {
            ret.left_over = thickness;
        }

        debug_assert_eq!(
            ret.bead_widths.iter().sum::<CoordT>() + ret.left_over,
            thickness,
            "total bead width plus left over must equal the thickness"
        );

        ret
    }

    fn get_optimal_bead_count(&self, thickness: CoordT) -> CoordT {
        // How many lines we can fit in for sure.
        let naive_count = thickness / self.base.optimal_width;
        // Space left after fitting that many lines.
        let remainder = thickness - naive_count * self.base.optimal_width;
        let minimum_line_width = (self.base.optimal_width as f64
            * if naive_count % 2 == 1 {
                self.base.wall_split_middle_threshold
            } else {
                self.base.wall_add_middle_threshold
            }) as CoordT;
        // If there's enough space, fit an extra one.
        naive_count + CoordT::from(remainder >= minimum_line_width)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::libslic3r::scaled;

    fn strategy() -> DistributedBeadingStrategy {
        DistributedBeadingStrategy::new(scaled(0.45), scaled(0.4), 0.5, 0.5, 0.5, 2)
    }

    #[test]
    fn two_beads_split_the_thickness_in_half() {
        let s = strategy();
        let b = s.compute(scaled(0.9), 2);
        assert_eq!(b.bead_widths, vec![scaled(0.45), scaled(0.45)]);
        assert_eq!(
            b.toolpath_locations,
            vec![scaled(0.225), scaled(0.9) - scaled(0.225)]
        );
        assert_eq!(b.left_over, 0);
    }

    #[test]
    fn bead_widths_always_sum_to_the_thickness() {
        let s = strategy();
        for count in 0..8 {
            for thickness_mm in [0.1, 0.45, 0.9, 1.35, 2.0, 3.7] {
                let t = scaled(thickness_mm);
                let b = s.compute(t, count);
                assert_eq!(
                    b.bead_widths.iter().sum::<i64>() + b.left_over,
                    t,
                    "count {count} thickness {thickness_mm}"
                );
                assert_eq!(b.bead_widths.len(), b.toolpath_locations.len());
            }
        }
    }

    #[test]
    fn optimal_bead_count_follows_the_middle_thresholds() {
        let s = strategy();
        // Under half a line: no bead at all.
        assert_eq!(s.get_optimal_bead_count(scaled(0.2)), 0);
        // A bit over one optimal width but under 1.5: still one.
        assert_eq!(s.get_optimal_bead_count(scaled(0.5)), 1);
        // Past 1.5 optimal widths the second bead appears.
        assert_eq!(s.get_optimal_bead_count(scaled(0.7)), 2);
        assert_eq!(s.get_optimal_bead_count(scaled(0.9)), 2);
    }
}
