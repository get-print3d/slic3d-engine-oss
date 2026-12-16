//! Port of the `Wipe` half of libslic3r/GCode.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! `Wipe` stores the path the nozzle walks back over while retracting, so that
//! the retraction happens along already-printed material instead of over open
//! air.
//!
//! The wipe *tower*'s exporter half, `WipeTowerIntegration`, lives in
//! `gcode::export::wipe_tower_integration`: upstream's class is a friend of
//! `GCode` and reaches into its private state.

use crate::libslic3r::{unscale, CoordT, EPSILON};
use crate::multipoint::MultiPoint;
use crate::point::Point;
use crate::polyline::Polyline;

/// `class Wipe`.
#[derive(Debug, Clone, Default)]
pub struct Wipe {
    /// `Wipe::enable`: set when any extruder has `wipe` turned on.
    pub enable: bool,
    /// `Wipe::path`: the (already reversed) path to wipe along.
    pub path: Polyline,
}

/// `Wipe::RetractionValues`: how the configured retraction length is split
/// between the move before the wipe and the move during it.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct RetractionValues {
    pub retract_length_before_wipe: f64,
    pub retract_length_during_wipe: f64,
}

impl Wipe {
    /// `Wipe::has_path()`.
    pub fn has_path(&self) -> bool {
        !self.path.points.is_empty()
    }

    /// `Wipe::reset_path()`.
    pub fn reset_path(&mut self) {
        self.path = Polyline::default();
    }

    /// `Wipe::calculateWipeRetractionLengths(gcodegen, toolchange)`.
    ///
    /// Splits the retraction between the move *before* the wipe and the move
    /// *during* it. `retract_before_wipe` (already clamped into `<0, 1>` by
    /// [`crate::gcode::extruder::Extruder::retract_before_wipe`]) sets the
    /// nominal split, and Orca then moves any excess back in front of the wipe
    /// so that the part retracted during the wipe still respects the filament's
    /// `retraction_speed` over the wipe's own duration.
    ///
    /// The caller supplies what upstream reads off `gcodegen`: `last_pos`
    /// (which replaces the stored path's first point), the scaled
    /// `wipe_distance`, and the wipe speed in mm/s.
    #[allow(clippy::too_many_arguments)]
    pub fn calculate_wipe_retraction_lengths(
        &self,
        last_pos: Point,
        retraction_length: f64,
        retract_before_wipe: f64,
        wipe_dist_scaled: f64,
        retraction_speed: f64,
        wipe_speed: f64,
    ) -> RetractionValues {
        // Initialise the remaining retraction amount with the full amount.
        let mut retraction_length_remaining = retraction_length;
        // Nothing to retract: return early.
        if retraction_length_remaining <= EPSILON {
            return RetractionValues::default();
        }
        // The user's "retract before wipe" share. Any excess retraction that has
        // to happen before the wipe is added to it below.
        let mut retraction_before_wipe = retraction_length_remaining * retract_before_wipe;
        retraction_length_remaining -= retraction_before_wipe;
        if retraction_length_remaining <= EPSILON {
            return RetractionValues {
                retract_length_before_wipe: retraction_before_wipe,
                retract_length_during_wipe: 0.,
            };
        }

        let wipe_speed = wipe_speed.max(10.0);
        let wipe_path = self.wipe_path_from(last_pos);
        let wipe_path_length = wipe_path.length().min(wipe_dist_scaled);

        // The maximum retraction the wipe move itself has time for.
        let retraction_during_wipe = retraction_speed * unscale(wipe_path_length as CoordT) / wipe_speed;
        if retraction_during_wipe <= EPSILON {
            // Too small to be worth splitting: retract everything up front.
            return RetractionValues {
                retract_length_before_wipe: retraction_before_wipe,
                retract_length_during_wipe: 0.,
            };
        }
        if retraction_during_wipe - retraction_length_remaining > EPSILON {
            // The wipe has time for more than is left: spend the remainder on it.
            return RetractionValues {
                retract_length_before_wipe: retraction_before_wipe,
                retract_length_during_wipe: retraction_length_remaining,
            };
        }
        // Otherwise move the difference in front of the wipe.
        retraction_before_wipe += retraction_length_remaining - retraction_during_wipe;
        RetractionValues {
            retract_length_before_wipe: retraction_before_wipe,
            retract_length_during_wipe: retraction_during_wipe,
        }
    }

    /// The `Polyline wipe_path = {last_pos}; wipe_path.append(this->path.points.begin() + 1, ...)`
    /// both `calculateWipeRetractionLengths` and `wipe` build: the stored path
    /// with its first point replaced by the nozzle's actual position, which may
    /// differ from it after loop clipping.
    pub fn wipe_path_from(&self, last_pos: Point) -> Polyline {
        let mut wipe_path = Polyline::new();
        wipe_path.append_point(last_pos);
        if self.path.points.len() > 1 {
            wipe_path.append_slice(&self.path.points[1..]);
        }
        wipe_path
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::point::Point;

    #[test]
    fn has_path_and_reset() {
        let mut w = Wipe::default();
        assert!(!w.has_path());
        w.path = Polyline {
            fitting_result: Vec::new(),
            points: vec![Point::new_scale(0., 0.), Point::new_scale(1., 0.)],
        };
        assert!(w.has_path());
        w.reset_path();
        assert!(!w.has_path());
    }

    /// A wipe path long enough that the wipe move has time for the whole
    /// remainder: the split is exactly `retract_before_wipe`.
    fn long_path_wipe() -> Wipe {
        Wipe {
            enable: true,
            path: Polyline {
                fitting_result: Vec::new(),
                points: vec![Point::new_scale(0., 0.), Point::new_scale(20., 0.)],
            },
        }
    }

    #[test]
    fn retraction_split_follows_retract_before_wipe() {
        let w = long_path_wipe();
        // 2 mm of wipe at 30 mm/s takes 0.067 s, which at 30 mm/s of retraction
        // is 2 mm -- more than the 0.24 mm left over, so all of it is spent on
        // the wipe.
        let v = w.calculate_wipe_retraction_lengths(
            Point::new_scale(0., 0.),
            0.8,
            0.70,
            crate::libslic3r::scale_(2.),
            30.,
            30.,
        );
        assert!((v.retract_length_before_wipe - 0.56).abs() < 1e-12);
        assert!((v.retract_length_during_wipe - 0.24).abs() < 1e-12);
    }

    #[test]
    fn a_full_retract_before_wipe_leaves_nothing_for_the_wipe() {
        let w = long_path_wipe();
        let v = w.calculate_wipe_retraction_lengths(
            Point::new_scale(0., 0.),
            0.8,
            1.0,
            crate::libslic3r::scale_(2.),
            30.,
            30.,
        );
        assert_eq!(v.retract_length_before_wipe, 0.8);
        assert_eq!(v.retract_length_during_wipe, 0.);
    }

    /// The excess the wipe has no time for is moved back in front of it, so the
    /// two halves still sum to the full retraction length.
    #[test]
    fn a_short_wipe_pushes_the_excess_in_front_of_itself() {
        let w = long_path_wipe();
        // 0.1 mm of wipe at 30 mm/s lasts 0.0033 s; at 30 mm/s of retraction
        // that is only 0.1 mm, so 0.14 of the 0.24 mm remainder moves forward.
        let v = w.calculate_wipe_retraction_lengths(
            Point::new_scale(0., 0.),
            0.8,
            0.70,
            crate::libslic3r::scale_(0.1),
            30.,
            30.,
        );
        assert!((v.retract_length_during_wipe - 0.1).abs() < 1e-9, "{v:?}");
        assert!(
            (v.retract_length_before_wipe + v.retract_length_during_wipe - 0.8).abs() < 1e-9,
            "{v:?}"
        );
    }

    /// The stored path's first point is replaced by the nozzle's real position.
    #[test]
    fn the_wipe_path_starts_at_the_current_position() {
        let w = long_path_wipe();
        let p = w.wipe_path_from(Point::new_scale(1., 1.));
        assert_eq!(p.points[0], Point::new_scale(1., 1.));
        assert_eq!(p.points[1], Point::new_scale(20., 0.));
        assert_eq!(p.points.len(), 2);
    }
}
