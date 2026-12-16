//! Port of libslic3r/GCode/SpiralVase.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! The vase-mode post-processor. It rewrites a layer's G-code so that Z rises
//! continuously across the layer instead of stepping at the layer change,
//! turning a stack of loops into one helix.
//!
//! This post-processor relies on several assumptions:
//!
//! * all layers are processed through it, including those that are not supposed
//!   to be transformed, so that the reader's XY position stays up to date;
//! * each call covers a full layer, with a single Z move at its beginning;
//! * each layer is a suitable single complete loop;
//! * loops were not clipped before calling this.
//!
//! Ported in full, including the smooth-spiral XY interpolation against the
//! previous layer and the transition-in / transition-out flow ramps. The
//! upstream `FIXME` about tapering only working with relative E distances is
//! preserved as the `use_relative_e_distances` guard on both ramps.

use crate::gcode::gcode_reader::{GCodeLine, GCodeReader, E, X, Y, Z};
use crate::print_config::PrintConfig;

/// `SpiralVase::SpiralPoint`.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SpiralPoint {
    pub x: f32,
    pub y: f32,
}

impl SpiralPoint {
    pub fn new(x: f32, y: f32) -> Self {
        Self { x, y }
    }
}

/// `SpiralVaseHelpers::distance(a, b)`.
fn distance(a: SpiralPoint, b: SpiralPoint) -> f32 {
    ((a.x - b.x).powi(2) + (a.y - b.y).powi(2)).sqrt()
}

/// `SpiralVaseHelpers::subtract(a, b)`.
fn subtract(a: SpiralPoint, b: SpiralPoint) -> SpiralPoint {
    SpiralPoint::new(a.x - b.x, a.y - b.y)
}

/// `SpiralVaseHelpers::add(a, b)`.
fn add(a: SpiralPoint, b: SpiralPoint) -> SpiralPoint {
    SpiralPoint::new(a.x + b.x, a.y + b.y)
}

/// `SpiralVaseHelpers::scale(a, factor)`.
fn scale(a: SpiralPoint, factor: f32) -> SpiralPoint {
    SpiralPoint::new(a.x * factor, a.y * factor)
}

/// `SpiralVaseHelpers::dot(a, b)`.
fn dot(a: SpiralPoint, b: SpiralPoint) -> f32 {
    a.x * b.x + a.y * b.y
}

/// `SpiralVaseHelpers::nearest_point_on_line(c, a, b, dist)`: the point on the
/// segment `ab` closest to `c`, and its distance from `c`.
fn nearest_point_on_line(c: SpiralPoint, a: SpiralPoint, b: SpiralPoint) -> (SpiralPoint, f32) {
    let ab = subtract(b, a);
    let ca = subtract(c, a);
    // Upstream does not guard against a zero-length segment; `dot(ab, ab) == 0`
    // yields a NaN `t` there, which then loses every `<` comparison in
    // `nearest_point_on_lines`. Clamping first reproduces that outcome without
    // the NaN.
    let denom = dot(ab, ab);
    let t = if denom == 0. { 0. } else { dot(ca, ab) / denom };
    let t = t.clamp(0., 1.);
    let closest = add(a, scale(ab, t));
    (closest, distance(c, closest))
}

/// `SpiralVaseHelpers::nearest_point_on_lines(p, points, found, dist)`: given
/// the polyline `points`, the closest point to `p` on any of its segments.
fn nearest_point_on_lines(p: SpiralPoint, points: &[SpiralPoint]) -> Option<(SpiralPoint, f32)> {
    if points.len() < 2 {
        return None;
    }
    let mut min = f32::MAX;
    let mut closest = SpiralPoint::new(0., 0.);
    let mut found = false;
    for w in points.windows(2) {
        let (current, current_dist) = nearest_point_on_line(p, w[0], w[1]);
        if current_dist < min {
            min = current_dist;
            closest = current;
            found = true;
        }
    }
    found.then_some((closest, min))
}

/// `class SpiralVase`.
pub struct SpiralVase {
    config: PrintConfig,
    reader: GCodeReader,
    max_xy_smoothing: f32,
    enabled: bool,
    /// First spiral vase layer: the layer height has to be ramped up from zero
    /// to the target layer height.
    transition_layer: bool,
    /// Whether to interpolate XY with the previous layer, which removes the
    /// seam at layer changes.
    smooth_spiral: bool,
    previous_layer: Option<Vec<SpiralPoint>>,
}

impl SpiralVase {
    /// `SpiralVase::SpiralVase(config)`.
    pub fn new(config: PrintConfig, reader_config: crate::gcode::gcode_reader::GCodeReaderConfig) -> Self {
        let mut reader = GCodeReader::new();
        *reader.z_mut() = config.z_offset() as f32;
        reader.apply_config(&reader_config);
        let smooth_spiral = config.spiral_mode_smooth();
        Self {
            config,
            reader,
            max_xy_smoothing: 0.,
            enabled: false,
            transition_layer: false,
            smooth_spiral,
            previous_layer: None,
        }
    }

    /// `SpiralVase::enable(en)`.
    pub fn enable(&mut self, en: bool) {
        self.transition_layer = en && !self.enabled;
        self.enabled = en;
    }

    /// `SpiralVase::set_max_xy_smoothing(max)`.
    pub fn set_max_xy_smoothing(&mut self, max: f32) {
        self.max_xy_smoothing = max;
    }

    /// `SpiralVase::process_layer(gcode, last_layer)`.
    pub fn process_layer(&mut self, gcode: &str, last_layer: bool) -> String {
        // If we're not going to modify the G-code, just feed it to the reader
        // in order to update positions.
        if !self.enabled {
            self.reader.parse_buffer_silent(gcode);
            return gcode.to_string();
        }

        // Get the total XY length of this layer by summing all extrusion moves.
        let mut total_layer_length = 0.0f32;
        let mut layer_height = 0.0f32;
        let mut z = 0.0f32;
        {
            // FIXME (upstream) Performance warning: this copies the reader's config.
            let mut r = self.reader.clone();
            let mut set_z = false;
            r.parse_buffer(gcode, |reader, line| {
                if line.cmd_is("G1") {
                    if line.extruding(reader) {
                        total_layer_length += line.dist_xy(reader);
                    } else if line.has(Z) {
                        layer_height += line.dist_z(reader);
                        if !set_z {
                            z = line.new_z(reader);
                            set_z = true;
                        }
                    }
                }
            });
        }
        // Remove the layer height from the initial Z.
        z -= layer_height;

        let mut current_layer: Vec<SpiralPoint> = Vec::new();
        let previous_layer = self.previous_layer.take();
        let smooth_spiral = self.smooth_spiral;
        let max_xy_dist_for_smoothing = self.max_xy_smoothing;

        // FIXME (upstream) Tapering of the transition layer only works reliably
        // with relative extruder distances; for absolute distances it is switched
        // off, because tapering them would require rewriting every extrusion
        // value after the first transition layer.
        let relative_e = self.config.use_relative_e_distances();
        let transition_in = self.transition_layer && relative_e;
        let transition_out = last_layer && relative_e;

        let starting_flowrate = self.config.spiral_starting_flow_ratio() as f32;
        let finishing_flowrate = self.config.spiral_finishing_flow_ratio() as f32;

        let mut new_gcode = String::new();
        let mut transition_gcode = String::new();
        let mut len = 0.0f32;
        let mut last_point = previous_layer
            .as_ref()
            .and_then(|l| l.last().copied())
            .unwrap_or(SpiralPoint::new(0., 0.));

        self.reader.parse_buffer(gcode, |reader, src| {
            let mut line: GCodeLine = src.clone();
            if line.cmd_is("G1") {
                // Orca: filter out retractions at the layer change.
                if line.retracting(reader)
                    || (line.extruding(reader) && line.dist_xy(reader) < crate::libslic3r::EPSILON as f32)
                {
                    return;
                }
                if line.has_z() && !(line.has_x() || line.has_y()) {
                    // If this is the initial Z move of the layer, replace it with
                    // a (redundant) move to the last Z of the previous layer.
                    line.set(Z, z, 3);
                    new_gcode.push_str(line.raw());
                    new_gcode.push('\n');
                    return;
                }
                let dist_xy = line.dist_xy(reader);
                if line.has_x() || line.has_y() {
                    // Sometimes lines have X/Y but the move is to the last position.
                    if dist_xy > 0. && line.extruding(reader) {
                        // Exclude wipe and retract.
                        len += dist_xy;
                        let factor = len / total_layer_length;
                        if transition_in {
                            // Transition layer: interpolate the amount of
                            // extrusion from `spiral_starting_flow_ratio` to 100%.
                            let starting_e_factor = starting_flowrate + (factor * (1. - starting_flowrate));
                            line.set(E, line.e() * starting_e_factor, 5);
                        } else if transition_out {
                            // The last layer ramps extrusion down without changing
                            // Z, so clone the line before Z is touched and put the
                            // clone into a new layer appended at the very end.
                            let mut transition_line = line.clone();
                            let finishing_e_factor =
                                finishing_flowrate + ((1. - factor) * (1. - finishing_flowrate));
                            transition_line.set(E, line.e() * finishing_e_factor, 5);
                            transition_gcode.push_str(transition_line.raw());
                            transition_gcode.push('\n');
                        }
                        // The core of spiral vase mode: ramp Z up smoothly.
                        line.set(Z, z + factor * layer_height, 3);
                        if smooth_spiral {
                            // Interpolate X and Y with the previous layer too.
                            let p = SpiralPoint::new(line.x(), line.y());
                            current_layer.push(p);
                            if let Some(prev) = previous_layer.as_ref() {
                                if let Some((nearestp, dist)) = nearest_point_on_lines(p, prev) {
                                    if dist < max_xy_dist_for_smoothing {
                                        let target = add(scale(nearestp, 1. - factor), scale(p, factor));
                                        // Remove a tiny movement: work out the
                                        // length of the new line first.
                                        let modified_dist_xy = distance(last_point, target);
                                        if modified_dist_xy < 0.001 {
                                            line.clear();
                                        } else {
                                            line.set(X, target.x, 3);
                                            line.set(Y, target.y, 3);
                                            // Scale the extrusion by the change in length.
                                            line.set(E, line.e() * modified_dist_xy / dist_xy, 5);
                                            last_point = target;
                                        }
                                    } else {
                                        last_point = p;
                                    }
                                }
                            }
                        }
                        new_gcode.push_str(line.raw());
                        new_gcode.push('\n');
                    }
                    //  Skip travel moves: the move to the first perimeter point
                    //  causes a visible seam when loops are not aligned in XY; by
                    //  skipping it we blend the first loop move in the XY plane.
                    //  With `smooth_spiral` we end up exactly where the next layer
                    //  should start anyway, so the travel is not needed.
                    return;
                }
            }
            new_gcode.push_str(line.raw());
            new_gcode.push('\n');
            if transition_out {
                transition_gcode.push_str(line.raw());
                transition_gcode.push('\n');
            }
        });

        self.previous_layer = Some(current_layer);
        new_gcode + &transition_gcode
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nearest_point_on_line_clamps_to_the_segment() {
        let a = SpiralPoint::new(0., 0.);
        let b = SpiralPoint::new(10., 0.);
        let (p, d) = nearest_point_on_line(SpiralPoint::new(5., 3.), a, b);
        assert_eq!(p, SpiralPoint::new(5., 0.));
        assert!((d - 3.).abs() < 1e-6);
        // Before the segment start.
        let (p, _) = nearest_point_on_line(SpiralPoint::new(-5., 0.), a, b);
        assert_eq!(p, a);
        // Past the segment end.
        let (p, _) = nearest_point_on_line(SpiralPoint::new(50., 0.), a, b);
        assert_eq!(p, b);
    }

    #[test]
    fn nearest_point_on_lines_needs_two_points() {
        assert!(nearest_point_on_lines(SpiralPoint::new(0., 0.), &[]).is_none());
        assert!(nearest_point_on_lines(SpiralPoint::new(0., 0.), &[SpiralPoint::new(1., 1.)]).is_none());
    }

    #[test]
    fn nearest_point_on_lines_picks_the_closest_segment() {
        let poly = [
            SpiralPoint::new(0., 0.),
            SpiralPoint::new(10., 0.),
            SpiralPoint::new(10., 10.),
        ];
        let (p, d) = nearest_point_on_lines(SpiralPoint::new(11., 5.), &poly).unwrap();
        assert_eq!(p, SpiralPoint::new(10., 5.));
        assert!((d - 1.).abs() < 1e-6);
    }

    #[test]
    fn point_helpers() {
        let a = SpiralPoint::new(1., 2.);
        let b = SpiralPoint::new(3., 5.);
        assert_eq!(add(a, b), SpiralPoint::new(4., 7.));
        assert_eq!(subtract(b, a), SpiralPoint::new(2., 3.));
        assert_eq!(scale(a, 2.), SpiralPoint::new(2., 4.));
        assert_eq!(dot(a, b), 13.);
        assert!((distance(a, b) - 13.0f32.sqrt()).abs() < 1e-6);
    }
}
