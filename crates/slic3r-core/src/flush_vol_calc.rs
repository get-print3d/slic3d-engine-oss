//! Port of libslic3r/FlushVolCalc.{hpp,cpp} (OrcaSlicer v2.3.2): the purge
//! volume between two filament colours.
//!
//! Also here, because they are what turns it into a `flush_volumes_matrix` and
//! neither lives in libslic3r upstream:
//!
//! * `RGB2HSV` from slic3r/Utils/ColorSpaceConvert.cpp;
//! * `get_min_flush_volumes` from slic3r/GUI/Plater.cpp (the per-filament floor:
//!   the nozzle volume less a long retraction when cut);
//! * [`calc_flush_volumes_matrix`], the loop OrcaSlicer's CLI runs over the
//!   loaded filaments' colours (OrcaSlicer.cpp:3296-3386).
//!
//! Version note: OrcaSlicer 2.3.2 raised `g_max_flush_volume` from 900 to
//! 20000; this is the pinned 900. It only caps a volume above 900 mm³.

use crate::config::ConfigOption;
use crate::flush_vol_predictor::{GenericFlushPredictor, RgbColor};
use crate::print_config::{ConfigBase, DynamicPrintConfig};

/// `g_min_flush_volume_from_support`.
pub const G_MIN_FLUSH_VOLUME_FROM_SUPPORT: i32 = 700;
/// `g_flush_volume_to_support`.
pub const G_FLUSH_VOLUME_TO_SUPPORT: i32 = 230;
/// `g_max_flush_volume`.
pub const G_MAX_FLUSH_VOLUME: i32 = 900;

/// `to_radians(float degree)`: `degree / 180.f * M_PI`, returned as `float`.
fn to_radians(degree: f32) -> f32 {
    (f64::from(degree / 180.0) * std::f64::consts::PI) as f32
}

/// `get_luminance(float r, float g, float b)`.
fn get_luminance(r: f32, g: f32, b: f32) -> f32 {
    (f64::from(r) * 0.3 + f64::from(g) * 0.59 + f64::from(b) * 0.11) as f32
}

/// `calc_triangle_3rd_edge(edge_a, edge_b, degree_ab)`.
fn calc_triangle_3rd_edge(edge_a: f32, edge_b: f32, degree_ab: f32) -> f32 {
    (edge_a * edge_a + edge_b * edge_b - 2. * edge_a * edge_b * to_radians(degree_ab).cos()).sqrt()
}

/// `DeltaHS_BBS(h1, s1, v1, h2, s2, v2)`.
fn delta_hs_bbs(h1: f32, s1: f32, v1: f32, h2: f32, s2: f32, v2: f32) -> f32 {
    let h1_rad = to_radians(h1);
    let h2_rad = to_radians(h2);
    let dx = h1_rad.cos() * s1 * v1 - h2_rad.cos() * s2 * v2;
    let dy = h1_rad.sin() * s1 * v1 - h2_rad.sin() * s2 * v2;
    let dxy = (dx * dx + dy * dy).sqrt();
    dxy.min(1.2)
}

/// `RGB2HSV(r, g, b, &h, &s, &v)` (slic3r/Utils/ColorSpaceConvert.cpp).
pub fn rgb2hsv(r: f32, g: f32, b: f32) -> (f32, f32, f32) {
    let cmax = r.max(g).max(b);
    let cmin = r.min(g).min(b);
    let delta = cmax - cmin;
    let h = if delta.abs() < 0.001 {
        0.
    } else if cmax == r {
        // `fmod` keeps the dividend's sign.
        60. * ((g - b) / delta % 6.)
    } else if cmax == g {
        60. * ((b - r) / delta + 2.)
    } else {
        60. * ((r - g) / delta + 4.)
    };
    let s = if cmax.abs() < 0.001 { 0. } else { delta / cmax };
    (h, s, cmax)
}

/// `BitmapCache::parse_color4(scolor, rgba_out)`: `#RRGGBB` or `#RRGGBBAA`;
/// anything else is opaque black and `false`.
pub fn parse_color4(scolor: &str) -> ([u8; 4], bool) {
    let mut rgba = [0u8, 0, 0, 255];
    if (scolor.len() != 7 && scolor.len() != 9) || !scolor.starts_with('#') {
        return (rgba, false);
    }
    let bytes = scolor.as_bytes();
    for i in 0..scolor.len() / 2 {
        let digit = |c: u8| (c as char).to_digit(16);
        let (Some(d1), Some(d2)) = (digit(bytes[1 + 2 * i]), digit(bytes[2 + 2 * i])) else {
            return (rgba, false);
        };
        rgba[i] = (d1 * 16 + d2) as u8;
    }
    (rgba, true)
}

/// `class FlushVolCalculator`.
#[derive(Debug, Clone, Copy)]
pub struct FlushVolCalculator {
    min_flush_vol: i32,
    max_flush_vol: i32,
    flush_dataset: i32,
}

impl FlushVolCalculator {
    /// `FlushVolCalculator(min, max, flush_dataset, multiplier = 1.0f)`. The
    /// multiplier is stored upstream and never read.
    pub fn new(min: i32, max: i32, flush_dataset: i32) -> Self {
        Self {
            min_flush_vol: min,
            max_flush_vol: max,
            flush_dataset,
        }
    }

    /// `get_flush_vol_from_data(src, dst, flush)`.
    fn get_flush_vol_from_data(&self, src: RgbColor, dst: RgbColor) -> Option<f32> {
        GenericFlushPredictor::new(self.flush_dataset).predict(src, dst)
    }

    /// `calc_flush_vol_rgb(src_r, src_g, src_b, dst_r, dst_g, dst_b)`.
    pub fn calc_flush_vol_rgb(&self, src: RgbColor, dst: RgbColor) -> i32 {
        if self.flush_dataset == 0 {
            if let Some(flush_volume) = self.get_flush_vol_from_data(src, dst) {
                return flush_volume as i32;
            }
        }
        let src_r_f = f32::from(src.r) / 255.;
        let src_g_f = f32::from(src.g) / 255.;
        let src_b_f = f32::from(src.b) / 255.;
        let dst_r_f = f32::from(dst.r) / 255.;
        let dst_g_f = f32::from(dst.g) / 255.;
        let dst_b_f = f32::from(dst.b) / 255.;

        // "Calculate color distance in HSV color space"
        let (from_h, from_s, from_v) = rgb2hsv(src_r_f, src_g_f, src_b_f);
        let (to_h, to_s, to_v) = rgb2hsv(dst_r_f, dst_g_f, dst_b_f);
        let mut hs_dist = delta_hs_bbs(from_h, from_s, from_v, to_h, to_s, to_v);

        // "1. Color difference is more obvious if the dest color has high
        // luminance 2. Color difference is more obvious if the source color has
        // low luminance"
        let from_lumi = get_luminance(src_r_f, src_g_f, src_b_f);
        let to_lumi = get_luminance(dst_r_f, dst_g_f, dst_b_f);
        let lumi_flush = if to_lumi >= from_lumi {
            (to_lumi - from_lumi).powf(0.7) * 560.
        } else {
            let inter_hsv_v = (0.67 * f64::from(to_v) + 0.33 * f64::from(from_v)) as f32;
            hs_dist = inter_hsv_v.min(hs_dist);
            (from_lumi - to_lumi) * 80.
        };
        let hs_flush = 230. * hs_dist;

        let flush_volume = calc_triangle_3rd_edge(hs_flush, lumi_flush, 120.).max(60.);
        flush_volume as i32
    }

    /// `calc_flush_vol(src_a, src_r, src_g, src_b, dst_a, dst_r, dst_g, dst_b)`.
    pub fn calc_flush_vol(&self, src: [u8; 4], dst: [u8; 4]) -> i32 {
        // `(src_a, src_r, src_g, src_b)` from an `[r, g, b, a]` buffer.
        let (mut src_rgb, mut dst_rgb) = (
            RgbColor::new(src[0], src[1], src[2]),
            RgbColor::new(dst[0], dst[1], dst[2]),
        );
        // "BBS: Transparent materials are treated as white materials"
        if src[3] == 0 {
            src_rgb = RgbColor::new(255, 255, 255);
        }
        if dst[3] == 0 {
            dst_rgb = RgbColor::new(255, 255, 255);
        }

        if self.flush_dataset != 0 {
            if let Some(flush_volume) = self.get_flush_vol_from_data(src_rgb, dst_rgb) {
                return (flush_volume as i32).min(self.max_flush_vol);
            }
        }

        let mut flush_volume = self.calc_flush_vol_rgb(src_rgb, dst_rgb) as f32;

        // Quirk preserved: the thresholds are fractions but the luminance is of
        // the 0-255 channel values, so "dark" is any colour but black and "light"
        // only black.
        let dark_color_thres = 180. / 255.;
        let light_color_thres = 75. / 255.;
        let is_from_dark = get_luminance(f32::from(src_rgb.r), f32::from(src_rgb.g), f32::from(src_rgb.b))
            > dark_color_thres;
        let is_to_light = get_luminance(f32::from(dst_rgb.r), f32::from(dst_rgb.g), f32::from(dst_rgb.b))
            < light_color_thres;
        if self.flush_dataset != 0 && is_from_dark && is_to_light {
            flush_volume = (f64::from(flush_volume) * 1.3) as f32;
        }

        flush_volume += self.min_flush_vol as f32;
        (flush_volume as i32).min(self.max_flush_vol)
    }
}

fn floats_of(config: &DynamicPrintConfig, key: &str) -> Option<Vec<f64>> {
    match config.option(key) {
        Some(ConfigOption::Floats { values, .. }) | Some(ConfigOption::Percents { values, .. }) => {
            Some(values.clone())
        }
        _ => None,
    }
}

fn bools_of(config: &DynamicPrintConfig, key: &str) -> Option<Vec<u8>> {
    match config.option(key) {
        Some(ConfigOption::Bools { values, .. }) => Some(values.clone()),
        _ => None,
    }
}

/// `get_min_flush_volumes(full_config, nozzle_id)` (slic3r/GUI/Plater.cpp:681-740):
/// per filament, the nozzle's volume less what a long retraction when cut has
/// already pulled out of it.
pub fn get_min_flush_volumes(full_config: &DynamicPrintConfig, nozzle_id: usize) -> Vec<i32> {
    let nozzle_volume_val = floats_of(full_config, "nozzle_volume")
        .and_then(|v| v.get(nozzle_id).or(v.first()).copied())
        .map_or(0, |v| v as i32);
    let machine_enabled_level = match full_config.option("enable_long_retraction_when_cut") {
        Some(ConfigOption::Int(v)) => *v,
        _ => 0,
    };
    let machine_activated = bools_of(full_config, "long_retractions_when_cut")
        .and_then(|v| v.get(nozzle_id).copied())
        .is_some_and(|v| v == 1);

    let filament_size = floats_of(full_config, "filament_diameter").map_or(0, |v| v.len());
    let filament_retraction_distance_when_cut =
        floats_of(full_config, "filament_retraction_distances_when_cut")
            .unwrap_or_else(|| vec![18.0; filament_size]);
    let printer_retraction_distance_when_cut =
        floats_of(full_config, "retraction_distances_when_cut").unwrap_or_else(|| vec![18.0; filament_size]);
    let filament_long_retractions_when_cut =
        bools_of(full_config, "filament_long_retractions_when_cut").unwrap_or_else(|| vec![0; filament_size]);

    const ENABLE_FILAMENT: i32 = 2; // `LongRectrationLevel::EnableFilament`
    let at = |v: &[f64], i: usize| v.get(i).copied().unwrap_or(0.);
    (0..filament_size)
        .map(|idx| {
            let mut extra_flush_volume = nozzle_volume_val;
            let mut retract_length: i32 = if machine_enabled_level != 0 && machine_activated {
                at(&printer_retraction_distance_when_cut, nozzle_id) as i32
            } else {
                0
            };
            let filament_activated = filament_long_retractions_when_cut.get(idx).copied().unwrap_or(0);
            let filament_retract_length = at(&filament_retraction_distance_when_cut, idx);
            if filament_activated == 0 {
                retract_length = 0;
            } else if filament_activated == 1 && machine_enabled_level == ENABLE_FILAMENT {
                retract_length = if !filament_retract_length.is_nan() {
                    filament_retract_length as i32
                } else {
                    at(&printer_retraction_distance_when_cut, nozzle_id) as i32
                };
            }
            // `int -= double`: computed in double, truncated back.
            extra_flush_volume = (f64::from(extra_flush_volume)
                - std::f64::consts::PI * 1.75 * 1.75 / 4. * f64::from(retract_length))
                as i32;
            extra_flush_volume
        })
        .collect()
}

/// OrcaSlicer's CLI derivation of `flush_volumes_matrix` from the filament
/// colours (OrcaSlicer.cpp:3296-3386), for a single-nozzle printer: `0` on the
/// diagonal, `g_flush_volume_to_support` into a support filament, otherwise
/// [`FlushVolCalculator`] from the nozzle's minimum, raised to
/// `g_min_flush_volume_from_support` out of a support filament.
///
/// Not ported: the multi-nozzle loop (`nozzle_flush_dataset` per
/// `printer_extruder_variant`), which needs the extruder-variant resolution.
pub fn calc_flush_volumes_matrix(config: &DynamicPrintConfig) -> Vec<f64> {
    let colors: Vec<String> = match config.option("filament_colour") {
        Some(ConfigOption::Strings(v)) => v.clone(),
        _ => Vec::new(),
    };
    let n = colors.len();
    let is_support = bools_of(config, "filament_is_support").unwrap_or_default();
    let support_at = |i: usize| is_support.get(i).or(is_support.first()).is_some_and(|v| *v != 0);
    let min_flush_volumes = get_min_flush_volumes(config, 0);
    let dataset = match config.option("nozzle_flush_dataset") {
        Some(ConfigOption::Ints { values, .. }) => values.first().copied().unwrap_or(0),
        _ => 0,
    };
    let mut matrix = vec![0.0f64; n * n];
    for from_idx in 0..n {
        let (from_rgb, _) = parse_color4(&colors[from_idx]);
        let is_from_support = support_at(from_idx);
        for to_idx in 0..n {
            if from_idx == to_idx {
                continue;
            }
            let flushing_volume = if support_at(to_idx) {
                G_FLUSH_VOLUME_TO_SUPPORT
            } else {
                let (to_rgb, _) = parse_color4(&colors[to_idx]);
                let min = min_flush_volumes.get(from_idx).copied().unwrap_or(0);
                let calculator = FlushVolCalculator::new(min, G_MAX_FLUSH_VOLUME, dataset);
                let v = calculator.calc_flush_vol(from_rgb, to_rgb);
                if is_from_support {
                    G_MIN_FLUSH_VOLUME_FROM_SUPPORT.max(v)
                } else {
                    v
                }
            };
            matrix[n * from_idx + to_idx] = f64::from(flushing_volume);
        }
    }
    matrix
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hsv_of_the_primaries() {
        assert_eq!(rgb2hsv(1., 0., 0.), (0., 1., 1.));
        assert_eq!(rgb2hsv(0., 1., 0.), (120., 1., 1.));
        assert_eq!(rgb2hsv(0., 0., 1.), (240., 1., 1.));
        assert_eq!(rgb2hsv(0.5, 0.5, 0.5), (0., 0., 0.5));
    }

    #[test]
    fn colours_parse_as_upstream() {
        assert_eq!(parse_color4("#F2754E"), ([0xF2, 0x75, 0x4E, 255], true));
        assert_eq!(parse_color4("#ff000080"), ([255, 0, 0, 0x80], true));
        assert_eq!(parse_color4("red"), ([0, 0, 0, 255], false));
    }

    #[test]
    fn identical_colours_flush_the_minimum_or_sixty() {
        let c = FlushVolCalculator::new(100, 900, 0);
        let red = [0xFF, 0x00, 0x00, 0xFF];
        // Not in the dataset, so the colour model: hs 0, luminance 0, max(0, 60).
        assert_eq!(c.calc_flush_vol(red, red), 160);
    }
}

#[cfg(test)]
mod oracle_tests {
    use super::*;
    use std::path::PathBuf;

    fn root() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
    }

    /// The matrix OrcaSlicer 2.3.2's CLI derived for two Generic PLA filaments
    /// coloured `#F2754E` and `#FF0000`, as its CONFIG_BLOCK wrote it: times
    /// `flush_multiplier` and rounded (upstream 384251106).
    fn oracle_matrix(fixture: &str) -> (Vec<f64>, f64) {
        let g = std::fs::read_to_string(root().join("tests/fixtures/wipe_tower").join(fixture)).unwrap();
        let value = |key: &str| {
            g.lines()
                .find_map(|l| l.strip_prefix(&format!("; {key} = ")))
                .unwrap_or_else(|| panic!("{key}"))
                .to_string()
        };
        let matrix = value("flush_volumes_matrix")
            .split(',')
            .map(|v| v.parse().unwrap())
            .collect();
        (matrix, value("flush_multiplier").parse().unwrap())
    }

    fn ours(machine: &str, process: &str, filament: &str) -> Vec<f64> {
        let p = root().join("tests/fixtures/accuracy_validation/profiles");
        let config = crate::pipeline::build_config_multi(
            &p.join(machine),
            &p.join(process),
            &[p.join(filament), p.join(filament)],
            &[("filament_colour".to_string(), "#F2754E;#FF0000".to_string())],
        )
        .expect("config");
        calc_flush_volumes_matrix(&config)
    }

    fn assert_matches(ours: &[f64], oracle: &[f64], multiplier: f64) {
        assert_eq!(ours.len(), oracle.len(), "{ours:?}");
        for (o, u) in oracle.iter().zip(ours) {
            assert_eq!(
                (u * multiplier).round(),
                *o,
                "ours {ours:?} x {multiplier} against {oracle:?}"
            );
        }
    }

    #[test]
    fn the_p1s_matrix_is_orcaslicers() {
        let (oracle, m) = oracle_matrix("two_cubes_P1S_PLA_PLA_prime_tower.gcode");
        let ours = ours(
            "machine/Bambu_Lab_P1S_0.4_nozzle.json",
            "process/0.20mm_Standard_BBL_X1C.json",
            "filament/Generic_PLA.json",
        );
        eprintln!("P1S ours {ours:?} oracle {oracle:?} x {m}");
        assert_matches(&ours, &oracle, m);
    }

    #[test]
    fn the_ender3s1_matrix_is_orcaslicers() {
        let (oracle, m) = oracle_matrix("two_cubes_Ender3S1_semm_PLA_PLA_prime_tower.gcode");
        let ours = ours(
            "creality_machine/Creality_Ender3_S1_0.4_nozzle.json",
            "creality_process/0.20mm_Standard_Creality_Ender3S1.json",
            "creality_filament/Generic_PLA.json",
        );
        eprintln!("Ender ours {ours:?} oracle {oracle:?} x {m}");
        assert_matches(&ours, &oracle, m);
    }
}
