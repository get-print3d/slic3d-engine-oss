//! Port of libslic3r/FlushVolPredictor.{hpp,cpp} (OrcaSlicer v2.3.2): the
//! measured flush volumes between filament colours that `FlushVolCalculator`
//! prefers over its colour-distance model.
//!
//! Upstream reads `resources/flush/flush_data_*.txt` from the installed
//! resources directory at run time. The three files are copied verbatim into
//! `crates/slic3r-core/resources/flush/` and compiled in, because this library
//! has no resources directory; a predictor whose file is missing or malformed
//! is invalid and predicts nothing, as upstream's is.
//!
//! Platform note: upstream keys the table by a `std::unordered_map<uint64_t,
//! float>` and looks keys up exactly, so its iteration order never reaches the
//! output, except through `get_min_flush_volume`'s `min_element`, which returns
//! the first minimum it meets. The minimum *value* is the same whatever the
//! order, and only the value is returned.

use std::collections::HashMap;
use std::sync::OnceLock;

/// `FlushPredict::RGBColor`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RgbColor {
    pub r: u8,
    pub g: u8,
    pub b: u8,
}

impl RgbColor {
    pub fn new(r: u8, g: u8, b: u8) -> Self {
        Self { r, g, b }
    }
}

/// `FlushPredict::LABColor`.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct LabColor {
    pub l: f64,
    pub a: f64,
    pub b: f64,
}

/// `FlushPredict::RGB2LAB(color)`: sRGB (D65) to CIELAB.
pub fn rgb2lab(color: RgbColor) -> LabColor {
    let gamma = |x: f64| {
        if x > 0.04045 {
            ((x + 0.055) / 1.055).powf(2.4)
        } else {
            x / 12.92
        }
    };
    let r = gamma(f64::from(color.r) / 255.0) * 100.;
    let g = gamma(f64::from(color.g) / 255.0) * 100.;
    let b = gamma(f64::from(color.b) / 255.0) * 100.;
    let x = 0.412453 * r + 0.357580 * g + 0.180423 * b;
    let y = 0.212671 * r + 0.715160 * g + 0.072169 * b;
    let z = 0.019334 * r + 0.119193 * g + 0.950227 * b;

    const XN: f64 = 95.0489;
    const YN: f64 = 100.;
    const ZN: f64 = 108.8840;
    let f = |t: f64| {
        // `static const double threshold = 0.008856f;` -- a float literal.
        let threshold = f64::from(0.008856f32);
        if t > threshold {
            t.powf(1.0 / 3.0)
        } else {
            7.787 * t + 0.137931
        }
    };
    let xn = f(x / XN);
    let yn = f(y / YN);
    let zn = f(z / ZN);
    LabColor {
        l: 116.0 * yn - 16.0,
        a: 500.0 * (xn - yn),
        b: 200.0 * (yn - zn),
    }
}

/// `FlushPredict::calc_color_distance(lab1, lab2)`: CIEDE2000, returned as `float`.
pub fn calc_color_distance_lab(lab1: LabColor, lab2: LabColor) -> f32 {
    use std::f64::consts::PI;
    let deg_to_rad = |deg: f64| deg * PI / 180.0;
    let pow_25_to_7 = 25f64.powi(7);

    let c1 = (lab1.a * lab1.a + lab1.b * lab1.b).sqrt();
    let c2 = (lab2.a * lab2.a + lab2.b * lab2.b).sqrt();
    let c_mean = (c1 + c2) / 2.0;
    let pow_c_mean_to_7 = c_mean.powi(7);
    let g = 0.5 * (1. - (pow_c_mean_to_7 / (pow_c_mean_to_7 + pow_25_to_7)).sqrt());

    let p_l1 = lab1.l;
    let p_l2 = lab2.l;
    let p_a1 = (1. + g) * lab1.a;
    let p_a2 = (1. + g) * lab2.a;
    let p_b1 = lab1.b;
    let p_b2 = lab2.b;
    let p_c1 = (p_a1 * p_a1 + p_b1 * p_b1).sqrt();
    let p_c2 = (p_a2 * p_a2 + p_b2 * p_b2).sqrt();
    let hue = |a: f64, b: f64| {
        if a == 0. && b == 0. {
            0.
        } else {
            let h = b.atan2(a);
            if h < 0. {
                h + PI * 2.
            } else {
                h
            }
        }
    };
    let p_h1 = hue(p_a1, p_b1);
    let p_h2 = hue(p_a2, p_b2);

    let delta_l = p_l2 - p_l1;
    let delta_c = p_c2 - p_c1;
    let p_c_multi = p_c1 * p_c2;
    let delta_h = if p_c_multi == 0. {
        0.
    } else {
        let mut dh = p_h2 - p_h1;
        if dh < -PI {
            dh += 2. * PI;
        } else if dh > PI {
            dh -= 2. * PI;
        }
        2. * p_c_multi.sqrt() * (dh / 2.).sin()
    };

    let p_l_mean = (p_l1 + p_l2) / 2.0;
    let p_c_mean = (p_c1 + p_c2) / 2.0;
    let p_h_sum = p_h1 + p_h2;
    let p_h_mean = if p_c1 * p_c2 == 0. {
        p_h_sum
    } else if (p_h1 - p_h2).abs() <= PI {
        p_h_sum / 2.
    } else if p_h_sum < 2. * PI {
        (p_h_sum + 2. * PI) / 2.0
    } else {
        (p_h_sum - 2. * PI) / 2.0
    };

    let t = 1. - 0.17 * (p_h_mean - deg_to_rad(30.)).cos()
        + 0.24 * (2. * p_h_mean).cos()
        + 0.32 * (3. * p_h_mean + deg_to_rad(6.)).cos()
        - 0.2 * (4. * p_h_mean - deg_to_rad(63.)).cos();
    let dtheta = deg_to_rad(30.) * (-((p_h_mean - deg_to_rad(275.)) / deg_to_rad(25.)).powi(2)).exp();

    let pow_p_cmean_to_7 = p_c_mean.powi(7);
    let r_c = 2. * (pow_p_cmean_to_7 / (pow_p_cmean_to_7 + pow_25_to_7)).sqrt();
    let pow_p_lmean_to_2 = (p_l_mean - 50.).powi(2);
    let s_l = 1. + (0.015 * pow_p_lmean_to_2) / (20. + pow_p_lmean_to_2).sqrt();
    let s_c = 1. + 0.045 * p_c_mean;
    let s_h = 1. + 0.015 * p_c_mean * t;
    let r_t = -(2. * dtheta).sin() * r_c;

    let (k_l, k_c, k_h) = (1.0, 1.0, 1.0);
    let de = ((delta_l / (k_l * s_l)).powi(2)
        + (delta_c / (k_c * s_c)).powi(2)
        + (delta_h / (k_h * s_h)).powi(2)
        + (r_t * (delta_c / (k_c * s_c)) * (delta_h / (k_h * s_h))))
        .sqrt();
    de as f32
}

/// `FlushPredict::calc_color_distance(rgb1, rgb2)`.
pub fn calc_color_distance(color1: RgbColor, color2: RgbColor) -> f32 {
    calc_color_distance_lab(rgb2lab(color1), rgb2lab(color2))
}

/// `FlushPredict::is_similar_color(from, to, distance_threshold = 5.0)`.
pub fn is_similar_color(from: RgbColor, to: RgbColor, distance_threshold: f32) -> bool {
    calc_color_distance(from, to) <= distance_threshold
}

/// `class FlushVolPredictor`: one dataset file.
#[derive(Debug, Clone, Default)]
struct FlushVolPredictor {
    flush_map: HashMap<u64, f32>,
    colors: Vec<RgbColor>,
    valid: bool,
}

impl FlushVolPredictor {
    /// `generate_hash_key(from, to)`.
    fn generate_hash_key(from: RgbColor, to: RgbColor) -> u64 {
        (u64::from(from.r) << 40)
            | (u64::from(from.g) << 32)
            | (u64::from(from.b) << 24)
            | (u64::from(to.r) << 16)
            | (u64::from(to.g) << 8)
            | u64::from(to.b)
    }

    /// `rgb_hex_to_dec(hexstr, color)`: exactly `#RRGGBB`.
    fn rgb_hex_to_dec(hexstr: &str) -> Option<RgbColor> {
        if hexstr.len() != 7 || !hexstr.starts_with('#') {
            return None;
        }
        // `std::istringstream(hex) >> std::hex >> byte`: a failed read leaves 0.
        let byte = |s: &str| u8::from_str_radix(s, 16).unwrap_or(0);
        Some(RgbColor::new(
            byte(&hexstr[1..3]),
            byte(&hexstr[3..5]),
            byte(&hexstr[5..7]),
        ))
    }

    /// `FlushVolPredictor(data_file)`, from the file's contents.
    fn from_data(data: &str) -> Self {
        let mut out = Self::default();
        let mut lines = data.lines();
        // "skip color description line"
        if lines.next().is_none() {
            return out;
        }
        // "read and save color lists"
        let Some(color_line) = lines.next() else {
            return out;
        };
        for color in color_line.split_whitespace() {
            match Self::rgb_hex_to_dec(color) {
                Some(c) => out.colors.push(c),
                None => return Self::default(),
            }
        }
        // "skip colume name line"
        lines.next();
        for line in lines {
            let mut it = line.split_whitespace();
            let (Some(from), Some(to), Some(value)) = (it.next(), it.next(), it.next()) else {
                // `iss >> rgb_from >> rgb_to >> value` failed (an empty line).
                return Self::default();
            };
            let (Some(from), Some(to), Ok(value)) = (
                Self::rgb_hex_to_dec(from),
                Self::rgb_hex_to_dec(to),
                value.parse::<f32>(),
            ) else {
                return Self::default();
            };
            // `m_flush_map.emplace(key, value)`: the first value for a key stays.
            out.flush_map
                .entry(Self::generate_hash_key(from, to))
                .or_insert(value);
        }
        out.valid = true;
        out
    }

    /// `FlushVolPredictor::predict(from, to, flush)`.
    fn predict(&self, from: RgbColor, to: RgbColor) -> Option<f32> {
        if !self.valid {
            return None;
        }
        // "find similar colors in color list"
        let similar_from = self
            .colors
            .iter()
            .copied()
            .find(|&c| is_similar_color(c, from, 5.0))?;
        let similar_to = self
            .colors
            .iter()
            .copied()
            .find(|&c| is_similar_color(c, to, 5.0))?;
        self.flush_map
            .get(&Self::generate_hash_key(similar_from, similar_to))
            .copied()
    }

    /// `FlushVolPredictor::get_min_flush_volume()`.
    fn get_min_flush_volume(&self) -> i32 {
        if !self.valid {
            return i32::MAX;
        }
        self.flush_map
            .values()
            .copied()
            .fold(None, |acc: Option<f32>, v| {
                Some(acc.map_or(v, |a| if v < a { v } else { a }))
            })
            .map_or(i32::MAX, |v| v as i32)
    }
}

/// The `predictor_instances` cache, one predictor per dataset.
fn predictor_for(dataset_value: i32) -> &'static FlushVolPredictor {
    static STANDARD: OnceLock<FlushVolPredictor> = OnceLock::new();
    static DUAL_STANDARD: OnceLock<FlushVolPredictor> = OnceLock::new();
    static DUAL_HIGHFLOW: OnceLock<FlushVolPredictor> = OnceLock::new();
    static NONE: OnceLock<FlushVolPredictor> = OnceLock::new();
    match dataset_value {
        0 => STANDARD.get_or_init(|| {
            FlushVolPredictor::from_data(include_str!("../resources/flush/flush_data_standard.txt"))
        }),
        1 => DUAL_STANDARD.get_or_init(|| {
            FlushVolPredictor::from_data(include_str!("../resources/flush/flush_data_dual_standard.txt"))
        }),
        2 => DUAL_HIGHFLOW.get_or_init(|| {
            FlushVolPredictor::from_data(include_str!("../resources/flush/flush_data_dual_highflow.txt"))
        }),
        // Upstream opens `resources_dir()` alone, which fails: an invalid predictor.
        _ => NONE.get_or_init(FlushVolPredictor::default),
    }
}

/// `class GenericFlushPredictor`.
#[derive(Debug, Clone, Copy)]
pub struct GenericFlushPredictor {
    predictor: &'static FlushVolPredictor,
}

impl GenericFlushPredictor {
    /// `GenericFlushPredictor(dataset_value)`.
    pub fn new(dataset_value: i32) -> Self {
        Self {
            predictor: predictor_for(dataset_value),
        }
    }

    /// `predict(from, to, flush)`.
    pub fn predict(&self, from: RgbColor, to: RgbColor) -> Option<f32> {
        self.predictor.predict(from, to)
    }

    /// `get_min_flush_volume()`.
    pub fn get_min_flush_volume(&self) -> i32 {
        self.predictor.get_min_flush_volume()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_three_datasets_load() {
        for d in 0..3 {
            let p = predictor_for(d);
            assert!(p.valid, "dataset {d}");
            assert!(!p.colors.is_empty() && !p.flush_map.is_empty());
        }
        assert!(!predictor_for(7).valid);
    }

    #[test]
    fn a_listed_pair_is_predicted_exactly() {
        let p = GenericFlushPredictor::new(0);
        // `#000000 #545454 236`, the first data row of flush_data_standard.txt.
        assert_eq!(
            p.predict(RgbColor::new(0, 0, 0), RgbColor::new(0x54, 0x54, 0x54)),
            Some(236.0)
        );
        // A colour within DeltaE 5 of a listed one maps onto it.
        assert_eq!(
            p.predict(RgbColor::new(1, 1, 1), RgbColor::new(0x55, 0x54, 0x54)),
            Some(236.0)
        );
    }

    #[test]
    fn identical_colours_are_at_distance_zero() {
        let c = RgbColor::new(0xF2, 0x75, 0x4E);
        assert_eq!(calc_color_distance(c, c), 0.0);
        assert!(calc_color_distance(RgbColor::new(0, 0, 0), RgbColor::new(255, 255, 255)) > 90.0);
    }
}
