//! Port of libslic3r/Slicing.{hpp,cpp} (OrcaSlicer v2.3.2), originally based on an
//! implementation by @platsch.
//!
//! The layer height profile: how tall each layer is and where the slicing planes go.
//! A *layer height profile* is a flat `Vec<f64>` of `(z, layer_height)` pairs, referenced
//! to `z = 0` at the bottom of the object (the raft is not part of it).
//! [`generate_object_layers`] turns such a profile into the flat vector of
//! `(print_z_bottom, print_z_top)` pairs that `PrintObject` slices at.
//!
//! Ported: [`SlicingParameters`] and its accessors, [`equal_layering`],
//! [`HeightProfileSmoothingParams`], [`smooth_height_profile`],
//! [`adjust_layer_series_to_align_object_height`], [`generate_object_layers`] and
//! [`check_object_layers_fixed`].
//!
//! Not ported (each is blocked on a type this wave does not have, or is GUI-only):
//! * `SlicingParameters::create_from_config` — needs `PrintConfig` / `PrintObjectConfig`.
//!   [`SlicingParameters`] itself is complete, so the constructor is a thin translation
//!   once `print_config` lands.
//! * `min_layer_height_from_nozzle` / `max_layer_height_from_nozzle` — same reason.
//! * `layer_height_profile_from_ranges` — needs `t_layer_config_ranges` (`ModelConfig`).
//! * `layer_height_profile_adaptive` — needs `ModelObject` and the AABB tree.
//! * `adjust_layer_height_profile` — the interactive layer-height editor (GUI only).
//! * `generate_layer_height_texture` — GUI only.

use crate::libslic3r::EPSILON;

/// `MIN_LAYER_HEIGHT`.
pub const MIN_LAYER_HEIGHT: f64 = 0.01;
/// `MIN_LAYER_HEIGHT_DEFAULT`.
pub const MIN_LAYER_HEIGHT_DEFAULT: f64 = 0.07;
/// `LAYER_HEIGHT_CHANGE_STEP`.
pub const LAYER_HEIGHT_CHANGE_STEP: f64 = 0.04;

/// `is_approx(value, test_value)` with the default `EPSILON` precision.
#[inline]
fn is_approx(value: f64, test_value: f64) -> bool {
    (value - test_value).abs() < EPSILON
}

/// `lerp(a, b, t)`.
#[inline]
fn lerp(a: f64, b: f64, t: f64) -> f64 {
    (1.0 - t) * a + t * b
}

/// `SlicingParameters`: parameters guiding object slicing and support generation.
///
/// The parameters account for a raft and for whether the 1st object layer is printed with
/// a normal or with a bridging flow (a normal flow over a soluble support, a bridging flow
/// over a non-soluble support).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SlicingParameters {
    pub valid: bool,

    /// Number of raft layers.
    pub base_raft_layers: usize,
    /// Number of interface layers, including the contact layer.
    pub interface_raft_layers: usize,

    /// Layer heights of the raft (base, interface and contact layer).
    pub base_raft_layer_height: f64,
    pub interface_raft_layer_height: f64,
    pub contact_raft_layer_height: f64,

    /// The regular layer height, applied to all but the first layer unless overridden by
    /// layer ranges or by the variable layer thickness table.
    pub layer_height: f64,
    /// Minimum / maximum layer height for the adaptive layer height algorithm or for the
    /// interactive layer height editor.
    pub min_layer_height: f64,
    pub max_layer_height: f64,
    pub max_suport_layer_height: f64,

    /// First layer height of the print; used for the first raft layer or, without a raft,
    /// for the first layer of the print.
    pub first_print_layer_height: f64,

    /// Thickness of the first object layer: the first print layer thickness when printed
    /// without a raft, a bridging flow thickness over a non-soluble raft, or a normal
    /// layer height over a soluble raft.
    pub first_object_layer_height: f64,

    /// Over a non-soluble raft, the first layer may be printed with a bridging flow.
    pub first_object_layer_bridging: bool,

    /// Soluble interface (PLA soluble in water, HIPS in limonene); otherwise the interface
    /// must be broken off.
    pub soluble_interface: bool,
    /// Gap when placing the object over a raft.
    pub gap_raft_object: f64,
    /// Gap when placing support over the object.
    pub gap_object_support: f64,
    /// Gap when placing the object over support.
    pub gap_support_object: f64,

    /// Bottom and top of the printed object. Without a raft `object_print_z_min == 0` and
    /// `object_print_z_max` is the object height; with a raft `object_print_z_min` is the
    /// raft height.
    pub raft_base_top_z: f64,
    pub raft_interface_top_z: f64,
    pub raft_contact_top_z: f64,
    /// With a soluble interface `object_print_z_min == raft_contact_top_z`, otherwise
    /// there is a gap between the raft and the 1st object layer.
    pub object_print_z_min: f64,
    /// Scaled by the shrinkage compensation in Z.
    pub object_print_z_max: f64,

    /// Maximum print Z *not* scaled by the shrinkage compensation.
    pub object_print_z_uncompensated_max: f64,
    /// Scaling factor compensating shrinkage in Z.
    pub object_shrinkage_compensation_z: f64,
}

impl SlicingParameters {
    /// Are there any raft layers?
    #[inline]
    pub fn has_raft(&self) -> bool {
        self.raft_layers() > 0
    }

    #[inline]
    pub fn raft_layers(&self) -> usize {
        self.base_raft_layers + self.interface_raft_layers
    }

    /// Is the 1st object layer height fixed, or could it be varied?
    #[inline]
    pub fn first_object_layer_height_fixed(&self) -> bool {
        !self.has_raft() || self.first_object_layer_bridging
    }

    /// Height of the object to be printed; does not contain the raft height.
    #[inline]
    pub fn object_print_z_height(&self) -> f64 {
        self.object_print_z_max - self.object_print_z_min
    }

    /// Same, but not scaled by the shrinkage compensation in Z.
    #[inline]
    pub fn object_print_z_uncompensated_height(&self) -> f64 {
        self.object_print_z_uncompensated_max - self.object_print_z_min
    }
}

/// `equal_layering`: the two parameter sets lead to the same layering as long as the
/// variable layer thickness is not in action.
///
/// Upstream quirk, preserved: `max_suport_layer_height`, `soluble_interface` and the three
/// `gap_*` fields are deliberately excluded from the comparison (the first is commented
/// out, the rest sit behind an `#if 0`), because the z-gap difference may be a multiple of
/// the layer height and so does not change the layering.
pub fn equal_layering(sp1: &SlicingParameters, sp2: &SlicingParameters) -> bool {
    debug_assert!(sp1.valid);
    debug_assert!(sp2.valid);
    sp1.base_raft_layers == sp2.base_raft_layers
        && sp1.interface_raft_layers == sp2.interface_raft_layers
        && sp1.base_raft_layer_height == sp2.base_raft_layer_height
        && sp1.interface_raft_layer_height == sp2.interface_raft_layer_height
        && sp1.contact_raft_layer_height == sp2.contact_raft_layer_height
        && sp1.layer_height == sp2.layer_height
        && sp1.min_layer_height == sp2.min_layer_height
        && sp1.max_layer_height == sp2.max_layer_height
        && sp1.first_print_layer_height == sp2.first_print_layer_height
        && sp1.first_object_layer_height == sp2.first_object_layer_height
        && sp1.first_object_layer_bridging == sp2.first_object_layer_bridging
        && sp1.raft_base_top_z == sp2.raft_base_top_z
        && sp1.raft_interface_top_z == sp2.raft_interface_top_z
        && sp1.raft_contact_top_z == sp2.raft_contact_top_z
        && sp1.object_print_z_min == sp2.object_print_z_min
}

/// `t_layer_height_range`: a `(low, high)` Z range.
pub type LayerHeightRange = (f64, f64);

/// `HeightProfileSmoothingParams`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HeightProfileSmoothingParams {
    pub radius: u32,
    pub keep_min: bool,
}

impl Default for HeightProfileSmoothingParams {
    fn default() -> Self {
        HeightProfileSmoothingParams {
            radius: 5,
            keep_min: false,
        }
    }
}

impl HeightProfileSmoothingParams {
    pub fn new(radius: u32, keep_min: bool) -> Self {
        HeightProfileSmoothingParams { radius, keep_min }
    }
}

/// The Gaussian kernel of `smooth_height_profile`.
///
/// Reworked upstream from `getGaussianKernelSize` in OpenCV's AKAZE features; note the
/// sigma uses `radius - 1`, so `radius == 1` gives `sigma = 0.8`.
fn gauss_kernel(radius: u32) -> Vec<f64> {
    let size = 2 * radius as usize + 1;
    let mut ret = Vec::with_capacity(size);
    let sigma = 0.3 * (radius as f64 - 1.0) + 0.8;
    let two_sq_sigma = 2.0 * sigma * sigma;
    let inv_root_two_pi_sq_sigma = 1.0 / (std::f64::consts::PI * two_sq_sigma).sqrt();
    for i in 0..size {
        let x = i as f64 - radius as f64;
        ret.push(inv_root_two_pi_sq_sigma * (-x * x / two_sq_sigma).exp());
    }
    ret
}

fn gauss_blur(
    profile: &[f64],
    slicing_params: &SlicingParameters,
    smoothing_params: &HeightProfileSmoothingParams,
) -> Vec<f64> {
    // Skip the first layer?
    let skip_count = if slicing_params.first_object_layer_height_fixed() {
        4usize
    } else {
        0
    };

    // Not enough data to smooth.
    if (profile.len() as i64) - (skip_count as i64) < 6 {
        return profile.to_vec();
    }

    let radius = smoothing_params.radius.max(1);
    let kernel = gauss_kernel(radius);
    let two_radius = 2 * radius as i64;

    let size = profile.len();
    let mut ret: Vec<f64> = Vec::with_capacity(size);

    // Leave the first layer untouched.
    for &v in profile.iter().take(skip_count) {
        ret.push(v);
    }

    // Smooth the rest of the profile by biasing a Gaussian blur; the bias moves the
    // smoothed profile closer to min_layer_height.
    let delta_h = slicing_params.max_layer_height - slicing_params.min_layer_height;
    let inv_delta_h = if delta_h != 0.0 { 1.0 / delta_h } else { 1.0 };

    let max_dz_band = radius as f64 * slicing_params.layer_height;
    let mut i = skip_count;
    while i < size {
        let zi = profile[i];
        let hi = profile[i + 1];
        ret.push(zi);
        ret.push(0.0);
        let mut height = 0.0f64;
        let begin = std::cmp::max(i as i64 - two_radius, skip_count as i64);
        let end = std::cmp::min(i as i64 + two_radius, size as i64 - 2);
        let mut weight_total = 0.0f64;
        let mut j = begin;
        while j <= end {
            let kernel_id = (radius as i64 + (j - i as i64) / 2) as usize;
            let dz = (zi - profile[j as usize]).abs();
            if dz * slicing_params.layer_height <= max_dz_band {
                let dh = (slicing_params.max_layer_height - profile[j as usize + 1]).abs();
                let weight = kernel[kernel_id] * (dh * inv_delta_h).sqrt();
                height += weight * profile[j as usize + 1];
                weight_total += weight;
            }
            j += 2;
        }

        let h = if weight_total == 0.0 {
            hi
        } else {
            height / weight_total
        };
        let mut h = h.clamp(slicing_params.min_layer_height, slicing_params.max_layer_height);
        if smoothing_params.keep_min {
            h = h.min(hi);
        }
        *ret.last_mut().unwrap() = h;
        i += 2;
    }

    ret
}

/// `smooth_height_profile`.
///
/// Upstream quirk, preserved: the `has_steep_height_change` guard is commented out, so the
/// blur is applied unconditionally, exactly 6 times.
pub fn smooth_height_profile(
    profile: &[f64],
    slicing_params: &SlicingParameters,
    smoothing_params: &HeightProfileSmoothingParams,
) -> Vec<f64> {
    let mut count = 0;
    let mut ret = profile.to_vec();
    while count < 6 {
        ret = gauss_blur(&ret, slicing_params, smoothing_params);
        count += 1;
    }
    ret
}

/// `adjust_layer_series_to_align_object_height`: nudge the heights of the last 5 layers so
/// that the top of the print lands exactly on the object height. Returns `false` when the
/// series cannot be adjusted within the layer height limits.
pub fn adjust_layer_series_to_align_object_height(
    slicing_params: &SlicingParameters,
    layer_series: &mut [f64],
) -> bool {
    let object_height = slicing_params.object_print_z_height();
    if is_approx(*layer_series.last().unwrap(), object_height) {
        return true;
    }

    // Need at least 5 + 1 (first layer) layers to adjust the height.
    let layer_size = layer_series.len();
    if layer_size < 12 {
        return false;
    }

    let mut last_5_layers_height: Vec<f64> = Vec::with_capacity(5);
    for i in 0..5usize {
        last_5_layers_height
            .push(layer_series[layer_size - 10 + 2 * i + 1] - layer_series[layer_size - 10 + 2 * i]);
    }

    let mut gap = (layer_series[layer_size - 1] - object_height).abs();
    // Records whether each of the layers can still change its height.
    let mut can_adjust = [true; 5];
    // Upstream quirk, preserved including the name: `taller_than_object` is true when the
    // layer series ends *below* the object top, i.e. when the layers must grow.
    let taller_than_object = layer_series[layer_size - 1] < object_height;

    let get_valid_size = |can_adjust: &[bool; 5]| -> i32 { can_adjust.iter().map(|&b| i32::from(b)).sum() };

    while gap > 0.0 {
        let valid_size = get_valid_size(&can_adjust);
        if valid_size == 0 {
            // The 5 layers cannot adjust z within the valid layer height range.
            return false;
        }

        // adjust_layer_height(gap)
        let delta_gap = gap / valid_size as f64;
        let mut remain_gap = 0.0f64;
        for i in 0..last_5_layers_height.len() {
            let l_height = last_5_layers_height[i];
            if taller_than_object {
                if can_adjust[i] && is_approx(l_height, slicing_params.max_layer_height) {
                    remain_gap += delta_gap;
                    can_adjust[i] = false;
                    continue;
                }
                if can_adjust[i] && l_height + delta_gap > slicing_params.max_layer_height {
                    remain_gap += l_height + delta_gap - slicing_params.max_layer_height;
                    last_5_layers_height[i] = slicing_params.max_layer_height;
                    can_adjust[i] = false;
                } else {
                    last_5_layers_height[i] = l_height + delta_gap;
                }
            } else {
                if can_adjust[i] && is_approx(l_height, slicing_params.min_layer_height) {
                    remain_gap += delta_gap;
                    can_adjust[i] = false;
                    continue;
                }
                if can_adjust[i] && l_height - delta_gap < slicing_params.min_layer_height {
                    remain_gap += slicing_params.min_layer_height + delta_gap - l_height;
                    last_5_layers_height[i] = slicing_params.min_layer_height;
                    can_adjust[i] = false;
                } else {
                    last_5_layers_height[i] = l_height - delta_gap;
                }
            }
        }
        gap = remain_gap;
        if is_approx(gap, 0.0) {
            // Adjustment succeeded.
            break;
        }
    }

    for i in 0..last_5_layers_height.len() {
        if i > 0 {
            layer_series[layer_size - 10 + 2 * i] = layer_series[layer_size - 10 + 2 * i - 1];
        }
        layer_series[layer_size - 10 + 2 * i + 1] =
            layer_series[layer_size - 10 + 2 * i] + last_5_layers_height[i];
    }

    true
}

/// `generate_object_layers`: produce the object layers as pairs of low / high layer
/// boundaries in one flat vector. The layers are based at `z = 0`, ignoring the raft.
pub fn generate_object_layers(
    slicing_params: &SlicingParameters,
    layer_height_profile: &[f64],
    is_precise_z_height: bool,
) -> Vec<f64> {
    debug_assert!(!layer_height_profile.is_empty());

    let mut print_z = 0.0f64;
    let mut height;

    let mut out: Vec<f64> = Vec::new();

    if slicing_params.first_object_layer_height_fixed() {
        out.push(0.0);
        print_z = slicing_params.first_object_layer_height;
        out.push(print_z);
    }

    // Orca: XYZ shrinkage compensation.
    let shrinkage_compensation_z = slicing_params.object_shrinkage_compensation_z;
    let mut idx_layer_height_profile = 0usize;
    // Loop until we have at least one layer and the max slice_z reaches the object height.
    let mut slice_z = print_z + 0.5 * slicing_params.min_layer_height;
    while slice_z < slicing_params.object_print_z_height() {
        height = slicing_params.min_layer_height;
        let mut next = idx_layer_height_profile + 2;
        if idx_layer_height_profile < layer_height_profile.len() {
            loop {
                if next >= layer_height_profile.len()
                    || slice_z < layer_height_profile[next] * shrinkage_compensation_z
                {
                    break;
                }
                idx_layer_height_profile = next;
                next += 2;
            }
            let z1 = layer_height_profile[idx_layer_height_profile] * shrinkage_compensation_z;
            let h1 = layer_height_profile[idx_layer_height_profile + 1];
            height = h1;
            if next < layer_height_profile.len() {
                let z2 = layer_height_profile[next] * shrinkage_compensation_z;
                let h2 = layer_height_profile[next + 1];
                height = lerp(h1, h2, (slice_z - z1) / (z2 - z1));
                debug_assert!(
                    height >= slicing_params.min_layer_height - EPSILON
                        && height <= slicing_params.max_layer_height + EPSILON
                );
            }
        }
        slice_z = print_z + 0.5 * height;
        if slice_z >= slicing_params.object_print_z_height() {
            break;
        }
        debug_assert!(height > slicing_params.min_layer_height - EPSILON);
        debug_assert!(height < slicing_params.max_layer_height + EPSILON);
        out.push(print_z);
        print_z += height;
        slice_z = print_z + 0.5 * slicing_params.min_layer_height;
        out.push(print_z);
    }

    // Deviation: upstream calls this unconditionally; it dereferences `out.back()`, which
    // is undefined for an empty series (a zero-height object). Guarded here.
    if is_precise_z_height && !out.is_empty() {
        adjust_layer_series_to_align_object_height(slicing_params, &mut out);
    }
    out
}

/// `check_object_layers_fixed`: does the layer height profile describe a fixed layer
/// height profile?
pub fn check_object_layers_fixed(slicing_params: &SlicingParameters, layer_height_profile: &[f64]) -> bool {
    debug_assert!(layer_height_profile.len() >= 4);
    #[allow(clippy::manual_is_multiple_of)] // is_multiple_of() needs Rust 1.87, MSRV is 1.85
    {
        debug_assert!(layer_height_profile.len() % 2 == 0);
    }
    debug_assert!(layer_height_profile[0] == 0.0);

    if layer_height_profile.len() != 4 && layer_height_profile.len() != 8 {
        return false;
    }

    let fixed_step1 = is_approx(layer_height_profile[1], layer_height_profile[3]);
    let fixed_step2 = layer_height_profile.len() == 4
        || (layer_height_profile[2] == layer_height_profile[4]
            && is_approx(layer_height_profile[5], layer_height_profile[7]));

    if !fixed_step1 || !fixed_step2 {
        return false;
    }

    if layer_height_profile[2] < 0.5 * slicing_params.first_object_layer_height + EPSILON
        || !is_approx(layer_height_profile[3], slicing_params.first_object_layer_height)
    {
        return false;
    }

    let z_max = layer_height_profile[layer_height_profile.len() - 2];
    let z_2nd = slicing_params.first_object_layer_height + 0.5 * slicing_params.layer_height;
    if z_2nd > z_max {
        return true;
    }
    if z_2nd < layer_height_profile[layer_height_profile.len() - 4] + EPSILON
        || !is_approx(*layer_height_profile.last().unwrap(), slicing_params.layer_height)
    {
        return false;
    }

    true
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fixed_params(object_height: f64, layer_height: f64, first_layer_height: f64) -> SlicingParameters {
        SlicingParameters {
            valid: true,
            layer_height,
            min_layer_height: 0.01,
            max_layer_height: 0.3,
            first_print_layer_height: first_layer_height,
            first_object_layer_height: first_layer_height,
            object_print_z_min: 0.0,
            object_print_z_max: object_height,
            object_print_z_uncompensated_max: object_height,
            object_shrinkage_compensation_z: 1.0,
            ..SlicingParameters::default()
        }
    }

    /// The flat height profile a fixed layer height produces: two `(z, h)` pairs.
    fn flat_profile(p: &SlicingParameters) -> Vec<f64> {
        vec![
            0.0,
            p.first_object_layer_height,
            p.first_object_layer_height,
            p.first_object_layer_height,
            p.first_object_layer_height,
            p.layer_height,
            p.object_print_z_uncompensated_height(),
            p.layer_height,
        ]
    }

    #[test]
    fn fixed_layer_height_gives_the_expected_layer_count() {
        // 20 mm tall object, 0.2 mm layers, 0.2 mm first layer -> 100 layers.
        let p = fixed_params(20.0, 0.2, 0.2);
        let profile = flat_profile(&p);
        let layers = generate_object_layers(&p, &profile, false);
        assert_eq!(layers.len() % 2, 0);
        assert_eq!(layers.len() / 2, 100);
        assert!((layers[0] - 0.0).abs() < 1e-9);
        assert!((layers[1] - 0.2).abs() < 1e-9);
        assert!((layers[layers.len() - 1] - 20.0).abs() < 1e-6);
    }

    #[test]
    fn layers_are_contiguous() {
        let p = fixed_params(10.0, 0.15, 0.25);
        let profile = flat_profile(&p);
        let layers = generate_object_layers(&p, &profile, false);
        for i in (2..layers.len()).step_by(2) {
            assert!((layers[i] - layers[i - 1]).abs() < 1e-9, "gap at layer {i}");
        }
    }

    #[test]
    fn check_object_layers_fixed_accepts_a_flat_profile() {
        let p = fixed_params(20.0, 0.2, 0.2);
        assert!(check_object_layers_fixed(&p, &flat_profile(&p)));
    }

    #[test]
    fn check_object_layers_fixed_rejects_a_varying_profile() {
        let p = fixed_params(20.0, 0.2, 0.2);
        let mut profile = flat_profile(&p);
        profile[7] = 0.3;
        assert!(!check_object_layers_fixed(&p, &profile));
    }

    #[test]
    fn smoothing_keeps_a_flat_profile_flat() {
        let p = fixed_params(20.0, 0.2, 0.2);
        // A long, already-flat profile: (z, h) pairs every 0.2 mm.
        let mut profile: Vec<f64> = Vec::new();
        for i in 0..40 {
            profile.push(i as f64 * 0.2);
            profile.push(0.2);
        }
        let out = smooth_height_profile(&profile, &p, &HeightProfileSmoothingParams::default());
        assert_eq!(out.len(), profile.len());
        for (a, b) in out.iter().zip(profile.iter()) {
            assert!((a - b).abs() < 1e-6, "{a} != {b}");
        }
    }

    #[test]
    fn raft_shifts_the_object_up() {
        let mut p = fixed_params(20.0, 0.2, 0.2);
        p.base_raft_layers = 1;
        p.interface_raft_layers = 1;
        p.first_object_layer_bridging = false;
        assert!(p.has_raft());
        assert_eq!(p.raft_layers(), 2);
        assert!(!p.first_object_layer_height_fixed());
    }
}
