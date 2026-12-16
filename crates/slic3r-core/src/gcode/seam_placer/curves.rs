//! Port of the parts of libslic3r/Geometry/Curves.hpp and
//! libslic3r/Geometry/Bicubic.hpp that libslic3r/GCode/SeamPlacer.cpp uses:
//! `CubicBSplineKernel`, `PiecewiseFittedCurve` and `fit_cubic_bspline`
//! (i.e. `fit_curve<CubicBSplineKernel, 2, float>`).
//!
//! Not ported (no caller in the headless pipeline): `PolynomialCurve` /
//! `fit_polynomial`, `fit_linear_spline`, `fit_catmul_rom_spline` and the
//! `cubic_interpolate` / bicubic image sampling half of `Bicubic.hpp`.
//!
//! # The least-squares solve
//!
//! Upstream solves the weighted least-squares system with Eigen's
//! `fullPivHouseholderQr().solve()`. That is reproduced here by
//! [`least_squares_solve`]: Householder QR with *column* pivoting, with the
//! coefficients of the numerically-rank-deficient trailing columns left at zero.
//! For a full-rank system - which is what the seam alignment feeds it whenever
//! every spline segment sees at least one observation - column-pivoted QR and
//! Eigen's full-pivoting QR produce the same least-squares solution up to
//! rounding. When the system *is* rank deficient the two can differ in the null
//! space; Eigen's row pivoting is not reproduced.

/// `CubicKernelWrapper<BicubicInternal::CubicBSplineKernel<float>>::kernel_span`.
pub const KERNEL_SPAN: usize = 4;

/// `CubicKernelWrapper<CubicBSplineKernel>::kernel(x)`.
///
/// The coefficients are the cubic B-spline basis written out as two polynomials,
/// `a1x` on `[0, 1]` and `a0x` on `(1, 2)`, exactly as `Bicubic.hpp` spells them.
pub fn cubic_bspline_kernel(x: f32) -> f32 {
    // a00 = 1/6, a01 = -3/6, a02 = 3/6, a03 = -1/6
    const A00: f32 = 1.0 / 6.0;
    const A01: f32 = -3.0 / 6.0;
    const A02: f32 = 3.0 / 6.0;
    const A03: f32 = -1.0 / 6.0;
    // a10 = 4/6, a11 = 0, a12 = -6/6, a13 = 3/6
    const A10: f32 = 4.0 / 6.0;
    const A11: f32 = 0.0;
    const A12: f32 = -6.0 / 6.0;
    const A13: f32 = 3.0 / 6.0;

    let mut x = x.abs();
    if x >= 2.0 {
        return 0.0;
    }
    if x <= 1.0 {
        let x2 = x * x;
        let x3 = x2 * x;
        return A10 + A11 * x + A12 * x2 + A13 * x3;
    }
    debug_assert!(x > 1.0 && x < 2.0);
    x -= 1.0;
    let x2 = x * x;
    let x3 = x2 * x;
    A00 + A01 * x + A02 * x2 + A03 * x3
}

/// `PiecewiseFittedCurve<2, float, CubicBSplineKernel<float>>`.
#[derive(Debug, Clone, Default)]
pub struct PiecewiseFittedCurve2f {
    /// `coefficients`, stored row major as `[dim][parameter]` (Eigen stores the
    /// same matrix column major; the indexing here is by name, not by layout).
    pub coefficients: [Vec<f32>; 2],
    pub start: f32,
    pub segment_size: f32,
    pub endpoints_level_of_freedom: usize,
}

impl PiecewiseFittedCurve2f {
    /// `PiecewiseFittedCurve::get_fitted_value(observation_point)`.
    pub fn get_fitted_value(&self, observation_point: f32) -> [f32; 2] {
        let mut result = [0.0f32; 2];
        let params_count = self.coefficients[0].len();
        if params_count == 0 {
            return result;
        }
        // Find the corresponding segment index; the kernels are centered.
        let middle_right_segment_index =
            ((observation_point - self.start) / self.segment_size).floor() as i32;
        // The first segment affected by this point, deduced from the kernel span.
        let start_segment_idx = middle_right_segment_index - (KERNEL_SPAN / 2) as i32 + 1;
        for segment_index in start_segment_idx..start_segment_idx + KERNEL_SPAN as i32 {
            let segment_start = self.start + segment_index as f32 * self.segment_size;
            let normalized_segment_distance = (segment_start - observation_point) / self.segment_size;

            let parameter_index = segment_index + self.endpoints_level_of_freedom as i32;
            let parameter_index = parameter_index.clamp(0, params_count as i32 - 1) as usize;
            let k = cubic_bspline_kernel(normalized_segment_distance);
            result[0] += k * self.coefficients[0][parameter_index];
            result[1] += k * self.coefficients[1][parameter_index];
        }
        result
    }
}

/// `fit_curve<CubicBSplineKernel<float>, 2, float>(observations, observation_points, weights, segments_count, endpoints_level_of_freedom)`.
///
/// `fit_cubic_bspline` is this with `endpoints_level_of_freedom` defaulted to 0,
/// which is the only way `SeamPlacer::align_seam_points` calls it.
pub fn fit_cubic_bspline(
    observations: &[[f32; 2]],
    observation_points: &[f32],
    weights: &[f32],
    segments_count: usize,
    endpoints_level_of_freedom: usize,
) -> PiecewiseFittedCurve2f {
    debug_assert!(segments_count > 0);
    debug_assert!(!observations.is_empty());
    debug_assert_eq!(observation_points.len(), observations.len());
    debug_assert_eq!(observation_points.len(), weights.len());
    debug_assert!(segments_count <= observations.len());

    // The square roots of the weights are applied to both the design matrix and
    // the observed data: https://en.wikipedia.org/wiki/Weighted_least_squares
    let sqrt_weights: Vec<f32> = weights
        .iter()
        .map(|&w| {
            debug_assert!(w > 0.0);
            w.sqrt()
        })
        .collect();

    let valid_length = observation_points[observation_points.len() - 1] - observation_points[0];
    let segment_size = valid_length / segments_count as f32;
    let mut result = PiecewiseFittedCurve2f {
        coefficients: [Vec::new(), Vec::new()],
        start: observation_points[0],
        segment_size,
        endpoints_level_of_freedom,
    };

    // Observed data, scaled by the square roots of the weights.
    let data_points: [Vec<f32>; 2] = [
        (0..observations.len())
            .map(|i| observations[i][0] * sqrt_weights[i])
            .collect(),
        (0..observations.len())
            .map(|i| observations[i][1] * sqrt_weights[i])
            .collect(),
    ];

    // The parameter count is always one more than the segment count so that the
    // parametric space of the curve is symmetric; without this the end of the
    // curve is less flexible than the beginning.
    let parameters_count = segments_count + 1 + 2 * endpoints_level_of_freedom;
    let rows = observation_points.len();
    // Design matrix T, row major.
    let mut t = vec![0.0f32; rows * parameters_count];
    for i in 0..rows {
        let observation_point = observation_points[i];
        let middle_right_segment_index =
            ((observation_point - result.start) / result.segment_size).floor() as i32;
        let start_segment_idx = middle_right_segment_index - (KERNEL_SPAN / 2) as i32 + 1;
        for segment_index in start_segment_idx..start_segment_idx + KERNEL_SPAN as i32 {
            let segment_start = result.start + segment_index as f32 * result.segment_size;
            let normalized_segment_distance = (segment_start - observation_point) / result.segment_size;

            let parameter_index = segment_index + endpoints_level_of_freedom as i32;
            let parameter_index = parameter_index.clamp(0, parameters_count as i32 - 1) as usize;
            // `+=`, not `=`: several clamped segments can land on the same
            // parameter at the ends of the curve.
            t[i * parameters_count + parameter_index] +=
                cubic_bspline_kernel(normalized_segment_distance) * sqrt_weights[i];
        }
    }

    // Solve for the linear least-squares fit, one right-hand side per dimension.
    for (dim, rhs) in data_points.iter().enumerate() {
        result.coefficients[dim] = least_squares_solve(&t, rows, parameters_count, rhs);
    }

    result
}

/// A least-squares solve of the overdetermined system `a * x ~= b` by Householder
/// QR with column pivoting - see the module doc on how this relates to Eigen's
/// `fullPivHouseholderQr`.
///
/// `a` is `rows x cols`, row major. Returns `x` with `cols` entries.
pub fn least_squares_solve(a: &[f32], rows: usize, cols: usize, b: &[f32]) -> Vec<f32> {
    debug_assert_eq!(a.len(), rows * cols);
    debug_assert_eq!(b.len(), rows);

    // Work in f64: Eigen's decomposition of a float matrix stays in float, but
    // the extra precision only removes rounding noise from a solve whose result
    // is then narrowed back to f32.
    let mut m: Vec<f64> = a.iter().map(|&v| f64::from(v)).collect();
    let mut rhs: Vec<f64> = b.iter().map(|&v| f64::from(v)).collect();
    let mut perm: Vec<usize> = (0..cols).collect();

    let n = rows.min(cols);
    // Squared column norms, updated as the factorization proceeds.
    let mut col_norm2: Vec<f64> = (0..cols)
        .map(|j| (0..rows).map(|i| m[i * cols + j] * m[i * cols + j]).sum())
        .collect();

    let mut max_pivot = 0.0f64;
    let mut rank = n;
    let mut pivots: Vec<f64> = vec![0.0; n];

    for k in 0..n {
        // Column pivoting: move the column with the largest remaining norm to k.
        let mut best = k;
        for j in (k + 1)..cols {
            if col_norm2[j] > col_norm2[best] {
                best = j;
            }
        }
        if best != k {
            perm.swap(k, best);
            col_norm2.swap(k, best);
            for i in 0..rows {
                m.swap(i * cols + k, i * cols + best);
            }
        }

        // Householder reflector for column k below row k.
        let mut norm = 0.0f64;
        for i in k..rows {
            norm += m[i * cols + k] * m[i * cols + k];
        }
        norm = norm.sqrt();
        if norm == 0.0 {
            pivots[k] = 0.0;
            continue;
        }
        let alpha = if m[k * cols + k] > 0.0 { -norm } else { norm };
        let mut v: Vec<f64> = vec![0.0; rows - k];
        for i in k..rows {
            v[i - k] = m[i * cols + k];
        }
        v[0] -= alpha;
        let vnorm2: f64 = v.iter().map(|x| x * x).sum();
        if vnorm2 > 0.0 {
            // Apply (I - 2 v v^T / v^T v) to the trailing sub-matrix and the rhs.
            for j in k..cols {
                let mut dot = 0.0f64;
                for i in k..rows {
                    dot += v[i - k] * m[i * cols + j];
                }
                let f = 2.0 * dot / vnorm2;
                for i in k..rows {
                    m[i * cols + j] -= f * v[i - k];
                }
            }
            let mut dot = 0.0f64;
            for i in k..rows {
                dot += v[i - k] * rhs[i];
            }
            let f = 2.0 * dot / vnorm2;
            for i in k..rows {
                rhs[i] -= f * v[i - k];
            }
        }
        pivots[k] = m[k * cols + k].abs();
        if pivots[k] > max_pivot {
            max_pivot = pivots[k];
        }

        // Downdate the remaining column norms.
        for j in (k + 1)..cols {
            col_norm2[j] -= m[k * cols + j] * m[k * cols + j];
            if col_norm2[j] < 0.0 {
                col_norm2[j] = 0.0;
            }
        }
    }

    // Eigen's rank threshold: `epsilon * max(rows, cols) * max_pivot`.
    let threshold = f64::EPSILON * (rows.max(cols) as f64) * max_pivot;
    for (k, &pivot) in pivots.iter().enumerate() {
        if pivot <= threshold {
            rank = k;
            break;
        }
    }

    // Back substitution over the leading `rank` columns; the rest stay zero.
    let mut y = vec![0.0f64; cols];
    for k in (0..rank).rev() {
        let mut sum = rhs[k];
        for j in (k + 1)..rank {
            sum -= m[k * cols + j] * y[j];
        }
        y[k] = sum / m[k * cols + k];
    }

    // Undo the column permutation.
    let mut x = vec![0.0f32; cols];
    for k in 0..cols {
        x[perm[k]] = y[k] as f32;
    }
    x
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A least-squares solve of a system with an exact solution must find it.
    #[test]
    fn least_squares_recovers_exact_solution() {
        // 3x2 system, exactly solvable: x = [1, 2].
        let a = [1.0f32, 0.0, 0.0, 1.0, 1.0, 1.0];
        let b = [1.0f32, 2.0, 3.0];
        let x = least_squares_solve(&a, 3, 2, &b);
        assert!((x[0] - 1.0).abs() < 1e-5, "{x:?}");
        assert!((x[1] - 2.0).abs() < 1e-5, "{x:?}");
    }

    /// A rank-deficient system must not produce NaN; the trailing coefficients
    /// stay at zero, mirroring what a rank-revealing QR solve does.
    #[test]
    fn least_squares_handles_rank_deficiency() {
        // The second column is all zeros, so the system has rank 1.
        let a = [1.0f32, 0.0, 2.0, 0.0, 3.0, 0.0];
        let b = [1.0f32, 2.0, 3.0];
        let x = least_squares_solve(&a, 3, 2, &b);
        assert!(x.iter().all(|v| v.is_finite()), "{x:?}");
        assert_eq!(x[1], 0.0);
        assert!((x[0] - 1.0).abs() < 1e-5, "{x:?}");
    }

    /// The cubic B-spline kernel is a partition of unity at integer offsets and
    /// vanishes outside `[-2, 2]`.
    #[test]
    fn cubic_bspline_kernel_matches_upstream_coefficients() {
        assert_eq!(cubic_bspline_kernel(2.0), 0.0);
        assert_eq!(cubic_bspline_kernel(-2.5), 0.0);
        // kernel(0) = a10 = 4/6.
        assert!((cubic_bspline_kernel(0.0) - 4.0 / 6.0).abs() < 1e-6);
        // kernel(1) = a10 + a12 + a13 = 4/6 - 1 + 1/2 = 1/6.
        assert!((cubic_bspline_kernel(1.0) - 1.0 / 6.0).abs() < 1e-6);
        assert!((cubic_bspline_kernel(-1.0) - 1.0 / 6.0).abs() < 1e-6);
        // Partition of unity: the four integer-offset kernels sum to 1.
        let s: f32 = (-2..=1).map(|i| cubic_bspline_kernel(i as f32 + 0.25)).sum();
        assert!((s - 1.0).abs() < 1e-6, "{s}");
    }

    /// Fitting a straight line through collinear observations must reproduce it.
    #[test]
    fn fit_cubic_bspline_follows_a_line() {
        let observations: Vec<[f32; 2]> = (0..10).map(|i| [i as f32, 2.0 * i as f32]).collect();
        let observation_points: Vec<f32> = (0..10).map(|i| i as f32).collect();
        let weights = vec![1.0f32; 10];
        let curve = fit_cubic_bspline(&observations, &observation_points, &weights, 2, 0);
        for i in 2..8 {
            let v = curve.get_fitted_value(i as f32);
            assert!((v[0] - i as f32).abs() < 0.5, "x at {i}: {v:?}");
            assert!((v[1] - 2.0 * i as f32).abs() < 1.0, "y at {i}: {v:?}");
        }
    }
}
