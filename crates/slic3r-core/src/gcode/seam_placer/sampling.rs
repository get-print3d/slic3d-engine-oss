//! Port of libslic3r/TriangleSetSampling.{hpp,cpp} (OrcaSlicer v2.3.2),
//! plus the `std::mt19937_64` it draws from.
//!
//! `TriangleSetSampling.cpp` has only one caller in the headless pipeline -
//! `SeamPlacer::compute_global_occlusion` - so it lives beside the seam placer
//! until it gets a module of its own.
//!
//! # Determinism
//!
//! Upstream seeds `std::mt19937_64` with the constant 27644437 "so that results
//! are deterministic". MT19937-64 itself is specified by the standard, so
//! [`Mt19937_64`] reproduces it exactly. `std::uniform_real_distribution<double>`
//! over `[0, 1)` is *not* specified, though: it is `generate_canonical<double,
//! 53>`, whose implementation differs between standard libraries. This port
//! follows libstdc++, where for a 64-bit engine and a 53-bit mantissa the loop
//! runs a single iteration and the result is `x / 2^64`. Upstream's own output
//! therefore differs between a libstdc++ and an MSVC build; this matches the
//! libstdc++ one.

use crate::point::Vec3f;

/// `std::mt19937_64`.
pub struct Mt19937_64 {
    state: [u64; Self::NN],
    index: usize,
}

impl Mt19937_64 {
    const NN: usize = 312;
    const MM: usize = 156;
    const MATRIX_A: u64 = 0xB5026F5AA96619E9;
    /// Most significant 33 bits.
    const UM: u64 = 0xFFFF_FFFF_8000_0000;
    /// Least significant 31 bits.
    const LM: u64 = 0x7FFF_FFFF;

    /// `std::mt19937_64(seed)`.
    pub fn new(seed: u64) -> Self {
        let mut state = [0u64; Self::NN];
        state[0] = seed;
        for i in 1..Self::NN {
            state[i] = 6364136223846793005u64
                .wrapping_mul(state[i - 1] ^ (state[i - 1] >> 62))
                .wrapping_add(i as u64);
        }
        Self {
            state,
            index: Self::NN,
        }
    }

    /// `operator()`: the next 64-bit output.
    pub fn next_u64(&mut self) -> u64 {
        if self.index >= Self::NN {
            self.twist();
        }
        let mut x = self.state[self.index];
        self.index += 1;
        x ^= (x >> 29) & 0x5555555555555555;
        x ^= (x << 17) & 0x71D67FFFEDA60000;
        x ^= (x << 37) & 0xFFF7EEE000000000;
        x ^= x >> 43;
        x
    }

    fn twist(&mut self) {
        const MAG01: [u64; 2] = [0, Mt19937_64::MATRIX_A];
        for i in 0..Self::NN {
            let x = (self.state[i] & Self::UM) | (self.state[(i + 1) % Self::NN] & Self::LM);
            self.state[i] = self.state[(i + Self::MM) % Self::NN] ^ (x >> 1) ^ MAG01[(x & 1) as usize];
        }
        self.index = 0;
    }

    /// `std::uniform_real_distribution<double>{}(engine)` over `[0, 1)`, as
    /// libstdc++ implements it for a 64-bit engine - see the module doc.
    pub fn next_canonical_f64(&mut self) -> f64 {
        // `__sum / __tmp` with a single loop iteration: sum = x, tmp = 2^64.
        self.next_u64() as f64 / 18446744073709551616.0
    }
}

/// `struct TriangleSetSamples`.
#[derive(Debug, Clone, Default)]
pub struct TriangleSetSamples {
    pub total_area: f32,
    pub positions: Vec<Vec3f>,
    pub normals: Vec<Vec3f>,
    pub triangle_indices: Vec<usize>,
}

/// `sample_its_uniform_parallel(samples_count, triangle_set)`.
///
/// Upstream quirks, preserved:
///
/// * `triangles_area` is a `double` vector, but `area_sum` that accumulates it is
///   a `float`. The `float` running sum is what keys the lookup map *and* what
///   scales the random draw, so the narrowing is load bearing.
/// * The lookup structure is a `std::map<double, size_t>`, so two triangles whose
///   running area sums compare equal (a zero-area triangle) collapse into one
///   entry holding the *later* index. The cumulative sums are non-decreasing, so
///   equal keys are adjacent and "keep the last" reproduces that.
/// * `upper_bound(t_sample)` is dereferenced without an end check; `t_sample` is
///   strictly below `area_sum` because the draw is in `[0, 1)`, so the last entry
///   always answers. The clamp here makes that explicit rather than relying on it.
pub fn sample_its_uniform_parallel(
    samples_count: usize,
    vertices: &[Vec3f],
    indices: &[[i32; 3]],
) -> TriangleSetSamples {
    let mut triangles_area: Vec<f64> = Vec::with_capacity(indices.len());
    for tri in indices {
        let a = vertices[tri[0] as usize];
        let b = vertices[tri[1] as usize];
        let c = vertices[tri[2] as usize];
        triangles_area.push(0.5 * f64::from((b - a).cross(c - a).norm() as f32));
    }

    // `std::map<double, size_t> area_sum_to_triangle_idx`, kept as a sorted
    // (key, value) vector because the keys are produced in non-decreasing order.
    let mut area_sum_to_triangle_idx: Vec<(f64, usize)> = Vec::with_capacity(indices.len());
    let mut area_sum = 0.0f32;
    for (t_idx, &area) in triangles_area.iter().enumerate() {
        // `area_sum += triangles_area[t_idx]` with a `float` left-hand side and a
        // `double` right-hand side: C++ promotes `area_sum`, adds in `double` and
        // rounds the sum back to `float` once. Spelled that way here so the
        // statement reads like upstream's, though it is provably the same value
        // as adding in `float`: `area` is `0.5 * f64::from(a_float)`, and halving
        // a `float` is exact, so the addend is itself a `float`; the `double` sum
        // of two `float`s is exact, so rounding it once is correctly-rounded
        // `float` addition. Checked over a million random pairs as well.
        area_sum = (f64::from(area_sum) + area) as f32;
        let key = f64::from(area_sum);
        match area_sum_to_triangle_idx.last_mut() {
            // `map[key] = t_idx` on an existing key overwrites the value.
            Some(last) if last.0 == key => last.1 = t_idx,
            _ => area_sum_to_triangle_idx.push((key, t_idx)),
        }
    }

    let mut mersenne_engine = Mt19937_64::new(27644437);
    // `std::generate` fills the samples in order, three draws each.
    let mut random_samples: Vec<[f64; 3]> = Vec::with_capacity(samples_count);
    for _ in 0..samples_count {
        let x = mersenne_engine.next_canonical_f64();
        let y = mersenne_engine.next_canonical_f64();
        let z = mersenne_engine.next_canonical_f64();
        random_samples.push([x, y, z]);
    }

    let mut result = TriangleSetSamples {
        total_area: area_sum,
        positions: vec![Vec3f::zero(); samples_count],
        normals: vec![Vec3f::zero(); samples_count],
        triangle_indices: vec![0; samples_count],
    };
    if area_sum_to_triangle_idx.is_empty() {
        return result;
    }

    for (s_idx, sample) in random_samples.iter().enumerate() {
        let t_sample = sample[0] * f64::from(area_sum);
        // `std::map::upper_bound(t_sample)`: the first entry whose key is
        // strictly greater than `t_sample`.
        let pos = area_sum_to_triangle_idx.partition_point(|e| e.0 <= t_sample);
        let t_idx = area_sum_to_triangle_idx[pos.min(area_sum_to_triangle_idx.len() - 1)].1;

        let sq_u = sample[1].sqrt();
        let v = sample[2];

        let a = vertices[indices[t_idx][0] as usize];
        let b = vertices[indices[t_idx][1] as usize];
        let c = vertices[indices[t_idx][2] as usize];

        result.positions[s_idx] =
            a * (1.0 - sq_u) as f32 + b * (sq_u * (1.0 - v)) as f32 + c * (v * sq_u) as f32;
        result.normals[s_idx] = (b - a).cross(c - b).normalized();
        result.triangle_indices[s_idx] = t_idx;
    }

    result
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `std::mt19937_64` is specified, so its outputs are a fixed sequence, and
    /// `TriangleSetSampling.cpp`'s seed is the constant 27644437.
    ///
    /// Both vectors come from an implementation written separately from this one,
    /// straight from the published MT19937-64 algorithm (its three-phase twist,
    /// where this module folds the phases into one indexed loop). The default
    /// seed 5489 is included because its first output, 14514284786278117030, is
    /// the figure the reference implementation's own output file carries, so the
    /// independent implementation is itself anchored.
    #[test]
    fn mt19937_64_reproduces_the_seeded_sequence() {
        let mut e = Mt19937_64::new(5489);
        assert_eq!(
            (0..3).map(|_| e.next_u64()).collect::<Vec<u64>>(),
            vec![14514284786278117030, 4620546740167642908, 13109570281517897720]
        );

        let mut e = Mt19937_64::new(27644437);
        assert_eq!(
            (0..4).map(|_| e.next_u64()).collect::<Vec<u64>>(),
            vec![
                17271273364332613761,
                11351534403888657903,
                11812141497090924597,
                12647900691235997418
            ]
        );
    }

    /// `std::uniform_real_distribution<double>` over `[0, 1)` is
    /// `generate_canonical<double, 53>`, which for a 64-bit engine takes one
    /// draw and divides by 2^64 - in libstdc++ and in MSVC alike.
    #[test]
    fn the_canonical_draw_is_one_engine_output_over_two_to_the_64() {
        let mut a = Mt19937_64::new(27644437);
        let mut b = Mt19937_64::new(27644437);
        for _ in 0..8 {
            let x = a.next_u64();
            let c = b.next_canonical_f64();
            assert_eq!(c, x as f64 / 18446744073709551616.0);
            assert!((0.0..1.0).contains(&c));
        }
    }

    /// A zero-area triangle leaves the running area sum unchanged, so its map key
    /// collides with its predecessor's and `map[key] = t_idx` keeps the *later*
    /// index. Every sample that would have picked the earlier triangle picks the
    /// degenerate one instead - an upstream quirk the sorted-vector stand-in has
    /// to reproduce, because it moves sample positions.
    #[test]
    fn a_zero_area_triangle_takes_over_its_predecessors_key() {
        let vertices = vec![
            Vec3f::new(0.0, 0.0, 0.0),
            Vec3f::new(1.0, 0.0, 0.0),
            Vec3f::new(0.0, 1.0, 0.0),
            // A second, identical triangle displaced in x, so the two are
            // distinguishable by the sample positions they produce.
            Vec3f::new(10.0, 0.0, 0.0),
            Vec3f::new(11.0, 0.0, 0.0),
            Vec3f::new(10.0, 1.0, 0.0),
        ];
        // Face 1 is degenerate: three collinear points, zero area.
        let degenerate = vec![[0, 1, 2], [3, 4, 4], [3, 4, 5]];
        let plain = vec![[0, 1, 2], [3, 4, 5]];

        let with_degenerate = sample_its_uniform_parallel(256, &vertices, &degenerate);
        let without = sample_its_uniform_parallel(256, &vertices, &plain);

        // The degenerate face contributes no area, so the totals agree.
        assert_eq!(with_degenerate.total_area, without.total_area);
        // ... but it owns the first face's key, so every sample that the plain
        // mesh sends to face 0 the degenerate mesh sends to face 1.
        assert!(
            with_degenerate.triangle_indices.contains(&1),
            "the zero-area face never won a sample, so the collision is untested"
        );
        for (s, (&a, &b)) in with_degenerate
            .triangle_indices
            .iter()
            .zip(without.triangle_indices.iter())
            .enumerate()
        {
            let expected = if b == 0 { 1 } else { 2 };
            assert_eq!(a, expected, "sample {s}: plain picked {b}, degenerate picked {a}");
        }
    }

    /// The whole point of the `float` running sum: it is what keys the map *and*
    /// what scales the draw, so a mesh whose exact area sum is not representable
    /// in `float` still samples against the narrowed value.
    ///
    /// This does *not* discriminate how the sum is accumulated. `area` is
    /// `0.5 *` a `float`, halving a `float` is exact, and the `double` sum of two
    /// `float`s is exact - so `fl(f64(sum) + area)` and `fl(sum + fl(area))` are
    /// the same number for every input this function can see. The `f64`
    /// accumulation in the body is there to read like upstream's statement, not
    /// to change an answer, and no test can tell the two apart.
    #[test]
    fn the_total_area_is_the_float_running_sum_not_the_double_one() {
        // 1024 unit-ish triangles whose exact double sum needs more than 24 bits
        // of mantissa, so the float sum drifts away from it.
        let mut vertices = Vec::new();
        let mut indices: Vec<[i32; 3]> = Vec::new();
        let mut exact = 0.0f64;
        for i in 0..1024i32 {
            let h = 1.0 + (i as f32) * 1e-4;
            let b = i * 3;
            vertices.push(Vec3f::new(0.0, 0.0, 0.0));
            vertices.push(Vec3f::new(1.0, 0.0, 0.0));
            vertices.push(Vec3f::new(0.0, h, 0.0));
            indices.push([b, b + 1, b + 2]);
            exact += 0.5 * f64::from(h);
        }
        let s = sample_its_uniform_parallel(16, &vertices, &indices);

        let mut narrowed = 0.0f32;
        for i in 0..1024i32 {
            narrowed = (f64::from(narrowed) + 0.5 * f64::from(1.0 + (i as f32) * 1e-4)) as f32;
        }
        assert_eq!(s.total_area, narrowed);
        assert_ne!(
            f64::from(s.total_area),
            exact,
            "pick a mesh whose float sum actually drifts, or this proves nothing"
        );
    }
}
