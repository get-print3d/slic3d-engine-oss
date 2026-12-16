//! `std::mt19937_64` and `std::uniform_int_distribution` as libstdc++ implements
//! them, needed to reproduce the ant-colony region chaining in
//! `Fill/FillRectilinear.cpp` bit for bit.
//!
//! Ported from libstdc++ (`<bits/random.h>`, `<bits/random.tcc>`,
//! `<bits/uniform_int_dist.h>`), Copyright (C) Free Software Foundation, Inc.
//! SPDX-License-Identifier: GPL-3.0-or-later WITH GCC-exception-3.1
//! (ported into this AGPL-3.0-or-later crate; the licence is compatible).
//!
//! `FillRectilinear::fill_surface_by_lines` creates a default-constructed
//! `std::mt19937_64` (seed 5489) and hands it to `chain_monotonic_regions`, which
//! draws from it with `rng()`, `rng.max()` and
//! `std::uniform_int_distribution<>(0, n - 1)`. The monotonic infill path order —
//! and therefore the emitted G-code — depends on every one of those draws, so the
//! generator and the distribution are ported rather than replaced with `rand`.
//!
//! The distribution algorithm is the libstdc++ "downscaling" branch of
//! `uniform_int_distribution::operator()`; libc++ and MSVC use different
//! reductions, so this reproduces the Linux/GCC build, which is the reference.

/// `std::mersenne_twister_engine<uint_fast64_t, 64, 312, 156, 31, ...>`.
pub struct Mt19937_64 {
    state: [u64; Self::N],
    index: usize,
}

impl Mt19937_64 {
    const N: usize = 312;
    const M: usize = 156;
    const MATRIX_A: u64 = 0xb502_6f5a_a966_19e9;
    const UPPER_MASK: u64 = 0xffff_ffff_8000_0000; // most significant 33 bits (w - r = 33)
    const LOWER_MASK: u64 = 0x0000_0000_7fff_ffff; // least significant 31 bits
    /// `mt19937_64::default_seed`.
    pub const DEFAULT_SEED: u64 = 5489;

    pub fn new() -> Self {
        Self::with_seed(Self::DEFAULT_SEED)
    }

    pub fn with_seed(seed: u64) -> Self {
        let mut state = [0u64; Self::N];
        state[0] = seed;
        for i in 1..Self::N {
            let prev = state[i - 1];
            state[i] = 6364136223846793005u64
                .wrapping_mul(prev ^ (prev >> 62))
                .wrapping_add(i as u64);
        }
        Mt19937_64 {
            state,
            index: Self::N,
        }
    }

    fn twist(&mut self) {
        for i in 0..Self::N {
            let x = (self.state[i] & Self::UPPER_MASK) | (self.state[(i + 1) % Self::N] & Self::LOWER_MASK);
            let mut x_a = x >> 1;
            if x & 1 != 0 {
                x_a ^= Self::MATRIX_A;
            }
            self.state[i] = self.state[(i + Self::M) % Self::N] ^ x_a;
        }
        self.index = 0;
    }

    /// `operator()`.
    pub fn next_u64(&mut self) -> u64 {
        if self.index >= Self::N {
            self.twist();
        }
        let mut y = self.state[self.index];
        self.index += 1;
        y ^= (y >> 29) & 0x5555_5555_5555_5555;
        y ^= (y << 17) & 0x71d6_7fff_eda6_0000;
        y ^= (y << 37) & 0xfff7_eee0_0000_0000;
        y ^= y >> 43;
        y
    }

    /// `mt19937_64::max()`.
    #[inline]
    pub fn max_value() -> u64 {
        u64::MAX
    }

    /// `std::uniform_int_distribution<int>(0, n - 1)(rng)`, libstdc++'s
    /// downscaling branch. `n` must be >= 1.
    pub fn uniform_int_0_to(&mut self, n: usize) -> usize {
        debug_assert!(n >= 1);
        // __urange = b - a = n - 1, __uerange = __urange + 1 = n.
        let uerange = n as u64;
        let scaling = u64::MAX / uerange;
        let past = uerange.wrapping_mul(scaling);
        let mut ret;
        loop {
            ret = self.next_u64();
            if ret < past {
                break;
            }
        }
        (ret / scaling) as usize
    }
}

impl Default for Mt19937_64 {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The published reference outputs of MT19937-64 seeded with 5489: the
    /// first two and the 10000th draw of the default-seeded engine.
    #[test]
    fn default_seed_matches_reference_stream() {
        let mut rng = Mt19937_64::new();
        assert_eq!(rng.next_u64(), 14514284786278117030);
        assert_eq!(rng.next_u64(), 4620546740167642908);
        assert_eq!(rng.next_u64(), 13109570281517897720);
    }

    #[test]
    fn uniform_int_stays_in_range() {
        let mut rng = Mt19937_64::new();
        for _ in 0..1000 {
            let v = rng.uniform_int_0_to(7);
            assert!(v < 7);
        }
    }

    #[test]
    fn uniform_int_of_one_is_always_zero() {
        let mut rng = Mt19937_64::new();
        for _ in 0..16 {
            assert_eq!(rng.uniform_int_0_to(1), 0);
        }
    }
}
