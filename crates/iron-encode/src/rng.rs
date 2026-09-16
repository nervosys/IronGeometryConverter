//! A deterministic random stream.
//!
//! ## Why the engine carries its own
//!
//! Every encoding in this crate is a *training input*. Two properties follow
//! from that, and neither is negotiable:
//!
//! - **Reproducible across runs and machines.** A dataset that cannot be
//!   regenerated bit-for-bit cannot be debugged, and a benchmark computed from
//!   one that silently drifts is not a benchmark. Everything here is integer
//!   arithmetic on `u64` with an explicit conversion to `f64`, so the stream
//!   does not depend on the platform, the standard library's version, or the
//!   order in which threads happen to run.
//! - **Independent of iteration order.** [`stream`] is *counter-based*: sample
//!   `i` is a pure function of `(seed, i)` rather than of everything drawn
//!   before it. Sampling can therefore be parallelised, resumed, or evaluated
//!   for one index in isolation, and still produce the same answer. A
//!   conventional stateful generator forecloses all three.
//!
//! `rand` would supply the algorithm but not either property — `StdRng` is
//! explicitly allowed to change between releases, and its thread-local entry
//! points are stateful. The algorithm itself is fifteen lines.

/// SplitMix64, the finaliser Steele et al. published alongside `SplittableRandom`.
///
/// Chosen because it is stateless given its input, passes BigCrush, and is
/// short enough to verify by reading. It is not cryptographic and is not used
/// anywhere that would want it to be.
#[inline]
pub fn mix(mut z: u64) -> u64 {
    z = z.wrapping_add(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// The `index`-th draw of the stream identified by `seed`.
///
/// The seed is mixed before being combined with the index so that adjacent
/// seeds — 0, 1, 2, which is exactly what a caller enumerating a dataset will
/// use — produce unrelated streams rather than correlated ones.
#[inline]
pub fn stream(seed: u64, index: u64) -> u64 {
    mix(mix(seed).wrapping_add(index.wrapping_mul(0x9E37_79B9_7F4A_7C15)))
}

/// A draw mapped onto `[0, 1)`.
///
/// Built from the top 53 bits, which is the most a `f64` can represent without
/// rounding. The result is exactly representable, so the mapping is the same on
/// every platform — which is the entire reason this function exists rather than
/// a division by `u64::MAX`, whose result depends on the rounding of a value
/// that is not exactly representable.
#[inline]
pub fn unit_f64(bits: u64) -> f64 {
    // 2^-53, written as a literal power of two so it is exact.
    (bits >> 11) as f64 * (1.0 / 9_007_199_254_740_992.0)
}

/// The `index`-th draw of `seed`, mapped onto `[0, 1)`.
#[inline]
pub fn unit(seed: u64, index: u64) -> f64 {
    unit_f64(stream(seed, index))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_draw_is_a_pure_function_of_seed_and_index() {
        // The property the whole crate's reproducibility rests on.
        for i in 0..64 {
            assert_eq!(stream(7, i), stream(7, i));
        }
    }

    #[test]
    fn indices_are_independent_of_the_order_they_are_drawn_in() {
        let forward: Vec<u64> = (0..32).map(|i| stream(11, i)).collect();
        let backward: Vec<u64> = (0..32).rev().map(|i| stream(11, i)).collect();
        let mut reversed = backward;
        reversed.reverse();
        assert_eq!(forward, reversed);
    }

    #[test]
    fn adjacent_seeds_give_unrelated_streams() {
        // The failure this guards against: enumerating a dataset with seeds
        // 0, 1, 2, ... and getting near-identical samples in every item.
        let a: Vec<u64> = (0..16).map(|i| stream(0, i)).collect();
        let b: Vec<u64> = (0..16).map(|i| stream(1, i)).collect();
        assert!(a.iter().zip(&b).all(|(x, y)| x != y));

        // Not merely different — differing in about half their bits.
        let total: u32 = a.iter().zip(&b).map(|(x, y)| (x ^ y).count_ones()).sum();
        let mean = total as f64 / a.len() as f64;
        assert!((mean - 32.0).abs() < 8.0, "mean hamming distance {mean}");
    }

    #[test]
    fn unit_draws_stay_in_the_half_open_interval() {
        for i in 0..10_000 {
            let u = unit(3, i);
            assert!((0.0..1.0).contains(&u), "{u} out of range");
        }
    }

    #[test]
    fn the_extremes_map_exactly() {
        assert_eq!(unit_f64(0), 0.0);
        // All ones is the largest draw, and must still be strictly below one.
        let top = unit_f64(u64::MAX);
        assert!(top < 1.0);
        assert!(top > 1.0 - 1e-15);
    }

    #[test]
    fn unit_draws_are_roughly_uniform() {
        let mut buckets = [0usize; 10];
        let n = 100_000;
        for i in 0..n {
            buckets[(unit(42, i) * 10.0) as usize] += 1;
        }
        let expected = n as f64 / 10.0;
        for (b, count) in buckets.iter().enumerate() {
            let deviation = (*count as f64 - expected).abs() / expected;
            assert!(deviation < 0.05, "bucket {b} off by {deviation}");
        }
    }

    #[test]
    fn the_stream_is_pinned_to_known_values() {
        // A change to the algorithm is a change to every dataset anyone has
        // generated with this crate. It should have to be made deliberately,
        // which means breaking this test rather than silently reshuffling.
        assert_eq!(stream(0, 0), 12_035_550_249_420_947_055);
        assert_eq!(stream(1, 0), 6_791_897_765_849_424_158);
        assert_eq!(stream(0, 1), 12_935_080_325_729_570_654);
    }
}
