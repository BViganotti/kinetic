//! Deterministic pseudo-random numbers.
//!
//! Kinetic never uses OS randomness for planning. Every stochastic planner and
//! IK restart sequence is driven by a `SplitMix64` generator, so a seed fully
//! reproduces a run on any machine.

/// A small, fast, deterministic PRNG.
#[derive(Clone, Debug)]
pub struct Rng {
    state: u64,
}

impl Rng {
    pub fn new(seed: u64) -> Rng {
        Rng {
            state: seed ^ 0x9e37_79b9_7f4a_7c15,
        }
    }

    pub fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    /// Uniform in `[0, 1)`.
    pub fn next_f64(&mut self) -> f64 {
        let bits = self.next_u64() >> 11;
        bits as f64 * (1.0 / (1u64 << 53) as f64)
    }

    /// Uniform in `[0, bound)`. Returns `0.0` for a non-positive or non-finite
    /// bound.
    pub fn next_below(&mut self, bound: f64) -> f64 {
        if !bound.is_finite() || bound <= 0.0 {
            return 0.0;
        }
        self.next_f64() * bound
    }

    /// Uniform in `[low, high]`. Handles reversed and non-finite bounds
    /// defensively.
    pub fn range(&mut self, low: f64, high: f64) -> f64 {
        if !low.is_finite() || !high.is_finite() {
            return 0.0;
        }
        let (low, high) = if low <= high {
            (low, high)
        } else {
            (high, low)
        };
        low + (high - low) * self.next_f64()
    }

    /// Uniform integer in `[0, upper)`, or `0` when `upper == 0`.
    pub fn index(&mut self, upper: usize) -> usize {
        if upper == 0 {
            return 0;
        }
        (self.next_u64() % upper as u64) as usize
    }

    /// True with the given probability, clamped to `[0, 1]`.
    pub fn chance(&mut self, probability: f64) -> bool {
        if !probability.is_finite() {
            return false;
        }
        self.next_f64() < probability.clamp(0.0, 1.0)
    }

    /// Uniformly distributed point in a dimension-sized box.
    pub fn sample_box(&mut self, lower: &[f64], upper: &[f64], out: &mut [f64]) {
        for (index, slot) in out.iter_mut().enumerate() {
            let low = lower.get(index).copied().unwrap_or(0.0);
            let high = upper.get(index).copied().unwrap_or(0.0);
            *slot = self.range(low, high);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn deterministic_sequence() {
        let mut a = Rng::new(42);
        let mut b = Rng::new(42);
        for _ in 0..100 {
            assert_eq!(a.next_u64(), b.next_u64());
        }
        let mut c = Rng::new(43);
        assert_ne!(Rng::new(42).next_u64(), c.next_u64());
    }

    #[test]
    fn floats_are_in_range() {
        let mut rng = Rng::new(7);
        for _ in 0..10_000 {
            let value = rng.next_f64();
            assert!((0.0..1.0).contains(&value));
            let ranged = rng.range(-2.0, 3.0);
            assert!((-2.0..=3.0).contains(&ranged));
        }
        assert_eq!(rng.range(f64::NAN, 1.0), 0.0);
        assert_eq!(rng.next_below(-1.0), 0.0);
    }

    #[test]
    fn integer_and_probability_helpers() {
        let mut rng = Rng::new(9);
        for _ in 0..1000 {
            assert!(rng.index(5) < 5);
        }
        assert_eq!(rng.index(0), 0);
        assert!(!rng.chance(0.0));
        assert!(rng.chance(1.0));
        assert!(!rng.chance(f64::NAN));
    }

    #[test]
    fn sample_box_fills_output() {
        let mut rng = Rng::new(1);
        let mut out = [0.0; 3];
        rng.sample_box(&[-1.0, 0.0, 2.0], &[1.0, 5.0, 4.0], &mut out);
        assert!((-1.0..=1.0).contains(&out[0]));
        assert!((0.0..=5.0).contains(&out[1]));
        assert!((2.0..=4.0).contains(&out[2]));
    }
}
