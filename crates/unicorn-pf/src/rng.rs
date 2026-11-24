//! Random sources. The filter draws from a single stream on the calling thread in the same order
//! as the original, so a seed fixes the result whatever the thread count.

use rand::{Rng, SeedableRng};
use rand_chacha::ChaCha8Rng;
use rand_distr::StandardNormal;

pub trait PfRng {
    /// Standard normal sample.
    fn normal(&mut self) -> f64;
    /// Uniform sample in `[0, 1)`.
    fn uniform(&mut self) -> f64;
    /// Uniform integer in `0..n` (`np.random.randint(0, n)`). `n` must be positive.
    fn below(&mut self, n: usize) -> usize;
}

/// Production generator.
#[derive(Debug, Clone)]
pub struct ChaChaPfRng(ChaCha8Rng);

impl ChaChaPfRng {
    pub fn seed(seed: u64) -> Self {
        Self(ChaCha8Rng::seed_from_u64(seed))
    }
}

impl PfRng for ChaChaPfRng {
    #[inline]
    fn normal(&mut self) -> f64 {
        self.0.sample(StandardNormal)
    }
    #[inline]
    fn uniform(&mut self) -> f64 {
        self.0.gen::<f64>()
    }
    #[inline]
    fn below(&mut self, n: usize) -> usize {
        self.0.gen_range(0..n)
    }
}

/// Simple generator implemented identically in `baseline/ros_stubs.py`, used to replay the same
/// random stream through the original Python filter and this port in the parity tests.
#[derive(Debug, Clone)]
pub struct ReplayRng {
    state: u64,
}

impl ReplayRng {
    pub fn new(seed: u64) -> Self {
        Self { state: seed }
    }
}

impl PfRng for ReplayRng {
    fn uniform(&mut self) -> f64 {
        self.state = self
            .state
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (self.state >> 11) as f64 * (1.0 / (1u64 << 53) as f64)
    }
    fn normal(&mut self) -> f64 {
        // Box-Muller; 1 - u keeps the logarithm finite.
        let u1 = 1.0 - self.uniform();
        let u2 = self.uniform();
        (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos()
    }
    fn below(&mut self, n: usize) -> usize {
        (self.uniform() * n as f64) as usize
    }
}
