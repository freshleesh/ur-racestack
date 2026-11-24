//! `ParticleFiler.precompute_sensor_model`.

/// Sensor model constants, in the original's units (`sigma_hit` is in pixels).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SensorModelParams {
    pub z_short: f64,
    pub z_max: f64,
    pub z_rand: f64,
    pub z_hit: f64,
    pub sigma_hit: f64,
}

/// Returns the `(width, width)` table in row-major order, indexed `[r * width + d]` with `r` the
/// observed and `d` the expected range in pixels. `width = max_range_px + 1`.
pub fn precompute(p: &SensorModelParams, max_range_px: usize) -> Vec<f64> {
    let width = max_range_px + 1;
    let mut table = vec![0.0; width * width];
    let sqrt_two_pi = (2.0 * std::f64::consts::PI).sqrt();
    let max_px = max_range_px as f64;
    for d in 0..width {
        let mut norm = 0.0;
        for r in 0..width {
            let mut prob = 0.0;
            let z = r as f64 - d as f64;
            prob += p.z_hit * (-(z * z) / (2.0 * p.sigma_hit * p.sigma_hit)).exp()
                / (p.sigma_hit * sqrt_two_pi);
            if r < d {
                prob += 2.0 * p.z_short * (d - r) as f64 / d as f64;
            }
            if r == max_range_px {
                prob += p.z_max;
            }
            if r < max_range_px {
                prob += p.z_rand * 1.0 / max_px;
            }
            norm += prob;
            table[r * width + d] = prob;
        }
        for r in 0..width {
            table[r * width + d] /= norm;
        }
    }
    table
}
