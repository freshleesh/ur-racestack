//! `particle_filter/utils.py`: coordinate conversions and rate bookkeeping.

/// Map description used by the coordinate helpers (`nav_msgs/MapMetaData`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MapInfo {
    pub resolution: f64,
    pub origin_x: f64,
    pub origin_y: f64,
    pub origin_yaw: f64,
}

/// `Utils.map_to_world`: pixel poses to metres, in place.
pub fn map_to_world(poses: &mut [[f64; 3]], info: &MapInfo) {
    let (s, c) = info.origin_yaw.sin_cos();
    for p in poses {
        let x = p[0];
        let y = p[1];
        p[0] = (c * x - s * y) * info.resolution + info.origin_x;
        p[1] = (s * x + c * y) * info.resolution + info.origin_y;
        p[2] += info.origin_yaw;
    }
}

/// `Utils.world_to_map`: metre poses to pixels, in place.
pub fn world_to_map(poses: &mut [[f64; 3]], info: &MapInfo) {
    let angle = -info.origin_yaw;
    let (s, c) = angle.sin_cos();
    let inv = 1.0 / info.resolution;
    for p in poses {
        let x = (p[0] - info.origin_x) * inv;
        let y = (p[1] - info.origin_y) * inv;
        p[0] = c * x - s * y;
        p[1] = s * x + c * y;
        p[2] += angle;
    }
}

/// `Utils.CircularArray`: keeps the last `size` values.
#[derive(Debug, Clone)]
pub struct CircularArray {
    arr: Vec<f64>,
    ind: usize,
    num_els: usize,
}

impl CircularArray {
    /// `size` must be positive; zero is treated as one so that `append` cannot panic.
    pub fn new(size: usize) -> Self {
        Self {
            arr: vec![0.0; size.max(1)],
            ind: 0,
            num_els: 0,
        }
    }
    pub fn append(&mut self, value: f64) {
        if self.num_els < self.arr.len() {
            self.num_els += 1;
        }
        self.arr[self.ind] = value;
        self.ind = (self.ind + 1) % self.arr.len();
    }
    /// Mean of the stored values; NaN while empty, like `np.mean([])`.
    pub fn mean(&self) -> f64 {
        self.arr[..self.num_els].iter().sum::<f64>() / self.num_els as f64
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn world_map_round_trip() {
        let info = MapInfo {
            resolution: 0.05,
            origin_x: -5.0,
            origin_y: 2.0,
            origin_yaw: 0.3,
        };
        let mut p = [[10.0, 20.0, 0.5]];
        map_to_world(&mut p, &info);
        world_to_map(&mut p, &info);
        // world_to_map scales before rotating and map_to_world rotates before scaling, so
        // this is only an identity because rotation and uniform scale commute.
        assert!((p[0][0] - 10.0).abs() < 1e-9 && (p[0][1] - 20.0).abs() < 1e-9);
        assert!((p[0][2] - 0.5).abs() < 1e-12);
    }

    #[test]
    fn circular_array_keeps_last_values() {
        let mut c = CircularArray::new(2);
        assert!(c.mean().is_nan());
        c.append(1.0);
        c.append(3.0);
        c.append(5.0);
        assert_eq!(c.mean(), 4.0);
    }
}
