//! Lap split of the estimated path (locest_ros/laps.py): a lap starts where the car first drives; it ends when the
//! car crosses that start line forwards again (within ±half_width, heading within max_dyaw) after min_len metres.

pub struct Laps {
    pub half_width: f64,
    pub max_dyaw: f64,
    pub min_len: f64,
    pub step: f64,
    pub move_v: f64,
    start: Option<(f64, f64, f64)>,
    pub cur: Vec<(f64, f64, f64)>,
    pub prev: Vec<(f64, f64, f64)>,
    length: f64,
    pub n: u32,
    pub lap_time: f64,
    t0: f64,
}

impl Default for Laps {
    fn default() -> Self {
        Self { half_width: 1.5, max_dyaw: 45f64.to_radians(), min_len: 8.0, step: 0.05, move_v: 0.3, start: None, cur: vec![], prev: vec![], length: 0.0, n: 0, lap_time: f64::NAN, t0: 0.0 }
    }
}

impl Laps {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// True when a lap was completed at this pose.
    pub fn update(&mut self, t: f64, x: f64, y: f64, yaw: f64, v: f64) -> bool {
        let Some((sx, sy, syaw)) = self.start else {
            if v.abs() < self.move_v {
                return false;
            }
            self.start = Some((x, y, yaw));
            self.cur = vec![(x, y, yaw)];
            self.length = 0.0;
            self.t0 = t;
            return false;
        };
        let (lx, ly, _) = *self.cur.last().unwrap();
        let d = (x - lx).hypot(y - ly);
        if d < self.step {
            return false;
        }
        self.cur.push((x, y, yaw));
        self.length += d;
        let (s, c) = syaw.sin_cos();
        let a0 = c * (lx - sx) + s * (ly - sy);
        let a1 = c * (x - sx) + s * (y - sy);
        let lat = -s * (x - sx) + c * (y - sy);
        let dyaw = crate::wrap(yaw - syaw).abs();
        if self.length > self.min_len && a0 < 0.0 && 0.0 <= a1 && lat.abs() < self.half_width && dyaw < self.max_dyaw {
            self.prev = std::mem::take(&mut self.cur);
            self.cur = vec![(x, y, yaw)];
            self.length = 0.0;
            self.n += 1;
            self.lap_time = t - self.t0;
            self.t0 = t;
            return true;
        }
        false
    }
}
