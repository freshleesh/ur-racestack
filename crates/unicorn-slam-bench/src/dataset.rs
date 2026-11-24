//! Dataset container and its binary file format (`.usds`, little endian):
//! `b"USDS0001"`, u32 meta length, meta JSON, then four sections, each a u64 count followed by
//! fixed-size records: scans (f64 time, f32 angle_min, f32 angle_increment, f32 time_increment,
//! u32 n, n × f32 range), IMU (f64 t, f64 gyro_z, f64 ax, f64 ay), odometry (f64 t, f64 x, y,
//! theta, v, w), truth (f64 t, x, y, theta). Readers cap all counts.

use serde::{Deserialize, Serialize};
use std::io::{Read, Write};
use std::path::Path;
use unicorn_slam::range_data::LaserScan;
use unicorn_slam::Pose2;

const MAGIC: &[u8; 8] = b"USDS0001";
const MAX_RECORDS: u64 = 50_000_000;
const MAX_BEAMS: u32 = 100_000;

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct Meta {
    pub name: String,
    /// Dataset generator version (bumped when the generator changes).
    pub version: String,
    pub source: String,
    /// Laser pose in the base frame `[x, y, theta]`.
    pub laser_to_base: [f64; 3],
    pub scan_hz: f64,
    pub range_max: f64,
    /// Map yaml the data were simulated on (sim datasets).
    #[serde(default)]
    pub map_yaml: Option<String>,
    #[serde(default)]
    pub notes: serde_json::Value,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Imu {
    pub time: f64,
    pub gyro_z: f64,
    pub ax: f64,
    pub ay: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Odom {
    pub time: f64,
    pub pose: Pose2,
    pub v: f64,
    pub w: f64,
}

#[derive(Debug, Clone, Default)]
pub struct Dataset {
    pub meta: Meta,
    pub scans: Vec<LaserScan>,
    pub imu: Vec<Imu>,
    pub odom: Vec<Odom>,
    /// Ground-truth base pose (empty if unknown).
    pub truth: Vec<(f64, Pose2)>,
}

fn w64(w: &mut impl Write, v: f64) -> std::io::Result<()> {
    w.write_all(&v.to_le_bytes())
}
fn w32(w: &mut impl Write, v: f32) -> std::io::Result<()> {
    w.write_all(&v.to_le_bytes())
}

struct Rd<R: Read>(R);
impl<R: Read> Rd<R> {
    fn bytes<const N: usize>(&mut self) -> std::io::Result<[u8; N]> {
        let mut b = [0u8; N];
        self.0.read_exact(&mut b)?;
        Ok(b)
    }
    fn f64(&mut self) -> std::io::Result<f64> {
        Ok(f64::from_le_bytes(self.bytes()?))
    }
    fn f32(&mut self) -> std::io::Result<f32> {
        Ok(f32::from_le_bytes(self.bytes()?))
    }
    fn u32(&mut self) -> std::io::Result<u32> {
        Ok(u32::from_le_bytes(self.bytes()?))
    }
    fn count(&mut self) -> std::io::Result<usize> {
        let n = u64::from_le_bytes(self.bytes()?);
        if n > MAX_RECORDS {
            return Err(std::io::Error::other("record count too large"));
        }
        Ok(n as usize)
    }
}

impl Dataset {
    pub fn save(&self, path: &Path) -> std::io::Result<()> {
        if let Some(d) = path.parent() {
            std::fs::create_dir_all(d)?;
        }
        let mut w = std::io::BufWriter::new(std::fs::File::create(path)?);
        w.write_all(MAGIC)?;
        let meta = serde_json::to_vec(&self.meta).map_err(std::io::Error::other)?;
        w.write_all(&(meta.len() as u32).to_le_bytes())?;
        w.write_all(&meta)?;
        w.write_all(&(self.scans.len() as u64).to_le_bytes())?;
        for s in &self.scans {
            w64(&mut w, s.time)?;
            w32(&mut w, s.angle_min)?;
            w32(&mut w, s.angle_increment)?;
            w32(&mut w, s.time_increment)?;
            w.write_all(&(s.ranges.len() as u32).to_le_bytes())?;
            for &r in &s.ranges {
                w32(&mut w, r)?;
            }
        }
        w.write_all(&(self.imu.len() as u64).to_le_bytes())?;
        for i in &self.imu {
            for v in [i.time, i.gyro_z, i.ax, i.ay] {
                w64(&mut w, v)?;
            }
        }
        w.write_all(&(self.odom.len() as u64).to_le_bytes())?;
        for o in &self.odom {
            for v in [o.time, o.pose.x, o.pose.y, o.pose.theta, o.v, o.w] {
                w64(&mut w, v)?;
            }
        }
        w.write_all(&(self.truth.len() as u64).to_le_bytes())?;
        for (t, p) in &self.truth {
            for v in [*t, p.x, p.y, p.theta] {
                w64(&mut w, v)?;
            }
        }
        w.flush()
    }

    pub fn load(path: &Path) -> std::io::Result<Self> {
        let mut r = Rd(std::io::BufReader::new(std::fs::File::open(path)?));
        let magic: [u8; 8] = r.bytes()?;
        if &magic != MAGIC {
            return Err(std::io::Error::other("not a USDS0001 file"));
        }
        let ml = r.u32()? as usize;
        if ml > 1 << 20 {
            return Err(std::io::Error::other("meta too large"));
        }
        let mut mb = vec![0u8; ml];
        r.0.read_exact(&mut mb)?;
        let meta: Meta = serde_json::from_slice(&mb).map_err(std::io::Error::other)?;
        let mut d = Dataset {
            meta,
            ..Default::default()
        };
        for _ in 0..r.count()? {
            let time = r.f64()?;
            let angle_min = r.f32()?;
            let angle_increment = r.f32()?;
            let time_increment = r.f32()?;
            let n = r.u32()?;
            if n > MAX_BEAMS {
                return Err(std::io::Error::other("too many beams"));
            }
            let mut ranges = Vec::with_capacity(n as usize);
            for _ in 0..n {
                ranges.push(r.f32()?);
            }
            d.scans.push(LaserScan {
                time,
                angle_min,
                angle_increment,
                time_increment,
                ranges,
            });
        }
        for _ in 0..r.count()? {
            d.imu.push(Imu {
                time: r.f64()?,
                gyro_z: r.f64()?,
                ax: r.f64()?,
                ay: r.f64()?,
            });
        }
        for _ in 0..r.count()? {
            let time = r.f64()?;
            let pose = Pose2::new(r.f64()?, r.f64()?, r.f64()?);
            d.odom.push(Odom {
                time,
                pose,
                v: r.f64()?,
                w: r.f64()?,
            });
        }
        for _ in 0..r.count()? {
            let t = r.f64()?;
            d.truth.push((t, Pose2::new(r.f64()?, r.f64()?, r.f64()?)));
        }
        Ok(d)
    }

    pub fn laser_to_base(&self) -> Pose2 {
        let l = self.meta.laser_to_base;
        Pose2::new(l[0], l[1], l[2])
    }
}

/// Pose at time `t` from a time-sorted trajectory (linear interpolation; clamped).
pub fn interpolate(traj: &[(f64, Pose2)], t: f64) -> Option<Pose2> {
    if traj.is_empty() || t < traj[0].0 - 1e-9 || t > traj[traj.len() - 1].0 + 1e-9 {
        return None;
    }
    let i = traj.partition_point(|p| p.0 <= t);
    if i == 0 {
        return Some(traj[0].1);
    }
    if i >= traj.len() {
        return Some(traj[traj.len() - 1].1);
    }
    let (a, b) = (traj[i - 1], traj[i]);
    let u = if b.0 > a.0 {
        (t - a.0) / (b.0 - a.0)
    } else {
        0.0
    };
    Some(Pose2::interpolate(&a.1, &b.1, u))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip() {
        let d = Dataset {
            meta: Meta {
                name: "t".into(),
                version: "1".into(),
                ..Default::default()
            },
            scans: vec![LaserScan {
                time: 1.0,
                angle_min: -1.0,
                angle_increment: 0.5,
                time_increment: 0.0,
                ranges: vec![1.0, 2.0, f32::INFINITY],
            }],
            imu: vec![Imu {
                time: 1.0,
                gyro_z: 0.1,
                ax: 0.0,
                ay: 0.0,
            }],
            odom: vec![Odom {
                time: 1.0,
                pose: Pose2::new(1.0, 2.0, 0.3),
                v: 1.0,
                w: 0.0,
            }],
            truth: vec![(1.0, Pose2::new(1.0, 2.0, 3.0))],
        };
        let p = std::env::temp_dir().join(format!("usds_rt_{}.usds", std::process::id()));
        d.save(&p).unwrap();
        let e = Dataset::load(&p).unwrap();
        std::fs::remove_file(&p).ok();
        assert_eq!(e.scans, d.scans);
        assert_eq!(e.imu, d.imu);
        assert_eq!(e.odom, d.odom);
        assert_eq!(e.truth, d.truth);
    }
}
