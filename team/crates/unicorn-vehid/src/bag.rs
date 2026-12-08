//! Read the topics the vehicle model needs from a ROS 2 bag (mcap, one folder of `*.mcap` files).
//!
//! Only the few message types below are decoded, by hand, from their CDR bytes (XCDR1 little endian), so no ROS
//! install is needed. Times are the bag's log times (receive time on the car) in seconds, as in the earlier Python
//! analyses.

use std::fs::File;
use std::path::Path;

/// Little-endian CDR reader; alignment counts from the byte after the 4-byte encapsulation header.
struct Cdr<'a> {
    b: &'a [u8],
    p: usize,
}

impl<'a> Cdr<'a> {
    fn new(b: &'a [u8]) -> Option<Self> {
        if b.len() < 4 || b[1] != 0x01 {
            return None; // not little-endian CDR
        }
        Some(Self { b: &b[4..], p: 0 })
    }
    fn align(&mut self, n: usize) {
        self.p = self.p.div_ceil(n) * n;
    }
    fn take(&mut self, n: usize) -> Option<&'a [u8]> {
        self.align(n.min(8));
        let s = self.b.get(self.p..self.p + n)?;
        self.p += n;
        Some(s)
    }
    fn u32(&mut self) -> Option<u32> {
        Some(u32::from_le_bytes(self.take(4)?.try_into().ok()?))
    }
    fn i32(&mut self) -> Option<i32> {
        Some(i32::from_le_bytes(self.take(4)?.try_into().ok()?))
    }
    fn i16(&mut self) -> Option<i16> {
        Some(i16::from_le_bytes(self.take(2)?.try_into().ok()?))
    }
    fn f64(&mut self) -> Option<f64> {
        Some(f64::from_le_bytes(self.take(8)?.try_into().ok()?))
    }
    fn string(&mut self) -> Option<()> {
        let n = self.u32()? as usize;
        self.b.get(self.p..self.p + n)?;
        self.p += n;
        Some(())
    }
    fn header(&mut self) -> Option<f64> {
        let sec = self.i32()?;
        let ns = self.u32()?;
        self.string()?;
        Some(f64::from(sec) + f64::from(ns) * 1e-9)
    }
    fn f64s(&mut self, n: usize) -> Option<Vec<f64>> {
        (0..n).map(|_| self.f64()).collect()
    }
    /// std_msgs/MultiArrayLayout
    fn layout(&mut self) -> Option<()> {
        let n = self.u32()?;
        for _ in 0..n {
            self.string()?;
            self.u32()?;
            self.u32()?;
        }
        self.u32()?; // data_offset
        Some(())
    }
}

#[derive(Default, Debug, Clone)]
pub struct Series {
    /// /car_state/odom: t, x, y, yaw, twist vx
    pub odom: Vec<[f64; 5]>,
    /// /imu/data: t, yaw rate about base z [rad/s]
    pub imu: Vec<[f64; 2]>,
    /// /vesc/odom: t, wheel speed [m/s]
    pub wheel: Vec<[f64; 2]>,
    /// /ff/debug: t, e, e_psi, kappa_ff, kappa_cmd, delta, v_cmd, g, s, v, yaw_rate
    pub ff: Vec<[f64; 11]>,
}

fn odom(m: &[u8]) -> Option<[f64; 5]> {
    let mut c = Cdr::new(m)?;
    c.header()?;
    c.string()?; // child_frame_id
    let p = c.f64s(7)?; // position xyz, orientation xyzw
    c.f64s(36)?;
    let tw = c.f64s(6)?;
    let (qx, qy, qz, qw) = (p[3], p[4], p[5], p[6]);
    let yaw = (2.0 * (qw * qz + qx * qy)).atan2(1.0 - 2.0 * (qy * qy + qz * qz));
    Some([0.0, p[0], p[1], yaw, tw[0]])
}

fn imu_wz(m: &[u8]) -> Option<f64> {
    let mut c = Cdr::new(m)?;
    c.header()?;
    c.f64s(4 + 9)?; // orientation + covariance
    let w = c.f64s(3)?;
    Some(w[2])
}

fn f64_array(m: &[u8]) -> Option<Vec<f64>> {
    let mut c = Cdr::new(m)?;
    c.layout()?;
    let n = c.u32()? as usize;
    c.f64s(n)
}

#[allow(dead_code)]
fn i16_array(m: &[u8]) -> Option<Vec<i16>> {
    let mut c = Cdr::new(m)?;
    c.layout()?;
    let n = c.u32()? as usize;
    (0..n).map(|_| c.i16()).collect()
}

/// All `*.mcap` files of a bag folder (or one file), in name order.
pub fn read(path: &Path) -> Result<Series, String> {
    let files: Vec<std::path::PathBuf> = if path.is_dir() {
        let mut v: Vec<_> = std::fs::read_dir(path)
            .map_err(|e| format!("{}: {e}", path.display()))?
            .flatten()
            .map(|e| e.path())
            .filter(|p| p.extension().is_some_and(|x| x == "mcap"))
            .collect();
        v.sort();
        v
    } else {
        vec![path.to_path_buf()]
    };
    if files.is_empty() {
        return Err(format!("{}: no .mcap file", path.display()));
    }
    let mut s = Series::default();
    for f in files {
        let file = File::open(&f).map_err(|e| format!("{}: {e}", f.display()))?;
        // SAFETY: read-only map of a bag file nobody writes while we read it.
        let map = unsafe { memmap2::Mmap::map(&file) }.map_err(|e| format!("{}: {e}", f.display()))?;
        for msg in mcap::MessageStream::new(&map).map_err(|e| format!("{}: {e}", f.display()))? {
            let msg = msg.map_err(|e| format!("{}: {e}", f.display()))?;
            let t = msg.log_time as f64 * 1e-9;
            let d: &[u8] = &msg.data;
            match msg.channel.topic.as_str() {
                "/car_state/odom" => {
                    if let Some(mut o) = odom(d) {
                        o[0] = t;
                        s.odom.push(o);
                    }
                }
                "/imu/data" => {
                    if let Some(w) = imu_wz(d) {
                        s.imu.push([t, w]);
                    }
                }
                "/vesc/odom" => {
                    if let Some(o) = odom(d) {
                        s.wheel.push([t, o[4]]);
                    }
                }
                "/ff/debug" => {
                    if let Some(v) = f64_array(d) {
                        if v.len() >= 10 {
                            let mut r = [0.0; 11];
                            r[0] = t;
                            r[1..].copy_from_slice(&v[..10]);
                            s.ff.push(r);
                        }
                    }
                }
                _ => {}
            }
        }
    }
    for v in [&mut s.imu, &mut s.wheel] {
        v.sort_by(|a, b| a[0].total_cmp(&b[0]));
    }
    s.odom.sort_by(|a, b| a[0].total_cmp(&b[0]));
    s.ff.sort_by(|a, b| a[0].total_cmp(&b[0]));
    Ok(s)
}
