//! Read the topics the vehicle model needs from a ROS 2 bag (mcap, one folder of `*.mcap` files).
//!
//! Only the few message types below are decoded, by hand, from their CDR bytes (XCDR1 little endian), so no ROS
//! install is needed. Times are the bag's log times (receive time on the car) in seconds, as in the earlier Python
//! analyses.

use std::fs::File;
use std::path::Path;

/// Little-endian CDR reader; alignment counts from the byte after the 4-byte encapsulation header.
pub struct Cdr<'a> {
    b: &'a [u8],
    p: usize,
}

impl<'a> Cdr<'a> {
    pub fn new(b: &'a [u8]) -> Option<Self> {
        if b.len() < 4 || b[1] != 0x01 {
            return None; // not little-endian CDR
        }
        Some(Self { b: &b[4..], p: 0 })
    }
    pub fn align(&mut self, n: usize) {
        self.p = self.p.div_ceil(n) * n;
    }
    pub fn take(&mut self, n: usize) -> Option<&'a [u8]> {
        self.align(n.min(8));
        let s = self.b.get(self.p..self.p + n)?;
        self.p += n;
        Some(s)
    }
    pub fn u32(&mut self) -> Option<u32> {
        Some(u32::from_le_bytes(self.take(4)?.try_into().ok()?))
    }
    pub fn i32(&mut self) -> Option<i32> {
        Some(i32::from_le_bytes(self.take(4)?.try_into().ok()?))
    }
    pub fn i16(&mut self) -> Option<i16> {
        Some(i16::from_le_bytes(self.take(2)?.try_into().ok()?))
    }
    pub fn f64(&mut self) -> Option<f64> {
        Some(f64::from_le_bytes(self.take(8)?.try_into().ok()?))
    }
    pub fn string(&mut self) -> Option<()> {
        let n = self.u32()? as usize;
        self.b.get(self.p..self.p + n)?;
        self.p += n;
        Some(())
    }
    pub fn str(&mut self) -> Option<String> {
        let n = self.u32()? as usize;
        let b = self.b.get(self.p..self.p + n)?;
        self.p += n;
        Some(String::from_utf8_lossy(b).trim_end_matches('\0').to_string())
    }
    pub fn u8(&mut self) -> Option<u8> {
        Some(self.take(1)?[0])
    }
    pub fn bytes(&mut self) -> Option<&'a [u8]> {
        let n = self.u32()? as usize;
        let b = self.b.get(self.p..self.p + n)?;
        self.p += n;
        Some(b)
    }
    pub fn header(&mut self) -> Option<f64> {
        let sec = self.i32()?;
        let ns = self.u32()?;
        self.string()?;
        Some(f64::from(sec) + f64::from(ns) * 1e-9)
    }
    pub fn f64s(&mut self, n: usize) -> Option<Vec<f64>> {
        (0..n).map(|_| self.f64()).collect()
    }
    /// std_msgs/MultiArrayLayout
    pub fn layout(&mut self) -> Option<()> {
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

pub use crate::Series;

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

/// The `*.mcap` files of a bag folder (or the one file), in name order.
pub fn files(path: &Path) -> Result<Vec<std::path::PathBuf>, String> {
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
    Ok(files)
}

/// Calls `f(topic, log time [s], CDR bytes)` for every message of the given topics, in file order.
pub fn for_each(path: &Path, topics: &[&str], mut f: impl FnMut(&str, f64, &[u8])) -> Result<(), String> {
    for fp in files(path)? {
        let file = File::open(&fp).map_err(|e| format!("{}: {e}", fp.display()))?;
        // SAFETY: read-only map of a bag file nobody writes while we read it.
        let map = unsafe { memmap2::Mmap::map(&file) }.map_err(|e| format!("{}: {e}", fp.display()))?;
        for msg in mcap::MessageStream::new(&map).map_err(|e| format!("{}: {e}", fp.display()))? {
            // a recording cut off (power lost, recorder killed) ends mid-record: keep what was read
            let Ok(msg) = msg else {
                eprintln!("{}: ends early (truncated recording), using the messages before", fp.display());
                break;
            };
            if topics.contains(&msg.channel.topic.as_str()) {
                f(&msg.channel.topic, msg.log_time as f64 * 1e-9, &msg.data);
            }
        }
    }
    Ok(())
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
            let Ok(msg) = msg else {
                eprintln!("{}: ends early (truncated recording), using the messages before", f.display());
                break;
            };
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
