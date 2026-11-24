//! ROS 2 bag reader (MCAP storage, the Jazzy default) for `sensor_msgs/LaserScan`,
//! `sensor_msgs/Imu`, `nav_msgs/Odometry` and `tf2_msgs/TFMessage` (`/tf_static`), with our own
//! MCAP record and CDR decoders (no new dependencies). Bags are untrusted input: every length is
//! bounds checked and capped. Compressed chunks are reported, not decoded (convert with
//! `ros2 bag convert` and an uncompressed output, or record with `--storage-preset-profile none`).

use crate::dataset::{Dataset, Imu, Meta, Odom};
use unicorn_slam::range_data::LaserScan;
use unicorn_slam::Pose2;

const MAGIC: &[u8; 8] = b"\x89MCAP0\r\n";
const MAX_RECORD: u64 = 1 << 30;

#[derive(Debug)]
pub struct BagError(pub String);
impl std::fmt::Display for BagError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "rosbag: {}", self.0)
    }
}
impl std::error::Error for BagError {}
fn err<T>(m: impl Into<String>) -> Result<T, BagError> {
    Err(BagError(m.into()))
}

struct Rd<'a> {
    b: &'a [u8],
    p: usize,
}
impl<'a> Rd<'a> {
    fn take(&mut self, n: usize) -> Result<&'a [u8], BagError> {
        let e = self
            .p
            .checked_add(n)
            .filter(|&e| e <= self.b.len())
            .ok_or(BagError("truncated".into()))?;
        let s = &self.b[self.p..e];
        self.p = e;
        Ok(s)
    }
    fn u8(&mut self) -> Result<u8, BagError> {
        Ok(self.take(1)?[0])
    }
    fn u16(&mut self) -> Result<u16, BagError> {
        Ok(u16::from_le_bytes(self.take(2)?.try_into().unwrap()))
    }
    fn u32(&mut self) -> Result<u32, BagError> {
        Ok(u32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }
    fn u64(&mut self) -> Result<u64, BagError> {
        Ok(u64::from_le_bytes(self.take(8)?.try_into().unwrap()))
    }
    fn string(&mut self) -> Result<String, BagError> {
        let n = self.u32()? as usize;
        Ok(String::from_utf8_lossy(self.take(n)?).into_owned())
    }
}

/// CDR (little-endian, XCDR1) reader; alignment is relative to the payload after the 4-byte
/// encapsulation header.
struct Cdr<'a> {
    b: &'a [u8],
    p: usize,
}
impl<'a> Cdr<'a> {
    fn new(b: &'a [u8]) -> Result<Self, BagError> {
        if b.len() < 4 {
            return err("short CDR");
        }
        if b[1] != 1 {
            return err("only little-endian CDR is supported");
        }
        Ok(Self { b: &b[4..], p: 0 })
    }
    fn align(&mut self, n: usize) {
        self.p = self.p.div_ceil(n) * n;
    }
    fn take(&mut self, n: usize) -> Result<&'a [u8], BagError> {
        let e = self
            .p
            .checked_add(n)
            .filter(|&e| e <= self.b.len())
            .ok_or(BagError("truncated CDR".into()))?;
        let s = &self.b[self.p..e];
        self.p = e;
        Ok(s)
    }
    fn u32(&mut self) -> Result<u32, BagError> {
        self.align(4);
        Ok(u32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }
    fn i32(&mut self) -> Result<i32, BagError> {
        Ok(self.u32()? as i32)
    }
    fn f32(&mut self) -> Result<f32, BagError> {
        Ok(f32::from_bits(self.u32()?))
    }
    fn f64(&mut self) -> Result<f64, BagError> {
        self.align(8);
        Ok(f64::from_le_bytes(self.take(8)?.try_into().unwrap()))
    }
    fn string(&mut self) -> Result<String, BagError> {
        let n = self.u32()? as usize;
        if n > 4096 {
            return err("string too long");
        }
        let s = self.take(n)?;
        Ok(String::from_utf8_lossy(s.strip_suffix(&[0]).unwrap_or(s)).into_owned())
    }
    fn header(&mut self) -> Result<(f64, String), BagError> {
        let sec = self.i32()?;
        let ns = self.u32()?;
        Ok((sec as f64 + ns as f64 * 1e-9, self.string()?))
    }
    fn f64s(&mut self, n: usize) -> Result<Vec<f64>, BagError> {
        (0..n).map(|_| self.f64()).collect()
    }
}

fn yaw(q: &[f64]) -> f64 {
    let (x, y, z, w) = (q[0], q[1], q[2], q[3]);
    (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z))
}

fn laser_scan(b: &[u8]) -> Result<LaserScan, BagError> {
    let mut c = Cdr::new(b)?;
    let (t, _) = c.header()?;
    let angle_min = c.f32()?;
    let _angle_max = c.f32()?;
    let angle_increment = c.f32()?;
    let time_increment = c.f32()?;
    let _scan_time = c.f32()?;
    let range_min = c.f32()?;
    let range_max = c.f32()?;
    let n = c.u32()? as usize;
    if n > 100_000 {
        return err("too many beams");
    }
    let mut ranges = Vec::with_capacity(n);
    for _ in 0..n {
        let r = c.f32()?;
        ranges.push(if r.is_finite() && r >= range_min && r <= range_max {
            r
        } else {
            f32::INFINITY
        });
    }
    // ROS stamps the first beam; datasets stamp the last one.
    let ti = time_increment.max(0.0);
    Ok(LaserScan {
        time: t + ti as f64 * n.saturating_sub(1) as f64,
        angle_min,
        angle_increment,
        time_increment: ti,
        ranges,
    })
}

fn imu(b: &[u8]) -> Result<Imu, BagError> {
    let mut c = Cdr::new(b)?;
    let (t, _) = c.header()?;
    c.f64s(4 + 9)?;
    let w = c.f64s(3)?;
    c.f64s(9)?;
    let a = c.f64s(3)?;
    Ok(Imu {
        time: t,
        gyro_z: w[2],
        ax: a[0],
        ay: a[1],
    })
}

fn odometry(b: &[u8]) -> Result<Odom, BagError> {
    let mut c = Cdr::new(b)?;
    let (t, _) = c.header()?;
    let _child = c.string()?;
    let p = c.f64s(3)?;
    let q = c.f64s(4)?;
    c.f64s(36)?;
    let lin = c.f64s(3)?;
    let ang = c.f64s(3)?;
    Ok(Odom {
        time: t,
        pose: Pose2::new(p[0], p[1], yaw(&q)),
        v: lin[0],
        w: ang[2],
    })
}

/// (parent, child, x, y, yaw) of every transform in a TFMessage.
fn tf_message(b: &[u8]) -> Result<Vec<(String, String, Pose2)>, BagError> {
    let mut c = Cdr::new(b)?;
    let n = c.u32()? as usize;
    if n > 10_000 {
        return err("too many transforms");
    }
    let mut v = Vec::with_capacity(n);
    for _ in 0..n {
        let (_, parent) = c.header()?;
        let child = c.string()?;
        let t = c.f64s(3)?;
        let q = c.f64s(4)?;
        v.push((parent, child, Pose2::new(t[0], t[1], yaw(&q))));
    }
    Ok(v)
}

#[derive(Debug, Clone)]
pub struct Topics {
    pub scan: String,
    pub imu: String,
    pub odom: String,
    pub base_frame: String,
    /// Optional ground-truth Odometry topic (e.g. the simulator's /car_state/odom); "" = none.
    pub truth: String,
}

impl Default for Topics {
    fn default() -> Self {
        Self {
            scan: "/scan".into(),
            imu: "/imu".into(),
            odom: "/vesc/odom".into(),
            base_frame: "base_link".into(),
            truth: String::new(),
        }
    }
}

#[derive(Debug, Default, serde::Serialize)]
pub struct BagStats {
    pub messages: usize,
    pub scans: usize,
    pub imu: usize,
    pub odom: usize,
    pub compressed_chunks: usize,
    pub decode_errors: usize,
    /// The file ends inside a record (recorder killed before writing the footer): everything
    /// before it is read.
    pub truncated: bool,
    pub channels: Vec<String>,
}

/// Reads an MCAP bag (the `.mcap` file of a rosbag2 directory).
pub fn read_mcap(bytes: &[u8], topics: &Topics) -> Result<(Dataset, BagStats), BagError> {
    if bytes.len() < 16 || &bytes[..8] != MAGIC {
        return err("not an MCAP file (sqlite3 bags: convert with `ros2 bag convert` to mcap)");
    }
    let mut chans: std::collections::HashMap<u16, String> = Default::default();
    let mut d = Dataset {
        meta: Meta {
            name: "rosbag".into(),
            version: "rosbag-mcap-1".into(),
            source: "rosbag2-mcap".into(),
            scan_hz: 0.0,
            range_max: 0.0,
            ..Default::default()
        },
        ..Default::default()
    };
    let mut st = BagStats::default();
    let mut laser_frame: Option<String> = None;
    let mut statics: Vec<(String, String, Pose2)> = Vec::new();
    // Records are read in file order: a chunk is read in full where it appears (its channel
    // records must be known before the messages of later chunks).
    let mut stack: Vec<Rd> = vec![Rd {
        b: &bytes[8..],
        p: 0,
    }];
    while let Some(r) = stack.last_mut() {
        if r.p + 9 > r.b.len() {
            stack.pop();
            continue;
        }
        {
            let op = r.u8()?;
            let len = r.u64()?;
            if len > MAX_RECORD {
                return err("record too large");
            }
            let Ok(body) = r.take(len as usize) else {
                st.truncated = true;
                stack.pop();
                continue;
            };
            let mut b = Rd { b: body, p: 0 };
            match op {
                0x04 => {
                    let id = b.u16()?;
                    let _schema = b.u16()?;
                    let topic = b.string()?;
                    st.channels.push(topic.clone());
                    chans.insert(id, topic);
                }
                0x05 => {
                    st.messages += 1;
                    let id = b.u16()?;
                    let _seq = b.u32()?;
                    let _log = b.u64()?;
                    let _publ = b.u64()?;
                    let data = &body[b.p..];
                    let Some(topic) = chans.get(&id) else {
                        continue;
                    };
                    let res: Result<(), BagError> = (|| {
                        if *topic == topics.scan {
                            if laser_frame.is_none() {
                                let mut c = Cdr::new(data)?;
                                laser_frame = Some(c.header()?.1);
                            }
                            d.scans.push(laser_scan(data)?);
                            st.scans += 1;
                        } else if *topic == topics.imu {
                            d.imu.push(imu(data)?);
                            st.imu += 1;
                        } else if *topic == topics.odom {
                            d.odom.push(odometry(data)?);
                            st.odom += 1;
                        } else if !topics.truth.is_empty() && *topic == topics.truth {
                            let o = odometry(data)?;
                            d.truth.push((o.time, o.pose));
                        } else if topic == "/tf_static" {
                            statics.extend(tf_message(data)?);
                        }
                        Ok(())
                    })();
                    if res.is_err() {
                        st.decode_errors += 1;
                    }
                }
                0x06 => {
                    // Chunk: start, end, uncompressed size, crc, compression, records.
                    let _s = b.u64()?;
                    let _e = b.u64()?;
                    let _usize = b.u64()?;
                    let _crc = b.u32()?;
                    let comp = b.string()?;
                    let n = b.u64()? as usize;
                    let recs = b.take(n)?;
                    if comp.is_empty() {
                        if stack.len() > 4 {
                            return err("chunks nested too deep");
                        }
                        stack.push(Rd { b: recs, p: 0 });
                    } else {
                        st.compressed_chunks += 1;
                    }
                }
                _ => {}
            }
        }
    }
    if st.compressed_chunks > 0 && st.messages == 0 {
        return err(format!(
            "{} compressed chunks: convert the bag to uncompressed MCAP first",
            st.compressed_chunks
        ));
    }
    // Static base -> laser.
    if let Some(lf) = &laser_frame {
        if let Some((_, _, p)) = statics.iter().find(|(pa, ch, _)| {
            pa.trim_start_matches('/') == topics.base_frame
                && ch.trim_start_matches('/') == lf.trim_start_matches('/')
        }) {
            d.meta.laser_to_base = [p.x, p.y, p.theta];
        }
    }
    d.scans.sort_by(|a, b| a.time.partial_cmp(&b.time).unwrap());
    d.imu.sort_by(|a, b| a.time.partial_cmp(&b.time).unwrap());
    d.odom.sort_by(|a, b| a.time.partial_cmp(&b.time).unwrap());
    d.truth.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
    if d.scans.len() > 1 {
        let span = d.scans.last().unwrap().time - d.scans[0].time;
        d.meta.scan_hz = (d.scans.len() - 1) as f64 / span.max(1e-9);
    }
    d.meta.notes =
        serde_json::json!({ "laser_frame": laser_frame, "static_transforms": statics.len() });
    Ok((d, st))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rec(op: u8, body: &[u8]) -> Vec<u8> {
        let mut v = vec![op];
        v.extend((body.len() as u64).to_le_bytes());
        v.extend(body);
        v
    }
    fn s(x: &str) -> Vec<u8> {
        let mut v = (x.len() as u32).to_le_bytes().to_vec();
        v.extend(x.as_bytes());
        v
    }

    #[test]
    fn reads_a_laser_scan() {
        // CDR LaserScan: stamp 10 s + 0.5 s, frame "laser", 3 beams, 1 ms per beam.
        let mut c = vec![0u8, 1, 0, 0];
        let mut p: Vec<u8> = Vec::new();
        p.extend(10i32.to_le_bytes());
        p.extend(500_000_000u32.to_le_bytes());
        p.extend(6u32.to_le_bytes());
        p.extend(b"laser\0");
        while !p.len().is_multiple_of(4) {
            p.push(0);
        }
        for f in [-1.0f32, 1.0, 1.0, 0.001, 0.025, 0.1, 30.0] {
            p.extend(f.to_le_bytes());
        }
        p.extend(3u32.to_le_bytes());
        for r in [1.0f32, f32::NAN, 2.0] {
            p.extend(r.to_le_bytes());
        }
        p.extend(0u32.to_le_bytes());
        c.extend(p);
        let mut ch = 1u16.to_le_bytes().to_vec();
        ch.extend(0u16.to_le_bytes());
        ch.extend(s("/scan"));
        ch.extend(s("cdr"));
        ch.extend(0u32.to_le_bytes());
        let mut msg = 1u16.to_le_bytes().to_vec();
        msg.extend(0u32.to_le_bytes());
        msg.extend(0u64.to_le_bytes());
        msg.extend(0u64.to_le_bytes());
        msg.extend(&c);
        let mut bag = MAGIC.to_vec();
        bag.extend(rec(0x04, &ch));
        bag.extend(rec(0x05, &msg));
        bag.extend(MAGIC);
        let (d, st) = read_mcap(&bag, &Topics::default()).unwrap();
        assert_eq!(st.scans, 1);
        assert_eq!(st.decode_errors, 0);
        let sc = &d.scans[0];
        assert!((sc.time - 10.502).abs() < 1e-9, "{}", sc.time);
        assert_eq!(sc.ranges[0], 1.0);
        assert!(sc.ranges[1].is_infinite());
        assert!(read_mcap(b"not a bag at all", &Topics::default()).is_err());
        assert!(!st.truncated);
        // Recorder killed mid-write: the scan before the cut is still read.
        let mut cut = MAGIC.to_vec();
        cut.extend(rec(0x04, &ch));
        cut.extend(rec(0x05, &msg));
        let last = rec(0x05, &msg);
        cut.extend(&last[..last.len() / 2]);
        let (d, st) = read_mcap(&cut, &Topics::default()).unwrap();
        assert!(st.truncated);
        assert_eq!(d.scans.len(), 1);
        // Channel in the first chunk, its message in the second: read in file order.
        let chunk = |recs: Vec<u8>| {
            let mut b = Vec::new();
            b.extend(0u64.to_le_bytes());
            b.extend(0u64.to_le_bytes());
            b.extend((recs.len() as u64).to_le_bytes());
            b.extend(0u32.to_le_bytes());
            b.extend(s(""));
            b.extend((recs.len() as u64).to_le_bytes());
            b.extend(recs);
            rec(0x06, &b)
        };
        let mut chunked = MAGIC.to_vec();
        chunked.extend(chunk(rec(0x04, &ch)));
        chunked.extend(chunk(rec(0x05, &msg)));
        chunked.extend(chunk(rec(0x05, &msg)));
        chunked.extend(MAGIC);
        let (d, _) = read_mcap(&chunked, &Topics::default()).unwrap();
        assert_eq!(d.scans.len(), 2);
    }
}
