//! UR Pitwall telemetry, shared by the car-side bridge (`ros/src/bin/pitwall_bridge.rs`),
//! the viewer (`crates/ur-pitwall`), the bench replay writer and the recorder, so live
//! streams, on-car recordings and zoo replays are one format.
//!
//! * Encoding: [postcard](https://docs.rs/postcard) (compact binary serde), every frame
//!   prefixed by its length as `u32` little-endian ([`write_frame`], [`read_frame`]).
//! * Live: TCP. The viewer connects to the car ([`server`], default port [`DEFAULT_PORT`]),
//!   sends [`ClientMsg::Hello`] with [`PROTOCOL_VERSION`] and an optional token, and gets
//!   [`Msg::Hello`] followed by the static data and the rate-limited stream ([`client`]).
//! * Files: [`FILE_MAGIC`], the version, then the same frames ([`file`]). Old JSON-lines
//!   files of the first Pitwall version are read by [`legacy`].
//!
//! See `docs/PITWALL.md`.

pub mod client;
pub mod file;
pub mod legacy;
mod msg;
pub mod server;

pub use msg::*;

use std::io::{self, Read, Write};

/// Bumped on any incompatible change of the message types.
pub const PROTOCOL_VERSION: u16 = 1;
/// Default TCP port of the car-side bridge.
pub const DEFAULT_PORT: u16 = 7400;
/// First bytes of a recording file, followed by the protocol version (`u16` LE).
pub const FILE_MAGIC: &[u8; 6] = b"URTEL\0";
/// Frames larger than this are rejected as corrupt.
pub const MAX_FRAME: usize = 16 << 20;

/// Serialises `m` into a length-prefixed frame.
pub fn encode<T: serde::Serialize>(m: &T) -> Vec<u8> {
    let body = postcard::to_stdvec(m).expect("telemetry types always serialise");
    let mut out = Vec::with_capacity(body.len() + 4);
    out.extend_from_slice(&(body.len() as u32).to_le_bytes());
    out.extend_from_slice(&body);
    out
}

pub fn write_frame<W: Write, T: serde::Serialize>(w: &mut W, m: &T) -> io::Result<()> {
    w.write_all(&encode(m))
}

/// Reads one frame; `Ok(None)` at a clean end of stream.
pub fn read_frame<R: Read, T: serde::de::DeserializeOwned>(r: &mut R) -> io::Result<Option<T>> {
    Ok(read_frame_n(r)?.map(|(m, _)| m))
}

/// Like [`read_frame`], also returning the frame's size on the wire.
pub fn read_frame_n<R: Read, T: serde::de::DeserializeOwned>(
    r: &mut R,
) -> io::Result<Option<(T, usize)>> {
    let mut len = [0u8; 4];
    match r.read_exact(&mut len) {
        Ok(()) => {}
        Err(e) if e.kind() == io::ErrorKind::UnexpectedEof => return Ok(None),
        Err(e) => return Err(e),
    }
    let n = u32::from_le_bytes(len) as usize;
    if n > MAX_FRAME {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!("frame of {n} bytes"),
        ));
    }
    let mut buf = vec![0u8; n];
    r.read_exact(&mut buf)?;
    postcard::from_bytes(&buf)
        .map(|m| Some((m, n + 4)))
        .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))
}

/// Wall clock in seconds since the Unix epoch.
pub fn wall_time() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0.0, |d| d.as_secs_f64())
}

/// Decimates a polyline to at most `n` points (keeps the ends).
pub fn decimate<T: Copy>(pts: &[T], n: usize) -> Vec<T> {
    if pts.len() <= n || n < 2 {
        return pts.to_vec();
    }
    let step = (pts.len() - 1) as f64 / (n - 1) as f64;
    (0..n)
        .map(|i| pts[((i as f64 * step).round() as usize).min(pts.len() - 1)])
        .collect()
}

/// Low-pass filtered body-frame acceleration from successive velocity samples:
/// `ax = dvx/dt − vy·r`, `ay = dvy/dt + vx·r`, then an EMA with time constant `tau`.
#[derive(Debug, Clone, Default)]
pub struct AccelEstimator {
    last: Option<(f64, f64, f64)>,
    ax: f64,
    ay: f64,
    pub tau: f64,
}

impl AccelEstimator {
    pub fn new(tau: f64) -> Self {
        Self {
            tau,
            ..Default::default()
        }
    }

    /// Returns the filtered `(ax, ay)`.
    pub fn update(&mut self, t: f64, vx: f64, vy: f64, r: f64) -> (f64, f64) {
        if let Some((t0, vx0, vy0)) = self.last {
            let dt = t - t0;
            if dt > 1e-4 && dt < 0.5 {
                let ax = (vx - vx0) / dt - vy * r;
                let ay = (vy - vy0) / dt + vx * r;
                let a = (dt / (self.tau + dt)).clamp(0.0, 1.0);
                self.ax += a * (ax - self.ax);
                self.ay += a * (ay - self.ay);
            }
        }
        self.last = Some((t, vx, vy));
        (self.ax, self.ay)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frames_round_trip_including_nan() {
        let msgs = vec![
            Msg::Car(CarState {
                t: 1.5,
                car: "ego".into(),
                vx: 3.0,
                target_speed: f32::NAN,
                ..Default::default()
            }),
            Msg::Stack(StackState {
                t: 2.0,
                car: "ego".into(),
                state: "OVERTAKE".into(),
                avoid: vec![[1.0, 2.0]],
                ..Default::default()
            }),
            Msg::Ack(CommandAck {
                t: 3.0,
                id: 7,
                ok: false,
                message: "moving".into(),
            }),
        ];
        let mut buf = Vec::new();
        for m in &msgs {
            write_frame(&mut buf, m).unwrap();
        }
        let mut r = &buf[..];
        let mut back = Vec::new();
        while let Some(m) = read_frame::<_, Msg>(&mut r).unwrap() {
            back.push(m);
        }
        assert_eq!(back.len(), 3);
        assert!(matches!(&back[0], Msg::Car(c) if c.target_speed.is_nan() && c.vx == 3.0));
        assert_eq!(back[1], msgs[1]);
        assert_eq!(back[2], msgs[2]);
        // A car frame is small: the 50 Hz channel costs a few kB/s.
        assert!(encode(&msgs[0]).len() < 80, "{}", encode(&msgs[0]).len());
    }

    #[test]
    fn map_rle_round_trip() {
        let cells: Vec<u8> = (0..1000)
            .map(|i| if i % 97 < 40 { 0 } else { 100 })
            .collect();
        let m = MapImage::encode(0.05, [0.0, 0.0, 0.0], 50, 20, &cells);
        assert!(m.rle.len() < 30);
        assert_eq!(m.cells(), cells);
    }

    #[test]
    fn accel_on_a_circle_is_centripetal() {
        let mut a = AccelEstimator::new(0.0);
        let (v, r) = (4.0, 0.5);
        let mut out = (0.0, 0.0);
        for k in 0..10 {
            out = a.update(k as f64 * 0.01, v, 0.0, r);
        }
        assert!(out.0.abs() < 1e-9 && (out.1 - v * r).abs() < 1e-9);
    }

    #[test]
    fn decimate_keeps_ends() {
        let v: Vec<i32> = (0..100).collect();
        let d = decimate(&v, 5);
        assert_eq!(d.len(), 5);
        assert_eq!((d[0], d[4]), (0, 99));
    }
}
