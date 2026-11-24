//! Map finalisation helpers (`stack_master/scripts/finish_map.py`).
//!
//! The service chain itself is ROS plumbing and belongs in the node layer. Everything it computes
//! is here: output names, commands to run, and the PGM to PNG conversion.

use flate2::{write::ZlibEncoder, Compression};
use std::io::Write;
use std::path::{Component, Path, PathBuf};

use super::simple_mux::MuxFlavor;
use crate::numpy::py_repr;

#[derive(Debug, thiserror::Error, PartialEq)]
pub enum PgmError {
    #[error("bad PGM header field: {0}")]
    BadHeader(String),
    #[error("16-bit PGM not supported")]
    SixteenBit,
    #[error("truncated PGM pixel data")]
    Truncated,
    #[error("unsupported PGM magic {0}")]
    BadMagic(String),
    #[error("PGM ascii sample {0} does not fit a byte")]
    BadSample(String),
    #[error("deflate failed: {0}")]
    Deflate(String),
}

/// Trajectory to finish: the last reported id, or 0 when there is none (UNICORN). The
/// `creating_autonomous_car` version always finishes trajectory 0.
pub fn trajectory_to_finish(flavor: MuxFlavor, ids: &[i32]) -> i32 {
    match flavor {
        MuxFlavor::Unicorn => ids.last().copied().unwrap_or(0),
        MuxFlavor::CreatingAutonomousCar => 0,
    }
}

/// `save_pbstream`'s naming: `<map>`, then `<map>_v2`, `_v3`, ... UNICORN never overwrites; the
/// `creating_autonomous_car` version always uses `<map>`.
pub fn map_basename(flavor: MuxFlavor, map_name: &str, exists: impl Fn(&str) -> bool) -> String {
    if flavor == MuxFlavor::CreatingAutonomousCar {
        return map_name.to_string();
    }
    let mut basename = map_name.to_string();
    let mut version = 2;
    while exists(&format!("{basename}.pbstream")) {
        basename = format!("{map_name}_v{version}");
        version += 1;
    }
    basename
}

/// The external command rendering the occupancy grid, and its timeout in seconds.
pub fn render_command(
    flavor: MuxFlavor,
    maps_dir: &str,
    basename: &str,
    resolution: f64,
) -> (Vec<String>, u64) {
    let map_path = join(maps_dir, basename);
    let strs = |v: &[&str]| v.iter().map(ToString::to_string).collect::<Vec<_>>();
    match flavor {
        MuxFlavor::Unicorn => {
            let mut c = strs(&[
                "ros2",
                "run",
                "cartographer_ros",
                "cartographer_pbstream_to_ros_map",
                "-pbstream_filename",
            ]);
            c.push(format!("{map_path}.pbstream"));
            c.push("-map_filestem".into());
            c.push(map_path);
            c.push("-resolution".into());
            c.push(py_repr(resolution));
            (c, 60)
        }
        MuxFlavor::CreatingAutonomousCar => {
            let mut c = strs(&["ros2", "run", "nav2_map_server", "map_saver_cli", "-f"]);
            c.push(map_path);
            c.extend(strs(&[
                "--ros-args",
                "-p",
                "save_map_timeout:=10000.0",
                "-r",
                "/map:=/map_carto",
            ]));
            (c, 15)
        }
    }
}

/// The `bash -c` body of `rebuild_workspace`, its working directory, and the 300 s timeout.
pub fn rebuild_command(flavor: MuxFlavor, maps_dir: &str) -> (String, PathBuf, u64) {
    let cmd = match flavor {
        MuxFlavor::Unicorn => {
            "colcon build --symlink-install --packages-select stack_master --cmake-args -DCMAKE_BUILD_TYPE=Release && source install/setup.bash"
        }
        MuxFlavor::CreatingAutonomousCar => "colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release && source install/setup.bash",
    };
    (cmd.to_string(), abspath_up5(maps_dir), 300)
}

fn join(dir: &str, name: &str) -> String {
    Path::new(dir).join(name).to_string_lossy().into_owned()
}

/// `os.path.abspath(os.path.join(maps_dir, '../../../../..'))` for an absolute `maps_dir`.
fn abspath_up5(maps_dir: &str) -> PathBuf {
    let mut out = PathBuf::new();
    for c in Path::new(maps_dir).join("../../../../..").components() {
        match c {
            Component::ParentDir => {
                out.pop();
            }
            Component::CurDir => {}
            other => out.push(other.as_os_str()),
        }
    }
    out
}

/// `_fix_yaml_image_path` on the file's text.
pub fn fix_yaml_image_path(text: &str, image_basename: &str) -> String {
    text.split_inclusive('\n')
        .map(|line| {
            if line.starts_with("image:") {
                format!("image: {image_basename}\n")
            } else {
                line.to_string()
            }
        })
        .collect()
}

struct Tokens<'a> {
    data: &'a [u8],
    idx: usize,
}

impl Tokens<'_> {
    fn next(&mut self) -> &[u8] {
        let d = self.data;
        while self.idx < d.len() {
            let c = d[self.idx];
            if is_py_space(c) {
                self.idx += 1;
            } else if c == b'#' {
                while self.idx < d.len() && d[self.idx] != b'\n' && d[self.idx] != b'\r' {
                    self.idx += 1;
                }
            } else {
                break;
            }
        }
        let start = self.idx;
        while self.idx < d.len() && !is_py_space(d[self.idx]) {
            self.idx += 1;
        }
        &d[start..self.idx]
    }

    fn number(&mut self) -> Result<usize, PgmError> {
        let t = self.next();
        std::str::from_utf8(t)
            .ok()
            .and_then(|s| s.parse().ok())
            .ok_or_else(|| PgmError::BadHeader(String::from_utf8_lossy(t).into_owned()))
    }
}

/// `bytes.isspace`: includes vertical tab and form feed.
fn is_py_space(c: u8) -> bool {
    matches!(c, b' ' | b'\t' | b'\n' | b'\r' | 0x0b | 0x0c)
}

fn crc32(parts: &[&[u8]]) -> u32 {
    let mut crc = !0u32;
    for part in parts {
        for &byte in *part {
            crc ^= u32::from(byte);
            for _ in 0..8 {
                crc = if crc & 1 != 0 {
                    (crc >> 1) ^ 0xEDB8_8320
                } else {
                    crc >> 1
                };
            }
        }
    }
    !crc
}

fn chunk(out: &mut Vec<u8>, tag: &[u8; 4], payload: &[u8]) {
    out.extend_from_slice(&(payload.len() as u32).to_be_bytes());
    out.extend_from_slice(tag);
    out.extend_from_slice(payload);
    out.extend_from_slice(&crc32(&[tag, payload]).to_be_bytes());
}

/// `_pgm_to_png`: an 8-bit P5 or P2 PGM to a grayscale PNG, compressed at level 9. Deflate output
/// is not byte-identical to zlib's; the decoded image is.
pub fn pgm_to_png(data: &[u8]) -> Result<Vec<u8>, PgmError> {
    let mut tok = Tokens { data, idx: 0 };
    let magic = tok.next().to_vec();
    let width = tok.number()?;
    let height = tok.number()?;
    let maxval = tok.number()?;
    let mut idx = tok.idx + 1;
    idx = idx.min(data.len());
    let npix = width
        .checked_mul(height)
        .ok_or_else(|| PgmError::BadHeader("size".into()))?;

    let pixels: Vec<u8> = match magic.as_slice() {
        b"P5" => {
            if maxval > 255 {
                return Err(PgmError::SixteenBit);
            }
            let p = data
                .get(idx..idx.saturating_add(npix))
                .ok_or(PgmError::Truncated)?;
            p.to_vec()
        }
        b"P2" => data[idx..]
            .split(|&c| is_py_space(c))
            .filter(|t| !t.is_empty())
            .take(npix)
            .map(|t| {
                let s = String::from_utf8_lossy(t);
                s.parse::<u8>()
                    .map_err(|_| PgmError::BadSample(s.into_owned()))
            })
            .collect::<Result<_, _>>()?,
        other => {
            return Err(PgmError::BadMagic(
                String::from_utf8_lossy(other).into_owned(),
            ))
        }
    };

    let (w32, h32) = match (u32::try_from(width), u32::try_from(height)) {
        (Ok(w), Ok(h)) => (w, h),
        _ => return Err(PgmError::BadHeader("size".into())),
    };
    let mut raw = Vec::with_capacity(pixels.len());
    for y in 0..height {
        raw.push(0);
        // A short ascii image yields short rows, as Python's slicing does.
        let start = (y * width).min(pixels.len());
        let end = ((y + 1) * width).min(pixels.len());
        raw.extend_from_slice(&pixels[start..end]);
    }

    let mut enc = ZlibEncoder::new(Vec::new(), Compression::new(9));
    enc.write_all(&raw)
        .map_err(|e| PgmError::Deflate(e.to_string()))?;
    let idat = enc.finish().map_err(|e| PgmError::Deflate(e.to_string()))?;

    let mut out = Vec::with_capacity(idat.len() + 64);
    out.extend_from_slice(b"\x89PNG\r\n\x1a\n");
    let mut ihdr = Vec::with_capacity(13);
    ihdr.extend_from_slice(&w32.to_be_bytes());
    ihdr.extend_from_slice(&h32.to_be_bytes());
    ihdr.extend_from_slice(&[8, 0, 0, 0, 0]);
    chunk(&mut out, b"IHDR", &ihdr);
    chunk(&mut out, b"IDAT", &idat);
    chunk(&mut out, b"IEND", b"");
    Ok(out)
}
