//! Recording files (`.urtel`): [`FILE_MAGIC`], the protocol version as `u16` LE, then
//! length-prefixed postcard frames of [`Msg`]. Written by the bench, the car-side bridge
//! (`record` parameter) and `ur-pitwall record`; read by the viewer.

use crate::{read_frame, write_frame, Msg, FILE_MAGIC, PROTOCOL_VERSION};
use std::fs::File;
use std::io::{self, BufReader, BufWriter, Read, Write};
use std::path::Path;

pub struct Writer {
    w: BufWriter<File>,
    pub frames: u64,
}

impl Writer {
    pub fn create(path: &Path) -> io::Result<Self> {
        if let Some(d) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
            std::fs::create_dir_all(d)?;
        }
        let mut w = BufWriter::new(File::create(path)?);
        w.write_all(FILE_MAGIC)?;
        w.write_all(&PROTOCOL_VERSION.to_le_bytes())?;
        Ok(Self { w, frames: 0 })
    }

    pub fn write(&mut self, m: &Msg) -> io::Result<()> {
        self.frames += 1;
        write_frame(&mut self.w, m)
    }

    /// Writes an already encoded frame (as produced by [`crate::encode`]).
    pub fn write_raw(&mut self, frame: &[u8]) -> io::Result<()> {
        self.frames += 1;
        self.w.write_all(frame)
    }

    pub fn flush(&mut self) -> io::Result<()> {
        self.w.flush()
    }
}

/// Reads a recording: a `.urtel` file, or a JSON-lines file of the first Pitwall version.
/// A truncated last frame (recording cut off) ends the file without an error.
pub fn read_file(path: &Path) -> io::Result<Vec<Msg>> {
    let mut r = BufReader::new(File::open(path)?);
    let mut head = [0u8; 8];
    let n = read_up_to(&mut r, &mut head)?;
    if n < 8 || &head[..6] != FILE_MAGIC {
        let mut text = String::from_utf8_lossy(&head[..n]).into_owned();
        r.read_to_string(&mut text)?;
        return Ok(crate::legacy::parse_lines(&text));
    }
    let ver = u16::from_le_bytes([head[6], head[7]]);
    if ver != PROTOCOL_VERSION {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!(
                "{}: protocol version {ver}, this build reads {PROTOCOL_VERSION}",
                path.display()
            ),
        ));
    }
    let mut out = Vec::new();
    loop {
        match read_frame::<_, Msg>(&mut r) {
            Ok(Some(m)) => out.push(m),
            Ok(None) => break,
            Err(e) if e.kind() == io::ErrorKind::UnexpectedEof => break,
            Err(e) => return Err(e),
        }
    }
    Ok(out)
}

fn read_up_to<R: Read>(r: &mut R, buf: &mut [u8]) -> io::Result<usize> {
    let mut n = 0;
    while n < buf.len() {
        match r.read(&mut buf[n..])? {
            0 => break,
            k => n += k,
        }
    }
    Ok(n)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{CarState, Meta};

    #[test]
    fn write_then_read_and_truncation() {
        let dir = std::env::temp_dir().join(format!("urtel_test_{}", std::process::id()));
        let p = dir.join("a.urtel");
        let mut w = Writer::create(&p).unwrap();
        w.write(&Msg::Meta(Meta {
            source: "bench".into(),
            ..Default::default()
        }))
        .unwrap();
        for k in 0..10 {
            w.write(&Msg::Car(CarState {
                t: k as f64,
                ..Default::default()
            }))
            .unwrap();
        }
        w.flush().unwrap();
        drop(w);
        assert_eq!(read_file(&p).unwrap().len(), 11);
        let bytes = std::fs::read(&p).unwrap();
        std::fs::write(&p, &bytes[..bytes.len() - 3]).unwrap();
        assert_eq!(read_file(&p).unwrap().len(), 10);
        let _ = std::fs::remove_dir_all(dir);
    }
}
