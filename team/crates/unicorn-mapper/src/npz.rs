//! Minimal .npz writer (zip of .npy, stored, little-endian f64), so numpy (locest, curvemap) reads the mapper's output.

use std::io::Write;

/// A named f64 array: data row-major with the given shape (empty shape = scalar).
pub struct Arr<'a> {
    pub name: &'a str,
    pub shape: Vec<usize>,
    pub data: Vec<f64>,
}

fn npy(a: &Arr) -> Vec<u8> {
    let shape = match a.shape.len() {
        0 => "()".to_string(),
        1 => format!("({},)", a.shape[0]),
        _ => format!("({})", a.shape.iter().map(|d| d.to_string()).collect::<Vec<_>>().join(", ")),
    };
    let mut h = format!("{{'descr': '<f8', 'fortran_order': False, 'shape': {shape}, }}");
    // magic (6) + version (2) + header length (2) + header, padded with spaces to a multiple of 64, ending in \n
    let total = 10 + h.len() + 1;
    h.push_str(&" ".repeat((64 - total % 64) % 64));
    h.push('\n');
    let mut out = Vec::with_capacity(10 + h.len() + 8 * a.data.len());
    out.extend_from_slice(b"\x93NUMPY\x01\x00");
    out.extend_from_slice(&(h.len() as u16).to_le_bytes());
    out.extend_from_slice(h.as_bytes());
    for v in &a.data {
        out.extend_from_slice(&v.to_le_bytes());
    }
    out
}

pub fn write(path: &std::path::Path, arrays: &[Arr]) -> std::io::Result<()> {
    let mut f = Vec::new();
    let mut central = Vec::new();
    for a in arrays {
        let name = format!("{}.npy", a.name);
        let data = npy(a);
        let crc = crc32fast::hash(&data);
        let off = f.len() as u32;
        let (n, sz) = (name.len() as u16, data.len() as u32);
        // local file header
        f.extend_from_slice(&0x0403_4b50u32.to_le_bytes());
        f.extend_from_slice(&[20, 0, 0, 0, 0, 0, 0, 0, 0x21, 0]); // version, flags, method stored, time, date (1980-01-01)
        f.extend_from_slice(&crc.to_le_bytes());
        f.extend_from_slice(&sz.to_le_bytes());
        f.extend_from_slice(&sz.to_le_bytes());
        f.extend_from_slice(&n.to_le_bytes());
        f.extend_from_slice(&0u16.to_le_bytes());
        f.extend_from_slice(name.as_bytes());
        f.extend_from_slice(&data);
        // central directory entry
        central.extend_from_slice(&0x0201_4b50u32.to_le_bytes());
        central.extend_from_slice(&[20, 0, 20, 0, 0, 0, 0, 0, 0, 0, 0x21, 0]);
        central.extend_from_slice(&crc.to_le_bytes());
        central.extend_from_slice(&sz.to_le_bytes());
        central.extend_from_slice(&sz.to_le_bytes());
        central.extend_from_slice(&n.to_le_bytes());
        central.extend_from_slice(&[0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]); // extra, comment, disk, internal, external attrs
        central.extend_from_slice(&off.to_le_bytes());
        central.extend_from_slice(name.as_bytes());
    }
    let cd_off = f.len() as u32;
    let cd_len = central.len() as u32;
    f.extend_from_slice(&central);
    f.extend_from_slice(&0x0605_4b50u32.to_le_bytes());
    f.extend_from_slice(&[0, 0, 0, 0]);
    f.extend_from_slice(&(arrays.len() as u16).to_le_bytes());
    f.extend_from_slice(&(arrays.len() as u16).to_le_bytes());
    f.extend_from_slice(&cd_len.to_le_bytes());
    f.extend_from_slice(&cd_off.to_le_bytes());
    f.extend_from_slice(&0u16.to_le_bytes());
    std::fs::File::create(path)?.write_all(&f)
}
