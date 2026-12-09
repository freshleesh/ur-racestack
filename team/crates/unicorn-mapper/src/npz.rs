//! Minimal .npz writer (zip of .npy, stored, little-endian f64), so numpy (locest, curvemap) reads the mapper's output,
//! and reader (stored or deflated entries; f8 / f4 / i8 / i4 arrays as f64; np.savez and np.savez_compressed).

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

/// A read array: shape and values as f64.
#[derive(Debug, Clone)]
pub struct Array {
    pub shape: Vec<usize>,
    pub data: Vec<f64>,
}

impl Array {
    /// Rows of an N×2 array.
    pub fn xy(&self) -> Vec<(f64, f64)> {
        self.data.chunks_exact(2).map(|c| (c[0], c[1])).collect()
    }
    pub fn scalar(&self) -> f64 {
        self.data.first().copied().unwrap_or(f64::NAN)
    }
}

fn parse_npy(b: &[u8]) -> Result<Array, String> {
    if b.len() < 10 || &b[..6] != b"\x93NUMPY" {
        return Err("not a .npy".into());
    }
    let (hl, off) = if b[6] == 1 { (u16::from_le_bytes([b[8], b[9]]) as usize, 10) } else { (u32::from_le_bytes([b[8], b[9], b[10], b[11]]) as usize, 12) };
    let h = std::str::from_utf8(&b[off..off + hl]).map_err(|e| e.to_string())?;
    let descr = h.split("'descr':").nth(1).and_then(|x| x.split('\'').nth(1)).ok_or("no descr")?.to_string();
    if h.contains("'fortran_order': True") {
        return Err("fortran order".into());
    }
    let shape_s = h.split("'shape':").nth(1).and_then(|x| x.split('(').nth(1)).and_then(|x| x.split(')').next()).ok_or("no shape")?;
    let shape: Vec<usize> = shape_s.split(',').filter_map(|v| v.trim().parse().ok()).collect();
    let d = &b[off + hl..];
    let n: usize = shape.iter().product();
    let data: Vec<f64> = match descr.as_str() {
        "<f8" => d.chunks_exact(8).take(n).map(|c| f64::from_le_bytes(c.try_into().unwrap())).collect(),
        "<f4" => d.chunks_exact(4).take(n).map(|c| f64::from(f32::from_le_bytes(c.try_into().unwrap()))).collect(),
        "<i8" => d.chunks_exact(8).take(n).map(|c| i64::from_le_bytes(c.try_into().unwrap()) as f64).collect(),
        "<i4" => d.chunks_exact(4).take(n).map(|c| f64::from(i32::from_le_bytes(c.try_into().unwrap()))).collect(),
        "|b1" | "|u1" => d.iter().take(n).map(|&v| f64::from(v)).collect(),
        _ => return Err(format!("dtype {descr} not read")),
    };
    Ok(Array { shape, data })
}

/// All numeric arrays of an .npz (others, e.g. strings, are skipped).
pub fn read(path: &std::path::Path) -> Result<std::collections::HashMap<String, Array>, String> {
    use std::io::Read;
    let b = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    // end of central directory
    let eocd = (0..b.len().saturating_sub(21)).rev().find(|&i| b[i..i + 4] == [0x50, 0x4b, 0x05, 0x06]).ok_or("no zip directory")?;
    let u16a = |i: usize| u16::from_le_bytes([b[i], b[i + 1]]) as usize;
    let u32a = |i: usize| u32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]]) as usize;
    let (n, mut p) = (u16a(eocd + 10), u32a(eocd + 16));
    let mut out = std::collections::HashMap::new();
    for _ in 0..n {
        let (method, csize, nlen, xlen, clen, loff) = (u16a(p + 10), u32a(p + 20), u16a(p + 28), u16a(p + 30), u16a(p + 32), u32a(p + 42));
        let name = String::from_utf8_lossy(&b[p + 46..p + 46 + nlen]).to_string();
        p += 46 + nlen + xlen + clen;
        let data_at = loff + 30 + u16a(loff + 26) + u16a(loff + 28);
        let raw = &b[data_at..data_at + csize];
        let bytes = match method {
            0 => raw.to_vec(),
            8 => {
                let mut v = Vec::new();
                flate2::read::DeflateDecoder::new(raw).read_to_end(&mut v).map_err(|e| e.to_string())?;
                v
            }
            m => return Err(format!("{name}: zip method {m}")),
        };
        if let Ok(a) = parse_npy(&bytes) {
            out.insert(name.trim_end_matches(".npy").to_string(), a);
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    #[test]
    fn writes_and_reads_back() {
        let p = std::env::temp_dir().join(format!("npz_rt_{}.npz", std::process::id()));
        super::write(&p, &[super::Arr { name: "a", shape: vec![2, 2], data: vec![1.0, 2.0, 3.0, 4.5] }, super::Arr { name: "s", shape: vec![], data: vec![7.0] }]).unwrap();
        let r = super::read(&p).unwrap();
        assert_eq!(r["a"].shape, vec![2, 2]);
        assert_eq!(r["a"].data, vec![1.0, 2.0, 3.0, 4.5]);
        assert_eq!(r["s"].scalar(), 7.0);
        std::fs::remove_file(p).ok();
    }
}
