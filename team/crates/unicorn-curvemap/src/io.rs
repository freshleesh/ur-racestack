//! curves.npz (as locest's CurveField.load reads it: n, c0, c1, ..., res, max_dist) and the wall grid of the curves.

use crate::curves::Curve;
use std::path::Path;
use unicorn_mapper::npz;

pub fn save_curves(path: &Path, curves: &[Curve]) -> std::io::Result<()> {
    let names: Vec<String> = (0..curves.len()).map(|i| format!("c{i}")).collect();
    let mut arrs = vec![
        npz::Arr { name: "n", shape: vec![], data: vec![curves.len() as f64] },
        npz::Arr { name: "res", shape: vec![], data: vec![0.01] },
        npz::Arr { name: "max_dist", shape: vec![], data: vec![1.0] },
    ];
    for (c, name) in curves.iter().zip(&names) {
        arrs.push(npz::Arr { name, shape: vec![c.len(), 2], data: c.iter().flat_map(|p| [p.0, p.1]).collect() });
    }
    npz::write(path, &arrs)
}

pub fn load_curves(path: &Path) -> Result<Vec<Curve>, String> {
    let z = npz::read(path)?;
    let n = z.get("n").map(|a| a.scalar() as usize).ok_or("no n")?;
    (0..n).map(|i| z.get(&format!("c{i}")).map(|a| a.xy()).ok_or(format!("no c{i}"))).collect()
}

/// Grid of the curves (map_server pgm/yaml): free (254) where an even-odd ray test puts a cell between the curves
/// (inside the outer boundary, outside the islands), occupied (0) on the curves, unknown (205) elsewhere; `res` m,
/// 1 m beyond the curves. Returns (width, height, origin).
pub fn write_grid(dir: &Path, name: &str, curves: &[Curve], res: f64) -> std::io::Result<(usize, usize, (f64, f64))> {
    let (mut x0, mut y0, mut x1, mut y1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
    for c in curves {
        for &(x, y) in c {
            (x0, y0, x1, y1) = (x0.min(x), y0.min(y), x1.max(x), y1.max(y));
        }
    }
    let (ox, oy) = (x0 - 1.0, y0 - 1.0);
    let (w, h) = (((x1 + 1.0 - ox) / res).ceil() as usize, ((y1 + 1.0 - oy) / res).ceil() as usize);
    let mut g = vec![205u8; w * h]; // row 0 = y origin
    for r in 0..h {
        let y = oy + (r as f64 + 0.5) * res;
        let mut xs: Vec<f64> = vec![];
        for c in curves {
            let n = c.len();
            for i in 0..n {
                let (a, b) = (c[i], c[(i + 1) % n]);
                if (a.1 <= y) != (b.1 <= y) {
                    xs.push(a.0 + (y - a.1) / (b.1 - a.1) * (b.0 - a.0));
                }
            }
        }
        xs.sort_by(f64::total_cmp);
        for pair in xs.chunks_exact(2) {
            let (c0, c1) = (((pair[0] - ox) / res - 0.5).ceil().max(0.0) as usize, ((pair[1] - ox) / res - 0.5).floor().max(-1.0));
            if c1 < 0.0 {
                continue;
            }
            for c in c0..=(c1 as usize).min(w - 1) {
                g[r * w + c] = 254;
            }
        }
    }
    for c in curves {
        for &(x, y) in c {
            let (cc, rr) = (((x - ox) / res) as usize, ((y - oy) / res) as usize);
            if cc < w && rr < h {
                g[rr * w + cc] = 0;
            }
        }
    }
    let mut img = format!("P5\n{w} {h}\n255\n").into_bytes();
    for r in (0..h).rev() {
        img.extend_from_slice(&g[r * w..(r + 1) * w]);
    }
    std::fs::create_dir_all(dir)?;
    std::fs::write(dir.join(format!("{name}.pgm")), img)?;
    std::fs::write(
        dir.join(format!("{name}.yaml")),
        format!("image: {name}.pgm\nresolution: {res}\norigin: [{ox:.4}, {oy:.4}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"),
    )?;
    Ok((w, h, (ox, oy)))
}
