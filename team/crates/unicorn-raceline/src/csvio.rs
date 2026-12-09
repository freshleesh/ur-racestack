//! raceline.csv: s_m,x_m,y_m,psi_rad,kappa_radpm,vx_mps,ax_mps2,d_left,d_right

use std::path::Path;

pub const COLS: [&str; 9] = ["s_m", "x_m", "y_m", "psi_rad", "kappa_radpm", "vx_mps", "ax_mps2", "d_left", "d_right"];

#[derive(Debug, Clone, Copy, Default)]
pub struct Row {
    pub s: f64,
    pub x: f64,
    pub y: f64,
    pub psi: f64,
    pub kappa: f64,
    pub vx: f64,
    pub ax: f64,
    pub d_left: f64,
    pub d_right: f64,
}

impl Row {
    pub fn get(&self, c: &str) -> f64 {
        match c {
            "s_m" => self.s,
            "x_m" => self.x,
            "y_m" => self.y,
            "psi_rad" => self.psi,
            "kappa_radpm" => self.kappa,
            "vx_mps" => self.vx,
            "ax_mps2" => self.ax,
            "d_left" => self.d_left,
            "d_right" => self.d_right,
            _ => f64::NAN,
        }
    }
}

pub fn read(path: &Path) -> Result<Vec<Row>, String> {
    let t = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut lines = t.lines().filter(|l| !l.trim().is_empty());
    let head: Vec<&str> = lines.next().ok_or("empty csv")?.split(',').map(str::trim).collect();
    let ix = |c: &str| head.iter().position(|h| *h == c).ok_or(format!("{}: no column {c}", path.display()));
    let idx: Vec<usize> = COLS.iter().map(|c| ix(c)).collect::<Result<_, _>>()?;
    lines
        .map(|l| {
            let f: Vec<f64> = l.split(',').map(|v| v.trim().parse().unwrap_or(f64::NAN)).collect();
            let g = |k: usize| f.get(idx[k]).copied().unwrap_or(f64::NAN);
            Ok(Row { s: g(0), x: g(1), y: g(2), psi: g(3), kappa: g(4), vx: g(5), ax: g(6), d_left: g(7), d_right: g(8) })
        })
        .collect()
}

/// Same format as the Python (4 decimals).
pub fn write(path: &Path, rows: &[Row]) -> std::io::Result<()> {
    let mut s = COLS.join(",") + "\n";
    for r in rows {
        s += &COLS.iter().map(|c| format!("{:.4}", r.get(c))).collect::<Vec<_>>().join(",");
        s.push('\n');
    }
    std::fs::write(path, s)
}
