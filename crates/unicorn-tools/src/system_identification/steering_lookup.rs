//! Steering lookup tables (`steering_lookup/lookup_steer_angle.py` and `lookup_steer_angle_long_acc.py`).

use crate::numpy::interp;
use unicorn_core::math::np_argmin;

#[derive(Debug, thiserror::Error, PartialEq)]
pub enum LookupError {
    #[error("bad lookup table: {0}")]
    Table(String),
}

/// `find_nearest`: `np.argmin(|array - value|)`, so a NaN element wins.
pub fn find_nearest(array: &[f64], value: f64) -> Option<(f64, usize)> {
    let i = np_argmin(array.iter().map(|a| (a - value).abs()))?;
    Some((array[i], i))
}

/// `find_closest_neighbors`: `(closest, closest_idx, second, second_idx)` over the part of `array`
/// before its first NaN.
pub fn find_closest_neighbors(array: &[f64], value: f64) -> Option<(f64, usize, f64, usize)> {
    let end = array.iter().position(|v| v.is_nan()).unwrap_or(array.len());
    let array = &array[..end];
    let (closest, idx) = find_nearest(array, value)?;
    if idx == 0 {
        return Some((array[0], 0, array[0], 0));
    }
    if idx == array.len() - 1 {
        return Some((array[idx], idx, array[idx], idx));
    }
    let pair = [array[idx - 1], array[(idx + 1).min(array.len() - 1)]];
    let (second, which) = find_nearest(&pair, value)?;
    Some((closest, idx, second, idx - 1 + 2 * which))
}

/// `np.interp(x, [c, s], [fc, fs])`, whose two knots may be in descending order.
fn interp_pair(x: f64, c: f64, s: f64, fc: f64, fs: f64) -> f64 {
    interp(x, &[c, s], &[fc, fs])
}

/// `LookupSteerAngle` from the 2-D `*_lookup_table.csv`.
#[derive(Debug, Clone)]
pub struct LookupSteerAngle {
    vs: Vec<f64>,
    steers: Vec<f64>,
    /// `lu[1:, 1:]`, row per steering angle.
    table: Vec<Vec<f64>>,
}

impl LookupSteerAngle {
    pub fn from_csv(text: &str) -> Result<Self, LookupError> {
        let mut rows = Vec::new();
        for line in text
            .lines()
            .filter(|l| !l.trim().is_empty() && !l.trim_start().starts_with('#'))
        {
            let row = line
                .split(',')
                .map(|c| {
                    c.trim()
                        .parse::<f64>()
                        .map_err(|e| LookupError::Table(e.to_string()))
                })
                .collect::<Result<Vec<_>, _>>()?;
            rows.push(row);
        }
        let Some(first) = rows.first() else {
            return Err(LookupError::Table("empty".into()));
        };
        let width = first.len();
        if width < 2 || rows.len() < 2 || rows.iter().any(|r| r.len() != width) {
            return Err(LookupError::Table(
                "not a rectangular table with axes".into(),
            ));
        }
        Ok(Self {
            vs: first[1..].to_vec(),
            steers: rows[1..].iter().map(|r| r[0]).collect(),
            table: rows[1..].iter().map(|r| r[1..].to_vec()).collect(),
        })
    }

    /// `lookup_steer_angle(accel, vel)`.
    pub fn lookup(&self, accel: f64, vel: f64) -> f64 {
        let sign = if accel > 0.0 { 1.0 } else { -1.0 };
        let accel = accel.abs();
        let Some((_, v_idx)) = find_nearest(&self.vs, vel) else {
            return f64::NAN;
        };
        let column: Vec<f64> = self.table.iter().map(|r| r[v_idx]).collect();
        let Some((c_a, c_idx, s_a, s_idx)) = find_closest_neighbors(&column, accel) else {
            return f64::NAN;
        };
        let steer = if c_idx == 0 {
            0.0
        } else if c_idx == s_idx {
            self.steers[c_idx]
        } else {
            interp_pair(accel, c_a, s_a, self.steers[c_idx], self.steers[s_idx])
        };
        steer * sign
    }
}

/// `LookupSteerAngle` from the 3-D `*_lookup_table.npy` (`lookup_steer_angle_long_acc.py`).
#[derive(Debug, Clone)]
pub struct LookupSteerAngleLongAcc {
    shape: [usize; 3],
    data: Vec<f64>,
}

impl LookupSteerAngleLongAcc {
    /// Parses a little-endian `f8`, C-order, version 1 or 2 `.npy` file.
    pub fn from_npy(bytes: &[u8]) -> Result<Self, LookupError> {
        let bad = |m: &str| LookupError::Table(m.to_string());
        if bytes.len() < 10 || &bytes[..6] != b"\x93NUMPY" {
            return Err(bad("not an npy file"));
        }
        let (hlen, start) = if bytes[6] == 1 {
            (usize::from(u16::from_le_bytes([bytes[8], bytes[9]])), 10)
        } else {
            if bytes.len() < 12 {
                return Err(bad("short npy header"));
            }
            (
                u32::from_le_bytes([bytes[8], bytes[9], bytes[10], bytes[11]]) as usize,
                12,
            )
        };
        let header = bytes
            .get(start..start + hlen)
            .ok_or_else(|| bad("short npy header"))?;
        let header = std::str::from_utf8(header).map_err(|_| bad("npy header is not text"))?;
        if !header.contains("'<f8'") || !header.contains("'fortran_order': False") {
            return Err(bad("only little-endian f8 in C order is supported"));
        }
        let tuple = header
            .split("'shape':")
            .nth(1)
            .and_then(|r| r.split('(').nth(1))
            .and_then(|r| r.split(')').next())
            .ok_or_else(|| bad("no shape"))?;
        let dims: Vec<usize> = tuple
            .split(',')
            .filter(|d| !d.trim().is_empty())
            .map(|d| d.trim().parse().map_err(|_| bad("bad shape")))
            .collect::<Result<_, _>>()?;
        let [a, b, c] = <[usize; 3]>::try_from(dims).map_err(|_| bad("expected a 3-D table"))?;
        let body = &bytes[start + hlen..];
        if a < 2
            || b < 2
            || c < 2
            || a.checked_mul(b)
                .and_then(|v| v.checked_mul(c))
                .and_then(|v| v.checked_mul(8))
                != Some(body.len())
        {
            return Err(bad("size does not match shape"));
        }
        let data = body
            .as_chunks::<8>()
            .0
            .iter()
            .map(|ch| f64::from_le_bytes(*ch))
            .collect();
        Ok(Self {
            shape: [a, b, c],
            data,
        })
    }

    fn at(&self, i: usize, j: usize, k: usize) -> f64 {
        self.data[(i * self.shape[1] + j) * self.shape[2] + k]
    }

    /// `lookup_steer_angle(lat_acc, vel, long_acc)`.
    pub fn lookup(&self, lat_acc: f64, vel: f64, long_acc: f64) -> f64 {
        let sign = if lat_acc > 0.0 { 1.0 } else { -1.0 };
        let lat_acc = lat_acc.abs();
        let [a, b, c] = self.shape;
        let vels: Vec<f64> = (1..b).map(|j| self.at(0, j, 0)).collect();
        let accs: Vec<f64> = (1..c).map(|k| self.at(0, 0, k)).collect();
        let steers: Vec<f64> = (1..a).map(|i| self.at(i, 0, 0)).collect();
        let (Some((_, v_idx)), Some((_, l_idx))) =
            (find_nearest(&vels, vel), find_nearest(&accs, long_acc))
        else {
            return f64::NAN;
        };
        let column: Vec<f64> = (1..a).map(|i| self.at(i, v_idx + 1, l_idx + 1)).collect();
        let Some((c_v, c_idx, s_v, s_idx)) = find_closest_neighbors(&column, lat_acc) else {
            return f64::NAN;
        };
        let steer = if c_idx == s_idx {
            steers[c_idx]
        } else {
            interp_pair(lat_acc, c_v, s_v, steers[c_idx], steers[s_idx])
        };
        steer * sign
    }
}
