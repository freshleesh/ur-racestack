//! Per-lap summary of a bag from ff_controller's own /ff/debug (lateral error e and raceline s), plus the wheel speed
//! scale (speed_to_erpm_gain check): /vesc/odom wheel speed over pose speed at steady speed.
//!
//!     cargo run --release -p unicorn-vehid --bin laps -- <bag folder or .mcap> [...]

use std::path::Path;
use unicorn_vehid::bag;

fn interp(xs: &[[f64; 2]], t: f64) -> Option<f64> {
    let i = xs.partition_point(|r| r[0] < t);
    if i == 0 || i >= xs.len() {
        return None;
    }
    let (a, b) = (xs[i - 1], xs[i]);
    Some(a[1] + (b[1] - a[1]) * (t - a[0]) / (b[0] - a[0]).max(1e-9))
}

fn main() {
    for b in std::env::args().skip(1) {
        let s = match bag::read(Path::new(&b)) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("{e}");
                continue;
            }
        };
        println!("== {b}");
        // laps: ff s wraps from near the end to near 0 while moving (on the raceline only, field 10 is v... use s, v)
        let ff: Vec<&[f64; 11]> = s.ff.iter().filter(|r| r[9] > 0.5).collect();
        let smax = ff.iter().map(|r| r[8]).fold(0.0, f64::max);
        let mut start: Option<usize> = None;
        for i in 1..ff.len() {
            if ff[i - 1][8] - ff[i][8] > smax / 2.0 {
                if let Some(a) = start {
                    let lap = &ff[a..i];
                    let dt = ff[i][0] - ff[a][0];
                    let n = lap.len() as f64;
                    let mean = lap.iter().map(|r| r[1].abs()).sum::<f64>() / n;
                    let max = lap.iter().map(|r| r[1].abs()).fold(0.0, f64::max);
                    let iae: f64 = lap.windows(2).map(|w| w[0][1].abs() * (w[1][0] - w[0][0])).sum();
                    let vmax = lap.iter().map(|r| r[9]).fold(0.0, f64::max);
                    let g = lap.iter().map(|r| r[7]).sum::<f64>() / n;
                    let worst = lap.iter().max_by(|x, y| x[1].abs().total_cmp(&y[1].abs())).map_or(0.0, |r| r[8]);
                    println!(
                        "  lap {dt:6.2} s  mean |e| {:4.1} cm  max {:5.1} cm at s {worst:5.1}  iae {:5.1} cm*s  v max {vmax:.2}  g {g:.2}",
                        mean * 100.0, max * 100.0, iae * 100.0
                    );
                }
                start = Some(i);
            }
        }
        // wheel scale at steady speed: pose speed from /car_state/odom positions over 0.1 s
        let o = &s.odom;
        let mut bins = [(1.5, 3.0, vec![]), (3.0, 4.5, vec![]), (4.5, 7.0, vec![])];
        let k = 10;
        let vel: Vec<[f64; 2]> = (k..o.len().saturating_sub(k))
            .map(|i| {
                let (a, b) = (o[i - k], o[i + k]);
                [o[i][0], (b[1] - a[1]).hypot(b[2] - a[2]) / (b[0] - a[0]).max(1e-6)]
            })
            .collect();
        for j in k..vel.len().saturating_sub(k) {
            let acc = (vel[j + k][1] - vel[j - k][1]) / (vel[j + k][0] - vel[j - k][0]).max(1e-6);
            let (t, v) = (vel[j][0], vel[j][1]);
            if acc.abs() > 0.5 {
                continue;
            }
            if let Some(w) = interp(&s.wheel, t) {
                for (lo, hi, xs) in bins.iter_mut() {
                    if v > *lo && v < *hi {
                        xs.push(w / v);
                    }
                }
            }
        }
        for (lo, hi, mut xs) in bins {
            if xs.len() > 50 {
                xs.sort_by(f64::total_cmp);
                println!("  wheel / pose speed at {lo}-{hi} m/s, |a| < 0.5: median {:.3} (n {})", xs[xs.len() / 2], xs.len());
            }
        }
    }
}
