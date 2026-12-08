//! Vehicle model from one or more bags.
//!
//!     cargo run --release -p unicorn-vehid -- <bag folder or .mcap> [...] [--json]
//!
//! Prints body slip (left / right / offset), steering gain per speed and right/left, steering delay and the achieved
//! accelerations, with the ff_controller.yaml / speed_profile.py names they map to.
//!
//! Slip and accelerations come from the pose recorded on the car (/car_state/odom): they are only as good as the
//! localization of that run (12-07 bags on the bent first map of map_1207_1629 give a slip offset of -1.1 deg and a
//! wrong right/left split; the same bags replayed on the 12-08 curves agree with the 12-08 runs).

use std::path::Path;
use unicorn_vehid::{analyse, bag};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let json = args.iter().any(|a| a == "--json");
    let bags: Vec<&String> = args.iter().filter(|a| !a.starts_with("--")).collect();
    if bags.is_empty() {
        eprintln!("usage: vehid <bag folder or .mcap> [...] [--json]");
        std::process::exit(2);
    }
    let mut out = vec![];
    for b in bags {
        let t0 = std::time::Instant::now();
        let s = match bag::read(Path::new(b)) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("{e}");
                continue;
            }
        };
        let r = analyse(&s);
        let el = t0.elapsed().as_secs_f64();
        if json {
            out.push(serde_json::json!({
                "bag": b, "seconds": r.seconds,
                "slip_offset_rad": r.slip.map(|x| x.beta0), "slip_per_ay": r.slip.map(|x| x.k_left),
                "slip_right": r.slip.map(|x| x.k_right),
                "g_table": r.g_left.iter().map(|&(v, n, g)| serde_json::json!({"v": v, "n": n, "g": g})).collect::<Vec<_>>(),
                "g_right": r.g_right.map(|x| x.0),
                "delay_s": r.delay.map(|x| x.0), "lag_s": r.delay.map(|x| x.1),
                "accel_p99": r.accel.map(|x| x.0), "decel_p1": r.accel.map(|x| x.1),
            }));
            continue;
        }
        println!("== {b}  ({:.0} s of driving, {} poses, {} imu, {} ff steps; read + analysed in {:.1} s)", r.seconds, s.odom.len(), s.imu.len(), s.ff.len(), el);
        if let Some(x) = r.slip {
            println!(
                "  body slip      slip_offset {:+.2} deg | slip_per_ay (left) {:.4} | slip_right {:.4} rad per m/s^2   (samples left {:.0}, right {:.0})",
                x.beta0.to_degrees(), x.k_left, x.k_right, r.slip_n.0, r.slip_n.1
            );
        }
        print!("  slip by a_y   ");
        for &(lo, hi, n, b) in &r.slip_bins {
            if n > 40 {
                print!(" [{lo:+.1},{hi:+.1}] {:+.1}°", b.to_degrees());
            }
        }
        println!();
        if let Some((d, l, e)) = r.delay {
            println!("  steering      delay {d:.2} s + lag {l:.2} s = {:.2} s (ff_preview / learn_delay), rms {e:.3} rad/s", d + l);
        }
        if !r.g_left.is_empty() {
            print!("  gain (left)   ");
            for &(v, n, g) in &r.g_left {
                if n > 30 {
                    print!(" {v:.2} m/s: {g:.2}");
                }
            }
            println!("   (actual / commanded yaw rate)");
        }
        if let Some((g, n)) = r.g_right {
            println!("  gain right    right / left {g:.2} = g_right itself (ff's right commands already divide by g_right), {n} samples");
        }
        if let Some((p99, p1, wa, wb)) = r.accel {
            println!("  acceleration  +{p99:.1} / {p1:.1} m/s^2 (p99 / p1, true speed) | wheel / true: {wa:.2} accelerating, {wb:.2} braking");
        }
    }
    if json {
        println!("{}", serde_json::to_string_pretty(&out).unwrap_or_default());
    }
}
