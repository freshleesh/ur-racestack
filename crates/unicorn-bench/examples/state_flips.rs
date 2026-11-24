//! Counts decision flips in UR Pitwall replays, as a measure of state-machine chatter.
//!
//! For each file and the `ego` car it reports two counts.
//! - Stack: transitions between `OVERTAKE` and `TRAILING`.
//! - next: changes between "pass" (a left or right manoeuvre: label `L …`/`R …`) and
//!   "follow" (`FOLLOW`/`RACE`/`KEEP` with an object ahead).
//!
//! Both are normalised per 100 s, plus the time spent in the pass state.
//!
//! `state_flips <file.urtel>...`

use ur_telemetry::Msg;

fn class(state: &str) -> Option<&'static str> {
    let s = state.split('|').next().unwrap_or("").trim();
    let head = s.split_whitespace().next().unwrap_or("");
    match head {
        "OVERTAKE" => Some("pass"),
        "TRAILING" => Some("follow"),
        "L" | "R" | "PASS_L" | "PASS_R" => Some("pass"),
        "FOLLOW" => Some("follow"),
        _ => None,
    }
}

fn main() {
    println!("file,duration_s,flips,flips_per_100s,pass_time_s");
    for f in std::env::args().skip(1) {
        let Ok(msgs) = ur_telemetry::file::read_file(f.as_ref()) else {
            eprintln!("cannot read {f}");
            continue;
        };
        let (mut last, mut flips, mut t0, mut t1) = (None, 0usize, f64::NAN, 0.0);
        let (mut pass_t, mut prev_t, mut prev_c) = (0.0, f64::NAN, None);
        for m in &msgs {
            if let Msg::Stack(s) = m {
                if s.car != "ego" {
                    continue;
                }
                if t0.is_nan() {
                    t0 = s.t;
                }
                t1 = s.t;
                let c = class(&s.state);
                if prev_c == Some("pass") && !prev_t.is_nan() {
                    pass_t += s.t - prev_t;
                }
                prev_t = s.t;
                prev_c = c;
                if let Some(c) = c {
                    if last.is_some_and(|l| l != c) {
                        flips += 1;
                    }
                    last = Some(c);
                }
            }
        }
        let dur = (t1 - t0).max(1e-9);
        println!(
            "{f},{dur:.1},{flips},{:.1},{pass_t:.1}",
            flips as f64 * 100.0 / dur
        );
    }
}
