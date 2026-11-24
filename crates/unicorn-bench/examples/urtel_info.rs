//! Prints the car names, time range and event list of a UR Pitwall recording.
//!
//! `urtel_info <file.urtel>`

use std::collections::BTreeMap;
use ur_telemetry::Msg;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let msgs = ur_telemetry::file::read_file(a[1].as_ref()).expect("readable replay");
    let mut cars: BTreeMap<String, (f64, f64, usize)> = BTreeMap::new();
    for m in &msgs {
        match m {
            Msg::Car(c) => {
                let e = cars
                    .entry(c.car.clone())
                    .or_insert((f64::INFINITY, f64::NEG_INFINITY, 0));
                e.0 = e.0.min(c.t);
                e.1 = e.1.max(c.t);
                e.2 += 1;
            }
            Msg::Event(e) => println!("event t {:.2} {} {} {}", e.t, e.car, e.kind, e.text),
            _ => {}
        }
    }
    for (k, v) in cars {
        println!("car {k}: t {:.2}..{:.2}, {} frames", v.0, v.1, v.2);
    }
}
