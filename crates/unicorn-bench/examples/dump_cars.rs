//! Prints car states from a UR Pitwall replay between two times, for debugging contacts.
//!
//! `dump_cars <file.urtel> <t0> <t1>`

use ur_telemetry::Msg;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let msgs = ur_telemetry::file::read_file(a[1].as_ref()).expect("readable replay");
    let (t0, t1): (f64, f64) = (a[2].parse().expect("t0"), a[3].parse().expect("t1"));
    for m in &msgs {
        match m {
            Msg::Car(c) if c.t >= t0 && c.t <= t1 => println!(
                "{:.2} {:5} x {:7.3} y {:7.3} yaw {:6.3} v {:5.2} steer {:6.3} cmd_v {:5.2} s {:6.2} d {:6.3}",
                c.t, c.car, c.x, c.y, c.yaw, c.vx, c.steer, c.cmd_speed, c.s, c.d
            ),
            Msg::Stack(s) if s.t >= t0 && s.t <= t1 && s.car == "ego" => {
                println!("{:.2} state {}", s.t, s.state.chars().take(60).collect::<String>())
            }
            Msg::Obstacles(o) if o.t >= t0 && o.t <= t1 && o.car == "ego" => {
                println!("{:.2} dets {:?}", o.t, o.dets)
            }
            _ => {}
        }
    }
}
