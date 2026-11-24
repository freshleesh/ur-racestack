//! Prints one named metric of the ego from a UR Pitwall replay (summary and samples).
//!
//! `metric_dump <file.urtel> <name>`

use ur_telemetry::Msg;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let msgs = ur_telemetry::file::read_file(a[1].as_ref()).expect("readable replay");
    let v: Vec<(f64, f32)> = msgs
        .iter()
        .filter_map(|m| match m {
            Msg::Metrics(x) if x.car == "ego" => x
                .values
                .iter()
                .find(|(k, _)| *k == a[2])
                .map(|(_, v)| (x.t, *v)),
            _ => None,
        })
        .collect();
    let mut s: Vec<f32> = v.iter().map(|x| x.1).collect();
    s.sort_by(f32::total_cmp);
    if s.is_empty() {
        println!("no samples");
        return;
    }
    println!(
        "n {} min {} median {} max {} first {:?} last {:?}",
        s.len(),
        s[0],
        s[s.len() / 2],
        s[s.len() - 1],
        v.first(),
        v.last()
    );
}
