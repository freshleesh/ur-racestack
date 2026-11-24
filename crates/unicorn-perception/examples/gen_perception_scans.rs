//! Writes the scan sequences for `baseline/gen_perception_fixtures.py` and the benchmarks.
//! Usage: `gen_perception_scans <out_dir>` writes `perception_scans.bin` (little-endian f32, all
//! scenarios concatenated) and `perception_scans.json`.

#[path = "../tests/scenarios.rs"]
mod scenarios;

use serde_json::json;

fn main() {
    let out = std::env::args()
        .nth(1)
        .expect("usage: gen_perception_scans <out_dir>");
    let out = std::path::PathBuf::from(out);
    std::fs::create_dir_all(&out).expect("create output dir");
    let mut bytes: Vec<u8> = Vec::new();
    let mut meta = Vec::new();
    for s in scenarios::all() {
        let offset = bytes.len() / 4;
        for r in &s.ranges {
            bytes.extend_from_slice(&r.to_le_bytes());
        }
        meta.push(json!({
            "name": s.name,
            "offset": offset,
            "ticks": s.frames.len(),
            "hash": s.hash().to_string(),
            "tf": s.frames.iter().map(|f| f.tf.to_vec()).collect::<Vec<_>>(),
            "car": s.frames.iter().map(|f| vec![f.car_s, f.car_x, f.car_y, f.car_yaw]).collect::<Vec<_>>(),
        }));
    }
    std::fs::write(out.join("perception_scans.bin"), &bytes).expect("write scans");
    let doc = json!({
        "num_beams": scenarios::NUM_BEAMS,
        "angle_min": scenarios::angle_min(),
        "angle_increment": scenarios::angle_increment(),
        "scenarios": meta,
    });
    std::fs::write(out.join("perception_scans.json"), doc.to_string()).expect("write meta");
}
