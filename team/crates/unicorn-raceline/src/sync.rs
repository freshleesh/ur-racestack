//! global_waypoints.json follows raceline.csv (wpnts_from_csv.py): the iqp waypoints and est_lap_time come from the
//! csv; centerline and shortest path are kept; the file is brought to racestack's schema (header stamps, marker
//! arrays) so its track module loads it.

use crate::csvio::{self, Row};
use serde_json::{json, Value};
use std::path::Path;

/// wpnts_from_csv.py lap_time: Σ (s_{i+1} - s_i) / mean v, the closing segment not counted.
pub fn lap_time_rows(rows: &[Row]) -> f64 {
    let n = rows.len();
    (0..n)
        .map(|i| {
            let nx = &rows[(i + 1) % n];
            let ds = if i + 1 < n { nx.s - rows[i].s } else { 0.0 };
            ds.max(0.0) / (0.5 * (rows[i].vx + nx.vx)).max(0.1)
        })
        .sum()
}

pub fn racestack_schema(j: &mut Value) {
    for k in ["centerline_waypoints", "global_traj_wpnts_iqp", "global_traj_wpnts_sp"] {
        let a = j.as_object_mut().unwrap().entry(k).or_insert_with(|| json!({"wpnts": []}));
        let h = a.as_object_mut().unwrap().entry("header").or_insert_with(|| json!({}));
        let h = h.as_object_mut().unwrap();
        h.entry("frame_id").or_insert_with(|| json!("map"));
        h.entry("stamp").or_insert_with(|| json!({"sec": 0, "nanosec": 0}));
    }
    for k in ["centerline_markers", "global_traj_markers_iqp", "global_traj_markers_sp", "trackbounds_markers"] {
        j.as_object_mut().unwrap().entry(k).or_insert_with(|| json!({"markers": []}));
    }
    j.as_object_mut().unwrap().entry("map_info_str").or_insert_with(|| json!({"data": ""}));
}

/// `gw_path` (default raceline_dir/global_waypoints.json) <- raceline_dir/raceline.csv. Returns (points, max speed
/// change when the point count is the same).
pub fn sync(raceline_dir: &Path, gw_path: Option<&Path>) -> Result<(usize, Option<f64>), String> {
    let rows = csvio::read(&raceline_dir.join("raceline.csv"))?;
    let default = raceline_dir.join("global_waypoints.json");
    let gw = gw_path.unwrap_or(&default);
    let mut j: Value = serde_json::from_str(&std::fs::read_to_string(gw).map_err(|e| format!("{}: {e}", gw.display()))?).map_err(|e| e.to_string())?;
    let old: Vec<f64> = j["global_traj_wpnts_iqp"]["wpnts"].as_array().map_or(vec![], |a| a.iter().map(|w| w["vx_mps"].as_f64().unwrap_or(0.0)).collect());
    let w: Vec<Value> = rows
        .iter()
        .enumerate()
        .map(|(i, r)| {
            json!({"id": i, "d_m": 0.0, "s_m": r.s, "x_m": r.x, "y_m": r.y, "psi_rad": r.psi, "kappa_radpm": r.kappa,
                   "vx_mps": r.vx, "ax_mps2": r.ax, "d_left": r.d_left, "d_right": r.d_right})
        })
        .collect();
    if j.get("global_traj_wpnts_iqp").is_none() {
        j["global_traj_wpnts_iqp"] = json!({});
    }
    j["global_traj_wpnts_iqp"]["wpnts"] = Value::Array(w);
    j["est_lap_time"] = json!({"data": (lap_time_rows(&rows) * 1000.0).round() / 1000.0});
    racestack_schema(&mut j);
    std::fs::write(gw, serde_json::to_string_pretty(&j).map_err(|e| e.to_string())?).map_err(|e| e.to_string())?;
    let dv = (old.len() == rows.len()).then(|| old.iter().zip(&rows).map(|(a, r)| (a - r.vx).abs()).fold(0.0, f64::max));
    Ok((rows.len(), dv))
}
