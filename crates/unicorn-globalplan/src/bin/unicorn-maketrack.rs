//! A SLAM map folder -> a track the stack drives: clean the map, make the raceline, add sector files.
//! Made for the pit (ur-pit "Make raceline" runs it on the car); the same steps by hand are in
//! docs/MAPS.md.

use std::collections::VecDeque;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Instant;
use unicorn_globalplan::planner::{GlobalPlanner, PlannerParams};

const USAGE: &str = "\
usage: unicorn-maketrack --maps DIR --map NAME [options]

  Reads DIR/NAME/NAME.yaml and its image (the SLAM map, .pgm or .png), writes into DIR/NAME/:
  NAME.png (the cleaned map the planner and the obstacle filter use; the SLAM image is kept),
  global_waypoints.json, and speed_scaling.yaml / ot_sectors.yaml when missing (one sector each half).

  --stack-root DIR   stack data (vehicle config, planner params; default stack/ of this repository)
  --safety M         space kept free on each side of the car, incl. its width (default 0.8; the
                     params file says 1.0; narrow test tracks need 0.5)
  --open-r PX        remove free-space spikes narrower than 2*PX pixels (lidar rays through gaps;
                     default 5 = 0.25 m at 5 cm)
  --hole-px N        fill holes smaller than N pixels (clutter inside the track; default 60)
  --wall-px N        thicken walls by N pixels before cleaning, so thin ones survive (default 2)
  --no-clean         use the image as it is
  --reverse          drive the other way round
";

struct Img {
    w: usize,
    h: usize,
    d: Vec<u8>,
}

fn disk(r: i64) -> Vec<(i64, i64)> {
    let mut v = Vec::new();
    for dy in -r..=r {
        for dx in -r..=r {
            if dx * dx + dy * dy <= r * r {
                v.push((dx, dy));
            }
        }
    }
    v
}

/// Erosion (`all`) or dilation (any) of a 0/1 mask with a disk.
fn morph(m: &Img, r: i64, erode: bool) -> Img {
    if r <= 0 {
        return Img { w: m.w, h: m.h, d: m.d.clone() };
    }
    let k = disk(r);
    let (w, h) = (m.w as i64, m.h as i64);
    let mut out = vec![0u8; m.d.len()];
    for y in 0..h {
        for x in 0..w {
            let mut hit = erode;
            for &(dx, dy) in &k {
                let (u, v) = (x + dx, y + dy);
                let val = if u < 0 || v < 0 || u >= w || v >= h { 0 } else { m.d[(v * w + u) as usize] };
                if erode && val == 0 {
                    hit = false;
                    break;
                }
                if !erode && val == 1 {
                    hit = true;
                    break;
                }
            }
            out[(y * w + x) as usize] = u8::from(hit);
        }
    }
    Img { w: m.w, h: m.h, d: out }
}

/// 4-connected components of the pixels equal to `val`: (labels, sizes, touches the border).
fn components(m: &Img, val: u8) -> (Vec<u32>, Vec<usize>, Vec<bool>) {
    let mut lab = vec![0u32; m.d.len()];
    let (mut sizes, mut border) = (vec![0usize], vec![false]);
    let mut q = VecDeque::new();
    for start in 0..m.d.len() {
        if m.d[start] != val || lab[start] != 0 {
            continue;
        }
        let id = sizes.len() as u32;
        sizes.push(0);
        border.push(false);
        lab[start] = id;
        q.push_back(start);
        while let Some(i) = q.pop_front() {
            sizes[id as usize] += 1;
            let (x, y) = (i % m.w, i / m.w);
            if x == 0 || y == 0 || x + 1 == m.w || y + 1 == m.h {
                border[id as usize] = true;
            }
            let mut push = |j: usize| {
                if m.d[j] == val && lab[j] == 0 {
                    lab[j] = id;
                    q.push_back(j);
                }
            };
            if x > 0 { push(i - 1); }
            if x + 1 < m.w { push(i + 1); }
            if y > 0 { push(i - m.w); }
            if y + 1 < m.h { push(i + m.w); }
        }
    }
    (lab, sizes, border)
}

/// Free space of the drivable loop: thicker walls, no spikes, the largest free region, small holes filled.
/// Returns the mask (1 = free) and the number of holes left (1 = one infield, a loop).
fn clean(free: &Img, wall_px: i64, open_r: i64, hole_px: usize) -> (Img, usize) {
    let m = morph(free, wall_px, true);
    let m = morph(&morph(&m, open_r, true), open_r, false);
    let (lab, sizes, _) = components(&m, 1);
    let big = (1..sizes.len()).max_by_key(|&i| sizes[i]).unwrap_or(0) as u32;
    let mut out = Img { w: m.w, h: m.h, d: lab.iter().map(|&l| u8::from(l == big && big != 0)).collect() };
    let (hl, hs, hb) = components(&out, 0);
    let mut holes = 0;
    for i in 1..hs.len() {
        if hb[i] {
            continue;
        }
        if hs[i] < hole_px {
            for (p, &l) in out.d.iter_mut().zip(&hl) {
                if l == i as u32 {
                    *p = 1;
                }
            }
        } else {
            holes += 1;
        }
    }
    (out, holes)
}

fn image_path(map_dir: &Path, name: &str) -> Result<PathBuf, String> {
    let yaml = map_dir.join(format!("{name}.yaml"));
    let text = std::fs::read_to_string(&yaml).map_err(|e| format!("{}: {e}", yaml.display()))?;
    let y: serde_yaml::Value = serde_yaml::from_str(&text).map_err(|e| format!("{}: {e}", yaml.display()))?;
    let img = y["image"].as_str().ok_or_else(|| format!("{}: no image", yaml.display()))?;
    Ok(map_dir.join(img))
}

fn sector_files(dir: &Path, n: usize) -> Result<Vec<String>, String> {
    let (h, e) = (n / 2, n.saturating_sub(1));
    let mut made = Vec::new();
    let speed = format!(
        "speed_sector_tuner:\n  ros__parameters:\n    save_params: false\n    global_limit: 1.0\n    n_sectors: 2\n    Sector0:\n      start: 0\n      end: {h}\n      scaling: 1.0\n      only_FTG: false\n      no_FTG: false\n    Sector1:\n      start: {}\n      end: {e}\n      scaling: 1.0\n      only_FTG: false\n      no_FTG: false\n",
        h + 1
    );
    let ot = format!(
        "ot_sector_tuner:\n  ros__parameters:\n    save_params: false\n    n_sectors: 2\n    yeet_factor: 1.25\n    spline_len: 30\n    ot_sector_begin: 0.5\n    Overtaking_sector0:\n      start: 0\n      end: {h}\n      ot_flag: false\n    Overtaking_sector1:\n      start: {}\n      end: {e}\n      ot_flag: false\n",
        h + 1
    );
    for (f, t) in [("speed_scaling.yaml", speed), ("ot_sectors.yaml", ot)] {
        let p = dir.join(f);
        if !p.exists() {
            std::fs::write(&p, t).map_err(|e| format!("{}: {e}", p.display()))?;
            made.push(f.to_string());
        }
    }
    Ok(made)
}

fn run() -> Result<(), String> {
    let mut a = std::env::args().skip(1);
    let (mut maps, mut map, mut root) = (None, None, PathBuf::from(concat!(env!("CARGO_MANIFEST_DIR"), "/../../stack")));
    let (mut safety, mut open_r, mut hole_px, mut wall_px, mut do_clean, mut reverse) = (0.8f64, 5i64, 60usize, 2i64, true, false);
    while let Some(x) = a.next() {
        let mut val = |n: &str| a.next().ok_or_else(|| format!("{n} needs a value\n{USAGE}"));
        let num = |s: String, n: &str| s.parse::<f64>().map_err(|_| format!("{n}: not a number"));
        match x.as_str() {
            "--maps" => maps = Some(PathBuf::from(val("--maps")?)),
            "--map" => map = Some(val("--map")?),
            "--stack-root" => root = PathBuf::from(val("--stack-root")?),
            "--safety" => safety = num(val("--safety")?, "--safety")?,
            "--open-r" => open_r = num(val("--open-r")?, "--open-r")? as i64,
            "--hole-px" => hole_px = num(val("--hole-px")?, "--hole-px")? as usize,
            "--wall-px" => wall_px = num(val("--wall-px")?, "--wall-px")? as i64,
            "--no-clean" => do_clean = false,
            "--reverse" => reverse = true,
            "-h" | "--help" => {
                print!("{USAGE}");
                return Ok(());
            }
            o => return Err(format!("unknown argument {o}\n{USAGE}")),
        }
    }
    let maps = maps.ok_or_else(|| format!("--maps is required\n{USAGE}"))?;
    let map = map.ok_or_else(|| format!("--map is required\n{USAGE}"))?;
    if map.is_empty() || !map.chars().all(|c| c.is_ascii_alphanumeric() || "-_".contains(c)) {
        return Err("map names use letters, digits, - _".into());
    }
    if !(0.2..=2.0).contains(&safety) {
        return Err("--safety: 0.2 to 2.0 m".into());
    }
    let dir = maps.join(&map);
    let t0 = Instant::now();

    // 1. The SLAM image -> the cleaned mask, written as <map>.png (254 free, 0 elsewhere).
    let src = image_path(&dir, &map)?;
    let img = image::open(&src).map_err(|e| format!("{}: {e}", src.display()))?.into_luma8();
    let (w, h) = (img.width() as usize, img.height() as usize);
    let free = Img { w, h, d: img.as_raw().iter().map(|&p| u8::from(p >= 250)).collect() };
    let (mask, holes) = if do_clean { clean(&free, wall_px, open_r, hole_px) } else { (free, usize::MAX) };
    let png = dir.join(format!("{map}.png"));
    if png == src {
        // Keep the SLAM image: write it aside before overwriting.
        let keep = dir.join(format!("{map}_slam.png"));
        if !keep.exists() {
            std::fs::copy(&src, &keep).map_err(|e| format!("{}: {e}", keep.display()))?;
        }
    }
    let out = image::GrayImage::from_raw(w as u32, h as u32, mask.d.iter().map(|&v| if v == 1 { 254 } else { 0 }).collect())
        .ok_or("image size")?;
    out.save(&png).map_err(|e| format!("{}: {e}", png.display()))?;
    println!("cleaned map: {} ({holes} infield hole(s){})", png.display(),
             if do_clean && holes != 1 { "; a loop has exactly one: check the map" } else { "" });

    // 2. The raceline.
    let sm = root.join("stack_master");
    let params_path = sm.join("config/global_planner_params.yaml");
    let text = std::fs::read_to_string(&params_path).map_err(|e| format!("{}: {e}", params_path.display()))?;
    let mut params = PlannerParams::from_ros_yaml(&text)
        .map_err(|e| format!("{}: {e}", params_path.display()))?
        .for_raceline_generator(&map, &dir, false, reverse);
    params.safety_width = safety;
    params.safety_width_sp = safety;
    let input_path = sm.join("config").join(&params.racecar_version);
    let mut planner = GlobalPlanner::new(params, &input_path, &dir).map_err(|e| e.to_string())?;
    let result = planner.global_plan_loop().map_err(|e| format!("raceline: {e} (try a smaller --safety, or clean the map)"))?;
    let json = dir.join("global_waypoints.json");
    result.file.write(&json).map_err(|e| e.to_string())?;
    for wn in &result.warnings {
        println!("{wn}");
    }
    println!("{}", result.file.map_info_str.data.trim());

    // 3. Sector files, when the map has none yet.
    let n = std::fs::read_to_string(&json)
        .ok()
        .and_then(|t| serde_json::from_str::<serde_json::Value>(&t).ok())
        .and_then(|v| v["global_traj_wpnts_iqp"]["wpnts"].as_array().map(Vec::len))
        .unwrap_or(0);
    let made = sector_files(&dir, n)?;
    if !made.is_empty() {
        println!("added {} ({n} waypoints, two sectors)", made.join(", "));
    }
    println!("done in {:.1} s: {}", t0.elapsed().as_secs_f64(), json.display());
    Ok(())
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("error: {e}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clean_keeps_the_loop_and_drops_spikes() {
        // 60x60: a free ring (outer 5..55, inner 20..40 occupied), a 1 px spike out of the ring, a 2x2 clutter hole.
        let (w, h) = (60usize, 60usize);
        let mut d = vec![0u8; w * h];
        for y in 5..55 {
            for x in 5..55 {
                if !(20..40).contains(&x) || !(20..40).contains(&y) {
                    d[y * w + x] = 1;
                }
            }
        }
        for x in 55..59 {
            d[30 * w + x] = 1; // spike through a wall gap
        }
        for (x, y) in [(10, 10), (11, 10), (10, 11), (11, 11)] {
            d[y * w + x] = 0; // clutter
        }
        let (m, holes) = clean(&Img { w, h, d }, 0, 2, 20);
        assert_eq!(holes, 1, "one infield");
        assert_eq!(m.d[30 * w + 57], 0, "spike removed");
        assert_eq!(m.d[10 * w + 10], 1, "clutter filled");
        assert_eq!(m.d[30 * w + 30], 0, "infield kept");
    }
}
