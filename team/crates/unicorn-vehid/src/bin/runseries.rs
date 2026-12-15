//! Debug: time series around a window of a bag: wheel speed, erpm, duty, motor current, battery, IMU a_x (base,
//! 100 ms mean), RC throttle; every `step` seconds.  runseries <bag> <t0> <t1> [step 0.1]
use std::path::Path;
use unicorn_vehid::bag::{self, Cdr};
fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let (t0, t1): (f64, f64) = (a[1].parse().unwrap(), a[2].parse().unwrap());
    let step: f64 = a.get(3).map_or(0.1, |v| v.parse().unwrap());
    let (mut core, mut wheel, mut imu, mut rc) = (vec![], vec![], vec![], vec![]);
    let mut first: Option<f64> = None;
    bag::for_each(Path::new(&a[0]), &["/vesc/sensors/core", "/vesc/odom", "/imu/data", "/vesc/arbiter/state"], |tp, t, m| {
        let f = *first.get_or_insert(t);
        let t = t - f;
        let Some(mut c) = Cdr::new(m) else { return };
        match tp {
            "/vesc/sensors/core" => {
                c.header();
                if let Some(v) = c.f64s(9) {
                    core.push((t, v[2], v[6], v[7], v[8]));
                }
            }
            "/vesc/odom" => {
                c.header();
                c.string();
                c.f64s(43);
                if let Some(v) = c.f64s(1) {
                    wheel.push((t, v[0]));
                }
            }
            "/imu/data" => {
                c.header();
                c.f64s(13);
                c.f64s(3);
                c.f64s(9);
                if let Some(v) = c.f64s(3) {
                    imu.push((t, -v[0])); // nuc14: imu_link is base_link yawed 180 deg
                }
            }
            _ => {
                c.layout();
                let n = c.u32().unwrap_or(0) as usize;
                let v: Vec<i16> = (0..n).filter_map(|_| c.i16()).collect();
                if v.len() >= 4 {
                    rc.push((t, f64::from(v[3]) / 1000.0));
                }
            }
        }
    })
    .unwrap();
    let last = |v: &Vec<(f64, f64)>, t: f64| v.iter().rev().find(|x| x.0 <= t).map_or(f64::NAN, |x| x.1);
    let mean = |v: &Vec<(f64, f64)>, t: f64| {
        let s: Vec<f64> = v.iter().filter(|x| x.0 > t - 0.1 && x.0 <= t).map(|x| x.1).collect();
        s.iter().sum::<f64>() / s.len().max(1) as f64
    };
    println!("    t   wheel   erpm   duty  current  batt   a_x(100ms)  rc_thr");
    let mut t = t0;
    while t <= t1 {
        let c = core.iter().rev().find(|x| x.0 <= t).copied().unwrap_or((0.0, f64::NAN, f64::NAN, f64::NAN, f64::NAN));
        println!("{t:6.2}  {:5.2}  {:6.0}  {:5.2}  {:+6.1}  {:5.2}   {:+6.2}     {:+.2}", last(&wheel, t), c.3, c.2, c.1, c.4, mean(&imu, t), last(&rc, t));
        t += step;
    }
}
