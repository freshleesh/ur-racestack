//! Replays a scenario fixture from `baseline/gen_unicorn_state_machine_fixtures.py`. Shared by the
//! parity test and the timing example.

#![allow(dead_code)]

use serde_json::Value;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use unicorn_core::msgs::{Obstacle, Odom, OtWpntArray, Prediction, PredictionArray};
use unicorn_core::Wpnt;
use unicorn_state_machine::*;

pub fn stack_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../unicorn-racing-stack")
}

pub fn fixtures_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../baseline/fixtures/state_machine")
}

pub fn load_json(name: &str) -> Value {
    let text = std::fs::read(fixtures_dir().join(name))
        .expect("run baseline/gen_unicorn_state_machine_fixtures.py");
    serde_json::from_slice(&text).expect("fixture is valid JSON")
}

/// A number, or the strings the generator uses for values JSON cannot hold.
pub fn num(v: &Value) -> f64 {
    match v {
        Value::Number(n) => n.as_f64().expect("number"),
        Value::String(s) => match s.as_str() {
            "nan" => f64::NAN,
            "inf" => f64::INFINITY,
            "-inf" => f64::NEG_INFINITY,
            other => panic!("not a number: {other}"),
        },
        other => panic!("not a number: {other}"),
    }
}

/// `time_to_float`: the same formula on the same integers as the original.
pub fn time_f(ns: u64) -> f64 {
    (ns / 1_000_000_000) as f64 + (ns % 1_000_000_000) as f64 * 1e-9
}

const FNV_OFFSET: u64 = 0xcbf29ce484222325;
const FNV_PRIME: u64 = 0x100000001b3;

pub fn fnv_floats(values: impl Iterator<Item = f64>, mut h: u64) -> u64 {
    for v in values {
        // Same normalization as the generator: -0.0 becomes 0.0 and NaN is canonical.
        let v = if v.is_nan() { f64::NAN } else { v + 0.0 };
        h = (h ^ v.to_bits()).wrapping_mul(FNV_PRIME);
    }
    h
}

/// All fields but `ax_mps2`, which is compared with a tolerance (see `EL_TOL`).
pub fn hash_wpnts(wpnts: &[Wpnt]) -> u64 {
    fnv_floats(
        wpnts.iter().flat_map(|w| {
            [
                f64::from(w.id),
                w.s_m,
                w.d_m,
                w.x_m,
                w.y_m,
                w.d_right,
                w.d_left,
                w.psi_rad,
                w.kappa_radpm,
                w.vx_mps,
            ]
        }),
        FNV_OFFSET,
    )
}

fn row_to_wpnt(r: &Value) -> Wpnt {
    let f = |i: usize| num(&r[i]);
    Wpnt {
        id: r[0].as_f64().expect("id") as i32,
        s_m: f(1),
        d_m: f(2),
        x_m: f(3),
        y_m: f(4),
        d_right: f(5),
        d_left: f(6),
        psi_rad: f(7),
        kappa_radpm: f(8),
        vx_mps: f(9),
        ax_mps2: f(10),
    }
}

fn rows(v: &Value) -> Vec<Wpnt> {
    v.as_array()
        .expect("rows")
        .iter()
        .map(row_to_wpnt)
        .collect()
}

fn obstacle(o: &Value) -> Obstacle {
    Obstacle {
        id: o["id"].as_i64().expect("id") as i32,
        s_start: num(&o["s_start"]),
        s_end: num(&o["s_end"]),
        x_m: num(&o["x_m"]),
        y_m: num(&o["y_m"]),
        s_center: num(&o["s_center"]),
        d_center: num(&o["d_center"]),
        size: num(&o["size"]),
        vs: num(&o["vs"]),
        is_static: o["is_static"].as_bool().expect("is_static"),
        ..Obstacle::default()
    }
}

fn param_value(v: &Value) -> ParamValue {
    match v {
        Value::Bool(b) => ParamValue::Bool(*b),
        Value::Number(n) if n.is_i64() => ParamValue::Int(n.as_i64().expect("int")),
        Value::Number(n) => ParamValue::Double(n.as_f64().expect("double")),
        Value::String(s) => ParamValue::Str(s.clone()),
        _ => ParamValue::Other,
    }
}

#[derive(Clone, Copy, PartialEq)]
pub enum PathKind {
    Recovery,
    Blended,
    Avoid,
    Static,
    Start,
    Overtake,
}

pub enum Event {
    Odom(Odom),
    Frenet(Odom),
    Obstacles(Vec<Obstacle>),
    Pred(PredictionArray),
    Path(PathKind, Option<usize>, f64),
    SaveStart,
    Vesc(f64),
    SetParam(String, ParamValue),
    Sector(String, String, ParamValue),
    Gb(f64, f64),
    Og(f64),
    Ego(usize),
    Merger(Vec<f32>),
    ForceTrailing(bool),
    FailTrailing(bool),
}

pub struct Tick {
    pub now: f64,
    pub events: Vec<Event>,
}

fn parse_event(e: &Value) -> Event {
    let path = |kind| {
        let p = e["path"].as_u64().map(|v| v as usize);
        Event::Path(kind, p, time_f(e["stamp"].as_u64().expect("stamp")))
    };
    match e["cb"].as_str().expect("cb") {
        "odom" => Event::Odom(Odom {
            x: num(&e["x"]),
            y: num(&e["y"]),
            yaw: num(&e["yaw"]),
            ..Odom::default()
        }),
        "frenet" => Event::Frenet(Odom {
            x: num(&e["s"]),
            y: num(&e["d"]),
            vx: num(&e["vs"]),
            ..Odom::default()
        }),
        "obstacles" => Event::Obstacles(
            e["obs"]
                .as_array()
                .expect("obs")
                .iter()
                .map(obstacle)
                .collect(),
        ),
        "pred" => Event::Pred(PredictionArray {
            id: e["id"].as_i64().expect("id") as i32,
            dt: num(&e["dt"]),
            predictions: e["preds"]
                .as_array()
                .expect("preds")
                .iter()
                .map(|p| Prediction {
                    pred_s: num(&p[0]),
                    pred_d: num(&p[1]),
                    ..Prediction::default()
                })
                .collect(),
        }),
        "recovery" => path(PathKind::Recovery),
        "blended" => path(PathKind::Blended),
        "avoid" => path(PathKind::Avoid),
        "static" => path(PathKind::Static),
        "start" => path(PathKind::Start),
        "overtake" => path(PathKind::Overtake),
        "save_start" => Event::SaveStart,
        "vesc" => Event::Vesc(num(&e["v"])),
        "set_param" => Event::SetParam(
            e["name"].as_str().expect("name").into(),
            param_value(&e["value"]),
        ),
        "sector" => Event::Sector(
            e["node"].as_str().expect("node").into(),
            e["name"].as_str().expect("name").into(),
            param_value(&e["value"]),
        ),
        "gb" => Event::Gb(
            time_f(e["stamp"].as_u64().expect("stamp")),
            e.get("scale").map_or(1.0, num),
        ),
        "og" => Event::Og(num(&e["vx_max"])),
        "ego" => Event::Ego(e["n"].as_u64().expect("n") as usize),
        "merger" => Event::Merger(
            e["data"]
                .as_array()
                .expect("data")
                .iter()
                .map(|v| num(v) as f32)
                .collect(),
        ),
        "force_trailing" => Event::ForceTrailing(e["data"].as_bool().expect("data")),
        "fail_trailing" => Event::FailTrailing(e["data"].as_bool().expect("data")),
        other => panic!("unknown event {other}"),
    }
}

/// Stands in for `vel_planner`: checks the inputs of each call and returns the output recorded from
/// the real `calc_vel_profile`.
#[derive(Clone)]
pub struct VelOutput {
    el: Vec<f64>,
    vx: Vec<f64>,
}

/// `np.linalg.norm` goes through a BLAS dot product, which can differ from `sqrt(x*x + y*y)` by one
/// ulp, so segment lengths are compared with a tolerance instead of bit for bit.
const EL_TOL: f64 = 1e-12;

pub struct ReplayVel {
    calls: Vec<(u64, f64, f64, f64, usize)>,
    table: Arc<Vec<VelOutput>>,
    next: usize,
    pub errors: Arc<Mutex<Vec<String>>>,
}

impl VelocityPlanner for ReplayVel {
    fn calc_vel_profile(
        &mut self,
        req: &VelProfileRequest,
        out: &mut Vec<f64>,
    ) -> Result<(), VelPlanError> {
        let Some(&(kh, vs, ve, sf, idx)) = self.calls.get(self.next) else {
            self.errors
                .lock()
                .expect("lock")
                .push(format!("extra vel call {}", self.next));
            return Err(VelPlanError("extra call".into()));
        };
        let got_k = fnv_floats(req.kappa.iter().copied(), FNV_OFFSET);
        let rec = &self.table[idx];
        let el_ok = req.el_lengths.len() == rec.el.len()
            && req
                .el_lengths
                .iter()
                .zip(&rec.el)
                .all(|(a, b)| (a - b).abs() <= EL_TOL);
        if got_k != kh || !el_ok || req.v_start != vs || req.v_end != ve || req.safety_factor != sf
        {
            self.errors.lock().expect("lock").push(format!(
                "vel call {}: kappa {} el {} v_start {} vs {} v_end {} vs {} sf {} vs {}",
                self.next,
                got_k == kh,
                el_ok,
                req.v_start,
                vs,
                req.v_end,
                ve,
                req.safety_factor,
                sf
            ));
        }
        self.next += 1;
        out.extend_from_slice(&rec.vx);
        Ok(())
    }
}

pub struct Scenario {
    pub name: String,
    pub doc_expected: Vec<Value>,
    pub saved_params: Value,
    params_yaml: String,
    speed_yaml: String,
    ot_yaml: String,
    real_vel: bool,
    overtake_path: usize,
    paths: Vec<Vec<Wpnt>>,
    gb: Vec<Wpnt>,
    pub ticks: Vec<Tick>,
    calls: Vec<(u64, f64, f64, f64, usize)>,
    table: Arc<Vec<VelOutput>>,
}

pub fn load_scenario(name: &str, gb: &[Wpnt]) -> Scenario {
    let doc = load_json(&format!("{name}.json"));
    let cfg = &doc["config"];
    // Base yaml with the scenario's overrides, through the real parser.
    let base =
        std::fs::read_to_string(stack_dir().join("stack_master/config/state_machine_params.yaml"))
            .expect("params yaml");
    let mut y: serde_yaml::Value = serde_yaml::from_str(&base).expect("yaml");
    if let Some(over) = cfg["params"].as_object() {
        for (k, v) in over {
            y["state_machine"]["ros__parameters"][k.as_str()] =
                serde_yaml::to_value(v).expect("value");
        }
    }
    let ticks = doc["ticks"]
        .as_array()
        .expect("ticks")
        .iter()
        .map(|t| Tick {
            now: time_f(t["ns"].as_u64().expect("ns")),
            events: t["ev"]
                .as_array()
                .expect("ev")
                .iter()
                .map(parse_event)
                .collect(),
        })
        .collect();
    let calls = doc["vel_calls"]
        .as_array()
        .expect("vel_calls")
        .iter()
        .map(|c| {
            (
                u64::from_str_radix(c[0].as_str().expect("hash"), 16).expect("hex"),
                num(&c[1]),
                num(&c[2]),
                num(&c[3]),
                c[4].as_u64().expect("index") as usize,
            )
        })
        .collect();
    let table = doc["vel_table"]
        .as_array()
        .expect("vel_table")
        .iter()
        .map(|r| {
            let list = |key: &str| r[key].as_array().expect("list").iter().map(num).collect();
            VelOutput {
                el: list("el"),
                vx: list("vx"),
            }
        })
        .collect();
    Scenario {
        name: name.to_string(),
        doc_expected: doc["expected"].as_array().expect("expected").clone(),
        saved_params: doc["saved_params"].clone(),
        params_yaml: serde_yaml::to_string(&y).expect("yaml"),
        speed_yaml: cfg["speed_yaml"].as_str().expect("speed").into(),
        ot_yaml: cfg["ot_yaml"].as_str().expect("ot").into(),
        real_vel: cfg["real_vel"].as_bool().expect("real_vel"),
        overtake_path: cfg["overtake_path"].as_u64().expect("overtake_path") as usize,
        paths: doc["paths"]
            .as_array()
            .expect("paths")
            .iter()
            .map(rows)
            .collect(),
        gb: gb.to_vec(),
        ticks,
        calls,
        table: Arc::new(table),
    }
}

pub fn load_gb() -> (Vec<Wpnt>, Vec<String>) {
    let common = load_json("common.json");
    let names = common["scenarios"]
        .as_array()
        .expect("scenarios")
        .iter()
        .map(|s| s.as_str().expect("name").to_string())
        .collect();
    (rows(&common["gb_rows"]), names)
}

pub const T0: f64 = 1000.0;

impl Scenario {
    pub fn params_yaml(&self) -> &str {
        &self.params_yaml
    }

    /// The machine after the start-up messages the original's `__init__` waits for.
    pub fn build(&self) -> (StateMachine, Arc<Mutex<Vec<String>>>) {
        let params = StateMachineParams::from_ros_yaml(&self.params_yaml).expect("params");
        let planners = PlannerSet::load_dir(stack_dir().join("state_machine/config/planners"))
            .expect("planners");
        let (vehicle, errors, velocity): (_, _, Option<Box<dyn VelocityPlanner>>) = {
            let errors = Arc::new(Mutex::new(Vec::new()));
            if self.real_vel {
                let v = VehicleParams::load(
                    stack_dir().join("stack_master/config/CAR/racecar_f110.ini"),
                )
                .expect("ini");
                let r = ReplayVel {
                    calls: self.calls.clone(),
                    table: Arc::clone(&self.table),
                    next: 0,
                    errors: Arc::clone(&errors),
                };
                (v, errors, Some(Box::new(r)))
            } else {
                (VehicleParams::default(), errors, None)
            }
        };
        let sectors =
            Sectors::from_yaml(Some(&self.speed_yaml), Some(&self.ot_yaml)).expect("sectors");
        let mut sm =
            StateMachine::new(params, planners, vehicle, sectors, velocity).expect("machine");
        sm.glb_wpnts_cb(WpntArray {
            stamp: T0,
            wpnts: Arc::new(self.gb.clone()),
        })
        .expect("global waypoints");
        sm.overtake_cb(self.paths[self.overtake_path].clone());
        (sm, errors)
    }

    pub fn apply(&self, sm: &mut StateMachine, tick: &Tick) {
        for e in &tick.events {
            match e {
                Event::Odom(o) => sm.odom_cb(o),
                Event::Frenet(o) => sm.frenet_pose_cb(o),
                Event::Obstacles(o) => sm.obstacle_perception_cb(o.clone()),
                Event::Pred(p) => sm.obstacle_prediction_cb(p.clone()),
                Event::Path(kind, path, stamp) => {
                    let wpnts = path.map_or_else(Vec::new, |p| self.paths[p].clone());
                    let stamp = *stamp;
                    let ot = |wpnts| OtWpntArray {
                        stamp,
                        wpnts,
                        ..OtWpntArray::default()
                    };
                    let plain = |wpnts| WpntArray {
                        stamp,
                        wpnts: Arc::new(wpnts),
                    };
                    match kind {
                        PathKind::Recovery => sm.recovery_wpnts_cb(plain(wpnts), tick.now),
                        PathKind::Blended => sm.ot_blended_recovery_cb(plain(wpnts), tick.now),
                        PathKind::Avoid => sm.avoidance_cb(ot(wpnts)),
                        PathKind::Static => sm.static_avoidance_cb(ot(wpnts)),
                        PathKind::Start => sm.start_wpnts_cb(ot(wpnts)),
                        PathKind::Overtake => sm.overtake_cb(wpnts),
                    }
                }
                Event::SaveStart => sm.save_start_traj_cb(tick.now),
                Event::Vesc(v) => sm.vesc_state_cb(*v),
                Event::SetParam(n, v) => sm.set_param(n, v.clone()).expect("param in range"),
                Event::Sector(node, name, v) => {
                    sm.sector_param_event(node, &[(name.clone(), v.clone())])
                }
                Event::Gb(stamp, scale) => {
                    let mut wpnts = self.gb.clone();
                    for w in &mut wpnts {
                        w.vx_mps *= scale;
                    }
                    sm.glb_wpnts_cb(WpntArray {
                        stamp: *stamp,
                        wpnts: Arc::new(wpnts),
                    })
                    .expect("global waypoints")
                }
                Event::Og(vx) => sm.glb_wpnts_og_cb(&[
                    Wpnt {
                        vx_mps: *vx,
                        ..Wpnt::default()
                    },
                    Wpnt {
                        vx_mps: 1.0,
                        ..Wpnt::default()
                    },
                ]),
                Event::Ego(n) => sm.ego_prediction_cb(PredictionArray {
                    predictions: vec![Prediction::default(); *n],
                    ..PredictionArray::default()
                }),
                Event::Merger(d) => sm.merger_cb(d.clone()),
                Event::ForceTrailing(b) => sm.force_trailing_cb(*b),
                Event::FailTrailing(b) => sm.fail_trailing_cb(*b),
            }
        }
    }
}
