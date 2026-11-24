//! The two drivers: `next` (planner + tracker + safety filter) and `safe` (any zoo driver
//! behind the safety filter).

use crate::filter::{DelayModel, SafetyFilter, Verdict};
use crate::lattice::{Lattice, Plan};
use crate::line::{build_raceline, Line};
use crate::physics::{Derived, Knobs, Physical};
use crate::predict::SpeedCheck;
use crate::sampling::Sampler;
use crate::world::{pose_at_scan, Persist, World};
use std::collections::HashMap;
use std::sync::{Arc, Mutex, OnceLock};
use unicorn_core::math::wrap_angle;
use unicorn_core::msgs::{AckermannCmd, Obstacle};
use unicorn_core::Wpnt;
use unicorn_sim::GridMap;
use unicorn_zoo::{Behaviour, Detector, Diagnostics, Driver, LocalPlan, Obs, Policy, SlotCtx};

/// Racelines are pure functions of (track, map, vehicle, knobs): computed once per process.
/// Runs the detector with the pose at the scan's own time (back-propagated to the scan
/// stamp). The detector (abd_kf) transforms the scan with the pose it is given; with a scan
/// older than the pose (a slower lidar, transport delay) a re-used scan is otherwise placed
/// with the ego's newer pose, objects move with the ego between scans, and their tracked
/// speed is wrong. The time stays `obs.stamp`: the tracker runs on its own 25 ms timer and
/// re-uses the last measurement between scans, as on the stack (giving it the scan stamp
/// throttles that timer to the scan rate, with the 25 ms step unchanged: speeds 4× high
/// at 10 Hz).
fn detect_at_scan_time(det: &mut dyn Detector, obs: &Obs, out: &mut Vec<Obstacle>) {
    if (obs.odom.stamp - obs.scan.stamp).abs() < 1e-9 || !obs.scan.stamp.is_finite() {
        det.detect(obs, out);
        return;
    }
    let od = pose_at_scan(obs.odom, obs.scan);
    let dt = obs.odom.stamp - od.stamp;
    let v = obs.odom.vx.hypot(obs.odom.vy);
    let o2 = Obs {
        stamp: obs.stamp,
        odom: &od,
        frenet: obs.frenet.map(|mut f| {
            f.s -= v * dt;
            f
        }),
        scan: obs.scan,
        refline: obs.refline,
        obstacles: obs.obstacles,
        steer: obs.steer,
        truth: obs.truth,
    };
    det.detect(&o2, out);
}

/// Reverse attempts per stuck event before the car stays stopped: one per approach the
/// planner gets after backing out (three headings at most).
const REVERSE_ATTEMPTS: usize = 3;

fn raceline_cached(ctx: &SlotCtx, p: &Physical, d: &Derived, optimise: bool) -> Option<Line> {
    static CACHE: OnceLock<Mutex<HashMap<String, Line>>> = OnceLock::new();
    let w = &ctx.refline.wpnts;
    let key = format!(
        "{}|{}|{:.6}|{:.6}|{:.6}|{:.6}|{}|{:.4}|{:.4}|{:.3}",
        ctx.track_name,
        w.len(),
        w[0].x_m,
        w[0].y_m,
        d.a_tot,
        d.wall_clear,
        optimise,
        p.veh.width,
        p.wheelbase,
        p.v_cap
    );
    let cache = CACHE.get_or_init(|| Mutex::new(HashMap::new()));
    if let Some(l) = cache.lock().ok().and_then(|c| c.get(&key).cloned()) {
        return Some(l);
    }
    let l = build_raceline(w, ctx.prior_map, p, d, optimise)?;
    if let Ok(mut c) = cache.lock() {
        c.insert(key, l.clone());
    }
    Some(l)
}

/// Telemetry mode of a plan label.
fn mode_of(label: &str) -> &'static str {
    match label.split_whitespace().next().unwrap_or("") {
        "L" => "PASS_L",
        "R" => "PASS_R",
        "FOLLOW" => "FOLLOW",
        "CRAWL" => "CRAWL",
        "LINE" => "LINE",
        "MPPI" => "MPPI",
        _ => "RACE",
    }
}

fn debug_enabled() -> bool {
    static ON: OnceLock<bool> = OnceLock::new();
    *ON.get_or_init(|| std::env::var_os("NEXT_DEBUG").is_some())
}

fn xy_of(path: &[crate::lattice::Sample]) -> Vec<[f64; 2]> {
    path.iter().map(|q| [q.x, q.y]).collect()
}

/// Which online planner `next` runs.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PlannerKind {
    /// Frenet lattice with progress objective (`lattice.rs`).
    Lattice,
    /// Sampling-based (MPPI-style) optimiser with the same objective (`sampling.rs`).
    Sampling,
    /// Raceline only, no obstacle handling (ablation).
    Raceline,
    /// The raceline as the plan, without the lattice (tracker tests).
    Line,
}

pub struct NextPolicy {
    pub knobs: Knobs,
    pub use_filter: bool,
    /// Online actuation-delay identification (default on; off = the platform's own
    /// one-period delay, the behaviour before round 4).
    pub delay_id: bool,
    /// Actuation model of that identification (default `Pure`, as before).
    pub delay_model: DelayModel,
    /// Localization σ [m] (a measured physical parameter, [`Physical::loc_sigma`]).
    pub loc_sigma: f64,
    /// Operational speed cap [m/s] for staged bring-up (not a tuning knob; `INFINITY`
    /// off). It caps the speed profile and plans only ([`Physical::v_cap`]).
    pub v_cap: f64,
    /// Measured speed-loop gains [1/s] (`1 / τ` of a first-order fit to speed steps,
    /// accelerating and braking); `None`: the sim's law ([`Physical::new`]).
    pub kp: (Option<f64>, Option<f64>),
    persist: Persist,
    speed_check: SpeedCheck,
    stuck_ticks: usize,
    /// Consecutive ticks the safety filter has overridden the plan.
    override_ticks: usize,
    reverse_ticks: usize,
    rev_used: f64,
    rev_attempts: usize,
    stuck_s: Option<f64>,
    /// Operational switch for the stuck and deadlock reverse escapes (not a tuning knob;
    /// REAL_CAR.md stage 3 starts with it off).
    pub reverse_escape: bool,
    pub planner: PlannerKind,
    detector: Box<dyn Detector>,
    dets: Vec<Obstacle>,
    p: Option<Physical>,
    dv: Option<Derived>,
    line: Option<Line>,
    lattice: Lattice,
    sampler: Sampler,
    filter: Option<SafetyFilter>,
    map: Option<Arc<GridMap>>,
    laser_x: f64,
    hint: Option<usize>,
    plan: LocalPlan,
    predicted: Vec<[f64; 2]>,
    events: Vec<(String, String)>,
    error: Option<String>,
    was_intervening: bool,
    last_label: String,
    seq: u64,
    /// Tracking error statistics: Σe², max |e|, ticks (e = lateral distance from the
    /// previous tick's planned path at the car's `s`).
    trk: (f64, f64, usize),
    prev_path: Vec<(f64, f64)>,
}

impl NextPolicy {
    pub fn new(
        knobs: Knobs,
        use_filter: bool,
        planner: PlannerKind,
        det: Box<dyn Detector>,
    ) -> Self {
        Self {
            knobs,
            use_filter,
            delay_id: true,
            delay_model: DelayModel::Pure,
            loc_sigma: crate::physics::LOC_SIGMA,
            v_cap: f64::INFINITY,
            kp: (None, None),
            persist: Persist::default(),
            speed_check: SpeedCheck::default(),
            stuck_ticks: 0,
            override_ticks: 0,
            reverse_ticks: 0,
            rev_used: 0.0,
            rev_attempts: 0,
            stuck_s: None,
            reverse_escape: true,
            planner,
            detector: det,
            dets: Vec::new(),
            p: None,
            dv: None,
            line: None,
            lattice: Lattice::default(),
            sampler: Sampler::default(),
            filter: None,
            map: None,
            laser_x: 0.27,
            hint: None,
            plan: LocalPlan::default(),
            predicted: Vec::new(),
            events: Vec::new(),
            error: None,
            was_intervening: false,
            last_label: String::new(),
            seq: 0,
            trk: (0.0, 0.0, 0),
            prev_path: Vec::new(),
        }
    }

    /// The raceline in use (after `reset`).
    pub fn line(&self) -> Option<&Line> {
        self.line.as_ref()
    }

    fn steer(&self, obs: &Obs, path: &[crate::lattice::Sample]) -> f64 {
        let p = self.p.expect("reset");
        let o = obs.odom;
        let v = o.vx.hypot(o.vy);
        // Pose after the steering delay.
        let (sy, cy) = o.yaw.sin_cos();
        let (x, y) = (o.x + v * cy * p.steer_delay, o.y + v * sy * p.steer_delay);
        // Pure pursuit (Coulter 1992) on the plan, look-ahead `v · lookahead_t` (steering
        // slew time plus delay), at least two wheelbases. It looks at a point at the
        // target offset, so it moves the car even though each plan starts at the car.
        let dv = self.dv.expect("reset");
        // Look-ahead time: steering slew to full lock plus the (identified) actuation delay.
        let t_la = p.veh.s_max / p.veh.sv_max + p.steer_delay;
        let ld = (v * t_la).max(dv.lookahead_min);
        let mut target = path.last().map(|q| [q.x, q.y]).unwrap_or([x, y]);
        let mut i0 = 0;
        let mut best = f64::INFINITY;
        for (i, q) in path.iter().enumerate().take(path.len().min(40)) {
            let dd = (q.x - x).hypot(q.y - y);
            if dd < best {
                best = dd;
                i0 = i;
            }
        }
        for q in &path[i0..] {
            if (q.x - x).hypot(q.y - y) >= ld {
                target = [q.x, q.y];
                break;
            }
        }
        p.pursuit(x, y, o.yaw, v, target)
    }

    fn speed_cmd(&self, v: f64, plan: &Plan) -> f64 {
        let p = self.p.expect("reset");
        let (Some(a), Some(_)) = (plan.roll.first(), plan.roll.get(1)) else {
            return 0.0;
        };
        // Speed commands act (D − 1) control periods late (DESIGN §11): command the
        // acceleration the plan wants that much later, over the next rollout step.
        let lag = (p.steer_delay - p.dt).max(0.0);
        let k = plan
            .roll
            .iter()
            .position(|q| q.t >= lag)
            .unwrap_or(0)
            .min(plan.roll.len() - 2);
        let (a, b) = if lag > 0.0 {
            (&plan.roll[k], &plan.roll[k + 1])
        } else {
            (a, &plan.roll[1])
        };
        let a_des = (b.v - a.v) / (b.t - a.t).max(1e-3);
        let kp = if a_des >= 0.0 { p.kp_acc } else { p.kp_brake };
        // Through a first-order speed loop: `v + a/kp` commands the measured speed while
        // cruising, so a speed reading 3 % fast drove 7 % faster (A/B: `NEXT_SPEED=plan`
        // caps it at the plan's speed limit).
        let u = (v + a_des / kp).max(0.0);
        if std::env::var("NEXT_SPEED").as_deref() == Ok("plan") {
            // Never above the plan's own speed limit at the delayed time: that limit does
            // not depend on the measured speed, so a speed reading high can only make the
            // car slower, not faster.
            // The cap is the raceline's speed profile at the delayed position (with the
            // plan's own limits when lower), plus the plan's acceleration feed-forward, so
            // it binds only while cruising or when the measured speed reads high.
            let lim = plan
                .v_lim
                .get(k + 1)
                .copied()
                .unwrap_or(f64::INFINITY)
                .max(self.line.as_ref().map_or(0.0, |l| l.v_at(b.s)));
            u.min(lim + a_des.max(0.0) / kp)
        } else {
            u
        }
    }
}

impl Policy for NextPolicy {
    fn name(&self) -> &'static str {
        match (self.planner, self.use_filter) {
            (PlannerKind::Lattice, true) => "next",
            (PlannerKind::Lattice, false) => "next_nofilter",
            (PlannerKind::Sampling, true) => "next_sampling",
            (PlannerKind::Sampling, false) => "next_sampling_nofilter",
            (PlannerKind::Raceline, true) => "next_raceline",
            (PlannerKind::Raceline, false) => "next_raceline_nofilter",
            (PlannerKind::Line, true) => "next_line",
            (PlannerKind::Line, false) => "next_line_nofilter",
        }
    }

    fn reset(&mut self, ctx: &SlotCtx) {
        let mut p = Physical::new(ctx.vehicle, ctx.dt, ctx.laser_x);
        p.loc_sigma = self.loc_sigma;
        p.v_cap = self.v_cap;
        if let Some(k) = self.kp.0 {
            p.kp_acc = k;
        }
        if let Some(k) = self.kp.1 {
            p.kp_brake = k;
        }
        self.persist = Persist::default();
        self.speed_check = SpeedCheck::default();
        self.stuck_ticks = 0;
        self.override_ticks = 0;
        self.reverse_ticks = 0;
        self.rev_used = 0.0;
        self.rev_attempts = 0;
        self.stuck_s = None;
        let dv = Derived::new(&p, &self.knobs);
        self.map = ctx.prior_map.map(|m| Arc::new(m.clone()));
        self.detector.reset(ctx);
        self.dets.clear();
        self.laser_x = ctx.laser_x;
        self.hint = None;
        self.lattice.reset();
        self.lattice.tol =
            2.0 * crate::filter::RANGE_NOISE + 0.5 * ctx.prior_map.map_or(0.05, |m| m.resolution);
        self.sampler.reset(ctx.seed);
        self.events.clear();
        self.was_intervening = false;
        self.error = None;
        match raceline_cached(ctx, &p, &dv, true) {
            Some(line) => {
                let dv = dv.with_top_speed(&p, line.v_top());
                self.filter = self.use_filter.then(|| {
                    let mut f = SafetyFilter::new(p, dv, self.map.clone(), Some(line.clone()));
                    f.set_delay_id(self.delay_id);
                    if self.delay_model != DelayModel::Pure {
                        f.set_delay_model(self.delay_model);
                    }
                    f.reverse_escape = self.reverse_escape;
                    f
                });
                if let Some(path) = std::env::var_os("NEXT_DUMP_LINE") {
                    let mut out = String::from("x,y,psi,kappa,v,lo,hi,wall\n");
                    for i in 0..line.n() {
                        out += &format!(
                            "{},{},{},{},{},{},{},{}\n",
                            line.x[i],
                            line.y[i],
                            line.psi[i],
                            line.kappa[i],
                            line.v[i],
                            line.lo[i],
                            line.hi[i],
                            ctx.prior_map
                                .map_or(-1.0, |m| m.distance_at(line.x[i], line.y[i]))
                        );
                    }
                    let _ = std::fs::write(path, out);
                }
                self.line = Some(line);
                self.dv = Some(dv);
            }
            None => {
                self.error = Some("raceline optimisation failed".into());
                self.line = None;
                self.dv = Some(dv);
            }
        }
        self.p = Some(p);
    }

    fn act(&mut self, obs: &Obs) -> AckermannCmd {
        let mut cmd = AckermannCmd::default();
        // The actuation delay identified by the filter (≥ the platform's own).
        if let (Some(f), Some(pp)) = (&self.filter, self.p.as_mut()) {
            pp.steer_delay = f.delay();
        }
        let (Some(line), Some(p), Some(dv)) = (self.line.as_ref(), self.p, self.dv) else {
            return cmd;
        };
        detect_at_scan_time(self.detector.as_mut(), obs, &mut self.dets);
        let o = obs.odom;
        let v = o.vx.hypot(o.vy);
        let (s, d, i) = line.project(o.x, o.y, self.hint, 60);
        self.hint = Some(i);
        let e_psi = wrap_angle(o.yaw - line.psi_at(s));
        if self.prev_path.len() > 2 {
            let r0 = line.ds_between(self.prev_path[0].0, s);
            let f = r0 / line.ds;
            if f >= 0.0 && (f as usize) + 1 < self.prev_path.len() {
                let i = f as usize;
                let t = f - i as f64;
                let dp = self.prev_path[i].1 + (self.prev_path[i + 1].1 - self.prev_path[i].1) * t;
                let e = (d - dp).abs();
                self.trk.0 += e * e;
                self.trk.1 = self.trk.1.max(e);
                self.trk.2 += 1;
            }
        }
        let reach = (line.v_top().max(v) * dv.horizon + 2.0 * dv.front + 2.0)
            .max(v * (v / p.veh.a_max + 0.5) + 2.0);
        let dets = self
            .speed_check
            .apply(&self.dets, obs.scan.stamp, obs.refline);
        let world = World::build(
            Some(line),
            self.map.as_deref(),
            o,
            obs.scan,
            self.laser_x,
            &dets,
            dv.half_l,
            dv.half_w,
            reach,
            Some(obs.refline),
            self.loc_sigma,
            Some(&mut self.persist),
        );
        let empty = World::default();
        let plan_world = if self.planner == PlannerKind::Raceline {
            &empty
        } else {
            &world
        };
        self.lattice.override_s = self.override_ticks as f64 * p.dt;
        self.lattice.delay_s = p.steer_delay;
        let plan = match self.planner {
            PlannerKind::Lattice | PlannerKind::Raceline => self.lattice.plan(
                line,
                &p,
                &dv,
                self.knobs.margin,
                s,
                d,
                e_psi,
                v,
                o.yaw_rate,
                plan_world,
            ),
            PlannerKind::Line => Lattice::line_plan(line, &p, &dv, s, v),
            PlannerKind::Sampling => {
                self.sampler
                    .plan(line, &p, &dv, self.knobs.margin, s, d, e_psi, v, plan_world)
            }
        };
        cmd.steering_angle = self.steer(obs, &plan.path);
        self.prev_path.clear();
        if plan.path.len() > 1
            && (line.ds_between(plan.path[0].s, plan.path[1].s) - line.ds).abs() < 1e-6
        {
            self.prev_path.extend(plan.path.iter().map(|q| (q.s, q.d)));
        }
        cmd.speed = self.speed_cmd(v, &plan);
        // Stuck: stopped with no feasible plan for over a second (e.g. nose-in behind a box
        // at a heading no candidate recovers from). Back out: reverse slowly and straight
        // (a steered reverse swings the nose into the object), then plan again. Per stuck
        // event at most `REVERSE_ATTEMPTS` attempts and `filter::REVERSE_MAX` in total;
        // then the car stays stopped. The event ends only once the car has made progress
        // (two car lengths past where it got stuck). The safety filter certifies each
        // reverse command only into known-free space (`SafetyFilter::reverse_known_free`).
        if let Some(s_stuck) = self.stuck_s {
            if line.ds_between(s_stuck, s) > 2.0 * (dv.front + dv.rear) {
                self.stuck_s = None;
                self.rev_used = 0.0;
                self.rev_attempts = 0;
            }
        }
        if !plan.feasible && v.abs() < 0.1 && self.reverse_ticks == 0 {
            self.stuck_ticks += 1;
        } else if plan.feasible {
            self.stuck_ticks = 0;
        }
        if self.stuck_ticks as f64 * p.dt > 1.0 {
            self.stuck_ticks = 0;
            // Never without the safety filter: it is what certifies the reverse.
            if self.reverse_escape
                && self.filter.is_some()
                && self.rev_attempts < REVERSE_ATTEMPTS
                && self.rev_used < crate::filter::REVERSE_MAX
            {
                self.rev_attempts += 1;
                self.stuck_s.get_or_insert(s);
                self.reverse_ticks = (1.0 / p.dt).round() as usize;
            }
        }
        if self.reverse_ticks > 0 {
            self.reverse_ticks -= 1;
            self.rev_used += v.abs() * p.dt;
            if self.rev_used >= crate::filter::REVERSE_MAX {
                self.reverse_ticks = 0;
            } else {
                cmd.steering_angle = 0.0;
                cmd.speed = -0.5;
            }
        }
        // Never faster than the friction budget allows for the curvature now commanded
        // (the tracker may need more than the plan when the car is off the plan); slow
        // down no faster than the yaw-stable braking limit.
        let k_cmd = cmd.steering_angle.tan().abs() / p.wheelbase;
        if k_cmd > 1e-6 {
            let v_k = (dv.a_tot / k_cmd).sqrt();
            let floor = v - p.brake_limit(v, dv.a_brake, dv.stab_frac) / p.kp_brake;
            cmd.speed = cmd.speed.min(v_k.max(floor));
        }
        let mut verdict = Verdict::default();
        if let Some(f) = self.filter.as_mut() {
            let (c, vd) = f.filter(o, obs.steer, &world, cmd);
            cmd = c;
            verdict = vd;
        }
        if verdict.intervened && !self.was_intervening {
            self.events.push((
                "filter".into(),
                format!(
                    "safety filter: override (amount {:.0}{}) at v {:.1}",
                    verdict.amount,
                    if verdict.unsafe_all {
                        ", no safe command"
                    } else {
                        ""
                    },
                    v
                ),
            ));
        }
        self.override_ticks = if verdict.intervened {
            self.override_ticks + 1
        } else {
            0
        };
        self.was_intervening = verdict.intervened;
        if plan.label != self.last_label {
            self.last_label = plan.label.clone();
        }
        // Telemetry.
        self.seq += 1;
        // Mode only (numbers go to the metrics stream): RACE, FOLLOW, PASS_L, PASS_R.
        let mode = if plan.crawl {
            "CRAWL"
        } else {
            mode_of(&plan.label)
        };
        let mode = if cmd.speed < 0.0 { "REVERSE" } else { mode };
        let mut state = if verdict.intervened {
            format!("{mode}|FILTER")
        } else {
            mode.to_string()
        };
        if debug_enabled() {
            let ags: Vec<String> = world
                .agents
                .iter()
                .map(|a| {
                    format!(
                        "{:.1}/{:.2}/{:.1}/{:.2}@1s:{:.1}/{:.2}/{:.1}",
                        a.s,
                        a.d,
                        a.vs,
                        a.half_w,
                        a.s_at(1.0),
                        a.d_at(1.0),
                        a.v_at(1.0)
                    )
                })
                .collect();
            let back = line.xy(s, d);
            let (lo_b, hi_b) = line.bounds_at(s);
            let nst: usize = world.bins.values().map(|v| v.len()).sum();
            let mut sp: Vec<(f64, f64)> = world.bins.values().flatten().copied().collect();
            sp.sort_by(|a, b| a.0.total_cmp(&b.0));
            let sp: Vec<String> = sp
                .iter()
                .step_by(4)
                .map(|q| format!("{:.1}/{:.2}", q.0, q.1))
                .collect();
            let nst = format!("{nst}[{}]", sp.join(" "));
            state = format!(
                "{state} lohi=({lo_b:.2},{hi_b:.2}) nst={nst} xy=({:.2},{:.2}) back=({:.2},{:.2}) s={s:.2} d={d:.2} ep={e_psi:.2} dT={:.2} prog={:.2} feas={} n={} rej={:?} vend={:.1} ag=[{}]",
                o.x,
                o.y,
                back[0],
                back[1],
                plan.d_target,
                plan.progress,
                plan.feasible,
                self.lattice.candidates_evaluated,
                self.lattice.rejected,
                plan.roll.last().map_or(0.0, |q| q.v),
                ags.join(" ")
            );
        }
        let pred: Vec<[f64; 2]> = world
            .agents
            .iter()
            .filter(|a| {
                let r = line.ds_between(s, a.s);
                r > -1.0 && r < 15.0
            })
            .min_by(|a, b| {
                line.ds_between(s, a.s)
                    .abs()
                    .total_cmp(&line.ds_between(s, b.s).abs())
            })
            .map(|a| {
                (0..=10)
                    .map(|k| {
                        let t = dv.horizon * k as f64 / 10.0;
                        line.xy(a.s_at(t), a.d_at(t))
                    })
                    .collect()
            })
            .unwrap_or_default();
        self.plan.wpnts.clear();
        let v_next = plan.roll.get(1).map_or(v, |q| q.v);
        self.plan
            .wpnts
            .extend(plan.path.iter().enumerate().map(|(k, q)| Wpnt {
                s_m: q.s,
                d_m: q.d,
                x_m: q.x,
                y_m: q.y,
                vx_mps: if k == 0 { v_next } else { q.v },
                ..Default::default()
            }));
        self.plan.behaviour = Some(Behaviour {
            state,
            seq: self.seq,
            frenet: Some([s, d, v, 0.0]),
            avoid: Vec::new(),
            recovery: verdict.backup,
            pred,
            ..Default::default()
        });
        self.predicted = xy_of(&plan.roll);
        if self.seq.is_multiple_of(5) {
            let gap = world
                .agents
                .iter()
                .map(|a| line.ds_between(s, a.s))
                .filter(|g| *g > -2.0)
                .fold(
                    f64::NAN,
                    |m: f64, g| if m.is_nan() || g < m { g } else { m },
                );
            let m: Vec<(String, f32)> = vec![
                ("filter_amount".into(), verdict.amount as f32),
                ("plan_arrival_s".into(), (-plan.progress) as f32),
                ("d_target".into(), plan.d_target as f32),
                ("positions_gained".into(), plan.gained as f32),
                ("gap_to_opp_m".into(), gap as f32),
                (
                    "v_plan_end".into(),
                    plan.roll.last().map_or(0.0, |q| q.v) as f32,
                ),
                ("delay_s".into(), p.steer_delay as f32),
            ];
            let mut m = m;
            // `delay_model: lag`: the identified dead time, lag and yaw gain as well.
            if let Some((d, l, g)) = self.filter.as_ref().and_then(|f| f.actuation()) {
                m.push(("dead_time_s".into(), d as f32));
                m.push(("lag_s".into(), l as f32));
                m.push(("steer_gain".into(), g as f32));
            }
            // Non-finite values (no opponent: no gap) would serialise as `null` and make
            // the whole message unreadable; they are left out instead.
            let m: Vec<(String, f32)> = m.into_iter().filter(|(_, v)| v.is_finite()).collect();
            self.events.push((
                "metrics".into(),
                serde_json::to_string(&m).unwrap_or_default(),
            ));
        }
        cmd.stamp = obs.stamp;
        cmd
    }

    fn plan(&self) -> Option<&LocalPlan> {
        Some(&self.plan)
    }

    fn detections(&self) -> &[Obstacle] {
        &self.dets
    }

    fn detector_name(&self) -> Option<&'static str> {
        Some(self.detector.name())
    }

    fn diagnostics(&self) -> Diagnostics {
        Diagnostics {
            error: self.error.clone(),
            predicted: self.predicted.clone(),
            ..Default::default()
        }
    }

    fn take_events(&mut self) -> Vec<(String, String)> {
        let mut out = std::mem::take(&mut self.events);
        let mut st = serde_json::json!({
            "track_rms_m": (self.trk.0 / self.trk.2.max(1) as f64).sqrt(),
            "track_max_m": self.trk.1,
        });
        if let Some(f) = &self.filter {
            if let (Some(m), Ok(serde_json::Value::Object(fm))) =
                (st.as_object_mut(), serde_json::to_value(&f.stats))
            {
                m.extend(fm);
            }
        }
        out.push(("stats".into(), st.to_string()));
        out
    }
}

/// Any driver behind the safety filter.
pub struct SafeWrap {
    inner: Driver,
    detector: Box<dyn Detector>,
    dets: Vec<Obstacle>,
    filter: Option<SafetyFilter>,
    map: Option<Arc<GridMap>>,
    dv: Option<Derived>,
    laser_x: f64,
    plan: LocalPlan,
    events: Vec<(String, String)>,
    was_intervening: bool,
    name: &'static str,
    persist: Persist,
    speed_check: SpeedCheck,
}

impl SafeWrap {
    pub fn new(inner: Driver, det: Box<dyn Detector>) -> Self {
        // Policy names are 'static: leak one short string per wrapped driver build.
        let name: &'static str = Box::leak(format!("safe({})", inner.name()).into_boxed_str());
        Self {
            inner,
            detector: det,
            dets: Vec::new(),
            filter: None,
            map: None,
            dv: None,
            laser_x: 0.27,
            persist: Persist::default(),
            speed_check: SpeedCheck::default(),
            plan: LocalPlan::default(),
            events: Vec::new(),
            was_intervening: false,
            name,
        }
    }
}

impl Policy for SafeWrap {
    fn name(&self) -> &'static str {
        self.name
    }

    fn reset(&mut self, ctx: &SlotCtx) {
        self.inner.reset(ctx);
        self.detector.reset(ctx);
        self.dets.clear();
        self.laser_x = ctx.laser_x;
        self.events.clear();
        self.was_intervening = false;
        let p = Physical::new(ctx.vehicle, ctx.dt, ctx.laser_x);
        // The filter needs no knobs: its own margin is the sensor tolerance. Its reference
        // line is the track's line as given (not re-optimised), for the path-keeping backup.
        let k = Knobs {
            aggressiveness: 1.0,
            margin: 0.0,
        };
        let dv = Derived::new(&p, &k);
        let line = raceline_cached(ctx, &p, &dv, false);
        self.map = ctx.prior_map.map(|m| Arc::new(m.clone()));
        self.dv = Some(dv);
        self.filter = Some(SafetyFilter::new(p, dv, self.map.clone(), line));
        self.persist = Persist::default();
        self.speed_check = SpeedCheck::default();
    }

    fn act(&mut self, obs: &Obs) -> AckermannCmd {
        let cmd = self.inner.act(obs);
        detect_at_scan_time(self.detector.as_mut(), obs, &mut self.dets);
        let (Some(f), Some(dv)) = (self.filter.as_mut(), self.dv) else {
            return cmd;
        };
        let v = obs.odom.vx.hypot(obs.odom.vy);
        let dets = self
            .speed_check
            .apply(&self.dets, obs.scan.stamp, obs.refline);
        let world = World::build(
            f.line(),
            self.map.as_deref(),
            obs.odom,
            obs.scan,
            self.laser_x,
            &dets,
            dv.half_l,
            dv.half_w,
            f.reach(v).max(dv.horizon * v + 5.0),
            Some(obs.refline),
            crate::physics::LOC_SIGMA,
            Some(&mut self.persist),
        );
        let (out, verdict) = f.filter(obs.odom, obs.steer, &world, cmd);
        let dbg = if debug_enabled() {
            format!(
                " pts={} ag={} rollouts={} v={:.2} cmd=({:.3},{:.2})->({:.3},{:.2})",
                world.pts.len(),
                world.agents.len(),
                verdict.rollouts,
                v,
                cmd.steering_angle,
                cmd.speed,
                out.steering_angle,
                out.speed
            )
        } else {
            String::new()
        };
        if verdict.intervened && !self.was_intervening {
            self.events.push((
                "filter".into(),
                format!(
                    "safety filter: override (amount {:.0}{})",
                    verdict.amount,
                    if verdict.unsafe_all {
                        ", no safe command"
                    } else {
                        ""
                    }
                ),
            ));
        }
        self.was_intervening = verdict.intervened;
        // Telemetry: the inner plan, with the filter state appended.
        match self.inner.plan() {
            Some(ip) => {
                self.plan.wpnts.clone_from(&ip.wpnts);
                let mut b = ip.behaviour.clone().unwrap_or_default();
                if b.state.is_empty() {
                    b.state = "TRACK".into();
                }
                if verdict.intervened {
                    b.state = format!("{}|FILTER", b.state);
                    b.recovery = verdict.backup;
                }
                b.state += &dbg;
                self.plan.behaviour = Some(b);
            }
            None => {
                self.plan.wpnts.clear();
                self.plan.behaviour = Some(Behaviour {
                    state: if verdict.intervened {
                        "REACTIVE|FILTER".to_string()
                    } else {
                        "REACTIVE".into()
                    },
                    recovery: verdict.backup,
                    ..Default::default()
                });
            }
        }
        out
    }

    fn plan(&self) -> Option<&LocalPlan> {
        Some(&self.plan)
    }

    fn detections(&self) -> &[Obstacle] {
        &self.dets
    }

    fn detector_name(&self) -> Option<&'static str> {
        Some(self.detector.name())
    }

    fn diagnostics(&self) -> Diagnostics {
        self.inner.diagnostics()
    }

    fn take_events(&mut self) -> Vec<(String, String)> {
        let mut out = self.inner.take_events();
        out.retain(|e| e.0 != "stats");
        out.append(&mut self.events);
        if let Some(f) = &self.filter {
            out.push((
                "stats".into(),
                serde_json::to_string(&f.stats).unwrap_or_default(),
            ));
        }
        out
    }
}
