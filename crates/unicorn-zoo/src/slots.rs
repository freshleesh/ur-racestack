//! Slot traits (`docs/zoo/SURVEY.md` §7).
//!
//! Differences from the sketch: [`Planner::plan`] fills a caller-owned [`LocalPlan`] so
//! per-tick planning does not allocate, and [`Driver::Stack`]'s detector is optional
//! because stage 1 has no detector entries.

use crate::obs::{Obs, SlotCtx};
use unicorn_core::msgs::{AckermannCmd, Obstacle};
use unicorn_core::Wpnt;

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum PlanMode {
    #[default]
    Race,
    Trail {
        gap_target: f64,
    },
    Overtake,
}

/// The target a behaviour planner wants the controller to trail.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct TrailTarget {
    pub s: f64,
    pub d: f64,
    pub vs: f64,
    pub is_static: bool,
    pub is_visible: bool,
}

/// Extra output of behaviour planners (the full stack's state machine). Plain trackers
/// ignore it.
#[derive(Debug, Clone, Default)]
pub struct Behaviour {
    /// State machine state name, e.g. `GB_TRACK`, `TRAILING`, `OVERTAKE`, `FTGONLY`.
    pub state: String,
    pub trailing: Option<TrailTarget>,
    /// Incremented on every state machine output, so a controller can tell stale plans.
    pub seq: u64,
    /// The planner asked for launch boost (START state `save_start_traj`).
    pub request_boost: bool,
    /// `[s, d, s_dot, d_dot]` from the planner's own Frenet odometry, for controllers that
    /// should see the same values the planner used.
    pub frenet: Option<[f64; 4]>,
    /// For telemetry: the latest avoidance and recovery splines and the opponent
    /// prediction, as `[x, y]`. Controllers must not depend on these.
    pub avoid: Vec<[f64; 2]>,
    pub recovery: Vec<[f64; 2]>,
    pub pred: Vec<[f64; 2]>,
}

/// Path for the controller to track, ordered from the nearest point forwards.
#[derive(Debug, Clone, Default)]
pub struct LocalPlan {
    pub wpnts: Vec<Wpnt>,
    pub mode: PlanMode,
    pub behaviour: Option<Behaviour>,
}

/// Optional per-tick diagnostics (solver statistics, predicted trajectory).
#[derive(Debug, Clone, Default)]
pub struct Diagnostics {
    pub iterations: u32,
    pub failures: u32,
    /// Set when the slot could not start (missing files and so on); it then stops the car.
    pub error: Option<String>,
    /// Predicted `[x, y]` trajectory, if the controller has one.
    pub predicted: Vec<[f64; 2]>,
}

pub trait Detector: Send {
    fn name(&self) -> &'static str;
    fn reset(&mut self, ctx: &SlotCtx);
    fn detect(&mut self, obs: &Obs, out: &mut Vec<Obstacle>);
}

pub trait Planner: Send {
    fn name(&self) -> &'static str;
    fn reset(&mut self, ctx: &SlotCtx);
    fn plan(&mut self, obs: &Obs, out: &mut LocalPlan);
    /// A setup failure from [`Planner::reset`], if any.
    fn error(&self) -> Option<String> {
        None
    }
}

/// Tracks a [`LocalPlan`].
pub trait Controller: Send {
    fn name(&self) -> &'static str;
    fn reset(&mut self, ctx: &SlotCtx);
    fn control(&mut self, obs: &Obs, plan: &LocalPlan) -> AckermannCmd;
    fn diagnostics(&self) -> Diagnostics {
        Diagnostics::default()
    }
}

/// Maps an observation straight to a command (reactive or learned).
pub trait Policy: Send {
    fn name(&self) -> &'static str;
    fn reset(&mut self, ctx: &SlotCtx);
    fn act(&mut self, obs: &Obs) -> AckermannCmd;
    /// Hooks for composite policies (`unicorn-next`): a plan, detections and diagnostics to
    /// show in telemetry. The defaults are what [`Driver`] reported for every policy before
    /// these hooks existed.
    fn plan(&self) -> Option<&LocalPlan> {
        None
    }
    fn detections(&self) -> &[Obstacle] {
        &[]
    }
    fn detector_name(&self) -> Option<&'static str> {
        None
    }
    fn diagnostics(&self) -> Diagnostics {
        Diagnostics::default()
    }
    /// Discrete events since the last call, as `(kind, text)` (e.g. a safety-filter
    /// intervention), for telemetry. Default: none.
    fn take_events(&mut self) -> Vec<(String, String)> {
        Vec::new()
    }
}

/// What the benchmark runner instantiates per car.
// One `Driver` per car, so the size difference between the variants does not matter.
#[allow(clippy::large_enum_variant)]
pub enum Driver {
    Stack {
        detector: Option<Box<dyn Detector>>,
        planner: Box<dyn Planner>,
        controller: Box<dyn Controller>,
        plan: LocalPlan,
        /// The detector's output of the last tick, passed to the planner as `obs.obstacles`.
        detections: Vec<Obstacle>,
    },
    EndToEnd(Box<dyn Policy>),
}

impl Driver {
    pub fn stack(planner: Box<dyn Planner>, controller: Box<dyn Controller>) -> Self {
        Driver::Stack {
            detector: None,
            planner,
            controller,
            plan: LocalPlan::default(),
            detections: Vec::new(),
        }
    }

    /// Puts a detector in front of the planner (stack drivers only; no-op otherwise).
    pub fn with_detector(mut self, d: Box<dyn Detector>) -> Self {
        if let Driver::Stack { detector, .. } = &mut self {
            *detector = Some(d);
        }
        self
    }

    /// The detector's name, if the driver has one.
    pub fn detector_name(&self) -> Option<&'static str> {
        match self {
            Driver::Stack {
                detector: Some(d), ..
            } => Some(d.name()),
            Driver::EndToEnd(p) => p.detector_name(),
            _ => None,
        }
    }

    /// The detections of the last tick (empty without a detector).
    pub fn detections(&self) -> &[Obstacle] {
        match self {
            Driver::Stack { detections, .. } => detections,
            Driver::EndToEnd(p) => p.detections(),
        }
    }

    /// The last plan (stack drivers only).
    pub fn plan(&self) -> Option<&LocalPlan> {
        match self {
            Driver::Stack { plan, .. } => Some(plan),
            Driver::EndToEnd(p) => p.plan(),
        }
    }

    /// `planner+controller` or the policy's name.
    pub fn name(&self) -> String {
        match self {
            Driver::Stack {
                planner,
                controller,
                detector,
                ..
            } => match detector {
                Some(d) => format!("{}+{}+{}", d.name(), planner.name(), controller.name()),
                None => format!("{}+{}", planner.name(), controller.name()),
            },
            Driver::EndToEnd(p) => p.name().to_string(),
        }
    }

    pub fn reset(&mut self, ctx: &SlotCtx) {
        match self {
            Driver::Stack {
                detector,
                planner,
                controller,
                plan,
                detections,
            } => {
                if let Some(d) = detector {
                    d.reset(ctx);
                }
                planner.reset(ctx);
                controller.reset(ctx);
                plan.wpnts.clear();
                plan.mode = PlanMode::Race;
                plan.behaviour = None;
                detections.clear();
            }
            Driver::EndToEnd(p) => p.reset(ctx),
        }
    }

    /// One control tick. Non-finite outputs are replaced by a stop command.
    pub fn act(&mut self, obs: &Obs) -> AckermannCmd {
        let mut cmd = match self {
            Driver::Stack {
                detector,
                planner,
                controller,
                plan,
                detections,
            } => match detector {
                Some(d) => {
                    d.detect(obs, detections);
                    let with = Obs {
                        obstacles: detections,
                        ..*obs
                    };
                    planner.plan(&with, plan);
                    controller.control(&with, plan)
                }
                None => {
                    planner.plan(obs, plan);
                    controller.control(obs, plan)
                }
            },
            Driver::EndToEnd(p) => p.act(obs),
        };
        if !cmd.steering_angle.is_finite() || !cmd.speed.is_finite() {
            cmd.steering_angle = 0.0;
            cmd.speed = 0.0;
        }
        cmd.stamp = obs.stamp;
        cmd
    }

    /// Controller diagnostics; `error` is the planner's setup error if it has one, else the
    /// controller's.
    pub fn diagnostics(&self) -> Diagnostics {
        match self {
            Driver::Stack {
                controller,
                planner,
                ..
            } => {
                let mut d = controller.diagnostics();
                // The planner's setup error first: it is upstream of the controller's.
                if let Some(e) = planner.error() {
                    d.error = Some(e);
                }
                d
            }
            Driver::EndToEnd(p) => p.diagnostics(),
        }
    }

    /// Telemetry events since the last call (policies only; see [`Policy::take_events`]).
    pub fn take_events(&mut self) -> Vec<(String, String)> {
        match self {
            Driver::Stack { .. } => Vec::new(),
            Driver::EndToEnd(p) => p.take_events(),
        }
    }
}
