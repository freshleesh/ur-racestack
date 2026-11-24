//! Algorithm zoo for the F1TENTH stack (stage 1).
//!
//! Every algorithm sits behind one of the slot traits in [`slots`] (see
//! `docs/zoo/SURVEY.md` §7). Slots are ROS-free, stateful, deterministic given their
//! inputs and seed, and take a borrowed [`Obs`] each control tick. The benchmark runner
//! (`unicorn-bench`) and later ROS 2 nodes build the observation and call
//! [`Driver::act`].
//!
//! Stage 1 contains trackers (MAP/L1, pure pursuit, Stanley, MPPI) driven by the
//! [`planner::RacelinePlanner`], and reactive policies (FTG, gap follow, wall follow,
//! disparity extender). See `docs/zoo/STAGE1.md`.

pub mod controllers;
pub mod detectors;
pub mod obs;
pub mod planner;
pub mod reactive;
pub mod registry;
pub mod simio;
pub mod slots;
pub mod testing;
pub mod track;

pub use obs::{FrenetState, Obs, RefLine, SlotCtx, TruthObject};
pub use registry::{
    build_detector, build_driver, DriverSpec, RegistryError, DETECTOR_NAMES, DRIVER_NAMES,
};
pub use slots::{
    Behaviour, Controller, Detector, Diagnostics, Driver, LocalPlan, PlanMode, Planner, Policy,
    TrailTarget,
};
