//! Port of UNICORN's `state_machine` package: the racing "brain" that turns perception and planner
//! outputs into a driving state and a local waypoint list.
//!
//! [`StateMachine`] is the node with typed inputs and outputs: subscription callbacks are methods
//! and the timer body is [`StateMachine::step`]. Time is passed in, so runs are reproducible.
//!
//! `vel_planner` is reached through the [`VelocityPlanner`] seam; [`GlobalplanVelocity`] implements
//! it with `unicorn_globalplan`.

pub mod debug;
pub mod machine;
pub mod params;
pub mod sectors;
mod states;
mod transitions;
pub mod types;
pub mod velocity;
pub mod waypoint_data;

pub use debug::{CacheDebug, DebugSnapshot, FreeDebug, FreeRecord, RecoverySlice, SpliniSlice};
pub use machine::{InputError, StateMachine, StepError, StepOutput, WpntArray};
pub use params::{
    ParamError, ParamValue, PlannerParams, PlannerSet, StateMachineParams, VehicleParams,
};
pub use sectors::Sectors;
pub use types::{Override, StateType, TransitionRecord, TransitionSite, WpntSource};
pub use velocity::{GlobalplanVelocity, VelPlanError, VelProfileRequest, VelocityPlanner};
pub use waypoint_data::{CacheId, WaypointData};
