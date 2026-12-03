//! Controllers. `l1` and `ftg` are ports of UNICORN's `controller` package. `teaching`
//! contains reference implementations of the TODO skeletons in `creating_autonomous_car`.

pub mod freshness;
pub mod ftg;
pub mod l1;
pub mod teaching;

pub use freshness::{Freshness, Input, Stale, Transition};
pub use ftg::{Ftg, FtgParams};
pub use l1::{
    ControlError, ControlInput, ControlOutput, L1Controller, L1Params, LocalWaypoint, Opponent,
    State,
};
