//! ROS-free port of the particle filter (`state_estimation/particle_filter`), the
//! range_libc ray-marching backend (`RangeLib.h`) and `RaycastEngine` (`raycaster.py`).
//!
//! One [`ParticleFilter`] serves both stacks: [`OdomModel::Velocity`] is the
//! unicorn-racing-stack node, [`OdomModel::PoseDelta`] the creating_autonomous_car node.
//!
//! Behaviour is checked against the originals by `tests/golden_parity.rs` using fixtures from
//! `baseline/gen_unicorn_pf_fixtures.py`.

pub mod filter;
pub mod map;
pub mod params;
pub mod range_lib;
pub mod raycaster;
pub mod rng;
pub mod sensor_model;
pub mod utils;

pub use filter::{OdomModel, ParticleFilter, PfError, PfOdom, PfUpdate, ScanInput, TrigMode};
pub use map::{OccupancyGrid, PfMapError};
pub use params::{ParamError, PfParams, RangelibVariant};
pub use range_lib::{AngleTable, Exec, RayMarching};
pub use raycaster::{ObstacleSquare, RaycastEngine, ScanRequest};
pub use rng::{ChaChaPfRng, PfRng, ReplayRng};
