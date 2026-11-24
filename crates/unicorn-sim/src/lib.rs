//! F1TENTH simulator, ported from `f110_gym` (`dynamic_models.py`, `laser_models.py`,
//! `collision_models.py`, `base_classes.py`).
//!
//! Numerical behaviour is checked against the Python original by
//! `tests/golden_parity.rs` using fixtures from `baseline/gen_sim_fixtures.py`.

pub mod collision;
pub mod dynamics;
pub mod laser;
pub mod map;
pub mod sim;

pub use dynamics::{Integrator, VehicleParams};
pub use laser::ScanSimulator;
pub use map::{GridMap, MapError};
pub use sim::{Agent, Observation, Simulator, SimulatorConfig};
