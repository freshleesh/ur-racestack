//! Benchmark runner for `unicorn-zoo` drivers on `unicorn-sim`.
//!
//! Scenarios, metrics and outputs follow `docs/zoo/SURVEY.md` §8; see
//! `docs/zoo/STAGE1.md` for what stage 1 covers.

pub mod pitwall;
pub mod report;
pub mod runner;
pub mod tracks;

pub use runner::{run_episode, BenchConfig, RunRecord, Scenario};
pub use tracks::{load_f1tenth, load_stack, load_stack_dir, Track};
