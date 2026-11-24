//! Scenario configuration and the five presets.

use serde::Serialize;
use std::collections::BTreeSet;
use std::path::PathBuf;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum OtPlanner {
    LaneChange,
    Sqp,
}

impl OtPlanner {
    pub fn as_str(self) -> &'static str {
        match self {
            OtPlanner::LaneChange => "lane_change",
            OtPlanner::Sqp => "sqp",
        }
    }
}

/// Every `fix_*` flag the race scenario can set. See `docs/reports/unicorn-stack-race.md`, section 7.
pub const ALL_FIXES: [&str; 21] = [
    "fix_heading_check",
    "fix_sector_compounding",
    "fix_ttl_dynamic",
    "fix_invalid_position",
    "fix_static_flag",
    "fix_sqp_wrap",
    "fix_sqp_obs_alias",
    "fix_sqp_desired_dd",
    "fix_sqp_consecutive_constraint",
    "fix_lane_prediction_mutation",
    "fix_lane_gap_average",
    "fix_waypoint_sync",
    "fix_recovery_smooth",
    "fix_gp_sanity",
    "fix_gp_var_align",
    "fix_gp_prune",
    "fix_lap_count_gap",
    "fix_scan_range_max",
    "fix_l1_brake_rate",
    "fix_l1_lateral_limit",
    "fix_l1_min_lookahead",
];

/// `a,b,c`, or `all` for [`ALL_FIXES`], or `none`. An unknown name is an error, not a silent no-op.
pub fn parse_fixes(text: &str) -> Result<BTreeSet<String>, String> {
    let mut out = BTreeSet::new();
    for name in text.split(',').map(str::trim).filter(|n| !n.is_empty()) {
        match name {
            "all" => out.extend(ALL_FIXES.iter().map(|n| (*n).to_string())),
            "none" => {}
            n if ALL_FIXES.contains(&n) => {
                out.insert(n.to_string());
            }
            n => return Err(format!("unknown fix {n}; known: {}", ALL_FIXES.join(","))),
        }
    }
    Ok(out)
}

/// Pose relative to the raceline.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct FrenetPose {
    pub s: f64,
    pub d: f64,
    /// Added to the raceline heading at `s`.
    pub heading_err_rad: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct OpponentCfg {
    pub s: f64,
    pub d: f64,
    /// Multiplies the raceline speed of each waypoint the opponent follows.
    pub speed_scale: f64,
}

/// In-memory override of `ot_sectors.yaml`; the file is not touched.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct OtSectorOverride {
    pub index: usize,
    pub ot_flag: bool,
    /// New `end` waypoint index, when the shipped one cannot be flagged at all.
    pub end: Option<i64>,
}

#[derive(Debug, Clone)]
pub struct RaceConfig {
    pub scenario: String,
    pub stack_root: PathBuf,
    pub map: String,
    pub seed: u64,
    pub duration_s: f64,
    /// Seeded per-beam noise of 0.01 m on both the bridge scan and the gym's internal scan
    /// (`raycaster_scan_noise_std`, `gym_scan_noise_std`). Off gives an exactly noise-free scan.
    pub noise: bool,
    pub ot_planner: OtPlanner,
    pub ot_sector_overrides: Vec<OtSectorOverride>,
    /// Replaces `Sector<i>.scaling` of all speed sectors in memory.
    pub sector_scaling: Option<f64>,
    /// Sets `only_FTG` on these speed sectors in memory, which is the only way FTGONLY is reached
    /// with the shipped `ftg_active: false`.
    pub only_ftg_sectors: Vec<usize>,
    pub ego_start: FrenetPose,
    pub opponent: Option<OpponentCfg>,
    /// `(s, d)` of each `/clicked_point` obstacle.
    pub static_obstacles: Vec<(f64, f64)>,
    /// Seeded uniform jitter on the opponent's start `s`, in metres, half-width.
    pub placement_jitter_m: f64,
    /// Seeded uniform jitter on each static obstacle's `s` and `d`, half-width.
    pub static_jitter_m: f64,
    /// Seeded Gaussian noise on the beams that `scan_overlay` replaced. Not in the original, whose
    /// overlay writes exact ranges, so the virtual objects are seen without noise. 0 by default.
    pub box_noise_std: f64,
    /// Seeded uniform jitter on an off-line ego start: `d` half-width, and heading half-width in rad.
    pub ego_jitter: (f64, f64),
    /// Start spline v2: click a pose this far ahead of the car when it first has odometry, and
    /// request `save_start_traj` once the candidate exists.
    pub start_click_ahead_m: Option<f64>,
    /// Active `fix_*` flags, from [`parse_fixes`]. Empty is the reference behaviour.
    pub fixes: BTreeSet<String>,
    /// Overrides of the numeric parameters that go with the `fix_l1_*` flags.
    pub l1_brake_rate_limit: Option<f64>,
    pub l1_lat_accel_limit: Option<f64>,
    pub l1_min_lookahead_time: Option<f64>,
    /// Extra delay from `simple_mux` to the bridge, in microseconds (multiple of 2500). Zero is
    /// the stated zero-delay model; this exists to test how much the results depend on it.
    pub cmd_delay_us: u64,
    /// `OpponentController` `lookahead`; `None` keeps the node default of 1.2 m.
    pub opp_lookahead: Option<f64>,
    /// Keep a 40 Hz trace in the result.
    pub record_trace: bool,
}

impl RaceConfig {
    pub fn base(scenario: &str, stack_root: PathBuf) -> Self {
        Self {
            scenario: scenario.to_string(),
            stack_root,
            map: "f".into(),
            seed: 1,
            duration_s: 60.0,
            noise: true,
            ot_planner: OtPlanner::LaneChange,
            ot_sector_overrides: Vec::new(),
            sector_scaling: None,
            only_ftg_sectors: Vec::new(),
            ego_start: FrenetPose {
                s: 0.0,
                d: 0.0,
                heading_err_rad: 0.0,
            },
            opponent: None,
            static_obstacles: Vec::new(),
            placement_jitter_m: 0.0,
            static_jitter_m: 0.0,
            box_noise_std: 0.0,
            ego_jitter: (0.0, 0.0),
            start_click_ahead_m: None,
            fixes: BTreeSet::new(),
            cmd_delay_us: 0,
            opp_lookahead: None,
            l1_brake_rate_limit: None,
            l1_lat_accel_limit: None,
            l1_min_lookahead_time: None,
            record_trace: false,
        }
    }

    /// One of [`SCENARIOS`].
    pub fn preset(name: &str, stack_root: PathBuf) -> Option<Self> {
        let mut c = Self::base(name, stack_root);
        match name {
            "timetrial" => {}
            "timetrial_scaled" => {
                c.sector_scaling = Some(0.9);
            }
            "ftg_zone" => {
                c.only_ftg_sectors = vec![1];
            }
            "slow_opponent" => {
                c.duration_s = 180.0;
                c.opponent = Some(OpponentCfg {
                    s: 12.0,
                    d: 0.0,
                    speed_scale: 0.6,
                });
                c.placement_jitter_m = 0.5;
            }
            "slow_opponent_ot" => {
                c.duration_s = 180.0;
                c.opponent = Some(OpponentCfg {
                    s: 12.0,
                    d: 0.0,
                    speed_scale: 0.6,
                });
                c.placement_jitter_m = 0.5;
                c.ot_sector_overrides = all_ot_flags();
            }
            "static_obstacle" => {
                c.duration_s = 60.0;
                c.static_obstacles = vec![(30.0, 0.0)];
                c.static_jitter_m = 0.1;
            }
            "recovery" => {
                c.duration_s = 40.0;
                c.ego_start = FrenetPose {
                    s: 10.0,
                    d: 0.5,
                    heading_err_rad: 0.35,
                };
                c.ego_jitter = (0.05, 0.05);
            }
            "late_start" => {
                c.duration_s = 40.0;
                c.ego_start = FrenetPose {
                    s: 10.0,
                    d: 0.5,
                    heading_err_rad: 0.35,
                };
                c.ego_jitter = (0.05, 0.05);
                c.start_click_ahead_m = Some(4.0);
            }
            "finish_line" => {
                c.duration_s = 180.0;
                c.opponent = Some(OpponentCfg {
                    s: 70.0,
                    d: 0.0,
                    speed_scale: 0.6,
                });
                c.ego_start = FrenetPose {
                    s: 58.0,
                    d: 0.0,
                    heading_err_rad: 0.0,
                };
                c.placement_jitter_m = 0.5;
                c.ot_sector_overrides = all_ot_flags();
            }
            _ => return None,
        }
        Some(c)
    }
}

/// Both sectors of map `f`, shipped as `ot_flag: false`.
fn all_ot_flags() -> Vec<OtSectorOverride> {
    (0..2)
        .map(|index| OtSectorOverride {
            index,
            ot_flag: true,
            end: None,
        })
        .collect()
}

pub const SCENARIOS: [&str; 9] = [
    "timetrial",
    "timetrial_scaled",
    "ftg_zone",
    "slow_opponent",
    "slow_opponent_ot",
    "static_obstacle",
    "recovery",
    "late_start",
    "finish_line",
];
