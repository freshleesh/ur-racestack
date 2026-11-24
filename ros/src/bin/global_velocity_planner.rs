//! ROS 2 node for `unicorn_tools::stack_master::global_velocity_planner`, using
//! `unicorn_globalplan::vel_planner` for the profile. Replaces
//! `stack_master/scripts/global_velocity_planner.py`. Node name `global_velplanner`.
//!
//! The original's `_publishing` guard does not stop it receiving its own republished message, so
//! it recomputes on its own output. Recorded as a bug in the report; `fix_velocity_feedback` ends it.

use futures::{executor::LocalPool, task::LocalSpawnExt, StreamExt};
use r2r::ur_msgs::msg::WpntArray;
use r2r::QosProfile;
use std::path::PathBuf;
use std::time::Duration;
use unicorn_globalplan::vel_planner::{calc_vel_profile, GgSource, VelInput};
use unicorn_nodes::tools::{package_share, Params, Throttle};
use unicorn_nodes::{convert, spin, NodeResult};
use unicorn_tools::stack_master::global_velocity_planner::{
    Table, VelProfileInput, VelProfilePlanner, VelocityPlanner,
};

struct GlobalPlanSeam;

fn rows<const N: usize>(t: &Table) -> Result<Vec<[f64; N]>, String> {
    t.iter()
        .map(|r| <[f64; N]>::try_from(r.as_slice()).map_err(|_| format!("expected {N} columns")))
        .collect()
}

impl VelProfilePlanner for GlobalPlanSeam {
    fn calc_vel_profile(&self, i: &VelProfileInput<'_>) -> Result<Vec<f64>, String> {
        let ggv = rows::<3>(i.ggv)?;
        let ax = rows::<2>(i.ax_max_machines)?;
        let bx = rows::<2>(i.b_ax_max_machines)?;
        calc_vel_profile(&VelInput {
            gg: GgSource::Ggv(&ggv),
            ax_max_machines: &ax,
            b_ax_max_machines: &bx,
            kappa: &i.kappa,
            el_lengths: &i.el_lengths,
            closed: i.closed,
            drag_coeff: i.drag_coeff,
            m_veh: i.m_veh,
            v_max: Some(i.v_max),
            dyn_model_exp: i.dyn_model_exp,
            mu: None,
            v_start: None,
            v_end: None,
            filt_window: i.filt_window.map(|w| w.max(0) as usize),
        })
        .map_err(|e| e.to_string())
    }
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "global_velplanner", "")?;
    let p = Params::of(&node);
    let logger = node.logger().to_owned();
    let version = p.string("racecar_version", "SIM");
    // `config_dir` is new: the original always uses the installed `stack_master` share.
    let config_dir = match p.0.get("config_dir") {
        Some(_) => PathBuf::from(p.string("config_dir", "")),
        None => package_share("stack_master")
            .ok_or("stack_master is not on AMENT_PREFIX_PATH; set config_dir")?
            .join("config")
            .join(&version),
    };
    let mut planner = VelocityPlanner::from_config_dir(&config_dir)
        .map_err(|e| format!("{}: {e}", config_dir.display()))?;
    planner.fix_velocity_feedback = p.bool("fix_velocity_feedback", false);
    if p.bool("save_csv", false) {
        for (name, text) in planner.csv_files() {
            std::fs::write(config_dir.join("veh_dyn_info").join(name), text)?;
        }
        r2r::log_info!(&logger, "saved tuned veh_dyn_info csvs");
    }
    let publisher =
        node.create_publisher::<WpntArray>("/global_waypoints", QosProfile::default())?;
    let mut sub = node.subscribe::<WpntArray>("/global_waypoints", QosProfile::default())?;
    let pool = LocalPool::new();
    pool.spawner().spawn_local(async move {
        let mut throttle = Throttle::every(Duration::from_secs(1));
        while let Some(m) = sub.next().await {
            let wpnts = match planner.on_message(convert::wpnts_from(&m.wpnts), &GlobalPlanSeam) {
                Ok(Some(w)) => w,
                Ok(None) => continue,
                Err(e) => {
                    if throttle.ready() {
                        r2r::log_error!(&logger, "velocity planning failed: {e}");
                    }
                    continue;
                }
            };
            let msg = WpntArray {
                header: m.header,
                wpnts: convert::wpnts_to(&wpnts),
            };
            match publisher.publish(&msg) {
                Ok(()) => {
                    if throttle.ready() {
                        r2r::log_info!(&logger, "NEW Vel Profile Pub");
                    }
                }
                Err(e) => r2r::log_error!(&logger, "publish failed: {e}"),
            }
        }
    })?;
    spin(node, pool)
}
