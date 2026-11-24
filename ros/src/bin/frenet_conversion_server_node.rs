//! ROS 2 node for `unicorn_tools::frenet_conversion_server`. Node name `frenet_conversion_server`.
//! Without a trajectory, a request gets the default response, as in the original.

use futures::{executor::LocalPool, task::LocalSpawnExt, StreamExt};
use r2r::frenet_conversion_msgs::srv::{Frenet2Glob, Frenet2GlobArr, Glob2Frenet, Glob2FrenetArr};
use r2r::ur_msgs::msg::WpntArray;
use r2r::QosProfile;
use std::cell::RefCell;
use std::rc::Rc;
use unicorn_nodes::tools::Params;
use unicorn_nodes::{convert, spin, NodeResult};
use unicorn_tools::frenet_conversion_server::{service_names, FrenetConversionServer};

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "frenet_conversion_server", "")?;
    let perception = Params::of(&node).bool("PerceptionOnly", false);
    let logger = node.logger().to_owned();
    r2r::log_info!(
        &logger,
        "[Frenet Conversion] PERCEPTION ONLY: {}",
        i32::from(perception)
    );
    let names = service_names(perception);
    let server = Rc::new(RefCell::new(FrenetConversionServer::new()));
    let pool = LocalPool::new();
    let spawner = pool.spawner();

    let mut sub = node.subscribe::<WpntArray>("/global_waypoints", QosProfile::default())?;
    let (s, log) = (server.clone(), logger.clone());
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            if let Err(e) = s
                .borrow_mut()
                .on_global_waypoints(&convert::wpnts_from(&m.wpnts))
            {
                r2r::log_error!(&log, "rejected /global_waypoints: {e}");
            }
        }
    })?;

    let mut srv = node.create_service::<Glob2Frenet::Service>(names[0], QosProfile::default())?;
    let (s, log) = (server.clone(), logger.clone());
    spawner.spawn_local(async move {
        while let Some(req) = srv.next().await {
            let mut res = Glob2Frenet::Response::default();
            match s.borrow().glob2frenet(req.message.x, req.message.y) {
                Some((a, b, i)) => {
                    res.s = a;
                    res.d = b;
                    res.idx = i as i32;
                }
                None => r2r::log_warn!(&log, "[Frenet Conversion] No global trajectory yet."),
            }
            let _ = req.respond(res);
        }
    })?;

    let mut srv =
        node.create_service::<Glob2FrenetArr::Service>(names[1], QosProfile::default())?;
    let (s, log) = (server.clone(), logger.clone());
    spawner.spawn_local(async move {
        while let Some(req) = srv.next().await {
            let mut res = Glob2FrenetArr::Response::default();
            match s.borrow().glob2frenet_arr(&req.message.x, &req.message.y) {
                Ok(Some((a, b, i))) => {
                    res.s = a;
                    res.d = b;
                    res.idx = i.into_iter().map(|v| v as i32).collect();
                }
                Ok(None) => r2r::log_warn!(&log, "[Frenet Conversion] No global trajectory yet."),
                Err(e) => r2r::log_error!(&log, "[Frenet Conversion] {e}"),
            }
            let _ = req.respond(res);
        }
    })?;

    let mut srv = node.create_service::<Frenet2Glob::Service>(names[2], QosProfile::default())?;
    let (s, log) = (server.clone(), logger.clone());
    spawner.spawn_local(async move {
        while let Some(req) = srv.next().await {
            let mut res = Frenet2Glob::Response::default();
            match s.borrow().frenet2glob(req.message.s, req.message.d) {
                Some((x, y)) => {
                    res.x = x;
                    res.y = y;
                }
                None => r2r::log_warn!(&log, "[Frenet Conversion] No global trajectory yet."),
            }
            let _ = req.respond(res);
        }
    })?;

    let mut srv =
        node.create_service::<Frenet2GlobArr::Service>(names[3], QosProfile::default())?;
    let log = logger.clone();
    spawner.spawn_local(async move {
        while let Some(req) = srv.next().await {
            let mut res = Frenet2GlobArr::Response::default();
            match server
                .borrow()
                .frenet2glob_arr(&req.message.s, &req.message.d)
            {
                Ok(Some((x, y))) => {
                    res.x = x;
                    res.y = y;
                }
                Ok(None) => r2r::log_warn!(&log, "[Frenet Conversion] No global trajectory yet."),
                Err(e) => r2r::log_error!(&log, "[Frenet Conversion] {e}"),
            }
            let _ = req.respond(res);
        }
    })?;

    r2r::log_info!(
        &logger,
        "[Frenet Conversion] Frenet Conversion Server ready."
    );
    spin(node, pool)
}
