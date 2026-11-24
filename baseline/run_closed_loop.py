#!/usr/bin/env python3
"""Closed-loop time trial using the ORIGINAL Python code, without ROS.

Runs f110_gym + controller/combined/src/Controller.py + FrenetConverter with the same
scheduling as crates/unicorn-stack/src/timetrial.rs, and records a golden trajectory and
timing data. Scan noise is off, so a matching implementation must follow the same path.
"""
import argparse
import json
import math
import os
import sys
import time
import types

T0 = time.perf_counter()

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
URS = os.path.join(ROOT, "unicorn-racing-stack")

# Controller.py imports visualization_msgs only for debug markers; stub it, ROS is absent here.
vm = types.ModuleType("visualization_msgs")
vmm = types.ModuleType("visualization_msgs.msg")
class _Any:
    SPHERE = 2
    def __init__(self):
        self.markers = []
    def __getattr__(self, name):
        value = _Any()
        object.__setattr__(self, name, value)
        return value
vmm.Marker = _Any
vmm.MarkerArray = _Any
vm.msg = vmm
sys.modules["visualization_msgs"] = vm
sys.modules["visualization_msgs.msg"] = vmm
sys.path[:0] = [os.path.join(URS, "controller/controller/combined/src"),
                os.path.join(URS, "race_utils/f110_utils/libs/frenet_conversion/frenet_conversion")]

import numpy as np
import yaml
import gymnasium as gym
from f110_gym.envs.base_classes import RaceCar
from Controller import Controller
from frenet_converter import FrenetConverter

PARAMS = dict(mu=1.0489, C_Sf=4.718, C_Sr=5.4562, lf=0.15875, lr=0.17145, h=0.074, m=3.47,
              I=0.04712, s_min=-0.4189, s_max=0.4189, sv_min=-3.2, sv_max=3.2, v_switch=7.319,
              a_max=9.51, v_min=-5.0, v_max=20.0, width=0.2032, length=0.58)
DT = 0.0125
CTRL_DT = 0.02
SCAN_BEAMS = 2160
HORIZON = 80


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default="f")
    ap.add_argument("--duration", type=float, default=45.0)
    ap.add_argument("--speed-scale", type=float, default=1.0)
    ap.add_argument("--noise", action="store_true")
    ap.add_argument("--golden", default=None)
    ap.add_argument("--summary", default=None)
    args = ap.parse_args()

    map_dir = os.path.join(URS, "stack_master/maps", args.map)
    wp = json.load(open(os.path.join(map_dir, "global_waypoints.json")))["global_traj_wpnts_iqp"]["wpnts"]
    cfg = yaml.safe_load(open(os.path.join(URS, "stack_master/config/controller.yaml")))
    p = cfg["controller_manager"]["ros__parameters"]

    xs = np.array([w["x_m"] for w in wp])
    ys = np.array([w["y_m"] for w in wp])
    conv = FrenetConverter(xs, ys)
    track_length = wp[-1]["s_m"]

    def row(w):
        width = w["d_right"] + w["d_left"]
        share = min(w["d_left"], w["d_right"]) / width if width != 0 else 0
        return [w["x_m"], w["y_m"], w["vx_mps"] * args.speed_scale, share, w["s_m"],
                w["kappa_radpm"], w["psi_rad"], w["ax_mps2"], w["d_m"]]
    table = np.array([row(w) for w in wp])

    ctl = Controller(p["t_clip_min"], p["t_clip_max"], p["m_l1"], p["q_l1"], p["curvature_factor"],
                     p["KP"], p["KI"], p["KD"], p["heading_error_thres"], p["steer_gain_for_speed"],
                     p["future_constant"], p["speed_lookahead"], p["lat_err_coeff"],
                     p["acc_scaler_for_steer"], p["dec_scaler_for_steer"], p["start_scale_speed"],
                     p["end_scale_speed"], p["downscale_factor"], p["speed_lookahead_for_steer"],
                     p["trailing_gap"], p["trailing_vel_gain"], p["trailing_p_gain"], p["trailing_i_gain"],
                     p["trailing_d_gain"], p["blind_trailing_speed"], 50, 0.321,
                     p["speed_factor_for_lat_err"], p["speed_factor_for_curvature"], p["speed_diff_thres"],
                     p["start_speed"], p["start_curvature_factor"], p["AEB_thres"], conv)

    env = gym.make("f110_gym:f110-v0", map=os.path.join(map_dir, args.map), map_ext=".png", params=PARAMS,
                   num_agents=1, timestep=DT, num_beams=SCAN_BEAMS, scan_fov=4.7, disable_env_checker=True)
    sim = env.unwrapped.sim
    if not args.noise:
        scan_fn = RaceCar.scan_simulator.scan
        RaceCar.scan_simulator.scan = lambda pose, rng, std_dev=0.01: scan_fn(pose, None)

    start = [wp[0]["x_m"], wp[0]["y_m"], wp[0]["psi_rad"]]
    env.reset(poses=np.array([start]))
    startup_s = time.perf_counter() - T0

    steps = int(round(args.duration / DT))
    cmd = np.array([[0.0, 0.0]])
    next_ctrl = 0.0
    trace, sim_times, ctl_times, errors = [], [], [], []
    acc_now = np.zeros(10)
    progress, prev_s, lap_times, last_lap_t, collided_at = 0.0, 0.0, [], 0.0, None

    for k in range(steps):
        t = k * DT
        if t >= next_ctrl - 1e-12:
            next_ctrl += CTRL_DT
            st = sim.agents[0].state
            yaw = math.atan2(math.sin(st[4]), math.cos(st[4]))
            pos = np.array([[st[0], st[1], yaw]])
            c0 = time.perf_counter()
            dist = np.hypot(xs - st[0], ys - st[1])
            i0 = int(np.argmin(dist))
            local = table[(i0 + np.arange(HORIZON)) % len(table)]
            s, d = conv.get_frenet(np.array([st[0]]), np.array([st[1]]))
            fr = np.array([s[0], d[0], st[3], 0.0])
            ctl.speed_now = st[3]
            ctl.yaw_rate = 0.0
            speed, _, _, steer, *_ = ctl.main_loop("GB_TRACK", pos, local, st[3], None, fr, acc_now, track_length)
            ctl_times.append(time.perf_counter() - c0)
            cmd = np.array([[float(steer), float(speed)]])

            errors.append(abs(d[0]))
            ds = s[0] - prev_s
            if ds < -track_length / 2:
                ds += track_length
            elif ds > track_length / 2:
                ds -= track_length
            progress += ds
            prev_s = s[0]
            if progress >= track_length * (len(lap_times) + 1):
                lap_times.append(t - last_lap_t)
                last_lap_t = t
        s0 = time.perf_counter()
        obs, *_ = env.step(cmd)
        sim_times.append(time.perf_counter() - s0)
        if obs["collisions"][0] and collided_at is None:
            collided_at = t
        if k % 20 == 0:
            trace.append({"k": k, "state": sim.agents[0].state.tolist(), "cmd": cmd[0].tolist()})

    def stats(a):
        a = np.array(a) * 1e6
        return {"mean_us": float(a.mean()), "p50_us": float(np.percentile(a, 50)),
                "p99_us": float(np.percentile(a, 99)), "max_us": float(a.max())}

    summary = {"impl": "python", "map": args.map, "duration_s": args.duration, "steps": steps,
               "laps": lap_times, "collided_at": collided_at, "mean_abs_d": float(np.mean(errors)),
               "max_abs_d": float(np.max(errors)), "startup_s": startup_s, "sim_step": stats(sim_times),
               "control_step": stats(ctl_times), "total_wall_s": time.perf_counter() - T0,
               "realtime_factor": args.duration / (sum(sim_times) + sum(ctl_times))}
    print(json.dumps(summary, indent=2))
    if args.summary:
        json.dump(summary, open(args.summary, "w"), indent=2)
    if args.golden:
        json.dump({"map": args.map, "speed_scale": args.speed_scale, "trace": trace}, open(args.golden, "w"))


if __name__ == "__main__":
    main()
