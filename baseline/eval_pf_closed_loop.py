#!/usr/bin/env python3
"""Time trial on the ORIGINAL code with the controller fed by the ORIGINAL particle filter:
f110_gym + Controller.py + particle_filter.py (real range_libc), scheduling as in `pf_eval closed`.
Scans come from RaycastEngine as in gym_bridge; the gym's own scan only serves its collision check.
"""
import argparse
import array
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ros_stubs
from ros_stubs import URS, Msg

ros_stubs.install()
sys.path[:0] = [os.path.join(URS, "controller/controller/combined/src"),
                os.path.join(URS, "race_utils/f110_utils/libs/frenet_conversion/frenet_conversion"),
                os.path.join(URS, "race_utils/raycaster")]
import numpy as np
import yaml
import gymnasium as gym
from f110_gym.envs.base_classes import RaceCar
from Controller import Controller
from frenet_converter import FrenetConverter
from raycaster import RaycastEngine
import eval_pf_localization as ev

PARAMS = dict(mu=1.0489, C_Sf=4.718, C_Sr=5.4562, lf=0.15875, lr=0.17145, h=0.074, m=3.47,
              I=0.04712, s_min=-0.4189, s_max=0.4189, sv_min=-3.2, sv_max=3.2, v_switch=7.319,
              a_max=9.51, v_min=-5.0, v_max=20.0, width=0.2032, length=0.58)
DT, CTRL_DT, DECIM, BEAMS, FOV, HORIZON, LASER = 0.0125, 0.02, 2, 2160, 4.7, 80, 0.27


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--duration", type=float, default=60.0)
    ap.add_argument("--particles", type=int, default=2000)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    map_dir = os.path.join(URS, "stack_master/maps/f")
    wp = json.load(open(os.path.join(map_dir, "global_waypoints.json")))["global_traj_wpnts_iqp"]["wpnts"]
    p = yaml.safe_load(open(os.path.join(URS, "stack_master/config/controller.yaml")))["controller_manager"]["ros__parameters"]
    xs = np.array([w["x_m"] for w in wp])
    ys = np.array([w["y_m"] for w in wp])
    conv = FrenetConverter(xs, ys)
    length = wp[-1]["s_m"]

    def row(w):
        width = w["d_right"] + w["d_left"]
        share = min(w["d_left"], w["d_right"]) / width if width != 0 else 0
        return [w["x_m"], w["y_m"], w["vx_mps"], share, w["s_m"], w["kappa_radpm"], w["psi_rad"], w["ax_mps2"], w["d_m"]]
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
    env = gym.make("f110_gym:f110-v0", map=os.path.join(map_dir, "f"), map_ext=".png", params=PARAMS,
                   num_agents=1, timestep=DT, num_beams=BEAMS, scan_fov=FOV, disable_env_checker=True)
    sim = env.unwrapped.sim
    scan_fn = RaceCar.scan_simulator.scan
    RaceCar.scan_simulator.scan = lambda pose, rng, std_dev=0.01: scan_fn(pose, None)

    occ, res, origin = RaycastEngine.load_map_yaml(os.path.join(map_dir, "f.yaml"))
    eng = RaycastEngine("rm", max_range_m=10.0).set_map(occ, res, origin)
    noise = np.random.default_rng(a.seed)
    v_scale = 1.0 + 0.01 * noise.normal()
    w_bias = 0.01 * noise.normal()

    pf = ev.make_filter(a.particles, a.seed + 1000)
    start = [wp[0]["x_m"], wp[0]["y_m"], wp[0]["psi_rad"]]
    ev.set_pose(pf, start[0] + LASER * math.cos(start[2]), start[1] + LASER * math.sin(start[2]), start[2])
    env.reset(poses=np.array([start]))
    pub = pf.pubs["/pf/pose/odom"]

    est = list(start)
    speed = 0.0
    cmd = np.array([[0.0, 0.0]])
    next_ctrl = 0.0
    progress = prev_s = true_progress = true_prev = 0.0
    collided_at = None
    pos_err, yaw_err, d_true = [], [], []
    acc_now = np.zeros(10)
    steps = int(round(a.duration / DT))
    for k in range(steps):
        t = k * DT
        if t >= next_ctrl - 1e-12:
            next_ctrl += CTRL_DT
            yaw = math.atan2(math.sin(est[2]), math.cos(est[2]))
            pos = np.array([[est[0], est[1], yaw]])
            i0 = int(np.argmin(np.hypot(xs - est[0], ys - est[1])))
            local = table[(i0 + np.arange(HORIZON)) % len(table)]
            s, d = conv.get_frenet(np.array([est[0]]), np.array([est[1]]))
            fr = np.array([s[0], d[0], speed, 0.0])
            ctl.speed_now = speed
            ctl.yaw_rate = 0.0
            out_speed, _, _, steer, *_ = ctl.main_loop("GB_TRACK", pos, local, speed, None, fr, acc_now, length)
            cmd = np.array([[float(steer), float(out_speed)]])
            ds = s[0] - prev_s
            ds -= length * round(ds / length)
            progress += ds
            prev_s = s[0]
            st = sim.agents[0].state
            ts, td = conv.get_frenet(np.array([st[0]]), np.array([st[1]]))
            dts = ts[0] - true_prev
            dts -= length * round(dts / length)
            true_progress += dts
            true_prev = ts[0]
            d_true.append(abs(td[0]))
        obs, *_ = env.step(cmd)
        if obs["collisions"][0] and collided_at is None:
            collided_at = t
        if (k + 1) % DECIM == 0:
            st = sim.agents[0].state
            yaw = st[4]
            lp = np.array([st[0] + LASER * math.cos(yaw), st[1] + LASER * math.sin(yaw), yaw])
            scan = eng.scan_with_dynamics(lp, BEAMS, FOV, miss=np.nan) + noise.normal(0, 0.01, BEAMS)
            speed = st[3] * v_scale + noise.normal(0, 0.05)
            wz = st[5] + w_bias + noise.normal(0, 0.05)
            pf.odomCB(Msg(twist=Msg(twist=Msg(linear=Msg(x=speed), angular=Msg(z=wz)))))
            msg = Msg(angle_min=-FOV / 2, angle_max=FOV / 2, ranges=array.array("f", scan.astype(np.float32).tobytes()),
                      header=Msg(stamp=ros_stubs.Stamp(t + DT)))
            pf.lidarCB(msg)
            m = pub.msgs[-1]
            pub.msgs.clear()
            est = [m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w)]
            if t > 2.0:
                pos_err.append(math.hypot(est[0] - st[0], est[1] - st[1]))
                dy = (est[2] - st[4]) % (2 * math.pi)
                yaw_err.append(min(dy, 2 * math.pi - dy))
    rmse = lambda v: float(np.sqrt(np.mean(np.square(v))))
    out = {"impl": "python", "seed": a.seed, "particles": a.particles, "duration": a.duration, "collided_at": collided_at,
           "laps_true": true_progress / length, "laps_estimated": progress / length,
           "pos_rmse": rmse(pos_err), "pos_max": max(pos_err), "yaw_rmse": rmse(yaw_err), "yaw_max": max(yaw_err),
           "mean_abs_d": float(np.mean(d_true)), "max_abs_d": float(np.max(d_true))}
    json.dump(out, open(a.out, "w"))
    print(json.dumps(out))


if __name__ == "__main__":
    main()
