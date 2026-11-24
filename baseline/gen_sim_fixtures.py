#!/usr/bin/env python3
"""Generate golden fixtures from the ORIGINAL f110_gym for Rust parity tests.

Scan noise is disabled here (numpy's and Rust's RNG streams differ by design),
so every value compared is deterministic.
"""
import json
import os
import sys

import numpy as np
import gymnasium as gym
from f110_gym.envs.base_classes import Integrator, RaceCar

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
MAP = os.path.join(ROOT, "unicorn-racing-stack/stack_master/maps/f/f")
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "fixtures", "sim_golden.json")

PARAMS = dict(mu=1.0489, C_Sf=4.718, C_Sr=5.4562, lf=0.15875, lr=0.17145, h=0.074, m=3.47,
              I=0.04712, s_min=-0.4189, s_max=0.4189, sv_min=-3.2, sv_max=3.2, v_switch=7.319,
              a_max=9.51, v_min=-5.0, v_max=20.0, width=0.2032, length=0.58)


def controls(t):
    """Scripted inputs: acceleration, sinusoidal steering, braking, reverse."""
    if t < 3.0:
        ego = [0.25 * np.sin(2.0 * t), min(6.0, 2.0 * t)]
    elif t < 4.0:
        ego = [-0.3, 1.0]
    else:
        ego = [0.1, -1.0]
    opp = [0.1 * np.cos(t), 1.5]
    return [ego, opp]


def run(name, integrator, poses, steps, num_beams):
    RaceCar.scan_simulator = None  # class-level singleton: must be rebuilt per beam count
    env = gym.make("f110_gym:f110-v0", map=MAP, map_ext=".png", params=PARAMS, num_agents=2,
                   timestep=0.0125, integrator=integrator, num_beams=num_beams, scan_fov=4.7,
                   disable_env_checker=True)
    sim = env.unwrapped.sim
    original_scan = RaceCar.scan_simulator.scan
    RaceCar.scan_simulator.scan = lambda pose, rng, std_dev=0.01: original_scan(pose, None)

    obs, *_ = env.reset(poses=np.array(poses))
    frames = []
    for k in range(steps):
        t = k * 0.0125
        cmd = controls(t)
        obs, *_ = env.step(np.array(cmd))
        frame = {
            "cmd": cmd,
            "state": [a.state.tolist() for a in sim.agents],
            "collisions": [float(c) for c in obs["collisions"]],
        }
        if k % 25 == 0:
            frame["scans"] = [np.asarray(s).tolist() for s in obs["scans"]]
        frames.append(frame)
    env.close()
    return {"name": name, "integrator": integrator.name, "poses": poses, "num_beams": num_beams,
            "dt": 0.0125, "frames": frames}


def main():
    cases = [
        # Open-space driving with a second car in view: covers ST dynamics and overlay.
        run("rk4_two_cars", Integrator.RK4, [[0.5, 1.25, -0.7], [2.0, 0.5, 0.0]], 480, 1080),
        run("euler_two_cars", Integrator.Euler, [[0.5, 1.25, -0.7], [2.0, 0.5, 0.0]], 240, 361),
        # Starts pointing at a wall: covers environment collision handling.
        run("rk4_wall_hit", Integrator.RK4, [[0.5, 1.25, 2.4], [2.0, 0.5, 0.0]], 480, 1080),
    ]
    with open(OUT, "w") as f:
        json.dump({"map": "unicorn-racing-stack/stack_master/maps/f/f.yaml", "cases": cases}, f)
    print(f"wrote {OUT} ({os.path.getsize(OUT) / 1e6:.1f} MB)")
    for c in cases:
        hits = sum(1 for fr in c["frames"] if fr["collisions"][0])
        print(c["name"], "frames", len(c["frames"]), "ego-collision-frames", hits,
              "final", np.round(c["frames"][-1]["state"][0], 3).tolist())


if __name__ == "__main__":
    sys.exit(main())
