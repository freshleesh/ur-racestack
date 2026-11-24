#!/usr/bin/env python3
"""Golden fixtures for crates/unicorn-pf from the ORIGINAL range_libc, RaycastEngine and particle
filters (both stacks). Needs baseline/build_range_libc.sh first.

    baseline/.env/bin/python baseline/gen_unicorn_pf_fixtures.py [--big PATH]

Writes baseline/fixtures/pf_golden.json and pf_rays.bin. --big also writes a larger ray comparison
set to PATH (read by the Rust test when PF_BIG_RAYS points at it).
"""
import argparse
import importlib.util
import json
import math
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ros_stubs
from ros_stubs import CAC, URS, Msg, NumpyProxy, ReplayRandom

ros_stubs.install()
import numpy as np
import yaml

sys.path.insert(0, os.path.join(URS, "state_estimation/particle_filter"))
sys.path.insert(0, os.path.join(URS, "race_utils/raycaster"))
import range_libc  # noqa: E402
from raycaster import RaycastEngine  # noqa: E402
from particle_filter import particle_filter as urs_pf  # noqa: E402
from particle_filter import utils as Utils  # noqa: E402

spec = importlib.util.spec_from_file_location("cac_pf", os.path.join(CAC, "slam/particle_filter/particle_filter/particle_filter.py"))
cac_pf = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cac_pf)

MAP_YAML = os.path.join(URS, "stack_master/maps/f/f.yaml")
OUT = os.path.join(HERE, "fixtures")


def enc(x):
    """JSON cannot carry NaN or infinities; the Rust reader accepts these strings."""
    x = float(x)
    if math.isnan(x):
        return "nan"
    if math.isinf(x):
        return "inf" if x > 0 else "-inf"
    return x


def enc_list(a):
    return [enc(v) for v in np.asarray(a).flatten()]


def pf_params(**over):
    p = yaml.safe_load(open(os.path.join(URS, "stack_master/config/pf.yaml")))["particle_filter"]["ros__parameters"]
    p = dict(p)
    p.update(over)
    return p


def make_pf(module=urs_pf, seed=None, **over):
    ros_stubs.PARAMS = pf_params(**over)
    ros_stubs.MAP_MESSAGE = ros_stubs.load_map_message(MAP_YAML)
    module.np = NumpyProxy(ReplayRandom(seed)) if seed is not None else NumpyProxy(np.random)
    cls = module.ParticleFiler
    return cls()


def ray_queries(occ, res, ox, oy, n, rng):
    ys, xs = np.where(~occ)
    k = rng.integers(0, len(xs), n)
    q = np.zeros((n, 3))
    q[:, 0] = ox + (xs[k] + rng.random(n)) * res
    q[:, 1] = oy + (ys[k] + rng.random(n)) * res
    q[:, 2] = rng.uniform(-2 * np.pi, 4 * np.pi, n)
    # 10% anywhere, including off-map and inside walls; 5% far outside.
    m = n // 10
    q[:m, 0] = rng.uniform(ox - 2, ox + occ.shape[1] * res + 2, m)
    q[:m, 1] = rng.uniform(oy - 2, oy + occ.shape[0] * res + 2, m)
    m2 = n // 20
    q[m:m + m2, 0] = rng.uniform(-1e3, 1e3, m2)
    q[m:m + m2, 1] = rng.uniform(-1e3, 1e3, m2)
    return q.astype(np.float32)


def write_rays(path, q, r, ang_q, angles, ang_r):
    with open(path, "wb") as f:
        f.write(struct.pack("<III", len(q), len(ang_q), len(angles)))
        f.write(q.astype("<f4").tobytes())
        f.write(r.astype("<f4").tobytes())
        f.write(ang_q.astype("<f4").tobytes())
        f.write(angles.astype("<f4").tobytes())
        f.write(ang_r.astype("<f4").tobytes())


def gen_rays(path, n, seed):
    occ, res, origin = RaycastEngine.load_map_yaml(MAP_YAML)
    e = RaycastEngine("rm", max_range_m=10.0).set_map(occ, res, origin)
    rng = np.random.default_rng(seed)
    q = ray_queries(occ, res, origin[0], origin[1], n, rng)
    out = np.zeros(n, np.float32)
    e._rl.calc_range_many(q, out)
    aq = ray_queries(occ, res, origin[0], origin[1], max(n // 400, 1), rng)
    ang = np.linspace(-2.35, 2.35, 120).astype(np.float32)
    ao = np.zeros(len(aq) * len(ang), np.float32)
    e._rl.calc_range_repeat_angles(aq, ang, ao)
    write_rays(path, q, out, aq, ang, ao)
    print(f"{path}: {n} + {ao.size} rays, {os.path.getsize(path) / 1e6:.1f} MB")


def gen_engine():
    occ, res, origin = RaycastEngine.load_map_yaml(MAP_YAML)
    e = RaycastEngine("rm", max_range_m=10.0).set_map(occ, res, origin)
    e5 = RaycastEngine("rm", max_range_m=5.0).set_map(occ, res, origin)
    cases = []
    poses = [[0.5, 1.25, -0.7], [2.0, 0.5, 0.0], [5.0, -3.0, 2.1], [-4.0, 4.0, 9.0], [50.0, 50.0, 1.0]]
    for pose in poses:
        p = np.array(pose)
        for beams, fov in ((1080, 4.7), (2160, 4.7), (361, 6.28), (2, 1.0)):
            c = {"pose": pose, "beams": beams, "fov": fov}
            c["max"] = enc_list(e.scan(p, beams, fov))
            c["nan"] = enc_list(e.scan(p, beams, fov, miss=np.nan))
            c["short"] = enc_list(e.scan(p, beams, fov, max_range=3.0, miss=np.nan))
            c["engine5"] = enc_list(e5.scan(p, beams, fov))
            opp = [[pose[0] + 1.0, pose[1] + 0.2, 0.4]]
            obs = [[pose[0] + 0.5, pose[1] - 1.0, 0.15], [pose[0] - 2.0, pose[1], 0.3]]
            c["dyn_none"] = enc_list(e.scan_with_dynamics(p, beams, fov))
            c["dyn_all"] = enc_list(e.scan_with_dynamics(p, beams, fov, opp_poses=opp, obstacles=obs))
            c["dyn_size"] = enc_list(e.scan_with_dynamics(p, beams, fov, opp_poses=opp, opp_size=(0.2, 0.2), miss=None))
            c["opp"] = opp
            c["obs"] = obs
            cases.append(c)
    return cases


def run_sensor_cases():
    out = []
    rng = np.random.default_rng(7)
    particles = np.column_stack([rng.uniform(-5, 25, 60), rng.uniform(-8, 20, 60), rng.uniform(-7, 7, 60)])
    particles[0] = [0.77, 1.03, -0.7]
    particles[1] = [1000.0, 1000.0, 0.0]
    angles = np.linspace(-2.35, 2.35, 24).astype(np.float32)
    obs = rng.uniform(0.1, 9.5, 24).astype(np.float32)
    obs[3] = np.nan
    obs[4] = np.inf
    obs[5] = 25.0
    obs_neg = obs.copy()
    obs_neg[6] = -0.3
    for variant in (0, 1, 2, 3, 4):
        pf = make_pf(rangelib_variant=variant, max_particles=60)
        pf.downsampled_angles = angles
        pf.first_sensor_update = True
        o = (obs if variant == 0 else obs_neg).copy()
        w = np.ones(60) / 60
        pf.weights = w
        pf.sensor_model(particles.copy(), o, pf.weights)
        out.append({"variant": variant, "weights": enc_list(pf.weights), "obs": enc_list(obs if variant == 0 else obs_neg)})
    return {"particles": enc_list(particles), "angles": enc_list(angles), "cases": out}


def replay(module, label, n_updates, n_particles, velocity, seed, **over):
    """One MCL run with the replay RNG on a scripted drive along the raceline."""
    ros_stubs.TfBuffer.transform = (0.27, 0.0, 0.0) if velocity else None
    pf = make_pf(module=module, seed=seed, max_particles=n_particles, **over)
    wp = json.load(open(os.path.join(URS, "stack_master/maps/f/global_waypoints.json")))["global_traj_wpnts_iqp"]["wpnts"]
    occ, res, origin = RaycastEngine.load_map_yaml(MAP_YAML)
    eng = RaycastEngine("rm", max_range_m=10.0).set_map(occ, res, origin)
    frames = []
    init = wp[0]
    laser_x = init["x_m"] + 0.27 * math.cos(init["psi_rad"])
    laser_y = init["y_m"] + 0.27 * math.sin(init["psi_rad"])
    pf.initialize_particles_pose(Msg(position=Msg(x=laser_x, y=laser_y),
                                     orientation=Msg(x=0.0, y=0.0, z=math.sin(init["psi_rad"] / 2), w=math.cos(init["psi_rad"] / 2))))
    after_init = np.array(pf.particles)
    beams = 2160
    t = 0.0
    prev = None
    noise = np.random.default_rng(seed + 1)
    for k in range(n_updates):
        w = wp[(k * 2) % len(wp)]
        pose = np.array([w["x_m"] + 0.27 * math.cos(w["psi_rad"]), w["y_m"] + 0.27 * math.sin(w["psi_rad"]), w["psi_rad"]])
        scan = eng.scan(pose, beams, 4.7, miss=np.nan).astype(np.float32)
        scan = (scan + noise.normal(0, 0.01, beams)).astype(np.float32)
        keep = scan[::18]
        ranges = np.zeros(beams, np.float32)
        ranges[::18] = keep
        speed = float(w["vx_mps"]) * 0.5
        yaw_rate = float(w["kappa_radpm"]) * speed
        stamp = ros_stubs.Stamp(t)
        scan_msg = Msg(angle_min=-2.35, angle_max=2.35, ranges=ranges, header=Msg(stamp=stamp))
        odom_msg = Msg(pose=Msg(pose=Msg(position=Msg(x=pose[0], y=pose[1]),
                                         orientation=Msg(x=0.0, y=0.0, z=math.sin(pose[2] / 2), w=math.cos(pose[2] / 2)))),
                       twist=Msg(twist=Msg(linear=Msg(x=speed), angular=Msg(z=yaw_rate))), header=Msg(stamp=stamp))
        pf.pubs["/pf/pose/odom"].msgs.clear()
        pf.odomCB(odom_msg) if velocity else None
        pf.lidarCB(scan_msg)
        if not velocity:
            pf.odomCB(odom_msg)
        msg = pf.pubs["/pf/pose/odom"].last
        frame = {"t": t, "pose_in": pose.tolist(), "speed": speed, "yaw_rate": yaw_rate, "ranges": enc_list(keep)}
        if pf.inferred_pose is not None and msg is not None:
            frame["inferred"] = pf.inferred_pose.tolist()
            frame["cov"] = np.asarray(msg.pose.covariance.__dict__["_items"]["slice(None, 9, None)"]).tolist()
            frame["odom"] = [msg.pose.pose.position.x, msg.pose.pose.position.y,
                             2 * math.atan2(msg.pose.pose.orientation.z, msg.pose.pose.orientation.w)]
            frame["head"] = pf.particles[:3].tolist()
            frame["checksum"] = float(np.sum(pf.particles))
        frames.append(frame)
        t += 0.025
        prev = pose
    return {"label": label, "velocity": velocity, "seed": seed, "n_particles": n_particles, "beams": beams,
            "params": {k: v for k, v in over.items()}, "laser0": [laser_x, laser_y, init["psi_rad"]],
            "init_head": after_init[:3].tolist(), "init_checksum": float(after_init.sum()), "frames": frames}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--big", default=None)
    args = ap.parse_args()

    # numpy.random.choice with p is inverse-CDF sampling: the assumption behind propose().
    np.random.seed(5)
    p = np.random.random(1000)
    p /= p.sum()
    a = np.random.choice(np.arange(1000), 1000, p=p)
    np.random.seed(5)
    np.random.random(1000)
    cdf = np.cumsum(p)
    cdf /= cdf[-1]
    b = cdf.searchsorted(np.random.random_sample(1000), side="right")
    assert np.array_equal(a, b), "np.random.choice is not plain inverse-CDF"

    gen_rays(os.path.join(OUT, "pf_rays.bin"), 200000, 11)
    if args.big:
        gen_rays(args.big, 5000000, 13)

    golden = {"engine": gen_engine(), "sensor": run_sensor_cases()}

    # Sensor tables for two parameter sets.
    tables = []
    for over in ({}, {"sigma_hit": 5.0, "max_range": 5, "z_short": 0.05}):
        pf = make_pf(max_particles=10, **over)
        tables.append({"over": over, "max_range_px": pf.MAX_RANGE_PX, "table": pf.sensor_model_table.flatten().tolist()})
    golden["tables"] = tables

    # Deterministic pieces.
    pf = make_pf(max_particles=5, motion_dispersion_x=0.0, motion_dispersion_y=0.0, motion_dispersion_theta=0.0)
    pts = np.array([[0.0, 0.0, 0.0], [1.0, 2.0, 1.0], [-3.0, 4.0, -2.5], [10.0, -7.0, 8.0], [0.5, 0.5, 3.14]])
    motion = []
    for a in ([0.1, 0.0, 0.05], [0.0, -0.2, -1.0], [1.5, 0.3, 0.0]):
        q = pts.copy()
        pf.motion_model(q, np.array(a))
        motion.append({"action": a, "out": q.tolist()})
    golden["motion"] = {"particles": pts.tolist(), "cases": motion}
    pf.particles = pts.copy()
    pf.weights = np.array([0.1, 0.2, 0.3, 0.25, 0.15])
    golden["expected"] = {"particles": pts.tolist(), "weights": pf.weights.tolist(), "pose": pf.expected_pose().tolist(),
                          "cov": np.cov(pf.particles, rowvar=False, ddof=0, aweights=pf.weights).flatten().tolist()}
    pf.bl2laser = (0.27, 0.05, 0.1)
    golden["bl2laser"] = {"pose": [1.0, 2.0, 0.7], "t": [0.27, 0.05, 0.1], "out": list(pf._laser_pose_to_base_link([1.0, 2.0, 0.7]))}

    info = ros_stubs.load_map_message(MAP_YAML).info
    conv = np.array([[10.0, 20.0, 0.1], [0.0, 0.0, 0.0]])
    Utils.map_to_world(conv, info)
    golden["map_to_world"] = conv.tolist()
    Utils.world_to_map(conv, info)
    golden["world_to_map"] = conv.tolist()

    # Global initialization under the replay RNG.
    pf = make_pf(seed=99, max_particles=200)
    golden["global_init"] = {"seed": 99, "particles": pf.particles.tolist()}

    # Whole-filter replays.
    golden["replays"] = [
        replay(urs_pf, "unicorn_v2", 120, 300, True, 1234),
        replay(urs_pf, "unicorn_v3", 40, 200, True, 77, rangelib_variant=3),
        replay(urs_pf, "unicorn_v1", 40, 200, True, 78, rangelib_variant=1),
        replay(cac_pf, "cac_rm_v2", 120, 300, False, 4321, motion_dispersion_y=0.025),
    ]

    with open(os.path.join(OUT, "pf_golden.json"), "w") as f:
        json.dump(golden, f)
    print("pf_golden.json", os.path.getsize(os.path.join(OUT, "pf_golden.json")) / 1e6, "MB")


if __name__ == "__main__":
    main()
