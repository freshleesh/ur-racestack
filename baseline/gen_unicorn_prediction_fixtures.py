#!/usr/bin/env python3
"""Golden data for crates/unicorn-prediction, produced by the ORIGINAL Python nodes and sklearn.

Run with --ccma-dir baseline/vendor to use the real `ccma` package. That also writes
prediction_ccma.json. Without the flag `ccma` is a pass-through stub (see prediction_harness.py). Writes baseline/fixtures/prediction_*.json.
"""
import argparse
import copy
import os
import subprocess
import sys
import time as pytime
import types

import numpy as np

from prediction_harness import (Bag, GpThread, Node, Obstacle, ObstacleArray, OppWpnt, OpponentTrajectory, ProjOppPoint, Stop, WpntArray,
                                dump, install_stubs, load_wpnts)

_ap = argparse.ArgumentParser()
_ap.add_argument("--ccma-dir", default=None)
_ap.add_argument("--only", default=None)
ARGS = _ap.parse_args()
install_stubs(ARGS.ccma_dir)

from scipy.optimize import fmin_l_bfgs_b  # noqa: E402
from sklearn.base import clone  # noqa: E402
from sklearn.gaussian_process import GaussianProcessRegressor  # noqa: E402
from sklearn.gaussian_process.kernels import RBF, ConstantKernel, Matern, WhiteKernel  # noqa: E402
import gaussian_process_opp_traj as gp_mod  # noqa: E402
import opp_prediction as pred_mod  # noqa: E402
import opponent_trajectory as coll_mod  # noqa: E402
import predictor_opponent_trajectory as predictor_mod  # noqa: E402
from prediction_node import PredictionNode  # noqa: E402

WPNTS = load_wpnts()
L = WPNTS[-1].s_m
S = np.array([w.s_m for w in WPNTS])
VX = np.array([w.vx_mps for w in WPNTS])


def kernel_vs():
    return ConstantKernel(0.5, (1e-6, 1e3)) * RBF(length_scale=1.0) + ConstantKernel(0.2, (1e-6, 1e3)) * WhiteKernel(noise_level=1)


def kernel_d():
    return ConstantKernel(0.5, (1e-6, 1e3)) * Matern(length_scale=1.0, nu=3 / 2) + ConstantKernel(0.2, (1e-6, 1e3)) * WhiteKernel(noise_level=1)


# ---------- Direct GP comparison ----------

def gp_case(name, x, y, q):
    x, y, q = np.asarray(x, float), np.asarray(y, float), np.asarray(q, float)
    out = {"name": name, "x": x, "y": y, "q": q, "kernels": {}}
    for kname, kern in (("rbf", kernel_vs()), ("matern", kernel_d())):
        evals, evals_fg = [], []
        info = {}

        def optimizer(obj_func, initial_theta, bounds):
            def logged(t):
                evals.append(np.array(t))
                f, g = obj_func(t)
                evals_fg.append(np.concatenate([[f], g]))
                return f, g
            sol, val, d = fmin_l_bfgs_b(logged, initial_theta, bounds=bounds)
            info.update(nit=d["nit"], funcalls=d["funcalls"], warnflag=d["warnflag"])
            return sol, val

        r = {}
        fitted = None
        try:
            gpr = GaussianProcessRegressor(kernel=kern, optimizer=optimizer)
            gpr.fit(x.reshape(-1, 1), y.reshape(-1, 1))
            mean, std = gpr.predict(q.reshape(-1, 1), return_std=True)
            r["fit"] = {"theta": gpr.kernel_.theta, "lml": gpr.log_marginal_likelihood_value_, "mean": mean, "std": std,
                        "evals": np.array(evals)[:12], "evals_fg": np.array(evals_fg)[:12], "nfev": len(evals), **info}
            fitted = gpr.kernel_.theta
        except Exception as e:
            r["fit_error"] = type(e).__name__
        fixed = []
        thetas = [kern.theta, np.array([2.0, -1.0, -3.0, -2.0]), np.array([-5.0, 3.0, -1.0, -8.0]), kern.bounds[:, 0], kern.bounds[:, 1]]
        if fitted is not None:
            thetas.append(fitted)
        for th in thetas:
            k = clone(kern)
            k.theta = th
            try:
                g = GaussianProcessRegressor(kernel=k, optimizer=None)
                g.fit(x.reshape(-1, 1), y.reshape(-1, 1))
                lml, grad = g.log_marginal_likelihood(th, eval_gradient=True)
                m, s = g.predict(q.reshape(-1, 1), return_std=True)
                fixed.append({"theta": th, "lml": lml, "grad": grad, "mean": m, "std": s})
            except Exception as e:
                fixed.append({"theta": th, "error": type(e).__name__})
        r["fixed"] = fixed
        out["kernels"][kname] = r
    return out


def gp_cases():
    rng = np.random.default_rng(1)
    lap = np.arange(0.0, L, 0.2)
    lap_q = S[:-1]
    d_lap = 0.3 * np.sin(2 * np.pi * lap / L * 3) + 0.01 * rng.standard_normal(lap.size)
    v_lap = np.interp(lap, S, VX) + 0.05 * rng.standard_normal(lap.size)
    half = lap < L / 2
    return [
        gp_case("lap_vs", lap, v_lap, lap_q),
        gp_case("lap_d", lap, d_lap, lap_q),
        gp_case("half_lap", lap[half], v_lap[half], lap_q[lap_q < L / 2]),
        gp_case("partial_lap", lap[:60], d_lap[:60], lap_q[:150]),
        gp_case("one_point", [3.0], [1.5], [3.0, 3.5, 10.0]),
        gp_case("two_points", [3.0, 4.0], [1.5, 1.7], [2.0, 3.5, 10.0]),
        gp_case("sparse", lap[::40], v_lap[::40], lap_q[::10]),
        gp_case("constant_y", lap[:80], np.full(80, 2.0), lap_q[:40]),
        gp_case("zero_y", lap[:40], np.zeros(40), lap_q[:40]),
        gp_case("duplicates_same_y", np.repeat(lap[:40], 2), np.repeat(v_lap[:40], 2), lap_q[:60]),
        gp_case("duplicates_diff_y", np.repeat(lap[:40], 2), v_lap[:80], lap_q[:60]),
        gp_case("all_same_x", np.full(20, 5.0), v_lap[:20], [4.0, 5.0, 6.0]),
        gp_case("finish_line_wrap", np.concatenate([lap[-15:] - L, lap, lap[:15] + L]),
                np.concatenate([v_lap[-15:], v_lap, v_lap[:15]]), np.concatenate([lap_q[-30:] - L, lap_q, lap_q[:30] + L])),
        gp_case("large_scale_y", lap[:100], 1000.0 * v_lap[:100], lap_q[:60]),
        gp_case("tiny_spacing", 1e-7 * np.arange(30.0), v_lap[:30], 1e-7 * np.arange(0.0, 30.0, 0.5)),
    ]


# ---------- Direct L-BFGS-B and helpers ----------

def rosen(x):
    f = sum(100.0 * (x[i + 1] - x[i] ** 2) ** 2 + (1 - x[i]) ** 2 for i in range(len(x) - 1))
    g = np.zeros_like(x)
    for i in range(len(x) - 1):
        g[i] += -400.0 * x[i] * (x[i + 1] - x[i] ** 2) - 2 * (1 - x[i])
        g[i + 1] += 200.0 * (x[i + 1] - x[i] ** 2)
    return f, g


def wavy(x):
    return float(np.sum(np.cos(3 * x) + 0.1 * x * x)), -3 * np.sin(3 * x) + 0.2 * x


def linear(x):
    return float(np.sum(x * np.array([1.0, -2.0, 3.0, -4.0]))), np.array([1.0, -2.0, 3.0, -4.0])


def run_lbfgsb(name, fn, x0, bounds):
    evals = []

    def logged(x):
        evals.append(np.array(x))
        return fn(x)

    x, f, d = fmin_l_bfgs_b(logged, np.array(x0, float), bounds=bounds)
    return {"name": name, "x0": x0, "lower": [b[0] for b in bounds], "upper": [b[1] for b in bounds], "x": x, "f": f,
            "nit": d["nit"], "nfev": d["funcalls"], "warnflag": d["warnflag"], "evals": np.array(evals)}


def misc():
    rng = np.random.default_rng(2)
    box = [(-2.0, 2.0)] * 4
    lb = [
        run_lbfgsb("rosen", rosen, [-1.2, 1.0, -1.2, 1.0], box),
        run_lbfgsb("rosen", rosen, [0.5, 0.5, 0.5, 0.5], [(-2.0, 0.7), (-2.0, 2.0), (0.0, 0.3), (-1.0, 3.0)]),
        run_lbfgsb("rosen", rosen, [1.5, -1.5, 1.5, -1.5], [(-0.5, 0.5)] * 4),
        run_lbfgsb("wavy", wavy, [0.1, 2.0, -1.0, 3.0], [(-4.0, 4.0)] * 4),
        run_lbfgsb("wavy", wavy, [0.1, 2.0, -1.0, 3.0], [(-1.0, 1.0), (1.0, 1.0), (-4.0, 4.0), (2.0, 4.0)]),
        run_lbfgsb("linear", linear, [0.0, 0.0, 0.0, 0.0], [(-1.0, 1.0)] * 4),
        run_lbfgsb("linear", linear, [5.0, 5.0, -5.0, -5.0], [(-1.0, 1.0)] * 4),
    ]
    interp = []
    for xp, q in [
        (np.sort(rng.uniform(0, 10, 50)), rng.uniform(-1, 11, 80)),
        (np.array([0.0, 1.0, 1.0, 2.0, 2.0, 2.0, 3.0, 4.0, 5.0, 6.0]), np.array([-1.0, 0.0, 1.0, 1.5, 2.0, 2.5, 6.0, 7.0])),
        (np.array([0.0, 1.0, 2.0]), np.array([-1.0, 0.0, 0.5, 2.0, 3.0])),
        (np.array([1.0]), np.array([0.0, 1.0, 2.0])),
        (rng.uniform(0, 10, 30), rng.uniform(0, 10, 60)),
    ]:
        fp = rng.uniform(-3, 3, xp.size)
        interp.append({"x": q, "xp": xp, "fp": fp, "out": np.interp(q, xp, fp)})
    return {"lbfgsb": lb, "interp": interp}


def real_ccma_golden():
    """Only with --ccma-dir. Input noise is turned off to compare exactly, and its effect measured."""
    import ccma as pkg
    rng = np.random.default_rng(3)
    t = np.linspace(0, 2 * np.pi, 120)
    curves = {
        "noisy_circle": np.column_stack([5 * np.cos(t), 5 * np.sin(t)]) + 0.02 * rng.standard_normal((120, 2)),
        "straight": np.column_stack([np.arange(40.0), 2 * np.arange(40.0)]),
        "three_points": np.array([[0.0, 0.0], [1.0, 1.0], [2.0, 0.0]]),
        "with_duplicates": np.repeat(np.column_stack([t * 2, np.sin(t)]), 2, axis=0),
        "sharp_corner": np.vstack([np.column_stack([np.arange(20.0), np.zeros(20)]), np.column_stack([np.full(20, 19.0), np.arange(1.0, 21.0)])]),
    }
    keep = np.random.uniform
    np.random.uniform = lambda low, high, size: np.zeros(size)
    out = [{"name": n, "points": p, "out": pkg.CCMA(w_ma=5, w_cc=3).filter(p)} for n, p in curves.items()]
    base = pkg.CCMA(w_ma=5, w_cc=3).filter(curves["noisy_circle"])
    np.random.uniform = keep
    worst = max(float(np.abs(pkg.CCMA(w_ma=5, w_cc=3).filter(curves["noisy_circle"]) - base).max()) for _ in range(20))
    return {"curves": out, "noise_effect": worst}


# ---------- Pipeline scenarios ----------

class Scenario:
    def __init__(self, name, start_s, scale, laps, seed=0, **opts):
        self.name, self.start_s, self.scale, self.laps = name, start_s, scale, laps
        self.rng = np.random.default_rng(seed)
        self.opts = opts
        ts, ss = [0.0], [start_s]
        while ss[-1] < start_s + laps * L:
            v = scale * np.interp(ss[-1] % L, S, VX)
            ss.append(ss[-1] + v * 0.005)
            ts.append(ts[-1] + 0.005)
        self.ts, self.ss = np.array(ts), np.array(ss)
        self.t_end = ts[-1]
        self.tick = 0

    def d(self, s):
        return 0.12 * np.sin(2 * np.pi * s / L * 3) + 0.05 * np.sin(2 * np.pi * s / L * 7)

    def sample(self, t):
        """Returns the tick record: time, stamp, ego state, obstacles, state machine, injection."""
        o = self.opts
        self.tick += 1
        s = float(np.interp(t, self.ts, self.ss))
        v = float((np.interp(t + 0.01, self.ts, self.ss) - s) / 0.01)
        d = float(self.d(s))
        n = self.rng.standard_normal(4)
        stamp = t
        for a, b in o.get("freeze_stamp", []):
            if a <= t < b:
                stamp = a
        for a, b, off in o.get("offset", []):
            if a <= t < b:
                d += off
        for a, b, off in o.get("s_jump", []):
            if a <= t < b:
                s += off
        vs_meas = v + 0.03 * n[2]
        for a, b, val in o.get("vs_spike", []):
            if a <= t < b:
                vs_meas = val
        sc = (s + 0.005 * n[0]) % L
        dc = d + 0.01 * n[1]
        obs = [[1, (sc - 0.15) % L, sc, dc, vs_meas, 0.03 * n[3], False, True, 0.01, 0.02, 0.03, 0.04, 0.3]]
        ego_s = (s - o.get("gap", 2.0)) % L
        for a, b in o.get("dropout", []):
            if a <= t < b:
                obs = []
        every = o.get("every", 1)
        if every > 1 and self.tick % every != 0:
            obs = []
        for a, b in o.get("static_first", []):
            if a <= t < b:
                obs = [[7, (ego_s + 1.0) % L, (ego_s + 1.15) % L, 0.0, 0.0, 0.0, True, True, 0.0, 0.0, 0.0, 0.0, 0.2]] + obs
        for a, b in o.get("second_dynamic", []):
            if a <= t < b:
                obs = obs + [[8, (ego_s + 12.0) % L, (ego_s + 12.15) % L, 0.1, 3.0, 0.0, False, True, 0.0, 0.0, 0.0, 0.0, 0.3]]
        state = "GB_TRACK"
        for a, b in o.get("overtake", []):
            if a <= t < b:
                state = "OVERTAKE"
        inject = any(a <= t < b for a, b in o.get("inject", []))
        return {"t": t, "stamp": stamp, "ego": [ego_s, 0.0, v, 0.0], "obs": obs, "state": state, "inject": inject}


def to_obstacle_array(rec):
    keys = ("id", "s_start", "s_center", "d_center", "vs", "vd", "is_static", "is_visible", "s_var", "d_var", "vs_var", "vd_var", "size")
    sec = int(rec["stamp"])
    arr = ObstacleArray(obstacles=[Obstacle(**dict(zip(keys, o))) for o in rec["obs"]])
    arr.header = Bag(stamp=Bag(sec=sec, nanosec=int(round((rec["stamp"] - sec) * 1e9))), frame_id="map")
    return arr


def traj_json(m):
    w = m.oppwpnts
    return {"lap_count": m.lap_count, "on": m.opp_is_on_trajectory,
            "x": [p.x_m for p in w], "y": [p.y_m for p in w], "s": [p.s_m for p in w], "d": [p.d_m for p in w], "vs": [p.proj_vs_mps for p in w],
            "vd": [p.vd_mps for p in w], "d_var": [p.d_var for p in w], "vs_var": [p.vs_var for p in w]}


def proj_json(m):
    dd = m.detections
    return {"lapcount": m.lapcount, "n": m.nrofpoints, "on": m.opp_is_on_trajectory,
            "s": [p.s for p in dd], "d": [p.d for p in dd], "vs": [p.vs for p in dd], "vd": [p.vd for p in dd], "time": [p.time for p in dd]}


REAL_FITS = []
REAL_LABELS = []
CURRENT = {"scenario": "", "fit": 0}


class RecordingGPR(GaussianProcessRegressor):
    log = None

    def fit(self, X, y):
        REAL_FITS.append((X.ravel().copy(), y.ravel().copy()))
        REAL_LABELS.append({"label": f"{CURRENT['scenario']}/fit_{CURRENT['fit']}", "kernel": "matern" if "Matern" in str(self.kernel) else "rbf"})
        CURRENT["fit"] += 1
        super().fit(X, y)
        if RecordingGPR.log is not None:
            RecordingGPR.log.append({"n": len(X), "theta": self.kernel_.theta.copy(), "lml": self.log_marginal_likelihood_value_})
        return self


def run_scenario(sc):
    proj_out, traj_out, fits = [], [], []
    pending_proj, pending_traj = [], []
    last_traj = [None]
    ticks = []
    updates = []
    RecordingGPR.log = fits
    CURRENT.update(scenario=sc.name, fit=0)
    gp_mod.GaussianProcessRegressor = RecordingGPR
    state = {"in_wait": False, "t": 0.0, "fed": -1}

    def sink(topic, msg):
        if topic == "/proj_opponent_trajectory":
            proj_out.append({"tick": len(ticks) - 1, **proj_json(msg)})
            pending_proj.append(msg)
        elif topic == "/opponent_trajectory":
            traj_out.append({"proj": state["fed"], **traj_json(msg)})
            pending_traj.append(msg)

    Node.sink = staticmethod(sink)

    def wait_for_message(self, topic, _type, timeout_sec=None):
        if topic == "/global_waypoints":
            return WpntArray(wpnts=WPNTS)
        if topic == "/proj_opponent_trajectory":
            return gp_thread.wait()
        if topic == "/tracking/obstacles":
            return coll.obstacle_array
        raise RuntimeError(topic)

    PredictionNode.wait_for_message = wait_for_message
    PredictionNode.now_seconds = lambda self: state["t"]

    gp_node = gp_mod.GaussianProcessOppTraj()
    orig_update = gp_node.get_opponnent_wpnts

    def update(whole_lap, ego_s_sorted, opponent_s_sorted, opponent_d_sorted, opponent_vs_sorted, opponent_vd_sorted, arond_origin, oppwpnts_list):
        updates.append(dict(whole_lap=whole_lap, ego=list(ego_s_sorted), s=list(opponent_s_sorted), d=list(opponent_d_sorted),
                            vs=list(opponent_vs_sorted), vd=list(opponent_vd_sorted), around=arond_origin))
        return orig_update(whole_lap, ego_s_sorted, opponent_s_sorted, opponent_d_sorted, opponent_vs_sorted, opponent_vd_sorted, arond_origin, oppwpnts_list)

    gp_node.get_opponnent_wpnts = update
    coll = coll_mod.Opponent_Trajectory()
    gp_thread = GpThread(gp_node)
    gp_thread.start()

    def feed_gp():
        while pending_proj:
            state["fed"] += 1
            gp_thread.feed(pending_proj.pop(0))

    def begin_tick(t):
        if t >= sc.t_end:
            raise Stop()
        state["t"] = t
        # What the previous tick published arrives as a callback before this tick's body.
        feed_gp()
        while pending_traj:
            m = pending_traj.pop(0)
            last_traj[0] = m
            coll.opp_traj_cb(copy.deepcopy(m))
        rec = sc.sample(t)
        if rec["inject"] and last_traj[0] is not None:
            coll.opp_traj_cb(copy.deepcopy(last_traj[0]))
        else:
            rec["inject"] = False
        coll.state_machine_cb(Bag(data=rec["state"]))
        arr = to_obstacle_array(rec)
        rec["stamp"] = arr.header.stamp.sec + arr.header.stamp.nanosec * 1e-9
        coll.obstacle_array = arr
        coll.position_in_map_frenet = np.array(rec["ego"])
        ticks.append(rec)

    def rate_sleep():
        state["in_wait"] = False
        begin_tick(state["t"] + 0.04)

    def wait_sleep(_s):
        state["in_wait"] = True
        begin_tick(state["t"] + 0.02)

    coll_mod.time = types.SimpleNamespace(sleep=wait_sleep)
    coll_mod.Thread = lambda target, daemon: Bag(start=lambda: None)
    coll.create_rate = lambda hz: Bag(sleep=rate_sleep)
    orig_find = coll.find_nearest_dyn_obstacle

    def find(obstacle_array, position_in_map_frenet, track_length):
        r = orig_find(obstacle_array=obstacle_array, position_in_map_frenet=position_in_map_frenet, track_length=track_length)
        if r is None and not state["in_wait"]:
            # The original spins here without sleeping. One pass per tick keeps the script finite.
            begin_tick(state["t"] + 0.04)
        return r

    coll.find_nearest_dyn_obstacle = find
    begin_tick(0.0)
    t0 = pytime.perf_counter()
    try:
        coll.make_opponent_trajectory()
    except Stop:
        pass
    feed_gp()
    err = gp_thread.error
    gp_thread.close()
    print(f"{sc.name}: {len(ticks)} ticks, {len(proj_out)} proj "
          f"(off-trajectory {sum(1 for p in proj_out if not p['on'])}), {len(traj_out)} traj, {len(fits)} fits, gp_error={err}, "
          f"{pytime.perf_counter() - t0:.1f}s, n_train={[len(u['s']) for u in updates]}", flush=True)
    return {"name": sc.name, "ticks": ticks, "proj": proj_out, "traj": traj_out, "fits": fits, "gp_error": err}, updates


def pipeline():
    scenarios = [
        Scenario("nominal", 10.0, 0.8, 3.6, seed=10),
        Scenario("wrap_first_half", 60.0, 0.8, 3.1, seed=11),
        Scenario("dropouts", 20.0, 0.8, 3.6, seed=12, dropout=[(6.0, 7.2), (45.0, 46.5)]),
        Scenario("off_trajectory", 5.0, 0.8, 4.2, seed=13, offset=[(40.0, 44.0, -0.45), (58.0, 66.0, -0.45)], overtake=[(52.0, 54.0)], inject=[(61.0, 61.1)]),
        Scenario("dirty", 30.0, 0.9, 3.2, seed=14, vs_spike=[(8.0, 8.1, 30.0), (40.0, 40.08, 30.0)], s_jump=[(12.0, 12.2, -1.0), (42.0, 42.08, 3.0)],
                 static_first=[(15.0, 17.0)], second_dynamic=[(18.0, 20.0)], freeze_stamp=[(22.0, 22.2)], offset=[(25.0, 25.3, 3.5)]),
        Scenario("sparse_fast", 40.0, 2.0, 3.1, seed=15),
        Scenario("sparse_visibility", 15.0, 0.8, 3.1, seed=16, every=4),
        Scenario("partial_lap", 70.0, 0.8, 0.45, seed=17),
        Scenario("short_gaps", 10.0, 0.8, 2.6, seed=18, dropout=[(30.0, 31.0), (31.08, 32.0)]),
        Scenario("far_ego", 10.0, 0.8, 0.7, seed=19, gap=35.0),
    ]
    results, all_updates = [], {}
    for sc in scenarios:
        r, ups = run_scenario(sc)
        results.append(r)
        all_updates[sc.name] = ups
    return results, all_updates


# ---------- opp_prediction ----------

def opp_prediction_golden(traj_msg):
    log = []
    Node.sink = staticmethod(lambda topic, msg: log.append((topic, msg)))
    centers = load_wpnts("centerline_waypoints")
    seq = []
    base = dict(id=4, size=0.3, is_static=False, vs=4.0, d_center=0.0, s_center=10.0)

    def add(ego, n=1, lap=None, none=False, params=None, **ob):
        seq.extend([{"ego": ego, "obs": None if none else {**base, **ob}, "lap": lap, "params": params}] * n)

    w = traj_msg.oppwpnts
    on_d, on_s = float(w[100].d_m), float(w[100].s_m)
    add(on_s - 2.0, s_center=on_s, d_center=on_d)  # on the trajectory, close
    add(on_s - 2.0, s_center=on_s, d_center=on_d + 0.2)
    add(on_s - 2.0, s_center=on_s, d_center=on_d + 0.3)  # off the trajectory
    add(on_s - 20.0, s_center=on_s, d_center=on_d)  # on, too far ahead to publish
    add(on_s - 20.0, n=12, none=True)  # expiry
    add(70.0, s_center=2.0, d_center=float(w[20].d_m))  # ego past 2/3, opponent past the line
    add(70.0, s_center=2.0, d_center=1.0)
    add(on_s + 2.0, s_center=on_s, d_center=on_d)  # opponent just behind
    last = w[len(w) - 5]
    add(float(last.s_m) - 1.0, s_center=float(last.s_m), d_center=float(last.d_m), vs=6.0)  # horizon crosses the line
    add(10.0, lap=0.5, s_center=12.0, d_center=0.0)  # lap < 1
    add(10.0, lap=0.5, s_center=12.0, d_center=0.0, vs=0.0)
    add(10.0, n=11, s_center=on_s, d_center=on_d, is_static=True)
    add(on_s - 2.0, s_center=on_s, d_center=on_d, params={"n_time_steps": 7, "dt": 0.05, "save_distance_front": 3.0, "max_expire_counter": 2})
    add(on_s - 4.0, s_center=on_s, d_center=on_d)
    add(on_s - 4.0, n=3, none=True)

    def wait_for_message(self, topic, _type, timeout_sec=None):
        if topic == "/opponent_trajectory":
            return copy.deepcopy(traj_msg)
        if topic == "/tracking/obstacles":
            first = seq[0]["obs"]
            return ObstacleArray(obstacles=[Obstacle(**first)] if first else [])
        return WpntArray(wpnts=WPNTS)

    PredictionNode.wait_for_message = wait_for_message
    node = pred_mod.OppTrajPredictor()
    node.center_wpnts_cb(WpntArray(wpnts=centers))
    node.frenet2glob = lambda s, d: Bag(x=[0.0], y=[0.0])
    idx = [0]
    ticks_out = []

    def begin():
        if idx[0] >= len(seq):
            raise Stop()
        rec = seq[idx[0]]
        if rec["params"]:
            node._on_parameter_update([Bag(name=k, value=v) for k, v in rec["params"].items()])
        node.opponent_state_cb(ObstacleArray(obstacles=[Obstacle(**rec["obs"])] if rec["obs"] else []))
        node.car_odom = Bag(pose=Bag(pose=Bag(position=Bag(x=rec["ego"]))))
        node.opponent_lap_count = rec["lap"] if rec["lap"] is not None else traj_msg.lap_count

    def sleep(_s):
        out = {"topics": [t for t, _ in log]}
        for t, m in log:
            if t == "/opponent_prediction/force_trailing":
                out["force"] = m.data
            elif t == "/opponent_prediction/obstacles" and m.obstacles:
                out["obs"] = {k: [getattr(o, k) for o in m.obstacles] for k in ("id", "s_start", "s_end", "s_center", "d_center", "d_left", "d_right", "size", "vs", "vd")}
            elif t == "/opponent_prediction/obstacles_pred":
                out["pred"] = {"id": m.id, "dt": m.dt, "pred_s": [p.pred_s for p in m.predictions], "pred_d": [p.pred_d for p in m.predictions]}
        ticks_out.append(out)
        log.clear()
        idx[0] += 1
        begin()

    pred_mod.time = types.SimpleNamespace(sleep=sleep, process_time=pytime.process_time)
    begin()
    try:
        node.loop()
    except Stop:
        pass
    log.clear()
    node.wpnts_updated = WPNTS[:-1]
    node.init_opp_bool(Bag(data=True))
    published = [m for t, m in log if t == "/opponent_trajectory"]
    return {"seq": seq, "ticks": ticks_out, "init": traj_json(published[0])}


def predictor_golden(traj_msg):
    Node.sink = staticmethod(lambda t, m: None)
    PredictionNode.wait_for_message = lambda self, topic, _type, timeout_sec=None: WpntArray(wpnts=WPNTS)
    node = predictor_mod.GaussianProcessOppTraj()
    node.kernel_d = kernel_d()  # What its get_gp_opp_traj sets up.
    node.max_velocity = max(w.vx_mps for w in WPNTS)
    ego = [w.s_m for w in WPNTS][:-1]
    doublelap = ego + [e + L for e in ego]
    out = []
    for name, start, n, off in (("middle", 30.0, 25, 0.3), ("short", 30.0, 3, 0.3), ("across_line", L - 1.0, 25, 0.2), ("near_end", 60.0, 20, 0.1)):
        dets = [ProjOppPoint(s=(start + i * 0.1) % L, d=off, vs=3.0, vd=0.01 * i, time=i * 0.04) for i in range(n)]
        msg = copy.deepcopy(traj_msg)
        wp, _ = node.predict_opponent_trajectory(ego_s_doublelap=doublelap, proj_opp_detections=copy.deepcopy(dets), oppwpnts_list=msg.oppwpnts)
        out.append({"name": name, "dets": {"s": [p.s for p in dets], "d": [p.d for p in dets], "vs": [p.vs for p in dets], "vd": [p.vd for p in dets], "time": [p.time for p in dets]},
                    "traj": traj_json(Bag(lap_count=traj_msg.lap_count, opp_is_on_trajectory=False, oppwpnts=wp))})
    return out


def main():
    if ARGS.ccma_dir:
        dump("prediction_ccma.json", real_ccma_golden())
    dump("prediction_misc.json", misc())
    results, updates = pipeline()
    cases = gp_cases()
    q = S[:-1]
    for i, (x, y) in enumerate(REAL_FITS):
        if i % 3 == 0 or x.size in (233, 241, 257, 263):  # A sample, plus all of sparse_fast's whole laps.
            cases.append(gp_case(f"pipeline_fit_{i}", x, y, q))
    dump("prediction_gp.json", {"cases": cases})
    dump("prediction_pipeline.json", {"ccma": "real" if ARGS.ccma_dir else "pass-through", "scenarios": results})
    last = results[0]["traj"][-1]
    traj_msg = OpponentTrajectory(lap_count=last["lap_count"], opp_is_on_trajectory=True, oppwpnts=[
        OppWpnt(s_m=last["s"][i], d_m=last["d"][i], x_m=last["x"][i], y_m=last["y"][i], proj_vs_mps=last["vs"][i], vd_mps=last["vd"][i],
                d_var=last["d_var"][i], vs_var=last["vs_var"][i]) for i in range(len(last["s"]))])
    dump("prediction_opp.json", {"traj": traj_json(traj_msg), "opp": opp_prediction_golden(traj_msg), "predictor": predictor_golden(traj_msg)})
    dump("prediction_bench.json", {"updates": {f"{n}/{j}": u for n, ups in updates.items() for j, u in enumerate(ups)}})
    dump("prediction_real_fits.json", {"fits": [{**lab, "x": x, "y": y} for lab, (x, y) in zip(REAL_LABELS, REAL_FITS)]})
    # Which of these fits sklearn itself cannot repeat, for tests/golden.rs.
    subprocess.run([sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)), "gp_blas_sensitivity.py"), "--noise-test"], check=True)


if __name__ == "__main__":
    main()
