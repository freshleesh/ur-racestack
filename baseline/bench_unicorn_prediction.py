#!/usr/bin/env python3
"""Times the ORIGINAL GP update on recorded pipeline data. Run under taskset, as the launch file does:

    taskset -c 7 baseline/.env/bin/python baseline/bench_unicorn_prediction.py [repeats]

Uses the same updates and order as crates/unicorn-prediction/examples/gp_bench.rs, with the real
CCMA from baseline/vendor on both sides. Markers are stubbed out, and ROS message costs are not
included on either side.
"""
import copy
import json
import os
import sys
import time
import types

import numpy as np
import threadpoolctl

from prediction_harness import Bag, FIXTURES, Node, Obstacle, ObstacleArray, OppWpnt, OpponentTrajectory, Stop, WpntArray, install_stubs, load_wpnts

install_stubs(os.path.join(os.path.dirname(os.path.abspath(__file__)), "vendor"))
import ccma as ccma_pkg  # noqa: E402
from scipy.optimize import fmin_l_bfgs_b  # noqa: E402
from sklearn.gaussian_process import GaussianProcessRegressor  # noqa: E402
from sklearn.gaussian_process.kernels import RBF, ConstantKernel, Matern, WhiteKernel  # noqa: E402
import gaussian_process_opp_traj as gp_mod  # noqa: E402
import opp_prediction as pred_mod  # noqa: E402
from prediction_node import PredictionNode  # noqa: E402

REPEATS = int(sys.argv[1]) if len(sys.argv) > 1 else 10
WPNTS = load_wpnts()
PredictionNode.wait_for_message = lambda self, topic, _t, timeout_sec=None: WpntArray(wpnts=WPNTS)


def stats(a):
    a = np.array(a) * 1e3
    return {"n": len(a), "min_ms": a.min(), "p50_ms": np.percentile(a, 50), "mean_ms": a.mean(), "p90_ms": np.percentile(a, 90), "max_ms": a.max()}


def show(label, st, extra=""):
    print(f"{label:44} n={st['n']:4d} min {st['min_ms']:10.3f}  p50 {st['p50_ms']:10.3f}  mean {st['mean_ms']:10.3f}  p90 {st['p90_ms']:10.3f}  max {st['max_ms']:10.3f} ms {extra}", flush=True)


def optimizer(obj_func, initial_theta, bounds):
    solution, function_value, _ = fmin_l_bfgs_b(obj_func, initial_theta, bounds=bounds)
    return solution, function_value


def extended(u, node):
    """The training and prediction arrays the whole-lap branch fits, captured from the original."""
    captured = {}
    real = gp_mod.GaussianProcessRegressor

    class Capture(real):
        def fit(self, X, y):
            captured["X"], captured["y"] = X.copy(), y.copy()
            return super().fit(X, y)

        def predict(self, X, return_std=False):
            captured["Xq"] = X.copy()
            return super().predict(X, return_std=return_std)

    gp_mod.GaussianProcessRegressor = Capture
    run_update(u, node)
    gp_mod.GaussianProcessRegressor = real
    return captured


def run_update(u, node):
    return node.get_opponnent_wpnts(u["whole_lap"], list(u["ego"]), list(u["s"]), list(u["d"]), list(u["vs"]), list(u["vd"]), u["around"], node.base_wpnts)


def main():
    print("threadpools:", [(p["internal_api"], p["num_threads"]) for p in threadpoolctl.threadpool_info()], "affinity:", sorted(os.sched_getaffinity(0)))
    data = json.load(open(os.path.join(FIXTURES, "prediction_bench.json")))["updates"]
    node = gp_mod.GaussianProcessOppTraj()
    node.kernel_vs = ConstantKernel(0.5, (1e-6, 1e3)) * RBF(length_scale=1.0) + ConstantKernel(0.2, (1e-6, 1e3)) * WhiteKernel(noise_level=1)
    node.kernel_d = ConstantKernel(0.5, (1e-6, 1e3)) * Matern(length_scale=1.0, nu=3 / 2) + ConstantKernel(0.2, (1e-6, 1e3)) * WhiteKernel(noise_level=1)
    node._visualize_opponent_wpnts = lambda oppwpnts_list: None
    ego = [w.s_m for w in WPNTS][:-1]
    node.base_wpnts = node.make_initial_opponent_trajectory_msg(ego_s_original=ego)
    out = {}

    keys = [k for k in data if k.startswith("nominal/")]
    # Every recorded update of the nominal run, in order: this is the time per GP update.
    all_times, half_times, whole_times = [], [], []
    for r in range(REPEATS):
        for k in keys:
            u = data[k]
            t0 = time.perf_counter()
            run_update(u, node)
            dt = time.perf_counter() - t0
            all_times.append(dt)
            (whole_times if u["whole_lap"] else half_times).append(dt)
    print("updates of nominal:", [(k, len(data[k]["s"]), data[k]["whole_lap"]) for k in keys])
    for name, a in (("update, every nominal update", all_times), ("update, half lap (vs and d GPs)", half_times), ("update, whole lap (vs GP + CCMA)", whole_times)):
        out[name] = stats(a)
        show(name, out[name])

    # Fit and predict alone, on the arrays the last whole-lap update really fits.
    last_whole = [k for k in keys if data[k]["whole_lap"]][-1]
    cap = extended(data[last_whole], node)
    X, y, Xq = cap["X"], cap["y"], cap["Xq"]
    print(f"fit data: {last_whole}: n_train={len(X)} n_pred={len(Xq)}")
    # The path the whole-lap branch hands to CCMA, built as the original does.
    u = data[last_whole]
    ps, pd = list(u["s"]), list(u["d"])
    ps.insert(0, ps[-1])
    pd.insert(0, pd[-1])
    ps.append(ps[1])
    pd.append(pd[1])
    points = node.converter.get_cartesian(ps, pd).transpose()
    ccma_times = []
    for _ in range(max(REPEATS, 20)):
        c = ccma_pkg.CCMA(w_ma=5, w_cc=3)
        t0 = time.perf_counter()
        c.filter(points)
        ccma_times.append(time.perf_counter() - t0)
    out["CCMA filter"] = stats(ccma_times)
    show(f"CCMA filter, {len(points)} points", out["CCMA filter"])
    json.dump({"x": X.ravel().tolist(), "y": y.ravel().tolist(), "q": Xq.ravel().tolist(), "key": last_whole, "ccma_points": points.tolist()},
              open(os.path.join(FIXTURES, "prediction_bench_fit.json"), "w"))
    for kname, kern in (("rbf", node.kernel_vs), ("matern", node.kernel_d)):
        fits, preds, evals = [], [], []
        for _ in range(REPEATS):
            g = GaussianProcessRegressor(kernel=kern, optimizer=optimizer)
            t0 = time.perf_counter()
            g.fit(X, y)
            t1 = time.perf_counter()
            g.predict(Xq, return_std=True)
            t2 = time.perf_counter()
            fits.append(t1 - t0)
            preds.append(t2 - t1)
        for _ in range(max(REPEATS, 20)):
            t0 = time.perf_counter()
            g.log_marginal_likelihood(g.kernel_.theta, eval_gradient=True)
            evals.append(time.perf_counter() - t0)
        for n, a in ((f"fit {kname}", fits), (f"predict {kname} with std", preds), (f"one lml+gradient {kname}", evals)):
            out[n] = stats(a)
            show(n, out[n], f"lml={g.log_marginal_likelihood_value_:.6f}" if n.startswith("fit") else "")

    # Scaling: the same lap data, subsampled.
    for n in (50, 100, 200, 400, 800):
        idx = np.linspace(0, len(X) - 1, n)
        xs = np.interp(idx, np.arange(len(X)), X.ravel()).reshape(-1, 1)
        ys = np.interp(idx, np.arange(len(X)), y.ravel()).reshape(-1, 1)
        a = []
        for _ in range(max(3, REPEATS // 3)):
            g = GaussianProcessRegressor(kernel=node.kernel_vs, optimizer=optimizer)
            t0 = time.perf_counter()
            g.fit(xs, ys)
            a.append(time.perf_counter() - t0)
        out[f"fit rbf n={n}"] = stats(a)
        show(f"fit rbf n={n}", out[f"fit rbf n={n}"], f"lml={g.log_marginal_likelihood_value_:.6f}")

    # opp_prediction ticks, without its per-step frenet2glob service call or ROS publishing.
    g = json.load(open(os.path.join(FIXTURES, "prediction_opp.json")))
    tr = g["traj"]
    traj = OpponentTrajectory(lap_count=tr["lap_count"], opp_is_on_trajectory=True, oppwpnts=[
        OppWpnt(s_m=tr["s"][i], d_m=tr["d"][i], x_m=tr["x"][i], y_m=tr["y"][i], proj_vs_mps=tr["vs"][i], vd_mps=tr["vd"][i]) for i in range(len(tr["s"]))])
    Node.sink = None
    current = [ObstacleArray()]
    PredictionNode.wait_for_message = lambda self, topic, _t, timeout_sec=None: (copy.deepcopy(traj) if topic == "/opponent_trajectory" else (current[0] if topic == "/tracking/obstacles" else WpntArray(wpnts=WPNTS)))
    pnode = pred_mod.OppTrajPredictor()
    pnode.center_wpnts_cb(WpntArray(wpnts=load_wpnts("centerline_waypoints")))
    pnode.frenet2glob = lambda s, d: Bag(x=[0.0], y=[0.0])
    i = 100
    on = (float(tr["s"][i]), float(tr["d"][i]))
    for label, d_off in (("opp_prediction tick, on trajectory", 0.0), ("opp_prediction tick, off trajectory", 0.5)):
        times, last = [], [None]
        count = [0]
        n_ticks = max(50, 5 * REPEATS)

        def sleep(_s):
            now = time.perf_counter()
            if last[0] is not None:
                times.append(now - last[0])
            count[0] += 1
            if count[0] > n_ticks:
                raise Stop()
            last[0] = time.perf_counter()

        pred_mod.time = types.SimpleNamespace(sleep=sleep, process_time=time.process_time)
        current[0] = ObstacleArray(obstacles=[Obstacle(id=4, size=0.3, vs=4.0, s_center=on[0], d_center=on[1] + d_off)])
        pnode.car_odom = Bag(pose=Bag(pose=Bag(position=Bag(x=on[0] - 2.0))))
        try:
            pnode.loop()
        except Stop:
            pass
        out[label] = stats(times)
        show(label, out[label])


if __name__ == "__main__":
    main()
