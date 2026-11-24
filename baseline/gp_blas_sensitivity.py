#!/usr/bin/env python3
"""Does sklearn agree with ITSELF on each fixture fit when only OpenBLAS's kernels change?

With --noise-test, refits every fixture fit with 1e-13 relative noise on y and writes
prediction_gp_unstable.json, which tests/golden.rs uses. gen_unicorn_prediction_fixtures.py runs this.
A fit that reaches different optima is rounding-dependent, so no port can be expected to match one run.

Without arguments, refits every case of prediction_gp.json in one process per OPENBLAS_CORETYPE and
writes prediction_gp_fragile.json. That is supporting evidence only; no test reads it.
"""
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
FIX = os.path.join(HERE, "fixtures")
CORES = ["SKYLAKEX", "HASWELL", "SANDYBRIDGE", "NEHALEM"]
RUNS = 60
UNSTABLE_LML = 1e-6


def worker():
    import numpy as np
    import threadpoolctl
    from scipy.optimize import fmin_l_bfgs_b
    from sklearn.gaussian_process import GaussianProcessRegressor
    from sklearn.gaussian_process.kernels import RBF, ConstantKernel, Matern, WhiteKernel

    def opt(obj, x0, bounds):
        s, v, _ = fmin_l_bfgs_b(obj, x0, bounds=bounds)
        return s, v

    def kern(name):
        base = RBF(length_scale=1.0) if name == "rbf" else Matern(length_scale=1.0, nu=3 / 2)
        return ConstantKernel(0.5, (1e-6, 1e3)) * base + ConstantKernel(0.2, (1e-6, 1e3)) * WhiteKernel(noise_level=1)

    arch = sorted({p.get("architecture", "?") for p in threadpoolctl.threadpool_info() if p["internal_api"] == "openblas"})
    out = {"arch": arch, "fits": {}}
    for c in json.load(open(os.path.join(FIX, "prediction_gp.json")))["cases"]:
        x, y = np.array(c["x"]).reshape(-1, 1), np.array(c["y"]).reshape(-1, 1)
        q = np.array(c["q"]).reshape(-1, 1)
        for name in ("rbf", "matern"):
            g = GaussianProcessRegressor(kernel=kern(name), optimizer=opt).fit(x, y)
            m, _ = g.predict(q, return_std=True)
            out["fits"][f"{c['name']}/{name}"] = {"lml": float(g.log_marginal_likelihood_value_), "mean": m.tolist()}
    json.dump(out, sys.stdout)


def _fit_runs(task):
    """All sklearn runs of one fit: 1e-13 relative noise on y, otherwise the original's setup."""
    import zlib

    import numpy as np
    from scipy.optimize import fmin_l_bfgs_b
    from sklearn.gaussian_process import GaussianProcessRegressor
    from sklearn.gaussian_process.kernels import RBF, ConstantKernel, Matern, WhiteKernel

    label, kname, x, y, q = task

    def opt(obj, x0, bounds):
        s, v, _ = fmin_l_bfgs_b(obj, x0, bounds=bounds)
        return s, v

    x, y = np.array(x).reshape(-1, 1), np.array(y).reshape(-1, 1)
    q = None if q is None else np.array(q).reshape(-1, 1)
    base = RBF(length_scale=1.0) if kname == "rbf" else Matern(length_scale=1.0, nu=3 / 2)
    kern = ConstantKernel(0.5, (1e-6, 1e3)) * base + ConstantKernel(0.2, (1e-6, 1e3)) * WhiteKernel(noise_level=1)
    seed = zlib.crc32(label.encode())

    def run(i):
        rng = np.random.default_rng(seed + i)
        g = GaussianProcessRegressor(kernel=kern, optimizer=opt).fit(x, y * (1 + 1e-13 * rng.standard_normal(y.shape)))
        mean, std = (None, None) if q is None else g.predict(q, return_std=True)
        return float(g.log_marginal_likelihood_value_), mean, std

    # An optimum sklearn reaches 1 time in 10 is missed by 60 runs with probability 0.2%.
    runs = [run(i) for i in range(RUNS)]
    lmls = [r[0] for r in runs]
    out = {"lml": lmls, "unstable": max(lmls) - min(lmls) > UNSTABLE_LML, "mean_spread": 0.0, "std_spread": 0.0}
    if q is not None:
        means, stds = np.array([r[1] for r in runs]), np.array([r[2] for r in runs])
        out["mean_spread"] = float((means.max(axis=0) - means.min(axis=0)).max())
        out["std_spread"] = float((stds.max(axis=0) - stds.min(axis=0)).max())
        if out["unstable"]:
            # One posterior per distinct optimum, to compare with whichever one a port reaches.
            seen = {}
            for lml, m, s_ in runs:
                seen.setdefault(round(lml, 3), (lml, m.tolist(), s_.tolist()))
            out["optima"] = [{"lml": v[0], "mean": v[1], "std": v[2]} for v in seen.values()]
    return label, out


def noise_test():
    """Classifies every fixture fit by whether sklearn reaches one optimum under 1e-13 noise on y."""
    import multiprocessing

    tasks = []
    for c in json.load(open(os.path.join(FIX, "prediction_gp.json")))["cases"]:
        for kname in ("rbf", "matern"):
            tasks.append((f"{c['name']}/{kname}", kname, c["x"], c["y"], c["q"]))
    for f in json.load(open(os.path.join(FIX, "prediction_real_fits.json")))["fits"]:
        tasks.append((f["label"], f["kernel"], f["x"], f["y"], None))
    with multiprocessing.Pool(int(os.environ.get("NOISE_TEST_WORKERS", "6"))) as pool:
        res = dict(pool.imap_unordered(_fit_runs, tasks))
    with open(os.path.join(FIX, "prediction_gp_unstable.json"), "w") as out:
        json.dump(res, out, separators=(",", ":"))
    for k, v in sorted(res.items()):
        if v["unstable"]:
            print(f"{k:36} spread {max(v['lml']) - min(v['lml']):.3e}  distinct(1e-3) {sorted(set(round(x, 3) for x in v['lml']))[:6]}")
    print(f"{sum(v['unstable'] for v in res.values())} unstable of {len(res)} fits")


def main():
    runs = {}
    for core in CORES:
        env = dict(os.environ, OPENBLAS_CORETYPE=core, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")
        p = subprocess.run([sys.executable, __file__, "--worker"], env=env, capture_output=True, text=True, check=True)
        runs[core] = json.loads(p.stdout)
        print(core, "->", runs[core]["arch"], flush=True)
    res = {}
    for key in runs[CORES[0]]["fits"]:
        lmls = [runs[c]["fits"][key]["lml"] for c in CORES]
        means = [runs[c]["fits"][key]["mean"] for c in CORES]
        spread_mean = max(max(abs(a - b) for a, b in zip(means[0], m)) for m in means)
        res[key] = {"lml": lmls, "lml_spread": max(lmls) - min(lmls), "mean_spread": spread_mean}
    json.dump(res, open(os.path.join(FIX, "prediction_gp_fragile.json"), "w"))
    for k, v in sorted(res.items(), key=lambda kv: -kv[1]["lml_spread"])[:14]:
        print(f"{k:32} lml spread {v['lml_spread']:.3e}  mean spread {v['mean_spread']:.3e}  lml {['%.4f' % a for a in v['lml']]}")


if __name__ == "__main__":
    if "--worker" in sys.argv:
        worker()
    elif "--noise-test" in sys.argv:
        noise_test()
    else:
        main()
