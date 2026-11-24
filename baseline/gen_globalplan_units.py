"""Unit fixtures for crate unicorn-globalplan: each case calls one ORIGINAL function.

Run through gen_unicorn-globalplan_fixtures.py --units FILE, which installs the ROS stubs first.
Inputs are chosen to reach real branches: non-monotonic np.interp, nested contours, FITPACK with even and odd
degree, infeasible and degenerate QPs, zero curvature in the velocity planner, and so on.
"""
import json
import os
import sys
import types

import cv2
import numpy as np


def L(x):
    return np.asarray(x).tolist()


def blobs(rng, h, w, n):
    img = np.zeros((h, w), np.uint8)
    for _ in range(n):
        c = (int(rng.integers(0, w)), int(rng.integers(0, h)))
        r = int(rng.integers(2, max(3, min(h, w) // 4)))
        cv2.circle(img, c, r, 255 if rng.random() < 0.65 else 0, -1)
    return img


def rle_img(img):
    return {"h": int(img.shape[0]), "w": int(img.shape[1]), "data": L(img.astype(np.uint8).ravel())}


def ring_img(h=120, w=160, outer=50, inner=25):
    img = np.zeros((h, w), np.uint8)
    cv2.ellipse(img, (w // 2, h // 2), (outer + 20, outer), 0, 0, 360, 255, -1)
    cv2.ellipse(img, (w // 2, h // 2), (inner + 20, inner), 0, 0, 360, 0, -1)
    return img


def images(rng):
    out = []
    for h, w, n in [(40, 50, 6), (64, 64, 12), (30, 80, 9), (90, 70, 25), (15, 15, 3)]:
        out.append(blobs(rng, h, w, n))
    a = np.zeros((40, 40), np.uint8)
    a[5:35, 5:35] = 255; a[10:30, 10:30] = 0; a[14:26, 14:26] = 255; a[18:22, 18:22] = 0
    out.append(a)                       # nested: outer, hole, island, hole in island
    b = np.zeros((20, 20), np.uint8)
    b[0:20, 0:20] = 255; b[3:6, 3:6] = 0; b[10:13, 10:15] = 0; b[8, 8] = 0
    out.append(b)                       # foreground touches the image border, three holes
    c = np.zeros((9, 9), np.uint8); c[4, 4] = 255
    out.append(c)                       # one pixel
    d = np.zeros((9, 9), np.uint8)
    out.append(d)                       # empty
    e = np.zeros((60, 60), np.uint8); e[::3, ::3] = 255
    out.append(e)                       # 400 separate pixels: more than 126 labels, so nbd wraps
    f = np.zeros((60, 60), np.uint8); f[1:59:4, :] = 255; f[:, 1:59:4] = 255
    out.append(f)                       # grid with many holes in one component
    g = np.zeros((12, 12), np.uint8); g[2, 2] = g[3, 3] = g[4, 2] = g[3, 1] = 255
    out.append(g)                       # 8-connected diamond around a single background pixel
    return out


def gray_images(rng):
    out = [rng.integers(0, 256, (31, 37)).astype(np.uint8), (rng.random((24, 18)) > 0.2).astype(np.uint8) * 255]
    n = rng.integers(0, 3, (20, 40)).astype(np.uint8) * 100
    out.append(n)
    out.append(blobs(rng, 70, 60, 14))
    out.append(np.full((5, 5), 255, np.uint8))  # smaller than the kernel
    return out


def closed_curve(n, a=20.0, b=11.0, wob=1.5, seed=0):
    rng = np.random.default_rng(seed)
    th = np.linspace(0, 2 * np.pi, n, endpoint=False)
    r = 1 + 0.12 * np.sin(3 * th) + 0.05 * np.cos(7 * th)
    pts = np.column_stack((a * r * np.cos(th), b * r * np.sin(th)))
    pts += rng.normal(0, 0.003 * wob, pts.shape)
    return pts


def generate(path, urs):
    from gb_optimizer import global_planner_node as gpn  # noqa: F401  (applies _tph_compat)
    import quadprog
    import trajectory_planning_helpers as tph
    from scipy import interpolate, optimize
    from scipy.signal import savgol_filter
    from skimage.morphology import skeletonize
    from vel_planner.vel_planner import calc_vel_profile, calc_ax_poss

    rng = np.random.default_rng(20261107)
    d = {}

    # np.interp, including non-monotonic xp, where the search path matters --------------------------------------
    cases = []
    for n, m in [(3, 7), (4, 2), (5, 5), (8, 30), (40, 100), (200, 60), (1, 4)]:
        xp = np.sort(rng.random(n))
        fp = rng.normal(size=n)
        cases.append({"x": L(rng.random(m) * 1.4 - 0.2), "xp": L(xp), "fp": L(fp)})
        xp2 = xp + rng.normal(0, 0.05 / n, n)        # slightly out of order
        cases[-1]["y"] = L(np.interp(cases[-1]["x"], xp, fp))
        c2 = {"x": L(np.sort(rng.random(m))), "xp": L(xp2), "fp": L(fp)}
        c2["y"] = L(np.interp(c2["x"], xp2, fp))
        cases.append(c2)
    x3 = [0.0, 0.5, 0.5, 1.0, 2.0, float("nan")]
    cases.append({"x": [v if v == v else None for v in x3], "xp": [0.0, 0.5, 1.0, 1.0, 2.0, 3.0], "fp": [1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
                  "y": [v if v == v else None for v in np.interp(x3, [0.0, 0.5, 1.0, 1.0, 2.0, 3.0], [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]).tolist()]})
    d["interp"] = cases

    # savgol ---------------------------------------------------------------------------------------------------
    d["savgol"] = []
    for n, w in [(30, 21), (100, 21), (600, 41), (1200, 81), (21, 21)]:
        x = np.cumsum(rng.integers(-1, 2, n)).astype(float) + 100
        d["savgol"].append({"x": L(x), "window": w, "y": L(savgol_filter(x, w, 3, axis=0))})

    # morphology, distance transform ---------------------------------------------------------------------------
    d["morph"] = []
    d["dist"] = []
    for img in gray_images(rng):
        d["morph"].append({"img": rle_img(img), "out": rle_img(cv2.morphologyEx(img, cv2.MORPH_OPEN, np.ones((9, 9), np.uint8), iterations=1))})
        d["dist"].append({"img": rle_img(img), "out": L(cv2.distanceTransform(img, cv2.DIST_L2, 5).ravel())})

    # findContours ---------------------------------------------------------------------------------------------
    d["contours"] = []
    for img in images(rng):
        cs, h = cv2.findContours(img, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
        d["contours"].append({"img": rle_img(img), "contours": [L(np.array(c).reshape(-1, 2)) for c in cs],
                              "first_child": [] if h is None else L(h[0][:, 2]),
                              "parent": [] if h is None else L(h[0][:, 3])})

    # skeletonize ----------------------------------------------------------------------------------------------
    d["skeleton"] = []
    for img in images(rng) + [ring_img(), ring_img(90, 200, 35, 20)]:
        d["skeleton"].append({"img": rle_img(img), "out": rle_img(skeletonize(img, method="lee").astype(np.uint8) * 255)})

    # FITPACK --------------------------------------------------------------------------------------------------
    d["splprep"] = []
    for n, k, s, seed in [(200, 3, 1.0, 1), (200, 3, 0.05, 2), (200, 3, 20.0, 3), (120, 2, 0.5, 4), (150, 5, 0.3, 5),
                          (150, 4, 0.2, 6), (80, 3, 1e-4, 7), (60, 3, 1e-9, 8), (150, 1, 0.3, 9), (40, 3, 1e6, 10),
                          (800, 3, 1.0, 11), (1500, 3, 1.0, 12)]:
        p = closed_curve(n, seed=seed, wob=8)
        p = np.vstack((p, p[0]))
        (tck, u), fp, ier, _ = interpolate.splprep([p[:, 0], p[:, 1]], k=k, s=s, per=1, full_output=1)
        q = np.linspace(-0.2, 1.2, 57)
        ev = np.array(interpolate.splev(q, tck)).T
        d["splprep"].append({"pts": L(p), "k": k, "s": s, "t": L(tck[0]), "cx": L(tck[1][0]), "cy": L(tck[1][1]),
                             "fp": float(fp), "ier": int(ier), "u": L(u), "q": L(q), "eval": L(ev)})

    # fmin -----------------------------------------------------------------------------------------------------
    d["fmin"] = []
    for x0, a, b in [(0.3, 0.31, 0.0), (0.0, 0.002, 0.1), (1.0, 0.999, 0.01), (0.5, 0.2, 0.3), (-0.2, 0.5, 0.0), (0.7, 0.7, 0.0)]:
        f = lambda t, a=a, b=b: float(np.sqrt((t - a) ** 2 + b ** 2) + 0.2 * abs(np.sin(9 * t)) * abs(t - a))
        d["fmin"].append({"x0": x0, "a": a, "b": b, "x": float(np.asarray(optimize.fmin(f, x0=x0, disp=False)).item())})

    # quadprog -------------------------------------------------------------------------------------------------
    d["qp"] = []
    for i in range(30):
        n = int(rng.integers(2, 25))
        q = int(rng.integers(1, 3 * n))
        A = rng.normal(size=(n, n))
        G = A.T @ A + 1e-3 * np.eye(n)
        a = rng.normal(size=n)
        C = rng.normal(size=(n, q))
        x0 = rng.normal(size=n)
        slack = rng.random(q) * (rng.random(q) > 0.3)  # some constraints tight at x0: degenerate active sets
        b = C.T @ x0 - slack
        meq = int(rng.integers(0, min(q, n) // 2 + 1)) if i % 3 == 0 else 0
        b[:meq] = (C.T @ x0)[:meq]
        c = {"G": L(G.T.ravel()), "a": L(a), "C": L(C.T.ravel()), "b": L(b), "meq": meq, "n": n, "q": q}
        r = quadprog.solve_qp(G, a, C, b, meq)
        c.update(x=L(r[0]), obj=float(r[1]), xu=L(r[2]), iters=L(r[3]), lagr=L(r[4]), iact=L(r[5]))
        d["qp"].append(c)
    # Duplicate and opposing constraints.
    G = np.eye(3); a = np.array([1.0, 2.0, 3.0])
    C = np.array([[1.0, 1.0, -1.0], [0, 0, 0], [0, 0, 0]]); b = np.array([0.5, 0.5, -0.5])
    r = quadprog.solve_qp(G, a, C, b, 0)
    d["qp"].append({"G": L(G.T.ravel()), "a": L(a), "C": L(C.T.ravel()), "b": L(b), "meq": 0, "n": 3, "q": 3,
                    "x": L(r[0]), "obj": float(r[1]), "xu": L(r[2]), "iters": L(r[3]), "lagr": L(r[4]), "iact": L(r[5])})
    # Errors.
    d["qp_infeasible"] = {"G": L(np.eye(2).ravel()), "a": [0.0, 0.0], "C": L(np.array([[1.0, -1.0], [0.0, 0.0]]).T.ravel()),
                          "b": [1.0, 1.0], "n": 2, "q": 2}
    d["qp_notpd"] = {"G": [1.0, 0.0, 0.0, -1.0], "a": [0.0, 0.0], "C": [1.0, 0.0], "b": [0.0], "n": 2, "q": 1}
    for key, want in (("qp_infeasible", "inconsistent"), ("qp_notpd", "positive definite")):
        c = d[key]
        try:
            quadprog.solve_qp(np.array(c["G"]).reshape(2, 2), np.array(c["a"]), np.array(c["C"]).reshape(c["q"], 2).T, np.array(c["b"]), 0)
            raise AssertionError("expected failure")
        except ValueError as e:
            assert want in str(e), e

    # TPH on a short closed track --------------------------------------------------------------------------------
    p = closed_curve(70, seed=20, wob=3)
    widths = 1.2 + 0.3 * np.sin(np.linspace(0, 9, 70))
    track = np.column_stack((p, widths, widths[::-1]))
    cl = np.vstack((p, p[0]))
    d["calc_splines"] = []
    for scaling in (True, False):
        cx, cy, A, nv = tph.calc_splines.calc_splines(path=cl, use_dist_scaling=scaling)
        d["calc_splines"].append({"path": L(cl), "use_dist_scaling": scaling, "cx": L(cx), "cy": L(cy), "normvec": L(nv)})
    cx, cy, A, nv = tph.calc_splines.calc_splines(path=cl)
    lens = tph.calc_spline_lengths.calc_spline_lengths(coeffs_x=cx, coeffs_y=cy)
    d["spline_lengths"] = L(lens)
    inter = tph.interp_splines.interp_splines(coeffs_x=cx, coeffs_y=cy, spline_lengths=lens, incl_last_point=False, stepsize_approx=0.17)
    d["interp_splines"] = {"path": L(inter[0]), "inds": L(inter[1]), "t": L(inter[2]), "dists": L(inter[3])}
    psi, kap = tph.calc_head_curv_an.calc_head_curv_an(coeffs_x=cx, coeffs_y=cy, ind_spls=inter[1], t_spls=inter[2])
    d["head_curv_an"] = {"psi": L(psi), "kappa": L(kap)}
    psi2, kap2 = tph.calc_head_curv_num.calc_head_curv_num(path=p, el_lengths=0.1 * np.ones(len(p) - 1), is_closed=False,
                                                           stepsize_curv_preview=5.0, stepsize_curv_review=5.0)
    d["head_curv_num"] = {"path": L(p), "psi": L(psi2), "kappa": L(kap2)}
    vals = [0.0, 1.0, -1.0, 3.2, -3.2, 7.0, -7.0, np.pi, -np.pi, 2 * np.pi, -2 * np.pi, 1e-12]
    d["normalize_psi"] = {"in": vals, "out": L(tph.normalize_psi.normalize_psi(np.array(vals)))}
    d["track"] = L(track)
    alpha = rng.normal(0, 0.1, 70)
    rl = tph.create_raceline.create_raceline(refline=p, normvectors=nv, alpha=alpha, stepsize_interp=0.2)
    d["create_raceline"] = {"alpha": L(alpha), "path": L(rl[0]), "inds": L(rl[4]), "t": L(rl[5]), "dists": L(rl[6]),
                            "lengths": L(rl[7]), "el": L(rl[8])}
    ws = tph.interp_track_widths.interp_track_widths(w_track=track[:, 2:], spline_inds=rl[4], t_values=rl[5], incl_last_point=False)
    d["track_widths"] = L(ws)

    # Capture quadprog's arguments to check H = E'E and f = 2E'k numerically, on the real optimizer.
    real_solve = tph.opt_min_curv.quadprog.solve_qp
    captured = {}

    class Cap:
        @staticmethod
        def solve_qp(H, a, C, b, meq):
            captured.update(H=H, a=a, C=C, b=b)
            return real_solve(H, a, C, b, meq)
    tph.opt_min_curv.quadprog = Cap()
    d["opt_min_curv"] = []
    for bound, w in [(1.5, 0.6), (0.12, 0.6), (5.0, 2.0)]:
        try:
            a_opt, err = tph.opt_min_curv.opt_min_curv(reftrack=track.copy(), normvectors=nv, A=A, kappa_bound=bound, w_veh=w)
            d["opt_min_curv"].append({"bound": bound, "w": w, "alpha": L(a_opt), "err": float(err), "failed": None})
            H, a, C, b = (captured[k] for k in ("H", "a", "C", "b"))
            n = H.shape[0]
            E = C[:, 3 * n:].T             # column i of C is -G[i, :], and the last block of G is -E
            cons = -b                      # con_ge = bound - k
            k_ref = bound - cons[2 * n:3 * n]
            d.setdefault("algebra_check", []).append({
                "h_rel": float(np.abs(H - E.T @ E).max() / np.abs(H).max()),
                "f_rel": float(np.abs(-a - 2 * E.T @ k_ref).max() / np.abs(a).max()),
                "objective_note": "QP minimises 0.5 x'Hx + f'x with H=E'E, f=2E'k, i.e. ||Ex + 2k||^2 / 2",
            })
        except (RuntimeError, ValueError) as e:
            d["opt_min_curv"].append({"bound": bound, "w": w, "alpha": None, "err": None, "failed": str(e)})
    tph.opt_min_curv.quadprog = quadprog
    d["opt_shortest_path"] = []
    for w in (0.6, 2.6, 10.0):
        d["opt_shortest_path"].append({"w": w, "alpha": L(tph.opt_shortest_path.opt_shortest_path(reftrack=track.copy(), normvectors=nv, w_veh=w))})
    r = tph.iqp_handler.iqp_handler(reftrack=track.copy(), normvectors=nv, A=A, spline_len=lens, psi=None, kappa=None, dkappa=None,
                                    kappa_bound=1.5, w_veh=0.6, print_debug=False, plot_debug=False, stepsize_interp=0.3,
                                    iters_min=4, curv_error_allowed=0.01)
    d["iqp"] = {"alpha": L(r[0]), "reftrack": L(r[1]), "normvec": L(r[2])}

    d["spline_approximation"] = []
    for s, prep, reg in [(1.0, 0.05, 0.2), (0.1, 0.1, 0.5), (5.0, 0.2, 1.0)]:
        out = tph.spline_approximation.spline_approximation(track=track, k_reg=3, s_reg=s, stepsize_prep=prep, stepsize_reg=reg, debug=False)
        d["spline_approximation"].append({"s": s, "prep": prep, "reg": reg, "out": L(out)})

    # Velocity planner -----------------------------------------------------------------------------------------
    ggv = np.array([[0.0, 5.0, 4.5], [4.0, 5.5, 4.0], [8.0, 4.0, 3.5], [16.0, 3.0, 3.0]])
    axm = np.array([[0.0, 5.0], [5.0, 4.0], [16.0, 1.0]])
    bax = np.array([[0.0, 3.0], [5.0, 4.5], [16.0, 6.0]])
    kappa = 0.05 + 0.4 * np.sin(np.linspace(0, 12, 120)) ** 2 * np.sign(np.sin(np.linspace(0, 5, 120)))
    kappa[30:40] = 0.0
    el = 0.1 + 0.02 * np.cos(np.linspace(0, 3, 120))
    drag, mass = 0.0136, 3.518
    d["vel"] = []
    common = dict(ax_max_machines=axm, b_ax_max_machines=bax, drag_coeff=drag, m_veh=mass)
    specs = [
        dict(closed=True, ggv=ggv, v_max=15.0, dyn_model_exp=1.0),
        dict(closed=True, ggv=ggv, v_max=None, dyn_model_exp=2.0),
        dict(closed=True, ggv=ggv, v_max=5.0, dyn_model_exp=1.3, filt_window=5),
        dict(closed=True, ggv=ggv, v_max=15.0, dyn_model_exp=1.0, mu=0.8 + 0.2 * np.cos(np.linspace(0, 7, 120))),
        dict(closed=True, loc_gg=np.column_stack((3 + np.sin(np.linspace(0, 4, 120)), 3 + np.cos(np.linspace(0, 4, 120)))), v_max=12.0, dyn_model_exp=1.0),
        dict(closed=False, ggv=ggv, v_max=15.0, dyn_model_exp=1.0, v_start=1.0, v_end=0.5),
        dict(closed=False, ggv=ggv, v_max=15.0, dyn_model_exp=1.5, v_start=-1.0),
        dict(closed=False, ggv=ggv, v_max=8.0, dyn_model_exp=1.0, v_start=3.0, filt_window=7),
    ]
    for spec in specs:
        lens_ = el[:-1] if not spec["closed"] else el
        vx = calc_vel_profile(kappa=kappa, el_lengths=lens_, **common, **spec)
        e = {k: (L(v) if isinstance(v, np.ndarray) else v) for k, v in spec.items()}
        e.update(vx=L(vx))
        d["vel"].append(e)
    d["vel_common"] = {"axm": L(axm), "bax": L(bax), "kappa": L(kappa), "el": L(el), "drag": drag, "mass": mass}
    d["ax_poss"] = []
    for v, rad, mu, exp, mode in [(0.0, 5.0, 1.0, 1.0, "accel_forw"), (6.0, np.inf, 1.0, 1.0, "accel_forw"), (6.0, 10.0, 0.9, 2.0, "decel_backw"),
                                  (9.0, 0.1, 1.0, 1.0, "decel_backw"), (20.0, 100.0, 1.0, 1.5, "accel_forw")]:
        d["ax_poss"].append({"v": v, "radius": rad if np.isfinite(rad) else None, "mu": mu, "exp": exp, "mode": mode,
                             "out": float(calc_ax_poss(vx_start=v, radius=rad, ggv=ggv, mu=mu, dyn_model_exp=exp, drag_coeff=drag, m_veh=mass,
                                                       ax_max_machines=axm, b_ax_max_machines=bax, mode=mode))})
    d["ggv"] = L(ggv)
    vx_ = np.array([2.0, 3.0, 3.0, 2.0, 2.5]); el_ = np.array([0.1, 0.2, 0.1, 0.15, 0.2])
    vx_cl = np.append(vx_, vx_[0])
    ax_ = tph.calc_ax_profile.calc_ax_profile(vx_profile=vx_cl, el_lengths=el_, eq_length_output=False)
    d["ax_t"] = {"vx": L(vx_), "el": L(el_), "ax": L(ax_), "t": L(tph.calc_t_profile.calc_t_profile(vx_profile=vx_, ax_profile=ax_, el_lengths=el_))}

    # Node methods ---------------------------------------------------------------------------------------------
    P = gpn.GlobalPlanner
    ring = ring_img(120, 160, 45, 25)
    sk = skeletonize(ring, method="lee")
    d["extract_centerline"] = {"skeleton": rle_img(sk.astype(np.uint8) * 255), "cases": []}
    length = None
    for test_on_car, editor, cent_length in [(True, True, 0.0), (False, False, 0.0), (True, False, None), (True, False, 1.0)]:
        selfy = types.SimpleNamespace(map_resolution=0.05, test_on_car=test_on_car, map_editor=editor)
        if cent_length is None:
            cl_ = P.extract_centerline(types.SimpleNamespace(map_resolution=0.05, test_on_car=False, map_editor=False), sk, 0.0)
            cent_length = float(np.sum(np.hypot(*np.diff(np.vstack((cl_, cl_[0])), axis=0).T)) * 0.05)
        try:
            out = P.extract_centerline(selfy, sk, cent_length)
            d["extract_centerline"]["cases"].append({"test_on_car": test_on_car, "editor": editor, "cent_length": cent_length, "out": L(out), "error": None})
        except (IOError, ValueError) as e:
            d["extract_centerline"]["cases"].append({"test_on_car": test_on_car, "editor": editor, "cent_length": cent_length, "out": None, "error": type(e).__name__})
    d["no_closed"] = rle_img(np.eye(20, dtype=np.uint8) * 255)
    d["smooth"] = []
    for n in (60, 300, 700, 1500, 2600):
        th = np.linspace(0, 2 * np.pi, n, endpoint=False)
        c = np.column_stack((np.round(n * 0.3 * np.cos(th) + 2000), np.round(n * 0.2 * np.sin(th) + 2000))).astype(np.int32)
        d["smooth"].append({"c": L(c), "out": L(P.smooth_centerline(c))})
    d["conv_psi"] = {"in": [-3.0, 0.0, 1.5, 1.6, 3.0], "out": [P.conv_psi(v) for v in [-3.0, 0.0, 1.5, 1.6, 3.0]]}
    d["compare_direction"] = [[a, b, bool(P.compare_direction(a, b))] for a, b in [(0.0, 1.0), (0.0, 2.0), (3.0, -3.0), (-3.1, 1.4), (1.5707, 0.0)]]

    # Teaching code --------------------------------------------------------------------------------------------
    cac = os.path.join(os.path.dirname(urs), "creating_autonomous_car/planner/planner")
    sys.path.insert(0, cac)
    import trajectory_optimizer as t_opt
    import track_bounds as t_bounds
    import centerline_extractor as t_ce
    x, y = p[:, 0], p[:, 1]
    w_r, w_l = track[:, 2], track[:, 3]
    TO = t_opt.TrajectoryOptimizer
    rs = TO._resample_uniform(x, y, w_r, w_l, 0.25)
    pg, kg = TO._geom(x, y)
    vp = TO._speed_profile(x, y, kg, 6.0, 6.0, 4.0)
    bnd = closed_curve(40, a=24, b=15, seed=30)
    d["teaching"] = {"x": L(x), "y": L(y), "w_r": L(w_r), "w_l": L(w_l), "resample": [L(v) for v in rs], "psi": L(pg), "kappa": L(kg), "speed": L(vp),
                     "boundary": L(bnd), "min_dist": L(t_bounds.TrackBounds._min_distances(np.column_stack((x, y)), bnd))}
    try:
        TO._optimize(x, y, w_r, w_l, 0.2, 6.0, 6.0, 4.0, 0.25)
        d["teaching"]["optimize_implemented"] = True
    except NotImplementedError:
        d["teaching"]["optimize_implemented"] = False
    CE = t_ce.CenterlineExtractor
    selfy = types.SimpleNamespace(get_logger=lambda: types.SimpleNamespace(info=lambda *_: None, warn=lambda *_: None))
    map_dir = os.path.join(urs, "stack_master/maps/f")
    img = cv2.flip(cv2.imread(os.path.join(map_dir, "f.png"), cv2.IMREAD_GRAYSCALE), 0)
    res, origin = 0.05, [-5.0, -8.35]
    bw = np.where(img > int(0.65 * 255), 255, 0).astype(np.uint8)
    opening = cv2.morphologyEx(bw, cv2.MORPH_OPEN, np.ones((9, 9), np.uint8), iterations=1)
    skel = skeletonize(opening, method="lee")
    cells = CE._extract_centerline(selfy, (skel * 255).astype(np.uint8), res)
    smooth = CE._smooth_centerline(cells)
    meter = np.zeros_like(smooth)
    meter[:, 0] = smooth[:, 0] * res + origin[0]
    meter[:, 1] = smooth[:, 1] * res + origin[1]
    if not CE._compute_signed_area(meter) > 0:
        smooth = np.flip(smooth, axis=0)
        meter = np.flip(meter, axis=0)
    dist = cv2.distanceTransform(opening, cv2.DIST_L2, 5)
    widths = CE._compute_track_widths(smooth, dist, res)
    br, bl = CE._extract_wall_boundaries(selfy, opening, meter, res, origin[0], origin[1])
    d["teaching_extract"] = {"resolution": res, "origin": origin, "smooth": L(smooth), "meter": L(meter), "widths": L(widths.astype(np.float64)), "bound_r": L(br), "bound_l": L(bl)}
    # 30 points raise a broadcast ValueError in the original (centerline_extractor.py:272), so they are not tried.
    d["teaching_short_smooth"] = [{"c": L(cells[:n]), "out": L(CE._smooth_centerline(cells[:n]))} for n in (4, 60)]

    # A map whose track has a pillar: three closed contours, so the watershed path fails over to the distance
    # transform. It is stored as a PNG and run through the whole pipeline by the driver script.
    here = os.path.dirname(os.path.abspath(__file__))
    synth = os.path.join(here, "fixtures", "globalplan_synth")
    os.makedirs(synth, exist_ok=True)
    m = np.zeros((300, 400), np.uint8)
    cv2.ellipse(m, (200, 150), (180, 130), 0, 0, 360, 255, -1)
    cv2.ellipse(m, (200, 150), (90, 50), 0, 0, 360, 0, -1)
    cv2.circle(m, (200, 60), 9, 0, -1)
    cv2.imwrite(os.path.join(synth, "synth.png"), m)
    with open(os.path.join(synth, "synth.yaml"), "w") as fh:
        fh.write("image: synth.png\nresolution: 0.05\norigin: [-10.0, -7.5, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")

    json.dump(d, open(path, "w"), allow_nan=True)
    print("units written:", os.path.getsize(path), "bytes;", "algebra:", d["algebra_check"])
