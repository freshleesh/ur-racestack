#!/usr/bin/env python3
"""Runs the ORIGINAL global planner (gb_optimizer + tph + vel_planner) end to end without ROS.

The ROS modules are stubbed through sys.modules, as baseline/run_closed_loop.py does, and the node is
driven the way stack_master/launch/raceline_generator.launch.xml drives it (create_map=false,
create_global_path=true, enable_mintime=false).

Modes
  --map f --fixture FILE   also record every pipeline stage for the Rust parity tests
  --map f --timing FILE    record stage timings only, with no recording overhead
  --units FILE             run individual original functions on inputs that reach edge cases

Nothing is written under unicorn-racing-stack: the optimizer's os.makedirs("outputs") is suppressed
and global_waypoints.json is redirected to --out. The original always writes its intermediate
centerline to /tmp/map_centerline[_2].csv, so do not run two instances of this script at once.
"""
import argparse
import json
import math
import os
import sys
import time
import traceback
import types

T0 = time.perf_counter()
sys.dont_write_bytecode = True

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
URS = os.path.join(ROOT, "unicorn-racing-stack")
HERE = os.path.dirname(os.path.abspath(__file__))


# ---------------------------------------------------------------------------------- ROS stubs ---
class Msg:
    """Attribute bag that keeps declaration order, so the dict conversion matches rosidl's."""


def _duration():
    m = Msg(); m.sec = 0; m.nanosec = 0; return m


def _header():
    h = Msg(); h.stamp = _duration(); h.frame_id = ""; return h


def _vec(**kw):
    m = Msg()
    for k, v in kw.items():
        setattr(m, k, v)
    return m


class Marker(Msg):
    SPHERE = 2
    CYLINDER = 3

    def __init__(self):
        self.header = _header()
        self.ns = ""
        self.id = 0
        self.type = 0
        self.action = 0
        self.pose = _vec(position=_vec(x=0.0, y=0.0, z=0.0), orientation=_vec(x=0.0, y=0.0, z=0.0, w=1.0))
        self.scale = _vec(x=0.0, y=0.0, z=0.0)
        self.color = _vec(r=0.0, g=0.0, b=0.0, a=0.0)
        self.lifetime = _duration()
        self.frame_locked = False
        self.points = []
        self.colors = []
        self.texture_resource = ""
        self.texture = _vec(header=_header(), format="", data=[])
        self.uv_coordinates = []
        self.text = ""
        self.mesh_resource = ""
        self.mesh_file = _vec(filename="", data=[])
        self.mesh_use_embedded_materials = False


class MarkerArray(Msg):
    def __init__(self):
        self.markers = []


class Wpnt(Msg):
    def __init__(self):
        self.id = 0
        self.s_m = 0.0
        self.d_m = 0.0
        self.x_m = 0.0
        self.y_m = 0.0
        self.d_right = 0.0
        self.d_left = 0.0
        self.psi_rad = 0.0
        self.kappa_radpm = 0.0
        self.vx_mps = 0.0
        self.ax_mps2 = 0.0


class WpntArray(Msg):
    def __init__(self):
        self.header = _header()
        self.wpnts = []


def to_dict(m):
    if isinstance(m, Msg):
        return {k: to_dict(v) for k, v in vars(m).items()}
    if isinstance(m, list):
        return [to_dict(v) for v in m]
    if hasattr(m, "item"):  # numpy scalar: the real message field stores a plain float
        return m.item()
    return m


class _Pub:
    def publish(self, _msg):
        pass


class _Log:
    def info(self, _s): pass
    def warn(self, s): print("[warn]", s)


class _Param:
    def __init__(self, value):
        self.value = value


PARAM_OVERRIDES = {}


class Node:
    def __init__(self, _name, **_kw):
        self._p = {}

    def declare_parameter(self, name, default):
        self._p[name] = PARAM_OVERRIDES.get(name, default)

    def get_parameter(self, name):
        return _Param(self._p[name])

    def get_logger(self):
        return _Log()

    def create_subscription(self, *_a, **_k):
        return None

    def create_publisher(self, *_a, **_k):
        return _Pub()


def _stub(name, **attrs):
    mod = types.ModuleType(name)
    for k, v in attrs.items():
        setattr(mod, k, v)
    sys.modules[name] = mod
    return mod


def install_stubs():
    class _Any(Msg):
        def __init__(self, *a, **k):
            self.position = _vec(x=0.0, y=0.0, z=0.0)
            self.data = None
    _stub("rclpy", ok=lambda: True, init=lambda **k: None, shutdown=lambda: None)
    sys.modules["rclpy"].__path__ = []
    _stub("rclpy.node", Node=Node)
    _stub("rclpy.qos", QoSProfile=lambda **k: None, DurabilityPolicy=types.SimpleNamespace(TRANSIENT_LOCAL=1),
          HistoryPolicy=types.SimpleNamespace(KEEP_LAST=1))
    sm = os.path.join(URS, "stack_master")
    _stub("ament_index_python").__path__ = []
    _stub("ament_index_python.packages", get_package_share_directory=lambda _n: sm)
    _stub("nav_msgs").__path__ = []
    _stub("nav_msgs.msg", OccupancyGrid=_Any)
    _stub("geometry_msgs").__path__ = []
    _stub("geometry_msgs.msg", Pose=_Any, PoseStamped=_Any, PoseWithCovarianceStamped=_Any)
    _stub("f110_msgs").__path__ = []
    _stub("f110_msgs.msg", Wpnt=Wpnt, WpntArray=WpntArray)
    _stub("transforms3d").__path__ = []
    _stub("transforms3d.euler", quat2euler=lambda q: (0, 0, 0))
    _stub("visualization_msgs").__path__ = []
    _stub("visualization_msgs.msg", Marker=Marker, MarkerArray=MarkerArray)
    _stub("std_msgs").__path__ = []
    _stub("std_msgs.msg", String=_Any, Bool=_Any, Float32=_Any)
    _stub("rosidl_runtime_py").__path__ = []
    _stub("rosidl_runtime_py.convert", message_to_ordereddict=to_dict)
    _stub("rosidl_runtime_py.set_message", set_message_fields=lambda *a: None)
    sys.path[:0] = [os.path.join(URS, "planner/gb_optimizer"),
                    os.path.join(URS, "race_utils/f110_utils/libs/vel_planner")]
    # The optimizer creates <module>/outputs inside the source tree. The baseline must stay untouched.
    real_makedirs = os.makedirs

    def makedirs(path, *a, **k):
        if os.path.abspath(path).startswith(URS):
            return None
        return real_makedirs(path, *a, **k)
    os.makedirs = makedirs
    os.environ["MPLBACKEND"] = "Agg"


# ------------------------------------------------------------------------- recording helpers ---
def rle(img):
    """Row-major run-length encoding of a 2-D uint8/bool array: [h, w, first_value, run, run, ...]
    for a binary image, or [h, w, None, [value, run], ...] when it has other values."""
    import numpy as np
    a = np.asarray(img).astype(np.uint8).ravel()
    change = np.flatnonzero(a[1:] != a[:-1]) + 1
    starts = np.concatenate(([0], change))
    ends = np.concatenate((change, [a.size]))
    return {"h": int(img.shape[0]), "w": int(img.shape[1]), "values": a[starts].tolist(),
            "runs": (ends - starts).tolist()}


class Stages:
    """Wall time per stage plus, when `record` is on, the arrays that stage produced."""

    def __init__(self, record):
        self.record = record
        self.times = {}
        self.data = {}

    def wrap(self, owner, attr, stage, save=None, count=True):
        fn = getattr(owner, attr)
        rec = self

        def wrapped(*a, **k):
            t = time.perf_counter()
            res = fn(*a, **k)
            dt = time.perf_counter() - t
            rec.times[stage] = rec.times.get(stage, 0.0) + dt
            if count:
                rec.times[stage + "#calls"] = rec.times.get(stage + "#calls", 0) + 1
            if rec.record and save is not None:
                save(res, a, k)
            return res
        setattr(owner, attr, wrapped)

    def push(self, key, value):
        self.data.setdefault(key, []).append(value)


def tolist(x):
    import numpy as np
    return np.asarray(x).tolist()


def run_map(args):
    install_stubs()
    t_imports = time.perf_counter()
    import numpy as np
    from gb_optimizer import global_planner_node as gpn
    from gb_optimizer import readwrite_global_waypoints as rw
    from global_racetrajectory_optimization import trajectory_optimizer as topt
    from global_racetrajectory_optimization.helper_funcs_glob import src as hsrc  # noqa: F401
    import trajectory_planning_helpers as tph
    import matplotlib.pyplot as plt
    import cv2
    import yaml
    import_s = time.perf_counter() - t_imports

    out_path = args.out
    rw._waypoints_path = lambda _m: out_path

    cfg = yaml.safe_load(open(os.path.join(URS, "stack_master/config/global_planner_params.yaml")))
    params = cfg["global_planner"]["ros__parameters"]
    map_dir = (args.map_dir or os.path.join(URS, "stack_master/maps", args.map)) + "/"
    # Values raceline_generator.launch.xml sets on top of the yaml.
    PARAM_OVERRIDES.update(params)
    PARAM_OVERRIDES.update(racecar_version=args.racecar_version, create_map=False, create_global_path=True,
                           map=args.map, map_dir=map_dir, reverse_mapping=args.reverse, show_plots=False,
                           enable_mintime=False)
    if args.safety_width is not None:
        PARAM_OVERRIDES.update(safety_width=args.safety_width, safety_width_sp=args.safety_width)

    st = Stages(record=args.fixture is not None)
    d = st.data

    # Stage wrappers ------------------------------------------------------------------------------
    real_morph = cv2.morphologyEx

    class CvProxy:
        def __getattr__(self, name):
            return getattr(cv2, name)

        @staticmethod
        def morphologyEx(*a, **k):
            t = time.perf_counter()
            r = real_morph(*a, **k)
            st.times["1_opening"] = st.times.get("1_opening", 0.0) + time.perf_counter() - t
            if st.record:
                d["bw"] = rle(a[0])
                d["opening"] = rle(r)
            return r
    gpn.cv2 = CvProxy()

    st.wrap(gpn, "skeletonize", "2_skeleton", lambda r, a, k: d.__setitem__("skeleton", rle(r)))
    P = gpn.GlobalPlanner
    st.wrap(P, "extract_centerline", "3_extract_centerline", lambda r, a, k: d.__setitem__("centerline", tolist(r)))
    st.wrap(P, "smooth_centerline", "4_smooth_centerline",
            lambda r, a, k: d.__setitem__("centerline_smooth", tolist(r)))
    gpn.GlobalPlanner.smooth_centerline = staticmethod(P.smooth_centerline)

    def save_bounds(r, a, k):
        d["bound_r_water"] = tolist(r[0])
        d["bound_l_water"] = tolist(r[1])
        d["centerline_smooth_oriented"] = tolist(a[1] if len(a) > 1 else k["centerline"])
    st.wrap(P, "extract_track_bounds", "5_extract_track_bounds", save_bounds)

    def save_cent(r, a, k):
        if "cent_with_dist" not in d:
            d["cent_with_dist"] = tolist(r)
    st.wrap(P, "add_dist_to_cent", "6_add_dist_to_cent", save_cent)
    st.wrap(P, "dist_to_bounds", "6b_dist_to_bounds_all", None)

    def save_prep(r, a, k):
        st.push("prep_track", {"reftrack": tolist(r[0]), "normvec": tolist(r[1]),
                               "coeffs_x": tolist(r[3]), "coeffs_y": tolist(r[4])})
    hp = topt.helper_funcs_glob.src.prep_track
    st.wrap(hp, "prep_track", "7_prep_track", save_prep)

    def save_spl(r, a, k):
        st.push("spline_approximation", tolist(r))
    st.wrap(tph.spline_approximation, "spline_approximation", "7a_spline_approximation", save_spl)

    def save_mc(r, a, k):
        st.push("opt_min_curv", {"alpha": tolist(r[0]), "curv_error_max": float(r[1])})
    st.wrap(tph.opt_min_curv, "opt_min_curv", "8a_opt_min_curv", save_mc)

    def save_iqp(r, a, k):
        st.push("iqp", {"alpha": tolist(r[0]), "reftrack": tolist(r[1]), "normvec": tolist(r[2])})
    st.wrap(tph.iqp_handler, "iqp_handler", "8_iqp_handler", save_iqp)

    def save_sp(r, a, k):
        st.push("shortest_path_alpha", tolist(r))
    st.wrap(tph.opt_shortest_path, "opt_shortest_path", "9_opt_shortest_path", save_sp)

    # quadprog is a C extension: timed through the module attribute both optimizers look up.
    import quadprog as qp_real

    class QpProxy:
        @staticmethod
        def solve_qp(*a, **k):
            t = time.perf_counter()
            r = qp_real.solve_qp(*a, **k)
            st.times["qp_solve"] = st.times.get("qp_solve", 0.0) + time.perf_counter() - t
            st.times["qp_solve#calls"] = st.times.get("qp_solve#calls", 0) + 1
            if st.record:
                st.push("qp_iters", [int(r[3][0]), int(r[3][1])])
            return r
    tph.opt_min_curv.quadprog = QpProxy()
    tph.opt_shortest_path.quadprog = QpProxy()

    def save_vel(r, a, k):
        st.push("calc_vel_profile", {"kappa": tolist(k["kappa"]), "el_lengths": tolist(k["el_lengths"]),
                                     "vx": tolist(r)})
    st.wrap(topt, "calc_vel_profile", "10_calc_vel_profile", save_vel)

    def save_opt(r, a, k):
        st.push("trajectory_optimizer", {"traj": tolist(r[0]), "bound1": tolist(r[1]), "bound2": tolist(r[2]),
                                         "est_t": float(r[3]), "type": k["curv_opt_type"],
                                         "safety_width": k["safety_width"]})
    gpn_opt = gpn.trajectory_optimizer
    def opt_wrapped(*a, **k):
        t = time.perf_counter()
        r = gpn_opt(*a, **k)
        key = "11_trajectory_optimizer"
        st.times[key] = st.times.get(key, 0.0) + time.perf_counter() - t
        if st.record:
            save_opt(r, a, k)
        return r
    gpn.trajectory_optimizer = opt_wrapped

    st.wrap(rw, "write_global_waypoints", "12_write_json")
    gpn.write_global_waypoints = rw.write_global_waypoints

    # The node's unconditional debug figure (global_planner_node.py:458-462).
    real_subplots = plt.subplots
    plot_time = {"t": 0.0}
    def timed_subplots(*a, **k):
        t = time.perf_counter()
        r = real_subplots(*a, **k)
        plot_time["t"] += time.perf_counter() - t
        return r
    plt.subplots = timed_subplots

    # Run -----------------------------------------------------------------------------------------
    t_run = time.perf_counter()
    sink = open(os.devnull, "w") if args.quiet else None
    stdout = sys.stdout
    if sink:
        sys.stdout = sink
    planner = None
    failure = None
    try:
        planner = gpn.GlobalPlanner()
        planner.global_plan_loop()
    except Exception as e:  # recorded: the fallback map makes the original raise, see report
        failure = {"type": type(e).__name__, "message": str(e),
                   "where": traceback.extract_tb(e.__traceback__)[-1].name}
    finally:
        sys.stdout = stdout
    run_s = time.perf_counter() - t_run
    total = time.perf_counter() - T0

    result = {"map": args.map, "import_s": import_s, "pipeline_s": run_s, "process_s": total,
              "stages_s": st.times, "watershed": planner.watershed, "map_info_str": planner.map_info_str,
              "est_lap_time": float(planner.est_lap_time), "exception": failure}
    if args.timing:
        json.dump(result, open(args.timing, "w"), indent=1)
    if args.fixture:
        d["result"] = result
        d["resolution"] = planner.map_resolution
        d["origin"] = [planner.map_origin.position.x, planner.map_origin.position.y]
        # FITPACK output for the same data spline_approximation hands to it.
        from scipy import interpolate
        track = np.array(d["cent_with_dist"])
        interp = tph.interp_track.interp_track(track=track, stepsize=0.05)
        cl = np.vstack((interp, interp[0]))
        res = interpolate.splprep([cl[:, 0], cl[:, 1]], k=3, s=1, per=1, full_output=1)
        (tck, u), fp, ier, _ = res
        d["splprep"] = {"t": tolist(tck[0]), "cx": tolist(tck[1][0]), "cy": tolist(tck[1][1]), "fp": float(fp),
                        "ier": int(ier), "u": tolist(u), "track_interp": tolist(cl)}
        json.dump(d, open(args.fixture, "w"))
    print(json.dumps({k: result[k] for k in ("map", "import_s", "pipeline_s", "process_s", "watershed",
                                             "map_info_str", "est_lap_time")}))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--map")
    ap.add_argument("--racecar-version", default="CAR")
    ap.add_argument("--map-dir")
    ap.add_argument("--reverse", action="store_true")
    ap.add_argument("--safety-width", type=float)
    ap.add_argument("--out", default=os.devnull)
    ap.add_argument("--fixture")
    ap.add_argument("--timing")
    ap.add_argument("--units")
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args()
    if args.units:
        install_stubs()
        sys.path.insert(0, HERE)
        from gen_globalplan_units import generate
        generate(args.units, URS)
    else:
        run_map(args)
