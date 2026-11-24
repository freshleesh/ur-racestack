#!/usr/bin/env python3
"""Runs the ORIGINAL planner nodes without ROS and records what they do, for unicorn-planner.

rclpy and the message packages are stubbed through sys.modules, as run_closed_loop.py does. The node
classes, FrenetConverter, GridFilter, tph, CCMA and SciPy are the originals. Every node case is an
event log: Rust replays the events and compares each "step" output.

    baseline/.env/bin/python baseline/gen_planner_fixtures.py            # write fixtures
    taskset -c 3 baseline/.env/bin/python baseline/gen_planner_fixtures.py --timing --repeat 5
"""
import argparse
import copy
import json
import math
import os
import sys
import time
import types

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
URS = os.path.join(ROOT, "unicorn-racing-stack")
CAC = os.path.join(ROOT, "creating_autonomous_car")
MAP_DIR = os.path.join(URS, "stack_master/maps/f")
FIXTURES = os.path.join(HERE, "fixtures")
SCALE = 0.8  # /global_waypoints_scaled is the raceline at this speed factor.


# ---------------------------------------------------------------------------------- stubs
class Msg:
    """Attribute bag. Unset attributes become nested messages, as ROS default-constructs them."""
    CYLINDER, SPHERE, LINE_STRIP, ADD, DELETEALL = 3, 2, 4, 0, 3

    def __init__(self, **kw):
        self.__dict__.update(kw)

    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        value = Msg()
        object.__setattr__(self, name, value)
        return value


def msg_class(name, **defaults):
    def init(self, **kw):
        for key, val in defaults.items():
            setattr(self, key, copy.copy(val))
        self.__dict__.update(kw)
    return type(name, (Msg,), {"__init__": init})


WPNT_FIELDS = ["id", "s_m", "d_m", "x_m", "y_m", "d_right", "d_left", "psi_rad", "kappa_radpm", "vx_mps", "ax_mps2"]
OBS_FIELDS = ["id", "s_start", "s_end", "d_right", "d_left", "s_center", "d_center", "size", "vs", "vd"]
Wpnt = msg_class("Wpnt", **{f: 0.0 for f in WPNT_FIELDS})
Obstacle = msg_class("Obstacle", is_static=False, is_visible=True, **{f: 0.0 for f in OBS_FIELDS})
WpntArray = msg_class("WpntArray", wpnts=[])
ObstacleArray = msg_class("ObstacleArray", obstacles=[])
OTWpntArray = msg_class("OTWpntArray", wpnts=[], ot_side="", ot_line="", side_switch=False, last_switch_time=0.0)
BehaviorStrategy = msg_class("BehaviorStrategy", overtaking_targets=[], local_wpnts=[])
PredictionArray = msg_class("PredictionArray", id=0, predictions=[])
OpponentTrajectory = msg_class("OpponentTrajectory", oppwpnts=[])


class Clock:
    now_s = 0.0

    def now(self):
        t = Clock.now_s
        return types.SimpleNamespace(to_msg=lambda: t, nanoseconds=int(round(t * 1e9)))


class Publisher:
    def __init__(self):
        self.last = None

    def publish(self, msg):
        self.last = msg


class Node:
    feed = {}  # topic -> message, delivered by rclpy.spin_once while a node waits in __init__

    def __init__(self, name):
        self.subs, self.pubs, self.params = {}, {}, {}
        self.on_set = None

    def declare_parameters(self, namespace, parameters):
        for name, default in parameters:
            self.declare_parameter(name, default)

    def declare_parameter(self, name, default, descriptor=None):
        value = self._overrides.get(name, default) if hasattr(self, "_overrides") else default
        param = types.SimpleNamespace(name=name, value=value)
        param.get_parameter_value = lambda p=param: types.SimpleNamespace(
            bool_value=p.value, double_value=p.value, integer_value=p.value, string_value=p.value)
        self.params[name] = param
        return param

    def get_parameter(self, name):
        return self.params[name]

    def get_parameters(self, names):
        return [self.params[n] for n in names]

    def add_on_set_parameters_callback(self, cb):
        self.on_set = cb

    def create_subscription(self, _type, topic, cb, _qos):
        self.subs.setdefault(topic, []).append(cb)

    def create_publisher(self, _type, topic, _qos):
        return self.pubs.setdefault(topic, Publisher())

    def create_timer(self, _period, _cb):
        return None

    def get_clock(self):
        return Clock()

    def get_logger(self):
        return types.SimpleNamespace(info=lambda *a, **k: None, warn=lambda *a, **k: None)

    def destroy_node(self):
        pass

    def deliver(self, topic, msg):
        for cb in self.subs.get(topic, []):
            cb(msg)


def spin_once(node):
    for topic, msg in Node.feed.items():
        node.deliver(topic, msg)


def install_stubs():
    def module(name, **attrs):
        m = types.ModuleType(name)
        m.__dict__.update(attrs)
        sys.modules[name] = m
        return m
    any_cls = lambda name: type(name, (Msg,), {})
    module("rclpy", spin_once=spin_once, init=lambda **k: None, ok=lambda: True, spin=lambda n: None,
           shutdown=lambda: None,
           duration=types.SimpleNamespace(Duration=lambda seconds=0: types.SimpleNamespace(to_msg=lambda: seconds)))
    module("rclpy.node", Node=Node)
    module("rclpy.parameter", Parameter=any_cls("Parameter"))
    module("rclpy.qos", QoSProfile=any_cls("QoSProfile"), DurabilityPolicy=Msg(TRANSIENT_LOCAL=1),
           HistoryPolicy=Msg(KEEP_LAST=1), QoSDurabilityPolicy=Msg(TRANSIENT_LOCAL=1),
           QoSReliabilityPolicy=Msg(RELIABLE=1))
    module("rcl_interfaces")
    module("rcl_interfaces.msg", FloatingPointRange=any_cls("F"), IntegerRange=any_cls("I"),
           ParameterDescriptor=any_cls("D"), ParameterType=Msg(PARAMETER_DOUBLE=3, PARAMETER_INTEGER=2, PARAMETER_BOOL=1),
           SetParametersResult=any_cls("R"))
    for pkg, names in {"nav_msgs": ["Odometry", "OccupancyGrid"],
                       "std_msgs": ["Float32", "Bool", "String", "Header", "Float32MultiArray"],
                       "geometry_msgs": ["PoseStamped", "Point"],
                       "visualization_msgs": ["Marker", "MarkerArray"],
                       "sensor_msgs": ["LaserScan"]}.items():
        module(pkg)
        module(pkg + ".msg", **{n: any_cls(n) for n in names})
    sys.modules["visualization_msgs.msg"].MarkerArray = msg_class("MarkerArray", markers=[])
    sys.modules["visualization_msgs.msg"].Marker = msg_class("Marker", points=[])
    module("f110_msgs")
    module("f110_msgs.msg", Wpnt=Wpnt, WpntArray=WpntArray, Obstacle=Obstacle, ObstacleArray=ObstacleArray,
           OTWpntArray=OTWpntArray, BehaviorStrategy=BehaviorStrategy, PredictionArray=PredictionArray,
           OpponentTrajectory=OpponentTrajectory, OppWpnt=any_cls("OppWpnt"))
    sys.path[:0] = [
        os.path.join(URS, "race_utils/f110_utils/libs/frenet_conversion"),
        os.path.join(URS, "race_utils/f110_utils/libs/grid_filter"),
        os.path.join(HERE, "vendor"),
        os.path.join(URS, "planner/spliner"),
        os.path.join(URS, "planner/recovery_spliner"),
        os.path.join(URS, "planner/spliner_planner"),
        os.path.join(CAC, "planner/planner"),
    ]


install_stubs()

from frenet_conversion.frenet_converter import FrenetConverter  # noqa: E402
from grid_filter.grid_filter import GridFilter  # noqa: E402
from ccma import CCMA  # noqa: E402
if not hasattr(np, "row_stack"):
    np.row_stack = np.vstack
import cv2  # noqa: E402
import yaml  # noqa: E402
import scipy  # noqa: E402
from scipy.interpolate import BPoly, CubicSpline, InterpolatedUnivariateSpline, PchipInterpolator  # noqa: E402
from scipy.signal import savgol_filter  # noqa: E402
import trajectory_planning_helpers as tph  # noqa: E402
import transforms3d  # noqa: E402

import spliner.spliner_node as spliner_mod  # noqa: E402
import spliner.static_avoidance_node as static_mod  # noqa: E402
import spliner.start_spline_node as start_v1_mod  # noqa: E402
import spliner.start_spline_node_v2 as start_v2_mod  # noqa: E402
import recovery_spliner.recovery_spliner_node as recovery_mod  # noqa: E402
import spliner_planner.dynamic_avoidance_node as dynamic_mod  # noqa: E402
import spliner_planner.update_waypoints as update_mod  # noqa: E402
import local_planning as local_mod  # noqa: E402


# ----------------------------------------------------------------------------- map data
RAW = json.load(open(os.path.join(MAP_DIR, "global_waypoints.json")))["global_traj_wpnts_iqp"]["wpnts"]
XS = np.array([w["x_m"] for w in RAW])
YS = np.array([w["y_m"] for w in RAW])
CONV = FrenetConverter(XS, YS)
MAX_S = RAW[-1]["s_m"]


def wpnt_msgs(scale=1.0):
    return [Wpnt(**{**w, "vx_mps": w["vx_mps"] * scale}) for w in RAW]


def occupancy_grid():
    """nav2 map_server conversion for f.yaml (trinary, negate 0): row 0 is the image's bottom row."""
    cfg = yaml.safe_load(open(os.path.join(MAP_DIR, "f.yaml")))
    img = cv2.imread(os.path.join(MAP_DIR, cfg["image"]), cv2.IMREAD_GRAYSCALE)
    occ = (255.0 - img) / 255.0
    data = np.full(img.shape, -1, dtype=np.int8)
    data[occ > cfg["occupied_thresh"]] = 100
    data[occ < cfg["free_thresh"]] = 0
    data = np.flipud(data)
    info = Msg(resolution=cfg["resolution"], width=img.shape[1], height=img.shape[0],
               origin=Msg(position=Msg(x=cfg["origin"][0], y=cfg["origin"][1])))
    return Msg(info=info, data=data.flatten().tolist())


MAP_MSG = occupancy_grid()


def clean(v):
    """JSON has no NaN or infinity: encode them as strings that the Rust test decodes."""
    if isinstance(v, (float, np.floating)):
        f = float(v)
        if math.isnan(f):
            return "nan"
        if math.isinf(f):
            return "inf" if f > 0 else "-inf"
        return f
    if isinstance(v, (bool, np.bool_)):
        return bool(v)
    if isinstance(v, (int, np.integer)):
        return int(v)
    if isinstance(v, dict):
        return {k: clean(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [clean(x) for x in v]
    if isinstance(v, np.ndarray):
        return clean(v.tolist())
    return v


def path_arrays(wpnts):
    return {f: [float(getattr(w, f)) for w in wpnts] for f in ["id", "x_m", "y_m", "s_m", "d_m", "vx_mps", "psi_rad", "kappa_radpm"]}


def ego(s, d, yaw_err=0.0, vs=3.0):
    """A car at Frenet (s, d) on the real raceline, using the original converter."""
    xy = CONV.get_cartesian(np.array([s]), np.array([d]))
    dx, dy = CONV.get_derivative(np.array([s]))
    return {"s": s, "d": d, "vs": vs, "x": float(xy[0, 0]), "y": float(xy[1, 0]),
            "yaw": float(math.atan2(dy[0], dx[0]) + yaw_err)}


def obstacle(s, d=0.0, size=0.4, length=0.4, vs=0.0, vd=0.0, is_static=True, oid=1):
    return {"id": oid, "s_start": (s - length / 2) % MAX_S, "s_end": (s + length / 2) % MAX_S, "s_center": s % MAX_S,
            "d_center": d, "d_left": d + size / 2, "d_right": d - size / 2, "size": size, "vs": vs, "vd": vd,
            "is_static": is_static}


def obs_msg(o):
    return Obstacle(**o)


def set_state(node, st):
    odom_f = Msg(pose=Msg(pose=Msg(position=Msg(x=st["s"], y=st["d"]))), twist=Msg(twist=Msg(linear=Msg(x=st["vs"]))))
    a = st["yaw"] / 2
    odom = Msg(pose=Msg(pose=Msg(position=Msg(x=st["x"], y=st["y"]),
                                 orientation=Msg(w=math.cos(a), x=0.0, y=0.0, z=math.sin(a)))),
               twist=Msg(twist=Msg(linear=Msg(x=st["vs"]))))
    node.deliver("/car_state/odom_frenet", odom_f)
    node.deliver("/car_state/odom", odom)


def initial_feed(st):
    a = st["yaw"] / 2
    feed = {
        "/car_state/odom_frenet": Msg(pose=Msg(pose=Msg(position=Msg(x=st["s"], y=st["d"]))),
                                      twist=Msg(twist=Msg(linear=Msg(x=st["vs"])))),
        "/car_state/odom": Msg(pose=Msg(pose=Msg(position=Msg(x=st["x"], y=st["y"]),
                                                 orientation=Msg(w=math.cos(a), x=0.0, y=0.0, z=math.sin(a)))),
                               twist=Msg(twist=Msg(linear=Msg(x=st["vs"])))),
        "/global_waypoints": WpntArray(wpnts=wpnt_msgs()),
        "/global_waypoints_scaled": WpntArray(wpnts=wpnt_msgs(SCALE)),
        "/behavior_strategy": BehaviorStrategy(),
    }
    return feed


def make_node(cls, st, with_map=True, overrides=None):
    Clock.now_s = 0.0
    Node.feed = initial_feed(st)
    if overrides is not None:
        cls = type(cls.__name__, (cls,), {"_overrides": overrides})
    node = cls()
    if with_map:
        node.deliver("/map", MAP_MSG)
    return node


def apply_params(node, params):
    for name, value in params.items():
        node.params[name].value = value
    node.on_set([types.SimpleNamespace(name=n, value=v) for n, v in params.items()])


def run_events(node, events, step_fn):
    """Runs an event log on a node; returns it with `expect` filled in on each step."""
    recorded = []
    for ev in events:
        ev = dict(ev)
        kind = ev["type"]
        if kind == "state":
            set_state(node, ev["state"])
        elif kind == "params":
            apply_params(node, ev["params"])
        elif kind == "obstacles":
            node.deliver("/tracking/obstacles", ObstacleArray(obstacles=[obs_msg(o) for o in ev["obstacles"]]))
        elif kind == "behavior":
            node.deliver("/behavior_strategy", BehaviorStrategy(overtaking_targets=[obs_msg(o) for o in ev["obstacles"]]))
        elif kind == "click":
            a = ev["yaw"] / 2
            node.deliver("/move_base_simple/goal", Msg(pose=Msg(position=Msg(x=ev["x"], y=ev["y"]),
                                                                orientation=Msg(w=math.cos(a), x=0.0, y=0.0, z=math.sin(a)))))
        elif kind == "clear_clicks":
            node.deliver("/save_start_traj", Msg(data=True))
        elif kind == "ot_wpnts":
            Clock.now_s = ev["now"]
            node.deliver("/planner/avoidance/otwpnts",
                         OTWpntArray(wpnts=[Wpnt(**dict(zip(["x_m", "y_m", "s_m", "d_m"], p))) for p in ev["points"]]))
        elif kind == "ot_section":
            node.deliver("/ot_section_check", Msg(data=ev["value"]))
        elif kind == "updated":
            node.deliver("/global_waypoints_updated", WpntArray(wpnts=wpnt_msgs(SCALE)))
        elif kind == "prediction":
            node.deliver("/opponent_prediction/obstacles", ObstacleArray(obstacles=[obs_msg(o) for o in ev["obstacles"]]))
            node.deliver("/opponent_prediction/obstacles_pred", PredictionArray(id=ev["id"]))
        elif kind == "step":
            Clock.now_s = ev["now"]
            try:
                ev["expect"] = clean(step_fn(node))
            except Exception as e:  # the node would die here
                ev["expect"] = {"error": type(e).__name__, "message": str(e)[:200]}
                recorded.append(ev)
                return recorded
        else:
            raise ValueError(kind)
        recorded.append(ev)
    return recorded


# ----------------------------------------------------------------------- per-node recording
def step_otw(topic):
    def fn(node):
        node.pubs[topic].last = None
        node.loop()
        m = node.pubs[topic].last
        out = {"wpnts": path_arrays(m.wpnts), "ot_side": m.ot_side, "ot_line": m.ot_line, "side_switch": m.side_switch,
               "last_switch_time": m.last_switch_time}
        stamp = m.__dict__.get("header")
        out["stamp"] = stamp.__dict__.get("stamp", 0.0) if stamp is not None else 0.0
        return out
    return fn


def step_spliner(node):
    out = step_otw("/planner/avoidance/otwpnts")(node)
    out["node_last_side"] = node.last_ot_side
    out["node_last_switch"] = node.last_switch_time
    out["held_s_center"] = [float(o.s_center) for o in node.obs.obstacles]
    return out


def step_recovery(node):
    node.loop()
    return {"recovery": path_arrays(node.pubs["/planner/recovery/wpnts"].last.wpnts),
            "blended": path_arrays(node.pubs["/planner/ot_blended_recovery/wpnts"].last.wpnts)}


def step_dynamic(node):
    node.pubs["/planner/avoidance/otwpnts"].last = None
    node.pubs["/planner/avoidance/merger"].last = None
    node.loop()
    ot = node.pubs["/planner/avoidance/otwpnts"].last
    merger = node.pubs["/planner/avoidance/merger"].last
    return {"evasion": path_arrays(ot.wpnts) if ot is not None else None,
            "merger": [float(v) for v in merger.data] if merger is not None else None,
            "last_ot_side": node.last_ot_side, "min_radius": float(node.min_radius), "max_kappa": float(node.max_kappa)}


class DynamicNoWait(dynamic_mod.DynamicAvoidanceNode):
    """The original's wait_for_messages raises once /global_waypoints_scaled arrives, because
    `None in [ndarray, ...]` evaluates `None == ndarray` as a truth value. See
    dynamic_wait_raises(). Everything else in this class is the original, so skip only that wait."""

    def wait_for_messages(self):
        spin_once(self)


def dynamic_wait_raises():
    Node.feed = initial_feed(ego(10, 0))
    try:
        dynamic_mod.DynamicAvoidanceNode()
        return None
    except Exception as e:
        return f"{type(e).__name__}: {e}"


def seeded_cases(rng, n, static):
    """Random obstacles over the lap, on both sides, some close to the finish line."""
    out = []
    for i in range(n):
        s = float(rng.uniform(0, MAX_S))
        gap = float(rng.uniform(0.6, 12.0))
        d_obs = float(rng.uniform(-1.0, 1.0))
        size = float(rng.uniform(0.2, 0.7))
        vs = 0.0 if static else float(rng.uniform(0.3, 4.0))
        vd = 0.0 if static else float(rng.uniform(-0.4, 0.4))
        out.append((f"random_{i:02d}", ego(s, float(rng.uniform(-0.2, 0.2)), float(rng.uniform(-0.3, 0.3)), float(rng.uniform(0.5, 7.0))),
                    obstacle(s + gap, d_obs, size=size, length=float(rng.uniform(0.2, 0.7)), vs=vs, vd=vd, is_static=static)))
    return out


# Obstacles around the finish line: (s, d, gap from car, vs).
WRAP_SCAN = [(o_s, o_d, gap, v) for o_s in [75.5, 76.5, 77.3, 0.2, 1.0, 2.5] for o_d in [-0.6, -0.2, 0.2, 0.6]
             for gap, v in [(2.5, 0.0), (5.0, 0.0), (4.0, 2.0)]]


def spliner_cases():
    cases = []
    def add(name, st, obstacles, extra=None, ticks=1, params=None):
        ev = []
        if params:
            ev.append({"type": "params", "params": params})
        ev.append({"type": "obstacles", "obstacles": obstacles})
        ev += [{"type": "step", "now": 0.05 * (i + 1)} for i in range(ticks)]
        cases.append({"name": name, "state": st, "events": ev + (extra or [])})
    add("none", ego(10, 0), [])
    for name, s, d in [("static_left", 15.0, 0.3), ("static_right", 15.0, -0.3), ("static_center", 15.0, 0.0),
                       ("static_left_b", 40.0, 0.25), ("static_right_b", 40.0, -0.25), ("static_far_off_line", 15.0, 1.5),
                       ("static_beyond_lookahead", 40.0, 0.0)]:
        add(name, ego(s - 5 if "beyond" not in name else 10.0, 0), [obstacle(s, d)])
    # Moving: the same message is reused across ticks, so the original re-propagates it.
    add("moving_left", ego(20, 0), [obstacle(26, 0.25, vs=3.0, vd=0.1, is_static=False)], ticks=5)
    add("moving_right", ego(20, 0), [obstacle(26, -0.25, vs=3.0, vd=-0.1, is_static=False)], ticks=5)
    # Finish-line wrap.
    add("wrap_car_before_obs_after", ego(75.0, 0), [obstacle(1.0, 0.2)])
    add("wrap_obs_straddles", ego(74.0, 0), [obstacle(MAX_S - 0.05, -0.2, length=0.6)])
    add("wrap_moving", ego(76.0, 0), [obstacle(MAX_S - 1, 0.1, vs=4.0, is_static=False)], ticks=4)
    # Infeasible or refused.
    add("narrow_side_wall_abort", ego(72.0, 0), [obstacle(0.5, 0.45, size=0.6)])
    add("side_switch_refused", ego(15, 0.4), [obstacle(20, 0.1)])
    add("two_obstacles_closest_wins", ego(30, 0), [obstacle(38, 0.2, oid=1), obstacle(34, -0.2, oid=2)])
    add("param_reversed_pre_apex_raises", ego(15, 0), [obstacle(20, 0.1)], params={"pre_apex_dist1": 6.0, "pre_apex_dist2": 7.0})
    add("param_rounding", ego(15, 0), [obstacle(20, 0.1)], params={"evasion_dist": 0.62, "post_apex_dist0": 3.3, "fixed_pred_time": 0.123})
    add("param_rounding_ties", ego(15, 0), [obstacle(21, -0.1)], params={"evasion_dist": 0.625, "post_apex_dist0": 3.25, "fixed_pred_time": 0.125})
    # Sequential sets: dyn_param_cb builds on stored derived values, not on what was requested.
    cases.append({"name": "param_sequence_uses_stored_values", "state": ego(15, 0), "events": [
        {"type": "params", "params": {"pre_apex_dist1": 6.0}}, {"type": "params", "params": {"pre_apex_dist0": 6.0}},
        {"type": "params", "params": {"pre_apex_dist1": 5.0, "pre_apex_dist2": 3.0, "evasion_dist": 0.62}},
        {"type": "obstacles", "obstacles": [obstacle(21, -0.1)]}, {"type": "step", "now": 0.05}]})
    add("nan_obstacle", ego(15, 0), [obstacle(20, 0.1) | {"s_end": float("nan"), "s_center": float("nan")}])
    for o_s, o_d, gap, v in WRAP_SCAN:
        add(f"wrapscan_{o_s}_{o_d}_{gap}_{v}", ego((o_s - gap) % MAX_S, 0.0), [obstacle(o_s, o_d, vs=v, is_static=v == 0.0)], ticks=2)
    rng = np.random.default_rng(101)
    for name, st, o in seeded_cases(rng, 25, True) + seeded_cases(rng, 25, False):
        add(name, st, [o], ticks=2)
    for c in cases:
        node = make_node(spliner_mod.ObstacleSpliner, c["state"])
        c["events"] = run_events(node, c["events"], step_spliner)
        c["params_derived"] = {"spline_params": [node.pre_apex_0, node.pre_apex_1, node.pre_apex_2, 0.0, node.post_apex_0,
                                                 node.post_apex_1, node.post_apex_2], "evasion_dist": node.evasion_dist,
                               "fixed_pred_time": node.fixed_pred_time}
    return clean(cases)


def static_cases():
    cases = []
    def add(name, st, obstacles, ticks=1, params=None, with_map=True):
        ev = []
        if params:
            ev.append({"type": "params", "params": params})
        ev.append({"type": "behavior", "obstacles": obstacles})
        ev += [{"type": "step", "now": 0.05 * (i + 1)} for i in range(ticks)]
        cases.append({"name": name, "state": st, "events": ev, "with_map": with_map})
    add("no_obstacle", ego(10, 0), [])
    for side, d in [("left", 0.35), ("right", -0.35), ("center", 0.0)]:
        add(f"static_{side}_near", ego(12, 0), [obstacle(15, d)])
        add(f"static_{side}_mid", ego(30, 0), [obstacle(36, d)])
        add(f"static_{side}_far", ego(45, 0.1, 0.1), [obstacle(57, d)])
    add("moving_ignored", ego(12, 0), [obstacle(15, 0.1, vs=2.0, is_static=False)])
    add("too_close", ego(14.8, 0), [obstacle(15, 0.1)])
    add("behind", ego(30, 0), [obstacle(15, 0.1)])
    add("wrap_car_before_line", ego(76.0, 0), [obstacle(2.0, 0.2)])
    add("wrap_car_before_line_right", ego(75.0, 0), [obstacle(1.0, -0.2)])
    add("wrap_post_points_cross", ego(72.0, 0), [obstacle(76.5, 0.2)])
    add("wrap_obs_on_last_wpnt", ego(74.0, 0), [obstacle(MAX_S - 0.01, -0.1)])
    add("infeasible_big_obstacle", ego(10, 0), [obstacle(14, 0.0, size=3.0)])
    add("infeasible_huge_kernel", ego(12, 0), [obstacle(15, 0.2)], params={"kernel_size": 20})
    add("no_map_all_rejected", ego(12, 0), [obstacle(15, 0.2)], with_map=False)
    add("param_rounding", ego(12, 0), [obstacle(15, 0.2)], params={"evasion_dist": 0.62, "spline_scale": 1.3, "post_min_dist": 2.2, "post_sampling_dist": 1.0})
    add("car_on_apex_short", ego(14.4, 0.3), [obstacle(15, 0.1)])
    add("nan_obstacle", ego(12, 0), [obstacle(15, 0.1) | {"s_center": float("nan")}])
    for o_s, o_d, gap, v in WRAP_SCAN:
        if v == 0.0:
            add(f"wrapscan_{o_s}_{o_d}_{gap}", ego((o_s - gap) % MAX_S, 0.0), [obstacle(o_s, o_d)])
    rng = np.random.default_rng(202)
    for name, st, o in seeded_cases(rng, 40, True):
        add(name, st, [o])
    for c in cases:
        node = make_node(static_mod.ObstacleSpliner, c["state"], with_map=c["with_map"])
        c["events"] = run_events(node, c["events"], step_otw("/planner/avoidance/otwpnts"))
    return clean(cases)


def start_cases():
    cases = []
    for name, st in [("line", ego(5, 0)), ("off_line", ego(30, 0.3, 0.2)), ("wrap", ego(77.2, 0.0)), ("behind_wall", ego(30, 2.5))]:
        cases.append({"name": "v1_" + name, "version": 1, "state": st, "params": {}, "events": [{"type": "step", "now": 0.05}]})
    cases.append({"name": "v1_far_target", "version": 1, "state": ego(5, 0), "params": {"start_target_m": 6.5},
                  "events": [{"type": "step", "now": 0.05}]})
    def click(s, d=0.0, yaw_err=0.0):
        e = ego(s, d, yaw_err)
        return {"type": "click", "x": e["x"], "y": e["y"], "yaw": e["yaw"]}
    st = ego(5, 0.1)
    cases.append({"name": "v2_no_clicks", "version": 2, "state": st, "params": {}, "events": [{"type": "step", "now": 0.05}]})
    cases.append({"name": "v2_one_click", "version": 2, "state": st, "params": {}, "events": [click(9), {"type": "step", "now": 0.05}]})
    cases.append({"name": "v2_three_clicks", "version": 2, "state": st, "params": {},
                  "events": [click(7, 0.2, 0.1), click(9, 0.1), click(12, 0.0), {"type": "step", "now": 0.05},
                             {"type": "clear_clicks"}, {"type": "step", "now": 0.1}]})
    cases.append({"name": "v2_wrap_clicks", "version": 2, "state": ego(75, 0), "params": {},
                  "events": [click(76.5, 0.1), click(1.0), {"type": "step", "now": 0.05}]})
    cases.append({"name": "v2_click_equal_car_raises", "version": 2, "state": st, "params": {},
                  "events": [{"type": "click", "x": st["x"], "y": st["y"], "yaw": st["yaw"]}, click(9), {"type": "step", "now": 0.05}]})
    repeated = click(9)
    cases.append({"name": "v2_repeated_click_zero_interval", "version": 2, "state": st, "params": {},
                  "events": [repeated, repeated, click(12), {"type": "step", "now": 0.05}]})
    cases.append({"name": "v2_repeated_last_click", "version": 2, "state": st, "params": {},
                  "events": [click(9.0), click(9.0), {"type": "step", "now": 0.05}]})
    cases.append({"name": "v2_click_off_map", "version": 2, "state": st, "params": {},
                  "events": [{"type": "click", "x": 30.0, "y": 30.0, "yaw": 0.0}, click(9), {"type": "step", "now": 0.05}]})
    for c in cases:
        mod = start_v1_mod if c["version"] == 1 else start_v2_mod
        node = make_node(mod.ObstacleSpliner, c["state"], overrides=c["params"])
        c["events"] = run_events(node, c["events"], step_otw("/planner/start_wpnts"))
    return clean(cases)


def ot_points_along(s, d, n=60):
    pts = []
    for i in range(n):
        si = (s + i * 0.1) % MAX_S
        e = ego(si, d)
        pts.append([e["x"], e["y"], si, d])
    return pts


def recovery_cases():
    cases = []
    def add(name, st, events=None):
        cases.append({"name": name, "state": st, "events": (events or []) + [{"type": "step", "now": 0.025}]})
    add("on_line", ego(10, 0))
    add("param_smooth_len", ego(20, 0.3, 0.4), [{"type": "params", "params": {"smooth_len": 2.5}}])
    add("param_scale_lookahead", ego(20, 0.3, 0.2), [{"type": "params", "params": {"spline_scale": 1.3, "min_candidates_lookahead_n": 40, "num_kappas": 30, "kernel_size": 3}}])
    add("param_big_kernel", ego(20, 0.3), [{"type": "params", "params": {"kernel_size": 20}}])
    rng_p = np.random.default_rng(304)
    for i in range(30):
        add(f"param_smooth_len_{i:02d}", ego(float(rng_p.uniform(0, MAX_S)), float(rng_p.uniform(-0.4, 0.4)), float(rng_p.uniform(-1.2, 1.2))),
            [{"type": "params", "params": {"smooth_len": 3.0}}])
    add("off_left", ego(20, 0.4, -0.2))
    add("off_right", ego(20, -0.4, 0.2))
    add("heading_away", ego(35, 0.3, 0.9))
    add("near_finish_line", ego(76.5, 0.2, 0.1))
    add("just_past_line", ego(0.3, -0.2))
    add("past_last_inflection", ego(77.3, 0.0))
    add("outside_map", ego(30, 3.5))
    ot = ot_points_along(20, 0.3)
    add("blended_fresh", ego(20.2, 0.3), [{"type": "ot_wpnts", "now": 0.0, "points": ot}])
    add("blended_short_ot", ego(20.2, 0.3), [{"type": "ot_wpnts", "now": 0.0, "points": ot[:5]}])
    add("blended_end_of_path", ego(25.8, 0.3), [{"type": "ot_wpnts", "now": 0.0, "points": ot}])
    add("blended_wrap", ego(77.0, 0.2), [{"type": "ot_wpnts", "now": 0.0, "points": ot_points_along(76.8, 0.2)}])
    cases.append({"name": "blended_goes_stale", "state": ego(20.2, 0.3),
                  "events": [{"type": "ot_wpnts", "now": 0.0, "points": ot}, {"type": "step", "now": 0.4},
                             {"type": "step", "now": 0.6}]})
    cases.append({"name": "blended_empty_keeps_old", "state": ego(20.2, 0.3),
                  "events": [{"type": "ot_wpnts", "now": 0.0, "points": ot}, {"type": "ot_wpnts", "now": 0.1, "points": []},
                             {"type": "step", "now": 0.2}]})
    rng = np.random.default_rng(303)
    for i in range(30):
        add(f"random_{i:02d}", ego(float(rng.uniform(0, MAX_S)), float(rng.uniform(-0.5, 0.5)), float(rng.uniform(-0.6, 0.6))))
    for c in cases:
        node = make_node(recovery_mod.ObstacleSpliner, c["state"])
        c["events"] = run_events(node, c["events"], step_recovery)
    return clean(cases)


def dynamic_cases():
    cases = []
    def add(name, st, obstacles, updated=True, section=True, extra=None, ticks=1):
        ev = [{"type": "ot_section", "value": section}, {"type": "obstacles", "obstacles": obstacles}]
        if updated:
            ev.append({"type": "updated"})
        ev += extra or []
        ev += [{"type": "step", "now": 0.05 * (i + 1)} for i in range(ticks)]
        cases.append({"name": name, "state": st, "events": ev})
    mv = dict(vs=2.0, is_static=False)
    add("no_obstacles", ego(10, 0), [])
    add("section_off", ego(10, 0), [obstacle(14, 0.2, **mv)], section=False)
    add("static_dropped", ego(10, 0), [obstacle(14, 0.2)])
    for s in [12.0, 25.0, 33.0, 41.0, 50.0, 62.0, 70.0]:
        for side, d in [("left", 0.5), ("right", -0.5), ("center", 0.0)]:
            add(f"moving_{side}_s{int(s)}", ego(s - 5, 0.0), [obstacle(s, d, **mv)])
    add("wide_right_gap", ego(10, 0), [obstacle(14, -1.0, size=0.6, **mv)])
    add("wide_left_gap", ego(20, 0), [obstacle(24, 0.9, size=0.6, **mv)])
    add("wrap_car_before_obs_after", ego(75, 0), [obstacle(1.0, 0.3, **mv)])
    add("wrap_obs_before_line", ego(72, 0), [obstacle(76.0, 0.3, **mv)])
    add("wrap_obs_straddles", ego(74, 0), [obstacle(MAX_S - 0.05, 0.3, length=0.6, **mv)])
    add("missing_updated_raises", ego(10, 0), [obstacle(14, 0.2, **mv)], updated=False)
    add("two_obstacles", ego(30, 0), [obstacle(33, 0.4, oid=1, **mv), obstacle(36, -0.5, oid=2, **mv)])
    add("off_map_car", ego(30, 3.5), [obstacle(33, 3.2, **mv)])
    add("short_length_zero", ego(13.9, 0), [obstacle(14, 0.2, length=0.0, **mv)])
    pred = [obstacle(14 + 0.2 * i, 0.3, oid=7, **mv) for i in range(20)]
    add("prediction_replaces_obstacle", ego(10, 0), [obstacle(14, 0.2, oid=7, **mv)],
        extra=[{"type": "prediction", "id": 7, "obstacles": pred}])
    add("prediction_wrong_count", ego(10, 0), [obstacle(14, 0.2, oid=7, **mv)],
        extra=[{"type": "prediction", "id": 7, "obstacles": pred[:5]}])
    add("state_kept_across_ticks", ego(10, 0), [obstacle(14, 0.5, **mv)], ticks=3)
    for s_ in [12.0, 33.0, 57.0]:
        for d_ in [-0.5, 0.5]:
            add(f"param_tunables_{s_}_{d_}", ego(s_ - 5, 0.0), [obstacle(s_, d_, **mv)],
                extra=[{"type": "params", "params": {"evasion_dist": 0.6, "spline_bound_mindist": 0.1, "lookahead_dist": 20.0,
                                                     "back_to_raceline_after": 3.0, "obs_traj_tresh": 0.8}}])
    for o_s, o_d, gap, v in WRAP_SCAN:
        if v != 0.0:
            add(f"wrapscan_{o_s}_{o_d}_{gap}", ego((o_s - gap) % MAX_S, 0.0), [obstacle(o_s, o_d, vs=v, is_static=False)])
            add(f"wrapscan_{o_s}_{o_d}_near", ego((o_s - 1.5) % MAX_S, 0.0), [obstacle(o_s, o_d, vs=v, is_static=False)])
    # What the state machine would publish on this map: ot_sectors.yaml has ot_flag false on every
    # sector, so /ot_section_check stays false and the node never plans with the shipped file.
    sectors = yaml.safe_load(open(os.path.join(MAP_DIR, "ot_sectors.yaml")))["ot_sector_tuner"]["ros__parameters"]
    for i in range(sectors["n_sectors"]):
        sec = sectors[f"Overtaking_sector{i}"]
        s_mid = (sec["start"] + sec["end"]) / 2 * 0.1
        add(f"ot_sector{i}_shipped_flag", ego(s_mid - 5, 0.0), [obstacle(s_mid, 0.5, **mv)], section=bool(sec["ot_flag"]))
        add(f"ot_sector{i}_flag_forced_true", ego(s_mid - 5, 0.0), [obstacle(s_mid, 0.5, **mv)], section=True)
    rng = np.random.default_rng(404)
    for name, st, o in seeded_cases(rng, 40, False):
        add(name, st, [o])
    for c in cases:
        node = make_node(DynamicNoWait, c["state"])
        c["events"] = run_events(node, c["events"], step_dynamic)
    return clean({"cases": cases, "original_wait_for_messages_raises": dynamic_wait_raises()})


def update_cases():
    """Time comes from time.time() in the original, so the fixture patches the module's clock."""
    now = {"t": 100.0}
    update_mod.time = types.SimpleNamespace(time=lambda: now["t"])
    events = [("odom", 10.03, 3.3, 100.0), ("state", "GB_TRACK", 100.0), ("odom", 10.03, 3.3, 101.0),
              ("odom", 10.03, 3.3, 102.5), ("state", "TRAILING", 103.0), ("odom", 20.0, 2.0, 103.5),
              ("state", "GB_TRACK", 104.0), ("odom", 20.0, 2.0, 105.0), ("odom", 20.0, 2.5, 106.5),
              ("param", False, 1.0), ("odom", 30.0, 9.0, 109.0), ("param", True, 1.0), ("odom", 30.0, 2.0, 110.0),
              ("odom", 0.01, 4.0, 111.0), ("odom", MAX_S, 5.0, 112.0)]
    Node.feed = initial_feed(ego(5, 0))
    node = update_mod.UpdateWaypoints()
    out = []
    for ev in events:
        if ev[0] == "odom":
            now["t"] = ev[3]
            node.odom_cb(Msg(pose=Msg(pose=Msg(position=Msg(x=ev[1]))), twist=Msg(twist=Msg(linear=Msg(x=ev[2])))))
        elif ev[0] == "state":
            now["t"] = ev[2]
            node.state_machine_cb(Msg(data=ev[1]))
        else:
            apply_params(node, {"update_waypoints": ev[1], "speed_offset": ev[2]})
        node.loop()
        out.append({"event": list(ev), "vx": [float(w.vx_mps) for w in node.pubs["/global_waypoints_updated"].last.wpnts]})
    return clean({"events": out, "max_speed_scaled": float(node.max_speed_scaled), "scale": SCALE})


LOCAL_YAML = os.path.join(CAC, "stack_master/config/local_planning.yaml")


def local_cases():
    params = yaml.safe_load(open(LOCAL_YAML))["local_planning"]["ros__parameters"]
    numeric = {k: v for k, v in params.items() if "topic" not in k}
    cases = []
    def track(s, d, vx=0.0, vy=0.0):
        e = ego(s % MAX_S, d)
        return [e["x"], e["y"], vx, vy]
    def add(name, st, trk, overrides=None, ticks=None):
        cases.append({"name": name, "state": st, "track": trk, "overrides": overrides or {},
                      "ticks": ticks or [{"state": st, "track": trk}]})
    add("no_track", ego(10, 0.2), None)
    add("free_mode", ego(10, 0.2), track(14, 0), {"mode": "free"})
    add("trailing_mode", ego(10, 0.2), track(14, 0), {"mode": "trailing"})
    add("unknown_mode", ego(10, 0.2), None, {"mode": "bogus"})
    add("track_behind", ego(30, 0), track(25, 0))
    add("track_off_track", ego(30, 0), track(33, 3.5))
    add("dynamic_trails", ego(30, 0), track(34, 0, 2.0, 0.0))
    add("gap_too_small", ego(30, 0), track(31, 0))
    for s in [8.0, 18.0, 28.0, 38.0, 48.0, 58.0, 68.0]:
        for lab, d in [("left", 0.4), ("right", -0.4), ("center", 0.0)]:
            add(f"static_{lab}_s{int(s)}", ego(s, 0.05), track(s + 4, d))
    add("wrap_static", ego(75, 0), track(1.0, 0.1))
    add("wrap_static_right", ego(74.5, 0), track(0.5, -0.2))
    for o_s, o_d, gap, v in WRAP_SCAN:
        if v == 0.0:
            add(f"wrapscan_{o_s}_{o_d}_{gap}", ego((o_s - gap) % MAX_S, 0.0), track(o_s, o_d))
    add("infeasible_narrow", ego(30, 0), track(34, 0), {"d_safe": 3.5, "clamp_to_walls": False})
    add("no_clamp", ego(30, 0), track(34, 0.1), {"clamp_to_walls": False})
    # The commit holds until the car passes the rejoin point, then the node returns to free.
    trk = track(24, 0.1)
    add("commit_then_release", ego(20, 0), trk,
        ticks=[{"state": ego(20, 0), "track": trk}, {"state": ego(22, 0.3), "track": trk},
               {"state": ego(25, 0.3), "track": None}, {"state": ego(26.4, 0.1), "track": None},
               {"state": ego(27.5, 0.0), "track": None}])
    rng = np.random.default_rng(505)
    for i in range(30):
        s = float(rng.uniform(0, MAX_S))
        add(f"random_{i:02d}", ego(s, float(rng.uniform(-0.3, 0.3))),
            track(s + float(rng.uniform(1.0, 11.0)), float(rng.uniform(-0.7, 0.7)), float(rng.choice([0.0, 0.0, 1.0]))))
    for c in cases:
        node = make_node(local_mod.LocalPlanning, c["state"], overrides={**numeric, **c["overrides"]})
        node.deliver("/global_waypoints", WpntArray(wpnts=wpnt_msgs()))
        results = []
        for tick in c["ticks"]:
            st = tick["state"]
            a = st["yaw"] / 2
            node._odom_cb(Msg(pose=Msg(pose=Msg(position=Msg(x=st["x"], y=st["y"]),
                                                orientation=Msg(x=0.0, y=0.0, z=math.sin(a), w=math.cos(a)))),
                              twist=Msg(twist=Msg(linear=Msg(x=st["vs"])))))
            node.track = (np.array(tick["track"], dtype=float), np.eye(4), 0) if tick["track"] is not None else None
            captured = {}
            orig = node._publish_local_markers
            node._publish_local_markers = lambda out, mode, c_=captured: c_.update(mode=mode)
            scan = Msg(ranges=[1.0] * 20, angle_min=-1.0, angle_increment=0.1)
            try:
                node._scan_cb(scan)
            except Exception as e:
                results.append({"error": type(e).__name__, "message": str(e)[:200]})
                break
            finally:
                node._publish_local_markers = orig
            m = node.pubs["/local_waypoints"].last
            results.append({"used_mode": captured["mode"], "wpnts": path_arrays(m.wpnts),
                            "ego": [node.ego_s, node.ego_d], "committed": node._avoid_state["label"] if node._avoid_state else None,
                            "track_left": node.track is not None})
        c["results"] = results
    frenet_probe = []
    node = make_node(local_mod.LocalPlanning, ego(5, 0), overrides=numeric)
    node.deliver("/global_waypoints", WpntArray(wpnts=wpnt_msgs()))
    rng = np.random.default_rng(506)
    for _ in range(60):
        s, d = float(rng.uniform(0, MAX_S)), float(rng.uniform(-1.0, 1.0))
        cart = node.to_cartesian(s, d)
        frenet_probe.append({"s": s, "d": d, "x": cart[0], "y": cart[1], "frenet": list(node.to_frenet(cart[0] + 0.02, cart[1] - 0.01))})
    helpers = {"quat_yaw": [], "scan": []}
    rng = np.random.default_rng(507)
    for _ in range(10):
        q = rng.normal(size=4)
        q = q / np.linalg.norm(q)
        helpers["quat_yaw"].append({"q": q.tolist(), "local": local_mod.quaternion_to_yaw(q[1], q[2], q[3], q[0]),
                                    "t3d": float(transforms3d.euler.quat2euler(q.tolist())[2])})
    ranges = np.array([0.01, 0.05, 1.0, 10.0, 10.01, np.inf, np.nan, 3.0])
    x, y = local_mod.scan_to_xy(ranges, -0.5, 0.25)
    helpers["scan"] = {"ranges": ranges.tolist(), "x": x.tolist(), "y": y.tolist()}
    # Candidate costs and sampled candidate profiles, chosen or not.
    cand = []
    rng = np.random.default_rng(508)
    node = make_node(local_mod.LocalPlanning, ego(5, 0), overrides={**numeric, "mode": "free"})
    node.deliver("/global_waypoints", WpntArray(wpnts=wpnt_msgs()))
    for i in range(60):
        s0 = float(rng.uniform(0, MAX_S))
        d0 = float(rng.uniform(-0.3, 0.3))
        st = ego(s0, d0)
        gap = float(rng.uniform(2.0, 9.0))
        d_obs = float(rng.uniform(-0.6, 0.6))
        o = ego((s0 + gap) % MAX_S, d_obs)
        node.ego_s, node.ego_d = node.to_frenet(st["x"], st["y"])
        for lab, sign in [("left", 1.0), ("right", -1.0)]:
            cs = node._make_avoidance_state(node.ego_s + gap, sign * node.d_safe, lab, d_obs)
            s_seq, d_seq = node._sample_state_full(cs)
            cand.append({"x": st["x"], "y": st["y"], "gap": gap, "d_obs": d_obs, "ox": o["x"], "oy": o["y"], "sign": sign,
                         "cost": node._evaluate_state(cs, o["x"], o["y"]), "s_d": cs["s_d"], "s_seq": s_seq, "d_seq": d_seq})
    helpers["candidates"] = cand
    # A raceline whose closure gap is below the node's 1e-6 test but above scipy's 1e-15 check.
    node = make_node(local_mod.LocalPlanning, ego(5, 0), overrides=numeric)
    open_line = wpnt_msgs()
    open_line[-1].x_m += 1e-9
    try:
        node._build_frenet_spline(open_line)
        helpers["gap_1e-9"] = None
    except Exception as e:
        helpers["gap_1e-9"] = type(e).__name__
    return clean({"params": numeric, "cases": cases, "frenet_probe": frenet_probe, "helpers": helpers})


# --------------------------------------------------------------------------- interpolators
def interp_fixture():
    rng = np.random.default_rng(606)
    out = {"bpoly": [], "ius": [], "natural": [], "periodic": [], "pchip": [], "savgol": [], "tph": [], "ccma": [],
           "errors": {}, "versions": {"scipy": scipy.__version__, "numpy": np.__version__}}
    def grid(x):
        span = x[-1] - x[0]
        mids = (x[:-1] + x[1:]) / 2
        return np.concatenate([x, mids, rng.uniform(x[0], x[-1], 40), [x[0] - 0.5 * span, x[0] - 1e-9, x[-1] + 1e-9, x[-1] + 0.5 * span, x[0] - 3 * span, x[-1] + 3 * span]])
    def knots(n, spread=0.3):
        return np.cumsum(rng.uniform(spread, 1.5, n)) - 2.0
    for n in [2, 3, 4, 5, 8, 20]:
        for _ in range(3):
            x = knots(n)
            yi = np.column_stack([rng.normal(size=n), rng.normal(size=n)])
            q = grid(x)
            out["bpoly"].append({"x": x, "yi": yi, "q": q, "v": BPoly.from_derivatives(x, yi.tolist())(q)})
    x = np.array([0.0, 1.0, 1.0, 2.0])
    yi = np.array([[0.0, 1.0], [1.0, 0.0], [2.0, 0.0], [3.0, 1.0]])
    q = np.array([-0.5, 0.0, 0.5, 1.0, 1.5, 2.0, 2.5])
    out["bpoly"].append({"x": x, "yi": yi, "q": q, "v": BPoly.from_derivatives(x, yi.tolist())(q)})
    x = np.array([0.0, 1.0, 2.0, 2.0])
    out["bpoly"].append({"x": x, "yi": yi, "q": q, "v": BPoly.from_derivatives(x, yi.tolist())(q)})
    for n in [4, 5, 7, 8, 20, 60]:
        for _ in range(3):
            x = knots(n)
            y = rng.normal(size=n)
            q = grid(x)
            out["ius"].append({"x": x, "y": y, "q": q, "v": InterpolatedUnivariateSpline(x, y)(q)})
    for n in [2, 3, 4, 5, 8, 20]:
        for _ in range(3):
            x = knots(n)
            y = rng.normal(size=n)
            q = grid(x)
            cs = CubicSpline(x, y, bc_type="natural")
            out["natural"].append({"x": x, "y": y, "q": q, "v": cs(q), "d1": cs(q, 1), "d2": cs(q, 2)})
    for n in [2, 3, 4, 5, 6, 8, 20, 200]:
        for _ in range(3):
            x = knots(n)
            y = rng.normal(size=n)
            y[-1] = y[0]
            q = grid(x)
            cs = CubicSpline(x, y, bc_type="periodic")
            out["periodic"].append({"x": x, "y": y, "q": q, "v": cs(q), "d1": cs(q, 1), "d2": cs(q, 2)})
    for n in [2, 3, 4, 5, 8, 20]:
        for kind in ["random", "plateau", "monotone"]:
            x = knots(n)
            y = rng.normal(size=n)
            if kind == "plateau":
                y = np.round(y)
            elif kind == "monotone":
                y = np.cumsum(np.abs(y))
            q = grid(x)
            for extrap in [False, True]:
                p = PchipInterpolator(x, y, extrapolate=extrap)
                out["pchip"].append({"x": x, "y": y, "q": q, "extrapolate": extrap, "v": p(q), "d1": p(q, 1), "d2": p(q, 2)})
    for n in [51, 52, 53, 60, 102, 300]:
        v = np.cumsum(rng.normal(size=n)) * 0.1 + np.sin(np.arange(n) * 0.1)
        out["savgol"].append({"x": v, "y": savgol_filter(v, 51, 2)})
    for n in [2, 3, 4, 50]:
        p = np.cumsum(rng.normal(size=(n, 2)), axis=0) * 0.1
        psi, kappa = tph.calc_head_curv_num.calc_head_curv_num(path=p, el_lengths=0.1 * np.ones(n - 1), is_closed=False)
        out["tph"].append({"path": p, "psi": psi, "kappa": kappa})
    p = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 0.0], [0.0, 0.0], [0.0, 0.0]])
    psi, kappa = tph.calc_head_curv_num.calc_head_curv_num(path=p, el_lengths=0.1 * np.ones(4), is_closed=False)
    out["tph"].append({"path": p, "psi": psi, "kappa": kappa})
    ccma = CCMA(w_ma=10, w_cc=3)
    t = np.linspace(0, 6, 120)
    shapes = {"circle": np.column_stack([2 * np.cos(t), 2 * np.sin(t)]),
              "line": np.column_stack([t, 2 * t]),
              "noisy": np.cumsum(rng.normal(size=(150, 2)), axis=0) * 0.05,
              "tight": np.column_stack([0.2 * np.cos(4 * t), 0.2 * np.sin(4 * t)]),
              "short3": np.array([[0.0, 0.0], [0.1, 0.05], [0.2, 0.0]]),
              "repeats": np.array([[0.0, 0.0]] * 5 + [[0.1 * i, 0.0] for i in range(10)])}
    for name, pts in shapes.items():
        out["ccma"].append({"name": name, "points": pts, "filtered": ccma.filter(pts)})
    # Grid filter: every eroded cell, as an FNV-1a hash over rows, plus the free-cell count.
    grid_rows = []
    for k in [1, 2, 3, 4, 5, 8, 20]:
        f = GridFilter()
        f.set_erosion_kernel_size(k)
        f.map_callback(MAP_MSG)
        e = f.eroded_image
        h = 0xcbf29ce484222325
        for b in e.tobytes():
            h = ((h ^ b) * 0x100000001b3) & 0xffffffffffffffff
        pts = []
        for _ in range(200):
            x_, y_ = float(rng.uniform(-7, 27)), float(rng.uniform(-10, 24))
            pts.append([x_, y_, bool(f.is_point_inside(x_, y_))])
        grid_rows.append({"k": k, "fnv": format(h, "016x"), "free": int((e == 255).sum()), "points": pts})
    out["grid"] = {"kernels": grid_rows, "map_free": int((np.array(MAP_MSG.data) != 100).sum()),
                   "width": MAP_MSG.info.width, "height": MAP_MSG.info.height}
    # np.arange and np.linspace are compared for exact equality.
    seq = []
    for start, stop, step in [(-3.7, 11.3, 0.1), (71.3, 83.05, 0.1), (0.1, 0.7, 0.1), (14.0, 14.1, 0.1), (1.0, 1.0, 0.1)]:
        seq.append({"kind": "arange", "a": start, "b": stop, "c": step, "v": np.arange(start, stop, step)})
    for start, stop, num in [(0.0, 7.3, 73), (2.5, 9.1, 40), (0.0, 0.0, 5), (1.0, 2.0, 1), (0.0, 1.0, 0)]:
        seq.append({"kind": "linspace", "a": start, "b": stop, "c": num, "v": np.linspace(start, stop, num)})
    out["sequences"] = seq
    # Argument errors the planners can hit.
    def expect_raises(fn):
        try:
            fn()
            return None
        except Exception as e:
            return type(e).__name__
    out["errors"] = {
        "bpoly_first_repeat": expect_raises(lambda: BPoly.from_derivatives([0.0, 0.0, 1.0], [[0, 1], [0, 1], [0, 1]])),
        "ius_three_points": expect_raises(lambda: InterpolatedUnivariateSpline([0.0, 1.0, 2.0], [0.0, 1.0, 2.0])),
        "ius_not_increasing": expect_raises(lambda: InterpolatedUnivariateSpline([0.0, 2.0, 1.0, 3.0], [0.0, 1.0, 2.0, 3.0])),
        "periodic_open": expect_raises(lambda: CubicSpline([0.0, 1.0, 2.0, 3.0], [0.0, 1.0, 0.0, 1e-9], bc_type="periodic")),
        "pchip_not_increasing": expect_raises(lambda: PchipInterpolator([0.0, 1.0, 1.0], [0.0, 1.0, 2.0])),
    }
    return clean(out)


# ------------------------------------------------------------------------------- timing
def timing(repeat, out_path):
    """Per-call `loop()` cost on the same inputs as examples/planner_timing.rs."""
    mv = dict(vs=2.0, is_static=False)
    LAST = {}
    scen = {}
    st = ego(20, 0.0)
    def spliner_call():
        node = make_node(spliner_mod.ObstacleSpliner, st)
        LAST["node"] = node
        msg = [obstacle(26, 0.25)]
        def call():
            node.obs = ObstacleArray(obstacles=[obs_msg(o) for o in msg])
            node.loop()
        return call
    def static_call():
        node = make_node(static_mod.ObstacleSpliner, ego(30, 0.0))
        LAST["node"] = node
        node.deliver("/behavior_strategy", BehaviorStrategy(overtaking_targets=[obs_msg(obstacle(36, 0.35))]))
        return node.loop
    def start_call():
        node = make_node(start_v2_mod.ObstacleSpliner, st)
        LAST["node"] = node
        for s in [24.0, 28.0]:
            e = ego(s, 0.1)
            a = e["yaw"] / 2
            node.deliver("/move_base_simple/goal", Msg(pose=Msg(position=Msg(x=e["x"], y=e["y"]), orientation=Msg(w=math.cos(a), x=0.0, y=0.0, z=math.sin(a)))))
        return node.loop
    def recovery_call():
        node = make_node(recovery_mod.ObstacleSpliner, ego(20, 0.3, 0.1))
        LAST["node"] = node
        def call():
            Clock.now_s = 0.1
            node.loop()
        return call
    def recovery_blended_call():
        node = make_node(recovery_mod.ObstacleSpliner, ego(20.2, 0.3))
        LAST["node"] = node
        Clock.now_s = 0.0
        node.deliver("/planner/avoidance/otwpnts", OTWpntArray(wpnts=[Wpnt(x_m=p[0], y_m=p[1], s_m=p[2], d_m=p[3]) for p in ot_points_along(20, 0.3)]))
        def call():
            Clock.now_s = 0.1
            node.loop()
        return call
    def dynamic_call():
        node = make_node(DynamicNoWait, ego(52.25, 0.0))
        LAST["node"] = node
        node.deliver("/ot_section_check", Msg(data=True))
        node.deliver("/global_waypoints_updated", WpntArray(wpnts=wpnt_msgs(SCALE)))
        node.deliver("/tracking/obstacles", ObstacleArray(obstacles=[obs_msg(obstacle(57.25, 0.5, **mv))]))
        return node.loop
    def local_call():
        params = yaml.safe_load(open(LOCAL_YAML))["local_planning"]["ros__parameters"]
        numeric = {k: v for k, v in params.items() if "topic" not in k}
        node = make_node(local_mod.LocalPlanning, st, overrides=numeric)
        LAST["node"] = node
        node.deliver("/global_waypoints", WpntArray(wpnts=wpnt_msgs()))
        a = st["yaw"] / 2
        node._odom_cb(Msg(pose=Msg(pose=Msg(position=Msg(x=st["x"], y=st["y"]), orientation=Msg(x=0.0, y=0.0, z=math.sin(a), w=math.cos(a)))),
                          twist=Msg(twist=Msg(linear=Msg(x=st["vs"])))))
        trk = ego(24, 0.1)
        scan = Msg(ranges=[1.0] * 1080, angle_min=-2.35, angle_increment=0.00435)
        def call():
            node._avoid_state = None
            node.track = (np.array([trk["x"], trk["y"], 0.0, 0.0]), np.eye(4), 0)
            node._scan_cb(scan)
        return call
    for name, factory in [("spliner", spliner_call), ("static_avoidance", static_call), ("start_v2", start_call),
                          ("recovery", recovery_call), ("recovery_blended", recovery_blended_call),
                          ("dynamic_avoidance", dynamic_call), ("local_planning", local_call)]:
        call = factory()
        call()
        reps = []
        for _ in range(repeat):
            samples = []
            for _ in range(100):
                t0 = time.perf_counter()
                call()
                samples.append(time.perf_counter() - t0)
            samples.sort()
            reps.append({"median_us": samples[50] * 1e6, "p99_us": samples[98] * 1e6, "mean_us": sum(samples) / len(samples) * 1e6})
        scen[name] = reps
        lens = {k: len(v.last.wpnts) for k, v in LAST["node"].pubs.items() if v.last is not None and "wpnts" in v.last.__dict__}
        print(name, [round(r["median_us"], 1) for r in reps], lens, flush=True)
    json.dump(scen, open(out_path, "w"), indent=1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--timing", action="store_true")
    ap.add_argument("--repeat", type=int, default=5)
    ap.add_argument("--timing-out", default=os.path.join(HERE, "..", "results", "planner_timing_python.json"))
    args = ap.parse_args()
    if args.timing:
        timing(args.repeat, args.timing_out)
        return
    os.makedirs(FIXTURES, exist_ok=True)
    outputs = {"interp": interp_fixture, "spliner": spliner_cases, "static": static_cases, "start": start_cases,
               "recovery": recovery_cases, "dynamic": dynamic_cases, "update": update_cases, "local": local_cases}
    for name, fn in outputs.items():
        data = fn()
        path = os.path.join(FIXTURES, f"planner_{name}.json")
        json.dump(data, open(path, "w"))
        print(name, os.path.getsize(path) // 1024, "KiB")


if __name__ == "__main__":
    main()
