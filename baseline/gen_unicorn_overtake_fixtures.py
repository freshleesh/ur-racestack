#!/usr/bin/env python3
"""Runs the ORIGINAL sqp_avoidance_node and change_avoidance_node without ROS.

The real constructors, callbacks and loop() run against stubbed rclpy and message modules, on
real waypoints from stack_master/maps/f. Writes baseline/fixtures/overtake_golden.json. With
--timing it also times loop() on the same inputs, markers disabled unless --keep-markers.

CCMA is baseline/third_party/ccma, a copy of src/ccma/ccma.py from ForzaETH/CCMA (master, fetched
2026-11-07), the package the stack installs. It is not in baseline/.env.
"""
import argparse
import json
import math
import os
import random
import statistics
import sys
import time
import types
import warnings

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
URS = os.path.join(ROOT, "unicorn-racing-stack")
MAP_DIR = os.path.join(URS, "stack_master/maps/f")
sys.path[:0] = [os.path.join(HERE, "third_party"),
                os.path.join(URS, "race_utils/f110_utils/libs/frenet_conversion"),
                os.path.join(URS, "race_utils/f110_utils/libs/grid_filter"),
                os.path.join(URS, "planner/sqp_planner"),
                os.path.join(URS, "planner/lane_change_planner")]


# --------------------------------------------------------------------------- ROS stubs
class Bag:
    """Any attribute is another Bag, and keyword arguments set attributes."""
    SPHERE = 2; CYLINDER = 3; LINE_STRIP = 4; ADD = 0; DELETEALL = 3
    TRANSIENT_LOCAL = 1; KEEP_LAST = 1
    PARAMETER_BOOL = 1; PARAMETER_INTEGER = 2; PARAMETER_DOUBLE = 3

    def __init__(self, *args, **kw):
        self.__dict__.update(kw)

    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        value = Bag()
        object.__setattr__(self, name, value)
        return value

    def to_msg(self):
        return self


class MarkerArray(Bag):
    def __init__(self, **kw):
        self.markers = []
        super().__init__(**kw)


def msg_class(**defaults):
    class Msg(Bag):
        def __init__(self, **kw):
            for k, v in defaults.items():
                setattr(self, k, list(v) if isinstance(v, list) else v)
            super().__init__(**kw)
    return Msg


WPNT_FIELDS = dict(id=0, s_m=0.0, d_m=0.0, x_m=0.0, y_m=0.0, d_right=0.0, d_left=0.0, psi_rad=0.0,
                   kappa_radpm=0.0, vx_mps=0.0, ax_mps2=0.0)
OBS_FIELDS = dict(id=0, s_start=0.0, s_end=0.0, d_right=0.0, d_left=0.0, s_center=0.0, d_center=0.0,
                  vs=0.0, vd=0.0, is_static=False, is_visible=True)
Wpnt = msg_class(**WPNT_FIELDS)
Obstacle = msg_class(**OBS_FIELDS)
WpntArray = msg_class(wpnts=[])
ObstacleArray = msg_class(obstacles=[])
OTWpntArray = msg_class(wpnts=[])
PredictionArray = msg_class(id=0, dt=0.0, predictions=[])
OpponentTrajectory = msg_class(lap_count=0.0, opp_is_on_trajectory=True, oppwpnts=[])
OppWpnt = msg_class(id=0, s_m=0.0, d_m=0.0)
BehaviorStrategy = msg_class(local_wpnts=[])
BoolMsg = msg_class(data=False)
Float32 = msg_class(data=0.0)
Float32MultiArray = msg_class(data=[])


class Clock:
    now_s = 0.0


class Stamp(Bag):
    def __init__(self, sec):
        super().__init__()
        self.sec = sec

    def __sub__(self, other):
        return Bag(nanoseconds=(self.sec - other.sec) * 1e9)


class Param:
    def __init__(self, value):
        self.value = value

    def get_parameter_value(self):
        v = self.value
        return Bag(bool_value=v, integer_value=v, double_value=v)


class Publisher:
    def __init__(self, topic):
        self.topic = topic
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


class Node:
    _pending = {}

    def __init__(self, name):
        self._params = {}
        self._subs = {}
        self._pubs = {}

    def declare_parameter(self, name, default=None, descriptor=None):
        self._params[name] = Param(default)
        return self._params[name]

    def get_parameter(self, name):
        return self._params[name]

    def add_on_set_parameters_callback(self, cb):
        self._param_cb = cb

    def get_logger(self):
        return Bag(info=lambda *a: None, warn=lambda *a: None, error=lambda *a: None)

    def get_clock(self):
        return Bag(now=lambda: Stamp(Clock.now_s))

    def create_subscription(self, kind, topic, cb, qos=None):
        self._subs[topic] = cb

    def create_publisher(self, kind, topic, qos=None):
        self._pubs[topic] = Publisher(topic)
        return self._pubs[topic]

    def create_timer(self, period, cb):
        pass

    def destroy_node(self):
        pass


CURRENT = []


def spin_once(node=None, **kw):
    node = node or CURRENT[-1]
    for topic, msg in list(Node._pending.items()):
        if topic in node._subs:
            node._subs[topic](msg)


def install(name, **attrs):
    mod = types.ModuleType(name)
    mod.__dict__.update(attrs)
    sys.modules[name] = mod
    if "." in name:
        parent, child = name.rsplit(".", 1)
        setattr(sys.modules[parent], child, mod)
    return mod


install("rclpy", ok=lambda: True, spin_once=spin_once, init=lambda **k: None, shutdown=lambda: None,
        spin=lambda n: None)
install("rclpy.node", Node=Node)
install("rclpy.qos", QoSProfile=Bag, DurabilityPolicy=Bag, HistoryPolicy=Bag)
install("rclpy.parameter", Parameter=Bag)
install("rclpy.duration", Duration=Bag)
install("rcl_interfaces")
install("rcl_interfaces.msg", FloatingPointRange=Bag, IntegerRange=Bag, ParameterDescriptor=Bag,
        SetParametersResult=Bag, ParameterType=Bag)
install("nav_msgs")
install("nav_msgs.msg", Odometry=Bag, OccupancyGrid=Bag)
install("geometry_msgs")
install("geometry_msgs.msg", Point=Bag)
install("visualization_msgs")
install("visualization_msgs.msg", Marker=Bag, MarkerArray=MarkerArray)
install("std_msgs")
install("std_msgs.msg", Float32MultiArray=Float32MultiArray, Float32=Float32, Header=Bag, Bool=BoolMsg)
install("f110_msgs")
install("f110_msgs.msg", Wpnt=Wpnt, WpntArray=WpntArray, Obstacle=Obstacle, ObstacleArray=ObstacleArray,
        OTWpntArray=OTWpntArray, OpponentTrajectory=OpponentTrajectory, OppWpnt=OppWpnt,
        BehaviorStrategy=BehaviorStrategy, PredictionArray=PredictionArray)
install("matplotlib")
install("matplotlib.pyplot")

import cv2
import numpy as np
import scipy
import scipy.optimize as sopt
import yaml
from ccma import CCMA
import trajectory_planning_helpers as tph
from sqp_planner.sqp_avoidance_node import SQPAvoidanceNode
from lane_change_planner.change_avoidance_node import ChangeAvoidanceNode


# --------------------------------------------------------------------------- data
def clean(v):
    """JSON has no NaN or infinity; they become null, and the reader maps null to NaN."""
    if isinstance(v, (list, tuple)):
        return [clean(x) for x in v]
    if isinstance(v, np.ndarray):
        return [clean(x) for x in v.tolist()]
    if isinstance(v, (np.floating, float)):
        f = float(v)
        return f if math.isfinite(f) else None
    if isinstance(v, np.integer):
        return int(v)
    return v


WP = json.load(open(os.path.join(MAP_DIR, "global_waypoints.json")))
IQP = WP["global_traj_wpnts_iqp"]["wpnts"]
CENTER = WP["centerline_waypoints"]["wpnts"]
MAX_S = IQP[-1]["s_m"]
SECTORS = yaml.safe_load(open(os.path.join(MAP_DIR, "ot_sectors.yaml")))["ot_sector_tuner"]["ros__parameters"]


def wpnt_msg(wp, narrow=None):
    fields = {k: wp[k] for k in WPNT_FIELDS if k in wp}
    m = Wpnt(**fields)
    if narrow is not None:
        m.d_left = narrow
        m.d_right = narrow
    return m


def wpnts_msg(rows, narrow=None):
    return WpntArray(wpnts=[wpnt_msg(w, narrow) for w in rows])


def odom(x=0.0, y=0.0, vx=0.0, yaw=0.0):
    m = Bag()
    m.pose.pose.position.x = x
    m.pose.pose.position.y = y
    q = m.pose.pose.orientation
    q.w, q.x, q.y, q.z = math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)
    m.twist.twist.linear.x = vx
    return m


def obstacle(s, d, length=0.5, width=0.3, is_static=False, oid=1, vs=0.0):
    """Frenet box centred at (s, d). s_start and s_end wrap, as perception reports them."""
    return dict(id=oid, s_start=(s - length / 2) % MAX_S, s_end=(s + length / 2) % MAX_S,
                d_left=d + width / 2, d_right=d - width / 2, s_center=s % MAX_S, d_center=d,
                vs=vs, is_static=is_static)


def obs_msgs(rows):
    return ObstacleArray(obstacles=[Obstacle(**r) for r in rows])


def track_psi(s):
    i = min(range(len(IQP)), key=lambda k: abs(IQP[k]["s_m"] - s % MAX_S))
    return IQP[i]["psi_rad"]


def base_topics():
    return {"/global_waypoints": wpnts_msg(IQP),
            "/global_waypoints_scaled": wpnts_msg(IQP),
            "/behavior_strategy": BehaviorStrategy(local_wpnts=[wpnt_msg(w) for w in IQP[:5]]),
            "/car_state/odom": odom()}


# --------------------------------------------------------------------------- SQP cases
def make_sqp_node(case):
    Node._pending = base_topics()
    if case.get("narrow") is not None:
        Node._pending["/global_waypoints_scaled"] = wpnts_msg(IQP, case["narrow"])
    node = SQPAvoidanceNode.__new__(SQPAvoidanceNode)
    CURRENT.append(node)
    SQPAvoidanceNode.__init__(node)
    Node._pending = {}
    if case.get("updated", True):
        node.updated_wpnts_cb(wpnts_msg(IQP))
    offset = case.get("opp_offset")
    if offset is not None:
        node.opponent_trajectory_cb(OpponentTrajectory(
            oppwpnts=[OppWpnt(id=i, s_m=w["s_m"], d_m=offset) for i, w in enumerate(IQP)]))
    for k, v in case.get("params", {}).items():
        setattr(node, k, v)
    return node


def sqp_cases():
    rng = random.Random(20261107)
    cases = []
    n_iqp = len(IQP)
    dist = MAX_S / (n_iqp - 1)
    sector_s = [SECTORS[f"Overtaking_sector{i}"]["start"] * dist for i in range(SECTORS["n_sectors"])]

    def tick(s, d=0.0, e_psi=0.0, vx=3.0, tracking=(), prediction=(), ot=True, psi_override=None):
        return dict(s=s % MAX_S, d=d, yaw=track_psi(s) + e_psi, vx=vx,
                    tracking=list(tracking), prediction=list(prediction), ot=ot)

    # Random sweep around the lap, either side, moving and static.
    for i in range(240):
        s = rng.uniform(0.0, MAX_S)
        gap = rng.choice([1.0, 2.0, 3.5, 6.0, 8.0, 9.5])
        dopp = rng.choice([-0.45, -0.25, -0.1, 0.1, 0.25, 0.45])
        length = rng.choice([0.5, 0.5, 2.0, 4.0])
        is_static = i % 2 == 1
        d_car = rng.choice([0.0, 0.0, 0.05, -0.05, 0.15, -0.15])
        e_psi = rng.choice([0.0, 0.05, -0.05, 0.15, -0.15])
        vx = rng.choice([1.5, 3.0, 5.0, 7.0])
        ob = obstacle(s + gap, dopp, length=length, is_static=is_static)
        if is_static:
            t = tick(s, d_car, e_psi, vx, tracking=[ob])
            cases.append(dict(name=f"sweep_static_{i}", params=dict(avoid_static_obs=True), ticks=[t]))
        else:
            t = tick(s, d_car, e_psi, vx, prediction=[ob])
            cases.append(dict(name=f"sweep_moving_{i}", opp_offset=dopp, ticks=[t]))

    # Sector boundaries from ot_sectors.yaml. Both sectors have ot_flag false on this map, so the
    # state machine would publish false; these also run with it forced true.
    for i, s in enumerate(sector_s):
        flag = SECTORS[f"Overtaking_sector{i}"]["ot_flag"]
        ob = obstacle(s + 2.0, 0.2)
        cases.append(dict(name=f"sector{i}_flag_from_yaml", opp_offset=0.2,
                          ticks=[tick(s, prediction=[ob], ot=flag)]))
        cases.append(dict(name=f"sector{i}_forced_true", opp_offset=0.2, ticks=[tick(s, prediction=[ob])]))

    # Finish-line wrap.
    for back in [0.5, 1.5, 3.0, 5.0]:
        s = MAX_S - back
        for ahead in [0.6, 2.0, 4.0]:
            for side in [0.25, -0.25]:
                ob = obstacle(s + ahead, side)
                wrap = "straddle" if ob["s_end"] < ob["s_start"] else "plain"
                cases.append(dict(name=f"wrap_moving_b{back}_a{ahead}_d{side}_{wrap}", opp_offset=side,
                                  ticks=[tick(s, prediction=[ob])]))
                st = obstacle(s + ahead, side, is_static=True)
                cases.append(dict(name=f"wrap_static_b{back}_a{ahead}_d{side}_{wrap}",
                                  params=dict(avoid_static_obs=True), ticks=[tick(s, tracking=[st])]))
    for s_ob in [MAX_S - 0.1, MAX_S, 0.1]:
        ob = obstacle(s_ob, 0.2, length=1.0, is_static=True)
        cases.append(dict(name=f"wrap_straddle_static_{s_ob:.2f}", params=dict(avoid_static_obs=True),
                          ticks=[tick(MAX_S - 2.0, tracking=[ob])]))

    # Infeasible or awkward.
    wall = dict(obstacle(10.0 + 2.0, 0.0, is_static=True), d_left=2.5, d_right=-2.5)
    cases.append(dict(name="infeasible_wall_static", params=dict(avoid_static_obs=True),
                      ticks=[tick(10.0, tracking=[wall])]))
    wall_m = dict(obstacle(10.0 + 2.0, 0.0), d_left=2.5, d_right=-2.5)
    cases.append(dict(name="infeasible_wall_moving", opp_offset=0.0, ticks=[tick(10.0, prediction=[wall_m])]))
    cases.append(dict(name="infeasible_narrow_track_bounds_cross", narrow=0.2, opp_offset=0.1,
                      ticks=[tick(10.0, prediction=[obstacle(12.0, 0.1)])]))
    cases.append(dict(name="infeasible_narrow_track_tight", narrow=0.35, opp_offset=0.0,
                      ticks=[tick(10.0, prediction=[obstacle(12.0, 0.0)])]))
    for d_car in [0.5, -0.5]:
        for dopp in [0.3, -0.3]:
            cases.append(dict(name=f"infeasible_car_wrong_side_d{d_car}_opp{dopp}", opp_offset=dopp,
                              ticks=[tick(20.0, d_car, prediction=[obstacle(22.0, dopp)])]))
    cases.append(dict(name="infeasible_fast_tight_turn_limit", opp_offset=0.3,
                      ticks=[tick(30.0, 0.0, vx=15.0, prediction=[obstacle(31.0, 0.3)])]))
    cases.append(dict(name="obstacle_at_car", opp_offset=0.0, ticks=[tick(5.0, prediction=[obstacle(5.1, 0.0)])]))

    # Multiple obstacles.
    for i, s in enumerate([8.0, 25.0, 40.0]):
        cases.append(dict(name=f"two_moving_{i}", opp_offset=0.2,
                          ticks=[tick(s, prediction=[obstacle(s + 2.0, 0.2, oid=1), obstacle(s + 4.5, 0.25, oid=2)])]))
        cases.append(dict(name=f"static_and_moving_{i}", opp_offset=0.25, params=dict(avoid_static_obs=True),
                          ticks=[tick(s, tracking=[obstacle(s + 2.0, -0.2, is_static=True, oid=3)],
                                      prediction=[obstacle(s + 4.0, 0.25, oid=1)])]))

    # Node paths that raise or do nothing.
    cases.append(dict(name="missing_updated_waypoints", opp_offset=0.2, updated=False,
                      ticks=[tick(10.0, prediction=[obstacle(12.0, 0.2)])]))
    cases.append(dict(name="missing_opponent_trajectory", ticks=[tick(10.0, prediction=[obstacle(13.0, 0.2, length=4.0)])]))
    cases.append(dict(name="short_moving_obstacle_needs_no_trajectory", ticks=[tick(10.0, prediction=[obstacle(14.0, 0.2)])]))
    cases.append(dict(name="no_obstacle", ticks=[tick(10.0)]))
    cases.append(dict(name="obstacle_beyond_lookahead", opp_offset=0.2,
                      ticks=[tick(10.0, prediction=[obstacle(25.0, 0.2)])]))
    cases.append(dict(name="obstacle_far_from_raceline", opp_offset=1.5,
                      ticks=[tick(10.0, prediction=[obstacle(12.0, 1.5)])]))
    cases.append(dict(name="static_ignored_by_default", ticks=[tick(10.0, tracking=[obstacle(12.0, 0.2, is_static=True)])]))

    # Warm-started sequences at 20 Hz, closing on a slower opponent, one crossing the line.
    for k, (s0, dopp, v_car, v_opp) in enumerate([(5.0, 0.25, 4.0, 2.0), (20.0, -0.25, 3.0, 1.0),
                                                   (35.0, 0.1, 5.0, 3.0), (MAX_S - 6.0, 0.25, 4.0, 2.0),
                                                   (MAX_S - 6.0, -0.25, 3.0, 1.5), (50.0 % MAX_S, 0.4, 4.0, 2.0)]):
        ticks = []
        for j in range(30):
            t = j * 0.05
            ticks.append(tick(s0 + v_car * t, prediction=[obstacle(s0 + 4.0 + v_opp * t, dopp)], vx=v_car))
        cases.append(dict(name=f"sequence_{k}", opp_offset=dopp, ticks=ticks))

    # Static prediction message repeated alongside tracking, growing the aliased list.
    ob = obstacle(14.0, 0.25, is_static=True)
    cases.append(dict(name="alias_growth", params=dict(avoid_static_obs=True), opp_offset=0.25, alias=True,
                      ticks=[tick(10.0, tracking=[ob], prediction=[obstacle(14.0, 0.25)]),
                             tick(10.1, tracking=[ob]), tick(10.2, tracking=[ob])]))
    return cases


def apply_sqp_tick(node, t):
    node.state_frenet_cb(odom(t["s"], t["d"], t["vx"], t["yaw"]))
    t["yaw_seen"] = float(node.cur_yaw)
    x, y = node.converter.get_cartesian(np.array([t["s"]]), np.array([t["d"]]))
    t["xy"] = [float(x[0]), float(y[0])]
    node.state_cartesian_cb(odom(t["xy"][0], t["xy"][1], t["vx"]))
    node.ot_sections_check_cb(BoolMsg(data=t["ot"]))
    if t["tracking"]:
        node.obs_perception_cb(obs_msgs(t["tracking"]))
    if t["prediction"]:
        node.obs_prediction_cb(obs_msgs(t["prediction"]))


def wpnt_rows(msg):
    return clean([[w.s_m, w.d_m, w.x_m, w.y_m, w.psi_rad, w.kappa_radpm, w.vx_mps] for w in msg.wpnts])


NOISE_RNG = np.random.default_rng(99)


def record_sqp(node):
    original = node.solve_sqp
    record = {}

    def wrapped(d_array, bounds):
        record["solve"] = dict(
            x0=clean(np.asarray(d_array, float)), bounds=clean(np.asarray(bounds, float)),
            delta_s=node.down_sampled_delta_s, current_d=node.current_d,
            desired_dd=float(np.tan(node.converter.get_e_psi(node.cur_x, node.cur_y, node.cur_yaw)) * node.down_sampled_delta_s),
            vx=node.frenet_state.twist.twist.linear.x, side=node.desired_side,
            indices=clean(node.obs_downsampled_indices), center=clean(node.obs_downsampled_center_d),
            min_dist=clean(node.obs_downsampled_min_dist))
        try:
            result = original(d_array, bounds)
        except Exception as e:
            record["solve"]["raised"] = type(e).__name__ + ": " + str(e)
            raise
        record["solve"].update(x=clean(result.x), fun=clean(result.fun), status=int(result.status),
                               nit=int(result.nit), nfev=int(result.nfev), njev=int(result.njev))
        cons = [{"type": "eq", "fun": node.start_on_raceline_constraint},
                {"type": "eq", "fun": node.psi_constraint},
                {"type": "ineq", "fun": node.obstacle_constraint},
                {"type": "ineq", "fun": node.consecutive_points_constraint},
                {"type": "ineq", "fun": node.turning_radius_constraint},
                {"type": "ineq", "fun": node.first_point_constraint},
                {"type": "ineq", "fun": node.side_consistency_constraint}]

        def again(x0, jac):
            return sopt.minimize(node.objective_function, x0, method="SLSQP", jac=jac, bounds=bounds,
                                 constraints=cons, options={"ftol": 1e-1, "maxiter": 20, "disp": False})

        # jac='10-point' is not a known method. Check it is the same as passing no jac at all.
        record["solve"]["jac_none_identical"] = bool(np.array_equal(again(d_array, None).x, result.x))
        # scipy against itself: how far does a rounding-sized change of x0 move the answer?
        noise = []
        for rel in (1e-15, 1e-14, 1e-13):
            factor = 1.0 + rel * NOISE_RNG.uniform(-1.0, 1.0, np.shape(d_array))
            r = again(np.asarray(d_array, float) * factor, "10-point")
            noise.append(dict(rel=rel, x0=clean(np.asarray(d_array, float) * factor), x=clean(r.x), status=int(r.status)))
        record["solve"]["noise"] = noise
        record["solve"]["fun_check"] = clean(node.objective_function(result.x))
        return result

    node.solve_sqp = wrapped
    return record


def run_sqp_tick(node, t, record):
    record.clear()
    for pub in node._pubs.values():
        pub.sent.clear()
    apply_sqp_tick(node, t)
    out = dict(exception=None, evasion=None, merger=None, clear=False, solve=None)
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        try:
            node.loop()
        except Exception as e:
            out["exception"] = type(e).__name__ + ": " + str(e)
    out["warnings"] = sorted({str(w.message)[:80] for w in caught})
    ev = node._pubs["/planner/avoidance/otwpnts"].sent
    if ev:
        out["evasion"] = wpnt_rows(ev[-1])
    mg = node._pubs["/planner/avoidance/merger"].sent
    if mg:
        out["merger"] = clean(mg[-1].data)
    out["clear"] = bool(node._pubs["/planner/avoidance/markers_sqp"].sent) and not ev
    out["solve"] = record.get("solve")
    t["out"] = out


# --------------------------------------------------------------------------- lane change cases
def occupancy():
    meta = yaml.safe_load(open(os.path.join(MAP_DIR, "f.yaml")))
    img = cv2.imread(os.path.join(MAP_DIR, meta["image"]), cv2.IMREAD_UNCHANGED)
    if img.ndim == 3:
        img = img[:, :, 0]
    occ = (255.0 - img.astype(float)) / 255.0
    data = np.where(occ > meta["occupied_thresh"], 100, np.where(occ < meta["free_thresh"], 0, -1))
    data = np.flipud(data)
    msg = Bag(data=data.astype(np.int8).ravel().tolist())
    msg.info.resolution = meta["resolution"]
    msg.info.width = int(img.shape[1])
    msg.info.height = int(img.shape[0])
    msg.info.origin.position.x = meta["origin"][0]
    msg.info.origin.position.y = meta["origin"][1]
    return msg


MAP_MSG = None


def make_lane_node(case):
    global MAP_MSG
    if MAP_MSG is None:
        MAP_MSG = occupancy()
    Node._pending = base_topics()
    Node._pending["/centerline_waypoints"] = wpnts_msg(CENTER)
    Node._pending["/car_state/odom_frenet"] = odom()
    if case.get("map", True):
        Node._pending["/map"] = MAP_MSG
    node = ChangeAvoidanceNode.__new__(ChangeAvoidanceNode)
    CURRENT.append(node)
    ChangeAvoidanceNode.__init__(node)
    # In ROS /map is latched and arrives on its own. The constructor may never spin after
    # creating the GridFilter, so deliver what is pending once more.
    spin_once(node)
    Node._pending = {}
    if case.get("narrow") is not None:
        node.scaled_wpnts_cb(wpnts_msg(IQP, case["narrow"]))
    return node


def lane_cases():
    rng = random.Random(7)
    cases = []

    def tick(s, d=0.0, tracking=(), prediction=None, pred_id=1, n_pred=8, trailing=False, now=None, send_pred=True):
        return dict(s=s % MAX_S, d=d, tracking=list(tracking), prediction=prediction, pred_id=pred_id,
                    n_pred=n_pred, trailing=trailing, now=now, send_pred=send_pred)

    for i in range(200):
        s = rng.uniform(0.0, MAX_S)
        gap = rng.choice([0.8, 1.5, 3.0, 6.0, 10.0])
        dopp = rng.choice([-0.5, -0.3, -0.1, 0.1, 0.3, 0.5])
        d_car = rng.choice([0.0, 0.05, -0.05, 0.2, -0.2])
        ob = obstacle(s + gap, dopp, oid=5)
        cases.append(dict(name=f"sweep_{i}", ticks=[tick(s, d_car, tracking=[ob], pred_id=99)]))

    for back in [0.5, 1.5, 3.0, 5.0]:
        s = MAX_S - back
        for ahead in [0.6, 2.0, 4.0]:
            for side in [0.25, -0.25]:
                cases.append(dict(name=f"wrap_b{back}_a{ahead}_d{side}",
                                  ticks=[tick(s, tracking=[obstacle(s + ahead, side, oid=5)], pred_id=99)]))
    cases.append(dict(name="wrap_behind_jitter", ticks=[tick(0.2, tracking=[dict(obstacle(0.2, 0.3, oid=5), s_start=MAX_S - 0.3)], pred_id=99)]))

    # Prediction obstacles replace the perceived one, and planning edits them in place.
    ob = obstacle(12.0, 0.3, oid=1)
    pred = [obstacle(12.0, 0.3, oid=1), obstacle(13.0, 0.35, oid=1)]
    cases.append(dict(name="prediction_obstacles_mutated_across_ticks", ticks=[
        tick(10.0, tracking=[ob], prediction=pred),
        tick(10.1, tracking=[ob], send_pred=False),
        tick(10.2, tracking=[ob], send_pred=False),
        tick(10.3, tracking=[ob], prediction=pred),
    ]))
    for k, s in enumerate([45.0, 60.0, 75.0]):
        s = s % MAX_S
        pred = [obstacle(s + 2.0 + 0.5 * j, 0.3 - 0.05 * j, oid=1) for j in range(5)]
        cases.append(dict(name=f"prediction_curve_{k}", ticks=[
            tick(s + 0.1 * j, tracking=[obstacle(s + 2.0, 0.3, oid=1)], prediction=pred, send_pred=j == 0)
            for j in range(6)]))
    two = [obstacle(10.0 + 2.0, 0.3, oid=1), obstacle(10.0 + 3.0, 0.3, oid=1)]
    cases.append(dict(name="two_perceived_same_id_extend_twice", ticks=[
        tick(10.0, tracking=two, prediction=[obstacle(12.5, 0.3, oid=1)])]))

    # Gates.
    good = [obstacle(12.0, 0.3, oid=5)]
    cases.append(dict(name="force_trailing", ticks=[tick(10.0, tracking=good, pred_id=99, trailing=True)]))
    cases.append(dict(name="prediction_empty_never_fresh", ticks=[tick(10.0, tracking=good, pred_id=99, n_pred=0)]))
    cases.append(dict(name="prediction_stale", ticks=[
        tick(10.0, tracking=good, pred_id=99, now=100.0),
        tick(10.1, tracking=good, pred_id=99, now=100.6, send_pred=False)]))
    cases.append(dict(name="static_perception_is_filtered", ticks=[tick(10.0, tracking=[obstacle(12.0, 0.3, is_static=True)], pred_id=99)]))
    cases.append(dict(name="no_map_is_outside", map=False, ticks=[tick(10.0, tracking=good, pred_id=99)]))

    # Infeasible.
    wall = [dict(obstacle(12.0, 0.0, oid=5), d_left=2.5, d_right=-2.5)]
    cases.append(dict(name="infeasible_wall", ticks=[tick(10.0, tracking=wall, pred_id=99)]))
    cases.append(dict(name="infeasible_narrow_track", narrow=0.3, ticks=[tick(10.0, tracking=good, pred_id=99)]))
    cases.append(dict(name="start_offset_rejected", ticks=[tick(10.0, 1.5, tracking=[obstacle(10.2, 0.8, oid=5)], pred_id=99)]))

    # Debounce and hysteresis: failures then a clear on the fifth, side flips needing ten frames.
    cases.append(dict(name="clear_after_five_idle", ticks=[tick(10.0 + 0.1 * j, pred_id=99) for j in range(7)]))
    seq = []
    for j in range(16):
        s = 20.0 + 0.2 * j
        seq.append(tick(s, tracking=[obstacle(s + 3.0, 0.4 if j < 3 else -0.4, oid=5)], pred_id=99))
    cases.append(dict(name="side_hysteresis", ticks=seq))
    seq = []
    for j in range(30):
        s = 30.0 + 0.2 * j
        seq.append(tick(s, tracking=[obstacle(30.0 + 5.0 + 0.1 * j, 0.3, oid=5)], pred_id=99))
    cases.append(dict(name="sequence_closing", ticks=seq))
    return cases


def run_lane_tick(node, t, clock_base):
    for pub in node._pubs.values():
        pub.sent.clear()
    now = t["now"] if t["now"] is not None else clock_base
    t["now_used"] = now
    Clock.now_s = now
    node.state_frenet_cb(odom(t["s"], t["d"]))
    node.state_cartesian_cb(odom(1.0))
    node.obs_perception_cb(obs_msgs(t["tracking"]))
    if t["prediction"] is not None:
        node.obs_prediction_cb(obs_msgs(t["prediction"]))
    if t["send_pred"]:
        node.obstacle_prediction_cb(PredictionArray(id=t["pred_id"], predictions=[Bag()] * t["n_pred"]))
    node.force_trailing_cb(BoolMsg(data=t["trailing"]))
    out = dict(exception=None, evasion=None, merger=None, cleared=False)
    try:
        node.loop()
    except Exception as e:
        out["exception"] = type(e).__name__ + ": " + str(e)
    ev = node._pubs["/planner/avoidance/otwpnts"].sent
    if ev:
        out["evasion"] = wpnt_rows(ev[-1])
    mg = node._pubs["/planner/avoidance/merger"].sent
    if mg:
        out["merger"] = clean(mg[-1].data)
    out["cleared"] = bool(node._pubs["/spline_sample_points"].sent) and any(
        getattr(m, "action", None) == Bag.DELETEALL for a in node._pubs["/spline_sample_points"].sent for m in a.markers)
    out["committed_side"] = node.committed_side
    t["out"] = out


# --------------------------------------------------------------------------- components
def components():
    rng = np.random.default_rng(42)
    out = {}
    paths = []
    for idx, (w_ma, w_cc) in enumerate([(10, 3), (10, 5)]):
        for start, n in [(0, 60), (100, 120), (300, 40), (500, 5), (700, 200)]:
            rows = np.array([[w["x_m"], w["y_m"]] for w in IQP[start:start + n]])
            rows = rows + rng.normal(0, 0.02, rows.shape)
            f = CCMA(w_ma=w_ma, w_cc=w_cc).filter(rows)
            paths.append(dict(w_ma=w_ma, w_cc=w_cc, input=clean(rows), output=clean(f)))
    # A collinear stretch and a duplicate point reach the zero-curvature branches.
    rows = np.column_stack([np.arange(40) * 0.1, np.full(40, 1.0)])
    rows[20] = rows[19]
    paths.append(dict(w_ma=10, w_cc=3, input=clean(rows), output=clean(CCMA(w_ma=10, w_cc=3).filter(rows))))
    out["ccma"] = paths

    head = []
    for start, n in [(0, 100), (200, 2), (250, 3), (600, 150)]:
        rows = np.array([[w["x_m"], w["y_m"]] for w in IQP[start:start + n]])
        psi, kappa = tph.calc_head_curv_num.calc_head_curv_num(path=rows, el_lengths=0.1 * np.ones(len(rows) - 1), is_closed=False)
        head.append(dict(input=clean(rows), psi=clean(psi), kappa=clean(kappa)))
    out["head_curv"] = head

    nnls = []
    for i in range(200):
        m, n = int(rng.integers(2, 30)), int(rng.integers(2, 30))
        a = rng.normal(size=(m, n))
        if i % 5 == 0 and n >= 2:
            a[:, 1] = a[:, 0]
        b = rng.normal(size=m)
        try:
            x, r = sopt.nnls(a, b)
            nnls.append(dict(m=m, n=n, a=clean(a.ravel(order="F")), b=clean(b), x=clean(x), rnorm=float(r), ok=True))
        except RuntimeError:
            nnls.append(dict(m=m, n=n, a=clean(a.ravel(order="F")), b=clean(b), ok=False))
    out["nnls"] = nnls

    def result(name, fun, x0, bounds, cons):
        r = sopt.minimize(fun, x0, method="SLSQP", bounds=bounds, constraints=cons,
                          options={"ftol": 1e-6, "maxiter": 100})
        return dict(name=name, x=clean(r.x), fun=clean(r.fun), status=int(r.status), nit=int(r.nit), nfev=int(r.nfev), njev=int(r.njev))

    def rosen(x):
        return (1 - x[0]) ** 2 + 100 * (x[1] - x[0] ** 2) ** 2

    hs71 = lambda x: x[0] * x[3] * (x[0] + x[1] + x[2]) + x[2]
    slsqp = [
        result("rosen_bounds", rosen, [-1.2, 1.0], [(-2.0, 0.5), (-2.0, 2.0)], ()),
        result("rosen_circle", rosen, [0.0, 0.0], None, [{"type": "ineq", "fun": lambda x: 1 - x[0] ** 2 - x[1] ** 2}]),
        result("rosen_eq_no_bounds", rosen, [0.5, 0.0], None, [{"type": "eq", "fun": lambda x: x[0] + x[1] - 1}]),
        result("hs071", hs71, [1.0, 5.0, 5.0, 1.0], [(1.0, 5.0)] * 4,
               [{"type": "ineq", "fun": lambda x: x[0] * x[1] * x[2] * x[3] - 25.0},
                {"type": "eq", "fun": lambda x: x[0] ** 2 + x[1] ** 2 + x[2] ** 2 + x[3] ** 2 - 40.0}]),
        result("incompatible_ineq", lambda x: x[0] ** 2 + x[1] ** 2, [0.5, 0.5], None,
               [{"type": "ineq", "fun": lambda x: x[0] - 1.0}, {"type": "ineq", "fun": lambda x: -x[0] - 1.0}]),
        result("overdetermined_eq", lambda x: x[0] ** 2, [1.0], None,
               [{"type": "eq", "fun": lambda x: x[0] - 1.0}, {"type": "eq", "fun": lambda x: x[0] + 1.0}]),
        result("iter_limit_shape", lambda x: np.sum((x - 1) ** 4), [5.0, -3.0, 2.0], [(-10.0, 10.0)] * 3, ()),
        result("unconstrained", lambda x: (x[0] - 3) ** 2 + (x[1] + 1) ** 2, [0.0, 0.0], None, ()),
    ]
    out["slsqp"] = slsqp

    # Erosion on the real map.
    gf_msg = occupancy()
    from grid_filter.grid_filter import GridFilter
    gf = GridFilter()
    gf.map_callback(gf_msg)
    gf.set_erosion_kernel_size(7)
    probes = []
    for _ in range(4000):
        x = rng.uniform(gf.origin[0] - 1.0, gf.origin[0] + gf.resolution * gf.eroded_image.shape[1] + 1.0)
        y = rng.uniform(gf.origin[1] - 1.0, gf.origin[1] + gf.resolution * gf.eroded_image.shape[0] + 1.0)
        probes.append([x, y, bool(gf.is_point_inside(x, y))])
    out["grid"] = dict(width=gf_msg.info.width, height=gf_msg.info.height, resolution=gf_msg.info.resolution,
                       origin=[gf_msg.info.origin.position.x, gf_msg.info.origin.position.y],
                       free_cells=int((gf.image == 255).sum()), eroded_free=int((gf.eroded_image == 255).sum()),
                       probes=probes)
    return out


# --------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--timing", action="store_true")
    ap.add_argument("--keep-markers", action="store_true")
    ap.add_argument("--repeats", type=int, default=5)
    ap.add_argument("--out", default=None)
    args = ap.parse_args()

    if args.timing:
        return timing(args)

    Clock.now_s = 1000.0
    sqp = sqp_cases()
    for case in sqp:
        node = make_sqp_node(case)
        record = record_sqp(node)
        for t in case["ticks"]:
            run_sqp_tick(node, t, record)
        CURRENT.pop()

    lane = lane_cases()
    probe = make_lane_node({})
    lanes = dict(outer=[[w.s_m, w.d_m, w.x_m, w.y_m, w.psi_rad, w.kappa_radpm] for w in probe.outer_lane_wpnts_msg.wpnts],
                 inner=[[w.s_m, w.d_m, w.x_m, w.y_m, w.psi_rad, w.kappa_radpm] for w in probe.inner_lane_wpnts_msg.wpnts])
    CURRENT.pop()
    for case in lane:
        node = make_lane_node(case)
        clock = 1000.0
        for t in case["ticks"]:
            run_lane_tick(node, t, clock)
            clock += 0.05
        CURRENT.pop()

    data = dict(scipy=scipy.__version__, numpy=np.__version__, max_s=MAX_S, map="unicorn-racing-stack/stack_master/maps/f",
                sqp=sqp, lane=lane, lanes=clean(lanes), components=components())
    path = args.out or os.path.join(HERE, "fixtures", "overtake_golden.json")
    with open(path, "w") as f:
        json.dump(data, f, allow_nan=False)
    print("wrote", path, os.path.getsize(path) // 1024, "KiB", "sqp cases", len(sqp), "lane cases", len(lane))


def timing(args):
    data = json.load(open(os.path.join(HERE, "fixtures", "overtake_golden.json")))
    result = {}
    Clock.now_s = 1000.0

    def stats(samples):
        samples = sorted(samples)
        return dict(n=len(samples), mean_us=statistics.fmean(samples) * 1e6, p50_us=samples[len(samples) // 2] * 1e6,
                    p95_us=samples[int(len(samples) * 0.95)] * 1e6, max_us=samples[-1] * 1e6)

    # Only ticks that reach the planner count, so idle ticks do not flatter the mean.
    runs = []
    for rep in range(args.repeats):
        samples = []
        for case in data["sqp"]:
            ticks = case["ticks"]
            if not any(t["out"]["solve"] for t in ticks):
                continue
            node = make_sqp_node(case)
            if not args.keep_markers:
                node.visualize_sqp = lambda *a: None
            for t in ticks:
                apply_sqp_tick(node, dict(t))
                t0 = time.perf_counter()
                try:
                    node.loop()
                except Exception:
                    pass
                samples.append(time.perf_counter() - t0)
            CURRENT.pop()
        runs.append(stats(samples))
    result["sqp"] = runs

    runs = []
    for rep in range(args.repeats):
        samples = []
        for case in data["lane"]:
            ticks = case["ticks"]
            if not any(t["out"]["evasion"] for t in ticks):
                continue
            node = make_lane_node(case)
            # Same selection as the Rust bench: only cases that produce a path.
            if not args.keep_markers:
                node.visualize_dynamic_spliner = lambda *a: None
                node.visualize_spline_samples = lambda *a: None
                node.publish_start_end_markers = lambda *a: None
            clock = 1000.0
            for t in ticks:
                t = dict(t)
                now = t["now"] if t["now"] is not None else clock
                Clock.now_s = now
                node.state_frenet_cb(odom(t["s"], t["d"]))
                node.state_cartesian_cb(odom(1.0))
                node.obs_perception_cb(obs_msgs(t["tracking"]))
                if t["prediction"] is not None:
                    node.obs_prediction_cb(obs_msgs(t["prediction"]))
                if t["send_pred"]:
                    node.obstacle_prediction_cb(PredictionArray(id=t["pred_id"], predictions=[Bag()] * t["n_pred"]))
                node.force_trailing_cb(BoolMsg(data=t["trailing"]))
                t0 = time.perf_counter()
                try:
                    node.loop()
                except Exception:
                    pass
                samples.append(time.perf_counter() - t0)
                clock += 0.05
            CURRENT.pop()
        runs.append(stats(samples))
    result["lane"] = runs
    text = json.dumps(result, indent=1)
    print(text)
    if args.out:
        with open(args.out, "w") as f:
            f.write(text)


if __name__ == "__main__":
    main()
