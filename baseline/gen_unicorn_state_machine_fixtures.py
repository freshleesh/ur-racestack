#!/usr/bin/env python3
"""Drives the ORIGINAL state_machine_node.py (rclpy and messages stubbed) through scripted and
seeded-random scenarios, and records per-tick golden output for the Rust port.

  gen_unicorn_state_machine_fixtures.py                write fixtures + coverage.json
  gen_unicorn_state_machine_fixtures.py --timing N     time loop() on the same inputs, N repeats

Inputs are open-loop: the car and obstacles follow a script and do not react to the output, so a
scenario is pure data (the "ticks" list), replayed identically by Python and by the Rust test.
calc_vel_profile is the real function; each call is recorded, and the Rust side replays the output
after checking its inputs, because vel_planner is ported separately.
"""
import argparse
import json
import math
import os
import random
import shutil
import struct
import sys
import tempfile
import time
import types

sys.dont_write_bytecode = True  # the stack is the comparison baseline: leave no __pycache__ in it

import numpy as np
import yaml

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
URS = os.path.join(ROOT, "unicorn-racing-stack")
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "fixtures", "state_machine")
ST_FILE = os.path.join(URS, "state_machine/state_machine/state_transitions.py")
NODE_FILE = os.path.join(URS, "state_machine/state_machine/state_machine_node.py")
STATES_FILE = os.path.join(URS, "state_machine/state_machine/states.py")
T0_NS = 1000 * 10**9
TICK_NS = 12_500_000  # 80 Hz

# ------------------------------------------------------------------------------------- stubs
class Auto:
    """Attribute bag that grows nested bags on demand (Marker & co)."""
    SPHERE = 2
    DELETEALL = 3
    TEXT_VIEW_FACING = 9

    def __init__(self, **kw):
        self.__dict__.update(kw)

    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        v = Auto()
        object.__setattr__(self, name, v)
        return v


class Stamp:
    __slots__ = ("sec", "nanosec")

    def __init__(self, ns=0):
        self.sec = ns // 10**9
        self.nanosec = ns % 10**9


class Header:
    __slots__ = ("stamp", "frame_id")

    def __init__(self, ns=0):
        self.stamp = Stamp(ns)
        self.frame_id = ""


class Wpnt:
    __slots__ = ("id", "s_m", "d_m", "x_m", "y_m", "d_right", "d_left", "psi_rad", "kappa_radpm", "vx_mps", "ax_mps2")

    def __init__(self, row):
        (self.id, self.s_m, self.d_m, self.x_m, self.y_m, self.d_right, self.d_left,
         self.psi_rad, self.kappa_radpm, self.vx_mps, self.ax_mps2) = row


class WpntArray:
    def __init__(self):
        self.header = Header()
        self.wpnts = []


class Msg:
    def __init__(self, **kw):
        self.__dict__.update(kw)


NOW = {"ns": T0_NS}
PUBLISHED = {}
OVERRIDES = {}
BOOT = []


class Publisher:
    def __init__(self, topic):
        self.topic = topic

    def publish(self, msg):
        PUBLISHED.setdefault(self.topic, []).append(msg)


class Logger:
    def info(self, *a, **k): pass
    def warn(self, *a, **k): pass
    def error(self, *a, **k): pass
    def debug(self, *a, **k): pass


LOGGER = Logger()


class Clock:
    def now(self):
        return self

    def to_msg(self):
        return Stamp(NOW["ns"])


CLOCK = Clock()


class Param:
    def __init__(self, name, type_=None, value=None):
        self.name, self.type_, self.value = name, type_, value


class Node:
    def __init__(self, name, **kw):
        self._params = dict(OVERRIDES)
        self._subs = {}
        self._on_set = []

    def has_parameter(self, n): return n in self._params
    def declare_parameter(self, n, default=None, descriptor=None): self._params.setdefault(n, default)
    def set_descriptor(self, n, d): pass
    def get_parameter(self, n): return Param(n, None, self._params[n])
    def add_on_set_parameters_callback(self, cb): self._on_set.append(cb)

    def set_parameters(self, ps):
        for cb in self._on_set:
            cb(ps)
        for p in ps:
            self._params[p.name] = p.value

    def create_subscription(self, typ, topic, cb, qos): self._subs[topic] = cb
    def create_publisher(self, typ, topic, qos): return Publisher(topic)
    def create_timer(self, period, cb): return Auto(timer_period_ns=int(period * 1e9))
    def get_clock(self): return CLOCK
    def get_logger(self): return LOGGER
    def destroy_node(self): pass


def _mod(name, **attrs):
    m = types.ModuleType(name)
    m.__dict__.update(attrs)
    sys.modules[name] = m
    return m


def install_stubs():
    def spin_once(node, timeout_sec=None):
        topic, msg = BOOT.pop(0)
        node._subs[topic](msg)

    Parameter = Param
    Parameter.Type = Auto(BOOL=1)
    rp = _mod("rclpy", ok=lambda: True, spin_once=spin_once, Parameter=Parameter,
              init=lambda **k: None, shutdown=lambda: None, spin=lambda n: None)
    rp.parameter = _mod("rclpy.parameter", Parameter=Parameter)
    rp.node = _mod("rclpy.node", Node=Node)
    rp.qos = _mod("rclpy.qos", QoSProfile=lambda **k: None)
    rp.parameter_event_handler = _mod(
        "rclpy.parameter_event_handler",
        ParameterEventHandler=lambda n: Auto(add_parameter_event_callback=lambda cb: None))
    _mod("rcl_interfaces")
    _mod("rcl_interfaces.msg",
         SetParametersResult=lambda **k: Auto(**k), ParameterDescriptor=lambda **k: None,
         ParameterType=Auto(PARAMETER_INTEGER=2, PARAMETER_DOUBLE=3, PARAMETER_STRING=4),
         FloatingPointRange=lambda **k: None, IntegerRange=lambda **k: None)
    _mod("std_msgs")
    _mod("std_msgs.msg", String=lambda **k: Msg(**k), Float32=lambda **k: Msg(**k),
         Float32MultiArray=Msg, Bool=lambda **k: Msg(**k))
    _mod("geometry_msgs")
    _mod("geometry_msgs.msg", PoseStamped=Msg)
    _mod("nav_msgs")
    _mod("nav_msgs.msg", Odometry=Msg)
    _mod("visualization_msgs")
    _mod("visualization_msgs.msg", Marker=Auto, MarkerArray=lambda: Msg(markers=[]))
    _mod("f110_msgs")
    _mod("f110_msgs.msg", ObstacleArray=Msg, OTWpntArray=WpntArray, WpntArray=WpntArray,
         BehaviorStrategy=lambda: Auto(trailing_targets=[], overtaking_targets=[]), PredictionArray=Msg, Wpnt=Wpnt)
    _mod("ament_index_python")
    _mod("ament_index_python.packages", get_package_share_directory=lambda n: SHARE[n])
    sys.path[:0] = [os.path.join(URS, "state_machine"),
                    os.path.join(URS, "race_utils/f110_utils/libs/vel_planner")]


SHARE = {}
install_stubs()
import transforms3d  # noqa: E402  (real)
from state_machine import state_machine_node as smn  # noqa: E402
from state_machine.states_types import StateType  # noqa: E402

# Every `return` in state_transitions.py, by line number. Checked against the file at startup, and
# the same numbering is on the Rust `TransitionSite` enum.
SITES = {
    51: "REC_HOLD", 63: "TR_FTG", 73: "OT_HOLD_ENEMY", 76: "OT_HOLD_TTL", 88: "START_HOLD",
    104: "FTG_GB", 110: "FTG_REC", 113: "FTG_OT", 115: "FTG_HOLD",
    124: "NO_GB", 128: "NO_REC", 130: "NO_LOST",
    136: "OB_GB", 158: "OB_REC", 161: "OB_OT", 164: "OB_TR_CLOSE", 166: "OB_TR_REC",
    168: "OB_TR_GBFREE", 170: "OB_TR_GBBLOCKED",
}
_lines = open(ST_FILE).read().split("\n")
for _ln in SITES:
    assert _lines[_ln - 1].strip().startswith("return StateType"), (_ln, _lines[_ln - 1])
assert sum(l.strip().startswith("return StateType.") and "<" not in l for l in _lines) == len(SITES)
NO = ["NO_GB", "NO_REC", "NO_LOST"]
OB = ["OB_GB", "OB_REC", "OB_OT", "OB_TR_CLOSE", "OB_TR_REC", "OB_TR_GBFREE", "OB_TR_GBBLOCKED"]
FEASIBLE = {
    "GB_TRACK": NO + OB,
    "RECOVERY": ["REC_HOLD"] + NO + OB,
    "TRAILING": ["TR_FTG"] + NO + OB,
    "OVERTAKE": ["OT_HOLD_ENEMY", "OT_HOLD_TTL"] + NO + OB,
    "START": ["START_HOLD"] + NO + OB,
    "FTGONLY": NO + ["FTG_GB", "FTG_REC", "FTG_OT", "FTG_HOLD"],
}

# --------------------------------------------------------------------------------- track/paths
_raw = json.load(open(os.path.join(URS, "stack_master/maps/f/global_waypoints.json")))
GB_RAW = _raw["global_traj_wpnts_iqp"]["wpnts"]
FIELDS = ["id", "s_m", "d_m", "x_m", "y_m", "d_right", "d_left", "psi_rad", "kappa_radpm", "vx_mps", "ax_mps2"]
GB_ROWS = [[w[f] for f in FIELDS] for w in GB_RAW]
GB = GB_ROWS[:-1]
TRACK = GB_ROWS[-1][1]
NG = len(GB)
_x = np.array([r[3] for r in GB]); _y = np.array([r[4] for r in GB])
_tx = np.roll(_x, -1) - np.roll(_x, 1); _ty = np.roll(_y, -1) - np.roll(_y, 1)
_tn = np.hypot(_tx, _ty); NX = (-_ty / _tn).tolist(); NY = (_tx / _tn).tolist()


def s_to_idx(s):
    return int(s % TRACK / TRACK * NG) % NG


def pos(s, d):
    i = s_to_idx(s)
    return GB[i][3] + d * NX[i], GB[i][4] + d * NY[i]


class Paths:
    def __init__(self):
        self.table, self.keys = [], {}

    def get(self, idx, n, d0, d1, ramp):
        key = (idx, n, round(d0, 3), round(d1, 3), ramp)
        if key not in self.keys:
            rows = []
            for i in range(n):
                g = GB[(idx + i) % NG]
                k = min(i / ramp, 1.0) if ramp else 1.0
                d = d0 + (d1 - d0) * k
                j = (idx + i) % NG
                rows.append([i, round(g[1], 5), round(d, 5), round(g[3] + d * NX[j], 5), round(g[4] + d * NY[j], 5),
                             round(g[5], 4), round(g[6], 4), round(g[7], 5), round(g[8], 5), round(g[9], 5),
                             round(g[10], 5)])
            self.keys[key] = len(self.table)
            self.table.append(rows)
        return self.keys[key]


def obstacle(oid, s, d, vs=0.0, static=False, size=0.3):
    x, y = pos(s, d)
    return dict(id=oid, s_start=s - size / 2, s_end=s + size / 2, x_m=x, y_m=y, s_center=s, d_center=d,
                size=size, vs=vs, is_static=static)


OT_ON = {"n_sectors": 1, "ot_sector_begin": 0.5, "Overtaking_sector0": {"start": 0, "end": 778, "ot_flag": True}}
OT_OFF = {"n_sectors": 1, "ot_sector_begin": 0.5, "Overtaking_sector0": {"start": 0, "end": 778, "ot_flag": False}}
SPEED_NONE = {"n_sectors": 1, "Sector0": {"start": 0, "end": 778, "only_FTG": False}}


class Script:
    """Open-loop scenario builder. Each `run(n)` appends n ticks."""

    def __init__(self, name, ot=OT_OFF, speed=SPEED_NONE, params=None, real_vel=True, s=10.0, vs=2.0, snap_every=1):
        self.name, self.ot, self.speed = name, ot, speed
        self.params = dict(params or {})
        self.real_vel = real_vel
        self.snap_every = snap_every
        self.paths = Paths()
        self.ticks = []
        self.ns = T0_NS
        self.s, self.d, self.vs, self.dd = s, 0.0, vs, 0.0
        self.obs, self.pending, self.planners, self.pred, self.quant = [], [], {}, None, 10
        self.boot_s = s
        self.overtake_path = self.paths.get(0, NG, 0.5, 0.5, 0)
        self.publish_obs = True

    # planners: kind in recovery, blended, avoid, static
    def planner(self, kind, on=True, ahead=0, n=60, d1=0.0, ramp=20, d0=None, stale=0.0, period=1, fixed=None, empty=False):
        if on:
            self.planners[kind] = dict(ahead=ahead, n=n, d1=d1, ramp=ramp, d0=d0, stale=stale, period=period,
                                       fixed=fixed, empty=empty)
        else:
            self.planners.pop(kind, None)
        return self

    def event(self, **e):
        self.pending.append(e)
        return self

    def set_param(self, name, value):
        return self.event(cb="set_param", name=name, value=value)

    def publish_path(self, kind, idx, n, d0, d1, ramp, stale=0.0):
        pid = self.paths.get(idx, n, d0, d1, ramp)
        self.event(cb=kind, path=pid, stamp=self.ns + TICK_NS - int(stale * 1e9))

    def run(self, n, **kw):
        for k, v in kw.items():
            setattr(self, k, v)
        for _ in range(n):
            self.tick()
        return self

    def idx_here(self, ahead=0):
        i = s_to_idx(self.s) + ahead
        return ((i // self.quant) * self.quant) % NG

    def tick(self):
        self.ns += TICK_NS
        self.s = (self.s + self.vs * TICK_NS * 1e-9) % TRACK
        self.d += self.dd
        k = len(self.ticks)
        ev = self.pending
        self.pending = []
        x, y = pos(self.s, self.d)
        ev.append(dict(cb="odom", x=x, y=y, yaw=GB[s_to_idx(self.s)][7]))
        ev.append(dict(cb="frenet", s=self.s, d=self.d, vs=self.vs))
        for o in self.obs:
            if o["vs"] and not o["is_static"]:
                s2 = (o["s_center"] + o["vs"] * TICK_NS * 1e-9) % TRACK
                o.update(obstacle(o["id"], s2, o["d_center"], o["vs"], o["is_static"], o["size"]))
        if self.publish_obs:
            ev.append(dict(cb="obstacles", obs=[dict(o) for o in self.obs]))
        if self.pred is not None:
            ev.append(self.pred_event())
        for kind, p in self.planners.items():
            if k % p["period"]:
                continue
            stamp = self.ns - int(p["stale"] * 1e9)
            if p["empty"]:
                ev.append(dict(cb=kind, path=None, stamp=stamp))
                continue
            idx = p["fixed"] if p["fixed"] is not None else self.idx_here(p["ahead"])
            d0 = round(self.d, 1) if p["d0"] is None else p["d0"]
            pid = self.paths.get(idx, p["n"], d0, p["d1"], p["ramp"])
            ev.append(dict(cb=kind, path=pid, stamp=stamp))
        self.ticks.append(dict(ns=self.ns, ev=ev))

    def pred_event(self):
        oid, n, ds, d, dt = self.pred
        o = next((o for o in self.obs if o["id"] == oid), None)
        s0 = o["s_center"] if o else self.s
        return dict(cb="pred", id=oid, dt=dt, preds=[[(s0 + i * ds) % TRACK, d] for i in range(n)])

    def fixture_config(self):
        return dict(params=self.params, real_vel=self.real_vel, boot_s=self.boot_s,
                    overtake_path=self.overtake_path, speed_yaml=None, ot_yaml=None)


def ros_yaml(root, d):
    return yaml.safe_dump({root: {"ros__parameters": d}}, sort_keys=False)


# ------------------------------------------------------------------------------------- replay
def mk_wpnts(rows):
    return [Wpnt(r) for r in rows]


def mk_array(rows, stamp_ns):
    m = WpntArray()
    m.header = Header(stamp_ns)
    m.wpnts = mk_wpnts(rows) if rows else []
    return m


def fnv_words(words, h=0xcbf29ce484222325):
    for w in words:
        h = ((h ^ w) * 0x100000001b3) & 0xFFFFFFFFFFFFFFFF
    return h


def bits(values):
    arr = np.asarray(values, dtype=np.float64) + 0.0  # -0.0 + 0.0 == 0.0, matches Rust
    arr = np.where(np.isnan(arr), np.nan, arr)
    return arr.tobytes()


def fnv_floats(values, h=0xcbf29ce484222325):
    return fnv_words(struct.unpack(f"<{len(values)}Q", bits(values)), h) if len(values) else h


def hash_wpnts(wpnts):
    vals = []
    for w in wpnts:
        # Not ax_mps2: it divides by a segment length from np.linalg.norm, whose BLAS dot product can
        # differ from a plain sum by one ulp. Compared separately, with a tolerance.
        vals.extend((float(w.id), w.s_m, w.d_m, w.x_m, w.y_m, w.d_right, w.d_left, w.psi_rad, w.kappa_radpm,
                     w.vx_mps))
    return fnv_floats(vals)


def enc(v):
    """JSON-safe, with NaN/inf as strings."""
    if isinstance(v, dict):
        return {k: enc(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [enc(x) for x in v]
    if isinstance(v, (np.floating, float)):
        v = float(v)
        return v if math.isfinite(v) else ("nan" if v != v else ("inf" if v > 0 else "-inf"))
    if isinstance(v, np.integer):
        return int(v)
    if isinstance(v, np.bool_):
        return bool(v)
    return v


class Coverage:
    def __init__(self):
        self.pairs, self.lines, self.overrides, self.start_cb, self.raw_pairs = {}, set(), {}, {}, {}


class Replay:
    def __init__(self, script_cfg, paths, record=True, cov=None):
        self.paths, self.record, self.cov = paths, record, cov
        self.tmp = tempfile.mkdtemp(prefix="sm_share_")
        self.vel_calls, self.vel_table, self.vel_keys = [], [], {}
        self.last_ax = None
        self.marker_seen = set()
        cfg = script_cfg
        sm = os.path.join(self.tmp, "stack_master")
        os.makedirs(os.path.join(sm, "maps", "scn"))
        os.makedirs(os.path.join(sm, "config"))
        os.symlink(os.path.join(URS, "stack_master/config/CAR"), os.path.join(sm, "config/CAR"))
        shutil.copy(os.path.join(URS, "stack_master/config/state_machine_params.yaml"), os.path.join(sm, "config"))
        with open(os.path.join(sm, "maps/scn/speed_scaling.yaml"), "w") as f:
            f.write(cfg["speed_yaml"])
        with open(os.path.join(sm, "maps/scn/ot_sectors.yaml"), "w") as f:
            f.write(cfg["ot_yaml"])
        SHARE.clear()
        SHARE.update(state_machine=os.path.join(URS, "state_machine"), stack_master=sm)
        base = yaml.safe_load(open(os.path.join(URS, "stack_master/config/state_machine_params.yaml")))
        OVERRIDES.clear()
        OVERRIDES.update(base["state_machine"]["ros__parameters"])
        OVERRIDES["map"] = "scn"
        OVERRIDES.update(cfg["params"])
        if not cfg["real_vel"]:
            OVERRIDES["racecar_version"] = "NO_SUCH_CAR"  # exercises the "ini not found" fallback
        NOW["ns"] = T0_NS
        s = cfg["boot_s"]
        x, y = pos(s, 0.0)
        odom = self.mk_odom(x, y, GB[s_to_idx(s)][7])
        BOOT.clear()
        BOOT.extend([("/car_state/odom", odom),
                     ("/global_waypoints_scaled", mk_array(GB_ROWS, T0_NS)),
                     ("/global_waypoints/overtaking", mk_array(paths[cfg["overtake_path"]], T0_NS))])
        smn.calc_vel_profile = self.wrap_vel(smn.calc_vel_profile) if record else ORIG_VEL
        self.node = smn.StateMachine()
        if record:
            self.raw = None
            self.wrap_transitions()
        self.dispatch = self.make_dispatch()

    def mk_odom(self, x, y, yaw):
        q = transforms3d.euler.euler2quat(0.0, 0.0, yaw)
        return Msg(pose=Msg(pose=Msg(position=Msg(x=x, y=y), orientation=Msg(w=q[0], x=q[1], y=q[2], z=q[3]))))

    def wrap_vel(self, fn):
        real = ORIG_VEL

        def rec(**kw):
            out = real(**kw)
            key = (fnv_floats(kw["kappa"].tolist()), fnv_floats(kw["el_lengths"].tolist()), float(kw["v_start"]),
                   float(kw["v_end"]), float(kw["ax_max_machines"][0, 1] / self.node.ax_max_machines[0, 1]))
            if key not in self.vel_keys:
                self.vel_keys[key] = len(self.vel_table)
                self.vel_table.append(dict(kappa=kw["kappa"].tolist(), el=kw["el_lengths"].tolist(),
                                           vx=[float(x) for x in out]))
            self.vel_calls.append([f"{key[0]:016x}", key[2], key[3], key[4], self.vel_keys[key]])
            return out
        return rec

    def wrap_transitions(self):
        for k, fn in list(self.node.state_transitions.items()):
            def wrapped(sm, fn=fn):
                r = fn(sm)
                self.raw = r
                return r
            self.node.state_transitions[k] = wrapped

    def make_dispatch(self):
        n = self.node
        paths = self.paths

        def path_msg(e):
            return mk_array(paths[e["path"]] if e["path"] is not None else None, e["stamp"])
        return {
            "odom": lambda e: n.odom_cb(self.mk_odom(e["x"], e["y"], e["yaw"])),
            "frenet": lambda e: n.frenet_pose_cb(Msg(
                pose=Msg(pose=Msg(position=Msg(x=e["s"], y=e["d"]))), twist=Msg(twist=Msg(linear=Msg(x=e["vs"]))))),
            "obstacles": lambda e: n.obstacle_perception_cb(Msg(obstacles=[self.mk_obs(o) for o in e["obs"]])),
            "pred": lambda e: n.obstacle_prediction_cb(Msg(id=e["id"], dt=e["dt"], predictions=[
                Msg(pred_s=p[0], pred_d=p[1]) for p in e["preds"]])),
            "recovery": lambda e: n.recovery_wpnts_cb(path_msg(e)),
            "blended": lambda e: n.ot_blended_recovery_cb(path_msg(e)),
            "avoid": lambda e: n.avoidance_cb(path_msg(e)),
            "static": lambda e: n.static_avoidance_cb(path_msg(e)),
            "start": lambda e: n.start_wpnts_cb(path_msg(e)),
            "save_start": lambda e: n.save_start_traj_cb(Msg(data=True)),
            "overtake": lambda e: n.overtake_cb(path_msg(e)),
            "vesc": lambda e: n.vesc_state_cb(Msg(state=Msg(voltage_input=e["v"]))),
            "set_param": lambda e: n.set_parameters([Param(e["name"], None, e["value"])]),
            "sector": lambda e: n._sector_param_event_cb(Msg(
                node=e["node"], new_parameters=[],
                changed_parameters=[Msg(name=e["name"], value=self.param_value(e["value"]))])),
            "gb": lambda e: n.glb_wpnts_cb(mk_array(
                [r[:9] + [r[9] * e.get("scale", 1.0), r[10]] for r in GB_ROWS], e["stamp"])),
            "og": lambda e: n.glb_wpnts_og_cb(Msg(wpnts=[Msg(vx_mps=e["vx_max"]), Msg(vx_mps=1.0)])),
            "ego": lambda e: n.ego_prediction_cb(Msg(predictions=[Msg()] * e["n"])),
            "merger": lambda e: n.merger_cb(Msg(data=e["data"])),
            "force_trailing": lambda e: n.force_trailing_cb(Msg(data=e["data"])),
            "fail_trailing": lambda e: n.fail_trailing_cb(Msg(data=e["data"])),
        }

    @staticmethod
    def param_value(v):
        if isinstance(v, bool):
            return Msg(type=1, bool_value=v)
        return Msg(type=3, double_value=float(v))

    @staticmethod
    def mk_obs(o):
        return Msg(**o)

    # ----- one tick
    def apply(self, tick):
        NOW["ns"] = tick["ns"]
        for e in tick["ev"]:
            self.dispatch[e["cb"]](e)

    def run_record(self, ticks, snap_every):
        out = []
        cov = self.cov
        cur = {"site": None}

        def local(frame, event, arg):
            fn = frame.f_code.co_filename
            if event == "line":
                cov.lines.add((fn, frame.f_lineno))
            elif event == "return" and fn == ST_FILE and isinstance(arg, tuple) and cur["site"] is None:
                cur["site"] = frame.f_lineno
            return local

        def tracer(frame, event, arg):
            if frame.f_code.co_filename in (ST_FILE, NODE_FILE, STATES_FILE):
                return local
            return None

        for k, tick in enumerate(ticks):
            before = self.node.cur_state.name
            sys.settrace(tracer)
            try:
                self.apply(tick)
                prev = self.node.cur_state.name
                PUBLISHED.clear()
                self.raw = None
                cur["site"] = None
                self.node.loop()
            except Exception as ex:  # the node would die here; the Rust port must report an error instead
                sys.settrace(None)
                out.append(dict(exception=type(ex).__name__))
                break
            finally:
                sys.settrace(None)
            if prev == "START" and (before != "START" or any(e["cb"] == "save_start" for e in tick["ev"])):
                cov.start_cb[before] = cov.start_cb.get(before, 0) + 1
            rec = self.tick_record(prev, cur["site"], k % snap_every == 0)
            out.append(rec)
            if self.raw is None:
                ov = "force" if self.node.force_gbtrack_state else "ftg"
                cov.overrides[(prev, ov)] = cov.overrides.get((prev, ov), 0) + 1
            else:
                key = (prev, SITES[cur["site"]])
                cov.pairs[key] = cov.pairs.get(key, 0) + 1
        return out

    def tick_record(self, prev, site, with_snap):
        n = self.node
        bs = PUBLISHED["behavior_strategy"][-1]
        wp = PUBLISHED["local_waypoints"][-1].wpnts
        snap = json.loads(PUBLISHED["/state_machine/debug"][-1].data)
        rec = dict(
            pv=prev, st=PUBLISHED["state_machine"][-1].data, raw_st=snap["state"], src=snap["src"],
            raw=None if self.raw is None else [self.raw[0].name, self.raw[1].name],
            site=site,
            ot=[int(o.id) for o in bs.overtaking_targets], tr=[int(o.id) for o in bs.trailing_targets],
            n=len(wp), h=f"{hash_wpnts(wp):016x}",
            f=float(wp[0].s_m) if wp else None, l=float(wp[-1].s_m) if wp else None,
            otc=[m.data for m in PUBLISHED.get("/ot_section_check", [])],
            low="/emergency_marker" in PUBLISHED,
            pub_start="/save_start_traj" in PUBLISHED,
            ttl=n.overtaking_ttl_count, ftg=n.ftg_counter, grace=n._blended_grace_count,
            static=bool(n.static_overtaking_mode), frozen=bool(n.cur_recovery_wpnts.frozen),
            max_speed=float(n.max_speed), force_trailing=bool(n.force_trailing),
            ttl_thr=n.overtaking_ttl_count_threshold, ftg_thr=float(n.ftg_timer_sec * n.rate_hz),
        )
        # /state_marker, once per state per scenario: position, then colour.
        if rec["st"] not in self.marker_seen:
            self.marker_seen.add(rec["st"])
            m = PUBLISHED["/state_marker"][-1]
            c = [getattr(m.color, k) for k in "rgba"]
            rec["mk"] = [float(m.pose.position.x), float(m.pose.position.y)] + [
                float(v) if isinstance(v, (int, float)) else 0.0 for v in c]
        ax = [float(w.ax_mps2) for w in wp]
        if ax != self.last_ax:
            rec["ax"] = ax   # stored only when it changes, to keep fixtures small
            self.last_ax = ax
        if with_snap:
            rec["snap"] = enc(snap)
        return rec

    def cleanup(self):
        shutil.rmtree(self.tmp, ignore_errors=True)


ORIG_VEL = smn.calc_vel_profile

# ---------------------------------------------------------------------------------- scenarios
def sc_start():
    s = Script("start", real_vel=True, vs=0.0)
    s.run(3)
    idx = s.idx_here()
    s.publish_path("start", idx, 60, 0.0, 0.0, 0)
    s.run(2)
    s.set_param("save_start_traj", True).run(1)
    s.event(cb="save_start").run(1)            # /save_start_traj loops back to the node
    s.run(10, vs=2.0)                          # START hold, sliced
    s.run(260)                                 # runs off the tail: START -> GB_TRACK
    # again, and blocked by an obstacle on the path
    s.pending = []
    idx = s.idx_here()
    s.publish_path("start", idx, 60, 0.0, 0.0, 0)
    s.run(1)
    s.event(cb="save_start").run(20)
    s.obs = [obstacle(5, s.s + 1.0, 0.0, 0.0, True)]
    s.run(40)                                  # START -> TRAILING (start not free)
    s.obs = []
    s.run(10)
    # start path lost because the car is off it -> LOSTLINE
    idx = s.idx_here()
    s.publish_path("start", idx, 60, 0.0, 0.0, 0)
    s.run(1)
    s.event(cb="save_start").run(10)
    s.d = 1.0
    s.run(20)
    s.d = 0.0
    s.run(10)
    # off the start path with a fresh recovery path -> RECOVERY
    idx = s.idx_here()
    s.publish_path("start", idx, 60, 0.0, 0.0, 0)
    s.run(1)
    s.event(cb="save_start").run(10)
    s.d = 0.8
    s.planner("recovery", d1=0.0, ramp=40).run(10)
    s.planner("recovery", on=False)
    s.d = 0.0
    s.run(10)
    return s


def sc_gb_lostline_recovery():
    s = Script("gb_lostline_recovery", vs=3.0, real_vel=True)
    s.run(60)                                  # GB_TRACK
    s.run(40, dd=0.015)                        # drift to 0.6 m, nothing to recover on: LOSTLINE
    s.dd = 0.0
    s.run(30)
    s.planner("recovery", d1=0.0, ramp=30, period=2).run(40)  # RECOVERY
    s.run(80, dd=-0.01)                        # converge; REC -> GB below 0.05 m
    s.dd = 0.0
    s.d = 0.0
    s.run(40)
    s.d = 0.3
    s.run(30)                                  # GB_TRACK keeps tracking while |d| < 0.4
    s.d = 0.0
    s.planner("recovery", on=False).run(10)
    return s


def sc_trailing_ftg():
    s = Script("trailing_ftg", vs=2.0, params={"ftg_active": True, "ftg_timer_sec": 0.5}, real_vel=False)
    s.run(20)
    s.obs = [obstacle(7, s.s + 4.0, 0.0, 2.0)]
    s.run(60)                                  # TRAILING on GB
    s.run(60, vs=0.05)                         # stopped behind it: FTG counter runs out -> FTGONLY
    s.obs[0]["vs"] = 0.0
    s.run(30)                                  # FTGONLY hold (publishes GB, see report)
    s.obs = []
    s.run(10, vs=1.0)                          # FTGONLY -> GB_TRACK via NonObstacle
    s.obs = [obstacle(7, s.s + 3.0, 0.0, 1.0)]
    s.run(10)
    s.run(60, vs=0.05)
    s.d = 0.2                                  # FTGONLY, recovery fresh and free -> RECOVERY
    s.obs = [obstacle(7, s.s + 3.0, 1.2, 0.0)]
    s.planner("recovery", d1=0.0).run(20)
    s.planner("recovery", on=False)
    s.d = 0.0
    s.obs = []
    s.run(10)
    return s


def sc_overtake():
    s = Script("overtake", ot=OT_ON, vs=3.0, params={"overtaking_ttl_sec": 0.5}, real_vel=True)
    s.run(20)
    s.obs = [obstacle(11, s.s + 3.5, 0.0, 1.0)]
    s.run(5)                                   # TRAILING first (no OT path yet)
    s.planner("avoid", ahead=0, d1=0.8, ramp=15, d0=0.0, period=2).planner("recovery", d1=0.0).run(10)  # -> OVERTAKE
    s.run(80, dd=0.008)                        # alongside
    s.dd = 0.0
    s.obs = []
    s.run(30)                                  # enemy gone -> TTL hold
    s.run(15)                                  # TTL expired -> leave OVERTAKE
    s.planner("avoid", on=False)
    s.planner("blended", d1=0.0, ahead=-20).planner("recovery", d1=0.0)
    s.run(40)
    s.run(120, dd=-0.006)
    s.dd = 0.0
    s.d = 0.0
    s.planner("blended", on=False).planner("recovery", on=False)
    s.run(20)
    return s


def sc_static():
    s = Script("static_obstacle", vs=2.0, real_vel=True)
    s.run(10)
    s.obs = [obstacle(21, s.s + 2.5, 0.0, 0.0, True, 0.4)]
    s.run(15)                                  # TRAILING behind static (OT sector off, no static path)
    s.planner("static", d1=0.9, ramp=10, d0=0.0, n=100).run(10)  # static overtake needs no OT sector
    s.run(60, dd=0.012)
    s.dd = 0.0
    s.run(40)
    s.planner("static", on=False)              # planner gone
    s.run(40)
    s.d = 0.0
    s.obs = []
    s.run(20)
    # static obstacle beyond the end of a short path: free check blocks it
    s.obs = [obstacle(22, s.s + 9.0, 1.3, 0.0, True, 0.2)]
    s.planner("static", d1=0.9, ramp=10, d0=0.0, n=30)
    s.run(30)
    # too fast for static overtaking
    s.planner("static", on=False)
    s.obs = []
    s.run(10, vs=4.0)
    s.obs = [obstacle(23, s.s + 2.5, 0.0, 0.0, True, 0.4)]
    s.planner("static", d1=0.9, ramp=10, d0=0.0, n=100).run(20)
    return s


def sc_sectors_force():
    speed = {"n_sectors": 2, "Sector0": {"start": 150, "end": 170, "only_FTG": True},
             "Sector1": {"start": 171, "end": 778, "only_FTG": False}}
    ot = {"n_sectors": 2, "ot_sector_begin": 0.25, "Overtaking_sector0": {"start": 0, "end": 200, "ot_flag": True},
          "Overtaking_sector1": {"start": 201, "end": 778, "ot_flag": False}}
    s = Script("sectors_force", ot=ot, speed=speed, vs=2.0, s=13.0, real_vel=False)
    s.run(100)                                 # enters the FTG zone at s = 15 m, leaves past 17.1 m
    s.run(60)
    s.event(cb="sector", node="/speed_sector_tuner", name="Sector1.only_FTG", value=True).run(5)  # FTG zone live
    s.event(cb="sector", node="/speed_sector_tuner", name="Sector1.only_FTG", value=False).run(5)
    s.event(cb="sector", node="/other_node", name="Sector1.only_FTG", value=True).run(5)  # ignored
    s.event(cb="sector", node="/speed_sector_tuner", name="Sector9.only_FTG", value=True).run(2)  # beyond n_sectors
    s.obs = [obstacle(31, s.s + 3.0, 0.0, 1.0)]
    s.run(10)                                  # TRAILING
    s.set_param("force_GBTRACK", True).run(10)  # forced, overrides everything
    s.set_param("force_GBTRACK", False).run(10)
    s.event(cb="sector", node="/ot_sector_tuner", name="Overtaking_sector1.ot_flag", value=True).run(2)
    s.event(cb="sector", node="/ot_sector_tuner", name="ot_sector_begin", value=0.75).run(2)
    s.event(cb="vesc", v=10.5).run(3)          # low battery marker
    s.event(cb="vesc", v=12.0).run(3)
    s.obs = []
    s.set_param("gb_ego_width_m", 0.1).run(3)
    s.d = 0.2
    s.run(5)                                   # 0.2 m is now off the raceline
    s.set_param("gb_ego_width_m", 0.4).run(3)
    s.d = 0.0
    s.set_param("interest_horizon_m", 1.0)
    s.obs = [obstacle(32, s.s + 3.0, 0.0, 0.0)]
    s.run(5)                                   # out of the interest horizon now
    s.set_param("interest_horizon_m", 20.0)
    s.set_param("overtake_min_closing_mps", 1.0)
    s.set_param("rate", 40)                    # does not reach node.rate_hz, see report
    s.set_param("ftg_active", True)
    s.set_param("overtaking_ttl_sec", 1.0)
    s.set_param("use_force_trailing", True)
    s.set_param("save_params", True)
    s.run(3)
    return s


def sc_blended_gate():
    """Regression for 'gate OT-blended recovery to post-OVERTAKE window'. The blended path starts 20
    indices behind plain recovery, so recovery.topic_s tells which one is the recovery source."""
    s = Script("blended_gate", ot=OT_OFF, vs=2.0, real_vel=False, params={"overtaking_ttl_sec": 0.25})
    s.run(5)
    s.d = 0.3
    s.obs = [obstacle(41, s.s + 3.0, 0.3, 1.5)]
    s.planner("recovery", d1=0.3, ramp=0, d0=0.3, ahead=0).planner("blended", d1=0.3, ramp=0, d0=0.3, ahead=-20)
    s.run(60)                                  # trailing; OVERTAKE never entered -> plain only
    s.event(cb="sector", node="/ot_sector_tuner", name="Overtaking_sector0.ot_flag", value=True)
    s.d = 0.0
    s.obs = [obstacle(41, s.s + 3.0, 0.0, 1.0)]
    s.planner("avoid", d1=0.8, ramp=15, d0=0.0)
    s.planner("recovery", on=False).planner("blended", on=False)
    s.run(40)                                  # -> OVERTAKE
    s.planner("avoid", on=False)
    s.obs = []
    s.d = 0.7
    s.planner("recovery", d1=0.0, ramp=60, d0=0.7).planner("blended", d1=0.7, ramp=0, d0=0.7, ahead=-20)
    s.run(60)                                  # OVERTAKE ends (ttl 0.25 s = 20 loops); blended inside the grace
    s.d = 0.0
    s.planner("recovery", on=False).planner("blended", on=False)
    s.run(10)
    return s


def sc_prediction():
    s = Script("prediction", ot=OT_ON, vs=3.0, real_vel=False)
    s.run(5)
    s.obs = [obstacle(51, s.s + 4.0, 0.0, 1.0)]
    s.pred = (51, 40, 0.05, 0.0, 0.05)
    s.planner("avoid", d1=0.8, ramp=15, d0=0.0)
    s.run(30)                                  # prediction away from the OT line in the ttc window: free
    s.pred = (51, 40, 0.05, 0.8, 0.05)
    s.run(30)                                  # prediction on the OT line: OT blocked, GB free
    s.pred = (51, 40, 0.05, 0.4, 0.05)
    s.run(30)                                  # prediction between the lines: both blocked -> TRAILING
    s.pred = (99, 40, 0.05, 0.8, 0.05)
    s.run(20)                                  # prediction for another id: falls to the no-prediction branch
    s.pred = None
    s.event(cb="pred", id=51, dt=0.0, preds=[]).run(10)
    s.event(cb="pred", id=51, dt=0.02, preds=[[(s.s + 4.0) % TRACK, 0.0]]).run(10)
    s.event(cb="pred", id=51, dt=0.0, preds=[[(s.s + 4.0) % TRACK, 0.0]]).run(5)  # dt 0 keeps previous dt
    s.obs = []
    s.event(cb="pred", id=51, dt=0.02, preds=[]).run(5)
    return s


def sc_prediction_window():
    """The OT free check looks only at predictions in [ttc/dt, tt0/dt). Each tick places the opponent on
    the OT line either just outside that window (free) or inside it (blocked), computed exactly as
    _check_free_frenet does, so a wrong window edge changes the decision."""
    length, max_s, dt, clip = 0.535, GB[-1][1], 0.05, 2.5
    s = Script("prediction_window", ot=OT_ON, vs=3.0, real_vel=False)
    s.run(5)
    s.obs = [obstacle(52, s.s + 4.0, 0.0, 1.0)]
    s.planner("avoid", d1=0.8, ramp=15, d0=0.0, n=100)

    def preds(blocked_inside):
        gap = (s.obs[0]["s_center"] - s.s) % max_s
        start, end = int((gap - length) / clip / dt), int((gap + 0.3 * length) / clip / dt)
        s0 = s.obs[0]["s_center"]
        off, on = -1.0, 0.8
        rows = []
        for i in range(60):
            inside = start <= i < end
            rows.append([s0, on if inside == blocked_inside else off])
        # One prediction on the raceline, before the window: the OT check skips it, while the global
        # check reads every prediction, so GB_TRACK stays blocked and the OT decision shows.
        assert start > 0
        rows[0] = [s0, 0.0]
        return rows

    def run(n, blocked_inside):
        for _ in range(n):
            # the obstacle and pose advance inside tick(), so compute for the coming tick
            ds, dob = s.vs * TICK_NS * 1e-9, s.obs[0]["vs"] * TICK_NS * 1e-9
            s.s += ds
            s.obs[0]["s_center"] += dob
            rows = preds(blocked_inside)
            s.s -= ds
            s.obs[0]["s_center"] -= dob
            s.event(cb="pred", id=52, dt=dt, preds=rows)
            s.tick()

    run(20, False)                             # on the line only outside the window: free -> OVERTAKE
    run(20, True)                              # on the line only inside it: blocked -> TRAILING
    run(20, False)
    return s


def sc_stale():
    s = Script("stale_caches", ot=OT_ON, vs=2.0, real_vel=False)
    s.run(5)
    s.obs = [obstacle(61, s.s + 3.0, 0.0, 1.0)]
    s.planner("avoid", d1=0.8, ramp=15, d0=0.0)
    s.run(20)                                  # OVERTAKE
    s.planner("avoid", empty=True, d1=0.8).run(10)  # planner outputs empty: hysteresis keeps it
    s.planner("avoid", on=False).run(60)
    s.run(600, vs=0.2)                         # hyst (6 s) and killing-timer (10 s) paths: 7.5 s here
    s.run(400)                                 # > 10 s
    s.obs = []
    s.run(10)
    s.d = 0.6
    s.planner("recovery", stale=0.5, d0=0.6).run(10)  # stale: not fresh
    s.planner("recovery", stale=0.0, d0=0.6).run(10)  # RECOVERY, frozen from now on
    s.planner("recovery", on=False).run(240)  # > 2 s planner silence while current source is exempt
    s.run(100, vs=2.0)                         # runs off the frozen tail
    s.d = 0.0
    s.obs = [obstacle(62, s.s + 3.0, 0.0, 0.0)]
    s.run(5)
    s.planner("avoid", d1=0.8, ramp=15, d0=0.0).run(5)
    s.planner("avoid", on=False)
    s.obs = []
    s.run(200)                                 # non-source cache expires after 2 s
    # NaN in an obstacle: comparisons fall through the same way on both sides
    bad = obstacle(63, s.s + 2.0, 0.0, 0.0)
    bad["d_center"] = float("nan")
    s.obs = [bad]
    s.run(5)
    bad2 = obstacle(64, s.s + 2.0, 0.0, 0.0)
    bad2["s_center"] = float("nan")
    s.obs = [bad2]
    s.run(5)
    s.obs = []
    s.event(cb="gb", stamp=s.ns).run(3)        # a repeated global message
    s.event(cb="gb", stamp=s.ns, scale=0.5).run(3)  # speed-scaled: local_wpnts must carry the new speeds
    s.event(cb="overtake", path=s.paths.get(5, 12, 0.2, 0.2, 0), stamp=s.ns).run(3)
    s.run(1, vs=0.0)
    return s


def sc_rare_edges():
    """Edges the other scenarios do not reach, all by outliving the 10 s killing timer on a frozen
    recovery path, plus the inputs nothing reads."""
    s = Script("rare_edges", ot=OT_ON, vs=0.1, params={"overtaking_ttl_sec": 0.25}, real_vel=True)
    s.event(cb="og", vx_max=3.0).event(cb="ego", n=2).event(cb="merger", data=[1.0, 2.0])
    s.event(cb="force_trailing", data=True).event(cb="fail_trailing", data=True)
    s.run(3)
    # RECOVERY -> killing timer -> TRAILING, GB free (obstacle clear of both lines)
    s.d = 0.6
    s.obs = [obstacle(81, s.s + 3.0, -1.3, 0.0)]
    s.planner("recovery", d1=0.6, ramp=0, d0=0.6, n=120, period=4)
    s.run(10)
    s.planner("recovery", on=False)
    s.run(830)                                 # past hyst (4 s) and killing (10 s)
    s.d = 0.0
    s.obs = []
    s.run(5)
    # same, with the obstacle on the raceline: GB blocked
    s.d = 0.6
    s.obs = [obstacle(82, s.s + 3.0, 0.0, 0.0)]
    s.planner("recovery", d1=0.6, ramp=0, d0=0.6, n=120, period=4)
    s.run(10)
    s.planner("recovery", on=False)
    s.run(830)
    s.d = 0.0
    s.obs = []
    s.run(5)
    # OVERTAKE ends with no recovery path, off the line and no obstacle -> LOSTLINE
    s.vs = 2.0
    s.obs = [obstacle(83, s.s + 3.0, 0.0, 1.0)]
    s.planner("avoid", d1=0.8, ramp=15, d0=0.0)
    s.run(10)
    s.d = 0.7
    s.obs = []
    s.planner("avoid", on=False)
    s.run(60)
    s.d = 0.0
    s.run(5)
    # OVERTAKE on the dynamic path; a second car blocks that path and the raceline stays blocked, so the
    # dynamic path is not sustained and the static planner takes over -> OVERTAKE again via ObstacleTransition
    s.obs = [obstacle(84, s.s + 3.0, 0.0, 0.0)]
    s.planner("avoid", d1=0.8, ramp=5, d0=0.0)
    s.run(10)
    s.obs = [obstacle(84, s.s + 2.0, 0.0, 0.0), obstacle(85, s.s + 3.0, 0.8, 0.0)]
    s.planner("static", d1=-0.9, ramp=5, d0=0.0)
    s.run(5)
    # force_GBTRACK while in OVERTAKE, then while in RECOVERY
    s.set_param("force_GBTRACK", True).run(2)
    s.set_param("force_GBTRACK", False).run(1)
    s.planner("avoid", on=False).planner("static", on=False)
    s.obs = []
    s.d = 0.7
    s.planner("recovery", d1=0.7, ramp=0, d0=0.7).run(40)
    s.set_param("force_GBTRACK", True).run(2)
    s.set_param("force_GBTRACK", False)
    s.planner("recovery", on=False)
    s.d = 0.0
    s.run(5)
    # planner output with too few points, and with a zero-length segment: velocities kept
    s.d = 0.6
    rows = [list(r) for r in s.paths.table[s.paths.get(s.idx_here(), 40, 0.6, 0.6, 0)]]
    rows[5][3:5] = rows[4][3:5]
    s.paths.table.append(rows)
    s.event(cb="recovery", path=len(s.paths.table) - 1, stamp=s.ns + TICK_NS).run(2)
    s.publish_path("recovery", s.idx_here(), 2, 0.6, 0.6, 0)
    s.run(2)
    s.d = 0.0
    s.run(3)
    return s


def sc_graph_based():
    """ot_planner outside spliner/sqp/lane_change uses the fixed overtaking line in the OVERTAKE state.
    In the node this has no subscription to feed it, so the callback is driven directly."""
    s = Script("graph_based", ot=OT_ON, vs=2.0, params={"ot_planner": "graph_based"}, real_vel=False)
    s.run(5)
    s.obs = [obstacle(71, s.s + 3.0, 0.0, 1.0)]
    s.planner("avoid", d1=0.8, ramp=15, d0=0.0)
    s.run(40)
    return s


def sc_nan_pose():
    s = Script("nan_pose", vs=1.0, real_vel=False)
    s.run(5)
    s.ticks.append(dict(ns=s.ns + TICK_NS, ev=[dict(cb="frenet", s=float("nan"), d=0.0, vs=1.0)]))
    return s


def sc_fuzz(seed, n_segments):
    rng = random.Random(seed)
    ot = {"n_sectors": 1, "ot_sector_begin": 0.5, "Overtaking_sector0": {"start": 0, "end": 778, "ot_flag": True}}
    speed = {"n_sectors": 2, "Sector0": {"start": 0, "end": 778, "only_FTG": False},
             "Sector1": {"start": 300, "end": 330, "only_FTG": False}}
    s = Script(f"fuzz_{seed}", ot=ot, speed=speed, vs=2.0, real_vel=False, snap_every=8,
               params={"ftg_active": True, "ftg_timer_sec": 0.5, "overtaking_ttl_sec": 0.25})
    s.quant = 20
    for _ in range(n_segments):
        s.d = rng.choice([0.0, 0.0, 0.0, 0.02, 0.1, 0.25, 0.6, 1.5])
        s.dd = rng.choice([0.0, 0.0, 0.0, -0.005, 0.005])
        s.vs = rng.choice([0.05, 0.05, 1.0, 2.9, 5.0])
        kind = rng.choice(["none", "none", "dyn_line", "dyn_line", "dyn_off", "static_line", "static_off", "far"])
        gap = rng.choice([1.0, 2.0, 3.0, 5.0, 8.0, 14.0, 18.0])
        if kind == "none":
            s.obs = []
        elif kind == "dyn_line":
            s.obs = [obstacle(rng.randint(1, 2), s.s + gap, 0.0, rng.choice([0.0, 1.0, 3.0]))]
        elif kind == "dyn_off":
            s.obs = [obstacle(1, s.s + gap, rng.choice([1.2, -1.2]), 1.0)]
        elif kind == "static_line":
            s.obs = [obstacle(3, s.s + gap, 0.0, 0.0, True, rng.choice([0.2, 0.5]))]
        elif kind == "static_off":
            s.obs = [obstacle(3, s.s + gap, rng.choice([1.3, -1.3]), 0.0, True, 0.2)]
        else:
            s.obs = [obstacle(4, s.s + gap, 0.0, 0.0, True), obstacle(1, s.s + gap + 0.5, 0.3, 1.0)]
        for kind_p, d1s in (("recovery", [0.0]), ("blended", [0.0]), ("avoid", [0.8, -0.8, 0.0]),
                            ("static", [0.9, -0.9, 0.0])):
            mode = rng.choice(["off", "off", "on", "on", "stale", "short", "empty"])
            s.planner(kind_p, on=False)
            if mode == "on":
                s.planner(kind_p, d1=rng.choice(d1s), ramp=15, n=rng.choice([40, 80]))
            elif mode == "stale":
                s.planner(kind_p, d1=rng.choice(d1s), ramp=15, stale=0.5)
            elif mode == "short":
                s.planner(kind_p, d1=rng.choice(d1s), ramp=5, n=8)
            elif mode == "empty":
                s.planner(kind_p, empty=True)
        r = rng.random()
        if r < 0.15:
            s.pred = (rng.choice([1, 2, 9]), 30, 0.05, rng.choice([0.0, 0.8, -0.8]), rng.choice([0.02, 0.05]))
        elif r < 0.3:
            s.pred = None
            s.event(cb="pred", id=1, dt=0.02, preds=[])
        r = rng.random()
        if r < 0.03:
            s.set_param("force_GBTRACK", True)
        elif r < 0.5:
            s.set_param("force_GBTRACK", False)
        r = rng.random()
        if r < 0.1:
            s.event(cb="sector", node="/ot_sector_tuner", name="Overtaking_sector0.ot_flag",
                    value=rng.random() < 0.3)
        elif r < 0.2:
            s.event(cb="sector", node="/ot_sector_tuner", name="Overtaking_sector0.ot_flag", value=True)
        r = rng.random()
        if r < 0.05:
            s.s = 31.0  # into Sector1
            s.event(cb="sector", node="/speed_sector_tuner", name="Sector1.only_FTG", value=True)
        elif r < 0.5:
            s.event(cb="sector", node="/speed_sector_tuner", name="Sector1.only_FTG", value=False)
        if rng.random() < 0.15:
            i = s.idx_here()
            s.publish_path("start", i, rng.choice([20, 60]), s.d, 0.0, 10)
            s.tick()
            s.event(cb="save_start")
        s.run(rng.choice([5, 15, 30, 60, 90]))
    s.dd = 0.0
    return s


SCENARIOS = [sc_start, sc_gb_lostline_recovery, sc_trailing_ftg, sc_overtake, sc_static, sc_sectors_force,
             sc_blended_gate, sc_prediction, sc_prediction_window, sc_stale, sc_rare_edges, sc_graph_based, sc_nan_pose,
             lambda: sc_fuzz(1, 120), lambda: sc_fuzz(2, 120), lambda: sc_fuzz(3, 120)]


def build(fn):
    s = fn()
    cfg = s.fixture_config()
    cfg["speed_yaml"] = ros_yaml("speed_sector_tuner", s.speed)
    cfg["ot_yaml"] = ros_yaml("ot_sector_tuner", s.ot)
    return s, cfg


def check_expectations(name, recs):
    """Each scripted scenario must actually do what its name claims."""
    good = [r for r in recs if "st" in r]
    seen = {r["st"] for r in good} | {r["raw_st"] for r in good}
    want = {
        "start": {"START", "GB_TRACK", "TRAILING", "LOSTLINE"},
        "gb_lostline_recovery": {"GB_TRACK", "LOSTLINE", "RECOVERY"},
        "trailing_ftg": {"TRAILING", "FTGONLY", "GB_TRACK", "RECOVERY"},
        "overtake": {"OVERTAKE", "TRAILING", "RECOVERY", "GB_TRACK"},
        "static_obstacle": {"OVERTAKE", "TRAILING", "GB_TRACK"},
        "sectors_force": {"FTGONLY", "TRAILING", "GB_TRACK"},
        "blended_gate": {"TRAILING", "OVERTAKE", "RECOVERY"},
        "prediction": {"OVERTAKE", "TRAILING"},
        "prediction_window": {"OVERTAKE", "TRAILING"},
        "stale_caches": {"OVERTAKE", "RECOVERY", "GB_TRACK"},
        "graph_based": {"OVERTAKE"},
    }.get(name, set())
    assert want <= seen, (name, "missing", want - seen, "seen", seen)
    if name == "nan_pose":
        assert recs[-1].get("exception") == "ValueError", recs[-1]
    if name == "blended_gate":
        # The fix under test: which source fed recovery_wpnts during each phase.
        def behind(r):
            return (r["snap"]["cur_s"] - r["snap"]["recovery"]["topic_s"]) % TRACK
        trailing = [r for r in good[:65] if r["st"] == "TRAILING" and r["snap"]["recovery"]["topic_s"] is not None]
        assert len(trailing) > 30, "no trailing phase"
        # A frozen recovery cache stops the source swapping, so topic_s legitimately falls behind then.
        # The source is chosen on messages that arrive unfrozen: the first one decides the held path.
        assert behind(trailing[0]) < 1.5, "blended used while trailing: the fix is not in effect"
        assert len({r["snap"]["recovery"]["cache_s"] for r in trailing}) == 1 or all(
            behind(r) < 1.5 for r in trailing if not r["frozen"])
        ot_idx = [i for i, r in enumerate(good) if r["st"] == "OVERTAKE"]
        assert ot_idx, "no OVERTAKE"
        after = [r for r in good[ot_idx[-1] + 1:] if r["src"] == "RECOVERY"]
        assert after and after[0]["grace"] > 0 and behind(after[0]) > 1.5, "blended not used in the grace window"


def run_all(selected=None):
    os.makedirs(OUT, exist_ok=True)
    cov = Coverage()
    manifest = []
    tot = 0
    for fn in SCENARIOS:
        s, cfg = build(fn)
        if selected and s.name not in selected:
            continue
        r = Replay(cfg, s.paths.table, record=True, cov=cov)
        recs = r.run_record(s.ticks, s.snap_every)
        check_expectations(s.name, recs)
        saved = None
        if "save_params" in json.dumps(s.ticks[-10:]):
            p = os.path.join(SHARE["stack_master"], "config/state_machine_params.yaml")
            saved = yaml.safe_load(open(p))
        doc = enc(dict(name=s.name, config=cfg, paths=s.paths.table, ticks=s.ticks,
                       vel_calls=r.vel_calls, vel_table=r.vel_table, expected=recs, saved_params=saved))
        path = os.path.join(OUT, f"{s.name}.json")
        with open(path, "w") as f:
            json.dump(doc, f, separators=(",", ":"), allow_nan=False)
        manifest.append(s.name)
        tot += len(recs)
        print(f"{s.name:24s} ticks={len(recs):5d} vel_calls={len(r.vel_calls):5d} "
              f"states={sorted({x.get('raw_st') for x in recs if 'st' in x})} {os.path.getsize(path)/1e6:.2f} MB")
        r.cleanup()
    if selected:
        return  # a partial run must not overwrite the manifest or the coverage of the full set
    common = dict(gb_rows=GB_ROWS, scenarios=manifest)
    with open(os.path.join(OUT, "common.json"), "w") as f:
        json.dump(common, f, separators=(",", ":"))
    write_coverage(cov, tot)


def write_coverage(cov, tot):
    feasible = [(p, x) for p, xs in FEASIBLE.items() for x in xs]
    hit = [k for k in feasible if k in cov.pairs]
    miss = [k for k in feasible if k not in cov.pairs]
    assert all(k in FEASIBLE and x in FEASIBLE[k] for k, x in cov.pairs), "edge outside the static table"
    src_lines = open(ST_FILE).read().split("\n")
    code_lines = code_line_numbers(ST_FILE)
    st_hit = {l for f, l in cov.lines if f == ST_FILE}
    node_hit = {l for f, l in cov.lines if f == NODE_FILE}
    node_code = {l for l in code_line_numbers(NODE_FILE) if 584 <= l <= 1720}  # after __init__, without setup
    states_hit = {l for f, l in cov.lines if f == STATES_FILE}
    states_code = code_line_numbers(STATES_FILE)
    c = dict(
        total_ticks=tot,
        pairs={f"{p}|{x}": cov.pairs.get((p, x), 0) for p, x in feasible},
        hit=len(hit), feasible=len(feasible), missed=[f"{p}|{x}" for p, x in miss],
        overrides={f"{p}|{o}": n for (p, o), n in sorted(cov.overrides.items())},
        start_entry_from=cov.start_cb,
        transition_lines=dict(covered=len(code_lines & st_hit), total=len(code_lines),
                              missing=sorted(code_lines - st_hit)),
        node_lines=dict(covered=len(node_code & node_hit), total=len(node_code),
                        missing=sorted(node_code - node_hit)),
        states_lines=dict(covered=len(states_code & states_hit), total=len(states_code),
                          missing=sorted(states_code - states_hit)),
    )
    with open(os.path.join(OUT, "coverage.json"), "w") as f:
        json.dump(c, f, indent=1)
    print(f"transition edges: {len(hit)}/{len(feasible)}; missed {c['missed']}")
    print("overrides:", c["overrides"])
    print("START entry from:", cov.start_cb)
    print("state_transitions.py lines:", c["transition_lines"])
    print("states.py lines:", c["states_lines"])
    print("node lines:", c["node_lines"]["covered"], "/", c["node_lines"]["total"])


def code_line_numbers(path):
    """Lines the tracer can report: from compiled code objects, minus def/class lines."""
    code = compile(open(path).read(), path, "exec")
    out, firsts = set(), set()

    def walk(c, top):
        if not top:
            firsts.add(c.co_firstlineno)
            for _, _, l in c.co_lines():
                if l is not None:
                    out.add(l)
        for k in c.co_consts:
            if isinstance(k, types.CodeType):
                walk(k, False)
    walk(code, True)
    return out - firsts


def timing(repeats, out_path, bare=False):
    res = {}
    for fn in SCENARIOS:
        s, cfg = build(fn)
        if s.name == "nan_pose":
            continue
        samples = []
        for _ in range(repeats):
            r = Replay(cfg, s.paths.table, record=False)
            if bare:  # without the debug JSON and every marker, to compare against the Rust step alone
                r.node._publish_debug = lambda wp: None
                r.node.visualize_state = lambda state: None
                r.node._pub_local_wpnts = lambda wp: None
            run = []
            for tick in s.ticks:
                r.apply(tick)
                PUBLISHED.clear()
                t0 = time.perf_counter_ns()
                r.node.loop()
                run.append(time.perf_counter_ns() - t0)
            r.cleanup()
            samples.append(run)
        res[s.name] = samples
    summary = {}
    allrep = []
    for name, sam in res.items():
        a = np.array(sam, dtype=np.float64)
        summary[name] = dict(ticks=a.shape[1], p50_us=[float(np.median(x)) / 1e3 for x in a],
                             p99_us=[float(np.percentile(x, 99)) / 1e3 for x in a],
                             max_us=[float(x.max()) / 1e3 for x in a])
        allrep.append(a)
    joined = np.concatenate(allrep, axis=1)
    summary["ALL"] = dict(ticks=joined.shape[1], p50_us=[float(np.median(x)) / 1e3 for x in joined],
                          p99_us=[float(np.percentile(x, 99)) / 1e3 for x in joined],
                          max_us=[float(x.max()) / 1e3 for x in joined],
                          mean_us=[float(x.mean()) / 1e3 for x in joined])
    print(json.dumps({k: {m: [round(v, 1) for v in vs] if isinstance(vs, list) else vs for m, vs in d.items()}
                      for k, d in summary.items()}, indent=0))
    if out_path:
        json.dump(summary, open(out_path, "w"), indent=1)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--timing", type=int, default=0)
    ap.add_argument("--timing-out", default=None)
    ap.add_argument("--bare", action="store_true")
    ap.add_argument("--only", nargs="*")
    a = ap.parse_args()
    if a.timing:
        timing(a.timing, a.timing_out, a.bare)
    else:
        run_all(a.only)
