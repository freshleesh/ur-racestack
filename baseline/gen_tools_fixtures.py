#!/usr/bin/env python3
"""Golden data for crates/unicorn-tools, produced by running the ORIGINAL Python code.

ROS is absent here, so rclpy and the message modules are stubbed through sys.modules, as
run_closed_loop.py does. Nothing under unicorn-racing-stack/ or creating_autonomous_car/ is written:
files go to a temporary directory. Run with baseline/.env/bin/python; writes baseline/fixtures/tools_*.json.
"""
import sys

sys.dont_write_bytecode = True  # the original trees are the comparison baseline; leave them untouched

import contextlib
import copy
import importlib.util
import io
import itertools
import json
import math
import os
import random
import shutil
import sys
import tempfile
import time as real_time
import types

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
URS = os.path.join(ROOT, "unicorn-racing-stack")
CAC = os.path.join(ROOT, "creating_autonomous_car")
OUT = os.path.join(HERE, "fixtures")
MAP_DIR = os.path.join(URS, "stack_master", "maps", "f")


def clean(o):
    """NaN and infinities are not JSON; the Rust side reads these strings back."""
    if isinstance(o, dict):
        return {k: clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [clean(v) for v in o]
    if isinstance(o, np.ndarray):
        return clean(o.tolist())
    if isinstance(o, (np.floating, float)):
        f = float(o)
        if math.isnan(f):
            return "nan"
        if math.isinf(f):
            return "inf" if f > 0 else "-inf"
        return f
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, (np.bool_,)):
        return bool(o)
    return o


def dump(name, data):
    path = os.path.join(OUT, f"tools_{name}.json")
    with open(path, "w") as f:
        json.dump(clean(data), f, separators=(",", ":"), allow_nan=False)
    print(f"{name}: {os.path.getsize(path) / 1e6:.2f} MB")


# ---------------------------------------------------------------------------- ROS stubs
class Stamp:
    def __init__(self, sec=0, nanosec=0):
        self.sec, self.nanosec = sec, nanosec


class Duration:
    def __init__(self, ns):
        self.nanoseconds = ns


class FakeTime:
    def __init__(self, ns=0):
        self.nanoseconds = ns

    def to_msg(self):
        return Stamp(*divmod(self.nanoseconds, 10 ** 9))

    def __sub__(self, o):
        return Duration(self.nanoseconds - o.nanoseconds)

    @staticmethod
    def from_msg(s):
        return FakeTime(s.sec * 10 ** 9 + s.nanosec)


class Clock:
    now_ns = 0

    def now(self):
        return FakeTime(Clock.now_ns)


class Logger:
    def __init__(self):
        self.lines = []

    def _log(self, m, **k):
        self.lines.append(str(m))

    info = warn = warning = error = debug = _log


class Pub:
    def __init__(self, topic=None):
        self.topic, self.msgs = topic, []

    def publish(self, m):
        self.msgs.append(copy.deepcopy(m))

    def get_subscription_count(self):
        return 1


class Param:
    def __init__(self, v):
        self.value = v

    def get_parameter_value(self):
        v = self.value
        return types.SimpleNamespace(bool_value=v, string_value=v, double_value=v, integer_value=v)


class Node:
    overrides = {}

    def __init__(self, name="node", allow_undeclared_parameters=False, automatically_declare_parameters_from_overrides=False):
        self._name = name
        self._parameters = {}
        self.pubs, self.subs, self.timers, self.services = {}, {}, [], {}
        self._logger = Logger()
        if automatically_declare_parameters_from_overrides:
            self._parameters.update(Node.overrides)

    def declare_parameter(self, name, default=None):
        self._parameters[name] = Node.overrides.get(name, default)
        return Param(self._parameters[name])

    def get_parameter(self, name):
        if name not in self._parameters:
            raise KeyError(name)
        return Param(self._parameters[name])

    def has_parameter(self, name):
        return name in self._parameters

    def set_descriptor(self, *a, **k):
        pass

    def set_parameters(self, ps):
        for p in ps:
            self._parameters[p.name] = p.value

    def add_on_set_parameters_callback(self, cb):
        self._set_cb = cb

    def get_logger(self):
        return self._logger

    def get_clock(self):
        return Clock()

    def create_publisher(self, typ, topic, qos=10):
        p = Pub(topic)
        self.pubs[topic] = p
        return p

    def create_subscription(self, typ, topic, cb, qos=10, **k):
        self.subs[topic] = cb
        return types.SimpleNamespace(topic=topic)

    def destroy_subscription(self, s):
        pass

    def create_timer(self, period, cb, **k):
        t = types.SimpleNamespace(period=period, cb=cb, destroy=lambda: None, cancel=lambda: None)
        self.timers.append(t)
        return t

    def destroy_timer(self, t):
        pass

    def create_service(self, typ, name, cb, **k):
        self.services[name] = cb

    def create_client(self, typ, name, **k):
        return types.SimpleNamespace(wait_for_service=lambda timeout_sec=0: True, service_is_ready=lambda: True, name=name)

    def destroy_node(self):
        pass


def module(name, **attrs):
    m = types.ModuleType(name)
    m.__dict__.update(attrs)
    m.__path__ = []
    sys.modules[name] = m
    return m


class Vec3:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = x, y, z


class Quat:
    def __init__(self, x=0.0, y=0.0, z=0.0, w=1.0):
        self.x, self.y, self.z, self.w = x, y, z, w


class Header:
    def __init__(self):
        self.stamp, self.frame_id = Stamp(), ""


class Pose:
    def __init__(self):
        self.position, self.orientation = Vec3(), Quat()


class PoseStamped:
    def __init__(self):
        self.header, self.pose = Header(), Pose()


class Twist:
    def __init__(self):
        self.linear, self.angular = Vec3(), Vec3()


class Odometry:
    def __init__(self):
        self.header = Header()
        self.child_frame_id = ""
        self.pose = types.SimpleNamespace(pose=Pose(), covariance=[0.0] * 36)
        self.twist = types.SimpleNamespace(twist=Twist())


class Drive:
    def __init__(self):
        self.steering_angle = self.steering_angle_velocity = self.speed = self.acceleration = self.jerk = 0.0


class AckermannDriveStamped:
    def __init__(self):
        self.header, self.drive = Header(), Drive()


class Joy:
    def __init__(self, axes=(), buttons=()):
        self.header, self.axes, self.buttons = Header(), list(axes), list(buttons)


class LaserScan:
    def __init__(self, angle_min=0.0, angle_increment=0.0, ranges=()):
        self.angle_min, self.angle_increment, self.ranges = angle_min, angle_increment, list(ranges)


class Scalar:
    def __init__(self, data=0.0):
        self.data = data


class Empty:
    pass


class Imu:
    def __init__(self):
        self.linear_acceleration, self.angular_velocity = Vec3(), Vec3()


class Wpnt:
    def __init__(self, **k):
        self.id = 0
        self.s_m = self.d_m = self.x_m = self.y_m = self.d_right = self.d_left = 0.0
        self.psi_rad = self.kappa_radpm = self.vx_mps = self.ax_mps2 = 0.0
        self.__dict__.update(k)


class WpntArray:
    def __init__(self, wpnts=None):
        self.header, self.wpnts = Header(), wpnts if wpnts is not None else []


class LapData:
    def __init__(self):
        self.header = Header()
        self.lap_count = 0
        self.lap_time = self.average_lateral_error_to_global_waypoints = self.max_lateral_error_to_global_waypoints = 0.0


class Marker:
    TEXT_VIEW_FACING, ADD, LINE_STRIP, SPHERE, ARROW, CYLINDER = 9, 0, 4, 2, 0, 3

    def __init__(self):
        self.header, self.pose, self.points = Header(), Pose(), []
        self.scale, self.color = Vec3(), types.SimpleNamespace(r=0.0, g=0.0, b=0.0, a=0.0)
        self.type = self.action = self.id = 0
        self.ns = self.text = ""


class MarkerArray:
    def __init__(self):
        self.markers = []


def quaternion_from_euler(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2), math.cos(y / 2), math.sin(y / 2)
    return [sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy]


def euler_from_quaternion(q):
    """transformations.py's quaternion_matrix + euler_from_matrix('sxyz'): tf_transformations is not
    installable here, so this is the published algorithm, not the package itself."""
    q = np.array(q, dtype=float)
    n = np.dot(q, q)
    if n < np.finfo(float).eps * 4.0:
        return 0.0, 0.0, 0.0
    q = q * math.sqrt(2.0 / n)
    q = np.outer(q, q)
    m00, m10 = 1.0 - q[1, 1] - q[2, 2], q[0, 1] + q[2, 3]
    cy = math.sqrt(m00 * m00 + m10 * m10)
    az = math.atan2(m10, m00) if cy > np.finfo(float).eps * 4.0 else 0.0
    return 0.0, 0.0, az


class Parameter:
    class Type:
        BOOL, DOUBLE = 1, 2

    def __init__(self, name, typ=None, value=None):
        self.name, self.value = name, value


rclpy = module("rclpy", init=lambda **k: None, ok=lambda: True, shutdown=lambda: None, spin=lambda n: None,
               Parameter=Parameter, Future=object, create_node=lambda n: Node(n))
rclpy.spin_until_future_complete = lambda node, fut, timeout_sec=None: None
rclpy.time = module("rclpy.time", Time=FakeTime)
rclpy.node = module("rclpy.node", Node=Node)
rclpy.parameter = module("rclpy.parameter", Parameter=Parameter)
qos = module("rclpy.qos", qos_profile_sensor_data=10, QoSProfile=lambda **k: 10, ReliabilityPolicy=types.SimpleNamespace(RELIABLE=1, BEST_EFFORT=2),
             DurabilityPolicy=types.SimpleNamespace(TRANSIENT_LOCAL=1, VOLATILE=2), HistoryPolicy=types.SimpleNamespace(KEEP_LAST=1),
             QoSReliabilityPolicy=types.SimpleNamespace(RELIABLE=1, BEST_EFFORT=2), QoSHistoryPolicy=types.SimpleNamespace(KEEP_LAST=1))
rclpy.qos = qos
module("rclpy.executors", MultiThreadedExecutor=object)
module("rclpy.callback_groups", ReentrantCallbackGroup=lambda: None)
module("sensor_msgs"); module("sensor_msgs.msg", Joy=Joy, LaserScan=LaserScan, Imu=Imu)
module("nav_msgs"); module("nav_msgs.msg", Odometry=Odometry, Path=lambda: types.SimpleNamespace(header=Header(), poses=[]), OccupancyGrid=object)
module("std_msgs"); module("std_msgs.msg", Bool=Scalar, Float32=Scalar, Float64=Scalar, Empty=Empty, String=Scalar, Int32MultiArray=Scalar)
module("ackermann_msgs"); module("ackermann_msgs.msg", AckermannDriveStamped=AckermannDriveStamped)
module("geometry_msgs"); module("geometry_msgs.msg", PoseStamped=PoseStamped, Pose=Pose, Point=Vec3, PoseWithCovarianceStamped=object, TransformStamped=object)
module("visualization_msgs"); module("visualization_msgs.msg", Marker=Marker, MarkerArray=MarkerArray)
module("f110_msgs"); module("f110_msgs.msg", Wpnt=Wpnt, WpntArray=WpntArray, LapData=LapData)
module("std_srvs"); module("std_srvs.srv", Trigger=object)
module("rcl_interfaces"); module("rcl_interfaces.msg", ParameterType=types.SimpleNamespace(PARAMETER_DOUBLE=3), ParameterDescriptor=lambda **k: None,
                                  FloatingPointRange=lambda **k: None, SetParametersResult=lambda successful: successful)
module("tf_transformations", quaternion_from_euler=quaternion_from_euler, euler_from_quaternion=euler_from_quaternion)
module("frenet_conversion_msgs"); module("frenet_conversion_msgs.srv", Frenet2Glob=object, Frenet2GlobArr=object, Glob2Frenet=object, Glob2FrenetArr=object)
module("ament_index_python"); ament = module("ament_index_python.packages", get_package_share_directory=lambda n: os.path.join(URS, n), get_package_prefix=lambda n: "/nonexistent")
sys.modules["ament_index_python"].packages = ament
module("tqdm", tqdm=lambda it: it)
module("cartographer_ros_msgs"); module("cartographer_ros_msgs.srv", ReadMetrics=types.SimpleNamespace(Request=object),
       FinishTrajectory=types.SimpleNamespace(Request=lambda: types.SimpleNamespace(trajectory_id=None)),
       WriteState=types.SimpleNamespace(Request=lambda: types.SimpleNamespace(filename="", include_unfinished_submaps=False)),
       GetTrajectoryStates=types.SimpleNamespace(Request=object), StartTrajectory=object)
module("vesc_msgs"); module("vesc_msgs.msg", VescStateStamped=object)
module("mcap_ros2"); module("mcap_ros2.reader", read_ros2_messages=lambda *a, **k: iter(()))
module("serial", Serial=object, SerialException=OSError, EIGHTBITS=8, PARITY_NONE="N", STOPBITS_ONE=1)


class KeyEnum:
    up, down, left, right, space, shift = ["up", "down", "left", "right", "space", "shift"]


class CharKey:
    def __init__(self, c):
        self.char = c

    def __hash__(self):
        return hash(self.char)

    def __eq__(self, o):
        return isinstance(o, CharKey) and o.char == self.char


class FakeListener:
    def __init__(self, on_press, on_release):
        pass

    def start(self):
        pass

    def stop(self):
        pass


kb = module("pynput.keyboard", Key=KeyEnum, Listener=FakeListener)
module("pynput", keyboard=kb)

class _ParamHandler:
    def __init__(self, node):
        pass

    def add_parameter_event_callback(self, callback):
        return callback


# The event handler only delivers parameter events, which the generator calls directly.
module("sector_tuner"); module("sector_tuner.parameter_event_handler", ParameterEventHandler=_ParamHandler)
module("overtaking_sector_tuner"); module("overtaking_sector_tuner.parameter_event_handler", ParameterEventHandler=_ParamHandler)

for p in [os.path.join(URS, "controller"),
          os.path.join(URS, "race_utils/f110_utils/libs/frenet_conversion"),
          os.path.join(URS, "race_utils/f110_utils/libs/vel_planner"),
          os.path.join(URS, "race_utils/pitwall"),
          os.path.join(URS, "race_utils/odom_calib")]:
    sys.path.insert(0, p)


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def wpnts_of(key):
    with open(os.path.join(MAP_DIR, "global_waypoints.json")) as f:
        d = json.load(f)
    fields = ["id", "s_m", "d_m", "x_m", "y_m", "d_right", "d_left", "psi_rad", "kappa_radpm", "vx_mps", "ax_mps2"]
    return [Wpnt(**{k: w[k] for k in fields}) for w in d[key]["wpnts"]]


def params_flat(d, prefix=""):
    out = {}
    for k, v in d.items():
        if isinstance(v, dict):
            out.update(params_flat(v, prefix + k + "."))
        else:
            out[prefix + k] = v
    return out


# ---------------------------------------------------------------------------- simple_mux
def gen_mux():
    urs_mux = load(os.path.join(URS, "stack_master/scripts/simple_mux_node.py"), "mux_urs")
    # Each mux imports `controller.estop` from its own stack, and the two differ.
    saved_estop = sys.modules["controller.estop"]
    sys.modules["controller.estop"] = load(os.path.join(CAC, "controller/controller/estop.py"), "estop_cac")
    cac_mux = load(os.path.join(CAC, "stack_master/scripts/simple_mux_node.py"), "mux_cac")
    sys.modules["controller.estop"] = saved_estop
    mods = {"unicorn": urs_mux, "cac": cac_mux}

    def scan_of(s):
        return None if s is None else LaserScan(s["angle_min"], s["angle_increment"], [float(np.float32(x)) if isinstance(x, float) else x for x in s["ranges"]])

    def fmt(ranges):
        return {"angle_min": -1.5, "angle_increment": 0.15, "ranges": ranges}

    far = [10.0] * 21
    ahead = list(far); ahead[10] = 0.3
    edge_in = list(far); edge_in[2] = 0.05   # about -1.2 rad, inside the 70 degree cone, at the 0.05 m floor
    side = list(far); side[0] = 0.3          # -1.5 rad, outside the cone
    noise = list(far); noise[10] = 0.04
    bad = list(far); bad[9] = float("nan"); bad[11] = float("inf")
    just = list(far); just[10] = 0.0501
    side_close = list(far); side_close[0] = 0.06   # outside the cone, close enough to trigger if it counted
    ahead_close = list(far); ahead_close[10] = 0.06
    fov = math.radians(70.0)
    on_fov = dict(angle_min=fov, angle_increment=0.0, ranges=[0.06])
    in_fov = dict(angle_min=fov - 1e-9, angle_increment=0.0, ranges=[0.06])
    neg_fov = dict(angle_min=-fov, angle_increment=0.0, ranges=[0.06])
    behind = dict(angle_min=3.0, angle_increment=0.0, ranges=[0.06])
    scans = [None, fmt(far), fmt(ahead), fmt(edge_in), fmt(side), fmt(noise), fmt(bad), fmt(just), fmt([]), fmt(side_close), fmt(ahead_close), on_fov, in_fov, neg_fov, behind]
    odoms = [None, 0.0, 0.1, 0.100001, 0.5, 1.0, 5.0, -2.0, float("nan")]
    # The default threshold cannot trigger at v = 0.1 (TTC is at least 0.5 s there), so the v gate
    # is only observable with a larger one.
    TTC = {"default": None, "long": 2.0}

    configs = []
    for sim, kbd, est in itertools.product([False, True], repeat=3):
        configs.append(dict(flavor="unicorn", sim=sim, use_keyboard=kbd, use_estop=est, ttc=None))
    for sim, est in itertools.product([False, True], repeat=2):
        configs.append(dict(flavor="cac", sim=sim, use_keyboard=False, use_estop=est, ttc=None))
    configs.append(dict(flavor="unicorn", sim=False, use_keyboard=False, use_estop=True, ttc=TTC["long"]))
    configs.append(dict(flavor="cac", sim=False, use_keyboard=False, use_estop=True, ttc=TTC["long"]))

    def make(c):
        Clock.now_ns = T0
        Node.overrides = dict(sim=c["sim"], use_keyboard=c["use_keyboard"], use_estop=c["use_estop"])
        if c["ttc"] is not None:
            Node.overrides["estop_ttc_threshold"] = c["ttc"]
        return mods[c["flavor"]].SimpleMuxNode()

    def tick(n):
        pub = n.drive_pub
        before = len(pub.msgs)
        n._loop()
        if len(pub.msgs) == before:
            return None
        m = pub.msgs.pop()
        ns = m.header.stamp.sec * 10 ** 9 + m.header.stamp.nanosec
        d = m.drive
        return [ns, m.header.frame_id, d.steering_angle, d.steering_angle_velocity, d.speed, d.acceleration, d.jerk]

    def joy(n, c, src, buttons, axes):
        msg = Joy(axes, buttons)
        if src == "joy":
            n.subs["/joy"](msg)
        elif "/joy_keyboard" in n.subs:
            n.subs["/joy_keyboard"](msg)

    def drive(n, stamp_ns, speed=2.5, steer=0.2):
        m = AckermannDriveStamped()
        m.header.stamp = FakeTime(stamp_ns).to_msg()
        m.header.frame_id = "auto"
        m.drive.speed, m.drive.steering_angle = speed, steer
        m.drive.acceleration, m.drive.jerk, m.drive.steering_angle_velocity = 0.3, 0.4, 0.5
        n.subs["high_level/ackermann_cmd"](m)

    def odom(n, v):
        m = Odometry()
        m.twist.twist.linear.x = v
        n.subs["/vesc/odom"](m)

    T0 = 1000 * 10 ** 9
    buttons = [[], [0, 0, 0, 0], [0, 0, 0, 0, 1], [0, 0, 0, 0, 0], [0, 0, 0, 0, 1, 0], [0, 0, 0, 0, 0, 1], [0, 0, 0, 0, 1, 1],
               [0, 0, 0, 0, 2, 0], [0, 0, 0, 0, 0, -1], [0] * 6, [1, 1, 1, 1, 0, 0]]
    axes = [[], [0.0, 0.5], [0.0, 0.5, 0.0, -0.5], [0.0, 1.0, 0.0, 1.0, 0.0, 0.0], [0.0, 2.0, 0.0, -3.0], [float("nan")] * 4]
    joys = [None] + [dict(src=s, buttons=b, axes=a) for s in ("joy", "kb") for b in buttons for a in axes]
    ages = [None, 0, 500_000_000, 999_999_999, 1_000_000_000, 1_000_000_001, -500_000_000, -1_000_000_000]
    advances = [0, 20_000_000, 500_000_000, 999_999_999, 1_000_000_000, 1_500_000_000]

    outputs, index = [], {}

    def intern(o):
        key = json.dumps(clean(o))
        if key not in index:
            index[key] = len(outputs)
            outputs.append(o)
        return index[key]

    # Table A: every button, axis, source, age and clock combination, without estop inputs.
    table_a = []
    for c in [c for c in configs if not c["use_estop"]]:
        for j in joys:
            for age in ages:
                for adv in advances:
                    n = make(c)
                    if age is not None:
                        drive(n, T0 - age)
                    if j is not None:
                        joy(n, c, j["src"], j["buttons"], j["axes"])
                    Clock.now_ns = T0 + adv
                    table_a.append(intern(tick(n)))
    # Table B: scan and odometry combinations through the estop, and their absence.
    b_joys = [None, dict(src="joy", buttons=[0, 0, 0, 0, 1], axes=[0.0, 0.5, 0.0, 0.5]), dict(src="joy", buttons=[0, 0, 0, 0, 0, 1], axes=[]),
              dict(src="kb", buttons=[0, 0, 0, 0, 0, 1], axes=[])]
    b_ages = [None, 0, 2_000_000_000]
    b_adv = [0, 2_000_000_000]
    table_b = []
    for c in configs:
        for j in b_joys:
            for age in b_ages:
                for adv in b_adv:
                    for sc in scans:
                        for ov in odoms:
                            n = make(c)
                            if age is not None:
                                drive(n, T0 - age)
                            if j is not None:
                                joy(n, c, j["src"], j["buttons"], j["axes"])
                            if c["use_estop"]:
                                if sc is not None:
                                    n.subs["/scan"](scan_of(sc))
                                if ov is not None:
                                    odom(n, ov)
                            Clock.now_ns = T0 + adv
                            table_b.append(intern(tick(n)))
    # Random event sequences, for transitions between states.
    rng = random.Random(20261107)
    seqs = []
    for s in range(240):
        c = configs[s % len(configs)]
        n = make(c)
        now = T0
        ops, exp = [], []
        for _ in range(120):
            r = rng.random()
            if r < 0.25:
                op = ["drive", now - rng.choice([0, 100_000_000, 900_000_000, 1_100_000_000, -200_000_000]), rng.uniform(-5, 5), rng.uniform(-0.5, 0.5)]
                drive(n, op[1], op[2], op[3])
            elif r < 0.5:
                op = ["joy", rng.choice(["joy", "kb"]), rng.choice(buttons), rng.choice(axes[:5])]
                joy(n, c, op[1], op[2], op[3])
            elif r < 0.58:
                op = ["ego", rng.random() < 0.5]
                if "/ego/use_keyboard" in n.subs:
                    n.subs["/ego/use_keyboard"](Scalar(op[1]))
            elif r < 0.66:
                i = rng.randrange(1, len(scans))
                op = ["scan", i]
                if c["use_estop"]:
                    n.subs["/scan"](scan_of(scans[i]))
            elif r < 0.74:
                v = rng.choice(odoms[1:])
                op = ["odom", v]
                if c["use_estop"]:
                    odom(n, v)
            else:
                dt = rng.choice([20_000_000, 200_000_000, 700_000_000, 1_000_000_000])
                now += dt
                Clock.now_ns = now
                op = ["tick", now]
                exp.append(tick(n))
            ops.append(op)
        seqs.append(dict(config=s % len(configs), ops=ops, expected=exp))
    # What _clip would do, though the original never calls it.
    Node.overrides = {}
    n = mods["unicorn"].SimpleMuxNode()
    clip = [[v, n._clip(type("M", (), {"drive": type("D", (), {"steering_angle": v})()})()).drive.steering_angle] for v in [-1.0, -0.3, 0.0, 0.2, 0.9, float("nan")]]
    dump("mux", dict(t0=T0, configs=configs, joys=joys, ages=ages, advances=advances, outputs=outputs, table_a=table_a, b_joys=b_joys, b_ages=b_ages,
                     b_adv=b_adv, scans=scans, odoms=odoms, table_b=table_b, seqs=seqs, servo_max_abs=n.servo_max_abs, clip=clip))


# ---------------------------------------------------------------------------- keyboard_joy
def gen_keyboard():
    mods = {"unicorn": load(os.path.join(URS, "stack_master/scripts/keyboard_joy_node.py"), "kb_urs"),
            "cac": load(os.path.join(CAC, "stack_master/scripts/keyboard_joy_node.py"), "kb_cac")}
    keys = {"up": KeyEnum.up, "down": KeyEnum.down, "left": KeyEnum.left, "right": KeyEnum.right, "space": KeyEnum.space, "shift": KeyEnum.shift}
    chars = ["h", "H", "a", "A", "x", "q"]
    rng = random.Random(7)
    out = []
    for flavor in mods:
        for s in range(30):
            Node.overrides = {}
            with contextlib.redirect_stdout(io.StringIO()):
                n = mods[flavor].KeyboardJoyNode()
            pub = list(n.pubs.values())[0]
            ops, exp = [], []
            quit_seen = False
            for _ in range(150):
                r = rng.random()
                if r < 0.35:
                    k = rng.choice(list(keys) + chars)
                    obj = keys.get(k, CharKey(k))
                    ops.append(["press", k])
                    try:
                        n._on_press(obj)
                    except KeyboardInterrupt:
                        quit_seen = True
                elif r < 0.6:
                    k = rng.choice(list(keys) + chars)
                    ops.append(["release", k])
                    n._on_release(keys.get(k, CharKey(k)))
                else:
                    ops.append(["tick"])
                    n._loop()
                    m = pub.msgs.pop()
                    exp.append([m.axes, m.buttons])
            out.append(dict(flavor=flavor, ops=ops, expected=exp, quit=quit_seen))
    dump("keyboard", out)


# ---------------------------------------------------------------------------- sector tuner
def stub_matplotlib():
    state = {}

    class Slider:
        def __init__(self, *a, **k):
            self.val = 0
            state["slider"] = self

        def on_changed(self, f):
            self.cb = f

    class Button:
        def __init__(self, ax, label):
            self.label = label
            state[label] = self

        def on_clicked(self, f):
            self.cb = f

    class Ax:
        def __getattr__(self, name):
            return lambda *a, **k: None

    plt = module("matplotlib.pyplot", subplots=lambda *a, **k: (types.SimpleNamespace(canvas=types.SimpleNamespace(draw_idle=lambda: None)), (Ax(), Ax(), Ax(), Ax())),
                 close=lambda *a: None, show=lambda: state["script"]())
    module("matplotlib", pyplot=plt)
    module("matplotlib.widgets", Slider=Slider, Button=Button)
    module("matplotlib.patches", Arrow=lambda **k: None)
    return state


def gen_sectors():
    st = stub_matplotlib()
    import yaml
    sector_tuner_mod = load(os.path.join(URS, "race_utils/f110_utils/nodes/sector_tuner/sector_tuner/sector_tuner.py"), "st_mod")
    slicer_mod = load(os.path.join(URS, "race_utils/f110_utils/nodes/sector_tuner/sector_tuner/sector_slicer.py"), "sl_mod")
    ot_slicer_mod = load(os.path.join(URS, "race_utils/f110_utils/nodes/overtaking_sector_tuner/overtaking_sector_tuner/ot_sector_slicer.py"), "otsl_mod")

    wp = wpnts_of("global_traj_wpnts_iqp")
    real = yaml.safe_load(open(os.path.join(MAP_DIR, "speed_scaling.yaml")))["speed_sector_tuner"]["ros__parameters"]

    def sectors(*rows, limit=1.0):
        d = dict(save_params=False, global_limit=limit, n_sectors=len(rows))
        for i, (a, b, s) in enumerate(rows):
            d[f"Sector{i}"] = dict(start=a, end=b, scaling=s, only_FTG=False, no_FTG=False)
        return d

    tables = dict(real=real, one=sectors((0, 778, 0.7)), three=sectors((0, 200, 0.5), (201, 500, 0.9), (501, 778, 1.3), limit=1.2),
                  tight=sectors((0, 5, 0.5), (6, 12, 0.9), (13, 778, 0.8)), late_start=sectors((50, 300, 0.5), (301, 778, 0.9)), empty=sectors(), clip=sectors((0, 400, 5.0), (401, 778, -1.0), limit=2.0))

    def make(params):
        Clock.now_ns = 10 ** 9
        Node.overrides = params_flat(params)
        return sector_tuner_mod.SectorTuner()

    scalings = {}
    for name, params in tables.items():
        n = make(params)
        vals = []
        for s in range(0, 800):
            try:
                vals.append(float(n.get_vel_scaling(s)))
            except UnboundLocalError:
                vals.append(None)
        scalings[name] = vals

    def msg(scale=1.0, drop=0):
        w = copy.deepcopy(wp)
        for x in w:
            x.vx_mps *= scale
        return WpntArray(w[:len(w) - drop] if drop else w)

    # Node sequences: aliasing of the first message, later messages, update_map, length changes.
    scripts = dict(
        one_shot=["wp", "tick", "tick", "tick", "tick"],
        republished=["wp", "tick", "wp", "tick", "tick", "wp", "tick"],
        update_map=["wp", "tick", "wp", "tick", "update", "tick", "tick"],
        shrink=["wp", "tick", "wp_short", "tick"],
        grow=["wp_short", "tick", "wp", "tick"],
    )
    seqs = {}
    for name, script in scripts.items():
        n = make(tables["three"])
        pub = n.scaled_points_pub
        exp = []
        for op in script:
            if op == "wp":
                n.global_waypoints_cb(msg())
            elif op == "wp_short":
                n.global_waypoints_cb(msg(drop=100))
            elif op == "update":
                n.update_map_cb(Scalar(True))
            else:
                try:
                    n.timer_callback()
                    exp.append([w.vx_mps for w in pub.msgs.pop().wpnts])
                except IndexError:
                    exp.append("IndexError")
        seqs[name] = dict(ops=script, expected=exp)

    # save_yaml, through the same path the parameter event takes.
    tmp = tempfile.mkdtemp()
    save_path = os.path.join(tmp, "s.yaml")
    p = dict(tables["three"], save_yaml_path=save_path)
    n = make(p)
    n._parameters["save_params"] = True
    n.dyn_param_cb(types.SimpleNamespace(node="/speed_sector_tuner"))
    saved = open(save_path).read()
    after = {k: float(n.sectors_params[f"Sector{i}"]["scaling"]) for i, k in enumerate(["a", "b", "c"])}

    # The slicers, with the real GUI callbacks driven by a stub matplotlib.
    def slice_with(mod, cls, script, n_w):
        def run():
            for op in script:
                if op == "select":
                    st[label].cb(None)
                elif op == "done":
                    st["Done"].cb(None)
                else:
                    st["slider"].val = op
                    st["slider"].cb(op)
        st["script"] = run
        label = "Select S" if cls == "SectorSlicer" else "Select Overtaking S"
        d = tempfile.mkdtemp()
        Node.overrides = dict(save_dir=d)
        n = getattr(mod, cls)(types.SimpleNamespace(set_result=lambda r: None))
        short = [Wpnt(x_m=float(i), y_m=0.0, s_m=float(i)) for i in range(n_w)]
        n.glb_wpnts = WpntArray(short)
        n.glb_sp_wpnts = WpntArray(short)
        n.track_bounds = MarkerArray()
        n.timer_callback()
        fname = "speed_scaling.yaml" if cls == "SectorSlicer" else "ot_sectors.yaml"
        text = open(os.path.join(d, fname)).read()
        shutil.rmtree(d)
        return dict(script=script, n_wpnts=n_w, pnts=n.sector_pnts, text=text)

    gui_scripts = [["done"], [100, "select", "done"], [100, "select", 349.5, "select", 500, "select", "done"], [0, "select", "done"], ["select", "done"],
                   [200, "select", 100, "select", 200, "select", "done"], [100, "select"], [], [778, "select", "done"]]
    slicer = [slice_with(slicer_mod, "SectorSlicer", s, 778) for s in gui_scripts]
    ot_slicer = [slice_with(ot_slicer_mod, "OvertakingSectorSlicer", s, 778) for s in gui_scripts]
    shutil.rmtree(tmp)
    dump("sectors", dict(tables={k: params_flat(v) for k, v in tables.items()}, scalings=scalings, seqs=seqs, three=params_flat(tables["three"]),
                         saved=saved, clipped_after_save=after, slicer=slicer, ot_slicer=ot_slicer, base_vx=[w.vx_mps for w in wp]))


# ---------------------------------------------------------------------------- overtaking interpolator
def gen_ot():
    import yaml
    ot_mod = load(os.path.join(URS, "race_utils/f110_utils/nodes/overtaking_sector_tuner/overtaking_sector_tuner/ot_interpolator.py"), "ot_mod")
    og = wpnts_of("global_traj_wpnts_iqp")
    sp = wpnts_of("global_traj_wpnts_sp")
    real = yaml.safe_load(open(os.path.join(MAP_DIR, "ot_sectors.yaml")))["ot_sector_tuner"]["ros__parameters"]

    def table(rows, spline_len=30, yeet=1.25):
        d = dict(save_params=False, n_sectors=len(rows), yeet_factor=yeet, spline_len=spline_len, ot_sector_begin=0.5)
        for i, (a, b, f) in enumerate(rows):
            d[f"Overtaking_sector{i}"] = dict(start=a, end=b, ot_flag=f)
        return d

    variants = dict(
        real=real,
        first=table([(0, 366, True), (367, 778, False)]),
        second=table([(0, 366, False), (367, 777, True)]),
        both=table([(0, 366, True), (367, 777, True)]),
        three=table([(0, 200, False), (201, 500, True), (501, 777, False)], spline_len=20, yeet=1.5),
        long_switch=table([(0, 366, True), (367, 777, False)], spline_len=100),
        overrun=table([(0, 366, False), (367, 778, True)]),
        late=table([(0, 700, False), (701, 770, True)], spline_len=40),
        past_end=table([(0, 760, False), (761, 770, True)]),
    )
    out = {}
    timing = {}
    for name, params in variants.items():
        Clock.now_ns = 10 ** 9
        Node.overrides = params_flat(params)
        n = ot_mod.OvertakingInterpolator()
        n.glb_wpnts_og_cb(WpntArray(copy.deepcopy(og)))
        n.glb_wpnts_cb(WpntArray(copy.deepcopy(og)))
        n.glb_wpnts_sp_cb(WpntArray(copy.deepcopy(sp)))
        n.converter = n.initialize_converter()
        entry = {"params": params_flat(params)}
        try:
            schedule = n.get_interpolating_schedule()
        except IndexError as e:
            entry["error"] = "IndexError"
            out[name] = entry
            continue
        entry["schedule"] = schedule
        t = real_time.perf_counter()
        n.interpolate_line(schedule)
        entry["blended"] = [[w.x_m, w.y_m, w.vx_mps] for w in n.interp_wpnt.wpnts]
        t1 = real_time.perf_counter()
        n.recalculate_ot_s()
        t2 = real_time.perf_counter()
        timing[name] = [t1 - t, t2 - t1]
        entry["final"] = [[w.id, w.x_m, w.y_m, w.vx_mps, w.kappa_radpm, w.s_m, w.d_m] for w in n.interp_wpnt.wpnts]
        out[name] = entry
    # Node flow: first tick builds the converter, a parameter event defers to the next scaled line.
    Node.overrides = params_flat(variants["first"])
    n = ot_mod.OvertakingInterpolator()
    flow = []
    n.wait_for_message_callback()
    flow.append(["nothing", hasattr(n, "converter")])
    n.glb_wpnts_og_cb(WpntArray(copy.deepcopy(og)))
    n.glb_wpnts_cb(WpntArray(copy.deepcopy(og)))
    n.glb_wpnts_sp_cb(WpntArray(copy.deepcopy(sp)))
    n.wait_for_message_callback()
    flow.append(["converter", hasattr(n, "converter"), len(n.ot_points_pub.msgs)])
    n.loop_cb()
    flow.append(["published", len(n.ot_points_pub.msgs), len(n.ot_points_pub.msgs[-1].wpnts)])
    n.dyn_param_cb(types.SimpleNamespace(node="/speed_sector_tuner"))
    n.loop_cb()
    flow.append(["deferred", len(n.ot_points_pub.msgs), n.need_to_reinterpolate])
    n.glb_wpnts_cb(WpntArray(copy.deepcopy(og)))
    n.loop_cb()
    flow.append(["redone", len(n.ot_points_pub.msgs), n.need_to_reinterpolate])
    # save_yaml
    tmp = tempfile.mkdtemp()
    path = os.path.join(tmp, "o.yaml")
    Node.overrides = params_flat(dict(variants["three"], save_yaml_path=path))
    n = ot_mod.OvertakingInterpolator()
    n._parameters["save_params"] = True
    n.dyn_param_cb(types.SimpleNamespace(node="/ot_sector_tuner"))
    saved = open(path).read()
    shutil.rmtree(tmp)
    dump("ot", dict(variants=out, flow=flow, saved=saved, python_seconds=timing, sigmoid=[[j, 30, n.interpolating_function(j, 30, "sigmoid")] for j in range(0, 31)]))


# ---------------------------------------------------------------------------- frenet nodes
def gen_frenet():
    srv = load(os.path.join(URS, "race_utils/f110_utils/nodes/frenet_conversion_server/frenet_conversion_server/frenet_conversion_server_node.py"), "fs_mod")
    rep = load(os.path.join(URS, "race_utils/f110_utils/nodes/frenet_odom_republisher/frenet_odom_republisher/frenet_odom_republisher_node.py"), "fr_mod")
    wp = wpnts_of("global_traj_wpnts_iqp")
    rng = np.random.default_rng(11)
    Node.overrides = {}
    s = srv.FrenetConversionServer()
    ns = types.SimpleNamespace
    no_traj = s.glob2frenet_conversion_callback(ns(x=1.0, y=2.0), ns(s=0.0, d=0.0, idx=0))
    s.global_trajectory_callback(WpntArray(wp))
    names = sorted(s.__dict__.get("services", {}).keys())
    Node.overrides = dict(PerceptionOnly=True)
    perception = sorted(srv.FrenetConversionServer().services.keys())
    pts = []
    for _ in range(400):
        w = wp[rng.integers(len(wp))]
        pts.append([w.x_m + rng.normal(0, 0.4), w.y_m + rng.normal(0, 0.4)])
    pts += [[500.0, 500.0], [wp[0].x_m, wp[0].y_m], [wp[-1].x_m, wp[-1].y_m]]
    g2f = []
    for x, y in pts:
        r = s.glob2frenet_conversion_callback(ns(x=x, y=y), ns(s=0.0, d=0.0, idx=0))
        g2f.append([x, y, r.s, r.d, r.idx])
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    arr = s.glob2frenetarr_conversion_callback(ns(x=xs, y=ys), ns(s=[], d=[], idx=[]))
    sd = [[float(rng.uniform(-5, 90)), float(rng.uniform(-1, 1))] for _ in range(300)]
    f2g = []
    for a, b in sd:
        r = s.frenet2glob_conversion_callback(ns(s=a, d=b), ns(x=0.0, y=0.0))
        f2g.append([a, b, r.x, r.y])
    arr2 = s.frenet2globarr_conversion_callback(ns(s=[a for a, _ in sd], d=[b for _, b in sd]), ns(x=[], y=[]))

    Node.overrides = {}
    r = rep.FrenetOdomRepublisher()
    def odom(x, y, yaw, vx, vy):
        m = Odometry()
        m.pose.pose.position.x, m.pose.pose.position.y = x, y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m.twist.twist.linear.x, m.twist.twist.linear.y = vx, vy
        return m
    r.odom_callback(odom(0, 0, 0, 0, 0))
    silent = len(r.frenet_odom_publisher_.msgs)
    r.global_trajectory_callback(WpntArray(wp))
    odo = []
    for x, y in pts[:300]:
        yaw, vx, vy = float(rng.uniform(-3.5, 3.5)), float(rng.uniform(-1, 8)), float(rng.uniform(-1, 1))
        r.odom_callback(odom(x, y, yaw, vx, vy))
        o = r.frenet_odom_publisher_.msgs[-1]
        p = r.frenet_pose_publisher_.msgs[-1]
        odo.append([x, y, yaw, vx, vy, o.pose.pose.position.x, o.pose.pose.position.y, o.twist.twist.linear.x, o.twist.twist.linear.y, o.child_frame_id, p.pose.position.x, p.pose.position.y])
    yaw_cases = [[q, euler_from_quaternion(q)[2]] for q in ([0.0, 0.0, 0.0, 1.0], [0.0, 0.0, 0.0, 0.0], [0.1, 0.2, 0.3, 0.9], [0.0, 0.7071068, 0.0, 0.7071068], [0.0, 0.0, 2.0, 0.0])]
    dump("frenet", dict(no_traj=[no_traj.s, no_traj.d, no_traj.idx], perception=perception, g2f=g2f, arr=[list(arr.s), list(arr.d), list(arr.idx)], f2g=f2g,
                        arr2=[list(arr2.x), list(arr2.y)], silent=silent, odom=odo, yaw_cases=yaw_cases))


# ---------------------------------------------------------------------------- lap analyser
def gen_lap():
    import pitwall
    lap_mod = load(os.path.join(URS, "race_utils/f110_utils/nodes/lap_analyser/lap_analyser/lap_analyser.py"), "lap_mod")
    files = {}

    class FakeFile(io.StringIO):
        def __init__(self, path, mode):
            super().__init__()
            self.path = path
            files.setdefault(path, "")

        def __exit__(self, *a):
            files[self.path] += self.getvalue()

    lap_mod.open = lambda p, m="r": FakeFile(p, m)
    lap_mod.os = types.SimpleNamespace(path=types.SimpleNamespace(realpath=lambda p: p, join=os.path.join, dirname=os.path.dirname, exists=lambda p: True), makedirs=lambda p: None)
    wp = wpnts_of("global_traj_wpnts_iqp")
    rng = np.random.default_rng(3)
    L = wp[-1].s_m
    ops = []
    t = 5 * 10 ** 9
    # Warm-up without waypoints, then real laps over the map's own s values, with a /state_marker
    # arriving late and a logging restart in the middle.
    ops.append(["frenet", 1.0, 0.1, t])
    ops.append(["wp"])
    ops.append(["xy", 1.0, 2.0])
    s = 40.0
    laps_total = 24
    lap = 0
    while lap < laps_total:
        t += 20_000_000
        ds = 0.08 + 0.01 * math.sin(t * 1e-9)
        s += ds
        if s >= L:
            s -= L
            lap += 1
            if lap == 4:
                ops.append(["marker"])
            if lap == 13:
                ops.append(["start"])
        d = 0.3 * math.sin(s * 0.3) + float(rng.normal(0, 0.02))
        ops.append(["xy", wp[int(s * 10) % len(wp)].x_m, wp[int(s * 10) % len(wp)].y_m])
        ops.append(["frenet", s, d, t])
    # Consecutive wraps with an empty counter: the original divides by zero.
    ops2 = [["wp"], ["frenet", 50.0, 0.1, t], ["start"], ["frenet", 40.0, 0.1, t + 1], ["frenet", 30.0, 0.1, t + 2]]

    def run(ops):
        Clock.now_ns = 10 ** 9
        Node.overrides = {}
        pitwall._scalar_pubs.clear()
        pitwall._event_pub = None
        n = lap_mod.LapAnalyser()
        out = []
        logpath = n.logfile_dir
        files[logpath] = ""
        for op in ops:
            if op[0] == "wp":
                n.waypoints_cb(WpntArray(wp))
            elif op[0] == "xy":
                m = Odometry()
                m.pose.pose.position.x, m.pose.pose.position.y = op[1], op[2]
                n.odom_xy_cb(m)
            elif op[0] == "marker":
                n.marker_cb(Marker())
            elif op[0] == "start":
                n.start_log_cb(None)
            else:
                Clock.now_ns = op[3]
                m = Odometry()
                m.pose.pose.position.x, m.pose.pose.position.y = op[1], op[2]
                before_lap = len(n.lap_data_pub.msgs)
                before_file = files[logpath]
                before_vis = len(n.lap_data_vis.msgs)
                before_min = len(n.min_car_distance_to_boundary_pub.msgs)
                before_mark = len(n.lap_marker_pub.msgs)
                try:
                    n.frenet_odom_cb(m)
                except ZeroDivisionError:
                    out.append(dict(at=len(out), error="ZeroDivisionError"))
                    continue
                if len(n.lap_data_pub.msgs) > before_lap:
                    ld = n.lap_data_pub.msgs[-1]
                    marks = n.lap_marker_pub.msgs[before_mark:]
                    e = dict(lap_count=ld.lap_count, lap_time=ld.lap_time, avg=ld.average_lateral_error_to_global_waypoints, max=ld.max_lateral_error_to_global_waypoints,
                             log=files[logpath][len(before_file):], text=n.lap_data_vis.msgs[-1].text if len(n.lap_data_vis.msgs) > before_vis else None,
                             min_dist=n.min_car_distance_to_boundary_pub.msgs[-1].data if len(n.min_car_distance_to_boundary_pub.msgs) > before_min else None,
                             traj_len=len(marks[0].points) if marks else None,
                             min_xy=[marks[1].pose.position.x, marks[1].pose.position.y] if len(marks) > 1 else None,
                             min_text=marks[2].text if len(marks) > 2 else None,
                             max_xy=[marks[3].pose.position.x, marks[3].pose.position.y] if len(marks) > 3 else None,
                             max_text=marks[4].text if len(marks) > 4 else None)
                    out.append(e)
        tele = {k: [m.data for m in p.msgs] for k, p in n.pubs.items() if k.startswith("/pitwall")}
        return out, tele, n.lap_count

    a = run(ops)
    b = run(ops2)
    dump("lap", dict(ops=ops, laps=a[0], tele=a[1], lap_count=a[2], ops_zero=ops2, zero=b[0]))


# ---------------------------------------------------------------------------- pitwall
def gen_pitwall():
    import pitwall
    keys = ["speed", "state.x", "a b/c", "lap/time", "é1", "x-y:z", "", "UP_case9"]
    prefixes = {}
    src = open(os.path.join(URS, "race_utils/pitwall/pitwall/__init__.py")).read()
    for env in [None, "", "/pitwall", "/_pitwall", "/foo/", "///", "bar"]:
        e = {} if env is None else {"PITWALL_TOPIC_PREFIX": env}
        g = {"__name__": "pw_tmp"}
        saved = os.environ.pop("PITWALL_TOPIC_PREFIX", None)
        os.environ.update(e)
        exec(compile(src, "pw", "exec"), g)
        os.environ.pop("PITWALL_TOPIC_PREFIX", None)
        if saved is not None:
            os.environ["PITWALL_TOPIC_PREFIX"] = saved
        prefixes[str(env)] = g["_PREFIX"]
    mon = load(os.path.join(URS, "race_utils/pitwall/scripts/monitor_node.py"), "mon_mod")
    files = {"/proc/42/stat": "42 (ros2) S " + " ".join(str(i) for i in range(1, 40)), "/proc/42/statm": "1000 256 5", "/proc/43/stat": "43 (a b) S 1 2", "/proc/43/statm": "1 2"}

    class F(io.StringIO):
        pass

    def fake_open(path, *a):
        if path not in files:
            raise OSError(path)
        return F(files[path])

    mon.open = fake_open
    proc = {p: mon._proc_cpu_rss(p) for p in (42, 43, 44)}
    # Monitor arithmetic over time.
    Node.overrides = {}
    n = mon.MonitorNode()
    samples = [[(1, 100, 10.0), (2, 50, 5.0)], [(1, 150, 11.0), (2, 50, 5.0)], [(1, 200, 12.0)], [(1, 200, 12.0), (3, 10, 2.0)]]
    clock = [0.0]
    mon.time = types.SimpleNamespace(monotonic=lambda: clock[0])
    captured = []
    results = []
    for k, sample in enumerate(samples):
        clock[0] = float(k)
        lookup = {p: (c, r) for p, c, r in sample}
        mon._find_pids = lambda needle: list(lookup)
        mon._proc_cpu_rss = lambda p: lookup[p]
        mon.pitwall = types.SimpleNamespace(log=lambda key, v: captured.append((key, v)), init=lambda n: None)
        captured.clear()
        n._tick()
        d = dict(captured)
        results.append([d["monitor/recorder_cpu_percent"], d["monitor/recorder_rss_mb"]])
    dump("pitwall", dict(sanitize=[[k, pitwall._sanitize(k)] for k in keys], prefixes=prefixes, stat42=files["/proc/42/stat"], statm42=files["/proc/42/statm"], stat43=files["/proc/43/stat"],
                         statm43=files["/proc/43/statm"], proc42=[proc[42][0], proc[42][1] / mon._PAGE_MB], proc43=proc[43][0], samples=samples, clk_tck=mon._CLK, monitor=results))


# ---------------------------------------------------------------------------- elrs_joy
def gen_elrs():
    elrs = load(os.path.join(URS, "sensor/elrs_joy/elrs_joy/elrs_joy_node.py"), "elrs_mod")
    crc = elrs.ELRSJoyNode.crsf_crc8

    def pack(ch):
        bits, nbits, out = 0, 0, bytearray()
        for c in ch:
            bits |= c << nbits
            nbits += 11
            while nbits >= 8:
                out.append(bits & 0xFF)
                bits >>= 8
                nbits -= 8
        return bytes(out)

    def frame(ch, ftype=0x16, corrupt=False):
        payload = pack(ch)
        body = bytes([ftype]) + payload
        c = crc(body)
        if corrupt:
            c ^= 0x55
        return bytes([0xC8, len(payload) + 2]) + body + bytes([c])

    def ch(ch0=992, ch2=992, lb=992, rb=1500, **k):
        v = [992] * 16
        v[0], v[2], v[5], v[6] = ch0, ch2, lb, rb
        v[1], v[3] = 900, 1100
        for key, val in k.items():
            v[int(key[1:])] = val
        return v

    rng = random.Random(99)
    scenarios = []

    def scenario(name, params, ticks):
        scenarios.append((name, params, ticks))

    # Quiet sticks, sweeps past the deadzone and calibration limits.
    t = []
    for i in range(300):
        a = 992 + int(800 * math.sin(i * 0.05))
        b = 992 + int(1000 * math.cos(i * 0.03))
        t.append(frame(ch(a, max(0, min(2047, b)))))
    scenario("sweep", {}, t)
    # LB bands and debounce, RB rising with stability and jerk guards.
    t = []
    for i in range(30):
        t.append(frame(ch()))
    for lb in [200, 200, 1000, 200, 200, 200, 200, 200, 200, 500, 200, 1000, 1700, 200, 200, 200, 200, 600, 200, 200, 200, 200, 200, 1000]:
        t.append(frame(ch(lb=lb)))
    for i in range(15):
        t.append(frame(ch(rb=1500)))
    t.append(frame(ch(rb=300)))            # accepted rising edge
    t += [frame(ch(rb=300)) for _ in range(3)]
    t += [frame(ch(rb=1500)) for _ in range(3)]
    t.append(frame(ch(rb=300)))            # blocked: dip still in history
    t += [frame(ch(rb=1500)) for _ in range(12)]
    t.append(frame(ch(ch0=1500, rb=300)))  # blocked: steering jerk
    t += [frame(ch(rb=1500)) for _ in range(12)]
    t.append(frame(ch(ch2=1300, rb=300)))  # blocked: throttle jerk
    t += [frame(ch(rb=1500)) for _ in range(5)]
    scenario("filters", {}, t)
    # Frame errors: corrupt CRC, other types, bad ranges, all-equal first channels, garbage, splits.
    t = [frame(ch()) for _ in range(30)]
    t += [frame(ch(), corrupt=True), frame(ch(ch0=50)), frame(ch(ch0=2000)), frame([1500] * 16), frame([992] * 16), frame(ch(), ftype=0x14), frame(ch(), ftype=0x14, corrupt=True)]
    t += [bytes([rng.randrange(256) for _ in range(rng.randrange(1, 80))]) for _ in range(120)]
    f = frame(ch(ch0=1200))
    t += [f[:3], f[3:10], f[10:], f + f[:5], f[5:], b"\xc8", b"\x01", b"\xc8\x41" + bytes(70), bytes([0xC8, 3, 0x16, 1, crc(bytes([0x16, 1]))]), f]
    t += [frame(ch(ch0=1000 + i)) for i in range(40)]
    scenario("errors", {}, t)
    scenario("crc_off", dict(enable_crc=False), [frame(ch(), corrupt=True) for _ in range(40)] + [frame(ch(ch0=50), corrupt=True)] + [bytes([rng.randrange(256) for _ in range(30)]) for _ in range(60)])
    # Signal loss and reconnect; long enough to reach the 10 s statistics.
    t = [frame(ch(lb=200)) for _ in range(60)] + [b""] * 80 + [frame(ch(rb=300)) for _ in range(40)] + [b""] * 1100 + [frame(ch()) for _ in range(120)]
    scenario("failsafe", {}, t)
    # RB held through a signal loss: the published state survives, so the rising guards are skipped.
    t = [frame(ch()) for _ in range(30)] + [frame(ch(rb=300)) for _ in range(5)] + [b""] * 60 + [frame(ch(ch0=1500, rb=300)) for _ in range(30)]
    scenario("relink_held", {}, t)
    # A false sync byte with a plausible length swallows the valid frames inside it.
    f = frame(ch(ch0=1300))
    t = [frame(ch()) for _ in range(30)] + [b"\xc8\x32\x00" + f + f, frame(ch())] + [frame(ch()) for _ in range(5)]
    scenario("false_sync", {}, t)
    # Inverted buttons, a plain button, an A button on index 0, inverted axes and short lists.
    t = [frame(ch(lb=rng.choice([200, 1000, 1700, 500]), rb=rng.choice([300, 1500]), c7=rng.choice([300, 1500]), c8=rng.choice([300, 1500]), ch0=rng.randrange(100, 1900))) for _ in range(400)]
    scenario("layout", dict(button_joy_indices=[4, 5, 0, 2], button_crsf_channels=[5, 6, 7, 8], button_invert=[1, 1, 0], axes_invert=[-1.0], axes_cal_min=[300], axes_cal_mid=[1000], axes_cal_max=[1000], deadzone=0.1), t)
    for s in range(8):
        tk = []
        for i in range(250):
            r = rng.random()
            if r < 0.6:
                tk.append(frame(ch(rng.randrange(100, 1900), rng.randrange(100, 1900), rng.choice([200, 800, 1000, 1500, 1700]), rng.choice([300, 991, 992, 993, 1500])), corrupt=rng.random() < 0.1))
            elif r < 0.8:
                tk.append(bytes([rng.randrange(256) for _ in range(rng.randrange(0, 40))]))
            else:
                tk.append(b"")
        scenario(f"random{s}", {}, tk)

    class FakePort:
        def __init__(self):
            self.data, self.is_open = b"", True

        @property
        def in_waiting(self):
            return len(self.data)

        def read(self, n):
            d, self.data = self.data, b""
            return d

    out = []
    for name, params, ticks in scenarios:
        Clock.now_ns = 1000 * 10 ** 9
        Node.overrides = params
        n = elrs.ELRSJoyNode()
        n.serial_port = FakePort()
        rec = []
        for tick_bytes in ticks:
            Clock.now_ns += 10_000_000
            n.serial_port.data = tick_bytes
            n._logger.lines.clear()
            jp, sp = n.joy_pub, n.debug_stats_pub
            jp.msgs.clear(); sp.msgs.clear(); n.debug_ch_pub.msgs.clear()
            n.spin_once()
            joys = [[[round(a, 15) for a in m.axes], m.buttons] for m in jp.msgs]
            stats = [l for l in n._logger.lines if l.startswith(("CRSF 10s", "RB 10s"))]
            rec.append(dict(joys=joys, dbg=n.debug_ch_pub.msgs[-1].data if n.debug_ch_pub.msgs else None, stats=stats, json=sp.msgs[-1].data if sp.msgs else None, connected=n.connected, buf=len(n.buffer)))
        out.append(dict(name=name, params=params, ticks=[list(b) for b in ticks], rec=rec))
    # Serial error path.
    Clock.now_ns = 1000 * 10 ** 9
    crc_cases = [[list(b), crc(b)] for b in [b"", b"\x16", bytes(range(23)), bytes([0xFF] * 30)]]
    dump("elrs", dict(scenarios=out, crc=crc_cases))


# ---------------------------------------------------------------------------- odom_calib
def synth_bag(seed=5, flip_servo=False):
    from odom_calib.bag_io import BagData, Series
    wp = wpnts_of("global_traj_wpnts_iqp")
    rng = np.random.default_rng(seed)
    s_w = np.array([w.s_m for w in wp])
    x_w = np.array([w.x_m for w in wp])
    y_w = np.array([w.y_m for w in wp])
    L = s_w[-1]
    T = 30.0
    tt = np.arange(0.0, T, 0.005)
    v_true = 2.5 + 1.2 * np.sin(tt * 0.5) + 0.4 * np.sin(tt * 2.1)
    v_true[tt < 1.0] *= tt[tt < 1.0]
    s_t = np.cumsum(v_true) * 0.005 + 3.0
    px = np.interp(s_t % L, s_w, x_w)
    py = np.interp(s_t % L, s_w, y_w)
    yaw_t = np.unwrap(np.arctan2(np.gradient(py), np.gradient(px)))
    wz_t = np.gradient(yaw_t, tt)
    # GT at 100 Hz with pose jitter.
    g = np.arange(0, len(tt), 2)
    gt = Series(); gt.t = tt[g]; gt.x = px[g] + rng.normal(0, 0.002, len(g)); gt.y = py[g] + rng.normal(0, 0.002, len(g))
    gt.yaw = (yaw_t[g] + rng.normal(0, 0.002, len(g)) + np.pi) % (2 * np.pi) - np.pi
    # VESC at 50 Hz: true gain 3500.
    c = np.arange(1, len(tt), 4)
    core = Series(); core.t = tt[c]; core.erpm = 3500.0 * v_true[c] + rng.normal(0, 60, len(c))
    core.erpm[::97] += 2500.0
    # Servo from the implied steering, with a small actuator lag and offset.
    delta = np.arctan(np.clip(wz_t * 0.33 / np.maximum(v_true, 0.2), -2, 2))
    delta = np.clip(delta, -0.4, 0.4)
    lag = 8
    servo_gain, servo_off = (0.75 if not flip_servo else -0.75), 0.48
    sv = Series(); sv.t = tt[c]; sv.servo = servo_gain * np.interp(c + lag, np.arange(len(tt)), delta) + servo_off + rng.normal(0, 0.002, len(c))
    # AHRS at 100 Hz, offset by 0.7 rad, gyro with bias.
    im = np.arange(3, len(tt), 2)
    imu = Series(); imu.t = tt[im]; imu.yaw = (yaw_t[im] + 0.7 + rng.normal(0, 0.003, len(im)) + np.pi) % (2 * np.pi) - np.pi
    imu.gyro_z = wz_t[im] + 0.004 + rng.normal(0, 0.01, len(im))
    ack = Series(); ack.t = tt[c]; ack.ack_steer = delta[c]; ack.ack_speed = v_true[c]
    # /vesc/odom in its own frame.
    vo = Series(); vo.t = tt[c]; th = 0.4
    vo.x = 1.02 * (np.cos(th) * px[c] - np.sin(th) * py[c]) + 3.0; vo.y = 1.02 * (np.sin(th) * px[c] + np.cos(th) * py[c]) - 1.0; vo.yaw = yaw_t[c] + th
    d = BagData(t0_ns=0, duration=float(T))
    d.gt, d.core, d.servo, d.imu, d.ack, d.vo = gt, core, sv, imu, ack, vo
    return d


def bag_json(d):
    return dict(duration=d.duration, gt=dict(t=d.gt.t, x=d.gt.x, y=d.gt.y, yaw=d.gt.yaw), vo=dict(t=d.vo.t, x=d.vo.x, y=d.vo.y, yaw=d.vo.yaw), core=dict(t=d.core.t, erpm=d.core.erpm),
                servo=dict(t=d.servo.t, servo=d.servo.servo), imu=dict(t=d.imu.t, yaw=d.imu.yaw, gyro_z=d.imu.gyro_z), ack=dict(t=d.ack.t, ack_steer=d.ack.ack_steer))


def gen_odom_calib():
    from odom_calib import calibrate, evaluate, fusion, gt, report, util
    from odom_calib.bag_io import Series
    from scipy.signal import savgol_filter
    OLD = dict(speed_gain=4614.0, speed_offset=0.0, servo_gain=-1.2135, servo_offset=0.5304)

    def run_all(d, find_lag=True):
        gtm = gt.compute_gt_motion(d.gt)
        sc = calibrate.calibrate_speed(d, gtm, old_gain=OLD["speed_gain"], old_offset=OLD["speed_offset"])
        dist = calibrate.distance_check(d, gtm, OLD["speed_gain"], sc.gain)
        stc = calibrate.calibrate_steering(d, gtm, wheelbase=0.33, old_gain=OLD["servo_gain"], old_offset=OLD["servo_offset"], find_lag=find_lag)
        tr = fusion.build_estimators(d, gtm, sc, stc, wheelbase=0.33, old_gain=OLD["speed_gain"], old_servo_gain=OLD["servo_gain"], old_servo_off=OLD["servo_offset"])
        metrics = [evaluate.evaluate(t, gtm, align="anchor")[0] for t in tr]
        m_vo, _ = evaluate.evaluate(fusion.Traj("vesc_odom_rec", d.vo.t, d.vo.x, d.vo.y, d.vo.yaw), gtm, align="umeyama")
        m_vo.name = "vesc_odom_rec*"
        metrics.append(m_vo)
        rep = report.build_report("bag.mcap", d.duration, sc, stc, dist, metrics, OLD, 0.33)
        tmp = tempfile.mkdtemp()
        evaluate.write_tum(os.path.join(tmp, "a"), tr[0].t, tr[0].x, tr[0].y, tr[0].yaw)
        tum = open(os.path.join(tmp, "a")).read().splitlines()[:40]
        shutil.rmtree(tmp)
        met = lambda m: {k: getattr(m, k) for k in ("name", "ape_rmse", "ape_mean", "ape_median", "ape_max", "final_drift", "path_len", "drift_pct", "yaw_rmse_deg", "rpe_rmse", "n")}
        stride = 25
        return dict(
            gtm=dict(x=gtm.x[::stride], y=gtm.y[::stride], yaw=gtm.yaw[::stride], v_body=gtm.v_body[::stride], v_lat=gtm.v_lat[::stride], speed=gtm.speed[::stride], yaw_rate=gtm.yaw_rate[::stride]),
            speed={k: getattr(sc, k) for k in ("gain", "offset", "gain_dist", "gain_ratio", "gain_offsetfit", "offset_offsetfit", "r2", "n", "rms_old", "rms_new")},
            steer={k: getattr(stc, k) for k in ("gain", "offset", "sign", "response_ratio", "corr", "lag_s", "method", "gain_gt", "rms_old", "rms_new", "n", "max_steer_deg")},
            dist=dict(gt_len=dist.gt_len, odom_len_old=dist.odom_len_old, odom_len_new=dist.odom_len_new, vesc_odom_rec_len=dist.vesc_odom_rec_len, decim={str(k): v for k, v in dist.decim_lengths.items()}),
            trajs=[dict(name=t.name, x=t.x[::stride], y=t.y[::stride], yaw=t.yaw[::stride]) for t in tr],
            metrics=[met(m) for m in metrics], report=rep, tum_head=tum)

    d = synth_bag()
    t0 = real_time.perf_counter()
    full = run_all(d)
    python_s = real_time.perf_counter() - t0
    nolag = run_all(d, find_lag=False)
    d2 = synth_bag(seed=6, flip_servo=True)
    d2.ack = Series(); d2.ack.t = np.empty(0); d2.ack.ack_steer = np.empty(0)
    noack = run_all(d2)

    rng = np.random.default_rng(1)
    prim = {}
    x = np.linspace(-3, 3, 200)
    y = 2.0 * x + 0.5 + rng.normal(0, 0.05, 200)
    y[::17] += 4.0
    fits = []
    for name, (a, b, i) in dict(with_outliers=(x, y, True), origin=(x, 2.0 * x + rng.normal(0, 0.05, 200), False), constant_x=(np.full(50, 2.0), 3.0 + rng.normal(0, 0.1, 50), True),
                                all_zero=(np.zeros(50), rng.normal(0, 0.1, 50), False), two=(np.array([1.0, 2.0]), np.array([3.0, 5.0]), True), exact=(x, 3.0 * x, True)).items():
        f = calibrate.robust_linfit(a, b, intercept=i)
        fits.append(dict(name=name, x=a, y=b, intercept=i, slope=f["slope"], icpt=f["intercept"], weights=f["weights"], r2=f["r2"], r2_in=f["r2_in"], inlier_frac=f["inlier_frac"]))
    prim["fits"] = fits
    sig = np.cumsum(rng.normal(0, 0.1, 101))
    prim["savgol"] = [dict(x=sig, window=w, poly=p, deriv=dv, delta=dl, out=savgol_filter(sig, w, p, deriv=dv, delta=dl)) for w, p, dv, dl in [(5, 2, 0, 1.0), (5, 2, 1, 0.01), (15, 2, 1, 0.01), (7, 3, 2, 0.02), (101, 2, 1, 0.5), (3, 1, 1, 1.0)]]
    ang = np.array([0.0, 3.0, -3.0, 2.9, -3.1, 0.1, np.pi, -np.pi, 3.2, -6.0, 7.0])
    prim["unwrap"] = dict(x=ang, out=np.unwrap(ang))
    v = rng.normal(0, 1, 37)
    prim["percentile"] = [[q, np.percentile(v, q)] for q in (0, 5, 50, 95, 98, 100)] + [[50, np.median(v)]]
    prim["percentile_x"] = v
    ti = np.cumsum(rng.uniform(0.01, 0.03, 40))
    prim["gradient"] = dict(y=np.sin(ti), x=ti, out=np.gradient(np.sin(ti), ti))
    prim["corrcoef"] = dict(x=v[:-1], y=v[1:], out=np.corrcoef(v[:-1], v[1:])[0, 1])
    prim["polyfit"] = dict(x=ti, y=np.sin(ti), out=np.polyfit(ti, np.sin(ti), 1))
    xp = np.array([0.0, 1.0, 1.5, 4.0])
    fp = np.array([1.0, -2.0, 0.5, 3.0])
    q = [-1.0, 0.0, 0.3, 1.0, 1.2, 3.9, 4.0, 5.0, float("nan")]
    prim["interp"] = dict(xp=xp, fp=fp, q=q, out=np.interp(q, xp, fp), descending=[[x0, np.interp(x0, [2.0, 1.0], [10.0, 20.0])] for x0 in (0.5, 1.0, 1.5, 2.0, 2.5)])
    src = np.c_[d.gt.x[:300], d.gt.y[:300]]
    th = 0.8
    dst = 1.3 * (src @ np.array([[math.cos(th), math.sin(th)], [-math.sin(th), math.cos(th)]])) + np.array([1.0, 2.0]) + rng.normal(0, 0.01, src.shape)
    for flag in (False, True):
        R, tt, s, al = util.se2_align(src, dst, with_scale=flag)
        prim[f"se2_{flag}"] = dict(theta=math.atan2(R[1, 0], R[0, 0]), t=tt, s=s, aligned_head=al[:10])
    prim["se2_src"], prim["se2_dst"] = src, dst
    o, sign = util.align_yaw_offset(d.imu.yaw, np.interp(d.imu.t, d.gt.t, d.gt.yaw))
    prim["align_yaw"] = [o, sign]

    # ros/analyze_ekf.py runs at import, so its two functions are exercised by reimplementing only
    # the data loading: the source is executed with read() replaced.
    src_txt = open(os.path.join(URS, "race_utils/odom_calib/ros/analyze_ekf.py")).read()
    cut = src_txt.index("# ---- figure:")
    gtt = [d.gt.t, d.gt.x, d.gt.y, d.gt.yaw]
    est = [d.vo.t + 0.05, d.vo.x, d.vo.y, d.vo.yaw]
    namespace = {"__name__": "x", "__file__": os.path.join(URS, "race_utils/odom_calib/ros/analyze_ekf.py")}
    mpl_m = module("matplotlib", use=lambda *a: None); module("matplotlib.pyplot", subplots=None); mpl_m.pyplot = sys.modules["matplotlib.pyplot"]
    argv = sys.argv
    sys.argv = ["x", "rec", "out", "lab"]
    body = src_txt[:cut].replace('gt = read("/tracked_pose"); ekf = read("/odometry/filtered"); vo = read("/vesc/odom")', "gt, ekf, vo = [list(a) for a in INPUT]")
    namespace["INPUT"] = (gtt, est, est)
    with contextlib.redirect_stdout(io.StringIO()):
        exec(compile(body, "analyze", "exec"), namespace)
    sys.argv = argv
    A = namespace["A_ekf"]
    prim["anchor"] = dict(est_t=est[0] - gtt[0][0], drift_rmse=float(np.sqrt(np.mean(A["perr"] ** 2))), final=A["perr"][-1], max=A["perr"].max(), yaw_rmse=float(np.sqrt(np.mean(A["herr"] ** 2))), umeyama=namespace["umeyama_ape"](namespace["ekf"]))

    dump("odom_calib", dict(bag=bag_json(d), bag2=bag_json(d2), full=full, nolag=nolag, noack=noack, prim=prim, python_seconds=python_s))
    return d


def gen_online(d):
    # odom_calib's package-level modules are real; only the node shell is stubbed.
    import odom_calib
    on = load(os.path.join(URS, "race_utils/odom_calib/odom_calib/online_tuner_node.py"), "on_mod")
    rng = np.random.default_rng(2)
    captured = []
    on.pitwall = types.SimpleNamespace(init=lambda n: None, log=lambda k, v: captured.append([k, float(v)]), event=lambda s: captured.append(["event", s]))

    def stream(kind):
        ev = []
        erpm_noise = rng.normal(0, 40, 4000)
        for i in range(1500):
            t = 50.0 + i * 0.02
            if kind == "stale" and 500 < i < 800:
                pass
            else:
                v = 2.5 + np.sin(i * 0.01)
                st = 0.0 if kind == "straight" else 0.25 * np.sin(i * 0.02)
                w = v * np.tan(st) / 0.33
                yaw = float(((w * 0.02 * i + np.pi) % (2 * np.pi)) - np.pi)
                ev.append(("odom", t, float(v), 0.1, 0.0 if kind == "kiss" else float(w), yaw))
                ev.append(("core", t + 0.001, float(3400.0 * v + erpm_noise[i])))
                if kind != "noservo":
                    ev.append(("servo", t + 0.002, float(0.75 * st + 0.45)))
            if i % 75 == 0:
                ev.append(("tick", t + 0.005))
        return ev

    out = {}
    py_times = 0.0
    for kind in ("normal", "straight", "kiss", "stale", "noservo"):
        Node.overrides = {}
        Clock.now_ns = 0
        n = on.OnlineVescTuner()
        rec = []
        ev = stream(kind)
        for e in ev:
            Clock.now_ns = int(round(e[1] * 1e9))
            t_exact = Clock.now_ns * 1e-9
            if e[0] == "odom":
                m = Odometry()
                m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z = e[2], e[3], e[4]
                m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(e[5] / 2), math.cos(e[5] / 2)
                n._odom_cb(m)
            elif e[0] == "core":
                n._core_cb(types.SimpleNamespace(state=types.SimpleNamespace(speed=e[2])))
            elif e[0] == "servo":
                n._servo_cb(Scalar(e[2]))
            else:
                captured.clear()
                t0 = real_time.perf_counter()
                n._on_tick()
                py_times += real_time.perf_counter() - t0
                rec.append(dict(tele=list(captured), est=[n._sg, n._kg, n._ko]))
        out[kind] = dict(events=[list(e[:2]) + list(e[2:]) for e in ev], rec=rec)
    dump("online", dict(cases=out, python_tick_seconds=py_times))


# ---------------------------------------------------------------------------- vesc_calibration
def gen_vesc():
    vc = load(os.path.join(URS, "stack_master/scripts/vesc_calibration_node.py"), "vc_mod")

    class VClock:
        now = 1000.0
        queue = []
        node = None

    def deliver(until):
        while VClock.queue and VClock.queue[0][0] <= until:
            t, fn = VClock.queue.pop(0)
            VClock.now = t
            fn()

    fake_time = types.SimpleNamespace(time=lambda: VClock.now, sleep=lambda dt: (deliver(VClock.now + dt), setattr(VClock, "now", max(VClock.now, 0)), _adv(dt)))

    class Sleep:
        pass

    def sleep(dt):
        target = VClock.now + dt
        deliver(target)
        VClock.now = target

    vc.time = types.SimpleNamespace(time=lambda: VClock.now, sleep=sleep)

    class FakeThread:
        def __init__(self, target=None, daemon=None, **k):
            self.target = target

        def start(self):
            if self.target.__name__ != "_read_current_gains":
                self.target()

    vc.threading = types.SimpleNamespace(Lock=lambda: _Null(), Event=_Event, Thread=FakeThread)
    cap = []
    vc.pitwall = types.SimpleNamespace(init=lambda n: None, log=lambda k, v: cap.append([k, float(v)]), event=lambda s: cap.append(["event", s]))

    def odom_msg(t, x, y, yaw, vx, vy, wz):
        m = Odometry()
        m.header.stamp = FakeTime(int(t * 1e9)).to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = x, y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z = vx, vy, wz
        return m

    scenarios = dict(
        straight=dict(p=dict(cmd_speed=2.0, cmd_steer=0.0), v=lambda t: 1.8, w=lambda t: 0.02),
        turn=dict(p=dict(cmd_speed=1.5, cmd_steer=0.2), v=lambda t: 1.4, w=lambda t: 0.8),
        reverse=dict(p=dict(cmd_speed=-1.0, cmd_steer=-0.1), v=lambda t: -0.9, w=lambda t: 0.3),
        slow=dict(p=dict(cmd_speed=1.0), v=lambda t: 0.01, w=lambda t: 0.0, hold_pose=True),
        pose_only=dict(p=dict(cmd_speed=1.0), v=lambda t: 0.0, w=lambda t: 0.0, pose_speed=1.1),
        no_plateau=dict(p=dict(cmd_speed=2.0), v=lambda t: 2.0 + 0.5 * math.sin(t * 5.0), w=lambda t: 0.0),
        capped=dict(p=dict(cmd_speed=9.0, cmd_steer=2.0), v=lambda t: 3.0, w=lambda t: 1.5),
        no_odom=dict(p=dict(cmd_speed=1.0), v=None, w=None),
        abort_ramp=dict(p=dict(cmd_speed=2.0), v=lambda t: 1.0, w=lambda t: 0.0, joy=[(0.2, [0, 0, 0, 0, 1, 0])]),
        abort_settle=dict(p=dict(cmd_speed=2.0), v=lambda t: 1.0, w=lambda t: 0.0, joy=[(1.0, [0, 0, 0, 0, 1, 0])]),
        stop_service=dict(p=dict(cmd_speed=2.0), v=lambda t: 1.0, w=lambda t: 0.0, stop=[1.2]),
        repress=dict(p=dict(cmd_speed=2.0), v=lambda t: 1.0, w=lambda t: 0.0, joy=[(0.3, [0, 0, 0, 0, 0, 0]), (0.5, [0, 0, 0, 0, 0, 1])]),
        small_tick_ramp=dict(p=dict(cmd_speed=1.0, ramp_time=0.0), v=lambda t: 1.0, w=lambda t: 0.0),
        manual=dict(p=dict(cmd_speed=1.2, cmd_steer=0.1, manual_enable=True), v=lambda t: 1.0, w=lambda t: 0.0, no_press=True),
        nan_setpoint=dict(p=dict(cmd_speed=float("nan"), cmd_steer=0.1, manual_enable=True), v=lambda t: 1.0, w=lambda t: 0.0, no_press=True),
    )
    out = {}
    for name, sc in scenarios.items():
        Node.overrides = dict(sc["p"])
        VClock.now = 1000.0
        VClock.queue = []
        n = vc.VescCalibrationNode()
        cap.clear()
        trace = []
        T_END = 14.0
        # Odometry at 50 Hz on both topics, commands at 50 Hz, joystick and service events.
        ev = []
        st = dict(x=0.0, y=0.0, yaw=0.0, last=0.0)
        def mk_odom(tt):
            def f():
                dt = 0.02
                v = sc["v"](tt) if sc["v"] else 0.0
                w = sc["w"](tt)
                speed_for_pose = sc.get("pose_speed", v)
                if not sc.get("hold_pose"):
                    st["x"] += speed_for_pose * math.cos(st["yaw"]) * dt
                    st["y"] += speed_for_pose * math.sin(st["yaw"]) * dt
                st["yaw"] = ((st["yaw"] + w * dt + math.pi) % (2 * math.pi)) - math.pi
                m = odom_msg(VClock.now, st["x"], st["y"], st["yaw"], v, 0.05 * v, w if name != "pose_only" else 0.0)
                n._odom_cb(m)
                n._vesc_odom_cb(odom_msg(VClock.now, st["x"] * 1.1, st["y"], st["yaw"], v, 0.0, 0.0))
            return f
        def mk_tick():
            def f():
                n.cmd_pub.msgs.clear()
                n._cmd_tick()
                m = n.cmd_pub.msgs[-1]
                trace.append([VClock.now, m.drive.speed, m.drive.steering_angle])
            return f
        def mk_joy(b):
            return lambda: n._joy_cb(Joy([], b))
        def mk_stop():
            return lambda: n._on_stop(None, types.SimpleNamespace(success=False, message=""))
        t = 1000.0
        events_json = []
        for i in range(int(T_END * 50)):
            tt = 1000.0 + i * 0.02
            if sc["v"]:
                ev.append((tt + 0.001, mk_odom(tt)))
                events_json.append([tt + 0.001, "odom", tt])
            ev.append((tt + 0.002, mk_tick()))
            events_json.append([tt + 0.002, "tick"])
        for dt, b in sc.get("joy", []):
            ev.append((1000.05 + dt, mk_joy(b)))
            events_json.append([1000.05 + dt, "joy", b])
        for dt in sc.get("stop", []):
            ev.append((1000.05 + dt, mk_stop()))
            events_json.append([1000.05 + dt, "stop"])
        ev.sort(key=lambda e: e[0])
        events_json.sort(key=lambda e: e[0])
        VClock.queue = ev
        if not sc.get("no_press"):
            deliver(1000.05)
            VClock.now = 1000.05
            n._joy_cb(Joy([], [0, 0, 0, 0, 0, 1]))
        deliver(1000.0 + T_END + 1)
        VClock.now = 1000.0 + T_END + 1
        res = n._last_results
        def path(p):
            return [[q.pose.position.x, q.pose.position.y, q.pose.orientation.z, q.pose.orientation.w] for q in p.poses[-3:]] + [len(p.poses)]
        out[name] = dict(params=sc["p"], events=events_json, hold_pose=bool(sc.get("hold_pose")), pose_speed=sc.get("pose_speed"), v=[sc["v"](1000.0 + i * 0.02) if sc["v"] else None for i in range(int(T_END * 50))],
                         w=[sc["w"](1000.0 + i * 0.02) if sc["w"] else None for i in range(int(T_END * 50))], twist_w_zero=name == "pose_only", trace=trace, tele=list(cap),
                         result=dict(speed=(res or {}).get("speed", {}).get("speed_to_erpm_gain"), offset=(res or {}).get("servo_offset", {}).get("steering_angle_to_servo_offset"), steering=(res or {}).get("steering", {}).get("steering_angle_to_servo_gain")),
                         exp_path=path(n._exp_path), est_path=path(n._est_path), running=n._running)
    # apply, read-back and save.
    Node.overrides = dict(sync_nodes=["/a", "/b"])
    VClock.queue = []
    n = vc.VescCalibrationNode()
    n._last_results = dict(speed=dict(speed_to_erpm_gain=3200.0), servo_offset=dict(steering_angle_to_servo_offset=0.41))
    pushed = {}
    n._push_params = lambda params, nodes: pushed.update({p.name: p.value for p in params}) or True
    r = n._on_apply(None, types.SimpleNamespace(success=False, message=""))
    after_apply = [n.cur_speed_gain, n.cur_speed_offset, n.cur_steer_gain, n.cur_steer_offset]
    n._last_results = None
    r2 = n._on_apply(None, types.SimpleNamespace(success=False, message=""))
    n._fetch_gains = lambda node, timeout=5.0: dict(speed_to_erpm_gain=0.0, speed_to_erpm_offset=5.0, steering_angle_to_servo_gain=0.0, steering_angle_to_servo_offset=0.0)
    n._read_current_gains()
    after_fetch = [n.cur_speed_gain, n.cur_speed_offset, n.cur_steer_gain, n.cur_steer_offset]
    n._fetch_gains = lambda node, timeout=5.0: dict(speed_to_erpm_gain=3000.0, speed_to_erpm_offset=7.5, steering_angle_to_servo_gain=-0.9, steering_angle_to_servo_offset=0.55)
    n._read_current_gains()
    after_fetch2 = [n.cur_speed_gain, n.cur_speed_offset, n.cur_steer_gain, n.cur_steer_offset]
    # yaml rewrite on a copy of the real config, plus edge lines.
    tmp = tempfile.mkdtemp()
    yaml_cases = []
    real = open(os.path.join(URS, "stack_master/config/CAR/vehicle_config.yaml")).read()
    g = dict(speed_to_erpm_gain=3117.5, speed_to_erpm_offset=0.0, steering_angle_to_servo_gain=-0.75791, steering_angle_to_servo_offset=1e-05)
    for text in [real, "a:\n  speed_to_erpm_gain: 1\nvesc/**:\n  speed_to_erpm_gain: 1 # c\n  other: 2\n  speed_to_erpm_offset : 3\n# comment:\n  steering_angle_to_servo_gain: 9\nb:\n  steering_angle_to_servo_offset: 4",
                 "vesc/x:\n    ros__parameters:\n        speed_to_erpm_gain: 2.0\n        steering_angle_to_servo_offset: 0.5"]:
        p = os.path.join(tmp, "v.yaml")
        open(p, "w").write(text)
        n._write_yaml_gains(p, g)
        yaml_cases.append([text, open(p).read()])
    shutil.rmtree(tmp)
    dump("vesc", dict(scenarios=out, pushed=pushed, apply_msg=[r.success, r2.success], after_apply=after_apply, after_fetch=after_fetch, after_fetch2=after_fetch2, gains=g, yaml_cases=yaml_cases,
                      dir=[[c, e, t, vc.VescCalibrationNode._dir(c, e, t)] for c, e, t in [(1.0, 1.0, 1e-6), (1.0, 2.0, 1e-6), (1.0, 0.5, 1e-6), (1.0, 1.01, 0.1), (1.0, float("nan"), 1e-6)]]))


class _Null:
    def __enter__(self):
        return self

    def __exit__(self, *a):
        return False


class _Event:
    def __init__(self):
        self.v = False

    def set(self):
        self.v = True

    def clear(self):
        self.v = False

    def is_set(self):
        return self.v


def _adv(dt):
    pass


# ---------------------------------------------------------------------------- imu, carto, finish_map, velocity planner
def gen_misc():
    import yaml
    im = load(os.path.join(URS, "stack_master/scripts/imu_mount_calibration.py"), "im_mod")
    rng = np.random.default_rng(4)

    def run_imu(name, samples, yaw=math.nan, stamps=None):
        Clock.now_ns = 10 ** 9
        Node.overrides = dict(yaw=yaw, duration=2.0)
        n = im.ImuMountCalibration()
        buf = io.StringIO()
        fired = None
        with contextlib.redirect_stdout(buf):
            for i, a in enumerate(samples):
                Clock.now_ns = 10 ** 9 + (stamps[i] if stamps else i * 10_000_000)
                m = Imu()
                m.linear_acceleration = Vec3(*a)
                try:
                    n.cb(m)
                except SystemExit:
                    fired = i
                    break
        return dict(name=name, samples=samples, yaw=yaw, stamps=stamps, fired=fired, printed=buf.getvalue(), log=n._logger.lines)

    level = (np.array([0.05, -0.1, 9.8]) + rng.normal(0, 0.02, (300, 3))).tolist()
    tilt = (np.array([1.2, 0.8, 9.6]) + rng.normal(0, 0.02, (300, 3))).tolist()
    upside = (np.array([0.1, 0.2, -9.8]) + rng.normal(0, 0.02, (300, 3))).tolist()
    moving = (np.array([0.0, 0.0, 9.0]) + rng.normal(0, 0.5, (300, 3))).tolist()
    few = (np.array([0.0, 0.1, 9.8]) + rng.normal(0, 0.02, (5, 3))).tolist()
    imu = [run_imu("level", level), run_imu("tilt", tilt, yaw=1.5), run_imu("upside", upside), run_imu("moving", moving), run_imu("few", few, stamps=[0, 5 * 10 ** 8, 10 ** 9, 15 * 10 ** 8, 2 * 10 ** 9])]
    yaw_cfg = open(os.path.join(URS, "stack_master/config/CAR/static_transforms.yaml")).read()

    carto = load(os.path.join(URS, "stack_master/scripts/carto_metrics.py"), "carto_mod")
    carto.time = types.SimpleNamespace(strftime=lambda f: f.replace("%H:%M:%S", "12:34:56"))
    ns = types.SimpleNamespace

    def fam(name, *metrics):
        return dict(name=name, metrics=[dict(labels=m[0], value=m[1], buckets=m[2] if len(m) > 2 else []) for m in metrics])

    full = [fam("mapping_2d_pose_graph_constraints", ([["trajectory", "different"]], 12.0), ([["trajectory", "same"]], 3.0)),
            fam("mapping_constraints_constraint_builder_2d_constraints", ([["search_region", "local"], ["matcher", "searched"]], 200.0), ([["search_region", "local"], ["matcher", "found"]], 150.0),
                ([["search_region", "global"], ["matcher", "searched"]], 5.0), ([["search_region", "global"], ["matcher", "found"]], 1.0)),
            fam("mapping_constraints_constraint_builder_2d_scores", ([["search_region", "local"]], 0.0, [[0.5, 0.0], [0.6, 4.0], [0.7, 0.0], [0.8, 6.0], [float("inf"), 2.0]])),
            fam("mapping_constraints_constraint_builder_2d_queue_length", ([], 7.0)), fam("mapping_2d_pose_graph_submaps", ([["state", "active"]], 2.0), ([["state", "frozen"]], 40.0)),
            fam("mapping_2d_pose_graph_work_queue_size", ([], 1.0)), fam("mapping_2d_pose_graph_work_queue_delay", ([], 0.00001)),
            fam("mapping_2d_local_trajectory_builder_real_time_ratio", ([], 1.25)), fam("mapping_2d_local_trajectory_builder_latency", ([], 1e16))]
    sets = dict(full=full, empty=[], partial=full[:1] + [fam("mapping_constraints_constraint_builder_2d_scores", ([["search_region", "local"]], 0.0, [[0.5, 0.0]]))] + [fam("mapping_constraints_constraint_builder_2d_constraints", ([["search_region", "local"], ["matcher", "searched"]], 0.0))])

    def to_res(fams):
        return ns(status=ns(code=0, message=""), metric_families=[ns(name=f["name"], metrics=[ns(labels=[ns(key=k, value=v) for k, v in m["labels"]], value=m["value"],
                                                                                              counts_by_bucket=[ns(bucket_boundary=b, count=c) for b, c in m["buckets"]]) for m in f["metrics"]]) for f in fams])

    carto_out = {}
    for k, fams in sets.items():
        res = to_res(fams)
        client = ns(call_async=lambda r: ns(result=lambda: res))
        carto.ReadMetrics = ns(Request=lambda: None)
        carto_out[k] = dict(families=fams, text=carto.snapshot(None, client))

    fm_urs = load(os.path.join(URS, "stack_master/scripts/finish_map.py"), "fm_urs")
    fm_cac = load(os.path.join(CAC, "stack_master/scripts/finish_map.py"), "fm_cac")
    tmp = tempfile.mkdtemp()
    maps_dir = os.path.join(tmp, "ws", "src", "unicorn-racing-stack", "stack_master", "maps", "m")
    runs = []

    class Done:
        def __init__(self, r):
            self.r = r

        def add_done_callback(self, f):
            f(self)

        def result(self):
            return self.r

    for flavor, mod in (("unicorn", fm_urs), ("cac", fm_cac)):
        for existing, ids in (([], [0]), (["m.pbstream"], [0, 3]), (["m.pbstream", "m_v2.pbstream"], [])):
            if os.path.isdir(maps_dir):
                shutil.rmtree(maps_dir)
            os.makedirs(maps_dir)
            for f in existing:
                open(os.path.join(maps_dir, f), "w").close()
            cmds = []
            finished = []
            written = []

            def run(cmd, **k):
                cmds.append(dict(cmd=cmd, timeout=k.get("timeout"), cwd=k.get("cwd")))
                return ns(returncode=1, stderr="stub", stdout="")

            mod.subprocess = ns(run=run, TimeoutExpired=ZeroDivisionError)
            Node.overrides = dict(map_name="m", maps_dir=maps_dir, resolution=0.05)
            n = mod.FinishMapNode()
            n.finish_trajectory_client = ns(call_async=lambda r: (finished.append(r.trajectory_id), Done(ns()))[1])
            n.write_state_client = ns(call_async=lambda r: (written.append([r.filename, r.include_unfinished_submaps]), Done(ns()))[1])
            n.trajectory_states_client = ns(service_is_ready=lambda: True, call_async=lambda r: Done(ns(trajectory_states=ns(trajectory_id=ids))))
            try:
                n.finish_and_save_map()
            except KeyboardInterrupt:
                pass
            runs.append(dict(flavor=flavor, existing=existing, ids=ids, finished=finished, written=[[w[0].replace(tmp, "$TMP"), w[1]] for w in written],
                             cmds=[dict(cmd=c["cmd"] if isinstance(c["cmd"], str) else [x.replace(tmp, "$TMP") for x in c["cmd"]], timeout=c["timeout"], cwd=(c["cwd"] or "").replace(tmp, "$TMP")) for c in cmds]))
    maps_dir_rel = maps_dir.replace(tmp, "$TMP")
    # PGM conversion on the real map, on ascii, and on bad input.
    pgm_cases = []

    def pgm(name, data):
        src, dst = os.path.join(tmp, "a.pgm"), os.path.join(tmp, "a.png")
        with open(src, "wb") as f:
            f.write(data)
        if os.path.exists(dst):
            os.remove(dst)
        try:
            t0 = real_time.perf_counter()
            fm_urs.FinishMapNode._pgm_to_png(src, dst)
            secs = real_time.perf_counter() - t0
            png = open(dst, "rb").read()
            import zlib, struct
            pos, raw, ihdr = 8, b"", None
            while pos < len(png):
                ln = struct.unpack(">I", png[pos:pos + 4])[0]
                tag = png[pos + 4:pos + 8]
                body = png[pos + 8:pos + 8 + ln]
                if tag == b"IHDR":
                    ihdr = list(body)
                if tag == b"IDAT":
                    raw = zlib.decompress(body)
                pos += 12 + ln
            pgm_cases.append(dict(name=name, ok=True, ihdr=ihdr, raw_len=len(raw), raw_crc=zlib.crc32(raw) & 0xffffffff, png_len=len(png), seconds=secs, data=list(data) if len(data) < 200 else None))
        except ValueError as e:
            pgm_cases.append(dict(name=name, ok=False, data=list(data)))

    pgm("real_f", open(os.path.join(MAP_DIR, "f.pgm"), "rb").read())
    pgm("p5_small", b"P5\n# comment\n2 2\n255\n\x01\x02\x03\x04")
    pgm("p2", b"P2\n3 2\n255\n1 2 3\n4 5 6\n")
    pgm("p2_short", b"P2\n3 2\n255\n1 2 3 4\n")
    pgm("trunc", b"P5\n2 2\n255\n\x01\x02")
    pgm("sixteen", b"P5\n1 1\n65535\n\x00\x01")
    pgm("magic", b"P6\n1 1\n255\n\x00\x01\x02")
    pgm("p2_bad", b"P2\n1 1\n255\n999\n")
    y_text = "image: /abs/path.pgm\nmode: trinary\nresolution: 0.05\nimage_x: 1\n"
    p = os.path.join(tmp, "y.yaml")
    open(p, "w").write(y_text)
    fm_urs.FinishMapNode._fix_yaml_image_path(types.SimpleNamespace(get_logger=lambda: Logger()), p, "m.png")
    y_out = open(p).read()
    shutil.rmtree(tmp)

    gv = load(os.path.join(URS, "stack_master/scripts/global_velocity_planner.py"), "gv_mod")
    wp = wpnts_of("global_traj_wpnts_iqp")
    plan_out = {}
    for ver in ("SIM", "CAR"):
        Node.overrides = dict(racecar_version=ver, save_csv=False)
        n = gv.VelocityPlanner()
        msg = WpntArray(copy.deepcopy(wp))
        cap = {}
        real_calc = gv.calc_vel_profile

        def spy(**k):
            cap.update(k)
            return real_calc(**k)

        gv.calc_vel_profile = spy
        t0 = real_time.perf_counter()
        n.wpnts_callback(msg)
        secs = real_time.perf_counter() - t0
        gv.calc_vel_profile = real_calc
        out_msg = n.glb_wpnts_pub.msgs[-1]
        tmp = tempfile.mkdtemp()
        n.veh_dyn_dir = tmp
        n._save_csvs()
        csvs = {f: open(os.path.join(tmp, f)).read() for f in os.listdir(tmp)}
        shutil.rmtree(tmp)
        plan_out[ver] = dict(v_max=cap["v_max"], drag=cap["drag_coeff"], mass=cap["m_veh"], filt=cap["filt_window"], exp=cap["dyn_model_exp"], closed=cap["closed"], ggv=cap["ggv"], ax=cap["ax_max_machines"], bx=cap["b_ax_max_machines"],
                             kappa_head=cap["kappa"][:5], el_head=cap["el_lengths"][:5], n=len(cap["kappa"]), vx=[w.vx_mps for w in out_msg.wpnts], ax_out=[w.ax_mps2 for w in out_msg.wpnts], csvs=csvs, seconds=secs)
    dump("misc", dict(imu=imu, yaw_cfg=yaw_cfg, yaw_from_cfg=yaml.safe_load(yaw_cfg)["/**"]["ros__parameters"]["vesc_imu_rot_to_vesc_imu"]["rpy"][2], carto=carto_out, finish_runs=runs, maps_dir=maps_dir_rel, pgm=pgm_cases, yaml_fix=[y_text, y_out], planner=plan_out))


# ---------------------------------------------------------------------------- system identification
def gen_sysid():
    base = os.path.join(URS, "TODO/system_identification")
    lk = load(os.path.join(base, "steering_lookup/steering_lookup/lookup_steer_angle.py"), "lk_mod")
    lk3 = load(os.path.join(base, "steering_lookup/steering_lookup/lookup_steer_angle_long_acc.py"), "lk3_mod")
    idc = load(os.path.join(base, "id_controller/id_controller/controller_node.py"), "idc_mod")
    cfg = os.path.join(base, "steering_lookup/cfg")
    rng = np.random.default_rng(8)
    tables = []
    for name in ("UNICORN2-0410_pacejka_lookup_table.csv", "UNICORN2-0322_pacejka_lookup_table.csv"):
        obj = lk.LookupSteerAngle.__new__(lk.LookupSteerAngle)
        obj.lu = np.loadtxt(os.path.join(cfg, name), delimiter=",")
        cases = []
        for _ in range(400):
            a, v = float(rng.uniform(-14, 14)), float(rng.uniform(-1, 15))
            cases.append([a, v, float(obj.lookup_steer_angle(a, v))])
        cases += [[0.0, 3.0, float(obj.lookup_steer_angle(0.0, 3.0))], [100.0, 100.0, float(obj.lookup_steer_angle(100.0, 100.0))]]
        tables.append(dict(file=name, cases=cases))
    npy = []
    for name in ("UNICORN2-0325-test3_pacejka_lookup_table.npy",):
        obj = lk3.LookupSteerAngle.__new__(lk3.LookupSteerAngle)
        obj.lu = np.load(os.path.join(cfg, name))
        cases = []
        for _ in range(300):
            a, v, l = float(rng.uniform(-14, 14)), float(rng.uniform(0, 12)), float(rng.uniform(-8, 8))
            cases.append([a, v, l, float(obj.lookup_steer_angle(a, v, l))])
        npy.append(dict(file=name, shape=list(obj.lu.shape), cases=cases))
    pure = [[list(a), v, [float(x) for x in lk.find_closest_neighbors(np.array(a), v)]] for a, v in [([0.0, 1.0, 2.0, 3.0], 1.2), ([0.0, 1.0, 2.0, 3.0], 1.8), ([0.0, 1.0, 2.0], 0.1), ([0.0, 1.0, 2.0], 5.0), ([0.0, 1.0, float("nan"), 5.0], 4.0), ([3.0, 2.0, 1.0], 1.9)]]

    runs = []
    variants = [dict(experiment=e) for e in range(1, 8)] + [dict(experiment=6, acc_profile=p) for p in (1, 2, 3, 9)] + [dict(experiment=9)]
    for over in variants:
        Node.overrides = dict(over)
        Clock.now_ns = 10 ** 9
        n = idc.IDController()
        tr = []
        for i in range(0, 960):
            Clock.now_ns = 10 ** 9 + i * 33_333_333
            for p in n.pubs.values():
                p.msgs.clear()
            n.loop()
            t = n.get_time() - n.start_time
            row = {k: [m.data for m in p.msgs] for k, p in n.pubs.items() if k != "drive_topic" and p.msgs}
            d = n.cmd_pub.msgs
            if d:
                row["drive"] = [[m.drive.steering_angle, m.drive.speed, m.drive.acceleration, m.drive.jerk] for m in d]
            tr.append([t, row])
        runs.append(dict(params=over, trace=tr))
    dump("sysid", dict(tables=tables, npy=npy, pure=pure, runs=runs))


def main():
    os.makedirs(OUT, exist_ok=True)
    only = set(sys.argv[1:])
    steps = dict(mux=gen_mux, keyboard=gen_keyboard, sectors=gen_sectors, ot=gen_ot, frenet=gen_frenet, lap=gen_lap, pitwall=gen_pitwall, elrs=gen_elrs, vesc=gen_vesc, misc=gen_misc, sysid=gen_sysid)
    for name, fn in steps.items():
        if not only or name in only:
            t = real_time.perf_counter()
            fn()
            print(f"  {name} took {real_time.perf_counter() - t:.1f}s")
    if not only or "odom" in only:
        gen_online(gen_odom_calib())


if __name__ == "__main__":
    main()
