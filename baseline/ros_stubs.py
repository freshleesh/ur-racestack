"""Stubs of rclpy and the ROS message modules, so the ORIGINAL node classes run without ROS.

install() must be called before importing an original node module. Publishers record what was
published, subscriptions and timers record their callbacks, and parameters come from a dict.
ReplayRandom is the generator mirrored by unicorn_pf::rng::ReplayRng.
"""
import math
import os
import sys
import types

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
PROJECT = os.path.abspath(os.path.join(ROOT, ".."))
URS = os.path.join(PROJECT, "unicorn-racing-stack")
CAC = os.path.join(PROJECT, "creating_autonomous_car")
RANGE_LIBC_BUILD = os.path.join(ROOT, "baseline", ".range_libc")


class Msg:
    """Attribute bag: reading an unset attribute creates a nested Msg, as nested ROS fields exist."""
    DELETEALL = 3
    DELETE = 2
    ADD = 0
    SPHERE = 2
    CUBE = 1
    CYLINDER = 3
    TEXT_VIEW_FACING = 9

    def __init__(self, **kw):
        self.__dict__.update(kw)

    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        value = Msg()
        object.__setattr__(self, name, value)
        return value

    def __setitem__(self, key, value):
        self.__dict__.setdefault("_items", {})[str(key)] = value

    def __bool__(self):
        return bool(self.__dict__)


LIST_FIELDS = {"ObstacleArray": ["obstacles"], "MarkerArray": ["markers"], "OpponentTrajectory": ["oppwpnts"],
               "WpntArray": ["wpnts"]}
OBSTACLE_FIELDS = ("s_start", "s_end", "d_right", "d_left", "x_m", "y_m", "theta", "s_center", "d_center", "size", "vs", "vd")


def msg_class(name):
    def init(self, **kw):
        for f in LIST_FIELDS.get(name, ()):
            self.__dict__[f] = []
        if name == "Obstacle":
            for f in OBSTACLE_FIELDS:
                self.__dict__[f] = 0.0
        self.__dict__.update(kw)
    return type(name, (Msg,), {"__init__": init})


class Publisher:
    def __init__(self, topic):
        self.topic = topic
        self.msgs = []

    def publish(self, m):
        self.msgs.append(m)

    def get_subscription_count(self):
        return 0

    @property
    def last(self):
        return self.msgs[-1] if self.msgs else None


class _Log:
    def __getattr__(self, name):
        return lambda *a, **k: None


class Stamp:
    def __init__(self, t):
        self.sec = int(math.floor(t))
        self.nanosec = int(round((t - self.sec) * 1e9))
        self.t = t


class FakeTime:
    def __init__(self, t):
        self.nanoseconds = int(round(t * 1e9))
        self.t = t

    def __sub__(self, other):
        return FakeTime(self.t - other.t)

    def to_msg(self):
        return Stamp(self.t)


class Clock:
    def __init__(self):
        self.t = 0.0

    def now(self):
        return FakeTime(self.t)


class Param:
    def __init__(self, value):
        self.value = value


PARAMS = {}
MAP_MESSAGE = None


class Node:
    def __init__(self, name="node", **kw):
        self._name = name
        self._params = dict(PARAMS)
        self._declared = {}
        self.pubs = {}
        self.subs = {}
        self.timers = []
        self.clock = Clock()

    def declare_parameter(self, name, default=None, descriptor=None):
        self._declared[name] = True
        self._params.setdefault(name, default)
        return Param(self._params[name])

    def declare_parameters(self, namespace="", parameters=()):
        for name, default in parameters:
            self.declare_parameter(name, default)

    def has_parameter(self, name):
        return name in self._params

    def get_parameter(self, name):
        return Param(self._params.get(name))

    def set_descriptor(self, **kw):
        pass

    def get_logger(self):
        return _Log()

    def get_clock(self):
        return self.clock

    def create_publisher(self, typ, topic, *a, **k):
        p = Publisher(topic)
        self.pubs[topic] = p
        return p

    def create_subscription(self, typ, topic, cb, *a, **k):
        self.subs.setdefault(topic, []).append(cb)
        return cb

    def create_timer(self, period, cb, **k):
        self.timers.append((period, cb))
        return cb

    def create_client(self, typ, name):
        return _MapClient()

    def destroy_node(self):
        pass


class _MapClient:
    def wait_for_service(self, timeout_sec=None):
        return True

    def call_async(self, req):
        return types.SimpleNamespace(result=lambda: types.SimpleNamespace(map=MAP_MESSAGE))


def quaternion_from_euler(roll, pitch, yaw):
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    return np.array([sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
                     cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy])


def euler_from_quaternion(q):
    x, y, z, w = q
    return (math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
            math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))),
            math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


class TfBuffer:
    transform = None  # (x, y, yaw); None raises, like a missing TF.

    def lookup_transform(self, *a, **k):
        if TfBuffer.transform is None:
            raise RuntimeError("no tf")
        x, y, yaw = TfBuffer.transform
        return Msg(transform=Msg(translation=Msg(x=x, y=y, z=0.0),
                                 rotation=Msg(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))))


def _module(name, **attrs):
    m = types.ModuleType(name)
    m.__dict__.update(attrs)
    sys.modules[name] = m
    return m


def install():
    msgs = {
        "std_msgs.msg": ["String", "Header", "Float32MultiArray", "Empty", "Float32", "Bool", "ColorRGBA"],
        "sensor_msgs.msg": ["LaserScan"],
        "visualization_msgs.msg": ["Marker", "MarkerArray", "InteractiveMarker", "InteractiveMarkerControl",
                                   "InteractiveMarkerFeedback"],
        "geometry_msgs.msg": ["Point", "Pose", "PoseStamped", "PoseArray", "Quaternion", "PolygonStamped",
                              "Polygon", "Point32", "PoseWithCovarianceStamped", "PointStamped",
                              "TransformStamped", "Transform", "Twist"],
        "nav_msgs.msg": ["Odometry", "OccupancyGrid"],
        "ackermann_msgs.msg": ["AckermannDriveStamped"],
        "f110_msgs.msg": ["ObstacleArray", "Obstacle", "WpntArray", "OpponentTrajectory", "OppWpnt"],
        "rcl_interfaces.msg": ["ParameterDescriptor"],
    }
    for mod, names in msgs.items():
        pkg = mod.split(".")[0]
        if pkg not in sys.modules:
            _module(pkg)
        m = _module(mod, **{n: msg_class(n) for n in names})
        sys.modules[pkg].msg = m
    sys.modules["nav_msgs"].srv = _module("nav_msgs.srv", GetMap=types.SimpleNamespace(Request=Msg))

    qos = types.SimpleNamespace(
        qos_profile_sensor_data="sensor", QoSProfile=lambda **k: dict(k),
        ReliabilityPolicy=Msg(BEST_EFFORT=1, RELIABLE=2), DurabilityPolicy=Msg(VOLATILE=1, TRANSIENT_LOCAL=2),
        QoSReliabilityPolicy=Msg(RELIABLE=2), QoSHistoryPolicy=Msg(KEEP_LAST=1), QoSDurabilityPolicy=Msg(TRANSIENT_LOCAL=2))
    rclpy = _module("rclpy", init=lambda **k: None, spin=lambda *a: None, shutdown=lambda: None,
                    spin_until_future_complete=lambda *a, **k: None, spin_once=lambda n, **k: SPIN_HOOK(n))
    rclpy.node = _module("rclpy.node", Node=Node)
    rclpy.qos = _module("rclpy.qos", **vars(qos))
    rclpy.time = _module("rclpy.time", Time=type("Time", (), {"from_msg": staticmethod(lambda s: s), "to_msg": lambda self: Stamp(0.0)}))
    rclpy.duration = _module("rclpy.duration", Duration=lambda seconds=0: types.SimpleNamespace(seconds=seconds, to_msg=lambda: seconds))
    rclpy.parameter = _module("rclpy.parameter", ParameterType=Msg(PARAMETER_STRING=1, PARAMETER_DOUBLE=2, PARAMETER_INTEGER=3, PARAMETER_BOOL=4))
    rclpy.executors = _module("rclpy.executors", MultiThreadedExecutor=object)
    rclpy.callback_groups = _module("rclpy.callback_groups", ReentrantCallbackGroup=object, MutuallyExclusiveCallbackGroup=object)
    _module("tf_transformations", quaternion_from_euler=quaternion_from_euler, euler_from_quaternion=euler_from_quaternion)
    _module("tf2_ros", TransformBroadcaster=lambda n: Publisher("tf") , Buffer=TfBuffer, TransformListener=lambda *a: None)
    sys.modules["tf2_ros"].TransformBroadcaster = lambda n: types.SimpleNamespace(sendTransform=lambda t: None)
    _module("launch_ros")
    _module("pitwall", init=lambda n: None, event=lambda s: EVENTS.append(s))
    _module("interactive_markers", InteractiveMarkerServer=lambda *a: Msg(insert=lambda *a, **k: None, applyChanges=lambda: None))
    if RANGE_LIBC_BUILD not in sys.path:
        sys.path.insert(0, RANGE_LIBC_BUILD)


EVENTS = []
SPIN_HOOK = lambda node: None  # noqa: E731


def load_map_message(yaml_path):
    """What nav2_map_server serves for a trinary map."""
    import yaml
    from PIL import Image
    meta = yaml.safe_load(open(yaml_path))
    img = np.array(Image.open(os.path.join(os.path.dirname(yaml_path), meta["image"])).convert("L")).astype(np.float64)
    shade = img / 255.0
    occ = shade if meta.get("negate", 0) else 1.0 - shade
    data = np.where(occ > meta.get("occupied_thresh", 0.65), 100, np.where(occ < meta.get("free_thresh", 0.25), 0, -1))
    data = np.flipud(data).astype(int)
    h, w = data.shape
    q = Msg(x=0.0, y=0.0, z=math.sin(meta["origin"][2] / 2), w=math.cos(meta["origin"][2] / 2))
    return Msg(info=Msg(width=w, height=h, resolution=float(meta["resolution"]),
                        origin=Msg(position=Msg(x=float(meta["origin"][0]), y=float(meta["origin"][1])), orientation=q)),
               data=data.flatten().tolist())


class ReplayRandom:
    """np.random replacement drawing from an LCG, for bit-comparable filter runs."""

    def __init__(self, seed):
        self.state = seed

    def _u(self):
        self.state = (self.state * 6364136223846793005 + 1442695040888963407) & (2**64 - 1)
        return (self.state >> 11) * (1.0 / (1 << 53))

    def random(self, size):
        return np.array([self._u() for _ in range(size)])

    def _z(self):
        u1 = 1.0 - self._u()
        u2 = self._u()
        return math.sqrt(-2.0 * math.log(u1)) * math.cos(2 * math.pi * u2)

    def normal(self, loc=0.0, scale=1.0, size=None):
        return np.array([loc + scale * self._z() for _ in range(size)])

    def randint(self, low, high, size):
        return np.array([low + int(self._u() * (high - low)) for _ in range(size)])

    def choice(self, a, size, p):
        cdf = np.cumsum(p)
        cdf /= cdf[-1]
        return np.asarray(a)[cdf.searchsorted(self.random(size), side="right")]


class NumpyProxy:
    """Stands in for the module's `np`, swapping only np.random (and np.product removed in NumPy 2)."""

    def __init__(self, rng):
        self.random = rng
        self.product = np.prod

    def __getattr__(self, name):
        return getattr(np, name)
