"""Runs the ORIGINAL gp_traj_predictor nodes without ROS. Shared by the fixture and bench scripts.

`ccma`, which gaussian_process_opp_traj.py imports, is not part of the stack; the stack installs
git+https://github.com/ForzaETH/CCMA.git, vendored at baseline/vendor. Pass ccma_dir=baseline/vendor to
install_stubs to use it. Without it, `ccma` is a pass-through stub that skips the smoothing itself.
"""
import copy
import json
import os
import sys
import threading
import types

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
URS = os.path.join(ROOT, "unicorn-racing-stack")
SRC = os.path.join(URS, "prediction/gp_traj_predictor/src")
MAP = os.path.join(URS, "stack_master/maps/f/global_waypoints.json")
FIXTURES = os.path.join(HERE, "fixtures")


class Bag:
    def __init__(self, **kw):
        self.__dict__.update(kw)


class Any_:
    """Marker-like object: any attribute exists and can be set."""
    CYLINDER, SPHERE, ADD, DELETE, DELETEALL = 3, 2, 0, 2, 3

    def __init__(self, **kw):
        self.__dict__.update(kw)

    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        v = Any_()
        self.__dict__[name] = v
        return v


def msg_class(name, **defaults):
    def init(self, **kw):
        for k, v in defaults.items():
            setattr(self, k, list(v) if isinstance(v, list) else v)
        self.header = Bag(stamp=Bag(sec=0, nanosec=0), frame_id="")
        self.__dict__.update(kw)
    return type(name, (), {"__init__": init})


OBST_FIELDS = dict(id=0, s_start=0.0, s_end=0.0, d_right=0.0, d_left=0.0, x_m=0.0, y_m=0.0, theta=0.0,
                   is_actually_a_gap=False, s_center=0.0, d_center=0.0, size=0.0, vs=0.0, vd=0.0, s_var=0.0,
                   d_var=0.0, vs_var=0.0, vd_var=0.0, is_static=False, is_visible=False)
Obstacle = msg_class("Obstacle", **OBST_FIELDS)
ObstacleArray = msg_class("ObstacleArray", obstacles=[])
Wpnt = msg_class("Wpnt", id=0, s_m=0.0, d_m=0.0, x_m=0.0, y_m=0.0, d_right=0.0, d_left=0.0, psi_rad=0.0,
                 kappa_radpm=0.0, vx_mps=0.0, ax_mps2=0.0)
WpntArray = msg_class("WpntArray", wpnts=[])
OppWpnt = msg_class("OppWpnt", id=0, s_m=0.0, d_m=0.0, x_m=0.0, y_m=0.0, proj_vs_mps=0.0, vd_mps=0.0, d_var=0.0, vs_var=0.0)
OpponentTrajectory = msg_class("OpponentTrajectory", lap_count=0.0, opp_is_on_trajectory=False, oppwpnts=[])
ProjOppPoint = msg_class("ProjOppPoint", s=0.0, d=0.0, vs=0.0, vd=0.0, is_static=False, is_visible=False, time=0.0,
                         s_var=0.0, d_var=0.0, vs_var=0.0, vd_var=0.0)
ProjOppTraj = msg_class("ProjOppTraj", lapcount=0.0, nrofpoints=0.0, opp_is_on_trajectory=False, detections=[])
Prediction = msg_class("Prediction", id=0, pred_x=0.0, pred_y=0.0, pred_yaw=0.0, pred_vx=0.0, pred_s=0.0, pred_d=0.0, pred_epsi=0.0, pred_vs=0.0)
PredictionArray = msg_class("PredictionArray", id=0, dt=0.0, predictions=[])
Odometry = msg_class("Odometry")


class Clock:
    now_s = 0.0

    def now(self):
        return Bag(nanoseconds=int(Clock.now_s * 1e9), to_msg=lambda: Bag(sec=0, nanosec=0))


class Pub:
    """Records deep copies, like the serialization a real publish does."""

    def __init__(self, topic, owner):
        self.topic, self.owner = topic, owner

    def publish(self, msg):
        sink = type(self.owner).sink
        if sink is not None and "marker" not in self.topic and not self.topic.startswith("/opponent_predict/"):
            sink(self.topic, copy.deepcopy(msg))


class Node:
    sink = None

    def __init__(self, name):
        self._params = {}

    def create_publisher(self, _t, topic, _q):
        return Pub(topic, self)

    def create_subscription(self, *a):
        return None

    def create_service(self, *a):
        return None

    def create_client(self, *a):
        return None

    def create_rate(self, hz):
        return Bag(sleep=lambda: None)

    def get_logger(self):
        return Bag(info=lambda *a: None)

    def get_clock(self):
        return Clock()

    def declare_parameter(self, name, default):
        self._params[name] = default

    def get_parameter(self, name):
        return Bag(value=self._params[name])

    def add_on_set_parameters_callback(self, cb):
        pass

    def destroy_subscription(self, s):
        pass


class PassThroughCCMA:
    """Stands in for ccma.CCMA, which is unavailable here. NOT the original algorithm."""

    def __init__(self, w_ma=5, w_cc=3):
        pass

    def filter(self, points):
        return points


def install_stubs(ccma_dir=None):
    def mod(name, **attrs):
        m = types.ModuleType(name)
        m.__dict__.update(attrs)
        sys.modules[name] = m
        return m

    rclpy = mod("rclpy", ok=lambda: True, init=lambda: None, shutdown=lambda: None, spin_once=lambda *a, **k: None,
                spin_until_future_complete=lambda *a, **k: None)
    mod("rclpy.executors", SingleThreadedExecutor=lambda: Bag(add_node=lambda n: None, remove_node=lambda n: None, spin_once=lambda **k: None),
        MultiThreadedExecutor=lambda num_threads=2: Bag(add_node=lambda n: None, spin=lambda: None, shutdown=lambda: None))
    mod("rclpy.node", Node=Node)
    rclpy.executors = sys.modules["rclpy.executors"]
    rclpy.node = sys.modules["rclpy.node"]
    f = mod("f110_msgs")
    f.msg = mod("f110_msgs.msg", ObstacleArray=ObstacleArray, Obstacle=Obstacle, WpntArray=WpntArray, Wpnt=Wpnt, OppWpnt=OppWpnt,
                OpponentTrajectory=OpponentTrajectory, ProjOppPoint=ProjOppPoint, ProjOppTraj=ProjOppTraj,
                Prediction=Prediction, PredictionArray=PredictionArray)
    n = mod("nav_msgs")
    n.msg = mod("nav_msgs.msg", Odometry=Odometry)
    v = mod("visualization_msgs")
    v.msg = mod("visualization_msgs.msg", Marker=Any_, MarkerArray=lambda: Bag(markers=[]))
    s = mod("std_msgs")
    s.msg = mod("std_msgs.msg", Bool=lambda data=False: Bag(data=data), Float32=Bag, String=Bag, Header=lambda **k: Bag(**k))
    fc = mod("frenet_conversion_msgs")
    fc.srv = mod("frenet_conversion_msgs.srv", Glob2FrenetArr=Bag, Frenet2GlobArr=Bag)
    ss = mod("std_srvs")
    ss.srv = mod("std_srvs.srv", SetBool=Bag(Response=Bag))
    rc = mod("rcl_interfaces")
    rc.msg = mod("rcl_interfaces.msg", SetParametersResult=Bag)
    mod("tf_transformations", euler_from_quaternion=lambda q: (0, 0, 0))
    sys.path[:0] = [SRC, os.path.join(URS, "race_utils/f110_utils/libs/frenet_conversion")]
    if ccma_dir:
        sys.path.insert(0, ccma_dir)
    else:
        mod("ccma", CCMA=PassThroughCCMA)


def load_wpnts(key="global_traj_wpnts_iqp"):
    raw = json.load(open(MAP))[key]["wpnts"]
    return [Wpnt(**{k: w[k] for k in ("id", "s_m", "d_m", "x_m", "y_m", "d_right", "d_left", "psi_rad", "kappa_radpm", "vx_mps", "ax_mps2")}) for w in raw]


class Stop(Exception):
    pass


class GpThread:
    """Runs the blocking get_gp_opp_traj loop, handing it one message at a time."""

    def __init__(self, node):
        self.node = node
        self.inbox = None
        self.go = threading.Semaphore(0)
        self.done = threading.Semaphore(0)
        self.error = None
        self.closed = False
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self.thread.start()
        self.done.acquire()

    def wait(self):
        self.done.release()
        self.go.acquire()
        if self.closed:
            raise Stop()
        return self.inbox

    def _run(self):
        try:
            self.node.get_gp_opp_traj()
        except Stop:
            pass
        except Exception as e:  # The real process would die here.
            self.error = type(e).__name__ + ": " + str(e)
            self.done.release()

    def feed(self, msg):
        if self.error:
            return False
        self.inbox = msg
        self.go.release()
        self.done.acquire()
        return self.error is None

    def close(self):
        self.closed = True
        self.go.release()


def clean(v):
    """JSON-safe: NaN and infinities become null."""
    if isinstance(v, dict):
        return {k: clean(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [clean(x) for x in v]
    if isinstance(v, np.ndarray):
        return clean(v.tolist())
    if isinstance(v, (bool, np.bool_)):
        return bool(v)
    if isinstance(v, (int, np.integer)):
        return int(v)
    if isinstance(v, (float, np.floating)):
        v = float(v)
        return v if np.isfinite(v) else None
    return v


def dump(name, obj):
    os.makedirs(FIXTURES, exist_ok=True)
    path = os.path.join(FIXTURES, name)
    with open(path, "w") as f:
        json.dump(clean(obj), f, allow_nan=False, separators=(",", ":"))
    print(f"{path}: {os.path.getsize(path) / 1e6:.2f} MB", flush=True)
