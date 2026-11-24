#!/usr/bin/env python3
"""Generate golden fixtures for crates/unicorn-perception from the ORIGINAL code.

detect.cpp has no Python original, so its real source files are compiled, unmodified, against
stub ROS and OpenCV headers (baseline/cpp_harness) and driven through their own callbacks.
multi_tracking.py runs as is, with rclpy and the message modules stubbed in sys.modules.

Scans come from unicorn-sim through crates/unicorn-perception/examples/gen_perception_scans.rs.
Run from anywhere:  baseline/.env/bin/python baseline/gen_perception_fixtures.py
"""
import importlib.util
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
import types
from dataclasses import dataclass

# The originals are imported from unicorn-racing-stack, which must stay untouched.
sys.dont_write_bytecode = True

HERE = os.path.dirname(os.path.abspath(__file__))
WORKSPACE = os.path.dirname(HERE)
ROOT = os.path.dirname(WORKSPACE)
URS = os.path.join(ROOT, "unicorn-racing-stack")
LIBS = os.path.join(URS, "race_utils/f110_utils/libs")
BUILD = os.path.join(WORKSPACE, "target/unicorn-perception/harness")
FIX = os.path.join(HERE, "fixtures")
MAP_DIR = os.path.join(URS, "stack_master/maps/f")
PARAMS_YAML = os.path.join(URS, "stack_master/config/opponent_tracker_params.yaml")
HARNESS = os.path.join(BUILD, "detect_harness")
CARGO = os.path.expanduser("~/.cargo/bin/cargo")


# --------------------------------------------------------------------------------------------
# ROS stubs for the Python originals
# --------------------------------------------------------------------------------------------
class _Any:
    """Stand-in for Marker sub-messages: attributes spring into existence."""
    def __getattr__(self, name):
        value = _Any()
        object.__setattr__(self, name, value)
        return value


class Marker(_Any):
    SPHERE, CUBE, DELETE, ADD = 2, 1, 2, 0


class MarkerArray:
    def __init__(self):
        self.markers = []


@dataclass
class Obstacle:
    """Compared by value like a real rosidl message, which `list.remove` relies on."""
    id: int = 0
    s_start: float = 0.0
    s_end: float = 0.0
    d_right: float = 0.0
    d_left: float = 0.0
    x_m: float = 0.0
    y_m: float = 0.0
    is_actually_a_gap: bool = False
    s_center: float = 0.0
    d_center: float = 0.0
    size: float = 0.0
    vs: float = 0.0
    vd: float = 0.0
    s_var: float = 0.0
    d_var: float = 0.0
    vs_var: float = 0.0
    vd_var: float = 0.0
    is_static: bool = False
    is_visible: bool = False


class ObstacleArray:
    def __init__(self):
        self.header = _Any()
        self.obstacles = []


class Publisher:
    def __init__(self):
        self.last = None

    def publish(self, msg):
        # The node reuses one array object for both publishes, so copy the list here.
        self.last = list(msg.obstacles) if hasattr(msg, "obstacles") else msg


class _Value:
    def __init__(self, value):
        self.value = value


class Node:
    overrides = {}

    def __init__(self, name, **kw):
        self._params = dict(Node.overrides)

    def has_parameter(self, name):
        return name in self._params

    def declare_parameter(self, name, value=None):
        self._params[name] = value

    def get_parameter(self, name):
        return _Value(self._params[name])

    def create_subscription(self, *a, **k):
        return None

    def create_publisher(self, *a, **k):
        return Publisher()

    def create_timer(self, *a, **k):
        return object()

    def get_logger(self):
        return types.SimpleNamespace(info=lambda *a: None, warn=lambda *a: None, error=lambda *a: None)


class _Duration:
    def __init__(self, seconds=0.0):
        self.seconds = seconds

    def to_msg(self):
        return self


def _module(name, **attrs):
    m = types.ModuleType(name)
    m.__dict__.update(attrs)
    sys.modules[name] = m
    return m


def install_stubs():
    _module("rclpy", Parameter=types.SimpleNamespace(Type=types.SimpleNamespace(BOOL=1, NOT_SET=0)),
            init=lambda **k: None, spin=lambda n: None, shutdown=lambda: None)
    _module("rclpy.node", Node=Node)
    _module("rclpy.parameter_event_handler", ParameterEventHandler=lambda n: types.SimpleNamespace(
        add_parameter_event_callback=lambda callback=None: None))
    _module("rclpy.duration", Duration=_Duration)
    _module("rclpy.qos", qos_profile_sensor_data=None, QoSProfile=lambda **k: None,
            DurabilityPolicy=types.SimpleNamespace(TRANSIENT_LOCAL=1),
            HistoryPolicy=types.SimpleNamespace(KEEP_LAST=1))
    _module("ament_index_python")
    _module("ament_index_python.packages", get_package_share_directory=lambda p: "/nonexistent")
    for pkg in ["std_msgs", "f110_msgs", "sensor_msgs", "nav_msgs", "visualization_msgs"]:
        _module(pkg)
    _module("std_msgs.msg", Float32=_Any)
    _module("f110_msgs.msg", WpntArray=_Any, ObstacleArray=ObstacleArray, Obstacle=Obstacle)
    _module("sensor_msgs.msg", LaserScan=_Any)
    _module("nav_msgs.msg", Odometry=_Any, OccupancyGrid=_Any)
    _module("visualization_msgs.msg", Marker=Marker, MarkerArray=MarkerArray)
    sys.path.insert(0, os.path.join(LIBS, "frenet_conversion"))
    sys.path.insert(0, os.path.join(LIBS, "grid_filter"))


def load_tracking_module():
    spec = importlib.util.spec_from_file_location(
        "multi_tracking", os.path.join(URS, "perception/scripts/multi_tracking.py"))
    module = importlib.util.module_from_spec(spec)
    sys.modules["multi_tracking"] = module
    spec.loader.exec_module(module)
    return module


# --------------------------------------------------------------------------------------------
# Inputs
# --------------------------------------------------------------------------------------------
def yaml_blocks():
    import yaml
    with open(PARAMS_YAML) as f:
        data = yaml.safe_load(f)
    return data["detect"]["ros__parameters"], data["tracking"]["ros__parameters"]


def raceline():
    with open(os.path.join(MAP_DIR, "global_waypoints.json")) as f:
        return json.load(f)["global_traj_wpnts_iqp"]["wpnts"]


def build_inputs():
    os.makedirs(BUILD, exist_ok=True)
    subprocess.check_call([
        "g++", "-std=c++17", "-O2", "-Wno-unused-result",
        f"-I{HERE}/cpp_harness/stubs",
        f"-I{URS}/perception/include",
        f"-I{LIBS}/grid_filter/include",
        f"-I{LIBS}/frenet_conversion/include",
        f"{HERE}/cpp_harness/detect_harness.cpp", "-o", HARNESS])
    env = dict(os.environ, CARGO_TARGET_DIR=os.path.join(WORKSPACE, "target/unicorn-perception"))
    subprocess.check_call([CARGO, "run", "--release", "-q", "-p", "unicorn-perception",
                           "--example", "gen_perception_scans", "--", BUILD], cwd=WORKSPACE, env=env)
    with open(os.path.join(BUILD, "perception_scans.json")) as f:
        return json.load(f)


# --------------------------------------------------------------------------------------------
# C++ detection
# --------------------------------------------------------------------------------------------
def fh(v):
    """A lossless text form of a float for the harness (strtod reads hex floats, inf, nan)."""
    v = float(v)
    return repr(v) if not math.isfinite(v) else v.hex()


def map_setup(tmp, name, yaml_text, gray):
    """Makes share/maps/<name>/ and the raw grey file the stub's imread returns."""
    import numpy as np
    share = os.path.join(tmp, "share_" + name)
    d = os.path.join(share, "maps", name)
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, name + ".yaml"), "w") as f:
        f.write(yaml_text)
    gray_path = os.path.join(tmp, name + ".gray")
    with open(gray_path, "wb") as f:
        f.write(f"{gray.shape[1]} {gray.shape[0]}\n".encode())
        f.write(np.asarray(gray, dtype=np.uint8).tobytes())
    return share, gray_path


def write_case(path, share, map_name, params, wpnts, scan_bin, ticks, extra=()):
    with open(path, "w") as f:
        f.write(f"share {share}\ns map {map_name}\n")
        for k, v in params.items():
            if isinstance(v, bool):
                f.write(f"b {k} {int(v)}\n")
            elif isinstance(v, (int, float)):
                f.write(f"p {k} {fh(v)}\n")
        for w in wpnts:
            f.write(f"w {w['id']} {fh(w['s_m'])} {fh(w['x_m'])} {fh(w['y_m'])} {fh(w['psi_rad'])} "
                    f"{fh(w['d_left'])} {fh(w['d_right'])}\n")
        for line in extra:
            f.write(line + "\n")
        f.write(f"scan_bin {scan_bin}\n")
        for t in ticks:
            head = f"{t['offset']} {t['n']} {fh(t['angle_min'])} {fh(t['angle_increment'])}"
            if t["tf"] is None:
                f.write(f"tnone {head}\n")
            else:
                f.write("t " + head + " " + " ".join(fh(v) for v in t["tf"]) + "\n")


def run_harness(case, out, gray_path, repeats=None, pin=None):
    env = dict(os.environ, CV_STUB_GRAY=gray_path)
    cmd = [HARNESS, case, out]
    if repeats:
        cmd.append(str(repeats))
    if pin is not None:
        cmd = ["taskset", "-c", str(pin)] + cmd
    subprocess.check_call(cmd, env=env, stdout=subprocess.DEVNULL)
    with open(out) as f:
        return json.load(f)


def f_map():
    import cv2
    with open(os.path.join(MAP_DIR, "f.yaml")) as f:
        text = f.read()
    return text, cv2.imread(os.path.join(MAP_DIR, "f.png"), cv2.IMREAD_GRAYSCALE)


def scenario_ticks(meta, s):
    n = meta["num_beams"]
    return [{"offset": s["offset"] + k * n, "n": n, "angle_min": meta["angle_min"],
             "angle_increment": meta["angle_increment"], "tf": s["tf"][k]} for k in range(s["ticks"])]


def detect_scenarios(tmp, meta, detect_params, wpnts):
    import cv2
    import numpy as np
    text, gray = f_map()
    share, gray_path = map_setup(tmp, "f", text, gray)
    scan_bin = os.path.join(BUILD, "perception_scans.bin")
    out = {}
    for i, s in enumerate(meta["scenarios"]):
        case = os.path.join(tmp, f"det_{i}.case")
        dump = os.path.join(tmp, "eroded.bin")
        write_case(case, share, "f", detect_params, wpnts, scan_bin, scenario_ticks(meta, s),
                   extra=[f"erode_dump {dump}"])
        res = run_harness(case, os.path.join(tmp, f"det_{i}.json"), gray_path)
        out[s["name"]] = {"hash": s["hash"], "ticks": res["ticks"]}
    # The harness's stub erode must agree with real OpenCV, or the C++ baseline proves nothing.
    k = int(detect_params["filter_kernel_size"])
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (k, k))
    real = cv2.erode(cv2.flip(gray, 0), kernel)
    stubbed = np.fromfile(dump, dtype=np.uint8).reshape(gray.shape)
    assert np.array_equal(real, stubbed), "stub cv::erode differs from cv2.erode"
    print(f"stub erode == cv2.erode on f.png with kernel {k}")
    return out


def synthetic_gray():
    """A 60x60 room, 0.1 m cells, walls 2 cells thick, free cells 255, with a pillar."""
    import numpy as np
    g = np.full((60, 60), 255, dtype=np.uint8)
    g[:2, :] = g[-2:, :] = 0
    g[:, :2] = g[:, -2:] = 0
    g[10:14, 40:44] = 128
    return g


def detect_edge_cases(tmp, detect_params):
    """Hand-built scans that reach branches the realistic runs may not. Expected values come from
    the C++; the Rust test takes the same inputs."""
    import numpy as np
    gray = synthetic_gray()
    yaml_text = "resolution: 0.1\norigin: [-1.0, -2.0, 0]\n"
    share, gray_path = map_setup(tmp, "room", yaml_text, gray)
    # A straight path through the room, psi = 0.
    wpnts = [{"id": i, "s_m": 0.2 * i, "x_m": -1.0 + 0.2 * i, "y_m": 1.0, "psi_rad": 0.0,
              "d_left": 1.0, "d_right": 1.0} for i in range(21)]

    base = dict(detect_params, filter_kernel_size=1)
    tf_id = [1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]
    yaw30 = [0.5, 0.25, 0.0, 0.0, 0.0, math.sin(0.25), math.cos(0.25)]
    amin, inc = -2.0, 4.0 / 239
    n = 240
    wall = 2.5 * np.ones(n)

    def blob(ranges, lo, hi, r):
        out = ranges.copy()
        out[lo:hi] = r
        return out

    two = blob(blob(wall, 60, 75, 1.0), 160, 180, 1.5)
    bad = blob(blob(two, 0, 10, np.inf), 10, 20, np.nan)
    bad[20:25] = 0.0
    bad[25:30] = -1.0
    # Points hop between two nearby arcs, which exercises "move nearest cluster to the end".
    hop = wall.copy()
    for i in range(80, 140):
        hop[i] = 1.2 if i % 3 else 1.6

    cases = [
        ("two_blobs", base, [(two, tf_id)]),
        ("inf_nan_zero_negative", base, [(bad, tf_id)]),
        ("hop_between_clusters", dict(base, new_cluster_threshold_m=0.6), [(hop, tf_id)]),
        ("rotated_translated", base, [(two, yaw30)]),
        ("tilted_with_height", base, [(two, [1.0, 1.0, 0.3, 0.05, 0.1, 0.2, 0.97])]),
        ("non_unit_quaternion", base, [(two, [1.0, 1.0, 0.0, 0.0, 0.0, 0.5, 2.0])]),
        ("zero_quaternion", base, [(two, [1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0])]),
        ("tf_failure_after_good_tick", base, [(two, tf_id), (two, None), (two, tf_id)]),
        ("lambda_zero_negative_dmax", dict(base, lambda_deg=0.0), [(two, tf_id)]),
        ("sigma_large", dict(base, sigma=0.3), [(two, tf_id)]),
        ("min_size_n_large", dict(base, min_size_n=18), [(two, tf_id)]),
        ("min_size_n_negative", dict(base, min_size_n=-1), [(two, tf_id)]),
        ("max_size_small", dict(base, max_size_m=0.31), [(two, tf_id)]),
        ("min_size_large", dict(base, min_size_m=1.0, max_size_m=2.0), [(two, tf_id)]),
        ("kernel_seven", dict(base, filter_kernel_size=7), [(two, tf_id)]),
        ("kernel_even", dict(base, filter_kernel_size=4), [(two, tf_id)]),
        ("empty_scan", base, [(np.zeros(0), tf_id)]),
    ]
    out = []
    for i, (name, params, ticks) in enumerate(cases):
        scan_file = os.path.join(tmp, f"edge_{i}.bin")
        with open(scan_file, "wb") as f:
            offset, spec, stored = 0, [], []
            for ranges, tf in ticks:
                arr = np.asarray(ranges, dtype=np.float32)
                arr.tofile(f)
                spec.append({"offset": offset, "n": len(arr), "angle_min": amin,
                             "angle_increment": inc, "tf": tf})
                # JSON cannot hold inf or NaN, so they are stored as strings.
                stored.append({"ranges": [float(v) if math.isfinite(v) else str(v) for v in arr.tolist()],
                               "tf": tf})
                offset += len(arr)
        case = os.path.join(tmp, f"edge_{i}.case")
        write_case(case, share, "room", params, wpnts, scan_file, spec)
        res = run_harness(case, os.path.join(tmp, f"edge_{i}.json"), gray_path)
        out.append({"name": name, "params": {k: v for k, v in params.items() if isinstance(v, (int, float))},
                    "inputs": stored, "ticks": res["ticks"]})
    return {"map": {"width": 60, "height": 60, "resolution": 0.1, "origin": [-1.0, -2.0],
                    "gray": gray.flatten().tolist()},
            "wpnts": wpnts, "angle_min": float(np.float32(amin)), "angle_increment": float(np.float32(inc)),
            "cases": out}


def frenet_queries(tmp, detect_params, wpnts):
    import numpy as np
    text, gray = f_map()
    share, gray_path = map_setup(tmp, "f", text, gray)
    rng = np.random.default_rng(7)
    queries, spec = [], []
    wx = np.array([w["x_m"] for w in wpnts])
    wy = np.array([w["y_m"] for w in wpnts])
    L = wpnts[-1]["s_m"]
    picks = list(rng.integers(0, len(wpnts), 60)) + [0, 1, 2, len(wpnts) - 2, len(wpnts) - 1]
    for i in picks:
        x = float(wx[i] + rng.normal(0, 0.8))
        y = float(wy[i] + rng.normal(0, 0.8))
        seed = int(rng.integers(-3, len(wpnts) + 3))
        for full in (1, 0):
            queries.append(f"frenet {fh(x)} {fh(y)} {full} {seed}")
            spec.append(["frenet", x, y, full, seed])
    # Proximity search with a seed far away falls back to the full search.
    queries.append(f"frenet {fh(float(wx[10]))} {fh(float(wy[10]))} 0 {len(wpnts) // 2}")
    spec.append(["frenet", float(wx[10]), float(wy[10]), 0, len(wpnts) // 2])
    for s in list(rng.uniform(-1, L + 1, 40)) + [0.0, L, L / 2]:
        d = float(rng.normal(0, 0.5))
        queries.append(f"globalpt {fh(float(s))} {fh(d)}")
        spec.append(["globalpt", float(s), d])
        queries.append(f"closest_s {fh(float(s))}")
        spec.append(["closest_s", float(s)])
    for i in rng.integers(0, len(wpnts), 20):
        x, y, th, vx, vy = float(wx[i]), float(wy[i]), float(rng.uniform(-3, 3)), float(rng.uniform(0, 5)), float(rng.normal())
        seed = int(i)
        queries.append(f"odom {fh(x)} {fh(y)} {fh(th)} {fh(vx)} {fh(vy)} {seed}")
        spec.append(["odom", x, y, th, vx, vy, seed])
    empty = os.path.join(tmp, "empty.bin")
    open(empty, "wb").close()
    case = os.path.join(tmp, "frenet.case")
    write_case(case, share, "f", detect_params, wpnts, empty, [], extra=queries)
    res = run_harness(case, os.path.join(tmp, "frenet.json"), gray_path)
    return {"queries": spec, "results": res["queries"]}


# --------------------------------------------------------------------------------------------
# Grid and polygon filters
# --------------------------------------------------------------------------------------------
def fnv(data):
    h = 0xcbf29ce484222325
    for b in bytes(data):
        h = ((h ^ b) * 0x100000001b3) & 0xFFFFFFFFFFFFFFFF
    return str(h)


def grid_fixtures():
    """cv2 and the real Python GridFilter. The C++ class is exercised by the detect runs."""
    import cv2
    import numpy as np
    from grid_filter.grid_filter import GridFilter

    rng = np.random.default_rng(3)
    erode_cases = []
    for (h, w, k) in [(13, 17, 1), (13, 17, 2), (13, 17, 3), (13, 17, 4), (13, 17, 7), (5, 3, 9), (1, 8, 3)]:
        img = rng.integers(0, 256, (h, w), dtype=np.uint8)
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (k, k))
        erode_cases.append({"h": h, "w": w, "k": k, "image": img.flatten().tolist(),
                            "eroded": cv2.erode(img, kernel).flatten().tolist()})

    # f.png through the same steps as GridFilter::loadMapFromYAML + setErosionKernelSize.
    f_png = cv2.imread(os.path.join(MAP_DIR, "f.png"), cv2.IMREAD_GRAYSCALE)
    f_hashes = {}
    for k in (1, 3, 7):
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (k, k))
        f_hashes[str(k)] = fnv(cv2.erode(cv2.flip(f_png, 0), kernel).tobytes())

    # Python GridFilter on an OccupancyGrid, including unknown cells and points outside the map.
    w, h = 24, 18
    occ = rng.choice([0, 100, -1], size=(h, w), p=[0.75, 0.15, 0.1]).astype(np.int8)
    msg = types.SimpleNamespace(
        data=occ.flatten().tolist(),
        info=types.SimpleNamespace(resolution=0.05, width=w, height=h,
                                   origin=types.SimpleNamespace(position=types.SimpleNamespace(x=-0.3, y=0.2))))
    points = [[float(a), float(b)] for a, b in rng.uniform(-0.6, 1.5, (200, 2))]
    points += [[-0.32, 0.25], [-0.3, 0.2], [-0.3499, 0.21], [-0.2, 0.1501], [0.9, 1.1], [1e9, 0.5], [-1e9, 0.5]]
    py_runs = []
    for kernel_size in (None, 1, 2, 3, 5):
        g = GridFilter()
        g.map_callback(msg)
        if kernel_size is not None:
            g.set_erosion_kernel_size(kernel_size)
        py_runs.append({"kernel": kernel_size if kernel_size is not None else 3,
                        "inside": [bool(g.is_point_inside(*p)) for p in points]})

    # imread(IMREAD_GRAYSCALE) of non-grey PNGs: the Rust loader must use OpenCV's weights.
    colour = rng.integers(0, 256, (6, 9, 3), dtype=np.uint8)
    colour[0, 0] = [255, 255, 255]
    colour[0, 1] = [254, 255, 255]
    colour_alpha = np.dstack([colour, rng.integers(0, 256, (6, 9), dtype=np.uint8)])
    grey16 = rng.integers(0, 65536, (6, 9), dtype=np.uint16)
    png_cases = []
    for name, img in (("rgb", colour), ("rgba", colour_alpha), ("grey16", grey16),
                      ("grey8", colour[:, :, 0])):
        fname = f"perception_png_{name}.png"
        cv2.imwrite(os.path.join(FIX, fname), img)
        png_cases.append({"file": fname, "h": 6, "w": 9,
                          "grey": cv2.imread(os.path.join(FIX, fname), cv2.IMREAD_GRAYSCALE).flatten().tolist()})

    return {"cv2": cv2.__version__, "erode": erode_cases, "f_png": f_hashes,
            "occupancy": {"data": occ.flatten().tolist(), "w": w, "h": h, "resolution": 0.05,
                          "origin": [-0.3, 0.2], "points": points, "runs": py_runs},
            "png": png_cases}


def polygon_fixtures():
    """polygon_filter.cpp's steps with real cv2: erode, findContours(RETR_CCOMP), then
    pointPolygonTest against every external contour (hierarchy parent == -1)."""
    import cv2
    import numpy as np
    rng = np.random.default_rng(11)
    cases = []
    specials = []
    ring = np.zeros((15, 15), np.uint8)
    ring[3:12, 3:12] = 255
    ring[5:10, 5:10] = 0
    ring[7, 7] = 255  # a component inside the hole
    specials.append(ring)
    diag = np.zeros((9, 9), np.uint8)
    for i in range(9):
        diag[i, i] = 255  # an 8-connected line
    specials.append(diag)
    single = np.zeros((7, 7), np.uint8)
    single[3, 3] = 255
    specials.append(single)
    specials.append(np.zeros((5, 5), np.uint8))
    specials.append(np.full((5, 5), 255, np.uint8))
    border = np.full((9, 9), 255, np.uint8)
    border[3:6, 3:6] = 0
    specials.append(border)
    randoms = []
    for _ in range(12):
        h, w = int(rng.integers(5, 30)), int(rng.integers(5, 30))
        blocks = cv2.resize((rng.random((h // 3 + 1, w // 3 + 1)) > 0.5).astype(np.uint8) * 255, (w, h),
                            interpolation=cv2.INTER_NEAREST)
        randoms.append(blocks)
    for img in specials + randoms:
        for k in (1, 3):
            kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (k, k))
            eroded = cv2.erode(img, kernel)
            contours, hierarchy = cv2.findContours(eroded, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
            external = [c for i, c in enumerate(contours) if hierarchy[0][i][3] == -1] if contours else []
            h, w = img.shape
            inside = []
            for y in range(-1, h + 1):
                for x in range(-1, w + 1):
                    inside.append(any(cv2.pointPolygonTest(c, (float(x), float(y)), False) >= 0 for c in external))
            cases.append({"h": h, "w": w, "k": k, "image": img.flatten().tolist(), "inside": inside})
    return {"cases": cases}


# --------------------------------------------------------------------------------------------
# Tracker
# --------------------------------------------------------------------------------------------
def make_node(mt, params, wpnts):
    Node.overrides = dict(params)
    node = mt.StaticDynamic()
    node.pathCallback(types.SimpleNamespace(wpnts=[types.SimpleNamespace(**w) for w in wpnts]))
    return node


def odom_frenet(s):
    return types.SimpleNamespace(pose=types.SimpleNamespace(pose=types.SimpleNamespace(
        position=types.SimpleNamespace(x=s))))


def odom_glob(x, y, yaw):
    return types.SimpleNamespace(pose=types.SimpleNamespace(pose=types.SimpleNamespace(
        position=types.SimpleNamespace(x=x, y=y),
        orientation=types.SimpleNamespace(w=math.cos(yaw / 2), x=0.0, y=0.0, z=math.sin(yaw / 2)))))


def msg_to_list(o):
    return [o.id, o.size, o.vs, o.vd, bool(o.is_static), bool(o.is_visible), o.s_center, o.d_center,
            o.s_var, o.vs_var, o.d_var, o.vd_var, o.s_start, o.s_end, o.d_right, o.d_left,
            float(o.x_m), float(o.y_m)]


def track_to_list(t):
    ds = t.dynamic_state
    return {"id": t.id, "flag": t.staticFlag, "ttl": t.ttl, "nb": t.nb_meas, "sc": t.static_count,
            "tc": t.total_count, "front": t.isInFront, "vis": t.isVisible, "lap": t.current_lap,
            "mean": [float(v) for v in t.mean],
            "init": ds.isInitialised,
            "x": [float(v) for v in ds.dynamic_kf.x.flatten()],
            "p": [float(ds.dynamic_kf.P[i][i]) for i in range(4)], "avg": float(ds.avg_vs),
            "nvs": len(ds.vs_list)}


def tracker_tick(node, tick):
    if tick.get("obs") is not None:
        arr = types.SimpleNamespace(
            obstacles=[Obstacle(s_center=o[0], d_center=o[1], size=o[2]) for o in tick["obs"]],
            header=types.SimpleNamespace(stamp=tick["stamp"]))
        node.obstacleCallback(arr)
    node.carStateCallback(odom_frenet(tick["car"][0]))
    node.carStateGlobCallback(odom_glob(tick["car"][1], tick["car"][2], tick["car"][3]))
    if tick.get("scan") is not None:
        node.scansCallback(types.SimpleNamespace(ranges=tick["scan"]))
    node.timer_callback()


def run_tracker(mt, params, wpnts, ticks):
    node = make_node(mt, params, wpnts)
    out = []
    for tick in ticks:
        tracker_tick(node, tick)
        out.append({
            "obstacles": [msg_to_list(o) for o in (node.estimated_obstacles_pub.last or [])],
            "raw": [msg_to_list(o) for o in (node.raw_opponent_pub.last or [])],
            "tracks": [track_to_list(t) for t in node.tracked_obstacles],
        })
    return out


def tracker_scenarios(mt, meta, detections, track_params, wpnts):
    """(scenario, variant, overrides, detection stride). The stride of 2 repeats each detection
    for two tracker ticks, which is what the node does when detection runs slower than tracking."""
    import numpy as np
    scans = np.fromfile(os.path.join(BUILD, "perception_scans.bin"), dtype=np.float32)
    n = meta["num_beams"]
    variants = [
        ("static_appear_remove", "default", {}, 1),
        ("static_appear_remove", "memory", {"noMemoryMode": False}, 1),
        ("static_passed", "default", {}, 1),
        ("static_passed", "memory", {"noMemoryMode": False, "ttl_static": 40}, 1),
        ("moving_across_seam", "default", {}, 1),
        ("moving_across_seam", "half_rate_detect", {}, 2),
        ("occluded_by_parked_car", "default", {}, 1),
        ("occluded_by_parked_car", "memory", {"noMemoryMode": False}, 1),
        ("stop_vanish_reappear", "default", {}, 1),
        ("stop_vanish_reappear", "no_publish_static", {"publish_static": False}, 1),
        ("stop_vanish_reappear", "long_ttl", {"ttl_static": 40}, 1),
        ("two_close_cars", "default", {}, 1),
        ("two_close_cars", "low_var_pub", {"var_pub": 1e-5}, 1),
    ]
    out = []
    by_name = {s["name"]: s for s in meta["scenarios"]}
    all_ticks = {}
    for scen, variant, overrides, stride in variants:
        s = by_name[scen]
        ticks = []
        for k in range(s["ticks"]):
            det = detections[scen]["ticks"][k]["obstacles"] if k % stride == 0 else None
            ticks.append({
                "obs": None if det is None else [[o[5], o[6], o[7]] for o in det],
                "stamp": k,
                "car": s["car"][k],
                "scan": scans[s["offset"] + k * n: s["offset"] + (k + 1) * n].astype(float).tolist(),
            })
        all_ticks[(scen, variant)] = ticks
        res = run_tracker(mt, dict(track_params, **overrides), wpnts, ticks)
        out.append({"scenario": scen, "variant": variant, "overrides": overrides, "stride": stride,
                    "ticks": res})
    return out, all_ticks


def tracker_scripted(mt, track_params, wpnts):
    """Hand-written measurement sequences, for branches realistic runs may not hit. Every tick's
    inputs are stored, so the Rust test needs no simulator here."""
    L = wpnts[-1]["s_m"]
    wx = [w["x_m"] for w in wpnts]
    wy = [w["y_m"] for w in wpnts]
    from frenet_conversion.frenet_converter import FrenetConverter
    import numpy as np
    conv = FrenetConverter(np.array(wx), np.array(wy))

    def car_at(s, d=0.0):
        x, y = conv.get_cartesian(s % L, d)
        dx, dy = conv.get_derivative(s % L)
        return [s % L, float(x), float(y), float(math.atan2(float(dy), float(dx)))]

    def scan(value=30.0, n=1081):
        return [value] * n

    cases = []
    # A fast mover crossing the seam; the speed goes through the gate on the way.
    t = []
    for k in range(120):
        t.append({"obs": [[(L - 3.0 + 0.1 * k) % L, 0.1, 0.4]], "stamp": k, "car": car_at(L - 6 + 0.1 * k), "scan": scan()})
    cases.append(("mover_across_seam", {}, t))

    # Speed outside the [-1, 8] m/s gate: position jumps forward by 0.3 m per tick (12 m/s) for a
    # few ticks, which de-initialises the filter, then normal motion re-initialises it.
    t = []
    s = 20.0
    for k in range(80):
        s += 0.3 if 30 <= k < 34 else 0.05
        t.append({"obs": [[s, 0.0, 0.4]], "stamp": k, "car": car_at(s - 3), "scan": scan()})
    cases.append(("speed_gate", {"max_dist": 1.0}, t))

    # A moving track loses measurements, which exercises ttl and removal; with large ttl it coasts
    # long enough for the dynamic-state ttl (ttl_dynamic) to expire first.
    for name, over in (("dropout_default", {}), ("dropout_long_ttl", {"ttl_static": 60, "ttl_dynamic": 5})):
        t = []
        for k in range(100):
            present = not (40 <= k < 80)
            t.append({"obs": [[10.0 + 0.05 * k, 0.1, 0.4]] if present else [], "stamp": k,
                      "car": car_at(7.0 + 0.05 * k), "scan": scan()})
        cases.append((name, over, t))

    # Stops, so avg_vs falls under vs_reset and the track returns to static.
    t = []
    for k in range(160):
        s = 30.0 + 0.05 * min(k, 60)
        t.append({"obs": [[s, 0.0, 0.4]], "stamp": k, "car": car_at(27.0), "scan": scan()})
    cases.append(("stops_then_static", {}, t))

    # Static obstacle with memory: visible and unmatched (ttl falls), hidden by a short return
    # (stays), behind the car (stays), and scans of different lengths.
    for name, scan_value, n_beams, car_offset in (
            ("memory_visible_gone", 30.0, 1081, -3.0),
            ("memory_hidden_gone", 0.5, 1081, -3.0),
            ("memory_behind_car", 30.0, 1081, 2.0),
            ("memory_short_scan", 30.0, 9, -3.0),
            ("memory_far_ahead", 30.0, 1081, -20.0)):
        t = []
        for k in range(60):
            t.append({"obs": [[40.0, 0.2, 0.4]] if k < 20 else [], "stamp": k,
                      "car": car_at(40.0 + car_offset), "scan": scan(scan_value, n_beams)})
        cases.append((name, {"noMemoryMode": False, "ttl_static": 5}, t))

    # Several obstacles: association order, one measurement near two tracks, identical duplicates,
    # and a new track every tick for a while.
    t = []
    for k in range(70):
        obs = [[50.0, 0.0, 0.4], [50.3, 0.2, 0.5], [55.0 + 0.04 * k, -0.2, 0.3]]
        if k % 5 == 0:
            obs.append([50.0, 0.0, 0.4])
        if 20 <= k < 30:
            obs.append([60.0 + 2.0 * (k - 20), 0.5, 0.3])
        t.append({"obs": obs, "stamp": k, "car": car_at(48.0), "scan": scan()})
    cases.append(("many_obstacles", {}, t))

    # Lap counter: the car wraps twice. A negative s_center comes from C++'s fmod near the seam.
    t = []
    for k in range(50):
        t.append({"obs": [[-0.05 + 0.01 * k, 0.0, 0.4]], "stamp": k, "car": car_at(k * L / 20.0), "scan": scan()})
    cases.append(("laps_and_negative_s", {}, t))

    # Detections stop arriving (None): the same message is reprocessed every tick.
    t = []
    for k in range(60):
        t.append({"obs": [[15.0 + 0.05 * k, 0.0, 0.4]] if k < 30 else None, "stamp": k,
                  "car": car_at(12.0), "scan": scan()})
    cases.append(("stale_message_reprocessed", {}, t))

    # Covariance over var_pub: a published dynamic track falls back to the default s = 0, d = 0.
    t = []
    for k in range(40):
        t.append({"obs": [[33.0 + 0.05 * k, 0.1, 0.4]], "stamp": k, "car": car_at(30.0), "scan": scan()})
    cases.append(("var_pub_tiny", {"var_pub": 1e-9}, t))

    # Long run: fills and rolls over the measurement and speed lists.
    t = []
    for k in range(400):
        t.append({"obs": [[(5.0 + 0.04 * k) % L, 0.3 * math.sin(k / 40.0), 0.45]], "stamp": k,
                  "car": car_at(2.0 + 0.04 * k), "scan": scan()})
    cases.append(("long_run", {}, t))

    # Inputs missing: nothing happens until the first detection arrives.
    t = [{"obs": None, "stamp": k, "car": car_at(1.0), "scan": None} for k in range(3)]
    t += [{"obs": [[3.0, 0.0, 0.4]], "stamp": k, "car": car_at(1.0), "scan": None} for k in range(3, 8)]
    cases.append(("no_detection_yet", {}, t))

    out = []
    for name, over, ticks in cases:
        res = run_tracker(mt, dict(track_params, **over), wpnts, ticks)
        stored = []
        for tk in ticks:
            sc = tk["scan"]
            stored.append({"obs": tk["obs"], "stamp": tk["stamp"], "car": tk["car"],
                           "scan": None if sc is None else [len(sc), sc[0]]})
        out.append({"name": name, "overrides": over, "inputs": stored, "ticks": res})
    return out


def filter_probe(mt, track_params, wpnts):
    """Opponent_state directly. `useTargetVel` cannot stay set in a full run (see the report), so
    predict's target-velocity branch is only reachable this way."""
    import numpy as np
    node = make_node(mt, track_params, wpnts)
    L = node.track_length
    st = mt.Opponent_state()
    st.dynamic_kf.x = np.array([12.0, 2.0, 0.3, -0.1])
    st.isInitialised = True
    out = []
    ms, md = [11.9, 11.95, 12.0], [0.3, 0.3, 0.3]
    for k in range(60):
        st.useTargetVel = k % 3 == 0
        st.predict()
        row = {"use_target": st.useTargetVel, "after_predict": [float(v) for v in st.dynamic_kf.x]}
        if k % 2 == 0:
            ms.append(ms[-1] + 0.05)
            md.append(md[-1] - 0.002)
            box = types.SimpleNamespace(measurments_s=ms[-3:], measurments_d=md[-3:])
            st.update(box)
            row["meas_s"] = list(ms[-3:])
            row["meas_d"] = list(md[-3:])
        row.update({"x": [float(v) for v in st.dynamic_kf.x],
                    "p": [[float(v) for v in r] for r in st.dynamic_kf.P],
                    "vs_filt": [float(v) for v in st.vs_filt], "vd_filt": [float(v) for v in st.vd_filt],
                    "avg_vs": float(st.avg_vs), "vs_list": [float(v) for v in st.vs_list],
                    "init": st.isInitialised})
        out.append(row)
    start = {"x": [12.0, 2.0, 0.3, -0.1]}
    # normalize_s, target index and quat2euler checks.
    samples = [-200.0, -1.0, -1e-17, 0.0, 1.0, L / 2, L / 2 + 1e-9, L, L + 3.0, 500.0]
    from transforms3d.euler import quat2euler
    quats = [[1, 0, 0, 0], [0.7, 0.1, -0.2, 0.68], [0, 0, 0, 1], [0.5, 0.5, 0.5, 0.5], [0, 0, 0, 0],
             [0.70710678, 0, 0.70710678, 0], [2.0, 0.0, 0.0, 1.0]]
    return {"start": start, "rows": out,
            "normalize": {"L": L, "in": samples, "out": [float(mt.normalize_s(v, L)) for v in samples]},
            "quat": {"in": quats, "yaw": [float(quat2euler(q)[2]) for q in quats]}}


def main():
    meta = build_inputs()
    install_stubs()
    mt = load_tracking_module()
    detect_params, track_params = yaml_blocks()
    wpnts = raceline()
    tmp = tempfile.mkdtemp(prefix="perception_fixtures_")
    try:
        detections = detect_scenarios(tmp, meta, detect_params, wpnts)
        detect_doc = {
            "scenarios": detections,
            "edge": detect_edge_cases(tmp, detect_params),
            "frenet": frenet_queries(tmp, detect_params, wpnts),
        }
        with open(os.path.join(FIX, "perception_detect_golden.json"), "w") as f:
            json.dump(detect_doc, f)

        scen, _ = tracker_scenarios(mt, meta, detections, track_params, wpnts)
        scripted = tracker_scripted(mt, track_params, wpnts)
        probe = filter_probe(mt, track_params, wpnts)
        with open(os.path.join(FIX, "perception_tracker_golden.json"), "w") as f:
            json.dump({"scenarios": scen, "scripted": scripted, "probe": probe}, f)

        filters = {"grid": grid_fixtures(), "polygon": polygon_fixtures()}
        with open(os.path.join(FIX, "perception_filters_golden.json"), "w") as f:
            json.dump(filters, f)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    for name in ("detect", "tracker", "filters"):
        p = os.path.join(FIX, f"perception_{name}_golden.json")
        print(name, f"{os.path.getsize(p) / 1e6:.1f} MB")

    print("--- detections per scenario (C++) ---")
    for name, d in detections.items():
        ticks = d["ticks"]
        counts = [len(t["obstacles"]) for t in ticks]
        print(f"{name}: ticks {len(ticks)}, ticks with an obstacle {sum(c > 0 for c in counts)}, "
              f"max {max(counts)}, clusters max {max(len(t['clusters']) for t in ticks)}")
    print("--- tracker summary (Python) ---")
    for r in scen:
        ticks = r["ticks"]
        ids = set()
        dyn = stat = 0
        for t in ticks:
            for o in t["obstacles"]:
                ids.add(o[0])
                dyn += not o[4]
                stat += bool(o[4])
        print(f"{r['scenario']}/{r['variant']}: ids published {sorted(ids)}, dynamic msgs {dyn}, static msgs {stat}")
    for r in scripted:
        ticks = r["ticks"]
        dyn = sum(not o[4] for t in ticks for o in t["obstacles"])
        stat = sum(bool(o[4]) for t in ticks for o in t["obstacles"])
        print(f"{r['name']}: dynamic msgs {dyn}, static msgs {stat}, max tracks {max(len(t['tracks']) for t in ticks)}")


if __name__ == "__main__":
    sys.exit(main())
