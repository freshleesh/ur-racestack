#!/usr/bin/env python3
"""Golden fixtures for crates/unicorn-virtual from the ORIGINAL nodes (rclpy and messages stubbed).

Gym noise is off in the scripted bridge runs, so every value compared is deterministic.
"""
import importlib.util
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ros_stubs
from ros_stubs import CAC, URS, Msg, NumpyProxy, ReplayRandom

ros_stubs.install()
import numpy as np
import yaml

GYM_ROS = os.path.join(URS, "race_utils/unicorn_gym/f1tenth_gym_ros")
VP = os.path.join(URS, "race_utils/unicorn_gym/virtual_perception")
sys.path[:0] = [GYM_ROS, VP, os.path.join(URS, "race_utils/raycaster"), os.path.join(CAC, "simulator/obstacle_publisher"),
                os.path.join(URS, "race_utils/f110_utils/libs/frenet_conversion")]
os.environ["RAYCASTER_DIR"] = os.path.join(URS, "race_utils/raycaster")

from f110_msgs.msg import Obstacle, ObstacleArray, WpntArray  # noqa: E402
from raycaster import RaycastEngine  # noqa: E402
from f1tenth_gym_ros import gym_bridge as gb  # noqa: E402
from f1tenth_gym_ros import collision_detector as cd  # noqa: E402
from f1tenth_gym_ros import obstacle_publisher as op  # noqa: E402
from virtual_perception import opponent_controller as oc  # noqa: E402
from virtual_perception import opponent_vehicle as ov  # noqa: E402
from virtual_perception import scan_overlay as so  # noqa: E402
from virtual_perception import static_obstacle_manager as som  # noqa: E402
from virtual_perception import tracking_merger as tm  # noqa: E402
from f110_gym.envs.base_classes import RaceCar  # noqa: E402

spec = importlib.util.spec_from_file_location("cac_dyn", os.path.join(CAC, "simulator/obstacle_publisher/obstacle_publisher/dynamic_obstacle_publisher.py"))
cac_dyn = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cac_dyn)
spec = importlib.util.spec_from_file_location("cac_static", os.path.join(CAC, "simulator/obstacle_publisher/obstacle_publisher/static_obstacle_manager.py"))
cac_static = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cac_static)

MAP_YAML = os.path.join(URS, "stack_master/maps/f/f.yaml")
OUT = os.path.join(HERE, "fixtures", "virtual_golden.json")
WP = json.load(open(os.path.join(URS, "stack_master/maps/f/global_waypoints.json")))["global_traj_wpnts_iqp"]["wpnts"]


def enc(x):
    x = float(x)
    if math.isnan(x):
        return "nan"
    if math.isinf(x):
        return "inf" if x > 0 else "-inf"
    return x


def enc_list(a):
    return [enc(v) for v in np.asarray(a, dtype=float).flatten()]


def wp_msg(wps=WP):
    return WpntArray(wpnts=[Msg(**w) for w in wps])


def obstacle(**k):
    return Obstacle(**k)


def set_time(node, t):
    node.clock.t = t


# ----- bridge -----
def bridge_params(**over):
    p = yaml.safe_load(open(os.path.join(URS, "stack_master/config/SIM/sim.yaml")))["bridge"]["ros__parameters"]
    p = dict(p)
    p.update({"map_path": MAP_YAML, "dynamics": os.path.join(URS, "stack_master/config/SIM/dynamics.yaml"),
              "raycaster_scan_noise_std": 0.0})
    p.update(over)
    return p


def quat(yaw):
    return Msg(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))


def marker(x, y, sx=0.5, action=0):
    return Msg(action=action, pose=Msg(position=Msg(x=x, y=y), orientation=quat(0.0)), scale=Msg(x=sx, y=sx))


def bridge_run(name, script, steps, **over):
    """script[k] is called before tick k with the node."""
    RaceCar.scan_simulator = None
    ros_stubs.PARAMS = bridge_params(**over)
    ros_stubs.EVENTS.clear()
    node = gb.GymBridge()
    sim = node.env.unwrapped.sim
    # The gym adds noise to its internal scan: off, so collision timing is reproducible.
    fn = RaceCar.scan_simulator.scan
    RaceCar.scan_simulator.scan = lambda pose, rng, std_dev=0.01: fn(pose, None)
    node.obs, _, node.done, _ = node.env.reset(poses=np.array([node.ego_pose, node.opp_pose if node.has_opp else node.OPP_PARK_POSE]))
    scan_pub = node.pubs[node.get_parameter("ego_scan_topic").value]
    frames = []
    for k in range(steps):
        if k in script:
            script[k](node)
        before = len(scan_pub.msgs)
        map_before = len(node.map_pub.msgs)
        node.drive_timer_callback()
        f = {"ego": [float(v) for v in node.ego_pose] + [float(v) for v in node.ego_speed], "col": bool(node.ego_collision),
             "opp": [float(node.opp_pose[0]), float(node.opp_pose[1]), float(node.opp_pose[2])] + [float(v) for v in node.opp_speed],
             "sim": sim.agents[0].state.tolist()}
        if len(scan_pub.msgs) > before and k % 25 < 2:
            f["scan"] = enc_list(scan_pub.msgs[-1].ranges)
        if len(node.map_pub.msgs) > map_before:
            f["map_sum"] = int(np.sum(np.asarray(node.map_pub.msgs[-1].data) == 100))
        frames.append(f)
    return {"name": name, "over": {k: v for k, v in over.items()}, "frames": frames, "events": list(ros_stubs.EVENTS), "has_opp": node.has_opp}


START = WP[75]  # Long straight: 9.6 m clear ahead, 2.2 m to the left.
S = dict(sx=float(START["x_m"]), sy=float(START["y_m"]), stheta=float(START["psi_rad"]))


def ahead(d, left=0.0):
    """Point d metres ahead of START and `left` metres to its left. Mirrored in the Rust test."""
    c, n = math.cos(S["stheta"]), math.sin(S["stheta"])
    return S["sx"] + d * c - left * n, S["sy"] + d * n + left * c


def drive_msg(speed, steer):
    return Msg(drive=Msg(speed=speed, steering_angle=steer))


def bridge_cases():
    cases = []
    p1, p2 = ahead(3.0, 1.2), ahead(4.0, 0.8)
    opp = ahead(2.5, 0.8)
    # Open space driving, opponent spawned and removed at runtime, overlay in the scan.
    cases.append(bridge_run("spawn_and_overlay", {
        0: lambda n: n.drive_callback(drive_msg(2.0, 0.0)),
        40: lambda n: n.opp_reset_callback(Msg(pose=Msg(position=Msg(x=opp[0], y=opp[1]), orientation=quat(S["stheta"])))),
        45: lambda n: n.opp_speed_delta_callback(Msg(data=1.0)),
        60: lambda n: n.opp_drive_callback(drive_msg(1.0, 0.0)),
        90: lambda n: n._static_obstacles_cb(Msg(markers=[marker(p1[0], p1[1]), marker(p2[0], p2[1], 0.0)])),
        110: lambda n: n.ego_lidar_callback(Msg(data=False)),
        114: lambda n: n.ego_lidar_callback(Msg(data=True)),
        130: lambda n: n.remove_opponent_callback(Msg()),
        140: lambda n: n._static_obstacles_cb(Msg(markers=[Msg(action=3)])),
    }, 170, num_agent=1, **S))
    # Geometric stop on a virtual obstacle, then raceline respawn after the wedge timeout.
    block = ahead(1.5)
    cases.append(bridge_run("virtual_stop_respawn", {
        0: lambda n: n.drive_callback(drive_msg(2.0, 0.0)),
        1: lambda n: n.subs["/global_waypoints"][0](wp_msg()),
        2: lambda n: n.subs["/sim/static_obstacles"][0](ObstacleArray(obstacles=[obstacle(x_m=block[0], y_m=block[1], size=0.3)])),
        300: lambda n: n.subs["/sim/static_obstacles"][0](ObstacleArray(obstacles=[])),
        301: lambda n: n.drive_callback(drive_msg(1.0, 0.0)),
    }, 400, num_agent=1, **S))
    # Reset through /initialpose, with an internal opponent from the start.
    o0 = ahead(3.0, 1.0)
    cases.append(bridge_run("two_agents_reset", {
        0: lambda n: (n.drive_callback(drive_msg(1.5, 0.0)), n.opp_drive_callback(drive_msg(1.0, 0.0))),
        60: lambda n: n.ego_reset_callback(Msg(pose=Msg(pose=Msg(position=Msg(x=S["sx"], y=S["sy"]), orientation=quat(S["stheta"] + 0.05))))),
        80: lambda n: n.opp_lidar_callback(Msg(data=False)),
    }, 120, num_agent=2, sx1=o0[0], sy1=o0[1], stheta1=S["stheta"], **S))
    # External opponent, wall collision.
    cases.append(bridge_run("external_wall_hit", {
        0: lambda n: n.drive_callback(drive_msg(3.0, 0.0)),
    }, 240, num_agent=1, use_external_opponent=True, stheta=2.4))
    return cases


def render_cases():
    """_render_obstacles_on_map on rectangles and rotated boxes, including at the map edge."""
    RaceCar.scan_simulator = None
    ros_stubs.PARAMS = bridge_params(num_agent=1, use_raycaster=False)
    node = gb.GymBridge()
    h = node.map_height
    ox, oy, res = node.map_origin_x, node.map_origin_y, node.map_resolution
    out = []
    rng = np.random.default_rng(3)
    for i in range(40):
        statics = [(float(rng.uniform(ox, ox + 30)), float(rng.uniform(oy, oy + 30)), float(rng.uniform(0.02, 0.6))) for _ in range(rng.integers(0, 3))]
        dyn = None
        if i % 4 != 3:
            dyn = dict(x=float(rng.uniform(ox + 2, ox + 28)), y=float(rng.uniform(oy + 2, oy + 28)), yaw=float(rng.uniform(-4, 4)),
                       sx=float(rng.uniform(0.2, 1.5)), sy=float(rng.uniform(0.1, 0.8)))
        if i == 0:
            statics = [(ox, oy, 0.3), (ox + 30 - 0.01, oy + 30 - 0.01, 0.3)]
            dyn = dict(x=ox + 0.1, y=oy + 0.1, yaw=0.5, sx=1.0, sy=0.5)
        node.static_obstacles = [{"x": a, "y": b, "radius": c} for a, b, c in statics]
        node.dynamic_obstacle = None
        if dyn:
            node.dynamic_obstacle = Msg(pose=Msg(position=Msg(x=dyn["x"], y=dyn["y"]), orientation=quat(dyn["yaw"])), scale=Msg(x=dyn["sx"], y=dyn["sy"]))
        node._render_obstacles_on_map()
        diff = np.argwhere(node.current_map_img != node.base_map_img)
        painted = [[int(r), int(c)] for r, c in diff]
        out.append({"statics": statics, "dyn": dyn, "painted": painted})
    return {"cases": out}


# ----- virtual perception -----
def ftg_cases():
    rng = np.random.default_rng(21)
    out = []
    for i in range(60):
        n = int(rng.choice([1080, 2160, 720, 200]))
        r = rng.uniform(0.2, 10.0, n)
        # Smooth walls with gaps and missing returns.
        r = np.convolve(r, np.ones(40) / 40, "same") + (np.arange(n) % (n // 3 + 1) > n // 4) * rng.uniform(0, 6)
        if i % 3 == 0:
            r[rng.integers(0, n, n // 10)] = np.nan
        if i % 7 == 0:
            r[rng.integers(0, n, 5)] = np.inf
        if i % 11 == 0:
            r[:] = 0.3
        ftg = oc.FollowTheGap(safety_radius=int(rng.choice([0, 1, 5, 30])), max_lidar_dist=float(rng.choice([10.0, 20.0])),
                              range_offset=int(rng.choice([0, 0, 50])), track_width=2.0)
        ftg.set_vel(float(rng.uniform(0, 5)))
        ms = float(rng.uniform(0.5, 8))
        speed, steer = ftg.process(r.tolist(), -2.35, 4.7 / (n - 1), ms)
        out.append({"ranges": enc_list(r), "safety": ftg.SAFETY_RADIUS, "max_dist": ftg.MAX_LIDAR_DIST, "offset": ftg.range_offset,
                    "vel": ftg.velocity, "max_speed": ms, "speed": speed, "steer": steer, "inc": 4.7 / (n - 1)})
    return out


def controller_cases():
    out = []
    for mode in ("path", "manual"):
        ros_stubs.PARAMS = {"mode": mode, "map_path": ""}
        node = oc.OpponentController()
        node._wp_cb(wp_msg())
        node.subs["/sim/opp_speed_delta"][0](Msg(data=1.5))
        rng = np.random.default_rng(2)
        steps = []
        for i in range(60):
            w = WP[int(rng.integers(0, len(WP)))]
            yaw = float(w["psi_rad"]) + float(rng.normal(0, 0.8))
            x, y = float(w["x_m"]) + float(rng.normal(0, 0.3)), float(w["y_m"]) + float(rng.normal(0, 0.3))
            node._odom_cb(Msg(pose=Msg(pose=Msg(position=Msg(x=x, y=y), orientation=quat(yaw))), twist=Msg(twist=Msg(linear=Msg(x=1.0, y=0.0)))))
            lin, ang = float(rng.uniform(-5, 5)), float(rng.uniform(-1, 1))
            node._teleop_cb(Msg(linear=Msg(x=lin), angular=Msg(z=ang)))
            node.drive_pub.msgs.clear()
            node._loop()
            m = node.drive_pub.last
            steps.append({"pose": [x, y, yaw], "lin": lin, "ang": ang, "out": [m.drive.speed, m.drive.steering_angle]})
        out.append({"mode": mode, "steps": steps})
    return out


def vehicle_case():
    ros_stubs.PARAMS = {"map_path": MAP_YAML, "raycaster_dir": os.path.join(URS, "race_utils/raycaster"), "scan_beams": 361}
    node = ov.OpponentVehicle()
    steps = []
    node._spawn_cb(Msg(pose=Msg(position=Msg(x=0.5, y=1.25), orientation=quat(-0.7))))
    node._static_cb(ObstacleArray(obstacles=[obstacle(x_m=3.0, y_m=-1.0, size=0.02), obstacle(x_m=9.0, y_m=9.0, size=0.3)]))
    node._ego_cb(Msg(pose=Msg(pose=Msg(position=Msg(x=-1.0, y=2.0), orientation=quat(0.2)))))
    script = {0: (2.0, 0.1), 60: (3.0, -0.2), 120: (0.0, 0.0), 130: (1.0, 0.3)}
    for k in range(180):
        if k in script:
            node._drive_cb(Msg(drive=Msg(speed=script[k][0], steering_angle=script[k][1])))
        if k == 150:
            node._lidar_cb(Msg(data=False))
        if k == 155:
            node._lidar_cb(Msg(data=True))
        node.scan_pub.msgs.clear()
        node._loop()
        s = {"x": node.x, "y": node.y, "th": node.th, "v": node.v, "col": node._in_collision}
        if k % 20 == 0 and node.scan_pub.last is not None:
            s["scan"] = enc_list(node.scan_pub.last.ranges)
        elif k % 20 == 0:
            s["noscan"] = True
        steps.append(s)
    node._remove_cb(Msg())
    node._loop()
    return {"steps": steps, "after_remove": [node.x, node.y, node.has_opp]}


def overlay_cases():
    out = []
    rng = np.random.default_rng(31)
    ros_stubs.PARAMS = {}
    node = so.ScanOverlay()
    pub = node.pub
    # Fallback pose from odometry; the TF stub raises.
    ros_stubs.TfBuffer.transform = None
    for i in range(40):
        set_time(node, i * 0.1)
        n = 720
        r = rng.uniform(0.5, 12.0, n).astype(np.float32)
        r[rng.integers(0, n, 40)] = np.nan
        r[rng.integers(0, n, 10)] = np.inf
        r[rng.integers(0, n, 10)] = 0.0
        ego = [float(rng.uniform(-1, 1)), float(rng.uniform(-1, 1)), float(rng.uniform(-3, 3))]
        node._ego_cb(Msg(pose=Msg(pose=Msg(position=Msg(x=ego[0], y=ego[1]), orientation=quat(ego[2])))))
        obs = [dict(x_m=float(rng.uniform(-3, 3)), y_m=float(rng.uniform(-3, 3)), theta=float(rng.uniform(-3, 3)), size=float(rng.choice([0.0, 0.2, 0.3, 1.0]))) for _ in range(3)]
        if i % 5 != 4:
            node._obs_cb("/sim/dynamic_obstacles", ObstacleArray(obstacles=[obstacle(**o) for o in obs]))
        node._mode_cb(Msg(data="merge" if i % 11 == 10 else " Overlay "))
        pub.msgs.clear()
        msg = Msg(angle_min=-2.35, angle_max=2.35, angle_increment=4.7 / (n - 1), range_max=30.0, ranges=r.tolist(),
                  header=Msg(stamp=ros_stubs.Stamp(i * 0.1), frame_id="laser"), time_increment=0.0, scan_time=0.0, range_min=0.0, intensities=[])
        node._scan_cb(msg)
        res = pub.last
        out.append({"t": i * 0.1, "ranges": enc_list(r), "ego": ego, "obs": obs if i % 5 != 4 else None, "merge": i % 11 == 10,
                    "passthrough": res is msg, "out": enc_list(res.ranges)})
    return out


def merger_cases():
    ros_stubs.PARAMS = {}
    node = tm.TrackingMerger()
    node._gb_cb(wp_msg())
    node._mode_cb(Msg(data="merge"))
    frames = []
    pub = node.pub
    node._real_cb(ObstacleArray(obstacles=[obstacle(id=1, s_center=12.0, d_center=0.2, x_m=1.0, y_m=1.0, size=0.3),
                                            obstacle(id=2, s_center=30.0, d_center=1.5, x_m=2.0, y_m=2.0, size=0.3)]))
    w = WP[40]
    node._virt_cb("/sim/dynamic_obstacles", ObstacleArray(obstacles=[obstacle(id=3, x_m=w["x_m"], y_m=w["y_m"], size=0.2)]))
    node._virt_cb("/sim/static_obstacles", ObstacleArray(obstacles=[obstacle(id=4, x_m=w["x_m"] + 4.0, y_m=w["y_m"] + 4.0, size=0.02),
                                                                     obstacle(id=5, x_m=WP[80]["x_m"] + 0.1, y_m=WP[80]["y_m"], size=0.3)]))
    for t, mode in ((0.1, "merge"), (0.2, "merge"), (0.3, "overlay"), (0.8, "merge")):
        node.clock.t = t
        node._mode_cb(Msg(data=mode))
        pub.msgs.clear()
        node._tick()
        frames.append({"t": t, "mode": mode, "obstacles": [
            {k: getattr(o, k) for k in ("id", "s_center", "d_center", "s_start", "s_end", "d_left", "d_right")} for o in pub.last.obstacles]})
    return {"frames": frames}


def detector_cases():
    def hook(node):
        node.subs["/global_waypoints"][0](wp_msg())
    ros_stubs.SPIN_HOOK = hook
    ros_stubs.PARAMS = {}
    node = cd.CollisionDetector()
    rng = np.random.default_rng(13)
    track = WP[-2]["s_m"]
    out = []
    for i in range(300):
        car_s = float(rng.uniform(0, track))
        car_d = float(rng.uniform(-0.5, 0.5))
        obs = []
        for _ in range(int(rng.integers(0, 3))):
            obs.append({"s_center": (car_s + float(rng.uniform(-1, 1))) % track, "d_center": car_d + float(rng.uniform(-0.6, 0.6))})
        arr = ObstacleArray(obstacles=[obstacle(**o) for o in obs])
        res = node.collision_check(arr, Msg(position=Msg(x=car_s, y=car_d)))
        out.append({"car": [car_s, car_d], "obs": obs, "out": [bool(res[0]), float(res[1]), float(res[2])]})
    # Timer outputs: distance publishes and the marker counter.
    timer = []
    node.obs_arr = ObstacleArray(obstacles=[obstacle(s_center=5.0, d_center=0.0)])
    for i in range(110):
        s = 5.1 if i < 3 else 50.0
        node.car_odom = Msg(position=Msg(x=s, y=0.0))
        node.pub_collision.msgs.clear()
        node.pub_distance.msgs.clear()
        node.loop()
        timer.append([node.pub_collision.last.data, float(node.pub_distance.last.data), node.viz_counter])
    ros_stubs.SPIN_HOOK = lambda n: None
    return {"track": track, "checks": out, "timer": timer}


def obstacle_publisher_cases():
    def run(params, label, ticks):
        map_msg = ros_stubs.load_map_message(MAP_YAML)

        def hook(node):
            for topic in ("/global_waypoints", node.waypoints_topic):
                for cb in node.subs.get(topic, []):
                    cb(wp_msg())
            for cb in node.subs.get("/map", []):
                cb(map_msg)
            node.car_odom = None
        ros_stubs.SPIN_HOOK = hook
        ros_stubs.PARAMS = dict(params)
        node = op.ObstaclePublisher()
        frames = []
        pts = [[w.x_m, w.y_m, w.s_m, w.d_m, w.proj_vs_mps] for w in node.opponent_wpnts.oppwpnts]
        map0 = np.array(map_msg.data, dtype=int)
        for k in range(ticks):
            node.obstacle_pub.msgs.clear()
            node.opponent_traj_pub.msgs.clear()
            node.pub_map.msgs.clear()
            node.timer_cb()
            o = node.dynamic_obstacle
            f = {"s": o.s_center, "d": o.d_center, "s0": o.s_start, "s1": o.s_end, "dl": o.d_left, "dr": o.d_right, "vs": o.vs,
                 "traj": len(node.opponent_traj_pub.msgs), "maps": len(node.pub_map.msgs), "pub": len(node.obstacle_pub.msgs)}
            if params.get("type") == "lidar" and k % 10 == 0:
                now = np.array(node.current_map.data, dtype=int)
                f["changed"] = [int(v) for v in np.flatnonzero(now != map0)]
            frames.append(f)
        ros_stubs.SPIN_HOOK = lambda n: None
        return {"label": label, "params": params, "opp_pts": pts[:40], "frames": frames}
    return [run({"type": "virtual", "speed_scaler": 0.7, "start_s": 3.0}, "virtual", 120),
            run({"type": "lidar", "speed_scaler": 0.5, "constant_speed": True, "start_s": 80.0}, "lidar_constant", 60)]


def dynamic_publisher_cases():
    out = []
    import tempfile
    d = tempfile.mkdtemp()
    cols = "x_m,y_m,vx_mps,w_tr_right_m,w_tr_left_m\n"
    rows = "".join(f"{w['x_m']},{w['y_m']},{w['vx_mps']},{w['d_right']},{w['d_left']}\n" for w in WP)
    os.makedirs(os.path.join(d, "stack_master/maps/f"))
    csv_path = os.path.join(d, "stack_master/maps/f/traj.csv")
    open(csv_path, "w").write(cols + rows)
    for label, over in (("csv", {"trajectory_csv": "traj.csv", "speed_scaler": 0.8}),
                        ("csv_reactive", {"trajectory_csv": "traj.csv", "reactive": True, "reactive_freq": 2.0}),
                        ("csv_constant", {"trajectory_csv": "traj.csv", "constant_speed": True, "speed_scaler": 2.0, "starting_s": 10.0}),
                        ("dummy", {"trajectory_csv": "does_not_exist.csv"}),
                        ("dummy_reactive", {"trajectory_csv": "does_not_exist.csv", "reactive": True, "reactive_freq": 3.0})):
        ros_stubs.PARAMS = dict(over)
        cac_dyn.np = NumpyProxy(UniformReplay(55))
        # The node derives the map directory from its own path; point it at the temp dir.
        orig = cac_dyn.os.path.join
        cac_dyn.os.path.join = lambda *a: orig(d, *a[1:]) if len(a) == 4 and a[1] == "stack_master" else orig(*a)
        node = cac_dyn.DynamicObstaclePublisher()
        cac_dyn.os.path.join = orig
        frames = []
        for k in range(150):
            node.state_pub.msgs.clear()
            node.timer_callback()
            m = node.state_pub.last
            frames.append([m.pose.position.x, m.pose.position.y, m.pose.orientation.z, m.pose.orientation.w, node.current_s])
        out.append({"label": label, "over": over, "frames": frames, "n": len(node.waypoints)})
    return {"csv": csv_path, "text": cols + rows, "cases": out}


class UniformReplay(ReplayRandom):
    def uniform(self, lo, hi):
        return lo + (hi - lo) * self._u()


def static_manager_cases():
    ros_stubs.PARAMS = {}
    n = som.StaticObstacleManager()
    n._click_cb(Msg(point=Msg(x=1.0, y=2.0)))
    n._click_cb(Msg(point=Msg(x=-1.5, y=0.5)))
    n._publish()
    a = [[o.id, o.x_m, o.y_m, o.size, o.is_static, o.is_visible] for o in n.pub.last.obstacles]
    n._clear_cb(Msg())
    n._publish()
    ros_stubs.PARAMS = {"obstacle_diameter_m": 0.4}
    cac_static.StaticObstacleManager.create_clear_button = lambda self: None  # RViz button only
    c = cac_static.StaticObstacleManager()
    c.clicked_point_cb(Msg(point=Msg(x=1.0, y=2.0)))
    c.clicked_point_cb(Msg(point=Msg(x=3.0, y=4.0)))
    m1 = [[m.id, m.pose.position.x, m.pose.position.y, m.scale.x, m.action] for m in c.obstacle_positions_pub.last.markers]
    c.static_obstacles.clear()
    c.publish_obstacles()
    m2 = [[m.action] for m in c.obstacle_positions_pub.last.markers]
    return {"unicorn": a, "unicorn_after_clear": len(n.pub.last.obstacles), "cac": m1, "cac_clear": m2}


def main():
    golden = {
        "bridge": bridge_cases(),
        "render": render_cases(),
        "ftg": ftg_cases(),
        "controller": controller_cases(),
        "vehicle": vehicle_case(),
        "overlay": overlay_cases(),
        "merger": merger_cases(),
        "detector": detector_cases(),
        "obstacle_publisher": obstacle_publisher_cases(),
        "dynamic": dynamic_publisher_cases(),
        "static": static_manager_cases(),
    }
    with open(OUT, "w") as f:
        json.dump(golden, f)
    print("wrote", OUT, os.path.getsize(OUT) / 1e6, "MB")
    for c in golden["bridge"]:
        print(c["name"], "events", c["events"], "final", np.round(c["frames"][-1]["ego"], 3).tolist())


if __name__ == "__main__":
    main()
