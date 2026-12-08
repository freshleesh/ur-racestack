"""locest 2D localization (GL-5 + IMU + wheel) on the track-boundary curves maps/<map>/locest/curves.npz.
    ros2 launch locest_ros locest.launch.py map:=map_1127_1959
  Two-stage estimate (2026-12-02): lidar odometry on a 3 s local map, matched to the curves at every scan.
  /locest/curves MarkerArray for RViz. (The cell map, source:=cells, was removed 2026-12-02.)
  estimator:=two     (default) two-stage: lidar odometry local map matched to the curves
  estimator:=simple  the plain filter: every scan matched to the curves, IMU yaw rate + wheel speed prediction
                     (no lidar odometry, no factor graph, no motor-current wheel correction) - the version that ran
                     well on the unchanged track
  estimator:=fg      sliding-window factor graph (fg.py)
Publishes /car_state/odom + TF map -> <child_frame> (base_link from the manager profiles, locest_base_link by default):
the same topic as racestack's localization, so it plugs into either stack (2026-12-04; was /locest/odometry). Needs low_level.
Also publishes the map's 2D grid (maps/<map>/grid/<map>.yaml) on grid_topic (/locest/grid; /map in racestack; grid:=false
to skip): a small OccupancyGrid, sent once (transient local), by locest_node itself (no nav2 map_server).
Topics in: scan_topic /scan, imu_topic /microstrain/imu/data_raw (racestack: /imu/data_raw), wheel /vesc/odom.
Start: keep the car still ~1 s, then RViz "2D Pose Estimate" (or init_from:=<odometry topic> to take its first pose).
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    name = LaunchConfiguration('map').perform(context)
    root = os.path.expanduser(LaunchConfiguration('maps_root').perform(context))
    est = LaunchConfiguration('estimator').perform(context)
    mode = {'two': {'est.two': True, 'est.fg': False},
            # simple (each scan on the curve map; map_1207_1629 since 2026-12-07): the wheel speed is trusted less
            # (sig_vk 0.02 -> 0.1) and corrected for spin / lock by the motor current. Replay of 3 bags on that track:
            # longitudinal error on the straights p90 5.9-7.8 -> 3.7-4.9 cm, max 30-57 -> 7-37 cm, lateral unchanged.
            # 2026-12-08: points kept up to 0.3 m off the curves (gate 0.6 -> 0.3, was 0.3 -> 0.1). With 0.1 the pose drifted
            # 45 cm sideways into a corner (bag_1796698616, both laps) and the scan could not pull it back (the far points
            # were dropped) until it jumped. Replay, max scan residual: 23 -> 5.3 cm there; 19/10/13/5.9 -> 6.0/7.6/5.4/5.8 cm
            # on bag_1796695975 / ff2 / ff_1 / bag_1796634346, median unchanged.
            'simple': {'est.two': False, 'est.fg': False, 'est.wheel_cur': True, 'est.sig_vk': 0.1,
                       'est.gate0': 0.6, 'est.gate_end': 0.3},
            'fg': {'est.two': False, 'est.fg': True}}
    if est not in mode:
        raise RuntimeError(f"estimator:={est} (two | simple | fg)")
    mode[est]['est.two_sub_T'] = float(LaunchConfiguration('submap').perform(context))
    mode[est]['est.two_sub_L'] = float(LaunchConfiguration('submap_len').perform(context))
    nodes = [Node(package='locest_ros', executable='locest_node', name='locest', output='screen',
                  parameters=[{**mode[est], 'map': name, 'maps_root': root, 'source': LaunchConfiguration('source'),
                               'init_from': LaunchConfiguration('init_from'),
                               'child_frame': LaunchConfiguration('child_frame'),
                               'est.min_range': float(LaunchConfiguration('min_range').perform(context)),
                               'est.max_range': float(LaunchConfiguration('max_range').perform(context)),
                               'est.min_inlier': float(LaunchConfiguration('min_inlier').perform(context)),
                               'imu_topic': LaunchConfiguration('imu_topic'),
                               'odom_topic': LaunchConfiguration('odom_topic'),
                               'grid_topic': LaunchConfiguration('grid_topic').perform(context)
                               if LaunchConfiguration('grid').perform(context).lower() in ('1', 'true') else ''}])]
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='map_1127_1959'),
        DeclareLaunchArgument('maps_root', default_value='~/unicorn_ws/maps'),
        DeclareLaunchArgument('source', default_value='curve'),   # only 'curve' (kept for old command lines)
        DeclareLaunchArgument('init_from', default_value=''),
        DeclareLaunchArgument('estimator', default_value='two'),
        DeclareLaunchArgument('submap', default_value='5.0'),   # [s] est.two_sub_T, used only with submap_len 0
        DeclareLaunchArgument('submap_len', default_value='7.0'),   # [m] est.two_sub_L: submap by distance driven (live: ur-pit slider)
        DeclareLaunchArgument('grid', default_value='true'),
        DeclareLaunchArgument('grid_topic', default_value='/locest/grid'),
        DeclareLaunchArgument('imu_topic', default_value='/microstrain/imu/data_raw'),
        DeclareLaunchArgument('odom_topic', default_value='/car_state/odom'),
        # GL-5 beams closer than this are dropped: since 2026-11-27 something on the car blocks ~+-75..90 deg at 0.12-0.14 m
        DeclareLaunchArgument('min_range', default_value='0.3'),
        # beams farther than this are dropped (2026-11-30: curve map replays 1350 / 1657 at 5 m vs 12 m: lateral within
        # 1.2 cm, longitudinal up to 9-12 cm ahead on the left straight, back in sync at the U-turn).
        # 2026-12-01 back to 12 m: with the track changed (rec_1201_1106) the near walls at the start of the left straight
        # no longer match the map; at 5 m the far, unchanged walls are cut off and the pose turned up to 3.3 deg / 10 cm
        # wrong (far points on a wall: 5 m pose 0.03-0.10, 12 m pose 0.6-0.9).
        DeclareLaunchArgument('max_range', default_value='12.0'),
        # a scan is rejected when fewer than this fraction of its points lie within 10 cm of a wall. 0 = never reject:
        # every scan corrects with the points that do match (2026-12-01, track changed on purpose, bags 1731/1734/1738:
        # at 0.35 the scans were dropped while the pose was still right -> dead reckoning -> lost (1731, 1738); at 0 the
        # pose held until the crashes, same as the offline recovery search). 0.35 = old behaviour.
        DeclareLaunchArgument('min_inlier', default_value='0.0'),
        # base_link = locest is THE localization (map -> base_link, connects the sensor TF tree).
        # locest_base_link = runs next to another localization for comparison.
        DeclareLaunchArgument('child_frame', default_value='locest_base_link'),
        OpaqueFunction(function=_nodes),
    ])
