"""locest 2D localization (GL-5 + IMU + wheel) on maps/<map>.
    ros2 launch locest_ros locest.launch.py map:=map_1123_1442 source:=cells   # 2D mapper map  (maps/<map>/locest/map.npz)
    ros2 launch locest_ros locest.launch.py map:=map_1127_1959 source:=curve   # track boundary curves (maps/<map>/locest/curves.npz)
                                                                              # + /locest/curves MarkerArray for RViz
Publishes /locest/odometry + TF map -> <child_frame> (base_link from the manager profiles, locest_base_link by default). Needs low_level.
Also serves the map's 2D grid (maps/<map>/grid/<map>.yaml) on /locest/grid for RViz (grid:=false to skip):
a small OccupancyGrid, sent once (transient local).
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
    nodes = [Node(package='locest_ros', executable='locest_node', name='locest', output='screen',
                  parameters=[{'map': name, 'maps_root': root, 'source': LaunchConfiguration('source'),
                               'init_from': LaunchConfiguration('init_from'),
                               'child_frame': LaunchConfiguration('child_frame'),
                               'est.min_range': float(LaunchConfiguration('min_range').perform(context)),
                               'est.max_range': float(LaunchConfiguration('max_range').perform(context)),
                               'est.min_inlier': float(LaunchConfiguration('min_inlier').perform(context))}])]
    # 2D grid for RViz (maps/<map>/grid/<map>.yaml)
    grid = os.path.join(root, name, 'grid', name + '.yaml')
    if LaunchConfiguration('grid').perform(context).lower() in ('1', 'true') and os.path.isfile(grid):
        nodes += [
            Node(package='nav2_map_server', executable='map_server', name='locest_map_server', output='screen',
                 parameters=[{'yaml_filename': grid, 'topic_name': '/locest/grid', 'frame_id': 'map'}]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='locest_map_lifecycle',
                 output='screen', parameters=[{'autostart': True, 'node_names': ['locest_map_server']}]),
        ]
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='map_1123_1442'),
        DeclareLaunchArgument('maps_root', default_value='~/unicorn_ws/maps'),
        DeclareLaunchArgument('source', default_value='cells'),
        DeclareLaunchArgument('init_from', default_value=''),
        DeclareLaunchArgument('grid', default_value='true'),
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
