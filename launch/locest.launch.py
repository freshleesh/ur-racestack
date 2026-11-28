"""locest 2D localization (GL-5 + IMU + wheel) on maps/<map>.
    ros2 launch locest_ros locest.launch.py map:=map_1123_1442 source:=cells   # 2D mapper map  (maps/<map>/locest/map.npz)
    ros2 launch locest_ros locest.launch.py map:=map_1123_1442 source:=glim    # GLIM wall band (maps/<map>/glim/<map>.pcd)
    ros2 launch locest_ros locest.launch.py map:=map_1127_1959 source:=curve   # track boundary curves (maps/<map>/locest/curves.npz)
                                                                              # + /locest/curves MarkerArray for RViz
Publishes /locest/odometry + TF map -> <child_frame> (locest_base_link: next to KISS | base_link: without KISS). Needs low_level.
Also serves the map's 2D grid (maps/<map>/glim/<map>.yaml) on /locest/grid for RViz (grid:=false to skip) -
a small OccupancyGrid, sent once (transient local), unlike the 2.4 MB /kiss_loc/map point cloud.
Start: keep the car still ~1 s, then RViz "2D Pose Estimate" (or it takes the first /kiss_loc/odometry pose).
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
                               'est.min_range': float(LaunchConfiguration('min_range').perform(context))}])]
    # 2D grid for RViz: GLIM map's grid, else a grid made from the cell map (maps/<map>/grid/<map>.yaml)
    grid = next((g for g in (os.path.join(root, name, 'glim', name + '.yaml'), os.path.join(root, name, 'grid', name + '.yaml'))
                 if os.path.isfile(g)), '')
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
        DeclareLaunchArgument('init_from', default_value='/kiss_loc/odometry'),
        DeclareLaunchArgument('grid', default_value='true'),
        # GL-5 beams closer than this are dropped: since 2026-11-27 something on the car blocks ~+-75..90 deg at 0.12-0.14 m
        DeclareLaunchArgument('min_range', default_value='0.3'),
        # base_link = locest is THE localization (map -> base_link, connects the sensor TF tree; KISS must be off).
        # locest_base_link = runs next to KISS for comparison.
        DeclareLaunchArgument('child_frame', default_value='locest_base_link'),
        OpaqueFunction(function=_nodes),
    ])
