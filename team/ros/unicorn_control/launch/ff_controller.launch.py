"""ff path-tracking controller on a map's raceline (run low_level + a localization first).

    ros2 launch unicorn_control ff_controller.launch.py map:=map_1121_1425 [speed_scale:=0.3] [v_max:=2.0]

Raceline: <maps_root>/<map>/raceline/raceline.csv (team/tools/raceline/make_raceline.py); in racestack the nuc14 manifest passes raceline:=cars/nuc14/maps/<map>/raceline/raceline.csv.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    cfg = os.path.join(get_package_share_directory('unicorn_control'), 'config', 'ff_controller.yaml')
    over = {'map': LaunchConfiguration('map').perform(context)}
    for k in ('speed_scale', 'v_max'):
        v = LaunchConfiguration(k).perform(context)
        if v:
            over[k] = float(v)
    return [Node(package='unicorn_control', executable='ff_controller', name='ff_controller', output='screen',
                 parameters=[cfg, over])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', description='map folder with raceline/raceline.csv'),
        DeclareLaunchArgument('speed_scale', default_value=''),
        DeclareLaunchArgument('v_max', default_value=''),
        OpaqueFunction(function=_nodes),
    ])
