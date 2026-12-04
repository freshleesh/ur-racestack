"""Obstacle detection on the curve map (obstacle_node, 2026-12-02). Needs a localization on /car_state/odom (locest) and low_level (/scan).
    ros2 launch locest_ros obstacles.launch.py map:=map_1127_1959 margin:=0.30 confirm:=3
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='map_1127_1959'),
        DeclareLaunchArgument('maps_root', default_value='~/unicorn_ws/maps'),
        DeclareLaunchArgument('margin', default_value='0.30'),   # [m] into the track from the boundary curves
        DeclareLaunchArgument('confirm', default_value='3'),     # scans a cluster must be seen before it is an obstacle
        Node(package='locest_ros', executable='obstacle_node', name='obstacles', output='screen',
             parameters=[{'map': LaunchConfiguration('map'), 'maps_root': LaunchConfiguration('maps_root'),
                          'margin': ParameterValue(LaunchConfiguration('margin'), value_type=float),
                          'confirm': ParameterValue(LaunchConfiguration('confirm'), value_type=int)}]),
    ])
