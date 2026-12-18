"""
Loop: drive a round of checkpoints again and again (controller_package loop_node).
Nav2 must run (start.sh) and the start pose must be set. Do not start
uwb_package at the same time.

    ros2 launch controller_package loop.launch.py                    # drive
    ros2 launch controller_package loop.launch.py record:=true       # place checkpoints (RViz "Publish Point")
    ros2 launch controller_package loop.launch.py record:=true clear:=true   # new list
    ros2 launch controller_package loop.launch.py laps:=3 start_index:=2

points_file: default ~/Shoprover/config/loop_points.yaml
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        ('points_file', os.path.expanduser('~/Shoprover/config/loop_points.yaml'),
         'YAML file with the checkpoints'),
        ('record', 'false', 'true: place checkpoints with RViz "Publish Point" instead of driving'),
        ('clear', 'false', 'record: start with an empty list'),
        ('laps', '0', 'number of laps, 0 = endless'),
        ('start_index', '0', 'first checkpoint (0-based)'),
        ('retry_delay', '3.0', 's before retrying a failed checkpoint'),
        ('max_retries', '2', 'retries before skipping a checkpoint'),
    ]
    typed = {'record': bool, 'clear': bool, 'laps': int, 'start_index': int,
             'retry_delay': float, 'max_retries': int, 'points_file': str}
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default, description=desc)
         for name, default, desc in args]
        + [Node(
            package='controller_package',
            executable='loop_node',
            name='loop_node',
            output='screen',
            parameters=[{name: ParameterValue(LaunchConfiguration(name), value_type=typed[name])
                         for name, _, _ in args}],
        )])
