"""
Remote control of the rover (web page DockerDemoRover): mode_manager
and config_server. Nav2 must run (start.sh). Do not start uwb.launch.py
by hand: the mode_manager starts and stops it.

config_dir/rover_params.yaml (if it exists) overrides the parameters of uwb_node
in uwb.launch.py; the web page writes it (settings).

    ros2 launch controller_package rover_control.launch.py
    ros2 launch controller_package rover_control.launch.py initial_mode:=uwb uwb_follow_mode:=hybrid

Switch modes from the web page or with
    ros2 topic pub --once /rover/set_mode std_msgs/String "data: uwb"
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.expanduser('~/Shoprover/config')
    return LaunchDescription([
        DeclareLaunchArgument('config_dir', default_value=config,
                              description='config folder (rover_params.yaml, files for the web page)'),
        DeclareLaunchArgument('nav2_params_file',
                              default_value=os.path.join(config, 'nav2_mppi.yaml'),
                              description='Nav2 parameter file (the one start.sh passes to Nav2)'),
        DeclareLaunchArgument('initial_mode', default_value='idle',
                              description='idle, manual or uwb'),
        DeclareLaunchArgument('uwb_follow_mode', default_value='navigate',
                              description='follow_mode of uwb.launch.py: navigate, following, hybrid'),
        # uwb.launch.py, started by the mode_manager, reads the same rover_params.yaml:
        # set before the mode_manager starts, so its child processes get it
        SetEnvironmentVariable('SHOPROVER_ROVER_PARAMS',
                               PathJoinSubstitution([LaunchConfiguration('config_dir'), 'rover_params.yaml'])),
        Node(
            package='controller_package',
            executable='mode_manager',
            name='mode_manager',
            output='screen',
            parameters=[{
                'initial_mode': LaunchConfiguration('initial_mode'),
                'uwb_follow_mode': LaunchConfiguration('uwb_follow_mode'),
            }],
        ),
        Node(
            package='controller_package',
            executable='config_server',
            name='config_server',
            output='screen',
            parameters=[{
                'config_dir': LaunchConfiguration('config_dir'),
                'nav2_params_file': LaunchConfiguration('nav2_params_file'),
            }],
        ),
    ])
