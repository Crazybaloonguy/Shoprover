"""
Starts the UWB node: initialises the DW3000 and registers the anchors at
the tag. Start the tag first.

    ros2 launch uwb_package uwb.launch.py                      # NavigateToPose only
    ros2 launch uwb_package uwb.launch.py follow_mode:=hybrid  # Following Server + planner
    ros2 launch uwb_package uwb.launch.py follow_mode:=following

follow_mode following / hybrid also starts Nav2's Following Server
(opennav_following, config/following.yaml) with its own lifecycle manager;
Nav2 itself (start.sh) must run. Its cmd_vel goes into the same chain as the
controller's: cmd_vel_nav -> velocity_smoother -> collision_monitor -> cmd_vel.

If ~/Shoprover/config/rover_params.yaml exists (or the file in $SHOPROVER_ROVER_PARAMS),
its uwb_node block overrides the values below (written by the web page, settings).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


# overrides from the web page (config_server), see the docstring
ROVER_PARAMS = os.environ.get('SHOPROVER_ROVER_PARAMS',
                              os.path.expanduser('~/Shoprover/config/rover_params.yaml'))


def generate_launch_description():
    follow_mode = LaunchConfiguration('follow_mode')
    with_following = IfCondition(PythonExpression(["'", follow_mode, "' != 'navigate'"]))
    following_params = os.path.join(get_package_share_directory('uwb_package'), 'config', 'following.yaml')
    return LaunchDescription([
        DeclareLaunchArgument(
            'follow_mode', default_value='navigate',
            description='navigate (NavigateToPose), following (Following Server) or hybrid (both)'),
        DeclareLaunchArgument(
            'following_executable', default_value='opennav_following',
            description='executable of the Following Server (ros2 pkg executables opennav_following)'),
        DeclareLaunchArgument(
            'log_level', default_value='info',
            description='log level of uwb_node: info, or debug (distances + position every round)'),
        DeclareLaunchArgument(
            'following_cmd_vel', default_value='cmd_vel_nav',
            description='topic the Following Server drives on: input of the velocity_smoother'),
        Node(
            condition=with_following,
            package='opennav_following',
            executable=LaunchConfiguration('following_executable'),
            name='following_server',
            output='screen',
            parameters=[following_params],
            remappings=[('cmd_vel', LaunchConfiguration('following_cmd_vel'))],
        ),
        Node(
            condition=with_following,
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_following',
            output='screen',
            parameters=[{'autostart': True, 'node_names': ['following_server']}],
        ),
        Node(
            name='uwb_node',
            package='uwb_package',
            executable='uwb_node',
            output='screen',
            arguments=['--ros-args', '--log-level', ['uwb_node:=', LaunchConfiguration('log_level')]],
            parameters=[{
                # One address per DW3000, in the order of the CS pins in
                # driver/dw_platform/port.py (GPIO8, GPIO7, GPIO16). The tag
                # must wait for as many anchors.
                'anchor_addresses': [1, 2, 3],
                # x, y, z per anchor in m relative to base_link (antenna middle).
                # z: real height above base_link (measure it!): the tag is taken
                # at a fixed 1.70 m above base_link (TAG_HEIGHT in uwb_node.py),
                # the height difference goes into every distance.
                # y > 0 = left (seen from behind, in driving direction).
                # 0x0001 (GPIO8) front right, 0x0002 (GPIO7) front left, 0x0003
                # (GPIO16) rear right. Before, all y had the wrong sign (layout
                # mirrored: the rover turned away from the tag and spun on the spot).
                'anchor_positions': [0.52, -0.255, 0.0,   0.52, 0.255, 0.0,   -0.52, -0.18, 0.0],
                # Added to each measured distance (m), same order: true - measured,
                # mean over a few hundred rounds (debug log, raw values). From
                # a calibration at ~0.8 m and ~1.9 m; check again at ~3 m.
                'anchor_offsets': [0.104, 0.061, -0.113],
                # Goal for Nav2 (behavior_trees/follow_tag.xml): fixed frame and topic.
                # map = global frame of Nav2 with AMCL (start.sh).
                'goal_frame': 'map',
                'goal_topic': 'goal_update',
                # Start NavigateToPose with follow_tag.xml by itself;
                # navigation_bt: other behavior tree, empty = follow_tag.xml.
                'start_navigation': True,
                'navigation_bt': '',
                # Min. seconds between two goals (Nav2 replans 1x/s); the
                # filter runs on every round in between.
                'publish_period': 3.0,
                # New goal only if the tag moved at least this far (m) since
                # the last one; a person standing still sends nothing.
                'goal_min_move': 0.5,
                # Tag nearer than this (m) to the middle of the rover: no new
                # goals until it is further away. Front is 0.85 m ahead of the
                # middle, so 1.85 = person ~1 m before the front.
                'goal_stop_distance': 1.85,
                # Goal this far (m) before the tag, towards the rover: the
                # LiDAR sees the person, the tag itself lies inside an
                # obstacle of the costmap and Nav2 could not plan to it.
                # Must be more than leg radius + footprint half width +
                # padding (~0.15 + 0.31 + 0.10). offset + TruncatePath in
                # follow_tag.xml (0.6) = 1.6 m from the person to the middle of
                # the rover at the end of the path.
                'goal_offset': 1.0,
                # navigate: NavigateToPose only; following: Following Server
                # only; hybrid: Following Server, planner when the way to
                # the tag is blocked. Set with follow_mode:=... (see above).
                'follow_mode': follow_mode,
                # Kalman filter + /uwb/tag_pose in odom (smooth); goals for
                # NavigateToPose are transformed into goal_frame (map).
                'filter_frame': 'odom',
                'tag_pose_topic': 'uwb/tag_pose',
                # hybrid: way to the tag blocked = the line crosses an obstacle
                # of this costmap; the last tag_clearance m are the person.
                'costmap_topic': '/global_costmap/costmap',
                'tag_clearance': 0.8,
                'free_time': 1.5,        # s free before following again
                'stuck_time': 3.0,       # s not moving while the tag is far -> planner
                'follow_distance': 1.7,  # = desired_distance in config/following.yaml
                # SCHED_FIFO priority of the ranging process (0 = normal);
                # needs rtprio for the user, see README
                'ranging_priority': 80,
                # pose of the vehicle in odom straight from the odometry
                # (no TF listener in follow_mode following); '' = TF only
                'odom_topic': '/hoverboard_base_controller/odom',
            }] + ([ROVER_PARAMS] if os.path.isfile(ROVER_PARAMS) else []),
        ),
    ])
