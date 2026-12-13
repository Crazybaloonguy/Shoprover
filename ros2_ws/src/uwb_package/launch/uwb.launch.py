"""
Starts the UWB node: initialises the DW3000 and registers the anchors at
the tag. Start the tag first.

    ros2 launch uwb_package uwb.launch.py
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            name='uwb_node',
            package='uwb_package',
            executable='uwb_node',
            output='screen',
            parameters=[{
                # One address per DW3000, in the order of the CS pins in
                # driver/dw_platform/port.py (GPIO8, GPIO7, GPIO16). The tag
                # must wait for as many anchors.
                'anchor_addresses': [1, 2, 3],
                # x, y, z per anchor in m relative to base_link (antenna middle).
                # z: height above base_link; with all anchors at the same
                # height its value does not matter (tag assumed at that height).
                'anchor_positions': [0.52, 0.255, 0.0,   0.52, -0.255, 0.0,   -0.52, 0.18, 0.0],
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
            }],
        ),
    ])
