"""
Publishes the data of the UWB anchors to ROS 2 and starts the navigation.

Topics:
  uwb/anchors   std_msgs/UInt16MultiArray  addresses of the anchors registered
                                           at the tag (latched)
  goal_update   geometry_msgs/PoseStamped  position of the tag in a fixed frame
                                           (parameter goal_frame, e.g. map or odom);
                                           orientation points from the vehicle to the tag.
                                           Goal for the GoalUpdater in the behavior tree
                                           (topic name: parameter goal_topic)

Action (client):
  navigate_to_pose  nav2_msgs/NavigateToPose  started with the first goal, with the
                                              behavior tree behavior_trees/follow_tag.xml
                                              of this package (based on Nav2's
                                              follow_point.xml; field
                                              behavior_tree of the goal, so the Nav2
                                              config does not have to change). The tree
                                              keeps running and takes every new goal from
                                              goal_update. If the navigation ends (aborted,
                                              rejected, Nav2 restarted, ...), it is started
                                              again with the next goal, at most every
                                              NAV_RETRY s.

Latched = transient local: nodes started later still get the last value.

The goal for Nav2 must be in a fixed frame: a goal in base_link would move
with the vehicle. Every measured position is therefore transformed into the
fixed frame right when it is measured (to_goal_frame), with the pose of the
vehicle at that moment; the filter then runs on positions in the fixed frame.
The stamp of the goal is the current time, because the GoalUpdater ignores
goals older than the current one.
"""
import math
import os
import threading
import time

import rclpy.time
from geometry_msgs.msg import PoseStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import UInt16MultiArray
from tf2_ros import Buffer, TransformListener


class UwbPublisher:

    NAV_RETRY = 2.0     # s, earliest restart of the navigation after it ended
    NAV_RESEND = 1.0    # m, the tag moved this far from the last NavigateToPose goal -> send a
                        # new one (backup; normally the GoalUpdater takes goal_update)

    _STATUS = {0: 'unknown', 1: 'accepted', 2: 'executing', 3: 'canceling',
               4: 'succeeded', 5: 'canceled', 6: 'aborted'}

    def __init__(self, node, goal_frame='map', goal_topic='goal_update',
                 start_navigation=True, navigation_bt='', goal_min_move=0.3):
        self._node = node
        self._goal_frame = goal_frame
        self._goal_min_move = goal_min_move     # m, publish only if the tag moved this far
        self._goal_last = None                  # (x, y) of the last goal published on goal_topic
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._anchors_pub = node.create_publisher(UInt16MultiArray, 'uwb/anchors', latched)
        self._goal_pub = node.create_publisher(PoseStamped, goal_topic, 10)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, node)

        # navigation: publish_goal runs in the worker thread, the action
        # callbacks in the executor -> state under a lock
        self._nav_lock = threading.Lock()
        self._nav_client = None
        self._nav_goal = None           # ClientGoalHandle of the running navigation
        self._nav_pending = False       # goal sent, answer not there yet
        self._nav_sent = None           # (x, y) of the last goal sent to Nav2
        self._nav_ended = -math.inf     # time.monotonic() when the last navigation ended
        self._nav_closed = False        # node is shutting down: no new navigation
        if start_navigation:
            self._nav_bt = navigation_bt or self._follow_tag_bt()
            if self._nav_bt:
                from nav2_msgs.action import NavigateToPose
                from rclpy.action import ActionClient
                self._NavigateToPose = NavigateToPose
                self._nav_client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
                node.get_logger().info('navigation: NavigateToPose with %s' % self._nav_bt)

    def _follow_tag_bt(self):
        """behavior_trees/follow_tag.xml of this package (installed by setup.py)"""
        try:
            from ament_index_python.packages import get_package_share_directory
            path = os.path.join(get_package_share_directory('uwb_package'),
                                'behavior_trees', 'follow_tag.xml')
        except Exception as e:
            self._node.get_logger().error('uwb_package share not found, navigation is not started: %s' % e)
            return ''
        if not os.path.isfile(path):
            self._node.get_logger().error('%s missing, navigation is not started' % path)
            return ''
        return path

    def publish_anchors(self, addresses):
        msg = UInt16MultiArray()
        msg.data = list(addresses)
        self._anchors_pub.publish(msg)

    def to_goal_frame(self, pos):
        """
        pos: (x, y) of the tag in m relative to the vehicle (base_link), just measured
        -> ((x, y) of the tag, (x, y) of the vehicle), both in goal_frame,
           or None if the transform is missing
        """
        try:
            # Time() = 0: latest available transform, i.e. the pose of the vehicle now.
            # No timeout: waiting would not give a newer pose, and while the
            # transform is missing the rounds would pile up behind the wait.
            tf = self._tf_buffer.lookup_transform(self._goal_frame, 'base_link', rclpy.time.Time())
        except Exception as e:
            self._node.get_logger().warning('no transform base_link -> %s, point dropped: %s'
                                            % (self._goal_frame, e), throttle_duration_sec=2.0)
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        c, s = math.cos(yaw), math.sin(yaw)
        tag = (t.x + c * pos[0] - s * pos[1],
               t.y + s * pos[0] + c * pos[1])
        return tag, (t.x, t.y)

    def publish_goal(self, tag, vehicle):
        """
        tag, vehicle: (x, y) in goal_frame; orientation points from the vehicle to the tag.
        Published only if the tag moved >= goal_min_move since the last published
        goal: a person standing still gives no new goals (no replanning, no jitter).
        Returns True if published.
        """
        moved = (self._goal_last is None or
                 math.hypot(tag[0] - self._goal_last[0], tag[1] - self._goal_last[1]) >= self._goal_min_move)
        msg = PoseStamped()
        msg.header.frame_id = self._goal_frame
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = float(tag[0]), float(tag[1]), 0.0
        yaw = math.atan2(tag[1] - vehicle[1], tag[0] - vehicle[0])
        msg.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.orientation.w = math.cos(yaw / 2.0)
        if moved:
            self._goal_pub.publish(msg)
            self._goal_last = (tag[0], tag[1])
        self._ensure_navigation(msg)    # also when not moved: restarts an ended navigation
        return moved

    # --- navigation -------------------------------------------------------

    def _ensure_navigation(self, pose):
        """
        Send pose to Nav2 as NavigateToPose goal (follow_tag.xml):
        - no navigation running: start one (at most every NAV_RETRY s)
        - navigation running and the tag moved >= NAV_RESEND since the last
          goal: send the new goal; bt_navigator takes it over in the running
          navigation (preemption, same behavior tree), the old goal ends as
          aborted. Does not rely on the GoalUpdater alone.
        """
        if self._nav_client is None:
            return
        x, y = pose.pose.position.x, pose.pose.position.y
        with self._nav_lock:
            if self._nav_closed or self._nav_pending:
                return
            running = self._nav_goal is not None
            if running:
                last = self._nav_sent
                if last is not None and math.hypot(x - last[0], y - last[1]) < self.NAV_RESEND:
                    return
            elif time.monotonic() - self._nav_ended < self.NAV_RETRY:
                return
            if not self._nav_client.server_is_ready():
                self._node.get_logger().warning('navigate_to_pose not available (is Nav2 running?), '
                                                'navigation not started', throttle_duration_sec=5.0)
                return
            goal = self._NavigateToPose.Goal()
            goal.pose = pose
            goal.behavior_tree = self._nav_bt
            self._nav_pending = True
            self._nav_sent = (x, y)
        if running:
            self._node.get_logger().info('new goal for the navigation: tag at (%.2f, %.2f) in %s'
                                         % (x, y, self._goal_frame))
        else:
            self._node.get_logger().info('starting navigation to the tag (%.2f, %.2f) in %s'
                                         % (x, y, self._goal_frame))
        future = self._nav_client.send_goal_async(goal)
        future.add_done_callback(lambda f: self._on_goal_response(f, running))

    def _on_goal_response(self, future, preempt):
        try:
            handle = future.result()
        except Exception as e:
            handle, error = None, e
        else:
            error = None
        with self._nav_lock:
            self._nav_pending = False
            if handle is None or not handle.accepted:
                if not preempt:
                    self._nav_ended = time.monotonic()
                self._node.get_logger().warning('goal rejected by Nav2%s'
                                                % (': %s' % error if error else ''))
                return
            self._nav_goal = handle      # a preempted old goal is forgotten (see _on_result)
            closed = self._nav_closed
        if not preempt:
            self._node.get_logger().info('navigation started (%s)' % os.path.basename(self._nav_bt))
        if closed:                       # shutdown came while the goal was on its way
            handle.cancel_goal_async()
            return
        handle.get_result_async().add_done_callback(lambda f: self._on_result(f, handle))

    def _on_result(self, future, handle):
        try:
            status = future.result().status
        except Exception:
            status = 0
        with self._nav_lock:
            if handle is not self._nav_goal or self._nav_pending:
                # replaced by a newer goal (preemption): the navigation goes on
                if handle is self._nav_goal:
                    self._nav_goal = None
                return
            self._nav_goal = None
            self._nav_ended = time.monotonic()
            closed = self._nav_closed
        if not closed:
            self._node.get_logger().warning('navigation ended (%s), restarting with the next goal'
                                            % self._STATUS.get(status, status))

    def cancel_navigation(self, timeout=1.0):
        """Stop the running navigation (rover stops) and start no new one."""
        with self._nav_lock:
            self._nav_closed = True
            handle = self._nav_goal
        if handle is None:
            return
        try:
            future = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self._node, future, timeout_sec=timeout)
            self._node.get_logger().info('navigation canceled')
        except Exception as e:
            self._node.get_logger().warning('could not cancel the navigation: %s' % e)
