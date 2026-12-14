"""
Publishes the data of the UWB anchors to ROS 2 and drives the rover after the
tag: Nav2's Following Server (follow directly, little delay), NavigateToPose
with a planner (around obstacles), or both (follow_mode, see below).

Topics:
  uwb/anchors   std_msgs/UInt16MultiArray  addresses of the anchors registered
                                           at the tag (latched)
  uwb/tag_pose  geometry_msgs/PoseStamped  filtered position of the tag in
                                           filter_frame, every round (10-20 Hz),
                                           for the Following Server (pose_topic of
                                           its FollowObject goal; topic name:
                                           parameter tag_pose_topic). Orientation
                                           points from the vehicle to the tag.
  goal_update   geometry_msgs/PoseStamped  goal in a fixed frame (parameter goal_frame,
                                           e.g. map or odom): goal_offset before the tag,
                                           on the line from the vehicle to the tag;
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

  follow_object     nav2_msgs/FollowObject    (follow_mode following / hybrid)
                                              Nav2's Following Server drives
                                              directly to desired_distance before
                                              the tag (config/following.yaml), no
                                              planner, no way around obstacles.
                                              Restarted if it ends, at most every
                                              NAV_RETRY s.

follow_mode:
  navigate   NavigateToPose only (as before)
  following  Following Server only
  hybrid     Following Server while the way to the tag is free; NavigateToPose
             (planner) when it is blocked: the straight line from the vehicle
             to the tag crosses an obstacle in the costmap (costmap_topic;
             the last tag_clearance m are the person itself and do not count),
             the Following Server gives up (FAILED_TO_CONTROL), or the rover is
             stuck (does not move for stuck_time s while the tag is far). Back
             to following when the line has been free for free_time s.
  Only one of both runs at a time (both drive cmd_vel): the other one is
  canceled first and started once it has ended.

Latched = transient local: nodes started later still get the last value.

The goal for Nav2 must be in a fixed frame: a goal in base_link would move
with the vehicle. Every measured position is therefore transformed into the
fixed frame filter_frame right when it is measured (to_filter_frame), with
the pose of the vehicle at that moment; the filter then runs on positions in
this frame. filter_frame = odom: smooth (map jumps when AMCL corrects), as
the Following Server wants it; goals for NavigateToPose are transformed into
goal_frame (map) when they are sent.
The pose of the vehicle in filter_frame comes straight from the odometry
topic (odom_topic, nav_msgs/Odometry of the diff drive controller, the same
pose it broadcasts as TF odom -> base_link) if filter_frame is its frame:
one subscription instead of a TF listener on all of /tf (odometry, wheel
joints, AMCL), less CPU on the Pi. In follow_mode following the node then
has no TF listener at all. TF is still used for map (goals for
NavigateToPose) and the costmap (hybrid), and as fallback if the odometry
is missing or in another frame.
The stamp of the goal is the current time, because the GoalUpdater ignores
goals older than the current one.

The goal is not the tag itself: the LiDAR sees the person wearing the tag,
so the tag lies inside an obstacle of the costmap (legs + inflation), and a
path to it cannot be planned. The goal is therefore goal_offset before the
tag, towards the vehicle, in free space. The person stays an obstacle: the
controller and the collision monitor still brake in front of them.
"""
import collections
import copy
import math
import os
import threading
import time

import rclpy.time
from geometry_msgs.msg import PoseStamped
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import UInt16MultiArray
from tf2_ros import Buffer, TransformListener


class UwbPublisher:

    NAV_RETRY = 2.0     # s, earliest restart of the navigation after it ended
    BLOCKED_COST = 99   # costmap value (OccupancyGrid 0..100): >= -> the middle of the rover
                        # would collide there (99 = inscribed, 100 = lethal)
    STUCK_MOVE = 0.1    # m, moved less than this in stuck_time -> stuck
    STUCK_MARGIN = 0.5  # m, ... while the tag is further than follow_distance + this
    FOLLOW_FAILED_TO_CONTROL = 903  # FollowObject.Result error code: could not drive there
    ODOM_MAX_AGE = 0.5  # s, older odometry is not used (controller stopped?)

    _STATUS = {0: 'unknown', 1: 'accepted', 2: 'executing', 3: 'canceling',
               4: 'succeeded', 5: 'canceled', 6: 'aborted'}

    def __init__(self, node, goal_frame='map', goal_topic='goal_update',
                 start_navigation=True, navigation_bt='', goal_min_move=0.3, goal_stop_distance=1.85,
                 goal_offset=1.0, follow_mode='navigate', filter_frame='odom',
                 tag_pose_topic='uwb/tag_pose', costmap_topic='/global_costmap/costmap',
                 tag_clearance=0.8, free_time=1.5, stuck_time=3.0, follow_distance=1.7,
                 odom_topic='/hoverboard_base_controller/odom'):
        self._node = node
        self._goal_frame = goal_frame
        self._filter_frame = filter_frame or goal_frame
        self._goal_min_move = goal_min_move     # m, publish only if the tag moved this far
        self._goal_stop_distance = goal_stop_distance   # m from base_link: tag nearer -> no goals
        self._goal_offset = max(goal_offset, 0.0)   # m, goal this far before the tag (towards the vehicle)
        self._goal_last = None                  # (x, y) of the last goal published on goal_topic
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._anchors_pub = node.create_publisher(UInt16MultiArray, 'uwb/anchors', latched)
        self._goal_pub = node.create_publisher(PoseStamped, goal_topic, 10)
        # absolute name: the Following Server subscribes to exactly this topic
        self._tag_pose_topic = tag_pose_topic if tag_pose_topic.startswith('/') else '/' + tag_pose_topic
        self._tag_pose_pub = node.create_publisher(PoseStamped, self._tag_pose_topic, 10)

        # navigation: publish_goal runs in the worker thread, the action
        # callbacks in the executor -> state under a lock
        self._nav_lock = threading.Lock()
        self._nav_client = None
        self._nav_goal = None           # ClientGoalHandle of the running navigation
        self._nav_pending = False       # goal sent, answer not there yet
        self._nav_ended = -math.inf     # time.monotonic() when the last navigation ended
        self._nav_closed = False        # node is shutting down: no new navigation
        self._nav_enabled = True        # False: NavigateToPose must not run (following)
        if follow_mode not in ('navigate', 'following', 'hybrid'):
            node.get_logger().error("follow_mode '%s' unknown (navigate, following, hybrid), "
                                    "using navigate" % follow_mode)
            follow_mode = 'navigate'
        self._mode = follow_mode if start_navigation else 'navigate'
        self._state = 'follow' if self._mode in ('following', 'hybrid') else 'navigate'
        self._tag_clearance = tag_clearance     # m before the tag that do not count as blocked
        self._free_time = free_time             # s the line must be free before following again
        self._stuck_time = stuck_time           # s without moving -> stuck
        self._follow_distance = follow_distance  # m, desired_distance of the Following Server
        self._free_since = None                 # time.monotonic() since the line is free
        self._track = collections.deque()       # (time, vehicle (x, y)) of the last stuck_time s
        self._costmap = None                    # last nav_msgs/OccupancyGrid
        # Following Server: same scheme as the navigation, under the same lock
        self._fol_client = None
        self._fol_goal = None           # ClientGoalHandle of the running following
        self._fol_pending = False
        self._fol_ended = -math.inf
        self._fol_error = 0             # error code of the last result (FollowObject.Result)
        if self._mode in ('following', 'hybrid'):
            from nav2_msgs.action import FollowObject
            from rclpy.action import ActionClient
            self._FollowObject = FollowObject
            self._fol_client = ActionClient(node, FollowObject, 'follow_object')
            self._nav_enabled = False
            node.get_logger().info('follow_mode %s: FollowObject with %s'
                                   % (self._mode, self._tag_pose_topic))
        if self._mode == 'hybrid':
            from nav_msgs.msg import OccupancyGrid
            # volatile: matches publishers with and without transient local
            node.create_subscription(OccupancyGrid, costmap_topic, self._on_costmap, 1)
        # pose of the vehicle: odometry topic, TF only where it is needed
        self._odom = None               # (x, y, yaw, time.monotonic(), frame_id, child_frame_id)
        if odom_topic:
            from nav_msgs.msg import Odometry
            # best effort, depth 1: only the newest pose counts (works with a reliable publisher)
            node.create_subscription(Odometry, odom_topic, self._on_odom,
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self._tf_buffer = None
        if not odom_topic or self._mode != 'following' or self._filter_frame != 'odom':
            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, node)
        node.get_logger().info('vehicle pose from %s%s' % (
            odom_topic or 'TF', ', TF for map / costmap' if odom_topic and self._tf_buffer else ''))
        if start_navigation and self._mode != 'following':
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

    @property
    def filter_frame(self):
        """Fixed frame the tag is filtered and published in (filter_frame, e.g. odom)."""
        return self._filter_frame

    def to_filter_frame(self, pos):
        """
        pos: (x, y) of the tag in m relative to the vehicle (base_link), just measured
        -> ((x, y) of the tag, (x, y) of the vehicle), both in filter_frame,
           or None if the transform is missing
        """
        odom = self._odom
        if (odom is not None and odom[4] == self._filter_frame and odom[5] == 'base_link'
                and time.monotonic() - odom[3] <= self.ODOM_MAX_AGE):
            x, y, yaw = odom[0], odom[1], odom[2]
            c, s = math.cos(yaw), math.sin(yaw)
            return [(x + c * pos[0] - s * pos[1], y + s * pos[0] + c * pos[1]), (x, y)]
        if self._tf_buffer is None:
            self._node.get_logger().warning(
                'no current odometry in %s (%s), point dropped' % (
                    self._filter_frame, 'none yet' if odom is None else
                    'frame %s -> %s, %.1f s old' % (odom[4], odom[5], time.monotonic() - odom[3])),
                throttle_duration_sec=2.0)
            return None
        try:
            return self._transform([pos, (0.0, 0.0)], 'base_link', self._filter_frame)
        except Exception as e:
            self._node.get_logger().warning('no transform base_link -> %s, point dropped: %s'
                                            % (self._filter_frame, e), throttle_duration_sec=2.0)
            return None

    def _transform(self, points, source, target):
        """
        points: [(x, y), ...] in source -> list of (x, y) in target (2D, latest
        transform); raises if the transform is missing.
        Time() = 0: latest available transform, i.e. the pose of the vehicle now.
        No timeout: waiting would not give a newer pose, and while the
        transform is missing the rounds would pile up behind the wait.
        """
        if source == target:
            return [tuple(p) for p in points]
        if self._tf_buffer is None:
            raise RuntimeError('no TF listener (follow_mode following with odometry)')
        tf = self._tf_buffer.lookup_transform(target, source, rclpy.time.Time())
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        c, s = math.cos(yaw), math.sin(yaw)
        return [(t.x + c * x - s * y, t.y + s * x + c * y) for x, y in points]

    def _on_odom(self, msg):
        """Odometry of the diff drive controller (executor thread): keep the newest pose."""
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        # one assignment: the worker thread always sees a complete pose
        self._odom = (p.x, p.y, yaw, time.monotonic(), msg.header.frame_id, msg.child_frame_id)

    # --- following / switching (every round) --------------------------------

    def update(self, tag, vehicle):
        """
        Every round, with the filtered position. tag, vehicle: (x, y) in
        filter_frame. Publishes the tag on tag_pose_topic and, in follow_mode
        following / hybrid, keeps the Following Server running and switches
        between following and NavigateToPose (see module docstring).
        """
        msg = PoseStamped()
        msg.header.frame_id = self._filter_frame
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = float(tag[0]), float(tag[1])
        yaw = math.atan2(tag[1] - vehicle[1], tag[0] - vehicle[0])
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        self._tag_pose_pub.publish(msg)
        if self._mode == 'navigate':
            return
        if self._mode == 'following':
            self._ensure_following()
            return
        now = time.monotonic()
        blocked = self.path_blocked(tag, vehicle)
        stuck = self._stuck(now, tag, vehicle)
        with self._nav_lock:
            failed = self._fol_error == self.FOLLOW_FAILED_TO_CONTROL
            self._fol_error = 0
        if self._state == 'follow':
            reason = ('way to the tag blocked' if blocked else 'rover stuck' if stuck
                      else 'Following Server could not drive on' if failed else None)
            if reason:
                self._node.get_logger().info('%s: switching to the planner (NavigateToPose)' % reason)
                self._state, self._free_since = 'navigate', None
                self._stop_following()
                with self._nav_lock:
                    self._nav_enabled = True
                self._goal_last = None              # next goal goes out at once
            else:
                self._ensure_following()
        if self._state == 'navigate':
            if blocked is False:                    # known free (None = no costmap: stay)
                self._free_since = self._free_since or now
                if now - self._free_since >= self._free_time:
                    self._node.get_logger().info('way to the tag free for %.1f s: switching to following'
                                                 % self._free_time)
                    self._state = 'follow'
                    self._track.clear()
                    self.stop_navigation()
                    self._ensure_following()
                    return
            else:
                self._free_since = None
            with self._nav_lock:
                idle = self._nav_goal is None and not self._nav_pending
            if idle:
                self.publish_goal(tag, vehicle)     # (re)start at once, not after publish_period

    def _on_costmap(self, msg):
        self._costmap = msg

    def path_blocked(self, tag, vehicle):
        """
        True if the straight line from the vehicle to tag_clearance before the
        tag crosses a cell >= BLOCKED_COST of the costmap, False if not, None
        if there is no costmap (or no transform into its frame). The last
        tag_clearance m are the person wearing the tag (legs + inflation).
        Cells outside the costmap count as free.
        """
        grid = self._costmap
        if grid is None:
            self._node.get_logger().warning('no costmap yet, cannot check the way to the tag',
                                            throttle_duration_sec=10.0)
            return None
        try:
            (tx, ty), (vx, vy) = self._transform([tag, vehicle], self._filter_frame, grid.header.frame_id)
        except Exception:
            return None
        info = grid.info
        res, w, h = info.resolution, info.width, info.height
        ox, oy = info.origin.position.x, info.origin.position.y
        length = math.hypot(tx - vx, ty - vy) - self._tag_clearance
        if length <= 0.0 or res <= 0.0:
            return False
        ux, uy = (tx - vx) / (length + self._tag_clearance), (ty - vy) / (length + self._tag_clearance)
        steps = int(length / (res / 2.0)) + 1
        data = grid.data
        for k in range(steps + 1):
            d = length * k / steps
            # floor, not int(): int(-0.3) = 0 would put a point left of / below the map into its first cell
            i, j = math.floor((vx + ux * d - ox) / res), math.floor((vy + uy * d - oy) / res)
            if 0 <= i < w and 0 <= j < h and data[j * w + i] >= self.BLOCKED_COST:
                return True
        return False

    def _stuck(self, now, tag, vehicle):
        """
        True if the vehicle moved less than STUCK_MOVE in the last stuck_time s
        although the tag is further than follow_distance + STUCK_MARGIN (e.g.
        the collision monitor stops it in front of an obstacle beside the line).
        Only counted while following.
        """
        if self._state != 'follow':
            self._track.clear()
            return False
        self._track.append((now, vehicle))
        while self._track and now - self._track[0][0] > self._stuck_time:
            self._track.popleft()
        far = math.hypot(tag[0] - vehicle[0], tag[1] - vehicle[1]) > self._follow_distance + self.STUCK_MARGIN
        t0, v0 = self._track[0]
        if not far or now - t0 < 0.9 * self._stuck_time:
            return False
        return max(math.hypot(v[0] - v0[0], v[1] - v0[1]) for _, v in self._track) < self.STUCK_MOVE

    def _ensure_following(self):
        """Start FollowObject if it does not run (and NavigateToPose has ended), at most every NAV_RETRY s."""
        with self._nav_lock:
            if (self._fol_client is None or self._nav_closed or self._fol_pending or self._fol_goal is not None
                    or self._nav_goal is not None or self._nav_pending
                    or time.monotonic() - self._fol_ended < self.NAV_RETRY):
                return
            if not self._fol_client.server_is_ready():
                self._node.get_logger().warning('follow_object not available (Following Server running? '
                                                'uwb.launch.py follow_mode:=...)', throttle_duration_sec=5.0)
                return
            self._fol_pending = True
        goal = self._FollowObject.Goal()
        goal.pose_topic = self._tag_pose_topic
        goal.tracked_frame = ''
        # max_duration 0 = no limit
        future = self._fol_client.send_goal_async(goal)
        future.add_done_callback(self._on_follow_response)

    def _on_follow_response(self, future):
        try:
            handle = future.result()
        except Exception as e:
            handle, error = None, e
        else:
            error = None
        with self._nav_lock:
            self._fol_pending = False
            if handle is None or not handle.accepted:
                self._fol_ended = time.monotonic()
                self._node.get_logger().warning('FollowObject rejected%s' % (': %s' % error if error else ''))
                return
            self._fol_goal = handle
            stop = self._nav_closed or self._state != 'follow'
        if stop:                         # shutdown / switched while the goal was on its way
            handle.cancel_goal_async()
        else:
            self._node.get_logger().info('following started (Following Server)')
        handle.get_result_async().add_done_callback(lambda f: self._on_follow_result(f, handle))

    def _on_follow_result(self, future, handle):
        try:
            res = future.result()
            status, code, text = res.status, res.result.error_code, res.result.error_msg
        except Exception:
            status, code, text = 0, 0, ''
        with self._nav_lock:
            if handle is self._fol_goal:
                self._fol_goal = None
            self._fol_ended = time.monotonic()
            self._fol_error = code
            quiet = self._nav_closed or self._state != 'follow'
        if not quiet:
            self._node.get_logger().warning('following ended (%s, error %d %s), restarting'
                                            % (self._STATUS.get(status, status), code, text))

    def _stop_following(self):
        """Cancel the running FollowObject (no wait); not restarted while navigating."""
        with self._nav_lock:
            handle = self._fol_goal
        if handle is not None:
            handle.cancel_goal_async()

    def stop_navigation(self):
        """Cancel the running NavigateToPose (no wait) and start no new one until enabled again."""
        with self._nav_lock:
            self._nav_enabled = False
            handle = self._nav_goal
        if handle is not None:
            handle.cancel_goal_async()

    def publish_goal(self, tag, vehicle):
        """
        tag, vehicle: (x, y) in goal_frame. The goal is goal_offset before the
        tag on the line from the vehicle to the tag (the tag itself lies in the
        obstacle the person makes in the costmap); orientation points from the
        vehicle to the tag.
        Published only if the tag moved >= goal_min_move since the last published
        goal: a person standing still gives no new goals (no replanning, no jitter).
        Nothing at all (no goal, no navigation start) while the tag is nearer
        than goal_stop_distance to the vehicle (base_link): the rover is close
        enough, it waits until the person walks away again.
        Returns True if published.
        tag, vehicle come in filter_frame and are transformed into goal_frame.
        Nothing while the Following Server drives (follow_mode following, or
        hybrid while the way is free).
        """
        if self._state != 'navigate':
            return False
        try:
            tag, vehicle = self._transform([tag, vehicle], self._filter_frame, self._goal_frame)
        except Exception as e:
            self._node.get_logger().warning('no transform %s -> %s, no goal: %s'
                                            % (self._filter_frame, self._goal_frame, e),
                                            throttle_duration_sec=2.0)
            return False
        dist = math.hypot(tag[0] - vehicle[0], tag[1] - vehicle[1])
        if dist < self._goal_stop_distance:
            self._node.get_logger().debug('tag within %.2f m of the vehicle, no new goal'
                                          % self._goal_stop_distance)
            return False
        moved = (self._goal_last is None or
                 math.hypot(tag[0] - self._goal_last[0], tag[1] - self._goal_last[1]) >= self._goal_min_move)
        yaw = math.atan2(tag[1] - vehicle[1], tag[0] - vehicle[0])
        back = min(self._goal_offset, dist)     # never behind the vehicle
        goal = (tag[0] - back * math.cos(yaw), tag[1] - back * math.sin(yaw))
        msg = PoseStamped()
        msg.header.frame_id = self._goal_frame
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = float(goal[0]), float(goal[1]), 0.0
        msg.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.orientation.w = math.cos(yaw / 2.0)
        action = self._claim_navigation(moved)
        if moved or action:
            self._goal_pub.publish(msg)
            self._goal_last = (tag[0], tag[1])
        if action:
            self._send_navigation_goal(msg, preempt=(action == 'preempt'))
        return moved

    # --- navigation -------------------------------------------------------

    def _claim_navigation(self, moved):
        """
        Decide if this goal also goes to Nav2 as NavigateToPose goal:
        'start'   no navigation running (at most every NAV_RETRY s, also if
                  the tag did not move)
        'preempt' navigation running and the tag moved: bt_navigator puts the
                  new goal into the running navigation (same behavior tree),
                  the old action goal ends as aborted
        None      nothing to send
        Every new goal thus reaches Nav2 both ways (goal_update for the
        GoalUpdater and the action goal); if one of them does not work, the
        other one still does.
        """
        if self._nav_client is None:
            return None
        with self._nav_lock:
            if (self._nav_closed or self._nav_pending or not self._nav_enabled
                    or self._fol_goal is not None or self._fol_pending):
                return None
            if self._nav_goal is not None:
                action = 'preempt' if moved else None
            elif time.monotonic() - self._nav_ended >= self.NAV_RETRY:
                action = 'start'
            else:
                action = None
            if action is None:
                return None
            if not self._nav_client.server_is_ready():
                self._node.get_logger().warning('navigate_to_pose not available (is Nav2 running?), '
                                                'navigation not started', throttle_duration_sec=5.0)
                return None
            self._nav_pending = True
            return action

    def _send_navigation_goal(self, pose, preempt):
        """
        The action goal gets a stamp 1 ms before pose's (= the goal_update
        message): the GoalUpdater only takes a goal from goal_update that is
        NEWER than the action goal. With the same stamp it would warn
        "timestamp of the received goal is older than the current goal" on
        every tick until the next goal_update.
        """
        goal = self._NavigateToPose.Goal()
        goal.pose = copy.deepcopy(pose)
        stamp = goal.pose.header.stamp
        ns = stamp.sec * 1_000_000_000 + stamp.nanosec - 1_000_000
        stamp.sec, stamp.nanosec = divmod(ns, 1_000_000_000)
        goal.behavior_tree = self._nav_bt
        x, y = pose.pose.position.x, pose.pose.position.y
        if preempt:
            self._node.get_logger().info('new goal for the navigation: (%.2f, %.2f) in %s, %.2f m before the tag'
                                         % (x, y, self._goal_frame, self._goal_offset))
        else:
            self._node.get_logger().info('starting navigation to (%.2f, %.2f) in %s, %.2f m before the tag'
                                         % (x, y, self._goal_frame, self._goal_offset))
        future = self._nav_client.send_goal_async(goal)
        future.add_done_callback(lambda f: self._on_goal_response(f, preempt))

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
            closed = self._nav_closed or not self._nav_enabled
        if not preempt:
            self._node.get_logger().info('navigation started (%s)' % os.path.basename(self._nav_bt))
        if closed:                       # shutdown / switched while the goal was on its way
            handle.cancel_goal_async()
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
            closed = self._nav_closed or not self._nav_enabled
        if not closed:
            self._node.get_logger().warning('navigation ended (%s), restarting with the next goal'
                                            % self._STATUS.get(status, status))

    def cancel_navigation(self, timeout=1.0):
        """Stop the running navigation and following (rover stops) and start no new one."""
        with self._nav_lock:
            self._nav_closed = True
            handles = [(h, what) for h, what in ((self._nav_goal, 'navigation'),
                                                  (self._fol_goal, 'following')) if h is not None]
        for handle, what in handles:
            try:
                future = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(self._node, future, timeout_sec=timeout)
                self._node.get_logger().info('%s canceled' % what)
            except Exception as e:
                self._node.get_logger().warning('could not cancel the %s: %s' % (what, e))
