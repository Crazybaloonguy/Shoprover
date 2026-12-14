"""
ROS 2 node for the UWB anchors on the Raspberry Pi.

Each anchor is one DW3000 on the shared SPI bus: the i-th address in
anchor_addresses belongs to device i (the i-th CS pin in
driver/dw_platform/port.py). On start the node initialises these devices
and registers each anchor at the tag (handshake, see driver/handshake.py).
After that the tag ranges the anchors one after the other (DS-TWR, see
driver/ranging.py); each anchor computes its distance to the tag. Once
every anchor has a new distance, the position of the tag (x/y relative to
the vehicle) is computed by trilateration (least squares over all
distances, see get_coordinates) and transformed into the
fixed frame filter_frame with the current pose of the vehicle (TF). Before
that, a Hampel filter per anchor replaces single outliers of the distances
(see hampel). In the fixed frame the position goes through a Kalman filter
with a velocity model after every round; every publish_period the
filtered position is published on goal_update (goal for Nav2), but only if
the tag moved at least goal_min_move since the last published goal. The DW3000s are driven by
their interrupts (see uwb_driver.py), in a process of their own
(ranging_process.py): the answer to the tag is due within ~15 ms and must
not wait for the GIL of this process (rclpy, TF). A worker thread sleeps
until that process sends a result, so the node keeps spinning while it
waits for the tag. Progress and results go out through UwbPublisher.

Parameters:
  anchor_addresses  addresses of the anchors, one per DW3000, e.g. [1, 2, 3]
                    (default [1])
  anchor_positions  x/y/z of each anchor in m relative to the vehicle
                    (base_link), flat: [x0, y0, z0, x1, y1, z1, ...], same
                    order as anchor_addresses
  anchor_offsets    m added to each anchor's measured distance (calibration:
                    true - measured, mean over a few hundred rounds), same
                    order as anchor_addresses (default all 0.0)
  goal_frame        fixed frame the goal for NavigateToPose is published in
                    (default map, the global frame of Nav2 with AMCL)
  filter_frame      fixed frame the Kalman filter runs in and the tag is
                    published in for the Following Server (default odom:
                    smooth, map jumps when AMCL corrects)
  follow_mode       navigate (NavigateToPose only, default), following
                    (Nav2 Following Server only) or hybrid (Following Server,
                    planner when the way is blocked), see uwb_publisher.py
  tag_pose_topic    topic of the filtered tag for the Following Server
                    (default uwb/tag_pose), every round
  costmap_topic     costmap for the check if the way to the tag is free
                    (hybrid; default /global_costmap/costmap)
  tag_clearance     m before the tag that do not count as blocked: the person
                    itself (default 0.8)
  free_time         s the way must be free before following again (default 1.5)
  stuck_time        s without moving while the tag is far -> planner (default 3.0)
  odom_topic        nav_msgs/Odometry with the pose of the vehicle in odom
                    (default /hoverboard_base_controller/odom; empty = TF
                    only), see uwb_publisher.py
  follow_distance   m, desired_distance of the Following Server
                    (config/following.yaml, default 1.7)
  goal_topic        topic of the goal for Nav2 (default goal_update, the topic
                    the GoalUpdater in the behavior tree listens on)
  publish_period    min. s between two goals on goal_topic (default 1.0, Nav2
                    replans once per second anyway)
  goal_min_move     m the tag must have moved since the last goal for a new
                    one (default 0.3)
  goal_stop_distance  m from the middle of the vehicle (base_link): tag nearer
                    -> no new goals until it is further away again (default
                    1.85 = ~1 m before the front, which is 0.85 m ahead)
  goal_offset       m: the goal is this far before the tag, towards the vehicle
                    (default 1.0). The tag itself lies inside the obstacle the
                    person makes in the costmap, Nav2 could not plan to it.
  start_navigation  start NavigateToPose with the first goal (default true)
  navigation_bt     behavior tree for NavigateToPose (default empty =
                    behavior_trees/follow_tag.xml of this package)
  ranging_priority  real-time priority (SCHED_FIFO, 1..99) of the ranging
                    process (default 80; 0 = normal priority). Needs rtprio
                    for the user (see README), otherwise a warning and normal
                    priority.
"""

import collections
import math
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.logging import LoggingSeverity
from rclpy.node import Node

from uwb_package.ranging_process import RangingProcess
from uwb_package.uwb_publisher import UwbPublisher


class UwbNode(Node):

    KALMAN_R = 0.1 ** 2     # measurement noise: variance of one position in m^2 (here +-10 cm)
    KALMAN_Q = 0.2          # process noise: how fast the speed of the tag may change,
                            # m^2/s^3 (white acceleration; ~0.45 m/s change of speed in 1 s)
    KALMAN_V0 = 1.0         # variance of the speed at the start, (m/s)^2 (unknown, walking pace)
    KALMAN_MAX_GAP = 1.0    # s without an accepted point -> the filter starts over at the next one
                            # (the old speed would carry the estimate far away)
    HAMPEL_WINDOW = 7       # distances per anchor the median is taken over (~0.5 s at 15 rounds/s)
    HAMPEL_K = 3.0          # a distance more than K * spread (MAD) from the median is an outlier ...
    HAMPEL_MIN = 0.15       # m ... but at least this far (the spread of a tag standing still is
                            # ~1 cm, normal noise must not count as outlier)
    FIT_ITERATIONS = 10     # max. Gauss-Newton steps in _fit
    TAG_HEIGHT = 1.70       # m, fixed height of the tag above base_link (z, like anchor_positions);
                            # not estimated: with the anchors at one height close together an
                            # estimate is mostly noise (see get_coordinates)
    MAX_RESIDUAL = 0.25     # m, a distance further off than this from the fitted position
                            # (e.g. NLOS: signal through a body or reflected) -> round dropped
    DISTANCE_MIN = -0.5     # m, plausible distances; outside -> measurement dropped (a broken
    DISTANCE_MAX = 30.0     # exchange can give e.g. 2e7 m, see _handle_events)
    GATE_DIST = 1.0         # m, a point further than this from the predicted position ...
    GATE_SPEED = 2.0        # m/s ... plus this times the time since the last point is dropped
                            # (1 m is possible because the velocity model does not lag behind;
                            # an error of a front anchor moves the position by metres)
    GATE_MAX_DROPS = 10     # after this many dropped points in a row the filter starts over

    def __init__(self):
        super().__init__('uwb_node')
        self.declare_parameter('anchor_addresses', [1])
        self.declare_parameter('anchor_positions', [0.0, 0.0, 0.0])
        self.declare_parameter('anchor_offsets', [0.0])
        self.declare_parameter('goal_frame', 'map')
        self.declare_parameter('goal_topic', 'goal_update')
        self.declare_parameter('publish_period', 3.0)
        self.declare_parameter('goal_min_move', 0.3)
        self.declare_parameter('goal_stop_distance', 1.85)
        self.declare_parameter('goal_offset', 1.0)
        self.declare_parameter('start_navigation', True)
        self.declare_parameter('navigation_bt', '')
        self.declare_parameter('filter_frame', 'odom')
        self.declare_parameter('follow_mode', 'navigate')
        self.declare_parameter('tag_pose_topic', 'uwb/tag_pose')
        self.declare_parameter('costmap_topic', '/global_costmap/costmap')
        self.declare_parameter('tag_clearance', 0.8)
        self.declare_parameter('free_time', 1.5)
        self.declare_parameter('stuck_time', 3.0)
        self.declare_parameter('follow_distance', 1.7)
        self.declare_parameter('ranging_priority', 80)
        self.declare_parameter('odom_topic', '/hoverboard_base_controller/odom')
        self._publish_period = float(self.get_parameter('publish_period').value)

        self.uwb_publisher = UwbPublisher(self,
                                          goal_frame=self.get_parameter('goal_frame').value,
                                          goal_topic=self.get_parameter('goal_topic').value,
                                          start_navigation=self.get_parameter('start_navigation').value,
                                          navigation_bt=self.get_parameter('navigation_bt').value,
                                          goal_min_move=float(self.get_parameter('goal_min_move').value),
                                          goal_stop_distance=float(self.get_parameter('goal_stop_distance').value),
                                          goal_offset=float(self.get_parameter('goal_offset').value),
                                          follow_mode=self.get_parameter('follow_mode').value,
                                          filter_frame=self.get_parameter('filter_frame').value,
                                          tag_pose_topic=self.get_parameter('tag_pose_topic').value,
                                          costmap_topic=self.get_parameter('costmap_topic').value,
                                          tag_clearance=float(self.get_parameter('tag_clearance').value),
                                          free_time=float(self.get_parameter('free_time').value),
                                          stuck_time=float(self.get_parameter('stuck_time').value),
                                          follow_distance=float(self.get_parameter('follow_distance').value),
                                          odom_topic=self.get_parameter('odom_topic').value)
        self.tag_z = self.TAG_HEIGHT    # height of the tag above base_link, m (fixed, see get_coordinates)
        self._residual_drops = 0    # rounds dropped by the residual check since the last stats line
        self._history = []          # last HAMPEL_WINDOW distances of each anchor (see hampel)
        self._hampel_fixes = 0      # distances replaced by the Hampel filter since the last stats line
        self._kf_pos = None         # Kalman filter: estimated (x, y) in filter_frame, None = no point yet
        self._kf_vel = (0.0, 0.0)   # estimated speed (vx, vy), m/s
        self._kf_cov = (0.0, 0.0, 0.0)  # covariance (pos-pos, pos-vel, vel-vel), the same for x and y
        self._kf_time = 0.0         # time of the last accepted point, s (time.monotonic)
        self._kf_drops = 0          # outliers dropped in a row (see kalman)
        self._stop = threading.Event()
        self._ranging = None        # RangingProcess, once the parameters are checked
        self._lock = threading.Lock()   # _ranging / _stop between worker and destroy_node
        self._worker = threading.Thread(target=self._run, daemon=True)
        self._worker.start()

    def _run(self):
        anchors = list(self.get_parameter('anchor_addresses').value)
        if not anchors:
            self.get_logger().error('anchor_addresses is empty')
            return
        flat = list(self.get_parameter('anchor_positions').value)
        if len(flat) != 3 * len(anchors):
            self.get_logger().error('anchor_positions needs %d values (x, y, z per anchor), got %d'
                                    % (3 * len(anchors), len(flat)))
            return
        self.positions = [(float(flat[i]), float(flat[i + 1]), float(flat[i + 2]))
                          for i in range(0, len(flat), 3)]
        offsets = [float(o) for o in self.get_parameter('anchor_offsets').value]
        if offsets == [0.0]:                          # default: not calibrated
            offsets = [0.0] * len(anchors)
        if len(offsets) != len(anchors):
            self.get_logger().error('anchor_offsets needs %d values (one per anchor), got %d'
                                    % (len(anchors), len(offsets)))
            return
        self.offsets = offsets
        self.get_logger().info('anchor offsets %s m' % ', '.join('%+.3f' % o for o in offsets))
        with self._lock:
            if self._stop.is_set():
                return                                      # node is shutting down
            try:
                self._ranging = RangingProcess(anchors, int(self.get_parameter('ranging_priority').value))
            except Exception as e:
                self.get_logger().error('could not start the ranging process: %s' % e)
                return
        self.get_logger().info('ranging process started (pid %d)' % self._ranging.pid)
        try:
            self._handle_events(anchors, self._ranging.receive)
        except Exception as e:
            self.get_logger().error('UWB failed: %s' % e)
            self._ranging.stop()        # nobody reads its results any more

    def _handle_events(self, anchors, receive):
        """
        Handle the messages of the ranging process (receive(), see
        ranging_process.py) until it has ended: turn every complete round
        of distances into a filtered position and publish it every
        publish_period, log text messages (e.g. the tag's "Hallo <address>"
        test, see driver/handshake.py), and with every 'stats' message the
        rate of the rounds and the slack of the responses.
        """
        distances = [float('nan')] * len(anchors)
        self._history = [collections.deque(maxlen=self.HAMPEL_WINDOW) for _ in anchors]
        t_publish = time.monotonic()
        rounds = 0                                       # complete rounds since the last stats line
        registered = []
        while True:
            event = receive()                    # sleeps until the process sends something
            if event is None:
                return
            now = time.monotonic()
            kind = event[0]
            # build the debug lines only if they are printed (level can change at runtime)
            debug = self.get_logger().is_enabled_for(LoggingSeverity.DEBUG)
            if kind == 'log':
                # one call per severity: rclpy refuses a second severity at the same line
                _, level, text = event
                if level == 'error':
                    self.get_logger().error(text)
                elif level == 'warning':
                    self.get_logger().warning(text)
                else:
                    self.get_logger().info(text)
            elif kind == 'error':
                self.get_logger().error(event[1])
            elif kind == 'registered':
                _, device, addr, tag_addr = event
                registered.append(addr)
                self.uwb_publisher.publish_anchors(registered)
                self.get_logger().info('anchor 0x%04X: registered at tag 0x%04X' % (addr, tag_addr))
                if len(registered) == len(anchors):
                    self.get_logger().info('ready: anchors %s registered at tag 0x%04X' % (
                        ', '.join('0x%04X' % a for a in registered), tag_addr))
            elif kind == 'text':
                _, device, src, text = event
                self.get_logger().info('anchor 0x%04X (DW3000 %d) got from tag 0x%04X: "%s"' % (
                    anchors[device], device, src, text))
            elif kind == 'stats':
                # slack of the responses: how far POLL_RX_TO_RESP_TX_DLY_UUS could be lowered
                _, period, slack_min, sends, late, delay_us = event
                self.get_logger().info(
                    '%.1f rounds/s, %d distances replaced (hampel), %d rounds dropped (residual),'
                    ' response slack min %s us of %.0f us (%d sends, %d late)' % (
                        rounds / period, self._hampel_fixes, self._residual_drops,
                        '-' if slack_min is None else '%.0f' % slack_min,
                        delay_us, sends, late))
                rounds, self._residual_drops, self._hampel_fixes = 0, 0, 0
            elif kind == 'range':
                _, device, tag_addr, distance, why = event
                if distance is None:
                    self.get_logger().warning('anchor 0x%04X (DW3000 %d): ranging with tag 0x%04X failed: %s'
                                              % (anchors[device], device, tag_addr, why))
                    if device == len(anchors) - 1:                   # round over, incomplete:
                        distances = [float('nan')] * len(anchors)    # do not mix it into the next
                    continue
                if not self.DISTANCE_MIN <= distance <= self.DISTANCE_MAX:
                    # e.g. a wrong timestamp: one bad distance would throw the
                    # position (and the filter) off by kilometres
                    self.get_logger().warning('anchor 0x%04X (DW3000 %d): implausible distance %.3g m, dropped'
                                              % (anchors[device], device, distance),
                                              throttle_duration_sec=1.0)
                    if device == len(anchors) - 1:                   # round over, incomplete
                        distances = [float('nan')] * len(anchors)
                    continue
                # debug only (about 30 lines/s): --ros-args --log-level uwb_node:=debug
                # raw value, before anchor_offsets (for calibrating them)
                if debug:
                    self.get_logger().debug('anchor 0x%04X (DW3000 %d): distance to tag 0x%04X: %.2f m'
                                            % (anchors[device], device, tag_addr, distance))
                distances[device] = self.hampel(device, distance + self.offsets[device])
                if device != len(anchors) - 1:
                    continue                                         # round not over yet
                # last anchor: the round is over. Always start a new one after it,
                # also if an anchor failed: its old distance must not end up in
                # the next round (mixed rounds = position of no real moment).
                complete = not any(math.isnan(d) for d in distances)
                round_distances, distances = distances, [float('nan')] * len(anchors)
                if complete:
                    pos = self.get_coordinates(round_distances)
                    if pos is None and debug:
                        self.get_logger().debug('round dropped (residual / no solution), distances %s m'
                                                % ', '.join('%.2f' % d for d in round_distances))
                    # into the fixed frame now, with the pose of the vehicle at this moment
                    fixed = self.uwb_publisher.to_filter_frame(pos) if pos is not None else None
                    if fixed is not None:
                        tag, vehicle = fixed
                        rounds += 1
                        goal = self.kalman(tag, now)                 # filter every round ...
                        # debug only (one line per round): where the node sees the tag
                        if debug:
                            self.get_logger().debug(
                                'tag base_link (%.2f, %.2f) = %.2f m at %+.0f deg | %s: tag (%.2f, %.2f),'
                                ' filtered (%.2f, %.2f), rover (%.2f, %.2f) | distances %s m' % (
                                    pos[0], pos[1], math.hypot(pos[0], pos[1]),
                                    math.degrees(math.atan2(pos[1], pos[0])),
                                    self.uwb_publisher.filter_frame, tag[0], tag[1], goal[0], goal[1],
                                    vehicle[0], vehicle[1], ', '.join('%.2f' % d for d in round_distances)))
                        # ... Following Server + switching every round (uwb/tag_pose) ...
                        self.uwb_publisher.update(goal, vehicle)
                        # ... goal for NavigateToPose every publish_period
                        if now - t_publish >= self._publish_period:
                            self.uwb_publisher.publish_goal(goal, vehicle)
                            t_publish = now

    def destroy_node(self):
        with self._lock:
            self._stop.set()
            ranging = self._ranging
        self.uwb_publisher.cancel_navigation()      # rover stops when the node ends
        if ranging is not None:
            ranging.stop()          # transceivers off; the worker gets EOF and ends
        self._worker.join(timeout=2.0)
        super().destroy_node()

    def hampel(self, device, distance):
        """
        Hampel filter over the last HAMPEL_WINDOW distances of one anchor ->
        the distance, or the median of the window if it is an outlier.

        A distance further than HAMPEL_K * spread (MAD, scaled to a standard
        deviation) and at least HAMPEL_MIN from the median is replaced by
        the median: a single jump of one anchor (reflection, signal blocked
        for a moment) never reaches the trilateration, at whichever anchor
        (the residual check in _fit misses errors of the front anchors
        below ~1 m). Normal values pass unchanged, without delay. The raw
        value goes into the window either way: if the distance really
        changed (or stays wrong for longer, e.g. a body in between for
        more than half the window), the median follows after a few rounds.
        """
        window = self._history[device]
        window.append(distance)
        if len(window) < 3:
            return distance                      # not enough values yet
        ordered = sorted(window)
        median = ordered[len(ordered) // 2]
        mad = sorted(abs(v - median) for v in window)[len(window) // 2]
        if abs(distance - median) > max(self.HAMPEL_K * 1.4826 * mad, self.HAMPEL_MIN):
            self._hampel_fixes += 1
            return median
        return distance

    def get_coordinates(self, distances):
        """
        distances: [d, ...] in m (3D, from the anchor to the tag, offsets
        already added) -> (x, y) of the tag relative to the vehicle, or None
        (no unique solution, or a distance does not fit, see _fit)

        The anchors are at (x, y, z) (anchor_positions); the tag at the fixed
        height tag_z = TAG_HEIGHT above base_link (not estimated). So the z of
        the anchors must be their real height above base_link: the height
        difference goes into every distance. If the tag is in fact dz higher
        or lower than TAG_HEIGHT, it appears about H*dz / r too near / far
        (H = height difference tag - anchors, r = horizontal distance), e.g.
        H = 1.2 m, dz = 0.2 m: 12 cm at 2 m, 6 cm at 4 m.

        1. _trilaterate: linear start value. With 3 anchors it fits every
           distance exactly, also wrong ones: an error of a few cm in one
           distance moves it by up to a metre with the anchors this close.
        2. _fit: least squares over all distances: 3 distances for 2
           unknowns, errors are spread over all of them instead; a distance
           that still does not fit drops the round.

        The height is not estimated: with the anchors at the same height
        close together an estimate is only what is left over of all distance
        errors (a few cm of offset give anything from 0 to 1 m).
        """
        pos = self._trilaterate(distances)
        if pos is None:
            return None
        return self._fit(pos, distances)

    def _fit(self, start, distances):
        """
        Gauss-Newton: (x, y) that best fits all distances with the tag at
        height tag_z, starting at start -> (x, y), or None if afterwards one
        distance is more than MAX_RESIDUAL off (NLOS: the signal went through
        a body or was reflected, it is too long; the whole round is dropped,
        the fit would only spread the error over x, y).
        """
        x, y = start
        for _ in range(self.FIT_ITERATIONS):
            a11 = a12 = a22 = b1 = b2 = 0.0
            for (xi, yi, zi), d in zip(self.positions, distances):
                rho = math.sqrt((x - xi) ** 2 + (y - yi) ** 2 + (self.tag_z - zi) ** 2)
                if rho < 1e-6:
                    return start
                jx, jy = (x - xi) / rho, (y - yi) / rho  # derivative of rho
                r = d - rho                              # residual
                a11 += jx * jx; a12 += jx * jy; a22 += jy * jy
                b1 += jx * r;   b2 += jy * r
            det = a11 * a22 - a12 * a12
            if abs(det) < 1e-9:
                return start
            dx, dy = (a22 * b1 - a12 * b2) / det, (a11 * b2 - a12 * b1) / det
            x, y = x + dx, y + dy
            if dx * dx + dy * dy < 1e-8:                 # converged (step < 0.1 mm)
                break
        residual = max(abs(d - math.sqrt((x - xi) ** 2 + (y - yi) ** 2 + (self.tag_z - zi) ** 2))
                       for (xi, yi, zi), d in zip(self.positions, distances))
        if residual > self.MAX_RESIDUAL:
            self._residual_drops += 1
            return None
        return x, y

    def _trilaterate(self, distances):
        """distances: [d, ...] in m -> (x, y) or None, tag at height tag_z"""
        (x0, y0, z0), d0 = self.positions[0], distances[0]
        a11 = a12 = a22 = b1 = b2 = 0.0
        for (xi, yi, zi), di in zip(self.positions[1:], distances[1:]):
            ax, ay = 2 * (xi - x0), 2 * (yi - y0)
            b = (d0**2 - di**2 + xi**2 - x0**2 + yi**2 - y0**2
                 + (self.tag_z - zi) ** 2 - (self.tag_z - z0) ** 2)   # 0 with all anchors at one height
            a11 += ax * ax; a12 += ax * ay; a22 += ay * ay
            b1 += ax * b;   b2 += ay * b
        det = a11 * a22 - a12 * a12
        if abs(det) < 1e-9:          # anchors on one line -> no unique solution
            return None
        return ((a22 * b1 - a12 * b2) / det,
                (a11 * b2 - a12 * b1) / det)

    def kalman(self, point, t):
        """
        Kalman filter over the positions in the fixed frame, runs on with
        every new point (a goal can go out after every round).
        Model: the tag moves on with its speed (constant velocity), the
        speed may change a little (process noise KALMAN_Q). Each point is a
        measurement of the position with noise KALMAN_R. x and y are
        filtered separately; with the same R and Q they share one covariance.
        Following a walking person it does not lag behind like a filter
        without speed, and still smooths as much when the person stands.

        A point too far from the predicted position (GATE_DIST + GATE_SPEED *
        time since the last point) is an outlier and dropped; after
        GATE_MAX_DROPS in a row, or KALMAN_MAX_GAP s without an accepted
        point, the filter starts over at the new point.

        point: (x, y) just measured, t: its time in s -> filtered (x, y)
        """
        dt = max(t - self._kf_time, 0.0)
        if self._kf_pos is not None and dt > self.KALMAN_MAX_GAP:
            self._kf_pos = None                   # too old: start over
        if self._kf_pos is not None:
            pred = (self._kf_pos[0] + self._kf_vel[0] * dt, self._kf_pos[1] + self._kf_vel[1] * dt)
            jump = math.hypot(point[0] - pred[0], point[1] - pred[1])
            if jump > self.GATE_DIST + self.GATE_SPEED * dt:
                self._kf_drops += 1
                if self._kf_drops < self.GATE_MAX_DROPS:
                    return self._kf_pos   # outlier: keep the estimate, time of the last good point
                self._kf_pos = None       # too many in a row: start over
        self._kf_drops = 0
        if self._kf_pos is None:          # start at the first measurement, speed unknown
            self._kf_pos, self._kf_vel = point, (0.0, 0.0)
            self._kf_cov = (self.KALMAN_R, 0.0, self.KALMAN_V0)
        else:
            # predict: position moves with the speed, uncertainty grows
            p00, p01, p11 = self._kf_cov
            q = self.KALMAN_Q
            p00 += 2 * dt * p01 + dt * dt * p11 + q * dt ** 3 / 3
            p01 += dt * p11 + q * dt * dt / 2
            p11 += q * dt
            # update with the measured position
            k0 = p00 / (p00 + self.KALMAN_R)      # gain of the position
            k1 = p01 / (p00 + self.KALMAN_R)      # gain of the speed
            inno = (point[0] - pred[0], point[1] - pred[1])
            self._kf_pos = (pred[0] + k0 * inno[0], pred[1] + k0 * inno[1])
            self._kf_vel = (self._kf_vel[0] + k1 * inno[0], self._kf_vel[1] + k1 * inno[1])
            self._kf_cov = ((1 - k0) * p00, (1 - k0) * p01, p11 - k1 * p01)
        self._kf_time = t
        return self._kf_pos


def main(args=None):
    rclpy.init(args=args)

    uwb_node = UwbNode()

    try:
        rclpy.spin(uwb_node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        uwb_node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
