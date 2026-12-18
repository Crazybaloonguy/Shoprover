#!/usr/bin/env python3
"""
Shoprover Demo: ROS 2 node + small web server (REST).

The node subscribes to the rover's topics (map, LiDAR, TF, Nav2 paths, UWB
tag, navigation status), transforms everything into the fixed frame (map) and
serves it as JSON. The browser (static/) polls /api/state and draws it.

REST:
  GET /api/state        snapshot (JSON), refreshed every STATE_PERIOD seconds
  GET /api/map.png      occupancy map as PNG (top row = largest y)
  GET /api/costmap.png  global costmap as transparent PNG
  GET /api/health       "ok"
  GET /                 web page (3D), /2d/ the older 2D page

Control (POST, JSON body; off with CONTROL=0):
  /api/mode         {"mode": "idle|manual|loop|uwb", "follow_mode"?: "navigate|following|hybrid"}
                    -> rover/set_mode (controller_package mode_manager)
  /api/cmd_vel      {"vx": m/s, "wz": rad/s}  manual driving, only in the mode manual;
                    sent again every 0.1 s, zero after CMD_TIMEOUT without a new command
  /api/stop         stop everything: mode idle, zero velocity, all Nav2 goals canceled
  /api/checkpoints  {"points": [{"name", "x", "y", "yaw"?, "wait"?}], "wait"?}
                    -> loop/set_checkpoints (loop_node saves them)
  /api/loop         {"command": "start|stop|restart"} -> loop/command
  /api/goal         {"x", "y", "yaw"}  -> goal_pose (Nav2 drives there once)
  /api/initialpose  {"x", "y", "yaw"}  -> initialpose (AMCL, like "2D Pose Estimate")

All settings come from environment variables (see README.md).
"""

import json
import math
import os
import struct
import threading
import time
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
import tf2_ros

from action_msgs.msg import GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseArray, PoseStamped, PoseWithCovarianceStamped, Twist, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from nav_msgs.msg import Path as PathMsg
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def env(name, default):
    return os.environ.get(name, default)


FIXED_FRAME = env('FIXED_FRAME', 'map')
ODOM_FRAME = env('ODOM_FRAME', 'odom')
BASE_FRAME = env('BASE_FRAME', 'base_link')
TOPICS = {
    'map': env('TOPIC_MAP', '/map'),
    'costmap': env('TOPIC_COSTMAP', '/global_costmap/costmap'),
    'scan': env('TOPIC_SCAN', '/scan'),
    'odom': env('TOPIC_ODOM', '/hoverboard_base_controller/odom'),
    'plan': env('TOPIC_PLAN', '/plan'),
    'local_plan': env('TOPIC_LOCAL_PLAN', '/local_plan'),
    # Regulated Pure Pursuit publishes its pruned plan here instead of /local_plan
    'local_plan_alt': env('TOPIC_LOCAL_PLAN_ALT', '/received_global_plan'),
    'goal': env('TOPIC_GOAL', '/goal_update'),
    'goal_pose': env('TOPIC_GOAL_POSE', '/goal_pose'),
    'tag': env('TOPIC_TAG', '/uwb/tag_pose'),
    'uwb_status': env('TOPIC_UWB_STATUS', '/uwb/status'),
    'nav_status': env('TOPIC_NAV_STATUS', '/navigate_to_pose/_action/status'),
    'follow_status': env('TOPIC_FOLLOW_STATUS', '/follow_object/_action/status'),
    'loop_points': env('TOPIC_LOOP_POINTS', '/loop/checkpoints'),
    'loop_current': env('TOPIC_LOOP_CURRENT', '/loop/current'),
    'loop_status': env('TOPIC_LOOP_STATUS', '/loop/status'),
    'loop_json': env('TOPIC_LOOP_JSON', '/loop/checkpoints_json'),
    'rover_mode': env('TOPIC_MODE', '/rover/mode'),
    # control (out)
    'set_mode': env('TOPIC_SET_MODE', '/rover/set_mode'),
    'cmd_vel': env('TOPIC_CMD_VEL', '/cmd_vel_nav'),
    'loop_set': env('TOPIC_LOOP_SET', '/loop/set_checkpoints'),
    'loop_cmd': env('TOPIC_LOOP_CMD', '/loop/command'),
    'goal_out': env('TOPIC_GOAL_OUT', '/goal_pose'),
    'initialpose': env('TOPIC_INITIALPOSE', '/initialpose'),
    # settings (config_server on the rover)
    'config_params': env('TOPIC_CONFIG_PARAMS', '/config/params'),
    'config_files': env('TOPIC_CONFIG_FILES', '/config/files'),
    'config_result': env('TOPIC_CONFIG_RESULT', '/config/result'),
    'config_set': env('TOPIC_CONFIG_SET', '/config/set'),
    'config_write': env('TOPIC_CONFIG_WRITE', '/config/write'),
}
CANCEL_ACTIONS = [a for a in env('CANCEL_ACTIONS', 'navigate_to_pose,follow_object').split(',') if a]
FOOTPRINT = [float(v) for v in env('FOOTPRINT', '1.02x0.62').lower().split('x')]  # length x width (m)
STATE_PERIOD = float(env('STATE_PERIOD', '0.2'))
COSTMAP_PERIOD = float(env('COSTMAP_PERIOD', '1.0'))
MAX_SCAN_POINTS = int(env('MAX_SCAN_POINTS', '360'))
MAX_PATH_POINTS = int(env('MAX_PATH_POINTS', '300'))
WEB_PORT = int(env('WEB_PORT', '8080'))
MODE = 'Simulation' if env('SIM', '0') == '1' else 'Live'
CONTROL = env('CONTROL', '1') == '1'
CMD_VEL_STAMPED = env('CMD_VEL_STAMPED', '1') == '1'    # Nav2 with enable_stamped_cmd_vel: true
MAX_VX = float(env('MAX_VX', '0.5'))                    # m/s, limit for manual driving
MAX_WZ = float(env('MAX_WZ', '1.0'))                    # rad/s
CMD_TIMEOUT = float(env('CMD_TIMEOUT', '0.5'))          # s without a command from the page -> stop
STATIC_DIR = Path(__file__).resolve().parent / 'static'

GOAL_STATUS = {0: 'unbekannt', 1: 'angenommen', 2: 'aktiv', 3: 'bricht ab',
               4: 'erreicht', 5: 'abgebrochen', 6: 'fehlgeschlagen'}

LATCHED = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                     reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
# best effort + volatile matches every publisher (reliable or not, latched or not)
STREAM = QoSProfile(depth=5, history=HistoryPolicy.KEEP_LAST,
                    reliability=ReliabilityPolicy.BEST_EFFORT,
                    durability=DurabilityPolicy.VOLATILE)


# --------------------------------------------------------------------- helpers
def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def apply(tf, x, y):
    """tf = (tx, ty, yaw): transform a 2D point."""
    tx, ty, a = tf
    c, s = math.cos(a), math.sin(a)
    return tx + c * x - s * y, ty + s * x + c * y


def png(width, height, rows, color_type):
    """Minimal PNG encoder. rows: list of bytes (top row first). color_type 0 = gray, 6 = RGBA."""
    def chunk(kind, data):
        return (struct.pack('>I', len(data)) + kind + data
                + struct.pack('>I', zlib.crc32(kind + data) & 0xFFFFFFFF))
    raw = b''.join(b'\x00' + r for r in rows)
    header = struct.pack('>IIBBBBB', width, height, 8, color_type, 0, 0, 0)
    return (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', header)
            + chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b''))


def signed(i):
    return i if i < 128 else i - 256


# occupancy (-1, 0..100) -> gray: unknown 205, free 254, occupied 0
MAP_GRAY = bytes(205 if not 0 <= signed(i) <= 100 else 254 - round(signed(i) * 254 / 100)
                 for i in range(256))


def _cost_rgba(v):
    if v <= 0 or v > 100:
        return (0, 0, 0, 0)
    if v == 100:
        return (230, 40, 40, 190)      # lethal
    if v == 99:
        return (255, 140, 0, 150)      # inscribed
    return (150, 70, 210, int(30 + v * 1.1))  # inflation


COST_TABLES = [bytes(_cost_rgba(signed(i))[c] for i in range(256)) for c in range(4)]


def grid_rows(msg):
    w, h = msg.info.width, msg.info.height
    data = bytes(bytearray(v & 0xFF for v in msg.data)) if not hasattr(msg.data, 'tobytes') \
        else msg.data.tobytes()
    return w, h, data


def grid_meta(msg, version):
    o = msg.info.origin
    return {'version': version, 'width': msg.info.width, 'height': msg.info.height,
            'resolution': msg.info.resolution, 'frame': msg.header.frame_id or FIXED_FRAME,
            'origin': [o.position.x, o.position.y, yaw_of(o.orientation)]}


def downsample(points, limit):
    if len(points) <= limit:
        return points
    step = len(points) / limit
    return [points[int(i * step)] for i in range(limit)] + [points[-1]]


# ------------------------------------------------------------------------ node
class WebBridge(Node):

    def __init__(self):
        super().__init__('shoprover_web_demo')
        self.lock = threading.Lock()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.msgs = {}        # key -> latest message
        self.stamps = {}      # key -> time.monotonic() of reception
        self.map_png = None
        self.map_meta = None
        self.costmap_png = None
        self.costmap_meta = None
        self._costmap_last = 0.0
        self._versions = {'map': 0, 'costmap': 0}
        self.trail = []       # robot positions in the fixed frame
        self.state_json = b'{}'
        self.config_waiting = {}     # request id -> [threading.Event, result]
        self.config_seq = 0

        self.create_subscription(OccupancyGrid, TOPICS['map'], self.on_map, LATCHED)
        self.create_subscription(OccupancyGrid, TOPICS['costmap'], self.on_costmap, LATCHED)
        self.create_subscription(LaserScan, TOPICS['scan'], self.store('scan'), STREAM)
        self.create_subscription(Odometry, TOPICS['odom'], self.store('odom'), STREAM)
        self.create_subscription(PathMsg, TOPICS['plan'], self.store('plan'), STREAM)
        self.create_subscription(PathMsg, TOPICS['local_plan'], self.store('local_plan'), STREAM)
        self.create_subscription(PathMsg, TOPICS['local_plan_alt'], self.store('local_plan'), STREAM)
        self.create_subscription(PoseStamped, TOPICS['goal'], self.store('goal'), STREAM)
        self.create_subscription(PoseStamped, TOPICS['goal_pose'], self.store('goal'), STREAM)
        self.create_subscription(PoseStamped, TOPICS['tag'], self.store('tag'), STREAM)
        self.create_subscription(String, TOPICS['uwb_status'], self.store('uwb_status'), LATCHED)
        self.create_subscription(GoalStatusArray, TOPICS['nav_status'], self.store('nav_status'), STREAM)
        self.create_subscription(GoalStatusArray, TOPICS['follow_status'],
                                 self.store('follow_status'), STREAM)
        self.create_subscription(PoseArray, TOPICS['loop_points'], self.store('loop_points'), LATCHED)
        self.create_subscription(PoseStamped, TOPICS['loop_current'], self.store('loop_current'), LATCHED)
        self.create_subscription(String, TOPICS['loop_status'], self.store('loop_status'), LATCHED)
        self.create_subscription(String, TOPICS['loop_json'], self.store('loop_json'), LATCHED)
        self.create_subscription(String, TOPICS['rover_mode'], self.store('rover_mode'), LATCHED)
        self.create_subscription(String, TOPICS['config_params'], self.store('config_params'), LATCHED)
        self.create_subscription(String, TOPICS['config_files'], self.store('config_files'), LATCHED)
        self.create_subscription(String, TOPICS['config_result'], self.on_config_result, 10)

        # control
        self.pub_mode = self.create_publisher(String, TOPICS['set_mode'], 10)
        self.pub_cmd = self.create_publisher(TwistStamped if CMD_VEL_STAMPED else Twist,
                                             TOPICS['cmd_vel'], 10)
        self.pub_loop_set = self.create_publisher(String, TOPICS['loop_set'], 10)
        self.pub_loop_cmd = self.create_publisher(String, TOPICS['loop_cmd'], 10)
        self.pub_goal = self.create_publisher(PoseStamped, TOPICS['goal_out'], 10)
        self.pub_initialpose = self.create_publisher(PoseWithCovarianceStamped,
                                                     TOPICS['initialpose'], 10)
        self.pub_config_set = self.create_publisher(String, TOPICS['config_set'], 10)
        self.pub_config_write = self.create_publisher(String, TOPICS['config_write'], 10)
        self.cancel_clients = [self.create_client(CancelGoal, f'/{a.strip("/")}/_action/cancel_goal')
                               for a in CANCEL_ACTIONS]
        self.cmd = None             # (vx, wz) from the page
        self.cmd_time = 0.0
        self.create_timer(0.1, self.send_cmd_vel)

        self.create_timer(STATE_PERIOD, self.build_state)
        self.get_logger().info(f'mode {MODE}, fixed frame {FIXED_FRAME}, topics {TOPICS}')

    # --- callbacks
    def store(self, key):
        def callback(msg):
            self.msgs[key] = msg
            self.stamps[key] = time.monotonic()
        return callback

    def on_config_result(self, msg):
        try:
            result = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            waiting = self.config_waiting.get(result.get('id'))
        if waiting:
            waiting[1] = result
            waiting[0].set()

    def config_request(self, publisher, data, timeout=4.0):
        """Sends a request to the config_server and waits for its answer (HTTP thread)."""
        if 'config_params' not in self.msgs:
            return 503, {'ok': False, 'message': 'config_server auf dem Rover nicht erreichbar'}
        with self.lock:
            self.config_seq += 1
            rid = f'web-{os.getpid()}-{self.config_seq}'
            waiting = self.config_waiting[rid] = [threading.Event(), None]
        publisher.publish(String(data=json.dumps({**data, 'id': rid})))
        waiting[0].wait(timeout)
        with self.lock:
            self.config_waiting.pop(rid, None)
        result = waiting[1] or {'ok': False, 'message': 'keine Antwort vom config_server'}
        return (200 if result.get('ok') else 400), result

    def config_json(self, key):
        msg = self.msgs.get(key)
        return msg.data.encode() if msg is not None else b'null'

    def on_map(self, msg):
        w, h, data = grid_rows(msg)
        gray = data.translate(MAP_GRAY)
        rows = [gray[r * w:(r + 1) * w] for r in range(h - 1, -1, -1)]
        self._versions['map'] += 1
        image = png(w, h, rows, 0)
        with self.lock:
            self.map_png, self.map_meta = image, grid_meta(msg, self._versions['map'])
        self.stamps['map'] = time.monotonic()
        self.get_logger().info(f'map {w}x{h} @ {msg.info.resolution} m')

    def on_costmap(self, msg):
        self.stamps['costmap'] = time.monotonic()
        if time.monotonic() - self._costmap_last < COSTMAP_PERIOD:
            return
        self._costmap_last = time.monotonic()
        w, h, data = grid_rows(msg)
        rgba = bytearray(w * h * 4)
        for c in range(4):
            rgba[c::4] = data.translate(COST_TABLES[c])
        rgba = bytes(rgba)
        rows = [rgba[r * w * 4:(r + 1) * w * 4] for r in range(h - 1, -1, -1)]
        self._versions['costmap'] += 1
        image = png(w, h, rows, 6)
        with self.lock:
            self.costmap_png, self.costmap_meta = image, grid_meta(msg, self._versions['costmap'])

    # --- control
    def rover_mode(self):
        msg = self.msgs.get('rover_mode')
        if msg is None:
            return None
        try:
            return json.loads(msg.data)
        except ValueError:
            return {'mode': msg.data}

    def manual_allowed(self):
        mode = self.rover_mode()
        return mode is None or mode.get('mode') == 'manual'   # no mode_manager: allowed

    def twist(self, vx, wz):
        if CMD_VEL_STAMPED:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = BASE_FRAME
            t = msg.twist
        else:
            msg = t = Twist()
        t.linear.x, t.angular.z = float(vx), float(wz)
        return msg

    def set_cmd(self, vx, wz):
        vx = max(-MAX_VX, min(MAX_VX, float(vx)))
        wz = max(-MAX_WZ, min(MAX_WZ, float(wz)))
        with self.lock:
            self.cmd, self.cmd_time = (vx, wz), time.monotonic()

    def send_cmd_vel(self):
        with self.lock:
            cmd, age = self.cmd, time.monotonic() - self.cmd_time
            if cmd is not None and (age > CMD_TIMEOUT or not self.manual_allowed()):
                self.cmd, cmd = None, (0.0, 0.0)          # one zero, then silence
        if cmd is not None:
            self.pub_cmd.publish(self.twist(*cmd))

    def cancel_goals(self):
        for client in self.cancel_clients:
            if client.service_is_ready():
                client.call_async(CancelGoal.Request())   # empty goal id + stamp 0 = all goals

    def pose_stamped(self, x, y, yaw):
        ps = PoseStamped()
        ps.header.frame_id = FIXED_FRAME
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = float(x), float(y)
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        return ps

    def command(self, path, body):
        """Handles a POST from the page. Returns (http code, message)."""
        if path == '/api/mode':
            mode = str(body.get('mode', ''))
            if mode not in ('idle', 'manual', 'loop', 'uwb'):
                return 400, 'mode: idle, manual, loop or uwb'
            follow = body.get('follow_mode')
            if follow:
                mode += ':' + str(follow)
            if not mode.startswith('manual'):
                with self.lock:
                    self.cmd = None
            self.pub_mode.publish(String(data=mode))
            return 200, 'ok'
        if path == '/api/cmd_vel':
            if not self.manual_allowed():
                return 409, 'not in the mode manual'
            self.set_cmd(body.get('vx', 0.0), body.get('wz', 0.0))
            return 200, 'ok'
        if path == '/api/stop':
            with self.lock:
                self.cmd = None
            self.pub_cmd.publish(self.twist(0.0, 0.0))
            self.pub_mode.publish(String(data='idle'))
            self.pub_loop_cmd.publish(String(data='stop'))
            self.cancel_goals()
            return 200, 'ok'
        if path == '/api/checkpoints':
            points = []
            for i, p in enumerate(body.get('points') or []):
                entry = {'name': str(p.get('name') or f'P{i + 1}'),
                         'x': round(float(p['x']), 3), 'y': round(float(p['y']), 3)}
                for key in ('yaw', 'wait'):
                    if p.get(key) is not None:
                        entry[key] = float(p[key])
                points.append(entry)
            data = {'points': points}
            if body.get('wait') is not None:
                data['wait'] = float(body['wait'])
            self.pub_loop_set.publish(String(data=json.dumps(data)))
            return 200, 'ok'
        if path == '/api/loop':
            command = str(body.get('command', ''))
            if command not in ('start', 'stop', 'restart'):
                return 400, 'command: start, stop or restart'
            self.pub_loop_cmd.publish(String(data=command))
            return 200, 'ok'
        if path == '/api/config/set':
            data = {'key': str(body['key']), 'value': float(body['value']),
                    'save': bool(body.get('save', True)), 'live': bool(body.get('live', True))}
            return self.config_request(self.pub_config_set, data)
        if path == '/api/config/write':
            if not str(body.get('file', '')).endswith(('.yaml', '.yml')):
                return 400, 'file: *.yaml'
            return self.config_request(self.pub_config_write,
                                       {'file': str(body['file']), 'content': str(body['content'])})
        if path == '/api/goal':
            self.pub_goal.publish(self.pose_stamped(body['x'], body['y'], float(body.get('yaw', 0.0))))
            return 200, 'ok'
        if path == '/api/initialpose':
            msg = PoseWithCovarianceStamped()
            ps = self.pose_stamped(body['x'], body['y'], float(body.get('yaw', 0.0)))
            msg.header, msg.pose.pose = ps.header, ps.pose
            cov = [0.0] * 36
            cov[0] = cov[7] = 0.25            # x, y: 0.5 m
            cov[35] = 0.0685                  # yaw: ~15 deg
            msg.pose.covariance = cov
            self.pub_initialpose.publish(msg)
            self.trail.clear()
            return 200, 'ok'
        return 404, 'unknown command'

    # --- transforms
    def tf2d(self, target, source):
        if not source or source == target:
            return (0.0, 0.0, 0.0)
        try:
            t = self.tf_buffer.lookup_transform(target, source, Time())
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException):
            return None
        tr = t.transform.translation
        return (tr.x, tr.y, yaw_of(t.transform.rotation))

    def age(self, key):
        stamp = self.stamps.get(key)
        return None if stamp is None else round(time.monotonic() - stamp, 2)

    # --- snapshot
    def build_state(self):
        fixed = FIXED_FRAME
        robot_tf = self.tf2d(fixed, BASE_FRAME)
        if robot_tf is None:                         # no localisation yet: fall back to odom
            fallback = self.tf2d(ODOM_FRAME, BASE_FRAME)
            if fallback is not None:
                fixed, robot_tf = ODOM_FRAME, fallback
        cache = {}

        def to_fixed(frame):
            if frame not in cache:
                cache[frame] = self.tf2d(fixed, frame or fixed)
            return cache[frame]

        state = {'t': time.time(), 'mode': MODE, 'frame': fixed,
                 'footprint': {'length': FOOTPRINT[0], 'width': FOOTPRINT[1]}}

        # robot
        robot = None
        if robot_tf is not None:
            robot = {'x': robot_tf[0], 'y': robot_tf[1], 'yaw': robot_tf[2], 'vx': 0.0, 'wz': 0.0}
            odom = self.msgs.get('odom')
            if odom is not None and (self.age('odom') or 99) < 1.0:
                robot['vx'] = odom.twist.twist.linear.x
                robot['wz'] = odom.twist.twist.angular.z
            p = (round(robot_tf[0], 2), round(robot_tf[1], 2))
            if not self.trail or math.dist(self.trail[-1], p) > 0.1:
                self.trail.append(p)
                del self.trail[:-600]
        state['robot'] = robot
        state['trail'] = self.trail

        # laser scan
        scan = self.msgs.get('scan')
        state['scan'] = None
        if scan is not None and (self.age('scan') or 99) < 2.0:
            tf = to_fixed(scan.header.frame_id)
            if tf is not None:
                pts = []
                for i, r in enumerate(scan.ranges):
                    if math.isfinite(r) and scan.range_min <= r <= scan.range_max:
                        a = scan.angle_min + i * scan.angle_increment
                        x, y = apply(tf, r * math.cos(a), r * math.sin(a))
                        pts.append([round(x, 3), round(y, 3)])
                state['scan'] = downsample(pts, MAX_SCAN_POINTS)

        # paths
        for key in ('plan', 'local_plan'):
            path = self.msgs.get(key)
            state[key] = None
            if path is not None and (self.age(key) or 99) < 5.0 and path.poses:
                tf = to_fixed(path.header.frame_id)
                if tf is not None:
                    pts = [list(map(lambda v: round(v, 3), apply(tf, ps.pose.position.x,
                                                                 ps.pose.position.y)))
                           for ps in path.poses]
                    state[key] = downsample(pts, MAX_PATH_POINTS)

        # goal and tag
        for key in ('goal', 'tag'):
            msg = self.msgs.get(key)
            state[key] = None
            if msg is not None and (self.age(key) or 99) < (2.0 if key == 'tag' else 60.0):
                tf = to_fixed(msg.header.frame_id)
                if tf is not None:
                    x, y = apply(tf, msg.pose.position.x, msg.pose.position.y)
                    entry = {'x': x, 'y': y, 'yaw': yaw_of(msg.pose.orientation) + tf[2],
                             'age': self.age(key)}
                    if robot is not None:
                        entry['dist'] = math.hypot(x - robot['x'], y - robot['y'])
                    state[key] = entry

        # loop checkpoints (controller_package loop_node)
        state['loop'] = None
        points = self.msgs.get('loop_points')
        loop_json = self.msgs.get('loop_json')
        status = self.msgs.get('loop_status')
        if loop_json is not None:
            try:
                data = json.loads(loop_json.data)
            except ValueError:
                data = None
            tf = to_fixed(data.get('frame_id', FIXED_FRAME)) if data else None
            if data is not None and tf is not None:
                items = data.get('points') or []
                state['loop'] = {
                    'points': [[round(v, 3) for v in apply(tf, p['x'], p['y'])] for p in items],
                    'items': items, 'frame_id': data.get('frame_id'),
                    'wait': data.get('wait'), 'running': data.get('running'),
                    'current': data.get('index'), 'record': data.get('record'),
                    'status': status.data if status is not None else None}
                points = None                      # done
        if points is not None and points.poses:
            tf = to_fixed(points.header.frame_id)
            if tf is not None:
                pts = [[round(v, 3) for v in apply(tf, p.position.x, p.position.y)]
                       for p in points.poses]
                current = None
                cur = self.msgs.get('loop_current')
                if cur is not None:
                    cx, cy = apply(tf, cur.pose.position.x, cur.pose.position.y)
                    best = min(range(len(pts)), key=lambda i: math.hypot(pts[i][0] - cx, pts[i][1] - cy))
                    current = best if math.hypot(pts[best][0] - cx, pts[best][1] - cy) < 0.05 else None
                state['loop'] = {'points': pts, 'current': current,
                                 'status': status.data if status is not None else None}

        # mode (controller_package mode_manager)
        state['rover_mode'] = self.rover_mode()
        state['control'] = CONTROL
        state['limits'] = {'vx': MAX_VX, 'wz': MAX_WZ}

        # status
        status = self.msgs.get('uwb_status')
        state['uwb_status'] = status.data if status is not None else None
        for key in ('nav_status', 'follow_status'):
            msg = self.msgs.get(key)
            last = msg.status_list[-1].status if msg is not None and msg.status_list else None
            state[key] = GOAL_STATUS.get(last) if last is not None else None

        with self.lock:
            state['map'] = self.map_meta
            state['costmap'] = self.costmap_meta
        state['topics'] = {TOPICS.get(k, k): self.age(k) for k in
                           ('map', 'costmap', 'scan', 'odom', 'plan', 'local_plan',
                            'goal', 'tag', 'uwb_status', 'nav_status', 'rover_mode', 'loop_json',
                            'config_params')}
        state['topics']['TF ' + fixed + ' → ' + BASE_FRAME] = 0.0 if robot_tf is not None else None
        data = json.dumps(state, separators=(',', ':')).encode()
        with self.lock:
            self.state_json = data


# ------------------------------------------------------------------------- web
def make_handler(bridge):
    class Handler(BaseHTTPRequestHandler):
        TYPES = {'.html': 'text/html; charset=utf-8', '.js': 'text/javascript; charset=utf-8',
                 '.css': 'text/css; charset=utf-8', '.svg': 'image/svg+xml', '.png': 'image/png',
                 '.stl': 'model/stl'}

        def send(self, code, body, ctype, cache=False):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'max-age=3600' if cache else 'no-store')
            self.send_header('Access-Control-Allow-Origin', '*')
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split('?', 1)[0]
            with bridge.lock:
                state, map_png, cost_png = bridge.state_json, bridge.map_png, bridge.costmap_png
            if path == '/api/state':
                return self.send(200, state, 'application/json')
            if path in ('/api/config', '/api/config/files'):
                return self.send(200, bridge.config_json('config_params' if path == '/api/config'
                                                         else 'config_files'), 'application/json')
            if path == '/api/health':
                return self.send(200, b'ok', 'text/plain')
            if path in ('/api/map.png', '/api/costmap.png'):
                image = map_png if path == '/api/map.png' else cost_png
                if image is None:
                    return self.send(404, b'no map yet', 'text/plain')
                return self.send(200, image, 'image/png', cache=True)  # URL carries ?v=version
            if path.endswith('/'):
                path += 'index.html'
            file = (STATIC_DIR / path.lstrip('/')).resolve()
            if STATIC_DIR in file.parents and file.is_file():
                return self.send(200, file.read_bytes(),
                                 self.TYPES.get(file.suffix, 'application/octet-stream'))
            return self.send(404, b'not found', 'text/plain')

        def do_POST(self):
            path = self.path.split('?', 1)[0]
            if not CONTROL:
                return self.send(403, b'control is off (CONTROL=0)', 'text/plain')
            try:
                length = int(self.headers.get('Content-Length') or 0)
                if length > 1 << 20:      # YAML files from the editor
                    return self.send(413, b'too large', 'text/plain')
                body = json.loads(self.rfile.read(length) or b'{}')
                if not isinstance(body, dict):
                    raise ValueError('JSON object expected')
                code, text = bridge.command(path, body)
            except (ValueError, KeyError, TypeError) as e:
                code, text = 400, f'bad request: {e}'
            answer = text if isinstance(text, dict) else {'ok': code == 200, 'message': text}
            return self.send(code, json.dumps(answer).encode(), 'application/json')

        def log_message(self, *args):
            pass

    return Handler


def main():
    rclpy.init()
    bridge = WebBridge()
    server = ThreadingHTTPServer(('0.0.0.0', WEB_PORT), make_handler(bridge))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    bridge.get_logger().info(f'web page on http://<host>:{WEB_PORT}')
    try:
        rclpy.spin(bridge)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        server.shutdown()
        bridge.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
