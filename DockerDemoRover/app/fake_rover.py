#!/usr/bin/env python3
"""
Simulated Shoprover for the web demo (no hardware needed).

A person with a UWB tag walks through a small supermarket (shelves, a cart,
another shopper). The rover has the same modes as the real one with
controller_package mode_manager + loop_node, and publishes the same topics:

  /map, /global_costmap/costmap      nav_msgs/OccupancyGrid (latched)
  /scan                              sensor_msgs/LaserScan (ray cast)
  /hoverboard_base_controller/odom   nav_msgs/Odometry
  /tf, /tf_static                    map -> odom -> base_link -> laser
  /plan, /local_plan                 nav_msgs/Path
  /goal_update                       geometry_msgs/PoseStamped (uwb: 1 m before the tag)
  /uwb/tag_pose                      geometry_msgs/PoseStamped (odom, with noise)
  /uwb/status                        std_msgs/String (latched)
  /navigate_to_pose/_action/status   action_msgs/GoalStatusArray
  /rover/mode                        std_msgs/String JSON (latched), like mode_manager
  /loop/checkpoints, /loop/checkpoints_json, /loop/current, /loop/status   like loop_node

and listens on:

  /rover/set_mode        idle | manual | loop | uwb[:follow_mode]
  /cmd_vel_nav           geometry_msgs/TwistStamped (mode manual)
  /loop/command          start | stop | restart
  /loop/set_checkpoints  JSON list of checkpoints
  /goal_pose             drive there once (like Nav2's goal_pose)
  /initialpose           put the rover there

Instead of Nav2 a small A* on a 0.1 m grid plans the way and a pure pursuit
follows it, with the same speed limits as the real configuration.
"""

import array
import heapq
import json
import math
import os
import random
from collections import deque

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
import tf2_ros

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import Pose, PoseArray, PoseStamped, PoseWithCovarianceStamped
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from nav_msgs.msg import Path as PathMsg
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

RES = 0.05
ORIGIN = (-2.0, -2.0)
SIZE = (22.0, 15.0)                                  # m
INTERIOR = (-1.0, -0.5, 19.5, 12.0)                   # xmin, ymin, xmax, ymax
WALL = 0.15
SHELVES = [(3.0, 2.4, 15.0, 3.1), (3.0, 5.5, 15.0, 6.2), (3.0, 8.6, 15.0, 9.3),
           (17.8, 2.0, 19.5, 9.0)]                    # rectangles x0, y0, x1, y1
ROUTE = [(0.0, 1.0), (17.0, 1.0), (17.0, 4.3), (0.0, 4.3), (0.0, 7.4),
         (17.0, 7.4), (17.0, 10.6), (0.0, 10.6)]      # closed loop through the aisles
PAUSES = {2: 4.0, 4: 3.0, 6: 4.0}                     # waypoint index -> seconds standing
DYNAMIC = [(10.0, 11.55, 0.30), (6.0, 5.0, 0.20)]     # cart, other shopper: x, y, radius
CHECKPOINTS = [('Eingang', 0.5, 1.0), ('Obst', 16.5, 1.2), ('Kühlregal', 16.5, 7.4),
               ('Kasse', 1.0, 10.6)]                  # default loop of the simulation
PERSON_SPEED = 0.45
FOLLOW_DISTANCE = 1.6                                 # m to the person (like follow_tag.xml)
GOAL_OFFSET = 1.0
STOP_DISTANCE = 1.85
MAX_SPEED = 0.5
MAX_TURN = 0.8
ACCEL, DECEL, TURN_ACCEL = 0.5, 0.8, 1.2
LASER = (0.35, 0.0)                                   # laser position in base_link
LASER_RANGE = 10.0
INSCRIBED = 0.33
INFLATION = 0.7                                       # global costmap (planner)
LOCAL_INFLATION = 0.7
COST_SCALING = 4.0
GOAL_TOLERANCE = 0.25
SPEED_PARAM = ('FollowPath.desired_linear_vel', 'FollowPath.rotate_to_heading_angular_vel')
CONTROLLER = 'Regulated Pure Pursuit'
# Limits above are overwritten from the Nav2 file of the rover (load_nav2)
SIM_NAV2 = os.environ.get('SIM_NAV2', '/shoprover/config/nav2_mppi.yaml')
BODY = [(x, y) for x in (-0.5, 0.0, 0.5) for y in (-0.31, 0.31)] + [(0.5, 0.0), (-0.5, 0.0)]
CMD_TIMEOUT = 0.5
LEAVE_CELLS = 5                                       # planner cells (0.5 m) to get off a wall
BACKUP_SPEED, BACKUP_TIME = 0.1, 2.5                  # stuck turning next to a wall: escape

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)

# Recorded map instead of the built-in supermarket (map_server format: .yaml + .pgm).
# SIM_MAP=semcon means /shoprover/map/semcon.yaml (docker-compose.sim.yml mounts ../map there).
MAP_DIR = '/shoprover/map'
SIM_CHECKPOINTS = os.environ.get('SIM_CHECKPOINTS', '/shoprover/config/loop_points.yaml')
AUTO_CHECKPOINTS = 4                                  # when the checkpoint file has none
CHECKPOINT_PAUSE = 3.0                                # s the person stands at a checkpoint
PERSON_LEAD = 2.5                                     # m the person starts ahead of the rover
MAP = None                                            # load_map() result, set by main()


def load_nav2(path):
    """Take the limits of the simulated rover from the rover's Nav2 file."""
    global MAX_SPEED, MAX_TURN, ACCEL, DECEL, TURN_ACCEL, INSCRIBED, INFLATION
    global LOCAL_INFLATION, COST_SCALING, GOAL_TOLERANCE, SPEED_PARAM, CONTROLLER
    import yaml
    with open(path) as f:
        d = yaml.safe_load(f)
    ctrl = d['controller_server']['ros__parameters']
    fp = ctrl['FollowPath']
    if 'mppi' in str(fp.get('plugin', '')).lower():
        CONTROLLER = 'MPPI'
        SPEED_PARAM = ('FollowPath.vx_max', 'FollowPath.wz_max')
        MAX_SPEED = float(fp.get('vx_max', MAX_SPEED))
        MAX_TURN = float(fp.get('wz_max', MAX_TURN))
        ACCEL = float(fp.get('ax_max', ACCEL))
        DECEL = abs(float(fp.get('ax_min', -DECEL)))
        TURN_ACCEL = float(fp.get('az_max', TURN_ACCEL))
    else:
        MAX_SPEED = float(fp.get('desired_linear_vel', MAX_SPEED))
        MAX_TURN = float(fp.get('rotate_to_heading_angular_vel', MAX_TURN))
    smoother = d.get('velocity_smoother', {}).get('ros__parameters', {})
    if smoother.get('max_velocity'):
        MAX_TURN = min(MAX_TURN, float(smoother['max_velocity'][2]))
    GOAL_TOLERANCE = float(ctrl.get('general_goal_checker', {}).get('xy_goal_tolerance',
                                                                       GOAL_TOLERANCE))
    glob = d['global_costmap']['global_costmap']['ros__parameters']
    infl = glob.get('inflation_layer', {})
    INFLATION = float(infl.get('inflation_radius', INFLATION))
    COST_SCALING = float(infl.get('cost_scaling_factor', COST_SCALING))
    LOCAL_INFLATION = float(d['local_costmap']['local_costmap']['ros__parameters']
                            .get('inflation_layer', {}).get('inflation_radius', LOCAL_INFLATION))
    try:                                              # half width of the footprint + padding
        fpts = yaml.safe_load(glob['footprint'])
        INSCRIBED = min(max(abs(p[1]) for p in fpts), max(abs(p[0]) for p in fpts)) \
            + float(glob.get('footprint_padding', 0.0))
    except (KeyError, TypeError, ValueError):
        pass


def map_path(name):
    name = name.strip()
    if not name:
        return None
    if '/' not in name:
        name = os.path.join(MAP_DIR, name)
    if not os.path.splitext(name)[1]:
        name += '.yaml'
    return name


def read_pgm(path):
    """PGM (P5 binary or P2 text) -> width, height, maxval, pixels (top row first)."""
    with open(path, 'rb') as f:
        raw = f.read()
    magic = raw[:2]
    if magic not in (b'P5', b'P2'):
        raise ValueError(f'{path}: no PGM file (P5/P2)')
    tokens, pos = [], 2
    while len(tokens) < 3:
        while raw[pos:pos + 1].isspace():
            pos += 1
        if raw[pos:pos + 1] == b'#':
            pos = raw.index(b'\n', pos) + 1
            continue
        start = pos
        while not raw[pos:pos + 1].isspace():
            pos += 1
        tokens.append(int(raw[start:pos]))
    w, h, maxval = tokens
    if magic == b'P5':
        if maxval > 255:
            raise ValueError(f'{path}: 16-bit PGM is not supported')
        pixels = raw[pos + 1:pos + 1 + w * h]
    else:
        pixels = [int(v) for v in raw[pos:].split()][:w * h]
    if len(pixels) < w * h:
        raise ValueError(f'{path}: image data too short')
    return w, h, maxval, pixels


def load_map(path):
    """map_server .yaml + image -> (resolution, origin, width, height, OccupancyGrid data)."""
    import yaml
    with open(path) as f:
        meta = yaml.safe_load(f)
    image = meta['image']
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(path), image)
    w, h, maxval, px = read_pgm(image)
    origin = meta.get('origin') or [0.0, 0.0, 0.0]
    negate = int(meta.get('negate', 0))
    occupied_thresh = float(meta.get('occupied_thresh', 0.65))
    free_thresh = float(meta.get('free_thresh', 0.196))
    data = array.array('b', [-1]) * (w * h)
    for row in range(h):                             # image: top row = largest y
        j = h - 1 - row
        for i in range(w):
            v = px[row * w + i]
            p = v / maxval if negate else (maxval - v) / maxval
            if p > occupied_thresh:
                data[j * w + i] = 100
            elif p < free_thresh:
                data[j * w + i] = 0
    return float(meta['resolution']), (float(origin[0]), float(origin[1])), w, h, data


def quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def angle_diff(a, b):
    return (a - b + math.pi) % (2.0 * math.pi) - math.pi


def ramp(value, target, up, down):
    if abs(target) > abs(value) and target * value >= 0.0:
        step = up
    else:
        step = down
    return value + max(-step, min(step, target - value))


class Grid:
    def __init__(self, loaded=None):
        if loaded is not None:                        # recorded map (load_map)
            _, _, self.w, self.h, self.data = loaded
            self.fill_unknown_specks()
            self.occ = bytearray(1 if v == 100 else 0 for v in self.data)
            self.static_cost = self.inflate()
            return
        self.w = int(SIZE[0] / RES)
        self.h = int(SIZE[1] / RES)
        self.occ = bytearray(self.w * self.h)         # 1 = occupied (static)
        self.data = array.array('b', [-1]) * (self.w * self.h)
        x0, y0, x1, y1 = INTERIOR
        for j in range(self.h):
            for i in range(self.w):
                x, y = self.center(i, j)
                inside = x0 <= x <= x1 and y0 <= y <= y1
                wall = (x0 - WALL <= x <= x1 + WALL and y0 - WALL <= y <= y1 + WALL) and not inside
                shelf = any(a <= x <= c and b <= y <= d for a, b, c, d in SHELVES)
                if wall or shelf:
                    self.occ[j * self.w + i] = 1
                    self.data[j * self.w + i] = 100
                elif inside:
                    self.data[j * self.w + i] = 0
        self.static_cost = self.inflate()

    def fill_unknown_specks(self):
        """Recorded maps have single unknown cells inside free space (scan noise): free them."""
        w, data = self.w, self.data
        for _ in range(2):
            change = []
            for j in range(1, self.h - 1):
                for i in range(1, w - 1):
                    k = j * w + i
                    if data[k] == -1:
                        free = sum(data[k + d] == 0 for d in (-w - 1, -w, -w + 1, -1, 1,
                                                                w - 1, w, w + 1))
                        if free >= 5:
                            change.append(k)
            for k in change:
                data[k] = 0

    def center(self, i, j):
        return ORIGIN[0] + (i + 0.5) * RES, ORIGIN[1] + (j + 0.5) * RES

    def cell(self, x, y):
        i, j = int((x - ORIGIN[0]) / RES), int((y - ORIGIN[1]) / RES)
        return (i, j) if 0 <= i < self.w and 0 <= j < self.h else None

    def occupied(self, x, y):
        c = self.cell(x, y)
        if c is None:
            return True
        return self.occ[c[1] * self.w + c[0]] == 1

    @staticmethod
    def cost(d):
        if d <= 0.0:
            return 100
        if d <= INSCRIBED:
            return 99
        if d > INFLATION:
            return 0
        return max(1, int(98 * math.exp(-COST_SCALING * (d - INSCRIBED))))

    def inflate(self):
        """Breadth-first distance from occupied cells, up to INFLATION."""
        dist = [math.inf] * (self.w * self.h)
        queue = deque()
        for k, v in enumerate(self.occ):
            if v:
                dist[k] = 0.0
                queue.append(k)
        limit = INFLATION / RES
        steps = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                 (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
        while queue:
            k = queue.popleft()
            i, j = k % self.w, k // self.w
            for di, dj, dd in steps:
                ni, nj = i + di, j + dj
                if 0 <= ni < self.w and 0 <= nj < self.h:
                    nk = nj * self.w + ni
                    nd = dist[k] + dd
                    if nd < dist[nk] and nd <= limit:
                        dist[nk] = nd
                        queue.append(nk)
        cost = array.array('b', [0]) * (self.w * self.h)
        for k, d in enumerate(dist):
            cost[k] = -1 if self.data[k] == -1 else self.cost(d * RES)
        return cost

    def costmap(self, circles):
        cost = array.array('b', self.static_cost)
        for cx, cy, r in circles:
            reach = r + INFLATION
            c0, c1 = self.cell(cx - reach, cy - reach), self.cell(cx + reach, cy + reach)
            if c0 is None or c1 is None:
                continue
            for j in range(c0[1], c1[1] + 1):
                for i in range(c0[0], c1[0] + 1):
                    x, y = self.center(i, j)
                    k = j * self.w + i
                    cost[k] = max(cost[k], self.cost(math.hypot(x - cx, y - cy) - r))
        return cost


class Planner:
    """A* on a coarse grid (0.1 m) over the inflated static costmap."""

    STEPS = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]

    def __init__(self, grid, factor=2):
        self.f, self.res = factor, RES * factor
        self.w, self.h = grid.w // factor, grid.h // factor
        self.cost = bytearray(self.w * self.h)
        for j in range(self.h):
            for i in range(self.w):
                worst = 0
                for dj in range(factor):
                    for di in range(factor):
                        c = grid.static_cost[(j * factor + dj) * grid.w + i * factor + di]
                        worst = max(worst, 100 if c < 0 else c)
                self.cost[j * self.w + i] = worst

    def cell(self, x, y):
        i, j = int((x - ORIGIN[0]) / self.res), int((y - ORIGIN[1]) / self.res)
        return min(max(i, 0), self.w - 1), min(max(j, 0), self.h - 1)

    def center(self, i, j):
        return ORIGIN[0] + (i + 0.5) * self.res, ORIGIN[1] + (j + 0.5) * self.res

    def blocked_cells(self, circles):
        cells = set()
        for cx, cy, r in circles:
            reach = r + INSCRIBED
            n = int(reach / self.res) + 1
            ci, cj = self.cell(cx, cy)
            for dj in range(-n, n + 1):
                for di in range(-n, n + 1):
                    x, y = self.center(ci + di, cj + dj)
                    if math.hypot(x - cx, y - cy) <= reach:
                        cells.add((ci + di, cj + dj))
        return cells

    def free(self, i, j, blocked):
        return 0 <= i < self.w and 0 <= j < self.h and self.cost[j * self.w + i] < 99 \
            and (i, j) not in blocked

    def leave(self, n, s, blocked):
        """Near the start a cell close to a wall (not in it) may be crossed, so the
        rover gets away from a wall it stands next to (Nav2 plans out of there as well)."""
        i, j = n
        return abs(i - s[0]) <= LEAVE_CELLS and abs(j - s[1]) <= LEAVE_CELLS \
            and 0 <= i < self.w and 0 <= j < self.h and self.cost[j * self.w + i] < 100 \
            and n not in blocked

    def plan(self, start, goal, circles=()):
        blocked = self.blocked_cells(circles)
        s, g = self.cell(*start), self.cell(*goal)
        if not self.free(*g, blocked):                # nearest free cell within 1 m
            best = None
            for dj in range(-10, 11):
                for di in range(-10, 11):
                    if self.free(g[0] + di, g[1] + dj, blocked):
                        d = di * di + dj * dj
                        if best is None or d < best[0]:
                            best = (d, (g[0] + di, g[1] + dj))
            if best is None:
                return None
            g = best[1]
        came, cost_so_far = {s: None}, {s: 0.0}
        heap = [(0.0, s)]
        while heap:
            _, cur = heapq.heappop(heap)
            if cur == g:
                break
            ci, cj = cur
            for di, dj, dd in self.STEPS:
                n = (ci + di, cj + dj)
                if not self.free(*n, blocked) and n != g and not self.leave(n, s, blocked):
                    continue
                new = cost_so_far[cur] + dd * (1.0 + self.cost[n[1] * self.w + n[0]] / 25.0)
                if new < cost_so_far.get(n, math.inf):
                    cost_so_far[n] = new
                    came[n] = cur
                    heapq.heappush(heap, (new + math.hypot(n[0] - g[0], n[1] - g[1]), n))
        if g not in came:
            return None
        cells, cur = [], g
        while cur is not None:
            cells.append(cur)
            cur = came[cur]
        cells.reverse()
        pts = [self.center(i, j) for i, j in cells]
        pts[0] = tuple(start)
        # smooth a little: moving average keeps the corners off the shelves
        smooth = list(pts)
        for k in range(1, len(pts) - 1):
            a, b, c = pts[max(k - 2, 0)], pts[k], pts[min(k + 2, len(pts) - 1)]
            smooth[k] = ((a[0] + b[0] + c[0]) / 3.0, (a[1] + b[1] + c[1]) / 3.0)
        return smooth


def read_checkpoints(path, planner):
    """Checkpoints from a loop_points.yaml that lie on free space of this map, else []."""
    import yaml
    try:
        with open(path) as f:
            points = (yaml.safe_load(f) or {}).get('points') or []
        result = [(str(p.get('name') or f'P{i + 1}'), float(p['x']), float(p['y']))
                  for i, p in enumerate(points)]
    except (OSError, ValueError, KeyError, TypeError, AttributeError, yaml.YAMLError):
        return []
    for _, x, y in result:
        i, j = planner.cell(x, y)
        if not planner.free(i, j, ()):
            return []                                 # file belongs to another map
    return result


def auto_checkpoints(planner, n):
    """n points far apart on open floor (>= INFLATION from walls), all reachable."""
    w = planner.w
    # largest connected area the rover can drive in
    seen, best = bytearray(w * planner.h), []
    for start in range(w * planner.h):
        if seen[start] or planner.cost[start] >= 99:
            continue
        seen[start] = 1
        comp, queue = [], deque([start])
        while queue:
            k = queue.popleft()
            comp.append(k)
            i, j = k % w, k // w
            for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                ni, nj = i + di, j + dj
                nk = nj * w + ni
                if 0 <= ni < w and 0 <= nj < planner.h and not seen[nk] \
                        and planner.cost[nk] < 99:
                    seen[nk] = 1
                    queue.append(nk)
        open_floor = [k for k in comp if planner.cost[k] == 0]
        if len(open_floor) > len(best):
            best = open_floor
    if not best:
        raise RuntimeError('map has no free space for the rover')
    pts = [planner.center(k % w, k // w) for k in best]
    cx = sum(p[0] for p in pts) / len(pts)
    cy = sum(p[1] for p in pts) / len(pts)
    chosen = [max(pts, key=lambda p: math.dist(p, (cx, cy)))]
    dmin = [math.dist(p, chosen[0]) for p in pts]
    while len(chosen) < min(n, len(pts)):             # farthest point sampling
        k = max(range(len(pts)), key=dmin.__getitem__)
        chosen.append(pts[k])
        dmin = [min(d, math.dist(p, pts[k])) for d, p in zip(dmin, pts)]
    chosen.sort(key=lambda p: math.atan2(p[1] - cy, p[0] - cx))   # round trip
    return [(f'P{i + 1}', round(x, 2), round(y, 2)) for i, (x, y) in enumerate(chosen)]


def map_scene(planner, grid):
    """Checkpoints, walking route of the person and its pauses for a recorded map."""
    checkpoints = read_checkpoints(SIM_CHECKPOINTS, planner) if SIM_CHECKPOINTS else []
    if len(checkpoints) < 2:
        checkpoints = auto_checkpoints(planner, AUTO_CHECKPOINTS)
    route, pauses = [], {}
    for k, (_, x, y) in enumerate(checkpoints):
        _, nx, ny = checkpoints[(k + 1) % len(checkpoints)]
        pauses[len(route)] = CHECKPOINT_PAUSE
        route.append((x, y))
        seg = planner.plan((x, y), (nx, ny))
        # smoothing may cut a corner: drop points that ended up in a wall
        route.extend([q for q in seg[1:-1] if not grid.occupied(*q)] if seg else [])
    return checkpoints, route, pauses


# Nodes with the parameters the settings page of the web demo changes (config_server).
# Names as in the Nav2 file (SIM_NAV2): MPPI FollowPath.vx_max / wz_max, Regulated Pure
# Pursuit desired_linear_vel / rotate_to_heading_angular_vel. The simulation drives with
# the speed and max_velocity, the others are only there to be changed.
def sim_param_nodes():
    speed, turn = SPEED_PARAM
    return {
        ('controller_server', ''): {speed: MAX_SPEED, turn: MAX_TURN,
                                    'general_goal_checker.xy_goal_tolerance': GOAL_TOLERANCE,
                                    'general_goal_checker.yaw_goal_tolerance': 0.25},
        ('velocity_smoother', ''): {'max_velocity': [MAX_SPEED, 0.0, MAX_TURN]},
        ('global_costmap', 'global_costmap'): {'inflation_layer.inflation_radius': INFLATION},
        ('local_costmap', 'local_costmap'): {'inflation_layer.inflation_radius': LOCAL_INFLATION},
        ('collision_monitor', ''): {'FootprintApproach.time_before_collision': 1.0},
    }


def param_nodes():
    nodes = {}
    for (name, ns), params in sim_param_nodes().items():
        node = Node(name, namespace=ns)
        for key, value in params.items():
            node.declare_parameter(key, value)
        nodes[name] = node
    return nodes


class FakeRover(Node):

    def __init__(self):
        super().__init__('shoprover_fake_rover')
        self.params = {}      # param_nodes(), set by main()
        self.grid = Grid(MAP)
        self.planner = Planner(self.grid)
        if MAP is None:
            checkpoints = CHECKPOINTS
            self.route, self.pauses, self.dynamic = ROUTE, PAUSES, DYNAMIC
            self.wp = 1                              # next waypoint of the person
            self.person = [3.0, ROUTE[0][1]]
            self.pose = [0.6, 1.0, 0.0]
            self.get_logger().info(f'supermarket {self.grid.w}x{self.grid.h} cells ready')
        else:
            checkpoints, self.route, self.pauses = map_scene(self.planner, self.grid)
            self.dynamic = []                        # cart and shopper only in the supermarket
            # rover on the first checkpoint, the person PERSON_LEAD ahead on the route
            k, walked = 0, 0.0
            while k + 1 < len(self.route) and walked < PERSON_LEAD:
                walked += math.dist(self.route[k], self.route[k + 1])
                k += 1
            self.person = list(self.route[k])
            self.wp = (k + 1) % len(self.route)
            x, y = self.route[0]
            self.pose = [x, y, math.atan2(self.person[1] - y, self.person[0] - x)]
            self.get_logger().info(
                f'map {SIM_MAP_FILE}: {self.grid.w}x{self.grid.h} cells, checkpoints '
                + ', '.join(f'{n} ({x:.2f}, {y:.2f})' for n, x, y in checkpoints))

        self.pause = 0.0
        self.v, self.w = 0.0, 0.0
        self.backup_left = 0.0       # s still escaping (recovery)
        self.escape = (0.0, 0.0)     # (v, w) of the escape move

        # navigation
        self.path = None             # planned way [(x, y), ...]
        self.target = None           # (x, y, yaw) or None
        self.nav_state = None        # GoalStatus code of the last navigation
        self.last_goal = None
        self.last_plan = 0.0
        self.cmd, self.cmd_time = (0.0, 0.0), -1.0

        # mode (like controller_package mode_manager)
        self.mode = os.environ.get('SIM_INITIAL_MODE', 'uwb')
        self.follow_mode = 'navigate'
        # loop (like controller_package loop_node)
        self.loop_points = [{'name': n, 'x': x, 'y': y, 'yaw': None, 'wait': None}
                            for n, x, y in checkpoints]
        self.loop_wait = 2.0
        self.loop_running = False
        self.loop_index = 0
        self.loop_hold = 0.0         # s still waiting at a checkpoint

        self.pub = {
            'map': self.create_publisher(OccupancyGrid, '/map', LATCHED),
            'costmap': self.create_publisher(OccupancyGrid, '/global_costmap/costmap', LATCHED),
            'scan': self.create_publisher(LaserScan, '/scan', 5),
            'odom': self.create_publisher(Odometry, '/hoverboard_base_controller/odom', 10),
            'plan': self.create_publisher(PathMsg, '/plan', 1),
            'local_plan': self.create_publisher(PathMsg, '/local_plan', 1),
            'goal': self.create_publisher(PoseStamped, '/goal_update', 1),
            'tag': self.create_publisher(PoseStamped, '/uwb/tag_pose', 10),
            'uwb_status': self.create_publisher(String, '/uwb/status', LATCHED),
            'nav_status': self.create_publisher(GoalStatusArray,
                                                '/navigate_to_pose/_action/status', 1),
            'mode': self.create_publisher(String, '/rover/mode', LATCHED),
            'loop_points': self.create_publisher(PoseArray, '/loop/checkpoints', LATCHED),
            'loop_json': self.create_publisher(String, '/loop/checkpoints_json', LATCHED),
            'loop_current': self.create_publisher(PoseStamped, '/loop/current', LATCHED),
            'loop_status': self.create_publisher(String, '/loop/status', LATCHED),
        }
        self.create_subscription(String, '/rover/set_mode', self.on_set_mode, 10)
        self.create_subscription(TwistStamped, '/cmd_vel_nav', self.on_cmd_vel, 10)
        self.create_subscription(String, '/loop/command', self.on_loop_command, 10)
        self.create_subscription(String, '/loop/set_checkpoints', self.on_set_checkpoints, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal_pose, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initialpose, 10)

        self.tf = tf2_ros.TransformBroadcaster(self)
        self.static_tf = tf2_ros.StaticTransformBroadcaster(self)
        self.static_tf.sendTransform([self.transform('map', 'odom', 0.0, 0.0, 0.0),
                                      self.transform('base_link', 'laser', *LASER, 0.0)])
        self.publish_map()
        self.pub['uwb_status'].publish(String(
            data='ready: anchors 0x0001, 0x0002, 0x0003 registered at tag 0x0100 (Simulation)'))
        self.publish_loop()
        self.loop_status('stopped, %d checkpoints loaded' % len(self.loop_points))
        self.enter_mode(self.mode)

        self.dt = 0.05
        self.create_timer(self.dt, self.step)
        self.create_timer(0.2, self.publish_scan)
        self.create_timer(0.1, self.publish_tag)
        self.create_timer(0.5, self.publish_paths)
        self.create_timer(1.0, self.publish_costmap)

    # --- helpers
    def now(self):
        return self.get_clock().now().to_msg()

    def transform(self, parent, child, x, y, yaw):
        t = TransformStamped()
        t.header.stamp = self.now()
        t.header.frame_id, t.child_frame_id = parent, child
        t.transform.translation.x, t.transform.translation.y = x, y
        (t.transform.rotation.x, t.transform.rotation.y,
         t.transform.rotation.z, t.transform.rotation.w) = quat(yaw)
        return t

    def pose_stamped(self, frame, x, y, yaw):
        p = PoseStamped()
        p.header.stamp, p.header.frame_id = self.now(), frame
        p.pose.position.x, p.pose.position.y = x, y
        (p.pose.orientation.x, p.pose.orientation.y,
         p.pose.orientation.z, p.pose.orientation.w) = quat(yaw)
        return p

    def grid_msg(self, data):
        m = OccupancyGrid()
        m.header.stamp, m.header.frame_id = self.now(), 'map'
        m.info.resolution = RES
        m.info.width, m.info.height = self.grid.w, self.grid.h
        m.info.origin.position.x, m.info.origin.position.y = ORIGIN
        m.info.origin.orientation.w = 1.0
        m.data = data
        return m

    def circles(self):
        """Dynamic obstacles: cart, other shopper and the legs of the person."""
        return self.dynamic + [(self.person[0], self.person[1], 0.2)]

    def collides(self, x, y, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        for bx, by in BODY:
            px, py = x + c * bx - s * by, y + s * bx + c * by
            if self.grid.occupied(px, py):
                return True
            if any(math.hypot(px - cx, py - cy) < r + 0.05 for cx, cy, r in self.circles()):
                return True
        return False

    # --- mode (like mode_manager)
    def publish_mode(self, detail=''):
        self.pub['mode'].publish(String(data=json.dumps({
            'mode': self.mode, 'follow_mode': self.follow_mode, 'state': 'running',
            'detail': detail or 'Simulation', 'since': self.get_clock().now().nanoseconds / 1e9})))

    def on_set_mode(self, msg):
        mode, _, follow = msg.data.strip().lower().partition(':')
        if mode not in ('idle', 'manual', 'loop', 'uwb'):
            self.get_logger().warn(f'unknown mode {msg.data}')
            return
        if follow:
            self.follow_mode = follow
        self.enter_mode(mode)

    def enter_mode(self, mode):
        self.get_logger().info(f'mode {self.mode} -> {mode}')
        if self.mode == 'loop' and mode != 'loop':
            self.loop_stop('stopped')
        self.mode = mode
        self.stop_navigation(GoalStatus.STATUS_CANCELED if self.target else None)
        self.last_goal = None
        if mode == 'loop':
            self.loop_start()
        self.publish_mode()

    def on_cmd_vel(self, msg):
        if self.mode == 'manual':
            self.cmd = (msg.twist.linear.x, msg.twist.angular.z)
            self.cmd_time = self.get_clock().now().nanoseconds / 1e9

    def on_goal_pose(self, msg):
        if self.mode in ('loop', 'uwb'):
            self.enter_mode('idle')
        p = msg.pose
        self.navigate(p.position.x, p.position.y, yaw_of(p.orientation))

    def on_initialpose(self, msg):
        p = msg.pose.pose
        self.pose = [p.position.x, p.position.y, yaw_of(p.orientation)]
        self.v = self.w = 0.0
        self.path = None
        if self.target:
            self.navigate(*self.target)

    # --- loop (like loop_node)
    def publish_loop(self):
        arr = PoseArray()
        arr.header.stamp, arr.header.frame_id = self.now(), 'map'
        for i, p in enumerate(self.loop_points):
            pose = Pose()
            pose.position.x, pose.position.y = p['x'], p['y']
            (pose.orientation.x, pose.orientation.y,
             pose.orientation.z, pose.orientation.w) = quat(self.loop_yaw(i))
            arr.poses.append(pose)
        self.pub['loop_points'].publish(arr)
        self.pub['loop_json'].publish(String(data=json.dumps({
            'frame_id': 'map', 'wait': self.loop_wait, 'points': self.loop_points,
            'running': self.loop_running, 'index': self.loop_index if self.loop_running else None,
            'record': False, 'file': '(Simulation)'})))

    def loop_status(self, text):
        self.pub['loop_status'].publish(String(data=text))
        self.publish_loop()

    def loop_yaw(self, i):
        p = self.loop_points[i]
        if p.get('yaw') is not None:
            return p['yaw']
        n = self.loop_points[(i + 1) % len(self.loop_points)]
        return math.atan2(n['y'] - p['y'], n['x'] - p['x'])

    def loop_label(self, i):
        return f'{i + 1}/{len(self.loop_points)} ({self.loop_points[i]["name"]})'

    def loop_start(self):
        if len(self.loop_points) < 2:
            self.loop_running = False
            self.loop_status(f'error: {len(self.loop_points)} checkpoint(s), at least 2 needed')
            return
        self.loop_running = True
        self.loop_index = 0
        self.loop_hold = 0.0
        self.loop_send()

    def loop_stop(self, text):
        self.loop_running = False
        self.stop_navigation(GoalStatus.STATUS_CANCELED)
        self.loop_status(text)

    def loop_send(self):
        p = self.loop_points[self.loop_index]
        yaw = self.loop_yaw(self.loop_index)
        self.pub['loop_current'].publish(self.pose_stamped('map', p['x'], p['y'], yaw))
        self.loop_status(f'driving to {self.loop_label(self.loop_index)}')
        self.navigate(p['x'], p['y'], yaw)

    def on_loop_command(self, msg):
        command = msg.data.strip().lower()
        if command in ('start', 'restart'):
            if self.mode != 'loop':
                self.enter_mode('loop')
            elif command == 'restart' or not self.loop_running:
                self.loop_start()
        elif command == 'stop':
            self.loop_stop('stopped')

    def on_set_checkpoints(self, msg):
        try:
            data = json.loads(msg.data)
            self.loop_points = [{'name': str(p.get('name') or f'P{i + 1}'),
                                 'x': float(p['x']), 'y': float(p['y']),
                                 'yaw': None if p.get('yaw') is None else float(p['yaw']),
                                 'wait': None if p.get('wait') is None else float(p['wait'])}
                                for i, p in enumerate(data.get('points') or [])]
            if 'wait' in data:
                self.loop_wait = float(data['wait'])
        except (ValueError, KeyError, TypeError, AttributeError) as e:
            self.get_logger().error(f'checkpoints ignored: {e}')
            return
        if self.loop_running:
            self.loop_start()
        else:
            self.loop_status(f'stopped, {len(self.loop_points)} checkpoints saved')

    # --- navigation (instead of Nav2)
    def navigate(self, x, y, yaw):
        self.target = (x, y, yaw)
        self.path = self.planner.plan(self.pose[:2], (x, y), self.dynamic)
        self.last_plan = self.get_clock().now().nanoseconds / 1e9
        self.nav_state = GoalStatus.STATUS_EXECUTING if self.path else GoalStatus.STATUS_ABORTED
        if not self.path:
            self.target = None

    def stop_navigation(self, state):
        self.target, self.path = None, None
        if state is not None:
            self.nav_state = state

    def reached(self):
        self.target, self.path = None, None
        self.nav_state = GoalStatus.STATUS_SUCCEEDED
        if self.mode == 'loop' and self.loop_running:
            p = self.loop_points[self.loop_index]
            wait = p['wait'] if p.get('wait') is not None else self.loop_wait
            self.loop_hold = max(wait, 0.01)
            self.loop_status(f'reached {self.loop_label(self.loop_index)}'
                             + (f', waiting {wait:g} s' if wait else ''))

    @staticmethod
    def turn_rate(err):
        """Turn rate that can still brake in time (no overshoot with TURN_ACCEL)."""
        return math.copysign(min(MAX_TURN, 0.8 * math.sqrt(2.0 * TURN_ACCEL * abs(err))), err)

    def follow_path(self, dt):
        """Pure pursuit along self.path -> (v, w) wanted."""
        x, y, yaw = self.pose
        path = self.path
        # drop passed points
        while len(path) > 2 and math.dist(path[0], (x, y)) > math.dist(path[1], (x, y)) - 0.02:
            path.pop(0)
        end = path[-1]
        remaining = math.dist((x, y), end)
        if self.mode == 'uwb':
            remaining = min(remaining, math.dist((x, y), self.person) - FOLLOW_DISTANCE)
        if remaining < 0.15:
            tyaw = self.target[2] if self.target else yaw
            err = angle_diff(tyaw, yaw)
            if self.mode == 'uwb' or abs(err) < 0.2:  # yaw_goal_tolerance
                return None
            return 0.0, self.turn_rate(err)
        look = next((p for p in path if math.dist(p, (x, y)) > 0.6), end)
        alpha = angle_diff(math.atan2(look[1] - y, look[0] - x), yaw)
        if abs(alpha) > 0.9:                          # turn on the spot first
            return 0.0, self.turn_rate(alpha)
        v = min(self.speed(), 0.8 * remaining + 0.05) * max(0.3, math.cos(alpha))
        w = 2.0 * v * math.sin(alpha) / 0.6
        return v, max(-MAX_TURN, min(MAX_TURN, w))

    def limit(self, index):
        """max_velocity[index] of the velocity_smoother (settings page), else the default."""
        node = self.params.get('velocity_smoother')
        if node is None:
            return MAX_SPEED if index == 0 else MAX_TURN
        return float(node.get_parameter('max_velocity').value[index])

    def speed(self):
        node = self.params.get('controller_server')
        v = float(node.get_parameter(SPEED_PARAM[0]).value) if node else MAX_SPEED
        return min(v, self.limit(0))

    def escape_move(self, w):
        """First collision-free move of back up, creep forward, turn the other way."""
        x0, y0, yaw0 = self.pose
        for v, turn, t in ((-BACKUP_SPEED, 0.0, BACKUP_TIME), (BACKUP_SPEED, 0.0, BACKUP_TIME),
                           (0.0, -math.copysign(0.5 * MAX_TURN, w), 2.0)):
            x, y, yaw = x0, y0, yaw0
            for _ in range(int(t / self.dt) + 4):     # + braking
                yaw += turn * self.dt
                x += v * math.cos(yaw) * self.dt
                y += v * math.sin(yaw) * self.dt
                if self.collides(x, y, yaw):
                    break
            else:
                return v, turn, t
        return None

    # --- simulation
    def step(self):
        dt = self.dt
        now = self.get_clock().now().nanoseconds / 1e9
        # person walks the route, pausing at some waypoints
        if self.pause > 0.0:
            self.pause -= dt
        else:
            tx, ty = self.route[self.wp]
            dx, dy = tx - self.person[0], ty - self.person[1]
            d = math.hypot(dx, dy)
            stepl = PERSON_SPEED * dt
            if d <= stepl:
                self.person = [tx, ty]
                self.pause = self.pauses.get(self.wp, 0.0)
                self.wp = (self.wp + 1) % len(self.route)
            else:
                self.person[0] += dx / d * stepl
                self.person[1] += dy / d * stepl

        # UWB: goal GOAL_OFFSET before the person, replanned like Nav2 (1 Hz)
        if self.mode == 'uwb':
            gap = math.dist(self.person, self.pose[:2])
            if gap > STOP_DISTANCE and now - self.last_plan > 1.0:
                a = math.atan2(self.pose[1] - self.person[1], self.pose[0] - self.person[0])
                gx = self.person[0] + GOAL_OFFSET * math.cos(a)
                gy = self.person[1] + GOAL_OFFSET * math.sin(a)
                if self.last_goal is None or math.dist(self.last_goal, (gx, gy)) > 0.3 \
                        or self.path is None:
                    self.last_goal = (gx, gy)
                    self.pub['goal'].publish(self.pose_stamped('map', gx, gy, a + math.pi))
                    self.navigate(gx, gy, a + math.pi)
                else:
                    self.last_plan = now

        # loop: wait at the checkpoint, then the next one
        if self.mode == 'loop' and self.loop_running and self.loop_hold > 0.0:
            self.loop_hold -= dt
            if self.loop_hold <= 0.0:
                self.loop_index = (self.loop_index + 1) % len(self.loop_points)
                self.loop_send()

        # wanted velocity
        want = (0.0, 0.0)
        if self.backup_left > 0.0:
            self.backup_left -= dt
            want = self.escape
            if self.backup_left <= 0.0 and self.target:
                self.navigate(*self.target)            # plan again from the new pose
        elif self.mode == 'manual' and now - self.cmd_time < CMD_TIMEOUT:
            want = self.cmd
        elif self.path:
            cmd = self.follow_path(dt)
            if cmd is None:
                if self.mode != 'uwb':
                    self.reached()
                else:
                    self.path = None
            else:
                want = cmd
        self.v = ramp(self.v, max(-0.2, min(self.limit(0), want[0])), ACCEL * dt, DECEL * dt)
        self.w = ramp(self.w, max(-self.limit(2), min(self.limit(2), want[1])), TURN_ACCEL * dt, TURN_ACCEL * dt)
        if self.backup_left > 0.0:
            self.w = self.escape[1]                   # blocked turn: stop it at once

        x, y, yaw = self.pose
        nyaw = yaw + self.w * dt
        nx = x + self.v * math.cos(nyaw) * dt
        ny = y + self.v * math.sin(nyaw) * dt
        if self.collides(nx, ny, nyaw):               # collision monitor: stop
            self.v = 0.0
            if not self.collides(x, y, nyaw):
                self.pose = [x, y, nyaw]
            elif self.backup_left > 0.0:
                self.backup_left = 0.0                 # escape blocked as well: give up
            elif self.w != 0.0 and self.mode != 'manual':
                # cannot turn on the spot next to a wall: get free first (like Nav2's
                # backup recovery), then plan again
                move = self.escape_move(self.w)
                if move:
                    self.escape, self.backup_left = move[:2], move[2]
        else:
            self.pose = [nx, ny, nyaw]

        stamp = self.now()
        t = self.transform('odom', 'base_link', *self.pose)
        t.header.stamp = stamp
        self.tf.sendTransform(t)
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, 'odom', 'base_link'
        odom.pose.pose = self.pose_stamped('odom', *self.pose).pose
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = self.v, self.w
        self.pub['odom'].publish(odom)

    def publish_map(self):
        self.pub['map'].publish(self.grid_msg(self.grid.data))

    def publish_costmap(self):
        self.pub['costmap'].publish(self.grid_msg(self.grid.costmap(self.circles())))

    def publish_scan(self):
        x, y, yaw = self.pose
        lx = x + math.cos(yaw) * LASER[0] - math.sin(yaw) * LASER[1]
        ly = y + math.sin(yaw) * LASER[0] + math.cos(yaw) * LASER[1]
        scan = LaserScan()
        scan.header.stamp, scan.header.frame_id = self.now(), 'laser'
        n = 240
        scan.angle_min, scan.angle_increment = -math.pi, 2.0 * math.pi / n
        scan.angle_max = scan.angle_min + (n - 1) * scan.angle_increment
        scan.range_min, scan.range_max = 0.15, LASER_RANGE
        scan.scan_time = 0.2
        legs = [(self.person[0] + 0.12 * math.cos(a), self.person[1] + 0.12 * math.sin(a), 0.08)
                for a in (yaw + math.pi / 2, yaw - math.pi / 2)]
        circles = self.dynamic + legs
        ranges = []
        for k in range(n):
            a = yaw + scan.angle_min + k * scan.angle_increment
            ca, sa = math.cos(a), math.sin(a)
            best = LASER_RANGE
            for cx, cy, r in circles:                # analytic ray/circle hit
                fx, fy = lx - cx, ly - cy
                b = fx * ca + fy * sa
                c = fx * fx + fy * fy - r * r
                disc = b * b - c
                if disc >= 0.0:
                    t = -b - math.sqrt(disc)
                    if 0.0 < t < best:
                        best = t
            d = 0.1
            while d < best:                          # march through the static grid
                if self.grid.occupied(lx + ca * d, ly + sa * d):
                    best = d
                    break
                d += RES
            ranges.append(float('inf') if best >= LASER_RANGE
                          else best + random.gauss(0.0, 0.01))
        scan.ranges = ranges
        self.pub['scan'].publish(scan)

    def publish_tag(self):
        x = self.person[0] + random.gauss(0.0, 0.04)
        y = self.person[1] + random.gauss(0.0, 0.04)
        yaw = math.atan2(y - self.pose[1], x - self.pose[0])
        self.pub['tag'].publish(self.pose_stamped('odom', x, y, yaw))

    def publish_paths(self):
        plan = PathMsg()
        plan.header.stamp, plan.header.frame_id = self.now(), 'map'
        if self.path:
            for p in [tuple(self.pose[:2])] + self.path:
                plan.poses.append(self.pose_stamped('map', p[0], p[1], 0.0))
        self.pub['plan'].publish(plan)

        # local trajectory: roll the current velocity forward (like the controller)
        local = PathMsg()
        local.header.stamp, local.header.frame_id = self.now(), 'odom'
        x, y, yaw = self.pose
        v, w = self.v, self.w
        if abs(v) > 0.02 or abs(w) > 0.05:
            for _ in range(15):
                local.poses.append(self.pose_stamped('odom', x, y, yaw))
                x += v * math.cos(yaw) * 0.1
                y += v * math.sin(yaw) * 0.1
                yaw += w * 0.1
        self.pub['local_plan'].publish(local)

        status = GoalStatusArray()
        if self.nav_state is not None:
            goal = GoalStatus()
            goal.status = self.nav_state
            if self.mode == 'uwb':
                goal.status = GoalStatus.STATUS_EXECUTING
            status.status_list.append(goal)
        self.pub['nav_status'].publish(status)


def main():
    global MAP, RES, ORIGIN, SIM_MAP_FILE
    if SIM_NAV2 and os.path.isfile(SIM_NAV2):
        load_nav2(SIM_NAV2)
        print(f'>>> Nav2 {SIM_NAV2}: {CONTROLLER}, {MAX_SPEED} m/s, {MAX_TURN} rad/s, '
              f'inflation {INFLATION} m', flush=True)
    SIM_MAP_FILE = map_path(os.environ.get('SIM_MAP', ''))
    if SIM_MAP_FILE:
        MAP = load_map(SIM_MAP_FILE)
        RES, ORIGIN = MAP[0], MAP[1]
    rclpy.init()
    params = param_nodes()
    node = FakeRover()
    node.params = params
    executor = SingleThreadedExecutor()
    for n in [node, *params.values()]:
        executor.add_node(n)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        for n in [node, *params.values()]:
            n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
