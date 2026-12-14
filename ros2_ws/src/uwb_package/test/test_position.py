"""
Tests for the position of the tag in UwbNode: trilateration
(get_coordinates: least squares fit, residual check, 3D anchors) and the
Kalman filter (kalman). No DW3000, no ROS
needed: the node object is created without __init__, so no worker
thread starts and no SPI/GPIO is touched. If rclpy or the message
packages are missing (e.g. on a PC without ROS), they are replaced by
empty stand-ins, the tested methods do not use them.

Run from ros2_ws/src/uwb_package:

    python3 -m unittest discover -s test -v      # without pytest
    python3 -m pytest test -v                    # with pytest
    colcon test --packages-select uwb_package    # from ros2_ws
"""

import collections
import math
import os
import random
import sys
import time
import types
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))


def _stub_ros():
    """Empty stand-ins for the ROS modules uwb_node imports, if ROS is not installed."""
    try:
        import rclpy  # noqa: F401
        return
    except ImportError:
        pass
    stubs = {
        'rclpy': {},
        'rclpy.executors': {'ExternalShutdownException': Exception},
        'rclpy.logging': {'LoggingSeverity': types.SimpleNamespace(DEBUG=10)},
        'rclpy.node': {'Node': object},
        'rclpy.time': {'Time': object},
        'rclpy.qos': {'DurabilityPolicy': object, 'QoSProfile': object, 'ReliabilityPolicy': object},
        'geometry_msgs': {},
        'geometry_msgs.msg': {'PoseStamped': object},
        'std_msgs': {},
        'std_msgs.msg': {'UInt16MultiArray': object},
        'tf2_ros': {'Buffer': object, 'TransformListener': object},
    }
    for name, attrs in stubs.items():
        module = types.ModuleType(name)
        module.__dict__.update(attrs)
        sys.modules[name] = module


_stub_ros()
from uwb_package.uwb_node import UwbNode  # noqa: E402

# Test layout (an older one); the anchors of the rover: ROVER below.
ANCHORS = [(0.45, 0.0), (-0.5, 0.5), (-0.5, -0.5)]


def xyz(anchor):
    """(x, y) or (x, y, z) -> (x, y, z), z = 0 if not given"""
    return tuple(anchor) if len(anchor) == 3 else (anchor[0], anchor[1], 0.0)


def make_node(anchors=ANCHORS, h=0.0):
    """anchors: (x, y) or (x, y, z); h: height of the tag the node calculates with (tag_z)"""
    node = UwbNode.__new__(UwbNode)     # skip __init__: no ROS, no hardware
    node.positions = [xyz(a) for a in anchors]               # set in _run
    node.tag_z, node._residual_drops = h, 0                  # set in __init__ / _run
    node._kf_pos, node._kf_vel, node._kf_cov = None, (0.0, 0.0), (0.0, 0.0, 0.0)
    node._kf_time, node._kf_drops = 0.0, 0
    node._history, node._hampel_fixes = [], 0
    node.get_logger = lambda: types.SimpleNamespace(info=lambda *a: None)
    return node


def distances_to(x, y, anchors=ANCHORS, h=0.0):
    """Exact distances from the tag at (x, y, h) to every anchor."""
    return [math.sqrt((x - ax) ** 2 + (y - ay) ** 2 + (h - az) ** 2) for ax, ay, az in map(xyz, anchors)]


class TestGetCoordinates(unittest.TestCase):

    def test_exact_distances_give_the_true_position(self):
        node = make_node()
        for x, y in [(2.0, 0.0), (1.0, 1.0), (-1.5, 0.3), (0.0, -2.0), (5.0, 3.0), (0.1, 0.1)]:
            with self.subTest(tag=(x, y)):
                pos = node.get_coordinates(distances_to(x, y))
                self.assertIsNotNone(pos)
                self.assertAlmostEqual(pos[0], x, places=6)
                self.assertAlmostEqual(pos[1], y, places=6)

    def test_tag_on_an_anchor(self):
        node = make_node()
        pos = node.get_coordinates(distances_to(ANCHORS[1][0], ANCHORS[1][1]))
        self.assertAlmostEqual(pos[0], ANCHORS[1][0], places=6)
        self.assertAlmostEqual(pos[1], ANCHORS[1][1], places=6)

    def test_anchors_on_one_line_give_none(self):
        line = [(0.0, 0.0), (0.5, 0.0), (1.0, 0.0)]
        node = make_node(line)
        self.assertIsNone(node.get_coordinates(distances_to(2.0, 1.0, line)))

    def test_small_distance_error_gives_small_position_error(self):
        # 2 cm error on one distance must not move a tag 2 m away by more than 20 cm
        node = make_node()
        d = distances_to(2.0, 0.0)
        d[0] += 0.02
        x, y = node.get_coordinates(d)
        self.assertLess(math.hypot(x - 2.0, y - 0.0), 0.2)


class TestHeight(unittest.TestCase):

    def test_exact_distances_with_height_give_the_true_position(self):
        node = make_node(h=0.9)
        pos = node.get_coordinates(distances_to(2.0, 0.5, h=0.9))
        self.assertAlmostEqual(pos[0], 2.0, places=5)
        self.assertAlmostEqual(pos[1], 0.5, places=5)

    def test_fit_is_better_than_the_linear_solution(self):
        # anchors close together as on the rover, noise as measured (2.5 cm):
        # the least squares fit spreads the errors over all distances, the
        # linear solution fits every distance exactly (also the wrong ones)
        anchors = [(0.52, 0.255), (0.52, -0.255), (-0.52, 0.18)]
        node = make_node(anchors)
        rng = random.Random(5)
        err_lin, err_fit = [], []
        for _ in range(500):
            x, y = rng.uniform(1.0, 5.0), rng.uniform(-2.0, 2.0)
            d = [di + rng.gauss(0, 0.025) for di in distances_to(x, y, anchors)]
            lin, fit = node._trilaterate(d), node.get_coordinates(d)
            if fit is None:                  # dropped by the residual check (rare)
                continue
            err_lin.append(math.hypot(lin[0] - x, lin[1] - y))
            err_fit.append(math.hypot(fit[0] - x, fit[1] - y))
        self.assertLess(sum(err_fit), 0.8 * sum(err_lin))


ROVER = [(0.52, -0.255), (0.52, 0.255), (-0.52, 0.18)]    # anchor_positions x, y of the launch file


class TestResidual(unittest.TestCase):

    def test_one_distance_far_off_drops_the_round(self):
        # NLOS: the signal to anchor 2 went around a body, 0.5 m too long
        node = make_node(ROVER)
        d = distances_to(3.0, 0.5, ROVER)
        d[2] += 0.5
        self.assertIsNone(node.get_coordinates(d))
        self.assertEqual(node._residual_drops, 1)

    def test_normal_rounds_are_kept(self):
        # noise as measured (2.5 cm) plus +-3 cm left of the offsets, tag up
        # to 0.5 m higher or lower than assumed: hardly any round dropped
        node = make_node(ROVER)
        rng = random.Random(11)
        rest = [0.03, -0.03, 0.02]
        for _ in range(1000):
            x, y = rng.uniform(1.0, 6.0), rng.uniform(-2.0, 2.0)
            h = rng.uniform(-0.5, 0.5)
            d = [di + o + rng.gauss(0, 0.025) for di, o in zip(distances_to(x, y, ROVER, h), rest)]
            node.get_coordinates(d)
        self.assertLess(node._residual_drops, 10)                # < 1 %

    def test_log_round_is_kept(self):
        # means of the log (0.68 / 0.74 / 2.00 m) plus the calibrated offsets
        node = make_node(ROVER)
        d = [0.6813 + 0.104, 0.7391 + 0.061, 1.9979 - 0.113]
        x, y = node.get_coordinates(d)
        self.assertAlmostEqual(x, 1.30, delta=0.03)
        # tag on the middle line: front anchors swapped (y mirrored) changes it only by
        # the rear anchor being off the middle (y = 0.18): -0.04 instead of 0.00
        self.assertAlmostEqual(y, 0.0, delta=0.05)


class TestAnchors3D(unittest.TestCase):

    def test_anchors_at_different_heights(self):
        # tag at the height the node calculates with (tag_z): exact
        anchors = [(0.52, 0.255, 0.30), (0.52, -0.255, 0.30), (-0.52, 0.18, 0.60)]
        node = make_node(anchors, h=0.40)
        for x, y in [(2.0, 0.0), (3.0, 1.0), (1.5, -1.0)]:
            with self.subTest(tag=(x, y)):
                pos = node.get_coordinates(distances_to(x, y, anchors, h=0.40))
                self.assertAlmostEqual(pos[0], x, places=5)
                self.assertAlmostEqual(pos[1], y, places=5)
                self.assertAlmostEqual(node._trilaterate(distances_to(x, y, anchors, h=0.40))[0], x, places=5)


class TestTagHeight(unittest.TestCase):

    def test_fixed_height(self):
        self.assertEqual(UwbNode.TAG_HEIGHT, 1.70)

    def test_tag_at_1_70_above_lower_anchors(self):
        anchors = [(0.52, 0.255, 0.50), (0.52, -0.255, 0.50), (-0.52, 0.18, 0.50)]
        node = make_node(anchors, h=UwbNode.TAG_HEIGHT)
        for x, y in [(1.0, 0.0), (2.0, 0.5), (4.0, -1.0), (-2.0, 1.0)]:
            with self.subTest(tag=(x, y)):
                pos = node.get_coordinates(distances_to(x, y, anchors, h=1.70))
                self.assertAlmostEqual(pos[0], x, places=5)
                self.assertAlmostEqual(pos[1], y, places=5)


class TestRounds(unittest.TestCase):
    """_handle_events with scripted events instead of the DW3000s."""

    def run_events(self, events, logs=None, debug_on=True):
        node = make_node(ROVER)
        node.offsets = [0.0, 0.0, 0.0]
        node._publish_period = 0.0
        seen = []
        node.get_coordinates = lambda d: seen.append(list(d))     # record what is computed
        node.uwb_publisher = types.SimpleNamespace(to_filter_frame=lambda pos: None,
                                                   publish_anchors=lambda a: None)
        logs = [] if logs is None else logs
        severity_at = {}

        def log(level):
            def write(text, **k):
                # like rclpy: one call site (line) must always log with the same severity
                caller = sys._getframe(1)
                site = (caller.f_code.co_filename, caller.f_lineno)
                if severity_at.setdefault(site, level) != level:
                    raise ValueError('Logger severity cannot be changed between calls.')
                logs.append((level, text))
            return write
        node.get_logger = lambda: types.SimpleNamespace(
            info=log('info'), debug=log('debug'), warning=log('warning'), error=log('error'),
            is_enabled_for=lambda severity: debug_on)
        queue = list(events) + [None]                # None: the ranging process has ended
        node._handle_events([1, 2, 3], lambda: queue.pop(0))
        return seen

    def test_debug_log_of_the_position(self, debug_on=True):
        node = make_node(ROVER)
        node.offsets = [0.0, 0.0, 0.0]
        node._publish_period = 1e9
        node.get_coordinates = lambda d: (2.0, 0.0)
        node.uwb_publisher = types.SimpleNamespace(
            filter_frame='odom', publish_anchors=lambda a: None, update=lambda g, v: None,
            to_filter_frame=lambda pos: ((5.0, 1.0), (3.0, 1.0)))
        logs = []
        log = lambda level: lambda text, **k: logs.append((level, text))
        node.get_logger = lambda: types.SimpleNamespace(
            info=log('info'), debug=log('debug'), warning=log('warning'), error=log('error'),
            is_enabled_for=lambda severity: debug_on)
        queue = [('range', 0, 0x10, 2.4, ''), ('range', 1, 0x10, 2.4, ''),
                 ('range', 2, 0x10, 3.1, ''), None]
        node._handle_events([1, 2, 3], lambda: queue.pop(0))
        if not debug_on:
            return logs
        self.assertIn(('debug', 'tag base_link (2.00, 0.00) = 2.00 m at +0 deg | odom: tag (5.00, 1.00),'
                                ' filtered (5.00, 1.00), rover (3.00, 1.00) | distances 2.40, 2.40, 3.10 m'),
                      logs)

    def test_no_debug_lines_without_debug(self):
        logs = self.test_debug_log_of_the_position(debug_on=False)
        self.assertFalse([t for level, t in logs if level == 'debug'])
        logs = []
        self.run_events([('range', 0, 0x10, 1.0, ''), ('range', 1, 0x10, 1.1, ''),
                         ('range', 2, 0x10, 1.2, '')], logs, debug_on=False)
        self.assertFalse([t for level, t in logs if level == 'debug'])

    def test_messages_of_the_process(self):
        logs = []
        self.run_events([
            ('log', 'info', 'ranging process 1: real-time priority 80 (SCHED_FIFO)'),
            ('log', 'warning', 'no real-time priority'),     # other severity, same handler
            ('log', 'error', 'x'),
            ('registered', 0, 1, 0x10), ('registered', 1, 2, 0x10), ('registered', 2, 3, 0x10),
            ('text', 1, 0x10, 'Hallo 2'),
            ('stats', 5.0, 1200.0, 30, 3, 15400.0),
            ('error', 'UWB failed: x'),
        ], logs)
        self.assertIn(('warning', 'no real-time priority'), logs)
        self.assertTrue(any(l == 'info' and t.startswith('ready: anchors 0x0001, 0x0002, 0x0003')
                            for l, t in logs))
        self.assertTrue(any('"Hallo 2"' in t for _, t in logs))
        self.assertTrue(any('response slack min 1200 us of 15400 us (30 sends, 3 late)' in t
                            for _, t in logs))
        self.assertIn(('error', 'UWB failed: x'), logs)

    def test_failed_anchor_does_not_mix_rounds(self):
        seen = self.run_events([
            ('range', 0, 0x10, 1.0, ''), ('range', 1, 0x10, 1.1, ''), ('range', 2, 0x10, 1.2, ''),
            ('range', 0, 0x10, None, 'timeout'),                          # round 2: anchor 0 fails
            ('range', 1, 0x10, 2.1, ''), ('range', 2, 0x10, 2.2, ''),
            ('range', 0, 0x10, 3.0, ''), ('range', 1, 0x10, None, 'timeout'),  # round 3: anchor 1 fails
            ('range', 2, 0x10, 3.2, ''),
            ('range', 0, 0x10, 4.0, ''), ('range', 1, 0x10, 4.1, ''), ('range', 2, 0x10, 4.2, ''),
        ])
        # rounds 2 and 3 dropped; before, 2.1 of round 2 ended up in round 3
        self.assertEqual(seen, [[1.0, 1.1, 1.2], [4.0, 4.1, 4.2]])

    def test_failed_last_anchor_ends_the_round(self):
        seen = self.run_events([
            ('range', 0, 0x10, 1.0, ''), ('range', 1, 0x10, 1.1, ''),
            ('range', 2, 0x10, None, 'timeout'),                          # round 1: last anchor fails
            ('range', 2, 0x10, 2.2, ''),                                  # round 2: 0 and 1 missed
            ('range', 0, 0x10, 3.0, ''), ('range', 1, 0x10, 3.1, ''), ('range', 2, 0x10, 3.2, ''),
        ])
        self.assertEqual(seen, [[3.0, 3.1, 3.2]])


DT = 0.1    # time between two rounds in the tests, s (~10 rounds/s)


def run_filter(node, points, dt=DT):
    """Feed points into node.kalman, DT apart -> list of filtered (x, y)."""
    return [node.kalman(p, i * dt) for i, p in enumerate(points)]


class TestKalman(unittest.TestCase):

    def test_first_point_is_returned(self):
        node = make_node()
        self.assertEqual(node.kalman((1.0, 2.0), 0.0), (1.0, 2.0))

    def test_constant_points_stay_unchanged(self):
        node = make_node()
        x, y = run_filter(node, [(1.5, -0.7)] * 20)[-1]
        self.assertAlmostEqual(x, 1.5)
        self.assertAlmostEqual(y, -0.7)

    def test_noise_is_reduced(self):
        # noisy points around a fixed position, filter keeps running:
        # the filtered results must scatter less than the single points
        node = make_node()
        rng = random.Random(42)
        true_x, true_y, noise = 2.0, 0.5, 0.1
        points = [(true_x + rng.gauss(0, noise), true_y + rng.gauss(0, noise)) for _ in range(2000)]
        out = run_filter(node, points)[100:]            # after the start
        raw_rms = math.sqrt(sum((p[0] - true_x) ** 2 + (p[1] - true_y) ** 2
                                for p in points[100:]) / len(out))
        filtered_rms = math.sqrt(sum((p[0] - true_x) ** 2 + (p[1] - true_y) ** 2
                                     for p in out) / len(out))
        print('\n  noise %.2f m: raw rms %.3f m, filtered rms %.3f m'
              % (noise, raw_rms, filtered_rms))
        self.assertLess(filtered_rms, 0.75 * raw_rms)

    def test_follows_a_moving_tag(self):
        # tag walks 1.4 m/s along x: the velocity model keeps up, no lag
        node = make_node()
        points = [(1.0 + 1.4 * i * DT, 0.0) for i in range(100)]
        x, _ = run_filter(node, points)[-1]
        self.assertAlmostEqual(x, points[-1][0], delta=0.05)

    def test_stops_when_the_tag_stops(self):
        # walks, then stands: the estimate must not run on with the old speed
        node = make_node()
        points = [(1.0 + 1.4 * i * DT, 0.0) for i in range(30)]
        points += [points[-1]] * 30
        x, _ = run_filter(node, points)[-1]
        self.assertAlmostEqual(x, points[-1][0], delta=0.05)

    def test_moving_noisy_tag_better_than_without_speed(self):
        # walking 1.4 m/s with noise 0.13 m: error clearly below the noise
        node = make_node()
        rng = random.Random(4)
        truth = [(1.0 + 1.4 * i * DT, 0.5) for i in range(200)]
        points = [(x + rng.gauss(0, 0.13), y + rng.gauss(0, 0.13)) for x, y in truth]
        out = run_filter(node, points)
        err = [math.hypot(o[0] - p[0], o[1] - p[1]) for o, p in zip(out[20:], truth[20:])]
        self.assertLess(sum(err) / len(err), 0.12)

    def test_long_gap_trusts_the_new_point(self):
        # no point for 30 s (e.g. tag lost): the next point counts almost fully
        node = make_node()
        run_filter(node, [(0.0, 0.0)] * 20)
        x, y = node.kalman((3.0, 1.0), 20 * DT + 30.0)
        self.assertGreater(x, 2.9)
        self.assertGreater(y, 0.95)

    def test_outlier_is_dropped(self):
        # one point kilometres away (bad distance) must not move the estimate
        node = make_node()
        run_filter(node, [(1.0, 1.0)] * 20)
        x, y = node.kalman((3.5e10, 6.6e10), 20 * DT)
        self.assertAlmostEqual(x, 1.0)
        self.assertAlmostEqual(y, 1.0)

    def test_starts_over_after_many_outliers(self):
        # the tag really is somewhere else: after GATE_MAX_DROPS points there the filter follows
        node = make_node()
        run_filter(node, [(0.0, 0.0)] * 20)
        for i in range(UwbNode.GATE_MAX_DROPS):
            x, y = node.kalman((10.0, 0.0), (20 + i) * DT)
        self.assertAlmostEqual(x, 10.0)


class TestHampel(unittest.TestCase):

    def make(self):
        node = make_node(ROVER)
        node._history = [collections.deque(maxlen=UwbNode.HAMPEL_WINDOW) for _ in ROVER]
        return node

    def test_single_jump_is_replaced(self):
        node = self.make()
        rng = random.Random(2)
        for _ in range(10):
            node.hampel(0, 2.0 + rng.gauss(0, 0.025))
        self.assertAlmostEqual(node.hampel(0, 2.8), 2.0, delta=0.05)   # reflection: +0.8 m
        self.assertEqual(node._hampel_fixes, 1)

    def test_normal_noise_passes_unchanged(self):
        node = self.make()
        rng = random.Random(3)
        for _ in range(500):
            d = 2.0 + rng.gauss(0, 0.025)
            self.assertEqual(node.hampel(1, d), d)
        self.assertEqual(node._hampel_fixes, 0)

    def test_walking_tag_passes_unchanged(self):
        # walks away and back at 1.4 m/s, 10 rounds/s, with noise: nothing replaced
        node = self.make()
        rng = random.Random(4)
        for i in range(400):
            k = i % 80
            d = 1.0 + 0.14 * (k if k < 40 else 80 - k) + rng.gauss(0, 0.025)
            node.hampel(2, d)
        self.assertEqual(node._hampel_fixes, 0)

    def test_real_change_is_followed(self):
        # tag really moved 1 m: after half the window the new value counts
        node = self.make()
        for _ in range(10):
            node.hampel(0, 2.0)
        out = [node.hampel(0, 3.0) for _ in range(UwbNode.HAMPEL_WINDOW)]
        self.assertEqual(out[-1], 3.0)

    def test_anchors_are_filtered_separately(self):
        node = self.make()
        for _ in range(10):
            node.hampel(0, 2.0)
        self.assertEqual(node.hampel(1, 5.0), 5.0)


class TestTrilaterationAndFilter(unittest.TestCase):

    def test_noisy_distances_end_up_near_the_true_position(self):
        # whole chain as in the node: noisy distances -> get_coordinates -> kalman
        node = make_node(h=0.8)
        rng = random.Random(7)
        true_x, true_y = 1.5, 0.5
        for i in range(50):
            d = [di + rng.gauss(0, 0.02) for di in distances_to(true_x, true_y, h=0.8)]
            x, y = node.kalman(node.get_coordinates(d), i * DT)
        print('\n  tag at (%.2f, %.2f) -> filtered (%.2f, %.2f)' % (true_x, true_y, x, y))
        self.assertLess(math.hypot(x - true_x, y - true_y), 0.15)


class TestGoalOffset(unittest.TestCase):
    """publish_goal: the goal lies goal_offset before the tag, towards the vehicle."""

    def setUp(self):
        from uwb_package import uwb_publisher
        self._module = uwb_publisher
        self._pose_stamped = uwb_publisher.PoseStamped
        # stand-in message, works with and without ROS
        uwb_publisher.PoseStamped = lambda: types.SimpleNamespace(
            header=types.SimpleNamespace(frame_id='', stamp=None),
            pose=types.SimpleNamespace(position=types.SimpleNamespace(x=0.0, y=0.0, z=0.0),
                                       orientation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)))

    def tearDown(self):
        self._module.PoseStamped = self._pose_stamped

    def make_publisher(self, goal_offset=1.0, goal_stop_distance=1.85):
        pub = self._module.UwbPublisher.__new__(self._module.UwbPublisher)  # no ROS
        pub.sent = []
        pub._node = types.SimpleNamespace(
            get_clock=lambda: types.SimpleNamespace(
                now=lambda: types.SimpleNamespace(to_msg=lambda: None)),
            get_logger=lambda: types.SimpleNamespace(debug=lambda *a: None))
        pub._goal_pub = types.SimpleNamespace(publish=pub.sent.append)
        pub._goal_frame = pub._filter_frame = 'map'            # same frame: no TF needed
        pub._state = 'navigate'
        pub._goal_min_move, pub._goal_stop_distance = 0.3, goal_stop_distance
        pub._goal_offset, pub._goal_last = goal_offset, None
        pub._nav_client = None                               # no navigation
        return pub

    def test_goal_before_the_tag(self):
        pub = self.make_publisher()
        self.assertTrue(pub.publish_goal((3.0, 4.0), (0.0, 0.0)))   # 5 m away
        p = pub.sent[-1].pose.position
        self.assertAlmostEqual(p.x, 2.4)
        self.assertAlmostEqual(p.y, 3.2)
        self.assertAlmostEqual(math.hypot(3.0 - p.x, 4.0 - p.y), 1.0)

    def test_orientation_points_to_the_tag(self):
        pub = self.make_publisher()
        pub.publish_goal((2.0, 5.0), (2.0, 1.0))                     # straight +y
        o = pub.sent[-1].pose.orientation
        self.assertAlmostEqual(2.0 * math.atan2(o.z, o.w), math.pi / 2)

    def test_min_move_counts_the_tag_not_the_goal(self):
        pub = self.make_publisher()
        pub.publish_goal((5.0, 0.0), (0.0, 0.0))
        self.assertFalse(pub.publish_goal((5.1, 0.0), (0.0, 0.0)))   # tag moved 0.1 m
        self.assertTrue(pub.publish_goal((5.4, 0.0), (0.0, 0.0)))    # 0.4 m

    def test_never_behind_the_vehicle(self):
        pub = self.make_publisher(goal_offset=3.0, goal_stop_distance=0.0)
        pub.publish_goal((2.0, 0.0), (0.0, 0.0))
        p = pub.sent[-1].pose.position
        self.assertAlmostEqual(p.x, 0.0)
        self.assertAlmostEqual(p.y, 0.0)

    def test_no_goal_within_stop_distance(self):
        pub = self.make_publisher()
        self.assertFalse(pub.publish_goal((1.5, 0.0), (0.0, 0.0)))
        self.assertEqual(pub.sent, [])


class FakeFuture:
    def __init__(self, value=None):
        self.value, self.callbacks = value, []

    def add_done_callback(self, cb):
        self.callbacks.append(cb)

    def result(self):
        return self.value

    def resolve(self, value):
        self.value = value
        for cb in self.callbacks:
            cb(self)


class FakeHandle:
    def __init__(self):
        self.accepted, self.canceled = True, False
        self.result_future = FakeFuture()

    def get_result_async(self):
        return self.result_future

    def cancel_goal_async(self):
        self.canceled = True
        return FakeFuture()

    def finish(self, status=5, error_code=0):
        """the server ends the goal (5 = canceled, 6 = aborted)"""
        self.result_future.resolve(types.SimpleNamespace(
            status=status, result=types.SimpleNamespace(error_code=error_code, error_msg='')))


class FakeClient:
    """ActionClient stand-in: every goal is accepted at once."""
    def __init__(self):
        self.handles = []

    def server_is_ready(self):
        return True

    def send_goal_async(self, goal):
        handle = FakeHandle()
        self.handles.append(handle)
        future = FakeFuture()
        future.add_done_callback = lambda cb: cb(types.SimpleNamespace(result=lambda: handle))
        return future


def grid(cells, frame='map', res=0.1, origin=(-5.0, -5.0), size=100):
    """OccupancyGrid stand-in, size x size cells; cells: {(x, y) in m: value}"""
    data = [0] * (size * size)
    for (x, y), v in cells.items():
        data[int((y - origin[1]) / res) * size + int((x - origin[0]) / res)] = v
    return types.SimpleNamespace(
        header=types.SimpleNamespace(frame_id=frame),
        info=types.SimpleNamespace(resolution=res, width=size, height=size,
                                   origin=types.SimpleNamespace(position=types.SimpleNamespace(x=origin[0], y=origin[1]))),
        data=data)


class TestFollowing(unittest.TestCase):
    """follow_mode hybrid: Following Server while the way is free, planner when blocked."""

    def setUp(self):
        from uwb_package import uwb_publisher
        self._module = uwb_publisher
        self._saved = uwb_publisher.PoseStamped, uwb_publisher.time.monotonic
        uwb_publisher.PoseStamped = lambda: types.SimpleNamespace(
            header=types.SimpleNamespace(frame_id='', stamp=None),
            pose=types.SimpleNamespace(position=types.SimpleNamespace(x=0.0, y=0.0, z=0.0),
                                       orientation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)))
        self.now = 100.0
        uwb_publisher.time.monotonic = lambda: self.now

    def tearDown(self):
        self._module.PoseStamped, self._module.time.monotonic = self._saved

    def make(self, mode='hybrid'):
        import threading as th
        UwbPublisher = self._module.UwbPublisher
        pub = UwbPublisher.__new__(UwbPublisher)             # no ROS
        self.logs = []
        log = lambda *a, **k: self.logs.append(a[0] if a else '')
        pub._node = types.SimpleNamespace(
            get_clock=lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(
                to_msg=lambda: types.SimpleNamespace(sec=int(self.now), nanosec=0))),
            get_logger=lambda: types.SimpleNamespace(debug=log, info=log, warning=log, error=log))
        pub.tag_poses, pub.goals = [], []
        pub._tag_pose_pub = types.SimpleNamespace(publish=pub.tag_poses.append)
        pub._goal_pub = types.SimpleNamespace(publish=pub.goals.append)
        pub._goal_frame = pub._filter_frame = 'map'
        pub._tag_pose_topic = '/uwb/tag_pose'
        pub._goal_min_move, pub._goal_stop_distance, pub._goal_offset, pub._goal_last = 0.3, 1.85, 1.0, None
        pub._nav_lock = th.Lock()
        pub._nav_client, pub._fol_client = FakeClient(), FakeClient()
        pub._NavigateToPose = types.SimpleNamespace(Goal=lambda: types.SimpleNamespace(pose=None, behavior_tree=''))
        pub._FollowObject = types.SimpleNamespace(Goal=lambda: types.SimpleNamespace(pose_topic='', tracked_frame=''))
        pub._nav_bt = 'follow_tag.xml'
        pub._nav_goal = pub._fol_goal = None
        pub._nav_pending = pub._fol_pending = pub._nav_closed = False
        pub._nav_ended = pub._fol_ended = -math.inf
        pub._fol_error = 0
        pub._mode = mode
        pub._state = 'navigate' if mode == 'navigate' else 'follow'
        pub._nav_enabled = mode == 'navigate'
        pub._tag_clearance, pub._free_time, pub._stuck_time, pub._follow_distance = 0.8, 1.5, 3.0, 1.7
        pub._free_since, pub._track, pub._costmap = None, collections.deque(), grid({})
        return pub

    def step(self, pub, tag=(4.0, 0.0), vehicle=(0.0, 0.0), dt=0.1):
        self.now += dt
        pub.update(tag, vehicle)

    # --- way check ---------------------------------------------------------

    def test_free_line(self):
        pub = self.make()
        self.assertFalse(pub.path_blocked((4.0, 0.0), (0.0, 0.0)))

    def test_obstacle_on_the_line_blocks(self):
        pub = self.make()
        pub._costmap = grid({(2.0, 0.0): 100})
        self.assertTrue(pub.path_blocked((4.0, 0.0), (0.0, 0.0)))

    def test_inflation_below_inscribed_does_not_block(self):
        pub = self.make()
        pub._costmap = grid({(2.0, 0.0): 60})
        self.assertFalse(pub.path_blocked((4.0, 0.0), (0.0, 0.0)))

    def test_person_at_the_tag_does_not_block(self):
        # the legs of the person (0.3 m before the tag) are inside tag_clearance
        pub = self.make()
        pub._costmap = grid({(3.75, 0.0): 100, (3.95, 0.05): 100})
        self.assertFalse(pub.path_blocked((4.0, 0.0), (0.0, 0.0)))

    def test_obstacle_beside_the_line_does_not_block(self):
        pub = self.make()
        pub._costmap = grid({(2.0, 1.0): 100})
        self.assertFalse(pub.path_blocked((4.0, 0.0), (0.0, 0.0)))

    def test_no_costmap_is_unknown(self):
        pub = self.make()
        pub._costmap = None
        self.assertIsNone(pub.path_blocked((4.0, 0.0), (0.0, 0.0)))

    # --- switching ---------------------------------------------------------

    def test_follows_while_free(self):
        pub = self.make()
        for _ in range(20):
            self.step(pub)
        self.assertEqual(len(pub._fol_client.handles), 1)       # started once
        self.assertEqual(pub._fol_client.handles[0].canceled, False)
        self.assertEqual(pub._nav_client.handles, [])           # no NavigateToPose
        self.assertEqual(len(pub.tag_poses), 20)                # tag every round
        self.assertEqual(pub.goals, [])

    def test_blocked_switches_to_the_planner_and_back(self):
        pub = self.make()
        self.step(pub)
        follow = pub._fol_client.handles[0]
        pub._costmap = grid({(2.0, 0.0): 100})                  # shelf in between
        self.step(pub)
        self.assertEqual(pub._state, 'navigate')
        self.assertTrue(follow.canceled)
        self.assertEqual(pub._nav_client.handles, [])           # not before following has ended
        follow.finish(status=5)                                 # server confirms the cancel
        self.step(pub)
        self.assertEqual(len(pub._nav_client.handles), 1)       # NavigateToPose at once
        nav = pub._nav_client.handles[0]
        pub._costmap = grid({})                                 # way free again
        for _ in range(10):                                     # 1.0 s: not yet
            self.step(pub)
        self.assertEqual(pub._state, 'navigate')
        for _ in range(7):                                      # 1.7 s > free_time 1.5 s
            self.step(pub)
        self.assertEqual(pub._state, 'follow')
        self.assertTrue(nav.canceled)
        self.assertEqual(len(pub._fol_client.handles), 1)       # waits for the navigation to end
        nav.finish(status=5)
        self.now += pub.NAV_RETRY
        self.step(pub)
        self.assertEqual(len(pub._fol_client.handles), 2)       # following again

    def test_short_gap_in_the_obstacle_does_not_switch_back(self):
        pub = self.make()
        pub._state, pub._nav_enabled = 'navigate', True
        blocked, free = grid({(2.0, 0.0): 100}), grid({})
        for k in range(40):                                     # free 1 of 4 rounds
            pub._costmap = free if k % 4 == 0 else blocked
            self.step(pub)
        self.assertEqual(pub._state, 'navigate')

    def test_failed_to_control_switches_to_the_planner(self):
        pub = self.make()
        self.step(pub)
        pub._fol_client.handles[0].finish(status=6, error_code=903)
        self.step(pub)
        self.assertEqual(pub._state, 'navigate')

    def test_lost_tag_restarts_following(self):
        pub = self.make()
        self.step(pub)
        pub._fol_client.handles[0].finish(status=6, error_code=902)   # FAILED_TO_DETECT_OBJECT
        self.step(pub)
        self.assertEqual(pub._state, 'follow')
        self.now += pub.NAV_RETRY
        self.step(pub)
        self.assertEqual(len(pub._fol_client.handles), 2)

    def test_stuck_switches_to_the_planner(self):
        # obstacle beside the line, collision monitor holds the rover: tag far, no movement
        pub = self.make()
        for _ in range(25):                                     # 2.5 s
            self.step(pub, tag=(4.0, 0.0), vehicle=(0.0, 0.0))
        self.assertEqual(pub._state, 'follow')
        for _ in range(5):                                      # 3.0 s
            self.step(pub, tag=(4.0, 0.0), vehicle=(0.0, 0.0))
        self.assertEqual(pub._state, 'navigate')

    def test_standing_close_is_not_stuck(self):
        pub = self.make()
        for _ in range(60):
            self.step(pub, tag=(1.8, 0.0), vehicle=(0.0, 0.0))  # person at desired_distance
        self.assertEqual(pub._state, 'follow')

    def test_navigate_mode_never_follows(self):
        pub = self.make('navigate')
        for _ in range(10):
            self.step(pub)
        self.assertEqual(pub._fol_client.handles, [])

    def test_no_navigate_goals_while_following(self):
        pub = self.make()
        self.step(pub)
        self.assertFalse(pub.publish_goal((4.0, 0.0), (0.0, 0.0)))
        self.assertEqual(pub.goals, [])

    def test_shutdown_cancels_following(self):
        pub = self.make()
        self.step(pub)
        saved = self._module.rclpy.spin_until_future_complete \
            if hasattr(self._module.rclpy, 'spin_until_future_complete') else None
        self._module.rclpy.spin_until_future_complete = lambda *a, **k: None
        try:
            pub.cancel_navigation()
        finally:
            if saved is None:
                del self._module.rclpy.spin_until_future_complete
            else:
                self._module.rclpy.spin_until_future_complete = saved
        self.assertTrue(pub._fol_client.handles[0].canceled)


class TestOdometry(unittest.TestCase):
    """to_filter_frame with the pose of the vehicle from the odometry topic."""

    def make(self, odom, tf=False):
        from uwb_package.uwb_publisher import UwbPublisher
        pub = UwbPublisher.__new__(UwbPublisher)             # no ROS
        pub._filter_frame = 'odom'
        pub._odom = odom
        warnings = []
        pub._node = types.SimpleNamespace(get_logger=lambda: types.SimpleNamespace(
            warning=lambda text, **k: warnings.append(text)))
        pub._tf_buffer = None
        rclpy_mod = sys.modules['rclpy']
        if not hasattr(rclpy_mod, 'time'):                  # stand-in without ROS
            rclpy_mod.time = sys.modules['rclpy.time']
        if tf:      # TF: vehicle at (10, 0), not rotated
            t = types.SimpleNamespace(transform=types.SimpleNamespace(
                translation=types.SimpleNamespace(x=10.0, y=0.0),
                rotation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)))
            pub._tf_buffer = types.SimpleNamespace(lookup_transform=lambda *a: t)
        return pub, warnings

    def on_odom(self, pub, x, y, yaw, frame='odom', child='base_link'):
        pose = types.SimpleNamespace(
            position=types.SimpleNamespace(x=x, y=y),
            orientation=types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)))
        pub._on_odom(types.SimpleNamespace(header=types.SimpleNamespace(frame_id=frame),
                                           child_frame_id=child,
                                           pose=types.SimpleNamespace(pose=pose)))

    def test_tag_from_odometry(self):
        pub, _ = self.make(None)
        self.on_odom(pub, 1.0, 2.0, math.pi / 2)              # rover at (1, 2), facing +y
        tag, vehicle = pub.to_filter_frame((2.0, 0.5))        # 2 m ahead, 0.5 m left
        self.assertAlmostEqual(tag[0], 0.5)
        self.assertAlmostEqual(tag[1], 4.0)
        self.assertEqual(vehicle, (1.0, 2.0))

    def test_no_odometry_no_tf_drops(self):
        pub, warnings = self.make(None)
        self.assertIsNone(pub.to_filter_frame((2.0, 0.0)))
        self.assertIn('none yet', warnings[0])

    def test_old_odometry_dropped(self):
        pub, warnings = self.make(None)
        self.on_odom(pub, 1.0, 2.0, 0.0)
        pub._odom = pub._odom[:3] + (pub._odom[3] - 1.0,) + pub._odom[4:]   # 1 s old
        self.assertIsNone(pub.to_filter_frame((2.0, 0.0)))
        self.assertIn('s old', warnings[0])

    def test_other_frame_falls_back_to_tf(self):
        pub, _ = self.make(None, tf=True)
        self.on_odom(pub, 1.0, 2.0, 0.0, frame='map')         # not filter_frame
        tag, vehicle = pub.to_filter_frame((2.0, 0.0))
        self.assertEqual((tag, vehicle), ((12.0, 0.0), (10.0, 0.0)))


class TestChain(unittest.TestCase):
    """
    Whole chain base_link -> odom: a tag at a known place in odom, the rover
    somewhere in odom, turned; distances from the real anchors (ROVER) ->
    get_coordinates (base_link) -> to_filter_frame with the odometry (odom)
    must give the tag back.
    """

    def test_tag_back_in_odom(self):
        from uwb_package.uwb_publisher import UwbPublisher
        node = make_node(ROVER)
        pub = UwbPublisher.__new__(UwbPublisher)
        pub._filter_frame, pub._tf_buffer = 'odom', None
        for rx, ry, yaw in [(0.0, 0.0, 0.0), (3.0, -1.0, math.pi / 2), (-2.0, 4.0, 2.5), (1.0, 1.0, -2.0)]:
            pub._odom = (rx, ry, yaw, time.monotonic(), 'odom', 'base_link')
            for tx, ty in [(rx + 2.0, ry + 0.5), (rx - 1.0, ry + 3.0), (rx + 0.3, ry - 4.0)]:
                with self.subTest(rover=(rx, ry, yaw), tag=(tx, ty)):
                    # where the tag is relative to the rover (base_link: x ahead, y left)
                    c, s = math.cos(yaw), math.sin(yaw)
                    bx, by = c * (tx - rx) + s * (ty - ry), -s * (tx - rx) + c * (ty - ry)
                    pos = node.get_coordinates(distances_to(bx, by, ROVER))
                    tag, vehicle = pub.to_filter_frame(pos)
                    self.assertAlmostEqual(tag[0], tx, places=6)
                    self.assertAlmostEqual(tag[1], ty, places=6)
                    self.assertEqual(vehicle, (rx, ry))


if __name__ == '__main__':
    unittest.main(verbosity=2)
