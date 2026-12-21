"""
Loop: the rover drives a fixed round of checkpoints again and again.

Every checkpoint is sent to Nav2 as NavigateToPose (the same way as the
uwb_node does it), so planner, obstacle avoidance and collision monitor work
as usual. After the last checkpoint it starts again with the first one.

    ros2 launch controller_package loop.launch.py                 # drive the loop
    ros2 launch controller_package loop.launch.py record:=true    # place checkpoints
    ros2 launch controller_package rover_control.launch.py        # controlled by the web page

Placing checkpoints (record:=true): in RViz use the tool "Publish Point" and
click on the map. Every click is appended and the file is saved at once
(clear:=true starts with an empty list). The rover does not move meanwhile.

Remote control (web page, mode_manager): with autostart:=false the node
waits for "start" on loop/command. Checkpoints can be replaced at any time
with loop/set_checkpoints; they are saved to points_file at once. While
driving, the loop then starts again with the first checkpoint.

Do not run together with uwb_package: both send NavigateToPose and the newer
goal replaces the other one (mode_manager makes sure only one runs).

Checkpoint file (YAML):
    frame_id: map
    wait: 2.0                     # default seconds to stand at a checkpoint
    points:
      - {name: Kasse, x: 1.20, y: -0.50, yaw: 1.57, wait: 5.0}
      - {x: 4.00, y: 2.00}        # without yaw: facing the next checkpoint

Topics (out):
    loop/checkpoints       geometry_msgs/PoseArray  all checkpoints (latched)
    loop/checkpoints_json  std_msgs/String  same with names/waits + running/index (latched, JSON)
    loop/current           geometry_msgs/PoseStamped  checkpoint driven to now (latched)
    loop/status            std_msgs/String  e.g. "driving to 2/5 (Kasse)" (latched)
Topics (in):
    loop/command           std_msgs/String  "start" | "stop" | "restart"
    loop/set_checkpoints   std_msgs/String  JSON {"points": [{"name", "x", "y", "yaw"?, "wait"?}, ...],
                                            "wait"?: default wait}
    clicked_point          geometry_msgs/PointStamped  only with record:=true
"""

import json
import math
import os
import signal

import yaml

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose, PoseArray, PointStamped, PoseStamped
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


def quaternion(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def optional_float(value):
    return None if value is None else float(value)


class LoopNode(Node):

    def __init__(self):
        super().__init__('loop_node')
        self.declare_parameter('points_file', os.path.expanduser('~/Shoprover/config/loop_points.yaml'))
        self.declare_parameter('record', False)       # place checkpoints instead of driving
        self.declare_parameter('clear', False)        # record: start with an empty list
        self.declare_parameter('autostart', True)     # false: wait for "start" on loop/command
        self.declare_parameter('start_index', 0)      # first checkpoint (0-based)
        self.declare_parameter('laps', 0)             # 0 = endless
        self.declare_parameter('retry_delay', 3.0)    # s before retrying a failed checkpoint
        self.declare_parameter('max_retries', 2)      # then skip to the next checkpoint
        self.declare_parameter('action_name', 'navigate_to_pose')
        self.declare_parameter('behavior_tree', '')   # empty = default BT of bt_navigator

        self.file = self.get_parameter('points_file').value
        self.record = self.get_parameter('record').value
        self.frame_id, self.default_wait, self.points = 'map', 0.0, []
        if not (self.record and self.get_parameter('clear').value):
            self.load()

        self.running = False
        self.index = 0
        self.laps_wanted = self.get_parameter('laps').value
        self.laps_done = 0
        self.retries = 0
        self.goal_handle = None
        self.timer = None
        self.run_id = 0               # changes on start/stop: answers of older goals are ignored
        self.last_feedback_log = 0.0

        self.pub_points = self.create_publisher(PoseArray, 'loop/checkpoints', LATCHED)
        self.pub_json = self.create_publisher(String, 'loop/checkpoints_json', LATCHED)
        self.pub_current = self.create_publisher(PoseStamped, 'loop/current', LATCHED)
        self.pub_status = self.create_publisher(String, 'loop/status', LATCHED)
        self.create_subscription(String, 'loop/set_checkpoints', self.on_set_checkpoints, 10)
        self.publish_points()

        if self.record:
            self.create_subscription(PointStamped, 'clicked_point', self.on_click, 10)
            self.status(f'recording: click "Publish Point" in RViz, saving to {self.file} '
                        f'({len(self.points)} checkpoints so far)')
            return

        self.nav = ActionClient(self, NavigateToPose, self.get_parameter('action_name').value)
        self.create_subscription(String, 'loop/command', self.on_command, 10)
        if self.get_parameter('autostart').value:
            self.begin(self.get_parameter('start_index').value)
        else:
            self.status(f'stopped, {len(self.points)} checkpoints loaded')

    # ------------------------------------------------------------ file
    def load(self):
        if not os.path.isfile(self.file):
            self.get_logger().warn(f'{self.file} not found, starting without checkpoints')
            return
        with open(self.file, encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
        self.frame_id = data.get('frame_id', 'map')
        self.default_wait = float(data.get('wait', 0.0))
        self.points = self.parse_points(data.get('points') or [])

    @staticmethod
    def parse_points(raw):
        return [{'name': str(p.get('name') or f'P{i + 1}'),
                 'x': float(p['x']), 'y': float(p['y']),
                 'yaw': optional_float(p.get('yaw')),
                 'wait': optional_float(p.get('wait'))}
                for i, p in enumerate(raw)]

    def save(self):
        points = []
        for p in self.points:
            entry = {'name': p['name'], 'x': round(p['x'], 3), 'y': round(p['y'], 3)}
            if p['yaw'] is not None:
                entry['yaw'] = round(p['yaw'], 3)
            if p['wait'] is not None:
                entry['wait'] = p['wait']
            points.append(entry)
        os.makedirs(os.path.dirname(os.path.abspath(self.file)), exist_ok=True)
        with open(self.file, 'w', encoding='utf-8') as f:
            f.write('# Checkpoints for controller_package loop_node (loop.launch.py)\n'
                    '# yaw in rad (omitted: facing the next checkpoint), wait in s\n')
            yaml.safe_dump({'frame_id': self.frame_id, 'wait': self.default_wait, 'points': points},
                           f, sort_keys=False, allow_unicode=True, default_flow_style=None)

    def on_click(self, msg):
        if msg.header.frame_id and msg.header.frame_id != self.frame_id:
            self.get_logger().warn(f'point in {msg.header.frame_id} ignored, expected {self.frame_id}')
            return
        name = f'P{len(self.points) + 1}'
        self.points.append({'name': name, 'x': msg.point.x, 'y': msg.point.y,
                            'yaw': None, 'wait': None})
        self.save()
        self.publish_points()
        self.status(f'recording: {name} at ({msg.point.x:.2f}, {msg.point.y:.2f}) saved, '
                    f'{len(self.points)} checkpoints')

    def on_set_checkpoints(self, msg):
        try:
            data = json.loads(msg.data)
            points = self.parse_points(data.get('points') or [])
            if 'wait' in data:
                self.default_wait = float(data['wait'])
        except (ValueError, KeyError, TypeError, AttributeError) as e:
            self.get_logger().error(f'loop/set_checkpoints ignored: {e}')
            return
        self.points = points
        self.save()
        self.publish_points()
        self.get_logger().info(f'{len(points)} checkpoints received and saved to {self.file}')
        if self.record:
            return
        if self.running:
            self.begin(0)          # the old index may not exist any more
        else:
            self.status(f'stopped, {len(self.points)} checkpoints saved')

    # ------------------------------------------------------------ helpers
    def status(self, text):
        self.get_logger().info(text)
        self.pub_status.publish(String(data=text))
        self.publish_json()

    def later(self, seconds, callback):
        """One-shot timer (replaces a pending one)."""
        self.cancel_timer()

        def fire():
            self.cancel_timer()
            callback()
        self.timer = self.create_timer(max(seconds, 0.01), fire)

    def cancel_timer(self):
        if self.timer is not None:
            self.timer.cancel()
            self.timer = None

    def yaw_at(self, i):
        p = self.points[i]
        if p['yaw'] is not None:
            return p['yaw']
        n = self.points[(i + 1) % len(self.points)]
        return math.atan2(n['y'] - p['y'], n['x'] - p['x'])

    def pose(self, i):
        p = self.points[i]
        ps = PoseStamped()
        ps.header.frame_id = self.frame_id
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = p['x'], p['y']
        (ps.pose.orientation.x, ps.pose.orientation.y,
         ps.pose.orientation.z, ps.pose.orientation.w) = quaternion(self.yaw_at(i))
        return ps

    def publish_points(self):
        msg = PoseArray()
        msg.header.frame_id = self.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        for i in range(len(self.points)):
            pose = Pose()
            pose.position.x, pose.position.y = self.points[i]['x'], self.points[i]['y']
            (pose.orientation.x, pose.orientation.y,
             pose.orientation.z, pose.orientation.w) = quaternion(self.yaw_at(i))
            msg.poses.append(pose)
        self.pub_points.publish(msg)
        self.publish_json()

    def publish_json(self):
        data = {'frame_id': self.frame_id, 'wait': self.default_wait, 'points': self.points,
                'running': self.running, 'index': self.index if self.running else None,
                'record': self.record, 'file': self.file}
        self.pub_json.publish(String(data=json.dumps(data)))

    def label(self, i):
        return f'{i + 1}/{len(self.points)} ({self.points[i]["name"]})'

    # ------------------------------------------------------------ commands
    def on_command(self, msg):
        command = msg.data.strip().lower()
        if command in ('start', 'restart'):
            if self.running and command == 'start':
                return
            self.begin(0)
        elif command == 'stop':
            self.halt('stopped')
        else:
            self.get_logger().warn(f'unknown loop/command "{msg.data}" (start, stop, restart)')

    def begin(self, index):
        """(Re)start the loop at checkpoint index."""
        self.cancel_goal()
        self.cancel_timer()
        self.run_id += 1
        if len(self.points) < 2:
            self.running = False
            self.status(f'error: {len(self.points)} checkpoint(s), at least 2 needed')
            return
        self.running = True
        self.index = index % len(self.points)
        self.laps_done = 0
        self.retries = 0
        self.status(f'{len(self.points)} checkpoints, waiting for Nav2 ...')
        self.later(0.1, self.start)

    def halt(self, text):
        self.run_id += 1
        self.running = False
        self.cancel_timer()
        self.cancel_goal()
        self.status(text)

    def cancel_goal(self):
        if self.goal_handle is not None:
            self.get_logger().info('canceling navigation')
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None

    # ------------------------------------------------------------ driving
    def start(self):
        if not self.nav.server_is_ready():
            self.later(1.0, self.start)
            return
        self.status('Nav2 ready, starting the loop')
        self.send()

    def send(self):
        if not self.running:
            return
        goal = NavigateToPose.Goal()
        goal.pose = self.pose(self.index)
        goal.behavior_tree = self.get_parameter('behavior_tree').value
        self.pub_current.publish(goal.pose)
        self.status(f'driving to {self.label(self.index)}'
                    + (f', attempt {self.retries + 1}' if self.retries else ''))
        run_id = self.run_id
        future = self.nav.send_goal_async(goal, feedback_callback=self.on_feedback)
        future.add_done_callback(lambda f: self.on_accepted(f, run_id))

    def on_accepted(self, future, run_id):
        handle = future.result()
        if run_id != self.run_id:              # stopped or restarted meanwhile
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self.status(f'Nav2 rejected {self.label(self.index)}')
            self.failed()
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f: self.on_result(f, run_id))

    def on_feedback(self, msg):
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self.last_feedback_log > 5.0 and self.running:
            self.last_feedback_log = now
            self.get_logger().info(f'{self.label(self.index)}: '
                                   f'{msg.feedback.distance_remaining:.1f} m left')

    def on_result(self, future, run_id):
        if run_id != self.run_id:
            return
        self.goal_handle = None
        code = future.result().status
        if code == GoalStatus.STATUS_SUCCEEDED:
            self.reached()
        elif code == GoalStatus.STATUS_CANCELED:
            self.status(f'{self.label(self.index)} canceled (another goal?), loop paused '
                        f'{self.get_parameter("retry_delay").value:.0f} s')
            self.failed()
        else:
            self.status(f'{self.label(self.index)} failed (status {code})')
            self.failed()

    def reached(self):
        self.retries = 0
        p = self.points[self.index]
        wait = p['wait'] if p['wait'] is not None else self.default_wait
        self.status(f'reached {self.label(self.index)}' + (f', waiting {wait:g} s' if wait else ''))
        self.later(wait, self.next)

    def failed(self):
        self.retries += 1
        if self.retries > self.get_parameter('max_retries').value:
            self.status(f'skipping {self.label(self.index)}')
            self.retries = 0
            self.later(self.get_parameter('retry_delay').value, self.next)
        else:
            self.later(self.get_parameter('retry_delay').value, self.send)

    def next(self):
        self.index = (self.index + 1) % len(self.points)
        if self.index == 0:
            self.laps_done += 1
            self.get_logger().info(f'lap {self.laps_done} done')
            if self.laps_wanted and self.laps_done >= self.laps_wanted:
                self.running = False
                self.status(f'finished after {self.laps_done} lap(s)')
                return
        self.send()

    def stop(self):
        """Cancel the running goal so the rover stops (called on Ctrl+C)."""
        if not self.record and self.goal_handle is not None:
            self.get_logger().info('canceling navigation')
            future = self.goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)


def main(args=None):
    # own Ctrl+C handling: the context stays valid, so the goal can still be canceled.
    # Started in the background by start.sh, SIGINT arrives ignored and Python raises no
    # KeyboardInterrupt: take Ctrl+C and SIGTERM (systemctl stop) ourselves.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = LoopNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
