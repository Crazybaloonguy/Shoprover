"""
Mode manager: switches the rover between its driving modes at runtime
(from the web page or the command line), so only one of them sends goals.

    ros2 launch controller_package rover_control.launch.py     # mode_manager + loop_node
    ros2 topic pub --once /rover/set_mode std_msgs/String "data: loop"

Modes:
    idle     nothing drives; running Nav2 goals are canceled
    manual   like idle, the web page drives with cmd_vel (joystick)
    loop     loop_node drives its checkpoints ("start"/"stop" on loop/command)
    uwb      follow the person with the UWB tag: uwb_command is started as a
             process of its own (ros2 launch uwb_package uwb.launch.py) and
             ended with Ctrl+C (SIGINT) when the mode is left. "uwb:hybrid",
             "uwb:following" or "uwb:navigate" choose follow_mode.

Every switch first ends the old mode (loop stopped, UWB process ended, all
goals of cancel_actions canceled), then starts the new one.

Topics:
    rover/set_mode  std_msgs/String  in: "idle" | "manual" | "loop" | "uwb[:follow_mode]"
    rover/mode      std_msgs/String  out, latched, JSON:
                    {"mode", "follow_mode", "state": starting|running|stopping|error, "detail", "since"}
    loop/command    std_msgs/String  out, to loop_node

Parameters:
    initial_mode     mode after start (default idle)
    uwb_command      command for the UWB mode, {follow_mode} is replaced
                     (default "ros2 launch uwb_package uwb.launch.py follow_mode:={follow_mode}")
    uwb_follow_mode  default follow_mode (navigate, following, hybrid)
    stop_timeout     s to wait for the UWB process after SIGINT, then SIGTERM/SIGKILL (default 10)
    cancel_actions   actions whose goals are canceled on every switch
                     (default [navigate_to_pose, follow_object])
"""

import json
import os
import shlex
import signal
import subprocess
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions

from action_msgs.srv import CancelGoal
from std_msgs.msg import String

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
MODES = ('idle', 'manual', 'loop', 'uwb')
FOLLOW_MODES = ('navigate', 'following', 'hybrid')


class ModeManager(Node):

    def __init__(self):
        super().__init__('mode_manager')
        self.declare_parameter('initial_mode', 'idle')
        self.declare_parameter('uwb_command',
                               'ros2 launch uwb_package uwb.launch.py follow_mode:={follow_mode}')
        self.declare_parameter('uwb_follow_mode', 'navigate')
        self.declare_parameter('stop_timeout', 10.0)
        self.declare_parameter('cancel_actions', ['navigate_to_pose', 'follow_object'])

        self.mode = 'idle'
        self.follow_mode = self.get_parameter('uwb_follow_mode').value
        self.state, self.detail, self.since = 'running', '', time.time()
        self.proc = None              # UWB process
        self.stop_started = None      # time.monotonic() of SIGINT
        self.pending = None           # (mode, follow_mode) waiting for the UWB process to end

        self.pub_mode = self.create_publisher(String, 'rover/mode', LATCHED)
        self.pub_loop = self.create_publisher(String, 'loop/command', 10)
        self.cancel_clients = [self.create_client(CancelGoal, f'{name}/_action/cancel_goal')
                               for name in self.get_parameter('cancel_actions').value]
        self.create_subscription(String, 'rover/set_mode', self.on_set_mode, 10)
        self.create_timer(0.5, self.tick)
        self.publish()

        initial = self.get_parameter('initial_mode').value
        if initial != 'idle':
            self.request(initial)

    # ------------------------------------------------------------ in/out
    def publish(self):
        data = {'mode': self.mode, 'follow_mode': self.follow_mode, 'state': self.state,
                'detail': self.detail, 'since': self.since}
        self.pub_mode.publish(String(data=json.dumps(data)))

    def set_state(self, state, detail=''):
        self.state, self.detail = state, detail
        self.get_logger().info(f'mode {self.mode}: {state} {detail}'.rstrip())
        self.publish()

    def on_set_mode(self, msg):
        self.request(msg.data)

    # ------------------------------------------------------------ switching
    def request(self, text):
        mode, _, follow = text.strip().lower().partition(':')
        if mode not in MODES:
            self.get_logger().warn(f'unknown mode "{text}", one of {MODES}')
            return
        follow = follow or self.follow_mode
        if follow not in FOLLOW_MODES:
            self.get_logger().warn(f'unknown follow_mode "{follow}", one of {FOLLOW_MODES}')
            return
        if mode == self.mode and self.state in ('running', 'starting') \
                and (mode != 'uwb' or follow == self.follow_mode):
            return
        self.get_logger().info(f'switching {self.mode} -> {mode}')

        # end the old mode
        if self.mode == 'loop':
            self.pub_loop.publish(String(data='stop'))
        self.cancel_goals()
        self.mode, self.follow_mode, self.since = mode, follow, time.time()
        if self.proc is not None:
            self.pending = (mode, follow)
            self.end_process()
            self.set_state('stopping', 'ending the UWB process ...')
            return
        self.enter()

    def enter(self):
        """Start self.mode (the old one has ended)."""
        self.pending = None
        if self.mode == 'loop':
            self.pub_loop.publish(String(data='start'))
            self.set_state('running', 'loop_node started')
        elif self.mode == 'uwb':
            command = self.get_parameter('uwb_command').value.format(follow_mode=self.follow_mode)
            try:
                self.proc = subprocess.Popen(shlex.split(command), start_new_session=True)
            except OSError as e:
                self.proc = None
                self.mode = 'idle'
                self.set_state('error', f'could not start "{command}": {e}')
                return
            self.set_state('starting', f'{command} (pid {self.proc.pid})')
        else:
            self.set_state('running')

    def cancel_goals(self):
        for client in self.cancel_clients:
            if client.service_is_ready():
                client.call_async(CancelGoal.Request())   # empty goal id + stamp 0 = all goals

    def end_process(self):
        if self.proc is None or self.proc.poll() is not None:
            return
        self.stop_started = time.monotonic()
        try:
            os.killpg(self.proc.pid, signal.SIGINT)        # like Ctrl+C: nodes cancel their goals
        except ProcessLookupError:
            pass

    def tick(self):
        if self.proc is None:
            return
        code = self.proc.poll()
        if code is None:
            if self.stop_started is not None:
                waited = time.monotonic() - self.stop_started
                timeout = self.get_parameter('stop_timeout').value
                if waited > timeout:
                    sig = signal.SIGTERM if waited < timeout + 3.0 else signal.SIGKILL
                    try:
                        os.killpg(self.proc.pid, sig)
                    except ProcessLookupError:
                        pass
            elif self.state == 'starting' and time.time() - self.since > 3.0:
                self.set_state('running', f'uwb follow_mode {self.follow_mode}')
            return
        # process has ended
        self.proc, self.stop_started = None, None
        if self.pending is not None:
            self.enter()
        elif self.mode == 'uwb':
            self.mode = 'idle'
            self.cancel_goals()
            self.set_state('error', f'UWB process ended by itself (exit code {code}), see its log')

    def shutdown(self):
        if self.mode == 'loop':
            self.pub_loop.publish(String(data='stop'))
        if self.proc is not None:
            self.end_process()
            # ros2 launch sends SIGTERM after 5 s: finish before, or the UWB process is orphaned
            try:
                self.proc.wait(timeout=min(self.get_parameter('stop_timeout').value, 3.5))
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(self.proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass


def main(args=None):
    # start.sh starts the launches in the background, where SIGINT arrives ignored and
    # Python raises no KeyboardInterrupt: take Ctrl+C and SIGTERM (systemctl stop) ourselves,
    # so shutdown() still ends a running UWB/loop process
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = ModeManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
