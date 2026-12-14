"""
Tests for RangingProcess (ranging_process.py): start method spawn, pipe,
end of the process, stop. The DW3000 part (_main) needs the Pi; here the
process runs a stand-in instead. No ROS needed.

Run from ros2_ws/src/uwb_package:

    python3 -m unittest discover -s test -v
"""

import os
import sys
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from uwb_package.ranging_process import RangingProcess  # noqa: E402


def _sends_and_ends(conn, stop, anchors, priority, parent_pid):
    """Stand-in for _main: a few messages, then the process ends."""
    conn.send(('log', 'info', 'priority %d, parent %d' % (priority, parent_pid)))
    for device, addr in enumerate(anchors):
        conn.send(('registered', device, addr, 0x10))
    conn.send(('range', 0, 0x10, 1.5, ''))
    conn.close()


def _runs_until_stopped(conn, stop, anchors, priority, parent_pid):
    """Stand-in for _main: waits for stop, then says goodbye."""
    conn.send(('log', 'info', 'running'))
    stop.wait(10.0)
    conn.send(('log', 'info', 'stopped' if stop.is_set() else 'timeout'))
    conn.close()


class TestRangingProcess(unittest.TestCase):

    def test_messages_then_none_when_the_process_ends(self):
        proc = RangingProcess([1, 2], 80, target=_sends_and_ends)
        got = []
        while True:
            msg = proc.receive()
            if msg is None:
                break
            got.append(msg)
        proc.stop()
        self.assertEqual(got, [('log', 'info', 'priority 80, parent %d' % os.getpid()),
                               ('registered', 0, 1, 0x10), ('registered', 1, 2, 0x10),
                               ('range', 0, 0x10, 1.5, '')])

    def test_stop(self):
        proc = RangingProcess([1], 0, target=_runs_until_stopped)
        self.assertEqual(proc.receive(), ('log', 'info', 'running'))
        t = time.monotonic()
        proc.stop()
        self.assertLess(time.monotonic() - t, 3.0)
        self.assertEqual(proc.receive(), ('log', 'info', 'stopped'))
        self.assertIsNone(proc.receive())


if __name__ == '__main__':
    unittest.main()
