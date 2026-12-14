"""
The DW3000s in a process of their own, apart from ROS.

Why: a POLL of the tag must be answered within POLL_RX_TO_RESP_TX_DLY_UUS
(~15 ms, see driver/ranging.py), in Python, on the IRQ thread of
uwb_driver.py. In the node's process that thread shares the GIL with rclpy
(TF listener, subscriptions, action clients): each time another thread
holds it, the IRQ thread waits up to 5 ms (sys.getswitchinterval()), and an
answer needs several SPI calls. With Nav2 running, most answers came too
late ("response too late"). This process has its own GIL and nothing else
to do; with a real-time priority (SCHED_FIFO) the kernel also runs it
before Nav2 when an interrupt comes.

The process initialises the devices, registers the anchors at the tag and
then forwards the results through a pipe; the node (uwb_node.py) does
everything else (filters, trilateration, TF, Nav2). The process never
imports rclpy, and the node never imports the driver (importing
driver/dw_platform opens SPI and the GPIOs).

Messages from the process (tuples, first item the kind):

    ('log', level, text)                 level: 'info', 'warning', 'error'
    ('registered', device, addr, tag_addr)  anchor `device` registered at the tag
    ('range', device, tag_addr, distance, why)  as uwb_driver.receive_event()
    ('text', device, src, text)          text message of the tag (MSG_TEXT)
    ('stats', period, slack_min, sends, late, delay_us)  every STATS_PERIOD s,
                                         see ranging.take_slack()
    ('error', text)                      failed; the process ends

When the process has ended, RangingProcess.receive() returns None.

Nothing here wakes up periodically: the forwarding thread sleeps in
uwb_driver.receive_event() until an interrupt delivered a result, stop
wakes it through cancel_receive(), and if the node dies the kernel sends
SIGTERM (PR_SET_PDEATHSIG). The 'stats' message goes out with the first
result after STATS_PERIOD.
"""

import ctypes
import multiprocessing
import os
import signal
import sys
import threading
import time

STATS_PERIOD = 5.0          # s between two 'stats' messages
SWITCH_INTERVAL = 0.0005    # s, GIL switch interval in the process (default 5 ms): the
                            # IRQ thread gets the GIL back quickly from the forwarding thread
_PR_SET_PDEATHSIG = 1       # prctl option (linux/prctl.h)


class RangingProcess:
    """
    Starts the ranging process (start method spawn: a fresh interpreter, no
    copy of the node's threads and DDS state), and receives its messages.
    """

    def __init__(self, anchors, priority, target=None):
        """
        anchors: addresses, one per DW3000 (anchor_addresses)
        priority: SCHED_FIFO priority 1..99 of the process, 0 = normal priority
        target: function run in the process (tests only; default _main)
        """
        ctx = multiprocessing.get_context('spawn')
        self._conn, child_conn = ctx.Pipe(duplex=False)
        self._stop = ctx.Event()
        self._process = ctx.Process(target=target or _main, name='uwb-ranging', daemon=True,
                                    args=(child_conn, self._stop, list(anchors), int(priority),
                                          os.getpid()))
        self._process.start()
        child_conn.close()      # only the process writes: receive() gets EOF once it has ended

    @property
    def pid(self):
        return self._process.pid

    def receive(self):
        """Next message of the process (blocks), or None once it has ended."""
        try:
            return self._conn.recv()
        except (EOFError, OSError):
            return None

    def stop(self, timeout=3.0):
        """Let the process turn the transceivers off and end; kill it if it does not."""
        self._stop.set()
        self._process.join(timeout)
        if self._process.is_alive():
            self._process.terminate()
            self._process.join(1.0)


def _main(conn, stop, anchors, priority, parent_pid):
    """The ranging process."""
    # Ctrl+C reaches the whole process group: the node stops this process
    # itself (RangingProcess.stop), after it has stopped the rover.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    from uwb_package import uwb_driver      # no hardware yet, see init_dw3000

    def wait_for_stop():
        stop.wait()                         # sleeps until RangingProcess.stop() (or SIGTERM)
        uwb_driver.cancel_receive()         # wakes receive_event(); register() sees stop

    threading.Thread(target=wait_for_stop, name='uwb-stop', daemon=True).start()
    _stop_with_parent(parent_pid, stop)

    def send(*msg):
        conn.send(msg)

    started = False
    try:
        # before init_dw3000: the IRQ thread started there inherits the priority
        _set_realtime(priority, send)
        sys.setswitchinterval(SWITCH_INTERVAL)

        send('log', 'info', 'initialising %d anchors at addresses %s' % (
            len(anchors), ', '.join('0x%04X' % a for a in anchors)))
        started = True
        uwb_driver.init_dw3000(len(anchors))
        from uwb_package.driver import commmunication_utils as cu
        from uwb_package.driver import ranging

        # make sure the tag is running first, otherwise the anchors will never register
        for device, addr in enumerate(anchors):
            send('log', 'info', 'anchor 0x%04X: registering at the tag' % addr)
            tag_addr = uwb_driver.register(device, addr, stop)
            if tag_addr is None:
                return                                  # stopped
            send('registered', device, addr, tag_addr)

        delay_us = ranging.POLL_RX_TO_RESP_TX_DLY_UUS * 512 / 499.2
        ranging.take_slack()                            # count from now on
        t_stats = time.monotonic()
        while True:
            event = uwb_driver.receive_event()  # sleeps until an interrupt delivered something
            if event is None or stop.is_set():
                return                          # stopped (cancel_receive)
            if event[0] == 'range':
                send(*event)
            else:
                _, device, (code, src, _, payload) = event
                if code == cu.MSG_TEXT:
                    send('text', device, src, payload.decode('utf-8', 'replace'))
            now = time.monotonic()
            if now - t_stats >= STATS_PERIOD:
                slack_min, sends, late = ranging.take_slack()
                send('stats', now - t_stats, slack_min, sends, late, delay_us)
                t_stats = now
    except (BrokenPipeError, EOFError):
        pass                                            # node gone
    except Exception as e:
        try:
            send('error', 'UWB failed: %s' % e)
        except Exception:
            pass
    finally:
        if started:
            try:
                uwb_driver.shutdown()                   # transceivers off
            except Exception:
                pass
        conn.close()


def _set_realtime(priority, send):
    """SCHED_FIFO with `priority` for this thread and the threads it starts afterwards."""
    if priority <= 0:
        send('log', 'info', 'ranging process %d: normal priority (ranging_priority 0)' % os.getpid())
        return
    try:
        os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(priority))
        send('log', 'info', 'ranging process %d: real-time priority %d (SCHED_FIFO)'
             % (os.getpid(), priority))
    except (AttributeError, OSError) as e:
        send('log', 'warning',
             'ranging process %d: no real-time priority (%s), runs with normal priority. '
             'Allow it once: "@realtime - rtprio 99" in /etc/security/limits.d/realtime.conf, '
             'user in group realtime, log in again (see README)' % (os.getpid(), e))


def _stop_with_parent(parent_pid, stop):
    """
    Set stop when the node dies without stopping this process (e.g.
    killed): the kernel sends SIGTERM then (Linux, PR_SET_PDEATHSIG; it
    comes when the node's thread that started this process ends, the
    worker thread, which only ends after this process).
    """
    # not in the handler itself: it interrupts the main thread, possibly
    # while that holds a lock stop.set() needs
    signal.signal(signal.SIGTERM, lambda signum, frame: threading.Thread(
        target=stop.set, daemon=True).start())
    try:
        libc = ctypes.CDLL(None, use_errno=True)
        libc.prctl(_PR_SET_PDEATHSIG, signal.SIGTERM, 0, 0, 0)
    except (AttributeError, OSError, TypeError):
        return                              # not Linux (tests on a PC)
    if os.getppid() != parent_pid:          # node already gone before prctl
        stop.set()
