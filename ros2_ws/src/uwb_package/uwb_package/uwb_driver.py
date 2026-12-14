"""
Start-up of the DW3000 devices for the node, and registering, receiving
and ranging on all of them -- driven by the DW3000 interrupts.

The driver itself is the subpackage uwb_package.driver. Importing its
dw_platform opens SPI and the GPIOs, so it is only imported in
init_dw3000(), once the node is running.

The devices share SPI0 and RSTn and differ only in CSn and IRQ (PINS in
driver/dw_platform/port.py); device i is the one on the i-th CS / IRQ pin.

Interrupts:
  Each DW3000 raises its IRQ line when one of the enabled events happens
  (frame received, receive timeout, receive error; not "frame sent": nothing
  has to happen then, see _Anchor.on_tx_done). port.py has
  a thread that sleeps in the kernel until such an edge comes and then runs
  _isr() for that device: it selects the device and calls dwt_isr(), which
  clears the events and calls the device's _Anchor callbacks. The callbacks
  do the work (re-enable the receiver, answer a POLL, compute the distance)
  and hand results to the node through a queue. Nothing reads the status
  register in a loop; the node's thread sleeps in receive_event() /
  register() until an interrupt has delivered something.

  The callbacks run on the IRQ thread with port.lock held. Every other
  access to a device (from the node's thread) goes through _device(), which
  holds the same lock, so the two never mix their SPI transactions or
  device selection.
"""

import contextlib
import queue
import threading
import time

_dwt = None         # driver.decadriver.deca_device, once init_dw3000() has run
_R = None           # driver.decadriver.deca_regs
_cu = None          # driver.commmunication_utils
_ranging = None     # driver.ranging
_port = None
_count = 0
_anchors = []       # _Anchor per initialised device
_events = queue.Queue()     # results for receive_event(); None = stop waiting

# _Anchor states
_IDLE = 0           # receiver off, nothing expected
_REGISTER = 1       # REGISTER sent, waiting for the tag's ACK
_LISTEN = 2         # registered, receiver on, waiting for a POLL (or other message)
_FINAL = 3          # response to a POLL scheduled, waiting for the FINAL


def select_device(index):
    """Point the driver (SPI chip select and local data) at device `index`."""
    _port.select(index)
    _dwt.dwt_setlocaldataptr(index)


@contextlib.contextmanager
def _device(index):
    """Select device `index` and keep the IRQ thread out until the block ends."""
    with _port.lock:
        select_device(index)
        yield


def init_dw3000(count):
    """
    Reset all devices, then initialise and configure devices 0 .. count-1,
    as the driver's examples do for one, and enable their interrupts. The
    configuration must match the tag.
    """
    global _dwt, _R, _cu, _ranging, _port, _count
    from uwb_package.driver.dw_platform.port import port
    from uwb_package.driver.decadriver import deca_device as dwt
    from uwb_package.driver.decadriver import deca_regs as R
    from uwb_package.driver.decadriver.deca_types import DwtConfig
    from uwb_package.driver.config_options import txconfig_options
    from uwb_package.driver import commmunication_utils as cu
    from uwb_package.driver import ranging

    if count > port.device_count:
        raise RuntimeError('%d anchors, but only %d CS pins in dw_platform/port.py'
                           % (count, port.device_count))
    if count > port.irq_count:
        raise RuntimeError('%d anchors, but only %d IRQ pins in dw_platform/port.py'
                           % (count, port.irq_count))

    config = DwtConfig(
        chan=5,
        txPreambLength=R.DWT_PLEN_128,
        rxPAC=R.DWT_PAC8,
        txCode=9,
        rxCode=9,
        sfdType=1,                 # non-standard 8 symbol SFD
        dataRate=R.DWT_BR_6M8,
        phrMode=R.DWT_PHRMODE_STD,
        phrRate=R.DWT_PHRRATE_STD,
        sfdTO=(129 + 8 - 8),
        stsMode=R.DWT_STS_MODE_OFF,
        stsLength=R.DWT_STS_LEN_64,
        pdoaMode=R.DWT_PDOA_M0,
    )

    _dwt, _R, _cu, _ranging, _port = dwt, R, cu, ranging, port

    port.spi_set_rate_low() # DW3000 needs < 3 MHz until dwt_initialise() is done
    port.reset_dwic()       # shared RSTn: resets all devices at once
    time.sleep(0.002)       # INIT_RC -> IDLE_RC

    # No "frame sent" (TXFRS): nothing to do then (see _Anchor.on_tx_done),
    # it only cost one interrupt per sent frame (~30/s, each a wake-up of
    # the IRQ thread and several SPI transfers). The TX timestamp of the
    # response is read from its register anyway (respond_finish).
    irq_mask = (R.SYS_ENABLE_LO_RXFCG_ENABLE_BIT_MASK |     # good frame received
                R.SYS_ENABLE_LO_RXFTO_ENABLE_BIT_MASK |     # receive timeouts
                R.SYS_ENABLE_LO_RXPTO_ENABLE_BIT_MASK |
                R.SYS_ENABLE_LO_RXPHE_ENABLE_BIT_MASK |     # receive errors
                R.SYS_ENABLE_LO_RXFCE_ENABLE_BIT_MASK |
                R.SYS_ENABLE_LO_RXFSL_ENABLE_BIT_MASK |
                R.SYS_ENABLE_LO_RXSTO_ENABLE_BIT_MASK)

    for index in range(count):
        select_device(index)
        name = 'DW3000 %d (CSn GPIO%d, IRQ GPIO%d)' % (index, port.cs.gpio, port.irq_gpios[index])

        t_end = time.monotonic() + 1.0
        while not dwt.dwt_checkidlerc():
            if time.monotonic() > t_end:
                raise RuntimeError('%s does not reach IDLE_RC (check wiring, RSTn, SPI)' % name)

        if dwt.dwt_initialise(R.DWT_DW_INIT) == R.DWT_ERROR:
            raise RuntimeError('%s: dwt_initialise failed, DEV_ID read 0x%08X instead of 0x%08X '
                               '(0x00000000 / 0xFFFFFFFF: no answer -- check power/J1, MISO, CSn)'
                               % (name, dwt.dwt_readdevid(), R.DWT_C0_DEV_ID))
        if dwt.dwt_configure(config):
            raise RuntimeError('%s: dwt_configure failed' % name)

        dwt.dwt_configuretxrf(txconfig_options)
        ranging.set_antenna_delays()
        dwt.dwt_setleds(R.DWT_LEDS_ENABLE | R.DWT_LEDS_INIT_BLINK)

        anchor = _Anchor(index)
        dwt.dwt_setcallbacks(anchor.on_tx_done, anchor.on_rx_ok, anchor.on_rx_fail, anchor.on_rx_fail)
        dwt.dwt_setinterrupt(irq_mask, 0, R.DWT_ENABLE_INT_ONLY)
        dwt.dwt_write32bitreg(R.SYS_STATUS_ID, R.SYS_STATUS_ALL_TX | R.SYS_STATUS_ALL_RX_GOOD |
                              R.SYS_STATUS_ALL_RX_ERR | R.SYS_STATUS_ALL_RX_TO)
        _anchors.append(anchor)
        _count = index + 1

    port.spi_set_rate_high()    # all devices initialised: fast from now on
    select_device(0)
    port.set_dwic_isr(_isr)


def _isr(index):
    """Interrupt of device `index` (IRQ thread, port.lock held)."""
    select_device(index)
    _dwt.dwt_isr()


class _Anchor:
    """
    What one DW3000 is doing, and its interrupt callbacks. The callbacks
    run on the IRQ thread, with this device selected and port.lock held
    (dwt_isr has already cleared the event).

    Each DW3000 filters frames in hardware (set up in register()): a frame
    for another anchor is dropped by the chip without an interrupt and its
    receiver stays on. Otherwise all three devices would interrupt on every
    frame and the last one handled would still be deaf when the tag's next
    POLL (1 ms later) arrives. A frame that is taken turns the receiver off,
    so the callback turns it on again. A POLL is answered right here too,
    since the response has to go out at a fixed time after it.
    """

    def __init__(self, index):
        self.index = index
        self.addr = None
        self.state = _IDLE
        self.tag_addr = None            # tag that acknowledged the REGISTER
        self.registered = threading.Event()
        self._range_tag = None          # tag of the exchange in _FINAL
        self._poll_rx_ts = None

    def on_tx_done(self, cb):
        # Nothing to do: after REGISTER and the response the DW3000 turns its
        # receiver on by itself (DWT_RESPONSE_EXPECTED). The TX interrupt is
        # off (irq_mask in init_dw3000); dwt_isr may still call this when it
        # finds the TX bits set while handling an RX interrupt.
        pass

    def on_rx_ok(self, cb):
        length = cb.datalength - _R.FCS_LEN
        data = _dwt.dwt_readrxdata(length, 0) if length > 0 else b''
        msg = _cu.parse_msg(data, self.addr)

        if self.state == _FINAL:
            self._finish_range(msg)
            return

        if self.state == _REGISTER:
            if msg is not None and msg[0] == _cu.MSG_ACK and msg[2] == self.addr:
                self.tag_addr = msg[1]
                self.state = _LISTEN
                self.registered.set()
        elif self.state == _LISTEN and msg is not None:
            code, src, dest, _ = msg
            if code == _cu.MSG_POLL and dest == self.addr:
                self._poll_rx_ts = _ranging.respond_start(self.addr, src)
                if self._poll_rx_ts is not None:
                    self._range_tag = src
                    self.state = _FINAL     # next interrupt: FINAL, timeout or error
                    return
                _events.put(('range', self.index, src, None, 'response too late'))
            else:
                _events.put(('msg', self.index, msg))
        self._listen()

    def on_rx_fail(self, cb):
        """Receive timeout or error."""
        # A frame for another anchor, dropped by the frame filter, leaves only
        # ARFE set: no interrupt of its own, but dwt_isr reports it with the next
        # one. The DW3000 already listens again (RXAUTR), so it is no failure.
        if not cb.status & ((_R.SYS_STATUS_ALL_RX_ERR & ~_R.SYS_STATUS_ARFE_BIT_MASK) |
                            _R.SYS_STATUS_ALL_RX_TO):
            return
        if self.state == _FINAL:
            if cb.status & _R.SYS_STATUS_ALL_RX_TO:
                why = 'no FINAL (RX timeout, status 0x%08X)' % cb.status
            else:
                why = 'RX error (status 0x%08X)' % cb.status
            self._finish_range(None, why)
        else:
            self._listen()

    def _finish_range(self, msg, why=None):
        distance = _ranging.respond_finish(msg, self._range_tag, self._poll_rx_ts)
        if distance is None and why is None:
            why = ('unreadable frame instead of FINAL' if msg is None else
                   'got code 0x%02X from 0x%04X instead of FINAL' % (msg[0], msg[1]))
        _events.put(('range', self.index, self._range_tag, distance, why))
        self.state = _LISTEN
        self._listen()

    def _listen(self):
        """Turn the receiver on again, if this anchor is waiting for something."""
        if self.state in (_REGISTER, _LISTEN):
            _cu.rx_start()


def register(index, addr, stop, ack_timeout=0.2, retry=0.5):
    """
    Register device `index` as anchor `addr` at the tag: send REGISTER (to
    BROADCAST) until the tag answers with ACK, as handshake.register_with_tag
    does, but the ACK is received by the interrupt callbacks while this
    thread sleeps on an Event.

    Returns the tag's address, or None once the threading.Event `stop` is set.
    Afterwards the device keeps listening for POLLs (see receive_event()).
    """
    anchor = _anchors[index]
    anchor.registered.clear()
    with _device(index):
        # Frame filter: from now on the DW3000 itself drops frames for the
        # other anchors (no interrupt, receiver stays on thanks to RXAUTR);
        # only frames to `addr` or to BROADCAST reach the callbacks.
        _dwt.dwt_setpanid(_cu.PAN_ID)
        _dwt.dwt_setaddress16(addr)
        _dwt.dwt_configureframefilter(_R.DWT_FF_ENABLE_802_15_4, _R.DWT_FF_DATA_EN)
        _dwt.dwt_setrxautoreenable(True)
    while not stop.is_set():
        with _device(index):
            anchor.addr = addr
            anchor.state = _REGISTER
            frame = _cu.build_msg(_cu.MSG_REGISTER, _cu.BROADCAST, addr)
            _dwt.dwt_setrxaftertxdelay(0)
            _dwt.dwt_writetxdata(len(frame), bytes(frame), 0)
            _dwt.dwt_writetxfctrl(len(frame) + _R.FCS_LEN, 0, 0)
            _dwt.dwt_starttx(_R.DWT_START_TX_IMMEDIATE | _R.DWT_RESPONSE_EXPECTED)

        if anchor.registered.wait(ack_timeout):
            return anchor.tag_addr
        with _device(index):
            if anchor.registered.is_set():      # ACK came just now
                return anchor.tag_addr
            anchor.state = _IDLE
            _dwt.dwt_forcetrxoff()
        stop.wait(retry)
    return None


def receive_event():
    """
    Wait until one of the registered anchors got something for its address.
    Every device hears every frame, but only the addressed one takes it.
    Returns one of

        ('range', device, tag_addr, distance, why)   the tag ranged this anchor;
                                                distance in m, None if the
                                                exchange failed (why: the reason)
        ('msg', device, (code, src, dest, payload))   any other message for
                                                this anchor (or BROADCAST)

    or None after cancel_receive(). The thread sleeps until an interrupt
    delivers something; the devices keep listening between calls, so
    nothing is missed while the caller handles an event.
    """
    return _events.get()


def cancel_receive():
    """Make a waiting (or the next) receive_event() return None."""
    _events.put(None)


def shutdown():
    """Stop the interrupts and turn the transceivers off (of the devices initialised so far)."""
    if _port is None:
        return
    _port.clear_dwic_isr()
    for index in range(_count):
        with _device(index):
            _anchors[index].state = _IDLE
            _dwt.dwt_forcetrxoff()
