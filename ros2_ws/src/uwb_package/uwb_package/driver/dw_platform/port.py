"""
dw_platform/port.py

Raspberry Pi 4 (Ubuntu 24.04, CPython) I/O for the DWM3000EVB. Equivalent of
the upstream project's platform/port.c -- GPIO setup, reset control, IRQ
dispatch and SPI device handling -- exposed as the `port` object that
decadriver and the examples use.

This is the ONLY file that should need editing for a different wiring.

The package is called dw_platform (not "platform" as upstream) because
CPython already has a standard-library module named `platform`.

Requirements (see README.md for details):
    /boot/firmware/config.txt:  dtoverlay=spi0-0cs   (then reboot)
    sudo apt install python3-spidev python3-lgpio

Several DW3000 share SPI0 (SCLK/MOSI/MISO) and RSTn; each has its own CSn.
select() picks the device the following SPI transactions go to; together
with deca_device.dwt_setlocaldataptr() (same index) it switches the whole
driver to that device. Device 0 is selected at start, so single-device
code needs neither.

Hardware/OS notes:
  - SPI goes through the kernel's spidev driver (/dev/spidev0.0). Chip
    select is a plain GPIO driven by this driver around every transaction,
    (see "cs" in PINS for why not the kernel's CE0/CE1).
  - GPIO goes through lgpio (/dev/gpiochip0), except the IRQ lines.
  - IRQ lines (one per device) are requested directly from the kernel's GPIO
    character device (uAPI v2) with rising-edge detection. A thread sleeps
    in select() on the line request until the kernel reports an edge: no
    status register or pin is read in a loop to find out whether something
    happened. The handler runs on that thread, so a re-entrant lock
    (`port.lock`) keeps SPI transactions atomic and stops the ISR from
    interleaving with one.
"""

import atexit
import fcntl
import os
import select
import struct
import tempfile
import threading

# lgpio creates its notification pipes (.lgd-nfy*) on import, in its
# working directory, which defaults to the current directory: that fails in
# read-only directories and leaves root-owned files behind under sudo.
os.environ.setdefault("LG_WD", tempfile.gettempdir())

import lgpio
import spidev
from .. import utime as time

# ---------------------------------------------------------------------------
# Pin assignment (BCM GPIO numbers) -- edit this dict if your wiring differs.
#
#   DWM3000EVB    Pi 4 header
#   SPI CLK   ->  GPIO11 (pin 23)   SPI0 SCLK, all devices
#   SPI MISO  ->  GPIO9  (pin 21)   SPI0 MISO, all devices
#   SPI MOSI  ->  GPIO10 (pin 19)   SPI0 MOSI, all devices
#   SPI CSn   ->  GPIO8  (pin 24)   device 0, driven by this driver (see "cs" below)
#                 GPIO7  (pin 26)   device 1
#                 GPIO16 (pin 36)   device 2
#   RSTn      ->  GPIO25 (pin 22)   all devices
#   IRQ       ->  GPIO5  (pin 29)   device 0
#                 GPIO6  (pin 31)   device 1
#                 GPIO13 (pin 33)   device 2
#   WAKEUP: not wired.
#
# Chip select: on some kernels (seen on Ubuntu) the SPI driver does not
# release CE0 between back-to-back transfers, so the DW3000 sees one endless
# transfer. This driver therefore raises/lowers CSn itself around every
# transfer. GPIO8 and GPIO7 (CE0/CE1) are only free for
# that with dtoverlay=spi0-0cs (the SPI driver then claims no CS pin at all).
# ---------------------------------------------------------------------------
PINS = {
    "spi_bus":  0,          # /dev/spidev<bus>.<cs>
    "spi_cs":   0,
    "cs":       [8, 7, 16], # DW3000 CSn per device (index = device), driven by hand
    "gpiochip": 0,          # Pi 4 header GPIOs are on /dev/gpiochip0
    "rst":      25,         # DW3000 RSTn, shared -- open-drain (by hand), active low
    "irq":      [5, 6, 13], # DW3000 IRQ -> host, per device like "cs" (None = not wired)
    "wakeup":   None,       # DW3000 WAKEUP (None = not wired)
}

# SPI clock speeds. The DW3000 requires a slow SPI clock (<3 MHz) until
# dwt_initialise() has completed (it reads OTP/tuning values at low speed),
# then can be run fast (~20-38 MHz depending on IC state) afterward. The Pi 4
# rounds these down to core_clk / (even divider).
SPI_SLOW_HZ = 1_000_000
SPI_FAST_HZ = 1_000_000     # kept slow, same as the Pico: 16 MHz was unreliable over the jumper wires

# Safety valve for the interrupt servicing loop (see Port.service_irq).
_ISR_MAX_PASSES = 16

# Kernel GPIO character device, uAPI v2 (linux/gpio.h), for the IRQ lines.
_GPIO_V2_GET_LINE_IOCTL = 0xC250B407         # _IOWR(0xB4, 0x07, struct gpio_v2_line_request)
_GPIO_V2_LINE_GET_VALUES_IOCTL = 0xC010B40E  # _IOWR(0xB4, 0x0E, struct gpio_v2_line_values)
_GPIO_V2_LINE_FLAG_INPUT = 1 << 2
_GPIO_V2_LINE_FLAG_EDGE_RISING = 1 << 4
_GPIO_V2_LINE_FLAG_BIAS_PULL_DOWN = 1 << 9
_LINE_REQUEST_SIZE = 592                     # sizeof(struct gpio_v2_line_request)
_LINE_EVENT_SIZE = 48                        # sizeof(struct gpio_v2_line_event)


def _request_edge_lines(chip, gpios, consumer=b"uwb_package irq"):
    """
    Request `gpios` of /dev/gpiochip<chip> as inputs with pull-down and
    rising-edge events. Returns the line request's file descriptor: it
    becomes readable when an edge was detected; each event read from it is
    one struct gpio_v2_line_event.
    """
    req = bytearray(_LINE_REQUEST_SIZE)
    struct.pack_into("%dI" % len(gpios), req, 0, *gpios)            # offsets[64]
    struct.pack_into("31s", req, 256, consumer)                     # consumer[32]
    struct.pack_into("Q", req, 288, _GPIO_V2_LINE_FLAG_INPUT |      # config.flags
                     _GPIO_V2_LINE_FLAG_EDGE_RISING | _GPIO_V2_LINE_FLAG_BIAS_PULL_DOWN)
    struct.pack_into("I", req, 560, len(gpios))                     # num_lines
    chip_fd = os.open("/dev/gpiochip%d" % chip, os.O_RDWR | os.O_CLOEXEC)
    try:
        fcntl.ioctl(chip_fd, _GPIO_V2_GET_LINE_IOCTL, req)
    finally:
        os.close(chip_fd)   # the line request stays valid on its own
    return struct.unpack_from("i", req, 588)[0]                     # fd


class Line:
    """
    One claimed GPIO, with a machine.Pin-style value().
    """

    def __init__(self, handle, gpio):
        self._h = handle
        self.gpio = gpio

    def value(self, v=None):
        if v is None:
            return lgpio.gpio_read(self._h, self.gpio)
        lgpio.gpio_write(self._h, self.gpio, 1 if v else 0)


class Port:
    """
    Owns the SPI device and GPIO lines for the DW3000 devices on the bus.
    Equivalent of the global state set up by platform/port.c's port_init()
    style functions in the upstream project.
    """

    def __init__(self, pins=None):
        self.pins = pins or PINS

        # --- SPI device, opened slow initially (matches deca_spi.c openspi()) ---
        self.spi = spidev.SpiDev()
        self.spi.open(self.pins["spi_bus"], self.pins["spi_cs"])
        self.spi.mode = 0
        self.spi.bits_per_word = 8
        self.spi.max_speed_hz = SPI_SLOW_HZ

        # Held for every SPI transaction and for a whole ISR pass. Re-entrant,
        # because the ISR's own register accesses take it again.
        self.lock = threading.RLock()

        self._h = lgpio.gpiochip_open(self.pins["gpiochip"])

        # --- chip select by hand (active low, idle high), one per device, see
        #     PINS. All idle high, so only the selected device drives MISO. ---
        self.cs_lines = []
        for gpio in self.pins["cs"]:
            try:
                lgpio.gpio_claim_output(self._h, gpio, 1)
            except lgpio.error as e:
                raise RuntimeError("CS GPIO%d not usable (%s) -- is dtoverlay=spi0-0cs set in "
                                   "/boot/firmware/config.txt? (see README.md)" % (gpio, e))
            self.cs_lines.append(Line(self._h, gpio))
        self.selected = 0
        self.cs = self.cs_lines[0]      # CSn of the selected device, used by deca_spi

        # --- reset line: open-drain behaviour done by hand:
        #     "asserting reset" = output low, "released" = input. The Pi's
        #     pull-up keeps the line clearly high when released: the DW3000's
        #     own pull-up is weak, and a pull-down (the default on GPIO25
        #     after boot) holds it in reset. As an input the line also reads
        #     back the real level, see rst.value(). ---
        lgpio.gpio_claim_input(self._h, self.pins["rst"], lgpio.SET_PULL_UP)
        self.rst = Line(self._h, self.pins["rst"])

        # --- IRQ from each DW3000 (index = device, like "cs") ---
        # The DW3000 drives this line push-pull (active high); the pull-down
        # only stops it floating (and raising phantom interrupts) if a
        # module is absent. Requested from the kernel with edge detection,
        # see _request_edge_lines().
        self.irq_gpios = list(self.pins["irq"] or [])
        self._irq_fd = None
        if self.irq_gpios:
            try:
                self._irq_fd = _request_edge_lines(self.pins["gpiochip"], self.irq_gpios)
            except OSError as e:
                raise RuntimeError("IRQ GPIOs %s not usable (%s) -- in use by something else?"
                                   % (self.irq_gpios, e))

        # --- interrupt dispatch state (see set_dwic_isr) ---
        self.isr_overruns = 0       # times the line was still high after the pass limit
        self._isr = None
        self._irq_thread = None
        self._irq_wake_r, self._irq_wake_w = os.pipe()  # wakes the IRQ thread to stop it

        # --- WAKEUP line to DW3000 ---
        self.wakeup = None
        if self.pins["wakeup"] is not None:
            lgpio.gpio_claim_output(self._h, self.pins["wakeup"], 0)
            self.wakeup = Line(self._h, self.pins["wakeup"])

    # -----------------------------------------------------------------
    # Device selection
    # -----------------------------------------------------------------
    @property
    def device_count(self):
        return len(self.cs_lines)

    def select(self, index):
        """
        Send the following SPI transactions to device `index` (its CSn).
        Call deca_device.dwt_setlocaldataptr(index) as well, so the driver
        uses that device's local data.
        """
        if not 0 <= index < len(self.cs_lines):
            raise ValueError("no DW3000 device %d (PINS has %d CS pins)" % (index, len(self.cs_lines)))
        with self.lock:     # never switch in the middle of a transaction
            self.selected = index
            self.cs = self.cs_lines[index]

    # -----------------------------------------------------------------
    # SPI speed control -- decadriver calls this after dwt_initialise()
    # -----------------------------------------------------------------
    def spi_set_rate_low(self):
        self.spi.max_speed_hz = SPI_SLOW_HZ

    def spi_set_rate_high(self):
        self.spi.max_speed_hz = SPI_FAST_HZ

    # -----------------------------------------------------------------
    # Reset -- equivalent of reset_DWIC() in the upstream examples
    # -----------------------------------------------------------------
    def reset_dwic(self):
        """
        Hard-reset the DW3000. Open-drain drive low, hold briefly, release,
        then wait for the IC to complete its internal boot/OTP-load sequence.
        RSTn is shared, so this resets all devices.
        """
        rst = self.pins["rst"]
        lgpio.gpio_free(self._h, rst)
        lgpio.gpio_claim_output(self._h, rst, 0)
        time.sleep_ms(2)
        lgpio.gpio_free(self._h, rst)
        lgpio.gpio_claim_input(self._h, rst, lgpio.SET_PULL_UP)  # release
        time.sleep_ms(2)   # allow DW3000 internal boot to complete

    # -----------------------------------------------------------------
    # IRQ handling -- equivalent of port_set_dwic_isr() in upstream port.c
    # -----------------------------------------------------------------
    @property
    def irq_count(self):
        """Number of devices with an IRQ line (PINS["irq"])."""
        return len(self.irq_gpios)

    def irq_value(self, index):
        """Current level of device `index`'s IRQ line (1 = event pending)."""
        values = bytearray(struct.pack("QQ", 0, 1 << index))   # bits, mask
        fcntl.ioctl(self._irq_fd, _GPIO_V2_LINE_GET_VALUES_IOCTL, values)
        return struct.unpack_from("Q", values, 0)[0] >> index & 1

    def set_dwic_isr(self, handler):
        """
        Call `handler(index)` whenever device `index` raises its IRQ line
        (rising edge, as upstream). The handler normally selects that device
        and runs decadriver's dwt_isr.

        `handler` runs on the IRQ thread, under `self.lock`, so it never
        splits an SPI transaction of another thread. That thread sleeps in
        the kernel until an edge comes; callbacks the handler calls run on
        it too.
        """
        if self._irq_fd is None:
            raise RuntimeError("IRQ pins not defined (see PINS in dw_platform/port.py)")
        self.clear_dwic_isr()
        self._isr = handler
        self._irq_thread = threading.Thread(target=self._irq_loop, name="dw3000-irq", daemon=True)
        self._irq_thread.start()
        # A line that was already high before the thread started has no
        # fresh edge to report.
        for index in range(self.irq_count):
            if self.irq_value(index):
                self.service_irq(index)

    def clear_dwic_isr(self):
        """Stop calling the handler (e.g. on exit)."""
        thread, self._irq_thread = self._irq_thread, None
        if thread is not None:
            os.write(self._irq_wake_w, b"x")
            if thread is not threading.current_thread():
                thread.join(timeout=1.0)
            os.read(self._irq_wake_r, 1)
        self._isr = None

    def _irq_loop(self):
        """
        IRQ thread: sleep until the kernel reports an edge on an IRQ line
        (or clear_dwic_isr wakes it), then service that device.
        """
        index_of = {gpio: i for i, gpio in enumerate(self.irq_gpios)}
        while True:
            ready, _, _ = select.select([self._irq_fd, self._irq_wake_r], [], [])
            if self._irq_wake_r in ready:
                return
            data = os.read(self._irq_fd, 16 * _LINE_EVENT_SIZE)
            for off in range(0, len(data) - _LINE_EVENT_SIZE + 1, _LINE_EVENT_SIZE):
                gpio = struct.unpack_from("I", data, off + 12)[0]   # gpio_v2_line_event.offset
                if gpio in index_of:
                    self.service_irq(index_of[gpio])

    def service_irq(self, index):
        """
        Run the installed handler for device `index`. Repeats while its IRQ
        line is still high: the line is level-like (it stays high while any
        enabled event is pending), so an event that arrives while the handler
        is already running produces no fresh edge to trigger on.
        """
        with self.lock:
            if self._isr is None:
                return
            for _ in range(_ISR_MAX_PASSES):
                self._isr(index)
                if not self.irq_value(index):
                    return
            self.isr_overruns += 1  # still asserted after the limit

    def wakeup_pulse(self):
        """Pulse WAKEUP to bring the DW3000 out of low-power sleep."""
        if self.wakeup is None:
            raise RuntimeError("WAKEUP pin not defined (see dw_platform/port.py)")
        self.wakeup.value(1)
        time.sleep_us(500)
        self.wakeup.value(0)

    def close(self):
        """Release the SPI device and GPIO lines. Registered with atexit."""
        if self._h is None:
            return
        self.clear_dwic_isr()
        if self._irq_fd is not None:
            os.close(self._irq_fd)
            self._irq_fd = None
        self.spi.close()
        lgpio.gpiochip_close(self._h)
        self._h = None


# Module-level singleton, mirroring the global state pattern of the upstream
# C examples; it serves all DW3000 devices on the bus (see select()).
port = Port()
atexit.register(port.close)
