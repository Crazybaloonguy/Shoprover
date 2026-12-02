"""
examples/ex_00a_read_dev_id/main.py

Liest in einer Endlosschleife die Geraete-ID (DEV_ID-Register) des DW3000
und gibt sie auf der Konsole aus. Praktisch, um Verkabelung und SPI zu
pruefen: Erwartet wird 0xDECA0302 (bzw. 0xDECA0312 mit PDOA).
Liefert der Chip 0x00000000 oder 0xFFFFFFFF, stimmt meist die Verkabelung,
die Stromversorgung (Jumper J1) oder der Reset-Pin nicht.
"""

import utime as time

from dw_platform.port import port
from decadriver import deca_device as dwt
from decadriver import deca_regs as R

APP_NAME = "READ DEV ID (MicroPython) v0.1"

READ_INTERVAL_MS = 1000

KNOWN_IDS = {
    R.DWT_C0_DEV_ID: "DW3000 C0",
    R.DWT_C0_PDOA_DEV_ID: "DW3000 C0 (PDOA)",
}


def main():
    print(APP_NAME)

    # Langsame SPI-Rate reicht und ist am robustesten fuer den Test.
    port.spi_set_rate_low()
    port.reset_dwic()
    time.sleep_ms(2)  # INIT_RC -> IDLE_RC

    ok = 0
    fail = 0
    try:
        while True:
            dev_id = dwt.dwt_readdevid()
            name = KNOWN_IDS.get(dev_id)
            if name:
                ok += 1
                print("DEV_ID 0x%08X  OK  (%s)  [ok=%d fail=%d]" % (dev_id, name, ok, fail))
            else:
                fail += 1
                print("DEV_ID 0x%08X  UNBEKANNT  [ok=%d fail=%d]" % (dev_id, ok, fail))
            time.sleep_ms(READ_INTERVAL_MS)
    except KeyboardInterrupt:
        print("\nGestoppt (Ctrl-C).")


if __name__ == "__main__":
    main()
