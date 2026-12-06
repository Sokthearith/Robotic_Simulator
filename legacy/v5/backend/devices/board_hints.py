"""
USB vendor/product ID hints shown next to each COM port.

These are DISPLAY HINTS ONLY. Nothing in the studio branches on them: the
frontend and the device manager treat every controller the same. Many boards
share USB-UART bridge chips (CP210x, CH340, FTDI), so a bridge only says
"USB-UART bridge", never which microcontroller sits behind it.
"""

from typing import Dict, Optional

# vid -> (vendor label, kind, family hint)
_VENDORS = {
    0x303A: ("Espressif", "native", "ESP32-S2/S3/C3/C6 (native USB)"),
    0x10C4: ("Silicon Labs CP210x", "bridge", "USB-UART bridge (common on ESP32 boards)"),
    0x1A86: ("WCH CH340/CH9102", "bridge", "USB-UART bridge (ESP32, Arduino clones)"),
    0x0403: ("FTDI", "bridge", "USB-UART bridge"),
    0x067B: ("Prolific", "bridge", "USB-UART bridge"),
    0x2341: ("Arduino", "native", "Arduino board"),
    0x2A03: ("Arduino", "native", "Arduino board"),
    0x1B4F: ("SparkFun", "native", "SparkFun board"),
    0x239A: ("Adafruit", "native", "Adafruit board"),
    0x2E8A: ("Raspberry Pi", "native", "RP2040 / RP2350"),
    0x0483: ("STMicroelectronics", "native", "STM32"),
    0x16C0: ("PJRC / V-USB", "native", "Teensy or custom V-USB device"),
    0x1366: ("SEGGER", "debug-probe", "J-Link debug probe"),
    0x1209: ("pid.codes", "native", "Open-source / custom controller"),
}

# (vid, pid) -> refined hint
_PRODUCTS = {
    (0x0483, 0x5740): ("native", "STM32 USB Virtual COM Port"),
    (0x0483, 0x374B): ("debug-probe", "ST-LINK/V2-1 Virtual COM Port (STM32 Nucleo/Discovery)"),
    (0x0483, 0x374E): ("debug-probe", "STLINK-V3 Virtual COM Port"),
    (0x0483, 0x3752): ("debug-probe", "STLINK-V3 Virtual COM Port"),
    (0x0483, 0x3753): ("debug-probe", "STLINK-V3 Virtual COM Port"),
    (0x2E8A, 0x0005): ("native", "RP2040 (MicroPython)"),
    (0x2E8A, 0x000A): ("native", "RP2040 (Pico SDK USB CDC)"),
    (0x2E8A, 0x000C): ("debug-probe", "Raspberry Pi Debug Probe"),
    (0x303A, 0x1001): ("native", "ESP32-S3/C3 USB Serial/JTAG"),
    (0x10C4, 0xEA60): ("bridge", "CP2102/CP2104 USB-UART bridge"),
    (0x1A86, 0x7523): ("bridge", "CH340 USB-UART bridge"),
    (0x1A86, 0x55D4): ("bridge", "CH9102 USB-UART bridge"),
}


def board_hint(vid: Optional[int], pid: Optional[int]) -> Dict[str, Optional[str]]:
    if vid is None:
        return {"vendor": None, "kind": "unknown", "hint": None}
    vendor, kind, hint = _VENDORS.get(vid, (None, "unknown", None))
    if (vid, pid) in _PRODUCTS:
        kind, hint = _PRODUCTS[(vid, pid)]
    return {"vendor": vendor, "kind": kind, "hint": hint}
