"""Serial port discovery, with a display-only board hint per port.

``list_ports()`` returns every serial port the OS reports: its path, a
description, ``VID:PID`` for USB devices, and a hint like "CP2102/CP2104
USB-UART bridge" from a small table of USB IDs.

**Hints are for display only.** Nothing in the backend or the UI branches on
them (CLAUDE.md: the frontend knows capabilities, not boards). Many boards
share the same USB-UART bridge chip, so a bridge says nothing about the
microcontroller behind it; the board identifies itself in ``HELLO_ACK``.
The idea and the ID table come from ``legacy/v5``.
"""

from __future__ import annotations

import asyncio
import re
from collections.abc import Iterable
from dataclasses import asdict, dataclass
from typing import Any, Protocol

# vid -> hint for any product of that vendor
_VENDOR_HINTS: dict[int, str] = {
    0x303A: "Espressif ESP32-S2/S3/C3/C6 (native USB)",
    0x10C4: "Silicon Labs CP210x USB-UART bridge",
    0x1A86: "WCH CH340/CH9102 USB-UART bridge",
    0x0403: "FTDI USB-UART bridge",
    0x067B: "Prolific USB-UART bridge",
    0x2341: "Arduino board",
    0x2A03: "Arduino board",
    0x1B4F: "SparkFun board",
    0x239A: "Adafruit board",
    0x2E8A: "Raspberry Pi RP2040 / RP2350",
    0x0483: "STMicroelectronics STM32",
    0x16C0: "Teensy or V-USB device",
    0x1366: "SEGGER J-Link debug probe",
    0x1209: "Open-source or custom controller (pid.codes)",
}

# (vid, pid) -> a more precise hint
_PRODUCT_HINTS: dict[tuple[int, int], str] = {
    (0x0483, 0x5740): "STM32 USB virtual COM port",
    (0x0483, 0x374B): "ST-LINK/V2-1 virtual COM port (STM32 Nucleo/Discovery)",
    (0x0483, 0x374E): "STLINK-V3 virtual COM port",
    (0x0483, 0x3752): "STLINK-V3 virtual COM port",
    (0x0483, 0x3753): "STLINK-V3 virtual COM port",
    (0x2E8A, 0x0005): "RP2040 (MicroPython)",
    (0x2E8A, 0x000A): "RP2040 (Pico SDK USB CDC)",
    (0x2E8A, 0x000C): "Raspberry Pi Debug Probe",
    (0x303A, 0x1001): "ESP32-S3/C3 USB Serial/JTAG",
    (0x10C4, 0xEA60): "CP2102/CP2104 USB-UART bridge",
    (0x1A86, 0x7523): "CH340 USB-UART bridge",
    (0x1A86, 0x55D4): "CH9102 USB-UART bridge",
}


def board_hint(vid: int | None, pid: int | None) -> str | None:
    """A human hint for a USB ID, or None if unknown. For display only."""
    if vid is None:
        return None
    if pid is not None and (vid, pid) in _PRODUCT_HINTS:
        return _PRODUCT_HINTS[(vid, pid)]
    return _VENDOR_HINTS.get(vid)


@dataclass(frozen=True)
class PortInfo:
    port: str
    """What to open, e.g. ``/dev/ttyUSB0`` or ``COM3``."""
    description: str
    vid_pid: str | None
    """``"10C4:EA60"`` for USB devices, else None."""
    manufacturer: str | None
    serial_number: str | None
    hint: str | None
    """Display-only board hint (see the module docstring), or None."""

    def to_json(self) -> dict[str, Any]:
        return asdict(self)


class _ListPortInfo(Protocol):
    """The fields we use from ``serial.tools.list_ports_common.ListPortInfo``."""

    device: str
    description: str | None
    vid: int | None
    pid: int | None
    manufacturer: str | None
    serial_number: str | None


def port_info(info: _ListPortInfo) -> PortInfo:
    description = info.description
    if not description or description == "n/a":
        description = info.device
    vid_pid = None
    if info.vid is not None and info.pid is not None:
        vid_pid = f"{info.vid:04X}:{info.pid:04X}"
    return PortInfo(
        port=info.device,
        description=description,
        vid_pid=vid_pid,
        manufacturer=info.manufacturer,
        serial_number=info.serial_number,
        hint=board_hint(info.vid, info.pid),
    )


def _sort_key(p: PortInfo) -> tuple[bool, str, int]:
    """USB ports first, then by name with the trailing number compared as a number."""
    m = re.match(r"^(.*?)(\d*)$", p.port)
    stem, digits = (m.group(1), m.group(2)) if m else (p.port, "")
    return (p.vid_pid is None, stem, int(digits) if digits else -1)


def sort_ports(ports: Iterable[PortInfo]) -> list[PortInfo]:
    return sorted(ports, key=_sort_key)


def list_ports() -> list[PortInfo]:
    """Every serial port the OS reports (blocking; see ``list_ports_async``)."""
    from serial.tools import list_ports as pyserial_list_ports

    return sort_ports(port_info(info) for info in pyserial_list_ports.comports())


async def list_ports_async() -> list[PortInfo]:
    """``list_ports`` off the event loop: enumeration can take a moment on some systems."""
    return await asyncio.to_thread(list_ports)
