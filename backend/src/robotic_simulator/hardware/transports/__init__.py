"""Transports: bytes in and out of a link (ADR-0008). See ``base.py`` for the contract.

- ``LoopbackTransport`` / ``loopback_pair``: in memory, for tests and the in-process FakeDevice
- ``SerialTransport``: a serial port (USB CDC, USB-UART bridge, pseudo-terminal)
- ``PtyTransport`` / ``open_pty``: the device end of a pseudo-terminal (Linux, macOS)
"""

from robotic_simulator.hardware.transports.base import Transport, TransportClosed, TransportError
from robotic_simulator.hardware.transports.loopback import LoopbackTransport, loopback_pair
from robotic_simulator.hardware.transports.pty import PtyTransport, open_pty
from robotic_simulator.hardware.transports.serial import DEFAULT_BAUD, SerialTransport

__all__ = [
    "DEFAULT_BAUD",
    "LoopbackTransport",
    "PtyTransport",
    "SerialTransport",
    "Transport",
    "TransportClosed",
    "TransportError",
    "loopback_pair",
    "open_pty",
]
