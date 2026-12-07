"""Transports: bytes in and out of a link (ADR-0008). See ``base.py`` for the contract.

- ``LoopbackTransport`` / ``loopback_pair``: in memory, for tests and the in-process FakeDevice
- ``SerialTransport``: a serial port (USB CDC, USB-UART bridge, pseudo-terminal)
- ``PtyTransport`` / ``open_pty``: the device end of a pseudo-terminal (Linux, macOS)
- ``TcpTransport``: a device on the network (Wi-Fi boards, ADR-0010), the backend's end
- ``TcpServerTransport`` / ``serve_tcp``: the device end of TCP, for FakeDevice and the tests
"""

from robotic_simulator.hardware.transports.base import Transport, TransportClosed, TransportError
from robotic_simulator.hardware.transports.loopback import LoopbackTransport, loopback_pair
from robotic_simulator.hardware.transports.pty import PtyTransport, open_pty
from robotic_simulator.hardware.transports.serial import DEFAULT_BAUD, SerialTransport
from robotic_simulator.hardware.transports.tcp import (
    CONNECT_TIMEOUT_S,
    DEFAULT_TCP_PORT,
    ConnectTimeout,
    TcpServerTransport,
    TcpTransport,
    serve_tcp,
)

__all__ = [
    "CONNECT_TIMEOUT_S",
    "DEFAULT_BAUD",
    "DEFAULT_TCP_PORT",
    "ConnectTimeout",
    "LoopbackTransport",
    "PtyTransport",
    "SerialTransport",
    "TcpServerTransport",
    "TcpTransport",
    "Transport",
    "TransportClosed",
    "TransportError",
    "loopback_pair",
    "open_pty",
    "serve_tcp",
]
