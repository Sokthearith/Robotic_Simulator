"""The device conformance suite (device_conformance.py) against FakeDevice, over
a pseudo-terminal and over TCP.

FakeDevice runs as its command line does for the UI and the browser e2e test:
its own process, hooks on stdin, serving on a pseudo-terminal
(``python -m robotic_simulator.hardware.devices.fake --pty``) or on TCP like a
Wi-Fi board (``--tcp 127.0.0.1:0``, ADR-0010). That is how the firmware's PC
build runs too (test_firmware_native.py), so the runs differ only in the
program and the link. Every scenario runs over both links (``[pty]`` and
``[tcp]`` in the test ids). Pseudo-terminals need Linux or macOS.

The shared suite opens its links with ``SerialTransport.open(device.port)``.
For the TCP runs, ``device.port`` is the address the program printed
(``127.0.0.1:PORT``) and the suite's ``SerialTransport`` is swapped for
``TcpLink``, which opens a ``TcpTransport`` to it: the scenarios stay the same
bytes over another link, as ADR-0010 promises, without a transport hook in
the shared file. The one scenario that names the transport (the device
manager's ``hw.device``) has a TCP twin here.
"""

from __future__ import annotations

import asyncio
import queue
import re
import subprocess
import sys
import threading
from collections.abc import AsyncIterator, Awaitable, Callable
from typing import Any

import device_conformance
import pytest
from device_conformance import (
    START_TIMEOUT_S,
    TELEMETRY_FIELDS,
    WATCHDOG_MS,
    DeviceConformance,
    DeviceProcess,
    TelemetryFrame,
    _get,
    _pump,
    until,
)

from robotic_simulator.hardware.manager import ConnectSpec, DeviceChanged, DeviceManager
from robotic_simulator.hardware.transports import TcpTransport

pytestmark = pytest.mark.skipif(
    sys.platform == "win32", reason="pseudo-terminals need Linux or macOS"
)

ADDRESS = re.compile(r"^127\.0\.0\.1:(\d+)$")


def split_address(address: str) -> tuple[str, int]:
    match = ADDRESS.match(address)
    assert match, address
    return "127.0.0.1", int(match.group(1))


class TcpLink:
    """Stands in for ``SerialTransport`` in the shared suite: ``open(address)`` over TCP."""

    @staticmethod
    async def open(address: str) -> TcpTransport:
        return await TcpTransport.open(*split_address(address))


class TcpDeviceProcess(DeviceProcess):
    """A device program listening on TCP: its first stdout line is ``127.0.0.1:PORT``."""

    @classmethod
    async def start(cls, argv: list[str]) -> DeviceProcess:
        proc = subprocess.Popen(
            argv,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            encoding="utf-8",
            bufsize=1,
        )
        lines: queue.Queue[str | None] = queue.Queue()
        assert proc.stdout is not None and proc.stderr is not None
        threading.Thread(target=_pump, args=(proc.stdout, lines.put), daemon=True).start()
        errors: list[str] = []
        threading.Thread(target=_pump, args=(proc.stderr, errors.append), daemon=True).start()
        first = await asyncio.to_thread(_get, lines, START_TIMEOUT_S)
        if first is None or not ADDRESS.match(first.strip()):
            proc.kill()
            proc.wait()
            for pipe in (proc.stdin, proc.stdout, proc.stderr):
                pipe.close()
            raise AssertionError(f"{argv[0]} didn't print an address: {first!r} {''.join(errors)}")
        device = cls(proc, first.strip(), lines)
        device.stderr = errors
        return device


class TestFakeDeviceConformance(DeviceConformance):
    @pytest.fixture
    def device_command(self) -> list[str]:
        return [sys.executable, "-m", "robotic_simulator.hardware.devices.fake"]

    @pytest.fixture
    def identity(self) -> dict[str, str]:
        return {"device": "fake-device", "board": "fake", "uid": "FAKE0001"}

    @pytest.fixture(params=["pty", "tcp"])
    def link_kind(self, request: pytest.FixtureRequest, monkeypatch: pytest.MonkeyPatch) -> str:
        if request.param == "tcp":
            monkeypatch.setattr(device_conformance, "SerialTransport", TcpLink)
        return request.param

    @pytest.fixture
    async def start_device(
        self, device_command: list[str], link_kind: str
    ) -> AsyncIterator[Callable[..., Awaitable[DeviceProcess]]]:
        """As the shared fixture, over ``link_kind``: ``--pty``, or ``--tcp 127.0.0.1:0``."""
        started: list[DeviceProcess] = []
        where = ["--pty"] if link_kind == "pty" else ["--tcp", "127.0.0.1:0"]
        process = DeviceProcess if link_kind == "pty" else TcpDeviceProcess

        async def start(channels: int = 2, watchdog_ms: int = WATCHDOG_MS) -> DeviceProcess:
            argv = [
                *device_command,
                *where,
                "--channels",
                str(channels),
                "--watchdog-ms",
                str(watchdog_ms),
            ]
            device = await process.start(argv)
            started.append(device)
            return device

        yield start
        for device in started:
            await device.stop()

    async def test_the_backend_connects_through_the_device_manager(
        self, device: DeviceProcess, identity: dict[str, str], link_kind: str
    ) -> None:
        if link_kind == "pty":
            await super().test_the_backend_connects_through_the_device_manager(device, identity)
            return
        # The TCP twin: hw.connect {transport: "tcp", host, port} as the UI sends it.
        host, port = split_address(device.port)
        manager = DeviceManager(status_period=0.05)
        events: list[Any] = []
        manager.attach("A", events.append)
        try:
            dev = await manager.connect("A", ConnectSpec("tcp", host=host, port=port))
            assert dev.client.ack_timeout == 0.3  # DEVICE_PROTOCOL.md §5, over Wi-Fi
            (connected,) = [e for e in events if isinstance(e, DeviceChanged)]
            assert connected.status == "connected"
            assert connected.transport == {"kind": "tcp", "host": host, "port": port}
            assert connected.info is not None and connected.capabilities is not None
            assert {k: connected.info[k] for k in identity} == identity
            assert connected.telemetry == tuple(TELEMETRY_FIELDS)
            await until(lambda: sum(isinstance(e, TelemetryFrame) for e in events) >= 5, 1.0)
            await manager.disconnect("A", dev.id)
            assert manager.devices == {}
        finally:
            await manager.shutdown()
