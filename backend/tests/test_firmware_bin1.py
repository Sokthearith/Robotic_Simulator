"""The firmware's binary protocol v1 (``bin1``, ADR-0020, P6-T13), from the host side.

Every conformance check already runs in both encodings against the firmware's
PC build (``test_firmware_native.py``, ``[json0]`` and ``[bin1]``). Here, what
only a session in bin1 shows, against ``native_device`` over a pty and TCP:

- the switch (``SET_ENCODING``: ``ACK`` in v0, then bin1) and its refusal;
- a host that stops mid-bin1: the channels stop within ``watchdog_ms``, the
  device sends ``FAULT WATCHDOG`` in bin1 and a new v0 session opens;
- a new TCP connection starts in v0 at once, whatever the last one used;
- the backend's ``DeviceClient`` negotiating bin1 and streaming telemetry;
- the ``--native`` bandwidth measurement in bin1: 2 channels × 3 fields at
  500 Hz in at most 25 % of a 921,600 baud link (DEVICE_PROTOCOL.md §8);
- and, when PlatformIO is installed, the firmware's own bin1 unit tests
  (``pio test -e native -f test_protocol_bin1``) with every frame its encoder
  built checked by the Python codec (``make_protocol_vectors.py --verify-bin1``).

Build the program first: ``pio run -e native_device -d firmware`` (or set
``ROBOSIM_FIRMWARE_BIN``, as CI does: then a missing binary fails).
"""

from __future__ import annotations

import importlib.util
import os
import shutil
import subprocess
import sys
import time
from collections.abc import AsyncIterator
from pathlib import Path

import pytest

from robotic_simulator.conformance import SpawnTarget
from robotic_simulator.conformance.hosts import RawHost, until
from robotic_simulator.conformance.targets import DeviceProcess
from robotic_simulator.hardware.devices.client import DeviceClient
from robotic_simulator.hardware.protocol import messages as m

REPO = Path(__file__).resolve().parents[2]
FIRMWARE = REPO / "firmware"
DEFAULT_BINARY = FIRMWARE / ".pio" / "build" / "native_device" / "program"
CONFIGURED = os.environ.get("ROBOSIM_FIRMWARE_BIN")
BINARY = Path(CONFIGURED) if CONFIGURED else DEFAULT_BINARY
BUILT = BINARY.is_file() and os.access(BINARY, os.X_OK)
WATCHDOG_MS = 250

needs_program = [
    pytest.mark.skipif(sys.platform == "win32", reason="pseudo-terminals need Linux or macOS"),
    pytest.mark.skipif(
        not BUILT and not CONFIGURED,
        reason="the firmware's PC build isn't built: pio run -e native_device -d firmware "
        "(or set ROBOSIM_FIRMWARE_BIN)",
    ),
]


def _tool(name: str):  # noqa: ANN202 - a module loaded from tools/
    spec = importlib.util.spec_from_file_location(name, REPO / "tools" / f"{name}.py")
    assert spec and spec.loader
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


@pytest.fixture(params=["pty", "tcp"])
async def device(request: pytest.FixtureRequest) -> AsyncIterator[DeviceProcess]:
    assert BUILT, f"ROBOSIM_FIRMWARE_BIN={CONFIGURED}: no such executable"
    target = SpawnTarget([str(BINARY)], request.param, channels=2, watchdog_ms=WATCHDOG_MS)
    started = await target.start()
    assert isinstance(started, DeviceProcess)
    try:
        yield started
    finally:
        await started.stop()


async def _bin1_host(device: DeviceProcess) -> RawHost:
    """A raw host after HELLO and ``SET_ENCODING bin1`` (heartbeats off)."""
    host = RawHost(await device.open(), WATCHDOG_MS)
    hello = await host.request(m.Hello, host="test", protocols=[0])
    assert isinstance(hello, m.HelloAck) and hello.encodings == ["json0", "bin1"], hello
    await host.use_encoding("bin1")
    return host


async def _back_to_json0(host: RawHost) -> None:
    """``SET_ENCODING json0`` from bin1. (RawHost.use_encoding only switches to bin1.)
    The device answers in bin1 and then reads v0; nothing else comes until we ask."""
    ack = await host.request(m.SetEncoding, encoding="json0")
    assert isinstance(ack, m.Ack), ack
    assert host.decoder.encoding == "bin1"  # the ACK came in bin1
    host.decoder.switch("json0")
    host.encoding = "json0"


@pytest.mark.parametrize("_", [None], ids=[""])
class TestSession:
    pytestmark = needs_program

    async def test_the_switch_and_its_refusal(self, device: DeviceProcess, _: None) -> None:
        host = RawHost(await device.open(), WATCHDOG_MS)
        try:
            await host.request(m.Hello, host="test", protocols=[0])
            for name in ("bin2", "BIN1", "bin1 ", "json0json0json0json0"):
                nack = await host.expect_nack("CONFIG", m.SetEncoding, encoding=name)
                assert name[:15] in nack.msg, nack  # (a long name is quoted cut short)
                assert host.encoding == "json0"
            await host.use_encoding("json0")  # already v0: ACK, nothing changes
            await host.use_encoding("bin1")  # ACK in v0, then bin1 both ways
            assert host.decoder.encoding == "bin1"
            status = await host.request(m.GetStatus)
            assert isinstance(status, m.Status) and status.state == "idle", status
            await _back_to_json0(host)  # ACK in bin1, then v0 again
            assert host.decoder.encoding == "json0"
            assert isinstance(await host.request(m.GetStatus), m.Status)
            # Every reply after the first switch decoded: nothing dropped either way.
            stats = host.decoder.stats
            dropped = {k: v for k, v in stats.items() if k not in ("received", "debug")}
            assert not any(dropped.values()), dropped
        finally:
            await host.close()

    async def test_a_host_that_stops_mid_bin1(self, device: DeviceProcess, _: None) -> None:
        """The channels stop within watchdog_ms, FAULT WATCHDOG comes in bin1, then v0."""
        host = await _bin1_host(device)
        try:
            await host.expect_ack(m.Enable)
            await host.expect_ack(m.SetVelocity, ch=0, vel=2.0)
            await host.expect_ack(m.SetVelocity, ch=1, vel=-2.0)
            start = len(host.inbox)
            silent_since = host.last_write
            _, fault = await host.wait(
                lambda r: isinstance(r, m.Fault) and r.code == "WATCHDOG", 1.0, start
            )
            elapsed = time.monotonic() - silent_since
            assert WATCHDOG_MS / 1000 - 0.02 <= elapsed <= WATCHDOG_MS / 1000 + 0.15, elapsed
            assert host.decoder.encoding == "json0"  # the fault came in bin1; the '\n' after it
            # A new session, in v0 (the host's first write starts with '\n').
            hello = await host.request(m.Hello, host="again", protocols=[0])
            assert isinstance(hello, m.HelloAck), hello
            status = await host.request(m.GetStatus)
            assert isinstance(status, m.Status)
            assert status.state == "fault"
            assert [c.fault for c in status.channels] == ["WATCHDOG", "WATCHDOG"]
            for ch in (0, 1):
                fb = await host.request(m.GetFeedback, ch=ch)
                assert abs(fb.vel) < 2.0, fb  # decelerating or stopped, not driving on

            async def still() -> bool:
                fbs = [await host.request(m.GetFeedback, ch=ch) for ch in (0, 1)]
                return all(abs(fb.vel) < 1e-3 for fb in fbs)

            await until(still, 2.0)
        finally:
            await host.close()

    async def test_a_new_tcp_connection_starts_in_v0(self, device: DeviceProcess, _: None) -> None:
        if device.link != "tcp":
            pytest.skip("a serial link has no connections: the watchdog brings it back to v0")
        first = await _bin1_host(device)
        await first.close()
        second = RawHost(await device.open(), WATCHDOG_MS)
        try:
            t0 = time.monotonic()
            hello = await second.request(m.Hello, host="next", protocols=[0], timeout=0.2)
            assert isinstance(hello, m.HelloAck), hello
            assert time.monotonic() - t0 < WATCHDOG_MS / 1000  # not after the watchdog
        finally:
            await second.close()

    async def test_device_client_negotiates_bin1(self, device: DeviceProcess, _: None) -> None:
        telemetry: list[m.Telemetry] = []
        client = DeviceClient(await device.open(), on_telemetry=telemetry.append)
        try:
            info = await client.connect()
            assert info.hello.encodings == ["json0", "bin1"]
            await client.stop(mode="disable")
            await client.request(m.SetTelemetry, rate_hz=500, fields=["pos", "vel", "err"])
            assert not await client.negotiate_encoding()
            assert client.encoding == "bin1"
            await until(lambda: len(telemetry) >= 50, 2.0)
            assert all(len(t.d) == 2 and all(len(row) == 3 for row in t.d) for t in telemetry)
            await client.request(m.SetTelemetry, rate_hz=0, fields=["pos"])
        finally:
            await client.close()


@pytest.mark.parametrize(("channels", "fields"), [(2, 3), (7, 5)])
def test_native_bandwidth_in_bin1(channels: int, fields: int) -> None:
    """``measure_bandwidth.py --native PROGRAM --encoding bin1``: every frame is as long
    as the table says (the size doesn't depend on the values), and 2 × 3 at 500 Hz
    takes at most 25 % of 921,600 baud."""
    for mark in needs_program:
        if mark.args[0]:
            pytest.skip(mark.kwargs["reason"])
    tool = _tool("measure_bandwidth")
    longest, mean, count = tool.measure_native(
        BINARY, channels, fields, seconds=0.3, encoding="bin1"
    )
    assert count >= 10
    assert longest == mean == tool.table("bin1")[channels, fields]
    if (channels, fields) == (2, 3):
        assert longest == 41
        assert 500 * longest / 92_160 <= 0.25


def _find_pio() -> str | None:
    found = shutil.which("pio") or shutil.which("platformio")
    if found:
        return found
    default = Path.home() / ".platformio" / "penv" / "bin" / "pio"
    return str(default) if default.is_file() else None


@pytest.mark.skipif(sys.platform == "win32", reason="the native unit tests need a POSIX host")
def test_firmware_unit_tests_and_frames_python_reads(tmp_path: Path) -> None:
    """The firmware's bin1 codec against the shared vectors (in C++), and every frame
    its encoder built read back unchanged by the Python codec."""
    pio = _find_pio()
    if pio is None:
        pytest.skip("PlatformIO isn't installed: can't run the firmware's native tests")
    frames = tmp_path / "frames.bin"
    run = subprocess.run(
        [pio, "test", "-e", "native", "-d", str(FIRMWARE), "-f", "test_protocol_bin1"],
        capture_output=True,
        text=True,
        timeout=900,
        check=False,
        env={**os.environ, "ROBOSIM_BIN1_FRAMES_FILE": str(frames)},
    )
    assert run.returncode == 0, run.stdout[-4000:] + run.stderr[-4000:]
    vectors = _tool("make_protocol_vectors")
    assert frames.stat().st_size > 10_000
    assert vectors.verify_bin1(frames) == 0
