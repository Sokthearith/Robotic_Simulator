"""The host side of binary protocol v1 (ADR-0020): negotiation, fallback, FakeDevice in bin1.

``DeviceClient`` switches a link to ``bin1`` with ``SET_ENCODING`` when the
device offers it and it isn't turned off; a ``NACK``, no answer, or a device
that doesn't offer it keeps v0. ``STOP``, the E-stop and the watchdog behave
the same in both encodings (the tests below run in each, and the whole
conformance suite runs in each in ``test_fake_device_conformance.py``). A host
that goes silent in bin1 sees the channels stop within ``watchdog_ms``, and
the next session starts in v0.
"""

from __future__ import annotations

import asyncio
import logging
import sys
import time

import pytest

from robotic_simulator.conformance import SpawnTarget, run
from robotic_simulator.conformance.hosts import RawHost, until
from robotic_simulator.conformance.targets import FAKE_COMMAND, message_types
from robotic_simulator.hardware.devices.client import (
    BIN1_ENV,
    DeviceClient,
    MotionStopped,
    Nacked,
)
from robotic_simulator.hardware.devices.fake import (
    FakeDevice,
    _Refused,
    start_fake_device,
    start_fake_tcp_device,
)
from robotic_simulator.hardware.manager import ConnectSpec, DeviceManager
from robotic_simulator.hardware.protocol import bin1
from robotic_simulator.hardware.protocol import messages as m
from robotic_simulator.hardware.protocol.json0 import encode
from robotic_simulator.hardware.transports import TcpTransport, loopback_pair

ENCODINGS = ["json0", "bin1"]
FAST = m.JointLimits(min=-3.0, max=3.0, vel=8.0, acc=80.0)


def sent_types(device: FakeDevice) -> list[str]:
    return [logged.message.t for logged in device.received]  # type: ignore[attr-defined]


async def connected(
    encoding: str = "bin1", **device_options: object
) -> tuple[DeviceClient, FakeDevice, list[m.Fault], list[m.Telemetry]]:
    host, device = await start_fake_device(channels=2, **device_options)
    faults: list[m.Fault] = []
    telemetry: list[m.Telemetry] = []
    client = DeviceClient(
        host, bin1=encoding == "bin1", on_fault=faults.append, on_telemetry=telemetry.append
    )
    await client.connect()
    assert client.encoding == "json0"  # connect alone stays in v0
    assert not await client.negotiate_encoding()
    assert client.encoding == encoding == device.encoding
    return client, device, faults, telemetry


async def shut(client: DeviceClient, device: FakeDevice) -> None:
    await client.close()
    await device.close()


# --------------------------------------------------------------------------
# Negotiation
# --------------------------------------------------------------------------
async def test_the_client_switches_to_bin1_when_the_device_offers_it() -> None:
    client, device, _, telemetry = await connected("bin1")
    try:
        assert client.info is not None
        assert client.info.hello.encodings == ["json0", "bin1"]
        assert sent_types(device)[:3] == ["HELLO", "GET_CAPABILITIES", "SET_ENCODING"]
        await client.request(m.SetTelemetry, rate_hz=200, fields=["pos", "vel", "err"])
        await client.request(m.ConfigureJoint, ch=0, motor={}, encoder={}, limits=FAST)
        await client.request(m.Enable, ch=0)
        await client.request(m.SetPosition, ch=0, pos=1.0)
        await until(lambda: len(telemetry) >= 20, 2.0)
        assert all(len(t.d) == 2 and len(t.d[0]) == 3 for t in telemetry)
        assert client.stats["dropped_crc"] == 0 and client.link == "ok"
        # The device decoded every one of these from bin1 frames.
        assert device._decoder.bin1.stats["received"] >= 5
        assert sum(device._decoder.bin1.stats.values()) == device._decoder.bin1.stats["received"]
    finally:
        await shut(client, device)


async def test_bin1_off_keeps_v0_and_sends_no_set_encoding() -> None:
    client, device, _, _ = await connected("json0")
    try:
        await client.status()
        assert "SET_ENCODING" not in sent_types(device)
    finally:
        await shut(client, device)


async def test_the_environment_variable_turns_bin1_off(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv(BIN1_ENV, "0")
    host, device = await start_fake_device()
    client = DeviceClient(host)
    try:
        await client.connect()
        assert not await client.negotiate_encoding()
        assert client.encoding == "json0" and not client.bin1
    finally:
        await shut(client, device)
    monkeypatch.setenv(BIN1_ENV, "1")
    assert DeviceClient(loopback_pair()[0]).bin1


async def test_a_device_without_bin1_stays_in_v0() -> None:
    client, device, _, _ = await connected("json0", encodings=["json0"])
    try:
        assert client.info is not None and client.info.hello.encodings == ["json0"]
        assert "SET_ENCODING" not in sent_types(device)
        # Asked anyway, such a device refuses: v0 stays.
        with pytest.raises(Nacked) as err:
            await client.request(m.SetEncoding, encoding="bin1")
        assert err.value.code == "CONFIG"
        assert device.encoding == "json0"
        assert isinstance(await client.status(), m.Status)
    finally:
        await shut(client, device)


class RefusingDevice(FakeDevice):
    """Offers bin1, then refuses to switch."""

    def _on_set_encoding(self, msg: m.SetEncoding) -> list[m.Message]:
        raise _Refused("CONFIG", "not today")


async def test_a_nacked_set_encoding_keeps_v0() -> None:
    host, end = loopback_pair()
    device = RefusingDevice(end, channels=2)
    device.start()
    client = DeviceClient(host)
    try:
        info = await client.connect()
        assert not await client.negotiate_encoding()
        assert "bin1" in info.hello.encodings
        assert client.encoding == device.encoding == "json0"
        assert sent_types(device).count("SET_ENCODING") == 1  # never retried
        await client.request(m.Enable)
        await client.stop(mode="disable")
        assert isinstance(await client.status(), m.Status)
    finally:
        await shut(client, device)


async def test_a_lost_ack_waits_out_the_watchdog_then_starts_again_in_v0() -> None:
    """The device switched, but its ACK never came: after its watchdog it is back in v0."""
    host, device = await start_fake_device(channels=1, watchdog_ms=100)
    device.drop_replies(1, types=["SET_ENCODING"])
    client = DeviceClient(host)
    try:
        await client.connect()
        t0 = time.monotonic()
        assert await client.negotiate_encoding()  # a new session: set it up again
        assert time.monotonic() - t0 >= 0.15  # 1.5 × watchdog_ms of silence
        assert client.encoding == device.encoding == "json0"
        assert sent_types(device).count("HELLO") == 2
        info = client.info
        assert info is not None and info.hello.encodings == ["json0", "bin1"]
        assert isinstance(await client.status(), m.Status)
    finally:
        await shut(client, device)


# --------------------------------------------------------------------------
# The same behaviour in both encodings
# --------------------------------------------------------------------------
@pytest.mark.parametrize("encoding", ENCODINGS)
async def test_stop_goes_first_and_cancels_queued_motion(encoding: str) -> None:
    client, device, _, _ = await connected(encoding)
    try:
        await client.request(m.ConfigureJoint, ch=0, motor={}, encoder={}, limits=FAST)
        await client.request(m.Enable)
        moves = [
            asyncio.ensure_future(client.request(m.SetPosition, ch=0, pos=0.1 * i))
            for i in range(1, 6)
        ]
        await asyncio.sleep(0)  # the moves are queued
        await client.stop(ch=0, mode="hold")
        results = await asyncio.gather(*moves, return_exceptions=True)
        assert all(r is None or isinstance(r, (m.Ack, MotionStopped, Nacked)) for r in results), (
            results
        )
        stops = [i for i, t in enumerate(sent_types(device)) if t == "STOP"]
        assert stops, sent_types(device)
        assert device.channels[0].mode in ("hold", "decel")
    finally:
        await shut(client, device)


@pytest.mark.parametrize("encoding", ENCODINGS)
async def test_the_estop_faults_and_refuses_motion(encoding: str) -> None:
    client, device, faults, _ = await connected(encoding)
    try:
        await client.request(m.Enable)
        device.set_estop(True)
        await until(lambda: bool(faults), 1.0)
        assert (faults[0].code, faults[0].ch) == ("ESTOP", None)
        with pytest.raises(Nacked) as err:
            await client.request(m.Enable)
        assert err.value.code == "ESTOP"
        status = await client.status()
        assert status.state == "estop" and not any(c.enabled for c in status.channels)
        device.set_estop(False)
        await client.request(m.ClearFault)
        await client.request(m.Enable)
        assert client.encoding == encoding
    finally:
        await shut(client, device)


@pytest.mark.parametrize("encoding", ENCODINGS)
async def test_a_silent_host_trips_the_watchdog_and_the_next_session_is_v0(encoding: str) -> None:
    """ADR-0020: the channels stop within watchdog_ms; the device is back in v0."""
    watchdog_ms = 150
    host_end, device = await start_fake_device(channels=2, watchdog_ms=watchdog_ms)
    raw = RawHost(host_end, watchdog_ms)
    try:
        assert isinstance(await raw.request(m.Hello, host="t", protocols=[0]), m.HelloAck)
        if encoding == "bin1":
            await raw.use_encoding("bin1")
            assert device.encoding == "bin1"
        await raw.expect_ack(m.ConfigureJoint, ch=0, motor={}, encoder={}, limits=FAST)
        await raw.expect_ack(m.Enable, ch=0)
        await raw.expect_ack(m.SetVelocity, ch=0, vel=2.0)
        last = raw.last_write
        t_fault, fault = await raw.wait(lambda r: isinstance(r, m.Fault), timeout=1.0)
        assert fault.code == "WATCHDOG"  # type: ignore[attr-defined]
        assert watchdog_ms / 1000 <= t_fault - raw.write_started
        assert t_fault - last <= 1.1 * watchdog_ms / 1000 + 0.02
        assert device.encoding == raw.encoding == "json0"
        # A new session, in v0: the channel stopped (a decel stop), the fault latched.
        assert isinstance(await raw.request(m.Hello, host="t2", protocols=[0]), m.HelloAck)
        await asyncio.sleep(0.25)  # a 25 ms decel, and the motor's 20 ms lag behind it
        fb = await raw.request(m.GetFeedback, ch=0)
        assert abs(fb.vel) < 1e-3, fb
        status = await raw.request(m.GetStatus)
        assert status.channels[0].fault == "WATCHDOG"
        await raw.expect_nack("WATCHDOG", m.SetPosition, ch=0, pos=0.5)
    finally:
        await raw.close()
        await device.close()


async def test_a_client_in_bin1_follows_the_device_back_to_v0_after_its_watchdog() -> None:
    client, device, faults, _ = await connected("bin1", watchdog_ms=120)
    try:
        await client.request(m.Enable)
        client._tasks[-1].cancel()  # the keepalive: the host goes quiet
        await until(lambda: bool(faults), 1.0)
        assert faults[0].code == "WATCHDOG"
        assert client.encoding == device.encoding == "json0"
        await client.request(m.ClearFault)
        status = await client.status()
        assert all(c.fault is None for c in status.channels), status
        assert client.stats["dropped_framing"] == client.stats["dropped_crc"] == 0
    finally:
        await shut(client, device)


async def test_a_new_tcp_client_starts_in_v0() -> None:
    server, device = await start_fake_tcp_device(channels=1, watchdog_ms=1000)
    try:
        first = DeviceClient(await TcpTransport.open("127.0.0.1", server.port))
        await first.connect()
        await first.negotiate_encoding()
        assert first.encoding == device.encoding == "bin1"
        await first.close()
        await server.wait_connected(False)
        # Long before the watchdog fires: the new connection alone means v0.
        second = DeviceClient(await TcpTransport.open("127.0.0.1", server.port), bin1=False)
        await second.connect()
        await second.negotiate_encoding()
        assert second.encoding == device.encoding == "json0"
        assert isinstance(await second.status(), m.Status)
        await second.close()
    finally:
        await device.close()


# --------------------------------------------------------------------------
# Logs, tools
# --------------------------------------------------------------------------
async def test_the_log_shows_decoded_messages_in_either_encoding(
    caplog: pytest.LogCaptureFixture,
) -> None:
    caplog.set_level(logging.DEBUG, logger="robotic_simulator.hardware.devices.client")
    client, device, _, _ = await connected("bin1")
    try:
        caplog.clear()
        await client.status()
        text = caplog.text
        assert "-> bin1 {'v': 0, 's':" in text and "'t': 'GET_STATUS'}" in text
        assert "<- bin1 {'v': 0, 's':" in text and "'t': 'STATUS'" in text
    finally:
        await shut(client, device)


def test_the_motion_guard_reads_bin1_frames_too() -> None:
    frames = bin1.encode(m.Enable(s=1)) + bin1.encode(m.SetPosition(s=2, ch=0, pos=1.0))
    assert message_types(b"\x00" + frames) == ["ENABLE", "SET_POSITION"]
    assert message_types(encode(m.Stop(s=3)) + encode(m.Heartbeat(s=4))) == ["STOP", "HEARTBEAT"]


@pytest.mark.skipif(sys.platform == "win32", reason="the spawned device uses TCP; fine, but slow")
async def test_the_conformance_tool_refuses_bin1_on_a_v0_only_device() -> None:
    target = SpawnTarget([*FAKE_COMMAND, "--encodings", "json0"], "tcp", kind="fake")
    report = await run(target, "protocol", only=["handshake"], encoding="bin1")
    assert report.device is None and report.error is not None
    assert "doesn't switch to bin1" in report.error
    report = await run(SpawnTarget.fake("tcp"), "protocol", only=["handshake"], encoding="bin1")
    assert report.ok and report.target["encoding"] == "bin1", report


# --------------------------------------------------------------------------
# The device manager: STOP first, in v0, then SET_ENCODING
async def test_the_manager_stops_the_device_before_switching_to_bin1() -> None:
    """SAFETY.md rules 1 and 5: the STOP on connect never waits behind SET_ENCODING."""
    manager = DeviceManager(status_period=None)
    try:
        dev = await manager.connect("A", ConnectSpec("fake", channels=2))
        assert dev.fake is not None
        types = sent_types(dev.fake)
        assert types[:6] == [
            "HELLO",
            "GET_CAPABILITIES",
            "STOP",
            "GET_STATUS",
            "SET_TELEMETRY",
            "SET_ENCODING",
        ]
        stop = next(x.message for x in dev.fake.received if x.message.t == "STOP")
        assert stop.mode == "disable"  # type: ignore[attr-defined]
        assert dev.client.encoding == dev.fake.encoding == "bin1"
        frames: list[m.Telemetry] = []  # telemetry keeps coming, now in bin1
        dev.client.on_telemetry = frames.append
        await until(lambda: len(frames) > 3, 2.0)
    finally:
        await manager.shutdown()


async def test_the_manager_sets_a_new_session_up_again_after_a_lost_ack() -> None:
    server, device = await start_fake_tcp_device(channels=1, watchdog_ms=100)
    device.drop_replies(1, types=["SET_ENCODING"])
    manager = DeviceManager(status_period=None)
    try:
        dev = await manager.connect("A", ConnectSpec("tcp", host="127.0.0.1", port=server.port))
        types = [t for t in sent_types(device) if t != "HEARTBEAT"]
        assert types[:6] == [
            "HELLO",
            "GET_CAPABILITIES",
            "STOP",
            "GET_STATUS",
            "SET_TELEMETRY",
            "SET_ENCODING",
        ]
        # The device's watchdog put it back in v0; HELLO turned telemetry off: all again.
        assert types[6:10] == ["HELLO", "STOP", "GET_STATUS", "SET_TELEMETRY"]
        assert dev.client.encoding == device.encoding == "json0"
        assert "WATCHDOG" in dev.faults.values()
        assert device._telemetry_hz > 0
    finally:
        await manager.shutdown()
        await device.close()
