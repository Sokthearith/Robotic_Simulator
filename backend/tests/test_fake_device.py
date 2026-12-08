"""FakeDevice, the device side of protocol v0 (Phase 2, P2-T3).

The tests talk to it as a host would: protocol v0 lines over a loopback link
(or a pseudo-terminal), through the codec, with no DeviceClient involved.
"""

from __future__ import annotations

import asyncio
import contextlib
import math
import os
import subprocess
import sys
import time
from collections.abc import AsyncIterator

import pytest

from robotic_simulator.hardware.devices.fake import (
    CONFIG,
    FEATURES,
    LAG_S,
    NOT_ENABLED,
    STOPPED,
    FakeDevice,
    _parse,
    device_options,
    main,
    run_command,
    start_fake_device,
)
from robotic_simulator.hardware.protocol import messages as m
from robotic_simulator.hardware.protocol.capabilities import CapabilitiesCollector
from robotic_simulator.hardware.protocol.json0 import Json0Decoder, Received, encode, frame
from robotic_simulator.hardware.transports import (
    SerialTransport,
    Transport,
    TransportClosed,
    open_pty,
)

needs_pty = pytest.mark.skipif(sys.platform == "win32", reason="pseudo-terminals need Linux/macOS")

# Fast motors keep the tests short: 1 rad takes about 0.3 s.
FAST = m.JointLimits(min=-3.0, max=3.0, vel=8.0, acc=80.0)


class Host:
    """The host side of a link, at the message level: send, and collect what comes back."""

    def __init__(self, transport: Transport) -> None:
        self.transport = transport
        self.decoder = Json0Decoder("device")
        self.seq = m.SequenceCounter(1)
        self.inbox: list[tuple[float, m.Message]] = []
        self._changed = asyncio.Event()
        self._task = asyncio.create_task(self._read())
        self._heartbeat: asyncio.Task[None] | None = None

    def start_heartbeat(self, period: float = 0.25 / 3) -> None:
        """Send HEARTBEAT every ``period``, as a client does when idle."""

        async def beat() -> None:
            with contextlib.suppress(TransportClosed):
                while True:
                    await self.send(self.make(m.Heartbeat))
                    await asyncio.sleep(period)

        self._heartbeat = asyncio.create_task(beat())

    async def stop_heartbeat(self) -> None:
        if self._heartbeat is not None:
            self._heartbeat.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await self._heartbeat
            self._heartbeat = None

    async def _read(self) -> None:
        with contextlib.suppress(TransportClosed):
            while True:
                for event in self.decoder.feed(await self.transport.read()):
                    if isinstance(event, Received):
                        self.inbox.append((time.monotonic(), event.message))
                        self._changed.set()

    def make(self, cls: type[m.Message], **fields: object) -> m.Message:
        return cls(s=self.seq.next(), **fields)

    async def send(self, *messages: m.Message) -> None:
        """All in one write, so the device decodes them in one go."""
        await self.transport.write(b"".join(encode(msg) for msg in messages))

    async def wait(self, match, timeout: float = 1.0, start: int = 0) -> tuple[float, m.Message]:
        async def find() -> tuple[float, m.Message]:
            seen = start
            while True:
                for item in self.inbox[seen:]:
                    if match(item[1]):
                        return item
                seen = max(seen, len(self.inbox))
                self._changed.clear()
                await self._changed.wait()

        return await asyncio.wait_for(find(), timeout)

    async def request(self, cls: type[m.Message], timeout: float = 1.0, **fields: object):
        msg = self.make(cls, **fields)
        start = len(self.inbox)
        await self.send(msg)
        _, reply = await self.wait(lambda r: getattr(r, "re", None) == msg.s, timeout, start)
        return reply

    async def expect_ack(self, cls: type[m.Message], **fields: object) -> None:
        reply = await self.request(cls, **fields)
        assert isinstance(reply, m.Ack), reply

    async def expect_nack(self, code: str, cls: type[m.Message], **fields: object) -> m.Nack:
        reply = await self.request(cls, **fields)
        assert isinstance(reply, m.Nack) and reply.code == code, reply
        return reply

    async def no_reply(self, cls: type[m.Message], wait: float = 0.15, **fields: object) -> None:
        msg = self.make(cls, **fields)
        await self.send(msg)
        await asyncio.sleep(wait)
        assert not [r for _, r in self.inbox if getattr(r, "re", None) == msg.s]

    def of_type(self, t: str) -> list[m.Message]:
        return [msg for _, msg in self.inbox if msg.t == t]

    async def close(self) -> None:
        await self.stop_heartbeat()
        await self.transport.close()
        self._task.cancel()
        with contextlib.suppress(asyncio.CancelledError):
            await self._task


@pytest.fixture
async def rig() -> AsyncIterator[tuple[Host, FakeDevice]]:
    """A 2-channel FakeDevice over loopback, after HELLO, with fast limits and heartbeats."""
    transport, device = await start_fake_device(channels=2, limits=FAST)
    host = Host(transport)
    reply = await host.request(m.Hello, host="test", protocols=[0])
    assert isinstance(reply, m.HelloAck)
    host.start_heartbeat()
    yield host, device
    await host.close()
    await device.close()


async def feedback(host: Host, ch: int = 0) -> m.Feedback:
    reply = await host.request(m.GetFeedback, ch=ch)
    assert isinstance(reply, m.Feedback)
    return reply


async def enable(host: Host, ch: int | None = None) -> None:
    await host.expect_ack(m.Enable, ch=ch)


# --------------------------------------------------------------------------
# Handshake, identity, version
async def test_handshake_is_fast_and_reports_identity_and_capabilities() -> None:
    transport, device = await start_fake_device(channels=2)
    host = Host(transport)
    try:
        t0 = time.monotonic()
        hello = await host.request(m.Hello, host="test", protocols=[0])
        caps = await host.request(m.GetCapabilities)
        assert time.monotonic() - t0 < 0.05  # plan acceptance: < 50 ms over loopback
        assert isinstance(hello, m.HelloAck)
        assert (hello.protocol, hello.channels, hello.encodings) == (0, 2, ["json0", "bin1"])
        assert (hello.device, hello.board) == ("fake-device", "fake")
        assert isinstance(caps, m.Capabilities)
        assert [c.ch for c in caps.channels] == [0, 1]
        assert caps.watchdog_ms == 250
        assert set(caps.channels[0].telemetry) == {"pos", "vel", "cur", "err", "out"}
    finally:
        await host.close()
        await device.close()


async def test_a_big_board_sends_capabilities_over_several_lines() -> None:
    # ADR-0009: one GET_CAPABILITIES, several CAPABILITIES lines with "more".
    transport, device = await start_fake_device(channels=4)
    host = Host(transport)
    try:
        request = host.make(m.GetCapabilities)
        await host.send(request)
        await host.wait(lambda r: getattr(r, "re", None) == request.s and not r.more)
        parts = [r for _, r in host.inbox if getattr(r, "re", None) == request.s]
        assert len(parts) >= 2 and all(p.more for p in parts[:-1]) and parts[-1].more is None
        collector = CapabilitiesCollector(request.s)
        merged = [collector.add(p) for p in parts][-1]
        assert merged is not None and [c.ch for c in merged.channels] == [0, 1, 2, 3]
    finally:
        await host.close()
        await device.close()


async def test_more_channels_than_a_status_line_holds_are_refused() -> None:
    transport, device = await start_fake_device(channels=7)  # a 6-DOF arm fits
    await device.close()
    with pytest.raises(ValueError, match="STATUS or TELEMETRY"):
        FakeDevice(transport, channels=8)


async def test_an_unknown_version_is_nacked_unsupported_version(rig) -> None:
    host, _ = rig
    await host.transport.write(frame(b'{"v":1,"s":40,"t":"GET_STATUS"}'))
    _, reply = await host.wait(lambda r: getattr(r, "re", None) == 40)
    assert isinstance(reply, m.Nack) and reply.code == "UNSUPPORTED_VERSION"
    await host.expect_nack("UNSUPPORTED_VERSION", m.Hello, host="future", protocols=[1])


async def test_invalid_and_unknown_messages_are_nacked_and_bad_crc_is_ignored(rig) -> None:
    host, device = rig
    await host.transport.write(frame(b'{"v":0,"s":50,"t":"SET_POSITION","ch":0}'))
    await host.transport.write(frame(b'{"v":0,"s":51,"t":"MAKE_COFFEE"}'))
    _, invalid = await host.wait(lambda r: getattr(r, "re", None) == 50)
    _, unknown = await host.wait(lambda r: getattr(r, "re", None) == 51)
    assert (invalid.code, unknown.code) == ("INVALID", "UNKNOWN_TYPE")
    assert "pos" in invalid.msg
    line = bytearray(encode(m.GetStatus(s=52)))
    line[5] ^= 0x01  # one flipped bit: the CRC catches it, and nothing is answered
    await host.transport.write(bytes(line))
    await asyncio.sleep(0.1)
    assert not [r for _, r in host.inbox if getattr(r, "re", None) == 52]
    assert device._decoder.stats["crc"] == 1


async def test_every_valid_message_is_logged(rig) -> None:
    host, device = rig
    start = len(device.received)
    await host.send(host.make(m.GetStatus), host.make(m.Stop))
    stop = await device.wait_for("STOP", start=start)
    types = [x.message.t for x in device.received[start:] if x.message.t != "HEARTBEAT"]
    assert types == ["GET_STATUS", "STOP"]
    assert stop.time <= time.monotonic()


# --------------------------------------------------------------------------
# Motion
async def test_a_position_move_respects_the_speed_limit_and_arrives(rig) -> None:
    host, _ = rig
    await host.expect_ack(m.SetTelemetry, rate_hz=200, fields=["pos", "vel"])
    await enable(host, 0)
    start = len(host.inbox)
    await host.expect_ack(m.SetPosition, ch=0, pos=2.0)
    await asyncio.sleep(0.6)
    fb = await feedback(host)
    assert fb.pos == pytest.approx(2.0, abs=1e-3)
    speeds = [abs(t.d[0][1]) for _, t in host.inbox[start:] if isinstance(t, m.Telemetry)]
    assert max(speeds) == pytest.approx(FAST.vel, rel=0.05)  # reached cruise speed...
    assert max(speeds) <= FAST.vel * 1.001  # ...and never more
    assert (await feedback(host, 1)).pos == 0.0  # the other channel didn't move


async def test_vel_max_caps_the_speed_of_one_move(rig) -> None:
    host, _ = rig
    await enable(host, 0)
    t0 = time.monotonic()
    await host.expect_ack(m.SetPosition, ch=0, pos=1.0, vel_max=2.0)
    while (await feedback(host)).pos < 0.999:
        await asyncio.sleep(0.02)
    assert time.monotonic() - t0 > 0.45  # about 1 rad at 2 rad/s; at 8 rad/s it'd take 0.2 s


async def test_velocity_mode_and_a_decel_stop(rig) -> None:
    host, _ = rig
    await enable(host, 0)
    await host.expect_ack(m.SetVelocity, ch=0, vel=4.0)
    await asyncio.sleep(0.15)
    assert (await feedback(host)).vel == pytest.approx(4.0, rel=0.05)
    await host.expect_ack(m.Stop, ch=0, mode="decel")
    await asyncio.sleep(0.3)  # 0.05 s ramp, then the motor's lag settles
    fb = await feedback(host)
    assert abs(fb.vel) < 1e-3
    status = await host.request(m.GetStatus)
    assert status.channels[0].enabled  # decel keeps the channel enabled


async def test_stop_modes_hold_and_disable(rig) -> None:
    host, device = rig
    await enable(host)
    await host.expect_ack(m.SetVelocity, ch=0, vel=4.0)
    await host.expect_ack(m.SetVelocity, ch=1, vel=-4.0)
    await asyncio.sleep(0.1)
    await host.expect_ack(m.Stop, ch=0, mode="hold")
    await host.expect_ack(m.Stop, ch=1, mode="disable")
    a, b = device.channels
    assert a.sp_vel == 0.0 and a.enabled
    assert not b.enabled
    await host.expect_nack(NOT_ENABLED, m.SetPosition, ch=1, pos=0.0)


async def test_ack_false_setpoints_get_no_reply(rig) -> None:
    host, device = rig
    await enable(host, 0)
    await host.no_reply(m.SetPosition, ch=0, pos=0.5, ack=False)
    assert device.channels[0].target == 0.5
    await host.no_reply(m.SetPosition, ch=1, pos=0.5, ack=False)  # refused, silently


async def test_limits_refuse_out_of_range_targets(rig) -> None:
    host, _ = rig
    await enable(host, 0)
    await host.expect_nack("LIMIT", m.SetPosition, ch=0, pos=3.5)
    await host.expect_nack("LIMIT", m.SetVelocity, ch=0, vel=-9.0)
    await host.expect_nack("CONFIG", m.SetPosition, ch=2, pos=0.0)
    await host.expect_nack(NOT_ENABLED, m.SetPosition, ch=1, pos=0.0)


async def test_driving_past_a_limit_faults_and_latches(rig) -> None:
    host, _ = rig
    await enable(host, 0)
    start = len(host.inbox)
    await host.expect_ack(m.SetVelocity, ch=0, vel=8.0)
    _, fault = await host.wait(lambda r: isinstance(r, m.Fault), start=start)
    assert (fault.ch, fault.code) == (0, "LIMIT")
    await asyncio.sleep(0.35)  # 0.1 s ramp, then the motor's lag settles
    fb = await feedback(host)
    assert abs(fb.vel) < 1e-3  # decel stop
    # It stops past the limit by the decel distance v²/2a plus the motor's lag v·τ.
    assert fb.pos < FAST.max + FAST.vel**2 / (2 * FAST.acc) + FAST.vel * LAG_S + 0.01
    await host.expect_nack("LIMIT", m.SetVelocity, ch=0, vel=-1.0)
    await host.expect_ack(m.ClearFault, ch=0)
    await enable(host, 0)
    await host.expect_ack(m.SetPosition, ch=0, pos=0.0)  # back inside is allowed


async def test_configure_joint(rig) -> None:
    host, device = rig
    limits = {"min": -1.0, "max": 1.0, "vel": 2.0, "acc": 10.0}
    await host.expect_ack(
        m.ConfigureJoint,
        ch=1,
        motor={"type": "stepper_closed_loop", "steps_per_rev": 200},
        encoder={"type": "as5047_spi", "cpr": 16384},
        limits=limits,
        stop_mode="disable",
    )
    assert device.channels[1].limits == m.JointLimits(**limits)
    assert device.channels[1].stop_mode == "disable"
    nack = await host.expect_nack(
        "CONFIG", m.ConfigureJoint, ch=1, motor={"type": "hobby_servo"}, encoder={}, limits=limits
    )
    assert "hobby_servo" in nack.msg
    await enable(host, 1)
    await host.expect_nack("CONFIG", m.ConfigureJoint, ch=1, motor={}, encoder={}, limits=limits)


async def test_set_zero_moves_the_reading_not_the_motor(rig) -> None:
    host, _ = rig
    status = await host.request(m.GetStatus)
    assert not status.channels[0].homed
    await host.expect_ack(m.SetZero, ch=0, pos=1.25)
    assert (await feedback(host)).pos == pytest.approx(1.25)
    status = await host.request(m.GetStatus)
    assert status.channels[0].homed
    await enable(host, 0)
    await asyncio.sleep(0.05)
    assert (await feedback(host)).vel == 0.0


# --------------------------------------------------------------------------
# STOP priority
async def test_stop_behind_50_queued_messages_is_processed_first(rig) -> None:
    host, _ = rig
    queued = [host.make(m.GetStatus) for _ in range(50)]
    stop = host.make(m.Stop)
    start = len(host.inbox)
    await host.send(*queued, stop)
    await host.wait(lambda r: getattr(r, "re", None) == queued[-1].s, start=start)
    replies = [r for _, r in host.inbox[start:] if getattr(r, "re", None) is not None]
    assert replies[0].re == stop.s and isinstance(replies[0], m.Ack)
    assert [r.re for r in replies[1:]] == [q.s for q in queued]


async def test_stop_discards_motion_queued_before_it(rig) -> None:
    host, device = rig
    await enable(host)
    moves = [host.make(m.SetPosition, ch=i % 2, pos=1.0 + i / 100) for i in range(50)]
    stop = host.make(m.Stop, ch=0, mode="hold")
    start = len(host.inbox)
    await host.send(*moves, stop)
    await host.wait(lambda r: getattr(r, "re", None) == moves[-1].s, start=start)
    replies = {r.re: r for _, r in host.inbox[start:] if getattr(r, "re", None) is not None}
    assert isinstance(replies[stop.s], m.Ack)
    for mv in moves:
        if mv.ch == 0:
            assert isinstance(replies[mv.s], m.Nack) and replies[mv.s].code == STOPPED
        else:
            assert isinstance(replies[mv.s], m.Ack)
    assert device.channels[0].target == 0.0  # channel 0 never got a new target
    assert device.channels[1].target == pytest.approx(1.49)


# --------------------------------------------------------------------------
# Faults
async def test_an_injected_fault_latches_until_clear_and_enable(rig) -> None:
    host, device = rig
    await enable(host)
    start = len(host.inbox)
    device.inject_fault("FOLLOWING_ERROR", ch=0)
    _, fault = await host.wait(lambda r: isinstance(r, m.Fault), start=start)
    assert (fault.ch, fault.code) == (0, "FOLLOWING_ERROR")
    status = await host.request(m.GetStatus)
    assert status.state == "fault"
    assert (status.channels[0].enabled, status.channels[0].fault) == (False, "FOLLOWING_ERROR")
    assert status.channels[1].enabled and status.channels[1].fault is None
    await host.expect_nack("FOLLOWING_ERROR", m.SetPosition, ch=0, pos=0.5)
    await host.expect_nack("FOLLOWING_ERROR", m.Enable, ch=0)
    await host.expect_ack(m.ClearFault, ch=0)
    await host.expect_nack(NOT_ENABLED, m.SetPosition, ch=0, pos=0.5)
    await enable(host, 0)
    await host.expect_ack(m.SetPosition, ch=0, pos=0.5)


async def test_a_stalled_motor_raises_a_following_error(rig) -> None:
    host, device = rig
    await enable(host, 0)
    device.stall(0)
    start = len(host.inbox)
    await host.expect_ack(m.SetPosition, ch=0, pos=2.0)
    _, fault = await host.wait(lambda r: isinstance(r, m.Fault), start=start)
    assert (fault.ch, fault.code) == (0, "FOLLOWING_ERROR")
    assert not device.channels[0].enabled


async def test_an_encoder_fault_disables_the_channel(rig) -> None:
    host, device = rig
    await enable(host)
    device.inject_fault("ENCODER", ch=1)
    _, fault = await host.wait(lambda r: isinstance(r, m.Fault))
    assert (fault.ch, fault.code) == (1, "ENCODER")
    assert [c.enabled for c in device.channels] == [True, False]
    with pytest.raises(ValueError):
        device.inject_fault("ESTOP")


async def test_estop_disables_everything_until_released_and_cleared(rig) -> None:
    host, device = rig
    await enable(host)
    device.set_estop(True)
    _, fault = await host.wait(lambda r: isinstance(r, m.Fault))
    assert (fault.ch, fault.code) == (None, "ESTOP")
    status = await host.request(m.GetStatus)
    assert status.state == "estop"
    assert not any(c.enabled for c in status.channels)
    await host.expect_nack("ESTOP", m.ClearFault)
    await host.expect_nack("ESTOP", m.Enable)
    device.set_estop(False)
    assert (await host.request(m.GetStatus)).state == "fault"  # released, still latched
    await host.expect_ack(m.ClearFault)
    await enable(host)
    assert (await host.request(m.GetStatus)).state == "enabled"


# --------------------------------------------------------------------------
# Watchdog
async def test_watchdog_fires_on_time_and_stops_the_motors(rig) -> None:
    host, device = rig
    await host.stop_heartbeat()
    await host.expect_ack(m.SetTelemetry, rate_hz=50, fields=["pos"])
    await enable(host, 0)
    await host.expect_ack(m.SetVelocity, ch=0, vel=2.0)
    last_sent = device.received[-1].time
    _, fault = await host.wait(lambda r: isinstance(r, m.Fault), timeout=1.0)
    elapsed = time.monotonic() - last_sent
    assert fault.code == "WATCHDOG" and fault.ch is None
    # Plan acceptance: within watchdog_ms + 10 % (the reply's trip back is in this too).
    assert 0.25 <= elapsed <= 0.25 * 1.1
    assert device.channels[0].mode in ("decel", "hold")  # its stop_mode: decel
    await asyncio.sleep(0.1)
    assert device.channels[0].sp_vel == 0.0
    assert device.telemetry == (0, ())  # the host is gone: streaming stops
    await asyncio.sleep(0.3)
    assert len(host.of_type("FAULT")) == 1  # reported once, not every 250 ms


async def test_the_watchdog_latches_on_the_channels_that_were_enabled(rig) -> None:
    host, device = rig
    await host.stop_heartbeat()
    await enable(host, 0)  # channel 1 stays disabled
    await host.wait(lambda r: isinstance(r, m.Fault) and r.code == "WATCHDOG", timeout=1.0)
    host.start_heartbeat()  # the host is back
    status = await host.request(m.GetStatus)
    assert status.state == "fault"
    assert [(c.enabled, c.fault) for c in status.channels] == [(True, "WATCHDOG"), (False, None)]
    # A link that comes back doesn't resume motion by itself (SAFETY.md rules 1 and 4).
    await host.expect_nack("WATCHDOG", m.SetPosition, ch=0, pos=0.5)
    await host.expect_ack(m.ClearFault)
    await host.expect_nack(NOT_ENABLED, m.SetPosition, ch=0, pos=0.5)
    await enable(host, 0)
    await host.expect_ack(m.SetPosition, ch=0, pos=0.5)


async def test_heartbeats_keep_the_watchdog_quiet(rig) -> None:
    host, _ = rig
    await host.stop_heartbeat()
    for _ in range(12):  # 1 s of heartbeats every watchdog_ms / 3
        await host.send(host.make(m.Heartbeat))
        await asyncio.sleep(0.25 / 3)
    assert host.of_type("FAULT") == []


async def test_the_watchdog_is_armed_by_the_first_message() -> None:
    transport, device = await start_fake_device(watchdog_ms=50)
    host = Host(transport)
    try:
        await asyncio.sleep(0.2)
        assert host.of_type("FAULT") == []  # nobody has spoken yet
        await host.send(host.make(m.Heartbeat))
        await host.wait(lambda r: isinstance(r, m.Fault))
    finally:
        await host.close()
        await device.close()


# --------------------------------------------------------------------------
# Telemetry
async def test_telemetry_at_100_hz_for_2_s_gives_200_frames(rig) -> None:
    host, _ = rig
    await host.expect_ack(m.SetTelemetry, rate_hz=100, fields=["pos", "vel", "err"])
    first = len(host.inbox)
    t0 = time.monotonic()
    await asyncio.sleep(2.1)
    frames = [(t, x) for t, x in host.inbox[first:] if isinstance(x, m.Telemetry) and t - t0 < 2.0]
    assert 196 <= len(frames) <= 204  # plan acceptance: 200 ± 4
    assert all(len(f.d) == 2 and len(f.d[0]) == 3 for _, f in frames)
    stamps = [f.t_us for _, f in frames]
    assert stamps == sorted(stamps)


async def test_telemetry_rows_follow_the_requested_fields(rig) -> None:
    host, device = rig
    await host.expect_ack(m.SetZero, ch=1, pos=0.75)
    await host.expect_ack(m.SetTelemetry, rate_hz=50, fields=["out", "pos"])
    _, frame_ = await host.wait(lambda r: isinstance(r, m.Telemetry))
    assert frame_.d[1] == [0.0, 0.75]
    await host.expect_ack(m.SetTelemetry, rate_hz=0, fields=["pos"])
    await asyncio.sleep(0.05)
    count = len(host.of_type("TELEMETRY"))
    await asyncio.sleep(0.1)
    assert len(host.of_type("TELEMETRY")) == count  # off
    await host.expect_nack("CONFIG", m.SetTelemetry, rate_hz=501, fields=["pos"])
    assert device.telemetry == (0, ("pos",))


async def test_hello_turns_telemetry_off(rig) -> None:
    host, device = rig
    await host.expect_ack(m.SetTelemetry, rate_hz=50, fields=["pos"])
    await host.request(m.Hello, host="test", protocols=[0])
    assert device.telemetry == (0, ())


# --------------------------------------------------------------------------
# Test hooks
async def test_drop_replies(rig) -> None:
    host, device = rig
    device.drop_replies(1, types={"GET_STATUS"})
    await host.expect_ack(m.Enable)  # not a GET_STATUS: answered
    await host.no_reply(m.GetStatus)
    assert isinstance(await host.request(m.GetStatus), m.Status)
    assert device.stats["replies_dropped"] == 1


async def test_reply_delay(rig) -> None:
    host, device = rig
    device.reply_delay = 0.1
    t0 = time.monotonic()
    await host.request(m.GetStatus)
    assert time.monotonic() - t0 >= 0.1


# --------------------------------------------------------------------------
# Links
async def test_the_device_stops_when_the_link_closes() -> None:
    transport, device = await start_fake_device()
    await transport.close()
    await asyncio.wait_for(device.start(), 1.0)


@needs_pty
async def test_fake_device_on_a_pseudo_terminal_serial_port() -> None:
    end = await open_pty()
    device = FakeDevice(end)
    device.start()
    serial = await SerialTransport.open(end.port)
    host = Host(serial)
    try:
        reply = await host.request(m.Hello, host="test", protocols=[0])
        assert isinstance(reply, m.HelloAck)
        await host.expect_ack(m.SetTelemetry, rate_hz=100, fields=["pos"])
        await host.wait(lambda r: isinstance(r, m.Telemetry))
    finally:
        await host.close()
        await device.close()


@needs_pty
async def test_the_command_line_prints_the_port_and_serves_on_it() -> None:
    command = [sys.executable, "-m", "robotic_simulator.hardware.devices.fake", "--pty"]
    # The context manager closes the pipes, so no ResourceWarning is left behind.
    with subprocess.Popen(
        [*command, "--channels", "1"],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    ) as proc:
        assert proc.stdout is not None and proc.stderr is not None
        try:
            port = (await asyncio.wait_for(asyncio.to_thread(proc.stdout.readline), 10)).strip()
            assert os.path.exists(port)
            host = Host(await SerialTransport.open(port))
            try:
                reply = await host.request(m.Hello, host="test", protocols=[0], timeout=2.0)
                assert isinstance(reply, m.HelloAck) and reply.channels == 1
            finally:
                await host.close()
        finally:
            proc.terminate()
            _, errors = proc.communicate(timeout=5)
    assert "RuntimeWarning" not in errors


def test_the_command_line_needs_pty() -> None:
    result = subprocess.run(
        [sys.executable, "-m", "robotic_simulator.hardware.devices.fake"],
        capture_output=True,
        text=True,
        timeout=20,
    )
    assert result.returncode == 2 and "--pty" in result.stderr


def test_math_is_finite_in_every_telemetry_value() -> None:
    from robotic_simulator.hardware.devices.fake import SimChannel

    c = SimChannel(0, FAST, enabled=True, mode="position", target=2.5)
    for _ in range(2000):
        c.step(0.001, 0.5)
        assert all(math.isfinite(c.value(f)) for f in ("pos", "vel", "cur", "err", "out"))
    assert c.pos == pytest.approx(2.5, abs=1e-6)


# --------------------------------------------------------------------------
# Command-line test hooks (stdin), for the Playwright hardware test
async def test_commands_inject_faults_and_the_estop(rig) -> None:
    host, device = rig
    await enable(host)
    assert run_command(device, "fault ENCODER 1") == "ok fault ENCODER ch 1"
    _, fault = await host.wait(lambda r: isinstance(r, m.Fault))
    assert (fault.ch, fault.code) == (1, "ENCODER")
    assert run_command(device, "status") == "ok estop=off ch0=enabled ch1=disabled,ENCODER"
    assert run_command(device, "estop on") == "ok estop on"
    await host.wait(lambda r: isinstance(r, m.Fault) and r.code == "ESTOP")
    assert run_command(device, "estop off") == "ok estop off"
    assert run_command(device, "fault following_error all") == "ok fault FOLLOWING_ERROR all"
    assert run_command(device, "stall 0") == "ok stall ch 0 on"
    assert device.channels[0].stalled
    assert run_command(device, "stall 0 off") == "ok stall ch 0 off"
    assert run_command(device, "  ") is None


@pytest.mark.parametrize(
    ("line", "error"),
    [
        ("fault ESTOP", "use set_estop"),
        ("fault BOGUS", "inject_fault takes one of"),
        ("fault ENCODER 5", "no channel 5"),
        ("stall x", "no channel x"),
        ("estop maybe", "unknown command"),
        ("dance", "unknown command"),
    ],
)
async def test_bad_commands_answer_an_error(rig, line: str, error: str) -> None:
    _, device = rig
    reply = run_command(device, line)
    assert reply is not None and reply.startswith("error:") and error in reply


@needs_pty
async def test_the_command_line_takes_hooks_on_stdin() -> None:
    command = [sys.executable, "-m", "robotic_simulator.hardware.devices.fake", "--pty"]
    with subprocess.Popen(
        command,
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    ) as proc:
        assert proc.stdin is not None and proc.stdout is not None
        try:
            port = (await asyncio.wait_for(asyncio.to_thread(proc.stdout.readline), 10)).strip()
            host = Host(await SerialTransport.open(port))
            try:
                await host.request(m.Hello, host="test", protocols=[0], timeout=2.0)
                proc.stdin.write("fault ENCODER 1\n")
                proc.stdin.flush()
                reply = await asyncio.wait_for(asyncio.to_thread(proc.stdout.readline), 5)
                assert reply.strip() == "ok fault ENCODER ch 1"
                _, fault = await host.wait(lambda r: isinstance(r, m.Fault), timeout=2.0)
                assert (fault.ch, fault.code) == (1, "ENCODER")
            finally:
                await host.close()
        finally:
            proc.terminate()
            proc.communicate(timeout=5)


# --------------------------------------------------------------------------
# A smaller device (P4-T8): it advertises less, and refuses what it doesn't advertise
@pytest.fixture
async def small() -> AsyncIterator[tuple[Host, FakeDevice]]:
    """2 channels: no features, quadrature only, channel 1 velocity-only without ``cur``."""
    transport, device = await start_fake_device(
        channels=2,
        limits=FAST,
        features=[],
        encoder=["quadrature"],
        channel_support={1: {"control": ["velocity"], "telemetry": ["pos", "vel"]}},
        max_telemetry_hz=100,
    )
    host = Host(transport)
    reply = await host.request(m.Hello, host="test", protocols=[0])
    assert isinstance(reply, m.HelloAck)
    host.start_heartbeat()
    yield host, device
    await host.close()
    await device.close()


async def test_a_smaller_device_advertises_what_it_was_given(small) -> None:
    host, _ = small
    caps = await host.request(m.GetCapabilities)
    assert isinstance(caps, m.Capabilities)
    assert (caps.features, caps.max_telemetry_hz) == ([], 100)
    ch0, ch1 = caps.channels
    assert (ch0.motor, ch0.encoder, ch0.control) == (
        ["stepper_closed_loop"],
        ["quadrature"],
        ["position", "velocity"],
    )
    assert ch0.telemetry == ["pos", "vel", "cur", "err", "out"]
    assert (ch1.encoder, ch1.control, ch1.telemetry) == (
        ["quadrature"],
        ["velocity"],
        ["pos", "vel"],
    )


async def test_a_smaller_device_refuses_what_it_does_not_advertise(small) -> None:
    host, device = small
    nack = await host.expect_nack(CONFIG, m.SetZero, ch=0, pos=0.0)
    assert "set_zero" in nack.msg
    assert not device.channels[0].homed
    await enable(host)
    nack = await host.expect_nack(CONFIG, m.SetPosition, ch=1, pos=0.5)
    assert "position" in nack.msg
    await host.expect_ack(m.SetVelocity, ch=1, vel=0.5)
    await host.expect_ack(m.SetPosition, ch=0, pos=0.5)
    await host.expect_ack(m.Disable)
    limits = {"min": -1.0, "max": 1.0, "vel": 2.0, "acc": 10.0}
    nack = await host.expect_nack(
        CONFIG, m.ConfigureJoint, ch=0, motor={}, encoder={"type": "as5047_spi"}, limits=limits
    )
    assert "as5047_spi" in nack.msg and "quadrature" in nack.msg
    await host.expect_ack(
        m.ConfigureJoint, ch=0, motor={}, encoder={"type": "quadrature"}, limits=limits
    )
    nack = await host.expect_nack(CONFIG, m.SetTelemetry, rate_hz=50, fields=["pos", "cur"])
    assert "channel 1" in nack.msg and "cur" in nack.msg
    await host.expect_nack(CONFIG, m.SetTelemetry, rate_hz=101, fields=["pos"])
    await host.expect_ack(m.SetTelemetry, rate_hz=100, fields=["pos", "vel"])
    assert device.telemetry == (100, ("pos", "vel"))


@pytest.mark.parametrize(
    ("options", "error"),
    [
        ({"telemetry": ["pos", "torque"]}, "unknown telemetry field"),
        ({"channel_support": {2: {"control": []}}}, "no channel 2"),
        ({"channel_support": {0: {"contrl": []}}}, "unknown key"),
        ({"features": "set_zero"}, "list of names"),
        ({"max_telemetry_hz": 0}, "max_telemetry_hz"),
    ],
)
async def test_a_device_fake_device_cannot_be_is_refused(options, error) -> None:
    transport, device = await start_fake_device(channels=1)
    await device.close()
    with pytest.raises(ValueError, match=error):
        FakeDevice(transport, channels=2, **options)


def test_the_command_line_describes_a_smaller_device() -> None:
    args = _parse(
        [
            "--tcp",
            "0",
            "--features",
            "",
            "--control",
            "position,velocity",
            "--control",
            "1=velocity",
            "--encoder",
            "quadrature",
            "--telemetry",
            "0=pos, vel",
            "--max-telemetry-hz",
            "100",
        ]
    )
    assert device_options(args) == {
        "channels": 2,
        "watchdog_ms": 250,
        "max_telemetry_hz": 100,
        "features": (),
        "control": ("position", "velocity"),
        "encoder": ("quadrature",),
        "channel_support": {1: {"control": ("velocity",)}, 0: {"telemetry": ("pos", "vel")}},
        "encodings": ("json0", "bin1"),
    }
    # The defaults are today's device.
    assert device_options(_parse(["--tcp", "0"])) == {
        "channels": 2,
        "watchdog_ms": 250,
        "max_telemetry_hz": 500,
        "features": FEATURES,
        "encodings": ("json0", "bin1"),
    }


def test_the_command_line_refuses_a_bad_channel_list(capsys) -> None:
    with pytest.raises(SystemExit):
        _parse(["--tcp", "0", "--control", "x=velocity"])
    assert "CH a channel number" in capsys.readouterr().err


def test_the_command_line_refuses_a_device_it_cannot_be(capsys) -> None:
    assert main(["--tcp", "127.0.0.1:0", "--telemetry", "pos,torque"]) == 2
    assert "unknown telemetry field(s) torque" in capsys.readouterr().err
