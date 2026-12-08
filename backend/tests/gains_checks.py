"""``SET_GAINS`` device checks (ADR-0011, DEVICE_PROTOCOL.md §3), for any device.

Shared like ``device_conformance.py``: ``test_fake_gains.py`` runs them
against FakeDevice (P5-T4), and P5-T11's ``test_firmware_gains.py`` against
the firmware's ``native_device``. Each check takes a ``GainsHost``: a raw
protocol host after ``HELLO``, with every channel configured and heartbeats
on (``gains_host``). The checks don't assume the gain names: they use the
ones the channel lists in its ``gains`` capability.

What a device with ``pid_tuning`` must do:

- list ``pid_tuning`` in ``features`` and, per tunable channel, ``gains``;
- ``ACK`` ``SET_GAINS`` while enabled, without a fault, without moving the
  target, and without a jump in the following error;
- ``ACK`` it while disabled too;
- ``NACK INVALID`` for a name the channel doesn't list, and for a negative
  value (the line is otherwise valid: a correct CRC);
- ``NACK CONFIG`` for a channel that doesn't exist.

And a device without ``pid_tuning``: ``NACK UNKNOWN_TYPE``.
"""

from __future__ import annotations

import asyncio
import contextlib
import json
from collections.abc import AsyncIterator
from dataclasses import dataclass

from robotic_simulator.conformance.hosts import FAST, RawHost
from robotic_simulator.hardware.protocol import messages as m
from robotic_simulator.hardware.protocol.capabilities import CapabilitiesCollector
from robotic_simulator.hardware.protocol.json0 import frame
from robotic_simulator.hardware.transports import Transport

TELEMETRY_HZ = 200
ERR_JUMP_LIMIT = 0.02
"""rad: the largest change of ``err`` between two telemetry frames while gains change."""


@dataclass
class GainsHost:
    host: RawHost
    caps: m.Capabilities
    channels: int

    def gain_names(self, ch: int = 0) -> list[str]:
        names = self.caps.channels[ch].gains
        assert names, f"channel {ch} lists no gains: {self.caps.channels[ch]}"
        return names


@contextlib.asynccontextmanager
async def gains_host(transport: Transport, watchdog_ms: int = 250) -> AsyncIterator[GainsHost]:
    """A raw host after ``HELLO``, every channel disabled and configured, heartbeats on."""
    host = RawHost(transport, watchdog_ms)
    try:
        hello = await host.request(m.Hello, host="gains-checks", protocols=[0])
        assert isinstance(hello, m.HelloAck), hello
        caps = await _capabilities(host, hello.channels)
        await host.request(m.ClearFault)
        await host.expect_ack(m.Stop, mode="disable")
        for ch in range(hello.channels):
            support = caps.channels[ch]
            await host.expect_ack(
                m.ConfigureJoint,
                ch=ch,
                motor={"type": support.motor[0]},
                encoder={"type": support.encoder[0]},
                limits=FAST,
            )
            await host.expect_ack(m.SetZero, ch=ch, pos=0.0)
        host.start_heartbeat()
        yield GainsHost(host, caps, hello.channels)
    finally:
        with contextlib.suppress(Exception):
            await host.send(host.make(m.Stop, mode="disable"))
        await host.close()


async def _capabilities(host: RawHost, channels: int) -> m.Capabilities:
    """Every ``CAPABILITIES`` line of one request, merged (ADR-0009)."""
    request = host.make(m.GetCapabilities)
    collector = CapabilitiesCollector(request.s, channels)
    seen = len(host.inbox)
    await host.send(request)
    while True:
        await host.wait(lambda r: getattr(r, "re", None) == request.s, 1.0, seen)
        for _, reply in host.inbox[seen:]:
            seen += 1
            if getattr(reply, "re", None) == request.s:
                assert isinstance(reply, m.Capabilities), reply
                merged = collector.add(reply)
                if merged is not None:
                    return merged


async def _set_gains_raw(host: RawHost, payload: dict[str, object]) -> m.Message:
    """Send a ``SET_GAINS`` line built by hand (values the codec wouldn't make)."""
    s = host.seq.next()
    line = {"v": 0, "s": s, "t": "SET_GAINS", **payload}
    start = len(host.inbox)
    await host.write(frame(json.dumps(line, separators=(",", ":")).encode("ascii")))
    _, reply = await host.wait(lambda r: getattr(r, "re", None) == s, 1.0, start)
    return reply


# ---------------------------------------------------------------------------
# The checks
# ---------------------------------------------------------------------------
async def capabilities_list_gains(g: GainsHost) -> None:
    assert "pid_tuning" in g.caps.features, g.caps.features
    assert any(c.gains for c in g.caps.channels), "pid_tuning, but no channel lists gains"
    for c in g.caps.channels:
        if c.gains is not None:
            assert c.gains and len(set(c.gains)) == len(c.gains), c.gains


async def accepted_while_enabled(g: GainsHost) -> None:
    """Enabled and holding: new gains are ACKed, and nothing jumps or faults."""
    host = g.host
    await host.expect_ack(m.SetTelemetry, rate_hz=TELEMETRY_HZ, fields=["pos", "err"])
    await host.expect_ack(m.Enable, ch=0)
    before = await host.request(m.GetFeedback, ch=0)
    await asyncio.sleep(0.2)
    start = len(host.inbox)
    name = g.gain_names(0)[0]
    await host.expect_ack(m.SetGains, ch=0, gains={name: 1.0})
    await asyncio.sleep(0.3)
    status = await host.request(m.GetStatus)
    assert isinstance(status, m.Status), status
    assert status.channels[0].enabled and status.channels[0].fault is None, status
    assert not host.of_type("FAULT", start), host.of_type("FAULT", start)
    after = await host.request(m.GetFeedback, ch=0)
    assert abs(after.pos - before.pos) < 0.05, (before, after)  # still holding the same target
    errors = [frame.d[0][1] for frame in host.of_type("TELEMETRY", start)]
    assert len(errors) >= 10, f"too little telemetry to check err ({len(errors)} frames)"
    jumps = [abs(b - a) for a, b in zip(errors, errors[1:], strict=False)]
    assert max(jumps) < ERR_JUMP_LIMIT, f"err jumped by {max(jumps):.4f} rad"
    await host.expect_ack(m.SetTelemetry, rate_hz=0, fields=["pos"])


async def accepted_while_disabled(g: GainsHost) -> None:
    name = g.gain_names(0)[-1]
    await g.host.expect_ack(m.SetGains, ch=0, gains={name: 0.5})
    status = await g.host.request(m.GetStatus)
    assert not status.channels[0].enabled and status.channels[0].fault is None, status


async def unknown_name_refused(g: GainsHost) -> None:
    await g.host.expect_nack("INVALID", m.SetGains, ch=0, gains={"not_a_gain": 1.0})


async def negative_value_refused(g: GainsHost) -> None:
    name = g.gain_names(0)[0]
    reply = await _set_gains_raw(g.host, {"ch": 0, "gains": {name: -1.0}})
    assert isinstance(reply, m.Nack) and reply.code == "INVALID", reply


async def no_such_channel_refused(g: GainsHost) -> None:
    name = g.gain_names(0)[0]
    await g.host.expect_nack("CONFIG", m.SetGains, ch=g.channels, gains={name: 1.0})


CHECKS = (
    capabilities_list_gains,
    accepted_while_enabled,
    accepted_while_disabled,
    unknown_name_refused,
    negative_value_refused,
    no_such_channel_refused,
)
"""Every check for a device with ``pid_tuning``."""


async def refused_without_pid_tuning(g: GainsHost) -> None:
    """A device without ``pid_tuning`` doesn't know ``SET_GAINS``."""
    assert "pid_tuning" not in g.caps.features
    await g.host.expect_nack("UNKNOWN_TYPE", m.SetGains, ch=0, gains={"kp": 1.0})
