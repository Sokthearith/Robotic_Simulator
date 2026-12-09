"""The device checks: one list for every protocol v0 device (DEVICE_PROTOCOL.md §3-6).

Each check has an **id**, a **level** and a plain-words **title**:

- level ``protocol`` (the default): handshake, capabilities, heartbeats, the
  watchdog with every channel disabled, CRC errors, every NACK that needs no
  motion, STOP priority. Nothing here powers or moves a motor: the link's
  ``MotionGuard`` refuses ``ENABLE``, ``SET_POSITION``, ``SET_VELOCITY``,
  ``SET_ZERO`` and ``CONFIGURE_JOINT``.
- level ``motion``: enable, moves, STOP modes, limits, faults. Only with
  ``--allow-motion``, after the SAFETY.md §3 bench checklist.

Some checks need more than a link: the stdin **test hooks** of a device
program (to inject a fault, press the E-stop, stall a motor) or a **fresh
device** started with other options (4 or 7 channels, a 50 ms watchdog). The
tool gives them a device program (``--spawn``, ``--fake``); on a board they are
skipped, and the owner's bench tests cover them (HARDWARE_TESTS.md).

**Encoding** (ADR-0020): every check runs in v0's JSON lines, or, with
``encoding="bin1"`` (``--encoding bin1``), in binary protocol v1: each link
says ``SET_ENCODING bin1`` after ``HELLO`` and the device must accept it. The
checks are the same in both; the few that write bytes by hand (bad lines, an
unknown version) write their bin1 equivalents.

The checks read what the device says it is (``HELLO_ACK``, ``CAPABILITIES``):
its channel count, watchdog, telemetry rate, motor and encoder types. A check
that needs two channels is skipped on a one-channel board. Tolerances are
Phase 2's acceptance numbers. A check fails by raising ``AssertionError``;
the runner reports the failing line.

These are the scenarios of ``backend/tests/device_conformance.py`` (Phase 2-3),
moved here in Phase 4 (P4-T10) so anyone can run them against their own board.
The tests run every check against FakeDevice and ``native_device``.
"""

from __future__ import annotations

import asyncio
import contextlib
import math
import time
from collections.abc import AsyncIterator, Awaitable, Callable
from dataclasses import dataclass
from typing import Any, Literal

from robotic_simulator.conformance.hosts import (
    FAST,
    LAG_S,
    TELEMETRY_FIELDS,
    Events,
    RawHost,
    approx,
    feedback,
    nacked,
    until,
)
from robotic_simulator.conformance.targets import Device, MotionGuard, Target, Unavailable
from robotic_simulator.hardware.devices.client import DeviceClient, DeviceInfo, Nacked
from robotic_simulator.hardware.protocol import bin1
from robotic_simulator.hardware.protocol import messages as m
from robotic_simulator.hardware.protocol.json0 import encode, frame
from robotic_simulator.hardware.transports import Transport

REST_VEL = max(1e-3, 0.005 * FAST.vel)
"""rad/s: below this a joint is at rest (0.5 % of the test speed, at least 1e-3)."""
REST_S = 0.1
"""How long a joint must stay below ``REST_VEL`` to be at rest."""
REST_SPAN = 2 * REST_VEL * REST_S
"""rad: how far a joint at rest may read over ``REST_S``, whatever velocity it
reports (a board without a velocity estimate reports 0 while it drifts)."""
REST_TIMEOUT_S = 2.0
"""A joint not at rest this long after STOP disable fails the check."""
ZERO_TOL_MAX = 1e-2
"""rad: the most read-back noise ``motion.set_zero`` allows, however noisy the
channel; a wrong offset is far larger."""

Level = Literal["protocol", "motion"]
LEVELS: tuple[Level, ...] = ("protocol", "motion")


# --------------------------------------------------------------------------
# What a check gets
class Context:
    """The device under test for one check, and ways to talk to it."""

    def __init__(
        self,
        target: Target,
        device: Device,
        info: DeviceInfo,
        allow_motion: bool,
        sent: list[str],
        encoding: str = "json0",
    ) -> None:
        self.target = target
        self.encoding = encoding
        """``json0`` or ``bin1``: what every link of this check switches to after HELLO."""
        self.device = device
        self.info = info
        self.allow_motion = allow_motion
        self.sent = sent
        """The type of every message written, on every link (the recording)."""
        self.reset_channels = False
        """After the clean-up, give every channel the test limits (``CONFIGURE_JOINT``
        with ``FAST``) and the reading 0 (``SET_ZERO``): a motion check on a board,
        which keeps its settings and positions from the last check."""
        self.settle = False
        """After the clean-up's STOP disable, wait until every channel is at rest
        (``at_rest``): a motion check on a board, where the last check may have
        left a joint moving, and a drive that coasts when disabled (an ODrive in
        IDLE) keeps moving for a while."""
        self._started: list[Device] = []

    @property
    def hello(self) -> m.HelloAck:
        return self.info.hello

    @property
    def caps(self) -> m.Capabilities:
        return self.info.capabilities

    @property
    def watchdog_s(self) -> float:
        return self.caps.watchdog_ms / 1000

    @property
    def still(self) -> float:
        """How far (rad) a channel that must not move may read off: exact on a simulated
        device, an encoder count or so on a board."""
        return 1e-6 if self.target.spawns else 1e-3

    async def at_rest(self, read: Callable[[int], Awaitable[m.Feedback]], ch: int) -> float:
        """Wait until channel ``ch`` is at rest: for ``REST_S``, ``|vel|`` stays below
        ``REST_VEL`` *and* the reading stays within ``REST_SPAN`` (so a board that
        reports a velocity of 0 while it drifts isn't at rest). Returns how far the
        reading wandered over that time (rad): the read-back noise, 0 on a simulated
        device, at most ``REST_SPAN``. Fails after ``REST_TIMEOUT_S``."""
        deadline = time.monotonic() + REST_TIMEOUT_S
        since: float | None = None
        low = high = drift = 0.0
        while True:
            fb = await read(ch)
            now = time.monotonic()
            if since is not None:
                low, high = min(low, fb.pos), max(high, fb.pos)
            if abs(fb.vel) >= REST_VEL or (since is not None and high - low > REST_SPAN):
                since = None
                drift = high - low
            elif since is None:
                since, low, high = now, fb.pos, fb.pos
            elif now - since >= REST_S:
                return high - low
            assert now < deadline, (
                f"channel {ch} still moving {REST_TIMEOUT_S:g} s after STOP disable: "
                + (
                    f"at {fb.vel:.3g} rad/s"
                    if abs(fb.vel) >= REST_VEL
                    else f"its reading drifted {drift:.3g} rad in under {REST_S:g} s "
                    f"while it reported {fb.vel:.3g} rad/s"
                )
                + f" (at rest: below {REST_VEL:g} rad/s and within {REST_SPAN:g} rad "
                f"for {REST_S:g} s)"
            )
            await asyncio.sleep(0.01)

    async def open(self, device: Device | None = None) -> Transport:
        """A new, guarded link to the device (or to ``device``)."""
        inner = await (device or self.device).open()
        return MotionGuard(inner, self.allow_motion, self.sent)

    async def start(self, channels: int | None = None, watchdog_ms: int | None = None) -> Device:
        """Another device for this check, with these options (a device program only)."""
        device = await self.target.start(channels=channels, watchdog_ms=watchdog_ms)
        self._started.append(device)
        return device

    async def hook(self, line: str) -> str:
        """A stdin test hook that must succeed (``ok …``); its reply."""
        reply = await self.device.hook(line)
        assert reply.startswith("ok"), f"hook {line!r} -> {reply!r}"
        return reply

    @contextlib.asynccontextmanager
    async def client(
        self, device: Device | None = None
    ) -> AsyncIterator[tuple[DeviceClient, Events]]:
        """A connected ``DeviceClient`` (heartbeats on) from a clean state, and its events.

        Clean: faults cleared (a board keeps the watchdog fault of the last
        link) and every channel disabled, then the events start empty.
        """
        events = Events()
        client = DeviceClient(
            await self.open(device),
            on_fault=events.on_fault,
            on_telemetry=events.on_telemetry,
            bin1=self.encoding == "bin1",
        )
        try:
            await client.connect()
            await client.negotiate_encoding()
            assert client.encoding == self.encoding, (
                f"the link is in {client.encoding}, not {self.encoding}"
            )
            with contextlib.suppress(Nacked):
                await client.request(m.ClearFault)
            await client.stop(mode="disable")
            if self.settle:
                for ch in range(self.hello.channels):
                    await self.at_rest(lambda c: feedback(client, c), ch)
            if self.reset_channels:
                for ch in range(self.hello.channels):
                    await self.configure(client, ch)
                    await client.request(m.SetZero, ch=ch, pos=0.0)
            events.faults.clear()
            yield client, events
        finally:
            with contextlib.suppress(Exception):
                if not client.closed:
                    await client.stop(mode="disable")
            await client.close()

    @contextlib.asynccontextmanager
    async def raw(self) -> AsyncIterator[RawHost]:
        """A raw host after ``HELLO``, from a clean state, sending heartbeats."""
        host = RawHost(await self.open(), self.caps.watchdog_ms)
        try:
            reply = await host.request(m.Hello, host="conformance", protocols=[0])
            assert isinstance(reply, m.HelloAck), reply
            if self.encoding != "json0":
                await host.use_encoding(self.encoding)
            await host.request(m.ClearFault)
            await host.expect_ack(m.Stop, mode="disable")
            if self.settle:
                host.start_heartbeat()  # settling can outlast the watchdog

                async def read(ch: int) -> m.Feedback:
                    reply = await host.request(m.GetFeedback, ch=ch)
                    assert isinstance(reply, m.Feedback), reply
                    return reply

                for ch in range(self.hello.channels):
                    await self.at_rest(read, ch)
            if self.reset_channels:
                for ch in range(self.hello.channels):
                    await host.expect_ack(m.ConfigureJoint, ch=ch, limits=FAST, **self._drivers(ch))
                    await host.expect_ack(m.SetZero, ch=ch, pos=0.0)
            if not self.settle:
                host.start_heartbeat()
            yield host
        finally:
            with contextlib.suppress(Exception):
                await host.send(host.make(m.Stop, mode="disable"))
            await host.close()

    async def configure(
        self,
        client: DeviceClient,
        ch: int,
        limits: m.JointLimits = FAST,
        **fields: Any,
    ) -> Any:
        """``CONFIGURE_JOINT``: the first motor and encoder type the channel lists."""
        for key, value in self._drivers(ch).items():
            fields.setdefault(key, value)
        return await client.request(m.ConfigureJoint, ch=ch, limits=limits, **fields)

    def _drivers(self, ch: int) -> dict[str, dict[str, str]]:
        support = self.caps.channels[ch] if ch < len(self.caps.channels) else None
        return {
            "motor": {"type": support.motor[0] if support else "stepper"},
            "encoder": {"type": support.encoder[0] if support else "quadrature"},
        }

    async def close(self) -> None:
        for device in self._started:
            with contextlib.suppress(Exception):
                await device.stop()
        self._started.clear()


# --------------------------------------------------------------------------
# The list
CheckFn = Callable[[Context], Awaitable[None]]


@dataclass(frozen=True)
class Check:
    id: str
    level: Level
    title: str
    """What the device must do, in plain words."""
    fn: CheckFn
    hooks: bool = False
    """Needs the stdin test hooks of a device program."""
    fresh: bool = False
    """Needs a device started with other options (``Context.start``)."""
    min_channels: int = 1
    timeout_s: float = 30.0


CHECKS: list[Check] = []


def check(
    id: str,
    level: Level,
    title: str,
    *,
    hooks: bool = False,
    fresh: bool = False,
    min_channels: int = 1,
) -> Callable[[CheckFn], CheckFn]:
    def register(fn: CheckFn) -> CheckFn:
        assert all(c.id != id for c in CHECKS), f"two checks called {id}"
        CHECKS.append(Check(id, level, title, fn, hooks, fresh, min_channels))
        return fn

    return register


def checks_for(level: Level) -> list[Check]:
    """The checks a run at ``level`` includes (``motion`` includes ``protocol``)."""
    upto = LEVELS[: LEVELS.index(level) + 1]
    return [c for c in CHECKS if c.level in upto]


def find(check_id: str) -> Check:
    for c in CHECKS:
        if c.id == check_id:
            return c
    raise KeyError(check_id)


# ==========================================================================
# Level protocol: nothing is enabled, configured or moved
# ==========================================================================
@check(
    "handshake",
    "protocol",
    "HELLO is answered within 50 ms; HELLO_ACK and CAPABILITIES are complete and agree",
)
async def handshake(ctx: Context) -> None:
    client = DeviceClient(await ctx.open(), bin1=ctx.encoding == "bin1")
    try:
        t0 = time.monotonic()
        info = await client.connect()
        elapsed = time.monotonic() - t0
        assert elapsed < 0.05, f"the handshake took {elapsed * 1000:.0f} ms (limit 50 ms)"
        await client.negotiate_encoding()
        assert client.encoding == ctx.encoding, f"the link is in {client.encoding}"
    finally:
        await client.close()
    hello, caps = info.hello, info.capabilities
    assert hello.protocol == 0, f"protocol {hello.protocol}"
    assert "json0" in hello.encodings, hello.encodings
    assert ctx.encoding in hello.encodings, hello.encodings
    assert hello.device and hello.board and hello.fw and hello.uid, hello
    assert hello.channels >= 1, "a device needs at least one channel"
    assert [c.ch for c in caps.channels] == list(range(hello.channels)), (
        f"CAPABILITIES lists channels {[c.ch for c in caps.channels]}, "
        f"HELLO_ACK says {hello.channels}"
    )
    for c in caps.channels:
        assert c.motor and c.encoder and c.control, f"channel {c.ch} lists nothing: {c}"
        assert c.max_rate_hz <= 100_000, f"channel {c.ch}: max_rate_hz {c.max_rate_hz}"


@check(
    "capabilities.parts",
    "protocol",
    "With 4 channels, CAPABILITIES comes in several lines and the client merges them",
    fresh=True,
)
async def capabilities_in_parts(ctx: Context) -> None:
    device = await ctx.start(channels=4)
    async with ctx.client(device) as (client, _):
        assert client.info is not None
        assert [c.ch for c in client.info.capabilities.channels] == [0, 1, 2, 3]
        # HELLO_ACK, then CAPABILITIES in two or more lines (ADR-0009).
        assert client.stats["received"] >= 3, client.stats
        assert client.stats["unmatched"] == 0, client.stats


@check(
    "status.seven_channels",
    "protocol",
    "With 7 channels, STATUS and every TELEMETRY row still fit one line",
    fresh=True,
)
async def seven_channels(ctx: Context) -> None:
    device = await ctx.start(channels=7)
    async with ctx.client(device) as (client, events):
        status = await client.status()
        assert len(status.channels) == 7, status
        await client.request(m.SetTelemetry, rate_hz=50, fields=TELEMETRY_FIELDS)
        await until(lambda: bool(events.telemetry), 1.0)
        assert [len(row) for row in events.telemetry[0][1].d] == [5] * 7


@check("version.unknown", "protocol", "A message of an unknown protocol version is refused")
async def unknown_version(ctx: Context) -> None:
    async with ctx.raw() as raw:
        if raw.encoding == "bin1":
            await raw.write(bin1.raw_frame(bin1.TYPE_IDS["GET_STATUS"], 40, b"{}", ver=2))
        else:
            await raw.write(frame(b'{"v":1,"s":40,"t":"GET_STATUS"}'))
        _, reply = await raw.wait(lambda r: getattr(r, "re", None) == 40)
        assert isinstance(reply, m.Nack) and reply.code == "UNSUPPORTED_VERSION", reply
        await raw.expect_nack("UNSUPPORTED_VERSION", m.Hello, host="future", protocols=[1])


async def _heartbeats(ctx: Context, enable: bool) -> None:
    async with ctx.client() as (client, events):
        if enable:
            await client.request(m.Enable, ch=0)
        await asyncio.sleep(4 * ctx.watchdog_s)  # four periods, nothing but heartbeats
        assert events.faults == [], events.faults
        # HELLO, GET_CAPABILITIES, CLEAR_FAULT, STOP, and >= 9 heartbeats
        assert client.stats["sent"] >= 4 + 9, client.stats
        status = await client.status()
        assert all(c.fault is None for c in status.channels), status
        if enable:
            assert status.state == "enabled" and status.channels[0].enabled, status


@check(
    "watchdog.heartbeats",
    "protocol",
    "Heartbeats alone keep the watchdog quiet for four periods",
)
async def heartbeats_keep_quiet(ctx: Context) -> None:
    await _heartbeats(ctx, enable=False)


@check(
    "watchdog.silence",
    "protocol",
    "Silence trips the watchdog within watchdog_ms + 10 %, once; telemetry stops; "
    "CLEAR_FAULT clears it",
)
async def silence_trips_the_watchdog(ctx: Context) -> None:
    async with ctx.raw() as raw:
        await raw.stop_heartbeat()
        rate = min(50, ctx.caps.max_telemetry_hz)
        await raw.expect_ack(m.SetTelemetry, rate_hz=rate, fields=["pos"])
        sent_from, sent_by = raw.write_started, raw.last_write
        t_fault, fault = await raw.wait(
            lambda r: isinstance(r, m.Fault), timeout=4 * ctx.watchdog_s
        )
        assert (fault.code, fault.ch) == ("WATCHDOG", None), fault
        # Phase 2 acceptance: within watchdog_ms + 10 % (the trip back is in this too).
        wd = ctx.watchdog_s
        # Lower bound from the start of the last write, upper bound from its end, both
        # to the moment the FAULT arrived (not when this coroutine got to look at it).
        early, late = t_fault - sent_from, t_fault - sent_by
        assert early >= wd and late <= wd * 1.1, (
            f"tripped {late * 1000:.0f}-{early * 1000:.0f} ms after the last message"
        )
        frames = len(raw.of_type("TELEMETRY"))
        await asyncio.sleep(1.6 * wd)
        assert len(raw.of_type("TELEMETRY")) == frames, "telemetry went on with the host gone"
        assert len(raw.of_type("FAULT")) == 1, "FAULT must be reported once"
        raw.start_heartbeat()
        await raw.expect_ack(m.ClearFault)
        status = await raw.request(m.GetStatus)
        assert all(c.fault is None for c in status.channels), status


@check(
    "watchdog.first_message",
    "protocol",
    "The watchdog waits for the first message after power-up",
    fresh=True,
)
async def watchdog_waits(ctx: Context) -> None:
    device = await ctx.start(watchdog_ms=50)
    host = RawHost(await ctx.open(device), 50)
    try:
        await asyncio.sleep(0.2)
        assert host.of_type("FAULT") == [], "the watchdog tripped before anyone spoke"
        await host.send(host.make(m.Heartbeat))
        _, fault = await host.wait(lambda r: isinstance(r, m.Fault), timeout=1.0)
        assert fault.code == "WATCHDOG", fault
    finally:
        await host.close()


@check(
    "telemetry.rate",
    "protocol",
    "TELEMETRY at 100 Hz (or the device's maximum) for 2 s gives the right number of frames",
)
async def telemetry_rate(ctx: Context) -> None:
    rate = min(100, ctx.caps.max_telemetry_hz)
    fields = [f for f in ("pos", "vel", "err") if f in ctx.caps.channels[0].telemetry] or ["pos"]
    async with ctx.client() as (client, events):
        await client.request(m.SetTelemetry, rate_hz=rate, fields=fields)
        t0 = time.monotonic()
        await asyncio.sleep(2.1)
        frames = [f for t, f in events.telemetry if t0 <= t < t0 + 2.0]
        expected = 2 * rate
        # Phase 2 acceptance: 200 ± 4 at 100 Hz (± 2 %)
        assert abs(len(frames) - expected) <= max(1, expected // 50), (
            f"{len(frames)} frames in 2 s at {rate} Hz, expected {expected}"
        )
        n = ctx.hello.channels
        assert all(len(f.d) == n and all(len(r) == len(fields) for r in f.d) for f in frames)
        stamps = [f.t_us for f in frames]
        assert stamps == sorted(stamps), "t_us goes backwards"


@check(
    "telemetry.fields",
    "protocol",
    "TELEMETRY rows hold the requested fields; a rate over max_telemetry_hz is refused; "
    "HELLO turns telemetry off",
)
async def telemetry_fields(ctx: Context) -> None:
    async with ctx.raw() as raw:
        start = len(raw.inbox)
        rate = min(50, ctx.caps.max_telemetry_hz)
        await raw.expect_ack(m.SetTelemetry, rate_hz=rate, fields=["out", "pos"])
        _, frame_ = await raw.wait(lambda r: isinstance(r, m.Telemetry), start=start)
        assert len(frame_.d) == ctx.hello.channels and all(len(r) == 2 for r in frame_.d), frame_
        over = ctx.caps.max_telemetry_hz + 1
        await raw.expect_nack("CONFIG", m.SetTelemetry, rate_hz=over, fields=["pos"])
        await raw.request(m.Hello, host="conformance", protocols=[0])  # a new session
        await asyncio.sleep(0.05)
        count = len(raw.of_type("TELEMETRY"))
        await asyncio.sleep(0.15)
        assert len(raw.of_type("TELEMETRY")) == count, "telemetry went on after HELLO"


@check(
    "stop.first",
    "protocol",
    "STOP behind 50 queued messages is answered first",
)
async def stop_first(ctx: Context) -> None:
    async with ctx.raw() as raw:
        queued = [raw.make(m.GetStatus) for _ in range(50)]
        stop = raw.make(m.Stop)
        data = b"".join(raw.encode(msg) for msg in [*queued, stop])
        # One pty write is passed on in 2 KiB pieces: keep the burst in one piece,
        # so the device has all of it when it reads (as from a USB packet).
        assert len(data) < 2048
        start = len(raw.inbox)
        await raw.write(data)
        await raw.wait(lambda r: getattr(r, "re", None) == queued[-1].s, start=start)
        replies = [r for _, r in raw.inbox[start:] if getattr(r, "re", None) is not None]
        assert isinstance(replies[0], m.Ack) and replies[0].re == stop.s, replies[0]
        assert [r.re for r in replies[1:]] == [q.s for q in queued]


@check(
    "nack.bad_lines",
    "protocol",
    "Bad lines are refused (INVALID, UNKNOWN_TYPE) or dropped (CRC error, no sequence, "
    "not a protocol line) as DEVICE_PROTOCOL §5 says",
)
async def bad_lines(ctx: Context) -> None:
    async with ctx.raw() as raw:
        start = len(raw.inbox)
        if raw.encoding == "bin1":
            ids = bin1.TYPE_IDS
            await raw.write(bin1.raw_frame(ids["SET_TELEMETRY"], 50, b"{}"))  # no rate, no fields
            await raw.write(bin1.raw_frame(0x7F, 51, b"{}"))  # no such type
        else:
            await raw.write(frame(b'{"v":0,"s":50,"t":"SET_TELEMETRY"}'))  # no rate, no fields
            await raw.write(frame(b'{"v":0,"s":51,"t":"MAKE_COFFEE"}'))
        _, invalid = await raw.wait(lambda r: getattr(r, "re", None) == 50, start=start)
        _, unknown = await raw.wait(lambda r: getattr(r, "re", None) == 51, start=start)
        assert (invalid.code, unknown.code) == ("INVALID", "UNKNOWN_TYPE"), (invalid, unknown)
        if raw.encoding == "bin1":
            flipped = bytearray(bin1.frame_of(m.GetStatus(s=52)))
            flipped[5] ^= 0x01  # one flipped bit: the CRC catches it
            await raw.write(bin1.cobs.encode(bytes(flipped)) + b"\x00")
            await raw.write(b"\x02\x01\x00")  # one byte: no header, nothing to answer
            await raw.write(b"not a protocol frame\x00")  # not even COBS
        else:
            line = bytearray(encode(m.GetStatus(s=52)))
            line[5] ^= 0x01  # one flipped bit: the CRC catches it
            await raw.write(bytes(line))
            await raw.write(frame(b'{"v":0,"t":"GET_STATUS"}'))  # no "s": nothing to answer
            await raw.write(b"not a protocol line\n")
        await asyncio.sleep(0.15)
        assert raw.replies_to(52) == [], "a line with a bad CRC was answered"
        nacks = [r.re for _, r in raw.inbox[start:] if r.t == "NACK"]
        assert nacks == [50, 51], f"NACKs for {nacks}"
        assert isinstance(await raw.request(m.GetStatus), m.Status)  # still serving


@check(
    "nack.config",
    "protocol",
    "A channel that doesn't exist and a telemetry rate over the maximum get NACK CONFIG",
)
async def config_nacks(ctx: Context) -> None:
    missing = ctx.hello.channels
    async with ctx.client() as (client, _):
        await nacked("CONFIG", client.request(m.GetFeedback, ch=missing))
        over = ctx.caps.max_telemetry_hz + 1
        await nacked("CONFIG", client.request(m.SetTelemetry, rate_hz=over, fields=["pos"]))
        assert isinstance(await client.status(), m.Status)  # still serving


# ==========================================================================
# Level motion: motors are enabled and moved
# ==========================================================================
@check(
    "watchdog.heartbeats_enabled",
    "motion",
    "Heartbeats alone keep the watchdog quiet with a channel enabled",
)
async def heartbeats_enabled(ctx: Context) -> None:
    await _heartbeats(ctx, enable=True)


@check(
    "watchdog.silence_enabled",
    "motion",
    "Silence with a moving channel: stopped within watchdog_ms + 10 %, the fault latches "
    "until CLEAR_FAULT and ENABLE",
    min_channels=2,
)
async def silence_with_motion(ctx: Context) -> None:
    async with ctx.raw() as raw:
        await raw.stop_heartbeat()
        rate = min(50, ctx.caps.max_telemetry_hz)
        await raw.expect_ack(m.SetTelemetry, rate_hz=rate, fields=["pos"])
        await raw.expect_ack(m.Enable, ch=0)  # channel 1 stays disabled
        await raw.expect_ack(m.SetVelocity, ch=0, vel=2.0)
        sent_from, sent_by = raw.write_started, raw.last_write
        t_fault, fault = await raw.wait(
            lambda r: isinstance(r, m.Fault), timeout=4 * ctx.watchdog_s
        )
        assert (fault.code, fault.ch) == ("WATCHDOG", None), fault
        wd = ctx.watchdog_s
        # Lower bound from the start of the last write, upper bound from its end, both
        # to the moment the FAULT arrived (not when this coroutine got to look at it).
        early, late = t_fault - sent_from, t_fault - sent_by
        assert early >= wd and late <= wd * 1.1, (
            f"tripped {late * 1000:.0f}-{early * 1000:.0f} ms after the last message"
        )
        frames = len(raw.of_type("TELEMETRY"))
        await asyncio.sleep(1.6 * wd)
        assert len(raw.of_type("TELEMETRY")) == frames, "telemetry went on with the host gone"
        assert len(raw.of_type("FAULT")) == 1, "FAULT must be reported once"

        # The host is back: the motor was stopped (stop_mode decel), the fault latched
        # on the channel that was enabled, and motion needs CLEAR_FAULT + ENABLE.
        raw.start_heartbeat()
        fb = await raw.request(m.GetFeedback, ch=0)
        assert abs(fb.vel) < 1e-3, f"still moving at {fb.vel} rad/s"
        status = await raw.request(m.GetStatus)
        assert status.state == "fault", status
        assert [(c.enabled, c.fault) for c in status.channels[:2]] == [
            (True, "WATCHDOG"),
            (False, None),
        ], status
        await raw.expect_nack("WATCHDOG", m.SetPosition, ch=0, pos=0.5)
        await raw.expect_ack(m.ClearFault)
        await raw.expect_nack("NOT_ENABLED", m.SetPosition, ch=0, pos=0.5)
        await raw.expect_ack(m.Enable, ch=0)
        await raw.expect_ack(m.SetPosition, ch=0, pos=0.5)


@check(
    "stop.discards",
    "motion",
    "STOP on one channel discards the motion queued before it; the other channel goes on",
    min_channels=2,
)
async def stop_discards(ctx: Context) -> None:
    async with ctx.raw() as raw:
        await raw.expect_ack(m.Enable)
        moves = [raw.make(m.SetPosition, ch=i % 2, pos=1.0 + i / 100) for i in range(20)]
        stop = raw.make(m.Stop, ch=0, mode="hold")
        start = len(raw.inbox)
        await raw.send(*moves, stop)
        await raw.wait(lambda r: getattr(r, "re", None) == moves[-1].s, start=start)
        replies = {r.re: r for _, r in raw.inbox[start:] if getattr(r, "re", None) is not None}
        assert isinstance(replies[stop.s], m.Ack), replies[stop.s]
        for mv in moves:
            reply = replies[mv.s]
            if mv.ch == 0:
                assert isinstance(reply, m.Nack) and reply.code == "STOPPED", reply
            else:
                assert isinstance(reply, m.Ack), reply

        # ch1 heads for its last move (1.19): wait for it rather than a fixed time.
        async def ch1_moved() -> bool:
            return (await raw.request(m.GetFeedback, ch=1)).pos > 0.5

        await until(ch1_moved, 2.0)
        # Checked after ch1 has moved, so ch0 had as long to drift: it must not have.
        pos0 = (await raw.request(m.GetFeedback, ch=0)).pos
        assert abs(pos0) <= ctx.still, f"the stopped channel moved to {pos0}"


@check(
    "motion.reach",
    "motion",
    "CONFIGURE_JOINT, ENABLE and a move reach the target at the configured cruise speed",
    min_channels=2,
)
async def reach_target(ctx: Context) -> None:
    async with ctx.client() as (client, events):
        await ctx.configure(client, 0, stop_mode="decel")
        rate = min(200, ctx.caps.max_telemetry_hz)
        await client.request(m.SetTelemetry, rate_hz=rate, fields=["pos", "vel"])
        await client.request(m.Enable, ch=0)
        start = len(events.telemetry)
        await client.request(m.SetPosition, ch=0, pos=2.0)

        async def arrived() -> bool:
            return abs((await feedback(client, 0)).pos - 2.0) < 1e-3

        await until(arrived, 1.5)
        speeds = [abs(f.d[0][1]) for _, f in events.telemetry[start:]]
        top = max(speeds)
        assert approx(top, FAST.vel, rel=0.05), f"cruised at {top} rad/s, configured {FAST.vel}"
        other = (await feedback(client, 1)).pos
        assert abs(other) <= ctx.still, f"the other channel moved to {other}"


@check("motion.vel_max", "motion", "A move's vel_max caps its speed")
async def vel_max_caps(ctx: Context) -> None:
    async with ctx.client() as (client, _):
        await ctx.configure(client, 0)
        await client.request(m.Enable, ch=0)
        t0 = time.monotonic()
        await client.request(m.SetPosition, ch=0, pos=1.0, vel_max=2.0)

        async def arrived() -> bool:
            return (await feedback(client, 0)).pos >= 0.999

        await until(arrived, 2.0)
        took = time.monotonic() - t0
        assert took > 0.45, f"1 rad at 2 rad/s took {took:.2f} s"  # 0.2 s at 8 rad/s


@check(
    "stop.modes",
    "motion",
    "STOP modes: decel ramps down and stays enabled, disable turns off, hold stops at once",
    min_channels=2,
)
async def stop_modes(ctx: Context) -> None:
    async with ctx.client() as (client, _):
        for ch in (0, 1):
            await ctx.configure(client, ch)
        await client.request(m.Enable)
        await client.request(m.SetVelocity, ch=0, vel=4.0)
        await client.request(m.SetVelocity, ch=1, vel=-4.0)
        await asyncio.sleep(0.15)
        vel = (await feedback(client, 0)).vel
        assert approx(vel, 4.0, rel=0.05), f"running at {vel} rad/s, commanded 4.0"

        await client.stop(ch=0, mode="decel")
        await client.stop(ch=1, mode="disable")
        await asyncio.sleep(0.3)
        assert abs((await feedback(client, 0)).vel) < 1e-3, "decel didn't stop"
        status = await client.status()
        assert [c.enabled for c in status.channels[:2]] == [True, False], status
        await nacked("NOT_ENABLED", client.request(m.SetPosition, ch=1, pos=0.0))

        await client.request(m.SetVelocity, ch=0, vel=4.0)
        await asyncio.sleep(0.15)
        await client.stop(ch=0, mode="hold")
        held = (await feedback(client, 0)).pos
        await asyncio.sleep(0.2)
        fb = await feedback(client, 0)
        assert abs(fb.vel) < 1e-2, f"hold left it at {fb.vel} rad/s"
        assert fb.pos - held < 4.0 * 0.1, "hold ramped down instead of stopping at once"
        assert (await client.status()).channels[0].enabled


@check(
    "motion.ack_false",
    "motion",
    'Setpoints with "ack": false get no reply, and are carried out',
    min_channels=2,
)
async def ack_false(ctx: Context) -> None:
    async with ctx.raw() as raw:
        await raw.expect_ack(m.Enable, ch=0)
        for ch in (0, 1):  # channel 1 is disabled: refused, silently
            msg = raw.make(m.SetPosition, ch=ch, pos=0.5, ack=False)
            await raw.send(msg)
            await asyncio.sleep(0.15)
            assert raw.replies_to(msg.s) == [], f"channel {ch} answered an ack: false setpoint"

        async def arrived() -> bool:  # the ack: false setpoint was carried out
            return abs((await raw.request(m.GetFeedback, ch=0)).pos - 0.5) < 1e-3

        await until(arrived, 1.0)


@check(
    "motion.set_zero",
    "motion",
    "SET_ZERO moves the reading, not the motor, and telemetry shows the new reading",
)
async def set_zero(ctx: Context) -> None:
    if "set_zero" not in ctx.caps.features:
        async with ctx.client() as (client, _):
            await nacked("CONFIG", client.request(m.SetZero, ch=0, pos=1.25))
        return
    async with ctx.client() as (client, events):
        if ctx.target.spawns:  # a fresh device; a board may have been zeroed before
            assert not (await client.status()).channels[0].homed
        # At rest first (a board's joint may still coast from the last check), so
        # only the offset is under test. The reading may wander by its read-back
        # noise: 0 on a simulated device, a count or so on an encoder, far below
        # what a wrong offset gives.
        noise = await ctx.at_rest(lambda ch: feedback(client, ch), 0)
        tol = min(max(1e-6, 2.0 * noise), ZERO_TOL_MAX)
        await client.request(m.SetZero, ch=0, pos=1.25)
        pos = (await feedback(client, 0)).pos
        assert abs(pos - 1.25) <= tol, f"the reading is {pos} after SET_ZERO 1.25 (±{tol:g})"
        assert (await client.status()).channels[0].homed
        start = len(events.telemetry)
        rate = min(50, ctx.caps.max_telemetry_hz)
        await client.request(m.SetTelemetry, rate_hz=rate, fields=["out", "pos"])
        await until(lambda: len(events.telemetry) > start, 1.0)
        row = events.telemetry[start][1].d[0]
        assert abs(row[1] - 1.25) <= tol and row[0] == 0.0, f"telemetry row {row} for out, pos"
        await client.request(m.Enable, ch=0)
        await asyncio.sleep(0.05)
        vel = (await feedback(client, 0)).vel
        assert abs(vel) <= ctx.still, f"enabling after SET_ZERO moved it at {vel} rad/s"


def _unlisted(listed: list[str], candidates: tuple[str, ...]) -> str:
    return next(c for c in candidates if c not in listed)


@check(
    "nack.motion",
    "motion",
    "CONFIG, NOT_ENABLED and LIMIT refusals: a missing channel, a driver the channel "
    "doesn't list, motion while disabled, past a limit, CONFIGURE_JOINT while enabled",
    min_channels=2,
)
async def motion_nacks(ctx: Context) -> None:
    missing = ctx.hello.channels
    support = ctx.caps.channels[1]
    limits = m.JointLimits(min=-2 * math.pi, max=2 * math.pi, vel=6.0, acc=80.0)
    async with ctx.client() as (client, _):
        await nacked("CONFIG", client.request(m.SetPosition, ch=missing, pos=0.0))
        await nacked("CONFIG", client.request(m.Enable, ch=missing))
        await nacked("CONFIG", ctx.configure(client, missing))
        motor = _unlisted(support.motor, ("hobby_servo", "no_such_motor"))
        encoder = _unlisted(support.encoder, ("resolver", "no_such_encoder"))
        await nacked("CONFIG", ctx.configure(client, 1, motor={"type": motor}))
        await nacked("CONFIG", ctx.configure(client, 1, encoder={"type": encoder}))
        await nacked("NOT_ENABLED", client.request(m.SetPosition, ch=1, pos=0.0))
        await nacked("NOT_ENABLED", client.request(m.SetVelocity, ch=1, vel=1.0))
        await ctx.configure(client, 0, limits)
        await client.request(m.Enable, ch=0)
        await nacked("LIMIT", client.request(m.SetPosition, ch=0, pos=7.0))
        await nacked("LIMIT", client.request(m.SetVelocity, ch=0, vel=-9.0))
        await nacked("CONFIG", ctx.configure(client, 0))  # enabled
        await client.request(m.Disable, ch=0)
        await ctx.configure(client, 0)


@check(
    "limit.exact",
    "motion",
    "A value at a limit is accepted and one just past it refused, compared exactly as sent",
    min_channels=2,
)
async def limit_exact(ctx: Context) -> None:
    # §6: compared exactly as sent. A float device must not round first:
    # 6.0000001 is the float 6.0, and the float 2π is above the double 2π.
    two_pi = 2 * math.pi
    past = math.nextafter(two_pi, math.inf)
    limits = m.JointLimits(min=-two_pi, max=two_pi, vel=6.0, acc=80.0)
    async with ctx.client() as (client, _):
        await ctx.configure(client, 0, limits)
        await client.request(m.Enable, ch=0)
        for vel in (6.0000001, -6.0000001):
            await nacked("LIMIT", client.request(m.SetVelocity, ch=0, vel=vel))
        for pos in (past, -past):
            await nacked("LIMIT", client.request(m.SetPosition, ch=0, pos=pos))
        await client.request(m.SetVelocity, ch=0, vel=6.0)
        await client.request(m.SetVelocity, ch=0, vel=-6.0)
        await client.request(m.SetPosition, ch=0, pos=two_pi)
        await client.request(m.SetPosition, ch=0, pos=-two_pi)
        await client.request(m.Stop, ch=0, mode="hold")
        # Limits a float can't hold exactly: 0.1 is 0.100000001… as a float.
        tight = m.JointLimits(min=-0.1, max=0.1, vel=0.3, acc=20.0)
        await ctx.configure(client, 1, tight)
        await client.request(m.Enable, ch=1)
        await nacked("LIMIT", client.request(m.SetPosition, ch=1, pos=0.1000000001))
        await nacked("LIMIT", client.request(m.SetPosition, ch=1, pos=-0.1000000001))
        await nacked("LIMIT", client.request(m.SetVelocity, ch=1, vel=0.3000000001))
        await client.request(m.SetPosition, ch=1, pos=0.1)
        await client.request(m.SetPosition, ch=1, pos=-0.1)
        await client.request(m.SetVelocity, ch=1, vel=0.3)
        await client.request(m.Disable)


@check(
    "limit.drive_past",
    "motion",
    "Driving past a limit faults with LIMIT, decelerates to a stop and latches",
)
async def drive_past_a_limit(ctx: Context) -> None:
    async with ctx.client() as (client, events):
        await ctx.configure(client, 0)
        await client.request(m.Enable, ch=0)
        await client.request(m.SetVelocity, ch=0, vel=8.0)
        fault = await events.fault(timeout=2.0)
        assert (fault.ch, fault.code) == (0, "LIMIT"), fault
        await asyncio.sleep(0.35)  # 0.1 s ramp, then the motor's lag settles
        fb = await feedback(client, 0)
        assert abs(fb.vel) < 1e-3, f"still moving at {fb.vel} rad/s"
        # It stops past the limit by the decel distance v²/2a plus the motor's lag v·τ.
        overshoot = FAST.max + FAST.vel**2 / (2 * FAST.acc) + FAST.vel * LAG_S + 0.01
        assert fb.pos < overshoot, f"stopped at {fb.pos}, limit {FAST.max}"
        status = await client.status()
        assert (status.channels[0].enabled, status.channels[0].fault) == (True, "LIMIT"), status
        await nacked("LIMIT", client.request(m.SetVelocity, ch=0, vel=-1.0))
        await client.request(m.ClearFault, ch=0)
        await client.request(m.Enable, ch=0)
        await client.request(m.SetPosition, ch=0, pos=0.0)  # back inside is allowed


# ----------------------------------------------------------------------
# Faults, through a device program's stdin hooks
@check(
    "fault.latch",
    "motion",
    "An injected FOLLOWING_ERROR disables the channel and latches until CLEAR_FAULT and ENABLE",
    hooks=True,
    min_channels=2,
)
async def fault_latches(ctx: Context) -> None:
    async with ctx.client() as (client, events):
        await client.request(m.Enable)
        await ctx.hook("fault FOLLOWING_ERROR 0")
        fault = await events.fault()
        assert (fault.ch, fault.code) == (0, "FOLLOWING_ERROR"), fault
        status = await client.status()
        assert status.state == "fault", status
        assert [(c.enabled, c.fault) for c in status.channels[:2]] == [
            (False, "FOLLOWING_ERROR"),
            (True, None),
        ], status
        await nacked("FOLLOWING_ERROR", client.request(m.SetPosition, ch=0, pos=0.5))
        await nacked("FOLLOWING_ERROR", client.request(m.Enable, ch=0))
        await client.request(m.ClearFault, ch=0)
        await nacked("NOT_ENABLED", client.request(m.SetPosition, ch=0, pos=0.5))
        await client.request(m.Enable, ch=0)
        await client.request(m.SetPosition, ch=0, pos=0.5)
        assert events.faults == [fault], "FAULT must be sent once"


def _driver_fault(code: str) -> CheckFn:
    async def run(ctx: Context) -> None:
        async with ctx.client() as (client, events):
            await client.request(m.Enable)
            await ctx.hook(f"fault {code} 1")
            fault = await events.fault()
            assert (fault.ch, fault.code) == (1, code), fault
            enabled = [c.enabled for c in (await client.status()).channels[:2]]
            assert enabled == [True, False], enabled
            await nacked(code, client.request(m.SetPosition, ch=1, pos=0.5))

    return run


for _code in ("ENCODER", "OVERCURRENT", "OVERTEMP", "UNDERVOLTAGE"):
    check(
        f"fault.driver.{_code.lower()}",
        "motion",
        f"A driver fault ({_code}) disables its channel only",
        hooks=True,
        min_channels=2,
    )(_driver_fault(_code))


@check(
    "fault.first_code",
    "motion",
    "A later fault acts, but the first fault code stays until CLEAR_FAULT",
    hooks=True,
    min_channels=2,
)
async def first_code_stays(ctx: Context) -> None:
    async with ctx.client() as (client, events):
        await client.request(m.Enable)
        await ctx.hook("fault LIMIT 1")
        await ctx.hook("fault ENCODER 1")
        first = await events.fault()
        second = await events.fault(start=1)
        got = [(f.ch, f.code) for f in (first, second)]
        assert got == [(1, "LIMIT"), (1, "ENCODER")], got
        status = await client.status()
        # LIMIT alone decelerates and stays enabled; ENCODER's action still disabled it.
        states = [(c.enabled, c.fault) for c in status.channels[:2]]
        assert states == [(True, None), (False, "LIMIT")], states
        await nacked("LIMIT", client.request(m.SetPosition, ch=1, pos=0.5))
        await nacked("LIMIT", client.request(m.SetVelocity, ch=1, vel=1.0))
        await nacked("LIMIT", client.request(m.Enable, ch=1))
        await client.request(m.ClearFault, ch=1)
        assert (await client.status()).channels[1].fault is None
        await client.request(m.Enable, ch=1)
        await client.request(m.SetPosition, ch=1, pos=0.5)
        assert len(events.faults) == 2, events.faults


@check(
    "fault.all_channels",
    "motion",
    "A fault on every channel is one FAULT message",
    hooks=True,
)
async def fault_on_every_channel(ctx: Context) -> None:
    async with ctx.client() as (client, events):
        await client.request(m.Enable)
        await ctx.hook("fault overcurrent all")
        fault = await events.fault()
        assert (fault.ch, fault.code) == (None, "OVERCURRENT"), fault
        status = await client.status()
        states = [(c.enabled, c.fault) for c in status.channels]
        assert states == [(False, "OVERCURRENT")] * ctx.hello.channels, states
        await asyncio.sleep(0.1)
        assert len(events.faults) == 1, events.faults


@check(
    "fault.stall",
    "motion",
    "A stalled motor raises FOLLOWING_ERROR and is disabled",
    hooks=True,
)
async def stall(ctx: Context) -> None:
    async with ctx.client() as (client, events):
        await client.request(m.Enable, ch=0)
        await ctx.hook("stall 0")
        try:
            await client.request(m.SetPosition, ch=0, pos=2.0)
            fault = await events.fault()
            assert (fault.ch, fault.code) == (0, "FOLLOWING_ERROR"), fault
            assert not (await client.status()).channels[0].enabled
        finally:
            await ctx.hook("stall 0 off")


@check(
    "estop",
    "motion",
    "The E-stop disables everything and refuses CLEAR_FAULT and ENABLE until released",
    hooks=True,
)
async def estop(ctx: Context) -> None:
    async with ctx.client() as (client, events):
        await client.request(m.Enable)
        await ctx.hook("estop on")
        try:
            fault = await events.fault()
            assert (fault.ch, fault.code) == (None, "ESTOP"), fault
            status = await client.status()
            assert status.state == "estop", status
            assert not any(c.enabled for c in status.channels), status
            await nacked("ESTOP", client.request(m.ClearFault))
            await nacked("ESTOP", client.request(m.Enable))
        finally:
            await ctx.hook("estop off")
        assert (await client.status()).state == "fault"  # released, still latched
        await client.request(m.ClearFault)
        await client.request(m.Enable)
        assert (await client.status()).state == "enabled"


# --------------------------------------------------------------------------
# Phase 7 (ADR-0025, -0026, -0027, -0029): checked only on a device that lists
# the feature or has the channel; otherwise skipped.
P7_FEATURES = ("dual_encoder", "get_gains", "test_move")
TEST_MOVE_MAX = 0.2
"""rad: the ``test_move_max`` the checks configure."""
TEST_MOVE_OVERSHOOT = 0.05
"""rad: how far past ``|travel|`` a test move may read when it ends (a tick of
travel and the coasting after the motor is cut)."""


def _needs(ctx: Context, feature: str) -> None:
    if feature not in ctx.caps.features:
        raise Unavailable(f"the device doesn't list {feature}")


def _channels_with(ctx: Context, test: Callable[[m.ChannelCapabilities], bool]) -> list[int]:
    return [row.ch for row in ctx.caps.channels if test(row)]


def _drivable(row: m.ChannelCapabilities) -> bool:
    """A channel whose motor the board drives itself (a test move can run)."""
    return bool(row.motor) and row.motor[0] not in ("none", "rc_servo", "odrive_can")


@check(
    "p7.capabilities",
    "protocol",
    "Phase 7 capabilities agree: dual_encoder with a channel's encoder2, "
    "and pos2 in that channel's telemetry",
)
async def p7_capabilities(ctx: Context) -> None:
    caps = ctx.caps
    if not set(P7_FEATURES) & set(caps.features) and not any(
        row.encoder2 or "none" in row.motor or "rc_servo" in row.motor for row in caps.channels
    ):
        raise Unavailable("the device has no Phase 7 feature")
    dual = [row.ch for row in caps.channels if row.encoder2]
    assert ("dual_encoder" in caps.features) == bool(dual), (
        f"features {caps.features} but channels {dual} have an encoder2"
    )
    for row in caps.channels:
        if row.encoder2:
            assert "pos2" in row.telemetry, f"channel {row.ch} has encoder2 but no pos2 telemetry"
        if "none" in row.motor:
            assert row.motor == ["none"], f"channel {row.ch}: motor {row.motor}"
            assert row.control == [], f"channel {row.ch} has no motor but control {row.control}"


@check(
    "p7.get_gains",
    "protocol",
    "GET_GAINS answers GAINS with the channel's gain names, and SET_GAINS shows in it",
)
async def p7_get_gains(ctx: Context) -> None:
    _needs(ctx, "get_gains")
    async with ctx.client() as (client, _):
        await nacked("CONFIG", client.request(m.GetGains, ch=ctx.hello.channels))
        for row in ctx.caps.channels:
            if not row.gains:
                await nacked("INVALID", client.request(m.GetGains, ch=row.ch))
                continue
            reply = await client.request(m.GetGains, ch=row.ch)
            assert isinstance(reply, m.Gains) and reply.ch == row.ch, reply
            assert set(reply.gains) <= set(row.gains), f"{reply.gains} vs names {row.gains}"
            assert "kp" in reply.gains or "kp" not in row.gains, reply.gains
        rows = _channels_with(ctx, lambda r: bool(r.gains) and "kp" in (r.gains or []))
        if rows and "pid_tuning" in ctx.caps.features:
            ch = rows[0]
            before = await client.get_gains(ch)
            kp = before["kp"] + 0.5
            await client.request(m.SetGains, ch=ch, gains={"kp": kp})
            try:
                after = await client.get_gains(ch)
                assert approx(after["kp"], kp, rel=1e-5), f"kp {after['kp']} after SET_GAINS {kp}"
            finally:
                await client.request(m.SetGains, ch=ch, gains={"kp": before["kp"]})


@check(
    "p7.no_motor",
    "motion",
    "An encoder-only channel (motor none) refuses ENABLE, motion and TEST_MOVE with "
    "NO_MOTOR; ENABLE for every channel leaves it out",
)
async def p7_no_motor(ctx: Context) -> None:
    chans = _channels_with(ctx, lambda r: r.motor == ["none"])
    if not chans:
        raise Unavailable("no channel without a motor")
    ch = chans[0]
    async with ctx.client() as (client, _):
        await ctx.configure(client, ch)
        await nacked("NO_MOTOR", client.request(m.Enable, ch=ch))
        await nacked("NO_MOTOR", client.request(m.SetPosition, ch=ch, pos=0.0))
        await nacked("NO_MOTOR", client.request(m.SetVelocity, ch=ch, vel=0.1))
        if "test_move" in ctx.caps.features:
            await nacked(
                "NO_MOTOR",
                client.request(m.TestMove, ch=ch, travel=0.1, duty=0.1, timeout_ms=100),
            )
        await client.request(m.Enable)
        status = await client.status()
        assert not status.channels[ch].enabled, f"ENABLE enabled channel {ch}: {status}"
        assert status.channels[ch].fault is None, status
        pos = (await feedback(client, ch)).pos  # it still measures
        assert math.isfinite(pos)


@check(
    "p7.test_move",
    "motion",
    "TEST_MOVE is bounded on the device: only disabled, at most test_move_max (LIMIT), "
    "ends by travel, timeout or STOP with one TEST_MOVE_DONE, and leaves it disabled",
)
async def p7_test_move(ctx: Context) -> None:
    _needs(ctx, "test_move")
    chans = _channels_with(ctx, _drivable)
    if not chans:
        raise Unavailable("no channel whose motor the board drives")
    ch = chans[0]
    async with ctx.client() as (client, _):
        await ctx.configure(client, ch)  # no test_move_max: refused
        await nacked(
            "CONFIG", client.request(m.TestMove, ch=ch, travel=0.1, duty=0.1, timeout_ms=100)
        )
        await ctx.configure(client, ch, test_move_max=TEST_MOVE_MAX)
        await nacked(
            "LIMIT",
            client.request(
                m.TestMove, ch=ch, travel=-(TEST_MOVE_MAX + 0.05), duty=0.1, timeout_ms=100
            ),
        )
        await client.request(m.Enable, ch=ch)
        await nacked(
            "CONFIG", client.request(m.TestMove, ch=ch, travel=0.1, duty=0.1, timeout_ms=100)
        )
        await client.request(m.Disable, ch=ch)
        await ctx.at_rest(lambda c: feedback(client, c), ch)

        start = (await feedback(client, ch)).pos
        try:
            done = await client.test_move(ch, 0.1, 0.3, 2000)
        except Nacked as err:
            if err.code == "NOT_SUPPORTED":
                raise Unavailable(f"channel {ch} can't run a test move") from err
            raise
        assert done.ch == ch and done.end == "travel", done
        moved = max(abs(done.moved), abs(done.moved2 or 0.0))
        assert 0.1 <= moved + 1e-6, f"ended by travel after {moved} rad (travel 0.1)"
        assert abs(done.moved) <= 0.1 + TEST_MOVE_OVERSHOOT, f"moved {done.moved} (travel 0.1)"
        assert done.ms <= 2000, done
        status = await client.status()
        assert not status.channels[ch].enabled, f"still enabled after the test move: {status}"
        # ``moved`` is the reading when the motor was cut; a free motor coasts on a bit.
        await ctx.at_rest(lambda c: feedback(client, c), ch)
        total = (await feedback(client, ch)).pos - start
        assert total * done.moved > 0, f"reported moved {done.moved}, read {total} at rest"

        done = await client.test_move(ch, -0.2, 0.01, 40)  # too slow to get there
        assert done.end == "timeout" and abs(done.moved) < 0.2, done
        assert 30 <= done.ms <= 200, f"a 40 ms test move ran {done.ms} ms"

        waiting = asyncio.ensure_future(client.test_move(ch, 0.2, 0.01, 2000))
        await asyncio.sleep(0.05)
        await client.stop(ch, "decel")  # any STOP ends it
        done = await asyncio.wait_for(waiting, 1.0)
        assert done.end == "stopped" and done.ms < 1000, done
        assert not (await client.status()).channels[ch].enabled


@check(
    "p7.servo",
    "motion",
    "An RC servo (rc_servo) goes to its park angle on ENABLE, follows a move, and "
    "refuses TEST_MOVE with NOT_SUPPORTED",
)
async def p7_servo(ctx: Context) -> None:
    chans = _channels_with(ctx, lambda r: r.motor == ["rc_servo"])
    if not chans:
        raise Unavailable("no RC servo channel")
    ch = chans[0]
    servo = {"type": "rc_servo", "min_us": 1000, "max_us": 2000, "range": math.pi, "park": 0.25}
    async with ctx.client() as (client, _):
        await nacked("CONFIG", ctx.configure(client, ch, motor={**servo, "park": 2.0}))
        await ctx.configure(client, ch, motor=servo)
        await client.request(m.Enable, ch=ch)
        pos = (await feedback(client, ch)).pos
        assert abs(pos - 0.25) < 1e-3, f"read {pos} after ENABLE, park 0.25"
        await client.request(m.SetPosition, ch=ch, pos=-0.5)

        async def arrived() -> bool:
            return abs((await feedback(client, ch)).pos + 0.5) < 1e-3

        await until(arrived, 1.5)
        await client.request(m.Disable, ch=ch)
        if "test_move" in ctx.caps.features:
            await nacked(
                "NOT_SUPPORTED",
                client.request(m.TestMove, ch=ch, travel=0.1, duty=0.1, timeout_ms=100),
            )


@check(
    "p7.dual_encoder",
    "motion",
    "A joint encoder (encoder2): pos2 in telemetry, SET_ZERO zeroes both, "
    "pid_source joint follows it, and bad encoder2 settings are CONFIG",
)
async def p7_dual_encoder(ctx: Context) -> None:
    _needs(ctx, "dual_encoder")
    chans = _channels_with(ctx, lambda r: bool(r.encoder2) and _drivable(r))
    if not chans:
        raise Unavailable("no driven channel with an encoder2")
    ch = chans[0]
    row = ctx.caps.channels[ch]
    assert row.encoder2 is not None
    enc2 = {"type": row.encoder2[0], "ratio": 1.0}
    async with ctx.client() as (client, events):
        await nacked("CONFIG", ctx.configure(client, ch, pid_source="joint"))  # no encoder2
        await nacked("CONFIG", ctx.configure(client, ch, encoder2={"type": "no_such_encoder"}))
        await nacked("CONFIG", ctx.configure(client, ch, encoder2={**enc2, "ratio": 0}))
        await ctx.configure(client, ch, encoder2=enc2)
        await ctx.at_rest(lambda c: feedback(client, c), ch)
        await client.request(m.SetZero, ch=ch, pos=0.3)
        rate = min(100, ctx.caps.max_telemetry_hz)
        start = len(events.telemetry)
        await client.request(m.SetTelemetry, rate_hz=rate, fields=["pos", "pos2"])
        await until(lambda: len(events.telemetry) > start, 1.0)
        pos, pos2 = events.telemetry[-1][1].d[ch]
        assert abs(pos - 0.3) < 1e-2 and abs(pos2 - 0.3) < 1e-2, f"pos {pos}, pos2 {pos2}"

        for source in ("motor", "joint"):
            await ctx.configure(client, ch, encoder2=enc2, pid_source=source)
            await client.request(m.Enable, ch=ch)
            target = 0.8 if source == "motor" else 0.3

            async def arrived(target: float = target) -> bool:
                return abs((await feedback(client, ch)).pos - target) < 5e-3

            await client.request(m.SetPosition, ch=ch, pos=target)
            await until(arrived, 2.0)
            await asyncio.sleep(0.05)
            pos, pos2 = events.telemetry[-1][1].d[ch]
            assert abs(pos2 - pos) < 2e-2, f"pid_source {source}: pos {pos}, pos2 {pos2}"
            await client.request(m.Disable, ch=ch)
        assert not events.faults, events.faults


__all__ = [
    "CHECKS",
    "LEVELS",
    "Check",
    "Context",
    "Level",
    "check",
    "checks_for",
    "find",
]
