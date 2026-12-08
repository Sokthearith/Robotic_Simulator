"""The device conformance suite: one set of scenarios for every protocol v0 device.

It holds the Phase 2 device acceptance scenarios (PLAN-phase-2.md, Step 2)
and the basics of DEVICE_PROTOCOL.md §3-6, written once and run against:

- FakeDevice, the Python reference (``test_fake_device_conformance.py``);
- the firmware's PC build, ``native_device`` (``test_firmware_native.py``).

Both run the same way: a program on a pseudo-terminal that prints the serial
port as its first stdout line and takes FakeDevice's test hooks on stdin
(``fault <CODE> <ch>``, ``estop on|off``, ``stall <ch>``, ``status``). The
tests talk to it as the backend talks to a real board: ``SerialTransport`` on
the port, with ``DeviceClient`` (or ``DeviceManager``) on top. A raw host that
writes protocol lines itself is used only where the client would hide what the
device does (bad lines, several messages in one write, silence).

Use: subclass ``DeviceConformance`` in a ``test_*.py`` file and give it the
fixtures ``device_command`` (the program's argv, without options) and
``identity`` (the ``device``, ``board`` and ``uid`` its ``HELLO_ACK`` gives).
The tests are real time; tolerances are Phase 2's.
"""

from __future__ import annotations

import asyncio
import contextlib
import inspect
import math
import queue
import signal
import subprocess
import threading
import time
from collections.abc import AsyncIterator, Awaitable, Callable
from typing import Any

import pytest

from robotic_simulator.hardware.devices.client import DeviceClient, Nacked
from robotic_simulator.hardware.manager import (
    ConnectSpec,
    DeviceChanged,
    DeviceManager,
    FaultRaised,
    TelemetryFrame,
)
from robotic_simulator.hardware.protocol import messages as m
from robotic_simulator.hardware.protocol.json0 import Json0Decoder, Received, encode, frame
from robotic_simulator.hardware.transports import SerialTransport, Transport, TransportClosed

WATCHDOG_MS = 250
FAST = m.JointLimits(min=-3.0, max=3.0, vel=8.0, acc=80.0)
"""Fast motors keep the tests short: 1 rad takes about 0.3 s."""
LAG_S = 0.02
"""Both devices' motor follows its trajectory with this first-order lag (s)."""
TELEMETRY_FIELDS = ["pos", "vel", "cur", "err", "out"]
COMMANDS_HELP = (
    "commands: fault <CODE> [<ch>|all] · estop on|off · stall <ch> [on|off] · status · help"
)
START_TIMEOUT_S = 15.0
HOOK_TIMEOUT_S = 5.0


# --------------------------------------------------------------------------
# A device program on a pseudo-terminal
class DeviceProcess:
    """A device program (FakeDevice or native_device) serving on a pseudo-terminal."""

    def __init__(self, proc: subprocess.Popen[str], port: str, lines: queue.Queue[str | None]):
        self.proc = proc
        self.port = port
        self._lines = lines
        self.stderr: list[str] = []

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
        if first is None or not first.startswith("/"):
            proc.kill()
            proc.wait()
            raise AssertionError(f"{argv[0]} didn't print a port: {first!r} {''.join(errors)}")
        device = cls(proc, first.strip(), lines)
        device.stderr = errors
        return device

    async def hook(self, line: str) -> str:
        """Run one stdin test hook; return its reply line (``ok …`` or ``error: …``)."""
        assert self.proc.stdin is not None
        self.proc.stdin.write(line + "\n")
        self.proc.stdin.flush()
        reply = await asyncio.to_thread(_get, self._lines, HOOK_TIMEOUT_S)
        assert reply is not None, f"no reply to {line!r}"
        return reply.rstrip("\n")

    async def ok(self, line: str) -> str:
        reply = await self.hook(line)
        assert reply.startswith("ok"), f"{line!r} -> {reply!r}"
        return reply

    async def stop(self, sig: int = signal.SIGINT) -> int:
        """Send ``sig`` and wait for the program to end; its return code."""
        if self.proc.poll() is None:
            self.proc.send_signal(sig)
        try:
            code = await asyncio.to_thread(self.proc.wait, 10)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            code = await asyncio.to_thread(self.proc.wait, 10)
        for pipe in (self.proc.stdin, self.proc.stdout, self.proc.stderr):
            if pipe is not None:
                with contextlib.suppress(OSError):
                    pipe.close()
        return code


def _pump(stream: Any, put: Callable[[Any], None]) -> None:
    with contextlib.suppress(ValueError, OSError):
        for line in stream:
            put(line)
    put(None)


def _get(lines: queue.Queue[str | None], timeout: float) -> str | None:
    try:
        return lines.get(timeout=timeout)
    except queue.Empty:
        return None


# --------------------------------------------------------------------------
# A raw host: protocol lines in and out, no DeviceClient behaviour in between
class RawHost:
    def __init__(self, transport: Transport) -> None:
        self.transport = transport
        self.decoder = Json0Decoder("device")
        self.seq = m.SequenceCounter(1)
        self.inbox: list[tuple[float, m.Message]] = []
        self.last_write = 0.0
        self._changed = asyncio.Event()
        self._task = asyncio.create_task(self._read())
        self._heartbeat: asyncio.Task[None] | None = None

    def start_heartbeat(self, period: float = WATCHDOG_MS / 3000) -> None:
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

    async def write(self, data: bytes) -> None:
        await self.transport.write(data)
        self.last_write = time.monotonic()

    async def send(self, *messages: m.Message) -> None:
        """All in one write, so the device decodes them in one go."""
        await self.write(b"".join(encode(msg) for msg in messages))

    async def wait(
        self, match: Callable[[m.Message], bool], timeout: float = 1.0, start: int = 0
    ) -> tuple[float, m.Message]:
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

    async def request(self, cls: type[m.Message], timeout: float = 1.0, **fields: object) -> Any:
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

    def replies_to(self, s: int) -> list[m.Message]:
        return [r for _, r in self.inbox if getattr(r, "re", None) == s]

    def of_type(self, t: str, start: int = 0) -> list[m.Message]:
        return [msg for _, msg in self.inbox[start:] if msg.t == t]

    async def close(self) -> None:
        await self.stop_heartbeat()
        await self.transport.close()
        self._task.cancel()
        with contextlib.suppress(asyncio.CancelledError):
            await self._task


# --------------------------------------------------------------------------
# Helpers
class Events:
    """What a DeviceClient's callbacks saw."""

    def __init__(self) -> None:
        self.faults: list[m.Fault] = []
        self.telemetry: list[tuple[float, m.Telemetry]] = []
        self.changed = asyncio.Event()

    def on_fault(self, msg: m.Fault) -> None:
        self.faults.append(msg)
        self.changed.set()

    def on_telemetry(self, msg: m.Telemetry) -> None:
        self.telemetry.append((time.monotonic(), msg))
        self.changed.set()

    async def fault(self, timeout: float = 1.0, start: int = 0) -> m.Fault:
        async def find() -> m.Fault:
            while len(self.faults) <= start:
                self.changed.clear()
                await self.changed.wait()
            return self.faults[start]

        return await asyncio.wait_for(find(), timeout)


async def until(
    condition: Callable[[], bool | Awaitable[bool]], timeout: float, step: float = 0.02
) -> None:
    """Wait until ``condition()`` (a bool, or an awaitable of one) is true."""
    deadline = time.monotonic() + timeout

    async def check() -> bool:
        result = condition()
        return await result if inspect.isawaitable(result) else bool(result)

    while not await check():
        if time.monotonic() > deadline:
            raise AssertionError("condition not met in time")
        await asyncio.sleep(step)


async def feedback(client: DeviceClient, ch: int) -> m.Feedback:
    reply = await client.request(m.GetFeedback, ch=ch)
    assert isinstance(reply, m.Feedback) and reply.ch == ch
    return reply


async def nacked(code: str, request: Awaitable[Any]) -> Nacked:
    with pytest.raises(Nacked) as err:
        await request
    assert err.value.code == code, err.value
    return err.value


def configure(client: DeviceClient, ch: int, limits: m.JointLimits = FAST, **fields: Any):
    fields.setdefault("motor", {"type": "stepper_closed_loop"})
    fields.setdefault("encoder", {"type": "as5047_spi", "cpr": 16384})
    return client.request(m.ConfigureJoint, ch=ch, limits=limits, **fields)


# --------------------------------------------------------------------------
class DeviceConformance:
    """The shared scenarios. Subclass it with ``device_command`` and ``identity`` fixtures."""

    @pytest.fixture
    async def start_device(
        self, device_command: list[str]
    ) -> AsyncIterator[Callable[..., Awaitable[DeviceProcess]]]:
        """Start the device under test: ``await start_device(channels=2, watchdog_ms=250)``."""
        started: list[DeviceProcess] = []

        async def start(channels: int = 2, watchdog_ms: int = WATCHDOG_MS) -> DeviceProcess:
            argv = [
                *device_command,
                "--pty",
                "--channels",
                str(channels),
                "--watchdog-ms",
                str(watchdog_ms),
            ]
            device = await DeviceProcess.start(argv)
            started.append(device)
            return device

        yield start
        for device in started:
            await device.stop()

    @pytest.fixture
    async def device(self, start_device) -> DeviceProcess:
        return await start_device()

    @pytest.fixture
    async def link(self, device: DeviceProcess) -> AsyncIterator[tuple[DeviceClient, Events]]:
        """A connected DeviceClient (heartbeats on) on the 2-channel device, and its events."""
        async with self.client(device.port) as pair:
            yield pair

    @pytest.fixture
    async def raw(self, device: DeviceProcess) -> AsyncIterator[RawHost]:
        """A raw host on the 2-channel device, after HELLO, sending heartbeats."""
        host = RawHost(await SerialTransport.open(device.port))
        reply = await host.request(m.Hello, host="test", protocols=[0])
        assert isinstance(reply, m.HelloAck)
        host.start_heartbeat()
        yield host
        await host.close()

    @contextlib.asynccontextmanager
    async def client(self, port: str) -> AsyncIterator[tuple[DeviceClient, Events]]:
        events = Events()
        client = DeviceClient(
            await SerialTransport.open(port),
            on_fault=events.on_fault,
            on_telemetry=events.on_telemetry,
        )
        try:
            await client.connect()
            yield client, events
        finally:
            await client.close()

    # ----------------------------------------------------------------------
    # Handshake and identity
    async def test_handshake_is_fast_and_hello_ack_and_capabilities_are_complete(
        self, device: DeviceProcess, identity: dict[str, str]
    ) -> None:
        client = DeviceClient(await SerialTransport.open(device.port))
        try:
            t0 = time.monotonic()
            info = await client.connect()
            assert time.monotonic() - t0 < 0.05  # Phase 2 acceptance: < 50 ms
        finally:
            await client.close()
        hello, caps = info.hello, info.capabilities
        assert (hello.protocol, hello.channels, hello.encodings) == (0, 2, ["json0"])
        assert {k: getattr(hello, k) for k in identity} == identity
        assert hello.fw and hello.uid
        assert (caps.watchdog_ms, caps.max_telemetry_hz, caps.features) == (250, 500, ["set_zero"])
        assert [c.model_dump() for c in caps.channels] == [
            {
                "ch": ch,
                "motor": ["stepper_closed_loop"],
                "encoder": ["quadrature", "as5047_spi"],
                "control": ["position", "velocity"],
                "telemetry": TELEMETRY_FIELDS,
                "max_rate_hz": 1000,
            }
            for ch in (0, 1)
        ]

    async def test_four_channels_send_capabilities_in_parts_and_the_client_merges_them(
        self, start_device
    ) -> None:
        device = await start_device(channels=4)
        async with self.client(device.port) as (client, _):
            assert client.info is not None
            assert [c.ch for c in client.info.capabilities.channels] == [0, 1, 2, 3]
            # HELLO_ACK, then CAPABILITIES in two or more lines (ADR-0009).
            assert client.stats["received"] >= 3
            assert client.stats["unmatched"] == 0

    async def test_seven_channels_fit_status_and_telemetry(self, start_device) -> None:
        device = await start_device(channels=7)
        async with self.client(device.port) as (client, events):
            status = await client.status()
            assert len(status.channels) == 7
            await client.request(m.SetTelemetry, rate_hz=50, fields=TELEMETRY_FIELDS)
            await until(lambda: bool(events.telemetry), 1.0)
            assert [len(row) for row in events.telemetry[0][1].d] == [5] * 7

    async def test_an_unknown_version_is_refused(self, raw: RawHost) -> None:
        await raw.write(frame(b'{"v":1,"s":40,"t":"GET_STATUS"}'))
        _, reply = await raw.wait(lambda r: getattr(r, "re", None) == 40)
        assert isinstance(reply, m.Nack) and reply.code == "UNSUPPORTED_VERSION"
        await raw.expect_nack("UNSUPPORTED_VERSION", m.Hello, host="future", protocols=[1])

    # ----------------------------------------------------------------------
    # Watchdog and heartbeats
    async def test_heartbeats_keep_the_watchdog_quiet(self, link) -> None:
        client, events = link
        await client.request(m.Enable, ch=0)
        await asyncio.sleep(1.0)  # four watchdog periods with nothing but heartbeats
        assert events.faults == []
        assert client.stats["sent"] >= 1 + 1 + 1 + 9  # HELLO, GET_CAPS, ENABLE, ≥ 9 heartbeats
        status = await client.status()
        assert status.state == "enabled" and status.channels[0].fault is None

    async def test_silence_trips_the_watchdog_on_time_once_and_it_latches(
        self, raw: RawHost
    ) -> None:
        await raw.stop_heartbeat()
        await raw.expect_ack(m.SetTelemetry, rate_hz=50, fields=["pos"])
        await raw.expect_ack(m.Enable, ch=0)  # channel 1 stays disabled
        await raw.expect_ack(m.SetVelocity, ch=0, vel=2.0)
        last_sent = raw.last_write
        _, fault = await raw.wait(lambda r: isinstance(r, m.Fault), timeout=1.0)
        elapsed = time.monotonic() - last_sent
        assert (fault.code, fault.ch) == ("WATCHDOG", None)
        # Phase 2 acceptance: within watchdog_ms + 10 % (the trip back is in this too).
        assert 0.25 <= elapsed <= 0.25 * 1.1, elapsed
        frames = len(raw.of_type("TELEMETRY"))
        await asyncio.sleep(0.4)
        assert len(raw.of_type("TELEMETRY")) == frames  # streaming stopped with the host gone
        assert len(raw.of_type("FAULT")) == 1  # reported once, not every 250 ms

        # The host is back: the motor was stopped (stop_mode decel), the fault latched
        # on the channel that was enabled, and motion needs CLEAR_FAULT + ENABLE.
        raw.start_heartbeat()
        fb = await raw.request(m.GetFeedback, ch=0)
        assert abs(fb.vel) < 1e-3
        status = await raw.request(m.GetStatus)
        assert status.state == "fault"
        assert [(c.enabled, c.fault) for c in status.channels] == [
            (True, "WATCHDOG"),
            (False, None),
        ]
        await raw.expect_nack("WATCHDOG", m.SetPosition, ch=0, pos=0.5)
        await raw.expect_ack(m.ClearFault)
        await raw.expect_nack("NOT_ENABLED", m.SetPosition, ch=0, pos=0.5)
        await raw.expect_ack(m.Enable, ch=0)
        await raw.expect_ack(m.SetPosition, ch=0, pos=0.5)

    async def test_the_watchdog_waits_for_the_first_message(self, start_device) -> None:
        device = await start_device(watchdog_ms=50)
        host = RawHost(await SerialTransport.open(device.port))
        try:
            await asyncio.sleep(0.2)
            assert host.of_type("FAULT") == []  # nobody has spoken yet
            await host.send(host.make(m.Heartbeat))
            _, fault = await host.wait(lambda r: isinstance(r, m.Fault), timeout=1.0)
            assert fault.code == "WATCHDOG"
        finally:
            await host.close()

    # ----------------------------------------------------------------------
    # Telemetry
    async def test_telemetry_at_100_hz_for_2_s_gives_200_frames(self, link) -> None:
        client, events = link
        await client.request(m.SetTelemetry, rate_hz=100, fields=["pos", "vel", "err"])
        t0 = time.monotonic()
        await asyncio.sleep(2.1)
        frames = [f for t, f in events.telemetry if t0 <= t < t0 + 2.0]
        assert 196 <= len(frames) <= 204, len(frames)  # Phase 2 acceptance: 200 ± 4
        assert all(len(f.d) == 2 and all(len(row) == 3 for row in f.d) for f in frames)
        stamps = [f.t_us for f in frames]
        assert stamps == sorted(stamps)

    async def test_telemetry_rows_follow_the_requested_fields_and_hello_turns_it_off(
        self, raw: RawHost
    ) -> None:
        await raw.expect_ack(m.SetZero, ch=1, pos=0.75)
        start = len(raw.inbox)
        await raw.expect_ack(m.SetTelemetry, rate_hz=50, fields=["out", "pos"])
        _, frame_ = await raw.wait(lambda r: isinstance(r, m.Telemetry), start=start)
        assert frame_.d[1] == [0.0, 0.75]
        await raw.expect_nack("CONFIG", m.SetTelemetry, rate_hz=501, fields=["pos"])
        await raw.request(m.Hello, host="test", protocols=[0])  # a new session starts clean
        await asyncio.sleep(0.05)
        count = len(raw.of_type("TELEMETRY"))
        await asyncio.sleep(0.15)
        assert len(raw.of_type("TELEMETRY")) == count

    # ----------------------------------------------------------------------
    # STOP priority
    async def test_stop_behind_50_queued_messages_is_processed_first(self, raw: RawHost) -> None:
        queued = [raw.make(m.GetStatus) for _ in range(50)]
        stop = raw.make(m.Stop)
        data = b"".join(encode(msg) for msg in [*queued, stop])
        # One pty write is passed on in 2 KiB pieces: keep the burst in one piece,
        # so the device has all of it when it reads (as from a USB packet).
        assert len(data) < 2048
        start = len(raw.inbox)
        await raw.write(data)
        await raw.wait(lambda r: getattr(r, "re", None) == queued[-1].s, start=start)
        replies = [r for _, r in raw.inbox[start:] if getattr(r, "re", None) is not None]
        assert isinstance(replies[0], m.Ack) and replies[0].re == stop.s
        assert [r.re for r in replies[1:]] == [q.s for q in queued]

    async def test_stop_discards_the_motion_queued_before_it(self, raw: RawHost) -> None:
        await raw.expect_ack(m.Enable)
        moves = [raw.make(m.SetPosition, ch=i % 2, pos=1.0 + i / 100) for i in range(20)]
        stop = raw.make(m.Stop, ch=0, mode="hold")
        start = len(raw.inbox)
        await raw.send(*moves, stop)
        await raw.wait(lambda r: getattr(r, "re", None) == moves[-1].s, start=start)
        replies = {r.re: r for _, r in raw.inbox[start:] if getattr(r, "re", None) is not None}
        assert isinstance(replies[stop.s], m.Ack)
        for mv in moves:
            reply = replies[mv.s]
            if mv.ch == 0:
                assert isinstance(reply, m.Nack) and reply.code == "STOPPED", reply
            else:
                assert isinstance(reply, m.Ack), reply

        # ch1 heads for its last move (1.19). Wait for it rather than sleeping a fixed
        # time: a slow CI runner may take longer than 0.2 s to get past 0.5.
        async def ch1_moved() -> bool:
            return (await raw.request(m.GetFeedback, ch=1)).pos > 0.5

        await until(ch1_moved, 2.0)
        # Checked after ch1 has moved, so ch0 had as long to drift: it must not have.
        assert (await raw.request(m.GetFeedback, ch=0)).pos == pytest.approx(0.0, abs=1e-6)

    # ----------------------------------------------------------------------
    # Motion
    async def test_configure_enable_and_a_move_reach_the_target(self, link) -> None:
        client, events = link
        await configure(client, 0, stop_mode="decel")
        await client.request(m.SetTelemetry, rate_hz=200, fields=["pos", "vel"])
        await client.request(m.Enable, ch=0)
        start = len(events.telemetry)
        await client.request(m.SetPosition, ch=0, pos=2.0)

        async def arrived() -> bool:
            return abs((await feedback(client, 0)).pos - 2.0) < 1e-3

        await until(arrived, 1.5)
        speeds = [abs(f.d[0][1]) for _, f in events.telemetry[start:]]
        assert max(speeds) == pytest.approx(FAST.vel, rel=0.05)  # cruise speed, and no more
        assert (await feedback(client, 1)).pos == 0.0  # the other channel didn't move

    async def test_vel_max_caps_the_speed_of_one_move(self, link) -> None:
        client, _ = link
        await configure(client, 0)
        await client.request(m.Enable, ch=0)
        t0 = time.monotonic()
        await client.request(m.SetPosition, ch=0, pos=1.0, vel_max=2.0)

        async def arrived() -> bool:
            return (await feedback(client, 0)).pos >= 0.999

        await until(arrived, 2.0)
        assert time.monotonic() - t0 > 0.45  # 1 rad at 2 rad/s; at 8 rad/s it'd take 0.2 s

    async def test_stop_modes_decel_hold_and_disable(self, link) -> None:
        client, _ = link
        for ch in (0, 1):
            await configure(client, ch)
        await client.request(m.Enable)
        await client.request(m.SetVelocity, ch=0, vel=4.0)
        await client.request(m.SetVelocity, ch=1, vel=-4.0)
        await asyncio.sleep(0.15)
        assert (await feedback(client, 0)).vel == pytest.approx(4.0, rel=0.05)

        await client.stop(ch=0, mode="decel")
        await client.stop(ch=1, mode="disable")
        await asyncio.sleep(0.3)
        assert abs((await feedback(client, 0)).vel) < 1e-3
        status = await client.status()
        assert [c.enabled for c in status.channels] == [True, False]  # decel stays enabled
        await nacked("NOT_ENABLED", client.request(m.SetPosition, ch=1, pos=0.0))

        await client.request(m.SetVelocity, ch=0, vel=4.0)
        await asyncio.sleep(0.15)
        await client.stop(ch=0, mode="hold")
        held = (await feedback(client, 0)).pos
        await asyncio.sleep(0.2)
        fb = await feedback(client, 0)
        assert abs(fb.vel) < 1e-2
        assert fb.pos - held < 4.0 * 0.1  # hold doesn't ramp down: it stops at once
        assert (await client.status()).channels[0].enabled

    async def test_ack_false_setpoints_get_no_reply(self, raw: RawHost) -> None:
        await raw.expect_ack(m.Enable, ch=0)
        for ch in (0, 1):  # channel 1 is disabled: refused, silently
            msg = raw.make(m.SetPosition, ch=ch, pos=0.5, ack=False)
            await raw.send(msg)
            await asyncio.sleep(0.15)
            assert raw.replies_to(msg.s) == []

        async def arrived() -> bool:  # the ack: false setpoint was carried out
            return abs((await raw.request(m.GetFeedback, ch=0)).pos - 0.5) < 1e-3

        await until(arrived, 1.0)

    async def test_set_zero_moves_the_reading_not_the_motor(self, link) -> None:
        client, _ = link
        assert not (await client.status()).channels[0].homed
        await client.request(m.SetZero, ch=0, pos=1.25)
        assert (await feedback(client, 0)).pos == pytest.approx(1.25)
        assert (await client.status()).channels[0].homed
        await client.request(m.Enable, ch=0)
        await asyncio.sleep(0.05)
        assert (await feedback(client, 0)).vel == pytest.approx(0.0, abs=1e-6)

    # ----------------------------------------------------------------------
    # NACK codes (§6)
    async def test_bad_lines_are_nacked_or_ignored_as_section_5_says(self, raw: RawHost) -> None:
        await raw.write(frame(b'{"v":0,"s":50,"t":"SET_POSITION","ch":0}'))
        await raw.write(frame(b'{"v":0,"s":51,"t":"MAKE_COFFEE"}'))
        _, invalid = await raw.wait(lambda r: getattr(r, "re", None) == 50)
        _, unknown = await raw.wait(lambda r: getattr(r, "re", None) == 51)
        assert (invalid.code, unknown.code) == ("INVALID", "UNKNOWN_TYPE")
        line = bytearray(encode(m.GetStatus(s=52)))
        line[5] ^= 0x01  # one flipped bit: the CRC catches it
        await raw.write(bytes(line))
        await raw.write(frame(b'{"v":0,"t":"GET_STATUS"}'))  # no "s": nothing to answer
        await raw.write(b"not a protocol line\n")
        await asyncio.sleep(0.15)
        assert raw.replies_to(52) == []
        assert [r.re for _, r in raw.inbox if r.t == "NACK"] == [50, 51]
        assert isinstance(await raw.request(m.GetStatus), m.Status)  # still serving

    async def test_config_limit_and_not_enabled_nacks(self, link) -> None:
        client, _ = link
        # A channel that doesn't exist
        await nacked("CONFIG", client.request(m.SetPosition, ch=2, pos=0.0))
        await nacked("CONFIG", client.request(m.Enable, ch=2))
        await nacked("CONFIG", client.request(m.GetFeedback, ch=2))
        await nacked("CONFIG", configure(client, 2))
        # A driver the channel doesn't have, a rate over max_telemetry_hz
        await nacked("CONFIG", configure(client, 1, motor={"type": "hobby_servo"}))
        await nacked("CONFIG", configure(client, 1, encoder={"type": "resolver"}))
        await nacked("CONFIG", client.request(m.SetTelemetry, rate_hz=501, fields=["pos"]))
        # Motion on a disabled channel
        await nacked("NOT_ENABLED", client.request(m.SetPosition, ch=1, pos=0.0))
        await nacked("NOT_ENABLED", client.request(m.SetVelocity, ch=1, vel=1.0))
        # Limits: the defaults are ±2π rad, 6 rad/s
        await client.request(m.Enable, ch=0)
        await nacked("LIMIT", client.request(m.SetPosition, ch=0, pos=7.0))
        await nacked("LIMIT", client.request(m.SetVelocity, ch=0, vel=-9.0))
        # CONFIGURE_JOINT on an enabled channel
        await nacked("CONFIG", configure(client, 0))
        await client.request(m.Disable, ch=0)
        await configure(client, 0)

    async def test_a_value_at_the_limit_is_accepted_and_just_past_it_refused(self, link) -> None:
        # §6: compared exactly as sent. A float device must not round first:
        # 6.0000001 is the float 6.0, and the float 2π is above the double 2π.
        client, _ = link
        two_pi = 2 * math.pi
        past = math.nextafter(two_pi, math.inf)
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
        await configure(client, 1, tight)
        await client.request(m.Enable, ch=1)
        await nacked("LIMIT", client.request(m.SetPosition, ch=1, pos=0.1000000001))
        await nacked("LIMIT", client.request(m.SetPosition, ch=1, pos=-0.1000000001))
        await nacked("LIMIT", client.request(m.SetVelocity, ch=1, vel=0.3000000001))
        await client.request(m.SetPosition, ch=1, pos=0.1)
        await client.request(m.SetPosition, ch=1, pos=-0.1)
        await client.request(m.SetVelocity, ch=1, vel=0.3)
        await client.request(m.Disable)

    async def test_driving_past_a_limit_faults_with_a_decel_stop_and_latches(self, link) -> None:
        client, events = link
        await configure(client, 0)
        await client.request(m.Enable, ch=0)
        await client.request(m.SetVelocity, ch=0, vel=8.0)
        fault = await events.fault(timeout=2.0)
        assert (fault.ch, fault.code) == (0, "LIMIT")
        await asyncio.sleep(0.35)  # 0.1 s ramp, then the motor's lag settles
        fb = await feedback(client, 0)
        assert abs(fb.vel) < 1e-3
        # It stops past the limit by the decel distance v²/2a plus the motor's lag v·τ.
        assert fb.pos < FAST.max + FAST.vel**2 / (2 * FAST.acc) + FAST.vel * LAG_S + 0.01
        status = await client.status()
        assert (status.channels[0].enabled, status.channels[0].fault) == (True, "LIMIT")
        await nacked("LIMIT", client.request(m.SetVelocity, ch=0, vel=-1.0))
        await client.request(m.ClearFault, ch=0)
        await client.request(m.Enable, ch=0)
        await client.request(m.SetPosition, ch=0, pos=0.0)  # back inside is allowed

    # ----------------------------------------------------------------------
    # Faults, through the stdin hooks
    async def test_a_fault_latches_until_clear_fault_and_enable(
        self, device: DeviceProcess, link
    ) -> None:
        client, events = link
        await client.request(m.Enable)
        assert await device.hook("fault FOLLOWING_ERROR 0") == "ok fault FOLLOWING_ERROR ch 0"
        fault = await events.fault()
        assert (fault.ch, fault.code) == (0, "FOLLOWING_ERROR")
        status = await client.status()
        assert status.state == "fault"
        assert [(c.enabled, c.fault) for c in status.channels] == [
            (False, "FOLLOWING_ERROR"),
            (True, None),
        ]
        await nacked("FOLLOWING_ERROR", client.request(m.SetPosition, ch=0, pos=0.5))
        await nacked("FOLLOWING_ERROR", client.request(m.Enable, ch=0))
        await client.request(m.ClearFault, ch=0)
        await nacked("NOT_ENABLED", client.request(m.SetPosition, ch=0, pos=0.5))
        await client.request(m.Enable, ch=0)
        await client.request(m.SetPosition, ch=0, pos=0.5)
        assert events.faults == [fault]  # FAULT is sent once

    @pytest.mark.parametrize("code", ["ENCODER", "OVERCURRENT", "OVERTEMP", "UNDERVOLTAGE"])
    async def test_driver_faults_disable_the_channel(
        self, device: DeviceProcess, link, code: str
    ) -> None:
        client, events = link
        await client.request(m.Enable)
        assert await device.hook(f"fault {code} 1") == f"ok fault {code} ch 1"
        fault = await events.fault()
        assert (fault.ch, fault.code) == (1, code)
        assert [c.enabled for c in (await client.status()).channels] == [True, False]
        await nacked(code, client.request(m.SetPosition, ch=1, pos=0.5))

    async def test_the_first_fault_code_stays_until_clear_fault(
        self, device: DeviceProcess, link
    ) -> None:
        # §6: a later fault is reported and acts, but the first code stays.
        client, events = link
        await client.request(m.Enable)
        assert await device.hook("fault LIMIT 1") == "ok fault LIMIT ch 1"
        assert await device.hook("fault ENCODER 1") == "ok fault ENCODER ch 1"
        first = await events.fault()
        second = await events.fault(start=1)
        assert [(f.ch, f.code) for f in (first, second)] == [(1, "LIMIT"), (1, "ENCODER")]
        status = await client.status()
        # LIMIT alone decelerates and stays enabled; ENCODER's action still disabled it.
        assert [(c.enabled, c.fault) for c in status.channels] == [(True, None), (False, "LIMIT")]
        await nacked("LIMIT", client.request(m.SetPosition, ch=1, pos=0.5))
        await nacked("LIMIT", client.request(m.SetVelocity, ch=1, vel=1.0))
        await nacked("LIMIT", client.request(m.Enable, ch=1))
        await client.request(m.ClearFault, ch=1)
        assert (await client.status()).channels[1].fault is None
        await client.request(m.Enable, ch=1)
        await client.request(m.SetPosition, ch=1, pos=0.5)
        assert len(events.faults) == 2

    async def test_a_fault_on_every_channel_is_one_fault_message(
        self, device: DeviceProcess, link
    ) -> None:
        client, events = link
        await client.request(m.Enable)
        assert await device.hook("fault overcurrent all") == "ok fault OVERCURRENT all"
        fault = await events.fault()
        assert (fault.ch, fault.code) == (None, "OVERCURRENT")
        status = await client.status()
        assert [(c.enabled, c.fault) for c in status.channels] == [(False, "OVERCURRENT")] * 2
        await asyncio.sleep(0.1)
        assert len(events.faults) == 1

    async def test_a_stalled_motor_raises_a_following_error(
        self, device: DeviceProcess, link
    ) -> None:
        client, events = link
        await client.request(m.Enable, ch=0)
        assert await device.hook("stall 0") == "ok stall ch 0 on"
        await client.request(m.SetPosition, ch=0, pos=2.0)
        fault = await events.fault()
        assert (fault.ch, fault.code) == (0, "FOLLOWING_ERROR")
        assert not (await client.status()).channels[0].enabled
        assert await device.hook("stall 0 off") == "ok stall ch 0 off"

    async def test_estop_disables_everything_until_released_and_cleared(
        self, device: DeviceProcess, link
    ) -> None:
        client, events = link
        await client.request(m.Enable)
        assert await device.hook("estop on") == "ok estop on"
        fault = await events.fault()
        assert (fault.ch, fault.code) == (None, "ESTOP")
        status = await client.status()
        assert status.state == "estop"
        assert not any(c.enabled for c in status.channels)
        await nacked("ESTOP", client.request(m.ClearFault))
        await nacked("ESTOP", client.request(m.Enable))
        assert await device.hook("estop off") == "ok estop off"
        assert (await client.status()).state == "fault"  # released, still latched
        await client.request(m.ClearFault)
        await client.request(m.Enable)
        assert (await client.status()).state == "enabled"

    # ----------------------------------------------------------------------
    # The command line
    async def test_the_stdin_hooks_answer_like_fake_device(self, device: DeviceProcess) -> None:
        expected = [
            ("status", "ok estop=off ch0=disabled ch1=disabled"),
            ("fault ENCODER 1", "ok fault ENCODER ch 1"),
            ("STATUS", "ok estop=off ch0=disabled ch1=disabled,ENCODER"),
            ("fault limit", "ok fault LIMIT ch 0"),
            ("stall 1", "ok stall ch 1 on"),
            ("stall 01 OFF", "ok stall ch 1 off"),
            ("stall 1 maybe", "ok stall ch 1 off"),
            ("estop on", "ok estop on"),
            ("estop off", "ok estop off"),
            ("help", f"ok {COMMANDS_HELP}"),
            ("", None),  # no reply: the next line answers the next command
            (
                "fault ESTOP",
                "error: inject_fault takes one of ('FOLLOWING_ERROR', 'ENCODER', 'LIMIT', "
                "'OVERCURRENT', 'OVERTEMP', 'UNDERVOLTAGE'); use set_estop",
            ),
            ("fault WATCHDOG all", None),  # the same error: not injectable
            ("fault ENCODER 5", "error: no channel 5: this device has 2"),
            ("fault BOGUS x", "error: no channel x: this device has 2"),
            ("stall -1", "error: no channel -1: this device has 2"),
            ("estop maybe", f"error: unknown command 'estop maybe'; {COMMANDS_HELP}"),
            ("  dance  ", f"error: unknown command 'dance'; {COMMANDS_HELP}"),
            ("status now", f"error: unknown command 'status now'; {COMMANDS_HELP}"),
            ("it's", f'error: unknown command "it\'s"; {COMMANDS_HELP}'),
        ]
        for line, reply in expected:
            if line == "":
                assert device.proc.stdin is not None
                device.proc.stdin.write("\n")
                continue
            got = await device.hook(line)
            if reply is None:
                assert got.startswith("error: inject_fault takes one of"), got
            else:
                assert got == reply, line

    async def test_the_program_outlives_stdin_and_stops_on_sigint_and_sigterm(
        self, start_device
    ) -> None:
        device = await start_device()
        assert device.proc.stdin is not None
        device.proc.stdin.close()  # FakeDevice keeps serving without its hooks
        await asyncio.sleep(0.1)
        assert device.proc.poll() is None
        host = RawHost(await SerialTransport.open(device.port))
        try:
            assert isinstance(await host.request(m.Hello, host="t", protocols=[0]), m.HelloAck)
        finally:
            await host.close()
        assert await device.stop(signal.SIGINT) == 130
        other = await start_device()
        assert await other.stop(signal.SIGTERM) == -signal.SIGTERM

    async def test_too_many_channels_are_refused(self, device_command: list[str]) -> None:
        result = await asyncio.to_thread(
            subprocess.run,
            [*device_command, "--pty", "--channels", "8"],
            capture_output=True,
            text=True,
            timeout=20,
        )
        assert result.returncode != 0 and result.stdout == ""
        assert "STATUS or TELEMETRY wouldn't fit one protocol line" in result.stderr

    async def test_the_pty_option_is_required(self, device_command: list[str]) -> None:
        result = await asyncio.to_thread(
            subprocess.run, device_command, capture_output=True, text=True, timeout=20
        )
        assert result.returncode == 2 and "--pty" in result.stderr

    # ----------------------------------------------------------------------
    # The backend, as the UI uses it
    async def test_the_backend_connects_through_the_device_manager(
        self, device: DeviceProcess, identity: dict[str, str]
    ) -> None:
        manager = DeviceManager(status_period=0.05)
        events: list[Any] = []
        manager.attach("A", events.append)
        try:
            dev = await manager.connect("A", ConnectSpec("serial", port=device.port))
            (connected,) = [e for e in events if isinstance(e, DeviceChanged)]
            assert connected.status == "connected"
            assert connected.transport == {"kind": "serial", "port": device.port, "baud": 921_600}
            assert connected.info is not None and connected.capabilities is not None
            assert {k: connected.info[k] for k in identity} == identity
            assert (connected.info["protocol"], connected.info["channels"]) == (0, 2)
            assert [c["ch"] for c in connected.capabilities["channels"]] == [0, 1]
            assert connected.capabilities["watchdog_ms"] == 250
            assert connected.telemetry == tuple(TELEMETRY_FIELDS)
            assert connected.faults == {}

            await until(lambda: sum(isinstance(e, TelemetryFrame) for e in events) >= 5, 1.0)
            assert [await device.ok("fault OVERTEMP 1")] == ["ok fault OVERTEMP ch 1"]

            await until(lambda: any(isinstance(e, FaultRaised) for e in events), 1.0)
            (raised,) = [e for e in events if isinstance(e, FaultRaised)]
            assert (raised.channel, raised.code) == (1, "OVERTEMP")
            await manager.clear_fault("A", dev.id, 1)
            assert manager.device(dev.id).faults == {}
            await manager.disconnect("A", dev.id)
            assert manager.devices == {}
        finally:
            await manager.shutdown()
