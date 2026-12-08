"""The host side of a conformance check: a raw protocol host, client events, helpers.

``RawHost`` writes protocol lines itself and keeps everything the device sent,
for the checks where ``DeviceClient`` would hide what the device does (bad
lines, several messages in one write, silence). ``Events`` collects what a
``DeviceClient``'s callbacks saw. Moved from ``backend/tests/device_conformance.py``
(Phase 2-3) so the conformance tool can run the same checks on any device.
"""

from __future__ import annotations

import asyncio
import contextlib
import inspect
import time
from collections.abc import Awaitable, Callable
from typing import Any

from robotic_simulator.hardware.devices.client import DeviceClient, Nacked
from robotic_simulator.hardware.protocol import messages as m
from robotic_simulator.hardware.protocol.bin1 import SwitchingDecoder, encode_as
from robotic_simulator.hardware.protocol.json0 import Event, Received
from robotic_simulator.hardware.transports import Transport, TransportClosed

FAST = m.JointLimits(min=-3.0, max=3.0, vel=8.0, acc=80.0)
"""Fast motors keep the checks short: 1 rad takes about 0.3 s."""
LAG_S = 0.02
"""FakeDevice's and native_device's motor follow their trajectory with this
first-order lag (s); a real motor's lag is in the same range or less."""
TELEMETRY_FIELDS = ["pos", "vel", "cur", "err", "out"]


class RawHost:
    """Protocol lines in and out, no ``DeviceClient`` behaviour in between.

    It starts in v0. ``use_encoding("bin1")`` and ``use_encoding("json0")``
    switch it as ``SET_ENCODING`` does (ADR-0020: the ACK comes in the old
    encoding, then both sides use the new one); after a ``FAULT WATCHDOG``
    received in bin1 it is back in v0, like the device. ``encode`` and
    ``send`` use the encoding in use.
    """

    def __init__(self, transport: Transport, watchdog_ms: int = 250) -> None:
        self.transport = transport
        self.watchdog_ms = watchdog_ms
        self.decoder = SwitchingDecoder("device")
        self.encoding = "json0"
        """The encoding this host writes."""
        self._prefix = b""
        self._switch_on_ack: tuple[int, str] | None = None
        """The SET_ENCODING waiting for its ACK: its ``s`` and the encoding it asks for."""
        self.seq = m.SequenceCounter(1)
        self.inbox: list[tuple[float, m.Message]] = []
        self.write_started = 0.0
        self.last_write = 0.0
        self._changed = asyncio.Event()
        self._task = asyncio.create_task(self._read())
        self._heartbeat: asyncio.Task[None] | None = None

    def start_heartbeat(self, period: float | None = None) -> None:
        """Send HEARTBEAT every ``period`` (``watchdog_ms / 3``), as a client does when idle."""
        every = self.watchdog_ms / 3000 if period is None else period

        async def beat() -> None:
            with contextlib.suppress(TransportClosed):
                while True:
                    await self.send(self.make(m.Heartbeat))
                    await asyncio.sleep(every)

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
                data = await self.transport.read()
                for event in self.decoder.feed(data, after=self._switch_after):
                    if isinstance(event, Received):
                        self.inbox.append((time.monotonic(), event.message))
                        self._changed.set()

    def _switch_after(self, event: Event) -> str | None:
        if not isinstance(event, Received):
            return None
        msg = event.message
        if (
            isinstance(msg, m.Ack)
            and self._switch_on_ack is not None
            and msg.re == self._switch_on_ack[0]
        ):
            encoding = self._switch_on_ack[1]
            self._switch_on_ack = None
            # The first write in the new encoding starts with its delimiter, so the
            # device's buffer starts clean.
            self.encoding, self._prefix = encoding, b"\x00" if encoding == "bin1" else b"\n"
            return encoding
        if isinstance(msg, m.Fault) and msg.code == "WATCHDOG" and self.decoder.encoding == "bin1":
            self.encoding, self._prefix = "json0", b"\n"  # the device went back to v0
            return "json0"
        return None

    async def use_encoding(self, encoding: str) -> None:
        """``SET_ENCODING``: the device must ACK it; from then on both sides use ``encoding``."""
        msg = self.make(m.SetEncoding, encoding=encoding)
        if encoding != self.encoding:
            self._switch_on_ack = (msg.s, encoding)
        start = len(self.inbox)
        await self.send(msg)
        _, reply = await self.wait(lambda r: getattr(r, "re", None) == msg.s, 1.0, start)
        assert isinstance(reply, m.Ack), f"SET_ENCODING {encoding} answered {reply!r}"
        assert self.encoding == encoding, f"still {self.encoding} after the ACK"

    def make(self, cls: type[m.Message], **fields: object) -> m.Message:
        return cls(s=self.seq.next(), **fields)

    def encode(self, msg: m.Message) -> bytes:
        """``msg`` in the encoding in use."""
        return encode_as(self.encoding, msg)

    async def write(self, data: bytes) -> None:
        # Both ends of the write: the device can't have seen the bytes before it started
        # (lower bounds on timing are measured from here) and has them once it returned
        # (upper bounds). Under load the two can be several ms apart.
        if self._prefix:  # the first write after a switch: the device's buffer starts clean
            data, self._prefix = self._prefix + data, b""
        self.write_started = time.monotonic()
        await self.transport.write(data)
        self.last_write = time.monotonic()

    async def send(self, *messages: m.Message) -> None:
        """All in one write, so the device decodes them in one go."""
        await self.write(b"".join(self.encode(msg) for msg in messages))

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
    """Await ``request`` and check the device refused it with ``NACK code``."""
    try:
        reply = await request
    except Nacked as err:
        assert err.code == code, f"NACK {err.code}, expected NACK {code}"
        return err
    raise AssertionError(f"accepted ({reply!r}), expected NACK {code}")


def approx(value: float, expected: float, rel: float = 1e-6, abs_: float = 1e-12) -> bool:
    """``value`` within ``rel`` (relative) or ``abs_`` of ``expected``."""
    return abs(value - expected) <= max(rel * abs(expected), abs_)


__all__ = [
    "FAST",
    "LAG_S",
    "TELEMETRY_FIELDS",
    "Events",
    "RawHost",
    "approx",
    "feedback",
    "nacked",
    "until",
]
