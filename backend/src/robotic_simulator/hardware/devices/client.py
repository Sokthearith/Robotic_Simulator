"""DeviceClient: the host side of the device protocol (v0, and binary v1).

It sits on one ``Transport`` (serial, loopback, …) and implements the
behaviour of docs/DEVICE_PROTOCOL.md for one board:

- **Handshake** (``connect``): ``HELLO`` → ``HELLO_ACK``, then
  ``GET_CAPABILITIES`` → ``CAPABILITIES``. A reply in several parts
  (``more: true`` on all but the last, ADR-0009) is merged into one by
  ``CapabilitiesCollector``, and each part restarts the ACK timeout. A lost
  part is filled in by the retry's answer. A board that speaks another
  protocol version fails the handshake with ``ProtocolMismatch`` and the
  link is closed (§5 "Version mismatch").
- **Encoding** (ADR-0020, DEVICE_PROTOCOL.md §8): every link starts in v0's
  JSON lines. When ``HELLO_ACK`` lists ``bin1`` and ``bin1`` isn't turned off
  (``bin1=False``, or the environment variable ``ROBOTIC_SIMULATOR_BIN1=0``:
  a debugging setting), ``negotiate_encoding`` sends ``SET_ENCODING bin1``.
  It is separate from ``connect`` so the caller can make the device safe
  first, in v0: the device manager sends its ``STOP`` (SAFETY.md rules 1
  and 5), reads the status and starts telemetry, and only then negotiates,
  so the ``STOP`` never waits behind a ``SET_ENCODING`` that may time out.
  On its ``ACK`` (sent in v0) both sides switch; a ``NACK`` keeps v0.
  With no answer the client stays on v0 too, but first waits out the
  device's watchdog in silence (a device that switched and whose ACK was
  lost goes back to v0 by itself) and says ``HELLO`` again: a new session,
  which the caller sets up again (``HELLO`` turns telemetry off). A ``FAULT WATCHDOG`` received in
  bin1 means the device went back to v0: so does the client, for the rest of
  the link. ``encoding`` tells which is in use; at debug level the log shows
  every message decoded, the same in either encoding.
- **Requests** (``request``): every message gets the next sequence number
  and waits for the reply with ``re`` equal to it. With no reply within
  ``ack_timeout`` (100 ms over serial), idempotent messages are sent again,
  at most ``retries`` (2) times; other messages are never repeated (§5).
  ``NACK`` raises ``Nacked``.
- **STOP first**: everything goes out through one writer, and ``STOP`` is
  put at the front of its queue. Motion lines (``SET_POSITION``,
  ``SET_VELOCITY``, ``ENABLE``) for the stopped channels that are still
  queued are dropped, so they can't restart the motion after the STOP (§5);
  their requests fail with ``MotionStopped``. A motion request already sent
  is not sent again after a STOP.
- **Heartbeat**: when nothing else was sent for ``watchdog_ms / 3``, a
  ``HEARTBEAT`` goes out, so the device watchdog never fires while the
  client runs.
- **Events**: telemetry, faults and debug lines go to callbacks.
- **Link health**: ``link`` is ``"ok"``, ``"degraded"`` (a reply was late or
  missing, or a corrupt line arrived, in the last ``degraded_hold`` seconds)
  or ``"lost"`` (the transport closed, or ``lost_after`` requests in a row
  got no reply). When nothing has been received for ``probe_interval``, a
  ``GET_STATUS`` probe checks the link. ``rtt_ms`` is the smoothed round
  trip time of answered requests.

The client never decides whether motion is safe; that is the session's job
(docs/SAFETY.md). It only moves messages reliably.
"""

from __future__ import annotations

import asyncio
import contextlib
import logging
import os
import time
from collections import Counter, deque
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any, Literal, TypeVar

from robotic_simulator.hardware.protocol import (
    IDEMPOTENT_TYPES,
    PROTOCOL_VERSION,
    CapabilitiesCollector,
    DebugLine,
    Dropped,
    Message,
    Received,
    SequenceCounter,
)
from robotic_simulator.hardware.protocol.bin1 import SwitchingDecoder, encode_as
from robotic_simulator.hardware.protocol.json0 import Event, FrameTooLong
from robotic_simulator.hardware.protocol.messages import (
    Ack,
    Capabilities,
    ConfigureJoint,
    Fault,
    Feedback,
    Gains,
    GetCapabilities,
    GetGains,
    GetStatus,
    Heartbeat,
    Hello,
    HelloAck,
    Nack,
    SetEncoding,
    SetGains,
    Status,
    Stop,
    StopMode,
    Telemetry,
    TestMove,
    TestMoveDone,
)
from robotic_simulator.hardware.transports.base import Transport, TransportError

log = logging.getLogger(__name__)

LinkState = Literal["ok", "degraded", "lost"]
M = TypeVar("M", bound=Message)

HOST_NAME = "robotic_simulator"
BIN1_ENV = "ROBOTIC_SIMULATOR_BIN1"
"""Set to ``0`` to keep every device link in v0's JSON lines (a debugging setting)."""
TEST_MOVE_MARGIN_S = 0.5
"""``test_move`` waits this long past ``timeout_ms`` for ``TEST_MOVE_DONE``."""
WATCHDOG_MARGIN = 1.5
"""After an unanswered ``SET_ENCODING``, stay silent this many watchdog periods."""


def bin1_default() -> bool:
    """Whether a client uses ``bin1`` when the device offers it: yes, unless
    ``ROBOTIC_SIMULATOR_BIN1`` is ``0``, ``no``, ``off`` or ``false``."""
    return os.environ.get(BIN1_ENV, "1").strip().lower() not in ("0", "no", "off", "false")


class DeviceError(Exception):
    """Something went wrong talking to the device. The message is meant for the user."""


class ProtocolMismatch(DeviceError):
    """The device speaks another protocol version."""


class RequestTimeout(DeviceError):
    """No reply, after every allowed try."""


class ClientClosed(DeviceError):
    """The client or its link closed while waiting."""


class MotionStopped(DeviceError):
    """A ``STOP`` was sent before this motion request could go out (or be retried)."""


class Nacked(DeviceError):
    """The device refused a request (``NACK``)."""

    def __init__(self, request: str, nack: Nack) -> None:
        detail = f": {nack.msg}" if nack.msg else ""
        super().__init__(f"the device refused {request} ({nack.code}){detail}")
        self.code = nack.code
        self.nack = nack


@dataclass(frozen=True)
class DeviceInfo:
    """What the handshake learned."""

    hello: HelloAck
    capabilities: Capabilities


_MOTION_TYPES = frozenset({"SET_POSITION", "SET_VELOCITY", "ENABLE", "TEST_MOVE"})
"""Messages a ``STOP`` cancels when they haven't gone out yet (§5 "STOP priority")."""


def _stopped_by(stop: Stop, t: str, ch: int | None) -> bool:
    """Whether ``stop`` cancels a motion message ``t`` for channel ``ch`` (None: every channel)."""
    return t in _MOTION_TYPES and (stop.ch is None or ch is None or ch == stop.ch)


@dataclass(frozen=True)
class _Outgoing:
    """A message in the write queue, with what a ``STOP`` needs to know about it."""

    message: Message
    line: bytes
    """``message`` encoded in ``encoding`` when it was queued (the writer encodes it
    again if the link has switched since)."""
    encoding: str
    t: str
    s: int
    ch: int | None


@dataclass
class _Pending:
    t: str
    future: asyncio.Future[Message]
    ch: int | None = None
    stopped: bool = False
    """A ``STOP`` for this channel went out after this (motion) request: don't resend it."""
    collector: CapabilitiesCollector | None = None
    """Merges a ``CAPABILITIES`` reply sent in parts (ADR-0009)."""
    last_part: float = float("-inf")
    """When the latest part arrived: each part restarts the ACK timeout (§5)."""


class DeviceClient:
    def __init__(
        self,
        transport: Transport,
        *,
        host: str = HOST_NAME,
        ack_timeout: float = 0.1,
        retries: int = 2,
        probe_interval: float | None = 1.0,
        degraded_hold: float = 2.0,
        lost_after: int = 3,
        rtt_smoothing: float = 0.2,
        on_telemetry: Callable[[Telemetry], None] | None = None,
        on_fault: Callable[[Fault], None] | None = None,
        on_feedback: Callable[[Feedback], None] | None = None,
        on_test_move_done: Callable[[TestMoveDone], None] | None = None,
        on_debug: Callable[[str], None] | None = None,
        on_link: Callable[[LinkState, float | None], None] | None = None,
        bin1: bool | None = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        """``bin1``: switch to binary v1 when the device offers it (None: yes,
        unless ``ROBOTIC_SIMULATOR_BIN1=0``)."""
        if ack_timeout <= 0:
            raise ValueError("ack_timeout must be positive")
        if retries < 0:
            raise ValueError("retries must be 0 or more")
        self.transport = transport
        self.host = host
        self.ack_timeout = ack_timeout
        self.retries = retries
        self.probe_interval = probe_interval
        self.degraded_hold = degraded_hold
        self.lost_after = lost_after
        self.rtt_smoothing = rtt_smoothing
        self.on_telemetry = on_telemetry
        self.on_fault = on_fault
        self.on_feedback = on_feedback
        self.on_test_move_done = on_test_move_done
        self.on_debug = on_debug
        self.on_link = on_link
        self.bin1 = bin1_default() if bin1 is None else bin1
        self._clock = clock

        self.info: DeviceInfo | None = None
        self.stats: Counter[str] = Counter()
        self.gains: dict[int, dict[str, float]] = {}
        """Each channel's controller gains as far as this client knows them: what it
        sent and the device acknowledged (``CONFIGURE_JOINT`` ``pid``, ``SET_GAINS``).
        Protocol v0 can't read a device's own defaults, so a gain never sent is
        missing. ``i_max`` omitted from a ``pid`` is no bound: ``inf``."""
        """Counts: ``sent``, ``received``, ``retries``, ``timeouts``, ``unmatched``,
        ``dropped_<reason>``, ``dropped_by_stop`` (queued motion lines a STOP cancelled)."""
        self.rtt_ms: float | None = None
        self._link: LinkState = "lost"
        self._seq = SequenceCounter()
        self._decoder = SwitchingDecoder("device")
        self._tx_encoding = "json0"
        self._tx_prefix = b""
        """Written before the next message: ``0x00`` after switching to bin1 and
        ``\\n`` after going back to v0, so the device's buffer starts clean."""
        self._switch_on_ack: int | None = None
        """The ``s`` of a ``SET_ENCODING`` waiting for its ACK."""
        self._quiet = False
        """No heartbeats or probes: waiting for the device's watchdog (a lost
        ``SET_ENCODING`` ACK)."""
        self._pending: dict[int, _Pending] = {}
        self._outbox: deque[_Outgoing] = deque()
        self._outbox_ready = asyncio.Event()
        self._tasks: list[asyncio.Task[None]] = []
        self._closed = False
        self._connecting = False
        self._heartbeat_period: float | None = None
        self._last_tx = self._last_rx = clock()
        self._trouble_until = float("-inf")
        self._failures = 0
        self._probing = False
        self._device_channels: int | None = None
        """The channel count from ``HELLO_ACK``: a ``CAPABILITIES`` reply is complete with all."""
        self._background: set[asyncio.Task[None]] = set()
        self._test_moves: dict[int, asyncio.Future[TestMoveDone]] = {}
        """``test_move`` calls waiting for their ``TEST_MOVE_DONE``, by channel."""

    # -- state ----------------------------------------------------------------
    @property
    def link(self) -> LinkState:
        return self._link

    @property
    def heartbeat_period(self) -> float | None:
        """Seconds between heartbeats when idle: ``watchdog_ms / 3``, known after ``connect``."""
        return self._heartbeat_period

    @property
    def closed(self) -> bool:
        return self._closed

    @property
    def encoding(self) -> str:
        """The encoding in use: ``json0`` (v0 JSON lines) or ``bin1`` (binary v1)."""
        return self._tx_encoding

    # -- lifecycle ------------------------------------------------------------
    async def connect(self) -> DeviceInfo:
        """Handshake (``HELLO``, ``GET_CAPABILITIES``), in v0. On any failure the
        link is closed and the error raised. Switching to bin1 is a separate
        step, ``negotiate_encoding``."""
        if self._tasks:
            raise DeviceError("already connected")
        self._tasks = [
            asyncio.create_task(self._read_loop(), name="device-reader"),
            asyncio.create_task(self._write_loop(), name="device-writer"),
        ]
        self._connecting = True
        try:
            try:
                hello = await self.request(Hello, host=self.host, protocols=[PROTOCOL_VERSION])
            except Nacked as exc:
                if exc.code == "UNSUPPORTED_VERSION":
                    raise ProtocolMismatch(
                        f"the device doesn't speak protocol {PROTOCOL_VERSION}: {exc}"
                    ) from exc
                raise
            if hello.protocol != PROTOCOL_VERSION:
                raise ProtocolMismatch(
                    f"the device speaks protocol {hello.protocol}; this program speaks "
                    f"{PROTOCOL_VERSION}. Update the firmware or the program so they match."
                )
            self._device_channels = hello.channels
            caps = await self.request(GetCapabilities)
        except BaseException:
            await self.close()
            raise
        finally:
            self._connecting = False
        self.info = DeviceInfo(hello, caps)
        self._heartbeat_period = caps.watchdog_ms / 3000
        self._set_link("ok")
        self._tasks.append(asyncio.create_task(self._keepalive_loop(), name="device-keepalive"))
        return self.info

    async def negotiate_encoding(self) -> bool:
        """``SET_ENCODING bin1`` (ADR-0020, DEVICE_PROTOCOL.md §8), when the device
        offers it and ``bin1`` isn't turned off. Call it after ``connect`` and after
        making the device safe, with no request in flight. ``encoding`` tells the
        outcome. Returns ``True`` when the ACK was lost and the client had to start
        a new session (a new ``HELLO``, after the device's watchdog): set the device
        up again (``STOP``, telemetry). Raises ``DeviceError`` if the link fails."""
        if self.info is None:
            raise DeviceError("not connected")
        if not self.bin1 or "bin1" not in self.info.hello.encodings:
            return False
        if self._tx_encoding == "bin1":
            return False
        caps = self.info.capabilities
        message = SetEncoding(s=self._seq.next(), encoding="bin1")
        self._switch_on_ack = message.s
        try:
            await self._exchange(message)
        except Nacked as exc:
            log.info("the device refused binary protocol v1; staying on json0: %s", exc)
            return False
        except RequestTimeout:
            # The ACK may be lost with the device already in bin1: it goes back to v0
            # when its watchdog fires. Wait for that, then start a new v0 session.
            wait = WATCHDOG_MARGIN * caps.watchdog_ms / 1000
            log.warning(
                "no answer to SET_ENCODING: staying on json0, starting a new session in %.0f ms",
                wait * 1000,
            )
            self._switch_on_ack = None
            self._quiet = True
            try:
                await asyncio.sleep(wait)
            finally:
                self._quiet = False
            self._tx_prefix = b"\n"
            hello = await self.request(Hello, host=self.host, protocols=[PROTOCOL_VERSION])
            self.info = DeviceInfo(hello, caps)
            return True
        finally:
            self._switch_on_ack = None
        log.info("device link switched to binary protocol v1 (bin1)")
        return False

    async def close(self) -> None:
        """Close the link. Waiting requests fail with ``ClientClosed``. Idempotent.

        The client doesn't send ``STOP`` here: the device manager does that
        first, and the device watchdog covers a link that dies (SAFETY.md).
        """
        if self._closed:
            return
        self._closed = True
        self._fail_pending(ClientClosed("the device link was closed"))
        current = asyncio.current_task()
        for task in (*self._tasks, *self._background):
            if task is not current:
                task.cancel()
        for task in self._tasks:
            if task is not current:
                with contextlib.suppress(asyncio.CancelledError, Exception):
                    await task
        with contextlib.suppress(TransportError):
            await self.transport.close()
        self._set_link("lost")

    async def __aenter__(self) -> DeviceClient:
        await self.connect()
        return self

    async def __aexit__(self, *exc: object) -> None:
        await self.close()

    # -- sending --------------------------------------------------------------
    async def request(self, cls: type[M], /, **fields: Any) -> Any:
        """Send ``cls(**fields)`` and wait for its reply (``ACK``, ``STATUS``, …).

        Raises ``Nacked``, ``RequestTimeout`` or ``ClientClosed``.
        """
        return await self._exchange(cls(s=self._seq.next(), **fields))

    def send(self, cls: type[M], /, **fields: Any) -> M:
        """Send ``cls(**fields)`` with no wait for a reply (``HEARTBEAT``, streamed setpoints)."""
        message = cls(s=self._seq.next(), **fields)
        self._enqueue(message, encode_as(self._tx_encoding, message))
        return message

    async def stop(self, ch: int | None = None, mode: StopMode = "decel") -> None:
        """``STOP``, ahead of everything queued. Retried like any idempotent request."""
        await self.request(Stop, ch=ch, mode=mode)

    async def status(self) -> Status:
        return await self.request(GetStatus)

    async def get_gains(self, ch: int) -> dict[str, float]:
        """``GET_GAINS`` (Phase 7, ADR-0027; the device lists ``get_gains``): the
        gains the channel runs with now. They replace ``gains[ch]``; an ``i_max``
        the device leaves out (no bound) is ``inf`` there."""
        reply: Gains = await self.request(GetGains, ch=ch)
        gains = dict(reply.gains)
        if "i_max" not in gains and "i_max" in self._gain_names(ch):
            gains["i_max"] = float("inf")
        self.gains[ch] = gains
        return dict(reply.gains)

    async def test_move(self, ch: int, travel: float, duty: float, timeout_ms: int) -> TestMoveDone:
        """``TEST_MOVE`` (Phase 7, ADR-0029; the device lists ``test_move``) on a
        disabled channel, and wait for its ``TEST_MOVE_DONE``.

        Raises ``Nacked`` when the device refuses it (``LIMIT``: over the
        channel's ``test_move_max``; ``NO_MOTOR``, ``NOT_SUPPORTED``, ``CONFIG``,
        a fault code). Never retried. If the end isn't heard within
        ``timeout_ms`` + ``TEST_MOVE_MARGIN_S``, the channel is stopped
        (``STOP disable``) and ``RequestTimeout`` raised.
        """
        if ch in self._test_moves:
            raise DeviceError(f"a test move on channel {ch} is already waiting")
        future: asyncio.Future[TestMoveDone] = asyncio.get_running_loop().create_future()
        self._test_moves[ch] = future  # before sending: the end can follow the ACK at once
        try:
            await self.request(TestMove, ch=ch, travel=travel, duty=duty, timeout_ms=timeout_ms)
            try:
                return await asyncio.wait_for(
                    asyncio.shield(future), timeout_ms / 1000 + TEST_MOVE_MARGIN_S
                )
            except TimeoutError:
                with contextlib.suppress(DeviceError):
                    await self.stop(ch, "disable")
                raise RequestTimeout(
                    f"no TEST_MOVE_DONE from channel {ch}: it was stopped"
                ) from None
        finally:
            if self._test_moves.get(ch) is future:
                del self._test_moves[ch]
            if not future.done():
                future.cancel()
            elif not future.cancelled():
                future.exception()  # seen: no "never retrieved" warning

    def _gain_names(self, ch: int) -> list[str]:
        if self.info is None:
            return []
        for row in self.info.capabilities.channels:
            if row.ch == ch:
                return list(row.gains or [])
        return []

    async def _exchange(self, message: Message) -> Message:
        if self._closed:
            raise ClientClosed("the device link is closed")
        loop = asyncio.get_running_loop()
        future: asyncio.Future[Message] = loop.create_future()
        pending = _Pending(message.t, future, ch=getattr(message, "ch", None))
        if isinstance(message, GetCapabilities):
            pending.collector = CapabilitiesCollector(message.s, channels=self._device_channels)
        line = encode_as(self._tx_encoding, message)  # raises before anything is sent
        self._pending[message.s] = pending
        tries = 1 + (self.retries if message.t in IDEMPOTENT_TYPES else 0)
        try:
            for attempt in range(tries):
                if attempt:
                    if pending.stopped:
                        raise MotionStopped(
                            f"{message.t} got no reply and wasn't sent again: "
                            "a STOP was sent after it"
                        )
                    self.stats["retries"] += 1
                sent_at = self._clock()
                self._enqueue(message, line)
                reply = await self._await_reply(future, pending, sent_at)
                if reply is None:
                    self.stats["timeouts"] += 1
                    self._trouble()
                    continue
                self._answered(self._clock() - sent_at, retried=attempt > 0)
                if isinstance(reply, Nack):
                    raise Nacked(message.t, reply)
                self._remember_gains(message)
                return reply
            self._forget_gains(message)
            self._failures += 1
            self._update_link()
            raise RequestTimeout(
                f"the device didn't answer {message.t} (tried {tries} "
                f"time{'s' if tries > 1 else ''}, {self.ack_timeout * 1000:.0f} ms each)"
            )
        finally:
            self._pending.pop(message.s, None)
            if not future.done():
                future.cancel()

    def _remember_gains(self, message: Message) -> None:
        """The device acknowledged gains: keep them (``gains``)."""
        if isinstance(message, ConfigureJoint) and message.pid is not None:
            p = message.pid
            i_max = float("inf") if p.i_max is None else p.i_max
            self.gains[message.ch] = {"kp": p.kp, "ki": p.ki, "kd": p.kd, "i_max": i_max}
        elif isinstance(message, SetGains):
            self.gains.setdefault(message.ch, {}).update(message.gains)

    def _forget_gains(self, message: Message) -> None:
        """No answer: the device may or may not use the gains sent. Unknown again."""
        if isinstance(message, SetGains) and message.ch in self.gains:
            for name in message.gains:
                self.gains[message.ch].pop(name, None)
        elif isinstance(message, ConfigureJoint) and message.pid is not None:
            self.gains.pop(message.ch, None)

    async def _await_reply(
        self, future: asyncio.Future[Message], pending: _Pending, sent_at: float
    ) -> Message | None:
        """The reply, or None after ``ack_timeout`` with nothing new.

        A reply in parts (ADR-0009) restarts the timeout with each part, so a
        long reply over a slow link isn't cut off while it is still arriving.
        """
        start = sent_at
        while True:
            remaining = start + self.ack_timeout - self._clock()
            try:
                return await asyncio.wait_for(asyncio.shield(future), max(remaining, 0.0))
            except TimeoutError:
                if pending.last_part <= start:
                    return None
                start = pending.last_part

    def _enqueue(self, message: Message, line: bytes) -> None:
        """Queue ``line`` (``message`` encoded). ``STOP`` goes first and cancels queued motion."""
        if self._closed:
            raise ClientClosed("the device link is closed")
        item = _Outgoing(
            message, line, self._tx_encoding, message.t, message.s, getattr(message, "ch", None)
        )
        if isinstance(message, Stop):
            self._cancel_motion(message)
            self._outbox.appendleft(item)
        else:
            self._outbox.append(item)
        self._outbox_ready.set()

    def _cancel_motion(self, stop: Stop) -> None:
        """Drop queued motion lines for the channels ``stop`` stops; fail their requests.

        The device discards motion queued before a ``STOP`` (§5); a line still
        in this queue would reach it after the STOP and restart the motion.
        Motion requests already sent are marked so they aren't retried.
        """
        kept: deque[_Outgoing] = deque()
        dropped: set[int] = set()
        for item in self._outbox:
            if _stopped_by(stop, item.t, item.ch):
                dropped.add(item.s)
                self.stats["dropped_by_stop"] += 1
            else:
                kept.append(item)
        self._outbox.clear()
        self._outbox.extend(kept)
        where = "every channel" if stop.ch is None else f"channel {stop.ch}"
        for s, pending in self._pending.items():
            if not _stopped_by(stop, pending.t, pending.ch):
                continue
            pending.stopped = True
            if s in dropped and not pending.future.done():
                pending.future.set_exception(
                    MotionStopped(f"{pending.t} was not sent: a STOP for {where} went first")
                )

    # -- tasks ----------------------------------------------------------------
    async def _write_loop(self) -> None:
        try:
            while True:
                await self._outbox_ready.wait()
                self._outbox_ready.clear()
                while self._outbox:
                    item = self._outbox.popleft()
                    data = self._line_for(item)
                    if data is None:
                        continue
                    if self._tx_prefix:
                        data, self._tx_prefix = self._tx_prefix + data, b""
                    await self.transport.write(data)
                    self._last_tx = self._clock()
                    self.stats["sent"] += 1
                    if log.isEnabledFor(logging.DEBUG):
                        log.debug("-> %s %s", self._tx_encoding, _shown(item.message))
        except TransportError as exc:
            await self._link_died(exc)

    def _line_for(self, item: _Outgoing) -> bytes | None:
        """``item`` in the encoding in use; None (and its request failed) if it can't be."""
        if item.encoding == self._tx_encoding:
            return item.line
        try:
            return encode_as(self._tx_encoding, item.message)
        except (FrameTooLong, ValueError) as exc:
            pending = self._pending.get(item.s)
            if pending is not None and not pending.future.done():
                pending.future.set_exception(
                    DeviceError(f"{item.t} can't be sent in {self._tx_encoding}: {exc}")
                )
            return None

    async def _read_loop(self) -> None:
        try:
            while True:
                data = await self.transport.read()
                self._last_rx = self._clock()
                for event in self._decoder.feed(data, after=self._switch_after):
                    self._handle(event)
        except TransportError as exc:
            await self._link_died(exc)

    async def _keepalive_loop(self) -> None:
        period = self._heartbeat_period
        assert period is not None
        while True:
            now = self._clock()
            if self._quiet:
                await asyncio.sleep(period)
                continue
            if now - self._last_tx >= period:
                self.send(Heartbeat)
                self._last_tx = now  # don't send another before the writer runs
            probe = self.probe_interval
            if probe is not None and not self._probing and now - self._last_rx >= probe:
                self._probing = True
                probe_task = asyncio.create_task(self._probe(), name="device-probe")
                self._background.add(probe_task)
                probe_task.add_done_callback(self._background.discard)
            self._update_link()
            wake = self._last_tx + period
            if probe is not None and not self._probing:
                wake = min(wake, self._last_rx + probe)
            await asyncio.sleep(max(0.0, min(wake - self._clock(), period)))

    async def _probe(self) -> None:
        try:
            await self.request(GetStatus)
        except DeviceError:
            pass
        finally:
            self._probing = False

    async def _link_died(self, exc: Exception) -> None:
        if self._closed:
            return
        log.info("device link closed: %s", exc)
        await self.close()

    # -- receiving ------------------------------------------------------------
    def _switch_after(self, event: Event) -> str | None:
        """The decoder asks after each event: does the link change encoding here?"""
        if not isinstance(event, Received):
            return None
        message = event.message
        if (
            self._switch_on_ack is not None
            and isinstance(message, Ack)
            and message.re == self._switch_on_ack
        ):
            self._tx_encoding, self._tx_prefix = "bin1", b"\x00"
            return "bin1"
        if (
            isinstance(message, Fault)
            and message.code == "WATCHDOG"
            and self._decoder.encoding == "bin1"
        ):
            log.warning("the device's watchdog fired: it went back to json0, and so does the link")
            self._tx_encoding, self._tx_prefix = "json0", b"\n"
            return "json0"
        return None

    def _handle(self, event: object) -> None:
        if isinstance(event, Received):
            self.stats["received"] += 1
            if log.isEnabledFor(logging.DEBUG):
                log.debug("<- %s %s", self._decoder.encoding, _shown(event.message))
            self._dispatch(event.message)
        elif isinstance(event, DebugLine):
            log.debug("device: %s", event.text)
            self._call(self.on_debug, event.text)
        elif isinstance(event, Dropped):
            self.stats[f"dropped_{event.reason}"] += 1
            log.warning("dropped a message from the device (%s): %s", event.reason, event.detail)
            if event.reason == "version" and self._connecting:
                self._fail_pending(
                    ProtocolMismatch(
                        f"the device answered in another protocol version ({event.detail}); "
                        f"this program speaks {PROTOCOL_VERSION}"
                    )
                )
            else:
                self._trouble()

    def _dispatch(self, message: Message) -> None:
        re = getattr(message, "re", None)
        if re is not None:
            pending = self._pending.get(re)
            if pending is not None and not pending.future.done():
                if pending.collector is not None and isinstance(message, Capabilities):
                    self._collect(pending, pending.collector, message)
                else:
                    pending.future.set_result(message)
                return
            if not isinstance(message, Feedback):
                self.stats["unmatched"] += 1
                return
        if isinstance(message, Telemetry):
            self._call(self.on_telemetry, message)
        elif isinstance(message, Fault):
            log.warning("device fault %s: %s", message.code, message.msg)
            self._call(self.on_fault, message)
        elif isinstance(message, Feedback):
            self._call(self.on_feedback, message)
        elif isinstance(message, TestMoveDone):
            waiter = self._test_moves.get(message.ch)
            if waiter is not None and not waiter.done():
                waiter.set_result(message)
            self._call(self.on_test_move_done, message)
        else:
            self.stats["unmatched"] += 1

    def _collect(
        self, pending: _Pending, collector: CapabilitiesCollector, part: Capabilities
    ) -> None:
        try:
            merged = collector.add(part)
        except ValueError as exc:
            pending.future.set_exception(
                DeviceError(f"the device described itself inconsistently: {exc}")
            )
            return
        if merged is None:  # more to come, or a lost line the retry will fill in
            pending.last_part = self._clock()
        else:
            pending.future.set_result(merged)

    @staticmethod
    def _call(callback: Callable[[Any], None] | None, arg: object) -> None:
        if callback is None:
            return
        try:
            callback(arg)
        except Exception:
            log.exception("device callback failed")

    def _fail_pending(self, exc: Exception) -> None:
        for pending in list(self._pending.values()):
            if not pending.future.done():
                pending.future.set_exception(exc)
        for waiter in list(self._test_moves.values()):
            if not waiter.done():
                waiter.set_exception(exc)

    # -- link health ----------------------------------------------------------
    def _trouble(self) -> None:
        self._trouble_until = self._clock() + self.degraded_hold
        self._update_link()

    def _answered(self, rtt: float, retried: bool) -> None:
        ms = rtt * 1000
        a = self.rtt_smoothing
        self.rtt_ms = ms if self.rtt_ms is None else (1 - a) * self.rtt_ms + a * ms
        self._failures = 0
        if retried:
            self._trouble()
        else:
            self._update_link()

    def _update_link(self) -> None:
        if self._closed or (self.info is None and not self._connecting):
            state: LinkState = "lost"
        elif self._failures >= self.lost_after:
            state = "lost"
        elif self._clock() < self._trouble_until:
            state = "degraded"
        else:
            state = "ok"
        if self.info is None:  # during the handshake, report nothing yet
            return
        self._set_link(state)

    def _set_link(self, state: LinkState) -> None:
        if state == self._link:
            return
        self._link = state
        if self.on_link is not None:
            try:
                self.on_link(state, self.rtt_ms)
            except Exception:
                log.exception("device callback failed")


def _shown(message: Message) -> dict[str, Any]:
    """A message as the log shows it: the same dict whatever the encoding."""
    return message.model_dump(mode="json", exclude_none=True)
