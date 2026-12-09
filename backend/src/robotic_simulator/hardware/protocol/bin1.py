"""Protocol v1, encoding ``bin1``: COBS frames, fixed structs for the fast messages (ADR-0020).

The messages are v0's (``messages.py``): the same types, fields, units,
sequence numbers and replies. Only the bytes differ (DEVICE_PROTOCOL.md §8):

    COBS( [ver = 1][type u8][s u16][payload …][CRC-16 u16] ) 0x00

- Little-endian. The CRC is v0's CRC-16/CCITT-FALSE over ``ver`` to the end
  of the payload. A frame is at most ``MAX_FRAME`` (512) bytes before COBS.
- The **fast messages** (``FAST_TYPES``: sent at rate) have fixed layouts:
  ``SET_POSITION``, ``SET_VELOCITY``, ``HEARTBEAT``, ``STOP``, ``ACK`` and
  ``TELEMETRY``. Telemetry values are float32; setpoints are float64, so the
  device's limit check stays exact (§6 "Motion limits").
- Every **other message** carries its v0 JSON object without ``v``, ``s`` and
  ``t`` (the header has them), e.g. ``{"re":5,"code":"LIMIT","msg":"…"}``.

``encode`` turns a message into one frame, delimiter included.
``Bin1Decoder`` turns a byte stream, in chunks of any size, into the same
events as ``Json0Decoder``: ``Received`` or ``Dropped`` (bin1 has no debug
lines). A dropped frame is counted by reason in ``stats``; the stream resyncs
at the next ``0x00``.

``SwitchingDecoder`` and ``encode_as`` are for a link that starts in v0 and
may switch (``SET_ENCODING``): the decoder changes encoding right after the
event that says so, even in the middle of a chunk.
"""

from __future__ import annotations

import json
import math
import struct
from collections import Counter
from collections.abc import Callable
from typing import Any, Literal, cast

from pydantic import ValidationError

from robotic_simulator.hardware.protocol import cobs
from robotic_simulator.hardware.protocol import json0 as _json0
from robotic_simulator.hardware.protocol.crc import crc16_ccitt_false
from robotic_simulator.hardware.protocol.json0 import (
    DebugLine,
    Dropped,
    Event,
    FrameTooLong,
    Json0Decoder,
    Received,
)
from robotic_simulator.hardware.protocol.messages import (
    DEVICE_TYPES,
    HOST_TYPES,
    PROTOCOL_VERSION,
    Message,
    Telemetry,
    device_message_adapter,
    host_message_adapter,
)

ENCODING = "bin1"
ENCODINGS = ("json0", "bin1")
"""The encodings a link can use: v0's JSON lines, and this one."""
Encoding = Literal["json0", "bin1"]

VERSION = 1
"""The ``ver`` byte of every frame."""
MAX_FRAME = 512
"""Bytes of one frame before COBS: header, payload and CRC."""
MAX_BLOCK = cobs.max_encoded_size(MAX_FRAME)
"""Bytes of one frame after COBS, without its ``0x00`` (515)."""
HEADER = struct.Struct("<BBH")  # ver, type, s
CRC_SIZE = 2
MIN_FRAME = HEADER.size + CRC_SIZE

TYPE_IDS: dict[str, int] = {
    # host -> device
    "HELLO": 0x01,
    "GET_CAPABILITIES": 0x02,
    "GET_STATUS": 0x03,
    "CONFIGURE_JOINT": 0x04,
    "ENABLE": 0x05,
    "DISABLE": 0x06,
    "SET_POSITION": 0x07,
    "SET_VELOCITY": 0x08,
    "GET_FEEDBACK": 0x09,
    "SET_TELEMETRY": 0x0A,
    "HEARTBEAT": 0x0B,
    "STOP": 0x0C,
    "CLEAR_FAULT": 0x0D,
    "SET_ZERO": 0x0E,
    "SET_GAINS": 0x0F,
    "SET_ENCODING": 0x10,
    "GET_GAINS": 0x11,  # Phase 7
    "TEST_MOVE": 0x12,  # Phase 7
    # device -> host
    "HELLO_ACK": 0x81,
    "CAPABILITIES": 0x82,
    "STATUS": 0x83,
    "ACK": 0x84,
    "NACK": 0x85,
    "FEEDBACK": 0x86,
    "TELEMETRY": 0x87,
    "FAULT": 0x88,
    "GAINS": 0x89,  # Phase 7
    "TEST_MOVE_DONE": 0x8A,  # Phase 7
}
"""Type ids (DEVICE_PROTOCOL.md §8): host messages below 0x80, device messages from 0x81."""
TYPE_NAMES = {i: t for t, i in TYPE_IDS.items()}
assert set(TYPE_IDS) == HOST_TYPES | DEVICE_TYPES, "every message needs a bin1 type id"

FAST_TYPES = frozenset({"SET_POSITION", "SET_VELOCITY", "HEARTBEAT", "STOP", "ACK", "TELEMETRY"})
"""Messages with a fixed layout; the others carry their v0 JSON object."""

DropReason = Literal["cobs", "length", "crc", "version", "unknown_type", "invalid"]
DROP_REASONS: tuple[DropReason, ...] = (
    "cobs",  # not valid COBS (a code byte that runs past the end)
    "length",  # shorter than header + CRC, longer than MAX_FRAME, or the wrong size for its type
    "crc",  # checksum mismatch
    "version",  # ver isn't 1: the device answers NACK UNSUPPORTED_VERSION
    "unknown_type",  # a type id this side doesn't accept: NACK UNKNOWN_TYPE
    "invalid",  # right type, wrong fields: NACK INVALID
)

STOP_MODES = ("decel", "hold", "disable")
_F32 = struct.Struct("<f")

# Flag bits of SET_POSITION, SET_VELOCITY and STOP.
VEL_MAX = 0x01  # SET_POSITION: vel_max is given
ACK_GIVEN = 0x02  # SET_POSITION, SET_VELOCITY: ack is given …
ACK_TRUE = 0x04  # … and it is true
CH_GIVEN = 0x01  # STOP: ch is given (else every channel)

_SET_POSITION = struct.Struct("<BBdd")  # ch, flags, pos, vel_max (0 when not given)
_SET_VELOCITY = struct.Struct("<BBd")  # ch, flags, vel
_STOP = struct.Struct("<BBB")  # flags, ch (0 when not given), mode
_ACK = struct.Struct("<H")  # re
_TELEMETRY = struct.Struct("<QB")  # t_us, values per row; then float32 × rows × values


class _BadLength(ValueError):
    """The payload has the wrong size for its type."""


def _ack_flags(ack: bool | None) -> int:
    return 0 if ack is None else ACK_GIVEN | (ACK_TRUE if ack else 0)


def _ack_value(flags: int) -> bool | None:
    return bool(flags & ACK_TRUE) if flags & ACK_GIVEN else None


def _check_flags(flags: int, allowed: int) -> None:
    if flags & ~allowed:
        raise ValueError(f"unknown flag bits 0x{flags & ~allowed:02X}")
    if flags & ACK_TRUE and not flags & ACK_GIVEN and allowed & ACK_GIVEN:
        raise ValueError("ack is true but not given (flag 0x04 without 0x02)")


def to_float32(x: float) -> float:
    """``x`` rounded to the nearest float32, as a device stores it. Raises ``ValueError``
    when that is infinite (``x`` beyond float32's range) or ``x`` isn't finite."""
    if not math.isfinite(x):
        raise ValueError(f"{x} isn't finite")
    try:
        return float(_F32.unpack(_F32.pack(x))[0])
    except OverflowError as exc:
        raise ValueError(f"{x} is beyond the range of a float32") from exc


# ---- Encoding ----------------------------------------------------------------
def _fast_payload(message: Message) -> bytes:
    t = message.t  # type: ignore[attr-defined]
    d: Any = message
    if t == "SET_POSITION":
        flags = (VEL_MAX if d.vel_max is not None else 0) | _ack_flags(d.ack)
        vel_max = d.vel_max if d.vel_max is not None else 0.0
        return _SET_POSITION.pack(d.ch, flags, d.pos, vel_max)
    if t == "SET_VELOCITY":
        return _SET_VELOCITY.pack(d.ch, _ack_flags(d.ack), d.vel)
    if t == "HEARTBEAT":
        return b""
    if t == "STOP":
        given = d.ch is not None
        return _STOP.pack(CH_GIVEN if given else 0, d.ch if given else 0, STOP_MODES.index(d.mode))
    if t == "ACK":
        return _ACK.pack(d.re)
    if t == "TELEMETRY":
        rows: list[list[float]] = d.d
        n = len(rows[0]) if rows else 0
        if any(len(row) != n for row in rows) or (rows and n == 0):
            raise ValueError("bin1 sends TELEMETRY rows of one length, at least one value each")
        if n > 255:
            raise ValueError(f"{n} values a row: bin1 allows 255")
        if not 0 <= d.t_us < 1 << 64:
            raise ValueError(f"t_us {d.t_us} doesn't fit 64 bits")
        values = [to_float32(v) for row in rows for v in row]
        return _TELEMETRY.pack(d.t_us, n) + struct.pack(f"<{len(values)}f", *values)
    raise AssertionError(t)  # pragma: no cover


def payload_of(message: Message) -> bytes:
    """The payload of ``message``'s frame: its fixed layout, or its JSON object
    without ``v``, ``s`` and ``t``. Raises ``ValueError`` if bin1 can't carry it."""
    t = message.t  # type: ignore[attr-defined]
    if t in FAST_TYPES:
        return _fast_payload(message)
    data = message.model_dump(mode="json", exclude_none=True)
    for key in ("v", "s", "t"):
        data.pop(key, None)
    return json.dumps(data, separators=(",", ":"), allow_nan=False).encode("ascii")


def frame_of(message: Message) -> bytes:
    """The frame for ``message`` before COBS: header, payload, CRC.

    Raises ``FrameTooLong`` over ``MAX_FRAME`` bytes, ``ValueError`` for a value
    bin1 can't carry (not finite, beyond float32, ragged telemetry)."""
    t = message.t  # type: ignore[attr-defined]
    body = HEADER.pack(VERSION, TYPE_IDS[t], message.s) + payload_of(message)
    if len(body) + CRC_SIZE > MAX_FRAME:
        raise FrameTooLong(f"{t} is {len(body) + CRC_SIZE} bytes; the limit is {MAX_FRAME}")
    return body + crc16_ccitt_false(body).to_bytes(2, "little")


def encode(message: Message) -> bytes:
    """One bin1 frame for ``message``: COBS, then ``0x00``. See ``frame_of`` for errors."""
    return cobs.encode(frame_of(message)) + b"\x00"


def raw_frame(type_id: int, s: int, payload: bytes, *, ver: int = VERSION) -> bytes:
    """A frame from its parts, with a correct CRC, COBS and ``0x00``: for tests that
    send what ``encode`` never would (an unknown type, another version, bad fields)."""
    body = HEADER.pack(ver, type_id, s) + payload
    return cobs.encode(body + crc16_ccitt_false(body).to_bytes(2, "little")) + b"\x00"


def encode_as(encoding: str, message: Message) -> bytes:
    """``message`` in ``encoding`` (``json0``: a v0 line; ``bin1``: a frame)."""
    if encoding == "bin1":
        return encode(message)
    if encoding == "json0":
        return _json0.encode(message)
    raise ValueError(f"unknown encoding {encoding!r}: use one of {', '.join(ENCODINGS)}")


def quantize(message: Message) -> Message:
    """``message`` as it comes out of bin1: telemetry values rounded to float32.

    Every other field travels exactly (setpoints are float64, the rest JSON),
    so for any message ``decode(encode(m)) == quantize(m)``."""
    if isinstance(message, Telemetry):
        rows = [[to_float32(v) for v in row] for row in message.d]
        return message.model_copy(update={"d": rows})
    return message


# ---- Decoding ----------------------------------------------------------------
def _fast_fields(t: str, payload: bytes) -> dict[str, Any]:
    """The message fields from a fast payload. Raises ``_BadLength`` or ``ValueError``."""

    def size(layout: struct.Struct | int) -> None:
        want = layout if isinstance(layout, int) else layout.size
        if len(payload) != want:
            raise _BadLength(f"{t} needs {want} payload bytes, got {len(payload)}")

    if t == "SET_POSITION":
        size(_SET_POSITION)
        ch, flags, pos, vel_max = _SET_POSITION.unpack(payload)
        _check_flags(flags, VEL_MAX | ACK_GIVEN | ACK_TRUE)
        if not flags & VEL_MAX and vel_max != 0.0:
            raise ValueError("vel_max isn't given but its bytes aren't 0")
        fields: dict[str, Any] = {"ch": ch, "pos": pos}
        if flags & VEL_MAX:
            fields["vel_max"] = vel_max
        if (ack := _ack_value(flags)) is not None:
            fields["ack"] = ack
        return fields
    if t == "SET_VELOCITY":
        size(_SET_VELOCITY)
        ch, flags, vel = _SET_VELOCITY.unpack(payload)
        _check_flags(flags, ACK_GIVEN | ACK_TRUE)
        fields = {"ch": ch, "vel": vel}
        if (ack := _ack_value(flags)) is not None:
            fields["ack"] = ack
        return fields
    if t == "HEARTBEAT":
        size(0)
        return {}
    if t == "STOP":
        size(_STOP)
        flags, ch, mode = _STOP.unpack(payload)
        _check_flags(flags, CH_GIVEN)
        if not flags & CH_GIVEN and ch != 0:
            raise ValueError("ch isn't given but its byte isn't 0")
        if mode >= len(STOP_MODES):
            raise ValueError(f"stop mode {mode} (0 decel, 1 hold, 2 disable)")
        fields = {"mode": STOP_MODES[mode]}
        if flags & CH_GIVEN:
            fields["ch"] = ch
        return fields
    if t == "ACK":
        size(_ACK)
        return {"re": _ACK.unpack(payload)[0]}
    if t == "TELEMETRY":
        if len(payload) < _TELEMETRY.size:
            raise _BadLength(f"TELEMETRY needs at least {_TELEMETRY.size} payload bytes")
        t_us, n = _TELEMETRY.unpack_from(payload)
        rest = len(payload) - _TELEMETRY.size
        if (n == 0 and rest) or (n and rest % (4 * n)):
            raise _BadLength(f"{rest} value bytes don't make rows of {n} float32 values")
        values = struct.unpack_from(f"<{rest // 4}f", payload, _TELEMETRY.size)
        rows = [list(values[i : i + n]) for i in range(0, len(values), n)] if n else []
        return {"t_us": t_us, "d": rows}
    raise AssertionError(t)  # pragma: no cover


def _json_fields(payload: bytes) -> dict[str, Any]:
    """The fields of a slow message: a JSON object without ``v``, ``s`` and ``t``."""
    if not payload.isascii():
        raise ValueError("non-ASCII bytes in the JSON object")
    data = json.loads(payload.decode("ascii"), object_pairs_hook=_json0._no_duplicate_keys)
    if not isinstance(data, dict):
        raise ValueError("not a JSON object")
    header = sorted({"v", "s", "t"} & set(data))
    if header:
        raise ValueError(f"{', '.join(header)} belong in the frame header, not the JSON object")
    return data


class Bin1Decoder:
    """Bytes in, events out, for bin1. One decoder per direction of one link.

    ``accept="device"`` decodes what a device sends (used by the host);
    ``accept="host"`` decodes what a host sends (FakeDevice, firmware tests).
    """

    def __init__(self, accept: Literal["host", "device"]) -> None:
        self.accept = accept
        self._types = DEVICE_TYPES if accept == "device" else HOST_TYPES
        self._adapter = device_message_adapter if accept == "device" else host_message_adapter
        self._buffer = bytearray()
        self._discarding = False
        self.stats: Counter[str] = Counter()
        """``received`` and one counter per ``DropReason``."""

    def reset(self) -> None:
        """Forget a partial frame (the link changed encoding or peer)."""
        self._buffer.clear()
        self._discarding = False

    def feed(self, data: bytes) -> list[Event]:
        """Decode every complete frame in ``data`` (plus what was buffered before)."""
        events: list[Event] = []
        start = 0
        while True:
            end = data.find(0, start)
            if end < 0:
                if not self._discarding:
                    self._buffer += data[start:]
                    if len(self._buffer) > MAX_BLOCK:
                        # No 0x00 in sight: drop what we have and skip to the next one.
                        # Reported (and counted) once, however many chunks it spans.
                        head = bytes(self._buffer[:64])
                        events.append(self._drop("length", head, "no 0x00 within a frame"))
                        self._buffer.clear()
                        self._discarding = True
                return events
            if self._discarding:  # the end of an over-long frame
                self._discarding = False
            else:
                self._buffer += data[start:end]
                block = bytes(self._buffer)
                event = self.decode_block(block)
                if event is not None:
                    events.append(event)
            self._buffer.clear()
            start = end + 1

    def decode_block(self, block: bytes) -> Event | None:
        """Decode one COBS block (without its ``0x00``). An empty one gives None:
        a lone ``0x00`` is a delimiter with nothing before it, and is ignored."""
        if not block:
            return None
        if len(block) > MAX_BLOCK:
            return self._drop("length", block, f"{len(block)} bytes")
        try:
            frame = cobs.decode(block)
        except cobs.CobsError as exc:
            return self._drop("cobs", block, str(exc))
        return self.decode_frame(frame, block)

    def decode_frame(self, frame: bytes, line: bytes | None = None) -> Event:
        """Decode one frame after COBS (header, payload, CRC)."""
        line = frame if line is None else line
        if len(frame) < MIN_FRAME:
            return self._drop("length", line, f"{len(frame)} bytes: shorter than header and CRC")
        if len(frame) > MAX_FRAME:
            return self._drop("length", line, f"{len(frame)} bytes")
        body = frame[:-CRC_SIZE]
        if int.from_bytes(frame[-CRC_SIZE:], "little") != crc16_ccitt_false(body):
            return self._drop("crc", line)
        ver, type_id, s = HEADER.unpack_from(body)
        t = TYPE_NAMES.get(type_id)
        if ver != VERSION:
            return self._drop("version", line, f"ver={ver}", s, t)
        if t is None or t not in self._types:
            what = t or f"0x{type_id:02X}"
            return self._drop("unknown_type", line, f"type {what}", s, t)
        payload = body[HEADER.size :]
        try:
            fields = _fast_fields(t, payload) if t in FAST_TYPES else _json_fields(payload)
        except _BadLength as exc:
            return self._drop("length", line, str(exc), s, t)
        except ValueError as exc:
            return self._drop("invalid", line, str(exc), s, t)
        try:
            message = self._adapter.validate_python(
                {"v": PROTOCOL_VERSION, "s": s, "t": t, **fields}
            )
        except ValidationError as exc:
            detail = "; ".join(
                f"{'.'.join(str(p) for p in e['loc'][1:]) or t}: {e['msg']}" for e in exc.errors()
            )
            return self._drop("invalid", line, detail, s, t)
        self.stats["received"] += 1
        return Received(message)

    def _drop(
        self,
        reason: DropReason,
        line: bytes,
        detail: str = "",
        s: int | None = None,
        t: str | None = None,
    ) -> Dropped:
        self.stats[reason] += 1
        return Dropped(cast(Any, reason), line, detail, s, t)


def peek_type(block: bytes) -> str:
    """The type of a bin1 frame (a COBS block, without its ``0x00``), or "" when it
    can't be read. For tools that only want to know what was sent."""
    try:
        frame = cobs.decode(block)
    except cobs.CobsError:
        return ""
    if len(frame) < MIN_FRAME:
        return ""
    return TYPE_NAMES.get(frame[1], "")


# ---- A link that switches encoding -------------------------------------------
SwitchAfter = Callable[[Event], "str | None"]
"""Called after each event: the encoding the bytes after it are in, or None for no change."""


class SwitchingDecoder:
    """A decoder for a link that starts in v0 and may switch encoding (§8 "Switching").

    ``feed(data, after)`` decodes ``data`` in the current encoding and calls
    ``after(event)`` after each event; when it names another encoding, the
    bytes after that event are decoded in it. The new decoder starts empty:
    whatever was left of a line or frame in the old encoding is gone.
    """

    def __init__(self, accept: Literal["host", "device"], encoding: str = "json0") -> None:
        self.accept = accept
        self.json0 = Json0Decoder(accept)
        self.bin1 = Bin1Decoder(accept)
        self._encoding = "json0"
        self.switch(encoding)

    @property
    def encoding(self) -> str:
        return self._encoding

    @property
    def stats(self) -> Counter[str]:
        """Both decoders' counts added up (``received``, ``debug``, each drop reason)."""
        return self.json0.stats + self.bin1.stats

    def switch(self, encoding: str) -> None:
        """Decode what comes next in ``encoding``, starting from an empty buffer."""
        if encoding not in ENCODINGS:
            raise ValueError(f"unknown encoding {encoding!r}: use one of {', '.join(ENCODINGS)}")
        self._encoding = encoding
        if encoding == "bin1":
            self.bin1.reset()
        else:
            stats = self.json0.stats
            self.json0 = Json0Decoder(self.accept)
            self.json0.stats = stats

    def feed(self, data: bytes, after: SwitchAfter | None = None) -> list[Event]:
        events: list[Event] = []
        rest = data
        while rest:
            end_byte = 0 if self._encoding == "bin1" else 0x0A
            end = rest.find(end_byte)
            chunk, rest = (rest, b"") if end < 0 else (rest[: end + 1], rest[end + 1 :])
            decoder = self.bin1 if self._encoding == "bin1" else self.json0
            for event in decoder.feed(chunk):
                events.append(event)
                new = after(event) if after is not None else None
                if new is not None and new != self._encoding:
                    self.switch(new)
        return events


__all__ = [
    "DROP_REASONS",
    "ENCODING",
    "ENCODINGS",
    "FAST_TYPES",
    "MAX_BLOCK",
    "MAX_FRAME",
    "TYPE_IDS",
    "TYPE_NAMES",
    "VERSION",
    "Bin1Decoder",
    "DebugLine",
    "Dropped",
    "Encoding",
    "Event",
    "Received",
    "SwitchingDecoder",
    "encode",
    "encode_as",
    "frame_of",
    "payload_of",
    "peek_type",
    "quantize",
    "raw_frame",
    "to_float32",
]
