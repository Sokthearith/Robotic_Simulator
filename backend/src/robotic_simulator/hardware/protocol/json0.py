"""Protocol v0 framing: one JSON object per line, followed by a CRC (ADR-0007).

    {"v":0,"s":17,"t":"SET_POSITION","ch":0,"pos":1.5708}*73F9\\n

- The payload is compact ASCII JSON, at most ``MAX_PAYLOAD`` (512) bytes.
- ``*`` and the CRC-16/CCITT-FALSE of the payload bytes, as 4 hex digits
  (uppercase only: a flipped case bit is an error too), then ``\\n``. A ``\\r``
  before the ``\\n`` is accepted too (Arduino ``println``).
- Lines starting with ``#`` are debug text from the device, never parsed.
  They obey the same line limit: a longer one is dropped as ``too_long``,
  however the bytes arrive.

``encode`` turns a message into a line. ``Json0Decoder`` turns a byte stream,
in chunks of any size, into events: a ``Received`` message, a ``DebugLine``,
or a ``Dropped`` line with the reason. Dropped lines are counted in
``Json0Decoder.stats``; the sender's timeout and retry handle the loss (§5).
"""

from __future__ import annotations

import json
from collections import Counter
from dataclasses import dataclass
from typing import Any, Literal

from pydantic import ValidationError

from robotic_simulator.hardware.protocol.crc import crc16_ccitt_false
from robotic_simulator.hardware.protocol.messages import (
    DEVICE_TYPES,
    HOST_TYPES,
    PROTOCOL_VERSION,
    Message,
    device_message_adapter,
    host_message_adapter,
)

MAX_PAYLOAD = 512
"""Bytes of JSON per line, not counting ``*CRC`` and the line end."""
_MAX_LINE = MAX_PAYLOAD + len("*0000\r")
_HEX = frozenset(b"0123456789ABCDEF")
_MAX_SEQ = 0xFFFF

DropReason = Literal[
    "framing",  # no "*CRC" suffix, or a malformed one
    "too_long",  # payload over MAX_PAYLOAD bytes
    "encoding",  # bytes that aren't ASCII
    "crc",  # checksum mismatch
    "json",  # not a JSON object
    "version",  # "v" is not 0: the device answers NACK UNSUPPORTED_VERSION
    "unknown_type",  # "t" isn't a message this side accepts
    "invalid",  # right type, wrong fields
]


def _no_duplicate_keys(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    """``json.loads`` hook: a key twice is an error (parsers disagree on which one wins)."""
    data = dict(pairs)
    if len(data) != len(pairs):
        raise ValueError("duplicate key")
    return data


class FrameTooLong(ValueError):
    """The encoded message is over ``MAX_PAYLOAD`` bytes."""


@dataclass(frozen=True)
class Received:
    message: Message


@dataclass(frozen=True)
class DebugLine:
    text: str


@dataclass(frozen=True)
class Dropped:
    reason: DropReason
    line: bytes
    detail: str = ""
    s: int | None = None
    """The sequence number, when the payload got far enough to read it and it
    is a valid one (an integer in 0..65535), so a device can still NACK (e.g.
    ``UNSUPPORTED_VERSION``) with ``re``."""
    t: str | None = None


Event = Received | DebugLine | Dropped


def payload_of(message: Message) -> bytes:
    """The compact JSON payload of ``message`` (no CRC, no line end)."""
    data = message.model_dump(mode="json", exclude_none=True)
    return json.dumps(data, separators=(",", ":"), allow_nan=False).encode("ascii")


def frame(payload: bytes) -> bytes:
    """``payload`` + ``*CRC`` + ``\\n``. Raises ``FrameTooLong``."""
    if len(payload) > MAX_PAYLOAD:
        raise FrameTooLong(f"payload is {len(payload)} bytes; the limit is {MAX_PAYLOAD}")
    return b"%s*%04X\n" % (payload, crc16_ccitt_false(payload))


def encode(message: Message) -> bytes:
    """One protocol v0 line for ``message``. Raises ``FrameTooLong``."""
    return frame(payload_of(message))


class Json0Decoder:
    """Bytes in, events out. One decoder per direction of one link.

    ``accept="device"`` decodes what a device sends (used by the host);
    ``accept="host"`` decodes what a host sends (used by FakeDevice and firmware tests).
    """

    def __init__(self, accept: Literal["host", "device"]) -> None:
        self.accept = accept
        self._types = DEVICE_TYPES if accept == "device" else HOST_TYPES
        self._adapter = device_message_adapter if accept == "device" else host_message_adapter
        self._buffer = bytearray()
        self._discarding = False
        self.stats: Counter[str] = Counter()
        """``received``, ``debug`` and one counter per ``DropReason``."""

    def feed(self, data: bytes) -> list[Event]:
        """Decode every complete line in ``data`` (plus what was buffered before)."""
        events: list[Event] = []
        self._buffer += data
        while True:
            end = self._buffer.find(b"\n")
            if end < 0:
                break
            line = bytes(self._buffer[:end])
            del self._buffer[: end + 1]
            if self._discarding:  # the tail of an over-long line
                self._discarding = False
                continue
            event = self.decode_line(line)
            if event is not None:
                events.append(event)
        if len(self._buffer) > _MAX_LINE:
            # No line end in sight: drop what we have and skip to the next "\n".
            # A runaway line is reported (and counted) once, however many chunks it spans.
            if not self._discarding:
                events.append(self._drop("too_long", bytes(self._buffer[:64]), "no line end"))
            self._buffer.clear()
            self._discarding = True
        return events

    def decode_line(self, line: bytes) -> Event | None:
        """Decode one line without its ``\\n``. Empty lines give None."""
        if len(line) > _MAX_LINE:
            # Checked before "#", so a long debug line is dropped whether it is
            # fed whole or in chunks (``feed`` drops a runaway line at this size).
            return self._drop("too_long", line, f"{len(line)} bytes")
        if line.endswith(b"\r"):
            line = line[:-1]
        if not line:
            return None
        if line.startswith(b"#"):
            self.stats["debug"] += 1
            return DebugLine(line[1:].decode("ascii", errors="replace").strip())
        if len(line) > _MAX_LINE - 1:  # longer than a full payload + "*XXXX", framed or not
            return self._drop("too_long", line, f"{len(line)} bytes")
        if not line.isascii():
            return self._drop("encoding", line, "non-ASCII bytes")
        payload, star, crc_hex = line.rpartition(b"*")
        if not star or len(crc_hex) != 4 or not set(crc_hex) <= _HEX:
            return self._drop("framing", line, "expected '<json>*XXXX'")
        if len(payload) > MAX_PAYLOAD:
            return self._drop("too_long", line, f"{len(payload)} bytes")
        if int(crc_hex, 16) != crc16_ccitt_false(payload):
            return self._drop("crc", line)
        # Parse text, not bytes: json.loads(bytes) guesses UTF-16/32 from NUL
        # bytes, so a UTF-16 payload with a valid CRC would pass. Strict ASCII
        # can't fail here (isascii() above); NULs then fail as JSON.
        text = payload.decode("ascii")
        try:
            data = json.loads(text, object_pairs_hook=_no_duplicate_keys)
        except ValueError as exc:
            return self._drop("json", line, str(exc))
        if not isinstance(data, dict):
            return self._drop("json", line, "not a JSON object")
        # type() rather than isinstance()/==: True == 1 and 0.0 == 0 in Python, not on the wire.
        s = data.get("s")
        s = s if type(s) is int and 0 <= s <= _MAX_SEQ else None
        t = data.get("t") if type(data.get("t")) is str else None
        v = data.get("v")
        if type(v) is not int or v != PROTOCOL_VERSION:
            return self._drop("version", line, f"v={v!r}", s, t)
        if t not in self._types:
            return self._drop("unknown_type", line, f"t={t!r}", s, t)
        try:
            message = self._adapter.validate_python(data)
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
        return Dropped(reason, line, detail, s, t)
