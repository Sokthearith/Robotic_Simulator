"""CAPABILITIES over several lines (ADR-0009).

A board with many channels doesn't fit its capabilities into one 512-byte
line. The device then sends several ``CAPABILITIES`` replies to one
``GET_CAPABILITIES``: all with the same ``re``, each with some of the
channels and the same device-level fields, and ``"more": true`` on every
reply but the last.

- ``split_capabilities`` (device side, FakeDevice): one message → the replies to send.
- ``CapabilitiesCollector`` (host side, DeviceClient): replies → one message.
"""

from __future__ import annotations

from robotic_simulator.hardware.protocol.json0 import MAX_PAYLOAD, FrameTooLong, payload_of
from robotic_simulator.hardware.protocol.messages import (
    Capabilities,
    ChannelCapabilities,
    SequenceCounter,
)

_DEVICE_FIELDS = ("watchdog_ms", "max_telemetry_hz", "features")


def split_capabilities(caps: Capabilities, seq: SequenceCounter) -> list[Capabilities]:
    """The replies that carry ``caps``, each within ``MAX_PAYLOAD``.

    Channels are packed in order, as many per line as fit. Every reply gets a
    fresh ``s`` from ``seq`` (``caps.s`` is not used) and ``caps.re``.
    Raises ``FrameTooLong`` if a single channel doesn't fit in a line.
    """

    def part(channels: list[ChannelCapabilities], more: bool) -> Capabilities:
        return caps.model_copy(update={"channels": channels, "more": True if more else None})

    def fits(channels: list[ChannelCapabilities], more: bool = True) -> bool:
        # Measured with the longest s (and "more" unless it's the only line),
        # so the real line is never longer.
        probe = part(channels, more=more).model_copy(update={"s": 65535})
        return len(payload_of(probe)) <= MAX_PAYLOAD

    if fits(caps.channels, more=False):  # the usual case: one line, no "more"
        return [part(caps.channels, more=False).model_copy(update={"s": seq.next()})]

    groups: list[list[ChannelCapabilities]] = []
    current: list[ChannelCapabilities] = []
    for channel in caps.channels:
        if fits([*current, channel]):
            current.append(channel)
            continue
        if not current:
            raise FrameTooLong(f"channel {channel.ch} alone is over {MAX_PAYLOAD} bytes")
        groups.append(current)
        current = [channel]
        if not fits(current):
            raise FrameTooLong(f"channel {channel.ch} alone is over {MAX_PAYLOAD} bytes")
    groups.append(current)  # the last group (or [] for a board without channels)

    last = len(groups) - 1
    return [
        part(group, more=i < last).model_copy(update={"s": seq.next()})
        for i, group in enumerate(groups)
    ]


class CapabilitiesCollector:
    """Merges the ``CAPABILITIES`` replies to one ``GET_CAPABILITIES``.

    ``add(reply)`` returns the merged message once the last reply (no
    ``more``) arrives, else None. Raises ``ValueError`` for a reply that
    doesn't belong: another ``re``, or device-level fields that differ.
    """

    def __init__(self, re: int) -> None:
        self.re = re
        self._parts: list[Capabilities] = []

    def add(self, reply: Capabilities) -> Capabilities | None:
        if reply.re != self.re:
            raise ValueError(f"CAPABILITIES re={reply.re}, expected re={self.re}")
        if self._parts:
            first = self._parts[0]
            for name in _DEVICE_FIELDS:
                if getattr(reply, name) != getattr(first, name):
                    raise ValueError(f"CAPABILITIES parts disagree on {name}")
        self._parts.append(reply)
        if reply.more:
            return None
        channels = [c for p in self._parts for c in p.channels]
        if len({c.ch for c in channels}) != len(channels):
            raise ValueError("CAPABILITIES parts repeat a channel")
        return self._parts[0].model_copy(update={"channels": channels, "more": None})
