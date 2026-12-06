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

    ``add(reply)`` returns the merged message when it is complete, else None.
    Complete means a last reply (no ``more``) has arrived and, when
    ``channels`` (the count from ``HELLO_ACK``) is given, every channel has.

    It survives a retry: ``GET_CAPABILITIES`` is idempotent, so after a lost
    line the host resends it with the same ``s`` and every reply to both
    requests has the same ``re``. A channel that arrives twice is kept once,
    and channels missing from the first answer are filled in by the second.
    Without ``channels``, a lost *first* line can't be noticed, so pass it.

    Raises ``ValueError`` for a reply that doesn't belong: another ``re``,
    device-level fields that differ, two different entries for one channel,
    or more channels than ``channels``.
    """

    def __init__(self, re: int, channels: int | None = None) -> None:
        self.re = re
        self.expected = channels
        self._first: Capabilities | None = None
        self._channels: dict[int, ChannelCapabilities] = {}
        self._last_seen = False

    def add(self, reply: Capabilities) -> Capabilities | None:
        if reply.re != self.re:
            raise ValueError(f"CAPABILITIES re={reply.re}, expected re={self.re}")
        if self._first is None:
            self._first = reply
        for name in _DEVICE_FIELDS:
            if getattr(reply, name) != getattr(self._first, name):
                raise ValueError(f"CAPABILITIES parts disagree on {name}")
        for channel in reply.channels:
            if self._channels.setdefault(channel.ch, channel) != channel:
                raise ValueError(f"CAPABILITIES parts disagree on channel {channel.ch}")
        if self.expected is not None and len(self._channels) > self.expected:
            raise ValueError(
                f"CAPABILITIES has {len(self._channels)} channels; HELLO_ACK said {self.expected}"
            )
        self._last_seen = self._last_seen or not reply.more
        if not self._last_seen:
            return None
        if self.expected is not None and len(self._channels) < self.expected:
            return None  # a line was lost; the retry's answer fills the gap
        channels = sorted(self._channels.values(), key=lambda c: c.ch)
        return self._first.model_copy(update={"channels": channels, "more": None})
