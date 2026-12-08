"""Telemetry recording (Phase 5, ADR-0012).

The backend keeps the last 60 s of every device's ``TELEMETRY`` frames in a
ring buffer, and cuts **recordings** from it for analysis and CSV. The
browser gets at most 100 ``hw.telemetry`` per second per device; the recorder
gets every frame.

``Recorder`` is the interface the session uses (P5-T6); the implementation is
``telemetry/recorder.py`` and the CSV writer ``telemetry/csv.py`` (P5-T5).
"""

from __future__ import annotations

from collections.abc import Sequence
from typing import Protocol

from robotic_simulator.analysis.types import Recording
from robotic_simulator.hardware.manager import TelemetryFrame
from robotic_simulator.hardware.mapping import ChannelMapping

BUFFER_SECONDS = 60.0
"""How much of each device's telemetry the ring buffer keeps."""
MAX_RECORDINGS = 20
"""Recordings kept; the oldest goes first."""
MAX_RECORDING_SECONDS = 60.0
"""The longest recording."""
BROWSER_MAX_HZ = 100
"""``hw.telemetry`` messages per second per device, at most (newest frame wins)."""


class Recorder(Protocol):
    """Keeps telemetry and makes recordings. Every method is cheap enough to
    call from the event loop; ``add`` is O(1)."""

    def add(self, frame: TelemetryFrame) -> None:
        """Every frame of every device, in arrival order, with the fields the
        device streams (``TelemetryFrame.channels``: one dict per channel)."""
        ...

    def configure(
        self,
        device: str,
        *,
        fields: Sequence[str],
        rate_hz: int,
        firmware: str | None = None,
    ) -> None:
        """What a device streams, when telemetry starts or its rate changes
        (``hw.telemetry_rate``). Clears that device's buffer."""
        ...

    def start(
        self,
        channels: Sequence[ChannelMapping],
        *,
        seconds: float | None = None,
        gains: dict[str, dict[str, float]] | None = None,
        robot: str | None = None,
    ) -> str:
        """Start recording these joints now; the new recording's id.
        ``seconds`` stops it on its own (≤ ``MAX_RECORDING_SECONDS``, the
        default). ``gains`` by joint name, for the CSV header. One recording
        at a time: a second ``start`` stops the first."""
        ...

    def stop(self) -> Recording | None:
        """Stop the recording under way and keep it; ``None`` if none was."""
        ...

    def last(self, channels: Sequence[ChannelMapping], seconds: float) -> Recording:
        """The last ``seconds`` of these joints from the ring buffer, as a
        recording that is kept like the others (``hw.step`` uses it)."""
        ...

    def get(self, recording_id: str) -> Recording | None:
        """A kept recording, or ``None`` (unknown, or dropped as the 21st)."""
        ...


__all__ = [
    "BROWSER_MAX_HZ",
    "BUFFER_SECONDS",
    "MAX_RECORDINGS",
    "MAX_RECORDING_SECONDS",
    "Recorder",
]
