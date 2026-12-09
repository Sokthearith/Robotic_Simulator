"""The telemetry recorder (Phase 5, ADR-0012): ring buffers and recordings.

``TelemetryRecorder`` implements ``telemetry.Recorder``. Per device it keeps a
numpy ring buffer of the last ``BUFFER_SECONDS`` of ``TELEMETRY`` frames (the
device clock ``t`` and every streamed field of every channel, in **actuator**
units, as the device sends them). Recordings are cut from those buffers and
converted to the **joint side** with the session's mapping, exactly as
``hw.state`` does (``JointMapping.to_joint`` for ``pos`` and Phase 7's
``pos2``, the joint encoder,
``JointMapping.velocity_to_joint`` for ``vel`` and ``err``; ``cur`` and
``out`` stay as sent).

Plain rules for the odd cases:

- A frame of a device that wasn't ``configure``-d is ignored (and counted in
  ``ignored_frames``): the recorder only keeps what it was told the device
  streams.
- A field the device doesn't stream (not in ``configure``'s ``fields``) is
  not kept; a configured field missing from one frame, or a channel missing
  from a frame, is stored as NaN (an empty CSV cell).
- ``start`` or ``last`` with a channel on an unconfigured device raises
  ``ValueError``; a channel beyond what the device sends gives NaN values.
- ``configure`` of a device that the recording under way uses stops (and
  keeps) that recording first, then clears the device's buffer.

Every method runs on the event loop and is cheap; ``add`` is O(1) (one row
written into preallocated arrays, no list growth).
"""

from __future__ import annotations

import math
import time
from collections import OrderedDict
from collections.abc import Callable, Sequence
from dataclasses import dataclass

import numpy as np

from robotic_simulator.analysis.types import (
    FloatArray,
    JointTrace,
    Recording,
    TelemetryFieldName,
)
from robotic_simulator.hardware.manager import STREAMED_FIELDS, TelemetryFrame
from robotic_simulator.hardware.mapping import ChannelMapping, JointMapping
from robotic_simulator.telemetry import (
    BUFFER_SECONDS,
    MAX_RECORDING_SECONDS,
    MAX_RECORDINGS,
)

_EPS = 1e-9
"""Slack on the device clock when deciding a recording has reached its length."""


@dataclass(frozen=True)
class MappedTrace(JointTrace):
    """A ``JointTrace`` that also carries the mapping its values went through,
    for the CSV header (ADR-0012 lists the mapping there; ``JointTrace`` has no
    field for it)."""

    mapping: JointMapping = JointMapping()


def joint_side(
    mapping: JointMapping, fields: dict[TelemetryFieldName, FloatArray]
) -> dict[TelemetryFieldName, FloatArray]:
    """Actuator-side telemetry → joint side, the way ``hw.state`` maps it:
    ``pos`` through ``JointMapping.to_joint``, ``vel`` and ``err`` (a position
    difference: scale, no offset) through ``JointMapping.velocity_to_joint``;
    ``cur`` and ``out`` unchanged. Works element-wise on arrays."""
    out: dict[TelemetryFieldName, FloatArray] = {}
    for name, values in fields.items():
        if name in ("pos", "pos2"):
            out[name] = np.asarray(mapping.to_joint(values), dtype=np.float64)
        elif name in ("vel", "err"):
            out[name] = np.asarray(mapping.velocity_to_joint(values), dtype=np.float64)
        else:
            out[name] = np.array(values, dtype=np.float64)
    return out


class _Ring:
    """One device's ring buffer: ``t`` (capacity) and ``data`` (capacity ×
    channels × fields), NaN where a value is missing. ``count`` is the number of
    frames ever added; the buffer holds the last ``min(count, capacity)``."""

    def __init__(self, fields: tuple[TelemetryFieldName, ...], rate_hz: int) -> None:
        self.fields = fields
        self.rate_hz = rate_hz
        # One extra second of room, so a device running a little fast still
        # leaves a full BUFFER_SECONDS in the buffer.
        self.capacity = math.ceil(rate_hz * (BUFFER_SECONDS + 1.0))
        self.t: FloatArray = np.zeros(self.capacity)
        self.data: FloatArray = np.full((self.capacity, 0, len(fields)), np.nan)
        self.count = 0

    @property
    def channels(self) -> int:
        return self.data.shape[1]

    def _grow(self, channels: int) -> None:
        bigger = np.full((self.capacity, channels, len(self.fields)), np.nan)
        bigger[:, : self.channels, :] = self.data
        self.data = bigger

    def add(self, t: float, rows: tuple[dict[str, float], ...]) -> None:
        if len(rows) > self.channels:
            self._grow(len(rows))  # once, when the device first shows its channels
        i = self.count % self.capacity
        self.t[i] = t
        if rows:
            self.data[i, : len(rows), :] = [
                [row.get(name, math.nan) for name in self.fields] for row in rows
            ]
        if len(rows) < self.channels:
            self.data[i, len(rows) :, :] = math.nan
        self.count += 1

    @property
    def oldest(self) -> int:
        """The absolute index of the oldest frame still held."""
        return max(0, self.count - self.capacity)

    def indices(self, start: int, stop: int) -> np.ndarray:
        """Buffer positions of absolute frames ``start`` .. ``stop - 1`` (clamped
        to what the buffer still holds), oldest first."""
        start = max(start, self.oldest)
        return np.arange(start, max(start, stop)) % self.capacity

    def channel(
        self, index: np.ndarray, channel: int
    ) -> tuple[FloatArray, dict[TelemetryFieldName, FloatArray]]:
        """Copies of ``t`` and each field of one channel at these positions."""
        t = self.t[index].copy()
        if channel < self.channels:
            block = self.data[index, channel, :]
            return t, {name: block[:, k].copy() for k, name in enumerate(self.fields)}
        return t, {name: np.full(len(index), np.nan) for name in self.fields}


@dataclass
class _Active:
    """The recording under way."""

    id: str
    channels: tuple[ChannelMapping, ...]
    started_at: float
    limit: float
    gains: dict[str, dict[str, float]]
    robot: str | None
    marks: dict[str, int]
    """Per device: the absolute index of the first frame of the recording."""
    first_t: dict[str, float]
    """Per device: the device clock of its first recorded frame."""


class TelemetryRecorder:
    """Keeps every device's telemetry and makes recordings (``telemetry.Recorder``).

    ``clock`` gives the wall-clock time for ``Recording.started_at`` (s since
    the epoch). ``on_stop`` is called with a recording that stops by itself
    (``seconds`` or ``MAX_RECORDING_SECONDS`` reached, or its device
    reconfigured), so the session can send ``hw.recording``.
    """

    def __init__(self, clock: Callable[[], float] = time.time) -> None:
        self._clock = clock
        self._rings: dict[str, _Ring] = {}
        self._firmware: dict[str, str] = {}
        self._kept: OrderedDict[str, Recording] = OrderedDict()
        self._active: _Active | None = None
        self._next_id = 1
        self.ignored_frames: dict[str, int] = {}
        """Frames dropped per device because it wasn't configured."""
        self.on_stop: Callable[[Recording], None] | None = None

    # -- buffers -------------------------------------------------------------
    def configure(
        self,
        device: str,
        *,
        fields: Sequence[str],
        rate_hz: int,
        firmware: str | None = None,
    ) -> None:
        unknown = [f for f in fields if f not in STREAMED_FIELDS]
        if unknown:
            raise ValueError(
                f"unknown telemetry field(s) {unknown}; known: {list(STREAMED_FIELDS)}"
            )
        if isinstance(rate_hz, bool) or not isinstance(rate_hz, int) or rate_hz <= 0:
            raise ValueError(f"rate_hz must be a positive whole number, got {rate_hz!r}")
        if self._active is not None and device in self._active.marks:
            self._finish(notify=True)
        wanted = set(fields)
        kept: tuple[TelemetryFieldName, ...] = tuple(f for f in STREAMED_FIELDS if f in wanted)
        self._rings[device] = _Ring(kept, rate_hz)
        if firmware is not None:
            self._firmware[device] = firmware
        self.ignored_frames.pop(device, None)

    def add(self, frame: TelemetryFrame) -> None:
        ring = self._rings.get(frame.device)
        if ring is None:
            self.ignored_frames[frame.device] = self.ignored_frames.get(frame.device, 0) + 1
            return
        active = self._active
        if active is not None and frame.device in active.marks:
            first = active.first_t.get(frame.device)
            if first is None:
                active.first_t[frame.device] = frame.t
            elif (
                frame.t - first >= active.limit - _EPS  # this frame is past the end
                # The device clock went back (a reboot): behind the frame before it.
                or frame.t < ring.t[(ring.count - 1) % ring.capacity]
                or ring.count - active.marks[frame.device] >= ring.capacity  # it would
                # overwrite the recording's first frame (a device faster than its rate)
            ):
                self._finish(notify=True)
        ring.add(frame.t, frame.channels)

    def buffered(self, device: str) -> int:
        """How many frames of a device the buffer holds now (0 if unconfigured)."""
        ring = self._rings.get(device)
        return 0 if ring is None else ring.count - ring.oldest

    # -- recordings ------------------------------------------------------------
    @property
    def recording_id(self) -> str | None:
        """The id of the recording under way, or ``None``."""
        return None if self._active is None else self._active.id

    def start(
        self,
        channels: Sequence[ChannelMapping],
        *,
        seconds: float | None = None,
        gains: dict[str, dict[str, float]] | None = None,
        robot: str | None = None,
    ) -> str:
        limit = _length(seconds)
        channels = tuple(channels)
        devices = self._devices(channels)
        if self._active is not None:
            self._finish(notify=False)
        recording_id = self._new_id()
        self._active = _Active(
            id=recording_id,
            channels=channels,
            started_at=self._clock(),
            limit=limit,
            gains={k: dict(v) for k, v in (gains or {}).items()},
            robot=robot,
            marks={d: self._rings[d].count for d in devices},
            first_t={},
        )
        return recording_id

    def stop(self) -> Recording | None:
        if self._active is None:
            return None
        return self._finish(notify=False)

    def last(
        self,
        channels: Sequence[ChannelMapping],
        seconds: float,
        *,
        gains: dict[str, dict[str, float]] | None = None,
        robot: str | None = None,
    ) -> Recording:
        limit = _length(seconds)
        channels = tuple(channels)
        windows: dict[str, np.ndarray] = {}
        first: float | None = None
        for device in self._devices(channels):
            ring = self._rings[device]
            index = ring.indices(0, ring.count)
            t = ring.t[index]
            if len(t):
                # The contiguous tail within ``limit`` of the newest frame.
                outside = np.flatnonzero(t < t[-1] - limit - _EPS)
                index = index[outside[-1] + 1 :] if len(outside) else index
                span = float(t[-1] - ring.t[index[0]])
                first = span if first is None else max(first, span)
            windows[device] = index
        started_at = self._clock() - (first or 0.0)
        recording = self._cut(
            self._new_id(),
            channels,
            windows,
            started_at,
            {k: dict(v) for k, v in (gains or {}).items()},
            robot,
        )
        self._keep(recording)
        return recording

    def get(self, recording_id: str) -> Recording | None:
        return self._kept.get(recording_id)

    # -- internals -------------------------------------------------------------
    def _devices(self, channels: tuple[ChannelMapping, ...]) -> tuple[str, ...]:
        if not channels:
            raise ValueError("a recording needs at least one joint")
        devices = tuple(dict.fromkeys(c.device for c in channels))
        missing = [d for d in devices if d not in self._rings]
        if missing:
            raise ValueError(
                f"no telemetry from {', '.join(repr(d) for d in missing)}"
                " (the recorder wasn't configured for it)"
            )
        return devices

    def _new_id(self) -> str:
        recording_id = f"r-{self._next_id}"
        self._next_id += 1
        return recording_id

    def _finish(self, *, notify: bool) -> Recording:
        active = self._active
        assert active is not None
        self._active = None
        windows = {
            device: self._rings[device].indices(mark, self._rings[device].count)
            for device, mark in active.marks.items()
        }
        recording = self._cut(
            active.id, active.channels, windows, active.started_at, active.gains, active.robot
        )
        self._keep(recording)
        if notify and self.on_stop is not None:
            self.on_stop(recording)
        return recording

    def _cut(
        self,
        recording_id: str,
        channels: tuple[ChannelMapping, ...],
        windows: dict[str, np.ndarray],
        started_at: float,
        gains: dict[str, dict[str, float]],
        robot: str | None,
    ) -> Recording:
        traces = []
        for c in channels:
            t, raw = self._rings[c.device].channel(windows[c.device], c.channel)
            traces.append(
                MappedTrace(
                    joint=c.joint,
                    device=c.device,
                    channel=c.channel,
                    t=t,
                    fields=joint_side(c.mapping, raw),
                    gains=dict(gains.get(c.joint, {})),
                    mapping=c.mapping,
                )
            )
        devices = tuple(windows)
        return Recording(
            id=recording_id,
            started_at=started_at,
            rate_hz={d: self._rings[d].rate_hz for d in devices},
            joints=tuple(traces),
            robot=robot,
            firmware={d: self._firmware[d] for d in devices if d in self._firmware},
        )

    def _keep(self, recording: Recording) -> None:
        self._kept[recording.id] = recording
        while len(self._kept) > MAX_RECORDINGS:
            self._kept.popitem(last=False)


def _length(seconds: float | None) -> float:
    """A recording's length limit: ``seconds`` capped at ``MAX_RECORDING_SECONDS``."""
    if seconds is None:
        return MAX_RECORDING_SECONDS
    if isinstance(seconds, bool) or not math.isfinite(seconds) or seconds <= 0:
        raise ValueError(f"seconds must be a positive number, got {seconds!r}")
    return min(float(seconds), MAX_RECORDING_SECONDS)


__all__ = ["MappedTrace", "TelemetryRecorder", "joint_side"]
