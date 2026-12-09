"""The data the analysis functions take and return (Phase 5, ADR-0012).

Plain frozen dataclasses over numpy arrays, in SI units (s, rad or m), so the
math in ``analysis`` stays pure: arrays in, these out, no session or device.

Who makes them:

- ``Recording`` and ``JointTrace``: the recorder (``telemetry/recorder.py``,
  P5-T5), from the device's ``TELEMETRY`` frames and the session's mapping.
- ``StepMetrics`` and ``TrackingError``: ``analysis/step.py`` and
  ``analysis/tracking.py`` (P5-T2).
- ``Series`` out of the filters: ``analysis/filters.py`` (P5-T2).
- ``ModelFit``: ``analysis/sysid.py`` (P5-T3).

The WebSocket messages that carry them (``hw.step_result``,
``analysis.series``, ``analysis.model``) are in ``api/schemas.py``.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Literal

import numpy as np
import numpy.typing as npt

FloatArray = npt.NDArray[np.float64]

TelemetryFieldName = Literal["pos", "vel", "cur", "err", "out", "pos2"]
"""A ``TELEMETRY`` field (DEVICE_PROTOCOL §4)."""

SeriesName = Literal["pos", "vel", "cur", "err", "out", "target"]
"""A field, or ``target`` (``pos + err``: the device's setpoint)."""

FilterKind = Literal["low_pass", "kalman"]
"""``low_pass`` params: ``cutoff_hz`` (> 0), ``zero_phase`` (bool, default true
for recordings). ``kalman`` params: ``q`` (process noise, > 0), ``r``
(measurement noise, > 0; ``filters.r_from_resolution`` picks it from the
encoder's counts per revolution)."""

ModelKind = Literal["fopdt", "dc_motor"]
"""``fopdt``: first order plus dead time on velocity, ``K/(τs+1)·e^(−θs)``.
``dc_motor``: the DC-motor position model ``K/(s(τs+1))`` (ADR-0012)."""


@dataclass(frozen=True)
class Series:
    """One signal over time: ``t`` (s) and ``y`` (SI), the same length."""

    name: str
    t: FloatArray
    y: FloatArray
    unit: str = ""
    """``rad``, ``m``, ``rad/s``, ``m/s``, ``A``, ``1`` (a normalised output)…"""


@dataclass(frozen=True)
class StepMetrics:
    """How a joint answered a step (ADR-0013), measured against ``target``.

    Times are from the step's start (s). ``None`` means "didn't happen": the
    response never reached 90 % (``rise_time``), never peaked past the target
    (``peak_time``), or never stayed in the band (``settling_time``).
    """

    start: float
    """When the step began (s, recording time)."""
    initial: float
    """The value before the step (SI)."""
    target: float
    """The value asked for (SI)."""
    rise_time: float | None
    """From 10 % to 90 % of the step (s)."""
    overshoot: float
    """How far past the target the response went, in % of the step size (0 if it didn't)."""
    peak_time: float | None
    settling_time: float | None
    """When the response entered the ``band`` around the target and stayed there (s)."""
    steady_state_error: float
    """``target`` minus the response's final value (SI)."""
    band: float = 0.02
    """The settling band, a fraction of the step size."""


@dataclass(frozen=True)
class TrackingError:
    """``setpoint − position`` over a stretch of a recording (SI)."""

    rms: float
    max_abs: float
    mean_abs: float
    samples: int


@dataclass(frozen=True)
class ModelFit:
    """A fitted plant model (``analysis/sysid.py``)."""

    model: ModelKind
    params: dict[str, float]
    """``K``, ``tau`` (s) and, for ``fopdt``, ``theta`` (s)."""
    units: dict[str, str]
    """The unit of each parameter, e.g. ``{"K": "rad/s per 1", "tau": "s", "theta": "s"}``."""
    r2: float
    """Coefficient of determination of the simulated response against the data."""
    response: Series
    """The model's simulated output, on the data's time base, for an overlay."""


@dataclass(frozen=True)
class JointTrace:
    """One joint's part of a recording.

    Values are on the **joint side**: the session's mapping
    (``hardware.mapping.ChannelMapping``) applied, as in ``hw.state``, so
    ``pos`` is the joint position (rad or m) and ``vel`` and ``err`` are scaled
    the same way. ``cur`` (A) and ``out`` (the controller output) are as the
    device sends them. ``t`` is the device clock (s), the same length as every
    array in ``fields``.
    """

    joint: str
    device: str
    channel: int
    t: FloatArray
    fields: dict[TelemetryFieldName, FloatArray]
    """Only the fields the device streamed."""
    gains: dict[str, float] = field(default_factory=dict)
    """The channel's gains while recording (``SET_GAINS`` names), if known."""


@dataclass(frozen=True)
class Recording:
    """A stretch of telemetry kept for analysis and CSV (ADR-0012).

    Made by ``hw.record.start`` / ``hw.record.stop`` or ``hw.step``; the
    backend keeps the last 20, each at most 60 s.
    """

    id: str
    started_at: float
    """Wall-clock start (s since the Unix epoch), for the CSV header."""
    rate_hz: dict[str, int]
    """The telemetry rate of each device (device id → Hz)."""
    joints: tuple[JointTrace, ...]
    robot: str | None = None
    firmware: dict[str, str] = field(default_factory=dict)
    """Each device's ``fw`` from ``HELLO_ACK`` (device id → version)."""

    def trace(self, joint: str) -> JointTrace:
        """The trace of one joint. ``KeyError`` if the recording has none."""
        for trace in self.joints:
            if trace.joint == joint:
                return trace
        raise KeyError(joint)
