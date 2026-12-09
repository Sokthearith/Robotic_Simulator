"""Step response metrics (Phase 5, P5-T2; ADR-0013).

``step_metrics(t, y, target, start)`` measures how a signal answered a step
from its value at ``start`` to ``target``: rise time (10 % to 90 %),
overshoot, peak time, settling time (2 % band) and steady-state error, all
against the closed-form definitions. Crossing times are linearly
interpolated between samples, so they are better than one sample.

Pure numpy: arrays in SI units in, a ``StepMetrics`` out. The array checks
shared by the analysis modules live here too (``as_signal``).
"""

from __future__ import annotations

import math

import numpy as np

from robotic_simulator.analysis.types import FloatArray, StepMetrics

FINAL_FRACTION = 0.05
"""The response's final value is the mean of this last fraction of the samples
after the step (at least one sample), so a little noise doesn't decide the
steady-state error."""


def as_signal(t: object, *ys: object, min_samples: int = 2) -> tuple[FloatArray, ...]:
    """``t`` and each ``y`` as 1-D float arrays of one length, ``t`` strictly
    increasing and every value finite. ``ValueError`` with a plain reason
    otherwise."""
    tt = np.asarray(t, dtype=np.float64)
    out = [tt]
    if tt.ndim != 1:
        raise ValueError(f"t must be one-dimensional, got shape {tt.shape}")
    if len(tt) < min_samples:
        raise ValueError(f"need at least {min_samples} samples, got {len(tt)}")
    for k, y in enumerate(ys):
        yy = np.asarray(y, dtype=np.float64)
        if yy.shape != tt.shape:
            raise ValueError(f"signal {k + 1} has shape {yy.shape}, but t has {tt.shape}")
        out.append(yy)
    if not all(np.all(np.isfinite(a)) for a in out):
        raise ValueError("the data has missing or infinite values")
    if np.any(np.diff(tt) <= 0):
        raise ValueError("the times must be strictly increasing")
    return tuple(out)


def _first_crossing(t: FloatArray, x: FloatArray, level: float) -> float | None:
    """The first time ``x`` reaches ``level`` (from below), interpolated; None if never."""
    above = np.nonzero(x >= level)[0]
    if not len(above):
        return None
    k = int(above[0])
    if k == 0:
        return float(t[0])
    x0, x1 = x[k - 1], x[k]
    return float(t[k - 1] + (level - x0) / (x1 - x0) * (t[k] - t[k - 1]))


def step_metrics(
    t: object,
    y: object,
    target: float,
    start: float,
    *,
    band: float = 0.02,
) -> StepMetrics:
    """How ``y`` answered a step to ``target`` that began at ``start`` (s).

    ``initial`` is the last sample at or before ``start``: the value held
    when the step was asked for (interpolating would mix in the response
    when ``start`` falls between samples). On the response normalised so the
    step goes from 0 to 1:

    - **rise time**: from the first time it reaches 0.1 to the first time it
      reaches 0.9; None if it never reaches 0.9.
    - **overshoot**: how far its highest point goes past 1, in % (0 if it
      doesn't); **peak time**: when, from ``start``, or None without overshoot.
    - **settling time**: from ``start`` until it enters the band ``1 ± band``
      for good; None if it is outside the band at the end, or came back
      into it only within the last ``FINAL_FRACTION`` of the samples (too
      little data to say it stays: an oscillation that just passes through).
    - **steady-state error**: ``target`` minus the final value (the mean of
      the last ``FINAL_FRACTION`` of the samples), in the signal's units.

    ``ValueError`` for a zero step, a ``band`` outside (0, 1), a ``start``
    before the first sample or after the last, or bad arrays (``as_signal``).
    """
    tt, yy = as_signal(t, y)
    target = float(target)
    start = float(start)
    if not (math.isfinite(target) and math.isfinite(start)):
        raise ValueError("the target and the start time must be finite numbers")
    if not 0.0 < band < 1.0:
        raise ValueError(f"the band is a fraction of the step, between 0 and 1, got {band}")
    if start >= tt[-1]:
        raise ValueError("the step starts after the last sample: nothing to measure")
    if start < tt[0]:
        raise ValueError("the step starts before the first sample: its starting value is unknown")
    initial = float(yy[int(np.searchsorted(tt, start, side="right")) - 1])
    size = target - initial
    if size == 0.0:
        raise ValueError("the target equals the starting value: there is no step to measure")

    after = tt > start
    ts = np.concatenate(([start], tt[after])) - start  # time from the step
    x = (np.concatenate(([initial], yy[after])) - initial) / size  # 0 -> 1

    t10 = _first_crossing(ts, x, 0.1)
    t90 = _first_crossing(ts, x, 0.9)
    rise = None if t10 is None or t90 is None else t90 - t10

    k_peak = int(np.argmax(x))
    overshoot = max(0.0, float(x[k_peak]) - 1.0) * 100.0
    peak = float(ts[k_peak]) if overshoot > 0.0 else None

    tail = yy[after]
    n_final = max(1, int(round(len(tail) * FINAL_FRACTION)))

    outside = np.nonzero(np.abs(x - 1.0) > band)[0]
    if not len(outside):
        settling: float | None = 0.0
    elif outside[-1] >= len(x) - 1 - n_final:
        settling = None
    else:
        # It leaves the band for the last time between samples k and k + 1:
        # interpolate where |x - 1| comes back to the band edge.
        k = int(outside[-1])
        edge = 1.0 + band if x[k] > 1.0 else 1.0 - band
        x0, x1 = x[k], x[k + 1]
        settling = float(ts[k] + (edge - x0) / (x1 - x0) * (ts[k + 1] - ts[k]))

    final = float(np.mean(tail[-n_final:]))

    return StepMetrics(
        start=start,
        initial=initial,
        target=target,
        rise_time=rise,
        overshoot=overshoot,
        peak_time=peak,
        settling_time=settling,
        steady_state_error=target - final,
        band=band,
    )


def iae(t: object, y: object, target: float, start: float) -> float:
    """The integral of the absolute error, ∫|target − y| dt from ``start`` to the
    last sample (trapezoids; Phase 7, P7-T23). The units of ``y`` times seconds."""
    tt, yy = as_signal(t, y)
    after = tt >= start
    if after.sum() < 2:
        return 0.0
    err = np.abs(float(target) - yy[after])
    ts = tt[after]
    return float(np.sum((err[1:] + err[:-1]) * np.diff(ts)) / 2.0)


__all__ = ["FINAL_FRACTION", "as_signal", "iae", "step_metrics"]
