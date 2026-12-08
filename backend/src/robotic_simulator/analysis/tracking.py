"""Tracking error (Phase 5, P5-T2).

``tracking_error(t, setpoint, position)``: how far the position stayed from
the setpoint over a stretch of a recording. The device's setpoint is
``pos + err`` (the recording's ``target`` column, ADR-0012), so this is the
RMS, largest and mean absolute ``err`` in practice, but any two signals on
one time base work.
"""

from __future__ import annotations

import numpy as np

from robotic_simulator.analysis.step import as_signal
from robotic_simulator.analysis.types import TrackingError


def tracking_error(t: object, setpoint: object, position: object) -> TrackingError:
    """``setpoint − position``: RMS, largest absolute and mean absolute value (SI).

    Averaged over the samples, not weighted by time: right for telemetry at
    a steady rate (``t`` is checked, not used).

    ``ValueError`` with a plain reason for arrays of different lengths, missing
    values, times that don't increase, or no samples.
    """
    _, sp, pos = as_signal(t, setpoint, position, min_samples=1)
    e = sp - pos
    a = np.abs(e)
    return TrackingError(
        rms=float(np.sqrt(np.mean(e * e))),
        max_abs=float(np.max(a)),
        mean_abs=float(np.mean(a)),
        samples=len(e),
    )


__all__ = ["tracking_error"]
