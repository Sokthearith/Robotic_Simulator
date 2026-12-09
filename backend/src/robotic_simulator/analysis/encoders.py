"""Motor encoder against joint encoder (Phase 7, P7-T23; ADR-0025).

``compare_encoders(t, motor, joint)`` takes one joint's two position signals
on the joint side (rad or m): ``motor`` from the motor encoder through the
mapping, ``joint`` from the joint encoder. With Δ = motor − joint, one least
squares fit

    Δ ≈ a + k · joint + c · s,     s = +1 moving forward, −1 moving back

separates the three things that make them disagree:

- **gear error**: ``k``. The motor turns ``1 + k`` times as far as the
  joint, so the real gear ratio is the configured one × ``(1 + k)``;
- **backlash**: ``2 |c|``, the jump of Δ when the motion reverses (the motor
  turns through the play before the joint follows);
- **drift**: what is left, its mean over the last tenth of the recording
  minus its mean over the first tenth (a slipping belt, a skipping stepper).

``s`` is the direction the motor last moved by more than a small dead band,
so a joint at rest keeps the side of the play it was pushed to. Without a
reversal there is no backlash to see (``None``). Pure numpy.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from robotic_simulator.analysis.step import as_signal
from robotic_simulator.analysis.types import FloatArray

DEADBAND = 1e-4
"""rad (m): a motor move smaller than this doesn't count as a direction."""
EDGE_FRACTION = 0.1
"""The share of the samples at each end averaged for the drift."""


@dataclass(frozen=True)
class EncoderComparison:
    mean: float
    rms: float
    max_abs: float
    """Of Δ = motor − joint."""
    delta: FloatArray
    gear_error: float
    """``k``: the real gear ratio is the configured one × ``(1 + gear_error)``."""
    backlash: float | None
    drift: float


def _directions(motor: FloatArray, deadband: float) -> tuple[FloatArray, FloatArray]:
    """+1 / −1: the way the motor last moved by more than ``deadband`` (0 before it
    did), and how far it has moved since it last turned round."""
    out = np.zeros(len(motor))
    since = np.zeros(len(motor))
    anchor = turn = float(motor[0])
    sign = 0.0
    for k, value in enumerate(motor):
        value = float(value)
        if sign <= 0 and value - anchor > deadband:
            sign, turn = 1.0, anchor
        elif sign >= 0 and anchor - value > deadband:
            sign, turn = -1.0, anchor
        if sign == 0 or (sign > 0) == (value > anchor):
            anchor = value
        out[k] = sign
        since[k] = abs(value - turn)
    return out, since


def _fit(
    j: FloatArray, delta: FloatArray, s: FloatArray | None, use: FloatArray
) -> tuple[float, float, float]:
    """``a, k, c`` of Δ ≈ a + k · joint + c · s over the samples in ``use``."""
    columns = [np.ones(len(j))]
    slope = float(np.ptp(j[use])) > DEADBAND
    if slope:
        columns.append(j)
    if s is not None:
        columns.append(s)
    a = np.column_stack(columns)
    coef, *_ = np.linalg.lstsq(a[use], delta[use], rcond=None)
    k = float(coef[1]) if slope else 0.0
    c = float(coef[-1]) if s is not None else 0.0
    return float(coef[0]), k, c


def compare_encoders(
    t: object, motor: object, joint: object, *, deadband: float = DEADBAND
) -> EncoderComparison:
    """Compare the two encoders of one joint (see the module docstring).

    Right after a reversal the motor turns through the play while the joint
    stands still: those samples belong to neither side of the play, so the fit
    leaves them out (twice: the second time with the play the first fit found).
    """
    _, m, j = as_signal(t, motor, joint, min_samples=3)
    delta = m - j
    s, since = _directions(m, deadband)
    moving = s != 0
    reversal = bool(np.any(s[moving] > 0) and np.any(s[moving] < 0))
    use = moving if moving.sum() >= 3 else np.ones(len(j), dtype=bool)
    a, k, c = _fit(j, delta, s if reversal else None, use)
    if reversal:
        for _ in range(2):
            settled = use & (since > 1.5 * 2 * abs(c) * (1 + abs(k)) + deadband)
            if settled.sum() < 3 or not (np.any(s[settled] > 0) and np.any(s[settled] < 0)):
                break
            a, k, c = _fit(j, delta, s, settled)
    fit = a + k * j + c * s
    residual = delta - fit
    n = max(1, int(len(delta) * EDGE_FRACTION))
    drift = float(np.mean(residual[-n:]) - np.mean(residual[:n]))
    return EncoderComparison(
        mean=float(np.mean(delta)),
        rms=float(np.sqrt(np.mean(delta**2))),
        max_abs=float(np.max(np.abs(delta))),
        delta=delta,
        gear_error=k,
        backlash=2.0 * abs(c) if reversal else None,
        drift=drift,
    )


__all__ = ["EncoderComparison", "compare_encoders"]
