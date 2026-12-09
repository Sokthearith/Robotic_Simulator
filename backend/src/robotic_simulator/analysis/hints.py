"""Tuning hints in plain words from a step's metrics (Phase 7, P7-T23).

``tuning_hints(metrics, gains)`` reads a step response (``hw.step_result``)
and says what to try next, naming the gains the channel really has
(``kp``/``ki``/``kd`` on a PID board, ``pos_gain``/``vel_gain``/
``vel_integrator_gain`` on an ODrive). Rules of thumb, not a tuner: each hint
suggests one small change.
"""

from __future__ import annotations

from collections.abc import Sequence
from typing import Any

OVERSHOOT_HIGH = 10.0
"""% above which overshoot is worth lowering."""
OVERSHOOT_NONE = 1.0
"""% below which there is room for a faster response."""
SSE_FRACTION = 0.02
"""Steady-state error, as a fraction of the step, worth an integral gain."""

_ROLES = {
    "p": ("kp", "pos_gain"),
    "i": ("ki", "vel_integrator_gain"),
    "d": ("kd", "vel_gain"),
}


def _gain(names: Sequence[str], role: str) -> str | None:
    return next((n for n in _ROLES[role] if n in names), None)


def tuning_hints(metrics: Any, gains: Sequence[str]) -> list[str]:
    """Hints for a step with ``metrics`` (``overshoot`` %, ``rise_time``,
    ``settling_time``, ``steady_state_error``, ``initial``, ``target``, ``band``)
    on a channel whose gains are named ``gains``."""
    p, i, d = _gain(gains, "p"), _gain(gains, "i"), _gain(gains, "d")
    if p is None:
        return ["This channel's controller isn't tuned from here: no proportional gain"]
    hints: list[str] = []
    overshoot = float(metrics.overshoot)
    size = abs(float(metrics.target) - float(metrics.initial)) or 1.0
    sse = abs(float(metrics.steady_state_error)) / size
    if metrics.rise_time is None:
        hints.append(
            f"The joint never reached 90 % of the step: raise {p}, "
            "or check that the motor isn't stalled or held"
        )
    if overshoot > OVERSHOOT_HIGH:
        more = f", or raise {d}" if d is not None else ""
        hints.append(f"Overshoot is {overshoot:.0f} %: lower {p} a little{more}")
    if metrics.settling_time is None and metrics.rise_time is not None:
        hints.append(
            f"It doesn't settle inside the {float(metrics.band) * 100:.0f} % band: "
            f"lower {p}" + (f" or raise {d}" if d is not None else "")
        )
    if sse > SSE_FRACTION and metrics.rise_time is not None:
        fix = f"raise {i} a little" if i is not None else f"raise {p} a little"
        hints.append(f"It stops {sse * 100:.0f} % short of the target: {fix}")
    if not hints and overshoot < OVERSHOOT_NONE:
        hints.append(f"No overshoot: you can raise {p} for a faster response")
    if not hints:
        hints.append("The response looks good: small overshoot and it settles")
    return hints


__all__ = ["tuning_hints"]
