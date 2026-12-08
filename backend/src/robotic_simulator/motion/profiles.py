"""Speed profiles: how far along a move (0 to 1) after a fraction of its time.

A move from rest to rest follows one normalised profile ``s(τ)``, ``τ`` and
``s`` both from 0 to 1. Every joint of a move uses the same ``s``, so they
start together, stay on the straight joint-space line and arrive together
(``motion.plan.joint_move``); a linear move uses it for the path parameter.

- ``trapezoid``: constant acceleration for a fraction ``f`` of the time,
  cruise, then constant deceleration for ``f`` (``f = 0.5``: a triangle).
  Peak speed ``1 / (1 - f)``, peak acceleration ``1 / (f (1 - f))``.
- ``quintic``: ``10τ³ - 15τ⁴ + 6τ⁵``; the acceleration is smooth (zero at
  both ends). Peak speed 15/8, peak acceleration 10/√3.

``duration`` picks the shortest time (and, for the trapezoid, the best ``f``)
that keeps every joint within its velocity and acceleration limits.
Pure functions; SI units.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from typing import Literal, NamedTuple

import numpy as np

ProfileKind = Literal["trapezoid", "quintic"]

QUINTIC_PEAK_SPEED = 15.0 / 8.0
QUINTIC_PEAK_ACCEL = 10.0 / math.sqrt(3.0)


class Shape(NamedTuple):
    """A normalised profile: its kind and, for a trapezoid, the ramp fraction ``f``."""

    kind: ProfileKind
    f: float = 0.5

    def s(self, tau: np.ndarray) -> np.ndarray:
        """Position, 0 to 1."""
        t = np.clip(np.asarray(tau, dtype=float), 0.0, 1.0)
        if self.kind == "quintic":
            return t * t * t * (10.0 - 15.0 * t + 6.0 * t * t)
        f = self.f
        k = 1.0 / (2.0 * f * (1.0 - f))
        return np.where(
            t < f,
            k * t * t,
            np.where(t > 1.0 - f, 1.0 - k * (1.0 - t) ** 2, (t - f / 2.0) / (1.0 - f)),
        )

    def ds(self, tau: np.ndarray) -> np.ndarray:
        """Speed, ds/dτ."""
        t = np.clip(np.asarray(tau, dtype=float), 0.0, 1.0)
        if self.kind == "quintic":
            return 30.0 * t * t * (1.0 - t) ** 2
        f = self.f
        k = 1.0 / (f * (1.0 - f))
        return np.where(t < f, k * t, np.where(t > 1.0 - f, k * (1.0 - t), 1.0 / (1.0 - f)))

    def dds(self, tau: np.ndarray) -> np.ndarray:
        """Acceleration, d²s/dτ²."""
        t = np.clip(np.asarray(tau, dtype=float), 0.0, 1.0)
        if self.kind == "quintic":
            return 60.0 * t * (1.0 - t) * (1.0 - 2.0 * t)
        k = 1.0 / (self.f * (1.0 - self.f))
        return np.where(t < self.f, k, np.where(t > 1.0 - self.f, -k, 0.0))

    @property
    def peak_speed(self) -> float:
        return QUINTIC_PEAK_SPEED if self.kind == "quintic" else 1.0 / (1.0 - self.f)

    @property
    def peak_accel(self) -> float:
        return QUINTIC_PEAK_ACCEL if self.kind == "quintic" else 1.0 / (self.f * (1.0 - self.f))


def duration(
    kind: ProfileKind,
    spans: Sequence[float],
    velocities: Sequence[float],
    accelerations: Sequence[float],
) -> tuple[float, Shape]:
    """The shortest move time and its shape for joints that each move ``spans[j]``
    (in units of the path parameter: ``|Δq|`` for a joint move) at most at
    ``velocities[j]`` and ``accelerations[j]`` (all > 0).

    Only the two worst ratios matter: ``A = max span/v`` and ``B = max span/a``.
    Quintic: ``T = max(15/8 A, sqrt(10/√3 B))``. Trapezoid: the speed bound
    ``A / (1 - f)`` grows with ``f`` and the acceleration bound
    ``sqrt(B / (f (1 - f)))`` falls, so the best ``f`` makes them equal:
    ``f = B / (A² + B)``, capped at 0.5 (a triangle, ``T = 2 sqrt(B)``). For one
    joint this is the textbook trapezoid, ``T = d/v + v/a``.
    """
    a_ratio = max((abs(d) / v for d, v in zip(spans, velocities, strict=True)), default=0.0)
    b_ratio = max((abs(d) / a for d, a in zip(spans, accelerations, strict=True)), default=0.0)
    if a_ratio <= 0.0 and b_ratio <= 0.0:
        return 0.0, Shape(kind)
    if kind == "quintic":
        t = max(QUINTIC_PEAK_SPEED * a_ratio, math.sqrt(QUINTIC_PEAK_ACCEL * b_ratio))
        return t, Shape("quintic")
    f = b_ratio / (a_ratio * a_ratio + b_ratio)
    if f >= 0.5:
        return 2.0 * math.sqrt(b_ratio), Shape("trapezoid", 0.5)
    return a_ratio / (1.0 - f), Shape("trapezoid", f)
