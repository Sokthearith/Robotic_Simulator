"""Simulated joints that move at a believable speed.

A command doesn't teleport the robot. All joints start together, move in a
straight line in joint space and arrive together; the slowest joint (relative
to its velocity limit) sets the duration. A new command while moving starts a
new straight line from wherever the joints are at that moment.

Joints without a ``limits.velocity`` in the robot file use
``DEFAULT_VELOCITY``. Acceleration limits are not simulated yet (moves start
and stop at full speed).
"""

from __future__ import annotations

import math
import time
from collections.abc import Callable, Sequence

from robotic_simulator.joints.source import JointState, JointStateSource
from robotic_simulator.model.robot import Joint, RobotModel

DEFAULT_VELOCITY = {"angular": math.radians(180.0), "linear": 0.25}
"""rad/s for revolute and continuous joints, m/s for prismatic ones."""


def _velocity(joint: Joint) -> float:
    if joint.limits.velocity is not None and joint.limits.velocity > 0:
        return joint.limits.velocity
    return DEFAULT_VELOCITY["linear" if joint.type == "prismatic" else "angular"]


def clamp_to_limits(model: RobotModel, q: Sequence[float]) -> tuple[float, ...]:
    """Clamp each value into its joint's [lower, upper]; unlimited joints pass through."""
    out = []
    for joint, value in zip(model.moving_joints, q, strict=True):
        lo, hi = joint.limits.lower, joint.limits.upper
        if lo is not None:
            value = max(lo, value)
        if hi is not None:
            value = min(hi, value)
        out.append(float(value))
    return tuple(out)


class SimulatedJoints(JointStateSource):
    """Starts at ``q0`` (default: the model's home pose). ``clock`` returns seconds."""

    kind = "simulated"

    def __init__(
        self,
        model: RobotModel,
        clock: Callable[[], float] = time.monotonic,
        q0: Sequence[float] | None = None,
    ) -> None:
        self._model = model
        self._clock = clock
        self._vmax = tuple(_velocity(j) for j in model.moving_joints)
        start = clamp_to_limits(model, model.home if q0 is None else q0)
        self._from = start
        self._to = start
        self._t0 = clock()
        self._duration = 0.0

    def _progress(self, now: float) -> float:
        if self._duration <= 0.0:
            return 1.0
        return min(1.0, max(0.0, (now - self._t0) / self._duration))

    def _position(self, now: float) -> tuple[float, ...]:
        u = self._progress(now)
        if u >= 1.0:
            return self._to
        return tuple(a + (b - a) * u for a, b in zip(self._from, self._to, strict=True))

    def command(
        self, q: Sequence[float], qd_max: Sequence[float] | None = None
    ) -> tuple[float, ...]:
        n = len(self._vmax)
        if len(q) != n or (qd_max is not None and len(qd_max) != n):
            raise ValueError(f"expected {n} joint values")
        vmax = self._vmax
        if qd_max is not None:
            vmax = tuple(min(v, cap) for v, cap in zip(vmax, qd_max, strict=True))
            if any(v <= 0 for v in vmax):
                raise ValueError("qd_max must be positive")
        now = self._clock()
        target = clamp_to_limits(self._model, q)
        start = self._position(now)
        self._from, self._to, self._t0 = start, target, now
        self._duration = max(
            (abs(b - a) / v for a, b, v in zip(start, target, vmax, strict=True)), default=0.0
        )
        return target

    def read(self) -> JointState:
        now = self._clock()
        q = self._position(now)
        if self._progress(now) < 1.0:
            qd = tuple((b - a) / self._duration for a, b in zip(self._from, self._to, strict=True))
        else:
            qd = (0.0,) * len(q)
        return JointState(t=now, q=q, qd=qd, q_cmd=self._to)

    def stop(self) -> None:
        now = self._clock()
        here = self._position(now)
        self._from = self._to = here
        self._t0 = now
        self._duration = 0.0
