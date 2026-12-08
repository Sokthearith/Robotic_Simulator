"""Simulated joints that move at a believable speed.

A command doesn't teleport the robot. All joints start together, move in a
straight line in joint space and arrive together; the slowest joint (relative
to its velocity limit) sets the duration. A new command while moving starts a
new straight line from wherever the joints are at that moment.

Joints without a ``limits.velocity`` in the robot file use
``DEFAULT_VELOCITY``. Acceleration limits are not simulated for a single
command (moves start and stop at full speed).

**Playing a plan** (Phase 7, ADR-0030). ``play`` follows a planned motion
(``motion.Plan``: times, positions and speeds, with the acceleration limits
and the profile built in), interpolated at whatever rate the state is read
(the stream reads it at 60 Hz), ``rate`` times real time. A ``command`` or
``stop`` ends it where the joints are; at its end the joints rest there.
"""

from __future__ import annotations

import math
import time
from collections.abc import Callable, Sequence
from typing import Any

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
        self._plan: Any = None
        """The plan playing (``motion.Plan``), or None."""
        self._plan_t0 = 0.0
        self._rate = 1.0

    # ---- playing a plan -----------------------------------------------------------

    @property
    def playing(self) -> Any:
        """The plan being played (``motion.Plan``), or None (finished, stopped, never)."""
        if self._plan is not None and self._plan_time(self._clock()) >= self._plan.duration:
            self._settle(self._clock())
        return self._plan

    def play(self, plan: Any, rate: float = 1.0, t0: float | None = None) -> None:
        """Follow ``plan`` (``motion.Plan``) from ``t0`` (default: now) at ``rate`` × real time.

        The plan starts where the joints are (the caller plans it from there).
        """
        if rate <= 0.0:
            raise ValueError("rate must be positive")
        if plan.q.shape[1] != len(self._vmax):
            raise ValueError(f"expected {len(self._vmax)} joint values")
        self._plan, self._rate = plan, rate
        self._plan_t0 = self._clock() if t0 is None else t0
        self._duration = 0.0

    def _plan_time(self, now: float) -> float:
        return (now - self._plan_t0) * self._rate

    def _settle(self, now: float) -> None:
        """The plan is over (or interrupted): rest where it got to."""
        here = tuple(float(v) for v in self._plan.sample(self._plan_time(now))[0])
        self._plan = None
        self._from = self._to = here
        self._t0 = now
        self._duration = 0.0

    def _progress(self, now: float) -> float:
        if self._duration <= 0.0:
            return 1.0
        return min(1.0, max(0.0, (now - self._t0) / self._duration))

    def _position(self, now: float) -> tuple[float, ...]:
        if self._plan is not None:
            return tuple(float(v) for v in self._plan.sample(self._plan_time(now))[0])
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
        self._plan = None
        self._from, self._to, self._t0 = start, target, now
        self._duration = max(
            (abs(b - a) / v for a, b, v in zip(start, target, vmax, strict=True)), default=0.0
        )
        return target

    def read(self) -> JointState:
        now = self._clock()
        plan = self._plan
        if plan is not None:
            at = self._plan_time(now)
            if at < plan.duration:
                q_now, qd_now = plan.sample(at)
                return JointState(
                    t=now,
                    q=tuple(float(v) for v in q_now),
                    qd=tuple(float(v) * self._rate for v in qd_now),
                    q_cmd=plan.end,
                )
            self._settle(now)
        q = self._position(now)
        if self._progress(now) < 1.0:
            qd = tuple((b - a) / self._duration for a, b in zip(self._from, self._to, strict=True))
        else:
            qd = (0.0,) * len(q)
        return JointState(t=now, q=q, qd=qd, q_cmd=self._to)

    def stop(self) -> None:
        now = self._clock()
        here = self._position(now)
        self._plan = None
        self._from = self._to = here
        self._t0 = now
        self._duration = 0.0
