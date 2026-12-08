"""Planned moves: joint values sampled in time, from rest to rest.

- ``joint_move``: every joint on one profile (``profiles``), so the joints
  stay on the straight joint-space line and arrive together; the duration is
  the shortest that keeps each joint within ``speed`` × its velocity limit
  and ``speed²`` × its acceleration limit (so 50 % plays the same move at
  half speed, in twice the time).
- ``linear_move``: the tool on a straight line. IK every 5 mm or 2° (the
  previous solution, plus the joint move's share, as the seed), the
  orientation by slerp (robots with ``ik.orientation: full``); joint values
  between two solutions are interpolated. The path parameter follows the
  profile, timed so no joint goes faster than its limits allow. A line that
  leaves the reachable space, hits a joint limit or flips the arm (a
  singularity) gives a ``LinearFailure`` with the reason and the distance
  done; never NaN.
- ``hold`` (a dwell) and ``concat`` build one timeline from several moves.

A ``Plan`` is sampled every ``SAMPLE_DT`` (both ends included) with each
joint's position and speed; ``Plan.sample`` interpolates between samples.
Pure functions; SI units, Z-up (ADR-0002).
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from robotic_simulator.collision import PRISMATIC_STEP, REVOLUTE_STEP
from robotic_simulator.joints.simulated import DEFAULT_VELOCITY
from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.kinematics.ik import (
    IkError,
    joint_bounds,
    rotation_error,
    solve_ik,
)
from robotic_simulator.model.robot import Joint, RobotModel
from robotic_simulator.motion.profiles import ProfileKind, duration

SAMPLE_DT = 0.01
"""s between two samples of a plan (100 Hz; playback interpolates)."""
DEFAULT_ACCEL_TIME = 0.25
"""s a joint without ``limits.acceleration`` takes to reach its velocity limit."""
LINEAR_STEP = 0.005
"""m of tool travel between two IK solutions of a linear move."""
LINEAR_TURN = math.radians(2.0)
"""rad of tool rotation between two IK solutions of a linear move."""
FLIP_ANGLE = 0.35
"""rad: a revolute joint turning more than this between two IK solutions 5 mm
apart means the arm flipped to another solution (a singularity)."""
FLIP_LENGTH = 0.05
"""m: the same for a prismatic joint."""
_AT_LIMIT = 1e-9


def velocity_limit(joint: Joint) -> float:
    """rad/s or m/s: ``limits.velocity``, or the simulator's default."""
    if joint.limits.velocity is not None and joint.limits.velocity > 0:
        return joint.limits.velocity
    return DEFAULT_VELOCITY["linear" if joint.type == "prismatic" else "angular"]


def acceleration_limit(joint: Joint) -> float:
    """rad/s² or m/s²: ``limits.acceleration``, or full speed in ``DEFAULT_ACCEL_TIME``."""
    if joint.limits.acceleration is not None and joint.limits.acceleration > 0:
        return joint.limits.acceleration
    return velocity_limit(joint) / DEFAULT_ACCEL_TIME


def motion_limits(model: RobotModel, speed: float = 1.0) -> tuple[np.ndarray, np.ndarray]:
    """Each moving joint's velocity limit × ``speed`` and acceleration limit × ``speed²``
    (0 < speed ≤ 1): the same move, ``1 / speed`` times slower."""
    if not 0.0 < speed <= 1.0:
        raise ValueError(f"speed must be in (0, 1], got {speed}")
    joints = model.moving_joints
    v = np.array([velocity_limit(j) for j in joints]) * speed
    a = np.array([acceleration_limit(j) for j in joints]) * speed * speed
    return v, a


@dataclass(frozen=True)
class Plan:
    """Joint positions and speeds at times ``t`` (s from the start, increasing)."""

    t: np.ndarray
    """(N,)"""
    q: np.ndarray
    """(N, J)"""
    qd: np.ndarray
    """(N, J)"""

    @property
    def duration(self) -> float:
        return float(self.t[-1])

    @property
    def end(self) -> tuple[float, ...]:
        return tuple(float(v) for v in self.q[-1])

    def sample(self, t: float) -> tuple[np.ndarray, np.ndarray]:
        """Position and speed at ``t``, linear between samples (held at both ends)."""
        if len(self.t) == 1 or t <= 0.0:
            return self.q[0].copy(), self.qd[0].copy()
        if t >= self.duration:
            return self.q[-1].copy(), self.qd[-1].copy()
        i = int(np.searchsorted(self.t, t, side="right")) - 1
        i = min(max(i, 0), len(self.t) - 2)
        w = (t - self.t[i]) / (self.t[i + 1] - self.t[i])
        return (
            self.q[i] + w * (self.q[i + 1] - self.q[i]),
            self.qd[i] + w * (self.qd[i + 1] - self.qd[i]),
        )


@dataclass(frozen=True)
class LinearFailure:
    """A linear move that can't be made: why, and how far it got (m)."""

    reason: str
    done: float


def _times(total: float) -> np.ndarray:
    n = max(1, math.ceil(total / SAMPLE_DT - 1e-9))
    t = np.linspace(0.0, total, n + 1)
    t[-1] = total
    return t


def _check_vector(model: RobotModel, q: Sequence[float], what: str) -> np.ndarray:
    out = np.asarray(q, dtype=float)
    n = len(model.joint_order)
    if out.shape != (n,) or not np.all(np.isfinite(out)):
        raise ValueError(f"{what} must be {n} finite joint values, got {list(q)!r}")
    return out


def still(q: Sequence[float]) -> Plan:
    """No motion: one sample at ``q``."""
    a = np.asarray(q, dtype=float)
    return Plan(np.zeros(1), a[None, :].copy(), np.zeros((1, len(a))))


def hold(q: Sequence[float], seconds: float) -> Plan:
    """Stay at ``q`` for ``seconds`` (a dwell)."""
    a = np.asarray(q, dtype=float)
    if seconds <= 0.0:
        return still(a)
    return Plan(np.array([0.0, seconds]), np.stack([a, a]), np.zeros((2, len(a))))


def joint_move(
    model: RobotModel,
    q_from: Sequence[float],
    q_to: Sequence[float],
    speed: float = 1.0,
    profile: ProfileKind = "trapezoid",
) -> Plan:
    """Every joint from ``q_from`` to ``q_to`` on one profile: they arrive together."""
    a = _check_vector(model, q_from, "the start")
    b = _check_vector(model, q_to, "the target")
    v, acc = motion_limits(model, speed)
    delta = b - a
    total, shape = duration(profile, np.abs(delta), v, acc)
    if total <= 0.0:
        return still(b)
    t = _times(total)
    tau = t / total
    q = a + shape.s(tau)[:, None] * delta
    q[-1] = b
    qd = (shape.ds(tau) / total)[:, None] * delta
    return Plan(t, q, qd)


def _rotate(axis_angle: np.ndarray) -> np.ndarray:
    """Rotation matrix of a rotation vector (Rodrigues)."""
    angle = float(np.linalg.norm(axis_angle))
    if angle < 1e-12:
        return np.eye(3)
    k = axis_angle / angle
    kx = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + math.sin(angle) * kx + (1.0 - math.cos(angle)) * (kx @ kx)


def rpy_from_rotation(r: np.ndarray) -> tuple[float, float, float]:
    """URDF roll-pitch-yaw of ``r`` (the inverse of ``kinematics.ik.rotation_from_rpy``)."""
    pitch = math.asin(max(-1.0, min(1.0, -float(r[2, 0]))))
    if abs(math.cos(pitch)) < 1e-9:  # gimbal lock: put it all in yaw
        return 0.0, pitch, math.atan2(-float(r[0, 1]), float(r[1, 1]))
    return (
        math.atan2(float(r[2, 1]), float(r[2, 2])),
        pitch,
        math.atan2(float(r[1, 0]), float(r[0, 0])),
    )


def linear_move(
    model: RobotModel,
    q_from: Sequence[float],
    q_to: Sequence[float],
    ee: str | None = None,
    speed: float = 1.0,
    profile: ProfileKind = "trapezoid",
) -> Plan | LinearFailure:
    """The tool ``ee`` (default: the first) on a straight line from its pose at
    ``q_from`` to its pose at ``q_to``. The last joint values are the IK
    solution at the end of the line: the same tool pose as ``q_to``, usually
    the same joint values."""
    a = _check_vector(model, q_from, "the start")
    b = _check_vector(model, q_to, "the target")
    names = [e.name for e in model.end_effectors]
    if not names:
        return LinearFailure(f"'{model.name}' has no end effector to move in a line", 0.0)
    ee = ee or names[0]
    if ee not in names:
        return LinearFailure(f"'{model.name}' has no end effector '{ee}'", 0.0)
    start = forward_kinematics(model, a).end_effectors[ee]
    goal = forward_kinematics(model, b).end_effectors[ee]
    p0, p1 = start[:3, 3].copy(), goal[:3, 3].copy()
    full = model.ik.orientation == "full"
    turn = rotation_error(start[:3, :3], goal[:3, :3]) if full else np.zeros(3)
    length = float(np.linalg.norm(p1 - p0))
    steps = max(
        1,
        math.ceil(length / LINEAR_STEP - 1e-9),
        math.ceil(float(np.linalg.norm(turn)) / LINEAR_TURN - 1e-9),
    )
    lower, upper = joint_bounds(model)
    joints = model.moving_joints
    flip = np.array([FLIP_LENGTH if j.type == "prismatic" else FLIP_ANGLE for j in joints])
    share = (b - a) / steps
    knots = [a]
    for k in range(1, steps + 1):
        u = k / steps
        done = (k - 1) / steps * length
        rpy = rpy_from_rotation(_rotate(u * turn) @ start[:3, :3]) if full else None
        try:
            res = solve_ik(model, p0 + u * (p1 - p0), knots[-1] + share, ee, target_rpy=rpy)
        except IkError as exc:
            return LinearFailure(f"IK can't be used for this robot: {exc}", done)
        q = np.asarray(res.q, dtype=float)
        if not np.all(np.isfinite(q)):
            return LinearFailure(f"IK gave no answer at {done:.3f} m along the line", done)
        if not res.ok or res.clamped:
            at = [
                j.name
                for j, v, lo, hi in zip(joints, q, lower, upper, strict=True)
                if v <= lo + _AT_LIMIT or v >= hi - _AT_LIMIT
            ]
            if at:
                why = f"joint '{at[0]}' reaches its limit at {done:.3f} m along the line"
            elif res.clamped and res.ok:
                why = f"the line enters a keep-out zone at {done:.3f} m"
            else:
                why = (
                    f"the line leaves the reachable space at {done:.3f} m "
                    f"({res.error_m * 1000:.1f} mm off)"
                )
            return LinearFailure(why, done)
        if np.any(np.abs(q - knots[-1]) > flip):
            return LinearFailure(
                f"the arm would flip near {done:.3f} m along the line (a singularity)", done
            )
        knots.append(q)
    qs = np.stack(knots)
    slopes = np.diff(qs, axis=0) * steps  # dq/du on each piece
    v, acc = motion_limits(model, speed)
    span = np.max(np.abs(slopes), axis=0)
    total, shape = duration(profile, span, v, acc)
    if total <= 0.0:
        return still(qs[-1])
    t = _times(total)
    tau = t / total
    u = shape.s(tau) * steps
    i = np.minimum(np.floor(u).astype(int), steps - 1)
    w = (u - i)[:, None]
    q = qs[i] + w * (qs[i + 1] - qs[i])
    q[-1] = qs[-1]
    qd = slopes[i] * (shape.ds(tau) / total)[:, None]
    return Plan(t, q, qd)


def concat(plans: Sequence[Plan]) -> Plan:
    """One timeline: each plan starts where the previous one ends (in time and pose)."""
    if not plans:
        raise ValueError("nothing to join")
    ts, qs, qds = [plans[0].t], [plans[0].q], [plans[0].qd]
    offset = plans[0].duration
    for p in plans[1:]:
        if len(p.t) > 1:  # its first sample is the previous end
            ts.append(p.t[1:] + offset)
            qs.append(p.q[1:])
            qds.append(p.qd[1:])
        offset += p.duration
    return Plan(np.concatenate(ts), np.concatenate(qs), np.concatenate(qds))


def collision_samples(model: RobotModel, plan: Plan) -> tuple[np.ndarray, np.ndarray]:
    """``(t, q)``: the plan's samples, with poses added between two samples where
    a joint moves more than 2° (2 mm), as the path check expects."""
    step = np.array(
        [PRISMATIC_STEP if j.type == "prismatic" else REVOLUTE_STEP for j in model.moving_joints]
    )
    if len(plan.t) == 1:
        return plan.t.copy(), plan.q.copy()
    moves = np.abs(np.diff(plan.q, axis=0)) / step
    count = np.maximum(1, np.ceil(np.max(moves, axis=1) - 1e-9).astype(int))
    piece = np.repeat(np.arange(len(count)), count)
    first = np.cumsum(count) - count
    w = ((np.arange(int(count.sum())) - first[piece]) / count[piece])[:, None]
    q = plan.q[piece] + w * (plan.q[piece + 1] - plan.q[piece])
    t = plan.t[piece] + w[:, 0] * (plan.t[piece + 1] - plan.t[piece])
    return np.append(t, plan.t[-1]), np.vstack([q, plan.q[-1:]])
