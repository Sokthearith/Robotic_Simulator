"""Generic forward kinematics: walk the robot tree, one 4x4 per link.

Works for any ``RobotModel``: serial or branched, with revolute, continuous,
prismatic and fixed joints. Frames are Z-up and units SI (ADR-0002).

For every joint, the child link frame is

    T_child = T_parent · origin(xyz, rpy) · motion(q)

where ``motion`` is a rotation about ``axis`` by ``q`` (revolute, continuous),
a translation ``axis · q`` (prismatic) or nothing (fixed). ``rpy`` is URDF's
fixed-axis roll-pitch-yaw: ``R = Rz(yaw) · Ry(pitch) · Rx(roll)``.

The functions are pure. The constant part of each step (the origin matrices
and the walk order) is computed once per model and cached; models are
immutable, so the cache can never go stale.
"""

from __future__ import annotations

import math
import weakref
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Literal

import numpy as np

from robotic_simulator.model.robot import Origin, RobotModel

MovingJointType = Literal["revolute", "continuous", "prismatic"]


@dataclass(frozen=True)
class JointFrame:
    """A moving joint, in world coordinates, at the joint vector the FK ran for."""

    name: str
    type: MovingJointType
    origin: np.ndarray
    """(3,) world position of the joint frame: the point the axis passes through.

    For a prismatic joint this is the frame before the slide, fixed to the
    parent link."""
    axis: np.ndarray
    """(3,) unit joint axis in world coordinates."""


@dataclass(frozen=True)
class FkResult:
    """Read-only arrays; copy one before changing it."""

    links: dict[str, np.ndarray]
    """Link name -> (4, 4) world transform of the link frame."""
    end_effectors: dict[str, np.ndarray]
    """End-effector name -> (4, 4) world transform of the TCP frame."""
    joints: tuple[JointFrame, ...]
    """The moving joints, in ``model.joint_order``."""


def forward_kinematics(model: RobotModel, q: Sequence[float]) -> FkResult:
    """World transform of every link and end effector for the joint vector ``q``.

    ``q`` is in ``model.joint_order`` and SI units (rad, m). It is not clamped
    to the joint limits: that is the caller's job.

    Raises ``ValueError`` if ``q`` has the wrong length or is not finite.
    """
    plan = _plan(model)
    qv = _joint_vector(plan, q).tolist()
    links: dict[str, np.ndarray] = {plan.base_link: _IDENTITY}
    frames: list[JointFrame | None] = [None] * plan.n
    for step in plan.steps:
        t_joint = links[step.parent] @ step.origin
        if step.index is None:  # fixed
            t_child = t_joint
        else:
            t_child = _frozen(t_joint @ _motion(step, qv[step.index]))
            frames[step.index] = JointFrame(
                name=step.name,
                type=step.type,  # type: ignore[arg-type]
                origin=_frozen(t_joint[:3, 3].copy()),
                axis=_frozen(t_joint[:3, :3] @ step.axis),
            )
        _frozen(t_joint)
        links[step.child] = t_child
    end_effectors = {ee.name: _frozen(links[ee.parent] @ ee.origin) for ee in plan.end_effectors}
    return FkResult(links=links, end_effectors=end_effectors, joints=tuple(frames))  # type: ignore[arg-type]


def supporting_joints(model: RobotModel, link: str) -> tuple[int, ...]:
    """Indices (into ``model.joint_order``) of the moving joints that move ``link``.

    These are the joints on the path from the base link to ``link``, base
    first. Joints on other branches don't move it, so their Jacobian columns
    are zero.
    """
    try:
        return _plan(model).supporting[link]
    except KeyError:
        raise ValueError(f"robot '{model.name}' has no link '{link}'") from None


def origin_transform(origin: Origin) -> np.ndarray:
    """The (4, 4) transform of an ``origin`` block (xyz, URDF rpy)."""
    roll, pitch, yaw = origin.rpy
    t = np.eye(4)
    t[:3, :3] = (
        _axis_angle((0.0, 0.0, 1.0), yaw)
        @ _axis_angle((0.0, 1.0, 0.0), pitch)
        @ _axis_angle((1.0, 0.0, 0.0), roll)
    )
    t[:3, 3] = origin.xyz
    return t


# ---------------------------------------------------------------------------
# Internals
# ---------------------------------------------------------------------------
_IDENTITY = np.eye(4)
_IDENTITY.flags.writeable = False


def _frozen(a: np.ndarray) -> np.ndarray:
    a.flags.writeable = False
    return a


def _motion(step: _Step, value: float) -> np.ndarray:
    """The (4, 4) joint motion: a turn about, or a slide along, the joint axis."""
    x, y, z = step.axis_xyz
    if step.type == "prismatic":
        return np.array(
            (
                1.0, 0.0, 0.0, x * value,
                0.0, 1.0, 0.0, y * value,
                0.0, 0.0, 1.0, z * value,
                0.0, 0.0, 0.0, 1.0,
            )
        ).reshape(4, 4)  # fmt: skip
    c, s = math.cos(value), math.sin(value)
    t = 1.0 - c
    return np.array(
        (
            t * x * x + c, t * x * y - s * z, t * x * z + s * y, 0.0,
            t * x * y + s * z, t * y * y + c, t * y * z - s * x, 0.0,
            t * x * z - s * y, t * y * z + s * x, t * z * z + c, 0.0,
            0.0, 0.0, 0.0, 1.0,
        )
    ).reshape(4, 4)  # fmt: skip


def _axis_angle(axis: tuple[float, float, float], angle: float) -> np.ndarray:
    """Rodrigues: the 3x3 rotation by ``angle`` about the unit vector ``axis``."""
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    t = 1.0 - c
    # A flat tuple then reshape: measurably faster than nested lists.
    return np.array(
        (
            t * x * x + c, t * x * y - s * z, t * x * z + s * y,
            t * x * y + s * z, t * y * y + c, t * y * z - s * x,
            t * x * z - s * y, t * y * z + s * x, t * z * z + c,
        )
    ).reshape(3, 3)  # fmt: skip


@dataclass(frozen=True)
class _Step:
    name: str
    type: str
    parent: str
    child: str
    origin: np.ndarray  # (4, 4)
    axis: np.ndarray  # (3,) unit, in the joint frame
    axis_xyz: tuple[float, float, float]  # the same, as floats (faster to unpack)
    index: int | None  # position in the joint vector; None for fixed joints


@dataclass(frozen=True)
class _EndEffector:
    name: str
    parent: str
    origin: np.ndarray  # (4, 4)


@dataclass(frozen=True)
class _Plan:
    base_link: str
    n: int
    steps: tuple[_Step, ...]  # parents before children
    end_effectors: tuple[_EndEffector, ...]
    supporting: dict[str, tuple[int, ...]]  # link -> moving joints from the base


def _joint_vector(plan: _Plan, q: Sequence[float]) -> np.ndarray:
    qv = np.asarray(q, dtype=float)
    if qv.shape != (plan.n,):
        raise ValueError(f"expected {plan.n} joint values, got shape {qv.shape}")
    if not np.all(np.isfinite(qv)):
        raise ValueError(f"joint values must be finite, got {qv.tolist()}")
    return qv


_PLANS: dict[int, tuple[weakref.ref[RobotModel], _Plan]] = {}


def _plan(model: RobotModel) -> _Plan:
    key = id(model)
    hit = _PLANS.get(key)
    if hit is not None and hit[0]() is model:
        return hit[1]
    plan = _build_plan(model)
    _PLANS[key] = (weakref.ref(model, lambda _ref: _PLANS.pop(key, None)), plan)
    return plan


def _build_plan(model: RobotModel) -> _Plan:
    index = {name: i for i, name in enumerate(model.joint_order)}
    by_parent: dict[str, list[_Step]] = {}
    for joint in model.joints:
        by_parent.setdefault(joint.parent, []).append(
            _Step(
                name=joint.name,
                type=joint.type,
                parent=joint.parent,
                child=joint.child,
                origin=_frozen(origin_transform(joint.origin)),
                axis=_frozen(np.array(joint.axis, dtype=float)),
                axis_xyz=joint.axis,
                index=index.get(joint.name),
            )
        )
    # Breadth-first from the base: parents always come before their children,
    # whatever order the joints have in the file. The loader guarantees a tree.
    steps: list[_Step] = []
    supporting: dict[str, tuple[int, ...]] = {model.base_link: ()}
    todo = [model.base_link]
    while todo:
        link = todo.pop(0)
        for step in by_parent.get(link, []):
            steps.append(step)
            extra = () if step.index is None else (step.index,)
            supporting[step.child] = supporting[link] + extra
            todo.append(step.child)
    end_effectors = tuple(
        _EndEffector(ee.name, ee.parent, _frozen(origin_transform(ee.origin)))
        for ee in model.end_effectors
    )
    return _Plan(
        base_link=model.base_link,
        n=len(index),
        steps=tuple(steps),
        end_effectors=end_effectors,
        supporting=supporting,
    )
