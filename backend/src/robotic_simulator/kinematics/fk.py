"""Generic forward kinematics: walk the robot tree, one 4x4 per link.

Works for any ``RobotModel``: serial or branched, with revolute, continuous,
prismatic and fixed joints. Frames are Z-up and units SI (ADR-0002).

For every joint, the child link frame is

    T_child = T_parent · origin(xyz, rpy) · motion(q)

where ``motion`` is a rotation about ``axis`` by ``q`` (revolute, continuous),
a translation ``axis · q`` (prismatic) or nothing (fixed). ``rpy`` is URDF's
fixed-axis roll-pitch-yaw: ``R = Rz(yaw) · Ry(pitch) · Rx(roll)``.

Robot-description 0.2 (Phase 7):

- **Mount** (ADR-0024): the base link frame is the mount transform instead of
  the identity (``mount_transform``), so every frame is in world coordinates.
- **Mimic joints** (ADR-0022): a mimic joint is not in ``q``; its value is
  ``multiplier · q[leader] + offset``. Its frame is in ``FkResult.mimic_joints``,
  and the Jacobian adds ``multiplier`` × its column to the leader's (the
  chain rule).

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

from robotic_simulator.model.robot import Mount, Origin, RobotModel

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
    mimic_joints: tuple[JointFrame, ...] = ()
    """The mimic joints (0.2), in ``model.mimic_joints`` order, at their followed value."""


def forward_kinematics(model: RobotModel, q: Sequence[float]) -> FkResult:
    """World transform of every link and end effector for the joint vector ``q``.

    ``q`` is in ``model.joint_order`` and SI units (rad, m). It is not clamped
    to the joint limits: that is the caller's job.

    Raises ``ValueError`` if ``q`` has the wrong length or is not finite.
    """
    plan = _plan(model)
    qv = _joint_vector(plan, q).tolist()
    links: dict[str, np.ndarray] = {plan.base_link: plan.base}
    frames: list[JointFrame | None] = [None] * (plan.n + plan.n_mimic)
    for step in plan.steps:
        t_joint = links[step.parent] @ step.origin
        if step.index is None:  # fixed
            t_child = t_joint
        else:
            if step.mimic is None:
                value = qv[step.index]
            else:
                leader, multiplier, offset = step.mimic
                value = multiplier * qv[leader] + offset
            t_child = _frozen(t_joint @ _motion(step, value))
            frames[step.index] = JointFrame(
                name=step.name,
                type=step.type,  # type: ignore[arg-type]
                origin=_frozen(t_joint[:3, 3].copy()),
                axis=_frozen(t_joint[:3, :3] @ step.axis),
            )
        _frozen(t_joint)
        links[step.child] = t_child
    end_effectors = {ee.name: _frozen(links[ee.parent] @ ee.origin) for ee in plan.end_effectors}
    return FkResult(
        links=links,
        end_effectors=end_effectors,
        joints=tuple(frames[: plan.n]),  # type: ignore[arg-type]
        mimic_joints=tuple(frames[plan.n :]),  # type: ignore[arg-type]
    )


def supporting_joints(model: RobotModel, link: str) -> tuple[int, ...]:
    """Indices (into ``model.joint_order``) of the moving joints that move ``link``.

    These are the joints on the path from the base link to ``link``, base
    first. Joints on other branches don't move it, so their Jacobian columns
    are zero. A mimic joint on the path counts as its leader (listed once).
    """
    terms = chain_terms(model, link)
    return tuple(dict.fromkeys(column for _frame, column, _mult in terms))


def chain_terms(model: RobotModel, link: str) -> tuple[tuple[int, int, float], ...]:
    """The joints that move ``link``, base first, as ``(frame, column, multiplier)``.

    ``frame`` indexes ``FkResult.joints + FkResult.mimic_joints``; ``column`` is
    the joint-vector entry that drives it, times ``multiplier`` (1 for an
    ordinary joint; a mimic joint's multiplier for a follower).
    """
    try:
        return _plan(model).supporting[link]
    except KeyError:
        raise ValueError(f"robot '{model.name}' has no link '{link}'") from None


MOUNT_ROTATIONS: dict[str, np.ndarray] = {
    "floor": np.eye(3),
    # base Z along world +X: a quarter turn about world Y
    "wall": np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]]),
    # base Z down: a half turn about world X
    "ceiling": np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]]),
}


def mount_transform(mount: Mount) -> np.ndarray:
    """The (4, 4) world transform of the base link frame for a mount (ADR-0024).

    ``floor``: identity, raised by ``height``. ``wall``: turned 90° about world Y
    (base Z along +X). ``ceiling``: turned 180° about world X (base Z down).
    All at ``height`` above the floor (z = 0).
    """
    t = np.eye(4)
    t[:3, :3] = MOUNT_ROTATIONS[mount.type]
    t[2, 3] = mount.height
    return t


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
    index: int | None  # frame slot: joint-vector position (mimic: n + k); None if fixed
    mimic: tuple[int, float, float] | None = None  # (leader column, multiplier, offset)


@dataclass(frozen=True)
class _EndEffector:
    name: str
    parent: str
    origin: np.ndarray  # (4, 4)


@dataclass(frozen=True)
class _Plan:
    base_link: str
    base: np.ndarray  # (4, 4) the mount transform
    n: int
    n_mimic: int
    steps: tuple[_Step, ...]  # parents before children
    end_effectors: tuple[_EndEffector, ...]
    supporting: dict[str, tuple[tuple[int, int, float], ...]]  # link -> chain_terms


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
    n = len(index)
    mimics = {j.name: k for k, j in enumerate(model.mimic_joints)}
    by_parent: dict[str, list[_Step]] = {}
    for joint in model.joints:
        mimic = None
        slot = index.get(joint.name)
        if joint.mimic is not None and joint.type != "fixed":
            slot = n + mimics[joint.name]
            mimic = (index[joint.mimic.joint], joint.mimic.multiplier, joint.mimic.offset)
        by_parent.setdefault(joint.parent, []).append(
            _Step(
                name=joint.name,
                type=joint.type,
                parent=joint.parent,
                child=joint.child,
                origin=_frozen(origin_transform(joint.origin)),
                axis=_frozen(np.array(joint.axis, dtype=float)),
                axis_xyz=joint.axis,
                index=slot,
                mimic=mimic,
            )
        )
    # Breadth-first from the base: parents always come before their children,
    # whatever order the joints have in the file. The loader guarantees a tree.
    steps: list[_Step] = []
    supporting: dict[str, tuple[tuple[int, int, float], ...]] = {model.base_link: ()}
    todo = [model.base_link]
    while todo:
        link = todo.pop(0)
        for step in by_parent.get(link, []):
            steps.append(step)
            extra: tuple[tuple[int, int, float], ...] = ()
            if step.index is not None:
                column, mult = (step.index, 1.0) if step.mimic is None else step.mimic[:2]
                extra = ((step.index, column, mult),)
            supporting[step.child] = supporting[link] + extra
            todo.append(step.child)
    end_effectors = tuple(
        _EndEffector(ee.name, ee.parent, _frozen(origin_transform(ee.origin)))
        for ee in model.end_effectors
    )
    base = _IDENTITY if model.mount.is_identity else _frozen(mount_transform(model.mount))
    return _Plan(
        base_link=model.base_link,
        base=base,
        n=n,
        n_mimic=len(mimics),
        steps=tuple(steps),
        end_effectors=end_effectors,
        supporting=supporting,
    )
