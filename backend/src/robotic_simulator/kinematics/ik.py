"""Inverse kinematics: one entry point, solvers picked by name from the robot file.

``solve_ik(model, target, seed)`` runs the same pipeline for every solver:

1. check the request (end effector, seed length, finite target);
2. project the target out of the ``ik.workspace`` keep-out zones (``workspace.py``);
3. run the solver named by ``model.ik.solver``: ``dls`` (generic, ``ik_dls.py``)
   or a plugin from ``kinematics/plugins/`` (e.g. ``scara_analytic``);
4. clamp the answer to the joint limits and measure it with the generic FK.

Solvers register themselves with ``register_solver``. A solver only has to
turn a target into a joint vector; the result fields are filled in here, so
every solver reports error, tilt and clamping the same way.

Pure functions: no state is kept between calls. The caller passes the current
joint vector as ``seed``. Frames Z-up, SI units (ADR-0002).
"""

from __future__ import annotations

import difflib
import importlib
import math
import time
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Protocol

import numpy as np

from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.kinematics.workspace import project_target
from robotic_simulator.model.robot import RobotModel

DOWN = np.array([0.0, 0.0, -1.0])
"""World direction of the tool approach axis (the end effector's local +Z) for ``tool_down``."""
ORIENTATION_TOLERANCE = 1e-3
"""rad: the largest orientation error ``ok`` accepts when ``orientation: full``."""


class IkError(ValueError):
    """The request can't be solved as asked: bad input, or the robot doesn't fit the solver."""


@dataclass(frozen=True)
class IKResult:
    """The answer to one IK request. Lengths in m, angles in rad, joint vector in ``joint_order``.

    ``requested`` is the target as asked. ``target`` is the point the solver
    aimed for: ``requested`` moved out of the workspace keep-out zones, and
    onto the reachable set if it was out of reach. ``clamped`` says the two
    differ. ``ok`` is True when the end effector reached the requested point,
    apart from the workspace projection, within ``ik.options.position_tolerance``
    (and, for ``orientation: full``, the orientation too). An out-of-reach
    request gives ``ok=False`` with the closest pose found in ``q``.
    """

    q: tuple[float, ...]
    ok: bool
    error_m: float
    """Distance from the end effector to ``target``."""
    tilt_rad: float
    """Orientation error: the tool axis from straight down (``tool_down``), the
    rotation to the requested orientation (``full``), 0 for ``none``."""
    clamped: bool
    requested: tuple[float, float, float]
    target: tuple[float, float, float]
    iterations: int
    ms: float
    solver: str


@dataclass(frozen=True)
class IkProblem:
    """What a solver gets: a checked request with the target already projected."""

    model: RobotModel
    ee: str
    target: np.ndarray
    """(3,) world position to reach, after the workspace projection."""
    seed: np.ndarray
    """(n,) starting joint vector (normally the current pose), inside the limits."""
    rotation: np.ndarray | None
    """(3, 3) world orientation to reach for ``orientation: full``, else None."""


@dataclass(frozen=True)
class SolverOutput:
    q: np.ndarray
    """(n,) joint vector. ``solve_ik`` clamps it to the limits."""
    iterations: int
    target: np.ndarray | None = None
    """Set when the target was out of reach: the closest point the solver can reach."""


class IkSolver(Protocol):
    """An IK solver. Plugins implement this and call ``register_solver``."""

    name: str

    def check(self, model: RobotModel, ee: str) -> None:
        """Raise ``IkError`` (with a beginner-friendly message) if the robot doesn't fit."""
        ...

    def solve(self, problem: IkProblem) -> SolverOutput: ...


# --------------------------------------------------------------------------
# Registry
_SOLVERS: dict[str, IkSolver] = {}
_BUILTINS = ("robotic_simulator.kinematics.ik_dls", "robotic_simulator.kinematics.plugins")


def register_solver(solver: IkSolver) -> IkSolver:
    """Make ``solver`` available as ``ik.solver: <solver.name>`` in robot files."""
    _SOLVERS[solver.name] = solver
    return solver


def _load_builtins() -> None:
    for module in _BUILTINS:
        importlib.import_module(module)  # each module registers its solvers on import


def available_solvers() -> tuple[str, ...]:
    _load_builtins()
    return tuple(sorted(_SOLVERS))


def get_solver(name: str) -> IkSolver:
    _load_builtins()
    try:
        return _SOLVERS[name]
    except KeyError:
        close = difflib.get_close_matches(name, _SOLVERS, n=1)
        hint = f" (did you mean '{close[0]}'?)" if close else ""
        known = ", ".join(sorted(_SOLVERS))
        raise IkError(f"unknown IK solver '{name}'{hint}; known solvers: {known}") from None


# --------------------------------------------------------------------------
# Helpers shared by the solvers
def joint_bounds(model: RobotModel) -> tuple[np.ndarray, np.ndarray]:
    """Lower and upper limit per moving joint; ±inf where there is none (continuous)."""
    joints = model.moving_joints
    lower = np.array([-math.inf if j.limits.lower is None else j.limits.lower for j in joints])
    upper = np.array([math.inf if j.limits.upper is None else j.limits.upper for j in joints])
    return lower, upper


def rotation_from_rpy(rpy: Sequence[float]) -> np.ndarray:
    """URDF roll-pitch-yaw (fixed X, Y, Z): R = Rz(yaw) Ry(pitch) Rx(roll)."""
    r, p, y = (float(v) for v in rpy)
    cr, sr, cp, sp, cy, sy = (
        math.cos(r),
        math.sin(r),
        math.cos(p),
        math.sin(p),
        math.cos(y),
        math.sin(y),
    )
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def rotation_error(current: np.ndarray, wanted: np.ndarray) -> np.ndarray:
    """Rotation vector (axis × angle, world) that turns ``current`` into ``wanted``."""
    r = wanted @ current.T
    cos = max(-1.0, min(1.0, (np.trace(r) - 1.0) / 2.0))
    angle = math.acos(cos)
    v = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    if angle < 1e-9:
        return v / 2.0
    if math.pi - angle > 1e-6:
        return v * (angle / (2.0 * math.sin(angle)))
    # Near 180 degrees the antisymmetric part vanishes: take the axis from the diagonal.
    k = int(np.argmax(np.diag(r)))
    axis = r[:, k] + np.eye(3)[k]
    return axis / np.linalg.norm(axis) * angle


def orientation_error(
    orientation: str, ee_pose: np.ndarray, rotation: np.ndarray | None
) -> np.ndarray:
    """World vector the solvers drive to zero for the orientation mode.

    ``tool_down``: approach axis × down (|e| = sin of the tilt). ``full``: the
    rotation vector to ``rotation``. ``none``: zero.
    """
    if orientation == "tool_down":
        # approach × (0, 0, -1), written out: np.cross is slow for one 3-vector.
        return np.array([-float(ee_pose[1, 2]), float(ee_pose[0, 2]), 0.0])
    if orientation == "full" and rotation is not None:
        return rotation_error(ee_pose[:3, :3], rotation)
    return np.zeros(3)


def tilt(orientation: str, ee_pose: np.ndarray, rotation: np.ndarray | None) -> float:
    """The orientation error as one angle (rad); see ``IKResult.tilt_rad``."""
    if orientation == "tool_down":
        return math.acos(max(-1.0, min(1.0, float(ee_pose[:3, 2] @ DOWN))))
    if orientation == "full" and rotation is not None:
        return float(np.linalg.norm(rotation_error(ee_pose[:3, :3], rotation)))
    return 0.0


# --------------------------------------------------------------------------
def _end_effector(model: RobotModel, ee: str | None) -> str:
    names = [e.name for e in model.end_effectors]
    if not names:
        raise IkError(f"robot '{model.name}' has no end effector to solve for")
    if ee is None:
        return names[0]
    if ee not in names:
        close = difflib.get_close_matches(ee, names, n=1)
        hint = f" (did you mean '{close[0]}'?)" if close else ""
        raise IkError(f"robot '{model.name}' has no end effector '{ee}'{hint}")
    return ee


def _seed(model: RobotModel, seed: Sequence[float]) -> np.ndarray:
    q = np.array(seed, dtype=float)
    n = len(model.joint_order)
    if q.shape != (n,) or not np.all(np.isfinite(q)):
        raise IkError(
            f"seed must be {n} finite joint values in the order {list(model.joint_order)}, "
            f"got {list(seed)!r}"
        )
    return np.clip(q, *joint_bounds(model))


def solve_ik(
    model: RobotModel,
    target_xyz: Sequence[float],
    seed: Sequence[float],
    ee: str | None = None,
    *,
    target_rpy: Sequence[float] | None = None,
) -> IKResult:
    """Joint vector that puts end effector ``ee`` (default: the first one) on ``target_xyz``.

    ``seed`` is the joint vector to start from, normally the current pose; the
    solvers prefer answers close to it, so paths stay smooth. ``target_rpy``
    is only used with ``orientation: full``; without it the orientation of the
    seed pose is kept. Raises ``IkError`` for a bad request or a robot the
    solver can't handle; an unreachable target is not an error (``ok=False``).
    """
    start = time.perf_counter()
    solver = get_solver(model.ik.solver)
    ee = _end_effector(model, ee)
    q0 = _seed(model, seed)
    try:
        target, projected = project_target(model.ik, target_xyz)
    except ValueError as exc:
        raise IkError(str(exc)) from None
    requested = (float(target_xyz[0]), float(target_xyz[1]), float(target_xyz[2]))

    orientation = model.ik.orientation
    rotation = None
    if orientation == "full":
        if target_rpy is None:
            rotation = forward_kinematics(model, q0).end_effectors[ee][:3, :3].copy()
        else:
            rotation = rotation_from_rpy(target_rpy)

    solver.check(model, ee)
    out = solver.solve(IkProblem(model, ee, target, q0, rotation))

    reach_clamped = out.target is not None and bool(np.any(out.target != target))
    if out.target is not None:
        target = np.asarray(out.target, dtype=float)
    q = np.clip(np.asarray(out.q, dtype=float), *joint_bounds(model))
    pose = forward_kinematics(model, q).end_effectors[ee]
    error = float(np.linalg.norm(target - pose[:3, 3]))
    tilt_rad = tilt(orientation, pose, rotation)
    ok = (
        not reach_clamped
        and error <= model.ik.position_tolerance
        and (orientation != "full" or tilt_rad <= ORIENTATION_TOLERANCE)
    )
    return IKResult(
        q=tuple(float(v) for v in q),
        ok=ok,
        error_m=error,
        tilt_rad=tilt_rad,
        clamped=projected or reach_clamped,
        requested=requested,
        target=(float(target[0]), float(target[1]), float(target[2])),
        iterations=out.iterations,
        ms=(time.perf_counter() - start) * 1000.0,
        solver=solver.name,
    )
