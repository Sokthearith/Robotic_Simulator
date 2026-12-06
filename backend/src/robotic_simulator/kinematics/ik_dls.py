"""``ik.solver: dls``: generic damped-least-squares IK, for any robot description.

The v4 6-DOF solver (``legacy_articulated.py``) generalised:

- **Update:** ``dq = Jᵀ (J Jᵀ + λ² I)⁻¹ e`` with ``λ = ik.options.damping``.
  Position rows always; the three orientation rows, weighted by 0.35 as in v4,
  when ``ik.orientation`` is ``tool_down`` or ``full``.
- **Joint limits:** a joint sitting on a limit and pushed further out is
  locked for that step (its column is dropped and the step solved again), so
  the other joints take up the motion. Joints are clamped after every step.
- **Step limit:** no joint moves more than 0.25 rad (or 5 cm) per iteration.
- **Seeds:** the seed pose (the current pose), then the home pose turned to
  face the target if the first joint is a vertical yaw axis. The best answer
  wins: position error first, then tilt, then distance from the seed.
- **Restarts:** if neither seed reaches the target, up to 16 more seeds spread
  over the joint ranges are tried (the same ones every call, so results are
  repeatable), until one reaches it or ``6 × max_iterations`` steps are spent.
  This gets out of local minima: the wrong elbow branch, a joint stuck on a
  limit. v4 had no restarts; its reach clamp hid most of these cases.
- **Orientation is best effort:** if the oriented solve misses the position by
  more than ``ik.options.position_tolerance`` (the tool can't point that way
  there), it is polished for position only. v4 did the same above 0.2 mm.
- **Stall:** iterating stops early once no joint moves more than 1e-9 per
  step (stretched towards an unreachable target, or pinned at a limit).
- **Out of reach:** if the best answer is more than 1 mm from the target, that
  answer is the closest pose found and becomes the reported target (v4).
"""

from __future__ import annotations

import math

import numpy as np

from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.kinematics.ik import (
    IkError,
    IkProblem,
    SolverOutput,
    joint_bounds,
    orientation_error,
    register_solver,
    tilt,
)
from robotic_simulator.kinematics.jacobian import jacobian
from robotic_simulator.model.robot import RobotModel

ORIENTATION_WEIGHT = 0.35
"""v4: weight of the orientation rows (rad counted as 0.35 m)."""
CONVERGED_POSITION = 1e-6
"""m: stop iterating below this position error (v4: 2e-5)."""
CONVERGED_ORIENTATION = 1e-5
"""|orientation error vector| to stop at (v4: 2e-4)."""
STEP_LIMIT = {"revolute": 0.25, "continuous": 0.25, "prismatic": 0.05}
"""Largest change per iteration: rad for turning joints (v4), m for sliding ones."""
ACCEPT_POSITION = 1e-4
"""m: the seed pose's answer is taken without trying other seeds below this ... (v4)"""
ACCEPT_TILT = math.radians(1.0)
"""... and below this tilt (v4)."""
REACH_TOLERANCE = 1e-3
"""m: farther than this from the target, the answer counts as out of reach (v4)."""
STALLED = 1e-9
"""rad or m: a step smaller than this on every joint means no more progress."""
RESTARTS = 16
RESTART_SEED = 20261206
"""Fixed: the restart seeds are the same on every call."""
BUDGET = 6
"""The whole solve stops starting new seeds after ``BUDGET × max_iterations`` steps."""
VERTICAL_TOL = 1e-9


def _steps(model: RobotModel) -> np.ndarray:
    return np.array([STEP_LIMIT[j.type] for j in model.moving_joints])


def _iterate(
    problem: IkProblem, q: np.ndarray, weight: float, iterations: int
) -> tuple[np.ndarray, int]:
    """Run up to ``iterations`` DLS steps from ``q``; return the joint vector and steps used."""
    model, ee, target = problem.model, problem.ee, problem.target
    orientation = model.ik.orientation if weight > 0 else "none"
    lower, upper = joint_bounds(model)
    steps = _steps(model)
    damping2 = model.ik.damping**2
    rows = 6 if weight > 0 else 3
    row_weight = np.array([1.0, 1.0, 1.0, weight, weight, weight])[:rows, None]
    damping_matrix = damping2 * np.eye(rows)
    q = q.copy()
    for k in range(iterations):
        fk = forward_kinematics(model, q)
        pose = fk.end_effectors[ee]
        e_p = target - pose[:3, 3]
        e_o = orientation_error(orientation, pose, problem.rotation)
        if float(e_p @ e_p) < CONVERGED_POSITION**2 and float(e_o @ e_o) < CONVERGED_ORIENTATION**2:
            return q, k
        j = jacobian(model, q, ee, fk=fk)[:rows] * row_weight
        err = np.concatenate((e_p, weight * e_o))[:rows]
        dq = _step(j, err, damping_matrix, q <= lower, q >= upper)
        if dq is None:
            return q, k
        ratio = float(np.max(np.abs(dq) / steps))
        if ratio > 1.0:
            dq /= ratio
        q_next = np.clip(q + dq, lower, upper)
        if float(np.max(np.abs(q_next - q))) < STALLED:
            return q_next, k + 1
        q = q_next
    return q, iterations


def _step(
    j: np.ndarray,
    err: np.ndarray,
    damping: np.ndarray,
    at_lower: np.ndarray,
    at_upper: np.ndarray,
) -> np.ndarray | None:
    """DLS step ``Jᵀ (J Jᵀ + λ² I)⁻¹ e``, with the joints that would push past a limit locked."""
    pinned = at_lower | at_upper
    for _ in range(j.shape[1]):
        try:
            dq = j.T @ np.linalg.solve(j @ j.T + damping, err)
        except np.linalg.LinAlgError:
            return None
        if not pinned.any():
            return dq
        blocked = (at_lower & (dq < 0)) | (at_upper & (dq > 0))
        if not blocked.any():
            return dq
        j = j * ~blocked  # a locked joint's column is zero, so it stays locked
        at_lower = at_lower & ~blocked
        at_upper = at_upper & ~blocked
        pinned = at_lower | at_upper
    return dq


def _measure(problem: IkProblem, q: np.ndarray) -> tuple[float, float]:
    pose = forward_kinematics(problem.model, q).end_effectors[problem.ee]
    error = float(np.linalg.norm(problem.target - pose[:3, 3]))
    return error, tilt(problem.model.ik.orientation, pose, problem.rotation)


def facing_seed(problem: IkProblem) -> np.ndarray | None:
    """The home pose with its first joint turned so the arm faces the target.

    Only for robots whose first moving joint is a turning joint about a
    vertical axis (a base yaw). None otherwise.
    """
    model = problem.model
    if not model.moving_joints or model.moving_joints[0].type == "prismatic":
        return None
    home = np.clip(np.array(model.home, dtype=float), *joint_bounds(model))
    fk = forward_kinematics(model, home)
    yaw = fk.joints[0]
    if abs(1.0 - abs(float(yaw.axis[2]))) > VERTICAL_TOL:
        return None
    tcp = fk.end_effectors[problem.ee][:3, 3]
    now = tcp[:2] - yaw.origin[:2]
    want = problem.target[:2] - yaw.origin[:2]
    if np.linalg.norm(now) < 1e-6 or np.linalg.norm(want) < 1e-6:
        return None
    turn = math.atan2(want[1], want[0]) - math.atan2(now[1], now[0])
    turn = math.atan2(math.sin(turn), math.cos(turn))
    seed = home.copy()
    seed[0] += float(np.sign(yaw.axis[2])) * turn
    lower, upper = joint_bounds(model)
    return np.clip(seed, lower, upper)


def restart_seeds(model: RobotModel, count: int = RESTARTS) -> np.ndarray:
    """``count`` fixed seeds spread over the joint ranges (continuous joints: ±pi)."""
    lower, upper = joint_bounds(model)
    lo = np.where(np.isfinite(lower), lower, -math.pi)
    hi = np.where(np.isfinite(upper), upper, math.pi)
    u = np.random.default_rng(RESTART_SEED).random((count, len(lo)))
    return lo + u * (hi - lo)


class DampedLeastSquares:
    name = "dls"

    def check(self, model: RobotModel, ee: str) -> None:
        if not model.moving_joints:
            raise IkError(f"robot '{model.name}' has no moving joints to solve for")

    def solve(self, problem: IkProblem) -> SolverOutput:
        model = problem.model
        oriented = model.ik.orientation in ("tool_down", "full")
        weight = ORIENTATION_WEIGHT if oriented else 0.0
        max_iterations = model.ik.max_iterations

        seeds = [problem.seed]
        facing = facing_seed(problem)
        if facing is not None and not np.allclose(facing, problem.seed):
            seeds.append(facing)

        tolerance = model.ik.position_tolerance
        budget = BUDGET * max_iterations
        best_q, best_cost, best_error = problem.seed, math.inf, math.inf
        used = 0

        def attempt(seed: np.ndarray) -> tuple[float, float]:
            nonlocal best_q, best_cost, best_error, used
            q, n = _iterate(problem, seed, weight, max_iterations)
            used += n
            error, tilt_rad = _measure(problem, q)
            if oriented and error > tolerance:
                q, n = _iterate(problem, q, 0.0, max(1, max_iterations // 2))
                used += n
                error, tilt_rad = _measure(problem, q)
            motion = float(np.sum(np.abs(q - problem.seed)))
            cost = error * 1000.0 + 0.05 * math.degrees(tilt_rad) + 0.05 * motion
            if cost < best_cost:
                best_q, best_cost, best_error = q, cost, error
            return error, tilt_rad

        for index, seed in enumerate(seeds):
            error, tilt_rad = attempt(seed)
            if index == 0 and error < ACCEPT_POSITION and tilt_rad < ACCEPT_TILT:
                break
        if best_error > tolerance:
            for seed in restart_seeds(model):
                if used >= budget:
                    break
                error, tilt_rad = attempt(seed)
                if error <= tolerance and tilt_rad < ACCEPT_TILT:
                    break

        if best_error > REACH_TOLERANCE:
            reached = forward_kinematics(model, best_q).end_effectors[problem.ee][:3, 3]
            return SolverOutput(q=best_q, iterations=used, target=reached.copy())
        return SolverOutput(q=best_q, iterations=used)


register_solver(DampedLeastSquares())
