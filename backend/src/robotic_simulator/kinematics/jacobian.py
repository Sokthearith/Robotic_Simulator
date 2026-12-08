"""Geometric Jacobian of an end effector, from the generic FK.

Column ``i`` maps the speed of joint ``model.joint_order[i]`` to the end
effector's twist in world coordinates, ``[v; ω]``:

- revolute or continuous: ``[a × (p_ee − p_j); a]``
- prismatic: ``[a; 0]``
- a joint that does not move the end effector (another branch): zeros

where ``a`` is the joint's world axis, ``p_j`` a point on it and ``p_ee`` the
TCP position. A mimic joint (0.2, ADR-0022) on the way adds ``multiplier`` ×
its own column to its leader's column (the chain rule).
"""

from __future__ import annotations

from collections.abc import Sequence

import numpy as np

from robotic_simulator.kinematics.fk import FkResult, chain_terms, forward_kinematics
from robotic_simulator.model.robot import RobotModel


def jacobian(
    model: RobotModel, q: Sequence[float], ee: str, fk: FkResult | None = None
) -> np.ndarray:
    """(6, n) Jacobian of end effector ``ee``: rows ``[linear; angular]`` in world.

    Column ``i`` belongs to ``model.joint_order[i]``. Pass ``fk`` (computed for
    the same ``q``) to skip a second FK run; ``q`` is then not read.

    Raises ``ValueError`` for an unknown end effector or a bad ``q``.
    """
    effector = next((e for e in model.end_effectors if e.name == ee), None)
    if effector is None:
        known = ", ".join(e.name for e in model.end_effectors) or "none"
        raise ValueError(f"robot '{model.name}' has no end effector '{ee}' (known: {known})")
    if fk is None:
        fk = forward_kinematics(model, q)

    jac = np.zeros((6, len(fk.joints)))
    terms = chain_terms(model, effector.parent)
    if not terms:
        return jac
    p_ee = fk.end_effectors[ee][:3, 3]
    frames = fk.joints + fk.mimic_joints
    chain = [frame for frame, _column, _mult in terms]
    axes = np.array([frames[i].axis for i in chain])  # (k, 3)
    arm = p_ee - np.array([frames[i].origin for i in chain])  # (k, 3)
    turns = np.array([frames[i].type != "prismatic" for i in chain])
    # Cross products by hand: np.cross costs ~10 us per call at this size.
    ax, ay, az = axes[:, 0], axes[:, 1], axes[:, 2]
    rx, ry, rz = arm[:, 0], arm[:, 1], arm[:, 2]
    linear = np.stack((ay * rz - az * ry, az * rx - ax * rz, ax * ry - ay * rx))  # (3, k)
    if all(frame < len(fk.joints) for frame in chain):
        idx = np.array(chain)  # no mimic joint: one column each, as before Phase 7
        jac[:3, idx] = np.where(turns, linear, axes.T)
        jac[3:, idx] = np.where(turns, axes.T, 0.0)
        return jac
    cols = np.array([column for _frame, column, _mult in terms])
    mults = np.array([mult for _frame, _column, mult in terms])
    block = np.vstack((np.where(turns, linear, axes.T), np.where(turns, axes.T, 0.0))) * mults
    np.add.at(jac.T, cols, block.T)
    return jac
