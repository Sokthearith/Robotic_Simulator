"""Geometric Jacobian of an end effector, from the generic FK.

Column ``i`` maps the speed of joint ``model.joint_order[i]`` to the end
effector's twist in world coordinates, ``[v; ω]``:

- revolute or continuous: ``[a × (p_ee − p_j); a]``
- prismatic: ``[a; 0]``
- a joint that does not move the end effector (another branch): zeros

where ``a`` is the joint's world axis, ``p_j`` a point on it and ``p_ee`` the
TCP position.
"""

from __future__ import annotations

from collections.abc import Sequence

import numpy as np

from robotic_simulator.kinematics.fk import FkResult, forward_kinematics, supporting_joints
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
    chain = supporting_joints(model, effector.parent)
    if not chain:
        return jac
    p_ee = fk.end_effectors[ee][:3, 3]
    idx = np.array(chain)
    axes = np.array([fk.joints[i].axis for i in chain])  # (k, 3)
    arm = p_ee - np.array([fk.joints[i].origin for i in chain])  # (k, 3)
    turns = np.array([fk.joints[i].type != "prismatic" for i in chain])
    # Cross products by hand: np.cross costs ~10 us per call at this size.
    ax, ay, az = axes[:, 0], axes[:, 1], axes[:, 2]
    rx, ry, rz = arm[:, 0], arm[:, 1], arm[:, 2]
    linear = np.stack((ay * rz - az * ry, az * rx - ax * rz, ax * ry - ay * rx))  # (3, k)
    jac[:3, idx] = np.where(turns, linear, axes.T)
    jac[3:, idx] = np.where(turns, axes.T, 0.0)
    return jac
