"""Geometric Jacobian of an end effector, from the generic FK."""

from __future__ import annotations

from collections.abc import Sequence

import numpy as np

from robotic_simulator.kinematics.fk import FkResult
from robotic_simulator.model.robot import RobotModel


def jacobian(
    model: RobotModel, q: Sequence[float], ee: str, fk: FkResult | None = None
) -> np.ndarray:
    """(6, n) Jacobian of end effector ``ee``: rows ``[linear; angular]`` in world.

    Column ``i`` belongs to ``model.joint_order[i]``. Pass ``fk`` (computed for
    the same ``q``) to skip a second FK run.
    """
    raise NotImplementedError("Phase 1.5 Step 4: in progress")
