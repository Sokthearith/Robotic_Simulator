"""A robot's workspace as a point cloud: where the tool can go within the limits.

``sample_reach`` draws ``n`` joint vectors uniformly within the joint limits
(a fixed seed, so the same robot always gives the same points; continuous
joints over one turn) and returns the tool's world position for each, with
the farthest distance from the base, the farthest distance in the XY plane
(both from the base link's origin) and the height range. Contacts aren't
removed: the cloud shows what the joints can reach, like v7.4's. Pure; SI.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.model.robot import RobotModel

SEED = 7


@dataclass(frozen=True)
class Reach:
    points: np.ndarray
    """(n, 3) world positions of the tool, m."""
    reach: float
    """m: the farthest point from the base link's origin."""
    horizontal_reach: float
    """m: the farthest point in the XY plane, from the base link's origin."""
    z_range: tuple[float, float]
    """m: the lowest and highest point (world z)."""


def joint_ranges(model: RobotModel) -> tuple[np.ndarray, np.ndarray]:
    """Each moving joint's sampling range: its limits, one turn for a continuous joint."""
    lo, hi = [], []
    for j in model.moving_joints:
        default = (0.0, 0.0) if j.type == "prismatic" else (-math.pi, math.pi)
        lo.append(default[0] if j.limits.lower is None else j.limits.lower)
        hi.append(default[1] if j.limits.upper is None else j.limits.upper)
    return np.array(lo), np.array(hi)


def sample_reach(model: RobotModel, n: int, ee: str | None = None, seed: int = SEED) -> Reach:
    """``n`` (≥ 1) tool positions within the joint limits; ``ee`` defaults to the first."""
    if n < 1:
        raise ValueError("n must be at least 1")
    names = [e.name for e in model.end_effectors]
    if not names:
        raise ValueError(f"'{model.name}' has no end effector")
    ee = ee or names[0]
    lo, hi = joint_ranges(model)
    rng = np.random.default_rng(seed)
    qs = lo + rng.random((n, len(lo))) * (hi - lo)
    base_q = qs[0] if len(lo) else np.zeros(0)
    base = forward_kinematics(model, base_q).links[model.base_link][:3, 3]
    points = np.array([forward_kinematics(model, q).end_effectors[ee][:3, 3] for q in qs])
    rel = points - base
    return Reach(
        points=points,
        reach=float(np.linalg.norm(rel, axis=1).max()),
        horizontal_reach=float(np.linalg.norm(rel[:, :2], axis=1).max()),
        z_range=(float(points[:, 2].min()), float(points[:, 2].max())),
    )
