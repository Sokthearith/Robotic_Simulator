"""Generic forward kinematics: walk the robot tree, one 4x4 per link.

Works for any ``RobotModel`` (serial or branched, revolute, continuous,
prismatic and fixed joints). Frames are Z-up, units SI (ADR-0002). Pure: no
hidden state other than a per-model cache of constant matrices.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from typing import Literal

import numpy as np

from robotic_simulator.model.robot import RobotModel

MovingJointType = Literal["revolute", "continuous", "prismatic"]


@dataclass(frozen=True)
class JointFrame:
    """A moving joint, in world coordinates, at the joint vector the FK ran for."""

    name: str
    type: MovingJointType
    origin: np.ndarray
    """(3,) world position of the joint frame (the point the axis passes through)."""
    axis: np.ndarray
    """(3,) unit joint axis in world coordinates."""


@dataclass(frozen=True)
class FkResult:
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
    """
    raise NotImplementedError("Phase 1.5 Step 3: in progress")
