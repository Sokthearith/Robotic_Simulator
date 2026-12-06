"""The kinematics a session needs, behind one small interface.

``RobotSession`` calls ``Kinematics`` instead of importing solvers itself, so
tests can swap in a fake and the session never cares which solver runs.
``DefaultKinematics`` uses ``kinematics.fk`` and ``kinematics.ik``
(Phase 1.5 Steps 3–4).
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from typing import Any, Protocol

from robotic_simulator.model.robot import RobotModel

Vec3 = tuple[float, float, float]


class KinematicsUnavailable(Exception):
    """A solver this build doesn't have yet. Reported as ``IK_UNAVAILABLE``."""


@dataclass(frozen=True)
class Poses:
    """World transforms as 16 floats, row-major 4x4."""

    links: dict[str, list[float]]
    ee: dict[str, list[float]]

    def ee_positions(self) -> dict[str, Vec3]:
        return {name: (m[3], m[7], m[11]) for name, m in self.ee.items()}


class Kinematics(Protocol):
    def poses(self, model: RobotModel, q: Sequence[float]) -> Poses: ...

    def solve_ik(self, model: RobotModel, target_xyz: Vec3, seed: Sequence[float], ee: str) -> Any:
        """Returns an ``IKResult`` (``kinematics.ik``)."""
        ...


def _flat(matrix: Any) -> list[float]:
    return [float(v) for v in matrix.reshape(16)]


class DefaultKinematics:
    """Generic FK (``kinematics.fk``) and IK (``kinematics.ik``)."""

    def poses(self, model: RobotModel, q: Sequence[float]) -> Poses:
        try:
            from robotic_simulator.kinematics.fk import forward_kinematics
        except ModuleNotFoundError as exc:  # until Phase 1.5 Step 3 lands
            raise KinematicsUnavailable("forward kinematics is not available yet") from exc
        fk = forward_kinematics(model, q)
        return Poses(
            links={name: _flat(m) for name, m in fk.links.items()},
            ee={name: _flat(m) for name, m in fk.end_effectors.items()},
        )

    def solve_ik(self, model: RobotModel, target_xyz: Vec3, seed: Sequence[float], ee: str) -> Any:
        try:
            from robotic_simulator.kinematics.ik import solve_ik
        except ModuleNotFoundError as exc:  # until Phase 1.5 Step 4 lands
            raise KinematicsUnavailable("inverse kinematics is not available yet") from exc
        return solve_ik(model, target_xyz, seed, ee=ee)
