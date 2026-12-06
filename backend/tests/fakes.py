"""Test doubles for the session: kinematics that are easy to predict."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

from robotic_simulator.model import RobotModel
from robotic_simulator.session import Poses

IDENTITY = [1.0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]


def _translation(x: float, y: float, z: float) -> list[float]:
    return [1.0, 0, 0, x, 0, 1, 0, y, 0, 0, 1, z, 0, 0, 0, 1]


@dataclass
class FakeIk:
    q: tuple[float, ...]
    ok: bool
    requested: tuple[float, float, float]
    target: tuple[float, float, float]
    clamped: bool = False
    error_m: float = 0.0
    tilt_rad: float = 0.0
    iterations: int = 3
    ms: float = 0.5
    solver: str = "fake"


class FakeKinematics:
    """ee position = (sum(q), 0, 0); IK returns ``ik_q`` and records its seed."""

    def __init__(self) -> None:
        self.ik_q: tuple[float, ...] | None = None
        self.ik_ok = True
        self.seeds: list[tuple[float, ...]] = []
        self.rpys: list[object] = []

    def poses(self, model: RobotModel, q: Sequence[float]) -> Poses:
        ee = {e.name: _translation(sum(q), 0.0, 0.0) for e in model.end_effectors}
        return Poses(links={link.name: IDENTITY for link in model.links}, ee=ee)

    def solve_ik(
        self, model: RobotModel, target_xyz: tuple[float, float, float], seed, ee: str, rpy=None
    ) -> FakeIk:
        self.seeds.append(tuple(seed))
        self.rpys.append(rpy)
        q = self.ik_q if self.ik_q is not None else tuple(seed)
        return FakeIk(q=q, ok=self.ik_ok, requested=target_xyz, target=target_xyz)
