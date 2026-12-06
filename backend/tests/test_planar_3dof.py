"""robots/planar_3dof.yaml: the Phase 1.5 acceptance robot.

It was added with **no code changes**: if a test here needs one, the platform
is not generic yet. It loads, its FK matches a hand calculation, and the
generic IK reaches 50 random reachable targets within 0.1 mm.
"""

from __future__ import annotations

import math
import random
from pathlib import Path

import numpy as np
import pytest

from robotic_simulator.kinematics import forward_kinematics, jacobian
from robotic_simulator.kinematics.ik import solve_ik
from robotic_simulator.model import RobotCatalog, RobotModel, load_robot

ROOT = Path(__file__).resolve().parents[2]
L1, L2, L3 = 0.30, 0.25, 0.15  # m, link lengths
PLANE_Z = 0.12 + 0.03 + 0.025  # m, pedestal + two plate steps
IK_TOL = 1e-4  # m: the 0.1 mm acceptance number


@pytest.fixture(scope="module")
def model() -> RobotModel:
    return load_robot(ROOT / "robots" / "planar_3dof.yaml")


def hand_fk(q: list[float]) -> tuple[float, float, float]:
    a1, a12, a123 = q[0], q[0] + q[1], q[0] + q[1] + q[2]
    x = L1 * math.cos(a1) + L2 * math.cos(a12) + L3 * math.cos(a123)
    y = L1 * math.sin(a1) + L2 * math.sin(a12) + L3 * math.sin(a123)
    return x, y, PLANE_Z


def random_q(model: RobotModel, rng: random.Random) -> list[float]:
    return [rng.uniform(j.limits.lower, j.limits.upper) for j in model.moving_joints]  # type: ignore[arg-type]


def test_loads_and_is_listed(model: RobotModel) -> None:
    assert model.joint_order == ("shoulder", "elbow", "wrist")
    assert all(j.type == "revolute" for j in model.moving_joints)
    assert [e.name for e in model.end_effectors] == ["tip"]
    assert model.ik.solver == "dls"
    assert model.home == pytest.approx((0.0, math.radians(45), math.radians(-30)))
    assert "planar_3dof" in RobotCatalog(ROOT / "robots").names()


def test_fk_matches_a_hand_calculation(model: RobotModel) -> None:
    rng = random.Random(1)
    for q in [[0.0, 0.0, 0.0], list(model.home), *(random_q(model, rng) for _ in range(200))]:
        tip = forward_kinematics(model, q).end_effectors["tip"]
        assert tip[:3, 3] == pytest.approx(hand_fk(q), abs=1e-12)
        # Every joint turns about world Z, so the tip stays level.
        assert tip[:3, 2] == pytest.approx([0, 0, 1], abs=1e-12)


def test_stretched_out_by_hand(model: RobotModel) -> None:
    tip = forward_kinematics(model, [0.0, 0.0, 0.0]).end_effectors["tip"]
    assert tip[:3, 3] == pytest.approx([0.70, 0.0, PLANE_Z], abs=1e-12)
    # Stretched along +X: every joint pushes the tip along +Y by its lever arm.
    jac = jacobian(model, [0.0, 0.0, 0.0], "tip")
    assert jac[1] == pytest.approx([0.70, 0.40, 0.15], abs=1e-12)


def test_ik_reaches_50_random_reachable_targets(model: RobotModel) -> None:
    rng = random.Random(2)
    errors = []
    for _ in range(50):
        target = hand_fk(random_q(model, rng))  # reachable by construction
        result = solve_ik(model, target, seed=model.home)
        errors.append(result.error_m)
        assert result.ok, (target, result)
        assert not result.clamped
        reached = forward_kinematics(model, result.q).end_effectors["tip"][:3, 3]
        assert np.linalg.norm(reached - np.array(target)) <= IK_TOL
        for value, joint in zip(result.q, model.moving_joints, strict=True):
            assert joint.limits.lower <= value <= joint.limits.upper  # type: ignore[operator]
    assert max(errors) <= IK_TOL
