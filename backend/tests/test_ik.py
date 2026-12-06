"""The IK entry point (``kinematics.ik``): registry, request checks, result fields.

Solver behaviour is tested in ``test_ik_dls.py`` and ``test_ik_scara.py``.
"""

from __future__ import annotations

import dataclasses
import math
from pathlib import Path

import numpy as np
import pytest

from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.kinematics.ik import (
    IkError,
    IKResult,
    available_solvers,
    get_solver,
    rotation_error,
    rotation_from_rpy,
    solve_ik,
)
from robotic_simulator.model import RobotModel, load_robot

ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture(scope="module")
def scara() -> RobotModel:
    return load_robot(ROOT / "robots" / "scara.yaml")


def test_builtin_solvers_are_registered() -> None:
    assert {"dls", "scara_analytic"} <= set(available_solvers())
    assert get_solver("dls").name == "dls"
    assert get_solver("scara_analytic").name == "scara_analytic"


def test_unknown_solver_suggests_a_name() -> None:
    with pytest.raises(
        IkError, match="unknown IK solver 'scara_analytc' \\(did you mean 'scara_analytic'\\?\\)"
    ):
        get_solver("scara_analytc")


def test_result_fields(scara: RobotModel) -> None:
    res = solve_ik(scara, [0.26, -0.30, 0.15], scara.home)
    assert isinstance(res, IKResult)
    assert len(res.q) == 4 and all(isinstance(v, float) for v in res.q)
    assert res.ok and not res.clamped
    assert res.requested == (0.26, -0.30, 0.15)
    assert res.target == pytest.approx(res.requested, abs=1e-15)
    assert res.solver == "scara_analytic"
    assert res.iterations >= 1
    assert res.ms > 0
    with pytest.raises(dataclasses.FrozenInstanceError):
        res.ok = False  # type: ignore[misc]


def test_end_effector_defaults_to_the_first_and_is_checked(scara: RobotModel) -> None:
    assert solve_ik(scara, [0.26, -0.30, 0.15], scara.home, "suction_cup").ok
    with pytest.raises(
        IkError, match="no end effector 'suction' \\(did you mean 'suction_cup'\\?\\)"
    ):
        solve_ik(scara, [0.26, -0.30, 0.15], scara.home, "suction")


@pytest.mark.parametrize("seed", [[0.0, 0.0, 0.1], [0.0, 0.0, 0.1, math.nan]])
def test_bad_seed_is_rejected(scara: RobotModel, seed: list[float]) -> None:
    with pytest.raises(IkError, match="seed must be 4 finite joint values"):
        solve_ik(scara, [0.26, -0.30, 0.15], seed)


def test_bad_target_is_rejected(scara: RobotModel) -> None:
    with pytest.raises(IkError, match="three finite numbers"):
        solve_ik(scara, [0.26, math.inf, 0.15], scara.home)


def test_seed_outside_the_limits_is_clamped_first(scara: RobotModel) -> None:
    res = solve_ik(scara, [0.26, -0.30, 0.15], [9.0, -9.0, 2.0, 9.0])
    assert res.ok


def test_result_is_inside_the_joint_limits(scara: RobotModel) -> None:
    for xyz in ([0.0, 0.7, 0.1], [0.1, 0.1, 5.0], [-0.5, 0.2, -2.0]):
        res = solve_ik(scara, xyz, scara.home)
        for value, joint in zip(res.q, scara.moving_joints, strict=True):
            assert joint.limits.lower <= value <= joint.limits.upper  # type: ignore[operator]


# --------------------------------------------------------------------------
@pytest.mark.parametrize(
    "rpy", [(0.0, 0.0, 0.0), (0.3, -0.2, 1.1), (math.pi, 0.0, 0.0), (0.0, math.pi / 2, 0.0)]
)
def test_rotation_helpers(rpy: tuple[float, float, float]) -> None:
    r = rotation_from_rpy(rpy)
    assert r @ r.T == pytest.approx(np.eye(3), abs=1e-12)
    assert rotation_error(r, r) == pytest.approx(np.zeros(3), abs=1e-12)
    # The error vector, applied as a rotation, takes ``current`` onto ``wanted``.
    current = rotation_from_rpy((0.1, 0.2, -0.3))
    e = rotation_error(current, r)
    angle = float(np.linalg.norm(e))
    k = e / angle if angle > 0 else np.array([1.0, 0, 0])
    kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    turn = np.eye(3) + math.sin(angle) * kx + (1 - math.cos(angle)) * kx @ kx
    assert turn @ current == pytest.approx(r, abs=1e-9)


def test_rotation_from_rpy_matches_the_fk_origin_convention() -> None:
    from robotic_simulator.kinematics.fk import origin_transform
    from robotic_simulator.model.robot import Origin

    rpy = (0.4, -0.7, 2.0)
    assert rotation_from_rpy(rpy) == pytest.approx(
        origin_transform(Origin(rpy=rpy))[:3, :3], abs=1e-15
    )


def test_full_orientation_keeps_the_seed_orientation_by_default(scara: RobotModel) -> None:
    # The SCARA plugin holds the tool yaw, so 'full' with the default rotation is met exactly.
    model = dataclasses.replace(scara, ik=dataclasses.replace(scara.ik, orientation="full"))
    res = solve_ik(model, [0.26, -0.30, 0.15], [0.0, 0.0, 0.15, 0.0])
    assert res.ok and res.tilt_rad < 1e-12
    pose = forward_kinematics(model, res.q).end_effectors["suction_cup"]
    assert pose[:3, :3] == pytest.approx(np.eye(3), abs=1e-12)
