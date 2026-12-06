"""The geometric Jacobian (``kinematics.jacobian``), Phase 1.5 Step 4.

Every column is checked against central finite differences of the FK: the
linear rows against the TCP position, the angular rows against the TCP
rotation. That covers revolute, continuous and prismatic joints, branches
(zero columns) and every robot file.
"""

from __future__ import annotations

import math
import random
from pathlib import Path

import numpy as np
import pytest
from test_fk import all_models, branched, random_q

from robotic_simulator.kinematics import forward_kinematics, jacobian
from robotic_simulator.model import RobotModel, load_robot

ROOT = Path(__file__).resolve().parents[2]
STEP = 1e-6  # rad or m
# Central differences: truncation ~ STEP^2 and rounding ~ 1e-16 / STEP.
FD_TOL = 1e-8


def finite_difference(model: RobotModel, q: list[float], ee: str) -> np.ndarray:
    columns = []
    for i in range(len(q)):
        plus, minus = list(q), list(q)
        plus[i] += STEP
        minus[i] -= STEP
        a = forward_kinematics(model, plus).end_effectors[ee]
        b = forward_kinematics(model, minus).end_effectors[ee]
        linear = (a[:3, 3] - b[:3, 3]) / (2 * STEP)
        # R(q+h) R(q-h)^T ~ I + [w]x * 2h for small h.
        r = a[:3, :3] @ b[:3, :3].T
        angular = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]]) / (4 * STEP)
        columns.append(np.concatenate([linear, angular]))
    return np.array(columns).T


@pytest.mark.parametrize("model", all_models(), ids=lambda m: m.name)
def test_matches_finite_differences(model: RobotModel) -> None:
    rng = random.Random(11)
    for _ in range(50):
        q = random_q(model, rng)
        for ee in model.end_effectors:
            jac = jacobian(model, q, ee.name)
            assert jac.shape == (6, len(model.joint_order))
            assert np.allclose(jac, finite_difference(model, q, ee.name), rtol=0, atol=FD_TOL)


def test_two_link_arm_by_hand() -> None:
    """Stretched out along +X: both joints push the tip along +Y."""
    model = load_robot(ROOT / "robots" / "two_link_arm.yaml")
    jac = jacobian(model, [0.0, 0.0], "tip")
    # Shoulder: z x (0.55, 0, 0.03) = (0, 0.55, 0); elbow: z x (0.25, 0, 0) = (0, 0.25, 0).
    expected = np.array(
        [
            [0.0, 0.0],
            [0.55, 0.25],
            [0.0, 0.0],
            [0.0, 0.0],
            [0.0, 0.0],
            [1.0, 1.0],
        ]
    )
    assert np.allclose(jac, expected, rtol=0, atol=1e-12)


def test_prismatic_column_is_its_axis() -> None:
    model = load_robot(ROOT / "robots" / "scara.yaml")
    jac = jacobian(model, list(model.home), "suction_cup")
    stroke = model.joint_order.index("z_stroke")
    assert jac[:, stroke] == pytest.approx([0, 0, -1, 0, 0, 0], abs=1e-12)


def test_joints_on_other_branches_have_zero_columns() -> None:
    model = branched()
    q = random_q(model, random.Random(12))
    order = model.joint_order
    left = jacobian(model, q, "left_tip")
    right = jacobian(model, q, "right_tip")
    for name in ("right_spin",):
        assert not left[:, order.index(name)].any()
    for name in ("left_shoulder", "left_extend"):
        assert not right[:, order.index(name)].any()
    assert left[:, order.index("torso_yaw")].any() and right[:, order.index("torso_yaw")].any()
    # An end effector on the base link moves with nothing.
    assert not jacobian(model, q, "base_camera").any()


def test_reuses_a_given_fk() -> None:
    model = load_robot(ROOT / "robots" / "articulated.yaml")
    q = random_q(model, random.Random(13))
    fk = forward_kinematics(model, q)
    assert np.array_equal(jacobian(model, q, "gripper", fk=fk), jacobian(model, q, "gripper"))


def test_unknown_end_effector_is_an_error() -> None:
    model = load_robot(ROOT / "robots" / "articulated.yaml")
    with pytest.raises(ValueError, match="no end effector 'tcp' \\(known: gripper\\)"):
        jacobian(model, list(model.home), "tcp")


def test_rank_drops_at_the_articulated_wrist_singularity() -> None:
    """Wrist pitch 0 lines up the forearm and tool rolls: one direction is lost."""
    model = load_robot(ROOT / "robots" / "articulated.yaml")
    q = [0.3, 0.4, -0.9, 0.2, 0.0, 0.5]
    assert np.linalg.matrix_rank(jacobian(model, q, "gripper"), tol=1e-9) == 5
    q[4] = math.radians(30)
    assert np.linalg.matrix_rank(jacobian(model, q, "gripper"), tol=1e-9) == 6
