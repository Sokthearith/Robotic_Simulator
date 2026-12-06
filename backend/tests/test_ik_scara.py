"""The ``scara_analytic`` IK plugin, Phase 1.5 Step 4.

Acceptance: on v4's path samples the plugin's error is 0 (as v4). Stronger
here: on every v4 IK step (three paths and the random set, 695 solves) it
gives v4's joint vector to 1e-12 rad, v4's target and v4's clamping. The
geometry comes from the robot file, so a mirrored SCARA solves exactly too.
"""

from __future__ import annotations

import dataclasses
import json
import math
import random
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.kinematics.ik import IkError, joint_bounds, solve_ik
from robotic_simulator.kinematics.plugins.scara_analytic import scara_geometry
from robotic_simulator.model import RobotModel, load_robot
from robotic_simulator.model.robot import Joint, Origin

ROOT = Path(__file__).resolve().parents[2]
GOLDEN = json.loads((Path(__file__).parent / "golden" / "v4_fk_ik.json").read_text("utf-8"))
V4_IK = GOLDEN["robots"]["scara"]["ik"]
API_ROUNDING = 1e-6  # m: v4 results are written with 6 decimals
EXACT = 1e-12


@pytest.fixture(scope="module")
def scara() -> RobotModel:
    return load_robot(ROOT / "robots" / "scara.yaml")


def zup(p: dict[str, float] | list[float]) -> list[float]:
    """v4 (x, y, z), Y-up, -> Z-up (x, -z, y)."""
    x, y, z = (p["x"], p["y"], p["z"]) if isinstance(p, dict) else p
    return [x, -z, y]


@pytest.mark.parametrize("path", list(V4_IK))
def test_reproduces_v4_on_every_golden_step(scara: RobotModel, path: str) -> None:
    seed: tuple[float, ...] = scara.home  # v4 starts every sequence at home
    for step in V4_IK[path]:
        v4: dict[str, Any] = step["result"]
        res = solve_ik(scara, zup(step["target"]), seed)
        assert res.q == pytest.approx(step["q"], abs=EXACT)
        assert res.target == pytest.approx(zup(v4["target_pos"]), abs=API_ROUNDING)
        assert res.requested == pytest.approx(zup(step["target"]), abs=0)
        assert res.clamped == v4["clamped"]
        assert res.ok == (not v4["clamped"])  # no workspace block: clamped means out of reach
        assert res.error_m < EXACT
        assert res.tilt_rad == 0.0
        assert res.solver == "scara_analytic"
        seed = res.q


@pytest.mark.parametrize("path", ["lissajous", "circle", "box"])
def test_v4_paths_have_zero_error_and_no_clamping(scara: RobotModel, path: str) -> None:
    seed: tuple[float, ...] = scara.home
    for step in V4_IK[path]:
        res = solve_ik(scara, zup(step["target"]), seed)
        assert res.ok and not res.clamped
        assert res.error_m < EXACT
        seed = res.q


# --------------------------------------------------------------------------
# Generic geometry: a SCARA built differently still solves exactly.
def _with_joint(model: RobotModel, name: str, **changes: Any) -> RobotModel:
    joints = tuple(dataclasses.replace(j, **changes) if j.name == name else j for j in model.joints)
    return dataclasses.replace(model, joints=joints)


def mirrored(model: RobotModel) -> RobotModel:
    """Every axis flipped, the stroke moving up, the arm turned 30 degrees at q = 0."""
    m = _with_joint(
        model, "base_yaw", axis=(0.0, 0.0, -1.0), origin=Origin(rpy=(0, 0, math.radians(30)))
    )
    m = _with_joint(m, "elbow_yaw", axis=(0.0, 0.0, -1.0))
    m = _with_joint(m, "z_stroke", axis=(0.0, 0.0, 1.0), origin=Origin(xyz=(0.0, -0.30, 0.12)))
    return _with_joint(m, "tool_roll", axis=(0.0, 0.0, -1.0))


@pytest.mark.parametrize("variant", ["scara", "mirrored"])
def test_round_trip_on_random_reachable_targets(scara: RobotModel, variant: str) -> None:
    model = scara if variant == "scara" else mirrored(scara)
    lower, upper = joint_bounds(model)
    geometry = scara_geometry(model, "suction_cup")
    r_min, r_max = geometry.reach()
    rng = random.Random(4)
    checked = 0
    for _ in range(1000):
        q = np.array([rng.uniform(lo, hi) for lo, hi in zip(lower, upper, strict=True)])
        target = forward_kinematics(model, q).end_effectors["suction_cup"][:3, 3]
        seed = [rng.uniform(lo, hi) for lo, hi in zip(lower, upper, strict=True)]
        res = solve_ik(model, target, seed)
        reached = forward_kinematics(model, res.q).end_effectors["suction_cup"][:3, 3]
        if not r_min <= np.linalg.norm(target[:2] - geometry.base) <= r_max:
            assert res.clamped and not res.ok  # inside v4's 1 mm reach margin: pulled onto it
            continue
        checked += 1
        assert res.ok, (q, res)
        assert np.linalg.norm(reached - target) < 1e-9
    assert checked > 950


def test_tool_roll_holds_the_tool_yaw(scara: RobotModel) -> None:
    for model in (scara, mirrored(scara)):
        yaw0 = forward_kinematics(model, [0, 0, 0, 0]).end_effectors["suction_cup"][:3, 0]
        res = solve_ik(model, [0.3, -0.3, 0.1], model.home)
        x_axis = forward_kinematics(model, res.q).end_effectors["suction_cup"][:3, 0]
        assert x_axis == pytest.approx(yaw0, abs=1e-12)


def test_a_target_on_the_shoulder_axis_goes_to_full_reach_along_the_home_direction(
    scara: RobotModel,
) -> None:
    res = solve_ik(scara, [0.0, 0.0, 0.1], scara.home)
    assert res.clamped and not res.ok
    assert res.target == pytest.approx((0.0, -0.649, 0.1), abs=EXACT)


# --------------------------------------------------------------------------
# Robots that are not SCARAs are refused with a clear message.
def _scara_solver(model: RobotModel) -> RobotModel:
    return dataclasses.replace(model, ik=dataclasses.replace(model.ik, solver="scara_analytic"))


def test_refuses_a_robot_with_the_wrong_joint_count() -> None:
    model = _scara_solver(load_robot(ROOT / "robots" / "two_link_arm.yaml"))
    with pytest.raises(IkError, match="needs exactly 4 moving joints.*found 2.*solver: dls"):
        solve_ik(model, [0.3, 0.2, 0.15], model.home)


def test_refuses_the_six_axis_arm() -> None:
    model = _scara_solver(load_robot(ROOT / "robots" / "articulated.yaml"))
    with pytest.raises(IkError, match="found 6"):
        solve_ik(model, [0.3, 0.2, 0.15], model.home)


def test_refuses_a_tilted_axis(scara: RobotModel) -> None:
    model = _with_joint(scara, "elbow_yaw", axis=(0.0, 0.6, 0.8))
    with pytest.raises(
        IkError, match="elbow yaw joint 'elbow_yaw' must turn or slide about a vertical"
    ):
        solve_ik(model, [0.3, -0.3, 0.1], model.home)


def test_refuses_an_end_effector_off_the_roll_axis(scara: RobotModel) -> None:
    ee = dataclasses.replace(scara.end_effectors[0], origin=Origin(xyz=(0.05, 0.0, -0.10)))
    model = dataclasses.replace(scara, end_effectors=(ee,))
    with pytest.raises(IkError, match="must lie on the tool-roll axis"):
        solve_ik(model, [0.3, -0.3, 0.1], model.home)


def test_refuses_a_wrong_joint_type(scara: RobotModel) -> None:
    joint: Joint = scara.joint("z_stroke")
    model = _with_joint(scara, "z_stroke", type="revolute", limits=joint.limits)
    with pytest.raises(IkError, match="'z_stroke' should be the Z stroke \\(prismatic\\)"):
        solve_ik(model, [0.3, -0.3, 0.1], model.home)
