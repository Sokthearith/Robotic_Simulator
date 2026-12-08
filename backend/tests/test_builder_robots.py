"""The four robots the builder's templates added (Phase 7, P7-T12):
``cylindrical``, ``polar``, ``desktop_3axis`` and ``pan_tilt`` in ``robots/``.

Each passes the robot-file suite of the Phase 6 robots
(``test_robots_phase6.py``): it loads cleanly with full limits, every link has
collision shapes and home is clear, IK round-trips on random reachable
targets, and its demo paths are reached within the limits without collision.
Each one's D-H rows are its builder template's, so the builder opens it as it
is.
"""

from __future__ import annotations

import math
import random

import numpy as np
import pytest
import yaml
from fastapi.testclient import TestClient
from test_robots_phase6 import PERIOD, ROBOTS, TOL, path_target

from robotic_simulator.api.app import create_app
from robotic_simulator.collision.checker import check, collision_parts
from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.kinematics.ik import joint_bounds, solve_ik
from robotic_simulator.kinematics.reach import joint_ranges
from robotic_simulator.kinematics.workspace import project_target
from robotic_simulator.model import RobotCatalog, RobotModel
from robotic_simulator.model.builder import arm_joints, template_draft
from robotic_simulator.model.builder import catalog as cat
from robotic_simulator.model.loader import load_robot_text

CATALOG = RobotCatalog(ROBOTS)
TEMPLATE = {
    "cylindrical": "cylindrical",
    "polar": "polar",
    "desktop_3axis": "desktop",
    "pan_tilt": "pantilt",
}
DEG = math.pi / 180


@pytest.fixture(scope="module", params=list(TEMPLATE))
def robot(request: pytest.FixtureRequest) -> RobotModel:
    return CATALOG.load(request.param)


def tcp(model: RobotModel, q: tuple[float, ...] | np.ndarray) -> np.ndarray:
    return forward_kinematics(model, q).end_effectors[model.end_effectors[0].name][:3, 3]


def test_the_main_app_lists_them() -> None:
    listed = {r["name"]: r for r in TestClient(create_app(web_dir=None)).get("/api/robots").json()}
    for name in TEMPLATE:
        assert listed[name]["problems"] == [], name
        assert listed[name]["source"] == "builtin"


def test_loads_cleanly_with_full_limits(robot: RobotModel) -> None:
    assert robot.warnings == ()
    for joint in robot.moving_joints:
        lim = joint.limits
        assert None not in (lim.velocity, lim.acceleration), joint.name
        if joint.type != "continuous":
            assert lim.lower is not None and lim.upper is not None and lim.lower < lim.upper
    assert robot.ik.solver == "dls"
    assert robot.display.paths.circle is not None


def test_every_link_has_collision_shapes_and_home_is_clear(robot: RobotModel) -> None:
    assert {p.link for p in collision_parts(robot)} == {link.name for link in robot.links}
    report = check(robot, forward_kinematics(robot, robot.home))
    assert report.ok, report.pairs


def test_ik_round_trip_on_random_reachable_targets(robot: RobotModel) -> None:
    lower, upper = joint_ranges(robot)  # continuous joints: one turn
    rng = random.Random(6)
    errors: list[float] = []
    while len(errors) < 200:
        q = np.array([rng.uniform(lo, hi) for lo, hi in zip(lower, upper, strict=True)])
        target = tcp(robot, q)
        if project_target(robot.ik, target)[1]:
            continue
        res = solve_ik(robot, target, robot.home)
        errors.append(float(np.linalg.norm(tcp(robot, res.q) - target)))
    share = sum(e <= TOL for e in errors) / len(errors)
    assert share >= 0.99, f"{share:.1%} within 0.1 mm"


@pytest.mark.parametrize("kind", ["lissajous", "circle", "box"])
def test_demo_paths_are_reached_within_limits_without_collision(
    robot: RobotModel, kind: str
) -> None:
    if getattr(robot.display.paths, kind) is None:
        pytest.skip(f"{robot.name} has no {kind} path")
    lower, upper = joint_bounds(robot)
    seed: tuple[float, ...] = robot.home
    for i in range(180):
        target = path_target(robot.display.paths, kind, PERIOD[kind] * i / 180)
        res = solve_ik(robot, target, seed)
        assert res.ok and not res.clamped and res.error_m < TOL, (i, target, res)
        q = np.array(res.q)
        assert np.all(q >= lower - 1e-12) and np.all(q <= upper + 1e-12), (i, res.q)
        report = check(robot, forward_kinematics(robot, res.q))
        assert report.ok, (i, target, report.pairs)
        seed = res.q


@pytest.mark.parametrize(("name", "template"), list(TEMPLATE.items()))
def test_the_rows_are_the_builder_templates(name: str, template: str) -> None:
    model = CATALOG.load(name)
    rows = cat.template(template)
    assert rows is not None
    arm = [j["name"] for j in arm_joints(template_draft(template))]
    for joint_name, row in zip(arm, rows.rows, strict=True):
        joint = model.joint(joint_name)
        assert joint.dh is not None
        assert (joint.dh.theta, joint.dh.d, joint.dh.a, joint.dh.alpha) == pytest.approx(
            (row.theta * DEG, row.d / 1000, row.a / 1000, row.alpha * DEG), abs=1e-12
        )
    built = load_robot_text(yaml.safe_dump(template_draft(template), sort_keys=False))
    zeros = [0.0] * len(model.joint_order)
    assert tcp(model, zeros) == pytest.approx(tcp(built, zeros), abs=1e-9)
