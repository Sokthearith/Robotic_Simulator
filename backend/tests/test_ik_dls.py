"""The generic damped-least-squares IK solver (``kinematics.ik_dls``), Phase 1.5 Step 4.

Acceptance (docs/PLAN-phase-1.5.md, Step 4):

- v4 path samples (circle, box, Lissajous; 180 each), solved in sequence from
  the home pose as the browser does: max error <= v4, no clamping, no
  interference. v4's own errors are recomputed here, unrounded, with the legacy
  engine. Interference: there is no Python collision check yet (Phase 2), so
  every pose must stay within 1e-3 rad of v4's pose, which v4's self-test
  found interference-free (``legacy/v4/robot_visualizer_4_selftest.json``).
  The browser self-test checks interference itself once IK runs over the
  WebSocket (Step 5).
- IK -> FK round trip on 1,000 random reachable targets: >= 99.5% within 0.1 mm.
- 6-DOF solve under 5 ms median on the paths (60 Hz interactive).
"""

from __future__ import annotations

import dataclasses
import json
import math
import random
import statistics
from pathlib import Path

import numpy as np
import pytest

from robotic_simulator.kinematics import ik_dls
from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.kinematics.ik import IkProblem, joint_bounds, solve_ik
from robotic_simulator.kinematics.legacy_articulated import LegacyArticulatedEngine
from robotic_simulator.kinematics.legacy_geometry import ROBOT_GEOMETRY
from robotic_simulator.kinematics.workspace import project_target
from robotic_simulator.math3d import Vec3
from robotic_simulator.model import RobotModel, load_robot

ROOT = Path(__file__).resolve().parents[2]
GOLDEN = json.loads((Path(__file__).parent / "golden" / "v4_fk_ik.json").read_text("utf-8"))
V4_IK = GOLDEN["robots"]["articulated"]["ik"]
PATHS = ["lissajous", "circle", "box"]
SAME_POSE = 1e-3  # rad: "the same pose as v4" for the interference argument
ROUND_TRIP_TOL = 1e-4  # m (0.1 mm)
ROUND_TRIP_SHARE = 0.995
ROUND_TRIPS = 1000


def load(name: str) -> RobotModel:
    return load_robot(ROOT / "robots" / f"{name}.yaml")


@pytest.fixture(scope="module")
def arm() -> RobotModel:
    return load("articulated")


def zup(p: list[float]) -> list[float]:
    """v4 (x, y, z), Y-up, -> Z-up (x, -z, y)."""
    return [p[0], -p[2], p[1]]


def tcp(model: RobotModel, q: tuple[float, ...] | np.ndarray, ee: str | None = None) -> np.ndarray:
    name = ee or model.end_effectors[0].name
    return forward_kinematics(model, q).end_effectors[name][:3, 3]


def v4_path_error(path: str) -> float:
    """v4's own max path error (m), unrounded, from the legacy engine."""
    engine = LegacyArticulatedEngine(ROBOT_GEOMETRY["articulated"])
    worst = 0.0
    for step in V4_IK[path]:
        target = Vec3(*step["target"])
        engine.solve_ik(target)
        worst = max(worst, (target - engine.forward_kinematics()[0]).norm())
    return worst


# --------------------------------------------------------------------------
# Acceptance
@pytest.mark.parametrize("path", PATHS)
def test_v4_paths(arm: RobotModel, path: str) -> None:
    seed: tuple[float, ...] = arm.home
    worst = worst_tilt = worst_pose = 0.0
    for step in V4_IK[path]:
        res = solve_ik(arm, zup(step["target"]), seed)
        assert res.ok and not res.clamped, (step["target"], res)
        assert res.solver == "dls"
        worst = max(worst, res.error_m)
        worst_tilt = max(worst_tilt, res.tilt_rad)
        worst_pose = max(worst_pose, max(abs(a - b) for a, b in zip(res.q, step["q"], strict=True)))
        seed = res.q
    assert worst <= v4_path_error(path)
    assert worst <= 2e-6  # in practice: 1 µm (v4: up to 18 µm)
    assert worst_tilt < math.radians(0.01)
    assert worst_pose < SAME_POSE


@pytest.mark.parametrize("name", ["articulated", "two_link_arm"])
def test_round_trip_on_random_reachable_targets(name: str) -> None:
    """Cold start from home, as for a target typed in. Reachable: the FK of a random
    in-limit pose that the workspace projection leaves alone."""
    model = load(name)
    lower, upper = joint_bounds(model)
    rng = random.Random(1)
    errors = []
    while len(errors) < ROUND_TRIPS:
        q = np.array([rng.uniform(lo, hi) for lo, hi in zip(lower, upper, strict=True)])
        target = tcp(model, q)
        if project_target(model.ik, target)[1]:
            continue
        res = solve_ik(model, target, model.home)
        errors.append(float(np.linalg.norm(tcp(model, res.q) - target)))
    share = sum(e <= ROUND_TRIP_TOL for e in errors) / len(errors)
    assert share >= ROUND_TRIP_SHARE, f"{share:.1%} within 0.1 mm"


def test_six_axis_median_time_on_the_paths(arm: RobotModel) -> None:
    times = []
    for path in PATHS:
        seed: tuple[float, ...] = arm.home
        for step in V4_IK[path]:
            res = solve_ik(arm, zup(step["target"]), seed)
            times.append(res.ms)
            seed = res.q
    assert statistics.median(times) < 5.0


# --------------------------------------------------------------------------
# Behaviour
def test_out_of_reach_reports_the_closest_pose(arm: RobotModel) -> None:
    res = solve_ik(arm, [2.0, -2.0, 0.5], arm.home)
    assert not res.ok and res.clamped
    assert res.requested == (2.0, -2.0, 0.5)
    assert np.linalg.norm(np.array(res.target) - tcp(arm, res.q)) == pytest.approx(0, abs=1e-12)
    # Stretched towards the request: the reported point is on the line from the shoulder.
    shoulder = forward_kinematics(arm, res.q).joints[1].origin
    to_target = np.array(res.requested) - shoulder
    to_reached = np.array(res.target) - shoulder
    cos = to_target @ to_reached / (np.linalg.norm(to_target) * np.linalg.norm(to_reached))
    assert cos > 0.999


def test_not_ok_means_out_of_reach(arm: RobotModel) -> None:
    """On v4's random targets (many out of reach): every answer either reaches the
    target, or is more than 1 mm short and reports the point it reached."""
    seed: tuple[float, ...] = arm.home
    reached = 0
    for step in V4_IK["random"]:
        res = solve_ik(arm, zup(step["target"]), seed)
        if res.ok:
            reached += 1
            assert res.error_m <= arm.ik.position_tolerance
        else:
            assert res.clamped, (step["target"], res)
            assert res.error_m < 1e-12
            assert np.linalg.norm(np.array(res.target) - np.array(res.requested)) > 1e-3
        seed = res.q
    assert reached >= 110  # of 155; v4 reached 52 (its reach clamp moved the rest)


def test_workspace_projection_is_clamped_but_ok(arm: RobotModel) -> None:
    res = solve_ik(arm, [0.05, 0.05, 0.10], arm.home)  # inside the pedestal keep-out
    assert res.clamped and res.ok
    assert math.hypot(res.target[0], res.target[1]) == pytest.approx(0.24, abs=1e-12)
    assert res.error_m < 2e-6


def test_tool_down_is_held_where_possible(arm: RobotModel) -> None:
    res = solve_ik(arm, [0.40, 0.10, 0.20], arm.home)
    assert res.ok and res.tilt_rad < 1e-4
    approach = forward_kinematics(arm, res.q).end_effectors["gripper"][:3, 2]
    assert approach == pytest.approx([0, 0, -1], abs=1e-4)


def test_position_wins_over_tool_down(arm: RobotModel) -> None:
    """High up the tool can't point down; the position is still reached (v4 tilted too)."""
    res = solve_ik(arm, [0.10, 0.0, 0.85], arm.home)
    assert res.ok
    assert res.tilt_rad > math.radians(10)


def test_results_stay_inside_the_joint_limits(arm: RobotModel) -> None:
    lower, upper = joint_bounds(arm)
    for xyz in ([2.0, 0, 0.3], [-0.3, 0.0, 0.4], [0.0, 0.0, 2.0], [0.3, -0.3, 0.05]):
        q = np.array(solve_ik(arm, xyz, arm.home).q)
        assert np.all(q >= lower) and np.all(q <= upper)


def test_pure_and_repeatable(arm: RobotModel) -> None:
    a = solve_ik(arm, [0.3, -0.2, 0.3], arm.home)
    solve_ik(arm, [-0.4, 0.4, 0.6], a.q)
    solve_ik(arm, [2.0, 2.0, 2.0], arm.home)
    b = solve_ik(arm, [0.3, -0.2, 0.3], arm.home)
    assert a.q == b.q and a.target == b.target and a.iterations == b.iterations


def test_prefers_the_pose_near_the_seed() -> None:
    """Both elbow branches reach the target; each seed keeps its own."""
    model = load("two_link_arm")
    target = [0.35, 0.20, 0.15]
    up = solve_ik(model, target, [0.0, 0.8])
    down = solve_ik(model, target, [1.2, -0.8])
    assert up.ok and down.ok
    assert up.q[1] > 0 > down.q[1]


def test_leaves_a_joint_pinned_on_its_limit(arm: RobotModel) -> None:
    """Behind the base the yaw sits on its 170 deg stop; the other joints finish the job."""
    seed = (math.radians(170), 0.12, -1.74, 0.34, -1.55, math.pi)
    res = solve_ik(arm, [-0.274, 0.008, 0.469], seed)
    assert res.ok
    assert res.q[0] == pytest.approx(math.radians(170), abs=1e-12)
    assert res.error_m < 2e-6


def test_restarts_escape_the_wrong_elbow_branch() -> None:
    model = load("two_link_arm")
    target = tcp(model, [math.radians(-140), math.radians(-60)])
    problem = IkProblem(model, "tip", target, np.array(model.home), None)
    stuck, _ = ik_dls._iterate(problem, problem.seed, 0.0, model.ik.max_iterations)
    assert np.linalg.norm(tcp(model, stuck) - target) > 1e-3  # plain DLS from home fails
    res = solve_ik(model, target, model.home)
    assert res.ok


# --------------------------------------------------------------------------
# Other joint types and orientation modes
def _dls(model: RobotModel, **ik: object) -> RobotModel:
    return dataclasses.replace(model, ik=dataclasses.replace(model.ik, solver="dls", **ik))


def test_prismatic_joints_scara_with_dls() -> None:
    scara = load("scara")
    model = _dls(scara)
    lower, upper = joint_bounds(model)
    rng = random.Random(7)
    reached = 0
    for _ in range(100):
        q = np.array([rng.uniform(lo, hi) for lo, hi in zip(lower, upper, strict=True)])
        target = tcp(model, q)
        res = solve_ik(model, target, model.home)
        error = float(np.linalg.norm(tcp(model, res.q) - target))
        assert res.ok == (error <= model.ik.position_tolerance)
        reached += res.ok
    assert reached >= 99


def test_continuous_joints() -> None:
    model = load("two_link_arm")
    joints = tuple(
        dataclasses.replace(
            j, type="continuous", limits=dataclasses.replace(j.limits, lower=None, upper=None)
        )
        if j.name == "shoulder"
        else j
        for j in model.joints
    )
    model = dataclasses.replace(model, joints=joints)
    target = tcp(model, [3.0, 1.0])  # past the old 150 deg stop
    res = solve_ik(model, target, model.home)
    assert res.ok and res.error_m < 2e-6


def _rpy(r: np.ndarray) -> tuple[float, float, float]:
    """URDF rpy of a rotation matrix (away from pitch = ±90 deg)."""
    return (
        math.atan2(r[2, 1], r[2, 2]),
        math.asin(-max(-1.0, min(1.0, r[2, 0]))),
        math.atan2(r[1, 0], r[0, 0]),
    )


def test_full_orientation(arm: RobotModel) -> None:
    model = _dls(arm, orientation="full")
    rng = random.Random(3)
    lower, upper = joint_bounds(model)
    solved = 0
    for _ in range(20):
        q = np.array([rng.uniform(lo, hi) for lo, hi in zip(lower, upper, strict=True)])
        pose = forward_kinematics(model, q).end_effectors["gripper"]
        if project_target(model.ik, pose[:3, 3])[1]:
            continue
        res = solve_ik(model, pose[:3, 3], q * 0.8, target_rpy=_rpy(pose[:3, :3]))
        reached = forward_kinematics(model, res.q).end_effectors["gripper"]
        if res.ok:
            solved += 1
            assert np.linalg.norm(reached[:3, 3] - pose[:3, 3]) < 5e-5
            assert reached[:3, :3] == pytest.approx(pose[:3, :3], abs=2e-3)
        else:
            assert res.tilt_rad > 1e-3 or res.error_m > 5e-5
    assert solved >= 15


def test_orientation_none_ignores_the_tool(arm: RobotModel) -> None:
    model = _dls(arm, orientation="none")
    res = solve_ik(model, [0.10, 0.0, 0.85], arm.home)
    assert res.ok and res.tilt_rad == 0.0
