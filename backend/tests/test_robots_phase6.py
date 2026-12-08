"""The Phase 6 robots (P6-T11, docs/PLAN-phase-6.md Step 6, Done-when 6).

Three new robot files, each needing no code: ``dh_6dof`` (the owner's v6 6-DOF
preset as a D-H table), ``cartesian_gantry`` (three prismatic joints) and
``dclab_arm`` (a 3-joint arm like the owner's ESP32 + CAN + ODrive bench, with
1:100 gearboxes and GLB meshes). For each one:

- it loads with no problems and the main app's ``GET /api/robots`` lists it;
- every moving joint has lower, upper, velocity and acceleration limits;
- every link has collision primitives, and the home pose is collision-free;
- IK -> FK round trip on random reachable targets;
- its demo paths, solved one sample after another as the browser self-test
  does (180 samples each), stay within the joint limits, reach every target
  to 0.1 mm without clamping, and never collide.
"""

from __future__ import annotations

import importlib.util
import math
import random
import sys
from collections.abc import Callable
from pathlib import Path

import numpy as np
import pytest
from fastapi.testclient import TestClient

from robotic_simulator.api.app import create_app
from robotic_simulator.collision.checker import check, collision_parts
from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.kinematics.ik import joint_bounds, solve_ik
from robotic_simulator.kinematics.workspace import project_target
from robotic_simulator.model import RobotCatalog, RobotModel
from robotic_simulator.model.robot import DisplayPaths

ROOT = Path(__file__).resolve().parents[2]
ROBOTS = ROOT / "robots"
CATALOG = RobotCatalog(ROBOTS)
NEW = ["dh_6dof", "cartesian_gantry", "dclab_arm"]
DEG = math.pi / 180
TOL = 1e-4  # m: 0.1 mm, the self-test's IK error bound

_spec = importlib.util.spec_from_file_location("make_glb", ROOT / "tools" / "make_glb.py")
assert _spec is not None and _spec.loader is not None
make_glb = importlib.util.module_from_spec(_spec)
sys.modules["make_glb"] = make_glb
_spec.loader.exec_module(make_glb)


@pytest.fixture(scope="module", params=NEW)
def robot(request: pytest.FixtureRequest) -> RobotModel:
    return CATALOG.load(request.param)


def tcp(model: RobotModel, q: tuple[float, ...] | np.ndarray) -> np.ndarray:
    return forward_kinematics(model, q).end_effectors[model.end_effectors[0].name][:3, 3]


# ---- the demo paths, as frontend/src/app/paths.ts draws them ---------------------
PERIOD = {"lissajous": 2 * math.pi, "circle": 2 * math.pi, "box": 7.5}


def _smoothstep(u: float) -> float:
    u = min(1.0, max(0.0, u))
    return u * u * (3 - 2 * u)


def path_target(paths: DisplayPaths, kind: str, t: float) -> list[float]:
    if kind == "lissajous":
        li = paths.lissajous
        assert li is not None
        return [li.center[i] + li.amplitude[i] * math.sin(li.frequency[i] * t) for i in range(3)]
    if kind == "circle":
        c = paths.circle
        assert c is not None
        return [
            c.center[0] + c.radius * math.cos(t),
            c.center[1] - c.radius * math.sin(t),
            c.center[2],
        ]
    b = paths.box  # pick and place: six eased moves
    assert b is not None
    phase = (t * 0.8) % 6
    k, u = int(phase), _smoothstep(phase - int(phase))
    lerp: Callable[[float, float], float] = lambda p, q: p + (q - p) * u  # noqa: E731
    (ax, ay), (bx, by), hi, lo = b.a, b.b, b.z_high, b.z_low
    return [
        [ax, ay, lerp(hi, lo)],
        [ax, ay, lerp(lo, hi)],
        [lerp(ax, bx), lerp(ay, by), hi],
        [bx, by, lerp(hi, lo)],
        [bx, by, lerp(lo, hi)],
        [lerp(bx, ax), lerp(by, ay), hi],
    ][k]


# ---- every new robot ------------------------------------------------------------
def test_the_main_app_lists_the_new_robots() -> None:
    listed = {r["name"]: r for r in TestClient(create_app(web_dir=None)).get("/api/robots").json()}
    for name in NEW:
        assert name in listed, name
        assert listed[name]["problems"] == [], name
        assert listed[name]["source"] == "builtin"


def test_loads_cleanly_with_full_limits(robot: RobotModel) -> None:
    assert robot.warnings == ()
    for joint in robot.moving_joints:
        lim = joint.limits
        assert None not in (lim.lower, lim.upper, lim.velocity, lim.acceleration), joint.name
        assert lim.lower < lim.upper  # type: ignore[operator]
    assert robot.ik.solver == "dls"
    assert robot.display.paths.lissajous and robot.display.paths.circle and robot.display.paths.box


def test_every_link_has_collision_primitives_and_home_is_clear(robot: RobotModel) -> None:
    colliding_links = {part.link for part in collision_parts(robot)}
    assert colliding_links == {link.name for link in robot.links}
    report = check(robot, forward_kinematics(robot, robot.home))
    assert report.ok, report.pairs


def test_ik_round_trip_on_random_reachable_targets(robot: RobotModel) -> None:
    """Targets are the FK of random in-limit poses that the workspace rules leave alone."""
    lower, upper = joint_bounds(robot)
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


# ---- dh_6dof: the v6 preset, row for row -----------------------------------------
# (theta deg, d mm, a mm, alpha deg, lower deg, upper deg), legacy/v6 kinematics.js PRESETS
V6_ARTICULATED6 = [
    (0, 150, 0, 90, -170, 170),
    (90, 0, 250, 0, -60, 110),
    (0, 0, 0, 90, -140, 30),
    (0, 220, 0, -90, -170, 170),
    (0, 0, 0, 90, -110, 110),
    (0, 80, 0, 0, -180, 180),
]


def _a(theta: float, d: float, a: float, alpha: float) -> np.ndarray:
    """The textbook D-H matrix Rz(theta) Tz(d) Tx(a) Rx(alpha)."""
    ct, st, ca, sa = math.cos(theta), math.sin(theta), math.cos(alpha), math.sin(alpha)
    return np.array(
        [
            [ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0, sa, ca, d],
            [0, 0, 0, 1],
        ]
    )


def test_dh_6dof_is_the_v6_preset() -> None:
    model = CATALOG.load("dh_6dof")
    assert len(model.moving_joints) == 6
    rows = zip(model.moving_joints, V6_ARTICULATED6, strict=True)
    for joint, (theta, d, a, alpha, lo, hi) in rows:
        assert joint.dh is not None
        got = (joint.dh.theta, joint.dh.d, joint.dh.a, joint.dh.alpha)
        assert got == pytest.approx((theta * DEG, d / 1000, a / 1000, alpha * DEG), abs=1e-12)
        assert (joint.limits.lower, joint.limits.upper) == pytest.approx((lo * DEG, hi * DEG))


def test_dh_6dof_fk_is_the_product_of_the_d_h_matrices() -> None:
    model = CATALOG.load("dh_6dof")
    lower, upper = joint_bounds(model)
    rng = np.random.default_rng(6)
    for _ in range(1000):
        q = rng.uniform(lower, upper)
        product = np.eye(4)
        for qi, (theta, d, a, alpha, _lo, _hi) in zip(q, V6_ARTICULATED6, strict=True):
            product = product @ _a(theta * DEG + qi, d / 1000, a / 1000, alpha * DEG)
        got = forward_kinematics(model, q).end_effectors["tool_tip"]
        np.testing.assert_allclose(got, product, atol=1e-9)


def test_dh_6dof_home_points_the_tool_down() -> None:
    model = CATALOG.load("dh_6dof")
    pose = forward_kinematics(model, model.home).end_effectors["tool_tip"]
    np.testing.assert_allclose(pose[:3, 2], [0, 0, -1], atol=1e-9)


# ---- cartesian_gantry: the tool moves by exactly the joint values ------------------
def test_gantry_is_three_prismatic_joints_moving_the_tool_straight() -> None:
    model = CATALOG.load("cartesian_gantry")
    assert [j.type for j in model.moving_joints] == ["prismatic"] * 3
    zero = tcp(model, (0.0, 0.0, 0.0))
    np.testing.assert_allclose(zero, [-0.12, -0.2, 0.28], atol=1e-12)
    rng = np.random.default_rng(6)
    lower, upper = joint_bounds(model)
    for _ in range(100):
        qx, qy, qz = rng.uniform(lower, upper)
        # x and y slide along +X and +Y; z moves the tool down (axis -Z)
        np.testing.assert_allclose(tcp(model, (qx, qy, qz)), zero + [qx, qy, -qz], atol=1e-12)


# ---- dclab_arm: the owner's bench hardware and the GLB meshes ----------------------
def test_dclab_arm_maps_every_joint_through_a_1_to_100_gearbox() -> None:
    model = CATALOG.load("dclab_arm")
    channels = []
    for joint in model.moving_joints:
        hw = joint.hardware
        assert hw is not None, joint.name
        assert hw.device == "esp32_odrive" and hw.gear_ratio == 100  # 1:100 gearbox
        assert (hw.direction, hw.zero_offset) == (1, 0)
        channels.append(hw.channel)
    assert channels == [0, 1, 2]


def test_dclab_arm_draws_committed_up_to_date_glb_meshes() -> None:
    model = CATALOG.load("dclab_arm")
    uris = {s.params["uri"] for link in model.links for s in link.visuals if s.shape == "mesh"}
    made = make_glb.dclab_meshes()
    assert uris == {f"meshes/dclab/{name}" for name in made}
    for name, data in made.items():
        assert (ROBOTS / "meshes" / "dclab" / name).read_bytes() == data, (
            f"run: python tools/make_glb.py ({name} is out of date)"
        )
