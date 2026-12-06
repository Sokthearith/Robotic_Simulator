"""robots/articulated.yaml and robots/scara.yaml reproduce the v4 robots exactly.

Two baselines, both in v4's Y-up frame, mapped with (x, y, z) -> (x, -z, y):

- ``golden/v4_fk_ik.json`` (from the v4 Python engines): the TCP position for
  hundreds of joint vectors, and the joint frame origins.
- ``golden/v4_parts.json`` (from the v4 mesh builders, via
  ``frontend/tests/unit/v4Parts.test.ts``): every part's shape, material and
  world pose at four joint poses.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import pytest
from reference_fk import (
    V4_TO_ZUP,
    column,
    end_effector_pose,
    from_three,
    link_poses,
    matmul,
    origin_matrix,
    position,
    v4_to_zup,
)

from robotic_simulator.kinematics.legacy_articulated import LegacyArticulatedEngine
from robotic_simulator.kinematics.legacy_geometry import ROBOT_GEOMETRY
from robotic_simulator.kinematics.legacy_scara import LegacyScaraEngine
from robotic_simulator.math3d import Vec3
from robotic_simulator.model import RobotModel, load_robot

ROOT = Path(__file__).resolve().parents[2]
GOLDEN_DIR = Path(__file__).parent / "golden"
FK_IK = json.loads((GOLDEN_DIR / "v4_fk_ik.json").read_text(encoding="utf-8"))
PARTS = json.loads((GOLDEN_DIR / "v4_parts.json").read_text(encoding="utf-8"))
END_EFFECTOR = {"articulated": "gripper", "scara": "suction_cup"}
ROBOTS = list(END_EFFECTOR)

EXACT = 1e-12  # m: frames built from the same numbers
PART_TOL = 1e-6  # m: part positions are written with 6 decimals (e.g. the bolt circle)
V4_THREE_SEGMENTS = 40  # PartBuilder.cyl default


@pytest.fixture(scope="module", params=ROBOTS)
def robot(request: pytest.FixtureRequest) -> tuple[str, RobotModel]:
    return request.param, load_robot(ROOT / "robots" / f"{request.param}.yaml")


def si(model: RobotModel, q_ui: list[float]) -> list[float]:
    """v4 UI units (deg, mm) -> SI, using the joint types of the model."""
    return [
        v / 1000.0 if j.type == "prismatic" else math.radians(v)
        for v, j in zip(q_ui, model.moving_joints, strict=True)
    ]


def zup(p: Vec3 | dict[str, float]) -> list[float]:
    """A v4 point (Vec3, or an API ``{x, y, z}``) in the Z-up frame."""
    x, y, z = (p["x"], p["y"], p["z"]) if isinstance(p, dict) else (p.x, p.y, p.z)
    return [x, -z, y]


def close(a: list[float], b: list[float], tol: float) -> bool:
    return all(abs(x - y) <= tol for x, y in zip(a, b, strict=True))


def parallel(a: list[float], b: list[float], tol: float, signed: bool) -> bool:
    return close(a, b, tol) or (not signed and close(a, [-v for v in b], tol))


# --------------------------------------------------------------------------
def test_v4_joint_order_and_limits(robot: tuple[str, RobotModel]) -> None:
    name, model = robot
    legacy = ROBOT_GEOMETRY[name]["joints"]
    assert [j.label for j in model.moving_joints] == [j["name"] for j in legacy]
    for joint, old in zip(model.moving_joints, legacy, strict=True):
        scale = 1 / 1000.0 if joint.type == "prismatic" else math.pi / 180.0
        lower, upper = old["min"] * scale, old["max"] * scale
        assert joint.limits.lower == pytest.approx(lower, abs=EXACT)
        assert joint.limits.upper == pytest.approx(upper, abs=EXACT)
    assert model.home == pytest.approx(si(model, ROBOT_GEOMETRY[name]["home"]), abs=EXACT)


def test_tcp_matches_every_v4_fk_case(robot: tuple[str, RobotModel]) -> None:
    name, model = robot
    checked = 0
    for case in FK_IK["robots"][name]["fk"]:
        # The legacy API clamps out-of-limit input; compare what it actually used.
        q = case["result"]["q_raw"]
        tcp = position(end_effector_pose(model, q, END_EFFECTOR[name]))
        # q_raw and ee_pos are rounded to 1e-6 by the v4 API; 1e-6 rad over
        # ~1 m of arm moves the TCP by up to a few micrometres.
        assert close(tcp, zup(case["result"]["ee_pos"]), 1e-5), (name, case["q_ui"])
        checked += 1
    assert checked > 200


def test_joint_frames_match_the_v4_chain() -> None:
    model = load_robot(ROOT / "robots" / "articulated.yaml")
    engine = LegacyArticulatedEngine(ROBOT_GEOMETRY["articulated"])
    for q in ([0.0] * 6, engine.home_q, [0.3, 0.7, -1.1, 0.8, 0.5, -1.6]):
        _, origins, tcp, tool_axis = engine.chain(q)
        poses = link_poses(model, q)
        children = [j.child for j in model.moving_joints]
        for child, origin in zip(children, origins, strict=True):
            assert close(position(poses[child]), zup(origin), EXACT), child
        ee = end_effector_pose(model, q, "gripper")
        assert close(position(ee), zup(tcp), EXACT)
        assert close(column(ee, 2), zup(tool_axis), EXACT)  # tool axis = local Z

    model = load_robot(ROOT / "robots" / "scara.yaml")
    engine = LegacyScaraEngine(ROBOT_GEOMETRY["scara"])
    for q in ([0.0] * 4, engine.q, [0.7, -1.2, 0.12, 1.0]):
        ee_pos, nodes = engine.forward_kinematics(q)
        poses = link_poses(model, q)
        elbow, flange = nodes[2], nodes[4]  # (x1, link1_y, z1), (x2, flange_y, z2)
        assert close(position(poses["link2"])[:2], zup(elbow)[:2], EXACT)
        assert close(position(poses["quill"]), zup(flange), EXACT)
        ee = end_effector_pose(model, q, "suction_cup")
        assert close(position(ee), zup(ee_pos), EXACT)


# --------------------------------------------------------------------------
def _legacy_parts_by_link(name: str, model: RobotModel) -> dict[str, list[dict[str, Any]]]:
    """v4 body ids ('base', 'j1', ...) -> link names, keeping part order."""
    links = {"base": model.base_link}
    links.update({f"j{k + 1}": j.child for k, j in enumerate(model.moving_joints)})
    out: dict[str, list[dict[str, Any]]] = {}
    for part in PARTS[name]["parts"]:
        out.setdefault(links[part["body"]], []).append(part)
    return out


def test_every_v4_part_is_in_the_robot_file(robot: tuple[str, RobotModel]) -> None:
    name, model = robot
    legacy = _legacy_parts_by_link(name, model)
    for link in model.links:
        assert [v.name for v in link.visuals] == [p["name"] for p in legacy.get(link.name, [])]
        assert link.collisions == ()


def test_parts_match_v4_shape_material_and_pose(robot: tuple[str, RobotModel]) -> None:
    name, model = robot
    legacy = _legacy_parts_by_link(name, model)
    poses = [link_poses(model, si(model, q)) for q in PARTS[name]["poses_ui"]]
    for link in model.links:
        for visual, part in zip(link.visuals, legacy[link.name], strict=True):
            where = f"{name}/{link.name}/{visual.name}"
            mat = model.materials[visual.material]  # type: ignore[index]
            assert (mat.color, mat.metalness, mat.roughness) == (
                part["material"]["color"],
                pytest.approx(part["material"]["metalness"], abs=1e-6),
                pytest.approx(part["material"]["roughness"], abs=1e-6),
            ), where
            assert visual.collide == part["collide"], where
            for pose, world_v4 in zip(poses, part["world"], strict=True):
                new = matmul(pose[link.name], origin_matrix(visual.origin))
                old = v4_to_zup(from_three(world_v4))
                assert close(position(new), position(old), PART_TOL), where
                _assert_same_shape(visual.shape, visual.params, part["shape"], new, old, where)


def _assert_same_shape(
    kind: str, p: dict[str, Any], v4: dict[str, Any], new: Any, old: Any, where: str
) -> None:
    tol = PART_TOL
    if kind == "cylinder":
        assert v4["type"] == "cyl", where
        assert (p["radius_top"], p["radius_bottom"], p["length"], p["radius_inner"]) == (
            pytest.approx(v4["r_top"]),
            pytest.approx(v4["r_bottom"]),
            pytest.approx(v4["height"]),
            pytest.approx(v4["r_inner"]),
        ), where
        assert (p["segments"] or V4_THREE_SEGMENTS) == v4["segments"], where
        # Axis: local Z now, local Y in three.js. Its sign only matters for cones.
        signed = p["radius_top"] != p["radius_bottom"]
        assert parallel(column(new, 2), column(old, 1), tol, signed), where
    elif kind == "box":
        assert v4["type"] == "box", where
        # R diag(size^2) R^T is the same however the box is turned onto its edges.
        a = _box_tensor(new, p["size"])
        b = _box_tensor(old, v4["size"])
        assert all(close(ra, rb, tol) for ra, rb in zip(a, b, strict=True)), where
    elif kind == "hull":
        assert v4["type"] == "hull", where
        assert (p["r1"], p["r2"], p["length"], p["thickness"]) == (
            pytest.approx(v4["r1"]),
            pytest.approx(v4["r2"]),
            pytest.approx(v4["length"]),
            pytest.approx(v4["thickness"]),
        ), where
        # Length runs along local +X now, along local +Y in v4; both extrude along Z.
        assert close(column(new, 0), column(old, 1), tol), where
        assert parallel(column(new, 2), column(old, 2), tol, signed=False), where
        assert len(p["holes"]) == len(v4["holes"]), where
        for hole, old_hole in zip(p["holes"], v4["holes"], strict=True):
            assert hole["radius"] == pytest.approx(old_hole["r"]), where
            offset_new = _rotate(new, [*hole["center"], 0.0])
            offset_old = _rotate(old, [old_hole["x"], old_hole["y"], 0.0])
            assert close(offset_new, offset_old, tol), where
    else:
        pytest.fail(f"{where}: unexpected shape {kind}")


def _rotate(m: Any, v: list[float]) -> list[float]:
    return [sum(m[i][k] * v[k] for k in range(3)) for i in range(3)]


def _box_tensor(m: Any, size: list[float]) -> list[list[float]]:
    return [
        [sum(m[i][k] * size[k] ** 2 * m[j][k] for k in range(3)) for j in range(3)]
        for i in range(3)
    ]


def test_tcp_frame_matches_v4(robot: tuple[str, RobotModel]) -> None:
    name, model = robot
    for q_ui, tcp_v4 in zip(PARTS[name]["poses_ui"], PARTS[name]["tcp"], strict=True):
        new = end_effector_pose(model, si(model, q_ui), END_EFFECTOR[name])
        old = v4_to_zup(from_three(tcp_v4))
        assert close(position(new), position(old), EXACT * 1e3)
        # The v4 TCP anchor's +Y is the tool axis; ours is +Z.
        assert close(column(new, 2), column(old, 1), 1e-9)


def _linspace(a: float, b: float, n: int) -> list[float]:
    return [a + (b - a) * i / (n - 1) for i in range(n)]


# The sweep grids of the v4 browser self-test, in UI units (degrees, mm).
V4_SWEEP = {
    "articulated": [
        [0],
        _linspace(-60, 110, 9),
        _linspace(-140, 30, 9),
        [-90, 0, 45, 90],
        _linspace(-110, 110, 9),
        [0, 90],
    ],
    "scara": [[-135, -45, 0, 90, 135], _linspace(-140, 140, 15), _linspace(0, 300, 7), [0, 90]],
}


def test_sweep_grid_matches_the_v4_self_test(robot: tuple[str, RobotModel]) -> None:
    name, model = robot
    sweep = model.collision.sweep
    assert len(sweep) == len(V4_SWEEP[name])
    for joint, values, v4 in zip(model.moving_joints, sweep, V4_SWEEP[name], strict=True):
        scale = 1 / 1000.0 if joint.type == "prismatic" else math.pi / 180.0
        assert values == pytest.approx([v * scale for v in v4], abs=EXACT), joint.name
    v4_report = json.loads(
        (ROOT / "legacy" / "v4" / "robot_visualizer_4_selftest.json").read_text()
    )
    assert math.prod(len(v) for v in sweep) == v4_report["robots"][name]["sweep_poses"]


def test_conversion_matrix_is_a_rotation() -> None:
    assert matmul(V4_TO_ZUP, [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]) == V4_TO_ZUP
    assert zup(Vec3(1, 2, 3)) == [1, -3, 2]
