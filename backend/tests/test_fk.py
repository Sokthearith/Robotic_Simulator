"""Generic forward kinematics (``kinematics.fk``), Phase 1.5 Step 3.

Acceptance (Phase 1.5 plan, Step 3): the generic FK equals the v4
FK, after the Y-up -> Z-up conversion, to < 1e-9 m on 1,000 random in-limit
poses, for both v4 robots. The tree walk is also checked against the
obviously-correct reference in ``reference_fk.py`` on every robot file and on a
branched test robot with fixed and prismatic joints.
"""

from __future__ import annotations

import gc
import math
import random
from pathlib import Path

import numpy as np
import pytest
from reference_fk import end_effector_pose, link_poses

from robotic_simulator.kinematics import FkResult, forward_kinematics
from robotic_simulator.kinematics import fk as fk_module
from robotic_simulator.kinematics.fk import origin_transform, supporting_joints
from robotic_simulator.kinematics.legacy_articulated import LegacyArticulatedEngine
from robotic_simulator.kinematics.legacy_geometry import ROBOT_GEOMETRY
from robotic_simulator.kinematics.legacy_scara import LegacyScaraEngine
from robotic_simulator.math3d import Vec3
from robotic_simulator.model import RobotModel, load_robot, load_robot_text
from robotic_simulator.model.robot import Origin

ROOT = Path(__file__).resolve().parents[2]
ROBOT_FILES = sorted((ROOT / "robots").glob("*.yaml"))
LEGACY_TOL = 1e-9  # m, the Step 3 acceptance number
EXACT = 1e-12  # m: the same products, in a different order
POSES = 1000

# A branched robot: a fixed mount, a torso, two arms. The joints are listed
# children-first on purpose, so the walk order differs from the file order.
BRANCHED = """\
schema: robot-description/0.1
name: branched
base_link: base
links:
  - name: base
  - name: mount
  - name: torso
  - name: left_upper
  - name: left_slide
  - name: right_arm
  - name: right_tool
joints:
  - name: left_extend
    type: prismatic
    parent: left_upper
    child: left_slide
    origin: {xyz: [0.25, 0, 0], rpy: [0, "30deg", 0]}
    axis: [1, 0, 0]
    limits: {lower: 0, upper: 0.2}
  - name: right_spin
    type: continuous
    parent: torso
    child: right_arm
    origin: {xyz: [0, -0.15, 0.3], rpy: ["90deg", 0, "15deg"]}
    axis: [0, 1, 1]
  - name: torso_yaw
    type: revolute
    parent: mount
    child: torso
    axis: [0, 0, 1]
    limits: {lower: "-170deg", upper: "170deg"}
  - name: mount_fixed
    type: fixed
    parent: base
    child: mount
    origin: {xyz: [0.1, 0.2, 0.5], rpy: ["10deg", "-20deg", "35deg"]}
  - name: left_shoulder
    type: revolute
    parent: torso
    child: left_upper
    origin: {xyz: [0, 0.15, 0.3]}
    axis: [1, 2, -0.5]
    limits: {lower: "-90deg", upper: "90deg"}
  - name: right_flange
    type: fixed
    parent: right_arm
    child: right_tool
    origin: {xyz: [0.2, 0, 0], rpy: [0, 0, "-45deg"]}
end_effectors:
  - {name: left_tip, parent: left_slide, origin: {xyz: [0.05, 0, 0]}}
  - {name: right_tip, parent: right_tool, origin: {xyz: [0.1, 0.02, -0.03], rpy: [0, "90deg", 0]}}
  - {name: base_camera, parent: base, origin: {xyz: [0.3, 0, 1.0]}}
"""


def branched() -> RobotModel:
    return load_robot_text(BRANCHED, filename="branched.yaml", expected_name="branched")


def random_q(model: RobotModel, rng: random.Random) -> list[float]:
    return [
        rng.uniform(
            -math.pi if j.limits.lower is None else j.limits.lower,
            math.pi if j.limits.upper is None else j.limits.upper,
        )
        for j in model.moving_joints
    ]


def zup(p: Vec3) -> np.ndarray:
    """A v4 point or direction (Y-up) in the Z-up frame: (x, y, z) -> (x, -z, y)."""
    return np.array([p.x, -p.z, p.y])


def all_models() -> list[RobotModel]:
    return [load_robot(path) for path in ROBOT_FILES] + [branched()]


# --------------------------------------------------------------------------
# Acceptance: equal to the v4 FK
# --------------------------------------------------------------------------
def test_articulated_equals_v4_fk_on_1000_random_poses() -> None:
    model = load_robot(ROOT / "robots" / "articulated.yaml")
    engine = LegacyArticulatedEngine(ROBOT_GEOMETRY["articulated"])
    rng = random.Random(3)
    worst = 0.0
    for _ in range(POSES):
        q = random_q(model, rng)
        axes, origins, tcp, tool_axis = engine.chain(q)
        result = forward_kinematics(model, q)
        gripper = result.end_effectors["gripper"]
        worst = max(worst, float(np.abs(gripper[:3, 3] - zup(tcp)).max()))
        assert np.allclose(gripper[:3, 2], zup(tool_axis), rtol=0, atol=EXACT)
        for joint, origin, axis in zip(result.joints, origins, axes, strict=True):
            worst = max(worst, float(np.abs(joint.origin - zup(origin)).max()))
            assert np.allclose(joint.axis, zup(axis), rtol=0, atol=EXACT), joint.name
    assert worst < LEGACY_TOL


def test_scara_equals_v4_fk_on_1000_random_poses() -> None:
    model = load_robot(ROOT / "robots" / "scara.yaml")
    engine = LegacyScaraEngine(ROBOT_GEOMETRY["scara"])
    rng = random.Random(4)
    worst = 0.0
    for _ in range(POSES):
        q = random_q(model, rng)
        ee_pos, nodes = engine.forward_kinematics(q)
        result = forward_kinematics(model, q)
        elbow, flange = zup(nodes[2]), zup(nodes[4])
        worst = max(
            worst,
            float(np.abs(result.end_effectors["suction_cup"][:3, 3] - zup(ee_pos)).max()),
            float(np.abs(result.links["quill"][:3, 3] - flange).max()),
            float(np.abs(result.links["link2"][:2, 3] - elbow[:2]).max()),
        )
    assert worst < LEGACY_TOL


# --------------------------------------------------------------------------
# The tree walk
# --------------------------------------------------------------------------
@pytest.mark.parametrize("model", all_models(), ids=lambda m: m.name)
def test_matches_the_reference_tree_walk(model: RobotModel) -> None:
    if model.mimic_joints:
        pytest.skip("mimic joints: the reference walk has none (test_mimic.py covers them)")
    rng = random.Random(5)
    for _ in range(100):
        q = random_q(model, rng)
        result = forward_kinematics(model, q)
        reference = link_poses(model, q)
        assert result.links.keys() == {link.name for link in model.links}
        for name, pose in reference.items():
            assert np.allclose(result.links[name], pose, rtol=0, atol=EXACT), name
        for ee in model.end_effectors:
            expected = end_effector_pose(model, q, ee.name)
            assert np.allclose(result.end_effectors[ee.name], expected, rtol=0, atol=EXACT)


@pytest.mark.parametrize("model", all_models(), ids=lambda m: m.name)
def test_joint_frames_follow_the_joint_order(model: RobotModel) -> None:
    q = random_q(model, random.Random(6))
    result = forward_kinematics(model, q)
    assert tuple(j.name for j in result.joints) == model.joint_order
    for frame, joint in zip(result.joints, model.moving_joints, strict=True):
        assert frame.type == joint.type
        assert np.linalg.norm(frame.axis) == pytest.approx(1.0, abs=1e-12)
        # The joint frame is the parent frame moved by the joint's origin.
        t_joint = result.links[joint.parent] @ origin_transform(joint.origin)
        assert np.allclose(frame.origin, t_joint[:3, 3], rtol=0, atol=EXACT)
        assert np.allclose(frame.axis, t_joint[:3, :3] @ joint.axis, rtol=0, atol=EXACT)


@pytest.mark.parametrize("model", all_models(), ids=lambda m: m.name)
def test_link_rotations_are_proper(model: RobotModel) -> None:
    result = forward_kinematics(model, random_q(model, random.Random(7)))
    for pose in [*result.links.values(), *result.end_effectors.values()]:
        rot = pose[:3, :3]
        assert np.allclose(rot @ rot.T, np.eye(3), atol=1e-12)
        assert np.linalg.det(rot) == pytest.approx(1.0, abs=1e-12)
        assert np.array_equal(pose[3], [0.0, 0.0, 0.0, 1.0])


def test_two_link_arm_by_hand() -> None:
    """Numbers you can check with a pencil: shoulder 0, elbow 45 deg."""
    model = load_robot(ROOT / "robots" / "two_link_arm.yaml")
    result = forward_kinematics(model, [0.0, math.radians(45)])
    c = math.cos(math.radians(45))
    tip = result.end_effectors["tip"]
    assert tip[:3, 3] == pytest.approx([0.30 + 0.25 * c, 0.25 * c, 0.15], abs=EXACT)
    shoulder, elbow = result.joints
    assert shoulder.origin == pytest.approx([0, 0, 0.12], abs=EXACT)
    assert elbow.origin == pytest.approx([0.30, 0, 0.15], abs=EXACT)
    assert elbow.axis == pytest.approx([0, 0, 1], abs=EXACT)


def test_prismatic_and_fixed_joints() -> None:
    model = branched()
    q = dict.fromkeys(model.joint_order, 0.0)
    zero = forward_kinematics(model, list(q.values()))
    q["left_extend"] = 0.12
    moved = forward_kinematics(model, list(q.values()))
    # Sliding moves the slide along its world axis and nothing else.
    extend = moved.joints[model.joint_order.index("left_extend")]
    shift = moved.links["left_slide"][:3, 3] - zero.links["left_slide"][:3, 3]
    assert shift == pytest.approx(0.12 * extend.axis, abs=EXACT)
    assert np.allclose(moved.links["left_slide"][:3, :3], zero.links["left_slide"][:3, :3])
    assert np.array_equal(moved.links["right_tool"], zero.links["right_tool"])
    # A fixed joint has no joint value and no JointFrame, but places its child.
    assert "mount_fixed" not in model.joint_order
    assert [j.name for j in moved.joints] == list(model.joint_order)
    assert moved.links["mount"][:3, 3] == pytest.approx([0.1, 0.2, 0.5], abs=EXACT)
    assert np.array_equal(moved.end_effectors["base_camera"][:3, 3], [0.3, 0, 1.0])


def test_supporting_joints_follow_the_branch() -> None:
    model = branched()
    order = model.joint_order
    table = {
        link.name: [order[i] for i in supporting_joints(model, link.name)] for link in model.links
    }
    assert table["base"] == []
    assert table["mount"] == []
    assert table["torso"] == ["torso_yaw"]
    assert table["left_slide"] == ["torso_yaw", "left_shoulder", "left_extend"]
    assert table["right_tool"] == ["torso_yaw", "right_spin"]
    with pytest.raises(ValueError, match="no link 'nope'"):
        supporting_joints(model, "nope")


def test_origin_transform_uses_urdf_rpy() -> None:
    # Fixed-axis roll, pitch, yaw: rotate about world X, then world Y, then world Z.
    half = math.pi / 2
    t = origin_transform(Origin(xyz=(1.0, 2.0, 3.0), rpy=(half, half, 0.0)))
    assert t[:3, 3] == pytest.approx([1, 2, 3])
    # Local Y: roll takes it to +Z, then pitch takes +Z to +X.
    assert t[:3, 1] == pytest.approx([1, 0, 0], abs=EXACT)
    # Local X: roll leaves it, then pitch takes +X to -Z.
    assert t[:3, 0] == pytest.approx([0, 0, -1], abs=EXACT)
    # Yaw alone: +X to +Y.
    t = origin_transform(Origin(rpy=(0.0, 0.0, half)))
    assert t[:3, 0] == pytest.approx([0, 1, 0], abs=EXACT)


# --------------------------------------------------------------------------
# Inputs and outputs
# --------------------------------------------------------------------------
@pytest.mark.parametrize("bad", [[0.0] * 5, [0.0] * 7, [[0.0] * 6]])
def test_wrong_joint_count_is_an_error(bad: list[float]) -> None:
    model = load_robot(ROOT / "robots" / "articulated.yaml")
    with pytest.raises(ValueError, match="expected 6 joint values"):
        forward_kinematics(model, bad)  # type: ignore[arg-type]


@pytest.mark.parametrize("value", [math.nan, math.inf])
def test_non_finite_joint_values_are_an_error(value: float) -> None:
    model = load_robot(ROOT / "robots" / "two_link_arm.yaml")
    with pytest.raises(ValueError, match="finite"):
        forward_kinematics(model, [0.0, value])


def test_accepts_tuples_and_numpy_arrays() -> None:
    model = load_robot(ROOT / "robots" / "scara.yaml")
    q = model.home
    a = forward_kinematics(model, q)
    b = forward_kinematics(model, np.array(q))
    assert np.array_equal(a.end_effectors["suction_cup"], b.end_effectors["suction_cup"])


def test_results_are_read_only() -> None:
    model = load_robot(ROOT / "robots" / "articulated.yaml")
    result: FkResult = forward_kinematics(model, model.home)
    arrays = [
        *result.links.values(),
        *result.end_effectors.values(),
        *(j.origin for j in result.joints),
        *(j.axis for j in result.joints),
    ]
    for array in arrays:
        with pytest.raises(ValueError, match="read-only"):
            array[0] = 1.0
    # ...so a second call can't see changes made through the first.
    again = forward_kinematics(model, model.home)
    assert np.array_equal(again.end_effectors["gripper"], result.end_effectors["gripper"])


def test_the_plan_cache_follows_the_model() -> None:
    """Two models with the same name don't share a plan, and a dead model's plan goes."""
    short = load_robot_text(BRANCHED, filename="branched.yaml", expected_name="branched")
    longer = load_robot_text(
        BRANCHED.replace("xyz: [0.25, 0, 0]", "xyz: [0.35, 0, 0]"),
        filename="branched.yaml",
        expected_name="branched",
    )
    q = [0.0] * len(short.joint_order)
    a = forward_kinematics(short, q).links["left_slide"][:3, 3]
    b = forward_kinematics(longer, q).links["left_slide"][:3, 3]
    assert np.linalg.norm(b - a) == pytest.approx(0.10, abs=EXACT)

    key = id(longer)
    assert key in fk_module._PLANS
    del longer
    gc.collect()
    assert key not in fk_module._PLANS
