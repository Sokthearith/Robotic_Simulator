"""Mimic joints (ADR-0022, P7-T5): a follower is not in the joint vector, its value is
``multiplier × leader + offset``; FK, the Jacobian (chain rule), IK and collision
use it; the loader refuses what can't work, naming the joint; URDF keeps it.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest
import yaml

from robotic_simulator.collision import check, first_collision
from robotic_simulator.kinematics import forward_kinematics, jacobian
from robotic_simulator.kinematics.fk import supporting_joints
from robotic_simulator.kinematics.ik import solve_ik
from robotic_simulator.model import RobotDescriptionError
from robotic_simulator.model.loader import load_robot, load_robot_text
from robotic_simulator.model.urdf_export import export_urdf
from robotic_simulator.model.urdf_import import import_urdf

GRIPPER_FILE = Path(__file__).parent / "data" / "robots_v02" / "gripper_arm.yaml"
GRIPPER = load_robot(GRIPPER_FILE)

# The same robot with the TCP on the right finger, so its Jacobian goes through the mimic.
ON_FINGER = load_robot_text(
    GRIPPER_FILE.read_text("utf-8").replace("parent: hand\n    origin: {xyz: [0.08, 0, 0]}",
                                            "parent: finger_r\n    origin: {xyz: [0.05, 0, 0]}")
)  # fmt: skip
# ... and with a turning mimic: the elbow follows the shoulder (×0.5 + 10°).
TURNING = load_robot_text(
    GRIPPER_FILE.read_text("utf-8").replace(
        "limits: {lower: -120deg, upper: 120deg, velocity: 90deg/s}}",
        "mimic: {joint: shoulder, multiplier: 0.5, offset: 10deg}}",
    )
)


def problems(old: str, new: str) -> str:
    text = GRIPPER_FILE.read_text("utf-8")
    assert old in text
    with pytest.raises(RobotDescriptionError) as info:
        load_robot_text(text.replace(old, new, 1), "gripper_arm.yaml")
    return str(info.value)


def test_a_mimic_joint_is_not_in_the_joint_vector() -> None:
    assert GRIPPER.joint_order == ("shoulder", "elbow", "finger_l_joint")
    assert [j.name for j in GRIPPER.moving_joints] == list(GRIPPER.joint_order)
    assert len(GRIPPER.home) == 3
    assert GRIPPER.mimic_values((0.0, 0.0, 0.02)) == {"finger_r_joint": pytest.approx(-0.02)}


def test_fk_moves_the_follower_with_its_leader() -> None:
    for grip in (0.0, 0.01, 0.025):
        fk = forward_kinematics(GRIPPER, [0.3, -0.4, grip])
        hand = fk.links["hand"]
        left = np.linalg.inv(hand) @ fk.links["finger_l"]
        right = np.linalg.inv(hand) @ fk.links["finger_r"]
        assert left[:3, 3] == pytest.approx([0.015, 0.01 + grip, 0])
        assert right[:3, 3] == pytest.approx([0.015, -0.01 - grip, 0])
        (frame,) = fk.mimic_joints
        assert frame.name == "finger_r_joint"


def test_a_turning_mimic_follows_with_multiplier_and_offset() -> None:
    assert TURNING.joint_order == ("shoulder", "finger_l_joint")
    q = [0.6, 0.0]
    fk = forward_kinematics(TURNING, q)
    upper, fore = fk.links["upper"], fk.links["fore"]
    turn = np.linalg.inv(upper) @ fore
    angle = 0.5 * 0.6 + np.radians(10)
    # About +Y by `angle`: x' = (cos, 0, -sin)
    assert turn[:3, 0] == pytest.approx([np.cos(angle), 0, -np.sin(angle)])


@pytest.mark.parametrize("model", [ON_FINGER, TURNING, GRIPPER], ids=["finger", "turning", "hand"])
def test_the_jacobian_matches_finite_differences(model) -> None:  # type: ignore[no-untyped-def]
    ee = model.end_effectors[0].name
    rng = np.random.default_rng(3)
    for _ in range(10):
        q = rng.uniform(-0.5, 0.5, len(model.joint_order))
        q[-1] = abs(q[-1]) * 0.04  # the finger's travel
        jac = jacobian(model, q, ee)
        h = 1e-7
        for i in range(len(q)):
            dq = np.zeros(len(q))
            dq[i] = h
            a = forward_kinematics(model, q + dq).end_effectors[ee][:3, 3]
            b = forward_kinematics(model, q - dq).end_effectors[ee][:3, 3]
            assert jac[:3, i] == pytest.approx((a - b) / (2 * h), abs=1e-6)


def test_the_finger_tcp_depends_on_the_leader_through_the_mimic() -> None:
    assert supporting_joints(ON_FINGER, "finger_r") == (0, 1, 2)
    jac = jacobian(ON_FINGER, [0.0, 0.0, 0.01], "tcp")
    # Opening the left finger moves the right one along -Y of the hand.
    assert np.linalg.norm(jac[:3, 2]) == pytest.approx(1.0)


def test_ik_moves_a_robot_with_a_mimic_joint() -> None:
    target = forward_kinematics(GRIPPER, [0.4, 0.5, 0.0]).end_effectors["tcp"][:3, 3]
    result = solve_ik(GRIPPER, target, GRIPPER.home)
    assert result.ok and len(result.q) == 3


def test_collision_sees_the_follower() -> None:
    # Closing the fingers past each other: the right finger follows to -y, the left
    # finger is at +y, so they never meet; a multiplier of +1 makes them clash.
    clash = load_robot_text(
        GRIPPER_FILE.read_text("utf-8")
        .replace("multiplier: -1}", "multiplier: 1, offset: 0.015}")
        .replace("limits: {lower: -25mm, upper: 0}, ", "")
    )
    assert check(GRIPPER, forward_kinematics(GRIPPER, [0, 0, 0.0])).ok
    report = check(clash, forward_kinematics(clash, [0, 0, 0.0]))
    assert {(p.link_a, p.link_b) for p in report.pairs} == {("finger_l", "finger_r")}
    hit = first_collision(clash, [0.0, 0.0, 0.025], [0.0, 0.0, 0.0])
    assert hit is not None


@pytest.mark.parametrize(
    ("old", "new", "words"),
    [
        ("{joint: finger_l_joint,", "{joint: finger_r_joint,",
         "'finger_r_joint' can't follow itself"),
        ("{joint: finger_l_joint,", "{joint: finger_x,", "'finger_x' is not a joint"),
        ("{joint: finger_l_joint,", "{joint: wrist,", "'wrist' is fixed"),
        ("{joint: finger_l_joint,", "{joint: elbow,", "follows a joint of the same kind"),
        ("limits: {lower: -25mm, upper: 0}", "limits: {lower: -10mm, upper: 0}",
         "outside its own limits"),
        ("multiplier: -1}", "multiplier: -1}, hardware: {device: arm, channel: 3}",
         "map 'finger_l_joint' instead"),
        ("home: {finger_l_joint: 10mm}", "home: {finger_r_joint: -10mm}",
         "follows 'finger_l_joint', so its value comes from there"),
        ("ignore_adjacent: true", "ignore_adjacent: true\n  sweep: {finger_r_joint: [0]}",
         "follows 'finger_l_joint'"),
    ],
)  # fmt: skip
def test_the_loader_refuses_what_cant_work_naming_the_joint(old: str, new: str, words: str) -> None:
    assert words in problems(old, new)


def test_a_mimic_of_a_mimic_and_a_loop_are_refused() -> None:
    text = (
        GRIPPER_FILE.read_text("utf-8")
        .replace(
            "  - {name: finger_l_joint, type: prismatic,",
            "  - {name: thumb, type: prismatic, parent: hand, child: thumb, axis: [0, 0, 1],"
            " mimic: {joint: finger_r_joint}}\n  - {name: finger_l_joint, type: prismatic,",
        )
        .replace("  - name: finger_r\n", "  - name: thumb\n  - name: finger_r\n")
    )
    with pytest.raises(RobotDescriptionError) as info:
        load_robot_text(text)
    assert "'finger_r_joint' follows 'finger_l_joint' itself" in str(info.value)
    assert "make 'thumb' follow 'finger_l_joint'" in str(info.value)


def test_a_follower_without_limits_takes_its_leaders_range() -> None:
    text = GRIPPER_FILE.read_text("utf-8").replace("limits: {lower: -25mm, upper: 0}, ", "")
    model = load_robot_text(text)
    assert model.joint("finger_r_joint").limits.lower is None


def test_urdf_export_writes_mimic_and_the_import_reads_it_back() -> None:
    exported = export_urdf(GRIPPER)
    assert '<mimic joint="finger_l_joint" multiplier="-1.0" offset="0.0" />' in exported.text
    result = import_urdf(exported.text)
    robot = result.robot
    joints = {j["name"]: j for j in robot["joints"]}
    assert joints["finger_r_joint"]["mimic"] == {
        "joint": "finger_l_joint",
        "multiplier": -1.0,
        "offset": 0.0,
    }
    assert "finger_r_joint" not in robot["home"]
    back = load_robot_text(yaml.safe_dump(robot, sort_keys=False))
    assert back.joint_order == GRIPPER.joint_order
    q = [0.2, -0.3, 0.015]
    for link in ("finger_l", "finger_r"):
        assert forward_kinematics(back, q).links[link] == pytest.approx(
            forward_kinematics(GRIPPER, q).links[link], abs=1e-12
        )


def test_urdf_import_resolves_a_chain_and_drops_limits_that_dont_hold() -> None:
    urdf = """<robot name="g">
      <link name="palm"/><link name="a"/><link name="b"/><link name="c"/>
      <joint name="ja" type="revolute"><parent link="palm"/><child link="a"/><axis xyz="0 0 1"/>
        <limit lower="0" upper="1" effort="1" velocity="1"/></joint>
      <joint name="jb" type="revolute"><parent link="palm"/><child link="b"/><axis xyz="0 0 1"/>
        <limit lower="0" upper="1" effort="1" velocity="1"/>
        <mimic joint="ja" multiplier="-1"/></joint>
      <joint name="jc" type="revolute"><parent link="palm"/><child link="c"/><axis xyz="0 0 1"/>
        <limit lower="-3" upper="3" effort="1" velocity="1"/>
        <mimic joint="jb" multiplier="2" offset="0.5"/></joint>
    </robot>"""
    result = import_urdf(urdf)
    joints = {j["name"]: j for j in result.robot["joints"]}
    assert joints["jc"]["mimic"] == {"joint": "ja", "multiplier": -2.0, "offset": 0.5}
    assert "lower" not in joints["jb"].get("limits", {})  # -1..0 is outside 0..1
    assert any("jb" in w and "dropped" in w for w in result.warnings)
    assert any("now follows 'ja' directly" in w for w in result.warnings)
    model = load_robot_text(yaml.safe_dump(result.robot, sort_keys=False))
    assert model.joint_order == ("ja",)
