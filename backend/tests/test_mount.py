"""Floor, wall and ceiling mounts (ADR-0024, P7-T5).

Done when: a mount gives FK = mount × floor FK; the Jacobian, IK and the
collision floor work in world coordinates; URDF export writes the mount as a
fixed joint from ``world`` and the import reads it back.
"""

from __future__ import annotations

import dataclasses
import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from robotic_simulator.collision import check
from robotic_simulator.kinematics import forward_kinematics, jacobian
from robotic_simulator.kinematics.fk import mount_transform
from robotic_simulator.kinematics.ik import solve_ik
from robotic_simulator.model.loader import load_robot, load_robot_text
from robotic_simulator.model.robot import Mount
from robotic_simulator.model.urdf_export import export_urdf
from robotic_simulator.model.urdf_import import import_urdf

ROOT = Path(__file__).resolve().parents[2]
ARTICULATED = load_robot(ROOT / "robots" / "articulated.yaml")
POSES = np.random.default_rng(7).uniform(-1.0, 1.0, (20, len(ARTICULATED.joint_order)))
MOUNTS = [Mount("floor", 0.3), Mount("wall", 1.0), Mount("ceiling", 2.0)]


def mounted(model, mount: Mount):  # type: ignore[no-untyped-def]
    return dataclasses.replace(model, mount=mount, schema="robot-description/0.2")


def test_mount_transforms_are_as_the_adr_says() -> None:
    wall = mount_transform(Mount("wall", 1.0))
    assert wall[:3, 2] == pytest.approx([1, 0, 0])  # base Z along world +X
    assert wall[:3, 3] == pytest.approx([0, 0, 1.0])
    ceiling = mount_transform(Mount("ceiling", 2.0))
    assert ceiling[:3, 2] == pytest.approx([0, 0, -1])  # base Z down
    assert np.linalg.det(ceiling[:3, :3]) == pytest.approx(1.0)
    assert mount_transform(Mount()) == pytest.approx(np.eye(4))


@pytest.mark.parametrize("mount", MOUNTS, ids=lambda m: m.type)
def test_fk_is_the_mount_times_the_floor_fk(mount: Mount) -> None:
    model = mounted(ARTICULATED, mount)
    m = mount_transform(mount)
    for q in POSES:
        floor, ours = forward_kinematics(ARTICULATED, q), forward_kinematics(model, q)
        for name, frame in floor.links.items():
            assert ours.links[name] == pytest.approx(m @ frame, abs=1e-12)
        for name, frame in floor.end_effectors.items():
            assert ours.end_effectors[name] == pytest.approx(m @ frame, abs=1e-12)


@pytest.mark.parametrize("mount", MOUNTS, ids=lambda m: m.type)
def test_the_jacobian_turns_with_the_mount(mount: Mount) -> None:
    model = mounted(ARTICULATED, mount)
    r = mount_transform(mount)[:3, :3]
    ee = ARTICULATED.end_effectors[0].name
    for q in POSES[:5]:
        floor, ours = jacobian(ARTICULATED, q, ee), jacobian(model, q, ee)
        assert ours[:3] == pytest.approx(r @ floor[:3], abs=1e-12)
        assert ours[3:] == pytest.approx(r @ floor[3:], abs=1e-12)


@pytest.mark.parametrize("mount", MOUNTS, ids=lambda m: m.type)
def test_ik_reaches_a_world_target_of_a_mounted_robot(mount: Mount) -> None:
    model = mounted(ARTICULATED, mount)
    ee = model.end_effectors[0].name
    target = forward_kinematics(model, POSES[3] * 0.5).end_effectors[ee][:3, 3]
    result = solve_ik(model, target, model.home)
    assert result.ok, result
    reached = forward_kinematics(model, result.q).end_effectors[ee][:3, 3]
    assert reached == pytest.approx(target, abs=1e-4)


def test_the_floor_check_is_in_world_coordinates() -> None:
    q = ARTICULATED.home
    # Raised on a 30 cm pedestal, nothing reaches the floor at home ...
    raised = mounted(ARTICULATED, Mount("floor", 0.3))
    assert check(raised, forward_kinematics(raised, q)).ok
    # ... hung from a ceiling 10 cm up, the arm goes through the floor.
    low = mounted(ARTICULATED, Mount("ceiling", 0.1))
    report = check(low, forward_kinematics(low, q))
    assert any(pair.b == "floor" for pair in report.pairs)
    # From a 3 m ceiling it hangs free.
    high = mounted(ARTICULATED, Mount("ceiling", 3.0))
    assert check(high, forward_kinematics(high, q)).ok


def test_a_floor_robot_keeps_the_identity_base() -> None:
    fk = forward_kinematics(ARTICULATED, ARTICULATED.home)
    assert fk.links[ARTICULATED.base_link] is not None
    assert np.array_equal(fk.links[ARTICULATED.base_link], np.eye(4))


@pytest.mark.parametrize("mount", MOUNTS, ids=lambda m: m.type)
def test_urdf_export_and_import_keep_the_mount(mount: Mount) -> None:
    model = mounted(ARTICULATED, mount)
    exported = export_urdf(model)
    assert '<joint name="world_mount" type="fixed">' in exported.text
    assert '<link name="world" />' in exported.text
    result = import_urdf(exported.text)
    robot = result.robot
    assert robot["schema"] == "robot-description/0.2"
    assert robot["mount"] == {"type": mount.type, "height": pytest.approx(mount.height)}
    assert robot["base_link"] == ARTICULATED.base_link
    assert all(link["name"] != "world" for link in robot["links"])
    assert any("mount" in w for w in result.warnings)
    back = load_robot_text(yaml.safe_dump(robot, sort_keys=False))
    assert back.joint_order == ARTICULATED.joint_order
    for q in POSES[:5]:
        ours, theirs = forward_kinematics(model, q), forward_kinematics(back, q)
        for name in ARTICULATED.end_effectors[0].parent, ARTICULATED.base_link:
            assert theirs.links[name] == pytest.approx(ours.links[name], abs=1e-9)


def test_a_world_joint_that_is_no_mount_stays_an_ordinary_joint() -> None:
    urdf = """<robot name="r">
      <link name="world"/>
      <link name="base"><visual><geometry><box size="0.1 0.1 0.1"/></geometry></visual></link>
      <joint name="fix" type="fixed"><parent link="world"/><child link="base"/>
        <origin xyz="0.5 0 0.2" rpy="0 0 0.3"/></joint>
    </robot>"""
    robot = import_urdf(urdf).robot
    assert robot["schema"] == "robot-description/0.1"
    assert robot["base_link"] == "world" and "mount" not in robot


def test_a_plain_world_link_on_the_floor_is_dropped() -> None:
    urdf = """<robot name="r">
      <link name="world"/>
      <link name="base"><visual><geometry><box size="0.1 0.1 0.1"/></geometry></visual></link>
      <joint name="fix" type="fixed"><parent link="world"/><child link="base"/></joint>
    </robot>"""
    robot = import_urdf(urdf).robot
    assert robot["base_link"] == "base" and "mount" not in robot
    assert robot["schema"] == "robot-description/0.1"


def test_a_floor_mount_exports_no_world_link() -> None:
    assert "world" not in export_urdf(ARTICULATED).text
    assert math.isclose(ARTICULATED.mount.height, 0.0)
