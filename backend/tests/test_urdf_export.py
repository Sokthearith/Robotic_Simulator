"""URDF export (P6-T4, ADR-0018): every robot exports, as a well-formed tree whose
URDF forward kinematics equals ours.

The FK check uses a small reference URDF FK written here, straight from the
URDF semantics and independent of ``kinematics.fk``: parse the XML, then
T_child = T_parent · origin(xyz, rpy) · motion(axis, q).
"""

from __future__ import annotations

import dataclasses
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.model import RobotCatalog, load_robot_text
from robotic_simulator.model.robot import Origin, RobotModel, Shape
from robotic_simulator.model.urdf_export import (
    PLACEHOLDER_EFFORT,
    PLACEHOLDER_INERTIA,
    PLACEHOLDER_VELOCITY,
    UrdfExport,
    export_urdf,
)

ROBOTS = sorted(p.stem for p in (Path(__file__).resolve().parents[2] / "robots").glob("*.yaml"))
POSES = 1000
TOL = 1e-9


# ---------------------------------------------------------------------------
# A reference URDF reader and FK, for tests only
# ---------------------------------------------------------------------------
def _floats(text: str | None, default: tuple[float, ...]) -> tuple[float, ...]:
    return default if text is None else tuple(float(v) for v in text.split())


def _rx(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], dtype=float)


def _ry(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], dtype=float)


def _rz(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], dtype=float)


def _origin(element: ET.Element | None) -> np.ndarray:
    """URDF ``<origin>``: translate xyz, then rotate by fixed-axis roll, pitch, yaw."""
    t = np.eye(4)
    if element is None:
        return t
    roll, pitch, yaw = _floats(element.get("rpy"), (0.0, 0.0, 0.0))
    t[:3, :3] = _rz(yaw) @ _ry(pitch) @ _rx(roll)
    t[:3, 3] = _floats(element.get("xyz"), (0.0, 0.0, 0.0))
    return t


def _motion(kind: str, axis: np.ndarray, q: float) -> np.ndarray:
    t = np.eye(4)
    if kind in ("revolute", "continuous"):
        k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
        t[:3, :3] = np.eye(3) + math.sin(q) * k + (1 - math.cos(q)) * (k @ k)
    elif kind == "prismatic":
        t[:3, 3] = axis * q
    return t


def urdf_tree(root: ET.Element) -> tuple[str, dict[str, ET.Element]]:
    """The root link and, per child link, its joint. Asserts a tree with one root."""
    links = [e.get("name") for e in root.findall("link")]
    assert len(links) == len(set(links)), "link names are unique"
    joints = root.findall("joint")
    names = [j.get("name") for j in joints]
    assert len(names) == len(set(names)), "joint names are unique"
    by_child: dict[str, ET.Element] = {}
    for j in joints:
        parent, child = j.find("parent"), j.find("child")
        assert parent is not None and child is not None
        assert parent.get("link") in links and child.get("link") in links
        assert child.get("link") not in by_child, "a link has one parent joint"
        by_child[str(child.get("link"))] = j
    roots = [name for name in links if name not in by_child]
    assert len(roots) == 1, f"one root link, got {roots}"
    # Every link reaches the root (no loops).
    for name in links:
        seen = set()
        while name in by_child:
            assert name not in seen, "no loops"
            seen.add(name)
            name = by_child[name].find("parent").get("link")  # type: ignore[union-attr]
        assert name == roots[0]
    return roots[0], by_child


def urdf_fk(root: ET.Element, q: dict[str, float]) -> dict[str, np.ndarray]:
    """World transform of every URDF link for the joint values ``q`` (by joint name)."""
    base, by_child = urdf_tree(root)
    poses: dict[str, np.ndarray] = {base: np.eye(4)}

    def pose(link: str) -> np.ndarray:
        if link not in poses:
            j = by_child[link]
            parent = j.find("parent").get("link")  # type: ignore[union-attr]
            kind = str(j.get("type"))
            t = pose(str(parent)) @ _origin(j.find("origin"))
            if kind != "fixed":
                axis_element = j.find("axis")
                axis = np.array(
                    _floats(None if axis_element is None else axis_element.get("xyz"), (1, 0, 0))
                )
                t = t @ _motion(kind, axis / np.linalg.norm(axis), q[str(j.get("name"))])
            poses[link] = t
        return poses[link]

    for e in root.findall("link"):
        pose(str(e.get("name")))
    return poses


# ---------------------------------------------------------------------------
# Every robot in robots/
# ---------------------------------------------------------------------------
@pytest.fixture(scope="module", params=ROBOTS)
def exported(request: pytest.FixtureRequest) -> tuple[RobotModel, UrdfExport, ET.Element]:
    model = RobotCatalog().load(request.param)
    result = export_urdf(model)
    return model, result, ET.fromstring(result.text)


def test_every_robot_exports_a_tree(exported: tuple[RobotModel, UrdfExport, ET.Element]) -> None:
    model, result, root = exported
    assert result.text.startswith('<?xml version="1.0"')
    assert root.tag == "robot" and root.get("name") == model.name
    base, _ = urdf_tree(root)
    assert base == model.base_link
    links = {e.get("name") for e in root.findall("link")}
    assert {link.name for link in model.links} <= links
    assert set(result.end_effector_links) == {ee.name for ee in model.end_effectors}
    assert set(result.end_effector_links.values()) <= links
    # No unit strings: every number reads back as a float.
    for e in root.iter():
        for key in ("xyz", "rpy", "size", "radius", "length", "lower", "upper", "velocity"):
            if key in e.attrib:
                _floats(e.get(key), ())


def test_joints_match_the_model(exported: tuple[RobotModel, UrdfExport, ET.Element]) -> None:
    model, _, root = exported
    by_name = {j.get("name"): j for j in root.findall("joint")}
    for joint in model.joints:
        e = by_name[joint.name]
        assert e.get("type") == joint.type
        assert e.find("parent").get("link") == joint.parent  # type: ignore[union-attr]
        assert e.find("child").get("link") == joint.child  # type: ignore[union-attr]
        if joint.type in ("revolute", "prismatic"):
            limit = e.find("limit")
            assert limit is not None
            assert float(limit.get("lower", "nan")) == joint.limits.lower
            assert float(limit.get("upper", "nan")) == joint.limits.upper
            assert float(limit.get("effort", "nan")) == PLACEHOLDER_EFFORT
            assert float(limit.get("velocity", "nan")) == joint.limits.velocity


def test_urdf_fk_equals_ours(exported: tuple[RobotModel, UrdfExport, ET.Element]) -> None:
    model, result, root = exported
    if model.mimic_joints:
        pytest.skip("mimic joints: this URDF walk has none (test_mimic.py covers them)")
    rng = np.random.default_rng(20261208)
    lows = [
        j.limits.lower if j.limits.lower is not None else -2 * math.pi for j in model.moving_joints
    ]
    highs = [
        j.limits.upper if j.limits.upper is not None else 2 * math.pi for j in model.moving_joints
    ]
    worst = 0.0
    for _ in range(POSES):
        q = rng.uniform(lows, highs).tolist()
        ours = forward_kinematics(model, q)
        theirs = urdf_fk(root, dict(zip(model.joint_order, q, strict=True)))
        for name, t in ours.links.items():
            worst = max(worst, float(np.max(np.abs(theirs[name] - t))))
        for name, t in ours.end_effectors.items():
            worst = max(worst, float(np.max(np.abs(theirs[result.end_effector_links[name]] - t))))
    assert worst < TOL


def test_materials_are_rgba(exported: tuple[RobotModel, UrdfExport, ET.Element]) -> None:
    model, _, root = exported
    materials = {e.get("name"): e for e in root.findall("material")}
    assert set(materials) == set(model.materials)
    for name, material in model.materials.items():
        rgba = _floats(materials[name].find("color").get("rgba"), ())  # type: ignore[union-attr]
        expected = tuple(int(material.color[i : i + 2], 16) / 255 for i in (1, 3, 5)) + (1.0,)
        assert rgba == expected


# ---------------------------------------------------------------------------
# A small robot that has everything the shipped ones don't
# ---------------------------------------------------------------------------
SMALL = """\
schema: robot-description/0.1
name: small
title: "Small <test> & \\"robot\\" -- with dashes-"
description: "Ends in a dash -"
base_link: base
materials:
  arm: {color: "#ff8000"}
links:
  - name: base
    visuals:
      - {name: "plate <a> & \\"b\\" 'c'", shape: box, size: [0.2, 0.2, 0.02], material: arm}
      - {name: cone, shape: cylinder, radius_top: 0.03, radius_bottom: 0.05, length: 0.1}
      - {shape: sphere, radius: 0.04, collide: false}
  - name: arm
    visuals:
      - name: plate
        shape: hull
        r1: 0.04
        r2: 0.03
        length: 0.3
        thickness: 0.02
        origin: {rpy: [0.3, -0.2, 1.1]}
    collisions:
      - {name: guard, shape: box, size: [0.1, 0.1, 0.1]}
      - {name: ghost, shape: sphere, radius: 0.1, collide: false}
  - name: wheel
    visuals:
      - {name: tube, shape: cylinder, radius: 0.05, radius_inner: 0.02, length: 0.01}
  - name: slider
  - name: tip_link
joints:
  - name: shoulder
    type: revolute
    parent: base
    child: arm
    origin: {xyz: [0.01, -0.02, "100mm"], rpy: ["10deg", "-20deg", "30deg"]}
    axis: [0, 1, 1]
    limits: {lower: "-90deg", upper: "90deg", velocity: "90deg/s"}
    hardware:
      {device: arm_ctrl, channel: 2, gear_ratio: 5.18, direction: -1, zero_offset: "12.5deg"}
  - name: spin
    type: continuous
    parent: arm
    child: wheel
    origin: {xyz: ["300mm", 0, 0]}
    axis: [1, 0, 0]
  - name: slide
    type: prismatic
    parent: base
    child: slider
    origin: {rpy: [0, "90deg", 0]}
    axis: [0, 0, 1]
    limits: {lower: 0, upper: "50mm"}
  - name: weld
    type: fixed
    parent: slider
    child: tip_link
    origin: {xyz: [0, 0, 0.05]}
end_effectors:
  - name: tip
    parent: wheel
    origin: {xyz: [0, 0.05, 0], rpy: [0, 0, "45deg"]}
  - name: probe
    parent: tip_link
"""


@pytest.fixture(scope="module")
def small() -> tuple[RobotModel, UrdfExport, ET.Element]:
    model = load_robot_text(SMALL, filename="robots/small.yaml", expected_name="small")
    result = export_urdf(model)
    return model, result, ET.fromstring(result.text)


def _link(root: ET.Element, name: str) -> ET.Element:
    found = root.find(f"link[@name='{name}']")
    assert found is not None
    return found


def _joint(root: ET.Element, name: str) -> ET.Element:
    found = root.find(f"joint[@name='{name}']")
    assert found is not None
    return found


def test_small_robot_fk(small: tuple[RobotModel, UrdfExport, ET.Element]) -> None:
    model, result, root = small
    rng = np.random.default_rng(7)
    for _ in range(POSES):
        q = [rng.uniform(-1.5, 1.5), rng.uniform(-20, 20), rng.uniform(0, 0.05)]
        ours = forward_kinematics(model, q)
        theirs = urdf_fk(root, dict(zip(model.joint_order, q, strict=True)))
        for name, t in ours.links.items():
            np.testing.assert_allclose(theirs[name], t, rtol=0, atol=TOL)
        for name, t in ours.end_effectors.items():
            np.testing.assert_allclose(theirs[result.end_effector_links[name]], t, rtol=0, atol=TOL)


def test_xml_special_characters_are_escaped(
    small: tuple[RobotModel, UrdfExport, ET.Element],
) -> None:
    _, result, root = small
    visual = _link(root, "base").find("visual")
    assert visual is not None and visual.get("name") == "plate <a> & \"b\" 'c'"
    assert "&lt;a&gt; &amp; &quot;b&quot;" in result.text
    # The title lands in a comment: XML forbids "--" inside one and "-" at its end.
    header = result.text.split("<!--", 1)[1].split("-->", 1)[0]
    assert "--" not in header and not header.endswith("-")
    assert "Small <test> &" in header


def test_end_effectors_are_fixed_joints_to_empty_links(
    small: tuple[RobotModel, UrdfExport, ET.Element],
) -> None:
    _, result, root = small
    # "tip_link" is taken by a real link, so the end effector's link gets another name.
    assert result.end_effector_links == {"tip": "tip_link_2", "probe": "probe_link"}
    for ee, parent in (("tip", "wheel"), ("probe", "tip_link")):
        link = _link(root, result.end_effector_links[ee])
        assert len(link) == 0
        joint = _joint(root, f"{ee}_joint")
        assert joint.get("type") == "fixed"
        assert joint.find("parent").get("link") == parent  # type: ignore[union-attr]
        assert joint.find("axis") is None and joint.find("limit") is None


def test_hardware_is_a_comment(small: tuple[RobotModel, UrdfExport, ET.Element]) -> None:
    _, result, _ = small
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    root = ET.fromstring(result.text, parser=parser)
    comments = [str(c.text) for c in _joint(root, "shoulder") if c.tag is ET.Comment]
    assert len(comments) == 1
    text = comments[0]
    assert "hardware" in text and "arm_ctrl" in text and "channel 2" in text
    assert f"zero_offset {math.radians(12.5)!r} rad" in text
    assert "gear_ratio 5.18" in text and "direction -1" in text
    for name in ("spin", "slide", "weld"):
        assert not any("hardware" in str(c.text) for c in _joint(root, name) if c.tag is ET.Comment)


def test_continuous_joint_has_no_lower_upper(
    small: tuple[RobotModel, UrdfExport, ET.Element],
) -> None:
    _, _, root = small
    spin = _joint(root, "spin")
    limit = spin.find("limit")
    # No velocity in the robot file: no <limit> at all (URDF doesn't need one here).
    assert limit is None
    model = load_robot_text(
        SMALL.replace("    axis: [1, 0, 0]\n", "    axis: [1, 0, 0]\n    limits: {velocity: 2}\n"),
        expected_name="small",
    )
    limit = _joint(ET.fromstring(export_urdf(model).text), "spin").find("limit")
    assert limit is not None
    assert "lower" not in limit.attrib and "upper" not in limit.attrib
    assert float(limit.get("velocity", "nan")) == 2.0
    assert float(limit.get("effort", "nan")) == PLACEHOLDER_EFFORT


def test_missing_velocity_gets_a_placeholder_and_a_warning(
    small: tuple[RobotModel, UrdfExport, ET.Element],
) -> None:
    _, result, root = small
    limit = _joint(root, "slide").find("limit")
    assert limit is not None
    assert float(limit.get("velocity", "nan")) == PLACEHOLDER_VELOCITY
    assert float(limit.get("lower", "nan")) == 0.0 and float(limit.get("upper", "nan")) == 0.05
    assert [w for w in result.warnings if "joint 'slide'" in w and "velocity" in w]
    assert not [w for w in result.warnings if "joint 'shoulder'" in w]


def test_hull_cone_and_tube_warnings_name_their_link(
    small: tuple[RobotModel, UrdfExport, ET.Element],
) -> None:
    _, result, root = small
    (hull,) = [w for w in result.warnings if "hull" in w]
    assert "link 'arm'" in hull and "'plate'" in hull and "bounding box" in hull
    (cone,) = [w for w in result.warnings if "cone" in w]
    assert "link 'base'" in cone and "'cone'" in cone
    (tube,) = [w for w in result.warnings if "hollow" in w]
    assert "link 'wheel'" in tube and "'tube'" in tube
    # One warning per shape, even when it is written as visual and collision.
    assert len(result.warnings) == 4
    cone_cylinder = _link(root, "base").find("visual[@name='cone']/geometry/cylinder")
    assert cone_cylinder is not None and cone_cylinder.get("radius") == "0.05"
    tube_cylinder = _link(root, "wheel").find("visual/geometry/cylinder")
    assert tube_cylinder is not None and tube_cylinder.get("radius") == "0.05"


def test_hull_box_bounds_the_hull(small: tuple[RobotModel, UrdfExport, ET.Element]) -> None:
    model, _, root = small
    shape = model.link("arm").visuals[0]
    visual = _link(root, "arm").find("visual[@name='plate']")
    assert visual is not None
    size = np.array(_floats(visual.find("geometry/box").get("size"), ()))  # type: ignore[union-attr]
    np.testing.assert_allclose(size, [0.3 + 0.04 + 0.03, 0.08, 0.02], rtol=0, atol=1e-15)
    # The box centre, in the link frame, is the hull's x-centre turned by the shape's rpy.
    box_frame = _origin(visual.find("origin"))
    hull_frame = _origin(ET.Element("origin", rpy=" ".join(map(repr, shape.origin.rpy))))
    centre = hull_frame @ np.array([(0.3 + 0.03 - 0.04) / 2, 0, 0, 1])
    np.testing.assert_allclose(box_frame[:3, 3], centre[:3], rtol=0, atol=1e-15)
    np.testing.assert_allclose(box_frame[:3, :3], hull_frame[:3, :3], rtol=0, atol=1e-15)


def test_visuals_and_collisions(small: tuple[RobotModel, UrdfExport, ET.Element]) -> None:
    _, _, root = small
    base = _link(root, "base")
    # collide: true (the default) means visual and collision; collide: false visual only.
    assert len(base.findall("visual")) == 3
    assert [c.get("name") for c in base.findall("collision")] == ["plate <a> & \"b\" 'c'", "cone"]
    plate = base.find("visual/material")
    assert plate is not None and plate.get("name") == "arm"
    assert base.find("collision/material") is None
    # A collisions entry is collision only; with collide: false it is left out.
    arm = _link(root, "arm")
    assert [v.get("name") for v in arm.findall("visual")] == ["plate"]
    assert [c.get("name") for c in arm.findall("collision")] == ["plate", "guard"]


def test_mesh_is_visual_only() -> None:
    """Meshes load from P6-T2 on; build one by hand until then."""
    model = load_robot_text(SMALL, expected_name="small")
    arm = model.link("arm")
    meshes = (
        Shape("mesh", {"uri": "meshes/arm & co.glb", "scale": 0.001}, Origin(), name="arm mesh"),
        Shape("mesh", {"uri": "meshes/b.glb", "scale": (1.0, 2.0, 3.0)}, Origin(), material="arm"),
    )
    links = tuple(
        dataclasses.replace(
            link, visuals=link.visuals + meshes, collisions=link.collisions + meshes[1:]
        )
        if link is arm
        else link
        for link in model.links
    )
    result = export_urdf(dataclasses.replace(model, links=links))
    root = ET.fromstring(result.text)
    element = _link(root, "arm")
    found = element.findall("visual/geometry/mesh")
    assert [(m.get("filename"), m.get("scale")) for m in found] == [
        ("meshes/arm & co.glb", "0.001 0.001 0.001"),
        ("meshes/b.glb", "1.0 2.0 3.0"),
    ]
    assert element.find("collision/geometry/mesh") is None
    assert [w for w in result.warnings if "link 'arm'" in w and "mesh" in w and "collision" in w]


def test_export_is_pure() -> None:
    model = RobotCatalog().load("scara")
    assert export_urdf(model) == export_urdf(model)


def test_mass_com_and_acceleration_are_kept_and_the_placeholder_inertia_is_warned() -> None:
    text = SMALL.replace(
        "    collisions:\n      - {name: guard",
        "    inertial: {mass: 1.5, com: [0.1, 0, 0.02]}\n    collisions:\n      - {name: guard",
    ).replace('velocity: "90deg/s"}', 'velocity: "90deg/s", acceleration: "360deg/s^2"}')
    model = load_robot_text(text, filename="robots/small.yaml", expected_name="small")
    result = export_urdf(model)
    root = ET.fromstring(result.text)
    inertial = _link(root, "arm").find("inertial")
    assert inertial is not None
    assert inertial.find("mass").get("value") == "1.5"  # type: ignore[union-attr]
    assert inertial.find("origin").get("xyz") == "0.1 0.0 0.02"  # type: ignore[union-attr]
    assert inertial.find("inertia").get("ixx") == repr(PLACEHOLDER_INERTIA)  # type: ignore[union-attr]
    assert _link(root, "base").find("inertial") is None  # no mass, no <inertial>
    (warning,) = [w for w in result.warnings if "inertia" in w]
    assert "link 'arm'" in warning and "placeholder" in warning
    assert f"limits.acceleration {math.radians(360)!r} rad/s^2" in result.text
    assert "Not exported: acceleration limits" in result.text


def test_warnings_show_short_numbers(small: tuple[RobotModel, UrdfExport, ET.Element]) -> None:
    _, result, _ = small
    (hull,) = [w for w in result.warnings if "hull" in w]
    assert "(0.37 x 0.08 x 0.02 m)" in hull, hull
