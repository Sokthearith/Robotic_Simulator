"""URDF import (P6-T3, ADR-0018): URDF text -> robot-file dict + warnings.

The FK check uses a reference URDF forward kinematics written here, straight
from the URDF semantics (T_child = T_parent · origin(xyz, rpy) · motion(axis,
q)) and run on the URDF text itself, so it shares no code with the importer
or with ``kinematics.fk``.
"""

from __future__ import annotations

import math
import re
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
import yaml

from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.model.loader import load_robot_text
from robotic_simulator.model.robot import RobotModel
from robotic_simulator.model.urdf_import import (
    MAX_ELEMENTS,
    UrdfImport,
    UrdfImportError,
    import_urdf,
)

DATA = Path(__file__).parent / "data" / "urdf"
FIXTURES = ["industrial_6axis.urdf", "scara.urdf", "unsupported_elements.urdf"]


def read(name: str) -> str:
    return (DATA / name).read_text(encoding="utf-8")


def load(result: UrdfImport) -> RobotModel:
    return load_robot_text(yaml.safe_dump(result.robot, sort_keys=False))


def urdf(body: str, name: str = "t") -> str:
    return f'<robot name="{name}">{body}</robot>'


def joint(name: str, parent: str, child: str, jtype: str = "revolute", extra: str = "") -> str:
    moves_in_range = jtype in ("revolute", "prismatic")
    limit = '<limit lower="-1" upper="1" effort="1" velocity="1"/>' if moves_in_range else ""
    return (
        f'<joint name="{name}" type="{jtype}"><parent link="{parent}"/>'
        f'<child link="{child}"/>{limit}{extra}</joint>'
    )


TWO_LINKS = '<link name="a"/><link name="b"/>'


# ---------------------------------------------------------------------------
# Reference URDF forward kinematics (test only)
# ---------------------------------------------------------------------------
def _rx(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], dtype=float)


def _ry(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], dtype=float)


def _rz(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], dtype=float)


def _vec(el: ET.Element | None, attr: str, default: str) -> np.ndarray:
    raw = el.get(attr, default) if el is not None else default
    return np.array([float(v) for v in raw.split()], dtype=float)


def _origin(el: ET.Element) -> np.ndarray:
    """URDF <origin>: translate xyz, then rotate by fixed-axis rpy, Rz(y)·Ry(p)·Rx(r)."""
    o = el.find("origin")
    roll, pitch, yaw = _vec(o, "rpy", "0 0 0")
    t = np.eye(4)
    t[:3, :3] = _rz(yaw) @ _ry(pitch) @ _rx(roll)
    t[:3, 3] = _vec(o, "xyz", "0 0 0")
    return t


def _motion(jtype: str, axis: np.ndarray, q: float) -> np.ndarray:
    t = np.eye(4)
    if jtype == "prismatic":
        t[:3, 3] = axis * q
    elif jtype in ("revolute", "continuous"):
        k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
        t[:3, :3] = np.eye(3) + math.sin(q) * k + (1 - math.cos(q)) * (k @ k)
    return t


def reference_fk(text: str, q: dict[str, float]) -> dict[str, np.ndarray]:
    """World transform of every URDF link for the joint values ``q`` (by URDF joint name)."""
    root = ET.fromstring(text)
    links = [el.get("name") for el in root.findall("link")]
    joints = root.findall("joint")  # not the <joint>s inside <transmission>
    children = {j.find("child").get("link") for j in joints}  # type: ignore[union-attr]
    (base,) = [name for name in links if name not in children]
    world: dict[str, np.ndarray] = {base: np.eye(4)}
    while len(world) < len(links):
        for j in joints:
            parent = j.find("parent").get("link")  # type: ignore[union-attr]
            child = j.find("child").get("link")  # type: ignore[union-attr]
            if parent not in world or child in world:
                continue
            axis = _vec(j.find("axis"), "xyz", "1 0 0")
            axis = axis / np.linalg.norm(axis)
            value = q.get(j.get("name", ""), 0.0)
            world[child] = world[parent] @ _origin(j) @ _motion(j.get("type", ""), axis, value)
    return world  # type: ignore[return-value]


def random_poses(text: str, n: int, seed: int) -> list[dict[str, float]]:
    """``n`` joint-value sets inside the URDF limits (continuous: two turns either way)."""
    rng = np.random.default_rng(seed)
    ranges = {}
    for j in ET.fromstring(text).findall("joint"):
        jtype = j.get("type")
        if jtype == "continuous":
            ranges[j.get("name")] = (-2 * math.pi, 2 * math.pi)
        elif jtype in ("revolute", "prismatic"):
            lim = j.find("limit")
            assert lim is not None
            ranges[j.get("name")] = (float(lim.get("lower", 0)), float(lim.get("upper", 0)))
    return [
        {name: float(rng.uniform(lo, hi)) for name, (lo, hi) in ranges.items()} for _ in range(n)
    ]


# ---------------------------------------------------------------------------
# The three fixtures
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("fixture", FIXTURES)
def test_fixture_imports_and_loads(fixture: str) -> None:
    result = import_urdf(read(fixture))
    model = load(result)
    root = ET.fromstring(read(fixture))
    assert len(model.links) == len(root.findall("link"))
    assert len(model.joints) == len(root.findall("joint"))
    assert model.title == root.get("name")


@pytest.mark.parametrize("fixture", FIXTURES)
def test_fk_equals_reference_urdf_fk(fixture: str) -> None:
    text = read(fixture)
    model = load(import_urdf(text))
    root = ET.fromstring(text)
    # The importer keeps the URDF order of links and joints (names may be made snake_case).
    link_map = dict(
        zip(
            [el.get("name") for el in root.findall("link")],
            [lk.name for lk in model.links],
            strict=True,
        )
    )
    joint_map = dict(
        zip(
            [el.get("name") for el in root.findall("joint")],
            [j.name for j in model.joints],
            strict=True,
        )
    )
    worst = 0.0
    tips = []
    for pose in random_poses(text, 1000, seed=FIXTURES.index(fixture)):
        ours = {joint_map[name]: value for name, value in pose.items()}
        q = [ours[name] for name in model.joint_order]
        fk = forward_kinematics(model, q)
        reference = reference_fk(text, pose)
        assert len(reference) == len(model.links)
        for urdf_link, expected in reference.items():
            worst = max(worst, float(np.max(np.abs(fk.links[link_map[urdf_link]] - expected))))
        tips.append(fk.end_effectors[model.end_effectors[0].name][:3, 3])
    assert worst < 1e-9
    assert np.ptp(np.array(tips), axis=0).max() > 0.05  # the poses really move the tip


def test_industrial_arm() -> None:
    result = import_urdf(read("industrial_6axis.urdf"))
    robot = result.robot
    assert result.warnings == []
    assert robot["schema"] == "robot-description/0.1"
    assert robot["name"] == "industrial_6axis"
    assert robot["base_link"] == "base_link"
    assert [e["name"] for e in robot["end_effectors"]] == ["tool0"]
    assert robot["home"] == {f"joint_{i}": 0.0 for i in range(1, 7)}
    assert robot["materials"] == {"orange": {"color": "#ff7300"}, "grey": {"color": "#4c4c52"}}
    j1 = robot["joints"][0]
    assert j1["axis"] == [0.0, 0.0, -1.0]
    assert j1["limits"] == {
        "lower": -2.9670597283903604,
        "upper": 2.9670597283903604,
        "velocity": 2.6179938779914944,
    }  # effort is ignored
    assert robot["collision"] == {"ignore_adjacent": True, "ignore_pairs": [], "floor": True}
    assert robot["ik"] == {"solver": "dls", "orientation": "none"}
    base = robot["links"][0]
    assert base["visuals"] == [
        {
            "shape": "cylinder",
            "radius": 0.16,
            "length": 0.2,
            "name": "pedestal",
            "origin": {"xyz": [0.0, 0.0, 0.1], "rpy": [0.0, 0.0, 0.0]},
            "collide": False,
            "material": "grey",
        }
    ]
    assert base["collisions"] == [
        {
            "shape": "cylinder",
            "radius": 0.17,
            "length": 0.2,
            "origin": {"xyz": [0.0, 0.0, 0.1], "rpy": [0.0, 0.0, 0.0]},
        }
    ]
    wrist = robot["links"][5]
    assert wrist["visuals"][0]["shape"] == "sphere" and "origin" not in wrist["visuals"][0]


def test_scara() -> None:
    result = import_urdf(read("scara.urdf"))
    robot = result.robot
    joints = {j["name"]: j for j in robot["joints"]}
    assert joints["q3"]["type"] == "prismatic"
    assert joints["q3"]["axis"] == [0.0, 0.0, -1.0]  # "0 0 -2", normalised
    assert joints["q4"]["limits"] == {"velocity": 6.28}  # continuous: no lower/upper
    assert "axis" not in joints["roll_to_tool"] and "limits" not in joints["roll_to_tool"]
    # One end effector per leaf link, in URDF order.
    assert [(e["name"], e["parent"]) for e in robot["end_effectors"]] == [
        ("tool", "tool"),
        ("camera", "camera"),
    ]
    # Home: zeros, clamped into the limits (the quill's stroke starts at 20 mm).
    assert robot["home"] == {"q1": 0.0, "q2": 0.0, "q3": 0.02, "q4": 0.0}
    links = {lk["name"]: lk for lk in robot["links"]}
    assert links["base"]["inertial"] == {"mass": 8.0, "com": [0.0, 0.0, 0.15]}
    # A visual's own <material> with a colour is defined, and reused by name later.
    assert robot["materials"]["steel"] == {"color": "#475469"}
    assert links["quill"]["visuals"][0]["material"] == "steel"
    assert result.warnings == [
        "<inertia> of link(s) 'base', 'arm1' dropped: only the mass and centre of mass"
        " are kept (this format doesn't store an inertia matrix yet)"
    ]
    model = load(result)
    assert model.joint_order == ("q1", "q2", "q3", "q4")
    assert model.joints[3].limits.lower is None and model.joints[3].limits.upper is None


# ---------------------------------------------------------------------------
# Warnings
# ---------------------------------------------------------------------------
EXPECTED_WARNINGS = [
    "<material name='glass'>: its transparency",
    "<material name='wood'>: its <texture>",
    "link 'upperArm' is now 'upper_arm'",
    "link 'base_link', visual 'base_shell': mesh 'package://demo/meshes/base.stl' can't be drawn",
    "link 'upperArm', visual #1: mesh 'package://demo/meshes/upper_arm.dae' can't be drawn",
    "link 'upperArm', visual #1: <material name='wood'> has no colour",
    "link 'upperArm', collision #1: mesh 'package://demo/meshes/upper_arm_collision.stl' dropped",
    "joint 'shoulder': <dynamics> skipped",
    "joint 'shoulder': <safety_controller> skipped",
    "joint 'elbow': <calibration> skipped",
    # Phase 7 reads <mimic> (ADR-0022), but a sliding joint can't follow a turning one.
    "joint 'finger_joint': <mimic joint='elbow'> skipped",
    "<transmission name='shoulder_trans'> skipped",
    "<gazebo> skipped",
    "<gazebo reference='forearm'> skipped",
    "<ros2_control name='DemoSystem' type='system'> skipped",
]


def test_every_unsupported_element_gets_one_warning_naming_it() -> None:
    warnings = import_urdf(read("unsupported_elements.urdf")).warnings
    assert len(warnings) == len(EXPECTED_WARNINGS)
    for expected in EXPECTED_WARNINGS:
        assert sum(w.startswith(expected) for w in warnings) == 1, expected


@pytest.mark.parametrize("fixture", FIXTURES)
def test_every_warning_names_its_element(fixture: str) -> None:
    for warning in import_urdf(read(fixture)).warnings:
        head = warning.split(":")[0]
        assert "<" in head or "'" in head, warning


def test_placeholder_boxes_stand_in_for_other_meshes() -> None:
    links = {lk["name"]: lk for lk in import_urdf(read("unsupported_elements.urdf")).robot["links"]}
    # With a collision box, the placeholder takes its size and place.
    (base_visual,) = links["base_link"]["visuals"]
    assert base_visual["shape"] == "box" and base_visual["size"] == [0.2, 0.2, 0.1]
    assert base_visual["origin"] == {"xyz": [0.0, 0.0, 0.05], "rpy": [0.0, 0.0, 0.0]}
    assert base_visual["name"] == "base_shell (placeholder for package://demo/meshes/base.stl)"
    assert base_visual["collide"] is False and base_visual["material"] == "glass"
    # Without one, a small cube at the mesh's origin; the collision mesh is dropped.
    (arm_visual,) = links["upper_arm"]["visuals"]
    assert arm_visual["size"] == [0.05, 0.05, 0.05]
    assert arm_visual["origin"]["xyz"] == [0.15, 0.0, 0.0]
    assert "collisions" not in links["upper_arm"]


def test_glb_mesh_becomes_a_mesh_shape() -> None:
    # Mesh shapes are refused by the loader until P6-T2, so this checks the dict only.
    text = urdf(
        '<link name="a">'
        '<visual><origin xyz="0 0 0.1"/><geometry>'
        '<mesh filename="package://arm/meshes/visual/base.glb" scale="0.001 0.001 0.001"/>'
        "</geometry></visual>"
        '<visual name="lid"><geometry><mesh filename="meshes/lid.GLB"/></geometry></visual>'
        '<collision><geometry><mesh filename="meshes/base.glb"/></geometry></collision>'
        "</link>"
    )
    result = import_urdf(text)
    first, lid = result.robot["links"][0]["visuals"]
    assert first == {
        "shape": "mesh",
        "uri": "meshes/visual/base.glb",
        "scale": [0.001, 0.001, 0.001],
        "origin": {"xyz": [0.0, 0.0, 0.1], "rpy": [0.0, 0.0, 0.0]},
        "collide": False,
    }
    assert lid == {"shape": "mesh", "uri": "meshes/lid.GLB", "name": "lid", "collide": False}
    assert "collisions" not in result.robot["links"][0]
    assert result.warnings == [
        "link 'a', visual #1: mesh 'package://arm/meshes/visual/base.glb' is now"
        " 'meshes/visual/base.glb': put the file in the meshes/ folder next to the robot file",
        "link 'a', collision #1: mesh 'meshes/base.glb' dropped: meshes are visual only here,"
        " so give the link a box or cylinder for collision checks",
    ]


@pytest.mark.parametrize(
    ("filename", "uri"),
    [
        ("file:///home/me/arm/link.glb", "meshes/link.glb"),
        ("../meshes/link.glb", "meshes/link.glb"),
        ("package://p/meshes/../x/link.glb", "meshes/link.glb"),
        ("C:\\robots\\link.glb", "meshes/link.glb"),
    ],
)
def test_mesh_paths_become_relative_under_meshes(filename: str, uri: str) -> None:
    text = urdf(
        f'<link name="a"><visual><geometry><mesh filename="{filename}"/></geometry></visual></link>'
    )
    assert import_urdf(text).robot["links"][0]["visuals"][0]["uri"] == uri


def test_xacro_and_unknown_elements_are_skipped_with_a_warning() -> None:
    text = (
        '<robot name="t" xmlns:xacro="http://www.ros.org/wiki/xacro">'
        '<xacro:property name="reach" value="0.5"/>'
        '<link name="a"><self_collide/><visual><geometry><capsule radius="1" length="2"/>'
        "</geometry></visual><visual/></link>"
        '<sensor name="cam"/>'
        "</robot>"
    )
    warnings = import_urdf(text).warnings
    assert warnings[0].startswith("<xacro:property name='reach'> skipped: xacro")
    assert warnings[1].startswith("link 'a': <self_collide> skipped")
    assert warnings[2].startswith("link 'a', visual #1 skipped: <capsule>")
    assert warnings[3] == "link 'a', visual #2 skipped: it has no <geometry>"
    assert warnings[4] == "<sensor name='cam'> skipped: it is not part of the URDF subset"


# ---------------------------------------------------------------------------
# Joints: axis, limits, types, names
# ---------------------------------------------------------------------------
def test_axis_defaults_to_x_and_is_normalised() -> None:
    text = urdf(
        TWO_LINKS + '<link name="c"/>' + joint("j1", "a", "b")
        + joint("j2", "b", "c", extra='<axis xyz="0 3 4"/>')
    )  # fmt: skip
    j1, j2 = import_urdf(text).robot["joints"]
    assert j1["axis"] == [1.0, 0.0, 0.0]  # URDF's default, not ours (0 0 1)
    assert j2["axis"] == pytest.approx([0.0, 0.6, 0.8])


def test_continuous_has_no_limits() -> None:
    text = urdf(
        TWO_LINKS + '<link name="c"/>' + joint("wheel", "a", "b", "continuous")
        + joint("roll", "b", "c", "continuous", '<limit lower="-1" upper="1" velocity="2"/>')
    )  # fmt: skip
    result = import_urdf(text)
    wheel, roll = result.robot["joints"]
    assert "limits" not in wheel
    assert roll["limits"] == {"velocity": 2.0}
    assert result.warnings == [
        "joint 'roll': <limit> lower and upper ignored: a continuous joint turns without end"
        " (make it revolute to keep them)"
    ]
    model = load(result)
    assert all(j.limits.lower is None and j.limits.upper is None for j in model.joints)


def test_limit_details() -> None:
    text = urdf(
        TWO_LINKS + '<link name="c"/>'
        '<joint name="j1" type="revolute"><parent link="a"/><child link="b"/>'
        '<limit effort="1" velocity="0"/></joint>'
        '<joint name="j2" type="prismatic"><parent link="b"/><child link="c"/>'
        '<limit lower="-0.1" effort="1" velocity="0.2"/></joint>'
    )
    result = import_urdf(text)
    j1, j2 = result.robot["joints"]
    assert j1["limits"] == {"lower": 0.0, "upper": 0.0}
    assert j2["limits"] == {"lower": -0.1, "upper": 0.0, "velocity": 0.2}
    assert result.robot["home"] == {"j1": 0.0, "j2": 0.0}
    assert result.warnings == [
        "joint 'j1': <limit> has no lower or upper, so URDF's default 0 is used"
        " and the joint can't move",
        "joint 'j1': <limit velocity=\"0\"> ignored: a speed limit must be greater than 0",
        "joint 'j2': <limit> has no lower or upper, so URDF's default 0 is used",
    ]
    load(result)


def test_home_is_clamped_into_the_limits() -> None:
    text = urdf(
        TWO_LINKS + '<link name="c"/>'
        '<joint name="up" type="revolute"><parent link="a"/><child link="b"/>'
        '<limit lower="0.5" upper="1" velocity="1"/></joint>'
        '<joint name="down" type="prismatic"><parent link="b"/><child link="c"/>'
        '<limit lower="-0.3" upper="-0.1" velocity="1"/></joint>'
    )
    assert import_urdf(text).robot["home"] == {"up": 0.5, "down": -0.1}


def test_floating_and_planar_become_fixed() -> None:
    text = urdf(
        TWO_LINKS
        + '<link name="c"/>'
        + joint("f", "a", "b", "floating")
        + joint("p", "b", "c", "planar")
    )
    result = import_urdf(text)
    assert [j["type"] for j in result.robot["joints"]] == ["fixed", "fixed"]
    assert result.warnings == [
        "joint 'f' is floating, which this format doesn't have: it is imported as fixed",
        "joint 'p' is planar, which this format doesn't have: it is imported as fixed",
    ]
    assert result.robot["home"] == {}
    load(result)


def test_names_are_made_snake_case() -> None:
    text = urdf(
        '<link name="Base Link"/><link name="upperArm"/><link name="upper_arm"/>'
        '<link name="2nd"/>'
        + joint("Shoulder-Pan", "Base Link", "upperArm")
        + joint("j2", "upperArm", "upper_arm")
        + joint("j3", "upper_arm", "2nd"),
        name="My Robot (v2)",
    )
    result = import_urdf(text)
    robot = result.robot
    assert robot["name"] == "my_robot_v2" and robot["title"] == "My Robot (v2)"
    # 'upper_arm' was valid, so it keeps its name and 'upperArm' moves aside.
    assert [lk["name"] for lk in robot["links"]] == [
        "base_link",
        "upper_arm_2",
        "upper_arm",
        "link_2nd",
    ]
    assert robot["base_link"] == "base_link"
    assert robot["joints"][0]["name"] == "shoulder_pan"
    assert robot["joints"][0]["child"] == "upper_arm_2"
    assert "link 'upperArm' is now 'upper_arm_2'" in result.warnings[1]
    assert [e["name"] for e in robot["end_effectors"]] == ["link_2nd"]
    load(result)


def test_a_single_link_robot() -> None:
    result = import_urdf(urdf('<link name="only"/>'))
    assert result.robot["base_link"] == "only"
    assert result.robot["end_effectors"][0]["parent"] == "only"
    assert result.robot["joints"] == [] and result.robot["home"] == {}
    load(result)


def test_materials() -> None:
    text = urdf(
        '<material name="Red"><color rgba="1 0 0 1"/></material>'
        '<link name="a"><visual><geometry><box size="1 1 1"/></geometry>'
        '<material name="Red"/></visual>'
        '<visual><geometry><sphere radius="1"/></geometry>'
        '<material name=""><color rgba="0 0.5 1 1"/></material></visual>'
        '<visual><geometry><sphere radius="1"/></geometry><material name="nowhere"/></visual>'
        "</link>"
    )
    result = import_urdf(text)
    assert result.robot["materials"] == {
        "red": {"color": "#ff0000"},
        "material": {"color": "#0080ff"},
    }
    visuals = result.robot["links"][0]["visuals"]
    assert [v.get("material") for v in visuals] == ["red", "material", None]
    assert result.warnings[0] == (
        "material 'Red' is now 'red': names here are snake_case"
        " (lower-case letters, digits and _, starting with a letter)"
    )
    assert result.warnings[1].startswith(
        "link 'a', visual #3: <material name='nowhere'> has no colour"
    )
    load(result)


def test_import_is_pure() -> None:
    text = read("unsupported_elements.urdf")
    first, second = import_urdf(text), import_urdf(text)
    assert first == second
    first.robot["links"].clear()
    first.warnings.clear()
    assert import_urdf(text) == second


def test_xml_declaration_and_namespace_are_fine() -> None:
    text = '<?xml version="1.0" encoding="UTF-8"?>\n<robot name="t"><link name="a"/></robot>'
    assert import_urdf(text).robot["base_link"] == "a"


# ---------------------------------------------------------------------------
# Security
# ---------------------------------------------------------------------------
@pytest.mark.parametrize(
    "text",
    [
        '<!DOCTYPE robot SYSTEM "http://example.com/robot.dtd">'
        '<robot name="t"><link name="a"/></robot>',
        '<?xml version="1.0"?>\n<!doctype robot [<!ENTITY x SYSTEM "file:///etc/passwd">]>'
        '<robot name="&x;"><link name="a"/></robot>',
        '<!DOCTYPE lolz [<!ENTITY lol "lol"><!ENTITY lol2 "&lol;&lol;&lol;&lol;">]>'
        '<robot name="&lol2;"><link name="a"/></robot>',
        '<robot name="t"><link name="a"/><!ENTITY x "y"></robot>',
        '<robot name="t"><link name="a"/><! DOCTYPE x></robot>',
    ],
)
def test_doctype_and_entities_are_refused(text: str) -> None:
    with pytest.raises(UrdfImportError, match=r"declares a <!(DOCTYPE|ENTITY)>, which is refused"):
        import_urdf(text)


def test_refusal_is_a_plain_value_error() -> None:
    with pytest.raises(ValueError, match="Remove the <!ENTITY"):
        import_urdf('<!ENTITY x "y"><robot name="t"><link name="a"/></robot>')


# ---------------------------------------------------------------------------
# Errors: each names the element
# ---------------------------------------------------------------------------
@pytest.mark.parametrize(
    ("text", "message"),
    [
        ("not xml at all", "this is not valid XML"),
        ("<robot name='t'><link name='a'></robot>", "this is not valid XML"),
        (
            "<sdf version='1.6'><model/></sdf>",
            "this is not a URDF: the top element is <sdf>, not <robot>",
        ),
        (urdf(""), "this URDF has no <link>"),
        (urdf('<link name="a"/><link/>'), '<link> #2 has no name="…"'),
        (urdf('<link name="a"/><link name="a"/>'), "two <link> elements are called 'a'"),
        (
            urdf(TWO_LINKS + joint("j", "a", "b") + joint("j", "a", "b")),
            "two <joint> elements are called 'j'",
        ),
        (
            urdf(TWO_LINKS + joint("j", "a", "nope")),
            "joint 'j': child link 'nope' is not a <link> in this URDF",
        ),
        (
            urdf(TWO_LINKS + joint("j", "nope", "b")),
            "joint 'j': parent link 'nope' is not a <link> in this URDF",
        ),
        (
            urdf(TWO_LINKS + '<joint name="j" type="fixed"><child link="b"/></joint>'),
            "joint 'j' has no <parent link=\"…\"/>",
        ),
        (
            urdf(TWO_LINKS + '<link name="c"/>' + joint("j", "a", "b")),
            "links 'a', 'c' are each the child of no joint",
        ),
        (
            urdf(TWO_LINKS + joint("j1", "a", "b") + joint("j2", "b", "a")),
            "every link is the child of a joint",
        ),
        (
            urdf(TWO_LINKS + '<link name="c"/>' + joint("j1", "b", "c") + joint("j2", "c", "b")),
            "link(s) 'b', 'c' can't be reached from the root link 'a': their joints form a loop",
        ),
        (urdf(TWO_LINKS + joint("j", "a", "a")), "joint 'j' connects link 'a' to itself"),
        (
            urdf(TWO_LINKS + '<link name="c"/>' + joint("j1", "a", "c") + joint("j2", "b", "c")),
            "link 'c' is the child of two joints, 'j1' and 'j2'",
        ),
        (
            urdf(
                TWO_LINKS
                + '<joint name="j" type="revolute"><parent link="a"/><child link="b"/></joint>'
            ),
            'joint \'j\' is revolute but has no <limit lower="…" upper="…"/>',
        ),
        (
            urdf(TWO_LINKS + joint("j", "a", "b", extra='<axis xyz="0 0 0"/>')),
            "joint 'j': <axis xyz=\"0 0 0\"> has no direction",
        ),
        (
            urdf(TWO_LINKS + joint("j", "a", "b", "ball")),
            "joint 'j': type 'ball' is not a joint type",
        ),
        (
            urdf(TWO_LINKS + joint("j", "a", "b", extra='<origin xyz="0 0 ${h}"/>')),
            "joint 'j': <origin> xyz=\"0 0 ${h}\" is not 3 number(s) (is this a xacro file",
        ),
        (
            urdf(TWO_LINKS + joint("j", "a", "b", extra='<origin rpy="0 0"/>')),
            "joint 'j': <origin> rpy=\"0 0\" needs 3 finite numbers",
        ),
        (
            urdf(TWO_LINKS + joint("j", "a", "b", extra='<origin xyz="0 nan 0"/>')),
            "needs 3 finite numbers",
        ),
        (
            urdf(
                TWO_LINKS + '<joint name="j" type="revolute"><parent link="a"/><child link="b"/>'
                '<limit lower="1" upper="-1"/></joint>'
            ),
            'joint \'j\': <limit lower="1"> is above upper="-1"',
        ),
        (
            urdf('<link name="a"><visual><geometry><box/></geometry></visual></link>'),
            "link 'a', visual #1: <box> has no size",
        ),
    ],
)
def test_errors_name_the_element(text: str, message: str) -> None:
    with pytest.raises(UrdfImportError, match=re.escape(message)):
        import_urdf(text)


def test_not_text_is_refused() -> None:
    with pytest.raises(UrdfImportError, match="given as text"):
        import_urdf(b"<robot/>")  # type: ignore[arg-type]


# ---- size: the import is linear and capped (an upload must not stall the backend) ----
def chain(n: int) -> str:
    links = "".join(f'<link name="l{i}"/>' for i in range(n + 1))
    joints = "".join(
        f'<joint name="j{i}" type="fixed"><parent link="l{i}"/><child link="l{i + 1}"/></joint>'
        for i in range(n)
    )
    return f'<robot name="long">{links}{joints}</robot>'


def test_a_chain_at_the_cap_imports_quickly() -> None:
    t0 = time.perf_counter()
    result = import_urdf(chain(MAX_ELEMENTS - 1))  # MAX_ELEMENTS links
    assert len(result.robot["links"]) == MAX_ELEMENTS
    assert time.perf_counter() - t0 < 2.0  # linear: name checks use sets, not lists


def test_too_many_links_or_joints_are_refused_in_plain_words() -> None:
    expected = f"{MAX_ELEMENTS + 1} <link> elements; the import takes up to {MAX_ELEMENTS}"
    with pytest.raises(UrdfImportError, match=expected):
        import_urdf(chain(MAX_ELEMENTS))


def test_a_huge_text_is_refused_before_parsing() -> None:
    text = "<robot name='t'><link name='a'/>" + "<!-- padding -->" * 400_000 + "</robot>"
    with pytest.raises(UrdfImportError, match="million characters long; the import takes up to 5"):
        import_urdf(text)


def test_a_mesh_scale_must_be_positive() -> None:
    text = (
        '<robot name="t"><link name="a"><visual><geometry>'
        '<mesh filename="meshes/a.glb" scale="1 0 1"/></geometry></visual></link></robot>'
    )
    with pytest.raises(UrdfImportError, match="mesh scale must be greater than 0"):
        import_urdf(text)
