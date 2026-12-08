"""Robot description 0.2 (Phase 7, P7-T5; ADR-0021 to ADR-0024): the file format.

Every 0.2 field loads (``data/robots_v02/gripper_arm.yaml`` has them all), a
0.1 file loads and is served exactly as before, a 0.1 file that uses a 0.2
field is refused naming it, and the committed JSON Schemas are up to date.
"""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from robotic_simulator.model import RobotDescriptionError
from robotic_simulator.model.catalog import RobotCatalog
from robotic_simulator.model.loader import load_robot, load_robot_text
from robotic_simulator.model.schema import json_schema_text

ROOT = Path(__file__).resolve().parents[2]
GRIPPER = Path(__file__).parent / "data" / "robots_v02" / "gripper_arm.yaml"
ARM = (ROOT / "robots" / "two_link_arm.yaml").read_text("utf-8")


def problems(text: str) -> str:
    with pytest.raises(RobotDescriptionError) as info:
        load_robot_text(text, "robots/gripper_arm.yaml")
    return str(info.value)


def gripper(old: str = "", new: str = "") -> str:
    text = GRIPPER.read_text("utf-8")
    assert old in text
    return text.replace(old, new, 1)


def test_every_0_2_field_loads() -> None:
    model = load_robot(GRIPPER)
    assert model.schema == "robot-description/0.2"
    assert (model.mount.type, model.mount.height) == ("wall", pytest.approx(1.2))
    assert model.joint_order == ("shoulder", "elbow", "finger_l_joint")
    assert [j.name for j in model.mimic_joints] == ["finger_r_joint"]
    finger = model.joint("finger_r_joint")
    assert finger.mimic is not None and finger.mimic.multiplier == -1.0
    shapes = {s.name: s for link in model.links for s in (*link.visuals, *link.collisions)}
    assert shapes["upper capsule"].params == {"radius": 0.03, "length": pytest.approx(0.2)}
    assert shapes["upper capsule"].collide
    housing = shapes["upper housing"]
    assert housing.params["kind"] == "housing" and housing.params["params"]["bolts"] == 6
    assert not housing.collide  # parts are drawn only (ADR-0021)
    (tcp,) = model.end_effectors
    assert tcp.tool is not None and (tcp.tool.type, tcp.tool.length) == ("gripper2", 0.08)
    assert model.builder is not None and model.builder["version"] == 1  # extra keys kept
    assert model.warnings == ()


def test_the_served_0_2_model_carries_the_new_fields() -> None:
    data = load_robot(GRIPPER).to_json()
    assert data["schema"] == "robot-description/0.2"
    assert data["mount"] == {"type": "wall", "height": pytest.approx(1.2)}
    assert data["builder"]["template"] == "arm_2dof"
    assert data["joint_order"] == ["shoulder", "elbow", "finger_l_joint"]
    joints = {j["name"]: j for j in data["joints"]}
    assert joints["finger_r_joint"]["mimic"] == {
        "joint": "finger_l_joint",
        "multiplier": -1.0,
        "offset": 0.0,
    }
    assert "mimic" not in joints["shoulder"]
    assert data["end_effectors"][0]["tool"] == {"type": "gripper2", "length": 0.08, "grip": 0.5}
    json.dumps(data)  # JSON-ready


@pytest.mark.parametrize(
    "name",
    [
        n
        for n in RobotCatalog(ROOT / "robots").builtin_names()
        if "robot-description/0.1" in (ROOT / "robots" / f"{n}.yaml").read_text()
    ],
)
def test_every_0_1_robot_is_served_without_0_2_keys(name: str) -> None:
    data = load_robot(ROOT / "robots" / f"{name}.yaml").to_json()
    assert data["schema"] == "robot-description/0.1"
    assert not {"mount", "builder"} & set(data)
    assert all("mimic" not in j for j in data["joints"])
    assert all("tool" not in e for e in data["end_effectors"])


def test_a_0_1_file_with_the_new_schema_line_loads() -> None:
    model = load_robot_text(ARM.replace("robot-description/0.1", "robot-description/0.2"))
    assert model.schema == "robot-description/0.2" and model.mount.is_identity


@pytest.mark.parametrize(
    ("old", "new", "words"),
    [
        ("base_link: base", "base_link: base\nmount: {type: wall, height: 1}", "mount is a"),
        ("base_link: base", "base_link: base\nbuilder: {template: x}", "builder is a"),
        (
            "- {name: foot, shape: box, size: [0.20, 0.20, 0.02]",
            "- {name: foot, shape: capsule, radius: 0.1, length: 0.02",
            "a capsule shape is a",
        ),
        ('    origin: {xyz: ["250mm", 0, 0]}', "    tool: {type: pen, length: 0.1}", "tool is a"),
    ],
)
def test_a_0_1_file_using_a_0_2_field_is_refused_naming_it(old: str, new: str, words: str) -> None:
    assert old in ARM
    with pytest.raises(RobotDescriptionError) as info:
        load_robot_text(ARM.replace(old, new, 1))
    assert words in str(info.value)
    assert "schema: robot-description/0.2" in str(info.value)


@pytest.mark.parametrize(
    ("old", "new", "words"),
    [
        ('height: "1200mm"', "height: -1", "mount height must be 0 or more"),
        ("type: wall", "type: ceiling, height: 0}\n#", "a ceiling mount needs a height"),
        ("type: wall", "type: roof",
         "'roof' is not allowed here; use one of: floor, wall, ceiling"),
        ("radius: 0.03, length", "radius: 0, length", "radius must be greater than 0"),
        ('length: "200mm"', "length: -0.1", "length must be 0 or more"),
        ("shape: part, kind: housing", "shape: part, kind: gizmo", "'gizmo' is not allowed here"),
        ("finish: matte,", "finish: matte, collide: true,", "a part is only drawn"),
        ("collisions:\n      - {name: upper capsule, shape: capsule, radius: 0.03,",
         "collisions:\n      - {name: upper capsule, shape: part, kind: tube, radius: 0.03,",
         "unknown field 'radius'"),
        ("type: gripper2, length: 80mm, grip: 0.5", "type: gripper2, length: 80mm, grip: 2",
         "less than or equal to 1"),
        ("type: gripper2", "type: laser", "'laser' is not allowed here"),
    ],
)  # fmt: skip
def test_bad_0_2_values_are_refused_in_plain_words(old: str, new: str, words: str) -> None:
    assert words in problems(gripper(old, new))


def test_the_committed_json_schemas_are_up_to_date() -> None:
    for version in ("0.1", "0.2"):
        committed = (ROOT / "docs" / "schema" / f"robot-description-{version}.json").read_text()
        assert committed == json_schema_text(version), "run: python tools/make_robot_schema.py"


def test_the_0_2_schema_accepts_the_test_robot() -> None:
    schema = json.loads(json_schema_text("0.2"))
    shapes = schema["$defs"]["Link"]["properties"]["visuals"]["items"]["discriminator"]
    assert {"capsule", "part"} <= set(shapes["mapping"])
    assert schema["properties"]["schema"]["enum"] == [
        "robot-description/0.1",
        "robot-description/0.2",
    ]


# --------------------------------------------------------------------------
# The frontend's fixture (frontend/tests/unit/model02.test.ts): the served model,
# the backend's FK at one pose and capsule samples, so the viewer draws what the
# backend computes. Regenerate: .venv/bin/python backend/tests/test_model_v02.py
FRONTEND_FIXTURE = ROOT / "frontend" / "tests" / "fixtures" / "v02" / "gripper_arm.json"
FIXTURE_Q = [0.4, -0.6, 0.015]


def frontend_fixture() -> str:
    from robotic_simulator.collision.shapes import Capsule, sample_shape
    from robotic_simulator.kinematics import forward_kinematics

    model = load_robot(GRIPPER)
    fk = forward_kinematics(model, FIXTURE_Q)
    samples = sample_shape(Capsule(0.03, 0.1))
    data = {
        "model": model.to_json(),
        "q": FIXTURE_Q,
        "links": {name: [round(v, 12) for v in t.flatten()] for name, t in fk.links.items()},
        "capsule_samples": {
            "r": 0.03,
            "hy": 0.1,
            "count": len(samples),
            "first": samples[:3].flatten().tolist(),
            "last": samples[-3:].flatten().tolist(),
        },
    }
    return json.dumps(data, indent=1) + "\n"


def test_the_frontend_fixture_is_up_to_date() -> None:
    assert FRONTEND_FIXTURE.read_text("utf-8") == frontend_fixture(), (
        "run: .venv/bin/python backend/tests/test_model_v02.py"
    )


if __name__ == "__main__":
    FRONTEND_FIXTURE.parent.mkdir(parents=True, exist_ok=True)
    FRONTEND_FIXTURE.write_text(frontend_fixture(), encoding="utf-8")
    print(f"wrote {FRONTEND_FIXTURE}")
