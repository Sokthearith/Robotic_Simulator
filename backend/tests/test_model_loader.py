"""Robot file loading: valid files load, and every kind of mistake gets a clear message.

The messages are part of the product (docs/ROBOT_DESCRIPTION.md §11): they
name the file and line, say what is wrong and, where possible, suggest a fix.
"""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from robotic_simulator.model import RobotCatalog, RobotDescriptionError, load_robot_text
from robotic_simulator.model.schema import json_schema_text
from robotic_simulator.model.units import Kind, parse_quantity

ROOT = Path(__file__).resolve().parents[2]

# Line numbers matter in these tests: keep the layout of this text stable.
MINI = """\
schema: robot-description/0.1
name: mini
base_link: base
materials:
  arm: {color: "#06b6d4"}
links:
  - name: base
    visuals:
      - {shape: cylinder, radius: 0.1, length: 0.4, origin: {xyz: [0, 0, 0.2]}}
  - name: link1
    visuals:
      - {shape: hull, r1: 0.07, r2: 0.06, length: 0.35, thickness: 0.08, material: arm}
  - name: quill
joints:
  - name: q1
    type: revolute
    parent: base
    child: link1
    origin: {xyz: [0, 0, "400mm"]}
    limits: {lower: "-135deg", upper: "135deg"}
  - name: q2
    type: prismatic
    parent: link1
    child: quill
    axis: [0, 0, -2]
    limits: {lower: "0mm", upper: "300mm", velocity: "100mm/s"}
end_effectors:
  - {name: tool, parent: quill, origin: {xyz: [0, 0, -0.1]}}
home: {q2: "150mm"}
"""


def load(text: str = MINI, **kwargs: str) -> object:
    return load_robot_text(text, filename="robots/mini.yaml", expected_name="mini", **kwargs)


def problems(text: str) -> list[str]:
    with pytest.raises(RobotDescriptionError) as info:
        load(text)
    return [str(p) for p in info.value.problems]


def edit(old: str, new: str, text: str = MINI) -> str:
    assert text.count(old) == 1, old
    return text.replace(old, new)


# ----- valid files -----------------------------------------------------------
def test_mini_loads_with_si_units_and_defaults() -> None:
    model = load()
    assert model.joint_order == ("q1", "q2")
    q1, q2 = model.joints
    assert q1.origin.xyz == (0.0, 0.0, 0.4)
    assert q1.limits.lower == pytest.approx(-math.radians(135))
    assert q1.axis == (0.0, 0.0, 1.0)  # default
    assert q2.axis == (0.0, 0.0, -1.0)  # normalised
    assert q2.limits.velocity == pytest.approx(0.1)
    assert q1.label == "q1"  # default label is the name
    # q1 has no home value: 0 is within its limits. q2 is given in mm.
    assert model.home == (0.0, pytest.approx(0.15))
    assert model.title == "Mini"
    cyl = model.links[0].visuals[0]
    assert cyl.params["radius_top"] == cyl.params["radius_bottom"] == 0.1
    assert model.collision.ignore_adjacent is True


def test_home_defaults_to_nearest_limit_when_zero_is_outside() -> None:
    text = edit('limits: {lower: "0mm"', 'limits: {lower: "20mm"')
    text = edit('home: {q2: "150mm"}', "home: {}", text)
    assert load(text).home == (0.0, pytest.approx(0.02))


def sweep(spec: str) -> str:
    """MINI with a ``collision.sweep`` block (it starts on line 31)."""
    return edit('home: {q2: "150mm"}\n', f'home: {{q2: "150mm"}}\ncollision:\n  sweep: {spec}\n')


def test_sweep_values_steps_and_default() -> None:
    model = load(sweep('{q1: ["-90deg", 0, "0.5rad"], q2: {steps: 4}}'))
    q1, q2 = model.collision.sweep
    assert q1 == pytest.approx((-math.pi / 2, 0.0, 0.5))
    assert q2 == pytest.approx((0.0, 0.1, 0.2, 0.3))
    # Not listed: 5 steps from lower to upper.
    q1, q2 = load().collision.sweep
    assert q1 == pytest.approx([math.radians(a) for a in (-135, -67.5, 0, 67.5, 135)])
    assert q2 == pytest.approx((0.0, 0.075, 0.15, 0.225, 0.3))
    assert load().to_json()["collision"]["sweep"] == load().collision.sweep


def test_sweep_of_a_continuous_joint_covers_one_turn_without_repeating() -> None:
    text = edit('    limits: {lower: "-135deg", upper: "135deg"}\n', "")
    text = edit("type: revolute", "type: continuous", text)
    q1, _ = load(text).collision.sweep
    assert q1 == pytest.approx([f * math.pi for f in (-1, -0.6, -0.2, 0.2, 0.6)])


def test_json_matches_the_spec_shape() -> None:
    data = load().to_json()
    assert data["schema"] == "robot-description/0.1"
    assert data["joint_order"] == ["q1", "q2"]
    assert data["home"] == (0.0, pytest.approx(0.15))
    assert "source" not in data


@pytest.mark.parametrize("name", ["articulated", "scara", "two_link_arm"])
def test_shipped_robots_load(name: str) -> None:
    model = RobotCatalog(ROOT / "robots").load(name)
    assert model.name == name
    assert len(model.end_effectors) >= 1


def test_catalog_lists_robots_and_rejects_odd_names() -> None:
    catalog = RobotCatalog(ROOT / "robots")
    assert {"articulated", "scara", "two_link_arm"} <= set(catalog.names())
    assert catalog.path("../robots/scara") is None
    with pytest.raises(KeyError):
        catalog.load("nope")


def test_catalog_reports_bad_files_with_the_short_path(tmp_path: Path) -> None:
    (tmp_path / "mini.yaml").write_text(edit("child: quill", "child: quil"))
    (entry,) = RobotCatalog(tmp_path).entries()
    assert entry.model is None and entry.error is not None
    assert str(entry.error.problems[0]).startswith(f"{tmp_path.name}/mini.yaml:24:")


def test_committed_json_schema_is_up_to_date() -> None:
    committed = (ROOT / "docs" / "schema" / "robot-description-0.1.json").read_text()
    assert committed == json_schema_text(), "run: python tools/make_robot_schema.py"


# ----- unit strings ----------------------------------------------------------
@pytest.mark.parametrize(
    ("value", "kind", "expected"),
    [
        (0.5, Kind.LENGTH, 0.5),
        ("150mm", Kind.LENGTH, 0.15),
        ("30cm", Kind.LENGTH, 0.3),
        (" -1.5 m ", Kind.LENGTH, -1.5),
        ("90deg", Kind.ANGLE, math.pi / 2),
        ("1.2rad", Kind.ANGLE, 1.2),
        ("180deg/s", Kind.ANGULAR_VELOCITY, math.pi),
        ("720deg/s^2", Kind.ANGULAR_ACCELERATION, 4 * math.pi),
        ("100mm/s", Kind.LINEAR_VELOCITY, 0.1),
        ("1e-3m", Kind.LENGTH, 0.001),
        ("2", Kind.LENGTH, 2.0),
    ],
)
def test_units_convert_to_si(value: object, kind: Kind, expected: float) -> None:
    assert parse_quantity(value, kind) == pytest.approx(expected)


@pytest.mark.parametrize(
    ("value", "kind", "message"),
    [
        ("150mm", Kind.ANGLE, "'150mm' is a length, but an angle is needed"),
        ("90 degrees", Kind.ANGLE, "is not an angle; write it like"),
        (True, Kind.LENGTH, "expected a length"),
        ([1], Kind.LENGTH, "expected a length"),
        (float("nan"), Kind.LENGTH, "not a finite number"),
    ],
)
def test_bad_units_are_explained(value: object, kind: Kind, message: str) -> None:
    with pytest.raises(ValueError, match=message):
        parse_quantity(value, kind)


# ----- invalid files: one message each, with file:line -----------------------
CASES = {
    "yaml syntax": (
        edit("  - name: q2\n", "  - name: q2\n   bad: [\n"),
        "robots/mini.yaml:22: YAML syntax error",
    ),
    "duplicate key": (
        edit("    type: revolute\n", "    type: revolute\n    type: fixed\n"),
        "robots/mini.yaml:17: duplicate key 'type'",
    ),
    "wrong schema": (
        edit("robot-description/0.1", "robot-description/9"),
        "robots/mini.yaml:1: schema: 'robot-description/9' is not allowed here;"
        " use one of: robot-description/0.1, robot-description/0.2",
    ),
    "unknown field": (
        edit("radius: 0.1, length", "radus: 0.1, length"),
        "robots/mini.yaml:9: link 'base', visual #1: unknown field 'radus'"
        " (did you mean 'radius'?)",
    ),
    "unknown shape": (
        edit("shape: hull", "shape: hul"),
        "robots/mini.yaml:12: link 'link1', visual #1: unknown shape 'hul';"
        " use one of: box, cylinder, sphere, hull, mesh, capsule, part (did you mean 'hull'?)",
    ),
    "missing field": (
        edit(", thickness: 0.08", ""),
        "robots/mini.yaml:12: link 'link1', visual #1: missing required field 'thickness'",
    ),
    "bad name": (
        edit("  - name: link1", "  - name: Link 1"),
        "robots/mini.yaml:10: link 'Link 1': 'Link 1' is not a valid name:"
        " use snake_case, like 'upper_arm'",
    ),
    "unknown joint type": (
        edit("type: revolute", "type: revolut"),
        "robots/mini.yaml:16: joint 'q1': type: 'revolut' is not allowed here; use one of:"
        " revolute, continuous, prismatic, fixed (did you mean 'revolute'?)",
    ),
    "too few values": (
        edit('xyz: [0, 0, "400mm"]', "xyz: [0, 0]"),
        "robots/mini.yaml:19: joint 'q1': origin.xyz: too few values: item 3 is missing",
    ),
    "unit in the wrong place": (
        edit('xyz: [0, 0, "400mm"]', 'xyz: [0, 0, "40deg"]'),
        "robots/mini.yaml:19: joint 'q1': origin.xyz[2]: '40deg' is an angle,"
        " but a length is needed here",
    ),
    "name does not match the file": (
        edit("name: mini", "name: mini2"),
        "robots/mini.yaml:2: name 'mini2' must match the file name 'mini.yaml'",
    ),
    "unknown link": (
        edit("child: quill", "child: quil"),
        "robots/mini.yaml:24: joint 'q2': child 'quil' is not a link (did you mean 'quill'?)",
    ),
    "unknown material": (
        edit("material: arm", "material: armm"),
        "robots/mini.yaml:12: link 'link1', visual #1: material 'armm' is not defined"
        " under materials: (did you mean 'arm'?)",
    ),
    "lower above upper": (
        edit('upper: "135deg"', 'upper: "-150deg"'),
        "robots/mini.yaml:20: joint 'q1': limits.lower (-135deg) > limits.upper (-150deg)",
    ),
    "limits in the wrong unit": (
        edit('upper: "300mm"', 'upper: "300deg"'),
        "robots/mini.yaml:26: joint 'q2': limits.upper: '300deg' is an angle,"
        " but a length is needed here",
    ),
    "revolute without limits": (
        edit('    limits: {lower: "-135deg", upper: "135deg"}\n', ""),
        "robots/mini.yaml:15: joint 'q1': a revolute joint needs limits.lower and limits.upper",
    ),
    "continuous with limits": (
        edit("type: revolute", "type: continuous"),
        "robots/mini.yaml:20: joint 'q1': a continuous joint has no lower/upper limits",
    ),
    "zero axis": (
        edit("axis: [0, 0, -2]", "axis: [0, 0, 0]"),
        "robots/mini.yaml:25: joint 'q2': axis must not be [0, 0, 0]",
    ),
    "home outside limits": (
        edit('home: {q2: "150mm"}', 'home: {q2: "350mm"}'),
        "robots/mini.yaml:29: home value 350mm for 'q2' is outside its limits (0mm .. 300mm)",
    ),
    "home for an unknown joint": (
        edit('home: {q2: "150mm"}', "home: {q3: 0}"),
        "robots/mini.yaml:29: home: 'q3' is not a moving joint",
    ),
    "two parents": (
        edit(
            "end_effectors:",
            "  - {name: q3, type: fixed, parent: base, child: quill}\nend_effectors:",
        ),
        "robots/mini.yaml:27: joint 'q3': link 'quill' is already the child of another joint",
    ),
    "disconnected link": (
        edit("  - name: quill\n", "  - name: quill\n  - name: spare\n"),
        "robots/mini.yaml:14: link 'spare': not connected to base_link 'base'"
        " (no joint has it as child)",
    ),
    "cylinder with both radius styles": (
        edit("radius: 0.1, length", "radius: 0.1, radius_top: 0.1, length"),
        "robots/mini.yaml:9: link 'base', visual #1: give either radius,"
        " or radius_top and radius_bottom, not both",
    ),
    "hull too short": (
        edit("length: 0.35", "length: 0.005"),
        "robots/mini.yaml:12: link 'link1', visual #1: length (0.005) must be greater"
        " than |r1 - r2|",
    ),
    "mesh outside the robot's folder": (
        edit("{shape: cylinder, radius: 0.1, length: 0.4,", "{shape: mesh, uri: ../a.glb,"),
        "robots/mini.yaml:9: link 'base', visual #1: uri '../a.glb' must be a .glb file in the",
    ),
    "display unit for the wrong joint type": (
        edit("    axis: [0, 0, -2]\n", "    axis: [0, 0, -2]\n    display: {unit: deg}\n"),
        "robots/mini.yaml:26: joint 'q2': display.unit: a prismatic joint is shown in mm or m,"
        " not deg",
    ),
    "sweep for a fixed joint": (
        edit(
            "end_effectors:",
            "  - {name: q3, type: fixed, parent: quill, child: tip}\nend_effectors:",
        )
        .replace("  - name: quill\n", "  - name: quill\n  - name: tip\n")
        .replace('home: {q2: "150mm"}\n', 'home: {q2: "150mm"}\ncollision:\n  sweep: {q3: [0]}\n'),
        "robots/mini.yaml:33: collision.sweep: 'q3' is fixed, so it has no value",
    ),
    "sweep for an unknown joint": (
        sweep("{q3: [0]}"),
        "robots/mini.yaml:31: collision.sweep: 'q3' is not a moving joint",
    ),
    "sweep value outside the limits": (
        sweep('{q2: [0, "400mm"]}'),
        "robots/mini.yaml:31: collision.sweep.q2[1]: 400mm is outside the limits of 'q2'"
        " (0mm .. 300mm)",
    ),
    "sweep value with the wrong unit": (
        sweep('{q2: ["10deg"]}'),
        "robots/mini.yaml:31: collision.sweep.q2[0]: '10deg' is an angle, but a length is needed",
    ),
    "empty sweep list": (
        sweep("{q2: []}"),
        "robots/mini.yaml:31: collision.sweep: give 'q2' at least one value, or {steps: n}",
    ),
    "sweep with one step": (
        sweep("{q2: {steps: 1}}"),
        "robots/mini.yaml:31: collision.sweep.q2.steps: input should be greater than or equal to 2",
    ),
    "no end effector": (
        edit("  - {name: tool, parent: quill, origin: {xyz: [0, 0, -0.1]}}\n", "  []\n").replace(
            "end_effectors:\n  []", "end_effectors: []"
        ),
        "robots/mini.yaml:27: end_effectors: needs at least 1 item(s), has 0",
    ),
}


@pytest.mark.parametrize("case", list(CASES))
def test_invalid_file_message(case: str) -> None:
    text, expected = CASES[case]
    found = problems(text)
    assert any(p.startswith(expected) for p in found), "\n".join(found)


def test_all_problems_are_reported_together_in_line_order() -> None:
    text = edit("child: quill", "child: quil")
    text = edit('upper: "135deg"', 'upper: "-150deg"', text)
    text = edit('home: {q2: "150mm"}', 'home: {q2: "1deg"}', text)
    found = problems(text)
    assert len(found) == 3, found
    lines = [int(p.split(":")[1]) for p in found]
    assert lines == sorted(lines) == [20, 24, 29]


def test_not_a_mapping() -> None:
    assert problems("- just\n- a list\n") == [
        "robots/mini.yaml:1: a robot file must be a YAML mapping (schema:, name:, ...)"
    ]
