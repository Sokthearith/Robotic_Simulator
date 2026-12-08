"""The robot builder's drafts (Phase 7, ADR-0023, P7-T12): ``model/builder``.

- Each of v7.4's eight templates puts the tool point where v7.4 did at home
  (to 1e-6 m), and its home pose is collision-free; a folded arm collides.
- Modules insert joint groups; a gripper adds mimic fingers; wall and
  ceiling mounts and a riser place the base; generating twice changes nothing
  and keeps shapes the user drew.
- Design warnings: below the floor, and no length after the last joint.
- A v7.4 ``.dclab-robot.json`` file imports row for row, saying what didn't
  carry over.
"""

from __future__ import annotations

import copy
import json
import math
from pathlib import Path
from typing import Any

import numpy as np
import pytest
import yaml

from robotic_simulator.collision.checker import check, collision_parts
from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.model.builder import (
    BuilderError,
    arm_joints,
    catalog_json,
    from_rows,
    generate,
    generated_names,
    template_draft,
)
from robotic_simulator.model.builder import catalog as cat
from robotic_simulator.model.builder.v74 import V74ImportError, import_v74, robot_name
from robotic_simulator.model.loader import load_robot_text
from robotic_simulator.model.robot import RobotModel

DATA = Path(__file__).parent / "data" / "v74"
DEG = math.pi / 180

# The tool point at home (all joints 0), mm: legacy/v7.4 kinematics.js PRESETS,
# forwardKinematics(model, zeros).tcpPosition.
V74_TCP = {
    "articulated6": [420, 0, 400],
    "scara": [400, 0, 150],
    "custom": [430, 0, 90],
    "cartesian": [150, 150, 100],
    "cylindrical": [150, 0, 120],
    "polar": [330, 0, 250],
    "desktop": [190, 0, 160],
    "pantilt": [60, 0, 120],
}


def model_of(draft: dict[str, Any]) -> RobotModel:
    return load_robot_text(yaml.safe_dump(draft, sort_keys=False))


def tcp(model: RobotModel, q: list[float] | tuple[float, ...]) -> np.ndarray:
    return forward_kinematics(model, q).end_effectors["tcp"][:3, 3]


def row(label: str, kind: cat.JointType, *, d: float = 0, a: float = 0) -> cat.Row:
    return cat.Row(label, kind, theta=0, d=d, a=a, alpha=0)


def custom(rows: list[cat.Row], tool: cat.Tool | None = None, **kw: Any) -> dict[str, Any]:
    return from_rows(
        name="test_arm",
        title="Test arm",
        rows=[(r, None) for r in rows],
        tool=tool or cat.Tool("flange", 0),
        **kw,
    )


def test_the_catalog_has_the_eight_templates_and_no_paint() -> None:
    data = catalog_json()
    assert [t["id"] for t in data["templates"]] == list(V74_TCP)
    assert {m["id"] for m in data["modules"]} >= {"revolute", "prismatic", "fixed", "wrist3"}
    assert data["paint_schemes"] == [] and data["finishes"] == [] and data["colours"] == {}
    assert data["limits"] == {"moving_joints": 8, "parts": 12}


@pytest.mark.parametrize("template", list(V74_TCP))
def test_each_template_puts_the_tool_point_where_v74_did(template: str) -> None:
    model = model_of(template_draft(template))
    assert model.warnings == ()
    zeros = [0.0] * len(model.joint_order)
    assert tcp(model, zeros) == pytest.approx(np.array(V74_TCP[template]) / 1000, abs=1e-6)


@pytest.mark.parametrize("template", list(V74_TCP))
def test_each_template_is_collision_free_at_home_with_shapes_on_every_link(template: str) -> None:
    model = model_of(template_draft(template))
    assert {p.link for p in collision_parts(model)} == {link.name for link in model.links}
    report = check(model, forward_kinematics(model, model.home))
    assert report.ok, report.pairs


def test_a_folded_arm_collides_with_itself() -> None:
    model = model_of(template_draft("articulated6"))
    q = list(model.home)
    q[model.joint_order.index("elbow_pitch")] = -100 * DEG
    report = check(model, forward_kinematics(model, q))
    assert not report.ok
    assert any("floor" not in (p.a, p.b) for p in report.pairs), report.pairs


def test_the_parts_are_simple_primitives_drawn_only() -> None:
    draft = template_draft("articulated6")
    for link in draft["links"]:
        for shape in link.get("visuals", []):
            assert shape["shape"] == "part" and shape.get("collide", False) is False
        assert {s["shape"] for s in link.get("collisions", [])} <= {
            "capsule",
            "cylinder",
            "box",
            "sphere",
        }


def test_generating_again_changes_nothing_and_keeps_shapes_of_your_own() -> None:
    draft = template_draft("scara")
    again, _ = generate(copy.deepcopy(draft))
    assert again == draft
    mine = copy.deepcopy(draft)
    mine["links"][1].setdefault("visuals", []).append(
        {"name": "my cover", "shape": "box", "size": [0.1, 0.1, 0.1]}
    )
    out, _ = generate(mine)
    assert {"name": "my cover", "shape": "box", "size": [0.1, 0.1, 0.1]} in out["links"][1][
        "visuals"
    ]


def test_a_draft_without_a_builder_block_or_rows_is_refused() -> None:
    draft = template_draft("custom")
    with pytest.raises(BuilderError, match="builder block"):
        generate({k: v for k, v in draft.items() if k != "builder"})
    no_rows = copy.deepcopy(draft)
    no_rows["joints"][0].pop("dh")
    with pytest.raises(BuilderError):
        generate(no_rows)


def test_a_module_inserted_in_the_list_relinks_the_chain() -> None:
    draft = template_draft("custom")
    wrist = next(m for m in catalog_json()["modules"] if m["id"] == "wrist2")
    joints = draft["joints"]
    arm = arm_joints(draft)
    draft["joints"] = [arm[0], *copy.deepcopy(wrist["joints"]), *arm[1:], *joints[len(arm) :]]
    out, _ = generate(draft)
    model = model_of(out)
    names = [j["name"] for j in arm_joints(out)]
    assert names[1:3] == [j["name"] for j in wrist["joints"]]
    chain = [(j.parent, j.child) for j in model.joints if j.name in names]
    assert chain[0][0] == "base"
    assert all(chain[i][1] == chain[i + 1][0] for i in range(len(chain) - 1))
    assert check(model, forward_kinematics(model, model.home)).ok


def test_a_gripper_adds_a_finger_that_moves_and_one_that_mimics_it() -> None:
    draft = custom([row("Turn", "revolute", a=200)], cat.Tool("gripper2", 120, grip=0.5))
    model = model_of(draft)
    _links, joints = generated_names(draft)
    assert {"tool_flange", "finger_1_joint", "finger_2_joint"} <= joints
    leader, follower = model.joint("finger_1_joint"), model.joint("finger_2_joint")
    assert leader.mimic is None and follower.mimic is not None
    assert follower.mimic.joint == "finger_1_joint"
    assert model.joint_order == ("turn", "finger_1_joint")
    assert model.home[1] == pytest.approx(0.025 * 0.5 * 2 / 2)  # half the 50 mm stroke, half open
    assert tcp(model, model.home) == pytest.approx([0.2, 0, 0.12], abs=1e-9)
    flange = custom([row("Turn", "revolute", a=200)], cat.Tool("flange", 0))
    assert model_of(flange).joint_order == ("turn",)


@pytest.mark.parametrize(
    ("mount", "height", "expect"),
    [
        ("wall", 600, None),
        ("ceiling", 900, None),
    ],
)
def test_wall_and_ceiling_mounts_turn_and_raise_the_base(
    mount: str, height: float, expect: Any
) -> None:
    draft = custom([row("Turn", "revolute", d=100, a=200)], mount=mount, height=height)
    model = model_of(draft)
    assert model.mount.type == mount
    assert model.mount.height == pytest.approx(height / 1000)
    floor = model_of(custom([row("Turn", "revolute", d=100, a=200)]))
    p = tcp(model, model.home)
    p0 = tcp(floor, floor.home)
    if mount == "ceiling":  # Rx(180) at 900 mm: y and z flip
        assert p == pytest.approx([p0[0], -p0[1], 0.9 - p0[2]], abs=1e-9)
    else:  # Ry(90) at 600 mm: x <- z, z <- -x
        assert p == pytest.approx([p0[2], p0[1], 0.6 - p0[0]], abs=1e-9)
    assert check(model, forward_kinematics(model, model.home)).ok


def test_a_riser_lifts_the_arm() -> None:
    low = model_of(custom([row("Turn", "revolute", d=100, a=200)]))
    high = model_of(custom([row("Turn", "revolute", d=100, a=200)], base="riser", height=300))
    assert tcp(high, high.home)[2] - tcp(low, low.home)[2] == pytest.approx(0.3)
    assert check(high, forward_kinematics(high, high.home)).ok


def test_warns_when_the_tool_point_reaches_below_the_floor() -> None:
    _draft, notes = generate(template_draft("articulated6"))
    assert [n.path for n in notes] == ["mount"]
    assert "below the floor" in notes[0].message
    _wall, wall_notes = generate(template_draft("custom"))
    assert not [n for n in wall_notes if n.path == "mount"]


def test_warns_when_nothing_follows_the_last_joint() -> None:
    rows = [row("Lift", "revolute", d=150, a=200), row("Spin", "revolute")]
    _draft, notes = generate(custom(rows))
    assert any("J2 has no length after it" in n.message for n in notes), notes
    _with_tool, tool_notes = generate(custom(rows, cat.Tool("pen", 120)))
    assert not any("no length" in n.message for n in tool_notes)


# ---- v7.4 files ---------------------------------------------------------------------
@pytest.mark.parametrize("kind", ["articulated6", "scara"])
def test_a_v74_file_imports_row_for_row_with_the_same_tool_point(kind: str) -> None:
    data = json.loads((DATA / f"{kind}.dclab-robot.json").read_text("utf-8"))
    draft, notes = import_v74(data)
    model = model_of(draft)
    moving = [j for j in data["joints"] if j["type"] != "F"]
    assert len(model.joint_order) - len(
        [j for j in model.joints if j.name.startswith("finger_") and j.mimic is None]
    ) == len(moving)
    for row, joint in zip(data["joints"], arm_joints(draft), strict=True):
        got = model.joint(joint["name"])
        assert got.dh is not None
        assert (got.dh.theta, got.dh.d, got.dh.a, got.dh.alpha) == pytest.approx(
            (row["theta"] * DEG, row["d"] / 1000, row["a"] / 1000, row["alpha"] * DEG)
        )
    zeros = [0.0] * len(model.joint_order)
    assert tcp(model, zeros) == pytest.approx(np.array(V74_TCP[kind]) / 1000, abs=1e-6)
    assert draft["builder"]["template"] == kind
    assert any("Paint" in n for n in notes)


def test_a_v74_file_says_what_did_not_carry_over() -> None:
    data = json.loads((DATA / "custom_wall.dclab-robot.json").read_text("utf-8"))
    draft, notes = import_v74(data)
    text = " ".join(notes)
    assert (
        "laser" in text and "Lead-screw" in text and "Joint 2 (Slide)" in text and "Paint" in text
    )
    assert draft["name"] == "wall_arm_2"
    assert draft["mount"] == {"type": "wall", "height": "650mm"}
    assert draft["builder"]["styles"]["linear"] == "telescopic"
    assert [j["type"] for j in arm_joints(draft)] == ["revolute", "prismatic", "continuous"]
    model = model_of(draft)
    assert check(model, forward_kinematics(model, model.home)).ok


@pytest.mark.parametrize(
    ("data", "match"),
    [
        ([], "JSON object"),
        ({"joints": []}, "no joints"),
        ({"joints": [{"type": "X"}]}, "unknown type"),
        ({"joints": [{"type": "R", "theta": "a"}]}, "theta must be a number"),
        ({"joints": [{"type": "R", "min": 10, "max": 0}]}, "smaller than max"),
        ({"joints": [{"type": "R", "min": -1, "max": 1}] * 13}, "at most 12"),
    ],
)
def test_a_file_that_is_not_a_v74_model_is_refused(data: Any, match: str) -> None:
    with pytest.raises(V74ImportError, match=match):
        import_v74(data)


def test_robot_names_from_v74_names() -> None:
    assert robot_name("6-DOF arm") == "robot_6_dof_arm"
    assert robot_name("") == "my_robot"
    assert robot_name("Wall arm 2") == "wall_arm_2"
