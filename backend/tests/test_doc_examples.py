"""Every YAML robot example in the docs loads with the real loader.

Complete examples (docs/ROBOT_DESCRIPTION.md §9, docs/GETTING_STARTED.md) are
loaded as they are. The fragments in ROBOT_DESCRIPTION.md §3–§8a (one link,
one joint, the ik block, ...) are spliced into the §9 example, in the place
they describe, and that robot is loaded. The §2 overview is a template with
<placeholders>; it is only checked to name every top-level key the loader
knows.

A new ```yaml block in these docs fails ``test_every_yaml_block_is_covered``
until it gets a check here.
"""

from __future__ import annotations

import copy
import re
from collections.abc import Callable
from pathlib import Path
from typing import Any

import pytest
import yaml

from robotic_simulator.model import RobotModel, load_robot_text

DOCS = Path(__file__).resolve().parents[2] / "docs"
FENCE = re.compile(r"^```yaml\n(.*?)^```", re.M | re.S)
HEADING = re.compile(r"^#{2,3} (.+)$", re.M)


def yaml_blocks(doc: str) -> list[tuple[str, str]]:
    """``(heading, yaml text)`` for every ```yaml block, in order."""
    text = (DOCS / doc).read_text(encoding="utf-8")
    out = []
    for m in FENCE.finditer(text):
        headings = HEADING.findall(text, 0, m.start())
        out.append((headings[-1].strip() if headings else "", m.group(1)))
    return out


def block(doc: str, heading_start: str) -> str:
    found = [y for h, y in yaml_blocks(doc) if h.startswith(heading_start)]
    assert len(found) == 1, f"{doc}: expected one yaml block under '{heading_start}…'"
    return found[0]


def load(data: dict[str, Any], name: str) -> RobotModel:
    return load_robot_text(yaml.safe_dump(data, sort_keys=False), filename=f"robots/{name}.yaml")


# ---- complete robots -----------------------------------------------------

MINI_SCARA = ("ROBOT_DESCRIPTION.md", "9. Complete example")
FIRST_ARM = ("GETTING_STARTED.md", "Make your own robot")


def base_robot() -> dict[str, Any]:
    return yaml.safe_load(block(*MINI_SCARA))


@pytest.mark.parametrize(("doc", "heading"), [MINI_SCARA, FIRST_ARM])
def test_complete_examples_load(doc: str, heading: str) -> None:
    text = block(doc, heading)
    name = yaml.safe_load(text)["name"]
    model = load_robot_text(text, filename=f"robots/{name}.yaml", expected_name=name)
    assert model.joint_order
    assert model.end_effectors


def test_mini_scara_is_what_the_doc_says() -> None:
    model = load_robot_text(block(*MINI_SCARA), filename="robots/mini_scara.yaml")
    assert model.joint_order == ("q1", "q2", "q3")
    assert model.home == pytest.approx((0.0, 0.0, 0.15))


def test_first_arm_is_what_the_doc_says() -> None:
    model = load_robot_text(block(*FIRST_ARM), filename="robots/my_first_arm.yaml")
    assert model.joint_order == ("shoulder", "elbow")
    assert [e.name for e in model.end_effectors] == ["hand"]


# ---- fragments, spliced into the §9 robot ----------------------------------


def splice_link(robot: dict, frag: Any) -> None:
    [link] = frag
    robot["links"] = [link if lk["name"] == link["name"] else lk for lk in robot["links"]]


def splice_joint(robot: dict, frag: Any) -> None:
    [joint] = frag
    old = robot["joints"][0]
    assert (old["parent"], old["child"]) == (joint["parent"], joint["child"])
    robot["joints"][0] = joint
    robot["home"].pop(old["name"])


def splice_end_effectors(robot: dict, frag: Any) -> None:
    robot["end_effectors"] = frag["end_effectors"]


def splice_hardware(robot: dict, frag: Any) -> None:
    robot["joints"][0]["hardware"] = frag["hardware"]


def splice_top_level(robot: dict, frag: Any) -> None:
    robot.update(frag)


def splice_mounted_link(robot: dict, frag: Any) -> None:
    """A whole new link, fixed to the quill."""
    [link] = frag
    robot["links"].append(link)
    robot["joints"].append(
        {"name": "mount", "type": "fixed", "parent": "quill", "child": link["name"]}
    )


def v02(splice: Callable[[dict, Any], None]) -> Callable[[dict, Any], None]:
    """A robot-description/0.2 fragment (§14): the file says 0.2."""

    def spliced(robot: dict, frag: Any) -> None:
        robot["schema"] = "robot-description/0.2"
        splice(robot, frag)

    return spliced


def splice_new_joints(robot: dict, frag: Any) -> None:
    """New joints and their (empty) child links."""
    for joint in frag:
        robot["links"].append({"name": joint["child"]})
        robot["joints"].append(joint)


def splice_visual(robot: dict, frag: Any) -> None:
    robot["links"][1].setdefault("visuals", []).extend(frag)


FRAGMENTS: dict[str, Callable[[dict, Any], None]] = {
    "3. Links": splice_link,
    "4. Joints": splice_joint,
    "5. End effectors": splice_end_effectors,
    "6. IK block": splice_top_level,
    "7. Hardware mapping": splice_hardware,
    "8. Collision block": splice_top_level,
    "8a. Display block": splice_top_level,
    "Shapes": splice_mounted_link,  # a GLB mesh visual (P6-T2)
    "4a. Joints from a D-H row": splice_joint,  # (P6-T2)
    "14a. Mount": v02(splice_top_level),  # (Phase 7)
    "14b. Mimic joints": v02(splice_new_joints),
    "14d. Part": v02(splice_visual),
    "14e. Tool": v02(splice_end_effectors),
    "14f. Builder": v02(splice_top_level),
}


@pytest.mark.parametrize("heading", list(FRAGMENTS))
def test_fragment_loads_in_the_complete_example(heading: str) -> None:
    frag = yaml.safe_load(block("ROBOT_DESCRIPTION.md", heading))
    robot = base_robot()
    FRAGMENTS[heading](robot, copy.deepcopy(frag))
    load(robot, robot["name"])


def test_the_overview_names_every_top_level_key() -> None:
    template = block("ROBOT_DESCRIPTION.md", "2. Top-level structure")
    keys = set(re.findall(r"^([a-z_]+):", template, re.M))
    full = base_robot()
    for heading in ("6. IK block", "8. Collision block", "8a. Display block"):
        full.update(yaml.safe_load(block("ROBOT_DESCRIPTION.md", heading)))
    assert set(full) <= keys


def test_every_yaml_block_is_covered() -> None:
    covered = {
        ("ROBOT_DESCRIPTION.md", "2. Top-level structure"),
        MINI_SCARA,
        FIRST_ARM,
        *(("ROBOT_DESCRIPTION.md", h) for h in FRAGMENTS),
    }
    for doc in ("ROBOT_DESCRIPTION.md", "GETTING_STARTED.md"):
        for heading, _ in yaml_blocks(doc):
            assert any(d == doc and heading.startswith(h) for d, h in covered), (
                f"{doc}: the yaml block under '{heading}' has no check in this file"
            )
