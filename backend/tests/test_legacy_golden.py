"""The package's legacy engines must reproduce the v4 prototype exactly.

Baselines come from ``tools/make_v4_baselines.py``, which runs the frozen
``legacy/v4`` file. If a value here changes, the pull request must say why
(docs/DEVELOPMENT.md: "the v4 baselines are sacred").
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import pytest

from robotic_simulator.kinematics.legacy_articulated import LegacyArticulatedEngine
from robotic_simulator.kinematics.legacy_geometry import ROBOT_GEOMETRY
from robotic_simulator.kinematics.legacy_scara import LegacyScaraEngine
from robotic_simulator.math3d import Vec3

GOLDEN = json.loads(
    (Path(__file__).parent / "golden" / "v4_fk_ik.json").read_text(encoding="utf-8")
)
ENGINES: dict[str, Any] = {"articulated": LegacyArticulatedEngine, "scara": LegacyScaraEngine}


def _ik_cases():
    for robot, data in GOLDEN["robots"].items():
        for name in data["ik"]:
            yield pytest.param(robot, name, id=f"{robot}-{name}")


def test_geometry_matches_v4() -> None:
    assert ROBOT_GEOMETRY == GOLDEN["geometry"]


@pytest.mark.parametrize("robot", list(GOLDEN["robots"]))
def test_fk_matches_v4(robot: str) -> None:
    engine = ENGINES[robot](ROBOT_GEOMETRY[robot])
    cases = GOLDEN["robots"][robot]["fk"]
    assert len(cases) > 200
    for i, case in enumerate(cases):
        result = engine.set_joints_ui(case["q_ui"])
        assert engine.q == case["q"], f"case {i}: joint vector differs"
        assert result == case["result"], f"case {i}: result differs"


@pytest.mark.parametrize(("robot", "sequence"), list(_ik_cases()))
def test_ik_matches_v4(robot: str, sequence: str) -> None:
    engine = ENGINES[robot](ROBOT_GEOMETRY[robot])
    steps = GOLDEN["robots"][robot]["ik"][sequence]
    for i, step in enumerate(steps):
        result = engine.solve_ik(Vec3(*step["target"]))
        assert engine.q == step["q"], f"step {i}: joint vector differs"
        assert result == step["result"], f"step {i}: result differs"
