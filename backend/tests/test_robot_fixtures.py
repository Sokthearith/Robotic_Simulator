"""The frontend viewer tests use the served JSON of the robots; keep it current."""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
_spec = importlib.util.spec_from_file_location(
    "make_robot_fixtures", ROOT / "tools" / "make_robot_fixtures.py"
)
assert _spec and _spec.loader
tool = importlib.util.module_from_spec(_spec)
sys.modules["make_robot_fixtures"] = tool
_spec.loader.exec_module(tool)

FIXTURES = sorted(tool.OUT_DIR.glob("*.json"))


def test_the_v4_robots_have_fixtures() -> None:
    assert {"articulated", "scara", "two_link_arm"} <= {f.stem for f in FIXTURES}


@pytest.mark.parametrize("fixture", FIXTURES, ids=lambda f: f.stem)
def test_committed_robot_fixture_is_up_to_date(fixture: Path) -> None:
    assert fixture.read_text(encoding="utf-8") == tool.fixture_text(fixture.stem), (
        "run: python tools/make_robot_fixtures.py"
    )
