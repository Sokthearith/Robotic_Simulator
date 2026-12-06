"""Write the served JSON of every robot in robots/ for the frontend unit tests.

The viewer tests (frontend/tests/unit/buildRobot.test.ts) build robots from
these files, exactly as the browser does from ``GET /api/robots/{name}``.
``backend/tests/test_robot_fixtures.py`` fails if a committed file is stale.

Run from the repository root:

    python tools/make_robot_fixtures.py
"""

from __future__ import annotations

import json
from pathlib import Path

from robotic_simulator.model import RobotCatalog

ROOT = Path(__file__).resolve().parent.parent
OUT_DIR = ROOT / "frontend" / "tests" / "fixtures" / "robots"


def fixture_text(name: str) -> str:
    model = RobotCatalog(ROOT / "robots").load(name)
    return json.dumps(model.to_json(), indent=1) + "\n"


def robot_names() -> list[str]:
    return RobotCatalog(ROOT / "robots").names()


if __name__ == "__main__":
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    for name in robot_names():
        out = OUT_DIR / f"{name}.json"
        out.write_text(fixture_text(name), encoding="utf-8")
        print(f"wrote {out}")
