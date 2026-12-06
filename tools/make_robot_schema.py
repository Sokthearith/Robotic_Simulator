"""Write the JSON Schema for robot files, generated from the pydantic models.

Editors use it for autocompletion and inline checks of ``robots/*.yaml``.
``backend/tests/test_model_loader.py`` fails if the committed file is stale.

Run from the repository root:

    python tools/make_robot_schema.py
"""

from __future__ import annotations

from pathlib import Path

from robotic_simulator.model.schema import json_schema_text

OUT = Path(__file__).resolve().parent.parent / "docs" / "schema" / "robot-description-0.1.json"

if __name__ == "__main__":
    OUT.write_text(json_schema_text(), encoding="utf-8")
    print(f"wrote {OUT}")
