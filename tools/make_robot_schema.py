"""Write the JSON Schemas for robot files, generated from the pydantic models.

Editors use them for autocompletion and inline checks of ``robots/*.yaml``:
``robot-description-0.1.json`` and ``robot-description-0.2.json`` (Phase 7,
ADR-0024). ``backend/tests/test_model_loader.py`` and
``backend/tests/test_model_v02.py`` fail if a committed file is stale.

Run from the repository root:

    python tools/make_robot_schema.py
"""

from __future__ import annotations

from pathlib import Path

from robotic_simulator.model.schema import json_schema_text

SCHEMA_DIR = Path(__file__).resolve().parent.parent / "docs" / "schema"
OUT = SCHEMA_DIR / "robot-description-0.1.json"
OUT_V2 = SCHEMA_DIR / "robot-description-0.2.json"

if __name__ == "__main__":
    for version, out in (("0.1", OUT), ("0.2", OUT_V2)):
        out.write_text(json_schema_text(version), encoding="utf-8")
        print(f"wrote {out}")
