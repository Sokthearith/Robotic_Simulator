"""Write ``docs/schema/hardware-profile-0.1.json`` from the pydantic models.

Run from the repository root::

    .venv/bin/python -m robotic_simulator.hardware.profiles

``backend/tests/test_profiles.py`` fails if the committed file is stale.
"""

from pathlib import Path

from robotic_simulator.hardware.profiles.schema import SCHEMA_FILE, json_schema_text

out = Path.cwd() / "docs" / "schema" / SCHEMA_FILE
out.write_text(json_schema_text(), encoding="utf-8")
print(f"wrote {out}")
