"""Write ``docs/schema/hardware-profile-0.1.json`` and ``-0.2.json`` from the pydantic models.

Run from the repository root::

    .venv/bin/python -m robotic_simulator.hardware.profiles

``backend/tests/test_profiles.py`` (0.1) and ``test_p7_stubs.py`` (0.2) fail if
a committed file is stale.
"""

from pathlib import Path

from robotic_simulator.hardware.profiles.schema import SCHEMA_FILES, json_schema_text

for version, name in SCHEMA_FILES.items():
    out = Path.cwd() / "docs" / "schema" / name
    out.write_text(json_schema_text(version), encoding="utf-8")  # type: ignore[arg-type]
    print(f"wrote {out}")
