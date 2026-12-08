"""URDF import and export in the robot editor (📋 P6-T6 routes, on P6-T3 and P6-T4).

- ``POST /api/editor/urdf/import``: body ``{"urdf": "<robot …>…</robot>"}`` →
  ``UrdfImportResult`` (the robot as a draft, and a warning for each element
  that didn't carry over; ROBOT_DESCRIPTION.md §12).
- ``GET /api/editor/robots/{name}.urdf``: the robot as URDF text
  (``application/xml``), built-in or user.

Every route answers 501 until P6-T6.
"""

from __future__ import annotations

from fastapi import APIRouter

from robotic_simulator.api.editor._stub import not_built

router = APIRouter(prefix="/api/editor", tags=["editor"])
TASK = "P6-T6 (the editor backend, on P6-T3 and P6-T4)"


@router.post("/urdf/import")
def import_urdf() -> None:
    not_built("URDF import", TASK)


@router.get("/robots/{name}.urdf")
def export_urdf(name: str) -> None:
    not_built("URDF export", TASK)
