"""*Try in the simulator* drafts (Phase 7, ADR-0023, P7-T12).

- ``PUT /api/editor/drafts/{name}`` ``{robot: <draft>}``: save the draft as
  ``<name>.draft`` in the user folder (a reserved suffix the robot list marks
  as a draft; never a built-in robot's name, never outside the folder), then
  ``{name: "<name>.draft"}``: the main app opens ``/?robot=<name>.draft``.

**Stub (P7-T1):** answers 501 until P7-T12 lands.
"""

from __future__ import annotations

from fastapi import APIRouter, HTTPException

router = APIRouter(prefix="/api/editor/drafts", tags=["editor"])
TASK = "P7-T12"


@router.put("/{name}")
def save_draft(name: str) -> None:
    raise HTTPException(
        501, f"saving a draft to try isn't available in this version yet: it comes with {TASK}"
    )
