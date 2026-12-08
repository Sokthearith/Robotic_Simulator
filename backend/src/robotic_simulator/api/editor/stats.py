"""A draft's stat bars (Phase 7, ADR-0023, P7-T12).

- ``POST /api/editor/stats`` ``{robot: <draft>}``: ``{dof, reach,
  horizontal_reach, z_range: [lo, hi]}`` in metres, from 700 poses within the
  limits (``kinematics/reach.py``); a draft with problems gets ``{problems}``
  (422).

**Stub (P7-T1):** answers 501 until P7-T12 lands.
"""

from __future__ import annotations

from fastapi import APIRouter, HTTPException

router = APIRouter(prefix="/api/editor", tags=["editor"])
TASK = "P7-T12"


@router.post("/stats")
def stats() -> None:
    raise HTTPException(
        501, f"a draft's stats aren't available in this version yet: they come with {TASK}"
    )
