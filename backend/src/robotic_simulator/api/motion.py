"""The last planned or played move, as CSV (Phase 7, P7-T3).

- ``GET /api/motion/last.csv``: the full-rate samples of the last move this
  backend planned or played (``motion.planned``, ``program.done``): time,
  each joint's position and speed, the tool's position and speed, SI units.
  404 when there is none yet.

**Stub (P7-T1):** answers 501 until P7-T3 lands.
"""

from __future__ import annotations

from fastapi import APIRouter, HTTPException

router = APIRouter(prefix="/api/motion", tags=["simulation"])
TASK = "P7-T3"


@router.get("/last.csv")
def last_csv() -> None:
    raise HTTPException(
        501, f"the motion CSV isn't available in this version yet: it comes with {TASK}"
    )
