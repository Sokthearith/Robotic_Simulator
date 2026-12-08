"""The last planned or played move, as CSV (Phase 7).

- ``GET /api/motion/last.csv``: every sample (100 Hz) of the last move this
  backend planned or played (``motion.planned``, ``program.done`` finished):
  a ``#`` header (robot, tool, units), then
  ``t,<joint>...,<joint>_speed...,x,y,z,tool_speed``, SI units
  (``motion/analysis.py``). 404 when there is none yet.
"""

from __future__ import annotations

from fastapi import APIRouter, HTTPException
from fastapi.responses import Response

from robotic_simulator.motion import LAST

router = APIRouter(prefix="/api/motion", tags=["simulation"])


@router.get("/last.csv")
def last_csv() -> Response:
    text = LAST.get()
    if text is None:
        raise HTTPException(
            404, "no move yet: plan one (motion.plan) or play a program to the end first"
        )
    return Response(
        text,
        media_type="text/csv; charset=utf-8",
        headers={"Content-Disposition": 'attachment; filename="last_move.csv"'},
    )
