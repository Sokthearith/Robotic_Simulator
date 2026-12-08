"""A robot's workspace as a point cloud (Phase 7, P7-T4).

- ``GET /api/robots/{name}/workspace?n=3000``: ``n`` poses within the joint
  limits (fixed seed, so the same robot gives the same points), as
  ``{points: [[x, y, z], ...], reach, horizontal_reach, z_range: [lo, hi]}``,
  world frame, metres (``kinematics/reach.py``). ``n`` from 1 to 20,000.

**Stub (P7-T1):** answers 501 until P7-T4 lands.
"""

from __future__ import annotations

from typing import Annotated

from fastapi import APIRouter, HTTPException, Query

router = APIRouter(prefix="/api/robots", tags=["simulation"])
TASK = "P7-T4"
MAX_POINTS = 20_000


@router.get("/{name}/workspace")
def workspace(name: str, n: Annotated[int, Query(ge=1, le=MAX_POINTS)] = 3000) -> None:
    raise HTTPException(
        501, f"the workspace cloud isn't available in this version yet: it comes with {TASK}"
    )
