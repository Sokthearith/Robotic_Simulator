"""A robot's workspace as a point cloud (Phase 7).

- ``GET /api/robots/{name}/workspace?n=3000``: ``n`` poses within the joint
  limits (fixed seed, so the same robot gives the same points), as
  ``{points: [[x, y, z], ...], reach, horizontal_reach, z_range: [lo, hi]}``,
  world frame, metres, 0.1 mm resolution (``kinematics/reach.py``). ``n``
  from 1 to 20,000. ``404 {detail, available}`` for an unknown robot, ``422
  {detail, problems}`` for a file with errors (like ``GET /api/robots/{name}``).
"""

from __future__ import annotations

from typing import Annotated, Any

from fastapi import APIRouter, Query, Request
from fastapi.responses import JSONResponse
from starlette.concurrency import run_in_threadpool

from robotic_simulator.kinematics.reach import sample_reach
from robotic_simulator.model import RobotCatalog, RobotDescriptionError
from robotic_simulator.model.loader import did_you_mean

router = APIRouter(prefix="/api/robots", tags=["simulation"])
MAX_POINTS = 20_000


def _r(v: float) -> float:
    return round(float(v), 4)


@router.get("/{name}/workspace")
async def workspace(
    name: str, request: Request, n: Annotated[int, Query(ge=1, le=MAX_POINTS)] = 3000
) -> Any:
    catalog: RobotCatalog = request.app.state.catalog
    try:
        model = catalog.load(name)
    except KeyError:
        names = catalog.names()
        return JSONResponse(
            {"detail": f"no robot named '{name}'{did_you_mean(name, names)}", "available": names},
            status_code=404,
        )
    except RobotDescriptionError as exc:
        return JSONResponse(
            {
                "detail": f"robot file '{name}' has {len(exc.problems)} problem(s)",
                "problems": [str(p) for p in exc.problems],
            },
            status_code=422,
        )
    if not model.end_effectors:
        return JSONResponse({"detail": f"'{name}' has no end effector"}, status_code=422)
    reach = await run_in_threadpool(sample_reach, model, n)
    return {
        "points": reach.points.round(4).tolist(),
        "reach": _r(reach.reach),
        "horizontal_reach": _r(reach.horizontal_reach),
        "z_range": [_r(reach.z_range[0]), _r(reach.z_range[1])],
    }
