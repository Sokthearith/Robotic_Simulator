"""A draft's stat bars (Phase 7, ADR-0023, P7-T12).

- ``POST /api/editor/stats`` ``{robot: <draft>}``: ``{dof, reach,
  horizontal_reach, z_range: [lo, hi]}`` in metres, from 700 poses within the
  limits (``kinematics/reach.py``, a fixed seed: the same draft gives the same
  numbers). ``dof`` counts the moving joints a builder draft's arm has (its
  gripper fingers aren't counted). A draft with problems gets
  ``{detail, problems}`` (422).
"""

from __future__ import annotations

from fastapi import APIRouter, HTTPException, Request
from fastapi.responses import JSONResponse

from robotic_simulator.api.editor.robots import check_draft, read_json
from robotic_simulator.kinematics.reach import sample_reach
from robotic_simulator.model.builder import generated_names

router = APIRouter(prefix="/api/editor", tags=["editor"])
SAMPLES = 700


@router.post("/stats")
async def stats(request: Request) -> JSONResponse:
    body = await read_json(request)
    draft = body.get("robot")
    if not isinstance(draft, dict):
        raise HTTPException(400, "the request needs 'robot': the robot file as a JSON object")
    model, problems, _warnings = check_draft(draft)
    if model is None:
        return JSONResponse(
            {"detail": f"the robot has {len(problems)} problem(s)", "problems": problems},
            status_code=422,
        )
    _links, generated = generated_names(draft)
    reach = sample_reach(model, SAMPLES)
    return JSONResponse(
        {
            "dof": sum(1 for name in model.joint_order if name not in generated),
            "reach": reach.reach,
            "horizontal_reach": reach.horizontal_reach,
            "z_range": list(reach.z_range),
        }
    )
