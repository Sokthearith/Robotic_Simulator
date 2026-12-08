"""*Try in the simulator* drafts (Phase 7, ADR-0023, P7-T12).

- ``PUT /api/editor/drafts/{name}`` ``{robot: <draft>}``: save the draft as
  ``<user folder>/robots/<name>.draft`` (``model.catalog``: the user-robot
  name rules, never outside the folder; a ``.draft`` never replaces a built-in
  or saved robot, it sits beside it), then ``{name: "<name>.draft"}``: the
  main app opens ``/?robot=<name>.draft``. The draft's own ``name`` is set to
  ``{name}``. 422 when the name breaks the rules or the draft has problems
  (``{detail, problems}``).
"""

from __future__ import annotations

from fastapi import APIRouter, HTTPException, Request
from fastapi.responses import JSONResponse

from robotic_simulator.api.editor.robots import catalog_of, check_draft, draft_yaml, read_json
from robotic_simulator.model.catalog import DRAFT_SUFFIX, RobotNameError, user_name_problem

router = APIRouter(prefix="/api/editor/drafts", tags=["editor"])

_HEADER = (
    "# A draft from the robot builder's 'Try in the simulator' (ADR-0023).\n"
    "# Overwritten by the next try; save the robot in the editor to keep it.\n"
)


@router.put("/{name}")
async def save_draft(name: str, request: Request) -> JSONResponse:
    body = await read_json(request)
    draft = body.get("robot")
    if not isinstance(draft, dict):
        raise HTTPException(400, "the request needs 'robot': the robot file as a JSON object")
    problem = user_name_problem(name)
    if problem is not None:
        raise HTTPException(422, problem)
    named = {**draft, "name": name}
    model, problems, _warnings = check_draft(named)
    if model is None:
        return JSONResponse(
            {
                "detail": f"the draft can't be tried: it has {len(problems)} problem(s)",
                "problems": problems,
            },
            status_code=422,
        )
    try:
        catalog_of(request).save_draft(name, _HEADER + draft_yaml(named, readable=True))
    except RobotNameError as exc:
        raise HTTPException(422, str(exc)) from exc
    except OSError as exc:
        raise HTTPException(500, f"the draft couldn't be written: {exc.strerror or exc}") from exc
    return JSONResponse({"name": f"{name}{DRAFT_SUFFIX}"})
