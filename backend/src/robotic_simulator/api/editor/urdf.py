"""URDF import and export in the robot editor (✅ P6-T6, on P6-T3 and P6-T4).

- ``POST /api/editor/urdf/import``: body ``{"urdf": "<robot …>…</robot>"}`` →
  200 ``UrdfImportResult`` (the robot as a draft, and a warning for each
  element that didn't carry over; ROBOT_DESCRIPTION.md §12). 422 with the
  importer's plain words when the text isn't a URDF it can read (a
  ``<!DOCTYPE>`` or ``<!ENTITY>`` is refused); 413 for a body over 2 MB; 400
  when ``urdf`` is missing or isn't text.
- ``GET /api/editor/robots/{name}.urdf``: the robot as URDF text
  (``application/xml``, ``Content-Disposition: attachment;
  filename="<name>.urdf"``), built-in or user. What URDF can't say exactly
  (``model.urdf_export``'s warnings) is in the **``X-Urdf-Warnings``**
  header: a JSON array of strings, ASCII-escaped (``\\uXXXX``), so it is
  always a valid one-line header; ``[]`` when there is none. 404 for an
  unknown robot, 422 (with ``problems``) for a robot file that doesn't load.

Both are pure translations: no file other than the robot's own is read, and
nothing is written.
"""

from __future__ import annotations

import json

from fastapi import APIRouter, HTTPException, Request
from fastapi.responses import JSONResponse, Response

from robotic_simulator.api.editor.robots import catalog_of, read_json
from robotic_simulator.model.loader import RobotDescriptionError
from robotic_simulator.model.urdf_export import export_urdf
from robotic_simulator.model.urdf_import import UrdfImportError
from robotic_simulator.model.urdf_import import import_urdf as import_urdf_text

router = APIRouter(prefix="/api/editor", tags=["editor"])

WARNINGS_HEADER = "X-Urdf-Warnings"


@router.post("/urdf/import")
async def import_urdf(request: Request) -> JSONResponse:
    body = await read_json(request)
    text = body.get("urdf")
    if not isinstance(text, str):
        raise HTTPException(400, "the request needs 'urdf': the URDF file's text")
    try:
        result = import_urdf_text(text)
    except UrdfImportError as exc:
        raise HTTPException(422, str(exc)) from exc
    return JSONResponse({"robot": result.robot, "warnings": list(result.warnings)})


@router.get("/robots/{name}.urdf")
def export(name: str, request: Request) -> Response:
    catalog = catalog_of(request)
    try:
        model = catalog.load(name)
    except KeyError:
        raise HTTPException(404, f"no robot named '{name}'") from None
    except RobotDescriptionError as exc:
        return JSONResponse(
            {
                "detail": f"robot file '{name}' has {len(exc.problems)} problem(s),"
                " so it can't be exported",
                "problems": [str(p) for p in exc.problems],
            },
            status_code=422,
        )
    result = export_urdf(model)
    return Response(
        content=result.text,
        media_type="application/xml",
        headers={
            "Content-Disposition": f'attachment; filename="{name}.urdf"',
            WARNINGS_HEADER: json.dumps(list(result.warnings), ensure_ascii=True),
        },
    )
