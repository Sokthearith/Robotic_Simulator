"""URDF import and export in the robot editor (✅ P6-T6, on P6-T3 and P6-T4).

- ``POST /api/editor/urdf/import``: body ``{"urdf": "<robot …>…</robot>",
  "meshes": {"<file name>": "<base64>", …}}`` (``meshes`` optional: the STL,
  OBJ or GLB files the URDF names, Phase 7, ADR-0021) → 200
  ``UrdfImportResult`` (the robot as a draft, a warning for each element that
  didn't carry over, ROBOT_DESCRIPTION.md §12, and ``meshes``: the GLB files
  written). The converted GLBs are written to the user robots folder under
  ``meshes/<robot>/`` (replacing files of the same name), so the draft's mesh
  uris resolve once it is saved there. 422 with the importer's plain words
  when the text isn't a URDF it can read (a ``<!DOCTYPE>`` or ``<!ENTITY>``
  is refused) or a mesh can't be converted (over 5 MB, 50 MB in all, not an
  STL/OBJ/GLB); 413 for a body over 2 MB without meshes (70 MB with); 400
  when ``urdf`` is missing or isn't text, or a mesh isn't base64 text.
- ``GET /api/editor/robots/{name}.urdf``: the robot as URDF text
  (``application/xml``, ``Content-Disposition: attachment;
  filename="<name>.urdf"``), built-in or user. What URDF can't say exactly
  (``model.urdf_export``'s warnings) is in the **``X-Urdf-Warnings``**
  header: a JSON array of strings, ASCII-escaped (``\\uXXXX``), so it is
  always a valid one-line header; ``[]`` when there is none. 404 for an
  unknown robot, 422 (with ``problems``) for a robot file that doesn't load.

Both are translations: no file other than the robot's own (and the uploaded
meshes) is read, and nothing but the converted meshes is written.
"""

from __future__ import annotations

import base64
import binascii
import json
import os
import tempfile
from pathlib import Path

from fastapi import APIRouter, HTTPException, Request
from fastapi.responses import JSONResponse, Response

from robotic_simulator.api.editor.robots import catalog_of, read_json
from robotic_simulator.model.loader import RobotDescriptionError
from robotic_simulator.model.urdf_export import export_urdf
from robotic_simulator.model.urdf_import import UrdfImportError
from robotic_simulator.model.urdf_import import import_urdf as import_urdf_text

router = APIRouter(prefix="/api/editor", tags=["editor"])

WARNINGS_HEADER = "X-Urdf-Warnings"
MAX_IMPORT_BODY = 70 * 1024 * 1024
"""Bytes: a URDF with its meshes (50 MB of files, base64 adds a third)."""


@router.post("/urdf/import")
async def import_urdf(request: Request) -> JSONResponse:
    body = await read_json(request, limit=MAX_IMPORT_BODY)
    text = body.get("urdf")
    if not isinstance(text, str):
        raise HTTPException(400, "the request needs 'urdf': the URDF file's text")
    raw = body.get("meshes") or {}
    if not raw and len(json.dumps(body)) > 2 * 1024 * 1024:
        raise HTTPException(413, "the request is larger than 2 MB")
    if not isinstance(raw, dict):
        raise HTTPException(400, "'meshes' must map each mesh file's name to its base64 text")
    files: dict[str, bytes] = {}
    for name, data in raw.items():
        try:
            files[str(name)] = base64.b64decode(str(data), validate=True)
        except (binascii.Error, ValueError):
            raise HTTPException(400, f"mesh file '{name}' is not base64 text") from None
    try:
        result = import_urdf_text(text, files)
    except UrdfImportError as exc:
        raise HTTPException(422, str(exc)) from exc
    folder = catalog_of(request).user_directory
    for uri, data in result.meshes.items():
        _write_mesh(folder, uri, data)
    return JSONResponse(
        {"robot": result.robot, "warnings": list(result.warnings), "meshes": list(result.meshes)}
    )


def _write_mesh(folder: Path, uri: str, data: bytes) -> None:
    """Write ``data`` at ``folder/uri`` atomically; ``uri`` must stay under ``folder/meshes``."""
    meshes = (folder / "meshes").resolve()
    target = (folder / uri).resolve()
    if not target.is_relative_to(meshes) or target.suffix != ".glb":
        raise HTTPException(500, f"refused to write the mesh '{uri}' outside the meshes folder")
    target.parent.mkdir(parents=True, exist_ok=True)
    handle, temporary = tempfile.mkstemp(dir=target.parent, suffix=".tmp")
    try:
        with os.fdopen(handle, "wb") as out:
            out.write(data)
        os.replace(temporary, target)
    except BaseException:
        Path(temporary).unlink(missing_ok=True)
        raise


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
