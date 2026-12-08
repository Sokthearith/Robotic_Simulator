"""The robot builder's backend (Phase 7, ADR-0023, P7-T12).

- ``GET  /api/editor/builder/catalog``: the templates (each with its ready
  ``draft``), modules (each with its robot-file ``joints``), end effectors,
  bases, mounts and link and linear styles the builder offers. Data: the
  builder names no robot type. Paint schemes and finishes are skipped
  (empty lists).
- ``POST /api/editor/builder/parts`` ``{robot: <draft>}``: the draft with its
  chain, tool, gripper fingers, ``part`` visuals and fitted ``capsule``
  collisions generated (``model/builder/generate.py``), and its design notes:
  ``{robot, warnings: [{path, message}]}``. 422 for a draft without a
  ``builder`` block or with an origin joint in its build list.
- ``POST /api/editor/builder/import-v74`` ``{builder: <v7.4 builder JSON>}``:
  a ``robot-description/0.2`` builder draft, ``{robot, warnings}`` (what
  didn't carry over has an empty ``path``). 422 for a file that isn't one.
"""

from __future__ import annotations

import copy
from functools import lru_cache
from typing import Any

from fastapi import APIRouter, HTTPException, Request
from fastapi.responses import JSONResponse

from robotic_simulator.api.editor.robots import read_json
from robotic_simulator.model.builder import BuilderError, catalog_json, generate, template_draft
from robotic_simulator.model.builder.catalog import TEMPLATES
from robotic_simulator.model.builder.v74 import V74ImportError, import_v74

router = APIRouter(prefix="/api/editor/builder", tags=["editor"])


@lru_cache(maxsize=1)
def _catalog() -> dict[str, Any]:
    out = catalog_json()
    for entry, template in zip(out["templates"], TEMPLATES, strict=True):
        entry["draft"] = template_draft(template.id)
    return out


@router.get("/catalog")
def catalog() -> JSONResponse:
    return JSONResponse(copy.deepcopy(_catalog()))


@router.post("/parts")
async def parts(request: Request) -> JSONResponse:
    body = await read_json(request)
    draft = body.get("robot")
    if not isinstance(draft, dict):
        raise HTTPException(400, "the request needs 'robot': the robot file as a JSON object")
    try:
        robot, notes = generate(draft)
    except BuilderError as exc:
        raise HTTPException(422, str(exc)) from exc
    return JSONResponse({"robot": robot, "warnings": [n.to_json() for n in notes]})


@router.post("/import-v74")
async def v74(request: Request) -> JSONResponse:
    body = await read_json(request)
    try:
        robot, notes = import_v74(body.get("builder"))
    except V74ImportError as exc:
        raise HTTPException(422, f"not a v7.4 builder file: {exc}") from exc
    return JSONResponse({"robot": robot, "warnings": [{"path": "", "message": n} for n in notes]})
