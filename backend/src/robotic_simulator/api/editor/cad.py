"""CAD (STEP) parts on a saved robot's links (ADR-0032, docs/ROBOT_EDITOR.md).

- ``POST /api/editor/robots/{name}/cad``: body ``{"parts": [{name, link,
  positions, indices, color?}], "frame": {unit, up, offset}, "keep_shapes":
  bool}`` (``model.cad_attach.parse_parts`` / ``parse_frame``). The browser
  read the STEP file (``occt-import-js``) and sends triangles only; here the
  robot's zero-pose link frames come from the backend's FK (ADR-0001), each
  part is moved into its link's frame and written as GLB under
  ``<user folder>/robots/meshes/<name>/cad_*.glb``, the links' visuals become
  those meshes, and the robot file is saved. 200 ``{"name", "robot":
  EditorDraft, "meshes": [uri, …], "warnings": [str, …]}``.

Refusals, in plain words: 404 for an unknown robot; 409 for a built-in robot
(save it as your own copy first); 422 for a robot file with problems, a part
on a link the robot doesn't have, nothing assigned, too many triangles or
bytes; 400 for a body that isn't the shape above; 413 for a body over 64 MB.
CAD files written by an earlier import of the robot that the new file no
longer names are removed.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

from fastapi import APIRouter, HTTPException, Request
from fastapi.responses import JSONResponse

from robotic_simulator.api.editor.robots import _HEADER, catalog_of, check_draft, read_json
from robotic_simulator.api.editor.robots import draft_yaml as draft_text
from robotic_simulator.api.editor.urdf import _write_mesh
from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.model.cad_attach import (
    CadError,
    attach_cad,
    parse_frame,
    parse_parts,
    zero_pose_frames,
)
from robotic_simulator.model.catalog import BuiltinRobotError, RobotNameError, user_name_problem
from robotic_simulator.model.loader import load_robot_text
from robotic_simulator.model.yaml_source import parse_yaml

router = APIRouter(prefix="/api/editor", tags=["editor"])

MAX_CAD_BODY = 64 * 1024 * 1024
"""Bytes: the parts' triangles as base64 (about 600 000 triangles)."""


def _bad(exc: CadError) -> HTTPException:
    return HTTPException(422, str(exc))


@router.post("/robots/{name}/cad")
async def attach(name: str, request: Request) -> JSONResponse:
    catalog = catalog_of(request)
    source = catalog.source(name)
    if source is None:
        raise HTTPException(404, f"no robot named '{name}'")
    if source == "builtin":
        raise HTTPException(
            409, f"'{name}' is a built-in robot: save it as your own copy first, then import CAD"
        )
    problem = user_name_problem(name)
    if source != "user" or problem is not None:
        raise HTTPException(422, f"CAD goes on a saved robot of yours, not on '{name}'")
    body = await read_json(request, limit=MAX_CAD_BODY)
    try:
        parts = parse_parts(body.get("parts"))
        frame = parse_frame(body.get("frame"))
    except CadError as exc:
        raise _bad(exc) from exc
    keep = body.get("keep_shapes", False)
    if not isinstance(keep, bool):
        raise HTTPException(400, "'keep_shapes' must be true or false")

    data = parse_yaml(catalog.text(name)).data
    if not isinstance(data, dict):
        raise HTTPException(422, f"robot file '{name}' is not a YAML mapping")
    draft: dict[str, Any] = data
    model, problems, _ = check_draft(draft)
    if model is None:
        return JSONResponse(
            {
                "detail": f"robot '{name}' has {len(problems)} problem(s): fix them first",
                "problems": problems,
            },
            status_code=422,
        )
    fk = forward_kinematics(model, [0.0] * len(model.joint_order))
    frames = zero_pose_frames(fk.links, model.base_link)
    try:
        result = attach_cad(draft, frames, parts, frame, keep_shapes=keep)
    except CadError as exc:
        raise _bad(exc) from exc

    _, problems, warnings = check_draft(result.robot)
    if problems:
        return JSONResponse(
            {
                "detail": "the robot with its CAD parts doesn't load:"
                f" {problems[0]['path']} {problems[0]['message']}".strip(),
                "problems": problems,
            },
            status_code=422,
        )
    folder = catalog.user_directory
    for uri, glb in result.meshes.items():
        _write_mesh(folder, uri, glb)
    text = _HEADER + draft_text(result.robot, readable=True)
    load_robot_text(text, filename=f"{name}.yaml", expected_name=name)
    try:
        catalog.save_user(name, text)
    except (RobotNameError, BuiltinRobotError) as exc:
        raise HTTPException(422, str(exc)) from exc
    except OSError as exc:
        raise HTTPException(500, f"the robot couldn't be written: {exc.strerror or exc}") from exc
    _remove_stale(folder, name, result.robot)
    return JSONResponse(
        {
            "name": name,
            "robot": result.robot,
            "meshes": list(result.meshes),
            "warnings": [*result.warnings, *warnings],
        }
    )


def _remove_stale(folder: Path, name: str, robot: dict[str, Any]) -> None:
    """Delete ``meshes/<name>/cad_*.glb`` files the robot file no longer names."""
    used = {
        str(shape.get("uri"))
        for link in robot.get("links") or []
        if isinstance(link, dict)
        for shape in [*(link.get("visuals") or []), *(link.get("collisions") or [])]
        if isinstance(shape, dict)
    }
    meshes = (folder / "meshes").resolve()
    target = (meshes / name).resolve()
    if target.parent != meshes or not target.is_dir() or target.is_symlink():
        return
    for path in target.glob("cad_*.glb"):
        if f"meshes/{name}/{path.name}" not in used and path.is_file():
            path.unlink(missing_ok=True)
