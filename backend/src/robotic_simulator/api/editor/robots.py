"""The robot editor's drafts and saved robots (✅ P6-T6; ADR-0016, ADR-0019).

A **draft** is a robot file as JSON: the same structure as the YAML
(``EditorDraft`` in ``frontend/src/api/messages.ts``). The backend loads it
with the real loader, so the editor's problems are the loader's plain words,
and computes every frame itself (ADR-0001: the browser never runs FK).

- ``POST /api/editor/validate``: body ``{"robot": EditorDraft}`` → 200
  ``{"problems": [EditorProblem, …], "warnings": [str, …]}``. ``problems`` is
  empty when the draft loads; ``warnings`` are the loader's notes on a draft
  that loads (``RobotModel.warnings``).
- ``POST /api/editor/preview``: body ``{"robot": EditorDraft, "q": [...]}``
  (``q`` optional: SI, ``joint_order``, the home pose by default) → 200
  ``EditorPreview``: ``frames`` (each link's frame, 16 numbers, row-major,
  in the file's link order), ``joints`` (each moving joint's ``type``, world
  origin and unit axis), ``dh_frames`` (each D-H joint's frame *i*,
  ``[{name, matrix}]``, from ``model.dh.dh_frames``), ``problems`` and
  ``warnings``. A draft with problems answers 200
  with its problems and empty lists. A ``q`` of the wrong length or with a
  value that isn't a finite number answers 422.
- ``GET /api/editor/robots/{name}/draft`` → 200 ``{"name", "source", "robot":
  EditorDraft}``: a built-in or user robot file as a draft, to start from (the
  presets are the built-in robots) or to edit again. 404 for an unknown name.
- ``PUT /api/editor/robots/{name}``: body ``{"robot": EditorDraft}``, saved as
  ``<user folder>/robots/<name>.yaml`` (``model.catalog``; the folder is
  ``ROBOTIC_SIMULATOR_HOME``, else ``~/.robotic_simulator``). 201 when the
  robot is new, 200 when it replaces a user robot, both
  ``{"name", "source": "user", "warnings"}``. 422 when the name breaks the
  rules (``[a-z0-9_-]{1,64}``, not reserved) or the draft has problems
  (``{"detail", "problems"}``; the draft's ``name`` must equal ``{name}``);
  409 when a built-in robot has the name.
- ``DELETE /api/editor/robots/{name}``: 204, and its imported meshes
  (``<user folder>/robots/meshes/<name>/``, written by the URDF import) go too;
  403 for a built-in robot; 404 for an unknown name. ``{name}`` may be a
  builder draft (``<name>.draft``), whose meshes are left alone.

Every refusal has a plain-words ``detail``. Bodies over 2 MB answer 413.
"""

from __future__ import annotations

import json
import math
import shutil
from typing import Any

import yaml
from fastapi import APIRouter, HTTPException, Request
from fastapi.responses import JSONResponse, Response

from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.model.catalog import (
    BuiltinRobotError,
    RobotCatalog,
    RobotNameError,
    user_name_problem,
)
from robotic_simulator.model.dh import dh_frames
from robotic_simulator.model.loader import RobotDescriptionError, load_robot_text
from robotic_simulator.model.robot import RobotModel
from robotic_simulator.model.yaml_source import parse_yaml

router = APIRouter(prefix="/api/editor", tags=["editor"])

MAX_BODY = 2 * 1024 * 1024
"""Bytes: the largest request body the editor routes read (413 above it)."""

_HEADER = (
    "# Made in the robot editor (docs/ROBOT_DESCRIPTION.md §13).\n"
    "# An ordinary robot file: edit it by hand, copy it into robots/, or share it.\n"
)


# --------------------------------------------------------------------------
# Requests
# --------------------------------------------------------------------------
async def read_json(request: Request, limit: int = MAX_BODY) -> dict[str, Any]:
    """The request's JSON object, read up to ``limit`` bytes (413 above it)."""
    too_big = HTTPException(413, f"the request is larger than {limit // (1024 * 1024)} MB")
    declared = request.headers.get("content-length")
    if declared is not None and declared.isdigit() and int(declared) > limit:
        raise too_big
    body = bytearray()
    async for chunk in request.stream():
        body += chunk
        if len(body) > limit:
            raise too_big
    try:
        data = json.loads(body.decode("utf-8")) if body else {}
    except (UnicodeDecodeError, ValueError) as exc:
        raise HTTPException(400, f"the request is not valid JSON: {exc}") from exc
    if not isinstance(data, dict):
        raise HTTPException(400, "the request must be a JSON object")
    return data


def _draft(body: dict[str, Any]) -> dict[str, Any]:
    draft = body.get("robot")
    if not isinstance(draft, dict):
        raise HTTPException(400, "the request needs 'robot': the robot file as a JSON object")
    return draft


def catalog_of(request: Request) -> RobotCatalog:
    catalog = request.app.state.catalog
    assert isinstance(catalog, RobotCatalog)
    return catalog


# --------------------------------------------------------------------------
# Drafts
# --------------------------------------------------------------------------
def draft_yaml(draft: dict[str, Any], *, readable: bool = False) -> str:
    """The draft as robot-file YAML, keys in the draft's order.

    ``readable`` writes short lists inline (``xyz: [0, 0, 0.1]``), for saved
    files; otherwise every value gets its own line, so each problem's line
    points at one field.
    """
    return yaml.safe_dump(
        draft,
        sort_keys=False,
        allow_unicode=True,
        default_flow_style=None if readable else False,
        width=100,
    )


def _show_path(path: tuple[str | int, ...]) -> str:
    out = ""
    for part in path:
        out += f"[{part}]" if isinstance(part, int) else (f".{part}" if out else part)
    return out


def _paths_by_line(text: str) -> dict[int, str]:
    """Line -> the shortest data path that starts on it (``joints[1].limits``)."""
    out: dict[int, tuple[str | int, ...]] = {}
    for path, line in parse_yaml(text).lines.items():
        if line not in out or len(path) < len(out[line]):
            out[line] = path
    return {line: _show_path(path) for line, path in out.items()}


def check_draft(
    draft: dict[str, Any],
) -> tuple[RobotModel | None, list[dict[str, str]], list[str]]:
    """Load ``draft`` with the real loader: (model or None, problems, warnings)."""
    text = draft_yaml(draft)
    try:
        model = load_robot_text(text, filename="draft")
    except RobotDescriptionError as exc:
        where = _paths_by_line(text)
        problems = [{"path": where.get(p.line, ""), "message": p.message} for p in exc.problems]
        return None, problems, []
    return model, [], list(model.warnings)


def _joint_vector(model: RobotModel, q: Any) -> list[float]:
    if q is None:
        return list(model.home)
    order = model.joint_order
    if not isinstance(q, list) or not all(
        isinstance(v, int | float) and not isinstance(v, bool) and math.isfinite(v) for v in q
    ):
        raise HTTPException(422, "'q' must be a list of finite numbers (rad or m)")
    if len(q) != len(order):
        raise HTTPException(
            422,
            f"'q' has {len(q)} value(s) but the robot has {len(order)} moving joint(s)"
            f" ({', '.join(order) or 'none'})",
        )
    return [float(v) for v in q]


def _matrix(t: Any) -> list[float]:
    return [float(v) for v in t.reshape(16)]


# --------------------------------------------------------------------------
# Routes
# --------------------------------------------------------------------------
@router.post("/validate")
async def validate(request: Request) -> JSONResponse:
    _, problems, warnings = check_draft(_draft(await read_json(request)))
    return JSONResponse({"problems": problems, "warnings": warnings})


@router.post("/preview")
async def preview(request: Request) -> JSONResponse:
    body = await read_json(request)
    model, problems, warnings = check_draft(_draft(body))
    if model is None:
        return JSONResponse(
            {"frames": [], "joints": [], "dh_frames": [], "problems": problems, "warnings": []}
        )
    fk = forward_kinematics(model, _joint_vector(model, body.get("q")))
    frames = [
        {"name": link.name, "matrix": _matrix(fk.links[link.name])}
        for link in model.links
        if link.name in fk.links
    ]
    joints = [
        {
            "name": j.name,
            "type": j.type,
            "origin": [float(v) for v in j.origin],
            "axis": [float(v) for v in j.axis],
        }
        for j in fk.joints
    ]
    dh = [{"name": name, "matrix": _matrix(t)} for name, t in dh_frames(model, fk.links).items()]
    return JSONResponse(
        {"frames": frames, "joints": joints, "dh_frames": dh, "problems": [], "warnings": warnings}
    )


@router.get("/robots/{name}/draft")
def open_draft(name: str, request: Request) -> JSONResponse:
    catalog = catalog_of(request)
    source = catalog.source(name)
    try:
        text = catalog.text(name)
    except KeyError:
        raise HTTPException(404, f"no robot named '{name}'") from None
    try:
        data = parse_yaml(text).data
    except Exception as exc:  # a broken file: say so instead of failing
        raise HTTPException(422, f"robot file '{name}' is not readable YAML: {exc}") from exc
    if not isinstance(data, dict):
        raise HTTPException(422, f"robot file '{name}' is not a YAML mapping")
    return JSONResponse({"name": name, "source": source, "robot": data})


@router.put("/robots/{name}")
async def save(name: str, request: Request) -> JSONResponse:
    catalog = catalog_of(request)
    draft = _draft(await read_json(request))
    problem = user_name_problem(name)
    if problem is not None:
        raise HTTPException(422, problem)
    if catalog.source(name) == "builtin":
        raise HTTPException(409, f"'{name}' is a built-in robot: save yours under another name")
    model, problems, warnings = check_draft(draft)
    if draft.get("name") != name:
        problems.insert(
            0,
            {
                "path": "name",
                "message": f"the robot's name {draft.get('name')!r} must be the name it is"
                f" saved as, '{name}' (set name: {name}, or save it as {draft.get('name')!r})",
            },
        )
    if problems:
        return JSONResponse(
            {
                "detail": f"the robot isn't saved: it has {len(problems)} problem(s)",
                "problems": problems,
            },
            status_code=422,
        )
    assert model is not None
    text = _HEADER + draft_yaml(draft, readable=True)
    load_robot_text(text, filename=f"{name}.yaml", expected_name=name)  # same data: loads too
    existed = catalog.source(name) == "user"
    try:
        catalog.save_user(name, text)
    except RobotNameError as exc:
        raise HTTPException(422, str(exc)) from exc
    except BuiltinRobotError as exc:
        raise HTTPException(409, str(exc)) from exc
    except OSError as exc:
        raise HTTPException(500, f"the robot couldn't be written: {exc.strerror or exc}") from exc
    return JSONResponse(
        {"name": name, "source": "user", "warnings": warnings},
        status_code=200 if existed else 201,
    )


@router.delete("/robots/{name}")
def delete(name: str, request: Request) -> Response:
    catalog = catalog_of(request)
    try:
        catalog.delete_user(name)
    except BuiltinRobotError as exc:
        raise HTTPException(403, str(exc)) from exc
    except KeyError:
        raise HTTPException(404, f"no robot of yours is named '{name}'") from None
    except OSError as exc:
        raise HTTPException(500, f"the robot couldn't be deleted: {exc.strerror or exc}") from exc
    if user_name_problem(name) is None:  # a saved robot (not a draft): its meshes go too
        meshes = (catalog.user_directory / "meshes").resolve()
        folder = (meshes / name).resolve()
        if folder.parent == meshes and folder.is_dir() and not folder.is_symlink():
            shutil.rmtree(folder, ignore_errors=True)
    return Response(status_code=204)
