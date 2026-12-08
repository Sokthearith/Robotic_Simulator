"""The per-joint hardware setup (✅ P6-T9, Phase 7 area E; ADR-0019, docs/HARDWARE_SETUP.md).

- ``GET /api/editor/hardware/catalog`` → ``HardwareCatalogJson``: boards (with
  every pin and why to avoid it), links, CAN back ends, bit rates,
  transceivers, drivers and encoders, as data (the frontend never names a
  board). Phase 7 adds ``architectures``, ``motor_kinds``, the driver
  ``models`` and ``pairs`` (each architecture × motor kind, with the
  ``reason`` it is blocked, or null). The check, save and sketch routes
  below apply the models' checks (supply, logic level, servo, planned).
- ``POST /api/editor/hardware/check``: body ``{"profile": {...}}`` (a hardware
  profile as JSON, its ``board`` blocks included) → 200 ``{"problems":
  [PinProblem, …]}``. A ``PinProblem`` is ``{"level": "error" | "warning" |
  "info", "path", "pin", "message"}``; ``path`` points into the profile
  (``devices[0].board.can.pins.cs``). Problems of the profile itself (the
  profile loader's, and the robot's, when ``robot`` names one) come first, as
  errors.
- ``PUT /api/editor/profiles/{name}``: body ``{"profile": {...}}``, saved as
  ``<user folder>/profiles/<name>.yaml`` (the folder is
  ``ROBOTIC_SIMULATOR_HOME``, else ``~/.robotic_simulator``). 201 when new, 200
  when it replaces one, both ``{"name", "file", "problems"}`` (warnings and
  notes only). 422 ``{"detail", "problems"}`` when the name breaks the rules
  (``[a-z0-9_-]{1,64}``) or the profile has an error.
- ``POST /api/editor/hardware/sketch``: body ``{"profile": {...}, "device"?:
  name}`` → 200 ``SketchJson`` ``{"filename", "text", "problems"}``: the board's
  Arduino sketch with the simple API (ADR-0015). ``device`` picks the device
  when more than one has a ``board`` block. 422 ``{"detail", "problems"}`` when
  the profile has an error or the board has no sketch (its own firmware build).

Every refusal has a plain-words ``detail``. Bodies over 2 MB answer 413.
"""

from __future__ import annotations

import os
import tempfile
from pathlib import Path
from typing import Any

import yaml
from fastapi import APIRouter, HTTPException, Request
from fastapi.responses import JSONResponse
from pydantic import ValidationError

from robotic_simulator.api.editor.robots import catalog_of, read_json
from robotic_simulator.hardware.catalog import PinProblem, errors, load_catalog
from robotic_simulator.hardware.profiles import HardwareProfileError, load_profile_text
from robotic_simulator.hardware.profiles import schema as ps
from robotic_simulator.hardware.sketch import SketchError, generate_sketch
from robotic_simulator.model.catalog import RESERVED_NAMES, USER_NAME, default_data_dir
from robotic_simulator.model.loader import RobotDescriptionError
from robotic_simulator.model.yaml_source import parse_yaml

router = APIRouter(prefix="/api/editor", tags=["editor"])

_HEADER = (
    "# Made in the hardware setup (docs/HARDWARE_SETUP.md). An ordinary hardware\n"
    "# profile (docs/HARDWARE_ABSTRACTION.md §5): edit it by hand or share it.\n"
)


def profiles_dir() -> Path:
    """Where saved profiles go (read each time, so ``ROBOTIC_SIMULATOR_HOME`` can move it)."""
    return default_data_dir() / "profiles"


def profile_name_problem(name: str) -> str | None:
    if not USER_NAME.match(name):
        return (
            f"'{name}' can't be a profile name: use 1 to 64 lower-case letters,"
            " digits, '_' or '-' (no spaces, dots or slashes)"
        )
    if name in RESERVED_NAMES:
        return f"'{name}' is a reserved device name on Windows: pick another name"
    return None


# --------------------------------------------------------------------------
# Checking a profile
# --------------------------------------------------------------------------
def _profile(body: dict[str, Any]) -> dict[str, Any]:
    profile = body.get("profile")
    if not isinstance(profile, dict):
        raise HTTPException(400, "the request needs 'profile': a hardware profile as a JSON object")
    return profile


def profile_yaml(profile: dict[str, Any], *, readable: bool = False) -> str:
    """The profile as YAML, keys in the profile's order (``readable``: short lists inline)."""
    return yaml.safe_dump(
        profile,
        sort_keys=False,
        allow_unicode=True,
        default_flow_style=None if readable else False,
        width=100,
    )


def _show(path: tuple[str | int, ...]) -> str:
    out = ""
    for part in path:
        out += f"[{part}]" if isinstance(part, int) else (f".{part}" if out else str(part))
    return out


def _paths_by_line(text: str) -> dict[int, str]:
    """Line → the shortest data path that starts on it (``devices[0].transport``)."""
    out: dict[int, tuple[str | int, ...]] = {}
    for path, line in parse_yaml(text).lines.items():
        if line not in out or len(path) < len(out[line]):
            out[line] = path
    return {line: _show(path) for line, path in out.items()}


def check(
    request: Request, profile: dict[str, Any]
) -> tuple[ps.ProfileFile | None, list[PinProblem]]:
    """The profile loader's problems (and the robot's), then the pin checks."""
    text = profile_yaml(profile)
    where = _paths_by_line(text)
    model = None
    robot = profile.get("robot")
    problems: list[PinProblem] = []
    if isinstance(robot, str):
        try:
            model = catalog_of(request).load(robot)
        except KeyError:
            problems.append(
                PinProblem("error", "robot", f"there is no robot named '{robot}' to use it with")
            )
        except RobotDescriptionError:
            problems.append(
                PinProblem("error", "robot", f"the robot file '{robot}' doesn't load: fix it first")
            )
    try:
        load_profile_text(text, filename="profile", model=model)
    except HardwareProfileError as exc:
        problems += [PinProblem("error", where.get(p.line, ""), p.message) for p in exc.problems]
    try:
        parsed = ps.ProfileFile.model_validate(profile)
    except ValidationError:
        return None, problems  # the loader said why
    return parsed, problems + load_catalog().check(parsed)


def _refused(detail: str, problems: list[PinProblem]) -> JSONResponse:
    return JSONResponse(
        {"detail": detail, "problems": [p.to_json() for p in problems]}, status_code=422
    )


def _not_errors(problems: list[PinProblem]) -> list[dict[str, Any]]:
    return [p.to_json() for p in problems if p.level != "error"]


def _write_atomically(folder: Path, name: str, text: str) -> Path:
    """``<folder>/<name>.yaml``: a temporary file in the same folder, then a rename."""
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f"{name}.yaml"
    fd, tmp = tempfile.mkstemp(prefix=f".{name}.", suffix=".tmp", dir=folder)
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(text)
        os.replace(tmp, path)
    except BaseException:
        Path(tmp).unlink(missing_ok=True)
        raise
    return path


# --------------------------------------------------------------------------
# Routes
# --------------------------------------------------------------------------
@router.get("/hardware/catalog")
def catalog() -> JSONResponse:
    return JSONResponse(load_catalog().to_json())


@router.post("/hardware/check")
async def check_route(request: Request) -> JSONResponse:
    _, problems = check(request, _profile(await read_json(request)))
    return JSONResponse({"problems": [p.to_json() for p in problems]})


@router.put("/profiles/{name}")
async def save_profile(name: str, request: Request) -> JSONResponse:
    profile = _profile(await read_json(request))
    problem = profile_name_problem(name)
    if problem is not None:
        raise HTTPException(422, problem)
    _, problems = check(request, profile)
    bad = errors(problems)
    if bad:
        return _refused(f"the profile isn't saved: it has {len(bad)} problem(s)", problems)
    text = _HEADER + profile_yaml(profile, readable=True)
    load_profile_text(text, filename=f"{name}.yaml")  # the same data: it loads too
    folder = profiles_dir()
    existed = (folder / f"{name}.yaml").is_file()
    try:
        path = _write_atomically(folder, name, text)
    except OSError as exc:
        raise HTTPException(500, f"the profile couldn't be written: {exc.strerror or exc}") from exc
    return JSONResponse(
        {"name": name, "file": str(path), "problems": _not_errors(problems)},
        status_code=200 if existed else 201,
    )


@router.post("/hardware/sketch")
async def sketch(request: Request) -> JSONResponse:
    body = await read_json(request)
    profile = _profile(body)
    device = body.get("device")
    if device is not None and not isinstance(device, str):
        raise HTTPException(400, "'device' must be a device name from the profile")
    parsed, problems = check(request, profile)
    bad = errors(problems)
    if parsed is None or bad:
        return _refused(f"no sketch: the profile has {len(bad)} problem(s)", problems)
    try:
        made = generate_sketch(parsed, device)
    except SketchError as exc:
        return _refused("no sketch for this profile", exc.problems)
    return JSONResponse({**made.to_json(), "problems": _not_errors(problems)})
