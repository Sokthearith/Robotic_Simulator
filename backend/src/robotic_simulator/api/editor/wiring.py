"""A joint's wiring diagram as data (Phase 7, area E; docs/HARDWARE_SETUP.md).

- ``POST /api/editor/hardware/wiring`` ``{profile, device, channel}`` → 200
  ``{title, architecture, nodes: [{id, kind, label, pins, col, row, note}],
  wires: [{from, to, kind, label, missing}], notes}``: the wiring of one
  channel, from the catalog and the profile (``hardware/wiring.py``). A wire
  goes ``from`` ``"<node id>:<pin>"`` ``to`` another; its ``kind`` is
  ``signal``, ``pwm``, ``can``, ``feedback``, ``logic``, ``motor_power``,
  ``phase`` or ``ground``; ``missing`` marks an unmapped required pin (drawn
  dashed red). Motor power always comes from a supply node. ``col``/``row``
  place a node (the board is column 0; supplies row -1, encoders row 1).
- 422 ``{detail}`` when the profile doesn't parse or has no such device or
  channel (the check route says what is wrong with a profile).

The editor draws the SVG (``frontend/src/editor/hardware/wiring.ts``).
"""

from __future__ import annotations

from typing import Any

from fastapi import APIRouter, HTTPException, Request
from fastapi.responses import JSONResponse
from pydantic import ValidationError

from robotic_simulator.api.editor.robots import read_json
from robotic_simulator.hardware.profiles import schema as ps
from robotic_simulator.hardware.wiring import WiringError, wiring

router = APIRouter(prefix="/api/editor/hardware", tags=["editor"])


@router.post("/wiring")
async def wiring_route(request: Request) -> JSONResponse:
    body: dict[str, Any] = await read_json(request)
    profile = body.get("profile")
    device = body.get("device")
    channel = body.get("channel")
    if not isinstance(profile, dict):
        raise HTTPException(400, "the request needs 'profile': a hardware profile as a JSON object")
    if not isinstance(device, str):
        raise HTTPException(400, "the request needs 'device': a device name from the profile")
    if not isinstance(channel, int) or isinstance(channel, bool):
        raise HTTPException(400, "the request needs 'channel': a channel number of that device")
    try:
        parsed = ps.ProfileFile.model_validate(profile)
    except ValidationError as exc:
        raise HTTPException(
            422,
            "the profile doesn't load, so there is no wiring to draw: check it first"
            f" ({exc.error_count()} problem(s))",
        ) from exc
    try:
        made = wiring(parsed, device, channel)
    except WiringError as exc:
        raise HTTPException(422, str(exc)) from exc
    return JSONResponse(made.to_json())
