"""A joint's wiring diagram as data (Phase 7, P7-T16).

- ``POST /api/editor/hardware/wiring`` ``{profile, device, channel}``: the
  wiring of one channel from the catalog and the profile, ``{nodes: [{id,
  kind, label, pins}], wires: [{from, to, kind, label, missing}], notes}``;
  ``kind`` of a wire is ``signal``, ``pwm``, ``can``, ``feedback``, ``logic``,
  ``motor_power``, ``phase``, ``ground``; ``missing`` marks an unmapped
  required pin (drawn dashed red). Motor power always comes from a supply node.

**Stub (P7-T1):** answers 501 until P7-T16 lands.
"""

from __future__ import annotations

from fastapi import APIRouter, HTTPException

router = APIRouter(prefix="/api/editor/hardware", tags=["editor"])
TASK = "P7-T16"


@router.post("/wiring")
def wiring() -> None:
    raise HTTPException(
        501, f"the wiring diagram isn't available in this version yet: it comes with {TASK}"
    )
