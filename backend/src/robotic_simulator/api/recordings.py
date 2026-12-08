"""``GET /api/recordings/{id}.csv``: a telemetry recording as CSV (ADR-0012).

The browser learns recording ids from ``hw.recording`` and ``hw.step_result``
replies; there is no list endpoint. The CSV format is ADR-0012's: a ``#``
header block (device, fw, robot, mapping, gains, rate, start time), then one
row per frame and joint, ``t,joint,channel,pos,vel,cur,err,out,target``, in SI
units, empty cells for fields the device doesn't stream.

The recorder is the ``DeviceManager``'s (``request.app.state.hardware``,
attribute ``recorder``, added by P5-T6). P5-T5 writes the body; until then the
route answers 501.
"""

from __future__ import annotations

from fastapi import APIRouter
from fastapi.responses import JSONResponse

router = APIRouter()


@router.get("/api/recordings/{recording_id}.csv")
def get_recording_csv(recording_id: str) -> JSONResponse:
    """The recording as ``text/csv`` (P5-T5); 404 for an unknown id."""
    return JSONResponse(
        {"detail": f"recordings aren't available yet (P5-T5); asked for '{recording_id}'"},
        status_code=501,
    )
