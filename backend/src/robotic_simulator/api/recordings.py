"""``GET /api/recordings/{id}.csv``: a telemetry recording as CSV (ADR-0012).

The browser learns recording ids from ``hw.recording`` and ``hw.step_result``
replies; there is no list endpoint. The CSV format is ADR-0012's, written by
``telemetry/csv.py``: a ``#`` header block (device, fw, robot, mapping, gains,
rate, start time), then one row per frame and joint,
``t,joint,channel,pos,vel,cur,err,out,target``, in SI units, empty cells for
fields the device doesn't stream.

The recorder is the ``DeviceManager``'s (``request.app.state.hardware``,
attribute ``recorder``, wired by P5-T6). Answers:

- ``200`` ``text/csv`` (as a download named ``{id}.csv``) for a kept recording;
- ``404`` with a plain ``detail`` for an id the recorder doesn't have (never
  made, or dropped as the 21st). A backend without a recorder answers ``404``
  too: it can't have handed out any id, so every id is unknown there, and the
  browser has one failure to handle, not two.

The recording is looked up on the event loop (where the recorder lives); the
CSV text is written in a worker thread (a recording is immutable once kept),
so a long one doesn't hold up telemetry.
"""

from __future__ import annotations

from fastapi import APIRouter, HTTPException, Request
from fastapi.responses import Response
from starlette.concurrency import run_in_threadpool

from robotic_simulator.telemetry.csv import write_csv

router = APIRouter()


@router.get("/api/recordings/{recording_id}.csv")
async def get_recording_csv(recording_id: str, request: Request) -> Response:
    """The recording as ``text/csv``; 404 for an unknown id."""
    recorder = getattr(getattr(request.app.state, "hardware", None), "recorder", None)
    recording = recorder.get(recording_id) if recorder is not None else None
    if recording is None:
        raise HTTPException(
            404,
            f"no recording '{recording_id}': it was never made, or it was dropped "
            "(the backend keeps the last 20)",
        )
    text = await run_in_threadpool(write_csv, recording)
    return Response(
        text,
        media_type="text/csv; charset=utf-8",
        headers={"Content-Disposition": f'attachment; filename="{recording.id}.csv"'},
    )
