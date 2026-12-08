"""The robot editor's REST API (Phase 6, ADR-0016, ADR-0019).

One router for ``api/app.py`` (included since P5-T1, so Phase 6 never edits
that file), made of one router per task's file:

- ``robots.py``: drafts and saved robots, ``/api/editor/…`` (P6-T6)
- ``urdf.py``: URDF import and export, ``/api/editor/urdf/…`` (P6-T6)
- ``meshes.py``: ``/api/robots/{name}/meshes/…`` (P6-T5)
- ``hardware.py``: catalog, pin checks, profiles, sketch (P6-T9)

Phase 7 (P7-T1) adds, each a stub until its task lands:

- ``builder.py``: ``/api/editor/builder/{catalog,parts,import-v74}`` (P7-T12)
- ``drafts.py``: ``PUT /api/editor/drafts/{name}`` (P7-T12)
- ``stats.py``: ``POST /api/editor/stats`` (P7-T12)
- ``wiring.py``: ``POST /api/editor/hardware/wiring`` (P7-T16)

Until its task lands, each route answers 501 with the task's name.
"""

from __future__ import annotations

from fastapi import APIRouter

from robotic_simulator.api.editor import (
    builder,
    drafts,
    hardware,
    meshes,
    robots,
    stats,
    urdf,
    wiring,
)

router = APIRouter()
for part in (robots, urdf, meshes, hardware, builder, drafts, stats, wiring):
    router.include_router(part.router)

__all__ = ["router"]
