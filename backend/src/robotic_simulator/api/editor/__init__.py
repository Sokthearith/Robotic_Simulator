"""The robot editor's REST API (Phase 6, ADR-0016, ADR-0019).

One router for ``api/app.py`` (included since P5-T1, so Phase 6 never edits
that file), made of one router per task's file:

- ``robots.py``: drafts and saved robots, ``/api/editor/…`` (P6-T6)
- ``urdf.py``: URDF import and export, ``/api/editor/urdf/…`` (P6-T6)
- ``meshes.py``: ``/api/robots/{name}/meshes/…`` (P6-T5)
- ``hardware.py``: catalog, pin checks, profiles, sketch (P6-T9)

Until its task lands, each route answers 501 with the task's name.
"""

from __future__ import annotations

from fastapi import APIRouter

from robotic_simulator.api.editor import hardware, meshes, robots, urdf

router = APIRouter()
for part in (robots, urdf, meshes, hardware):
    router.include_router(part.router)

__all__ = ["router"]
