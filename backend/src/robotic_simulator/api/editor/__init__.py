"""The robot editor's REST API (Phase 6, ADR-0016, ADR-0019), under ``/api/editor/``.

Empty until P6-T1, which adds ``robots.py``, ``urdf.py``, ``meshes.py`` and
``hardware.py`` (each a router) and includes them here. Already included in
``api/app.py`` (P5-T1), so Phase 6 never edits that file.
"""

from __future__ import annotations

from fastapi import APIRouter

router = APIRouter()

__all__ = ["router"]
