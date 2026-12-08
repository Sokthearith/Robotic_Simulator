"""The per-joint hardware setup (📋 P6-T9; ADR-0019).

- ``GET /api/editor/hardware/catalog`` → ``HardwareCatalogJson``: boards,
  links, CAN back ends, drivers and encoders, as data (the frontend never
  names a board).
- ``POST /api/editor/hardware/check``: body ``{"profile": {...}}`` (a hardware
  profile as JSON, its ``board`` blocks included) → ``{"problems": [PinProblem, …]}``.
- ``PUT /api/editor/profiles/{name}``: body ``{"profile": {...}}``, saved as
  ``<user folder>/profiles/<name>.yaml``.
- ``POST /api/editor/hardware/sketch``: body ``{"profile": {...}}`` →
  ``SketchJson``, an Arduino sketch with the simple API (ADR-0015).

Every route answers 501 until P6-T9.
"""

from __future__ import annotations

from fastapi import APIRouter

from robotic_simulator.api.editor._stub import not_built

router = APIRouter(prefix="/api/editor", tags=["editor"])
TASK = "P6-T9 (the hardware catalog)"


@router.get("/hardware/catalog")
def catalog() -> None:
    not_built("the hardware catalog", TASK)


@router.post("/hardware/check")
def check() -> None:
    not_built("checking pins", TASK)


@router.put("/profiles/{name}")
def save_profile(name: str) -> None:
    not_built("saving a hardware profile", TASK)


@router.post("/hardware/sketch")
def sketch() -> None:
    not_built("generating a sketch", TASK)
