"""The robot builder's backend (Phase 7, ADR-0023, P7-T12).

- ``GET  /api/editor/builder/catalog``: the templates, modules, end effectors,
  bases, link and linear styles and paint schemes the builder offers (data:
  the builder names no robot type).
- ``POST /api/editor/builder/parts`` ``{robot: <draft>}``: the draft with its
  ``part`` visuals and fitted ``capsule`` collisions generated in link frames,
  and its design warnings: ``{robot, warnings: [{path, message}]}``.
- ``POST /api/editor/builder/import-v74`` ``{builder: <v7.4 builder JSON>}``:
  a ``robot-description/0.2`` draft, ``{robot, warnings}``.

**Stub (P7-T1):** every route answers 501 until P7-T12 lands.
"""

from __future__ import annotations

from fastapi import APIRouter, HTTPException

router = APIRouter(prefix="/api/editor/builder", tags=["editor"])
TASK = "P7-T12"


def _not_yet(what: str) -> HTTPException:
    return HTTPException(501, f"{what} isn't available in this version yet: it comes with {TASK}")


@router.get("/catalog")
def catalog() -> None:
    raise _not_yet("the builder catalog")


@router.post("/parts")
def parts() -> None:
    raise _not_yet("generating a draft's parts")


@router.post("/import-v74")
def import_v74() -> None:
    raise _not_yet("importing a v7.4 builder file")
