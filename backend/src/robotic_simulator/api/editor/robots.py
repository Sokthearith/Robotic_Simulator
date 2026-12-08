"""The robot editor's drafts and saved robots (📋 P6-T6; ADR-0016, ADR-0019).

- ``POST /api/editor/validate``: body ``{"robot": EditorDraft}`` →
  ``{"problems": [EditorProblem, …]}`` (empty when the draft loads).
- ``POST /api/editor/preview``: body ``{"robot": EditorDraft, "q": [...]}``
  (``q`` optional, SI, the home pose by default) → ``EditorPreview``: each
  link's frame and each joint's origin and axis, computed here, never in
  the browser (ADR-0001).
- ``PUT /api/editor/robots/{name}``: body ``{"robot": EditorDraft}``, saved as
  ``<user folder>/robots/<name>.yaml``; ``DELETE`` removes it. Only user
  robots (ROBOT_DESCRIPTION.md §13).

Types: ``frontend/src/api/messages.ts``. Every route answers 501 until P6-T6.
"""

from __future__ import annotations

from fastapi import APIRouter

from robotic_simulator.api.editor._stub import not_built

router = APIRouter(prefix="/api/editor", tags=["editor"])
TASK = "P6-T6 (the editor backend)"


@router.post("/validate")
def validate() -> None:
    not_built("checking a draft robot", TASK)


@router.post("/preview")
def preview() -> None:
    not_built("the preview of a draft robot", TASK)


@router.put("/robots/{name}")
def save(name: str) -> None:
    not_built("saving a robot", TASK)


@router.delete("/robots/{name}")
def delete(name: str) -> None:
    not_built("deleting a robot", TASK)
