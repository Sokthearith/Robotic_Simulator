"""The answer of a Phase 6 route that isn't built yet (P6-T1)."""

from __future__ import annotations

from typing import NoReturn

from fastapi import HTTPException


def not_built(what: str, task: str) -> NoReturn:
    """HTTP 501, in plain words: which task builds the route (docs/PLAN-phase-6.md)."""
    raise HTTPException(
        status_code=501,
        detail=f"{what} isn't built yet: it comes with {task} (docs/PLAN-phase-6.md)",
    )
