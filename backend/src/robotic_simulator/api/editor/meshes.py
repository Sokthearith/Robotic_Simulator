"""A robot's GLB meshes (📋 P6-T5; ADR-0018).

- ``GET /api/robots/{name}/meshes/{path}``: a ``.glb`` file under the robot's
  ``meshes/`` folder (``model/gltf-binary``). ``..`` and absolute paths are
  refused (404).

Answers 501 until P6-T5.
"""

from __future__ import annotations

from fastapi import APIRouter

from robotic_simulator.api.editor._stub import not_built

router = APIRouter(prefix="/api/robots", tags=["editor"])
TASK = "P6-T5 (GLB meshes)"


@router.get("/{name}/meshes/{path:path}")
def mesh(name: str, path: str) -> None:
    not_built("serving robot meshes", TASK)
