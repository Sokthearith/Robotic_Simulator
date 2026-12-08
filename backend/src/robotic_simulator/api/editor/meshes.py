"""A robot's GLB meshes (P6-T5; ADR-0018, ROBOT_DESCRIPTION.md §3).

- ``GET /api/robots/{name}/meshes/{path}``: the file ``meshes/{path}`` next to
  the robot's file, as ``model/gltf-binary``. A mesh shape's ``uri`` is
  ``meshes/{path}``, so the viewer asks for exactly that.

Only ``.glb`` files inside that ``meshes/`` folder are served: ``..``, an
absolute path, a backslash, a drive, or a link that leads outside answer 404,
like a file that isn't there. The robot name must be one the catalog knows.
"""

from __future__ import annotations

from pathlib import Path

from fastapi import APIRouter, HTTPException, Request
from fastapi.responses import FileResponse

router = APIRouter(prefix="/api/robots", tags=["editor"])
GLB_TYPE = "model/gltf-binary"


def mesh_file(robot_file: Path, path: str) -> Path | None:
    """The mesh file ``path`` names in the ``meshes/`` folder next to ``robot_file``,
    or ``None`` if ``path`` isn't a ``.glb`` there."""
    parts = path.split("/")
    if (
        not path.lower().endswith(".glb")
        or "\\" in path
        or ":" in path
        or "\0" in path
        or any(part in ("", ".", "..") for part in parts)
    ):
        return None
    folder = (robot_file.parent / "meshes").resolve()
    target = (folder / path).resolve()  # follows links: one leading outside is refused next
    if not target.is_relative_to(folder) or not target.is_file():
        return None
    return target


@router.get("/{name}/meshes/{path:path}", response_class=FileResponse)
def mesh(name: str, path: str, request: Request) -> FileResponse:
    robot_file = request.app.state.catalog.path(name)
    if robot_file is None:
        raise HTTPException(404, f"there is no robot '{name}'")
    target = mesh_file(robot_file, path)
    if target is None:
        raise HTTPException(
            404,
            f"robot '{name}' has no mesh meshes/{path}: a mesh is a .glb file in the"
            " meshes folder next to the robot file",
        )
    return FileResponse(target, media_type=GLB_TYPE, headers={"Cache-Control": "no-cache"})
