"""CAD parts -> one GLB per link and colour, placed in the link frames (ADR-0032).

The robot editor reads a STEP assembly in the browser (``occt-import-js``)
and posts each part's triangles with the link the user assigned it to. This
module does the rest, as pure functions on data:

1. **CAD frame -> robot base frame.** The points are in the CAD file's units
   (``mm``, ``m`` or ``in``) and up axis (Z-up, or Y-up: ``(x, y, z)`` ->
   ``(x, -z, y)``), then moved by ``offset`` (metres, base frame).
2. **Base frame -> link frame.** The CAD is modelled in the robot's zero pose,
   so each point goes through the inverse of its link's zero-pose frame. The
   frames are given (``link_frames``, relative to the base link): the caller
   computes them with the backend's forward kinematics (ADR-0001).
3. **GLB.** A link's parts are merged, one file per colour
   (``glb.glb_from_triangles``, Y-up: ``mesh_convert.zup_to_yup``), named
   ``meshes/<robot>/cad_<link>_<hash>.glb`` (the hash of the bytes, so a new
   import never shows a cached old file).
4. **Robot file.** The link's visuals become ``mesh`` visuals (visual only);
   the old ones stay only with ``keep_shapes``. Earlier CAD meshes of that
   link always go. A link left with no collision shape gets a bounding
   ``capsule`` (``mesh_convert.bounding_capsule``), which needs
   ``robot-description/0.2``.

Limits (in the spirit of ADR-0021): ``MAX_TRIANGLES`` in all, ``MAX_GLB_BYTES``
of GLB files in all. Every problem raises ``CadError`` in plain words.
"""

from __future__ import annotations

import base64
import binascii
import copy
import hashlib
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from typing import Any, Literal

import numpy as np

from robotic_simulator.model import mesh_convert
from robotic_simulator.model.glb import glb_from_triangles
from robotic_simulator.model.schema import SCHEMA_ID_V2

Unit = Literal["mm", "m", "in"]
Up = Literal["z", "y"]

UNIT_METRES: dict[str, float] = {"mm": 0.001, "m": 1.0, "in": 0.0254}
MAX_TRIANGLES = 600_000
"""Triangles in one import, all parts together (about 50 MB of GLB)."""
MAX_GLB_BYTES = 50 * 1024 * 1024
"""GLB bytes written by one import (ADR-0021's 50 MB per import)."""
MAX_PARTS = 2000
CAPSULE_NAME = "CAD bounding capsule"
GLB_GENERATOR = "Robotic_Simulator model/cad_attach.py"
DEFAULT_COLOR = (0.58, 0.64, 0.72)


class CadError(ValueError):
    """A CAD import that can't be done. The message says why in plain words."""


@dataclass(frozen=True)
class CadFrame:
    """How the CAD file's axes and units map onto the robot's base frame."""

    unit: Unit = "mm"
    up: Up = "z"
    offset: tuple[float, float, float] = (0.0, 0.0, 0.0)
    """Metres, in the base frame: added after the unit and up-axis change."""

    def to_base(self, points: np.ndarray) -> np.ndarray:
        """CAD points ``(n, 3)`` -> base-frame points in metres."""
        p = np.asarray(points, dtype=np.float64).reshape(-1, 3) * UNIT_METRES[self.unit]
        if self.up == "y":
            p = np.stack((p[:, 0], -p[:, 2], p[:, 1]), axis=-1)
        return p + np.asarray(self.offset, dtype=np.float64)


@dataclass(frozen=True)
class CadPart:
    """One CAD part: indexed triangles in the CAD frame, and the link it rides on."""

    name: str
    link: str
    positions: np.ndarray
    """(n, 3) points, CAD units and axes."""
    triangles: np.ndarray
    """(m, 3) indices into ``positions``."""
    color: tuple[float, float, float] | None = None
    """Linear RGB 0..1 from the STEP file, or None."""


@dataclass(frozen=True)
class CadResult:
    robot: dict[str, Any]
    """The robot file (as a dict) with the CAD meshes as its links' visuals."""
    meshes: dict[str, bytes] = field(default_factory=dict)
    """GLB files by uri (``meshes/<robot>/cad_<link>_<hash>.glb``)."""
    warnings: list[str] = field(default_factory=list)


# ---------------------------------------------------------------------------
# The request's JSON -> parts and frame
# ---------------------------------------------------------------------------
def _number_list(value: Any, what: str) -> list[float]:
    if not isinstance(value, list) or len(value) != 3:
        raise CadError(f"{what} must be three numbers")
    out = []
    for v in value:
        if isinstance(v, bool) or not isinstance(v, int | float) or not math.isfinite(v):
            raise CadError(f"{what} must be three finite numbers")
        out.append(float(v))
    return out


def parse_frame(raw: Any) -> CadFrame:
    """``{"unit": "mm"|"m"|"in", "up": "z"|"y", "offset": [x, y, z] (m)}``, all optional."""
    if raw is None:
        return CadFrame()
    if not isinstance(raw, dict):
        raise CadError("'frame' must be an object: {unit, up, offset}")
    unit = raw.get("unit", "mm")
    if unit not in UNIT_METRES:
        raise CadError(f"the CAD unit must be mm, m or in, not {unit!r}")
    up = raw.get("up", "z")
    if up not in ("z", "y"):
        raise CadError(f"the CAD up axis must be z or y, not {up!r}")
    offset = _number_list(raw.get("offset", [0, 0, 0]), "the offset")
    return CadFrame(unit=unit, up=up, offset=(offset[0], offset[1], offset[2]))


def _array(value: Any, dtype: str, what: str) -> np.ndarray:
    """Base64 little-endian bytes, or a JSON list of numbers."""
    if isinstance(value, str):
        try:
            data = base64.b64decode(value, validate=True)
        except (binascii.Error, ValueError):
            raise CadError(f"{what} is not base64 text") from None
        size = np.dtype(dtype).itemsize
        if len(data) % size:
            raise CadError(f"{what} is not a whole number of {size}-byte values")
        return np.frombuffer(data, dtype=dtype)
    if isinstance(value, list):
        try:
            return np.asarray(value, dtype=dtype)
        except (TypeError, ValueError):
            raise CadError(f"{what} must be a list of numbers") from None
    raise CadError(f"{what} must be base64 text or a list of numbers")


def parse_parts(raw: Any) -> list[CadPart]:
    """The request's ``parts``: ``[{name, link, positions, indices, color?}]``.

    ``positions`` are float32 (base64, little-endian) or numbers, three per
    point; ``indices`` uint32 (base64) or integers, three per triangle;
    ``color`` is ``[r, g, b]`` (0..1) or null.
    """
    if not isinstance(raw, list):
        raise CadError("'parts' must be a list of parts")
    if not raw:
        raise CadError("nothing is assigned: pick a link for at least one part")
    if len(raw) > MAX_PARTS:
        raise CadError(f"{len(raw)} parts: up to {MAX_PARTS} in one import")
    parts: list[CadPart] = []
    total = 0
    for i, item in enumerate(raw):
        if not isinstance(item, dict):
            raise CadError(f"part #{i + 1} must be an object")
        name = str(item.get("name") or f"part {i + 1}")
        link = item.get("link")
        if not isinstance(link, str) or not link:
            raise CadError(f"part '{name}' has no link: pick one, or leave the part out")
        positions = _array(item.get("positions"), "<f4", f"part '{name}': positions")
        indices = _array(item.get("indices"), "<u4", f"part '{name}': indices")
        if len(positions) % 3 or len(indices) % 3:
            raise CadError(f"part '{name}': positions and indices come in threes")
        points = positions.astype(np.float64).reshape(-1, 3)
        triangles = indices.astype(np.int64).reshape(-1, 3)
        if not len(triangles):
            raise CadError(f"part '{name}' has no triangles")
        if not np.all(np.isfinite(points)):
            raise CadError(f"part '{name}' has a point that is not a finite number")
        if triangles.max() >= len(points):
            raise CadError(f"part '{name}': a triangle names a point that doesn't exist")
        total += len(triangles)
        if total > MAX_TRIANGLES:
            raise CadError(
                f"the parts have more than {MAX_TRIANGLES:,} triangles: leave out small parts"
                " (screws, nuts) or export the STEP with a coarser mesh"
            )
        color = item.get("color")
        rgb: tuple[float, float, float] | None = None
        if color is not None:
            values = _number_list(color, f"part '{name}': color")
            rgb = (
                min(max(values[0], 0.0), 1.0),
                min(max(values[1], 0.0), 1.0),
                min(max(values[2], 0.0), 1.0),
            )
        parts.append(CadPart(name, link, points, triangles, rgb))
    return parts


# ---------------------------------------------------------------------------
# Placing the parts
# ---------------------------------------------------------------------------
def zero_pose_frames(world: Mapping[str, np.ndarray], base_link: str) -> dict[str, np.ndarray]:
    """Link frames relative to the base link: ``inv(T_base) · T_link`` for each link."""
    inverse_base = np.linalg.inv(np.asarray(world[base_link], dtype=np.float64))
    return {name: inverse_base @ np.asarray(t, dtype=np.float64) for name, t in world.items()}


def _to_link(points: np.ndarray, frame: np.ndarray) -> np.ndarray:
    """Base-frame points -> the frame ``frame`` (4x4, base frame) as local points."""
    rotation, origin = frame[:3, :3], frame[:3, 3]
    return (points - origin) @ rotation  # R^T · (p - o), row by row


def _stem(text: str) -> str:
    return mesh_convert.stem(text.replace(".", "_"))


def _has_collision(link: Mapping[str, Any]) -> bool:
    if link.get("collisions"):
        return True
    return any(
        isinstance(v, dict) and v.get("collide", True) and v.get("shape") not in ("mesh", "part")
        for v in link.get("visuals") or []
    )


def _is_cad_mesh(shape: Any, prefix: str) -> bool:
    return (
        isinstance(shape, dict)
        and shape.get("shape") == "mesh"
        and str(shape.get("uri", "")).startswith(prefix)
    )


def _label(names: Sequence[str]) -> str:
    if len(names) == 1:
        return f"CAD: {names[0]}"
    shown = ", ".join(names[:3])
    return f"CAD: {shown}" + (f" and {len(names) - 3} more" if len(names) > 3 else "")


def attach_cad(
    robot: Mapping[str, Any],
    link_frames: Mapping[str, np.ndarray],
    parts: Sequence[CadPart],
    frame: CadFrame = CadFrame(),
    *,
    keep_shapes: bool = False,
) -> CadResult:
    """Put ``parts`` on their links of ``robot`` (a robot file as a dict).

    ``link_frames`` are the zero-pose link frames relative to the base link
    (``zero_pose_frames``). Returns a new robot dict (the input is not
    changed), the GLB files by uri and warnings.
    """
    name = str(robot.get("name") or "robot")
    out: dict[str, Any] = copy.deepcopy(dict(robot))
    links = out.get("links")
    if not isinstance(links, list):
        raise CadError("the robot has no links")
    by_name = {str(link.get("name")): link for link in links if isinstance(link, dict)}
    if not parts:
        raise CadError("nothing is assigned: pick a link for at least one part")
    for part in parts:
        if part.link not in by_name:
            known = ", ".join(by_name) or "none"
            raise CadError(
                f"part '{part.name}' is assigned to link '{part.link}', which robot '{name}'"
                f" doesn't have (its links: {known})"
            )
        if part.link not in link_frames:
            raise CadError(f"link '{part.link}' has no frame: is it connected to the base?")

    # Every part in its link's frame, grouped by link, then by colour (in order).
    grouped: dict[str, dict[tuple[float, float, float] | None, list[CadPart]]] = {}
    for part in parts:
        grouped.setdefault(part.link, {}).setdefault(part.color, []).append(part)

    prefix = f"meshes/{name}/cad_"
    meshes: dict[str, bytes] = {}
    warnings: list[str] = []
    total_bytes = 0
    need_v2 = False
    for link_name, by_colour in grouped.items():
        link = by_name[link_name]
        link_frame = np.asarray(link_frames[link_name], dtype=np.float64)
        old_visuals = [v for v in link.get("visuals") or [] if not _is_cad_mesh(v, prefix)]
        old_material = next(
            (v["material"] for v in old_visuals if isinstance(v, dict) and v.get("material")),
            None,
        )
        new_visuals: list[dict[str, Any]] = []
        points_in_link: list[np.ndarray] = []
        for colour, group in by_colour.items():
            triangles = []
            for part in group:
                local = _to_link(frame.to_base(part.positions), link_frame)
                triangles.append(local[part.triangles])
                points_in_link.append(local)
            tri = np.concatenate(triangles)
            data = glb_from_triangles(
                mesh_convert.zup_to_yup(tri),
                f"{link_name} CAD",
                colour if colour is not None else DEFAULT_COLOR,
                generator=GLB_GENERATOR,
            )
            total_bytes += len(data)
            if total_bytes > MAX_GLB_BYTES:
                raise CadError(
                    f"the meshes would be more than {MAX_GLB_BYTES // (1024 * 1024)} MB: leave"
                    " out small parts or export the STEP with a coarser mesh"
                )
            digest = hashlib.sha256(data).hexdigest()[:10]
            uri = f"{prefix}{_stem(link_name)}_{digest}.glb"
            meshes[uri] = data
            shape: dict[str, Any] = {
                "name": _label([p.name for p in group]),
                "shape": "mesh",
                "uri": uri,
                "collide": False,
            }
            if colour is None and old_material is not None:
                shape["material"] = old_material
            new_visuals.append(shape)
        link["visuals"] = (old_visuals if keep_shapes else []) + new_visuals
        collisions = [
            c
            for c in link.get("collisions") or []
            if not (isinstance(c, dict) and c.get("name") == CAPSULE_NAME)
        ]
        if collisions:
            link["collisions"] = collisions
        else:
            link.pop("collisions", None)
        if not _has_collision(link):
            capsule = mesh_convert.bounding_capsule(np.concatenate(points_in_link))
            link["collisions"] = [
                {
                    "shape": "capsule",
                    "name": CAPSULE_NAME,
                    "radius": round(capsule.radius, 6),
                    "length": round(capsule.length, 6),
                    "origin": {
                        "xyz": [round(v, 6) for v in capsule.xyz],
                        "rpy": [round(v, 6) for v in capsule.rpy],
                    },
                }
            ]
            need_v2 = True
            warnings.append(
                f"link '{link_name}' had no collision shape: a capsule around its CAD parts"
                f" (radius {capsule.radius * 1000:.0f} mm, length {capsule.length * 1000:.0f} mm)"
                " stands in for it in collision checks"
            )
    if need_v2 and out.get("schema") != SCHEMA_ID_V2:
        out["schema"] = SCHEMA_ID_V2
        warnings.append("the robot file is now robot-description/0.2 (collision capsules need it)")
    return CadResult(robot=out, meshes=meshes, warnings=warnings)
