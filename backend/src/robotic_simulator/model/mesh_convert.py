"""STL (binary and ASCII) and OBJ meshes -> GLB, in pure Python (ADR-0021).

The URDF import converts the mesh files it is given; the viewer loads GLB
only. A URDF mesh is in its link's frame (Z-up, the file's units times the
URDF ``scale``), while glTF is Y-up and the viewer turns every GLB by +90°
about X at load. So the converter writes each point ``(x, y, z)`` as glTF
``(x, z, -y)``: once loaded, the mesh sits in the link frame as the URDF says.

Only the geometry is read: STL triangles; OBJ ``v`` and ``f`` lines
(polygons are fanned into triangles, negative indices count from the end).
Colours, textures, normals and materials in the file are ignored: the robot
file's material colours the mesh.

``bounding_capsule`` fits a capsule around a mesh's points: the collision
stand-in for a mesh link that has no collision shape (meshes never collide).

Pure functions on bytes; nothing is read from disk. Every problem raises
``MeshError`` with plain words naming the file.
"""

from __future__ import annotations

import math
import re
import struct
from dataclasses import dataclass

import numpy as np

from robotic_simulator.model.glb import glb_from_triangles

MAX_MESH_BYTES = 5 * 1024 * 1024
"""The largest mesh file converted (ADR-0021)."""
MAX_TRIANGLES = 1_000_000


class MeshError(ValueError):
    """A mesh file that can't be converted. The message names the file."""


def mesh_triangles(name: str, data: bytes) -> np.ndarray:
    """The ``(n, 3, 3)`` triangle corners of an STL or OBJ file, in the file's own frame."""
    if len(data) > MAX_MESH_BYTES:
        raise MeshError(
            f"mesh '{name}' is {len(data) / 1e6:.1f} MB; meshes up to"
            f" {MAX_MESH_BYTES // (1024 * 1024)} MB are converted (simplify it in a CAD tool)"
        )
    lower = name.lower()
    if lower.endswith(".stl"):
        tri = parse_stl(name, data)
    elif lower.endswith(".obj"):
        tri = parse_obj(name, data)
    else:
        raise MeshError(f"mesh '{name}' is not an STL or OBJ file")
    if not len(tri):
        raise MeshError(f"mesh '{name}' has no triangles")
    if not np.all(np.isfinite(tri)):
        raise MeshError(f"mesh '{name}' has a point that is not a finite number")
    return tri


def convert_to_glb(name: str, data: bytes) -> tuple[bytes, np.ndarray]:
    """An STL or OBJ file as GLB bytes, and its points (link frame, before scale)."""
    tri = mesh_triangles(name, data)
    return glb_from_triangles(zup_to_yup(tri), stem(name)), tri.reshape(-1, 3)


def zup_to_yup(points: np.ndarray) -> np.ndarray:
    """Link-frame (Z-up) points -> glTF (Y-up): ``(x, y, z)`` -> ``(x, z, -y)``."""
    p = np.asarray(points, dtype=np.float64)
    return np.stack((p[..., 0], p[..., 2], -p[..., 1]), axis=-1)


def stem(name: str) -> str:
    """``package://arm/meshes/Link 1.STL`` -> ``link_1``: a safe file stem."""
    base = re.split(r"[\\/]", name)[-1]
    base = base.rsplit(".", 1)[0] if "." in base else base
    clean = re.sub(r"[^a-z0-9_-]+", "_", base.lower()).strip("_-")
    return clean or "mesh"


# ---------------------------------------------------------------------------
# STL
# ---------------------------------------------------------------------------
def parse_stl(name: str, data: bytes) -> np.ndarray:
    """Binary STL when the size matches its triangle count, else ASCII STL."""
    if len(data) >= 84:
        (count,) = struct.unpack_from("<I", data, 80)
        if len(data) == 84 + 50 * count:
            if count > MAX_TRIANGLES:
                raise MeshError(f"mesh '{name}' has {count} triangles; up to {MAX_TRIANGLES}")
            records = np.frombuffer(
                data,
                dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")]),
                count=count,
                offset=84,
            )
            return records["v"].astype(np.float64)
    try:
        text = data.decode("ascii")
    except UnicodeDecodeError:
        text = ""
    if not text.lstrip().lower().startswith("solid"):
        raise MeshError(
            f"mesh '{name}' is not an STL file: as binary STL its size doesn't match its"
            " triangle count, and as text STL it doesn't start with 'solid'"
        )
    numbers = re.findall(r"^\s*vertex\s+(\S+)\s+(\S+)\s+(\S+)", text, re.MULTILINE | re.IGNORECASE)
    if len(numbers) % 3:
        raise MeshError(f"mesh '{name}': a facet doesn't have 3 vertices")
    if len(numbers) // 3 > MAX_TRIANGLES:
        raise MeshError(f"mesh '{name}' has more than {MAX_TRIANGLES} triangles")
    try:
        points = np.array(numbers, dtype=np.float64)
    except ValueError:
        raise MeshError(f"mesh '{name}': a vertex is not three numbers") from None
    return points.reshape(-1, 3, 3)


# ---------------------------------------------------------------------------
# OBJ
# ---------------------------------------------------------------------------
def parse_obj(name: str, data: bytes) -> np.ndarray:
    """Wavefront OBJ: ``v x y z`` and ``f a b c ...`` (``a``, ``a/t``, ``a/t/n``, ``a//n``)."""
    text = data.decode("utf-8", errors="replace")
    vertices: list[tuple[float, float, float]] = []
    faces: list[int] = []
    for number, line in enumerate(text.splitlines(), 1):
        words = line.split()
        if not words:
            continue
        if words[0] == "v":
            try:
                x, y, z = (float(w) for w in words[1:4])
            except ValueError:
                raise MeshError(f"mesh '{name}', line {number}: 'v' needs three numbers") from None
            vertices.append((x, y, z))
        elif words[0] == "f":
            corners = []
            for word in words[1:]:
                try:
                    k = int(word.split("/")[0])
                except ValueError:
                    raise MeshError(
                        f"mesh '{name}', line {number}: '{word}' is not a vertex number"
                    ) from None
                k = k - 1 if k > 0 else len(vertices) + k
                if not 0 <= k < len(vertices):
                    raise MeshError(
                        f"mesh '{name}', line {number}: vertex {word} doesn't exist"
                        f" ({len(vertices)} so far)"
                    )
                corners.append(k)
            for i in range(1, len(corners) - 1):  # a fan
                faces += (corners[0], corners[i], corners[i + 1])
            if len(faces) // 3 > MAX_TRIANGLES:
                raise MeshError(f"mesh '{name}' has more than {MAX_TRIANGLES} triangles")
    if not faces:
        return np.zeros((0, 3, 3))
    return np.asarray(vertices, dtype=np.float64)[np.asarray(faces)].reshape(-1, 3, 3)


# ---------------------------------------------------------------------------
# A bounding capsule
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class FittedCapsule:
    """A capsule along local Z at ``xyz`` turned by ``rpy`` (URDF), holding every point."""

    radius: float
    length: float
    xyz: tuple[float, float, float]
    rpy: tuple[float, float, float]


# rpy that turns local Z onto each axis: X (a quarter turn about Y), Y (about -X), Z.
_TURN_ONTO = {0: (0.0, math.pi / 2, 0.0), 1: (-math.pi / 2, 0.0, 0.0), 2: (0.0, 0.0, 0.0)}


def bounding_capsule(points: np.ndarray) -> FittedCapsule:
    """A capsule around ``points`` ((n, 3), one frame): along the longest side of
    their box, through its middle, as thin and then as short as holds them all."""
    p = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    lo, hi = p.min(axis=0), p.max(axis=0)
    centre = (lo + hi) / 2
    axis = int(np.argmax(hi - lo))
    others = [k for k in range(3) if k != axis]
    rel = p - centre
    radial2 = rel[:, others[0]] ** 2 + rel[:, others[1]] ** 2
    radius = max(float(np.sqrt(radial2.max())), 1e-4)
    along = np.abs(rel[:, axis])
    half = float(np.max(along - np.sqrt(np.maximum(radius**2 - radial2, 0.0))))
    xyz = tuple(float(v) for v in centre)
    return FittedCapsule(radius, max(2 * half, 0.0), xyz, _TURN_ONTO[axis])  # type: ignore[arg-type]
