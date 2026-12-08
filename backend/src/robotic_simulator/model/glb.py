"""Write binary glTF 2.0 (GLB) files in pure Python: one mesh, one node, one material.

A GLB is a 12-byte header, a JSON chunk (the scene, one mesh, its accessors)
and a BIN chunk (positions, normals, indices). glTF is **Y-up**, in metres;
the viewer turns every file to our Z-up once, at load (ADR-0018), so callers
give Y-up positions (``mesh_convert.zup_to_yup`` turns link-frame points).

Used by ``model/mesh_convert.py`` (STL and OBJ imports, ADR-0021) and by
``tools/make_glb.py`` (the demo meshes). Output is deterministic: the same
bytes for the same input.
"""

from __future__ import annotations

import json
import math
import struct
from collections.abc import Sequence

import numpy as np

Vec3 = tuple[float, float, float]
GENERATOR = "Robotic_Simulator tools/make_glb.py"
"""The ``asset.generator`` of the demo files (kept, so they stay byte for byte)."""


class MeshData:
    """Triangles with flat (per-face) normals."""

    def __init__(self) -> None:
        self.positions: list[Vec3] = []
        self.normals: list[Vec3] = []
        self.indices: list[int] = []

    def triangle(self, a: Vec3, b: Vec3, c: Vec3) -> None:
        u = [b[i] - a[i] for i in range(3)]
        v = [c[i] - a[i] for i in range(3)]
        n = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
        length = math.sqrt(sum(x * x for x in n)) or 1.0
        normal = (n[0] / length, n[1] / length, n[2] / length)
        for p in (a, b, c):
            self.indices.append(len(self.positions))
            self.positions.append(p)
            self.normals.append(normal)

    def quad(self, a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> None:
        self.triangle(a, b, c)
        self.triangle(a, c, d)


def _pad(data: bytes, fill: bytes) -> bytes:
    return data + fill * (-len(data) % 4)


def glb_bytes(mesh: MeshData, name: str, color: Sequence[float] = (0.58, 0.64, 0.72)) -> bytes:
    """One mesh, one node, one material: a complete GLB file."""
    count = len(mesh.positions)
    positions = b"".join(struct.pack("<3f", *p) for p in mesh.positions)
    normals = b"".join(struct.pack("<3f", *n) for n in mesh.normals)
    index_format = "<H" if count < 65536 else "<I"
    indices = b"".join(struct.pack(index_format, i) for i in mesh.indices)
    lo = [min(p[i] for p in mesh.positions) for i in range(3)]
    hi = [max(p[i] for p in mesh.positions) for i in range(3)]
    return _assemble(positions, normals, indices, count, len(mesh.indices), lo, hi, name, color)


def glb_from_triangles(
    triangles: np.ndarray,
    name: str,
    color: Sequence[float] = (0.58, 0.64, 0.72),
    generator: str = "Robotic_Simulator model/mesh_convert.py",
) -> bytes:
    """A GLB from ``(n, 3, 3)`` triangle corners (Y-up, metres), flat normals."""
    tri = np.asarray(triangles, dtype=np.float64).reshape(-1, 3, 3)
    if not len(tri):
        raise ValueError("a mesh needs at least one triangle")
    cross = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    length = np.linalg.norm(cross, axis=1, keepdims=True)
    normals = np.repeat(cross / np.where(length > 0, length, 1.0), 3, axis=0)
    points = tri.reshape(-1, 3)
    count = len(points)
    index_type = "<u2" if count < 65536 else "<u4"
    return _assemble(
        points.astype("<f4").tobytes(),
        normals.astype("<f4").tobytes(),
        np.arange(count).astype(index_type).tobytes(),
        count,
        count,
        [float(v) for v in points.astype("<f4").min(axis=0)],
        [float(v) for v in points.astype("<f4").max(axis=0)],
        name,
        color,
        generator,
    )


def _assemble(
    positions: bytes,
    normals: bytes,
    raw_indices: bytes,
    count: int,
    index_count: int,
    lo: list[float],
    hi: list[float],
    name: str,
    color: Sequence[float],
    generator: str = GENERATOR,
) -> bytes:
    indices = _pad(raw_indices, b"\0")
    binary = positions + normals + indices
    doc = {
        "asset": {"version": "2.0", "generator": generator},
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": [{"mesh": 0, "name": name}],
        "meshes": [
            {
                "name": name,
                "primitives": [
                    {"attributes": {"POSITION": 0, "NORMAL": 1}, "indices": 2, "material": 0}
                ],
            }
        ],
        "materials": [
            {
                "name": f"{name} metal",
                "pbrMetallicRoughness": {
                    "baseColorFactor": [*color, 1.0],
                    "metallicFactor": 0.3,
                    "roughnessFactor": 0.5,
                },
            }
        ],
        "buffers": [{"byteLength": len(binary)}],
        "bufferViews": [
            {"buffer": 0, "byteOffset": 0, "byteLength": len(positions), "target": 34962},
            {
                "buffer": 0,
                "byteOffset": len(positions),
                "byteLength": len(normals),
                "target": 34962,
            },
            {
                "buffer": 0,
                "byteOffset": len(positions) + len(normals),
                "byteLength": len(indices),
                "target": 34963,
            },
        ],
        "accessors": [
            {
                "bufferView": 0,
                "componentType": 5126,
                "count": count,
                "type": "VEC3",
                "min": lo,
                "max": hi,
            },
            {"bufferView": 1, "componentType": 5126, "count": count, "type": "VEC3"},
            {
                "bufferView": 2,
                "componentType": 5123 if count < 65536 else 5125,
                "count": index_count,
                "type": "SCALAR",
            },
        ],
    }
    text = _pad(json.dumps(doc, separators=(",", ":")).encode("utf-8"), b" ")
    total = 12 + 8 + len(text) + 8 + len(binary)
    return (
        struct.pack("<4sII", b"glTF", 2, total)
        + struct.pack("<I4s", len(text), b"JSON")
        + text
        + struct.pack("<I4s", len(binary), b"BIN\0")
        + binary
    )
