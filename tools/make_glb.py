"""Write the demo GLB meshes (P6-T5): binary glTF 2.0, in pure Python.

    python tools/make_glb.py            # writes robots/meshes/demo/*.glb and dclab/*.glb

A GLB is a 12-byte header, a JSON chunk (the scene, one mesh, its accessors)
and a BIN chunk (positions, normals, indices). glTF is **Y-up**, in metres;
the viewer turns it to our Z-up once, at load (ADR-0018). So these shapes are
built Y-up: a link plate lies in the glTF x-z plane with its thickness along y.

``glb_bytes`` is used by the tests too (a 1 MB GLB, the committed files are
up to date). Output is deterministic: the same bytes on every run.
"""

from __future__ import annotations

import json
import math
import struct
from collections.abc import Sequence
from pathlib import Path

MESHES = Path(__file__).resolve().parent.parent / "robots" / "meshes"
OUT = MESHES / "demo"

Vec3 = tuple[float, float, float]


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


def prism(outline: Sequence[tuple[float, float]], y0: float, y1: float) -> MeshData:
    """A convex outline in the glTF x-z plane, extruded from y0 to y1.

    The outline turns from +x towards -z (counter-clockwise seen from +y, the
    way the helpers below walk it), so these windings face outwards.
    """
    mesh = MeshData()
    n = len(outline)
    top = [(x, y1, z) for x, z in outline]
    bottom = [(x, y0, z) for x, z in outline]
    for i in range(1, n - 1):  # fans: the outline is convex
        mesh.triangle(top[0], top[i], top[i + 1])
        mesh.triangle(bottom[0], bottom[i + 1], bottom[i])
    for i in range(n):
        j = (i + 1) % n
        mesh.quad(bottom[i], bottom[j], top[j], top[i])
    return mesh


def link_plate(
    r1: float, r2: float, length: float, thickness: float, segments: int = 24
) -> MeshData:
    """v4's rounded plate: circles r1 at the origin and r2 at +x·length, their hull,
    ``thickness`` along glTF y (centred)."""
    outline: list[tuple[float, float]] = []
    for k in range(segments + 1):  # the far circle's half
        a = -math.pi / 2 + math.pi * k / segments
        outline.append((length + r2 * math.cos(a), -r2 * math.sin(a)))
    for k in range(segments + 1):  # the near circle's half
        a = math.pi / 2 + math.pi * k / segments
        outline.append((r1 * math.cos(a), -r1 * math.sin(a)))
    return prism(outline, -thickness / 2, thickness / 2)


def column(radius: float, height: float, segments: int = 32) -> MeshData:
    """An upright cylinder: glTF y from 0 to ``height`` (model z once loaded)."""
    outline = [
        (
            radius * math.cos(2 * math.pi * k / segments),
            -radius * math.sin(2 * math.pi * k / segments),
        )
        for k in range(segments)
    ]
    return prism(outline, 0.0, height)


def sphere(radius: float, rings: int, sectors: int) -> MeshData:
    """A UV sphere, outward normals per face; ``rings`` x ``sectors`` quads."""
    mesh = MeshData()

    def point(i: int, j: int) -> Vec3:
        theta = math.pi * i / rings
        phi = 2 * math.pi * j / sectors
        return (
            radius * math.sin(theta) * math.cos(phi),
            radius * math.cos(theta),
            -radius * math.sin(theta) * math.sin(phi),
        )

    for i in range(rings):
        for j in range(sectors):
            a, b = point(i, j), point(i + 1, j)
            c, d = point(i + 1, j + 1), point(i, j + 1)
            if i > 0:
                mesh.triangle(a, b, d)
            if i < rings - 1:
                mesh.triangle(b, c, d)
    return mesh


def _pad(data: bytes, fill: bytes) -> bytes:
    return data + fill * (-len(data) % 4)


def glb_bytes(mesh: MeshData, name: str, color: Sequence[float] = (0.58, 0.64, 0.72)) -> bytes:
    """One mesh, one node, one material: a complete GLB file."""
    count = len(mesh.positions)
    positions = b"".join(struct.pack("<3f", *p) for p in mesh.positions)
    normals = b"".join(struct.pack("<3f", *n) for n in mesh.normals)
    index_format = "<H" if count < 65536 else "<I"
    indices = _pad(b"".join(struct.pack(index_format, i) for i in mesh.indices), b"\0")
    lo = [min(p[i] for p in mesh.positions) for i in range(3)]
    hi = [max(p[i] for p in mesh.positions) for i in range(3)]
    binary = positions + normals + indices
    doc = {
        "asset": {"version": "2.0", "generator": "Robotic_Simulator tools/make_glb.py"},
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
                "count": len(mesh.indices),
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


def demo_meshes() -> dict[str, bytes]:
    """The committed demo files, by file name."""
    return {
        # two_link_arm's plates, in its sizes (robots/two_link_arm.yaml)
        "upper_arm.glb": glb_bytes(link_plate(0.04, 0.03, 0.30, 0.03), "upper_arm"),
        "forearm.glb": glb_bytes(link_plate(0.03, 0.025, 0.25, 0.025), "forearm"),
        # tall along glTF +y: once loaded it must stand along model +z (the Z-up check)
        "column.glb": glb_bytes(column(0.03, 0.2), "column", (0.02, 0.71, 0.83)),
    }


def dclab_meshes() -> dict[str, bytes]:
    """robots/dclab_arm.yaml's parts (P6-T11), in its sizes. Each plate starts on
    its joint axis and runs along +x, its thickness along the axis, as a D-H link."""
    blue, graphite = (0.15, 0.39, 0.92), (0.22, 0.25, 0.32)
    return {
        "base.glb": glb_bytes(column(0.055, 0.08), "base", graphite),
        "turret.glb": glb_bytes(column(0.045, 0.05), "turret", graphite),
        "upper_arm.glb": glb_bytes(link_plate(0.035, 0.03, 0.20, 0.03), "upper_arm", blue),
        "forearm.glb": glb_bytes(link_plate(0.03, 0.02, 0.16, 0.025), "forearm", blue),
    }


def main() -> None:
    for folder, meshes in (("demo", demo_meshes()), ("dclab", dclab_meshes())):
        out = MESHES / folder
        out.mkdir(parents=True, exist_ok=True)
        for name, data in meshes.items():
            (out / name).write_bytes(data)
            print(f"wrote {out / name} ({len(data)} bytes)")


if __name__ == "__main__":
    main()
