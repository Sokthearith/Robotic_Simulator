"""Write the demo GLB meshes (P6-T5): binary glTF 2.0, in pure Python.

    python tools/make_glb.py            # writes robots/meshes/demo/*.glb and dclab/*.glb

The GLB writer itself is ``robotic_simulator.model.glb`` (Phase 7: the URDF
import converts STL and OBJ with it); this file builds the demo shapes. glTF
is **Y-up**, in metres; the viewer turns it to our Z-up once, at load
(ADR-0018). So these shapes are built Y-up: a link plate lies in the glTF x-z
plane with its thickness along y.

``glb_bytes`` is used by the tests too (a 1 MB GLB, the committed files are
up to date). Output is deterministic: the same bytes on every run.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from pathlib import Path

from robotic_simulator.model.glb import MeshData, Vec3, glb_bytes

__all__ = ["MeshData", "column", "dclab_meshes", "demo_meshes", "glb_bytes", "link_plate", "sphere"]

MESHES = Path(__file__).resolve().parent.parent / "robots" / "meshes"
OUT = MESHES / "demo"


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
