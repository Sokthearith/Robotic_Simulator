"""STL and OBJ -> GLB in pure Python (ADR-0021, P7-T6): ``model/mesh_convert.py``."""

from __future__ import annotations

import json
import struct
from pathlib import Path

import numpy as np
import pytest

from robotic_simulator.model import mesh_convert
from robotic_simulator.model.mesh_convert import (
    MeshError,
    bounding_capsule,
    convert_to_glb,
    mesh_triangles,
)

MESHES = Path(__file__).parent / "data" / "meshes"


def read(name: str) -> bytes:
    return (MESHES / name).read_bytes()


def glb_parts(data: bytes) -> tuple[dict, bytes]:  # type: ignore[type-arg]
    magic, version, total = struct.unpack_from("<4sII", data)
    assert (magic, version, total) == (b"glTF", 2, len(data))
    json_len, json_kind = struct.unpack_from("<I4s", data, 12)
    assert json_kind == b"JSON"
    doc = json.loads(data[20 : 20 + json_len])
    bin_len, bin_kind = struct.unpack_from("<I4s", data, 20 + json_len)
    assert bin_kind == b"BIN\0"
    return doc, data[28 + json_len : 28 + json_len + bin_len]


@pytest.mark.parametrize(
    ("name", "triangles", "lo", "hi"),
    [
        ("column_binary.stl", 12, [-0.02, -0.02, 0.0], [0.02, 0.02, 0.2]),
        ("bar_ascii.stl", 12, [0.0, -0.015, -0.015], [0.2, 0.015, 0.015]),
        ("finger.obj", 12, [-0.015, -0.015, 0.0], [0.015, 0.015, 0.06]),
    ],
)
def test_each_format_reads_its_triangles(
    name: str, triangles: int, lo: list[float], hi: list[float]
) -> None:
    tri = mesh_triangles(name, read(name))
    assert tri.shape == (triangles, 3, 3)
    points = tri.reshape(-1, 3)
    assert points.min(axis=0) == pytest.approx(lo, abs=1e-7)
    assert points.max(axis=0) == pytest.approx(hi, abs=1e-7)


def test_the_glb_is_y_up_so_the_viewer_turns_it_back_to_the_link_frame() -> None:
    glb, points = convert_to_glb("column_binary.stl", read("column_binary.stl"))
    doc, binary = glb_parts(glb)
    accessor = doc["accessors"][0]
    count = accessor["count"]
    assert count == len(points) == 36
    stored = np.frombuffer(binary[: count * 12], dtype="<f4").reshape(-1, 3)
    # Link (x, y, z) is written as glTF (x, z, -y): the column's height is along glTF +y.
    assert stored == pytest.approx(np.stack((points[:, 0], points[:, 2], -points[:, 1]), 1))
    assert accessor["max"][1] == pytest.approx(0.2) and accessor["min"][1] == pytest.approx(0.0)
    normals = np.frombuffer(binary[count * 12 : count * 24], dtype="<f4").reshape(-1, 3)
    assert np.linalg.norm(normals, axis=1) == pytest.approx(1.0, abs=1e-6)
    assert doc["meshes"][0]["name"] == "column_binary"


def test_obj_faces_with_slashes_and_negative_indices_are_read() -> None:
    tri = mesh_triangles("finger.obj", read("finger.obj"))
    # The last face (-4 -8 -5 -1) is the x = -0.015 side.
    assert tri[-2:, :, 0] == pytest.approx(-0.015)


@pytest.mark.parametrize(
    ("name", "data", "words"),
    [
        ("a.stl", b"\x00" * 100, "size doesn't match its triangle count"),
        ("a.stl", b"hello world", "not an STL file"),
        ("a.stl", b"solid x\nvertex 1 2 3\nvertex 1 2 3\nendsolid", "doesn't have 3 vertices"),
        ("a.obj", b"v 0 0 0\nf 1 2 3\n", "vertex 2 doesn't exist"),
        ("a.obj", b"v 0 0 zero\n", "'v' needs three numbers"),
        ("a.obj", b"# nothing\n", "has no triangles"),
        ("a.dae", b"<COLLADA/>", "not an STL or OBJ file"),
        ("big.stl", b"\x00" * (5 * 1024 * 1024 + 1), "5.2 MB"),
    ],
)
def test_bad_files_are_refused_naming_them(name: str, data: bytes, words: str) -> None:
    with pytest.raises(MeshError) as info:
        mesh_triangles(name, data)
    assert words in str(info.value) and name in str(info.value)


def test_a_binary_stl_that_starts_with_solid_is_still_binary() -> None:
    data = bytearray(read("column_binary.stl"))
    data[:5] = b"solid"
    assert mesh_triangles("x.stl", bytes(data)).shape == (12, 3, 3)


@pytest.mark.parametrize("name", ["column_binary.stl", "bar_ascii.stl", "finger.obj"])
def test_the_bounding_capsule_holds_every_point_snugly(name: str) -> None:
    points = mesh_triangles(name, read(name)).reshape(-1, 3)
    capsule = bounding_capsule(points)
    # Into the capsule frame: centre, then the axis turned back onto Z.
    roll, pitch, _ = capsule.rpy
    axis = np.array([np.sin(pitch), -np.sin(roll), np.cos(pitch) * np.cos(roll)])
    rel = points - np.array(capsule.xyz)
    t = np.clip(rel @ axis, -capsule.length / 2, capsule.length / 2)
    distance = np.linalg.norm(rel - np.outer(t, axis), axis=1)
    assert distance.max() <= capsule.radius + 1e-9
    assert distance.max() == pytest.approx(capsule.radius)  # it touches


def test_stems_are_safe_file_names() -> None:
    assert mesh_convert.stem("package://arm/meshes/Link 1.STL") == "link_1"
    assert mesh_convert.stem("C:\\robots\\..\\x.obj") == "x"
    assert mesh_convert.stem("....stl") == "mesh"
