"""``GET /api/robots/{name}/meshes/{path}`` and the demo GLB files (P6-T5, ADR-0018)."""

from __future__ import annotations

import importlib.util
import json
import shutil
import struct
import sys
import time
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from robotic_simulator.api.app import create_app

ROOT = Path(__file__).resolve().parents[2]
DEMO = ROOT / "robots" / "meshes" / "demo"

_spec = importlib.util.spec_from_file_location("make_glb", ROOT / "tools" / "make_glb.py")
assert _spec is not None and _spec.loader is not None
make_glb = importlib.util.module_from_spec(_spec)
sys.modules["make_glb"] = make_glb
_spec.loader.exec_module(make_glb)


@pytest.fixture
def client() -> TestClient:
    return TestClient(create_app(web_dir=None))


@pytest.fixture
def robots(tmp_path: Path) -> Path:
    """A robots folder with one robot, its meshes, and a secret next to it."""
    folder = tmp_path / "robots"
    (folder / "meshes" / "parts").mkdir(parents=True)
    shutil.copy(ROOT / "robots" / "two_link_arm.yaml", folder)
    (folder / "meshes" / "parts" / "arm.glb").write_bytes(make_glb.demo_meshes()["column.glb"])
    (folder / "meshes" / "notes.txt").write_text("not a mesh")
    (tmp_path / "secret.glb").write_bytes(b"secret")
    return folder


def glb_parts(data: bytes) -> tuple[dict, bytes]:
    magic, version, total = struct.unpack_from("<4sII", data)
    assert (magic, version, total) == (b"glTF", 2, len(data))
    json_len, json_type = struct.unpack_from("<I4s", data, 12)
    assert json_type == b"JSON" and json_len % 4 == 0
    doc = json.loads(data[20 : 20 + json_len])
    bin_len, bin_type = struct.unpack_from("<I4s", data, 20 + json_len)
    assert bin_type == b"BIN\0"
    binary = data[28 + json_len : 28 + json_len + bin_len]
    assert len(binary) == bin_len == doc["buffers"][0]["byteLength"]
    return doc, binary


# ---- the demo files ------------------------------------------------------------
def test_the_committed_demo_meshes_are_up_to_date() -> None:
    made = make_glb.demo_meshes()
    assert sorted(p.name for p in DEMO.glob("*.glb")) == sorted(made)
    for name, data in made.items():
        assert (DEMO / name).read_bytes() == data, "run: python tools/make_glb.py"


@pytest.mark.parametrize("name", sorted(make_glb.demo_meshes()))
def test_a_demo_mesh_is_valid_gltf(name: str) -> None:
    doc, binary = glb_parts((DEMO / name).read_bytes())
    assert doc["asset"]["version"] == "2.0"
    for view in doc["bufferViews"]:
        assert view["byteOffset"] + view["byteLength"] <= len(binary)
        assert view["byteOffset"] % 4 == 0
    position = doc["accessors"][0]
    assert position["count"] * 12 == doc["bufferViews"][0]["byteLength"]
    assert doc["accessors"][2]["count"] % 3 == 0


def test_the_column_stands_along_gltf_y() -> None:
    """Y-up in the file: the viewer turns it to stand along the model's z."""
    doc, _ = glb_parts((DEMO / "column.glb").read_bytes())
    lo, hi = doc["accessors"][0]["min"], doc["accessors"][0]["max"]
    assert hi[1] - lo[1] == pytest.approx(0.2) and hi[0] - lo[0] == pytest.approx(0.06, abs=1e-6)


# ---- the route -----------------------------------------------------------------
def test_a_mesh_is_served_as_gltf_binary(client: TestClient) -> None:
    reply = client.get("/api/robots/two_link_arm/meshes/demo/upper_arm.glb")
    assert reply.status_code == 200, reply.text
    assert reply.headers["content-type"] == "model/gltf-binary"
    assert reply.content == (DEMO / "upper_arm.glb").read_bytes()


def test_meshes_in_a_sub_folder(robots: Path) -> None:
    client = TestClient(create_app(web_dir=None, robots_dir=robots))
    reply = client.get("/api/robots/two_link_arm/meshes/parts/arm.glb")
    assert reply.status_code == 200 and reply.content[:4] == b"glTF"


@pytest.mark.parametrize(
    "path",
    [
        "../two_link_arm.glb",
        "parts/../../secret.glb",
        "..%2Fsecret.glb",
        "%2E%2E/secret.glb",
        "%2Fetc%2Fpasswd.glb",
        "parts\\arm.glb",
        "C:/arm.glb",
        "parts//arm.glb",
        "%2E/parts/arm.glb",  # a plain ./ is resolved by the client before sending
        "notes.txt",
        "parts/missing.glb",
        "parts",
    ],
)
def test_anything_but_a_glb_in_the_meshes_folder_is_404(robots: Path, path: str) -> None:
    client = TestClient(create_app(web_dir=None, robots_dir=robots))
    reply = client.get(f"/api/robots/two_link_arm/meshes/{path}")
    assert reply.status_code == 404, (path, reply.status_code)
    assert reply.content != b"secret" and reply.content[:4] != b"glTF"


def test_a_link_out_of_the_meshes_folder_is_404(robots: Path) -> None:
    (robots / "meshes" / "escape.glb").symlink_to(robots.parent / "secret.glb")
    client = TestClient(create_app(web_dir=None, robots_dir=robots))
    reply = client.get("/api/robots/two_link_arm/meshes/escape.glb")
    assert reply.status_code == 404 and reply.content != b"secret"


def test_an_unknown_robot_is_404_in_plain_words(client: TestClient) -> None:
    reply = client.get("/api/robots/no_such_robot/meshes/demo/upper_arm.glb")
    assert reply.status_code == 404
    assert reply.json()["detail"] == "there is no robot 'no_such_robot'"
    reply = client.get("/api/robots/two_link_arm/meshes/demo/nothing.glb")
    assert "a mesh is a .glb file in the meshes folder" in reply.json()["detail"]


def test_a_1_mb_mesh_is_served_quickly(robots: Path) -> None:
    big = make_glb.glb_bytes(make_glb.sphere(0.1, 64, 128), "big")
    assert 1_000_000 <= len(big) <= 2_000_000
    (robots / "meshes" / "big.glb").write_bytes(big)
    client = TestClient(create_app(web_dir=None, robots_dir=robots))
    t0 = time.perf_counter()
    reply = client.get("/api/robots/two_link_arm/meshes/big.glb")
    assert reply.status_code == 200 and reply.content == big
    assert time.perf_counter() - t0 < 1.0
    glb_parts(reply.content)
