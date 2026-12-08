"""URDF import, Phase 7 (ADR-0021, ADR-0022, P7-T6): STL and OBJ meshes are
converted to GLB, a mesh link without collision gets a bounding capsule, DAE gets
a placeholder, sizes are capped, a ``<mimic>`` gripper imports; and the editor
route takes the mesh files, writes the GLBs and the saved robot draws them.
"""

from __future__ import annotations

import base64
from pathlib import Path

import pytest
import yaml
from fastapi.testclient import TestClient

from robotic_simulator.api.app import create_app
from robotic_simulator.collision import check
from robotic_simulator.kinematics import forward_kinematics
from robotic_simulator.model.catalog import HOME_ENV
from robotic_simulator.model.loader import load_robot_text
from robotic_simulator.model.urdf_import import UrdfImportError, import_urdf

DATA = Path(__file__).parent / "data"
URDF = (DATA / "urdf" / "mesh_gripper.urdf").read_text("utf-8")
FILES = {
    name: (DATA / "meshes" / name).read_bytes()
    for name in ("column_binary.stl", "bar_ascii.stl", "finger.obj")
}


def links_of(robot: dict) -> dict[str, dict]:  # type: ignore[type-arg]
    return {link["name"]: link for link in robot["links"]}


def test_stl_and_obj_meshes_become_glb_files() -> None:
    result = import_urdf(URDF, FILES)
    assert sorted(result.meshes) == [
        "meshes/mesh_gripper/bar_ascii.glb",
        "meshes/mesh_gripper/column_binary.glb",
        "meshes/mesh_gripper/finger.glb",  # both fingers share one file
    ]
    assert all(data[:4] == b"glTF" for data in result.meshes.values())
    links = links_of(result.robot)
    (visual,) = links["arm"]["visuals"]
    assert visual == {
        "shape": "mesh",
        "uri": "meshes/mesh_gripper/bar_ascii.glb",
        "collide": False,
        "material": "orange",
    }
    assert result.robot["schema"] == "robot-description/0.2"


def test_a_mesh_link_without_collision_gets_a_bounding_capsule() -> None:
    result = import_urdf(URDF, FILES)
    links = links_of(result.robot)
    (capsule,) = links["arm"]["collisions"]
    assert capsule["shape"] == "capsule"
    # The bar is 200 x 30 x 30 mm along +x: the capsule lies along x, through its middle.
    assert capsule["origin"]["xyz"] == pytest.approx([0.1, 0.0, 0.0])
    assert capsule["origin"]["rpy"] == pytest.approx([0.0, 1.5707963, 0.0])
    assert capsule["radius"] == pytest.approx((2 * 0.015**2) ** 0.5)
    assert sum("has a mesh but no <collision>" in w for w in result.warnings) == 4


def test_the_imported_gripper_loads_moves_and_checks_collisions() -> None:
    result = import_urdf(URDF, FILES)
    model = load_robot_text(yaml.safe_dump(result.robot, sort_keys=False))
    assert model.joint_order == ("shoulder", "finger_l_joint")
    assert model.joint("finger_r_joint").mimic is not None
    fk = forward_kinematics(model, [0.5, 0.02])
    left, right = fk.links["finger_l"][:3, 3], fk.links["finger_r"][:3, 3]
    assert left[2] == right[2]
    assert (left - right) @ fk.links["arm"][:3, 1] == pytest.approx(0.04 + 2 * 0.02)
    assert check(model, fk).ok
    assert model.warnings == ()  # every mesh link has a capsule now


def test_mesh_files_are_found_by_their_last_name_part() -> None:
    renamed = {f"upload/{k.upper()}": v for k, v in FILES.items()}
    result = import_urdf(URDF, renamed)
    assert len(result.meshes) == 3


def test_a_mesh_without_its_file_gets_a_placeholder() -> None:
    result = import_urdf(URDF, {})
    assert result.meshes == {}
    links = links_of(result.robot)
    assert links["arm"]["visuals"][0]["shape"] == "box"
    assert any(
        "mesh 'package://mesh_gripper/meshes/bar_ascii.stl' can't be drawn" in w
        and "import again with the mesh files" in w
        for w in result.warnings
    )


def test_a_dae_mesh_gets_a_placeholder_and_a_warning_naming_it() -> None:
    urdf = URDF.replace("column_binary.stl", "base.dae")
    result = import_urdf(urdf, FILES)
    assert links_of(result.robot)["base"]["visuals"][0]["shape"] == "box"
    (warning,) = [w for w in result.warnings if "base.dae" in w]
    assert "DAE (Collada) meshes are not supported" in warning


def test_a_glb_given_with_the_urdf_is_kept_as_is() -> None:
    glb = (Path(__file__).resolve().parents[2] / "robots/meshes/demo/column.glb").read_bytes()
    urdf = URDF.replace("column_binary.stl", "column.glb")
    result = import_urdf(urdf, {**FILES, "column.glb": glb})
    assert result.meshes["meshes/mesh_gripper/column.glb"] == glb
    with pytest.raises(UrdfImportError, match="not a GLB file"):
        import_urdf(urdf, {"column.glb": b"nope"})


@pytest.mark.parametrize(
    ("files", "words"),
    [
        ({"finger.obj": b"\0" * (5 * 1024 * 1024 + 1)}, "each mesh may be up to 5 MB"),
        ({f"m{i}.stl": b"\0" * (5 * 1024 * 1024) for i in range(11)}, "more than 50 MB"),
        ({"finger.obj": b"v 0 0 0\nf 1 2 3\n"}, "vertex 2 doesn't exist"),
    ],
)
def test_bad_or_big_mesh_files_are_refused(files: dict[str, bytes], words: str) -> None:
    with pytest.raises(UrdfImportError) as info:
        import_urdf(URDF, files)
    assert words in str(info.value)


def test_a_mesh_path_never_reads_outside_the_upload(tmp_path: Path) -> None:
    secret = tmp_path / "secret.stl"
    secret.write_bytes(FILES["column_binary.stl"])
    urdf = URDF.replace("package://mesh_gripper/meshes/column_binary.stl", str(secret))
    result = import_urdf(urdf, {})
    assert result.meshes == {}  # the file on disk is never opened


# ---------------------------------------------------------------------------
# The editor route
# ---------------------------------------------------------------------------
@pytest.fixture
def client(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> TestClient:
    monkeypatch.setenv(HOME_ENV, str(tmp_path / "data"))
    return TestClient(create_app())


def test_the_route_converts_writes_and_the_saved_robot_serves_its_meshes(
    client: TestClient, tmp_path: Path
) -> None:
    body = {"urdf": URDF, "meshes": {k: base64.b64encode(v).decode() for k, v in FILES.items()}}
    reply = client.post("/api/editor/urdf/import", json=body)
    assert reply.status_code == 200, reply.text
    data = reply.json()
    assert sorted(data["meshes"]) == [
        "meshes/mesh_gripper/bar_ascii.glb",
        "meshes/mesh_gripper/column_binary.glb",
        "meshes/mesh_gripper/finger.glb",
    ]
    folder = tmp_path / "data" / "robots"
    assert (folder / "meshes" / "mesh_gripper" / "finger.glb").read_bytes()[:4] == b"glTF"
    saved = client.put("/api/editor/robots/mesh_gripper", json={"robot": data["robot"]})
    assert saved.status_code == 201, saved.text
    model = client.get("/api/robots/mesh_gripper").json()
    assert model["schema"] == "robot-description/0.2"
    mesh = client.get("/api/robots/mesh_gripper/meshes/mesh_gripper/bar_ascii.glb")
    assert mesh.status_code == 200 and mesh.content[:4] == b"glTF"


def test_the_route_refuses_what_isnt_base64(client: TestClient) -> None:
    reply = client.post("/api/editor/urdf/import", json={"urdf": URDF, "meshes": {"a.stl": "%%"}})
    assert reply.status_code == 400 and "a.stl" in reply.json()["detail"]
    reply = client.post("/api/editor/urdf/import", json={"urdf": URDF, "meshes": ["a.stl"]})
    assert reply.status_code == 400


def test_the_route_refuses_a_big_mesh_in_plain_words(client: TestClient) -> None:
    big = base64.b64encode(b"\0" * (5 * 1024 * 1024 + 10)).decode()
    reply = client.post("/api/editor/urdf/import", json={"urdf": URDF, "meshes": {"x.stl": big}})
    assert reply.status_code == 422 and "5 MB" in reply.json()["detail"]
