"""The robot builder's routes (Phase 7, ADR-0023, P7-T12).

- ``GET /api/editor/builder/catalog``: templates (each with its draft),
  modules, tools, bases, mounts and styles.
- ``POST /api/editor/builder/parts`` and ``/import-v74``: a builder draft with
  its parts, and design warnings; 422 for what isn't a builder draft.
- ``PUT /api/editor/drafts/{name}``: *Try in the simulator* drafts, beside
  (never over) saved and built-in robots, listed as drafts, loaded by the
  WebSocket session.
- ``POST /api/editor/stats``: DOF, reach, horizontal reach, z range.
- Deleting a saved robot also removes its imported meshes.

The user folder is a temporary one (``ROBOTIC_SIMULATOR_HOME``).
"""

from __future__ import annotations

import base64
import json
from pathlib import Path
from typing import Any

import pytest
import yaml
from fastapi.testclient import TestClient

from robotic_simulator.api.app import create_app
from robotic_simulator.model.builder import template_draft
from robotic_simulator.model.catalog import HOME_ENV

DATA = Path(__file__).parent / "data"


@pytest.fixture
def home(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    folder = tmp_path / "data"
    monkeypatch.setenv(HOME_ENV, str(folder))
    return folder


@pytest.fixture
def client(home: Path) -> TestClient:
    return TestClient(create_app(web_dir=None))


def test_the_catalog_carries_a_generated_draft_per_template(client: TestClient) -> None:
    data = client.get("/api/editor/builder/catalog").json()
    assert len(data["templates"]) == 8
    for entry in data["templates"]:
        draft = entry["draft"]
        assert draft["schema"] == "robot-description/0.2"
        assert draft["builder"]["template"] == entry["id"]
        assert client.post("/api/editor/validate", json={"robot": draft}).json()["problems"] == []
    tools = {t["id"]: t for t in data["tools"]}
    assert tools["gripper2"]["fingers"] == 2 and tools["gripper2"]["length"] == "120mm"
    # the reply is a copy: changing one doesn't change the next
    data["templates"][0]["draft"]["name"] = "changed"
    assert (
        client.get("/api/editor/builder/catalog").json()["templates"][0]["draft"]["name"]
        != "changed"
    )


def test_parts_rebuilds_a_changed_draft_with_warnings(client: TestClient) -> None:
    draft = template_draft("articulated6")
    reply = client.post("/api/editor/builder/parts", json={"robot": draft})
    assert reply.status_code == 200
    data = reply.json()
    assert data["robot"] == draft  # generating again changes nothing
    assert any(w["path"] == "mount" and "below the floor" in w["message"] for w in data["warnings"])
    draft["mount"] = {"type": "wall", "height": "600mm"}
    data = client.post("/api/editor/builder/parts", json={"robot": draft}).json()
    assert data["robot"]["mount"] == {"type": "wall", "height": "600mm"}
    assert not [w for w in data["warnings"] if w["path"] == "mount"]


def test_parts_refuses_what_is_not_a_builder_draft(client: TestClient) -> None:
    draft = template_draft("custom")
    del draft["builder"]
    reply = client.post("/api/editor/builder/parts", json={"robot": draft})
    assert reply.status_code == 422 and "builder" in reply.json()["detail"]
    assert client.post("/api/editor/builder/parts", json={"robot": []}).status_code in (400, 422)


def test_import_v74(client: TestClient) -> None:
    data = json.loads((DATA / "v74" / "custom_wall.dclab-robot.json").read_text("utf-8"))
    reply = client.post("/api/editor/builder/import-v74", json={"builder": data})
    assert reply.status_code == 200, reply.text
    body = reply.json()
    assert body["robot"]["name"] == "wall_arm_2"
    assert any("laser" in w["message"] for w in body["warnings"])
    reply = client.post("/api/editor/builder/import-v74", json={"builder": {"joints": []}})
    assert reply.status_code == 422 and "no joints" in reply.json()["detail"]


def test_a_try_draft_sits_beside_a_builtin_and_is_listed_as_a_draft(
    client: TestClient, home: Path
) -> None:
    draft = template_draft("scara")
    reply = client.put("/api/editor/drafts/scara", json={"robot": draft})
    assert reply.status_code == 200, reply.text
    assert reply.json() == {"name": "scara.draft"}
    written = home / "robots" / "scara.draft"
    assert written.is_file()
    assert yaml.safe_load(written.read_text("utf-8"))["name"] == "scara"
    listed = {r["name"]: r for r in client.get("/api/robots").json()}
    assert listed["scara"]["source"] == "builtin"
    assert listed["scara.draft"]["source"] == "draft"
    assert listed["scara.draft"]["title"].endswith("(draft)")
    loaded = client.get("/api/robots/scara.draft")
    assert loaded.status_code == 200 and loaded.json()["name"] == "scara.draft"
    # the next try overwrites it
    draft["title"] = "Again"
    assert client.put("/api/editor/drafts/scara", json={"robot": draft}).status_code == 200
    assert client.get("/api/robots/scara.draft").json()["title"] == "Again (draft)"


def test_deleting_a_saved_robot_deletes_its_try_draft(client: TestClient, home: Path) -> None:
    draft = {**template_draft("desktop"), "name": "my_arm"}
    assert client.put("/api/editor/robots/my_arm", json={"robot": draft}).status_code == 201
    assert client.put("/api/editor/drafts/my_arm", json={"robot": draft}).status_code == 200
    assert client.delete("/api/editor/robots/my_arm").status_code in (200, 204)
    assert not list((home / "robots").glob("my_arm*"))


@pytest.mark.parametrize("name", ["..%2Fevil", "Bad Name", "a.b", "con"])
def test_a_try_draft_name_never_leaves_the_folder(
    client: TestClient, home: Path, name: str
) -> None:
    reply = client.put(f"/api/editor/drafts/{name}", json={"robot": template_draft("custom")})
    assert reply.status_code in (404, 422)
    assert not list(home.rglob("*.draft"))


def test_a_draft_with_problems_is_not_tried(client: TestClient) -> None:
    draft = template_draft("custom")
    draft["joints"][0]["limits"]["lower"] = "200deg"
    reply = client.put("/api/editor/drafts/bad", json={"robot": draft})
    assert reply.status_code == 422
    assert reply.json()["problems"]


def test_the_websocket_session_loads_a_try_draft(client: TestClient) -> None:
    client.put("/api/editor/drafts/my_arm", json={"robot": template_draft("desktop")})
    with client.websocket_connect("/ws") as ws:
        ws.send_json({"v": 1, "type": "session.load_robot", "id": "l", "name": "my_arm.draft"})
        loaded = ws.receive_json()
    assert loaded["type"] == "session.robot_loaded", loaded
    assert loaded["name"] == "my_arm.draft"
    assert loaded["joint_order"] == ["base", "shoulder", "elbow"]


def test_stats(client: TestClient) -> None:
    reply = client.post("/api/editor/stats", json={"robot": template_draft("articulated6")})
    assert reply.status_code == 200
    stats = reply.json()
    assert stats["dof"] == 6  # the gripper finger isn't counted
    assert 0.6 < stats["reach"] < 0.8
    assert 0 < stats["horizontal_reach"] <= stats["reach"] + 1e-9
    low, high = stats["z_range"]
    assert low < 0 < high
    bad = template_draft("custom")
    bad["joints"][0]["limits"]["lower"] = "200deg"
    assert client.post("/api/editor/stats", json={"robot": bad}).status_code == 422


def test_deleting_a_robot_removes_its_meshes(client: TestClient, home: Path) -> None:
    urdf = (DATA / "urdf" / "mesh_gripper.urdf").read_text("utf-8")
    meshes = {
        name: base64.b64encode((DATA / "meshes" / name).read_bytes()).decode()
        for name in ("column_binary.stl", "bar_ascii.stl", "finger.obj")
    }
    data: dict[str, Any] = client.post(
        "/api/editor/urdf/import", json={"urdf": urdf, "meshes": meshes}
    ).json()
    assert (
        client.put("/api/editor/robots/mesh_gripper", json={"robot": data["robot"]}).status_code
        == 201
    )
    folder = home / "robots" / "meshes" / "mesh_gripper"
    assert folder.is_dir()
    other = home / "robots" / "meshes" / "keep_me"
    other.mkdir()
    assert client.delete("/api/editor/robots/mesh_gripper").status_code in (200, 204)
    assert not folder.exists()
    assert other.is_dir()
