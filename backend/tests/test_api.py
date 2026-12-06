"""The FastAPI app serves the v4 REST endpoints with v4 behaviour."""

from __future__ import annotations

import json
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from robotic_simulator.api.app import create_app
from robotic_simulator.kinematics.legacy_geometry import ROBOT_GEOMETRY


@pytest.fixture
def client() -> TestClient:
    return TestClient(create_app(web_dir=None))


def test_config_is_the_v4_geometry(client: TestClient) -> None:
    resp = client.get("/api/config")
    assert resp.status_code == 200
    assert resp.json() == ROBOT_GEOMETRY


def test_ik_reaches_the_default_target(client: TestClient) -> None:
    resp = client.post("/api/ik", json={"robot_type": "articulated", "x": 0.3, "y": 0.2, "z": 0.3})
    assert resp.status_code == 200
    data = resp.json()
    assert data["robot_type"] == "articulated"
    assert data["clamped"] is False
    assert data["error_mm"] < 0.1
    assert len(data["q_ui"]) == 6


def test_ik_missing_coordinates_use_the_default_target(client: TestClient) -> None:
    data = client.post("/api/ik", json={"robot_type": "scara"}).json()
    assert data["requested_pos"] == {"x": 0.26, "y": 0.15, "z": 0.3}


def test_robot_type_defaults_to_scara_as_in_v4(client: TestClient) -> None:
    # Known v4 quirk, kept until messages are validated in Phase 1.5 Step 5.
    data = client.post("/api/fk", json={"q": [0, 0, 150, 0]}).json()
    assert data["robot_type"] == "scara"


def test_fk_home(client: TestClient) -> None:
    data = client.post("/api/fk", json={"robot_type": "scara", "q": [0, 0, 150, 0]}).json()
    assert data["ee_pos"] == pytest.approx({"x": 0.0, "y": 0.17, "z": 0.65})
    assert data["q_ui"] == [0.0, 0.0, 150.0, 0.0]


@pytest.mark.parametrize(
    ("path", "body"),
    [
        ("/api/fk", {"robot_type": "scara", "q": [0, 0]}),
        ("/api/fk", {"robot_type": "scara"}),
        ("/api/fk", {"robot_type": "delta", "q": [0, 0, 0]}),
        ("/api/ik", {"robot_type": "scara", "x": "far"}),
    ],
)
def test_bad_requests_are_400(client: TestClient, path: str, body: dict) -> None:
    assert client.post(path, json=body).status_code == 400


def test_invalid_json_is_400(client: TestClient) -> None:
    headers = {"content-type": "application/json"}
    resp = client.post("/api/ik", content=b"{not json", headers=headers)
    assert resp.status_code == 400


def test_report_endpoint_only_with_report_path(client: TestClient, tmp_path: Path) -> None:
    assert client.post("/api/report", json={}).status_code in (404, 405)

    report = tmp_path / "report.json"
    with_report = TestClient(create_app(report_path=str(report), web_dir=None))
    assert with_report.post("/api/report", json={"robots": {}}).json() == {"ok": True}
    assert json.loads(report.read_text()) == {"robots": {}}


def test_root_explains_how_to_get_the_frontend(client: TestClient) -> None:
    resp = client.get("/")
    assert resp.status_code == 200
    assert "npm --prefix frontend run" in resp.text


def test_serves_built_frontend(tmp_path: Path) -> None:
    (tmp_path / "index.html").write_text("<!DOCTYPE html><title>built</title>")
    client = TestClient(create_app(web_dir=tmp_path))
    assert "built" in client.get("/").text
    assert client.get("/api/config").status_code == 200
