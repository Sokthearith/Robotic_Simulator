"""The FastAPI app: robot files, the self-test report and the static frontend."""

from __future__ import annotations

import json
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from robotic_simulator.api.app import create_app


@pytest.fixture
def client() -> TestClient:
    return TestClient(create_app(web_dir=None))


@pytest.mark.parametrize(
    ("method", "path"), [("get", "/api/config"), ("post", "/api/ik"), ("post", "/api/fk")]
)
def test_the_v4_rest_endpoints_are_gone(client: TestClient, method: str, path: str) -> None:
    # Removed in the Phase 1.5 final integration: the app uses WS /ws.
    assert client.request(method.upper(), path, json={}).status_code in (404, 405)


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
    assert client.get("/api/robots").status_code == 200


# ----- robot descriptions (Phase 1.5 Step 2) ----------------------------------
ROBOTS_DIR = Path(__file__).resolve().parents[2] / "robots"


def test_robots_lists_the_shipped_files(client: TestClient) -> None:
    resp = client.get("/api/robots")
    assert resp.status_code == 200
    by_name = {r["name"]: r for r in resp.json()}
    assert {"articulated", "scara", "two_link_arm"} <= set(by_name)
    assert by_name["articulated"]["joints"] == 6
    assert by_name["scara"]["title"] == "4-DOF SCARA Assembly Robot"
    assert by_name["scara"]["problems"] == []
    assert {r["source"] for r in resp.json()} == {"builtin"}  # user robots: Phase 6


def test_robot_is_served_in_si_units(client: TestClient) -> None:
    resp = client.get("/api/robots/scara")
    assert resp.status_code == 200
    data = resp.json()
    assert data["schema"] == "robot-description/0.1"
    assert data["joint_order"] == ["base_yaw", "elbow_yaw", "z_stroke", "tool_roll"]
    assert data["home"] == [0.0, 0.0, 0.15, 0.0]
    stroke = data["joints"][2]
    assert stroke["type"] == "prismatic"
    assert stroke["limits"]["upper"] == 0.3
    assert stroke["display_unit"] == "mm"


def test_unknown_robot_is_a_404_with_a_hint(client: TestClient) -> None:
    resp = client.get("/api/robots/scarra")
    assert resp.status_code == 404
    assert resp.json()["detail"] == "no robot named 'scarra' (did you mean 'scara'?)"


def test_bad_robot_file_is_a_422_with_every_problem(tmp_path: Path) -> None:
    text = (ROBOTS_DIR / "two_link_arm.yaml").read_text()
    (tmp_path / "two_link_arm.yaml").write_text(text.replace("child: fore_link", "child: forelink"))
    client = TestClient(create_app(web_dir=None, robots_dir=tmp_path))

    listed = client.get("/api/robots").json()
    assert listed[0]["joints"] is None
    assert listed[0]["source"] == "builtin"
    assert "not a link (did you mean 'fore_link'?)" in listed[0]["problems"][0]

    resp = client.get("/api/robots/two_link_arm")
    assert resp.status_code == 422
    (problem,) = resp.json()["problems"]
    assert problem.startswith(f"{tmp_path.name}/two_link_arm.yaml:")
    assert problem.endswith(
        "joint 'elbow': child 'forelink' is not a link (did you mean 'fore_link'?)"
    )
