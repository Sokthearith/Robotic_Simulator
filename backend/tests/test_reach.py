"""kinematics/reach.py and ``GET /api/robots/{name}/workspace`` (Phase 7)."""

from __future__ import annotations

import time
from collections.abc import Iterator

import numpy as np
import pytest
from fastapi.testclient import TestClient

from robotic_simulator.api.app import create_app
from robotic_simulator.hardware.manager import DeviceManager
from robotic_simulator.kinematics.reach import sample_reach
from robotic_simulator.model import RobotCatalog

CATALOG = RobotCatalog()


def test_the_same_robot_gives_the_same_points() -> None:
    model = CATALOG.load("two_link_arm")
    a, b = sample_reach(model, 200), sample_reach(model, 200)
    assert np.array_equal(a.points, b.points) and a.points.shape == (200, 3)


def test_the_two_link_arm_reaches_at_most_its_links() -> None:
    model = CATALOG.load("two_link_arm")  # 0.30 + 0.25 m, planar, tool 0.15 m up
    reach = sample_reach(model, 3000)
    assert 0.5 < reach.horizontal_reach <= 0.55 + 1e-9
    lo, hi = reach.z_range
    assert lo == pytest.approx(hi, abs=1e-9)  # a planar arm
    assert reach.reach >= reach.horizontal_reach


@pytest.fixture
def client() -> Iterator[TestClient]:
    with TestClient(create_app(web_dir=None, hardware=DeviceManager())) as c:
        yield c


def test_the_route_answers_3000_points_in_under_a_second(client: TestClient) -> None:
    client.get("/api/robots/dh_6dof/workspace?n=10")  # load the robot once
    start = time.perf_counter()
    response = client.get("/api/robots/dh_6dof/workspace?n=3000")
    took = time.perf_counter() - start
    assert response.status_code == 200 and took < 1.0
    body = response.json()
    assert len(body["points"]) == 3000 and len(body["points"][0]) == 3
    assert body["reach"] >= body["horizontal_reach"] > 0
    lo, hi = body["z_range"]
    assert lo < hi


def test_the_route_refuses_bad_requests(client: TestClient) -> None:
    assert client.get("/api/robots/nope/workspace").status_code == 404
    assert client.get("/api/robots/scara/workspace?n=0").status_code == 422
    assert client.get("/api/robots/scara/workspace?n=20001").status_code == 422
