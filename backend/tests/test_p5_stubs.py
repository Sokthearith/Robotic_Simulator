"""Phase 5's stubs (P5-T1): the contract was in place before the handlers. A
request whose handler hadn't landed answered ``NOT_AVAILABLE`` (not
``BAD_MESSAGE``); since P5-T6 every one has its handler, so none does any more.
The CSV route answers 404 for an id it doesn't have, and the analysis functions
named the task that brought them."""

from __future__ import annotations

import json
from collections.abc import Iterator
from typing import Any

import pytest
from fastapi.testclient import TestClient

from robotic_simulator import analysis
from robotic_simulator.api.app import create_app
from robotic_simulator.hardware.manager import DeviceManager

NEW_REQUESTS: list[dict[str, Any]] = [
    # Every handler landed in P5-T6 (test_ws_tuning.py).
    {"type": "hw.telemetry_rate", "device": "dev1", "hz": 100},
    {"type": "hw.gains", "joint": "shoulder", "gains": {"kp": 1.0}},
    {"type": "hw.record.start", "seconds": 5},
    {"type": "hw.record.stop"},
    {"type": "hw.step", "joint": "shoulder", "delta": 0.05},
    {
        "type": "analysis.filter",
        "recording": "r-1",
        "joint": "shoulder",
        "field": "vel",
        "kind": "low_pass",
        "params": {"cutoff_hz": 5.0},
    },
    {"type": "analysis.sysid", "recording": "r-1", "joint": "shoulder", "model": "fopdt"},
]


@pytest.fixture
def client() -> Iterator[TestClient]:
    with TestClient(create_app(web_dir=None, hardware=DeviceManager())) as c:
        yield c


def _ask(ws: Any, rid: str, data: dict[str, Any]) -> dict[str, Any]:
    ws.send_text(json.dumps({"v": 1, "id": rid, **data}))
    while True:
        msg = ws.receive_json()
        if msg.get("re") == rid:
            return msg


def test_every_phase_5_request_has_its_handler(client: TestClient) -> None:
    """Without a robot or a device each is refused, for its own reason, not ``NOT_AVAILABLE``."""
    with client.websocket_connect("/ws") as ws:
        _ask(ws, "hello", {"type": "session.hello", "client": "test", "version": "0"})
        for i, request in enumerate(NEW_REQUESTS):
            answer = _ask(ws, f"r{i}", request)
            assert answer["type"] == "error", answer
            assert answer["code"] != "NOT_AVAILABLE", answer
        # The session carries on as before.
        assert _ask(ws, "ports", {"type": "hw.ports.list"})["type"] == "hw.ports"


def test_a_bad_new_request_is_still_a_bad_message(client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        answer = _ask(ws, "bad", {"type": "hw.gains", "joint": "shoulder", "gains": {"kp": -1}})
        assert answer["code"] == "BAD_MESSAGE"


def test_the_recording_csv_route_answers_404_for_an_unknown_id(client: TestClient) -> None:
    response = client.get("/api/recordings/r-1.csv")
    assert response.status_code == 404


@pytest.mark.parametrize(
    ("name", "task"),
    [
        ("step_metrics", "P5-T2"),
        ("tracking_error", "P5-T2"),
        ("low_pass", "P5-T2"),
        ("kalman_velocity", "P5-T2"),
        ("r_from_resolution", "P5-T2"),
        ("fit_model", "P5-T3"),
    ],
)
def test_analysis_functions_name_the_task_that_brings_them(name: str, task: str) -> None:
    try:
        getattr(analysis, name)
    except NotImplementedError as exc:
        assert task in str(exc)
    # Once the task has landed the function exists, and this test has done its job.
