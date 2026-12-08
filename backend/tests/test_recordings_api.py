"""``GET /api/recordings/{id}.csv`` (P5-T5, ADR-0012)."""

from __future__ import annotations

import time
from collections.abc import Iterator

import numpy as np
import pytest
from fastapi.testclient import TestClient

from robotic_simulator.api.app import create_app
from robotic_simulator.hardware.manager import DeviceManager, TelemetryFrame
from robotic_simulator.hardware.mapping import ChannelMapping
from robotic_simulator.telemetry.csv import read_csv
from robotic_simulator.telemetry.recorder import TelemetryRecorder

RATE = 500


@pytest.fixture
def recorder() -> TelemetryRecorder:
    recorder = TelemetryRecorder()
    recorder.configure("dev1", fields=["pos", "vel", "err"], rate_hz=RATE, firmware="0.5.0")
    return recorder


@pytest.fixture
def client(recorder: TelemetryRecorder) -> Iterator[TestClient]:
    manager = DeviceManager()
    manager.recorder = recorder  # type: ignore[attr-defined]  # P5-T6 makes this real
    with TestClient(create_app(web_dir=None, hardware=manager)) as c:
        yield c


def ten_seconds(recorder: TelemetryRecorder) -> str:
    rid = recorder.start(
        [ChannelMapping("shoulder", "dev1", 0), ChannelMapping("elbow", "dev1", 1)], seconds=10
    )
    for i in range(10 * RATE + 1):
        t = i / RATE
        rows = tuple(
            {"pos": np.sin(t + c), "vel": np.cos(t + c), "err": 1e-3 * c} for c in range(2)
        )
        recorder.add(TelemetryFrame("dev1", t, rows))
    return rid


def test_a_recording_downloads_as_csv_in_under_500_ms(
    client: TestClient, recorder: TelemetryRecorder
) -> None:
    rid = ten_seconds(recorder)
    client.get("/api/recordings/nothing.csv")  # warm up the app
    began = time.perf_counter()
    response = client.get(f"/api/recordings/{rid}.csv")
    elapsed = time.perf_counter() - began
    print(f"GET /api/recordings/{rid}.csv (10,000 rows): {elapsed * 1000:.0f} ms")
    assert response.status_code == 200
    assert response.headers["content-type"].startswith("text/csv")
    assert f'filename="{rid}.csv"' in response.headers["content-disposition"]
    assert elapsed < 0.5
    back = read_csv(response.text)
    original = recorder.get(rid)
    assert original is not None
    assert sum(len(trace.t) for trace in back.joints) == 10_000
    for a, b in zip(original.joints, back.joints, strict=True):
        np.testing.assert_allclose(b.fields["pos"], a.fields["pos"], rtol=0, atol=1e-9)


def test_an_unknown_id_is_404_with_a_plain_detail(client: TestClient) -> None:
    response = client.get("/api/recordings/r-99.csv")
    assert response.status_code == 404
    assert "no recording 'r-99'" in response.json()["detail"]


def test_without_a_recorder_every_id_is_unknown() -> None:
    with TestClient(create_app(web_dir=None, hardware=DeviceManager())) as c:
        response = c.get("/api/recordings/r-1.csv")
    assert response.status_code == 404
    assert "no recording 'r-1'" in response.json()["detail"]
