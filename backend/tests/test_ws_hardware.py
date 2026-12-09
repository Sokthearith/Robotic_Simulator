"""The WebSocket hardware API (Phase 2, P2-T6) end to end, against FakeDevice.

Every test runs the real app (``create_app``) with an in-process FakeDevice
(``hw.connect {transport: "fake"}``), and looks at what the device received
through ``app.state.hardware`` (the ``DeviceManager``).

Acceptance (Phase 2 plan, Step 3): two clients (controller and
observer), the observer's STOP, STOP on socket close, ``hw.disconnect`` and
shutdown, STOP latency under streaming telemetry, ``state.collision`` for
every robot, and no motion in hardware mode before the motors are enabled
(``HW_NOT_READY`` since Phase 3; motion itself is tested in test_ws_motion.py).
"""

from __future__ import annotations

import json
import time
from collections.abc import Iterator
from pathlib import Path
from typing import Any

import anyio
import pytest
from fastapi.testclient import TestClient

from robotic_simulator.api.app import create_app
from robotic_simulator.hardware import discovery
from robotic_simulator.hardware.devices.fake import FakeDevice
from robotic_simulator.hardware.manager import ConnectSpec, DeviceManager

ROBOTS = Path(__file__).resolve().parents[2] / "robots"
BASELINE = Path(__file__).parent / "golden" / "v4_interference.json"
COLLIDING_POSE = next(
    p["q"] for p in json.loads(BASELINE.read_text("utf-8"))["articulated"]["poses"] if p["hits"]
)
STREAMING = {"hw.status", "hw.telemetry"}


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------
def recv(ws: Any, timeout: float = 2.0) -> dict[str, Any]:
    """The next message, or fail after ``timeout`` (the test client has no timeout)."""

    async def get() -> Any:
        with anyio.fail_after(timeout):
            return await ws._send_rx.receive()

    message = ws.portal.call(get)
    ws._raise_on_close(message)
    return json.loads(message["text"])


def wait_for(ws: Any, type_: str, timeout: float = 2.0, **match: Any) -> dict[str, Any]:
    """The next message of ``type_`` (with ``match`` fields), skipping others."""
    deadline = time.monotonic() + timeout
    while True:
        msg = recv(ws, max(0.01, deadline - time.monotonic()))
        if msg["type"] == type_ and all(msg.get(k) == v for k, v in match.items()):
            return msg


def reply(ws: Any, timeout: float = 2.0) -> dict[str, Any]:
    """The next message that isn't streamed (``hw.status``, ``hw.telemetry``)."""
    deadline = time.monotonic() + timeout
    while True:
        msg = recv(ws, max(0.01, deadline - time.monotonic()))
        if msg["type"] not in STREAMING:
            return msg


def send(ws: Any, **data: Any) -> None:
    ws.send_json({"v": 1, **data})


def ask(ws: Any, **data: Any) -> dict[str, Any]:
    """Send a request with an id; return the message answering it."""
    rid = f"r{time.monotonic_ns()}"
    send(ws, id=rid, **data)
    deadline = time.monotonic() + 3.0
    while True:
        msg = recv(ws, max(0.01, deadline - time.monotonic()))
        if msg.get("re") == rid:
            return msg


def exchange(ws: Any, **data: Any) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    """``ask``, plus the other non-streamed messages around the reply (in order)."""
    rid = f"r{time.monotonic_ns()}"
    send(ws, id=rid, **data)
    around: list[dict[str, Any]] = []
    deadline = time.monotonic() + 3.0
    while True:
        msg = recv(ws, max(0.01, deadline - time.monotonic()))
        if msg.get("re") == rid:
            return msg, [*around, *drain(ws, quiet=0.1)]
        if msg["type"] not in STREAMING:
            around.append(msg)


def hello(ws: Any) -> list[dict[str, Any]]:
    """``session.hello``; returns the ``hw.device`` messages that follow the welcome."""
    welcome = ask(ws, type="session.hello", client="test", version="0")
    assert welcome["type"] == "session.welcome"
    return [m for m in drain(ws) if m["type"] == "hw.device"]


def drain(ws: Any, quiet: float = 0.05, limit: float = 1.0) -> list[dict[str, Any]]:
    """Non-streamed messages until none has arrived for ``quiet`` seconds (at most ``limit``)."""
    out: list[dict[str, Any]] = []
    end = time.monotonic() + limit
    last = time.monotonic()
    while (now := time.monotonic()) < end and now - last < quiet:
        try:
            msg = recv(ws, max(0.001, min(end, last + quiet) - now))
        except TimeoutError:
            break
        if msg["type"] not in STREAMING:
            out.append(msg)
            last = time.monotonic()
    return out


def connect_fake(ws: Any, channels: int = 2) -> dict[str, Any]:
    device = ask(ws, type="hw.connect", transport="fake", channels=channels)
    assert device["type"] == "hw.device", device
    return device


def fake(app: Any, device: str) -> FakeDevice:
    dev = app.state.hardware.devices[device]
    assert dev.fake is not None
    return dev.fake


def homed(device: FakeDevice) -> FakeDevice:
    """Mark every channel homed, as if each joint got ``hw.set_zero`` (SAFETY.md rule 8:
    ``hw.enable`` needs it). Tests about homing itself use ``hw.set_zero`` instead."""
    for c in device.channels:
        c.homed = True
    return device


def stops_after(device: FakeDevice, start: int) -> list[Any]:
    return [x for x in device.received[start:] if x.message.t == "STOP"]


def until(condition: Any, timeout: float = 1.0) -> None:
    deadline = time.monotonic() + timeout
    while not condition():
        if time.monotonic() > deadline:
            raise AssertionError("condition not met in time")
        time.sleep(0.005)


@pytest.fixture
def app() -> Any:
    return create_app(web_dir=None, hardware=DeviceManager(status_period=0.2))


@pytest.fixture
def client(app: Any) -> Iterator[TestClient]:
    with TestClient(app) as c:
        yield c


# ---------------------------------------------------------------------------
# Connecting, ports, mapping
# ---------------------------------------------------------------------------
def test_connect_a_fake_device(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        assert hello(ws) == []
        device = connect_fake(ws)
        assert device["status"] == "connected"
        assert device["control"] == "you"
        assert device["info"]["channels"] == 2 and device["info"]["protocol"] == 0
        assert [c["ch"] for c in device["capabilities"]["channels"]] == [0, 1]
        assert device["faults"] == []
        assert device["telemetry"] == ["pos", "vel", "cur", "err", "out"]
        # Motors start disabled (SAFETY.md rule 1): STOP disable right after the handshake.
        first = fake(app, device["device"]).received
        assert any(x.message.t == "STOP" and x.message.mode == "disable" for x in first)
        # No second hw.device for the same change: the reply was the announcement.
        assert [m for m in drain(ws) if m["type"] == "hw.device"] == []
        status = wait_for(ws, "hw.status")
        assert status["device"] == device["device"] and status["link"] == "ok"
        telemetry = wait_for(ws, "hw.telemetry")
        assert len(telemetry["channels"]) == 2
        assert set(telemetry["channels"][0]) == {"pos", "vel", "cur", "err", "out"}


def test_connect_errors() -> None:
    app = create_app(web_dir=None)
    with TestClient(app) as client, client.websocket_connect("/ws") as ws:
        tcp = ask(ws, type="hw.connect", transport="tcp")  # no host (tcp works since Phase 4)
        assert (tcp["type"], tcp["code"]) == ("error", "BAD_MESSAGE")
        no_port = ask(ws, type="hw.connect", transport="serial")
        assert (no_port["type"], no_port["code"]) == ("error", "BAD_MESSAGE")
        missing = ask(ws, type="hw.connect", transport="serial", port="/dev/does-not-exist")
        assert (missing["type"], missing["code"]) == ("error", "HW_NOT_CONNECTED")
        too_many = ask(ws, type="hw.connect", transport="fake", channels=8)
        assert (too_many["type"], too_many["code"]) == ("error", "BAD_MESSAGE")


def test_ports_list(client: TestClient, monkeypatch: pytest.MonkeyPatch) -> None:
    ports = [
        discovery.PortInfo("/dev/ttyUSB0", "CP2102", "10C4:EA60", "Silicon Labs", "1", "ESP32"),
        discovery.PortInfo("/dev/ttyS0", "/dev/ttyS0", None, None, None, None),
    ]
    monkeypatch.setattr(discovery, "list_ports", lambda: ports)
    with client.websocket_connect("/ws") as ws:
        msg = ask(ws, type="hw.ports.list")
        assert msg["type"] == "hw.ports"
        assert msg["ports"] == [
            {
                "port": "/dev/ttyUSB0",
                "description": "CP2102",
                "vid_pid": "10C4:EA60",
                "manufacturer": "Silicon Labs",
                "serial_number": "1",
                "hint": "ESP32",
            },
            {"port": "/dev/ttyS0", "description": "/dev/ttyS0"},
        ]


def test_map_validates_and_stores_without_motion(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        no_robot = ask(ws, type="hw.map", joint="shoulder", device="dev1", channel=0)
        assert no_robot["code"] == "NO_ROBOT"
        ask(ws, type="session.load_robot", name="two_link_arm")
        dev = connect_fake(ws)["device"]
        device = fake(app, dev)
        before = len(device.received)

        def error(**kw: Any) -> str:
            msg = ask(ws, type="hw.map", **kw)
            assert msg["type"] == "error", msg
            return msg["code"]

        assert error(joint="sholder", device=dev, channel=0) == "BAD_MESSAGE"
        assert error(joint="shoulder", device="nope", channel=0) == "HW_NOT_CONNECTED"
        assert error(joint="shoulder", device=dev, channel=2) == "BAD_MESSAGE"
        assert error(joint="shoulder", device=dev) == "BAD_MESSAGE"
        assert error(joint="shoulder", device=dev, channel=0, gear_ratio=0) == "BAD_MESSAGE"
        assert error(joint="shoulder", device=dev, channel=0, direction=2) == "BAD_MESSAGE"

        mapped = ask(
            ws, type="hw.map", joint="elbow", device=dev, channel=1, gear_ratio=5.18, direction=-1
        )
        assert mapped["type"] == "hw.mapping"
        ask(ws, type="hw.map", joint="shoulder", device=dev, channel=0)
        both = ask(ws, type="hw.map", joint="shoulder", device=dev, channel=0, zero_offset=0.1)
        assert [(j["joint"], j["channel"]) for j in both["joints"]] == [
            ("shoulder", 0),
            ("elbow", 1),
        ]
        assert both["joints"][1] == {
            "joint": "elbow",
            "device": dev,
            "channel": 1,
            "gear_ratio": 5.18,
            "direction": -1,
            "zero_offset": 0.0,
        }
        assert error(joint="elbow", device=dev, channel=0) == "BAD_MESSAGE"  # channel taken
        unmapped = ask(ws, type="hw.map", joint="elbow")
        assert [j["joint"] for j in unmapped["joints"]] == ["shoulder"]
        # Mapping is bookkeeping: nothing but heartbeats reached the device.
        sent = {x.message.t for x in device.received[before:]}
        assert sent <= {"HEARTBEAT", "GET_STATUS"}

        # A new robot drops the mapping; so does the device going away.
        reloaded = ask(ws, type="session.load_robot", name="two_link_arm")
        assert reloaded["type"] == "session.robot_loaded"
        assert wait_for(ws, "hw.mapping")["joints"] == []
        ask(ws, type="hw.map", joint="elbow", device=dev, channel=1)
        gone, after = exchange(ws, type="hw.disconnect", device=dev)
        assert gone["status"] == "disconnected"
        assert [(m["type"], m.get("joints")) for m in after] == [("hw.mapping", [])]


# ---------------------------------------------------------------------------
# Controller and observer (SAFETY.md rule 10)
# ---------------------------------------------------------------------------
def test_the_second_client_observes_and_can_stop(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as a, client.websocket_connect("/ws") as b:
        hello(a)
        hello(b)
        dev = connect_fake(a)["device"]
        seen = wait_for(b, "hw.device", device=dev)
        assert seen["control"] == "other" and seen["status"] == "connected"
        # The observer gets the streams...
        assert wait_for(b, "hw.status")["device"] == dev
        assert wait_for(b, "hw.telemetry")["device"] == dev
        # ...HW_BUSY for control...
        for msg in (
            {"type": "hw.disconnect", "device": dev},
            {"type": "hw.clear_fault", "device": dev},
        ):
            refused = ask(b, **msg)
            assert (refused["type"], refused["code"]) == ("error", "HW_BUSY")
        assert ask(b, type="session.set_mode", mode="hardware")["code"] == "HW_BUSY"
        # ...and STOP is not refused: it reaches the device like the controller's.
        device = fake(app, dev)
        start = len(device.received)
        stopped = ask(b, type="hw.stop")
        assert stopped == {"v": 1, "type": "hw.stopped", "re": stopped["re"], "devices": [dev]}
        assert len(stops_after(device, start)) == 1
        # A client that connects later sees the device after its hello.
        with client.websocket_connect("/ws") as c:
            [late] = hello(c)
            assert (late["device"], late["control"]) == (dev, "other")


def test_closing_the_controlling_socket_stops_and_frees_the_device(
    app: Any, client: TestClient
) -> None:
    with client.websocket_connect("/ws") as observer:
        hello(observer)
        with client.websocket_connect("/ws") as controller:
            dev = connect_fake(controller)["device"]
            wait_for(observer, "hw.device", device=dev)
            device = fake(app, dev)
            start = len(device.received)
        until(lambda: stops_after(device, start))
        [stop] = stops_after(device, start)
        assert stop.message.mode == "disable"
        freed = wait_for(observer, "hw.device", device=dev)
        assert (freed["status"], freed["control"]) == ("connected", "none")
        # The device is free: hardware mode takes control of it.
        mode, around = exchange(observer, type="session.set_mode", mode="hardware")
        assert mode == {"v": 1, "type": "session.mode", "re": mode["re"], "mode": "hardware"}
        assert [(m["type"], m["control"]) for m in around] == [("hw.device", "you")]


def test_a_stop_sent_just_before_closing_still_reaches_the_device(
    app: Any, client: TestClient
) -> None:
    # Review of #32 by w3: STOP requests in flight are awaited, not cancelled.
    with client.websocket_connect("/ws") as controller:
        dev = connect_fake(controller)["device"]
        device = fake(app, dev)
        for _ in range(10):
            start = len(device.received)
            with client.websocket_connect("/ws") as observer:
                send(observer, type="hw.stop")
            until(lambda start=start: stops_after(device, start))
            assert stops_after(device, start)[0].message.mode == "decel"


def test_the_last_socket_closing_disconnects_with_stop(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        dev = connect_fake(ws)["device"]
        device = fake(app, dev)
        start = len(device.received)
    until(lambda: dev not in app.state.hardware.devices)
    assert [x.message.mode for x in stops_after(device, start)] == ["disable"]


def test_hw_disconnect_stops_first(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        dev = connect_fake(ws)["device"]
        device = fake(app, dev)
        start = len(device.received)
        gone = ask(ws, type="hw.disconnect", device=dev)
        assert (gone["type"], gone["status"]) == ("hw.device", "disconnected")
        assert gone["reason"] == "disconnected by the user"
        assert [x.message.mode for x in stops_after(device, start)] == ["disable"]
        assert ask(ws, type="hw.disconnect", device=dev)["code"] == "HW_NOT_CONNECTED"


def test_backend_shutdown_stops_every_device() -> None:
    app = create_app(web_dir=None)
    manager: DeviceManager = app.state.hardware
    with TestClient(app) as client:
        dev = client.portal.call(manager.connect, "a session", ConnectSpec("fake"))
        device = dev.fake
        assert device is not None
        start = len(device.received)
    # Leaving the block ran the app's shutdown.
    assert [x.message.mode for x in stops_after(device, start)] == ["disable"]
    assert manager.devices == {}


def test_stop_jumps_ahead_of_a_slow_request(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        dev = connect_fake(ws)["device"]
        device = fake(app, dev)
        device.reply_delay = 0.08  # every reply comes late, so clear_fault takes a while
        send(ws, id="slow", type="hw.clear_fault", device=dev)
        send(ws, id="stop", type="hw.stop")
        first = reply(ws)
        assert (first["type"], first["re"]) == ("hw.stopped", "stop")
        assert reply(ws)["re"] == "slow"


# ---------------------------------------------------------------------------
# STOP latency under load
# ---------------------------------------------------------------------------
def test_stop_reaches_the_device_within_20_ms_under_200_hz_telemetry() -> None:
    app = create_app(web_dir=None, hardware=DeviceManager(telemetry_hz=200, status_period=0.2))
    with TestClient(app) as client, client.websocket_connect("/ws") as ws:
        dev = connect_fake(ws)["device"]
        device = fake(app, dev)
        t0 = time.monotonic()
        frames = [m for m in drain_for(ws, 0.5) if m["type"] == "hw.telemetry"]
        rate = len(frames) / (time.monotonic() - t0)
        # The device link carries 200 Hz; the browser gets at most 100 (P5-T6).
        assert rate > 80, rate
        latencies = []
        for _ in range(10):
            start = len(device.received)
            sent_at = time.monotonic()
            send(ws, type="hw.stop")
            until(lambda start=start: stops_after(device, start), timeout=0.5)
            latencies.append(stops_after(device, start)[0].time - sent_at)
            drain_for(ws, 0.05)
        assert max(latencies) < 0.020, latencies


def drain_for(ws: Any, seconds: float) -> list[dict[str, Any]]:
    out, deadline = [], time.monotonic() + seconds
    while (left := deadline - time.monotonic()) > 0:
        try:
            out.append(recv(ws, left))
        except TimeoutError:
            break
    return out


# ---------------------------------------------------------------------------
# Faults, modes, NOT_AVAILABLE
# ---------------------------------------------------------------------------
def test_faults_reach_every_client_and_clear(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as a, client.websocket_connect("/ws") as b:
        dev = connect_fake(a)["device"]
        fake(app, dev).inject_fault("ENCODER", 1)
        for ws in (a, b):
            fault = wait_for(ws, "hw.fault")
            assert (fault["device"], fault["channel"], fault["code"]) == (dev, 1, "ENCODER")
        cleared = ask(a, type="hw.clear_fault", device=dev, channel=1)
        assert (cleared["type"], cleared["faults"]) == ("hw.device", [])
        assert wait_for(b, "hw.device", device=dev)["faults"] == []


def test_hardware_mode_needs_a_device_and_moves_nothing_yet(client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        ask(ws, type="session.load_robot", name="two_link_arm")
        drain(ws)
        assert ask(ws, type="session.set_mode", mode="hardware")["code"] == "HW_NOT_CONNECTED"
        dev = connect_fake(ws)["device"]
        assert ask(ws, type="session.set_mode", mode="hardware")["mode"] == "hardware"
        # Phase 3: nothing moves until the motors are enabled, and enabling
        # needs every joint mapped (HW_NOT_READY, was NOT_AVAILABLE in Phase 2).
        for msg in (
            {"type": "joints.command", "q": [0.1, 0.2]},
            {"type": "joints.home"},
            {"type": "ik.solve", "target": {"xyz": [0.3, 0.2, 0.15]}},
            {"type": "hw.enable"},
            {"type": "hw.jog", "joint": "shoulder", "delta": 0.05},
        ):
            refused = ask(ws, **msg)
            assert (refused["type"], refused["code"]) == ("error", "HW_NOT_READY"), msg
        # Solving without moving still works in hardware mode.
        assert ask(ws, type="ik.solve", target={"xyz": [0.3, 0.2, 0.15]}, apply=False)["ok"]
        # Losing the device puts the session back in simulation mode.
        gone, after = exchange(ws, type="hw.disconnect", device=dev)
        assert gone["status"] == "disconnected"
        after = [m for m in after if m["type"] != "state"]  # streamed in hardware mode
        assert [(m["type"], m.get("mode")) for m in after] == [("session.mode", "simulation")]
        send(ws, type="joints.home")  # answered by a state, which has no re
        assert wait_for(ws, "state")["mode"] == "simulation"


def test_not_available_without_a_device(client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        # Phase 3: HW_NOT_READY outside hardware mode (was NOT_AVAILABLE in Phase 2).
        assert ask(ws, type="hw.enable")["code"] == "HW_NOT_READY"
        assert ask(ws, type="hw.disable")["enabled"] is False
        assert ask(ws, type="hw.jog", joint="q1", delta=0.05)["code"] == "NO_ROBOT"
        stopped = ask(ws, type="hw.stop")
        assert (stopped["type"], stopped["devices"]) == ("hw.stopped", [])


# ---------------------------------------------------------------------------
# Collision in every state
# ---------------------------------------------------------------------------
# Built-in robots only: the app under test has its own empty user folder, so a
# draft in the developer's ~/.robotic_simulator would not load there.
@pytest.mark.parametrize("name", sorted(p.stem for p in ROBOTS.glob("*.yaml")))
def test_state_carries_the_collision_check_for_every_robot(client: TestClient, name: str) -> None:
    with client.websocket_connect("/ws") as ws:
        ask(ws, type="session.load_robot", name=name)
        state = wait_for(ws, "state")
        assert state["collision"] == {"ok": True, "pairs": []}  # every robot is clear at home


def test_state_reports_a_collision(client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        ask(ws, type="session.load_robot", name="articulated")
        drain(ws)
        # A pose where the browser's v4 check finds a contact (golden baseline).
        send(ws, type="joints.command", q=COLLIDING_POSE)
        deadline = time.monotonic() + 5
        while True:
            state = wait_for(ws, "state", timeout=max(0.1, deadline - time.monotonic()))
            if not any(state["qd"]):
                break
        assert state["collision"]["ok"] is False
        assert state["collision"]["pairs"]
