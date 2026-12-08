"""Motion in hardware mode over the WebSocket API (Phase 3, P3-T8), against FakeDevice.

Every test runs the real app with an in-process FakeDevice (``hw.connect
{transport: "fake"}``) and checks what the device received
(``FakeDevice.received``). Acceptance (docs/PLAN-phase-3.md, Step 4):

- ``hw.enable``: ``HW_NOT_READY`` with an unmapped joint, ``HW_FAULT`` with a
  latched fault, else ``CONFIGURE_JOINT`` per mapped channel, then ``ENABLE``;
- the speed is capped at 25 % of the joint limit until ``hw.speed``;
- a target outside the limits, or one that collides (articulated arm, a
  colliding pose of the v4 sweep), sends nothing and returns the error;
- ``hw.jog`` of +5° moves exactly that channel by 5° × gear × direction; +6°
  is refused;
- ``state.q`` follows the device's telemetry (mapped), ``q_cmd`` is the last
  accepted target, and the state streams all the time in hardware mode;
- leaving hardware mode sends ``STOP disable``; a fault ends motion until
  ``hw.clear_fault`` and ``hw.enable``.
"""

from __future__ import annotations

import json
import math
import time
from collections.abc import Iterator
from pathlib import Path
from typing import Any

import pytest
from fastapi.testclient import TestClient
from test_ws_hardware import (
    ask,
    connect_fake,
    exchange,
    fake,
    homed,
    recv,
    send,
    until,
    wait_for,
)

from robotic_simulator.api import schemas as s
from robotic_simulator.api.app import create_app
from robotic_simulator.hardware.devices.fake import FakeDevice
from robotic_simulator.hardware.manager import DeviceManager
from robotic_simulator.model import RobotCatalog

DEG = math.radians
CONTRACT = Path(__file__).parent / "contract" / "ws_examples.json"
BASELINE = Path(__file__).parent / "golden" / "v4_interference.json"

# two_link_arm: shoulder 120 deg/s, 360 deg/s², elbow 180 deg/s, 540 deg/s², both ±150°.
SHOULDER = {"gear_ratio": 5.0, "direction": -1, "zero_offset": 0.1}
ELBOW = {"gear_ratio": 2.0, "direction": 1, "zero_offset": 0.0}


def _colliding_pose() -> list[float]:
    """A pose of the v4 sweep where v4 finds a contact, inside every joint limit."""
    model = RobotCatalog().load("articulated")
    poses = json.loads(BASELINE.read_text("utf-8"))["articulated"]["poses"]
    for pose in poses:
        inside = all(
            j.limits.lower <= v <= j.limits.upper  # type: ignore[operator]
            for j, v in zip(model.moving_joints, pose["q"], strict=True)
        )
        if pose["hits"] and inside:
            return list(pose["q"])
    raise AssertionError("no colliding pose inside the limits in the v4 sweep")


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------
@pytest.fixture
def app() -> Any:
    return create_app(web_dir=None, hardware=DeviceManager(status_period=None))


@pytest.fixture
def client(app: Any) -> Iterator[TestClient]:
    with TestClient(app) as c:
        yield c


def sent(device: FakeDevice, t: str, start: int = 0) -> list[Any]:
    """The messages of type ``t`` the device received from index ``start`` on."""
    return [x.message for x in device.received[start:] if x.message.t == t]


def motion(device: FakeDevice, start: int) -> list[str]:
    """Every motion or configuration message received since ``start``."""
    kinds = {"CONFIGURE_JOINT", "ENABLE", "SET_POSITION", "SET_VELOCITY", "SET_ZERO"}
    return [x.message.t for x in device.received[start:] if x.message.t in kinds]


def two_link(ws: Any, app: Any, *, mode: str = "hardware") -> tuple[str, FakeDevice]:
    """two_link_arm on a 2-channel FakeDevice, both joints mapped (not enabled)."""
    assert ask(ws, type="session.load_robot", name="two_link_arm")["type"] == "session.robot_loaded"
    dev = connect_fake(ws, channels=2)["device"]
    ask(ws, type="hw.map", joint="shoulder", device=dev, channel=0, **SHOULDER)
    ask(ws, type="hw.map", joint="elbow", device=dev, channel=1, **ELBOW)
    if mode == "hardware":
        assert ask(ws, type="session.set_mode", mode="hardware")["mode"] == "hardware"
    return dev, homed(fake(app, dev))


def enable(ws: Any) -> dict[str, Any]:
    reply = ask(ws, type="hw.enable")
    assert reply == {"v": 1, "type": "hw.motion", "re": reply["re"], "enabled": True, "speed": 0.25}
    return reply


def to_actuator(q: float, gear_ratio: float, direction: int, zero_offset: float) -> float:
    return (q + zero_offset) * direction * gear_ratio


def to_joint(a: float, gear_ratio: float, direction: int, zero_offset: float) -> float:
    return a / (direction * gear_ratio) - zero_offset


def latest_state(ws: Any, timeout: float = 1.0) -> dict[str, Any]:
    """A state message sent after this call."""
    deadline = time.monotonic() + timeout
    t0 = None
    while True:
        msg = wait_for(ws, "state", timeout=max(0.05, deadline - time.monotonic()))
        if t0 is None:
            t0 = msg["t"]
        elif msg["t"] > t0:
            return msg


def nothing_sent(device: FakeDevice, start: int, wait: float = 0.15) -> None:
    time.sleep(wait)  # anything handed to the loop has reached the device by now
    assert motion(device, start) == []


# ---------------------------------------------------------------------------
# Contract
# ---------------------------------------------------------------------------
def test_the_contract_examples_cover_every_new_message_and_code() -> None:
    examples = json.loads(CONTRACT.read_text("utf-8"))
    client_types = {e["type"] for e in examples["client"]}
    server_types = {e["type"] for e in examples["server"]}
    assert {"hw.enable", "hw.disable", "hw.speed", "hw.jog", "hw.set_zero"} <= client_types
    assert {"hw.motion", "hw.zeroed"} <= server_types
    codes = {e["code"] for e in examples["server"] if e["type"] == "error"}
    assert {"OUT_OF_LIMITS", "COLLISION", "HW_NOT_READY"} <= codes
    hardware_state = next(
        e for e in examples["server"] if e["type"] == "state" and e["source"] == "hardware"
    )
    assert {"enabled", "speed", "stale"} <= set(hardware_state)
    for e in examples["client"]:
        assert s.client_message_adapter.validate_python(e).type == e["type"]
    for e in examples["server"]:
        assert s.dump(s.server_message_adapter.validate_python(e)) == e


@pytest.mark.parametrize("fraction", [0.0, 0.04, 1.01, -0.5])
def test_hw_speed_outside_its_range_is_a_bad_message(client: TestClient, fraction: float) -> None:
    with client.websocket_connect("/ws") as ws:
        assert ask(ws, type="hw.speed", fraction=fraction)["code"] == "BAD_MESSAGE"


# ---------------------------------------------------------------------------
# hw.enable
# ---------------------------------------------------------------------------
def test_enable_needs_hardware_mode_and_every_joint_mapped(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        dev, device = two_link(ws, app, mode="simulation")
        start = len(device.received)
        refused = ask(ws, type="hw.enable")
        assert (refused["code"], "hardware mode" in refused["message"]) == ("HW_NOT_READY", True)
        ask(ws, type="session.set_mode", mode="hardware")
        ask(ws, type="hw.map", joint="elbow")  # unmap the elbow
        refused = ask(ws, type="hw.enable")
        assert refused["code"] == "HW_NOT_READY"
        assert refused["details"] == ["elbow"]
        nothing_sent(device, start)
        assert not any(c.enabled for c in device.channels)


def test_enable_refuses_while_a_fault_is_latched(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        dev, device = two_link(ws, app)
        device.inject_fault("ENCODER", 1)
        wait_for(ws, "hw.fault")
        start = len(device.received)
        refused = ask(ws, type="hw.enable")
        assert refused["code"] == "HW_FAULT"
        assert refused["details"] == [f"{dev} channel 1: ENCODER"]
        nothing_sent(device, start)
        # Rule 4: clear it, then enable.
        assert ask(ws, type="hw.clear_fault", device=dev)["faults"] == []
        enable(ws)
        assert all(c.enabled for c in device.channels)


def test_enable_configures_every_mapped_channel_then_enables(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        dev, device = two_link(ws, app)
        start = len(device.received)
        enable(ws)
        assert motion(device, start) == ["CONFIGURE_JOINT"] * 2 + ["ENABLE"] * 2
        shoulder, elbow = sent(device, "CONFIGURE_JOINT", start)
        assert (shoulder.ch, elbow.ch) == (0, 1)
        # The robot file's limits, through the mapping (rule 2). Direction -1 swaps the ends.
        lo, hi = (to_actuator(v, **SHOULDER) for v in (DEG(150), DEG(-150)))
        assert shoulder.limits.min == pytest.approx(lo)
        assert shoulder.limits.max == pytest.approx(hi)
        assert shoulder.limits.vel == pytest.approx(DEG(120) * 5)
        assert shoulder.limits.acc == pytest.approx(DEG(360) * 5)
        assert elbow.limits.vel == pytest.approx(DEG(180) * 2)
        assert elbow.limits.acc == pytest.approx(DEG(540) * 2)
        assert [m.ch for m in sent(device, "ENABLE", start)] == [0, 1]
        assert all(c.enabled for c in device.channels)
        # Enabling again changes nothing.
        start = len(device.received)
        enable(ws)
        nothing_sent(device, start)


# ---------------------------------------------------------------------------
# Speed cap, limits, collisions
# ---------------------------------------------------------------------------
def test_speed_is_capped_at_25_percent_until_hw_speed(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        dev, device = two_link(ws, app)
        assert ask(ws, type="hw.speed", fraction=0.5)["code"] == "HW_NOT_READY"  # not enabled
        enable(ws)
        start = len(device.received)
        send(ws, type="joints.command", q=[0.3, -0.2])
        until(lambda: len(sent(device, "SET_POSITION", start)) == 2)
        shoulder, elbow = sent(device, "SET_POSITION", start)
        # The shoulder sets the move time and runs at its cap; the elbow, synchronized
        # to arrive with it, is slower (test_sync_moves.py checks the value).
        assert shoulder.vel_max == pytest.approx(0.25 * DEG(120) * 5)
        assert 0 < elbow.vel_max < 0.25 * DEG(180) * 2
        assert shoulder.pos == pytest.approx(to_actuator(0.3, **SHOULDER))
        assert elbow.pos == pytest.approx(to_actuator(-0.2, **ELBOW))

        faster = ask(ws, type="hw.speed", fraction=0.5)
        assert (faster["type"], faster["enabled"], faster["speed"]) == ("hw.motion", True, 0.5)
        assert latest_state(ws)["speed"] == 0.5
        start = len(device.received)
        send(ws, type="joints.command", q=[0.1, 0.0])
        until(lambda: len(sent(device, "SET_POSITION", start)) == 2)
        shoulder, elbow = sent(device, "SET_POSITION", start)
        assert shoulder.vel_max == pytest.approx(0.5 * DEG(120) * 5)
        assert 0 < elbow.vel_max < 0.5 * DEG(180) * 2

        # Every enable starts at 25 % again (rule 9).
        ask(ws, type="hw.disable")
        assert enable(ws)["speed"] == 0.25


def test_a_target_outside_the_limits_sends_nothing(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        dev, device = two_link(ws, app)
        enable(ws)
        start = len(device.received)
        refused = ask(ws, type="joints.command", q=[3.0, 0.0])
        assert refused["code"] == "OUT_OF_LIMITS"
        assert refused["details"] == ["shoulder: 3 is outside [-2.61799, 2.61799] rad"]
        nothing_sent(device, start)
        assert latest_state(ws)["q_cmd"] == pytest.approx([-0.1, 0.0], abs=1e-9)


def test_a_colliding_target_sends_nothing(app: Any, client: TestClient) -> None:
    pose = _colliding_pose()
    with client.websocket_connect("/ws") as ws:
        ask(ws, type="session.load_robot", name="articulated")
        dev = connect_fake(ws, channels=6)["device"]
        device = homed(fake(app, dev))
        joints = RobotCatalog().load("articulated").joint_order
        for ch, joint in enumerate(joints):
            ask(ws, type="hw.map", joint=joint, device=dev, channel=ch)
        ask(ws, type="session.set_mode", mode="hardware")
        enable(ws)
        start = len(device.received)
        refused = ask(ws, type="joints.command", q=pose)
        assert refused["code"] == "COLLISION"
        assert refused["details"] and all(" and " in d for d in refused["details"])
        assert any(d.endswith(" and floor") for d in refused["details"])
        nothing_sent(device, start)
        # A clear target goes out: the check isn't refusing everything.
        send(ws, type="joints.command", q=[0.1, 0.2, -0.3, 0.0, 0.0, 0.0])
        until(lambda: len(sent(device, "SET_POSITION", start)) == 6)


def test_ik_moves_the_hardware_only_with_apply(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        dev, device = two_link(ws, app)
        target = {"xyz": [0.35, 0.25, 0.15]}
        assert ask(ws, type="ik.solve", target=target)["code"] == "HW_NOT_READY"
        enable(ws)
        start = len(device.received)
        solved = ask(ws, type="ik.solve", target=target, apply=False)
        assert (solved["type"], solved["ok"]) == ("ik.result", True)
        nothing_sent(device, start)
        moved = ask(ws, type="ik.solve", target=target)
        assert moved["ok"]
        until(lambda: len(sent(device, "SET_POSITION", start)) == 2)
        shoulder = sent(device, "SET_POSITION", start)[0]
        assert shoulder.pos == pytest.approx(to_actuator(moved["q"][0], **SHOULDER))


# ---------------------------------------------------------------------------
# hw.jog
# ---------------------------------------------------------------------------
def test_jog_moves_one_channel_by_5_degrees_times_gear_and_direction(
    app: Any, client: TestClient
) -> None:
    with client.websocket_connect("/ws") as ws:
        dev, device = two_link(ws, app)
        assert ask(ws, type="hw.jog", joint="shoulder", delta=DEG(5))["code"] == "HW_NOT_READY"
        enable(ws)
        before = [c.pos for c in device.channels]
        start = len(device.received)
        jogged = ask(ws, type="hw.jog", joint="shoulder", delta=DEG(5))
        assert (jogged["type"], jogged["source"]) == ("state", "hardware")
        until(lambda: len(sent(device, "SET_POSITION", start)) == 2)
        shoulder, elbow = sent(device, "SET_POSITION", start)
        assert shoulder.pos - before[0] == pytest.approx(DEG(5) * 5 * -1, abs=1e-9)
        assert elbow.pos == pytest.approx(before[1], abs=1e-9)  # the other channel holds
        assert jogged["q_cmd"][0] == pytest.approx(-0.1 + DEG(5), abs=1e-9)

        start = len(device.received)
        too_far = ask(ws, type="hw.jog", joint="shoulder", delta=DEG(6))
        assert too_far["code"] == "BAD_MESSAGE"
        assert ask(ws, type="hw.jog", joint="elbow", delta=-DEG(6))["code"] == "BAD_MESSAGE"
        assert ask(ws, type="hw.jog", joint="wrist", delta=0.01)["code"] == "BAD_MESSAGE"
        nothing_sent(device, start)
        # Jogs add up from the last command.
        ask(ws, type="hw.jog", joint="shoulder", delta=-DEG(5))
        assert latest_state(ws)["q_cmd"][0] == pytest.approx(-0.1, abs=1e-9)


def test_jog_is_refused_in_simulation_mode(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        two_link(ws, app, mode="simulation")
        assert ask(ws, type="hw.jog", joint="shoulder", delta=0.01)["code"] == "HW_NOT_READY"


# ---------------------------------------------------------------------------
# State in hardware mode
# ---------------------------------------------------------------------------
def test_state_follows_the_telemetry_and_streams_all_the_time(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        dev, device = two_link(ws, app)
        # Hardware mode streams even before enable, with the simulated joints.
        before = latest_state(ws)
        assert (before["mode"], before["source"], before["enabled"]) == (
            "hardware",
            "simulated",
            False,
        )
        assert "stale" not in before
        enable(ws)
        target = [0.25, -0.15]
        send(ws, type="joints.command", q=target)

        def arrived() -> bool:
            q = latest_state(ws)["q"]
            return abs(q[0] - target[0]) < 1e-3 and abs(q[1] - target[1]) < 1e-3

        until(arrived, timeout=5.0)
        state = latest_state(ws)
        assert (state["source"], state["enabled"], state["speed"]) == ("hardware", True, 0.25)
        assert state["stale"] is False
        assert state["q_cmd"] == pytest.approx(target)
        measured = [
            to_joint(device.channels[0].pos, **SHOULDER),
            to_joint(device.channels[1].pos, **ELBOW),
        ]
        assert state["q"] == pytest.approx(measured, abs=1e-3)
        # Moving the motor by other means shows up too: the state is measured.
        device.channels[1].pos += 0.2
        until(
            lambda: (
                abs(latest_state(ws)["q"][1] - to_joint(device.channels[1].pos, **ELBOW)) < 0.05
            ),
            timeout=2.0,
        )
        # At rest it keeps streaming, about 30 per second.
        t0 = time.monotonic()
        count = 0
        while time.monotonic() - t0 < 0.5:
            if recv(ws)["type"] == "state":
                count += 1
        assert 8 <= count <= 25


# ---------------------------------------------------------------------------
# Leaving motion: mode change, disable, fault, close
# ---------------------------------------------------------------------------
def test_leaving_hardware_mode_sends_stop_disable(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        dev, device = two_link(ws, app)
        enable(ws)
        ask(ws, type="hw.jog", joint="elbow", delta=DEG(5))
        start = len(device.received)
        mode, around = exchange(ws, type="session.set_mode", mode="simulation")
        assert mode["mode"] == "simulation"
        stops = sent(device, "STOP", start)
        assert [m.mode for m in stops] == ["disable"]
        assert not any(c.enabled for c in device.channels)
        assert {"v": 1, "type": "hw.motion", "enabled": False, "speed": 0.25} in around
        state = [m for m in around if m["type"] == "state"][-1]  # sent after the mode
        assert (state["mode"], state["source"]) == ("simulation", "simulated")
        assert "enabled" not in state and "speed" not in state
        # Simulated joints at the last measured pose; simulation moves as before.
        measured = to_joint(device.channels[1].pos, **ELBOW)
        assert state["q"][1] == pytest.approx(measured, abs=0.02)
        start = len(device.received)
        send(ws, type="joints.home")
        deadline = time.monotonic() + 5.0
        while any(wait_for(ws, "state", timeout=max(0.05, deadline - time.monotonic()))["qd"]):
            pass  # simulated motion, until the final resting state
        nothing_sent(device, start)


def test_disable_keeps_showing_the_measured_pose(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        dev, device = two_link(ws, app)
        enable(ws)
        assert ask(ws, type="hw.map", joint="elbow", device=dev, channel=1)["code"] == (
            "HW_NOT_READY"  # no mapping change while enabled
        )
        start = len(device.received)
        disabled = ask(ws, type="hw.disable")
        assert (disabled["type"], disabled["enabled"]) == ("hw.motion", False)
        assert [m.ch for m in sent(device, "DISABLE", start)] == [0, 1]
        assert not any(c.enabled for c in device.channels)
        state = latest_state(ws)
        assert (state["source"], state["enabled"]) == ("hardware", False)
        start = len(device.received)
        assert ask(ws, type="joints.command", q=[0.1, 0.1])["code"] == "HW_NOT_READY"
        nothing_sent(device, start)
        # A new mapping while disabled: back to simulated joints until the next enable.
        ask(ws, type="hw.map", joint="elbow", device=dev, channel=1, direction=-1)
        assert latest_state(ws)["source"] == "simulated"


def test_a_fault_ends_motion_until_cleared_and_enabled(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        dev, device = two_link(ws, app)
        enable(ws)
        device.inject_fault("FOLLOWING_ERROR", 0)
        fault = wait_for(ws, "hw.fault")
        assert (fault["channel"], fault["code"]) == (0, "FOLLOWING_ERROR")
        assert wait_for(ws, "hw.motion") == {
            "v": 1,
            "type": "hw.motion",
            "enabled": False,
            "speed": 0.25,
        }
        # The device acts on the fault (FakeDevice disables that channel); the other holds.
        assert [c.enabled for c in device.channels] == [False, True]
        start = len(device.received)
        assert ask(ws, type="joints.command", q=[0.1, 0.1])["code"] == "HW_NOT_READY"
        assert ask(ws, type="hw.jog", joint="elbow", delta=0.01)["code"] == "HW_NOT_READY"
        assert ask(ws, type="hw.enable")["code"] == "HW_FAULT"
        nothing_sent(device, start)
        ask(ws, type="hw.clear_fault", device=dev)
        enable(ws)
        # The channel still enabled was disabled first: CONFIGURE_JOINT needs it off.
        assert [m.ch for m in sent(device, "DISABLE", start)] == [1]
        assert motion(device, start) == ["CONFIGURE_JOINT"] * 2 + ["ENABLE"] * 2
        send(ws, type="joints.command", q=[0.1, 0.1])
        until(lambda: len(sent(device, "SET_POSITION", start)) == 2)


def test_stop_from_any_tab_ends_motion_until_enabled_again(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws, client.websocket_connect("/ws") as observer:
        dev, device = two_link(ws, app)
        enable(ws)
        send(ws, type="joints.command", q=[0.6, 0.0])  # a long move at 25 %
        until(lambda: abs(device.channels[0].vel) > 0.1)
        assert ask(observer, type="hw.stop")["devices"] == [dev]
        assert wait_for(ws, "hw.motion")["enabled"] is False
        start = len(device.received)
        assert ask(ws, type="hw.jog", joint="shoulder", delta=0.01)["code"] == "HW_NOT_READY"
        assert ask(ws, type="joints.command", q=[0.6, 0.0])["code"] == "HW_NOT_READY"
        nothing_sent(device, start)
        until(lambda: abs(device.channels[0].vel) < 1e-6, timeout=3.0)  # decelerated, holding
        stopped_at = to_joint(device.channels[0].pos, **SHOULDER)
        assert stopped_at < 0.55
        # Enabling again starts from where it stopped: a jog doesn't resume the old move.
        enable(ws)
        state = ask(ws, type="hw.jog", joint="shoulder", delta=DEG(1))
        assert state["q_cmd"][0] == pytest.approx(stopped_at + DEG(1), abs=0.01)


def test_closing_the_socket_while_enabled_sends_stop_disable(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as observer:
        with client.websocket_connect("/ws") as ws:
            dev, device = two_link(ws, app)
            enable(ws)
            start = len(device.received)
        until(lambda: sent(device, "STOP", start))
        assert [m.mode for m in sent(device, "STOP", start)] == ["disable"]
        assert not any(c.enabled for c in device.channels)
        # Reconnecting starts disabled (rule 1): a new session must enable again.
        ask(observer, type="session.load_robot", name="two_link_arm")
        ask(observer, type="session.set_mode", mode="hardware")
        assert latest_state(observer)["enabled"] is False
        assert ask(observer, type="hw.enable")["code"] == "HW_NOT_READY"  # its own mapping


def test_an_observer_can_stop_but_not_move(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws, client.websocket_connect("/ws") as observer:
        dev, device = two_link(ws, app)
        enable(ws)
        ask(observer, type="session.load_robot", name="two_link_arm")
        assert ask(observer, type="session.set_mode", mode="hardware")["code"] == "HW_BUSY"
        assert ask(observer, type="hw.enable")["code"] == "HW_NOT_READY"
        ask(observer, type="hw.map", joint="shoulder", device=dev, channel=0)
        assert ask(observer, type="hw.set_zero", joint="shoulder")["code"] == "HW_BUSY"
        start = len(device.received)
        assert ask(observer, type="hw.stop")["devices"] == [dev]
        assert sent(device, "STOP", start)


# ---------------------------------------------------------------------------
# hw.set_zero
# ---------------------------------------------------------------------------
def test_set_zero_needs_the_motors_disabled(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        dev, device = two_link(ws, app)
        enable(ws)
        start = len(device.received)
        assert ask(ws, type="hw.set_zero", joint="shoulder")["code"] == "HW_NOT_READY"
        nothing_sent(device, start)
        ask(ws, type="hw.disable")
        zeroed = ask(ws, type="hw.set_zero", joint="shoulder", value=0.2)
        actuator = to_actuator(0.2, **SHOULDER)
        assert zeroed == {
            "v": 1,
            "type": "hw.zeroed",
            "re": zeroed["re"],
            "joint": "shoulder",
            "device": dev,
            "channel": 0,
            "value": 0.2,
            "actuator": pytest.approx(actuator),
        }
        [msg] = sent(device, "SET_ZERO", start)
        assert (msg.ch, msg.pos) == (0, pytest.approx(actuator))
        assert device.channels[0].pos == pytest.approx(actuator)
        # The next enable starts from the new reading, so a jog is relative to it.
        enable(ws)
        assert latest_state(ws)["q_cmd"][0] == pytest.approx(0.2, abs=1e-9)
        assert ask(ws, type="hw.set_zero", joint="elbow", value=4.0)["code"] == "HW_NOT_READY"
        ask(ws, type="hw.disable")
        assert ask(ws, type="hw.set_zero", joint="elbow", value=4.0)["code"] == "OUT_OF_LIMITS"
        ask(ws, type="hw.map", joint="elbow")
        assert ask(ws, type="hw.set_zero", joint="elbow")["code"] == "HW_NOT_READY"


# ---------------------------------------------------------------------------
# Homing before enable (SAFETY.md rule 8, owner decision 2026-12-08)
# ---------------------------------------------------------------------------
def test_enable_is_refused_until_every_joint_is_homed(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        dev, device = two_link(ws, app)
        for c in device.channels:
            c.homed = False  # a fresh device: nothing homed yet
        start = len(device.received)
        refused = ask(ws, type="hw.enable")
        assert refused["code"] == "HW_NOT_HOMED"
        assert refused["details"] == ["shoulder", "elbow"]
        assert "aren't homed" in refused["message"]
        assert "Set zero here" in refused["hint"]
        assert motion(device, start) == []  # nothing configured or enabled
        # One joint zeroed: the other still blocks.
        assert ask(ws, type="hw.set_zero", joint="shoulder")["type"] == "hw.zeroed"
        refused = ask(ws, type="hw.enable")
        assert refused["details"] == ["elbow"]
        assert "isn't homed" in refused["message"]
        assert ask(ws, type="hw.set_zero", joint="elbow")["type"] == "hw.zeroed"
        enable(ws)
        assert all(c.enabled for c in device.channels)


def test_a_device_that_lost_its_homing_must_be_zeroed_again(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        dev, device = two_link(ws, app)
        enable(ws)
        ask(ws, type="hw.disable")
        device.channels[1].homed = False  # e.g. the drive restarted (ODriveChannel clears it)
        refused = ask(ws, type="hw.enable")
        assert (refused["code"], refused["details"]) == ("HW_NOT_HOMED", ["elbow"])
