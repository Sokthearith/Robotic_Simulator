"""The Phase 5 tuning API in the session (P5-T6): ``hw.telemetry_rate``, ``hw.gains``
and the browser's telemetry cap, end to end against FakeDevice.

Acceptance (PLAN-phase-5 Step 4): ``hw.gains`` more than 10× the current value →
``CONFIRM_NEEDED`` and nothing sent, sent with ``confirm``; while enabled
``SET_GAINS`` reaches FakeDevice; from a watching tab → ``HW_BUSY``; on a device
without ``pid_tuning`` → ``NOT_SUPPORTED``; at 500 Hz device telemetry the browser
gets ≤ 100 ``hw.telemetry`` a second per device.
"""

from __future__ import annotations

import math
import time
from collections.abc import Iterator
from typing import Any

import pytest
from fastapi.testclient import TestClient
from test_ws_hardware import ask, connect_fake, fake, hello, recv
from test_ws_motion import ELBOW, SHOULDER, enable, sent

from robotic_simulator.api.app import create_app
from robotic_simulator.hardware.devices.client import DeviceClient
from robotic_simulator.hardware.devices.fake import FakeDevice, start_fake_device
from robotic_simulator.hardware.devices.sim_plant import DEFAULT_GAINS
from robotic_simulator.hardware.manager import DeviceManager, TelemetryFrame
from robotic_simulator.hardware.protocol import messages as m
from robotic_simulator.session.hardware import _risky_gains
from robotic_simulator.telemetry import BROWSER_MAX_HZ


@pytest.fixture
def app() -> Any:
    manager = DeviceManager(status_period=None, fake_options={"plant": True})
    return create_app(web_dir=None, hardware=manager)


@pytest.fixture
def client(app: Any) -> Iterator[TestClient]:
    with TestClient(app) as c:
        yield c


def mapped(ws: Any, app: Any, *, hardware: bool = True) -> tuple[str, FakeDevice]:
    """two_link_arm on a 2-channel FakeDevice with a PID plant, both joints mapped."""
    assert ask(ws, type="session.load_robot", name="two_link_arm")["type"] == "session.robot_loaded"
    dev = connect_fake(ws, channels=2)["device"]
    ask(ws, type="hw.map", joint="shoulder", device=dev, channel=0, **SHOULDER)
    ask(ws, type="hw.map", joint="elbow", device=dev, channel=1, **ELBOW)
    if hardware:
        assert ask(ws, type="session.set_mode", mode="hardware")["mode"] == "hardware"
    return dev, fake(app, dev)


def gains_sent(device: FakeDevice, start: int = 0) -> list[dict[str, float]]:
    return [x.gains for x in sent(device, "SET_GAINS", start)]


# ---------------------------------------------------------------------------
# hw.gains
# ---------------------------------------------------------------------------
def test_the_first_change_of_a_gain_the_backend_never_sent_needs_confirm(
    app: Any, client: TestClient
) -> None:
    with client.websocket_connect("/ws") as ws:
        hello(ws)
        _, device = mapped(ws, app)
        held = ask(ws, type="hw.gains", joint="shoulder", gains={"kp": 3.0})
        assert held["code"] == "CONFIRM_NEEDED", held
        assert held["details"] == {"gains": {"kp": {"current": None, "requested": 3.0}}}
        assert "isn't known" in held["message"]
        assert gains_sent(device) == []

        done = ask(ws, type="hw.gains", joint="shoulder", gains={"kp": 3.0}, confirm=True)
        assert done == {
            "v": 1,
            "type": "hw.gains",
            "re": done["re"],
            "joint": "shoulder",
            "device": done["device"],
            "channel": 0,
            "gains": {"kp": 3.0},
        }
        assert gains_sent(device) == [{"kp": 3.0}]
        assert device.channels[0].sim is not None and device.channels[0].sim.pid.kp == 3.0


def test_more_than_10_times_the_current_value_needs_confirm(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        hello(ws)
        _, device = mapped(ws, app)
        ask(ws, type="hw.gains", joint="elbow", gains={"kp": 2.5, "ki": 0.0}, confirm=True)
        start = len(device.received)

        # 40 for 2.5 (a typo): held back, nothing sent.
        held = ask(ws, type="hw.gains", joint="elbow", gains={"kp": 40.0})
        assert held["code"] == "CONFIRM_NEEDED"
        assert held["details"] == {"gains": {"kp": {"current": 2.5, "requested": 40.0}}}
        assert held["hint"] == "Check the value, then send it again with confirm"
        assert "more than 10 times its current value (2.5)" in held["message"]
        assert gains_sent(device, start) == []

        # Up to 10×, and any integral gain from 0, go through without confirm.
        ok = ask(ws, type="hw.gains", joint="elbow", gains={"kp": 25.0, "ki": 1.0})
        assert ok["type"] == "hw.gains" and ok["gains"] == {"kp": 25.0, "ki": 1.0}
        assert gains_sent(device, start) == [{"kp": 25.0, "ki": 1.0}]
        ok = ask(ws, type="hw.gains", joint="elbow", gains={"kp": 2.0})
        assert ok["gains"] == {"kp": 2.0, "ki": 1.0}

        # kp turned on from 0 is held back.
        ask(ws, type="hw.gains", joint="elbow", gains={"kp": 0.0})
        held = ask(ws, type="hw.gains", joint="elbow", gains={"kp": 0.5})
        assert held["code"] == "CONFIRM_NEEDED"
        assert held["details"]["gains"] == {"kp": {"current": 0.0, "requested": 0.5}}
        assert "turns on a gain that was 0" in held["message"]


def test_names_the_channel_does_not_list_are_not_supported(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        hello(ws)
        _, device = mapped(ws, app)
        reply = ask(ws, type="hw.gains", joint="shoulder", gains={"pos_gain": 20.0}, confirm=True)
        assert reply["code"] == "NOT_SUPPORTED"
        assert reply["details"] == ["pos_gain"]
        assert "its gains: kp, ki, kd, i_max" in reply["message"], reply["message"]
        assert gains_sent(device) == []


def test_a_joint_that_is_not_mapped_is_not_ready(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        hello(ws)
        assert ask(ws, type="session.load_robot", name="two_link_arm")["type"] != "error"
        reply = ask(ws, type="hw.gains", joint="shoulder", gains={"kp": 1.0}, confirm=True)
        assert reply["code"] == "HW_NOT_READY"


def test_a_device_without_pid_tuning_is_not_supported() -> None:
    app = create_app(web_dir=None, hardware=DeviceManager(status_period=None))
    with TestClient(app) as client, client.websocket_connect("/ws") as ws:
        hello(ws)
        _, device = mapped(ws, app)
        reply = ask(ws, type="hw.gains", joint="shoulder", gains={"kp": 1.0}, confirm=True)
        assert reply["code"] == "NOT_SUPPORTED"
        assert "pid_tuning" in reply["message"]
        assert gains_sent(device) == []


def test_a_watching_tab_gets_hw_busy(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws, client.websocket_connect("/ws") as watcher:
        hello(ws)
        _, device = mapped(ws, app)
        hello(watcher)
        dev = next(iter(app.state.hardware.devices))
        # The watcher has its own robot and mapping (mappings are per session).
        assert ask(watcher, type="session.load_robot", name="two_link_arm")["type"] != "error"
        ask(watcher, type="hw.map", joint="shoulder", device=dev, channel=0, **SHOULDER)
        reply = ask(watcher, type="hw.gains", joint="shoulder", gains={"kp": 1.0}, confirm=True)
        assert reply["code"] == "HW_BUSY", reply
        assert gains_sent(device) == []


def test_gains_while_enabled_reach_the_device_without_a_fault(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        hello(ws)
        _, device = mapped(ws, app)
        enable(ws)
        reply = ask(ws, type="hw.gains", joint="elbow", gains={"kd": 0.08}, confirm=True)
        assert reply["type"] == "hw.gains"
        sim = device.channels[1].sim
        assert sim is not None and sim.pid.kd == 0.08
        assert sim.pid.kp == DEFAULT_GAINS["kp"]  # the others kept
        time.sleep(0.1)
        assert all(c.fault is None for c in device.channels)
        assert ask(ws, type="hw.enable")["enabled"] is True  # still enabled, nothing broke


def test_risky_gains_rules() -> None:
    assert _risky_gains({"kp": 2.0}, {"kp": 20.0}) == {}
    assert _risky_gains({"kp": 2.0}, {"kp": 20.5}) == {"kp": {"current": 2.0, "requested": 20.5}}
    assert _risky_gains({"ki": 0.0}, {"ki": 5.0}) == {}
    assert _risky_gains({"pos_gain": 0.0}, {"pos_gain": 5.0})["pos_gain"]["current"] == 0.0
    assert _risky_gains({}, {"kd": 0.1}) == {"kd": {"current": None, "requested": 0.1}}
    assert _risky_gains({"i_max": math.inf}, {"i_max": 0.5}) == {}


# ---------------------------------------------------------------------------
# What the client knows of a channel's gains
# ---------------------------------------------------------------------------
async def test_the_client_keeps_the_gains_the_device_acknowledged() -> None:
    transport, device = await start_fake_device(channels=1, plant=True)
    client = DeviceClient(transport, ack_timeout=0.05, retries=0)
    limits = m.JointLimits(min=-3.0, max=3.0, vel=5.0, acc=50.0)
    try:
        await client.connect()
        assert client.gains == {}
        await client.request(
            m.ConfigureJoint,
            ch=0,
            motor={},
            encoder={},
            limits=limits,
            pid=m.PidGains(kp=1, ki=0, kd=0),
        )
        assert client.gains[0] == {"kp": 1, "ki": 0, "kd": 0, "i_max": math.inf}
        await client.request(m.SetGains, ch=0, gains={"kd": 0.05})
        assert client.gains[0]["kd"] == 0.05
        # Without pid the device keeps its gains, and so does the client.
        await client.request(m.ConfigureJoint, ch=0, motor={}, encoder={}, limits=limits)
        assert client.gains[0]["kp"] == 1
        # A refused SET_GAINS changes nothing; an unanswered one makes its names unknown.
        with pytest.raises(Exception, match="INVALID"):
            await client.request(m.SetGains, ch=0, gains={"bogus": 1.0})
        assert client.gains[0]["kp"] == 1
        device.drop_replies(1, types={"SET_GAINS"})
        with pytest.raises(Exception, match="didn't answer"):
            await client.request(m.SetGains, ch=0, gains={"kp": 2.0})
        assert "kp" not in client.gains[0] and client.gains[0]["kd"] == 0.05
    finally:
        await client.close()
        await device.close()


# ---------------------------------------------------------------------------
# hw.telemetry_rate and the browser cap
# ---------------------------------------------------------------------------
def test_telemetry_rate_is_set_on_the_device_and_reported(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        hello(ws)
        info = connect_fake(ws, channels=2)
        assert info["telemetry_hz"] == 50
        device = fake(app, info["device"])
        reply = ask(ws, type="hw.telemetry_rate", device=info["device"], hz=200)
        assert reply["type"] == "hw.device" and reply["telemetry_hz"] == 200
        rates = [x.rate_hz for x in sent(device, "SET_TELEMETRY")]
        assert rates == [50, 200]

        too_fast = info["capabilities"]["max_telemetry_hz"] + 1
        refused = ask(ws, type="hw.telemetry_rate", device=info["device"], hz=too_fast)
        assert refused["code"] == "NOT_SUPPORTED"
        assert len(sent(device, "SET_TELEMETRY")) == 2


def test_telemetry_rate_from_a_watching_tab_is_busy(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws, client.websocket_connect("/ws") as watcher:
        hello(ws)
        dev = connect_fake(ws, channels=1)["device"]
        hello(watcher)
        assert ask(watcher, type="hw.telemetry_rate", device=dev, hz=100)["code"] == "HW_BUSY"


def test_the_browser_gets_at_most_100_frames_a_second_while_joints_get_all(
    app: Any, client: TestClient
) -> None:
    frames: list[float] = []
    with client.websocket_connect("/ws") as ws:
        hello(ws)
        dev = connect_fake(ws, channels=2)["device"]
        manager: DeviceManager = app.state.hardware

        def count(event: object) -> None:
            if isinstance(event, TelemetryFrame):
                frames.append(event.t)

        manager.attach("counter", count)
        ask(ws, type="hw.telemetry_rate", device=dev, hz=500)
        frames.clear()
        received = 0
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            try:
                msg = recv(ws, max(0.01, end - time.monotonic()))
            except TimeoutError:
                break
            received += msg["type"] == "hw.telemetry"
        assert received <= BROWSER_MAX_HZ + 1
        assert received >= 0.7 * BROWSER_MAX_HZ  # capped, not starved
        # The device really sent ~500 Hz (a loaded machine gets less; still far more than 100).
        assert len(frames) > 2.5 * BROWSER_MAX_HZ
