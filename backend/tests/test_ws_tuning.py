"""The Phase 5 tuning API in the session (P5-T6), end to end against FakeDevice:
``hw.telemetry_rate``, ``hw.gains``, the browser's telemetry cap,
``hw.record.start`` / ``hw.record.stop``, ``hw.step``, ``analysis.filter`` and
``analysis.sysid``.

Acceptance (PLAN-phase-5 Step 4): ``hw.step`` on FakeDevice (2 joints, PID
plant) gives metrics within 5 % of the same metrics computed offline from the
CSV, and is refused like ``hw.jog`` (motors off, over 5°, a path collision,
a watching tab) with nothing sent; ``hw.gains`` more than 10× the current
value → ``CONFIRM_NEEDED`` and nothing sent, sent with ``confirm``; while
enabled ``SET_GAINS`` reaches FakeDevice and the next step's overshoot
changes; from a watching tab → ``HW_BUSY``; on a device without
``pid_tuning`` → ``NOT_SUPPORTED``; at 500 Hz device telemetry the browser gets
≤ 100 ``hw.telemetry`` a second per device and the recording has ≥ 99 % of the
device's frames.

Timing: the assertions count frames and use generous bounds, not wall-clock
precision.
"""

from __future__ import annotations

import math
import time
from collections.abc import Iterator
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest
from fastapi.testclient import TestClient
from test_ws_hardware import ask, connect_fake, fake, hello, homed, recv, send
from test_ws_motion import ELBOW, SHOULDER, enable, nothing_sent, sent

from robotic_simulator.analysis.step import step_metrics
from robotic_simulator.api.app import create_app
from robotic_simulator.hardware.devices.client import DeviceClient
from robotic_simulator.hardware.devices.fake import FakeDevice, start_fake_device
from robotic_simulator.hardware.devices.sim_plant import DEFAULT_GAINS
from robotic_simulator.hardware.manager import DeviceManager, TelemetryFrame
from robotic_simulator.hardware.protocol import messages as m
from robotic_simulator.session import robot_session, tuning
from robotic_simulator.session.hardware import STEP_MAX_S, _risky_gains
from robotic_simulator.telemetry import BROWSER_MAX_HZ
from robotic_simulator.telemetry.csv import read_csv

STEP = math.radians(5.0) - 1e-6
"""The largest step a hw.step takes on a revolute joint (5°)."""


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
    return dev, homed(fake(app, dev))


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


# ---------------------------------------------------------------------------
# Helpers for the long requests
# ---------------------------------------------------------------------------
def ask_long(ws: Any, timeout: float = STEP_MAX_S + 5.0, **data: Any) -> dict[str, Any]:
    """``ask`` with room for a step test (up to ``STEP_MAX_S`` plus the analysis)."""
    rid = f"r{time.monotonic_ns()}"
    send(ws, id=rid, **data)
    deadline = time.monotonic() + timeout
    while True:
        msg = recv(ws, max(0.01, deadline - time.monotonic()))
        if msg.get("re") == rid:
            return msg


def wait_unsolicited(ws: Any, type_: str, timeout: float = 5.0) -> dict[str, Any]:
    deadline = time.monotonic() + timeout
    while True:
        msg = recv(ws, max(0.01, deadline - time.monotonic()))
        if msg["type"] == type_ and "re" not in msg:
            return msg


def step_ok(ws: Any, joint: str, delta: float) -> dict[str, Any]:
    result = ask_long(ws, type="hw.step", joint=joint, delta=delta)
    assert result["type"] == "hw.step_result", result
    return result


def series_named(result: dict[str, Any], name: str) -> dict[str, Any]:
    return next(x for x in result["series"] if x["name"] == name)


# ---------------------------------------------------------------------------
# hw.step (ADR-0013)
# ---------------------------------------------------------------------------
def test_step_metrics_match_the_same_metrics_from_the_csv(app: Any, client: TestClient) -> None:
    """Within 5 %: the backend's numbers are the CSV's numbers."""
    with client.websocket_connect("/ws") as ws:
        hello(ws)
        dev, device = mapped(ws, app)
        ask(ws, type="hw.telemetry_rate", device=dev, hz=500)
        enable(ws)
        start = len(device.received)
        result = step_ok(ws, "elbow", STEP)
        assert [x.ch for x in sent(device, "SET_POSITION", start)] == [0, 1]  # one jog

        metrics, recording = result["metrics"], result["recording"]
        assert result["joint"] == "elbow"
        assert recording["joints"] == ["elbow"] and recording["recording"] is False
        assert recording["csv"] == f"/api/recordings/{recording['id']}.csv"
        assert metrics["target"] == pytest.approx(STEP, abs=1e-9)  # from q_cmd 0
        assert metrics["settling_time"] is not None and metrics["rise_time"] is not None
        assert metrics["band"] == 0.02
        assert result["tracking"]["samples"] > 50
        assert [x["name"] for x in result["series"]] == ["target", "pos", "err"]
        assert all(x["unit"] == "rad" for x in result["series"])
        assert all(len(x["t"]) == len(x["y"]) <= tuning.MAX_POINTS for x in result["series"])
        assert recording["frames"] == len(series_named(result, "pos")["t"])  # < 2,000: all of them

        response = client.get(recording["csv"])
        assert response.status_code == 200
        trace = read_csv(response.text).trace("elbow")
        t, pos = trace.t, trace.fields["pos"]
        target = pos + trace.fields["err"]
        # Offline, the step starts at the last sample before the setpoint moves.
        moved = int(np.flatnonzero(np.abs(target - target[0]) > 1e-9)[0])
        offline = step_metrics(t, pos, metrics["target"], float(t[moved - 1]))

        def close(ours: float | None, theirs: float | None, floor: float) -> None:
            assert ours is not None and theirs is not None
            assert abs(ours - theirs) <= max(0.05 * abs(theirs), floor), (ours, theirs)

        sample = 1.0 / 500
        assert metrics["initial"] == pytest.approx(offline.initial, abs=1e-3 * STEP)
        close(metrics["rise_time"], offline.rise_time, sample)
        close(metrics["settling_time"], offline.settling_time, sample)
        close(metrics["overshoot"], offline.overshoot, 0.05)  # % of the step
        close(metrics["steady_state_error"], offline.steady_state_error, 0.0005 * STEP)
        if offline.peak_time is not None:
            close(metrics["peak_time"], offline.peak_time, sample)


def test_a_step_settles_long_before_3_seconds(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        hello(ws)
        mapped(ws, app)
        enable(ws)
        t0 = time.monotonic()
        result = step_ok(ws, "shoulder", -STEP)  # direction -1, gear 5: the joint side
        assert time.monotonic() - t0 < STEP_MAX_S  # it stopped when settled
        metrics = result["metrics"]
        # The joint reads -0.1 at rest (zero_offset 0.1): the step is from there.
        assert metrics["target"] == pytest.approx(-0.1 - STEP, abs=1e-6)
        assert metrics["target"] - metrics["initial"] == pytest.approx(-STEP, abs=0.02 * STEP)
        assert metrics["overshoot"] < 5.0  # the default gains (P5-T4)
        pos = series_named(result, "pos")["y"]
        assert pos[-1] == pytest.approx(metrics["target"], abs=0.02 * STEP)


def test_step_refusals_are_the_jogs_and_send_nothing(
    app: Any, client: TestClient, monkeypatch: pytest.MonkeyPatch
) -> None:
    with client.websocket_connect("/ws") as ws:
        hello(ws)
        _, device = mapped(ws, app)
        start = len(device.received)
        # Motors off
        off = ask(ws, type="hw.step", joint="elbow", delta=0.05)
        assert off["code"] == "HW_NOT_READY" and "enabled" in off["message"], off
        enable(ws)
        start = len(device.received)
        # Over 5°
        big = ask(ws, type="hw.step", joint="elbow", delta=math.radians(6))
        assert big["code"] == "BAD_MESSAGE" and "at most 5°" in big["message"], big
        # A zero step has nothing to measure
        zero = ask(ws, type="hw.step", joint="elbow", delta=0.0)
        assert zero["code"] == "BAD_MESSAGE" and "no step to measure" in zero["message"]
        # An unknown joint
        assert ask(ws, type="hw.step", joint="wrist", delta=0.05)["code"] == "BAD_MESSAGE"
        # A collision on the way (the session's own path check, as for hw.jog)
        hit = SimpleNamespace(at=0.5, pairs=[SimpleNamespace(a="upper_arm", b="floor")])
        monkeypatch.setattr(robot_session, "first_collision_along", lambda *a, **k: hit)
        crash = ask(ws, type="hw.step", joint="elbow", delta=0.05)
        assert crash["code"] == "COLLISION", crash
        assert crash["details"] == {"pairs": [["upper_arm", "floor"]], "at": 0.5}
        nothing_sent(device, start)


def test_a_step_from_a_watching_tab_is_busy(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws, client.websocket_connect("/ws") as watcher:
        hello(ws)
        dev, device = mapped(ws, app)
        enable(ws)
        hello(watcher)
        start = len(device.received)
        # Without a mapping of its own, and with one
        assert ask(watcher, type="hw.step", joint="elbow", delta=0.05)["code"] == "HW_BUSY"
        assert ask(watcher, type="session.load_robot", name="two_link_arm")["type"] != "error"
        assert ask(watcher, type="hw.step", joint="elbow", delta=0.05)["code"] == "HW_BUSY"
        ask(watcher, type="hw.map", joint="elbow", device=dev, channel=1, **ELBOW)
        reply = ask(watcher, type="hw.step", joint="elbow", delta=0.05)
        assert reply["code"] == "HW_BUSY", reply
        assert ask(watcher, type="hw.record.start")["code"] == "HW_BUSY"
        nothing_sent(device, start)


def test_set_gains_while_enabled_changes_the_next_steps_overshoot(
    app: Any, client: TestClient
) -> None:
    """Through the motion path the input is a ramp (ADR-0013), so a stiffer ``kp``
    follows it closer; a strong integral (wound up along the ramp) overshoots."""
    with client.websocket_connect("/ws") as ws:
        hello(ws)
        _, device = mapped(ws, app)
        ask(ws, type="hw.gains", joint="elbow", gains=DEFAULT_GAINS, confirm=True)
        enable(ws)
        calm = step_ok(ws, "elbow", STEP)["metrics"]["overshoot"]
        assert calm < 5.0
        start = len(device.received)
        wild = {"ki": 10 * DEFAULT_GAINS["ki"], "i_max": 1.0}  # 10x: no confirm needed
        assert ask(ws, type="hw.gains", joint="elbow", gains=wild)["type"] == "hw.gains"
        assert gains_sent(device, start) == [wild]
        sim = device.channels[1].sim
        assert sim is not None and sim.pid.ki == wild["ki"]
        overshoot = step_ok(ws, "elbow", -STEP)["metrics"]["overshoot"]
        assert overshoot > 10.0, overshoot
        assert all(c.fault is None for c in device.channels)


# ---------------------------------------------------------------------------
# Recordings
# ---------------------------------------------------------------------------
def test_record_start_and_stop_make_a_downloadable_recording(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        hello(ws)
        mapped(ws, app)
        started = ask(ws, type="hw.record.start")
        assert started["type"] == "hw.recording", started
        rec = started["recording"]
        assert rec["recording"] is True and rec["frames"] == 0 and rec["seconds"] == 0.0
        assert rec["joints"] == ["shoulder", "elbow"]
        assert rec["fields"] == ["pos", "vel", "cur", "err", "out"]
        time.sleep(0.3)
        stopped = ask(ws, type="hw.record.stop")
        assert stopped["type"] == "hw.recording"
        done = stopped["recording"]
        assert done["id"] == rec["id"] and done["recording"] is False
        assert done["frames"] >= 5 and 0 < done["seconds"] < 2.0  # 50 Hz
        # Stopping again answers the same recording
        again = ask(ws, type="hw.record.stop")["recording"]
        assert again["id"] == done["id"] and again["frames"] == done["frames"]

        response = client.get(done["csv"])
        assert response.status_code == 200
        back = read_csv(response.text)
        assert [t.joint for t in back.joints] == ["shoulder", "elbow"]
        assert len(back.trace("elbow").t) == done["frames"]


def test_a_recording_with_seconds_stops_by_itself(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        hello(ws)
        mapped(ws, app, hardware=False)
        rec = ask(ws, type="hw.record.start", seconds=0.2)["recording"]
        ended = wait_unsolicited(ws, "hw.recording")["recording"]
        assert ended["id"] == rec["id"] and ended["recording"] is False
        assert ended["seconds"] == pytest.approx(0.2, abs=0.05)


def test_record_needs_a_mapped_joint_and_stop_needs_a_recording(client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        hello(ws)
        assert ask(ws, type="hw.record.start")["code"] == "NO_ROBOT"
        assert ask(ws, type="session.load_robot", name="two_link_arm")["type"] != "error"
        assert ask(ws, type="hw.record.start")["code"] == "HW_NOT_READY"
        assert ask(ws, type="hw.record.stop")["code"] == "BAD_MESSAGE"


def test_at_500_hz_the_browser_gets_100_a_second_and_the_recording_every_frame(
    app: Any, client: TestClient
) -> None:
    frames: list[float] = []
    with client.websocket_connect("/ws") as ws:
        hello(ws)
        dev, _ = mapped(ws, app, hardware=False)
        manager: DeviceManager = app.state.hardware
        ask(ws, type="hw.telemetry_rate", device=dev, hz=500)
        manager.attach(
            "counter",
            lambda e: frames.append(e.t) if isinstance(e, TelemetryFrame) else None,
        )
        rec = ask(ws, type="hw.record.start")["recording"]
        received = 0
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            try:
                msg = recv(ws, max(0.01, end - time.monotonic()))
            except TimeoutError:
                break
            received += msg["type"] == "hw.telemetry"
        done = ask(ws, type="hw.record.stop")["recording"]
        assert received <= BROWSER_MAX_HZ + 1
        trace = manager.recorder.get(rec["id"]).trace("shoulder")  # type: ignore[union-attr]
        first, last = float(trace.t[0]), float(trace.t[-1])
        device_frames = [t for t in frames if first <= t <= last]
        assert len(device_frames) > 2.5 * BROWSER_MAX_HZ  # the device really sent far more
        assert done["frames"] >= 0.99 * len(device_frames)
        assert np.all(np.isfinite(trace.fields["pos"]))


# ---------------------------------------------------------------------------
# analysis.filter and analysis.sysid
# ---------------------------------------------------------------------------
def test_filters_on_a_step_recording(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        hello(ws)
        mapped(ws, app)
        enable(ws)
        rid = step_ok(ws, "elbow", STEP)["recording"]["id"]

        low = ask(
            ws,
            type="analysis.filter",
            recording=rid,
            joint="elbow",
            field="vel",
            kind="low_pass",
            params={"cutoff_hz": 5.0},
        )
        assert low["type"] == "analysis.series", low
        assert (low["recording"], low["joint"], low["field"], low["kind"]) == (
            rid,
            "elbow",
            "vel",
            "low_pass",
        )
        [one] = low["series"]
        assert one["unit"] == "rad/s" and "low-pass 5 Hz" in one["name"]
        assert len(one["t"]) == len(one["y"]) > 10 and one["t"][0] == 0.0

        kalman = ask(
            ws,
            type="analysis.filter",
            recording=rid,
            joint="elbow",
            field="pos",
            kind="kalman",
            params={"q": 50.0},
        )
        assert kalman["type"] == "analysis.series", kalman
        assert [x["unit"] for x in kalman["series"]] == ["rad", "rad/s"]
        assert kalman["series"][0]["y"][-1] == pytest.approx(STEP, abs=0.05 * STEP)

        target = ask(
            ws,
            type="analysis.filter",
            recording=rid,
            joint="elbow",
            field="target",
            kind="low_pass",
            params={"cutoff_hz": 20.0, "zero_phase": False},
        )
        assert target["type"] == "analysis.series"

        def refused(**data: Any) -> str:
            reply = ask(ws, type="analysis.filter", recording=rid, joint="elbow", **data)
            assert reply["type"] == "error"
            return str(reply["code"])

        assert refused(field="vel", kind="low_pass", params={}) == "BAD_MESSAGE"  # no cutoff
        assert refused(field="vel", kind="kalman", params={"q": 1.0}) == "BAD_MESSAGE"
        unknown = ask(
            ws, type="analysis.filter", recording="r-999", joint="elbow", field="pos",
            kind="low_pass", params={"cutoff_hz": 5.0},
        )  # fmt: skip
        assert unknown["code"] == "BAD_MESSAGE" and "r-999" in unknown["message"]
        other = ask(
            ws, type="analysis.filter", recording=rid, joint="shoulder", field="pos",
            kind="low_pass", params={"cutoff_hz": 5.0},
        )  # fmt: skip
        assert other["code"] == "BAD_MESSAGE" and other["details"] == ["elbow"]


def test_long_recordings_are_decimated_to_2000_points(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        hello(ws)
        dev, _ = mapped(ws, app, hardware=False)
        ask(ws, type="hw.telemetry_rate", device=dev, hz=500)
        ask(ws, type="hw.record.start", seconds=5.0)
        rec = wait_unsolicited(ws, "hw.recording", timeout=10.0)["recording"]
        assert rec["frames"] > tuning.MAX_POINTS
        reply = ask(
            ws, type="analysis.filter", recording=rec["id"], joint="shoulder", field="pos",
            kind="low_pass", params={"cutoff_hz": 5.0},
        )  # fmt: skip
        [one] = reply["series"]
        assert len(one["t"]) == tuning.MAX_POINTS
        assert one["t"][-1] == pytest.approx(rec["seconds"], abs=1e-9)  # the last one kept


def test_a_position_model_fits_a_step(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        hello(ws)
        dev, _ = mapped(ws, app)
        ask(ws, type="hw.telemetry_rate", device=dev, hz=500)
        enable(ws)
        rid = step_ok(ws, "elbow", STEP)["recording"]["id"]
        fit = ask(ws, type="analysis.sysid", recording=rid, joint="elbow", model="dc_motor")
        assert fit["type"] == "analysis.model", fit
        assert set(fit["params"]) == {"K", "tau"} and set(fit["units"]) == {"K", "tau"}
        assert fit["params"]["tau"] > 0
        assert math.isfinite(fit["r2"]) and fit["r2"] > 0.9
        assert [x["name"] for x in fit["series"]] == ["pos", "model"]
        fopdt = ask(ws, type="analysis.sysid", recording=rid, joint="elbow", model="fopdt")
        assert fopdt["type"] == "analysis.model", fopdt
        assert set(fopdt["params"]) == {"K", "tau", "theta"}


def test_a_flat_recording_has_no_model(app: Any, client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        hello(ws)
        mapped(ws, app, hardware=False)
        ask(ws, type="hw.record.start", seconds=0.5)
        rid = wait_unsolicited(ws, "hw.recording")["recording"]["id"]
        reply = ask(ws, type="analysis.sysid", recording=rid, joint="elbow", model="dc_motor")
        assert reply["code"] == "BAD_MESSAGE", reply
        assert "dc_motor" in reply["message"]


# ---------------------------------------------------------------------------
# session/tuning.py
# ---------------------------------------------------------------------------
def test_decimate_keeps_the_ends_and_drops_missing_values() -> None:
    t = np.arange(5000, dtype=float)
    y = t.copy()
    y[10] = np.nan
    tt, yy = tuning.decimate(t, y)
    assert len(tt) == tuning.MAX_POINTS and tt[0] == 0.0 and tt[-1] == 4999.0
    assert all(math.isfinite(v) for v in yy)
    short_t, short_y = tuning.decimate(t[:20], y[:20])
    assert len(short_t) == 19 and 10.0 not in short_t


def test_kalman_noise_from_the_encoder_and_from_the_data() -> None:
    # 16384 counts per actuator turn, gear 5: the joint sees 5x finer steps.
    assert tuning.resolution_r(16384, 5.0) == pytest.approx(
        (2 * math.pi / 16384) ** 2 / 12 / 25, rel=1e-12
    )
    rng = np.random.default_rng(1)
    noisy = np.linspace(0, 1, 2000) + rng.normal(0, 0.01, 2000)
    assert tuning.estimate_r(noisy) == pytest.approx(1e-4, rel=0.15)
    assert tuning.estimate_r(np.zeros(10)) == 1e-12
