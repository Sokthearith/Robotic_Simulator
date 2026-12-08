"""The backend follows the device's capabilities (Phase 4, P4-T8).

A request the device's ``CAPABILITIES`` rule out is refused with
``NOT_SUPPORTED`` before anything is sent to it (docs/WEBSOCKET_API.md §5/§6).
The devices are FakeDevices describing a smaller board: in-process behind
``hw.connect {transport: "fake"}`` (``start_fake_device`` is swapped for one
with options), and once over TCP like a Wi-Fi board.

Acceptance (docs/PLAN-phase-4.md, Step 3):

- ``hw.set_zero`` on a device without ``set_zero`` → ``NOT_SUPPORTED``, and
  the device receives nothing;
- ``hw.map`` to a velocity-only channel (or one that doesn't report ``pos``)
  is refused;
- a hardware profile naming an encoder type a channel doesn't list is refused,
  naming the types it supports; a profile that names no type is fine;
- the telemetry the backend starts is never faster than ``max_telemetry_hz``;
- a default FakeDevice works as before.
"""

from __future__ import annotations

import asyncio
import contextlib
import functools
import threading
import time
from collections.abc import Iterator
from dataclasses import replace
from pathlib import Path
from typing import Any

import pytest
from fastapi.testclient import TestClient
from test_ws_hardware import ask, connect_fake, drain, fake, hello, homed

from robotic_simulator.api import schemas as s
from robotic_simulator.api.app import create_app
from robotic_simulator.hardware import manager as manager_module
from robotic_simulator.hardware.devices.fake import (
    FakeDevice,
    start_fake_device,
    start_fake_tcp_device,
)
from robotic_simulator.hardware.manager import TELEMETRY_HZ, DeviceManager
from robotic_simulator.hardware.profiles import load_profile
from robotic_simulator.hardware.profiles.profile import HardwareProfile
from robotic_simulator.hardware.transports import TcpServerTransport
from robotic_simulator.model import RobotCatalog
from robotic_simulator.session.hardware import SessionHardware
from robotic_simulator.session.robot_session import RobotSession, SessionError

PROFILE = Path(__file__).resolve().parents[2] / "profiles" / "two_link_arm_fake.yaml"
"""two_link_arm on a FakeDevice: channel 0 has a quadrature encoder, channel 1 an as5047_spi."""
QUIET = {"HEARTBEAT"}
"""What the client sends on its own while idle."""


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


def smaller_fake(monkeypatch: pytest.MonkeyPatch, **options: Any) -> None:
    """``hw.connect {transport: "fake"}`` starts a FakeDevice with these options."""
    monkeypatch.setattr(
        manager_module, "start_fake_device", functools.partial(start_fake_device, **options)
    )


def received_since(device: FakeDevice, start: int, wait: float = 0.15) -> list[str]:
    """What the device received from index ``start`` on, idle heartbeats aside."""
    time.sleep(wait)  # anything handed to the loop has reached the device by now
    return [x.message.t for x in device.received[start:] if x.message.t not in QUIET]


def two_link_device(ws: Any, app: Any) -> tuple[str, FakeDevice]:
    hello(ws)
    assert ask(ws, type="session.load_robot", name="two_link_arm")["type"] == "session.robot_loaded"
    dev = connect_fake(ws, channels=2)["device"]
    return dev, fake(app, dev)


def not_supported(reply: dict[str, Any]) -> dict[str, Any]:
    assert (reply["type"], reply["code"]) == ("error", "NOT_SUPPORTED"), reply
    assert reply["message"] and reply["hint"]
    return reply


# ---------------------------------------------------------------------------
# hw.set_zero
# ---------------------------------------------------------------------------
def test_set_zero_without_the_feature_is_refused_and_sends_nothing(
    monkeypatch: pytest.MonkeyPatch, app: Any, client: TestClient
) -> None:
    smaller_fake(monkeypatch, features=["pid_tuning"])
    with client.websocket_connect("/ws") as ws:
        dev, device = two_link_device(ws, app)
        assert ask(ws, type="hw.map", joint="shoulder", device=dev, channel=0)["type"] == (
            "hw.mapping"
        )
        start = len(device.received)
        err = not_supported(ask(ws, type="hw.set_zero", joint="shoulder", value=0.1))
        assert f"'{dev}'" in err["message"] and "set_zero" in err["message"]
        assert "zero_offset" in err["hint"]
        assert err["details"] == ["pid_tuning"]
        assert received_since(device, start) == []
        # The device would have refused it too: it behaves as it advertises.
        assert "set_zero" not in device.features


# ---------------------------------------------------------------------------
# hw.map
# ---------------------------------------------------------------------------
def test_mapping_to_a_velocity_only_channel_is_refused(
    monkeypatch: pytest.MonkeyPatch, app: Any, client: TestClient
) -> None:
    smaller_fake(monkeypatch, channel_support={1: {"control": ["velocity"]}})
    with client.websocket_connect("/ws") as ws:
        dev, device = two_link_device(ws, app)
        start = len(device.received)
        assert ask(ws, type="hw.map", joint="shoulder", device=dev, channel=0)["type"] == (
            "hw.mapping"
        )
        err = not_supported(ask(ws, type="hw.map", joint="elbow", device=dev, channel=1))
        assert f"channel 1 of '{dev}'" in err["message"] and "velocity" in err["message"]
        assert "position control" in err["hint"]
        assert err["details"] == ["velocity"]
        mapping = ask(ws, type="hw.map", joint="elbow")  # unmapping still works
        assert [j["joint"] for j in mapping["joints"]] == ["shoulder"]
        assert received_since(device, start) == []


def test_mapping_to_a_channel_without_position_telemetry_is_refused(
    monkeypatch: pytest.MonkeyPatch, app: Any, client: TestClient
) -> None:
    smaller_fake(monkeypatch, channel_support={1: {"telemetry": ["vel", "cur"]}})
    with client.websocket_connect("/ws") as ws:
        dev, _ = two_link_device(ws, app)
        err = not_supported(ask(ws, type="hw.map", joint="elbow", device=dev, channel=1))
        assert "doesn't report its position" in err["message"]
        assert err["details"] == ["vel", "cur"]


# ---------------------------------------------------------------------------
# Hardware profiles
# ---------------------------------------------------------------------------
def _no_types(profile: HardwareProfile) -> HardwareProfile:
    """The profile with every motor and encoder ``type`` left out (keep the board's own)."""
    return replace(
        profile,
        devices=tuple(
            replace(
                d,
                channels=tuple(
                    replace(
                        c,
                        motor={k: v for k, v in c.motor.items() if k != "type"},
                        encoder={k: v for k, v in c.encoder.items() if k != "type"},
                    )
                    for c in d.channels
                ),
            )
            for d in profile.devices
        ),
    )


class Rig:
    """One ``SessionHardware`` on its own ``DeviceManager``, without the WebSocket."""

    def __init__(self) -> None:
        self.manager = DeviceManager(status_period=None)
        self.session = RobotSession(RobotCatalog())
        self.pushed: list[Any] = []
        self.hw = SessionHardware(self.manager, self.session, self.pushed.append)
        self.session.hardware_check = self.hw.check_hardware_mode
        self.hw.attach()
        self.session.handle(s.SessionLoadRobot(name="two_link_arm"))
        self.hw.robot_loaded()

    async def ask(self, msg: Any) -> Any:
        [reply] = await self.hw.handle(msg)
        return reply

    async def connect(self) -> tuple[str, FakeDevice]:
        reply = await self.ask(s.HwConnect(transport="fake", channels=2))
        assert reply.type == "hw.device", reply
        dev = self.manager.devices[reply.device]
        assert dev.fake is not None
        return reply.device, dev.fake

    async def close(self) -> None:
        await self.hw.close()
        await self.manager.shutdown()


async def test_a_profile_naming_an_encoder_the_channel_lacks_is_refused(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    smaller_fake(monkeypatch, encoder=["quadrature"])
    rig = Rig()
    try:
        model = rig.session.model
        assert model is not None
        profile = load_profile(PROFILE, model)
        # Given before the device connects (it will be dev1): checked at hw.map.
        rig.hw.use_profile(profile, {"fake_arm": "dev1"})
        dev, device = await rig.connect()
        assert dev == "dev1"
        start = len(device.received)
        ok = await rig.ask(s.HwMap(joint="shoulder", device=dev, channel=0))  # quadrature
        assert ok.type == "hw.mapping"
        err = await rig.ask(s.HwMap(joint="elbow", device=dev, channel=1))  # as5047_spi
        assert (err.type, err.code) == ("error", "NOT_SUPPORTED")
        problem = "channel 1 of 'dev1' has no encoder type 'as5047_spi' (it supports: quadrature)"
        assert problem in err.message
        assert err.details == [problem]
        assert "profile" in err.hint
        # Given now that it is connected: refused at once, the old one stays in use.
        with pytest.raises(SessionError) as refused:
            rig.hw.use_profile(profile, {"fake_arm": dev})
        assert refused.value.code == "NOT_SUPPORTED"
        assert refused.value.details == [problem]
        # A profile that names no type keeps the board's own settings: fine.
        rig.hw.use_profile(_no_types(profile), {"fake_arm": dev})
        ok = await rig.ask(s.HwMap(joint="elbow", device=dev, channel=1))
        assert ok.type == "hw.mapping"
        await asyncio.sleep(0.05)
        assert [x.message.t for x in device.received[start:] if x.message.t not in QUIET] == []
    finally:
        await rig.close()


async def test_a_profile_the_device_supports_configures_its_channels() -> None:
    rig = Rig()
    try:
        model = rig.session.model
        assert model is not None
        dev, device = await rig.connect()
        homed(device)
        rig.hw.use_profile(load_profile(PROFILE, model), {"fake_arm": dev})
        for joint, ch in (("shoulder", 0), ("elbow", 1)):
            assert (await rig.ask(s.HwMap(joint=joint, device=dev, channel=ch))).type == (
                "hw.mapping"
            )
        rig.session.handle(s.SessionSetMode(mode="hardware"))
        reply = await rig.ask(s.HwEnable())
        assert (reply.type, reply.enabled) == ("hw.motion", True), reply
        configured = {
            x.message.ch: x.message for x in device.received if x.message.t == "CONFIGURE_JOINT"
        }
        assert configured[0].encoder["type"] == "quadrature"
        assert configured[1].encoder == {"type": "as5047_spi", "cpr": 16384}
        assert configured[1].motor["type"] == "stepper_closed_loop"
        assert configured[1].pid is not None
        # A new robot drops a profile written for another one.
        rig.session.handle(s.SessionSetMode(mode="simulation"))
        await rig.hw.release()
        rig.session.handle(s.SessionLoadRobot(name="scara"))
        rig.hw.robot_loaded()
        assert rig.hw.profile is None
    finally:
        await rig.close()


# ---------------------------------------------------------------------------
# Telemetry rate
# ---------------------------------------------------------------------------
def test_the_telemetry_rate_is_clamped_to_the_device_maximum(
    monkeypatch: pytest.MonkeyPatch, app: Any, client: TestClient
) -> None:
    assert TELEMETRY_HZ > 20
    smaller_fake(monkeypatch, max_telemetry_hz=20)
    with client.websocket_connect("/ws") as ws:
        hello(ws)
        device_msg = connect_fake(ws)
        assert device_msg["capabilities"]["max_telemetry_hz"] == 20
        device = fake(app, device_msg["device"])
        [request] = [x.message for x in device.received if x.message.t == "SET_TELEMETRY"]
        assert request.rate_hz == 20
        assert device.telemetry == (20, tuple(device_msg["telemetry"]))
        assert device_msg["telemetry"] == ["pos", "vel", "cur", "err", "out"]


# ---------------------------------------------------------------------------
# The default FakeDevice
# ---------------------------------------------------------------------------
def test_the_default_fake_device_advertises_and_does_everything(
    app: Any, client: TestClient
) -> None:
    with client.websocket_connect("/ws") as ws:
        hello(ws)
        assert ask(ws, type="session.load_robot", name="two_link_arm")["type"] == (
            "session.robot_loaded"
        )
        device_msg = connect_fake(ws)
        dev = device_msg["device"]
        channel = {
            "motor": ["stepper_closed_loop"],
            "encoder": ["quadrature", "as5047_spi"],
            "control": ["position", "velocity"],
            "telemetry": ["pos", "vel", "cur", "err", "out"],
            "max_rate_hz": 1000,
        }
        assert device_msg["capabilities"] == {
            "watchdog_ms": 250,
            "max_telemetry_hz": 500,
            "features": ["set_zero"],
            "channels": [{"ch": 0, **channel}, {"ch": 1, **channel}],
        }
        device = fake(app, dev)
        assert device.telemetry[0] == TELEMETRY_HZ
        for joint, ch in (("shoulder", 0), ("elbow", 1)):
            assert ask(ws, type="hw.map", joint=joint, device=dev, channel=ch)["type"] == (
                "hw.mapping"
            )
        zeroed = ask(ws, type="hw.set_zero", joint="elbow", value=0.0)
        assert zeroed["type"] == "hw.zeroed", zeroed
        assert [x.message.t for x in device.received].count("SET_ZERO") == 1
        drain(ws)


# ---------------------------------------------------------------------------
# Over TCP
# ---------------------------------------------------------------------------
@contextlib.contextmanager
def tcp_fake(**options: Any) -> Iterator[tuple[TcpServerTransport, FakeDevice]]:
    """A FakeDevice TCP server on its own event loop, like a board on the network."""
    loop = asyncio.new_event_loop()
    thread = threading.Thread(target=loop.run_forever, name="fake-tcp-device", daemon=True)
    thread.start()
    try:
        started = asyncio.run_coroutine_threadsafe(start_fake_tcp_device(**options), loop)
        server, device = started.result(5)
        try:
            yield server, device
        finally:
            asyncio.run_coroutine_threadsafe(device.close(), loop).result(5)
    finally:
        loop.call_soon_threadsafe(loop.stop)
        thread.join(5)
        loop.close()


def test_over_tcp_a_device_without_set_zero_receives_nothing(app: Any, client: TestClient) -> None:
    with (
        tcp_fake(channels=2, features=[], channel_support={1: {"control": ["velocity"]}}) as (
            server,
            device,
        ),
        client.websocket_connect("/ws") as ws,
    ):
        hello(ws)
        assert ask(ws, type="session.load_robot", name="two_link_arm")["type"] == (
            "session.robot_loaded"
        )
        reply = ask(ws, type="hw.connect", transport="tcp", host="127.0.0.1", port=server.port)
        assert reply["type"] == "hw.device", reply
        assert reply["capabilities"]["features"] == []
        dev = reply["device"]
        assert ask(ws, type="hw.map", joint="shoulder", device=dev, channel=0)["type"] == (
            "hw.mapping"
        )
        start = len(device.received)
        not_supported(ask(ws, type="hw.map", joint="elbow", device=dev, channel=1))
        not_supported(ask(ws, type="hw.set_zero", joint="shoulder"))
        assert received_since(device, start) == []


def test_a_device_that_cant_home_is_not_asked_to(
    monkeypatch: pytest.MonkeyPatch, app: Any, client: TestClient
) -> None:
    """No ``set_zero`` in ``features``: the device vouches for its position (an absolute
    encoder, or ``zero_offset`` in the mapping), so ``hw.enable`` doesn't need homing."""
    smaller_fake(monkeypatch, features=["pid_tuning"])
    with client.websocket_connect("/ws") as ws:
        dev, device = two_link_device(ws, app)
        assert not any(c.homed for c in device.channels)
        for joint, ch in (("shoulder", 0), ("elbow", 1)):
            assert ask(ws, type="hw.map", joint=joint, device=dev, channel=ch)["type"] == (
                "hw.mapping"
            )
        assert ask(ws, type="session.set_mode", mode="hardware")["mode"] == "hardware"
        reply = ask(ws, type="hw.enable")
        assert (reply["type"], reply["enabled"]) == ("hw.motion", True), reply
