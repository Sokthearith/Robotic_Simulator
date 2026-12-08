"""DeviceManager (Phase 2, P2-T5) against FakeDevice.

Most tests use in-process FakeDevices (``ConnectSpec("fake")``). The serial
path runs through a pseudo-terminal with a FakeDevice on its device end, the
same way the UI e2e test does. No real port is opened.
"""

from __future__ import annotations

import asyncio
import statistics
import sys
import time
from collections.abc import AsyncIterator
from typing import Any

import pytest

from robotic_simulator.hardware.devices.fake import FakeDevice
from robotic_simulator.hardware.manager import (
    ConnectSpec,
    DeviceChanged,
    DeviceManager,
    FaultRaised,
    HardwareError,
    HwEvent,
    LinkChanged,
    ManagedDevice,
    TelemetryFrame,
)
from robotic_simulator.hardware.protocol.messages import Message
from robotic_simulator.hardware.transports.base import Transport
from robotic_simulator.hardware.transports.loopback import loopback_pair
from robotic_simulator.hardware.transports.pty import open_pty

needs_pty = pytest.mark.skipif(sys.platform == "win32", reason="pseudo-terminals need Linux/macOS")

FAKE = ConnectSpec("fake")


class Session:
    """A WebSocket session as the manager sees it: an id and a listener."""

    def __init__(self, manager: DeviceManager, name: str) -> None:
        self.name = name
        self.events: list[HwEvent] = []
        self.initial = manager.attach(name, self.events.append)

    def of(self, kind: type[Any]) -> list[Any]:
        return [e for e in self.events if isinstance(e, kind)]


@pytest.fixture
async def manager() -> AsyncIterator[DeviceManager]:
    mgr = DeviceManager(status_period=0.05)
    yield mgr
    await mgr.shutdown()


def fake_of(dev: ManagedDevice) -> FakeDevice:
    assert dev.fake is not None
    return dev.fake


def sent_to(fake: FakeDevice, start: int = 0) -> list[Message]:
    return [logged.message for logged in fake.received[start:]]


def stops(fake: FakeDevice, start: int = 0) -> list[str]:
    """The ``mode`` of every STOP the device received."""
    return [m.mode for m in sent_to(fake, start) if m.t == "STOP"]  # type: ignore[attr-defined]


async def until(condition: Any, timeout: float = 1.0) -> None:
    deadline = time.monotonic() + timeout
    while not condition():
        if time.monotonic() > deadline:
            raise AssertionError("condition not met in time")
        await asyncio.sleep(0.005)


# --------------------------------------------------------------------------
# Connecting
async def test_connect_handshakes_disables_the_motors_and_starts_telemetry(
    manager: DeviceManager,
) -> None:
    a = Session(manager, "A")
    dev = await manager.connect("A", ConnectSpec("fake", channels=3))
    fake = fake_of(dev)

    types = [m.t for m in sent_to(fake)]
    # SET_ENCODING: the fake offers bin1 (DEVICE_PROTOCOL.md §8)
    assert types[:6] == [
        "HELLO",
        "GET_CAPABILITIES",
        "SET_ENCODING",
        "STOP",
        "GET_STATUS",
        "SET_TELEMETRY",
    ]
    assert stops(fake) == ["disable"]  # SAFETY rule 1: reconnecting always disables
    assert dev.controller == "A"

    (connected,) = a.of(DeviceChanged)
    assert connected.status == "connected" and connected.device == dev.id
    assert connected.info is not None and connected.info["device"] == "fake-device"
    assert connected.info["protocol"] == 0
    assert connected.capabilities is not None
    assert [c["ch"] for c in connected.capabilities["channels"]] == [0, 1, 2]
    assert connected.transport == {"kind": "loopback", "name": "host"}
    assert connected.telemetry == ("pos", "vel", "cur", "err", "out")
    assert connected.controller == "A" and connected.faults == {}

    await until(lambda: len(a.of(TelemetryFrame)) >= 3)
    frame = a.of(TelemetryFrame)[-1]
    assert frame.device == dev.id and len(frame.channels) == 3
    assert set(frame.channels[0]) == {"pos", "vel", "cur", "err", "out"}
    assert frame.channels[0]["pos"] == 0.0


async def test_a_new_session_sees_the_devices_already_connected(manager: DeviceManager) -> None:
    Session(manager, "A")
    dev = await manager.connect("A", FAKE)
    b = Session(manager, "B")
    assert [(d.device, d.status, d.controller) for d in b.initial] == [(dev.id, "connected", "A")]


async def test_connect_errors_are_explained_and_leave_nothing_behind(
    manager: DeviceManager,
) -> None:
    Session(manager, "A")
    cases = [
        (ConnectSpec("tcp"), "BAD_MESSAGE"),  # no host (tcp works since Phase 4)
        (ConnectSpec("serial"), "BAD_MESSAGE"),
        (ConnectSpec("serial", port="/dev/robotic-simulator-no-such-port"), "HW_NOT_CONNECTED"),
        (ConnectSpec("fake", channels=99), "BAD_MESSAGE"),  # too many for one TELEMETRY line
    ]
    for spec, code in cases:
        with pytest.raises(HardwareError) as err:
            await manager.connect("A", spec)
        assert err.value.code == code, spec
        assert err.value.message
    assert manager.devices == {}


@needs_pty
async def test_a_serial_device_over_a_pseudo_terminal(manager: DeviceManager) -> None:
    pty = await open_pty()
    fake = FakeDevice(pty, channels=2)
    fake.start()
    try:
        Session(manager, "A")
        dev = await manager.connect("A", ConnectSpec("serial", port=pty.port, baud=115_200))
        assert dev.transport == {"kind": "serial", "port": pty.port, "baud": 115_200}
        assert stops(fake) == ["disable"]

        with pytest.raises(HardwareError) as err:  # the same port twice
            await manager.connect("A", ConnectSpec("serial", port=pty.port))
        assert err.value.code == "HW_BUSY"

        await manager.disconnect("A", dev.id)
        assert stops(fake) == ["disable", "disable"]
        assert manager.devices == {}
    finally:
        await fake.close()


@needs_pty
async def test_a_port_that_never_answers_is_a_handshake_timeout(manager: DeviceManager) -> None:
    pty = await open_pty()  # nobody serves the device end
    try:
        Session(manager, "A")
        with pytest.raises(HardwareError) as err:
            await manager.connect("A", ConnectSpec("serial", port=pty.port))
        assert err.value.code == "HW_TIMEOUT"
        assert "handshake" in err.value.message
        assert manager.devices == {}
    finally:
        await pty.close()


# --------------------------------------------------------------------------
# One controller, any number of observers (SAFETY rule 10)
async def test_the_first_session_controls_and_the_second_only_watches(
    manager: DeviceManager,
) -> None:
    a, b = Session(manager, "A"), Session(manager, "B")
    dev = await manager.connect("A", FAKE)
    fake_of(dev).inject_fault("OVERCURRENT", 0)

    for action in (
        lambda: manager.disconnect("B", dev.id),
        lambda: manager.clear_fault("B", dev.id),
    ):
        with pytest.raises(HardwareError) as err:
            await action()
        assert err.value.code == "HW_BUSY"
    with pytest.raises(HardwareError) as err:
        manager.control("B", dev.id)
    assert err.value.code == "HW_BUSY"
    assert manager.control("A", dev.id) is dev

    # The observer still gets everything.
    await until(lambda: len(b.of(TelemetryFrame)) >= 3 and len(b.of(LinkChanged)) >= 2)
    assert b.of(LinkChanged)[-1].link == "ok"
    assert (
        b.of(FaultRaised)
        == a.of(FaultRaised)
        == [FaultRaised(dev.id, 0, "OVERCURRENT", "injected by a test")]
    )
    assert dev.id in manager.devices


async def test_an_observer_can_stop_the_device(manager: DeviceManager) -> None:
    Session(manager, "A"), Session(manager, "B")
    dev = await manager.connect("A", FAKE)
    fake = fake_of(dev)
    start = len(fake.received)
    assert await manager.stop("B", dev.id) == [dev.id]
    assert stops(fake, start) == ["decel"]


async def test_stop_without_a_device_stops_every_device(manager: DeviceManager) -> None:
    Session(manager, "A"), Session(manager, "B")
    one = await manager.connect("A", FAKE)
    two = await manager.connect("B", FAKE)
    marks = {d.id: len(fake_of(d).received) for d in (one, two)}
    assert sorted(await manager.stop("A")) == sorted([one.id, two.id])
    for d in (one, two):
        assert stops(fake_of(d), marks[d.id]) == ["decel"]


async def test_stop_that_is_never_acknowledged_is_a_timeout(manager: DeviceManager) -> None:
    Session(manager, "A")
    dev = await manager.connect("A", FAKE)
    fake = fake_of(dev)
    fake.drop_replies(10, types={"STOP"})
    start = len(fake.received)
    with pytest.raises(HardwareError) as err:
        await manager.stop("A", dev.id)
    assert err.value.code == "HW_TIMEOUT" and dev.id in err.value.message
    assert stops(fake, start) == ["decel"] * 3  # the client's 2 retries; the device got it


async def test_stop_reaches_the_device_within_20_ms_while_streaming_200_hz() -> None:
    manager = DeviceManager(telemetry_hz=200, status_period=None)
    try:
        a = Session(manager, "A")
        dev = await manager.connect("A", FAKE)
        fake = fake_of(dev)
        await asyncio.sleep(0.5)
        assert len(a.of(TelemetryFrame)) >= 80  # 200 Hz really is streaming

        latencies = []
        for _ in range(20):
            start = len(fake.received)
            t0 = time.monotonic()
            stop = asyncio.create_task(manager.stop("A", dev.id))
            logged = await fake.wait_for("STOP", start=start)
            latencies.append(logged.time - t0)
            await stop
            await asyncio.sleep(0.01)
        assert max(latencies) < 0.020, latencies
        assert statistics.median(latencies) < 0.005, latencies
    finally:
        await manager.shutdown()


# --------------------------------------------------------------------------
# STOP before letting go (SAFETY rule 5)
async def test_disconnect_stops_and_disables_first(manager: DeviceManager) -> None:
    a = Session(manager, "A")
    dev = await manager.connect("A", FAKE)
    fake = fake_of(dev)
    start = len(fake.received)
    await manager.disconnect("A", dev.id)

    assert [m.t for m in sent_to(fake, start) if m.t != "HEARTBEAT"] == ["STOP"]
    assert stops(fake, start) == ["disable"]
    assert fake.transport.closed
    assert manager.devices == {}
    gone = a.of(DeviceChanged)[-1]
    assert (gone.device, gone.status, gone.reason) == (
        dev.id,
        "disconnected",
        "disconnected by the user",
    )
    with pytest.raises(HardwareError) as err:
        await manager.stop("A", dev.id)
    assert err.value.code == "HW_NOT_CONNECTED"


async def test_the_controller_leaving_stops_the_device_and_frees_control(
    manager: DeviceManager,
) -> None:
    Session(manager, "A")
    b = Session(manager, "B")
    dev = await manager.connect("A", FAKE)
    fake = fake_of(dev)
    start = len(fake.received)

    await manager.detach("A")  # A's WebSocket closed
    assert stops(fake, start) == ["disable"]
    assert dev.id in manager.devices and dev.controller is None
    assert b.of(DeviceChanged)[-1].controller is None

    assert manager.control("B", dev.id) is dev  # the next session that asks takes control
    assert b.of(DeviceChanged)[-1].controller == "B"
    await manager.disconnect("B", dev.id)


async def test_an_observer_leaving_changes_nothing(manager: DeviceManager) -> None:
    Session(manager, "A"), Session(manager, "B")
    dev = await manager.connect("A", FAKE)
    start = len(fake_of(dev).received)
    await manager.detach("B")
    assert stops(fake_of(dev), start) == []
    assert dev.controller == "A" and dev.id in manager.devices


async def test_the_last_session_leaving_disconnects_every_device(manager: DeviceManager) -> None:
    Session(manager, "A")
    dev = await manager.connect("A", FAKE)
    fake = fake_of(dev)
    start = len(fake.received)
    await manager.detach("A")
    assert stops(fake, start) == ["disable"]  # once, by the disconnect
    assert manager.devices == {}
    assert fake.transport.closed


async def test_shutdown_stops_every_device_and_refuses_new_connections() -> None:
    manager = DeviceManager(status_period=None)
    Session(manager, "A")
    devs = [await manager.connect("A", FAKE) for _ in range(2)]
    marks = [len(fake_of(d).received) for d in devs]

    await manager.shutdown()
    for d, start in zip(devs, marks, strict=True):
        assert stops(fake_of(d), start) == ["disable"]
        assert fake_of(d).transport.closed
    assert manager.devices == {}
    with pytest.raises(HardwareError) as err:
        await manager.connect("A", FAKE)
    assert err.value.code == "HW_NOT_CONNECTED"
    await manager.shutdown()  # twice is fine


# --------------------------------------------------------------------------
# Faults and link loss
async def test_faults_latch_until_the_controller_clears_them(manager: DeviceManager) -> None:
    a = Session(manager, "A")
    dev = await manager.connect("A", ConnectSpec("fake", channels=2))
    fake_of(dev).inject_fault("ENCODER", 1)
    fake_of(dev).inject_fault("OVERTEMP", 0)
    await until(lambda: dev.faults == {1: "ENCODER", 0: "OVERTEMP"})

    await manager.clear_fault("A", dev.id, channel=1)  # one channel
    assert dev.faults == {0: "OVERTEMP"}
    assert a.of(DeviceChanged)[-1].faults == {0: "OVERTEMP"}

    await manager.clear_fault("A", dev.id)  # every channel
    assert dev.faults == {}
    assert a.of(DeviceChanged)[-1].faults == {}
    assert [m.ch for m in sent_to(fake_of(dev)) if m.t == "CLEAR_FAULT"] == [1, None]  # type: ignore[attr-defined]


async def test_clearing_one_channel_of_a_device_wide_fault_leaves_the_others(
    manager: DeviceManager,
) -> None:
    Session(manager, "A")
    dev = await manager.connect("A", ConnectSpec("fake", channels=2))
    fake_of(dev).inject_fault("OVERCURRENT", None)  # FAULT with ch: null latches both channels
    await until(lambda: dev.faults == {None: "OVERCURRENT"})

    await manager.clear_fault("A", dev.id, channel=0)
    assert dev.faults == {1: "OVERCURRENT"}  # what the board still has latched
    await manager.clear_fault("A", dev.id)
    assert dev.faults == {}


async def test_faults_latched_before_connecting_are_known_at_once() -> None:
    # A board that latched faults for an earlier connection (a lost link, a bump).
    host, end = loopback_pair()
    fake = FakeDevice(end, channels=2)
    fake.channels[1].fault = "WATCHDOG"
    fake.start()

    async def open_serial(port: str, baud: int) -> Transport:
        return host

    manager = DeviceManager(open_serial=open_serial, status_period=None)
    try:
        a = Session(manager, "A")
        dev = await manager.connect("A", ConnectSpec("serial", port="/dev/ttyFAKE"))
        assert dev.faults == {1: "WATCHDOG"}
        assert a.of(DeviceChanged)[-1].faults == {1: "WATCHDOG"}
        assert a.of(FaultRaised) == []  # nothing new happened
    finally:
        await manager.shutdown()
        await fake.close()


async def test_a_clear_the_device_refuses_is_a_hw_fault(manager: DeviceManager) -> None:
    Session(manager, "A")
    dev = await manager.connect("A", FAKE)
    fake_of(dev).set_estop(True)  # ESTOP can't be cleared while the input is held
    await until(lambda: dev.faults == {None: "ESTOP"})
    with pytest.raises(HardwareError) as err:
        await manager.clear_fault("A", dev.id)
    assert err.value.code == "HW_FAULT" and "ESTOP" in err.value.message
    assert dev.faults == {None: "ESTOP"}


async def test_an_unplugged_device_is_forgotten_and_every_session_told(
    manager: DeviceManager,
) -> None:
    a, b = Session(manager, "A"), Session(manager, "B")
    dev = await manager.connect("A", FAKE)
    await fake_of(dev).close()  # the cable is pulled
    await until(lambda: manager.devices == {})
    for s in (a, b):
        gone = s.of(DeviceChanged)[-1]
        assert gone.status == "disconnected" and "lost" in (gone.reason or "")
        assert s.of(LinkChanged)[-1].link == "lost"


async def test_a_failing_listener_does_not_affect_the_others(manager: DeviceManager) -> None:
    def broken(event: HwEvent) -> None:
        raise RuntimeError("listener bug")

    manager.attach("broken", broken)
    good = Session(manager, "good")
    dev = await manager.connect("good", FAKE)
    await until(lambda: len(good.of(TelemetryFrame)) >= 2)
    assert dev.id in manager.devices
