"""HardwareJoints (Phase 3, P3-T7) against an in-process FakeDevice.

The device is a FakeDevice behind ``DeviceManager.connect(ConnectSpec("fake"))``,
as in hardware mode. The mapping is deliberately not trivial: the shoulder has
gear 5, direction -1 and an offset; the elbow gear 2 and another offset.
"""

from __future__ import annotations

import asyncio
import math
import threading
import time
from collections.abc import AsyncIterator, Callable
from dataclasses import dataclass, replace
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import pytest

from robotic_simulator.hardware.devices.fake import FakeDevice
from robotic_simulator.hardware.manager import (
    ConnectSpec,
    DeviceManager,
    HwEvent,
    ManagedDevice,
    TelemetryFrame,
)
from robotic_simulator.hardware.mapping import ChannelMapping, JointMapping, RobotMapping
from robotic_simulator.hardware.profiles import load_profile
from robotic_simulator.hardware.protocol.messages import SetTelemetry
from robotic_simulator.joints import (
    CommandFailure,
    HardwareConfigError,
    HardwareJoints,
    HardwareJointsClosed,
    JointStateSource,
    OutOfLimits,
)
from robotic_simulator.model import RobotCatalog, RobotModel

DEG = math.radians
PROFILES = Path(__file__).resolve().parents[2] / "profiles"
DEVICE = "fake_arm"  # the device name in profiles/two_link_arm_fake.yaml
ACC = 20.0  # rad/s², added to the robot file's limits (two_link_arm has none)

SHOULDER = JointMapping(gear_ratio=5.0, direction=-1, zero_offset=0.1)
ELBOW = JointMapping(gear_ratio=2.0, direction=1, zero_offset=-0.2)


def with_acceleration(model: RobotModel, acc: float | None) -> RobotModel:
    joints = tuple(
        replace(j, limits=replace(j.limits, acceleration=acc)) if j.moves else j
        for j in model.joints
    )
    return replace(model, joints=joints)


@pytest.fixture(scope="module")
def plain_arm() -> RobotModel:
    # shoulder 120 deg/s, elbow 180 deg/s, both +-150 deg; no acceleration limits
    # (the robot file has them since P3-T8: removed here)
    return with_acceleration(RobotCatalog().load("two_link_arm"), None)


@pytest.fixture(scope="module")
def arm(plain_arm: RobotModel) -> RobotModel:
    return with_acceleration(plain_arm, ACC)


@pytest.fixture(scope="module")
def mapping(arm: RobotModel) -> RobotMapping:
    return RobotMapping(
        arm.joint_order,
        (
            ChannelMapping("shoulder", DEVICE, 0, SHOULDER),
            ChannelMapping("elbow", DEVICE, 1, ELBOW),
        ),
    )


async def until(condition: Callable[[], Any], timeout: float = 2.0) -> None:
    deadline = time.monotonic() + timeout
    while not condition():
        if time.monotonic() > deadline:
            raise AssertionError("condition not met in time")
        await asyncio.sleep(0.005)


def sent(fake: FakeDevice, t: str, start: int = 0) -> list[Any]:
    return [lm.message for lm in fake.received[start:] if lm.message.t == t]


@dataclass
class Rig:
    manager: DeviceManager
    dev: ManagedDevice
    fake: FakeDevice
    hj: HardwareJoints

    async def ready(self) -> None:
        """Configure, enable and wait for the first telemetry."""
        await self.hj.configure()
        await self.hj.enable()
        await until(lambda: self.hj.measured and not self.hj.stale)


@pytest.fixture
async def make_rig(arm: RobotModel, mapping: RobotMapping) -> AsyncIterator[Any]:
    created: list[Rig] = []
    manager = DeviceManager(status_period=None)

    async def make(model: RobotModel = arm, **options: Any) -> Rig:
        session = f"s{len(created)}"
        dev = await manager.connect(session, ConnectSpec("fake", channels=2))
        assert dev.fake is not None
        options.setdefault("telemetry_period", 0.02)
        hj = HardwareJoints(model, mapping, {DEVICE: dev}, **options)

        def listener(event: HwEvent) -> None:
            if isinstance(event, TelemetryFrame):
                hj.on_telemetry(event)

        manager.attach(session, listener)
        rig = Rig(manager, dev, dev.fake, hj)
        created.append(rig)
        return rig

    yield make
    for rig in created:
        await rig.hj.aclose()
    await manager.shutdown()


@pytest.fixture
async def rig(make_rig: Any) -> Rig:
    return await make_rig()


def as_joints(mapping: RobotMapping, fake: FakeDevice) -> tuple[float, ...]:
    return mapping.positions_to_joints({(DEVICE, c.ch): c.pos for c in fake.channels})


# ---------------------------------------------------------------------------
# Construction and configuration
# ---------------------------------------------------------------------------
async def test_every_moving_joint_must_be_mapped(arm: RobotModel) -> None:
    dev = SimpleNamespace(id="dev1", client=None)
    half = RobotMapping(arm.joint_order, (ChannelMapping("shoulder", DEVICE, 0, SHOULDER),))
    with pytest.raises(HardwareConfigError, match="unmapped: elbow"):
        HardwareJoints(arm, half, {DEVICE: dev})  # type: ignore[dict-item]


async def test_every_mapped_device_must_be_connected(
    arm: RobotModel, mapping: RobotMapping
) -> None:
    with pytest.raises(HardwareConfigError, match="no connected device for fake_arm"):
        HardwareJoints(arm, mapping, {})


async def test_it_is_a_joint_state_source(rig: Rig) -> None:
    assert isinstance(rig.hj, JointStateSource)
    assert rig.hj.kind == "hardware"


async def test_configure_sends_actuator_limits_swapped_for_direction_minus_1(
    make_rig: Any, arm: RobotModel
) -> None:
    profile = load_profile(PROFILES / "two_link_arm_fake.yaml", arm)
    rig = await make_rig(profile=profile)
    start = len(rig.fake.received)
    await rig.hj.configure(stop_mode="hold")
    assert rig.hj.configured
    shoulder, elbow = sent(rig.fake, "CONFIGURE_JOINT", start)
    lo, hi = DEG(-150), DEG(150)

    # direction -1: the joint's upper limit is the actuator's minimum
    assert shoulder.ch == 0
    assert shoulder.limits.min == pytest.approx((hi + 0.1) * -5.0, rel=1e-12)
    assert shoulder.limits.max == pytest.approx((lo + 0.1) * -5.0, rel=1e-12)
    assert shoulder.limits.vel == pytest.approx(DEG(120) * 5.0, rel=1e-12)
    assert shoulder.limits.acc == pytest.approx(ACC * 5.0, rel=1e-12)
    assert shoulder.stop_mode == "hold"
    # motor, encoder and pid come from the profile
    assert shoulder.motor == {"type": "stepper_closed_loop", "steps_per_rev": 200, "microsteps": 16}
    assert shoulder.encoder == {"type": "quadrature", "cpr": 4000}
    assert shoulder.pid is not None and shoulder.pid.kp == 8.0

    assert elbow.ch == 1
    assert elbow.limits.min == pytest.approx((lo - 0.2) * 2.0, rel=1e-12)
    assert elbow.limits.max == pytest.approx((hi - 0.2) * 2.0, rel=1e-12)
    assert elbow.limits.vel == pytest.approx(DEG(180) * 2.0, rel=1e-12)
    assert elbow.limits.acc == pytest.approx(ACC * 2.0, rel=1e-12)
    assert elbow.encoder == {"type": "as5047_spi", "cpr": 16384}
    # The device took them
    assert rig.fake.channels[0].limits == shoulder.limits


async def test_without_a_profile_the_board_keeps_its_motor_and_encoder(rig: Rig) -> None:
    start = len(rig.fake.received)
    await rig.hj.configure()
    for msg in sent(rig.fake, "CONFIGURE_JOINT", start):
        assert (msg.motor, msg.encoder, msg.pid, msg.stop_mode) == ({}, {}, None, "decel")


async def test_configure_refuses_missing_acceleration_and_sends_nothing(
    make_rig: Any, plain_arm: RobotModel
) -> None:
    rig = await make_rig(plain_arm)
    start = len(rig.fake.received)
    with pytest.raises(HardwareConfigError) as err:
        await rig.hj.configure()
    assert len(err.value.problems) == 2
    assert "joint 'shoulder' needs limits.acceleration" in str(err.value)
    assert not rig.hj.configured
    await asyncio.sleep(0.05)
    assert sent(rig.fake, "CONFIGURE_JOINT", start) == []


async def test_enable_and_disable_reach_the_mapped_channels(rig: Rig) -> None:
    await rig.hj.configure()
    start = len(rig.fake.received)
    await rig.hj.enable()
    assert [m.ch for m in sent(rig.fake, "ENABLE", start)] == [0, 1]
    assert all(c.enabled for c in rig.fake.channels)
    await rig.hj.disable()
    assert [m.ch for m in sent(rig.fake, "DISABLE", start)] == [0, 1]
    assert not any(c.enabled for c in rig.fake.channels)


# ---------------------------------------------------------------------------
# Commands
# ---------------------------------------------------------------------------
async def test_a_commanded_pose_is_reached_and_read_matches_the_device(
    rig: Rig, mapping: RobotMapping
) -> None:
    await rig.ready()
    target = (0.3, -0.5)  # actuators: -2.0 and -1.4, exact in telemetry's 6 decimals
    assert rig.hj.command(target) == target
    assert rig.hj.read().q_cmd == target

    await until(lambda: rig.hj.read().q == pytest.approx(target, abs=1e-3), 3.0)

    # Once the motors have settled, read() is the device's positions mapped back.
    await until(lambda: abs(rig.fake.channels[0].pos + 2.0) < 1e-12, 3.0)
    await until(lambda: abs(rig.fake.channels[1].pos + 1.4) < 1e-12, 3.0)
    t = rig.hj.read().t
    await until(lambda: rig.hj.read().t > t)  # a frame sent after settling
    state = rig.hj.read()
    for got, want in zip(state.q, as_joints(mapping, rig.fake), strict=True):
        assert got == pytest.approx(want, abs=1e-6)  # bin1 telemetry is float32
    assert state.q_cmd == target
    assert state.qd == (0.0, 0.0)
    assert not rig.hj.stale
    assert rig.hj.last_error is None


async def test_read_maps_telemetry_back_to_joints(arm: RobotModel, mapping: RobotMapping) -> None:
    dev = SimpleNamespace(id="dev7", client=None)
    hj = HardwareJoints(arm, mapping, {DEVICE: dev})  # type: ignore[dict-item]
    rows = ({"pos": -1.234567, "vel": 0.5, "cur": 0.3}, {"pos": 0.987654, "vel": -0.25})
    hj.on_telemetry(TelemetryFrame("dev7", 1.0, rows))
    hj.on_telemetry(TelemetryFrame("another", 1.0, ({"pos": 9.0}, {"pos": 9.0})))  # ignored
    state = hj.read()
    assert state.q[0] == pytest.approx(SHOULDER.to_joint(-1.234567), abs=1e-12)
    assert state.q[1] == pytest.approx(ELBOW.to_joint(0.987654), abs=1e-12)
    assert state.qd[0] == pytest.approx(0.5 / -5.0, abs=1e-12)
    assert state.qd[1] == pytest.approx(-0.25 / 2.0, abs=1e-12)
    assert state.q_cmd == arm.home


async def test_an_out_of_limit_command_sends_nothing_and_raises(rig: Rig) -> None:
    await rig.ready()
    start = len(rig.fake.received)
    for bad in [(DEG(151), 0.0), (0.0, DEG(-150.001)), (DEG(-170), DEG(170))]:
        with pytest.raises(OutOfLimits) as err:
            rig.hj.command(bad)
        assert isinstance(err.value, ValueError)
    assert [v.joint for v in err.value.violations] == ["shoulder", "elbow"]
    assert "shoulder = -2.96706 is outside [-2.61799, 2.61799]" in str(err.value)
    with pytest.raises(ValueError, match="expected 2 joint values"):
        rig.hj.command((0.0,))
    with pytest.raises(ValueError, match="finite"):
        rig.hj.command((math.nan, 0.0))
    with pytest.raises(ValueError, match="qd_max"):
        rig.hj.command((0.0, 0.0), qd_max=(1.0, 0.0))
    q_cmd = rig.hj.read().q_cmd
    assert q_cmd == rig.hj.model.home  # nothing was accepted

    # The limits themselves are allowed. The hand-over keeps order, so once
    # this command has arrived, anything sent before it would have too.
    edge = (DEG(150), DEG(-150))
    rig.hj.command(edge)
    await until(lambda: len(sent(rig.fake, "SET_POSITION", start)) == 2)
    assert [m.pos for m in sent(rig.fake, "SET_POSITION", start)] == [
        SHOULDER.to_actuator(edge[0]),
        ELBOW.to_actuator(edge[1]),
    ]
    assert q_cmd != edge and rig.hj.read().q_cmd == edge
    await asyncio.sleep(0.05)
    assert rig.hj.last_error is None  # the device accepted the limits exactly


async def test_qd_max_reaches_the_device_as_vel_max(rig: Rig) -> None:
    await rig.ready()
    start = len(rig.fake.received)
    rig.hj.command((0.2, 0.1), qd_max=(0.5, 0.25))
    rig.hj.command((0.2, 0.1))
    await until(lambda: len(sent(rig.fake, "SET_POSITION", start)) == 4)
    capped = sent(rig.fake, "SET_POSITION", start)
    assert [(m.ch, m.vel_max) for m in capped[:2]] == [(0, 2.5), (1, 0.5)]  # |x5|, x2
    assert [m.vel_max for m in capped[2:]] == [None, None]  # the device's own limit
    assert all(m.ack is None for m in capped)  # acknowledged
    await asyncio.sleep(0.05)
    assert rig.hj.last_error is None


@pytest.mark.parametrize("ack", [True, False])
async def test_commands_from_4_threads_arrive_in_order_per_thread(
    make_rig: Any, mapping: RobotMapping, ack: bool
) -> None:
    rig = await make_rig(ack=ack)
    await rig.ready()
    start = len(rig.fake.received)
    per_thread = 25
    barrier = threading.Barrier(4)
    errors: list[BaseException] = []

    def worker(k: int) -> None:
        barrier.wait()
        try:
            for i in range(per_thread):
                # shoulder carries (thread, index); the elbow follows along
                rig.hj.command((-1.0 + 0.5 * k + 0.001 * i, 0.1 * k))
        except BaseException as exc:  # pragma: no cover - reported below
            errors.append(exc)

    await asyncio.gather(*(asyncio.to_thread(worker, k) for k in range(4)))
    assert errors == []
    total = 4 * per_thread
    await until(lambda: len(sent(rig.fake, "SET_POSITION", start)) == 2 * total, 3.0)

    seen: dict[int, list[int]] = {k: [] for k in range(4)}
    for msg in sent(rig.fake, "SET_POSITION", start):
        assert (msg.ack is None) if ack else (msg.ack is False)
        if msg.ch == 0:
            v = SHOULDER.to_joint(msg.pos) + 1.0
            k = int(v / 0.5 + 0.25)
            seen[k].append(round((v - 0.5 * k) / 0.001))
    assert seen == {k: list(range(per_thread)) for k in range(4)}
    await asyncio.sleep(0.05)
    assert rig.hj.last_error is None
    assert rig.fake.channels[0].fault is None


async def test_a_refused_setpoint_is_reported(rig: Rig) -> None:
    await rig.hj.configure()  # but not enabled
    failures: list[CommandFailure] = []
    rig.hj.on_error = failures.append
    rig.hj.command((0.1, 0.1))
    await until(lambda: len(failures) == 2)
    assert {(f.joint, f.channel, f.code, f.message) for f in failures} == {
        ("shoulder", 0, "NOT_ENABLED", "SET_POSITION"),
        ("elbow", 1, "NOT_ENABLED", "SET_POSITION"),
    }
    last = rig.hj.last_error
    assert last is not None and last.device == DEVICE
    rig.hj.clear_error()
    assert rig.hj.last_error is None


async def test_a_superseded_setpoint_is_never_retried(rig: Rig) -> None:
    await rig.ready()
    # Alone, a setpoint whose ACK is lost is sent again.
    start = len(rig.fake.received)
    rig.fake.drop_replies(1, types=["SET_POSITION"])
    rig.hj.command((0.1, 0.0))
    await asyncio.sleep(0.3)
    assert [m.ch for m in sent(rig.fake, "SET_POSITION", start)] == [0, 1, 0]
    assert rig.hj.last_error is None

    # Followed by a newer one, it isn't: a late retry would send the joint back.
    start = len(rig.fake.received)
    rig.fake.drop_replies(1, types=["SET_POSITION"])
    rig.hj.command((0.2, 0.0))
    rig.hj.command((0.3, 0.0))
    await asyncio.sleep(0.3)
    ch0 = [m.pos for m in sent(rig.fake, "SET_POSITION", start) if m.ch == 0]
    assert ch0 == [SHOULDER.to_actuator(0.2), SHOULDER.to_actuator(0.3)]
    assert rig.fake.channels[0].target == SHOULDER.to_actuator(0.3)
    assert rig.hj.last_error is None


# ---------------------------------------------------------------------------
# Telemetry and staleness
# ---------------------------------------------------------------------------
class Clock:
    def __init__(self) -> None:
        self.t = 100.0

    def __call__(self) -> float:
        return self.t


def frame(t: float, a: float = 0.0) -> TelemetryFrame:
    return TelemetryFrame("dev1", t, ({"pos": a, "vel": 0.0}, {"pos": a, "vel": 0.0}))


async def test_before_any_telemetry_the_state_is_the_command_and_stale(
    arm: RobotModel, mapping: RobotMapping
) -> None:
    clock = Clock()
    dev = SimpleNamespace(id="dev1", client=None)
    hj = HardwareJoints(
        arm, mapping, {DEVICE: dev}, q0=(0.25, -0.5), clock=clock, telemetry_period=0.02
    )  # type: ignore[dict-item]
    state = hj.read()
    assert (state.q, state.qd, state.q_cmd, state.t) == (
        (0.25, -0.5),
        (0.0, 0.0),
        (0.25, -0.5),
        100,
    )
    assert hj.stale and not hj.measured

    hj.on_telemetry(frame(5.0))
    assert not hj.stale and hj.measured
    assert hj.read().t == 100.0  # when the frame arrived
    clock.t += 0.059
    assert not hj.stale
    clock.t += 0.002  # more than 3 frame periods (60 ms) without a frame
    assert hj.stale
    hj.on_telemetry(frame(5.1))
    assert not hj.stale


async def test_the_frame_period_is_learnt_from_the_device_clock(
    arm: RobotModel, mapping: RobotMapping
) -> None:
    clock = Clock()
    dev = SimpleNamespace(id="dev1", client=None)
    hj = HardwareJoints(arm, mapping, {DEVICE: dev}, clock=clock)  # type: ignore[dict-item]
    for i in range(30):  # 10 Hz telemetry
        hj.on_telemetry(frame(i * 0.1))
        clock.t += 0.1
    clock.t -= 0.1
    clock.t += 0.25
    assert not hj.stale  # 3 periods at 10 Hz is 0.3 s
    clock.t += 0.1
    assert hj.stale


async def test_staleness_flips_when_telemetry_stops(rig: Rig) -> None:
    await rig.ready()
    assert not rig.hj.stale
    await rig.dev.client.request(SetTelemetry, rate_hz=0, fields=["pos"])
    await until(lambda: rig.hj.stale, 1.0)
    q = rig.hj.read().q
    await asyncio.sleep(0.05)
    assert rig.hj.read().q == q  # the last known position
    await rig.dev.client.request(SetTelemetry, rate_hz=50, fields=list(rig.dev.telemetry))
    await until(lambda: not rig.hj.stale, 1.0)


# ---------------------------------------------------------------------------
# Stop and close
# ---------------------------------------------------------------------------
async def test_stop_reaches_the_device_as_stop_hold(rig: Rig, mapping: RobotMapping) -> None:
    await rig.ready()
    rig.hj.command((DEG(140), DEG(-140)))
    await until(lambda: abs(rig.fake.channels[0].vel) > 1.0)  # well under way
    start = len(rig.fake.received)
    await asyncio.to_thread(rig.hj.stop)
    stop = (await rig.fake.wait_for("STOP", start=start)).message
    assert (stop.mode, stop.ch) == ("hold", None)

    # The command is now where the joints were; the motors come to rest there.
    q_cmd = rig.hj.read().q_cmd
    assert q_cmd != (DEG(140), DEG(-140))
    await asyncio.sleep(0.3)
    assert {m.mode for m in sent(rig.fake, "STOP", start)} == {"hold"}
    assert all(c.mode == "hold" for c in rig.fake.channels)
    here = as_joints(mapping, rig.fake)
    await asyncio.sleep(0.1)
    assert as_joints(mapping, rig.fake) == pytest.approx(here, abs=1e-6)  # the lag settling
    assert rig.hj.last_error is None


async def test_after_aclose_commands_are_refused(rig: Rig) -> None:
    await rig.hj.aclose()
    with pytest.raises(HardwareJointsClosed):
        rig.hj.command((0.0, 0.0))
    with pytest.raises(HardwareJointsClosed):
        rig.hj.stop()
