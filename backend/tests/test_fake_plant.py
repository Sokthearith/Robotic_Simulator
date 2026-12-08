"""FakeDevice's simulated motor and PID (P5-T4, ``hardware/devices/sim_plant.py``).

Acceptance (PLAN-phase-5 Step 3): with the default gains a step overshoots
by under 5 %; with ``kp`` doubled, by over 10 %; ``SET_GAINS`` while enabled
changes the response without a jump in the target or a fault (the last part
is ``gains_checks.accepted_while_enabled``). The plant is checked in
simulated time first (exact, fast), then through FakeDevice over the
protocol, in real time."""

from __future__ import annotations

import asyncio
import math

import numpy as np
import pytest

from robotic_simulator.hardware.devices.client import DeviceClient, Nacked
from robotic_simulator.hardware.devices.fake import (
    DEFAULT_LIMITS,
    FEATURES,
    OVERSPEED_FACTOR,
    FakeDevice,
    SimChannel,
    _parse,
    device_options,
    start_fake_device,
)
from robotic_simulator.hardware.devices.sim_plant import (
    DEFAULT_GAINS,
    GAIN_NAMES,
    MotorParams,
    MotorSim,
    PidController,
)
from robotic_simulator.hardware.protocol import messages as m
from robotic_simulator.hardware.transports import loopback_pair

DT = 0.001
STEP_SIZES = [0.05, 0.0873, 0.15]  # rad; 0.0873 is the 5° step of a step test


def _overshoot(response: np.ndarray, start: float, target: float) -> float:
    """% of the step size."""
    size = target - start
    return float(max(0.0, (np.max((response - start) * math.copysign(1, size)) - abs(size))))


def _step_response(gains: dict[str, float], size: float, seconds: float = 1.5) -> np.ndarray:
    sim = MotorSim(pid=PidController(**gains))
    out = np.empty(int(seconds / DT))
    for i in range(len(out)):
        sim.step(DT, size)
        out[i] = sim.position
    return out


# ---------------------------------------------------------------------------
# The plant and its PID, in simulated time
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("size", STEP_SIZES)
def test_the_default_gains_overshoot_a_step_by_under_5_percent(size: float) -> None:
    response = _step_response(DEFAULT_GAINS, size)
    assert _overshoot(response, 0.0, size) / size < 0.05
    # It gets there, within the band friction can hold it in (the integrator
    # frees it slowly, as on a real motor).
    assert response[-1] == pytest.approx(size, abs=0.005)


@pytest.mark.parametrize("size", STEP_SIZES)
def test_doubling_kp_makes_a_step_overshoot_by_over_10_percent(size: float) -> None:
    response = _step_response({**DEFAULT_GAINS, "kp": 2 * DEFAULT_GAINS["kp"]}, size)
    assert _overshoot(response, 0.0, size) / size > 0.10


def test_the_derivative_acts_on_the_measurement_so_a_step_gives_no_kick() -> None:
    pid = PidController(kp=2.0, ki=0.0, kd=5.0)
    assert pid.update(0.1, velocity=0.0, dt=DT) == pytest.approx(0.2)  # kp·e only


def test_the_integrator_is_clamped_to_i_max_and_holds_while_saturated() -> None:
    pid = PidController(kp=0.0, ki=100.0, kd=0.0, i_max=0.3)
    for _ in range(1000):
        pid.update(1.0, 0.0, DT)
    assert pid.integral == pytest.approx(0.3)
    saturated = PidController(kp=20.0, ki=100.0, kd=0.0, i_max=0.5)
    for _ in range(100):
        assert saturated.update(1.0, 0.0, DT) == 1.0
    assert saturated.integral == 0.0  # it never wound up behind the saturation


def test_new_gains_keep_the_integrator_clamped_to_the_new_i_max() -> None:
    pid = PidController(kp=0.0, ki=50.0, kd=0.0, i_max=0.4)
    for _ in range(200):
        pid.update(0.1, 0.0, DT)
    kept = pid.integral
    pid.set_gains({"kp": 3.0})
    assert pid.integral == kept and pid.kp == 3.0
    pid.set_gains({"i_max": 0.1})
    assert pid.integral == pytest.approx(0.1)
    with pytest.raises(ValueError, match="unknown gain"):
        pid.set_gains({"kv": 1.0})
    assert set(pid.gains) == set(GAIN_NAMES)


def test_friction_holds_a_motor_at_rest_against_a_small_output() -> None:
    sim = MotorSim(params=MotorParams(counts_per_rev=0))
    sim.output = 0.0
    pid = PidController(kp=0.005, ki=0.0, kd=0.0)  # 0.005·0.1 rad → 0.3 rad/s² < friction
    sim.pid = pid
    for _ in range(500):
        sim.step(DT, 0.1)
    assert sim.theta == 0.0


def test_a_disabled_motor_coasts_to_a_stop() -> None:
    sim = MotorSim(params=MotorParams(counts_per_rev=0))
    sim.omega = 5.0
    for _ in range(2000):
        sim.step(DT, None)
    assert sim.omega == 0.0 and sim.output == 0.0
    assert 0.1 < sim.theta < 5.0 / MotorParams().damping + 0.01


def test_the_encoder_reads_whole_counts() -> None:
    params = MotorParams(counts_per_rev=4096)
    sim = MotorSim(params=params)
    for _ in range(300):
        sim.step(DT, 0.1234)
    counts = sim.position / (2 * math.pi / 4096)
    assert counts == pytest.approx(round(counts), abs=1e-9)
    assert sim.theta != sim.position


def test_noise_is_added_to_the_reading() -> None:
    sim = MotorSim(params=MotorParams(counts_per_rev=0, noise=0.001), seed=1)
    readings = []
    for _ in range(500):
        sim.step(DT, None)
        readings.append(sim.position)
    assert 0.0005 < float(np.std(readings)) < 0.002


def test_set_zero_moves_the_reading_not_the_motor() -> None:
    sim = MotorSim()
    for _ in range(300):
        sim.step(DT, 0.2)
    theta = sim.theta
    sim.zero(1.0)
    assert sim.position == 1.0 and sim.theta == theta


# ---------------------------------------------------------------------------
# Through FakeDevice
# ---------------------------------------------------------------------------
def test_a_default_fake_device_is_unchanged() -> None:
    host, end = loopback_pair()
    device = FakeDevice(end, channels=2)
    assert device.plant is None and list(device.features) == list(FEATURES)
    assert all(c.sim is None for c in device.channels)
    assert all(c.gains is None for c in device._capabilities.channels)


def test_with_a_plant_it_lists_pid_tuning_and_the_gains() -> None:
    host, end = loopback_pair()
    device = FakeDevice(end, channels=2, plant=True)
    assert "pid_tuning" in device.features and "set_zero" in device.features
    assert [c.gains for c in device._capabilities.channels] == [list(GAIN_NAMES)] * 2
    assert all(c.sim is not None and c.sim.pid.gains == DEFAULT_GAINS for c in device.channels)


def test_the_plant_option_on_the_command_line() -> None:
    assert device_options(_parse(["--pty", "--plant"]))["plant"] is True
    assert "plant" not in device_options(_parse(["--pty"]))


STEP_LIMITS = m.JointLimits(min=-3.0, max=3.0, vel=100.0, acc=1e5)
"""Limits that leave the trajectory a near-step, so the loop's own overshoot shows."""


async def test_set_gains_over_the_protocol_changes_the_next_steps_overshoot() -> None:
    """The defaults: under 5 %. SET_GAINS doubling kp while enabled: over 10 %."""
    transport, device = await start_fake_device(channels=1, plant=True)
    positions: list[tuple[float, float]] = []

    def on_telemetry(msg: m.Telemetry) -> None:
        positions.append((msg.t_us / 1e6, msg.d[0][0]))

    client = DeviceClient(transport, on_telemetry=on_telemetry)
    try:
        await client.connect()
        await client.request(m.ConfigureJoint, ch=0, motor={}, encoder={}, limits=STEP_LIMITS)
        await client.request(m.SetTelemetry, rate_hz=500, fields=["pos"])
        await client.request(m.Enable, ch=0)

        async def step(target: float) -> float:
            start = device.channels[0].pos
            begin = len(positions)
            await client.request(m.SetPosition, ch=0, pos=target)
            await asyncio.sleep(0.8)
            trace = np.array([p for _, p in positions[begin:]])
            return _overshoot(trace, start, target) / abs(target - start) * 100

        assert await step(0.0873) < 5.0
        await client.request(m.SetGains, ch=0, gains={"kp": 2 * DEFAULT_GAINS["kp"]})
        assert device.channels[0].sim is not None
        assert device.channels[0].sim.pid.kp == 2 * DEFAULT_GAINS["kp"]
        assert await step(0.0) > 10.0
        assert device.channels[0].fault is None
    finally:
        await client.close()
        await device.close()


async def test_configure_joint_sets_the_gains_or_keeps_them() -> None:
    transport, device = await start_fake_device(channels=1, plant=True)
    client = DeviceClient(transport)
    try:
        await client.connect()
        await client.request(
            m.ConfigureJoint,
            ch=0,
            motor={},
            encoder={"cpr": 4096},
            limits=STEP_LIMITS,
            pid=m.PidGains(kp=1.5, ki=0.5, kd=0.02),
        )
        sim = device.channels[0].sim
        assert sim is not None
        # pid sets every gain; i_max omitted is no bound, as on the firmware.
        assert sim.pid.gains == {"kp": 1.5, "ki": 0.5, "kd": 0.02, "i_max": math.inf}
        assert sim.params.counts_per_rev == 4096
        await client.request(m.SetGains, ch=0, gains={"kd": 0.03})
        # Configured again without pid or cpr: the gains stay, the encoder is the default.
        await client.request(m.ConfigureJoint, ch=0, motor={}, encoder={}, limits=STEP_LIMITS)
        assert sim.pid.gains == {"kp": 1.5, "ki": 0.5, "kd": 0.03, "i_max": math.inf}
        assert sim.params == MotorParams()
    finally:
        await client.close()
        await device.close()


async def test_out_and_cur_follow_the_controller() -> None:
    transport, device = await start_fake_device(channels=1, plant=True)
    client = DeviceClient(transport)
    try:
        await client.connect()
        await client.request(m.ConfigureJoint, ch=0, motor={}, encoder={}, limits=STEP_LIMITS)
        await client.request(m.Enable, ch=0)
        await client.request(m.SetPosition, ch=0, pos=0.3)
        await asyncio.sleep(0.01)
        c = device.channels[0]
        assert c.sim is not None
        assert c.out == c.sim.output != 0.0
        assert c.cur == pytest.approx(abs(c.sim.output) * MotorParams().current_at_full_output)
        await client.request(m.SetZero, ch=0, pos=1.0)  # enabled or not, the reading moves
        await asyncio.sleep(0.6)
        assert c.sim.position == pytest.approx(c.pos)
    finally:
        await client.close()
        await device.close()


# ---------------------------------------------------------------------------
# Overspeed (P5-H1): like the firmware's Channel::kOverspeedFactor
# ---------------------------------------------------------------------------
WILD_GAINS = {"kp": 20.0, "ki": 2000.0, "kd": 0.0, "i_max": 1.0}
"""Gains that make the loop run away: the motor overshoots far past the speed limit."""


def _run(gains: dict[str, float] | None, target: float = 0.5) -> tuple[str | None, float, float]:
    """(fault, when, the fastest |vel| seen) for a move to ``target`` in simulated time."""
    sim = MotorSim() if gains is None else MotorSim(pid=PidController(**gains))
    c = SimChannel(ch=0, limits=DEFAULT_LIMITS, sim=sim, enabled=True)
    c.mode, c.target = "position", target
    fastest = 0.0
    for i in range(3000):
        fault = c.step(DT, following_error_limit=0.5)
        fastest = max(fastest, abs(c.vel))
        if fault:
            return fault, i * DT, fastest
    return None, 3.0, fastest


def test_a_runaway_loop_latches_limit_once_it_passes_1_2_times_the_speed_limit() -> None:
    assert OVERSPEED_FACTOR == 1.2  # firmware Channel.h: kOverspeedFactor = 1.2f
    fault, when, fastest = _run(WILD_GAINS)
    assert fault == "LIMIT"
    assert when < 0.5
    assert fastest > OVERSPEED_FACTOR * DEFAULT_LIMITS.vel


def test_the_default_gains_never_trip_overspeed() -> None:
    fault, _, fastest = _run(None)
    assert fault is None
    assert fastest < DEFAULT_LIMITS.vel


async def test_overspeed_is_reported_and_stops_the_channel_over_the_protocol() -> None:
    transport, device = await start_fake_device(channels=1, plant=True)
    faults: list[m.Fault] = []
    client = DeviceClient(transport, on_fault=faults.append)
    try:
        await client.connect()
        await client.request(m.ConfigureJoint, ch=0, motor={}, encoder={}, limits=DEFAULT_LIMITS)
        await client.request(m.SetGains, ch=0, gains=WILD_GAINS)
        await client.request(m.Enable, ch=0)
        await client.request(m.SetPosition, ch=0, pos=0.5)
        for _ in range(200):
            if faults:
                break
            await asyncio.sleep(0.01)
        assert [(f.ch, f.code) for f in faults] == [(0, "LIMIT")]
        channel = device.channels[0]
        assert channel.fault == "LIMIT"
        assert channel.enabled  # LIMIT is a decel stop, not a disable
        with pytest.raises(Nacked) as refused:
            await client.request(m.SetPosition, ch=0, pos=0.0)
        assert refused.value.nack.code == "LIMIT"
    finally:
        await client.close()
        await device.close()
