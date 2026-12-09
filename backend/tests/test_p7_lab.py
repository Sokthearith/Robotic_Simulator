"""The motor lab (P7-T23) and the session's gains requests (P7-T20), against FakeDevice.

- ``hw.pattern.start`` on a device: refused before the bench confirmation
  (``BENCH_NOT_CONFIRMED``) and beyond 15° or 25 % of the velocity limit, with
  nothing sent; it plays, is recorded and ends by itself, by
  ``hw.pattern.stop`` and by STOP. Every setpoint stays inside the bounds.
- ``analysis.encoders`` on a recorded pattern finds FakeDevice's 0.69°
  backlash, and a gear error.
- ``hw.step``'s result has IAE, tuning hints and the gains it ran with.
- ``hw.telemetry_auto`` picks the highest rate the link carries at ≤ 50 %.
- ``hw.gains.read`` reads the device's gains (``GET_GAINS``); ``hw.gains.save``
  writes them to the profile (never the board).
"""

from __future__ import annotations

import asyncio
import math

import numpy as np
import pytest
import yaml
from p7_rig import DEG, Rig, close_rig, make_rig, profile_text

from robotic_simulator.analysis.encoders import compare_encoders
from robotic_simulator.analysis.hints import tuning_hints
from robotic_simulator.api import schemas as s
from robotic_simulator.hardware.profiles import store
from robotic_simulator.session.patterns import pattern_offset, pattern_peak_speed
from robotic_simulator.telemetry.bandwidth import LINK_BUDGET, best_rate, frame_bytes

GEAR = 5.0
VEL = DEG(120)  # two_link_arm shoulder
MAPPING = {"shoulder": (0, GEAR, 1, 0.0), "elbow": (1, 2.0, 1, 0.0)}
ENCODER2 = profile_text(
    [
        "      - {ch: 0, motor: {type: stepper_closed_loop}, encoder: {type: quadrature},"
        " encoder2: {type: as5600, cpr: 4096}}\n",
        "      - {ch: 1, motor: {type: stepper_closed_loop}, encoder: {type: quadrature}}\n",
    ],
    f"  shoulder: {{device: bench, channel: 0, gear_ratio: {GEAR}}}\n"
    "  elbow: {device: bench, channel: 1, gear_ratio: 2}\n",
)


async def enabled(fake: dict, profile: str | None = None) -> Rig:
    rig = await make_rig(fake=fake, profile=profile, mapping=MAPPING, hardware_mode=True)
    reply = await rig.one(s.HwEnable())
    assert reply.type == "hw.motion" and reply.enabled, reply
    return rig


async def wait_pattern_end(rig: Rig, timeout: float = 10.0) -> s.HwPattern:
    deadline = asyncio.get_running_loop().time() + timeout
    while asyncio.get_running_loop().time() < deadline:
        ended = [p for p in rig.pushed_of(s.HwPattern) if not p.running]
        if ended:
            return ended[-1]
        await asyncio.sleep(0.05)
    raise AssertionError("the pattern didn't end")


def test_the_patterns_are_back_at_the_start_after_each_period() -> None:
    for kind in ("sine", "triangle", "back_and_forth"):
        assert pattern_offset(kind, 0.1, 2.0, 0.0) == pytest.approx(0.0)
        assert pattern_offset(kind, 0.1, 2.0, 4.0) == pytest.approx(0.0, abs=1e-12)
        ts = np.linspace(0, 2, 2001)
        xs = [pattern_offset(kind, 0.1, 2.0, float(t)) for t in ts]
        assert max(xs) == pytest.approx(0.1, abs=1e-6)
        speed = np.max(np.abs(np.diff(xs) / np.diff(ts)))
        assert speed == pytest.approx(pattern_peak_speed(kind, 0.1, 2.0), rel=0.01)


async def test_a_pattern_waits_for_the_bench_and_stays_inside_the_bounds() -> None:
    rig = await enabled({})
    try:
        start = len(rig.fake.received)
        sine = s.HwPatternStart(joint="shoulder", kind="sine", amplitude=DEG(3), period=1.0)
        refused = await rig.one(sine)
        assert refused.code == "BENCH_NOT_CONFIRMED", refused
        await rig.one(s.HwBenchConfirm(on_bench=True, estop_in_reach=True))
        too_far = await rig.one(sine.model_copy(update={"amplitude": DEG(16)}))
        assert too_far.code == "BAD_MESSAGE" and "15°" in too_far.message
        too_fast = await rig.one(sine.model_copy(update={"period": 0.2}))
        assert too_fast.code == "BAD_MESSAGE" and "period" in too_fast.hint
        await rig.settle(0.1)
        assert rig.sent("SET_POSITION", start) == []

        started = await rig.one(sine.model_copy(update={"cycles": 2}))
        assert started.type == "hw.pattern" and started.running and started.recording
        ended = await wait_pattern_end(rig)
        assert ended.reason == "finished" and ended.cycles_done == 2
        points = [p for p in rig.sent("SET_POSITION", start) if p.ch == 0]
        assert len(points) > 50
        base = 0.0  # the arm starts at 0: so does the motor (gear 5, no zero offset)
        assert max(abs(p.pos - base) for p in points) <= DEG(3) * GEAR * 1.05
        assert all(p.vel_max <= 0.25 * VEL * GEAR * (1 + 1e-9) for p in points)
        assert points[-1].pos == pytest.approx(base, abs=1e-6)
        recording = rig.manager.recorder.get(started.recording)
        assert recording is not None and len(recording.trace("shoulder").t) > 50
    finally:
        await close_rig(rig)


async def test_stop_and_hw_pattern_stop_end_a_pattern() -> None:
    rig = await enabled({})
    try:
        await rig.one(s.HwBenchConfirm(on_bench=True, estop_in_reach=True))
        tri = s.HwPatternStart(
            joint="elbow", kind="triangle", amplitude=DEG(2), period=2.0, cycles=10
        )
        assert (await rig.one(tri)).running
        await rig.settle(0.3)
        stopped = await rig.one(s.HwPatternStop())
        assert stopped.type == "hw.pattern" and stopped.reason == "stopped" and not stopped.running

        assert (await rig.one(tri)).running
        await rig.settle(0.2)
        await rig.one(s.HwStop())
        ended = await wait_pattern_end(rig)
        assert ended.reason == "stopped"
        assert not rig.hw.calibration.bench_confirmed  # STOP clears it (rule 11)
    finally:
        await close_rig(rig)


async def test_the_encoder_compare_finds_the_backlash_and_the_gear_error() -> None:
    rig = await enabled({"backlash": DEG(0.69), "gear_error": 0.04}, ENCODER2)
    try:
        await rig.one(s.HwBenchConfirm(on_bench=True, estop_in_reach=True))
        started = await rig.one(
            s.HwPatternStart(
                joint="shoulder", kind="triangle", amplitude=DEG(4), period=2.0, cycles=2
            )
        )
        assert started.running, started
        assert (await wait_pattern_end(rig)).reason == "finished"
        compare = await rig.one(s.AnalysisEncoders(recording=started.recording, joint="shoulder"))
        assert compare.type == "analysis.encoder_compare", compare
        assert math.degrees(compare.backlash) == pytest.approx(0.69, abs=0.08)
        assert compare.gear.configured == GEAR
        assert compare.gear.suggested == pytest.approx(5.2, abs=0.03)
        assert [x.name for x in compare.series] == ["motor", "joint", "delta"]
        assert compare.xy is not None and compare.xy.x_name == "joint"
    finally:
        await close_rig(rig)


def test_compare_encoders_on_made_up_data() -> None:
    t = np.linspace(0, 4, 2001)
    motor = 0.1 * np.sin(2 * np.pi * t / 2)  # joint side, through a 2 % wrong gear
    joint = np.zeros_like(motor)
    half, shaft = 0.005 * 1.02, 0.0  # 0.01 rad of play (joint side)
    for k, value in enumerate(motor):  # the joint follows the motor through the play
        shaft = min(max(shaft, value - half), value + half)
        joint[k] = shaft / 1.02
    got = compare_encoders(t, motor, joint)
    assert got.backlash == pytest.approx(0.0102, rel=0.05)
    assert got.gear_error == pytest.approx(0.02, rel=0.02)
    assert abs(got.drift) < 1e-3
    assert compare_encoders(t, t * 0.1, t * 0.1).backlash is None  # no reversal


async def test_a_step_reports_iae_hints_and_its_gains() -> None:
    rig = await enabled({"plant": True})
    try:
        await rig.one(s.HwGains(joint="shoulder", gains={"kp": 8.0}, confirm=True))
        result = await rig.one(s.HwStep(joint="shoulder", delta=DEG(4)))
        assert result.type == "hw.step_result", result
        assert result.metrics.iae is not None and result.metrics.iae > 0
        assert result.hints and all(isinstance(h, str) for h in result.hints)
        assert result.gains is not None and result.gains["kp"] == 8.0
    finally:
        await close_rig(rig)


def test_tuning_hints_name_the_channels_gains() -> None:
    class M:
        overshoot, rise_time, settling_time = 30.0, 0.1, 0.5
        steady_state_error, initial, target, band = 0.0, 0.0, 1.0, 0.02

    assert tuning_hints(M, ["kp", "ki", "kd"]) == [
        "Overshoot is 30 %: lower kp a little, or raise kd"
    ]
    hints = tuning_hints(M, ["pos_gain", "vel_gain", "vel_integrator_gain"])
    assert "pos_gain" in hints[0] and "vel_gain" in hints[0]


async def test_the_automatic_telemetry_rate_fits_the_link() -> None:
    rig = await make_rig(fake={"max_telemetry_hz": 1000}, mapping=MAPPING)
    try:
        budget = await rig.one(s.HwTelemetryAuto(device=rig.device))
        assert budget.type == "hw.telemetry_budget" and budget.auto, budget
        dev = rig.manager.devices[rig.device]
        assert budget.hz == dev.telemetry_hz and 50 < budget.hz <= 1000
        assert budget.load <= LINK_BUDGET
        off = await rig.one(s.HwTelemetryAuto(device=rig.device, on=False))
        assert not off.auto and off.hz == budget.hz
    finally:
        await close_rig(rig)


def test_best_rate_keeps_the_link_half_free() -> None:
    hz, load = best_rate("v0", "serial", 921_600, 2, 3, 10_000)
    assert load <= LINK_BUDGET and (hz + 1) * load / hz > LINK_BUDGET
    fast, _ = best_rate("bin1", "serial", 921_600, 2, 3, 10_000)
    assert fast > hz  # binary frames are shorter
    assert frame_bytes("bin1", 2, 3) < frame_bytes("v0", 2, 3)
    assert best_rate("v0", "serial", 921_600, 2, 3, 100)[0] == 100  # the device's cap


async def test_gains_are_read_from_the_device_and_saved_to_the_profile() -> None:
    rig = await make_rig(fake={"plant": True, "phase7": True}, mapping=MAPPING)
    try:
        read = await rig.one(s.HwGainsRead(joint="shoulder"))
        assert read.type == "hw.gains" and read.source == "device", read
        assert set(read.gains) >= {"kp", "ki", "kd"}
        assert rig.sent("GET_GAINS")

        start = len(rig.fake.received)
        saved = await rig.one(s.HwGainsSave(joint="shoulder", profile="lab"))
        assert saved.type == "hw.profile_saved", saved
        assert saved.saved == ["shoulder: gains"]
        doc = yaml.safe_load(store.profile_path("lab").read_text())
        channel = doc["devices"][0]["channels"][0]
        assert channel["gains"]["kp"] == pytest.approx(read.gains["kp"])
        await rig.settle(0.05)
        flash = [x for x in rig.fake.received[start:] if x.message.t not in ("GET_STATUS", "PING")]
        assert flash == []  # nothing is written to the board
    finally:
        await close_rig(rig)


async def test_gains_read_needs_the_feature() -> None:
    rig = await make_rig(mapping=MAPPING)
    try:
        refused = await rig.one(s.HwGainsRead(joint="shoulder"))
        assert refused.code == "NOT_SUPPORTED"
        nothing = await rig.one(s.HwGainsSave(joint="shoulder", profile="lab"))
        assert nothing.code == "HW_NOT_READY"
    finally:
        await close_rig(rig)
