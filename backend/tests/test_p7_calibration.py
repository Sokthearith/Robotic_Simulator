"""The calibration wizard (P7-T25, ADR-0029) against the miswired FakeDevice.

Done when (docs/PLAN-phase-7.md, G): on the miswired FakeDevice the wizard
finds and fixes each mistake, measures the gear ratio and saves to the
profile; no calibration command goes beyond 15° or 25 % speed, none before
the bench confirmation (SAFETY.md rule 11).

FakeDevice ``miswired``: ch0 a reversed open-loop stepper, ch1 a 5.2:1 belt
configured as 5:1, ch2 a reversed joint encoder, ch3 a DC motor whose encoder
counts backwards. Each test maps ``shoulder`` (gear 5) to one of them.
"""

from __future__ import annotations

import asyncio
import math
from typing import Any

import pytest
import yaml
from p7_rig import DEG, Rig, close_rig, make_rig, profile_text

from robotic_simulator.api import schemas as s
from robotic_simulator.hardware.profiles import store

GEAR = 5.0
VEL = DEG(120)  # two_link_arm shoulder: limits.velocity
CHANNELS = [
    "      - {ch: 0, motor: {type: stepper_open_loop}, encoder: {type: step_count},"
    " encoder2: {type: as5600}}\n",
    "      - {ch: 1, motor: {type: stepper_closed_loop}, encoder: {type: quadrature},"
    " encoder2: {type: as5600}}\n",
    "      - {ch: 2, motor: {type: stepper_closed_loop}, encoder: {type: quadrature},"
    " encoder2: {type: as5600}}\n",
    "      - {ch: 3, motor: {type: dc}, encoder: {type: quadrature}, encoder2: {type: as5600}}\n",
]
MOTION = {"CONFIGURE_JOINT", "ENABLE", "SET_POSITION", "TEST_MOVE", "SET_GAINS"}


def bench_profile(ch: int) -> str:
    return profile_text(
        CHANNELS, f"  shoulder: {{device: bench, channel: {ch}, gear_ratio: {GEAR}}}\n"
    )


async def miswired(ch: int) -> Rig:
    rig = await make_rig(
        channels=4,
        fake={"miswired": True},
        profile=bench_profile(ch),
        mapping={"shoulder": (ch, GEAR, 1, 0.0)},
    )
    store.profile_path("bench").parent.mkdir(parents=True, exist_ok=True)
    store.profile_path("bench").write_text(bench_profile(ch))
    return rig


def assert_bounded(rig: Rig) -> None:
    """Rule 11: every bench command ≤ 15° from its start and ≤ 25 % speed."""
    biggest = DEG(15) * GEAR * (1 + 1e-9)
    fastest = 0.25 * VEL * GEAR * (1 + 1e-9)
    centre: dict[int, float] = {}
    for x in rig.fake.received:
        msg = x.message
        if msg.t == "CONFIGURE_JOINT":
            centre[msg.ch] = (msg.limits.min + msg.limits.max) / 2
            assert msg.limits.vel <= fastest
            assert msg.test_move_max is None or msg.test_move_max <= biggest
        elif msg.t == "SET_POSITION":
            assert abs(msg.pos - centre[msg.ch]) <= biggest
            assert msg.vel_max is not None and msg.vel_max <= fastest
        elif msg.t == "TEST_MOVE":
            assert abs(msg.travel) <= biggest and msg.duty <= 0.25


def saved_channel(ch: int) -> dict[str, Any]:
    doc = yaml.safe_load(store.profile_path("bench").read_text())
    (device,) = doc["devices"]
    return next(c for c in device["channels"] if c["ch"] == ch)


async def test_nothing_moves_before_the_bench_confirmation() -> None:
    rig = await miswired(1)
    try:
        start = len(rig.fake.received)
        for request in (
            s.HwCalibDirection(joint="shoulder"),
            s.HwCalibGear(joint="shoulder"),
            s.HwCalibProtractor(joint="shoulder", move=DEG(10)),
            s.HwCalibAutotune(joint="shoulder"),
        ):
            refused = await rig.one(request)
            assert refused.code == "BENCH_NOT_CONFIRMED", (request, refused)
        await rig.settle(0.1)
        assert [x for x in rig.fake.received[start:] if x.message.t in MOTION] == []
    finally:
        await close_rig(rig)


async def test_the_bench_confirmation_is_cleared_by_stop_a_fault_and_a_new_robot() -> None:
    rig = await miswired(1)
    try:
        confirmed = await rig.one(s.HwBenchConfirm(on_bench=True, estop_in_reach=True))
        assert confirmed.type == "hw.bench" and confirmed.confirmed
        await rig.one(s.HwStop())
        cleared = rig.pushed_of(s.HwBench)
        assert cleared and not cleared[-1].confirmed and "STOP" in cleared[-1].reason
        assert (await rig.one(s.HwCalibGear(joint="shoulder"))).code == "BENCH_NOT_CONFIRMED"

        await rig.one(s.HwBenchConfirm(on_bench=True, estop_in_reach=True))
        rig.fake.inject_fault("ENCODER", 1)
        await rig.settle(0.2)
        assert "fault" in rig.pushed_of(s.HwBench)[-1].reason
        assert not rig.hw.calibration.bench_confirmed

        await rig.one(s.HwBenchConfirm(on_bench=True, estop_in_reach=True))
        await rig.ask(s.SessionLoadRobot(name="two_link_arm"))
        assert rig.pushed_of(s.HwBench)[-1].reason == "a new robot was loaded"
    finally:
        await close_rig(rig)


async def confirm(rig: Rig) -> None:
    await rig.one(s.HwBenchConfirm(on_bench=True, estop_in_reach=True))


async def test_a_reversed_motor_encoder_is_found_and_fixed() -> None:
    rig = await miswired(3)  # a DC motor whose encoder counts backwards
    try:
        await confirm(rig)
        found = await rig.one(s.HwCalibDirection(joint="shoulder"))
        assert found.type == "hw.calib.result", found
        assert not found.ok and found.findings["motor_encoder"] == "reversed"
        assert found.proposed.encoder_invert is True
        saved = await rig.one(s.HwCalibSave(profile="bench"))
        assert saved.type == "hw.profile_saved", saved
        assert saved.saved == ["shoulder: encoder invert, calibrated"]
        assert saved_channel(3)["encoder"]["invert"] is True
        assert saved_channel(3)["calibrated"]["steps"] == ["direction"]

        again = await rig.one(s.HwCalibDirection(joint="shoulder"))
        assert again.ok, again
        assert_bounded(rig)
    finally:
        await close_rig(rig)


async def test_a_reversed_joint_encoder_is_found_by_hand_and_fixed() -> None:
    rig = await miswired(2)
    try:
        # Wiring: motors off, the user turns the joint by hand.
        async def turn() -> None:
            await asyncio.sleep(0.2)
            for _ in range(10):
                rig.fake.turn(2, DEG(1) * GEAR)
                await asyncio.sleep(0.03)

        hand = asyncio.create_task(turn())
        wiring = await rig.one(s.HwCalibWiring(joint="shoulder", seconds=3))
        await hand
        assert wiring.findings == {"motor": True, "joint": True, "opposite": True}, wiring
        assert wiring.proposed.encoder2_invert is True
        assert rig.pushed_of(s.HwCalibProgress)[0].data == {"motor": False, "joint": False}

        await confirm(rig)
        direction = await rig.one(s.HwCalibDirection(joint="shoulder"))
        assert direction.findings["joint_encoder"] == "reversed", direction
        await rig.one(s.HwCalibSave(profile="bench"))
        assert saved_channel(2)["encoder2"]["invert"] is True
        assert saved_channel(2)["calibrated"]["steps"] == ["wiring", "direction"]

        assert (await rig.one(s.HwCalibDirection(joint="shoulder"))).ok
        assert_bounded(rig)
    finally:
        await close_rig(rig)


async def test_a_reversed_open_loop_stepper_is_found_with_the_users_eye() -> None:
    rig = await miswired(0)
    try:
        await confirm(rig)
        asked = await rig.one(s.HwCalibDirection(joint="shoulder"))
        assert not asked.ok and "observed" in asked.message, asked
        told = await rig.one(s.HwCalibDirection(joint="shoulder", observed="reversed"))
        assert told.proposed.direction is None and told.proposed.regenerate_sketch is True
        assert "sketch" in told.message
        await rig.one(s.HwCalibSave(profile="bench"))
        assert saved_channel(0)["motor"]["invert"] is True

        fixed = await rig.one(s.HwCalibDirection(joint="shoulder"))
        assert fixed.ok, fixed
        assert_bounded(rig)
    finally:
        await close_rig(rig)


async def test_the_gear_ratio_is_measured_and_saved() -> None:
    rig = await miswired(1)  # a 5.2:1 belt configured as 5:1
    try:
        await confirm(rig)
        gear = await rig.one(s.HwCalibGear(joint="shoulder"))
        assert gear.type == "hw.calib.result", gear
        assert gear.findings["configured"] == GEAR
        assert gear.findings["measured"] == pytest.approx(5.2, abs=0.02)
        assert gear.proposed.gear_ratio == pytest.approx(5.2, abs=0.02)
        assert len(rig.sent("SET_POSITION")) == 4
        assert_bounded(rig)

        saved = await rig.one(s.HwCalibSave(profile="bench"))
        assert saved.saved == ["shoulder: gear ratio, calibrated"]
        doc = yaml.safe_load(store.profile_path("bench").read_text())
        assert doc["mapping"]["shoulder"]["gear_ratio"] == pytest.approx(5.2, abs=0.02)
        assert rig.hw.mapping["shoulder"].gear_ratio == pytest.approx(5.2, abs=0.02)
        assert rig.pushed_of(s.HwMapping)
    finally:
        await close_rig(rig)


async def test_the_protractor_ratio_and_its_bound() -> None:
    rig = await miswired(1)
    try:
        await confirm(rig)
        too_far = await rig.one(s.HwCalibProtractor(joint="shoulder", move=DEG(16)))
        assert too_far.code == "BAD_MESSAGE"
        moved = await rig.one(s.HwCalibProtractor(joint="shoulder", move=DEG(10)))
        assert moved.ok, moved
        read = await rig.one(s.HwCalibProtractor(joint="shoulder", measured=DEG(10) / 1.04))
        assert read.proposed.gear_ratio == pytest.approx(5.2, abs=1e-3)
        assert_bounded(rig)
    finally:
        await close_rig(rig)


async def test_travel_ends_only_narrow_the_robot_file() -> None:
    rig = await miswired(1)
    try:
        rig.fake.turn(1, DEG(100) * GEAR)  # by hand, motors off
        await rig.settle(0.15)
        upper = await rig.one(s.HwCalibMarkEnd(joint="shoulder", end="upper"))
        assert upper.proposed.upper == pytest.approx(DEG(98), abs=DEG(0.5)), upper
        rig.fake.turn(1, -DEG(260) * GEAR)  # past the robot file's -150°
        await rig.settle(0.15)
        lower = await rig.one(s.HwCalibMarkEnd(joint="shoulder", end="lower"))
        assert lower.proposed is None and "already inside" in lower.message
        saved = await rig.one(s.HwCalibSave(profile="bench"))
        assert saved.type == "hw.profile_saved", saved
        doc = yaml.safe_load(store.profile_path("bench").read_text())
        assert doc["mapping"]["shoulder"]["limits"]["upper"] == pytest.approx(DEG(98), abs=0.01)
        assert "lower" not in doc["mapping"]["shoulder"]["limits"]
    finally:
        await close_rig(rig)


async def test_autotune_keeps_the_best_gains_and_asks_before_10x() -> None:
    profile = profile_text(
        [
            "      - {ch: 0, motor: {type: stepper_closed_loop}, encoder: {type: quadrature},"
            " pid: {kp: 8.0, ki: 0.5, kd: 0.05}}\n"
        ],
        f"  shoulder: {{device: bench, channel: 0, gear_ratio: {GEAR}}}\n",
    )
    rig = await make_rig(
        channels=2,
        fake={"plant": True, "phase7": True},
        profile=profile,
        mapping={"shoulder": (0, GEAR, 1, 0.0)},
    )
    try:
        await confirm(rig)
        run = await rig.one(s.HwCalibAutotune(joint="shoulder", overshoot=50, max_runs=6))
        assert run.type == "hw.calib.result", run
        kps = [g.gains["kp"] for g in rig.sent("SET_GAINS") if "kp" in g.gains]
        assert kps and max(kps) <= 80.0 + 1e-9  # never over 10× the start without confirm
        progress = rig.pushed_of(s.HwCalibProgress)
        assert progress and {"overshoot", "gains", "iae"} <= set(progress[0].data)
        if run.findings["stopped"] == "confirm":
            assert run.findings["needs_confirm"]["kp"] > 80
        assert run.proposed is not None and run.proposed.gains["kp"] >= 8.0

        kept = await rig.one(s.HwCalibAutotune(joint="shoulder", action="keep"))
        assert kept.ok and kept.proposed.gains == run.proposed.gains
        saved = await rig.one(s.HwCalibSave(profile="tuned"))
        assert saved.saved == ["shoulder: gains, calibrated"], saved
        doc = yaml.safe_load(store.profile_path("tuned").read_text())
        assert doc["devices"][0]["channels"][0]["gains"]["kp"] == run.proposed.gains["kp"]
        assert_bounded(rig)
    finally:
        await close_rig(rig)


async def test_save_needs_a_profile_name_without_one_in_use() -> None:
    rig = await make_rig(mapping={"shoulder": (0, GEAR, 1, 0.0)})
    try:
        await rig.one(s.HwCalibDirection(joint="shoulder", observed="as_model"))
        refused = await rig.one(s.HwCalibSave())
        assert refused.code == "BAD_MESSAGE" and "profile" in refused.message
        saved = await rig.one(s.HwCalibSave(profile="fresh"))
        assert saved.type == "hw.profile_saved" and saved.profile == "fresh", saved
        doc = yaml.safe_load(store.profile_path("fresh").read_text())
        assert doc["schema"] == "hardware-profile/0.2"
        assert doc["mapping"]["shoulder"]["gear_ratio"] == GEAR
        assert rig.hw.profile is not None and rig.hw.profile.name == "fresh"
    finally:
        await close_rig(rig)


def test_the_bench_limits_are_15_degrees_and_25_percent() -> None:
    from robotic_simulator.session import calibration, patterns

    assert patterns.BENCH_MAX_ANGLE == pytest.approx(math.radians(15))
    assert patterns.BENCH_MAX_LENGTH == 0.015
    assert patterns.BENCH_MAX_SPEED == 0.25
    assert calibration.TEST_DUTY <= 0.25
