"""RC servo and encoder-only joints in the hardware session (P7-T20, ADR-0026,
SAFETY.md rule 12), against FakeDevice.

- Before every Enable motors, a robot with RC servo joints is refused with
  ``CONFIRM_NEEDED`` naming each servo and its park angle (``details.servos``),
  and nothing is sent; the same list in ``confirm_servos`` enables it. A stale
  list (another angle, a missing servo) is refused again. Servos count as homed.
- An encoder-only joint (motor ``none``) is mapped, configured and streamed,
  never enabled or moved; ``hw.motion`` lists it in ``measured_only``.
- The profile loader names the leader when a profile maps a mimic joint.
"""

from __future__ import annotations

from pathlib import Path

import pytest
from p7_rig import DEG, close_rig, make_rig

from robotic_simulator.api import schemas as s
from robotic_simulator.hardware.profiles import HardwareProfileError
from robotic_simulator.hardware.profiles.loader import load_profile_text
from robotic_simulator.model.catalog import RobotCatalog

ROOT = Path(__file__).resolve().parents[2]
MAPPING = {"shoulder": (0, 5.0, 1, 0.0), "elbow": (1, 2.0, 1, 0.1)}


async def test_a_servo_needs_its_park_angle_confirmed_before_every_enable() -> None:
    rig = await make_rig(fake={"servo": [1]}, mapping=MAPPING, hardware_mode=True)
    try:
        rig.fake.channels[1].homed = False  # servos count as homed
        start = len(rig.fake.received)
        refused = await rig.one(s.HwEnable())
        assert refused.code == "CONFIRM_NEEDED", refused
        park = -0.1  # the device parks at actuator 0: joint = 0 / 2 - 0.1
        assert refused.details == {"servos": {"elbow": pytest.approx(park)}}
        assert "elbow" in refused.message and "park angle (-6°)" in refused.message
        assert refused.hint == "Check that nothing is in the way, then confirm"
        assert rig.sent("CONFIGURE_JOINT", start) == rig.sent("ENABLE", start) == []

        for stale in ({"elbow": 0.3}, {}, {"elbow": park, "shoulder": 0.0}):
            again = await rig.one(s.HwEnable(confirm_servos=stale))
            assert again.code == "CONFIRM_NEEDED", stale
        assert rig.sent("ENABLE", start) == []

        ok = await rig.one(s.HwEnable(confirm_servos={"elbow": park}))
        assert ok.type == "hw.motion" and ok.enabled, ok
        assert ok.measured_only is None
        assert {e.ch for e in rig.sent("ENABLE", start)} == {0, 1}
        await rig.settle(0.1)
        q = rig.hw.session.source.read().q_cmd
        assert q[1] == pytest.approx(park)  # it starts where the servo jumped

        await rig.one(s.HwDisable())
        assert (await rig.one(s.HwEnable())).code == "CONFIRM_NEEDED"  # every enable
    finally:
        await close_rig(rig)


async def test_the_servo_park_comes_from_the_profile() -> None:
    profile = (
        "schema: hardware-profile/0.2\nrobot: two_link_arm\ndevices:\n  - name: bench\n"
        "    transport: {type: fake}\n    channels:\n"
        "      - {ch: 0, motor: {type: stepper_closed_loop}, encoder: {type: quadrature}}\n"
        "      - ch: 1\n        motor: {type: rc_servo}\n        encoder: {type: commanded}\n"
        "        servo: {min_us: 500, max_us: 2500, range: 180deg, park: 20deg}\n"
        "mapping:\n  shoulder: {device: bench, channel: 0, gear_ratio: 5}\n"
        "  elbow: {device: bench, channel: 1, gear_ratio: 1}\n"
    )
    mapping = {"shoulder": (0, 5.0, 1, 0.0), "elbow": (1, 1.0, 1, 0.0)}
    rig = await make_rig(fake={"servo": [1]}, profile=profile, mapping=mapping, hardware_mode=True)
    try:
        refused = await rig.one(s.HwEnable())
        assert refused.details == {"servos": {"elbow": pytest.approx(DEG(20))}}
        start = len(rig.fake.received)
        ok = await rig.one(s.HwEnable(confirm_servos={"elbow": DEG(20)}))
        assert ok.enabled, ok
        (configure,) = [c for c in rig.sent("CONFIGURE_JOINT", start) if c.ch == 1]
        assert configure.motor["park"] == pytest.approx(DEG(20))
        assert configure.motor["min_us"] == 500 and configure.motor["max_us"] == 2500
    finally:
        await close_rig(rig)


async def test_an_encoder_only_joint_is_measured_never_moved() -> None:
    rig = await make_rig(fake={"encoder_only": [1]}, mapping=MAPPING, hardware_mode=True)
    try:
        start = len(rig.fake.received)
        ok = await rig.one(s.HwEnable())
        assert ok.type == "hw.motion" and ok.enabled, ok
        assert ok.measured_only == ["elbow"]
        assert [e.ch for e in rig.sent("ENABLE", start)] == [0]
        assert {c.ch for c in rig.sent("CONFIGURE_JOINT", start)} == {0, 1}

        refused = await rig.one(s.HwJog(joint="elbow", delta=DEG(4)))
        assert refused.code == "HW_NOT_READY" and "encoder only" in refused.message

        moved = await rig.ask(s.HwJog(joint="shoulder", delta=DEG(2)))
        assert not any(isinstance(r, s.ErrorMessage) for r in moved), moved
        await rig.settle(0.1)
        assert {p.ch for p in rig.sent("SET_POSITION", start)} == {0}

        # Turned by hand, it streams its position.
        before = rig.hw.session.source.read().q[1]
        rig.fake.turn(1, 0.2)
        await rig.settle(0.15)
        after = rig.hw.session.source.read()
        assert after.q[1] - before == pytest.approx(0.1, abs=1e-3)  # gear 2
        assert after.q_cmd[1] == pytest.approx(after.q[1])
    finally:
        await close_rig(rig)


def test_a_profile_that_maps_a_mimic_joint_names_its_leader() -> None:
    model = RobotCatalog(ROOT / "robots").load("cylindrical")
    text = (
        "schema: hardware-profile/0.1\nrobot: cylindrical\ndevices:\n  - name: bench\n"
        "    transport: {type: fake}\n    channels:\n"
        "      - {ch: 0, motor: {type: stepper_closed_loop}, encoder: {type: quadrature}}\n"
        "mapping:\n  finger_2_joint: {device: bench, channel: 0}\n"
    )
    with pytest.raises(HardwareProfileError, match="follows 'finger_1_joint'"):
        load_profile_text(text, "p.yaml", model)


def test_narrowed_limits_load_and_wider_ones_are_refused() -> None:
    model = RobotCatalog(ROOT / "robots").load("two_link_arm")
    base = (
        "schema: hardware-profile/0.2\nrobot: two_link_arm\ndevices:\n  - name: bench\n"
        "    transport: {type: fake}\n    channels:\n"
        "      - ch: 0\n        motor: {type: stepper_closed_loop}\n"
        "        encoder: {type: quadrature}\n        encoder2: {type: as5600, cpr: 4096}\n"
        "mapping:\n  shoulder: {device: bench, channel: 0, limits: {upper: %s}}\n"
    )
    profile = load_profile_text(base % '"100deg"', "p.yaml", model)
    assert profile.limits["shoulder"] == (None, pytest.approx(DEG(100)))
    cfg = profile.devices[0].channel(0)
    assert cfg is not None and cfg.encoder2 == {"type": "as5600", "cpr": 4096}
    with pytest.raises(HardwareProfileError, match="only narrow"):
        load_profile_text(base % '"170deg"', "p.yaml", model)
