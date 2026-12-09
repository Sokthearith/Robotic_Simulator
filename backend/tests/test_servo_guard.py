"""Until the RC servo warning dialog lands (SAFETY.md rule 12, the Phase 7 motor lab
and calibration follow-up), hw.enable refuses RC servo and encoder-only joints."""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace

import pytest

from robotic_simulator.hardware.profiles.loader import load_profile_text
from robotic_simulator.session.hardware import SessionHardware
from robotic_simulator.session.robot_session import SessionError

TEXT = (Path(__file__).resolve().parents[2] / "profiles" / "two_link_arm_fake.yaml").read_text()


def guard(motor: str) -> None:
    text = TEXT.replace("schema: hardware-profile/0.1", "schema: hardware-profile/0.2")
    text = text.replace(
        "motor:   {type: stepper_closed_loop, steps_per_rev: 200, microsteps: 16}\n"
        "        encoder: {type: as5047_spi",
        f"motor:   {{type: {motor}}}\n        encoder: {{type: as5047_spi",
    )
    hw = SessionHardware.__new__(SessionHardware)
    hw.profile = load_profile_text(text)
    channels = [
        SimpleNamespace(device="fake_arm", channel=0, joint="shoulder"),
        SimpleNamespace(device="fake_arm", channel=1, joint="elbow"),
    ]
    hw._refuse_servo_and_encoder_only(SimpleNamespace(channels=channels))


@pytest.mark.parametrize("motor", ["rc_servo", "none"])
def test_servo_and_encoder_only_joints_are_refused(motor: str) -> None:
    with pytest.raises(SessionError) as info:
        guard(motor)
    assert info.value.details == ["elbow"]
    assert "can't be enabled yet" in str(info.value)


def test_motor_driven_joints_pass() -> None:
    guard("stepper_closed_loop")
