"""Sketches for every supported driver model (Phase 7, area E; ``hardware/sketch.py``).

Each supported model's sketch (``profile_for(model)`` in
``test_hw_catalog_v2.py``) equals its golden file
``data/sketch/<model>.ino``; so do a joint encoder and absolute motor
encoders. They use the simple Arduino API's Phase 7 names (``Servo``,
``PwmHBridge::inIn(...).frequency(...)``, ``As5047``, ``As5600``,
``.jointEncoder(...)``, ``robot.addEncoder``). The owner's bench sketch
stays byte-identical (``test_sketch.py`` and below). A planned model has no
sketch.

Regenerate the golden files after a deliberate change with::

    PYTHONPATH=backend/src:backend/tests .venv/bin/python backend/tests/test_sketch_v2.py
"""

from __future__ import annotations

import copy
from pathlib import Path
from typing import Any

import pytest
from test_hw_catalog_v2 import BENCH, SUPPORTED, channel_of, pins_of, profile_for

from robotic_simulator.hardware.profiles.schema import ProfileFile
from robotic_simulator.hardware.sketch import Sketch, SketchError, generate_sketch

DATA = Path(__file__).resolve().parent / "data" / "sketch"


def sketch_of(profile: dict[str, Any]) -> Sketch:
    return generate_sketch(ProfileFile.model_validate(profile))


def _extra() -> dict[str, dict[str, Any]]:
    joint = profile_for("tmc2209", encoder2={"type": "as5600"}, pid_source="joint")
    spi = profile_for("md10c")
    channel_of(spi)["encoder"] = {"type": "as5047_spi", "cpr": 16384}
    pins = pins_of(spi)
    del pins["enc_a"], pins["enc_b"]
    pins["cs"] = 4
    odrive = profile_for("odrive", encoder2={"type": "quadrature", "cpr": 4096})
    pins_of(odrive).update({"joint_enc_a": 32, "joint_enc_b": 33})
    return {"tmc2209_joint_as5600": joint, "md10c_as5047": spi, "odrive_joint_quadrature": odrive}


CASES: dict[str, dict[str, Any]] = {m: profile_for(m) for m in SUPPORTED} | _extra()


@pytest.mark.parametrize("name", sorted(CASES))
def test_each_supported_model_gives_its_golden_sketch(name: str) -> None:
    made = sketch_of(copy.deepcopy(CASES[name]))
    assert made.filename == "two_link_arm_arm.ino"
    assert made.text == (DATA / f"{name}.ino").read_text("utf-8"), (
        "run: PYTHONPATH=backend/src:backend/tests .venv/bin/python backend/tests/test_sketch_v2.py"
    )


def test_the_owners_bench_sketch_is_byte_identical() -> None:
    made = sketch_of(copy.deepcopy(BENCH))
    assert made.text == (DATA / "owner_bench.ino").read_text("utf-8")


@pytest.mark.parametrize(
    ("model_id", "words"),
    [
        ("tb6612fng", 'robot.addJoint("shoulder", PwmHBridge::inIn(25, 26).frequency(20000),'),
        ("bts7960", "RPWM -> GPIO 25, LPWM -> GPIO 26 (PWM 20 kHz) (through the level shifter)"),
        ("md10c", 'robot.addJoint("shoulder", PwmHBridge(25, 26), Quadrature(32, 33, 1320));'),
        ("servo_sg90", 'robot.addJoint("shoulder", Servo(13, 500, 2400, 180));'),
        ("servo_generic", "Servo(13, 1000, 2000, 90)"),
        ("encoder_only", 'robot.addEncoder("shoulder", Quadrature(32, 33, 4000));'),
        ("a4988", "Pololu A4988 carrier: STEP -> GPIO 26, DIR -> GPIO 27, EN -> GPIO 25"),
    ],
)
def test_the_sketch_uses_the_simple_apis_names(model_id: str, words: str) -> None:
    assert words in sketch_of(profile_for(model_id)).text


def test_a_joint_encoder_goes_on_the_driver() -> None:
    text = sketch_of(CASES["tmc2209_joint_as5600"]).text
    assert "StepDir(26, 27, 25).jointEncoder(As5600()), Quadrature(32, 33, 4000));" in text
    assert "pidFollows" not in text  # pid_source travels in CONFIGURE_JOINT
    assert ".currentLimit(SHOULDER_CURRENT_LIMIT_A).jointEncoder(Quadrature(32, 33, 4096))" in (
        sketch_of(CASES["odrive_joint_quadrature"]).text
    )


def test_a_planned_model_has_no_sketch() -> None:
    with pytest.raises(SketchError, match="planned only"):
        sketch_of(profile_for("simplefoc_mini"))


def test_a_servo_without_its_block_or_signal_pin_has_no_sketch() -> None:
    profile = profile_for("servo_sg90")
    del pins_of(profile)["signal"]
    with pytest.raises(SketchError, match="servo signal pin is missing"):
        sketch_of(profile)


def _write_goldens() -> None:  # pragma: no cover - a maintenance helper
    for name, profile in CASES.items():
        (DATA / f"{name}.ino").write_text(sketch_of(copy.deepcopy(profile)).text, "utf-8")
        print(f"wrote {name}.ino")


if __name__ == "__main__":  # pragma: no cover
    _write_goldens()
