"""Hardware setup v2 (Phase 7, area E): driver models, architectures × motor
kinds, and the supply, logic-level, servo and joint-encoder checks.

Done when (docs/PLAN-phase-7.md, E): every (architecture, motor kind) pair is
either allowed or blocked with a reason (the table test); a bad supply voltage
and a 5 V-logic driver without a level shifter are errors; every Phase 6
profile reads as before and gives the same CONFIGURE_JOINT. The wiring
diagram: ``test_wiring.py``; the sketches: ``test_sketch_v2.py``.

``profile_for(model)`` (used by those two files too) makes a valid
``hardware-profile/0.2`` with one channel on that driver model.
"""

from __future__ import annotations

import copy
import json
from pathlib import Path
from typing import Any

import pytest
from fastapi.testclient import TestClient

from robotic_simulator.api.app import create_app
from robotic_simulator.hardware.catalog import (
    CATALOG_DIR,
    CatalogError,
    DriverModel,
    PinProblem,
    check_profile,
    load_catalog,
)
from robotic_simulator.hardware.profiles import load_profile_text
from robotic_simulator.hardware.profiles.schema import ProfileFile

REPO = Path(__file__).resolve().parents[2]
DATA = Path(__file__).resolve().parent / "data" / "sketch"
BENCH = json.loads((DATA / "owner_bench.json").read_text("utf-8"))
CATALOG = load_catalog()
MODELS = [m.id for m in CATALOG.models]
SUPPORTED = [m.id for m in CATALOG.models if m.firmware is not None]


# --------------------------------------------------------------------------
# A valid profile for any model
# --------------------------------------------------------------------------
def _middle(model: DriverModel) -> float | None:
    supply = model.motor_supply
    if supply is None or supply.max is None:
        return None
    low = supply.min if supply.min is not None else supply.max / 2
    return round((low + supply.max) / 2, 1)


def profile_for(model_id: str, **channel: Any) -> dict[str, Any]:
    """One device (an ESP32 DevKit) with one channel (0, the shoulder) on ``model_id``.

    Every pin is mapped, the supply is mid-range and a level shifter is
    fitted when the model needs one; ``channel`` overrides channel fields.
    """
    model = CATALOG.model(model_id)
    assert model is not None, model_id
    firmware = model.firmware or "planned"
    pins: dict[str, int] = {}
    entry: dict[str, Any] = {"ch": 0, "driver_model": model_id}
    board: dict[str, Any] = {"id": "esp32_devkit", "link": "usb"}
    if firmware == "odrive_can":
        entry |= {"motor": {"type": "odrive_can", "node_id": 1}, "encoder": {"type": "odrive"}}
        board["can"] = {
            "backend": "twai",
            "bitrate": 250000,
            "transceiver": "SN65HVD230",
            "pins": {"tx": 21, "rx": 22},
        }
    elif firmware == "step_dir":
        entry |= {
            "motor": {"type": "stepper_closed_loop", "steps_per_rev": 200, "microsteps": 16},
            "encoder": {"type": "quadrature", "cpr": 4000},
        }
        pins = {"step": 26, "dir": 27, "en": 25, "enc_a": 32, "enc_b": 33}
    elif firmware == "pwm_hbridge":
        entry |= {"motor": {"type": "dc"}, "encoder": {"type": "quadrature", "cpr": 1320}}
        roles = {s.role for s in model.signals}
        pins = {"in1": 25, "in2": 26} if "in1" in roles else {"pwm": 25, "dir": 26}
        pins |= {"enc_a": 32, "enc_b": 33}
    elif firmware == "rc_servo":
        limits = model.servo
        entry |= {
            "motor": {"type": "rc_servo"},
            "encoder": {"type": "commanded"},
            "servo": {
                "min_us": limits.min_us if limits else 1000,
                "max_us": limits.max_us if limits else 2000,
                "range": f"{limits.range_deg:g}deg" if limits else "90deg",
                "park": "0deg",
            },
        }
        pins = {"signal": 13}
    elif firmware == "encoder_only":
        entry |= {"motor": {"type": "none"}, "encoder": {"type": "quadrature", "cpr": 4000}}
        pins = {"enc_a": 32, "enc_b": 33}
    else:  # planned: its own signals
        entry |= {"motor": {"type": "none"}, "encoder": {"type": "quadrature", "cpr": 4000}}
        pins = dict(zip([s.role for s in model.signals], [25, 26, 27, 14], strict=False))
        pins |= {"enc_a": 32, "enc_b": 33}
    supply = _middle(model)
    if supply is not None:
        entry["supply_v"] = supply
    logic = model.logic
    if logic is not None and logic.input_high_min is not None and logic.input_high_min > 3:
        entry["level_shifter"] = True
    entry |= channel
    board["channels"] = [{"ch": 0, "pins": pins}]
    return {
        "schema": "hardware-profile/0.2",
        "robot": "two_link_arm",
        "devices": [
            {
                "name": "arm",
                "transport": {"type": "serial", "port": "/dev/ttyUSB0"},
                "channels": [entry],
                "board": board,
            }
        ],
        "mapping": {"shoulder": {"device": "arm", "channel": 0}, "elbow": None},
    }


def pins_of(profile: dict[str, Any]) -> dict[str, int]:
    found: dict[str, int] = profile["devices"][0]["board"]["channels"][0]["pins"]
    return found


def channel_of(profile: dict[str, Any]) -> dict[str, Any]:
    found: dict[str, Any] = profile["devices"][0]["channels"][0]
    return found


def problems(profile: dict[str, Any]) -> list[PinProblem]:
    return check_profile(ProfileFile.model_validate(profile))


def errors(profile: dict[str, Any]) -> list[PinProblem]:
    return [p for p in problems(profile) if p.level == "error"]


def the_error(profile: dict[str, Any]) -> PinProblem:
    found = errors(profile)
    assert len(found) == 1, found
    return found[0]


# --------------------------------------------------------------------------
# The table: every (architecture, motor kind) pair
# --------------------------------------------------------------------------
ALLOWED = {
    ("can", "bldc"),
    ("mcu_driver", "stepper"),
    ("mcu_driver", "dc"),
    ("mcu_driver", "bldc"),  # SimpleFOC Mini: planned
    ("direct", "rc_servo"),
}


@pytest.mark.parametrize("arch", [a.id for a in CATALOG.architectures])
@pytest.mark.parametrize("kind", [k.id for k in CATALOG.motor_kinds])
def test_every_pair_is_allowed_or_blocked_with_a_reason(arch: str, kind: str) -> None:
    reason = CATALOG.pair_reason(arch, kind)
    if (arch, kind) in ALLOWED:
        assert reason is None
        assert any(m.architecture == arch and m.motor_kind == kind for m in CATALOG.models)
    else:
        assert isinstance(reason, str) and len(reason) > 20, (arch, kind, reason)
        assert not any(m.architecture == arch and m.motor_kind == kind for m in CATALOG.models)


@pytest.mark.parametrize(
    ("arch", "kind", "words"),
    [
        ("direct", "dc", "can't be wired straight to the board's pins"),
        ("direct", "stepper", "Use a driver"),
        ("can", "rc_servo", "driver built in: choose Direct"),
        ("mcu_driver", "rc_servo", "driver built in"),
        ("encoder_only", "bldc", "no motor"),
        ("can", "stepper", "no CAN motor driver for Stepper motors yet"),
    ],
)
def test_a_blocked_pair_says_why(arch: str, kind: str, words: str) -> None:
    assert words in (CATALOG.pair_reason(arch, kind) or "")


def test_the_json_carries_the_table_for_the_frontend() -> None:
    data = CATALOG.to_json()
    pairs = {(p["architecture"], p["motor_kind"]): p["reason"] for p in data["pairs"]}
    assert len(pairs) == len(CATALOG.architectures) * len(CATALOG.motor_kinds)
    assert {k for k, v in pairs.items() if v is None} == ALLOWED
    json.dumps(data)


# --------------------------------------------------------------------------
# The models' data
# --------------------------------------------------------------------------
def test_the_catalog_has_v74s_driver_models_and_the_generic_ones() -> None:
    assert set(MODELS) >= {
        "odrive",
        "a4988",
        "drv8825",
        "tmc2209",
        "tb6612fng",
        "drv8871",
        "md10c",
        "l298n",
        "bts7960",
        "simplefoc_mini",
        "servo_sg90",
        "servo_mg996r",
        "servo_generic",
        "step_dir_generic",
        "hbridge_generic",
        "encoder_only",
    }
    foc = CATALOG.model("simplefoc_mini")
    assert foc is not None and foc.firmware is None and foc.planned


def test_every_firmware_driver_has_one_default_model() -> None:
    for driver in CATALOG.drivers:
        model = CATALOG.default_model(driver.id)
        assert model is not None and model.firmware == driver.id
    assert [m.id for m in CATALOG.models if m.default] == [
        "odrive",
        "step_dir_generic",
        "hbridge_generic",
        "servo_generic",
        "encoder_only",
    ]


@pytest.mark.parametrize("model_id", MODELS)
def test_every_number_has_a_source(model_id: str) -> None:
    """Only datasheet numbers: a model that gives a voltage or a pulse says where from."""
    model = CATALOG.model(model_id)
    assert model is not None
    numbers = [
        v
        for part in (model.logic, model.motor_supply)
        if part is not None
        for v in (part.min, part.max, getattr(part, "input_high_min", None))
        if v is not None
    ]
    if numbers or model.servo is not None:
        assert model.source and model.verified, model_id
    else:
        assert model.verified is False or model.source, model_id
    if model.motor_supply is not None and None in (model.motor_supply.min, model.motor_supply.max):
        assert model.motor_supply.note or model.motor_supply.max is not None, model_id


def test_the_json_has_what_the_driver_card_shows() -> None:
    models = {m["id"]: m for m in CATALOG.to_json()["models"]}
    bts = models["bts7960"]
    assert bts["logic"]["input_high_min"] == 3.5 and bts["motor_supply"]["max"] == 27
    assert [s["driver_pin"] for s in bts["signals"]] == ["RPWM", "LPWM"]
    assert bts["source"].startswith("https://") and bts["verified"]
    # A generic model shows its firmware driver's pins.
    assert [s["role"] for s in models["step_dir_generic"]["signals"]] == ["step", "dir", "en"]
    assert set(models["odrive"]["motor_feedback"]) == {"abz", "spi", "hall"}


def _copy_catalog(tmp_path: Path) -> Path:
    for path in CATALOG_DIR.glob("*.yaml"):
        (tmp_path / path.name).write_text(path.read_text("utf-8"), "utf-8")
    return tmp_path


A4988 = "    firmware: step_dir\n    logic: {pin: VDD"
SG90 = "motor_kind: rc_servo\n    firmware: rc_servo\n    logic: null\n    motor_supply: {pin: V+"


@pytest.mark.parametrize(
    ("old", "new", "message"),
    [
        (A4988, A4988.replace("step_dir", "stepdir"), "stepdir"),
        ("    planned: >-\n", "    plannd: >-\n", "plannd"),
        (SG90, SG90.replace("motor_kind: rc_servo", "motor_kind: dc"), "can't be wired straight"),
        (A4988, A4988.replace("\n", "\n    default: true\n", 1), "two default models"),
    ],
)
def test_a_broken_models_file_says_what_is_wrong(
    tmp_path: Path, old: str, new: str, message: str
) -> None:
    folder = _copy_catalog(tmp_path)
    path = folder / "models.yaml"
    text = path.read_text("utf-8")
    assert old in text
    path.write_text(text.replace(old, new, 1), "utf-8")
    with pytest.raises(CatalogError, match=message):
        load_catalog(folder)


# --------------------------------------------------------------------------
# The checks
# --------------------------------------------------------------------------
@pytest.mark.parametrize("model_id", SUPPORTED)
def test_every_supported_model_checks_clean(model_id: str) -> None:
    found = [p for p in problems(profile_for(model_id)) if p.level != "info"]
    assert found == [], found


def test_a_planned_model_is_one_error_that_blocks_saving() -> None:
    problem = the_error(profile_for("simplefoc_mini"))
    assert problem.path == "devices[0].channels[0].driver_model"
    assert "planned only" in problem.message and "ODrive" in problem.message


@pytest.mark.parametrize(
    ("model_id", "volts", "words"),
    [
        ("a4988", 48, "48 V is above the Pololu A4988 carrier's VMOT maximum of 35 V"),
        ("a4988", 5, "5 V is below the Pololu A4988 carrier's VMOT minimum of 8 V"),
        ("tb6612fng", 24, "maximum of 13.5 V"),
        ("servo_sg90", 7.4, "maximum of 6 V"),
        ("l298n", 50, "maximum of 46 V"),
    ],
)
def test_a_supply_outside_the_drivers_range_is_an_error(
    model_id: str, volts: float, words: str
) -> None:
    problem = the_error(profile_for(model_id, supply_v=volts))
    assert problem.path == "devices[0].channels[0].supply_v"
    assert words in problem.message


def test_no_supply_for_a_named_model_is_a_warning_and_for_a_generic_one_nothing() -> None:
    profile = profile_for("drv8825")
    del channel_of(profile)["supply_v"]
    (warning,) = problems(profile)
    assert warning.level == "warning" and "8.2 to 45 V" in warning.message
    assert problems(profile_for("step_dir_generic")) == []


def test_a_5v_logic_driver_on_a_3v3_board_needs_a_level_shifter() -> None:
    profile = profile_for("bts7960", level_shifter=False)
    problem = the_error(profile)
    assert problem.path == "devices[0].channels[0].level_shifter"
    assert "needs at least 3.5 V for a logic high" in problem.message
    assert "gives 3.3 V" in problem.message and "level shifter" in problem.message
    del channel_of(profile)["level_shifter"]
    assert the_error(profile).path.endswith("level_shifter")
    assert errors(profile_for("bts7960")) == []  # fitted
    assert errors(profile_for("l298n")) == []  # 2.3 V: a 3.3 V output is high enough


def test_on_a_5v_board_no_level_shifter_is_needed() -> None:
    profile = profile_for("bts7960", level_shifter=False)
    profile["devices"][0]["board"]["id"] = "arduino_mega2560"
    pins_of(profile).update({"in1": 5, "in2": 6, "enc_a": 2, "enc_b": 3})
    assert errors(profile) == []


@pytest.mark.parametrize(
    ("servo", "path", "words"),
    [
        ({"min_us": 400, "max_us": 2400, "range": "180deg", "park": 0}, "min_us", "outside"),
        ({"min_us": 500, "max_us": 2600, "range": "180deg", "park": 0}, "max_us", "500 to 2400"),
        ({"min_us": 500, "max_us": 2400, "range": "400deg", "park": 0}, "range", "1° to 360°"),
    ],
)
def test_a_servo_pulse_or_travel_outside_its_range_is_an_error(
    servo: dict[str, Any], path: str, words: str
) -> None:
    problem = the_error(profile_for("servo_sg90", servo=servo))
    assert problem.path == f"devices[0].channels[0].servo.{path}"
    assert words in problem.message


def test_a_servo_needs_its_block_and_cant_follow_a_joint_encoder() -> None:
    profile = profile_for("servo_generic")
    del channel_of(profile)["servo"]
    assert "pulse range, travel and park angle" in the_error(profile).message
    profile = profile_for("servo_mg996r", encoder2={"type": "as5600"}, pid_source="joint")
    problem = the_error(profile)
    assert problem.path.endswith("pid_source") and "closes its loop inside" in problem.message


@pytest.mark.parametrize(
    ("pin", "level", "words"),
    [
        (34, "error", "input-only, so it can't drive an output"),
        (6, "error", "used by the flash chip"),
        (1, "error", "USB serial port's TX"),
        (12, "warning", "strapping pin"),
    ],
)
def test_the_servo_signal_pin_goes_through_the_pin_checks(pin: int, level: str, words: str) -> None:
    profile = profile_for("servo_sg90")
    pins_of(profile)["signal"] = pin
    (problem,) = problems(profile)
    assert problem.level == level and words in problem.message and problem.pin == pin


def test_a_dual_pwm_bridge_needs_both_pins() -> None:
    profile = profile_for("tb6612fng")
    del pins_of(profile)["in2"]
    problem = the_error(profile)
    assert problem.path == "devices[0].board.channels[0].pins.in2"
    assert "AIN2 (PWM reverse): choose a pin" in problem.message


@pytest.mark.parametrize(
    ("change", "words"),
    [
        ({"driver_model": "tmc2208"}, "did you mean 'tmc2209'"),
        ({"driver_model": "servo_sg90"}, "as motor type 'rc_servo', not 'stepper_closed_loop'"),
        ({"motor_feedback": "hall"}, "doesn't read a motor encoder itself"),
        ({"encoder2": {"type": "odrive"}}, "joint encoder is 'quadrature', 'as5047_spi' or"),
    ],
)
def test_a_wrong_02_field_is_an_error_in_plain_words(change: dict[str, Any], words: str) -> None:
    assert words in the_error(profile_for("tmc2209", **change)).message


def test_an_odrive_takes_its_motor_feedback_kinds_and_follows_its_own_encoder() -> None:
    assert errors(profile_for("odrive", motor_feedback="hall")) == []
    assert "reads abz, spi or hall, not 'resolver'" in (
        the_error(profile_for("odrive", motor_feedback="resolver")).message
    )
    profile = profile_for("odrive", encoder2={"type": "as5047_spi"}, pid_source="joint")
    pins_of(profile)["joint_cs"] = 5
    problem = the_error(profile)
    assert problem.path.endswith("pid_source") and "follows its own encoder only" in problem.message


def test_a_joint_encoder_has_its_own_pins_and_shares_the_spi_bus() -> None:
    # An AS5047 joint encoder next to an MCP2515 on the same SPI bus: no clash.
    profile = profile_for("odrive", encoder2={"type": "as5047_spi"})
    profile["devices"][0]["board"]["can"] = BENCH["devices"][0]["board"]["can"]
    pins_of(profile)["joint_cs"] = 4
    assert errors(profile) == []
    del pins_of(profile)["joint_cs"]
    problem = the_error(profile)
    assert problem.path.endswith("pins.joint_cs")
    assert "joint encoder encoder CS: choose a pin" in problem.message
    # A quadrature joint encoder: its pins are joint_enc_a and joint_enc_b.
    profile = profile_for("a4988", encoder2={"type": "quadrature", "cpr": 4096})
    pins_of(profile)["joint_enc_a"] = 26
    found = errors(profile)
    assert [p.path.rsplit(".", 1)[1] for p in found] == ["joint_enc_a", "joint_enc_b"]
    assert "already used by Channel 0 (shoulder) STEP" in found[0].message


def test_an_encoder_only_joint_takes_an_absolute_encoder() -> None:
    profile = profile_for("encoder_only")
    channel_of(profile)["encoder"] = {"type": "as5600"}
    pins_of(profile).clear()
    assert problems(profile) == []
    channel_of(profile)["encoder"] = {"type": "odrive"}
    assert "goes with encoder 'quadrature', 'as5047_spi' or 'as5600'" in (
        the_error(profile).message
    )


# --------------------------------------------------------------------------
# Phase 6 profiles read as before
# --------------------------------------------------------------------------
PHASE6 = sorted((REPO / "profiles").glob("*.yaml"))


def test_the_owners_bench_still_has_two_warnings_and_no_note() -> None:
    found = problems(copy.deepcopy(BENCH))
    assert [p.level for p in found] == ["warning", "warning"]


@pytest.mark.parametrize("path", PHASE6, ids=lambda p: p.name)
def test_every_phase6_profile_maps_to_a_default_model_and_sends_the_same(path: Path) -> None:
    text = path.read_text("utf-8")
    old = load_profile_text(text, str(path))
    parsed = ProfileFile.model_validate(_yaml(text))
    for device in parsed.devices:
        for entry in device.channels:
            model = CATALOG.channel_model(entry)
            assert model is not None and model.default, (path.name, entry.motor.type)
    if parsed.devices[0].board is not None:
        assert [p for p in check_profile(parsed) if p.level == "error"] == []
    # Naming each channel's default model in a 0.2 file changes nothing sent to the device.
    data = _yaml(text)
    data["schema"] = "hardware-profile/0.2"
    for device in data["devices"]:
        for entry in device["channels"]:
            found = CATALOG.driver_for(entry["motor"]["type"])
            assert found is not None
            model = CATALOG.default_model(found[0].id)
            assert model is not None
            entry["driver_model"] = model.id
    new = load_profile_text(json.dumps(data), str(path))
    assert new.devices == old.devices and new.mapping == old.mapping


def _yaml(text: str) -> dict[str, Any]:
    import yaml

    data: dict[str, Any] = yaml.safe_load(text)
    return data


# --------------------------------------------------------------------------
# The route
# --------------------------------------------------------------------------
@pytest.fixture
def client() -> TestClient:
    return TestClient(create_app(web_dir=None))


def test_the_catalog_route_carries_the_models_and_the_table(client: TestClient) -> None:
    data = client.get("/api/editor/hardware/catalog").json()
    assert {m["id"] for m in data["models"]} == set(MODELS)
    assert len(data["pairs"]) == 16 and {a["id"] for a in data["architectures"]} == {
        "can",
        "mcu_driver",
        "direct",
        "encoder_only",
    }


def test_a_planned_model_isnt_saved(client: TestClient, tmp_path: Path, monkeypatch: Any) -> None:
    monkeypatch.setenv("ROBOTIC_SIMULATOR_HOME", str(tmp_path))
    reply = client.put("/api/editor/profiles/foc", json={"profile": profile_for("simplefoc_mini")})
    assert reply.status_code == 422
    assert any("planned only" in p["message"] for p in reply.json()["problems"])
    assert not (tmp_path / "profiles" / "foc.yaml").exists()
    reply = client.put("/api/editor/profiles/servo", json={"profile": profile_for("servo_sg90")})
    assert reply.status_code == 201, reply.json()
