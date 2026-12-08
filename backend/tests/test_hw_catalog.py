"""The hardware catalog, the pin checks and the hardware setup's routes (P6-T9).

Phase 6 plan, Step 5 acceptance: the owner's bench (FireBeetle 2
ESP32-E, MCP2515 CS 5, SPI 18/19/23, 250 kbit/s, 8 MHz; ODrive node 2; gear
100) gives a profile that ``use_profile`` loads; pin 6 on an ESP32 → "used by
the flash chip"; CS on an input-only pin → refused. The sketch itself:
``test_sketch.py``.
"""

from __future__ import annotations

import copy
import json
from pathlib import Path
from typing import Any

import pytest
import yaml
from fastapi.testclient import TestClient

from robotic_simulator.api.app import create_app
from robotic_simulator.hardware.catalog import (
    CATALOG_DIR,
    CatalogError,
    PinProblem,
    check_profile,
    load_catalog,
)
from robotic_simulator.hardware.manager import DeviceManager
from robotic_simulator.hardware.profiles import check_against_model, load_profile
from robotic_simulator.hardware.profiles.schema import ProfileFile
from robotic_simulator.model import RobotCatalog
from robotic_simulator.session.hardware import SessionHardware
from robotic_simulator.session.robot_session import RobotSession

DATA = Path(__file__).resolve().parent / "data" / "sketch"
BENCH = json.loads((DATA / "owner_bench.json").read_text("utf-8"))


def bench() -> dict[str, Any]:
    """The owner's bench profile, as the hardware setup sends it (a fresh copy)."""
    return copy.deepcopy(BENCH)


def board_of(profile: dict[str, Any]) -> dict[str, Any]:
    block: dict[str, Any] = profile["devices"][0]["board"]
    return block


def problems(profile: dict[str, Any]) -> list[PinProblem]:
    return check_profile(ProfileFile.model_validate(profile))


def errors(profile: dict[str, Any]) -> list[PinProblem]:
    return [p for p in problems(profile) if p.level == "error"]


def the_error(profile: dict[str, Any]) -> PinProblem:
    found = errors(profile)
    assert len(found) == 1, found
    return found[0]


def stepper_profile(board: str = "esp32_devkit", **pins: int) -> dict[str, Any]:
    """One closed-loop stepper (STEP 26, DIR 27, EN 25, encoder 32/33), no CAN."""
    return {
        "schema": "hardware-profile/0.1",
        "robot": "two_link_arm",
        "devices": [
            {
                "name": "arm",
                "transport": {"type": "serial", "port": "/dev/ttyUSB0"},
                "channels": [
                    {
                        "ch": 0,
                        "motor": {"type": "stepper_closed_loop", "steps_per_rev": 200},
                        "encoder": {"type": "quadrature", "cpr": 4000},
                    }
                ],
                "board": {
                    "id": board,
                    "channels": [
                        {
                            "ch": 0,
                            "pins": {"step": 26, "dir": 27, "en": 25, "enc_a": 32, "enc_b": 33}
                            | pins,
                        }
                    ],
                },
            }
        ],
        "mapping": {"shoulder": {"device": "arm", "channel": 0, "gear_ratio": 5}},
    }


# --------------------------------------------------------------------------
# The catalog's data
# --------------------------------------------------------------------------
def test_the_catalog_has_the_v6_boards_the_bench_board_and_the_phase4_boards() -> None:
    ids = [b.id for b in load_catalog().boards]
    assert ids == [
        "esp32_devkit",
        "firebeetle2_esp32e",
        "esp32_s3_devkitc",
        "esp32_c3_devkitm",
        "arduino_mega2560",
        "rp2040_pico",
        "stm32_nucleo_f446re",
    ]


def test_the_esp32_rules_are_v6s() -> None:
    """legacy/v6 hw-catalog.js: the ESP32's GPIOs, input-only, reserved and strapping pins."""
    esp32 = load_catalog().board("esp32_devkit")
    assert esp32 is not None
    assert esp32.gpios == frozenset([*range(20), 21, 22, 23, 25, 26, 27, *range(32, 40)])
    assert esp32.input_only == frozenset(range(34, 40))
    assert {p: esp32.reserved[p] for p in (6, 11)} == {
        6: "used by the flash chip",
        11: "used by the flash chip",
    }
    assert set(esp32.reserved) == {1, 3, *range(6, 12)}
    assert set(esp32.strapping) >= {0, 2, 12, 15}
    assert dict(esp32.defaults["spi"]) == {"sck": 18, "miso": 19, "mosi": 23}
    s3 = load_catalog().board("esp32_s3_devkitc")
    c3 = load_catalog().board("esp32_c3_devkitm")
    assert s3 is not None and c3 is not None
    assert s3.gpios == frozenset([*range(22), *range(26, 49)])
    assert set(s3.reserved) == set(range(26, 33))
    assert c3.gpios == frozenset(range(22)) and set(c3.reserved) == set(range(12, 18))


def test_the_firebeetle_is_an_esp32_with_its_own_page() -> None:
    catalog = load_catalog()
    fire, esp32 = catalog.board("firebeetle2_esp32e"), catalog.board("esp32_devkit")
    assert fire is not None and esp32 is not None
    assert (fire.gpios, fire.reserved, fire.strapping) == (
        esp32.gpios,
        esp32.reserved,
        esp32.strapping,
    )
    assert fire.title.startswith("FireBeetle 2 ESP32-E")
    assert fire.doc == "docs/boards/esp32-can-odrive.md" and fire.simple_api == "tested"


def test_the_drivers_report_the_simple_apis_types() -> None:
    """docs/ARDUINO_API.md, "The motor and encoder type each driver reports"."""
    catalog = load_catalog()
    pairs = {(d.id, v.motor, v.encoder) for d in catalog.drivers for v in d.variants}
    assert pairs >= {
        ("odrive_can", "odrive_can", "odrive"),
        ("step_dir", "stepper_open_loop", "step_count"),
        ("step_dir", "stepper_closed_loop", "quadrature"),
        ("pwm_hbridge", "dc", "quadrature"),
    }  # Phase 7 adds AS5047/AS5600, rc_servo and encoder-only: test_hw_catalog_v2.py
    can = {c.id: c for c in catalog.can_backends}
    assert set(can) == {"twai", "mcp2515"}
    assert {p.role: p.fixed for p in can["mcp2515"].pins if p.fixed} == {
        "sck": 18,
        "miso": 19,
        "mosi": 23,
    }
    assert can["mcp2515"].crystals_hz == (8_000_000, 16_000_000, 20_000_000)
    assert catalog.bitrates == (125_000, 250_000, 500_000, 1_000_000)


def test_the_catalog_json_has_the_shape_the_frontend_types() -> None:
    """``HardwareCatalogJson`` in frontend/src/api/messages.ts (extra fields are fine)."""
    data = load_catalog().to_json()
    json.dumps(data)  # plain JSON
    for board in data["boards"]:
        assert isinstance(board["id"], str) and isinstance(board["title"], str)
        for pin in board["pins"]:
            assert isinstance(pin["pin"], int) and isinstance(pin["name"], str)
            assert isinstance(pin["roles"], list)
    for kind in ("drivers", "encoders"):
        for item in data[kind]:
            assert isinstance(item["id"], str) and isinstance(item["title"], str)
            assert all(isinstance(p, str) for p in item["pins"])
    esp32 = next(b for b in data["boards"] if b["id"] == "esp32_devkit")
    pins = {p["pin"]: p for p in esp32["pins"]}
    assert pins[6]["reserved"] == "used by the flash chip" and "reserved" in pins[6]["roles"]
    assert "input_only" in pins[34]["roles"] and "strapping" in pins[0]["roles"]
    assert "spi_sck" in pins[18]["roles"]
    mega = next(b for b in data["boards"] if b["id"] == "arduino_mega2560")
    assert mega["sketch"] is False and mega["pins"][22]["name"] == "pin 22"


def _copy_catalog(tmp_path: Path) -> Path:
    for path in CATALOG_DIR.glob("*.yaml"):
        (tmp_path / path.name).write_text(path.read_text("utf-8"), "utf-8")
    return tmp_path


@pytest.mark.parametrize(
    ("file", "old", "new", "message"),
    [
        ("boards.yaml", "extends: esp32_devkit", "extends: esp32_wroom", "esp32_wroom"),
        ("boards.yaml", "links: [usb, wifi]", "links: [usb, ble]", "unknown link 'ble'"),
        ("boards.yaml", "input_only: [34-39]", "input_only: [39-34]", "39-34"),
        ("boards.yaml", "family: esp32\n", "family: esp8266\n", "family"),
        ("drivers.yaml", "encoder: odrive}", "encoder: hall}", "unknown encoder 'hall'"),
        ("can.yaml", "backend: twai}", "backend: lin}", "unknown CAN back end 'lin'"),
        ("encoders.yaml", "id: step_count", "id: odrive", "listed twice"),
    ],
)
def test_a_broken_catalog_file_says_what_is_wrong(
    tmp_path: Path, file: str, old: str, new: str, message: str
) -> None:
    folder = _copy_catalog(tmp_path)
    text = (folder / file).read_text("utf-8")
    assert old in text
    (folder / file).write_text(text.replace(old, new, 1), "utf-8")
    with pytest.raises(CatalogError, match=message):
        load_catalog(folder)


# --------------------------------------------------------------------------
# The owner's bench
# --------------------------------------------------------------------------
def test_the_owners_bench_has_no_errors_and_two_plain_warnings() -> None:
    found = problems(bench())
    assert [p.level for p in found] == ["warning", "warning"]
    miso, cs = found
    assert miso.path == "devices[0].board.can.backend"
    assert "5 V" in miso.message and "divider" in miso.message
    assert (cs.path, cs.pin) == ("devices[0].board.can.pins.cs", 5)
    assert "strapping pin" in cs.message


def test_the_spi_pins_may_be_left_out_they_are_the_simple_apis() -> None:
    profile = bench()
    board_of(profile)["can"]["pins"] = {"cs": 5}
    assert errors(profile) == []


# --------------------------------------------------------------------------
# Pins
# --------------------------------------------------------------------------
def test_pin_6_on_an_esp32_is_used_by_the_flash_chip() -> None:
    profile = bench()
    board_of(profile)["can"]["pins"]["cs"] = 6
    problem = the_error(profile)
    assert (problem.path, problem.pin) == ("devices[0].board.can.pins.cs", 6)
    assert problem.message == "MCP2515 CS: GPIO 6 is used by the flash chip: pick another pin"


def test_cs_on_an_input_only_pin_is_an_error() -> None:
    profile = bench()
    board_of(profile)["can"]["pins"]["cs"] = 34
    problem = the_error(profile)
    assert problem.pin == 34
    assert "GPIO 34 is input-only, so it can't drive an output" in problem.message


def test_an_input_on_an_input_only_pin_is_fine() -> None:
    assert errors(stepper_profile(enc_a=34, enc_b=35)) == []


def test_a_pin_used_twice_names_both_uses() -> None:
    profile = bench()
    board_of(profile)["can"]["pins"]["cs"] = 18
    problem = the_error(profile)
    assert problem.message == "SPI SCK: GPIO 18 is already used by MCP2515 CS"
    assert problem.path == "devices[0].board.can.pins.sck"
    clash = the_error(stepper_profile(enc_b=26))
    assert clash.message == "Channel 0 (shoulder) encoder B: GPIO 26 is already used by" + (
        " Channel 0 (shoulder) STEP"
    )


@pytest.mark.parametrize(
    ("pin", "words"),
    [
        (24, "GPIO 24 doesn't exist on the ESP32 DevKit"),
        (1, "GPIO 1 is the USB serial port's TX"),
        (40, "doesn't exist"),
    ],
)
def test_a_pin_the_board_cant_give_is_an_error(pin: int, words: str) -> None:
    problem = the_error(stepper_profile(step=pin))
    assert words in problem.message and problem.pin == pin


@pytest.mark.parametrize("pin", [0, 2, 12, 15])
def test_a_strapping_pin_is_a_warning(pin: int) -> None:
    found = problems(stepper_profile(en=pin))
    assert [p.level for p in found] == ["warning"]
    assert f"GPIO {pin} is a" in found[0].message and "strapping pin" in found[0].message


def test_the_spi_pins_are_the_simple_apis() -> None:
    profile = bench()
    board_of(profile)["can"]["pins"]["sck"] = 14
    problem = the_error(profile)
    assert "the simple Arduino API wires it to GPIO 18, not GPIO 14" in problem.message


def test_an_encoder_on_the_mega_needs_an_interrupt_pin() -> None:
    profile = stepper_profile("arduino_mega2560", step=22, dir=23, en=24, enc_a=2, enc_b=30)
    profile["devices"][0]["board"]["link"] = "usb"
    problem = the_error(profile)
    assert problem.message == (
        "Channel 0 (shoulder) encoder B: pin 30 isn't an interrupt pin; encoders on the"
        " Arduino Mega 2560 need one of 2, 3, 18, 19, 20 or 21"
    )


def test_pins_on_the_stm32_arent_checked_and_it_says_so() -> None:
    found = problems(stepper_profile("stm32_nucleo_f446re", step=200))
    assert [p.level for p in found] == ["info"]
    assert "aren't checked yet" in found[0].message


# --------------------------------------------------------------------------
# Channels: drivers, encoders, settings
# --------------------------------------------------------------------------
def test_a_missing_pin_and_an_unknown_one_are_errors() -> None:
    profile = stepper_profile()
    pins = profile["devices"][0]["board"]["channels"][0]["pins"]
    del pins["step"]
    pins["stp"] = 4
    found = errors(profile)
    assert [p.path for p in found] == [
        "devices[0].board.channels[0].pins.stp",
        "devices[0].board.channels[0].pins.step",
    ]
    assert "'stp' isn't a pin of a Stepper" in found[0].message
    assert "did you mean 'step'?" in found[0].message
    assert found[1].message == "Channel 0 (shoulder) STEP: choose a pin (step)"


def test_a_channel_without_pins_in_the_board_block_is_told_which_it_needs() -> None:
    profile = stepper_profile()
    profile["devices"][0]["board"]["channels"] = []
    found = errors(profile)
    assert [p.path.rsplit(".", 1)[0] for p in found] == ["devices[0].board.channels"] * 4
    assert [p.message.split(": ")[0] for p in found] == [
        "Channel 0 (shoulder) STEP",
        "Channel 0 (shoulder) DIR",
        "Channel 0 (shoulder) encoder A",
        "Channel 0 (shoulder) encoder B",
    ]


def test_a_motor_with_the_wrong_encoder_is_an_error() -> None:
    profile = stepper_profile()
    profile["devices"][0]["channels"][0]["encoder"] = {"type": "odrive"}
    problem = the_error(profile)
    assert "goes with encoder 'quadrature', 'as5047_spi' or 'as5600', not 'odrive'" in (
        problem.message
    )


def test_a_motor_type_the_catalog_doesnt_know_is_a_warning() -> None:
    profile = stepper_profile()
    profile["devices"][0]["channels"][0]["motor"] = {"type": "servo"}
    found = problems(profile)
    assert [p.level for p in found] == ["warning"]
    assert "no driver in the hardware catalog has motor type 'servo'" in found[0].message


def test_a_setting_out_of_range_is_an_error() -> None:
    profile = stepper_profile()
    profile["devices"][0]["channels"][0]["encoder"]["cpr"] = 0
    assert "must be a whole number from 1" in the_error(profile).message
    profile = bench()
    del profile["devices"][0]["channels"][0]["motor"]["node_id"]
    problem = the_error(profile)
    assert problem.path == "devices[0].channels[0].motor.node_id"
    assert problem.message == "channel 0 (shoulder) needs its CAN node id: motor.node_id (0 to 63)"


def test_two_odrives_on_one_node_id_is_an_error() -> None:
    profile = bench()
    device = profile["devices"][0]
    device["channels"].append(copy.deepcopy(device["channels"][0]) | {"ch": 1})
    profile["mapping"]["elbow"] = {"device": "bench", "channel": 1}
    problem = the_error(profile)
    assert problem.message == (
        "CAN node id 2 is used by channel 0 (shoulder) and channel 1 (elbow):"
        " every ODrive axis needs its own"
    )


# --------------------------------------------------------------------------
# The board, the link and the CAN bus
# --------------------------------------------------------------------------
def test_an_unknown_board_gets_a_suggestion() -> None:
    profile = bench()
    board_of(profile)["id"] = "firebeetle_esp32e"
    problem = the_error(profile)
    assert "isn't in the hardware catalog (did you mean 'firebeetle2_esp32e'?)" in (problem.message)


def test_a_link_the_board_doesnt_offer_is_an_error() -> None:
    profile = stepper_profile("rp2040_pico", step=2, dir=3, en=4, enc_a=6, enc_b=7)
    profile["devices"][0]["board"]["link"] = "wifi"
    assert "can't use the link 'wifi' (it offers: usb)" in the_error(profile).message


def test_an_odrive_without_a_can_bus_is_an_error() -> None:
    profile = bench()
    del board_of(profile)["can"]
    problem = the_error(profile)
    assert problem.path == "devices[0].board"
    assert "channel 0 (shoulder) drives an ODrive over CAN, but the board has no CAN bus" in (
        problem.message
    )


def test_a_can_back_end_the_board_cant_run_is_an_error() -> None:
    profile = bench()
    board_of(profile)["id"] = "esp32_s3_devkitc"
    problem = the_error(profile)
    assert "can't run the CAN back end 'mcp2515' (it offers: twai)" in problem.message


@pytest.mark.parametrize(
    ("change", "words"),
    [
        ({"bitrate": 300000}, "CAN bit rate 300000 isn't one the board can run"),
        ({"crystal_hz": None}, "the module's crystal is missing"),
        ({"crystal_hz": 12000000}, "crystal_hz 12000000 isn't an MCP2515 crystal"),
    ],
)
def test_a_wrong_can_setting_is_an_error(change: dict[str, Any], words: str) -> None:
    profile = bench()
    board_of(profile)["can"] |= change
    assert words in the_error(profile).message


def test_twai_with_a_5v_transceiver_and_a_crystal_warns_twice() -> None:
    profile = bench()
    board_of(profile)["can"] = {
        "backend": "twai",
        "bitrate": 250000,
        "crystal_hz": 8000000,
        "transceiver": "TJA1050",
        "pins": {"tx": 5, "rx": 4},
    }
    found = problems(profile)
    assert [p.level for p in found] == ["warning", "warning", "warning"]
    assert "TWAI) + a transceiver ignores it" in found[0].message
    assert "RX output is 5 V" in found[1].message
    assert "strapping" in found[2].message  # GPIO 5, CAN TX


def test_a_can_bus_nobody_uses_is_a_note() -> None:
    profile = stepper_profile()
    profile["devices"][0]["board"]["can"] = {
        "backend": "twai",
        "bitrate": 500000,
        "pins": {"tx": 21, "rx": 22},
    }
    found = problems(profile)
    assert [p.level for p in found] == ["info"]
    assert "no channel is an ODrive" in found[0].message


def test_a_device_without_a_board_block_isnt_checked() -> None:
    profile = bench()
    del profile["devices"][0]["board"]
    assert problems(profile) == []


# --------------------------------------------------------------------------
# The routes
# --------------------------------------------------------------------------
@pytest.fixture
def home(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    monkeypatch.setenv("ROBOTIC_SIMULATOR_HOME", str(tmp_path))
    return tmp_path


@pytest.fixture
def client(home: Path) -> TestClient:
    return TestClient(create_app(web_dir=None))


def test_get_catalog(client: TestClient) -> None:
    reply = client.get("/api/editor/hardware/catalog")
    assert reply.status_code == 200
    assert reply.json() == json.loads(json.dumps(load_catalog().to_json()))


def test_post_check_returns_every_problem(client: TestClient) -> None:
    reply = client.post("/api/editor/hardware/check", json={"profile": bench()})
    assert reply.status_code == 200
    assert [p["level"] for p in reply.json()["problems"]] == ["warning", "warning"]
    profile = bench()
    board_of(profile)["can"]["pins"]["cs"] = 6
    [problem] = [
        p
        for p in client.post("/api/editor/hardware/check", json={"profile": profile}).json()[
            "problems"
        ]
        if p["level"] == "error"
    ]
    assert problem == {
        "level": "error",
        "path": "devices[0].board.can.pins.cs",
        "pin": 6,
        "message": "MCP2515 CS: GPIO 6 is used by the flash chip: pick another pin",
    }


def test_post_check_reports_the_profiles_own_problems(client: TestClient) -> None:
    profile = bench()
    profile["devices"][0]["transport"]["baud"] = -1
    reply = client.post("/api/editor/hardware/check", json={"profile": profile})
    assert reply.json()["problems"] == [
        {
            "level": "error",
            "path": "devices[0].transport.baud",
            "pin": None,
            "message": "device 'bench': transport.baud: input should be greater than 0, got -1",
        }
    ]
    profile = bench()
    profile["robot"] = "no_such_robot"
    found = client.post("/api/editor/hardware/check", json={"profile": profile}).json()["problems"]
    assert found[0] == {
        "level": "error",
        "path": "robot",
        "pin": None,
        "message": "there is no robot named 'no_such_robot' to use it with",
    }
    profile = bench()
    profile["mapping"]["wrist"] = profile["mapping"].pop("shoulder")
    found = client.post("/api/editor/hardware/check", json={"profile": profile}).json()["problems"]
    assert any("has no moving joint 'wrist'" in p["message"] for p in found), found


def test_a_request_without_a_profile_is_refused(client: TestClient) -> None:
    for url in ("/api/editor/hardware/check", "/api/editor/hardware/sketch"):
        reply = client.post(url, json={"robot": {}})
        assert reply.status_code == 400 and "'profile'" in reply.json()["detail"]


async def test_the_owners_bench_saves_as_a_profile_use_profile_loads(
    client: TestClient, home: Path
) -> None:
    reply = client.put("/api/editor/profiles/owner_bench", json={"profile": bench()})
    assert reply.status_code == 201, reply.text
    body = reply.json()
    path = home / "profiles" / "owner_bench.yaml"
    assert body["name"] == "owner_bench" and Path(body["file"]) == path
    assert [p["level"] for p in body["problems"]] == ["warning", "warning"]
    saved = yaml.safe_load(path.read_text("utf-8"))
    assert saved == bench()
    assert path.read_text("utf-8").startswith("# Made in the hardware setup")

    model = RobotCatalog().load("two_link_arm")
    profile = load_profile(path, model)
    assert check_against_model(profile, model) == []
    [device] = profile.devices
    assert device.channels[0].motor == {"type": "odrive_can", "node_id": 2}
    [shoulder] = profile.mapping
    assert (shoulder.joint, shoulder.mapping.gear_ratio) == ("shoulder", 100)

    manager = DeviceManager(status_period=None)
    session = RobotSession(RobotCatalog())
    hardware = SessionHardware(manager, session, lambda _m: None)
    try:
        hardware.use_profile(profile)
        assert hardware.profile is not None and hardware.profile.robot == "two_link_arm"
    finally:
        await hardware.close()
        await manager.shutdown()

    again = client.put("/api/editor/profiles/owner_bench", json={"profile": bench()})
    assert again.status_code == 200
    assert sorted(p.name for p in (home / "profiles").iterdir()) == ["owner_bench.yaml"]


def test_a_profile_with_a_pin_error_isnt_saved(client: TestClient, home: Path) -> None:
    profile = bench()
    board_of(profile)["can"]["pins"]["cs"] = 34
    reply = client.put("/api/editor/profiles/bench", json={"profile": profile})
    assert reply.status_code == 422
    assert "isn't saved" in reply.json()["detail"]
    assert any("input-only" in p["message"] for p in reply.json()["problems"])
    assert not (home / "profiles" / "bench.yaml").exists()


@pytest.mark.parametrize("name", ["Bench", "my bench", "a.b", "con", "x" * 65])
def test_a_bad_profile_name_is_refused(client: TestClient, home: Path, name: str) -> None:
    reply = client.put(f"/api/editor/profiles/{name}", json={"profile": bench()})
    assert reply.status_code == 422
    assert "profile name" in reply.json()["detail"] or "reserved" in reply.json()["detail"]
    assert not (home / "profiles").exists()
