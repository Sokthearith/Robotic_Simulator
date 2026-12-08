"""The wiring diagram as data (Phase 7, area E; ``hardware/wiring.py``).

Done when (docs/PLAN-phase-7.md, E): the wiring diagram never powers a motor
from the board (tested for every driver model); an unmapped required pin is a
``missing`` wire.
"""

from __future__ import annotations

import copy
import json
from pathlib import Path
from typing import Any

import pytest
from fastapi.testclient import TestClient
from test_hw_catalog_v2 import BENCH, CATALOG, MODELS, channel_of, pins_of, profile_for

from robotic_simulator.api.app import create_app
from robotic_simulator.hardware.profiles.schema import ProfileFile
from robotic_simulator.hardware.wiring import Wiring, WiringError, wiring


def wiring_of(profile: dict[str, Any], device: str = "arm", channel: int = 0) -> Wiring:
    return wiring(ProfileFile.model_validate(profile), device, channel)


def kinds(w: Wiring) -> dict[str, str]:
    return {n.id: n.kind for n in w.nodes}


@pytest.mark.parametrize("model_id", MODELS)
def test_motor_power_always_comes_from_a_supply_never_the_board(model_id: str) -> None:
    w = wiring_of(profile_for(model_id))
    by_id = kinds(w)
    power = [x for x in w.wires if x.kind == "motor_power"]
    model = CATALOG.model(model_id)
    assert model is not None
    if model.motor_kind is None:
        assert power == [] and "motor" not in by_id
        return
    assert len(power) == 1
    for x in power:
        assert by_id[x.source.split(":", 1)[0]] == "supply"
        assert by_id[x.target.split(":", 1)[0]] in ("driver", "motor")
    # Nothing from the board carries motor current.
    assert all(
        x.kind not in ("motor_power", "phase") for x in w.wires if x.source.startswith("mcu:")
    )


@pytest.mark.parametrize("model_id", MODELS)
def test_every_wire_joins_two_pins_of_listed_nodes_and_nothing_is_missing(model_id: str) -> None:
    w = wiring_of(profile_for(model_id))
    pins = {n.id: n.pins for n in w.nodes}
    assert len(pins) == len(w.nodes)  # ids are unique
    for x in w.wires:
        for end in (x.source, x.target):
            node, pin = end.split(":", 1)
            assert pin in pins[node], (end, pins[node])
    assert [x for x in w.wires if x.missing] == []
    assert any(n.kind == "mcu" for n in w.nodes) and w.notes


def test_an_unmapped_required_pin_is_a_missing_wire() -> None:
    profile = profile_for("a4988")
    del pins_of(profile)["step"]
    del pins_of(profile)["en"]  # optional: left out, not missing
    w = wiring_of(profile)
    (missing,) = [x for x in w.wires if x.missing]
    assert missing.source == "mcu:not mapped · STEP" and missing.target == "driver:STEP"
    assert missing.kind == "pwm"
    assert not any("EN" in x.target for x in w.wires)


def test_the_can_chain_has_a_transceiver_a_terminated_bus_and_the_drive() -> None:
    w = wiring_of(profile_for("odrive", motor_feedback="hall"))
    assert [n.kind for n in w.nodes][:4] == ["mcu", "transceiver", "bus", "driver"]
    assert w.node("transceiver").label == "SN65HVD230"
    assert "120 Ω" in (w.node("bus").note or "")
    assert w.node("driver").note == "CAN node 1"
    assert w.node("motor_encoder").note == "Hall sensors"
    can = [x for x in w.wires if x.kind == "can"]
    assert ("mcu:GPIO 21 · CAN TX", "transceiver:TX") in [(x.source, x.target) for x in can]
    assert {x.kind for x in w.wires if x.target.startswith("motor:")} == {"phase"}
    assert w.architecture == "can"


def test_the_owners_bench_draws_an_mcp2515_on_5v_with_its_divider_note() -> None:
    w = wiring_of(copy.deepcopy(BENCH), "bench")
    assert w.node("transceiver").label == "MCP2515 module"
    assert ("mcu:5V", "transceiver:VCC") in [(x.source, x.target) for x in w.wires]
    assert any("divider on SO (MISO)" in n for n in w.notes)
    assert [x for x in w.wires if x.missing] == []


def test_a_can_drive_without_a_can_bus_is_drawn_with_missing_wires() -> None:
    profile = profile_for("odrive")
    del profile["devices"][0]["board"]["can"]
    missing = [x.source for x in wiring_of(profile).wires if x.missing]
    assert missing == ["mcu:not mapped · CAN TX", "mcu:not mapped · CAN RX"]


def test_a_5v_logic_driver_goes_through_a_level_shifter_or_says_it_needs_one() -> None:
    w = wiring_of(profile_for("bts7960"))
    assert kinds(w)["shifter"] == "shifter"
    assert ("mcu:GPIO 25 · RPWM (PWM forward)", "shifter:A1") in [
        (x.source, x.target) for x in w.wires
    ]
    assert ("shifter:B1", "driver:RPWM") in [(x.source, x.target) for x in w.wires]
    # Its logic is powered at 5 V, from a logic supply: never the board's 3.3 V.
    logic = [x for x in w.wires if x.target == "driver:VCC"]
    assert [x.source for x in logic] == ["logic_supply:+5V"]
    w = wiring_of(profile_for("bts7960", level_shifter=False))
    assert "shifter" not in kinds(w)
    assert any("needs at least 3.5 V for a logic high" in n for n in w.notes)


def test_a_driver_with_3v3_logic_takes_it_from_the_board_and_lists_its_tie_offs() -> None:
    w = wiring_of(profile_for("a4988"))
    assert ("mcu:3V3", "driver:VDD") in [(x.source, x.target) for x in w.wires]
    assert any(n.startswith("RST and SLP:") for n in w.notes)
    assert [x.label for x in w.wires if x.kind == "motor_power"] == ["21.5 V"]


def test_a_servo_has_its_own_supply_and_a_common_ground() -> None:
    w = wiring_of(profile_for("servo_sg90"))
    assert w.node("motor").note == "500 to 2400 µs"
    assert w.node("supply").label == "Servo supply"
    assert ("mcu:GND", "motor:GND (common)") in [(x.source, x.target) for x in w.wires]
    assert ("mcu:GPIO 13 · Signal (50 Hz pulse)", "motor:Signal (orange)") in [
        (x.source, x.target) for x in w.wires
    ]


def test_encoders_hang_off_the_board_motor_and_joint() -> None:
    profile = profile_for("tmc2209", encoder2={"type": "as5600"}, pid_source="joint")
    w = wiring_of(profile)
    assert w.node("motor_encoder").row == 1 and w.node("joint_encoder").row == 1
    feedback = [(x.source, x.target) for x in w.wires if x.kind == "feedback"]
    assert ("mcu:GPIO 32 · Motor encoder encoder A", "motor_encoder:encoder A") in feedback
    assert ("mcu:GPIO 21 · Joint encoder I2C SDA", "joint_encoder:I2C SDA") in feedback
    assert any("follows the joint encoder" in n for n in w.notes)
    only = profile_for("encoder_only")
    channel_of(only)["encoder"] = {"type": "as5047_spi"}
    pins_of(only).clear()
    w = wiring_of(only)
    assert [n.kind for n in w.nodes] == ["mcu", "encoder"]
    assert [x.source for x in w.wires if x.missing] == ["mcu:not mapped · Motor encoder encoder CS"]


def test_no_device_or_channel_is_an_error() -> None:
    with pytest.raises(WiringError, match="no device 'base'"):
        wiring_of(profile_for("a4988"), "base")
    with pytest.raises(WiringError, match="has no channel 3"):
        wiring_of(profile_for("a4988"), "arm", 3)


def test_a_device_without_a_board_block_still_draws_with_missing_pins() -> None:
    profile = profile_for("drv8871")
    del profile["devices"][0]["board"]
    w = wiring_of(profile)
    assert w.node("mcu").label == "Board (none picked)"
    assert {x.target for x in w.wires if x.missing} == {
        "driver:IN1",
        "driver:IN2",
        "motor_encoder:encoder A",
        "motor_encoder:encoder B",
    }


# --------------------------------------------------------------------------
# The route
# --------------------------------------------------------------------------
@pytest.fixture
def client() -> TestClient:
    return TestClient(create_app(web_dir=None))


def test_the_route_answers_the_wiring(client: TestClient) -> None:
    profile = profile_for("tb6612fng")
    reply = client.post(
        "/api/editor/hardware/wiring", json={"profile": profile, "device": "arm", "channel": 0}
    )
    assert reply.status_code == 200
    data = reply.json()
    assert data == json.loads(json.dumps(wiring_of(profile).to_json()))
    assert set(data["wires"][0]) == {"from", "to", "kind", "label", "missing"}
    assert set(data["nodes"][0]) >= {"id", "kind", "label", "pins"}


@pytest.mark.parametrize(
    ("body", "status", "words"),
    [
        ({"device": "arm", "channel": 0}, 400, "needs 'profile'"),
        ({"profile": {}, "channel": 0}, 400, "needs 'device'"),
        ({"profile": {}, "device": "arm", "channel": "0"}, 400, "needs 'channel'"),
        ({"profile": {"schema": "x"}, "device": "arm", "channel": 0}, 422, "doesn't load"),
    ],
)
def test_the_route_refuses_a_bad_request_in_plain_words(
    client: TestClient, body: dict[str, Any], status: int, words: str
) -> None:
    reply = client.post("/api/editor/hardware/wiring", json=body)
    assert reply.status_code == status and words in reply.json()["detail"]


def test_the_route_refuses_a_missing_device(client: TestClient) -> None:
    body = {"profile": profile_for("a4988"), "device": "arm", "channel": 5}
    reply = client.post("/api/editor/hardware/wiring", json=body)
    assert reply.status_code == 422 and "no channel 5" in reply.json()["detail"]


def test_the_bench_fixture_is_unchanged() -> None:
    assert (
        json.loads((Path(__file__).parent / "data" / "sketch" / "owner_bench.json").read_text())
        == BENCH
    )


# The editor's unit tests (frontend/tests/unit/hwsetupV2.test.ts, wiring.test.ts)
# read the catalog and two wirings from these files; they must stay what the
# backend serves. Regenerate with:
#   PYTHONPATH=backend/src:backend/tests .venv/bin/python backend/tests/test_wiring.py
FRONTEND = Path(__file__).parent / "data" / "sketch"


def _frontend_fixtures() -> dict[str, Any]:
    tmc = profile_for("tmc2209", encoder2={"type": "as5600"})
    del pins_of(tmc)["dir"]  # one missing wire
    return {
        "frontend_catalog.json": CATALOG.to_json(),
        "frontend_wiring_tmc2209.json": wiring_of(tmc).to_json(),
        "frontend_wiring_bench.json": wiring_of(copy.deepcopy(BENCH), "bench", 0).to_json(),
    }


@pytest.mark.parametrize("name", sorted(_frontend_fixtures()))
def test_the_frontends_fixtures_are_what_the_backend_serves(name: str) -> None:
    on_disk = json.loads((FRONTEND / name).read_text("utf-8"))
    assert on_disk == json.loads(json.dumps(_frontend_fixtures()[name])), (
        "run: PYTHONPATH=backend/src:backend/tests .venv/bin/python backend/tests/test_wiring.py"
    )


if __name__ == "__main__":  # pragma: no cover - a maintenance helper
    for file, data in _frontend_fixtures().items():
        (FRONTEND / file).write_text(json.dumps(data, indent=1) + "\n", "utf-8")
        print(f"wrote {file}")
