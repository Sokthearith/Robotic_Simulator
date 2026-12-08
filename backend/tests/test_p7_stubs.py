"""Phase 7's shared files (P7-T1): the contract is in place before the handlers.

docs/PLAN-phase-7.md, Step 1 acceptance: every new WebSocket request is
understood and answers ``NOT_AVAILABLE`` naming the task that brings it (not
``BAD_MESSAGE``); every new REST route answers 501 in plain words; a 0.1 robot
file and a 0.1 profile load exactly as before; the model refuses 0.2-only
fields with a plain message until P7-T5; the committed JSON Schemas are up to
date. As each task lands, its requests leave ``PENDING`` (and its own tests
take over).
"""

from __future__ import annotations

import json
from collections.abc import Iterator
from pathlib import Path
from typing import Any

import pytest
from fastapi.testclient import TestClient

from robotic_simulator.api import schemas as s
from robotic_simulator.api.app import create_app
from robotic_simulator.hardware.manager import DeviceManager
from robotic_simulator.hardware.profiles import HardwareProfileError
from robotic_simulator.hardware.profiles.loader import load_profile_text
from robotic_simulator.hardware.profiles.schema import json_schema_text
from robotic_simulator.model import RobotDescriptionError
from robotic_simulator.model.loader import load_robot_text

ROOT = Path(__file__).resolve().parents[2]
SCHEMA_DIR = ROOT / "docs" / "schema"
EXAMPLES = json.loads((Path(__file__).parent / "contract" / "ws_examples.p7.json").read_text())

PROGRAM = {
    "schema": "program/0.1",
    "robot": "two_link_arm",
    "joint_order": ["shoulder", "elbow"],
    "waypoints": [{"q": [0.1, 0.2]}],
}
# Each new request, and the task that brings its handler.
PENDING: list[tuple[dict[str, Any], str]] = [
    ({"type": "motion.plan", "q": [0.1, 0.2]}, "P7-T3"),
    ({"type": "program.check", "program": PROGRAM}, "P7-T3"),
    ({"type": "program.run", "program": PROGRAM}, "P7-T3"),
    ({"type": "program.stop"}, "P7-T3"),
    ({"type": "ik.jog", "dxyz": [0.01, 0, 0]}, "P7-T4"),
    ({"type": "hw.bench.confirm", "on_bench": True, "estop_in_reach": True}, "P7-T25"),
    ({"type": "hw.calib.wiring", "joint": "shoulder"}, "P7-T25"),
    ({"type": "hw.calib.direction", "joint": "shoulder"}, "P7-T25"),
    ({"type": "hw.calib.gear", "joint": "shoulder"}, "P7-T25"),
    ({"type": "hw.calib.protractor", "joint": "shoulder", "move": 0.1}, "P7-T25"),
    ({"type": "hw.calib.zero", "joint": "shoulder"}, "P7-T25"),
    ({"type": "hw.calib.mark_end", "joint": "shoulder", "end": "lower"}, "P7-T25"),
    ({"type": "hw.calib.autotune", "joint": "shoulder"}, "P7-T25"),
    ({"type": "hw.calib.save"}, "P7-T25"),
    (
        {"type": "hw.pattern.start", "joint": "shoulder", "kind": "sine", "amplitude": 0.1}
        | {"period": 2.0},
        "P7-T23",
    ),
    ({"type": "hw.pattern.stop"}, "P7-T23"),
    ({"type": "analysis.encoders", "recording": "r-1", "joint": "shoulder"}, "P7-T23"),
    ({"type": "hw.telemetry_auto", "device": "dev1"}, "P7-T23"),
    ({"type": "hw.gains.read", "joint": "shoulder"}, "P7-T20"),
    ({"type": "hw.gains.save", "joint": "shoulder"}, "P7-T20"),
]


@pytest.fixture
def client() -> Iterator[TestClient]:
    with TestClient(create_app(web_dir=None, hardware=DeviceManager())) as c:
        yield c


def _ask(ws: Any, rid: str, data: dict[str, Any]) -> dict[str, Any]:
    ws.send_text(json.dumps({"v": 1, "id": rid, **data}))
    while True:
        msg = ws.receive_json()
        if msg.get("re") == rid:
            return msg


def test_every_new_request_is_in_the_contract_examples() -> None:
    sent = {request["type"] for request, _ in PENDING}
    examples = {ex["type"] for ex in EXAMPLES["client"]}
    assert sent <= examples
    assert sent | {"hw.enable", "analysis.filter"} == examples


def test_each_stub_answers_not_available_naming_its_task(client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        _ask(ws, "hello", {"type": "session.hello", "client": "test", "version": "0"})
        _ask(ws, "load", {"type": "session.load_robot", "name": "two_link_arm"})
        for i, (request, task) in enumerate(PENDING):
            answer = _ask(ws, f"r{i}", request)
            assert answer["type"] == "error", answer
            assert answer["code"] == "NOT_AVAILABLE", answer
            assert f"'{request['type']}'" in answer["message"] and task in answer["message"]
        # The session carries on as before.
        assert _ask(ws, "fk", {"type": "fk.compute", "q": [0, 0]})["type"] == "fk.result"
        assert _ask(ws, "ports", {"type": "hw.ports.list"})["type"] == "hw.ports"


def test_a_bad_new_request_is_still_a_bad_message(client: TestClient) -> None:
    bad = [
        {"type": "ik.jog", "dxyz": [0.5, 0, 0]},  # > 50 mm
        {"type": "hw.bench.confirm", "on_bench": True, "estop_in_reach": False},
        {"type": "hw.calib.protractor", "joint": "shoulder"},  # neither move nor measured
        {"type": "program.run", "program": {**PROGRAM, "schema": "program/0.2"}},
        {"type": "hw.pattern.start", "joint": "j", "kind": "square", "amplitude": 1, "period": 1},
    ]
    with client.websocket_connect("/ws") as ws:
        for i, request in enumerate(bad):
            assert _ask(ws, f"b{i}", request)["code"] == "BAD_MESSAGE", request


def test_hw_enable_with_confirm_servos_is_understood(client: TestClient) -> None:
    """Accepted (P7-T20 checks it); without a robot it is refused for that reason."""
    with client.websocket_connect("/ws") as ws:
        answer = _ask(ws, "e", {"type": "hw.enable", "confirm_servos": {"gripper": 0.5}})
        assert answer["type"] == "error" and answer["code"] not in ("BAD_MESSAGE", "NOT_AVAILABLE")


def test_the_bench_check_refuses_until_confirmed() -> None:
    """The contract P7-T23's patterns use before P7-T25 brings the confirmation."""
    from robotic_simulator.session.calibration import SessionCalibration
    from robotic_simulator.session.robot_session import SessionError

    calibration = SessionCalibration(hw=None)  # type: ignore[arg-type]
    assert not calibration.bench_confirmed
    with pytest.raises(SessionError) as err:
        calibration.require_bench("a test pattern")
    assert err.value.code == "BENCH_NOT_CONFIRMED"
    assert "a test pattern" in err.value.message


@pytest.mark.parametrize(
    ("method", "url", "task"),
    [
        ("get", "/api/robots/two_link_arm/workspace?n=100", "P7-T4"),
        ("get", "/api/motion/last.csv", "P7-T3"),
        ("get", "/api/editor/builder/catalog", "P7-T12"),
        ("post", "/api/editor/builder/parts", "P7-T12"),
        ("post", "/api/editor/builder/import-v74", "P7-T12"),
        ("put", "/api/editor/drafts/my_arm", "P7-T12"),
        ("post", "/api/editor/stats", "P7-T12"),
        ("post", "/api/editor/hardware/wiring", "P7-T16"),
    ],
)
def test_each_new_route_answers_501_naming_its_task(
    client: TestClient, method: str, url: str, task: str
) -> None:
    response = getattr(client, method)(url)
    assert response.status_code == 501
    assert task in response.json()["detail"]


def test_the_robot_routes_are_unchanged(client: TestClient) -> None:
    assert client.get("/api/robots/two_link_arm").json()["schema"] == "robot-description/0.1"
    assert client.get("/api/robots/no_such_robot").status_code == 404


# --------------------------------------------------------------------------
# Robot description 0.2: refused in plain words until P7-T5
ARM = (ROOT / "robots" / "two_link_arm.yaml").read_text("utf-8")


def test_a_0_1_robot_file_loads_as_before() -> None:
    assert load_robot_text(ARM, "two_link_arm.yaml").name == "two_link_arm"


@pytest.mark.parametrize(
    ("old", "new", "words"),
    [
        ("schema: robot-description/0.1", "schema: robot-description/0.2", "0.1"),
        ("base_link: base", "base_link: base\nmount: {type: wall, height: 1}", "mount"),
    ],
)
def test_0_2_fields_are_refused_in_plain_words_until_p7_t5(old: str, new: str, words: str) -> None:
    assert old in ARM
    try:
        load_robot_text(ARM.replace(old, new, 1), "two_link_arm.yaml")
    except RobotDescriptionError as exc:
        assert words in str(exc)
    # Once P7-T5 lands the file loads, and this test has done its job.


# --------------------------------------------------------------------------
# Hardware profile 0.2 (hardware/profiles/schema.py)
PROFILE = (ROOT / "profiles" / "two_link_arm_fake.yaml").read_text("utf-8")
CH0 = "        pid:     {kp: 8.0, ki: 0.5, kd: 0.05}\n      - ch: 1"
EXTRA = """        pid:     {kp: 8.0, ki: 0.5, kd: 0.05}
        driver_model: tmc2209
        supply_v: 24
        level_shifter: false
        encoder2: {type: as5600}
        pid_source: joint
        gains: {kp: 8.0, ki: 0.5}
        calibrated: {date: 2026-12-08, steps: [direction, gear]}
      - ch: 1"""
V02 = "schema: hardware-profile/0.2"


def test_every_0_1_profile_still_loads() -> None:
    for path in sorted((ROOT / "profiles").glob("*.yaml")):
        load_profile_text(path.read_text("utf-8"), str(path))


def test_a_0_2_profile_loads_and_gives_the_same_channels() -> None:
    assert CH0 in PROFILE and "schema: hardware-profile/0.1" in PROFILE
    old = load_profile_text(PROFILE)
    text = PROFILE.replace("schema: hardware-profile/0.1", V02).replace(CH0, EXTRA)
    limits = 'zero_offset: "0deg", limits: {lower: "-30deg"}}\n  # The'
    text = text.replace('zero_offset: "0deg"}\n  # The', limits)
    new = load_profile_text(text)
    # What is sent to the device doesn't change until P7-T20 sends the new fields.
    assert new.devices == old.devices and new.mapping == old.mapping


@pytest.mark.parametrize(
    ("old", "new", "words"),
    [
        (CH0, EXTRA, "need schema: hardware-profile/0.2"),
        (
            'zero_offset: "0deg"}\n  # The',
            'zero_offset: "0deg", limits: {upper: 1}}\n  # The',
            "mapping.shoulder.limits",
        ),
    ],
)
def test_a_0_1_profile_with_a_0_2_field_is_refused_naming_it(
    old: str, new: str, words: str
) -> None:
    with pytest.raises(HardwareProfileError, match=words):
        load_profile_text(PROFILE.replace(old, new))


@pytest.mark.parametrize(
    ("extra", "words"),
    [
        ("        pid_source: joint\n", "needs a second encoder"),
        ("        servo: {min_us: 500, max_us: 2500, range: 180deg, park: 0}\n", "rc_servo"),
        ("        encodr2: {type: as5600}\n", "did you mean 'encoder2'"),
        ("        calibrated: {date: yesterday, steps: [gear]}\n", "date"),
    ],
)
def test_a_wrong_0_2_channel_is_refused_in_plain_words(extra: str, words: str) -> None:
    text = PROFILE.replace("schema: hardware-profile/0.1", V02)
    text = text.replace(CH0, CH0.replace("      - ch: 1", extra + "      - ch: 1"))
    with pytest.raises(HardwareProfileError, match=words):
        load_profile_text(text)


def test_a_servo_block_needs_min_below_max() -> None:
    servo = "        motor:   {type: rc_servo}\n        encoder: {type: commanded}\n"
    servo += "        servo: {min_us: 2500, max_us: 500, range: 180deg, park: 0}\n"
    text = PROFILE.replace("schema: hardware-profile/0.1", V02)
    old = (
        "        motor:   {type: stepper_closed_loop, steps_per_rev: 200, microsteps: 16}\n"
        "        encoder: {type: quadrature, cpr: 4000}\n"
    )
    assert old in text
    with pytest.raises(HardwareProfileError, match="min_us must be less than max_us"):
        load_profile_text(text.replace(old, servo, 1))


# --------------------------------------------------------------------------
# The committed JSON Schemas
def test_the_hardware_profile_0_2_schema_is_up_to_date() -> None:
    committed = (SCHEMA_DIR / "hardware-profile-0.2.json").read_text()
    assert committed == json_schema_text("0.2"), (
        "run: .venv/bin/python -m robotic_simulator.hardware.profiles"
    )


def test_the_program_schema_is_up_to_date() -> None:
    committed = (SCHEMA_DIR / "program-0.1.json").read_text()
    assert committed == s.program_json_schema_text(), (
        "run: .venv/bin/python -c 'from robotic_simulator.api.schemas import"
        ' program_json_schema_text as t; open("docs/schema/program-0.1.json", "w")'
        ".write(t())'"
    )


def test_the_robot_description_0_2_schema_extends_0_1() -> None:
    old = json.loads((SCHEMA_DIR / "robot-description-0.1.json").read_text())
    new = json.loads((SCHEMA_DIR / "robot-description-0.2.json").read_text())
    assert set(old["$defs"]) < set(new["$defs"])
    assert {"Mount", "Mimic", "Capsule", "Part", "Tool", "Builder"} <= set(new["$defs"])
    assert set(old["properties"]) | {"mount", "builder"} == set(new["properties"])
    assert "mimic" in new["$defs"]["Joint"]["properties"]
    assert "tool" in new["$defs"]["EndEffector"]["properties"]
    shapes = new["$defs"]["Link"]["properties"]["visuals"]["items"]["discriminator"]["mapping"]
    assert {"capsule", "part"} <= set(shapes)
