"""Hardware profiles, ``hardware-profile/0.1`` (docs/HARDWARE_ABSTRACTION.md §5).

The examples load, every mistake is reported with the file, the line and the
field, and a profile overrides the robot file's ``hardware:`` defaults.
"""

from __future__ import annotations

import json
import math
import re
from pathlib import Path

import pytest
import yaml

from robotic_simulator.hardware.devices.fake import ENCODERS, MOTORS
from robotic_simulator.hardware.mapping import ChannelMapping, JointMapping
from robotic_simulator.hardware.profiles import (
    HardwareProfileError,
    load_profile,
    load_profile_text,
    merge_mapping,
)
from robotic_simulator.hardware.profiles.schema import ProfileFile, json_schema_text
from robotic_simulator.model import RobotModel, load_robot, load_robot_text

ROOT = Path(__file__).resolve().parents[2]
PROFILES = ROOT / "profiles"
SCHEMA = ROOT / "docs" / "schema" / "hardware-profile-0.1.json"
FILE = "profiles/test.yaml"


@pytest.fixture(scope="module")
def arm() -> RobotModel:
    return load_robot(ROOT / "robots" / "two_link_arm.yaml")


# ----- the examples and the schema --------------------------------------------
def test_fake_example_loads(arm: RobotModel) -> None:
    p = load_profile(PROFILES / "two_link_arm_fake.yaml", arm)
    assert (p.name, p.robot) == ("two_link_arm_fake", "two_link_arm")
    (dev,) = p.devices
    assert dev.transport.type == "fake"
    assert [c.ch for c in dev.channels] == [0, 1]
    assert dev.channels[0].motor == {
        "type": "stepper_closed_loop",
        "steps_per_rev": 200,
        "microsteps": 16,
    }
    for c in dev.channels:  # FakeDevice accepts what the profile asks for
        assert c.motor["type"] in MOTORS and c.encoder["type"] in ENCODERS
    r = merge_mapping(arm, p)
    assert r.mapped == ("shoulder", "elbow") and not r.unmapped
    assert r.for_joint("elbow") == ChannelMapping("elbow", "fake_arm", 1, JointMapping(3.0, -1))


def test_placeholder_esp32_example_loads(arm: RobotModel) -> None:
    path = PROFILES / "placeholder_esp32.yaml"
    p = load_profile(path, arm)
    (dev,) = p.devices
    t = dev.transport
    assert (t.type, t.port, t.match_vid_pid, t.baud) == ("serial", "auto", "10C4:EA60", 921600)
    assert len(dev.channels) == 1
    assert dev.channels[0].pid is not None
    assert p.unmapped == ("elbow",)
    r = merge_mapping(arm, p)
    assert (r.mapped, r.unmapped) == (("shoulder",), ("elbow",))
    # Every invented number is marked: the real PCB facts are unknown.
    for line in path.read_text().splitlines():
        code = line.split("#")[0]
        if re.search(r":\s*\S", code) and any(
            key in code
            for key in ("match_vid_pid", "steps_per_rev", "microsteps", "cpr", "kp", "ki", "kd")
        ):
            assert "PLACEHOLDER (NEEDS_HUMAN)" in line, line


def test_committed_json_schema_is_up_to_date() -> None:
    assert SCHEMA.read_text() == json_schema_text(), (
        "run: .venv/bin/python -m robotic_simulator.hardware.profiles"
    )


@pytest.mark.parametrize("name", ["two_link_arm_fake.yaml", "placeholder_esp32.yaml"])
def test_examples_match_the_json_schema(name: str) -> None:
    """The schema is generated from the models the loader uses; check its shape on the examples."""
    schema = json.loads(SCHEMA.read_text())
    data = yaml.safe_load((PROFILES / name).read_text())
    ProfileFile.model_validate(data)
    assert set(data) <= set(schema["properties"])
    assert set(schema["required"]) <= set(data)
    device = schema["$defs"]["Device"]
    for d in data["devices"]:
        assert set(d) <= set(device["properties"])
        assert set(device["required"]) <= set(d)
        for c in d["channels"]:
            assert set(c) <= set(schema["$defs"]["ChannelEntry"]["properties"])
    entry = schema["$defs"]["MapEntry"]
    for m in data["mapping"].values():
        if m is not None:
            assert set(m) <= set(entry["properties"]) and set(entry["required"]) <= set(m)
    # Examples point editors at the schema.
    assert (
        (PROFILES / name)
        .read_text()
        .startswith("# yaml-language-server: $schema=../docs/schema/hardware-profile-0.1.json")
    )


def test_doc_example_loads() -> None:
    """The §5 example in HARDWARE_ABSTRACTION.md is a valid profile."""
    text = (ROOT / "docs" / "HARDWARE_ABSTRACTION.md").read_text()
    section = text[text.index("## 5. Hardware profile") :]
    block = re.search(r"```yaml\n(.*?)```", section, re.S)
    assert block is not None
    p = load_profile_text(block.group(1), filename="hardware/my_scara_esp32.yaml")
    assert p.robot == "mini_scara"
    assert p.mapping[0].mapping == JointMapping(5.18, 1, 0.0)


# ----- mistakes -------------------------------------------------------------------
# Line numbers matter in these tests: keep the layout of this text stable.
BASE = """\
schema: hardware-profile/0.1
robot: two_link_arm
devices:
  - name: arm
    transport: {type: serial, port: /dev/ttyUSB0, baud: 115200}
    channels:
      - ch: 0
        motor: {type: stepper_closed_loop, steps_per_rev: 200}
        encoder: {type: quadrature, cpr: 4000}
        pid: {kp: 8.0, ki: 0.5, kd: 0.05}
      - ch: 1
        motor: {type: stepper_closed_loop}
        encoder: {type: as5047_spi}
  - name: aux
    transport: {type: fake}
    channels:
      - {ch: 0, motor: {type: stepper_closed_loop}, encoder: {type: quadrature}}
mapping:
  shoulder: {device: arm, channel: 0, gear_ratio: 2, direction: -1, zero_offset: "10deg"}
  elbow: {device: arm, channel: 1}
"""


def edit(old: str, new: str) -> str:
    assert BASE.count(old) == 1, old
    return BASE.replace(old, new)


def test_base_loads(arm: RobotModel) -> None:
    p = load_profile_text(BASE, FILE, arm)
    assert [d.name for d in p.devices] == ["arm", "aux"]
    assert p.mapping[0] == ChannelMapping(
        "shoulder", "arm", 0, JointMapping(2.0, -1, math.radians(10))
    )
    assert p.mapping[1].mapping == JointMapping()
    assert p.devices[0].transport.baud == 115200


# (old text, new text, line, field, message fragment)
CASES = [
    ("hardware-profile/0.1", "hardware-profile/0.9", 1, "schema", "is not allowed here"),
    ("robot: two_link_arm", "robot: Two", 2, "robot", "not a valid name: use snake_case"),
    ("  - name: aux", "  - name: arm", 14, "name", "another device is already called 'arm'"),
    ("name: aux", "name: Aux", 14, "name", "'Aux' is not a valid name"),
    ("port: /dev/ttyUSB0", "prot: /dev/ttyUSB0", 5, "transport.prot", "did you mean 'port'"),
    ("type: serial", "type: usb", 5, "transport", "unknown type 'usb'; use one of: serial, fake"),
    ("port: /dev/ttyUSB0, ", "", 5, "transport", "port: auto needs match_vid_pid"),
    ("baud: 115200", 'match_vid_pid: "10C4-EA60"', 5, "match_vid_pid", "not a USB VID:PID"),
    ("baud: 115200", "baud: 0", 5, "transport.baud", "greater than 0"),
    ("      - ch: 1", "      - ch: 0", 11, "channel 0: ch", "channel 0 is listed twice"),
    ("      - ch: 1", "      - ch: -1", 11, "ch", "greater than or equal to 0"),
    ("motor: {type: stepper_closed_loop}\n", "motor: {}\n", 12, "motor", "missing required"),
    ("encoder: {type: as5047_spi}", "encodr: {type: as5047_spi}", 13, "encodr", "unknown field"),
    ("kd: 0.05}", "kd: -1}", 10, "channel 0: pid.kd", "greater than or equal to 0"),
    ("elbow: {device: arm,", "elbow: {device: arn,", 20, "mapping.elbow.device", "no device"),
    (
        "elbow: {device: arm, channel: 1}",
        "elbow: {device: aux, channel: 3}",
        20,
        "mapping.elbow.channel",
        "device 'aux' has no channel 3 (channels: 0)",
    ),
    (
        "elbow: {device: arm, channel: 1}",
        "elbow: {device: arm, channel: 0}",
        20,
        "mapping.elbow.channel",
        "channel 0 of 'arm' is already mapped to 'shoulder'",
    ),
    ("gear_ratio: 2", "gear_ratio: 0", 19, "mapping.shoulder.gear_ratio", "can't be 0"),
    ("gear_ratio: 2", "gear_ratio: .inf", 19, "mapping.shoulder.gear_ratio", "finite"),
    ("direction: -1", "direction: 2", 19, "mapping.shoulder.direction", "use one of: 1, -1"),
    (
        'zero_offset: "10deg"',
        'zero_offset: "10deg/s"',
        19,
        "mapping.shoulder.zero_offset",
        "not an angle or a length",
    ),
    ("channel: 0, gear", "chanel: 0, gear", 19, "mapping.shoulder.chanel", "'channel'"),
    ("  elbow:", "  Elbow:", 20, "mapping.Elbow", "not a valid name"),
    ("devices:\n", "devices: []\nx:\n", 3, "devices", "needs at least 1 item"),
]


@pytest.mark.parametrize(("old", "new", "line", "field", "fragment"), CASES)
def test_mistakes_name_file_line_and_field(
    old: str, new: str, line: int, field: str, fragment: str
) -> None:
    with pytest.raises(HardwareProfileError) as info:
        load_profile_text(edit(old, new), FILE)
    problems = [str(p) for p in info.value.problems]
    assert any(
        p.startswith(f"{FILE}:{line}: ") and field in p and fragment in p for p in problems
    ), problems
    for p in problems:  # every problem: file, line, field, message
        assert re.match(rf"^{re.escape(FILE)}:\d+: [^:]+.*: \S", p), p


# Checks that need the robot.
ROBOT_CASES = [
    ("  elbow:", "  elbw:", 20, "mapping.elbw", "no moving joint 'elbw' (did you mean 'elbow'?)"),
    ("robot: two_link_arm", "robot: scara", 2, "robot", "this profile is for 'scara'"),
    (
        'zero_offset: "10deg"',
        'zero_offset: "10mm"',
        19,
        "mapping.shoulder.zero_offset",
        "is a length, but 'shoulder' is a revolute joint, so an angle is needed",
    ),
]


@pytest.mark.parametrize(("old", "new", "line", "field", "fragment"), ROBOT_CASES)
def test_mistakes_against_the_robot(
    arm: RobotModel, old: str, new: str, line: int, field: str, fragment: str
) -> None:
    text = edit(old, new)
    load_profile_text(text, FILE)  # fine on its own
    with pytest.raises(HardwareProfileError) as info:
        load_profile_text(text, FILE, arm)
    (problem,) = info.value.problems
    assert str(problem).startswith(f"{FILE}:{line}: {field}: "), problem
    assert fragment in str(problem)


def test_unknown_joint_is_refused(arm: RobotModel) -> None:
    text = edit("  elbow: {device: arm, channel: 1}", "  wrist: {device: arm, channel: 1}")
    with pytest.raises(HardwareProfileError, match="has no moving joint 'wrist'"):
        load_profile_text(text, FILE, arm)


def test_channel_mapped_twice_is_refused() -> None:
    text = edit("elbow: {device: arm, channel: 1}", "elbow: {device: arm, channel: 0}")
    with pytest.raises(HardwareProfileError, match="already mapped to 'shoulder'"):
        load_profile_text(text, FILE)


def test_all_problems_are_reported_in_line_order() -> None:
    text = edit("gear_ratio: 2", "gear_ratio: 0").replace("channel: 1}", "channel: 9}")
    text = text.replace("name: aux", "name: arm")
    with pytest.raises(HardwareProfileError) as info:
        load_profile_text(text, FILE)
    lines = [p.line for p in info.value.problems]
    assert lines == sorted(lines) and len(lines) == 3, info.value.problems


def test_yaml_syntax_error_has_a_line() -> None:
    with pytest.raises(HardwareProfileError) as info:
        load_profile_text(edit("  elbow: {device: arm, channel: 1}", "  elbow: {device: arm"), FILE)
    assert str(info.value).startswith(f"{FILE}:")


def test_duplicate_joint_key_is_refused() -> None:
    text = BASE + "  elbow: {device: aux, channel: 0}\n"
    with pytest.raises(HardwareProfileError, match=rf"^{FILE}:21: duplicate key 'elbow'"):
        load_profile_text(text, FILE)


def test_not_a_mapping() -> None:
    with pytest.raises(HardwareProfileError, match="must be a YAML mapping"):
        load_profile_text("- 1\n", FILE)


def test_load_profile_names_the_file(tmp_path: Path) -> None:
    path = tmp_path / "bad.yaml"
    path.write_text(edit("gear_ratio: 2", "gear_ratio: 0"))
    with pytest.raises(HardwareProfileError) as info:
        load_profile(path)
    assert str(info.value.problems[0]).startswith(f"{path}:19: mapping.shoulder.gear_ratio")


# ----- merging with the robot file's hardware: defaults ---------------------------
def arm_with_defaults() -> RobotModel:
    text = (ROOT / "robots" / "two_link_arm.yaml").read_text()
    shoulder = '    display: {label: "Shoulder", unit: deg}\n'
    elbow = '    display: {label: "Elbow", unit: deg}\n'
    assert text.count(shoulder) == 1 and text.count(elbow) == 1
    text = text.replace(
        shoulder,
        shoulder + '    hardware: {device: arm, channel: 0, gear_ratio: 4, zero_offset: "5deg"}\n',
    ).replace(elbow, elbow + "    hardware: {device: arm, channel: 1, direction: -1}\n")
    return load_robot_text(text, filename="robots/two_link_arm.yaml")


def test_robot_defaults_alone() -> None:
    r = merge_mapping(arm_with_defaults())
    assert r.for_joint("shoulder") == ChannelMapping(
        "shoulder", "arm", 0, JointMapping(4.0, 1, math.radians(5))
    )
    assert r.for_joint("elbow") == ChannelMapping("elbow", "arm", 1, JointMapping(1.0, -1))


def test_no_defaults_and_no_profile_maps_nothing(arm: RobotModel) -> None:
    assert merge_mapping(arm).unmapped == ("shoulder", "elbow")


def test_profile_wins_over_robot_defaults() -> None:
    text = edit("  elbow: {device: arm, channel: 1}\n", "")  # the elbow keeps its default
    r = merge_mapping(arm_with_defaults(), load_profile_text(text, FILE))
    assert r.for_joint("shoulder") == ChannelMapping(
        "shoulder", "arm", 0, JointMapping(2.0, -1, math.radians(10))
    )
    assert r.for_joint("elbow") == ChannelMapping("elbow", "arm", 1, JointMapping(1.0, -1))


def test_profile_null_unmaps_a_default() -> None:
    text = edit("elbow: {device: arm, channel: 1}", "elbow: null")
    r = merge_mapping(arm_with_defaults(), load_profile_text(text, FILE))
    assert (r.mapped, r.unmapped) == (("shoulder",), ("elbow",))


def test_default_on_a_device_the_profile_lacks_is_refused() -> None:
    text = edit("  elbow: {device: arm, channel: 1}\n", "").replace("name: arm", "name: board")
    text = text.replace("device: arm", "device: board")
    with pytest.raises(HardwareProfileError) as info:
        merge_mapping(arm_with_defaults(), load_profile_text(text, FILE))
    (problem,) = info.value.problems
    assert str(problem).startswith(f"{FILE}:18: mapping: joint 'elbow' keeps its default")
    assert "device 'arm'" in str(problem) and "'elbow: null'" in str(problem)


def test_profile_and_default_on_one_channel_is_refused() -> None:
    # The profile moves the shoulder onto channel 1, where the elbow's default is.
    text = edit("  elbow: {device: arm, channel: 1}\n", "").replace(
        "device: arm, channel: 0", "device: arm, channel: 1"
    )
    with pytest.raises(HardwareProfileError) as info:
        merge_mapping(arm_with_defaults(), load_profile_text(text, FILE))
    (problem,) = info.value.problems
    assert str(problem).startswith(f"{FILE}:18: mapping: joint 'elbow' (default from")
    assert "channel 1 of 'arm' already drives 'shoulder'" in str(problem)


def test_merge_checks_the_robot(arm: RobotModel) -> None:
    profile = load_profile_text(edit("robot: two_link_arm", "robot: scara"), FILE)
    with pytest.raises(HardwareProfileError, match="this profile is for 'scara'"):
        merge_mapping(arm, profile)


def test_duplicate_device_name_is_one_problem() -> None:
    with pytest.raises(HardwareProfileError) as info:
        load_profile_text(edit("  - name: aux", "  - name: arm"), FILE)
    (problem,) = info.value.problems  # the first 'arm' is used for the mapping
    assert str(problem) == (
        f"{FILE}:14: device 'arm': name: another device is already called 'arm' (line 4)"
    )


@pytest.mark.parametrize("heading", ["## 4. Joint", "## 5. Hardware profile"])
def test_doc_python_examples_run(heading: str, monkeypatch: pytest.MonkeyPatch) -> None:
    """The Python examples in HARDWARE_ABSTRACTION.md §4 and §5 run, and §4's comments hold."""
    text = (ROOT / "docs" / "HARDWARE_ABSTRACTION.md").read_text()
    section = text[text.index(heading) :]
    section = section[: section.index("\n## ", 1)]
    blocks = re.findall(r"```python\n(.*?)```", section, re.S)
    assert blocks, heading
    monkeypatch.chdir(ROOT)
    checked = 0
    for code in blocks:
        env: dict[str, object] = {}
        exec(compile(code, "HARDWARE_ABSTRACTION.md", "exec"), env)
        for line in code.splitlines():  # "expression  # repr of its value  [words]"
            m = re.match(r"^(\S.*?)\s+# ([A-Za-z]*\(.*\)|\{.*\}|-?[\d.]+)(\s|$)", line)
            if m and "=" not in m.group(1).split("(")[0]:
                assert repr(eval(m.group(1), env)) == m.group(2), line
                checked += 1
    if heading.startswith("## 4"):
        assert checked == 7
