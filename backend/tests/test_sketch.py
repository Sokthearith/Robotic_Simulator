"""The sketch generator (P6-T9; ADR-0015, ADR-0019).

docs/PLAN-phase-6.md, Step 5 acceptance: the owner's bench gives a sketch
equal to ``data/sketch/owner_bench.ino``. The sketch uses the simple Arduino
API's real names (``firmware/lib/RoboSimDevice/src/RoboSim.h``): every
generated sketch here is compiled against the library on the PC (a C++
compiler: syntax and types; PlatformIO: built, linked and run, which also
shows the current-limit placeholder keeps the robot from starting). Those
tests are skipped without the tool. Nothing is ever flashed.

Regenerate the golden file after a deliberate change with::

    PYTHONPATH=backend/src .venv/bin/python backend/tests/test_sketch.py
"""

from __future__ import annotations

import copy
import json
import re
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Any

import pytest
from fastapi.testclient import TestClient

from robotic_simulator.api.app import create_app
from robotic_simulator.hardware.profiles.schema import ProfileFile
from robotic_simulator.hardware.sketch import Sketch, SketchError, generate_sketch

REPO = Path(__file__).resolve().parents[2]
LIBRARY = REPO / "firmware" / "lib"
DATA = Path(__file__).resolve().parent / "data" / "sketch"
GOLDEN = DATA / "owner_bench.ino"
BENCH = json.loads((DATA / "owner_bench.json").read_text("utf-8"))


def bench() -> dict[str, Any]:
    return copy.deepcopy(BENCH)


def sketch_of(profile: dict[str, Any], device: str | None = None) -> Sketch:
    return generate_sketch(ProfileFile.model_validate(profile), device)


def refusal(profile: dict[str, Any], device: str | None = None) -> str:
    with pytest.raises(SketchError) as err:
        sketch_of(profile, device)
    return str(err.value)


def three_joints() -> dict[str, Any]:
    """An ESP32 DevKit with an ODrive on TWAI, a closed-loop stepper and a DC motor."""
    return {
        "schema": "hardware-profile/0.1",
        "robot": "articulated",
        "devices": [
            {
                "name": "arm",
                "transport": {"type": "serial", "port": "auto", "match_vid_pid": "10C4:EA60"},
                "channels": [
                    {
                        "ch": 0,
                        "motor": {"type": "odrive_can", "node_id": 1},
                        "encoder": {"type": "odrive"},
                    },
                    {
                        "ch": 1,
                        "motor": {"type": "stepper_closed_loop", "steps_per_rev": 200},
                        "encoder": {"type": "quadrature", "cpr": 4000},
                    },
                    {
                        "ch": 2,
                        "motor": {"type": "dc"},
                        "encoder": {"type": "quadrature", "cpr": 1320},
                    },
                    {
                        "ch": 3,
                        "motor": {"type": "stepper_open_loop"},
                        "encoder": {"type": "step_count"},
                    },
                ],
                "board": {
                    "id": "esp32_devkit",
                    "can": {
                        "backend": "twai",
                        "bitrate": 500000,
                        "transceiver": "SN65HVD230",
                        "pins": {"tx": 21, "rx": 22},
                    },
                    "channels": [
                        {
                            "ch": 1,
                            "pins": {"step": 26, "dir": 27, "en": 25, "enc_a": 32, "enc_b": 33},
                        },
                        {
                            "ch": 2,
                            "pins": {
                                "pwm": 18,
                                "dir": 19,
                                "in2": 23,
                                "en": 13,
                                "enc_a": 34,
                                "enc_b": 35,
                            },
                        },
                        {"ch": 3, "pins": {"step": 16, "dir": 17}},
                    ],
                },
            }
        ],
        "mapping": {
            "base": {"device": "arm", "channel": 0, "gear_ratio": 50},
            "shoulder": {"device": "arm", "channel": 1, "gear_ratio": 3.5},
            "elbow": {"device": "arm", "channel": 2},
        },
    }


# --------------------------------------------------------------------------
# The owner's bench
# --------------------------------------------------------------------------
def test_the_owners_bench_sketch_equals_the_golden_file() -> None:
    made = sketch_of(bench())
    assert made.filename == "two_link_arm_bench.ino"
    assert made.text == GOLDEN.read_text("utf-8")


def test_the_sketch_route_answers_the_golden_file(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv("ROBOTIC_SIMULATOR_HOME", str(tmp_path))
    client = TestClient(create_app(web_dir=None))
    reply = client.post("/api/editor/hardware/sketch", json={"profile": bench()})
    assert reply.status_code == 200, reply.text
    body = reply.json()
    assert (body["filename"], body["text"]) == ("two_link_arm_bench.ino", GOLDEN.read_text("utf-8"))
    assert [p["level"] for p in body["problems"]] == ["warning", "warning"]


def test_the_current_limit_is_a_marked_placeholder_never_a_guess() -> None:
    text = GOLDEN.read_text("utf-8")
    # ODrive(can, node).currentLimit(amps) is there, with a named constant, not a number.
    assert re.findall(r"ODrive\(can, (\d+)\)\.currentLimit\((\w+)\)", text) == [
        ("2", "SHOULDER_CURRENT_LIMIT_A")
    ]
    [line] = [x for x in text.splitlines() if x.startswith("const float SHOULDER_CURRENT_LIMIT_A")]
    assert line.startswith("const float SHOULDER_CURRENT_LIMIT_A = 0.0f;  // FILL IN")
    assert "FILL IN before you upload" in text and "odrivetool" in text
    assert "currentLimit() must be a current above 0 A" in text  # what the board says with 0


def test_the_sketch_holds_no_gear_ratio_limits_or_direction() -> None:
    code = [x for x in GOLDEN.read_text("utf-8").splitlines() if not x.lstrip().startswith("//")]
    joined = "\n".join(code)
    for word in ("gearRatio", "100", "limit", "reversed", "direction"):
        assert word not in joined.replace("currentLimit", "").replace("CURRENT_LIMIT", ""), word


# --------------------------------------------------------------------------
# Other boards and drivers
# --------------------------------------------------------------------------
def test_every_driver_of_the_simple_api() -> None:
    text = sketch_of(three_joints()).text
    assert "CanBus can = CanBus::twai(21, 22, 500000);  // TX pin, RX pin, bit/s" in text
    setup = text[text.index("void setup() {") :]
    assert setup.splitlines()[1:6] == [
        '  robot.addJoint("base", ODrive(can, 1).currentLimit(BASE_CURRENT_LIMIT_A));'
        "  // channel 0",
        '  robot.addJoint("shoulder", StepDir(26, 27, 25), Quadrature(32, 33, 4000));'
        "  // channel 1",
        '  robot.addJoint("elbow", PwmHBridge(18, 19).in2(23).enablePin(13),'
        " Quadrature(34, 35, 1320));  // channel 2",
        '  robot.addJoint("channel_3", StepDir(16, 17));  // channel 3',
        "  robot.begin();  // USB serial, 921600 baud",
    ]
    assert "transceiver: SN65HVD230" in text and "autowp-mcp2515" not in text
    assert "The gear ratios (base: 50, shoulder: 3.5, elbow: 1)" in text


def test_wifi_and_another_baud() -> None:
    profile = three_joints()
    profile["devices"][0]["board"]["link"] = "wifi"
    text = sketch_of(profile).text
    assert '#if __has_include("wifi_secrets.h")' in text
    assert "  robot.beginWiFi(WIFI_SSID, WIFI_PASSWORD);  // TCP port 5757" in text
    assert "robot.begin(" not in text
    profile = bench()
    profile["devices"][0]["transport"]["baud"] = 115200
    assert "  robot.begin(115200);  // USB serial, 115200 baud (the profile's)" in (
        sketch_of(profile).text
    )


def test_an_untested_board_says_so() -> None:
    profile = three_joints()
    profile["devices"][0]["board"]["id"] = "esp32_s3_devkitc"
    assert "The simple Arduino API isn't tested on this board yet." in sketch_of(profile).text


def test_a_board_with_its_own_firmware_gets_no_sketch() -> None:
    profile = bench()
    profile["devices"][0]["board"]["id"] = "arduino_mega2560"
    words = refusal(profile)
    assert "doesn't run on the Arduino Mega 2560" in words
    assert "docs/boards/arduino-mega2560.md" in words


@pytest.mark.parametrize(
    ("change", "words"),
    [
        (lambda p: p["devices"][0]["channels"][0].update(ch=1), "channels must be 0, 1, 2"),
        (
            lambda p: p["devices"][0]["channels"][0].update(motor={"type": "servo"}),
            "no driver for motor type 'servo'",
        ),
        (lambda p: p["devices"][0].pop("board"), "no device in the profile has a board block"),
        (lambda p: p["devices"][0]["board"].pop("can"), "an ODrive needs the board's CAN bus"),
    ],
)
def test_what_cant_become_a_sketch_says_why(change: Any, words: str) -> None:
    profile = bench()
    if "channels" in words:
        profile["devices"][0]["board"]["channels"] = []
        profile["mapping"]["shoulder"]["channel"] = 1
    change(profile)
    assert words in refusal(profile)


def test_two_boards_need_a_device_name() -> None:
    profile = bench()
    second = copy.deepcopy(profile["devices"][0]) | {"name": "spare"}
    profile["devices"].append(second)
    assert "say which device's sketch to make (bench, spare)" in refusal(profile)
    assert sketch_of(profile, "spare").filename == "two_link_arm_spare.ino"
    assert "has no device 'nope'" in refusal(profile, "nope")


def test_the_sketch_route_refuses_errors_with_problems(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv("ROBOTIC_SIMULATOR_HOME", str(tmp_path))
    client = TestClient(create_app(web_dir=None))
    profile = bench()
    profile["devices"][0]["board"]["can"]["pins"]["cs"] = 34  # input-only
    reply = client.post("/api/editor/hardware/sketch", json={"profile": profile})
    assert reply.status_code == 422
    assert any("input-only" in p["message"] for p in reply.json()["problems"])
    profile = bench()
    profile["devices"][0]["board"]["id"] = "rp2040_pico"
    reply = client.post("/api/editor/hardware/sketch", json={"profile": profile})
    assert reply.status_code == 422  # the Pico has no CAN back end, and no sketch
    reply = client.post("/api/editor/hardware/sketch", json={"profile": bench(), "device": 3})
    assert reply.status_code == 400


# --------------------------------------------------------------------------
# Compiled against the real simple Arduino API (never flashed)
# --------------------------------------------------------------------------
def _sketches() -> dict[str, str]:
    return {
        "owner_bench": GOLDEN.read_text("utf-8"),
        "three_joints": sketch_of(three_joints()).text,
    }


def test_the_wifi_lines_are_the_03_wifi_examples() -> None:
    """``beginWiFi`` exists only in the ESP32 build, so the PC can't compile it: the
    Wi-Fi sketch uses exactly the library example's lines instead."""
    example = (LIBRARY / "RoboSimDevice" / "examples" / "03_WiFi" / "03_WiFi.ino").read_text(
        "utf-8"
    )
    profile = three_joints()
    profile["devices"][0]["board"]["link"] = "wifi"
    text = sketch_of(profile).text
    for line in (
        '#if __has_include("wifi_secrets.h")',
        '#include "wifi_secrets.h"',
        "  robot.beginWiFi(WIFI_SSID, WIFI_PASSWORD);  // TCP port 5757",
    ):
        assert line in text.splitlines() and line in example.splitlines(), line


def _compiler() -> str | None:
    return shutil.which("g++") or shutil.which("clang++") or shutil.which("c++")


@pytest.mark.parametrize("name", ["owner_bench", "three_joints"])
def test_the_sketch_compiles_against_robosim_h(name: str, tmp_path: Path) -> None:
    """Syntax and types against firmware/lib/RoboSimDevice/src (the PC build of RoboSim.h)."""
    compiler = _compiler()
    if compiler is None:
        pytest.skip("no C++ compiler on PATH")
    source = tmp_path / f"{name}.cpp"
    source.write_text(_sketches()[name], "utf-8")
    result = subprocess.run(
        [
            compiler,
            "-std=gnu++17",
            "-fsyntax-only",
            "-Wall",
            "-Wextra",
            "-Werror",
            f"-I{LIBRARY / 'RoboSimDevice' / 'src'}",
            str(source),
        ],
        capture_output=True,
        text=True,
        timeout=120,
        check=False,
    )
    assert result.returncode == 0, result.stderr[-4000:]


def find_pio() -> str | None:
    found = shutil.which("pio") or shutil.which("platformio")
    if found:
        return found
    default = Path.home() / ".platformio" / "penv" / "bin" / "pio"
    return str(default) if default.is_file() else None


_PIO_INI = """\
[platformio]
lib_dir = {library}

[env:sketch]
platform = native
build_unflags = -std=gnu++11 -std=gnu++14
build_flags = -std=gnu++17 -Wall -Wextra -Werror
"""

_MAIN = """\
// Runs the generated sketch's setup() once on the PC (simulated drivers) and
// prints why the robot won't start: an empty line when it would.
#include <stdio.h>

#include <RoboSim.h>

void setup();

namespace {
class NullLink : public robosim::ITransport {
 public:
  int available() override { return 0; }
  int read() override { return -1; }
  size_t write(const uint8_t*, size_t length) override { return length; }
};
NullLink g_link;
}  // namespace

int main() {
  robot.setNativeLink(g_link);
  setup();
  printf("%s\\n", robot.error());
  return 0;
}
"""


def _built_and_run(pio: str, folder: Path, sketch: str) -> str:
    (folder / "src").mkdir(parents=True)
    (folder / "platformio.ini").write_text(_PIO_INI.format(library=LIBRARY), "utf-8")
    (folder / "src" / "sketch.cpp").write_text(sketch, "utf-8")
    (folder / "src" / "main.cpp").write_text(_MAIN, "utf-8")
    build = subprocess.run(
        [pio, "run", "-e", "sketch", "-d", str(folder)],
        capture_output=True,
        text=True,
        timeout=600,
        check=False,
    )
    assert build.returncode == 0, build.stdout[-4000:] + build.stderr[-4000:]
    run = subprocess.run(
        [str(folder / ".pio" / "build" / "sketch" / "program")],
        capture_output=True,
        text=True,
        timeout=30,
        check=False,
    )
    assert run.returncode == 0, run.stderr
    return run.stdout.strip()


@pytest.mark.skipif(sys.platform == "win32", reason="the native build runs on Linux and macOS")
def test_the_golden_sketch_builds_and_its_placeholder_keeps_the_robot_from_starting(
    tmp_path: Path,
) -> None:
    pio = find_pio()
    if pio is None:
        pytest.skip("PlatformIO isn't installed: can't build the sketch on the PC")
    golden = GOLDEN.read_text("utf-8")
    assert _built_and_run(pio, tmp_path / "as_made", golden) == (
        'joint "shoulder": ODrive: currentLimit() must be a current above 0 A'
    )
    filled = golden.replace("SHOULDER_CURRENT_LIMIT_A = 0.0f;", "SHOULDER_CURRENT_LIMIT_A = 4.0f;")
    assert filled != golden
    assert _built_and_run(pio, tmp_path / "filled_in", filled) == ""
    three = sketch_of(three_joints()).text.replace(
        "CURRENT_LIMIT_A = 0.0f;", "CURRENT_LIMIT_A = 4.0f;"
    )
    assert _built_and_run(pio, tmp_path / "three_joints", three) == ""


if __name__ == "__main__":  # regenerate the golden file
    GOLDEN.write_text(sketch_of(bench()).text, "utf-8")
    print(f"wrote {GOLDEN}")
