"""Phase 6's shared files (P6-T1): the editor API stubs and the profile ``board`` block.

docs/PLAN-phase-6.md, Step 1 acceptance: the main app is unchanged; every
editor route exists and answers 501 with the task that builds it. Since P6-T2
the model takes ``dh`` and ``mesh`` (details in ``test_dh.py``, ``test_model_mesh.py``).
"""

from __future__ import annotations

from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from robotic_simulator.api.app import create_app
from robotic_simulator.hardware.profiles import HardwareProfileError
from robotic_simulator.hardware.profiles.loader import load_profile_text
from robotic_simulator.model.loader import load_robot_text

ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture
def client() -> TestClient:
    return TestClient(create_app(web_dir=None))


ROUTES = [
    ("POST", "/api/editor/validate", "P6-T6"),
    ("POST", "/api/editor/preview", "P6-T6"),
    ("PUT", "/api/editor/robots/my_arm", "P6-T6"),
    ("DELETE", "/api/editor/robots/my_arm", "P6-T6"),
    ("POST", "/api/editor/urdf/import", "P6-T6"),
    ("GET", "/api/editor/robots/two_link_arm.urdf", "P6-T6"),
    ("GET", "/api/robots/two_link_arm/meshes/demo/link.glb", "P6-T5"),
    ("GET", "/api/editor/hardware/catalog", "P6-T9"),
    ("POST", "/api/editor/hardware/check", "P6-T9"),
    ("PUT", "/api/editor/profiles/bench", "P6-T9"),
    ("POST", "/api/editor/hardware/sketch", "P6-T9"),
]


@pytest.mark.parametrize(("method", "url", "task"), ROUTES)
def test_every_editor_route_answers_501_with_its_task(
    client: TestClient, method: str, url: str, task: str
) -> None:
    reply = client.request(method, url, json={})
    assert reply.status_code == 501, reply.text
    detail = reply.json()["detail"]
    assert "isn't built yet" in detail and task in detail and "PLAN-phase-6.md" in detail


def test_the_robot_routes_are_unchanged(client: TestClient) -> None:
    robots = client.get("/api/robots").json()
    assert {r["name"] for r in robots} >= {"two_link_arm", "articulated", "scara"}
    assert client.get("/api/robots/two_link_arm").json()["name"] == "two_link_arm"
    assert client.get("/api/robots/no_such_robot").status_code == 404


# --------------------------------------------------------------------------
# Since P6-T2: dh and mesh load
ARM = (ROOT / "robots" / "two_link_arm.yaml").read_text("utf-8")
SHOULDER = "    origin: {xyz: [0, 0, 0.12]}    # on top of the pedestal\n    axis: [0, 0, 1]"
PLATE = '{name: upper plate, shape: hull, r1: 0.04, r2: 0.03, length: "300mm", thickness: 0.03'


def test_the_unchanged_arm_loads() -> None:
    assert SHOULDER in ARM and PLATE in ARM
    load_robot_text(ARM, "two_link_arm.yaml")


def test_a_dh_row_loads_since_p6_t2() -> None:
    text = ARM.replace(SHOULDER, '    dh: {theta: 0, d: "120mm", a: 0, alpha: 0}')
    old = load_robot_text(ARM, "two_link_arm.yaml").joint("shoulder")
    new = load_robot_text(text, "two_link_arm.yaml").joint("shoulder")
    assert new.origin == old.origin and new.axis == old.axis
    assert new.dh is not None and new.dh.d == pytest.approx(0.12)


def test_a_mesh_loads_since_p6_t2() -> None:
    text = ARM.replace(PLATE, "{name: upper plate, shape: mesh, uri: meshes/upper.glb")
    model = load_robot_text(text, "two_link_arm.yaml")
    [mesh] = [v for link in model.links for v in link.visuals if v.shape == "mesh"]
    assert mesh.params["uri"] == "meshes/upper.glb" and not mesh.collide


# --------------------------------------------------------------------------
# The profile's board block (ADR-0019)
PROFILE = """\
schema: hardware-profile/0.1
robot: two_link_arm
devices:
  - name: bench
    transport: {{type: serial, port: /dev/ttyUSB0}}
    channels:
      - ch: 0
        motor: {{type: odrive_can, node_id: 2}}
        encoder: {{type: odrive_builtin}}
{board}
mapping:
  shoulder: {{device: bench, channel: 0, gear_ratio: 100}}
"""

BENCH = """\
    board:
      id: firebeetle2_esp32e
      link: usb
      can:
        backend: mcp2515
        bitrate: 250000
        crystal_hz: 8000000
        pins: {cs: 5, sck: 18, miso: 19, mosi: 23}
      channels:
        - ch: 0
          pins: {}
"""


def test_the_owners_bench_profile_loads_with_its_board_block() -> None:
    profile = load_profile_text(PROFILE.format(board=BENCH))
    assert [d.name for d in profile.devices] == ["bench"]


def test_a_profile_without_a_board_block_is_unchanged() -> None:
    for path in sorted((ROOT / "profiles").glob("*.yaml")):
        load_profile_text(path.read_text("utf-8"), str(path))


@pytest.mark.parametrize(
    ("change", "message"),
    [
        (("- ch: 0\n          pins: {}", "- ch: 3\n          pins: {}"), "channel 3 isn't one of"),
        (("pins: {cs: 5,", "pins: {CS: 5,"), "pins"),
        (("pins: {cs: 5,", "pins: {cs: -1,"), "greater than or equal to 0"),
        (("backend: mcp2515", "backend: spi"), "twai"),
        (("link: usb", "link: bluetooth"), "usb"),
        (("      id: firebeetle2_esp32e\n", ""), "id"),
        (("      link: usb\n", "      link: usb\n      wires: 4\n"), "wires"),
    ],
)
def test_a_wrong_board_block_is_refused_in_plain_words(
    change: tuple[str, str], message: str
) -> None:
    old, new = change
    board = BENCH.replace(old, new)
    assert board != BENCH
    with pytest.raises(HardwareProfileError, match=message):
        load_profile_text(PROFILE.format(board=board))


def test_a_channel_listed_twice_on_the_board_is_refused() -> None:
    board = BENCH + "        - ch: 0\n          pins: {step: 25}\n"
    with pytest.raises(HardwareProfileError, match="listed twice"):
        load_profile_text(PROFILE.format(board=board))
