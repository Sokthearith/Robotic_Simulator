"""The device conformance checks against the firmware's ODrive channel (P5-T11).

``native_device --odrive 2`` (firmware/src/native_device/) puts two
``ODriveChannel``s (ADR-0014) on a simulated CAN bus, each with a simulated
ODrive (``SimODrive``, node ids 2 and 3), as channels 0 and 1. Every check of
``robotic_simulator.conformance``, both levels, runs against it over a
pseudo-terminal and over TCP, as ``robotic-simulator conformance --spawn``
would: the same checks the owner runs on the bench in HT-10 and HT-11.
The bench's example profile (profiles/esp32_odrive_can.example.yaml) is
checked here too: it loads, and its node id is the one the firmware drives.

Build it first (PlatformIO)::

    pio run -e native_device -d firmware

The binary is ``$ROBOSIM_FIRMWARE_BIN``, else
``firmware/.pio/build/native_device/program``. When the default binary isn't
there, these tests are skipped; when ``ROBOSIM_FIRMWARE_BIN`` names a file that
isn't there, they fail (CI sets it, so a broken build can't pass as skipped).
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

import pytest

from robotic_simulator.conformance import CHECKS, Check, SpawnTarget, run_check
from robotic_simulator.hardware.devices.client import DeviceClient
from robotic_simulator.hardware.profiles import load_profile, merge_mapping
from robotic_simulator.model import load_robot

REPO = Path(__file__).resolve().parents[2]
DEFAULT_BINARY = REPO / "firmware" / ".pio" / "build" / "native_device" / "program"

CONFIGURED = os.environ.get("ROBOSIM_FIRMWARE_BIN")
BINARY = Path(CONFIGURED) if CONFIGURED else DEFAULT_BINARY
BUILT = BINARY.is_file() and os.access(BINARY, os.X_OK)

needs_firmware = pytest.mark.skipif(
    sys.platform == "win32" or (not BUILT and not CONFIGURED),
    reason="needs Linux or macOS and the firmware's PC build: "
    "pio run -e native_device -d firmware (or set ROBOSIM_FIRMWARE_BIN)",
)


def odrive_command() -> list[str]:
    assert BUILT, f"ROBOSIM_FIRMWARE_BIN={CONFIGURED}: no such executable"
    return [str(BINARY), "--odrive", "2"]


@needs_firmware
@pytest.mark.parametrize("link", ["pty", "tcp"])
@pytest.mark.parametrize("check", CHECKS, ids=lambda c: c.id)
async def test_check(check: Check, link: str) -> None:
    target = SpawnTarget(odrive_command(), link, channels=2)
    result = await run_check(check, target, allow_motion=True)
    # Phase 7 checks skip when the ODrive build doesn't list the feature
    ok = result.result == "pass" or (check.id.startswith("p7.") and result.result == "skip")
    assert ok, f"{check.id}: {check.title}\n{result.message}"


@needs_firmware
async def test_the_odrive_channels_capabilities() -> None:
    device = await SpawnTarget(odrive_command(), "pty", channels=3).start()
    try:
        client = DeviceClient(await device.open())
        try:
            info = await client.connect()
        finally:
            await client.close()
    finally:
        await device.stop()
    odrive = {
        "motor": ["odrive_can"],
        "encoder": ["odrive"],
        "control": ["position", "velocity"],
        "gains": ["pos_gain", "vel_gain", "vel_integrator_gain"],
        "max_rate_hz": 8000,
    }
    channels = info.capabilities.channels
    assert len(channels) == 3
    for c in channels[:2]:
        assert {k: getattr(c, k) for k in odrive} == odrive, c
    assert channels[2].motor != ["odrive_can"]  # channel 2 is a simulated stepper
    assert "pid_tuning" in info.capabilities.features


def test_the_bench_profile_loads() -> None:
    profile = REPO / "profiles" / "esp32_odrive_can.example.yaml"
    arm = load_robot(REPO / "robots" / "two_link_arm.yaml")
    p = load_profile(profile, arm)
    (dev,) = p.devices
    assert (dev.transport.type, dev.transport.baud) == ("serial", 921600)
    (ch,) = dev.channels
    assert ch.motor == {"type": "odrive_can", "node_id": 2}
    assert ch.encoder == {"type": "odrive"}
    assert ch.pid is None  # the ODrive's gains are its own
    r = merge_mapping(arm, p)
    assert (r.mapped, r.unmapped) == (("shoulder",), ("elbow",))
    assert r.for_joint("shoulder").mapping.gear_ratio == 100
    # The firmware's node id (board_config.h) is the profile's.
    config = (REPO / "firmware" / "src" / "esp32_odrive" / "board_config.h").read_text()
    assert "constexpr uint8_t kNodeId = 2;" in config
