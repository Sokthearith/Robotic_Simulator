"""The device conformance checks against the firmware, over a pseudo-terminal and TCP.

The firmware's PC build, ``native_device`` (firmware/src/native_device/), is
the RoboSimDevice library with simulated channels, on a pseudo-terminal
(``--pty``) or listening on TCP like a Wi-Fi board (``--tcp``, P4-T4). It
takes FakeDevice's command line, so every check of
``robotic_simulator.conformance`` and every program test of
``device_conformance.py`` runs on it unchanged, over both links, as
``robotic-simulator conformance --spawn <program>`` does. The backend connects
to it as to any serial or network board.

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
from device_conformance import DeviceConformance

REPO = Path(__file__).resolve().parents[2]
DEFAULT_BINARY = REPO / "firmware" / ".pio" / "build" / "native_device" / "program"


CONFIGURED = os.environ.get("ROBOSIM_FIRMWARE_BIN")
BINARY = Path(CONFIGURED) if CONFIGURED else DEFAULT_BINARY
BUILT = BINARY.is_file() and os.access(BINARY, os.X_OK)

pytestmark = [
    pytest.mark.skipif(sys.platform == "win32", reason="pseudo-terminals need Linux or macOS"),
    pytest.mark.skipif(
        not BUILT and not CONFIGURED,
        reason="the firmware's PC build isn't built: pio run -e native_device -d firmware "
        "(or set ROBOSIM_FIRMWARE_BIN)",
    ),
]


class TestFirmwareNativeConformance(DeviceConformance):
    @pytest.fixture
    def device_command(self) -> list[str]:
        assert BUILT, f"ROBOSIM_FIRMWARE_BIN={CONFIGURED}: no such executable"
        return [str(BINARY)]

    @pytest.fixture
    def identity(self) -> dict[str, str]:
        return {"device": "robosim-native", "board": "native-pty", "uid": "NATIVE0001"}

    @pytest.fixture
    def encodings(self) -> list[str]:
        """The firmware speaks binary protocol v1 (ROBOSIM_BIN1, on by default; P6-T13):
        every check runs in ``[json0]`` and in ``[bin1]``."""
        return ["json0", "bin1"]
