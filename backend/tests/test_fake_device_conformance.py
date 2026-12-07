"""The device conformance suite (device_conformance.py) against FakeDevice.

FakeDevice runs as its command line does for the UI and the browser e2e test
(``python -m robotic_simulator.hardware.devices.fake --pty``): its own
process on a pseudo-terminal, hooks on stdin. That is how the firmware's PC
build runs too (test_firmware_native.py), so the two runs differ only in the
program. Pseudo-terminals need Linux or macOS.
"""

from __future__ import annotations

import sys

import pytest
from device_conformance import DeviceConformance

pytestmark = pytest.mark.skipif(
    sys.platform == "win32", reason="pseudo-terminals need Linux or macOS"
)


class TestFakeDeviceConformance(DeviceConformance):
    @pytest.fixture
    def device_command(self) -> list[str]:
        return [sys.executable, "-m", "robotic_simulator.hardware.devices.fake"]

    @pytest.fixture
    def identity(self) -> dict[str, str]:
        return {"device": "fake-device", "board": "fake", "uid": "FAKE0001"}
