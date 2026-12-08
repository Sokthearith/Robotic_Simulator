"""The device conformance checks against FakeDevice, over a pseudo-terminal and over TCP.

FakeDevice runs as its command line does for the UI and the browser e2e tests:
its own process, hooks on stdin, serving on a pseudo-terminal
(``python -m robotic_simulator.hardware.devices.fake --pty``) or on TCP like a
Wi-Fi board (``--tcp 127.0.0.1:0``, ADR-0010). Every check of
``robotic_simulator.conformance`` and every program test of
``device_conformance.py`` runs over both links (``[pty]`` and ``[tcp]`` in the
test ids), as ``robotic-simulator conformance --fake`` does, and every check in
both encodings (``[json0]`` and ``[bin1]``, ADR-0020). Pseudo-terminals
need Linux or macOS.
"""

from __future__ import annotations

import sys

import pytest
from device_conformance import DeviceConformance

from robotic_simulator.conformance.targets import FAKE_COMMAND

pytestmark = pytest.mark.skipif(
    sys.platform == "win32", reason="pseudo-terminals need Linux or macOS"
)


class TestFakeDeviceConformance(DeviceConformance):
    @pytest.fixture
    def device_command(self) -> list[str]:
        return list(FAKE_COMMAND)

    @pytest.fixture
    def identity(self) -> dict[str, str]:
        return {"device": "fake-device", "board": "fake", "uid": "FAKE0001"}

    @pytest.fixture
    def encodings(self) -> list[str]:
        return ["json0", "bin1"]  # ADR-0020: every check runs in both
