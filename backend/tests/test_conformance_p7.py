"""Phase 7's conformance checks (``p7.*``) against FakeDevice, the reference.

As its own process over a pseudo-terminal, as the conformance tool starts it:
``--phase7 --encoder-only 2 --servo 3`` on 4 channels (``--plant`` too, for the
live gains), in v0 and bin1. The same checks run against the firmware's
``native_device`` in test_firmware_p7.py. On a device without the Phase 7
features every ``p7.*`` check is skipped, and every older check still passes
on a ``--phase7`` device.
"""

from __future__ import annotations

import sys

import pytest

from robotic_simulator.conformance.checks import CHECKS, Check
from robotic_simulator.conformance.runner import run_check
from robotic_simulator.conformance.targets import (
    FAKE_COMMAND,
    MOTION_TYPES,
    MotionGuard,
    MotionRefused,
    SpawnTarget,
)
from robotic_simulator.hardware.protocol import messages as m
from robotic_simulator.hardware.protocol.json0 import encode

pytestmark = pytest.mark.skipif(
    sys.platform == "win32", reason="pseudo-terminals need Linux or macOS"
)

FLAGS = ["--phase7", "--plant", "--encoder-only", "2", "--servo", "3"]
P7_CHECKS = [c for c in CHECKS if c.id.startswith("p7.")]


def test_there_is_a_check_for_each_phase7_part() -> None:
    assert {c.id for c in P7_CHECKS} == {
        "p7.capabilities",
        "p7.get_gains",
        "p7.no_motor",
        "p7.test_move",
        "p7.servo",
        "p7.dual_encoder",
    }


@pytest.mark.parametrize("encoding", ["json0", "bin1"])
@pytest.mark.parametrize("check", P7_CHECKS, ids=lambda c: c.id)
async def test_p7_checks_pass_on_fake_device(check: Check, encoding: str) -> None:
    target = SpawnTarget([*FAKE_COMMAND, *FLAGS], "pty", channels=4, kind="fake")
    result = await run_check(check, target, allow_motion=True, encoding=encoding)
    assert result.result == "pass", f"{result.id}: {result.message}"


@pytest.mark.parametrize("check", P7_CHECKS, ids=lambda c: c.id)
async def test_p7_checks_skip_on_a_phase6_device(check: Check) -> None:
    result = await run_check(check, SpawnTarget.fake(), allow_motion=True)
    assert result.result == "skip", f"{result.id}: {result.result} {result.message}"


@pytest.mark.parametrize(
    "check", [c for c in CHECKS if not c.id.startswith("p7.")], ids=lambda c: c.id
)
async def test_older_checks_still_pass_on_a_phase7_device(check: Check) -> None:
    target = SpawnTarget([*FAKE_COMMAND, "--phase7"], "pty", kind="fake")
    result = await run_check(check, target, allow_motion=True)
    assert result.result in ("pass", "skip"), f"{result.id}: {result.message}"


async def test_level_protocol_never_sends_a_test_move() -> None:
    assert "TEST_MOVE" in MOTION_TYPES

    class Sink:
        closed = False

        async def write(self, data: bytes) -> None:
            raise AssertionError("written")

    guard = MotionGuard(Sink(), allow_motion=False, sent=[])  # type: ignore[arg-type]
    line = encode(m.TestMove(s=1, ch=0, travel=0.1, duty=0.1, timeout_ms=100))
    with pytest.raises(MotionRefused):
        await guard.write(line)
