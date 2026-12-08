"""The ``SET_GAINS`` checks (``gains_checks.py``) against the firmware (P5-T11).

``native_device --odrive 2``: two ODrive channels (ADR-0014) whose gains are
the simulated ODrive's own (``pos_gain``, ``vel_gain``,
``vel_integrator_gain``), changed over CAN while the channel runs. The plain
``native_device`` (simulated steppers, no ``ChannelInfo.gains``) doesn't
offer ``pid_tuning`` and must refuse ``SET_GAINS``.

Skipped when the PC build isn't there, as ``test_firmware_odrive.py``.
"""

from __future__ import annotations

import sys
from collections.abc import Awaitable, Callable

import gains_checks
import pytest
from gains_checks import GainsHost, gains_host
from test_firmware_odrive import BUILT, CONFIGURED, odrive_command

from robotic_simulator.conformance.targets import SpawnTarget

Check = Callable[[GainsHost], Awaitable[None]]

pytestmark = [
    pytest.mark.skipif(sys.platform == "win32", reason="pseudo-terminals need Linux or macOS"),
    pytest.mark.skipif(
        not BUILT and not CONFIGURED,
        reason="the firmware's PC build isn't built: pio run -e native_device -d firmware "
        "(or set ROBOSIM_FIRMWARE_BIN)",
    ),
]


@pytest.mark.parametrize("check", gains_checks.CHECKS, ids=lambda c: c.__name__)
async def test_odrive_channels(check: Check) -> None:
    device = await SpawnTarget(odrive_command(), "pty", channels=2).start()
    try:
        async with gains_host(await device.open()) as g:
            await check(g)
    finally:
        await device.stop()


async def test_simulated_steppers_dont_know_set_gains() -> None:
    device = await SpawnTarget(odrive_command()[:1], "pty", channels=2).start()
    try:
        async with gains_host(await device.open()) as g:
            await gains_checks.refused_without_pid_tuning(g)
    finally:
        await device.stop()
