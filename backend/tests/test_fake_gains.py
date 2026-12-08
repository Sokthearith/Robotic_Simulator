"""The ``SET_GAINS`` checks (``gains_checks.py``) against FakeDevice (P5-T4).

In-process over a loopback link, and once as its own process over a
pseudo-terminal with ``--plant``, as the UI and P5-T11's firmware test start
a device."""

from __future__ import annotations

import sys
from collections.abc import Awaitable, Callable

import gains_checks
import pytest
from gains_checks import GainsHost, gains_host

from robotic_simulator.conformance.targets import SpawnTarget
from robotic_simulator.hardware.devices.fake import start_fake_device

Check = Callable[[GainsHost], Awaitable[None]]


@pytest.mark.parametrize("check", gains_checks.CHECKS, ids=lambda c: c.__name__)
async def test_fake_device_with_a_plant(check: Check) -> None:
    transport, device = await start_fake_device(channels=2, plant=True)
    try:
        async with gains_host(transport) as g:
            await check(g)
    finally:
        await device.close()


async def test_fake_device_without_a_plant_doesnt_know_set_gains() -> None:
    transport, device = await start_fake_device(channels=2)
    try:
        async with gains_host(transport) as g:
            await gains_checks.refused_without_pid_tuning(g)
    finally:
        await device.close()


@pytest.mark.skipif(sys.platform == "win32", reason="pseudo-terminals need Linux or macOS")
async def test_the_plant_option_on_the_command_line() -> None:
    target = SpawnTarget([*SpawnTarget.fake().argv, "--plant"], "pty", channels=2)
    device = await target.start()
    try:
        async with gains_host(await device.open()) as g:
            await gains_checks.capabilities_list_gains(g)
            await gains_checks.accepted_while_enabled(g)
    finally:
        await device.stop()
