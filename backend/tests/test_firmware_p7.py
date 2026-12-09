"""Phase 7's device features against the firmware (``native_device --phase7``).

``native_device --phase7 --encoder-only 2 --servo 3 --channels 4``: channels 0
and 1 are simulated steppers with a joint encoder (``encoder2``, ``pos2``),
live gains (``GET_GAINS``) and ``TEST_MOVE``; channel 2 has no motor
(``none``: ``ENABLE`` is ``NACK NO_MOTOR``); channel 3 is an RC servo
(``rc_servo`` + ``commanded``). Two parts:

- the conformance checks whose id starts with ``p7.`` (``conformance/checks.py``),
  in ``json0`` and ``bin1``;
- a few direct checks of the firmware's own answers (raw protocol host).

Without flags ``native_device`` stays as before: ``test_firmware_native.py``.
Skipped when the PC build isn't there, as ``test_firmware_native.py``.
"""

from __future__ import annotations

import asyncio
import contextlib
import sys
from collections.abc import AsyncIterator

import pytest
from test_firmware_native import BINARY, BUILT, CONFIGURED

from robotic_simulator.conformance.checks import CHECKS, Check
from robotic_simulator.conformance.hosts import FAST, RawHost
from robotic_simulator.conformance.runner import run_check
from robotic_simulator.conformance.targets import Device, SpawnTarget
from robotic_simulator.hardware.protocol import messages as m

pytestmark = [
    pytest.mark.skipif(sys.platform == "win32", reason="pseudo-terminals need Linux or macOS"),
    pytest.mark.skipif(
        not BUILT and not CONFIGURED,
        reason="the firmware's PC build isn't built: pio run -e native_device -d firmware "
        "(or set ROBOSIM_FIRMWARE_BIN)",
    ),
]

FLAGS = ["--phase7", "--encoder-only", "2", "--servo", "3"]
CHANNELS = 4
P7_CHECKS = [c for c in CHECKS if c.id.startswith("p7.")]


def target() -> SpawnTarget:
    assert BUILT, f"ROBOSIM_FIRMWARE_BIN={CONFIGURED}: no such executable"
    return SpawnTarget([str(BINARY), *FLAGS], "pty", channels=CHANNELS)


# ---------------------------------------------------------------------------
# The conformance checks (main's p7.* checks)
# ---------------------------------------------------------------------------
@pytest.mark.skipif(not P7_CHECKS, reason="no p7.* conformance checks yet")
@pytest.mark.parametrize("encoding", ["json0", "bin1"])
@pytest.mark.parametrize("check", P7_CHECKS or [None], ids=lambda c: getattr(c, "id", "none"))
async def test_p7_conformance(check: Check, encoding: str) -> None:
    result = await run_check(check, target(), allow_motion=True, encoding=encoding)
    assert result.result in ("pass", "skip"), f"{result.id}: {result.message}"


# ---------------------------------------------------------------------------
# The firmware's own answers
# ---------------------------------------------------------------------------
@contextlib.asynccontextmanager
async def p7_host() -> AsyncIterator[tuple[RawHost, Device, m.Capabilities]]:
    from gains_checks import _capabilities

    device = await target().start()
    host = RawHost(await device.open())
    try:
        hello = await host.request(m.Hello, host="p7-test", protocols=[0])
        assert isinstance(hello, m.HelloAck) and hello.channels == CHANNELS, hello
        caps = await _capabilities(host, CHANNELS)
        host.start_heartbeat()
        yield host, device, caps
    finally:
        with contextlib.suppress(Exception):
            await host.send(host.make(m.Stop, mode="disable"))
        await host.close()
        await device.stop()


async def test_capabilities_describe_the_phase7_channels() -> None:
    async with p7_host() as (_, _, caps):
        assert set(caps.features) >= {"set_zero", "get_gains", "test_move", "dual_encoder"}
        assert "pid_tuning" in caps.features
        stepper, none, servo = caps.channels[0], caps.channels[2], caps.channels[3]
        assert stepper.encoder2 and "as5600" in stepper.encoder2
        assert "pos2" in stepper.telemetry
        assert none.motor == ["none"]
        assert servo.motor == ["rc_servo"] and servo.encoder == ["commanded"]


async def test_get_gains_answers_the_live_gains() -> None:
    async with p7_host() as (host, _, caps):
        reply = await host.request(m.GetGains, ch=0)
        assert isinstance(reply, m.Gains) and reply.ch == 0, reply
        assert set(reply.gains) <= set(caps.channels[0].gains or [])
        await host.expect_ack(m.SetGains, ch=0, gains={"kp": 7.5})
        reply = await host.request(m.GetGains, ch=0)
        assert reply.gains["kp"] == 7.5
        await host.expect_nack("CONFIG", m.GetGains, ch=9)


async def test_enable_an_encoder_only_channel_is_no_motor() -> None:
    async with p7_host() as (host, _, _):
        await host.expect_ack(m.ClearFault)
        await host.expect_nack("NO_MOTOR", m.Enable, ch=2)


async def test_a_test_move_is_bounded_and_reports_once() -> None:
    async with p7_host() as (host, _, caps):
        await host.expect_ack(m.ClearFault)
        support = caps.channels[0]
        await host.expect_ack(
            m.ConfigureJoint,
            ch=0,
            motor={"type": support.motor[0]},
            encoder={"type": support.encoder[0]},
            limits=FAST,
            encoder2={"type": "as5600", "ratio": 1.0},
            test_move_max=0.2,
        )
        await host.expect_nack("LIMIT", m.TestMove, ch=0, travel=0.5, duty=0.1, timeout_ms=500)
        start = len(host.inbox)
        await host.expect_ack(m.TestMove, ch=0, travel=-0.05, duty=0.3, timeout_ms=2000)
        _, done = await host.wait(lambda r: isinstance(r, m.TestMoveDone), 3.0, start)
        assert done.ch == 0 and done.end in ("travel", "timeout"), done
        assert done.ms <= 2000
        assert done.moved <= 0 and abs(done.moved) <= 0.2
        assert done.moved2 is not None
        await asyncio.sleep(0.1)
        assert len(host.of_type("TEST_MOVE_DONE", start)) == 1
        status = await host.request(m.GetStatus)
        assert not status.channels[0].enabled, "the motor stays off after a test move"


async def test_stop_ends_a_test_move() -> None:
    async with p7_host() as (host, _, caps):
        await host.expect_ack(m.ClearFault)
        support = caps.channels[1]
        await host.expect_ack(
            m.ConfigureJoint,
            ch=1,
            motor={"type": support.motor[0]},
            encoder={"type": support.encoder[0]},
            limits={"min": -100.0, "max": 100.0, "vel": 0.1, "acc": 10.0},
            test_move_max=2.0,
        )
        start = len(host.inbox)
        await host.expect_ack(m.TestMove, ch=1, travel=2.0, duty=0.05, timeout_ms=2000)
        await host.send(host.make(m.Stop, mode="disable"))
        _, done = await host.wait(lambda r: isinstance(r, m.TestMoveDone), 1.0, start)
        assert done.end == "stopped", done


async def test_turn_hook_moves_a_disabled_encoder_only_channel() -> None:
    async with p7_host() as (host, device, _):
        assert (await device.hook("turn 2 0.5")).startswith("ok")
        await host.expect_ack(m.SetTelemetry, rate_hz=50, fields=["pos"])
        start = len(host.inbox)
        _, frame = await host.wait(lambda r: isinstance(r, m.Telemetry), 1.0, start)
        assert abs(frame.d[2][0] - 0.5) < 1e-3, frame
        assert (await device.hook("turn 9 0.5")).startswith("error")
