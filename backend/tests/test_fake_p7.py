"""FakeDevice's Phase 7 behaviour: joint encoders, gear error and backlash, the
miswired scenario, RC servos, encoder-only channels, GET_GAINS and TEST_MOVE.

In-process over a loopback link with a ``DeviceClient``. The conformance
checks (``p7.*``) run against it as a process in test_conformance_p7.py.
"""

from __future__ import annotations

import asyncio
import contextlib
import math
from collections.abc import AsyncIterator
from typing import Any

import pytest

from robotic_simulator.conformance.hosts import RawHost
from robotic_simulator.hardware.devices.client import DeviceClient, Nacked
from robotic_simulator.hardware.devices.fake import (
    MISWIRED,
    FakeDevice,
    Wiring,
    _parse,
    device_options,
    run_command,
    start_fake_device,
)
from robotic_simulator.hardware.protocol import messages as m

LIMITS = m.JointLimits(min=-3.0, max=3.0, vel=6.0, acc=60.0)
ENC2 = {"type": "as5600", "ratio": 5.0}


@contextlib.asynccontextmanager
async def fake(**options: Any) -> AsyncIterator[tuple[DeviceClient, FakeDevice]]:
    transport, device = await start_fake_device(**options)
    client = DeviceClient(transport, bin1=False)
    try:
        await client.connect()
        yield client, device
    finally:
        await client.close()
        await device.close()


async def nack(code: str, request: Any) -> None:
    with pytest.raises(Nacked) as err:
        await request
    assert err.value.code == code, err.value


async def configure(client: DeviceClient, ch: int, motor: str, encoder: str, **fields: Any) -> None:
    await client.request(
        m.ConfigureJoint,
        ch=ch,
        motor={"type": motor, **fields.pop("motor_extra", {})},
        encoder={"type": encoder, **fields.pop("encoder_extra", {})},
        limits=fields.pop("limits", LIMITS),
        **fields,
    )


async def until(condition: Any, timeout: float = 2.0) -> None:
    deadline = asyncio.get_running_loop().time() + timeout
    while not await condition():
        assert asyncio.get_running_loop().time() < deadline, "condition not met in time"
        await asyncio.sleep(0.01)


# ---------------------------------------------------------------------------
# A Phase 6 device stays as it was
async def test_without_phase7_nothing_changes() -> None:
    async with fake(channels=2) as (client, device):
        assert client.info is not None
        caps = client.info.capabilities
        assert caps.features == ["set_zero"]
        assert all(row.encoder2 is None and "pos2" not in row.telemetry for row in caps.channels)
        await nack("UNKNOWN_TYPE", client.request(m.GetGains, ch=0))
        await nack(
            "UNKNOWN_TYPE",
            client.request(m.TestMove, ch=0, travel=0.1, duty=0.1, timeout_ms=100),
        )
        await nack(
            "CONFIG", configure(client, 0, "stepper_closed_loop", "quadrature", encoder2=ENC2)
        )
        await nack(
            "CONFIG",
            configure(client, 0, "stepper_closed_loop", "quadrature", test_move_max=0.1),
        )
        await nack("CONFIG", client.request(m.SetTelemetry, rate_hz=50, fields=["pos", "pos2"]))
        assert device.phase7 is False


async def test_phase7_lists_its_features_encoder2_and_pos2() -> None:
    async with fake(channels=2, phase7=True) as (client, _):
        assert client.info is not None
        caps = client.info.capabilities
        assert set(caps.features) == {"set_zero", "dual_encoder", "get_gains", "test_move"}
        for row in caps.channels:
            assert row.encoder2 == ["quadrature", "as5047_spi", "as5600"]
            assert "pos2" in row.telemetry
            assert {"stepper_open_loop", "dc"} <= set(row.motor)


# ---------------------------------------------------------------------------
# Joint encoder
async def test_pos2_is_pos_without_a_joint_encoder_and_the_joint_with_one() -> None:
    async with fake(channels=1, phase7=True) as (client, device):
        c = device.channels[0]
        await configure(client, 0, "stepper_closed_loop", "quadrature")
        device.turn(0, 0.5)
        assert c.pos2 == c.pos == pytest.approx(0.5)
        await configure(client, 0, "stepper_closed_loop", "quadrature", encoder2=ENC2)
        assert c.pos2 == pytest.approx(c.pos)  # they start out agreeing
        device.turn(0, 1.0)
        assert c.pos2 - c.pos == pytest.approx(0.0, abs=1e-9)
        await client.request(m.SetZero, ch=0, pos=0.25)
        assert c.pos == pytest.approx(0.25) and c.pos2 == pytest.approx(0.25)


async def test_a_gear_error_shows_as_a_ratio_between_pos_and_pos2() -> None:
    async with fake(channels=1, gear_error=0.04) as (client, device):
        c = device.channels[0]
        await configure(client, 0, "stepper_closed_loop", "quadrature", encoder2=ENC2)
        device.turn(0, 1.04)
        assert c.pos == pytest.approx(1.04) and c.pos2 == pytest.approx(1.0)
        # The ratio corrected (calibration): pos2 now reads like pos.
        await configure(
            client, 0, "stepper_closed_loop", "quadrature", encoder2={**ENC2, "ratio": 5.2}
        )
        device.turn(0, 1.04)
        assert c.pos2 - c.pos == pytest.approx(0.0, abs=1e-9)


async def test_backlash_is_play_between_the_motor_and_the_joint() -> None:
    play = math.radians(2)
    async with fake(channels=1, backlash=play) as (client, device):
        c = device.channels[0]
        await configure(client, 0, "stepper_closed_loop", "quadrature", encoder2=ENC2)
        device.turn(0, 1.0)
        forward = c.pos - c.pos2
        device.turn(0, -0.5)
        back = c.pos - c.pos2
        assert forward == pytest.approx(play * 5 / 2) and back == pytest.approx(-play * 5 / 2)


async def test_pid_source_joint_follows_the_joint_encoder() -> None:
    async with fake(channels=1, gear_error=0.04) as (client, device):
        c = device.channels[0]
        await nack(
            "CONFIG",
            configure(client, 0, "stepper_closed_loop", "quadrature", pid_source="joint"),
        )
        await configure(
            client, 0, "stepper_closed_loop", "quadrature", encoder2=ENC2, pid_source="joint"
        )
        await client.request(m.Enable, ch=0)
        await client.request(m.SetPosition, ch=0, pos=1.0)

        async def arrived() -> bool:
            fb = await client.request(m.GetFeedback, ch=0)
            return abs(fb.pos - 1.0) < 1e-3

        await until(arrived)
        assert c.pos2 == pytest.approx(1.04, abs=2e-3)  # the motor went further


@pytest.mark.parametrize(
    "encoder2",
    [
        {"type": "resolver"},
        {"type": "as5600", "ratio": 0},
        {"type": "as5600", "ratio": "5"},
        {"type": "as5600", "invert": 1},
        {"type": "as5600", "cpr": 0},
        {"type": "as5600", "colour": "red"},
        {"ratio": 5.0},
    ],
)
async def test_bad_encoder2_settings_are_config(encoder2: dict[str, Any]) -> None:
    async with fake(channels=1, phase7=True) as (client, _):
        await nack(
            "CONFIG",
            configure(client, 0, "stepper_closed_loop", "quadrature", encoder2=encoder2),
        )


async def test_telemetry_carries_pos2() -> None:
    async with fake(channels=2, phase7=True) as (client, device):
        rows: list[list[float]] = []
        client.on_telemetry = lambda t: rows.extend(t.d)
        await configure(client, 1, "stepper_closed_loop", "quadrature", encoder2=ENC2)
        device.turn(1, 0.7)
        await client.request(m.SetTelemetry, rate_hz=100, fields=["pos", "pos2"])
        await asyncio.sleep(0.1)
        assert rows and rows[-1] == pytest.approx([0.7, 0.7])


# ---------------------------------------------------------------------------
# The miswired scenario
async def miswired_test_moves(client: DeviceClient, travel: float) -> list[m.TestMoveDone]:
    kinds = {
        0: ("stepper_open_loop", "step_count"),
        1: ("stepper_closed_loop", "quadrature"),
        2: ("stepper_closed_loop", "quadrature"),
        3: ("dc", "quadrature"),
    }
    results = []
    for ch, (motor, encoder) in kinds.items():
        await configure(client, ch, motor, encoder, encoder2=ENC2, test_move_max=0.3)
        results.append(await client.test_move(ch, travel, 0.3, 2000))
    return results


async def test_the_miswired_device_shows_each_wiring_fault_in_a_test_move() -> None:
    async with fake(channels=4, miswired=True) as (client, _):
        stepper, belt, joint, dc = await miswired_test_moves(client, 0.2)
        for done in (stepper, belt, joint, dc):
            assert done.end == "travel" and done.moved2 is not None, done
        # ch0: the stepper turns backwards; its step count says forwards.
        assert stepper.moved > 0 > stepper.moved2  # type: ignore[operator]
        # ch1: a 5.2:1 belt configured as 5:1: the joint moves 1/1.04 of what it should.
        assert belt.moved2 / belt.moved == pytest.approx(1 / 1.04, rel=1e-3)  # type: ignore[operator]
        # ch2: the joint encoder counts backwards.
        assert joint.moved > 0 > joint.moved2  # type: ignore[operator]
        assert joint.moved2 == pytest.approx(-joint.moved, rel=1e-3)
        # ch3: the DC motor's own encoder counts backwards; the joint is right.
        assert dc.moved < 0 < dc.moved2  # type: ignore[operator]


async def test_the_miswired_dc_motor_runs_away_and_inverting_its_encoder_fixes_it() -> None:
    async with fake(channels=4, miswired=True) as (client, device):
        faults: list[m.Fault] = []
        client.on_fault = faults.append
        await configure(client, 3, "dc", "quadrature")
        await client.request(m.Enable, ch=3)
        await client.request(m.SetPosition, ch=3, pos=0.5)
        await until(lambda: asyncio.sleep(0, bool(faults)))
        assert faults[0].ch == 3 and faults[0].code in ("LIMIT", "FOLLOWING_ERROR")
        await client.request(m.Disable, ch=3)  # LIMIT's action is decel: still enabled
        await client.request(m.ClearFault, ch=3)
        faults.clear()
        await configure(client, 3, "dc", "quadrature", encoder_extra={"invert": True})
        await asyncio.sleep(0.3)  # it coasts to a stop
        await client.request(m.SetZero, ch=3, pos=0.0)  # it ran a long way
        await client.request(m.Enable, ch=3)
        await client.request(m.SetPosition, ch=3, pos=0.5)

        async def arrived() -> bool:
            return abs(device.channels[3].pos - 0.5) < 5e-3

        await until(arrived)
        assert faults == []


async def test_motor_invert_fixes_the_reversed_stepper() -> None:
    async with fake(channels=4, miswired=True) as (client, _):
        await configure(
            client,
            0,
            "stepper_open_loop",
            "step_count",
            motor_extra={"invert": True},
            encoder2=ENC2,
            test_move_max=0.3,
        )
        done = await client.test_move(0, 0.2, 0.3, 2000)
        assert done.moved2 == pytest.approx(done.moved, rel=1e-3)


def test_miswired_needs_four_channels_and_is_deterministic() -> None:
    with pytest.raises(ValueError, match="4 channels"):
        FakeDevice(object(), channels=2, miswired=True)  # type: ignore[arg-type]
    assert set(MISWIRED) == {0, 1, 2, 3}
    assert MISWIRED[1] == Wiring(gear_error=0.04)


# ---------------------------------------------------------------------------
# TEST_MOVE
async def test_test_move_is_refused_unless_safe() -> None:
    async with fake(channels=2, phase7=True) as (client, device):
        req = {"ch": 0, "travel": 0.1, "duty": 0.2, "timeout_ms": 500}
        await configure(client, 0, "stepper_closed_loop", "quadrature")
        await nack("CONFIG", client.request(m.TestMove, **req))  # no test_move_max
        await configure(client, 0, "stepper_closed_loop", "quadrature", test_move_max=0.15)
        await nack("LIMIT", client.request(m.TestMove, **{**req, "travel": -0.2}))
        await nack("CONFIG", client.request(m.TestMove, **{**req, "ch": 5}))
        await client.request(m.Enable, ch=0)
        await nack("CONFIG", client.request(m.TestMove, **req))  # enabled
        await client.request(m.Disable, ch=0)
        device.inject_fault("ENCODER", 0)
        await nack("ENCODER", client.request(m.TestMove, **req))
        await client.request(m.ClearFault)
        device.set_estop(True)
        await nack("ESTOP", client.request(m.TestMove, **req))
        device.set_estop(False)


async def test_a_running_test_move_refuses_everything_else_on_its_channel() -> None:
    async with fake(channels=1, phase7=True) as (client, device):
        await configure(client, 0, "stepper_closed_loop", "quadrature", test_move_max=0.2)
        await client.request(m.TestMove, ch=0, travel=0.2, duty=0.01, timeout_ms=2000)
        assert (await client.status()).channels[0].enabled  # the watchdog covers it
        await nack("CONFIG", client.request(m.Enable, ch=0))
        await nack("CONFIG", client.request(m.SetPosition, ch=0, pos=0.0))
        await nack("CONFIG", configure(client, 0, "stepper_closed_loop", "quadrature"))
        await nack("CONFIG", client.request(m.TestMove, ch=0, travel=0.1, duty=0.1, timeout_ms=100))
        await client.request(m.Disable, ch=0)
        assert device.channels[0].test is None


@pytest.mark.parametrize("how", ["stop", "disable", "estop", "fault"])
async def test_a_test_move_ends_stopped_on_stop_disable_estop_fault_and_watchdog(
    how: str,
) -> None:
    async with fake(channels=1, phase7=True, watchdog_ms=100) as (client, device):
        ended: list[m.TestMoveDone] = []
        client.on_test_move_done = ended.append
        await configure(client, 0, "stepper_closed_loop", "quadrature", test_move_max=0.2)
        await client.request(m.TestMove, ch=0, travel=0.2, duty=0.01, timeout_ms=2000)
        await asyncio.sleep(0.03)
        if how == "stop":
            await client.stop(0, "hold")
        elif how == "disable":
            await client.request(m.Disable)
        elif how == "estop":
            device.set_estop(True)
        else:
            device.inject_fault("OVERTEMP", 0)
        await until(lambda: asyncio.sleep(0, bool(ended)), 1.0)
        assert [d.end for d in ended] == ["stopped"]
        assert not device.channels[0].enabled
        await asyncio.sleep(0.05)
        assert len(ended) == 1  # sent once


async def test_the_watchdog_ends_a_test_move() -> None:
    transport, device = await start_fake_device(channels=1, phase7=True, watchdog_ms=100)
    host = RawHost(transport, 100)  # no heartbeats
    try:
        await host.request(m.Hello, host="test", protocols=[0])
        await host.expect_ack(
            m.ConfigureJoint,
            ch=0,
            motor={"type": "dc"},
            encoder={"type": "quadrature"},
            limits=LIMITS,
            test_move_max=0.2,
        )
        await host.expect_ack(m.TestMove, ch=0, travel=0.2, duty=0.01, timeout_ms=2000)
        _, done = await host.wait(lambda msg: msg.t == "TEST_MOVE_DONE", timeout=1.0)
        assert isinstance(done, m.TestMoveDone) and done.end == "stopped", done
        assert 50 <= done.ms <= 300, done
        assert [f.code for f in host.of_type("FAULT")] == ["WATCHDOG"]  # type: ignore[attr-defined]
        assert device.channels[0].fault == "WATCHDOG"
    finally:
        await host.close()
        await device.close()


async def test_a_test_move_ends_by_timeout_and_never_passes_its_travel() -> None:
    async with fake(channels=1, phase7=True) as (client, device):
        await configure(client, 0, "stepper_closed_loop", "quadrature", test_move_max=0.2)
        done = await client.test_move(0, -0.2, 0.01, 50)
        assert done.end == "timeout" and 45 <= done.ms <= 60 and -0.2 < done.moved < 0
        done = await client.test_move(0, 0.2, 0.3, 2000)
        assert done.end == "travel" and 0.2 <= done.moved <= 0.2 + 6.0 * 0.3 * 0.001 + 1e-9
        assert not device.channels[0].enabled


async def test_stop_discards_a_queued_test_move() -> None:
    async with fake(channels=1, phase7=True) as (_, device):
        await asyncio.sleep(0)
        device._inbox.append(m.TestMove(s=999, ch=0, travel=0.1, duty=0.1, timeout_ms=100))
        device._handle(m.Stop(s=1000, mode="disable"))
        assert not device._inbox and device.channels[0].test is None


# ---------------------------------------------------------------------------
# GET_GAINS
async def test_get_gains_reads_the_gains_in_use() -> None:
    async with fake(channels=2, phase7=True, plant=True) as (client, _):
        gains = await client.get_gains(0)
        assert gains == {"kp": 2.7, "ki": 2.0, "kd": 0.067, "i_max": 0.2}
        await client.request(
            m.ConfigureJoint,
            ch=1,
            motor={},
            encoder={},
            limits=LIMITS,
            pid=m.PidGains(kp=1.0, ki=0.5, kd=0.0),
        )
        assert await client.get_gains(1) == {"kp": 1.0, "ki": 0.5, "kd": 0.0}  # no i_max: no bound
        assert client.gains[1]["i_max"] == math.inf
        await nack("CONFIG", client.request(m.GetGains, ch=7))


async def test_get_gains_on_a_channel_without_gains_is_invalid() -> None:
    async with fake(channels=1, phase7=True) as (client, _):
        await nack("INVALID", client.request(m.GetGains, ch=0))


# ---------------------------------------------------------------------------
# RC servo and encoder-only channels
SERVO = {"min_us": 1000, "max_us": 2000, "range": math.pi, "park": 0.4}


async def test_a_servo_parks_on_enable_and_follows_its_trajectory() -> None:
    async with fake(channels=2, servo=[1]) as (client, device):
        assert client.info is not None
        row = client.info.capabilities.channels[1]
        assert row.motor == ["rc_servo"] and row.encoder == ["commanded"] and row.gains is None
        await configure(client, 1, "rc_servo", "commanded", motor_extra=SERVO)
        assert device.channels[1].pos == 0.0  # no pulses yet
        await client.request(m.Enable, ch=1)
        assert (await client.request(m.GetFeedback, ch=1)).pos == pytest.approx(0.4)
        await client.request(m.SetPosition, ch=1, pos=-1.0)

        async def arrived() -> bool:
            return (await client.request(m.GetFeedback, ch=1)).pos == pytest.approx(-1.0)

        await until(arrived)
        assert (await client.status()).channels[1].fault is None
        await client.request(m.Disable, ch=1)
        await nack(
            "NOT_SUPPORTED",
            client.request(m.TestMove, ch=1, travel=0.1, duty=0.1, timeout_ms=100),
        )
        await nack(
            "NOT_SUPPORTED",
            configure(client, 1, "rc_servo", "commanded", encoder2=ENC2, pid_source="joint"),
        )


@pytest.mark.parametrize(
    "motor",
    [
        {"park": 2.0},
        {"min_us": 2000, "max_us": 1000},
        {"range": 0},
        {"min_us": 1000.5},
        {"trim": 3},
    ],
)
async def test_bad_servo_settings_are_config(motor: dict[str, Any]) -> None:
    async with fake(channels=1, servo=[0]) as (client, _):
        await nack(
            "CONFIG",
            configure(client, 0, "rc_servo", "commanded", motor_extra={**SERVO, **motor}),
        )


async def test_an_encoder_only_channel_measures_but_never_moves() -> None:
    async with fake(channels=2, encoder_only=[1]) as (client, device):
        assert client.info is not None
        row = client.info.capabilities.channels[1]
        assert row.motor == ["none"] and row.control == [] and row.gains is None
        await configure(client, 1, "none", "as5600", encoder2=ENC2)
        await nack("NO_MOTOR", client.request(m.Enable, ch=1))
        await nack("NO_MOTOR", client.request(m.SetPosition, ch=1, pos=0.1))
        await nack("NO_MOTOR", client.request(m.SetVelocity, ch=1, vel=0.1))
        await configure(client, 1, "none", "as5600", encoder2=ENC2, test_move_max=0.2)
        await nack(
            "NO_MOTOR",
            client.request(m.TestMove, ch=1, travel=0.1, duty=0.1, timeout_ms=100),
        )
        await client.request(m.Enable)  # every channel with a motor
        status = await client.status()
        assert [c.enabled for c in status.channels] == [True, False]
        # SET_TELEMETRY for every channel: an encoder-only one doesn't refuse it.
        await client.request(m.SetTelemetry, rate_hz=50, fields=["pos", "err"])
        device.turn(1, 0.3)
        fb = await client.request(m.GetFeedback, ch=1)
        assert fb.pos == pytest.approx(0.3) and device.channels[1].pos2 == pytest.approx(0.3)


# ---------------------------------------------------------------------------
# Command line and hooks
def test_the_command_line_flags() -> None:
    args = _parse(
        [
            "--pty",
            "--channels",
            "6",
            "--miswired",
            "--servo",
            "4",
            "--encoder-only",
            "5",
            "--backlash",
            "1.5",
            "--gear-error",
            "0.01",
        ]
    )
    options = device_options(args)
    assert options["miswired"] is True
    assert options["servo"] == (4,) and options["encoder_only"] == (5,)
    assert options["backlash"] == pytest.approx(math.radians(1.5))
    assert options["gear_error"] == 0.01
    assert "phase7" not in device_options(_parse(["--pty"]))
    assert device_options(_parse(["--pty", "--phase7"]))["phase7"] is True


async def test_the_turn_hook() -> None:
    async with fake(channels=2, phase7=True) as (client, device):
        assert run_command(device, "turn 1 0.5") == "ok turn ch 1 0.5"
        assert device.channels[1].pos == pytest.approx(0.5)
        assert run_command(device, "turn 1 nan").startswith("error:")  # type: ignore[union-attr]
        assert run_command(device, "turn 9 1").startswith("error: no channel 9")  # type: ignore[union-attr]
        await client.request(m.Enable, ch=0)
        assert "enabled" in run_command(device, "turn 0 0.1")  # type: ignore[operator]
