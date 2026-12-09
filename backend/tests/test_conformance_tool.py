"""``robotic-simulator conformance``, the device conformance tool (P4-T10).

Phase 4 plan, Step 4 acceptance:

- ``--fake`` and ``--spawn <native_device>`` pass at both levels, over pty and TCP;
- at level ``protocol`` a recording transport shows that no ``ENABLE``,
  ``SET_POSITION``, ``SET_VELOCITY``, ``SET_ZERO`` or ``CONFIGURE_JOINT`` is
  sent; ``--level motion`` without ``--allow-motion`` exits with an error
  before connecting;
- the JSON report validates against ``docs/schema/conformance-report-0.1.json``.

The checks themselves run against every device program in
``device_conformance.py``; here it is the tool: the command line, the levels,
the guard, a board-like target (one device for the whole run, no hooks) and
the report.
"""

from __future__ import annotations

import asyncio
import io
import json
import math
import os
import random
import socket
import sys
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

import pytest

from robotic_simulator import cli as main_cli
from robotic_simulator.conformance import (
    CHECKS,
    MOTION_TYPES,
    MotionGuard,
    MotionNotAllowed,
    MotionRefused,
    Report,
    SerialTarget,
    SpawnTarget,
    TcpTarget,
    checks_for,
    run,
)
from robotic_simulator.conformance import cli as tool
from robotic_simulator.conformance.checks import REST_SPAN, REST_VEL, ZERO_TOL_MAX
from robotic_simulator.conformance.report import json_schema_text
from robotic_simulator.conformance.targets import (
    FAKE_COMMAND,
    DeviceProcess,
    message_type,
    parse_tcp_address,
)
from robotic_simulator.hardware.devices.fake import SimChannel, start_fake_tcp_device
from robotic_simulator.hardware.protocol import messages as m
from robotic_simulator.hardware.protocol.json0 import encode
from robotic_simulator.hardware.transports import loopback_pair

ROOT = Path(__file__).resolve().parents[2]
SCHEMA = ROOT / "docs" / "schema" / "conformance-report-0.1.json"
CONFIGURED = os.environ.get("ROBOSIM_FIRMWARE_BIN")
NATIVE = Path(CONFIGURED) if CONFIGURED else ROOT / "firmware/.pio/build/native_device/program"
needs_native = pytest.mark.skipif(
    not NATIVE.is_file() and not CONFIGURED,
    reason="the firmware's PC build isn't built: pio run -e native_device -d firmware",
)
pytestmark = pytest.mark.skipif(sys.platform == "win32", reason="pseudo-terminals")


def cli(*argv: str) -> tuple[int, str]:
    """Run the tool in-process; its exit code and output."""
    out = io.StringIO()
    try:
        code = tool.main(list(argv), out=out)
    except SystemExit as exc:  # argparse
        code = int(exc.code or 0)
    return code, out.getvalue()


# --------------------------------------------------------------------------
# The list of checks
def test_every_check_has_an_id_a_level_and_a_title() -> None:
    ids = [c.id for c in CHECKS]
    assert len(ids) == len(set(ids)) >= 30
    assert {c.level for c in CHECKS} == {"protocol", "motion"}
    assert all(c.title and c.title[0].isupper() for c in CHECKS)
    protocol = checks_for("protocol")
    assert protocol and all(c.level == "protocol" for c in protocol)
    assert checks_for("motion") == CHECKS  # motion includes protocol
    # what needs a device program is marked, and none of it is at level protocol but
    # the fresh-device checks (4 and 7 channels, the first-message watchdog)
    assert all(c.level == "motion" for c in CHECKS if c.hooks)


def test_list_prints_every_check() -> None:
    code, out = cli("--list")
    assert code == 0
    assert all(c.id in out for c in CHECKS)
    assert "[needs hooks]" in out and "[needs program]" in out


# --------------------------------------------------------------------------
# The guard
def test_message_types_are_read_from_good_and_broken_lines() -> None:
    assert message_type(encode(m.Enable(s=1, ch=0)).rstrip(b"\n")) == "ENABLE"
    assert message_type(b'{"v":0,"s":5,"t":"SET_POSITION","ch":0}*FFFF') == "SET_POSITION"
    assert message_type(b'{"v":0,"t":"SET_ZERO",') == "SET_ZERO"  # not JSON, still caught
    assert message_type(b"not a protocol line") == ""


async def test_the_guard_refuses_motion_at_level_protocol_and_sends_nothing() -> None:
    host, device = loopback_pair()
    sent: list[str] = []
    guard = MotionGuard(host, allow_motion=False, sent=sent)
    await guard.write(encode(m.Heartbeat(s=1)))
    for msg in (
        m.Enable(s=2),
        m.SetPosition(s=3, ch=0, pos=0.1),
        m.SetVelocity(s=4, ch=0, vel=0.1),
        m.SetZero(s=5, ch=0, pos=0.0),
    ):
        with pytest.raises(MotionRefused, match=msg.t):
            await guard.write(encode(m.Heartbeat(s=9)) + encode(msg))  # not even the heartbeat
    assert sent == ["HEARTBEAT"]
    assert await asyncio.wait_for(device.read(), 1.0) == encode(m.Heartbeat(s=1))
    allowed = MotionGuard(host, allow_motion=True, sent=sent)
    await allowed.write(encode(m.Enable(s=10)))
    assert sent == ["HEARTBEAT", "ENABLE"]


# --------------------------------------------------------------------------
# Levels
async def test_level_protocol_sends_no_motion_and_passes_on_fake_device() -> None:
    sent: list[str] = []
    report = await run(SpawnTarget.fake("pty"), "protocol", sent=sent)
    assert report.ok and report.summary.failed == 0
    # only Phase 7 checks skip: the default FakeDevice doesn't list those features
    assert all(c.result == "pass" or c.id.startswith("p7.") for c in report.checks)
    assert [c.id for c in report.checks] == [c.id for c in checks_for("protocol")]
    assert not MOTION_TYPES & set(sent), sorted(MOTION_TYPES & set(sent))
    assert {"HELLO", "GET_CAPABILITIES", "HEARTBEAT", "STOP", "SET_TELEMETRY"} <= set(sent)


async def test_level_motion_needs_allow_motion() -> None:
    with pytest.raises(MotionNotAllowed):
        await run(SpawnTarget.fake("pty"), "motion")


def test_level_motion_without_allow_motion_exits_before_connecting(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    async def never(*args: object, **kwargs: object) -> None:
        raise AssertionError("the tool opened a link")

    monkeypatch.setattr(SerialTarget, "start", never)
    code, _ = cli("--serial", "/dev/does-not-exist", "--level", "motion")
    assert code == 2


def test_the_main_command_runs_the_tool(capsys: pytest.CaptureFixture[str]) -> None:
    with pytest.raises(SystemExit) as exit_:
        main_cli.main(["conformance", "--fake", "--level", "motion"])
    assert exit_.value.code == 2
    assert "--allow-motion" in capsys.readouterr().err


@pytest.mark.parametrize(
    "argv",
    [
        [],  # no target
        ["--serial", "/dev/x", "--tcp", "h"],  # two targets
        ["--serial", "/dev/x", "--link", "tcp"],  # --link without --spawn or --fake
        ["--tcp", "robot:port"],
        ["--fake", "--check", "no.such.check"],
    ],
)
def test_usage_errors_exit_2(argv: list[str]) -> None:
    assert cli(*argv)[0] == 2


def test_tcp_addresses() -> None:
    assert parse_tcp_address("robot.local") == ("robot.local", 5757)
    assert parse_tcp_address("192.168.1.20:6000") == ("192.168.1.20", 6000)
    assert parse_tcp_address("[::1]:5757") == ("::1", 5757)
    assert parse_tcp_address("::1") == ("::1", 5757)
    assert parse_tcp_address("[fe80::1]") == ("fe80::1", 5757)
    for bad in ("robot:port", "robot:0", "", "h:70000"):
        with pytest.raises(ValueError):
            parse_tcp_address(bad)


# --------------------------------------------------------------------------
# The command line, end to end, and the report
def test_fake_passes_level_motion_and_writes_a_valid_report(tmp_path: Path) -> None:
    path = tmp_path / "report.json"
    code, out = cli("--fake", "--level", "motion", "--allow-motion", "--json", str(path))
    assert code == 0, out
    assert "SAFETY.md §3" in out  # the bench checklist comes first
    assert out.index("SAFETY.md §3") < out.index("PASS")
    assert "PASSED" in out and "Device: fake-device on fake" in out
    report = Report.model_validate_json(path.read_text())
    assert report.ok and report.level == "motion" and report.allow_motion
    assert report.target == {"kind": "fake", "command": report.target["command"], "link": "pty"}
    assert report.device is not None and report.device.uid == "FAKE0001"
    assert report.device.capabilities["watchdog_ms"] == 250
    assert [c.id for c in report.checks] == [c.id for c in CHECKS]
    assert all(
        (c.result == "pass" or c.id.startswith("p7.")) and c.seconds > 0 for c in report.checks
    )
    data = json.loads(path.read_text())
    schema = json.loads(SCHEMA.read_text())
    assert set(schema["required"]) <= set(data) <= set(schema["properties"])


def test_the_committed_json_schema_is_up_to_date() -> None:
    assert SCHEMA.read_text() == json_schema_text(), (
        "regenerate it: python -m robotic_simulator.conformance.schema "
        "> docs/schema/conformance-report-0.1.json"
    )


@needs_native
@pytest.mark.parametrize("link", ["pty", "tcp"])
@pytest.mark.parametrize("level", ["protocol", "motion"])
def test_native_device_passes_both_levels_over_both_links(level: str, link: str) -> None:
    argv = ["--spawn", str(NATIVE), "--link", link, "--level", level]
    code, out = cli(*argv, *(["--allow-motion"] if level == "motion" else []))
    assert code == 0, out
    # Phase 7 checks skip on a build without those features (they list them)
    assert "robosim-native" in out and " 0 failed," in out


def test_an_unreachable_device_fails_with_a_plain_reason(tmp_path: Path) -> None:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]  # closed again: nobody listens there
    path = tmp_path / "report.json"
    code, out = cli("--tcp", f"127.0.0.1:{port}", "--json", str(path))
    assert code == 1
    assert "couldn't reach the device" in out and "refused" in out
    report = Report.model_validate_json(path.read_text())
    assert not report.ok and report.device is None and report.checks == []


async def test_a_failing_check_fails_the_run_and_says_where() -> None:
    """A device whose handshake is slow: FakeDevice behind a 60 ms delay."""

    class SlowStart(SpawnTarget):
        async def start(self, channels=None, watchdog_ms=None):  # type: ignore[no-untyped-def]
            device = await super().start(channels, watchdog_ms)
            assert isinstance(device, DeviceProcess)
            opener = device.open

            async def slow_open():  # type: ignore[no-untyped-def]
                link = await opener()
                write = link.write

                async def delayed(data: bytes) -> None:
                    await asyncio.sleep(0.06)
                    await write(data)

                link.write = delayed  # type: ignore[method-assign]
                return link

            device.open = slow_open  # type: ignore[method-assign]
            return device

    report = await run(SlowStart(list(FAKE_COMMAND), "pty"), "protocol", only=["handshake"])
    assert not report.ok and report.summary.failed == 1
    (result,) = report.checks
    assert result.result == "fail" and "limit 50 ms" in (result.message or "")
    assert "checks.py:" in (result.message or "")


# --------------------------------------------------------------------------
# A board: one device for the whole run, no hooks
@needs_native
@pytest.mark.parametrize("link", ["pty", "tcp"])
async def test_a_board_like_device_passes_and_skips_what_needs_a_program(link: str) -> None:
    device = await DeviceProcess.start(
        [str(NATIVE), "--pty" if link == "pty" else "--tcp", *([] if link == "pty" else ["0"])],
        link,
    )
    try:
        target = (
            SerialTarget(device.port)
            if link == "pty"
            else TcpTarget(*parse_tcp_address(device.port))
        )
        for _ in range(2):  # twice: what the first run leaves behind mustn't matter
            report = await run(target, "motion", allow_motion=True)
            failed = [(c.id, c.message) for c in report.checks if c.result == "fail"]
            assert report.ok, failed
            skipped = {
                c.id for c in report.checks if c.result == "skip" and not c.id.startswith("p7.")
            }
            assert skipped == {c.id for c in CHECKS if c.hooks or c.fresh}
    finally:
        await device.stop()


# --------------------------------------------------------------------------
# A board whose joint coasts when disabled (an ODrive in IDLE): the last check
# may leave it moving, and SET_ZERO must wait for it to stop (P5-H5)
@dataclass
class CoastingChannel(SimChannel):
    """A FakeDevice channel that keeps moving after STOP disable, slowing with
    time constant ``decay_s`` (None: it never stops)."""

    coast: float = 0.0
    decay_s: float | None = 0.15

    def stop(self, mode: m.StopMode) -> None:
        if mode == "disable" and self.enabled:
            self.coast = self.vel
        super().stop(mode)

    def step(self, dt: float, following_error_limit: float) -> str | None:
        if self.enabled or self.coast == 0.0:
            return super().step(dt, following_error_limit)
        self.pos += self.coast * dt
        self.vel = self.coast
        self.sp = self.pos
        if self.decay_s is not None:
            self.coast *= math.exp(-dt / self.decay_s)
            if abs(self.coast) < 1e-4:
                self.coast = 0.0
        return None


async def coasting_set_zero(decay_s: float | None) -> tuple[Report, CoastingChannel]:
    server, device = await start_fake_tcp_device(channels=1)
    try:
        channel = CoastingChannel(0, device.channels[0].limits, decay_s=decay_s)
        channel.coast = 0.5  # rad/s: still moving from the last check
        device.channels[0] = channel
        report = await run(
            TcpTarget(server.host, server.port),
            "motion",
            allow_motion=True,
            only=["motion.set_zero"],
        )
        return report, channel
    finally:
        await device.close()


async def test_set_zero_on_a_board_waits_for_a_coasting_joint_to_stop() -> None:
    report, channel = await coasting_set_zero(decay_s=0.15)
    (result,) = report.checks
    assert result.result == "pass", result.message
    assert channel.coast == 0.0  # it waited for the joint to stop


@dataclass
class DriftingChannel(SimChannel):
    """Keeps creeping at ``creep`` rad/s after STOP disable while reporting a velocity
    of 0 (a board with no velocity estimate)."""

    creep: float = 0.3

    def step(self, dt: float, following_error_limit: float) -> str | None:
        if self.enabled:
            return super().step(dt, following_error_limit)
        self.pos += self.creep * dt
        self.sp = self.pos
        self.vel = 0.0
        return None


@dataclass
class NoisyChannel(SimChannel):
    """At rest, but its reading jitters by up to ±``jitter`` rad, like a coarse
    encoder; ``wrong`` (rad) is added to every SET_ZERO it applies."""

    jitter: float = 3e-3
    seed: int = 7
    _base: float | None = None
    _last: float | None = None

    def step(self, dt: float, following_error_limit: float) -> str | None:
        if self.enabled:
            return super().step(dt, following_error_limit)
        if self._base is None:
            self._base = self.pos
        elif self._last is not None:
            self._base += self.pos - self._last  # a SET_ZERO moved the reading
        rng = random.Random(self.seed)
        self.seed += 1
        self.pos = self._base + rng.uniform(-self.jitter, self.jitter)
        self.sp, self.vel, self._last = self.pos, 0.0, self.pos
        return None


async def set_zero_on(
    channel_for: Callable[[SimChannel], SimChannel], wrong: float = 0.0
) -> Report:
    server, device = await start_fake_tcp_device(channels=1)
    try:
        device.channels[0] = channel_for(device.channels[0])
        if wrong:
            apply = device._on_set_zero
            device._on_set_zero = lambda msg: apply(  # type: ignore[method-assign]
                m.SetZero(s=msg.s, ch=msg.ch, pos=msg.pos + wrong)
            )
        return await run(
            TcpTarget(server.host, server.port),
            "motion",
            allow_motion=True,
            only=["motion.set_zero"],
        )
    finally:
        await device.close()


async def test_a_joint_that_drifts_while_reporting_zero_velocity_is_not_at_rest() -> None:
    report = await set_zero_on(lambda c: DriftingChannel(0, c.limits))
    (result,) = report.checks
    assert result.result == "fail"
    assert "its reading drifted" in (result.message or "")
    assert "while it reported 0 rad/s" in (result.message or "")


async def test_a_noisy_channel_passes_set_zero_but_a_wrong_offset_still_fails() -> None:
    (ok,) = (await set_zero_on(lambda c: NoisyChannel(0, c.limits))).checks
    assert ok.result == "pass", ok.message
    (bad,) = (await set_zero_on(lambda c: NoisyChannel(0, c.limits), wrong=0.05)).checks
    assert bad.result == "fail"
    assert "after SET_ZERO 1.25" in (bad.message or "")
    assert ZERO_TOL_MAX < 0.05


async def test_a_joint_that_never_stops_fails_set_zero_with_a_plain_reason() -> None:
    report, _ = await coasting_set_zero(decay_s=None)
    (result,) = report.checks
    assert result.result == "fail"
    assert "channel 0 still moving 2 s after STOP disable: at 0.5 rad/s" in (result.message or "")
    assert f"below {REST_VEL:g} rad/s and within {REST_SPAN:g} rad" in (result.message or "")
