"""The device conformance checks as pytest tests, for every device program we ship.

The checks themselves live in ``robotic_simulator.conformance`` (P4-T10), so
anyone can run them on a board with ``robotic-simulator conformance``. Here
every check, at both levels, runs against a device program:

- FakeDevice, the Python reference (``test_fake_device_conformance.py``);
- the firmware's PC build, ``native_device`` (``test_firmware_native.py``);

each over a pseudo-terminal and over TCP (``[pty]`` and ``[tcp]`` in the test
ids), through the same ``run_check`` the tool uses: a fresh program per
check, its stdin test hooks, motion allowed. And each in both encodings
(``[json0]``, ``[bin1]``, ADR-0020) when the program lists ``bin1``; for a
v0-only program the ``[bin1]`` runs are skipped.

The tests below the checks are about the *programs*, not about any device:
their exact identity, the wording of their stdin hooks, their command line,
and the device manager connecting to them as the UI does.

Use: subclass ``DeviceConformance`` in a ``test_*.py`` file and give it the
fixtures ``device_command`` (the program's argv, without options) and
``identity`` (what its ``HELLO_ACK`` says); override ``encodings`` (its
``HELLO_ACK`` list, ``["json0"]`` by default) when it speaks ``bin1``.
Pseudo-terminals need Linux or macOS.
"""

from __future__ import annotations

import asyncio
import signal
import subprocess
from collections.abc import AsyncIterator, Awaitable, Callable
from typing import Any

import pytest

from robotic_simulator.conformance import CHECKS, Check, SpawnTarget, run_check
from robotic_simulator.conformance.hosts import TELEMETRY_FIELDS, RawHost, until
from robotic_simulator.conformance.targets import DeviceProcess, parse_tcp_address
from robotic_simulator.hardware.devices.client import DeviceClient
from robotic_simulator.hardware.manager import (
    ConnectSpec,
    DeviceChanged,
    DeviceManager,
    FaultRaised,
    TelemetryFrame,
)
from robotic_simulator.hardware.protocol import messages as m

WATCHDOG_MS = 250
COMMANDS_HELP = (
    "commands: fault <CODE> [<ch>|all] · estop on|off · stall <ch> [on|off] · status · help"
)


class DeviceConformance:
    """Every check, and the program tests. Subclass it with ``device_command`` and ``identity``."""

    @pytest.fixture(params=["pty", "tcp"])
    def link_kind(self, request: pytest.FixtureRequest) -> str:
        return request.param

    @pytest.fixture
    def encodings(self) -> list[str]:
        """What the program lists in ``HELLO_ACK``: v0 only, unless a subclass says more."""
        return ["json0"]

    @pytest.fixture(params=["json0", "bin1"])
    def encoding(self, request: pytest.FixtureRequest, encodings: list[str]) -> str:
        if request.param not in encodings:
            pytest.skip(f"this program doesn't speak {request.param}")
        return request.param

    @pytest.fixture
    def target(self, device_command: list[str], link_kind: str) -> SpawnTarget:
        return SpawnTarget(device_command, link_kind, channels=2, watchdog_ms=WATCHDOG_MS)

    @pytest.fixture
    async def start_device(
        self, target: SpawnTarget
    ) -> AsyncIterator[Callable[..., Awaitable[DeviceProcess]]]:
        """Start the program: ``await start_device(channels=2, watchdog_ms=250)``."""
        started: list[DeviceProcess] = []

        async def start(channels: int = 2, watchdog_ms: int = WATCHDOG_MS) -> DeviceProcess:
            device = await target.start(channels=channels, watchdog_ms=watchdog_ms)
            assert isinstance(device, DeviceProcess)
            started.append(device)
            return device

        yield start
        for device in started:
            await device.stop()

    @pytest.fixture
    async def device(self, start_device) -> DeviceProcess:
        return await start_device()

    # ----------------------------------------------------------------------
    # The checks of robotic_simulator.conformance, every one, both levels. The
    # Phase 7 checks (p7.*) skip on these Phase 6 programs: test_conformance_p7.py
    # and test_firmware_p7.py run them with the Phase 7 options.
    @pytest.mark.parametrize(
        "check", [c for c in CHECKS if not c.id.startswith("p7.")], ids=lambda c: c.id
    )
    async def test_check(self, check: Check, target: SpawnTarget, encoding: str) -> None:
        result = await run_check(check, target, allow_motion=True, encoding=encoding)
        assert result.result == "pass", f"{check.id}: {check.title}\n{result.message}"

    # ----------------------------------------------------------------------
    # The programs
    async def test_identity_and_capabilities(
        self, device: DeviceProcess, identity: dict[str, str], encodings: list[str]
    ) -> None:
        client = DeviceClient(await device.open())
        try:
            info = await client.connect()
            assert not await client.negotiate_encoding()
            assert client.encoding == ("bin1" if "bin1" in encodings else "json0")
        finally:
            await client.close()
        hello, caps = info.hello, info.capabilities
        assert (hello.protocol, hello.channels, hello.encodings) == (0, 2, encodings)
        assert {k: getattr(hello, k) for k in identity} == identity
        assert hello.fw and hello.uid
        assert (caps.watchdog_ms, caps.max_telemetry_hz, caps.features) == (250, 500, ["set_zero"])
        assert [c.model_dump(exclude_none=True) for c in caps.channels] == [
            {
                "ch": ch,
                "motor": ["stepper_closed_loop"],
                "encoder": ["quadrature", "as5047_spi"],
                "control": ["position", "velocity"],
                "telemetry": TELEMETRY_FIELDS,
                "max_rate_hz": 1000,
            }
            for ch in (0, 1)
        ]

    async def test_the_stdin_hooks_answer_like_fake_device(self, device: DeviceProcess) -> None:
        expected = [
            ("status", "ok estop=off ch0=disabled ch1=disabled"),
            ("fault ENCODER 1", "ok fault ENCODER ch 1"),
            ("STATUS", "ok estop=off ch0=disabled ch1=disabled,ENCODER"),
            ("fault limit", "ok fault LIMIT ch 0"),
            ("stall 1", "ok stall ch 1 on"),
            ("stall 01 OFF", "ok stall ch 1 off"),
            ("stall 1 maybe", "ok stall ch 1 off"),
            ("estop on", "ok estop on"),
            ("estop off", "ok estop off"),
            ("help", f"ok {COMMANDS_HELP}"),
            ("", None),  # no reply: the next line answers the next command
            (
                "fault ESTOP",
                "error: inject_fault takes one of ('FOLLOWING_ERROR', 'ENCODER', 'LIMIT', "
                "'OVERCURRENT', 'OVERTEMP', 'UNDERVOLTAGE'); use set_estop",
            ),
            ("fault WATCHDOG all", None),  # the same error: not injectable
            ("fault ENCODER 5", "error: no channel 5: this device has 2"),
            ("fault BOGUS x", "error: no channel x: this device has 2"),
            ("stall -1", "error: no channel -1: this device has 2"),
            ("estop maybe", f"error: unknown command 'estop maybe'; {COMMANDS_HELP}"),
            ("  dance  ", f"error: unknown command 'dance'; {COMMANDS_HELP}"),
            ("status now", f"error: unknown command 'status now'; {COMMANDS_HELP}"),
            ("it's", f'error: unknown command "it\'s"; {COMMANDS_HELP}'),
        ]
        for line, reply in expected:
            if line == "":
                assert device.proc.stdin is not None
                device.proc.stdin.write("\n")
                continue
            got = await device.hook(line)
            if reply is None:
                assert got.startswith("error: inject_fault takes one of"), got
            else:
                assert got == reply, line

    async def test_the_program_outlives_stdin_and_stops_on_sigint_and_sigterm(
        self, start_device
    ) -> None:
        device = await start_device()
        assert device.proc.stdin is not None
        device.proc.stdin.close()  # it keeps serving without its hooks
        await asyncio.sleep(0.1)
        assert device.proc.poll() is None
        host = RawHost(await device.open())
        try:
            assert isinstance(await host.request(m.Hello, host="t", protocols=[0]), m.HelloAck)
        finally:
            await host.close()
        assert await device.stop(signal.SIGINT) == 130
        other = await start_device()
        assert await other.stop(signal.SIGTERM) == -signal.SIGTERM

    async def test_too_many_channels_are_refused(
        self, device_command: list[str], link_kind: str
    ) -> None:
        where = ["--pty"] if link_kind == "pty" else ["--tcp", "127.0.0.1:0"]
        result = await asyncio.to_thread(
            subprocess.run,
            [*device_command, *where, "--channels", "8"],
            capture_output=True,
            text=True,
            timeout=20,
        )
        assert result.returncode != 0 and result.stdout == ""
        assert "STATUS or TELEMETRY wouldn't fit one protocol line" in result.stderr

    async def test_a_link_option_is_required(self, device_command: list[str]) -> None:
        result = await asyncio.to_thread(
            subprocess.run, device_command, capture_output=True, text=True, timeout=20
        )
        assert result.returncode == 2 and "--pty" in result.stderr and "--tcp" in result.stderr

    async def test_the_backend_connects_through_the_device_manager(
        self, device: DeviceProcess, identity: dict[str, str], link_kind: str
    ) -> None:
        """``hw.connect`` as the UI sends it: a serial port, or ``{transport: "tcp", …}``."""
        manager = DeviceManager(status_period=0.05)
        events: list[Any] = []
        manager.attach("A", events.append)
        try:
            if link_kind == "pty":
                spec = ConnectSpec("serial", port=device.port)
                transport: dict[str, Any] = {
                    "kind": "serial",
                    "port": device.port,
                    "baud": 921_600,
                }
            else:
                host, port = parse_tcp_address(device.port)
                spec = ConnectSpec("tcp", host=host, port=port)
                transport = {"kind": "tcp", "host": host, "port": port}
            dev = await manager.connect("A", spec)
            if link_kind == "tcp":
                assert dev.client.ack_timeout == 0.3  # DEVICE_PROTOCOL.md §5, over Wi-Fi
            (connected,) = [e for e in events if isinstance(e, DeviceChanged)]
            assert connected.status == "connected"
            assert connected.transport == transport
            assert connected.info is not None and connected.capabilities is not None
            assert {k: connected.info[k] for k in identity} == identity
            assert (connected.info["protocol"], connected.info["channels"]) == (0, 2)
            assert [c["ch"] for c in connected.capabilities["channels"]] == [0, 1]
            assert connected.capabilities["watchdog_ms"] == 250
            assert connected.telemetry == tuple(TELEMETRY_FIELDS)
            assert connected.faults == {}

            await until(lambda: sum(isinstance(e, TelemetryFrame) for e in events) >= 5, 1.0)
            assert [await device.ok("fault OVERTEMP 1")] == ["ok fault OVERTEMP ch 1"]

            await until(lambda: any(isinstance(e, FaultRaised) for e in events), 1.0)
            (raised,) = [e for e in events if isinstance(e, FaultRaised)]
            assert (raised.channel, raised.code) == (1, "OVERTEMP")
            await manager.clear_fault("A", dev.id, 1)
            assert manager.device(dev.id).faults == {}
            await manager.disconnect("A", dev.id)
            assert manager.devices == {}
        finally:
            await manager.shutdown()
