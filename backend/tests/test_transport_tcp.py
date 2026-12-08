"""The TCP transport and FakeDevice over TCP (Phase 4, P4-T1, ADR-0010).

Everything runs on ``127.0.0.1``: the backend end (``TcpTransport``) connects
to a FakeDevice that listens like a Wi-Fi board, in-process
(``start_fake_tcp_device``) or as its command line (``--tcp``). The shared
conformance suite also runs over TCP (test_fake_device_conformance.py).

Acceptance (docs/PLAN-phase-4.md, Step 1): a closed port fails within 2.5 s
with a plain reason, a busy device gives ``HW_BUSY``, a client that goes away
while a channel is enabled trips the watchdog within ``watchdog_ms`` + 10 %
and the next client is accepted, the backend notices a device that goes away
within 1 s, and the loopback round trip is under 5 ms at p95.
"""

from __future__ import annotations

import asyncio
import contextlib
import json
import socket
import statistics
import subprocess
import sys
import threading
import time
from collections.abc import AsyncIterator, Iterator
from typing import Any

import pytest
from fastapi.testclient import TestClient
from pydantic import ValidationError

from robotic_simulator.api import schemas as s
from robotic_simulator.api.app import create_app
from robotic_simulator.hardware import discovery
from robotic_simulator.hardware.devices.client import DeviceClient
from robotic_simulator.hardware.devices.fake import FakeDevice, start_fake_tcp_device
from robotic_simulator.hardware.manager import (
    ConnectSpec,
    DeviceChanged,
    DeviceManager,
    HardwareError,
)
from robotic_simulator.hardware.protocol import messages as m
from robotic_simulator.hardware.protocol.json0 import Json0Decoder, Received, encode
from robotic_simulator.hardware.transports import (
    CONNECT_TIMEOUT_S,
    DEFAULT_TCP_PORT,
    ConnectTimeout,
    TcpServerTransport,
    TcpTransport,
    TransportClosed,
    TransportError,
    serve_tcp,
)
from robotic_simulator.hardware.transports import tcp as tcp_module

LOCAL = "127.0.0.1"
WATCHDOG_MS = 250
FAST = m.JointLimits(min=-3.0, max=3.0, vel=8.0, acc=80.0)
FAKE_CLI = [sys.executable, "-m", "robotic_simulator.hardware.devices.fake"]


# --------------------------------------------------------------------------
# Helpers
@pytest.fixture
async def fake_tcp() -> AsyncIterator[tuple[TcpServerTransport, FakeDevice]]:
    server, device = await start_fake_tcp_device(channels=2, watchdog_ms=WATCHDOG_MS)
    yield server, device
    await device.close()


def free_port() -> int:
    """A port nothing listens on (bound, then released)."""
    with socket.socket() as sock:
        sock.bind((LOCAL, 0))
        return sock.getsockname()[1]


async def read_until_closed(t: TcpTransport, timeout: float = 2.0) -> bytes:
    """Everything the other end sends until it closes."""
    buf = bytearray()

    async def go() -> None:
        with contextlib.suppress(TransportClosed):
            while True:
                buf.extend(await t.read())

    await asyncio.wait_for(go(), timeout)
    return bytes(buf)


class Host:
    """Protocol lines over a raw ``TcpTransport``, without DeviceClient's behaviour."""

    def __init__(self, transport: TcpTransport) -> None:
        self.transport = transport
        self.decoder = Json0Decoder("device")
        self.seq = m.SequenceCounter(1)
        self.inbox: list[m.Message] = []
        self.last_write = 0.0
        self._changed = asyncio.Event()
        self._task = asyncio.create_task(self._read())

    async def _read(self) -> None:
        with contextlib.suppress(TransportClosed):
            while True:
                for event in self.decoder.feed(await self.transport.read()):
                    if isinstance(event, Received):
                        self.inbox.append(event.message)
                        self._changed.set()

    async def request(self, cls: type[m.Message], timeout: float = 1.0, **fields: Any) -> Any:
        msg = cls(s=self.seq.next(), **fields)
        start = len(self.inbox)
        await self.transport.write(encode(msg))
        self.last_write = time.monotonic()

        async def find() -> m.Message:
            seen = start
            while True:
                for reply in self.inbox[seen:]:
                    if getattr(reply, "re", None) == msg.s:
                        return reply
                seen = len(self.inbox)
                self._changed.clear()
                await self._changed.wait()

        return await asyncio.wait_for(find(), timeout)

    async def close(self) -> None:
        await self.transport.close()
        self._task.cancel()
        with contextlib.suppress(asyncio.CancelledError):
            await self._task


# --------------------------------------------------------------------------
# The transport
async def test_connect_send_and_receive_both_ways() -> None:
    server = await serve_tcp()
    try:
        assert server.host == LOCAL and server.port > 0
        assert server.describe() == {"kind": "tcp-server", "host": LOCAL, "port": server.port}
        client = await TcpTransport.open(LOCAL, server.port)
        await server.wait_connected()
        assert client.describe() == {"kind": "tcp", "host": LOCAL, "port": server.port}
        sock = client._writer.get_extra_info("socket")
        assert sock.getsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY) != 0
        assert sock.getsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE) != 0

        lines = b"".join(f'{{"t":"X","seq":{i}}}*0000\n'.encode() for i in range(1000))
        await client.write(lines)
        got = bytearray()
        while len(got) < len(lines):
            got.extend(await asyncio.wait_for(server.read(), 2.0))
        assert bytes(got) == lines
        await server.write(lines)
        got.clear()
        while len(got) < len(lines):
            got.extend(await asyncio.wait_for(client.read(), 2.0))
        assert bytes(got) == lines

        await client.close()
        await client.close()  # idempotent
        assert client.closed
        with pytest.raises(TransportClosed):
            await client.read()
        with pytest.raises(TransportClosed):
            await client.write(b"x")
        await server.wait_connected(False)
        await server.write(b"nobody listens\n")  # lost, as on a UART without a cable
    finally:
        await server.close()
    with pytest.raises(TransportClosed):
        await server.read()


async def test_the_device_closing_is_reported_like_an_unplug() -> None:
    server = await serve_tcp()
    client = await TcpTransport.open(LOCAL, server.port)
    await server.wait_connected()
    reader = asyncio.create_task(client.read())
    await asyncio.sleep(0.01)
    await server.close()
    with pytest.raises(TransportClosed, match="closed the connection"):
        await asyncio.wait_for(reader, 1.0)
    assert client.closed


async def test_closing_wakes_a_waiting_read() -> None:
    server = await serve_tcp()
    try:
        client = await TcpTransport.open(LOCAL, server.port)
        reader = asyncio.create_task(client.read())
        await asyncio.sleep(0.01)
        await client.close()
        with pytest.raises(TransportClosed):
            await asyncio.wait_for(reader, 1.0)
    finally:
        await server.close()


async def test_a_closed_port_fails_fast_with_a_plain_reason() -> None:
    port = free_port()
    t0 = time.monotonic()
    with pytest.raises(TransportError) as err:
        await TcpTransport.open(LOCAL, port)
    assert time.monotonic() - t0 < 2.5
    assert not isinstance(err.value, ConnectTimeout)
    assert f"{LOCAL}:{port} refused the connection" in str(err.value)
    assert "is the port right?" in str(err.value)


async def test_a_device_that_never_answers_times_out_at_2_s(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """An address where nothing answers at all (no refusal): ``ConnectTimeout`` at 2 s."""

    async def never(*args: Any, **kwargs: Any) -> Any:
        await asyncio.Event().wait()

    monkeypatch.setattr(tcp_module.asyncio, "open_connection", never)
    assert CONNECT_TIMEOUT_S == 2.0
    t0 = time.monotonic()
    with pytest.raises(ConnectTimeout, match="didn't answer within 2 s") as err:
        await TcpTransport.open("192.0.2.1")  # TEST-NET-1: never contacted, open is patched
    elapsed = time.monotonic() - t0
    assert 1.9 < elapsed < 2.5, elapsed
    assert "192.0.2.1:5757" in str(err.value) and "same network" in str(err.value)


def test_connect_errors_are_explained_in_plain_words() -> None:
    explain = tcp_module._explain
    gai = socket.gaierror(socket.EAI_NONAME, "Name or service not known")
    assert "Can't find a device called 'robot.local'" in explain("robot.local", 5757, gai)
    unreachable = OSError(113, "No route to host")
    assert explain("10.0.0.9", 5757, unreachable) == (
        "Can't reach 10.0.0.9:5757: No route to host. Is the device on the same network?"
    )
    refused = ConnectionRefusedError(111, "Connection refused")
    assert explain("::1", 80, refused).startswith("[::1]:80 refused the connection")
    assert DEFAULT_TCP_PORT == 5757


async def test_a_second_client_gets_busy_and_is_closed_and_the_next_is_accepted() -> None:
    server = await serve_tcp()
    try:
        first = await TcpTransport.open(LOCAL, server.port)
        await server.wait_connected()
        second = await TcpTransport.open(LOCAL, server.port)
        await second.write(b"HELLO\n")  # unread by the device: must not reset away the busy line
        assert await read_until_closed(second) == b"# busy\n"
        assert (server.clients, server.turned_away) == (1, 1)
        await first.write(b"still here\n")  # the first client is unaffected
        assert await asyncio.wait_for(server.read(), 1.0) == b"still here\n"

        await first.close()
        await server.wait_connected(False)
        third = await TcpTransport.open(LOCAL, server.port)
        await server.wait_connected()
        await third.write(b"third\n")
        # The newline that ends whatever the first client left half-written, then the data.
        assert await asyncio.wait_for(server.read(), 1.0) == b"\n"
        assert await asyncio.wait_for(server.read(), 1.0) == b"third\n"
        assert server.clients == 2
        await third.close()
    finally:
        await server.close()


async def test_a_half_written_line_does_not_spoil_the_next_clients_first_line(
    fake_tcp: tuple[TcpServerTransport, FakeDevice],
) -> None:
    server, device = fake_tcp
    first = await TcpTransport.open(LOCAL, server.port)
    await first.write(encode(m.Heartbeat(s=1))[:10])  # cut off mid-line, then gone
    await first.close()
    await server.wait_connected(False)
    client = DeviceClient(await TcpTransport.open(LOCAL, server.port), ack_timeout=0.3)
    try:
        await client.connect()
        assert client.stats["retries"] == 0  # HELLO answered at the first try
    finally:
        await client.close()


# --------------------------------------------------------------------------
# FakeDevice over TCP
async def test_a_lost_client_trips_the_watchdog_on_time_and_the_next_client_is_accepted(
    fake_tcp: tuple[TcpServerTransport, FakeDevice],
) -> None:
    server, device = fake_tcp
    host = Host(await TcpTransport.open(LOCAL, server.port))
    assert isinstance(await host.request(m.Hello, host="t", protocols=[0]), m.HelloAck)
    assert isinstance(await host.request(m.Enable, ch=0), m.Ack)  # channel 1 stays disabled
    assert isinstance(await host.request(m.SetVelocity, ch=0, vel=2.0), m.Ack)
    last_sent = host.last_write
    await host.close()  # the link is gone: no STOP, nothing more from the host

    while device.channels[0].fault is None:
        await asyncio.sleep(0.001)
        assert time.monotonic() - last_sent < 1.0, "the watchdog didn't fire"
    elapsed = time.monotonic() - last_sent
    assert WATCHDOG_MS / 1000 <= elapsed <= WATCHDOG_MS / 1000 * 1.1, elapsed
    assert device.channels[0].fault == "WATCHDOG" and device.channels[1].fault is None
    await asyncio.sleep(0.05)
    assert abs(device.channels[0].vel) < abs(2.0)  # decelerating to a stop (stop_mode decel)

    # The next client is accepted and finds the fault latched (SAFETY.md rules 3-4).
    client = DeviceClient(await TcpTransport.open(LOCAL, server.port), ack_timeout=0.3)
    try:
        await client.connect()
        status = await client.status()
        assert status.state == "fault"
        assert [c.fault for c in status.channels] == ["WATCHDOG", None]
    finally:
        await client.close()
    assert server.clients == 2


async def test_the_backend_reports_the_device_gone_within_1_s(
    fake_tcp: tuple[TcpServerTransport, FakeDevice],
) -> None:
    server, device = fake_tcp
    manager = DeviceManager(status_period=None)
    events: list[Any] = []
    manager.attach("A", events.append)
    try:
        dev = await manager.connect("A", ConnectSpec("tcp", host=LOCAL, port=server.port))
        assert dev.transport == {"kind": "tcp", "host": LOCAL, "port": server.port}
        t0 = time.monotonic()
        await device.close()  # the device goes away (switched off, out of range)
        while manager.devices:
            await asyncio.sleep(0.001)
            assert time.monotonic() - t0 < 1.0, "the backend didn't notice"
        gone = [e for e in events if isinstance(e, DeviceChanged) and e.status == "disconnected"]
        assert len(gone) == 1 and "network connection was lost" in (gone[0].reason or "")
    finally:
        await manager.shutdown()


async def test_the_device_manager_connects_and_explains_failures(
    fake_tcp: tuple[TcpServerTransport, FakeDevice],
) -> None:
    server, device = fake_tcp
    manager = DeviceManager(status_period=None)
    other = DeviceManager(status_period=None)  # another computer
    manager.attach("A", lambda e: None)
    other.attach("B", lambda e: None)
    try:
        dev = await manager.connect("A", ConnectSpec("tcp", host=LOCAL, port=server.port))
        assert dev.client.ack_timeout == 0.3  # DEVICE_PROTOCOL.md §5, over Wi-Fi
        assert [x.message.t for x in device.received[:6]] == [
            "HELLO",
            "GET_CAPABILITIES",
            "SET_ENCODING",  # the fake offers bin1 (DEVICE_PROTOCOL.md §8)
            "STOP",
            "GET_STATUS",
            "SET_TELEMETRY",
        ]
        cases = [
            (ConnectSpec("tcp", host=LOCAL, port=server.port), "HW_BUSY", "already connected"),
            (ConnectSpec("tcp"), "BAD_MESSAGE", "needs a host"),
            (ConnectSpec("tcp", host=LOCAL, port=0), "BAD_MESSAGE", "1 to 65535"),
            (ConnectSpec("tcp", host=LOCAL, port=free_port()), "HW_NOT_CONNECTED", "refused"),
        ]
        for spec, code, words in cases:
            with pytest.raises(HardwareError) as err:
                await manager.connect("A", spec)
            assert (err.value.code, words in err.value.message) == (code, True), err.value
        assert list(manager.devices) == [dev.id]

        # Another computer, while this one is connected: the device says "# busy".
        t0 = time.monotonic()
        with pytest.raises(HardwareError) as err:
            await other.connect("B", ConnectSpec("tcp", host=LOCAL, port=server.port))
        assert time.monotonic() - t0 < 0.5
        assert err.value.code == "HW_BUSY"
        assert err.value.message == (
            f"{LOCAL}:{server.port}: another computer is connected to this device"
        )
        assert other.devices == {}
        assert manager.device(dev.id).client.link == "ok"  # the first one is unaffected

        await manager.disconnect("A", dev.id)
        await server.wait_connected(False)
        again = await other.connect("B", ConnectSpec("tcp", host=LOCAL, port=server.port))
        assert again.info is not None and again.info.hello.uid == "FAKE0001"
    finally:
        await manager.shutdown()
        await other.shutdown()


async def test_a_device_that_hangs_up_at_once_is_explained() -> None:
    """No ``# busy`` line (lost in a reset, or other firmware): a plain reason, not a hang."""

    async def hang_up(reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        writer.close()
        await writer.wait_closed()

    server = await asyncio.start_server(hang_up, LOCAL, 0)
    port = server.sockets[0].getsockname()[1]
    manager = DeviceManager(status_period=None)
    manager.attach("A", lambda e: None)
    try:
        with pytest.raises(HardwareError) as err:
            await manager.connect("A", ConnectSpec("tcp", host=LOCAL, port=port))
        assert err.value.code == "HW_NOT_CONNECTED"
        assert "closed the connection before the handshake finished" in err.value.message
        assert "another computer" in err.value.message
    finally:
        await manager.shutdown()
        server.close()
        await server.wait_closed()


async def test_a_connect_timeout_is_hw_timeout(monkeypatch: pytest.MonkeyPatch) -> None:
    async def never(host: str, port: int) -> Any:
        raise ConnectTimeout(f"{host}:{port} didn't answer within 2 s.")

    manager = DeviceManager(status_period=None, open_tcp=never)
    manager.attach("A", lambda e: None)
    with pytest.raises(HardwareError) as err:
        await manager.connect("A", ConnectSpec("tcp", host="robot.local"))
    assert err.value.code == "HW_TIMEOUT" and "robot.local:5757" in err.value.message
    await manager.shutdown()


async def test_the_loopback_round_trip_is_under_5_ms_at_p95(
    fake_tcp: tuple[TcpServerTransport, FakeDevice],
) -> None:
    """1,000 acknowledged requests. ``HEARTBEAT`` has no reply in protocol v0
    (DEVICE_PROTOCOL.md §3), so the round trip is timed with ``CLEAR_FAULT`` → ``ACK``,
    the smallest request that gets one and changes nothing here."""
    server, _ = fake_tcp
    client = DeviceClient(await TcpTransport.open(LOCAL, server.port), ack_timeout=0.3)
    try:
        await client.connect()
        times = []
        for _ in range(1000):
            client.send(m.Heartbeat)  # keeps the watchdog fed, as the client does when idle
            t0 = time.perf_counter()
            assert isinstance(await client.request(m.ClearFault), m.Ack)
            times.append(time.perf_counter() - t0)
        p95 = statistics.quantiles(times, n=20)[-1]
        assert p95 < 0.005, f"p95 {p95 * 1000:.2f} ms"
        assert client.stats["retries"] == 0
    finally:
        await client.close()


# --------------------------------------------------------------------------
# The WebSocket API
@contextlib.contextmanager
def fake_tcp_device_in_a_thread() -> Iterator[tuple[TcpServerTransport, FakeDevice]]:
    """A FakeDevice TCP server on its own event loop, like a board elsewhere on the network."""
    loop = asyncio.new_event_loop()
    thread = threading.Thread(target=loop.run_forever, name="fake-tcp-device", daemon=True)
    thread.start()
    try:
        started = asyncio.run_coroutine_threadsafe(start_fake_tcp_device(channels=2), loop)
        server, device = started.result(5)
        try:
            yield server, device
        finally:
            asyncio.run_coroutine_threadsafe(device.close(), loop).result(5)
    finally:
        loop.call_soon_threadsafe(loop.stop)
        thread.join(5)
        loop.close()


def ws_ask(ws: Any, **data: Any) -> dict[str, Any]:
    """Send a request; return the reply carrying its id (skipping streamed messages)."""
    rid = f"r{time.monotonic_ns()}"
    ws.send_json({"v": 1, "id": rid, **data})
    while True:
        msg = json.loads(ws.receive_text())
        if msg.get("re") == rid:
            return msg


def test_hw_connect_over_tcp(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(discovery, "list_ports", lambda: [])
    app = create_app(web_dir=None, hardware=DeviceManager(status_period=None))
    with (
        fake_tcp_device_in_a_thread() as (server, device),
        TestClient(app) as client,
        client.websocket_connect("/ws") as ws,
    ):
        welcome = ws_ask(ws, type="session.hello", client="test", version="0")
        assert welcome["type"] == "session.welcome"
        reply = ws_ask(ws, type="hw.connect", transport="tcp", host=LOCAL, port=server.port)
        assert reply["type"] == "hw.device", reply
        assert reply["status"] == "connected" and reply["control"] == "you"
        assert reply["transport"] == {"kind": "tcp", "host": LOCAL, "port": server.port}
        assert reply["info"]["uid"] == "FAKE0001" and reply["info"]["channels"] == 2
        assert any(x.message.t == "STOP" and x.message.mode == "disable" for x in device.received)
        # Discovery lists serial ports only: network devices are typed in (ADR-0010).
        assert ws_ask(ws, type="hw.ports.list")["ports"] == []

        bad = ws_ask(ws, type="hw.connect", transport="tcp", host="http://robot.local")
        assert (bad["type"], bad["code"]) == ("error", "BAD_MESSAGE")
        busy = ws_ask(ws, type="hw.connect", transport="tcp", host=LOCAL, port=server.port)
        assert (busy["type"], busy["code"]) == ("error", "HW_BUSY")

        gone = ws_ask(ws, type="hw.disconnect", device=reply["device"])
        assert (gone["type"], gone["status"]) == ("hw.device", "disconnected")


# --------------------------------------------------------------------------
# The schema
@pytest.mark.parametrize(
    "host",
    ["robot.local", "esp32-a1b2", "192.168.1.40", "::1", "fe80::1%eth0", "a" * 63 + ".lan."],
)
def test_hw_connect_takes_a_name_or_an_address(host: str) -> None:
    msg = s.HwConnect(transport="tcp", host=host)
    assert (msg.host, msg.port) == (host, None)  # the port defaults to 5757 in the manager


@pytest.mark.parametrize(
    "fields",
    [
        {"transport": "tcp"},
        {"transport": "tcp", "host": ""},
        {"transport": "tcp", "host": "http://robot.local"},
        {"transport": "tcp", "host": "robot.local:5757"},
        {"transport": "tcp", "host": "robot.local/ws"},
        {"transport": "tcp", "host": "-robot"},
        {"transport": "tcp", "host": "two words"},
        {"transport": "tcp", "host": ("a" * 60 + ".") * 4 + "abcdefghijklm"},  # 257 chars
        {"transport": "tcp", "host": "robot.local", "port": 0},
        {"transport": "tcp", "host": "robot.local", "port": 65536},
        {"transport": "tcp", "host": "robot.local", "port": "5757"},
        {"transport": "serial", "port": 5757},
    ],
)
def test_hw_connect_refuses_bad_hosts_and_ports(fields: dict[str, Any]) -> None:
    with pytest.raises(ValidationError):
        s.HwConnect(**fields)


# --------------------------------------------------------------------------
# The command line
async def test_the_command_line_serves_on_tcp_with_the_stdin_hooks() -> None:
    # The context manager closes the pipes, so no ResourceWarning is left behind.
    with subprocess.Popen(
        [*FAKE_CLI, "--tcp", f"{LOCAL}:0", "--channels", "2"],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    ) as proc:
        assert proc.stdin is not None and proc.stdout is not None
        try:
            line = await asyncio.wait_for(asyncio.to_thread(proc.stdout.readline), 10)
            host, _, port = line.strip().rpartition(":")
            assert host == LOCAL and int(port) > 0
            client = Host(await TcpTransport.open(host, int(port)))
            try:
                hello = await client.request(m.Hello, host="test", protocols=[0], timeout=2.0)
                assert isinstance(hello, m.HelloAck) and hello.channels == 2
                busy = await TcpTransport.open(host, int(port))
                assert await read_until_closed(busy) == b"# busy\n"
                proc.stdin.write("fault ENCODER 1\n")
                proc.stdin.flush()
                reply = await asyncio.wait_for(asyncio.to_thread(proc.stdout.readline), 5)
                assert reply.strip() == "ok fault ENCODER ch 1"
                proc.stdin.write("status\n")
                proc.stdin.flush()
                reply = await asyncio.wait_for(asyncio.to_thread(proc.stdout.readline), 5)
                assert reply.strip() == "ok estop=off ch0=disabled ch1=disabled,ENCODER"
                status = await client.request(m.GetStatus, timeout=2.0)
                assert [c.fault for c in status.channels] == [None, "ENCODER"]
            finally:
                await client.close()
        finally:
            proc.terminate()
            _, errors = proc.communicate(timeout=5)
    assert "RuntimeWarning" not in errors and f"on {line.strip()}" in errors


@pytest.mark.parametrize(
    ("args", "error"),
    [
        (["--tcp", "robot:port"], "expected [HOST:]PORT"),
        (["--tcp", "70000"], "expected [HOST:]PORT"),
        (["--pty", "--tcp", "0"], "not allowed with argument"),
    ],
)
def test_the_command_line_checks_the_tcp_address(args: list[str], error: str) -> None:
    result = subprocess.run([*FAKE_CLI, *args], capture_output=True, text=True, timeout=20)
    assert result.returncode == 2 and error in result.stderr and result.stdout == ""


def test_the_command_line_says_when_it_cannot_listen() -> None:
    with socket.socket() as taken:
        taken.bind((LOCAL, 0))
        taken.listen()
        port = taken.getsockname()[1]
        result = subprocess.run(
            [*FAKE_CLI, "--tcp", f"{LOCAL}:{port}"], capture_output=True, text=True, timeout=20
        )
    assert result.returncode == 1 and result.stdout == ""
    assert f"error: Can't listen on {LOCAL}:{port}" in result.stderr
