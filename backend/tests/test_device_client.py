"""DeviceClient (Phase 2, P2-T4) against a scripted device over loopback.

``ScriptedDevice`` is a minimal device side written for these tests: it
decodes host lines with the real codec, records them with arrival times and
answers from a table, or stays silent. The last section runs the client
against FakeDevice (P2-T3), the full device simulator.
"""

from __future__ import annotations

import asyncio
import time
from collections.abc import Callable
from typing import Any

import pytest

from robotic_simulator.hardware.devices.client import (
    ClientClosed,
    DeviceClient,
    DeviceError,
    MotionStopped,
    Nacked,
    ProtocolMismatch,
    RequestTimeout,
)
from robotic_simulator.hardware.devices.fake import start_fake_device
from robotic_simulator.hardware.protocol import (
    Json0Decoder,
    Message,
    Received,
    encode,
    split_capabilities,
)
from robotic_simulator.hardware.protocol.json0 import frame
from robotic_simulator.hardware.protocol.messages import (
    Ack,
    Capabilities,
    ChannelCapabilities,
    ChannelStatus,
    ClearFault,
    Enable,
    Fault,
    GetStatus,
    HelloAck,
    Nack,
    SequenceCounter,
    SetPosition,
    SetTelemetry,
    SetVelocity,
    Status,
    Telemetry,
)
from robotic_simulator.hardware.transports.loopback import LoopbackTransport, loopback_pair

WATCHDOG_MS = 240  # heartbeat every 80 ms

Reply = Callable[[Message, int], list[Message] | None]


class ScriptedDevice:
    """Answers host messages from ``replies`` (by type); ``None`` means stay silent."""

    def __init__(self, end: LoopbackTransport, *, protocol: int = 0) -> None:
        self.end = end
        self.protocol = protocol
        self.channels = 1
        self.decoder = Json0Decoder(accept="host")
        self.seq = SequenceCounter()
        self.received: list[tuple[float, Message]] = []
        self.silent: set[str] = set()
        self.replies: dict[str, Reply] = {
            "HELLO": lambda m, s: [
                HelloAck(
                    s=s,
                    re=m.s,
                    device="scripted",
                    board="test",
                    fw="0.0.1",
                    protocol=self.protocol,
                    uid="T1",
                    channels=self.channels,
                    encodings=["json0"],
                )
            ],
            "GET_CAPABILITIES": lambda m, s: [
                Capabilities(
                    s=s,
                    re=m.s,
                    watchdog_ms=WATCHDOG_MS,
                    max_telemetry_hz=500,
                    channels=[
                        ChannelCapabilities(
                            ch=0,
                            motor=["stepper"],
                            encoder=["quadrature"],
                            control=["position"],
                            telemetry=["pos", "vel"],
                            max_rate_hz=1000,
                        )
                    ],
                )
            ],
            "GET_STATUS": lambda m, s: [
                Status(
                    s=s,
                    re=m.s,
                    state="idle",
                    uptime_ms=1,
                    channels=[ChannelStatus(enabled=False, homed=False)],
                )
            ],
            "HEARTBEAT": lambda m, s: None,
        }
        self.task = asyncio.create_task(self._run())

    async def _run(self) -> None:
        try:
            while True:
                data = await self.end.read()
                for ev in self.decoder.feed(data):
                    if not isinstance(ev, Received):
                        continue
                    msg = ev.message
                    self.received.append((time.monotonic(), msg))
                    if msg.t in self.silent:
                        continue
                    answer = self.replies.get(msg.t, lambda m, s: [Ack(s=s, re=m.s)])
                    for out in answer(msg, self.seq.next()) or []:
                        await self.end.write(encode(out))
        except Exception:
            return

    async def push(self, message: Message) -> None:
        await self.end.write(encode(message))

    def types(self) -> list[str]:
        return [m.t for _, m in self.received]

    def times_of(self, t: str) -> list[float]:
        return [at for at, m in self.received if m.t == t]


@pytest.fixture
async def link() -> Any:
    host, dev = loopback_pair()
    device = ScriptedDevice(dev)
    yield host, device
    device.task.cancel()
    await host.close()


async def connected(host: LoopbackTransport, **kw: Any) -> DeviceClient:
    client = DeviceClient(host, **kw)
    await client.connect()
    return client


# ---------------------------------------------------------------------------
# Handshake
# ---------------------------------------------------------------------------
async def test_handshake_is_fast_and_learns_the_device(link: Any) -> None:
    host, device = link
    client = DeviceClient(host)
    t0 = time.perf_counter()
    info = await client.connect()
    assert time.perf_counter() - t0 < 0.05
    assert info.hello.device == "scripted"
    assert info.capabilities.watchdog_ms == WATCHDOG_MS
    assert client.heartbeat_period == pytest.approx(0.08)
    assert client.link == "ok"
    assert device.types()[:2] == ["HELLO", "GET_CAPABILITIES"]
    hello = device.received[0][1]
    assert hello.protocols == [0]  # type: ignore[attr-defined]
    await client.close()


async def test_a_device_on_another_protocol_version_is_refused_and_disconnected() -> None:
    host, dev = loopback_pair()
    device = ScriptedDevice(dev, protocol=1)
    client = DeviceClient(host)
    with pytest.raises(ProtocolMismatch, match="speaks protocol 1"):
        await client.connect()
    assert client.closed and host.closed
    device.task.cancel()


async def test_a_nack_unsupported_version_is_a_protocol_mismatch(link: Any) -> None:
    host, device = link
    device.replies["HELLO"] = lambda m, s: [Nack(s=s, re=m.s, code="UNSUPPORTED_VERSION")]
    client = DeviceClient(host)
    with pytest.raises(ProtocolMismatch, match="doesn't speak protocol 0"):
        await client.connect()
    assert client.closed


async def test_a_reply_in_another_wire_version_is_a_protocol_mismatch(link: Any) -> None:
    host, device = link

    def v1_reply(m: Message, s: int) -> None:
        line = b'{"v":1,"s":%d,"re":%d,"t":"NACK","code":"UNSUPPORTED_VERSION"}' % (s, m.s)
        asyncio.ensure_future(device.end.write(frame(line)))

    device.replies["HELLO"] = v1_reply
    client = DeviceClient(host)
    t0 = time.perf_counter()
    with pytest.raises(ProtocolMismatch, match="another protocol version"):
        await client.connect()
    assert time.perf_counter() - t0 < 0.05  # no waiting for timeouts
    assert client.closed


def six_channels(m: Message, s: int, seq: SequenceCounter) -> list[Capabilities]:
    caps = Capabilities(
        s=0,
        re=m.s,
        watchdog_ms=WATCHDOG_MS,
        max_telemetry_hz=500,
        features=["set_zero"],
        channels=[
            ChannelCapabilities(
                ch=k,
                motor=["stepper_closed_loop"],
                encoder=["quadrature", "as5047_spi"],
                control=["position", "velocity"],
                telemetry=["pos", "vel", "err", "out"],
                max_rate_hz=1000,
            )
            for k in range(6)
        ],
    )
    return split_capabilities(caps, seq)


async def test_capabilities_in_several_lines_are_merged(link: Any) -> None:
    # ADR-0009: six channels don't fit in one 512-byte line.
    host, device = link
    device.channels = 6
    device.replies["GET_CAPABILITIES"] = lambda m, s: six_channels(m, s, device.seq)
    client = await connected(host)
    caps = client.info.capabilities  # type: ignore[union-attr]
    assert [c.ch for c in caps.channels] == [0, 1, 2, 3, 4, 5]
    assert caps.more is None and caps.features == ["set_zero"]
    await client.close()


async def test_a_lost_part_is_recovered_by_the_retry(link: Any) -> None:
    # The first answer loses its last part, so the request times out and is
    # sent again with the same s. The parts of both answers then share one
    # re; the merge keeps one entry per channel.
    host, device = link
    answers: list[int] = []

    def flaky(m: Message, s: int) -> list[Capabilities]:
        parts = six_channels(m, s, device.seq)
        answers.append(len(parts))
        return parts[:-1] if len(answers) == 1 else parts

    device.channels = 6
    device.replies["GET_CAPABILITIES"] = flaky
    client = await connected(host)
    assert len(answers) == 2 and answers[0] >= 2
    caps = client.info.capabilities  # type: ignore[union-attr]
    assert [c.ch for c in caps.channels] == [0, 1, 2, 3, 4, 5]
    assert client.stats["retries"] == 1
    await client.close()


async def test_a_lost_first_part_is_noticed_and_recovered(link: Any) -> None:
    # Without the first part the rest looks complete; HELLO_ACK's channel
    # count shows it isn't, and the retry fills it in.
    host, device = link
    answers: list[int] = []

    def first_lost(m: Message, s: int) -> list[Capabilities]:
        parts = six_channels(m, s, device.seq)
        answers.append(len(parts))
        return parts[1:] if len(answers) == 1 else parts

    device.channels = 6
    device.replies["GET_CAPABILITIES"] = first_lost
    client = await connected(host)
    assert len(answers) == 2
    caps = client.info.capabilities  # type: ignore[union-attr]
    assert [c.ch for c in caps.channels] == [0, 1, 2, 3, 4, 5]
    assert caps.watchdog_ms == WATCHDOG_MS
    await client.close()


async def test_capabilities_that_disagree_with_hello_fail_the_handshake(link: Any) -> None:
    host, device = link
    device.channels = 2  # but CAPABILITIES lists six
    device.replies["GET_CAPABILITIES"] = lambda m, s: six_channels(m, s, device.seq)
    client = DeviceClient(host)
    with pytest.raises(DeviceError, match="inconsistently: .*HELLO_ACK said 2"):
        await client.connect()
    assert client.closed


async def test_each_part_restarts_the_ack_timeout(link: Any) -> None:
    # Over a slow link a long reply takes longer than one ACK timeout, but
    # no gap between its lines does (DEVICE_PROTOCOL §5): no retry.
    host, device = link

    def slow(m: Message, s: int) -> None:
        parts = six_channels(m, s, device.seq)

        async def trickle() -> None:
            for part in parts:
                await asyncio.sleep(0.06)  # 3 parts: 180 ms in all, each gap < 100 ms
                await device.push(part)

        asyncio.ensure_future(trickle())

    device.channels = 6
    device.replies["GET_CAPABILITIES"] = slow
    client = await connected(host)
    assert device.types().count("GET_CAPABILITIES") == 1
    assert client.stats["retries"] == 0 and client.stats["timeouts"] == 0
    assert client.link == "ok"
    assert len(client.info.capabilities.channels) == 6  # type: ignore[union-attr]
    await client.close()


async def test_a_part_does_not_extend_the_wait_forever(link: Any) -> None:
    # The first part arrives, then nothing: the timeout runs from that part.
    host, device = link

    def stalls(m: Message, s: int) -> list[Capabilities]:
        return six_channels(m, s, device.seq)[:1]

    device.channels = 6
    device.replies["GET_CAPABILITIES"] = stalls
    client = DeviceClient(host, retries=0)
    t0 = time.perf_counter()
    with pytest.raises(RequestTimeout):
        await client.connect()
    assert 0.08 <= time.perf_counter() - t0 <= 0.15


# ---------------------------------------------------------------------------
# Requests, timeouts, retries
# ---------------------------------------------------------------------------
async def test_requests_get_their_replies_and_nacks_raise(link: Any) -> None:
    host, device = link
    client = await connected(host)
    status = await client.status()
    assert status.state == "idle"
    device.replies["ENABLE"] = lambda m, s: [Nack(s=s, re=m.s, code="FAULT", msg="latched")]
    with pytest.raises(Nacked, match="refused ENABLE \\(FAULT\\): latched") as exc:
        await client.request(Enable)
    assert exc.value.code == "FAULT"
    assert client.rtt_ms is not None and client.rtt_ms < 50
    await client.close()


async def test_ack_timeout_fires_at_100_ms_and_non_idempotent_messages_are_not_resent(
    link: Any,
) -> None:
    host, device = link
    client = await connected(host, probe_interval=None)
    device.silent.add("ENABLE")
    t0 = time.perf_counter()
    with pytest.raises(RequestTimeout, match="ENABLE \\(tried 1 time, 100 ms each\\)"):
        await client.request(Enable)
    elapsed = time.perf_counter() - t0
    assert 0.08 <= elapsed <= 0.12
    assert device.types().count("ENABLE") == 1
    await client.close()


async def test_idempotent_messages_are_retried_exactly_twice(link: Any) -> None:
    host, device = link
    client = await connected(host, probe_interval=None)
    device.silent.add("GET_STATUS")
    t0 = time.perf_counter()
    with pytest.raises(RequestTimeout, match="tried 3 times"):
        await client.request(GetStatus)
    assert 0.24 <= time.perf_counter() - t0 <= 0.36
    sent = [m for _, m in device.received if m.t == "GET_STATUS"]
    assert len(sent) == 3
    assert len({m.s for m in sent}) == 1  # the same message, so a late reply still matches
    assert client.stats["retries"] == 2
    await client.close()


async def test_a_late_reply_to_a_retried_request_is_accepted(link: Any) -> None:
    host, device = link
    client = await connected(host, probe_interval=None)
    answered: list[int] = []

    def slow_status(m: Message, s: int) -> None:
        answered.append(m.s)
        if len(answered) == 2:  # answer the first retry
            asyncio.ensure_future(
                device.push(
                    Status(
                        s=s,
                        re=m.s,
                        state="idle",
                        uptime_ms=1,
                        channels=[ChannelStatus(enabled=False, homed=False)],
                    )
                )
            )

    device.replies["GET_STATUS"] = slow_status
    status = await client.request(GetStatus)
    assert status.state == "idle"
    assert client.link == "degraded"  # it needed a retry
    await client.close()


async def test_stop_jumps_the_queue(link: Any) -> None:
    host, device = link
    client = await connected(host, probe_interval=None)
    n_before = len(device.received)
    for k in range(50):
        client.send(SetPosition, ch=0, pos=k / 100, ack=False)
    client.send(GetStatus)
    await client.stop()
    await asyncio.sleep(0.02)
    after = device.types()[n_before:]
    # STOP first; the queued setpoints are dropped (§5), the rest still goes out.
    assert after[:2] == ["STOP", "GET_STATUS"]
    assert "SET_POSITION" not in after
    assert client.stats["dropped_by_stop"] == 50
    await client.close()


def slow_writes(host: LoopbackTransport, monkeypatch: pytest.MonkeyPatch) -> dict[str, float]:
    """Make every write on ``host`` take ``delay`` seconds, so lines really wait in the queue."""
    knob = {"delay": 0.0}
    write = host.write

    async def slow(data: bytes) -> None:
        await asyncio.sleep(knob["delay"])
        await write(data)

    monkeypatch.setattr(host, "write", slow)
    return knob


async def test_a_device_wide_stop_drops_all_queued_motion(
    link: Any, monkeypatch: pytest.MonkeyPatch
) -> None:
    host, device = link
    knob = slow_writes(host, monkeypatch)
    client = await connected(host, probe_interval=None)
    knob["delay"] = 0.01  # 10 ms a line
    n_before = len(device.received)
    motion = [
        asyncio.create_task(client.request(SetPosition, ch=0, pos=0.5)),
        asyncio.create_task(client.request(SetVelocity, ch=1, vel=1.0)),
        asyncio.create_task(client.request(Enable)),
        asyncio.create_task(client.request(Enable, ch=1)),
    ]
    status = asyncio.create_task(client.request(GetStatus))
    await asyncio.sleep(0)  # the requests are queued, in this order
    for k in range(5):
        client.send(SetPosition, ch=k % 2, pos=k / 10, ack=False)
    await asyncio.sleep(0.005)  # the writer is busy with the first line
    await client.stop()
    results = await asyncio.gather(*motion, return_exceptions=True)
    assert (await status).state == "idle"  # not motion: still sent and answered
    after = device.types()[n_before:]
    first = after.index("STOP")
    assert set(after[first:]) <= {"STOP", "GET_STATUS", "HEARTBEAT"}, after
    # Only the line the writer had already taken went out before the STOP.
    assert after[:first] == ["SET_POSITION"]
    assert isinstance(results[0], Ack)
    assert all(isinstance(r, MotionStopped) for r in results[1:]), results
    assert "STOP" in str(results[1])
    assert client.stats["dropped_by_stop"] == 3 + 5
    await client.close()


async def test_a_channel_stop_drops_only_that_channels_motion(
    link: Any, monkeypatch: pytest.MonkeyPatch
) -> None:
    host, device = link
    knob = slow_writes(host, monkeypatch)
    client = await connected(host, probe_interval=None)
    knob["delay"] = 0.01
    n_before = len(device.received)
    busy = asyncio.create_task(client.request(GetStatus))  # occupies the writer
    ch0 = asyncio.create_task(client.request(SetPosition, ch=0, pos=0.5))
    ch1 = asyncio.create_task(client.request(SetPosition, ch=1, pos=0.5))
    vel1 = asyncio.create_task(client.request(SetVelocity, ch=1, vel=1.0))
    every = asyncio.create_task(client.request(Enable))  # every channel, so channel 0 too
    await asyncio.sleep(0)  # the requests are queued, in this order
    client.send(SetVelocity, ch=0, vel=2.0, ack=False)
    client.send(SetVelocity, ch=1, vel=2.0, ack=False)
    await asyncio.sleep(0.005)
    await client.stop(ch=0)
    await busy
    assert isinstance(await ch1, Ack) and isinstance(await vel1, Ack)
    for task in (ch0, every):
        with pytest.raises(MotionStopped, match="channel 0"):
            await task
    await asyncio.sleep(0.03)  # the last setpoint (no reply) is written
    sent = [m for _, m in device.received[n_before:] if m.t != "HEARTBEAT"]
    assert [m.t for m in sent] == [
        "GET_STATUS",
        "STOP",
        "SET_POSITION",
        "SET_VELOCITY",
        "SET_VELOCITY",
    ]
    assert all(getattr(m, "ch", None) == 1 for m in sent[2:])
    assert client.stats["dropped_by_stop"] == 3
    await client.close()


async def test_a_motion_request_sent_before_a_stop_is_not_retried_after_it(
    link: Any, monkeypatch: pytest.MonkeyPatch
) -> None:
    host, device = link
    client = await connected(host, probe_interval=None)
    device.silent.add("SET_POSITION")  # lost reply: normally retried twice
    n_before = len(device.received)
    move = asyncio.create_task(client.request(SetPosition, ch=0, pos=0.5))
    await asyncio.sleep(0.02)  # sent, waiting for its ACK
    await client.stop(ch=0)
    with pytest.raises(MotionStopped, match="wasn't sent again"):
        await move
    assert device.types()[n_before:].count("SET_POSITION") == 1
    assert client.stats["retries"] == 0
    await client.close()


async def test_a_stop_for_another_channel_does_not_stop_retries(link: Any) -> None:
    host, device = link
    client = await connected(host, probe_interval=None)
    device.silent.add("SET_POSITION")
    move = asyncio.create_task(client.request(SetPosition, ch=0, pos=0.5))
    await asyncio.sleep(0.02)
    await client.stop(ch=1)
    with pytest.raises(RequestTimeout):
        await move
    assert client.stats["retries"] == 2
    await client.close()


# ---------------------------------------------------------------------------
# Heartbeat
# ---------------------------------------------------------------------------
async def test_heartbeats_every_third_of_the_watchdog_when_idle(link: Any) -> None:
    host, device = link
    client = await connected(host, probe_interval=None)
    await asyncio.sleep(1.0)
    beats = device.times_of("HEARTBEAT")
    gaps = [b - a for a, b in zip(beats, beats[1:], strict=False)]
    assert len(gaps) >= 9
    period = WATCHDOG_MS / 3000
    assert all(abs(g - period) <= 0.1 * period for g in gaps), gaps
    await client.close()


async def test_other_traffic_replaces_heartbeats(link: Any) -> None:
    host, device = link
    client = await connected(host, probe_interval=None)
    for _ in range(20):  # a setpoint every 20 ms keeps the link busy
        client.send(SetPosition, ch=0, pos=0.0, ack=False)
        await asyncio.sleep(0.02)
    assert device.times_of("HEARTBEAT") == []
    await client.close()


# ---------------------------------------------------------------------------
# Events and link state
# ---------------------------------------------------------------------------
async def test_telemetry_faults_and_debug_lines_reach_the_callbacks(link: Any) -> None:
    host, device = link
    got: dict[str, list[Any]] = {"telemetry": [], "fault": [], "debug": []}
    client = await connected(
        host,
        on_telemetry=got["telemetry"].append,
        on_fault=got["fault"].append,
        on_debug=got["debug"].append,
    )
    await device.push(Telemetry(s=50, t_us=1000, d=[[0.5, 0.1]]))
    await device.push(Fault(s=51, ch=0, code="FOLLOWING_ERROR", msg="stalled"))
    await device.end.write(b"# motor 0 warm\n")
    await asyncio.sleep(0.02)
    assert got["telemetry"][0].d == [[0.5, 0.1]]
    assert got["fault"][0].code == "FOLLOWING_ERROR"
    assert got["debug"] == ["motor 0 warm"]
    await client.close()


async def test_a_failing_callback_does_not_break_the_client(link: Any) -> None:
    host, device = link

    def boom(_: object) -> None:
        raise RuntimeError("callback bug")

    client = await connected(host, on_telemetry=boom)
    await device.push(Telemetry(s=50, t_us=1000, d=[[0.0, 0.0]]))
    assert (await client.status()).state == "idle"
    await client.close()


async def test_a_corrupt_line_degrades_the_link_for_a_while(link: Any) -> None:
    host, device = link
    states: list[str] = []
    client = await connected(host, degraded_hold=0.2, on_link=lambda s, rtt: states.append(s))
    await device.end.write(b'{"v":0,"s":1,"t":"ACK","re":1}*0000\n')  # bad CRC
    await asyncio.sleep(0.02)
    assert client.link == "degraded"
    assert client.stats["dropped_crc"] == 1
    await asyncio.sleep(0.35)
    assert client.link == "ok"
    assert states == ["ok", "degraded", "ok"]
    await client.close()


async def test_a_silent_device_is_lost_after_three_failed_requests(link: Any) -> None:
    host, device = link
    client = await connected(host, probe_interval=None, retries=0)
    device.silent.add("ENABLE")
    for _ in range(3):
        with pytest.raises(RequestTimeout):
            await client.request(Enable)
    assert client.link == "lost"
    device.silent.clear()
    await client.request(Enable)
    assert client.link == "degraded"  # recovering: timeouts in the last 2 s
    await client.close()


async def test_probes_notice_a_device_that_went_quiet(link: Any) -> None:
    host, device = link
    client = await connected(host, probe_interval=0.05, retries=0, lost_after=2)
    device.silent.add("GET_STATUS")
    await asyncio.sleep(0.5)
    assert device.types().count("GET_STATUS") >= 2
    assert client.link == "lost"
    # Every probe task is tracked until it ends, so close() can cancel it.
    assert all(not t.done() for t in client._background)
    await client.close()
    assert all(t.done() for t in client._background)


async def test_a_closed_link_fails_waiting_requests_and_is_lost(link: Any) -> None:
    host, device = link
    client = await connected(host, probe_interval=None)
    device.silent.add("CLEAR_FAULT")
    waiting = asyncio.create_task(client.request(ClearFault))
    await asyncio.sleep(0.01)
    await device.end.close()  # unplugged
    with pytest.raises(ClientClosed):
        await waiting
    await asyncio.sleep(0)
    assert client.closed and client.link == "lost"
    with pytest.raises(ClientClosed):
        await client.status()
    await client.close()  # idempotent


# ---------------------------------------------------------------------------
# Against FakeDevice (P2-T3), the reference device
# ---------------------------------------------------------------------------
@pytest.fixture
async def fake_pair(request: pytest.FixtureRequest) -> Any:
    """``(client, device, events)``: a connected client on a FakeDevice."""
    options = getattr(request, "param", {})
    host, device = await start_fake_device(**options)
    events: dict[str, list[Any]] = {"fault": [], "telemetry": []}
    client = DeviceClient(
        host, on_fault=events["fault"].append, on_telemetry=events["telemetry"].append
    )
    t0 = time.perf_counter()
    await client.connect()
    events["handshake_s"] = [time.perf_counter() - t0]
    yield client, device, events
    await client.close()
    await device.close()


@pytest.mark.parametrize(
    "fake_pair", [{"channels": n} for n in (1, 2, 6, 7)], indirect=True, ids=lambda p: str(p)
)
async def test_fake_handshake_is_fast_for_any_channel_count(fake_pair: Any) -> None:
    # 6 and 7 channels need CAPABILITIES over several lines (ADR-0009).
    client, device, events = fake_pair
    n = len(device.channels)
    assert events["handshake_s"][0] < 0.05
    assert client.info.hello.channels == n
    assert [c.ch for c in client.info.capabilities.channels] == list(range(n))


@pytest.mark.parametrize("fake_pair", [{"watchdog_ms": 150}], indirect=True)
async def test_fake_heartbeats_keep_the_watchdog_quiet(fake_pair: Any) -> None:
    client, device, events = fake_pair
    await asyncio.sleep(0.6)  # four watchdog periods with nothing but heartbeats
    assert events["fault"] == []
    assert client.link == "ok"
    beats = [x for x in device.received if x.message.t == "HEARTBEAT"]
    assert len(beats) >= 10


async def test_fake_dropped_replies_are_retried_for_idempotent_messages_only(
    fake_pair: Any,
) -> None:
    client, device, _ = fake_pair
    device.drop_replies(2, types={"GET_STATUS"})
    assert (await client.status()).state
    assert client.stats["retries"] == 2
    device.drop_replies(3, types={"GET_STATUS"})
    with pytest.raises(RequestTimeout):
        await client.status()
    n = len(device.received)
    device.drop_replies(1, types={"ENABLE"})
    with pytest.raises(RequestTimeout, match="tried 1 time"):
        await client.request(Enable, ch=0)
    assert [x.message.t for x in device.received[n:]].count("ENABLE") == 1


async def test_fake_slow_replies_time_out_at_the_ack_timeout(fake_pair: Any) -> None:
    client, device, _ = fake_pair
    device.reply_delay = 0.15
    t0 = time.perf_counter()
    with pytest.raises(RequestTimeout):
        await client.request(Enable, ch=0)
    assert 0.08 <= time.perf_counter() - t0 <= 0.12


async def test_fake_stop_reaches_the_device_first(fake_pair: Any) -> None:
    client, device, _ = fake_pair
    n = len(device.received)
    for k in range(50):
        client.send(SetPosition, ch=0, pos=k / 100, ack=False)
    await client.stop()
    assert device.received[n].message.t == "STOP"
    await asyncio.sleep(0.02)
    assert "SET_POSITION" not in [x.message.t for x in device.received[n:]]


async def test_fake_device_survives_a_line_with_an_out_of_range_s(fake_pair: Any) -> None:
    # A dropped line with a valid CRC and "s":70000 used to make FakeDevice build
    # NACK re=70000, which raised and stopped the device.
    client, device, _ = fake_pair
    for payload in (
        b'{"v":0,"s":70000,"t":"STOP"}',  # invalid
        b'{"v":1,"s":70000,"t":"STOP"}',  # version
        b'{"v":0,"s":-1,"t":"NOPE"}',  # unknown_type
    ):
        await client.transport.write(frame(payload))
    assert (await client.status()).state  # the device still answers
    assert client.stats["unmatched"] == 0  # and sent no NACK for those lines


async def test_fake_telemetry_faults_and_refusals_reach_the_client(fake_pair: Any) -> None:
    client, device, events = fake_pair
    await client.request(SetTelemetry, rate_hz=100, fields=["pos", "vel"])
    await asyncio.sleep(0.5)
    assert 45 <= len(events["telemetry"]) <= 55
    device.inject_fault("ENCODER", 0)
    await asyncio.sleep(0.02)
    assert [f.code for f in events["fault"]] == ["ENCODER"]
    with pytest.raises(Nacked) as exc:
        await client.request(Enable, ch=0)
    assert exc.value.code == "ENCODER"


async def test_fake_device_gone_means_link_lost(fake_pair: Any) -> None:
    client, device, _ = fake_pair
    await device.close()
    await asyncio.sleep(0.02)
    assert client.closed and client.link == "lost"
