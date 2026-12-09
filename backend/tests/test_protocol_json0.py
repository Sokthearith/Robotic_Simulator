"""Device protocol v0 codec (``hardware.protocol``), Phase 2 task P2-T1.

Acceptance (Phase 2 plan, Step 1):
- CRC of ``123456789`` is 0x29B1; 10,000 random valid messages round-trip.
- Every single-bit flip in 1,000 encoded lines is detected: dropped and
  counted, never delivered.
- A 513-byte payload is rejected; a line fed in 1-byte reads decodes the same
  as a whole line.
Plus: debug lines, line ends, version and type checks, strict fields, and every
complete example line in docs/DEVICE_PROTOCOL.md.
"""

from __future__ import annotations

import json
import random
import re
import string
from collections.abc import Callable
from pathlib import Path

import pytest

from robotic_simulator.hardware.protocol import (
    DEVICE_TYPES,
    HOST_TYPES,
    MAX_PAYLOAD,
    DebugLine,
    Dropped,
    FrameTooLong,
    Json0Decoder,
    Message,
    Received,
    SequenceCounter,
    crc16_ccitt_false,
    encode,
)
from robotic_simulator.hardware.protocol import messages as m
from robotic_simulator.hardware.protocol.crc import crc16_reference
from robotic_simulator.hardware.protocol.json0 import frame, payload_of

DOC = Path(__file__).resolve().parents[2] / "docs" / "DEVICE_PROTOCOL.md"


# --------------------------------------------------------------------------
# Random valid messages, one factory per type
# --------------------------------------------------------------------------
def _f(rng: random.Random) -> float:
    return rng.choice([0.0, 1.0, -1.0, rng.uniform(-100, 100), rng.uniform(-1e-6, 1e-6), 1e9])


def _word(rng: random.Random, n: int = 8) -> str:
    return "".join(rng.choice(string.ascii_letters + string.digits + " _-.") for _ in range(n))


def _ch(rng: random.Random) -> int:
    return rng.randint(0, 7)


def _maybe(rng: random.Random, value: object) -> object:
    return value if rng.random() < 0.5 else None


def _fields(rng: random.Random) -> list[str]:
    pool = ["pos", "vel", "cur", "err", "out", "pos2"]
    return rng.sample(pool, rng.randint(1, len(pool)))


def _seq(rng: random.Random) -> int:
    return rng.choice([0, 1, 65535, rng.randrange(65536)])


FACTORIES: dict[str, Callable[[random.Random, int], Message]] = {
    "HELLO": lambda r, s: m.Hello(s=s, host=_word(r), protocols=[0]),
    "GET_CAPABILITIES": lambda r, s: m.GetCapabilities(s=s),
    "GET_STATUS": lambda r, s: m.GetStatus(s=s),
    "CONFIGURE_JOINT": lambda r, s: m.ConfigureJoint(
        s=s,
        ch=_ch(r),
        motor={"type": "stepper_closed_loop", "steps_per_rev": 200, "microsteps": 16},
        encoder={"type": "as5047_spi", "cpr": r.choice([4096, 16384])},
        limits=m.JointLimits(min=-r.uniform(0.1, 7), max=r.uniform(0.1, 7), vel=12.0, acc=60.0),
        pid=_maybe(r, m.PidGains(kp=r.uniform(0, 10), ki=0.5, kd=0.05, i_max=_maybe(r, 1.0))),
        stop_mode=r.choice(["decel", "hold", "disable"]),
    ),
    "ENABLE": lambda r, s: m.Enable(s=s, ch=_maybe(r, _ch(r))),
    "DISABLE": lambda r, s: m.Disable(s=s, ch=_maybe(r, _ch(r))),
    "SET_POSITION": lambda r, s: m.SetPosition(
        s=s, ch=_ch(r), pos=_f(r), vel_max=_maybe(r, r.uniform(0.1, 20)), ack=_maybe(r, False)
    ),
    "SET_VELOCITY": lambda r, s: m.SetVelocity(s=s, ch=_ch(r), vel=_f(r), ack=_maybe(r, True)),
    "GET_FEEDBACK": lambda r, s: m.GetFeedback(s=s, ch=_maybe(r, _ch(r))),
    "SET_TELEMETRY": lambda r, s: m.SetTelemetry(
        s=s, rate_hz=r.choice([0, 50, 100, 1000]), fields=_fields(r)
    ),
    "HEARTBEAT": lambda r, s: m.Heartbeat(s=s),
    "STOP": lambda r, s: m.Stop(
        s=s, ch=_maybe(r, _ch(r)), mode=r.choice(["decel", "hold", "disable"])
    ),
    "CLEAR_FAULT": lambda r, s: m.ClearFault(s=s, ch=_maybe(r, _ch(r))),
    "SET_ZERO": lambda r, s: m.SetZero(s=s, ch=_ch(r), pos=_f(r)),
    "SET_GAINS": lambda r, s: m.SetGains(
        s=s,
        ch=_ch(r),
        gains={k: abs(_f(r)) for k in r.sample(["kp", "ki", "kd", "i_max"], r.randint(1, 4))},
    ),
    "SET_ENCODING": lambda r, s: m.SetEncoding(s=s, encoding=r.choice(["bin1", "json0"])),
    "GET_GAINS": lambda r, s: m.GetGains(s=s, ch=_ch(r)),
    "TEST_MOVE": lambda r, s: m.TestMove(
        s=s,
        ch=_ch(r),
        travel=r.choice([-1, 1]) * r.uniform(0.01, 1.0),
        duty=r.uniform(0.01, 0.3),
        timeout_ms=r.randint(1, 2000),
    ),
    "HELLO_ACK": lambda r, s: m.HelloAck(
        s=s,
        re=_seq(r),
        device=_word(r),
        board=_word(r),
        fw="0.3.1",
        protocol=0,
        uid=_word(r, 6),
        channels=r.randint(0, 8),
        encodings=["json0"],
    ),
    "CAPABILITIES": lambda r, s: m.Capabilities(
        s=s,
        re=_seq(r),
        channels=[
            m.ChannelCapabilities(
                ch=c,
                motor=["stepper_closed_loop"],
                encoder=["quadrature"],
                control=["position", "velocity"],
                telemetry=_fields(r),
                max_rate_hz=1000,
                # a one-channel reply only: with gains, two channels can pass one line
                gains=_maybe(r, ["kp", "ki", "kd", "i_max"]) if n == 1 else None,
            )
            for n in [r.randint(0, 2)]
            for c in range(n)  # more need several lines: ADR-0009
        ],
        watchdog_ms=250,
        max_telemetry_hz=500,
        features=r.sample(["set_zero", "pid_tuning", "step_test"], r.randint(0, 3)),
        more=_maybe(r, True),
    ),
    "STATUS": lambda r, s: m.Status(
        s=s,
        re=_seq(r),
        state=r.choice(["idle", "enabled", "fault", "estop"]),
        channels=[
            m.ChannelStatus(enabled=r.random() < 0.5, fault=_maybe(r, "LIMIT"), homed=True)
            for _ in range(r.randint(0, 4))
        ],
        uptime_ms=r.randrange(10**9),
        vbus=_maybe(r, 24.1),
    ),
    "ACK": lambda r, s: m.Ack(s=s, re=_seq(r)),
    "NACK": lambda r, s: m.Nack(s=s, re=_seq(r), code=r.choice(["CONFIG", "LIMIT"]), msg=_word(r)),
    "FEEDBACK": lambda r, s: m.Feedback(
        s=s,
        re=_maybe(r, _seq(r)),
        ch=_ch(r),
        pos=_f(r),
        vel=_f(r),
        cur=_maybe(r, 0.4),
        t_us=r.randrange(2**40),
    ),
    "TELEMETRY": lambda r, s: m.Telemetry(
        s=s, t_us=r.randrange(2**40), d=[[_f(r) for _ in range(3)] for _ in range(r.randint(1, 6))]
    ),
    "FAULT": lambda r, s: m.Fault(
        s=s, ch=_maybe(r, _ch(r)), code=r.choice(m.FAULT_CODES), msg=_word(r)
    ),
    "GAINS": lambda r, s: m.Gains(
        s=s, re=_seq(r), ch=_ch(r), gains={k: abs(_f(r)) for k in ["kp", "ki", "kd"]}
    ),
    "TEST_MOVE_DONE": lambda r, s: m.TestMoveDone(
        s=s,
        ch=_ch(r),
        end=r.choice(["travel", "timeout", "stopped"]),
        moved=_f(r),
        moved2=_maybe(r, _f(r)),
        ms=r.randint(0, 2000),
    ),
}


def random_message(rng: random.Random) -> Message:
    return FACTORIES[rng.choice(sorted(FACTORIES))](rng, _seq(rng))


def decoder_for(message: Message) -> Json0Decoder:
    return Json0Decoder("device" if message.t in DEVICE_TYPES else "host")  # type: ignore[attr-defined]


def test_every_message_type_has_a_factory() -> None:
    assert set(FACTORIES) == HOST_TYPES | DEVICE_TYPES
    assert not HOST_TYPES & DEVICE_TYPES


# --------------------------------------------------------------------------
# CRC
# --------------------------------------------------------------------------
def test_crc_check_value() -> None:
    assert crc16_ccitt_false(b"123456789") == 0x29B1
    assert crc16_reference(b"123456789") == 0x29B1
    assert crc16_ccitt_false(b"") == 0xFFFF
    # A running CRC equals the CRC of the whole.
    assert crc16_ccitt_false(b"6789", crc16_ccitt_false(b"12345")) == 0x29B1


def test_fast_crc_equals_the_firmware_loop() -> None:
    rng = random.Random(9)
    for _ in range(2000):
        data = rng.randbytes(rng.randrange(600))
        assert crc16_ccitt_false(data) == crc16_reference(data)


# --------------------------------------------------------------------------
# Round trip
# --------------------------------------------------------------------------
def test_10000_random_messages_round_trip() -> None:
    rng = random.Random(1)
    for _ in range(10_000):
        message = random_message(rng)
        line = encode(message)
        assert line.endswith(b"\n") and line.isascii()
        decoder = decoder_for(message)
        assert decoder.feed(line) == [Received(message)], line
    assert decoder.stats["received"] == 1


def test_a_stream_of_messages_in_random_chunks() -> None:
    rng = random.Random(2)
    messages = [m.Telemetry(s=i, t_us=i * 10_000, d=[[_f(rng), _f(rng)]]) for i in range(500)]
    stream = b"".join(encode(msg) for msg in messages)
    decoder = Json0Decoder("device")
    got: list[object] = []
    i = 0
    while i < len(stream):
        n = rng.randint(1, 300)
        got += decoder.feed(stream[i : i + n])
        i += n
    assert got == [Received(msg) for msg in messages]


def test_one_byte_reads_decode_like_a_whole_line() -> None:
    message = FACTORIES["CONFIGURE_JOINT"](random.Random(3), 42)
    line = encode(message)
    whole = Json0Decoder("host").feed(line)
    decoder = Json0Decoder("host")
    pieces = [e for i in range(len(line)) for e in decoder.feed(line[i : i + 1])]
    assert pieces == whole == [Received(message)]


def test_the_wire_format_is_compact_and_starts_with_v_s_t() -> None:
    line = encode(m.SetPosition(s=17, ch=0, pos=1.5708))
    assert line == b'{"v":0,"s":17,"t":"SET_POSITION","ch":0,"pos":1.5708}*73F9\n'
    reply = encode(m.Ack(s=3, re=3))
    assert reply == b'{"v":0,"s":3,"re":3,"t":"ACK"}*7122\n'


# --------------------------------------------------------------------------
# Corruption
# --------------------------------------------------------------------------
def test_every_single_bit_flip_is_detected() -> None:
    rng = random.Random(4)
    flips = 0
    for _ in range(1000):
        message = random_message(rng)
        line = encode(message)
        decoder = decoder_for(message)
        # Flipping the final "\n" would only merge the line with the next one.
        for byte in range(len(line) - 1):
            for bit in range(8):
                bad = bytearray(line)
                bad[byte] ^= 1 << bit
                events = decoder.feed(bytes(bad))
                # Nothing from a corrupted line is ever delivered...
                assert not any(isinstance(e, Received) for e in events), (bytes(bad), events)
                # ...and it is counted (a flip into "#" makes a debug line instead).
                assert len(events) >= 1
                flips += 1
        # The decoder is still in sync: the clean line decodes.
        assert decoder.feed(line) == [Received(message)]
    assert decoder.stats["received"] == 1
    assert flips > 500_000


def test_drop_reasons_are_counted() -> None:
    d = Json0Decoder("host")
    payload = b'{"v":0,"s":1,"t":"HEARTBEAT"}'
    crc = b"%04X" % crc16_ccitt_false(payload)
    cases = {
        "framing": payload + b"\n",
        "crc": payload + b"*0000\n",
        "encoding": b'{"v":0,"s":1,"t":"H\xc3\xa9"}*0000\n',
        "json": frame(b"[1,2]"),
        "version": frame(b'{"v":1,"s":5,"t":"HEARTBEAT"}'),
        "unknown_type": frame(b'{"v":0,"s":6,"t":"ACK","re":1}'),
        "invalid": frame(b'{"v":0,"s":7,"t":"HEARTBEAT","oops":1}'),
    }
    for reason, line in cases.items():
        [event] = d.feed(line)
        assert isinstance(event, Dropped) and event.reason == reason, (reason, event)
    assert d.feed(payload + b"*" + crc + b"\n") == [Received(m.Heartbeat(s=1))]
    assert d.feed(payload + b"*" + crc + b"\r\n") == [Received(m.Heartbeat(s=1))]
    [lower] = d.feed(payload + b"*" + crc.lower() + b"\n")
    assert isinstance(lower, Dropped) and lower.reason == "framing"
    assert {k: d.stats[k] for k in cases} == {**dict.fromkeys(cases, 1), "framing": 2}
    assert d.stats["received"] == 2


def test_a_dropped_line_keeps_s_and_t_when_it_can() -> None:
    [event] = Json0Decoder("host").feed(frame(b'{"v":3,"s":12,"t":"HELLO","host":"x"}'))
    assert isinstance(event, Dropped)
    # Enough for a device to answer NACK UNSUPPORTED_VERSION with re=12.
    assert (event.reason, event.s, event.t) == ("version", 12, "HELLO")


# --------------------------------------------------------------------------
# Line length
# --------------------------------------------------------------------------
def _payload_of_size(n: int) -> bytes:
    head = b'{"v":0,"s":1,"t":"HELLO","protocols":[0],"host":"'
    tail = b'"}'
    return head + b"x" * (n - len(head) - len(tail)) + tail


def test_512_bytes_pass_and_513_are_rejected() -> None:
    ok = _payload_of_size(MAX_PAYLOAD)
    assert len(ok) == 512
    [event] = Json0Decoder("host").feed(frame(ok))
    assert isinstance(event, Received)

    big = _payload_of_size(MAX_PAYLOAD + 1)
    with pytest.raises(FrameTooLong):
        frame(big)
    with pytest.raises(FrameTooLong):
        encode(m.Hello(s=1, host="x" * 600, protocols=[0]))
    line = big + b"*%04X\n" % crc16_ccitt_false(big)
    [event] = Json0Decoder("host").feed(line)
    assert isinstance(event, Dropped) and event.reason == "too_long"


def test_capabilities_for_3_channels_need_more_than_one_line() -> None:
    """Why ADR-0009 exists; tests/test_protocol_capabilities.py covers the split."""
    caps = m.Capabilities(
        s=2,
        re=2,
        channels=[
            m.ChannelCapabilities(
                ch=i,
                motor=["stepper_closed_loop"],
                encoder=["quadrature", "as5047_spi"],
                control=["position", "velocity"],
                telemetry=["pos", "vel", "cur", "err", "out"],
                max_rate_hz=1000,
            )
            for i in range(3)
        ],
        watchdog_ms=250,
        max_telemetry_hz=500,
    )
    with pytest.raises(FrameTooLong):
        encode(caps)


def test_six_channel_status_and_telemetry_fit() -> None:
    status = m.Status(
        s=65535,
        re=65535,
        state="enabled",
        channels=[m.ChannelStatus(enabled=True, fault="FOLLOWING_ERROR", homed=True)] * 6,
        uptime_ms=4_000_000_000,
        vbus=24.0,
    )
    row = [-1.234567e-3, 12.345678, 0.5, 1e-9, 99.0]
    telemetry = m.Telemetry(s=65535, t_us=2**40, d=[row] * 6)
    assert len(payload_of(status)) <= MAX_PAYLOAD
    assert len(payload_of(telemetry)) <= MAX_PAYLOAD


def test_a_runaway_line_in_many_chunks_is_counted_once() -> None:
    d = Json0Decoder("device")
    events = [e for _ in range(5) for e in d.feed(b"y" * 600)]
    events += d.feed(b"\n" + encode(m.Ack(s=1, re=1)))
    assert [type(e) for e in events] == [Dropped, Received]
    assert d.stats["too_long"] == 1


def test_a_long_unframed_line_is_too_long_not_framing() -> None:
    d = Json0Decoder("host")
    [event] = d.feed(b"z" * 600 + b"\n")
    assert isinstance(event, Dropped) and event.reason == "too_long"


def test_a_runaway_line_without_newline_is_discarded_then_resyncs() -> None:
    d = Json0Decoder("host")
    events = d.feed(b"x" * 5000)
    assert [e.reason for e in events if isinstance(e, Dropped)] == ["too_long"]
    events = d.feed(b"more junk\n" + encode(m.Heartbeat(s=2)))
    assert events == [Received(m.Heartbeat(s=2))]


def _fed(data: bytes, chunk: int) -> tuple[list[object], Json0Decoder]:
    d = Json0Decoder("device")
    events = [e for i in range(0, len(data), chunk) for e in d.feed(data[i : i + chunk])]
    return events, d


@pytest.mark.parametrize("chunk", [1, 7, 64, 10_000])
@pytest.mark.parametrize("size", [519, 520, 600, 5000])
def test_a_long_debug_line_is_too_long_however_it_is_fed(size: int, chunk: int) -> None:
    # The decision depends on the line's length only, not on how the bytes arrive.
    line = b"#" + b"d" * (size - 1) + b"\n"
    events, d = _fed(line + encode(m.Ack(s=1, re=1)), chunk)
    assert [getattr(e, "reason", type(e).__name__) for e in events] == ["too_long", "Received"]
    assert (d.stats["too_long"], d.stats["debug"]) == (1, 0)


@pytest.mark.parametrize("chunk", [1, 7, 10_000])
@pytest.mark.parametrize("end", [b"\n", b"\r\n"])
def test_a_debug_line_at_the_line_limit_is_still_debug(chunk: int, end: bytes) -> None:
    # 518 bytes before "\n" (a full payload, "*XXXX" and "\r") is the longest line.
    line = b"#" + b"d" * (518 - len(end)) + end
    events, _ = _fed(line, chunk)
    assert events == [DebugLine("d" * (518 - len(end)))]


# --------------------------------------------------------------------------
# Debug lines, directions, strictness
# --------------------------------------------------------------------------
def test_debug_lines_are_passed_through_not_parsed() -> None:
    d = Json0Decoder("device")
    events = d.feed(b'# boot ok, fw 0.3.1\r\n#{"v":0}\n\n')
    assert events == [DebugLine("boot ok, fw 0.3.1"), DebugLine('{"v":0}')]
    assert d.stats["debug"] == 2


def test_each_side_only_accepts_the_other_sides_messages() -> None:
    hello = encode(m.Hello(s=1, host="h", protocols=[0]))
    [event] = Json0Decoder("device").feed(hello)
    assert isinstance(event, Dropped) and event.reason == "unknown_type"
    ack = encode(m.Ack(s=1, re=1))
    [event] = Json0Decoder("host").feed(ack)
    assert isinstance(event, Dropped) and event.reason == "unknown_type"


@pytest.mark.parametrize(
    "payload",
    [
        b'{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":NaN}',
        b'{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":Infinity}',
        b'{"v":0,"s":1,"t":"SET_POSITION","ch":0}',
        b'{"v":0,"s":1,"t":"SET_POSITION","ch":-1,"pos":0}',
        b'{"v":0,"s":65536,"t":"HEARTBEAT"}',
        b'{"v":0,"s":1,"t":"SET_TELEMETRY","rate_hz":100,"fields":["pos","torque"]}',
        b'{"v":0,"s":1,"t":"STOP","mode":"brake"}',
        b'{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
        b'"limits":{"min":1,"max":-1,"vel":1,"acc":1}}',
        # Wrong JSON types are not coerced (reviews of #19 by w2, w3).
        b'{"v":0,"s":true,"t":"STOP"}',
        b'{"v":0,"s":1.0,"t":"STOP"}',
        b'{"v":0,"s":1,"t":"SET_POSITION","ch":"0","pos":"1.5"}',
        b'{"v":0,"s":1,"t":"SET_POSITION","ch":true,"pos":1}',
        b'{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":"1"}',
        b'{"v":0,"s":1,"t":"ENABLE","ch":0.0}',
        b'{"v":0,"s":1,"t":"SET_TELEMETRY","rate_hz":"100","fields":["pos"]}',
        b'{"v":0,"s":1,"t":"SET_VELOCITY","ch":0,"vel":1,"ack":0}',
        b'{"v":0,"s":1,"t":"HELLO","host":7,"protocols":[0]}',
    ],
)
def test_invalid_fields_are_dropped(payload: bytes) -> None:
    [event] = Json0Decoder("host").feed(frame(payload))
    assert isinstance(event, Dropped) and event.reason == "invalid", event


@pytest.mark.parametrize(
    "payload",
    [
        b'{"v":false,"s":1,"t":"GET_STATUS"}',
        b'{"v":0.0,"s":1,"t":"GET_STATUS"}',
        b'{"v":"0","s":1,"t":"GET_STATUS"}',
        b'{"s":1,"t":"GET_STATUS"}',
    ],
)
def test_a_version_that_is_not_the_integer_0_is_dropped(payload: bytes) -> None:
    [event] = Json0Decoder("host").feed(frame(payload))
    assert isinstance(event, Dropped) and event.reason == "version", event
    assert event.s == 1


def test_a_bool_or_float_s_is_never_echoed_as_re() -> None:
    for payload in (b'{"v":1,"s":true,"t":"STOP"}', b'{"v":1,"s":1.0,"t":"STOP"}'):
        [event] = Json0Decoder("host").feed(frame(payload))
        assert isinstance(event, Dropped) and event.reason == "version"
        assert event.s is None


@pytest.mark.parametrize("s", [-1, 65536, 70000, 10**30])
@pytest.mark.parametrize("v", [0, 1])
def test_an_s_outside_0_to_65535_is_never_echoed_as_re(s: int, v: int) -> None:
    # A NACK with re=70000 can't be built: s is kept only when it's a valid sequence number.
    payload = b'{"v":%d,"s":%d,"t":"STOP"}' % (v, s)
    [event] = Json0Decoder("host").feed(frame(payload))
    assert isinstance(event, Dropped) and event.reason == ("version" if v else "invalid")
    assert (event.s, event.t) == (None, "STOP")


@pytest.mark.parametrize("s", [0, 65535])
def test_the_ends_of_the_s_range_are_kept(s: int) -> None:
    [event] = Json0Decoder("host").feed(frame(b'{"v":1,"s":%d,"t":"STOP"}' % s))
    assert isinstance(event, Dropped) and event.s == s


@pytest.mark.parametrize("codec", ["utf-16-le", "utf-16-be", "utf-32-le", "utf-32-be"])
def test_a_utf16_or_utf32_payload_with_a_valid_crc_is_dropped(codec: str) -> None:
    # json.loads(bytes) would detect these encodings from the NUL bytes and accept them.
    payload = '{"v":0,"s":1,"t":"HEARTBEAT"}'.encode(codec)
    d = Json0Decoder("host")
    [event] = d.feed(frame(payload))
    assert isinstance(event, Dropped) and event.reason == "json"  # NUL is ASCII, not JSON
    assert d.stats["received"] == 0


@pytest.mark.parametrize("codec", ["utf-16", "utf-32", "utf-8-sig"])
def test_a_payload_with_a_byte_order_mark_is_an_encoding_error(codec: str) -> None:
    payload = '{"v":0,"s":1,"t":"HEARTBEAT"}'.encode(codec)
    [event] = Json0Decoder("host").feed(frame(payload))
    assert isinstance(event, Dropped) and event.reason == "encoding"


def test_integers_are_accepted_for_numbers() -> None:
    [event] = Json0Decoder("host").feed(frame(b'{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":1}'))
    assert event == Received(m.SetPosition(s=1, ch=0, pos=1.0))


def test_duplicate_keys_are_dropped() -> None:
    [event] = Json0Decoder("host").feed(frame(b'{"v":0,"s":1,"t":"STOP","t":"STOP"}'))
    assert isinstance(event, Dropped) and event.reason == "json"


def test_encode_refuses_nan() -> None:
    with pytest.raises(ValueError):
        encode(m.SetPosition.model_construct(s=1, ch=0, pos=float("nan")))


def test_sequence_counter_wraps() -> None:
    counter = SequenceCounter(65534)
    assert [counter.next() for _ in range(4)] == [65534, 65535, 0, 1]


def test_idempotent_types_are_host_types() -> None:
    assert m.IDEMPOTENT_TYPES <= HOST_TYPES
    assert {"ENABLE", "DISABLE", "CLEAR_FAULT", "HELLO", "HEARTBEAT"}.isdisjoint(m.IDEMPOTENT_TYPES)


# --------------------------------------------------------------------------
# docs/DEVICE_PROTOCOL.md
# --------------------------------------------------------------------------
def test_every_complete_example_line_in_the_doc_decodes() -> None:
    text = DOC.read_text(encoding="utf-8")
    lines = re.findall(r"^(?:([→←]) )?(\{.*\}\*[0-9A-F.]{3,4})(?:\\n)?$", text, re.M)
    checked = 0
    for arrow, line in lines:
        if "..." in line:
            continue  # an abbreviated example
        payload = line.rpartition("*")[0]
        t = json.loads(payload)["t"]
        side = "host" if arrow == "→" or (not arrow and t in HOST_TYPES) else "device"
        [event] = Json0Decoder(side).feed(line.encode() + b"\n")
        assert isinstance(event, Received), (line, event)
        # The doc shows exactly what encode() writes.
        assert encode(event.message) == line.encode() + b"\n"
        checked += 1
    assert checked >= 10


def test_the_capabilities_example_validates() -> None:
    text = DOC.read_text(encoding="utf-8")
    block = re.search(r"## 4\. Capabilities example\s+```json\n(.*?)```", text, re.S)
    assert block
    message = m.device_message_adapter.validate_python(json.loads(block.group(1)))
    assert isinstance(message, m.Capabilities)
    assert payload_of(message).startswith(b'{"v":0,"s":2,"re":2,"t":"CAPABILITIES"')


# --------------------------------------------------------------------------
# Phase 5 additions (P5-T1): SET_GAINS, CAPABILITIES gains, DRIVER
# --------------------------------------------------------------------------


def test_set_gains_round_trips_with_a_real_crc() -> None:
    msg = m.SetGains(s=7, ch=0, gains={"kp": 2.5, "i_max": 0.4})
    payload = b'{"v":0,"s":7,"t":"SET_GAINS","ch":0,"gains":{"kp":2.5,"i_max":0.4}}'
    line = payload + b"*%04X\n" % crc16_reference(payload)
    assert encode(msg) == line
    assert Json0Decoder("host").feed(line) == [Received(msg)]


@pytest.mark.parametrize(
    "gains",
    [{}, {"kp": -1.0}, {"kp": float("nan")}, {"kp": float("inf")}, {"kp": "1"}],
    ids=["empty", "negative", "nan", "inf", "string"],
)
def test_set_gains_refuses_bad_values(gains: dict[str, object]) -> None:
    with pytest.raises(ValueError):
        m.SetGains(s=1, ch=0, gains=gains)  # type: ignore[arg-type]


def test_set_gains_is_retried_like_the_other_set_messages() -> None:
    assert "SET_GAINS" in m.IDEMPOTENT_TYPES
    assert "SET_GAINS" in HOST_TYPES


def test_capabilities_gains_are_optional_and_left_out_when_absent() -> None:
    plain = m.ChannelCapabilities(
        ch=0,
        motor=["dc"],
        encoder=["quadrature"],
        control=["position"],
        telemetry=["pos"],
        max_rate_hz=500,
    )
    assert plain.gains is None
    tuned = plain.model_copy(update={"gains": ["kp", "ki", "kd", "i_max"]})
    caps = m.Capabilities(s=3, re=2, channels=[plain, tuned], watchdog_ms=250, max_telemetry_hz=500)
    line = encode(caps)
    assert line.count(b'"gains"') == 1  # absent from the channel without gains
    assert Json0Decoder("device").feed(line) == [Received(caps)]


def test_driver_is_a_fault_code() -> None:
    assert "DRIVER" in m.FAULT_CODES
    fault = m.Fault(s=4, ch=0, code="DRIVER", msg="the motor driver stopped answering")
    assert Json0Decoder("device").feed(encode(fault)) == [Received(fault)]
