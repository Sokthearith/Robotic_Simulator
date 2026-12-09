"""Phase 7 protocol additions (ADR-0025, -0026, -0027, -0029): the host codec.

CONFIGURE_JOINT's encoder2 / pid_source / test_move_max, the telemetry field
pos2, CAPABILITIES' encoder2, GET_GAINS → GAINS and TEST_MOVE → TEST_MOVE_DONE,
in v0 and bin1. The firmware decodes the same bytes: tools/make_protocol_vectors.py
(checked fresh by test_protocol_bin1.py).
"""

from __future__ import annotations

import random

import pytest
from pydantic import ValidationError

from robotic_simulator.hardware.protocol import bin1
from robotic_simulator.hardware.protocol import messages as m
from robotic_simulator.hardware.protocol.json0 import Dropped, Received, encode

LIMITS = m.JointLimits(min=-1.0, max=1.0, vel=2.0, acc=10.0)

P7_MESSAGES: list[m.Message] = [
    m.GetGains(s=1, ch=0),
    m.TestMove(s=2, ch=1, travel=-0.2, duty=0.3, timeout_ms=2000),
    m.ConfigureJoint(
        s=3,
        ch=0,
        motor={"type": "dc", "invert": True},
        encoder={"type": "quadrature", "cpr": 4000},
        limits=LIMITS,
        encoder2={"type": "as5600", "ratio": 5.0, "invert": False},
        pid_source="joint",
        test_move_max=0.26,
    ),
    m.ConfigureJoint(
        s=4,
        ch=3,
        motor={"type": "rc_servo", "min_us": 1000, "max_us": 2000, "range": 3.14, "park": 0.0},
        encoder={"type": "commanded"},
        limits=LIMITS,
    ),
    m.SetTelemetry(s=5, rate_hz=100, fields=["pos", "pos2"]),
    m.Gains(s=6, re=1, ch=0, gains={"kp": 2.7, "ki": 2.0, "kd": 0.067}),
    m.TestMoveDone(s=7, ch=1, end="travel", moved=0.21, moved2=-0.04, ms=812),
    m.TestMoveDone(s=8, ch=0, end="stopped", moved=0.0, ms=0),
    m.Telemetry(s=9, t_us=123, d=[[0.1, 0.2], [0.3, 0.4]]),
    m.Capabilities(
        s=10,
        re=0,
        channels=[
            m.ChannelCapabilities(
                ch=0,
                motor=["stepper_closed_loop", "rc_servo", "none"],
                encoder=["as5047_spi", "commanded"],
                control=["position"],
                telemetry=["pos", "pos2"],
                max_rate_hz=1000,
                gains=["kp"],
                encoder2=["quadrature", "as5047_spi", "as5600"],
            )
        ],
        watchdog_ms=250,
        max_telemetry_hz=500,
        features=["set_zero", "dual_encoder", "get_gains", "test_move"],
    ),
]


def accept(message: m.Message) -> str:
    return "host" if message.t in m.HOST_TYPES else "device"  # type: ignore[attr-defined]


@pytest.mark.parametrize("encoding", ["json0", "bin1"])
@pytest.mark.parametrize("message", P7_MESSAGES, ids=lambda msg: f"{msg.t}-{msg.s}")
def test_the_phase7_messages_round_trip(message: m.Message, encoding: str) -> None:
    wire = bin1.encode_as(encoding, message)
    events = bin1.SwitchingDecoder(accept(message), encoding).feed(wire)  # type: ignore[arg-type]
    assert len(events) == 1 and isinstance(events[0], Received), events
    assert events[0].message == bin1.quantize(message) if encoding == "bin1" else message


def test_the_v0_lines_are_what_the_doc_shows() -> None:
    assert encode(m.GetGains(s=1, ch=0)) == b'{"v":0,"s":1,"t":"GET_GAINS","ch":0}*6BBF\n'
    line = encode(m.TestMove(s=2, ch=1, travel=-0.2, duty=0.3, timeout_ms=2000))
    assert line.startswith(b'{"v":0,"s":2,"t":"TEST_MOVE","ch":1,"travel":-0.2,"duty":0.3,')


def test_bin1_type_ids_are_new_and_the_payloads_are_json() -> None:
    assert bin1.TYPE_IDS["GET_GAINS"] == 0x11 and bin1.TYPE_IDS["TEST_MOVE"] == 0x12
    assert bin1.TYPE_IDS["GAINS"] == 0x89 and bin1.TYPE_IDS["TEST_MOVE_DONE"] == 0x8A
    assert len(set(bin1.TYPE_IDS.values())) == len(bin1.TYPE_IDS)
    for name in ("GET_GAINS", "TEST_MOVE", "GAINS", "TEST_MOVE_DONE"):
        assert name not in bin1.FAST_TYPES
    assert bin1.payload_of(m.GetGains(s=1, ch=2)) == b'{"ch":2}'


def test_get_gains_is_idempotent_and_test_move_is_not() -> None:
    assert "GET_GAINS" in m.IDEMPOTENT_TYPES
    assert "TEST_MOVE" not in m.IDEMPOTENT_TYPES


@pytest.mark.parametrize(
    "fields",
    [
        {"travel": 0.1, "duty": 0.31, "timeout_ms": 100},
        {"travel": 0.1, "duty": 0.0, "timeout_ms": 100},
        {"travel": 0.1, "duty": -0.1, "timeout_ms": 100},
        {"travel": 0.1, "duty": 0.1, "timeout_ms": 0},
        {"travel": 0.1, "duty": 0.1, "timeout_ms": 2001},
        {"travel": 0.0, "duty": 0.1, "timeout_ms": 100},
        {"travel": float("nan"), "duty": 0.1, "timeout_ms": 100},
        {"travel": 0.1, "duty": 0.1, "timeout_ms": 1.5},
    ],
)
def test_test_move_bounds_are_part_of_the_message(fields: dict[str, float]) -> None:
    with pytest.raises(ValidationError):
        m.TestMove(s=1, ch=0, **fields)


def test_a_test_move_over_the_bound_is_dropped_as_invalid_on_the_wire() -> None:
    body = b'{"v":0,"s":4,"t":"TEST_MOVE","ch":0,"travel":0.1,"duty":0.5,"timeout_ms":100}'
    from robotic_simulator.hardware.protocol.json0 import Json0Decoder, frame

    events = Json0Decoder("host").feed(frame(body))
    assert len(events) == 1 and isinstance(events[0], Dropped), events
    assert events[0].reason == "invalid" and events[0].s == 4


@pytest.mark.parametrize(
    "fields",
    [{"pid_source": "both"}, {"test_move_max": 0.0}, {"test_move_max": -1.0}, {"encoder2": 5}],
)
def test_configure_joint_checks_its_phase7_fields(fields: dict[str, object]) -> None:
    with pytest.raises(ValidationError):
        m.ConfigureJoint(s=1, ch=0, motor={}, encoder={}, limits=LIMITS, **fields)  # type: ignore[arg-type]


def test_a_phase6_configure_joint_is_unchanged_on_the_wire() -> None:
    old = m.ConfigureJoint(s=1, ch=0, motor={}, encoder={}, limits=LIMITS)
    assert b"encoder2" not in encode(old) and b"pid_source" not in encode(old)
    assert b"test_move_max" not in encode(old)


def test_test_move_done_needs_a_known_end() -> None:
    with pytest.raises(ValidationError):
        m.TestMoveDone(s=1, ch=0, end="crashed", moved=0.0, ms=0)  # type: ignore[arg-type]
    with pytest.raises(ValidationError):
        m.TestMoveDone(s=1, ch=0, end="travel", moved=0.0, ms=-1)


@pytest.mark.parametrize("encoding", ["json0", "bin1"])
def test_random_and_truncated_phase7_frames_never_raise(encoding: str) -> None:
    rng = random.Random(7)
    sources = [bin1.encode_as(encoding, msg) for msg in P7_MESSAGES]
    for _ in range(3000):
        data = bytearray(rng.choice(sources))
        what = rng.random()
        if what < 0.4:
            data = data[: rng.randrange(len(data))]
        elif what < 0.8:
            for _ in range(rng.randint(1, 3)):
                data[rng.randrange(len(data))] = rng.randrange(256)
        else:
            data = bytearray(rng.randbytes(rng.randint(1, 80)))
        for side in ("host", "device"):
            decoder = bin1.SwitchingDecoder(side, encoding)  # type: ignore[arg-type]
            decoder.feed(bytes(data))
            decoder.feed(b"\n\x00")  # end whatever was left open
