"""Binary protocol v1 (``bin1``, ADR-0020): COBS, the frame codec, and the shared vectors.

The message model is v0's, so the random messages of ``test_protocol_json0``
are reused: every one must survive bin1 (telemetry values rounded to float32,
everything else exactly). The vectors the firmware is tested against
(``firmware/test/vectors/protocol_vectors_bin1.h``) must be current, and every
v0 vector that is a valid message must have a bin1 twin that round-trips.
Random, truncated and corrupted frames never raise: they are dropped and
counted, and the stream resyncs at the next ``0x00``.
"""

from __future__ import annotations

import importlib.util
import random
import struct
import sys
from pathlib import Path

import pytest
from test_protocol_json0 import FACTORIES, random_message

from robotic_simulator.hardware.protocol import bin1, cobs
from robotic_simulator.hardware.protocol import messages as m
from robotic_simulator.hardware.protocol.json0 import (
    Dropped,
    FrameTooLong,
    Json0Decoder,
    Received,
    encode,
)
from robotic_simulator.hardware.protocol.messages import DEVICE_TYPES, HOST_TYPES, Message

ROOT = Path(__file__).resolve().parents[2]
_spec = importlib.util.spec_from_file_location(
    "make_protocol_vectors", ROOT / "tools" / "make_protocol_vectors.py"
)
assert _spec and _spec.loader
vectors = importlib.util.module_from_spec(_spec)
sys.modules["make_protocol_vectors"] = vectors
_spec.loader.exec_module(vectors)


def decoder_for(message: Message) -> bin1.Bin1Decoder:
    return bin1.Bin1Decoder("device" if message.t in DEVICE_TYPES else "host")  # type: ignore[attr-defined]


def one(events: list) -> object:
    assert len(events) == 1, events
    return events[0]


def received(data: bytes, accept: str = "host") -> Message:
    event = one(bin1.Bin1Decoder(accept).feed(data))  # type: ignore[arg-type]
    assert isinstance(event, Received), event
    return event.message


def dropped(data: bytes, accept: str = "host") -> Dropped:
    event = one(bin1.Bin1Decoder(accept).feed(data))  # type: ignore[arg-type]
    assert isinstance(event, Dropped), event
    return event


# --------------------------------------------------------------------------
# COBS
# --------------------------------------------------------------------------
@pytest.mark.parametrize(
    ("data", "encoded"),
    [  # the examples of the COBS paper / Wikipedia
        (b"", b"\x01"),
        (b"\x00", b"\x01\x01"),
        (b"\x00\x00", b"\x01\x01\x01"),
        (b"\x00\x11\x00", b"\x01\x02\x11\x01"),
        (b"\x11\x22\x00\x33", b"\x03\x11\x22\x02\x33"),
        (b"\x11\x22\x33\x44", b"\x05\x11\x22\x33\x44"),
        (b"\x11\x00\x00\x00", b"\x02\x11\x01\x01\x01"),
        (bytes(range(1, 255)), b"\xff" + bytes(range(1, 255))),
        (bytes(range(0, 255)), b"\x01\xff" + bytes(range(1, 255))),
        (bytes(range(1, 256)), b"\xff" + bytes(range(1, 255)) + b"\x02\xff"),
        (bytes(range(2, 256)) + b"\x00", b"\xff" + bytes(range(2, 256)) + b"\x01\x01"),
        (bytes(range(3, 256)) + b"\x00\x01", b"\xfe" + bytes(range(3, 256)) + b"\x02\x01"),
    ],
)
def test_cobs_matches_the_paper(data: bytes, encoded: bytes) -> None:
    assert cobs.encode(data) == encoded
    assert cobs.decode(encoded) == data


def test_cobs_round_trips_and_never_writes_a_zero() -> None:
    rng = random.Random(1)
    for _ in range(5000):
        n = rng.randrange(0, 1100)
        zeros = rng.random()
        data = bytes(0 if rng.random() < zeros else rng.randrange(1, 256) for _ in range(n))
        block = cobs.encode(data)
        assert 0 not in block
        assert len(block) <= cobs.max_encoded_size(n)
        assert cobs.decode(block) == data


@pytest.mark.parametrize(
    "block", [b"", b"\x00", b"\x03\x11\x00", b"\x05\x11\x22", b"\xff\x01", b"\x02\x11\x00\x01"]
)
def test_cobs_refuses_what_no_encoder_writes(block: bytes) -> None:
    with pytest.raises(cobs.CobsError):
        cobs.decode(block)


# --------------------------------------------------------------------------
# Type ids and frames
# --------------------------------------------------------------------------
def test_every_message_type_has_one_id_on_its_side() -> None:
    assert set(bin1.TYPE_IDS) == HOST_TYPES | DEVICE_TYPES
    assert len(set(bin1.TYPE_IDS.values())) == len(bin1.TYPE_IDS)
    assert all(0 < bin1.TYPE_IDS[t] < 0x80 for t in HOST_TYPES)
    assert all(bin1.TYPE_IDS[t] > 0x80 for t in DEVICE_TYPES)
    assert bin1.FAST_TYPES <= HOST_TYPES | DEVICE_TYPES


def test_the_frame_is_header_payload_crc_then_cobs_and_a_zero() -> None:
    raw = bin1.frame_of(m.Heartbeat(s=5))
    assert raw == bytes([0x01, 0x0B, 0x05, 0x00, 0x70, 0xFD])  # DEVICE_PROTOCOL.md §8
    wire = bin1.encode(m.Heartbeat(s=5))
    assert wire == bytes.fromhex("04010B050370FD00")
    assert wire.count(0) == 1 and wire.endswith(b"\x00")
    assert bin1.payload_of(m.GetStatus(s=1)) == b"{}"
    assert bin1.payload_of(m.Nack(s=1, re=10, code="LIMIT")) == b'{"re":10,"code":"LIMIT","msg":""}'


def test_the_doc_examples_are_the_codec_bytes() -> None:
    doc = (ROOT / "docs" / "DEVICE_PROTOCOL.md").read_text(encoding="utf-8")
    telemetry = m.Telemetry(s=9, t_us=1203400, d=[[1.2011, 3.95, 0.37]])
    wire = " ".join(f"{b:02X}" for b in bin1.encode(telemetry))
    assert wire in doc
    assert len(bin1.encode(telemetry)) == 29 and len(encode(telemetry)) == 75
    heartbeat = " ".join(f"{b:02X}" for b in bin1.encode(m.Heartbeat(s=8)))
    assert f"00 {heartbeat}" in doc
    assert encode(m.SetEncoding(s=7, encoding="bin1")).decode().strip() in doc
    assert encode(m.Ack(s=4, re=7)).decode().strip() in doc


def test_10000_random_messages_round_trip() -> None:
    rng = random.Random(2)
    for _ in range(10000):
        message = random_message(rng)
        wire = bin1.encode(message)
        decoded = received(wire, decoder_for(message).accept)
        assert decoded == bin1.quantize(message)
        assert bin1.encode(decoded) == wire  # bytes round trip exactly


def test_every_factory_type_is_covered() -> None:
    assert set(FACTORIES) == HOST_TYPES | DEVICE_TYPES


def test_a_stream_in_random_chunks_and_one_byte_at_a_time() -> None:
    rng = random.Random(3)
    messages = [FACTORIES[t](rng, rng.randrange(65536)) for t in sorted(HOST_TYPES)] * 5
    stream = b"".join(bin1.encode(msg) for msg in messages)
    for chunking in ("random", "bytes"):
        decoder = bin1.Bin1Decoder("host")
        events = []
        i = 0
        while i < len(stream):
            n = 1 if chunking == "bytes" else rng.randint(1, 90)
            events += decoder.feed(stream[i : i + n])
            i += n
        assert [e.message for e in events] == messages  # type: ignore[union-attr]
        assert decoder.stats["received"] == len(messages)


def test_the_fast_messages_are_small() -> None:
    sizes = {
        "SET_POSITION": bin1.encode(m.SetPosition(s=1, ch=0, pos=1.0)),
        "SET_VELOCITY": bin1.encode(m.SetVelocity(s=1, ch=0, vel=1.0)),
        "HEARTBEAT": bin1.encode(m.Heartbeat(s=1)),
        "STOP": bin1.encode(m.Stop(s=1)),
        "ACK": bin1.encode(m.Ack(s=1, re=2)),
        "TELEMETRY": bin1.encode(m.Telemetry(s=1, t_us=1, d=[[1.0, 2.0, 3.0]] * 2)),
    }
    assert {t: len(b) for t, b in sizes.items()} == {
        "SET_POSITION": 26,
        "SET_VELOCITY": 18,
        "HEARTBEAT": 8,
        "STOP": 11,
        "ACK": 10,
        "TELEMETRY": 41,  # ADR-0020: 2 channels × 3 fields
    }


# --------------------------------------------------------------------------
# Fast layouts
# --------------------------------------------------------------------------
@pytest.mark.parametrize("ack", [None, True, False])
@pytest.mark.parametrize("vel_max", [None, 2.5])
def test_set_position_keeps_every_optional_field(ack: bool | None, vel_max: float | None) -> None:
    message = m.SetPosition(s=7, ch=255, pos=-1.25, vel_max=vel_max, ack=ack)
    assert received(bin1.encode(message)) == message


def test_setpoints_are_exact_so_the_limit_check_is_too() -> None:
    """§6: 6.0000001 against a limit of 6 is refused; float32 would make it 6.0."""
    for value in (6.0000001, 0.1, 1 / 3, 1e-300, -12345.678901234):
        assert received(bin1.encode(m.SetPosition(s=1, ch=0, pos=value))).pos == value  # type: ignore[attr-defined]
        assert received(bin1.encode(m.SetVelocity(s=1, ch=0, vel=value))).vel == value  # type: ignore[attr-defined]


@pytest.mark.parametrize("ch", [None, 0, 3, 255])
@pytest.mark.parametrize("mode", ["decel", "hold", "disable"])
def test_stop_keeps_every_channel_choice(ch: int | None, mode: str) -> None:
    message = m.Stop(s=9, ch=ch, mode=mode)  # type: ignore[arg-type]
    assert received(bin1.encode(message)) == message


def test_telemetry_values_are_float32_and_rows_keep_their_shape() -> None:
    message = m.Telemetry(s=3, t_us=2**64 - 1, d=[[0.1, -2.5], [3.0, 1e-3], [7.0, 8.0]])
    decoded = received(bin1.encode(message), "device")
    assert decoded == bin1.quantize(message)
    assert decoded.d[0][0] == struct.unpack("<f", struct.pack("<f", 0.1))[0]  # type: ignore[attr-defined]
    assert abs(decoded.d[0][0] - 0.1) < 1e-8  # type: ignore[attr-defined]
    assert received(bin1.encode(m.Telemetry(s=1, t_us=0, d=[])), "device") == m.Telemetry(
        s=1, t_us=0, d=[]
    )


@pytest.mark.parametrize(
    "message",
    [
        m.Telemetry(s=1, t_us=0, d=[[1.0], [1.0, 2.0]]),  # ragged
        m.Telemetry(s=1, t_us=0, d=[[]]),  # an empty row
        m.Telemetry(s=1, t_us=0, d=[[1e39]]),  # beyond float32
        m.Telemetry(s=1, t_us=2**64, d=[[1.0]]),
        m.Telemetry(s=1, t_us=0, d=[[0.0] * 256]),
        m.Telemetry.model_construct(s=1, t_us=0, d=[[float("nan")]]),
        m.Feedback.model_construct(s=0, ch=0, pos=float("inf"), vel=0.0, t_us=0),
    ],
)
def test_what_bin1_cant_carry_is_refused_before_sending(message: Message) -> None:
    with pytest.raises(ValueError):
        bin1.encode(message)


def test_512_bytes_pass_and_513_are_too_long() -> None:
    head, tail = b'{"protocols":[0],"host":"', b'"}'
    for size, ok in ((511, True), (512, True), (513, False), (514, False)):
        body = head + b"x" * (size - 6 - len(head) - len(tail)) + tail
        frame = bin1.raw_frame(bin1.TYPE_IDS["HELLO"], 1, body)
        event = one(bin1.Bin1Decoder("host").feed(frame))
        if ok:
            assert isinstance(event, Received)
            assert len(bin1.frame_of(event.message)) == size
        else:
            assert isinstance(event, Dropped) and event.reason == "length"
    with pytest.raises(FrameTooLong):
        bin1.encode(m.Hello(s=1, host="x" * 600, protocols=[0]))


# --------------------------------------------------------------------------
# Receiving rules: each drop reason, with s and t when they can be read
# --------------------------------------------------------------------------
F64 = struct.Struct("<d")
IDS = bin1.TYPE_IDS


@pytest.mark.parametrize(
    ("frame", "reason", "s", "t"),
    [
        (b"\x05\x01\x02\x00", "cobs", None, None),
        (b"not a protocol frame\x00", "cobs", None, None),
        (b"\x02\x01\x00", "length", None, None),
        (cobs.encode(b"\x01\x0b\x00\x00") + b"\x00", "length", None, None),
        (bin1.raw_frame(IDS["GET_STATUS"], 5, b"{}", ver=2), "version", 5, "GET_STATUS"),
        (bin1.raw_frame(IDS["GET_STATUS"], 6, b"{}", ver=0), "version", 6, "GET_STATUS"),
        (bin1.raw_frame(0x7F, 7, b"{}"), "unknown_type", 7, None),
        (bin1.raw_frame(0x00, 8, b"{}"), "unknown_type", 8, None),
        (bin1.encode(m.Ack(s=9, re=1)), "unknown_type", 9, "ACK"),  # a device message
        (bin1.raw_frame(IDS["HEARTBEAT"], 10, b"\x00"), "length", 10, "HEARTBEAT"),
        (bin1.raw_frame(IDS["STOP"], 11, b"\x00\x00"), "length", 11, "STOP"),
        (bin1.raw_frame(IDS["SET_POSITION"], 12, b"\x00" * 17), "length", 12, "SET_POSITION"),
        (bin1.raw_frame(IDS["SET_VELOCITY"], 13, b"\x00" * 11), "length", 13, "SET_VELOCITY"),
        (bin1.raw_frame(IDS["STOP"], 14, b"\x00\x00\x03"), "invalid", 14, "STOP"),
        (bin1.raw_frame(IDS["STOP"], 15, b"\x00\x05\x00"), "invalid", 15, "STOP"),
        (bin1.raw_frame(IDS["STOP"], 16, b"\x02\x00\x00"), "invalid", 16, "STOP"),
        (
            bin1.raw_frame(IDS["SET_POSITION"], 17, b"\x00\x00" + F64.pack(1.0) + F64.pack(0.5)),
            "invalid",
            17,
            "SET_POSITION",
        ),
        (
            bin1.raw_frame(IDS["SET_POSITION"], 18, b"\x00\x04" + F64.pack(1.0) + F64.pack(0.0)),
            "invalid",
            18,
            "SET_POSITION",
        ),
        (
            bin1.raw_frame(
                IDS["SET_POSITION"], 19, b"\x00\x00" + F64.pack(float("nan")) + F64.pack(0.0)
            ),
            "invalid",
            19,
            "SET_POSITION",
        ),
        (
            bin1.raw_frame(IDS["SET_VELOCITY"], 20, b"\x00\x00" + F64.pack(float("inf"))),
            "invalid",
            20,
            "SET_VELOCITY",
        ),
        (bin1.raw_frame(IDS["GET_STATUS"], 21, b""), "invalid", 21, "GET_STATUS"),
        (bin1.raw_frame(IDS["GET_STATUS"], 22, b"[]"), "invalid", 22, "GET_STATUS"),
        (bin1.raw_frame(IDS["GET_STATUS"], 23, b'{"s":23}'), "invalid", 23, "GET_STATUS"),
        (bin1.raw_frame(IDS["GET_STATUS"], 24, b'{"v":0}'), "invalid", 24, "GET_STATUS"),
        (bin1.raw_frame(IDS["GET_STATUS"], 25, b'{"t":"X"}'), "invalid", 25, "GET_STATUS"),
        (bin1.raw_frame(IDS["GET_STATUS"], 26, b'{"x":1}'), "invalid", 26, "GET_STATUS"),
        (bin1.raw_frame(IDS["ENABLE"], 27, b'{"ch":1,"ch":2}'), "invalid", 27, "ENABLE"),
        (bin1.raw_frame(IDS["ENABLE"], 28, b'{"ch":"1"}'), "invalid", 28, "ENABLE"),
        (bin1.raw_frame(IDS["ENABLE"], 29, b'{"ch":true}'), "invalid", 29, "ENABLE"),
        (
            bin1.raw_frame(IDS["HELLO"], 30, b'{"host":"\xc3\xa9","protocols":[0]}'),
            "invalid",
            30,
            "HELLO",
        ),
        (bin1.raw_frame(IDS["SET_TELEMETRY"], 31, b"{}"), "invalid", 31, "SET_TELEMETRY"),
        (
            bin1.raw_frame(IDS["SET_ENCODING"], 32, b'{"encoding":""}'),
            "invalid",
            32,
            "SET_ENCODING",
        ),
    ],
)
def test_each_receiving_rule(frame: bytes, reason: str, s: int | None, t: str | None) -> None:
    decoder = bin1.Bin1Decoder("host")
    event = one(decoder.feed(frame))
    assert isinstance(event, Dropped), event
    assert (event.reason, event.s, event.t) == (reason, s, t), event.detail
    assert decoder.stats[reason] == 1 and decoder.stats["received"] == 0


def test_telemetry_rows_must_be_whole() -> None:
    head = bin1.TYPE_IDS["TELEMETRY"]
    good = struct.pack("<QB", 1, 2) + struct.pack("<4f", 1, 2, 3, 4)
    assert received(bin1.raw_frame(head, 1, good), "device").d == [[1, 2], [3, 4]]  # type: ignore[attr-defined]
    for payload in (good[:-1], good + b"\x00", struct.pack("<QB", 1, 0) + b"\x00" * 4, b"\x00" * 8):
        assert dropped(bin1.raw_frame(head, 2, payload), "device").reason == "length"
    nan = struct.pack("<QB", 1, 1) + struct.pack("<f", float("nan"))
    assert dropped(bin1.raw_frame(head, 3, nan), "device").reason == "invalid"


def test_a_lone_zero_is_ignored_and_not_counted() -> None:
    decoder = bin1.Bin1Decoder("host")
    assert decoder.feed(b"\x00\x00\x00") == []
    assert sum(decoder.stats.values()) == 0
    assert [type(e) for e in decoder.feed(b"\x00" + bin1.encode(m.Heartbeat(s=1)))] == [Received]


# --------------------------------------------------------------------------
# Fuzz: nothing raises, everything dropped is counted, the stream resyncs
# --------------------------------------------------------------------------
def _count(decoder: bin1.Bin1Decoder) -> int:
    return sum(decoder.stats.values())


def test_random_byte_streams_never_raise_and_every_event_is_counted() -> None:
    rng = random.Random(4)
    for accept in ("host", "device"):
        decoder = bin1.Bin1Decoder(accept)  # type: ignore[arg-type]
        events = []
        for _ in range(3000):
            data = rng.randbytes(rng.randrange(1, 200))
            if rng.random() < 0.5:
                data += b"\x00"
            events += decoder.feed(data)
        assert _count(decoder) == len(events)
        assert all(isinstance(e, Received | Dropped) for e in events)
        assert set(decoder.stats) <= {"received", *bin1.DROP_REASONS}


def test_truncated_and_corrupted_frames_are_dropped_never_raised() -> None:
    rng = random.Random(5)
    for _ in range(3000):
        message = FACTORIES[rng.choice(sorted(HOST_TYPES))](rng, rng.randrange(65536))
        block = bytearray(cobs.encode(bin1.frame_of(message)))
        how = rng.choice(["cut", "flip", "flip-frame", "drop-byte", "extra-byte"])
        if how == "cut":
            block = block[: rng.randrange(0, len(block))]
        elif how == "flip":
            block[rng.randrange(len(block))] ^= 1 << rng.randrange(8)
        elif how == "flip-frame":
            raw = bytearray(bin1.frame_of(message))
            raw[rng.randrange(len(raw))] ^= 1 << rng.randrange(8)
            block = bytearray(cobs.encode(bytes(raw)))
        elif how == "drop-byte":
            del block[rng.randrange(len(block))]
        else:
            block.insert(rng.randrange(len(block) + 1), rng.randrange(1, 256))
        decoder = bin1.Bin1Decoder("host")
        events = decoder.feed(bytes(block) + b"\x00")
        assert _count(decoder) == len(events)
        if how == "flip-frame":  # the CRC catches every single-bit error in the frame
            assert [e.reason for e in events] == ["crc"], events  # type: ignore[union-attr]


def test_a_cobs_stream_resyncs_at_the_next_zero() -> None:
    rng = random.Random(6)
    good = bin1.encode(m.GetStatus(s=77))
    for _ in range(500):
        junk = rng.randbytes(rng.randrange(1, 700))
        decoder = bin1.Bin1Decoder("host")
        events = decoder.feed(junk + b"\x00" + good)
        assert isinstance(events[-1], Received) and events[-1].message.s == 77
        assert decoder.stats["received"] == 1 + sum(isinstance(e, Received) for e in events[:-1])
    # Junk glued to a frame (no 0x00 between) costs that frame; the next one is fine.
    decoder = bin1.Bin1Decoder("host")
    events = decoder.feed(b"\x07" * 30 + good + good)
    assert [type(e) for e in events] == [Dropped, Received]


def test_a_runaway_frame_is_counted_once_however_it_arrives() -> None:
    decoder = bin1.Bin1Decoder("host")
    events = []
    for _ in range(40):
        events += decoder.feed(b"\x07" * 100)
    events += decoder.feed(b"\x00" + bin1.encode(m.Heartbeat(s=3)))
    assert [type(e) for e in events] == [Dropped, Received]
    assert events[0].reason == "length"  # type: ignore[union-attr]
    assert decoder.stats["length"] == 1


# --------------------------------------------------------------------------
# Switching encodings on one link (SET_ENCODING, the watchdog)
# --------------------------------------------------------------------------
def test_the_decoder_switches_right_after_the_ack_even_mid_chunk() -> None:
    ack = encode(m.Ack(s=4, re=7))
    after = bin1.encode(m.Fault(s=5, code="ESTOP", msg="")) + bin1.encode(m.Ack(s=6, re=8))
    decoder = bin1.SwitchingDecoder("device")

    def switch(event: object) -> str | None:
        if (
            isinstance(event, Received)
            and isinstance(event.message, m.Ack)
            and event.message.re == 7
        ):
            return "bin1"
        return None

    events = decoder.feed(ack + after, after=switch)
    assert [e.message.t for e in events] == ["ACK", "FAULT", "ACK"]  # type: ignore[union-attr]
    assert decoder.encoding == "bin1"
    # The watchdog: FAULT in bin1, then "\n" and v0 lines.
    back = bin1.encode(m.Fault(s=9, code="WATCHDOG", msg="")) + b"\n" + encode(m.Ack(s=10, re=1))

    def fall_back(event: object) -> str | None:
        if isinstance(event, Received) and isinstance(event.message, m.Fault):
            return "json0"
        return None

    events = decoder.feed(back, after=fall_back)
    assert [e.message.t for e in events] == ["FAULT", "ACK"]  # type: ignore[union-attr]
    assert decoder.encoding == "json0"
    assert decoder.stats["received"] == 5


def test_switching_drops_a_partial_line_or_frame() -> None:
    decoder = bin1.SwitchingDecoder("host")
    decoder.feed(b'{"v":0,"s":1,')
    decoder.switch("bin1")
    decoder.switch("json0")
    assert [e.message.t for e in decoder.feed(encode(m.Heartbeat(s=2)))] == ["HEARTBEAT"]  # type: ignore[union-attr]
    with pytest.raises(ValueError):
        decoder.switch("cbor1")


def test_encode_as_and_peek_type() -> None:
    msg = m.Stop(s=1, ch=0)
    assert bin1.encode_as("json0", msg) == encode(msg)
    assert bin1.encode_as("bin1", msg) == bin1.encode(msg)
    with pytest.raises(ValueError):
        bin1.encode_as("cbor1", msg)
    assert bin1.peek_type(bin1.encode(msg)[:-1]) == "STOP"
    assert bin1.peek_type(b"\x05\x01") == ""
    assert bin1.peek_type(b"\x02\x01") == ""


def test_set_encoding_is_a_host_message_never_retried() -> None:
    assert "SET_ENCODING" in HOST_TYPES
    assert "SET_ENCODING" not in m.IDEMPOTENT_TYPES
    line = encode(m.SetEncoding(s=7, encoding="bin1"))
    assert line == b'{"v":0,"s":7,"t":"SET_ENCODING","encoding":"bin1"}*0A07\n'
    event = one(Json0Decoder("host").feed(line))
    assert isinstance(event, Received) and event.message == m.SetEncoding(s=7, encoding="bin1")


# --------------------------------------------------------------------------
# The shared vectors (firmware/test/vectors/)
# --------------------------------------------------------------------------
@pytest.fixture(scope="module")
def v0_decode() -> list:
    decode, _, _ = vectors.decode_vectors()
    return decode


def test_every_v0_message_vector_has_a_bin1_twin_that_round_trips(v0_decode: list) -> None:
    pairs = vectors.host_messages_from_v0(v0_decode)
    accepted = [v for v in v0_decode if v.expected.startswith("msg ") and "\n" not in v.expected]
    # All but the ones v0 itself can't send back unchanged (NaN or Infinity inside a
    # "motor" or "encoder" object: 3 vectors).
    assert len(pairs) >= len(accepted) - 3 and len(pairs) > 800
    for message, expected in pairs:
        wire = bin1.encode(message)
        decoded = received(wire)
        assert decoded == message  # host messages travel exactly
        assert bin1.encode(decoded) == wire
        assert vectors.summarize(Received(decoded)) == expected


def test_every_v0_encode_vector_has_a_bin1_twin_that_round_trips() -> None:
    checked = 0
    for vector in vectors.encode_vectors():
        wire = vectors.bin1_bytes_for(vector)
        if not wire:  # too long, not finite or beyond float32: nothing is sent
            continue
        decoder = bin1.Bin1Decoder("device")
        events = decoder.feed(wire)
        assert all(isinstance(e, Received) for e in events), (vector.label, events)
        assert b"".join(bin1.encode(e.message) for e in events) == wire  # type: ignore[union-attr]
        v0_events = Json0Decoder("device").feed(vector.expected)
        assert [bin1.quantize(e.message) for e in v0_events] == [  # type: ignore[union-attr]
            e.message  # type: ignore[union-attr]
            for e in events
        ], vector.label
        checked += 1
    assert checked > 250


def test_the_committed_vector_headers_are_current() -> None:
    assert vectors.OUT.read_text(encoding="utf-8") == vectors.render(), (
        "run: python tools/make_protocol_vectors.py"
    )
    assert vectors.OUT_BIN1.read_text(encoding="utf-8") == vectors.render_bin1(), (
        "run: python tools/make_protocol_vectors.py"
    )


def test_the_v0_vectors_have_set_encoding_since_the_firmware_decodes_it() -> None:
    """The firmware decodes SET_ENCODING since P6-T13, so the v0 header's vectors carry it."""
    assert "SET_ENCODING" in vectors.HOST_FACTORIES
    assert "SET_ENCODING" not in vectors.FIRMWARE_LATER
    assert "SET_ENCODING" in vectors.OUT.read_text(encoding="utf-8")
    assert "kSetEncodingLines" in vectors.OUT_BIN1.read_text(encoding="utf-8")
