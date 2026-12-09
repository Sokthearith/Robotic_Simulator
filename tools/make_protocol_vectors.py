"""Export protocol test vectors (v0 and binary v1) from the Python codec for the firmware tests.

The Python codec (``backend/src/robotic_simulator/hardware/protocol/``) is the
reference. This script feeds it thousands of lines and writes what it decided
into ``firmware/test/vectors/protocol_vectors.h``, which the Unity tests in
``firmware/test/test_protocol/`` compile in:

- **decode vectors:** bytes a host could send, and the events the Python
  ``Json0Decoder("host")`` produces when fed them one byte at a time: a
  message and its fields, a debug line, or a dropped line with its reason,
  ``s`` and ``t``. Valid messages of every type, every receiving rule of
  DEVICE_PROTOCOL.md §2, single-bit flips, 512/513-byte payloads, runaway
  lines, structural mutations with a correct CRC, and every complete example
  line in DEVICE_PROTOCOL.md.
- **encode vectors:** device -> host messages and the exact bytes ``encode()``
  (and ``split_capabilities()``) write for them, as C++ that builds the same
  message for ``Json0Encoder``.
- **float vectors:** doubles and their ``repr()``, for ``formatDouble()``.
- **CRC vectors:** random byte strings and their CRC-16/CCITT-FALSE.

Binary protocol v1 (``bin1``, ADR-0020, DEVICE_PROTOCOL.md §8) has its own
header, ``firmware/test/vectors/protocol_vectors_bin1.h``, for the firmware's
bin1 codec (P6-T13):

- **COBS vectors:** byte strings and their COBS encoding.
- **bin1 decode vectors:** frames a host could send and the events the Python
  ``Bin1Decoder("host")`` produces, fed one byte at a time, summarized exactly
  as the v0 ones. First the **twin** of every v0 decode vector that is a valid
  message: the same message in bin1, with the same summary. Then bit flips,
  truncated frames, wrong lengths, versions and types, bad fields, the
  512/513-byte limit, runaway frames and garbage.
- **bin1 encode vectors:** the twin of every v0 encode vector: the same C++
  (with the encoder as a template parameter) and the bytes the Python bin1
  encoder writes.
- **SET_ENCODING lines:** v0 lines with the new message and its edge cases,
  and what the v0 decoder makes of them. (Since P6-T13 the firmware decodes
  SET_ENCODING, so it is also in the v0 header's random vectors.)

The output is deterministic (fixed seeds). Run from the repository root:

    python tools/make_protocol_vectors.py            # write both headers
    python tools/make_protocol_vectors.py --check    # fail if a header is stale
    python tools/make_protocol_vectors.py --verify FILE
    python tools/make_protocol_vectors.py --verify-bin1 FILE

``--verify`` reads lines written by the firmware encoder (the Unity tests write
them when ``ROBOSIM_REPLIES_FILE`` is set) and checks that the Python codec
decodes every one and encodes it back to the same bytes. ``--verify-bin1``
does the same for a file of bin1 frames (each ending with ``0x00``).
"""

from __future__ import annotations

import argparse
import json
import random
import re
import string
import struct
import sys
from collections import Counter
from collections.abc import Callable, Iterable
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from robotic_simulator.hardware.protocol import (
    HOST_TYPES,
    DebugLine,
    Dropped,
    FrameTooLong,
    Json0Decoder,
    Received,
    SequenceCounter,
    bin1,
    cobs,
    crc16_ccitt_false,
    encode,
    split_capabilities,
)
from robotic_simulator.hardware.protocol import messages as m
from robotic_simulator.hardware.protocol.json0 import MAX_PAYLOAD, frame, payload_of

ROOT = Path(__file__).resolve().parent.parent
DOC = ROOT / "docs" / "DEVICE_PROTOCOL.md"
OUT = ROOT / "firmware" / "test" / "vectors" / "protocol_vectors.h"
OUT_BIN1 = ROOT / "firmware" / "test" / "vectors" / "protocol_vectors_bin1.h"

MAX_HOST = 63  # HelloMessage::host keeps this many bytes
MAX_T = 23  # DroppedLine::t keeps this many bytes
MAX_GAINS = 8  # SetGainsMessage keeps this many entries
MAX_GAIN_NAME = 23  # GainEntry::name keeps this many bytes
MAX_LINE = MAX_PAYLOAD + len("*0000\r")  # LineFramer hands out lines up to this long
U32_MAX = 2**32 - 1


# ---------------------------------------------------------------------------
# Event summaries: one text line per event, written the same way by the C++
# test (firmware/test/test_protocol/summary.cpp).
# ---------------------------------------------------------------------------
def esc(data: bytes) -> str:
    """Printable ASCII as is (but '"' and '\\'), everything else as \\xNN."""
    return "".join(chr(b) if 0x20 <= b < 0x7F and b not in b'"\\' else f"\\x{b:02x}" for b in data)


def utf8(text: str) -> bytes:
    return text.encode("utf-8", "surrogatepass")


def num(x: float) -> str:
    return format(x, ".17g")


def opt(value: object, render: Callable[[Any], str] = str) -> str:
    return "-" if value is None else render(value)


def boolean(value: bool) -> str:
    return "true" if value else "false"


def settings(obj: dict[str, Any]) -> str:
    return json.dumps(obj, separators=(",", ":"))


def summarize_message(msg: m.Message) -> str:
    t = msg.t  # type: ignore[attr-defined]
    head = f"msg {t} s={msg.s}"
    match msg:
        case m.Hello():
            return (
                f'{head} host="{esc(utf8(msg.host)[:MAX_HOST])}" '
                f"protocols={len(msg.protocols)} has0={int(0 in msg.protocols)}"
            )
        case m.ConfigureJoint():
            lim = msg.limits
            pid = (
                "-"
                if msg.pid is None
                else f"{num(msg.pid.kp)},{num(msg.pid.ki)},{num(msg.pid.kd)},"
                f"{opt(msg.pid.i_max, num)}"
            )
            text = (
                f"{head} ch={msg.ch} motor={settings(msg.motor)} "
                f"encoder={settings(msg.encoder)} "
                f"limits={num(lim.min)},{num(lim.max)},{num(lim.vel)},{num(lim.acc)} "
                f"pid={pid} stop={msg.stop_mode}"
            )
            # Phase 7's fields (ADR-0025, ADR-0029), only when one is given.
            if (msg.encoder2, msg.pid_source, msg.test_move_max) != (None, None, None):
                enc2 = "-" if msg.encoder2 is None else settings(msg.encoder2)
                text += (
                    f" encoder2={enc2} pid_source={opt(msg.pid_source)} "
                    f"test_move_max={opt(msg.test_move_max, num)}"
                )
            return text
        case m.Enable() | m.Disable() | m.GetFeedback() | m.ClearFault():
            return f"{head} ch={opt(msg.ch)}"
        case m.SetPosition():
            return (
                f"{head} ch={msg.ch} pos={num(msg.pos)} vel_max={opt(msg.vel_max, num)} "
                f"ack={opt(msg.ack, boolean)}"
            )
        case m.SetVelocity():
            return f"{head} ch={msg.ch} vel={num(msg.vel)} ack={opt(msg.ack, boolean)}"
        case m.SetTelemetry():
            return f"{head} rate={min(msg.rate_hz, U32_MAX)} fields={','.join(msg.fields)}"
        case m.Stop():
            return f"{head} ch={opt(msg.ch)} mode={msg.mode}"
        case m.SetZero():
            return f"{head} ch={msg.ch} pos={num(msg.pos)}"
        case m.SetEncoding():
            return f'{head} encoding="{esc(utf8(msg.encoding))}"'
        case m.GetGains():
            return f"{head} ch={msg.ch}"
        case m.TestMove():
            return (
                f"{head} ch={msg.ch} travel={num(msg.travel)} duty={num(msg.duty)} "
                f"timeout_ms={msg.timeout_ms}"
            )
        case m.SetGains():
            # The entries the firmware keeps: "name"=value, ".." after a cut
            # name, "+N" for the entries past MAX_GAINS.
            items = list(msg.gains.items())
            parts = []
            for key, value in items[:MAX_GAINS]:
                name = utf8(key)
                cut = ".." if len(name) > MAX_GAIN_NAME else ""
                parts.append(f'"{esc(name[:MAX_GAIN_NAME])}"{cut}={num(value)}')
            more = f" +{len(items) - MAX_GAINS}" if len(items) > MAX_GAINS else ""
            return f"{head} ch={msg.ch} n={len(items)} gains={','.join(parts)}{more}"
    return head  # GET_CAPABILITIES, GET_STATUS, HEARTBEAT


def summarize(event: Received | DebugLine | Dropped) -> str:
    if isinstance(event, Received):
        return summarize_message(event.message)
    if isinstance(event, DebugLine):
        return f'debug "{esc(utf8(event.text))}"'
    text = f"drop {event.reason}"
    if event.s is not None:
        text += f" s={event.s}"
    if event.t is not None:
        text += f' t="{esc(utf8(event.t)[:MAX_T])}"'
    return text


def decode_bytewise(data: bytes) -> list[Received | DebugLine | Dropped]:
    decoder = Json0Decoder("host")
    return [e for i in range(len(data)) for e in decoder.feed(data[i : i + 1])]


# ---------------------------------------------------------------------------
# Lines to decode
# ---------------------------------------------------------------------------
def raw_frame(payload: bytes) -> bytes:
    """``payload`` + ``*CRC`` + ``\\n``, whatever its length."""
    return b"%s*%04X\n" % (payload, crc16_ccitt_false(payload))


class Raw(str):
    """A JSON value written as is by ``dump``."""


def dump(value: Any) -> str:
    """Compact JSON like the host writes, but ``Raw`` values go in verbatim."""
    if isinstance(value, Raw):
        return str(value)
    if isinstance(value, dict):
        return "{" + ",".join(f"{json.dumps(k)}:{dump(v)}" for k, v in value.items()) + "}"
    if isinstance(value, list):
        return "[" + ",".join(dump(v) for v in value) + "]"
    return json.dumps(value)


def word(rng: random.Random, n: int = 8) -> str:
    return "".join(rng.choice(string.ascii_letters + string.digits + " _-.") for _ in range(n))


def a_float(rng: random.Random) -> float:
    return rng.choice(
        [
            0.0,
            1.0,
            -1.0,
            rng.uniform(-100, 100),
            rng.uniform(-1e-6, 1e-6),
            1e9,
            round(rng.uniform(-7, 7), 4),
            rng.uniform(-1e300, 1e300),
            2.0 ** rng.randint(-60, 60),
        ]
    )


def a_channel(rng: random.Random) -> int:
    return rng.choice([0, 1, 2, 7, 255, rng.randint(0, 255)])


def a_seq(rng: random.Random) -> int:
    return rng.choice([0, 1, 65535, rng.randrange(65536)])


def maybe(rng: random.Random, value: object) -> object:
    return value if rng.random() < 0.5 else None


def some_fields(rng: random.Random) -> list[str]:
    pool = ["pos", "vel", "cur", "err", "out", "pos2"]
    return rng.sample(pool, rng.randint(1, len(pool)))


HOST_FACTORIES: dict[str, Callable[[random.Random, int], m.Message]] = {
    "HELLO": lambda r, s: m.Hello(
        s=s, host=word(r, r.randint(0, 40)), protocols=r.choice([[0], [0, 1], [1], [2, 0]])
    ),
    "GET_CAPABILITIES": lambda r, s: m.GetCapabilities(s=s),
    "GET_STATUS": lambda r, s: m.GetStatus(s=s),
    "CONFIGURE_JOINT": lambda r, s: m.ConfigureJoint(
        s=s,
        ch=a_channel(r),
        motor=r.choice(
            [
                {"type": "stepper_closed_loop", "steps_per_rev": 200, "microsteps": 16},
                {"type": "dc", "pwm_hz": 20000, "invert": r.random() < 0.5},
                {},
            ]
        ),
        encoder=r.choice(
            [
                {"type": "as5047_spi", "cpr": r.choice([4096, 16384])},
                {"type": "quadrature", "cpr": 4000, "filter": 0.5},
                {"type": "none", "pins": [12, 13], "extra": None},
            ]
        ),
        limits=m.JointLimits(
            min=-r.uniform(0.1, 7), max=r.uniform(0.1, 7), vel=r.uniform(0.1, 20), acc=60.0
        ),
        pid=maybe(r, m.PidGains(kp=r.uniform(0, 10), ki=0.5, kd=0.05, i_max=maybe(r, 1.0))),
        stop_mode=r.choice(["decel", "hold", "disable"]),
        # Phase 7 (ADR-0025, ADR-0029)
        encoder2=maybe(
            r,
            r.choice(
                [
                    {"type": "as5600", "ratio": 5.0, "invert": r.random() < 0.5},
                    {"type": "quadrature", "cpr": 4000, "ratio": -0.2},
                    {},
                ]
            ),
        ),
        pid_source=maybe(r, r.choice(["motor", "joint"])),
        test_move_max=maybe(r, r.choice([0.2, 1.0, r.uniform(0.01, 3.0)])),
    ),
    "ENABLE": lambda r, s: m.Enable(s=s, ch=maybe(r, a_channel(r))),
    "DISABLE": lambda r, s: m.Disable(s=s, ch=maybe(r, a_channel(r))),
    "SET_POSITION": lambda r, s: m.SetPosition(
        s=s,
        ch=a_channel(r),
        pos=a_float(r),
        vel_max=maybe(r, r.uniform(0.1, 20)),
        ack=maybe(r, r.random() < 0.5),
    ),
    "SET_VELOCITY": lambda r, s: m.SetVelocity(
        s=s, ch=a_channel(r), vel=a_float(r), ack=maybe(r, r.random() < 0.5)
    ),
    "GET_FEEDBACK": lambda r, s: m.GetFeedback(s=s, ch=maybe(r, a_channel(r))),
    "SET_TELEMETRY": lambda r, s: m.SetTelemetry(
        s=s, rate_hz=r.choice([0, 1, 50, 100, 1000, 2**40]), fields=some_fields(r)
    ),
    "HEARTBEAT": lambda r, s: m.Heartbeat(s=s),
    "STOP": lambda r, s: m.Stop(
        s=s, ch=maybe(r, a_channel(r)), mode=r.choice(["decel", "hold", "disable"])
    ),
    "CLEAR_FAULT": lambda r, s: m.ClearFault(s=s, ch=maybe(r, a_channel(r))),
    "SET_ZERO": lambda r, s: m.SetZero(s=s, ch=a_channel(r), pos=a_float(r)),
    "SET_GAINS": lambda r, s: m.SetGains(
        s=s,
        ch=a_channel(r),
        gains={k: r.uniform(0, 50) for k in r.sample(["kp", "ki", "kd", "i_max"], r.randint(1, 4))},
    ),
    # ADR-0020: the firmware decodes it since P6-T13 (and NACKs an encoding it lacks).
    "SET_ENCODING": lambda r, s: m.SetEncoding(s=s, encoding=r.choice(["bin1", "json0", "bin2"])),
    # Phase 7: ADR-0027 and ADR-0029.
    "GET_GAINS": lambda r, s: m.GetGains(s=s, ch=a_channel(r)),
    "TEST_MOVE": lambda r, s: m.TestMove(
        s=s,
        ch=a_channel(r),
        travel=r.choice([0.2, -0.2, r.uniform(-3, 3) or 1.0, 1e-9]),
        duty=r.choice([0.3, 0.05, r.uniform(0.001, 0.3)]),
        timeout_ms=r.choice([1, 500, 2000, r.randint(1, 2000)]),
    ),
}

# Host types the Python codec knows but the firmware decoder doesn't yet. They
# stay out of the vectors until the firmware task that decodes them moves them
# into HOST_FACTORIES and regenerates (SET_GAINS moved with P5-T9, SET_ENCODING
# with P6-T13). None today.
FIRMWARE_LATER: dict[str, Callable[[random.Random, int], m.Message]] = {}
assert set(HOST_FACTORIES) | set(FIRMWARE_LATER) == HOST_TYPES
assert not set(HOST_FACTORIES) & set(FIRMWARE_LATER)


def random_host_message(rng: random.Random) -> m.Message:
    return HOST_FACTORIES[rng.choice(sorted(HOST_FACTORIES))](rng, a_seq(rng))


def doc_lines() -> list[tuple[str, bytes]]:
    """Every complete example line in DEVICE_PROTOCOL.md, as in test_protocol_json0.py."""
    text = DOC.read_text(encoding="utf-8")
    found = re.findall(r"^(?:([→←]) )?(\{.*\}\*[0-9A-F.]{3,4})(?:\\n)?$", text, re.M)
    lines = []
    for arrow, line in found:
        if "..." in line:
            continue  # an abbreviated example
        t = json.loads(line.rpartition("*")[0])["t"]
        side = "host" if arrow == "→" or (not arrow and t in HOST_TYPES) else "device"
        lines.append((side, line.encode() + b"\n"))
    return lines


# Payloads for each receiving rule. Everything is framed with a correct CRC
# unless the case is about framing.
ENVELOPE = '"v":0,"s":7,'
RULE_PAYLOADS: list[str] = [
    # --- JSON grammar (json.loads) ---
    '{"v":0,"s":1,"t":"HEARTBEAT",}',
    "{'v':0,'s':1,'t':'HEARTBEAT'}",
    '{v:0,"s":1,"t":"HEARTBEAT"}',
    '{"v":00,"s":1,"t":"HEARTBEAT"}',
    '{"v":0,"s":01,"t":"HEARTBEAT"}',
    '{"v":0,"s":1,"t":"HEARTBEAT"} x',
    '{"v":0,"s":1,"t":"HEARTBEAT"}{}',
    '{"v":0,"s":1,"t":"HEART\tBEAT"}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":"\\q"}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":"\\u12"}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":"\\u12g4"}',
    '/* c */{"v":0,"s":1,"t":"HEARTBEAT"}',
    '{"v":0,"s":1,"t":"HEARTBEAT"',
    '{"v":0 "s":1,"t":"HEARTBEAT"}',
    '{"v"0,"s":1,"t":"HEARTBEAT"}',
    '{"v":+1,"s":1,"t":"HEARTBEAT"}',
    '{"v":.5,"s":1,"t":"HEARTBEAT"}',
    '{"v":1.,"s":1,"t":"HEARTBEAT"}',
    '{"v":1.5e,"s":1,"t":"HEARTBEAT"}',
    '{"v":-,"s":1,"t":"HEARTBEAT"}',
    '{"v":nan,"s":1,"t":"HEARTBEAT"}',
    '{"v":-NaN,"s":1,"t":"HEARTBEAT"}',
    '{"v":infinity,"s":1,"t":"HEARTBEAT"}',
    '{"v":True,"s":1,"t":"HEARTBEAT"}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":tru}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":nulll}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":[1,]}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":[,1]}',
    '{"v":0,"s":1,"t":"HEARTBEAT",,"x":1}',
    '{,"v":0,"s":1,"t":"HEARTBEAT"}',
    '{"v":0,"s":1,"t":"HEARTBEAT":1}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":{"a"}}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":"unterminated}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":"\x7f"}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":"\x1f"}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":0x10}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":1e5.5}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":--1}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":-01}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":1E+}',
    "[",
    "{",
    "}",
    "",
    "   ",
    "null",
    "0",
    '"x"',
    "[1,2]",
    "[]",
    "{}",
    '{"v":0}',
    # --- Duplicate keys, anywhere ---
    '{"v":0,"s":1,"t":"STOP","t":"STOP"}',
    '{"v":0,"s":1,"t":"HEARTBEAT","\\u0076":0}',
    '{"v":0,"s":1,"t":"HEARTBEAT","\\u0073":1}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":{"a":1,"a":1}}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":[{"a":1},{"a":1}]}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":{"a":{"a":1},"b":{"a":2}}}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":{"a":1,"b":{"c":1},"a":2}}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":{"\\ud83d\\ude00":1,"\\ud83d\\ude00":2}}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":{"\\ud83d":1,"\\ud83d\\ude00":2}}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":{"\\/":1,"/":2}}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":{"\\n":1,"\\u000a":2}}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":{"\\n":1,"\\u000A":2}}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":{"ab":1,"a":2,"abc":3}}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":{"":1,"":2}}',
    '{"v":0,"s":1,"t":"HEARTBEAT","x":{"":1}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{"a":1,"a":1},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"m\\u0069n":0,"max":1,"vel":1,"acc":1}}',
    # --- Whitespace, escapes, key order ---
    '{ "v" : 0 , "s" : 1 , "t" : "HEARTBEAT" }',
    ' \t{"v":0,"s":1,"t":"HEARTBEAT"}\t ',
    '{"v":0,\r"s":1,"t":"HEARTBEAT"}',
    '{"t":"HEARTBEAT","s":1,"v":0}',
    '{"\\u0076":0,"s":1,"t":"HEARTBEAT"}',
    '{"v":0,"s":1,"t":"HEART\\u0042EAT"}',
    '{"v":0,"s":1,"t":"HEART\\u0062EAT"}',
    '{"v":0,"s":1,"t":"STOP","mode":"dec\\u0065l"}',
    '{"v":0,"s":1,"t":"STOP","mode":"DECEL"}',
    '{"v":0,"s":1,"t":"HELLO","host":"\\"q\\" \\\\ \\/ \\b\\f\\n\\r\\t","protocols":[0]}',
    '{"v":0,"s":1,"t":"HELLO","host":"\\u00e9\\u20ac\\ud83d\\ude00\\ud800x\\udc00",'
    '"protocols":[0]}',
    '{"v":0,"s":1,"t":"HELLO","host":"' + "h" * 100 + '","protocols":[0]}',
    '{"v":0,"s":1,"t":"HELLO","host":"","protocols":[0]}',
    '{"v":0,"s":1,"t":"HELLO","host":"\\u0000","protocols":[0]}',
    '{"v":0,"s":1,"t":"HELLO","host":"x","protocols":[99999999999999999999999,-1,0]}',
    '{"v":0,"s":1,"t":"HELLO","host":"x","protocols":[-0]}',
    # --- v: the integer 0 ---
    '{"v":false,"s":1,"t":"GET_STATUS"}',
    '{"v":0.0,"s":1,"t":"GET_STATUS"}',
    '{"v":0e0,"s":1,"t":"GET_STATUS"}',
    '{"v":"0","s":1,"t":"GET_STATUS"}',
    '{"v":null,"s":1,"t":"GET_STATUS"}',
    '{"v":NaN,"s":1,"t":"GET_STATUS"}',
    '{"v":[0],"s":1,"t":"GET_STATUS"}',
    '{"s":1,"t":"GET_STATUS"}',
    '{"v":1,"s":1,"t":"GET_STATUS"}',
    '{"v":-1,"s":1,"t":"GET_STATUS"}',
    '{"v":-0,"s":1,"t":"GET_STATUS"}',
    '{"v":18446744073709551616,"s":1,"t":"GET_STATUS"}',
    '{"v":3,"s":12,"t":"HELLO","host":"x"}',
    '{"v":1,"s":true,"t":"STOP"}',
    '{"v":1,"s":1.0,"t":"STOP"}',
    '{"v":1,"s":"1","t":"STOP"}',
    '{"v":1,"s":5,"t":7}',
    # --- t ---
    '{"v":0,"s":1}',
    '{"v":0,"s":1,"t":null}',
    '{"v":0,"s":1,"t":5}',
    '{"v":0,"s":1,"t":["STOP"]}',
    '{"v":0,"s":1,"t":"heartbeat"}',
    '{"v":0,"s":1,"t":""}',
    '{"v":0,"s":1,"t":"ACK","re":1}',
    '{"v":0,"s":1,"t":"TELEMETRY","t_us":0,"d":[]}',
    '{"v":0,"s":1,"t":"FOO_BAR_BAZ_QUUX_0123456789_LONG_NAME"}',
    '{"v":0,"s":1,"t":"HEARTBEAT "}',
    '{"v":0,"s":1,"t":"\\u00e9t\\u00e9"}',
    # --- s: an integer 0..65535, required ---
    '{"v":0,"t":"HEARTBEAT"}',
    '{"v":0,"s":-1,"t":"HEARTBEAT"}',
    '{"v":0,"s":65535,"t":"HEARTBEAT"}',
    '{"v":0,"s":65536,"t":"HEARTBEAT"}',
    '{"v":0,"s":-0,"t":"HEARTBEAT"}',
    '{"v":0,"s":1.0,"t":"HEARTBEAT"}',
    '{"v":0,"s":1e0,"t":"HEARTBEAT"}',
    '{"v":0,"s":true,"t":"HEARTBEAT"}',
    '{"v":0,"s":"1","t":"HEARTBEAT"}',
    '{"v":0,"s":null,"t":"HEARTBEAT"}',
    '{"v":0,"s":NaN,"t":"HEARTBEAT"}',
    '{"v":0,"s":99999999999999999999999,"t":"HEARTBEAT"}',
    # --- Unknown fields (extra="forbid") ---
    '{"v":0,"s":1,"t":"HEARTBEAT","oops":1}',
    '{"v":0,"s":1,"t":"HEARTBEAT","re":1}',
    '{"v":0,"s":1,"t":"GET_STATUS","ch":0}',
    '{"v":0,"s":1,"t":"GET_CAPABILITIES","x":null}',
    '{"v":0,"s":1,"t":"ENABLE","ch":0,"mode":"hold"}',
    '{"v":0,"s":1,"t":"STOP","ch":0,"mode":"hold","pos":1}',
    '{"v":0,"s":1,"t":"SET_ZERO","ch":0,"pos":0,"vel":1}',
    # --- HELLO ---
    '{"v":0,"s":1,"t":"HELLO","host":7,"protocols":[0]}',
    '{"v":0,"s":1,"t":"HELLO","host":null,"protocols":[0]}',
    '{"v":0,"s":1,"t":"HELLO","protocols":[0]}',
    '{"v":0,"s":1,"t":"HELLO","host":"x"}',
    '{"v":0,"s":1,"t":"HELLO","host":"x","protocols":[]}',
    '{"v":0,"s":1,"t":"HELLO","host":"x","protocols":0}',
    '{"v":0,"s":1,"t":"HELLO","host":"x","protocols":[0.0]}',
    '{"v":0,"s":1,"t":"HELLO","host":"x","protocols":[true]}',
    '{"v":0,"s":1,"t":"HELLO","host":"x","protocols":["0"]}',
    '{"v":0,"s":1,"t":"HELLO","host":"x","protocols":[null]}',
    '{"v":0,"s":1,"t":"HELLO","host":"x","protocols":[1,2]}',
    '{"v":0,"s":1,"t":"HELLO","host":"x","protocols":[0,[0]]}',
    '{"v":0,"s":1,"t":"HELLO","host":["x"],"protocols":[0]}',
    # --- CONFIGURE_JOINT ---
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":1,"max":-1,"vel":1,"acc":1}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":1,"max":1,"vel":1,"acc":1}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":5e-324,"vel":5e-324,"acc":1e-300}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":0,"acc":1}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":-1}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1,"jerk":1}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":Infinity,"vel":1,"acc":1}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":-1e400,"max":1,"vel":1,"acc":1}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":"0","max":1,"vel":1,"acc":1}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},"limits":[0,1,1,1]}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},"limits":null}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":[],"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":null,"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":"stepper","encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":256,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{"x":NaN,"y":-Infinity,'
    '"z":[[[[[[[[[[[[1]]]]]]]]]]]],"w":{"a":{"b":{"c":null}}}},"encoder":{"cpr":4096},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{"s":"\\u00e9\\n","n":-0,"f":1E2,'
    '"g":0.10,"b":99999999999999999999999},"encoder":{ "a" : 1 },'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"encoder":{"type":"quadrature"},'
    '"motor":{"type":"stepper"},"limits":{"acc":1,"vel":1,"max":1,"min":0}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"pid":null,"stop_mode":"hold"}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"stop_mode":null}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"stop_mode":"brake"}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"pid":{"kp":1,"ki":0,"kd":0}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"pid":{"kp":1,"ki":0,"kd":0,"i_max":null}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"pid":{"kp":1,"ki":-0.0,"kd":0,"i_max":0}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"pid":{"kp":-1,"ki":0,"kd":0}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"pid":{"kp":1,"ki":0,"kd":0,"i_max":-1}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"pid":{"kp":1,"ki":0}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"pid":{"kp":1,"ki":0,"kd":0,"kf":1}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"pid":{"kp":true,"ki":0,"kd":0}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"pid":[1,0,0]}',
    # --- Optional channel: ENABLE, DISABLE, GET_FEEDBACK, CLEAR_FAULT ---
    '{"v":0,"s":1,"t":"ENABLE"}',
    '{"v":0,"s":1,"t":"ENABLE","ch":null}',
    '{"v":0,"s":1,"t":"ENABLE","ch":0.0}',
    '{"v":0,"s":1,"t":"ENABLE","ch":-1}',
    '{"v":0,"s":1,"t":"ENABLE","ch":255}',
    '{"v":0,"s":1,"t":"ENABLE","ch":256}',
    '{"v":0,"s":1,"t":"ENABLE","ch":"0"}',
    '{"v":0,"s":1,"t":"DISABLE","ch":false}',
    '{"v":0,"s":1,"t":"DISABLE","ch":[0]}',
    '{"v":0,"s":1,"t":"GET_FEEDBACK","ch":3}',
    '{"v":0,"s":1,"t":"GET_FEEDBACK","ch":NaN}',
    '{"v":0,"s":1,"t":"CLEAR_FAULT","ch":-0}',
    '{"v":0,"s":1,"t":"CLEAR_FAULT","ch":99999999999999999999999}',
    # --- SET_POSITION / SET_VELOCITY / SET_ZERO ---
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":NaN}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":Infinity}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":-Infinity}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0}',
    '{"v":0,"s":1,"t":"SET_POSITION","pos":0}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":-1,"pos":0}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":"0","pos":"1.5"}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":true,"pos":1}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":"1"}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":true}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":null}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":[1]}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":1}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":-0}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":-0.0}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":1e400}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":1e309}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":1e308}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":1.7976931348623157e308}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":1.7976931348623159e308}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":1e-400}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":4.9406564584124654e-324}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":2.4703282292062328e-324}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":2.4703282292062327e-324}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":9007199254740993}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":9223372036854775808}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":-9223372036854775809}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":' + "1" * 309 + "}",
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":' + "1" * 308 + "}",
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":0.' + "3" * 400 + "}",
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":1.5708,"vel_max":0}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":1.5708,"vel_max":-1}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":1.5708,"vel_max":null}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":1.5708,"vel_max":5e-324}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":1.5708,"vel_max":"2"}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":1.5708,"ack":false}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":1.5708,"ack":null}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":1.5708,"ack":0}',
    '{"v":0,"s":1,"t":"SET_POSITION","ch":0,"pos":1.5708,"ack":"false"}',
    '{"v":0,"s":1,"t":"SET_VELOCITY","ch":0,"vel":1,"ack":0}',
    '{"v":0,"s":1,"t":"SET_VELOCITY","ch":0,"vel":-2.5,"ack":true}',
    '{"v":0,"s":1,"t":"SET_VELOCITY","ch":0}',
    '{"v":0,"s":1,"t":"SET_VELOCITY","ch":0,"vel":1,"vel_max":2}',
    '{"v":0,"s":1,"t":"SET_ZERO","ch":0}',
    '{"v":0,"s":1,"t":"SET_ZERO","ch":0,"pos":null}',
    '{"v":0,"s":1,"t":"SET_ZERO","ch":1,"pos":-3.14159}',
    # --- SET_GAINS (ADR-0011): any names, at least one, values finite and >= 0 ---
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"kp":1.5}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":3,"gains":{"kp":0,"ki":-0,"kd":-0.0,"i_max":1e3}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"pos_gain":20,"vel_gain":0.16}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"kp":-1}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"kp":-1e-300}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"kp":1,"ki":-0.5}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"kp":true}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"kp":null}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"kp":"1"}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"kp":[1]}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"kp":{"a":1}}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"kp":1e400}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"kp":NaN}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"kp":Infinity}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"kp":1e300}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"kp":99999999999999999999999}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"kp":1,"kp":2}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"kp":1,"k\\u0070":2}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"\\u006bp":1}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"":1}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"a\\u0000b":1}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"caf\\u00e9":1,"\\ud83d\\ude00":2}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"' + "x" * 23 + '":1}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"' + "x" * 24 + '":1}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"' + "x" * 22 + '\\u00e9":1}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"' + "y" * 300 + '":1}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{'
    + ",".join(f'"g{i}":{i}' for i in range(8))
    + "}}",
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{'
    + ",".join(f'"g{i}":{i}' for i in range(9))
    + "}}",
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{'
    + ",".join(f'"{i}":0' for i in range(90))
    + "}}",
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":[1]}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":null}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":"kp"}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0}',
    '{"v":0,"s":1,"t":"SET_GAINS","gains":{"kp":1}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":256,"gains":{"kp":1}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":-1,"gains":{"kp":1}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":null,"gains":{"kp":1}}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"kp":1},"x":1}',
    '{"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"kp":1},"gains":{"ki":1}}',
    # --- SET_TELEMETRY ---
    '{"v":0,"s":1,"t":"SET_TELEMETRY","rate_hz":100,"fields":["pos","torque"]}',
    '{"v":0,"s":1,"t":"SET_TELEMETRY","rate_hz":"100","fields":["pos"]}',
    '{"v":0,"s":1,"t":"SET_TELEMETRY","rate_hz":100.0,"fields":["pos"]}',
    '{"v":0,"s":1,"t":"SET_TELEMETRY","rate_hz":-1,"fields":["pos"]}',
    '{"v":0,"s":1,"t":"SET_TELEMETRY","rate_hz":0,"fields":["pos"]}',
    '{"v":0,"s":1,"t":"SET_TELEMETRY","rate_hz":4294967295,"fields":["pos"]}',
    '{"v":0,"s":1,"t":"SET_TELEMETRY","rate_hz":4294967296,"fields":["pos"]}',
    '{"v":0,"s":1,"t":"SET_TELEMETRY","rate_hz":99999999999999999999999,"fields":["pos"]}',
    '{"v":0,"s":1,"t":"SET_TELEMETRY","rate_hz":-99999999999999999999999,"fields":["pos"]}',
    '{"v":0,"s":1,"t":"SET_TELEMETRY","rate_hz":100,"fields":[]}',
    '{"v":0,"s":1,"t":"SET_TELEMETRY","rate_hz":100,"fields":"pos"}',
    '{"v":0,"s":1,"t":"SET_TELEMETRY","rate_hz":100,"fields":["pos","pos","pos"]}',
    '{"v":0,"s":1,"t":"SET_TELEMETRY","rate_hz":100,"fields":["POS"]}',
    '{"v":0,"s":1,"t":"SET_TELEMETRY","rate_hz":100,"fields":[null]}',
    '{"v":0,"s":1,"t":"SET_TELEMETRY","rate_hz":100}',
    '{"v":0,"s":1,"t":"SET_TELEMETRY","fields":["pos"]}',
    '{"v":0,"s":1,"t":"SET_TELEMETRY","rate_hz":100,"fields":[' + ",".join(['"out"'] * 76) + "]}",
    # --- Phase 7: CONFIGURE_JOINT's encoder2, pid_source, test_move_max ---
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"encoder2":{"type":"as5600","ratio":5},'
    '"pid_source":"joint","test_move_max":0.2}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"encoder2":null,"pid_source":null,'
    '"test_move_max":null}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"pid_source":"motor"}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"pid_source":"foo"}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"pid_source":"JOINT"}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"pid_source":1}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"test_move_max":0}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"test_move_max":-0.1}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"test_move_max":"0.2"}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"test_move_max":true}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"test_move_max":1e-300}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"encoder2":[]}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"encoder2":"as5600"}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"encoder2":{"a":1,"a":2}}',
    '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{},"encoder":{},'
    '"limits":{"min":0,"max":1,"vel":1,"acc":1},"encoder2":{"type":"as5600"},'
    '"encoder2":{}}',
    # --- Phase 7: GET_GAINS, TEST_MOVE ---
    '{"v":0,"s":1,"t":"GET_GAINS","ch":0}',
    '{"v":0,"s":1,"t":"GET_GAINS","ch":255}',
    '{"v":0,"s":1,"t":"GET_GAINS"}',
    '{"v":0,"s":1,"t":"GET_GAINS","ch":null}',
    '{"v":0,"s":1,"t":"GET_GAINS","ch":0,"gains":{}}',
    '{"v":0,"s":1,"t":"TEST_MOVE","ch":1,"travel":-0.2,"duty":0.3,"timeout_ms":2000}',
    '{"v":0,"s":1,"t":"TEST_MOVE","ch":1,"travel":1,"duty":0.1,"timeout_ms":1}',
    '{"v":0,"s":1,"t":"TEST_MOVE","ch":1,"travel":0.2,"duty":0.31,"timeout_ms":500}',
    '{"v":0,"s":1,"t":"TEST_MOVE","ch":1,"travel":0.2,"duty":0.30000000000000004,"timeout_ms":5}',
    '{"v":0,"s":1,"t":"TEST_MOVE","ch":1,"travel":0.2,"duty":0,"timeout_ms":500}',
    '{"v":0,"s":1,"t":"TEST_MOVE","ch":1,"travel":0.2,"duty":-0.1,"timeout_ms":500}',
    '{"v":0,"s":1,"t":"TEST_MOVE","ch":1,"travel":0.2,"duty":5e-324,"timeout_ms":500}',
    '{"v":0,"s":1,"t":"TEST_MOVE","ch":1,"travel":0.2,"duty":0.1,"timeout_ms":0}',
    '{"v":0,"s":1,"t":"TEST_MOVE","ch":1,"travel":0.2,"duty":0.1,"timeout_ms":2001}',
    '{"v":0,"s":1,"t":"TEST_MOVE","ch":1,"travel":0.2,"duty":0.1,"timeout_ms":500.0}',
    '{"v":0,"s":1,"t":"TEST_MOVE","ch":1,"travel":0.2,"duty":0.1,"timeout_ms":true}',
    '{"v":0,"s":1,"t":"TEST_MOVE","ch":1,"travel":0.2,"duty":0.1,"timeout_ms":"500"}',
    '{"v":0,"s":1,"t":"TEST_MOVE","ch":1,"travel":0,"duty":0.1,"timeout_ms":500}',
    '{"v":0,"s":1,"t":"TEST_MOVE","ch":1,"travel":-0.0,"duty":0.1,"timeout_ms":500}',
    '{"v":0,"s":1,"t":"TEST_MOVE","ch":1,"travel":1e400,"duty":0.1,"timeout_ms":500}',
    '{"v":0,"s":1,"t":"TEST_MOVE","ch":1,"travel":"0.2","duty":0.1,"timeout_ms":500}',
    '{"v":0,"s":1,"t":"TEST_MOVE","ch":1,"travel":null,"duty":0.1,"timeout_ms":500}',
    '{"v":0,"s":1,"t":"TEST_MOVE","ch":1,"duty":0.1,"timeout_ms":500}',
    '{"v":0,"s":1,"t":"TEST_MOVE","ch":1,"travel":0.2,"timeout_ms":500}',
    '{"v":0,"s":1,"t":"TEST_MOVE","ch":1,"travel":0.2,"duty":0.1}',
    '{"v":0,"s":1,"t":"TEST_MOVE","travel":0.2,"duty":0.1,"timeout_ms":500}',
    '{"v":0,"s":1,"t":"TEST_MOVE","ch":1,"travel":0.2,"duty":0.1,"timeout_ms":500,"x":1}',
    '{"v":0,"s":1,"t":"TEST_MOVE","ch":1,"travel":0.2,"duty":0.1,"timeout_ms":99999999999999999999999}',
    '{"v":0,"s":1,"t":"SET_TELEMETRY","rate_hz":100,"fields":["pos","pos2"]}',
    '{"v":0,"s":1,"t":"SET_TELEMETRY","rate_hz":100,"fields":["pos3"]}',
    # --- STOP ---
    '{"v":0,"s":1,"t":"STOP"}',
    '{"v":0,"s":1,"t":"STOP","mode":"brake"}',
    '{"v":0,"s":1,"t":"STOP","mode":null}',
    '{"v":0,"s":1,"t":"STOP","mode":1}',
    '{"v":0,"s":1,"t":"STOP","ch":2,"mode":"disable"}',
    '{"v":0,"s":1,"t":"STOP","ch":null,"mode":"hold"}',
]


def rule_lines() -> list[bytes]:
    lines = [raw_frame(p.encode("ascii")) for p in RULE_PAYLOADS]
    # Deep nesting: legal JSON. Inside "motor" it is accepted, elsewhere invalid.
    deep = "[" * 120 + "]" * 120
    lines.append(raw_frame(b'{"v":0,"s":1,"t":"HEARTBEAT","x":%s}' % deep.encode()))
    lines.append(
        raw_frame(
            (
                '{"v":0,"s":1,"t":"CONFIGURE_JOINT","ch":0,"motor":{"x":%s},"encoder":{},'
                '"limits":{"min":0,"max":1,"vel":1,"acc":1}}' % ("[" * 150 + "]" * 150)
            ).encode()
        )
    )
    lines.append(raw_frame(b'{"v":0,"s":1,"t":"HEARTBEAT","x":' + b"[" * 250 + b"]" * 250 + b"}"))
    lines.append(raw_frame(b'{"v":0,"s":1,"t":"HEARTBEAT","x":' + b"[" * 230 + b"]" * 229 + b"}"))
    # NUL bytes are ASCII, but never valid JSON outside... or inside a string.
    lines.append(raw_frame(b'{"v":0,"s":1,"t":"HEART\x00BEAT"}'))
    lines.append(raw_frame(b'{"v":0,"s":1,\x00"t":"HEARTBEAT"}'))
    return lines


def payload_of_size(n: int) -> bytes:
    head = b'{"v":0,"s":1,"t":"HELLO","protocols":[0],"host":"'
    tail = b'"}'
    return head + b"x" * (n - len(head) - len(tail)) + tail


def framing_lines() -> list[bytes]:
    payload = b'{"v":0,"s":1,"t":"HEARTBEAT"}'
    crc = b"%04X" % crc16_ccitt_false(payload)
    good = payload + b"*" + crc
    lines = [
        good + b"\n",
        good + b"\r\n",
        good + b"\r\r\n",
        b"\r" + good + b"\n",
        b" " + good + b"\n",
        good + b" \n",
        payload + b"\n",
        payload + b"*\n",
        payload + b"*" + crc[:3] + b"\n",
        payload + b"*" + crc + b"0\n",
        payload + b"*" + crc.lower() + b"\n",
        payload + b"*0000\n",
        payload + b"*GHIJ\n",
        payload + b"* " + crc[:3] + b"\n",
        payload + b"*+" + crc[:3] + b"\n",
        payload + b"**" + crc + b"\n",
        payload + b"*" + crc + b"*" + crc + b"\n",
        b"*FFFF\n",  # an empty payload: valid CRC, not JSON
        b"*\n",
        b"\n",
        b"\r\n",
        b"\r\r\n",
        b"#\n",
        b"# boot ok, fw 0.3.1\r\n",
        b'#{"v":0}\n',
        b"#  \t spaced \x0b\x0c\x1c\x1d\x1e\x1f \n",
        b"# caf\xc3\xa9\n",
        b"#" + good + b"\n",
        b'{"v":0,"s":1,"t":"H\xc3\xa9"}*0000\n',
        payload + b"*" + crc[:3] + b"\xc0\n",
        b"\x80\n",
        b"\x00\n",
        b"\x00" + good + b"\n",
        frame(b"[1,2]"),
        frame(b'{"v":1,"s":5,"t":"HEARTBEAT"}'),
        frame(b'{"v":0,"s":6,"t":"ACK","re":1}'),
        frame(b'{"v":0,"s":7,"t":"HEARTBEAT","oops":1}'),
        # The payload may contain '*': the CRC follows the last one.
        frame(b'{"v":0,"s":8,"t":"HELLO","host":"a*b","protocols":[0]}'),
        raw_frame(b'{"v":0,"s":9,"t":"HELLO","host":"a*b","protocols":[0]}*'),
        # 512 bytes of payload pass, 513 don't.
        frame(payload_of_size(MAX_PAYLOAD)),
        payload_of_size(MAX_PAYLOAD) + b"*%04X\r\n" % crc16_ccitt_false(payload_of_size(512)),
        raw_frame(payload_of_size(MAX_PAYLOAD + 1)),
        raw_frame(payload_of_size(MAX_PAYLOAD + 2)),
        raw_frame(payload_of_size(MAX_PAYLOAD - 1)),
        raw_frame(payload_of_size(MAX_PAYLOAD + 1))[:-1] + b"\r\n",
        b"z" * 517 + b"\n",
        b"z" * 518 + b"\n",
        b"z" * 519 + b"\n",
        b"z" * 517 + b"\r\n",
        b"z" * 518 + b"\r\n",
        b"z" * 600 + b"\n",
        # A "#" line obeys the line limit too: 518 bytes before "\n" is debug,
        # longer is too long, however the bytes arrive.
        b"#" + b"d" * 517 + b"\n",
        b"#" + b"d" * 516 + b"\r\n",
        b"#" + b"d" * 518 + b"\n",
        b"# " + b"d" * 600 + b"\n",
        # UTF-16/32 payloads with a valid CRC: NUL bytes are ASCII but not
        # JSON (json.loads(bytes) would have guessed the encoding); with a
        # byte order mark they aren't ASCII.
        frame('{"v":0,"s":1,"t":"HEARTBEAT"}'.encode("utf-16-le")),
        frame('{"v":0,"s":1,"t":"HEARTBEAT"}'.encode("utf-16-be")),
        frame('{"v":0,"s":1,"t":"HEARTBEAT"}'.encode("utf-32-le")),
        frame('{"v":0,"s":1,"t":"HEARTBEAT"}'.encode("utf-16")),
        frame('{"v":0,"s":1,"t":"HEARTBEAT"}'.encode("utf-8-sig")),
        # "s" outside 0..65535 is not kept: a NACK can't answer it.
        frame(b'{"v":0,"s":70000,"t":"STOP"}'),
        frame(b'{"v":1,"s":70000,"t":"STOP"}'),
        frame(b'{"v":1,"s":65536,"t":"STOP"}'),
        frame(b'{"v":1,"s":65535,"t":"STOP"}'),
        frame(b'{"v":1,"s":-1,"t":"STOP"}'),
        b"y" * 5000 + b"\n" + good + b"\n",
        b"x" * 3000 + b"more junk\n" + good + b"\n",
    ]
    return lines


def bit_flips(rng: random.Random, sources: list[bytes], count: int) -> list[bytes]:
    out = []
    for _ in range(count):
        line = rng.choice(sources)
        bad = bytearray(line)
        flips = 1 if rng.random() < 0.8 else 2
        for _ in range(flips):
            bad[rng.randrange(len(line) - 1)] ^= 1 << rng.randrange(8)  # not the final "\n"
        out.append(bytes(bad))
    return out


RAW_VALUES = [
    "0",
    "1",
    "-1",
    "-0",
    "0.0",
    "1.0",
    "1.5",
    "-2.5",
    "1e3",
    "1E-3",
    "1e400",
    "-1e400",
    "1e309",
    "5e-324",
    "0.1",
    "255",
    "256",
    "65535",
    "65536",
    "-65536",
    "4294967296",
    "9007199254740993",
    "99999999999999999999999",
    "-99999999999999999999999",
    "1.7976931348623157e308",
    "true",
    "false",
    "null",
    '"x"',
    '""',
    '"decel"',
    '"hold"',
    '"disable"',
    '"pos"',
    '"\\u0070os"',
    '"1.5"',
    '"0"',
    '"HEARTBEAT"',
    '"STOP"',
    "[]",
    "[0]",
    '["pos"]',
    '["pos","vel"]',
    "[1,2]",
    "[0.5]",
    "{}",
    '{"a":1}',
    '{"min":0,"max":1,"vel":1,"acc":1}',
    '{"kp":1,"ki":0,"kd":0}',
    "NaN",
    "Infinity",
    "-Infinity",
]
EXTRA_KEYS = ["x", "re", "ch", "pos", "vel", "mode", "ack", "", "V", "é", "t ", "fields"]


def paths(obj: Any, prefix: tuple[Any, ...] = ()) -> Iterable[tuple[Any, ...]]:
    """Every key path into nested dicts and lists."""
    if isinstance(obj, dict):
        for k, v in obj.items():
            yield (*prefix, k)
            yield from paths(v, (*prefix, k))
    elif isinstance(obj, list):
        for i, v in enumerate(obj):
            yield (*prefix, i)
            yield from paths(v, (*prefix, i))


def container_at(obj: Any, path: tuple[Any, ...]) -> Any:
    for step in path[:-1]:
        obj = obj[step]
    return obj


def structural_mutation(rng: random.Random, message: m.Message) -> bytes:
    """A valid message changed in one JSON-aware way, framed with a correct CRC."""
    data: Any = json.loads(payload_of(message))
    kind = rng.randrange(9)
    all_paths = list(paths(data))
    if kind == 0:  # a value replaced by an arbitrary JSON value
        path = rng.choice(all_paths)
        container_at(data, path)[path[-1]] = Raw(rng.choice(RAW_VALUES))
    elif kind == 1:  # an unknown field, at the top or nested
        dicts = [()] + [p for p in all_paths if isinstance(container_at(data, (*p, 0)), dict)]
        target = container_at(data, (*rng.choice(dicts), None))
        target[rng.choice(EXTRA_KEYS)] = Raw(rng.choice(RAW_VALUES))
    elif kind == 2:  # a field removed
        keyed = [p for p in all_paths if isinstance(p[-1], str)]
        path = rng.choice(keyed)
        del container_at(data, path)[path[-1]]
    elif kind == 3:  # a field repeated: a duplicate key (maybe escaped)
        keyed = [p for p in all_paths if isinstance(p[-1], str)]
        path = rng.choice(keyed)
        key = path[-1]
        container = container_at(data, path)
        spelled = "".join(f"\\u{ord(c):04x}" for c in key) if key and rng.random() < 0.5 else key
        text = dump(data)
        item = f"{json.dumps(key)}:{dump(container[key])}"
        dup = f'"{spelled}":{dump(container[key])}'
        return raw_frame(text.replace(item, f"{item},{dup}", 1).encode())
    elif kind == 4:  # whitespace sprinkled between tokens
        text = dump(data)
        spaced = re.sub(r"([,:{}\[\]])", lambda mm: rng.choice(["", " ", "\t", "\r"]) + mm[1], text)
        return raw_frame(spaced.encode())
    text = dump(data).encode()
    pos = rng.randrange(len(text))
    alphabet = b"{}[]\",:0123456789.-+eE tfnulNaIy\\/u xX'#*"
    if kind == 5:  # a byte deleted
        text = text[:pos] + text[pos + 1 :]
    elif kind == 6:  # a byte inserted
        text = text[:pos] + bytes([rng.choice(alphabet)]) + text[pos:]
    elif kind == 7:  # a byte replaced
        text = text[:pos] + bytes([rng.choice(alphabet)]) + text[pos + 1 :]
    else:  # a key spelled with an escape
        keys = [mm.start() for mm in re.finditer(rb'"[a-z_]+":', text)]
        if keys:
            start = rng.choice(keys) + 1
            text = text[:start] + b"\\u%04x" % text[start] + text[start + 1 :]
    return raw_frame(text)


@dataclass
class DecodeVector:
    data: bytes
    expected: str
    chunk_dependent: bool
    """Leave it out of whole-line tests: Python decides differently when fed the
    whole line at once than one byte at a time. A line longer than ``MAX_LINE``
    isn't one of these: it is ``too_long`` either way (``decodeLine()`` checks
    the length first, "#" lines too)."""


def decode_vectors() -> tuple[list[DecodeVector], dict[str, int], int]:
    rng = random.Random(20261207)
    lines: list[bytes] = []
    docs = doc_lines()
    lines += [line for _, line in docs]
    valid = [encode(random_host_message(rng)) for _ in range(400)]
    for t in sorted(HOST_FACTORIES):  # every type, with s = 0 and 65535 too
        valid += [encode(HOST_FACTORIES[t](rng, s)) for s in (0, 65535)]
    lines += valid
    lines += rule_lines()
    lines += framing_lines()
    lines += bit_flips(rng, valid + [line for _, line in docs], 500)
    for _ in range(1300):
        lines.append(structural_mutation(rng, random_host_message(rng)))

    vectors = []
    stream = Json0Decoder("host")  # all lines, one byte at a time, like a device reads
    for line in lines:
        events = [summarize(e) for e in decode_bytewise(line)]
        whole = [summarize(e) for e in Json0Decoder("host").feed(line)]
        for i in range(len(line)):
            stream.feed(line[i : i + 1])
        vectors.append(DecodeVector(line, "\n".join(events), events != whole))
    accepted = sum(v.expected.startswith("msg ") for v in vectors)
    return vectors, dict(stream.stats), accepted


# ---------------------------------------------------------------------------
# Device -> host messages to encode
# ---------------------------------------------------------------------------
def cpp_string(data: bytes) -> str:
    """A C++ string literal for ``data`` (octal escapes never run on)."""
    out = []
    for b in data:
        if b in b'"\\':
            out.append("\\" + chr(b))
        elif 0x20 <= b < 0x7F and b != ord("?"):  # "?" could start a trigraph
            out.append(chr(b))
        else:
            out.append(f"\\{b:03o}")
    return '"' + "".join(out) + '"'


def cpp_double(x: float) -> str:
    if x != x:
        return "NAN"
    if abs(x) == float("inf"):
        return "INFINITY" if x > 0 else "-INFINITY"
    if x == 0:
        return "-0.0" if struct.pack(">d", x)[0] & 0x80 else "0.0"
    return x.hex()


TELEMETRY_ENUM = {
    "pos": "TelemetryField::Pos",
    "vel": "TelemetryField::Vel",
    "cur": "TelemetryField::Cur",
    "err": "TelemetryField::Err",
    "out": "TelemetryField::Out",
    "pos2": "TelemetryField::Pos2",
}
TEST_MOVE_END_ENUM = {
    "travel": "TestMoveEnd::Travel",
    "timeout": "TestMoveEnd::Timeout",
    "stopped": "TestMoveEnd::Stopped",
}
STATE_ENUM = {
    "idle": "DeviceState::Idle",
    "enabled": "DeviceState::Enabled",
    "fault": "DeviceState::Fault",
    "estop": "DeviceState::Estop",
}


class Cpp:
    """Builds the body of one encode vector function."""

    def __init__(self) -> None:
        self.lines: list[str] = []
        self.n = 0

    def name(self, stem: str) -> str:
        self.n += 1
        return f"{stem}{self.n}"

    def strings(self, items: list[str]) -> str:
        if not items:
            return "StringList{nullptr, 0}"
        name = self.name("str")
        values = ", ".join(cpp_string(utf8(s)) for s in items)
        self.lines.append(f"  static const char* const {name}[] = {{{values}}};")
        return f"StringList{{{name}, {len(items)}}}"

    def array(self, items: list[str]) -> str:
        """A ``const char* const[]`` of ``items``, by name (nullptr when empty)."""
        if not items:
            return "nullptr"
        name = self.name("str")
        values = ", ".join(cpp_string(utf8(s)) for s in items)
        self.lines.append(f"  static const char* const {name}[] = {{{values}}};")
        return name

    def optional_strings(self, items: list[str] | None) -> str:
        """None: a list the encoder leaves out (items nullptr); [] is written."""
        if items is None:
            return "StringList{nullptr, 0}"
        if items:
            return self.strings(items)
        name = self.name("str")
        self.lines.append(f"  static const char* const {name}[] = {{nullptr}};")
        return f"StringList{{{name}, 0}}"

    def text(self, value: str | None) -> str:
        return "nullptr" if value is None else cpp_string(utf8(value))


def cpp_for(message: m.Message, seq: int) -> str:
    """C++ statements that encode ``message`` with a Json0Encoder starting at ``seq``."""
    c = Cpp()
    body = c.lines
    body.append(f"  Json0Encoder e({seq});")
    match message:
        case m.HelloAck():
            encodings = c.strings(message.encodings)
            body += [
                "  HelloAck x{};",
                f"  x.re = {message.re};",
                f"  x.device = {c.text(message.device)};",
                f"  x.board = {c.text(message.board)};",
                f"  x.fw = {c.text(message.fw)};",
                f"  x.protocol = {message.protocol};",
                f"  x.uid = {c.text(message.uid)};",
                f"  x.channels = {message.channels};",
                f"  x.encodings = {encodings};",
                "  out.add(e, e.helloAck(x));",
            ]
        case m.Capabilities():
            rows = []
            for ch in message.channels:
                tel = c.name("tel")
                if ch.telemetry:
                    fields = ", ".join(TELEMETRY_ENUM[f] for f in ch.telemetry)
                    body.append(f"  static const TelemetryField {tel}[] = {{{fields}}};")
                else:
                    tel = "nullptr"
                rows.append(
                    f"{{{ch.ch}, {c.strings(ch.motor)}, {c.strings(ch.encoder)}, "
                    f"{c.strings(ch.control)}, {tel}, {len(ch.telemetry)}, {ch.max_rate_hz}, "
                    f"{c.optional_strings(ch.gains)}, {c.optional_strings(ch.encoder2)}}}"
                )
            channels = "nullptr"
            if rows:
                channels = c.name("chans")
                body.append(
                    f"  static const ChannelCapabilities {channels}[] = {{" + ", ".join(rows) + "};"
                )
            features = c.strings(message.features)
            body += [
                "  Capabilities x{};",
                f"  x.re = {message.re};",
                f"  x.channels = {channels};",
                f"  x.channel_count = {len(message.channels)};",
                f"  x.watchdog_ms = {message.watchdog_ms};",
                f"  x.max_telemetry_hz = {message.max_telemetry_hz};",
                f"  x.features = {features};",
                "  size_t next = 0;",
                "  do {",
                "    const size_t n = e.capabilities(x, &next);",
                "    out.add(e, n);",
                "    if (n == 0) break;",
                "  } while (next < x.channel_count);",
            ]
        case m.Status():
            rows = [
                f"{{{str(ch.enabled).lower()}, {c.text(ch.fault)}, {str(ch.homed).lower()}}}"
                for ch in message.channels
            ]
            channels = "nullptr"
            if rows:
                channels = c.name("chans")
                body.append(
                    f"  static const ChannelStatus {channels}[] = {{" + ", ".join(rows) + "};"
                )
            body += [
                "  Status x{};",
                f"  x.re = {message.re};",
                f"  x.state = {STATE_ENUM[message.state]};",
                f"  x.channels = {channels};",
                f"  x.channel_count = {len(message.channels)};",
                f"  x.uptime_ms = {message.uptime_ms}ULL;",
            ]
            if message.vbus is not None:
                body += ["  x.has_vbus = true;", f"  x.vbus = {cpp_double(message.vbus)};"]
            body.append("  out.add(e, e.status(x));")
        case m.Ack():
            body.append(f"  out.add(e, e.ack({message.re}));")
        case m.Nack():
            body.append(
                f"  out.add(e, e.nack({message.re}, {c.text(message.code)}, "
                f"{c.text(message.msg)}));"
            )
        case m.Feedback():
            body.append("  Feedback x{};")
            if message.re is not None:
                body += ["  x.has_re = true;", f"  x.re = {message.re};"]
            body += [
                f"  x.ch = {message.ch};",
                f"  x.pos = {cpp_double(message.pos)};",
                f"  x.vel = {cpp_double(message.vel)};",
            ]
            if message.cur is not None:
                body += ["  x.has_cur = true;", f"  x.cur = {cpp_double(message.cur)};"]
            body += [f"  x.t_us = {message.t_us}ULL;", "  out.add(e, e.feedback(x));"]
        case m.Telemetry():
            cols = len(message.d[0]) if message.d else 0
            values = "nullptr"
            flat = [v for row in message.d for v in row]
            if flat:
                values = c.name("vals")
                body.append(
                    f"  static const double {values}[] = {{"
                    + ", ".join(cpp_double(v) for v in flat)
                    + "};"
                )
            body += [
                "  Telemetry x{};",
                f"  x.t_us = {message.t_us}ULL;",
                f"  x.values = {values};",
                f"  x.rows = {len(message.d)};",
                f"  x.cols = {cols};",
                "  out.add(e, e.telemetry(x));",
            ]
        case m.Gains():
            names = list(message.gains)
            values = "nullptr"
            if names:
                values = c.name("vals")
                body.append(
                    f"  static const double {values}[] = {{"
                    + ", ".join(cpp_double(v) for v in message.gains.values())
                    + "};"
                )
            body += [
                "  Gains x{};",
                f"  x.re = {message.re};",
                f"  x.ch = {message.ch};",
                f"  x.names = {c.array(names)};",
                f"  x.values = {values};",
                f"  x.count = {len(names)};",
                "  out.add(e, e.gains(x));",
            ]
        case m.TestMoveDone():
            body += [
                "  TestMoveDone x{};",
                f"  x.ch = {message.ch};",
                f"  x.end = {TEST_MOVE_END_ENUM[message.end]};",
                f"  x.moved = {cpp_double(message.moved)};",
            ]
            if message.moved2 is not None:
                body += ["  x.has_moved2 = true;", f"  x.moved2 = {cpp_double(message.moved2)};"]
            body += [f"  x.ms = {message.ms}u;", "  out.add(e, e.testMoveDone(x));"]
        case m.Fault():
            body.append("  Fault x{};")
            if message.ch is not None:
                body += ["  x.has_ch = true;", f"  x.ch = {message.ch};"]
            body += [
                f"  x.code = {c.text(message.code)};",
                f"  x.msg = {c.text(message.msg)};",
                "  out.add(e, e.fault(x));",
            ]
        case _:
            raise TypeError(message)
    return "\n".join(body)


def python_lines(message: m.Message, seq: int) -> bytes:
    """What the Python codec sends for ``message`` when its counter is at ``seq``."""
    try:
        if isinstance(message, m.Capabilities):
            parts = split_capabilities(message, SequenceCounter(seq))
            return b"".join(encode(p) for p in parts)
        return encode(message.model_copy(update={"s": seq}))
    except (FrameTooLong, ValueError):
        return b""  # too long or not finite: nothing is sent


def a_text(rng: random.Random) -> str:
    """A device string: mostly plain, sometimes with quotes, controls or non-ASCII."""
    pool = [
        word(rng, rng.randint(0, 12)),
        'quote " and back\\slash',
        "tab\tnewline\nreturn\rbell\x07del\x7f",
        "café € 中",
        "emoji \U0001f600!",
        "lone \ud800 surrogate",
        "",
    ]
    return rng.choice(pool)


def device_float(rng: random.Random) -> float:
    return rng.choice(
        [
            0.0,
            -0.0,
            1.0,
            rng.uniform(-10, 10),
            round(rng.uniform(-10, 10), rng.randint(0, 6)),
            rng.uniform(-1e-6, 1e-6),
            2.0 ** rng.randint(-1074, 1023),
            -(2.0 ** rng.randint(-1074, 1023)),
            random_finite_double(rng),
            1e16,
            1e-5,
            0.0001,
            123456789012345678.0,
        ]
    )


def random_finite_double(rng: random.Random) -> float:
    while True:
        (x,) = struct.unpack("<d", rng.getrandbits(64).to_bytes(8, "little"))
        if x == x and abs(x) != float("inf"):
            return x


def channel_caps(rng: random.Random, ch: int) -> m.ChannelCapabilities:
    return m.ChannelCapabilities(
        ch=ch,
        motor=rng.choice([["stepper_closed_loop"], ["dc", "servo"], []]),
        encoder=rng.choice([["quadrature", "as5047_spi"], ["quadrature"], []]),
        control=rng.choice([["position", "velocity"], ["position"]]),
        telemetry=rng.sample(["pos", "vel", "cur", "err", "out"], rng.randint(0, 5)),
        max_rate_hz=rng.choice([1, 500, 1000, 2**32 - 1]),
        gains=rng.choice(
            [
                None,
                None,
                ["kp", "ki", "kd", "i_max"],
                ["pos_gain", "vel_gain", "vel_integrator_gain"],
                ["k\u00e9", 'q"uote'],
                [],
            ]
        ),
        encoder2=rng.choice([None, None, ["as5600"], ["quadrature", "as5047_spi", "as5600"], []]),
    )


DEVICE_FACTORIES: dict[str, Callable[[random.Random], m.Message]] = {
    "HELLO_ACK": lambda r: m.HelloAck(
        s=0,
        re=a_seq(r),
        device=a_text(r),
        board=a_text(r),
        fw=r.choice(["0.3.1", "1.0.0-rc1"]),
        protocol=0,
        uid=word(r, 6),
        channels=r.randint(0, 255),
        encodings=r.choice([["json0"], ["json0", "cbor1"]]),
    ),
    "CAPABILITIES": lambda r: m.Capabilities(
        s=0,
        re=a_seq(r),
        channels=[channel_caps(r, c) for c in range(r.choice([0, 1, 2, 3, 4, 6, 8, 12]))],
        watchdog_ms=r.choice([250, 1000, 2**32 - 1]),
        max_telemetry_hz=r.choice([500, 1000]),
        features=r.sample(["set_zero", "pid_tuning", "step_test"], r.randint(0, 3)),
    ),
    "STATUS": lambda r: m.Status(
        s=0,
        re=a_seq(r),
        state=r.choice(["idle", "enabled", "fault", "estop"]),
        channels=[
            m.ChannelStatus(
                enabled=r.random() < 0.5,
                fault=maybe(r, r.choice(m.FAULT_CODES)),
                homed=r.random() < 0.5,
            )
            for _ in range(r.randint(0, 8))
        ],
        uptime_ms=r.choice([0, r.randrange(10**9), 2**64 - 1]),
        vbus=maybe(r, device_float(r)),
    ),
    "ACK": lambda r: m.Ack(s=0, re=a_seq(r)),
    "NACK": lambda r: m.Nack(
        s=0,
        re=a_seq(r),
        code=r.choice(["CONFIG", "LIMIT", "INVALID", "STOPPED", "UNSUPPORTED_VERSION"]),
        msg=a_text(r),
    ),
    "FEEDBACK": lambda r: m.Feedback(
        s=0,
        re=maybe(r, a_seq(r)),
        ch=a_channel(r),
        pos=device_float(r),
        vel=device_float(r),
        cur=maybe(r, device_float(r)),
        t_us=r.choice([0, r.randrange(2**40), 2**64 - 1]),
    ),
    "TELEMETRY": lambda r: m.Telemetry(
        s=0,
        t_us=r.randrange(2**40),
        d=(lambda cols: [[device_float(r) for _ in range(cols)] for _ in range(r.randint(1, 7))])(
            r.randint(1, 5)
        ),
    ),
    "FAULT": lambda r: m.Fault(
        s=0, ch=maybe(r, a_channel(r)), code=r.choice(m.FAULT_CODES), msg=a_text(r)
    ),
    # Phase 7: ADR-0027 and ADR-0029.
    "GAINS": lambda r: m.Gains(
        s=0,
        re=a_seq(r),
        ch=a_channel(r),
        gains=r.choice(
            [
                {},
                {"kp": 50.0, "ki": 0.0, "kd": 0.0},
                {"kp": abs(device_float(r)), "i_max": r.uniform(0, 10)},
                {"pos_gain": 20.0, "vel_gain": 1 / 6, "vel_integrator_gain": 1 / 3},
                {"k\u00e9": 1.0, 'q"uote': 2.5},
            ]
        ),
    ),
    "TEST_MOVE_DONE": lambda r: m.TestMoveDone(
        s=0,
        ch=a_channel(r),
        end=r.choice(["travel", "timeout", "stopped"]),
        moved=device_float(r),
        moved2=maybe(r, device_float(r)),
        ms=r.choice([0, 812, 2000, r.randrange(2**32)]),
    ),
}


@dataclass
class EncodeVector:
    label: str
    code: str
    expected: bytes
    message: m.Message | None = None
    seq: int = 0


def encode_vectors() -> list[EncodeVector]:
    rng = random.Random(7)
    vectors: list[EncodeVector] = []

    def add(label: str, message: m.Message, seq: int) -> None:
        vectors.append(
            EncodeVector(label, cpp_for(message, seq), python_lines(message, seq), message, seq)
        )

    # The device lines in DEVICE_PROTOCOL.md, and the §4 CAPABILITIES block.
    for side, line in doc_lines():
        if side == "device":
            [event] = Json0Decoder("device").feed(line)
            assert isinstance(event, Received)
            add("doc " + event.message.t, event.message, event.message.s)  # type: ignore[attr-defined]
    text = DOC.read_text(encoding="utf-8")
    block = re.search(r"## 4\. Capabilities example\s+```json\n(.*?)```", text, re.S)
    assert block
    caps = m.device_message_adapter.validate_python(json.loads(block.group(1)))
    add("doc CAPABILITIES", caps, caps.s)

    for t in sorted(DEVICE_FACTORIES):
        for _ in range(40):
            add(t, DEVICE_FACTORIES[t](rng), a_seq(rng))
    # Too long, or not finite: nothing is sent and no sequence number is used.
    add("too long", m.Nack(s=0, re=1, code="CONFIG", msg="x" * 600), 5)
    add(
        "one channel too long",
        m.Capabilities(
            s=0,
            re=1,
            channels=[
                m.ChannelCapabilities(
                    ch=0,
                    motor=["m" * 500],
                    encoder=[],
                    control=[],
                    telemetry=[],
                    max_rate_hz=1,
                )
            ],
            watchdog_ms=250,
            max_telemetry_hz=500,
        ),
        5,
    )
    add("nan", m.Telemetry.model_construct(s=0, t_us=1, d=[[float("nan")]]), 5)
    add("inf", m.Feedback.model_construct(s=0, ch=0, pos=float("inf"), vel=0.0, t_us=0), 5)
    # The sequence counter wraps from 65535 to 0 in the middle of a CAPABILITIES reply.
    add(
        "wrap",
        m.Capabilities(
            s=0,
            re=9,
            channels=[channel_caps(random.Random(c), c) for c in range(9)],
            watchdog_ms=250,
            max_telemetry_hz=500,
        ),
        65534,
    )
    return vectors


# ---------------------------------------------------------------------------
# repr() of doubles, and CRCs
# ---------------------------------------------------------------------------
def float_vectors() -> list[tuple[int, str]]:
    rng = random.Random(3)
    values = [
        0.0,
        -0.0,
        1.0,
        -1.0,
        0.1,
        0.2,
        0.3,
        1 / 3,
        2 / 3,
        1e16,
        1e15,
        9999999999999998.0,
        1e17,
        1e-4,
        1e-5,
        0.00012345,
        1.2345e-5,
        123456789.0,
        1.5708,
        5e-324,
        1e-323,
        2.2250738585072014e-308,
        2.225073858507201e-308,
        1.7976931348623157e308,
        2.0**-1074,
        2.0**-1022,
        2.0**1023,
        2.0**53,
        2.0**53 + 2,
        9007199254740993.0,
        1e22,
        1e23,
        5e-7,
        0.5,
        100.0,
        12345678901234567890.0,
    ]
    values += [2.0**e for e in range(-1074, 1024)]  # every power of two
    values += [-(2.0**e) * 3 for e in range(-1070, 1020, 13)]
    values += [10.0**e for e in range(-323, 309)]
    values += [round(rng.uniform(-1000, 1000), rng.randint(0, 12)) for _ in range(600)]
    values += [rng.uniform(-1, 1) * 10.0 ** rng.randint(-30, 30) for _ in range(600)]
    values += [random_finite_double(rng) for _ in range(1000)]
    out = []
    for x in values:
        (bits,) = struct.unpack("<Q", struct.pack("<d", x))
        out.append((bits, repr(x)))
    return out


def crc_vectors() -> list[tuple[bytes, int]]:
    rng = random.Random(5)
    data = [b"", b"123456789", b"A", b'{"v":0,"s":1,"t":"HEARTBEAT"}']
    data += [rng.randbytes(rng.randrange(1, 64)) for _ in range(100)]
    data += [rng.randbytes(rng.randrange(64, 520)) for _ in range(8)]
    return [(d, crc16_ccitt_false(d)) for d in data]


# ---------------------------------------------------------------------------
# The header
# ---------------------------------------------------------------------------
REASONS = ["framing", "too_long", "encoding", "crc", "json", "version", "unknown_type", "invalid"]


def render() -> str:
    decode, stats, accepted = decode_vectors()
    encode_ = encode_vectors()
    floats = float_vectors()
    crcs = crc_vectors()
    out: list[str] = []
    w = out.append
    w("// Generated by tools/make_protocol_vectors.py from the Python protocol codec.")
    w("// Do not edit. Regenerate with: python tools/make_protocol_vectors.py")
    w("#pragma once")
    w("")
    w("#include <math.h>")
    w("#include <stddef.h>")
    w("#include <stdint.h>")
    w("")
    w('#include "protocol/protocol.h"')
    w("")
    w("namespace vectors {")
    w("using namespace robosim::protocol;")
    w("")
    w("// ---- Decode: bytes fed one at a time, and the Python decoder's events --------")
    w("struct DecodeVector {")
    w("  const char* data;")
    w("  size_t length;")
    w("  const char* expected;  // one summary line per event, joined by '\\n'")
    w("  // Not for whole-line tests: Python decides otherwise when fed the whole line,")
    w("  // or the line is longer than LineFramer ever hands to decodeLine().")
    w("  bool chunk_dependent;")
    w("};")
    w("")
    w("static const DecodeVector kDecode[] = {")
    for v in decode:
        exp = cpp_string(v.expected.encode())
        w(f"    {{{cpp_string(v.data)}, {len(v.data)}, {exp}, {str(v.chunk_dependent).lower()}}},")
    w("};")
    w(f"constexpr size_t kDecodeCount = {len(decode)};")
    w(f"constexpr size_t kDecodeAccepted = {accepted};")
    w("")
    w("// The Python decoder's counters after all of kDecode, as one stream.")
    w(f"constexpr uint32_t kStreamReceived = {stats.get('received', 0)};")
    w(f"constexpr uint32_t kStreamDebug = {stats.get('debug', 0)};")
    counts = ", ".join(str(stats.get(r, 0)) for r in REASONS)
    w(f"constexpr uint32_t kStreamDropped[kDropReasonCount] = {{{counts}}};  // by DropReason")
    w("")
    w("// ---- Every complete host -> device example line in DEVICE_PROTOCOL.md --------")
    host_docs = [line for side, line in doc_lines() if side == "host"]
    w("static const char* const kDocHostLines[] = {")
    for line in host_docs:
        w(f"    {cpp_string(line)},")
    w("};")
    w(f"constexpr size_t kDocHostCount = {len(host_docs)};")
    w("")
    w("// ---- Encode: C++ that builds a message, and the bytes Python writes ----------")
    w("// EncodeOut (defined by the test) collects the lines: out.add(encoder, length).")
    for i, v in enumerate(encode_):
        w(f"// {v.label}")
        w("template <typename EncodeOut>")
        w(f"void encode{i}(EncodeOut& out) {{")
        w(v.code)
        w("}")
    w("")
    w("template <typename EncodeOut>")
    w("struct EncodeVector {")
    w("  void (*run)(EncodeOut&);")
    w("  const char* expected;  // every line, '\\n' included; empty when nothing is sent")
    w("  size_t length;")
    w("  bool from_doc;  // a device line or the CAPABILITIES block in DEVICE_PROTOCOL.md")
    w("};")
    w("")
    w("template <typename EncodeOut>")
    w("const EncodeVector<EncodeOut>* encodeVectors() {")
    w("  static const EncodeVector<EncodeOut> table[] = {")
    for i, v in enumerate(encode_):
        doc = str(v.label.startswith("doc ")).lower()
        w(f"      {{encode{i}<EncodeOut>, {cpp_string(v.expected)}, {len(v.expected)}, {doc}}},")
    w("  };")
    w("  return table;")
    w("}")
    w(f"constexpr size_t kEncodeCount = {len(encode_)};")
    w("")
    w("// ---- repr() of doubles ------------------------------------------------------")
    w("struct FloatVector {")
    w("  uint64_t bits;  // the IEEE 754 double")
    w("  const char* repr;")
    w("};")
    w("")
    w("static const FloatVector kFloats[] = {")
    for bits, text in floats:
        w(f'    {{0x{bits:016X}ULL, "{text}"}},')
    w("};")
    w(f"constexpr size_t kFloatCount = {len(floats)};")
    w("")
    w("// ---- CRC-16/CCITT-FALSE ------------------------------------------------------")
    w("struct CrcVector {")
    w("  const char* data;")
    w("  size_t length;")
    w("  uint16_t crc;")
    w("};")
    w("")
    w("static const CrcVector kCrcs[] = {")
    for data, crc in crcs:
        w(f"    {{{cpp_string(data)}, {len(data)}, 0x{crc:04X}}},")
    w("};")
    w(f"constexpr size_t kCrcCount = {len(crcs)};")
    w("")
    w("}  // namespace vectors")
    return "\n".join(out) + "\n"


def verify(path: Path) -> int:
    """Check lines written by the firmware encoder: Python decodes them unchanged."""
    data = path.read_bytes()
    lines = data.splitlines(keepends=True)
    decoder = Json0Decoder("device")
    bad = 0
    for line in lines:
        events = decoder.feed(line)
        if len(events) != 1 or not isinstance(events[0], Received):
            print(f"not decoded: {line!r} -> {events}", file=sys.stderr)
            bad += 1
        elif encode(events[0].message) != line:
            print(f"changed: {line!r} -> {encode(events[0].message)!r}", file=sys.stderr)
            bad += 1
    types = Counter(json.loads(line.rpartition(b"*")[0])["t"] for line in lines)
    print(f"{len(lines) - bad} of {len(lines)} firmware lines decode unchanged: {dict(types)}")
    return 1 if bad or not lines else 0


# ---------------------------------------------------------------------------
# Binary protocol v1 (bin1, ADR-0020)
# ---------------------------------------------------------------------------
BIN1_REASONS = list(bin1.DROP_REASONS)


def decode_bytewise_bin1(data: bytes) -> list[Received | DebugLine | Dropped]:
    decoder = bin1.Bin1Decoder("host")
    return [e for i in range(len(data)) for e in decoder.feed(data[i : i + 1])]


def cobs_vectors() -> list[tuple[bytes, bytes]]:
    rng = random.Random(11)
    data = [
        b"",
        b"\x00",
        b"\x00\x00",
        b"\x11\x22\x00\x33",
        b"\x11\x22\x33\x44",
        b"\x11\x00\x00\x00",
        bytes(range(1, 255)),  # 254 non-zero bytes: one full run, no code after it
        bytes(range(0, 255)),
        bytes(range(1, 256)),
        bytes(range(2, 256)) + b"\x00",
        bytes(range(3, 256)) + b"\x00\x01",
    ]
    for n in (253, 254, 255, 256, 507, 508, 509, 510, 511, 512):
        data.append(bytes(rng.randrange(1, 256) for _ in range(n)))  # no zeros at all
        data.append(b"\x00" * n)
    for _ in range(150):
        n = rng.randrange(0, 520)
        zeros = rng.random()
        data.append(
            bytes(0 if rng.random() < zeros * 0.3 else rng.randrange(256) for _ in range(n))
        )
    return [(d, cobs.encode(d)) for d in data]


def host_messages_from_v0(vectors: list[DecodeVector]) -> list[tuple[m.Message, str]]:
    """The message and summary of every v0 decode vector that is one valid message.

    Left out: the few whose message v0 itself can't send back unchanged (``NaN``
    inside a ``motor`` or ``encoder`` object is accepted, but written as ``null``)."""
    out = []
    for v in vectors:
        if v.chunk_dependent or "\n" in v.expected or not v.expected.startswith("msg "):
            continue
        events = Json0Decoder("host").feed(v.data)
        assert len(events) == 1 and isinstance(events[0], Received), v
        message = events[0].message
        if summarize(Json0Decoder("host").feed(encode(message))[0]) == v.expected:
            out.append((message, v.expected))
    return out


def frame_parts(message: m.Message) -> tuple[int, int, bytes]:
    """A message's (type id, s, payload), to build frames that differ from it."""
    raw = bin1.frame_of(message)
    return raw[1], int.from_bytes(raw[2:4], "little"), raw[4:-2]


def raw_bin1(type_id: int, s: int, payload: bytes, ver: int = 1) -> bytes:
    return bin1.raw_frame(type_id, s, payload, ver=ver)


def bin1_rule_frames() -> list[bytes]:
    """Frames for each bin1 receiving rule (DEVICE_PROTOCOL.md §8)."""
    ids = bin1.TYPE_IDS
    f64 = struct.Struct("<d")
    good = [
        m.SetPosition(s=1, ch=0, pos=1.5708),
        m.SetPosition(s=2, ch=255, pos=-6.0000001, vel_max=3.5, ack=False),
        m.SetPosition(s=3, ch=7, pos=0.0, ack=True),
        m.SetVelocity(s=4, ch=1, vel=-2.25, ack=False),
        m.SetVelocity(s=5, ch=2, vel=12.0),
        m.Heartbeat(s=6),
        m.Stop(s=7),
        m.Stop(s=8, ch=0, mode="hold"),
        m.Stop(s=9, ch=255, mode="disable"),
        m.Hello(s=10, host="robotic_simulator 0.2", protocols=[0]),
        m.GetStatus(s=0),
        m.GetStatus(s=65535),
        m.SetEncoding(s=11, encoding="json0"),
        m.SetEncoding(s=12, encoding="bin1"),
    ]
    frames = [bin1.encode(msg) for msg in good]
    pos = f64.pack(1.0)
    nan, inf = f64.pack(float("nan")), f64.pack(float("inf"))
    sp = ids["SET_POSITION"]
    sv = ids["SET_VELOCITY"]
    st = ids["STOP"]
    frames += [
        # Fixed layouts: every flag, every wrong size, bad values.
        raw_bin1(sp, 20, b"\x00\x00" + pos + f64.pack(0.0)),
        raw_bin1(sp, 21, b"\x00\x00" + pos + f64.pack(0.5)),  # vel_max bytes without the flag
        raw_bin1(sp, 22, b"\x00\x01" + pos + f64.pack(0.0)),  # vel_max given, 0: not > 0
        raw_bin1(sp, 23, b"\x00\x01" + pos + f64.pack(-1.0)),
        raw_bin1(sp, 24, b"\x00\x04" + pos + f64.pack(0.0)),  # ack true but not given
        raw_bin1(sp, 25, b"\x00\x08" + pos + f64.pack(0.0)),  # an unknown flag
        raw_bin1(sp, 26, b"\x00\x80" + pos + f64.pack(0.0)),
        raw_bin1(sp, 27, b"\x00\x00" + nan + f64.pack(0.0)),
        raw_bin1(sp, 28, b"\x00\x00" + inf + f64.pack(0.0)),
        raw_bin1(sp, 29, b"\x00\x01" + pos + nan),
        raw_bin1(sp, 30, b"\x00\x00" + pos + f64.pack(0.0) + b"\x00"),  # one byte too many
        raw_bin1(sp, 31, b"\x00\x00" + pos + f64.pack(0.0)[:-1]),  # one too few
        raw_bin1(sp, 32, b""),
        raw_bin1(sv, 33, b"\x03\x06" + f64.pack(-1.0)),
        raw_bin1(sv, 34, b"\x03\x01" + f64.pack(-1.0)),  # vel_max isn't a SET_VELOCITY flag
        raw_bin1(sv, 35, b"\x03\x00" + nan),
        raw_bin1(sv, 36, b"\x03\x00" + f64.pack(-1.0) + b"\x00"),
        raw_bin1(sv, 37, b"\x03\x00" + f64.pack(-1.0)[:4]),
        raw_bin1(st, 38, b"\x00\x00\x00"),
        raw_bin1(st, 39, b"\x01\x00\x02"),
        raw_bin1(st, 40, b"\x00\x05\x00"),  # ch bytes without the flag
        raw_bin1(st, 41, b"\x00\x00\x03"),  # no stop mode 3
        raw_bin1(st, 42, b"\x02\x00\x00"),
        raw_bin1(st, 43, b"\x00\x00"),
        raw_bin1(st, 44, b"\x00\x00\x00\x00"),
        raw_bin1(ids["HEARTBEAT"], 45, b""),
        raw_bin1(ids["HEARTBEAT"], 46, b"\x00"),
        raw_bin1(ids["HEARTBEAT"], 47, b"{}"),
        # JSON bodies.
        raw_bin1(ids["GET_STATUS"], 50, b"{}"),
        raw_bin1(ids["GET_STATUS"], 51, b""),
        raw_bin1(ids["GET_STATUS"], 52, b"[]"),
        raw_bin1(ids["GET_STATUS"], 53, b"null"),
        raw_bin1(ids["GET_STATUS"], 54, b'{"x":1}'),
        raw_bin1(ids["GET_STATUS"], 55, b'{"v":0}'),
        raw_bin1(ids["GET_STATUS"], 56, b'{"s":56}'),
        raw_bin1(ids["GET_STATUS"], 57, b'{"t":"GET_STATUS"}'),
        raw_bin1(ids["GET_STATUS"], 58, b"{"),
        raw_bin1(ids["GET_STATUS"], 59, b"{} "),
        raw_bin1(ids["GET_STATUS"], 60, b" {}"),
        raw_bin1(ids["ENABLE"], 61, b'{"ch":1}'),
        raw_bin1(ids["ENABLE"], 62, b'{"ch":1,"ch":2}'),
        raw_bin1(ids["ENABLE"], 63, b'{"ch":"1"}'),
        raw_bin1(ids["ENABLE"], 64, b'{"ch":256}'),
        raw_bin1(ids["ENABLE"], 65, b'{"ch":1.0}'),
        raw_bin1(ids["HELLO"], 66, b'{"host":"caf\xc3\xa9","protocols":[0]}'),
        raw_bin1(ids["HELLO"], 67, b'{"host":"caf\\u00e9","protocols":[0]}'),
        raw_bin1(ids["HELLO"], 68, b'{"host":"x","protocols":[]}'),
        raw_bin1(ids["SET_TELEMETRY"], 69, b'{"rate_hz":100,"fields":["pos","vel","err"]}'),
        raw_bin1(ids["SET_TELEMETRY"], 70, b"{}"),
        raw_bin1(ids["SET_TELEMETRY"], 71, b'{"rate_hz":NaN,"fields":["pos"]}'),
        raw_bin1(ids["SET_ZERO"], 72, b'{"ch":0,"pos":1e999}'),
        raw_bin1(ids["SET_ENCODING"], 73, b'{"encoding":"bin1"}'),
        raw_bin1(ids["SET_ENCODING"], 74, b'{"encoding":""}'),
        raw_bin1(ids["SET_ENCODING"], 75, b"{}"),
        raw_bin1(ids["SET_ENCODING"], 76, b'{"encoding":1}'),
        raw_bin1(ids["CLEAR_FAULT"], 77, b'{"ch":0}\x00'),
        # Versions and types.
        raw_bin1(ids["GET_STATUS"], 80, b"{}", ver=0),
        raw_bin1(ids["GET_STATUS"], 81, b"{}", ver=2),
        raw_bin1(ids["GET_STATUS"], 82, b"{}", ver=255),
        raw_bin1(ids["STOP"], 83, b"\x00\x00\x00", ver=2),
        raw_bin1(0x00, 84, b"{}"),
        raw_bin1(0x11, 85, b"{}"),
        raw_bin1(0x7F, 86, b"{}"),
        raw_bin1(0x80, 87, b"{}"),
        raw_bin1(0xFF, 88, b"{}"),
        bin1.encode(m.Ack(s=89, re=1)),  # device messages aren't accepted from a host
        bin1.encode(m.Telemetry(s=90, t_us=5, d=[[1.0, 2.0]])),
        bin1.encode(
            m.HelloAck(
                s=91,
                re=1,
                device="d",
                board="b",
                fw="1",
                protocol=0,
                uid="u",
                channels=1,
                encodings=["json0", "bin1"],
            )
        ),
        # Lengths around the header and the 512-byte limit.
        cobs.encode(b"") + b"\x00",
        b"\x00",
        b"\x00\x00\x00",
        cobs.encode(b"\x01") + b"\x00",
        cobs.encode(b"\x01\x0b\x00\x00") + b"\x00",  # header, no CRC
        cobs.encode(b"\x01\x0b\x00") + b"\x00",
        raw_bin1(ids["HELLO"], 92, hello_body(512 - 6)),  # 512 bytes: the most there is
        raw_bin1(ids["HELLO"], 93, hello_body(512 - 6 + 1)),  # 513
        raw_bin1(ids["HELLO"], 94, hello_body(512 - 6 + 2)),
        raw_bin1(ids["HELLO"], 95, hello_body(512 - 6 - 1)),
        # COBS that can't be: a code that runs past the end.
        b"\x05\x01\x02\x00",
        b"\xff\x01\x00",
        b"\x02\x01\x05\x00",
        b"not a protocol frame\x00",
        # Runaway: no 0x00 for longer than a frame can be, then a good frame.
        b"\x07" * 515 + b"\x00",
        b"\x07" * 516 + b"\x00",
        b"\x07" * 517 + b"\x00",
        b"\x07" * 3000 + b"\x00" + bin1.encode(m.Heartbeat(s=96)),
        b"\x07" * 600 + bin1.encode(m.Heartbeat(s=97)),  # glued to junk: lost, then resync
        # A v0 line on a bin1 link is junk until the next 0x00.
        encode(m.GetStatus(s=98)) + bin1.encode(m.GetStatus(s=99)),
        encode(m.GetStatus(s=100)) + b"\x00" + bin1.encode(m.GetStatus(s=101)),
    ]
    return frames


def hello_body(n: int) -> bytes:
    """A HELLO JSON object of exactly ``n`` bytes."""
    head, tail = b'{"protocols":[0],"host":"', b'"}'
    return head + b"x" * (n - len(head) - len(tail)) + tail


def bin1_bit_flips(rng: random.Random, sources: list[m.Message], count: int) -> list[bytes]:
    """Flips in the frame before COBS (the CRC's job) and after it (COBS and the CRC)."""
    out = []
    for i in range(count):
        raw = bytearray(bin1.frame_of(rng.choice(sources)))
        if i % 2 == 0:
            for _ in range(1 if rng.random() < 0.8 else 2):
                raw[rng.randrange(len(raw))] ^= 1 << rng.randrange(8)
            out.append(cobs.encode(bytes(raw)) + b"\x00")
        else:
            block = bytearray(cobs.encode(bytes(raw)))
            block[rng.randrange(len(block))] ^= 1 << rng.randrange(8)
            out.append(bytes(block) + b"\x00")
    return out


def bin1_truncations(rng: random.Random, sources: list[m.Message], count: int) -> list[bytes]:
    out = []
    for _ in range(count):
        block = cobs.encode(bin1.frame_of(rng.choice(sources)))
        out.append(block[: rng.randrange(1, len(block))] + b"\x00")
    return out


def bin1_decode_vectors(
    v0: list[DecodeVector],
) -> tuple[list[DecodeVector], dict[str, int], int, int]:
    """(vectors, stream counters, accepted, twins): the twins come first."""
    rng = random.Random(20261208)
    vectors: list[DecodeVector] = []
    pairs = host_messages_from_v0(v0)
    twins = [msg for msg, _ in pairs]
    frames = [bin1.encode(msg) for msg in twins]
    sources = twins + [HOST_FACTORIES[t](rng, a_seq(rng)) for t in sorted(HOST_FACTORIES)]
    frames += bin1_rule_frames()
    frames += bin1_bit_flips(rng, sources, 600)
    frames += bin1_truncations(rng, sources, 200)
    for _ in range(100):
        frames.append(rng.randbytes(rng.randrange(1, 80)) + b"\x00")
    stream = bin1.Bin1Decoder("host")
    for data in frames:
        events = [summarize(e) for e in decode_bytewise_bin1(data)]
        whole = [summarize(e) for e in bin1.Bin1Decoder("host").feed(data)]
        for i in range(len(data)):
            stream.feed(data[i : i + 1])
        vectors.append(DecodeVector(data, "\n".join(events), events != whole))
    # Every twin decodes to the v0 vector's summary: the same message, either encoding.
    for vector, (_, expected) in zip(vectors, pairs, strict=False):
        assert vector.expected == expected, (vector, expected)
    accepted = sum(v.expected.startswith("msg ") for v in vectors)
    return vectors, dict(stream.stats), accepted, len(twins)


def python_frames(message: m.Message, seq: int) -> bytes:
    """What the Python bin1 encoder sends for ``message`` when its counter is at ``seq``.
    CAPABILITIES is split as in v0 (ADR-0009), one frame per part."""
    try:
        if isinstance(message, m.Capabilities):
            parts = split_capabilities(message, SequenceCounter(seq))
            return b"".join(bin1.encode(p) for p in parts)
        return bin1.encode(message.model_copy(update={"s": seq}))
    except (FrameTooLong, ValueError):
        return b""  # too long, not finite or beyond float32: nothing is sent


def bin1_bytes_for(vector: EncodeVector) -> bytes:
    """The bin1 twin of a v0 encode vector: the same message, as Python's bin1 frames."""
    assert vector.message is not None
    return python_frames(vector.message, vector.seq)


def setencoding_lines() -> list[tuple[bytes, str]]:
    """v0 lines with SET_ENCODING, and the v0 decoder's events (for P6-T13)."""
    rng = random.Random(13)
    lines = [
        encode(m.SetEncoding(s=s, encoding=e))
        for s, e in [(0, "bin1"), (7, "bin1"), (65535, "bin1"), (8, "json0"), (9, "bin2")]
    ]
    lines += [encode(HOST_FACTORIES["SET_ENCODING"](rng, a_seq(rng))) for _ in range(10)]
    lines += [
        raw_frame(b'{"v":0,"s":10,"t":"SET_ENCODING"}'),
        raw_frame(b'{"v":0,"s":11,"t":"SET_ENCODING","encoding":""}'),
        raw_frame(b'{"v":0,"s":12,"t":"SET_ENCODING","encoding":1}'),
        raw_frame(b'{"v":0,"s":13,"t":"SET_ENCODING","encoding":"bin1","x":1}'),
        raw_frame(b'{"v":0,"s":14,"t":"SET_ENCODING","encoding":["bin1"]}'),
    ]
    out = []
    for line in lines:
        events = [summarize(e) for e in decode_bytewise(line)]
        out.append((line, "\n".join(events)))
    return out


def render_bin1() -> str:
    v0_decode, _, _ = decode_vectors()
    decode, stats, accepted, twins = bin1_decode_vectors(v0_decode)
    encode_v0 = encode_vectors()
    cobs_ = cobs_vectors()
    setenc = setencoding_lines()
    out: list[str] = []
    w = out.append
    w("// Generated by tools/make_protocol_vectors.py from the Python protocol codec.")
    w("// Do not edit. Regenerate with: python tools/make_protocol_vectors.py")
    w("// Binary protocol v1 (bin1): ADR-0020, docs/DEVICE_PROTOCOL.md §8.")
    w("#pragma once")
    w("")
    w("#include <math.h>")
    w("#include <stddef.h>")
    w("#include <stdint.h>")
    w("")
    w('#include "protocol/protocol.h"')
    w("")
    w("namespace vectors_bin1 {")
    w("using namespace robosim::protocol;")
    w("")
    w("// ---- Type ids and layout constants (DEVICE_PROTOCOL.md §8) ------------------")
    w(f"constexpr uint8_t kVersion = {bin1.VERSION};")
    w(f"constexpr size_t kMaxFrame = {bin1.MAX_FRAME};  // before COBS: header, payload, CRC")
    w(f"constexpr size_t kMaxBlock = {bin1.MAX_BLOCK};  // after COBS, without the 0x00")
    w("struct TypeId {")
    w("  const char* name;")
    w("  uint8_t id;")
    w("  bool fast;  // a fixed layout; else the v0 JSON object without v, s and t")
    w("};")
    w("static const TypeId kTypeIds[] = {")
    for name, tid in bin1.TYPE_IDS.items():
        w(f'    {{"{name}", 0x{tid:02X}, {str(name in bin1.FAST_TYPES).lower()}}},')
    w("};")
    w(f"constexpr size_t kTypeIdCount = {len(bin1.TYPE_IDS)};")
    w("// Drop reasons, in this order: " + ", ".join(BIN1_REASONS))
    w(f"constexpr size_t kBin1DropReasonCount = {len(BIN1_REASONS)};")
    w("")
    w("// ---- COBS ------------------------------------------------------------------")
    w("struct CobsVector {")
    w("  const char* data;")
    w("  size_t length;")
    w("  const char* encoded;  // without the 0x00 delimiter")
    w("  size_t encoded_length;")
    w("};")
    w("")
    w("static const CobsVector kCobs[] = {")
    for data, enc in cobs_:
        w(f"    {{{cpp_string(data)}, {len(data)}, {cpp_string(enc)}, {len(enc)}}},")
    w("};")
    w(f"constexpr size_t kCobsCount = {len(cobs_)};")
    w("")
    w("// ---- Decode: frames fed one byte at a time, and the Python decoder's events ---")
    w("// The summaries are written as for v0 (test_protocol/summary.cpp); drop reasons")
    w("// are the bin1 ones. The first kTwinCount vectors are the twins of the v0")
    w("// decode vectors that are one valid message: the same message, the same summary.")
    w("struct DecodeVector {")
    w("  const char* data;")
    w("  size_t length;")
    w("  const char* expected;  // one summary line per event, joined by '\\n'")
    w("  bool chunk_dependent;  // Python decides otherwise when fed the whole frame")
    w("};")
    w("")
    w("static const DecodeVector kDecode[] = {")
    for v in decode:
        exp = cpp_string(v.expected.encode())
        w(f"    {{{cpp_string(v.data)}, {len(v.data)}, {exp}, {str(v.chunk_dependent).lower()}}},")
    w("};")
    w(f"constexpr size_t kDecodeCount = {len(decode)};")
    w(f"constexpr size_t kTwinCount = {twins};")
    w(f"constexpr size_t kDecodeAccepted = {accepted};")
    w("")
    w("// The Python decoder's counters after all of kDecode, as one stream.")
    w(f"constexpr uint32_t kStreamReceived = {stats.get('received', 0)};")
    counts = ", ".join(str(stats.get(r, 0)) for r in BIN1_REASONS)
    w(f"constexpr uint32_t kStreamDropped[kBin1DropReasonCount] = {{{counts}}};")
    w("")
    w("// ---- Encode: the twin of every v0 encode vector ------------------------------")
    w("// The same C++ as in protocol_vectors.h, with the encoder a template parameter")
    w("// (constructed with the first sequence number), and the frames Python writes.")
    for i, v in enumerate(encode_v0):
        w(f"// {v.label}")
        w("template <typename Encoder, typename EncodeOut>")
        w(f"void encode{i}(EncodeOut& out) {{")
        w(v.code.replace("  Json0Encoder e(", "  Encoder e(", 1))
        w("}")
    w("")
    w("template <typename Encoder, typename EncodeOut>")
    w("struct EncodeVector {")
    w("  void (*run)(EncodeOut&);")
    w("  const char* expected;  // every frame, its 0x00 included; empty when nothing is sent")
    w("  size_t length;")
    w("};")
    w("")
    w("template <typename Encoder, typename EncodeOut>")
    w("const EncodeVector<Encoder, EncodeOut>* encodeVectors() {")
    w("  static const EncodeVector<Encoder, EncodeOut> table[] = {")
    for i, v in enumerate(encode_v0):
        expected = bin1_bytes_for(v)
        w(f"      {{encode{i}<Encoder, EncodeOut>, {cpp_string(expected)}, {len(expected)}}},")
    w("  };")
    w("  return table;")
    w("}")
    w(f"constexpr size_t kEncodeCount = {len(encode_v0)};")
    w("")
    w("// ---- SET_ENCODING in v0 (the switch itself), and the v0 decoder's events ------")
    w("struct LineVector {")
    w("  const char* data;")
    w("  size_t length;")
    w("  const char* expected;")
    w("};")
    w("")
    w("static const LineVector kSetEncodingLines[] = {")
    for line, expected in setenc:
        w(f"    {{{cpp_string(line)}, {len(line)}, {cpp_string(expected.encode())}}},")
    w("};")
    w(f"constexpr size_t kSetEncodingCount = {len(setenc)};")
    w("")
    w("}  // namespace vectors_bin1")
    return "\n".join(out) + "\n"


def verify_bin1(path: Path) -> int:
    """Check frames written by the firmware's bin1 encoder: Python decodes them unchanged."""
    data = path.read_bytes()
    frames = [block + b"\x00" for block in data.split(b"\x00") if block]
    decoder = bin1.Bin1Decoder("device")
    bad = 0
    types: Counter[str] = Counter()
    for data_ in frames:
        events = decoder.feed(data_)
        if len(events) != 1 or not isinstance(events[0], Received):
            print(f"not decoded: {data_!r} -> {events}", file=sys.stderr)
            bad += 1
            continue
        types[events[0].message.t] += 1  # type: ignore[attr-defined]
        if bin1.encode(events[0].message) != data_:
            print(f"changed: {data_!r} -> {bin1.encode(events[0].message)!r}", file=sys.stderr)
            bad += 1
    print(f"{len(frames) - bad} of {len(frames)} firmware frames decode unchanged: {dict(types)}")
    return 1 if bad or not frames else 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--check", action="store_true", help="fail if a header is stale")
    parser.add_argument("--verify", type=Path, metavar="FILE", help="check firmware lines")
    parser.add_argument(
        "--verify-bin1", type=Path, metavar="FILE", help="check firmware bin1 frames"
    )
    args = parser.parse_args()
    if args.verify:
        return verify(args.verify)
    if args.verify_bin1:
        return verify_bin1(args.verify_bin1)
    outputs = [(OUT, render()), (OUT_BIN1, render_bin1())]
    if args.check:
        stale = [
            out
            for out, text in outputs
            if not out.exists() or out.read_text(encoding="utf-8") != text
        ]
        for out in stale:
            print(f"{out.relative_to(ROOT)} is stale: run tools/make_protocol_vectors.py")
        for out, _ in outputs:
            if out not in stale:
                print(f"{out.relative_to(ROOT)} is up to date")
        return 1 if stale else 0
    for out, text in outputs:
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(text, encoding="utf-8")
        print(f"wrote {out.relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
