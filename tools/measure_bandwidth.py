"""Measure protocol v0 and v1 (bin1) telemetry bandwidth (P5-T9, P6-T12, DEVICE_PROTOCOL.md §8).

How many bytes is one ``TELEMETRY`` line for 1-7 channels and 1-5 fields, and
how often can a device send it? The answer decides binary protocol v1
(PLAN-phase-5.md, decision 6): v1 goes into the Phase 6 plan only if v0 can't
carry **500 Hz x 2 channels x pos, vel, err** in at most 50 % of a 921,600
baud serial link.

The table is the **worst case**, built with the Python codec, which the
firmware's encoder matches byte for byte (firmware/test/test_protocol):

- ``s`` = 65535 (5 digits), ``t_us`` = 999,999,999,999 (12 digits: up to
  11.5 days of uptime);
- every value 10 characters, like ``-12.345678``: the device rounds telemetry
  to 6 decimals (``round6`` in Device.cpp), so this holds for any value with
  |value| < 100 (rad, rad/s, A; ``out`` is within -1..1).

A line is its JSON payload, ``*XXXX`` and ``\\n``. The rates:

- **serial:** 921,600 baud, 10 bits per byte (8N1), half of it for telemetry:
  46,080 bytes/s;
- **TCP** (an ESP32 on Wi-Fi, ADR-0010): an assumed 2 Mbit/s of usable TCP
  throughput, conservative for an ESP32 station (its iperf figures are several
  times higher), half of it for telemetry: 125,000 bytes/s, counting 40 bytes
  of IPv4 + TCP headers per line, as if every line were its own segment.

The device itself caps the rate at its ``max_telemetry_hz`` (500 by default).

**Binary protocol v1** (``bin1``, ADR-0020) gets the same tables: a
``TELEMETRY`` frame is a 4-byte header, ``t_us`` (8), the values per row (1),
one float32 per value, the CRC (2), one byte of COBS overhead and the ``0x00``
delimiter, whatever the values are (COBS adds one more byte only per 254
bytes without a zero, and 7 channels x 5 fields is 155 bytes). The target of
ADR-0020: 500 Hz x 2 channels x pos, vel, err in at most 25 % of the
921,600 baud link.

Run from the repository root:

    python tools/measure_bandwidth.py                  # print the table and the verdict
    python tools/measure_bandwidth.py --write          # update DEVICE_PROTOCOL.md §8
    python tools/measure_bandwidth.py --check          # fail if §8 is stale
    python tools/measure_bandwidth.py --native PROGRAM # lines from native_device
    python tools/measure_bandwidth.py --native PROGRAM --encoding bin1

``--native`` runs the firmware's PC build (``pio run -e native_device -d
firmware``; the program is ``firmware/.pio/build/native_device/program``) over
TCP, streams telemetry while every channel moves, and reports the longest and
the mean line it sent for each size: realistic values, never longer than the
worst case. With ``--encoding bin1`` it switches the link to bin1 first
(``SET_ENCODING``) and measures the frames.
"""

from __future__ import annotations

import argparse
import contextlib
import math
import socket
import subprocess
import sys
import time
from collections.abc import Iterator, Sequence
from dataclasses import dataclass
from pathlib import Path

from robotic_simulator.hardware.protocol import (
    Json0Decoder,
    Received,
    SequenceCounter,
    bin1,
    encode,
)
from robotic_simulator.hardware.protocol import messages as m

ROOT = Path(__file__).resolve().parent.parent
DOC = ROOT / "docs" / "DEVICE_PROTOCOL.md"
START = "<!-- bandwidth-table:start (tools/measure_bandwidth.py --write) -->"
END = "<!-- bandwidth-table:end -->"
START_BIN1 = "<!-- bandwidth-table-bin1:start (tools/measure_bandwidth.py --write) -->"
END_BIN1 = "<!-- bandwidth-table-bin1:end -->"

FIELDS = ("pos", "vel", "cur", "err", "out")  # SET_TELEMETRY fields, in this order
MAX_CHANNELS = 7  # STATUS and TELEMETRY fit one line up to 7 channels (§5)

WORST_S = 65535
WORST_T_US = 999_999_999_999
WORST_VALUE = -12.345678

SERIAL_BAUD = 921_600
BITS_PER_BYTE = 10  # start + 8 data + stop
SHARE = 0.5  # of the link, for telemetry
TCP_BITS_PER_S = 2_000_000
TCP_HEADER_BYTES = 40  # IPv4 (20) + TCP (20), per line

# Decision 6 of PLAN-phase-5.md.
DECISION_CHANNELS = 2
DECISION_FIELDS = ("pos", "vel", "err")
DECISION_HZ = 500
BIN1_TARGET = 0.25  # ADR-0020: of the whole serial link


def line_bytes(
    channels: int, fields: int, value: float = WORST_VALUE, t_us: int = WORST_T_US
) -> int:
    """Bytes of one TELEMETRY line on the wire, ``*XXXX\\n`` included."""
    row = [value] * fields
    return len(encode(m.Telemetry(s=WORST_S, t_us=t_us, d=[row] * channels)))


def frame_bytes(
    channels: int, fields: int, value: float = WORST_VALUE, t_us: int = WORST_T_US
) -> int:
    """Bytes of one bin1 TELEMETRY frame on the wire, COBS and ``0x00`` included."""
    row = [value] * fields
    return len(bin1.encode(m.Telemetry(s=WORST_S, t_us=t_us, d=[row] * channels)))


def link_bytes_per_s() -> float:
    """The whole serial link: 92,160 bytes/s."""
    return SERIAL_BAUD / BITS_PER_BYTE


def serial_budget() -> float:
    """Bytes per second for telemetry on the serial link."""
    return SERIAL_BAUD / BITS_PER_BYTE * SHARE


def tcp_budget() -> float:
    return TCP_BITS_PER_S / 8 * SHARE


def serial_hz(nbytes: int) -> int:
    """The highest whole rate whose lines fit the serial budget."""
    return math.floor(serial_budget() / nbytes)


def tcp_hz(nbytes: int) -> int:
    return math.floor(tcp_budget() / (nbytes + TCP_HEADER_BYTES))


def table(encoding: str = "json0") -> dict[tuple[int, int], int]:
    """Worst-case bytes per line (json0) or frame (bin1), by (channels, fields)."""
    size = frame_bytes if encoding == "bin1" else line_bytes
    return {
        (c, f): size(c, f) for c in range(1, MAX_CHANNELS + 1) for f in range(1, len(FIELDS) + 1)
    }


@dataclass(frozen=True)
class Verdict:
    line_bytes: int
    needed: int  # bytes/s at DECISION_HZ
    budget: int  # bytes/s
    max_hz: int  # within the budget

    @property
    def v0_carries_it(self) -> bool:
        return self.needed <= self.budget


def verdict() -> Verdict:
    nbytes = line_bytes(DECISION_CHANNELS, len(DECISION_FIELDS))
    return Verdict(nbytes, nbytes * DECISION_HZ, int(serial_budget()), serial_hz(nbytes))


def _matrix(title: str, cell: dict[tuple[int, int], str]) -> list[str]:
    head = "| Channels | " + " | ".join(f"{f} field{'s' if f > 1 else ''}" for f in range(1, 6))
    out = [f"**{title}**", "", head + " |", "|---" * 6 + "|"]
    for c in range(1, MAX_CHANNELS + 1):
        out.append(f"| {c} | " + " | ".join(cell[c, f] for f in range(1, 6)) + " |")
    return out


def render_block() -> str:
    """The generated part of DEVICE_PROTOCOL.md §8, markers included."""
    sizes = table()
    v = verdict()
    lines = [START, ""]
    lines += _matrix("Bytes per TELEMETRY line (worst case)", {k: str(b) for k, b in sizes.items()})
    lines.append("")
    lines += _matrix(
        f"Highest rate in 50 % of {SERIAL_BAUD:,} baud serial "
        f"({int(serial_budget()):,} bytes/s), Hz",
        {k: f"{serial_hz(b):,}" for k, b in sizes.items()},
    )
    lines.append("")
    lines += _matrix(
        f"Highest rate in 50 % of a {TCP_BITS_PER_S // 1_000_000} Mbit/s TCP link "
        f"({int(tcp_budget()):,} bytes/s, +{TCP_HEADER_BYTES} bytes per line), Hz",
        {k: f"{tcp_hz(b):,}" for k, b in sizes.items()},
    )
    lines.append("")
    fields = ", ".join(f"`{f}`" for f in DECISION_FIELDS)
    if v.v0_carries_it:
        outcome = "v0 carries it, so binary v1 stays 🔮 future (decision 6)."
    else:
        outcome = "**v0 can't carry it**, so by decision 6 binary v1 goes into the Phase 6 plan."
    lines.append(
        f"**Decision 6:** {DECISION_HZ} Hz × {DECISION_CHANNELS} channels × {fields} is "
        f"{v.line_bytes} bytes a line, {v.needed:,} bytes/s against a budget of "
        f"{v.budget:,} bytes/s ({100 * v.needed / (2 * v.budget):.0f} % of the link); "
        f"the most that fits is {v.max_hz} Hz. {outcome}"
    )
    lines += ["", END]
    return "\n".join(lines)


@dataclass(frozen=True)
class Bin1Verdict:
    frame_bytes: int
    needed: int  # bytes/s at DECISION_HZ
    share: float  # of the whole serial link
    max_hz: int  # within 50 % of the link

    @property
    def meets_target(self) -> bool:
        return self.share <= BIN1_TARGET


def bin1_verdict() -> Bin1Verdict:
    nbytes = frame_bytes(DECISION_CHANNELS, len(DECISION_FIELDS))
    needed = nbytes * DECISION_HZ
    return Bin1Verdict(nbytes, needed, needed / link_bytes_per_s(), serial_hz(nbytes))


def render_bin1_block() -> str:
    """The bin1 part of DEVICE_PROTOCOL.md §8, markers included."""
    sizes = table("bin1")
    v = bin1_verdict()
    lines = [START_BIN1, ""]
    lines += _matrix(
        "bin1: bytes per TELEMETRY frame (any values)", {k: str(b) for k, b in sizes.items()}
    )
    lines.append("")
    lines += _matrix(
        f"bin1: highest rate in 50 % of {SERIAL_BAUD:,} baud serial "
        f"({int(serial_budget()):,} bytes/s), Hz",
        {k: f"{serial_hz(b):,}" for k, b in sizes.items()},
    )
    lines.append("")
    lines += _matrix(
        f"bin1: highest rate in 50 % of a {TCP_BITS_PER_S // 1_000_000} Mbit/s TCP link "
        f"({int(tcp_budget()):,} bytes/s, +{TCP_HEADER_BYTES} bytes per frame), Hz",
        {k: f"{tcp_hz(b):,}" for k, b in sizes.items()},
    )
    lines.append("")
    fields = ", ".join(f"`{f}`" for f in DECISION_FIELDS)
    outcome = "**met** ✅" if v.meets_target else "**not met** ❌"
    lines.append(
        f"**Target (ADR-0020):** {DECISION_HZ} Hz × {DECISION_CHANNELS} channels × {fields} "
        f"in bin1 is {v.frame_bytes} bytes a frame, {v.needed:,} bytes/s: "
        f"{100 * v.share:.1f} % of the link, against a target of "
        f"{100 * BIN1_TARGET:.0f} %: {outcome}. In 50 % of the link it fits up to "
        f"{v.max_hz:,} Hz (v0: {verdict().max_hz} Hz)."
    )
    lines += ["", END_BIN1]
    return "\n".join(lines)


def doc_block(text: str, start_mark: str = START, end_mark: str = END) -> str | None:
    start = text.find(start_mark)
    end = text.find(end_mark)
    if start < 0 or end < start:
        return None
    return text[start : end + len(end_mark)]


def doc_blocks() -> list[tuple[str, str, str]]:
    """(start marker, end marker, generated block) for each table in §8."""
    return [(START, END, render_block()), (START_BIN1, END_BIN1, render_bin1_block())]


# ---------------------------------------------------------------------------
# native_device: what the firmware really sends
# ---------------------------------------------------------------------------
class NoBin1(RuntimeError):
    """The device program doesn't offer bin1, or refused ``SET_ENCODING``."""


class _Link:
    """A minimal raw host over TCP: send messages, collect replies with their size."""

    def __init__(self, address: str) -> None:
        host, _, port = address.rpartition(":")
        self.sock = socket.create_connection((host, int(port)), timeout=2.0)
        self.sock.settimeout(0.05)
        self.seq = SequenceCounter()
        self.encoding = "json0"
        self.received: list[tuple[m.Message, int]] = []
        """Every message from the device, with the bytes it took on the wire."""
        self._decoders = {"json0": Json0Decoder("device"), "bin1": bin1.Bin1Decoder("device")}
        self._buffer = b""
        self._prefix = b""
        self._switch_on: int | None = None

    def send(self, cls: type[m.Message], **fields: object) -> m.Message:
        message = cls(s=self.seq.next(), **fields)
        data, self._prefix = self._prefix + bin1.encode_as(self.encoding, message), b""
        self.sock.sendall(data)
        return message

    def pump(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            with contextlib.suppress(TimeoutError, socket.timeout):
                data = self.sock.recv(65536)
                if not data:
                    return
                self._buffer += data
                self._split()

    def _split(self) -> None:
        """Decode every complete line or frame, switching after SET_ENCODING's ACK."""
        while True:
            end = self._buffer.find(b"\x00" if self.encoding == "bin1" else b"\n")
            if end < 0:
                return
            unit, self._buffer = self._buffer[: end + 1], self._buffer[end + 1 :]
            for event in self._decoders[self.encoding].feed(unit):
                if not isinstance(event, Received):
                    continue
                self.received.append((event.message, len(unit)))
                if isinstance(event.message, m.Ack) and event.message.re == self._switch_on:
                    self.encoding, self._prefix = "bin1", b"\x00"

    def reply_to(self, s: int, seconds: float = 1.0) -> m.Message | None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            for message, _ in self.received:
                if getattr(message, "re", None) == s:
                    return message
            self.pump(0.02)
        return None

    def use_bin1(self, hello: m.Message | None) -> None:
        """``SET_ENCODING bin1`` (ADR-0020). Raises ``NoBin1``."""
        offered = isinstance(hello, m.HelloAck) and "bin1" in hello.encodings
        if not offered:
            raise NoBin1(f"the device doesn't offer bin1: {hello!r}")
        request = m.SetEncoding(s=self.seq.next(), encoding="bin1")
        self._switch_on = request.s
        self.sock.sendall(encode(request))
        reply = self.reply_to(request.s)
        if not isinstance(reply, m.Ack) or self.encoding != "bin1":
            raise NoBin1(f"the device didn't switch to bin1: {reply!r}")

    def telemetry(self) -> list[int]:
        """The wire size of every TELEMETRY received."""
        return [n for message, n in self.received if isinstance(message, m.Telemetry)]


@contextlib.contextmanager
def _native(program: Path | Sequence[str], channels: int) -> Iterator[_Link]:
    argv = [str(program)] if isinstance(program, (str, Path)) else list(program)
    args = [*argv, "--tcp", "127.0.0.1:0", "--channels", str(channels)]
    # ``with Popen`` closes the stdin and stdout pipes at the end: left open, their
    # file objects are garbage-collected with an (unraisable) ResourceWarning.
    with subprocess.Popen(
        args, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL
    ) as proc:
        try:
            assert proc.stdout is not None
            address = proc.stdout.readline().decode().strip()
            link = _Link(address)
            try:
                yield link
            finally:
                link.sock.close()
        finally:
            proc.terminate()
            proc.wait(timeout=5)


def measure_native(
    program: Path | Sequence[str],
    channels: int,
    fields: int,
    seconds: float = 0.4,
    rate_hz: int = 200,
    encoding: str = "json0",
) -> tuple[int, float, int]:
    """(longest, mean, count) of the TELEMETRY lines (json0) or frames (bin1) a device
    program sends while moving. ``program``: native_device, or any program with
    FakeDevice's command line (an argv list). bin1 raises ``NoBin1`` if not offered."""
    with _native(program, channels) as link:
        hello = link.send(m.Hello, host="measure_bandwidth", protocols=[0])
        if encoding == "bin1":
            link.use_bin1(link.reply_to(hello.s))
        link.send(m.SetTelemetry, rate_hz=rate_hz, fields=list(FIELDS[:fields]))
        link.send(m.Enable)
        for ch in range(channels):
            link.send(m.SetVelocity, ch=ch, vel=(-1) ** ch * (1.0 + 0.7 * ch))
        link.pump(0.1)  # accelerating
        link.received.clear()
        steps = max(1, int(seconds / 0.05))
        for _ in range(steps):
            link.send(m.Heartbeat)
            link.pump(seconds / steps)
        sizes = link.telemetry()
        link.send(m.Stop, mode="disable")
    if not sizes:
        raise RuntimeError(f"no telemetry from {program} ({channels} ch, {fields} fields)")
    return max(sizes), sum(sizes) / len(sizes), len(sizes)


# ---------------------------------------------------------------------------
def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--write", action="store_true", help="update DEVICE_PROTOCOL.md §8")
    group.add_argument("--check", action="store_true", help="fail if §8 is stale")
    group.add_argument("--native", type=Path, metavar="PROGRAM", help="measure native_device")
    parser.add_argument(
        "--encoding",
        choices=bin1.ENCODINGS,
        default="json0",
        help="with --native: measure v0 lines (json0, default) or bin1 frames",
    )
    args = parser.parse_args()

    if args.write or args.check:
        text = DOC.read_text(encoding="utf-8")
        stale = False
        for start, end, block in doc_blocks():
            current = doc_block(text, start, end)
            if current is None:
                print(f"{DOC.relative_to(ROOT)} has no {start} ... {end} block", file=sys.stderr)
                return 1
            stale = stale or current != block
            text = text.replace(current, block)
        if args.check:
            if stale:
                print(
                    f"{DOC.relative_to(ROOT)} §8 is stale: run tools/measure_bandwidth.py --write"
                )
                return 1
            print(f"{DOC.relative_to(ROOT)} §8 is up to date")
            return 0
        DOC.write_text(text, encoding="utf-8")
        print(f"wrote the tables in {DOC.relative_to(ROOT)} §8")
        return 0

    if args.native:
        print(f"channels fields  worst  native-max  native-mean  frames  ({args.encoding})")
        worst = table(args.encoding)
        bad = 0
        for c in range(1, MAX_CHANNELS + 1):
            for f in range(1, len(FIELDS) + 1):
                longest, mean, count = measure_native(args.native, c, f, encoding=args.encoding)
                flag = "" if longest <= worst[c, f] else "  LONGER THAN THE WORST CASE"
                bad += bool(flag)
                print(f"{c:8} {f:6} {worst[c, f]:6} {longest:11} {mean:12.1f} {count:7}{flag}")
        return 1 if bad else 0

    print(render_block())
    print()
    print(render_bin1_block())
    return 0


if __name__ == "__main__":
    sys.exit(main())
