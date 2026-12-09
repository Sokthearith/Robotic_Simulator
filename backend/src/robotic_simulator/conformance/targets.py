"""What the conformance tool talks to, and the guard that keeps level ``protocol`` still.

A **target** says how to reach the device under test:

- ``SerialTarget``: a serial port (a board on USB), one device for the whole run;
- ``TcpTarget``: a device on the network (ADR-0010), one device for the whole run;
- ``SpawnTarget``: a device *program* with FakeDevice's command line (FakeDevice
  itself, the firmware's ``native_device``, or your own simulator). The tool
  starts a fresh copy for every check, on a pseudo-terminal (``--pty``) or on
  TCP (``--tcp 127.0.0.1:0``), and can use its stdin test hooks (``fault``,
  ``estop``, ``stall``) and start it with other ``--channels`` or
  ``--watchdog-ms``.

Every link the checks open goes through a ``MotionGuard``: it records the
type of every message written, and at level ``protocol`` it refuses to write
``ENABLE``, ``SET_POSITION``, ``SET_VELOCITY``, ``SET_ZERO`` or
``CONFIGURE_JOINT``. A check that tries fails, and nothing reaches the device.
"""

from __future__ import annotations

import asyncio
import contextlib
import json
import queue
import re
import shlex
import signal
import subprocess
import sys
import threading
from abc import ABC, abstractmethod
from collections.abc import Callable
from typing import Any

from robotic_simulator.hardware.protocol.bin1 import peek_type
from robotic_simulator.hardware.transports import (
    DEFAULT_BAUD,
    DEFAULT_TCP_PORT,
    SerialTransport,
    TcpTransport,
    Transport,
)

MOTION_TYPES = frozenset(
    {"ENABLE", "SET_POSITION", "SET_VELOCITY", "SET_ZERO", "CONFIGURE_JOINT", "TEST_MOVE"}
)
"""What level ``protocol`` never sends: anything that powers or moves a motor,
or changes how it would move (SAFETY.md §3: the bench checklist comes first)."""

START_TIMEOUT_S = 15.0
HOOK_TIMEOUT_S = 5.0
FAKE_COMMAND = [sys.executable, "-m", "robotic_simulator.hardware.devices.fake"]
_TYPE = re.compile(rb'"t"\s*:\s*"([A-Za-z_]+)"')
_ADDRESS = re.compile(r"^(?:\[(?P<v6>[^\]]+)\]|(?P<host>[^:\s]+)):(?P<port>\d+)$")


class Unavailable(Exception):
    """This target can't give a check what it needs (hooks, a fresh device): skip it."""


class MotionRefused(AssertionError):
    """A check tried to send a motion message at level ``protocol``. Nothing was sent."""


class MotionGuard(Transport):
    """A transport that records what is written, and refuses motion unless allowed."""

    def __init__(self, inner: Transport, allow_motion: bool, sent: list[str]) -> None:
        self.inner = inner
        self.allow_motion = allow_motion
        self.sent = sent

    @property
    def closed(self) -> bool:
        return self.inner.closed

    async def read(self) -> bytes:
        return await self.inner.read()

    async def write(self, data: bytes) -> None:
        types = message_types(data)
        if not self.allow_motion:
            refused = sorted({t for t in types if t in MOTION_TYPES})
            if refused:
                raise MotionRefused(
                    f"tried to send {', '.join(refused)} at level protocol; nothing was sent"
                )
        self.sent.extend(t for t in types if t)
        await self.inner.write(data)

    async def close(self) -> None:
        await self.inner.close()

    def describe(self) -> dict[str, Any]:
        return self.inner.describe()


def message_types(data: bytes) -> list[str]:
    """The ``t`` of every message in one write: v0 lines, or bin1 frames (ADR-0020).

    A host writes either; bin1 frames end with ``0x00``, which no v0 line contains."""
    if b"\x00" in data:
        return [peek_type(block) for block in data.split(b"\x00") if block]
    return [message_type(line) for line in data.split(b"\n") if line.strip()]


def message_type(line: bytes) -> str:
    """The ``t`` of a protocol line, even a broken one ("" when there is none)."""
    payload = line.rstrip(b"\r").rsplit(b"*", 1)[0]
    with contextlib.suppress(ValueError):
        data = json.loads(payload)
        if isinstance(data, dict) and isinstance(data.get("t"), str):
            return data["t"]
    found = _TYPE.search(line)
    return found.group(1).decode() if found else ""


def parse_tcp_address(text: str) -> tuple[str, int]:
    """``HOST[:PORT]`` (``[v6]:PORT`` for IPv6; 5757 by default) -> ``(host, port)``."""
    text = text.strip()
    match = _ADDRESS.match(text)
    if match:
        host = match.group("v6") or match.group("host")
        port = int(match.group("port"))
    elif text.startswith("[") and text.endswith("]"):
        host, port = text[1:-1], DEFAULT_TCP_PORT
    elif text and text.count(":") != 1:  # a bare name, IPv4 or IPv6 address
        host, port = text, DEFAULT_TCP_PORT
    else:
        raise ValueError(f"expected HOST[:PORT], got {text!r}")
    if not host or not 0 < port < 65536:
        raise ValueError(f"expected HOST[:PORT] with PORT 1-65535, got {text!r}")
    return host, port


# --------------------------------------------------------------------------
class Device(ABC):
    """One device under test, as a check sees it."""

    @abstractmethod
    async def open(self) -> Transport:
        """A new link to the device (unguarded: ``Context.open`` adds the guard)."""

    async def hook(self, line: str) -> str:
        """Run one stdin test hook; its reply (``ok …`` or ``error: …``)."""
        raise Unavailable("needs the test hooks of a device program (--spawn or --fake)")

    async def stop(self) -> None:
        """Let the device go (a spawned program ends); a board stays as it is."""
        return None


class Target(ABC):
    """How to reach the device under test."""

    kind: str
    spawns = False
    """True: every check gets a fresh device, which can have hooks and other options."""

    @abstractmethod
    async def start(self, channels: int | None = None, watchdog_ms: int | None = None) -> Device:
        """The device for one check. Options other than None need ``spawns``."""

    @abstractmethod
    def describe(self) -> dict[str, Any]:
        """For the report: ``{"kind": …, …}``."""


class _LinkDevice(Device):
    def __init__(self, opener: Callable[[], Any]) -> None:
        self._opener = opener

    async def open(self) -> Transport:
        return await self._opener()


class SerialTarget(Target):
    """A board on a serial port."""

    kind = "serial"

    def __init__(self, port: str, baud: int = DEFAULT_BAUD) -> None:
        self.port = port
        self.baud = baud

    async def start(self, channels: int | None = None, watchdog_ms: int | None = None) -> Device:
        _fixed(channels, watchdog_ms)
        return _LinkDevice(lambda: SerialTransport.open(self.port, self.baud))

    def describe(self) -> dict[str, Any]:
        return {"kind": self.kind, "port": self.port, "baud": self.baud}


class TcpTarget(Target):
    """A board on the network (ADR-0010)."""

    kind = "tcp"

    def __init__(self, host: str, port: int = DEFAULT_TCP_PORT) -> None:
        self.host = host
        self.port = port

    async def start(self, channels: int | None = None, watchdog_ms: int | None = None) -> Device:
        _fixed(channels, watchdog_ms)
        return _LinkDevice(lambda: TcpTransport.open(self.host, self.port))

    def describe(self) -> dict[str, Any]:
        return {"kind": self.kind, "host": self.host, "port": self.port}


def _fixed(channels: int | None, watchdog_ms: int | None) -> None:
    if channels is not None or watchdog_ms is not None:
        raise Unavailable("needs a device started with other options (--spawn or --fake)")


class SpawnTarget(Target):
    """A device program with FakeDevice's command line; a fresh one for every check.

    ``argv`` is the program and its own arguments; the tool adds ``--pty`` or
    ``--tcp 127.0.0.1:0``, ``--channels`` and ``--watchdog-ms``. Its first
    stdout line is the serial port (``/dev/pts/7``) or the address
    (``127.0.0.1:41234``); its stdin takes the test hooks, one reply line each.
    """

    kind = "spawn"
    spawns = True

    def __init__(
        self,
        argv: list[str],
        link: str = "pty",
        channels: int = 2,
        watchdog_ms: int = 250,
        kind: str = "spawn",
    ) -> None:
        if link not in ("pty", "tcp"):
            raise ValueError(f"link must be 'pty' or 'tcp', got {link!r}")
        self.argv = list(argv)
        self.link = link
        self.channels = channels
        self.watchdog_ms = watchdog_ms
        self.kind = kind

    @classmethod
    def command(cls, text: str, link: str = "pty") -> SpawnTarget:
        """``--spawn "firmware/.pio/build/native_device/program"`` (split like a shell)."""
        argv = shlex.split(text, posix=sys.platform != "win32")
        if not argv:
            raise ValueError("--spawn needs a command")
        return cls(argv, link)

    @classmethod
    def fake(cls, link: str = "pty") -> SpawnTarget:
        """FakeDevice, the Python reference device, as its own process."""
        return cls(FAKE_COMMAND, link, kind="fake")

    async def start(self, channels: int | None = None, watchdog_ms: int | None = None) -> Device:
        where = ["--pty"] if self.link == "pty" else ["--tcp", "127.0.0.1:0"]
        argv = [
            *self.argv,
            *where,
            "--channels",
            str(self.channels if channels is None else channels),
            "--watchdog-ms",
            str(self.watchdog_ms if watchdog_ms is None else watchdog_ms),
        ]
        return await DeviceProcess.start(argv, self.link)

    def describe(self) -> dict[str, Any]:
        return {"kind": self.kind, "command": shlex.join(self.argv), "link": self.link}


class DeviceProcess(Device):
    """A device program serving on a pseudo-terminal or on TCP, with stdin hooks."""

    def __init__(
        self, proc: subprocess.Popen[str], where: str, link: str, lines: queue.Queue[str | None]
    ) -> None:
        self.proc = proc
        self.port = where
        """The serial port, or ``host:port`` on TCP: what the program printed first."""
        self.link = link
        self._lines = lines
        self.stderr: list[str] = []

    @classmethod
    async def start(cls, argv: list[str], link: str = "pty") -> DeviceProcess:
        proc = subprocess.Popen(
            argv,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            encoding="utf-8",
            bufsize=1,
        )
        lines: queue.Queue[str | None] = queue.Queue()
        assert proc.stdout is not None and proc.stderr is not None
        threading.Thread(target=pump, args=(proc.stdout, lines.put), daemon=True).start()
        errors: list[str] = []
        threading.Thread(target=pump, args=(proc.stderr, errors.append), daemon=True).start()
        first = await asyncio.to_thread(next_line, lines, START_TIMEOUT_S)
        ok = first is not None and (
            first.startswith("/") if link == "pty" else bool(_ADDRESS.match(first.strip()))
        )
        if not ok:
            await asyncio.to_thread(_end, proc)
            what = "a port" if link == "pty" else "an address"
            raise RuntimeError(
                f"{argv[0]} didn't print {what} first: {first!r} {''.join(errors)}".strip()
            )
        assert first is not None
        device = cls(proc, first.strip(), link, lines)
        device.stderr = errors
        return device

    async def open(self) -> Transport:
        if self.link == "pty":
            return await SerialTransport.open(self.port)
        return await TcpTransport.open(*parse_tcp_address(self.port))

    async def hook(self, line: str) -> str:
        assert self.proc.stdin is not None
        self.proc.stdin.write(line + "\n")
        self.proc.stdin.flush()
        reply = await asyncio.to_thread(next_line, self._lines, HOOK_TIMEOUT_S)
        assert reply is not None, f"no reply to the hook {line!r}"
        return reply.rstrip("\n")

    async def ok(self, line: str) -> str:
        reply = await self.hook(line)
        assert reply.startswith("ok"), f"{line!r} -> {reply!r}"
        return reply

    async def stop(self, sig: int = signal.SIGINT) -> int:  # type: ignore[override]
        """Send ``sig`` and wait for the program to end; its return code."""
        if self.proc.poll() is None:
            with contextlib.suppress(OSError):
                self.proc.send_signal(sig)
        return await asyncio.to_thread(_end, self.proc)


def _end(proc: subprocess.Popen[str]) -> int:
    try:
        code = proc.wait(10)
    except subprocess.TimeoutExpired:
        proc.kill()
        code = proc.wait(10)
    for pipe in (proc.stdin, proc.stdout, proc.stderr):
        if pipe is not None:
            with contextlib.suppress(OSError):
                pipe.close()
    return code


def pump(stream: Any, put: Callable[[Any], None]) -> None:
    with contextlib.suppress(ValueError, OSError):
        for line in stream:
            put(line)
    put(None)


def next_line(lines: queue.Queue[str | None], timeout: float) -> str | None:
    try:
        return lines.get(timeout=timeout)
    except queue.Empty:
        return None


__all__ = [
    "FAKE_COMMAND",
    "HOOK_TIMEOUT_S",
    "MOTION_TYPES",
    "START_TIMEOUT_S",
    "Device",
    "DeviceProcess",
    "MotionGuard",
    "MotionRefused",
    "SerialTarget",
    "SpawnTarget",
    "Target",
    "TcpTarget",
    "Unavailable",
    "message_type",
    "message_types",
    "parse_tcp_address",
]
