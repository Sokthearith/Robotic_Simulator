"""FakeDevice: the device side of protocol v0, in Python (Phase 2, P2-T3).

It speaks DEVICE_PROTOCOL.md like the firmware will, so the backend, the UI
and the tests can be built without a board. It's the reference for protocol
behaviour until the firmware exists (Phase 3), and the target of the
conformance tool (Phase 4).

Run it in-process over a loopback link::

    host, device = await start_fake_device(channels=2)
    # ... talk protocol v0 over `host` ...
    await device.close()

or in-process as a network device, listening on TCP like a Wi-Fi board
(ADR-0010; ``127.0.0.1``, port 0 = any free port)::

    server, device = await start_fake_tcp_device(channels=2)
    # ... TcpTransport.open("127.0.0.1", server.port) ...
    await device.close()

or as a serial port on a pseudo-terminal (Linux, macOS), for UI work and the
end-to-end test. The first line on stdout is the port to open::

    python -m robotic_simulator.hardware.devices.fake --pty

or as a network device. The first line on stdout is the address to connect
to, ``127.0.0.1:5757`` here (``--tcp 0`` picks a free port; the host
defaults to ``127.0.0.1``)::

    python -m robotic_simulator.hardware.devices.fake --tcp 5757

**A smaller device.** By default every channel lists every motor, encoder,
control mode and telemetry field FakeDevice knows, and ``features`` is
``["set_zero"]``. To see how the backend and the UI cope with less, describe
a smaller board, in-process (``FakeDevice``, ``start_fake_device`` and
``start_fake_tcp_device`` take the same options)::

    await start_fake_device(
        channels=2,
        features=[],                              # no set_zero
        control=["position", "velocity"],         # every channel...
        channel_support={1: {"control": ["velocity"], "encoder": ["quadrature"]}},
        max_telemetry_hz=100,
    )

or on the command line (``CH=`` gives one channel its own list; ``""`` is an
empty list)::

    python -m robotic_simulator.hardware.devices.fake --tcp 0 --features "" \\
        --control 1=velocity --encoder quadrature --max-telemetry-hz 100

It also **behaves** like the smaller board: what it doesn't advertise is
refused with ``NACK CONFIG``. DEVICE_PROTOCOL.md §6 has no code of its own
for "this board can't do that", and ``CONFIG`` is the one already used for a
motor or encoder type the board doesn't have:

- ``SET_ZERO`` when ``features`` has no ``set_zero``;
- ``SET_POSITION`` / ``SET_VELOCITY`` on a channel whose ``control`` lacks
  ``position`` / ``velocity``;
- ``CONFIGURE_JOINT`` with a ``motor`` or ``encoder`` type the channel
  doesn't list;
- ``SET_TELEMETRY`` with a field a channel doesn't list.

Over TCP it serves one client at a time: a second one gets the line
``# busy`` and is closed. A client that goes away is a silent host, nothing
more: the watchdog stops the enabled channels and latches ``WATCHDOG``, and
the next client is accepted.

On either command line, stdin takes the test hooks, one command per line, and
each gets one reply line on stdout (``ok …`` or ``error: …``)::

    fault FOLLOWING_ERROR 0     (or ENCODER, LIMIT, OVERCURRENT, …; "all" for every channel)
    estop on                    (estop off releases it; the host still has to CLEAR_FAULT)
    stall 1                     (stall 1 off)
    status

What it simulates, per channel: a motor under position or velocity control.
A trajectory limited by the channel's ``limits.vel`` and ``limits.acc``, and
the motor following it with a first-order lag (``LAG_S``). Telemetry comes at
the requested rate.

**With ``plant=True``** (``--plant``; Phase 5, P5-T4), each channel is instead
a simulated DC motor driven by a PID loop (``sim_plant.py``): inertia,
damping, friction, output saturation and encoder quantisation, stepped at
1 kHz. ``out`` is the real controller output, ``cur`` follows it. The device
then lists ``pid_tuning`` in ``features`` and ``gains:
["kp","ki","kd","i_max"]`` for every channel, and takes ``SET_GAINS``
(ADR-0011): enabled or not, names from that list, values finite and ≥ 0
(``NACK INVALID`` otherwise); the target and the fault state don't change,
and the integrator is kept, clamped to the new ``i_max``. ``CONFIGURE_JOINT``'s
``pid`` sets the gains (without it, ``sim_plant.DEFAULT_GAINS``: under 5 %
overshoot on a step), and its ``encoder.cpr`` the quantisation. Without
``plant``, ``SET_GAINS`` is ``NACK UNKNOWN_TYPE``, as on a board that
doesn't have the feature.

Behaviour (DEVICE_PROTOCOL.md §3-6):

- Up to 7 channels: ``STATUS`` and ``TELEMETRY`` must fit one line.
  ``CAPABILITIES`` takes several lines (``"more": true``) when it doesn't
  fit in one (ADR-0009).
- ``STOP`` is handled as soon as it is decoded, ahead of anything queued.
  Motion commands still queued for the stopped channels (``SET_POSITION``,
  ``SET_VELOCITY``, ``ENABLE``) are discarded: they were sent before the
  stop, so carrying them out after it would restart the motion. Each one is
  answered ``NACK STOPPED`` (none for ``ack: false``).
- **Watchdog**, armed by the first valid message. If no valid message
  arrives for ``watchdog_ms``, each enabled channel does its ``stop_mode``
  and latches ``WATCHDOG``, the device reports ``FAULT WATCHDOG`` once, and
  it turns telemetry off (the host is gone, so it stops streaming). The next
  valid message re-arms it; motion needs ``CLEAR_FAULT`` and ``ENABLE``.
  ``HELLO`` also turns telemetry off, so a new session starts clean.
- **Faults** (§6) are reported with ``FAULT`` at once.
  - ``LIMIT`` (driving past ``limits.min``/``max``, or a measured speed over
    1.2 × ``limits.vel``, as the firmware does) does a decel stop.
  - ``FOLLOWING_ERROR``, ``ENCODER`` and the driver faults disable the channel.
  - ``ESTOP`` disables every channel.
  - ``WATCHDOG``: see above.
  All of these latch. While a fault is latched, motion is refused with the
  fault's code. A channel keeps its first latched code: a later fault is
  still reported and still acts, but the code stays until ``CLEAR_FAULT``.
  After ``CLEAR_FAULT``, motion needs ``ENABLE`` again.
  ``ESTOP`` can be cleared only once the input is released.
- **NACK codes**:
  - the fault codes of §6;
  - ``UNSUPPORTED_VERSION`` (§5);
  - ``NOT_ENABLED``: motion on a disabled channel, or before ``ENABLE`` after a cleared fault;
  - ``STOPPED``: discarded by ``STOP``;
  - ``INVALID``: right type, wrong fields;
  - ``UNKNOWN_TYPE``.
  ``CONFIG`` is also used for a channel that doesn't exist, a telemetry rate
  over ``max_telemetry_hz``, ``CONFIGURE_JOINT`` on an enabled channel, and
  anything the device doesn't advertise (see "A smaller device").
  Lines with a bad CRC or bad framing get no reply: the host's timeout and
  retry handle them (§5).

**Binary protocol v1** (``bin1``, ADR-0020; DEVICE_PROTOCOL.md §8). By
default FakeDevice lists ``encodings: ["json0", "bin1"]`` in ``HELLO_ACK``
and takes ``SET_ENCODING``: it answers ``ACK`` in the encoding in use, then
reads and writes the new one from the next byte. ``encodings=["json0"]``
(``--encodings json0``) makes a v0-only device, which refuses ``SET_ENCODING
bin1`` with ``NACK CONFIG``. It goes back to v0 when its watchdog fires (after
sending ``FAULT WATCHDOG`` in bin1, then a ``\\n`` so the host's line buffer
starts clean) and when a new TCP client connects. ``encoding`` is the
encoding in use.

Test hooks: ``inject_fault``, ``set_estop``, ``stall`` (the motor stops
following, so a following error builds up), ``drop_replies``,
``reply_delay``, and a log of every received message (``received``,
``wait_for``).
"""

from __future__ import annotations

import argparse
import asyncio
import contextlib
import math
import sys
import threading
import time
from collections import Counter, deque
from collections.abc import Collection, Mapping, Sequence
from dataclasses import dataclass, field
from typing import Any, Literal

from robotic_simulator import __version__
from robotic_simulator.hardware.devices.sim_plant import (
    DEFAULT_GAINS,
    GAIN_NAMES,
    MotorParams,
    MotorSim,
    PidController,
)
from robotic_simulator.hardware.protocol import messages as m
from robotic_simulator.hardware.protocol.bin1 import ENCODINGS, SwitchingDecoder, encode_as
from robotic_simulator.hardware.protocol.capabilities import split_capabilities
from robotic_simulator.hardware.protocol.json0 import (
    DebugLine,
    Dropped,
    FrameTooLong,
    Received,
    encode,
)
from robotic_simulator.hardware.transports import (
    DEFAULT_TCP_PORT,
    LoopbackTransport,
    TcpServerTransport,
    Transport,
    TransportClosed,
    TransportError,
    loopback_pair,
    open_pty,
    serve_tcp,
)

LAG_S = 0.02
"""Time constant of the motor's first-order lag behind its trajectory (s)."""
PHYSICS_STEP_S = 0.001
"""Integration step (s). The physics catches up in whole steps of this size."""
PHYSICS_PERIOD_S = 0.005
"""How often the physics runs when nothing else asks for it, so faults show up on time."""
WRITE_TIMEOUT_S = 0.5
"""A write that blocks this long is dropped (a pseudo-terminal nobody reads)."""

OVERSPEED_FACTOR = 1.2
"""A measured speed over this × ``limits.vel`` latches ``LIMIT`` (a decel stop),
as the firmware's ``Channel::kOverspeedFactor`` does: the motor is running away."""

DEFAULT_LIMITS = m.JointLimits(min=-2 * math.pi, max=2 * math.pi, vel=6.0, acc=30.0)
MOTORS = ("stepper_closed_loop",)
ENCODERS = ("quadrature", "as5047_spi")
CONTROL_MODES = ("position", "velocity")
TELEMETRY_FIELDS: tuple[m.TelemetryField, ...] = ("pos", "vel", "cur", "err", "out")
FEATURES = ("set_zero",)
"""A default FakeDevice advertises these features, and every channel lists all of the above."""
PID_TUNING = "pid_tuning"
"""The feature a FakeDevice with ``plant=True`` adds: it takes ``SET_GAINS``."""

CONFIG = "CONFIG"
NOT_ENABLED = "NOT_ENABLED"
STOPPED = "STOPPED"
INVALID = "INVALID"
UNKNOWN_TYPE = "UNKNOWN_TYPE"
UNSUPPORTED_VERSION = "UNSUPPORTED_VERSION"
INJECTABLE_FAULTS = (
    "FOLLOWING_ERROR",
    "ENCODER",
    "LIMIT",
    "OVERCURRENT",
    "OVERTEMP",
    "UNDERVOLTAGE",
)
"""Faults ``inject_fault`` accepts. ``ESTOP`` has its own hook, ``set_estop``."""

_MOTION_TYPES = frozenset({"SET_POSITION", "SET_VELOCITY", "ENABLE"})
_DROP_NACK = {"version": UNSUPPORTED_VERSION, "invalid": INVALID, "unknown_type": UNKNOWN_TYPE}
DEFAULT_ENCODINGS = ENCODINGS
"""What a FakeDevice lists in ``HELLO_ACK`` by default: v0 and binary v1 (ADR-0020)."""
"""Dropped lines that are answered (when their ``s`` could be read); the rest get no reply."""
_FAULT_ACTION: dict[str, Literal["decel", "disable"]] = {"LIMIT": "decel"}  # the rest: disable

Mode = Literal["hold", "position", "velocity", "decel"]


@dataclass(frozen=True)
class ChannelSupport:
    """What one channel advertises in ``CAPABILITIES``, and so accepts."""

    motor: tuple[str, ...] = MOTORS
    encoder: tuple[str, ...] = ENCODERS
    control: tuple[str, ...] = CONTROL_MODES
    telemetry: tuple[m.TelemetryField, ...] = TELEMETRY_FIELDS


SUPPORT_KEYS = ("motor", "encoder", "control", "telemetry")
"""The per-channel lists of ``CAPABILITIES`` a FakeDevice can be given."""


def _names(key: str, values: Sequence[str]) -> tuple[str, ...]:
    """A list option as a tuple without repeats; telemetry fields are checked."""
    if isinstance(values, str):
        raise ValueError(f"{key} must be a list of names, not the string {values!r}")
    names = tuple(dict.fromkeys(str(v) for v in values))
    if key == "telemetry":
        unknown = [v for v in names if v not in TELEMETRY_FIELDS]
        if unknown:
            raise ValueError(
                f"unknown telemetry field(s) {', '.join(unknown)}: "
                f"choose from {', '.join(TELEMETRY_FIELDS)}"
            )
    return names


class _Refused(Exception):
    """Raised by a handler: answer the request with ``NACK code``."""

    def __init__(self, code: str, msg: str) -> None:
        super().__init__(msg)
        self.code = code
        self.msg = msg


@dataclass
class SimChannel:
    """One simulated actuator. Values are actuator SI (rad, rad/s) at the output."""

    ch: int
    limits: m.JointLimits
    stop_mode: m.StopMode = "decel"
    motor: dict[str, Any] = field(default_factory=dict)
    encoder: dict[str, Any] = field(default_factory=dict)
    enabled: bool = False
    fault: str | None = None
    needs_enable: bool = False
    """Set by ``CLEAR_FAULT``: motion is refused until the next ``ENABLE``."""
    homed: bool = False
    stalled: bool = False
    pos: float = 0.0
    """Where the motor is (what the encoder reads)."""
    vel: float = 0.0
    sp: float = 0.0
    """Where the trajectory is: the motor follows it with a first-order lag."""
    sp_vel: float = 0.0
    sp_acc: float = 0.0
    mode: Mode = "hold"
    target: float = 0.0
    target_vel: float = 0.0
    vel_cap: float = math.inf
    sim: MotorSim | None = None
    """With ``plant=True``: the motor and its PID, instead of the first-order lag."""

    @property
    def can_move(self) -> bool:
        return self.enabled and self.fault is None and not self.needs_enable

    @property
    def err(self) -> float:
        return self.sp - self.pos

    @property
    def cur(self) -> float:
        """A toy motor current (A): holding current plus terms for acceleration and speed.
        With a plant: in proportion to the controller output."""
        if not self.enabled:
            return 0.0
        if self.sim is not None:
            return self.sim.current
        return (
            0.3 + 0.5 * abs(self.sp_acc) / self.limits.acc + 0.2 * abs(self.vel) / self.limits.vel
        )

    @property
    def out(self) -> float:
        """Controller output, -1 .. 1."""
        if not self.enabled:
            return 0.0
        if self.sim is not None:
            return self.sim.output
        return max(-1.0, min(1.0, self.sp_vel / self.limits.vel + 5.0 * self.err))

    def value(self, name: m.TelemetryField) -> float:
        return {
            "pos": self.pos,
            "vel": self.vel,
            "cur": self.cur,
            "err": self.err,
            "out": self.out,
        }[name]

    def stop(self, mode: m.StopMode) -> None:
        if mode == "disable":
            self.enabled = False
            self.mode = "hold"
            self.sp, self.sp_vel = self.pos, 0.0
        elif not self.enabled:
            return
        elif mode == "hold":
            self.mode = "hold"
            self.sp_vel = 0.0
            self.target = self.sp
        else:
            self.mode = "decel"

    def step(self, dt: float, following_error_limit: float) -> str | None:
        """Advance ``dt`` seconds. Returns a fault code if this step detects one."""
        if not self.enabled:
            self.vel = self.sp_vel = self.sp_acc = 0.0
            if self.sim is not None:  # the controller is off: the motor coasts to a stop
                self.sim.step(dt, None, stalled=self.stalled)
                self.pos, self.vel = self.sim.position, self.sim.velocity
            self.sp = self.pos
            return None
        acc = self.limits.acc
        before = self.sp_vel
        d = self.target - self.sp
        if self.mode == "hold":
            self.sp_vel = 0.0
        else:
            if self.mode == "position":
                vmax = min(self.limits.vel, self.vel_cap)
                want = math.copysign(min(vmax, math.sqrt(2 * acc * abs(d))), d)
            elif self.mode == "velocity":
                want = self.target_vel
            else:  # decel
                want = 0.0
            self.sp_vel += max(-acc * dt, min(acc * dt, want - self.sp_vel))
        step = self.sp_vel * dt
        if self.mode == "position" and abs(d) <= abs(step) + 1e-12 and d * step >= 0:
            self.sp, self.sp_vel = self.target, 0.0  # arrived
        else:
            self.sp += step
        if self.mode == "decel" and self.sp_vel == 0.0:
            self.mode, self.target = "hold", self.sp
        self.sp_acc = (self.sp_vel - before) / dt
        if self.sim is not None:
            self.sim.step(dt, self.sp, stalled=self.stalled)
            self.pos, self.vel = self.sim.position, self.sim.velocity
        else:
            new = self.pos if self.stalled else self.pos + self.err * (1 - math.exp(-dt / LAG_S))
            self.vel = (new - self.pos) / dt
            self.pos = new
        lim = self.limits
        if (self.pos > lim.max and self.sp_vel > 0) or (self.pos < lim.min and self.sp_vel < 0):
            return "LIMIT"
        if abs(self.vel) > OVERSPEED_FACTOR * lim.vel:  # Channel.cpp: kOverspeedFactor
            return "LIMIT"
        if abs(self.err) > following_error_limit:
            return "FOLLOWING_ERROR"
        return None


@dataclass(frozen=True)
class LoggedMessage:
    time: float
    """``time.monotonic()`` when it was decoded."""
    message: m.Message


class FakeDevice:
    """Serve protocol v0 on ``transport`` (the device end of a link)."""

    def __init__(
        self,
        transport: Transport,
        *,
        channels: int = 1,
        watchdog_ms: int = 250,
        max_telemetry_hz: int = 500,
        features: Sequence[str] = FEATURES,
        motor: Sequence[str] = MOTORS,
        encoder: Sequence[str] = ENCODERS,
        control: Sequence[str] = CONTROL_MODES,
        telemetry: Sequence[m.TelemetryField] = TELEMETRY_FIELDS,
        channel_support: Mapping[int, Mapping[str, Sequence[str]]] | None = None,
        limits: m.JointLimits = DEFAULT_LIMITS,
        following_error_limit: float = 0.5,
        plant: bool | MotorParams = False,
        encodings: Sequence[str] = DEFAULT_ENCODINGS,
        device: str = "fake-device",
        board: str = "fake",
        fw: str = __version__,
        uid: str = "FAKE0001",
    ) -> None:
        """``features``, ``max_telemetry_hz``, and ``motor``, ``encoder``,
        ``control`` and ``telemetry`` for every channel, are what ``CAPABILITIES``
        advertises, and what the device then accepts. ``channel_support`` gives
        single channels their own lists: ``{1: {"control": ["velocity"]}}``.
        ``plant``: simulate each channel as a DC motor under PID (``True``, or
        the motor's ``MotorParams``), with ``pid_tuning`` and ``SET_GAINS``.
        ``encodings``: what ``HELLO_ACK`` lists, and ``SET_ENCODING`` accepts
        (``json0`` always; ``bin1`` too by default)."""
        if not 1 <= channels <= 255:
            raise ValueError("channels must be 1 .. 255")
        if max_telemetry_hz <= 0:
            raise ValueError("max_telemetry_hz must be greater than 0")
        self.transport = transport
        self.channels = [SimChannel(i, limits) for i in range(channels)]
        self.plant = MotorParams() if plant is True else plant or None
        """The simulated motor of every channel, or None for the first-order lag."""
        if self.plant is not None:
            for c in self.channels:
                c.sim = MotorSim(self.plant, PidController(**DEFAULT_GAINS))
            features = (*features, PID_TUNING)
        self.watchdog_ms = watchdog_ms
        self.max_telemetry_hz = max_telemetry_hz
        self.features = _names("features", features)
        every = {"motor": motor, "encoder": encoder, "control": control, "telemetry": telemetry}
        lists = {key: _names(key, every[key]) for key in SUPPORT_KEYS}
        self.support = [ChannelSupport(**lists) for _ in self.channels]  # type: ignore[arg-type]
        """Per channel: what ``CAPABILITIES`` lists for it."""
        for ch, own in (channel_support or {}).items():
            if not 0 <= ch < channels:
                raise ValueError(f"channel_support: no channel {ch} (this device has {channels})")
            unknown = sorted(set(own) - set(SUPPORT_KEYS))
            if unknown:
                raise ValueError(
                    f"channel_support[{ch}]: unknown key(s) {', '.join(unknown)}; "
                    f"use {', '.join(SUPPORT_KEYS)}"
                )
            mine = {key: _names(key, names) for key, names in own.items()}
            self.support[ch] = ChannelSupport(**{**lists, **mine})  # type: ignore[arg-type]
        self.encodings = _names("encodings", encodings)
        unknown_encodings = [e for e in self.encodings if e not in ENCODINGS]
        if unknown_encodings or "json0" not in self.encodings:
            raise ValueError(
                f"encodings must include json0 and come from {', '.join(ENCODINGS)}; "
                f"got {', '.join(self.encodings) or 'none'}"
            )
        self.encoding = "json0"
        """The encoding in use: every session starts in v0 (ADR-0020)."""
        self.following_error_limit = following_error_limit
        self.identity = {"device": device, "board": board, "fw": fw, "uid": uid}
        self._capabilities = m.Capabilities(
            s=0,
            re=0,
            channels=[
                m.ChannelCapabilities(
                    ch=c.ch,
                    motor=list(sup.motor),
                    encoder=list(sup.encoder),
                    control=list(sup.control),
                    telemetry=list(sup.telemetry),
                    max_rate_hz=1000,
                    gains=list(GAIN_NAMES) if c.sim is not None else None,
                )
                for c, sup in zip(self.channels, self.support, strict=True)
            ],
            watchdog_ms=watchdog_ms,
            max_telemetry_hz=max_telemetry_hz,
            features=list(self.features),
        )
        # CAPABILITIES may take several lines (ADR-0009); STATUS and TELEMETRY can't.
        worst_status = m.Status(
            s=65535,
            re=65535,
            state="estop",
            channels=[m.ChannelStatus(enabled=True, fault="FOLLOWING_ERROR", homed=True)]
            * channels,
            uptime_ms=10**12,
            vbus=-123.456789,
        )
        worst_row = [-123.456789] * len(TELEMETRY_FIELDS)
        worst_telemetry = m.Telemetry(s=65535, t_us=10**15, d=[worst_row] * channels)
        try:
            encode(worst_status)
            encode(worst_telemetry)
        except FrameTooLong as exc:
            raise ValueError(
                f"{channels} channels: STATUS or TELEMETRY wouldn't fit one protocol line"
            ) from exc

        # Test hooks and observations
        self.reply_delay = 0.0
        """Seconds to hold every reply back before sending it."""
        self.received: list[LoggedMessage] = []
        """Every valid message from the host, in order, ``STOP`` included."""
        self.stats: Counter[str] = Counter()
        """``received``, ``sent``, ``replies_dropped``, ``writes_dropped``, ``frames_too_long``."""
        self._drop_count = 0
        self._drop_types: frozenset[str] | None = None

        self._decoder = SwitchingDecoder("host")
        self._switch_to: str | None = None
        """Set by ``SET_ENCODING``: the encoding to use once its ACK is queued."""
        self._clients = getattr(transport, "clients", None)
        """TCP clients served so far: a new client starts in v0."""
        self._seq = m.SequenceCounter()
        self._inbox: deque[m.Message] = deque()
        self._inbox_ready = asyncio.Event()
        self._outbox: asyncio.Queue[bytes] = asyncio.Queue()
        self._log_changed = asyncio.Event()
        self._estop = False
        self._watchdog_armed = asyncio.Event()
        self._telemetry_changed = asyncio.Event()
        self._telemetry_hz = 0
        self._telemetry_fields: list[m.TelemetryField] = []
        self._t0 = self._t_physics = self._last_rx = time.monotonic()
        self._task: asyncio.Task[None] | None = None

    # ------------------------------------------------------------------
    # Lifecycle
    def start(self) -> asyncio.Task[None]:
        """Run in the background (see ``run``)."""
        if self._task is None:
            self._task = asyncio.create_task(self.run(), name="fake-device")
        return self._task

    async def run(self) -> None:
        """Serve until the link closes or ``close()`` is called."""
        self._t0 = self._t_physics = self._last_rx = time.monotonic()
        tasks = [
            asyncio.create_task(coro, name=f"fake-device {coro.__name__}")
            for coro in (
                self._read_loop(),
                self._work_loop(),
                self._write_loop(),
                self._physics_loop(),
                self._telemetry_loop(),
                self._watchdog_loop(),
            )
        ]
        try:
            done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        finally:
            for t in tasks:
                t.cancel()
            results = await asyncio.gather(*tasks, return_exceptions=True)
        for r in results:
            if isinstance(r, BaseException) and not isinstance(
                r, TransportClosed | asyncio.CancelledError
            ):
                raise r

    async def close(self) -> None:
        """Close the link and wait for the device to stop."""
        await self.transport.close()
        if self._task is not None:
            with contextlib.suppress(TransportClosed, asyncio.CancelledError):
                await self._task

    async def __aenter__(self) -> FakeDevice:
        self.start()
        return self

    async def __aexit__(self, *exc: object) -> None:
        await self.close()

    # ------------------------------------------------------------------
    # Test hooks
    def inject_fault(self, code: str, ch: int | None = 0, msg: str = "") -> None:
        """Raise a fault as the hardware would: ``FAULT`` is sent, the device acts and latches."""
        if code not in INJECTABLE_FAULTS:
            raise ValueError(f"inject_fault takes one of {INJECTABLE_FAULTS}; use set_estop")
        self._advance()
        target = None if ch is None else self.channels[ch]
        self._fault(code, target, msg or "injected by a test")

    def set_estop(self, active: bool) -> None:
        """Press (True) or release (False) the hardware E-stop input."""
        if active and not self._estop:
            self._estop = True
            self._advance()
            self._fault("ESTOP", None, "E-stop input active")
        elif not active:
            self._estop = False

    def stall(self, ch: int, stalled: bool = True) -> None:
        """Block a motor: it stops following its trajectory (a following error builds up)."""
        self.channels[ch].stalled = stalled

    def drop_replies(self, count: int = 1, types: Collection[str] | None = None) -> None:
        """Don't answer the next ``count`` requests (of ``types``, if given)."""
        self._drop_count = count
        self._drop_types = frozenset(types) if types is not None else None

    async def wait_for(self, t: str, *, timeout: float = 1.0, start: int = 0) -> LoggedMessage:
        """The first received message of type ``t`` at index ``start`` or later in ``received``."""

        async def find() -> LoggedMessage:
            seen = start
            while True:
                for logged in self.received[seen:]:
                    if logged.message.t == t:
                        return logged
                seen = max(seen, len(self.received))
                self._log_changed.clear()
                await self._log_changed.wait()

        return await asyncio.wait_for(find(), timeout)

    @property
    def telemetry(self) -> tuple[int, tuple[m.TelemetryField, ...]]:
        """The current telemetry rate (Hz, 0 = off) and fields."""
        return self._telemetry_hz, tuple(self._telemetry_fields)

    # ------------------------------------------------------------------
    # Tasks
    async def _read_loop(self) -> None:
        while True:
            data = await self.transport.read()
            clients = getattr(self.transport, "clients", None)
            if clients != self._clients:  # a new TCP connection: a new session, in v0
                self._clients = clients
                self._back_to_v0(newline=False)
            self._decoder.feed(data, after=self._on_event)

    async def _work_loop(self) -> None:
        while True:
            while not self._inbox:
                self._inbox_ready.clear()
                await self._inbox_ready.wait()
            self._handle(self._inbox.popleft())

    async def _write_loop(self) -> None:
        while True:
            chunks = [await self._outbox.get()]
            while not self._outbox.empty():
                chunks.append(self._outbox.get_nowait())
            try:
                await asyncio.wait_for(self.transport.write(b"".join(chunks)), WRITE_TIMEOUT_S)
            except TimeoutError:
                self.stats["writes_dropped"] += len(chunks)

    async def _physics_loop(self) -> None:
        while True:
            await asyncio.sleep(PHYSICS_PERIOD_S)
            self._advance()

    async def _telemetry_loop(self) -> None:
        loop = asyncio.get_running_loop()
        while True:
            if self._telemetry_hz == 0:
                self._telemetry_changed.clear()
                await self._telemetry_changed.wait()
                continue
            period = 1.0 / self._telemetry_hz
            due = loop.time() + period
            self._telemetry_changed.clear()
            while self._telemetry_hz and not self._telemetry_changed.is_set():
                with contextlib.suppress(TimeoutError):
                    await asyncio.wait_for(
                        self._telemetry_changed.wait(), max(0.0, due - loop.time())
                    )
                if self._telemetry_changed.is_set():
                    break
                self._advance()
                fields = self._telemetry_fields
                rows = [[round(c.value(f), 6) for f in fields] for c in self.channels]
                self._send(m.Telemetry(s=self._seq.next(), t_us=self._t_us(), d=rows))
                due += period
                if loop.time() - due > period:  # fell behind: don't burst to catch up
                    due = loop.time() + period

    async def _watchdog_loop(self) -> None:
        timeout = self.watchdog_ms / 1000
        while True:
            await self._watchdog_armed.wait()
            remaining = self._last_rx + timeout - time.monotonic()
            if remaining > 0:
                await asyncio.sleep(remaining)
                continue
            self._watchdog_armed.clear()
            self._advance()
            for c in self.channels:
                if c.enabled:
                    c.stop(c.stop_mode)
                    # Latched (SAFETY.md rules 1 and 4): a link that comes back
                    # doesn't resume motion by itself.
                    c.fault = c.fault or "WATCHDOG"
            self._set_telemetry(0, [])
            self._send(
                m.Fault(
                    s=self._seq.next(), code="WATCHDOG", msg=f"no message for {self.watchdog_ms} ms"
                )
            )
            self._back_to_v0()  # the host is gone: the next session starts in v0 (ADR-0020)

    # ------------------------------------------------------------------
    # Incoming
    def _on_event(self, event: Received | DebugLine | Dropped) -> str | None:
        """Handle one decoded event; return the encoding the next bytes are in, if it changes."""
        if isinstance(event, Received):
            msg = event.message
            self._last_rx = time.monotonic()
            self._watchdog_armed.set()
            self.received.append(LoggedMessage(self._last_rx, msg))
            self.stats["received"] += 1
            self._log_changed.set()
            if isinstance(msg, m.Stop):
                self._handle(msg)  # ahead of everything queued
            elif isinstance(msg, m.SetEncoding):
                # In order, but now: the bytes after it may already be in the new encoding.
                while self._inbox:
                    self._handle(self._inbox.popleft())
                self._handle(msg)  # queues the ACK in the encoding in use
                switch, self._switch_to = self._switch_to, None
                if switch is not None and switch != self.encoding:
                    self.encoding = switch
                    return switch
            else:
                self._inbox.append(msg)
                self._inbox_ready.set()
        elif isinstance(event, Dropped) and event.s is not None:
            code = _DROP_NACK.get(event.reason)
            if code is not None:
                text = (
                    "this device speaks protocol 0" if code == UNSUPPORTED_VERSION else event.detail
                )
                self._send(m.Nack(s=self._seq.next(), re=event.s, code=code, msg=text[:200]))
        return None

    def _back_to_v0(self, newline: bool = True) -> None:
        """Read and write v0 from now on (watchdog, new connection). ``newline``: send
        ``\\n`` first, so a host still in bin1 or mid-line sees a clean line start."""
        if self.encoding == "json0":
            return
        self.encoding = "json0"
        self._decoder.switch("json0")
        if newline:
            self._outbox.put_nowait(b"\n")

    def _handle(self, msg: m.Message) -> None:
        handler = getattr(self, f"_on_{msg.t.lower()}")
        try:
            replies = handler(msg)
        except _Refused as refused:
            replies = [m.Nack(s=self._seq.next(), re=msg.s, code=refused.code, msg=refused.msg)]
        if getattr(msg, "ack", None) is False:
            return
        for reply in replies:
            self._reply(msg, reply)

    def _reply(self, request: m.Message, reply: m.Message) -> None:
        if self._drop_count and (self._drop_types is None or request.t in self._drop_types):
            self._drop_count -= 1
            self.stats["replies_dropped"] += 1
            return
        if self.reply_delay > 0:
            # Encoded now: a SET_ENCODING ACK goes out in the encoding it was answered in.
            line = self._encode(reply)
            if line is not None:
                asyncio.get_running_loop().call_later(self.reply_delay, self._put, line)
        else:
            self._send(reply)

    def _encode(self, msg: m.Message) -> bytes | None:
        try:
            return encode_as(self.encoding, msg)
        except FrameTooLong:  # a value far bigger than the size check at start-up allowed for
            self.stats["frames_too_long"] += 1
        except ValueError:  # bin1: a value beyond float32
            self.stats["values_not_sendable"] += 1
        return None

    def _put(self, line: bytes) -> None:
        self._outbox.put_nowait(line)
        self.stats["sent"] += 1

    def _send(self, msg: m.Message) -> None:
        line = self._encode(msg)
        if line is not None:
            self._put(line)

    # ------------------------------------------------------------------
    # Handlers: each returns the replies to send, or raises _Refused.
    def _ack(self, msg: m.Message) -> list[m.Message]:
        return [m.Ack(s=self._seq.next(), re=msg.s)]

    def _on_hello(self, msg: m.Hello) -> list[m.Message]:
        if m.PROTOCOL_VERSION not in msg.protocols:
            raise _Refused(UNSUPPORTED_VERSION, "this device speaks protocol 0")
        self._set_telemetry(0, [])
        return [
            m.HelloAck(
                s=self._seq.next(),
                re=msg.s,
                protocol=m.PROTOCOL_VERSION,
                channels=len(self.channels),
                encodings=list(self.encodings),
                **self.identity,
            )
        ]

    def _on_get_capabilities(self, msg: m.GetCapabilities) -> list[m.Message]:
        # One line, or several with "more" for a big board (ADR-0009).
        return list(
            split_capabilities(self._capabilities.model_copy(update={"re": msg.s}), self._seq)
        )

    def _on_get_status(self, msg: m.GetStatus) -> list[m.Message]:
        self._advance()
        if self._estop:
            state: m.DeviceState = "estop"
        elif any(c.fault for c in self.channels):
            state = "fault"
        elif any(c.enabled for c in self.channels):
            state = "enabled"
        else:
            state = "idle"
        return [
            m.Status(
                s=self._seq.next(),
                re=msg.s,
                state=state,
                channels=[
                    m.ChannelStatus(enabled=c.enabled, fault=c.fault, homed=c.homed)
                    for c in self.channels
                ],
                uptime_ms=int((time.monotonic() - self._t0) * 1000),
                vbus=24.0,
            )
        ]

    def _on_configure_joint(self, msg: m.ConfigureJoint) -> list[m.Message]:
        c = self._channel(msg.ch)
        if c.enabled:
            raise _Refused("CONFIG", f"disable channel {c.ch} before configuring it")
        sup = self.support[c.ch]
        for what, given, supported in (
            ("motor", msg.motor, sup.motor),
            ("encoder", msg.encoder, sup.encoder),
        ):
            kind = given.get("type")
            if kind is not None and kind not in supported:
                raise _Refused(
                    CONFIG,
                    f"{what} type {kind!r} isn't supported on channel {c.ch} "
                    f"(it has: {', '.join(supported) or 'none'})",
                )
        c.limits, c.stop_mode, c.motor, c.encoder = (
            msg.limits,
            msg.stop_mode,
            msg.motor,
            msg.encoder,
        )
        if c.sim is not None and self.plant is not None:
            cpr = msg.encoder.get("cpr")
            c.sim.params = (
                MotorParams(**{**vars(self.plant), "counts_per_rev": cpr})
                if isinstance(cpr, int) and not isinstance(cpr, bool) and cpr > 0
                else self.plant
            )
            # `pid` sets every gain (i_max omitted: no bound), as the firmware
            # does; without `pid` the channel keeps the gains it has (§3).
            if msg.pid is not None:
                p = msg.pid
                i_max = math.inf if p.i_max is None else p.i_max
                c.sim.pid = PidController(kp=p.kp, ki=p.ki, kd=p.kd, i_max=i_max)
            else:
                c.sim.pid.reset()
        return self._ack(msg)

    def _on_enable(self, msg: m.Enable) -> list[m.Message]:
        chans = self._channels(msg.ch)
        if self._estop:
            raise _Refused("ESTOP", "the E-stop input is active")
        for c in chans:
            if c.fault:
                raise _Refused(c.fault, f"channel {c.ch} has a {c.fault} fault: CLEAR_FAULT first")
        self._advance()
        for c in chans:
            if not c.enabled:
                c.sp, c.sp_vel, c.target = c.pos, 0.0, c.pos
            c.enabled, c.needs_enable, c.mode = True, False, "hold"
        return self._ack(msg)

    def _on_disable(self, msg: m.Disable) -> list[m.Message]:
        chans = self._channels(msg.ch)
        self._advance()
        for c in chans:
            c.stop("disable")
        return self._ack(msg)

    def _movable(self, ch: int, mode: str) -> SimChannel:
        c = self._channel(ch)
        if mode not in self.support[c.ch].control:
            raise _Refused(
                CONFIG,
                f"channel {c.ch} has no {mode} control "
                f"(it has: {', '.join(self.support[c.ch].control) or 'none'})",
            )
        if c.fault:
            raise _Refused(c.fault, f"channel {c.ch} has a {c.fault} fault")
        if not c.can_move:
            raise _Refused(NOT_ENABLED, f"channel {c.ch} isn't enabled")
        return c

    def _on_set_position(self, msg: m.SetPosition) -> list[m.Message]:
        c = self._movable(msg.ch, "position")
        if not c.limits.min <= msg.pos <= c.limits.max:
            raise _Refused(
                "LIMIT",
                f"{msg.pos} is outside channel {c.ch}'s limits {c.limits.min} .. {c.limits.max}",
            )
        self._advance()
        c.mode, c.target = "position", msg.pos
        c.vel_cap = msg.vel_max if msg.vel_max is not None else math.inf
        return self._ack(msg)

    def _on_set_velocity(self, msg: m.SetVelocity) -> list[m.Message]:
        c = self._movable(msg.ch, "velocity")
        if abs(msg.vel) > c.limits.vel:
            raise _Refused(
                "LIMIT", f"{msg.vel} is over channel {c.ch}'s speed limit {c.limits.vel}"
            )
        self._advance()
        c.mode, c.target_vel = "velocity", msg.vel
        return self._ack(msg)

    def _on_get_feedback(self, msg: m.GetFeedback) -> list[m.Message]:
        chans = self._channels(msg.ch)
        self._advance()
        t_us = self._t_us()
        return [
            m.Feedback(
                s=self._seq.next(), re=msg.s, ch=c.ch, pos=c.pos, vel=c.vel, cur=c.cur, t_us=t_us
            )
            for c in chans
        ]

    def _on_set_telemetry(self, msg: m.SetTelemetry) -> list[m.Message]:
        if msg.rate_hz > self.max_telemetry_hz:
            raise _Refused(
                "CONFIG", f"{msg.rate_hz} Hz is over this device's {self.max_telemetry_hz} Hz"
            )
        if msg.rate_hz:
            for c, sup in zip(self.channels, self.support, strict=True):
                missing = [f for f in msg.fields if f not in sup.telemetry]
                if missing:
                    raise _Refused(CONFIG, f"channel {c.ch} doesn't report {', '.join(missing)}")
        self._set_telemetry(msg.rate_hz, list(msg.fields))
        return self._ack(msg)

    def _on_heartbeat(self, msg: m.Heartbeat) -> list[m.Message]:
        return []

    def _on_stop(self, msg: m.Stop) -> list[m.Message]:
        chans = self._channels(msg.ch)
        self._advance()
        for c in chans:
            c.stop(msg.mode)
        stopped = {c.ch for c in chans}
        discarded = [
            q for q in self._inbox if q.t in _MOTION_TYPES and (q.ch is None or q.ch in stopped)
        ]
        for q in discarded:
            self._inbox.remove(q)
        replies = self._ack(msg)
        for q in discarded:
            if getattr(q, "ack", None) is not False:
                self._reply(
                    q, m.Nack(s=self._seq.next(), re=q.s, code=STOPPED, msg="discarded by STOP")
                )
        return replies

    def _on_clear_fault(self, msg: m.ClearFault) -> list[m.Message]:
        chans = self._channels(msg.ch)
        if self._estop:
            raise _Refused("ESTOP", "release the E-stop before clearing the fault")
        for c in chans:
            if c.fault:
                c.fault, c.needs_enable = None, True
        return self._ack(msg)

    def _on_set_zero(self, msg: m.SetZero) -> list[m.Message]:
        if "set_zero" not in self.features:
            raise _Refused(CONFIG, "this device can't set a zero (set_zero isn't in its features)")
        c = self._channel(msg.ch)
        self._advance()
        shift = msg.pos - c.pos
        c.pos += shift
        c.sp += shift
        c.target += shift
        if c.sim is not None:
            c.sim.zero(c.pos)
        c.homed = True
        return self._ack(msg)

    def _on_set_encoding(self, msg: m.SetEncoding) -> list[m.Message]:
        """ADR-0020: ACK in the encoding in use; ``_on_event`` switches after it."""
        if msg.encoding not in self.encodings:
            raise _Refused(
                CONFIG,
                f"this device doesn't speak {msg.encoding!r} "
                f"(it speaks: {', '.join(self.encodings)})",
            )
        self._switch_to = msg.encoding
        return self._ack(msg)

    def _on_set_gains(self, msg: m.SetGains) -> list[m.Message]:
        """ADR-0011: new gains, enabled or not; nothing else changes."""
        if PID_TUNING not in self.features:
            raise _Refused(UNKNOWN_TYPE, "this device can't change gains (no pid_tuning)")
        c = self._channel(msg.ch)
        if c.sim is None:
            raise _Refused(INVALID, f"channel {c.ch} has no gains to change")
        unknown = sorted(set(msg.gains) - set(GAIN_NAMES))
        if unknown:
            raise _Refused(
                INVALID,
                f"unknown gain(s) {', '.join(unknown)}: channel {c.ch} takes "
                f"{', '.join(GAIN_NAMES)}",
            )
        self._advance()  # the old gains up to now, the new ones from here
        c.sim.pid.set_gains(msg.gains)
        return self._ack(msg)

    # ------------------------------------------------------------------
    # Helpers
    def _channel(self, ch: int) -> SimChannel:
        if ch >= len(self.channels):
            raise _Refused("CONFIG", f"no channel {ch}: this device has {len(self.channels)}")
        return self.channels[ch]

    def _channels(self, ch: int | None) -> list[SimChannel]:
        return list(self.channels) if ch is None else [self._channel(ch)]

    def _set_telemetry(self, rate_hz: int, fields: list[m.TelemetryField]) -> None:
        self._telemetry_hz, self._telemetry_fields = rate_hz, fields
        self._telemetry_changed.set()

    def _t_us(self) -> int:
        return int((time.monotonic() - self._t0) * 1e6)

    def _advance(self) -> None:
        """Bring the physics up to now in whole steps of ``PHYSICS_STEP_S``.

        Every step has the same length, so the simulated motor behaves the same
        however often it is asked (the state is at most one step old).
        """
        now = time.monotonic()
        if now - self._t_physics > 1.0:  # after a long stall, don't replay it
            self._t_physics = now - 1.0
        n = int((now - self._t_physics) / PHYSICS_STEP_S)
        self._t_physics += n * PHYSICS_STEP_S
        for _ in range(n):
            for c in self.channels:
                code = c.step(PHYSICS_STEP_S, self.following_error_limit)
                if code is not None and c.fault is None:
                    self._fault(code, c, _FAULT_TEXT[code])

    def _fault(self, code: str, target: SimChannel | None, msg: str) -> None:
        """Latch ``code``, do its action and report it (§6).

        A channel keeps the first latched code until ``CLEAR_FAULT``: a later
        fault is still reported and still acts, but doesn't overwrite it.
        """
        action = _FAULT_ACTION.get(code, "disable")
        for c in [target] if target is not None else self.channels:
            c.stop(action)
            c.fault = c.fault or code
        ch = target.ch if target is not None else None
        self._send(m.Fault(s=self._seq.next(), ch=ch, code=code, msg=msg))


_FAULT_TEXT = {
    "LIMIT": "position outside the configured limits",
    "FOLLOWING_ERROR": "the motor isn't following its target (stall or collision?)",
}


async def start_fake_device(**options: Any) -> tuple[LoopbackTransport, FakeDevice]:
    """An in-process FakeDevice on a loopback link. Returns ``(host end, device)``.

    ``options`` go to ``FakeDevice``. Stop it with ``await device.close()``.
    """
    host, end = loopback_pair(names=("host", "fake-device"))
    device = FakeDevice(end, **options)
    device.start()
    return host, device


async def start_fake_tcp_device(
    host: str = "127.0.0.1", port: int = 0, **options: Any
) -> tuple[TcpServerTransport, FakeDevice]:
    """An in-process FakeDevice listening on TCP. Returns ``(server, device)``.

    Connect to ``server.host``:``server.port`` (port 0 picks a free one).
    ``options`` go to ``FakeDevice``. Stop it with ``await device.close()``.
    """
    server = await serve_tcp(host, port)
    try:
        device = FakeDevice(server, **options)
    except BaseException:
        await server.close()
        raise
    device.start()
    return server, device


# ----------------------------------------------------------------------
# Command line
def _parse(argv: list[str] | None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog="python -m robotic_simulator.hardware.devices.fake",
        description="Run a FakeDevice (protocol v0) on a pseudo-terminal serial port, or on TCP.",
    )
    where = parser.add_mutually_exclusive_group(required=True)
    where.add_argument(
        "--pty",
        action="store_true",
        help="serve on a new pseudo-terminal; its path is the first line on stdout",
    )
    where.add_argument(
        "--tcp",
        metavar="[HOST:]PORT",
        type=_tcp_address,
        help=(
            "listen on TCP like a Wi-Fi board, one client at a time; HOST defaults to "
            f"127.0.0.1, PORT 0 picks a free one (a board uses {DEFAULT_TCP_PORT}). "
            "The address is the first line on stdout"
        ),
    )
    parser.add_argument("--channels", type=int, default=2, help="number of channels (default 2)")
    parser.add_argument(
        "--watchdog-ms", type=int, default=250, help="watchdog timeout (default 250)"
    )
    parser.add_argument(
        "--plant",
        action="store_true",
        help=(
            "simulate each channel as a DC motor under PID (pid_tuning, SET_GAINS) "
            "instead of a first-order lag"
        ),
    )
    small = parser.add_argument_group(
        "a smaller device",
        "What CAPABILITIES advertises, and the device then accepts. LIST is "
        'comma-separated; "" is an empty list. CH=LIST is for one channel only; '
        "these options can be repeated.",
    )
    parser.add_argument(
        "--encodings",
        type=_list,
        default=DEFAULT_ENCODINGS,
        metavar="LIST",
        help=(
            f"encodings listed in HELLO_ACK (default {','.join(DEFAULT_ENCODINGS)}); "
            "json0 alone makes a v0-only device"
        ),
    )
    small.add_argument(
        "--max-telemetry-hz", type=int, default=500, help="highest telemetry rate (default 500)"
    )
    small.add_argument(
        "--features",
        type=_list,
        default=FEATURES,
        metavar="LIST",
        help=f"device features (default {','.join(FEATURES)})",
    )
    for key, what, default in (
        ("motor", "motor types", MOTORS),
        ("encoder", "encoder types", ENCODERS),
        ("control", "control modes", CONTROL_MODES),
        ("telemetry", "telemetry fields", TELEMETRY_FIELDS),
    ):
        small.add_argument(
            f"--{key}",
            type=_channel_list,
            action="append",
            default=[],
            metavar="[CH=]LIST",
            help=f"{what} of every channel, or of channel CH (default {','.join(default)})",
        )
    return parser.parse_args(argv)


def _list(text: str) -> tuple[str, ...]:
    return tuple(word.strip() for word in text.split(",") if word.strip())


def _channel_list(text: str) -> tuple[int | None, tuple[str, ...]]:
    """``LIST`` (every channel) or ``CH=LIST`` (one channel)."""
    ch, sep, rest = text.partition("=")
    if not sep:
        return None, _list(text)
    if not ch.strip().isdigit():
        raise argparse.ArgumentTypeError(
            f"expected [CH=]LIST with CH a channel number, got {text!r}"
        )
    return int(ch), _list(rest)


def device_options(args: argparse.Namespace) -> dict[str, Any]:
    """The ``FakeDevice`` options the command line asks for."""
    options: dict[str, Any] = {
        "channels": args.channels,
        "watchdog_ms": args.watchdog_ms,
        "max_telemetry_hz": args.max_telemetry_hz,
        "features": args.features,
        "encodings": args.encodings,
    }
    if args.plant:
        options["plant"] = True
    per_channel: dict[int, dict[str, tuple[str, ...]]] = {}
    for key in SUPPORT_KEYS:
        for ch, names in getattr(args, key):
            if ch is None:
                options[key] = names
            else:
                per_channel.setdefault(ch, {})[key] = names
    if per_channel:
        options["channel_support"] = per_channel
    return options


def _tcp_address(text: str) -> tuple[str, int]:
    """``[HOST:]PORT`` → ``(host, port)``; an IPv6 host goes in brackets: ``[::1]:5757``."""
    host, sep, port = text.rpartition(":")
    if not sep:
        host = "127.0.0.1"
    host = host.removeprefix("[").removesuffix("]") or "127.0.0.1"
    if not port.isdigit() or not 0 <= int(port) <= 65535:
        raise argparse.ArgumentTypeError(f"expected [HOST:]PORT with PORT 0-65535, got {text!r}")
    return host, int(port)


COMMANDS_HELP = (
    "commands: fault <CODE> [<ch>|all] · estop on|off · stall <ch> [on|off] · status · help"
)


def run_command(device: FakeDevice, line: str) -> str | None:
    """Run one command-line hook (see ``COMMANDS_HELP``); return the reply line.

    Replies start with ``ok`` or ``error:``, so a test can wait for them.
    Empty lines get no reply.
    """
    words = line.split()
    if not words:
        return None
    cmd, args = words[0].lower(), words[1:]
    try:
        if cmd == "fault" and 1 <= len(args) <= 2:
            code = args[0].upper()
            where = args[1].lower() if len(args) == 2 else "0"
            ch = None if where == "all" else _channel_arg(device, where)
            device.inject_fault(code, ch)
            return f"ok fault {code} {'all' if ch is None else f'ch {ch}'}"
        if cmd == "estop" and len(args) == 1 and args[0].lower() in ("on", "off"):
            device.set_estop(args[0].lower() == "on")
            return f"ok estop {args[0].lower()}"
        if cmd == "stall" and 1 <= len(args) <= 2:
            ch = _channel_arg(device, args[0])
            on = len(args) == 1 or args[1].lower() == "on"
            device.stall(ch, on)
            return f"ok stall ch {ch} {'on' if on else 'off'}"
        if cmd == "status" and not args:
            channels = " ".join(
                f"ch{c.ch}={'enabled' if c.enabled else 'disabled'}"
                + (f",{c.fault}" if c.fault else "")
                for c in device.channels
            )
            return f"ok estop={'on' if device._estop else 'off'} {channels}"
        if cmd == "help":
            return f"ok {COMMANDS_HELP}"
    except ValueError as exc:
        return f"error: {exc}"
    return f"error: unknown command {line.strip()!r}; {COMMANDS_HELP}"


def _channel_arg(device: FakeDevice, text: str) -> int:
    if not text.isdigit() or int(text) >= len(device.channels):
        raise ValueError(f"no channel {text}: this device has {len(device.channels)}")
    return int(text)


async def _command_loop(device: FakeDevice) -> None:
    """Run commands from stdin, one per line; replies go to stdout."""
    loop = asyncio.get_running_loop()
    lines: asyncio.Queue[str | None] = asyncio.Queue()

    def read() -> None:  # a daemon thread: a blocked readline never holds up Ctrl-C
        for text in sys.stdin:
            loop.call_soon_threadsafe(lines.put_nowait, text)
        loop.call_soon_threadsafe(lines.put_nowait, None)

    threading.Thread(target=read, name="fake-device stdin", daemon=True).start()
    while (text := await lines.get()) is not None:
        reply = run_command(device, text)
        if reply is not None:
            print(reply, flush=True)


async def _serve(args: argparse.Namespace) -> None:
    end: Transport
    if args.tcp is not None:
        end = await serve_tcp(*args.tcp)
        where, hint = end.address, "Connect to that address (one client at a time)"
    else:
        end = await open_pty()
        where, hint = end.port, "Open that port"
    try:
        device = FakeDevice(end, **device_options(args))
    except BaseException:
        await end.close()
        raise
    print(where, flush=True)
    print(
        f"FakeDevice ({args.channels} channels) on {where}. {hint}; Ctrl-C to stop.\n"
        f"Test hooks on stdin, {COMMANDS_HELP}",
        file=sys.stderr,
        flush=True,
    )
    commands = asyncio.create_task(_command_loop(device))
    try:
        await device.run()
    finally:
        commands.cancel()
        await end.close()


def main(argv: list[str] | None = None) -> int:
    args = _parse(argv)
    try:
        asyncio.run(_serve(args))
    except KeyboardInterrupt:
        return 130
    except ValueError as exc:  # a device FakeDevice can't be (an unknown telemetry field...)
        print(f"error: {exc}", file=sys.stderr, flush=True)
        return 2
    except TransportError as exc:
        print(f"error: {exc}", file=sys.stderr, flush=True)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
