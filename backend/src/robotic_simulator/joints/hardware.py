"""Joints on real (or FakeDevice) hardware: the Phase 3 ``JointStateSource``.

``HardwareJoints`` turns joint vectors into device messages through a
``RobotMapping`` (docs/HARDWARE_ABSTRACTION.md §2, §4) and turns telemetry
back into a ``JointState``. It makes no safety decision beyond its own input
checks: the session decides when to configure, enable, move and stop
(docs/SAFETY.md).

**Threads.** The device clients live on one asyncio event loop. ``command``,
``stop`` and ``read`` may be called from any thread (the session calls them
from a worker thread). ``command`` and ``stop`` hand their work to the loop
with ``loop.call_soon_threadsafe``, the one hand-over point, under a lock, so
the device receives commands in the order they were accepted, and those of
one thread in that thread's order. ``configure``, ``enable``, ``disable``,
``on_telemetry`` and ``aclose`` run on the loop.

**Acknowledged setpoints.** Every ``SET_POSITION`` asks for an ``ACK``, so a
refusal (``NOT_ENABLED``, a fault, ``LIMIT``) is seen: it goes to
``last_error`` and ``on_error``. ``DeviceClient`` retries a setpoint whose
ACK is late; a retry of an *older* setpoint arriving after a newer one would
send the joint back. So when a channel gets a new setpoint, the wait for the
previous one is cancelled (it was already queued, so it is still sent once,
but never again). ``ack=False`` (DEVICE_PROTOCOL.md §5, streaming) sends
without ACK or retry; refusals are then not reported.

**STOP.** ``stop`` cancels the waits (and so the retries) of every setpoint,
sends ``STOP hold`` to every mapped device, and the command becomes the
current position. ``DeviceClient`` puts ``STOP`` ahead of the lines still in
its queue, so a setpoint queued just before it could reach the device after
it. A second ``STOP hold`` goes out once the first is acknowledged, unless a
new command was accepted in between.

**Staleness.** Before the first telemetry frame, and when a mapped device has
sent none for ``stale_frames`` frame periods, ``stale`` is true; ``read``
then reports the last known values (the command before any telemetry).

Units are SI (rad, m, s) on both sides; vectors are in ``model.joint_order``.
"""

from __future__ import annotations

import asyncio
import contextlib
import logging
import math
import threading
import time
from collections.abc import Callable, Collection, Mapping, Sequence
from dataclasses import dataclass
from typing import Any, Protocol

from robotic_simulator.hardware.devices.client import DeviceClient, DeviceError
from robotic_simulator.hardware.manager import TELEMETRY_HZ, TelemetryFrame
from robotic_simulator.hardware.mapping import (
    ChannelKey,
    ChannelMapping,
    JointMapping,
    RobotMapping,
)
from robotic_simulator.hardware.profiles.profile import ChannelConfig, HardwareProfile
from robotic_simulator.hardware.protocol.messages import (
    ConfigureJoint,
    Disable,
    Enable,
    JointLimits,
    PidGains,
    SetPosition,
    StopMode,
)
from robotic_simulator.joints.source import JointState, JointStateSource
from robotic_simulator.model.robot import RobotModel

log = logging.getLogger(__name__)

STALE_FRAMES = 3.0
"""Telemetry frame periods without a frame before the state is stale."""


# --------------------------------------------------------------------------
# Errors
@dataclass(frozen=True)
class LimitViolation:
    joint: str
    value: float
    lower: float | None
    upper: float | None


class OutOfLimits(ValueError):
    """A command outside the joint limits. Nothing was sent."""

    def __init__(self, violations: Sequence[LimitViolation]) -> None:
        self.violations = tuple(violations)
        parts = [
            f"{v.joint} = {v.value:.6g} is outside "
            f"[{_fmt(v.lower, '-inf')}, {_fmt(v.upper, 'inf')}]"
            for v in self.violations
        ]
        super().__init__("command refused, outside the joint limits: " + "; ".join(parts))


class HardwareConfigError(ValueError):
    """The robot, mapping or devices can't drive hardware as they are (one ``problems`` each)."""

    def __init__(self, problems: Sequence[str]) -> None:
        self.problems = tuple(problems)
        super().__init__("; ".join(self.problems))


class HardwareJointsClosed(RuntimeError):
    """``aclose`` was called, or the event loop is gone."""


@dataclass(frozen=True)
class CommandFailure:
    """A setpoint or STOP the device refused, or that never got an answer."""

    joint: str | None
    """``None`` for a device-wide message (``STOP``)."""
    device: str
    """The device's name in the mapping."""
    channel: int | None
    message: str
    """``SET_POSITION`` or ``STOP``."""
    error: DeviceError
    code: str | None
    """The ``NACK`` code, if the device refused it."""


def _fmt(x: float | None, unbounded: str) -> str:
    return unbounded if x is None else f"{x:.6g}"


# --------------------------------------------------------------------------
# Pure parts
def check_command(
    model: RobotModel, q: Sequence[float], qd_max: Sequence[float] | None = None
) -> tuple[tuple[float, ...], tuple[float, ...] | None]:
    """Validate a command; return it as floats. No clamping.

    Raises ``ValueError`` for a wrong length, a non-finite value or a
    ``qd_max`` that isn't positive, and ``OutOfLimits`` (a ``ValueError``)
    naming every joint outside its limits. A joint without a limit on one
    side isn't limited on that side.
    """
    joints = model.moving_joints
    n = len(joints)
    if len(q) != n or (qd_max is not None and len(qd_max) != n):
        raise ValueError(f"expected {n} joint values")
    qs = tuple(float(v) for v in q)
    if not all(math.isfinite(v) for v in qs):
        raise ValueError(f"joint values must be finite numbers, got {list(qs)}")
    caps = None
    if qd_max is not None:
        caps = tuple(float(v) for v in qd_max)
        if not all(math.isfinite(v) and v > 0 for v in caps):
            raise ValueError(f"qd_max must be positive finite speeds, got {list(caps)}")
    bad = [
        LimitViolation(j.name, v, j.limits.lower, j.limits.upper)
        for j, v in zip(joints, qs, strict=True)
        if (j.limits.lower is not None and v < j.limits.lower)
        or (j.limits.upper is not None and v > j.limits.upper)
    ]
    if bad:
        raise OutOfLimits(bad)
    return qs, caps


def setpoints(
    mapping: RobotMapping, q: Sequence[float], qd_max: Sequence[float] | None = None
) -> dict[ChannelKey, tuple[float, float | None]]:
    """Joint command → ``(pos, vel_max)`` per mapped channel (actuator units).

    ``vel_max`` is ``|velocity_to_actuator(qd_max)|``, or ``None`` without ``qd_max``.
    """
    pos = mapping.positions_to_actuators(q)
    vel = mapping.velocities_to_actuators(qd_max) if qd_max is not None else {}
    return {key: (p, abs(vel[key]) if key in vel else None) for key, p in pos.items()}


def joint_limits(model: RobotModel, mapping: RobotMapping) -> dict[ChannelKey, JointLimits]:
    """The ``CONFIGURE_JOINT`` limits per mapped channel, from the robot's joint limits.

    ``CONFIGURE_JOINT`` needs position, velocity and acceleration limits, so
    every mapped joint must have all four values in the robot file
    (``limits: {lower, upper, velocity, acceleration}``). Nothing is invented:
    raises ``HardwareConfigError`` naming each missing value.
    """
    problems: list[str] = []
    out: dict[ChannelKey, JointLimits] = {}
    for c in mapping.channels:
        lim = model.joint(c.joint).limits
        missing = [
            name
            for name, value in (
                ("lower", lim.lower),
                ("upper", lim.upper),
                ("velocity", lim.velocity),
                ("acceleration", lim.acceleration),
            )
            if value is None
        ]
        if missing:
            problems.append(
                f"joint '{c.joint}' needs limits.{', limits.'.join(missing)} in the robot file "
                "before it can drive hardware (the device enforces them)"
            )
            continue
        assert lim.lower is not None and lim.upper is not None
        try:
            a = c.mapping.limits_to_actuator(lim.lower, lim.upper, lim.velocity, lim.acceleration)
            assert a.vel is not None and a.acc is not None
            out[c.key] = JointLimits(min=a.min, max=a.max, vel=a.vel, acc=a.acc)
        except ValueError as exc:
            problems.append(f"joint '{c.joint}': {exc}")
    if problems:
        raise HardwareConfigError(problems)
    return out


# --------------------------------------------------------------------------
class DeviceHandle(Protocol):
    """What ``HardwareJoints`` needs of a connected device (``ManagedDevice`` fits)."""

    id: str
    """The id telemetry frames carry (``TelemetryFrame.device``)."""
    client: DeviceClient


@dataclass
class _Telemetry:
    """The latest frame of one device. Host times are on ``HardwareJoints``' clock."""

    received: float
    device_t: float
    period: float


class HardwareJoints(JointStateSource):
    """Joints driven through a ``RobotMapping`` and the devices' ``DeviceClient``s.

    ``devices`` maps each device name used in ``mapping`` to its connected
    device (``ManagedDevice``, or anything with ``id`` and ``client``).
    ``profile`` gives each channel's ``motor``, ``encoder`` and ``pid`` for
    ``configure``. ``loop`` is the loop the clients run on (default: the
    running loop). ``q0`` is reported before any telemetry (default: the
    model's home pose). ``telemetry_period`` fixes the frame period used for
    staleness; ``None`` estimates it per device from the device clock
    (starting at ``1 / TELEMETRY_HZ``).
    """

    kind = "hardware"

    def __init__(
        self,
        model: RobotModel,
        mapping: RobotMapping,
        devices: Mapping[str, DeviceHandle],
        *,
        profile: HardwareProfile | None = None,
        loop: asyncio.AbstractEventLoop | None = None,
        q0: Sequence[float] | None = None,
        ack: bool = True,
        telemetry_period: float | None = None,
        stale_frames: float = STALE_FRAMES,
        clock: Callable[[], float] = time.monotonic,
        measured_only: Collection[str] = (),
    ) -> None:
        problems: list[str] = []
        if tuple(mapping.joint_order) != model.joint_order:
            problems.append(
                f"the mapping's joint order {list(mapping.joint_order)} isn't the robot's "
                f"{list(model.joint_order)}"
            )
        elif mapping.unmapped:
            problems.append(
                f"every moving joint must be mapped to a channel; unmapped: "
                f"{', '.join(mapping.unmapped)}"
            )
        missing = [d for d in mapping.devices if d not in devices]
        if missing:
            problems.append(f"no connected device for {', '.join(missing)}")
        if telemetry_period is not None and not telemetry_period > 0:
            problems.append("telemetry_period must be positive")
        if problems:
            raise HardwareConfigError(problems)

        self.model = model
        self.mapping = mapping
        self.ack = ack
        self.on_error: Callable[[CommandFailure], None] | None = None
        """Called on the loop thread for every failed setpoint or STOP."""
        self._devices = {name: devices[name] for name in mapping.devices}
        self._names = {dev.id: name for name, dev in self._devices.items()}
        self._configs = _channel_configs(mapping, profile)
        self.measured_only = frozenset(measured_only)
        """Phase 7 (ADR-0026): encoder-only joints. Configured and read, never
        enabled or sent a setpoint; their ``q_cmd`` is what they measure."""
        self._loop = loop if loop is not None else asyncio.get_running_loop()
        self._clock = clock
        self._fixed_period = telemetry_period
        self._stale_frames = stale_frames

        start = tuple(float(v) for v in (model.home if q0 is None else q0))
        if len(start) != len(model.joint_order):
            raise ValueError(f"q0 needs {len(model.joint_order)} values")
        self._lock = threading.Lock()
        """Guards everything below: written from the loop and from callers' threads."""
        self._q_cmd = start
        self._pos: dict[ChannelKey, float] = {}
        self._vel: dict[ChannelKey, float] = {}
        self._frames: dict[str, _Telemetry] = {}
        self._generation = 0
        """Bumped by every accepted command and stop."""
        self._last_error: CommandFailure | None = None
        self._closed = False
        # Loop thread only:
        self._inflight: dict[ChannelKey, asyncio.Task[None]] = {}
        self._tasks: set[asyncio.Task[None]] = set()
        self._configured = False

    # -- state ------------------------------------------------------------------
    @property
    def configured(self) -> bool:
        """``configure`` succeeded for every mapped channel."""
        return self._configured

    @property
    def measured(self) -> bool:
        """Every mapped device has sent at least one telemetry frame with positions."""
        with self._lock:
            return all(name in self._frames for name in self._devices)

    @property
    def stale(self) -> bool:
        """True before the first frame of every device, and when a device has sent
        none for ``stale_frames`` frame periods."""
        now = self._clock()
        with self._lock:
            for name in self._devices:
                frame = self._frames.get(name)
                if frame is None or now - frame.received > self._stale_frames * frame.period:
                    return True
            return False

    @property
    def last_error(self) -> CommandFailure | None:
        """The latest refused or unanswered setpoint or STOP (``clear_error`` resets it)."""
        with self._lock:
            return self._last_error

    def clear_error(self) -> None:
        with self._lock:
            self._last_error = None

    # -- JointStateSource -----------------------------------------------------
    def command(
        self, q: Sequence[float], qd_max: Sequence[float] | None = None
    ) -> tuple[float, ...]:
        """Send ``q`` to the devices; returns it. Rejects (doesn't clamp) out-of-limit values.

        Raises ``OutOfLimits`` or ``ValueError`` before anything is sent, and
        ``HardwareJointsClosed`` after ``aclose``. Thread-safe. Returns once the
        setpoints are handed to the event loop; a refusal by the device shows
        up later in ``last_error`` and ``on_error``.
        """
        accepted, caps = check_command(self.model, q, qd_max)
        targets = setpoints(self.mapping, accepted, caps)
        for joint in self.measured_only:
            c = self.mapping.for_joint(joint)
            if c is not None:
                targets.pop(c.key, None)
        with self._lock:
            self._generation += 1
            self._post(self._dispatch, targets)
            self._q_cmd = accepted
        return accepted

    def read(self) -> JointState:
        """Measured ``q`` and ``qd`` (mapped back to joints), the last accepted ``q_cmd``.

        Before a device's first frame its joints read ``q_cmd`` and speed 0.
        ``t`` is when the oldest of the devices' latest frames arrived (on
        ``clock``), or now without any frame.
        """
        with self._lock:
            q_cmd = self._q_cmd
            pos, vel = dict(self._pos), dict(self._vel)
            received = [f.received for f in self._frames.values()]
        n = len(q_cmd)
        q = self.mapping.positions_to_joints(pos, fallback=q_cmd)
        qd = self.mapping.velocities_to_joints(vel, fallback=(0.0,) * n)
        if self.measured_only:  # never commanded: they stay where they are measured
            order = self.model.joint_order
            q_cmd = tuple(
                q[i] if name in self.measured_only else v
                for i, (name, v) in enumerate(zip(order, q_cmd, strict=True))
            )
        t = min(received) if len(received) == len(self._devices) else self._clock()
        return JointState(t=t, q=q, qd=qd, q_cmd=q_cmd)

    def stop(self) -> None:
        """``STOP hold`` to every mapped device; the command becomes the current position.

        Thread-safe. Cancels the retries of every setpoint already sent.
        """
        here = self.read().q
        with self._lock:
            self._generation += 1
            self._post(self._stop_all, self._generation)
            self._q_cmd = here

    # -- telemetry ---------------------------------------------------------------
    def on_telemetry(self, frame: TelemetryFrame) -> None:
        """Take one ``TelemetryFrame`` from the device manager. Frames of other devices,
        and frames without ``pos``, are ignored."""
        name = self._names.get(frame.device)
        if name is None:
            return
        rows = frame.channels
        pos: dict[ChannelKey, float] = {}
        vel: dict[ChannelKey, float] = {}
        for c in self.mapping.channels:
            if c.device != name or c.channel >= len(rows):
                continue
            row = rows[c.channel]
            if "pos" in row:
                pos[c.key] = float(row["pos"])
            if "vel" in row:
                vel[c.key] = float(row["vel"])
        if not pos:
            return
        now = self._clock()
        with self._lock:
            self._pos.update(pos)
            self._vel.update(vel)
            previous = self._frames.get(name)
            period = self._fixed_period or 1.0 / TELEMETRY_HZ
            if self._fixed_period is None and previous is not None:
                period = previous.period
                dt = frame.t - previous.device_t
                if 0 < dt < 1.0:
                    period += 0.2 * (dt - period)
            self._frames[name] = _Telemetry(received=now, device_t=frame.t, period=period)

    # -- loop-side commands --------------------------------------------------------
    async def configure(self, stop_mode: StopMode = "decel") -> None:
        """``CONFIGURE_JOINT`` for every mapped channel; the channels must be disabled.

        Limits come from the robot (``joint_limits``: raises
        ``HardwareConfigError`` if one is missing, before sending anything).
        ``motor``, ``encoder`` and ``pid`` come from the profile's channel; a
        channel the profile doesn't describe gets ``motor: {}`` and
        ``encoder: {}`` (keep the board's built-in settings) and no ``pid``.
        Raises the first ``DeviceError`` (e.g. ``Nacked``).
        """
        limits = joint_limits(self.model, self.mapping)
        self._configured = False
        requests = []
        for c in self.mapping.channels:
            cfg = self._configs.get(c.key)
            requests.append(
                self._client(c.device).request(
                    ConfigureJoint,
                    ch=c.channel,
                    limits=limits[c.key],
                    pid=_pid(cfg),
                    stop_mode=stop_mode,
                    **channel_settings(cfg, c.mapping),
                )
            )
        await _all(requests)
        self._configured = True

    async def enable(self) -> None:
        """``ENABLE`` every mapped channel with a motor. Raises the first ``DeviceError``."""
        await _all(self._client(c.device).request(Enable, ch=c.channel) for c in self._driven())

    async def disable(self) -> None:
        """``DISABLE`` every mapped channel with a motor. Raises the first ``DeviceError``."""
        await _all(self._client(c.device).request(Disable, ch=c.channel) for c in self._driven())

    def _driven(self) -> list[ChannelMapping]:
        return [c for c in self.mapping.channels if c.joint not in self.measured_only]

    async def aclose(self) -> None:
        """Stop accepting commands and cancel pending waits. Sends nothing."""
        with self._lock:
            self._closed = True
        tasks = list(self._tasks)
        for task in tasks:
            task.cancel()
        for task in tasks:
            with contextlib.suppress(asyncio.CancelledError, Exception):
                await task

    # -- internals ---------------------------------------------------------------
    def _client(self, device: str) -> DeviceClient:
        return self._devices[device].client

    def _post(self, callback: Callable[..., None], *args: Any) -> None:
        """Hand work to the loop. Call with ``_lock`` held, so posts keep acceptance order."""
        if self._closed:
            raise HardwareJointsClosed("the hardware joints are closed")
        try:
            self._loop.call_soon_threadsafe(callback, *args)
        except RuntimeError as exc:  # the loop is closed
            raise HardwareJointsClosed(f"the device event loop is gone: {exc}") from exc

    def _spawn(self, coro: Any) -> asyncio.Task[None]:
        task: asyncio.Task[None] = self._loop.create_task(coro)
        self._tasks.add(task)
        task.add_done_callback(self._tasks.discard)
        return task

    def _dispatch(self, targets: dict[ChannelKey, tuple[float, float | None]]) -> None:
        """On the loop: send one accepted command, channel by channel."""
        for key, (pos, vel_max) in targets.items():
            client = self._client(key.device)
            if not self.ack:
                try:
                    client.send(SetPosition, ch=key.channel, pos=pos, vel_max=vel_max, ack=False)
                except DeviceError as exc:
                    self._failed(key.device, key.channel, "SET_POSITION", exc)
                continue
            previous = self._inflight.get(key)
            task = self._spawn(self._set_position(client, key, pos, vel_max, previous))
            self._inflight[key] = task
            task.add_done_callback(lambda t, key=key: self._settled(key, t))

    def _settled(self, key: ChannelKey, task: asyncio.Task[None]) -> None:
        if self._inflight.get(key) is task:
            del self._inflight[key]

    async def _set_position(
        self,
        client: DeviceClient,
        key: ChannelKey,
        pos: float,
        vel_max: float | None,
        previous: asyncio.Task[None] | None,
    ) -> None:
        # Tasks start in creation order, so ``previous`` has already queued its
        # line. Cancelling it now only stops its wait and its retries.
        if previous is not None:
            previous.cancel()
        try:
            await client.request(SetPosition, ch=key.channel, pos=pos, vel_max=vel_max)
        except DeviceError as exc:
            self._failed(key.device, key.channel, "SET_POSITION", exc)

    def _stop_all(self, generation: int) -> None:
        """On the loop: no retries of older setpoints, then ``STOP hold`` everywhere."""
        for task in list(self._inflight.values()):
            task.cancel()
        self._inflight.clear()
        for name in self._devices:
            self._spawn(self._stop_device(name, generation))

    async def _stop_device(self, name: str, generation: int) -> None:
        client = self._client(name)
        try:
            await client.stop(mode="hold")
            with self._lock:
                again = self._generation == generation
            if again:  # a setpoint queued before the STOP may have gone out after it
                await client.stop(mode="hold")
        except DeviceError as exc:
            self._failed(name, None, "STOP", exc)

    def _failed(self, device: str, channel: int | None, message: str, exc: DeviceError) -> None:
        mapped = self.mapping.for_channel(device, channel) if channel is not None else None
        failure = CommandFailure(
            joint=mapped.joint if mapped else None,
            device=device,
            channel=channel,
            message=message,
            error=exc,
            code=getattr(exc, "code", None),
        )
        with self._lock:
            self._last_error = failure
        log.warning("%s to %s (channel %s) failed: %s", message, device, channel, exc)
        if self.on_error is not None:
            try:
                self.on_error(failure)
            except Exception:
                log.exception("HardwareJoints.on_error failed")


def _channel_configs(
    mapping: RobotMapping, profile: HardwareProfile | None
) -> dict[ChannelKey, ChannelConfig]:
    if profile is None:
        return {}
    out: dict[ChannelKey, ChannelConfig] = {}
    for c in mapping.channels:
        device = profile.device(c.device)
        cfg = device.channel(c.channel) if device is not None else None
        if cfg is not None:
            out[c.key] = cfg
    return out


def channel_settings(cfg: ChannelConfig | None, mapping: JointMapping) -> dict[str, Any]:
    """``CONFIGURE_JOINT``'s ``motor`` and ``encoder`` and its Phase 7 fields for one
    channel, from the profile (none: the board's own settings).

    An RC servo's ``servo`` block goes into ``motor`` (``park`` as the actuator
    position); the joint encoder (``encoder2``) is sent with its ``cpr`` and a
    ``ratio`` that defaults to the mapping's gear ratio, so ``pos2`` reads like
    ``pos`` when the gear is right (ADR-0025)."""
    if cfg is None:
        return {"motor": {}, "encoder": {}}
    motor = dict(cfg.motor)
    if cfg.servo is not None:
        motor.update(
            min_us=cfg.servo.min_us,
            max_us=cfg.servo.max_us,
            range=cfg.servo.range,
            park=mapping.to_actuator(cfg.servo.park),
        )
    out: dict[str, Any] = {"motor": motor, "encoder": dict(cfg.encoder)}
    if cfg.encoder2 is not None:
        out["encoder2"] = {"ratio": abs(mapping.gear_ratio), **cfg.encoder2}
    if cfg.pid_source is not None:
        out["pid_source"] = cfg.pid_source
    return out


def _pid(cfg: ChannelConfig | None) -> PidGains | None:
    if cfg is None or cfg.pid is None:
        return None
    p = cfg.pid
    return PidGains(kp=p.kp, ki=p.ki, kd=p.kd, i_max=p.i_max)


async def _all(requests: Any) -> None:
    """Run the requests together; raise the first error once all have finished."""
    results = await asyncio.gather(*requests, return_exceptions=True)
    for r in results:
        if isinstance(r, BaseException):
            raise r
