"""The motor lab's session requests: test patterns and the encoder compare
(Phase 7, ADR-0029, P7-T23). Contract: docs/WEBSOCKET_API.md §9.

- ``hw.pattern.start {joint, kind, amplitude, period, cycles}`` →
  ``hw.pattern {running: true, recording}``. The pattern is generated here,
  around the joint's command (``pattern_offset``: a sine, a triangle, or
  ``back_and_forth``, out to ``amplitude`` and back once per period), and
  checked before anything moves: every sample inside the joint limits
  (``OUT_OF_LIMITS``) and no collision over one period (``COLLISION``). On a
  device also: the bench confirmation (``BENCH_NOT_CONFIRMED``, SAFETY.md
  rule 11), the motors enabled (``HW_NOT_READY``), ``amplitude`` ≤ 15° (15 mm)
  and a peak speed ≤ 25 % of the joint's velocity limit and ≤ the speed cap
  (``BAD_MESSAGE``, saying the shortest period that would do). Then it streams
  a setpoint ``PATTERN_HZ`` times a second, recorded on a device (``recording``).
- It ends by itself after ``cycles`` periods (back at the start): an
  unsolicited ``hw.pattern {running: false, reason: "finished"}``; on STOP or
  Disable motors (``stopped``), a fault (``fault``), the device going away
  (``disconnected``), a new robot or the socket closing.
- ``hw.pattern.stop`` → ``hw.pattern {running: false, reason: "stopped"}``;
  the joint holds where it is (``STOP hold``).
- ``analysis.encoders {recording, joint}`` → ``analysis.encoder_compare``:
  motor encoder (``pos``) against joint encoder (``pos2``), both on the joint
  side, through ``analysis.encoders.compare_encoders`` (gear check, backlash,
  drift).
"""

from __future__ import annotations

import asyncio
import contextlib
import math
import time
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

import numpy as np
from pydantic import BaseModel

from robotic_simulator.analysis.encoders import compare_encoders
from robotic_simulator.api import schemas as s
from robotic_simulator.collision import first_collision_along
from robotic_simulator.hardware.manager import (
    DeviceChanged,
    FaultRaised,
    HardwareError,
    Stopped,
)
from robotic_simulator.joints import HardwareJointsClosed
from robotic_simulator.session import tuning
from robotic_simulator.session.robot_session import SessionError, velocity_limit

if TYPE_CHECKING:
    from robotic_simulator.hardware.manager import HwEvent
    from robotic_simulator.session.hardware import SessionHardware

PATTERN_HZ = 50
"""Setpoints per second while a pattern plays."""
BENCH_MAX_ANGLE = math.radians(15.0)
BENCH_MAX_LENGTH = 0.015
"""The largest pattern amplitude (and calibration move) on a device: 15° or 15 mm (rule 11)."""
BENCH_MAX_SPEED = 0.25
"""The fastest a bench motion may go: this share of the joint's velocity limit (rule 11)."""
CHECK_SAMPLES = 100
"""Poses per period checked for limits and collisions before a pattern starts."""


# ---------------------------------------------------------------------------
# The patterns (pure)
# ---------------------------------------------------------------------------
def pattern_offset(kind: str, amplitude: float, period: float, t: float) -> float:
    """How far from its start the joint is ``t`` s into a pattern (rad or m).

    ``sine``: ``A sin(2πt/P)``; ``triangle``: 0 → A → 0 → −A → 0 at constant
    speed; ``back_and_forth``: out to ``A`` and back, ``A (1 − cos(2πt/P)) / 2``.
    Every pattern is back at 0 after each whole period."""
    phase = (t / period) % 1.0
    if kind == "sine":
        return amplitude * math.sin(2 * math.pi * phase)
    if kind == "triangle":
        if phase < 0.25:
            return amplitude * 4 * phase
        if phase < 0.75:
            return amplitude * (2 - 4 * phase)
        return amplitude * (4 * phase - 4)
    if kind == "back_and_forth":
        return amplitude * (1 - math.cos(2 * math.pi * phase)) / 2
    raise ValueError(f"unknown pattern '{kind}'")


def pattern_peak_speed(kind: str, amplitude: float, period: float) -> float:
    """The pattern's highest speed (rad/s or m/s)."""
    factor = {"sine": 2 * math.pi, "triangle": 4.0, "back_and_forth": math.pi}[kind]
    return factor * amplitude / period


def bench_max_move(joint_type: str) -> float:
    """The largest bench motion of a joint: 15° (rad) or 15 mm (m)."""
    return BENCH_MAX_LENGTH if joint_type == "prismatic" else BENCH_MAX_ANGLE


@dataclass
class _Run:
    joint: str
    kind: s.PatternKind
    amplitude: float
    period: float
    cycles: int
    index: int
    start: tuple[float, ...]
    caps: list[float]
    hardware: bool
    device: str | None
    recording: str | None
    t0: float = 0.0
    task: asyncio.Task[None] | None = None

    @property
    def duration(self) -> float:
        return self.period * self.cycles

    def elapsed(self) -> float:
        return min(time.monotonic() - self.t0, self.duration)


class SessionPatterns:
    """Test patterns and the encoder compare for one session (P7-T23)."""

    def __init__(self, hw: SessionHardware) -> None:
        self.hw = hw
        self._run: _Run | None = None

    async def handle(self, msg: BaseModel, re: str | None) -> list[BaseModel]:
        """One ``hw.pattern.*`` or ``analysis.encoders`` request; the replies to send."""
        match msg:
            case s.HwPatternStart():
                return await self._start(msg, re)
            case s.HwPatternStop():
                run = self._run
                if run is None:
                    raise SessionError(
                        "BAD_MESSAGE",
                        "no pattern is running",
                        hint="Start one first (hw.pattern.start)",
                    )
                self._hold(run)
                return [self._end(run, "stopped", re=re, push=False)]
            case s.AnalysisEncoders():
                return await self._encoders(msg, re)
        raise SessionError("BAD_MESSAGE", f"unhandled message type {type(msg).__name__}")

    # -- start ---------------------------------------------------------------
    async def _start(self, msg: s.HwPatternStart, re: str | None) -> list[BaseModel]:
        hw, session = self.hw, self.hw.session
        model = session.model
        if model is None or session.source is None:
            raise SessionError(
                "NO_ROBOT", "no robot loaded", hint="Send session.load_robot {name} first"
            )
        joints = list(model.joint_order)
        if msg.joint not in joints:
            raise SessionError(
                "BAD_MESSAGE", f"'{model.name}' has no moving joint '{msg.joint}'", details=joints
            )
        if self._run is not None:
            raise SessionError(
                "HW_BUSY",
                f"a pattern is already running on '{self._run.joint}'",
                hint="Stop it first (hw.pattern.stop)",
            )
        joint = model.joint(msg.joint)
        on_device = session.mode == "hardware"
        cap = velocity_limit(joint)
        device: str | None = None
        if on_device:
            entry = hw.mapped(msg.joint)
            device = entry.device
            hw.calibration.require_bench("a test pattern")  # rule 11
            if not session.enabled or session.hardware is None:
                raise SessionError(
                    "HW_NOT_READY",
                    "a test pattern needs the motors enabled, so nothing was sent",
                    hint="Enable the motors first (hw.enable)",
                )
            if msg.joint in session.hardware.measured_only:
                raise SessionError(
                    "HW_NOT_READY", f"'{msg.joint}' has no motor (encoder only): it can't move"
                )
            hw.manager.control(hw.id, device)  # HW_BUSY from a watching tab
            biggest = bench_max_move(joint.type)
            if msg.amplitude > biggest * (1 + 1e-9):
                unit = "15 mm" if joint.type == "prismatic" else "15°"
                raise SessionError(
                    "BAD_MESSAGE",
                    f"a test pattern on a device goes at most {unit} from its start",
                    hint=f"Choose an amplitude of {biggest:.4g} or less",
                )
            cap = min(BENCH_MAX_SPEED, session.speed) * velocity_limit(joint)
            peak = pattern_peak_speed(msg.kind, msg.amplitude, msg.period)
            if peak > cap * (1 + 1e-9):
                shortest = msg.period * peak / cap
                raise SessionError(
                    "BAD_MESSAGE",
                    f"this pattern would go {peak:.3g} at its fastest, over the bench limit "
                    f"of {cap:.3g} (25 % of the velocity limit, and the speed cap)",
                    hint=f"Make the period {shortest:.2f} s or longer, or the amplitude smaller",
                )
        index = joints.index(msg.joint)
        start = tuple(session.source.read().q_cmd)
        self._check(model, msg, index, start)
        recording = None
        if on_device:
            channels = tuple(c for c in hw.robot_mapping(model).channels if c.joint == msg.joint)
            with contextlib.suppress(HardwareError):
                recording = hw.manager.start_recording(
                    hw.id,
                    channels,
                    seconds=min(60.0, msg.period * msg.cycles + 1.0),
                    gains=hw._gains_of(channels),
                    robot=model.name,
                )
        caps = [
            min(BENCH_MAX_SPEED, session.speed) * velocity_limit(j)
            if on_device
            else velocity_limit(j)
            for j in model.moving_joints
        ]
        run = _Run(
            joint=msg.joint,
            kind=msg.kind,
            amplitude=msg.amplitude,
            period=msg.period,
            cycles=msg.cycles,
            index=index,
            start=start,
            caps=caps,
            hardware=on_device,
            device=device,
            recording=recording,
            t0=time.monotonic(),
        )
        self._run = run
        run.task = asyncio.get_running_loop().create_task(self._play(run))
        return [
            s.HwPattern(
                re=re, joint=run.joint, kind=run.kind, running=True, recording=run.recording
            )
        ]

    @staticmethod
    def _check(model: Any, msg: s.HwPatternStart, index: int, start: tuple[float, ...]) -> None:
        """Limits and collisions over one period, before anything moves."""
        joint = model.moving_joints[index]
        ts = np.linspace(0.0, msg.period, CHECK_SAMPLES + 1)
        values = [
            start[index] + pattern_offset(msg.kind, msg.amplitude, msg.period, float(t)) for t in ts
        ]
        lo, hi = joint.limits.lower, joint.limits.upper
        if (lo is not None and min(values) < lo - 1e-9) or (
            hi is not None and max(values) > hi + 1e-9
        ):
            raise SessionError(
                "OUT_OF_LIMITS",
                f"the pattern would take '{msg.joint}' outside its limits, so nothing was sent",
                hint="Choose a smaller amplitude, or start further from the limit",
                details=[f"{msg.joint}: [{min(values):.4g}, {max(values):.4g}] vs [{lo}, {hi}]"],
            )
        qs = np.tile(np.asarray(start, dtype=float), (len(values), 1))
        qs[:, index] = values
        hit = first_collision_along(model, qs, ts / msg.period, ignore_start=True)
        if hit is not None:
            raise SessionError(
                "COLLISION",
                f"the pattern would collide {hit.at:.0%} of the way through a period, "
                "so nothing was sent",
                hint="Choose a smaller amplitude, or another start pose",
                details={"pairs": [[p.a, p.b] for p in hit.pairs], "at": round(hit.at, 4)},
            )

    # -- playing -------------------------------------------------------------
    async def _play(self, run: _Run) -> None:
        try:
            while True:
                t = run.elapsed()
                q = list(run.start)
                q[run.index] += pattern_offset(run.kind, run.amplitude, run.period, t)
                if not await self._send(run, q):
                    self._end(run, "stopped")
                    return
                if t >= run.duration:
                    break
                await asyncio.sleep(1.0 / PATTERN_HZ)
        except (SessionError, HardwareJointsClosed, ValueError):
            self._end(run, "stopped")
            return
        self._end(run, "finished")

    async def _send(self, run: _Run, q: list[float]) -> bool:
        """One setpoint; False when the motion can't go on (motors off)."""
        session = self.hw.session
        async with self.hw.lock:
            if run.hardware:
                hardware = session.hardware
                if not session.enabled or hardware is None:
                    return False
                hardware.command(q, run.caps)
            else:
                if session.source is None or session.mode != "simulation":
                    return False
                session.source.command(q)
        return True

    def _hold(self, run: _Run) -> None:
        """The joint stops where it is."""
        session = self.hw.session
        source = session.hardware if run.hardware else session.source
        if source is not None and (not run.hardware or session.enabled):
            with contextlib.suppress(HardwareJointsClosed):
                source.stop()

    def _end(
        self, run: _Run, reason: str, *, re: str | None = None, push: bool = True
    ) -> s.HwPattern:
        """Forget ``run`` (cancel it unless it is the caller) and say why it ended."""
        if self._run is not run:
            return self._message(run, reason, re)
        self._run = None
        task = run.task
        if task is not None and task is not asyncio.current_task():
            task.cancel()
        if run.recording is not None and self.hw.manager.recorder.recording_id == run.recording:
            self.hw.manager.stop_recording(self.hw.id)
        message = self._message(run, reason, re)
        if push:
            self.hw.push(message)
        return message

    @staticmethod
    def _message(run: _Run, reason: str, re: str | None) -> s.HwPattern:
        t = run.elapsed()
        return s.HwPattern(
            re=re,
            joint=run.joint,
            kind=run.kind,
            running=False,
            t=round(t, 3),
            cycles_done=min(run.cycles, int(t / run.period + 1e-9)),
            recording=run.recording,
            reason=reason,  # type: ignore[arg-type]
        )

    # -- encoder compare -----------------------------------------------------
    async def _encoders(self, msg: s.AnalysisEncoders, re: str | None) -> list[BaseModel]:
        _, trace = self.hw._kept(msg.recording, msg.joint)
        if "pos" not in trace.fields or "pos2" not in trace.fields:
            raise SessionError(
                "BAD_MESSAGE",
                f"recording '{msg.recording}' has no joint encoder (pos2) for '{msg.joint}'",
                hint="Record a joint with a second encoder (encoder2 in the profile)",
            )
        length = self.hw._length_unit(msg.joint)
        try:
            return [await asyncio.to_thread(_compare, msg, re, trace, length)]
        except ValueError as exc:
            raise SessionError(
                "BAD_MESSAGE",
                f"the encoders couldn't be compared: {exc}",
                hint="Record a stretch where the joint moves (a test pattern)",
            ) from None

    # -- events --------------------------------------------------------------
    def on_event(self, event: HwEvent) -> None:
        """Every hardware event this session sees (a STOP, fault or disconnect ends a pattern)."""
        run = self._run
        if run is None or not run.hardware or getattr(event, "device", None) != run.device:
            return
        if isinstance(event, Stopped):
            self._end(run, "stopped")
        elif isinstance(event, FaultRaised):
            self._end(run, "fault")
        elif isinstance(event, DeviceChanged) and event.status == "disconnected":
            self._end(run, "disconnected")

    def on_robot_loaded(self) -> None:
        """A new robot was loaded: a pattern of the old one ends."""
        if self._run is not None:
            self._end(self._run, "stopped")

    async def close(self) -> None:
        """The socket closed: end a running pattern (the manager STOPs the devices)."""
        run = self._run
        if run is not None:
            self._end(run, "stopped", push=False)
            if run.task is not None:
                with contextlib.suppress(asyncio.CancelledError):
                    await run.task


def _compare(
    msg: s.AnalysisEncoders, re: str | None, trace: Any, length: str
) -> s.AnalysisEncoderCompare:
    t = np.asarray(trace.t, dtype=float)
    motor = np.asarray(trace.fields["pos"], dtype=float)
    joint = np.asarray(trace.fields["pos2"], dtype=float)
    keep = np.isfinite(t) & np.isfinite(motor) & np.isfinite(joint)
    t, motor, joint = t[keep], motor[keep], joint[keep]
    result = compare_encoders(t, motor, joint)
    mapping = getattr(trace, "mapping", None)
    gear = None
    if mapping is not None:
        configured = abs(float(mapping.gear_ratio))
        gear = s.GearCheckJson(
            configured=configured,
            suggested=round(configured * (1 + result.gear_error), 6),
            error_pct=round(100 * result.gear_error, 4),
        )
    t0 = float(t[0])
    series = [
        tuning.series("motor", length, t, motor, t0),
        tuning.series("joint", length, t, joint, t0),
        tuning.series("delta", length, t, result.delta, t0),
    ]
    index = np.unique(np.linspace(0, len(t) - 1, min(len(t), tuning.MAX_POINTS)).astype(int))
    xs, ys = joint[index].tolist(), motor[index].tolist()
    return s.AnalysisEncoderCompare(
        re=re,
        recording=msg.recording,
        joint=msg.joint,
        delta=s.EncoderStatsJson(mean=result.mean, rms=result.rms, max_abs=result.max_abs),
        backlash=result.backlash,
        drift=result.drift,
        gear=gear,
        series=series,
        xy=s.XyJson(x_name="joint", y_name="motor", unit=length, x=xs, y=ys),
    )
