"""The calibration wizard's requests and the bench confirmation (Phase 7, ADR-0029,
P7-T25). Contract: docs/WEBSOCKET_API.md §9; safety: docs/SAFETY.md rule 11.

**The bench confirmation.** ``hw.bench.confirm`` → ``hw.bench {confirmed:
true}``. It lasts for the session and is cleared (an unsolicited ``hw.bench
{confirmed: false, reason}``) by a fault, a STOP, a device connecting again
or going away, a new robot, or the socket closing. ``require_bench()`` is the
first check of every bench motion (the calibration moves, automatic tuning,
the motor lab's patterns): ``BENCH_NOT_CONFIRMED`` until confirmed.

**Bench motion.** A calibration step that moves drives **one channel on its
own**, with the session's motors disabled (``HW_NOT_READY`` otherwise):
``CONFIGURE_JOINT`` with a travel window of ±(15° + 5°) around where the joint
is and 25 % of its velocity and acceleration limits (the device enforces
both), ``ENABLE``, ``SET_POSITION`` targets never more than 15° (15 mm) from
the start at ≤ 25 % speed, then ``DISABLE``. ``TEST_MOVE`` (a device with
``test_move``) gets ``test_move_max`` = 15° and ``duty`` 0.25. Each move is
checked here before it is sent (``_bounded``). The next Enable motors
configures every channel again from the robot file.

**The steps** (``hw.calib.<step>`` → ``hw.calib.result``; ``wiring`` and
``autotune`` send ``hw.calib.progress`` while they work):

- ``wiring``: motors off, the user turns the joint by hand for ``seconds``;
  which encoders saw it, and whether the joint encoder counts the other way
  (→ ``encoder2_invert``). No motion, so no bench confirmation.
- ``direction``: a 5° ``TEST_MOVE`` (or a closed-loop 5° move); a motor
  encoder that counts against the drive (→ ``encoder_invert``), a joint that
  moved against the model (→ ``direction``) or a reversed joint encoder.
  When the encoders can't tell (an open-loop stepper without a joint
  encoder), the user says how it moved: ``observed`` (no motion).
- ``gear``: −15°, back, +15°, back; the ratio from two readings approached the
  same way (backlash cancels): ``gear_ratio`` (needs ``encoder2``).
- ``protractor``: ``move`` (≤ 15°), then ``measured``: ``gear_ratio``.
- ``zero``: the ``zero_offset`` that makes the joint read ``value`` now, for an
  absolute encoder only (ADR-0028).
- ``mark_end``: motors off, the joint moved by hand to one end; that end
  with a 2° (2 mm) margin, never wider than the robot file's.
- ``autotune``: up to ``max_runs`` 5° step tests, doubling ``kp`` /
  ``pos_gain`` while the overshoot stays ≤ ``overshoot`` % (halving when the
  first run already overshoots); a gain over 10× its start is tried only with
  ``confirm``. ``keep`` / ``discard`` the best gains found.
- ``hw.calib.save`` writes what the steps found, and a ``calibrated`` block,
  to the hardware profile (``hw.profile_saved``), and to this session's
  mapping. Never to the board's flash (ADR-0027).
"""

from __future__ import annotations

import asyncio
import contextlib
import math
import time
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any

import numpy as np
from pydantic import BaseModel

from robotic_simulator.analysis.step import iae, step_metrics
from robotic_simulator.api import schemas as s
from robotic_simulator.hardware import mapping as hwmap
from robotic_simulator.hardware.devices.client import DeviceError
from robotic_simulator.hardware.manager import (
    DeviceChanged,
    FaultRaised,
    ManagedDevice,
    Stopped,
    TelemetryFrame,
)
from robotic_simulator.hardware.profiles import store
from robotic_simulator.hardware.protocol import messages as m
from robotic_simulator.joints.hardware import channel_settings
from robotic_simulator.session.patterns import BENCH_MAX_SPEED, bench_max_move
from robotic_simulator.session.robot_session import SessionError, velocity_limit

if TYPE_CHECKING:
    from robotic_simulator.hardware.manager import HwEvent
    from robotic_simulator.session.hardware import SessionHardware

TEST_STEP = math.radians(5.0)
TEST_STEP_LENGTH = 0.005
"""The direction test and the default autotune step: 5° or 5 mm."""
WINDOW_MARGIN = math.radians(5.0)
"""The travel window of a bench channel goes this much (or mm) beyond the largest move."""
END_MARGIN = math.radians(2.0)
END_MARGIN_LENGTH = 0.002
"""``mark_end``: the limit sits this far inside the end the user found."""
TEST_DUTY = 0.25
"""``TEST_MOVE``'s duty: 25 % (SAFETY.md rule 11; the device caps it at 0.3)."""
MOVE_TIMEOUT_S = 1.5
"""How long past its expected time a bench move may take to arrive."""
ARRIVED = 0.01
"""A move has arrived within this share of its length (or 0.1° / 0.1 mm)."""
GAIN_JUMP = 10.0
OPEN_LOOP_ENCODERS = frozenset({"step_count", "commanded"})
ABSOLUTE_ENCODERS = frozenset({"as5047_spi", "as5047", "as5600", "absolute"})
PROPORTIONAL = ("kp", "pos_gain")
STEP_NAMES = {
    "wiring": "wiring",
    "direction": "direction",
    "gear": "gear",
    "protractor": "gear",
    "zero": "zero",
    "mark_end": "limits",
    "autotune": "tuning",
}
"""A wizard step → its name in the profile's ``calibrated.steps``."""


@dataclass
class _Target:
    """One joint's channel, as a calibration step uses it."""

    joint: str
    kind: str
    """``revolute``, ``continuous`` or ``prismatic``."""
    device: str
    channel: int
    dev: ManagedDevice
    mapping: hwmap.JointMapping
    caps: m.ChannelCapabilities | None
    cfg: Any
    vel_limit: float
    acc_limit: float | None

    @property
    def scale(self) -> float:
        return abs(self.mapping.scale)

    @property
    def biggest(self) -> float:
        """The largest move from the start, joint units."""
        return bench_max_move(self.kind)

    @property
    def features(self) -> list[str]:
        return list(self.dev.info.capabilities.features) if self.dev.info is not None else []

    @property
    def has_encoder2(self) -> bool:
        return self.cfg is not None and self.cfg.encoder2 is not None

    @property
    def open_loop(self) -> bool:
        encoder = (self.cfg.encoder.get("type") if self.cfg is not None else None) or (
            self.caps.encoder[0] if self.caps is not None and len(self.caps.encoder) == 1 else None
        )
        return encoder in OPEN_LOOP_ENCODERS


@dataclass
class _Bench:
    """A channel driven on its own: its start and the moves sent."""

    target: _Target
    start: float
    """Actuator position when the step began."""
    start2: float | None = None
    enabled: bool = False
    sent: list[float] = field(default_factory=list)


class SessionCalibration:
    """Bench confirmation and calibration steps for one session (P7-T25)."""

    def __init__(self, hw: SessionHardware) -> None:
        self.hw = hw
        self._confirmed = False
        self.found: dict[str, dict[str, Any]] = {}
        """Per joint: what the steps propose (``CalibProposalJson`` fields, plus
        ``encoder_invert``), until ``hw.calib.save``."""
        self.steps: dict[str, list[str]] = {}
        """Per joint: the steps done (profile names), for the ``calibrated`` block."""
        self._tune: dict[str, dict[str, dict[str, float]]] = {}
        self._joint_reversed: set[str] = set()
        self._protractor: dict[str, float] = {}
        self._watch: tuple[str, int] | None = None
        self._samples: list[tuple[float, float, float | None]] = []
        self._busy = False
        self._seen: set[str] = set(hw.manager.devices) if hw is not None else set()

    # -- the bench confirmation ----------------------------------------------
    @property
    def bench_confirmed(self) -> bool:
        """The user confirmed motors on the bench and the E-stop in reach (this session)."""
        return self._confirmed

    def require_bench(self, what: str) -> None:
        """Raise ``BENCH_NOT_CONFIRMED`` unless the bench confirmation holds.
        ``what`` names the motion in the message (``"a test pattern"``)."""
        if not self.bench_confirmed:
            raise SessionError(
                "BENCH_NOT_CONFIRMED",
                f"{what} needs the bench confirmation first",
                hint="Confirm that the motors are on the bench and the E-stop is in reach"
                " (hw.bench.confirm)",
            )

    def clear(self, reason: str) -> None:
        """Forget the bench confirmation; tell the browser if there was one."""
        if self._confirmed:
            self._confirmed = False
            self.hw.push(s.HwBench(confirmed=False, reason=reason))

    # -- requests ------------------------------------------------------------
    async def handle(self, msg: BaseModel, re: str | None) -> list[BaseModel]:
        """One ``hw.bench.confirm`` or ``hw.calib.*`` request; the replies to send."""
        if isinstance(msg, s.HwBenchConfirm):
            self._confirmed = True
            return [s.HwBench(re=re, confirmed=True)]
        if isinstance(msg, s.HwCalibSave):
            return [self._save(msg, re)]
        if self._busy:
            raise SessionError("HW_BUSY", "a calibration step is already running")
        self._busy = True
        try:
            match msg:
                case s.HwCalibWiring():
                    return [await self._wiring(msg, re)]
                case s.HwCalibDirection():
                    return [await self._direction(msg, re)]
                case s.HwCalibGear():
                    return [await self._gear(msg, re)]
                case s.HwCalibProtractor():
                    return [await self._protractor_step(msg, re)]
                case s.HwCalibZero():
                    return [await self._zero(msg, re)]
                case s.HwCalibMarkEnd():
                    return [await self._mark_end(msg, re)]
                case s.HwCalibAutotune():
                    return [await self._autotune(msg, re)]
        finally:
            self._busy = False
            self._watch = None
        raise SessionError("BAD_MESSAGE", f"unhandled message type {type(msg).__name__}")

    # -- helpers -------------------------------------------------------------
    def _target(self, joint: str) -> _Target:
        hw = self.hw
        model = hw.session.model
        if model is None:
            raise SessionError(
                "NO_ROBOT", "no robot loaded", hint="Send session.load_robot {name} first"
            )
        if joint not in model.joint_order:
            raise SessionError(
                "BAD_MESSAGE",
                f"'{model.name}' has no moving joint '{joint}'",
                details=list(model.joint_order),
            )
        entry = hw.mapped(joint)
        dev = hw.manager.control(hw.id, entry.device)  # HW_BUSY from a watching tab
        caps = None
        if dev.info is not None:
            caps = next((c for c in dev.info.capabilities.channels if c.ch == entry.channel), None)
        j = model.joint(joint)
        return _Target(
            joint=joint,
            kind=j.type,
            device=entry.device,
            channel=entry.channel,
            dev=dev,
            mapping=hwmap.JointMapping(entry.gear_ratio, entry.direction, entry.zero_offset),
            caps=caps,
            cfg=hw.channel_config(entry.device, entry.channel),
            vel_limit=velocity_limit(j),
            acc_limit=j.limits.acceleration,
        )

    def _motors_off(self) -> None:
        if self.hw.session.enabled:
            raise SessionError(
                "HW_NOT_READY",
                "a calibration step drives one joint on its own: disable the motors first",
                hint="Disable the motors (hw.disable), then run the step",
            )

    def _found(self, joint: str, step: str, **proposal: Any) -> s.CalibProposalJson | None:
        """Keep what a step proposes, and mark the step done."""
        done = self.steps.setdefault(joint, [])
        if STEP_NAMES[step] not in done:
            done.append(STEP_NAMES[step])
        values = {k: v for k, v in proposal.items() if v is not None}
        if not values:
            return None
        self.found.setdefault(joint, {}).update(values)
        wire = dict(values)
        if wire.pop("motor_invert", None) is not None:
            # The motor turns against its command: an invert the board sets in its
            # sketch (saved as the profile's motor.invert; the mapping is unchanged).
            wire["regenerate_sketch"] = True
        return s.CalibProposalJson(**wire)

    def _progress(
        self, joint: str, step: s.CalibStep, fraction: float, message: str, data: Any = None
    ) -> None:
        self.hw.push(
            s.HwCalibProgress(
                joint=joint,
                step=step,
                fraction=min(1.0, max(0.0, fraction)),
                message=message,
                data=data,
            )
        )

    def _reading(self, t: _Target) -> tuple[float, float | None, float] | None:
        """The channel's latest ``pos``, ``pos2`` and frame time (device clock)."""
        entry = self.hw._frames.get(t.device)
        if entry is None:
            return None
        frame = entry[1]
        if t.channel >= len(frame.channels):
            return None
        row = frame.channels[t.channel]
        if "pos" not in row:
            return None
        return float(row["pos"]), row.get("pos2"), frame.t

    async def _fresh(self, t: _Target, timeout: float = 0.5) -> tuple[float, float | None]:
        """A reading that arrived after this call."""
        before = self.hw._frames.get(t.device)
        mark = before[0] if before is not None else -math.inf
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            entry = self.hw._frames.get(t.device)
            if entry is not None and entry[0] > mark:
                reading = self._reading(t)
                if reading is not None:
                    return reading[0], reading[1]
            await asyncio.sleep(0.01)
        raise SessionError(
            "HW_NOT_READY",
            f"no position telemetry from '{t.device}'",
            hint="Check the link (hw.status) and that the device sends pos telemetry",
        )

    def _expect_bench(self) -> None:
        """A bench motion goes on only while the confirmation holds."""
        if not self._confirmed:
            raise SessionError(
                "BENCH_NOT_CONFIRMED",
                "the bench confirmation was cleared (a fault, STOP or a reconnect), "
                "so the calibration stopped",
                hint="Check the bench, then confirm again (hw.bench.confirm)",
            )

    async def _request(self, t: _Target, cls: type[m.Message], **fields: Any) -> Any:
        try:
            return await t.dev.client.request(cls, **fields)
        except DeviceError as exc:
            from robotic_simulator.session.hardware import _device_error

            raise _device_error(exc) from exc

    async def _configure(self, t: _Target, *, with_test: bool = False) -> _Bench:
        """``CONFIGURE_JOINT`` for a bench channel: a window around where it is, 25 %
        of its speed and acceleration. Leaves it disabled."""
        status = await t.dev.client.status()
        if t.channel < len(status.channels) and status.channels[t.channel].enabled:
            await self._request(t, m.Disable, ch=t.channel)
        pos, pos2 = await self._fresh(t)
        reach = (t.biggest + WINDOW_MARGIN) * t.scale
        vel = BENCH_MAX_SPEED * t.vel_limit * t.scale
        acc = BENCH_MAX_SPEED * (t.acc_limit or 4 * t.vel_limit) * t.scale
        extra: dict[str, Any] = {}
        if with_test and "test_move" in t.features:
            extra["test_move_max"] = t.biggest * t.scale
        pid = None
        if t.cfg is not None and t.cfg.pid is not None:
            p = t.cfg.pid
            pid = m.PidGains(kp=p.kp, ki=p.ki, kd=p.kd, i_max=p.i_max)
        settings = channel_settings(t.cfg, t.mapping)
        settings.pop("pid_source", None)  # the bench follows the motor encoder
        await self._request(
            t,
            m.ConfigureJoint,
            ch=t.channel,
            limits=m.JointLimits(min=pos - reach, max=pos + reach, vel=vel, acc=acc),
            pid=pid,
            stop_mode="decel",
            **settings,
            **extra,
        )
        return _Bench(t, pos, pos2)

    def _bounded(self, bench: _Bench, target: float) -> None:
        """No bench move ends more than 15° (15 mm) from where the step started."""
        t = bench.target
        if abs(target - bench.start) > t.biggest * t.scale * (1 + 1e-9):
            raise SessionError(
                "BAD_MESSAGE",
                "a calibration move goes at most 15° (15 mm) from where the joint is",
            )

    async def _move(self, bench: _Bench, joint_delta: float) -> tuple[float, float | None]:
        """Move to ``start + joint_delta`` (joint units) at ≤ 25 % speed; the reading there."""
        t = bench.target
        self._expect_bench()
        goal = bench.start + t.mapping.velocity_to_actuator(joint_delta)
        self._bounded(bench, goal)
        if not bench.enabled:
            await self._request(t, m.Enable, ch=t.channel)
            bench.enabled = True
        here, _ = await self._fresh(t)
        vel = BENCH_MAX_SPEED * t.vel_limit * t.scale
        bench.sent.append(goal)
        await self._request(t, m.SetPosition, ch=t.channel, pos=goal, vel_max=vel)
        distance = abs(goal - here)
        tolerance = max(ARRIVED * distance, math.radians(0.1) * t.scale)
        deadline = time.monotonic() + distance / vel * 1.5 + MOVE_TIMEOUT_S
        while time.monotonic() < deadline:
            await asyncio.sleep(0.02)
            self._expect_bench()
            self._check_fault(t)
            reading = self._reading(t)
            if reading is not None and abs(reading[0] - goal) <= tolerance:
                await asyncio.sleep(0.1)  # let it settle
                return await self._fresh(t)
        raise SessionError(
            "HW_FAULT",
            f"'{t.joint}' didn't reach its calibration target in time",
            hint="Check that it turns freely and that the motor is powered",
        )

    def _check_fault(self, t: _Target) -> None:
        if t.dev.faults:
            code = next(iter(t.dev.faults.values()))
            raise SessionError(
                "HW_FAULT",
                f"'{t.device}' reported {code}: the calibration step stopped",
                hint="Find the cause, clear it (hw.clear_fault), then run the step again",
            )

    async def _finish(self, bench: _Bench) -> None:
        """The bench channel ends disabled, whatever happened."""
        with contextlib.suppress(DeviceError, SessionError):
            await self._request(bench.target, m.Disable, ch=bench.target.channel)

    # -- wiring --------------------------------------------------------------
    async def _wiring(self, msg: s.HwCalibWiring, re: str | None) -> s.HwCalibResult:
        t = self._target(msg.joint)
        self._motors_off()
        bench = await self._configure(t)  # no motion: the encoders as the profile says
        await self._finish(bench)
        pos0, pos20 = await self._fresh(t)
        need = math.radians(2.0) * t.scale
        moved = moved2 = 0.0
        seen: dict[str, bool] = {"motor": False, "joint": False}
        deadline = time.monotonic() + msg.seconds
        next_progress = 0.0
        while (now := time.monotonic()) < deadline:
            reading = self._reading(t)
            if reading is not None:
                pos, pos2, _ = reading
                moved = pos - pos0
                moved2 = (pos2 - pos20) if pos2 is not None and pos20 is not None else 0.0
                seen["motor"] = seen["motor"] or abs(moved) > need
                seen["joint"] = seen["joint"] or (t.has_encoder2 and abs(moved2) > need)
            if now >= next_progress:
                done = 1 - (deadline - now) / msg.seconds
                self._progress(t.joint, "wiring", done, "Turn the joint by hand", dict(seen))
                next_progress = now + 0.25
            if (seen["motor"] or t.open_loop) and (seen["joint"] or not t.has_encoder2):
                if seen["motor"] or seen["joint"]:
                    break
            await asyncio.sleep(0.02)
        findings: dict[str, Any] = {
            "motor": seen["motor"],
            "joint": seen["joint"] if t.has_encoder2 else None,
        }
        opposite = seen["motor"] and seen["joint"] and moved * moved2 < 0
        findings["opposite"] = opposite
        if not seen["motor"] and not seen["joint"]:
            return s.HwCalibResult(
                re=re,
                joint=t.joint,
                step="wiring",
                ok=False,
                message="no encoder saw the joint move: turn it by hand while the step runs",
                findings=findings,
            )
        problems = []
        if not seen["motor"] and not t.open_loop:
            problems.append("the motor encoder didn't see the joint move: check its wires")
        if t.has_encoder2 and not seen["joint"]:
            problems.append("the joint encoder didn't see the joint move: check its wires")
        proposal = None
        if opposite:
            problems.append("the joint encoder counts the other way from the motor encoder")
            invert = not bool((t.cfg.encoder2 or {}).get("invert", False))
            proposal = self._found(t.joint, "wiring", encoder2_invert=invert)
        else:
            self._found(t.joint, "wiring")
        return s.HwCalibResult(
            re=re,
            joint=t.joint,
            step="wiring",
            ok=not problems,
            message="; ".join(problems) or "every encoder sees the joint move, the same way",
            findings=findings,
            proposed=proposal,
        )

    # -- direction -----------------------------------------------------------
    async def _direction(self, msg: s.HwCalibDirection, re: str | None) -> s.HwCalibResult:
        t = self._target(msg.joint)
        if msg.observed is not None:
            return self._observed(t, msg.observed, re)
        self.require_bench("a calibration move")
        self._motors_off()
        servo = self.hw.motor_kind(t.device, t.channel) == "rc_servo"
        step = TEST_STEP_LENGTH if t.kind == "prismatic" else TEST_STEP
        use_test = "test_move" in t.features and not servo
        bench = await self._configure(t, with_test=use_test)
        try:
            if use_test:
                travel = t.mapping.velocity_to_actuator(step)
                self._bounded(bench, bench.start + travel)
                self._expect_bench()
                try:
                    done = await t.dev.client.test_move(
                        t.channel, travel=travel, duty=TEST_DUTY, timeout_ms=m.TEST_MOVE_MAX_MS
                    )
                except DeviceError as exc:
                    from robotic_simulator.session.hardware import _device_error

                    raise _device_error(exc) from exc
                if done.end == "stopped":
                    raise SessionError("HW_FAULT", "the test move was stopped before it ended")
                moved, moved2 = done.moved, done.moved2
            else:
                travel = t.mapping.velocity_to_actuator(step)
                pos, pos2 = await self._move(bench, step)
                moved = pos - bench.start
                moved2 = (
                    pos2 - bench.start2 if pos2 is not None and bench.start2 is not None else None
                )
                await self._move(bench, 0.0)
        finally:
            await self._finish(bench)
        return self._judge(t, travel, moved, moved2 if t.has_encoder2 else None, re)

    def _judge(
        self,
        t: _Target,
        travel: float,
        moved: float,
        moved2: float | None,
        re: str | None,
    ) -> s.HwCalibResult:
        """What a 5° test said about the motor's drive, its encoder and the joint
        encoder (channel units; the joint encoder only with ``encoder2``)."""
        small = 0.2 * abs(travel)
        findings: dict[str, Any] = {"travel": travel, "moved": moved, "moved2": moved2}
        if abs(moved) < small and (moved2 is None or abs(moved2) < small):
            return self._result(
                t, re, False, "the joint didn't move: check the motor's power and wires", findings
            )
        # An open-loop motor's "encoder" is its own command: it can't disagree.
        motor_ok = None if t.open_loop or abs(moved) < small else moved * travel > 0
        joint_ok = None if moved2 is None or abs(moved2) < small else moved2 * travel > 0
        cfg = t.cfg
        if motor_ok is False and joint_ok is False:
            findings["motor"] = "reversed"
            made = self._found(t.joint, "direction", motor_invert=not _invert(cfg, "motor"))
            return self._result(
                t,
                re,
                False,
                "the motor turns the wrong way; this is fixed in the sketch",
                findings,
                made,
            )
        if motor_ok is False:
            findings["motor_encoder"] = "reversed"
            made = self._found(t.joint, "direction", encoder_invert=not _invert(cfg, "encoder"))
            words = "the motor encoder counts against the motor: saving inverts it"
            if joint_ok is None:
                words += "; then check by eye that the joint moves the model's positive way"
            return self._result(t, re, False, words, findings, made)
        if joint_ok is False and motor_ok is True:
            findings["joint_encoder"] = "reversed"
            made = self._found(t.joint, "direction", encoder2_invert=not _invert(cfg, "encoder2"))
            return self._result(
                t,
                re,
                False,
                "the joint encoder counts backwards: saving inverts it",
                findings,
                made,
            )
        if joint_ok is False:  # an open-loop motor: its drive or the joint encoder is reversed
            self._joint_reversed.add(t.joint)
            findings["joint"] = "reversed"
            return self._result(
                t,
                re,
                False,
                "the joint encoder saw it move the other way: did the joint "
                "move the model's positive way? Answer with observed",
                findings,
            )
        if joint_ok is None and motor_ok is None:
            findings["motor"] = "unknown"
            return self._result(
                t,
                re,
                False,
                "the encoders can't tell which way the joint went: did it move "
                "the model's positive way? Answer with observed",
                findings,
            )
        findings["motor"] = "as_model"
        self._found(t.joint, "direction")
        return self._result(t, re, True, "the motor and its encoders agree", findings)

    @staticmethod
    def _result(
        t: _Target,
        re: str | None,
        ok: bool,
        message: str,
        findings: dict[str, Any],
        proposed: s.CalibProposalJson | None = None,
    ) -> s.HwCalibResult:
        return s.HwCalibResult(
            re=re,
            joint=t.joint,
            step="direction",
            ok=ok,
            message=message,
            findings=findings,
            proposed=proposed,
        )

    def _observed(self, t: _Target, observed: str, re: str | None) -> s.HwCalibResult:
        """The user's check by eye. After a test whose joint encoder disagreed with an
        open-loop motor, it says which of the two is reversed."""
        reversed_joint = t.joint in self._joint_reversed
        self._joint_reversed.discard(t.joint)
        if observed == "reversed" and reversed_joint:
            made = self._found(t.joint, "direction", motor_invert=not _invert(t.cfg, "motor"))
            return self._result(
                t,
                re,
                False,
                "the motor turns the wrong way; this is fixed in the sketch",
                {"motor": "reversed"},
                made,
            )
        if observed == "reversed":
            made = self._found(t.joint, "direction", direction=-t.mapping.direction)
            return self._result(
                t,
                re,
                False,
                "the joint moves against the model: saving flips the direction",
                {"motor": "reversed"},
                made,
            )
        if reversed_joint:
            made = self._found(t.joint, "direction", encoder2_invert=not _invert(t.cfg, "encoder2"))
            return self._result(
                t,
                re,
                False,
                "the joint encoder counts backwards: saving inverts it",
                {"motor": "as_model", "joint_encoder": "reversed"},
                made,
            )
        self._found(t.joint, "direction")
        return self._result(
            t, re, True, "the joint moves the model's positive way", {"motor": "as_model"}
        )

    # -- gear ratio ----------------------------------------------------------
    async def _gear(self, msg: s.HwCalibGear, re: str | None) -> s.HwCalibResult:
        t = self._target(msg.joint)
        if not t.has_encoder2:
            raise SessionError(
                "NOT_SUPPORTED",
                f"'{t.joint}' has no joint encoder (encoder2 in the profile) to measure against",
                hint="Use the protractor instead (hw.calib.protractor)",
            )
        self.require_bench("a calibration move")
        self._motors_off()
        bench = await self._configure(t)
        big = t.biggest
        try:
            await self._move(bench, -big)
            a = await self._move(bench, 0.0)  # both readings approached going forward
            b = await self._move(bench, big)
            await self._move(bench, 0.0)
        finally:
            await self._finish(bench)
        if a[1] is None or b[1] is None or b[1] == a[1]:
            raise SessionError("HW_NOT_READY", "the joint encoder didn't report (pos2)")
        configured = abs(t.mapping.gear_ratio)
        measured = round(configured * (b[0] - a[0]) / (b[1] - a[1]), 4)
        off = abs(measured / configured - 1)
        made = self._found(
            t.joint,
            "gear",
            gear_ratio=measured * math.copysign(1, t.mapping.gear_ratio) if off > 0.005 else None,
        )
        return s.HwCalibResult(
            re=re,
            joint=t.joint,
            step="gear",
            ok=True,
            message=f"measured gear ratio {measured:g} (the profile says {configured:g})",
            findings={"configured": configured, "measured": measured},
            proposed=made,
        )

    async def _protractor_step(self, msg: s.HwCalibProtractor, re: str | None) -> s.HwCalibResult:
        t = self._target(msg.joint)
        if msg.move is not None:
            if msg.move == 0 or abs(msg.move) > t.biggest * (1 + 1e-9):
                raise SessionError(
                    "BAD_MESSAGE", "a protractor move is more than 0 and at most 15° (15 mm)"
                )
            self.require_bench("a calibration move")
            self._motors_off()
            bench = await self._configure(t)
            try:
                await self._move(bench, msg.move)
            finally:
                await self._finish(bench)
            self._protractor[t.joint] = msg.move
            return s.HwCalibResult(
                re=re,
                joint=t.joint,
                step="protractor",
                ok=True,
                message="read how far the joint really turned, then send it as measured",
                findings={"move": msg.move},
            )
        move = self._protractor.pop(t.joint, None)
        if move is None:
            raise SessionError(
                "BAD_MESSAGE",
                "make the move first (hw.calib.protractor with move), then send what you read",
            )
        assert msg.measured is not None
        if msg.measured == 0 or msg.measured * move < 0:
            raise SessionError(
                "BAD_MESSAGE", "the measured turn must be in the same direction as the move"
            )
        configured = t.mapping.gear_ratio
        measured = round(configured * move / msg.measured, 4)
        made = self._found(t.joint, "protractor", gear_ratio=measured)
        return s.HwCalibResult(
            re=re,
            joint=t.joint,
            step="protractor",
            ok=True,
            message=f"gear ratio {abs(measured):g} (the profile says {abs(configured):g})",
            findings={"configured": abs(configured), "measured": abs(measured)},
            proposed=made,
        )

    # -- zero and travel ends ------------------------------------------------
    async def _zero(self, msg: s.HwCalibZero, re: str | None) -> s.HwCalibResult:
        t = self._target(msg.joint)
        model = self.hw.session.model
        assert model is not None
        lim = model.joint(t.joint).limits
        if (lim.lower is not None and msg.value < lim.lower) or (
            lim.upper is not None and msg.value > lim.upper
        ):
            raise SessionError("OUT_OF_LIMITS", f"{msg.value:.6g} is outside the limits")
        encoder = t.cfg.encoder.get("type") if t.cfg is not None else None
        if encoder not in ABSOLUTE_ENCODERS:
            return s.HwCalibResult(
                re=re,
                joint=t.joint,
                step="zero",
                ok=False,
                message="this joint's encoder isn't absolute (or the profile doesn't say): "
                "zero it with Set zero every session instead",
                findings={"encoder": encoder},
            )
        pos, _ = await self._fresh(t)
        offset = pos / t.mapping.scale - msg.value
        made = self._found(t.joint, "zero", zero_offset=round(offset, 6))
        return s.HwCalibResult(
            re=re,
            joint=t.joint,
            step="zero",
            ok=True,
            message="saving makes the joint read this position as the value you gave",
            findings={"actuator": pos, "value": msg.value},
            proposed=made,
        )

    async def _mark_end(self, msg: s.HwCalibMarkEnd, re: str | None) -> s.HwCalibResult:
        t = self._target(msg.joint)
        self._motors_off()
        model = self.hw.session.model
        assert model is not None
        lim = model.joint(t.joint).limits
        pos, _ = await self._fresh(t)
        q = t.mapping.to_joint(pos)
        margin = END_MARGIN_LENGTH if t.kind == "prismatic" else END_MARGIN
        file_value = lim.lower if msg.end == "lower" else lim.upper
        value = q + margin if msg.end == "lower" else q - margin
        narrower = file_value is None or (
            value > file_value if msg.end == "lower" else value < file_value
        )
        other = self.found.get(t.joint, {}).get("upper" if msg.end == "lower" else "lower")
        other = other if other is not None else (lim.upper if msg.end == "lower" else lim.lower)
        if other is not None and (value >= other if msg.end == "lower" else value <= other):
            raise SessionError(
                "BAD_MESSAGE",
                f"that {msg.end} end is past the other end: move the joint to its {msg.end} end",
            )
        findings = {"position": q, "limit": value, "robot_file": file_value}
        if not narrower:
            self._found(t.joint, "mark_end")
            return s.HwCalibResult(
                re=re,
                joint=t.joint,
                step="mark_end",
                ok=True,
                message=f"the robot file's {msg.end} limit is already inside this end: kept",
                findings=findings,
            )
        made = self._found(t.joint, "mark_end", **{msg.end: round(value, 6)})
        return s.HwCalibResult(
            re=re,
            joint=t.joint,
            step="mark_end",
            ok=True,
            message=f"the {msg.end} limit becomes this end, less a small margin",
            findings=findings,
            proposed=made,
        )

    # -- automatic tuning ----------------------------------------------------
    async def _autotune(self, msg: s.HwCalibAutotune, re: str | None) -> s.HwCalibResult:
        t = self._target(msg.joint)
        gain = (
            next((g for g in PROPORTIONAL if g in (t.caps.gains or [])), None) if t.caps else None
        )
        if "pid_tuning" not in t.features or gain is None:
            raise SessionError(
                "NOT_SUPPORTED",
                f"'{t.joint}' can't be tuned from here (no pid_tuning, or no kp / pos_gain)",
            )
        if msg.action != "run":
            return await self._keep_or_discard(t, msg.action, re)
        step = (
            msg.step
            if msg.step is not None
            else (TEST_STEP_LENGTH if t.kind == "prismatic" else TEST_STEP)
        )
        if step > (TEST_STEP_LENGTH if t.kind == "prismatic" else TEST_STEP) * (1 + 1e-9):
            raise SessionError("BAD_MESSAGE", "an autotune step is at most 5° (5 mm)")
        self.require_bench("automatic tuning")
        self._motors_off()
        bench = await self._configure(t)  # the profile's pid, as Enable motors sends it
        start = {k: v for k, v in t.dev.client.gains.get(t.channel, {}).items() if math.isfinite(v)}
        if gain not in start and "get_gains" in t.features:
            with contextlib.suppress(DeviceError):
                start = await t.dev.client.get_gains(t.channel)
        if not start.get(gain):
            await self._finish(bench)
            raise SessionError(
                "HW_NOT_READY",
                f"{gain} of '{t.joint}' isn't known (or is 0), so there is nothing to start from",
                hint="Set the gains first (hw.gains), or read them (hw.gains.read)",
            )
        runs: list[dict[str, Any]] = []
        best: dict[str, float] | None = None
        factor, value = 2.0, start[gain]
        stopped = "max_runs"
        held: float | None = None
        try:
            for k in range(msg.max_runs):
                if value > GAIN_JUMP * start[gain] * (1 + 1e-9) and not msg.confirm:
                    stopped, held = "confirm", value
                    break
                gains = {**start, gain: value}
                await self.hw.manager.set_gains(self.hw.id, t.device, t.channel, {gain: value})
                result = await self._step_run(bench, step)
                result["gains"] = gains
                runs.append(result)
                self._progress(
                    t.joint,
                    "autotune",
                    (k + 1) / msg.max_runs,
                    f"run {k + 1}: {gain} {value:g}, overshoot {result['overshoot']:.1f} %",
                    result,
                )
                over = result["overshoot"] > msg.overshoot
                if over and k == 0:
                    factor = 0.5  # too much already: come down
                elif over:
                    stopped = "overshoot"
                    break
                else:
                    best = gains
                    if factor < 1:
                        stopped = "overshoot"
                        break
                value *= factor
            final = best or start
            await self.hw.manager.set_gains(self.hw.id, t.device, t.channel, {gain: final[gain]})
        finally:
            await self._finish(bench)
        self._tune[t.joint] = {"start": start, "best": best or start}
        findings: dict[str, Any] = {"runs": runs, "stopped": stopped}
        if held is not None:
            findings["needs_confirm"] = {gain: held}
        message = (
            f"best {gain} {best[gain]:g} ({len(runs)} runs)"
            if best is not None
            else f"no run stayed under {msg.overshoot:g} % overshoot: the gains are unchanged"
        )
        if held is not None:
            message += f"; {gain} {held:g} would be over 10× its start: send again with confirm"
        return s.HwCalibResult(
            re=re,
            joint=t.joint,
            step="autotune",
            ok=best is not None,
            message=message,
            findings=findings,
            proposed=s.CalibProposalJson(gains=best) if best is not None else None,
        )

    async def _step_run(self, bench: _Bench, step: float) -> dict[str, Any]:
        """One step test out and back; the metrics of the way out."""
        t = bench.target
        self._watch, self._samples = (t.device, t.channel), []
        reading = self._reading(t)
        t_start = reading[2] if reading is not None else 0.0
        await self._move(bench, step)
        await asyncio.sleep(0.3)
        samples = list(self._samples)
        self._watch = None
        await self._move(bench, 0.0)
        times = np.array([x[0] for x in samples])
        ys = np.array([t.mapping.to_joint(x[1]) for x in samples])
        target = t.mapping.to_joint(bench.start + t.mapping.velocity_to_actuator(step))
        times, ys = (
            np.concatenate(([t_start], times)),
            np.concatenate(([t.mapping.to_joint(bench.start)], ys)),
        )
        order = np.concatenate(([True], np.diff(times) > 0))
        times, ys = times[order], ys[order]
        metrics = step_metrics(times, ys, target, float(times[0]))
        return {
            "overshoot": round(metrics.overshoot, 3),
            "settling_time": metrics.settling_time,
            "iae": iae(times, ys, target, float(times[0])),
        }

    async def _keep_or_discard(self, t: _Target, action: str, re: str | None) -> s.HwCalibResult:
        tune = self._tune.get(t.joint)
        if tune is None:
            raise SessionError("BAD_MESSAGE", "run automatic tuning first (action: run)")
        gains = tune["best"] if action == "keep" else tune["start"]
        await self.hw.manager.set_gains(self.hw.id, t.device, t.channel, dict(gains))
        if action == "keep":
            made = self._found(t.joint, "autotune", gains=dict(gains))
            message = "the tuned gains are kept: save to write them to the profile"
        else:
            self.found.get(t.joint, {}).pop("gains", None)
            made = None
            message = "the starting gains are back"
        return s.HwCalibResult(
            re=re, joint=t.joint, step="autotune", ok=True, message=message, proposed=made
        )

    # -- save ----------------------------------------------------------------
    def _save(self, msg: s.HwCalibSave, re: str | None) -> s.HwProfileSaved:
        joints = msg.joints or [j for j in self.hw.mapping if j in self.found or j in self.steps]
        if not joints:
            raise SessionError(
                "BAD_MESSAGE",
                "nothing to save: no calibration step has run",
                hint="Run a step of the wizard first",
            )
        updates: dict[str, store.JointUpdate] = {}
        for joint in joints:
            f = self.found.get(joint, {})
            updates[joint] = store.JointUpdate(
                gear_ratio=f.get("gear_ratio"),
                direction=f.get("direction"),
                zero_offset=f.get("zero_offset"),
                lower=f.get("lower"),
                upper=f.get("upper"),
                gains=f.get("gains"),
                encoder_invert=f.get("encoder_invert"),
                motor_invert=f.get("motor_invert"),
                encoder2_invert=f.get("encoder2_invert"),
                servo_park=f.get("servo_park"),
                calibrated=list(self.steps.get(joint, [])),
            )
        saved = self.hw.save_to_profile(msg.profile, updates, re)
        changed = False
        for joint in joints:
            f = self.found.pop(joint, {})
            self.steps.pop(joint, None)
            entry = self.hw.mapping.get(joint)
            if entry is None or not ({"gear_ratio", "direction", "zero_offset"} & set(f)):
                continue
            self.hw.mapping[joint] = entry.model_copy(
                update={k: f[k] for k in ("gear_ratio", "direction", "zero_offset") if k in f}
            )
            changed = True
        if changed:
            self.hw.push(self.hw._mapping_message())
        return saved

    # -- events --------------------------------------------------------------
    def on_event(self, event: HwEvent) -> None:
        """Every hardware event this session sees (telemetry, faults, STOP, devices)."""
        if isinstance(event, TelemetryFrame):
            watch = self._watch
            if watch is not None and event.device == watch[0] and watch[1] < len(event.channels):
                row = event.channels[watch[1]]
                if "pos" in row:
                    self._samples.append((event.t, float(row["pos"]), row.get("pos2")))
        elif isinstance(event, FaultRaised):
            self.clear(f"a fault on {event.device}: {event.code}")
        elif isinstance(event, Stopped):
            self.clear("STOP was pressed")
        elif isinstance(event, DeviceChanged):
            if event.status == "disconnected":
                self._seen.discard(event.device)
                self.clear(f"{event.device} disconnected")
            elif event.device not in self._seen:
                self._seen.add(event.device)
                self.clear(f"{event.device} connected")

    def on_robot_loaded(self) -> None:
        """A new robot was loaded (the bench confirmation is asked again)."""
        self.clear("a new robot was loaded")
        self.found.clear()
        self.steps.clear()
        self._tune.clear()
        self._joint_reversed.clear()
        self._protractor.clear()

    async def close(self) -> None:
        """The socket closed: end whatever runs (the manager STOPs the devices)."""
        self._confirmed = False
        self._watch = None


def _invert(cfg: Any, part: str) -> bool:
    """Whether the profile inverts a channel's ``motor``, ``encoder`` or ``encoder2``."""
    block = getattr(cfg, part, None) if cfg is not None else None
    return bool(block.get("invert", False)) if block else False
