"""The hardware side of one WebSocket session (docs/WEBSOCKET_API.md §5).

``SessionHardware`` connects a session to the backend's single
``DeviceManager``:

- it turns ``hw.*`` requests into manager calls, and manager events into
  ``hw.device``, ``hw.status``, ``hw.telemetry`` and ``hw.fault`` messages for
  this session (``push``);
- it keeps the session's joint-to-channel mapping (``hw.map``);
- it decides whether the session may switch to hardware mode (it must
  control a connected device), and tells the connection when that stops
  being true (``on_control_lost``).

**Motion** (Phase 3, docs/SAFETY.md). ``hw.enable`` checks that the session
is in hardware mode, every moving joint is mapped to a device it controls, no
fault is latched on a mapped channel and every mapped channel reports its
position. It then builds ``HardwareJoints`` from the mapping, starting at the
measured pose, sends ``CONFIGURE_JOINT`` (the robot file's limits, rule 2) and
``ENABLE``, and hands the joints to the session (``RobotSession.use_hardware``)
with the speed cap at 25 % (rule 9). The session checks and sends every move.

- ``hw.disable`` sends ``DISABLE``. The joints stay the session's source, so
  ``state`` keeps showing the measured pose; motion needs ``hw.enable`` again.
- A fault on a mapped device while enabled (rule 4), or a ``STOP`` to one
  from any session: the session forgets "enabled" (``hw.motion {enabled:
  false}`` follows). The device decides what its channels do (the fault's
  action, or the STOP mode). Motion needs ``hw.enable`` again, after
  ``hw.clear_fault`` for a fault. Channels still enabled then (a ``STOP``
  holds them) get ``DISABLE`` just before ``CONFIGURE_JOINT``, which needs
  them disabled.
- Leaving hardware mode, a new robot, losing control and the device going
  away (``release``): ``STOP`` (``disable``) to every device the session
  controls, the hardware joints closed, simulated joints at the last measured
  pose. A new mapping while disabled also goes back to simulated joints;
  while enabled ``hw.map`` is refused.
- ``hw.set_zero`` only with the motors disabled (rule 8).

Telemetry frames go to the session's ``HardwareJoints`` (``on_telemetry``) on
the event loop's thread, as they arrive. The source is swapped under the
connection's ``lock``, the one that guards every ``RobotSession`` call.

``hw.stop`` is never refused, whoever controls the device (SAFETY.md rule
10); the connection calls ``stop`` as soon as the message arrives, ahead of
everything queued.

**What the device can do** (Phase 4, P4-T8). A request the device's
``CAPABILITIES`` rule out is refused with ``NOT_SUPPORTED`` before anything is
sent to it, with the reason in plain words and a hint:

- ``hw.set_zero`` when the device's ``features`` lack ``set_zero``;
- ``hw.map`` to a channel whose ``control`` lacks ``position`` (the backend
  moves joints by position), or whose ``telemetry`` lacks ``pos`` (it must
  know where the joint is). Motion and ``hw.jog`` need every joint mapped, so
  they can't reach such a channel;
- a hardware profile (``use_profile``) that names a ``motor`` or ``encoder``
  type a channel doesn't list, when the profile is given and at ``hw.map``.
  The robot file's ``hardware:`` defaults name no types, so they pass.

The telemetry rate is chosen by the ``DeviceManager`` (50 Hz), never above the
device's ``max_telemetry_hz``, until ``hw.telemetry_rate`` asks for another.

**Tuning** (Phase 5, ADRs 0011-0013). ``hw.gains`` sends ``SET_GAINS`` after
the ``CONFIRM_NEEDED`` check; the browser gets at most ``BROWSER_MAX_HZ``
``hw.telemetry`` a second per device while the manager's recorder gets every
frame. ``hw.record.start`` / ``hw.record.stop`` record the mapped joints
(one recording at a time, ``hw.recording``). ``hw.step`` is a ``hw.jog``
with every check of one (nothing is sent when refused), then it waits until
the joint has settled (``STEP_SETTLE_S`` inside the 2 % band) or
``STEP_MAX_S``, cuts the stretch from the ring buffer and measures it.
``analysis.filter`` and ``analysis.sysid`` run on a kept recording. The math
is ``analysis/`` (pure), the shaping ``session/tuning.py``; it runs in a
worker thread.
"""

from __future__ import annotations

import asyncio
import contextlib
import logging
import math
import time
from collections.abc import Awaitable, Callable, Mapping
from dataclasses import replace
from typing import Any

from pydantic import BaseModel

from robotic_simulator.analysis.hints import tuning_hints
from robotic_simulator.api import schemas as s
from robotic_simulator.hardware import mapping as hwmap
from robotic_simulator.hardware.devices.client import DeviceError, Nacked, RequestTimeout
from robotic_simulator.hardware.discovery import PortInfo, list_ports_async
from robotic_simulator.hardware.manager import (
    TELEMETRY_FIELDS,
    ConnectSpec,
    DeviceChanged,
    DeviceManager,
    FaultRaised,
    HardwareError,
    HwEvent,
    LinkChanged,
    ManagedDevice,
    RecordingStopped,
    Stopped,
    TelemetryFrame,
)
from robotic_simulator.hardware.profiles import store
from robotic_simulator.hardware.profiles.profile import ChannelConfig, HardwareProfile
from robotic_simulator.hardware.protocol.messages import ChannelCapabilities, Disable
from robotic_simulator.hardware.transports.serial import DEFAULT_BAUD
from robotic_simulator.joints import CommandFailure, HardwareConfigError, HardwareJoints
from robotic_simulator.joints.hardware import check_command
from robotic_simulator.model import RobotModel
from robotic_simulator.model.loader import did_you_mean
from robotic_simulator.session import tuning
from robotic_simulator.session.calibration import SessionCalibration
from robotic_simulator.session.patterns import SessionPatterns
from robotic_simulator.session.robot_session import RobotSession, SessionError
from robotic_simulator.telemetry import BROWSER_MAX_HZ
from robotic_simulator.telemetry.bandwidth import TelemetryAuto

log = logging.getLogger(__name__)

FAKE_CHANNELS = 2
"""Channels of a ``fake`` device when ``hw.connect`` doesn't say."""
TELEMETRY_WAIT_S = 0.5
"""How long ``hw.enable`` waits for a position from every mapped device."""
QUIET_NACKS = frozenset({"STOPPED"})
"""Refused setpoints not worth an ``error``: a STOP discarded them on purpose."""
GAIN_JUMP = 10.0
"""``hw.gains``: a value more than this many times its current one needs ``confirm``."""
PROPORTIONAL_GAINS = frozenset({"kp", "pos_gain"})
"""Gains whose change from 0 needs ``confirm`` (0 there means the loop is off)."""
STEP_MAX_S = 3.0
"""``hw.step`` records at most this long after the step (ADR-0013)."""
STEP_SETTLE_S = 0.3
"""``hw.step`` stops recording once the joint has stayed this long in the settling band."""
STEP_BAND = 0.02
"""The settling band, a fraction of the step (``analysis.step_metrics``' default)."""
STEP_PRE_S = 0.1
"""How much telemetry before the step a ``hw.step`` recording keeps."""
STEP_POLL_S = 0.02
SERVO = "rc_servo"
NO_MOTOR = "none"
"""Phase 7 motor types (ADR-0026): an RC servo; an encoder-only channel."""
SERVO_CONFIRM_TOL = 1e-4
"""``confirm_servos``: how close (rad or m) each park angle must be to the one shown."""


class SessionHardware:
    def __init__(
        self,
        manager: DeviceManager,
        session: RobotSession,
        push: Callable[[BaseModel], None],
        *,
        on_control_lost: Callable[[], None] | None = None,
        list_ports: Callable[[], Awaitable[list[PortInfo]]] = list_ports_async,
        lock: asyncio.Lock | None = None,
    ) -> None:
        self.manager = manager
        self.session = session
        self.id = session.id
        self.mapping: dict[str, s.JointMapping] = {}
        """Joint name -> mapping, for this session only."""
        self.lock = lock if lock is not None else asyncio.Lock()
        """Held while the session's joint source changes (and by every ``RobotSession`` call)."""
        self._push = push
        self._on_control_lost = on_control_lost
        self._list_ports = list_ports
        self._held: list[DeviceChanged] | None = None
        self._frames: dict[str, tuple[float, TelemetryFrame]] = {}
        """The latest telemetry frame of each device, with its arrival time."""
        self._enabling: HardwareJoints | None = None
        """Joints being configured by ``hw.enable``: they get telemetry too."""
        self.profile: HardwareProfile | None = None
        """The hardware profile in use (``use_profile``), its devices named by device id."""
        self._tasks: set[asyncio.Task[Any]] = set()
        self._outgoing: dict[str, _Throttle] = {}
        """Per device: the browser telemetry stream's cap (``BROWSER_MAX_HZ``)."""
        self._step: _StepWatch | None = None
        """The ``hw.step`` waiting for its joint to settle."""
        self._last_recording: str | None = None
        """The id of this session's last ``hw.record.start`` recording."""
        # Phase 7 (P7-T1): each part gets its requests, every hardware event, a new
        # robot and the socket closing, so its task never edits this file.
        self.calibration = SessionCalibration(self)
        """``hw.bench.confirm``, ``hw.calib.*`` and ``require_bench`` (P7-T25)."""
        self.lab = SessionPatterns(self)
        """``hw.pattern.*`` and ``analysis.encoders`` (P7-T23)."""
        self.telemetry_auto = TelemetryAuto(self)
        """``hw.telemetry_auto`` (P7-T23)."""
        self._parts = (self.calibration, self.lab, self.telemetry_auto)

    # -- lifecycle ------------------------------------------------------------
    def push(self, msg: BaseModel) -> None:
        """Send an unsolicited message to this session (the event loop's thread only)."""
        self._push(msg)

    def attach(self) -> None:
        """Start receiving hardware events (the WebSocket opened)."""
        self.manager.attach(self.id, self._on_event)

    async def close(self) -> None:
        """The WebSocket closed: the manager stops what this session controlled."""
        await self.manager.detach(self.id)  # STOP (disable), rule 5
        for throttle in self._outgoing.values():
            throttle.cancel()
        self._outgoing.clear()
        hardware = self.session.use_simulation()
        if hardware is not None:
            await hardware.aclose()
        for task in list(self._tasks):
            task.cancel()
        for part in self._parts:
            await part.close()

    def devices(self) -> list[s.HwDevice]:
        """Every connected device, as this session sees it (sent after ``session.hello``)."""
        return [self._device_message(dev.snapshot()) for dev in self.manager.devices.values()]

    def robot_loaded(self) -> list[BaseModel]:
        """A new robot: the old mapping no longer applies (nor a profile for another robot)."""
        model = self.session.model
        if self.profile is not None and (model is None or model.name != self.profile.robot):
            self.profile = None
        for part in self._parts:
            part.on_robot_loaded()
        if not self.mapping:
            return []
        self.mapping.clear()
        return [self._mapping_message()]

    def use_profile(
        self, profile: HardwareProfile | None, devices: Mapping[str, str] | None = None
    ) -> None:
        """Use a hardware profile's channel settings (``motor``, ``encoder``, ``pid``)
        from the next ``hw.enable`` on; ``None`` stops using one.

        ``devices`` maps the profile's device names to device ids (``dev1``); a
        name it leaves out is taken as an id. Every channel of a connected
        device is checked against its ``CAPABILITIES`` first: a ``motor`` or
        ``encoder`` type it doesn't list refuses the whole profile with
        ``NOT_SUPPORTED`` (``details``: every problem). A device that connects
        later is checked at ``hw.map``.
        """
        if profile is None:
            self.profile = None
            return
        ids = dict(devices or {})
        renamed = replace(
            profile,
            devices=tuple(replace(d, name=ids.get(d.name, d.name)) for d in profile.devices),
            mapping=tuple(replace(c, device=ids.get(c.device, c.device)) for c in profile.mapping),
        )
        problems = [
            problem
            for d in renamed.devices
            if (dev := self.manager.devices.get(d.name)) is not None
            for cfg in d.channels
            for problem in _unsupported_settings(cfg, dev, d.name)
        ]
        if problems:
            raise _profile_refused(problems)
        self.profile = renamed

    # -- Phase 7 joints (P7-T20, ADR-0026) ------------------------------------
    def channel_config(self, device: str, channel: int) -> ChannelConfig | None:
        """The profile's settings for a channel (device names are device ids)."""
        if self.profile is None or (d := self.profile.device(device)) is None:
            return None
        return d.channel(channel)

    def motor_kind(self, device: str, channel: int) -> str | None:
        """The channel's motor type: the profile's, else the one type the device
        lists for it when that is ``rc_servo`` or ``none`` (a servo or encoder-only
        channel); ``None`` when neither says."""
        cfg = self.channel_config(device, channel)
        kind = cfg.motor.get("type") if cfg is not None else None
        if isinstance(kind, str):
            return kind
        dev = self.manager.devices.get(device)
        caps = _channel_capabilities(dev, channel) if dev is not None else None
        if caps is not None and len(caps.motor) == 1 and caps.motor[0] in (SERVO, NO_MOTOR):
            return caps.motor[0]
        return None

    def servo_parks(self, mapping: hwmap.RobotMapping) -> dict[str, float]:
        """Each RC servo joint and the joint position it jumps to at Enable motors:
        the profile's ``servo.park``, else the device's own default (actuator 0)."""
        parks: dict[str, float] = {}
        for c in mapping.channels:
            if self.motor_kind(c.device, c.channel) != SERVO:
                continue
            cfg = self.channel_config(c.device, c.channel)
            park = cfg.servo.park if cfg is not None and cfg.servo is not None else None
            parks[c.joint] = park if park is not None else c.mapping.to_joint(0.0)
        return parks

    def measured_only(self, mapping: hwmap.RobotMapping) -> list[str]:
        """The encoder-only joints (motor type ``none``): measured, never moved."""
        return [
            c.joint for c in mapping.channels if self.motor_kind(c.device, c.channel) == NO_MOTOR
        ]

    def _confirm_servos(
        self, model: RobotModel, parks: dict[str, float], confirmed: Mapping[str, float] | None
    ) -> None:
        """SAFETY.md rule 12: every enable names each servo and its park angle, and
        the user confirms exactly that list (``confirm_servos``)."""
        if not parks:
            return
        given = dict(confirmed or {})
        if set(given) == set(parks) and all(
            abs(given[j] - park) <= SERVO_CONFIRM_TOL for j, park in parks.items()
        ):
            return
        shown = [f"{j} ({_quantity(model, j, park)})" for j, park in parks.items()]
        if len(parks) == 1:
            ((joint, park),) = parks.items()
            message = (
                f"the servo joint {joint} will jump to its park angle "
                f"({_quantity(model, joint, park)}) when the motors are enabled"
            )
        else:
            message = (
                f"the servo joints {_listed(shown)} will jump to their park angles "
                "when the motors are enabled"
            )
        raise SessionError(
            "CONFIRM_NEEDED",
            message,
            hint="Check that nothing is in the way, then confirm",
            details={"servos": {j: round(park, 7) for j, park in parks.items()}},
        )

    def _profile_problems(self, device: str, channel: int) -> list[str]:
        """What the profile in use asks of this channel that the device doesn't list."""
        cfg = None
        if self.profile is not None and (d := self.profile.device(device)) is not None:
            cfg = d.channel(channel)
        dev = self.manager.devices.get(device)
        if cfg is None or dev is None:
            return []
        return _unsupported_settings(cfg, dev, device)

    # -- hardware mode --------------------------------------------------------
    def controls_a_device(self) -> bool:
        return any(dev.controller == self.id for dev in self.manager.devices.values())

    def check_hardware_mode(self) -> None:
        """Raise ``SessionError`` unless this session may use hardware mode."""
        devices = self.manager.devices
        if not devices:
            raise SessionError(
                "HW_NOT_CONNECTED",
                "hardware mode needs a connected device",
                hint="Connect one first (hw.connect), or a simulated device for a try",
            )
        if self.controls_a_device():
            return
        # A device nobody controls is free: asking for hardware mode takes it.
        for dev_id, dev in devices.items():
            if dev.controller is None:
                self.manager.control(self.id, dev_id)
                return
        raise SessionError(
            "HW_BUSY",
            "every connected device is controlled from another window or tab",
            hint="You can watch the devices and press STOP here",
        )

    async def release(self, *, stop: bool = True) -> None:
        """Stop driving the hardware: ``STOP`` (``disable``) every device this session
        controls (``stop``), close the hardware joints, and go back to simulated
        joints at the last measured pose. ``hw.motion`` follows if motion was enabled."""
        if stop:
            await self._stop_controlled()
        async with self.lock:
            was_enabled = self.session.enabled
            hardware = self.session.use_simulation()
        if hardware is not None:
            await hardware.aclose()
        if was_enabled:
            self._push(self._motion_message())

    async def _stop_controlled(self) -> None:
        mine = [d for d, dev in self.manager.devices.items() if dev.controller == self.id]
        results = await asyncio.gather(
            *(self.manager.stop(self.id, d, mode="disable") for d in mine),
            return_exceptions=True,
        )
        for device, result in zip(mine, results, strict=True):
            if isinstance(result, BaseException):
                log.warning("STOP (disable) to %s failed: %s", device, result)

    # -- requests -------------------------------------------------------------
    async def handle(self, msg: BaseModel) -> list[BaseModel]:
        """One ``hw.*`` request (other than ``hw.stop`` and ``hw.jog``); returns the replies."""
        re = getattr(msg, "id", None)
        try:
            return await self._dispatch(msg, re)
        except HardwareError as exc:
            return [s.ErrorMessage(re=re, code=exc.code, message=exc.message)]
        except SessionError as err:
            return [err.to_message(re)]

    async def stop(self, msg: s.HwStop) -> list[BaseModel]:
        """``hw.stop``: from any session, never queued (SAFETY.md rule 10)."""
        try:
            stopped = await self.manager.stop(self.id, msg.device)
        except HardwareError as exc:
            return [s.ErrorMessage(re=msg.id, code=exc.code, message=exc.message)]
        return [s.HwStopped(re=msg.id, devices=stopped)]

    async def _dispatch(self, msg: BaseModel, re: str | None) -> list[BaseModel]:
        match msg:
            case s.HwPortsList():
                ports = await self._list_ports()
                return [s.HwPorts(re=re, ports=[s.PortEntry(**p.to_json()) for p in ports])]
            case s.HwConnect():
                spec = ConnectSpec(
                    transport=msg.transport,
                    port=msg.port,
                    baud=msg.baud or DEFAULT_BAUD,
                    host=msg.host,
                    channels=msg.channels or FAKE_CHANNELS,
                )
                return await self._device_call(re, self._connect(spec))
            case s.HwDisconnect(device=device):
                return await self._device_call(
                    re, self._then(self.manager.disconnect(self.id, device), device)
                )
            case s.HwClearFault(device=device, channel=channel):
                return await self._device_call(
                    re, self._then(self.manager.clear_fault(self.id, device, channel), device)
                )
            case s.HwMap():
                if self.session.enabled:
                    raise SessionError(
                        "HW_NOT_READY",
                        "the mapping can't change while the motors are enabled",
                        hint="Disable the motors first (hw.disable), then map and enable again",
                    )
                self._map(msg)
                if self.session.hardware is not None:
                    await self.release(stop=False)  # the joints used the old mapping
                return [self._mapping_message(re)]
            case s.HwEnable():
                return await self._enable(re, msg.confirm_servos)
            case s.HwDisable():
                return await self._disable(re)
            case s.HwSpeed(fraction=fraction):
                async with self.lock:
                    if not self.session.enabled:
                        raise SessionError(
                            "HW_NOT_READY",
                            "the speed can only be set while the motors are enabled",
                            hint="Every hw.enable starts at 25 %",
                        )
                    self.session.speed = fraction
                return [self._motion_message(re)]
            case s.HwSetZero():
                return await self._set_zero(msg, re)
            case s.HwTelemetryRate():
                return await self._telemetry_rate(msg, re)
            case s.HwGains():
                return await self._gains(msg, re)
            case s.HwRecordStart():
                return self._record_start(msg, re)
            case s.HwRecordStop():
                return self._record_stop(re)
            case s.HwStep():
                return await self._step_test(msg, re)
            case s.AnalysisFilter():
                return await self._filter(msg, re)
            case s.AnalysisSysid():
                return await self._sysid(msg, re)
            # Phase 7 (P7-T1): routed to the parts that bring them
            case (
                s.HwBenchConfirm()
                | s.HwCalibWiring()
                | s.HwCalibDirection()
                | s.HwCalibGear()
                | s.HwCalibProtractor()
                | s.HwCalibZero()
                | s.HwCalibMarkEnd()
                | s.HwCalibAutotune()
                | s.HwCalibSave()
            ):
                return await self.calibration.handle(msg, re)
            case s.HwPatternStart() | s.HwPatternStop() | s.AnalysisEncoders():
                return await self.lab.handle(msg, re)
            case s.HwTelemetryAuto():
                return await self.telemetry_auto.handle(msg, re)
            case s.HwGainsRead():
                return await self._gains_read(msg, re)
            case s.HwGainsSave():
                return self._gains_save(msg, re)
        raise SessionError("BAD_MESSAGE", f"unhandled message type {type(msg).__name__}")

    async def _connect(self, spec: ConnectSpec) -> str:
        return (await self.manager.connect(self.id, spec)).id

    @staticmethod
    async def _then(call: Awaitable[None], device: str) -> str:
        await call
        return device

    async def _device_call(self, re: str | None, call: Awaitable[str]) -> list[BaseModel]:
        """Run a manager call that changes one device; reply with its new ``hw.device``.

        The manager also announces the change to every session. For this
        session the announcement becomes the reply (with ``re``), so the
        requester doesn't get the same ``hw.device`` twice. Changes to other
        devices in the meantime are passed on when the call returns (a
        handshake that times out delays them by up to its timeout).
        """
        self._held = held = []
        target: str | None = None
        try:
            target = await call
        finally:
            self._held = None
            for event in held:
                if event.device != target:
                    self._handle_event(event)  # the parts saw it already
        mine = [e for e in held if e.device == target]
        if mine:
            return [self._device_message(mine[-1], re), *self._after_device_change(mine[-1])]
        dev = self.manager.devices.get(target)
        return [] if dev is None else [self._device_message(dev.snapshot(), re)]

    def _map(self, msg: s.HwMap) -> None:
        model = self.session.model
        if model is None:
            raise SessionError(
                "NO_ROBOT", "no robot loaded", hint="Send session.load_robot {name} first"
            )
        joints = list(model.joint_order)
        if msg.joint not in joints:
            raise SessionError(
                "BAD_MESSAGE",
                f"'{model.name}' has no moving joint '{msg.joint}'"
                f"{did_you_mean(msg.joint, joints)}",
                details=joints,
            )
        if msg.device is None and msg.channel is None:
            self.mapping.pop(msg.joint, None)
            return
        if msg.device is None or msg.channel is None:
            raise SessionError(
                "BAD_MESSAGE",
                "hw.map needs both device and channel (or neither, to unmap the joint)",
            )
        dev = self.manager.device(msg.device)  # HW_NOT_CONNECTED
        channels = dev.info.hello.channels if dev.info is not None else 0
        if msg.channel >= channels:
            raise SessionError(
                "BAD_MESSAGE",
                f"device '{msg.device}' has {channels} channel(s): 0 to {channels - 1}",
            )
        if msg.gear_ratio == 0:
            raise SessionError("BAD_MESSAGE", "gear_ratio can't be 0")
        self._check_channel(dev, msg.device, msg.channel)
        for other in self.mapping.values():
            if other.joint != msg.joint and (other.device, other.channel) == (
                msg.device,
                msg.channel,
            ):
                raise SessionError(
                    "BAD_MESSAGE",
                    f"channel {msg.channel} of '{msg.device}' is already mapped to '{other.joint}'",
                    hint="Unmap that joint first, or choose another channel",
                )
        self.mapping[msg.joint] = s.JointMapping(
            joint=msg.joint,
            device=msg.device,
            channel=msg.channel,
            gear_ratio=msg.gear_ratio,
            direction=msg.direction,
            zero_offset=msg.zero_offset,
        )

    def _check_channel(self, dev: ManagedDevice, device: str, channel: int) -> None:
        """``NOT_SUPPORTED`` unless the channel can drive a joint: position control,
        ``pos`` telemetry, and the profile's motor and encoder types."""
        caps = _channel_capabilities(dev, channel)
        if caps is None:
            return
        where = f"channel {channel} of '{device}'"
        encoder_only = self.motor_kind(device, channel) == NO_MOTOR
        if "position" not in caps.control and not encoder_only:
            raise SessionError(
                "NOT_SUPPORTED",
                f"{where} can't be told a position to go to "
                f"(its control modes: {_listed(caps.control)})",
                hint="Joints are moved by position: map this joint to a channel that lists "
                "position control",
                details=list(caps.control),
            )
        if "pos" not in caps.telemetry:
            raise SessionError(
                "NOT_SUPPORTED",
                f"{where} doesn't report its position (its telemetry: {_listed(caps.telemetry)})",
                hint="The backend must see where each joint is: map this joint to a channel "
                "that reports pos",
                details=list(caps.telemetry),
            )
        problems = self._profile_problems(device, channel)
        if problems:
            raise _profile_refused(problems)

    def robot_mapping(self, model: RobotModel) -> hwmap.RobotMapping:
        """This session's ``hw.map`` entries as a ``RobotMapping`` (device names are
        the manager's device ids)."""
        return hwmap.RobotMapping(
            model.joint_order,
            tuple(
                hwmap.ChannelMapping(
                    joint=m.joint,
                    device=m.device,
                    channel=m.channel,
                    mapping=hwmap.JointMapping(m.gear_ratio, m.direction, m.zero_offset),
                )
                for m in self.mapping.values()
                if m.joint in model.joint_order
            ),
        )

    # -- motion ---------------------------------------------------------------
    async def _enable(
        self, re: str | None, confirm_servos: Mapping[str, float] | None = None
    ) -> list[BaseModel]:
        session = self.session
        if session.mode != "hardware":
            raise SessionError(
                "HW_NOT_READY",
                "the motors can only be enabled in hardware mode",
                hint="Switch to hardware mode first (session.set_mode)",
            )
        model = session.model
        if model is None:
            raise SessionError(
                "NO_ROBOT", "no robot loaded", hint="Send session.load_robot {name} first"
            )
        if session.enabled:
            return [self._motion_message(re)]
        mapping = self.robot_mapping(model)
        if mapping.unmapped:
            raise SessionError(
                "HW_NOT_READY",
                f"every moving joint must be mapped to a channel before enabling; "
                f"unmapped: {', '.join(mapping.unmapped)}",
                hint="Map them in the connect wizard (hw.map)",
                details=list(mapping.unmapped),
            )
        devices = self._controlled(mapping)
        self._check_faults(mapping, devices)
        # A profile given after the mapping, for a device connected after it
        problems = [
            p for c in mapping.channels for p in self._profile_problems(c.device, c.channel)
        ]
        if problems:
            raise _profile_refused(problems)
        parks = self.servo_parks(mapping)
        measured_only = self.measured_only(mapping)
        for joint, park in parks.items():
            lim = model.joint(joint).limits
            if (lim.lower is not None and park < lim.lower) or (
                lim.upper is not None and park > lim.upper
            ):
                raise SessionError(
                    "HW_NOT_READY",
                    f"the servo joint {joint} would jump to {_quantity(model, joint, park)}, "
                    "outside its limits",
                    hint="Set the servo's park angle in the profile inside the joint limits",
                )
        self._confirm_servos(model, parks, confirm_servos)  # rule 12
        await self._check_homed(mapping, devices, exempt=set(parks))  # servos count as homed
        q0 = await self._measured(model, mapping, parks)

        try:
            hardware = HardwareJoints(
                model,
                mapping,
                devices,
                profile=self.profile,
                q0=q0,
                clock=session.clock,
                measured_only=measured_only,
            )
        except HardwareConfigError as exc:
            raise SessionError(
                "HW_NOT_READY", "; ".join(exc.problems), details=list(exc.problems)
            ) from None
        hardware.on_error = self._on_motion_error
        for device in mapping.devices:
            if device in self._frames:
                hardware.on_telemetry(self._frames[device][1])
        self._enabling = hardware
        previous: HardwareJoints | None = None
        try:
            await self._disable_enabled_channels(mapping, devices)
            await hardware.configure()  # CONFIGURE_JOINT: limits, motor, encoder (rule 2)
            await self._profile_gains(mapping, devices)  # ADR-0027
            await hardware.enable()
            async with self.lock:
                # Things may have changed while the device answered.
                self._controlled(mapping)
                self._check_faults(mapping, devices)
                if session.mode != "hardware" or session.model is not model:
                    raise SessionError(
                        "HW_NOT_READY", "hardware mode ended while the motors were enabled"
                    )
                previous = session.hardware
                session.use_hardware(hardware)
        except HardwareConfigError as exc:
            await self._abandon(hardware)
            raise SessionError(
                "HW_NOT_READY",
                "the robot can't drive hardware as it is: " + "; ".join(exc.problems),
                hint="Add the missing limits to the robot file",
                details=list(exc.problems),
            ) from None
        except DeviceError as exc:
            await self._abandon(hardware)
            raise _device_error(exc) from exc
        except (SessionError, HardwareError):
            await self._abandon(hardware)
            raise
        finally:
            self._enabling = None
        if previous is not None:
            await previous.aclose()
        log.info("session %s enabled %s", self.id, list(mapping.devices))
        return [self._motion_message(re)]

    @staticmethod
    async def _disable_enabled_channels(
        mapping: hwmap.RobotMapping, devices: dict[str, ManagedDevice]
    ) -> None:
        """``DISABLE`` the mapped channels the devices report enabled (left holding by
        a ``STOP``, or by a fault on another channel): ``CONFIGURE_JOINT`` needs them off."""
        for name, dev in devices.items():
            status = await dev.client.status()
            for c in mapping.channels:
                if (
                    c.device == name
                    and c.channel < len(status.channels)
                    and status.channels[c.channel].enabled
                ):
                    await dev.client.request(Disable, ch=c.channel)

    async def _abandon(self, hardware: HardwareJoints) -> None:
        """A failed enable: leave every mapped channel disabled, close the joints."""
        with contextlib.suppress(DeviceError):
            await hardware.disable()
        await hardware.aclose()

    def _controlled(self, mapping: hwmap.RobotMapping) -> dict[str, ManagedDevice]:
        """Every mapped device, if this session controls them all."""
        devices: dict[str, ManagedDevice] = {}
        for name in mapping.devices:
            dev = self.manager.device(name)  # HW_NOT_CONNECTED
            if dev.controller != self.id:
                if dev.controller is not None:
                    raise HardwareError(
                        "HW_BUSY",
                        f"device '{name}' is controlled from another window or tab. "
                        "You can watch it and press STOP here.",
                    )
                raise SessionError(
                    "HW_NOT_READY",
                    f"this tab doesn't control device '{name}'",
                    hint="Switch to hardware mode again to take control of it",
                )
            devices[name] = dev
        return devices

    @staticmethod
    def _check_faults(mapping: hwmap.RobotMapping, devices: dict[str, ManagedDevice]) -> None:
        """Rule 4: no enable while a fault is latched on a mapped channel or device-wide."""
        latched = [
            f"{name}{'' if ch is None else f' channel {ch}'}: {code}"
            for name, dev in devices.items()
            for ch, code in sorted(
                dev.faults.items(), key=lambda kv: -1 if kv[0] is None else kv[0]
            )
            if ch is None or mapping.for_channel(name, ch) is not None
        ]
        if latched:
            raise SessionError(
                "HW_FAULT",
                f"a fault is latched ({', '.join(latched)}): clear it before enabling",
                hint="Find the cause, clear it (hw.clear_fault), then enable again",
                details=latched,
            )

    async def _profile_gains(
        self, mapping: hwmap.RobotMapping, devices: dict[str, ManagedDevice]
    ) -> None:
        """The profile's ``gains`` (ADR-0027), with ``SET_GAINS``, at every Enable
        motors: the names the channel lists, on a device with ``pid_tuning``."""
        for c in mapping.channels:
            cfg = self.channel_config(c.device, c.channel)
            dev = devices[c.device]
            caps = _channel_capabilities(dev, c.channel)
            features = dev.info.capabilities.features if dev.info is not None else []
            if cfg is None or not cfg.gains or caps is None or "pid_tuning" not in features:
                continue
            gains = {k: v for k, v in cfg.gains.items() if k in (caps.gains or [])}
            if gains:
                await self.manager.set_gains(self.id, c.device, c.channel, gains)

    @staticmethod
    async def _check_homed(
        mapping: hwmap.RobotMapping,
        devices: dict[str, ManagedDevice],
        exempt: set[str] | frozenset[str] = frozenset(),
    ) -> None:
        """Rule 8: no enable while a mapped joint isn't homed. Only devices that can
        home (``set_zero`` in ``features``) are asked; a device without it reports a
        position it vouches for (an absolute encoder, or ``zero_offset`` in the
        mapping). A device restart clears ``homed``, so this asks the device now."""
        not_homed: list[str] = []
        for name, dev in devices.items():
            if dev.info is None or "set_zero" not in dev.info.capabilities.features:
                continue
            status = await dev.client.status()
            for c in mapping.channels:
                if c.device != name or c.joint in exempt:
                    continue
                if c.channel >= len(status.channels) or not status.channels[c.channel].homed:
                    not_homed.append(c.joint)
        if not_homed:
            verb = "isn't" if len(not_homed) == 1 else "aren't"
            raise SessionError(
                "HW_NOT_HOMED",
                f"{_listed(not_homed)} {verb} homed: "
                "the motors can't be enabled until every joint is",
                hint="Move each joint to its zero with the motors off, then press "
                "Set zero here (hw.set_zero)",
                details=not_homed,
            )

    async def _measured(
        self,
        model: RobotModel,
        mapping: hwmap.RobotMapping,
        parks: Mapping[str, float] | None = None,
    ) -> list[float]:
        """The measured pose from the latest telemetry; the joints start there, so the
        first move is relative to where the robot really is. An RC servo starts at
        its park angle: it jumps there when enabled."""
        deadline = time.monotonic() + TELEMETRY_WAIT_S
        while True:
            positions: dict[tuple[str, int], float] = {}
            for c in mapping.channels:
                entry = self._frames.get(c.device)
                rows = entry[1].channels if entry is not None else ()
                if c.channel < len(rows) and "pos" in rows[c.channel]:
                    positions[c.key] = float(rows[c.channel]["pos"])
            missing = [c.joint for c in mapping.channels if c.key not in positions]
            if not missing:
                break
            if time.monotonic() > deadline:
                raise SessionError(
                    "HW_NOT_READY",
                    f"no position telemetry for {', '.join(missing)}: "
                    "the motors can't be enabled without knowing where they are",
                    hint="Check the link (hw.status) and that the device sends pos telemetry",
                    details=missing,
                )
            await asyncio.sleep(0.01)
        q0 = list(mapping.positions_to_joints(positions))
        for joint, park in (parks or {}).items():
            q0[list(model.joint_order).index(joint)] = park
        try:
            check_command(model, q0)
        except ValueError as exc:
            raise SessionError(
                "HW_NOT_READY",
                "the robot reads a position outside its joint limits: " + str(exc),
                hint="Check the mapping and the zero (hw.set_zero), or move it into range "
                "by hand with the motors off",
            ) from None
        return q0

    async def _disable(self, re: str | None) -> list[BaseModel]:
        """``hw.disable``: ``DISABLE`` every mapped channel; the measured pose stays shown."""
        async with self.lock:
            self.session.enabled = False
            hardware = self.session.hardware
        if hardware is not None:
            await hardware.aclose()  # no retries of earlier setpoints; reading goes on
            try:
                await hardware.disable()
            except DeviceError as exc:
                log.warning("DISABLE failed (%s): STOP (disable) instead", exc)
                await self._stop_controlled()
        return [self._motion_message(re)]

    async def _set_zero(self, msg: s.HwSetZero, re: str | None) -> list[BaseModel]:
        """``hw.set_zero``: the joint's channel reads ``value`` from now on (rule 8)."""
        model = self.session.model
        if model is None:
            raise SessionError(
                "NO_ROBOT", "no robot loaded", hint="Send session.load_robot {name} first"
            )
        joints = list(model.joint_order)
        if msg.joint not in joints:
            raise SessionError(
                "BAD_MESSAGE",
                f"'{model.name}' has no moving joint '{msg.joint}'"
                f"{did_you_mean(msg.joint, joints)}",
                details=joints,
            )
        entry = self.mapping.get(msg.joint)
        if entry is None:
            raise SessionError(
                "HW_NOT_READY",
                f"'{msg.joint}' isn't mapped to a channel",
                hint="Map it first (hw.map)",
            )
        dev = self.manager.device(entry.device)  # HW_NOT_CONNECTED
        features = dev.info.capabilities.features if dev.info is not None else []
        if "set_zero" not in features:
            raise SessionError(
                "NOT_SUPPORTED",
                f"device '{entry.device}' can't set a zero: set_zero isn't in its features "
                f"({_listed(features)})",
                hint="Give the joint's zero in the mapping instead (hw.map zero_offset)",
                details=list(features),
            )
        if self.session.enabled:
            raise SessionError(
                "HW_NOT_READY",
                "a zero can only be set with the motors disabled",
                hint="Disable the motors first (hw.disable)",
            )
        lim = model.joint(msg.joint).limits
        if (lim.lower is not None and msg.value < lim.lower) or (
            lim.upper is not None and msg.value > lim.upper
        ):
            raise SessionError(
                "OUT_OF_LIMITS",
                f"{msg.value:.6g} is outside the limits of '{msg.joint}'",
                details=[f"{msg.joint}: [{lim.lower}, {lim.upper}]"],
            )
        joint_mapping = hwmap.JointMapping(entry.gear_ratio, entry.direction, entry.zero_offset)
        actuator = joint_mapping.to_actuator(msg.value)
        await self.manager.set_zero(self.id, entry.device, entry.channel, actuator)
        # Frames received before the ACK show the old reading: wait for new ones.
        self._frames.pop(entry.device, None)
        return [
            s.HwZeroed(
                re=re,
                joint=msg.joint,
                device=entry.device,
                channel=entry.channel,
                value=msg.value,
                actuator=actuator,
            )
        ]

    # -- tuning (Phase 5, ADR-0011) --------------------------------------------
    async def _telemetry_rate(self, msg: s.HwTelemetryRate, re: str | None) -> list[BaseModel]:
        """``hw.telemetry_rate``: the rate the device sends at. The browser still gets
        at most ``BROWSER_MAX_HZ``; the joints and the recorder get every frame."""
        dev = self.manager.device(msg.device)
        if dev.info is not None and msg.hz > dev.info.capabilities.max_telemetry_hz:
            top = dev.info.capabilities.max_telemetry_hz
            raise SessionError(
                "NOT_SUPPORTED",
                f"'{msg.device}' sends telemetry at {top} Hz at most, not {msg.hz} Hz",
                hint=f"Choose {top} Hz or less",
            )
        if not dev.telemetry:
            raise SessionError(
                "NOT_SUPPORTED",
                f"'{msg.device}' sends no telemetry the app can use",
                hint="Every channel must list the same telemetry fields (see hw.device)",
            )
        return await self._device_call(
            re,
            self._then(self.manager.set_telemetry_rate(self.id, msg.device, msg.hz), msg.device),
        )

    async def _gains(self, msg: s.HwGains, re: str | None) -> list[BaseModel]:
        """``hw.gains``: ``SET_GAINS`` to the joint's channel, after the checks of
        WEBSOCKET_API.md (mapped, supported, controller, ``CONFIRM_NEEDED``)."""
        joint = self.mapping.get(msg.joint)
        if joint is None:
            raise SessionError(
                "HW_NOT_READY",
                f"joint '{msg.joint}' isn't mapped to a device channel",
                hint="Map it first (hw.map)",
            )
        device, channel = joint.device, joint.channel
        dev = self.manager.device(device)
        features = dev.info.capabilities.features if dev.info is not None else []
        caps = _channel_capabilities(dev, channel)
        where = f"channel {channel} of '{device}'"
        if "pid_tuning" not in features or caps is None or not caps.gains:
            raise SessionError(
                "NOT_SUPPORTED",
                f"{where} doesn't take new gains (no pid_tuning)",
                hint="Its controller is set on the device itself",
            )
        unknown = [name for name in msg.gains if name not in caps.gains]
        if unknown:
            raise SessionError(
                "NOT_SUPPORTED",
                f"{where} has no gain {_listed(unknown)} (its gains: {_listed(caps.gains)})",
                hint="Use the names the device lists",
                details=unknown,
            )
        self.manager.control(self.id, device)  # HW_BUSY from a watching tab
        if not msg.confirm:
            held = _risky_gains(dev.client.gains.get(channel, {}), msg.gains)
            if held:
                raise _confirm_needed(held)
        known = await self.manager.set_gains(self.id, device, channel, msg.gains)
        finite = {k: v for k, v in known.items() if v != float("inf")}
        return [
            s.HwGainsApplied(re=re, joint=msg.joint, device=device, channel=channel, gains=finite)
        ]

    async def _gains_read(self, msg: s.HwGainsRead, re: str | None) -> list[BaseModel]:
        """``hw.gains.read``: ``GET_GAINS`` (ADR-0027), the gains the channel runs with."""
        joint = self.mapped(msg.joint)
        dev = self.manager.device(joint.device)
        features = dev.info.capabilities.features if dev.info is not None else []
        if "get_gains" not in features:
            raise SessionError(
                "NOT_SUPPORTED",
                f"device '{joint.device}' can't read its gains back (no get_gains in "
                f"its features: {_listed(features)})",
                hint="The gains the backend sent are shown instead",
            )
        try:
            gains = await dev.client.get_gains(joint.channel)
        except DeviceError as exc:
            raise _device_error(exc) from exc
        return [
            s.HwGainsApplied(
                re=re,
                joint=msg.joint,
                device=joint.device,
                channel=joint.channel,
                gains={k: v for k, v in gains.items() if math.isfinite(v)},
                source="device",
            )
        ]

    def _gains_save(self, msg: s.HwGainsSave, re: str | None) -> list[BaseModel]:
        """``hw.gains.save``: the channel's applied gains into the profile (ADR-0027;
        never the board's flash)."""
        joint = self.mapped(msg.joint)
        dev = self.manager.device(joint.device)
        gains = {
            k: v for k, v in dev.client.gains.get(joint.channel, {}).items() if math.isfinite(v)
        }
        if not gains:
            raise SessionError(
                "HW_NOT_READY",
                f"the gains of '{msg.joint}' aren't known, so there is nothing to save",
                hint="Set them (hw.gains) or read them from the device (hw.gains.read) first",
            )
        return [self.save_to_profile(msg.profile, {msg.joint: store.JointUpdate(gains=gains)}, re)]

    def mapped(self, joint: str) -> s.JointMapping:
        """This session's mapping of ``joint``; ``HW_NOT_READY`` when it has none."""
        entry = self.mapping.get(joint)
        if entry is None:
            raise SessionError(
                "HW_NOT_READY",
                f"joint '{joint}' isn't mapped to a device channel",
                hint="Map it first (hw.map)",
            )
        return entry

    def save_to_profile(
        self, name: str | None, updates: Mapping[str, store.JointUpdate], re: str | None
    ) -> s.HwProfileSaved:
        """Write ``updates`` into profile ``name`` (default: the one in use), then use it
        from the next Enable motors on (ADR-0027)."""
        model = self.session.model
        if model is None:
            raise SessionError(
                "NO_ROBOT", "no robot loaded", hint="Send session.load_robot {name} first"
            )
        if name is None:
            if self.profile is None:
                raise SessionError(
                    "BAD_MESSAGE",
                    "no hardware profile is in use, so say which one to write (profile)",
                    hint="Give a profile name: it is saved in your user folder",
                )
            name = self.profile.name
        try:
            doc = store.read_document(name)
            if doc is None:
                doc = store.new_document(model.name, self._new_channels(model))
            saved: list[str] = []
            for joint, update in updates.items():
                words = store.apply(doc, joint, update)
                if words:
                    saved.append(f"{joint}: {', '.join(words)}")
            profile = store.save(name, doc, model)
        except store.ProfileWriteError as exc:
            raise SessionError("BAD_MESSAGE", str(exc)) from None
        ids = {
            c.device: self.mapping[c.joint].device
            for c in profile.mapping
            if c.joint in self.mapping
        }
        try:
            self.use_profile(profile, ids)
        except SessionError as exc:
            log.warning("profile %s saved but not used: %s", name, exc.message)
        return s.HwProfileSaved(re=re, profile=name, joints=list(updates), saved=saved)

    def _new_channels(self, model: RobotModel) -> list[store.NewChannel]:
        """The session's mapping as the channels of a new profile."""
        out: list[store.NewChannel] = []
        for joint in model.joint_order:
            m = self.mapping.get(joint)
            if m is None:
                continue
            dev = self.manager.device(m.device)
            kind = dev.transport.get("kind")
            if kind == "serial":
                transport: dict[str, Any] = {
                    "type": "serial",
                    "port": dev.transport.get("port"),
                    "baud": dev.transport.get("baud", DEFAULT_BAUD),
                }
            elif kind in ("fake", "loopback"):
                transport = {"type": "fake"}
            else:
                raise store.ProfileWriteError(
                    f"device '{m.device}' is a network device: start its profile in the "
                    "hardware setup, then save to it"
                )
            caps = _channel_capabilities(dev, m.channel)
            if caps is None or not caps.motor or not caps.encoder:
                raise store.ProfileWriteError(
                    f"device '{m.device}' didn't say what channel {m.channel} has: start "
                    "the profile in the hardware setup"
                )
            out.append(
                store.NewChannel(
                    joint=joint,
                    device=m.device,
                    transport=transport,
                    channel=m.channel,
                    motor=self.motor_kind(m.device, m.channel) or caps.motor[0],
                    encoder=caps.encoder[0],
                    gear_ratio=m.gear_ratio,
                    direction=m.direction,
                    zero_offset=m.zero_offset,
                )
            )
        return out

    # -- recordings and analysis (Phase 5, ADR-0012, ADR-0013) ------------------
    def _not_watching(self, device: str | None) -> None:
        """``HW_BUSY`` for a tab that watches: ``device`` (or, without one, every
        device) is controlled from another session."""
        devices = self.manager.devices
        if device is not None:
            dev = devices.get(device)
            others = dev is not None and dev.controller not in (None, self.id)
        else:
            others = not self.controls_a_device() and any(
                dev.controller not in (None, self.id) for dev in devices.values()
            )
        if others:
            raise SessionError(
                "HW_BUSY",
                "the device is controlled from another window or tab",
                hint="You can watch it and press STOP here",
            )

    def _recorded_channels(self) -> tuple[RobotModel, tuple[hwmap.ChannelMapping, ...]]:
        model = self.session.model
        if model is None:
            raise SessionError(
                "NO_ROBOT", "no robot loaded", hint="Send session.load_robot {name} first"
            )
        channels = self.robot_mapping(model).channels
        if not channels:
            raise SessionError(
                "HW_NOT_READY",
                "nothing to record: no joint is mapped to a device channel",
                hint="Map the joints first (hw.map)",
            )
        return model, tuple(channels)

    def _gains_of(self, channels: tuple[hwmap.ChannelMapping, ...]) -> dict[str, dict[str, float]]:
        """The gains the backend knows for each joint, for the CSV header."""
        out: dict[str, dict[str, float]] = {}
        for c in channels:
            dev = self.manager.devices.get(c.device)
            known = dev.client.gains.get(c.channel, {}) if dev is not None else {}
            finite = {k: v for k, v in known.items() if v != float("inf")}
            if finite:
                out[c.joint] = finite
        return out

    def _record_start(self, msg: s.HwRecordStart, re: str | None) -> list[BaseModel]:
        """``hw.record.start``: record every mapped joint (one recording at a time)."""
        model, channels = self._recorded_channels()
        for device in dict.fromkeys(c.device for c in channels):
            self._not_watching(device)
        recording_id = self.manager.start_recording(
            self.id,
            channels,
            seconds=msg.seconds,
            gains=self._gains_of(channels),
            robot=model.name,
        )
        self._last_recording = recording_id
        fields = [
            f
            for f in TELEMETRY_FIELDS
            if any(f in self.manager.device(c.device).telemetry for c in channels)
        ]
        return [
            s.HwRecording(
                re=re,
                recording=s.RecordingJson(
                    id=recording_id,
                    joints=[c.joint for c in channels],
                    fields=fields,
                    seconds=0.0,
                    frames=0,
                    recording=True,
                    csv=tuning.csv_path(recording_id),
                ),
            )
        ]

    def _record_stop(self, re: str | None) -> list[BaseModel]:
        """``hw.record.stop``: this session's recording; stopping one that has
        already stopped answers it again."""
        recording = self.manager.stop_recording(self.id)
        if recording is None and self._last_recording is not None:
            recording = self.manager.recorder.get(self._last_recording)
        if recording is None:
            raise SessionError(
                "BAD_MESSAGE",
                "nothing is being recorded",
                hint="Start a recording first (hw.record.start)",
            )
        return [s.HwRecording(re=re, recording=tuning.recording_json(recording, active=False))]

    def _recording_message(self, recording_id: str, re: str | None = None) -> s.HwRecording:
        recording = self.manager.recorder.get(recording_id)
        assert recording is not None
        active = self.manager.recorder.recording_id == recording_id
        return s.HwRecording(re=re, recording=tuning.recording_json(recording, active=active))

    async def _step_test(self, msg: s.HwStep, re: str | None) -> list[BaseModel]:
        """``hw.step`` (ADR-0013): a ``hw.jog`` with every one of its checks, recorded
        until the joint settles or ``STEP_MAX_S``, then measured."""
        entry = self.mapping.get(msg.joint)
        self._not_watching(entry.device if entry is not None else None)
        model = self.session.model
        if model is None:
            raise SessionError(
                "NO_ROBOT", "no robot loaded", hint="Send session.load_robot {name} first"
            )
        if msg.delta == 0:
            raise SessionError(
                "BAD_MESSAGE",
                "a step of 0 doesn't move the joint, so there is no step to measure",
                hint="Choose a step of up to 5° (0.0873 rad) or 5 mm (0.005 m)",
            )
        if self._step is not None:
            raise SessionError("HW_BUSY", "a step test is already running")
        async with self.lock:
            # The jog's checks, in its order; a refused one sends nothing.
            replies = await asyncio.to_thread(
                self.session.handle, s.HwJog(id=re, joint=msg.joint, delta=msg.delta)
            )
            if any(isinstance(r, s.ErrorMessage) for r in replies):
                return replies
            # The step starts now: the setpoint was just handed to the device (the
            # checks took a while; the frames meanwhile came in on this loop).
            frame = self._frames.get(entry.device) if entry is not None else None
            start = frame[1].t if frame is not None else None
            hardware = self.session.hardware
            assert hardware is not None and entry is not None
            target = hardware.read().q_cmd[list(model.joint_order).index(msg.joint)]
        channel = hardware.mapping.for_joint(msg.joint)
        assert channel is not None
        if start is None:  # no frame yet: from the first one after the step
            start = -math.inf
        watch = _StepWatch(channel, target, start)
        if frame is not None and channel.channel < len(frame[1].channels):
            pos = frame[1].channels[channel.channel].get("pos")
            if pos is not None and math.isfinite(pos):
                watch.initial = channel.mapping.to_joint(pos)
        self._step = watch
        try:
            deadline = time.monotonic() + STEP_MAX_S
            while time.monotonic() < deadline and not watch.settled():
                if not self.session.enabled:
                    break  # a fault or a STOP ended the motion: measure what there is
                await asyncio.sleep(STEP_POLL_S)
        finally:
            self._step = None
        if not math.isfinite(start):
            start = watch.first_t if watch.first_t is not None else 0.0
        last_t = watch.last_t if watch.last_t is not None else start
        try:
            recording = self.manager.recorder.last(
                (channel,),
                max(last_t - start, 0.0) + STEP_PRE_S,
                gains=self._gains_of((channel,)),
                robot=model.name,
            )
        except ValueError as exc:
            raise SessionError("HW_NOT_READY", f"nothing was recorded: {exc}") from None
        length = "m" if model.joint(msg.joint).type == "prismatic" else "rad"
        gains = self._gains_of((channel,)).get(msg.joint)
        dev = self.manager.devices.get(channel.device)
        caps = _channel_capabilities(dev, channel.channel) if dev is not None else None
        try:
            metrics, tracking, series = await asyncio.to_thread(
                tuning.step_result,
                recording.trace(msg.joint),
                target=target,
                start=start,
                length=length,
            )
        except ValueError as exc:
            raise SessionError(
                "BAD_MESSAGE",
                f"the step couldn't be measured: {exc}",
                hint="Try a larger step, or check that the joint really moves",
            ) from None
        names = list(caps.gains or []) if caps is not None else list(gains or {})
        return [
            s.HwStepResult(
                re=re,
                joint=msg.joint,
                recording=tuning.recording_json(recording, active=False),
                metrics=metrics,
                tracking=tracking,
                series=series,
                hints=tuning_hints(metrics, names),
                gains=gains,
            )
        ]

    def _kept(self, recording_id: str, joint: str) -> tuple[Any, Any]:
        """A kept recording and one joint's trace of it; ``BAD_MESSAGE`` otherwise."""
        recording = self.manager.recorder.get(recording_id)
        if recording is None:
            raise SessionError(
                "BAD_MESSAGE",
                f"no recording '{recording_id}': it was never made, or it was dropped "
                "(the backend keeps the last 20)",
            )
        try:
            trace = recording.trace(joint)
        except KeyError:
            names = [t.joint for t in recording.joints]
            raise SessionError(
                "BAD_MESSAGE",
                f"recording '{recording_id}' has no joint '{joint}'{did_you_mean(joint, names)}",
                details=names,
            ) from None
        return recording, trace

    def _length_unit(self, joint: str) -> str:
        model = self.session.model
        if model is not None and joint in model.joint_order:
            return "m" if model.joint(joint).type == "prismatic" else "rad"
        return "rad"

    def _resolution_r(self, trace: Any) -> float | None:
        """``r`` from the encoder's ``cpr`` in the hardware profile, if it gives one."""
        mapping = getattr(trace, "mapping", None)
        if self.profile is None or mapping is None:
            return None
        device = self.profile.device(trace.device)
        cfg = device.channel(trace.channel) if device is not None else None
        cpr = cfg.encoder.get("cpr") if cfg is not None else None
        if isinstance(cpr, bool) or not isinstance(cpr, int | float) or cpr <= 0:
            return None
        return tuning.resolution_r(float(cpr), mapping.scale)

    async def _filter(self, msg: s.AnalysisFilter, re: str | None) -> list[BaseModel]:
        """``analysis.filter``: one signal of a kept recording, filtered."""
        _, trace = self._kept(msg.recording, msg.joint)
        try:
            series = await asyncio.to_thread(
                tuning.filter_series,
                trace,
                msg.field,
                msg.kind,
                dict(msg.params),
                length=self._length_unit(msg.joint),
                resolution_r=self._resolution_r(trace),
            )
        except ValueError as exc:
            raise SessionError("BAD_MESSAGE", str(exc)) from None
        return [
            s.AnalysisSeries(
                re=re,
                recording=msg.recording,
                joint=msg.joint,
                field=msg.field,
                kind=msg.kind,
                series=series,
            )
        ]

    async def _sysid(self, msg: s.AnalysisSysid, re: str | None) -> list[BaseModel]:
        """``analysis.sysid``: a plant model fitted to a kept recording."""
        _, trace = self._kept(msg.recording, msg.joint)
        try:
            params, units, r2, series = await asyncio.to_thread(
                tuning.model_fit, trace, msg.model, length=self._length_unit(msg.joint)
            )
        except ValueError as exc:
            raise SessionError(
                "BAD_MESSAGE",
                f"no {msg.model} model could be fitted: {exc}",
                hint="Record a stretch where the joint moves (a step test, or a few jogs)",
            ) from None
        return [
            s.AnalysisModel(
                re=re,
                recording=msg.recording,
                joint=msg.joint,
                model=msg.model,
                params=params,
                units=units,
                r2=r2,
                series=series,
            )
        ]

    def _on_motion_error(self, failure: CommandFailure) -> None:
        """A setpoint or STOP the device refused or didn't answer (loop thread)."""
        if failure.code in QUIET_NACKS:
            return
        where = (
            failure.device
            if failure.channel is None
            else (f"{failure.device} channel {failure.channel}")
        )
        err = _device_error(failure.error)
        self._push(
            s.ErrorMessage(code=err.code, message=f"{failure.message} to {where}: {err.message}")
        )

    def _spawn(self, coro: Any) -> None:
        task = asyncio.get_running_loop().create_task(coro)
        self._tasks.add(task)
        task.add_done_callback(self._tasks.discard)

    # -- events ---------------------------------------------------------------
    def _on_event(self, event: HwEvent) -> None:
        for part in self._parts:  # Phase 7: every event, held or not
            part.on_event(event)
        self._handle_event(event)

    def _handle_event(self, event: HwEvent) -> None:
        match event:
            case DeviceChanged():
                if self._held is not None:
                    self._held.append(event)
                    return
                self._push(self._device_message(event))
                for msg in self._after_device_change(event):
                    self._push(msg)
            case LinkChanged():
                self._push(s.HwStatus(device=event.device, link=event.link, rtt_ms=event.rtt_ms))
            case TelemetryFrame():
                self._frames[event.device] = (time.monotonic(), event)
                for joints in (self.session.hardware, self._enabling):
                    if joints is not None:
                        joints.on_telemetry(event)
                if self._step is not None:
                    self._step.on_telemetry(event)
                self._telemetry_out(event)
            case RecordingStopped():
                if event.session == self.id:
                    self._push(
                        s.HwRecording(
                            recording=tuning.recording_json(event.recording, active=False)
                        )
                    )
            case FaultRaised():
                self._push(
                    s.HwFault(
                        device=event.device,
                        channel=event.channel,
                        code=event.code,
                        message=event.message,
                    )
                )
                self._motion_ended(event.device)
            case Stopped():
                self._motion_ended(event.device)

    def _telemetry_out(self, frame: TelemetryFrame) -> None:
        """Send ``hw.telemetry`` at most ``BROWSER_MAX_HZ`` times a second per
        device. A frame that comes sooner waits; a newer one replaces it."""
        throttle = self._outgoing.setdefault(frame.device, _Throttle())
        throttle.pending = frame
        if throttle.timer is not None:
            return  # a send is due; it takes the newest frame
        wait = throttle.sent + 1.0 / BROWSER_MAX_HZ - time.monotonic()
        if wait <= 0:
            self._send_telemetry(frame.device)
        else:
            loop = asyncio.get_running_loop()
            throttle.timer = loop.call_later(wait, self._send_telemetry, frame.device)

    def _send_telemetry(self, device: str) -> None:
        throttle = self._outgoing.get(device)
        if throttle is None:
            return
        throttle.timer = None
        frame, throttle.pending = throttle.pending, None
        if frame is None:
            return
        throttle.sent = time.monotonic()
        channels = [s.TelemetryChannel(**row) for row in frame.channels]
        self._push(s.HwTelemetry(device=device, t=frame.t, channels=channels))

    def _motion_ended(self, device: str) -> None:
        """A fault (rule 4) or a STOP on a device this session moves: enable again."""
        hardware = self.session.hardware
        if not self.session.enabled or hardware is None:
            return
        if device not in hardware.mapping.devices:
            return
        self.session.enabled = False
        self._push(self._motion_message())
        # No retry of a setpoint sent before the STOP or fault may reach the device
        # after it: closing cancels them (and sends nothing). Reading goes on.
        self._spawn(hardware.aclose())

    def _after_device_change(self, event: DeviceChanged) -> list[BaseModel]:
        """Follow-ups to a device change: a new mapping, and leaving hardware mode."""
        follow: list[BaseModel] = []
        if event.status == "disconnected":
            self._frames.pop(event.device, None)
            throttle = self._outgoing.pop(event.device, None)
            if throttle is not None:
                throttle.cancel()
            stale = [j for j, m in self.mapping.items() if m.device == event.device]
            for joint in stale:
                del self.mapping[joint]
            if stale:
                follow.append(self._mapping_message())
            hardware = self.session.hardware
            if hardware is not None and event.device in hardware.mapping.devices:
                self._spawn(self.release(stop=True))  # STOP the other mapped devices
        if (
            self.session.mode == "hardware"
            and not self.controls_a_device()
            and self._on_control_lost is not None
        ):
            self._on_control_lost()
        return follow

    # -- messages -------------------------------------------------------------
    def _motion_message(self, re: str | None = None) -> s.HwMotion:
        hardware = self.session.hardware
        measured = (
            [j for j in hardware.model.joint_order if j in hardware.measured_only]
            if hardware is not None and self.session.enabled
            else []
        )
        return s.HwMotion(
            re=re,
            enabled=self.session.enabled,
            speed=self.session.speed,
            measured_only=measured or None,
        )

    def _device_message(self, event: DeviceChanged, re: str | None = None) -> s.HwDevice:
        if event.controller is None:
            control = "none"
        elif event.controller == self.id:
            control = "you"
        else:
            control = "other"
        faults = sorted(event.faults.items(), key=lambda kv: -1 if kv[0] is None else kv[0])
        extra: dict[str, Any] = {}
        if event.info is not None:
            extra["info"] = s.DeviceInfoJson(**event.info)
        if event.capabilities is not None:
            extra["capabilities"] = s.CapabilitiesJson.model_validate(event.capabilities)
        return s.HwDevice(
            re=re,
            device=event.device,
            status=event.status,
            transport=event.transport,
            control=control,
            faults=[s.LatchedFault(channel=ch, code=code) for ch, code in faults],
            telemetry=list(event.telemetry),
            telemetry_hz=event.telemetry_hz or None,
            reason=event.reason,
            **extra,
        )

    def _mapping_message(self, re: str | None = None) -> s.HwMapping:
        order = (
            {name: i for i, name in enumerate(self.session.model.joint_order)}
            if (self.session.model is not None)
            else {}
        )
        joints = sorted(self.mapping.values(), key=lambda m: order.get(m.joint, len(order)))
        return s.HwMapping(re=re, joints=joints)


class _Throttle:
    """One device's browser telemetry stream: when it last sent, what waits."""

    def __init__(self) -> None:
        self.sent = float("-inf")
        self.pending: TelemetryFrame | None = None
        self.timer: asyncio.TimerHandle | None = None

    def cancel(self) -> None:
        if self.timer is not None:
            self.timer.cancel()
            self.timer = None


class _StepWatch:
    """A ``hw.step`` waiting for its joint: the joint's positions after the step,
    and whether it has settled (``STEP_SETTLE_S`` in the ``STEP_BAND``)."""

    def __init__(self, channel: hwmap.ChannelMapping, target: float, start: float) -> None:
        self.channel = channel
        self.target = target
        self.start = start
        self.initial: float | None = None
        self.first_t: float | None = None
        self.last_t: float | None = None
        self.inside_since: float | None = None

    def on_telemetry(self, frame: TelemetryFrame) -> None:
        c = self.channel
        if frame.device != c.device or c.channel >= len(frame.channels):
            return
        raw = frame.channels[c.channel].get("pos")
        if raw is None or not math.isfinite(raw):
            return
        q = c.mapping.to_joint(raw)
        if frame.t <= self.start:
            self.initial = q
            return
        if self.first_t is None:
            self.first_t = frame.t
            if self.initial is None:
                self.initial = q
        self.last_t = frame.t
        assert self.initial is not None
        band = STEP_BAND * abs(self.target - self.initial)
        if abs(q - self.target) <= band:
            if self.inside_since is None:
                self.inside_since = frame.t
        else:
            self.inside_since = None

    def settled(self) -> bool:
        return (
            self.inside_since is not None
            and self.last_t is not None
            and self.last_t - self.inside_since >= STEP_SETTLE_S
        )


def _risky_gains(
    current: Mapping[str, float], requested: Mapping[str, float]
) -> dict[str, dict[str, float | None]]:
    """The gains ``hw.gains`` holds back without ``confirm``: unknown now (the device's
    own default), more than ``GAIN_JUMP`` × the current value, or a proportional
    gain turned on from 0."""
    held: dict[str, dict[str, float | None]] = {}
    for name, value in requested.items():
        now = current.get(name)
        if now is None:
            risky = True
        elif now == 0:
            risky = name in PROPORTIONAL_GAINS and value != 0
        else:
            risky = value > GAIN_JUMP * now
        if risky:
            held[name] = {
                "current": now if now is not None and now != float("inf") else None,
                "requested": value,
            }
    return held


def _confirm_needed(held: Mapping[str, Mapping[str, float | None]]) -> SessionError:
    def why(name: str, change: Mapping[str, float | None]) -> str:
        now, value = change["current"], change["requested"]
        if now is None:
            return f"{name}'s current value isn't known (the device's own default)"
        if now == 0:
            return f"{name} {value:g} turns on a gain that was 0"
        return f"{name} {value:g} is more than {GAIN_JUMP:g} times its current value ({now:g})"

    reasons = "; ".join(why(name, change) for name, change in held.items())
    return SessionError(
        "CONFIRM_NEEDED",
        f"{reasons}, so nothing was sent",
        hint="Check the value, then send it again with confirm",
        details={"gains": {name: dict(change) for name, change in held.items()}},
    )


def _quantity(model: RobotModel, joint: str, value: float) -> str:
    """A joint value for people: degrees, or millimetres for a sliding joint."""
    if model.joint(joint).type == "prismatic":
        return f"{value * 1000:.0f} mm"
    return f"{math.degrees(value):.0f}°"


def _listed(names: list[str] | tuple[str, ...]) -> str:
    return ", ".join(names) or "none"


def _channel_capabilities(dev: ManagedDevice, channel: int) -> ChannelCapabilities | None:
    """What the device's ``CAPABILITIES`` say about one channel (``None``: nothing)."""
    if dev.info is None:
        return None
    return next((c for c in dev.info.capabilities.channels if c.ch == channel), None)


def _unsupported_settings(cfg: ChannelConfig, dev: ManagedDevice, device: str) -> list[str]:
    """The ``motor`` and ``encoder`` types a profile names for a channel that the
    device doesn't list for it, one plain line each. A profile that names no type is fine."""
    caps = _channel_capabilities(dev, cfg.ch)
    if caps is None:
        return []
    problems = []
    for what, given, supported in (
        ("motor", cfg.motor, caps.motor),
        ("encoder", cfg.encoder, caps.encoder),
    ):
        kind = given.get("type")
        if kind is not None and kind not in supported:
            problems.append(
                f"channel {cfg.ch} of '{device}' has no {what} type '{kind}' "
                f"(it supports: {_listed(supported)})"
            )
    return problems


def _profile_refused(problems: list[str]) -> SessionError:
    return SessionError(
        "NOT_SUPPORTED",
        "the hardware profile asks for something the device doesn't have: " + "; ".join(problems),
        hint="Change the motor or encoder type in the profile to one the device lists, "
        "or use another channel",
        details=problems,
    )


def _device_error(exc: DeviceError) -> HardwareError:
    """A ``DeviceError`` as the WebSocket error the user sees."""
    if isinstance(exc, Nacked):
        return HardwareError("HW_FAULT", str(exc))
    if isinstance(exc, RequestTimeout):
        return HardwareError("HW_TIMEOUT", str(exc))
    return HardwareError("HW_NOT_CONNECTED", str(exc))
