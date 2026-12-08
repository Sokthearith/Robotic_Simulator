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
device's ``max_telemetry_hz``; no request lets the user ask for another rate.
"""

from __future__ import annotations

import asyncio
import contextlib
import logging
import time
from collections.abc import Awaitable, Callable, Mapping
from dataclasses import replace
from typing import Any

from pydantic import BaseModel

from robotic_simulator.api import schemas as s
from robotic_simulator.hardware import mapping as hwmap
from robotic_simulator.hardware.devices.client import DeviceError, Nacked, RequestTimeout
from robotic_simulator.hardware.discovery import PortInfo, list_ports_async
from robotic_simulator.hardware.manager import (
    ConnectSpec,
    DeviceChanged,
    DeviceManager,
    FaultRaised,
    HardwareError,
    HwEvent,
    LinkChanged,
    ManagedDevice,
    Stopped,
    TelemetryFrame,
)
from robotic_simulator.hardware.profiles.profile import ChannelConfig, HardwareProfile
from robotic_simulator.hardware.protocol.messages import ChannelCapabilities, Disable
from robotic_simulator.hardware.transports.serial import DEFAULT_BAUD
from robotic_simulator.joints import CommandFailure, HardwareConfigError, HardwareJoints
from robotic_simulator.joints.hardware import check_command
from robotic_simulator.model import RobotModel
from robotic_simulator.model.loader import did_you_mean
from robotic_simulator.session.robot_session import RobotSession, SessionError

log = logging.getLogger(__name__)

FAKE_CHANNELS = 2
"""Channels of a ``fake`` device when ``hw.connect`` doesn't say."""
TELEMETRY_WAIT_S = 0.5
"""How long ``hw.enable`` waits for a position from every mapped device."""
QUIET_NACKS = frozenset({"STOPPED"})
"""Refused setpoints not worth an ``error``: a STOP discarded them on purpose."""
BROWSER_TELEMETRY_HZ = 100
"""The most ``hw.telemetry`` per second and device sent to the browser; the newest frame
wins. Joints (and the recorder) get every frame the device sends."""
GAIN_JUMP = 10.0
"""``hw.gains``: a value more than this many times its current one needs ``confirm``."""
PROPORTIONAL_GAINS = frozenset({"kp", "pos_gain"})
"""Gains whose change from 0 needs ``confirm`` (0 there means the loop is off)."""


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
        """Per device: the browser telemetry stream's cap (``BROWSER_TELEMETRY_HZ``)."""

    # -- lifecycle ------------------------------------------------------------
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

    def devices(self) -> list[s.HwDevice]:
        """Every connected device, as this session sees it (sent after ``session.hello``)."""
        return [self._device_message(dev.snapshot()) for dev in self.manager.devices.values()]

    def robot_loaded(self) -> list[BaseModel]:
        """A new robot: the old mapping no longer applies (nor a profile for another robot)."""
        model = self.session.model
        if self.profile is not None and (model is None or model.name != self.profile.robot):
            self.profile = None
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
                return await self._enable(re)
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
                    self._on_event(event)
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
        if "position" not in caps.control:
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
    async def _enable(self, re: str | None) -> list[BaseModel]:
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
        q0 = await self._measured(model, mapping)

        try:
            hardware = HardwareJoints(
                model, mapping, devices, profile=self.profile, q0=q0, clock=session.clock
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

    async def _measured(self, model: RobotModel, mapping: hwmap.RobotMapping) -> list[float]:
        """The measured pose from the latest telemetry; the joints start there, so the
        first move is relative to where the robot really is."""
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
        at most ``BROWSER_TELEMETRY_HZ``; the joints and the recorder get every frame."""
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
                self._telemetry_out(event)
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
        """Send ``hw.telemetry`` at most ``BROWSER_TELEMETRY_HZ`` times a second per
        device. A frame that comes sooner waits; a newer one replaces it."""
        throttle = self._outgoing.setdefault(frame.device, _Throttle())
        throttle.pending = frame
        if throttle.timer is not None:
            return  # a send is due; it takes the newest frame
        wait = throttle.sent + 1.0 / BROWSER_TELEMETRY_HZ - time.monotonic()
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
        return s.HwMotion(re=re, enabled=self.session.enabled, speed=self.session.speed)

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
