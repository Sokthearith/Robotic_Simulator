"""The hardware side of one WebSocket session (docs/WEBSOCKET_API.md §5).

``SessionHardware`` connects a session to the backend's single
``DeviceManager``:

- it turns ``hw.*`` requests into manager calls, and manager events into
  ``hw.device``, ``hw.status``, ``hw.telemetry`` and ``hw.fault`` messages for
  this session (``push``);
- it keeps the session's joint-to-channel mapping (``hw.map``). In Phase 2
  the mapping is validated and stored, nothing more: enabling, jogging and
  every other motion answer ``NOT_AVAILABLE`` until Phase 3;
- it decides whether the session may switch to hardware mode (it must
  control a connected device), and tells the connection when that stops
  being true (``on_control_lost``).

``hw.stop`` is never refused, whoever controls the device (SAFETY.md rule
10); the connection calls ``stop`` as soon as the message arrives, ahead of
everything queued.
"""

from __future__ import annotations

import logging
from collections.abc import Awaitable, Callable
from typing import Any

from pydantic import BaseModel

from robotic_simulator.api import schemas as s
from robotic_simulator.hardware.discovery import PortInfo, list_ports_async
from robotic_simulator.hardware.manager import (
    ConnectSpec,
    DeviceChanged,
    DeviceManager,
    FaultRaised,
    HardwareError,
    HwEvent,
    LinkChanged,
    TelemetryFrame,
)
from robotic_simulator.hardware.transports.serial import DEFAULT_BAUD
from robotic_simulator.model.loader import did_you_mean
from robotic_simulator.session.robot_session import RobotSession, SessionError

log = logging.getLogger(__name__)

FAKE_CHANNELS = 2
"""Channels of a ``fake`` device when ``hw.connect`` doesn't say."""

PHASE_3 = "Motion on real hardware arrives in Phase 3"


class SessionHardware:
    def __init__(
        self,
        manager: DeviceManager,
        session: RobotSession,
        push: Callable[[BaseModel], None],
        *,
        on_control_lost: Callable[[], None] | None = None,
        list_ports: Callable[[], Awaitable[list[PortInfo]]] = list_ports_async,
    ) -> None:
        self.manager = manager
        self.session = session
        self.id = session.id
        self.mapping: dict[str, s.JointMapping] = {}
        """Joint name -> mapping, for this session only."""
        self._push = push
        self._on_control_lost = on_control_lost
        self._list_ports = list_ports
        self._held: list[DeviceChanged] | None = None

    # -- lifecycle ------------------------------------------------------------
    def attach(self) -> None:
        """Start receiving hardware events (the WebSocket opened)."""
        self.manager.attach(self.id, self._on_event)

    async def close(self) -> None:
        """The WebSocket closed: the manager stops what this session controlled."""
        await self.manager.detach(self.id)

    def devices(self) -> list[s.HwDevice]:
        """Every connected device, as this session sees it (sent after ``session.hello``)."""
        return [self._device_message(dev.snapshot()) for dev in self.manager.devices.values()]

    def robot_loaded(self) -> list[BaseModel]:
        """A new robot: the old mapping no longer applies."""
        if not self.mapping:
            return []
        self.mapping.clear()
        return [self._mapping_message()]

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

    # -- requests -------------------------------------------------------------
    async def handle(self, msg: BaseModel) -> list[BaseModel]:
        """One ``hw.*`` request (other than ``hw.stop``); returns the replies."""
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
                self._map(msg)
                return [self._mapping_message(re)]
            case s.HwEnable() | s.HwDisable():
                raise SessionError(
                    "NOT_AVAILABLE",
                    f"{PHASE_3}: motors can't be enabled or disabled yet",
                    hint="Connecting, mapping and STOP work now",
                )
            case s.HwJog():
                raise SessionError("NOT_AVAILABLE", f"{PHASE_3}: jogging isn't available yet")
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
                channels = [s.TelemetryChannel(**row) for row in event.channels]
                self._push(s.HwTelemetry(device=event.device, t=event.t, channels=channels))
            case FaultRaised():
                self._push(
                    s.HwFault(
                        device=event.device,
                        channel=event.channel,
                        code=event.code,
                        message=event.message,
                    )
                )

    def _after_device_change(self, event: DeviceChanged) -> list[BaseModel]:
        """Follow-ups to a device change: a new mapping, and leaving hardware mode."""
        follow: list[BaseModel] = []
        if event.status == "disconnected":
            stale = [j for j, m in self.mapping.items() if m.device == event.device]
            for joint in stale:
                del self.mapping[joint]
            if stale:
                follow.append(self._mapping_message())
        if (
            self.session.mode == "hardware"
            and not self.controls_a_device()
            and self._on_control_lost is not None
        ):
            self._on_control_lost()
        return follow

    # -- messages -------------------------------------------------------------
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
