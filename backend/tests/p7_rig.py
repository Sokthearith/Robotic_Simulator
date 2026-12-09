"""A hardware session without a WebSocket, for the Phase 7 area G tests (P7-T20/23/25).

``Rig`` holds a ``DeviceManager`` with an in-process FakeDevice, a
``RobotSession`` and its ``SessionHardware``; ``pushed`` collects the
unsolicited messages. Requests go through ``SessionHardware.handle`` exactly
as ``api/ws.py`` sends them.
"""

from __future__ import annotations

import asyncio
import math
from pathlib import Path
from typing import Any

from pydantic import BaseModel

from robotic_simulator.api import schemas as s
from robotic_simulator.hardware.devices.fake import FakeDevice
from robotic_simulator.hardware.manager import ConnectSpec, DeviceManager
from robotic_simulator.hardware.profiles.loader import load_profile_text
from robotic_simulator.model.catalog import RobotCatalog
from robotic_simulator.session.hardware import SessionHardware
from robotic_simulator.session.robot_session import RobotSession

ROOT = Path(__file__).resolve().parents[2]
DEG = math.radians


class Rig:
    def __init__(self, hw: SessionHardware, manager: DeviceManager, pushed: list[BaseModel]):
        self.hw = hw
        self.manager = manager
        self.pushed = pushed
        self.device = ""

    @property
    def fake(self) -> FakeDevice:
        dev = self.manager.devices[self.device]
        assert dev.fake is not None
        return dev.fake

    async def ask(self, msg: BaseModel) -> list[BaseModel]:
        if isinstance(msg, s.HwStop):
            return await self.hw.stop(msg)
        if isinstance(msg, (s.SessionSetMode, s.HwJog, s.JointsCommand, s.SessionLoadRobot)):
            async with self.hw.lock:
                try:
                    out = await asyncio.to_thread(self.hw.session.handle, msg)
                except Exception as exc:  # SessionError
                    return [exc.to_message(None)]  # type: ignore[attr-defined]
            if isinstance(msg, s.SessionLoadRobot):
                out += self.hw.robot_loaded()
            return out
        return await self.hw.handle(msg)

    async def one(self, msg: BaseModel) -> Any:
        replies = await self.ask(msg)
        assert replies, msg
        return replies[0]

    def sent(self, t: str, start: int = 0) -> list[Any]:
        return [x.message for x in self.fake.received[start:] if x.message.t == t]

    def pushed_of(self, kind: type[BaseModel]) -> list[Any]:
        return [m for m in self.pushed if isinstance(m, kind)]

    async def settle(self, seconds: float = 0.15) -> None:
        await asyncio.sleep(seconds)


async def make_rig(
    *,
    channels: int = 2,
    robot: str = "two_link_arm",
    fake: dict[str, Any] | None = None,
    profile: str | None = None,
    profile_devices: dict[str, str] | None = None,
    mapping: dict[str, tuple[int, float, int, float]] | None = None,
    hardware_mode: bool = False,
) -> Rig:
    """A rig with ``robot`` loaded, one FakeDevice of ``channels`` connected and the
    ``mapping`` (joint → channel, gear, direction, zero) sent with ``hw.map``.
    ``profile``: a profile text used through ``use_profile`` (its device named
    ``bench`` is the FakeDevice)."""
    manager = DeviceManager(status_period=None, fake_options=fake or {})
    session = RobotSession(RobotCatalog(ROOT / "robots"))
    pushed: list[BaseModel] = []
    hw = SessionHardware(manager, session, pushed.append)
    session.hardware_check = hw.check_hardware_mode
    hw.attach()
    rig = Rig(hw, manager, pushed)
    await rig.ask(s.SessionLoadRobot(name=robot))
    dev = await manager.connect(hw.id, ConnectSpec(transport="fake", channels=channels))
    rig.device = dev.id
    for c in rig.fake.channels:
        c.homed = True
    if profile is not None:
        model = session.model
        hw.use_profile(load_profile_text(profile, "bench.yaml", model), {"bench": dev.id})
    for joint, (ch, gear, direction, zero) in (mapping or {}).items():
        reply = await rig.one(
            s.HwMap(
                joint=joint,
                device=dev.id,
                channel=ch,
                gear_ratio=gear,
                direction=direction,  # type: ignore[arg-type]
                zero_offset=zero,
            )
        )
        assert reply.type == "hw.mapping", reply
    if hardware_mode:
        reply = await rig.one(s.SessionSetMode(mode="hardware"))
        assert reply.type == "session.mode", reply
    await rig.settle(0.1)  # telemetry
    return rig


async def close_rig(rig: Rig) -> None:
    await rig.hw.close()
    await rig.manager.shutdown()


def profile_text(channels: list[str], mapping: str, robot: str = "two_link_arm") -> str:
    """A ``hardware-profile/0.2`` for the FakeDevice ``bench``: ``channels`` are the
    channel entries (YAML, indented by 6), ``mapping`` the mapping entries (indent 2)."""
    return (
        "schema: hardware-profile/0.2\n"
        f"robot: {robot}\n"
        "devices:\n"
        "  - name: bench\n"
        "    transport: {type: fake}\n"
        "    channels:\n" + "".join(channels) + "mapping:\n" + mapping
    )
