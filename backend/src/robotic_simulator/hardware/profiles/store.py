"""Write what the hardware session found into a hardware profile (Phase 7, ADR-0027).

``hw.gains.save`` and ``hw.calib.save`` keep settings in the **profile**, never
in the board's flash: ``<user folder>/profiles/<name>.yaml`` (the folder of
the hardware setup's *Save*, ``ROBOTIC_SIMULATOR_HOME`` or
``~/.robotic_simulator``).

- An existing profile is read, changed joint by joint (``apply``) and written
  back as ``hardware-profile/0.2``. Comments in the file are not kept.
- A profile that doesn't exist yet is started from the session's mapping and
  the devices' ``CAPABILITIES`` (``new_document``).
- The result must load (``load_profile_text`` with the robot) before it is
  written, atomically: a write that would make a bad profile changes nothing.
"""

from __future__ import annotations

import datetime
import os
import re
import tempfile
from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

from robotic_simulator.hardware.profiles.loader import HardwareProfileError, load_profile_text
from robotic_simulator.hardware.profiles.profile import HardwareProfile
from robotic_simulator.hardware.profiles.schema import SCHEMA_ID_02
from robotic_simulator.model.catalog import default_data_dir
from robotic_simulator.model.robot import RobotModel

PROFILE_NAME = re.compile(r"^[a-z0-9_-]{1,64}$")
DEVICE_NAME = re.compile(r"^[a-z][a-z0-9_]*$")
HEADER = (
    "# Written by the hardware session (gains or calibration saved, ADR-0027).\n"
    "# An ordinary hardware profile (docs/HARDWARE_ABSTRACTION.md §5).\n"
)


class ProfileWriteError(Exception):
    """The profile can't be written; the message says why in plain words."""


def profiles_dir() -> Path:
    """Where saved profiles go (read each time, so ``ROBOTIC_SIMULATOR_HOME`` can move it)."""
    return default_data_dir() / "profiles"


def profile_path(name: str) -> Path:
    if not PROFILE_NAME.match(name):
        raise ProfileWriteError(
            f"'{name}' can't be a profile name: use 1 to 64 lower-case letters, digits, '_' or '-'"
        )
    return profiles_dir() / f"{name}.yaml"


@dataclass
class JointUpdate:
    """What to write for one joint; ``None`` leaves a value as it is (SI units)."""

    gear_ratio: float | None = None
    direction: int | None = None
    zero_offset: float | None = None
    lower: float | None = None
    upper: float | None = None
    gains: Mapping[str, float] | None = None
    encoder_invert: bool | None = None
    motor_invert: bool | None = None
    encoder2_invert: bool | None = None
    servo_park: float | None = None
    calibrated: list[str] = field(default_factory=list)
    """The calibration steps done (``CalibratedBlock.steps`` names); empty: no mark."""


@dataclass(frozen=True)
class NewChannel:
    """One mapped joint of a profile started from the session (``new_document``)."""

    joint: str
    device: str
    transport: Mapping[str, Any]
    channel: int
    motor: str
    encoder: str
    gear_ratio: float
    direction: int
    zero_offset: float


def read_document(name: str) -> dict[str, Any] | None:
    """The profile ``name`` as data, or ``None`` when there is no such file."""
    path = profile_path(name)
    if not path.is_file():
        return None
    try:
        text = path.read_text("utf-8")
        load_profile_text(text, str(path))
    except (OSError, UnicodeDecodeError, HardwareProfileError) as exc:
        raise ProfileWriteError(f"profile '{name}' can't be read: {exc}") from exc
    data = yaml.safe_load(text)
    assert isinstance(data, dict)
    return data


def new_document(robot: str, channels: list[NewChannel]) -> dict[str, Any]:
    """A ``hardware-profile/0.2`` for ``robot`` with these channels and nothing else."""
    devices: dict[str, dict[str, Any]] = {}
    mapping: dict[str, Any] = {}
    for c in channels:
        if not DEVICE_NAME.match(c.device):
            raise ProfileWriteError(f"'{c.device}' can't name a device in a profile")
        dev = devices.setdefault(
            c.device, {"name": c.device, "transport": dict(c.transport), "channels": []}
        )
        dev["channels"].append(
            {"ch": c.channel, "motor": {"type": c.motor}, "encoder": {"type": c.encoder}}
        )
        mapping[c.joint] = {
            "device": c.device,
            "channel": c.channel,
            "gear_ratio": c.gear_ratio,
            "direction": c.direction,
            "zero_offset": c.zero_offset,
        }
    return {
        "schema": SCHEMA_ID_02,
        "robot": robot,
        "devices": list(devices.values()),
        "mapping": mapping,
    }


def apply(doc: dict[str, Any], joint: str, update: JointUpdate) -> list[str]:
    """Change ``doc`` (a profile as data) for ``joint``; what changed, in plain words."""
    entry = (doc.get("mapping") or {}).get(joint)
    if not isinstance(entry, dict):
        raise ProfileWriteError(
            f"the profile doesn't map '{joint}': map it in the hardware setup first"
        )
    channel = _channel(doc, entry)
    said: list[str] = []
    for key, value, words in (
        ("gear_ratio", update.gear_ratio, "gear ratio"),
        ("direction", update.direction, "direction"),
        ("zero_offset", update.zero_offset, "zero"),
    ):
        if value is not None:
            entry[key] = round(float(value), 6) if key != "direction" else int(value)
            said.append(words)
    if update.lower is not None or update.upper is not None:
        limits = dict(entry.get("limits") or {})
        for end, value in (("lower", update.lower), ("upper", update.upper)):
            if value is not None:
                limits[end] = round(float(value), 6)
        entry["limits"] = limits
        said.append("limits")
    if update.motor_invert is not None:
        channel["motor"] = {**channel["motor"], "invert": update.motor_invert}
        said.append("motor direction")
    if update.encoder_invert is not None:
        channel["encoder"] = {**channel["encoder"], "invert": update.encoder_invert}
        said.append("encoder invert")
    if update.encoder2_invert is not None:
        if not isinstance(channel.get("encoder2"), dict):
            raise ProfileWriteError(
                f"'{joint}': the profile has no joint encoder (encoder2) to invert"
            )
        channel["encoder2"] = {**channel["encoder2"], "invert": update.encoder2_invert}
        said.append("joint encoder invert")
    if update.servo_park is not None and isinstance(channel.get("servo"), dict):
        channel["servo"] = {**channel["servo"], "park": round(float(update.servo_park), 6)}
        said.append("servo park")
    if update.gains:
        channel["gains"] = {k: float(v) for k, v in update.gains.items()}
        said.append("gains")
    if update.calibrated:
        old = channel.get("calibrated") or {}
        steps = list(dict.fromkeys([*(old.get("steps") or []), *update.calibrated]))
        channel["calibrated"] = {"date": datetime.date.today().isoformat(), "steps": steps}
        said.append("calibrated")
    return said


def save(name: str, doc: dict[str, Any], model: RobotModel) -> HardwareProfile:
    """Check ``doc`` against ``model`` and write it as profile ``name``; the loaded profile."""
    path = profile_path(name)
    doc["schema"] = SCHEMA_ID_02
    text = HEADER + yaml.safe_dump(doc, sort_keys=False, allow_unicode=True, width=100)
    try:
        profile = load_profile_text(text, str(path), model=model)
    except HardwareProfileError as exc:
        raise ProfileWriteError(f"the profile isn't saved: {exc}") from exc
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        fd, tmp = tempfile.mkstemp(dir=path.parent, prefix=f".{name}.", suffix=".yaml")
        with os.fdopen(fd, "w", encoding="utf-8") as out:
            out.write(text)
        os.replace(tmp, path)
    except OSError as exc:
        raise ProfileWriteError(f"the profile couldn't be written: {exc}") from exc
    return profile


def _channel(doc: dict[str, Any], entry: Mapping[str, Any]) -> dict[str, Any]:
    for device in doc.get("devices") or []:
        if isinstance(device, dict) and device.get("name") == entry.get("device"):
            for channel in device.get("channels") or []:
                if isinstance(channel, dict) and channel.get("ch") == entry.get("channel"):
                    return channel
    raise ProfileWriteError(
        f"the profile has no channel {entry.get('channel')} on device '{entry.get('device')}'"
    )
