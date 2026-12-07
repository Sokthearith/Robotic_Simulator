"""The hardware profile format ``hardware-profile/0.1`` as pydantic models.

These models describe the file **as written** (unit strings allowed). The
loader turns a validated file into a ``HardwareProfile``. The JSON Schema in
``docs/schema/hardware-profile-0.1.json`` is generated from these models;
regenerate it from the repository root with::

    .venv/bin/python -m robotic_simulator.hardware.profiles

Spec: docs/HARDWARE_ABSTRACTION.md §5.
"""

from __future__ import annotations

import json
from typing import Annotated, Any, Literal

from pydantic import BaseModel, ConfigDict, Field

from robotic_simulator.hardware.transports.serial import DEFAULT_BAUD
from robotic_simulator.model.schema import JointQuantity, Name

SCHEMA_ID = "hardware-profile/0.1"
VID_PID_PATTERN = r"^[0-9A-Fa-f]{4}:[0-9A-Fa-f]{4}$"
SCHEMA_FILE = "hardware-profile-0.1.json"


class Strict(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)


class SerialTransport(Strict):
    """A serial port (USB-serial adapters and pseudo-terminals included)."""

    type: Literal["serial"]
    port: str = Field(
        default="auto",
        min_length=1,
        description='"auto" (the port whose VID:PID matches match_vid_pid), or a port'
        ' like "/dev/ttyUSB0" or "COM3"',
    )
    match_vid_pid: str | None = Field(
        default=None,
        pattern=VID_PID_PATTERN,
        description='USB vendor and product id, like "10C4:EA60"; needed for port: auto',
    )
    baud: int = Field(default=DEFAULT_BAUD, gt=0)


class FakeTransport(Strict):
    """An in-process FakeDevice: one simulated channel per entry in ``channels``."""

    type: Literal["fake"]


Transport = Annotated[SerialTransport | FakeTransport, Field(discriminator="type")]

Setting = int | float | str | bool


class Part(BaseModel):
    """A motor or encoder: a ``type`` the device lists in CAPABILITIES, plus its settings.

    The settings (``steps_per_rev``, ``cpr``, ...) go to the device unchanged,
    in ``CONFIGURE_JOINT``.
    """

    model_config = ConfigDict(extra="allow", allow_inf_nan=False)
    __pydantic_extra__: dict[str, Setting] = Field(init=False)  # type: ignore[assignment]

    type: Name


class Pid(Strict):
    kp: float = Field(ge=0)
    ki: float = Field(ge=0)
    kd: float = Field(ge=0)
    i_max: float | None = Field(default=None, ge=0, description="Integral clamp")


class ChannelEntry(Strict):
    ch: int = Field(ge=0, description="Channel number on the device, from 0")
    motor: Part
    encoder: Part = Field(description="Configured once, here; callers never pass its type")
    pid: Pid | None = None


class Device(Strict):
    name: Name = Field(description="Used by mapping.<joint>.device")
    transport: Transport
    channels: list[ChannelEntry] = Field(min_length=1)


class MapEntry(Strict):
    """``actuator = (joint + zero_offset) × direction × gear_ratio``."""

    device: Name
    channel: int = Field(ge=0)
    gear_ratio: float = Field(
        default=1.0,
        description="Actuator turns per joint turn (m per m for a prismatic joint); not 0",
        json_schema_extra={"not": {"const": 0}},
    )
    direction: Literal[1, -1] = 1
    zero_offset: JointQuantity = 0.0
    """Checked by the loader (it needs the joint's type): an angle or a length."""


class ProfileFile(Strict):
    schema_: Literal["hardware-profile/0.1"] = Field(alias="schema")
    robot: Name = Field(description="The robot file this profile is for (its name)")
    devices: list[Device] = Field(min_length=1)
    mapping: dict[Name, MapEntry | None] = Field(
        default_factory=dict,
        description="Joint name -> device channel. null leaves the joint unmapped,"
        " even if the robot file gives it a default",
    )

    model_config = ConfigDict(extra="forbid", allow_inf_nan=False, populate_by_name=True)


def json_schema() -> dict[str, Any]:
    schema = ProfileFile.model_json_schema(by_alias=True)
    return {
        **schema,
        "$schema": "https://json-schema.org/draft/2020-12/schema",
        "$id": f"https://github.com/Sokthearith/Robotic_Simulator/docs/schema/{SCHEMA_FILE}",
        "title": "Hardware profile 0.1",
        "description": "The boards a robot runs on, and which joint drives which channel."
        " See docs/HARDWARE_ABSTRACTION.md §5.",
    }


def json_schema_text() -> str:
    return json.dumps(json_schema(), indent=2) + "\n"
