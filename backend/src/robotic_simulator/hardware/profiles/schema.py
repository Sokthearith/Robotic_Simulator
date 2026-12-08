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

from pydantic import BaseModel, ConfigDict, Field, model_validator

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


PinRole = Annotated[str, Field(pattern=r"^[a-z][a-z0-9_]{0,31}$")]
"""A pin's job, like ``step``, ``dir``, ``cs`` or ``tx``: the catalog lists the roles."""
Gpio = Annotated[int, Field(ge=0, le=255)]


class CanBlock(Strict):
    """The CAN bus the board drives (an ODrive, P5-T11), and how it is wired."""

    backend: Literal["twai", "mcp2515"] = Field(
        description="twai: the ESP32's built-in CAN with a transceiver on two pins;"
        " mcp2515: an SPI CAN module"
    )
    bitrate: int = Field(gt=0, description="bit/s, e.g. 250000 or 500000")
    crystal_hz: int | None = Field(
        default=None, gt=0, description="The MCP2515 module's crystal, e.g. 8000000"
    )
    transceiver: str | None = Field(
        default=None, max_length=64, description="The transceiver chip, e.g. SN65HVD230"
    )
    pins: dict[PinRole, Gpio] = Field(
        default_factory=dict,
        description="Pin role -> GPIO: tx and rx (twai), or cs, sck, miso, mosi, int (mcp2515)",
    )


class BoardChannel(Strict):
    ch: int = Field(ge=0, description="A channel of this device (devices[].channels[].ch)")
    pins: dict[PinRole, Gpio] = Field(
        default_factory=dict,
        description="Pin role -> GPIO for this channel's driver and encoder,"
        " e.g. step, dir, en, enc_a, enc_b",
    )


class BoardBlock(Strict):
    """How the board is built (ADR-0019): which board, its link and its pins.

    Informational for the backend: nothing in it is ever sent to the device.
    The hardware setup (P6-T9) checks the pins against its catalog and
    generates the board's sketch from it. The motor, encoder, CAN node id and
    gear ratio stay in ``channels`` and ``mapping``.
    """

    id: Name = Field(description="The board's id in the hardware catalog, e.g. esp32_devkit")
    link: Literal["usb", "wifi"] = Field(
        default="usb", description="How the host reaches the board"
    )
    can: CanBlock | None = None
    channels: list[BoardChannel] = Field(default_factory=list)


class Device(Strict):
    name: Name = Field(description="Used by mapping.<joint>.device")
    transport: Transport
    channels: list[ChannelEntry] = Field(min_length=1)
    board: BoardBlock | None = Field(
        default=None,
        description="Optional: the board's catalog id, link, CAN back end and pins"
        " (ADR-0019). Never sent to the device",
    )

    @model_validator(mode="after")
    def _board_channels_exist(self) -> Device:
        if self.board is None:
            return self
        known = {c.ch for c in self.channels}
        seen: set[int] = set()
        for entry in self.board.channels:
            if entry.ch not in known:
                listed = ", ".join(str(c) for c in sorted(known))
                raise ValueError(
                    f"board.channels: channel {entry.ch} isn't one of this device's"
                    f" channels ({listed})"
                )
            if entry.ch in seen:
                raise ValueError(f"board.channels: channel {entry.ch} is listed twice")
            seen.add(entry.ch)
        return self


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
