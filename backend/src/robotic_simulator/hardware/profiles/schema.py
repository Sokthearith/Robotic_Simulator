"""The hardware profile formats ``hardware-profile/0.1`` and ``/0.2`` as pydantic models.

These models describe the file **as written** (unit strings allowed). The
loader turns a validated file into a ``HardwareProfile``. The JSON Schemas in
``docs/schema/hardware-profile-0.1.json`` and ``-0.2.json`` are generated
from these models; regenerate them from the repository root with::

    .venv/bin/python -m robotic_simulator.hardware.profiles

**0.2** (Phase 7, P7-T1; ADR-0025, ADR-0026, ADR-0027) adds, per channel,
``driver_model``, ``supply_v``, ``level_shifter``, ``motor_feedback`` (what the
hardware is; never sent), ``encoder2`` and ``pid_source`` (ADR-0025),
``servo`` (ADR-0026), ``gains`` and ``calibrated`` (ADR-0027); per mapped
joint, ``limits`` that may only narrow the robot file's (checked against the
robot by the loader, P7-T20). ``ProfileFile`` reads both versions; a 0.1 file
using a 0.2 field is refused, naming the field. ``ProfileFile01`` is the 0.1
format exactly, kept for its JSON Schema.

Spec: docs/HARDWARE_ABSTRACTION.md §5.
"""

from __future__ import annotations

import datetime
import json
from typing import Annotated, Any, Literal

from pydantic import BaseModel, BeforeValidator, ConfigDict, Field, model_validator

from robotic_simulator.hardware.transports.serial import DEFAULT_BAUD
from robotic_simulator.model.schema import JointQuantity, Name

SCHEMA_ID = "hardware-profile/0.1"
SCHEMA_ID_02 = "hardware-profile/0.2"
VID_PID_PATTERN = r"^[0-9A-Fa-f]{4}:[0-9A-Fa-f]{4}$"
SCHEMA_FILE = "hardware-profile-0.1.json"
SCHEMA_FILES = {"0.1": SCHEMA_FILE, "0.2": "hardware-profile-0.2.json"}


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


# ``hardware-profile/0.1`` exactly, for its JSON Schema (files load with
# ``ProfileFile``). No docstring: it would change the committed schema.
class ProfileFile01(Strict):
    schema_: Literal["hardware-profile/0.1"] = Field(alias="schema")
    robot: Name = Field(description="The robot file this profile is for (its name)")
    devices: list[Device] = Field(min_length=1)
    mapping: dict[Name, MapEntry | None] = Field(
        default_factory=dict,
        description="Joint name -> device channel. null leaves the joint unmapped,"
        " even if the robot file gives it a default",
    )

    model_config = ConfigDict(extra="forbid", allow_inf_nan=False, populate_by_name=True)


# --------------------------------------------------------------------------
# hardware-profile/0.2 (Phase 7)

GainName = Annotated[str, Field(pattern=r"^[a-z][a-z0-9_]{0,31}$")]


class ServoBlock(Strict):
    """An RC servo's pulse range and park angle (ADR-0026, SAFETY.md rule 12)."""

    min_us: int = Field(ge=300, le=3000, description="Pulse width at one end of the travel, µs")
    max_us: int = Field(ge=300, le=3000, description="Pulse width at the other end, µs")
    range: JointQuantity = Field(description='The travel between min_us and max_us, e.g. "180deg"')
    park: JointQuantity = Field(
        description="The joint position the servo jumps to at every Enable motors;"
        " within the joint's limits (the enable dialog names it)"
    )

    @model_validator(mode="after")
    def _pulse_order(self) -> ServoBlock:
        if self.min_us >= self.max_us:
            raise ValueError("servo: min_us must be less than max_us")
        return self


def _iso(value: Any) -> Any:
    """YAML reads ``2026-12-08`` as a date: keep it as its ISO text."""
    return value.isoformat() if isinstance(value, datetime.date) else value


CalibStepName = Literal["wiring", "direction", "gear", "zero", "limits", "tuning"]


class CalibratedBlock(Strict):
    """What the calibration wizard did, and when (ADR-0027): the "✓ calibrated" mark."""

    date: Annotated[str, BeforeValidator(_iso)] = Field(
        pattern=r"^\d{4}-\d{2}-\d{2}", description="ISO date (and time), e.g. 2026-12-08"
    )
    steps: list[CalibStepName] = Field(min_length=1)


class ChannelEntry02(ChannelEntry):
    """A ``hardware-profile/0.2`` channel."""

    driver_model: Name | None = Field(
        default=None,
        description="The driver board, an id in the hardware catalog (e.g. tmc2209)."
        " Informational: never sent",
    )
    supply_v: float | None = Field(
        default=None, gt=0, description="The motor supply voltage, V. Informational"
    )
    level_shifter: bool | None = Field(
        default=None,
        description="A 3.3 V -> 5 V level shifter sits between the board and a 5 V-logic"
        " driver. Informational",
    )
    motor_feedback: Name | None = Field(
        default=None,
        description="The drive's own motor feedback, a key of its catalog entry"
        " (abz, spi, hall). Informational",
    )
    encoder2: Part | None = Field(
        default=None,
        description="A second encoder, on the joint (ADR-0025); sent in CONFIGURE_JOINT",
    )
    pid_source: Literal["motor", "joint"] | None = Field(
        default=None,
        description="Which encoder the PID follows; motor when absent. joint needs encoder2",
    )
    servo: ServoBlock | None = Field(
        default=None, description="RC servo settings (motor type rc_servo only)"
    )
    gains: dict[GainName, Annotated[float, Field(ge=0)]] | None = Field(
        default=None,
        description="Named gains (the channel's gains capability), sent with SET_GAINS"
        " at every Enable motors (ADR-0027)",
    )
    calibrated: CalibratedBlock | None = None

    @model_validator(mode="after")
    def _consistent(self) -> ChannelEntry02:
        if self.pid_source == "joint" and self.encoder2 is None:
            raise ValueError("pid_source: joint needs a second encoder (encoder2)")
        if self.servo is not None and self.motor.type != "rc_servo":
            raise ValueError(f"servo settings need motor type rc_servo, not {self.motor.type}")
        return self


class Device02(Device):
    channels: list[ChannelEntry02] = Field(min_length=1)  # type: ignore[assignment]


class LimitsOverride(Strict):
    """Travel limits found by calibration: only ever narrower than the robot file's."""

    lower: JointQuantity | None = None
    upper: JointQuantity | None = None


class MapEntry02(MapEntry):
    limits: LimitsOverride | None = Field(
        default=None,
        description="Narrower travel limits (ADR-0027); a wider value is refused when the"
        " profile loads",
    )


_FIELDS_02 = {
    "channel": set(ChannelEntry02.model_fields) - set(ChannelEntry.model_fields),
    "mapping": set(MapEntry02.model_fields) - set(MapEntry.model_fields),
}


class ProfileFile(Strict):
    """A hardware profile file, ``hardware-profile/0.1`` or ``/0.2``."""

    schema_: Literal["hardware-profile/0.1", "hardware-profile/0.2"] = Field(alias="schema")
    robot: Name = Field(description="The robot file this profile is for (its name)")
    devices: list[Device02] = Field(min_length=1)
    mapping: dict[Name, MapEntry02 | None] = Field(
        default_factory=dict,
        description="Joint name -> device channel. null leaves the joint unmapped,"
        " even if the robot file gives it a default",
    )

    model_config = ConfigDict(extra="forbid", allow_inf_nan=False, populate_by_name=True)

    @model_validator(mode="after")
    def _version_fields(self) -> ProfileFile:
        if self.schema_ != SCHEMA_ID:
            return self
        used = [
            f"devices[{i}].channels[{j}].{name}"
            for i, d in enumerate(self.devices)
            for j, c in enumerate(d.channels)
            for name in sorted(_FIELDS_02["channel"] & c.model_fields_set)
        ] + [
            f"mapping.{joint}.{name}"
            for joint, m in self.mapping.items()
            if m is not None
            for name in sorted(_FIELDS_02["mapping"] & m.model_fields_set)
        ]
        if used:
            need = "this field needs" if len(used) == 1 else "these fields need"
            raise ValueError(
                f"{', '.join(used)}: {need} schema: {SCHEMA_ID_02} (this file says {SCHEMA_ID})"
            )
        return self


def json_schema(version: Literal["0.1", "0.2"] = "0.1") -> dict[str, Any]:
    model: type[BaseModel] = ProfileFile01 if version == "0.1" else ProfileFile
    schema = model.model_json_schema(by_alias=True)
    extra = (
        ""
        if version == "0.1"
        else " 0.2 adds the driver model, supply, second encoder, servo, gains,"
        " calibration and narrowed limits (Phase 7)."
    )
    return {
        **schema,
        "$schema": "https://json-schema.org/draft/2020-12/schema",
        "$id": "https://github.com/Sokthearith/Robotic_Simulator/docs/schema/"
        + SCHEMA_FILES[version],
        "title": f"Hardware profile {version}",
        "description": "The boards a robot runs on, and which joint drives which channel."
        f" See docs/HARDWARE_ABSTRACTION.md §5.{extra}",
    }


def json_schema_text(version: Literal["0.1", "0.2"] = "0.1") -> str:
    return json.dumps(json_schema(version), indent=2) + "\n"
