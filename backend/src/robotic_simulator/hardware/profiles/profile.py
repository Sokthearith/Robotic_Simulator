"""A loaded hardware profile: typed, checked, SI units (docs/HARDWARE_ABSTRACTION.md §5).

Produced by ``robotic_simulator.hardware.profiles.load_profile``. Immutable.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import Any, Literal

from robotic_simulator.hardware.mapping import ChannelMapping
from robotic_simulator.model.units import Kind


@dataclass(frozen=True)
class TransportConfig:
    """How to reach a device. ``serial``: ``port`` (``"auto"`` or a path),
    ``match_vid_pid`` and ``baud``. ``fake``: an in-process FakeDevice."""

    type: Literal["serial", "fake"]
    port: str | None = None
    match_vid_pid: str | None = None
    baud: int | None = None


@dataclass(frozen=True)
class PidConfig:
    kp: float
    ki: float
    kd: float
    i_max: float | None = None


@dataclass(frozen=True)
class ServoConfig:
    """An RC servo's pulses and park angle (0.2, ADR-0026). ``range`` in rad
    (the servo's own travel); ``park`` the joint position (rad or m) it jumps
    to at every Enable motors (SAFETY.md rule 12)."""

    min_us: int
    max_us: int
    range: float
    park: float


@dataclass(frozen=True)
class ChannelConfig:
    """One actuator channel. ``motor`` and ``encoder`` are the ``CONFIGURE_JOINT``
    dicts: ``{"type": ..., <settings>}``, passed to the device unchanged.

    The 0.2 fields (Phase 7, P7-T20): ``encoder2`` (the joint encoder, sent in
    ``CONFIGURE_JOINT`` with its ``cpr``; ``ratio`` defaults to the mapping's
    gear ratio), ``pid_source``, ``servo``, ``gains`` (sent with ``SET_GAINS``
    at every Enable motors, ADR-0027) and ``calibrated``. Absent in a 0.1 file."""

    ch: int
    motor: Mapping[str, Any]
    encoder: Mapping[str, Any]
    pid: PidConfig | None = None
    encoder2: Mapping[str, Any] | None = None
    pid_source: Literal["motor", "joint"] | None = None
    servo: ServoConfig | None = None
    gains: Mapping[str, float] | None = None
    calibrated: Mapping[str, Any] | None = None


@dataclass(frozen=True)
class DeviceConfig:
    name: str
    transport: TransportConfig
    channels: tuple[ChannelConfig, ...]

    def channel(self, ch: int) -> ChannelConfig | None:
        return next((c for c in self.channels if c.ch == ch), None)


@dataclass(frozen=True)
class HardwareProfile:
    """The boards one robot runs on, and which joint drives which channel.

    ``mapping`` lists the mapped joints in file order. ``unmapped`` lists the
    joints the file maps to ``null``: they stay unmapped even if the robot
    file gives them a default.
    """

    name: str
    robot: str
    devices: tuple[DeviceConfig, ...]
    mapping: tuple[ChannelMapping, ...] = ()
    unmapped: tuple[str, ...] = ()
    source: str = "<profile>"
    """File the profile was loaded from, for error messages."""
    lines: Mapping[tuple[str | int, ...], int] = field(
        default_factory=dict, compare=False, repr=False
    )
    """YAML line of every value, by path (for errors found after loading)."""
    offset_kinds: Mapping[str, Kind | None] = field(default_factory=dict, compare=False, repr=False)
    """Per joint: the unit kind ``zero_offset`` was written in (``None``: a bare number)."""
    limits: Mapping[str, tuple[float | None, float | None]] = field(default_factory=dict)
    """0.2: per joint, the narrowed travel ``(lower, upper)`` (SI; ``None``: the
    robot file's). Only ever narrower than the robot file's (``check_against_model``)."""

    def device(self, name: str) -> DeviceConfig | None:
        return next((d for d in self.devices if d.name == name), None)

    def line_of(self, *path: str | int) -> int:
        """Line of the deepest existing value on ``path`` (1-based)."""
        for end in range(len(path), -1, -1):
            line = self.lines.get(tuple(path[:end]))
            if line is not None:
                return line
        return 1
