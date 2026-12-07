"""Joint ⇄ actuator conversion (docs/HARDWARE_ABSTRACTION.md §4).

The backend speaks in **joints** (radians, or metres for a prismatic joint).
A device speaks in **actuator** units on its channels (radians or metres at
the motor shaft, after the encoder settings the device was configured with).
This module is the only place that converts between the two::

    actuator = (joint + zero_offset) × direction × gear_ratio
    joint    = actuator / (direction × gear_ratio) − zero_offset

Everything here is pure: frozen values in, new values out, no global state.
SI units throughout (ADR-0002); unit strings are parsed by the loaders.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from typing import Literal, NamedTuple

Direction = Literal[1, -1]


def _finite(name: str, value: float) -> float:
    if isinstance(value, bool) or not isinstance(value, int | float):
        raise ValueError(f"{name} must be a number, got {value!r}")
    if not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number, got {value!r}")
    return float(value)


def _positive(name: str, value: float | None) -> float | None:
    if value is None:
        return None
    value = _finite(name, value)
    if value <= 0:
        raise ValueError(f"{name} must be greater than 0, got {value!r}")
    return value


@dataclass(frozen=True)
class ActuatorLimits:
    """Limits on the actuator side, as ``CONFIGURE_JOINT`` sends them.

    ``vel`` and ``acc`` are ``None`` when the joint gave none.
    """

    min: float
    max: float
    vel: float | None = None
    acc: float | None = None


@dataclass(frozen=True)
class JointMapping:
    """How one joint drives one actuator.

    ``gear_ratio``: actuator turns per joint turn (metres per metre for a
    prismatic joint); finite and not 0. A negative ratio reverses, like
    ``direction: -1``. ``direction``: 1 or -1. ``zero_offset``: joint units
    (rad or m), added to the joint value before the gear.
    """

    gear_ratio: float = 1.0
    direction: Direction = 1
    zero_offset: float = 0.0

    def __post_init__(self) -> None:
        gear = _finite("gear_ratio", self.gear_ratio)
        if gear == 0:
            raise ValueError("gear_ratio can't be 0")
        if isinstance(self.direction, bool) or self.direction not in (1, -1):
            raise ValueError(f"direction must be 1 or -1, got {self.direction!r}")
        object.__setattr__(self, "gear_ratio", gear)
        object.__setattr__(self, "direction", int(self.direction))
        object.__setattr__(self, "zero_offset", _finite("zero_offset", self.zero_offset))

    @property
    def scale(self) -> float:
        """``direction × gear_ratio``: actuator units per joint unit (signed)."""
        return self.direction * self.gear_ratio

    # -- positions ------------------------------------------------------------
    def to_actuator(self, q: float) -> float:
        """Joint position (rad or m) → actuator position."""
        return (q + self.zero_offset) * self.scale

    def to_joint(self, a: float) -> float:
        """Actuator position → joint position (rad or m)."""
        return a / self.scale - self.zero_offset

    # -- velocities (and accelerations: same scale, no offset) -----------------
    def velocity_to_actuator(self, qd: float) -> float:
        """Joint velocity → actuator velocity (signed: the offset doesn't apply)."""
        return qd * self.scale

    def velocity_to_joint(self, ad: float) -> float:
        """Actuator velocity → joint velocity."""
        return ad / self.scale

    # -- limits ---------------------------------------------------------------
    def limits_to_actuator(
        self,
        lower: float,
        upper: float,
        velocity: float | None = None,
        acceleration: float | None = None,
    ) -> ActuatorLimits:
        """Joint limits → actuator limits.

        A negative ``scale`` swaps the ends (the joint's ``lower`` becomes the
        actuator's ``max``). Velocity and acceleration are magnitudes: they
        scale by ``|gear_ratio|``.
        """
        lower, upper = _finite("lower", lower), _finite("upper", upper)
        if lower > upper:
            raise ValueError(f"lower ({lower}) must not be above upper ({upper})")
        a, b = self.to_actuator(lower), self.to_actuator(upper)
        gear = abs(self.gear_ratio)
        vel = _positive("velocity", velocity)
        acc = _positive("acceleration", acceleration)
        return ActuatorLimits(
            min=min(a, b),
            max=max(a, b),
            vel=None if vel is None else vel * gear,
            acc=None if acc is None else acc * gear,
        )


class ChannelKey(NamedTuple):
    """One actuator channel on one device."""

    device: str
    channel: int


@dataclass(frozen=True)
class ChannelMapping:
    """One joint mapped to one device channel."""

    joint: str
    device: str
    channel: int
    mapping: JointMapping = JointMapping()

    @property
    def key(self) -> ChannelKey:
        return ChannelKey(self.device, self.channel)


@dataclass(frozen=True)
class RobotMapping:
    """The mapping of a whole robot: joint vectors ⇄ values per channel.

    ``joint_order`` is the robot's joint vector order (``RobotModel.joint_order``).
    ``channels`` holds one entry per mapped joint, in that order; joints not
    listed are unmapped. A joint can't be mapped twice, and a channel can't
    drive two joints.
    """

    joint_order: tuple[str, ...]
    channels: tuple[ChannelMapping, ...] = ()

    def __post_init__(self) -> None:
        order = {name: i for i, name in enumerate(self.joint_order)}
        if len(order) != len(self.joint_order):
            raise ValueError(f"joint_order names a joint twice: {list(self.joint_order)}")
        joints: dict[str, ChannelMapping] = {}
        keys: dict[ChannelKey, str] = {}
        for c in self.channels:
            if c.joint not in order:
                raise ValueError(f"'{c.joint}' is not in the joint order {list(self.joint_order)}")
            if c.joint in joints:
                raise ValueError(f"joint '{c.joint}' is mapped twice")
            if c.key in keys:
                raise ValueError(
                    f"channel {c.channel} of '{c.device}' drives both '{keys[c.key]}'"
                    f" and '{c.joint}'"
                )
            joints[c.joint] = c
            keys[c.key] = c.joint
        object.__setattr__(self, "joint_order", tuple(self.joint_order))
        object.__setattr__(
            self, "channels", tuple(sorted(self.channels, key=lambda c: order[c.joint]))
        )

    # -- lookup ---------------------------------------------------------------
    def for_joint(self, joint: str) -> ChannelMapping | None:
        return next((c for c in self.channels if c.joint == joint), None)

    def for_channel(self, device: str, channel: int) -> ChannelMapping | None:
        return next((c for c in self.channels if c.key == (device, channel)), None)

    @property
    def mapped(self) -> tuple[str, ...]:
        """Mapped joints, in joint order."""
        return tuple(c.joint for c in self.channels)

    @property
    def unmapped(self) -> tuple[str, ...]:
        """Joints with no channel, in joint order."""
        mapped = set(self.mapped)
        return tuple(j for j in self.joint_order if j not in mapped)

    @property
    def devices(self) -> tuple[str, ...]:
        """Devices used by the mapping, in order of first use."""
        return tuple(dict.fromkeys(c.device for c in self.channels))

    # -- joint vector → channels ---------------------------------------------
    def _index(self, values: Sequence[float], what: str) -> dict[str, float]:
        if len(values) != len(self.joint_order):
            raise ValueError(
                f"{what} has {len(values)} values; the robot has {len(self.joint_order)} joints"
            )
        return dict(zip(self.joint_order, values, strict=True))

    def positions_to_actuators(self, q: Sequence[float]) -> dict[ChannelKey, float]:
        """Joint positions (joint order) → actuator position per mapped channel."""
        by_joint = self._index(q, "q")
        return {c.key: c.mapping.to_actuator(by_joint[c.joint]) for c in self.channels}

    def velocities_to_actuators(self, qd: Sequence[float]) -> dict[ChannelKey, float]:
        """Joint velocities (joint order) → actuator velocity per mapped channel."""
        by_joint = self._index(qd, "qd")
        return {c.key: c.mapping.velocity_to_actuator(by_joint[c.joint]) for c in self.channels}

    def limits_to_actuators(
        self,
        lower: Sequence[float],
        upper: Sequence[float],
        velocity: Sequence[float | None] | None = None,
        acceleration: Sequence[float | None] | None = None,
    ) -> dict[ChannelKey, ActuatorLimits]:
        """Joint limits (each in joint order) → actuator limits per mapped channel."""
        n = len(self.joint_order)
        lo, hi = self._index(lower, "lower"), self._index(upper, "upper")
        vel = self._index(velocity if velocity is not None else [None] * n, "velocity")
        acc = self._index(acceleration if acceleration is not None else [None] * n, "acceleration")
        return {
            c.key: c.mapping.limits_to_actuator(
                lo[c.joint], hi[c.joint], vel[c.joint], acc[c.joint]
            )
            for c in self.channels
        }

    # -- channels → joint vector ---------------------------------------------
    def _to_joints(
        self,
        values: Mapping[tuple[str, int], float],
        fallback: Sequence[float] | None,
        convert: Callable[[JointMapping, float], float],
    ) -> tuple[float, ...]:
        n = len(self.joint_order)
        if fallback is not None and len(fallback) != n:
            raise ValueError(f"fallback has {len(fallback)} values; the robot has {n} joints")
        out: list[float | None] = list(fallback) if fallback is not None else [None] * n
        index = {name: i for i, name in enumerate(self.joint_order)}
        for c in self.channels:
            value = values.get(c.key)
            if value is not None:
                out[index[c.joint]] = convert(c.mapping, value)
        missing = [j for j, v in zip(self.joint_order, out, strict=True) if v is None]
        if missing:
            raise ValueError(f"no value for joint(s) {missing} (unmapped, or no reading)")
        return tuple(v for v in out if v is not None)

    def positions_to_joints(
        self,
        actuator: Mapping[tuple[str, int], float],
        fallback: Sequence[float] | None = None,
    ) -> tuple[float, ...]:
        """Actuator positions per channel → joint positions (joint order).

        A joint that is unmapped, or whose channel has no value, takes its
        ``fallback`` value; without ``fallback`` that is an error.
        """
        return self._to_joints(actuator, fallback, JointMapping.to_joint)

    def velocities_to_joints(
        self,
        actuator: Mapping[tuple[str, int], float],
        fallback: Sequence[float] | None = None,
    ) -> tuple[float, ...]:
        """Actuator velocities per channel → joint velocities (joint order)."""
        return self._to_joints(actuator, fallback, JointMapping.velocity_to_joint)
