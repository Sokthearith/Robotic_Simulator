"""Unit strings in robot files: ``"90deg"``, ``"150mm"``, ``"180deg/s"``.

Bare numbers are SI (metres, radians, seconds; ADR-0002). A string with a unit
suffix is converted to SI on load. Each value has a *kind* (length, angle, ...)
so that a millimetre value given for a revolute joint is reported as a mistake
instead of being silently misread.
"""

from __future__ import annotations

import math
import re
from enum import Enum


class Kind(Enum):
    LENGTH = "length"
    ANGLE = "angle"
    LINEAR_VELOCITY = "linear velocity"
    ANGULAR_VELOCITY = "angular velocity"
    LINEAR_ACCELERATION = "linear acceleration"
    ANGULAR_ACCELERATION = "angular acceleration"


_DEG = math.pi / 180.0

# Suffix -> (kind, factor to SI).
UNITS: dict[str, tuple[Kind, float]] = {
    "m": (Kind.LENGTH, 1.0),
    "cm": (Kind.LENGTH, 0.01),
    "mm": (Kind.LENGTH, 0.001),
    "rad": (Kind.ANGLE, 1.0),
    "deg": (Kind.ANGLE, _DEG),
    "m/s": (Kind.LINEAR_VELOCITY, 1.0),
    "mm/s": (Kind.LINEAR_VELOCITY, 0.001),
    "rad/s": (Kind.ANGULAR_VELOCITY, 1.0),
    "deg/s": (Kind.ANGULAR_VELOCITY, _DEG),
    "m/s^2": (Kind.LINEAR_ACCELERATION, 1.0),
    "mm/s^2": (Kind.LINEAR_ACCELERATION, 0.001),
    "rad/s^2": (Kind.ANGULAR_ACCELERATION, 1.0),
    "deg/s^2": (Kind.ANGULAR_ACCELERATION, _DEG),
}

EXAMPLES: dict[Kind, str] = {
    Kind.LENGTH: '0.15 or "150mm"',
    Kind.ANGLE: '1.57 or "90deg"',
    Kind.LINEAR_VELOCITY: '0.1 or "100mm/s"',
    Kind.ANGULAR_VELOCITY: '3.14 or "180deg/s"',
    Kind.LINEAR_ACCELERATION: '0.5 or "500mm/s^2"',
    Kind.ANGULAR_ACCELERATION: '12.6 or "720deg/s^2"',
}

_NUMBER = r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?"
_UNIT = "|".join(re.escape(u) for u in sorted(UNITS, key=len, reverse=True))
_QUANTITY = re.compile(rf"^\s*({_NUMBER})\s*({_UNIT})?\s*$")

# For the JSON Schema: a number with an optional unit suffix of any kind.
QUANTITY_PATTERN = rf"^\s*{_NUMBER}\s*({_UNIT})?\s*$"


def unit_pattern(kind: Kind) -> str:
    """JSON Schema pattern for a quantity string of one kind."""
    units = "|".join(re.escape(u) for u, (k, _) in UNITS.items() if k is kind)
    return rf"^\s*{_NUMBER}\s*({units})?\s*$"


def _a(kind: Kind) -> str:
    return ("an " if kind.value[0] in "aeiou" else "a ") + kind.value


def parse_quantity(value: object, kind: Kind) -> float:
    """Return ``value`` in SI units. Raises ``ValueError`` with a beginner-friendly message."""
    if isinstance(value, bool):  # bool is an int in Python; never a quantity
        raise ValueError(f"expected {_a(kind)} like {EXAMPLES[kind]}, got {value!r}")
    if isinstance(value, int | float):
        number = float(value)
    elif isinstance(value, str):
        match = _QUANTITY.match(value)
        if not match:
            raise ValueError(
                f"{value!r} is not {_a(kind)}; write it like {EXAMPLES[kind]}"
                f" (known units: {', '.join(u for u, (k, _) in UNITS.items() if k is kind)})"
            )
        number_text, unit = match.groups()
        number = float(number_text)
        if unit:
            unit_kind, factor = UNITS[unit]
            if unit_kind is not kind:
                raise ValueError(
                    f"{value!r} is {_a(unit_kind)}, but {_a(kind)} is needed here,"
                    f" like {EXAMPLES[kind]}"
                )
            number *= factor
    else:
        raise ValueError(f"expected {_a(kind)} like {EXAMPLES[kind]}, got {value!r}")
    if not math.isfinite(number):
        raise ValueError(f"{value!r} is not a finite number")
    return number
