"""Where joint values come from: the one seam between simulation and hardware.

A session talks to exactly one ``JointStateSource``. ``SimulatedJoints``
(this phase) moves virtual joints; ``HardwareJoints`` (Phase 3) will send the
same commands to a device and report measured positions. Nothing above this
interface knows which one it has (docs/ARCHITECTURE.md, invariants).

Units are SI (rad, m, s). Joint vectors follow the model's ``joint_order``.
The interface is the one sketched in docs/HARDWARE_ABSTRACTION.md §2.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Literal

SourceKind = Literal["simulated", "hardware"]


@dataclass(frozen=True)
class JointState:
    """A snapshot of the joints at time ``t`` (seconds, on the source's clock)."""

    t: float
    q: tuple[float, ...]
    """Current position: simulated, or measured on hardware."""
    qd: tuple[float, ...]
    """Current velocity."""
    q_cmd: tuple[float, ...]
    """The position the joints were last commanded to reach."""

    @property
    def moving(self) -> bool:
        return any(v != 0.0 for v in self.qd)


class JointStateSource(ABC):
    """Accepts joint commands and reports joint state."""

    kind: SourceKind

    @abstractmethod
    def command(
        self, q: Sequence[float], qd_max: Sequence[float] | None = None
    ) -> tuple[float, ...]:
        """Start moving towards ``q``; returns the command actually accepted.

        ``qd_max`` optionally caps each joint's speed below its limit (e.g. the
        25 % first-motion cap in docs/SAFETY.md). Simulation clamps ``q`` to
        the joint limits; hardware (Phase 3) rejects out-of-limit commands.
        Raises ``ValueError`` for a vector of the wrong length.
        """

    @abstractmethod
    def read(self) -> JointState:
        """The latest joint state."""

    @abstractmethod
    def stop(self) -> None:
        """Stop where the joints are now: the command becomes the current position."""
