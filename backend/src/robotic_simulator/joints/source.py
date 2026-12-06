"""Where joint values come from: the one seam between simulation and hardware.

A session talks to exactly one ``JointStateSource``. ``SimulatedJoints``
(this phase) moves virtual joints; ``HardwareJoints`` (Phase 3) will send the
same commands to a device and report measured positions. Nothing above this
interface knows which one it has (docs/ARCHITECTURE.md, invariants).

Units are SI (rad, m, s). Joint vectors follow the model's ``joint_order``.
Time is passed in explicitly, so implementations stay deterministic and easy
to test.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Literal

SourceKind = Literal["simulated", "hardware"]


@dataclass(frozen=True)
class JointState:
    """A snapshot of the joints at time ``t`` (seconds, the source's clock)."""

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
    def command(self, q: tuple[float, ...], now: float) -> tuple[float, ...]:
        """Start moving towards ``q``. Returns the command actually accepted.

        Simulation clamps to the joint limits; hardware (Phase 3) rejects
        out-of-limit commands instead (docs/SAFETY.md).
        """

    @abstractmethod
    def state(self, now: float) -> JointState:
        """The joint state at ``now``."""

    @abstractmethod
    def stop(self, now: float) -> None:
        """Stop where the joints are now: the command becomes the current position."""
