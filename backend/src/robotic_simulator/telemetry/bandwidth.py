"""The telemetry rate a link can sustain, and ``hw.telemetry_auto`` (Phase 7, P7-T23).

**Stub (P7-T1).** ``hw.telemetry_auto`` answers ``NOT_AVAILABLE`` until P7-T23
lands. The contract (docs/WEBSOCKET_API.md §8): from the link's baud, the
encoding (``v0`` or ``bin1``, DEVICE_PROTOCOL.md §8), the channels and the
streamed fields, the highest rate that keeps the link ≤ 50 % busy, set on
the device like ``hw.telemetry_rate`` (≤ its ``max_telemetry_hz``) and
answered by ``hw.telemetry_budget``; the same message is sent on its own when
frames are dropped.

``SessionHardware`` owns one ``TelemetryAuto`` (``hw.telemetry_auto``), routes
the request here and passes on every hardware event (``on_event``), a new
robot (``on_robot_loaded``) and the socket closing (``close``).
"""

from __future__ import annotations

from typing import TYPE_CHECKING

from pydantic import BaseModel

from robotic_simulator.session.robot_session import SessionError

if TYPE_CHECKING:
    from robotic_simulator.hardware.manager import HwEvent
    from robotic_simulator.session.hardware import SessionHardware

TASK = "P7-T23"
LINK_BUDGET = 0.5
"""The share of a link the automatic telemetry rate may use (Phase 5 decision 6)."""


class TelemetryAuto:
    """The automatic telemetry rate of one session's devices (P7-T23)."""

    def __init__(self, hw: SessionHardware) -> None:
        self.hw = hw

    async def handle(self, msg: BaseModel, re: str | None) -> list[BaseModel]:
        """One ``hw.telemetry_auto`` request; the replies to send."""
        raise SessionError(
            "NOT_AVAILABLE",
            f"'hw.telemetry_auto' isn't available in this version yet: it comes with {TASK}",
        )

    def on_event(self, event: HwEvent) -> None:
        """Every hardware event this session sees (frames, to notice drops)."""

    def on_robot_loaded(self) -> None:
        """A new robot was loaded."""

    async def close(self) -> None:
        """The socket closed."""
