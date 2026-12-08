"""The motor lab's session requests: test patterns and the encoder compare
(Phase 7, ADR-0029, P7-T23).

**Stub (P7-T1).** Every request answers ``NOT_AVAILABLE`` until P7-T23 lands.
The contract (docs/WEBSOCKET_API.md §8):

- ``hw.pattern.start`` → ``hw.pattern {running: true}``, then an unsolicited
  ``hw.pattern {running: false, reason}`` when it ends; ``hw.pattern.stop`` →
  ``hw.pattern {running: false, reason: "stopped"}``. A pattern is generated
  in the backend, checked up front (limits, collisions over one period;
  on a device ≤ 15° (15 mm) and ≤ 25 % of the velocity limit), refused with
  ``BENCH_NOT_CONFIRMED`` on a device until ``hw.bench.confirm``
  (``hw.calibration.require_bench``), recorded while it runs, and stopped by
  STOP, a fault, a disconnect or the tab closing;
- ``analysis.encoders`` → ``analysis.encoder_compare``.

``SessionHardware`` owns one ``SessionPatterns`` (``hw.lab``), routes the
requests here and passes on every hardware event (``on_event``), a new robot
(``on_robot_loaded``) and the socket closing (``close``), so P7-T23 never
needs ``session/hardware.py``.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

from pydantic import BaseModel

from robotic_simulator.session.robot_session import SessionError

if TYPE_CHECKING:
    from robotic_simulator.hardware.manager import HwEvent
    from robotic_simulator.session.hardware import SessionHardware

TASK = "P7-T23"


class SessionPatterns:
    """Test patterns and the encoder compare for one session (P7-T23)."""

    def __init__(self, hw: SessionHardware) -> None:
        self.hw = hw

    async def handle(self, msg: BaseModel, re: str | None) -> list[BaseModel]:
        """One ``hw.pattern.*`` or ``analysis.encoders`` request; the replies to send."""
        kind = getattr(msg, "type", "?")
        raise SessionError(
            "NOT_AVAILABLE",
            f"'{kind}' isn't available in this version yet: it comes with {TASK}",
        )

    def on_event(self, event: HwEvent) -> None:
        """Every hardware event this session sees (a STOP, fault or disconnect ends a pattern)."""

    def on_robot_loaded(self) -> None:
        """A new robot was loaded."""

    async def close(self) -> None:
        """The socket closed: end a running pattern (the manager STOPs the devices)."""
