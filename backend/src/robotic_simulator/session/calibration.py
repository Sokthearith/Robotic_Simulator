"""The calibration wizard's requests and the bench confirmation (Phase 7, ADR-0029).

**Stub (P7-T1).** Every request answers ``NOT_AVAILABLE`` until P7-T25 lands.
The contract (docs/WEBSOCKET_API.md §8):

- ``hw.bench.confirm`` → ``hw.bench {confirmed: true}``; the confirmation is
  cleared (an unsolicited ``hw.bench {confirmed: false, reason}``) after a
  reconnect, a fault or a new robot (SAFETY.md rule 11, text in
  docs/PLAN-phase-7.md);
- ``hw.calib.<step>`` → ``hw.calib.progress`` while it works, then
  ``hw.calib.result``; ``hw.calib.save`` → ``hw.profile_saved``.

``require_bench()`` is the check every bench motion makes first (calibration
moves, automatic tuning, the motor lab's patterns, P7-T23):
``BENCH_NOT_CONFIRMED`` until the user has confirmed. Nothing is ever
confirmed by this stub, so bench motions stay refused until P7-T25.

``SessionHardware`` owns one ``SessionCalibration`` (``hw.calibration``), routes
the requests here, and passes on every hardware event (``on_event``), a new
robot (``on_robot_loaded``) and the socket closing (``close``), so P7-T25
never needs ``session/hardware.py``.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

from pydantic import BaseModel

from robotic_simulator.session.robot_session import SessionError

if TYPE_CHECKING:
    from robotic_simulator.hardware.manager import HwEvent
    from robotic_simulator.session.hardware import SessionHardware

TASK = "P7-T25"


class SessionCalibration:
    """Bench confirmation and calibration steps for one session (P7-T25)."""

    def __init__(self, hw: SessionHardware) -> None:
        self.hw = hw

    @property
    def bench_confirmed(self) -> bool:
        """The user confirmed motors on the bench and the E-stop in reach (this session)."""
        return False

    def require_bench(self, what: str) -> None:
        """Raise ``BENCH_NOT_CONFIRMED`` unless the bench confirmation holds.
        ``what`` names the motion in the message (``"a test pattern"``)."""
        if not self.bench_confirmed:
            raise SessionError(
                "BENCH_NOT_CONFIRMED",
                f"{what} needs the bench confirmation first",
                hint="Confirm that the motors are on the bench and the E-stop is in reach"
                " (hw.bench.confirm)",
            )

    async def handle(self, msg: BaseModel, re: str | None) -> list[BaseModel]:
        """One ``hw.bench.confirm`` or ``hw.calib.*`` request; the replies to send."""
        kind = getattr(msg, "type", "?")
        raise SessionError(
            "NOT_AVAILABLE",
            f"'{kind}' isn't available in this version yet: it comes with {TASK}",
        )

    def on_event(self, event: HwEvent) -> None:
        """Every hardware event this session sees (telemetry, faults, STOP, devices)."""

    def on_robot_loaded(self) -> None:
        """A new robot was loaded (the bench confirmation is asked again)."""

    async def close(self) -> None:
        """The socket closed: end whatever runs (the manager STOPs the devices)."""
