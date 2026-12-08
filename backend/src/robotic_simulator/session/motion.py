"""``motion.*`` and ``program.*`` for one ``RobotSession`` (Phase 7, ADR-0030).

**Stub (P7-T1).** Every request answers ``NOT_AVAILABLE`` until P7-T3 lands.
The contract P7-T3 fills in (docs/WEBSOCKET_API.md §8):

- ``motion.plan`` → ``motion.planned`` (planning with ``motion/``, P7-T2);
- ``program.check`` → ``program.checked``; ``program.run`` → ``program.checked``,
  then ``program.progress`` (≤ 10 Hz) and ``program.done``; ``program.stop`` →
  ``program.done`` (``reason: "stopped"``);
- ``program.run`` in hardware mode → ``SIM_ONLY`` (owner decision (b));
- ``busy()`` keeps the state stream running while a program plays (dwells
  included) and ``events()`` hands ``api/ws.py`` the unsolicited messages to
  send; both are called with the connection's lock held, from the streamer.

``RobotSession`` owns one ``SessionMotion`` (``session.motion``) and routes the
requests here, so P7-T3 never needs ``api/ws.py``.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

from pydantic import BaseModel

if TYPE_CHECKING:
    from robotic_simulator.session.robot_session import RobotSession

TASK = "P7-T3"


class SessionMotion:
    """Plans and programs for one session (simulator playback: P7-T3)."""

    def __init__(self, session: RobotSession) -> None:
        self.session = session

    def handle(self, msg: BaseModel, re: str | None) -> list[BaseModel]:
        """One ``motion.*`` or ``program.*`` request; the replies to send."""
        from robotic_simulator.session.robot_session import SessionError

        kind = getattr(msg, "type", "?")
        raise SessionError(
            "NOT_AVAILABLE",
            f"'{kind}' isn't available in this version yet: it comes with {TASK}",
        )

    def busy(self) -> bool:
        """A program is playing: the state stream keeps going (dwells too)."""
        return False

    def events(self) -> list[BaseModel]:
        """Unsolicited messages since the last call (``program.progress``, ``program.done``)."""
        return []
