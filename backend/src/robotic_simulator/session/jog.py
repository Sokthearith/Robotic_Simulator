"""``ik.jog``: move the tool by a small step (Phase 7, P7-T4).

**Stub (P7-T1).** Answers ``NOT_AVAILABLE`` until P7-T4 lands. The contract
(docs/WEBSOCKET_API.md §8): the target is the current TCP ⊕ the step
(``dxyz`` m, ``drpy`` rad) in the world or the tool frame, solved with the
session's IK and answered like ``ik.solve`` with ``apply``: ``ik.result``, then
``state``. In the simulator a short move; in hardware mode one target of at
most 5 mm and 5°, through the existing checks (``OUT_OF_LIMITS``,
``COLLISION``, the speed cap) before anything is sent.

``RobotSession`` routes ``ik.jog`` to ``jog(session, msg, re)``.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

from pydantic import BaseModel

if TYPE_CHECKING:
    from robotic_simulator.api import schemas as s
    from robotic_simulator.session.robot_session import RobotSession

TASK = "P7-T4"


def jog(session: RobotSession, msg: s.IkJog, re: str | None) -> list[BaseModel]:
    """The replies to one ``ik.jog``."""
    from robotic_simulator.session.robot_session import SessionError

    raise SessionError(
        "NOT_AVAILABLE", f"'ik.jog' isn't available in this version yet: it comes with {TASK}"
    )
