"""``ik.jog``: move the tool by a small step (Phase 7, ADR-0030).

The target is the tool's pose at the last commanded joints (``q_cmd``) moved
by ``dxyz`` (m) and turned by ``drpy`` (rad, fixed-axis roll-pitch-yaw), in
the world frame or the tool's own frame, solved with the session's IK seeded
at ``q_cmd``. The answer is like ``ik.solve`` with ``apply``: ``ik.result``,
then ``state``. The robot moves only when IK reaches the target (``ok``): a
jog never goes somewhere else instead.

- ``drpy`` needs ``ik.orientation: full`` (else ``BAD_MESSAGE``, like ``target.rpy``).
- Simulator: a short move (``joints.command``'s straight line).
- Hardware: one target of at most 5 mm and 5° (``BAD_MESSAGE`` above), motors
  enabled, then ``RobotSession._move``'s checks before anything is sent: the
  limits (``OUT_OF_LIMITS``), the collision checks (``COLLISION``) and the
  speed cap.
"""

from __future__ import annotations

import math
from typing import TYPE_CHECKING

import numpy as np
from pydantic import BaseModel

from robotic_simulator.kinematics.ik import rotation_from_rpy
from robotic_simulator.motion.plan import rpy_from_rotation

if TYPE_CHECKING:
    from robotic_simulator.api import schemas as s
    from robotic_simulator.session.robot_session import RobotSession

HARDWARE_STEP_M = 0.005
"""Hardware: the largest jog step, m (the length of ``dxyz``)."""
HARDWARE_TURN_RAD = math.radians(5.0)
"""Hardware: the largest jog turn, rad (the length of ``drpy``)."""
_SLACK = 1e-6


def jog(session: RobotSession, msg: s.IkJog, re: str | None) -> list[BaseModel]:
    """The replies to one ``ik.jog``."""
    from robotic_simulator.session.robot_session import SessionError

    model, source = session._robot()
    session._motion_allowed("ik.jog")
    ee = session._end_effector(model, msg.ee)
    step = np.array(msg.dxyz, dtype=float)
    turn = np.array(msg.drpy, dtype=float)
    if np.any(turn != 0.0) and model.ik.orientation != "full":
        raise SessionError(
            "BAD_MESSAGE",
            f"'{model.name}' solves IK with orientation '{model.ik.orientation}', "
            "so a jog can't turn the tool (drpy)",
            hint="Jog dxyz only, or set ik.orientation: full in the robot file",
        )
    if session.mode == "hardware" and (
        np.linalg.norm(step) > HARDWARE_STEP_M * (1 + _SLACK)
        or np.linalg.norm(turn) > HARDWARE_TURN_RAD * (1 + _SLACK)
    ):
        raise SessionError(
            "BAD_MESSAGE",
            "on hardware a jog moves the tool by at most 5 mm and turns it by at most 5°",
            hint="Use smaller steps",
        )
    seed = source.read().q_cmd
    pose = np.array(session._kin.poses(model, seed).ee[ee], dtype=float).reshape(4, 4)
    rotation = pose[:3, :3]
    turned = rotation_from_rpy(turn)
    if msg.frame == "tool":
        xyz = pose[:3, 3] + rotation @ step
        wanted = rotation @ turned
    else:
        xyz = pose[:3, 3] + step
        wanted = turned @ rotation
    rpy = rpy_from_rotation(wanted) if model.ik.orientation == "full" else None
    target = (float(xyz[0]), float(xyz[1]), float(xyz[2]))
    res = session._kin.solve_ik(model, target, seed, ee, rpy)
    reply = session._ik_reply(re, ee, res)
    if res.ok:
        session._move(res.q)
    return session._with_state([reply])
