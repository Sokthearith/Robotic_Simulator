"""One ``RobotSession`` per WebSocket connection (docs/ARCHITECTURE.md §5).

A session holds everything that v4 kept in global engines: the loaded model,
the mode and the joint-state source. Two browser tabs get two sessions and
can't disturb each other. Kinematics stays pure (``Kinematics``).

``handle`` takes one validated client message and returns the messages to
send back, in order. It never touches the network, so it can be tested
without a server; ``api/ws.py`` does the transport and the state stream.
"""

from __future__ import annotations

import time
import uuid
from collections.abc import Callable, Sequence

from pydantic import BaseModel

from robotic_simulator.api import schemas as s
from robotic_simulator.joints import JointStateSource, SimulatedJoints
from robotic_simulator.model import RobotCatalog, RobotDescriptionError, RobotModel
from robotic_simulator.model.loader import did_you_mean
from robotic_simulator.session.kinematics import (
    DefaultKinematics,
    Kinematics,
    KinematicsUnavailable,
)


class SessionError(Exception):
    """A request the session refuses; sent to the client as an ``error`` message."""

    def __init__(
        self,
        code: s.ErrorCode,
        message: str,
        hint: str | None = None,
        details: list[str] | None = None,
    ) -> None:
        super().__init__(message)
        self.code: s.ErrorCode = code
        self.message = message
        self.hint = hint
        self.details = details

    def to_message(self, re: str | None) -> s.ErrorMessage:
        return s.ErrorMessage(
            re=re, code=self.code, message=self.message, hint=self.hint, details=self.details
        )


class RobotSession:
    def __init__(
        self,
        catalog: RobotCatalog,
        kinematics: Kinematics | None = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.id = uuid.uuid4().hex
        self.mode: s.Mode = "simulation"
        self.model: RobotModel | None = None
        self.source: JointStateSource | None = None
        self._catalog = catalog
        self._kin: Kinematics = kinematics or DefaultKinematics()
        self._clock = clock
        self._t0 = clock()

    # ---- time and state ----------------------------------------------------

    def now(self) -> float:
        """Seconds since the session started."""
        return self._clock() - self._t0

    @property
    def moving(self) -> bool:
        return self.source is not None and self.source.state(self.now()).moving

    def state(self) -> s.State | None:
        """The current state message, or ``None`` before a robot is loaded."""
        if self.model is None or self.source is None:
            return None
        js = self.source.state(self.now())
        try:
            ee = self._kin.poses(self.model, js.q).ee_positions()
        except KinematicsUnavailable:
            ee = {}
        return s.State(
            t=js.t,
            mode=self.mode,
            source=self.source.kind,
            q=list(js.q),
            qd=list(js.qd),
            q_cmd=list(js.q_cmd),
            ee=ee,
        )

    # ---- messages ------------------------------------------------------------

    def handle(self, msg: BaseModel) -> list[BaseModel]:
        """Process one client message; return the replies (and state) to send."""
        re = getattr(msg, "id", None)
        try:
            return self._dispatch(msg, re)
        except SessionError as err:
            return [err.to_message(re)]
        except KinematicsUnavailable as exc:
            return [SessionError("IK_UNAVAILABLE", str(exc)).to_message(re)]

    def _dispatch(self, msg: BaseModel, re: str | None) -> list[BaseModel]:
        match msg:
            case s.SessionHello():
                return [
                    s.SessionWelcome(
                        re=re, session_id=self.id, api_versions=list(s.SUPPORTED_API_VERSIONS)
                    )
                ]
            case s.SessionLoadRobot(name=name):
                return self._load_robot(name, re)
            case s.SessionSetMode(mode=mode):
                if mode == "hardware":
                    raise SessionError(
                        "HW_NOT_CONNECTED",
                        "hardware mode needs a connected device",
                        hint="Hardware support arrives in Phase 2-3; use simulation mode",
                    )
                self.mode = mode
                return [s.SessionMode(re=re, mode=self.mode)]
            case s.JointsCommand(q=q):
                model, source = self._robot()
                source.command(self._joint_vector(model, q), self.now())
                return self._with_state([])
            case s.JointsHome():
                model, source = self._robot()
                source.command(tuple(model.home), self.now())
                return self._with_state([])
            case s.IkSolve():
                return self._solve_ik(msg, re)
            case s.FkCompute(q=q):
                model, _ = self._robot()
                poses = self._kin.poses(model, self._joint_vector(model, q))
                return [s.FkResultMessage(re=re, links=poses.links, ee=poses.ee)]
        raise SessionError("BAD_MESSAGE", f"unhandled message type {type(msg).__name__}")

    def _load_robot(self, name: str, re: str | None) -> list[BaseModel]:
        try:
            model = self._catalog.load(name)
        except KeyError:
            names = self._catalog.names()
            raise SessionError(
                "ROBOT_NOT_FOUND",
                f"no robot named '{name}'{did_you_mean(name, names)}",
                hint="Robot files live in robots/<name>.yaml",
                details=names,
            ) from None
        except RobotDescriptionError as exc:
            raise SessionError(
                "ROBOT_INVALID",
                f"robot file '{name}' has {len(exc.problems)} problem(s)",
                hint="Fix the file and load it again; it is re-read on every load",
                details=[str(p) for p in exc.problems],
            ) from None
        self.model = model
        self.source = SimulatedJoints(model, self.now())
        loaded = s.SessionRobotLoaded(
            re=re,
            name=model.name,
            joint_order=list(model.joint_order),
            home=list(model.home),
            end_effectors=[e.name for e in model.end_effectors],
        )
        return self._with_state([loaded])

    def _solve_ik(self, msg: s.IkSolve, re: str | None) -> list[BaseModel]:
        model, source = self._robot()
        if msg.target.rpy is not None:
            raise SessionError(
                "BAD_MESSAGE",
                "orientation targets (target.rpy) are not supported yet",
                hint="Leave out rpy; the robot file's ik.orientation sets the tool orientation",
            )
        ee = self._end_effector(model, msg.ee)
        seed = source.state(self.now()).q_cmd
        res = self._kin.solve_ik(model, msg.target.xyz, seed, ee)
        reply = s.IkResultMessage(
            re=re,
            ok=res.ok,
            ee=ee,
            q=list(res.q),
            requested=res.requested,
            target=res.target,
            clamped=res.clamped,
            error_m=res.error_m,
            tilt_rad=res.tilt_rad,
            iterations=res.iterations,
            solver=res.solver,
            ms=res.ms,
        )
        if not msg.apply:
            return [reply]
        # Like v4, an unreachable target still moves the robot to the closest pose.
        source.command(tuple(res.q), self.now())
        return self._with_state([reply])

    # ---- helpers ---------------------------------------------------------------

    def _robot(self) -> tuple[RobotModel, JointStateSource]:
        if self.model is None or self.source is None:
            raise SessionError(
                "NO_ROBOT", "no robot loaded", hint="Send session.load_robot {name} first"
            )
        return self.model, self.source

    @staticmethod
    def _joint_vector(model: RobotModel, q: Sequence[float]) -> tuple[float, ...]:
        n = len(model.joint_order)
        if len(q) != n:
            raise SessionError(
                "BAD_MESSAGE",
                f"'{model.name}' has {n} moving joints, but q has {len(q)} values",
                hint=f"Joint order: {', '.join(model.joint_order)}",
            )
        return tuple(q)

    @staticmethod
    def _end_effector(model: RobotModel, name: str | None) -> str:
        names = [e.name for e in model.end_effectors]
        if not names:
            raise SessionError("BAD_MESSAGE", f"'{model.name}' has no end effectors")
        if name is None:
            return names[0]
        if name not in names:
            raise SessionError(
                "BAD_MESSAGE",
                f"no end effector '{name}'{did_you_mean(name, names)}",
                details=names,
            )
        return name

    def _with_state(self, replies: list[BaseModel]) -> list[BaseModel]:
        state = self.state()
        return [*replies, state] if state is not None else replies
