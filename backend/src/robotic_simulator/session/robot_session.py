"""One ``RobotSession`` per WebSocket connection (docs/ARCHITECTURE.md §5).

A session holds everything that v4 kept in global engines: the loaded model,
the mode and the joint-state source. Two browser tabs get two sessions and
can't disturb each other. Kinematics stays pure (``Kinematics``).

``handle`` takes one validated client message and returns the messages to
send back, in order. It never touches the network, so it can be tested
without a server; ``api/ws.py`` does the transport and the state stream.

Every ``state`` carries the backend interference check at ``q``
(``collision.check``, SAFETY.md rule 7). Hardware mode needs a connected
device the session controls (``hardware_check``, set by ``api/ws.py`` from
``session/hardware.py``).

**Motion in hardware mode** (Phase 3). ``session/hardware.py`` builds the
``HardwareJoints`` at ``hw.enable`` and hands them over with
``use_hardware``; from then on ``joints.command``, ``joints.home``,
``ik.solve`` (with ``apply``) and ``hw.jog`` move the hardware. Every target
is checked here before anything is sent: the joint limits (``OUT_OF_LIMITS``),
the interference check at the target (``COLLISION``, SAFETY.md rule 7) and,
since Phase 4, along the way there (``COLLISION`` with ``details``
``{"pairs": [[a, b], ...], "at": <fraction>}``, the fraction of the move
*time*; WEBSOCKET_API.md §6). Each joint's speed is
capped at ``speed`` × its velocity limit (``speed`` is 25 % after every
enable, rule 9), and the moves are **synchronized** (``synchronized_speeds``):
the slowest joint runs at its cap and every other joint gets the lower
``vel_max`` that makes it arrive at the same time. The way there is the
motion those speeds give from the last accepted command (``q_cmd``): every
joint on its own trapezoid at its ``limits.acceleration``
(``collision.trajectory_samples``), which bends off the straight joint-space
line while the joints speed up and slow down, by up to ~16° at full speed.
Contacts the arm is already in at ``q_cmd`` don't refuse a move out of them.
Before enable, and after ``hw.disable`` or a fault, motion answers
``HW_NOT_READY``.
"""

from __future__ import annotations

import math
import time
import uuid
from collections.abc import Callable, Sequence
from typing import Any

from pydantic import BaseModel

from robotic_simulator.api import schemas as s
from robotic_simulator.collision import (
    CollisionReport,
    first_collision_along,
    move_time,
    trajectory_samples,
)
from robotic_simulator.collision import check as check_collision
from robotic_simulator.joints import (
    DEFAULT_VELOCITY,
    HardwareJoints,
    HardwareJointsClosed,
    JointStateSource,
    LimitViolation,
    OutOfLimits,
    SimulatedJoints,
)
from robotic_simulator.joints.hardware import check_command
from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.model import RobotCatalog, RobotDescriptionError, RobotModel
from robotic_simulator.model.loader import did_you_mean
from robotic_simulator.model.robot import Joint
from robotic_simulator.session import jog as session_jog
from robotic_simulator.session.kinematics import (
    DefaultKinematics,
    Kinematics,
    KinematicsUnavailable,
)
from robotic_simulator.session.motion import SessionMotion

JOG_MAX_ANGLE = math.radians(5.0)
"""``hw.jog`` bound for revolute joints, rad."""
JOG_MAX_LENGTH = 0.005
"""``hw.jog`` bound for prismatic joints, m."""
_JOG_SLACK = 1e-6
"""Relative slack on the jog bound, so 5° written with a few decimals passes."""


def velocity_limit(joint: Joint) -> float:
    """The joint's velocity limit (rad/s or m/s), or the simulator's default without one."""
    if joint.limits.velocity is not None and joint.limits.velocity > 0:
        return joint.limits.velocity
    return DEFAULT_VELOCITY["linear" if joint.type == "prismatic" else "angular"]


def jog_limit(joint: Joint) -> float:
    """The largest ``hw.jog`` step of a joint: 5° (rad) or 5 mm (m)."""
    return JOG_MAX_LENGTH if joint.type == "prismatic" else JOG_MAX_ANGLE


def synchronized_speeds(
    delta: Sequence[float], caps: Sequence[float], accelerations: Sequence[float | None]
) -> list[float]:
    """Per-joint cruise speeds (``qd_max``) so that every joint arrives at the same time.

    ``delta`` is each joint's move, ``caps`` its speed cap (positive) and
    ``accelerations`` the acceleration its device ramps with (the robot
    file's ``limits.acceleration``; ``None``: instant). The slowest joint
    sets the move time ``T`` (``move_time`` at its cap) and keeps its cap;
    every other joint gets the speed whose trapezoid also takes ``T``: the
    smaller root of ``d/v + v/a = T``, ``v = 2d / (T + sqrt(T² - 4d/a))``,
    which is ``|Δq| / T`` without acceleration (``move_time`` lives with the
    trajectory model in ``collision.path``). No joint goes above its cap. A
    joint that doesn't move keeps its cap (``vel_max`` must be > 0 on the
    wire; it doesn't matter for a joint already at its target).
    """
    n = len(delta)
    if len(caps) != n or len(accelerations) != n:
        raise ValueError(f"expected {n} caps and accelerations")
    moving = [i for i, d in enumerate(delta) if d != 0.0]
    if not moving:
        return [float(c) for c in caps]
    t = max(move_time(delta[i], caps[i], accelerations[i]) for i in moving)
    speeds = [float(c) for c in caps]
    for i in moving:
        d, a = abs(delta[i]), accelerations[i]
        root = math.sqrt(max(0.0, t * t - (4.0 * d / a if a is not None else 0.0)))
        v = 2.0 * d / (t + root)
        if v > 0.0:  # an underflow keeps the cap: such a joint has nowhere to go
            speeds[i] = min(speeds[i], v)
    return speeds


class SessionError(Exception):
    """A request the session refuses; sent to the client as an ``error`` message."""

    def __init__(
        self,
        code: s.ErrorCode,
        message: str,
        hint: str | None = None,
        details: list[str] | dict[str, Any] | None = None,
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
        self.hardware_check: Callable[[], None] | None = None
        """Raises ``SessionError`` unless hardware mode may be used; None: never."""
        self.enabled = False
        """Hardware mode: the motors are enabled and motion goes to ``HardwareJoints``."""
        self.speed = s.SPEED_FIRST_MOTION
        """Hardware mode: the speed cap, a fraction of each joint's velocity limit."""
        self._collision: tuple[RobotModel, tuple[float, ...], CollisionReport] | None = None
        self.motion = SessionMotion(self)
        """``motion.*`` and ``program.*`` (Phase 7, ``session/motion.py``)."""

    @property
    def clock(self) -> Callable[[], float]:
        return self._clock

    # ---- the joint source in hardware mode -------------------------------------

    @property
    def hardware(self) -> HardwareJoints | None:
        """The hardware joint source, if the session has one (after ``hw.enable``)."""
        return self.source if isinstance(self.source, HardwareJoints) else None

    def use_hardware(self, joints: HardwareJoints) -> None:
        """Move the hardware from now on: its motors were just enabled (``hw.enable``)."""
        self.source = joints
        self.enabled = True
        self.speed = s.SPEED_FIRST_MOTION  # SAFETY.md rule 9, after every enable

    def use_simulation(self) -> HardwareJoints | None:
        """Back to simulated joints at the last measured pose.

        Returns the hardware joints that were in use, if any: the caller
        closes them (``aclose``)."""
        hardware = self.hardware
        self.enabled = False
        if hardware is not None and self.model is not None:
            q = hardware.read().q
            self.source = SimulatedJoints(self.model, clock=self._clock, q0=q)
        return hardware

    # ---- state ----------------------------------------------------

    @property
    def moving(self) -> bool:
        return self.source is not None and self.source.read().moving

    def busy(self) -> bool:
        """A program plays (``session/motion.py``): ``api/ws.py`` keeps streaming
        ``state`` even while the joints rest (a dwell)."""
        return self.motion.busy()

    def drain_events(self) -> list[BaseModel]:
        """Unsolicited messages to send (``program.progress``, ``program.done``);
        ``api/ws.py`` asks with every streamed ``state``."""
        return self.motion.events()

    def state(self) -> s.State | None:
        """The current state message, or ``None`` before a robot is loaded."""
        if self.model is None or self.source is None:
            return None
        source = self.source
        js = source.read()
        ee = self._kin.poses(self.model, js.q).ee_positions()
        hardware_mode = self.mode == "hardware"
        return s.State(
            t=js.t - self._t0,
            mode=self.mode,
            source=source.kind,
            q=list(js.q),
            qd=list(js.qd),
            q_cmd=list(js.q_cmd),
            ee=ee,
            collision=self._collision_at(self.model, tuple(js.q)),
            enabled=self.enabled if hardware_mode else None,
            speed=self.speed if hardware_mode else None,
            stale=source.stale if isinstance(source, HardwareJoints) else None,
        )

    def _collision_at(self, model: RobotModel, q: tuple[float, ...]) -> s.CollisionState:
        cached = self._collision
        if cached is not None and cached[0] is model and cached[1] == q:
            report = cached[2]
        else:
            report = check_collision(model, forward_kinematics(model, q))
            self._collision = (model, q, report)
        return s.CollisionState(ok=report.ok, pairs=[(p.a, p.b) for p in report.pairs])

    # ---- messages ------------------------------------------------------------

    def handle(self, msg: BaseModel) -> list[BaseModel]:
        """Process one client message; return the replies (and state) to send.

        A request that moves the robot, loads a robot or changes the mode
        first ends a playing program (its ``program.done`` comes first)."""
        re = getattr(msg, "id", None)
        ended = (
            self.motion.interrupt(f"stopped by {getattr(msg, 'type', '?')}")
            if (_ends_a_program(msg, self.mode))
            else []
        )
        try:
            return [*ended, *self._dispatch(msg, re)]
        except SessionError as err:
            return [*ended, err.to_message(re)]
        except KinematicsUnavailable as exc:
            return [*ended, SessionError("IK_UNAVAILABLE", str(exc)).to_message(re)]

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
                    if self.hardware_check is None:
                        raise SessionError(
                            "HW_NOT_CONNECTED", "hardware isn't available in this server"
                        )
                    self.hardware_check()
                self.mode = mode
                # A state follows (with a robot): its mode, source and fields changed.
                return self._with_state([s.SessionMode(re=re, mode=self.mode)])
            case s.JointsCommand(q=q):
                model, _ = self._robot()
                self._move(self._joint_vector(model, q))
                return self._with_state([])
            case s.JointsHome():
                model, _ = self._robot()
                self._move(model.home)
                return self._with_state([])
            case s.HwJog(joint=joint, delta=delta):
                return self._jog(joint, delta, re)
            case s.IkSolve():
                return self._solve_ik(msg, re)
            case s.FkCompute(q=q):
                model, _ = self._robot()
                poses = self._kin.poses(model, self._joint_vector(model, q))
                return [s.FkResultMessage(re=re, links=poses.links, ee=poses.ee)]
            # Phase 7: motion and programs (session/motion.py), the tool jog (session/jog.py)
            case s.MotionPlan() | s.ProgramCheck() | s.ProgramRun() | s.ProgramStop():
                return self.motion.handle(msg, re)
            case s.IkJog():
                return session_jog.jog(self, msg, re)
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
        self.source = SimulatedJoints(model, clock=self._clock)
        self.enabled = False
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
        if msg.apply:
            self._motion_allowed("ik.solve with apply")
        if msg.target.rpy is not None and model.ik.orientation != "full":
            raise SessionError(
                "BAD_MESSAGE",
                f"'{model.name}' solves IK with orientation '{model.ik.orientation}', "
                "so target.rpy can't be used",
                hint="Leave out rpy, or set ik.orientation: full in the robot file",
            )
        ee = self._end_effector(model, msg.ee)
        seed = source.read().q_cmd
        res = self._kin.solve_ik(model, msg.target.xyz, seed, ee, msg.target.rpy)
        reply = self._ik_reply(re, ee, res)
        if not msg.apply:
            return [reply]
        # Like v4, an unreachable target still moves the robot to the closest pose
        # (on hardware too, once the limit and collision checks pass).
        self._move(res.q)
        return self._with_state([reply])

    @staticmethod
    def _ik_reply(re: str | None, ee: str, res: Any) -> s.IkResultMessage:
        """``ik.result`` for an ``IKResult`` (``ik.solve``, ``ik.jog``)."""
        return s.IkResultMessage(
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

    def _jog(self, joint: str, delta: float, re: str | None) -> list[BaseModel]:
        """``hw.jog``: hardware mode, motors enabled, one joint by at most 5° or 5 mm."""
        model, source = self._robot()
        if self.mode != "hardware":
            raise SessionError(
                "HW_NOT_READY",
                "hw.jog moves real hardware: switch to hardware mode first",
                hint="Use joints.command to move the robot on screen",
            )
        self._motion_allowed("hw.jog")
        names = list(model.joint_order)
        if joint not in names:
            raise SessionError(
                "BAD_MESSAGE",
                f"'{model.name}' has no moving joint '{joint}'{did_you_mean(joint, names)}",
                details=names,
            )
        j = model.joint(joint)
        if not abs(delta) <= jog_limit(j) * (1 + _JOG_SLACK):
            bound = "5 mm (0.005 m)" if j.type == "prismatic" else "5° (0.0873 rad)"
            raise SessionError(
                "BAD_MESSAGE",
                f"a jog moves a joint by at most {bound}; got {delta:.6g}",
                hint="Use joints.command for larger moves",
            )
        target = list(source.read().q_cmd)
        target[names.index(joint)] += delta
        self._move(target)
        state = self.state()
        assert state is not None
        state.re = re
        return [state]

    # ---- motion ----------------------------------------------------------------

    def _move(self, q: Sequence[float]) -> None:
        """Command ``q``: simulated (clamped), or on hardware once every check passed.

        Hardware, in order: motors enabled, the joint limits, the interference
        check at the target, then the speeds and the check along the predicted
        motion from ``q_cmd`` (rule 7), then send. The speeds: each joint's cap
        is ``speed`` × its velocity limit (rule 9), and ``synchronized_speeds``
        lowers every joint but the slowest so that all of them take the same
        time with the device's trapezoid (``limits.acceleration``). The device
        still ramps each joint at its own configured acceleration, which
        ``SET_POSITION`` can't change, so the path bends off the straight line
        while speeding up and slowing down (at most ~1.5° at the 25 %
        first-motion cap, ~16° at full speed on the articulated arm). So the
        check samples that motion in time (``trajectory_samples``), not the
        line. It starts from rest at ``q_cmd``: a new command during a move
        starts from wherever the device is, and that isn't modelled.
        """
        model, source = self._robot()
        if self.mode != "hardware":
            source.command(q)
            return
        self._motion_allowed("motion")
        hardware = self.hardware
        assert hardware is not None
        try:
            target, _ = check_command(model, q)
        except OutOfLimits as exc:
            raise SessionError(
                "OUT_OF_LIMITS",
                "refused: the target is outside the joint limits, so nothing was sent",
                hint="Choose a target inside the limits",
                details=[_violation(model, v) for v in exc.violations],
            ) from None
        except ValueError as exc:
            raise SessionError("BAD_MESSAGE", str(exc)) from None
        if hardware.measured_only:
            target = _pin_measured(model, hardware, target)
        report = check_collision(model, forward_kinematics(model, target))  # rule 7
        if not report.ok:
            raise SessionError(
                "COLLISION",
                "refused: the robot would collide at the target, so nothing was sent",
                hint="Choose a target where the robot clears itself and the floor",
                details=[f"{p.a} and {p.b}" for p in report.pairs],
            )
        # The way there (rule 7), from the last accepted command, as the
        # synchronized speeds will move it.
        start = hardware.read().q_cmd
        joints = model.moving_joints
        caps = [self.speed * velocity_limit(j) for j in joints]  # rule 9
        accelerations = [j.limits.acceleration for j in joints]
        qd_max = synchronized_speeds(
            [b - a for a, b in zip(start, target, strict=True)], caps, accelerations
        )
        way = trajectory_samples(model, start, target, qd_max, accelerations)
        hit = first_collision_along(model, way.q, way.at, ignore_start=True)
        if hit is not None:
            raise SessionError(
                "COLLISION",
                f"refused: the robot would collide {hit.at:.0%} of the way to the target, "
                "so nothing was sent",
                hint="Go around in smaller moves, lower the speed, or choose another target",
                details={"pairs": [[p.a, p.b] for p in hit.pairs], "at": round(hit.at, 4)},
            )
        try:
            hardware.command(target, qd_max)
        except HardwareJointsClosed as exc:
            raise SessionError("HW_NOT_CONNECTED", f"the hardware is gone: {exc}") from None

    def _motion_allowed(self, what: str) -> None:
        if self.mode == "hardware" and not (self.enabled and self.hardware is not None):
            raise SessionError(
                "HW_NOT_READY",
                f"{what} needs the motors enabled, so nothing was sent",
                hint="Enable the motors first (hw.enable), or switch to simulation mode",
            )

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


def _ends_a_program(msg: BaseModel, mode: s.Mode) -> bool:
    """Whether ``msg`` ends a playing program (another move, a new robot, a new mode)."""
    match msg:
        case (
            s.JointsCommand()
            | s.JointsHome()
            | s.IkJog()
            | s.HwJog()
            | s.ProgramRun()
            | s.SessionLoadRobot()
        ):
            return True
        case s.IkSolve(apply=apply):
            return apply
        case s.SessionSetMode(mode=new):
            return new != mode
    return False


def _violation(model: RobotModel, v: LimitViolation) -> str:
    """One limit violation, SI: ``"shoulder: 3.1 is outside [-2.61799, 2.61799] rad"``."""
    unit = "m" if model.joint(v.joint).type == "prismatic" else "rad"
    lower = "-inf" if v.lower is None else f"{v.lower:.6g}"
    upper = "inf" if v.upper is None else f"{v.upper:.6g}"
    return f"{v.joint}: {v.value:.6g} is outside [{lower}, {upper}] {unit}"


MEASURED_ONLY_TOL = math.radians(1.0)
"""How far (rad or m) a command may ask an encoder-only joint to move before it is refused."""


def _pin_measured(
    model: RobotModel, hardware: HardwareJoints, target: tuple[float, ...]
) -> tuple[float, ...]:
    """Encoder-only joints (ADR-0026) stay where they are measured: a command that
    leaves them there is sent with their measured value; one that would move
    one is refused, so nothing is checked against a pose the robot can't take."""
    measured = hardware.read().q
    out = list(target)
    for i, name in enumerate(model.joint_order):
        if name not in hardware.measured_only:
            continue
        if abs(target[i] - measured[i]) > MEASURED_ONLY_TOL:
            raise SessionError(
                "HW_NOT_READY",
                f"'{name}' has no motor (encoder only): it is measured, never moved, "
                "so nothing was sent",
                hint="Move it by hand, or choose a target that leaves it where it is",
                details=[name],
            )
        out[i] = measured[i]
    return tuple(out)
