"""``motion.*`` and ``program.*`` for one ``RobotSession`` (Phase 7, ADR-0030).

- ``motion.plan`` → ``motion.planned``: one joint or linear move from
  ``start`` (default: the last commanded pose), planned with ``motion/``,
  analysed (its charts; the CSV at ``/api/motion/last.csv``) and checked for
  collisions on the way. Nothing moves; allowed in both modes.
- ``program.check`` → ``program.checked``: the whole program from where the
  robot is, planned and checked for collisions; ``ok: false`` with the reason
  (and its segment) or the first contact.
- ``program.run`` → ``program.checked``, then ``state`` at 60 Hz,
  ``program.progress`` (≤ 10 Hz) and ``program.done``. Simulator only: in
  hardware mode ``SIM_ONLY`` (owner, ADR-0030). A program that can't be
  planned is refused (``BAD_MESSAGE`` with the reason, or ``OUT_OF_LIMITS``
  for a waypoint outside the limits), and so is one that collides
  (``COLLISION``, ``details: {pairs, t, segment}``), before anything moves.
  ``loop``: after the first pass (from where the robot was), every pass goes
  from the last waypoint back to the first; that second plan is checked too.
- ``program.stop`` → ``program.done`` (``reason: "stopped"``) at the current
  sample. Any other motion request, a new ``program.run``, a new robot or a
  change of mode ends the program the same way (``interrupt``, called by
  ``RobotSession`` before it handles that request).

A program for another robot or other joints is refused with ``BAD_MESSAGE``.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING

from pydantic import BaseModel

from robotic_simulator.api import schemas as s
from robotic_simulator.joints import SimulatedJoints
from robotic_simulator.motion import (
    LAST,
    Analysis,
    LinearFailure,
    PlanCollision,
    ProgramError,
    ProgramPlan,
    analyse,
    first_collision,
    joint_move,
    linear_move,
    plan_program,
)
from robotic_simulator.motion.analysis import CSV_URL

if TYPE_CHECKING:
    from robotic_simulator.session.robot_session import RobotSession

PROGRESS_PERIOD = 0.1
"""s between two ``program.progress`` messages (≤ 10 per second)."""


def analysis_json(a: Analysis) -> s.MotionAnalysisJson:
    return s.MotionAnalysisJson(
        duration=a.duration,
        path_length=a.path_length,
        peak_tool_speed=a.peak_tool_speed,
        peak_joint_speeds=a.peak_joint_speeds,
        series=[s.SeriesJson(name=x.name, unit=x.unit, t=x.t, y=x.y) for x in a.series],
        csv=CSV_URL,
    )


def _collision_json(hit: PlanCollision, segment: int | None = None) -> s.PlanCollisionJson:
    return s.PlanCollisionJson(
        pairs=[(p.a, p.b) for p in hit.pairs], t=round(hit.t, 4), segment=segment
    )


def _segments_json(program: ProgramPlan) -> list[s.ProgramSegmentJson]:
    return [
        s.ProgramSegmentJson(
            index=x.index, move=x.move, start=x.start, duration=x.duration, dwell=x.dwell
        )  # type: ignore[arg-type]
        for x in program.segments
    ]


@dataclass
class _Run:
    """A program playing."""

    passes: list[ProgramPlan]
    """The first pass and, with ``loop``, the pass every later cycle plays."""
    analyses: list[Analysis]
    source: SimulatedJoints
    playback: float
    loop: bool
    started: float
    """Session clock when the current pass started."""
    cycle: int = 0
    last_progress: float = -1.0

    @property
    def current(self) -> ProgramPlan:
        return self.passes[min(self.cycle, len(self.passes) - 1)]


class SessionMotion:
    """Plans and programs for one session; programs play in the simulator."""

    def __init__(self, session: RobotSession) -> None:
        self.session = session
        self._run: _Run | None = None
        self._events: list[BaseModel] = []

    # ---- requests ----------------------------------------------------------------------

    def handle(self, msg: BaseModel, re: str | None) -> list[BaseModel]:
        """One ``motion.*`` or ``program.*`` request; the replies to send."""
        match msg:
            case s.MotionPlan():
                return [self._plan(msg, re)]
            case s.ProgramCheck(program=program):
                checked, _ = self._check(program, re)
                return [checked]
            case s.ProgramRun():
                return self._start(msg, re)
            case s.ProgramStop():
                done = self.interrupt("stopped by program.stop", re=re)
                if done:
                    return [*done, *self.session._with_state([])]
                return [
                    s.ProgramDone(re=re, reason="stopped", t=0.0, message="no program is playing")
                ]
        raise AssertionError(f"not a motion request: {msg!r}")

    def _plan(self, msg: s.MotionPlan, re: str | None) -> s.MotionPlanned:
        from robotic_simulator.session.robot_session import RobotSession

        model, source = self.session._robot()
        q = RobotSession._joint_vector(model, msg.q)
        start = (
            RobotSession._joint_vector(model, msg.start)
            if msg.start is not None
            else source.read().q_cmd
        )
        ee = RobotSession._end_effector(model, msg.ee) if model.end_effectors else None
        if msg.move == "linear":
            plan = linear_move(model, start, q, ee, msg.speed, msg.profile)
        else:
            plan = joint_move(model, start, q, msg.speed, msg.profile)
        if isinstance(plan, LinearFailure):
            return s.MotionPlanned(
                re=re,
                ok=False,
                move=msg.move,
                profile=msg.profile,
                duration=0.0,
                reason=plan.reason,
                done=round(plan.done, 6),
            )
        analysis = analyse(model, plan, ee)
        LAST.set(analysis.csv)
        hit = first_collision(model, plan)
        return s.MotionPlanned(
            re=re,
            ok=True,
            move=msg.move,
            profile=msg.profile,
            duration=plan.duration,
            analysis=analysis_json(analysis),
            collision=None if hit is None else _collision_json(hit),
        )

    def _check(
        self, program: s.ProgramJson, re: str | None, loop: bool = False
    ) -> tuple[s.ProgramChecked, list[ProgramPlan]]:
        """The ``program.checked`` reply, and the planned passes (empty unless ``ok``)."""
        from robotic_simulator.session.robot_session import SessionError

        model, source = self.session._robot()
        try:
            first = plan_program(model, program, source.read().q_cmd)
        except ProgramError as exc:
            raise SessionError(
                "BAD_MESSAGE",
                str(exc),
                hint="Load a program made for this robot, or record a new one",
            ) from None
        if not first.ok:
            return s.ProgramChecked(
                re=re,
                ok=False,
                duration=0.0,
                segments=[],
                reason=first.reason,
                segment=first.segment,
            ), []
        passes = [first]
        if loop:
            again = plan_program(model, program, first.plan.end)  # type: ignore[union-attr]
            if not again.ok:  # pragma: no cover - the same moves from the same pose
                return s.ProgramChecked(
                    re=re,
                    ok=False,
                    duration=0.0,
                    segments=[],
                    reason=again.reason,
                    segment=again.segment,
                ), []
            passes.append(again)
        reply = s.ProgramChecked(
            re=re, ok=True, duration=first.duration, segments=_segments_json(first)
        )
        for p in passes:
            hit = first_collision(model, p.plan)  # type: ignore[arg-type]
            if hit is not None:
                reply.ok = False
                reply.collision = _collision_json(hit, p.segment_at(hit.t))
                return reply, []
        return reply, passes

    def _start(self, msg: s.ProgramRun, re: str | None) -> list[BaseModel]:
        from robotic_simulator.session.robot_session import SessionError

        if self.session.mode == "hardware":
            raise SessionError(
                "SIM_ONLY",
                "programs play in the simulator only; on hardware, move to one target at a time",
                hint="Switch to Simulate to play the program",
            )
        model, source = self.session._robot()
        checked, passes = self._check(msg.program, re, loop=msg.loop)
        if checked.collision is not None:
            c = checked.collision
            raise SessionError(
                "COLLISION",
                f"refused: the robot would collide {c.t:.2f} s into the program "
                f"(waypoint {(c.segment or 0) + 1}), so it didn't start",
                hint="Move the waypoint, add one to go around, or change the move type",
                details={"pairs": [list(p) for p in c.pairs], "t": c.t, "segment": c.segment},
            )
        if not checked.ok:
            code = (
                "OUT_OF_LIMITS" if "outside its limits" in (checked.reason or "") else "BAD_MESSAGE"
            )
            raise SessionError(
                code,
                f"the program can't be planned: {checked.reason}",
                hint="Fix that waypoint, or make the segment a joint move",
                details=[f"segment {checked.segment}"],
            )
        assert isinstance(source, SimulatedJoints)
        analyses = [analyse(model, p.plan, msg.program.ee) for p in passes]  # type: ignore[arg-type]
        now = self.session.clock()
        source.play(passes[0].plan, rate=msg.playback, t0=now)
        self._run = _Run(passes, analyses, source, msg.playback, msg.loop, now)
        return [checked, *self.session._with_state([])]

    # ---- playing ---------------------------------------------------------------------

    def interrupt(self, why: str, re: str | None = None) -> list[BaseModel]:
        """End the program playing (if any) at the current sample: its ``program.done``."""
        run = self._run
        if run is None:
            return []
        self._run = None
        t = min(run.current.duration, (self.session.clock() - run.started) * run.playback)
        if run.source.playing is run.current.plan:
            run.source.stop()
        return [s.ProgramDone(re=re, reason="stopped", t=round(t, 4), message=why)]

    def busy(self) -> bool:
        """A program is playing: the state stream keeps going (dwells too)."""
        return self._run is not None

    def events(self) -> list[BaseModel]:
        """Unsolicited messages since the last call (``program.progress``, ``program.done``)."""
        self._tick()
        out, self._events = self._events, []
        return out

    def _tick(self) -> None:
        run = self._run
        if run is None:
            return
        now = self.session.clock()
        current = run.current
        t = (now - run.started) * run.playback
        if self.session.source is not run.source or (
            t < current.duration and run.source.playing is not current.plan
        ):
            self._events += self.interrupt("stopped by another command")
            return
        if t >= current.duration:
            if run.loop:
                run.started += current.duration / run.playback
                run.cycle += 1
                nxt = run.current
                run.source.play(nxt.plan, rate=run.playback, t0=run.started)  # type: ignore[arg-type]
                t = (now - run.started) * run.playback
                current = nxt
            else:
                self._run = None
                analysis = run.analyses[min(run.cycle, len(run.analyses) - 1)]
                LAST.set(analysis.csv)
                self._events.append(
                    s.ProgramDone(
                        reason="finished",
                        t=round(current.duration, 4),
                        analysis=analysis_json(analysis),
                    )
                )
                return
        if now - run.last_progress >= PROGRESS_PERIOD:
            run.last_progress = now
            self._events.append(
                s.ProgramProgress(
                    t=round(t, 4),
                    segment=current.segment_at(t),
                    duration=current.duration,
                    cycle=run.cycle,
                )
            )
