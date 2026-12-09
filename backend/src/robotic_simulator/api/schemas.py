"""WebSocket message types (docs/WEBSOCKET_API.md). The frontend mirror is
``frontend/src/api/messages.ts``; ``backend/tests/contract/ws_examples.json``
(with ``ws_examples.p5.json`` and ``ws_examples.p7.json``) holds one example of
every type, and both sides test against it.

Every message is one JSON object ``{"v": 1, "type": "<namespace.action>", ...}``.
Requests may carry an ``id``; the reply carries it back as ``re``.
Units are SI (m, rad, s); joint vectors follow the model's ``joint_order``.

Unknown fields are rejected (``extra="forbid"``) and so are NaN and infinity,
so a typo in a client shows up as a ``BAD_MESSAGE`` error, not as a silent
default.
"""

from __future__ import annotations

import ipaddress
import re
from typing import Annotated, Any, Literal, get_args

from pydantic import AfterValidator, BaseModel, ConfigDict, Field, TypeAdapter, model_validator

API_VERSION = 1
SUPPORTED_API_VERSIONS = (API_VERSION,)

Vec3 = tuple[float, float, float]
Mode = Literal["simulation", "hardware"]
ErrorCode = Literal[
    "BAD_MESSAGE",
    "UNSUPPORTED_VERSION",
    "NO_ROBOT",
    "ROBOT_NOT_FOUND",
    "ROBOT_INVALID",
    "IK_UNAVAILABLE",
    "OUT_OF_LIMITS",
    "COLLISION",
    "HW_NOT_CONNECTED",
    "HW_BUSY",
    "HW_FAULT",
    "HW_TIMEOUT",
    "HW_NOT_READY",
    "HW_NOT_HOMED",  # hw.enable: a mapped joint isn't homed (SAFETY.md rule 8)
    "NOT_SUPPORTED",  # the device can't do it (its CAPABILITIES); nothing was sent
    "NOT_AVAILABLE",  # not available yet (a request whose handler hasn't landed)
    "CONFIRM_NEEDED",  # hw.gains: a gain over 10x its current value; resend with confirm
    # Phase 7 (P7-T1): ADR-0030 and ADR-0029
    "SIM_ONLY",  # program.run (and other simulator-only requests) in hardware mode
    "BENCH_NOT_CONFIRMED",  # a bench motion before hw.bench.confirm (SAFETY.md rule 11)
    "INTERNAL_ERROR",
]


class _Message(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    v: Literal[1] = API_VERSION


class _Request(_Message):
    id: Annotated[str, Field(min_length=1, max_length=64)] | None = None


class _Reply(_Message):
    re: str | None = None


# ---- Client -> server ------------------------------------------------------


class SessionHello(_Request):
    type: Literal["session.hello"] = "session.hello"
    client: str
    version: str


class SessionLoadRobot(_Request):
    type: Literal["session.load_robot"] = "session.load_robot"
    name: str


class SessionSetMode(_Request):
    type: Literal["session.set_mode"] = "session.set_mode"
    mode: Mode


class JointsCommand(_Request):
    type: Literal["joints.command"] = "joints.command"
    q: list[float]


class JointsHome(_Request):
    type: Literal["joints.home"] = "joints.home"


class IkTarget(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    xyz: Vec3
    rpy: Vec3 | None = None
    """Tool orientation (fixed-axis roll, pitch, yaw), only for robots with
    ``ik.orientation: full``; otherwise ``BAD_MESSAGE``."""


class IkSolve(_Request):
    type: Literal["ik.solve"] = "ik.solve"
    ee: str | None = None
    """End effector name; the model's first one when absent."""
    target: IkTarget
    apply: bool = True
    """Also move the robot to the solution (a ``state`` message follows)."""


class FkCompute(_Request):
    type: Literal["fk.compute"] = "fk.compute"
    q: list[float]


# ---- Client -> server: hardware (section 5) --------------------------------

DeviceId = Annotated[str, Field(min_length=1, max_length=64)]
Channel = Annotated[int, Field(ge=0, le=255)]


class HwPortsList(_Request):
    type: Literal["hw.ports.list"] = "hw.ports.list"


_HOST_LABEL = re.compile(r"(?!-)[A-Za-z0-9-]{1,63}(?<!-)")


def _check_host(host: str) -> str:
    """A host name (``robot.local``), an IPv4 or an IPv6 address; no scheme, port or path."""
    if len(host) > 253:
        raise ValueError("host is at most 253 characters")
    try:
        ipaddress.ip_address(host)
        return host
    except ValueError:
        pass
    labels = host.removesuffix(".").split(".")
    if not all(_HOST_LABEL.fullmatch(label) for label in labels):
        raise ValueError(
            "host must be a device name or an IP address, like robot.local or "
            "192.168.1.40, without http://, a port or a path (the port has its own field)"
        )
    return host


class HwConnect(_Request):
    type: Literal["hw.connect"] = "hw.connect"
    transport: Literal["serial", "tcp", "fake"]
    port: str | int | None = None
    """``serial``: the port to open, from ``hw.ports``. ``tcp``: the TCP port, 1–65535
    (default 5757)."""
    baud: Annotated[int, Field(gt=0)] | None = None
    """``serial``: default 921600."""
    host: Annotated[str, AfterValidator(_check_host)] | None = None
    """``tcp`` (required): the device's name or IP address (IPv4 or IPv6)."""
    channels: Annotated[int, Field(ge=1, le=7)] | None = None
    """``fake``: how many simulated channels (default 2)."""

    @model_validator(mode="after")
    def _transport_fields(self) -> HwConnect:
        if self.transport == "tcp":
            if self.host is None:
                raise ValueError("a tcp connection needs a host")
            port = self.port
            if isinstance(port, str) or (port is not None and not 1 <= port <= 65535):
                raise ValueError("a tcp port is a number from 1 to 65535")
        elif self.transport == "serial" and isinstance(self.port, int):
            raise ValueError("a serial port is a name, like /dev/ttyUSB0 or COM3")
        return self


class HwDisconnect(_Request):
    type: Literal["hw.disconnect"] = "hw.disconnect"
    device: DeviceId


class HwMap(_Request):
    """Map one joint to a device channel, or unmap it (``device`` and ``channel`` null)."""

    type: Literal["hw.map"] = "hw.map"
    joint: str
    device: DeviceId | None = None
    channel: Channel | None = None
    gear_ratio: float = 1.0
    """Actuator turns per joint turn (m per m for prismatic joints); not 0."""
    direction: Literal[1, -1] = 1
    zero_offset: float = 0.0
    """rad (m): ``actuator = (joint + zero_offset) * direction * gear_ratio``."""


class HwEnable(_Request):
    """Configure and enable every mapped channel; the speed cap starts at 25 %."""

    type: Literal["hw.enable"] = "hw.enable"
    confirm_servos: dict[str, float] | None = None
    """Phase 7 (ADR-0026, SAFETY.md rule 12; ✅ P7-T20): each RC servo joint that
    will jump, and the park angle (rad or m) the user was shown. Without it, or
    with a stale one, a robot with servos is refused with ``CONFIRM_NEEDED``."""


class HwDisable(_Request):
    type: Literal["hw.disable"] = "hw.disable"


SPEED_MIN = 0.05
SPEED_FIRST_MOTION = 0.25
"""The speed cap after every ``hw.enable`` (docs/SAFETY.md rule 9)."""


class HwSpeed(_Request):
    """Set the speed cap: a fraction of every joint's velocity limit (enabled only)."""

    type: Literal["hw.speed"] = "hw.speed"
    fraction: Annotated[float, Field(ge=SPEED_MIN, le=1.0)]


class HwStop(_Request):
    """Safe stop, from any session: handled ahead of every queued message."""

    type: Literal["hw.stop"] = "hw.stop"
    device: DeviceId | None = None
    """None: every connected device."""


class HwClearFault(_Request):
    type: Literal["hw.clear_fault"] = "hw.clear_fault"
    device: DeviceId
    channel: Channel | None = None
    """None: every channel."""


class HwJog(_Request):
    """Move one joint by ``delta`` from its command: at most 5 deg (rad) or 5 mm (m)."""

    type: Literal["hw.jog"] = "hw.jog"
    joint: str
    delta: float


class HwSetZero(_Request):
    """Make the joint's current position read ``value`` (rad or m; motors disabled)."""

    type: Literal["hw.set_zero"] = "hw.set_zero"
    joint: str
    value: float = 0.0


# ---- Client -> server: control and analysis (Phase 5, section 5) -----------

GainValue = Annotated[float, Field(ge=0, allow_inf_nan=False)]
SeriesName = Literal["pos", "vel", "cur", "err", "out", "target", "pos2"]
"""A telemetry field, or ``target`` (``pos + err``, the device's setpoint).
``pos2``: the second encoder's position (Phase 7, ADR-0025)."""


class HwTelemetryRate(_Request):
    """Set a device's telemetry rate (≤ its ``max_telemetry_hz``, else ``NOT_SUPPORTED``);
    answered by ``hw.device`` with ``telemetry_hz``. The browser still gets at
    most 100 ``hw.telemetry`` per second per device."""

    type: Literal["hw.telemetry_rate"] = "hw.telemetry_rate"
    device: DeviceId
    hz: Annotated[int, Field(ge=1)]


class HwGains(_Request):
    """Change a mapped joint's controller gains, motors on or off (ADR-0011).

    Names from its channel's ``gains`` capability. A value more than 10x the
    current one (or non-zero where ``kp`` / ``pos_gain`` was 0) is refused with
    ``CONFIRM_NEEDED`` unless ``confirm`` is true."""

    type: Literal["hw.gains"] = "hw.gains"
    joint: str
    gains: Annotated[dict[str, GainValue], Field(min_length=1)]
    confirm: bool = False


class HwRecordStart(_Request):
    """Start recording every mapped joint's telemetry (ADR-0012)."""

    type: Literal["hw.record.start"] = "hw.record.start"
    seconds: Annotated[float, Field(gt=0, le=60)] | None = None
    """Stop by itself after this long; at most (and by default) 60 s."""


class HwRecordStop(_Request):
    type: Literal["hw.record.stop"] = "hw.record.stop"


class HwStep(_Request):
    """A step test (ADR-0013): ``hw.jog`` by ``delta`` (same checks), recorded
    until the joint settles or 3 s, then measured."""

    type: Literal["hw.step"] = "hw.step"
    joint: str
    delta: float


class AnalysisFilter(_Request):
    """Filter one signal of a recording.

    ``kind: "low_pass"``, params ``{cutoff_hz, zero_phase?}``; ``kind: "kalman"``,
    params ``{q, r?}`` (without ``r``, from the encoder resolution)."""

    type: Literal["analysis.filter"] = "analysis.filter"
    recording: str
    joint: str
    field: SeriesName
    kind: Literal["low_pass", "kalman"]
    params: dict[str, float | bool] = {}


class AnalysisSysid(_Request):
    """Fit a plant model to a recording (ADR-0012): ``fopdt`` on velocity,
    ``dc_motor`` on position."""

    type: Literal["analysis.sysid"] = "analysis.sysid"
    recording: str
    joint: str
    model: Literal["fopdt", "dc_motor"]


# ---- Client -> server: Phase 7 (docs/PLAN-phase-7.md, WEBSOCKET_API.md §8) ----
#
# Each request answers NOT_AVAILABLE, naming its task, until that task lands.

Profile = Literal["trapezoid", "quintic"]
"""The speed profile of a move: a trapezoid (constant acceleration) or a quintic
polynomial (smooth acceleration); both respect the joints' limits (P7-T2)."""
MoveKind = Literal["joint", "linear"]
"""``joint``: every joint on its own profile, arriving together. ``linear``: the
tool in a straight line (IK every 5 mm or 2°), orientation by slerp."""
SpeedFraction = Annotated[float, Field(gt=0, le=1)]
"""The UI's speed %: each joint's velocity limit × speed and acceleration limit
× speed², so a move at 0.5 is the same move in twice the time."""
JOG_STEP_MAX_M = 0.05
"""``ik.jog``: the largest step along one axis, m (the simulator; hardware: 5 mm)."""
JOG_TURN_MAX_RAD = 0.2617993877991494
"""``ik.jog``: the largest turn about one axis, rad (15°; hardware: 5°)."""
JogStep = Annotated[float, Field(ge=-JOG_STEP_MAX_M, le=JOG_STEP_MAX_M)]
JogTurn = Annotated[float, Field(ge=-JOG_TURN_MAX_RAD, le=JOG_TURN_MAX_RAD)]
PROGRAM_SCHEMA = "program/0.1"
PROGRAM_MAX_WAYPOINTS = 200


class Waypoint(BaseModel):
    """One waypoint of a program: where to go, and how to get there from the
    previous one (or from where the robot is, for the first)."""

    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    name: Annotated[str, Field(min_length=1, max_length=64)] | None = None
    q: Annotated[list[float], Field(min_length=1)]
    """The joint values, SI, in the program's ``joint_order``."""
    move: MoveKind = "joint"
    speed: SpeedFraction = 1.0
    dwell: Annotated[float, Field(ge=0, le=60)] = 0.0
    """Seconds to wait after arriving."""
    profile: Profile = "trapezoid"


class ProgramJson(BaseModel):
    """A motion program, ``program/0.1`` (docs/schema/program-0.1.json; ADR-0030).
    Saved and loaded as a JSON file; a program for another robot, or other
    joints, is refused."""

    model_config = ConfigDict(
        extra="forbid",
        allow_inf_nan=False,
        serialize_by_alias=True,
        validate_by_name=True,
        validate_by_alias=True,
    )

    schema_: Literal["program/0.1"] = Field(alias="schema")
    name: Annotated[str, Field(min_length=1, max_length=64)] | None = None
    robot: str
    """The robot's name (``session.robot_loaded``)."""
    joint_order: Annotated[list[str], Field(min_length=1)]
    """The robot's moving joints, in order: each waypoint's ``q`` follows it."""
    ee: str | None = None
    """The end effector a linear segment moves in a straight line; the first one when absent."""
    waypoints: Annotated[list[Waypoint], Field(min_length=1, max_length=PROGRAM_MAX_WAYPOINTS)]


def program_json_schema_text() -> str:
    """``docs/schema/program-0.1.json``, generated from ``ProgramJson``
    (``backend/tests/test_p7_stubs.py`` fails if the committed file is stale)."""
    import json

    schema = ProgramJson.model_json_schema(by_alias=True)
    full = {
        **schema,
        "$schema": "https://json-schema.org/draft/2020-12/schema",
        "$id": "https://github.com/Sokthearith/Robotic_Simulator/docs/schema/program-0.1.json",
        "title": "Motion program 0.1",
        "description": "Waypoints the simulator plays as one timeline (ADR-0030; never on"
        " hardware). Joint values in SI units, in the robot's joint order."
        " See docs/WEBSOCKET_API.md §8.",
    }
    return json.dumps(full, indent=2) + "\n"


class MotionPlan(_Request):
    """Plan one move without playing it (P7-T2/T3): ``motion.planned``."""

    type: Literal["motion.plan"] = "motion.plan"
    q: Annotated[list[float], Field(min_length=1)]
    """Where to go: joint values, SI, in ``joint_order``."""
    start: Annotated[list[float], Field(min_length=1)] | None = None
    """Where from; the last commanded pose when absent."""
    move: MoveKind = "joint"
    speed: SpeedFraction = 1.0
    profile: Profile = "trapezoid"
    ee: str | None = None
    """``linear``: the end effector moved in a straight line; the first one when absent."""


class ProgramCheck(_Request):
    """Plan a whole program and check it for collisions, without playing it: ``program.checked``."""

    type: Literal["program.check"] = "program.check"
    program: ProgramJson


class ProgramRun(_Request):
    """Play a program in the simulator (ADR-0030: never on hardware, ``SIM_ONLY``).
    Checked first, like ``program.check``; a colliding program is refused."""

    type: Literal["program.run"] = "program.run"
    program: ProgramJson
    loop: bool = False
    """Start again from the first waypoint after the last, until ``program.stop``."""
    playback: Annotated[float, Field(ge=0.1, le=4.0)] = 1.0
    """Playback speed: 0.5 plays it at half speed. The plan itself doesn't change."""


class ProgramStop(_Request):
    """Stop the program at the current sample: ``program.done`` with ``reason: "stopped"``."""

    type: Literal["program.stop"] = "program.stop"


class IkJog(_Request):
    """Move the tool by a small step (P7-T4): the current TCP ⊕ the step, in the
    world frame or the tool's own frame, solved by the robot's IK. Answered
    like ``ik.solve`` with ``apply``: ``ik.result``, then ``state``. In
    hardware mode each step is at most 5 mm and 5°, and is checked like any move."""

    type: Literal["ik.jog"] = "ik.jog"
    frame: Literal["world", "tool"] = "world"
    dxyz: tuple[JogStep, JogStep, JogStep] = (0.0, 0.0, 0.0)
    """m, along x, y, z of ``frame``."""
    drpy: tuple[JogTurn, JogTurn, JogTurn] = (0.0, 0.0, 0.0)
    """rad, about x, y, z of ``frame``; only for robots with ``ik.orientation: full``."""
    ee: str | None = None


class HwBenchConfirm(_Request):
    """The user confirms the motors are on the bench (off the mechanism, or the
    joint free to turn) and the E-stop is in reach (ADR-0029, SAFETY.md rule 11).
    Lasts for the session; asked again after a reconnect, a fault or a new robot."""

    type: Literal["hw.bench.confirm"] = "hw.bench.confirm"
    on_bench: Literal[True]
    estop_in_reach: Literal[True]


PatternKind = Literal["back_and_forth", "sine", "triangle"]


class HwPatternStart(_Request):
    """A test pattern on one joint (P7-T23, ADR-0029): generated in the backend
    around the joint's command, checked first (limits, collisions over one
    period, ≤ 15° (15 mm) and ≤ 25 % of the velocity limit on a device), recorded
    while it runs, stopped by STOP, a fault, a disconnect or closing the tab."""

    type: Literal["hw.pattern.start"] = "hw.pattern.start"
    joint: str
    kind: PatternKind
    amplitude: Annotated[float, Field(gt=0)]
    """Peak distance from the start, rad or m."""
    period: Annotated[float, Field(gt=0, le=60)]
    """Seconds per cycle."""
    cycles: Annotated[int, Field(ge=1, le=1000)] = 1


class HwPatternStop(_Request):
    type: Literal["hw.pattern.stop"] = "hw.pattern.stop"


class HwCalibWiring(_Request):
    """Calibration, wiring (P7-T25): motors off, the user turns the joint by
    hand; each encoder that sees it moving gets a tick, and two encoders that
    count opposite ways are found. ``hw.calib.result`` after ``seconds``."""

    type: Literal["hw.calib.wiring"] = "hw.calib.wiring"
    joint: str
    seconds: Annotated[float, Field(gt=0, le=60)] = 10.0


class HwCalibDirection(_Request):
    """Calibration, direction: a ``TEST_MOVE`` (MCU-driven motors) or a 5°
    closed-loop jog (drives with their own loop) finds reversed motors and
    encoders. Again with ``observed``: the user's check by eye, no motion."""

    type: Literal["hw.calib.direction"] = "hw.calib.direction"
    joint: str
    observed: Literal["as_model", "reversed"] | None = None
    """How the joint moved, seen by the user: the model's positive way, or the other."""


class HwCalibGear(_Request):
    """Calibration, gear ratio measured: ±15° back and forth at ≤ 25 %, motor
    encoder against the joint encoder (a joint with ``encoder2``)."""

    type: Literal["hw.calib.gear"] = "hw.calib.gear"
    joint: str


class HwCalibProtractor(_Request):
    """Calibration, gear ratio with a protractor: first ``move`` (≤ 15°, rad or
    m) makes a move; then ``measured``, what the user read, gives the ratio."""

    type: Literal["hw.calib.protractor"] = "hw.calib.protractor"
    joint: str
    move: float | None = None
    measured: float | None = None

    @model_validator(mode="after")
    def _one_of(self) -> HwCalibProtractor:
        if (self.move is None) == (self.measured is None):
            raise ValueError("give either move (to make the move) or measured (what you read)")
        return self


class HwCalibZero(_Request):
    """Calibration, zero of an absolute joint encoder: the ``zero_offset`` that
    makes the current position read ``value``, proposed for the profile
    (ADR-0028: incremental encoders use ``hw.set_zero`` every session)."""

    type: Literal["hw.calib.zero"] = "hw.calib.zero"
    joint: str
    value: float = 0.0


class HwCalibMarkEnd(_Request):
    """Calibration, travel ends: motors off, the user moves the joint by hand to
    one end; its position becomes that end, with a margin. The limits proposed
    may only narrow the robot file's (ADR-0027)."""

    type: Literal["hw.calib.mark_end"] = "hw.calib.mark_end"
    joint: str
    end: Literal["lower", "upper"]


class HwCalibAutotune(_Request):
    """Calibration, first tuning (ADR-0029): ≤ 6 step tests that raise or lower
    ``kp`` / ``pos_gain``, stopping on overshoot. ``action: keep`` keeps the best
    gains found, ``discard`` restores the starting ones."""

    type: Literal["hw.calib.autotune"] = "hw.calib.autotune"
    joint: str
    action: Literal["run", "keep", "discard"] = "run"
    step: Annotated[float, Field(gt=0)] | None = None
    """rad or m, at most 5° (5 mm); default 5° (5 mm)."""
    overshoot: Annotated[float, Field(gt=0, le=50)] = 10.0
    """%, stop as soon as a run overshoots more."""
    max_runs: Annotated[int, Field(ge=1, le=6)] = 6
    confirm: bool = False
    """Allow a gain above 10× its starting value (else ``CONFIRM_NEEDED``)."""


class HwCalibSave(_Request):
    """Calibration, save: what the steps found (gear ratio, direction, second
    encoder invert, absolute zero, gains, servo park angle, narrowed limits, and
    a ``calibrated`` block) is written to the hardware profile (ADR-0027)."""

    type: Literal["hw.calib.save"] = "hw.calib.save"
    joints: list[str] | None = None
    """None: every joint with something to save."""
    profile: Annotated[str, Field(min_length=1, max_length=64)] | None = None
    """The profile to write (user folder); the one in use when absent."""


class HwGainsRead(_Request):
    """Read a joint's live gains from the device (``GET_GAINS``, ADR-0027): ``hw.gains``
    with ``source: "device"``. ``NOT_SUPPORTED`` without ``get_gains`` in ``features``."""

    type: Literal["hw.gains.read"] = "hw.gains.read"
    joint: str


class HwGainsSave(_Request):
    """Save a joint's applied gains to the hardware profile (ADR-0027): ``hw.profile_saved``."""

    type: Literal["hw.gains.save"] = "hw.gains.save"
    joint: str
    profile: Annotated[str, Field(min_length=1, max_length=64)] | None = None
    """The profile to write (user folder); the one in use when absent."""


class HwTelemetryAuto(_Request):
    """Let the backend choose a device's telemetry rate (P7-T23): the highest that
    keeps the link ≤ 50 % busy for its encoding, channels and fields. Answered
    by ``hw.telemetry_budget`` (and ``hw.device`` when the rate changes)."""

    type: Literal["hw.telemetry_auto"] = "hw.telemetry_auto"
    device: DeviceId
    on: bool = True
    """False: keep the rate it has; ``hw.telemetry_rate`` sets one by hand."""


class AnalysisEncoders(_Request):
    """Compare the motor and joint encoders of a recording (P7-T23; a joint with
    ``encoder2``): ``analysis.encoder_compare``."""

    type: Literal["analysis.encoders"] = "analysis.encoders"
    recording: str
    joint: str


ClientMessage = Annotated[
    SessionHello
    | SessionLoadRobot
    | SessionSetMode
    | JointsCommand
    | JointsHome
    | IkSolve
    | FkCompute
    | HwPortsList
    | HwConnect
    | HwDisconnect
    | HwMap
    | HwEnable
    | HwDisable
    | HwStop
    | HwClearFault
    | HwJog
    | HwSpeed
    | HwSetZero
    | HwTelemetryRate
    | HwGains
    | HwRecordStart
    | HwRecordStop
    | HwStep
    | AnalysisFilter
    | AnalysisSysid
    # Phase 7 (P7-T1; WEBSOCKET_API.md §8): NOT_AVAILABLE until each task lands
    | MotionPlan
    | ProgramCheck
    | ProgramRun
    | ProgramStop
    | IkJog
    | HwBenchConfirm
    | HwPatternStart
    | HwPatternStop
    | HwCalibWiring
    | HwCalibDirection
    | HwCalibGear
    | HwCalibProtractor
    | HwCalibZero
    | HwCalibMarkEnd
    | HwCalibAutotune
    | HwCalibSave
    | HwGainsRead
    | HwGainsSave
    | HwTelemetryAuto
    | AnalysisEncoders,
    Field(discriminator="type"),
]

# ---- Server -> client ------------------------------------------------------


class SessionWelcome(_Reply):
    type: Literal["session.welcome"] = "session.welcome"
    session_id: str
    api_versions: list[int]


class SessionRobotLoaded(_Reply):
    type: Literal["session.robot_loaded"] = "session.robot_loaded"
    name: str
    joint_order: list[str]
    home: list[float]
    end_effectors: list[str]


class SessionMode(_Reply):
    type: Literal["session.mode"] = "session.mode"
    mode: Mode


class CollisionState(BaseModel):
    model_config = ConfigDict(extra="forbid")

    ok: bool
    pairs: list[tuple[str, str]]
    """Part names; ``"floor"`` for the floor."""


class State(_Reply):
    type: Literal["state"] = "state"
    t: float
    """Seconds since the session started."""
    mode: Mode
    source: Literal["simulated", "hardware"]
    q: list[float]
    qd: list[float]
    q_cmd: list[float]
    ee: dict[str, Vec3]
    """World position of every end effector at ``q``."""
    collision: CollisionState | None = None
    """The backend interference check at ``q`` (``collision/``)."""
    enabled: bool | None = None
    """Hardware mode only: the motors are enabled and motion is accepted."""
    speed: float | None = None
    """Hardware mode only: the speed cap, a fraction of the joint velocity limits."""
    stale: bool | None = None
    """``source: "hardware"`` only: no recent telemetry, so ``q`` is the last known."""


class IkResultMessage(_Reply):
    type: Literal["ik.result"] = "ik.result"
    ok: bool
    """False when no solution is within tolerance; ``q`` is then the closest pose."""
    ee: str
    q: list[float]
    requested: Vec3
    target: Vec3
    """``requested`` after workspace projection."""
    clamped: bool
    error_m: float
    tilt_rad: float
    iterations: int
    solver: str
    ms: float


class FkResultMessage(_Reply):
    type: Literal["fk.result"] = "fk.result"
    links: dict[str, list[float]]
    """Link name -> world transform, 16 floats, row-major 4x4."""
    ee: dict[str, list[float]]
    """End-effector name -> world transform, 16 floats, row-major 4x4."""


class ErrorMessage(_Reply):
    type: Literal["error"] = "error"
    code: ErrorCode
    message: str
    hint: str | None = None
    details: list[str] | dict[str, Any] | None = None
    """Usually a list of plain lines. Some codes carry structure instead
    (docs/WEBSOCKET_API.md §6): ``COLLISION`` on the way to a target,
    ``{"pairs": [["upper_arm", "floor"]], "at": 0.42}``."""


# ---- Server -> client: hardware (section 5) --------------------------------


class _Strict(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)


class PortEntry(_Strict):
    port: str
    description: str
    vid_pid: str | None = None
    manufacturer: str | None = None
    serial_number: str | None = None
    hint: str | None = None
    """A board guess from the USB ID, for display only."""


class HwPorts(_Reply):
    type: Literal["hw.ports"] = "hw.ports"
    ports: list[PortEntry]


class DeviceInfoJson(_Strict):
    """From ``HELLO_ACK``."""

    device: str
    board: str
    fw: str
    protocol: int
    uid: str
    channels: int


class ChannelCapabilitiesJson(_Strict):
    ch: int
    motor: list[str]
    encoder: list[str]
    control: list[str]
    telemetry: list[str]
    max_rate_hz: int
    gains: list[str] | None = None
    """The names ``hw.gains`` takes for this channel; absent: not tunable live."""
    encoder2: list[str] | None = None
    """Phase 7 (ADR-0025; 📋 P7-T19): the types a second (joint) encoder on this
    channel may be; absent: no second encoder."""


class CapabilitiesJson(_Strict):
    """From ``CAPABILITIES``."""

    watchdog_ms: int
    max_telemetry_hz: int
    features: list[str]
    channels: list[ChannelCapabilitiesJson]


class LatchedFault(_Strict):
    channel: int | None = None
    """None: the whole device."""
    code: str


class HwDevice(_Reply):
    """A device's state: sent on connect, disconnect, and every change of control or faults."""

    type: Literal["hw.device"] = "hw.device"
    device: str
    status: Literal["connected", "disconnected"]
    transport: dict[str, Any]
    """``{"kind": "serial", "port": ..., "baud": ...}``, ``{"kind": "loopback", ...}``."""
    info: DeviceInfoJson | None = None
    capabilities: CapabilitiesJson | None = None
    control: Literal["you", "other", "none"]
    """Who controls the device, seen from this session. Everyone can STOP it."""
    faults: list[LatchedFault]
    """Latched until ``hw.clear_fault``."""
    telemetry: list[str]
    """The fields in each ``hw.telemetry`` channel; empty when telemetry is off."""
    telemetry_hz: int | None = None
    """The device's telemetry rate (Phase 5; the reply to ``hw.telemetry_rate``)."""
    reason: str | None = None
    """Why it disconnected."""


class JointMapping(_Strict):
    joint: str
    device: str
    channel: int
    gear_ratio: float
    direction: Literal[1, -1]
    zero_offset: float


class HwMapping(_Reply):
    """This session's joint-to-channel mapping, after every change."""

    type: Literal["hw.mapping"] = "hw.mapping"
    joints: list[JointMapping]


class HwMotion(_Reply):
    """Whether this session may move the hardware, and its speed cap.

    The reply to ``hw.enable``, ``hw.disable`` and ``hw.speed``; also sent on its
    own when motion stops being enabled (a fault, leaving hardware mode, the
    device going away)."""

    type: Literal["hw.motion"] = "hw.motion"
    enabled: bool
    speed: float
    """Fraction of each joint's velocity limit, 0.05 to 1."""
    measured_only: list[str] | None = None
    """Phase 7 (ADR-0026; ✅ P7-T20): encoder-only joints, left out of
    ``hw.enable``: measured, never moved."""


class HwZeroed(_Reply):
    """The reply to ``hw.set_zero``: the channel now reads ``actuator`` (joint ``value``)."""

    type: Literal["hw.zeroed"] = "hw.zeroed"
    joint: str
    device: str
    channel: int
    value: float
    """Joint position, rad or m."""
    actuator: float
    """The ``SET_ZERO`` position sent to the channel (actuator units)."""


class HwStopped(_Reply):
    """The reply to ``hw.stop``: the devices that acknowledged it."""

    type: Literal["hw.stopped"] = "hw.stopped"
    devices: list[str]


class HwStatus(_Reply):
    type: Literal["hw.status"] = "hw.status"
    device: str
    link: Literal["ok", "degraded", "lost"]
    rtt_ms: float | None = None


class HwFault(_Reply):
    type: Literal["hw.fault"] = "hw.fault"
    device: str
    channel: int | None = None
    """None: the whole device."""
    code: str
    message: str


class TelemetryChannel(_Strict):
    pos: float | None = None
    vel: float | None = None
    cur: float | None = None
    err: float | None = None
    out: float | None = None
    """Controller output."""
    pos2: float | None = None
    """Phase 7 (ADR-0025; 📋 P7-T19): the second encoder's position (the one
    the PID doesn't follow), actuator units like ``pos``."""


# ---- Server -> client: control and analysis (Phase 5) ----------------------


class SeriesJson(_Strict):
    """One signal over time, decimated to at most 2,000 points."""

    name: str
    unit: str
    t: list[float]
    """Seconds, recording time."""
    y: list[float]


class StepMetricsJson(_Strict):
    """``analysis.StepMetrics``; times in s from the step's start, values SI.
    ``None``: didn't happen (never reached 90 %, never settled…)."""

    initial: float
    target: float
    overshoot: float
    """% of the step size."""
    steady_state_error: float
    band: float
    rise_time: float | None = None
    peak_time: float | None = None
    settling_time: float | None = None
    iae: float | None = None
    """Phase 7 (✅ P7-T23): the integral of the absolute error, ∫|target − pos| dt
    from the step's start (rad·s or m·s)."""


class TrackingErrorJson(_Strict):
    rms: float
    max_abs: float
    mean_abs: float
    samples: int


class RecordingJson(_Strict):
    id: str
    joints: list[str]
    fields: list[str]
    seconds: float
    """Length so far (s)."""
    frames: int
    recording: bool
    """True while it is still recording."""
    csv: str
    """Where to download it: ``/api/recordings/{id}.csv``."""


class HwGainsApplied(_Reply):
    """The reply to ``hw.gains``: the joint's channel now uses these gains."""

    type: Literal["hw.gains"] = "hw.gains"
    joint: str
    device: str
    channel: int
    gains: dict[str, float]
    """Every gain of the channel whose value the backend knows (it sent it), after the change."""
    source: Literal["sent", "device"] | None = None
    """Phase 7 (ADR-0027; ✅ P7-T20): ``device`` for the reply to ``hw.gains.read``
    (read back with ``GET_GAINS``); absent or ``sent``: what the backend sent."""


class HwRecording(_Reply):
    """The reply to ``hw.record.start`` and ``hw.record.stop``; also sent when a
    recording stops by itself."""

    type: Literal["hw.recording"] = "hw.recording"
    recording: RecordingJson


class HwStepResult(_Reply):
    """The reply to ``hw.step``."""

    type: Literal["hw.step_result"] = "hw.step_result"
    joint: str
    recording: RecordingJson
    metrics: StepMetricsJson
    tracking: TrackingErrorJson
    series: list[SeriesJson]
    """``target`` (the commanded ramp, ADR-0013), ``pos``, and ``err`` when streamed."""
    hints: list[str] | None = None
    """Phase 7 (✅ P7-T23): tuning hints in plain words, for the channel's gain names."""
    gains: dict[str, float] | None = None
    """Phase 7 (✅ P7-T23): the gains the step ran with (the last 5 runs are overlaid)."""


class AnalysisSeries(_Reply):
    """The reply to ``analysis.filter``."""

    type: Literal["analysis.series"] = "analysis.series"
    recording: str
    joint: str
    field: SeriesName
    kind: Literal["low_pass", "kalman"]
    series: list[SeriesJson]
    """The filtered signal; for ``kalman`` also its velocity estimate."""


class AnalysisModel(_Reply):
    """The reply to ``analysis.sysid``."""

    type: Literal["analysis.model"] = "analysis.model"
    recording: str
    joint: str
    model: Literal["fopdt", "dc_motor"]
    params: dict[str, float]
    units: dict[str, str]
    r2: float
    series: list[SeriesJson]
    """The data and the model's response, for an overlay."""


class HwTelemetry(_Reply):
    """One telemetry frame. At most 100 per second per device reach the browser
    (the newest frame wins); recordings keep every frame (ADR-0012)."""

    type: Literal["hw.telemetry"] = "hw.telemetry"
    device: str
    t: float
    """Device clock, seconds."""
    channels: list[TelemetryChannel]
    """One per channel, in channel order, with the fields ``hw.device`` lists."""


# ---- Server -> client: Phase 7 (WEBSOCKET_API.md §8) ------------------------


class MotionAnalysisJson(_Strict):
    """What a planned or played move does (P7-T2): the charts of the last move."""

    duration: float
    """s."""
    path_length: float
    """m, along the tool's path."""
    peak_tool_speed: float
    """m/s."""
    peak_joint_speeds: list[float]
    """rad/s or m/s, in ``joint_order``."""
    series: list[SeriesJson]
    """Each joint's position (``name``: the joint) and speed (``"<joint> speed"``),
    and ``"tool speed"``; time from the move's start."""
    csv: str | None = None
    """Where the full-rate samples download: ``/api/motion/last.csv``."""


class PlanCollisionJson(_Strict):
    """The first contact along a plan."""

    pairs: list[tuple[str, str]]
    """Part names; ``"floor"`` for the floor."""
    t: float
    """s from the start of the plan."""
    segment: int | None = None
    """For a program: the waypoint (0-based) whose segment collides."""


class MotionPlanned(_Reply):
    """The reply to ``motion.plan``. ``ok: false`` when the move can't be made
    (a linear move through a singularity or out of reach, a limit on the way):
    ``reason`` says why and ``done`` how far it got."""

    type: Literal["motion.planned"] = "motion.planned"
    ok: bool
    move: MoveKind
    profile: Profile
    duration: float
    """s; 0 when not ``ok``."""
    analysis: MotionAnalysisJson | None = None
    collision: PlanCollisionJson | None = None
    """The first contact on the way, if any (the plan is still returned)."""
    reason: str | None = None
    done: float | None = None
    """``ok: false``, linear move: the distance done before it failed, m."""


class ProgramSegmentJson(_Strict):
    """One segment of a planned program: from the previous waypoint to waypoint ``index``."""

    index: int
    move: MoveKind
    start: float
    """s from the program's start."""
    duration: float
    """s of motion, without the dwell."""
    dwell: float


class ProgramChecked(_Reply):
    """The reply to ``program.check``, and to ``program.run`` when it starts.
    ``ok: false`` (``program.check`` only): a segment can't be planned
    (``reason``, ``segment``) or the program collides (``collision``)."""

    type: Literal["program.checked"] = "program.checked"
    ok: bool
    duration: float
    """s, one pass, dwells included."""
    segments: list[ProgramSegmentJson]
    collision: PlanCollisionJson | None = None
    reason: str | None = None
    segment: int | None = None


class ProgramProgress(_Reply):
    """Where a playing program is: ≤ 10 per second, unsolicited."""

    type: Literal["program.progress"] = "program.progress"
    t: float
    """s of plan time since this pass started."""
    segment: int
    duration: float
    """s, one pass."""
    cycle: int = 0
    """Passes finished (``loop``)."""


class ProgramDone(_Reply):
    """A program ended: played to the end, ``program.stop`` (also its reply),
    STOP, leaving the simulator, or a new robot."""

    type: Literal["program.done"] = "program.done"
    reason: Literal["finished", "stopped", "error"]
    t: float
    """s of plan time when it ended."""
    analysis: MotionAnalysisJson | None = None
    """The last pass's charts (``finished``)."""
    message: str | None = None


class HwBench(_Reply):
    """Whether this session's bench confirmation holds (ADR-0029): the reply to
    ``hw.bench.confirm``, and sent on its own when it is cleared."""

    type: Literal["hw.bench"] = "hw.bench"
    confirmed: bool
    reason: str | None = None
    """Why it was cleared: a reconnect, a fault, a new robot."""


class HwPattern(_Reply):
    """A test pattern's state: the reply to ``hw.pattern.start`` (``running``)
    and ``hw.pattern.stop``, and sent on its own when it ends."""

    type: Literal["hw.pattern"] = "hw.pattern"
    joint: str
    kind: PatternKind
    running: bool
    t: float = 0.0
    """s since it started."""
    cycles_done: int = 0
    recording: str | None = None
    """The recording it makes (``hw.recording`` ids)."""
    reason: Literal["finished", "stopped", "fault", "disconnected"] | None = None
    """``running: false``: why it ended."""


CalibStep = Literal["wiring", "direction", "gear", "protractor", "zero", "mark_end", "autotune"]
"""A calibration step (``hw.calib.<step>``); ``hw.calib.save`` answers ``hw.profile_saved``."""


class HwCalibProgress(_Reply):
    """A calibration step at work (unsolicited): the wiring ticks, an autotune run."""

    type: Literal["hw.calib.progress"] = "hw.calib.progress"
    joint: str
    step: CalibStep
    fraction: Annotated[float, Field(ge=0, le=1)]
    message: str
    data: dict[str, Any] | None = None
    """Step-specific (WEBSOCKET_API.md §8): ``wiring`` ``{"motor": true, "joint":
    false}``; ``autotune`` the run's ``{gains, overshoot, settling_time, iae}``."""


class CalibProposalJson(_Strict):
    """What a step found that ``hw.calib.save`` would write to the profile.
    Joint quantities in rad or m."""

    gear_ratio: float | None = None
    direction: Literal[1, -1] | None = None
    encoder2_invert: bool | None = None
    encoder_invert: bool | None = None
    """Phase 7 area G (additive): the motor encoder counts against the motor; saved
    as ``encoder.invert`` in the profile (sent in ``CONFIGURE_JOINT``)."""
    zero_offset: float | None = None
    """Absolute joint encoders only (ADR-0028)."""
    gains: dict[str, float] | None = None
    lower: float | None = None
    """Narrowed travel limits (never wider than the robot file's, ADR-0027)."""
    upper: float | None = None
    servo_park: float | None = None
    regenerate_sketch: bool | None = None
    """True when the fix is compiled into the sketch (an invert the board sets
    at build time): regenerate and flash it."""


class HwCalibResult(_Reply):
    """The reply to a ``hw.calib.<step>``: what it found, in plain words and as data."""

    type: Literal["hw.calib.result"] = "hw.calib.result"
    joint: str
    step: CalibStep
    ok: bool
    message: str
    findings: dict[str, Any] = {}
    """Step-specific measurements (WEBSOCKET_API.md §8), e.g. ``gear``
    ``{"configured": 5.0, "measured": 5.2}``."""
    proposed: CalibProposalJson | None = None


class HwProfileSaved(_Reply):
    """The reply to ``hw.gains.save`` and ``hw.calib.save``: what was written to which profile."""

    type: Literal["hw.profile_saved"] = "hw.profile_saved"
    profile: str
    joints: list[str]
    saved: list[str]
    """What was written, in plain words: ``"shoulder: gains"``, ``"shoulder: calibrated"``."""


class HwTelemetryBudget(_Reply):
    """How busy a device's link is (P7-T23): the reply to ``hw.telemetry_auto``,
    and sent on its own when frames are dropped or the automatic rate changes."""

    type: Literal["hw.telemetry_budget"] = "hw.telemetry_budget"
    device: str
    auto: bool
    hz: int
    """The telemetry rate in use."""
    load: Annotated[float, Field(ge=0)]
    """Fraction of the link the telemetry uses at ``hz`` (the automatic rate keeps it ≤ 0.5)."""
    encoding: Literal["v0", "bin1"]
    dropped: int = 0
    """Frames lost since the last ``hw.telemetry_budget``."""
    message: str | None = None


class EncoderStatsJson(_Strict):
    mean: float
    rms: float
    max_abs: float


class GearCheckJson(_Strict):
    configured: float
    """The mapping's ``gear_ratio``."""
    suggested: float
    """The ratio the two encoders agree on."""
    error_pct: float


class XyJson(_Strict):
    """An XY plot: ``y`` against ``x``, at most 2,000 points."""

    x_name: str
    y_name: str
    unit: str
    x: list[float]
    y: list[float]


class AnalysisEncoderCompare(_Reply):
    """The reply to ``analysis.encoders``: the motor encoder against the joint
    encoder, both at the joint (rad or m), Δ = motor − joint."""

    type: Literal["analysis.encoder_compare"] = "analysis.encoder_compare"
    recording: str
    joint: str
    delta: EncoderStatsJson
    backlash: float | None = None
    """The jump of Δ at direction reversals; absent: no reversal recorded."""
    drift: float | None = None
    """How much Δ grew from the start to the end of the recording."""
    gear: GearCheckJson | None = None
    series: list[SeriesJson]
    """``motor``, ``joint`` and ``delta`` over time."""
    xy: XyJson | None = None
    """Motor against joint."""


ServerMessage = Annotated[
    SessionWelcome
    | SessionRobotLoaded
    | SessionMode
    | State
    | IkResultMessage
    | FkResultMessage
    | ErrorMessage
    | HwPorts
    | HwDevice
    | HwMapping
    | HwMotion
    | HwZeroed
    | HwStopped
    | HwStatus
    | HwFault
    | HwTelemetry
    | HwGainsApplied
    | HwRecording
    | HwStepResult
    | AnalysisSeries
    | AnalysisModel
    # Phase 7 (P7-T1; WEBSOCKET_API.md §8)
    | MotionPlanned
    | ProgramChecked
    | ProgramProgress
    | ProgramDone
    | HwBench
    | HwPattern
    | HwCalibProgress
    | HwCalibResult
    | HwProfileSaved
    | HwTelemetryBudget
    | AnalysisEncoderCompare,
    Field(discriminator="type"),
]

client_message_adapter: TypeAdapter[Any] = TypeAdapter(ClientMessage)
server_message_adapter: TypeAdapter[Any] = TypeAdapter(ServerMessage)


def _types(union: Any) -> tuple[str, ...]:
    members = get_args(get_args(union)[0])  # Annotated[A | B | ..., Field] -> (A, B, ...)
    return tuple(m.model_fields["type"].default for m in members)


CLIENT_MESSAGE_TYPES = _types(ClientMessage)
SERVER_MESSAGE_TYPES = _types(ServerMessage)


def dump(message: BaseModel) -> dict[str, Any]:
    """The wire form of a message: JSON-ready, optional fields left out when empty.

    A field whose ``None`` means something (a fault of the whole device, an
    unmapped joint) therefore defaults to ``None``, so leaving it out reads back
    the same."""
    return message.model_dump(mode="json", exclude_none=True)
