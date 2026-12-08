"""WebSocket message types (docs/WEBSOCKET_API.md). The frontend mirror is
``frontend/src/api/messages.ts``; ``backend/tests/contract/ws_examples.json``
holds one example of every type, and both sides test against it.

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
SeriesName = Literal["pos", "vel", "cur", "err", "out", "target"]
"""A telemetry field, or ``target`` (``pos + err``, the device's setpoint)."""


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
    | AnalysisSysid,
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
    | AnalysisModel,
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
