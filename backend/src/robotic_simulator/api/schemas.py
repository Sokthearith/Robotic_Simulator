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

from typing import Annotated, Any, Literal, get_args

from pydantic import BaseModel, ConfigDict, Field, TypeAdapter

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
    "LIMIT_VIOLATION",
    "COLLISION",
    "HW_NOT_CONNECTED",
    "HW_BUSY",
    "HW_FAULT",
    "HW_TIMEOUT",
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


ClientMessage = Annotated[
    SessionHello
    | SessionLoadRobot
    | SessionSetMode
    | JointsCommand
    | JointsHome
    | IkSolve
    | FkCompute,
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
    """📋 Phase 2 (backend collision checks); absent until then."""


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
    details: list[str] | None = None


ServerMessage = Annotated[
    SessionWelcome
    | SessionRobotLoaded
    | SessionMode
    | State
    | IkResultMessage
    | FkResultMessage
    | ErrorMessage,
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
    """The wire form of a message: JSON-ready, optional fields left out when empty."""
    return message.model_dump(mode="json", exclude_none=True)
