"""Device protocol v0 messages (docs/DEVICE_PROTOCOL.md §3), independent of the encoding.

Every message is a pydantic model with the common fields ``v`` (protocol
major version, 0), ``s`` (the sender's sequence number) and ``t`` (the type).
Replies carry ``re``, the ``s`` they answer. Units on the wire are actuator
SI at the actuator output: rad (or m), rad/s, A, s.

Validation is strict: unknown fields, NaN, infinity and wrong JSON types
(``"1"`` or ``true`` for a number) are rejected; an integer is accepted where a
number is expected, so a typo in firmware or host shows up as a dropped,
counted line instead of a silent default.

``SET_ENCODING`` (Phase 6, ADR-0020) switches a link from v0's JSON lines to
the binary encoding ``bin1`` (``bin1.py``); every message keeps its model.

Phase 7, all additive (a Phase 6 device never sees them unless it lists the
feature): ``CONFIGURE_JOINT``'s ``encoder2``, ``pid_source`` and
``test_move_max``, the telemetry field ``pos2`` and ``CAPABILITIES``'
``encoder2`` (ADR-0025, ``dual_encoder``); ``GET_GAINS`` → ``GAINS``
(ADR-0027, ``get_gains``); ``TEST_MOVE`` → ``ACK``, then ``TEST_MOVE_DONE``
(ADR-0029, ``test_move``); the motor types ``rc_servo`` and ``none`` and
``NACK NO_MOTOR`` (ADR-0026).

``HostMessage`` is what the host sends (the device decodes it);
``DeviceMessage`` is what the device sends (the host decodes it).
"""

from __future__ import annotations

from typing import Annotated, Any, Literal, Union

from pydantic import BaseModel, ConfigDict, Field, TypeAdapter, model_validator

PROTOCOL_VERSION = 0
SEQ_MODULO = 1 << 16

Seq = Annotated[int, Field(ge=0, lt=SEQ_MODULO)]
Channel = Annotated[int, Field(ge=0, le=255)]
TelemetryField = Literal["pos", "vel", "cur", "err", "out", "pos2"]
"""``pos2`` (Phase 7, ADR-0025): the other encoder's position (the joint encoder
when the PID follows the motor's); ``pos`` itself on a channel without ``encoder2``."""
StopMode = Literal["decel", "hold", "disable"]
DeviceState = Literal["idle", "enabled", "fault", "estop"]

FAULT_CODES = (
    "WATCHDOG",
    "LIMIT",
    "FOLLOWING_ERROR",
    "ENCODER",
    "OVERCURRENT",
    "OVERTEMP",
    "UNDERVOLTAGE",
    "ESTOP",
    "CONFIG",
    "DRIVER",
)
"""Fault codes from §6 (``DRIVER``: Phase 5, ADR-0014). ``FAULT.code`` and
``NACK.code`` are plain strings, so a newer device can report a code this host
doesn't know yet."""

NO_MOTOR = "NO_MOTOR"
"""``NACK`` code (Phase 7, ADR-0026): motion or ``ENABLE`` on an encoder-only channel."""
NOT_SUPPORTED = "NOT_SUPPORTED"
"""``NACK`` code (Phase 7): the channel can't do this (``TEST_MOVE`` on a servo or an
ODrive, ``pid_source: joint`` on an ODrive)."""

TEST_MOVE_MAX_DUTY = 0.3
"""``TEST_MOVE``'s largest ``duty`` (ADR-0029)."""
TEST_MOVE_MAX_MS = 2000
"""``TEST_MOVE``'s longest ``timeout_ms`` (ADR-0029)."""

IDEMPOTENT_TYPES = frozenset(
    {
        "CONFIGURE_JOINT",
        "SET_POSITION",
        "SET_VELOCITY",
        "SET_TELEMETRY",
        "SET_ZERO",
        "SET_GAINS",
        "GET_GAINS",
        "GET_CAPABILITIES",
        "GET_STATUS",
        "GET_FEEDBACK",
        "STOP",
    }
)
"""Types that may be retried after an ACK timeout (§5)."""


class Message(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False, frozen=True, strict=True)

    v: Literal[0] = PROTOCOL_VERSION
    s: Seq


class Reply(Message):
    re: Seq


# ---- Host -> device ---------------------------------------------------------


class Hello(Message):
    t: Literal["HELLO"] = "HELLO"
    host: str
    protocols: list[int] = Field(min_length=1)


class GetCapabilities(Message):
    t: Literal["GET_CAPABILITIES"] = "GET_CAPABILITIES"


class GetStatus(Message):
    t: Literal["GET_STATUS"] = "GET_STATUS"


class JointLimits(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False, frozen=True, strict=True)

    min: float
    max: float
    vel: float = Field(gt=0)
    acc: float = Field(gt=0)

    @model_validator(mode="after")
    def _ordered(self) -> JointLimits:
        if self.min >= self.max:
            raise ValueError(f"limits.min ({self.min}) must be below limits.max ({self.max})")
        return self


class PidGains(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False, frozen=True, strict=True)

    kp: float = Field(ge=0)
    ki: float = Field(ge=0)
    kd: float = Field(ge=0)
    i_max: float | None = Field(default=None, ge=0)


class ConfigureJoint(Message):
    t: Literal["CONFIGURE_JOINT"] = "CONFIGURE_JOINT"
    ch: Channel
    motor: dict[str, Any]
    """Driver settings, e.g. ``{"type": "stepper_closed_loop", "steps_per_rev": 200}``."""
    encoder: dict[str, Any]
    """Encoder settings, e.g. ``{"type": "as5047_spi", "cpr": 16384}``."""
    limits: JointLimits
    pid: PidGains | None = None
    stop_mode: StopMode = "decel"
    encoder2: dict[str, Any] | None = None
    """Phase 7 (ADR-0025): a second encoder, on the joint, e.g. ``{"type": "as5600",
    "ratio": 5.0, "invert": false}``. ``ratio``: channel units per encoder unit
    (default 1), so ``pos2`` reads like ``pos`` when the gear is right."""
    pid_source: Literal["motor", "joint"] | None = None
    """Phase 7: which encoder the PID (and the following-error check) follows;
    ``motor`` when absent. ``joint`` needs ``encoder2``."""
    test_move_max: float | None = Field(default=None, gt=0)
    """Phase 7 (ADR-0029): the largest ``|travel|`` a ``TEST_MOVE`` may ask for, in
    channel units. Absent: ``TEST_MOVE`` is refused (``NACK CONFIG``)."""


class Enable(Message):
    t: Literal["ENABLE"] = "ENABLE"
    ch: Channel | None = None
    """None: every channel."""


class Disable(Message):
    t: Literal["DISABLE"] = "DISABLE"
    ch: Channel | None = None


class SetPosition(Message):
    t: Literal["SET_POSITION"] = "SET_POSITION"
    ch: Channel
    pos: float
    vel_max: float | None = Field(default=None, gt=0)
    ack: bool | None = None
    """``False`` for streamed setpoints: the device sends no ACK (§5)."""


class SetVelocity(Message):
    t: Literal["SET_VELOCITY"] = "SET_VELOCITY"
    ch: Channel
    vel: float
    ack: bool | None = None


class GetFeedback(Message):
    t: Literal["GET_FEEDBACK"] = "GET_FEEDBACK"
    ch: Channel | None = None


class SetTelemetry(Message):
    t: Literal["SET_TELEMETRY"] = "SET_TELEMETRY"
    rate_hz: int = Field(ge=0)
    """0 turns telemetry off."""
    fields: list[TelemetryField] = Field(min_length=1)


class Heartbeat(Message):
    t: Literal["HEARTBEAT"] = "HEARTBEAT"


class Stop(Message):
    t: Literal["STOP"] = "STOP"
    ch: Channel | None = None
    mode: StopMode = "decel"


class ClearFault(Message):
    t: Literal["CLEAR_FAULT"] = "CLEAR_FAULT"
    ch: Channel | None = None


class SetZero(Message):
    t: Literal["SET_ZERO"] = "SET_ZERO"
    ch: Channel
    pos: float


GainValue = Annotated[float, Field(ge=0)]


class SetGains(Message):
    """Change a channel's controller gains, enabled or not (§3, ADR-0011).

    Only names from the channel's ``gains`` capability; values finite and
    ≥ 0. Names not sent keep their value. Never moves the target."""

    t: Literal["SET_GAINS"] = "SET_GAINS"
    ch: Channel
    gains: dict[str, GainValue] = Field(min_length=1)


class GetGains(Message):
    """Read a channel's live gains (Phase 7, ADR-0027): answered with ``GAINS``."""

    t: Literal["GET_GAINS"] = "GET_GAINS"
    ch: Channel


class TestMove(Message):
    """An open-loop direction test (Phase 7, ADR-0029), bounded on the device.

    On a disabled channel without a fault: the device powers the motor at
    ``duty`` (a fraction of full output; a stepper: of ``limits.vel``) in the
    direction of ``travel`` and stops when either encoder moved ``|travel|``,
    after ``timeout_ms``, or on ``STOP``, ``DISABLE``, ``ESTOP``, the watchdog or a
    fault. ``ACK`` when it starts, then ``TEST_MOVE_DONE``. ``|travel|`` above the
    channel's ``test_move_max`` is ``NACK LIMIT``. Never retried."""

    __test__ = False  # not a pytest class

    t: Literal["TEST_MOVE"] = "TEST_MOVE"
    ch: Channel
    travel: float
    """Channel units, signed: the direction and the most it may move."""
    duty: float = Field(gt=0, le=TEST_MOVE_MAX_DUTY)
    timeout_ms: int = Field(ge=1, le=TEST_MOVE_MAX_MS)

    @model_validator(mode="after")
    def _moves(self) -> TestMove:
        if self.travel == 0:
            raise ValueError("travel must not be 0")
        return self


class SetEncoding(Message):
    """Switch the link to another encoding (§3, ADR-0020).

    Sent by the host in the encoding in use (v0 at first) when ``HELLO_ACK``'s
    ``encodings`` lists the new one. The device answers ``ACK`` in the encoding
    in use, then both sides switch; ``NACK`` (or no answer) keeps the old one.
    Not retried: a device that switched would not understand the repeat."""

    t: Literal["SET_ENCODING"] = "SET_ENCODING"
    encoding: str = Field(min_length=1)
    """``"bin1"``, or ``"json0"`` to go back to JSON lines."""


# ---- Device -> host ---------------------------------------------------------


class HelloAck(Reply):
    t: Literal["HELLO_ACK"] = "HELLO_ACK"
    device: str
    board: str
    fw: str
    protocol: int
    uid: str
    channels: int = Field(ge=0)
    encodings: list[str] = Field(min_length=1)


class ChannelCapabilities(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False, frozen=True, strict=True)

    ch: Channel
    motor: list[str]
    encoder: list[str]
    control: list[str]
    telemetry: list[TelemetryField]
    max_rate_hz: int = Field(gt=0)
    gains: list[str] | None = None
    """The gain names ``SET_GAINS`` takes for this channel (§4, ADR-0011), e.g.
    ``["kp", "ki", "kd", "i_max"]``; absent when its gains can't be changed live."""
    encoder2: list[str] | None = None
    """Phase 7 (ADR-0025): the types a second (joint) encoder on this channel may
    be; absent: no second encoder."""


class Capabilities(Reply):
    t: Literal["CAPABILITIES"] = "CAPABILITIES"
    channels: list[ChannelCapabilities]
    watchdog_ms: int = Field(gt=0)
    max_telemetry_hz: int = Field(gt=0)
    features: list[str] = []
    more: bool | None = None
    """True on every reply but the last when the channels need several lines
    (ADR-0009). See ``hardware.protocol.capabilities``."""


class ChannelStatus(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False, frozen=True, strict=True)

    enabled: bool
    fault: str | None = None
    homed: bool


class Status(Reply):
    t: Literal["STATUS"] = "STATUS"
    state: DeviceState
    channels: list[ChannelStatus]
    uptime_ms: int = Field(ge=0)
    vbus: float | None = None


class Ack(Reply):
    t: Literal["ACK"] = "ACK"


class Nack(Reply):
    t: Literal["NACK"] = "NACK"
    code: str
    msg: str = ""


class Feedback(Message):
    t: Literal["FEEDBACK"] = "FEEDBACK"
    re: Seq | None = None
    """Set when it answers ``GET_FEEDBACK``."""
    ch: Channel
    pos: float
    vel: float
    cur: float | None = None
    t_us: int = Field(ge=0)


class Telemetry(Message):
    t: Literal["TELEMETRY"] = "TELEMETRY"
    t_us: int = Field(ge=0)
    d: list[list[float]]
    """One row per channel, values in ``SET_TELEMETRY`` field order."""


class Fault(Message):
    t: Literal["FAULT"] = "FAULT"
    ch: Channel | None = None
    code: str
    msg: str = ""


class Gains(Reply):
    """The answer to ``GET_GAINS`` (Phase 7, ADR-0027): the channel's gains now, by
    the names of its ``gains`` capability. A gain without a finite value (an
    unbounded ``i_max``) is left out. An ODrive channel: what the board last sent."""

    t: Literal["GAINS"] = "GAINS"
    ch: Channel
    gains: dict[str, GainValue]


TestMoveEnd = Literal["travel", "timeout", "stopped"]


class TestMoveDone(Message):
    """A ``TEST_MOVE`` ended (Phase 7, ADR-0029). Sent once, unsolicited, like ``FAULT``.

    ``end``: ``travel`` (an encoder moved ``|travel|``), ``timeout``, or
    ``stopped`` (``STOP``, ``DISABLE``, ``ESTOP``, the watchdog or a fault).
    ``moved``: how far ``pos`` moved; ``moved2``: ``pos2`` (only with
    ``encoder2``); both in channel units. ``ms``: how long the motor ran."""

    __test__ = False

    t: Literal["TEST_MOVE_DONE"] = "TEST_MOVE_DONE"
    ch: Channel
    end: TestMoveEnd
    moved: float
    moved2: float | None = None
    ms: int = Field(ge=0)


HOST_MESSAGES: tuple[type[Message], ...] = (
    Hello,
    GetCapabilities,
    GetStatus,
    ConfigureJoint,
    Enable,
    Disable,
    SetPosition,
    SetVelocity,
    GetFeedback,
    SetTelemetry,
    Heartbeat,
    Stop,
    ClearFault,
    SetZero,
    SetGains,
    SetEncoding,
    GetGains,
    TestMove,
)
DEVICE_MESSAGES: tuple[type[Message], ...] = (
    HelloAck,
    Capabilities,
    Status,
    Ack,
    Nack,
    Feedback,
    Telemetry,
    Fault,
    Gains,
    TestMoveDone,
)
HOST_TYPES = frozenset(m.model_fields["t"].default for m in HOST_MESSAGES)
DEVICE_TYPES = frozenset(m.model_fields["t"].default for m in DEVICE_MESSAGES)

HostMessage = Annotated[Union[HOST_MESSAGES], Field(discriminator="t")]  # noqa: UP007
DeviceMessage = Annotated[Union[DEVICE_MESSAGES], Field(discriminator="t")]  # noqa: UP007
host_message_adapter: TypeAdapter[Message] = TypeAdapter(HostMessage)
device_message_adapter: TypeAdapter[Message] = TypeAdapter(DeviceMessage)


class SequenceCounter:
    """One sender's sequence numbers: 0, 1, …, 65535, 0, … (§2)."""

    def __init__(self, start: int = 0) -> None:
        self._next = start % SEQ_MODULO

    def next(self) -> int:
        s = self._next
        self._next = (s + 1) % SEQ_MODULO
        return s
