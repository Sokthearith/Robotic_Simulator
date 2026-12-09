"""DeviceManager: the backend's one registry of connected devices.

Every hardware action from the WebSocket API goes through here
(docs/HARDWARE_ABSTRACTION.md §3, docs/SAFETY.md §2):

- **Connect** (``connect``): opens the transport (``serial``, ``tcp`` for a
  device on the network (ADR-0010), or ``fake`` for an in-process
  FakeDevice), runs the ``DeviceClient`` handshake, then sends ``STOP`` with
  ``mode: disable`` so the motors start disabled whatever state the board was
  left in (rule 1), reads the faults it has latched (``GET_STATUS``), and
  starts telemetry with every field all channels support. The ACK timeout is
  100 ms over serial and 300 ms over TCP (DEVICE_PROTOCOL.md §5). A network
  device that already has a client answers ``# busy`` and closes:
  ``HW_BUSY``.
- **One controller per device** (rule 10): the session that connects controls
  the device. Every other attached session observes: it receives all events
  and gets ``HW_BUSY`` for control actions (``disconnect``, ``clear_fault``).
  When the controller leaves, control is free and the next session that asks
  (``control``) takes it.
- **STOP is never refused** (rule 10): ``stop`` works from any session,
  controller or observer, for one device or all of them. It doesn't wait for
  any other manager operation, and ``DeviceClient`` puts it ahead of every
  queued message.
- **STOP before letting go** (rule 5): ``disconnect``, the controlling session
  detaching, the last session detaching and ``shutdown`` each send
  ``STOP`` with ``mode: disable`` before the link is closed. The device
  watchdog covers a link that is already gone.
- **Events** go to every attached session's listener: ``DeviceChanged``,
  ``LinkChanged``, ``TelemetryFrame``, ``FaultRaised``, ``Stopped`` (after
  ``stop``) and ``RecordingStopped``. A failing listener is logged and doesn't
  affect the others.
- **Recordings** (Phase 5, ADR-0012): the manager owns the backend's one
  ``TelemetryRecorder`` (``recorder``). It is configured when a device's
  telemetry starts or changes rate, and gets every frame before the sessions
  do. One recording at a time, owned by the session that started it
  (``start_recording``, ``stop_recording``); one that stops by itself is
  announced as ``RecordingStopped``.

The manager makes no motion decisions and sends no motion itself: in hardware
mode the session's ``HardwareJoints`` (Phase 3) drive the clients of the devices
the session controls (``control``), and ``set_zero`` is sent for the session.
"""

from __future__ import annotations

import asyncio
import contextlib
import itertools
import logging
from collections.abc import Awaitable, Callable, Mapping
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any, Literal

from robotic_simulator.hardware.devices.client import (
    ClientClosed,
    DeviceClient,
    DeviceError,
    DeviceInfo,
    LinkState,
    Nacked,
    ProtocolMismatch,
    RequestTimeout,
)
from robotic_simulator.hardware.devices.fake import FakeDevice, start_fake_device
from robotic_simulator.hardware.protocol.json0 import FrameTooLong, encode
from robotic_simulator.hardware.protocol.messages import (
    ClearFault,
    Fault,
    SetGains,
    SetTelemetry,
    SetZero,
    Status,
    StopMode,
    Telemetry,
    TelemetryField,
)
from robotic_simulator.hardware.transports.base import Transport, TransportError
from robotic_simulator.hardware.transports.serial import DEFAULT_BAUD, SerialTransport
from robotic_simulator.hardware.transports.tcp import (
    DEFAULT_TCP_PORT,
    ConnectTimeout,
    TcpTransport,
    format_address,
)

if TYPE_CHECKING:
    from robotic_simulator.analysis.types import Recording
    from robotic_simulator.hardware.mapping import ChannelMapping
    from robotic_simulator.telemetry.recorder import TelemetryRecorder

log = logging.getLogger(__name__)

HwErrorCode = Literal["BAD_MESSAGE", "HW_NOT_CONNECTED", "HW_BUSY", "HW_FAULT", "HW_TIMEOUT"]
"""The WebSocket error codes (docs/WEBSOCKET_API.md §6) the manager raises."""

TELEMETRY_FIELDS: tuple[TelemetryField, ...] = ("pos", "vel", "cur", "err", "out")
"""Requested in this order, keeping only the fields every channel supports."""
STREAMED_FIELDS: tuple[TelemetryField, ...] = (*TELEMETRY_FIELDS, "pos2")
"""Phase 7 (P7-T23): ``pos2`` (the joint encoder) too, when every channel lists it
and the frame still fits one v0 line (``_fits``); recordings keep it."""
TELEMETRY_HZ = 50
"""Default telemetry rate for the UI (status bar, graphs); capped by the device's maximum."""
STOP_TIMEOUT_S = 0.5
"""How long ``STOP`` may take, retries included, before it's reported as ``HW_TIMEOUT``."""
STATUS_PERIOD_S = 1.0
"""How often each device's ``LinkChanged`` (link state and round trip) is repeated."""
ACK_TIMEOUT_S = {"serial": 0.1, "tcp": 0.3, "fake": 0.1}
"""``DeviceClient`` ACK timeout per transport (DEVICE_PROTOCOL.md §5); ``client_options`` wins."""
BUSY_REASON = "another computer is connected to this device"


class HardwareError(Exception):
    """A hardware action failed. ``code`` is a WebSocket error code; the message is for the user."""

    def __init__(self, code: HwErrorCode, message: str) -> None:
        super().__init__(message)
        self.code: HwErrorCode = code
        self.message = message


@dataclass(frozen=True)
class ConnectSpec:
    """What ``hw.connect`` asks for."""

    transport: Literal["serial", "tcp", "fake"]
    port: str | int | None = None
    """``serial``: the port, e.g. ``/dev/ttyUSB0``, ``COM3`` or a pseudo-terminal.
    ``tcp``: the TCP port, default ``DEFAULT_TCP_PORT`` (5757)."""
    baud: int = DEFAULT_BAUD
    host: str | None = None
    """``tcp`` only: the device's name or IP address."""
    channels: int = 2
    """``fake`` only: how many simulated channels."""


# --------------------------------------------------------------------------
# Events
@dataclass(frozen=True)
class DeviceChanged:
    """A device connected or disconnected, or its controller or faults changed (``hw.device``)."""

    device: str
    status: Literal["connected", "disconnected"]
    transport: dict[str, Any]
    info: dict[str, Any] | None
    """``HELLO_ACK`` fields: ``device``, ``board``, ``fw``, ``protocol``, ``uid``, ``channels``."""
    capabilities: dict[str, Any] | None
    """``CAPABILITIES`` fields: ``watchdog_ms``, ``max_telemetry_hz``, ``features``,
    ``channels``."""
    controller: str | None
    faults: dict[int | None, str]
    """Latched faults by channel (``None``: the whole device), until ``clear_fault``."""
    telemetry: tuple[TelemetryField, ...]
    """The fields in every ``TelemetryFrame`` channel, empty if telemetry is off."""
    telemetry_hz: int = 0
    """The rate the device was asked for (``SET_TELEMETRY``); 0 when telemetry is off."""
    reason: str | None = None
    """Why it disconnected."""


@dataclass(frozen=True)
class LinkChanged:
    """Link health (``hw.status``): on every change and every ``STATUS_PERIOD_S``."""

    device: str
    link: LinkState
    rtt_ms: float | None


@dataclass(frozen=True)
class TelemetryFrame:
    """One ``TELEMETRY`` line (``hw.telemetry``). ``t`` is the device clock in seconds."""

    device: str
    t: float
    channels: tuple[dict[str, float], ...]


@dataclass(frozen=True)
class FaultRaised:
    """A ``FAULT`` from the device (``hw.fault``). It stays latched until ``clear_fault``."""

    device: str
    channel: int | None
    code: str
    message: str


@dataclass(frozen=True)
class Stopped:
    """``stop`` sent ``STOP`` to a device, from ``session`` (any session may). Sessions
    that were moving the device must enable again (no ``hw.*`` message of its own)."""

    device: str
    mode: StopMode
    session: str


@dataclass(frozen=True)
class RecordingStopped:
    """A recording stopped by itself (its ``seconds``, 60 s, or its device
    reconfigured): ``hw.recording`` for ``session``, the one that started it."""

    recording: Recording
    session: str | None


HwEvent = DeviceChanged | LinkChanged | TelemetryFrame | FaultRaised | Stopped | RecordingStopped
Listener = Callable[[HwEvent], None]


# --------------------------------------------------------------------------
def _fits(channels: int, fields: int) -> bool:
    """Whether a worst-case ``TELEMETRY`` of this size fits one v0 line (§5)."""
    row = [-123.456789] * fields
    try:
        encode(Telemetry(s=65535, t_us=10**15, d=[row] * channels))
    except FrameTooLong:
        return False
    return True


@dataclass(eq=False)
class ManagedDevice:
    """One connected device. Read it; change it only through the manager."""

    id: str
    spec: ConnectSpec
    client: DeviceClient
    transport: dict[str, Any]
    info: DeviceInfo | None = None
    controller: str | None = None
    faults: dict[int | None, str] = field(default_factory=dict)
    telemetry: tuple[TelemetryField, ...] = ()
    telemetry_hz: int = 0
    fake: FakeDevice | None = None
    """The in-process FakeDevice behind a ``fake`` connection (tests use its hooks)."""
    closing: bool = False
    status_task: asyncio.Task[None] | None = None

    @property
    def port(self) -> str | None:
        """The serial port, or ``host:port`` of a network device: one connection each."""
        if self.spec.transport == "serial":
            return str(self.spec.port)
        if self.spec.transport == "tcp":
            return _tcp_address(self.spec)
        return None

    def snapshot(
        self, status: Literal["connected", "disconnected"] = "connected", reason: str | None = None
    ) -> DeviceChanged:
        info = caps = None
        if self.info is not None:
            info = self.info.hello.model_dump(
                mode="json", include={"device", "board", "fw", "protocol", "uid", "channels"}
            )
            caps = self.info.capabilities.model_dump(
                mode="json", include={"watchdog_ms", "max_telemetry_hz", "features", "channels"}
            )
        return DeviceChanged(
            device=self.id,
            status=status,
            transport=dict(self.transport),
            info=info,
            capabilities=caps,
            controller=self.controller,
            faults=dict(self.faults),
            telemetry=self.telemetry,
            telemetry_hz=self.telemetry_hz if self.telemetry else 0,
            reason=reason,
        )


class DeviceManager:
    def __init__(
        self,
        *,
        telemetry_hz: int = TELEMETRY_HZ,
        stop_timeout: float = STOP_TIMEOUT_S,
        status_period: float | None = STATUS_PERIOD_S,
        client_options: Mapping[str, Any] | None = None,
        fake_options: Mapping[str, Any] | None = None,
        open_serial: Callable[[str, int], Awaitable[Transport]] = SerialTransport.open,
        open_tcp: Callable[[str, int], Awaitable[Transport]] = TcpTransport.open,
        recorder: TelemetryRecorder | None = None,
    ) -> None:
        self.telemetry_hz = telemetry_hz
        self.stop_timeout = stop_timeout
        self.status_period = status_period
        self.client_options = dict(client_options or {})
        """Passed to every ``DeviceClient`` (e.g. ``ack_timeout``)."""
        self.fake_options = dict(fake_options or {})
        """Passed to every ``fake`` device (e.g. ``plant=True`` for a motor under PID)."""
        self._open_serial = open_serial
        self._open_tcp_link = open_tcp
        self._devices: dict[str, ManagedDevice] = {}
        self._listeners: dict[str, Listener] = {}
        self._ids = itertools.count(1)
        self._lock = asyncio.Lock()
        """Serialises connect, disconnect, detach and shutdown. ``stop`` never takes it."""
        self._closed = False
        self._background: set[asyncio.Task[None]] = set()
        if recorder is None:
            # Imported here: the telemetry package imports this module.
            from robotic_simulator.telemetry.recorder import TelemetryRecorder

            recorder = TelemetryRecorder()
        self.recorder = recorder
        """Every device's telemetry, and the recordings (ADR-0012; ``/api/recordings``)."""
        self.recorder.on_stop = self._recording_stopped
        self.recording_owner: str | None = None
        """The session whose recording is under way (``start_recording``)."""

    # -- reading --------------------------------------------------------------
    @property
    def devices(self) -> Mapping[str, ManagedDevice]:
        return dict(self._devices)

    @property
    def sessions(self) -> tuple[str, ...]:
        return tuple(self._listeners)

    def device(self, device_id: str) -> ManagedDevice:
        dev = self._devices.get(device_id)
        if dev is None:
            raise HardwareError("HW_NOT_CONNECTED", f"no connected device '{device_id}'")
        return dev

    # -- sessions -------------------------------------------------------------
    def attach(self, session: str, listener: Listener) -> list[DeviceChanged]:
        """Receive every hardware event from now on. Returns the devices already connected."""
        self._listeners[session] = listener
        return [dev.snapshot() for dev in self._devices.values()]

    async def detach(self, session: str) -> None:
        """A session went away (its WebSocket closed).

        Every device it controlled gets ``STOP`` (``disable``) and is left
        without a controller. When no session is left, every device is
        disconnected: nobody could watch it or press STOP any more.
        """
        self._listeners.pop(session, None)
        self.stop_recording(session)  # kept, still downloadable
        async with self._lock:
            if not self._listeners:
                await asyncio.gather(
                    *(
                        self._close(dev, "no session is connected to the backend")
                        for dev in list(self._devices.values())
                    )
                )
                return
            owned = [dev for dev in self._devices.values() if dev.controller == session]
            await asyncio.gather(*(self._stop_quietly(dev, "disable") for dev in owned))
            for dev in owned:
                if dev.id in self._devices:
                    dev.controller = None
                    self._emit(dev.snapshot())

    def control(self, session: str, device_id: str) -> ManagedDevice:
        """The device, if ``session`` controls it. Takes control if nobody has it.

        Raises ``HW_NOT_CONNECTED``, or ``HW_BUSY`` when another session controls it.
        """
        dev = self.device(device_id)
        if dev.controller is None:
            dev.controller = session
            self._emit(dev.snapshot())
        elif dev.controller != session:
            raise HardwareError(
                "HW_BUSY",
                f"device '{device_id}' is controlled from another window or tab. "
                "You can watch it and press STOP here.",
            )
        return dev

    # -- connect and disconnect -----------------------------------------------
    async def connect(self, session: str, spec: ConnectSpec) -> ManagedDevice:
        """Open, handshake, disable the motors, read latched faults, start telemetry.

        ``session`` controls the new device.
        """
        async with self._lock:
            if self._closed:
                raise HardwareError("HW_NOT_CONNECTED", "the backend is shutting down")
            transport, fake = await self._open(spec)
            debug: list[str] = []
            options = {"ack_timeout": ACK_TIMEOUT_S[spec.transport], **self.client_options}
            dev = ManagedDevice(
                id=f"dev{next(self._ids)}",
                spec=spec,
                client=DeviceClient(transport, on_debug=debug.append, **options),
                transport=transport.describe(),
                fake=fake,
                controller=session,
            )
            dev.client.on_telemetry = lambda msg: self._on_telemetry(dev, msg)
            dev.client.on_fault = lambda msg: self._on_fault(dev, msg)
            dev.client.on_link = lambda state, rtt: self._on_link(dev, state, rtt)
            try:
                dev.info = await dev.client.connect()
                await self._start_session(dev)
                # Binary protocol v1 only now, after the STOP: the STOP never waits
                # behind a SET_ENCODING that may time out (DEVICE_PROTOCOL.md §8).
                if await dev.client.negotiate_encoding():
                    # Its ACK was lost: the client said HELLO again, a new session.
                    dev.info = dev.client.info
                    await self._start_session(dev)
                self._configure_recorder(dev)
            except (DeviceError, TransportError) as exc:
                dev.closing = True
                await dev.client.close()
                if fake is not None:
                    await fake.close()
                if any(line.strip().lower() == "busy" for line in debug):  # ADR-0010
                    raise HardwareError("HW_BUSY", f"{dev.port}: {BUSY_REASON}") from exc
                raise _connect_error(spec, exc) from exc
            finally:
                dev.client.on_debug = None
            self._devices[dev.id] = dev
            if self.status_period is not None:
                dev.status_task = asyncio.create_task(
                    self._status_loop(dev), name=f"hw-status {dev.id}"
                )
            log.info("connected %s: %s", dev.id, dev.transport)
            self._emit(dev.snapshot())
            return dev

    async def _start_session(self, dev: ManagedDevice) -> None:
        """A new device session, in v0: motors disabled, faults read, telemetry on."""
        await dev.client.stop(mode="disable")  # rule 1: motors start disabled
        # Faults latched before we connected (e.g. WATCHDOG from a lost link)
        dev.faults.update(_faults_of(await dev.client.status()))
        dev.telemetry = await self._start_telemetry(dev)

    async def disconnect(self, session: str, device_id: str) -> None:
        """``STOP`` (``disable``), then close the link. Only the controller may."""
        async with self._lock:
            dev = self.control(session, device_id)
            await self._close(dev, "disconnected by the user")

    async def shutdown(self) -> None:
        """Backend exit: ``STOP`` (``disable``) every device, then close them all (rule 5)."""
        async with self._lock:
            self._closed = True
            await asyncio.gather(
                *(
                    self._close(dev, "the backend is shutting down")
                    for dev in list(self._devices.values())
                )
            )
        for task in list(self._background):
            task.cancel()

    # -- commands -------------------------------------------------------------
    async def stop(
        self, session: str, device_id: str | None = None, mode: StopMode = "decel"
    ) -> list[str]:
        """``STOP`` one device, or every device. Allowed from any session (rule 10).

        Every device is tried, even if one fails. Returns the ids stopped;
        raises ``HW_TIMEOUT`` naming those that didn't acknowledge.
        """
        if device_id is None:
            devices = list(self._devices.values())
        else:
            devices = [self.device(device_id)]
        results = await asyncio.gather(
            *(self._stop(dev, mode) for dev in devices), return_exceptions=True
        )
        for dev in devices:  # acknowledged or not, it was sent
            self._emit(Stopped(dev.id, mode, session))
        failed = [dev.id for dev, r in zip(devices, results, strict=True) if r is not None]
        if failed:
            raise HardwareError(
                "HW_TIMEOUT",
                f"STOP wasn't acknowledged by {', '.join(failed)}. "
                "The device watchdog stops the motors if the link is gone; "
                "use the physical E-stop if anything still moves.",
            )
        log.info("STOP (%s) from %s: %s", mode, session, [d.id for d in devices])
        return [dev.id for dev in devices]

    async def clear_fault(self, session: str, device_id: str, channel: int | None = None) -> None:
        """``CLEAR_FAULT`` (controller only). Motion then needs a new enable (rule 4)."""
        dev = self.control(session, device_id)
        try:
            await dev.client.request(ClearFault, ch=channel)
        except Nacked as exc:
            raise HardwareError("HW_FAULT", f"{device_id}: {exc}") from exc
        except RequestTimeout as exc:
            raise HardwareError("HW_TIMEOUT", f"{device_id}: {exc}") from exc
        except DeviceError as exc:
            raise HardwareError("HW_NOT_CONNECTED", f"{device_id}: {exc}") from exc
        # Ask the board what is still latched: a device-wide FAULT (``ch: null``)
        # latches every channel, so clearing one channel leaves the others.
        try:
            dev.faults = _faults_of(await dev.client.status())
        except DeviceError:
            if channel is None:
                dev.faults.clear()
            else:
                dev.faults.pop(channel, None)
        self._emit(dev.snapshot())

    async def set_zero(self, session: str, device_id: str, channel: int, pos: float) -> None:
        """``SET_ZERO`` (controller only): channel ``channel`` now reads ``pos``
        (actuator units). The caller decides when zeroing is allowed (SAFETY.md rule 8)."""
        dev = self.control(session, device_id)
        try:
            await dev.client.request(SetZero, ch=channel, pos=pos)
        except Nacked as exc:
            raise HardwareError("HW_FAULT", f"{device_id}: {exc}") from exc
        except RequestTimeout as exc:
            raise HardwareError("HW_TIMEOUT", f"{device_id}: {exc}") from exc
        except DeviceError as exc:
            raise HardwareError("HW_NOT_CONNECTED", f"{device_id}: {exc}") from exc

    async def set_telemetry_rate(self, session: str, device_id: str, hz: int) -> None:
        """``SET_TELEMETRY`` at ``hz`` with the fields already in use (controller only).
        The caller checks ``hz`` against ``max_telemetry_hz``. The browser stream
        stays capped by the session; this is the rate the device sends at."""
        dev = self.control(session, device_id)
        if not dev.telemetry:
            raise HardwareError("BAD_MESSAGE", f"{device_id} sends no telemetry the app can use")
        await _call(
            device_id, dev.client.request(SetTelemetry, rate_hz=hz, fields=list(dev.telemetry))
        )
        dev.telemetry_hz = hz
        self._configure_recorder(dev)
        self._emit(dev.snapshot())

    async def set_gains(
        self, session: str, device_id: str, channel: int, gains: Mapping[str, float]
    ) -> dict[str, float]:
        """``SET_GAINS`` (controller only, motors enabled or not; ADR-0011). The caller
        checks the names and values. Returns the channel's gains the backend knows
        (``DeviceClient.gains``) after the change."""
        dev = self.control(session, device_id)
        await _call(device_id, dev.client.request(SetGains, ch=channel, gains=dict(gains)))
        return dict(dev.client.gains.get(channel, {}))

    # -- recordings (Phase 5, ADR-0012) ----------------------------------------
    def start_recording(
        self,
        session: str,
        channels: tuple[ChannelMapping, ...],
        *,
        seconds: float | None = None,
        gains: dict[str, dict[str, float]] | None = None,
        robot: str | None = None,
    ) -> str:
        """Start a recording of these joints for ``session``; its id. A session's
        new recording stops its last one; another session's is ``HW_BUSY``.
        ``BAD_MESSAGE`` for a device the recorder gets no telemetry from."""
        owner = self.recording_owner
        if self.recorder.recording_id is not None and owner not in (None, session):
            raise HardwareError(
                "HW_BUSY", "another window or tab is recording: one recording at a time"
            )
        try:
            recording_id = self.recorder.start(channels, seconds=seconds, gains=gains, robot=robot)
        except ValueError as exc:
            raise HardwareError("BAD_MESSAGE", str(exc)) from exc
        self.recording_owner = session
        return recording_id

    def stop_recording(self, session: str) -> Recording | None:
        """Stop ``session``'s recording under way and keep it; ``None`` if it has none."""
        if self.recorder.recording_id is None or self.recording_owner != session:
            return None
        self.recording_owner = None
        return self.recorder.stop()

    def _recording_stopped(self, recording: Recording) -> None:
        owner, self.recording_owner = self.recording_owner, None
        self._emit(RecordingStopped(recording, owner))

    def _configure_recorder(self, dev: ManagedDevice) -> None:
        """What the device streams now: its buffer starts again (``Recorder.configure``)."""
        if not dev.telemetry or dev.telemetry_hz <= 0:
            return
        fw = dev.info.hello.fw if dev.info is not None else None
        self.recorder.configure(dev.id, fields=dev.telemetry, rate_hz=dev.telemetry_hz, firmware=fw)

    # -- internals ------------------------------------------------------------
    async def _open(self, spec: ConnectSpec) -> tuple[Transport, FakeDevice | None]:
        if spec.transport == "tcp":
            return await self._open_tcp(spec), None
        if spec.transport == "fake":
            try:
                transport, fake = await start_fake_device(
                    **{**self.fake_options, "channels": spec.channels}
                )
            except ValueError as exc:
                raise HardwareError("BAD_MESSAGE", f"fake device: {exc}") from exc
            return transport, fake
        if spec.transport != "serial":
            raise HardwareError("BAD_MESSAGE", f"unknown transport '{spec.transport}'")
        if not spec.port or not isinstance(spec.port, str):
            raise HardwareError("BAD_MESSAGE", "a serial connection needs a port")
        for dev in self._devices.values():
            if dev.port == spec.port:
                raise HardwareError(
                    "HW_BUSY", f"{spec.port} is already connected as device '{dev.id}'"
                )
        try:
            return await self._open_serial(spec.port, spec.baud), None
        except TransportError as exc:
            raise HardwareError("HW_NOT_CONNECTED", str(exc)) from exc

    async def _open_tcp(self, spec: ConnectSpec) -> Transport:
        if not spec.host:
            raise HardwareError("BAD_MESSAGE", "a tcp connection needs a host")
        port = DEFAULT_TCP_PORT if spec.port is None else spec.port
        if isinstance(port, str) or not 1 <= port <= 65535:
            raise HardwareError("BAD_MESSAGE", "a tcp port is a number from 1 to 65535")
        where = _tcp_address(spec)
        for dev in self._devices.values():
            if dev.port == where:
                raise HardwareError("HW_BUSY", f"{where} is already connected as device '{dev.id}'")
        try:
            return await self._open_tcp_link(spec.host, port)
        except ConnectTimeout as exc:
            raise HardwareError("HW_TIMEOUT", str(exc)) from exc
        except TransportError as exc:
            raise HardwareError("HW_NOT_CONNECTED", str(exc)) from exc

    async def _start_telemetry(self, dev: ManagedDevice) -> tuple[TelemetryField, ...]:
        assert dev.info is not None
        caps = dev.info.capabilities
        if self.telemetry_hz <= 0 or not caps.channels:
            return ()
        fields = tuple(f for f in STREAMED_FIELDS if all(f in c.telemetry for c in caps.channels))
        if "pos2" in fields and not _fits(len(caps.channels), len(fields)):
            fields = tuple(f for f in fields if f != "pos2")
        if not fields:
            return ()
        rate = min(self.telemetry_hz, caps.max_telemetry_hz)
        try:
            await dev.client.request(SetTelemetry, rate_hz=rate, fields=list(fields))
        except Nacked as exc:
            if "pos2" not in fields:
                log.warning("%s refused telemetry at %d Hz: %s", dev.id, rate, exc)
                return ()
            fields = tuple(f for f in fields if f != "pos2")  # an older line-size check
            try:
                await dev.client.request(SetTelemetry, rate_hz=rate, fields=list(fields))
            except Nacked as again:
                log.warning("%s refused telemetry at %d Hz: %s", dev.id, rate, again)
                return ()
        dev.telemetry_hz = rate
        return fields

    async def _stop(self, dev: ManagedDevice, mode: StopMode) -> None:
        try:
            await asyncio.wait_for(dev.client.stop(mode=mode), self.stop_timeout)
        except (DeviceError, TimeoutError) as exc:
            log.warning("STOP (%s) to %s failed: %s", mode, dev.id, exc)
            raise

    async def _stop_quietly(self, dev: ManagedDevice, mode: StopMode) -> None:
        with contextlib.suppress(DeviceError, TimeoutError):
            await self._stop(dev, mode)

    async def _close(self, dev: ManagedDevice, reason: str) -> None:
        """STOP (``disable``), close the link, forget the device, tell every session."""
        if dev.closing:
            return
        if not dev.client.closed:
            await self._stop_quietly(dev, "disable")
        await self._forget(dev, reason)

    async def _forget(self, dev: ManagedDevice, reason: str) -> None:
        if dev.closing:
            return
        dev.closing = True
        if dev.status_task is not None:
            dev.status_task.cancel()
        await dev.client.close()
        if dev.fake is not None:
            await dev.fake.close()
        self._devices.pop(dev.id, None)
        log.info("disconnected %s: %s", dev.id, reason)
        self._emit(dev.snapshot("disconnected", reason))

    async def _status_loop(self, dev: ManagedDevice) -> None:
        assert self.status_period is not None
        while True:
            await asyncio.sleep(self.status_period)
            self._emit(LinkChanged(dev.id, dev.client.link, dev.client.rtt_ms))

    # -- client callbacks (run in the client's reader task) --------------------
    def _on_telemetry(self, dev: ManagedDevice, msg: Telemetry) -> None:
        if dev.closing or not dev.telemetry:
            return
        rows = tuple(dict(zip(dev.telemetry, row, strict=False)) for row in msg.d)
        frame = TelemetryFrame(dev.id, msg.t_us / 1e6, rows)
        try:
            self.recorder.add(frame)  # every frame (ADR-0012)
        except Exception:
            log.exception("the recorder failed on a frame of %s", dev.id)
        self._emit(frame)

    def _on_fault(self, dev: ManagedDevice, msg: Fault) -> None:
        dev.faults[msg.ch] = msg.code
        if dev.id in self._devices:  # during connect, the DeviceChanged snapshot carries it
            self._emit(FaultRaised(dev.id, msg.ch, msg.code, msg.msg))

    def _on_link(self, dev: ManagedDevice, state: LinkState, rtt: float | None) -> None:
        if dev.closing or dev.id not in self._devices:  # not yet connected, or going away
            return
        self._emit(LinkChanged(dev.id, state, rtt))
        if dev.client.closed:
            # The link died under us (unplugged, device gone): no STOP is possible.
            reason = (
                "the network connection was lost (device off, or out of Wi-Fi range?)"
                if dev.spec.transport == "tcp"
                else "the link was lost (unplugged?)"
            )
            task = asyncio.get_running_loop().create_task(
                self._forget(dev, reason), name=f"hw-lost {dev.id}"
            )
            self._background.add(task)
            task.add_done_callback(self._background.discard)

    def _emit(self, event: HwEvent) -> None:
        for session, listener in list(self._listeners.items()):
            try:
                listener(event)
            except Exception:
                log.exception("hardware event listener of session %s failed", session)


async def _call(device_id: str, request: Awaitable[Any]) -> Any:
    """A device request, its failures as ``HardwareError``."""
    try:
        return await request
    except Nacked as exc:
        raise HardwareError("HW_FAULT", f"{device_id}: {exc}") from exc
    except RequestTimeout as exc:
        raise HardwareError("HW_TIMEOUT", f"{device_id}: {exc}") from exc
    except DeviceError as exc:
        raise HardwareError("HW_NOT_CONNECTED", f"{device_id}: {exc}") from exc


def _faults_of(status: Status) -> dict[int | None, str]:
    """The faults a ``STATUS`` reports: per channel, or ``ESTOP`` for the whole device."""
    faults: dict[int | None, str] = {
        ch: c.fault for ch, c in enumerate(status.channels) if c.fault is not None
    }
    if status.state == "estop" and not faults:
        faults[None] = "ESTOP"
    return faults


def _tcp_address(spec: ConnectSpec) -> str:
    """``host:port`` of a ``tcp`` connection, the default port filled in."""
    return format_address(str(spec.host), DEFAULT_TCP_PORT if spec.port is None else int(spec.port))


def _connect_error(spec: ConnectSpec, exc: Exception) -> HardwareError:
    if spec.transport == "tcp":
        where = _tcp_address(spec)
        speaks = "Is it running Robotic Simulator firmware?"
    else:
        where = str(spec.port or spec.transport)
        speaks = f"Is it running Robotic Simulator firmware at {spec.baud} baud?"
    if isinstance(exc, ProtocolMismatch):
        return HardwareError("HW_NOT_CONNECTED", f"{where}: {exc}")
    if isinstance(exc, RequestTimeout):
        return HardwareError("HW_TIMEOUT", f"{where} didn't answer the handshake. {speaks} ({exc})")
    if spec.transport == "tcp" and isinstance(exc, ClientClosed):
        # A device that resets a second client may lose its "# busy" line on the way.
        return HardwareError(
            "HW_NOT_CONNECTED",
            f"{where} closed the connection before the handshake finished. Is another "
            f"computer connected to it? {speaks}",
        )
    return HardwareError("HW_NOT_CONNECTED", f"{where}: {exc}")
