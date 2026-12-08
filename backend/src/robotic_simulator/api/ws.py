"""``WS /ws``: one ``RobotSession`` per connection (docs/WEBSOCKET_API.md).

Per connection, four tasks share the socket:

- the **reader** parses and validates each message. ``hw.stop`` is handled
  at once, in a task of its own, so it never waits behind anything queued
  (SAFETY.md rule 10); every other message goes to the worker;
- the **worker** handles the messages in order: ``hw.*`` through
  ``SessionHardware`` (``session/hardware.py``), the rest (and ``hw.jog``)
  through ``RobotSession``, and queues the replies. Leaving hardware mode and
  loading a robot first release the hardware (``STOP`` ``disable``);
- the **streamer** sends a ``state`` message at ``STATE_RATE_HZ`` while the
  joints are moving, then one last one when they stop. In hardware mode it
  sends one at ``HARDWARE_STATE_RATE_HZ`` all the time: the measured joints
  move whether or not this session commanded them;
- the **writer** is the only task that sends, so messages never interleave.

Hardware events (``hw.device``, ``hw.status``, ``hw.telemetry``,
``hw.fault``) are queued for the writer as they happen. When the socket
closes, the session detaches from the ``DeviceManager``, which stops what it
controlled (SAFETY.md rule 5).

The sessions do the work; this module only moves JSON.
"""

from __future__ import annotations

import asyncio
import contextlib
import json
from collections.abc import Callable
from typing import Any

from fastapi import APIRouter, WebSocket, WebSocketDisconnect
from pydantic import BaseModel, ValidationError

from robotic_simulator.api import schemas as s
from robotic_simulator.hardware.manager import DeviceManager
from robotic_simulator.model import RobotCatalog
from robotic_simulator.session import RobotSession
from robotic_simulator.session.hardware import SessionHardware

STATE_RATE_HZ = 60.0
HARDWARE_STATE_RATE_HZ = 30.0
STOP_GRACE_S = 1.0
"""How long a closing socket waits for its ``hw.stop`` requests still in flight."""
TELEMETRY_BACKLOG = 64
"""``hw.telemetry`` (and hardware-mode ``state``) is dropped while this many messages
wait to be sent (a slow client)."""
_CLOSING: set[asyncio.Task[None]] = set()
"""Closing sessions' hardware work, kept referenced until it finishes."""


def _error(code: s.ErrorCode, message: str, re: str | None = None, **kw: Any) -> s.ErrorMessage:
    return s.ErrorMessage(re=re, code=code, message=message, **kw)


def _not_available_yet(msg: BaseModel, replies: list[BaseModel]) -> list[BaseModel]:
    """A valid request whose handler hasn't landed yet (the contract comes first,
    Phase 5 P5-T1) answers ``NOT_AVAILABLE``, not ``BAD_MESSAGE``."""
    match replies:
        case [s.ErrorMessage(code="BAD_MESSAGE", message=text)] if text.startswith(
            "unhandled message type"
        ):
            kind = getattr(msg, "type", "?")
            return [
                _error(
                    "NOT_AVAILABLE",
                    f"'{kind}' isn't available in this version yet",
                    re=getattr(msg, "id", None),
                )
            ]
    return replies


def parse_client_message(text: str) -> BaseModel:
    """A validated client message, or the ``error`` message to send back."""
    try:
        data = json.loads(text)
    except ValueError as exc:
        return _error("BAD_MESSAGE", f"invalid JSON: {exc}")
    if not isinstance(data, dict):
        return _error("BAD_MESSAGE", "a message must be a JSON object")
    re = data.get("id") if isinstance(data.get("id"), str) else None
    if data.get("v") not in s.SUPPORTED_API_VERSIONS:
        return _error(
            "UNSUPPORTED_VERSION",
            f"unsupported API version {data.get('v')!r}",
            re=re,
            hint=f'This server speaks v{s.API_VERSION}; send "v": {s.API_VERSION}',
        )
    if data.get("type") not in s.CLIENT_MESSAGE_TYPES:
        return _error(
            "BAD_MESSAGE",
            f"unknown message type {data.get('type')!r}",
            re=re,
            details=list(s.CLIENT_MESSAGE_TYPES),
        )
    try:
        return s.client_message_adapter.validate_python(data)
    except ValidationError as exc:
        details = [
            f"{'.'.join(str(p) for p in err['loc'][1:]) or '(message)'}: {err['msg']}"
            for err in exc.errors()
        ]
        return _error("BAD_MESSAGE", f"invalid '{data['type']}' message", re=re, details=details)


class _Connection:
    def __init__(self, websocket: WebSocket, session: RobotSession, manager: DeviceManager) -> None:
        self.ws = websocket
        self.session = session
        self.outbox: asyncio.Queue[BaseModel] = asyncio.Queue()
        self.inbox: asyncio.Queue[BaseModel] = asyncio.Queue()
        self.lock = asyncio.Lock()  # one RobotSession call at a time
        self.wake = asyncio.Event()  # set when the joints start moving
        self.hw = SessionHardware(
            manager, session, self.push, on_control_lost=self._control_lost, lock=self.lock
        )
        session.hardware_check = self.hw.check_hardware_mode
        self._background: set[asyncio.Task[None]] = set()
        self._stops: set[asyncio.Task[None]] = set()
        """``hw.stop`` in flight: awaited, never cancelled, when the socket closes."""
        self.dropped_telemetry = 0

    def push(self, msg: BaseModel) -> None:
        """Queue a message for the writer (the event loop's thread only)."""
        if isinstance(msg, s.HwTelemetry) and self.outbox.qsize() >= TELEMETRY_BACKLOG:
            self.dropped_telemetry += 1
            return
        self.outbox.put_nowait(msg)

    async def run(self) -> None:
        self.hw.attach()
        tasks = [
            asyncio.create_task(self.reader()),
            asyncio.create_task(self.worker()),
            asyncio.create_task(self.streamer()),
            asyncio.create_task(self.writer()),
        ]
        try:
            # The reader ends on disconnect; the writer ends if a send fails.
            await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        finally:
            for task in (*tasks, *self._background):
                task.cancel()
            # The STOPs must go out even if this handler is cancelled (server
            # shutdown, a test client): the closing work runs in a task of its
            # own, referenced until done, and is only ever awaited shielded.
            closing = asyncio.create_task(self._close_hardware())
            _CLOSING.add(closing)
            closing.add_done_callback(_CLOSING.discard)
            for task in (*tasks, *self._background):
                with contextlib.suppress(asyncio.CancelledError, WebSocketDisconnect):
                    await task
            await asyncio.shield(closing)

    async def _close_hardware(self) -> None:
        """Let ``hw.stop`` requests in flight finish, then detach: the manager
        STOPs what this session controlled (SAFETY.md rule 5)."""
        if self._stops:
            await asyncio.wait(self._stops, timeout=STOP_GRACE_S)
        await self.hw.close()

    def _spawn(self, coro: Any, into: set[asyncio.Task[None]] | None = None) -> None:
        group = self._background if into is None else into
        task = asyncio.create_task(coro)
        group.add(task)
        task.add_done_callback(group.discard)

    async def reader(self) -> None:
        with contextlib.suppress(WebSocketDisconnect):
            while True:
                msg = parse_client_message(await self.ws.receive_text())
                if isinstance(msg, s.ErrorMessage):
                    self.push(msg)
                elif isinstance(msg, s.HwStop):
                    self._spawn(self._stop(msg), into=self._stops)  # ahead of everything
                else:
                    self.inbox.put_nowait(msg)

    async def _stop(self, msg: s.HwStop) -> None:
        for reply in await self._guarded(msg, self.hw.stop(msg)):
            self.push(reply)

    async def worker(self) -> None:
        while True:
            msg = await self.inbox.get()
            replies = await self._guarded(msg, self._handle(msg))
            for reply in replies:
                self.push(reply)
            if any(_streams(r) for r in replies) or self.session.busy():
                self.wake.set()

    async def _handle(self, msg: BaseModel) -> list[BaseModel]:
        kind = getattr(msg, "type", "")
        # hw.* and analysis.* (recordings live with the hardware session, Phase 5)
        if kind.startswith(("hw.", "analysis.")) and not isinstance(msg, s.HwJog):
            return _not_available_yet(msg, await self.hw.handle(msg))
        leaving = isinstance(msg, s.SessionSetMode) and msg.mode == "simulation"
        if (leaving and self.session.mode == "hardware") or (
            isinstance(msg, s.SessionLoadRobot)
            and (self.session.enabled or self.session.hardware is not None)
        ):
            await self.hw.release(stop=True)  # STOP (disable) first
        async with self.lock:
            if isinstance(msg, s.SessionSetMode):
                # In the loop's thread: hardware mode may take control of a
                # device, and the manager's events must stay on this thread.
                replies = self.session.handle(msg)
            else:
                replies = await asyncio.to_thread(self.session.handle, msg)
        if isinstance(msg, s.SessionHello):
            replies = [*replies, *self.hw.devices()]
        elif any(isinstance(r, s.SessionRobotLoaded) for r in replies):
            replies = [*replies, *self.hw.robot_loaded()]
        return replies

    @staticmethod
    async def _guarded(msg: BaseModel, call: Any) -> list[BaseModel]:
        try:
            return list(await call)
        except Exception as exc:  # a bug, not the client's fault
            return [_error("INTERNAL_ERROR", repr(exc), re=getattr(msg, "id", None))]

    def _control_lost(self) -> None:
        """The session is in hardware mode but no longer controls a device."""

        async def back_to_simulation() -> None:
            if self.session.mode != "hardware" or self.hw.controls_a_device():
                return
            await self.hw.release(stop=True)  # whatever is still connected gets STOP
            async with self.lock:
                if self.session.mode != "hardware" or self.hw.controls_a_device():
                    return
                self.session.mode = "simulation"
            self.push(s.SessionMode(mode="simulation"))

        self._spawn(back_to_simulation())

    async def streamer(self) -> None:
        while True:
            await self.wake.wait()
            self.wake.clear()
            while True:
                hardware = self.session.mode == "hardware"
                await asyncio.sleep(1.0 / (HARDWARE_STATE_RATE_HZ if hardware else STATE_RATE_HZ))
                async with self.lock:
                    state = self.session.state()
                    events = self.session.drain_events()  # program.progress, … (Phase 7)
                for event in events:
                    self.outbox.put_nowait(event)
                if state is None:
                    break
                if state.mode == "hardware":
                    if self.outbox.qsize() < TELEMETRY_BACKLOG:
                        self.outbox.put_nowait(state)
                    continue  # all the time in hardware mode
                self.outbox.put_nowait(state)
                if not any(state.qd) and not self.session.busy():
                    break  # that was the final, resting state

    async def writer(self) -> None:
        while True:
            msg = await self.outbox.get()
            await self.ws.send_json(s.dump(msg))


def _streams(reply: BaseModel) -> bool:
    """Whether ``reply`` starts the state stream: the joints move, or hardware mode."""
    if isinstance(reply, s.State):
        return reply.mode == "hardware" or any(reply.qd)
    return isinstance(reply, s.SessionMode) and reply.mode == "hardware"


def create_ws_router(
    catalog: RobotCatalog,
    session_factory: Callable[[RobotCatalog], RobotSession] = RobotSession,
    manager: DeviceManager | None = None,
) -> APIRouter:
    """The ``/ws`` route. Every connection shares ``manager`` (one per backend);
    the app shuts it down on exit (``api/app.py``)."""
    router = APIRouter()
    devices = manager if manager is not None else DeviceManager()

    @router.websocket("/ws")
    async def ws_endpoint(websocket: WebSocket) -> None:
        await websocket.accept()
        await _Connection(websocket, session_factory(catalog), devices).run()

    return router
