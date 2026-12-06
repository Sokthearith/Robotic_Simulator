"""``WS /ws``: one ``RobotSession`` per connection (docs/WEBSOCKET_API.md).

Per connection, three tasks share the socket:

- the **reader** parses and validates each message, hands it to the session
  and queues the replies;
- the **streamer** sends a ``state`` message at ``STATE_RATE_HZ`` while the
  joints are moving, then one last one when they stop;
- the **writer** is the only task that sends, so messages never interleave.

The session does the work; this module only moves JSON.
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
from robotic_simulator.model import RobotCatalog
from robotic_simulator.session import RobotSession

STATE_RATE_HZ = 60.0


def _error(code: s.ErrorCode, message: str, re: str | None = None, **kw: Any) -> s.ErrorMessage:
    return s.ErrorMessage(re=re, code=code, message=message, **kw)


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
    def __init__(self, websocket: WebSocket, session: RobotSession) -> None:
        self.ws = websocket
        self.session = session
        self.outbox: asyncio.Queue[BaseModel] = asyncio.Queue()
        self.lock = asyncio.Lock()  # one session call at a time
        self.wake = asyncio.Event()  # set when the joints start moving

    async def run(self) -> None:
        tasks = [
            asyncio.create_task(self.reader()),
            asyncio.create_task(self.streamer()),
            asyncio.create_task(self.writer()),
        ]
        try:
            # The reader ends on disconnect; the writer ends if a send fails.
            await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        finally:
            for task in tasks:
                task.cancel()
            for task in tasks:
                with contextlib.suppress(asyncio.CancelledError, WebSocketDisconnect):
                    await task

    async def reader(self) -> None:
        with contextlib.suppress(WebSocketDisconnect):
            while True:
                msg = parse_client_message(await self.ws.receive_text())
                if isinstance(msg, s.ErrorMessage):
                    replies: list[BaseModel] = [msg]
                else:
                    async with self.lock:
                        try:
                            replies = await asyncio.to_thread(self.session.handle, msg)
                        except Exception as exc:  # a bug, not the client's fault
                            replies = [
                                _error("INTERNAL_ERROR", repr(exc), re=getattr(msg, "id", None))
                            ]
                for reply in replies:
                    self.outbox.put_nowait(reply)
                if any(isinstance(r, s.State) and any(r.qd) for r in replies):
                    self.wake.set()

    async def streamer(self) -> None:
        period = 1.0 / STATE_RATE_HZ
        while True:
            await self.wake.wait()
            self.wake.clear()
            while True:
                await asyncio.sleep(period)
                async with self.lock:
                    state = self.session.state()
                if state is None:
                    break
                self.outbox.put_nowait(state)
                if not any(state.qd):
                    break  # that was the final, resting state

    async def writer(self) -> None:
        while True:
            msg = await self.outbox.get()
            await self.ws.send_json(s.dump(msg))


def create_ws_router(
    catalog: RobotCatalog,
    session_factory: Callable[[RobotCatalog], RobotSession] = RobotSession,
) -> APIRouter:
    router = APIRouter()

    @router.websocket("/ws")
    async def ws_endpoint(websocket: WebSocket) -> None:
        await websocket.accept()
        await _Connection(websocket, session_factory(catalog)).run()

    return router
