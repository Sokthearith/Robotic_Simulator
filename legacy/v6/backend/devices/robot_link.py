"""
RobotLink: the DCLabRobot protocol on top of an open device connection.

The DeviceManager hands every received protocol frame to handle_frame(). This
class keeps the board's state (library info, hardware configuration, status,
latest telemetry, faults), answers requests with sequence numbers and sends a
heartbeat so the board's 500 ms watchdog only stops the motors when the studio
really goes silent.

Boards without the library never send frames: detected stays False and the
connection behaves exactly like a plain serial monitor.
"""

import asyncio
import math
import time
from collections import deque
from typing import Any, Awaitable, Callable, Dict, List, Optional

from . import dclab_protocol

Broadcast = Callable[[str, Dict[str, Any]], Awaitable[None]]
Writer = Callable[[bytes], Awaitable[None]]

HEARTBEAT_SECONDS = 0.2
HELLO_RETRY_SECONDS = 1.0
HELLO_ATTEMPTS = 6
TELEMETRY_BROADCAST_SECONDS = 0.05
FAULT_HISTORY = 30

COMMANDS = {
    # browser command -> (device type, needs joint, needs value)
    "enable": ("ENABLE", False, False),
    "disable": ("DISABLE", False, False),
    "stop": ("STOP", False, False),
    "clear_fault": ("CLEAR_FAULT", False, False),
    "zero": ("ZERO", True, False),
    "position": ("POS", True, True),
    "velocity": ("VEL", True, True),
}


class DeviceRequestError(Exception):
    def __init__(self, code: str, message: str):
        super().__init__(message)
        self.code = code
        self.message = message


class RobotLink:
    def __init__(self, broadcast: Broadcast, writer: Writer):
        self._broadcast = broadcast
        self._write = writer
        self._seq = 0
        self._pending: Dict[int, asyncio.Future] = {}
        self._pending_kind: Dict[int, str] = {}
        self._tasks: List[asyncio.Task] = []
        self._last_telemetry_broadcast = 0.0
        self.on_restart_expected: Optional[Callable[[], None]] = None
        self._reset_state()

    # ------------------------------------------------------------------ state
    def _reset_state(self) -> None:
        self.connected = False
        self.detected = False
        self.hello: Dict[str, Any] = {}
        self.config: Optional[Dict[str, Any]] = None
        self.config_source: Optional[str] = None
        self.status: Dict[str, Any] = {}
        self.telemetry: Optional[Dict[str, Any]] = None
        self.faults: deque = deque(maxlen=FAULT_HISTORY)
        self.bad_frames = 0
        self.restarting = False

    def snapshot(self) -> Dict[str, Any]:
        return {
            "connected": self.connected,
            "detected": self.detected,
            "hello": self.hello,
            "config": self.config,
            "config_source": self.config_source,
            "status": self.status,
            "faults": list(self.faults),
            "bad_frames": self.bad_frames,
            "restarting": self.restarting,
        }

    async def _publish(self) -> None:
        await self._broadcast("robot.state", self.snapshot())

    # ------------------------------------------------------------- lifecycle
    async def on_connected(self) -> None:
        await self.on_disconnected(quiet=True)
        restarting = self.restarting
        self._reset_state()
        self.connected = True
        self.restarting = restarting
        self._tasks = [
            asyncio.create_task(self._hello_loop()),
            asyncio.create_task(self._heartbeat_loop()),
        ]
        await self._publish()

    async def on_disconnected(self, quiet: bool = False) -> None:
        for task in self._tasks:
            task.cancel()
        self._tasks = []
        for future in self._pending.values():
            if not future.done():
                future.set_exception(DeviceRequestError("disconnected", "Device disconnected"))
        self._pending.clear()
        self._pending_kind.clear()
        if not quiet:
            restarting = self.restarting
            self._reset_state()
            self.restarting = restarting
            await self._publish()

    async def _hello_loop(self) -> None:
        await asyncio.sleep(0.4)
        for _ in range(HELLO_ATTEMPTS):
            if self.detected:
                return
            try:
                await self._send({"t": "HELLO", "s": self._next_seq()})
            except Exception:
                return
            await asyncio.sleep(HELLO_RETRY_SECONDS)

    async def _heartbeat_loop(self) -> None:
        while True:
            await asyncio.sleep(HEARTBEAT_SECONDS)
            if self.detected:
                try:
                    await self._send({"t": "HB"})
                except Exception:
                    pass

    # ------------------------------------------------------------- incoming
    async def handle_frame(self, message: Dict[str, Any]) -> None:
        kind = message.get("t")
        reply_to = message.get("re")

        if kind == "TEL":
            self.telemetry = self._telemetry_payload(message)
            now = time.monotonic()
            if now - self._last_telemetry_broadcast >= TELEMETRY_BROADCAST_SECONDS:
                self._last_telemetry_broadcast = now
                await self._broadcast("robot.telemetry", self.telemetry)
            return

        if kind == "HELLO":
            first = not self.detected
            self.detected = True
            self.restarting = False
            self.hello = {k: v for k, v in message.items() if k not in ("t", "re")}
            self._resolve(reply_to, message)
            await self._publish()
            if first or reply_to is None:
                self._tasks.append(asyncio.create_task(self._fetch_config()))
            return

        if kind == "CONFIG":
            self.config = message.get("cfg")
            self.config_source = message.get("src")
            self._resolve(reply_to, message)
            await self._publish()
            return

        if kind == "STATUS":
            self.status = {k: v for k, v in message.items() if k != "t"}
            await self._publish()
            return

        if kind == "FAULT":
            joint_index = message.get("j")
            names = self.hello.get("joints") or []
            fault = {
                "time": time.time(),
                "joint": joint_index,
                "joint_name": names[joint_index] if isinstance(joint_index, int) and 0 <= joint_index < len(names) else None,
                "code": message.get("code"),
                "message": message.get("msg"),
            }
            self.faults.appendleft(fault)
            await self._broadcast("robot.fault", fault)
            await self._publish()
            return

        if kind in ("ACK", "NACK", "SCAN"):
            self._resolve(reply_to, message)

    def note_bad_frame(self) -> None:
        self.bad_frames += 1

    @staticmethod
    def _telemetry_payload(message: Dict[str, Any]) -> Dict[str, Any]:
        joints = []
        for row in message.get("j") or []:
            if not isinstance(row, list) or len(row) < 5:
                continue
            pos, vel, state, error, flags = row[:5]
            flags = int(flags or 0)
            joints.append({
                "pos": pos,
                "vel": vel,
                "state": state,
                "error": error,
                "online": bool(flags & 1),
                "enabled": bool(flags & 2),
                "motor": bool(flags & 4),
                "fault": bool(flags & 8),
            })
        return {"ms": message.get("ms"), "joints": joints}

    def _resolve(self, reply_to: Any, message: Dict[str, Any]) -> None:
        if not isinstance(reply_to, int):
            return
        future = self._pending.pop(reply_to, None)
        kind = self._pending_kind.pop(reply_to, None)
        if future is None or future.done():
            return
        if message.get("t") == "ACK" and kind in ("SET_CONFIG", "CLEAR_CONFIG"):
            # Mark the restart now, before any later frame (the board's next HELLO) is handled
            self._expect_restart()
        if message.get("t") == "NACK":
            future.set_exception(DeviceRequestError(message.get("code") or "nack", message.get("msg") or "Device refused the command"))
        else:
            future.set_result(message)

    # ------------------------------------------------------------- outgoing
    def _next_seq(self) -> int:
        self._seq = (self._seq + 1) % 65536
        return self._seq

    async def _send(self, message: Dict[str, Any]) -> None:
        await self._write(dclab_protocol.encode(message))

    async def request(self, kind: str, timeout: float = 1.5, **fields: Any) -> Dict[str, Any]:
        if not self.connected:
            raise DeviceRequestError("not_connected", "Connect to the board first.")
        if not self.detected:
            raise DeviceRequestError("no_library", "The board is not running the DCLabRobot library.")
        seq = self._next_seq()
        future = asyncio.get_running_loop().create_future()
        self._pending[seq] = future
        self._pending_kind[seq] = kind
        try:
            await self._send({"t": kind, "s": seq, **fields})
            return await asyncio.wait_for(future, timeout)
        except asyncio.TimeoutError:
            raise DeviceRequestError("timeout", f"The board did not answer {kind}.")
        finally:
            self._pending.pop(seq, None)
            self._pending_kind.pop(seq, None)

    async def _fetch_config(self) -> None:
        try:
            await self.request("GET_CONFIG", timeout=2.0)
        except DeviceRequestError:
            pass

    # ------------------------------------------------------- browser actions
    async def command(self, cmd: str, joint: Any = None, value: Any = None) -> Dict[str, Any]:
        if cmd not in COMMANDS:
            raise DeviceRequestError("bad_value", f"Unknown command '{cmd}'")
        kind, needs_joint, needs_value = COMMANDS[cmd]
        fields: Dict[str, Any] = {}
        if joint is not None:
            if not isinstance(joint, int) or joint < 0:
                raise DeviceRequestError("bad_value", "joint must be a joint index")
            fields["j"] = joint
        elif needs_joint:
            raise DeviceRequestError("bad_value", "Choose a joint")
        if needs_value:
            try:
                number = float(value)
            except (TypeError, ValueError):
                raise DeviceRequestError("bad_value", "value must be a number")
            if not math.isfinite(number):
                raise DeviceRequestError("bad_value", "value must be a finite number")
            fields["v"] = number
        return await self.request(kind, **fields)

    async def apply_config(self, config: Dict[str, Any]) -> Dict[str, Any]:
        if not isinstance(config, dict):
            raise DeviceRequestError("bad_value", "config must be an object")
        if len(dclab_protocol.encode({"t": "SET_CONFIG", "s": 0, "cfg": config})) > 1900:
            raise DeviceRequestError("too_large", "Configuration is too large for the board (shorten joint names).")
        return await self.request("SET_CONFIG", timeout=3.0, cfg=config)

    async def clear_config(self) -> Dict[str, Any]:
        return await self.request("CLEAR_CONFIG", timeout=3.0)

    def _expect_restart(self) -> None:
        self.restarting = True
        self.detected = False
        self.hello = {}
        self.config = None
        self.telemetry = None
        if self.on_restart_expected is not None:
            self.on_restart_expected()
        self._tasks.append(asyncio.create_task(self._publish()))

    async def scan(self) -> Dict[str, Any]:
        return await self.request("SCAN", timeout=2.0)

    async def set_telemetry_rate(self, hz: Any) -> Dict[str, Any]:
        try:
            rate = float(hz)
        except (TypeError, ValueError):
            raise DeviceRequestError("bad_value", "hz must be a number")
        return await self.request("TEL_RATE", hz=max(0.0, min(rate, 200.0)))
