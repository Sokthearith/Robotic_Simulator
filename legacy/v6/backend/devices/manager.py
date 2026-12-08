"""
DeviceManager: owns the hardware connection, independent of any browser tab.

The connection lives here in Python, so the browser can move between the
start screen and the simulator without dropping the link. State machine:

    disconnected -> connecting -> connected -> disconnected
                         |-> error            |-> error (link lost)

Generic link handling lives here. Lines that are DCLabRobot protocol frames
(see dclab_protocol.py) go to RobotLink; every other line is shown in the log,
so boards without the library still work as a plain serial monitor.
"""

import asyncio
import threading
import time
from collections import deque
from typing import Any, Awaitable, Callable, Dict, List, Optional

from . import dclab_protocol
from .robot_link import RobotLink
from .transports.serial_transport import SERIAL_AVAILABLE, SerialTransport

Broadcast = Callable[[str, Dict[str, Any]], Awaitable[None]]

BAUD_MIN, BAUD_MAX = 300, 4_000_000
LOG_FLUSH_SECONDS = 0.05
LOG_HISTORY = 200
LOG_MAX_LINES_PER_FLUSH = 60
LOG_MAX_LINE = 400
PARTIAL_MAX = 16384          # longest line kept whole (protocol frames can be ~2 KB)
RESTART_RECONNECT_SECONDS = 12.0


class DeviceManager:
    def __init__(self, broadcast: Broadcast):
        self._broadcast = broadcast
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._transport: Optional[SerialTransport] = None
        self._generation = 0
        self._lock = asyncio.Lock()
        self._rx_lock = threading.Lock()
        self._rx_buffer = bytearray()
        self._partial = ""
        self._flush_task: Optional[asyncio.Task] = None
        self.log_history: deque = deque(maxlen=LOG_HISTORY)
        self.port_info: Dict[str, Any] = {}
        self.state: Dict[str, Any] = self._blank_state()
        self.robot = RobotLink(broadcast, self.write)
        self.robot.on_restart_expected = self._expect_restart
        self._reconnect_until = 0.0
        self._reconnect_task: Optional[asyncio.Task] = None

    # ------------------------------------------------------------------ state
    @staticmethod
    def _blank_state() -> Dict[str, Any]:
        return {
            "state": "disconnected",
            "transport": None,
            "port": None,
            "baud": None,
            "error": None,
            "since": time.time(),
            "bytes_rx": 0,
            "bytes_tx": 0,
            "device": {},
        }

    def snapshot(self) -> Dict[str, Any]:
        snap = dict(self.state)
        if self._transport is not None and snap["state"] == "connected":
            snap["bytes_rx"] = self._transport.bytes_rx
            snap["bytes_tx"] = self._transport.bytes_tx
        snap["serial_available"] = SERIAL_AVAILABLE
        return snap

    async def _set_state(self, **changes) -> None:
        self.state.update(changes)
        self.state["since"] = time.time()
        await self._broadcast("device.state", self.snapshot())

    # ------------------------------------------------------------- lifecycle
    def start(self) -> None:
        self._loop = asyncio.get_running_loop()
        self._flush_task = asyncio.create_task(self._flush_loop())

    async def shutdown(self) -> None:
        if self._flush_task is not None:
            self._flush_task.cancel()
        await self.disconnect(quiet=True)

    # ------------------------------------------------------------ operations
    async def connect(self, transport: str, port: str, baud: int, port_info: Dict[str, Any]) -> Dict[str, Any]:
        if transport != "serial":
            raise ValueError(f"Transport '{transport}' is not available yet (only USB Serial).")
        if not SERIAL_AVAILABLE:
            raise ValueError("Serial driver missing. Install it with: pip install pyserial")
        if not isinstance(port, str) or not port.strip():
            raise ValueError("Choose a serial port first.")
        try:
            baud = int(baud)
        except (TypeError, ValueError):
            raise ValueError("Baud rate must be a whole number.")
        if not BAUD_MIN <= baud <= BAUD_MAX:
            raise ValueError(f"Baud rate must be between {BAUD_MIN} and {BAUD_MAX}.")

        async with self._lock:
            if self.state["state"] in ("connecting", "connected"):
                raise ValueError(f"Already connected to {self.state['port']}. Disconnect first.")

            self._generation += 1
            generation = self._generation
            self.port_info = port_info or {}
            device = {
                "description": self.port_info.get("description"),
                "vendor": self.port_info.get("vendor"),
                "hint": self.port_info.get("hint"),
                "kind": self.port_info.get("kind"),
                "vid": self.port_info.get("vid"),
                "pid": self.port_info.get("pid"),
            }
            self._reset_log()
            await self._set_state(state="connecting", transport=transport, port=port, baud=baud,
                                  error=None, bytes_rx=0, bytes_tx=0, device=device)

            self._reconnect_until = 0.0
            if not await self._open_link(port, baud, generation):
                return self.snapshot()
            return self.snapshot()

    async def _open_link(self, port: str, baud: int, generation: int) -> bool:
        link = SerialTransport(
            port, baud,
            on_data=self._on_data_threadsafe,
            on_close=lambda err, g=generation: self._on_close_threadsafe(g, err),
        )
        try:
            await asyncio.to_thread(link.open)
        except Exception as exc:
            await self._set_state(state="error", error=str(exc))
            return False

        self._transport = link
        await self._set_state(state="connected", error=None)
        await self.robot.on_connected()
        return True

    async def write(self, data: bytes) -> None:
        link = self._transport
        if link is None or self.state["state"] != "connected":
            raise RuntimeError("Not connected")
        await asyncio.to_thread(link.write, data)

    def _expect_restart(self) -> None:
        """The board is about to restart (new configuration). Native-USB boards drop
        their COM port while rebooting, so reconnect automatically for a few seconds."""
        self._reconnect_until = time.time() + RESTART_RECONNECT_SECONDS

    async def disconnect(self, quiet: bool = False) -> Dict[str, Any]:
        if self._reconnect_task is not None:
            self._reconnect_task.cancel()
            self._reconnect_task = None
        self._reconnect_until = 0.0
        async with self._lock:
            link = self._transport
            self._transport = None
            self._generation += 1  # ignore the close callback from this deliberate close
            if link is not None:
                await asyncio.to_thread(link.close)
                await self._flush_now()
            await self.robot.on_disconnected()
            if not quiet or self.state["state"] != "disconnected":
                keep = {k: self.state.get(k) for k in ("transport", "port", "baud", "device")}
                self.state = self._blank_state()
                self.state.update(keep)
                if not quiet:
                    await self._broadcast("device.state", self.snapshot())
            return self.snapshot()

    # ------------------------------------------------------ transport events
    def _on_data_threadsafe(self, chunk: bytes) -> None:
        with self._rx_lock:
            self._rx_buffer.extend(chunk)

    def _on_close_threadsafe(self, generation: int, error: Optional[str]) -> None:
        if self._loop is not None:
            self._loop.call_soon_threadsafe(
                lambda: asyncio.ensure_future(self._handle_unexpected_close(generation, error))
            )

    async def _handle_unexpected_close(self, generation: int, error: Optional[str]) -> None:
        async with self._lock:
            if generation != self._generation:
                return  # stale callback (user disconnected or reconnected meanwhile)
            link = self._transport
            self._transport = None
            if link is not None:
                self.state["bytes_rx"] = link.bytes_rx
                self.state["bytes_tx"] = link.bytes_tx
            await self._flush_now()
            if time.time() < self._reconnect_until and self.state.get("port"):
                await self.robot.on_disconnected(quiet=True)
                await self._set_state(state="connecting", error=None)
                self._reconnect_task = asyncio.create_task(self._reconnect_after_restart())
                return
            await self.robot.on_disconnected()
            if error:
                await self._set_state(state="error", error=error)
            else:
                await self._set_state(state="disconnected", error=None)

    async def _reconnect_after_restart(self) -> None:
        port, baud = self.state["port"], self.state["baud"]
        while time.time() < self._reconnect_until:
            await asyncio.sleep(0.7)
            async with self._lock:
                if self.state["state"] != "connecting" or self._transport is not None:
                    return
                self._generation += 1
                link = SerialTransport(
                    port, baud,
                    on_data=self._on_data_threadsafe,
                    on_close=lambda err, g=self._generation: self._on_close_threadsafe(g, err),
                )
                try:
                    await asyncio.to_thread(link.open)
                except Exception:
                    continue
                self._transport = link
                await self._set_state(state="connected", error=None)
                await self.robot.on_connected()
                return
        async with self._lock:
            if self.state["state"] == "connecting" and self._transport is None:
                await self.robot.on_disconnected()
                await self._set_state(state="error", error=f"{port} did not come back after the board restarted. Reconnect manually.")

    # ------------------------------------------------------------- data log
    def _reset_log(self) -> None:
        with self._rx_lock:
            self._rx_buffer.clear()
        self._partial = ""
        self.log_history.clear()

    async def _flush_loop(self) -> None:
        while True:
            await asyncio.sleep(LOG_FLUSH_SECONDS)
            try:
                await self._flush_now()
            except Exception:
                pass

    async def _flush_now(self) -> None:
        with self._rx_lock:
            if not self._rx_buffer:
                return
            data = bytes(self._rx_buffer)
            self._rx_buffer.clear()
        text = self._partial + data.decode("utf-8", errors="replace")
        text = text.replace("\r\n", "\n").replace("\r", "\n")
        parts = text.split("\n")
        self._partial = parts.pop()
        if len(self._partial) > PARTIAL_MAX:  # binary stream / no newlines: emit anyway
            parts.append(self._partial)
            self._partial = ""
        lines: List[str] = []
        for line in parts:
            kind, message = dclab_protocol.decode(line)
            if kind == "frame":
                await self.robot.handle_frame(message)
            elif kind == "bad":
                self.robot.note_bad_frame()
            else:
                lines.append(line[:LOG_MAX_LINE])
        if not lines:
            return
        dropped = max(0, len(lines) - LOG_MAX_LINES_PER_FLUSH)
        lines = lines[-LOG_MAX_LINES_PER_FLUSH:]
        self.log_history.extend(lines)
        await self._broadcast("device.log", {
            "lines": lines,
            "dropped": dropped,
            "bytes_rx": self._transport.bytes_rx if self._transport else self.state.get("bytes_rx", 0),
        })
