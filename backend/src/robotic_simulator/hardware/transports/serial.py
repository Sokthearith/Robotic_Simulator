"""Serial ports (USB CDC, USB-UART bridges, pseudo-terminals) on asyncio (ADR-0008).

Uses ``pyserial-asyncio-fast``. Open with ``await SerialTransport.open(port, baud)``;
errors come back as ``TransportError`` with a message a beginner can act on
(port missing, port busy, no permission).
"""

from __future__ import annotations

import asyncio
import errno
import sys
from typing import Any

import serial
import serial_asyncio_fast

from robotic_simulator.hardware.transports.base import Transport, TransportClosed, TransportError

DEFAULT_BAUD = 921_600
"""As in HARDWARE_ABSTRACTION.md and ADR-0007. USB CDC ignores it; UART bridges use it."""
READ_SIZE = 4096


class SerialTransport(Transport):
    kind = "serial"

    def __init__(
        self,
        port: str,
        baud: int,
        reader: asyncio.StreamReader,
        writer: asyncio.StreamWriter,
    ) -> None:
        self.port = port
        self.baud = baud
        self._reader = reader
        self._writer = writer
        self._closed = False

    @classmethod
    async def open(cls, port: str, baud: int = DEFAULT_BAUD) -> SerialTransport:
        """Open ``port`` (e.g. ``/dev/ttyUSB0``, ``COM3``) at ``baud``, 8N1, no flow control."""
        try:
            reader, writer = await serial_asyncio_fast.open_serial_connection(
                url=port, baudrate=baud, exclusive=sys.platform != "win32"
            )
        except (serial.SerialException, OSError) as exc:
            raise TransportError(_explain(port, exc)) from exc
        return cls(port, baud, reader, writer)

    @property
    def closed(self) -> bool:
        return self._closed

    async def read(self) -> bytes:
        if self._closed:
            raise TransportClosed(f"{self.port}: port closed")
        try:
            data = await self._reader.read(READ_SIZE)
        except (serial.SerialException, OSError) as exc:
            await self.close()
            raise TransportClosed(f"{self.port}: the port stopped working ({exc})") from exc
        if not data:  # end of stream: unplugged, or closed by us meanwhile
            await self.close()
            raise TransportClosed(f"{self.port}: the port was closed or unplugged")
        return data

    async def write(self, data: bytes) -> None:
        if self._closed:
            raise TransportClosed(f"{self.port}: port closed")
        try:
            self._writer.write(data)
            await self._writer.drain()
        except (serial.SerialException, OSError, ConnectionError) as exc:
            await self.close()
            raise TransportClosed(f"{self.port}: the port stopped working ({exc})") from exc

    async def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        self._writer.close()
        try:
            await self._writer.wait_closed()
        except (serial.SerialException, OSError, ConnectionError):
            pass  # already gone, e.g. unplugged
        self._reader.feed_eof()  # wake a read() that is waiting

    def describe(self) -> dict[str, Any]:
        return {"kind": self.kind, "port": self.port, "baud": self.baud}


def _explain(port: str, exc: BaseException) -> str:
    """A plain-words reason for a failed open."""
    code = getattr(exc, "errno", None)
    text = str(exc)
    if code == errno.ENOENT or "No such file" in text or "could not find" in text.lower():
        return f"{port} doesn't exist. Is the board plugged in? Refresh the port list."
    if code in (errno.EACCES, errno.EPERM) or "Permission denied" in text:
        hint = (
            " On Linux, add yourself to the 'dialout' group"
            " (sudo usermod -aG dialout $USER), then log out and in."
            if sys.platform.startswith("linux")
            else ""
        )
        return f"No permission to open {port}.{hint}"
    if code == errno.EBUSY or "busy" in text.lower() or "exclusive" in text.lower():
        return (
            f"{port} is in use by another program (a serial monitor, or another"
            " Robotic Simulator). Close it and try again."
        )
    return f"Can't open {port}: {text}"
