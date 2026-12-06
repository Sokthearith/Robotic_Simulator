"""A pseudo-terminal: a serial port with software on both ends (Linux and macOS).

``device = await open_pty()`` creates the pair and returns the *device* end
(the pty master). ``device.port`` is the path of the other end, e.g.
``/dev/pts/7``, which the backend opens like any serial port with
``SerialTransport.open(device.port)``. FakeDevice uses this to appear as a
real serial port (``python -m robotic_simulator.hardware.devices.fake --pty``),
and the tests use it to run ``SerialTransport`` without hardware.

The serial side is put in raw mode (no echo, no newline translation), as a
real UART link is. Like a real board, the device end doesn't notice when the
serial side closes: it keeps the port alive until it closes itself.
"""

from __future__ import annotations

import asyncio
import contextlib
import os
import sys
from typing import Any

from robotic_simulator.hardware.transports.base import Transport, TransportClosed, TransportError

READ_SIZE = 4096


class PtyTransport(Transport):
    """The device (master) end of a pseudo-terminal."""

    kind = "pty"

    def __init__(self, master_fd: int, slave_fd: int, port: str) -> None:
        self.port = port
        self._master = master_fd
        self._slave = slave_fd  # held open, so the pty lives until we close it
        self._closed = False
        self._waiters: set[asyncio.Future[None]] = set()

    @property
    def closed(self) -> bool:
        return self._closed

    async def _wait(self, writable: bool) -> None:
        loop = asyncio.get_running_loop()
        fut: asyncio.Future[None] = loop.create_future()
        if writable:
            add, remove = loop.add_writer, loop.remove_writer
        else:
            add, remove = loop.add_reader, loop.remove_reader
        add(self._master, lambda: fut.done() or fut.set_result(None))
        self._waiters.add(fut)
        try:
            await fut
        finally:
            self._waiters.discard(fut)
            if not self._closed:
                remove(self._master)

    async def read(self) -> bytes:
        while True:
            if self._closed:
                raise TransportClosed(f"{self.port}: pseudo-terminal closed")
            try:
                data = os.read(self._master, READ_SIZE)
            except BlockingIOError:
                await self._wait(writable=False)
                continue
            except OSError as exc:
                await self.close()
                raise TransportClosed(f"{self.port}: pseudo-terminal closed ({exc})") from exc
            if not data:
                await self.close()
                raise TransportClosed(f"{self.port}: pseudo-terminal closed")
            return data

    async def write(self, data: bytes) -> None:
        view = memoryview(data)
        while view:
            if self._closed:
                raise TransportClosed(f"{self.port}: pseudo-terminal closed")
            try:
                sent = os.write(self._master, view)
            except BlockingIOError:
                await self._wait(writable=True)
                continue
            except OSError as exc:
                await self.close()
                raise TransportClosed(f"{self.port}: pseudo-terminal closed ({exc})") from exc
            view = view[sent:]

    async def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        loop = asyncio.get_running_loop()
        loop.remove_reader(self._master)
        loop.remove_writer(self._master)
        for fut in list(self._waiters):
            if not fut.done():
                fut.set_result(None)  # the waiting read/write sees _closed and raises
        for fd in (self._master, self._slave):
            with contextlib.suppress(OSError):
                os.close(fd)

    def describe(self) -> dict[str, Any]:
        return {"kind": self.kind, "port": self.port}


async def open_pty() -> PtyTransport:
    """Create a pseudo-terminal; return its device end. Its ``port`` is the serial side."""
    if not hasattr(os, "openpty") or sys.platform == "win32":
        raise TransportError("Pseudo-terminals need Linux or macOS.")
    import termios
    import tty

    master, slave = os.openpty()
    try:
        tty.setraw(slave, termios.TCSANOW)
        os.set_blocking(master, False)
        port = os.ttyname(slave)
    except OSError as exc:
        for fd in (master, slave):
            with contextlib.suppress(OSError):
                os.close(fd)
        raise TransportError(f"Can't set up a pseudo-terminal: {exc}") from exc
    return PtyTransport(master, slave, port)
