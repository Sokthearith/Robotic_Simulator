"""An in-memory pair of connected transports, for tests and the in-process FakeDevice.

``a, b = loopback_pair()``: bytes written to ``a`` are read from ``b`` and
the other way round. Closing either end closes both, as unplugging a cable
would. ``chunk_size`` splits every write into reads of at most that many
bytes, to exercise the decoder the way a serial port fragments lines.
"""

from __future__ import annotations

import asyncio
from typing import Any

from robotic_simulator.hardware.transports.base import Transport, TransportClosed

_EOF = None  # queue sentinel: the link closed


class LoopbackTransport(Transport):
    kind = "loopback"

    def __init__(self, name: str, chunk_size: int | None = None) -> None:
        if chunk_size is not None and chunk_size < 1:
            raise ValueError("chunk_size must be at least 1")
        self.name = name
        self._chunk_size = chunk_size
        self._inbox: asyncio.Queue[bytes | None] = asyncio.Queue()
        self._peer: LoopbackTransport | None = None
        self._closed = False
        self.bytes_written = 0
        self.bytes_read = 0

    @property
    def closed(self) -> bool:
        return self._closed

    async def read(self) -> bytes:
        data = await self._inbox.get()
        if data is None:
            self._inbox.put_nowait(_EOF)  # every later read sees the close too
            raise TransportClosed(f"{self.name}: link closed")
        self.bytes_read += len(data)
        return data

    async def write(self, data: bytes) -> None:
        if self._closed or self._peer is None:
            raise TransportClosed(f"{self.name}: link closed")
        if not data:
            return
        self.bytes_written += len(data)
        size = self._chunk_size or len(data)
        for i in range(0, len(data), size):
            self._peer._inbox.put_nowait(bytes(data[i : i + size]))

    async def close(self) -> None:
        """Close both ends. Our unread bytes are dropped; the peer can still read
        what we wrote before the close, then gets ``TransportClosed``."""
        if not self._closed:
            while not self._inbox.empty():
                self._inbox.get_nowait()
        for end in (self, self._peer):
            if end is not None and not end._closed:
                end._closed = True
                end._inbox.put_nowait(_EOF)

    def describe(self) -> dict[str, Any]:
        return {"kind": self.kind, "name": self.name}


def loopback_pair(
    chunk_size: int | None = None, names: tuple[str, str] = ("host", "device")
) -> tuple[LoopbackTransport, LoopbackTransport]:
    """Two connected ends: ``(host side, device side)``."""
    a = LoopbackTransport(names[0], chunk_size)
    b = LoopbackTransport(names[1], chunk_size)
    a._peer, b._peer = b, a
    return a, b
