"""The transport interface: the only thing the device layer needs from a link.

A transport moves bytes in and out. It knows nothing about the protocol or
the board on the other end (ADR-0007 framing lives in ``hardware.protocol``),
so serial, TCP (Phase 4) and the in-memory loopback used by the tests are
interchangeable. Everything is asyncio (ADR-0008).

Contract for every transport:

- ``read()`` waits for the next chunk of bytes, at least one byte. Chunks
  have no meaning: a protocol line can arrive split over several reads, or
  several lines in one read.
- ``write(data)`` sends all of ``data``.
- ``close()`` is idempotent. After it, or after the other end goes away,
  ``read()`` and ``write()`` raise ``TransportClosed``. A ``read()`` waiting
  at that moment wakes up with ``TransportClosed`` too.
- **One reader at a time:** a link has one task that loops on ``read()``
  (the device client or FakeDevice). Writers may be many.
- ``closed`` tells whether the link is closed, not whether bytes are left:
  the loopback peer may still hold unread bytes. A reader loops on
  ``read()`` until it raises, and doesn't check ``closed`` first.
- ``describe()`` is a JSON-safe summary for the UI and logs.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import Any


class TransportError(OSError):
    """A link can't be opened or used. The message is meant for the user."""


class TransportClosed(TransportError):
    """The link is closed: by us, or because the other end went away."""


class Transport(ABC):
    kind: str = "abstract"
    """Short name of the transport type, e.g. ``"serial"``."""

    @property
    @abstractmethod
    def closed(self) -> bool:
        """True once the link is closed, from either end."""

    @abstractmethod
    async def read(self) -> bytes:
        """The next chunk of received bytes (never empty). Raises ``TransportClosed``."""

    @abstractmethod
    async def write(self, data: bytes) -> None:
        """Send ``data``. Raises ``TransportClosed``."""

    @abstractmethod
    async def close(self) -> None:
        """Close the link. Safe to call more than once."""

    @abstractmethod
    def describe(self) -> dict[str, Any]:
        """JSON-safe description of the link, e.g. ``{"kind": "serial", "port": ...}``."""

    async def __aenter__(self) -> Transport:
        return self

    async def __aexit__(self, *exc: object) -> None:
        await self.close()
