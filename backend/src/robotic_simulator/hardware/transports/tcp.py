"""TCP links (Wi-Fi boards, ADR-0010): the same protocol v0 bytes as over serial.

Two ends, as in ``pty.py``:

- ``TcpTransport``: the **backend** end. ``await TcpTransport.open(host, port)``
  connects out to a device (the device listens; the backend never opens a
  port on the network). Connecting gives up after ``CONNECT_TIMEOUT_S``.
  ``TCP_NODELAY`` is on, so a short line goes out at once, and so is
  keepalive. The other end closing or resetting the connection is reported
  like a serial unplug: ``read()`` and ``write()`` raise ``TransportClosed``.
- ``TcpServerTransport``: the **device** end, for FakeDevice
  (``python -m robotic_simulator.hardware.devices.fake --tcp PORT``) and the
  tests. ``await serve_tcp()`` listens on ``127.0.0.1`` (port 0: the OS picks
  one, see ``.port``). It serves **one client at a time**: a second
  connection gets the line ``# busy`` and is closed. When the client goes
  away, the device end stays open and waits for the next one, like a board
  whose cable was pulled: the device just stops hearing the host, so its
  watchdog stops the motors (DEVICE_PROTOCOL.md §5). Bytes written while no
  client is connected are lost.

No authentication and no encryption (ADR-0010): for a network you trust.
"""

from __future__ import annotations

import asyncio
import contextlib
import socket
from typing import Any

from robotic_simulator.hardware.transports.base import Transport, TransportClosed, TransportError

DEFAULT_TCP_PORT = 5757
"""The port a device listens on unless its board config says otherwise (ADR-0010)."""
CONNECT_TIMEOUT_S = 2.0
"""How long ``TcpTransport.open`` waits for the device to accept."""
BUSY_LINE = b"# busy\n"
"""What a device sends to a second client before closing it (DEVICE_PROTOCOL.md §1)."""
BUSY_LINGER_S = 1.0
"""How long the device end waits for a turned-away client to close first."""
READ_SIZE = 4096


class ConnectTimeout(TransportError):
    """The device didn't accept the connection in time (off, unreachable, wrong address)."""


def format_address(host: str, port: int) -> str:
    """``host:port``, with an IPv6 address in brackets: ``[::1]:5757``."""
    return f"[{host}]:{port}" if ":" in host else f"{host}:{port}"


def _tune(writer: asyncio.StreamWriter) -> None:
    """``TCP_NODELAY`` (no waiting to fill a packet) and keepalive, where the OS allows."""
    sock = writer.get_extra_info("socket")
    if sock is None:
        return
    with contextlib.suppress(OSError):
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    with contextlib.suppress(OSError):
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)


# --------------------------------------------------------------------------
# The backend end
class TcpTransport(Transport):
    """A connection to a device that listens on TCP (the backend's end)."""

    kind = "tcp"

    def __init__(
        self, host: str, port: int, reader: asyncio.StreamReader, writer: asyncio.StreamWriter
    ) -> None:
        self.host = host
        self.port = port
        self._reader = reader
        self._writer = writer
        self._closed = False

    @property
    def address(self) -> str:
        return format_address(self.host, self.port)

    @classmethod
    async def open(
        cls, host: str, port: int = DEFAULT_TCP_PORT, *, timeout: float = CONNECT_TIMEOUT_S
    ) -> TcpTransport:
        """Connect to ``host`` (a name, IPv4 or IPv6 address) on ``port``.

        Raises ``ConnectTimeout`` after ``timeout`` seconds, ``TransportError``
        with a plain reason for anything else (refused, unknown name, no route).
        """
        where = format_address(host, port)
        try:
            async with asyncio.timeout(timeout):
                reader, writer = await asyncio.open_connection(host, port)
        except TimeoutError as exc:
            raise ConnectTimeout(
                f"{where} didn't answer within {timeout:g} s. Is the device switched on and "
                "on the same network as this computer? Check the address."
            ) from exc
        except OSError as exc:
            raise TransportError(_explain(host, port, exc)) from exc
        _tune(writer)
        return cls(host, port, reader, writer)

    @property
    def closed(self) -> bool:
        return self._closed

    async def read(self) -> bytes:
        if self._closed:
            raise TransportClosed(f"{self.address}: connection closed")
        try:
            data = await self._reader.read(READ_SIZE)
        except OSError as exc:
            await self.close()
            raise TransportClosed(f"{self.address}: the connection broke ({exc})") from exc
        if not data:  # end of stream: the device closed, or we did meanwhile
            await self.close()
            raise TransportClosed(f"{self.address}: the device closed the connection")
        return data

    async def write(self, data: bytes) -> None:
        if self._closed:
            raise TransportClosed(f"{self.address}: connection closed")
        try:
            self._writer.write(data)
            await self._writer.drain()
        except OSError as exc:  # ConnectionResetError, BrokenPipeError, …
            await self.close()
            raise TransportClosed(f"{self.address}: the connection broke ({exc})") from exc

    async def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        self._writer.close()
        with contextlib.suppress(OSError):
            await self._writer.wait_closed()
        self._reader.feed_eof()  # wake a read() that is waiting

    def describe(self) -> dict[str, Any]:
        return {"kind": self.kind, "host": self.host, "port": self.port}


def _explain(host: str, port: int, exc: OSError) -> str:
    """A plain-words reason for a failed connect."""
    where = format_address(host, port)
    if isinstance(exc, socket.gaierror):
        return (
            f"Can't find a device called '{host}' on the network. Check the name, "
            "or type its IP address instead (the board prints it on its serial monitor)."
        )
    if isinstance(exc, ConnectionRefusedError):
        return (
            f"{where} refused the connection: nothing listens on port {port} there. "
            "Is the device running Robotic Simulator firmware with Wi-Fi, and is the port right?"
        )
    reason = exc.strerror or str(exc)
    return f"Can't reach {where}: {reason}. Is the device on the same network?"


# --------------------------------------------------------------------------
# The device end
class TcpServerTransport(Transport):
    """A device that listens on TCP and serves one client at a time (the device's end).

    Use ``serve_tcp`` to create one. ``read()`` returns what the current
    client sends; a client leaving doesn't end the stream. ``close()`` stops
    listening, drops the client, and ends ``read()`` with ``TransportClosed``.
    """

    kind = "tcp-server"

    def __init__(self) -> None:
        self.host = ""
        self.port = 0
        self.clients = 0
        """Clients served so far (turned-away ones not counted)."""
        self.turned_away = 0
        """Connections answered ``# busy`` because a client was already connected."""
        self._server: asyncio.Server | None = None
        self._client: asyncio.StreamWriter | None = None
        self._others: set[asyncio.StreamWriter] = set()
        self._chunks: asyncio.Queue[bytes | None] = asyncio.Queue()
        self._client_changed = asyncio.Event()
        self._closed = False

    async def _listen(self, host: str, port: int) -> None:
        self._server = await asyncio.start_server(self._on_connect, host, port)
        self.host, self.port = self._server.sockets[0].getsockname()[:2]

    @property
    def address(self) -> str:
        return format_address(self.host, self.port)

    @property
    def connected(self) -> bool:
        """Whether a client is connected now."""
        return self._client is not None

    async def wait_connected(self, connected: bool = True, timeout: float = 2.0) -> None:
        """Wait until a client is (``connected``) or isn't connected."""

        async def wait() -> None:
            while self.connected != connected:
                self._client_changed.clear()
                await self._client_changed.wait()

        await asyncio.wait_for(wait(), timeout)

    async def _on_connect(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        if self._closed or self._client is not None:
            await self._turn_away(reader, writer)
            return
        _tune(writer)
        self._client = writer
        self.clients += 1
        self._client_changed.set()
        try:
            while data := await reader.read(READ_SIZE):
                self._chunks.put_nowait(data)
        except OSError:
            pass  # reset by the client: the same as a close
        finally:
            if self._client is writer:
                self._client = None
                self._client_changed.set()
            # A line the client left half-written must not run into the next client's first.
            self._chunks.put_nowait(b"\n")
            writer.close()
            with contextlib.suppress(OSError):
                await writer.wait_closed()

    async def _turn_away(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        """Send ``# busy``, close our side, and let the client close first (no reset).

        Closing at once with the client's ``HELLO`` unread would reset the
        connection, and a reset can throw away the ``# busy`` line before the
        client reads it.
        """
        self.turned_away += 1
        self._others.add(writer)
        try:
            writer.write(BUSY_LINE)
            await writer.drain()
            if writer.can_write_eof():
                writer.write_eof()
            async with asyncio.timeout(BUSY_LINGER_S):
                while await reader.read(READ_SIZE):
                    pass
        except (OSError, TimeoutError):
            pass
        finally:
            self._others.discard(writer)
            writer.close()
            with contextlib.suppress(OSError):
                await writer.wait_closed()

    @property
    def closed(self) -> bool:
        return self._closed

    async def read(self) -> bytes:
        while True:
            if self._closed:
                raise TransportClosed(f"{self.address}: device server closed")
            data = await self._chunks.get()
            if data is None:
                raise TransportClosed(f"{self.address}: device server closed")
            return data

    async def write(self, data: bytes) -> None:
        if self._closed:
            raise TransportClosed(f"{self.address}: device server closed")
        writer = self._client
        if writer is None:
            return  # nobody is listening: lost, as on a UART without a cable
        try:
            writer.write(data)
            await writer.drain()
        except OSError:
            # The client went away; its reader notices and frees the slot.
            pass

    async def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        if self._server is not None:
            self._server.close()
        for writer in (self._client, *self._others):
            if writer is not None:
                writer.close()
        self._chunks.put_nowait(None)  # wake read()
        if self._server is not None:
            with contextlib.suppress(OSError):
                await self._server.wait_closed()

    def describe(self) -> dict[str, Any]:
        return {"kind": self.kind, "host": self.host, "port": self.port}


async def serve_tcp(host: str = "127.0.0.1", port: int = 0) -> TcpServerTransport:
    """Listen on ``host``:``port`` (0: any free port; read ``.port``). Returns the device end."""
    transport = TcpServerTransport()
    try:
        await transport._listen(host, port)
    except OSError as exc:
        raise TransportError(
            f"Can't listen on {format_address(host, port)}: {exc.strerror or exc}"
        ) from exc
    return transport
