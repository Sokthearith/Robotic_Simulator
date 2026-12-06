"""Transports (Phase 2, P2-T2): loopback, pseudo-terminal and serial.

The serial tests run ``SerialTransport`` against a pseudo-terminal, a real
serial device as far as the OS is concerned, so no hardware is needed.
"""

from __future__ import annotations

import asyncio
import errno
import sys

import pytest

from robotic_simulator.hardware.transports import (
    PtyTransport,
    SerialTransport,
    Transport,
    TransportClosed,
    TransportError,
    loopback_pair,
    open_pty,
)
from robotic_simulator.hardware.transports.serial import _explain

needs_pty = pytest.mark.skipif(sys.platform == "win32", reason="pseudo-terminals need Linux/macOS")

LINES = 1000


async def read_exactly(t: Transport, n: int, timeout: float = 10.0) -> bytes:
    """Read until ``n`` bytes have arrived, however the transport chunks them."""
    buf = bytearray()

    async def go() -> None:
        while len(buf) < n:
            buf.extend(await t.read())

    await asyncio.wait_for(go(), timeout)
    return bytes(buf)


def numbered_lines(tag: str, count: int = LINES) -> bytes:
    """Protocol-like lines: ``{"t":"X","seq":N}*CRC\\n``. The CRC is fake: transports don't care."""
    return b"".join(f'{{"t":"{tag}","seq":{i}}}*{i % 65536:04X}\n'.encode() for i in range(count))


# --------------------------------------------------------------------------
# Loopback
async def test_loopback_carries_bytes_both_ways() -> None:
    host, device = loopback_pair()
    await host.write(b"HELLO\n")
    await device.write(b"HELLO_ACK\n")
    assert await device.read() == b"HELLO\n"
    assert await host.read() == b"HELLO_ACK\n"
    assert host.describe() == {"kind": "loopback", "name": "host"}


async def test_loopback_chunking_splits_writes_but_keeps_every_byte() -> None:
    host, device = loopback_pair(chunk_size=1)
    data = numbered_lines("A", 20)
    await host.write(data)
    first = await device.read()
    assert len(first) == 1
    assert first + await read_exactly(device, len(data) - 1) == data


async def test_loopback_close_wakes_both_ends_and_later_calls_raise() -> None:
    host, device = loopback_pair()
    waiting = asyncio.create_task(device.read())
    await asyncio.sleep(0)
    await host.close()
    with pytest.raises(TransportClosed):
        await asyncio.wait_for(waiting, 1)
    assert host.closed and device.closed
    for end in (host, device):
        with pytest.raises(TransportClosed):
            await end.read()
        with pytest.raises(TransportClosed):
            await end.write(b"x")
    await host.close()  # idempotent


async def test_loopback_peer_reads_what_was_sent_before_the_close() -> None:
    host, device = loopback_pair()
    await host.write(b"STOP\n")
    await device.write(b"unread\n")
    await host.close()
    assert await device.read() == b"STOP\n"  # like a pipe: sent bytes arrive
    with pytest.raises(TransportClosed):
        await device.read()
    with pytest.raises(TransportClosed):
        await host.read()  # our own unread bytes are dropped


async def test_transport_is_an_async_context_manager() -> None:
    host, device = loopback_pair()
    async with host:
        await host.write(b"x")
    assert host.closed and device.closed


# --------------------------------------------------------------------------
# Pseudo-terminal + SerialTransport
@needs_pty
async def test_serial_over_a_pty_moves_1000_lines_each_way_without_loss() -> None:
    device = await open_pty()
    serial = await SerialTransport.open(device.port)
    try:
        to_device = numbered_lines("PING")
        to_host = numbered_lines("TELEMETRY")

        async def send(t: Transport, data: bytes) -> None:
            for i in range(0, len(data), 997):  # odd-sized writes, interleaved with reads
                await t.write(data[i : i + 997])

        got_device, got_host, *_ = await asyncio.gather(
            read_exactly(device, len(to_device)),
            read_exactly(serial, len(to_host)),
            send(serial, to_device),
            send(device, to_host),
        )
        assert got_device == to_device
        assert got_host == to_host
        assert got_device.count(b"\n") == got_host.count(b"\n") == LINES
    finally:
        await serial.close()
        await device.close()


@needs_pty
async def test_pty_is_raw_every_byte_value_passes_unchanged() -> None:
    # No echo, no CR/LF translation, no XON/XOFF or Ctrl-C handling: a UART link.
    device = await open_pty()
    serial = await SerialTransport.open(device.port)
    try:
        data = bytes(range(256)) * 4
        await serial.write(data)
        assert await read_exactly(device, len(data)) == data
        await device.write(data)
        assert await read_exactly(serial, len(data)) == data
        await asyncio.sleep(0.05)
        await device.write(b"end")
        assert await read_exactly(serial, 3) == b"end"  # nothing was echoed back
    finally:
        await serial.close()
        await device.close()


@needs_pty
async def test_serial_describe_and_default_baud() -> None:
    device = await open_pty()
    serial = await SerialTransport.open(device.port)
    try:
        assert serial.describe() == {"kind": "serial", "port": device.port, "baud": 921_600}
        assert device.describe() == {"kind": "pty", "port": device.port}
        assert isinstance(device, PtyTransport)
    finally:
        await serial.close()
        await device.close()


@needs_pty
async def test_closing_the_serial_side_wakes_its_reader() -> None:
    device = await open_pty()
    serial = await SerialTransport.open(device.port)
    waiting = asyncio.create_task(serial.read())
    await asyncio.sleep(0.02)
    await serial.close()
    with pytest.raises(TransportClosed):
        await asyncio.wait_for(waiting, 2)
    with pytest.raises(TransportClosed):
        await serial.write(b"x")
    await serial.close()  # idempotent
    await device.close()


@needs_pty
async def test_device_going_away_closes_the_serial_side() -> None:
    # Like unplugging the board: the next read fails instead of hanging.
    device = await open_pty()
    serial = await SerialTransport.open(device.port)
    waiting = asyncio.create_task(serial.read())
    await asyncio.sleep(0.02)
    await device.close()
    with pytest.raises(TransportClosed):
        await asyncio.wait_for(waiting, 2)
    assert serial.closed


@needs_pty
async def test_closing_the_device_end_wakes_its_reader() -> None:
    device = await open_pty()
    waiting = asyncio.create_task(device.read())
    await asyncio.sleep(0.02)
    await device.close()
    with pytest.raises(TransportClosed):
        await asyncio.wait_for(waiting, 2)
    with pytest.raises(TransportClosed):
        await device.write(b"x")


@needs_pty
async def test_a_port_in_use_is_refused_with_a_clear_message() -> None:
    device = await open_pty()
    first = await SerialTransport.open(device.port)
    try:
        with pytest.raises(TransportError, match="in use by another program"):
            await SerialTransport.open(device.port)
    finally:
        await first.close()
        await device.close()


async def test_a_missing_port_is_refused_with_a_clear_message() -> None:
    with pytest.raises(TransportError, match="doesn't exist. Is the board plugged in"):
        await SerialTransport.open("/dev/does-not-exist-robotic-simulator")


def test_open_errors_are_explained_in_plain_words() -> None:
    denied = _explain("/dev/ttyACM0", OSError(errno.EACCES, "Permission denied"))
    assert denied.startswith("No permission to open /dev/ttyACM0.")
    if sys.platform.startswith("linux"):
        assert "dialout" in denied
    busy = _explain("COM3", OSError(errno.EBUSY, "Device or resource busy"))
    assert "in use by another program" in busy
    other = _explain("COM3", OSError(errno.EIO, "I/O error"))
    assert other == "Can't open COM3: [Errno 5] I/O error"
